use std::f32::consts::{PI, TAU};
use std::fs::File;
use std::io::{self, BufWriter, Seek, SeekFrom, Write};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use crossbeam_channel::{Receiver, Sender};

use crate::physics::{ramp_rpm, MechanicalEvent};
use crate::presets::AcousticProfile;
use crate::samples::{get_bank, sample_linear, sample_loop_linear, SampleBankId};

/// Fast deterministic xorshift32 PRNG for subtle per-seek slice, pitch, and gain micro-variation.
struct FastRng(u32);

impl FastRng {
    fn new(seed: u32) -> Self {
        Self(seed.max(1))
    }

    #[inline]
    fn next_u32(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x
    }

    /// Uniform float in `[0.0, 1.0)`.
    #[inline]
    fn next_unit(&mut self) -> f32 {
        (self.next_u32() as f32) / (u32::MAX as f32 + 1.0)
    }

    /// Uniform float in `[-1.0, 1.0]`.
    #[inline]
    fn next_bipolar(&mut self) -> f32 {
        self.next_unit() * 2.0 - 1.0
    }
}

/// Zero-delay-feedback (Cytomic TPT) 2-pole state-variable filter.
///
/// Unconditionally stable across all frequencies up to Nyquist and all Q values,
/// used for the stamped-steel drive-cage / chassis modal bank and enclosure LPF
/// on crisp voice-coil actuator seek clicks.
struct TptSvf {
    ic1eq: f32,
    ic2eq: f32,
}

impl TptSvf {
    fn new() -> Self {
        Self {
            ic1eq: 0.0,
            ic2eq: 0.0,
        }
    }

    #[inline]
    fn process_lp_bp(&mut self, input: f32, freq_hz: f32, q: f32, sample_rate: f32) -> (f32, f32) {
        let fc = freq_hz.clamp(20.0, sample_rate * 0.45);
        let g = (PI * fc / sample_rate).tan();
        let k = 1.0 / q.max(0.5);
        let a1 = 1.0 / (1.0 + g * (g + k));
        let a2 = g * a1;
        let a3 = g * a2;
        let v3 = input - self.ic2eq;
        let v1 = a1 * self.ic1eq + a2 * v3;
        let v2 = self.ic2eq + a2 * self.ic1eq + a3 * v3;
        self.ic1eq = 2.0 * v1 - self.ic1eq;
        self.ic2eq = 2.0 * v2 - self.ic2eq;
        (v2, v1 * k)
    }

    #[inline]
    fn process_bandpass(&mut self, input: f32, freq_hz: f32, q: f32, sample_rate: f32) -> f32 {
        self.process_lp_bp(input, freq_hz, q, sample_rate).1
    }

    #[inline]
    fn process_lowpass(&mut self, input: f32, freq_hz: f32, q: f32, sample_rate: f32) -> f32 {
        self.process_lp_bp(input, freq_hz, q, sample_rate).0
    }
}

/// 2000s stamped-steel 3.5" drive-cage and ATX PC chassis modal resonance bank
/// coupled to actuator recoil impulses.
struct ChassisResonatorBank {
    panel_mode: TptSvf,
    cage_mode: TptSvf,
    mount_mode: TptSvf,
    ring_mode: TptSvf,
}

impl ChassisResonatorBank {
    fn new() -> Self {
        Self {
            panel_mode: TptSvf::new(),
            cage_mode: TptSvf::new(),
            mount_mode: TptSvf::new(),
            ring_mode: TptSvf::new(),
        }
    }

    #[inline]
    fn process(&mut self, body_excitation: f32, ring_excitation: f32, sample_rate: f32) -> f32 {
        let m_panel = self
            .panel_mode
            .process_bandpass(body_excitation, 198.0, 4.6, sample_rate);
        let m_cage = self
            .cage_mode
            .process_bandpass(body_excitation, 360.0, 5.4, sample_rate);
        let m_mount = self
            .mount_mode
            .process_bandpass(body_excitation, 628.0, 6.2, sample_rate);
        let m_ring = self
            .ring_mode
            .process_bandpass(ring_excitation, 1324.0, 7.5, sample_rate);
        0.44 * m_panel + 0.38 * m_cage + 0.28 * m_mount + 0.26 * m_ring
    }
}

/// Crisp, dry voice-coil actuator recoil/braking transient voice (calibrated from v1).
#[derive(Clone, Copy)]
struct TransientVoice {
    active: bool,
    delay_samples: u32,
    age_samples: u32,
    total_samples: u32,
    amp: f32,
    body_hz: f32,
    click_hz: f32,
    body_decay: f32,
    click_decay: f32,
    noise_mix: f32,
    cage_drive: f32,
    ring_drive: f32,
    phase_body: f32,
    phase_click: f32,
}

impl TransientVoice {
    const EMPTY: Self = Self {
        active: false,
        delay_samples: 0,
        age_samples: 0,
        total_samples: 0,
        amp: 0.0,
        body_hz: 410.0,
        click_hz: 3650.0,
        body_decay: 180.0,
        click_decay: 410.0,
        noise_mix: 0.4,
        cage_drive: 0.6,
        ring_drive: 0.15,
        phase_body: 0.0,
        phase_click: 0.0,
    };
}

/// First-order DC blocker (~22 Hz highpass) to keep output centered without coloring low-end.
struct DcBlocker {
    prev_in: f32,
    prev_out: f32,
    coeff: f32,
}

impl DcBlocker {
    fn new(sample_rate: f32) -> Self {
        let coeff = (1.0 - (TAU * 22.0 / sample_rate.max(8000.0))).clamp(0.90, 0.9995);
        Self {
            prev_in: 0.0,
            prev_out: 0.0,
            coeff,
        }
    }

    #[inline]
    fn process(&mut self, input: f32) -> f32 {
        let out = input - self.prev_in + self.coeff * self.prev_out;
        self.prev_in = input;
        self.prev_out = out;
        out
    }
}

#[derive(Clone, Copy)]
enum SpindleRamp {
    Idle {
        rpm: f32,
    },
    Ramping {
        start_rpm: f32,
        target_rpm: f32,
        elapsed: f32,
        duration: f32,
    },
}

#[derive(Clone, Copy)]
enum SpindlePlayback {
    Stopped,
    SpinningUp {
        pos: f64,
        rate: f64,
        target_rpm: f32,
    },
    Running,
    SpinningDown {
        pos: f64,
        rate: f64,
        xfade_rem: u32,
        xfade_total: u32,
    },
}

#[derive(Clone, Copy)]
struct SampleVoice {
    active: bool,
    bank_id: SampleBankId,
    delay_samples: u32,
    pos: f64,
    rate: f64,
    gain: f32,
}

impl SampleVoice {
    const EMPTY: Self = Self {
        active: false,
        bank_id: SampleBankId::BankA,
        delay_samples: 0,
        pos: 0.0,
        rate: 1.0,
        gain: 0.0,
    };
}

const MAX_SAMPLE_VOICES: usize = 6;
const MAX_SEEK_VOICES: usize = 32;

/// Hybrid real-sample + crisp-actuator hard-drive sound engine (no I/O, real-time safe).
///
/// Combines:
/// - Embedded real recorded hard drive spindle samples (harmonic-rich spin-up,
///   seamlessly crossfaded steady idle, and smooth spin-down coast)
/// - Crisp, dry voice-coil actuator recoil/braking seek clicks coupled into a
///   2000s stamped-steel drive-cage / ATX chassis modal resonator bank
/// - Real recorded mechanical head-park retract/latch samples
pub struct HddSynth {
    sample_rate: f32,
    profile: AcousticProfile,
    cur_chassis_coupling: f32,
    cur_cage_ring_gain: f32,
    bank_id: SampleBankId,
    prev_bank_id: SampleBankId,
    bank_xfade_rem: u32,
    bank_xfade_total: u32,
    master_volume: f32,
    spindle_volume: f32,
    ramp: SpindleRamp,
    current_rpm: f32,
    playback: SpindlePlayback,
    idle_loop_pos: f64,
    prev_idle_loop_pos: f64,
    sample_voices: [SampleVoice; MAX_SAMPLE_VOICES],
    seek_voices: [TransientVoice; MAX_SEEK_VOICES],
    next_seek_voice: usize,
    chassis: ChassisResonatorBank,
    enclosure_lpf: TptSvf,
    dc_blocker: DcBlocker,
    rng: FastRng,
}

impl HddSynth {
    pub fn new(
        sample_rate: f32,
        profile: AcousticProfile,
        master_volume: f32,
        spindle_volume: f32,
    ) -> Self {
        let sr = sample_rate.max(8_000.0);
        // Pre-warm the selected sample bank outside the real-time loop.
        let _ = get_bank(profile.sample_bank);
        Self {
            sample_rate: sr,
            profile,
            cur_chassis_coupling: profile.chassis_coupling,
            cur_cage_ring_gain: profile.cage_ring_gain,
            bank_id: profile.sample_bank,
            prev_bank_id: profile.sample_bank,
            bank_xfade_rem: 0,
            bank_xfade_total: 1,
            master_volume: master_volume.clamp(0.0, 2.0),
            spindle_volume: spindle_volume.clamp(0.0, 2.0),
            ramp: SpindleRamp::Idle { rpm: 0.0 },
            current_rpm: 0.0,
            playback: SpindlePlayback::Stopped,
            idle_loop_pos: 0.0,
            prev_idle_loop_pos: 0.0,
            sample_voices: [SampleVoice::EMPTY; MAX_SAMPLE_VOICES],
            seek_voices: [TransientVoice::EMPTY; MAX_SEEK_VOICES],
            next_seek_voice: 0,
            chassis: ChassisResonatorBank::new(),
            enclosure_lpf: TptSvf::new(),
            dc_blocker: DcBlocker::new(sr),
            rng: FastRng::new(0x5A17_C0DE),
        }
    }

    pub fn current_rpm(&self) -> f32 {
        self.current_rpm
    }

    pub fn profile(&self) -> AcousticProfile {
        self.profile
    }

    pub fn apply_event(&mut self, event: MechanicalEvent) {
        match event {
            MechanicalEvent::SpinUp {
                target_rpm,
                duration_secs,
            } => {
                let dur = (duration_secs as f32).max(0.05);
                let target = target_rpm as f32;
                let bank = get_bank(self.bank_id);
                let total_out_samples = (dur as f64) * (self.sample_rate as f64);
                let rate =
                    (bank.spin_up.len() as f64 / total_out_samples.max(1.0)).clamp(0.15, 32.0);
                self.ramp = SpindleRamp::Ramping {
                    start_rpm: self.current_rpm,
                    target_rpm: target,
                    elapsed: 0.0,
                    duration: dur,
                };
                self.playback = SpindlePlayback::SpinningUp {
                    pos: 0.0,
                    rate,
                    target_rpm: target,
                };
            }
            MechanicalEvent::SpinDown {
                from_rpm,
                duration_secs,
            } => {
                let dur = (duration_secs as f32).max(0.05);
                let start = if self.current_rpm > 10.0 {
                    self.current_rpm
                } else {
                    from_rpm as f32
                };
                let bank = get_bank(self.bank_id);
                let total_out_samples = (dur as f64) * (self.sample_rate as f64);
                let rate =
                    (bank.spin_down.len() as f64 / total_out_samples.max(1.0)).clamp(0.15, 32.0);
                let xfade = ((self.sample_rate * 0.030) as u32).max(1);
                // Cancel any pending delayed seek clicks during shutdown.
                for v in &mut self.seek_voices {
                    if v.active && v.delay_samples > 0 {
                        v.active = false;
                    }
                }
                self.ramp = SpindleRamp::Ramping {
                    start_rpm: start,
                    target_rpm: 0.0,
                    elapsed: 0.0,
                    duration: dur,
                };
                self.playback = SpindlePlayback::SpinningDown {
                    pos: 0.0,
                    rate,
                    xfade_rem: xfade,
                    xfade_total: xfade,
                };
            }
            MechanicalEvent::Seek {
                distance_fraction,
                duration_ms,
                velocity_norm,
                ..
            } => {
                self.trigger_seek(distance_fraction, duration_ms, velocity_norm);
            }
            MechanicalEvent::HeadPark => {
                self.trigger_head_park();
            }
            MechanicalEvent::SwitchProfile {
                profile,
                target_rpm,
                ramp_secs,
            } => {
                let new_bank = profile.sample_bank;
                let _ = get_bank(new_bank);
                if new_bank != self.bank_id && !matches!(self.playback, SpindlePlayback::Stopped) {
                    self.prev_bank_id = self.bank_id;
                    self.prev_idle_loop_pos = self.idle_loop_pos;
                    self.bank_id = new_bank;
                    self.idle_loop_pos = 0.0;
                    let xf = ((self.sample_rate * 0.18) as u32).max(1);
                    self.bank_xfade_rem = xf;
                    self.bank_xfade_total = xf;
                } else {
                    self.bank_id = new_bank;
                    self.prev_bank_id = new_bank;
                    self.bank_xfade_rem = 0;
                }
                self.profile = profile;

                if matches!(self.playback, SpindlePlayback::Running)
                    || matches!(self.playback, SpindlePlayback::SpinningUp { .. })
                {
                    let dur = (ramp_secs as f32).max(0.05);
                    self.ramp = SpindleRamp::Ramping {
                        start_rpm: self.current_rpm,
                        target_rpm: target_rpm as f32,
                        elapsed: 0.0,
                        duration: dur,
                    };
                }
            }
        }
    }

    fn allocate_sample_voice(&mut self) -> usize {
        if let Some(idx) = self.sample_voices.iter().position(|v| !v.active) {
            return idx;
        }
        let mut best_idx = 0;
        let mut best_pos = -1.0_f64;
        for (i, v) in self.sample_voices.iter().enumerate() {
            if v.pos > best_pos {
                best_pos = v.pos;
                best_idx = i;
            }
        }
        best_idx
    }

    fn spawn_seek_voice(&mut self, voice: TransientVoice) {
        self.seek_voices[self.next_seek_voice] = voice;
        self.next_seek_voice = (self.next_seek_voice + 1) % self.seek_voices.len();
    }

    fn trigger_seek(&mut self, distance_fraction: f32, duration_ms: f32, velocity_norm: f32) {
        let jitter = 1.0 + self.rng.next_bipolar() * 0.06;
        let dist = distance_fraction.clamp(0.0, 1.0);
        let vel = velocity_norm.clamp(0.1, 1.0);
        let damp = self.profile.seek_damping;

        // Short seeks produce crisp light ticks; long seeks produce heavy recoil
        // impulses that drive the stamped-steel drive cage and chassis modes.
        let dist_root = dist.sqrt();
        let body_scale = 1.01 - 0.06 * dist_root;
        let click_scale = 1.02 - 0.04 * dist_root;
        let base_amp = (0.34 + 0.49 * vel) * self.profile.seek_gain;
        let cage_drive = 0.50 + 0.65 * dist_root;
        let ring_drive = 0.12 + 0.58 * vel * (0.4 + 0.6 * dist_root);

        // Acceleration recoil impulse (start of seek).
        let accel_dur = (0.008 + 0.018 * dist_root) * self.sample_rate;
        self.spawn_seek_voice(TransientVoice {
            active: true,
            delay_samples: 0,
            age_samples: 0,
            total_samples: accel_dur as u32,
            amp: base_amp,
            body_hz: self.profile.seek_body_hz * body_scale * jitter,
            click_hz: self.profile.seek_click_hz * click_scale * jitter,
            body_decay: (190.0 - 95.0 * dist_root) * damp,
            click_decay: (410.0 - 120.0 * dist_root) * damp,
            noise_mix: 0.28 + 0.24 * vel,
            cage_drive,
            ring_drive,
            phase_body: 0.0,
            phase_click: 0.0,
        });

        // Deceleration / braking settle clack for seeks longer than a single track.
        if duration_ms > 2.2 {
            let brake_delay_secs = (duration_ms * 0.00072).clamp(0.0015, 0.020);
            let brake_dur = (0.010 + 0.022 * dist_root) * self.sample_rate;
            self.spawn_seek_voice(TransientVoice {
                active: true,
                delay_samples: (brake_delay_secs * self.sample_rate) as u32,
                age_samples: 0,
                total_samples: brake_dur as u32,
                amp: -base_amp * (0.70 + 0.26 * dist_root),
                body_hz: self.profile.seek_body_hz * body_scale * jitter,
                click_hz: self.profile.seek_click_hz * click_scale * jitter,
                body_decay: (155.0 - 70.0 * dist_root) * damp,
                click_decay: (440.0 - 150.0 * dist_root) * damp,
                noise_mix: 0.25 + 0.20 * vel,
                cage_drive: cage_drive * 1.12,
                ring_drive: ring_drive * 1.18,
                phase_body: 0.0,
                phase_click: 0.0,
            });
        }
    }

    fn trigger_head_park(&mut self) {
        let bank = get_bank(self.bank_id);
        if bank.head_park.is_empty() {
            return;
        }
        let base_rate = (bank.sample_rate as f64) / (self.sample_rate as f64);
        let rate = (base_rate * (1.0 + 0.025 * self.rng.next_bipolar() as f64)).clamp(0.1, 4.0);
        let slot = self.allocate_sample_voice();
        self.sample_voices[slot] = SampleVoice {
            active: true,
            bank_id: self.bank_id,
            delay_samples: 0,
            pos: 0.0,
            rate,
            gain: 0.86,
        };
    }

    #[inline]
    fn sample_idle_with_xfade(&mut self) -> f32 {
        let bank = get_bank(self.bank_id);
        let rpm_ratio = (self.current_rpm / bank.nominal_rpm).clamp(0.35, 1.5);
        let step = (bank.sample_rate as f64 / self.sample_rate as f64) * (rpm_ratio as f64);
        let cur = sample_loop_linear(&bank.idle, self.idle_loop_pos);
        self.idle_loop_pos = (self.idle_loop_pos + step).rem_euclid(bank.idle.len().max(1) as f64);

        if self.bank_xfade_rem > 0 {
            let prev_bank = get_bank(self.prev_bank_id);
            let prev_step =
                (prev_bank.sample_rate as f64 / self.sample_rate as f64) * (rpm_ratio as f64);
            let prev = sample_loop_linear(&prev_bank.idle, self.prev_idle_loop_pos);
            self.prev_idle_loop_pos = (self.prev_idle_loop_pos + prev_step)
                .rem_euclid(prev_bank.idle.len().max(1) as f64);

            let t = 1.0 - (self.bank_xfade_rem as f32 / self.bank_xfade_total.max(1) as f32);
            let angle = t * (PI * 0.5);
            self.bank_xfade_rem -= 1;
            prev * angle.cos() + cur * angle.sin()
        } else {
            cur
        }
    }

    #[inline]
    pub fn next_sample(&mut self) -> f32 {
        let dt = 1.0 / self.sample_rate;

        // 1. Update RPM telemetry curve.
        match &mut self.ramp {
            SpindleRamp::Idle { rpm } => {
                self.current_rpm = *rpm;
            }
            SpindleRamp::Ramping {
                start_rpm,
                target_rpm,
                elapsed,
                duration,
            } => {
                *elapsed += dt;
                let u = (*elapsed / *duration).clamp(0.0, 1.0);
                self.current_rpm = ramp_rpm(*start_rpm, *target_rpm, u);
                if u >= 1.0 {
                    let final_rpm = *target_rpm;
                    self.current_rpm = final_rpm;
                    self.ramp = SpindleRamp::Idle { rpm: final_rpm };
                }
            }
        }

        // 2. Render spindle sample playback (spin-up -> seamless idle loop -> spin-down -> silence).
        let spindle_sample = match self.playback {
            SpindlePlayback::Stopped => 0.0,
            SpindlePlayback::SpinningUp {
                mut pos,
                rate,
                target_rpm,
            } => {
                let bank = get_bank(self.bank_id);
                let len = bank.spin_up.len();
                if len == 0 {
                    self.playback = SpindlePlayback::Running;
                    self.sample_idle_with_xfade()
                } else {
                    let su = sample_linear(&bank.spin_up, pos);
                    let progress = (pos / len as f64) as f32;
                    pos += rate;
                    if pos >= len as f64 {
                        self.playback = SpindlePlayback::Running;
                        self.sample_idle_with_xfade()
                    } else {
                        self.playback = SpindlePlayback::SpinningUp {
                            pos,
                            rate,
                            target_rpm,
                        };
                        // Equal-power crossfade into steady idle over the final 12% of spin-up.
                        if progress > 0.88 {
                            let idle = self.sample_idle_with_xfade();
                            let t = ((progress - 0.88) / 0.12).clamp(0.0, 1.0);
                            let angle = t * (PI * 0.5);
                            su * angle.cos() + idle * angle.sin()
                        } else {
                            su
                        }
                    }
                }
            }
            SpindlePlayback::Running => self.sample_idle_with_xfade(),
            SpindlePlayback::SpinningDown {
                mut pos,
                rate,
                mut xfade_rem,
                xfade_total,
            } => {
                let bank = get_bank(self.bank_id);
                let len = bank.spin_down.len();
                if len == 0 || pos >= len as f64 {
                    self.playback = SpindlePlayback::Stopped;
                    0.0
                } else {
                    let mut sd = sample_linear(&bank.spin_down, pos);
                    let progress = (pos / len as f64) as f32;
                    // Smooth cosine fade to exact silence over final 12% of spin-down.
                    if progress > 0.88 {
                        let t = ((progress - 0.88) / 0.12).clamp(0.0, 1.0);
                        sd *= 0.5 * (1.0 + (t * PI).cos());
                    }
                    pos += rate;
                    let out = if xfade_rem > 0 {
                        let idle = self.sample_idle_with_xfade();
                        let t = 1.0 - (xfade_rem as f32 / xfade_total.max(1) as f32);
                        let angle = t * (PI * 0.5);
                        xfade_rem -= 1;
                        idle * angle.cos() + sd * angle.sin()
                    } else {
                        sd
                    };
                    if pos >= len as f64 {
                        self.playback = SpindlePlayback::Stopped;
                    } else {
                        self.playback = SpindlePlayback::SpinningDown {
                            pos,
                            rate,
                            xfade_rem,
                            xfade_total,
                        };
                    }
                    out
                }
            }
        };

        // Smoothly slew chassis coupling parameters on live preset switches (~40 ms).
        let smooth_alpha = (dt / 0.04).min(1.0);
        self.cur_chassis_coupling +=
            (self.profile.chassis_coupling - self.cur_chassis_coupling) * smooth_alpha;
        self.cur_cage_ring_gain +=
            (self.profile.cage_ring_gain - self.cur_cage_ring_gain) * smooth_alpha;

        // 3. Render crisp voice-coil actuator recoil/braking seek clicks (v1 calibrated model).
        let mut seek_direct = 0.0_f32;
        let mut chassis_body_exc = 0.0_f32;
        let mut chassis_ring_exc = 0.0_f32;
        let mut any_seek_active = false;
        for v in &mut self.seek_voices {
            if !v.active {
                continue;
            }
            if v.delay_samples > 0 {
                v.delay_samples -= 1;
                continue;
            }
            if v.age_samples >= v.total_samples {
                v.active = false;
                continue;
            }
            any_seek_active = true;

            let t = v.age_samples as f32 * dt;
            let env_body = (-t * v.body_decay).exp();
            let env_click = (-t * v.click_decay).exp();
            let env_attack = (-t * (v.click_decay * 1.45)).exp();

            let inst_body_hz = v.body_hz * (1.0 + 0.18 * (-t * 240.0).exp());
            v.phase_body = (v.phase_body + TAU * inst_body_hz * dt) % TAU;
            v.phase_click = (v.phase_click + TAU * v.click_hz * dt) % TAU;

            let rise = 1.0 - (-t * (v.click_decay * 12.0).min(4800.0)).exp();
            let force =
                v.amp * ((v.total_samples - v.age_samples) as f32 * dt / 0.002).min(1.0);
            let body_tone = v.phase_body.sin() * env_body * rise;
            let click_tone = (v.phase_click.sin()
                + 0.30 * (TAU * v.click_hz * 1.49 * t).sin())
                * env_click
                * rise;
            let impact_noise = self.rng.next_bipolar() * env_attack * v.noise_mix;

            seek_direct +=
                force * (0.14 * body_tone + 0.56 * click_tone + 0.52 * impact_noise * rise);
            chassis_body_exc += force
                * (0.68 * body_tone + 0.36 * impact_noise)
                * v.cage_drive
                * self.cur_chassis_coupling;
            chassis_ring_exc += force
                * (0.52 * click_tone + 0.42 * impact_noise)
                * v.ring_drive
                * self.cur_cage_ring_gain;

            v.age_samples += 1;
        }
        let chassis_out =
            self.chassis
                .process(chassis_body_exc, chassis_ring_exc, self.sample_rate);
        let seek_filtered =
            self.enclosure_lpf
                .process_lowpass(seek_direct, 6100.0, 0.707, self.sample_rate);
        let seek_sum = seek_filtered + chassis_out;

        // 4. Render active real mechanical head-park sample voices.
        let mut park_sum = 0.0_f32;
        for v in &mut self.sample_voices {
            if !v.active {
                continue;
            }
            if v.delay_samples > 0 {
                v.delay_samples -= 1;
                continue;
            }
            let bank = get_bank(v.bank_id);
            let buf = &bank.head_park;
            if v.pos >= buf.len() as f64 {
                v.active = false;
                continue;
            }
            park_sum += sample_linear(buf, v.pos) * v.gain;
            v.pos += v.rate;
            if v.pos >= buf.len() as f64 {
                v.active = false;
            }
        }

        // 5. Mix spindle + crisp seeks + head-park, block DC, and apply gentle soft ceiling.
        let raw = spindle_sample * self.spindle_volume + seek_sum + park_sum;
        if !any_seek_active
            && park_sum == 0.0
            && spindle_sample == 0.0
            && matches!(self.playback, SpindlePlayback::Stopped)
        {
            let blocked = self.dc_blocker.process(raw);
            if blocked.abs() < 1e-6 {
                return 0.0;
            }
            return blocked * self.master_volume;
        }
        let centered = self.dc_blocker.process(raw) * self.master_volume;
        soft_limit(centered)
    }
}

/// Transparent soft limiter: strictly linear below 0.85, smoothly saturates toward ±0.98.
#[inline]
fn soft_limit(x: f32) -> f32 {
    let ax = x.abs();
    if ax <= 0.85 {
        x
    } else {
        let excess = (ax - 0.85) / 0.13;
        let limited = 0.85 + 0.13 * excess.tanh();
        limited.copysign(x)
    }
}

/// Streaming 16-bit PCM mono WAV writer.
pub struct WavRecorder {
    writer: BufWriter<File>,
    sample_rate: u32,
    samples_written: u32,
}

impl WavRecorder {
    pub fn create(path: impl AsRef<Path>, sample_rate: u32) -> io::Result<Self> {
        let file = File::create(path)?;
        let mut writer = BufWriter::new(file);
        write_wav_header(&mut writer, sample_rate, 0)?;
        Ok(Self {
            writer,
            sample_rate,
            samples_written: 0,
        })
    }

    pub fn write_sample(&mut self, sample: f32) -> io::Result<()> {
        let clamped = sample.clamp(-1.0, 1.0);
        let pcm = (clamped * i16::MAX as f32).round() as i16;
        self.writer.write_all(&pcm.to_le_bytes())?;
        self.samples_written = self.samples_written.saturating_add(1);
        Ok(())
    }

    pub fn finalize(&mut self) -> io::Result<()> {
        self.writer.flush()?;
        let data_bytes = self.samples_written.saturating_mul(2);
        let file = self.writer.get_mut();
        file.seek(SeekFrom::Start(0))?;
        write_wav_header(file, self.sample_rate, data_bytes)?;
        file.seek(SeekFrom::End(0))?;
        file.flush()
    }
}

impl Drop for WavRecorder {
    fn drop(&mut self) {
        let _ = self.finalize();
    }
}

fn write_wav_header<W: Write>(w: &mut W, sample_rate: u32, data_bytes: u32) -> io::Result<()> {
    let riff_size = 36u32.saturating_add(data_bytes);
    let byte_rate = sample_rate * 2;
    w.write_all(b"RIFF")?;
    w.write_all(&riff_size.to_le_bytes())?;
    w.write_all(b"WAVE")?;
    w.write_all(b"fmt ")?;
    w.write_all(&16u32.to_le_bytes())?; // PCM fmt chunk size
    w.write_all(&1u16.to_le_bytes())?; // PCM format
    w.write_all(&1u16.to_le_bytes())?; // Mono
    w.write_all(&sample_rate.to_le_bytes())?;
    w.write_all(&byte_rate.to_le_bytes())?;
    w.write_all(&2u16.to_le_bytes())?; // Block align
    w.write_all(&16u16.to_le_bytes())?; // Bits per sample
    w.write_all(b"data")?;
    w.write_all(&data_bytes.to_le_bytes())?;
    Ok(())
}

/// Handle to send mechanical events to the live audio engine.
#[derive(Clone)]
pub struct AudioHandle {
    tx: Option<Sender<MechanicalEvent>>,
}

impl AudioHandle {
    pub fn disabled() -> Self {
        Self { tx: None }
    }

    pub fn send(&self, event: MechanicalEvent) {
        if let Some(tx) = &self.tx {
            let _ = tx.try_send(event);
        }
    }

    pub fn send_all(&self, events: &[MechanicalEvent]) {
        for &ev in events {
            self.send(ev);
        }
    }
}

/// Live audio output manager (keeps the `cpal` stream alive while running).
pub struct LiveAudio {
    stream: Option<cpal::Stream>,
    wav_stop: Option<Arc<AtomicBool>>,
    wav_thread: Option<JoinHandle<()>>,
    recorder: Option<Arc<Mutex<WavRecorder>>>,
    pub handle: AudioHandle,
    pub backend_info: String,
}

impl LiveAudio {
    pub fn start(
        profile: AcousticProfile,
        master_volume: f32,
        spindle_volume: f32,
        enable_speakers: bool,
        wav_out: Option<&Path>,
    ) -> Self {
        if !enable_speakers && wav_out.is_none() {
            return Self {
                stream: None,
                wav_stop: None,
                wav_thread: None,
                recorder: None,
                handle: AudioHandle::disabled(),
                backend_info: "disabled".to_string(),
            };
        }

        let (tx, rx) = crossbeam_channel::bounded::<MechanicalEvent>(1024);
        let handle = AudioHandle { tx: Some(tx) };

        if !enable_speakers {
            // Headless WAV recording thread (no speaker output requested).
            if let Some(wav_path) = wav_out {
                if let Ok(rec) = WavRecorder::create(wav_path, 44_100) {
                    let rec = Arc::new(Mutex::new(rec));
                    let rec_bg = Arc::clone(&rec);
                    let stop_flag = Arc::new(AtomicBool::new(false));
                    let stop_bg = Arc::clone(&stop_flag);
                    let thread_handle = std::thread::spawn(move || {
                        let mut synth = HddSynth::new(44_100.0, profile, master_volume, spindle_volume);
                        let chunk = 441usize; // 10 ms chunks
                        let mut deadline = std::time::Instant::now();
                        while !stop_bg.load(Ordering::Relaxed) {
                            drain_events(&rx, &mut synth);
                            if let Ok(mut guard) = rec_bg.lock() {
                                for _ in 0..chunk {
                                    let s = synth.next_sample();
                                    let _ = guard.write_sample(s);
                                }
                            }
                            deadline += std::time::Duration::from_millis(10);
                            std::thread::sleep(deadline.saturating_duration_since(std::time::Instant::now()));
                        }
                    });
                    return Self {
                        stream: None,
                        wav_stop: Some(stop_flag),
                        wav_thread: Some(thread_handle),
                        recorder: Some(rec),
                        handle,
                        backend_info: format!("wav-only ({})", wav_path.display()),
                    };
                }
            }
            return Self {
                stream: None,
                wav_stop: None,
                wav_thread: None,
                recorder: None,
                handle: AudioHandle::disabled(),
                backend_info: "disabled".to_string(),
            };
        }

        let host = cpal::default_host();
        let Some(device) = host.default_output_device() else {
            return Self {
                stream: None,
                wav_stop: None,
                wav_thread: None,
                recorder: None,
                handle: AudioHandle::disabled(),
                backend_info: "no default audio output device found (continuing silently)"
                    .to_string(),
            };
        };

        let Ok(default_cfg) = device.default_output_config() else {
            return Self {
                stream: None,
                wav_stop: None,
                wav_thread: None,
                recorder: None,
                handle: AudioHandle::disabled(),
                backend_info: "could not query audio device config (continuing silently)"
                    .to_string(),
            };
        };

        let sample_rate = default_cfg.sample_rate().0;
        let channels = default_cfg.channels() as usize;
        let device_name = device.name().unwrap_or_else(|_| "default".to_string());
        let recorder = wav_out
            .and_then(|p| WavRecorder::create(p, sample_rate).ok())
            .map(|r| Arc::new(Mutex::new(r)));

        let synth = HddSynth::new(sample_rate as f32, profile, master_volume, spindle_volume);
        let stream_result = build_cpal_stream(
            &device,
            &default_cfg,
            channels,
            rx,
            synth,
            recorder.clone(),
        );

        match stream_result {
            Ok(stream) => {
                if let Err(err) = stream.play() {
                    return Self {
                        stream: None,
                        wav_stop: None,
                        wav_thread: None,
                        recorder,
                        handle: AudioHandle::disabled(),
                        backend_info: format!("audio start failed ({err}); continuing silently"),
                    };
                }
                Self {
                    stream: Some(stream),
                    wav_stop: None,
                    wav_thread: None,
                    recorder,
                    handle,
                    backend_info: format!("{device_name} @ {sample_rate} Hz ({channels} ch)"),
                }
            }
            Err(err) => Self {
                stream: None,
                wav_stop: None,
                wav_thread: None,
                recorder,
                handle: AudioHandle::disabled(),
                backend_info: format!("audio stream init failed ({err}); continuing silently"),
            },
        }
    }

    /// Stop active audio playback/recording before finalizing the WAV header.
    pub fn stop_and_flush(&mut self) {
        // Drop the cpal stream first so its callback stops writing samples.
        drop(self.stream.take());
        // Stop and join the headless WAV thread if active.
        if let Some(flag) = self.wav_stop.take() {
            flag.store(true, Ordering::SeqCst);
        }
        if let Some(handle) = self.wav_thread.take() {
            let _ = handle.join();
        }
        if let Some(rec) = &self.recorder {
            if let Ok(mut guard) = rec.lock() {
                let _ = guard.finalize();
            }
        }
    }
}

impl Drop for LiveAudio {
    fn drop(&mut self) {
        self.stop_and_flush();
    }
}

fn drain_events(rx: &Receiver<MechanicalEvent>, synth: &mut HddSynth) {
    while let Ok(ev) = rx.try_recv() {
        synth.apply_event(ev);
    }
}

fn build_cpal_stream(
    device: &cpal::Device,
    config: &cpal::SupportedStreamConfig,
    channels: usize,
    rx: Receiver<MechanicalEvent>,
    mut synth: HddSynth,
    recorder: Option<Arc<Mutex<WavRecorder>>>,
) -> Result<cpal::Stream, cpal::BuildStreamError> {
    let err_fn = |err| eprintln!("[audio] stream error: {err}");
    match config.sample_format() {
        cpal::SampleFormat::F32 => device.build_output_stream(
            &config.config(),
            move |data: &mut [f32], _| {
                drain_events(&rx, &mut synth);
                let mut rec_guard = recorder.as_ref().and_then(|r| r.try_lock().ok());
                for frame in data.chunks_mut(channels) {
                    let s = synth.next_sample();
                    if let Some(rec) = rec_guard.as_mut() {
                        let _ = rec.write_sample(s);
                    }
                    for ch in frame.iter_mut() {
                        *ch = s;
                    }
                }
            },
            err_fn,
            None,
        ),
        cpal::SampleFormat::I16 => device.build_output_stream(
            &config.config(),
            move |data: &mut [i16], _| {
                drain_events(&rx, &mut synth);
                let mut rec_guard = recorder.as_ref().and_then(|r| r.try_lock().ok());
                for frame in data.chunks_mut(channels) {
                    let s = synth.next_sample();
                    if let Some(rec) = rec_guard.as_mut() {
                        let _ = rec.write_sample(s);
                    }
                    let pcm = (s.clamp(-1.0, 1.0) * i16::MAX as f32) as i16;
                    for ch in frame.iter_mut() {
                        *ch = pcm;
                    }
                }
            },
            err_fn,
            None,
        ),
        cpal::SampleFormat::U16 => device.build_output_stream(
            &config.config(),
            move |data: &mut [u16], _| {
                drain_events(&rx, &mut synth);
                let mut rec_guard = recorder.as_ref().and_then(|r| r.try_lock().ok());
                for frame in data.chunks_mut(channels) {
                    let s = synth.next_sample();
                    if let Some(rec) = rec_guard.as_mut() {
                        let _ = rec.write_sample(s);
                    }
                    let u = ((s.clamp(-1.0, 1.0) * 0.5 + 0.5) * u16::MAX as f32) as u16;
                    for ch in frame.iter_mut() {
                        *ch = u;
                    }
                }
            },
            err_fn,
            None,
        ),
        _ => device.build_output_stream(
            &config.config(),
            move |data: &mut [f32], _| {
                drain_events(&rx, &mut synth);
                for frame in data.chunks_mut(channels) {
                    let s = synth.next_sample();
                    for ch in frame.iter_mut() {
                        *ch = s;
                    }
                }
            },
            err_fn,
            None,
        ),
    }
}

/// Offline acoustic test / showcase WAV renderer.
///
/// Renders: spin-up -> idle hum -> rapid short defrag seeks -> medium seeks ->
/// long full-stroke seeks -> head park & spin-down.
pub fn render_demo_wav(
    path: impl AsRef<Path>,
    profile: AcousticProfile,
    rpm: f64,
    master_volume: f32,
    spindle_volume: f32,
) -> io::Result<DemoRenderSummary> {
    let sample_rate = 44_100u32;
    let mut synth = HddSynth::new(sample_rate as f32, profile, master_volume, spindle_volume);
    let mut wav = WavRecorder::create(path, sample_rate)?;

    let render_segment = |secs: f32, s: &mut HddSynth, w: &mut WavRecorder| -> io::Result<(f32, f32)> {
        let count = (secs * sample_rate as f32) as usize;
        let mut sum_sq = 0.0f64;
        let mut peak = 0.0f32;
        for _ in 0..count {
            let v = s.next_sample();
            w.write_sample(v)?;
            sum_sq += (v as f64) * (v as f64);
            peak = peak.max(v.abs());
        }
        let rms = (sum_sq / count.max(1) as f64).sqrt() as f32;
        Ok((rms, peak))
    };

    // 1. Spin-up (3.0 s)
    synth.apply_event(MechanicalEvent::SpinUp {
        target_rpm: rpm,
        duration_secs: 2.8,
    });
    let (spin_up_rms, spin_up_peak) = render_segment(3.0, &mut synth, &mut wav)?;

    // 2. Idle spinning (1.0 s)
    let (idle_rms, idle_peak) = render_segment(1.0, &mut synth, &mut wav)?;

    // 3. Rapid short defrag seeks (1.5 s)
    let mut short_sum_sq = 0.0f64;
    let mut short_peak = 0.0f32;
    let mut short_samples = 0usize;
    for i in 0..30 {
        synth.apply_event(MechanicalEvent::Seek {
            distance_cylinders: 2 + (i % 5) as u32,
            distance_fraction: 0.002,
            duration_ms: 1.6,
            velocity_norm: 0.16,
        });
        let step_samples = (0.048 * sample_rate as f32) as usize;
        for _ in 0..step_samples {
            let v = synth.next_sample();
            wav.write_sample(v)?;
            short_sum_sq += (v as f64) * (v as f64);
            short_peak = short_peak.max(v.abs());
            short_samples += 1;
        }
    }
    let short_seek_rms = (short_sum_sq / short_samples.max(1) as f64).sqrt() as f32;

    // 4. Long / full-stroke seeks (1.5 s)
    let mut long_sum_sq = 0.0f64;
    let mut long_peak = 0.0f32;
    let mut long_samples = 0usize;
    for _ in 0..10 {
        synth.apply_event(MechanicalEvent::Seek {
            distance_cylinders: 12_000,
            distance_fraction: 0.85,
            duration_ms: 16.5,
            velocity_norm: 0.96,
        });
        let step_samples = (0.15 * sample_rate as f32) as usize;
        for _ in 0..step_samples {
            let v = synth.next_sample();
            wav.write_sample(v)?;
            long_sum_sq += (v as f64) * (v as f64);
            long_peak = long_peak.max(v.abs());
            long_samples += 1;
        }
    }
    let long_seek_rms = (long_sum_sq / long_samples.max(1) as f64).sqrt() as f32;

    // 5. Head park & spin-down (2.5 s)
    synth.apply_event(MechanicalEvent::HeadPark);
    synth.apply_event(MechanicalEvent::SpinDown {
        from_rpm: rpm,
        duration_secs: 2.2,
    });
    let (spin_down_rms, spin_down_peak) = render_segment(2.5, &mut synth, &mut wav)?;

    wav.finalize()?;

    Ok(DemoRenderSummary {
        sample_rate,
        spin_up_rms,
        spin_up_peak,
        idle_rms,
        idle_peak,
        short_seek_rms,
        short_seek_peak: short_peak,
        long_seek_rms,
        long_seek_peak: long_peak,
        spin_down_rms,
        spin_down_peak,
    })
}

#[derive(Debug, Clone, Copy)]
pub struct DemoRenderSummary {
    pub sample_rate: u32,
    pub spin_up_rms: f32,
    pub spin_up_peak: f32,
    pub idle_rms: f32,
    pub idle_peak: f32,
    pub short_seek_rms: f32,
    pub short_seek_peak: f32,
    pub long_seek_rms: f32,
    pub long_seek_peak: f32,
    pub spin_down_rms: f32,
    pub spin_down_peak: f32,
}
