use std::f32::consts::TAU;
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

/// Fast deterministic xorshift32 PRNG for audio-thread noise and subtle per-seek variation.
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

    /// Uniform float in `[-1.0, 1.0]`.
    #[inline]
    fn next_bipolar(&mut self) -> f32 {
        (self.next_u32() as f32 / u32::MAX as f32) * 2.0 - 1.0
    }
}

/// Zero-delay-feedback (Cytomic TPT) 2-pole state-variable filter.
///
/// Unconditionally stable across all frequencies up to Nyquist and all Q values,
/// making it safe for continuous RPM sweeps, live preset switches, and high-Q
/// stamped-steel chassis modal resonances.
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
        let g = (std::f32::consts::PI * fc / sample_rate).tan();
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

    /// Bandpass output normalized to unity peak gain (0 dB) at `freq_hz`.
    #[inline]
    fn process_bandpass(&mut self, input: f32, freq_hz: f32, q: f32, sample_rate: f32) -> f32 {
        self.process_lp_bp(input, freq_hz, q, sample_rate).1
    }

    /// 2-pole lowpass output with unity DC gain.
    #[inline]
    fn process_lowpass(&mut self, input: f32, freq_hz: f32, q: f32, sample_rate: f32) -> f32 {
        self.process_lp_bp(input, freq_hz, q, sample_rate).0
    }
}

/// First-order DC blocker (~22 Hz highpass) to keep chassis low-end centered.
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

/// 2000s stamped-steel 3.5" drive-cage and ATX PC chassis modal resonance bank.
///
/// Models rigid 4-screw structure-borne coupling from the die-cast HDD baseplate
/// into the steel drive bay and tower panels:
/// - ~198 Hz: ATX steel side-panel / frame drumming mode
/// - ~360 Hz: 3.5" stamped-steel drive-cage flex mode
/// - ~628 Hz: drive-bay bracket / screw-mount structural mode
/// - ~1324 Hz: subtle sheet-metal cage ring excited by hard seek recoil & head-park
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
        body_hz: 500.0,
        click_hz: 2200.0,
        body_decay: 180.0,
        click_decay: 700.0,
        noise_mix: 0.4,
        cage_drive: 0.6,
        ring_drive: 0.15,
        phase_body: 0.0,
        phase_click: 0.0,
    };
}

/// Pure DSP hard-drive sound synthesizer (no I/O, real-time safe).
///
/// Models structure-borne mechanical vibration (spindle motor harmonics,
/// pre-FDB ball-bearing whine, low-frequency bearing-roughness rumble, and
/// voice-coil actuator recoil/braking impulses) coupled into a 2000s
/// stamped-steel drive-cage and ATX PC chassis modal filter bank.
pub struct HddSynth {
    sample_rate: f32,
    noise_density_scale: f32,
    profile: AcousticProfile,
    /// Smoothed continuous timbre parameters so live preset switches are click-free.
    cur_whine_gain: f32,
    cur_whine_harmonic: f32,
    cur_whine_harmonic_2: f32,
    cur_rumble_gain: f32,
    cur_chassis_coupling: f32,
    cur_cage_ring_gain: f32,
    master_volume: f32,
    spindle_volume: f32,
    spindle: SpindleRamp,
    phase_fund: f32,
    phase_whine1: f32,
    phase_whine2: f32,
    rumble_svf: TptSvf,
    roughness_svf: TptSvf,
    bearing_svf: TptSvf,
    air_svf: TptSvf,
    cur_bearing_gain: f32,
    cur_shaft_gain: f32,
    cur_air_gain: f32,
    cur_bearing_hz: f32,
    unpark_slot: Option<usize>,
    chassis: ChassisResonatorBank,
    enclosure_lpf: TptSvf,
    dc_blocker: DcBlocker,
    rng: FastRng,
    voices: [TransientVoice; 32],
    next_voice: usize,
}

impl HddSynth {
    pub fn new(
        sample_rate: f32,
        profile: AcousticProfile,
        master_volume: f32,
        spindle_volume: f32,
    ) -> Self {
        let sr = sample_rate.max(8000.0);
        Self {
            sample_rate: sr,
            noise_density_scale: (sr / 48_000.0).sqrt(),
            profile,
            cur_whine_gain: profile.whine_gain,
            cur_whine_harmonic: profile.whine_harmonic,
            cur_whine_harmonic_2: profile.whine_harmonic_2,
            cur_rumble_gain: profile.rumble_gain,
            cur_chassis_coupling: profile.chassis_coupling,
            cur_cage_ring_gain: profile.cage_ring_gain,
            master_volume: master_volume.clamp(0.0, 2.0),
            spindle_volume: spindle_volume.clamp(0.0, 2.0),
            spindle: SpindleRamp::Idle { rpm: 0.0 },
            phase_fund: 0.0,
            phase_whine1: 0.0,
            phase_whine2: 0.0,
            rumble_svf: TptSvf::new(),
            roughness_svf: TptSvf::new(),
            bearing_svf: TptSvf::new(),
            air_svf: TptSvf::new(),
            cur_bearing_gain: profile.bearing_gain,
            cur_shaft_gain: profile.shaft_gain,
            cur_air_gain: profile.air_gain,
            cur_bearing_hz: profile.bearing_hz,
            unpark_slot: None,
            chassis: ChassisResonatorBank::new(),
            enclosure_lpf: TptSvf::new(),
            dc_blocker: DcBlocker::new(sr),
            rng: FastRng::new(0x5A17_C0DE),
            voices: [TransientVoice::EMPTY; 32],
            next_voice: 0,
        }
    }

    pub fn profile(&self) -> AcousticProfile {
        self.profile
    }

    pub fn current_rpm(&self) -> f32 {
        match self.spindle {
            SpindleRamp::Idle { rpm } => rpm,
            SpindleRamp::Ramping {
                start_rpm,
                target_rpm,
                elapsed,
                duration,
            } => {
                let u = (elapsed / duration.max(0.01)).clamp(0.0, 1.0);
                ramp_rpm(start_rpm, target_rpm, u)
            }
        }
    }

    pub fn apply_event(&mut self, event: MechanicalEvent) {
        match event {
            MechanicalEvent::SpinUp {
                target_rpm,
                duration_secs,
            } => {
                let cur = self.current_rpm();
                self.spindle = SpindleRamp::Ramping {
                    start_rpm: cur,
                    target_rpm: target_rpm as f32,
                    elapsed: 0.0,
                    duration: duration_secs.max(0.1) as f32,
                };
                // Brushless motor startup torque pulse + head unpark click near full speed.
                self.spawn_voice(TransientVoice {
                    active: true,
                    delay_samples: 0,
                    age_samples: 0,
                    total_samples: (self.sample_rate * 0.048) as u32,
                    amp: 0.30 * self.profile.seek_gain,
                    body_hz: 165.0,
                    click_hz: 920.0,
                    body_decay: 55.0,
                    click_decay: 260.0,
                    noise_mix: 0.25,
                    cage_drive: 0.95,
                    ring_drive: 0.12,
                    phase_body: 0.0,
                    phase_click: 0.0,
                });
                let unpark_slot = self.next_voice;
                let unpark_delay = (self.sample_rate * (duration_secs as f32 * 0.85)) as u32;
                self.spawn_voice(TransientVoice {
                    active: true,
                    delay_samples: unpark_delay,
                    age_samples: 0,
                    total_samples: (self.sample_rate * 0.030) as u32,
                    amp: 0.38 * self.profile.seek_gain,
                    body_hz: self.profile.seek_body_hz * 0.9,
                    click_hz: self.profile.seek_click_hz * 0.95,
                    body_decay: 135.0,
                    click_decay: 520.0,
                    noise_mix: 0.28,
                    cage_drive: 0.75,
                    ring_drive: 0.35,
                    phase_body: 0.0,
                    phase_click: 0.0,
                });
                self.unpark_slot = Some(unpark_slot);
            }
            MechanicalEvent::SpinDown {
                from_rpm: _,
                duration_secs,
            } => {
                if let Some(slot) = self.unpark_slot.take() {
                    if self.voices[slot].delay_samples > 0 {
                        self.voices[slot].active = false;
                    }
                }
                let cur = self.current_rpm();
                self.spindle = SpindleRamp::Ramping {
                    start_rpm: cur,
                    target_rpm: 0.0,
                    elapsed: 0.0,
                    duration: duration_secs.max(0.1) as f32,
                };
            }
            MechanicalEvent::Seek {
                distance_cylinders: _,
                distance_fraction,
                duration_ms,
                velocity_norm,
            } => {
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
                self.spawn_voice(TransientVoice {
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
                    self.spawn_voice(TransientVoice {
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
            MechanicalEvent::HeadPark => {
                // Distinct two-stage head-park ramp clunk + latch snap with steel-cage ring.
                self.spawn_voice(TransientVoice {
                    active: true,
                    delay_samples: 0,
                    age_samples: 0,
                    total_samples: (self.sample_rate * 0.055) as u32,
                    amp: 0.38 * self.profile.seek_gain,
                    body_hz: 460.0,
                    click_hz: 940.0,
                    body_decay: 65.0,
                    click_decay: 290.0,
                    noise_mix: 0.38,
                    cage_drive: 1.25,
                    ring_drive: 0.65,
                    phase_body: 0.0,
                    phase_click: 0.0,
                });
                self.spawn_voice(TransientVoice {
                    active: true,
                    delay_samples: (self.sample_rate * 0.018) as u32,
                    age_samples: 0,
                    total_samples: (self.sample_rate * 0.065) as u32,
                    amp: 1.18 * self.profile.seek_gain,
                    body_hz: 930.0,
                    click_hz: 1846.0,
                    body_decay: 130.0,
                    click_decay: 70.0,
                    noise_mix: 0.55,
                    cage_drive: 0.85,
                    ring_drive: 0.80,
                    phase_body: 0.0,
                    phase_click: 0.0,
                });
            }
            MechanicalEvent::SwitchProfile {
                profile,
                target_rpm,
                ramp_secs,
            } => {
                self.profile = profile;
                // Only smoothly ramp RPM if the spindle is currently spinning or spinning up.
                let should_ramp = match self.spindle {
                    SpindleRamp::Idle { rpm } => rpm > 5.0,
                    SpindleRamp::Ramping { target_rpm: t, .. } => t > 5.0,
                };
                if should_ramp {
                    let cur = self.current_rpm();
                    let target = target_rpm as f32;
                    if (cur - target).abs() > 1.0 {
                        self.spindle = SpindleRamp::Ramping {
                            start_rpm: cur,
                            target_rpm: target,
                            elapsed: 0.0,
                            duration: ramp_secs.max(0.05) as f32,
                        };
                    }
                }
            }
        }
    }

    fn spawn_voice(&mut self, voice: TransientVoice) {
        if self.unpark_slot == Some(self.next_voice) {
            self.unpark_slot = None;
        }
        self.voices[self.next_voice] = voice;
        self.next_voice = (self.next_voice + 1) % self.voices.len();
    }

    /// Generate the next mono sample in `[-1.0, 1.0]`.
    pub fn next_sample(&mut self) -> f32 {
        let dt = 1.0 / self.sample_rate;

        // Advance spindle ramp.
        let rpm = match &mut self.spindle {
            SpindleRamp::Idle { rpm } => *rpm,
            SpindleRamp::Ramping {
                start_rpm,
                target_rpm,
                elapsed,
                duration,
            } => {
                *elapsed += dt;
                if *elapsed >= *duration {
                    let final_rpm = *target_rpm;
                    self.spindle = SpindleRamp::Idle { rpm: final_rpm };
                    final_rpm
                } else {
                    let u = (*elapsed / *duration).clamp(0.0, 1.0);
                    ramp_rpm(*start_rpm, *target_rpm, u)
                }
            }
        };

        let mut direct_mix = 0.0f32;
        let mut chassis_body_exc = 0.0f32;
        let mut chassis_ring_exc = 0.0f32;
        let white = self.rng.next_bipolar() * self.noise_density_scale;

        // Smoothly slew continuous timbre parameters (~40 ms time constant)
        // so live preset switches crossfade without clicks or pops.
        let smooth_alpha = (dt / 0.04).min(1.0);
        self.cur_whine_gain += (self.profile.whine_gain - self.cur_whine_gain) * smooth_alpha;
        self.cur_whine_harmonic +=
            (self.profile.whine_harmonic - self.cur_whine_harmonic) * smooth_alpha;
        self.cur_whine_harmonic_2 +=
            (self.profile.whine_harmonic_2 - self.cur_whine_harmonic_2) * smooth_alpha;
        self.cur_rumble_gain += (self.profile.rumble_gain - self.cur_rumble_gain) * smooth_alpha;
        self.cur_chassis_coupling +=
            (self.profile.chassis_coupling - self.cur_chassis_coupling) * smooth_alpha;
        self.cur_cage_ring_gain +=
            (self.profile.cage_ring_gain - self.cur_cage_ring_gain) * smooth_alpha;

        self.cur_shaft_gain += (self.profile.shaft_gain - self.cur_shaft_gain) * smooth_alpha;
        self.cur_air_gain += (self.profile.air_gain - self.cur_air_gain) * smooth_alpha;
        self.cur_bearing_hz += (self.profile.bearing_hz - self.cur_bearing_hz) * smooth_alpha;
        self.cur_bearing_gain += (self.profile.bearing_gain - self.cur_bearing_gain) * smooth_alpha;
        // Rotating imbalance follows shaft phase. Broadband bearing excitation
        // rings the housing at a stationary pitch, also while RPM is changing.
        if rpm > 5.0 {
            let f0 = rpm / 60.0;
            let rpm_norm = (rpm / 7200.0).clamp(0.0, 1.5);
            let spin_env = rpm_norm.powf(1.25);

            self.phase_fund = (self.phase_fund + TAU * f0 * dt) % TAU;
            self.phase_whine1 =
                (self.phase_whine1 + TAU * f0 * self.cur_whine_harmonic * dt) % TAU;
            self.phase_whine2 =
                (self.phase_whine2 + TAU * f0 * self.cur_whine_harmonic_2 * dt) % TAU;

            // 3-phase brushless spindle motor harmonics (1x, 2x, 3x, 4x fundamental).
            let motor = self.cur_shaft_gain * (self.phase_fund.sin()
                + 0.045 * (2.0 * self.phase_fund).sin()
                + 0.020 * (3.0 * self.phase_fund).sin());
            let am = 0.92 + 0.08 * self.phase_fund.sin();
            let whine = (self.phase_whine1.sin() + 0.55 * self.phase_whine2.sin()) * am;
            let bearing = self.bearing_svf.process_bandpass(
                white, self.cur_bearing_hz, 6.0, self.sample_rate,
            );
            let air = self.air_svf.process_bandpass(
                white, 4900.0, 0.75, self.sample_rate,
            );

            // Low-frequency bearing-roughness mechanical rumble (strictly below ~420 Hz).
            let rumble_freq = (85.0 + 115.0 * rpm_norm).clamp(70.0, 260.0);
            let rumble = self
                .rumble_svf
                .process_bandpass(white, rumble_freq, 2.4, self.sample_rate);
            let rough_cutoff = (160.0 + 180.0 * rpm_norm).clamp(120.0, 420.0);
            let rough_mod = 0.85 + 0.15 * (2.0 * self.phase_fund).sin();
            let roughness = self
                .roughness_svf
                .process_lowpass(white, rough_cutoff, 0.9, self.sample_rate)
                * rough_mod;

            // Subtle mechanical shaft/mount resonance emphasis passing through ~2800 RPM.
            let res_bump = 1.0 + 0.35 * (-((rpm - 2800.0) / 700.0).powi(2)).exp();

            // Direct sealed-drive radiation (motor fundamental + tonal bearing whine + subtle rumble).
            let spindle_direct = spin_env
                * (motor * 0.14 * res_bump
                    + whine * self.cur_whine_gain
                    + bearing * self.cur_bearing_gain * am
                    + air * self.cur_air_gain * rpm_norm
                    + rumble * self.cur_rumble_gain * 0.16 * res_bump);
            direct_mix += spindle_direct * self.spindle_volume;

            // Structure-borne vibration coupled through the 4 mounting screws into the steel cage.
            let spindle_mech = spin_env
                * (motor * 0.14 * res_bump
                    + rumble * self.cur_rumble_gain * 0.52 * res_bump
                    + roughness * self.cur_rumble_gain * 0.18);
            chassis_body_exc += spindle_mech * self.cur_chassis_coupling * self.spindle_volume;
        }

        // 2. Polyphonic voice-coil actuator recoil/braking impulses & head-park transients.
        for v in &mut self.voices {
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

            let t = v.age_samples as f32 * dt;
            let env_body = (-t * v.body_decay).exp();
            let env_click = (-t * v.click_decay).exp();
            let env_attack = (-t * (v.click_decay * 1.45)).exp();

            // Subtle downward pitch drop on the initial recoil makes mechanical clacks feel weighty.
            let inst_body_hz = v.body_hz * (1.0 + 0.18 * (-t * 240.0).exp());
            v.phase_body = (v.phase_body + TAU * inst_body_hz * dt) % TAU;
            v.phase_click = (v.phase_click + TAU * v.click_hz * dt) % TAU;

            // The short force rise avoids a digital step. The impact excites a
            // second housing mode as well as the dominant measured click band.
            let rise = 1.0 - (-t * (v.click_decay * 12.0).min(4800.0)).exp();
            let force = v.amp * ((v.total_samples - v.age_samples) as f32 * dt / 0.002).min(1.0);
            let body_tone = v.phase_body.sin() * env_body * rise;
            let click_tone = (v.phase_click.sin() + 0.30 * (TAU * v.click_hz * 1.49 * t).sin()) * env_click * rise;
            let impact_noise = self.rng.next_bipolar() * env_attack * v.noise_mix;

            // Direct damped mechanical transient (no raw unfiltered white noise in output).
            direct_mix += force * (0.14 * body_tone + 0.56 * click_tone + 0.52 * impact_noise * rise);

            // Structure-borne recoil excitation into the stamped-steel drive cage & chassis modes.
            chassis_body_exc +=
                force * (0.68 * body_tone + 0.36 * impact_noise) * v.cage_drive * self.cur_chassis_coupling;
            chassis_ring_exc +=
                force * (0.52 * click_tone + 0.42 * impact_noise) * v.ring_drive * self.cur_cage_ring_gain;

            v.age_samples += 1;
        }

        // 3. Coupled 2000s stamped-steel drive-cage / PC chassis modal filter bank + sealed
        //    enclosure high-frequency rolloff + DC blocker + soft limiter.
        let chassis_out = self
            .chassis
            .process(chassis_body_exc, chassis_ring_exc, self.sample_rate);
        let direct_filtered = self
            .enclosure_lpf
            .process_lowpass(direct_mix, 6100.0, 0.707, self.sample_rate);
        let combined = self.dc_blocker.process(direct_filtered + chassis_out);

        // Master gain + gentle tanh soft-limiter so rapid seeks never digitally clip.
        (combined * self.master_volume).tanh()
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
