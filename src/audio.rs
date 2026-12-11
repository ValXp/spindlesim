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
enum VoiceKind {
    Seek(usize),
    HeadPark,
}

#[derive(Clone, Copy)]
struct SampleVoice {
    active: bool,
    bank_id: SampleBankId,
    kind: VoiceKind,
    delay_samples: u32,
    pos: f64,
    rate: f64,
    gain: f32,
}

impl SampleVoice {
    const EMPTY: Self = Self {
        active: false,
        bank_id: SampleBankId::BankA,
        kind: VoiceKind::Seek(0),
        delay_samples: 0,
        pos: 0.0,
        rate: 1.0,
        gain: 0.0,
    };
}

const MAX_VOICES: usize = 12;

/// Real-sample-driven hard-drive sound engine (no I/O, real-time safe).
///
/// Plays embedded real recorded closed-case hard drive samples (spin-up,
/// seamlessly crossfaded steady idle hum, spin-down coast, multi-slice
/// mechanical seeks with organic pitch/velocity/timing variation, and real
/// mechanical head-park) driven dynamically by live disk I/O events.
pub struct HddSynth {
    sample_rate: f32,
    profile: AcousticProfile,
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
    voices: [SampleVoice; MAX_VOICES],
    last_seek_slice: usize,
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
            voices: [SampleVoice::EMPTY; MAX_VOICES],
            last_seek_slice: usize::MAX,
            dc_blocker: DcBlocker::new(sr),
            rng: FastRng::new(0x5A17_9C3D),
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
                // Cancel any pending delayed seek voices during shutdown.
                for v in &mut self.voices {
                    if v.active && v.delay_samples > 0 && matches!(v.kind, VoiceKind::Seek(_)) {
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

    fn allocate_voice(&mut self) -> usize {
        if let Some(idx) = self.voices.iter().position(|v| !v.active) {
            return idx;
        }
        // Steal the oldest active seek voice (prefer preserving HeadPark).
        let mut best_idx = 0;
        let mut best_pos = -1.0_f64;
        for (i, v) in self.voices.iter().enumerate() {
            if matches!(v.kind, VoiceKind::HeadPark) {
                continue;
            }
            if v.pos > best_pos {
                best_pos = v.pos;
                best_idx = i;
            }
        }
        best_idx
    }

    fn pick_seek_slice(&mut self, start: usize, end: usize) -> usize {
        let span = (end - start).max(1);
        let mut choice = start + (self.rng.next_u32() as usize % span);
        if span > 1 && choice == self.last_seek_slice {
            choice = start + ((choice - start + 1) % span);
        }
        self.last_seek_slice = choice;
        choice
    }

    fn trigger_seek(&mut self, distance_fraction: f32, duration_ms: f32, velocity_norm: f32) {
        let bank = get_bank(self.bank_id);
        let n_slices = bank.seeks.len();
        if n_slices == 0 {
            return;
        }

        let dist = distance_fraction.clamp(0.0, 1.0);
        let vel = velocity_norm.clamp(0.0, 1.0);

        // Select natural real-recording energy tier: short ticks, medium seeks, heavy full-stroke knocks.
        let (tier_lo, tier_hi) = if dist < 0.06 {
            (0, (n_slices / 3).max(1))
        } else if dist < 0.42 {
            (n_slices / 3, ((n_slices * 2) / 3).max(n_slices / 3 + 1))
        } else {
            ((n_slices * 2) / 3, n_slices)
        };
        let slice_idx = self.pick_seek_slice(tier_lo, tier_hi);

        // Count active seek voices for smooth dynamic density control during fast random I/O.
        let active_seeks = self
            .voices
            .iter()
            .filter(|v| v.active && matches!(v.kind, VoiceKind::Seek(_)))
            .count();
        let density_scale = 1.0 / (1.0 + 0.16 * active_seeks as f32);

        // Natural gain progression from light track-to-track ticks to heavy full-stroke knocks.
        let profile_scale = (self.profile.seek_gain / 0.72).clamp(0.65, 1.25);
        let base_gain = (0.34 + 0.48 * dist.powf(0.45) + 0.18 * vel) * profile_scale;
        let micro_gain = 1.0 + 0.08 * self.rng.next_bipolar();
        let gain = (base_gain * micro_gain * density_scale).clamp(0.18, 1.05);

        // Subtle organic pitch/rate variation (±6%, slightly deeper on full-stroke seeks).
        let base_rate = (bank.sample_rate as f64) / (self.sample_rate as f64);
        let dist_pitch = 1.03 - 0.07 * dist as f64;
        let pitch_jitter = 1.0 + 0.055 * (self.rng.next_bipolar() as f64);
        let rate = (base_rate * dist_pitch * pitch_jitter).clamp(0.1, 4.0);

        let slot = self.allocate_voice();
        self.voices[slot] = SampleVoice {
            active: true,
            bank_id: self.bank_id,
            kind: VoiceKind::Seek(slice_idx),
            delay_samples: 0,
            pos: 0.0,
            rate,
            gain,
        };

        // Long seeks have a distinct second mechanical braking/settling knock at the target cylinder.
        if dist >= 0.40 && duration_ms >= 9.0 {
            let brake_delay_s = (duration_ms.clamp(9.0, 22.0) * 0.56) / 1000.0;
            let brake_delay = (brake_delay_s * self.sample_rate).round() as u32;
            let brake_slice = self.pick_seek_slice(0, ((n_slices * 2) / 3).max(1));
            let brake_rate =
                (base_rate * (0.98 + 0.05 * self.rng.next_bipolar() as f64)).clamp(0.1, 4.0);
            let brake_slot = self.allocate_voice();
            self.voices[brake_slot] = SampleVoice {
                active: true,
                bank_id: self.bank_id,
                kind: VoiceKind::Seek(brake_slice),
                delay_samples: brake_delay,
                pos: 0.0,
                rate: brake_rate,
                gain: gain * 0.40,
            };
        }
    }

    fn trigger_head_park(&mut self) {
        let bank = get_bank(self.bank_id);
        if bank.head_park.is_empty() {
            return;
        }
        let base_rate = (bank.sample_rate as f64) / (self.sample_rate as f64);
        let rate = (base_rate * (1.0 + 0.025 * self.rng.next_bipolar() as f64)).clamp(0.1, 4.0);
        let slot = self.allocate_voice();
        self.voices[slot] = SampleVoice {
            active: true,
            bank_id: self.bank_id,
            kind: VoiceKind::HeadPark,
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

        // 3. Render active polyphonic real mechanical seek & head-park voices.
        let mut transient_sum = 0.0_f32;
        for v in &mut self.voices {
            if !v.active {
                continue;
            }
            if v.delay_samples > 0 {
                v.delay_samples -= 1;
                continue;
            }
            let bank = get_bank(v.bank_id);
            let buf: &[f32] = match v.kind {
                VoiceKind::Seek(idx) => {
                    if idx < bank.seeks.len() {
                        &bank.seeks[idx]
                    } else {
                        &[]
                    }
                }
                VoiceKind::HeadPark => &bank.head_park,
            };
            if v.pos >= buf.len() as f64 {
                v.active = false;
                continue;
            }
            transient_sum += sample_linear(buf, v.pos) * v.gain;
            v.pos += v.rate;
            if v.pos >= buf.len() as f64 {
                v.active = false;
            }
        }

        // 4. Mix spindle + transients, block DC, and apply gentle soft ceiling to prevent clipping.
        let raw = spindle_sample * self.spindle_volume + transient_sum;
        if raw == 0.0 && matches!(self.playback, SpindlePlayback::Stopped) {
            let blocked = self.dc_blocker.process(0.0);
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
