use crate::audio::soft_limit;
use crate::physics::{coast_progress, ramp_rpm, MechanicalEvent};
use crate::presets::{AcousticProfile, PRESETS};
use crate::samples::{sample_linear, sample_loop_linear, SampleBank, RATE};
use std::f32::consts::TAU;
/// Deterministic xorshift32 PRNG for choosing recorded seeks.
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

#[derive(Clone, Copy, Default)]
struct Strike {
    pcm: &'static [f32],
    pos: f64,
    gain: f32,
}
impl Strike {
    fn sample(&mut self, step: f64) -> f32 {
        if self.pcm.is_empty() {
            return 0.0;
        }
        let y = sample_linear(self.pcm, self.pos) * self.gain;
        self.pos += step;
        if self.pos >= self.pcm.len() as f64 {
            self.pcm = &[];
        }
        y
    }
}

struct Motor {
    bank: &'static SampleBank,
    nominal: f32,
    weight: f32,
    idle: f64,
    startup: Option<(u32, u32)>,
}

impl Motor {
    fn sample(&mut self, step: f64, rpm: f32, down: Option<(u32, u32)>) -> f32 {
        let idle = || sample_loop_linear(&self.bank.idle, self.idle);
        let mut speed = rpm;
        let y = if let Some((frame, total)) = down {
            let at = frame as f64 / total as f64;
            let sample = sample_linear(&self.bank.down, at * self.bank.down.len() as f64);
            let t = (frame as f64 * step / (0.035 * RATE)).min(1.0) as f32;
            let v = sample * t.sqrt() + idle() * (1.0 - t).sqrt();
            // A shortened guest stop still ends in silence.
            v * ((total - frame) as f64 * step / (0.01 * RATE)).min(1.) as f32
        } else if let Some((frame, total)) = self.startup {
            let at = frame as f64 / total as f64;
            let sample = sample_linear(&self.bank.up, at * self.bank.up.len() as f64);
            let t = ((total - frame) as f64 * step / (0.08 * RATE)).min(1.0) as f32;
            let v = sample * t.sqrt() + idle() * (1.0 - t).sqrt();
            self.startup = (frame + 1 < total).then_some((frame + 1, total));
            speed = self.nominal;
            v
        } else {
            idle()
        };
        self.idle =
            (self.idle + step * (speed / self.nominal) as f64) % self.bank.idle.len() as f64;
        y
    }
}

/// All banks are decoded before the first callback, including live switch targets.
/// Offline renderers use a fixed seed. Live streams vary seek choice and loop phase.
pub struct HddSynth {
    rate: f32,
    master: f32,
    spindle: f32,
    motors: Vec<Motor>,
    selected: usize,
    fade: u32,
    start: f32,
    rpm: f32,
    target: f32,
    elapsed: u32,
    duration: u32,
    brake_delay_fraction: f32,
    strikes: [Strike; 8],
    next: usize,
    park: Strike,
    rng: FastRng,
    dc: DcBlocker,
}

impl HddSynth {
    pub fn new(rate: f32, profile: AcousticProfile, master: f32, spindle: f32) -> Self {
        let rate = rate.max(8000.);
        let selected = Self::index(profile);
        let motors = PRESETS
            .iter()
            .map(|p| Motor {
                bank: p.acoustic.bank(),
                nominal: p.rpm as f32,
                weight: if p.acoustic == profile { 1. } else { 0. },
                idle: 0.,
                startup: None,
            })
            .collect();
        Self {
            rate,
            master: master.clamp(0., 2.),
            spindle: spindle.clamp(0., 2.),
            motors,
            selected,
            fade: 0,
            start: 0.,
            rpm: 0.,
            target: 0.,
            elapsed: 0,
            duration: 0,
            brake_delay_fraction: 0.,
            strikes: [Strike::default(); 8],
            next: 0,
            park: Strike::default(),
            rng: FastRng::new(0x5A17_C0DE),
            dc: DcBlocker::new(rate),
        }
    }
    pub(crate) fn live(rate: f32, profile: AcousticProfile, master: f32, spindle: f32) -> Self {
        use std::hash::BuildHasher;
        let mut s = Self::new(rate, profile, master, spindle);
        s.rng = FastRng::new(std::collections::hash_map::RandomState::new().hash_one(0u32) as u32);
        for m in &mut s.motors {
            m.idle = (s.rng.next_u32() as usize % m.bank.idle.len()) as f64;
        }
        s
    }
    fn index(profile: AcousticProfile) -> usize {
        PRESETS
            .iter()
            .position(|p| p.acoustic == profile)
            .expect("recording must have a preset")
    }
    pub fn current_rpm(&self) -> f32 {
        self.rpm
    }
    pub fn profile(&self) -> AcousticProfile {
        PRESETS[self.selected].acoustic
    }
    fn ramp(&mut self, target: f32, duration: f64) {
        self.start = self.rpm;
        self.target = target;
        self.duration = (duration.max(0.01) * self.rate as f64).round() as u32;
        self.brake_delay_fraction = if target == 0. {
            PRESETS[self.selected].brake_delay_secs as f32 * self.rate / self.duration as f32
        } else {
            0.
        };
        self.elapsed = 0;
    }
    fn seek(&mut self, distance: f32, velocity: f32, duration_ms: f32) {
        let pcm = &self.motors[self.selected].bank.seeks;
        let len = pcm.len() / 16;
        let group = if duration_ms >= 10. { 8 } else { 0 };
        let i = group + self.rng.next_u32() as usize % 8;
        self.strikes[self.next] = Strike {
            pcm: &pcm[i * len..(i + 1) * len],
            pos: 0.,
            gain: 0.80 + 0.36 * velocity.clamp(0., 1.) + 0.60 * distance.clamp(0., 1.).sqrt(),
        };
        self.next = (self.next + 1) % self.strikes.len();
    }
    pub fn apply_event(&mut self, event: MechanicalEvent) {
        match event {
            MechanicalEvent::SpinUp {
                target_rpm,
                duration_secs,
            } => {
                self.ramp(target_rpm as f32, duration_secs);
                self.motors[self.selected].startup = Some((0, self.duration));
            }
            MechanicalEvent::SpinDown {
                from_rpm,
                duration_secs,
            } => {
                if self.rpm == 0. {
                    self.rpm = from_rpm as f32;
                }
                for m in &mut self.motors {
                    m.startup = None;
                }
                self.ramp(0., duration_secs);
            }
            MechanicalEvent::SwitchProfile {
                profile,
                target_rpm,
                ramp_secs,
            } => {
                self.selected = Self::index(profile);
                self.fade = (0.16 * self.rate) as u32;
                if self.target > 0. {
                    self.ramp(target_rpm as f32, ramp_secs);
                }
            }
            MechanicalEvent::Seek {
                distance_fraction,
                velocity_norm,
                duration_ms,
                ..
            } => {
                self.seek(distance_fraction, velocity_norm, duration_ms);
            }
            MechanicalEvent::HeadPark => {
                self.park = Strike {
                    pcm: &self.motors[self.selected].bank.park,
                    pos: 0.,
                    gain: 0.85,
                };
            }
        }
    }
    pub fn next_sample(&mut self) -> f32 {
        let mut down = None;
        if self.elapsed < self.duration {
            if self.target == 0. {
                down = Some((self.elapsed, self.duration));
            }
            self.elapsed += 1;
            let u = self.elapsed as f32 / self.duration as f32;
            let (progress, _) = coast_progress(u, self.brake_delay_fraction);
            self.rpm = ramp_rpm(self.start, self.target, progress);
            if self.elapsed == self.duration {
                self.rpm = self.target;
            }
            if let Some((n, total)) = self.motors[self.selected].startup {
                if total as f32 > 0.6 * self.rate && n == (total as f32 * 0.91) as u32 {
                    self.seek(0.08, 0.76, 13.);
                }
            }
        }
        let step = RATE / self.rate as f64;
        let mut motor = 0.;
        for (i, m) in self.motors.iter_mut().enumerate() {
            if self.fade > 0 {
                let target = if self.selected == i { 1. } else { 0. };
                m.weight += (target - m.weight) / self.fade as f32;
                if m.weight == 0. {
                    m.startup = None;
                }
            }
            if m.weight > 0. && (self.rpm > 0. || down.is_some()) {
                motor += m.weight.sqrt() * m.sample(step, self.rpm, down);
            }
        }
        self.fade = self.fade.saturating_sub(1);
        let head =
            self.strikes.iter_mut().map(|s| s.sample(step)).sum::<f32>() + self.park.sample(step);
        let v = self.dc.process(motor * self.spindle + head) * self.master;
        if v.abs() < 1e-7 {
            0.
        } else {
            soft_limit(v)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::samples::Recording::*;

    #[test]
    fn model_sources_are_distinct_before_any_pitch_or_timing_change() {
        let expected = [
            ("quantum-fireball", Fireball, "143211"),
            ("maxtor-diamondmax", DiamondMax, "143224"),
            ("ibm-deskstar-75gxp", Deskstar, "143209"),
            ("wd-caviar", Caviar, "143223"),
        ];
        assert_eq!(expected.len(), PRESETS.len());
        for (i, (model, recording, id)) in expected.iter().enumerate() {
            let preset = crate::presets::find_preset(model).unwrap();
            assert_eq!(preset.acoustic, *recording);
            assert!(recording.source().ends_with(id));
            let bank = recording.bank();
            for (_, other, _) in &expected[..i] {
                let b = other.bank();
                for (x, y) in [
                    (&bank.up, &b.up),
                    (&bank.idle, &b.idle),
                    (&bank.down, &b.down),
                    (&bank.park, &b.park),
                    (&bank.seeks, &b.seeks),
                ] {
                    assert!(!x.is_empty() && x != y, "shared audio on {model}");
                }
            }
            let mut engine = HddSynth::new(44100., *recording, 1., 1.);
            engine.apply_event(MechanicalEvent::SpinUp {
                target_rpm: preset.rpm,
                duration_secs: preset.spin_up_secs,
            });
            let mut filter = DcBlocker::new(44100.);
            for &pcm in &bank.up[..44100] {
                assert!(
                    (engine.next_sample() - filter.process(pcm)).abs() < 1e-6,
                    "wrong startup for {model}"
                );
            }
        }
    }

    #[test]
    fn switching_uses_the_new_recording_even_at_the_same_rpm() {
        let mut s = HddSynth::new(44100., Fireball, 1., 1.);
        s.apply_event(MechanicalEvent::SpinUp {
            target_rpm: 7200.,
            duration_secs: 0.2,
        });
        for _ in 0..22050 {
            s.next_sample();
        }
        for p in PRESETS.iter().cycle().skip(1).take(4) {
            s.apply_event(MechanicalEvent::SwitchProfile {
                profile: p.acoustic,
                target_rpm: p.rpm,
                ramp_secs: 0.25,
            });
            for _ in 0..22050 {
                s.next_sample();
            }
            let bank = p.acoustic.bank();
            let offset = s.motors[s.selected].idle;
            let mut dc = DcBlocker::new(44100.);
            for frame in 0..44100 {
                let expected = dc.process(sample_loop_linear(&bank.idle, offset + frame as f64));
                let actual = s.next_sample();
                if frame > 5000 {
                    assert!((actual - expected).abs() < 1e-5, "wrong idle on {}", p.id);
                }
            }
            s.apply_event(MechanicalEvent::HeadPark);
            assert!(std::ptr::eq(s.park.pcm, bank.park.as_slice()));
            s.seek(0.4, 0.75, 12.);
            assert!(bank
                .seeks
                .chunks_exact(bank.seeks.len() / 16)
                .any(|slice| std::ptr::eq(slice, s.strikes[(s.next + 7) % 8].pcm)));
        }
    }

    #[test]
    fn idle_wrap_is_continuous_and_live_streams_vary() {
        for p in PRESETS {
            let x = &p.acoustic.bank().idle;
            let mut steps: Vec<_> = x.windows(2).map(|s| (s[1] - s[0]).abs()).collect();
            steps.sort_unstable_by(f32::total_cmp);
            assert!((x[0] - x[x.len() - 1]).abs() <= steps[steps.len() * 99 / 100]);
            let make = || HddSynth::live(44100., p.acoustic, 1., 1.);
            let a = make();
            let b = make();
            assert_ne!(
                (a.rng.0, a.motors[a.selected].idle),
                (b.rng.0, b.motors[b.selected].idle)
            );
        }
    }
}
