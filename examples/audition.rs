//! Render the same drive engine and sample player used during live disk access.
use clap::Parser;
use spindlesim::audio::{HddSynth, WavRecorder};
use spindlesim::physics::{DrivePhysics, MechanicalEvent};
use spindlesim::presets::{resolve_preset, DrivePreset};
use std::{io, path::PathBuf};

#[derive(Parser)]
struct Args {
    #[arg(long)]
    preset: String,
    #[arg(long)]
    output: PathBuf,
}

fn apply(synth: &mut HddSynth, events: &mut Vec<MechanicalEvent>) {
    for event in events.drain(..) {
        synth.apply_event(event);
    }
}

fn render(preset: &DrivePreset, action: &str, rate: u32) -> Vec<f32> {
    let mut synth = HddSynth::new(rate as f32, preset.acoustic, 0.85, 0.70);
    let mut physics = DrivePhysics::new(preset.clone(), preset.default_sectors, None);
    physics.set_simulated_clock(0.0);
    let mut events = Vec::new();
    physics.spin_up(&mut events);
    apply(&mut synth, &mut events);

    let startup = action == "spin-up";
    if !startup {
        for _ in 0..((preset.spin_up_secs + 0.1) * rate as f64) as usize {
            synth.next_sample();
        }
        physics.advance_simulated_clock(preset.spin_up_secs + 0.1);
    }
    let duration = match action {
        "spin-up" => preset.spin_up_secs + 0.2,
        "spin-down" => preset.spin_down_secs + 0.55,
        "head-park" => 2.0,
        _ => 4.0,
    };
    let frames = (duration * rate as f64).round() as usize;
    let mut output = Vec::with_capacity(frames);
    let mut next_event = if action == "head-park" {
        rate as usize
    } else {
        rate as usize / 4
    };
    let mut random = 7321_u32;
    let mut lba = 0;
    for i in 0..frames {
        if i == next_event {
            match action {
                "spin-down" | "head-park" => {
                    physics.spin_down(&mut events);
                    if action == "head-park" {
                        // Isolate the latch against the same steady spindle bed.
                        events.retain(|event| matches!(event, MechanicalEvent::HeadPark));
                    }
                }
                "slow-seek" | "fast-seek" => {
                    random = random.wrapping_mul(1664525).wrapping_add(1013904223);
                    physics.set_simulated_clock(preset.spin_up_secs + 0.1 + i as f64 / rate as f64);
                    let pause = if action == "slow-seek" {
                        lba += 32000 + u64::from(random % 80000);
                        0.22 + f64::from(random % 190) / 1000.0
                    } else {
                        lba = u64::from(random) % preset.default_sectors;
                        // Short runs of queued reads, interrupted by host think time.
                        if random % 9 == 0 {
                            0.075
                        } else {
                            0.003
                        }
                    };
                    let io = physics.simulate_io(lba, 8, &mut events);
                    next_event += ((io.total_ms() / 1000.0 + pause) * rate as f64).round() as usize;
                }
                _ => {}
            }
            apply(&mut synth, &mut events);
        }
        let edge = i.min(frames - 1 - i) as f32 / (rate as f32 * 0.012);
        output.push(synth.next_sample() * edge.min(1.0));
    }
    output
}

fn main() -> io::Result<()> {
    let args = Args::parse();
    let preset =
        resolve_preset(&args.preset).ok_or_else(|| io::Error::other("unknown drive preset"))?;
    let rate = 44_100;
    std::fs::create_dir_all(&args.output)?;
    for action in [
        "spin-up",
        "spin-down",
        "slow-seek",
        "fast-seek",
        "head-park",
    ] {
        let mut clip = render(&preset, action, rate);
        if !clip.iter().all(|s| s.is_finite() && s.abs() < 1.0)
            || !clip.iter().any(|s| s.abs() > 1.0 / i16::MAX as f32)
        {
            return Err(io::Error::other("invalid sample player output"));
        }
        // Normalize each audition clip cleanly to -2.5 dBFS (~0.75 peak) while preserving
        // internal dynamics (e.g. idle bed vs. seeks/head-park).
        let peak = clip.iter().fold(0.0f32, |m, &s| m.max(s.abs()));
        if peak > 1e-6 {
            let target_peak = 0.75_f32; // -2.50 dBFS
            let gain = target_peak / peak;
            for s in &mut clip {
                *s = (*s * gain).clamp(-0.98, 0.98);
            }
        }
        let mut wav = WavRecorder::create(args.output.join(format!("{action}.wav")), rate)?;
        for sample in clip {
            wav.write_sample(sample)?;
        }
        wav.finalize()?;
    }
    Ok(())
}
