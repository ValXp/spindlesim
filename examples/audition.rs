//! Render the same drive engine and synthesizer used during live disk access.
use clap::Parser;
use spindlesim::audio::{HddSynth, WavRecorder};
use spindlesim::physics::{DrivePhysics, MechanicalEvent};
use spindlesim::presets::{resolve_preset, DrivePreset};
use std::{io, path::PathBuf};

const RATE: u32 = 48_000;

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

fn render(preset: &DrivePreset, action: &str) -> Vec<f32> {
    let mut synth = HddSynth::new(RATE as f32, preset.acoustic, 0.85, 0.70);
    let mut physics = DrivePhysics::new(preset.clone(), preset.default_sectors, None);
    physics.set_simulated_clock(0.0);
    let mut events = Vec::new();
    physics.spin_up(&mut events);
    apply(&mut synth, &mut events);

    let startup = action == "spin-up";
    if !startup {
        for _ in 0..((preset.spin_up_secs + 0.1) * RATE as f64) as usize {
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
    let frames = (duration * RATE as f64).round() as usize;
    let mut output = Vec::with_capacity(frames);
    let mut next_event = if action == "head-park" {
        RATE as usize
    } else {
        RATE as usize / 4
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
                    physics.set_simulated_clock(preset.spin_up_secs + 0.1 + i as f64 / RATE as f64);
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
                    next_event += ((io.total_ms() / 1000.0 + pause) * RATE as f64).round() as usize;
                }
                _ => {}
            }
            apply(&mut synth, &mut events);
        }
        let edge = i.min(frames - 1 - i) as f32 / (RATE as f32 * 0.012);
        output.push(synth.next_sample() * edge.min(1.0));
    }
    output
}

fn main() -> io::Result<()> {
    let args = Args::parse();
    let preset =
        resolve_preset(&args.preset).ok_or_else(|| io::Error::other("unknown drive preset"))?;
    let mut clips = Vec::new();
    let mut peak = 0.0_f32;
    for action in [
        "spin-up",
        "spin-down",
        "slow-seek",
        "fast-seek",
        "head-park",
    ] {
        let clip = render(&preset, action);
        for &sample in &clip {
            if !sample.is_finite() {
                return Err(io::Error::other("non-finite synthesizer output"));
            }
            peak = peak.max(sample.abs());
        }
        clips.push((action, clip));
    }
    if peak == 0.0 {
        return Err(io::Error::other("silent audition"));
    }
    // A single gain across the five clips preserves idle/seek/park dynamics.
    let gain = 10_f32.powf(-2.0 / 20.0) / peak;
    std::fs::create_dir_all(&args.output)?;
    for (action, clip) in clips {
        let mut wav = WavRecorder::create(args.output.join(format!("{action}.wav")), RATE)?;
        for sample in clip {
            wav.write_sample(sample * gain)?;
        }
        wav.finalize()?;
    }
    Ok(())
}
