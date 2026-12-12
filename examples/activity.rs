//! Repeatable 44.1 kHz trace. The synth only receives events from disk physics.
//! Use --compact to compare a fixed number of identical reads on each preset.
use clap::Parser;
use spindlesim::audio::{HddSynth, WavRecorder};
use spindlesim::physics::DrivePhysics;
use spindlesim::presets::resolve_preset;
use std::{io, path::PathBuf};

#[derive(Parser)]
struct Args {
    #[arg(long)]
    output: PathBuf,
    #[arg(long, default_value = "quantum-fireball")]
    preset: String,
    #[arg(long)]
    compact: bool,
    /// Initial idle after startup, in seconds, for the compact workload.
    #[arg(long, default_value_t = 0.85)]
    idle_secs: f64,
    #[arg(long, default_value_t = 7321)]
    seed: u32,
}

fn main() -> io::Result<()> {
    let args = Args::parse();
    let preset = resolve_preset(&args.preset).ok_or_else(|| io::Error::other("unknown preset"))?;
    if !args.idle_secs.is_finite() || args.idle_secs < 0.0 {
        return Err(io::Error::other(
            "idle duration must be finite and nonnegative",
        ));
    }
    let profile = preset.acoustic;
    let startup = preset.spin_up_secs;
    let coast = preset.spin_down_secs;
    const RATE: usize = 44_100;
    let mut wav = WavRecorder::create(args.output, RATE as u32)?;
    let mut synth = HddSynth::new(RATE as f32, profile, 0.85, 0.70);
    let sectors = preset.default_sectors;
    let mut physics = DrivePhysics::new(preset, sectors, None);
    let mut events = Vec::new();
    let mut random = args.seed;
    let mut next = 0;
    let mut reads = 0;
    let mut peak = 0.0_f32;
    let mut stop = if args.compact {
        next = ((startup + args.idle_secs) * RATE as f64).round() as usize;
        usize::MAX
    } else {
        37 * RATE
    };
    let mut i = 0;
    loop {
        let time = i as f64 / RATE as f64;
        physics.set_simulated_clock(time);
        if i == 0 {
            physics.spin_up(&mut events);
        } else if i == stop {
            physics.spin_down(&mut events);
        } else if i < stop && i >= next {
            // Idle through two loop boundaries, then sparse random reads,
            // a queued run, a pause, and groups of requests with host delays.
            let phase = i / RATE;
            let think = random >> 12;
            let pause_ms = if args.compact {
                // Same LBA sequence and host delays. The simulated disk
                // determines how soon each queued request can begin.
                Some(match reads {
                    0..=3 => 185 + think % 150,
                    4..=85 => think % 4,
                    86 => 215,
                    87..=103 => think % 8,
                    _ => 370,
                })
            } else {
                match phase {
                    0..=27 => None,
                    28..=30 => Some(if think % 3 == 0 { 8 } else { 140 + think % 760 }),
                    31..=33 => Some(think % 4),
                    35..=36 => Some(if think % 8 == 0 { 40 + think % 90 } else { 4 }),
                    _ => None,
                }
            };
            if let Some(pause) = pause_ms {
                random = random.wrapping_mul(1664525).wrapping_add(1013904223);
                let lba = u64::from(random) % (sectors - 8);
                let io = physics.simulate_io(lba, 8, &mut events);
                next = i
                    + ((io.total_ms() + f64::from(pause)) * RATE as f64 / 1000.0).round() as usize;
                reads += 1;
                if args.compact && reads == 105 {
                    stop = next;
                }
            }
        }
        for event in events.drain(..) {
            synth.apply_event(event);
        }
        let x = synth.next_sample();
        assert!(x.is_finite() && x.abs() < 1.0);
        if time > stop as f64 / RATE as f64 + coast + 0.1 {
            assert_eq!(x, 0.0);
        }
        peak = peak.max(x.abs());
        wav.write_sample(x)?;
        i += 1;
        if time >= stop as f64 / RATE as f64 + coast + 0.35 {
            break;
        }
    }
    eprintln!("{reads} reads, peak {peak:.4}");
    wav.finalize()
}
