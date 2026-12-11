use std::net::SocketAddr;
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use clap::{Parser, Subcommand};

use spindlesim::audio::{render_demo_wav, LiveAudio};
use spindlesim::control::{
    send_control_command, ControlServer, InteractiveController, DEFAULT_CONTROL_ADDR,
};
use spindlesim::iscsi::{IscsiConfig, IscsiServer};
use spindlesim::physics::DrivePhysics;
use spindlesim::presets::{resolve_preset, DEFAULT_30GB_SECTORS, PRESETS};
use spindlesim::scsi::DriveEngine;
use spindlesim::storage::{SparseDisk, SECTOR_SIZE};
use spindlesim::viz::{run_visualizer, VizBackend};

#[derive(Subcommand, Debug)]
enum Command {
    /// Switch the active drive preset on a running spindlesim instance without interrupting iSCSI.
    Switch {
        /// Target preset ID or number (1-4): quantum-fireball, maxtor-diamondmax, ibm-deskstar-75gxp, wd-caviar.
        preset: String,

        /// Local control address of the running spindlesim instance.
        #[arg(long, default_value = DEFAULT_CONTROL_ADDR)]
        control: SocketAddr,
    },
    /// Show the active drive preset and runtime status of a running spindlesim instance.
    Status {
        /// Local control address of the running spindlesim instance.
        #[arg(long, default_value = DEFAULT_CONTROL_ADDR)]
        control: SocketAddr,
    },
    /// Open the live mechanical hard drive visualizer connected to a running spindlesim instance.
    Viz {
        /// Local control address of the running spindlesim instance.
        #[arg(long, default_value = DEFAULT_CONTROL_ADDR)]
        control: SocketAddr,
    },
    /// Toggle Host SSD bypass (turbo) mode on a running spindlesim instance without dropping iSCSI.
    Turbo {
        /// Target turbo mode: on, off, or toggle.
        mode: String,

        /// Local control address of the running spindlesim instance.
        #[arg(long, default_value = DEFAULT_CONTROL_ADDR)]
        control: SocketAddr,
    },
}

#[derive(Parser, Debug)]
#[command(
    name = "spindlesim",
    version,
    about = "Mechanically accurate 2000-era IDE hard drive simulator with local iSCSI target and real-time synthesized speaker audio"
)]
struct Cli {
    #[command(subcommand)]
    command: Option<Command>,

    /// Drive preset to simulate (use --list-presets to inspect all models).
    #[arg(long, default_value = "quantum-fireball")]
    preset: String,

    /// List available ~2000-2002 30 GB IDE drive presets and exit.
    #[arg(long)]
    list_presets: bool,

    /// Path to the sparse backing disk image file.
    #[arg(long, default_value = "hdd30gb.img")]
    disk: PathBuf,

    /// Disk capacity in decimal GB (defaults to authentic 30.0 GB / 58,605,120 sectors).
    #[arg(long)]
    size_gb: Option<f64>,

    /// Override spindle speed in RPM (e.g. 5400 or 7200).
    #[arg(long)]
    rpm: Option<f64>,

    /// Drive buffer cache size in MiB (0 disables cache completely).
    #[arg(long)]
    cache_mb: Option<usize>,

    /// TCP address and port for the local iSCSI target.
    #[arg(long, default_value = "127.0.0.1:3260")]
    listen: SocketAddr,

    /// Loopback TCP address for live runtime control (`spindlesim switch` / `spindlesim status`).
    #[arg(long)]
    control: Option<SocketAddr>,

    /// Disable the local live-control listener.
    #[arg(long)]
    no_control: bool,

    /// iSCSI Qualified Name (IQN) advertised by this target.
    #[arg(long, default_value = "iqn.2000-01.local.spindlesim:hdd0")]
    iqn: String,

    /// Master audio volume (0.0 to 2.0).
    #[arg(long, default_value_t = 0.85)]
    volume: f32,

    /// Continuous ball-bearing spindle whine/hum volume (0.0 to 2.0).
    #[arg(long, default_value_t = 0.70)]
    spindle_volume: f32,

    /// Disable live host speaker playback.
    #[arg(long)]
    no_audio: bool,

    /// Record live synthesized audio to a 16-bit PCM WAV file (or render a demo sequence with --demo-wav).
    #[arg(long)]
    wav_out: Option<PathBuf>,

    /// Render a standalone acoustic showcase WAV (spin-up, idle, short/long seeks, head park, spin-down) to --wav-out and exit.
    #[arg(long)]
    demo_wav: bool,

    /// Disable simulated mechanical I/O latency (debug/testing mode).
    #[arg(long)]
    no_delay: bool,

    /// Start spinning immediately on launch instead of waiting for the first iSCSI connection.
    #[arg(long)]
    spin_up_on_start: bool,

    /// Open the live native mechanical hard drive visualizer window alongside the simulator.
    #[arg(long)]
    viz: bool,

    /// Log each physical I/O timing breakdown to stderr.
    #[arg(long)]
    verbose: bool,
}

fn main() -> ExitCode {
    let cli = Cli::parse();

    if let Some(cmd) = cli.command {
        return run_subcommand(cmd);
    }

    if cli.list_presets {
        println!("Available 2000-2002 30 GB IDE HDD presets:\n");
        for (idx, p) in PRESETS.iter().enumerate() {
            println!("  [{}] {:20} {}", idx + 1, p.id, p);
            println!(
                "      {:20} heads={}, track-to-track={:.1}ms, avg={:.1}ms, full-stroke={:.1}ms, cache={}MB",
                "", p.heads, p.track_to_track_ms, p.avg_seek_ms, p.full_stroke_ms, p.default_cache_mb
            );
        }
        return ExitCode::SUCCESS;
    }

    let Some(preset) = resolve_preset(&cli.preset) else {
        eprintln!(
            "Unknown preset '{}'. Run with --list-presets to see available models.",
            cli.preset
        );
        return ExitCode::FAILURE;
    };

    let rpm = cli.rpm.unwrap_or(preset.rpm);
    if rpm <= 0.0 || !rpm.is_finite() {
        eprintln!("Invalid --rpm value: must be a positive finite number.");
        return ExitCode::FAILURE;
    }

    if cli.demo_wav {
        let Some(out_path) = cli.wav_out.as_ref() else {
            eprintln!("--demo-wav requires --wav-out <path>");
            return ExitCode::FAILURE;
        };
        match render_demo_wav(out_path, preset.acoustic, rpm, cli.volume, cli.spindle_volume) {
            Ok(summary) => {
                println!(
                    "Rendered acoustic demo for {} ({} RPM) to {}",
                    preset.display_name,
                    rpm as u32,
                    out_path.display()
                );
                println!(
                    "  spin-up RMS={:.4} peak={:.4} | idle RMS={:.4} | short-seek peak={:.4} | long-seek peak={:.4} | spin-down peak={:.4}",
                    summary.spin_up_rms,
                    summary.spin_up_peak,
                    summary.idle_rms,
                    summary.short_seek_peak,
                    summary.long_seek_peak,
                    summary.spin_down_peak,
                );
                return ExitCode::SUCCESS;
            }
            Err(err) => {
                eprintln!("Failed to render demo WAV: {err}");
                return ExitCode::FAILURE;
            }
        }
    }

    let total_sectors = match cli.size_gb {
        Some(gb) if gb > 0.0 && gb.is_finite() => {
            ((gb * 1_000_000_000.0) / SECTOR_SIZE as f64).round().max(2048.0) as u64
        }
        Some(_) => {
            eprintln!("Invalid --size-gb value: must be positive.");
            return ExitCode::FAILURE;
        }
        None => DEFAULT_30GB_SECTORS,
    };

    let cache_mb = cli.cache_mb.unwrap_or(preset.default_cache_mb);

    let disk = match SparseDisk::open_or_create(&cli.disk, total_sectors) {
        Ok(d) => d,
        Err(err) => {
            eprintln!("Failed to open/create sparse disk {}: {err}", cli.disk.display());
            return ExitCode::FAILURE;
        }
    };

    let physics = DrivePhysics::new(preset.clone(), total_sectors, Some(rpm));
    let mut audio = LiveAudio::start(
        preset.acoustic,
        cli.volume,
        cli.spindle_volume,
        !cli.no_audio,
        cli.wav_out.as_deref(),
    );

    println!("spindlesim v{}", env!("CARGO_PKG_VERSION"));
    println!("  Drive:      {}", preset.display_name);
    println!(
        "  Geometry:   {} sectors ({:.2} GB), {} cylinders, {} heads, {} ZBR zones, {} RPM",
        physics.geometry.total_sectors,
        physics.geometry.total_sectors as f64 * SECTOR_SIZE as f64 / 1e9,
        physics.geometry.total_cylinders,
        physics.geometry.heads,
        physics.geometry.zones.len(),
        physics.geometry.rpm as u32
    );
    println!(
        "  ZBR Rates:  outer {:.1} MB/s -> inner {:.1} MB/s | cache: {} MiB",
        physics.geometry.zones.first().map(|z| z.transfer_rate_bps / 1e6).unwrap_or(0.0),
        physics.geometry.zones.last().map(|z| z.transfer_rate_bps / 1e6).unwrap_or(0.0),
        cache_mb
    );
    println!("  Disk image: {} (sparse)", disk.path().display());
    println!("  Audio:      {}", audio.backend_info);

    let engine = Arc::new(Mutex::new(DriveEngine::new(
        disk,
        physics,
        cache_mb,
        audio.handle.clone(),
        !cli.no_delay,
    )));

    if cli.spin_up_on_start {
        if let Ok(mut eng) = engine.lock() {
            eng.spin_up_now();
        }
    }

    let shutdown = Arc::new(AtomicBool::new(false));
    let shutdown_sig = Arc::clone(&shutdown);
    let _ = ctrlc::set_handler(move || {
        shutdown_sig.store(true, Ordering::SeqCst);
    });

    let server = match IscsiServer::bind(
        IscsiConfig {
            bind_addr: cli.listen,
            target_iqn: cli.iqn.clone(),
            verbose: cli.verbose,
        },
        Arc::clone(&engine),
        Arc::clone(&shutdown),
    ) {
        Ok(s) => s,
        Err(err) => {
            eprintln!("Failed to bind iSCSI target on {}: {err}", cli.listen);
            return ExitCode::FAILURE;
        }
    };

    let control_server = if cli.no_control {
        None
    } else {
        let control_addr = cli
            .control
            .unwrap_or_else(|| DEFAULT_CONTROL_ADDR.parse().expect("valid default control addr"));
        match ControlServer::start(
            control_addr,
            Arc::clone(&engine),
            cli.cache_mb,
            Arc::clone(&shutdown),
        ) {
            Ok(ctrl) => Some(ctrl),
            Err(err) if cli.control.is_some() => {
                eprintln!("Failed to bind control socket on {control_addr}: {err}");
                return ExitCode::FAILURE;
            }
            Err(err) => {
                eprintln!(
                    "Warning: could not bind default control socket on {control_addr} ({err}); live CLI control disabled."
                );
                None
            }
        }
    };

    let interactive = InteractiveController::start_if_tty(
        Arc::clone(&engine),
        cli.cache_mb,
        Arc::clone(&shutdown),
    );

    println!("  iSCSI:      {}  (IQN: {})", server.local_addr(), cli.iqn);
    if let Some(ctrl) = &control_server {
        println!(
            "  Control:    {}  (`spindlesim switch <preset>` / `spindlesim status`)",
            ctrl.local_addr()
        );
    }
    if interactive.active {
        println!(
            "  Keys:       [1-4] switch drive preset live | [t] toggle Host SSD turbo | [p/?] show active preset"
        );
    }
    println!("Ready. Press Ctrl+C to spin down and exit.");

    let run_res = if cli.viz {
        let telemetry = engine
            .lock()
            .expect("drive engine lock")
            .telemetry_hub();
        let iscsi_handle = std::thread::spawn(move || server.run());
        let viz_res = run_visualizer(VizBackend::Local {
            telemetry,
            engine: Arc::clone(&engine),
            cache_mb_override: cli.cache_mb,
            shutdown: Arc::clone(&shutdown),
        });
        shutdown.store(true, Ordering::SeqCst);
        let iscsi_res = match iscsi_handle.join() {
            Ok(res) => res,
            Err(_) => Err(std::io::Error::other("iSCSI server thread panicked")),
        };
        if let Err(err) = viz_res {
            eprintln!("Visualizer error: {err}");
            if iscsi_res.is_ok() {
                Err(std::io::Error::other(err))
            } else {
                iscsi_res
            }
        } else {
            iscsi_res
        }
    } else {
        server.run()
    };
    shutdown.store(true, Ordering::SeqCst);
    interactive.stop();
    if let Some(ctrl) = control_server {
        ctrl.join();
    }

    // Clean shutdown: spin down spindle, park heads, sync disk, flush WAV.
    let mut coast_remaining = 0.0;
    if let Ok(mut eng) = engine.lock() {
        eng.spin_down_now();
        if let spindlesim::physics::SpindleState::SpinningDown {
            started_at_secs, duration_secs,
        } = eng.physics.spindle_state {
            coast_remaining = (started_at_secs + duration_secs - eng.physics.now_secs()).max(0.0);
        }
        let _ = eng.disk.sync();
        println!(
            "\nSpinning down... stats: reads={}, writes={}, cache_hits={}, simulated_io={:.1}ms",
            eng.stats.reads, eng.stats.writes, eng.stats.cache_hits, eng.stats.total_simulated_ms
        );
    }
    if coast_remaining > 0.0 && (!cli.no_audio || cli.wav_out.is_some()) {
        std::thread::sleep(std::time::Duration::from_secs_f64(coast_remaining + 0.1));
    }
    audio.stop_and_flush();

    match run_res {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("iSCSI server error: {err}");
            ExitCode::FAILURE
        }
    }
}

fn run_subcommand(cmd: Command) -> ExitCode {
    match cmd {
        Command::Switch { preset, control } => {
            let Some(resolved) = resolve_preset(&preset) else {
                eprintln!(
                    "Unknown preset '{preset}'. Valid presets: quantum-fireball, maxtor-diamondmax, ibm-deskstar-75gxp, wd-caviar (or 1-4)."
                );
                return ExitCode::FAILURE;
            };
            match send_control_command(control, &format!("SWITCH {}", resolved.id)) {
                Ok(reply) if reply.starts_with("OK ") => {
                    println!("{}", &reply[3..]);
                    ExitCode::SUCCESS
                }
                Ok(reply) => {
                    eprintln!("{reply}");
                    ExitCode::FAILURE
                }
                Err(err) => {
                    eprintln!(
                        "Failed to connect to running spindlesim control socket at {control}: {err}"
                    );
                    ExitCode::FAILURE
                }
            }
        }
        Command::Status { control } => match send_control_command(control, "STATUS") {
            Ok(reply) if reply.starts_with("OK ") => {
                println!("{}", &reply[3..]);
                ExitCode::SUCCESS
            }
            Ok(reply) => {
                eprintln!("{reply}");
                ExitCode::FAILURE
            }
            Err(err) => {
                eprintln!(
                    "Failed to connect to running spindlesim control socket at {control}: {err}"
                );
                ExitCode::FAILURE
            }
        },
        Command::Viz { control } => match run_visualizer(VizBackend::Remote {
            control_addr: control,
        }) {
            Ok(()) => ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("{err}");
                ExitCode::FAILURE
            }
        },
        Command::Turbo { mode, control } => {
            let normalized = match mode.trim().to_ascii_lowercase().as_str() {
                "on" | "1" | "true" => "ON",
                "off" | "0" | "false" => "OFF",
                "toggle" => "TOGGLE",
                other => {
                    eprintln!("Invalid turbo mode '{other}'. Use: on, off, or toggle.");
                    return ExitCode::FAILURE;
                }
            };
            match send_control_command(control, &format!("TURBO {normalized}")) {
                Ok(reply) if reply.starts_with("OK ") => {
                    println!("{}", &reply[3..]);
                    ExitCode::SUCCESS
                }
                Ok(reply) => {
                    eprintln!("{reply}");
                    ExitCode::FAILURE
                }
                Err(err) => {
                    eprintln!(
                        "Failed to connect to running spindlesim control socket at {control}: {err}"
                    );
                    ExitCode::FAILURE
                }
            }
        }
    }
}
