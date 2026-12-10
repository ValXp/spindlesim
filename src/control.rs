use std::io::{self, BufRead, BufReader, IsTerminal, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::presets::{resolve_preset, PRESETS};
use crate::scsi::{DriveEngine, DriveStatus};
use crate::telemetry::{TelemetryHub, TelemetrySnapshot};

/// Default loopback TCP address for live runtime control (`spindlesim switch` / `spindlesim status` / `spindlesim viz`).
pub const DEFAULT_CONTROL_ADDR: &str = "127.0.0.1:3261";

const MAX_CONTROL_LINE_BYTES: usize = 256;
const MAX_STREAM_CLIENTS: usize = 16;

/// Format a human-readable single-line summary of the active drive status.
pub fn format_status_line(status: &DriveStatus) -> String {
    format!(
        "{} ({}, {} RPM, {:.1} ms avg seek, {:.0}-{:.0} MB/s ZBR, {} MiB cache, spindle: {}, turbo: {}, reads={}, writes={}, cache_hits={})",
        status.preset_id,
        status.display_name,
        status.rpm as u32,
        status.avg_seek_ms,
        status.inner_mb_s,
        status.outer_mb_s,
        status.cache_mb,
        status.spindle_state,
        if status.turbo { "on" } else { "off" },
        status.stats.reads,
        status.stats.writes,
        status.stats.cache_hits,
    )
}

/// Format the interactive preset keybind menu highlighting the active preset.
pub fn format_preset_menu(active_id: &str) -> String {
    let mut out = String::from("Drive presets (press 1-4 to switch live, p/? for status):\n");
    for (idx, preset) in PRESETS.iter().enumerate() {
        let marker = if preset.id == active_id { "*" } else { " " };
        out.push_str(&format!(
            "  {} [{}] {:20} {} ({} RPM, {:.1} ms avg seek)\n",
            marker,
            idx + 1,
            preset.id,
            preset.display_name,
            preset.rpm as u32,
            preset.avg_seek_ms
        ));
    }
    out
}

/// Local control server allowing live preset switching and status queries
/// while `spindlesim` is running in the foreground or background.
pub struct ControlServer {
    local_addr: SocketAddr,
    thread: Option<JoinHandle<()>>,
}

impl ControlServer {
    pub fn start(
        bind_addr: SocketAddr,
        engine: Arc<Mutex<DriveEngine>>,
        cache_mb_override: Option<usize>,
        shutdown: Arc<AtomicBool>,
    ) -> io::Result<Self> {
        let listener = TcpListener::bind(bind_addr)?;
        let local_addr = listener.local_addr()?;
        listener.set_nonblocking(true)?;

        let telemetry = engine
            .lock()
            .map(|eng| eng.telemetry_hub())
            .map_err(|_| io::Error::other("drive engine lock poisoned"))?;
        let active_streams = Arc::new(AtomicUsize::new(0));

        let handle = thread::spawn(move || {
            while !shutdown.load(Ordering::Relaxed) {
                match listener.accept() {
                    Ok((stream, _peer)) => {
                        let _ = handle_control_client(
                            stream,
                            &engine,
                            &telemetry,
                            cache_mb_override,
                            &shutdown,
                            &active_streams,
                        );
                    }
                    Err(err) if err.kind() == io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(25));
                    }
                    Err(_) => {
                        thread::sleep(Duration::from_millis(50));
                    }
                }
            }
        });

        Ok(Self {
            local_addr,
            thread: Some(handle),
        })
    }

    pub fn local_addr(&self) -> SocketAddr {
        self.local_addr
    }

    pub fn join(mut self) {
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
    }
}

impl Drop for ControlServer {
    fn drop(&mut self) {
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
    }
}

struct StreamSlotGuard {
    counter: Arc<AtomicUsize>,
}

impl Drop for StreamSlotGuard {
    fn drop(&mut self) {
        self.counter.fetch_sub(1, Ordering::Relaxed);
    }
}

fn handle_control_client(
    mut stream: TcpStream,
    engine: &Arc<Mutex<DriveEngine>>,
    telemetry: &Arc<TelemetryHub>,
    cache_mb_override: Option<usize>,
    shutdown: &Arc<AtomicBool>,
    active_streams: &Arc<AtomicUsize>,
) -> io::Result<()> {
    let _ = stream.set_nonblocking(false);
    let _ = stream.set_read_timeout(Some(Duration::from_secs(2)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(2)));

    let mut reader = BufReader::new(stream.try_clone()?);
    let mut line = String::new();
    let mut total = 0usize;
    loop {
        let mut buf = [0u8; 1];
        match reader.read(&mut buf) {
            Ok(0) => break,
            Ok(_) => {
                if buf[0] == b'\n' {
                    break;
                }
                if total < MAX_CONTROL_LINE_BYTES {
                    line.push(buf[0] as char);
                    total += 1;
                } else {
                    let _ = stream.write_all(b"ERR command too long\n");
                    return Ok(());
                }
            }
            Err(err) => return Err(err),
        }
    }

    let trimmed = line.trim();
    let mut parts = trimmed.split_whitespace();
    if let Some(verb) = parts.next() {
        if verb.eq_ignore_ascii_case("TELEMETRY") {
            let json = telemetry.snapshot().to_json();
            stream.write_all(b"OK ")?;
            stream.write_all(json.as_bytes())?;
            stream.write_all(b"\n")?;
            return stream.flush();
        }
        if verb.eq_ignore_ascii_case("TURBO") {
            let reply = match parts.next().map(|s| s.to_ascii_uppercase()).as_deref() {
                Some("ON") | Some("1") | Some("TRUE") => {
                    telemetry.set_turbo(true);
                    println!("[control] Host SSD bypass (turbo) enabled");
                    "OK turbo=on (Host SSD speed)".to_string()
                }
                Some("OFF") | Some("0") | Some("FALSE") => {
                    telemetry.set_turbo(false);
                    println!("[control] Host SSD bypass (turbo) disabled");
                    "OK turbo=off (vintage mechanical timing)".to_string()
                }
                Some("TOGGLE") => {
                    let now_on = telemetry.toggle_turbo();
                    if now_on {
                        println!("[control] Host SSD bypass (turbo) enabled");
                        "OK turbo=on (Host SSD speed)".to_string()
                    } else {
                        println!("[control] Host SSD bypass (turbo) disabled");
                        "OK turbo=off (vintage mechanical timing)".to_string()
                    }
                }
                None => {
                    if telemetry.is_turbo() {
                        "OK turbo=on (Host SSD speed)".to_string()
                    } else {
                        "OK turbo=off (vintage mechanical timing)".to_string()
                    }
                }
                Some(other) => {
                    format!("ERR invalid turbo mode '{other}' (expected ON, OFF, or TOGGLE)")
                }
            };
            stream.write_all(reply.as_bytes())?;
            stream.write_all(b"\n")?;
            return stream.flush();
        }
        if verb.eq_ignore_ascii_case("STREAM") {
            let hz = parts
                .next()
                .and_then(|s| s.parse::<u32>().ok())
                .unwrap_or(60)
                .clamp(1, 120);
            let prev = active_streams.fetch_add(1, Ordering::Relaxed);
            if prev >= MAX_STREAM_CLIENTS {
                active_streams.fetch_sub(1, Ordering::Relaxed);
                let _ = stream.write_all(b"ERR too many telemetry streams\n");
                return Ok(());
            }
            let guard = StreamSlotGuard {
                counter: Arc::clone(active_streams),
            };
            let telemetry_clone = Arc::clone(telemetry);
            let shutdown_clone = Arc::clone(shutdown);
            let _ = stream.set_nodelay(true);
            let _ = stream.set_write_timeout(Some(Duration::from_secs(1)));
            thread::spawn(move || {
                let _guard = guard;
                let interval = Duration::from_secs_f64(1.0 / hz as f64);
                while !shutdown_clone.load(Ordering::Relaxed) {
                    let mut payload = telemetry_clone.snapshot().to_json();
                    payload.push('\n');
                    if stream.write_all(payload.as_bytes()).is_err() {
                        break;
                    }
                    thread::sleep(interval);
                }
            });
            return Ok(());
        }
    }

    let response = dispatch_control_command(trimmed, engine, cache_mb_override);
    stream.write_all(response.as_bytes())?;
    stream.write_all(b"\n")?;
    stream.flush()
}

/// Process a single control command against the shared `DriveEngine`.
pub fn dispatch_control_command(
    cmd: &str,
    engine: &Arc<Mutex<DriveEngine>>,
    cache_mb_override: Option<usize>,
) -> String {
    let mut parts = cmd.split_whitespace();
    let Some(verb) = parts.next() else {
        return "ERR empty command".to_string();
    };

    match verb.to_ascii_uppercase().as_str() {
        "STATUS" => match engine.lock() {
            Ok(mut eng) => format!("OK {}", format_status_line(&eng.status())),
            Err(_) => "ERR drive engine lock poisoned".to_string(),
        },
        "LIST" => {
            let ids: Vec<&str> = PRESETS.iter().map(|p| p.id).collect();
            format!("OK {}", ids.join(","))
        }
        "SWITCH" => {
            let Some(target) = parts.next() else {
                return "ERR missing preset name (try: quantum-fireball, maxtor-diamondmax, ibm-deskstar-75gxp, wd-caviar)".to_string();
            };
            let Some(preset) = resolve_preset(target) else {
                return format!(
                    "ERR unknown preset '{target}' (valid: quantum-fireball, maxtor-diamondmax, ibm-deskstar-75gxp, wd-caviar, or 1-4)"
                );
            };
            match engine.lock() {
                Ok(mut eng) => {
                    let status = eng.switch_preset(preset, cache_mb_override);
                    println!(
                        "[control] Switched drive preset to {} ({}, {} RPM, {:.1} ms avg seek)",
                        status.preset_id,
                        status.display_name,
                        status.rpm as u32,
                        status.avg_seek_ms
                    );
                    format!(
                        "OK switched to {} ({}, {} RPM)",
                        status.preset_id, status.display_name, status.rpm as u32
                    )
                }
                Err(_) => "ERR drive engine lock poisoned".to_string(),
            }
        }
        other => format!(
            "ERR unknown command '{other}' (expected STATUS, LIST, SWITCH <preset>, TURBO <on|off|toggle>, TELEMETRY, or STREAM [hz])"
        ),
    }
}

/// Send a single control command to a running `spindlesim` instance and return its reply.
pub fn send_control_command(addr: SocketAddr, command: &str) -> io::Result<String> {
    let mut stream = TcpStream::connect_timeout(&addr, Duration::from_secs(2))?;
    // Allow up to 10 seconds in case the target is in the middle of a cold spin-up.
    stream.set_read_timeout(Some(Duration::from_secs(10)))?;
    stream.set_write_timeout(Some(Duration::from_secs(2)))?;

    stream.write_all(command.as_bytes())?;
    stream.write_all(b"\n")?;
    stream.flush()?;

    let mut reader = BufReader::new(stream);
    let mut reply = String::new();
    reader.read_line(&mut reply)?;
    Ok(reply.trim().to_string())
}

/// Fetch a single lock-free `TelemetrySnapshot` from a running `spindlesim` instance.
pub fn fetch_telemetry(addr: SocketAddr) -> io::Result<TelemetrySnapshot> {
    let reply = send_control_command(addr, "TELEMETRY")?;
    let json = reply
        .strip_prefix("OK ")
        .ok_or_else(|| io::Error::other(format!("unexpected TELEMETRY reply: {reply}")))?;
    TelemetrySnapshot::from_json(json).map_err(io::Error::other)
}

/// Open a persistent newline-delimited telemetry stream at `hz` frames per second.
pub fn open_telemetry_stream(addr: SocketAddr, hz: u32) -> io::Result<BufReader<TcpStream>> {
    let mut stream = TcpStream::connect_timeout(&addr, Duration::from_secs(2))?;
    let _ = stream.set_nodelay(true);
    stream.set_read_timeout(Some(Duration::from_secs(2)))?;
    stream.set_write_timeout(Some(Duration::from_secs(2)))?;
    let cmd = format!("STREAM {}\n", hz.clamp(1, 120));
    stream.write_all(cmd.as_bytes())?;
    stream.flush()?;
    Ok(BufReader::new(stream))
}

/// Handle a single interactive key press (`1`-`4`, `p`, `?`).
/// Returns `Some(message)` to print when the key is recognized.
pub fn handle_interactive_key(
    key: char,
    engine: &Arc<Mutex<DriveEngine>>,
    cache_mb_override: Option<usize>,
) -> Option<String> {
    match key {
        '1'..='4' => {
            let idx = (key as usize) - ('1' as usize);
            let preset = PRESETS.get(idx)?.clone();
            let status = engine.lock().ok()?.switch_preset(preset, cache_mb_override);
            Some(format!(
                "[preset] Switched to [{}] {} ({}, {} RPM, {:.1} ms avg seek)",
                idx + 1,
                status.preset_id,
                status.display_name,
                status.rpm as u32,
                status.avg_seek_ms
            ))
        }
        't' | 'T' => {
            let enabled = engine.lock().ok()?.toggle_turbo();
            if enabled {
                Some("[turbo] Host SSD bypass ON (full host SSD speed, mechanical delays bypassed)".to_string())
            } else {
                Some("[turbo] Host SSD bypass OFF (resumed vintage mechanical delays & seek audio)".to_string())
            }
        }
        'p' | 'P' | '?' => {
            let status = engine.lock().ok()?.status();
            Some(format!(
                "[preset] Active: {}\n{}",
                format_status_line(&status),
                format_preset_menu(status.preset_id).trim_end()
            ))
        }
        _ => None,
    }
}

/// Interactive terminal keybind listener (active only when stdin is an interactive foreground TTY).
pub struct InteractiveController {
    thread: Option<JoinHandle<()>>,
    pub active: bool,
}

impl InteractiveController {
    pub fn start_if_tty(
        engine: Arc<Mutex<DriveEngine>>,
        cache_mb_override: Option<usize>,
        shutdown: Arc<AtomicBool>,
    ) -> Self {
        if !io::stdin().is_terminal() {
            return Self {
                thread: None,
                active: false,
            };
        }

        #[cfg(unix)]
        {
            if !unix_tty::is_foreground_tty() {
                return Self {
                    thread: None,
                    active: false,
                };
            }
            let handle = thread::spawn(move || {
                unix_tty::run_key_loop(engine, cache_mb_override, shutdown);
            });
            Self {
                thread: Some(handle),
                active: true,
            }
        }

        #[cfg(not(unix))]
        {
            // Portable line-based fallback on Windows consoles (detached so exit is never blocked).
            let _ = thread::spawn(move || {
                let stdin = io::stdin();
                let mut line = String::new();
                while !shutdown.load(Ordering::Relaxed) {
                    line.clear();
                    match stdin.read_line(&mut line) {
                        Ok(0) => break,
                        Ok(_) => {
                            for ch in line.trim().chars() {
                                if let Some(msg) =
                                    handle_interactive_key(ch, &engine, cache_mb_override)
                                {
                                    println!("{msg}");
                                }
                            }
                        }
                        Err(_) => break,
                    }
                }
            });
            Self {
                thread: None,
                active: true,
            }
        }
    }

    pub fn stop(mut self) {
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
    }
}

impl Drop for InteractiveController {
    fn drop(&mut self) {
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
    }
}

#[cfg(unix)]
mod unix_tty {
    use std::mem::MaybeUninit;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex};

    use super::handle_interactive_key;
    use crate::scsi::DriveEngine;

    pub fn is_foreground_tty() -> bool {
        // SAFETY: tcgetpgrp and getpgrp are standard POSIX queries with no pointer arguments.
        unsafe {
            let fg = libc::tcgetpgrp(libc::STDIN_FILENO);
            fg >= 0 && fg == libc::getpgrp()
        }
    }

    struct TermiosGuard {
        orig: libc::termios,
    }

    impl TermiosGuard {
        fn enter_cbreak() -> Option<Self> {
            // SAFETY: valid termios buffer passed to tcgetattr/tcsetattr on STDIN_FILENO.
            unsafe {
                let mut orig = MaybeUninit::<libc::termios>::uninit();
                if libc::tcgetattr(libc::STDIN_FILENO, orig.as_mut_ptr()) != 0 {
                    return None;
                }
                let orig = orig.assume_init();
                let mut raw = orig;
                // Disable canonical line buffering and echo, but preserve ISIG so Ctrl+C still works.
                raw.c_lflag &= !(libc::ICANON | libc::ECHO);
                raw.c_cc[libc::VMIN] = 1;
                raw.c_cc[libc::VTIME] = 0;
                if libc::tcsetattr(libc::STDIN_FILENO, libc::TCSANOW, &raw) != 0 {
                    return None;
                }
                Some(Self { orig })
            }
        }
    }

    impl Drop for TermiosGuard {
        fn drop(&mut self) {
            // SAFETY: restoring previously captured termios state on STDIN_FILENO.
            unsafe {
                let _ = libc::tcsetattr(libc::STDIN_FILENO, libc::TCSANOW, &self.orig);
            }
        }
    }

    pub fn run_key_loop(
        engine: Arc<Mutex<DriveEngine>>,
        cache_mb_override: Option<usize>,
        shutdown: Arc<AtomicBool>,
    ) {
        let Some(_guard) = TermiosGuard::enter_cbreak() else {
            return;
        };

        let mut pfd = libc::pollfd {
            fd: libc::STDIN_FILENO,
            events: libc::POLLIN,
            revents: 0,
        };

        while !shutdown.load(Ordering::Relaxed) {
            pfd.revents = 0;
            // SAFETY: valid single pollfd struct with 100 ms timeout.
            let rc = unsafe { libc::poll(&mut pfd, 1, 100) };
            if rc <= 0 {
                continue;
            }
            if (pfd.revents & (libc::POLLHUP | libc::POLLERR | libc::POLLNVAL)) != 0 {
                break;
            }
            if (pfd.revents & libc::POLLIN) != 0 {
                let mut byte = 0u8;
                // SAFETY: reading 1 byte from STDIN_FILENO into a valid stack buffer.
                let n = unsafe { libc::read(libc::STDIN_FILENO, (&mut byte as *mut u8).cast(), 1) };
                if n <= 0 {
                    break;
                }
                if let Some(msg) = handle_interactive_key(byte as char, &engine, cache_mb_override)
                {
                    println!("{msg}");
                }
            }
        }
    }
}
