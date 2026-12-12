#![cfg(unix)]

use std::io::{BufRead, BufReader};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

#[test]
fn quit_finalizes_wav_without_waiting_for_motor() {
    let dir = std::env::temp_dir().join(format!(
        "spindlesim-quit-{}-{}",
        std::process::id(),
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::create_dir(&dir).unwrap();
    let mut child = Command::new(env!("CARGO_BIN_EXE_spindlesim"))
        .current_dir(&dir)
        .args([
            "--disk",
            "test.img",
            "--listen",
            "127.0.0.1:0",
            "--control",
            "127.0.0.1:0",
            "--no-audio",
            "--wav-out",
            "motor.wav",
            "--spin-up-on-start",
            "--preset",
            "quantum-fireball",
        ])
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let reader = BufReader::new(child.stdout.take().unwrap());
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        for line in reader.lines().map_while(Result::ok) {
            if line.starts_with("Ready.") {
                let _ = tx.send(());
            }
        }
    });
    if rx.recv_timeout(Duration::from_secs(10)).is_err() {
        let _ = child.kill();
        let _ = child.wait();
        panic!("simulator did not start");
    }
    let start = Instant::now();
    assert!(Command::new("kill")
        .args(["-INT", &child.id().to_string()])
        .status()
        .unwrap()
        .success());
    let status = child.wait().unwrap();
    let elapsed = start.elapsed();
    let wav = std::fs::read(dir.join("motor.wav")).unwrap();
    std::fs::remove_dir_all(dir).unwrap();
    assert!(status.success());
    assert!(elapsed < Duration::from_secs(2), "quit took {elapsed:?}");
    assert_eq!(&wav[..4], b"RIFF");
    assert_eq!(
        u32::from_le_bytes(wav[40..44].try_into().unwrap()) as usize + 44,
        wav.len()
    );
}
