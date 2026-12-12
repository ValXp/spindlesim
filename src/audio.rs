use std::fs::File;
use std::io::{self, BufWriter, Seek, SeekFrom, Write};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Instant;

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use crossbeam_channel::{Receiver, Sender};

use crate::physics::MechanicalEvent;
use crate::presets::AcousticProfile;
pub use crate::synth::HddSynth;

/// Transparent soft limiter: strictly linear below 0.85, smoothly saturates toward ±0.98.
#[inline]
pub(crate) fn soft_limit(x: f32) -> f32 {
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
    tx: Option<Sender<TimedEvent>>,
}

impl AudioHandle {
    pub fn disabled() -> Self {
        Self { tx: None }
    }

    pub fn send(&self, event: MechanicalEvent) {
        if let Some(tx) = &self.tx {
            let _ = tx.try_send((Instant::now(), event));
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

        let (tx, rx) = crossbeam_channel::bounded::<TimedEvent>(1024);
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
                        let mut synth =
                            HddSynth::live(44_100.0, profile, master_volume, spindle_volume);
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
                            std::thread::sleep(
                                deadline.saturating_duration_since(std::time::Instant::now()),
                            );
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

        let synth = HddSynth::live(sample_rate as f32, profile, master_volume, spindle_volume);
        let stream_result =
            build_cpal_stream(&device, &default_cfg, channels, rx, synth, recorder.clone());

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

fn drain_events(rx: &Receiver<TimedEvent>, synth: &mut HddSynth) {
    while let Ok((_, ev)) = rx.try_recv() {
        synth.apply_event(ev);
    }
}

type TimedEvent = (Instant, MechanicalEvent);

/// A large speaker buffer can contain several distinct disk operations.
/// Preserve their spacing instead of playing every strike on the first frame.
fn render_block(
    rx: &Receiver<TimedEvent>,
    synth: &mut HddSynth,
    rate: u32,
    frames: usize,
    now: Instant,
    mut output: impl FnMut(f32),
) {
    let mut cursor = 0;
    for (when, event) in rx.try_iter().take(rx.len()) {
        let age =
            (now.saturating_duration_since(when).as_secs_f64() * rate as f64).round() as usize;
        let due = frames.saturating_sub(age.max(1));
        while cursor < due {
            output(synth.next_sample());
            cursor += 1;
        }
        synth.apply_event(event);
    }
    for _ in cursor..frames {
        output(synth.next_sample());
    }
}

#[test]
fn speaker_block_preserves_separate_read_impacts() {
    let (tx, rx) = crossbeam_channel::unbounded();
    let now = Instant::now();
    for ms in [90, 40] {
        tx.send((
            now - std::time::Duration::from_millis(ms),
            MechanicalEvent::Seek {
                distance_cylinders: 12000,
                distance_fraction: 0.85,
                duration_ms: 16.5,
                velocity_norm: 0.96,
            },
        ))
        .unwrap();
    }
    let mut s = HddSynth::new(44100., crate::presets::PRESETS[0].acoustic, 1., 0.);
    let mut out = Vec::new();
    render_block(&rx, &mut s, 44100, 4410, now, |x| out.push(x));
    let peak = |a: usize, b: usize| out[a..b].iter().fold(0f32, |p, x| p.max(x.abs()));
    assert_eq!(out.len(), 4410);
    assert_eq!(peak(0, 441), 0.);
    assert!(peak(441, 1367) > 0.05 && peak(2646, 3572) > 0.05);
    assert!(peak(2205, 2646) < 0.0001);
}

fn build_cpal_stream(
    device: &cpal::Device,
    config: &cpal::SupportedStreamConfig,
    channels: usize,
    rx: Receiver<TimedEvent>,
    mut synth: HddSynth,
    recorder: Option<Arc<Mutex<WavRecorder>>>,
) -> Result<cpal::Stream, cpal::BuildStreamError> {
    let err_fn = |err| eprintln!("[audio] stream error: {err}");
    let rate = config.sample_rate().0;
    macro_rules! stream {
        ($format:ty, $convert:expr) => {
            device.build_output_stream(
                &config.config(),
                move |data: &mut [$format], _| {
                    let mut rec = recorder.as_ref().and_then(|r| r.try_lock().ok());
                    let mut frames = data.chunks_mut(channels);
                    render_block(&rx, &mut synth, rate, frames.len(), Instant::now(), |s| {
                        if let Some(w) = rec.as_mut() {
                            let _ = w.write_sample(s);
                        }
                        if let Some(frame) = frames.next() {
                            frame.fill(($convert)(s));
                        }
                    });
                },
                err_fn,
                None,
            )
        };
    }
    match config.sample_format() {
        cpal::SampleFormat::I16 => {
            stream!(i16, |s: f32| (s.clamp(-1., 1.) * i16::MAX as f32) as i16)
        }
        cpal::SampleFormat::U16 => stream!(u16, |s: f32| ((s.clamp(-1., 1.) * 0.5 + 0.5)
            * u16::MAX as f32) as u16),
        _ => stream!(f32, |s| s),
    }
}

/// Offline acoustic test / showcase WAV renderer.
///
/// Renders spin-up -> idle hum -> rapid short defrag seeks ->
/// long full-stroke seeks -> head park & spin-down.
pub fn render_demo_wav(
    path: impl AsRef<Path>,
    profile: AcousticProfile,
    rpm: f64,
    master_volume: f32,
    spindle_volume: f32,
) -> io::Result<DemoRenderSummary> {
    let drive = crate::presets::PRESETS
        .iter()
        .find(|p| p.acoustic == profile);
    render_timed_demo_wav(
        path,
        profile,
        rpm,
        master_volume,
        spindle_volume,
        drive.map_or(5.5, |p| p.spin_up_secs),
        drive.map_or(3.2, |p| p.spin_down_secs),
    )
}

/// Render the showcase using the selected drive's mechanical ramp times.
pub fn render_timed_demo_wav(
    path: impl AsRef<Path>,
    profile: AcousticProfile,
    rpm: f64,
    master_volume: f32,
    spindle_volume: f32,
    spin_up_secs: f64,
    spin_down_secs: f64,
) -> io::Result<DemoRenderSummary> {
    let sample_rate = 44_100u32;
    let mut synth = HddSynth::new(sample_rate as f32, profile, master_volume, spindle_volume);
    let mut wav = WavRecorder::create(path, sample_rate)?;

    let render_segment =
        |secs: f32, s: &mut HddSynth, w: &mut WavRecorder| -> io::Result<(f32, f32)> {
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

    // 1. Spin-up and 200 ms of steady rotation.
    synth.apply_event(MechanicalEvent::SpinUp {
        target_rpm: rpm,
        duration_secs: spin_up_secs,
    });
    let (spin_up_rms, spin_up_peak) =
        render_segment(spin_up_secs as f32 + 0.2, &mut synth, &mut wav)?;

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

    // 5. Head park, spin-down and 300 ms of silence.
    synth.apply_event(MechanicalEvent::HeadPark);
    synth.apply_event(MechanicalEvent::SpinDown {
        from_rpm: rpm,
        duration_secs: spin_down_secs,
    });
    let (spin_down_rms, spin_down_peak) =
        render_segment(spin_down_secs as f32 + 0.3, &mut synth, &mut wav)?;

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
