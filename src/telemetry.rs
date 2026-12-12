use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, Ordering};
use std::time::Instant;

use crate::physics::{coast_progress, ramp_rpm};
use crate::presets::{DrivePreset, PRESETS};

/// High-level mechanical operating state of the drive for live telemetry and visualization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpState {
    Parked,
    SpinUp,
    Idle,
    Seek,
    Read,
    Write,
    Flush,
    SpinDown,
}

impl OpState {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Parked => "parked",
            Self::SpinUp => "spin-up",
            Self::Idle => "idle",
            Self::Seek => "seek",
            Self::Read => "read",
            Self::Write => "write",
            Self::Flush => "flush",
            Self::SpinDown => "spin-down",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "parked" => Some(Self::Parked),
            "spin-up" | "spinup" => Some(Self::SpinUp),
            "idle" => Some(Self::Idle),
            "seek" => Some(Self::Seek),
            "read" => Some(Self::Read),
            "write" => Some(Self::Write),
            "flush" => Some(Self::Flush),
            "spin-down" | "spindown" => Some(Self::SpinDown),
            _ => None,
        }
    }

    fn to_code(self) -> u8 {
        match self {
            Self::Parked => 0,
            Self::SpinUp => 1,
            Self::Idle => 2,
            Self::Seek => 3,
            Self::Read => 4,
            Self::Write => 5,
            Self::Flush => 6,
            Self::SpinDown => 7,
        }
    }

    fn from_code(code: u8) -> Self {
        match code {
            0 => Self::Parked,
            1 => Self::SpinUp,
            2 => Self::Idle,
            3 => Self::Seek,
            4 => Self::Read,
            5 => Self::Write,
            6 => Self::Flush,
            7 => Self::SpinDown,
            _ => Self::Idle,
        }
    }
}

/// Real-time physics and I/O telemetry snapshot sent over the control socket.
#[derive(Debug, Clone, PartialEq)]
pub struct TelemetrySnapshot {
    pub preset_id: String,
    pub display_name: String,
    pub year: u16,
    pub rpm: f64,
    pub target_rpm: f64,
    pub platter_angle: f64,
    pub current_cylinder: u32,
    pub total_cylinders: u32,
    pub radial_pos: f64,
    pub target_cylinder: u32,
    pub target_radial_pos: f64,
    pub op_state: OpState,
    pub active_zone: usize,
    pub total_zones: usize,
    pub active_head: u8,
    pub iops: f64,
    pub throughput_mb_s: f64,
    pub last_seek_ms: f64,
    pub reads: u64,
    pub writes: u64,
    pub cache_hits: u64,
    pub read_pulse: u64,
    pub write_pulse: u64,
    pub last_io_radial: f64,
    pub last_io_is_write: bool,
    pub last_io_age_ms: f64,
    pub turbo: bool,
}

impl TelemetrySnapshot {
    /// Serialize to a compact single-line JSON object.
    pub fn to_json(&self) -> String {
        format!(
            concat!(
                "{{\"preset_id\":\"{}\",\"display_name\":\"{}\",\"year\":{},",
                "\"rpm\":{:.2},\"target_rpm\":{:.2},\"platter_angle\":{:.6},",
                "\"current_cylinder\":{},\"total_cylinders\":{},\"radial_pos\":{:.5},",
                "\"target_cylinder\":{},\"target_radial_pos\":{:.5},",
                "\"op_state\":\"{}\",\"active_zone\":{},\"total_zones\":{},\"active_head\":{},",
                "\"iops\":{:.2},\"throughput_mb_s\":{:.3},\"last_seek_ms\":{:.3},",
                "\"reads\":{},\"writes\":{},\"cache_hits\":{},",
                "\"read_pulse\":{},\"write_pulse\":{},",
                "\"last_io_radial\":{:.5},\"last_io_is_write\":{},\"last_io_age_ms\":{:.1},",
                "\"turbo\":{}}}"
            ),
            escape_json_str(&self.preset_id),
            escape_json_str(&self.display_name),
            self.year,
            self.rpm,
            self.target_rpm,
            self.platter_angle,
            self.current_cylinder,
            self.total_cylinders,
            self.radial_pos,
            self.target_cylinder,
            self.target_radial_pos,
            self.op_state.as_str(),
            self.active_zone,
            self.total_zones,
            self.active_head,
            self.iops,
            self.throughput_mb_s,
            self.last_seek_ms,
            self.reads,
            self.writes,
            self.cache_hits,
            self.read_pulse,
            self.write_pulse,
            self.last_io_radial,
            self.last_io_is_write,
            self.last_io_age_ms,
            self.turbo,
        )
    }

    /// Parse a single-line JSON object produced by `to_json()`.
    pub fn from_json(line: &str) -> Result<Self, String> {
        let trimmed = line.trim();
        let inner = trimmed
            .strip_prefix('{')
            .and_then(|s| s.strip_suffix('}'))
            .ok_or_else(|| "telemetry payload is not a JSON object".to_string())?;

        let mut preset_id = String::new();
        let mut display_name = String::new();
        let mut year = 2000u16;
        let mut rpm = 0.0f64;
        let mut target_rpm = 7200.0f64;
        let mut platter_angle = 0.0f64;
        let mut current_cylinder = 0u32;
        let mut total_cylinders = 1u32;
        let mut radial_pos = 0.0f64;
        let mut target_cylinder = 0u32;
        let mut target_radial_pos = 0.0f64;
        let mut op_state = OpState::Parked;
        let mut active_zone = 0usize;
        let mut total_zones = 16usize;
        let mut active_head = 0u8;
        let mut iops = 0.0f64;
        let mut throughput_mb_s = 0.0f64;
        let mut last_seek_ms = 0.0f64;
        let mut reads = 0u64;
        let mut writes = 0u64;
        let mut cache_hits = 0u64;
        let mut read_pulse = 0u64;
        let mut write_pulse = 0u64;
        let mut last_io_radial = 0.0f64;
        let mut last_io_is_write = false;
        let mut last_io_age_ms = 10_000.0f64;
        let mut turbo = false;

        let mut seen_preset = false;
        for (key, raw_val) in split_json_fields(inner)? {
            match key {
                "preset_id" => {
                    preset_id = parse_json_str(raw_val)?;
                    seen_preset = true;
                }
                "display_name" => display_name = parse_json_str(raw_val)?,
                "year" => year = raw_val.parse().map_err(|e| format!("bad year: {e}"))?,
                "rpm" => rpm = raw_val.parse().map_err(|e| format!("bad rpm: {e}"))?,
                "target_rpm" => {
                    target_rpm = raw_val.parse().map_err(|e| format!("bad target_rpm: {e}"))?
                }
                "platter_angle" => {
                    platter_angle = raw_val
                        .parse()
                        .map_err(|e| format!("bad platter_angle: {e}"))?
                }
                "current_cylinder" => {
                    current_cylinder = raw_val
                        .parse()
                        .map_err(|e| format!("bad current_cylinder: {e}"))?
                }
                "total_cylinders" => {
                    total_cylinders = raw_val
                        .parse()
                        .map_err(|e| format!("bad total_cylinders: {e}"))?
                }
                "radial_pos" => {
                    radial_pos = raw_val.parse().map_err(|e| format!("bad radial_pos: {e}"))?
                }
                "target_cylinder" => {
                    target_cylinder = raw_val
                        .parse()
                        .map_err(|e| format!("bad target_cylinder: {e}"))?
                }
                "target_radial_pos" => {
                    target_radial_pos = raw_val
                        .parse()
                        .map_err(|e| format!("bad target_radial_pos: {e}"))?
                }
                "op_state" => {
                    let s = parse_json_str(raw_val)?;
                    op_state = OpState::parse(&s)
                        .ok_or_else(|| format!("unknown op_state '{s}'"))?;
                }
                "active_zone" => {
                    active_zone = raw_val
                        .parse()
                        .map_err(|e| format!("bad active_zone: {e}"))?
                }
                "total_zones" => {
                    total_zones = raw_val
                        .parse()
                        .map_err(|e| format!("bad total_zones: {e}"))?
                }
                "active_head" => {
                    active_head = raw_val
                        .parse()
                        .map_err(|e| format!("bad active_head: {e}"))?
                }
                "iops" => iops = raw_val.parse().map_err(|e| format!("bad iops: {e}"))?,
                "throughput_mb_s" => {
                    throughput_mb_s = raw_val
                        .parse()
                        .map_err(|e| format!("bad throughput_mb_s: {e}"))?
                }
                "last_seek_ms" => {
                    last_seek_ms = raw_val
                        .parse()
                        .map_err(|e| format!("bad last_seek_ms: {e}"))?
                }
                "reads" => reads = raw_val.parse().map_err(|e| format!("bad reads: {e}"))?,
                "writes" => writes = raw_val.parse().map_err(|e| format!("bad writes: {e}"))?,
                "cache_hits" => {
                    cache_hits = raw_val.parse().map_err(|e| format!("bad cache_hits: {e}"))?
                }
                "read_pulse" => {
                    read_pulse = raw_val.parse().map_err(|e| format!("bad read_pulse: {e}"))?
                }
                "write_pulse" => {
                    write_pulse = raw_val
                        .parse()
                        .map_err(|e| format!("bad write_pulse: {e}"))?
                }
                "last_io_radial" => {
                    last_io_radial = raw_val
                        .parse()
                        .map_err(|e| format!("bad last_io_radial: {e}"))?
                }
                "last_io_is_write" => {
                    last_io_is_write = match raw_val {
                        "true" => true,
                        "false" => false,
                        _ => return Err(format!("bad last_io_is_write: {raw_val}")),
                    }
                }
                "last_io_age_ms" => {
                    last_io_age_ms = raw_val
                        .parse()
                        .map_err(|e| format!("bad last_io_age_ms: {e}"))?
                }
                "turbo" => {
                    turbo = match raw_val {
                        "true" => true,
                        "false" => false,
                        _ => return Err(format!("bad turbo: {raw_val}")),
                    }
                }
                _ => {}
            }
        }

        if !seen_preset {
            return Err("missing preset_id in telemetry snapshot".to_string());
        }

        Ok(Self {
            preset_id,
            display_name,
            year,
            rpm,
            target_rpm,
            platter_angle: platter_angle.rem_euclid(1.0),
            current_cylinder,
            total_cylinders: total_cylinders.max(1),
            radial_pos: radial_pos.clamp(0.0, 1.0),
            target_cylinder,
            target_radial_pos: target_radial_pos.clamp(0.0, 1.0),
            op_state,
            active_zone,
            total_zones: total_zones.max(1),
            active_head,
            iops: iops.max(0.0),
            throughput_mb_s: throughput_mb_s.max(0.0),
            last_seek_ms: last_seek_ms.max(0.0),
            reads,
            writes,
            cache_hits,
            read_pulse,
            write_pulse,
            last_io_radial: last_io_radial.clamp(0.0, 1.0),
            last_io_is_write,
            last_io_age_ms: last_io_age_ms.max(0.0),
            turbo,
        })
    }
}

const RATE_BUCKETS: usize = 10; // 10 x 100ms = 1.0 second rolling window
const BUCKET_US: u64 = 100_000;

struct AtomicRateBucket {
    slot: AtomicU64,
    ops: AtomicU64,
    bytes: AtomicU64,
}

impl AtomicRateBucket {
    fn new() -> Self {
        Self {
            slot: AtomicU64::new(u64::MAX),
            ops: AtomicU64::new(0),
            bytes: AtomicU64::new(0),
        }
    }
}

const SPINDLE_STOPPED: u8 = 0;
const SPINDLE_SPINNING_UP: u8 = 1;
const SPINDLE_RUNNING: u8 = 2;
const SPINDLE_SPINNING_DOWN: u8 = 3;

/// Lock-free telemetry hub updated directly by `DriveEngine` and read by the control
/// socket (`TELEMETRY` / `STREAM`) and `--viz` UI without ever locking `DriveEngine`.
pub struct TelemetryHub {
    epoch: Instant,
    preset_index: AtomicU8,
    spindle_state: AtomicU8,
    spindle_from_rpm: AtomicU64,
    spindle_target_rpm: AtomicU64,
    spindle_ramp_start_us: AtomicU64,
    spindle_ramp_dur_us: AtomicU64,
    brake_delay_us: AtomicU64,
    phase_base_rev: AtomicU64,
    phase_ref_us: AtomicU64,
    total_cylinders: AtomicU32,
    total_zones: AtomicU32,
    seek_from_cylinder: AtomicU32,
    seek_target_cylinder: AtomicU32,
    seek_start_us: AtomicU64,
    seek_dur_us: AtomicU64,
    active_zone: AtomicU32,
    active_head: AtomicU8,
    op_code: AtomicU8,
    op_until_us: AtomicU64,
    last_seek_ms: AtomicU64,
    reads: AtomicU64,
    writes: AtomicU64,
    cache_hits: AtomicU64,
    read_pulse: AtomicU64,
    write_pulse: AtomicU64,
    last_io_radial: AtomicU64,
    last_io_is_write: AtomicU8,
    last_io_us: AtomicU64,
    turbo: AtomicBool,
    rate_buckets: [AtomicRateBucket; RATE_BUCKETS],
}

impl TelemetryHub {
    pub fn new(
        preset: &DrivePreset,
        total_cylinders: u32,
        total_zones: usize,
        rpm: f64,
    ) -> Self {
        let preset_idx = PRESETS
            .iter()
            .position(|p| p.id == preset.id)
            .unwrap_or(0) as u8;
        Self {
            epoch: Instant::now(),
            preset_index: AtomicU8::new(preset_idx),
            spindle_state: AtomicU8::new(SPINDLE_STOPPED),
            spindle_from_rpm: AtomicU64::new(0.0f64.to_bits()),
            spindle_target_rpm: AtomicU64::new(rpm.to_bits()),
            spindle_ramp_start_us: AtomicU64::new(0),
            spindle_ramp_dur_us: AtomicU64::new(0),
            brake_delay_us: AtomicU64::new(0),
            phase_base_rev: AtomicU64::new(0.0f64.to_bits()),
            phase_ref_us: AtomicU64::new(0),
            total_cylinders: AtomicU32::new(total_cylinders.max(1)),
            total_zones: AtomicU32::new(total_zones.max(1) as u32),
            seek_from_cylinder: AtomicU32::new(0),
            seek_target_cylinder: AtomicU32::new(0),
            seek_start_us: AtomicU64::new(0),
            seek_dur_us: AtomicU64::new(0),
            active_zone: AtomicU32::new(0),
            active_head: AtomicU8::new(0),
            op_code: AtomicU8::new(OpState::Parked.to_code()),
            op_until_us: AtomicU64::new(0),
            last_seek_ms: AtomicU64::new(0.0f64.to_bits()),
            reads: AtomicU64::new(0),
            writes: AtomicU64::new(0),
            cache_hits: AtomicU64::new(0),
            read_pulse: AtomicU64::new(0),
            write_pulse: AtomicU64::new(0),
            last_io_radial: AtomicU64::new(0.0f64.to_bits()),
            last_io_is_write: AtomicU8::new(0),
            last_io_us: AtomicU64::new(0),
            turbo: AtomicBool::new(false),
            rate_buckets: std::array::from_fn(|_| AtomicRateBucket::new()),
        }
    }

    pub fn is_turbo(&self) -> bool {
        self.turbo.load(Ordering::Relaxed)
    }

    pub fn set_turbo(&self, enabled: bool) -> bool {
        self.turbo.store(enabled, Ordering::Relaxed);
        enabled
    }

    pub fn toggle_turbo(&self) -> bool {
        let prev = self.turbo.fetch_xor(true, Ordering::Relaxed);
        !prev
    }

    fn now_us(&self) -> u64 {
        self.epoch.elapsed().as_micros().min(u64::MAX as u128) as u64
    }

    /// Integrate current platter phase and RPM at `now_us` before changing speed ramps.
    fn checkpoint_phase(&self, now_us: u64) -> (f64, f64) {
        let (rpm, angle) = self.compute_spindle_at(now_us);
        self.phase_base_rev.store(angle.to_bits(), Ordering::Relaxed);
        self.phase_ref_us.store(now_us, Ordering::Relaxed);
        (rpm, angle)
    }

    fn compute_spindle_at(&self, now_us: u64) -> (f64, f64) {
        let state = self.spindle_state.load(Ordering::Relaxed);
        let from_rpm = f64::from_bits(self.spindle_from_rpm.load(Ordering::Relaxed));
        let target_rpm = f64::from_bits(self.spindle_target_rpm.load(Ordering::Relaxed));
        let ramp_start = self.spindle_ramp_start_us.load(Ordering::Relaxed);
        let ramp_dur = self.spindle_ramp_dur_us.load(Ordering::Relaxed);
        let base_rev = f64::from_bits(self.phase_base_rev.load(Ordering::Relaxed));
        let ref_us = self.phase_ref_us.load(Ordering::Relaxed);

        let dt_secs = now_us.saturating_sub(ref_us) as f64 / 1_000_000.0;
        let (live_rpm, avg_rpm) = match state {
            SPINDLE_STOPPED => (0.0, 0.0),
            SPINDLE_RUNNING => {
                if ramp_dur > 0 && now_us < ramp_start.saturating_add(ramp_dur) {
                    let frac = (now_us.saturating_sub(ramp_start) as f64 / ramp_dur as f64)
                        .clamp(0.0, 1.0);
                    let cur = from_rpm + (target_rpm - from_rpm) * frac;
                    (cur, 0.5 * (from_rpm + cur))
                } else {
                    (target_rpm, target_rpm)
                }
            }
            SPINDLE_SPINNING_UP => {
                if ramp_dur == 0 {
                    (target_rpm, target_rpm)
                } else {
                    let frac = (now_us.saturating_sub(ramp_start) as f64 / ramp_dur as f64)
                        .clamp(0.0, 1.0);
                    // Smooth ease-out curve for brushless spindle motor torque.
                    let cur = f64::from(ramp_rpm(from_rpm as f32, target_rpm as f32, frac as f32));
                    (cur, 0.5 * (from_rpm + cur))
                }
            }
            SPINDLE_SPINNING_DOWN => {
                if ramp_dur == 0 {
                    (0.0, 0.0)
                } else {
                    let frac = (now_us.saturating_sub(ramp_start) as f64 / ramp_dur as f64)
                        .clamp(0.0, 1.0);
                    let delay = self.brake_delay_us.load(Ordering::Relaxed) as f32;
                    let (progress, _) = coast_progress(frac as f32, delay / ramp_dur as f32);
                    let cur = f64::from(ramp_rpm(from_rpm as f32, 0.0, progress));
                    (cur, 0.5 * (from_rpm + cur))
                }
            }
            _ => (0.0, 0.0),
        };

        let delta_rev = (avg_rpm / 60.0) * dt_secs;
        let angle = (base_rev + delta_rev).rem_euclid(1.0);
        (live_rpm, angle)
    }

    pub fn record_spin_up(&self, target_rpm: f64, duration_secs: f64) {
        let now = self.now_us();
        let (cur_rpm, _) = self.checkpoint_phase(now);
        let dur_us = (duration_secs.max(0.0) * 1_000_000.0) as u64;
        self.spindle_from_rpm.store(cur_rpm.to_bits(), Ordering::Relaxed);
        self.spindle_target_rpm.store(target_rpm.to_bits(), Ordering::Relaxed);
        self.spindle_ramp_start_us.store(now, Ordering::Relaxed);
        self.spindle_ramp_dur_us.store(dur_us, Ordering::Relaxed);
        self.spindle_state.store(SPINDLE_SPINNING_UP, Ordering::Release);
        self.op_code.store(OpState::SpinUp.to_code(), Ordering::Relaxed);
        self.op_until_us.store(now.saturating_add(dur_us), Ordering::Relaxed);
    }

    pub fn record_spin_down(&self, from_rpm: f64, duration_secs: f64) {
        let now = self.now_us();
        let (cur_rpm, _) = self.checkpoint_phase(now);
        let start_rpm = if cur_rpm > 1.0 { cur_rpm } else { from_rpm };
        let dur_us = (duration_secs.max(0.0) * 1_000_000.0) as u64;
        let idx = self.preset_index.load(Ordering::Relaxed) as usize;
        let delay = PRESETS.get(idx).map_or(0.0, |p| p.brake_delay_secs);
        self.brake_delay_us.store((delay * 1_000_000.0) as u64, Ordering::Relaxed);
        self.spindle_from_rpm.store(start_rpm.to_bits(), Ordering::Relaxed);
        self.spindle_ramp_start_us.store(now, Ordering::Relaxed);
        self.spindle_ramp_dur_us.store(dur_us, Ordering::Relaxed);
        // Retract to the inner landing zone as the latch engages.
        let previous = self.seek_target_cylinder.load(Ordering::Relaxed);
        let inner = self.total_cylinders.load(Ordering::Relaxed).saturating_sub(1);
        self.seek_from_cylinder.store(previous, Ordering::Relaxed);
        self.seek_target_cylinder.store(inner, Ordering::Relaxed);
        self.seek_start_us.store(now, Ordering::Relaxed);
        self.seek_dur_us.store(18_000, Ordering::Relaxed);
        self.spindle_state.store(SPINDLE_SPINNING_DOWN, Ordering::Release);
        self.op_code.store(OpState::SpinDown.to_code(), Ordering::Relaxed);
        self.op_until_us.store(now.saturating_add(dur_us), Ordering::Relaxed);
    }

    pub fn record_preset_switch(
        &self,
        preset: &DrivePreset,
        new_rpm: f64,
        ramp_secs: f64,
        total_cylinders: u32,
        total_zones: usize,
        current_cylinder: u32,
    ) {
        let now = self.now_us();
        let (cur_rpm, _) = self.checkpoint_phase(now);
        let preset_idx = PRESETS
            .iter()
            .position(|p| p.id == preset.id)
            .unwrap_or(0) as u8;
        self.preset_index.store(preset_idx, Ordering::Relaxed);
        self.total_cylinders.store(total_cylinders.max(1), Ordering::Relaxed);
        self.total_zones.store(total_zones.max(1) as u32, Ordering::Relaxed);
        self.seek_from_cylinder.store(current_cylinder, Ordering::Relaxed);
        self.seek_target_cylinder.store(current_cylinder, Ordering::Relaxed);
        self.seek_dur_us.store(0, Ordering::Relaxed);

        let dur_us = (ramp_secs.max(0.0) * 1_000_000.0) as u64;
        self.spindle_from_rpm.store(cur_rpm.to_bits(), Ordering::Relaxed);
        self.spindle_target_rpm.store(new_rpm.to_bits(), Ordering::Relaxed);
        self.spindle_ramp_start_us.store(now, Ordering::Relaxed);
        self.spindle_ramp_dur_us.store(dur_us, Ordering::Relaxed);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn record_io(
        &self,
        is_write: bool,
        cache_hit: bool,
        from_cylinder: u32,
        target_cylinder: u32,
        total_cylinders: u32,
        active_zone: usize,
        active_head: u8,
        seek_ms: f64,
        total_ms: f64,
        bytes: u64,
    ) {
        let now = self.now_us();

        // Ensure spindle is marked running once I/O occurs (unless still spinning up).
        let sp = self.spindle_state.load(Ordering::Relaxed);
        if sp == SPINDLE_STOPPED {
            self.checkpoint_phase(now);
            self.spindle_state.store(SPINDLE_RUNNING, Ordering::Relaxed);
        }

        if is_write {
            self.writes.fetch_add(1, Ordering::Relaxed);
            self.write_pulse.fetch_add(1, Ordering::Relaxed);
        } else {
            self.reads.fetch_add(1, Ordering::Relaxed);
            self.read_pulse.fetch_add(1, Ordering::Relaxed);
        }
        if cache_hit {
            self.cache_hits.fetch_add(1, Ordering::Relaxed);
        }

        self.record_rate_sample(now, bytes);

        let max_cyl = total_cylinders.saturating_sub(1).max(1) as f64;
        let radial = if cache_hit {
            let cur_target = self.seek_target_cylinder.load(Ordering::Relaxed);
            (cur_target as f64 / max_cyl).clamp(0.0, 1.0)
        } else {
            self.total_cylinders.store(total_cylinders.max(1), Ordering::Relaxed);
            self.seek_from_cylinder.store(from_cylinder, Ordering::Relaxed);
            self.seek_target_cylinder.store(target_cylinder, Ordering::Relaxed);
            self.seek_start_us.store(now, Ordering::Relaxed);
            // Keep seek animation readable for at least 12 ms if a physical seek happened.
            let seek_us = if seek_ms > 0.0 {
                (seek_ms * 1000.0).max(12_000.0) as u64
            } else {
                0
            };
            self.seek_dur_us.store(seek_us, Ordering::Relaxed);
            if seek_ms > 0.0 {
                self.last_seek_ms.store(seek_ms.to_bits(), Ordering::Relaxed);
            }
            self.active_zone.store(active_zone as u32, Ordering::Relaxed);
            self.active_head.store(active_head, Ordering::Relaxed);
            (target_cylinder as f64 / max_cyl).clamp(0.0, 1.0)
        };

        self.last_io_radial.store(radial.to_bits(), Ordering::Relaxed);
        self.last_io_is_write.store(u8::from(is_write), Ordering::Relaxed);
        self.last_io_us.store(now, Ordering::Relaxed);

        let op = if is_write { OpState::Write } else { OpState::Read };
        let hold_us = (total_ms.max(45.0) * 1000.0) as u64;
        self.op_code.store(op.to_code(), Ordering::Relaxed);
        self.op_until_us.store(now.saturating_add(hold_us), Ordering::Relaxed);
    }

    pub fn record_flush(&self) {
        let now = self.now_us();
        self.op_code.store(OpState::Flush.to_code(), Ordering::Relaxed);
        self.op_until_us.store(now.saturating_add(120_000), Ordering::Relaxed);
    }

    fn record_rate_sample(&self, now_us: u64, bytes: u64) {
        let slot = now_us / BUCKET_US;
        let bucket = &self.rate_buckets[(slot as usize) % RATE_BUCKETS];
        let prev = bucket.slot.load(Ordering::Relaxed);
        if prev != slot {
            // Reset bucket on slot rollover.
            bucket.ops.store(1, Ordering::Relaxed);
            bucket.bytes.store(bytes, Ordering::Relaxed);
            bucket.slot.store(slot, Ordering::Release);
        } else {
            bucket.ops.fetch_add(1, Ordering::Relaxed);
            bucket.bytes.fetch_add(bytes, Ordering::Relaxed);
        }
    }

    fn compute_rates(&self, now_us: u64) -> (f64, f64) {
        let cur_slot = now_us / BUCKET_US;
        let mut total_ops = 0u64;
        let mut total_bytes = 0u64;
        for bucket in &self.rate_buckets {
            let s = bucket.slot.load(Ordering::Acquire);
            if s != u64::MAX && cur_slot.saturating_sub(s) < RATE_BUCKETS as u64 {
                total_ops = total_ops.saturating_add(bucket.ops.load(Ordering::Relaxed));
                total_bytes = total_bytes.saturating_add(bucket.bytes.load(Ordering::Relaxed));
            }
        }
        let window_secs = (RATE_BUCKETS as f64) * (BUCKET_US as f64 / 1_000_000.0);
        let iops = total_ops as f64 / window_secs;
        let mb_s = (total_bytes as f64 / 1_000_000.0) / window_secs;
        (iops, mb_s)
    }

    /// Produce a consistent, lock-free snapshot of the current mechanical state.
    pub fn snapshot(&self) -> TelemetrySnapshot {
        let now = self.now_us();
        let preset_idx = (self.preset_index.load(Ordering::Relaxed) as usize).min(PRESETS.len() - 1);
        let preset = &PRESETS[preset_idx];

        let mut sp = self.spindle_state.load(Ordering::Acquire);
        let ramp_start = self.spindle_ramp_start_us.load(Ordering::Relaxed);
        let ramp_dur = self.spindle_ramp_dur_us.load(Ordering::Relaxed);
        if sp == SPINDLE_SPINNING_UP && now >= ramp_start.saturating_add(ramp_dur) {
            self.checkpoint_phase(now);
            self.spindle_state.store(SPINDLE_RUNNING, Ordering::Relaxed);
            self.spindle_ramp_dur_us.store(0, Ordering::Relaxed);
            sp = SPINDLE_RUNNING;
        } else if sp == SPINDLE_SPINNING_DOWN && now >= ramp_start.saturating_add(ramp_dur) {
            self.checkpoint_phase(now);
            self.spindle_state.store(SPINDLE_STOPPED, Ordering::Relaxed);
            self.spindle_ramp_dur_us.store(0, Ordering::Relaxed);
            sp = SPINDLE_STOPPED;
        }

        let (rpm, platter_angle) = self.compute_spindle_at(now);
        let target_rpm = f64::from_bits(self.spindle_target_rpm.load(Ordering::Relaxed));

        let total_cylinders = self.total_cylinders.load(Ordering::Relaxed).max(1);
        let total_zones = self.total_zones.load(Ordering::Relaxed).max(1) as usize;
        let max_cyl = total_cylinders.saturating_sub(1).max(1) as f64;

        let from_cyl = self.seek_from_cylinder.load(Ordering::Relaxed).min(total_cylinders - 1);
        let target_cyl = self.seek_target_cylinder.load(Ordering::Relaxed).min(total_cylinders - 1);
        let seek_start = self.seek_start_us.load(Ordering::Relaxed);
        let seek_dur = self.seek_dur_us.load(Ordering::Relaxed);

        let seeking_now = seek_dur > 0 && now < seek_start.saturating_add(seek_dur);
        let cur_cyl_f = if seeking_now {
            let t = (now.saturating_sub(seek_start) as f64 / seek_dur as f64).clamp(0.0, 1.0);
            // Smooth S-curve (minimum-jerk voice-coil profile)
            let s = t * t * (3.0 - 2.0 * t);
            from_cyl as f64 + (target_cyl as f64 - from_cyl as f64) * s
        } else {
            target_cyl as f64
        };
        let current_cylinder = cur_cyl_f.round().clamp(0.0, max_cyl) as u32;
        let radial_pos = (cur_cyl_f / max_cyl).clamp(0.0, 1.0);
        let target_radial_pos = (target_cyl as f64 / max_cyl).clamp(0.0, 1.0);

        let raw_op = OpState::from_code(self.op_code.load(Ordering::Relaxed));
        let op_until = self.op_until_us.load(Ordering::Relaxed);
        let op_state = match sp {
            SPINDLE_STOPPED => OpState::Parked,
            SPINDLE_SPINNING_UP => OpState::SpinUp,
            SPINDLE_SPINNING_DOWN => OpState::SpinDown,
            _ => {
                if seeking_now {
                    OpState::Seek
                } else if now < op_until && matches!(raw_op, OpState::Read | OpState::Write | OpState::Flush) {
                    raw_op
                } else {
                    OpState::Idle
                }
            }
        };

        let (iops, throughput_mb_s) = self.compute_rates(now);
        let last_io_us = self.last_io_us.load(Ordering::Relaxed);
        let last_io_age_ms = if last_io_us == 0 {
            10_000.0
        } else {
            now.saturating_sub(last_io_us) as f64 / 1000.0
        };

        TelemetrySnapshot {
            preset_id: preset.id.to_string(),
            display_name: preset.display_name.to_string(),
            year: preset.year,
            rpm,
            target_rpm,
            platter_angle,
            current_cylinder,
            total_cylinders,
            radial_pos,
            target_cylinder: target_cyl,
            target_radial_pos,
            op_state,
            active_zone: self.active_zone.load(Ordering::Relaxed) as usize,
            total_zones,
            active_head: self.active_head.load(Ordering::Relaxed),
            iops,
            throughput_mb_s,
            last_seek_ms: f64::from_bits(self.last_seek_ms.load(Ordering::Relaxed)),
            reads: self.reads.load(Ordering::Relaxed),
            writes: self.writes.load(Ordering::Relaxed),
            cache_hits: self.cache_hits.load(Ordering::Relaxed),
            read_pulse: self.read_pulse.load(Ordering::Relaxed),
            write_pulse: self.write_pulse.load(Ordering::Relaxed),
            last_io_radial: f64::from_bits(self.last_io_radial.load(Ordering::Relaxed)),
            last_io_is_write: self.last_io_is_write.load(Ordering::Relaxed) != 0,
            last_io_age_ms,
            turbo: self.turbo.load(Ordering::Relaxed),
        }
    }
}

fn escape_json_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c => out.push(c),
        }
    }
    out
}

fn parse_json_str(raw: &str) -> Result<String, String> {
    let inner = raw
        .strip_prefix('"')
        .and_then(|s| s.strip_suffix('"'))
        .ok_or_else(|| format!("expected quoted JSON string, got {raw}"))?;
    let mut out = String::with_capacity(inner.len());
    let mut chars = inner.chars();
    while let Some(ch) = chars.next() {
        if ch == '\\' {
            match chars.next() {
                Some('"') => out.push('"'),
                Some('\\') => out.push('\\'),
                Some('n') => out.push('\n'),
                Some('r') => out.push('\r'),
                Some('t') => out.push('\t'),
                Some(other) => out.push(other),
                None => return Err("dangling escape in JSON string".to_string()),
            }
        } else {
            out.push(ch);
        }
    }
    Ok(out)
}

fn split_json_fields(inner: &str) -> Result<Vec<(&str, &str)>, String> {
    let mut fields = Vec::new();
    let bytes = inner.as_bytes();
    let mut i = 0usize;
    let n = bytes.len();

    while i < n {
        while i < n && (bytes[i].is_ascii_whitespace() || bytes[i] == b',') {
            i += 1;
        }
        if i >= n {
            break;
        }
        if bytes[i] != b'"' {
            return Err(format!("expected JSON key at offset {i}"));
        }
        let key_start = i + 1;
        i += 1;
        while i < n && bytes[i] != b'"' {
            if bytes[i] == b'\\' {
                i += 1;
            }
            i += 1;
        }
        if i >= n {
            return Err("unterminated JSON key".to_string());
        }
        let key = &inner[key_start..i];
        i += 1; // skip closing quote

        while i < n && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= n || bytes[i] != b':' {
            return Err(format!("expected ':' after key '{key}'"));
        }
        i += 1;
        while i < n && bytes[i].is_ascii_whitespace() {
            i += 1;
        }

        let val_start = i;
        if i < n && bytes[i] == b'"' {
            i += 1;
            while i < n && bytes[i] != b'"' {
                if bytes[i] == b'\\' {
                    i += 1;
                }
                i += 1;
            }
            if i >= n {
                return Err(format!("unterminated string value for '{key}'"));
            }
            i += 1;
        } else {
            while i < n && bytes[i] != b',' && !bytes[i].is_ascii_whitespace() {
                i += 1;
            }
        }
        let val = inner[val_start..i].trim();
        fields.push((key, val));
    }

    Ok(fields)
}
