use std::collections::{HashMap, VecDeque};
use std::time::{Duration, Instant};

use crate::presets::{AcousticProfile, DrivePreset};
use crate::storage::SECTOR_SIZE;

/// One Zoned Bit Recording (ZBR) radial band on the platter.
#[derive(Debug, Clone)]
pub struct ZbrZone {
    pub index: usize,
    pub start_cylinder: u32,
    pub cylinder_count: u32,
    pub sectors_per_track: u32,
    pub start_lba: u64,
    pub end_lba: u64,
    pub transfer_rate_bps: f64,
}

/// Physical location on the platters for a given LBA.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChsLocation {
    pub zone: usize,
    pub cylinder: u32,
    pub head: u8,
    pub sector: u32,
    pub sectors_per_track: u32,
}

// Normalized time keeps the drive preset's physical spin duration. The startup
// ridge bends toward rated speed. The coast fit uses the descending ridge
// of the ST314220A (see docs/acoustics.md).
pub(crate) fn ramp_rpm(start: f32, target: f32, u: f32) -> f32 {
    if target >= start {
        target - (target - start) * (1.0 - u).powf(1.65)
    } else {
        target + (start - target) * (1.0 - u) * (1.0 + 0.85 * u * (u - 0.45))
    }
}

/// The Deskstar has delayed braking and a faster middle section.
/// The extra time is part of the event duration. Cap it for short custom ramps.
/// Return progress for shaft speed and the slower decay of surface noise.
pub(crate) fn coast_progress(u: f32, delay_fraction: f32) -> (f32, f32) {
    if delay_fraction <= 0.0 {
        return (u, u);
    }
    let delay = delay_fraction.min(0.5);
    // With cubic onset, the clock has advanced by one third of the
    // transition time when its rate reaches one. Both value and slope join.
    let transition = 1.5 * delay;
    let elapsed = if u < transition {
        u * (u / transition).powi(2) / 3.0
    } else {
        u - delay
    };
    let progress = elapsed / (1.0 - delay);
    // The delayed brake reaches half speed sooner, then releases. The
    // correction joins the original curve with zero slope at both ends.
    // Its maximum slope magnitude is below 0.47, so time never reverses.
    let t = ((progress - 0.20) / 0.60).clamp(0.0, 1.0);
    (progress + 0.09 * (4.0 * t * (1.0 - t)).powi(2), progress)
}

#[test]
fn delayed_braking_advances_pitch_without_accelerating_the_fade() {
    let delay = 0.30 / 4.20;
    for i in 0..=100 {
        let u = i as f32 / 100.0;
        assert_eq!(coast_progress(u, 0.0), (u, u));
    }
    let (shaft, fade) = coast_progress(delay + 0.5 * (1.0 - delay), delay);
    assert!((fade - 0.5).abs() < 1e-6);
    assert!(shaft > fade);
    assert_eq!(coast_progress(1.0, delay), (1.0, 1.0));
}

/// Current state of the drive spindle motor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SpindleState {
    Stopped,
    SpinningUp {
        started_at_secs: f64,
        duration_secs: f64,
    },
    Running,
    SpinningDown {
        started_at_secs: f64,
        duration_secs: f64,
    },
}

/// Mechanical events emitted for the real-time audio synthesizer and telemetry.
#[derive(Debug, Clone, Copy)]
pub enum MechanicalEvent {
    SpinUp {
        target_rpm: f64,
        duration_secs: f64,
    },
    SpinDown {
        from_rpm: f64,
        duration_secs: f64,
    },
    Seek {
        distance_cylinders: u32,
        distance_fraction: f32,
        duration_ms: f32,
        velocity_norm: f32,
    },
    HeadPark,
    SwitchProfile {
        profile: AcousticProfile,
        target_rpm: f64,
        ramp_secs: f64,
    },
}

/// Breakdown of simulated time for a single I/O operation.
#[derive(Debug, Clone, Copy, Default)]
pub struct IoTiming {
    pub spin_wait_ms: f64,
    pub seek_ms: f64,
    pub head_switch_ms: f64,
    pub rotational_ms: f64,
    pub transfer_ms: f64,
    pub cache_hit: bool,
    pub seek_cylinders: u32,
    pub target_zone: usize,
    pub target_cylinder: u32,
}

impl IoTiming {
    pub fn total_ms(&self) -> f64 {
        self.spin_wait_ms
            + self.seek_ms
            + self.head_switch_ms
            + self.rotational_ms
            + self.transfer_ms
    }

    pub fn total_duration(&self) -> Duration {
        Duration::from_secs_f64((self.total_ms() / 1000.0).max(0.0))
    }
}

/// Zoned Bit Recording geometry table mapping LBAs to physical (zone, cylinder, head, sector).
#[derive(Debug, Clone)]
pub struct ZbrGeometry {
    pub total_sectors: u64,
    pub heads: u8,
    pub total_cylinders: u32,
    pub rpm: f64,
    pub zones: Vec<ZbrZone>,
}

impl ZbrGeometry {
    pub fn build(preset: &DrivePreset, total_sectors: u64, rpm: f64) -> Self {
        let heads = preset.heads.max(1);
        let num_zones = preset.zbr_zones.max(1);
        let revs_per_sec = rpm / 60.0;

        let outer_spt = ((preset.outer_mb_s * 1_000_000.0) / (SECTOR_SIZE as f64 * revs_per_sec))
            .round()
            .max(64.0) as u32;
        let inner_spt = ((preset.inner_mb_s * 1_000_000.0) / (SECTOR_SIZE as f64 * revs_per_sec))
            .round()
            .max(32.0)
            .min(outer_spt as f64) as u32;

        let avg_spt = (outer_spt as f64 + inner_spt as f64) * 0.5;
        let approx_cylinders =
            ((total_sectors as f64) / (heads as f64 * avg_spt)).ceil().max(num_zones as f64) as u32;
        let base_cyls_per_zone = (approx_cylinders / num_zones as u32).max(1);

        let mut zones = Vec::with_capacity(num_zones);
        let mut cur_cyl = 0u32;
        let mut cur_lba = 0u64;

        for idx in 0..num_zones {
            let frac = if num_zones == 1 {
                0.0
            } else {
                idx as f64 / (num_zones - 1) as f64
            };
            let spt = (outer_spt as f64 - frac * (outer_spt - inner_spt) as f64)
                .round()
                .max(1.0) as u32;
            let sectors_per_cyl = spt as u64 * heads as u64;

            let cyls = if idx + 1 == num_zones {
                let remaining = total_sectors.saturating_sub(cur_lba);
                remaining.div_ceil(sectors_per_cyl).max(1) as u32
            } else {
                base_cyls_per_zone
            };

            let zone_sectors = cyls as u64 * sectors_per_cyl;
            let end_lba = (cur_lba + zone_sectors).min(total_sectors);
            let transfer_rate_bps = spt as f64 * SECTOR_SIZE as f64 * revs_per_sec;

            zones.push(ZbrZone {
                index: idx,
                start_cylinder: cur_cyl,
                cylinder_count: cyls,
                sectors_per_track: spt,
                start_lba: cur_lba,
                end_lba,
                transfer_rate_bps,
            });

            cur_cyl = cur_cyl.saturating_add(cyls);
            cur_lba = end_lba;
            if cur_lba >= total_sectors && idx + 1 < num_zones {
                // Keep remaining zones empty-free by stopping early only if disk is tiny.
                break;
            }
        }

        Self {
            total_sectors,
            heads,
            total_cylinders: cur_cyl.max(1),
            rpm,
            zones,
        }
    }

    pub fn lba_to_chs(&self, lba: u64) -> ChsLocation {
        let clamped = lba.min(self.total_sectors.saturating_sub(1));
        let zone_idx = match self
            .zones
            .binary_search_by_key(&clamped, |z| z.start_lba)
        {
            Ok(i) => i,
            Err(i) => i.saturating_sub(1),
        };
        let zone = &self.zones[zone_idx];
        let offset = clamped.saturating_sub(zone.start_lba);
        let spt = zone.sectors_per_track as u64;
        let sectors_per_cyl = spt * self.heads as u64;

        let cyl_in_zone = (offset / sectors_per_cyl) as u32;
        let rem = offset % sectors_per_cyl;
        let head = (rem / spt) as u8;
        let sector = (rem % spt) as u32;

        ChsLocation {
            zone: zone.index,
            cylinder: zone.start_cylinder + cyl_in_zone,
            head,
            sector,
            sectors_per_track: zone.sectors_per_track,
        }
    }

    pub fn zone(&self, index: usize) -> &ZbrZone {
        &self.zones[index.min(self.zones.len() - 1)]
    }
}

/// Optional small era-accurate drive buffer cache (e.g. 2 MB organized as 64 KiB segments).
#[derive(Debug)]
pub struct DriveCache {
    segment_sectors: u64,
    max_segments: usize,
    segments: HashMap<u64, Vec<u8>>,
    dirty: HashMap<u64, bool>,
    lru: VecDeque<u64>,
}

impl DriveCache {
    pub const SEGMENT_BYTES: usize = 64 * 1024;
    pub const SEGMENT_SECTORS: u64 = (Self::SEGMENT_BYTES / SECTOR_SIZE) as u64;

    pub fn new(cache_mb: usize) -> Self {
        let max_segments = (cache_mb * 1024 * 1024) / Self::SEGMENT_BYTES;
        Self {
            segment_sectors: Self::SEGMENT_SECTORS,
            max_segments,
            segments: HashMap::new(),
            dirty: HashMap::new(),
            lru: VecDeque::new(),
        }
    }

    pub fn is_enabled(&self) -> bool {
        self.max_segments > 0
    }

    pub fn capacity_bytes(&self) -> usize {
        self.max_segments * Self::SEGMENT_BYTES
    }

    pub fn capacity_mb(&self) -> usize {
        self.capacity_bytes() / (1024 * 1024)
    }

    /// Resize the cache capacity cleanly (evicting LRU entries if shrinking, preserving entries if unchanged).
    pub fn resize(&mut self, cache_mb: usize) {
        let new_max = (cache_mb * 1024 * 1024) / Self::SEGMENT_BYTES;
        self.max_segments = new_max;
        if new_max == 0 {
            self.segments.clear();
            self.dirty.clear();
            self.lru.clear();
            return;
        }
        while self.segments.len() > new_max {
            if let Some(evict_id) = self.lru.pop_front() {
                self.segments.remove(&evict_id);
                self.dirty.remove(&evict_id);
            } else {
                break;
            }
        }
    }

    /// Check if the entire sector range `[lba, lba + count)` is resident in cache.
    pub fn contains_range(&self, lba: u64, count: u64) -> bool {
        if !self.is_enabled() || count == 0 {
            return false;
        }
        let first_seg = lba / self.segment_sectors;
        let last_seg = (lba + count - 1) / self.segment_sectors;
        (first_seg..=last_seg).all(|s| self.segments.contains_key(&s))
    }

    pub fn read_cached(&mut self, lba: u64, out: &mut [u8]) -> bool {
        let count = (out.len() / SECTOR_SIZE) as u64;
        if !self.contains_range(lba, count) {
            return false;
        }
        let mut remaining = count;
        let mut cur_lba = lba;
        let mut dst_off = 0usize;
        while remaining > 0 {
            let seg_id = cur_lba / self.segment_sectors;
            let seg_off_sectors = cur_lba % self.segment_sectors;
            let take = remaining.min(self.segment_sectors - seg_off_sectors);
            let byte_off = (seg_off_sectors as usize) * SECTOR_SIZE;
            let byte_len = (take as usize) * SECTOR_SIZE;
            if let Some(seg) = self.segments.get(&seg_id) {
                out[dst_off..dst_off + byte_len].copy_from_slice(&seg[byte_off..byte_off + byte_len]);
            } else {
                return false;
            }
            self.touch(seg_id);
            cur_lba += take;
            dst_off += byte_len;
            remaining -= take;
        }
        true
    }

    pub fn insert_segment(&mut self, seg_id: u64, data: Vec<u8>, is_dirty: bool) {
        if !self.is_enabled() {
            return;
        }
        if !self.segments.contains_key(&seg_id) && self.segments.len() >= self.max_segments {
            if let Some(evict_id) = self.lru.pop_front() {
                self.segments.remove(&evict_id);
                self.dirty.remove(&evict_id);
            }
        }
        self.segments.insert(seg_id, data);
        if is_dirty {
            self.dirty.insert(seg_id, true);
        }
        self.touch(seg_id);
    }

    pub fn update_cached_write(&mut self, lba: u64, data: &[u8]) {
        if !self.is_enabled() || data.is_empty() {
            return;
        }
        let mut remaining = (data.len() / SECTOR_SIZE) as u64;
        let mut cur_lba = lba;
        let mut src_off = 0usize;
        while remaining > 0 {
            let seg_id = cur_lba / self.segment_sectors;
            let seg_off_sectors = cur_lba % self.segment_sectors;
            let take = remaining.min(self.segment_sectors - seg_off_sectors);
            let byte_off = (seg_off_sectors as usize) * SECTOR_SIZE;
            let byte_len = (take as usize) * SECTOR_SIZE;
            if let Some(seg) = self.segments.get_mut(&seg_id) {
                seg[byte_off..byte_off + byte_len]
                    .copy_from_slice(&data[src_off..src_off + byte_len]);
                self.dirty.insert(seg_id, true);
                self.touch(seg_id);
            }
            cur_lba += take;
            src_off += byte_len;
            remaining -= take;
        }
    }

    pub fn clear_dirty(&mut self) {
        self.dirty.clear();
    }

    fn touch(&mut self, seg_id: u64) {
        if let Some(pos) = self.lru.iter().position(|&id| id == seg_id) {
            self.lru.remove(pos);
        }
        self.lru.push_back(seg_id);
    }
}

/// Live mechanical physics model for a rotating-platter IDE hard drive.
pub struct DrivePhysics {
    pub preset: DrivePreset,
    pub geometry: ZbrGeometry,
    pub current_cylinder: u32,
    pub current_head: u8,
    pub spindle_state: SpindleState,
    epoch: Instant,
    /// Optional deterministic clock override for unit tests (seconds since epoch).
    sim_clock_secs: Option<f64>,
    // Pre-calibrated seek curve coefficients.
    seek_knee: f64,
    seek_a: f64,
    seek_c: f64,
}

impl DrivePhysics {
    pub fn new(preset: DrivePreset, total_sectors: u64, rpm_override: Option<f64>) -> Self {
        let rpm = rpm_override.unwrap_or(preset.rpm).max(60.0);
        let geometry = ZbrGeometry::build(&preset, total_sectors, rpm);
        let (seek_knee, seek_a, seek_c) = compute_seek_coeffs(&preset, geometry.total_cylinders);

        Self {
            preset,
            geometry,
            current_cylinder: 0,
            current_head: 0,
            spindle_state: SpindleState::Stopped,
            epoch: Instant::now(),
            sim_clock_secs: None,
            seek_knee,
            seek_a,
            seek_c,
        }
    }

    /// Switch to a new drive preset on the fly while preserving logical sector count,
    /// spindle running state, clock continuity, and radial head position.
    pub fn switch_preset(
        &mut self,
        preset: DrivePreset,
        rpm_override: Option<f64>,
        events: &mut Vec<MechanicalEvent>,
    ) {
        self.update_spindle();
        let total_sectors = self.geometry.total_sectors;
        let old_rpm = self.geometry.rpm;
        let old_max_cyl = self.geometry.total_cylinders.saturating_sub(1).max(1) as f64;
        let radial_frac = (self.current_cylinder as f64 / old_max_cyl).clamp(0.0, 1.0);

        let new_rpm = rpm_override.unwrap_or(preset.rpm).max(60.0);
        let new_geometry = ZbrGeometry::build(&preset, total_sectors, new_rpm);
        let (seek_knee, seek_a, seek_c) = compute_seek_coeffs(&preset, new_geometry.total_cylinders);

        let new_max_cyl = new_geometry.total_cylinders.saturating_sub(1);
        self.current_cylinder = ((radial_frac * new_max_cyl as f64).round() as u32).min(new_max_cyl);
        self.current_head = self.current_head.min(new_geometry.heads.saturating_sub(1));

        let ramp_secs = if (old_rpm - new_rpm).abs() > 1.0 {
            1.2
        } else {
            0.15
        };

        events.push(MechanicalEvent::SwitchProfile {
            profile: preset.acoustic,
            target_rpm: new_rpm,
            ramp_secs,
        });

        self.preset = preset;
        self.geometry = new_geometry;
        self.seek_knee = seek_knee;
        self.seek_a = seek_a;
        self.seek_c = seek_c;
    }

    /// Enable deterministic virtual clock mode for tests.
    pub fn set_simulated_clock(&mut self, secs: f64) {
        self.sim_clock_secs = Some(secs);
    }

    pub fn advance_simulated_clock(&mut self, delta_secs: f64) {
        if let Some(t) = self.sim_clock_secs.as_mut() {
            *t += delta_secs;
        }
    }

    pub fn now_secs(&self) -> f64 {
        match self.sim_clock_secs {
            Some(t) => t,
            None => self.epoch.elapsed().as_secs_f64(),
        }
    }

    /// Continuous platter rotation angle in revolutions `[0.0, 1.0)`.
    pub fn platter_angle_at(&self, time_secs: f64) -> f64 {
        let revs_per_sec = self.geometry.rpm / 60.0;
        (time_secs * revs_per_sec).rem_euclid(1.0)
    }

    /// Non-linear voice-coil actuator seek time in milliseconds and normalized peak velocity `[0, 1]`.
    pub fn seek_time_ms(&self, distance_cylinders: u32) -> (f64, f32) {
        if distance_cylinders == 0 {
            return (0.0, 0.0);
        }
        if distance_cylinders == 1 {
            return (self.preset.track_to_track_ms, 0.12);
        }
        let d = distance_cylinders as f64;
        let ms = if d <= self.seek_knee {
            self.preset.track_to_track_ms + self.seek_a * (d.sqrt() - 1.0)
        } else {
            let t_knee = self.preset.track_to_track_ms + self.seek_a * (self.seek_knee.sqrt() - 1.0);
            t_knee + self.seek_c * (d - self.seek_knee)
        };
        let velocity_norm = (d / self.seek_knee).sqrt().clamp(0.12, 1.0) as f32;
        (ms, velocity_norm)
    }

    /// Refresh spindle state transitions based on current time.
    pub fn update_spindle(&mut self) {
        let now = self.now_secs();
        match self.spindle_state {
            SpindleState::SpinningUp {
                started_at_secs,
                duration_secs,
            } if now >= started_at_secs + duration_secs => {
                self.spindle_state = SpindleState::Running;
            }
            SpindleState::SpinningDown {
                started_at_secs,
                duration_secs,
            } if now >= started_at_secs + duration_secs => {
                self.spindle_state = SpindleState::Stopped;
            }
            _ => {}
        }
    }

    /// Begin spinning up the spindle if stopped or spinning down.
    pub fn spin_up(&mut self, events: &mut Vec<MechanicalEvent>) -> f64 {
        self.update_spindle();
        let now = self.now_secs();
        match self.spindle_state {
            SpindleState::Running => 0.0,
            SpindleState::SpinningUp {
                started_at_secs,
                duration_secs,
            } => ((started_at_secs + duration_secs) - now).max(0.0) * 1000.0,
            SpindleState::Stopped | SpindleState::SpinningDown { .. } => {
                let dur = self.preset.spin_up_secs;
                self.spindle_state = SpindleState::SpinningUp {
                    started_at_secs: now,
                    duration_secs: dur,
                };
                events.push(MechanicalEvent::SpinUp {
                    target_rpm: self.geometry.rpm,
                    duration_secs: dur,
                });
                dur * 1000.0
            }
        }
    }

    /// Spin down the spindle and park the actuator heads.
    pub fn spin_down(&mut self, events: &mut Vec<MechanicalEvent>) {
        self.update_spindle();
        let now = self.now_secs();
        match self.spindle_state {
            SpindleState::Stopped | SpindleState::SpinningDown { .. } => {}
            SpindleState::Running | SpindleState::SpinningUp { .. } => {
                let dur = self.preset.spin_down_secs;
                self.spindle_state = SpindleState::SpinningDown {
                    started_at_secs: now,
                    duration_secs: dur,
                };
                self.current_cylinder = self.geometry.total_cylinders.saturating_sub(1);
                events.push(MechanicalEvent::HeadPark);
                events.push(MechanicalEvent::SpinDown {
                    from_rpm: self.geometry.rpm,
                    duration_secs: dur,
                });
            }
        }
    }

    /// Simulate a physical media access starting at `lba` for `sector_count` sectors.
    pub fn simulate_io(
        &mut self,
        lba: u64,
        sector_count: u64,
        events: &mut Vec<MechanicalEvent>,
    ) -> IoTiming {
        if sector_count == 0 {
            return IoTiming::default();
        }

        let spin_wait_ms = self.spin_up(events);
        let now = self.now_secs();
        let target = self.geometry.lba_to_chs(lba);

        let distance = target.cylinder.abs_diff(self.current_cylinder);
        let (seek_ms, velocity_norm) = self.seek_time_ms(distance);

        let head_switch_ms = if distance == 0 && target.head != self.current_head {
            self.preset.head_switch_ms
        } else {
            0.0
        };

        if distance > 0 {
            let max_cyl = self.geometry.total_cylinders.saturating_sub(1).max(1) as f32;
            events.push(MechanicalEvent::Seek {
                distance_cylinders: distance,
                distance_fraction: (distance as f32 / max_cyl).clamp(0.0, 1.0),
                duration_ms: seek_ms as f32,
                velocity_norm,
            });
        }

        // Compute continuous platter angle when the head finishes seeking and settling.
        let arrival_secs = now + (spin_wait_ms + seek_ms + head_switch_ms) / 1000.0;
        let platter_angle = self.platter_angle_at(arrival_secs);

        // Include deterministic cylinder and head skew so sequential track crossings align naturally.
        let spt = target.sectors_per_track as u64;
        let skewed_sector =
            (target.sector as u64 + target.cylinder as u64 * 3 + target.head as u64 * 2) % spt;
        let target_angle = skewed_sector as f64 / spt as f64;
        let delta_rev = (target_angle - platter_angle).rem_euclid(1.0);
        let rev_ms = 60_000.0 / self.geometry.rpm;
        let rotational_ms = delta_rev * rev_ms;

        // Media transfer time using the target zone's ZBR rate plus any track/cylinder crossings.
        let zone = self.geometry.zone(target.zone);
        let bytes = sector_count as f64 * SECTOR_SIZE as f64;
        let mut transfer_ms = (bytes / zone.transfer_rate_bps) * 1000.0;

        let end_lba = lba
            .saturating_add(sector_count.saturating_sub(1))
            .min(self.geometry.total_sectors.saturating_sub(1));
        let end_chs = self.geometry.lba_to_chs(end_lba);

        // Account for intra-transfer head switches and single-track steps on large transfers.
        let cyl_steps = end_chs.cylinder.saturating_sub(target.cylinder);
        if cyl_steps > 0 {
            transfer_ms += cyl_steps as f64 * self.preset.track_to_track_ms * 0.5;
            // Emit a light track-step tick for multi-cylinder sequential transfers.
            let max_cyl = self.geometry.total_cylinders.saturating_sub(1).max(1) as f32;
            events.push(MechanicalEvent::Seek {
                distance_cylinders: cyl_steps,
                distance_fraction: (cyl_steps as f32 / max_cyl).clamp(0.0, 1.0),
                duration_ms: self.preset.track_to_track_ms as f32,
                velocity_norm: 0.15,
            });
        } else if end_chs.head != target.head {
            transfer_ms += self.preset.head_switch_ms;
        }

        self.current_cylinder = end_chs.cylinder;
        self.current_head = end_chs.head;

        IoTiming {
            spin_wait_ms,
            seek_ms,
            head_switch_ms,
            rotational_ms,
            transfer_ms,
            cache_hit: false,
            seek_cylinders: distance,
            target_zone: target.zone,
            target_cylinder: target.cylinder,
        }
    }
}

fn compute_seek_coeffs(preset: &DrivePreset, total_cylinders: u32) -> (f64, f64, f64) {
    let c = total_cylinders.max(4) as f64;
    let seek_knee = (c * 0.25).max(2.0);
    let d_avg = (c / 3.0).max(seek_knee + 1.0);
    let d_max = (c - 1.0).max(d_avg + 1.0);

    let seek_c = ((preset.full_stroke_ms - preset.avg_seek_ms) / (d_max - d_avg)).max(0.0);
    let t_knee =
        (preset.avg_seek_ms - seek_c * (d_avg - seek_knee)).max(preset.track_to_track_ms + 0.1);
    let seek_a = (t_knee - preset.track_to_track_ms) / (seek_knee.sqrt() - 1.0).max(1e-6);
    (seek_knee, seek_a, seek_c)
}
