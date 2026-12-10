use std::sync::Arc;
use std::time::Duration;

use crate::audio::AudioHandle;
use crate::physics::{DriveCache, DrivePhysics, IoTiming, MechanicalEvent, SpindleState};
use crate::presets::DrivePreset;
use crate::storage::{SparseDisk, SECTOR_SIZE};
use crate::telemetry::TelemetryHub;

pub const STATUS_GOOD: u8 = 0x00;
pub const STATUS_CHECK_CONDITION: u8 = 0x02;

#[derive(Debug, Clone)]
pub struct ScsiResponse {
    pub status: u8,
    pub data_in: Vec<u8>,
    pub sense: Option<Vec<u8>>,
    pub delay: Duration,
    pub timing: Option<IoTiming>,
}

impl ScsiResponse {
    pub fn good(data_in: Vec<u8>, delay: Duration, timing: Option<IoTiming>) -> Self {
        Self {
            status: STATUS_GOOD,
            data_in,
            sense: None,
            delay,
            timing,
        }
    }

    pub fn check_condition(sense_key: u8, asc: u8, ascq: u8) -> Self {
        Self {
            status: STATUS_CHECK_CONDITION,
            data_in: Vec::new(),
            sense: Some(build_fixed_sense(sense_key, asc, ascq)),
            delay: Duration::ZERO,
            timing: None,
        }
    }
}

pub fn build_fixed_sense(sense_key: u8, asc: u8, ascq: u8) -> Vec<u8> {
    let mut s = vec![0u8; 18];
    s[0] = 0x70; // Current error, fixed format
    s[2] = sense_key & 0x0F;
    s[7] = 10; // Additional sense length
    s[12] = asc;
    s[13] = ascq;
    s
}

/// Complete virtual hard drive engine combining sparse storage, ZBR physics, cache, and audio.
pub struct DriveEngine {
    pub disk: SparseDisk,
    pub physics: DrivePhysics,
    pub cache: DriveCache,
    pub audio: AudioHandle,
    pub telemetry: Arc<TelemetryHub>,
    pub serial_number: String,
    pub simulate_delay: bool,
    pub stats: DriveStats,
    last_sense: Vec<u8>,
}

#[derive(Debug, Default, Clone)]
pub struct DriveStats {
    pub reads: u64,
    pub writes: u64,
    pub cache_hits: u64,
    pub bytes_read: u64,
    pub bytes_written: u64,
    pub total_simulated_ms: f64,
}

/// Snapshot of the active drive preset, geometry, spindle state, and I/O counters.
#[derive(Debug, Clone)]
pub struct DriveStatus {
    pub preset_id: &'static str,
    pub display_name: &'static str,
    pub year: u16,
    pub rpm: f64,
    pub avg_seek_ms: f64,
    pub full_stroke_ms: f64,
    pub outer_mb_s: f64,
    pub inner_mb_s: f64,
    pub cache_mb: usize,
    pub total_sectors: u64,
    pub spindle_state: &'static str,
    pub turbo: bool,
    pub stats: DriveStats,
}

impl DriveEngine {
    pub fn new(
        disk: SparseDisk,
        physics: DrivePhysics,
        cache_mb: usize,
        audio: AudioHandle,
        simulate_delay: bool,
    ) -> Self {
        let serial_number = format!("{}-0001", physics.preset.serial_prefix);
        let telemetry = Arc::new(TelemetryHub::new(
            &physics.preset,
            physics.geometry.total_cylinders,
            physics.geometry.zones.len(),
            physics.geometry.rpm,
        ));
        Self {
            disk,
            physics,
            cache: DriveCache::new(cache_mb),
            audio,
            telemetry,
            serial_number,
            simulate_delay,
            stats: DriveStats::default(),
            last_sense: build_fixed_sense(0x00, 0x00, 0x00),
        }
    }

    pub fn telemetry_hub(&self) -> Arc<TelemetryHub> {
        Arc::clone(&self.telemetry)
    }

    pub fn is_turbo(&self) -> bool {
        self.telemetry.is_turbo()
    }

    pub fn set_turbo(&self, enabled: bool) -> bool {
        self.telemetry.set_turbo(enabled)
    }

    pub fn toggle_turbo(&self) -> bool {
        self.telemetry.toggle_turbo()
    }

    fn forward_spindle_events(&self, events: &[MechanicalEvent]) {
        for ev in events {
            match *ev {
                MechanicalEvent::SpinUp {
                    target_rpm,
                    duration_secs,
                } => self.telemetry.record_spin_up(target_rpm, duration_secs),
                MechanicalEvent::SpinDown {
                    from_rpm,
                    duration_secs,
                } => self.telemetry.record_spin_down(from_rpm, duration_secs),
                _ => {}
            }
        }
    }

    pub fn spin_up_now(&mut self) {
        let mut events = Vec::new();
        self.physics.spin_up(&mut events);
        self.forward_spindle_events(&events);
        self.audio.send_all(&events);
    }

    pub fn spin_down_now(&mut self) {
        let mut events = Vec::new();
        self.physics.spin_down(&mut events);
        self.forward_spindle_events(&events);
        self.audio.send_all(&events);
    }

    /// Atomically switch the active drive preset while keeping storage capacity,
    /// serial number, and active iSCSI sessions uninterrupted.
    pub fn switch_preset(
        &mut self,
        preset: DrivePreset,
        cache_mb_override: Option<usize>,
    ) -> DriveStatus {
        let target_cache_mb = cache_mb_override.unwrap_or(preset.default_cache_mb);
        if self.cache.capacity_mb() != target_cache_mb {
            let _ = self.disk.sync();
            self.cache.clear_dirty();
            self.cache.resize(target_cache_mb);
        }

        let mut events = Vec::new();
        self.physics.switch_preset(preset, None, &mut events);
        let ramp_secs = events
            .iter()
            .find_map(|ev| match *ev {
                MechanicalEvent::SwitchProfile { ramp_secs, .. } => Some(ramp_secs),
                _ => None,
            })
            .unwrap_or(0.15);
        self.telemetry.record_preset_switch(
            &self.physics.preset,
            self.physics.geometry.rpm,
            ramp_secs,
            self.physics.geometry.total_cylinders,
            self.physics.geometry.zones.len(),
            self.physics.current_cylinder,
        );
        self.audio.send_all(&events);
        self.status()
    }

    /// Return a snapshot of the currently active drive preset and runtime state.
    pub fn status(&mut self) -> DriveStatus {
        self.physics.update_spindle();
        let spindle_state = match self.physics.spindle_state {
            SpindleState::Stopped => "stopped",
            SpindleState::SpinningUp { .. } => "spinning-up",
            SpindleState::Running => "running",
            SpindleState::SpinningDown { .. } => "spinning-down",
        };
        DriveStatus {
            preset_id: self.physics.preset.id,
            display_name: self.physics.preset.display_name,
            year: self.physics.preset.year,
            rpm: self.physics.geometry.rpm,
            avg_seek_ms: self.physics.preset.avg_seek_ms,
            full_stroke_ms: self.physics.preset.full_stroke_ms,
            outer_mb_s: self.physics.preset.outer_mb_s,
            inner_mb_s: self.physics.preset.inner_mb_s,
            cache_mb: self.cache.capacity_mb(),
            total_sectors: self.disk.total_sectors(),
            spindle_state,
            turbo: self.telemetry.is_turbo(),
            stats: self.stats.clone(),
        }
    }

    /// Execute a SCSI CDB against LUN 0 and return data, status, and simulated mechanical delay.
    pub fn execute_cdb(&mut self, lun: u64, cdb: &[u8], data_out: &[u8]) -> ScsiResponse {
        if cdb.is_empty() {
            return self.record_sense(0x05, 0x20, 0x00); // ILLEGAL REQUEST / INVALID COMMAND
        }
        let opcode = cdb[0];

        // Handle non-zero LUNs cleanly per SPC-3.
        if lun != 0 {
            if opcode == 0x12 {
                // INQUIRY for unsupported LUN returns Peripheral Qualifier 0x3 (0x7F).
                let alloc = cdb.get(4).copied().unwrap_or(36) as usize;
                let mut resp = vec![0u8; alloc.max(36)];
                resp[0] = 0x7F;
                resp.truncate(alloc);
                return ScsiResponse::good(resp, Duration::ZERO, None);
            }
            if opcode == 0xA0 {
                return self.handle_report_luns(cdb);
            }
            return self.record_sense(0x05, 0x25, 0x00); // LOGICAL UNIT NOT SUPPORTED
        }

        match opcode {
            0x00 => self.handle_test_unit_ready(),
            0x03 => self.handle_request_sense(cdb),
            0x12 => self.handle_inquiry(cdb),
            0x1A => self.handle_mode_sense_6(cdb),
            0x5A => self.handle_mode_sense_10(cdb),
            0x1B => self.handle_start_stop_unit(cdb),
            0x1E => ScsiResponse::good(Vec::new(), Duration::ZERO, None), // PREVENT ALLOW MEDIUM REMOVAL
            0x25 => self.handle_read_capacity_10(),
            0x9E => {
                if cdb.get(1).copied().unwrap_or(0) & 0x1F == 0x10 {
                    self.handle_read_capacity_16(cdb)
                } else {
                    self.record_sense(0x05, 0x24, 0x00)
                }
            }
            0xA0 => self.handle_report_luns(cdb),
            0x08 => {
                let lba = (((cdb[1] & 0x1F) as u64) << 16)
                    | ((cdb[2] as u64) << 8)
                    | (cdb[3] as u64);
                let count = if cdb[4] == 0 { 256 } else { cdb[4] as u64 };
                self.handle_read(lba, count)
            }
            0x28 => {
                let lba = u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]) as u64;
                let count = u16::from_be_bytes([cdb[7], cdb[8]]) as u64;
                self.handle_read(lba, count)
            }
            0x88 => {
                let lba = u64::from_be_bytes([
                    cdb[2], cdb[3], cdb[4], cdb[5], cdb[6], cdb[7], cdb[8], cdb[9],
                ]);
                let count = u32::from_be_bytes([cdb[10], cdb[11], cdb[12], cdb[13]]) as u64;
                self.handle_read(lba, count)
            }
            0x0A => {
                let lba = (((cdb[1] & 0x1F) as u64) << 16)
                    | ((cdb[2] as u64) << 8)
                    | (cdb[3] as u64);
                let count = if cdb[4] == 0 { 256 } else { cdb[4] as u64 };
                self.handle_write(lba, count, data_out, false)
            }
            0x2A => {
                let fua = (cdb[1] & 0x08) != 0;
                let lba = u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]) as u64;
                let count = u16::from_be_bytes([cdb[7], cdb[8]]) as u64;
                self.handle_write(lba, count, data_out, fua)
            }
            0x8A => {
                let fua = (cdb[1] & 0x08) != 0;
                let lba = u64::from_be_bytes([
                    cdb[2], cdb[3], cdb[4], cdb[5], cdb[6], cdb[7], cdb[8], cdb[9],
                ]);
                let count = u32::from_be_bytes([cdb[10], cdb[11], cdb[12], cdb[13]]) as u64;
                self.handle_write(lba, count, data_out, fua)
            }
            0x2F => {
                let lba = u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]) as u64;
                let count = u16::from_be_bytes([cdb[7], cdb[8]]) as u64;
                self.handle_verify(lba, count)
            }
            0x8F => {
                let lba = u64::from_be_bytes([
                    cdb[2], cdb[3], cdb[4], cdb[5], cdb[6], cdb[7], cdb[8], cdb[9],
                ]);
                let count = u32::from_be_bytes([cdb[10], cdb[11], cdb[12], cdb[13]]) as u64;
                self.handle_verify(lba, count)
            }
            0x35 | 0x91 => self.handle_sync_cache(),
            _ => self.record_sense(0x05, 0x20, 0x00), // INVALID COMMAND OPERATION CODE
        }
    }

    fn record_sense(&mut self, key: u8, asc: u8, ascq: u8) -> ScsiResponse {
        let resp = ScsiResponse::check_condition(key, asc, ascq);
        if let Some(s) = &resp.sense {
            self.last_sense = s.clone();
        }
        resp
    }

    fn handle_test_unit_ready(&mut self) -> ScsiResponse {
        let mut events = Vec::new();
        self.physics.spin_up(&mut events);
        self.forward_spindle_events(&events);
        self.audio.send_all(&events);
        ScsiResponse::good(Vec::new(), Duration::ZERO, None)
    }

    fn handle_request_sense(&mut self, cdb: &[u8]) -> ScsiResponse {
        let alloc = cdb.get(4).copied().unwrap_or(18) as usize;
        let mut out = self.last_sense.clone();
        out.truncate(alloc);
        self.last_sense = build_fixed_sense(0x00, 0x00, 0x00);
        ScsiResponse::good(out, Duration::ZERO, None)
    }

    fn handle_inquiry(&mut self, cdb: &[u8]) -> ScsiResponse {
        let evpd = (cdb[1] & 0x01) != 0;
        let page_code = cdb[2];
        let alloc_len = u16::from_be_bytes([cdb[3], cdb[4]]) as usize;

        let mut data = if !evpd {
            let mut std_inq = vec![0u8; 36];
            std_inq[0] = 0x00; // Direct-access block device
            std_inq[1] = 0x00; // Non-removable
            std_inq[2] = 0x05; // SPC-3
            std_inq[3] = 0x02; // Response data format 2
            std_inq[4] = 31; // Additional length
            std_inq[7] = 0x00; // Single-queue IDE drive (no tagged command queuing)
            copy_ascii_padded(&mut std_inq[8..16], self.physics.preset.scsi_vendor);
            copy_ascii_padded(&mut std_inq[16..32], self.physics.preset.scsi_product);
            copy_ascii_padded(&mut std_inq[32..36], self.physics.preset.scsi_revision);
            std_inq
        } else {
            match page_code {
                0x00 => vec![0x00, 0x00, 0x00, 0x03, 0x00, 0x80, 0x83],
                0x80 => {
                    let sn = self.serial_number.as_bytes();
                    let mut v = vec![0x00, 0x80, 0x00, sn.len() as u8];
                    v.extend_from_slice(sn);
                    v
                }
                0x83 => {
                    let mut id_str = Vec::new();
                    id_str.extend_from_slice(self.physics.preset.scsi_vendor.as_bytes());
                    id_str.extend_from_slice(self.serial_number.as_bytes());
                    let desc_len = id_str.len() as u8;
                    let page_len = 4u16 + desc_len as u16;
                    let mut v = vec![
                        0x00,
                        0x83,
                        (page_len >> 8) as u8,
                        (page_len & 0xFF) as u8,
                        0x02, // ASCII
                        0x01, // T10 Vendor ID based
                        0x00,
                        desc_len,
                    ];
                    v.extend_from_slice(&id_str);
                    v
                }
                _ => return self.record_sense(0x05, 0x24, 0x00), // INVALID FIELD IN CDB
            }
        };

        if alloc_len < data.len() {
            data.truncate(alloc_len);
        }
        ScsiResponse::good(data, Duration::ZERO, None)
    }

    fn handle_read_capacity_10(&self) -> ScsiResponse {
        let last_lba = self.disk.total_sectors().saturating_sub(1);
        let lba32 = last_lba.min(u32::MAX as u64) as u32;
        let mut out = Vec::with_capacity(8);
        out.extend_from_slice(&lba32.to_be_bytes());
        out.extend_from_slice(&(SECTOR_SIZE as u32).to_be_bytes());
        ScsiResponse::good(out, Duration::ZERO, None)
    }

    fn handle_read_capacity_16(&self, cdb: &[u8]) -> ScsiResponse {
        let alloc = u32::from_be_bytes([cdb[10], cdb[11], cdb[12], cdb[13]]) as usize;
        let last_lba = self.disk.total_sectors().saturating_sub(1);
        let mut out = vec![0u8; 32];
        out[0..8].copy_from_slice(&last_lba.to_be_bytes());
        out[8..12].copy_from_slice(&(SECTOR_SIZE as u32).to_be_bytes());
        out.truncate(alloc);
        ScsiResponse::good(out, Duration::ZERO, None)
    }

    fn handle_report_luns(&self, cdb: &[u8]) -> ScsiResponse {
        let alloc = u32::from_be_bytes([cdb[6], cdb[7], cdb[8], cdb[9]]) as usize;
        let mut out = vec![0u8; 16];
        out[0..4].copy_from_slice(&8u32.to_be_bytes()); // 1 LUN = 8 bytes
        // LUN 0 = 8 zero bytes
        out.truncate(alloc);
        ScsiResponse::good(out, Duration::ZERO, None)
    }

    fn build_mode_pages(&self, page_code: u8) -> Vec<u8> {
        let mut pages = Vec::new();
        let wce = if self.cache.is_enabled() { 0x04 } else { 0x00 };
        let rcd = if self.cache.is_enabled() { 0x00 } else { 0x01 };

        // Page 0x08: Caching
        if page_code == 0x08 || page_code == 0x3F {
            let mut p = vec![0u8; 20];
            p[0] = 0x08;
            p[1] = 18;
            p[2] = wce | rcd;
            pages.extend_from_slice(&p);
        }
        // Page 0x0A: Control
        if page_code == 0x0A || page_code == 0x3F {
            let mut p = vec![0u8; 12];
            p[0] = 0x0A;
            p[1] = 10;
            pages.extend_from_slice(&p);
        }
        pages
    }

    fn handle_mode_sense_6(&self, cdb: &[u8]) -> ScsiResponse {
        let dbd = (cdb[1] & 0x08) != 0;
        let page_code = cdb[2] & 0x3F;
        let alloc = cdb[4] as usize;
        let pages = self.build_mode_pages(page_code);

        let block_desc_len: u8 = if dbd { 0 } else { 8 };
        let mut out = Vec::with_capacity(4 + block_desc_len as usize + pages.len());
        let mode_data_len = (3 + block_desc_len as usize + pages.len()).min(255) as u8;
        out.push(mode_data_len);
        out.push(0x00); // Medium type
        out.push(0x00); // Device-specific parameter (writable)
        out.push(block_desc_len);
        if !dbd {
            let blocks = self.disk.total_sectors().min(0x00FF_FFFF) as u32;
            out.extend_from_slice(&blocks.to_be_bytes());
            out.extend_from_slice(&(SECTOR_SIZE as u32).to_be_bytes());
        }
        out.extend_from_slice(&pages);
        out.truncate(alloc);
        ScsiResponse::good(out, Duration::ZERO, None)
    }

    fn handle_mode_sense_10(&self, cdb: &[u8]) -> ScsiResponse {
        let dbd = (cdb[1] & 0x08) != 0;
        let page_code = cdb[2] & 0x3F;
        let alloc = u16::from_be_bytes([cdb[7], cdb[8]]) as usize;
        let pages = self.build_mode_pages(page_code);

        let block_desc_len: u16 = if dbd { 0 } else { 8 };
        let mode_data_len = (6 + block_desc_len as usize + pages.len()) as u16;
        let mut out = Vec::with_capacity(8 + block_desc_len as usize + pages.len());
        out.extend_from_slice(&mode_data_len.to_be_bytes());
        out.push(0x00);
        out.push(0x00);
        out.push(0x00);
        out.push(0x00);
        out.extend_from_slice(&block_desc_len.to_be_bytes());
        if !dbd {
            let blocks = self.disk.total_sectors().min(0x00FF_FFFF) as u32;
            out.extend_from_slice(&blocks.to_be_bytes());
            out.extend_from_slice(&(SECTOR_SIZE as u32).to_be_bytes());
        }
        out.extend_from_slice(&pages);
        out.truncate(alloc);
        ScsiResponse::good(out, Duration::ZERO, None)
    }

    fn handle_start_stop_unit(&mut self, cdb: &[u8]) -> ScsiResponse {
        let start = (cdb[4] & 0x01) != 0;
        let mut events = Vec::new();
        let delay = if start {
            let ms = self.physics.spin_up(&mut events);
            self.forward_spindle_events(&events);
            self.audio.send_all(&events);
            if self.simulate_delay && !self.telemetry.is_turbo() {
                Duration::from_secs_f64((ms / 1000.0).max(0.0))
            } else {
                Duration::ZERO
            }
        } else {
            let _ = self.disk.sync();
            self.cache.clear_dirty();
            self.physics.spin_down(&mut events);
            self.forward_spindle_events(&events);
            self.audio.send_all(&events);
            Duration::ZERO
        };
        ScsiResponse::good(Vec::new(), delay, None)
    }

    fn handle_read(&mut self, lba: u64, count: u64) -> ScsiResponse {
        if count == 0 {
            return ScsiResponse::good(Vec::new(), Duration::ZERO, None);
        }
        let byte_len = match count.checked_mul(SECTOR_SIZE as u64) {
            Some(n) => n as usize,
            None => return self.record_sense(0x05, 0x21, 0x00),
        };
        if lba.saturating_add(count) > self.disk.total_sectors() {
            return self.record_sense(0x05, 0x21, 0x00); // LBA OUT OF RANGE
        }

        let mut buf = vec![0u8; byte_len];
        if self.cache.read_cached(lba, &mut buf) {
            self.stats.reads += 1;
            self.stats.cache_hits += 1;
            self.stats.bytes_read += byte_len as u64;
            let timing = IoTiming {
                transfer_ms: 0.05,
                cache_hit: true,
                ..IoTiming::default()
            };
            self.telemetry.record_io(
                false,
                true,
                self.physics.current_cylinder,
                self.physics.current_cylinder,
                self.physics.geometry.total_cylinders,
                0,
                self.physics.current_head,
                0.0,
                timing.total_ms(),
                byte_len as u64,
            );
            let delay = if self.simulate_delay && !self.telemetry.is_turbo() {
                timing.total_duration()
            } else {
                Duration::ZERO
            };
            return ScsiResponse::good(buf, delay, Some(timing));
        }

        if self.disk.read_sectors(lba, &mut buf).is_err() {
            return self.record_sense(0x03, 0x11, 0x00); // MEDIUM ERROR / UNRECOVERED READ
        }

        if self.telemetry.is_turbo() {
            let from_cyl = self.physics.current_cylinder;
            let chs = self.physics.geometry.lba_to_chs(lba);
            self.physics.current_cylinder = chs.cylinder;
            self.physics.current_head = chs.head;
            self.telemetry.record_io(
                false,
                false,
                from_cyl,
                chs.cylinder,
                self.physics.geometry.total_cylinders,
                chs.zone,
                chs.head,
                0.0,
                0.0,
                byte_len as u64,
            );
            self.stats.reads += 1;
            self.stats.bytes_read += byte_len as u64;
            let timing = IoTiming {
                target_zone: chs.zone,
                target_cylinder: chs.cylinder,
                ..IoTiming::default()
            };
            return ScsiResponse::good(buf, Duration::ZERO, Some(timing));
        }

        // Populate read-ahead cache segment on cache miss when enabled.
        if self.cache.is_enabled() && count <= DriveCache::SEGMENT_SECTORS {
            let seg_id = lba / DriveCache::SEGMENT_SECTORS;
            let seg_start = seg_id * DriveCache::SEGMENT_SECTORS;
            let avail = self
                .disk
                .total_sectors()
                .saturating_sub(seg_start)
                .min(DriveCache::SEGMENT_SECTORS);
            if avail == DriveCache::SEGMENT_SECTORS {
                let mut seg_buf = vec![0u8; DriveCache::SEGMENT_BYTES];
                if self.disk.read_sectors(seg_start, &mut seg_buf).is_ok() {
                    self.cache.insert_segment(seg_id, seg_buf, false);
                }
            }
        }

        let from_cyl = self.physics.current_cylinder;
        let mut events = Vec::new();
        let timing = self.physics.simulate_io(lba, count, &mut events);
        self.forward_spindle_events(&events);
        self.audio.send_all(&events);
        self.telemetry.record_io(
            false,
            false,
            from_cyl,
            self.physics.current_cylinder,
            self.physics.geometry.total_cylinders,
            timing.target_zone,
            self.physics.current_head,
            timing.seek_ms,
            timing.total_ms(),
            byte_len as u64,
        );

        self.stats.reads += 1;
        self.stats.bytes_read += byte_len as u64;
        self.stats.total_simulated_ms += timing.total_ms();

        let delay = if self.simulate_delay {
            timing.total_duration()
        } else {
            Duration::ZERO
        };
        ScsiResponse::good(buf, delay, Some(timing))
    }

    fn handle_write(&mut self, lba: u64, count: u64, data_out: &[u8], fua: bool) -> ScsiResponse {
        if count == 0 {
            return ScsiResponse::good(Vec::new(), Duration::ZERO, None);
        }
        let expected_bytes = match count.checked_mul(SECTOR_SIZE as u64) {
            Some(n) => n as usize,
            None => return self.record_sense(0x05, 0x21, 0x00),
        };
        if lba.saturating_add(count) > self.disk.total_sectors() {
            return self.record_sense(0x05, 0x21, 0x00);
        }
        if data_out.len() < expected_bytes {
            return self.record_sense(0x05, 0x24, 0x00);
        }

        if self
            .disk
            .write_sectors(lba, &data_out[..expected_bytes])
            .is_err()
        {
            return self.record_sense(0x03, 0x0C, 0x00); // WRITE ERROR
        }

        let cache_hit = !fua && self.cache.is_enabled() && self.cache.contains_range(lba, count);
        self.cache.update_cached_write(lba, &data_out[..expected_bytes]);

        if fua {
            let _ = self.disk.sync();
        }

        if self.telemetry.is_turbo() {
            let from_cyl = self.physics.current_cylinder;
            let chs = self.physics.geometry.lba_to_chs(lba);
            self.physics.current_cylinder = chs.cylinder;
            self.physics.current_head = chs.head;
            self.telemetry.record_io(
                true,
                false,
                from_cyl,
                chs.cylinder,
                self.physics.geometry.total_cylinders,
                chs.zone,
                chs.head,
                0.0,
                0.0,
                expected_bytes as u64,
            );
            self.stats.writes += 1;
            self.stats.bytes_written += expected_bytes as u64;
            let timing = IoTiming {
                target_zone: chs.zone,
                target_cylinder: chs.cylinder,
                ..IoTiming::default()
            };
            return ScsiResponse::good(Vec::new(), Duration::ZERO, Some(timing));
        }

        let mut events: Vec<MechanicalEvent> = Vec::new();
        let timing = if cache_hit {
            self.stats.cache_hits += 1;
            let t = IoTiming {
                transfer_ms: 0.08,
                cache_hit: true,
                ..IoTiming::default()
            };
            self.telemetry.record_io(
                true,
                true,
                self.physics.current_cylinder,
                self.physics.current_cylinder,
                self.physics.geometry.total_cylinders,
                0,
                self.physics.current_head,
                0.0,
                t.total_ms(),
                expected_bytes as u64,
            );
            t
        } else {
            let from_cyl = self.physics.current_cylinder;
            let t = self.physics.simulate_io(lba, count, &mut events);
            self.forward_spindle_events(&events);
            self.audio.send_all(&events);
            self.telemetry.record_io(
                true,
                false,
                from_cyl,
                self.physics.current_cylinder,
                self.physics.geometry.total_cylinders,
                t.target_zone,
                self.physics.current_head,
                t.seek_ms,
                t.total_ms(),
                expected_bytes as u64,
            );
            t
        };

        self.stats.writes += 1;
        self.stats.bytes_written += expected_bytes as u64;
        self.stats.total_simulated_ms += timing.total_ms();

        let delay = if self.simulate_delay {
            timing.total_duration()
        } else {
            Duration::ZERO
        };
        ScsiResponse::good(Vec::new(), delay, Some(timing))
    }

    fn handle_verify(&mut self, lba: u64, count: u64) -> ScsiResponse {
        if count == 0 {
            return ScsiResponse::good(Vec::new(), Duration::ZERO, None);
        }
        if lba.saturating_add(count) > self.disk.total_sectors() {
            return self.record_sense(0x05, 0x21, 0x00);
        }
        if self.telemetry.is_turbo() {
            let from_cyl = self.physics.current_cylinder;
            let chs = self.physics.geometry.lba_to_chs(lba);
            self.physics.current_cylinder = chs.cylinder;
            self.physics.current_head = chs.head;
            self.telemetry.record_io(
                false,
                false,
                from_cyl,
                chs.cylinder,
                self.physics.geometry.total_cylinders,
                chs.zone,
                chs.head,
                0.0,
                0.0,
                count * SECTOR_SIZE as u64,
            );
            let timing = IoTiming {
                target_zone: chs.zone,
                target_cylinder: chs.cylinder,
                ..IoTiming::default()
            };
            return ScsiResponse::good(Vec::new(), Duration::ZERO, Some(timing));
        }
        let from_cyl = self.physics.current_cylinder;
        let mut events = Vec::new();
        let timing = self.physics.simulate_io(lba, count, &mut events);
        self.forward_spindle_events(&events);
        self.audio.send_all(&events);
        self.telemetry.record_io(
            false,
            false,
            from_cyl,
            self.physics.current_cylinder,
            self.physics.geometry.total_cylinders,
            timing.target_zone,
            self.physics.current_head,
            timing.seek_ms,
            timing.total_ms(),
            count * SECTOR_SIZE as u64,
        );
        let delay = if self.simulate_delay {
            timing.total_duration()
        } else {
            Duration::ZERO
        };
        ScsiResponse::good(Vec::new(), delay, Some(timing))
    }

    fn handle_sync_cache(&mut self) -> ScsiResponse {
        if self.disk.sync().is_err() {
            return self.record_sense(0x03, 0x0C, 0x00);
        }
        self.cache.clear_dirty();
        self.telemetry.record_flush();
        ScsiResponse::good(Vec::new(), Duration::ZERO, None)
    }
}

fn copy_ascii_padded(dst: &mut [u8], src: &str) {
    dst.fill(b' ');
    let bytes = src.as_bytes();
    let n = bytes.len().min(dst.len());
    dst[..n].copy_from_slice(&bytes[..n]);
}
