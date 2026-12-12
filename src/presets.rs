use std::fmt;

pub use crate::samples::Recording as AcousticProfile;

/// Complete mechanical, geometric, SCSI identity, and acoustic specification of a drive preset.
#[derive(Debug, Clone)]
pub struct DrivePreset {
    pub id: &'static str,
    pub display_name: &'static str,
    pub year: u16,
    pub scsi_vendor: &'static str,
    pub scsi_product: &'static str,
    pub scsi_revision: &'static str,
    pub serial_prefix: &'static str,
    /// Default nominal capacity in 512-byte sectors (~30.0 GB = 58,605,120 sectors).
    pub default_sectors: u64,
    pub rpm: f64,
    pub heads: u8,
    pub zbr_zones: usize,
    /// Outer zone sustained media transfer rate in MB/s (decimal MB = 10^6 bytes).
    pub outer_mb_s: f64,
    /// Inner zone sustained media transfer rate in MB/s.
    pub inner_mb_s: f64,
    pub track_to_track_ms: f64,
    pub avg_seek_ms: f64,
    pub full_stroke_ms: f64,
    pub head_switch_ms: f64,
    pub spin_up_secs: f64,
    pub spin_down_secs: f64,
    /// Extra time included in spin_down_secs while braking builds after parking.
    pub brake_delay_secs: f64,
    pub default_cache_mb: usize,
    pub acoustic: AcousticProfile,
}

impl fmt::Display for DrivePreset {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} ({}, {} RPM, {:.1} ms avg seek, {:.0}-{:.0} MB/s ZBR)",
            self.display_name,
            self.year,
            self.rpm as u32,
            self.avg_seek_ms,
            self.inner_mb_s,
            self.outer_mb_s,
        )
    }
}

/// Exact era-typical 30.0 GB capacity (30,005,821,440 bytes = 58,605,120 x 512-byte sectors).
pub const DEFAULT_30GB_SECTORS: u64 = 58_605_120;

pub const PRESETS: &[DrivePreset] = &[
    DrivePreset {
        id: "quantum-fireball",
        display_name: "Quantum Fireball Plus LM 30GB",
        year: 2000,
        scsi_vendor: "QUANTUM ",
        scsi_product: "FIREBALLP LM30  ",
        scsi_revision: "A35.",
        serial_prefix: "QFLM30",
        default_sectors: DEFAULT_30GB_SECTORS,
        rpm: 7200.0,
        heads: 6,
        zbr_zones: 16,
        outer_mb_s: 34.0,
        inner_mb_s: 19.0,
        track_to_track_ms: 1.4,
        avg_seek_ms: 8.5,
        full_stroke_ms: 17.5,
        head_switch_ms: 1.1,
        spin_up_secs: 5.5,
        spin_down_secs: 10.5,
        brake_delay_secs: 0.0,
        default_cache_mb: 2,
        acoustic: AcousticProfile::Fireball,
    },
    DrivePreset {
        id: "maxtor-diamondmax",
        display_name: "Maxtor DiamondMax Plus 40 30GB",
        year: 2000,
        scsi_vendor: "MAXTOR  ",
        scsi_product: "53073U6         ",
        scsi_revision: "DAC1",
        serial_prefix: "MXDM30",
        default_sectors: DEFAULT_30GB_SECTORS,
        rpm: 7200.0,
        heads: 6,
        zbr_zones: 16,
        outer_mb_s: 33.0,
        inner_mb_s: 18.0,
        track_to_track_ms: 1.5,
        avg_seek_ms: 9.0,
        full_stroke_ms: 18.5,
        head_switch_ms: 1.2,
        spin_up_secs: 5.8,
        spin_down_secs: 4.3,
        brake_delay_secs: 0.0,
        default_cache_mb: 2,
        acoustic: AcousticProfile::DiamondMax,
    },
    DrivePreset {
        id: "ibm-deskstar-75gxp",
        display_name: "IBM Deskstar 75GXP 30GB (DTLA-307030)",
        year: 2000,
        scsi_vendor: "IBM     ",
        scsi_product: "DTLA-307030     ",
        scsi_revision: "TX4O",
        serial_prefix: "DTLA30",
        default_sectors: DEFAULT_30GB_SECTORS,
        rpm: 7200.0,
        heads: 4,
        zbr_zones: 16,
        outer_mb_s: 37.0,
        inner_mb_s: 20.0,
        track_to_track_ms: 1.3,
        avg_seek_ms: 8.5,
        full_stroke_ms: 16.5,
        head_switch_ms: 1.0,
        spin_up_secs: 3.3,
        spin_down_secs: 3.9 + 0.3,
        brake_delay_secs: 0.3,
        default_cache_mb: 2,
        acoustic: AcousticProfile::Deskstar,
    },
    DrivePreset {
        id: "wd-caviar",
        display_name: "Western Digital Caviar 300AB 30GB",
        year: 2001,
        scsi_vendor: "WDC     ",
        scsi_product: "WD300AB-00BVA0  ",
        scsi_revision: "21.0",
        serial_prefix: "WD30AB",
        default_sectors: DEFAULT_30GB_SECTORS,
        rpm: 5400.0,
        heads: 4,
        zbr_zones: 16,
        outer_mb_s: 26.0,
        inner_mb_s: 14.0,
        track_to_track_ms: 1.8,
        avg_seek_ms: 11.5,
        full_stroke_ms: 21.5,
        head_switch_ms: 1.4,
        spin_up_secs: 6.2,
        spin_down_secs: 4.0,
        brake_delay_secs: 0.0,
        default_cache_mb: 2,
        acoustic: AcousticProfile::Caviar,
    },
];

pub fn find_preset(id: &str) -> Option<DrivePreset> {
    let normalized = id.trim().to_ascii_lowercase();
    PRESETS.iter().find(|p| p.id == normalized).cloned()
}

/// Resolve a preset by ID (case-insensitive) or 1-based menu index (`"1"`..=`"4"`).
pub fn resolve_preset(spec: &str) -> Option<DrivePreset> {
    let trimmed = spec.trim();
    if let Ok(idx) = trimmed.parse::<usize>() {
        if idx >= 1 && idx <= PRESETS.len() {
            return Some(PRESETS[idx - 1].clone());
        }
    }
    find_preset(trimmed)
}
