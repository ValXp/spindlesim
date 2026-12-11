use std::fmt;

use crate::samples::SampleBankId;

/// Acoustic character parameters that differentiate era-specific drive models.
#[derive(Debug, Clone, Copy)]
pub struct AcousticProfile {
    /// Embedded real recorded closed-case sample bank for this drive/tower character.
    pub sample_bank: SampleBankId,
    /// Relative spindle ball-bearing whine level (0.0..=1.5).
    pub whine_gain: f32,
    /// Primary bearing whine harmonic multiplier relative to spindle fundamental (RPM/60).
    pub whine_harmonic: f32,
    /// Secondary bearing resonance harmonic multiplier.
    pub whine_harmonic_2: f32,
    /// Center of the stationary bearing / housing noise band (independent of RPM).
    pub bearing_hz: f32,
    pub bearing_gain: f32,
    /// Relative shaft imbalance.
    pub shaft_gain: f32,
    /// Fraction of the airborne drive radiation escaping the closed tower.
    pub air_gain: f32,
    /// Low-frequency bearing-roughness rumble level.
    pub rumble_gain: f32,
    /// Primary case panel resonance in Hz.
    pub seek_body_hz: f32,
    /// Upper drive-bay resonance in Hz.
    pub seek_click_hz: f32,
    /// Relative loudness of actuator seeks.
    pub seek_gain: f32,
    /// Decay sharpness of seek transients (higher = crisper/drier click).
    pub seek_damping: f32,
    /// Structure-borne coupling strength into the stamped-steel drive cage / PC chassis.
    pub chassis_coupling: f32,
    /// Subtle metallic steel-cage ring excitation on hard seeks and head-park.
    pub cage_ring_gain: f32,
}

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
        spin_down_secs: 3.2,
        default_cache_mb: 2,
        acoustic: AcousticProfile {
            sample_bank: SampleBankId::BankA,
            whine_gain: 0.012,
            whine_harmonic: 29.0,
            whine_harmonic_2: 32.5,
            bearing_hz: 1280.0,
            bearing_gain: 0.05,
            shaft_gain: 0.83,
            air_gain: 0.035,
            rumble_gain: 0.18,
            seek_body_hz: 410.0,
            seek_click_hz: 3650.0,
            seek_gain: 0.64,
            seek_damping: 1.55,
            chassis_coupling: 1.00,
            cage_ring_gain: 0.22,
        },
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
        spin_down_secs: 3.5,
        default_cache_mb: 2,
        acoustic: AcousticProfile {
            sample_bank: SampleBankId::BankB,
            whine_gain: 0.008,
            whine_harmonic: 5.3,
            whine_harmonic_2: 16.0,
            bearing_hz: 640.0,
            bearing_gain: 0.03,
            shaft_gain: 0.82,
            air_gain: 0.018,
            rumble_gain: 0.23,
            seek_body_hz: 450.0,
            seek_click_hz: 2600.0,
            seek_gain: 0.52,
            seek_damping: 1.15,
            chassis_coupling: 1.18,
            cage_ring_gain: 0.18,
        },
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
        spin_up_secs: 4.8,
        spin_down_secs: 2.8,
        default_cache_mb: 2,
        acoustic: AcousticProfile {
            sample_bank: SampleBankId::BankC,
            whine_gain: 0.04,
            whine_harmonic: 12.0,
            whine_harmonic_2: 36.0,
            bearing_hz: 1130.0,
            bearing_gain: 0.04,
            shaft_gain: 0.74,
            air_gain: 0.024,
            rumble_gain: 0.14,
            seek_body_hz: 585.0,
            seek_click_hz: 2350.0,
            seek_gain: 0.82,
            seek_damping: 0.95,
            chassis_coupling: 0.88,
            cage_ring_gain: 0.30,
        },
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
        default_cache_mb: 2,
        acoustic: AcousticProfile {
            sample_bank: SampleBankId::BankB,
            whine_gain: 0.013,
            whine_harmonic: 10.0,
            whine_harmonic_2: 12.0,
            bearing_hz: 900.0,
            bearing_gain: 0.036,
            shaft_gain: 0.9,
            air_gain: 0.026,
            rumble_gain: 0.25,
            seek_body_hz: 390.0,
            seek_click_hz: 1850.0,
            seek_gain: 0.60,
            seek_damping: 1.35,
            chassis_coupling: 1.12,
            cage_ring_gain: 0.14,
        },
    },
];

pub fn find_preset(id: &str) -> Option<DrivePreset> {
    let normalized = id.trim().to_ascii_lowercase();
    PRESETS
        .iter()
        .find(|p| p.id == normalized)
        .cloned()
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
