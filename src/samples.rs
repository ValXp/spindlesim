//! Embedded real recorded closed-case hard drive sample banks.
//!
//! All bundled samples are derived from permissively licensed real hard drive
//! recordings (CC0 1.0 Public Domain and CC BY 4.0 with attribution—see
//! `assets/samples/LICENSES.md`), shaped for a heavy closed steel PC tower
//! sitting on the floor at desk listening distance.

use std::sync::OnceLock;

/// Native sample rate of all embedded mono 16-bit PCM sample banks.
pub const BANK_SAMPLE_RATE: f32 = 24_000.0;

/// Number of distinct real mechanical seek slices per bank (sorted light -> heavy).
pub const SEEK_SLICE_COUNT: usize = 16;

/// Identifies which real recorded drive/case sample bank a preset uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SampleBankId {
    /// Bank A: Seagate ST314220A (CC0) in a classic stamped-steel ATX tower.
    BankA,
    /// Bank B: Western Digital 7200 RPM (CC0) + damped seeks in a sound-damped steel tower.
    BankB,
    /// Bank C: IBM DJNA-371350 (CC0) in a resonant floor-standing steel tower.
    BankC,
}

/// Decoded mono `f32` real-drive sample bank, initialized lazily once per process.
pub struct SampleBank {
    pub id: SampleBankId,
    pub sample_rate: f32,
    pub nominal_rpm: f32,
    pub spin_up: Vec<f32>,
    pub idle: Vec<f32>,
    pub spin_down: Vec<f32>,
    pub head_park: Vec<f32>,
    pub seeks: Vec<Vec<f32>>,
}

static BANK_A: OnceLock<SampleBank> = OnceLock::new();
static BANK_B: OnceLock<SampleBank> = OnceLock::new();
static BANK_C: OnceLock<SampleBank> = OnceLock::new();

const BANK_A_SPIN_UP: &[u8] = include_bytes!("../assets/samples/bank_a/spin_up.pcm");
const BANK_A_IDLE: &[u8] = include_bytes!("../assets/samples/bank_a/idle.pcm");
const BANK_A_SPIN_DOWN: &[u8] = include_bytes!("../assets/samples/bank_a/spin_down.pcm");
const BANK_A_HEAD_PARK: &[u8] = include_bytes!("../assets/samples/bank_a/head_park.pcm");
const BANK_A_SEEKS: &[u8] = include_bytes!("../assets/samples/bank_a/seeks.pcm");

const BANK_B_SPIN_UP: &[u8] = include_bytes!("../assets/samples/bank_b/spin_up.pcm");
const BANK_B_IDLE: &[u8] = include_bytes!("../assets/samples/bank_b/idle.pcm");
const BANK_B_SPIN_DOWN: &[u8] = include_bytes!("../assets/samples/bank_b/spin_down.pcm");
const BANK_B_HEAD_PARK: &[u8] = include_bytes!("../assets/samples/bank_b/head_park.pcm");
const BANK_B_SEEKS: &[u8] = include_bytes!("../assets/samples/bank_b/seeks.pcm");

const BANK_C_SPIN_UP: &[u8] = include_bytes!("../assets/samples/bank_c/spin_up.pcm");
const BANK_C_IDLE: &[u8] = include_bytes!("../assets/samples/bank_c/idle.pcm");
const BANK_C_SPIN_DOWN: &[u8] = include_bytes!("../assets/samples/bank_c/spin_down.pcm");
const BANK_C_HEAD_PARK: &[u8] = include_bytes!("../assets/samples/bank_c/head_park.pcm");
const BANK_C_SEEKS: &[u8] = include_bytes!("../assets/samples/bank_c/seeks.pcm");

fn decode_pcm_i16(bytes: &[u8]) -> Vec<f32> {
    let count = bytes.len() / 2;
    let mut out = Vec::with_capacity(count);
    for chunk in bytes.chunks_exact(2) {
        let sample = i16::from_le_bytes([chunk[0], chunk[1]]);
        out.push(sample as f32 / 32768.0);
    }
    out
}

fn decode_seek_slices(bytes: &[u8], count: usize) -> Vec<Vec<f32>> {
    let all = decode_pcm_i16(bytes);
    let slice_len = all.len() / count.max(1);
    let mut slices = Vec::with_capacity(count);
    for i in 0..count {
        let start = i * slice_len;
        let end = (start + slice_len).min(all.len());
        slices.push(all[start..end].to_vec());
    }
    slices
}

fn build_bank(
    id: SampleBankId,
    spin_up: &[u8],
    idle: &[u8],
    spin_down: &[u8],
    head_park: &[u8],
    seeks: &[u8],
) -> SampleBank {
    SampleBank {
        id,
        sample_rate: BANK_SAMPLE_RATE,
        nominal_rpm: 7200.0,
        spin_up: decode_pcm_i16(spin_up),
        idle: decode_pcm_i16(idle),
        spin_down: decode_pcm_i16(spin_down),
        head_park: decode_pcm_i16(head_park),
        seeks: decode_seek_slices(seeks, SEEK_SLICE_COUNT),
    }
}

/// Return a static reference to the decoded sample bank for `id`.
pub fn get_bank(id: SampleBankId) -> &'static SampleBank {
    match id {
        SampleBankId::BankA => BANK_A.get_or_init(|| {
            build_bank(
                SampleBankId::BankA,
                BANK_A_SPIN_UP,
                BANK_A_IDLE,
                BANK_A_SPIN_DOWN,
                BANK_A_HEAD_PARK,
                BANK_A_SEEKS,
            )
        }),
        SampleBankId::BankB => BANK_B.get_or_init(|| {
            build_bank(
                SampleBankId::BankB,
                BANK_B_SPIN_UP,
                BANK_B_IDLE,
                BANK_B_SPIN_DOWN,
                BANK_B_HEAD_PARK,
                BANK_B_SEEKS,
            )
        }),
        SampleBankId::BankC => BANK_C.get_or_init(|| {
            build_bank(
                SampleBankId::BankC,
                BANK_C_SPIN_UP,
                BANK_C_IDLE,
                BANK_C_SPIN_DOWN,
                BANK_C_HEAD_PARK,
                BANK_C_SEEKS,
            )
        }),
    }
}

/// Linear interpolation lookup in a finite buffer (returns `0.0` out of bounds).
#[inline]
pub fn sample_linear(buf: &[f32], pos: f64) -> f32 {
    if buf.is_empty() || pos < 0.0 {
        return 0.0;
    }
    let idx = pos as usize;
    if idx >= buf.len() {
        return 0.0;
    }
    let frac = (pos - idx as f64) as f32;
    let s0 = buf[idx];
    let s1 = if idx + 1 < buf.len() {
        buf[idx + 1]
    } else {
        0.0
    };
    s0 + (s1 - s0) * frac
}

/// Linear interpolation lookup in a seamlessly looping buffer.
#[inline]
pub fn sample_loop_linear(buf: &[f32], pos: f64) -> f32 {
    let len = buf.len();
    if len == 0 {
        return 0.0;
    }
    let wrapped = pos.rem_euclid(len as f64);
    let idx = wrapped as usize;
    let next = if idx + 1 < len { idx + 1 } else { 0 };
    let frac = (wrapped - idx as f64) as f32;
    buf[idx] + (buf[next] - buf[idx]) * frac
}
