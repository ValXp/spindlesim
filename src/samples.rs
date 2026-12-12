//! Mono 16-bit drive recordings. See assets/samples/LICENSES.md.
use std::sync::OnceLock;

pub(crate) const RATE: f64 = 44100.0;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Recording {
    Fireball,
    DiamondMax,
    Deskstar,
    Caviar,
}

pub(crate) struct SampleBank {
    pub up: Vec<f32>,
    pub idle: Vec<f32>,
    pub down: Vec<f32>,
    pub park: Vec<f32>,
    pub seeks: Vec<f32>,
}

macro_rules! bank {
    ($id:literal) => {{
        static BANK: OnceLock<SampleBank> = OnceLock::new();
        macro_rules! pcm {
            ($name:literal) => {
                decode_pcm_i16(include_bytes!(concat!(
                    "../assets/samples/",
                    $id,
                    "/",
                    $name,
                    ".pcm"
                )))
            };
        }
        BANK.get_or_init(|| SampleBank {
            up: pcm!("spin_up"),
            idle: pcm!("idle"),
            down: pcm!("spin_down"),
            park: pcm!("head_park"),
            seeks: pcm!("seeks"),
        })
    }};
}

impl Recording {
    pub fn source(self) -> &'static str {
        match self {
            Self::Fireball => "Quantum Fireball EX / Freesound 143211",
            Self::DiamondMax => "Maxtor DiamondMax Plus 8 / Freesound 143224",
            Self::Deskstar => "IBM Deskstar 22GXP / Freesound 143209",
            Self::Caviar => "WD Caviar WD800BB / Freesound 143223",
        }
    }
    pub(crate) fn bank(self) -> &'static SampleBank {
        match self {
            Self::Fireball => bank!("143211"),
            Self::DiamondMax => bank!("143224"),
            Self::Deskstar => bank!("143209"),
            Self::Caviar => bank!("143223"),
        }
    }
}

fn decode_pcm_i16(bytes: &[u8]) -> Vec<f32> {
    let count = bytes.len() / 2;
    let mut out = Vec::with_capacity(count);
    for chunk in bytes.chunks_exact(2) {
        let sample = i16::from_le_bytes([chunk[0], chunk[1]]);
        out.push(sample as f32 / 32768.0);
    }
    out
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
