#!/usr/bin/env python3
"""Build embedded real-recorded closed-case hard drive sample banks for spindlesim.

Sources (all permissively licensed — see assets/samples/LICENSES.md):
- seagate.mp3 (CC0 1.0, viertelnachvier, Freesound 321503 — Seagate ST314220A)
- ibm.mp3     (CC0 1.0, viertelnachvier, Freesound 321502 — IBM DJNA-371350)
- wd.mp3      (CC0 1.0, conath, Freesound 465592 — Western Digital 7200 RPM)
- park.mp3    (CC BY 4.0, eardeer, Freesound 401271 — Toshiba MQ01UBD100 contact mic)
"""
import os, subprocess, sys
import numpy as np
from scipy.io import wavfile
from scipy.signal import butter, sosfiltfilt, stft, istft, find_peaks

REF = sys.argv[1] if len(sys.argv) > 1 else "/root/.local/share/spindlesim/reference-recordings"
TMP = "/tmp/spindlesim-listen"
OUT_ASSETS = "/root/spindlesim/assets/samples"
os.makedirs(TMP, exist_ok=True)
SR = 24000


def load_24k(fname):
    wav = f"{TMP}/_{fname}.24k.wav"
    if not os.path.exists(wav):
        subprocess.run(
            ["ffmpeg", "-y", "-v", "error", "-i", f"{REF}/{fname}", "-ar", str(SR), "-ac", "1", wav],
            check=True,
        )
    sr, data = wavfile.read(wav)
    assert sr == SR
    return data.astype(np.float64) / 32768.0


def biquad_peak(fc, gain_db, q, sr=SR):
    A = 10 ** (gain_db / 40.0)
    w0 = 2 * np.pi * fc / sr
    alpha = np.sin(w0) / (2 * q)
    b0 = 1 + alpha * A
    b1 = -2 * np.cos(w0)
    b2 = 1 - alpha * A
    a0 = 1 + alpha / A
    a1 = -2 * np.cos(w0)
    a2 = 1 - alpha / A
    return np.array([[b0 / a0, b1 / a0, b2 / a0, 1.0, a1 / a0, a2 / a0]])


def biquad_highshelf(fc, gain_db, slope=0.7, sr=SR):
    A = 10 ** (gain_db / 40.0)
    w0 = 2 * np.pi * fc / sr
    alpha = np.sin(w0) / 2 * np.sqrt((A + 1 / A) * (1 / slope - 1) + 2)
    cs = np.cos(w0)
    sq = 2 * np.sqrt(A) * alpha
    b0 = A * ((A + 1) + (A - 1) * cs + sq)
    b1 = -2 * A * ((A - 1) + (A + 1) * cs)
    b2 = A * ((A + 1) + (A - 1) * cs - sq)
    a0 = (A + 1) - (A - 1) * cs + sq
    a1 = 2 * ((A - 1) - (A + 1) * cs)
    a2 = (A + 1) - (A - 1) * cs - sq
    return np.array([[b0 / a0, b1 / a0, b2 / a0, 1.0, a1 / a0, a2 / a0]])


def closed_case_filter(x, lp_hz, panel_hz, panel_db, bay_hz, bay_db, shelf_hz, shelf_db, hp_hz=45.0):
    sos_hp = butter(2, hp_hz / (SR / 2), btype="high", output="sos")
    y = sosfiltfilt(sos_hp, x)
    # Closed heavy steel PC tower acoustic attenuation (eliminates close-mic air hiss)
    sos_lp = butter(3, lp_hz / (SR / 2), btype="low", output="sos")
    y = sosfiltfilt(sos_lp, y)
    y = sosfiltfilt(biquad_highshelf(shelf_hz, shelf_db, 0.7), y)
    # Structure-borne steel panel & drive-bay resonance
    if abs(panel_db) > 0.1:
        y = sosfiltfilt(biquad_peak(panel_hz, panel_db, 1.5), y)
    if abs(bay_db) > 0.1:
        y = sosfiltfilt(biquad_peak(bay_hz, bay_db, 1.6), y)
    return y


def make_seamless_loop(seg, xfade_s=0.30):
    xf = int(xfade_s * SR)
    L = len(seg) - xf
    assert L > xf
    body = seg[:L].copy()
    tail = seg[L : L + xf]
    t = np.linspace(0, np.pi / 2, xf)
    body[:xf] = body[:xf] * np.sin(t) + tail * np.cos(t)
    return body


def spectral_subtract_idle(clip, idle_ref, alpha=1.45, floor=0.015):
    nperseg = 512
    noverlap = 384
    _, _, Z_idle = stft(idle_ref, fs=SR, nperseg=nperseg, noverlap=noverlap)
    idle_mag = np.mean(np.abs(Z_idle), axis=1, keepdims=True)
    _, _, Z_clip = stft(clip, fs=SR, nperseg=nperseg, noverlap=noverlap)
    mag = np.abs(Z_clip)
    phase = np.angle(Z_clip)
    gain = np.maximum(floor, 1.0 - alpha * (idle_mag / (mag + 1e-9)))
    Z_clean = (mag * gain) * np.exp(1j * phase)
    _, y = istft(Z_clean, fs=SR, nperseg=nperseg, noverlap=noverlap)
    return y[: len(clip)]


def fade_edges(x, in_ms=3.0, out_ms=15.0):
    y = x.copy()
    ni = min(len(y) // 3, int(in_ms * SR / 1000.0))
    no = min(len(y) // 2, int(out_ms * SR / 1000.0))
    if ni > 1:
        y[:ni] *= 0.5 * (1 - np.cos(np.linspace(0, np.pi, ni)))
    if no > 1:
        y[-no:] *= 0.5 * (1 + np.cos(np.linspace(0, np.pi, no)))
    return y


def extract_seeks(raw, idle_ref, search_ranges, n_slices=16, slice_ms=65, pre_ms=8):
    sos_det = butter(3, [250 / (SR / 2), 4000 / (SR / 2)], btype="band", output="sos")
    det_sig = sosfiltfilt(sos_det, raw)
    win = int(0.002 * SR)
    env = np.sqrt(np.convolve(det_sig**2, np.ones(win) / win, mode="same"))
    idle_det = sosfiltfilt(sos_det, idle_ref)
    idle_rms = np.sqrt(np.mean(idle_det**2))

    candidates = []
    min_dist = int(0.085 * SR)
    for t0, t1 in search_ranges:
        s0, s1 = int(t0 * SR), int(t1 * SR)
        seg_env = env[s0:s1]
        peaks, _ = find_peaks(seg_env, height=idle_rms * 2.2, prominence=idle_rms * 1.4, distance=min_dist)
        for p in peaks:
            idx = s0 + p
            p0 = max(0, idx - int(pre_ms * SR / 1000.0))
            p1 = min(len(raw), p0 + int(slice_ms * SR / 1000.0))
            if p1 - p0 < int(slice_ms * SR / 1000.0):
                continue
            e = float(np.sqrt(np.mean(det_sig[p0:p1] ** 2)))
            candidates.append((e, p0, p1))

    candidates.sort(key=lambda c: c[0])
    assert len(candidates) >= n_slices, f"Only found {len(candidates)} seeks"
    hi = max(n_slices, int(len(candidates) * 0.95))
    lo = int(len(candidates) * 0.05)
    idxs = np.linspace(lo, hi - 1, n_slices).astype(int)
    slices = []
    for k in idxs:
        _, p0, p1 = candidates[k]
        pad = 512
        a0 = max(0, p0 - pad)
        a1 = min(len(raw), p1 + pad)
        cleaned = spectral_subtract_idle(raw[a0:a1], idle_ref, alpha=1.40, floor=0.015)
        sl = cleaned[(p0 - a0) : (p1 - a0)]
        slices.append(fade_edges(sl, in_ms=2.5, out_ms=16.0))
    return slices


def save_pcm(path, x):
    y = np.clip(x, -0.98, 0.98)
    with open(path, "wb") as f:
        f.write((y * 32767.0).astype("<i2").tobytes())


def main():
    seagate = load_24k("seagate.mp3")
    ibm = load_24k("ibm.mp3")
    wd = load_24k("wd.mp3")
    park = load_24k("park.mp3")

    pk_idle_raw = park[int(40.0 * SR) : int(42.5 * SR)]
    pk_raw = spectral_subtract_idle(park[int(53.15 * SR) : int(53.40 * SR)], pk_idle_raw, alpha=1.35)

    # --- BANK A: Classic stamped-steel ATX tower (Antec SLK3000B character, Seagate ST314220A) ---
    sg_idle_raw = seagate[int(50.0 * SR) : int(52.5 * SR)]
    sg_spinup_raw = seagate[int(1.65 * SR) : int(7.45 * SR)]
    sg_spindown_raw = seagate[int(128.2 * SR) : int(132.2 * SR)]
    sg_park_raw = spectral_subtract_idle(seagate[int(128.05 * SR) : int(128.30 * SR)], sg_idle_raw, alpha=1.35)

    def shape_a_spindle(x):
        return closed_case_filter(x, lp_hz=820, panel_hz=155, panel_db=4.0, bay_hz=390, bay_db=-2.0, shelf_hz=700, shelf_db=-12.0)

    def shape_a_seek(x):
        # Heavy closed steel tower: strong 155 Hz panel coupling, warm woody mid-click, clean HF roll-off
        return closed_case_filter(x, lp_hz=920, panel_hz=158, panel_db=11.0, bay_hz=520, bay_db=-2.0, shelf_hz=650, shelf_db=-10.0)

    a_idle = make_seamless_loop(shape_a_spindle(sg_idle_raw), 0.30)
    a_spinup = fade_edges(shape_a_spindle(sg_spinup_raw), in_ms=35.0, out_ms=20.0)
    a_spindown = fade_edges(shape_a_spindle(sg_spindown_raw), in_ms=15.0, out_ms=180.0)
    a_seeks_raw = extract_seeks(seagate, sg_idle_raw, [(15.0, 49.0), (54.0, 120.0)], n_slices=16, slice_ms=65)
    a_seeks = [fade_edges(shape_a_seek(s), 2.5, 16.0) for s in a_seeks_raw]
    a_park = fade_edges(
        shape_a_seek(
            sg_park_raw / (np.max(np.abs(sg_park_raw)) + 1e-9) * 0.58
            + pk_raw / (np.max(np.abs(pk_raw)) + 1e-9) * 0.42
        ),
        2.0,
        25.0,
    )

    a_spindle_gain = 0.055 / (np.sqrt(np.mean(a_idle**2)) + 1e-9)
    a_idle *= a_spindle_gain
    a_spinup *= a_spindle_gain
    a_spindown *= a_spindle_gain
    a_seek_ref = np.percentile([np.max(np.abs(s)) + 1e-9 for s in a_seeks], 90)
    a_seeks = [np.clip(s * (0.78 / a_seek_ref), -0.92, 0.92) for s in a_seeks]
    a_park = a_park * (0.72 / (np.max(np.abs(a_park)) + 1e-9))

    # --- BANK B: Heavy sound-damped steel tower (Antec P180 character, WD 7200 RPM + damped seeks) ---
    wd_idle_raw = wd[int(15.5 * SR) : int(18.0 * SR)]
    wd_spinup_raw = wd[int(3.6 * SR) : int(9.6 * SR)]
    wd_spindown_raw = wd[int(23.5 * SR) : int(27.5 * SR)]
    wd_park_raw = spectral_subtract_idle(wd[int(23.45 * SR) : int(23.70 * SR)], wd_idle_raw, alpha=1.25)

    def shape_b_spindle(x):
        return closed_case_filter(x, lp_hz=680, panel_hz=140, panel_db=3.5, bay_hz=360, bay_db=-3.0, shelf_hz=600, shelf_db=-14.0)

    def shape_b_seek(x):
        # Damped steel tower: softer, tighter low-mid knocks, very clean HF suppression
        return closed_case_filter(x, lp_hz=760, panel_hz=148, panel_db=10.5, bay_hz=420, bay_db=-3.0, shelf_hz=550, shelf_db=-12.0)

    b_idle = make_seamless_loop(shape_b_spindle(wd_idle_raw), 0.30)
    b_spinup = fade_edges(shape_b_spindle(wd_spinup_raw), in_ms=40.0, out_ms=20.0)
    b_spindown = fade_edges(shape_b_spindle(wd_spindown_raw), in_ms=15.0, out_ms=200.0)
    b_seeks_raw = extract_seeks(seagate, sg_idle_raw, [(20.0, 48.0), (80.0, 115.0)], n_slices=16, slice_ms=58)
    b_seeks = [fade_edges(shape_b_seek(s), 3.0, 18.0) for s in b_seeks_raw]
    b_park = fade_edges(
        shape_b_seek(
            wd_park_raw / (np.max(np.abs(wd_park_raw)) + 1e-9) * 0.72
            + pk_raw / (np.max(np.abs(pk_raw)) + 1e-9) * 0.28
        ),
        2.5,
        30.0,
    )

    b_spindle_gain = 0.044 / (np.sqrt(np.mean(b_idle**2)) + 1e-9)
    b_idle *= b_spindle_gain
    b_spinup *= b_spindle_gain
    b_spindown *= b_spindle_gain
    b_seek_ref = np.percentile([np.max(np.abs(s)) + 1e-9 for s in b_seeks], 90)
    b_seeks = [np.clip(s * (0.68 / b_seek_ref), -0.88, 0.88) for s in b_seeks]
    b_park = b_park * (0.64 / (np.max(np.abs(b_park)) + 1e-9))

    # --- BANK C: Resonant floor-standing steel tower (IBM DJNA-371350 Deskstar character) ---
    ibm_idle_raw = ibm[int(93.0 * SR) : int(95.5 * SR)]
    ibm_spinup_raw = ibm[int(1.85 * SR) : int(7.25 * SR)]
    ibm_spindown_raw = ibm[int(149.2 * SR) : int(153.2 * SR)]
    ibm_park_raw = spectral_subtract_idle(ibm[int(149.10 * SR) : int(149.35 * SR)], ibm_idle_raw, alpha=1.35)

    def shape_c_spindle(x):
        return closed_case_filter(x, lp_hz=960, panel_hz=135, panel_db=4.5, bay_hz=640, bay_db=-2.0, shelf_hz=800, shelf_db=-13.0)

    def shape_c_seek(x):
        # Resonant floor-standing steel tower: deeper 135 Hz panel thump + punchy IBM chatter
        return closed_case_filter(x, lp_hz=1020, panel_hz=135, panel_db=12.5, bay_hz=620, bay_db=-1.5, shelf_hz=720, shelf_db=-10.0)

    c_idle = make_seamless_loop(shape_c_spindle(ibm_idle_raw), 0.30)
    c_spinup = fade_edges(shape_c_spindle(ibm_spinup_raw), in_ms=35.0, out_ms=20.0)
    c_spindown = fade_edges(shape_c_spindle(ibm_spindown_raw), in_ms=15.0, out_ms=180.0)
    c_seeks_raw = extract_seeks(ibm, ibm_idle_raw, [(15.0, 90.0), (98.0, 142.0)], n_slices=16, slice_ms=68)
    c_seeks = [fade_edges(shape_c_seek(s), 2.5, 16.0) for s in c_seeks_raw]
    c_park = fade_edges(
        shape_c_seek(
            ibm_park_raw / (np.max(np.abs(ibm_park_raw)) + 1e-9) * 0.65
            + pk_raw / (np.max(np.abs(pk_raw)) + 1e-9) * 0.35
        ),
        2.0,
        25.0,
    )

    c_spindle_gain = 0.056 / (np.sqrt(np.mean(c_idle**2)) + 1e-9)
    c_idle *= c_spindle_gain
    c_spinup *= c_spindle_gain
    c_spindown *= c_spindle_gain
    c_seek_ref = np.percentile([np.max(np.abs(s)) + 1e-9 for s in c_seeks], 90)
    c_seeks = [np.clip(s * (0.84 / c_seek_ref), -0.92, 0.92) for s in c_seeks]
    c_park = c_park * (0.78 / (np.max(np.abs(c_park)) + 1e-9))

    for name, su, idl, sd, pk, sks in [
        ("bank_a", a_spinup, a_idle, a_spindown, a_park, a_seeks),
        ("bank_b", b_spinup, b_idle, b_spindown, b_park, b_seeks),
        ("bank_c", c_spinup, c_idle, c_spindown, c_park, c_seeks),
    ]:
        bdir = f"{OUT_ASSETS}/{name}"
        os.makedirs(bdir, exist_ok=True)
        save_pcm(f"{bdir}/spin_up.pcm", su)
        save_pcm(f"{bdir}/idle.pcm", idl)
        save_pcm(f"{bdir}/spin_down.pcm", sd)
        save_pcm(f"{bdir}/head_park.pcm", pk)
        save_pcm(f"{bdir}/seeks.pcm", np.concatenate(sks))
        total_kb = sum(os.path.getsize(f"{bdir}/{fn}") for fn in os.listdir(bdir)) / 1024
        print(f"{name}: {len(sks)} seeks x {len(sks[0])} samples, total={total_kb:.1f} KB")


if __name__ == "__main__":
    main()
