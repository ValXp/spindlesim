#!/usr/bin/env python3
"""Build the 44.1 kHz ST314220A sound from Freesound 321503 (CC0).

Usage: python3 scripts/build_seagate.py /path/to/seagate.mp3
Decode once at the native rate. Keep 9–24, 36–51, 63–93 and 103–115 s
out of this bank for comparing other passages from the same recording.
"""
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.signal import butter, find_peaks, sosfiltfilt

RATE = 44100
OUT = Path(__file__).resolve().parents[1] / "assets" / "samples" / "seagate"
GAIN = 0.245


def span(x, start, end):
    return x[round(RATE * start):round(RATE * end)].copy()


def write(name, x):
    assert np.isfinite(x).all() and np.max(np.abs(x)) < 1
    (OUT / (name + ".pcm")).write_bytes(np.rint(x * 32767).astype("<i2").tobytes())


def filtered(x, cutoff, kind):
    return sosfiltfilt(butter(4, cutoff, btype=kind, fs=RATE, output="sos"), x)


def motor_loop(x):
    # Blend at the same shaft phase. A linear blend keeps the 120 Hz line
    # steady, while equal-power weights keep the broadband floor steady.
    # Align the first shaft cycle to the final 50 ms of the startup.
    seg = span(x, 116.40, 127.66)[22:]
    overlap = round(.25 * RATE)
    # Compensate ~1.2 radians of accumulated phase over 11 seconds.
    period = 11 * RATE - 71
    low = filtered(seg, 230, "lowpass")
    high = seg - low
    u = np.linspace(0, np.pi / 2, overlap)
    out = seg[:period].copy()
    out[:overlap] = (low[:overlap] * np.sin(u)**2 + low[period:period+overlap] * np.cos(u)**2
                     + high[:overlap] * np.sin(u) + high[period:period+overlap] * np.cos(u))
    return out


def impacts(x):
    # Use one broadband gain per instant, preserving the phase and decay of
    # each recorded strike. Exclude the shaft and stationary high hiss.
    band = filtered(x, 195, "highpass")
    energy = gaussian_filter1d(filtered(x, [850, 5500], "bandpass")**2, RATE * .00085)
    weight = np.clip((energy - .0019) / .004, 0, 1)
    return band * gaussian_filter1d(weight, RATE * .00035), energy


def grains(raw, start, end, count, duration, paired=False):
    hits, energy = impacts(span(raw, start, end))
    n = round(duration * RATE)
    peaks, _ = find_peaks(energy, height=.010, distance=round(.045 * RATE))
    peaks = peaks[(peaks > RATE * .01) & (peaks < len(hits) - n)]
    if paired:
        # Select measured double impacts for the longer isolated strokes.
        peaks = [i for i in peaks
                 if energy[i+round(.009*RATE):i+round(.015*RATE)].max() > .008]
        peaks = np.asarray(peaks)
    assert len(peaks) >= count
    result = []
    for peak in peaks[np.linspace(0, len(peaks) - 1, count, dtype=int)]:
        first = peak - round(.003 * RATE)
        y = hits[first:first+n].copy()
        y[:44] *= np.linspace(0, 1, 44)
        y[-220:] *= np.linspace(1, 0, 220)
        result.append(y)
    return np.concatenate(result)


def main(path):
    rate = subprocess.check_output(["ffprobe", "-v", "error", "-select_streams", "a:0",
                                    "-show_entries", "stream=sample_rate", "-of", "csv=p=0", path])
    if int(rate.strip().strip(b',')) != RATE:
        raise ValueError("Expected the 44.1 kHz Seagate recording")
    data = subprocess.check_output(["ffmpeg", "-v", "error", "-i", path,
                                    "-ac", "1", "-f", "f32le", "-"])
    x = np.frombuffer(data, "<f4").astype(float)
    OUT.mkdir(parents=True, exist_ok=True)
    up = span(x, 1.65, 7.15)
    up[:882] *= np.linspace(0, 1, 882)
    write("spin_up", up * GAIN)
    write("idle", motor_loop(x) * GAIN)

    # The latch is at 128.36 s. Remove it from the coast before giving
    # the actuator its own gain, so SCSI STOP produces one impact.
    coast = span(x, 128.20, 131.40)
    latch, _ = impacts(coast[:round(.22 * RATE)])
    latch[:round(.14 * RATE)] = 0
    latch[round(.20 * RATE):] = 0
    coast[:len(latch)] -= latch
    write("spin_down", coast * GAIN)
    write("head_park", latch * GAIN * .70)
    # 16 isolated strokes, then 32 short multi-stroke textures. A grain
    # continues only while the engine receives actual mechanical events.
    singles = grains(x, 94, 102, 8, .021) * .90
    doubles = grains(x, 53, 62, 8, .021, paired=True) * .75
    write("singles", np.concatenate([singles, doubles]) * GAIN)
    clusters = [grains(x, a, b, 16, .120) for a, b in [(27, 35), (53, 62)]]
    write("clusters", np.concatenate(clusters) * GAIN * .78)


if __name__ == "__main__":
    main(sys.argv[1])
