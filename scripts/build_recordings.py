#!/usr/bin/env python3
"""Build the embedded 44.1 kHz banks from Klerrp's four CC0 HQ previews.

Usage: python3 scripts/build_recordings.py DIRECTORY
Inputs: <Freesound ID>.mp3. Requires NumPy, SciPy and FFmpeg with rubberband.
"""
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy import signal
from scipy.ndimage import gaussian_filter1d

RATE = 44100
OUT = Path(__file__).resolve().parents[1] / "assets" / "samples"
# ID, shaft speed conversion, startup, idle, actuator, latch, end, preset durations.
# The EX has calibration strokes instead of an extended write workload.
CUTS = [
    (143211, 4/3, (.27, 3.55), (6.7, 11.65), (3.67, 6.25), 11.866, 18.4, 5.5, 10.5),
    (143224, 1, (1.12, 3.62), (9.2, 14.0), (25, 60), 65.168, 67.51, 5.8, 4.3),
    (143209, 120/121.5, (.96, 6.13), (10.45, 19.87), (20.2, 27), 47.504, 51.5, 3.3, 4.2),
    (143223, 3/4, (.90, 2.61), (4.5, 14.33), (15, 32.6), 38.953, 42.55, 6.2, 4.0),
]


def span(x, a, b):
    return x[round(RATE*a):round(RATE*b)].copy()


def filtered(x, lo, hi):
    return signal.sosfiltfilt(signal.butter(4, [lo, hi], fs=RATE, btype="bandpass", output="sos"), x)


def rms(x):
    return np.mean(x*x)**.5


def motor(x, speed):
    # Remove mains rumble and soften the piercing close-mic upper harmonics.
    from fractions import Fraction
    ratio = Fraction(1 / speed).limit_denominator(1000)
    x = signal.resample_poly(x, ratio.numerator, ratio.denominator)
    return .36 * filtered(x, 65, 15000) + .64 * filtered(x, 65, 4200)


def stretch(x, duration):
    # Offline only. Keep the shaft pitch independent of the preset ramp length.
    n = round(duration * RATE)
    fmt = ["-ar", str(RATE), "-ac", "1", "-f", "f32le"]
    data = subprocess.check_output(["ffmpeg", "-v", "error", *fmt, "-i", "-",
        "-af", f"rubberband=tempo={len(x)/n}:pitchq=quality", *fmt, "-"],
        input=x.astype("<f4").tobytes())
    y = np.frombuffer(data, "<f4").astype(float)
    return np.pad(y, (0, max(0, n-len(y))))[:n]


def idle_loop(x):
    # Match dominant motor tones within two revolutions. Crossfade the ends
    # inside the buffer so that the wrap itself is an original sample pair.
    n = round(.30 * RATE)
    offset = np.argmax(signal.correlate(x[:n+1050], x[-n:], mode="valid"))
    x = x[offset:]
    a, b = x[-n:], x[:n]
    t = np.linspace(0, np.pi/2, n)
    corr = np.clip(np.corrcoef(a, b)[0,1], 0, 1)
    mixed = (a*np.cos(t) + b*np.sin(t)) / np.sqrt(1+corr*np.sin(2*t))
    return np.concatenate([mixed, x[n:-n]])


def isolate(x, idle):
    # Suppress stationary motor lines before selecting head impacts.
    opts = dict(nperseg=1024, noverlap=896)
    floor = np.mean(abs(signal.stft(idle, **opts)[2])**2, axis=1)**.5
    spec = signal.stft(x, **opts)[2]
    spec *= np.clip(1 - 2.2*floor[:, None]/(abs(spec)+1e-10), 0, 1)
    return filtered(signal.istft(spec, **opts)[1], 430, 9000)


def stroke(x, center, size, level):
    y = x[center-132:center-132+size].copy()
    y[:88] *= np.linspace(0, 1, 88)
    y[-220:] *= np.linspace(1, 0, 220)
    return y * min(level/rms(y), .60/np.max(abs(y)))


def build(src, ident, speed, start, steady, hits, latch, end, up_time, down_time):
    data = subprocess.check_output(["ffmpeg", "-v", "error", "-i", src / f"{ident}.mp3",
                                    "-ac", "1", "-ar", str(RATE), "-f", "f32le", "-"])
    x = np.frombuffer(data, "<f4").astype(float)
    clean = span(x, *steady)
    idle = idle_loop(motor(clean, speed))
    gain = .046/rms(idle)
    # Preserve short recorded starts at native speed. Let each drive finish
    # settling at its own steady pitch during the remaining ready delay.
    up = motor(span(x, *start), speed)
    n = round(up_time * RATE)
    if len(up) > n:
        up = stretch(up, up_time)
    else:
        cross = round(.09 * RATE)
        shift = np.argmax(signal.correlate(idle[:cross+1050], up[-cross:], mode="valid"))
        bed = np.roll(idle, -shift)[:n-len(up)+cross].copy()
        theta = np.linspace(0, np.pi/2, cross)
        bed[:cross] = up[-cross:] * np.cos(theta) + bed[:cross] * np.sin(theta)
        up = np.concatenate([up[:-cross], bed])
    up *= gain
    up[:882] *= np.linspace(0, 1, 882)
    # Separate the retract impulse so only one park is heard per STOP.
    down = stretch(motor(span(x, latch+.085, end), speed), down_time) * gain
    down[-RATE//3:] *= np.linspace(1, 0, RATE//3)
    park = isolate(span(x, latch-.030, latch+.120), clean)
    park = stroke(park, round(.030*RATE), round(.085*RATE), .058)
    head = isolate(span(x, *hits), clean)
    energy = gaussian_filter1d(head**2, 35)
    peaks = signal.find_peaks(energy, distance=round(.035*RATE))[0]
    peaks = peaks[(peaks>132) & (peaks<len(head)-round(.021*RATE))]
    selected = peaks[np.argsort(energy[peaks])[-16:]]
    assert len(selected) == 16
    seeks = np.concatenate([stroke(head, i, round(.021*RATE), .052) for i in selected])
    dest = OUT / str(ident)
    dest.mkdir(exist_ok=True)
    for name, y in dict(spin_up=up, idle=idle*gain, spin_down=down,
                        head_park=park, seeks=seeks).items():
        print(ident, name, round(len(y)/RATE, 3), round(rms(y), 4), round(max(abs(y)), 4))
        assert np.isfinite(y).all() and 0 < np.max(abs(y)) < .99
        (dest / f"{name}.pcm").write_bytes(np.rint(y*32767).astype("<i2").tobytes())


if __name__ == "__main__":
    for cut in CUTS:
        build(Path(sys.argv[1]), *cut)
