# Architecture

`spindlesim` is structured as a single-binary pipeline that sits between a virtual machine's storage controller (via local iSCSI) and a sparse backing file on the host.

```
VirtualBox VM (Windows XP, PIIX4 IDE)
        │  iSCSI over TCP (127.0.0.1:3260)
        ▼
  iscsi.rs (RFC 3720 target)
        │  SCSI CDB + Data-Out
        ▼
  scsi.rs (DriveEngine: SCSI commands + optional 2 MiB LRU cache)
        ├──► storage.rs (30 GB sparse file)
        └──► physics.rs (ZBR geometry, seek curve, platter angle, spindle state)
                │  MechanicalEvent (lock-free channel)
                ▼
          audio.rs (HddSynth DSP -> cpal speakers / WAV recorder)
```

## 1. Zoned Bit Recording (ZBR) Geometry

Real 2000-era IDE hard drives divide the platter radius into radial zones so outer tracks (longer circumference) hold more 512-byte sectors per track than inner tracks:

- `ZbrGeometry::build` computes outer and inner sectors-per-track from each preset's sustained outer/inner transfer rates and RPM, then constructs 16 radial zones covering the full capacity (`58,605,120` sectors by default).
- `lba_to_chs(lba)` binary-searches the zone table and returns `(zone, cylinder, head, sector, sectors_per_track)`.
- Low LBAs (boot sector, Windows XP `C:\WINDOWS` system files) sit on the fast outer cylinders; high LBAs sit on slower inner cylinders.

## 2. Mechanical Timing Model

Every physical media access computes four independent time components:

1. **Spindle wait**: if the drive is stopped or spinning up, I/O waits for the remaining spin-up time before the head accesses media.
2. **Non-linear seek curve**:
   - `d = 0`: `0 ms` (plus `head_switch_ms` if switching heads on the same cylinder).
   - `d = 1`: exact `track_to_track_ms`.
   - `1 < d <= knee` (`knee = 0.25 * total_cylinders`): acceleration-limited `t_track + a * (sqrt(d) - 1)`.
   - `d > knee`: velocity-limited linear coast `t(knee) + c * (d - knee)`.
   - Coefficients `(a, c)` are solved analytically so the curve hits `track_to_track_ms`, `avg_seek_ms` at `C/3`, and `full_stroke_ms` at `C - 1`.
3. **Rotational latency**:
   - The platter angle `theta(t) = (t * RPM / 60) mod 1` advances continuously in real time between commands.
   - At head arrival time `t_now + spin_wait + seek + head_switch`, the angular distance to the skewed target sector gives exact rotational latency in `[0, 60000 / RPM)` ms.
4. **Zone transfer time**:
   - Computed from the target zone's sustained media rate, plus intra-transfer head switches and single-track steps when a transfer crosses track/cylinder boundaries.

Because a real IDE drive has a single actuator arm, the iSCSI server holds the `DriveEngine` lock for the simulated mechanical delay (`TCP_NODELAY` enabled) before returning the SCSI response, so concurrent OS I/O serializes realistically.

## 3. Real-Time Audio Synthesizer

`HddSynth` receives mechanical events over a non-blocking channel. The same generator runs inside the speaker callback and WAV renderers. Shaft tones track RPM through startup and coast. The stationary bearing band and rotating air floor gain energy as the platters accelerate. Both couple into the modeled enclosure, which also rings during a seek.

A seek excites up to two voices in a 32-voice pool. The actuator accelerates and then brakes with an opposite force near the end of its travel. Seek distance and velocity set the forces, timing and decay. A park excites a retract impact followed by a latch about 18 ms later. The head moves to the inner landing zone as the coast begins. The output passes through a two-pole enclosure filter (6.1 kHz on the direct path), a DC blocker and a soft limiter.

The [acoustic reference notes](acoustics.md) give the measured frequencies, comparison method and audible differences between the three audition sets.

## 4. Live Preset Switching (`control.rs`)

`spindlesim` supports switching between drive presets while an iSCSI session is active:

- **Control socket (`127.0.0.1:3261` default)** handles single-line `STATUS`, `LIST`, and `SWITCH <preset>` commands for background or multi-terminal control (`spindlesim switch <preset>` / `spindlesim status`).
- **Interactive TTY listener** activates automatically only when `stdin` is a foreground terminal (skipping background/redirected runs), mapping keys `1`–`4` to presets and `p`/`?` to status.
- **Uninterrupted swap**: `DriveEngine::switch_preset` preserves the 30 GB logical block count, serial number, spindle state, and active iSCSI TCP connection while atomically rebuilding the ZBR geometry and seek curve and sending `MechanicalEvent::SwitchProfile` to `HddSynth`, which smoothly ramps RPM (5400 ↔ 7200 RPM) and slews continuous bearing timbre parameters over ~40 ms without clicks.
