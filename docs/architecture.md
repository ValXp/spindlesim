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

`HddSynth` runs inside the `cpal` audio callback (or offline WAV renderer) and receives `MechanicalEvent` messages over a non-blocking `crossbeam-channel`. Rather than using synthetic broadband high-frequency airflow hiss (which does not realistically escape a sealed 3.5" die-cast drive enclosure), it models structure-borne mechanical excitation coupled through rigid mounting screws into a 2000s stamped-steel PC drive cage and chassis:

- **Spindle & pre-FDB ball-bearing excitation**: tracks instantaneous RPM along an asymptotic spin-up/spin-down ramp, synthesizing 3-phase brushless motor harmonics (`1x`, `2x`, `3x`, `4x` fundamental), twin tonal steel ball-bearing whine harmonics with subtle `1x` rotational AM, and band-limited low-frequency bearing-roughness rumble (strictly below ~420 Hz).
- **Voice-coil actuator recoil & braking impulses**: a 32-voice polyphonic transient engine models each seek as an acceleration recoil impulse at `t = 0` (with subtle initial downward pitch drop for mechanical weight) followed on multi-track seeks by a braking/settle clack at `0.72 * seek_duration_ms`. Impact noise is routed strictly through the chassis modal bank rather than raw into the output. Body frequency, click brightness, decay time, cage drive, and amplitude scale continuously with seek distance and peak actuator velocity, with ±6% deterministic per-seek pitch jitter.
- **Stamped-steel drive-cage & PC chassis modal filter bank**: a bank of unconditionally stable zero-delay-feedback (TPT) resonant filters couples both continuous spindle vibration and actuator recoil into four structural modes—ATX side-panel/frame drumming (~185 Hz), 3.5" drive-cage flex (~345 Hz), screw-mount bracket resonance (~565 Hz), and a subtle stamped-steel cage ring (~1340 Hz) excited by hard seeks and head-park. During spin-up/down, sweeping motor harmonics naturally excite these modes.
- **Head-park clunk**: triggered on spin-down (`START STOP UNIT` stop or `Ctrl+C`), combining a heavy chassis-coupled ramp clunk with a crisp latch snap and metallic cage ring.
- **Output stage**: sealed-enclosure high-frequency rolloff (~3.4 kHz 2-pole lowpass on direct radiation), 22 Hz DC blocker, separate `--spindle-volume` and master `--volume` controls, and `tanh` soft-limiting so rapid seeks never clip.

## 4. Live Preset Switching (`control.rs`)

`spindlesim` supports switching between drive presets while an iSCSI session is active:

- **Control socket (`127.0.0.1:3261` default)** handles single-line `STATUS`, `LIST`, and `SWITCH <preset>` commands for background or multi-terminal control (`spindlesim switch <preset>` / `spindlesim status`).
- **Interactive TTY listener** activates automatically only when `stdin` is a foreground terminal (skipping background/redirected runs), mapping keys `1`–`4` to presets and `p`/`?` to status.
- **Uninterrupted swap**: `DriveEngine::switch_preset` preserves the 30 GB logical block count, serial number, spindle state, and active iSCSI TCP connection while atomically rebuilding the ZBR geometry and seek curve and sending `MechanicalEvent::SwitchProfile` to `HddSynth`, which smoothly ramps RPM (5400 ↔ 7200 RPM) and slews continuous bearing timbre parameters over ~40 ms without clicks.
