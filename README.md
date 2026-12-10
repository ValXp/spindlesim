# spindlesim

A mechanically accurate ~2000–2002 30 GB IDE hard drive simulator with a local iSCSI target and real-time synthesized speaker audio.

Attach it to a VirtualBox Windows XP virtual machine (or any iSCSI initiator) to experience authentic Zoned Bit Recording (ZBR) throughput, non-linear actuator seek latency, rotational latency, spindle spin-up/spin-down, and real-time ball-bearing whine and seek clacks through your host speakers.

## Features

- **Single cross-platform Rust binary** (Linux and Windows) with zero external daemon dependencies.
- **Built-in RFC 3720 local iSCSI target** implementing the SCSI command set used by VirtualBox's built-in iSCSI initiator: Discovery (`SendTargets`), Login negotiation, `INQUIRY` (standard + VPD `0x00`/`0x80`/`0x83`), `TEST UNIT READY`, `READ CAPACITY (10/16)`, `MODE SENSE (6/10)`, `REQUEST SENSE`, `REPORT LUNS`, `START STOP UNIT`, `VERIFY (10/16)`, `READ (6/10/16)`, `WRITE (6/10/16)` with Immediate Data and R2T, and `SYNCHRONIZE CACHE (10/16)`.
- **Sparse backing disk** defaulting to an era-accurate 30.0 GB (`58,605,120` × 512-byte sectors) that consumes near-zero host disk space until written.
- **Era-accurate physics model**:
  - 16-zone Zoned Bit Recording (ZBR) `LBA -> (zone, cylinder, head, sector)` mapping with faster outer tracks and slower inner tracks.
  - Continuous platter rotation angle tracked at exact RPM, plus cylinder/head skew.
  - Calibrated non-linear voice-coil seek curve (square-root acceleration phase for short seeks, linear coast phase for long seeks) matching track-to-track, average, and full-stroke specs.
  - Head-switch time, spindle spin-up/spin-down state machine, and optional toggleable drive buffer cache (2 MiB default, `--cache-mb 0` to disable).
- **Real-time synthesized HDD audio (`cpal`) + WAV renderer**:
  - Structure-borne mechanical excitation (3-phase spindle motor harmonics, pre-FDB ball-bearing whine, and low-frequency bearing-roughness rumble—without unrealistic high-frequency airflow hiss) coupled into a 2000s stamped-steel drive-cage and ATX PC chassis modal resonance filter bank (185/345/565 Hz panel and cage modes plus subtle 1340 Hz sheet-metal cage ring on hard seeks).
  - Spindle spin-up/spin-down pitch ramps sweeping naturally through chassis modes, with independent `--spindle-volume` control.
  - Polyphonic voice-coil actuator recoil and braking impulses scaled by seek distance and actuator velocity (rapid crisp ticks during defrag/boot, weighty chassis-resonant clacks on full-stroke seeks).
  - Distinct two-stage head-park ramp clunk and latch snap on spin-down.
- **Live mechanical hard drive visualizer (`spindlesim viz` / `--viz`)**:
  - Compact, resizable native cutaway window showing the brushed-aluminum chassis, spinning metallic platter synced to live RPM, ZBR zone rings, glowing cyan read and amber write track highlights, and pivoting voice-coil actuator arm sweeping smoothly across cylinders.
  - Connects over the local loopback control socket (`TELEMETRY` / `STREAM`) without blocking iSCSI I/O or audio, so you can open or close the visualizer anytime without restarting `spindlesim` or VirtualBox.
  - Includes a live telemetry bar (active model, RPM, cylinder, ZBR zone, last seek time, IOPS/throughput, activity LED), clickable preset buttons (`1`–`4`) to switch drive models on the fly, and a clickable **Host SSD (Turbo)** toggle (`t`) to temporarily bypass vintage mechanical delays during OS installation.
- **Live on-the-fly drive preset switching**:
  - Switch between all four 2000-era drive models while Windows XP is running without dropping the iSCSI session or restarting the VM.
  - Works both via local CLI control (`spindlesim switch <preset>` / `spindlesim status`) for background runs and via interactive terminal keys (`1`–`4`, `p` / `?`) when attached to a TTY.
  - Smoothly ramps spindle pitch between 5400 and 7200 RPM and crossfades bearing whine, rumble, and seek acoustics click-free while swapping the seek curve and ZBR transfer profile.

## Drive Presets

| Preset ID | Model | Year | RPM | Avg Seek | Full Stroke | ZBR Transfer | Cache |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `quantum-fireball` | Quantum Fireball Plus LM 30GB | 2000 | 7200 | 8.5 ms | 17.5 ms | 19–34 MB/s | 2 MiB |
| `maxtor-diamondmax` | Maxtor DiamondMax Plus 40 30GB | 2000 | 7200 | 9.0 ms | 18.5 ms | 18–33 MB/s | 2 MiB |
| `ibm-deskstar-75gxp` | IBM Deskstar 75GXP 30GB (DTLA-307030) | 2000 | 7200 | 8.5 ms | 16.5 ms | 20–37 MB/s | 2 MiB |
| `wd-caviar` | Western Digital Caviar 300AB 30GB | 2001 | 5400 | 11.5 ms | 21.5 ms | 14–26 MB/s | 2 MiB |

List presets from the CLI at any time:

```bash
spindlesim --list-presets
```

## Building from Source

### Linux

Install ALSA development headers (`libasound2-dev` on Debian/Ubuntu, `alsa-lib` on Arch Linux) and build with Cargo:

```bash
cargo build --release
```

### Windows

```powershell
cargo build --release
```

Audio playback uses WASAPI natively via `cpal`, and sparse backing files automatically enable `FSCTL_SET_SPARSE` on NTFS.

## Quick Start

1. Start the simulated 30 GB hard drive:

   ```bash
   spindlesim --preset quantum-fireball --disk ./winxp-30gb.img
   ```

   Common options:
   - `--preset <id>` — choose `quantum-fireball`, `maxtor-diamondmax`, `ibm-deskstar-75gxp`, or `wd-caviar`
   - `--rpm <rpm>` — override spindle speed (for example `5400` or `7200`)
   - `--cache-mb <mib>` — set drive cache size (`0` disables cache for pure raw mechanical latency)
   - `--volume <0.0..2.0>` / `--spindle-volume <0.0..2.0>` — adjust master and spindle whine levels
   - `--listen <ip:port>` — default `127.0.0.1:3260`
   - `--control <ip:port>` — loopback control socket for live preset switching and visualizer telemetry (default `127.0.0.1:3261`; pass `--no-control` to disable)
   - `--viz` — launch the live mechanical hard drive visualizer window alongside the simulator
   - `--iqn <iqn>` — default `iqn.2000-01.local.spindlesim:hdd0`
   - `--wav-out <file.wav>` — record live synthesized audio to a 16-bit PCM WAV file
   - `--demo-wav --wav-out demo.wav` — render a standalone 9.5-second acoustic test WAV (spin-up, idle, short defrag seeks, long seeks, head park and spin-down) without starting the iSCSI server
   - `--no-audio` — run silently without opening an audio device
   - `--verbose` — print per-I/O cylinder, zone, seek, rotational, and transfer timings to stderr

2. **Switch drive models live** (without disconnecting VirtualBox or restarting Windows XP):

   - **From any terminal (works when `spindlesim` is running in the background):**

     ```bash
     spindlesim viz                       # open the live mechanical HDD visualizer window
     spindlesim turbo on                  # bypass mechanical delays for full host SSD speed
     spindlesim turbo off                 # resume vintage seek, rotational, and ZBR timing
     spindlesim turbo toggle              # flip Host SSD bypass on or off
     spindlesim switch wd-caviar          # switch to 5400 RPM Western Digital Caviar
     spindlesim switch ibm-deskstar-75gxp # switch to 7200 RPM IBM Deskstar 75GXP
     spindlesim switch 2                  # or use preset number 1-4
     spindlesim status                    # inspect active preset, RPM, turbo state, and I/O counters
     ```

     Use `--control <ip:port>` if you started the simulator with a non-default `--control` address. You can also launch both together with `spindlesim --viz --preset quantum-fireball --disk ./winxp-30gb.img`.

   - **Interactive terminal keybinds** (when `spindlesim` is running in a foreground TTY):
     - `1` — `quantum-fireball` (7200 RPM)
     - `2` — `maxtor-diamondmax` (7200 RPM)
     - `3` — `ibm-deskstar-75gxp` (7200 RPM)
     - `4` — `wd-caviar` (5400 RPM)
     - `t` — toggle Host SSD (Turbo) bypass on or off
     - `p` or `?` — display the active preset and keybind list

3. Create and attach an era-accurate Windows XP VirtualBox VM:

   - **Linux / macOS:** `./scripts/create-xp-vm.sh "Windows XP Retro" /path/to/winxp.iso`
   - **Windows (PowerShell):** `.\scripts\create-xp-vm.ps1 -VmName "Windows XP Retro" -IsoPath C:\path\to\winxp.iso`

   See [docs/virtualbox-xp.md](docs/virtualbox-xp.md) for the full step-by-step VirtualBox setup guide and [docs/architecture.md](docs/architecture.md) for details on the physics model, iSCSI implementation, and audio synthesizer.

## License

MIT — see [LICENSE](LICENSE).
