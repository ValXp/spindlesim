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
  - Spindle spin-up pitch ramp, motor harmonics, and bearing resonance pass-through.
  - Continuous ball-bearing spindle whine and low-frequency rumble with independent `--spindle-volume` control.
  - Polyphonic actuator seek clicks and crunches scaled by seek distance and actuator velocity (rapid light ticks during defrag/boot, deeper clacks on full-stroke seeks).
  - Distinct head-park latch clunk on spin-down.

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
   - `--iqn <iqn>` — default `iqn.2000-01.local.spindlesim:hdd0`
   - `--wav-out <file.wav>` — record live synthesized audio to a 16-bit PCM WAV file
   - `--demo-wav --wav-out demo.wav` — render a standalone 9.5-second acoustic test WAV (spin-up, idle, short defrag seeks, long seeks, head park and spin-down) without starting the iSCSI server
   - `--no-audio` — run silently without opening an audio device
   - `--verbose` — print per-I/O cylinder, zone, seek, rotational, and transfer timings to stderr

2. Create and attach an era-accurate Windows XP VirtualBox VM:

   - **Linux / macOS:** `./scripts/create-xp-vm.sh "Windows XP Retro" /path/to/winxp.iso`
   - **Windows (PowerShell):** `.\scripts\create-xp-vm.ps1 -VmName "Windows XP Retro" -IsoPath C:\path\to\winxp.iso`

   See [docs/virtualbox-xp.md](docs/virtualbox-xp.md) for the full step-by-step VirtualBox setup guide and [docs/architecture.md](docs/architecture.md) for details on the physics model, iSCSI implementation, and audio synthesizer.

## License

MIT — see [LICENSE](LICENSE).
