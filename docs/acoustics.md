# A desktop drive heard from the desk

The listening position is near a closed steel PC tower. `spindlesim` drives a hybrid real-sample and physical-transient engine directly from live disk I/O:

- **Real recorded spindle spin-up, seamless crossfaded idle loop, and spin-down coast**, processed with tonal/harmonic-preserving STFT broadband hiss suppression so the real sweeping metallic spindle harmonics (500 Hz–5 kHz) sing clearly without close-mic rushing air hiss.
- **Crisp, dry voice-coil actuator recoil/braking seek clicks** coupled into a 2000s stamped-steel drive-cage and ATX chassis modal resonator bank (198 Hz panel, 360 Hz cage, 628 Hz mount, 1324 Hz ring) with a 6.1 kHz enclosure rolloff.
- **Real mechanical head-park retract/latch** on SCSI stop and clean shutdown, shaped to match the brighter harmonic motor and crisp seek clicks without synthetic blips.

| Audition | Simulator preset | Character |
| --- | --- | --- |
| A | `quantum-fireball` | Classic stamped-steel ATX tower (Seagate ST314220A motor bank). Rich metallic 7200 RPM harmonics and crisp, dry 3650 Hz seek clicks. |
| B | `maxtor-diamondmax` | Smooth closed steel tower (WD 7200 RPM motor bank). Smoother turbine-like harmonic whine with tighter 2600 Hz seek clicks. |
| C | `ibm-deskstar-75gxp` | Resonant floor-standing steel tower (IBM DJNA-371350 motor bank). Iconic singing Deskstar harmonic chorus with punchy 2350 Hz chatter. |

The fourth preset (`wd-caviar`, 5400 RPM) uses Bank B played back at its physical `5400 / 7200` speed ratio.

## Generating audition clips

Use the preset with the simulator or its live `switch` command. Generate all five 48 kHz mono audition WAVs (normalized cleanly to −2.5 dBFS) with the example:

```sh
cargo run --release --example audition -- --preset quantum-fireball --output samples/A
```

The slow and fast workloads submit live reads to `DrivePhysics`. Spin-down includes the retract and full coast to silence. The isolated `head-park.wav` clip triggers the latch one second into the steady idle bed.

## Bundled sample sources and licenses

All embedded samples under `assets/samples/` are derived from permissively licensed real hard drive recordings (see `assets/samples/LICENSES.md` for full notices and `scripts/build_samples.py` for the reproducible extraction pipeline):

- **Seagate ST314220A** by `viertelnachvier` — CC0 1.0 Public Domain ([Freesound 321503](https://freesound.org/people/viertelnachvier/sounds/321503/))
- **IBM DJNA-371350** by `viertelnachvier` — CC0 1.0 Public Domain ([Freesound 321502](https://freesound.org/people/viertelnachvier/sounds/321502/))
- **7200 RPM Western Digital power cycle** by `conath` — CC0 1.0 Public Domain ([Freesound 465592](https://freesound.org/people/conath/sounds/465592/))
- **Toshiba MQ01UBD100 power-off latch** by `eardeer` — CC BY 4.0 ([Freesound 401271](https://freesound.org/people/eardeer/sounds/401271/))

Silent PC Review's closed-case Antec SLK3000B and P180 recordings served solely as acoustic/ear reference targets for closed-tower EQ and are not redistributed.
