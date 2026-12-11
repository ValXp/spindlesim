# A desktop drive heard from the desk

The listening position is above a closed heavy steel PC tower standing on the floor. Rather than synthesizing oscillators or noise, `spindlesim` drives embedded real hard drive recordings dynamically from the live disk physics engine:

- **Real recorded spindle spin-up, seamless crossfaded idle loop, and spin-down coast.**
- **16 real recorded mechanical seek slices per bank** (idle-subtracted so rapid seeks never stack or flange idle hum), selected dynamically by seek distance/velocity with non-repeating round-robin, organic pitch/gain micro-variation, and secondary braking transients on full-stroke seeks.
- **Real mechanical head-park retract/latch** on SCSI stop and clean shutdown.
- **Closed heavy steel PC tower acoustic shaping** calibrated against real floor-standing steel tower recordings (Antec SLK3000B and P180), removing close-mic air hiss while preserving structure-borne 130–190 Hz steel panel thump and drive-bay knocks.

| Audition | Simulator preset | Character |
| --- | --- | --- |
| A | `quantum-fireball` | Classic stamped-steel ATX tower (Seagate ST314220A). Warm low hum, crisp muffled knocks, and organic random-read chatter. |
| B | `maxtor-diamondmax` | Heavy sound-damped steel tower (WD 7200 RPM + damped seeks). Quietest, smoothest motor hum with softer, tighter knocks and subdued park. |
| C | `ibm-deskstar-75gxp` | Resonant floor-standing steel tower (IBM DJNA-371350). Classic Deskstar spin-up, heavier low-panel thump, and denser mechanical chatter. |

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
