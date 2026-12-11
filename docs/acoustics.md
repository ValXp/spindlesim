# Drive sounds and auditions

| Audition | Simulator preset | What to listen for |
| --- | --- | --- |
| A | `quantum-fireball` | Strong low hum, a thin high whine and sharp, closely spaced ticks under load. |
| B | `maxtor-diamondmax` | Smoother motor and softer upper whine. Individual head movements stand out against the quiet background. |
| C | `ibm-deskstar-75gxp` | A grainy, higher bearing sound that partly masks small seeks. Sustained random reads have a louder chatter. |

Each is an interpretation of a desktop drive family. The source recordings include room, fixture and microphone coloration. They give the model relative levels, pitches and timings. A calibrated sound pressure level or exact identification of a particular panel resonance would require measurements on the specific drive and mount.

Use the preset with the simulator or its live `switch` command. To reproduce the five audition WAVs for any preset, run the example with an output directory.

```sh
cargo run --release --example audition -- --preset quantum-fireball --output samples/A
```

The renderer uses the live drive physics clock for sparse nearby reads and queued random reads. Each 48 kHz mono set shares one gain, with its loudest sample at −2 dBFS. Spin-up ends at steady speed. Spin-down includes the retract and the entire coast to silence. The separate park clip isolates the same retract on a steady motor, with the latch at about one second.

## Reference recordings

The measurements used Freesound’s high-quality previews decoded to 24 kHz mono. All audio in the simulator and auditions is synthesized.

- The Seagate ST314220A and IBM DJNA-371350 recordings capture 1999 desktop drives starting and reading during defragmentation. The Seagate has a strong 120 Hz shaft line with much weaker lines near 3.49 and 3.90 kHz. The IBM has a strong stationary band near 1.13 kHz, with lines near 1.45 and 4.36 kHz. Both are CC0 recordings by viertelnachvier. [Seagate recording](https://freesound.org/people/viertelnachvier/sounds/321503/) and [IBM recording](https://freesound.org/people/viertelnachvier/sounds/321502/)
- The 7200 RPM drive recorded by conath supplies a quieter upper band, startup and coast. At 5, 6, 7 and 8 seconds its shaft line passes approximately 81, 98, 111 and 120 Hz. Idle has a weak 1.92 kHz line about 25 dB below the fundamental. The author describes noise reduction and edits and identifies the drive as Western Digital. CC0. [7200 RPM power cycle](https://freesound.org/people/conath/sounds/465592/)
- The contact microphone on eardeer’s Toshiba MQ01UBD100 makes the power-off impact at 53.25 seconds especially clear. Its dominant line is near 1.86 kHz, and the high-band power burst lasts about 16 ms at a fifth of peak power. This newer laptop mechanism supplied a latch timing and frequency reference only for the three desktop auditions. CC BY 4.0. [Toshiba contact recording](https://freesound.org/people/eardeer/sounds/401271/)

## Measurements and synthesis

- **Idle.** Compare normalized power in six bands with edges at 60, 250, 700, 1600, 3200, 6000 and 10000 Hz. Welch spectra of seconds 10–11 provided each target. Relative to the strongest band, the Seagate has about 17 dB less energy in 700–1600 Hz. On the IBM that band exceeds the shaft band by about 6 dB. These differences set the shaft imbalance, stationary bearing band, upper tones and broadband floor independently. The fourth, 5400 RPM WD preset uses the Toshiba idle spectrum as a secondary reference.
- **Coast.** Four 180 ms Hann windows at 25%, 40%, 55% and 68% of the Seagate shutdown segment (128.1–132.1 s) yield shaft pitches of 88, 70, 55 and 45 Hz. Scaling the duration to each 7200 RPM preset gives 86, 71, 56 and 43 Hz in the rendered files. The same normalized checkpoints on the conath startup segment (2–8 s) have a mean absolute pitch difference of about 6 Hz. The earliest shaft line is weak.
- **Seeks and enclosure.** In the Seagate defrag section, short high-band bursts have a median width around 2.6 ms among the 20 strongest separated peaks. Spectra around these bursts show energy near 1.32 and 3.67 kHz. Other recordings contain recurrent bands near 0.20, 0.36 and 0.63 kHz. These inform a model of the combined drive and housing response. A randomized attack, ringing modes and opposite braking impulse reproduce the onset and decay. In four-second windows, the Seagate produces 15 distinct peaks at 40 s and 118 at 64 s. The auditions produce 4–12 and 103–107 respectively using the same detector (2.2–6.5 kHz, 1 ms RMS, 10 dB over the 40th percentile, 8 dB prominence, 15 ms minimum spacing). The detector misses small seeks buried in the IBM-style bearing noise.
- **Park.** In a 750 Hz–7 kHz band, the auditions have a main click near 1.85 kHz with a 11–16 ms width at one fifth of peak power. The live SCSI stop and clean shutdown trigger the same event. The visualizer retracts during the coast.

Against the corresponding idle recordings, the six-band Hellinger distance fell from 0.51 to 0.05 for A, 0.45 to 0.07 for B, and 0.34 to 0.09 for C. Zero means equal relative band powers. This compares the former demo’s steady idle (3–4 s) with the new park clip’s steady lead-in (0.2–0.8 s). The distance describes spectral balance, leaving the final judgment about character to the listener.
