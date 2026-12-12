# Recorded drive sounds

Each preset uses one [CC0 recording](../assets/samples/LICENSES.md) throughout the cycle. These are related models. The Fireball EX and Caviar BB recordings have different nominal RPM from the presets. The DiamondMax Plus 8 has a different bearing design. The IBM donor is a 22GXP.

The default launch selects Quantum. A guest read starts the drive, or `--spin-up-on-start` starts it immediately. The terminal prints the donor and Freesound ID. Switch presets with the live controls, keyboard or visualizer. A guest STOP parks the head and plays the full rundown. Quitting the app saves the disk and WAV promptly, including during a rundown.

```sh
spindlesim --demo-wav --wav-out demo.wav
cargo run --release --example activity -- --preset wd-caviar --compact --output caviar.wav
cargo run --release --example audition -- --preset quantum-fireball --output samples/A
```

Speakers, live WAVs and offline examples use the same player. The offline examples repeat the same sequence. Live sessions vary the idle starting phase and choice of strokes. Idle uses a phase-aligned crossfade inside a loop. An individual drive still repeats its own idle texture. Spin-up and shutdown use recorded transitions fitted to each preset’s duration. A custom RPM changes idle speed. The pitch contours of the recorded transitions are fixed per preset.

Only head movement triggers read chatter. Short and long movements draw from different sets of impacts. The Fireball recording contains calibration strokes. The other three supply strokes from write activity. These stand in for read seeks. Comparisons to these recordings confirm source use. Exact acoustics of the simulated models remain unverified.

## Rebuild the banks

Normal builds use the committed PCM. To regenerate it, save the four linked high-quality previews as `143211.mp3`, `143224.mp3`, `143209.mp3` and `143223.mp3` in one directory. Run `python3 scripts/build_recordings.py DIRECTORY` with NumPy, SciPy and FFmpeg with Rubber Band support. Then run `cargo test --all-targets`.
