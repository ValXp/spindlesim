# Embedded drive recordings

The active banks use four recordings by Klerrp from [Old HDDs](https://freesound.org/people/Klerrp/packs/8850/), each dedicated under [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/).

| Preset | Recording and asset directory |
| --- | --- |
| Quantum Fireball Plus LM | [Quantum Fireball EX, 5400 RPM, 143211](https://freesound.org/people/Klerrp/sounds/143211/) |
| Maxtor DiamondMax Plus 40 | [Maxtor DiamondMax Plus 8, 7200 RPM, 143224](https://freesound.org/people/Klerrp/sounds/143224/) |
| IBM Deskstar 75GXP | [IBM Deskstar 22GXP, 7200 RPM, 143209](https://freesound.org/people/Klerrp/sounds/143209/) |
| WD Caviar 300AB | [WD Caviar WD800BB, 7200 RPM, 143223](https://freesound.org/people/Klerrp/sounds/143223/) |

The high-quality MP3 previews were decoded to mono, cut, filtered, adjusted for pitch, timing and level, crossfaded and converted to 44.1 kHz signed 16-bit little-endian PCM. See `scripts/build_recordings.py` for the exact cuts and processing.

## Historical sources

The following banks remain in the source tree for reference. Playback uses only the four numbered banks above.

1. **Seagate ST314220A (1999 7200 RPM desktop IDE drive — spin-up, idle, seeks, park, spin-down)**
   - Author: `viertelnachvier` (Freesound)
   - Source: https://freesound.org/people/viertelnachvier/sounds/321503/
   - License: **CC0 1.0 Universal (Public Domain Dedication)**
   - Used in: `bank_a` (full drive set), `bank_b` (damped seek transients), `seagate` (recorded motor and actuator)
   - The archived Seagate bank uses the 44.1 kHz high-quality MP3 preview. Converted to mono PCM, cut and blended motor sections, separated the latch, filtered and windowed seek impacts and applied gain.

2. **IBM DJNA-371350 (1999 7200 RPM desktop IDE drive — spin-up, idle, seeks, park, spin-down)**
   - Author: `viertelnachvier` (Freesound)
   - Source: https://freesound.org/people/viertelnachvier/sounds/321502/
   - License: **CC0 1.0 Universal (Public Domain Dedication)**
   - Used in: `bank_c` (full drive set)

3. **Western Digital 7200 RPM Power Cycle (spin-up, idle, head-park, spin-down)**
   - Author: `conath` (Freesound)
   - Source: https://freesound.org/people/conath/sounds/465592/
   - License: **CC0 1.0 Universal (Public Domain Dedication)**
   - Used in: `bank_b` (spindle spin-up, idle, head-park, spin-down) and `bank_a` and `bank_c` (head-park strike)

4. **Toshiba MQ01UBD100 Contact Microphone Power-Off Latch**
   - Author: `eardeer` (Freesound)
   - Source: https://freesound.org/people/eardeer/sounds/401271/
   - License: **Creative Commons Attribution 4.0 International (CC BY 4.0)** — https://creativecommons.org/licenses/by/4.0/
   - Modifications: Extracted the power-off retract/latch transient (250 ms), removed steady background hum via spectral subtraction, resampled to 24 kHz mono, shaped with closed steel PC case acoustic filtering, and blended with the desktop drive retract transients in `bank_a`, `bank_b`, and `bank_c`.
