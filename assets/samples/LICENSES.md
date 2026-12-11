# Embedded Hard Drive Sample Assets — Licenses & Attribution

All audio samples bundled under `assets/samples/` are derived from real mechanical
hard drive recordings released under permissive licenses (CC0 1.0 Public Domain
and CC BY 4.0), processed offline for closed heavy steel PC tower acoustics at
desk listening distance.

## Source Recordings

1. **Seagate ST314220A (1999 7200 RPM desktop IDE drive — spin-up, idle, seeks, park, spin-down)**
   - Author: `viertelnachvier` (Freesound)
   - Source: https://freesound.org/people/viertelnachvier/sounds/321503/
   - License: **CC0 1.0 Universal (Public Domain Dedication)**
   - Used in: `bank_a` (full drive set), `bank_b` (damped seek transients)

2. **IBM DJNA-371350 (1999 7200 RPM desktop IDE drive — spin-up, idle, seeks, park, spin-down)**
   - Author: `viertelnachvier` (Freesound)
   - Source: https://freesound.org/people/viertelnachvier/sounds/321502/
   - License: **CC0 1.0 Universal (Public Domain Dedication)**
   - Used in: `bank_c` (full drive set)

3. **Western Digital 7200 RPM Power Cycle (spin-up, idle, head-park, spin-down)**
   - Author: `conath` (Freesound)
   - Source: https://freesound.org/people/conath/sounds/465592/
   - License: **CC0 1.0 Universal (Public Domain Dedication)**
   - Used in: `bank_b` (spindle spin-up, idle, head-park, spin-down)

4. **Toshiba MQ01UBD100 Contact Microphone Power-Off Latch**
   - Author: `eardeer` (Freesound)
   - Source: https://freesound.org/people/eardeer/sounds/401271/
   - License: **Creative Commons Attribution 4.0 International (CC BY 4.0)** — https://creativecommons.org/licenses/by/4.0/
   - Modifications: Extracted the power-off retract/latch transient (~200 ms), removed steady background hum via spectral subtraction, resampled to 24 kHz mono, shaped with closed steel PC case acoustic filtering, and blended with the desktop drive retract transients in `bank_a`, `bank_b`, and `bank_c`.
