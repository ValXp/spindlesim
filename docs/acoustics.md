# A desktop drive heard from the desk

The listening position is above a closed steel tower standing on the floor. The spindle contributes a quiet hum. Moving the arm puts force into the drive bay, and the case panels radiate short knocks. The live speaker output, live WAV recorder and audition renderer use the same synthesizer.

| Audition | Simulator preset | Character |
| --- | --- | --- |
| A | `quantum-fireball` | Short, dry ticks, with a little upper-bay rattle on long seeks. |
| B | `maxtor-diamondmax` | The quietest mount. Soft ticks and a subdued park. |
| C | `ibm-deskstar-75gxp` | More vibration in the low panel mode. A heavier knock during random reads. |

Use the preset with the simulator or its live `switch` command. Generate all five 48 kHz mono audition WAVs with the example.

```sh
cargo run --release --example audition -- --preset quantum-fireball --output samples/A
```

Each file preserves the live playback gain. This keeps a light seek quiet and preserves differences between cases. The slow and fast workloads submit reads to the drive physics model. Spin-down includes the retract and full coast. The isolated park occurs one second into its clip with the spindle left audible.

## Reference perspective

- **Case on the floor.** Silent PC Review recorded the same WD Raptor in an Antec SLK3000B and a P180 on a carpeted concrete floor. The microphone was 3 inches in front and 15 inches above the floor. Separately, one-metre meter readings increased from 26 to 39 dBA during seeks in the SLK3000B and from 25 to 29 dBA in the P180. The P180 front-door open and closed recordings also show how the front panel affects the assembled system. [Test setup and case comparison](https://silentpcreview.com/antec-p180-review-part-2-the-whole-nine-yards/), [SLK3000B recording](https://web.archive.org/web/20170824071127id_/http://www.silentpcreview.com/files/sounds/cases/slk3000b-p180ref-raptorseek-26-39dba.mp3) and [P180 recording](https://web.archive.org/web/20170824063040id_/http://www.silentpcreview.com/files/sounds/cases/p180-std-raptorseek-25-29dba.mp3)
- **Listening distance.** A separate recording places the microphone one metre diagonally in front of an In Win BUC steel tower containing a WD Caviar Black. The assembled PC has distinct lines at 120 and 360 Hz with the case fans off. The 360 Hz line is about 13 dB below the fundamental. The model retains a weak third harmonic. The system recording also contains other fans, so its broadband floor would overstate the drive contribution. Playback volume and the listener's room determine the actual sound pressure. [Recording conditions](https://silentpcreview.com/in-win-buc-atx-tower-case/) and [one-metre recording](https://web.archive.org/web/20150920065317id_/http://www.silentpcreview.com/files/sounds/cases/inwin-buc-4870-idle-nofans-7v-load-7v.mp3)
- **Mechanics.** The 1999 desktop recordings still inform acceleration and coast timing. A contact recording supplies evidence of the brief retract and latch sequence on power-off. The Antec recordings contain seeks and idle, so the closed-case park sound is an estimate using their measured case response. [Seagate ST314220A](https://freesound.org/people/viertelnachvier/sounds/321503/), [IBM DJNA-371350](https://freesound.org/people/viertelnachvier/sounds/321502/), [7200 RPM power cycle](https://freesound.org/people/conath/sounds/465592/) and [Toshiba power-off impact](https://freesound.org/people/eardeer/sounds/401271/)

## Measurements and model

Decode the Antec seek recordings at 48 kHz mono. Estimate average power spectra over seconds 1–9 at idle and 11–19 under load, using 8192-sample Hann windows with 50% overlap. Subtract the idle spectrum in power and sum positive differences by band. This estimates what seeking adds against the steady PC background. The different drives, cases and microphones do not constitute a paired bare-drive-to-desk transfer measurement.

| Added seek power relative to 40–180 Hz | SLK3000B | P180 |
| --- | --- | --- |
| 180–350 Hz | −3.9 dB | −8.3 dB |
| 350–700 Hz | −19.9 dB | −11.1 dB |
| 700–1400 Hz | −19.7 dB | −22.6 dB |
| 1400–2800 Hz | −28.6 dB | −27.0 dB |

The SLK3000B shows its strongest seek peaks near 135, 158 and 188 Hz, followed by weaker structure around 393 and 838 Hz. The P180 peaks near 152 Hz, with weaker detail near 393 and 527 Hz. These observations set the case filters. Seek distance and velocity control the acceleration pulse and its opposite braking pulse. Small changes in force, contact width and timing vary successive impacts. On park, the retract, latch and rebound excite these same damped modes. The former 1.85 kHz latch oscillator and 4.9 kHz continuous airflow noise source are removed.

Relative to 50–700 Hz, the 1.6–10 kHz band in the steady lead-in to the park auditions falls by 45, 41 and 62 dB for A, B and C compared with the first recording study. During fast reads the 700–1400 Hz band is 18–24 dB below 40–180 Hz. These are waveform comparisons at consistent band boundaries. The three sound choices approximate mounting and listening differences rather than identifying an exact drive by ear.
