use spindlesim::audio::HddSynth;
use spindlesim::physics::MechanicalEvent;
use spindlesim::presets::{find_preset, PRESETS};

fn synth(rate: u32, spindle: f32) -> HddSynth {
    let profile = find_preset("quantum-fireball").unwrap().acoustic;
    HddSynth::new(rate as f32, profile, 0.85, spindle)
}

fn seek(synth: &mut HddSynth, distance: f32) {
    synth.apply_event(MechanicalEvent::Seek {
        distance_cylinders: (distance * 12000.0) as u32,
        distance_fraction: distance,
        duration_ms: 2.0 + 15.0 * distance,
        velocity_norm: (distance * 8.0).sqrt().min(1.0),
    });
}

fn peak(synth: &mut HddSynth, frames: u32) -> f32 {
    (0..frames)
        .map(|_| synth.next_sample().abs())
        .fold(0.0, f32::max)
}

#[test]
fn seeks_follow_activity_and_leave_no_loop_running() {
    for rate in [44_100, 48_000] {
        let mut s = synth(rate, 0.0);
        assert_eq!(peak(&mut s, rate / 2), 0.0);
        seek(&mut s, 0.9);
        assert!(peak(&mut s, rate / 100) > 0.01);
        peak(&mut s, rate / 12);
        assert_eq!(peak(&mut s, rate / 5), 0.0);
        for distance in [0.003, 0.7] {
            let mut loud = 0;
            for _ in 0..60 {
                seek(&mut s, distance);
                if peak(&mut s, rate / 60) > 0.01 {
                    loud += 1;
                }
            }
            assert!(loud > 30, "missing seek activity: {loud}");
        }
        peak(&mut s, rate / 8);
        assert_eq!(peak(&mut s, rate), 0.0);
    }
}

#[test]
fn changing_mechanics_selects_the_new_sound_and_stops_cleanly() {
    let rate = 44_100;
    let mut s = synth(rate, 0.70);
    s.apply_event(MechanicalEvent::SpinUp {
        target_rpm: 7200.0,
        duration_secs: 5.5,
    });
    let p = peak(&mut s, 6 * rate);
    assert!(p > 0.05 && p < 0.85);
    for preset in PRESETS {
        s.apply_event(MechanicalEvent::SwitchProfile {
            profile: preset.acoustic,
            target_rpm: preset.rpm,
            ramp_secs: 0.25,
        });
        let p = peak(&mut s, rate / 2);
        assert!(p > 0.02 && p < 0.85);
        assert_eq!(s.profile(), preset.acoustic);
        assert!((s.current_rpm() - preset.rpm as f32).abs() < 1.0);
    }
    seek(&mut s, 0.9);
    s.apply_event(MechanicalEvent::HeadPark);
    s.apply_event(MechanicalEvent::SpinDown {
        from_rpm: s.current_rpm() as f64,
        duration_secs: 4.0,
    });
    assert!(peak(&mut s, rate * 4) > 0.05);
    // The DC blocker can still have a sub-LSB floating-point tail.
    // Require immediate 16-bit PCM silence, then exact float silence.
    assert!(peak(&mut s, rate / 20) < 0.5 / i16::MAX as f32);
    assert_eq!(peak(&mut s, rate / 2), 0.0);
}

#[test]
fn motor_is_independent_of_the_seek_mix() {
    let rate = 44_100;
    let mut idle = synth(rate, 0.7);
    let mut busy = synth(rate, 0.7);
    for s in [&mut idle, &mut busy] {
        s.apply_event(MechanicalEvent::SpinUp {
            target_rpm: 7200.0,
            duration_secs: 5.5,
        });
        peak(s, rate * 6);
    }
    for i in 0..rate {
        if i < rate / 2 && i % 750 == 0 {
            seek(&mut busy, 0.4);
        }
        let delta = (busy.next_sample() - idle.next_sample()).abs();
        if i > rate * 3 / 4 {
            assert!(delta < 1e-6);
        }
    }
}

#[test]
fn bearing_profiles_survive_repeated_power_cycles_at_both_output_rates() {
    for preset in PRESETS {
        for rate in [44_100, 48_000] {
            let mut s = HddSynth::new(rate as f32, preset.acoustic, 0.85, 0.70);

            let mut previous = Vec::new();
            for _ in 0..2 {
                s.apply_event(MechanicalEvent::SpinUp {
                    target_rpm: preset.rpm,
                    duration_secs: 0.4,
                });
                peak(&mut s, rate / 2);
                let idle: Vec<_> = (0..rate / 4).map(|_| s.next_sample()).collect();
                assert!(idle.iter().any(|v| v.abs() > 0.02));
                assert_ne!(previous, idle);
                previous = idle;
                s.apply_event(MechanicalEvent::HeadPark);
                s.apply_event(MechanicalEvent::SpinDown {
                    from_rpm: preset.rpm,
                    duration_secs: preset.spin_down_secs,
                });
                let n = (preset.spin_down_secs * rate as f64).round() as usize;
                let coast: Vec<_> = (0..n).map(|_| s.next_sample()).collect();
                assert!(coast.iter().all(|x| x.is_finite() && x.abs() < 0.85));
                let power = |a: usize| {
                    coast[n * a / 10..n * (a + 1) / 10]
                        .iter()
                        .map(|x| x * x)
                        .sum::<f32>()
                };
                assert!(power(1) > power(7) && power(7) > 0.001);
                peak(&mut s, rate / 10);
                assert_eq!(peak(&mut s, rate / 10), 0.);
            }
        }
    }
}

#[test]
fn fireball_retains_rotation_and_bearing_sound_after_retract() {
    let preset = find_preset("quantum-fireball").unwrap();
    for rate in [44_100, 48_000] {
        let mut motor = HddSynth::new(rate as f32, preset.acoustic, 0.85, 0.70);
        motor.apply_event(MechanicalEvent::SpinDown {
            from_rpm: preset.rpm,
            duration_secs: preset.spin_down_secs,
        });
        // The first difference weights the bearing sound above the shaft hum.
        // Omit the first 150 ms so an impact cannot dominate the comparison.
        let mut last = 0.0;
        let mut power = [0.0, 0.0];
        for i in 0..2 * rate {
            let sample = motor.next_sample();
            let change = sample - last;
            last = sample;
            if (rate * 15 / 100..rate / 2).contains(&i) {
                power[0] += change * change;
            } else if i >= rate * 165 / 100 {
                power[1] += change * change;
            }
        }
        let hz = motor.current_rpm() / 60.0;
        assert!((75.0..110.0).contains(&hz), "two second speed {hz} Hz");
        assert!(power[1] > 0.2 * power[0], "premature fade {power:?}");
    }
}

#[test]
fn deskstar_speed_crossings_follow_the_motor_and_park_click() {
    let p = find_preset("ibm-deskstar-75gxp").unwrap();
    for rate in [44_100, 48_000] {
        let mut s = HddSynth::new(rate as f32, p.acoustic, 0.85, 0.70);
        s.apply_event(MechanicalEvent::SpinUp {
            target_rpm: p.rpm,
            duration_secs: p.spin_up_secs,
        });
        for up in [true, false] {
            let duration = if up {
                p.spin_up_secs
            } else {
                s.apply_event(MechanicalEvent::HeadPark);
                s.apply_event(MechanicalEvent::SpinDown {
                    from_rpm: p.rpm,
                    duration_secs: p.spin_down_secs,
                });
                p.spin_down_secs
            };
            let mut between = 0;
            let mut above = 0;
            let mut middle = 0;
            for _ in 0..(duration * rate as f64).round() as u32 {
                let prev = s.current_rpm();
                s.next_sample();
                let rpm = s.current_rpm();
                assert!(if up { rpm >= prev } else { rpm <= prev });
                let speed = rpm / p.rpm as f32;
                between += u32::from((0.75..0.95).contains(&speed));
                above += u32::from(speed >= 0.95);
                middle += u32::from((0.50..0.75).contains(&speed));
            }
            let interval = between as f64 / rate as f64;
            if up {
                assert_eq!(s.current_rpm(), p.rpm as f32);
                assert!((interval - 0.88).abs() < 0.03);
            } else {
                assert_eq!(s.current_rpm(), 0.0);
                assert!((above as f64 / rate as f64 - 0.45).abs() < 0.03);
                assert!((interval - 0.70).abs() < 0.02);
                assert!((middle as f64 / rate as f64 - 0.85).abs() < 0.03);
            }
        }
    }
}
