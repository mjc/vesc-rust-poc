use super::*;
use vescpkg_rs::stm32::ws2812::{ONE_PULSE, ZERO_PULSE};

const fn snapshot() -> StatusLedSnapshot {
    StatusLedSnapshot {
        activity: LedActivity::Disarmed {
            footpads: FootpadState::None,
        },
        fault: false,
        battery_fraction: Ratio::from_ratio_const(0.5),
    }
}

#[test]
fn footpad_state_uses_refloat_strict_two_volt_threshold_and_bit_values() {
    use vescpkg_rs::Voltage;

    assert_eq!(
        FootpadState::from_adc([Voltage::from_volts(2.0); 2]),
        FootpadState::None
    );
    assert_eq!(
        FootpadState::from_adc([Voltage::from_volts(2.01), Voltage::ZERO]),
        FootpadState::Left
    );
    assert_eq!(
        FootpadState::from_adc([Voltage::ZERO, Voltage::from_volts(2.01)]),
        FootpadState::Right
    );
    assert_eq!(
        FootpadState::from_adc([Voltage::from_volts(2.01); 2]),
        FootpadState::Both
    );
    assert_eq!(FootpadState::None.bits(), 0);
    assert_eq!(FootpadState::Left.bits(), 1);
    assert_eq!(FootpadState::Right.bits(), 2);
    assert_eq!(FootpadState::Both.bits(), 3);
}

#[test]
fn pad_overlay_blends_by_the_stronger_sensor_and_uses_saved_lights_on_brightness() {
    assert_eq!(STATUS_BRIGHTNESS_PERCENT, 20);
    assert_eq!(blend_color([100, 50, 0], [0, 100, 200], 0.5), [50, 75, 100]);

    let mut pixels = [[0; 3]; LED_COUNT];
    encode_status_bar_with_levels(
        StatusLedSnapshot {
            activity: LedActivity::ArmedIdle {
                footpads: FootpadState::Left,
            },
            fault: false,
            battery_fraction: Ratio::from_ratio_const(0.5),
        },
        (0.5, 0.0),
        &mut pixels,
    );
    // The inactive side blends toward black; the active side blends toward its
    // 20%-brightness blue sensor color, with the inner pixel at 60% intensity.
    assert_eq!(pixels[0], [0, 9, 13]);
    assert_eq!(pixels[4], [0, 96, 7]);
    assert_eq!(pixels[9], [0, 0, 0]);
}

#[test]
fn footpad_fades_use_elapsed_time_and_warnings_faults_and_disarm_suppress_overlay() {
    use vescpkg_rs::SystemInstant;

    let left = LedActivity::ArmedIdle {
        footpads: FootpadState::Both,
    };
    let mut fade = FootpadFade::default();
    fade.update(left, false, SystemInstant::from_ticks(0));
    fade.update(left, false, SystemInstant::from_ticks(1_000));
    assert_eq!(fade.levels(), (1.0, 1.0));

    fade.update(
        LedActivity::ArmedIdle {
            footpads: FootpadState::Left,
        },
        false,
        SystemInstant::from_ticks(1_100),
    );
    assert!((fade.right - 0.9).abs() < 0.001);

    let mut pixels = [[0; 3]; LED_COUNT];
    let warning = StatusLedSnapshot {
        activity: LedActivity::Driving {
            ride_mode: true,
            warning: true,
            footpads: FootpadState::Both,
        },
        ..snapshot()
    };
    encode_status_bar_with_levels(warning, fade.levels(), &mut pixels);
    assert_eq!(pixels, [[255, 72, 0]; LED_COUNT]);
    encode_status_bar_with_levels(
        StatusLedSnapshot {
            fault: true,
            ..warning
        },
        fade.levels(),
        &mut pixels,
    );
    assert_eq!(pixels, [[255, 0, 0]; LED_COUNT]);

    fade.update(
        LedActivity::Disarmed {
            footpads: FootpadState::Both,
        },
        false,
        SystemInstant::from_ticks(1_200),
    );
    assert_eq!(fade.levels(), (1.0, 1.0));
    fade.update(
        LedActivity::Disarmed {
            footpads: FootpadState::None,
        },
        true,
        SystemInstant::from_ticks(1_300),
    );
    assert_eq!(fade.levels(), (0.0, 0.0));
}

#[test]
fn disarmed_pads_indicate_pressure_without_motor_engagement() {
    let mut pixels = [[0; 3]; LED_COUNT];
    for (footpads, expected_left, expected_right) in [
        (FootpadState::None, false, false),
        (FootpadState::Left, true, false),
        (FootpadState::Right, false, true),
        (FootpadState::Both, true, true),
    ] {
        encode_status_bar(
            StatusLedSnapshot {
                activity: LedActivity::Disarmed { footpads },
                fault: false,
                battery_fraction: Ratio::ZERO,
            },
            &mut pixels,
        );
        assert_eq!(pixels[0] == [0, 38, 51], expected_left);
        assert_eq!(pixels[9] == [0, 38, 51], expected_right);
    }
}

#[test]
fn status_colors_cover_priority_and_modes() {
    let mut pixels = [[0; 3]; LED_COUNT];
    encode_status_bar(
        StatusLedSnapshot {
            fault: true,
            ..snapshot()
        },
        &mut pixels,
    );
    assert_eq!(pixels, [[255, 0, 0]; LED_COUNT]);

    encode_status_bar(
        StatusLedSnapshot {
            activity: LedActivity::Driving {
                ride_mode: false,
                warning: true,
                footpads: FootpadState::Both,
            },
            ..snapshot()
        },
        &mut pixels,
    );
    assert_eq!(pixels, [[255, 72, 0]; LED_COUNT]);

    encode_status_bar(
        StatusLedSnapshot {
            battery_fraction: Ratio::from_ratio_const(0.3),
            ..snapshot()
        },
        &mut pixels,
    );
    assert_eq!(pixels[0], [55, 37, 0]);
    assert_eq!(pixels[3], [55, 37, 0]);
    assert_eq!(pixels[4], OFF);

    encode_status_bar(
        StatusLedSnapshot {
            activity: LedActivity::ArmedIdle {
                footpads: FootpadState::Left,
            },
            ..snapshot()
        },
        &mut pixels,
    );
    assert_eq!(pixels[..4], [[0, 38, 51]; 4]);
    assert_eq!(pixels[4], [0, 23, 31]);
    encode_status_bar(
        StatusLedSnapshot {
            activity: LedActivity::ArmedIdle {
                footpads: FootpadState::Right,
            },
            ..snapshot()
        },
        &mut pixels,
    );
    assert_eq!(pixels[5], [0, 23, 31]);
    assert_eq!(pixels[6..], [[0, 38, 51]; 4]);
    encode_status_bar(
        StatusLedSnapshot {
            activity: LedActivity::ArmedIdle {
                footpads: FootpadState::Both,
            },
            ..snapshot()
        },
        &mut pixels,
    );
    assert_eq!(&pixels[..4], &[[0, 38, 51]; 4]);
    assert_eq!(pixels[4..6], [[0, 23, 31]; 2]);
    assert_eq!(&pixels[6..], &[[0, 38, 51]; 4]);
    encode_status_bar(
        StatusLedSnapshot {
            activity: LedActivity::ArmedIdle {
                footpads: FootpadState::None,
            },
            battery_fraction: Ratio::ZERO,
            ..snapshot()
        },
        &mut pixels,
    );
    assert_eq!(pixels, [OFF; LED_COUNT]);

    encode_status_bar(
        StatusLedSnapshot {
            activity: LedActivity::Driving {
                ride_mode: false,
                warning: false,
                footpads: FootpadState::None,
            },
            ..snapshot()
        },
        &mut pixels,
    );
    assert!(
        pixels
            .iter()
            .all(|pixel| pixel[0] <= 89 && pixel[1] <= 89 && pixel[2] <= 89)
    );
    assert_eq!(pixels, [[48, 80, 64]; LED_COUNT]);
}

#[test]
fn pulse_encoding_uses_expected_length_and_timings() {
    let mut pulses = [0_u16; DATA_PULSES];
    let snapshot = StatusLedSnapshot {
        fault: true,
        ..snapshot()
    };
    assert!(encode_pulses(snapshot, &mut pulses));
    assert_eq!(pulses.len(), LED_COUNT * 24);
    assert_eq!(ZERO_PULSE, 31);
    assert_eq!(ONE_PULSE, 72);
    const { assert!(ONE_PULSE > ZERO_PULSE * 2) };
    assert_eq!(&pulses[..8], &encode_byte(0)); // first GRB channel is green
    assert_eq!(&pulses[8..16], &encode_byte(255));

    let mut short_pulses = [0_u16; DATA_PULSES - 1];
    assert!(!encode_pulses(snapshot, &mut short_pulses));
    let mut oversized_pulses = [0_u16; MAX_PULSES];
    assert!(!encode_pulses(snapshot, &mut oversized_pulses));
}

#[test]
fn starts_closed_and_paint_is_a_noop() {
    let mut leds = StatusLeds::new();
    assert!(matches!(leds.strip, StripState::Closed));
    assert!(!leds.paint(snapshot(), vescpkg_rs::SystemInstant::from_ticks(0)));
    leds.close();
    assert!(matches!(leds.strip, StripState::Closed));
}

#[test]
fn driving_ride_mode_keeps_its_existing_color() {
    let mut pixels = [[0; 3]; LED_COUNT];
    encode_status_bar(
        StatusLedSnapshot {
            activity: LedActivity::Driving {
                ride_mode: true,
                warning: false,
                footpads: FootpadState::None,
            },
            ..snapshot()
        },
        &mut pixels,
    );
    assert_eq!(pixels, [[42, 89, 65]; LED_COUNT]);
}

#[test]
fn ride_pad_sensors_light_their_own_blue_half_without_hiding_warnings() {
    let mut pixels = [[0; 3]; LED_COUNT];
    let driving = |pad_left, pad_right, warning| StatusLedSnapshot {
        activity: LedActivity::Driving {
            ride_mode: true,
            warning,
            footpads: match (pad_left, pad_right) {
                (false, false) => FootpadState::None,
                (true, false) => FootpadState::Left,
                (false, true) => FootpadState::Right,
                (true, true) => FootpadState::Both,
            },
        },
        fault: false,
        battery_fraction: Ratio::ZERO,
    };

    encode_status_bar(driving(true, false, false), &mut pixels);
    assert_eq!(pixels[..4], [[0, 38, 51]; 4]);
    assert_eq!(pixels[4], [0, 23, 31]);
    assert_eq!(pixels[5..], [OFF; 5]);

    encode_status_bar(driving(false, true, true), &mut pixels);
    assert_eq!(pixels, [[255, 72, 0]; LED_COUNT]);

    encode_status_bar(driving(true, true, true), &mut pixels);
    assert_eq!(pixels, [[255, 72, 0]; LED_COUNT]);

    encode_status_bar(driving(true, true, false), &mut pixels);
    assert_eq!(pixels, [[42, 89, 65]; LED_COUNT]);
    encode_status_bar(driving(false, false, false), &mut pixels);
    assert_eq!(pixels, [[42, 89, 65]; LED_COUNT]);

    encode_status_bar(
        StatusLedSnapshot {
            fault: true,
            ..driving(true, true, true)
        },
        &mut pixels,
    );
    assert_eq!(pixels, [[255, 0, 0]; LED_COUNT]);
}
