use super::*;
use vescpkg_rs::stm32::ws2812::{ONE_PULSE, ZERO_PULSE};

const fn snapshot() -> StatusLedSnapshot {
    StatusLedSnapshot {
        activity: LedActivity::Disarmed,
        fault: false,
        battery_fraction: Ratio::from_ratio_const(0.5),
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
                pad_left: true,
                pad_right: true,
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
                pad_left: true,
                pad_right: false,
            },
            ..snapshot()
        },
        &mut pixels,
    );
    assert_eq!(pixels[..5], [[0, 192, 255]; 5]);
    encode_status_bar(
        StatusLedSnapshot {
            activity: LedActivity::ArmedIdle {
                pad_left: false,
                pad_right: true,
            },
            ..snapshot()
        },
        &mut pixels,
    );
    assert_eq!(pixels[5..], [[0, 192, 255]; 5]);
    encode_status_bar(
        StatusLedSnapshot {
            activity: LedActivity::ArmedIdle {
                pad_left: true,
                pad_right: true,
            },
            ..snapshot()
        },
        &mut pixels,
    );
    assert_eq!(pixels, [[0, 192, 255]; LED_COUNT]);
    encode_status_bar(
        StatusLedSnapshot {
            activity: LedActivity::ArmedIdle {
                pad_left: false,
                pad_right: false,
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
                pad_left: false,
                pad_right: false,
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
    assert!(!leds.paint(snapshot()));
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
                pad_left: false,
                pad_right: false,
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
            pad_left,
            pad_right,
        },
        fault: false,
        battery_fraction: Ratio::ZERO,
    };

    encode_status_bar(driving(true, false, false), &mut pixels);
    assert_eq!(pixels[..5], [[0, 192, 255]; 5]);
    assert_eq!(pixels[5..], [[42, 89, 65]; 5]);

    encode_status_bar(driving(false, true, true), &mut pixels);
    assert_eq!(pixels, [[255, 72, 0]; LED_COUNT]);

    encode_status_bar(driving(true, true, true), &mut pixels);
    assert_eq!(pixels, [[255, 72, 0]; LED_COUNT]);

    encode_status_bar(driving(true, true, false), &mut pixels);
    assert_eq!(pixels, [[0, 192, 255]; LED_COUNT]);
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
