#![cfg(feature = "test-support")]
#![allow(clippy::float_cmp)]
//! Integration coverage for shared package motor-control state.

use vescpkg_rs::prelude::{
    AudioFrequency, Current, MotorCurrent, Rpm, SampleRate, TimestampTicks, VescSeconds,
};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{MotorControl, MotorControlRunState, ParkingBrakeMode};

#[test]
fn parking_brake_mode_preserves_unknown_firmware_values() {
    assert_eq!(u8::from(ParkingBrakeMode::from(0xff)), 0xff);
}

#[test]
fn shared_motor_control_owns_requested_current_and_idle_parking_brake() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();

    control.request_current(MotorCurrent::new(Current::from_amps(5.0)));
    assert!(control.apply_requested_current(&firmware.motor()));
    assert_eq!(firmware.keep_alive_count(), 1);
    assert_eq!(firmware.current_off_delay_count(), 1);
    assert_eq!(
        firmware.commanded_current_off_delay().duration(),
        VescSeconds::from_seconds(0.05)
    );
    assert_eq!(firmware.commanded_current().current().as_amps(), 5.0);

    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Idle,
        Rpm::ZERO,
        TimestampTicks::from_ticks(5_000),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(50.0)),
    ));
    assert_eq!(firmware.duty_command_count(), 1);
}

#[test]
fn shared_motor_control_sets_zero_once_while_disabled() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();

    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Disabled,
        Rpm::ZERO,
        TimestampTicks::from_ticks(0),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(50.0)),
    ));
    assert_eq!(firmware.current_command_count(), 1);
    assert_eq!(firmware.commanded_current().current().as_amps(), 0.0);
    assert!(!control.apply(
        &firmware.motor(),
        MotorControlRunState::Disabled,
        Rpm::ZERO,
        TimestampTicks::from_ticks(0),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(50.0)),
    ));
    assert_eq!(firmware.current_command_count(), 1);
}

#[test]
fn shared_motor_control_holds_above_10_erpm_and_does_not_reset_expired_timer_on_parking_brake() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();

    // Stationary > 1 s since default timer epoch: parking-brake entry must NOT reset the expired timer.
    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Idle,
        Rpm::ZERO,
        TimestampTicks::from_ticks(20_000),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(50.0)),
    ));
    assert_eq!(firmware.keep_alive_count(), 1);
    assert_eq!(firmware.current_command_count(), 1);
    assert_eq!(firmware.duty_command_count(), 0);
    assert_eq!(firmware.commanded_current().current().as_amps(), 0.0);

    // Moving at 15 ERPM (> 10 ERPM threshold) refreshes the brake timer and engages duty-0 hold.
    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Idle,
        Rpm::from_revolutions_per_minute(15.0),
        TimestampTicks::from_ticks(20_100),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(50.0)),
    ));
    assert_eq!(firmware.duty_command_count(), 1);
}

#[test]
fn shared_motor_control_modulates_requested_current_for_tones() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();
    control.play_tone(
        AudioFrequency::new(vescpkg_rs::Frequency::from_hertz(70.0)),
        MotorCurrent::new(Current::from_amps(2.0)),
        SampleRate::from_hertz(832.0),
    );

    for _ in 0..4 {
        control.request_current(MotorCurrent::new(Current::from_amps(5.0)));
        assert!(control.apply(
            &firmware.motor(),
            MotorControlRunState::Running,
            Rpm::ZERO,
            TimestampTicks::from_ticks(0),
            ParkingBrakeMode::IDLE,
            MotorCurrent::new(Current::from_amps(50.0)),
        ));
        assert_eq!(firmware.commanded_current().current().as_amps(), 3.0);
    }

    control.request_current(MotorCurrent::new(Current::from_amps(5.0)));
    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Running,
        Rpm::ZERO,
        TimestampTicks::from_ticks(0),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(50.0)),
    ));
    assert_eq!(firmware.commanded_current().current().as_amps(), 7.0);

    control.stop_tone();
    control.request_current(MotorCurrent::new(Current::from_amps(5.0)));
    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Running,
        Rpm::ZERO,
        TimestampTicks::from_ticks(0),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(50.0)),
    ));
    assert_eq!(firmware.commanded_current().current().as_amps(), 5.0);
}

#[test]
fn shared_motor_control_saturates_an_empty_tone_counter() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();
    control.set_tone_phase_for_test(1, 0);

    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Running,
        Rpm::ZERO,
        TimestampTicks::from_ticks(0),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::ZERO),
    ));
    assert_eq!(control.tone_counter_for_test(), 1);
}

#[test]
fn shared_motor_control_keeps_high_frequency_tones_alive() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();
    control.play_tone(
        AudioFrequency::new(vescpkg_rs::Frequency::from_hertz(1_000.0)),
        MotorCurrent::new(Current::from_amps(2.0)),
        SampleRate::from_hertz(500.0),
    );

    control.request_current(MotorCurrent::new(Current::ZERO));
    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Running,
        Rpm::ZERO,
        TimestampTicks::from_ticks(0),
        ParkingBrakeMode::NEVER,
        MotorCurrent::new(Current::ZERO),
    ));
    assert_eq!(firmware.commanded_current().current().as_amps(), 2.0);
}

#[test]
fn shared_motor_control_preserves_long_tone_half_periods_above_255_ticks() {
    let mut control = MotorControl::default();
    control.play_tone(
        AudioFrequency::new(vescpkg_rs::Frequency::from_hertz(10.0)),
        MotorCurrent::new(Current::from_amps(1.0)),
        SampleRate::from_hertz(10_000.0),
    );

    assert_eq!(control.tone_counter_for_test(), 500);
}

#[test]
fn shared_motor_control_stops_tone_on_invalid_frequency_rate_or_intensity() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();

    for (freq, intensity, rate) in [
        (0.0, 2.0, 500.0),
        (-100.0, 2.0, 500.0),
        (f32::NAN, 2.0, 500.0),
        (f32::INFINITY, 2.0, 500.0),
        (200.0, 2.0, 0.0),
        (200.0, 2.0, -500.0),
        (200.0, 2.0, f32::NAN),
        (200.0, f32::NAN, 500.0),
        (200.0, f32::INFINITY, 500.0),
    ] {
        control.play_tone(
            AudioFrequency::new(vescpkg_rs::Frequency::from_hertz(350.0)),
            MotorCurrent::new(Current::from_amps(2.0)),
            SampleRate::from_hertz(500.0),
        );
        control.play_tone(
            AudioFrequency::new(vescpkg_rs::Frequency::from_hertz(freq)),
            MotorCurrent::new(Current::from_amps(intensity)),
            SampleRate::from_hertz(rate),
        );
        control.request_current(MotorCurrent::new(Current::from_amps(5.0)));
        assert!(control.apply(
            &firmware.motor(),
            MotorControlRunState::Running,
            Rpm::ZERO,
            TimestampTicks::from_ticks(0),
            ParkingBrakeMode::NEVER,
            MotorCurrent::new(Current::ZERO),
        ));
        assert_eq!(firmware.commanded_current().current().as_amps(), 5.0);
    }
}
