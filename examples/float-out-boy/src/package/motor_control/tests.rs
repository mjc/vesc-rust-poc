//! Coverage for Float Out Boy package motor-control state.

use super::{MotorControl, MotorControlRunState, MotorCurrentBounds, ParkingBrakeMode};
use vescpkg_rs::MotorCurrent;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{Current, Frequency, Rpm, SampleRate, SystemInstant, VescSeconds, WireByte};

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
    assert_eq!(firmware.reset_timeout_count(), 1);
    assert_eq!(firmware.current_off_delay_count(), 1);
    assert_eq!(
        firmware.commanded_current_off_delay(),
        VescSeconds::from_seconds(0.05)
    );
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 5.0);

    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Idle,
        Rpm::ZERO,
        SystemInstant::from_ticks(5_000),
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
        SystemInstant::from_ticks(0),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(50.0)),
    ));
    assert_eq!(firmware.current_command_count(), 1);
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 0.0);
    assert!(!control.apply(
        &firmware.motor(),
        MotorControlRunState::Disabled,
        Rpm::ZERO,
        SystemInstant::from_ticks(0),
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
        SystemInstant::from_ticks(20_000),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(50.0)),
    ));
    assert_eq!(firmware.reset_timeout_count(), 1);
    assert_eq!(firmware.current_command_count(), 1);
    assert_eq!(firmware.duty_command_count(), 0);
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 0.0);

    // Moving at 15 ERPM (> 10 ERPM threshold) refreshes the brake timer and engages duty-0 hold.
    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Idle,
        Rpm::from_revolutions_per_minute(15.0),
        SystemInstant::from_ticks(20_100),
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
        Frequency::from_hertz(70.0),
        MotorCurrent::new(Current::from_amps(2.0)),
        SampleRate::from_hertz(832.0),
    );

    for _ in 0..4 {
        control.request_current(MotorCurrent::new(Current::from_amps(5.0)));
        assert!(control.apply(
            &firmware.motor(),
            MotorControlRunState::Running,
            Rpm::ZERO,
            SystemInstant::from_ticks(0),
            ParkingBrakeMode::IDLE,
            MotorCurrent::new(Current::from_amps(50.0)),
        ));
        assert_f32_eq!(firmware.commanded_current().current().as_amps(), 3.0);
    }

    control.request_current(MotorCurrent::new(Current::from_amps(5.0)));
    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Running,
        Rpm::ZERO,
        SystemInstant::from_ticks(0),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(50.0)),
    ));
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 7.0);

    control.stop_tone();
    control.request_current(MotorCurrent::new(Current::from_amps(5.0)));
    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Running,
        Rpm::ZERO,
        SystemInstant::from_ticks(0),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(50.0)),
    ));
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 5.0);
}

#[test]
fn continuous_tone_replaces_a_click_without_inheriting_its_stop_count() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();
    let rate = SampleRate::from_hertz(1_400.0);
    control.play_click(WireByte::new(6), rate);
    for (tick, expected) in [-6.0, 2.0, 2.0, -2.0, -2.0, 2.0, 2.0, -2.0]
        .into_iter()
        .enumerate()
    {
        if tick != 0 {
            control.play_tone(
                Frequency::from_hertz(350.0),
                MotorCurrent::new(Current::from_amps(2.0)),
                rate,
            );
        }
        assert!(control.apply(
            &firmware.motor(),
            MotorControlRunState::Running,
            Rpm::ZERO,
            SystemInstant::from_ticks(0),
            ParkingBrakeMode::NEVER,
            MotorCurrent::new(Current::ZERO),
        ));
        assert_f32_eq!(firmware.commanded_current().current().as_amps(), expected);
    }
}

#[test]
fn shared_motor_control_keeps_high_frequency_tones_alive() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();
    control.play_tone(
        Frequency::from_hertz(1_000.0),
        MotorCurrent::new(Current::from_amps(2.0)),
        SampleRate::from_hertz(500.0),
    );

    control.request_current(MotorCurrent::new(Current::ZERO));
    assert!(control.apply(
        &firmware.motor(),
        MotorControlRunState::Running,
        Rpm::ZERO,
        SystemInstant::from_ticks(0),
        ParkingBrakeMode::NEVER,
        MotorCurrent::new(Current::ZERO),
    ));
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 2.0);
}

#[test]
fn shared_motor_control_preserves_long_tone_half_periods_above_255_ticks() {
    let mut control = MotorControl::default();
    control.play_tone(
        Frequency::from_hertz(10.0),
        MotorCurrent::new(Current::from_amps(1.0)),
        SampleRate::from_hertz(10_000.0),
    );

    let firmware = FirmwareTest::new();
    for tick in 1..=500 {
        assert!(control.apply(
            &firmware.motor(),
            MotorControlRunState::Running,
            Rpm::ZERO,
            SystemInstant::from_ticks(tick),
            ParkingBrakeMode::NEVER,
            MotorCurrent::new(Current::ZERO),
        ));
        let expected = if tick == 500 { 1.0 } else { -1.0 };
        assert_f32_eq!(firmware.commanded_current().current().as_amps(), expected);
    }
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
            Frequency::from_hertz(350.0),
            MotorCurrent::new(Current::from_amps(2.0)),
            SampleRate::from_hertz(500.0),
        );
        control.play_tone(
            Frequency::from_hertz(freq),
            MotorCurrent::new(Current::from_amps(intensity)),
            SampleRate::from_hertz(rate),
        );
        control.request_current(MotorCurrent::new(Current::from_amps(5.0)));
        assert!(control.apply(
            &firmware.motor(),
            MotorControlRunState::Running,
            Rpm::ZERO,
            SystemInstant::from_ticks(0),
            ParkingBrakeMode::NEVER,
            MotorCurrent::new(Current::ZERO),
        ));
        assert_f32_eq!(firmware.commanded_current().current().as_amps(), 5.0);
    }
}

#[test]
fn shared_motor_control_clamps_post_tone_drive_without_clipping_braking() {
    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();
    control.play_tone(
        Frequency::from_hertz(500.0),
        MotorCurrent::new(Current::from_amps(10.0)),
        SampleRate::from_hertz(1_000.0),
    );
    control.request_current(MotorCurrent::new(Current::from_amps(12.0)));
    let bounds = MotorCurrentBounds::try_new(
        MotorCurrent::new(Current::from_amps(-60.0)),
        MotorCurrent::new(Current::from_amps(15.0)),
    )
    .expect("valid bounds");
    assert!(control.apply_with_current_bounds(
        &firmware.motor(),
        MotorControlRunState::Running,
        Rpm::from_revolutions_per_minute(1_500.0),
        SystemInstant::from_ticks(100),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(5.0)),
        Some(bounds),
    ));
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 15.0);

    // Braking direction (-35 A - 10 A = -45 A) stays within [-60 A, 15 A].
    control.request_current(MotorCurrent::new(Current::from_amps(-35.0)));
    assert!(control.apply_with_current_bounds(
        &firmware.motor(),
        MotorControlRunState::Running,
        Rpm::from_revolutions_per_minute(1_500.0),
        SystemInstant::from_ticks(102),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(5.0)),
        Some(bounds),
    ));
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), -45.0);
}

#[test]
fn motor_current_bounds_reject_invalid_intervals_and_clamp_non_finite_requests() {
    assert!(
        MotorCurrentBounds::try_new(
            MotorCurrent::new(Current::from_amps(10.0)),
            MotorCurrent::new(Current::from_amps(-10.0)),
        )
        .is_none()
    );
    assert!(
        MotorCurrentBounds::try_new(
            MotorCurrent::new(Current::from_amps(f32::NAN)),
            MotorCurrent::new(Current::from_amps(10.0)),
        )
        .is_none()
    );
    assert!(
        MotorCurrentBounds::try_new(
            MotorCurrent::new(Current::from_amps(-10.0)),
            MotorCurrent::new(Current::from_amps(f32::INFINITY)),
        )
        .is_none()
    );

    let firmware = FirmwareTest::new();
    let mut control = MotorControl::default();
    let bounds = MotorCurrentBounds::try_new(
        MotorCurrent::new(Current::from_amps(-60.0)),
        MotorCurrent::new(Current::from_amps(15.0)),
    )
    .expect("valid bounds");
    control.request_current(MotorCurrent::new(Current::from_amps(f32::NAN)));
    assert!(control.apply_with_current_bounds(
        &firmware.motor(),
        MotorControlRunState::Running,
        Rpm::from_revolutions_per_minute(1_500.0),
        SystemInstant::from_ticks(104),
        ParkingBrakeMode::IDLE,
        MotorCurrent::new(Current::from_amps(5.0)),
        Some(bounds),
    ));
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 0.0);
    assert_eq!(firmware.brake_current_command_count(), 0);
}
