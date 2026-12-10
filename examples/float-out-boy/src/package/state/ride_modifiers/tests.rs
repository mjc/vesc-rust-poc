use super::*;
use crate::config::TiltbackVariableRate;
use vescpkg_rs::ElectricalSpeed;

fn input() -> RideModifierInput {
    RideModifierInput {
        base_setpoint: Angle::ZERO,
        remote_setpoint: Angle::ZERO,
        motor_erpm: Rpm::from_revolutions_per_minute(3_000.0),
        wheelslip: FloatOutBoyWheelSlipState::None,
    }
}

#[test]
fn nose_angling_uses_measured_elapsed_time_after_a_delayed_iteration() {
    let config = FloatOutBoyConfigImage::defaults();
    let mut input = input();
    input.motor_erpm = Rpm::from_revolutions_per_minute(6_000.0);
    let mut nominal = RideModifierState::default();
    let mut delayed = RideModifierState::default();

    let nominal = nominal
        .advance_elapsed(&config, input, VescSeconds::from_seconds(0.002))
        .board();
    let delayed = delayed
        .advance_elapsed(&config, input, VescSeconds::from_seconds(0.004))
        .board();

    assert_eq!(delayed, nominal * 2.0);
}

#[test]
fn frozen_setpoints_preserves_channels_without_applying_nose_offset() {
    let state = RideModifierState {
        nose: Angle::from_degrees(1.0),
    };

    let frozen =
        RideModifierState::frozen_setpoints(Angle::from_degrees(4.0), Angle::from_degrees(-1.0));
    assert_eq!(frozen.board(), Angle::from_degrees(3.0));
    assert_eq!(frozen.remote(), Angle::from_degrees(-1.0));

    let resumed = state.applied_setpoints(Angle::from_degrees(4.0), Angle::from_degrees(-1.0));
    assert_eq!(resumed.board(), Angle::from_degrees(4.0));
}

#[test]
fn clamp_preserves_signed_zero_and_nan() {
    let neg_zero_angle = Angle::from_degrees(-0.0);
    let clamped_zero = clamp(
        neg_zero_angle,
        Angle::from_degrees(-1.0),
        Angle::from_degrees(1.0),
    );
    assert_eq!(clamped_zero.as_degrees().to_bits(), (-0.0_f32).to_bits());

    let nan_angle = Angle::from_degrees(f32::NAN);
    assert!(
        clamp(
            nan_angle,
            Angle::from_degrees(-1.0),
            Angle::from_degrees(1.0),
        )
        .as_degrees()
        .is_nan()
    );

    let nan_rpm = Rpm::from_revolutions_per_minute(f32::NAN);
    assert!(
        clamp(
            nan_rpm,
            Rpm::from_revolutions_per_minute(-5.0),
            Rpm::from_revolutions_per_minute(5.0),
        )
        .as_revolutions_per_minute()
        .is_nan()
    );
}

#[test]
fn nose_angling_covers_source_thresholds_limits_directions_and_winddown() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_CONSTANT_ANGLE_FIELD,
        Angle::from_degrees(2.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_CONSTANT_ERPM_FIELD,
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(500.0))
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_RATE_FIELD,
        TiltbackVariableRate::new(1.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_MAX_FIELD,
        Angle::from_degrees(3.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_ERPM_FIELD,
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_000.0))
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::NOSE_ANGLING_SPEED_FIELD,
        vescpkg_rs::AngularVelocity::from_degrees_per_second(100.0),
    ));

    for (erpm, expected) in [
        (500.0, 0.0),
        (1_000.0, 2.0),
        (2_000.0, 3.0),
        (10_000.0, 5.0),
        (-2_000.0, -3.0),
        (-10_000.0, -5.0),
    ] {
        assert_eq!(
            nose_target(&config, Rpm::from_revolutions_per_minute(erpm)),
            Angle::from_degrees(expected),
        );
    }

    let mut state = RideModifierState::default();
    state.update_nose(
        &config,
        Rpm::from_revolutions_per_minute(10_000.0),
        VescSeconds::from_seconds(0.01),
    );
    assert!((state.nose.as_degrees() - 1.0).abs() < 0.000_001);
    state.update_nose(&config, Rpm::ZERO, VescSeconds::from_seconds(0.01));
    assert_eq!(state.nose, Angle::ZERO);
}

#[test]
fn zero_variable_nose_rate_stays_finite_instead_of_propagating_refloat_nan() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_CONSTANT_ANGLE_FIELD,
        Angle::from_degrees(2.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_CONSTANT_ERPM_FIELD,
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(500.0))
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_RATE_FIELD,
        TiltbackVariableRate::new(0.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_MAX_FIELD,
        Angle::ZERO
    ));

    let target = nose_target(&config, Rpm::from_revolutions_per_minute(2_000.0));

    assert_eq!(target, Angle::from_degrees(2.0));
    assert!(target.as_degrees().is_finite());
}

#[test]
fn wheelslip_holds_existing_nose_offset_instead_of_tracking_wheel_erpm() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_CONSTANT_ANGLE_FIELD,
        Angle::from_degrees(2.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_CONSTANT_ERPM_FIELD,
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(500.0))
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::NOSE_ANGLING_SPEED_FIELD,
        vescpkg_rs::AngularVelocity::from_degrees_per_second(100.0),
    ));

    let mut state = RideModifierState {
        nose: Angle::from_degrees(0.5),
    };
    let mut slip_input = input();
    slip_input.motor_erpm = Rpm::from_revolutions_per_minute(10_000.0);
    slip_input.wheelslip = FloatOutBoyWheelSlipState::Detected;

    let during_slip = state.advance_elapsed(&config, slip_input, VescSeconds::from_seconds(0.01));
    assert_eq!(state.nose, Angle::from_degrees(0.5));
    assert_eq!(during_slip.board(), Angle::from_degrees(0.5));

    slip_input.wheelslip = FloatOutBoyWheelSlipState::None;
    let recovered = state.advance_elapsed(&config, slip_input, VescSeconds::from_seconds(0.01));
    assert!(state.nose > Angle::from_degrees(0.5));
    assert_eq!(recovered.board(), state.nose);
}
