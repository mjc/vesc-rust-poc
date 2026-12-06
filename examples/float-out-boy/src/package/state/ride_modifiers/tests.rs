use super::*;
use vescpkg_rs::prelude::{ElectricalSpeed, PidScale};

fn input() -> RideModifierInput {
    RideModifierInput {
        base_setpoint: AngleDegrees::ZERO,
        remote_setpoint: AngleDegrees::ZERO,
        balance_pitch: AngleDegrees::ZERO,
        motor_erpm: Rpm::from_revolutions_per_minute(3_000.0),
        filtered_torque: MotorTorque::ZERO,
        motor_current: MotorCurrent::new(Current::ZERO),
        acceleration: RpmPerSecond::ZERO,
        wheelslip: FloatOutBoyWheelSlipState::None,
    }
}

fn nominal_elapsed() -> VescSeconds {
    VescSeconds::from_seconds(1.0 / REFLOAT_COMPAT_LOOP_RATE.as_hertz())
}

fn nominal_rate() -> SampleRate {
    REFLOAT_COMPAT_LOOP_RATE
}

fn compat_torque(current_amps: f32) -> MotorTorque {
    REFLOAT_COMPAT_TORQUE_CONSTANT.torque_from_current(Current::from_amps(current_amps))
}

fn configure_modifiers(
    state: &mut RideModifierState,
    config: &FloatOutBoyConfigImage,
    elapsed: VescSeconds,
) {
    state.configure_smooth_setpoints(
        config.balance(),
        elapsed.as_sample_rate().expect("positive test period"),
    );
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
fn turn_tilt_uses_filtered_yaw_and_erpm_direction_like_float_out_boy() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_STRENGTH_FIELD,
        PidScale::new(5.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_ANGLE_LIMIT_FIELD,
        AngleDegrees::from_degrees(10.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_START_ERPM_FIELD,
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_000.0),)
    ));

    let mut state = RideModifierState::default();
    configure_modifiers(
        &mut state,
        &config,
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
    );
    for tick in 1..100 {
        let tick = i16::try_from(tick).unwrap_or(i16::MAX);
        state.aggregate_yaw(
            AngleDegrees::from_degrees(f32::from(tick) * 0.1),
            nominal_elapsed(),
            nominal_rate(),
        );
        state.advance(&config, input());
    }
    state.aggregate_yaw(
        AngleDegrees::from_degrees(10.0),
        nominal_elapsed(),
        nominal_rate(),
    );
    let setpoints = state.advance(&config, input());

    assert!(setpoints.turn_tilt().is_positive());
    assert_eq!(setpoints.board(), setpoints.turn_tilt());
}

#[test]
fn turn_tilt_yaw_rate_matches_over_equal_time_at_different_cadences() {
    let mut fast = RideModifierState::default();
    let mut slow = RideModifierState::default();

    for step in 1..=50_i16 {
        fast.aggregate_yaw(
            AngleDegrees::from_degrees(f32::from(step) * 0.1),
            VescSeconds::from_seconds(0.002),
            SampleRate::from_hertz(500.0),
        );
    }
    for step in 1..=25_i16 {
        slow.aggregate_yaw(
            AngleDegrees::from_degrees(f32::from(step) * 0.2),
            VescSeconds::from_seconds(0.004),
            SampleRate::from_hertz(250.0),
        );
    }

    assert!(
        (fast.turn.yaw.rate().as_degrees_per_second()
            - slow.turn.yaw.rate().as_degrees_per_second())
        .abs()
            < 0.01
    );
    assert!(
        (fast.turn.yaw.aggregate() - slow.turn.yaw.aggregate()).abs()
            < AngleDegrees::from_degrees(0.01)
    );
}

#[test]
fn disabling_turn_tilt_preserves_an_existing_setpoint_like_refloat() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_STRENGTH_FIELD,
        PidScale::new(5.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_ANGLE_LIMIT_FIELD,
        AngleDegrees::from_degrees(10.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_START_ERPM_FIELD,
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_000.0),)
    ));

    let mut state = RideModifierState::default();
    configure_modifiers(
        &mut state,
        &config,
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
    );
    for tick in 1..100 {
        let tick = i16::try_from(tick).unwrap_or(i16::MAX);
        state.aggregate_yaw(
            AngleDegrees::from_degrees(f32::from(tick) * 0.1),
            nominal_elapsed(),
            nominal_rate(),
        );
        state.advance(&config, input());
    }
    state.aggregate_yaw(
        AngleDegrees::from_degrees(10.0),
        nominal_elapsed(),
        nominal_rate(),
    );
    let active = state.advance(&config, input()).turn_tilt();
    assert!(active.is_positive());

    assert!(config.editor().set(
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_STRENGTH_FIELD,
        PidScale::new(0.0)
    ));
    let disabled = state.advance(&config, input()).turn_tilt();

    assert_eq!(disabled, active);
}

#[test]
fn brake_tilt_uses_balance_offset_while_regenerating_like_float_out_boy() {
    let mut config = FloatOutBoyConfigImage::defaults();
    assert!(config.editor().set(
        crate::config::FloatOutBoyBalanceConfig::BRAKE_TILT_STRENGTH_FIELD,
        PidScale::new(10.0)
    ));
    let mut state = RideModifierState::default();
    configure_modifiers(
        &mut state,
        &config,
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
    );
    let setpoints = state.advance(
        &config,
        RideModifierInput {
            balance_pitch: AngleDegrees::from_degrees(5.0),
            motor_current: MotorCurrent::new(Current::from_amps(-5.0)),
            ..input()
        },
    );

    assert!(setpoints.brake_tilt().is_positive());
}

#[test]
fn wheelslip_winds_down_and_aggregates_the_stronger_matching_torque_like_float_out_boy() {
    let mut state = RideModifierState {
        nose: AngleDegrees::from_degrees(1.0),
        ..RideModifierState::default()
    };
    state
        .turn
        .angle
        .set_value_for_test(AngleDegrees::from_degrees(2.0));
    state
        .atr
        .angle
        .set_value_for_test(AngleDegrees::from_degrees(4.0));
    state
        .brake
        .set_value_for_test(AngleDegrees::from_degrees(5.0));
    state
        .torque
        .set_value_for_test(AngleDegrees::from_degrees(3.0));
    let config = FloatOutBoyConfigImage::defaults();
    configure_modifiers(
        &mut state,
        &config,
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
    );

    let setpoints = state.advance(
        &config,
        RideModifierInput {
            wheelslip: FloatOutBoyWheelSlipState::Detected,
            ..input()
        },
    );

    assert_eq!(state.nose, AngleDegrees::from_degrees(1.0));
    assert_eq!(
        setpoints.turn_tilt(),
        AngleDegrees::from_degrees(2.0 * (1.0 - 0.009_95))
    );
    assert_eq!(
        setpoints.torque_tilt(),
        AngleDegrees::from_degrees(3.0 * (1.0 - 0.009_95))
    );
    assert_eq!(
        setpoints.atr(),
        AngleDegrees::from_degrees(4.0 * (1.0 - 0.009_95))
    );
    assert_eq!(
        setpoints.brake_tilt(),
        AngleDegrees::from_degrees(5.0 * (1.0 - 0.009_95))
    );
    assert_eq!(
        setpoints.board(),
        AngleDegrees::from_degrees(1.0 + 2.0 * (1.0 - 0.009_95) + (4.0 + 5.0) * (1.0 - 0.009_95)),
    );
}

#[test]
fn wheelslip_winds_down_even_when_elapsed_time_is_invalid() {
    let config = FloatOutBoyConfigImage::defaults();
    let mut state = RideModifierState::default();
    configure_modifiers(
        &mut state,
        &config,
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
    );
    state
        .turn
        .angle
        .set_value_for_test(AngleDegrees::from_degrees(2.0));
    state
        .torque
        .set_value_for_test(AngleDegrees::from_degrees(3.0));
    state
        .atr
        .angle
        .set_value_for_test(AngleDegrees::from_degrees(4.0));
    state
        .brake
        .set_value_for_test(AngleDegrees::from_degrees(5.0));

    let before = state.applied_setpoints(AngleDegrees::ZERO, AngleDegrees::ZERO);
    let after = state.advance_elapsed(
        &config,
        RideModifierInput {
            wheelslip: FloatOutBoyWheelSlipState::Detected,
            ..input()
        },
        VescSeconds::ZERO,
    );

    assert!(after.turn_tilt() < before.turn_tilt());
    assert!(after.torque_tilt() < before.torque_tilt());
    assert!(after.atr() < before.atr());
    assert!(after.brake_tilt() < before.brake_tilt());
}

#[test]
fn frozen_setpoints_preserves_channels_without_applying_modifiers_and_resumes_cleanly() {
    let config = FloatOutBoyConfigImage::defaults();
    let mut state = RideModifierState {
        nose: AngleDegrees::from_degrees(1.0),
        ..RideModifierState::default()
    };
    configure_modifiers(
        &mut state,
        &config,
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
    );
    state
        .turn
        .angle
        .set_value_for_test(AngleDegrees::from_degrees(2.0));
    state
        .torque
        .set_value_for_test(AngleDegrees::from_degrees(3.0));
    state
        .atr
        .angle
        .set_value_for_test(AngleDegrees::from_degrees(1.5));
    state
        .brake
        .set_value_for_test(AngleDegrees::from_degrees(0.5));
    let retained = state;

    let frozen = state.frozen_setpoints(
        AngleDegrees::from_degrees(4.0),
        AngleDegrees::from_degrees(-1.0),
    );
    assert_eq!(state, retained);
    assert_eq!(frozen.board(), AngleDegrees::from_degrees(3.0));
    assert_eq!(frozen.remote(), AngleDegrees::from_degrees(-1.0));
    assert_eq!(frozen.atr(), AngleDegrees::from_degrees(1.5));
    assert_eq!(frozen.brake_tilt(), AngleDegrees::from_degrees(0.5));
    assert_eq!(frozen.torque_tilt(), AngleDegrees::from_degrees(3.0));
    assert_eq!(frozen.turn_tilt(), AngleDegrees::from_degrees(2.0));

    let resumed = state.applied_setpoints(
        AngleDegrees::from_degrees(4.0),
        AngleDegrees::from_degrees(-1.0),
    );
    assert_eq!(resumed.board(), AngleDegrees::from_degrees(9.0));

    let wound_down = state.advance(
        &config,
        RideModifierInput {
            base_setpoint: AngleDegrees::from_degrees(4.0),
            remote_setpoint: AngleDegrees::from_degrees(-1.0),
            wheelslip: FloatOutBoyWheelSlipState::Detected,
            ..input()
        },
    );
    assert!(wound_down.turn_tilt() < frozen.turn_tilt());
    assert!(wound_down.torque_tilt() < frozen.torque_tilt());
    assert!(wound_down.atr() < frozen.atr());
    assert!(wound_down.brake_tilt() < frozen.brake_tilt());
    assert!(wound_down.board() < resumed.board());
}

#[test]
fn clamp_preserves_signed_zero_and_nan() {
    let neg_zero_angle = AngleDegrees::from_degrees(-0.0);
    let clamped_zero = clamp(
        neg_zero_angle,
        AngleDegrees::from_degrees(-1.0),
        AngleDegrees::from_degrees(1.0),
    );
    assert_eq!(clamped_zero.as_degrees().to_bits(), (-0.0_f32).to_bits());

    let nan_angle = AngleDegrees::from_degrees(f32::NAN);
    assert!(
        clamp(
            nan_angle,
            AngleDegrees::from_degrees(-1.0),
            AngleDegrees::from_degrees(1.0),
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
fn source_sign_treats_both_zero_encodings_as_nonnegative() {
    let positive = AngleDegrees::from_degrees(3.0);
    let positive_zero = AngleDegrees::from_degrees(0.0);
    let negative_zero = AngleDegrees::from_degrees(-0.0);

    assert!(positive_zero.has_same_sign(positive));
    assert!(negative_zero.has_same_sign(positive));
    assert_eq!(combine_torque_offsets(negative_zero, positive), positive,);
}

#[test]
fn atr_transition_boost_scales_only_opposite_sign_transitions() {
    let configured = PidScale::new(2.0);
    let factor = |setpoint, target| {
        atr_transition_multiplier(
            AngleDegrees::from_degrees(setpoint),
            AngleDegrees::from_degrees(target),
            configured,
        )
        .factor()
    };

    assert!((factor(-2.0, 0.5) - 2.0).abs() < f32::EPSILON);
    assert!((factor(2.0, -0.5) - 2.0).abs() < f32::EPSILON);
    assert!((factor(-1.0, 0.5) - 1.5).abs() < f32::EPSILON);
    assert!((factor(2.0, 0.5) - 1.0).abs() < f32::EPSILON);
    assert!((factor(-0.5, 0.5) - 1.0).abs() < f32::EPSILON);
    assert!((factor(0.0, -2.0) - 1.0).abs() < f32::EPSILON);
    assert!((factor(-0.0, 2.0) - 1.0).abs() < f32::EPSILON);
    assert!((factor(f32::NAN, 1.0) - 1.0).abs() < f32::EPSILON);
    assert!((factor(1.0, f32::NAN) - 1.0).abs() < f32::EPSILON);
}

#[test]
fn low_speed_high_torque_uses_torque_direction_like_refloat() {
    assert_eq!(
        motor_direction(
            Rpm::from_revolutions_per_minute(-250.0),
            MotorTorque::from_newton_meters(18.0),
        ),
        SmoothSetpointDirection::Forward
    );
    assert_eq!(
        motor_direction(
            Rpm::from_revolutions_per_minute(-251.0),
            MotorTorque::from_newton_meters(18.0),
        ),
        SmoothSetpointDirection::Reverse
    );
    assert_eq!(
        motor_direction(
            Rpm::from_revolutions_per_minute(-250.0),
            MotorTorque::from_newton_meters(17.9),
        ),
        SmoothSetpointDirection::Reverse
    );
    assert_eq!(
        motor_direction(
            Rpm::from_revolutions_per_minute(-250.0),
            MotorTorque::from_newton_meters(-18.0),
        ),
        SmoothSetpointDirection::Reverse
    );
}

#[test]
fn nose_angling_covers_source_thresholds_limits_directions_and_winddown() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_CONSTANT_ANGLE_FIELD,
        AngleDegrees::from_degrees(2.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_CONSTANT_ERPM_FIELD,
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(500.0),)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_RATE_FIELD,
        PidScale::new(1.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_MAX_FIELD,
        AngleDegrees::from_degrees(3.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_ERPM_FIELD,
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_000.0),)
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
            AngleDegrees::from_degrees(expected),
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
    assert_eq!(state.nose, AngleDegrees::ZERO);
}

#[test]
fn zero_variable_nose_rate_stays_finite_instead_of_propagating_refloat_nan() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_CONSTANT_ANGLE_FIELD,
        AngleDegrees::from_degrees(2.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_CONSTANT_ERPM_FIELD,
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(500.0),)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_RATE_FIELD,
        PidScale::new(0.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_MAX_FIELD,
        AngleDegrees::ZERO
    ));

    let target = nose_target(&config, Rpm::from_revolutions_per_minute(2_000.0));

    assert_eq!(target, AngleDegrees::from_degrees(2.0));
    assert!(target.as_degrees().is_finite());
}

#[test]
fn torque_tilt_covers_source_threshold_regen_limit_and_return() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_START_CURRENT_FIELD,
        MotorCurrent::new(Current::from_amps(10.0,))
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_STRENGTH_FIELD,
        PidScale::new(0.1)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_REGEN_STRENGTH_FIELD,
        PidScale::new(0.2)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_ANGLE_LIMIT_FIELD,
        AngleDegrees::from_degrees(3.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_FILTER_ON_SPEED_LIMIT_FIELD,
        vescpkg_rs::AngularVelocity::from_degrees_per_second(100.0),
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_FILTER_OFF_SPEED_LIMIT_FIELD,
        vescpkg_rs::AngularVelocity::from_degrees_per_second(50.0),
    ));
    let balance = config.balance();

    for (current, braking, expected) in [
        (5.0, false, 0.0),
        (20.0, false, 1.0),
        (100.0, false, 3.0),
        (-20.0, true, -2.0),
        (-100.0, true, -3.0),
    ] {
        assert_eq!(
            torque_target(balance, compat_torque(current), braking),
            AngleDegrees::from_degrees(expected),
        );
    }

    let mut state = RideModifierState::default();
    configure_modifiers(&mut state, &config, VescSeconds::from_seconds(0.01));
    let motor = ModifierMotorState {
        erpm: Rpm::from_revolutions_per_minute(3_000.0),
        direction: SmoothSetpointDirection::Forward,
        braking: false,
    };
    state.update_torque(
        balance,
        compat_torque(100.0),
        motor,
        VescSeconds::from_seconds(0.01),
    );
    let active = state.torque.value();
    assert!(active.is_positive());
    for _ in 0..100 {
        state.update_torque(
            balance,
            MotorTorque::ZERO,
            motor,
            VescSeconds::from_seconds(0.01),
        );
    }
    assert!(state.torque.value() < active);
}

#[test]
fn torque_tilt_uses_firmware_derived_torque_instead_of_raw_current() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_START_CURRENT_FIELD,
        MotorCurrent::new(Current::from_amps(10.0))
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_STRENGTH_FIELD,
        PidScale::new(0.1)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_ANGLE_LIMIT_FIELD,
        AngleDegrees::from_degrees(10.0)
    ));
    let current = Current::from_amps(30.0);
    let low_torque_constant = crate::motor_torque::motor_torque_constant_from_firmware_config(
        vescpkg_rs::prelude::FocMotorFluxLinkage::new(
            vescpkg_rs::prelude::FluxLinkage::from_webers(0.004),
        ),
        vescpkg_rs::prelude::MotorPoleCount::try_new(14).ok(),
    );

    let compatibility_target = torque_target(
        config.balance(),
        REFLOAT_COMPAT_TORQUE_CONSTANT.torque_from_current(current),
        false,
    );
    let configured_target = torque_target(
        config.balance(),
        low_torque_constant.torque_from_current(current),
        false,
    );

    assert_f32_eq!(compatibility_target.as_degrees(), 2.0);
    assert_eq!(configured_target, AngleDegrees::ZERO);
}

#[test]
fn atr_expected_acceleration_switches_slope_at_fifteen_newton_meters() {
    let erpm = Rpm::from_revolutions_per_minute(1_000.0);
    let ratio = PidScale::new(2.0);
    let compatibility_constant = REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp();
    let factor = 2.0 * compatibility_constant;
    let offset = 8.0 * compatibility_constant;

    let below = atr_expected_acceleration(MotorTorque::from_newton_meters(14.0), erpm, ratio)
        .as_revolutions_per_minute();
    let boundary = atr_expected_acceleration(MotorTorque::from_newton_meters(15.0), erpm, ratio)
        .as_revolutions_per_minute();
    let above = atr_expected_acceleration(MotorTorque::from_newton_meters(16.0), erpm, ratio)
        .as_revolutions_per_minute();

    assert_f32_eq!(below, (14.0 - offset) / factor);
    assert_f32_eq!(boundary, (15.0 - offset) / factor);
    assert_f32_eq!(above, boundary + 1.0 / (factor * 1.3));
    assert!(
        atr_expected_acceleration(MotorTorque::from_newton_meters(f32::NAN), erpm, ratio)
            .as_revolutions_per_minute()
            .is_nan()
    );
}

#[test]
fn atr_expected_acceleration_preserves_torque_and_erpm_signs() {
    let ratio = PidScale::new(1.0);
    let forward = atr_expected_acceleration(
        MotorTorque::from_newton_meters(20.0),
        Rpm::from_revolutions_per_minute(1_000.0),
        ratio,
    )
    .as_revolutions_per_minute();
    let reverse = atr_expected_acceleration(
        MotorTorque::from_newton_meters(-20.0),
        Rpm::from_revolutions_per_minute(-1_000.0),
        ratio,
    )
    .as_revolutions_per_minute();

    assert_f32_eq!(forward, -reverse);
}

#[test]
fn atr_threshold_deadband_suppresses_small_errors_and_offsets_larger_targets() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(vescpkg_rs::set_custom_config_fields!(
        editor;
        crate::config::FloatOutBoyBalanceConfig::ATR_STRENGTH_UP_FIELD => PidScale::new(1.0),
        crate::config::FloatOutBoyBalanceConfig::ATR_STRENGTH_DOWN_FIELD => PidScale::new(1.0),
        crate::config::FloatOutBoyBalanceConfig::ATR_THRESHOLD_UP_FIELD => AngleDegrees::from_degrees(2.0),
        crate::config::FloatOutBoyBalanceConfig::ATR_THRESHOLD_DOWN_FIELD => AngleDegrees::from_degrees(2.0),
        crate::config::FloatOutBoyBalanceConfig::ATR_ANGLE_LIMIT_FIELD => AngleDegrees::from_degrees(10.0),
        crate::config::FloatOutBoyBalanceConfig::ATR_AMPS_ACCEL_RATIO_FIELD => PidScale::new(1.0),
    ));
    let balance = config.balance();
    let elapsed = VescSeconds::from_seconds(0.01);
    let update_rate = SampleRate::from_hertz(100.0);

    let mut small = RideModifierState::default();
    configure_modifiers(&mut small, &config, elapsed);
    let small_input = RideModifierInput {
        motor_erpm: Rpm::from_revolutions_per_minute(1_500.0),
        filtered_torque: compat_torque(8.5),
        motor_current: MotorCurrent::new(Current::from_amps(8.5)),
        ..input()
    };
    for _ in 0..200 {
        small.update_atr(
            balance,
            small_input,
            ModifierMotorState::from_input(small_input),
            elapsed,
            update_rate,
        );
    }
    assert!(small.atr_accel_diff() > 0.0);
    assert_eq!(small.atr.angle.value(), AngleDegrees::ZERO);

    let mut large = RideModifierState::default();
    configure_modifiers(&mut large, &config, elapsed);
    let large_input = RideModifierInput {
        motor_erpm: Rpm::from_revolutions_per_minute(1_500.0),
        filtered_torque: compat_torque(14.0),
        motor_current: MotorCurrent::new(Current::from_amps(14.0)),
        ..input()
    };
    for _ in 0..600 {
        large.update_atr(
            balance,
            large_input,
            ModifierMotorState::from_input(large_input),
            elapsed,
            update_rate,
        );
    }
    assert!(large.atr.angle.value().is_positive());
    assert!(large.atr.angle.value() < AngleDegrees::from_degrees(5.0));
    assert!((large.atr.angle.value().as_degrees() - (large.atr_accel_diff() - 2.0)).abs() < 0.05);
}

#[test]
fn atr_covers_acceleration_speed_boost_braking_limit_and_recovery() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_STRENGTH_UP_FIELD,
        PidScale::new(1.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_STRENGTH_DOWN_FIELD,
        PidScale::new(1.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_THRESHOLD_UP_FIELD,
        AngleDegrees::ZERO
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_THRESHOLD_DOWN_FIELD,
        AngleDegrees::ZERO
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_SPEED_BOOST_FIELD,
        PidScale::new(0.5)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_ANGLE_LIMIT_FIELD,
        AngleDegrees::from_degrees(3.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_FILTER_ON_SPEED_LIMIT_FIELD,
        vescpkg_rs::AngularVelocity::from_degrees_per_second(100.0),
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_FILTER_OFF_SPEED_LIMIT_FIELD,
        vescpkg_rs::AngularVelocity::from_degrees_per_second(50.0),
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_AMPS_ACCEL_RATIO_FIELD,
        PidScale::new(1.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_AMPS_DECEL_RATIO_FIELD,
        PidScale::new(1.0)
    ));
    let balance = config.balance();
    let mut state = RideModifierState::default();
    let elapsed = VescSeconds::from_seconds(0.01);
    let update_rate = SampleRate::from_hertz(100.0);
    configure_modifiers(&mut state, &config, elapsed);
    let accelerating = RideModifierInput {
        motor_erpm: Rpm::from_revolutions_per_minute(4_000.0),
        filtered_torque: compat_torque(30.0),
        motor_current: MotorCurrent::new(Current::from_amps(30.0)),
        ..input()
    };

    for _ in 0..200 {
        state.update_atr(
            balance,
            accelerating,
            ModifierMotorState::from_input(accelerating),
            elapsed,
            update_rate,
        );
    }
    let accelerating_setpoint = state.atr.angle.value();
    assert!(accelerating_setpoint.is_positive());
    assert!(accelerating_setpoint <= AngleDegrees::from_degrees(3.0));
    assert!((state.atr.speed_boost - 1.0 / 7.0).abs() < 0.000_001);

    let braking = RideModifierInput {
        filtered_torque: compat_torque(-30.0),
        motor_current: MotorCurrent::new(Current::from_amps(-30.0)),
        ..accelerating
    };
    for _ in 0..400 {
        state.update_atr(
            balance,
            braking,
            ModifierMotorState::from_input(braking),
            elapsed,
            update_rate,
        );
    }
    assert!(state.atr.angle.value().is_negative());
    assert!(state.atr.angle.value() >= AngleDegrees::from_degrees(-3.0));
    assert!(state.atr.speed_boost.abs() < f32::EPSILON);

    let before_recovery = state.atr.angle.value();
    for _ in 0..1_000 {
        let recovery = RideModifierInput {
            filtered_torque: compat_torque(8.0),
            motor_current: MotorCurrent::new(Current::from_amps(8.0)),
            ..accelerating
        };
        state.update_atr(
            balance,
            recovery,
            ModifierMotorState::from_input(recovery),
            elapsed,
            update_rate,
        );
    }
    assert!(state.atr.angle.value() > before_recovery);
}

#[test]
fn brake_and_turn_tilt_cover_source_gates_saturation_direction_and_return() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(vescpkg_rs::set_custom_config_fields!(
        editor;
        crate::config::FloatOutBoyBalanceConfig::BRAKE_TILT_STRENGTH_FIELD => PidScale::new(10.0),
        crate::config::FloatOutBoyBalanceConfig::BRAKE_TILT_LINGERING_FIELD => PidScale::new(2.0),
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_STRENGTH_FIELD => PidScale::new(100.0),
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_ANGLE_LIMIT_FIELD => AngleDegrees::from_degrees(3.0),
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_START_ERPM_FIELD => ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_000.0)),
    ));
    let balance = config.balance();
    let mut state = RideModifierState {
        turn: TurnTiltState {
            yaw: WrappedAngleMotion::from_parts(
                AngleDegrees::ZERO,
                AngularVelocity::from_degrees_per_second(72.0),
                AngleDegrees::from_degrees(20.0),
            ),
            ..TurnTiltState::default()
        },
        ..RideModifierState::default()
    };
    configure_modifiers(&mut state, &config, VescSeconds::from_seconds(0.01));

    let strength = balance.turn_tilt_strength();
    assert_eq!(
        turn_target(
            &state.turn,
            balance,
            strength,
            Rpm::from_revolutions_per_minute(500.0),
        ),
        AngleDegrees::ZERO,
    );
    assert_eq!(
        turn_target(
            &state.turn,
            balance,
            strength,
            Rpm::from_revolutions_per_minute(3_000.0),
        ),
        AngleDegrees::from_degrees(3.0),
    );
    assert_eq!(
        turn_target(
            &state.turn,
            balance,
            strength,
            Rpm::from_revolutions_per_minute(-3_000.0),
        ),
        AngleDegrees::from_degrees(-3.0),
    );

    let braking = RideModifierInput {
        balance_pitch: AngleDegrees::from_degrees(5.0),
        motor_current: MotorCurrent::new(Current::from_amps(-5.0)),
        ..input()
    };
    for _ in 0..100 {
        state.update_brake(
            balance,
            braking,
            ModifierMotorState::from_input(braking),
            VescSeconds::from_seconds(0.01),
        );
    }
    let sustained = state.brake.value();
    assert!(sustained.is_positive());
    for _ in 0..100 {
        let coasting = RideModifierInput {
            motor_current: MotorCurrent::new(Current::ZERO),
            ..braking
        };
        state.update_brake(
            balance,
            coasting,
            ModifierMotorState::from_input(coasting),
            VescSeconds::from_seconds(0.01),
        );
    }
    assert!(state.brake.value() < sustained);

    state.update_turn(
        balance,
        ModifierMotorState::from_input(input()),
        VescSeconds::from_seconds(0.01),
    );
    let active_turn = state.turn.angle.value();
    assert!(active_turn.is_positive());
    state.turn.yaw.clear_motion();
    for _ in 0..100 {
        state.update_turn(
            balance,
            ModifierMotorState::from_input(input()),
            VescSeconds::from_seconds(0.01),
        );
    }
    assert!(state.turn.angle.value() < active_turn);
}

#[test]
fn reverse_brake_tilt_drives_negative_angle() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(vescpkg_rs::set_custom_config_fields!(
        editor;
        crate::config::FloatOutBoyBalanceConfig::BRAKE_TILT_STRENGTH_FIELD => PidScale::new(10.0),
        crate::config::FloatOutBoyBalanceConfig::BRAKE_TILT_LINGERING_FIELD => PidScale::new(2.0),
    ));
    let balance = config.balance();
    let reverse_braking = RideModifierInput {
        balance_pitch: AngleDegrees::from_degrees(-5.0),
        motor_erpm: Rpm::from_revolutions_per_minute(-3_000.0),
        motor_current: MotorCurrent::new(Current::from_amps(-5.0)),
        ..input()
    };
    let mut reverse_state = RideModifierState::default();
    configure_modifiers(&mut reverse_state, &config, VescSeconds::from_seconds(0.01));
    for _ in 0..100 {
        reverse_state.update_brake(
            balance,
            reverse_braking,
            ModifierMotorState::from_input(reverse_braking),
            VescSeconds::from_seconds(0.01),
        );
    }
    assert!(reverse_state.brake.value().is_negative());

    let mut attenuated_state = RideModifierState {
        atr: AtrState {
            accel_diff: Rpm::from_revolutions_per_minute(1.5),
            ..AtrState::default()
        },
        ..RideModifierState::default()
    };
    configure_modifiers(
        &mut attenuated_state,
        &config,
        VescSeconds::from_seconds(0.01),
    );
    for _ in 0..100 {
        attenuated_state.update_brake(
            balance,
            reverse_braking,
            ModifierMotorState::from_input(reverse_braking),
            VescSeconds::from_seconds(0.01),
        );
    }
    assert!(attenuated_state.brake.value().is_negative());
    assert!(attenuated_state.brake.value() > reverse_state.brake.value());

    let mut suppressed_state = RideModifierState {
        atr: AtrState {
            accel_diff: Rpm::from_revolutions_per_minute(2.5),
            ..AtrState::default()
        },
        ..RideModifierState::default()
    };
    configure_modifiers(
        &mut suppressed_state,
        &config,
        VescSeconds::from_seconds(0.01),
    );
    for _ in 0..100 {
        suppressed_state.update_brake(
            balance,
            reverse_braking,
            ModifierMotorState::from_input(reverse_braking),
            VescSeconds::from_seconds(0.01),
        );
    }
    assert_eq!(suppressed_state.brake.value(), AngleDegrees::ZERO);
}

#[test]
fn brake_tilt_release_rate_uses_atr_off_speed_limit() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::BRAKE_TILT_STRENGTH_FIELD,
        PidScale::new(5.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::BRAKE_TILT_LINGERING_FIELD,
        PidScale::new(1.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_FILTER_ON_SPEED_LIMIT_FIELD,
        AngularVelocity::from_degrees_per_second(100.0)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_FILTER_OFF_SPEED_LIMIT_FIELD,
        AngularVelocity::from_degrees_per_second(2.0)
    ));

    let mut state = RideModifierState::default();
    configure_modifiers(&mut state, &config, VescSeconds::from_seconds(0.01));
    state
        .brake
        .set_value_for_test(AngleDegrees::from_degrees(3.0));
    let mut coasting = input();
    coasting.balance_pitch = AngleDegrees::from_degrees(1.0);
    for _ in 0..100 {
        state.update_brake(
            config.balance(),
            coasting,
            ModifierMotorState::from_input(coasting),
            VescSeconds::from_seconds(0.01),
        );
    }
    assert!(
        state.brake.value() >= AngleDegrees::from_degrees(0.9)
            && state.brake.value() < AngleDegrees::from_degrees(3.0),
        "expected partial brake release using off_speed_limit (< 3.0 deg and >= 0.9 deg): {:?}",
        state.brake.value()
    );
}
