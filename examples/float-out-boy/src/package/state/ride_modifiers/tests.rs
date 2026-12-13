use super::*;
use vescpkg_rs::prelude::{ElectricalSpeed, PidScale};
use vescpkg_rs::test_support::FirmwareTest;

fn input() -> RideModifierInput {
    RideModifierInput {
        base_setpoint: Angle::ZERO,
        remote_setpoint: Angle::ZERO,
        balance_pitch: Angle::ZERO,
        motor_erpm: Rpm::from_revolutions_per_minute(3_000.0),
        filtered_torque: MotorTorque::ZERO,
        motor_current: MotorCurrent::new(Current::ZERO),
        acceleration: vescpkg_rs::RpmPerSecond::ZERO,
        wheelslip: FloatOutBoyWheelSlipState::None,
    }
}

fn nominal_elapsed() -> VescSeconds {
    VescSeconds::from_seconds(1.0 / LOOP_HERTZ_COMPAT)
}

fn nominal_rate() -> SampleRate {
    SampleRate::from_hertz(LOOP_HERTZ_COMPAT)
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
        Angle::from_degrees(10.0)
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
            Angle::from_degrees(f32::from(tick) * 0.1),
            nominal_elapsed(),
            nominal_rate(),
        );
        state.advance(&config, input());
    }
    state.aggregate_yaw(Angle::from_degrees(10.0), nominal_elapsed(), nominal_rate());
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
            Angle::from_degrees(f32::from(step) * 0.1),
            VescSeconds::from_seconds(0.002),
            SampleRate::from_hertz(500.0),
        );
    }
    for step in 1..=25_i16 {
        slow.aggregate_yaw(
            Angle::from_degrees(f32::from(step) * 0.2),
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
        (fast.turn.yaw.aggregate() - slow.turn.yaw.aggregate()).abs() < Angle::from_degrees(0.01)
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
        Angle::from_degrees(10.0)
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
            Angle::from_degrees(f32::from(tick) * 0.1),
            nominal_elapsed(),
            nominal_rate(),
        );
        state.advance(&config, input());
    }
    state.aggregate_yaw(Angle::from_degrees(10.0), nominal_elapsed(), nominal_rate());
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
            balance_pitch: Angle::from_degrees(5.0),
            motor_current: MotorCurrent::new(Current::from_amps(-5.0)),
            ..input()
        },
    );

    assert!(setpoints.brake_tilt().is_positive());
}

#[test]
fn wheelslip_winds_down_and_aggregates_the_stronger_matching_torque_like_float_out_boy() {
    let mut state = RideModifierState {
        nose: Angle::from_degrees(1.0),
        ..RideModifierState::default()
    };
    state
        .turn
        .angle
        .set_value_for_test(Angle::from_degrees(2.0));
    state.atr.angle.set_value_for_test(Angle::from_degrees(4.0));
    state.brake.set_value_for_test(Angle::from_degrees(5.0));
    state.torque.set_value_for_test(Angle::from_degrees(3.0));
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

    assert_eq!(state.nose, Angle::from_degrees(1.0));
    assert_eq!(
        setpoints.turn_tilt(),
        Angle::from_degrees(2.0 * (1.0 - 0.009_95))
    );
    assert_eq!(
        setpoints.torque_tilt(),
        Angle::from_degrees(3.0 * (1.0 - 0.009_95))
    );
    assert_eq!(setpoints.atr(), Angle::from_degrees(4.0 * (1.0 - 0.009_95)));
    assert_eq!(
        setpoints.brake_tilt(),
        Angle::from_degrees(5.0 * (1.0 - 0.009_95))
    );
    assert_eq!(
        setpoints.board(),
        Angle::from_degrees(1.0 + 2.0 * (1.0 - 0.009_95) + (4.0 + 5.0) * (1.0 - 0.009_95)),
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
        .set_value_for_test(Angle::from_degrees(2.0));
    state.torque.set_value_for_test(Angle::from_degrees(3.0));
    state.atr.angle.set_value_for_test(Angle::from_degrees(4.0));
    state.brake.set_value_for_test(Angle::from_degrees(5.0));

    let before = state.applied_setpoints(Angle::ZERO, Angle::ZERO);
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
        nose: Angle::from_degrees(1.0),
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
        .set_value_for_test(Angle::from_degrees(2.0));
    state.torque.set_value_for_test(Angle::from_degrees(3.0));
    state.atr.angle.set_value_for_test(Angle::from_degrees(1.5));
    state.brake.set_value_for_test(Angle::from_degrees(0.5));
    let retained = state;

    let frozen = state.frozen_setpoints(Angle::from_degrees(4.0), Angle::from_degrees(-1.0));
    assert_eq!(state, retained);
    assert_eq!(frozen.board(), Angle::from_degrees(3.0));
    assert_eq!(frozen.remote(), Angle::from_degrees(-1.0));
    assert_eq!(frozen.atr(), Angle::from_degrees(1.5));
    assert_eq!(frozen.brake_tilt(), Angle::from_degrees(0.5));
    assert_eq!(frozen.torque_tilt(), Angle::from_degrees(3.0));
    assert_eq!(frozen.turn_tilt(), Angle::from_degrees(2.0));

    let resumed = state.applied_setpoints(Angle::from_degrees(4.0), Angle::from_degrees(-1.0));
    assert_eq!(resumed.board(), Angle::from_degrees(9.0));

    let wound_down = state.advance(
        &config,
        RideModifierInput {
            base_setpoint: Angle::from_degrees(4.0),
            remote_setpoint: Angle::from_degrees(-1.0),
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
fn source_sign_treats_both_zero_encodings_as_nonnegative() {
    let positive = Angle::from_degrees(3.0);
    let positive_zero = Angle::from_degrees(0.0);
    let negative_zero = Angle::from_degrees(-0.0);

    assert!(positive_zero.has_same_sign(positive));
    assert!(negative_zero.has_same_sign(positive));
    assert_eq!(combine_torque_offsets(negative_zero, positive), positive,);
}

#[test]
fn atr_transition_boost_scales_only_opposite_sign_transitions() {
    let configured = PidScale::new(2.0);
    let factor = |setpoint, target| {
        atr_transition_multiplier(
            Angle::from_degrees(setpoint),
            Angle::from_degrees(target),
            configured,
        )
        .factor()
    };

    assert!((factor(-2.0, 0.5) - 2.0).abs() < f32::EPSILON);
    assert!((factor(-1.0, 0.5) - 1.5).abs() < f32::EPSILON);
    assert!((factor(2.0, 0.5) - 1.0).abs() < f32::EPSILON);
    assert!((factor(-0.5, 0.5) - 1.0).abs() < f32::EPSILON);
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
        Angle::from_degrees(2.0)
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
        Angle::from_degrees(3.0)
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
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(500.0),)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_RATE_FIELD,
        PidScale::new(0.0)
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
        Angle::from_degrees(3.0)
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
            Angle::from_degrees(expected),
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
        Angle::from_degrees(10.0)
    ));
    let current = Current::from_amps(30.0);
    let low_torque_constant = crate::motor_torque::motor_torque_constant_from_firmware_config(
        vescpkg_rs::prelude::FluxLinkage::from_webers(0.004),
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
    assert_eq!(configured_target, Angle::ZERO);
}

#[test]
fn atr_expected_acceleration_switches_slope_at_fifteen_newton_meters() {
    let erpm = Rpm::from_revolutions_per_minute(1_000.0);
    let ratio = PidScale::new(2.0);
    let compatibility_constant = REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp();
    let factor = 2.0 * compatibility_constant;
    let offset = 8.0 * compatibility_constant;

    let below = atr_expected_acceleration(MotorTorque::from_newton_meters(14.0), erpm, ratio);
    let boundary = atr_expected_acceleration(MotorTorque::from_newton_meters(15.0), erpm, ratio);
    let above = atr_expected_acceleration(MotorTorque::from_newton_meters(16.0), erpm, ratio);

    assert_f32_eq!(below, (14.0 - offset) / factor);
    assert_f32_eq!(boundary, (15.0 - offset) / factor);
    assert_f32_eq!(above, boundary + 1.0 / (factor * 1.3));
}

#[test]
fn atr_expected_acceleration_preserves_torque_and_erpm_signs() {
    let ratio = PidScale::new(1.0);
    let forward = atr_expected_acceleration(
        MotorTorque::from_newton_meters(20.0),
        Rpm::from_revolutions_per_minute(1_000.0),
        ratio,
    );
    let reverse = atr_expected_acceleration(
        MotorTorque::from_newton_meters(-20.0),
        Rpm::from_revolutions_per_minute(-1_000.0),
        ratio,
    );

    assert_f32_eq!(forward, -reverse);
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
        Angle::ZERO
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_THRESHOLD_DOWN_FIELD,
        Angle::ZERO
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_SPEED_BOOST_FIELD,
        PidScale::new(0.5)
    ));
    assert!(editor.set(
        crate::config::FloatOutBoyBalanceConfig::ATR_ANGLE_LIMIT_FIELD,
        Angle::from_degrees(3.0)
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
    assert!(accelerating_setpoint <= Angle::from_degrees(3.0));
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
    assert!(state.atr.angle.value() >= Angle::from_degrees(-3.0));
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
    let _firmware = FirmwareTest::new();
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(vescpkg_rs::set_custom_config_fields!(
        editor;
        crate::config::FloatOutBoyBalanceConfig::BRAKE_TILT_STRENGTH_FIELD => PidScale::new(10.0),
        crate::config::FloatOutBoyBalanceConfig::BRAKE_TILT_LINGERING_FIELD => PidScale::new(2.0),
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_STRENGTH_FIELD => PidScale::new(100.0),
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_ANGLE_LIMIT_FIELD => Angle::from_degrees(3.0),
        crate::config::FloatOutBoyBalanceConfig::TURN_TILT_START_ERPM_FIELD => ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_000.0)),
    ));
    let balance = config.balance();
    let mut state = RideModifierState {
        turn: TurnTiltState {
            yaw: WrappedAngleMotion::from_parts(
                Angle::ZERO,
                AngularVelocity::from_degrees_per_second(72.0),
                Angle::from_degrees(20.0),
            ),
            ..TurnTiltState::default()
        },
        ..RideModifierState::default()
    };
    configure_modifiers(&mut state, &config, VescSeconds::from_seconds(0.01));

    let strength = balance.turn_tilt_strength().value();
    assert_eq!(
        turn_target(
            &state.turn,
            balance,
            strength,
            Rpm::from_revolutions_per_minute(500.0),
        ),
        Angle::ZERO,
    );
    assert_eq!(
        turn_target(
            &state.turn,
            balance,
            strength,
            Rpm::from_revolutions_per_minute(3_000.0),
        ),
        Angle::from_degrees(3.0),
    );
    assert_eq!(
        turn_target(
            &state.turn,
            balance,
            strength,
            Rpm::from_revolutions_per_minute(-3_000.0),
        ),
        Angle::from_degrees(-3.0),
    );

    let braking = RideModifierInput {
        balance_pitch: Angle::from_degrees(5.0),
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

fn trace_config() -> FloatOutBoyConfigImage {
    use crate::config::FloatOutBoyBalanceConfig as Field;
    let mut config = FloatOutBoyConfigImage::defaults();
    let mut editor = config.editor();
    assert!(vescpkg_rs::set_custom_config_fields!(editor;
        Field::ATR_FILTER_TIME_CONSTANT_FIELD => VescSeconds::from_seconds(0.1),
        Field::ATR_FILTER_ON_SPEED_TIME_CONSTANT_FIELD => VescSeconds::from_seconds(0.05),
        Field::ATR_FILTER_OFF_SPEED_TIME_CONSTANT_FIELD => VescSeconds::from_seconds(0.08),
        Field::ATR_FILTER_ON_SPEED_LIMIT_FIELD => AngularVelocity::from_degrees_per_second(18.0),
        Field::ATR_FILTER_OFF_SPEED_LIMIT_FIELD => AngularVelocity::from_degrees_per_second(6.0),
        Field::ATR_STRENGTH_UP_FIELD => PidScale::new(2.0),
        Field::ATR_STRENGTH_DOWN_FIELD => PidScale::new(1.0),
        Field::ATR_THRESHOLD_UP_FIELD => Angle::from_degrees(0.0),
        Field::ATR_THRESHOLD_DOWN_FIELD => Angle::from_degrees(0.0),
        Field::ATR_ANGLE_LIMIT_FIELD => Angle::from_degrees(8.0),
        Field::ATR_AMPS_ACCEL_RATIO_FIELD => PidScale::new(6.0),
        Field::ATR_AMPS_DECEL_RATIO_FIELD => PidScale::new(8.0),
        Field::ATR_SPEED_BOOST_FIELD => PidScale::new(0.5),
        Field::ATR_TRANSITION_BOOST_FIELD => PidScale::new(2.0),
        Field::BRAKE_TILT_STRENGTH_FIELD => PidScale::new(10.0),
        Field::BRAKE_TILT_LINGERING_FIELD => PidScale::new(2.0),
        Field::TORQUE_TILT_FILTER_TIME_CONSTANT_FIELD => VescSeconds::from_seconds(0.1),
        Field::TORQUE_TILT_FILTER_ON_SPEED_TIME_CONSTANT_FIELD => VescSeconds::from_seconds(0.05),
        Field::TORQUE_TILT_FILTER_OFF_SPEED_TIME_CONSTANT_FIELD => VescSeconds::from_seconds(0.08),
        Field::TORQUE_TILT_FILTER_ON_SPEED_LIMIT_FIELD => AngularVelocity::from_degrees_per_second(18.0),
        Field::TORQUE_TILT_FILTER_OFF_SPEED_LIMIT_FIELD => AngularVelocity::from_degrees_per_second(6.0),
        Field::TORQUE_TILT_STRENGTH_FIELD => PidScale::new(0.2),
        Field::TORQUE_TILT_REGEN_STRENGTH_FIELD => PidScale::new(0.1),
        Field::TORQUE_TILT_START_CURRENT_FIELD => MotorCurrent::new(Current::from_amps(3.0)),
        Field::TORQUE_TILT_ANGLE_LIMIT_FIELD => Angle::from_degrees(5.0),
        Field::TURN_TILT_FILTER_TIME_CONSTANT_FIELD => VescSeconds::from_seconds(0.1),
        Field::TURN_TILT_STRENGTH_FIELD => PidScale::new(10.0),
        Field::TURN_TILT_ANGLE_LIMIT_FIELD => Angle::from_degrees(4.0),
        Field::TURN_TILT_START_ANGLE_FIELD => Angle::from_degrees(2.0),
        Field::TURN_TILT_START_ERPM_FIELD => ElectricalSpeed::new(Rpm::from_revolutions_per_minute(500.0)),
        Field::TURN_TILT_ERPM_BOOST_RAW_FIELD => ElectricalSpeed::new(Rpm::from_revolutions_per_minute(100.0)),
        Field::TURN_TILT_START_ERPM_BOOST_END_FIELD => ElectricalSpeed::new(Rpm::from_revolutions_per_minute(5000.0)),
        Field::TURN_TILT_YAW_AGGREGATE_FIELD => vescpkg_rs::WireByte::new(30),
    ));
    config
}

#[test]
fn refloat_ride_modifier_traces() {
    let config = trace_config();
    let mut state = RideModifierState::default();
    let mut previous = None;
    let mut yaw = 0.0;
    for p in crate::refloat::phases() {
        let dt = VescSeconds::from_seconds(p.hz.recip());
        if previous.replace(p.hz.to_bits()) != Some(p.hz.to_bits()) {
            state.reset();
            configure_modifiers(&mut state, &config, dt);
            yaw = 0.0;
        }
        let input = RideModifierInput {
            motor_erpm: Rpm::from_revolutions_per_minute(p.rpm),
            motor_current: MotorCurrent::new(Current::from_amps(p.amps)),
            filtered_torque: compat_torque(p.amps * p.rpm.signum()),
            acceleration: vescpkg_rs::RpmPerSecond::from_rpm_per_second(p.acceleration),
            balance_pitch: Angle::from_degrees(p.pitch),
            wheelslip: if p.slip {
                FloatOutBoyWheelSlipState::Detected
            } else {
                FloatOutBoyWheelSlipState::None
            },
            ..input()
        };
        for _ in 0..p.ticks {
            yaw += 60.0 * dt.as_seconds();
            state.aggregate_yaw(Angle::from_degrees(yaw), dt, SampleRate::from_hertz(p.hz));
            state.advance_elapsed(&config, input, dt);
        }
        p.check(
            [
                "acceleration error",
                "ATR",
                "transition boost",
                "brake",
                "torque",
                "turn",
            ],
            [
                state.atr_accel_diff(),
                state.atr.angle.value().as_degrees(),
                state.atr_transition_boost().factor(),
                state.brake.value().as_degrees(),
                state.torque.value().as_degrees(),
                state.turn.angle.value().as_degrees(),
            ],
            p.modifiers,
        );
    }
}

#[test]
fn refloat_atr_acceleration_is_measured_in_720_hz_steps_before_saturation() {
    let config = trace_config();
    for hz in [416.0, 500.0, 720.0, 832.0, 1000.0] {
        let rate = SampleRate::from_hertz(hz);
        let dt = VescSeconds::from_seconds(1.0 / hz);
        for rpm in [251.0, 1000.0, 1001.0, 2000.0, 2001.0] {
            let step = |accel| {
                let mut state = RideModifierState::default();
                state.configure_smooth_setpoints(config.balance(), rate);
                state.advance_elapsed(
                    &config,
                    RideModifierInput {
                        filtered_torque: compat_torque(8.0),
                        motor_erpm: Rpm::from_revolutions_per_minute(rpm),
                        acceleration: vescpkg_rs::RpmPerSecond::from_rpm_per_second(accel),
                        ..input()
                    },
                    dt,
                );
                state.atr_accel_diff()
            };
            let unit = step(720.0);
            assert!(unit < 0.0);
            for eighths in -64_i16..=64 {
                let delta = f32::from(eighths) / 8.0;
                assert_f32_eq!(step(delta * 720.0), unit * delta.clamp(-5.0, 5.0));
            }
        }
    }
}

// Refloat leaves the previous target latched when pitch crosses neutral while
// current still indicates braking. Only the filter should prolong brake tilt.
#[test]
fn brake_tilt_releases_after_pitch_crosses_neutral_even_under_regen() {
    let config = trace_config();
    for hz in [500.0_f32, 720.0, 1000.0] {
        let dt = VescSeconds::from_seconds(hz.recip());
        for direction in [-1.0, 1.0] {
            let mut state = RideModifierState::default();
            configure_modifiers(&mut state, &config, dt);
            let mut sample = RideModifierInput {
                motor_erpm: Rpm::from_revolutions_per_minute(3000.0 * direction),
                balance_pitch: Angle::from_degrees(5.0 * direction),
                motor_current: MotorCurrent::new(Current::from_amps(-5.0)),
                ..input()
            };
            let motor = ModifierMotorState::from_input(sample);
            assert!(motor.braking);
            for _ in 0..1000 {
                state.update_brake(config.balance(), sample, motor, dt);
            }
            let sustained = state.brake.value().as_degrees() * direction;
            assert!(sustained > 0.5);
            sample.balance_pitch = -sample.balance_pitch;
            state.update_brake(config.balance(), sample, motor, dt);
            assert!(state.brake.value().as_degrees() * direction > sustained * 0.9);
            for _ in 0..3000 {
                state.update_brake(config.balance(), sample, motor, dt);
            }
            assert!(state.brake.value().as_degrees().abs() < 0.001);
        }
    }
}
