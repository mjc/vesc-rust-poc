use super::super::{
    booster::Branch,
    loop_io::{LoopConfig, LoopInput, LoopState, PidState},
    pid::pitch_rate,
};
use crate::motor_torque::{
    MotorTorque, MotorTorqueConstant, REFLOAT_COMPAT_TORQUE_CONSTANT,
    motor_torque_constant_from_firmware_config,
};
use crate::protocol::FloatOutBoyMode;
use vescpkg_rs::prelude::{
    Angle, AngleCurrentGain, AngularVelocity, Current, ElectricalSpeed, IntegralCurrentGain,
    MotorCurrent, MotorCurrentLimit, PidScale, RateCurrentGain, Rpm, VescSeconds,
};

fn motor_current(current: Current) -> MotorCurrent {
    MotorCurrent::new(current)
}

fn motor_current_limit(current: Current) -> MotorCurrentLimit {
    MotorCurrentLimit::new(current)
}

fn motor_current_limits(
    positive: Current,
    negative: Current,
) -> vescpkg_rs::DirectionalCurrentLimits<MotorCurrentLimit> {
    vescpkg_rs::DirectionalCurrentLimits::new(
        motor_current_limit(positive),
        motor_current_limit(negative),
    )
}

fn electrical_speed(speed: Rpm) -> ElectricalSpeed {
    ElectricalSpeed::new(speed)
}

fn base_config() -> LoopConfig {
    LoopConfig {
        kp: AngleCurrentGain::new(0.0),
        kp2: RateCurrentGain::new(0.0),
        ki: IntegralCurrentGain::new(0.0),
        kp_brake: PidScale::new(1.0),
        kp2_brake: PidScale::new(1.0),
        ki_limit: motor_current_limit(Current::from_amps(0.0)),
        booster_angle: Angle::from_degrees(0.0),
        booster_ramp: Angle::from_degrees(0.0),
        booster_current: motor_current(Current::from_amps(0.0)),
        brkbooster_angle: Angle::from_degrees(0.0),
        brkbooster_ramp: Angle::from_degrees(0.0),
        brkbooster_current: motor_current(Current::from_amps(0.0)),
    }
}

fn base_input() -> LoopInput {
    LoopInput {
        setpoint: Angle::from_degrees(0.0),
        brake_tilt_setpoint: Angle::from_degrees(0.0),
        balance_pitch: Angle::from_degrees(0.0),
        raw_pitch: Angle::from_degrees(0.0),
        pitch_rate: AngularVelocity::from_degrees_per_second(0.0),
        motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(0.0)),
        motor_current: motor_current(Current::from_amps(1.0)),
        motor_current_limits: motor_current_limits(
            Current::from_amps(100.0),
            Current::from_amps(100.0),
        ),
        mode: FloatOutBoyMode::Normal,
        motor_torque_constant: REFLOAT_COMPAT_TORQUE_CONSTANT,
    }
}

fn base_state() -> LoopState {
    LoopState {
        balance_current: motor_current(Current::from_amps(0.0)),
        booster_torque: MotorTorque::ZERO,
        pid: PidState::default(),
        softstart_pid_limit: motor_current(Current::from_amps(100.0)),
    }
}

fn assert_current(actual: MotorCurrent, expected: MotorCurrent) {
    assert!((actual.current().as_amps() - expected.current().as_amps()).abs() < 0.0001);
}

fn low_torque_constant() -> MotorTorqueConstant {
    motor_torque_constant_from_firmware_config(
        vescpkg_rs::prelude::FluxLinkage::from_webers(0.004),
        vescpkg_rs::prelude::MotorPoleCount::try_new(14).ok(),
    )
}

fn assert_compat_torque(actual: MotorTorque, expected: MotorCurrent) {
    assert_current(
        REFLOAT_COMPAT_TORQUE_CONSTANT.motor_current_from_torque(actual),
        expected,
    );
}

fn assert_scale(actual: PidScale, expected: PidScale) {
    assert!((actual.value() - expected.value()).abs() < 0.0001);
}

struct SmoothedLoopOutput {
    state: LoopState,
    requested_current: MotorCurrent,
}

fn advance_loop(config: LoopConfig, input: LoopInput, state: LoopState) -> SmoothedLoopOutput {
    let mut output = state.advance_balance_loop_elapsed(config, input, base_elapsed());
    let requested_current = output
        .state
        .smooth_current(output.target_current, base_elapsed());
    SmoothedLoopOutput {
        state: output.state,
        requested_current,
    }
}

fn base_elapsed() -> VescSeconds {
    VescSeconds::from_seconds(0.01)
}

fn alpha(cutoff_hertz: f32) -> f32 {
    super::super::ema_alpha(cutoff_hertz, base_elapsed())
}

#[test]
fn balance_loop_softstart_uses_measured_elapsed_time() {
    let state = LoopState {
        softstart_pid_limit: motor_current(Current::ZERO),
        ..base_state()
    };

    let output = state.advance_balance_loop_elapsed(
        base_config(),
        base_input(),
        VescSeconds::from_seconds(0.004),
    );

    assert_current(
        output.state.softstart_pid_limit,
        motor_current(Current::from_amps(0.4)),
    );
}

#[test]
fn pid_integral_matches_over_equal_elapsed_time_at_different_cadences() {
    let config = LoopConfig {
        ki: IntegralCurrentGain::new(1.0),
        ki_limit: motor_current_limit(Current::ZERO),
        ..base_config()
    };
    let input = LoopInput {
        setpoint: Angle::from_degrees(1.0),
        ..base_input()
    };
    let mut fast = base_state();
    let mut slow = base_state();

    for _ in 0..100 {
        fast = fast
            .advance_balance_loop_elapsed(config, input, VescSeconds::from_seconds(0.01))
            .state;
    }
    for _ in 0..50 {
        slow = slow
            .advance_balance_loop_elapsed(config, input, VescSeconds::from_seconds(0.02))
            .state;
    }

    let integral_amps = |state: LoopState| {
        REFLOAT_COMPAT_TORQUE_CONSTANT
            .current_from_torque(state.pid.integral_torque)
            .as_amps()
    };
    assert!((integral_amps(fast) - integral_amps(slow)).abs() < 0.001);
    assert!((integral_amps(fast) - 720.0).abs() < 0.001);
}

#[test]
fn balance_loop_unit_updates_pid_scales_by_erpm_direction_like_float_out_boy_pid() {
    let config = LoopConfig {
        kp_brake: PidScale::new(2.0),
        kp2_brake: PidScale::new(3.0),
        ..base_config()
    };
    let state = base_state();
    let elapsed = base_elapsed();

    let alpha_1hz = crate::balance::ema_alpha(1.0, elapsed);

    let coasting = state.with_updated_pid_state(
        &config,
        electrical_speed(Rpm::from_revolutions_per_minute(0.0)),
        state.pid.integral_torque,
        alpha_1hz,
    );
    let forward = state.with_updated_pid_state(
        &config,
        electrical_speed(Rpm::from_revolutions_per_minute(1000.0)),
        state.pid.integral_torque,
        alpha_1hz,
    );
    let reverse = state.with_updated_pid_state(
        &config,
        electrical_speed(Rpm::from_revolutions_per_minute(-1000.0)),
        state.pid.integral_torque,
        alpha_1hz,
    );

    assert_scale(coasting.pid.kp_brake_scale, PidScale::new(1.0));
    assert_scale(coasting.pid.kp2_brake_scale, PidScale::new(1.0));
    assert_scale(coasting.pid.kp_accel_scale, PidScale::new(1.0));
    assert_scale(coasting.pid.kp2_accel_scale, PidScale::new(1.0));

    assert_scale(forward.pid.kp_brake_scale, PidScale::new(1.0 + alpha(1.0)));
    assert_scale(
        forward.pid.kp2_brake_scale,
        PidScale::new(1.0 + 2.0 * alpha(1.0)),
    );
    assert_scale(forward.pid.kp_accel_scale, PidScale::new(1.0));
    assert_scale(forward.pid.kp2_accel_scale, PidScale::new(1.0));

    assert_scale(reverse.pid.kp_brake_scale, PidScale::new(1.0));
    assert_scale(reverse.pid.kp2_brake_scale, PidScale::new(1.0));
    assert_scale(reverse.pid.kp_accel_scale, PidScale::new(1.0 + alpha(1.0)));
    assert_scale(
        reverse.pid.kp2_accel_scale,
        PidScale::new(1.0 + 2.0 * alpha(1.0)),
    );
}

#[test]
fn balance_loop_unit_persists_pid_integral_across_ticks_like_float_out_boy_pid() {
    let config = LoopConfig {
        ki: IntegralCurrentGain::new(1.0),
        ki_limit: motor_current_limit(Current::from_amps(100.0)),
        ..base_config()
    };
    let input = LoopInput {
        setpoint: Angle::from_degrees(1.0),
        ..base_input()
    };

    let first = advance_loop(config, input, base_state());
    let second = advance_loop(config, input, first.state);

    assert_compat_torque(
        second.state.pid.integral_torque,
        motor_current(Current::from_amps(14.4)),
    );
}

#[test]
fn pid_torque_converts_to_current_with_the_firmware_motor_constant() {
    let config = LoopConfig {
        kp: AngleCurrentGain::new(1.0),
        ..base_config()
    };
    let compatibility = advance_loop(
        config,
        LoopInput {
            setpoint: Angle::from_degrees(1.0),
            ..base_input()
        },
        base_state(),
    );
    let configured = advance_loop(
        config,
        LoopInput {
            setpoint: Angle::from_degrees(1.0),
            motor_torque_constant: low_torque_constant(),
            ..base_input()
        },
        base_state(),
    );

    let compatibility_amps = compatibility.requested_current.current().as_amps();
    let configured_amps = configured.requested_current.current().as_amps();
    assert_f32_eq!(compatibility_amps, alpha(25.0));
    assert_f32_eq!(
        configured_amps / compatibility_amps,
        REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp()
            / low_torque_constant().as_newton_meters_per_amp()
    );
}

#[test]
fn pid_integral_stays_in_torque_when_the_output_motor_constant_changes() {
    let config = LoopConfig {
        ki: IntegralCurrentGain::new(1.0),
        ..base_config()
    };
    let compatibility = advance_loop(
        config,
        LoopInput {
            setpoint: Angle::from_degrees(1.0),
            ..base_input()
        },
        base_state(),
    );
    let configured = advance_loop(
        config,
        LoopInput {
            setpoint: Angle::from_degrees(1.0),
            motor_torque_constant: low_torque_constant(),
            ..base_input()
        },
        base_state(),
    );

    assert_eq!(
        compatibility.state.pid.integral_torque,
        configured.state.pid.integral_torque
    );
    assert!(
        configured.requested_current.current().as_amps()
            > compatibility.requested_current.current().as_amps()
    );
}

#[test]
fn firmware_current_limit_still_clamps_after_torque_conversion() {
    let output = advance_loop(
        LoopConfig {
            kp: AngleCurrentGain::new(100.0),
            ..base_config()
        },
        LoopInput {
            setpoint: Angle::from_degrees(10.0),
            motor_current_limits: motor_current_limits(
                Current::from_amps(3.0),
                Current::from_amps(100.0),
            ),
            motor_torque_constant: low_torque_constant(),
            ..base_input()
        },
        base_state(),
    );

    assert_current(
        output.requested_current,
        motor_current(Current::from_amps(3.0 * alpha(25.0))),
    );
}

#[test]
fn balance_loop_preserves_multisample_pid_trajectory() {
    let config = LoopConfig {
        kp: AngleCurrentGain::new(1.25),
        kp2: RateCurrentGain::new(0.35),
        ki: IntegralCurrentGain::new(0.075),
        kp_brake: PidScale::new(1.8),
        kp2_brake: PidScale::new(0.65),
        ki_limit: motor_current_limit(Current::from_amps(50.0)),
        ..base_config()
    };
    let inputs = [
        LoopInput {
            setpoint: Angle::from_degrees(4.25),
            balance_pitch: Angle::from_degrees(1.5),
            pitch_rate: pitch_rate(
                Angle::from_radians(0.3),
                AngularVelocity::from_degrees_per_second(12.5),
                AngularVelocity::from_degrees_per_second(-4.0),
            ),
            motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(1_200.0)),
            ..base_input()
        },
        LoopInput {
            setpoint: Angle::from_degrees(-2.0),
            balance_pitch: Angle::from_degrees(0.75),
            pitch_rate: pitch_rate(
                Angle::from_radians(-0.4),
                AngularVelocity::from_degrees_per_second(-6.0),
                AngularVelocity::from_degrees_per_second(8.0),
            ),
            motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(-1_500.0)),
            ..base_input()
        },
        LoopInput {
            setpoint: Angle::from_degrees(1.0),
            balance_pitch: Angle::from_degrees(-0.25),
            pitch_rate: pitch_rate(
                Angle::from_radians(0.7),
                AngularVelocity::from_degrees_per_second(3.0),
                AngularVelocity::from_degrees_per_second(9.0),
            ),
            motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(250.0)),
            ..base_input()
        },
    ];
    let mut state = base_state();
    let actual = inputs.map(|input| {
        let output = advance_loop(config, input, state);
        state = output.state;
        [
            output.requested_current.current().as_amps(),
            REFLOAT_COMPAT_TORQUE_CONSTANT
                .current_from_torque(state.pid.integral_torque)
                .as_amps(),
            state.pid.kp_brake_scale.value(),
            state.pid.kp2_brake_scale.value(),
            state.pid.kp_accel_scale.value(),
            state.pid.kp2_accel_scale.value(),
        ]
    });

    assert_eq!(
        actual.map(|sample| sample.map(f32::to_bits)),
        [
            [
                1_057_393_222,
                1_069_421_691,
                1_065_761_627,
                1_064_995_857,
                1_065_353_216,
                1_065_353_216,
            ],
            [
                993_932_288,
                0,
                1_065_736_772,
                1_065_017_605,
                1_065_761_627,
                1_064_995_857,
            ],
            [
                1_032_880_664,
                1_059_900_620,
                1_065_713_430,
                1_065_038_030,
                1_065_736_772,
                1_065_017_605,
            ],
        ],
    );
}

#[test]
fn balance_loop_unit_zero_ki_limit_keeps_integrating_like_float_out_boy_pid() {
    let config = LoopConfig {
        ki: IntegralCurrentGain::new(1.0),
        ki_limit: motor_current_limit(Current::ZERO),
        ..base_config()
    };
    let positive = LoopInput {
        setpoint: Angle::from_degrees(2.0),
        ..base_input()
    };
    let negative = LoopInput {
        setpoint: Angle::from_degrees(-3.0),
        ..base_input()
    };

    let first = advance_loop(config, positive, base_state());
    let second = advance_loop(config, positive, first.state);
    let reversed = advance_loop(config, negative, second.state);

    assert_compat_torque(
        first.state.pid.integral_torque,
        motor_current(Current::from_amps(14.4)),
    );
    assert_compat_torque(
        second.state.pid.integral_torque,
        motor_current(Current::from_amps(28.8)),
    );
    assert_compat_torque(
        reversed.state.pid.integral_torque,
        motor_current(Current::from_amps(7.2)),
    );
}

#[test]
fn balance_loop_unit_limits_normal_current_like_float_out_boy_main_loop() {
    let config = LoopConfig {
        kp: AngleCurrentGain::new(10.0),
        ..base_config()
    };
    let cases = [
        (
            motor_current(Current::from_amps(1.0)),
            Angle::from_degrees(10.0),
            motor_current(Current::from_amps(3.0)),
            motor_current(Current::from_amps(3.0 * alpha(25.0))),
        ),
        (
            motor_current(Current::from_amps(-1.0)),
            Angle::from_degrees(-10.0),
            motor_current(Current::from_amps(2.0)),
            motor_current(Current::from_amps(-2.0 * alpha(25.0))),
        ),
    ];

    for (measured_current, board_setpoint, current_limit, expected_current) in cases {
        let output = advance_loop(
            config,
            LoopInput {
                setpoint: board_setpoint,
                motor_current: measured_current,
                motor_current_limits: motor_current_limits(
                    Current::from_amps(3.0),
                    current_limit.current(),
                ),
                ..base_input()
            },
            base_state(),
        );

        // Upstream `pid_update` computes P/I at
        // `third_party/float-out-boy/src/pid.c:40-46`; RUNNING selects max
        // or min current limit at `third_party/float-out-boy/src/main.c:932-942`
        // and smooths at `third_party/float-out-boy/src/main.c:949-954`.
        assert_current(output.state.balance_current, expected_current);
    }
}

#[test]
fn balance_loop_unit_treats_motor_current_min_as_magnitude_like_float_out_boy_main_loop() {
    let output = advance_loop(
        LoopConfig {
            kp: AngleCurrentGain::new(10.0),
            ..base_config()
        },
        LoopInput {
            setpoint: Angle::from_degrees(-10.0),
            motor_current: motor_current(Current::from_amps(-1.0)),
            motor_current_limits: motor_current_limits(
                Current::from_amps(100.0),
                Current::from_amps(-2.0),
            ),
            ..base_input()
        },
        base_state(),
    );

    // Upstream treats `current_limit` as a positive scalar before clamping
    // `new_current` at `third_party/float-out-boy/src/main.c:932-942`, even
    // though VESC stores braking current as a negative config value.
    assert_current(
        output.requested_current,
        motor_current(Current::from_amps(-2.0 * alpha(25.0))),
    );
}

#[test]
fn balance_loop_unit_clamps_to_a_zero_firmware_current_limit() {
    let output = advance_loop(
        LoopConfig {
            kp: AngleCurrentGain::new(10.0),
            ..base_config()
        },
        LoopInput {
            setpoint: Angle::from_degrees(10.0),
            motor_current_limits: motor_current_limits(Current::ZERO, Current::from_amps(100.0)),
            ..base_input()
        },
        base_state(),
    );

    assert_eq!(output.requested_current.current(), Current::ZERO);
}

#[test]
fn balance_loop_unit_positive_pitch_rate_commands_negative_damping_current() {
    let output = advance_loop(
        LoopConfig {
            kp2: RateCurrentGain::new(2.0),
            ..base_config()
        },
        LoopInput {
            pitch_rate: AngularVelocity::from_degrees_per_second(10.0),
            ..base_input()
        },
        base_state(),
    );

    // Upstream computes `rate_p = -imu->pitch_rate * kp2` at
    // `third_party/float-out-boy/src/pid.c:66-72`; RUNNING smooths the requested
    // current at `third_party/float-out-boy/src/main.c:949-954`.
    assert_current(
        output.requested_current,
        motor_current(Current::from_amps(-20.0 * alpha(25.0))),
    );
}

#[test]
fn balance_loop_unit_negative_pitch_rate_commands_positive_damping_current() {
    let output = advance_loop(
        LoopConfig {
            kp2: RateCurrentGain::new(2.0),
            ..base_config()
        },
        LoopInput {
            pitch_rate: AngularVelocity::from_degrees_per_second(-10.0),
            ..base_input()
        },
        base_state(),
    );

    // Upstream computes `rate_p = -imu->pitch_rate * kp2` at
    // `third_party/float-out-boy/src/pid.c:66-72`; RUNNING smooths the requested
    // current at `third_party/float-out-boy/src/main.c:949-954`.
    assert_current(
        output.requested_current,
        motor_current(Current::from_amps(20.0 * alpha(25.0))),
    );
}

#[test]
fn balance_loop_unit_filters_booster_and_softstart_like_float_out_boy_main_loop() {
    let output = advance_loop(
        LoopConfig {
            booster_angle: Angle::from_degrees(1.0),
            booster_ramp: Angle::from_degrees(1.0),
            booster_current: motor_current(Current::from_amps(20.0)),
            brkbooster_angle: Angle::from_degrees(1.0),
            brkbooster_ramp: Angle::from_degrees(1.0),
            brkbooster_current: motor_current(Current::from_amps(20.0)),
            ..base_config()
        },
        LoopInput {
            setpoint: Angle::from_degrees(3.0),
            motor_current: motor_current(Current::from_amps(1.0)),
            motor_current_limits: motor_current_limits(
                Current::from_amps(3.0),
                Current::from_amps(2.0),
            ),
            ..base_input()
        },
        LoopState {
            softstart_pid_limit: motor_current(Current::from_amps(0.0)),
            ..base_state()
        },
    );

    // Upstream `booster_update` ramps/filter current at
    // `third_party/float-out-boy/src/booster.c:63-75`; RUNNING soft-start clamps
    // pitch-based current and increments the limit at
    // `third_party/float-out-boy/src/main.c:924-930`.
    assert_compat_torque(
        output.state.booster_torque,
        motor_current(Current::from_amps(20.0 * alpha(1.0))),
    );
    assert_current(
        output.state.balance_current,
        motor_current(Current::from_amps(0.0)),
    );
    assert_current(
        output.requested_current,
        motor_current(Current::from_amps(0.0)),
    );
    assert_current(
        output.state.softstart_pid_limit,
        motor_current(Current::from_amps(1.0)),
    );
}

#[test]
fn balance_loop_unit_booster_proportional_subtracts_raw_pitch_like_float_out_boy_main_loop() {
    let output = advance_loop(
        LoopConfig {
            booster_angle: Angle::ZERO,
            booster_ramp: Angle::from_degrees(1.0),
            booster_current: motor_current(Current::from_amps(20.0)),
            ..base_config()
        },
        LoopInput {
            setpoint: Angle::from_degrees(5.0),
            brake_tilt_setpoint: Angle::from_degrees(2.0),
            raw_pitch: Angle::from_degrees(3.0),
            ..base_input()
        },
        base_state(),
    );

    // Upstream subtracts brake tilt and raw pitch from booster proportional before
    // `booster_update` at `third_party/float-out-boy/src/main.c:921-922`.
    assert_compat_torque(
        output.state.booster_torque,
        motor_current(Current::from_amps(0.0)),
    );
}

#[test]
fn balance_loop_unit_booster_subtracts_brake_tilt_like_float_out_boy_main_loop() {
    let output = advance_loop(
        LoopConfig {
            booster_angle: Angle::from_degrees(0.0),
            booster_ramp: Angle::from_degrees(1.0),
            booster_current: motor_current(Current::from_amps(20.0)),
            brkbooster_angle: Angle::from_degrees(0.0),
            brkbooster_ramp: Angle::from_degrees(1.0),
            brkbooster_current: motor_current(Current::from_amps(20.0)),
            ..base_config()
        },
        LoopInput {
            setpoint: Angle::from_degrees(5.0),
            brake_tilt_setpoint: Angle::from_degrees(5.0),
            motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(1000.0)),
            motor_current: motor_current(Current::from_amps(1.0)),
            ..base_input()
        },
        base_state(),
    );

    // Upstream subtracts brake tilt from booster proportional before
    // `booster_update` at `third_party/float-out-boy/src/main.c:921-922`.
    assert_compat_torque(
        output.state.booster_torque,
        motor_current(Current::from_amps(0.0)),
    );
    assert_current(
        output.requested_current,
        motor_current(Current::from_amps(0.0)),
    );
}

#[test]
fn booster_profile_deadbands_ramps_and_saturates_like_float_out_boy_booster() {
    let config = LoopConfig {
        booster_current: motor_current(Current::from_amps(20.0)),
        booster_angle: Angle::from_degrees(1.0),
        booster_ramp: Angle::from_degrees(2.0),
        ..base_config()
    };
    let target = |angle| {
        Branch::Accel.target_torque(
            &config,
            electrical_speed(Rpm::ZERO),
            Angle::from_degrees(angle),
        )
    };

    assert_compat_torque(target(0.5), motor_current(Current::from_amps(0.0)));
    assert_compat_torque(target(2.0), motor_current(Current::from_amps(10.0)));
    assert_compat_torque(target(-2.0), motor_current(Current::from_amps(-10.0)));
    assert_compat_torque(target(4.0), motor_current(Current::from_amps(20.0)));
}

#[test]
fn balance_loop_preserves_multisample_booster_trajectory() {
    let config = LoopConfig {
        booster_angle: Angle::from_degrees(2.0),
        booster_ramp: Angle::from_degrees(4.0),
        booster_current: motor_current(Current::from_amps(20.0)),
        brkbooster_angle: Angle::from_degrees(3.0),
        brkbooster_ramp: Angle::from_degrees(5.0),
        brkbooster_current: motor_current(Current::from_amps(15.0)),
        ..base_config()
    };
    let inputs = [
        LoopInput {
            setpoint: Angle::from_degrees(3.0),
            motor_current: motor_current(Current::from_amps(1.0)),
            ..base_input()
        },
        LoopInput {
            setpoint: Angle::from_degrees(5.0),
            motor_current: motor_current(Current::from_amps(1.0)),
            motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(8_000.0)),
            ..base_input()
        },
        LoopInput {
            setpoint: Angle::from_degrees(-5.0),
            motor_current: motor_current(Current::from_amps(-1.0)),
            motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(8_000.0)),
            ..base_input()
        },
        LoopInput {
            setpoint: Angle::from_degrees(-10.0),
            motor_current: motor_current(Current::from_amps(-1.0)),
            motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(15_000.0)),
            ..base_input()
        },
    ];
    let mut state = base_state();
    let actual = inputs.map(|input| {
        let output = advance_loop(config, input, state);
        state = output.state;
        REFLOAT_COMPAT_TORQUE_CONSTANT
            .current_from_torque(state.booster_torque)
            .as_amps()
            .to_bits()
    });

    assert_eq!(
        actual,
        [1_050_397_660, 1_068_721_242, 1_061_469_059, 3_213_709_451]
    );
}

#[test]
fn balance_loop_unit_pitch_rate_projects_pitch_and_yaw_through_roll() {
    let flat = pitch_rate(
        Angle::from_radians(0.0),
        AngularVelocity::from_degrees_per_second(12.0),
        AngularVelocity::from_degrees_per_second(100.0),
    );
    let banked = pitch_rate(
        Angle::from_degrees(30.0),
        AngularVelocity::from_degrees_per_second(12.0),
        AngularVelocity::from_degrees_per_second(20.0),
    );
    let sin30 = 30.0_f32.to_radians().sin();
    let cos30 = 30.0_f32.to_radians().cos();

    // Upstream mixes roll, gyro Y, and gyro Z at `third_party/float-out-boy/src/imu.c:46-51`.
    assert_f32_eq!(flat.as_degrees_per_second(), 12.0);
    assert!(
        (banked.as_degrees_per_second() - (12.0 * cos30 * cos30 + 20.0 * sin30 * cos30)).abs()
            < 1e-4
    );
}

#[test]
fn balance_loop_returns_clamped_pre_ema_target_and_preserves_nan() {
    let seeded_state = LoopState {
        balance_current: motor_current(Current::from_amps(10.0)),
        ..base_state()
    };
    let clamped = seeded_state.advance_balance_loop_elapsed(
        LoopConfig {
            kp: AngleCurrentGain::new(10.0),
            ..base_config()
        },
        LoopInput {
            setpoint: Angle::from_degrees(5.0),
            motor_current_limits: motor_current_limits(
                Current::from_amps(12.0),
                Current::from_amps(4.0),
            ),
            ..base_input()
        },
        base_elapsed(),
    );
    assert_current(
        clamped.target_current,
        motor_current(Current::from_amps(12.0)),
    );
    assert_current(
        clamped.state.balance_current,
        motor_current(Current::from_amps(10.0)),
    );

    let nan_output = seeded_state.advance_balance_loop_elapsed(
        LoopConfig {
            kp: AngleCurrentGain::new(1.0),
            ..base_config()
        },
        LoopInput {
            setpoint: Angle::from_degrees(f32::NAN),
            ..base_input()
        },
        base_elapsed(),
    );
    assert!(nan_output.target_current.current().as_amps().is_nan());
}

#[test]
fn refloat_pid_and_booster_traces() {
    let config = LoopConfig {
        kp: AngleCurrentGain::new(1.25),
        kp2: RateCurrentGain::new(0.35),
        ki: IntegralCurrentGain::new(0.05),
        ki_limit: motor_current_limit(Current::from_amps(12.0)),
        kp_brake: PidScale::new(1.8),
        kp2_brake: PidScale::new(0.65),
        booster_angle: Angle::from_degrees(4.0),
        booster_ramp: Angle::from_degrees(3.0),
        booster_current: motor_current(Current::from_amps(12.0)),
        brkbooster_angle: Angle::from_degrees(5.0),
        brkbooster_ramp: Angle::from_degrees(2.0),
        brkbooster_current: motor_current(Current::from_amps(8.0)),
    };
    let mut state = base_state();
    let mut previous = None;
    for p in crate::refloat::phases() {
        if previous.replace(p.hz.to_bits()) != Some(p.hz.to_bits()) {
            state = base_state();
        }
        let input = LoopInput {
            motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(p.rpm)),
            motor_current: motor_current(Current::from_amps(p.amps)),
            balance_pitch: Angle::from_degrees(p.pitch),
            raw_pitch: Angle::from_degrees(p.pitch),
            pitch_rate: AngularVelocity::from_degrees_per_second(p.rate),
            ..base_input()
        };
        let dt = VescSeconds::from_seconds(p.hz.recip());
        let alpha = crate::balance::ema_alpha(1.0, dt);
        for tick in 1..=p.ticks {
            let (torques, next) = state.update_pid(&config, &input, dt, alpha);
            state = next;
            state.booster_torque =
                input.filtered_booster_torque(&config, state.booster_torque, alpha);
            if tick == p.ticks {
                p.check(
                    ["P", "I", "rate P", "booster"],
                    [
                        torques.angle_proportional,
                        torques.integral,
                        torques.rate_damping,
                        state.booster_torque,
                    ]
                    .map(MotorTorque::as_newton_meters),
                    p.pid,
                );
            }
        }
    }
}

#[test]
fn refloat_brake_scaling_starts_outside_the_deadband_on_the_current_sample() {
    for rpm in -510_i16..=510 {
        for direction in [-1.0, 1.0] {
            for gain in [0.5, 1.0, 1.8] {
                let config = LoopConfig {
                    kp: AngleCurrentGain::new(1.0),
                    kp2: RateCurrentGain::new(1.0),
                    kp_brake: PidScale::new(gain),
                    kp2_brake: PidScale::new(gain),
                    ..base_config()
                };
                let input = LoopInput {
                    motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(f32::from(rpm))),
                    setpoint: Angle::from_degrees(direction),
                    pitch_rate: AngularVelocity::from_degrees_per_second(-direction),
                    ..base_input()
                };
                let target = base_state()
                    .advance_balance_loop_elapsed(config, input, base_elapsed())
                    .target_current;
                let scale = if f32::from(rpm) * direction < -500.0 {
                    1.0 + alpha(1.0) * (gain - 1.0)
                } else {
                    1.0
                };
                assert_f32_eq!(target.current().as_amps(), 2.0 * direction * scale);
            }
        }
    }
}

#[test]
fn reset_runtime_zeroes_all_reengage_state_from_arbitrary_values() {
    for amps in [-80.0_f32, -12.5, 0.0, 25.0, 90.0] {
        for torque in [-40.0_f32, 0.0, 35.0] {
            for softstart in [0.0_f32, 10.0, 120.0] {
                let mut state = LoopState {
                    balance_current: motor_current(Current::from_amps(amps)),
                    booster_torque: MotorTorque::from_newton_meters(torque),
                    softstart_pid_limit: motor_current(Current::from_amps(softstart)),
                    ..base_state()
                };
                let _ = state.advance_balance_loop_elapsed(
                    LoopConfig {
                        kp: AngleCurrentGain::new(10.0),
                        ki: IntegralCurrentGain::new(5.0),
                        kp_brake: PidScale::new(1.5),
                        ..base_config()
                    },
                    LoopInput {
                        setpoint: Angle::from_degrees(8.0),
                        motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(-1500.0)),
                        ..base_input()
                    },
                    base_elapsed(),
                );

                state.reset_runtime();

                assert!(state.balance_current.current().is_zero());
                assert_f32_eq!(state.booster_torque.as_newton_meters(), 0.0);
                assert!(state.softstart_pid_limit.current().is_zero());
                assert_f32_eq!(state.pid.integral_torque.as_newton_meters(), 0.0);
            }
        }
    }
}
