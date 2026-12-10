use super::super::{
    loop_io::{LoopConfig, LoopInput, LoopState, PidState},
    pid::pitch_rate,
};
use super::TrailBalanceStepInput;
use crate::motor_torque::{
    MotorTorque, MotorTorqueConstant, REFLOAT_COMPAT_TORQUE_CONSTANT,
    motor_torque_constant_from_firmware_config,
};
use crate::protocol::{FloatOutBoyDarkRideState, FloatOutBoyMode};
use crate::trail::{
    Acceleration, AllocatorOutput, BoardSpeed, FeedforwardPermission, GainScheduleOutput,
    HardwareHeadroomInput, RideCurrent, TrailConfigV1, TrailCurrentAllocator,
    precompute_motor_bounds,
};
use vescpkg_rs::prelude::{Angle, AngularVelocity, Current, Rpm, VescSeconds};
use vescpkg_rs::{
    AngleCurrentGain, ElectricalSpeed, IntegralCurrentGain, MotorCurrent, MotorCurrentLimit,
    PidScale, RateCurrentGain,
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
    }
}

fn base_input() -> LoopInput {
    LoopInput {
        setpoint: Angle::from_degrees(0.0),
        balance_pitch: Angle::from_degrees(0.0),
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
        pid: PidState::default(),
        softstart_pid_limit: motor_current(Current::from_amps(100.0)),
    }
}

fn assert_current(actual: MotorCurrent, expected: MotorCurrent) {
    assert!((actual.current().as_amps() - expected.current().as_amps()).abs() < 0.0001);
}

fn low_torque_constant() -> MotorTorqueConstant {
    motor_torque_constant_from_firmware_config(
        vescpkg_rs::FluxLinkage::from_webers(0.004),
        vescpkg_rs::MotorPoleCount::try_new(14).ok(),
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
    allocator: TrailCurrentAllocator,
    requested_current: MotorCurrent,
    i_fb_granted: RideCurrent,
}

fn pure_pid_trail_config() -> TrailConfigV1 {
    TrailConfigV1 {
        anti_windup_gain: 0.0,
        ..TrailConfigV1::FAIL_CLOSED
    }
}

fn advance_loop_with_alloc(
    config: LoopConfig,
    input: LoopInput,
    mut state: LoopState,
    mut allocator: TrailCurrentAllocator,
    elapsed: VescSeconds,
) -> SmoothedLoopOutput {
    let trail_config = pure_pid_trail_config();
    let hw = HardwareHeadroomInput {
        motor_current_limits: input.motor_current_limits,
        electrical_speed: input.motor_erpm,
        v_bus: vescpkg_rs::InputVoltage::ZERO,
        ..HardwareHeadroomInput::default()
    };
    let bounds = precompute_motor_bounds(&trail_config, &hw, BoardSpeed::ZERO, input.mode);
    let mut out_alloc = AllocatorOutput::default();
    let (requested_current, i_fb_granted) = state.advance_balance_loop_in_place_with_trail(
        &config,
        &input,
        &TrailBalanceStepInput {
            elapsed,
            darkride: FloatOutBoyDarkRideState::Upright,
            traction_control: false,
            ff_permitted_gate: FeedforwardPermission::Suppressed,
            trail_config: &trail_config,
            gains: GainScheduleOutput::default(),
            observer_valid: false,
            v_board: BoardSpeed::ZERO,
            r_slow: Acceleration::ZERO,
            r_transient: Acceleration::ZERO,
            s_v: 0.0,
            confidence: 0.0,
            propulsion_gain: None,
            ff_derate: 0.0,
            bounds: &bounds,
        },
        &mut allocator,
        &mut out_alloc,
    );
    SmoothedLoopOutput {
        state,
        allocator,
        requested_current,
        i_fb_granted,
    }
}

fn advance_loop(config: LoopConfig, input: LoopInput, state: LoopState) -> SmoothedLoopOutput {
    advance_loop_with_alloc(
        config,
        input,
        state,
        TrailCurrentAllocator::new(),
        base_elapsed(),
    )
}

fn base_elapsed() -> VescSeconds {
    VescSeconds::from_seconds(0.01)
}

fn alpha(cutoff_hertz: f32) -> f32 {
    super::super::ema_alpha(cutoff_hertz, base_elapsed())
}

fn trail_alpha(cutoff_hertz: f32, elapsed: VescSeconds) -> f32 {
    1.0 - vescpkg_rs::exp(-elapsed.as_seconds() * core::f32::consts::TAU * cutoff_hertz)
}

#[test]
fn balance_loop_softstart_uses_measured_elapsed_time() {
    let state = LoopState {
        softstart_pid_limit: motor_current(Current::ZERO),
        ..base_state()
    };

    let output = advance_loop_with_alloc(
        base_config(),
        base_input(),
        state,
        TrailCurrentAllocator::new(),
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
        motor_current_limits: motor_current_limits(
            Current::from_amps(1_000.0),
            Current::from_amps(1_000.0),
        ),
        ..base_input()
    };
    let mut fast = LoopState {
        softstart_pid_limit: motor_current(Current::from_amps(1_000.0)),
        ..base_state()
    };
    let mut fast_alloc = TrailCurrentAllocator::new();
    let mut slow = LoopState {
        softstart_pid_limit: motor_current(Current::from_amps(1_000.0)),
        ..base_state()
    };
    let mut slow_alloc = TrailCurrentAllocator::new();

    for _ in 0..100 {
        let step = advance_loop_with_alloc(
            config,
            input,
            fast,
            fast_alloc,
            VescSeconds::from_seconds(0.01),
        );
        fast = step.state;
        fast_alloc = step.allocator;
    }
    for _ in 0..50 {
        let step = advance_loop_with_alloc(
            config,
            input,
            slow,
            slow_alloc,
            VescSeconds::from_seconds(0.02),
        );
        slow = step.state;
        slow_alloc = step.allocator;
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
    let second =
        advance_loop_with_alloc(config, input, first.state, first.allocator, base_elapsed());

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
            motor_current_limits: motor_current_limits(
                Current::from_amps(200.0),
                Current::from_amps(200.0),
            ),
            motor_torque_constant: low_torque_constant(),
            ..base_input()
        },
        base_state(),
    );

    let compatibility_amps = compatibility.requested_current.current().as_amps();
    let configured_amps = configured.requested_current.current().as_amps();
    assert_f32_eq!(compatibility_amps, trail_alpha(25.0, base_elapsed()));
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
            motor_current_limits: motor_current_limits(
                Current::from_amps(200.0),
                Current::from_amps(200.0),
            ),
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
        motor_current(Current::from_amps(3.0 * trail_alpha(25.0, base_elapsed()))),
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
    let mut alloc = TrailCurrentAllocator::new();
    let mut ema_a = 0.0_f32;
    let alpha_25hz = trail_alpha(25.0, base_elapsed());
    let actual = inputs.map(|input| {
        let output = advance_loop_with_alloc(config, input, state, alloc, base_elapsed());
        state = output.state;
        alloc = output.allocator;
        ema_a += alpha_25hz * (output.i_fb_granted.as_amps() - ema_a);
        assert_current(
            output.requested_current,
            motor_current(Current::from_amps(ema_a)),
        );
        [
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
                1_069_421_691,
                1_065_761_627,
                1_064_995_857,
                1_065_353_216,
                1_065_353_216,
            ],
            [
                0,
                1_065_736_772,
                1_065_017_605,
                1_065_761_627,
                1_064_995_857,
            ],
            [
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
    let second = advance_loop_with_alloc(
        config,
        positive,
        first.state,
        first.allocator,
        base_elapsed(),
    );
    let reversed = advance_loop_with_alloc(
        config,
        negative,
        second.state,
        second.allocator,
        base_elapsed(),
    );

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
            motor_current(Current::from_amps(3.0 * trail_alpha(25.0, base_elapsed()))),
        ),
        (
            motor_current(Current::from_amps(-1.0)),
            Angle::from_degrees(-10.0),
            motor_current(Current::from_amps(2.0)),
            motor_current(Current::from_amps(-2.0 * trail_alpha(25.0, base_elapsed()))),
        ),
    ];

    for (measured_current, board_setpoint, current_limit, expected_current) in cases {
        let erpm = if board_setpoint.as_degrees() < 0.0 {
            1_000.0
        } else {
            0.0
        };
        let output = advance_loop(
            config,
            LoopInput {
                setpoint: board_setpoint,
                motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(erpm)),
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
            motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(1_000.0)),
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
        motor_current(Current::from_amps(-2.0 * trail_alpha(25.0, base_elapsed()))),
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
        motor_current(Current::from_amps(
            -20.0 * trail_alpha(25.0, base_elapsed()),
        )),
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
        motor_current(Current::from_amps(20.0 * trail_alpha(25.0, base_elapsed()))),
    );
}

#[test]
fn balance_loop_softstart_clamps_rate_damping_and_ramps_limit() {
    let output = advance_loop(
        LoopConfig {
            kp2: RateCurrentGain::new(1.0),
            ..base_config()
        },
        LoopInput {
            pitch_rate: AngularVelocity::from_degrees_per_second(-10.0),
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
fn balance_loop_clamps_to_limits_and_zeros_non_finite() {
    let seeded_state = LoopState {
        balance_current: motor_current(Current::from_amps(10.0)),
        ..base_state()
    };
    let clamped = advance_loop(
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
        seeded_state,
    );
    assert_f32_eq!(clamped.i_fb_granted.as_amps(), 12.0);
    assert_current(
        clamped.requested_current,
        motor_current(Current::from_amps(12.0 * trail_alpha(25.0, base_elapsed()))),
    );

    let nan_output = advance_loop(
        LoopConfig {
            kp: AngleCurrentGain::new(1.0),
            ..base_config()
        },
        LoopInput {
            setpoint: Angle::from_degrees(f32::NAN),
            ..base_input()
        },
        seeded_state,
    );
    assert_f32_eq!(nan_output.requested_current.current().as_amps(), 0.0);
}

#[test]
fn pid_brake_scales_apply_same_tick_use_strict_500_erpm_and_reset_clears_loop_state() {
    let mut state = base_state();
    state.balance_current = motor_current(Current::from_amps(12.0));
    state.reset_pid();
    assert_current(state.balance_current, motor_current(Current::ZERO));

    let config = LoopConfig {
        kp: AngleCurrentGain::new(2.0),
        kp_brake: PidScale::new(2.0),
        kp2_brake: PidScale::new(3.0),
        ..base_config()
    };
    let at_500 = state.with_updated_pid_state(
        &config,
        electrical_speed(Rpm::from_revolutions_per_minute(500.0)),
        MotorTorque::ZERO,
        alpha(1.0),
    );
    assert_scale(at_500.pid.kp_brake_scale, PidScale::new(1.0));
    let above_500 = advance_loop(
        config,
        LoopInput {
            balance_pitch: Angle::from_degrees(1.0),
            motor_erpm: electrical_speed(Rpm::from_revolutions_per_minute(1_000.0)),
            ..base_input()
        },
        state,
    );
    // Error is -1 deg while erpm > 500 -> brake scale updates first and scales p immediately.
    let expected_scale = 1.0 + alpha(1.0);
    assert!((above_500.i_fb_granted.as_amps() - (-2.0 * expected_scale)).abs() < 1e-5);
}
