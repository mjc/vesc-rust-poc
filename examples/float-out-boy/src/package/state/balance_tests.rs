use super::super::test_support::{
    balance_filter_with_pitch, edit_config, imu_angular_rate, imu_pitch_rate, imu_roll_rate,
    imu_yaw_rate, sample_all_data_payloads_with_ride_state,
    tick_float_out_boy_state_and_handle_packet,
};
use super::FloatOutBoyPackageState;
use crate::motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyFootpadSample,
    FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRealtimeMotorCurrents,
    FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyWheelSlipState,
};
use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;

fn ema_alpha(cutoff_hertz: f32, sample_rate: SampleRate) -> f32 {
    let omega = (2.0 * core::f32::consts::PI * cutoff_hertz / sample_rate.as_hertz()).min(0.5);
    omega - 0.5 * omega * omega
}

fn configured_sample_rate(_state: &FloatOutBoyPackageState) -> SampleRate {
    crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE
}

fn integral_current_amps(state: &FloatOutBoyPackageState) -> f32 {
    REFLOAT_COMPAT_TORQUE_CONSTANT
        .current_from_torque(state.balance_loop.pid.integral_torque)
        .as_amps()
}

fn torque_output_scale(state: &FloatOutBoyPackageState) -> f32 {
    REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp()
        / state.motor_torque_constant().as_newton_meters_per_amp()
}

#[test]
fn app_data_running_uses_balance_filter_pitch_like_float_out_boy_pid() {
    let lifecycle = TimestampTicks::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_radians(0.0),
        AngleRadians::from_radians(0.0),
        AngleRadians::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let bindings = telemetry.motor();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let setpoint = AngleDegrees::from_degrees(0.0);
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
    );
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(0.0)))
            .with_balance_pitch(AngleRadians::from_radians(0.0))
            .with_setpoints(setpoints)
            .with_booster_torque(MotorTorque::ZERO),
    );
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(10.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
            vescpkg_rs::RateCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            vescpkg_rs::IntegralCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_BRAKE_FIELD,
            vescpkg_rs::PidScale::new(1.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_ANGLE_FIELD,
            AngleDegrees::from_degrees(100.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_CURRENT_FIELD,
            MotorCurrent::new(Current::ZERO)
        ));
    });
    state.set_balance_filter_for_test(balance_filter_with_pitch(AngleRadians::from_degrees(5.0)));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        telemetry.telemetry(),
        imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    assert!(state.apply_requested_motor_current(bindings));

    // C refreshes `imu.balance_pitch` from `balance_filter_get_pitch` at
    // `third_party/float-out-boy/src/imu.c:35-41` before `pid_update` computes
    // `setpoint - imu->balance_pitch` at `third_party/float-out-boy/src/pid.c:40`.
    let expected = expected_smoothed_current(&state, -5.0);
    assert!((telemetry.commanded_current().current().as_amps() - expected).abs() < 0.0001);
    assert!(
        (state.all_data_payloads().balance_pitch().as_radians() * 180.0 / core::f32::consts::PI
            - 5.0)
            .abs()
            < 0.0001
    );
}

#[test]
fn app_data_running_accumulates_angle_i_balance_current_like_float_out_boy_pid() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_radians(0.0),
        AngleRadians::from_radians(0.0),
        AngleRadians::from_radians(0.0),
    );
    let bindings = telemetry.motor();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let setpoint = AngleDegrees::from_degrees(1.0);
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
    );
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(0.0)))
            .with_balance_pitch(AngleRadians::from_radians(0.0))
            .with_setpoints(setpoints)
            .with_booster_torque(MotorTorque::ZERO),
    );
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            AngleCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
            RateCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            IntegralCurrentGain::new(0.1)
        ));
    });
    assert!(tick_realtime_data(&mut state, &telemetry, 0));
    assert!(state.apply_requested_motor_current(bindings));
    let first_payloads = state.all_data_payloads();
    let first_error = first_payloads.setpoints().board().as_degrees()
        - first_payloads.balance_pitch().as_degrees();
    let sample_rate = configured_sample_rate(&state);
    let integral_step = 720.0 / sample_rate.as_hertz();
    let output_alpha = ema_alpha(25.0, sample_rate);
    let first_integral = integral_current_amps(&state);
    assert!(
        (first_integral - first_error * 0.1 * integral_step).abs() < 0.0001,
        "{first_integral} != {}",
        first_error * 0.1 * integral_step
    );
    let first_current = telemetry.commanded_current().current().as_amps();
    assert_f32_eq!(
        first_current,
        first_integral * torque_output_scale(&state) * output_alpha
    );
    assert!(tick_realtime_data(&mut state, &telemetry, 0));
    assert!(state.apply_requested_motor_current(bindings));
    // Upstream `pid_update` accumulates `pid->i += pid->p * config->ki`
    // and clamps it at `third_party/float-out-boy/src/pid.c:40-46`; RUNNING adds P + I before
    // smoothing balance current at `third_party/float-out-boy/src/main.c:932-954`.
    let second_payloads = state.all_data_payloads();
    let second_error = second_payloads.setpoints().board().as_degrees()
        - second_payloads.balance_pitch().as_degrees();
    let second_integral = integral_current_amps(&state);
    let expected_integral = first_integral + second_error * 0.1 * integral_step;
    assert!(
        (second_integral - expected_integral).abs() < 0.0001,
        "{second_integral} != {expected_integral}"
    );
    let second_output_current = second_integral * torque_output_scale(&state);
    let expected_current = first_current + (second_output_current - first_current) * output_alpha;
    assert!((telemetry.commanded_current().current().as_amps() - expected_current).abs() < 0.0001);
}

#[test]
fn app_data_running_clamps_angle_i_at_default_ki_limit_like_float_out_boy_pid() {
    let lifecycle = TimestampTicks::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_radians(0.0),
        AngleRadians::from_radians(0.0),
        AngleRadians::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let bindings = telemetry.motor();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let setpoint = AngleDegrees::from_degrees(10_000.0);
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
    );
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(0.0)))
            .with_balance_pitch(AngleRadians::from_radians(0.0))
            .with_setpoints(setpoints)
            .with_booster_torque(MotorTorque::ZERO),
    );
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(0.0)
        ));
    });

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        telemetry.telemetry(),
        imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    assert!(state.apply_requested_motor_current(bindings));

    // Float Out Boy default `ki_limit` is 30A (`settings.xml:1679-1707`);
    // `pid_update` clamps the I term at `third_party/float-out-boy/src/pid.c:40-46` before RUNNING
    // smooths it into `balance_current` at `third_party/float-out-boy/src/main.c:932-954`.
    let expected = (30.0 * torque_output_scale(&state)).min(
        state
            .motor_config
            .motor_current_limits
            .positive()
            .current()
            .as_amps(),
    ) * ema_alpha(25.0, configured_sample_rate(&state));
    assert!((telemetry.commanded_current().current().as_amps() - expected).abs() < 0.0001);
}

#[test]
fn app_data_running_limits_handtest_and_flywheel_current_like_float_out_boy_loop() {
    let lifecycle = TimestampTicks::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_radians(0.0),
        AngleRadians::from_radians(0.0),
        AngleRadians::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let bindings = telemetry.motor();

    for (mode, current_limit) in [
        (FloatOutBoyMode::HandTest, 7.0_f32),
        (FloatOutBoyMode::Flywheel, 40.0_f32),
    ] {
        let payloads = sample_all_data_payloads_with_ride_state(FloatOutBoyRunState::Running, mode);
        let setpoint = AngleDegrees::from_degrees(10.0);
        let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
            setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
        );
        let payloads = payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(0.0)))
            .with_balance_pitch(AngleRadians::from_radians(0.0))
            .with_setpoints(setpoints)
            .with_booster_torque(MotorTorque::ZERO);
        let payloads = if matches!(mode, FloatOutBoyMode::Flywheel) {
            payloads.with_footpad(FloatOutBoyFootpadSample::new(
                Voltage::from_volts(0.0),
                Voltage::from_volts(0.0),
                FloatOutBoyFootpadState::None,
            ))
        } else {
            payloads
        };
        let mut state = FloatOutBoyPackageState::new(payloads);

        assert!(tick_float_out_boy_state_and_handle_packet(
            &mut state,
            lifecycle,
            telemetry.telemetry(),
            imu,
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::RealtimeData.id(),
            ],
        ));
        assert!(state.apply_requested_motor_current(bindings));
        let expected_current = current_limit * ema_alpha(25.0, configured_sample_rate(&state));

        // Upstream RUNNING clamps `new_current` to 7A for HANDTEST and
        // 40A for FLYWHEEL at `third_party/float-out-boy/src/main.c:932-942`, then smooths it into
        // `balance_current` at `third_party/float-out-boy/src/main.c:949-954`.
        assert!(
            (telemetry.commanded_current().current().as_amps() - expected_current).abs() < 0.0001,
            "{mode:?}: {:?}",
            telemetry.commanded_current()
        );
    }
}

#[test]
fn app_data_running_wheelslip_without_traction_control_smooths_current_like_float_out_boy_loop() {
    let lifecycle = TimestampTicks::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_radians(0.0),
        AngleRadians::from_radians(0.0),
        AngleRadians::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let bindings = telemetry.motor();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let ride_state = payloads
        .ride_state()
        .with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let setpoint = AngleDegrees::from_degrees(1.0);
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
    );
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(10.0)))
            .with_balance_pitch(AngleRadians::from_radians(0.0))
            .with_ride_state(ride_state)
            .with_setpoints(setpoints),
    );

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        telemetry.telemetry(),
        imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    assert!(state.apply_requested_motor_current(bindings));

    // Upstream RUNNING only sets `balance_current = 0` when
    // `traction_control` is set at `third_party/float-out-boy/src/main.c:949-954`; wheelslip alone
    // remains a UI/state flag and the current path still smooths.
    assert_f32_ne!(telemetry.commanded_current().current().as_amps(), 0.0);
    assert_f32_ne!(
        state
            .all_data_payloads()
            .balance_current()
            .current()
            .as_amps(),
        0.0
    );
}

fn normal_algorithm_trace_fixture() -> (FirmwareTest, FloatOutBoyPackageState) {
    let telemetry = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(0.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(0.0)),
        TotalMotorCurrent::new(Current::from_amps(0.0)),
        InputCurrent::new(Current::from_amps(0.0)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
    );
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_radians(0.0),
        AngleRadians::from_degrees(1.5),
        AngleRadians::from_radians(0.0),
    );
    telemetry.set_imu_angular_rate(imu_angular_rate(
        imu_roll_rate(AngularVelocity::from_degrees_per_second(0.0)),
        imu_pitch_rate(AngularVelocity::from_degrees_per_second(0.0)),
        imu_yaw_rate(AngularVelocity::from_degrees_per_second(0.0)),
    ));

    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(0.0)))
            .with_booster_torque(MotorTorque::ZERO)
            .with_motor_battery_voltage(BatteryVoltage::new(Voltage::from_volts(72.0)))
            .with_electrical_speed(ElectricalSpeed::new(Rpm::from_revolutions_per_minute(0.0)))
            .with_vehicle_speed(VehicleSpeed::new(Speed::from_meters_per_second(0.0)))
            .with_currents(FloatOutBoyRealtimeMotorCurrents::new(
                MotorCurrent::new(Current::from_amps(0.0)),
                DirectionalMotorCurrent::new(Current::from_amps(0.0)),
                DirectionalMotorCurrent::new(Current::from_amps(0.0)),
                BatteryCurrent::new(Current::from_amps(0.0)),
            ))
            .with_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(0.0)))
            .with_foc_id_current(Some(MotorCurrent::new(Current::from_amps(0.0)))),
    );
    state.set_balance_filter_for_test(balance_filter_with_pitch(AngleRadians::from_degrees(2.0)));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::SPEED_FIELD,
            AngularVelocity::from_degrees_per_second(50.0)
        ));
    });
    (telemetry, state)
}

fn tick_realtime_data(
    state: &mut FloatOutBoyPackageState,
    telemetry: &FirmwareTest,
    tick: u32,
) -> bool {
    tick_float_out_boy_state_and_handle_packet(
        state,
        TimestampTicks::from_ticks(tick),
        telemetry.telemetry(),
        telemetry.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    )
}

fn expected_smoothed_current(state: &FloatOutBoyPackageState, setpoint_error: f32) -> f32 {
    let balance = state.balance_config_for_test();
    let sample_rate = configured_sample_rate(state);
    let unclamped_i = setpoint_error * balance.ki().as_amps_per_degree_per_tick() * 720.0
        / sample_rate.as_hertz();
    let ki_limit = balance.ki_limit().current().as_amps();
    let expected_i = if ki_limit > 0.0 && unclamped_i.abs() > ki_limit {
        ki_limit * unclamped_i.signum()
    } else {
        unclamped_i
    };
    let current_limit = state
        .motor_config
        .motor_current_limits
        .positive()
        .current()
        .as_amps();
    let new_current = ((setpoint_error * balance.kp().as_amps_per_degree() + expected_i)
        * torque_output_scale(state))
    .clamp(-current_limit, current_limit);
    new_current * ema_alpha(25.0, sample_rate)
}

#[test]
fn app_data_normal_algorithm_trace_matches_float_out_boy_loop_order() {
    let (telemetry, mut state) = normal_algorithm_trace_fixture();

    assert!(tick_realtime_data(&mut state, &telemetry, 0));
    let engaged_payloads = state.all_data_payloads();
    let engaged_ride_state = engaged_payloads.ride_state();
    // Upstream READY/NORMAL engages through `engage(d)` at
    // `third_party/float-out-boy/src/main.c:263-270`; `reset_runtime_vars(d)`
    // seeds only the board setpoint from balance pitch at
    // `third_party/float-out-boy/src/main.c:239-252`, and READY breaks before
    // RUNNING PID in `third_party/float-out-boy/src/main.c:1018-1037`.
    assert_eq!(engaged_ride_state.run_state(), FloatOutBoyRunState::Running);
    assert_eq!(engaged_ride_state.mode(), FloatOutBoyMode::Normal);
    assert_eq!(
        engaged_ride_state.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::Centering
    );
    assert!((engaged_payloads.setpoints().board().as_degrees() - 2.0).abs() < 0.0001);
    assert_f32_eq!(engaged_payloads.balance_current().current().as_amps(), 0.0);

    assert!(tick_realtime_data(&mut state, &telemetry, 1));
    let running_payloads = state.all_data_payloads();
    let expected_board_setpoint = 1.9;
    let expected_smoothed_current = expected_smoothed_current(&state, 1.9 - 2.0);
    // Refloat 7c72c6d3 fixes RUNNING centering at 500 Hz through
    // `third_party/float-out-boy/src/main.c:304-310`, and
    // `third_party/float-out-boy/src/main.c:869-875`;
    // then NORMAL PID and the regular motor-current limit run at
    // `third_party/float-out-boy/src/main.c:918-956` before requesting motor
    // current. Raw pitch equals the centered board setpoint here, so the
    // booster proportional is zero by `third_party/float-out-boy/src/main.c:921-922`.
    assert!(
        (running_payloads.setpoints().board().as_degrees() - expected_board_setpoint).abs()
            < 0.0001
    );
    assert_f32_eq!(running_payloads.booster_torque().as_newton_meters(), 0.0);
    assert!(
        (running_payloads.balance_current().current().as_amps() - expected_smoothed_current).abs()
            < 0.0001
    );

    assert!(state.apply_motor_control(
        telemetry.motor(),
        running_payloads.ride_state().run_state(),
        TimestampTicks::from_ticks(1),
    ));
    // Upstream main loop calls `motor_control_apply` after the balance loop
    // at `third_party/float-out-boy/src/main.c:1075-1079`; requested current
    // takes the current-control branch at
    // `third_party/float-out-boy/src/motor_control.c:92-99`.
    assert_eq!(telemetry.keep_alive_count(), 1);
    assert_eq!(telemetry.current_off_delay_count(), 1);
    assert_eq!(telemetry.current_command_count(), 1);
    assert!(
        (telemetry.commanded_current().current().as_amps() - expected_smoothed_current).abs()
            < 0.0001
    );
    assert_eq!(telemetry.duty_command_count(), 0);
    assert_eq!(telemetry.brake_current_command_count(), 0);
}

#[test]
fn app_data_input_tilt_changes_final_motor_current_with_source_cadence() {
    let (telemetry, mut state) = normal_algorithm_trace_fixture();
    state
        .remote_control
        .set_input(SignedRatio::from_ratio_const(0.5));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::INPUT_TILT_ANGLE_LIMIT_FIELD,
            AngleDegrees::from_degrees(10.0)
        ));
    });

    assert!(tick_realtime_data(&mut state, &telemetry, 0));
    assert!(tick_realtime_data(&mut state, &telemetry, 1));
    let payloads = state.all_data_payloads();
    // Pinned Refloat SmoothSetpoint first step at 500 Hz for a five-degree target.
    let expected_remote = 0.000_089_363_82;
    let expected_board = 1.9 + expected_remote;
    let setpoint_error = expected_board - 2.0;
    let expected_current = expected_smoothed_current(&state, setpoint_error);

    assert!((payloads.setpoints().remote().as_degrees() - expected_remote).abs() < 0.000_001);
    assert!((payloads.setpoints().board().as_degrees() - expected_board).abs() < 0.000_001);
    assert!(state.apply_motor_control(
        telemetry.motor(),
        payloads.ride_state().run_state(),
        TimestampTicks::from_ticks(1),
    ));
    assert!(
        (telemetry.commanded_current().current().as_amps() - expected_current).abs() < 0.000_1,
        "actual={} expected={expected_current}",
        telemetry.commanded_current().current().as_amps(),
    );
}
