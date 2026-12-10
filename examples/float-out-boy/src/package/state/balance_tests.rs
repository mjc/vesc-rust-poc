use super::super::test_support::{
    FloatOutBoyFirmwareTestExt, balance_filter_with_pitch, edit_config, output_alpha,
    run_stationary_imu_tick, sample_all_data_payloads_with_ride_state,
    tick_float_out_boy_state_and_handle_packet,
};
use super::FloatOutBoyPackageState;
use crate::motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyDarkRideState,
    FloatOutBoyFootpadSample, FloatOutBoyFootpadState, FloatOutBoyMode,
    FloatOutBoyRealtimeMotorCurrents, FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyWheelSlipState,
};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::*;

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
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let setpoint = Angle::from_degrees(0.0);
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
    );
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(0.0)))
            .with_balance_pitch(Angle::from_radians(0.0))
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
            Angle::from_degrees(100.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_CURRENT_FIELD,
            MotorCurrent::new(Current::ZERO)
        ));
    });
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::from_degrees(5.0)));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        &telemetry.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    run_stationary_imu_tick(&mut state, Angle::from_degrees(5.0));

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
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
    );
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let setpoint = Angle::from_degrees(1.0);
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
    );
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(0.0)))
            .with_balance_pitch(Angle::from_radians(0.0))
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
    run_stationary_imu_tick(&mut state, Angle::ZERO);
    let first_payloads = state.all_data_payloads();
    let first_error = first_payloads.setpoints().board().as_degrees()
        - first_payloads.balance_pitch().as_degrees();
    let sample_rate = crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE;
    let integral_step = 720.0 / sample_rate.as_hertz();
    let output_alpha = output_alpha();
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
    run_stationary_imu_tick(&mut state, Angle::ZERO);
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
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let setpoint = Angle::from_degrees(10_000.0);
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
    );
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(0.0)))
            .with_balance_pitch(Angle::from_radians(0.0))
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
        &telemetry.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    run_stationary_imu_tick(&mut state, Angle::ZERO);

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
    ) * output_alpha();
    assert!((telemetry.commanded_current().current().as_amps() - expected).abs() < 0.0001);
}

#[test]
fn app_data_running_limits_handtest_and_flywheel_current_like_float_out_boy_loop() {
    let lifecycle = TimestampTicks::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
    );
    let imu = telemetry.imu();

    for (mode, current_limit) in [
        (FloatOutBoyMode::HandTest, 7.0_f32),
        (FloatOutBoyMode::Flywheel, 40.0_f32),
    ] {
        let payloads = sample_all_data_payloads_with_ride_state(FloatOutBoyRunState::Running, mode);
        let setpoint = Angle::from_degrees(10.0);
        let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
            setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
        );
        let payloads = payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(0.0)))
            .with_balance_pitch(Angle::from_radians(0.0))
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
            &telemetry.telemetry(),
            &imu,
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::RealtimeData.id(),
            ],
        ));
        run_stationary_imu_tick(&mut state, Angle::ZERO);
        let expected_current = current_limit * output_alpha();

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
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let ride_state = payloads
        .ride_state()
        .with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let setpoint = Angle::from_degrees(1.0);
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
    );
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(10.0)))
            .with_balance_pitch(Angle::from_radians(0.0))
            .with_ride_state(ride_state)
            .with_setpoints(setpoints),
    );

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        &telemetry.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    run_stationary_imu_tick(&mut state, Angle::ZERO);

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
    let telemetry = FirmwareTest::new().with_zero_motor();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        Angle::from_radians(0.0),
        Angle::from_degrees(1.5),
        Angle::from_radians(0.0),
    );
    telemetry.set_imu_angular_rate(ImuAngularRate::from_axes(
        ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(0.0)),
        ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(0.0)),
        ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(0.0)),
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
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::from_degrees(2.0)));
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
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    )
}

fn expected_smoothed_current(state: &FloatOutBoyPackageState, setpoint_error: f32) -> f32 {
    let balance = state.balance_config_for_test();
    let sample_rate = crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE;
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
    let new_current = ((setpoint_error * balance.kp().effective_amps_per_degree() + expected_i)
        * torque_output_scale(state))
    .clamp(-current_limit, current_limit);
    new_current * output_alpha()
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
    telemetry.set_clock_ticks(1);
    run_stationary_imu_tick(&mut state, Angle::from_degrees(2.0));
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

    // Upstream main loop calls `motor_control_apply` from the IMU callback;
    // requested current takes the current-control branch at
    // `third_party/float-out-boy/src/motor_control.c:92-99`.
    assert_eq!(telemetry.reset_timeout_count(), 1);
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
            Angle::from_degrees(10.0)
        ));
    });

    assert!(tick_realtime_data(&mut state, &telemetry, 0));
    assert!(tick_realtime_data(&mut state, &telemetry, 1));
    telemetry.set_clock_ticks(1);
    run_stationary_imu_tick(&mut state, Angle::from_degrees(2.0));
    let payloads = state.all_data_payloads();
    // Pinned Refloat SmoothSetpoint first step at 500 Hz for a five-degree target.
    let expected_remote = 0.000_089_363_82;
    let expected_board = 1.9 + expected_remote;
    let setpoint_error = expected_board - 2.0;
    let expected_current = expected_smoothed_current(&state, setpoint_error);

    assert!((payloads.setpoints().remote().as_degrees() - expected_remote).abs() < 0.000_001);
    assert!((payloads.setpoints().board().as_degrees() - expected_board).abs() < 0.000_001);
    assert!(
        (telemetry.commanded_current().current().as_amps() - expected_current).abs() < 0.000_1,
        "actual={} expected={expected_current}",
        telemetry.commanded_current().current().as_amps(),
    );
}

fn imu_sample_with_rates(
    gyro_pitch: AngularVelocity,
    gyro_yaw: AngularVelocity,
    elapsed: VescSeconds,
) -> ImuReadSample {
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::ZERO),
            ImuAccelerationY::new(AccelerationG::ZERO),
            ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::ZERO),
            ImuAngularRatePitch::new(gyro_pitch),
            ImuAngularRateYaw::new(gyro_yaw),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(0.0)),
        ),
        elapsed,
    )
}

fn darkride_balance_fixture(
    setpoint_degrees: f32,
    kp: f32,
    kp2: f32,
    limits: (f32, f32),
    seeded_balance_amps: f32,
) -> FloatOutBoyPackageState {
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        Angle::from_degrees(setpoint_degrees),
        Angle::ZERO,
        Angle::ZERO,
        Angle::ZERO,
        Angle::ZERO,
        Angle::ZERO,
    );
    let mut state = FloatOutBoyPackageState::new(payloads.with_setpoints(setpoints));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            AngleCurrentGain::new(kp)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
            RateCurrentGain::new(kp2)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            IntegralCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_CURRENT_FIELD,
            MotorCurrent::new(Current::ZERO)
        ));
    });
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::ZERO));
    state.motor_config.motor_current_limits = vescpkg_rs::DirectionalCurrentLimits::new(
        MotorCurrentLimit::new(Current::from_amps(limits.0)),
        MotorCurrentLimit::new(Current::from_amps(limits.1)),
    );
    state.motor_config.battery_current_limits = vescpkg_rs::DirectionalCurrentLimits::new(
        InputCurrent::from_amps(100.0),
        InputCurrent::from_amps(-100.0),
    );
    state.motor_config.mosfet_temperature_limit_start =
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(80.0));
    state.motor_config.mosfet_temperature_limit_end =
        TemperatureLimitEnd::new(Temperature::from_degrees_celsius(100.0));
    state.motor_config.motor_temperature_limit_start =
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(100.0));
    state.motor_config.motor_temperature_limit_end =
        TemperatureLimitEnd::new(Temperature::from_degrees_celsius(120.0));
    state.balance_loop.balance_current = MotorCurrent::new(Current::from_amps(seeded_balance_amps));
    state.balance_loop.softstart_pid_limit = MotorCurrent::new(Current::from_amps(100.0));
    state
        .trail_allocator
        .seed_fb_ema_for_test(seeded_balance_amps);
    state.trail_bounds = crate::trail::precompute_motor_bounds(
        &state.trail_config,
        &state.trail_hardware_headroom_input(),
        crate::trail::BoardSpeed::ZERO,
        state.all_data_payloads.ride_state().mode(),
    );
    state
}

#[test]
fn imu_control_sample_darkride_ema_and_traction_control_match_motor_boundary() {
    let elapsed = VescSeconds::from_seconds(0.01);
    let alpha_25hz = 1.0 - (-elapsed.as_seconds() * core::f32::consts::TAU * 25.0).exp();
    let sample = imu_sample_with_rates(AngularVelocity::ZERO, AngularVelocity::ZERO, elapsed);
    let make_state = |traction_control| {
        let mut state = darkride_balance_fixture(10.0, 1.0, 0.0, (100.0, 100.0), 10.0);
        let ride_state = state
            .all_data_payloads()
            .ride_state()
            .with_darkride(FloatOutBoyDarkRideState::Active);
        state.all_data_payloads = state.all_data_payloads().with_ride_state(ride_state);
        state.traction_control = traction_control;
        state
    };

    let telemetry = FirmwareTest::new().with_zero_motor();
    telemetry.set_imu_ready(true);
    let mut darkride_state = make_state(false);
    darkride_state.handle_imu_control_sample(
        sample,
        &telemetry.imu(),
        &telemetry.motor(),
        TimestampTicks::from_ticks(1),
    );
    let expected_darkride = 10.0 - 20.0 * alpha_25hz;
    assert!(
        (telemetry.commanded_current().current().as_amps() - expected_darkride).abs() < 0.000_1
    );
    assert_eq!(
        telemetry.commanded_current(),
        darkride_state.all_data_payloads().balance_current()
    );
    drop(telemetry);

    let traction_telemetry = FirmwareTest::new().with_zero_motor();
    traction_telemetry.set_imu_ready(true);
    let mut traction_state = make_state(true);
    traction_state.handle_imu_control_sample(
        sample,
        &traction_telemetry.imu(),
        &traction_telemetry.motor(),
        TimestampTicks::from_ticks(1),
    );
    assert_eq!(traction_telemetry.commanded_current(), MotorCurrent::ZERO);
    assert_eq!(
        traction_state.all_data_payloads().balance_current(),
        MotorCurrent::ZERO
    );
}

#[test]
fn imu_control_sample_multitick_darkride_flips_preserve_asymmetric_limits_gyro_mix_and_ema() {
    use FloatOutBoyDarkRideState::{Active, Upright};

    let elapsed = VescSeconds::from_seconds(0.01);
    let alpha_25hz = 1.0 - (-elapsed.as_seconds() * core::f32::consts::TAU * 25.0).exp();
    let telemetry = FirmwareTest::new().with_zero_motor();
    telemetry.set_imu_ready(true);
    let mut state = darkride_balance_fixture(6.0, 4.0, 0.5, (15.0, 8.0), 5.0);

    let gyro_pitch = AngularVelocity::from_degrees_per_second(8.0);
    let gyro_yaw = AngularVelocity::from_degrees_per_second(10.0);
    let sample = imu_sample_with_rates(gyro_pitch, gyro_yaw, elapsed);

    let mut expected_ema = 5.0_f32;
    let steps = [
        (Upright, 30.0_f32, 6.0_f32, 2.0_f32, 15.0_f32, true),
        (Active, 150.0_f32, 6.0_f32, -2.0_f32, 8.0_f32, true),
        (Active, 150.0_f32, 6.0_f32, 2.0_f32, 8.0_f32, true),
        (Upright, 30.0_f32, 6.0_f32, -2.0_f32, 15.0_f32, true),
        (Upright, 30.0_f32, 1.0_f32, -2.0_f32, 15.0_f32, false),
        (Active, 150.0_f32, 1.0_f32, 2.0_f32, 8.0_f32, false),
    ];

    for (tick, (darkride, roll_deg, setpoint_deg, measured_amps, expected_limit, expect_clamped)) in
        steps.into_iter().enumerate()
    {
        let roll = Angle::from_degrees(roll_deg);
        telemetry.set_imu_attitude(roll, Angle::ZERO, Angle::ZERO);
        state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::ZERO));
        state.all_data_payloads = state
            .all_data_payloads()
            .with_ride_state(
                state
                    .all_data_payloads()
                    .ride_state()
                    .with_darkride(darkride),
            )
            .with_setpoints(FloatOutBoyRealtimeRuntimeSetpoints::new(
                Angle::from_degrees(setpoint_deg),
                Angle::ZERO,
                Angle::ZERO,
                Angle::ZERO,
                Angle::ZERO,
                Angle::ZERO,
            ))
            .with_currents(FloatOutBoyRealtimeMotorCurrents::new(
                MotorCurrent::new(Current::from_amps(measured_amps)),
                DirectionalMotorCurrent::new(Current::from_amps(measured_amps)),
                DirectionalMotorCurrent::new(Current::from_amps(measured_amps)),
                BatteryCurrent::new(Current::ZERO),
            ));

        state.handle_imu_control_sample(
            sample,
            &telemetry.imu(),
            &telemetry.motor(),
            TimestampTicks::from_ticks(u32::try_from(tick + 1).expect("small tick")),
        );

        let balance_pitch_deg = state.all_data_payloads().balance_pitch().as_degrees();
        let (sin_roll, cos_roll) = roll.as_radians().sin_cos();
        let projected_rate_dps = gyro_pitch.as_degrees_per_second() * (cos_roll * cos_roll)
            + gyro_yaw.as_degrees_per_second() * (sin_roll * cos_roll);
        let oriented_rate = if darkride.is_active() {
            -projected_rate_dps
        } else {
            projected_rate_dps
        };
        let unclamped = (setpoint_deg - balance_pitch_deg) * 4.0 - oriented_rate * 0.5;
        assert_eq!(
            unclamped.abs() > expected_limit,
            expect_clamped,
            "tick={tick} unclamped={unclamped} limit={expected_limit}"
        );
        let clamped = unclamped.clamp(-expected_limit, expected_limit);
        let motor_target = if darkride.is_active() {
            -clamped
        } else {
            clamped
        };
        expected_ema += (motor_target - expected_ema) * alpha_25hz;

        let commanded = telemetry.commanded_current();
        let published = state.all_data_payloads().balance_current();
        assert_eq!(commanded, published, "tick={tick}");
        assert!(
            (commanded.current().as_amps() - expected_ema).abs() < 0.000_5,
            "tick={tick} actual={} expected={expected_ema}",
            commanded.current().as_amps(),
        );
    }
}
