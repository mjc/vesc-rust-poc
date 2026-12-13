use super::super::test_support::{
    FloatOutBoyConfigTestBytes, FloatOutBoyFirmwareTestExt, output_alpha, run_stationary_imu_tick,
    sample_all_data_payloads_with_ride_state, tick_float_out_boy_state_and_handle_packet,
};
use super::FloatOutBoyPackageState;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAllDataPayloads, FloatOutBoyAppDataCommand,
    FloatOutBoyFootpadSample, FloatOutBoyFootpadState, FloatOutBoyMode,
    FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyRideState, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition,
};
use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;

#[test]
fn float_out_boy_run_states_map_to_shared_motor_control_states() {
    use crate::package::motor_control::MotorControlRunState;

    assert_eq!(
        MotorControlRunState::from(FloatOutBoyRunState::Disabled),
        MotorControlRunState::Disabled
    );
    assert_eq!(
        MotorControlRunState::from(FloatOutBoyRunState::Startup),
        MotorControlRunState::Idle
    );
    assert_eq!(
        MotorControlRunState::from(FloatOutBoyRunState::Ready),
        MotorControlRunState::Idle
    );
    assert_eq!(
        MotorControlRunState::from(FloatOutBoyRunState::Running),
        MotorControlRunState::Running
    );
}

#[test]
fn requested_current_applies_like_float_out_boy_motor_control() {
    let motor = FirmwareTest::new();
    let bindings = motor.motor();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    state.request_motor_current(MotorCurrent::new(Current::from_amps(6.25)));
    assert!(state.apply_requested_motor_current(&bindings));

    // Upstream `motor_control_apply` resets timeout, keeps current control
    // on for 50ms, sends the requested current, then clears the request at
    // `third_party/float-out-boy/src/motor_control.c:92-99` and `third_party/float-out-boy/src/motor_control.c:121-122`.
    assert_eq!(motor.reset_timeout_count(), 1);
    assert_eq!(motor.current_off_delay_count(), 1);
    assert_f32_eq!(
        motor.commanded_current_off_delay().duration().as_seconds(),
        0.05
    );
    assert_eq!(motor.current_command_count(), 1);
    assert_f32_eq!(motor.commanded_current().current().as_amps(), 6.25);
    assert!(!state.apply_requested_motor_current(&bindings));
    assert_eq!(motor.current_command_count(), 1);
}

#[test]
fn unified_remote_move_drives_the_ready_motor_path_through_typed_torque() {
    let firmware = FirmwareTest::new().with_zero_motor();
    let imu = firmware.imu();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    )
    .with_footpad(FloatOutBoyFootpadSample::new(
        Voltage::ZERO,
        Voltage::ZERO,
        FloatOutBoyFootpadState::None,
    ));
    let mut state = FloatOutBoyPackageState::new(payloads);
    let command_time = TimestampTicks::from_ticks(30_001);

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        command_time,
        &firmware.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Remote.id(),
            127,
        ],
    ));
    assert_eq!(
        state.remote_move_target_for_test(),
        Some(Speed::from_kilometers_per_hour(5.0))
    );
    let imu_sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    state.handle_imu_control_sample_with_inputs(
        imu_sample,
        Angle::ZERO,
        Angle::ZERO,
        &firmware.motor(),
        TimestampTicks::from_ticks(30_021),
    );
    let expected_current = 6.01 / state.motor_torque_constant().as_newton_meters_per_amp();

    // Cutoff defaults a zero configured move limit to 5 km/h for command input.
    // At 2 ms, the PI requests 6.01 Nm, then the production path converts it
    // with the live firmware-derived motor torque constant.
    assert!(
        (firmware.commanded_current().current().as_amps() - expected_current).abs() < 0.0001,
        "actual={:?} expected={expected_current} torque_constant={} vehicle_speed={}",
        firmware.commanded_current(),
        state.motor_torque_constant().as_newton_meters_per_amp(),
        state
            .all_data_payloads()
            .vehicle_speed()
            .speed()
            .as_kilometers_per_hour(),
    );
}

#[test]
fn ready_remote_move_never_interleaves_braking_at_asymmetric_imu_and_main_rates() {
    let firmware = FirmwareTest::new().with_zero_motor();
    firmware.set_imu_ready(true);
    let imu = firmware.imu();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    )
    .with_footpad(FloatOutBoyFootpadSample::new(
        Voltage::ZERO,
        Voltage::ZERO,
        FloatOutBoyFootpadState::None,
    ));
    let mut state = FloatOutBoyPackageState::new(payloads);
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    state.initialize_time_epochs(TimestampTicks::from_ticks(1));

    // Send a READY remote move command at 30_001 ticks (past 2 s disengage grace).
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(30_001),
        &firmware.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Remote.id(),
            127,
        ],
    ));

    // Simulate 10 IMU callbacks at ~833 Hz (1.2 ms = 12 ticks) without intervening
    // 500 Hz main-thread ticks. Every single IMU callback must command positive
    // drive current and never fall through to parking brake or brake current.
    let imu_sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    for step in 1_u32..=10 {
        let now = TimestampTicks::from_ticks(30_001 + step * 12);
        state.handle_imu_control_sample_with_inputs(
            imu_sample,
            Angle::ZERO,
            Angle::ZERO,
            &firmware.motor(),
            now,
        );
        assert!(
            firmware.commanded_current().current().as_amps() > 0.0,
            "IMU step {step} dropped remote move current and fell into brake path"
        );
    }
}

#[test]
fn idle_motor_control_uses_smoothed_erpm_for_one_sample_spike_like_refloat() {
    let firmware = FirmwareTest::new().with_zero_motor();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));

    state.refresh_motor_runtime_state(&firmware.telemetry());
    assert!(state.apply_motor_control(
        &firmware.motor(),
        FloatOutBoyRunState::Ready,
        TimestampTicks::from_ticks(0),
    ));

    let firmware = firmware.with_motor_erpm(50.0);
    state.refresh_motor_runtime_state(&firmware.telemetry());
    assert!(state.apply_motor_control(
        &firmware.motor(),
        FloatOutBoyRunState::Ready,
        TimestampTicks::from_ticks(10_001),
    ));

    // Refloat smooths 0 -> 50 ERPM to 5 ERPM before motor control, which
    // stays below the 10 ERPM moving threshold, so the expired idle timer
    // releases with 0 A instead of refreshing and applying parking duty again.
    assert_eq!(firmware.current_command_count(), 1);
    assert_eq!(firmware.duty_command_count(), 1);
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 0.0);

    // 200 ERPM telemetry smooths above 10 ERPM and refreshes the timer to hold parking duty.
    let firmware = firmware.with_motor_erpm(200.0);
    state.refresh_motor_runtime_state(&firmware.telemetry());
    assert!(state.apply_motor_control(
        &firmware.motor(),
        FloatOutBoyRunState::Ready,
        TimestampTicks::from_ticks(10_021),
    ));
    assert_eq!(firmware.duty_command_count(), 2);
}

#[test]
fn running_limits_normal_current_from_motor_config_like_float_out_boy_loop() {
    let lifecycle = TimestampTicks::from_ticks(0);
    for (motor_current, current_limit) in [(1.0_f32, 3.0_f32), (-1.0_f32, -2.0_f32)] {
        let expected_current = current_limit * output_alpha();
        let telemetry = FirmwareTest::new()
            .with_runtime_motor(
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(0.0)),
                VehicleSpeed::new(Speed::from_meters_per_second(0.0)),
                TotalMotorCurrent::new(Current::from_amps(motor_current)),
                InputCurrent::new(Current::from_amps(0.0)),
                DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
            )
            .with_motor_current_limits(
                MotorCurrentLimit::new(Current::from_amps(3.0)),
                MotorCurrentLimit::new(Current::from_amps(2.0)),
            );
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
        let setpoint = Angle::from_degrees(10.0 * motor_current.signum());
        let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
            setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
        );
        let mut state = FloatOutBoyPackageState::new(
            payloads
                .with_balance_current(MotorCurrent::new(Current::from_amps(0.0)))
                .with_balance_pitch(Angle::from_radians(0.0))
                .with_ride_state(FloatOutBoyRideState::new(
                    FloatOutBoyRunState::Running,
                    FloatOutBoyMode::Normal,
                    FloatOutBoySetpointAdjustment::Centering,
                    FloatOutBoyStopCondition::None,
                ))
                .with_footpad(FloatOutBoyFootpadSample::new(
                    Voltage::from_volts(0.0),
                    Voltage::from_volts(0.0),
                    FloatOutBoyFootpadState::None,
                ))
                .with_setpoints(setpoints)
                .with_booster_torque(crate::motor_torque::MotorTorque::from_newton_meters(0.0)),
        );
        let mut config = *state.serialized_config();
        config.edit_float_out_boy_config(|config| {
            assert!(config.set(
                crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
                vescpkg_rs::RateCurrentGain::new(0.0)
            ));
        });
        config.edit_float_out_boy_config(|config| {
            assert!(config.set(
                crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
                vescpkg_rs::IntegralCurrentGain::new(0.0)
            ));
        });
        assert!(state.store_serialized_config(&config));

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

        // Upstream `motor_data_update` caches `l_current_max` and
        // `fabsf(l_current_min)` at `third_party/float-out-boy/src/motor_data.c:90-91`; RUNNING uses
        // max while accelerating and min while braking at `third_party/float-out-boy/src/main.c:932-942`.
        assert!(
            (telemetry.commanded_current().current().as_amps() - expected_current).abs() < 0.0001,
            "{motor_current}: {:?}",
            telemetry.commanded_current()
        );
    }
}
