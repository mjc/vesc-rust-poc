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
    use vescpkg_rs::MotorControlRunState;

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
    assert_eq!(motor.keep_alive_count(), 1);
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
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(30_021),
        &firmware.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    let expected_current = 6.01 / state.motor_torque_constant().as_newton_meters_per_amp();
    let sample = ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::ZERO),
            ImuAccelerationY::new(AccelerationG::ZERO),
            ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::ZERO),
            ImuAngularRatePitch::new(AngularVelocity::ZERO),
            ImuAngularRateYaw::new(AngularVelocity::ZERO),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::ZERO),
            ImuMagneticFieldY::new(MagneticFluxDensity::ZERO),
            ImuMagneticFieldZ::new(MagneticFluxDensity::ZERO),
        ),
        ImuSamplePeriod::new(VescSeconds::from_seconds(0.002)),
    );
    state.handle_imu_control_sample(
        sample,
        &imu,
        &firmware.motor(),
        TimestampTicks::from_ticks(30_021),
    );
    assert_eq!(firmware.current_command_count(), 1);
    assert_eq!(firmware.duty_command_count(), 0);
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

    // Second consecutive IMU tick without main-thread intervention still commands current, not idle brake.
    state.handle_imu_control_sample(
        sample,
        &imu,
        &firmware.motor(),
        TimestampTicks::from_ticks(30_033),
    );
    assert_eq!(firmware.current_command_count(), 2);
    assert_eq!(firmware.duty_command_count(), 0);
    let expected_second = 6.02 / state.motor_torque_constant().as_newton_meters_per_amp();
    assert!((firmware.commanded_current().current().as_amps() - expected_second).abs() < 0.0001);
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
            AngleRadians::from_radians(0.0),
            AngleRadians::from_radians(0.0),
            AngleRadians::from_radians(0.0),
        );
        let imu = telemetry.imu();
        let payloads = sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        );
        let setpoint = AngleDegrees::from_degrees(10.0 * motor_current.signum());
        let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
            setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
        );
        let mut state = FloatOutBoyPackageState::new(
            payloads
                .with_balance_current(MotorCurrent::new(Current::from_amps(0.0)))
                .with_balance_pitch(AngleRadians::from_radians(0.0))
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
        run_stationary_imu_tick(&mut state, AngleRadians::ZERO);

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
