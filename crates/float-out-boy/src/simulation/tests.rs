use super::*;
use vescpkg_rs::{
    AppEvent, AppInputs, AppReadings, AppSimulator, CsvRideReplay, ImuAngularRate,
    ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw, ImuOrientation, ImuQuaternion,
    ImuQuaternionW, ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ, SimulatedFailure,
    SimulationScenario,
};

#[test]
fn built_in_scenario_runs_production_balance_step_and_records_requests() {
    let scenario = SimulationScenario::hill_climb(6, 50).unwrap();
    let mut simulator = AppSimulator::<FloatOutBoySimulatorApp>::new();
    simulator.run_scenario(&scenario);

    assert_eq!(simulator.snapshots().len(), 6);
    for (sample, snapshot) in simulator.snapshots().iter().enumerate() {
        assert_eq!(
            snapshot.clock.elapsed.as_millis(),
            u128::try_from(sample * 50).unwrap()
        );
        assert_eq!(snapshot.outputs.telemetry().len(), 3);
        assert_eq!(snapshot.outputs.telemetry()[0].key, OUTPUT_CURRENT_TARGET);
        assert_eq!(snapshot.outputs.telemetry()[1].key, OUTPUT_CURRENT_FILTERED);
        assert_eq!(snapshot.outputs.telemetry()[2].key, OUTPUT_INTEGRAL_TORQUE);
        assert_eq!(snapshot.outputs.telemetry_name(0), Some("target_current_a"));
        assert_eq!(
            snapshot.outputs.telemetry_name(1),
            Some("filtered_current_a")
        );
        assert_eq!(
            snapshot.outputs.telemetry_name(2),
            Some("integral_torque_nm")
        );
        assert!(
            snapshot
                .outputs
                .telemetry()
                .iter()
                .all(|point| point.value.is_finite())
        );
    }
}

#[test]
fn first_simulated_output_matches_one_direct_two_millisecond_balance_update() {
    let config_image = FloatOutBoyConfigImage::defaults();
    let config = config_image.balance_loop_config();
    let mut direct = LoopState::default();
    let input = LoopInput {
        setpoint: Angle::from_radians(0.0),
        brake_tilt_setpoint: Angle::from_radians(0.0),
        balance_pitch: Angle::from_radians(0.04),
        raw_pitch: Angle::from_radians(0.04),
        pitch_rate: AngularVelocity::from_radians_per_second(0.0),
        motor_erpm: vescpkg_rs::ElectricalSpeed::from_revolutions_per_minute(2_500.0),
        motor_current: MotorCurrent::ZERO,
        motor_current_limits: DirectionalCurrentLimits::new(
            MotorCurrentLimit::new(Current::from_amps(SIMULATED_CURRENT_LIMIT_AMPS)),
            MotorCurrentLimit::new(Current::from_amps(SIMULATED_CURRENT_LIMIT_AMPS)),
        ),
        mode: crate::FloatOutBoyMode::Normal,
        motor_torque_constant: REFLOAT_COMPAT_TORQUE_CONSTANT,
    };
    let elapsed = crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD;
    let output = direct.advance_balance_loop_elapsed(config, input, elapsed);
    direct = output.state;
    let filtered = direct.smooth_current(output.target_current, elapsed);

    let scenario = SimulationScenario::hill_climb(1, 2).unwrap();
    let mut simulator = AppSimulator::<FloatOutBoySimulatorApp>::new();
    simulator.run_scenario(&scenario);
    let telemetry = simulator.snapshots()[0].outputs.telemetry();
    assert_f32_eq!(
        telemetry[0].value,
        output.target_current.current().as_amps()
    );
    assert_f32_eq!(telemetry[1].value, filtered.current().as_amps());
    assert_f32_eq!(
        telemetry[2].value,
        direct.pid.integral_torque.as_newton_meters()
    );
}

#[test]
fn csv_replay_uses_recorded_sensor_times_for_elapsed_balance_updates() {
    let replay = CsvRideReplay::parse(
        "timestamp_ms,erpm,input_voltage,pitch_radians\n0,1200,48,0.08\n20,1800,47,0.12\n80,2200,46,0.18\n",
    ).unwrap();
    let mut simulator = AppSimulator::<FloatOutBoySimulatorApp>::new();
    simulator.run_replay(&replay);

    let snapshots = simulator.snapshots();
    assert_eq!(snapshots.len(), 3);
    assert_eq!(snapshots[0].clock.elapsed.as_millis(), 0);
    assert_eq!(snapshots[1].clock.elapsed.as_millis(), 20);
    assert_eq!(snapshots[2].clock.elapsed.as_millis(), 80);
    let fast = snapshots[1].outputs.telemetry()[1].value;
    let slow = snapshots[2].outputs.telemetry()[1].value;
    assert_f32_ne!(fast, slow);
}

#[test]
fn missing_pitch_records_sensor_error_without_advancing_control_state() {
    let replay = CsvRideReplay::parse(
        "timestamp_ms,erpm,input_voltage,pitch_radians\n0,1200,48,0.1\n20,1200,48,\n40,1200,48,0.1\n",
    ).unwrap();
    let mut simulator = AppSimulator::<FloatOutBoySimulatorApp>::new();
    simulator.run_replay(&replay);

    assert_eq!(simulator.snapshots().len(), 3);
    assert_eq!(
        simulator.snapshots()[1].outputs.events(),
        &[AppEvent {
            code: EVENT_SAMPLE_MISSING,
            value: 0.0
        }]
    );
    assert_eq!(
        simulator.snapshots()[1].outputs.event_name(0),
        Some("sample_missing")
    );
    assert!(simulator.snapshots()[1].outputs.telemetry().is_empty());
    assert_eq!(simulator.snapshots()[0].outputs.telemetry().len(), 3);
    assert_eq!(simulator.snapshots()[2].outputs.telemetry().len(), 3);
}

#[test]
fn injected_controller_failure_is_visible_in_host_events() {
    let mut builder = vescpkg_rs::ScenarioBuilder::new("failure", 1, 2).unwrap();
    builder
        .push(
            AppInputs {
                erpm: Some(1_200.0),
                input_voltage: Some(48.0),
                pitch_radians: Some(0.1),
            },
            Some(SimulatedFailure::ControllerCommunication),
        )
        .unwrap();
    let mut simulator = AppSimulator::<FloatOutBoySimulatorApp>::new();
    simulator.run_scenario(&builder.build().unwrap());
    assert_eq!(
        simulator.snapshots()[0].outputs.events(),
        &[AppEvent {
            code: EVENT_SIMULATED_FAILURE,
            value: 1.0,
        }]
    );
    assert_eq!(
        simulator.snapshots()[0].outputs.event_name(0),
        Some("simulated_failure")
    );
}

#[test]
fn gyro_and_finite_difference_pitch_rate_change_damped_balance_output() {
    let mut config = FloatOutBoyConfigImage::defaults();
    assert!(config.write_payload_bytes(FloatOutBoyConfigImage::OFFSET_KP2, &20_u16.to_be_bytes()));
    let mut still = AppSimulator::<FloatOutBoySimulatorApp>::with_settings(config).unwrap();
    let mut rotating = AppSimulator::<FloatOutBoySimulatorApp>::with_settings(config).unwrap();
    let readings = |rate: f32| AppReadings {
        electrical_speed: Some(vescpkg_rs::ElectricalSpeed::from_revolutions_per_minute(
            2_500.0,
        )),
        imu_orientation: Some(ImuOrientation::from_quaternion(
            ImuQuaternion::from_components(
                ImuQuaternionW::new((0.005_f32 / 2.0).cos()),
                ImuQuaternionX::new(0.0),
                ImuQuaternionY::new((0.005_f32 / 2.0).sin()),
                ImuQuaternionZ::new(0.0),
            ),
        )),
        imu_gyro: Some(ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::ZERO),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(rate)),
            ImuAngularRateYaw::new(AngularVelocity::ZERO),
        )),
        ..AppReadings::default()
    };
    still.step_readings(2, readings(0.0));
    rotating.step_readings(2, readings(2.0));
    assert_f32_eq!(
        still
            .state()
            .previous_input
            .unwrap()
            .pitch_rate
            .as_radians_per_second(),
        0.0
    );
    assert_f32_eq!(
        rotating
            .state()
            .previous_input
            .unwrap()
            .pitch_rate
            .as_radians_per_second(),
        2.0_f32.to_radians()
    );

    let mut derived = AppSimulator::<FloatOutBoySimulatorApp>::with_settings(config).unwrap();
    derived.step_at(
        2,
        AppInputs {
            erpm: Some(2_500.0),
            pitch_radians: Some(0.0),
            ..AppInputs::default()
        },
    );
    assert_f32_eq!(
        derived
            .state()
            .previous_input
            .unwrap()
            .pitch_rate
            .as_radians_per_second(),
        0.0
    );
    derived.step_at(
        102,
        AppInputs {
            erpm: Some(2_500.0),
            pitch_radians: Some(0.04),
            ..AppInputs::default()
        },
    );
    assert_f32_eq!(
        derived
            .state()
            .previous_input
            .unwrap()
            .pitch_rate
            .as_radians_per_second(),
        0.4
    );
}

#[test]
fn configure_updates_the_balance_loop_settings_live() {
    let config = FloatOutBoyConfigImage::defaults();
    let mut simulator = AppSimulator::<FloatOutBoySimulatorApp>::with_settings(config).unwrap();
    let input = AppInputs {
        erpm: Some(2_500.0),
        pitch_radians: Some(0.04),
        ..AppInputs::default()
    };
    simulator.step_at(2, input);
    let before = simulator
        .outputs()
        .find_telemetry(OUTPUT_CURRENT_TARGET)
        .unwrap();

    let mut changed = FloatOutBoyConfigImage::defaults();
    let kp = changed.balance().kp().effective_amps_per_degree();
    let kp_offset = FloatOutBoyConfigImage::OFFSET_KP;
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "the generated config field stores a bounded nonnegative scaled gain"
    )]
    let replacement = (kp * 0.5 * 10.0).round() as u16;
    assert!(changed.write_payload_bytes(kp_offset, &replacement.to_be_bytes()));
    simulator.configure(changed).unwrap();
    simulator.step_at(102, input);
    let after = simulator
        .outputs()
        .find_telemetry(OUTPUT_CURRENT_TARGET)
        .unwrap();
    assert_f32_ne!(before, after);
}
