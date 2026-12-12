use super::super::*;
use super::{calibrated_trail_config, quat_wxyz};
use crate::package::test_support::sample_all_data_payloads_with_ride_state;
use crate::package::threads::tick_float_out_boy_main_thread_with;
use crate::protocol::{FloatOutBoyDarkRideState, FloatOutBoyFootpadSample};
use crate::trail::{
    BoardSpeed, BodyGyroRadS, BrakeInput, DirectionalMotorCurrent, ObserverOutput, RideCurrent,
    TrailConfigV1, TrailMode, TurnInput, VehicleSpeed, load_persisted_trail_config,
    store_persisted_trail_config,
};
use vescpkg_rs::*;

#[test]
fn c1_c2_companion_config_round_trip_stays_disjoint_from_custom_config() {
    let mut legacy = crate::config::FloatOutBoyConfigImage::defaults();
    let updated_byte = legacy.as_bytes()[5].wrapping_add(11);
    assert!(legacy.write_payload_bytes(5, &[updated_byte]));
    assert!(
        crate::config::FloatOutBoyConfigImage::from_serialized(legacy.as_bytes()).is_some(),
        "modified legacy config must remain valid"
    );
    let cfg = calibrated_trail_config(TrailMode::TrailFeel);
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.with_effects(|effects| {
        assert!(crate::package::state::store_persisted_config(
            effects, &legacy
        ));
        assert!(store_persisted_trail_config(effects, &cfg));
        let loaded_legacy = crate::package::state::load_persisted_config(effects);
        assert_eq!(loaded_legacy.value().as_bytes(), legacy.as_bytes());
        let loaded = load_persisted_trail_config(effects);
        assert_eq!(loaded.value(), &cfg);
    });
}

fn prime_phase2_for_wheelslip(state: &mut FloatOutBoyPackageState) -> (f32, f32) {
    state.trail_allocator_output.feedback_ema_motor = crate::trail::MotorCurrent::from_amps(-30.0);
    state.trail_observer_output = ObserverOutput {
        prime_state: crate::trail::ObserverPrimeState::Primed,
        v_board: BoardSpeed::from_meters_per_second(4.0),
        held_dir: 1.0,
        s_v: 1.0,
        confidence: 1.0,
        ..ObserverOutput::default()
    };

    let dt = VescSeconds::from_seconds(0.002);
    for _ in 0..150 {
        let _ = state.trail_brake.step(
            &state.trail_config,
            BrakeInput {
                dt,
                mode_enabled: true,
                protection_active: false,
                s_v: 1.0,
                held_dir: 1.0,
                confidence: 1.0,
                r_slow: Acceleration::ZERO,
                balance_pitch: Angle::from_degrees(4.0),
                setpoint_brake_free: Angle::ZERO,
                i_fb_filtered: RideCurrent::from_amps(-30.0),
                kp_eff: AngleCurrentGain::new(10.0),
            },
        );
        let _ = state.trail_turn.step(
            &state.trail_config,
            TurnInput {
                dt,
                mode_enabled: true,
                protection_active: false,
                quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                gyro: BodyGyroRadS::new([0.0, 0.0, 1.5]),
                roll: Angle::from_radians(0.25),
                wheelslip: false,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                held_dir: 1.0,
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::ZERO,
            },
        );
    }
    for _ in 0..30 {
        let _ = state.trail_landing.step(crate::trail::LandingInput {
            dt,
            active: true,
            sample: crate::trail::LandingSample::try_new(
                AccelerationG::from_g(0.1),
                Acceleration::from_meters_per_second_squared(9.8),
            ),
        });
    }
    let primed_land = state.trail_landing.step(crate::trail::LandingInput {
        dt,
        active: true,
        sample: crate::trail::LandingSample::try_new(
            AccelerationG::from_g(2.0),
            Acceleration::from_meters_per_second_squared(24.0),
        ),
    });
    assert!(primed_land.m_land_r > 1.2);
    let pre_brake = state.trail_brake.current_theta_brake().as_degrees();
    let pre_turn = state.trail_turn.current_theta_turn().as_degrees();
    assert!(pre_brake > 0.3);
    assert!(pre_turn > 0.2);
    (pre_brake, pre_turn)
}

#[test]
fn trail_feel_wheelslip_winds_down_phase2_smoothly_without_hard_reset() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_000.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
            TotalMotorCurrent::new(Current::from_amps(-30.0)),
            InputCurrent::new(Current::from_amps(-8.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.25)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(-30.0)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    firmware.set_imu_ready(true);
    firmware.set_imu_attitude(Angle::ZERO, Angle::ZERO, Angle::ZERO);
    let mut state = FloatOutBoyPackageState::from_persisted_config(
        sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        )
        .with_motor_battery_voltage(BatteryVoltage::new(Voltage::from_volts(72.0)))
        .with_footpad(FloatOutBoyFootpadSample::new(
            Voltage::from_volts(3.0),
            Voltage::from_volts(3.0),
            FloatOutBoyFootpadState::Both,
        ))
        .with_balance_current(MotorCurrent::new(Current::from_amps(-30.0))),
    );
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    state.trail_config = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        gains_enable: true,
        turn_k_deg_per_g: 2.0,
        theta_brake_max_deg: 2.0,
        ..TrailConfigV1::DEFAULT
    };
    state.set_trail_active_config(state.trail_config);
    state.record_motor_acquisition(
        TimestampTicks::from_ticks(990),
        TimestampTicks::from_ticks(990),
    );
    let (pre_brake, pre_turn) = prime_phase2_for_wheelslip(&mut state);
    let stock_board_setpoint = state.all_data_payloads.setpoints().board();

    // Engage Wheelslip and run one IMU control tick.
    state.all_data_payloads.set_ride_state(
        state
            .all_data_payloads
            .ride_state()
            .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::Detected),
    );
    firmware.set_imu_angular_rate(ImuAngularRate::from_axes(
        ImuAngularRateRoll::new(AngularVelocity::ZERO),
        ImuAngularRatePitch::new(AngularVelocity::ZERO),
        ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(1.5)),
    ));
    state.refresh_imu_runtime_state(&firmware.imu(), TimestampTicks::from_ticks(1_000));

    assert_eq!(
        state.all_data_payloads.setpoints().board(),
        stock_board_setpoint,
        "wheelslip immediately masks the applied optional reference"
    );
    assert!(pre_brake > 0.0 && pre_turn > 0.0);
    assert!(state.trail_brake_output.theta_brake.as_degrees().abs() < pre_brake);
    assert!(state.trail_turn_output.theta_turn.as_degrees().abs() < pre_turn);
    assert!(state.trail_landing_output.m_land_r > 1.05);
}

#[test]
fn trail_feel_gates_out_darkride_reversestop_and_flywheel_terrain_and_ff() {
    let sample = crate::package::test_support::stationary_imu_sample(Angle::from_degrees(3.0));
    let scenarios = [
        (
            FloatOutBoyMode::Normal,
            FloatOutBoyDarkRideState::Active,
            crate::protocol::FloatOutBoySetpointAdjustment::None,
        ),
        (
            FloatOutBoyMode::Normal,
            FloatOutBoyDarkRideState::Upright,
            crate::protocol::FloatOutBoySetpointAdjustment::ReverseStop,
        ),
        (
            FloatOutBoyMode::Flywheel,
            FloatOutBoyDarkRideState::Upright,
            crate::protocol::FloatOutBoySetpointAdjustment::None,
        ),
    ];

    for (mode, darkride, adj) in scenarios {
        let firmware = vescpkg_rs::test_support::FirmwareTest::new().with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(-1_500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(-3.0)),
            TotalMotorCurrent::new(Current::from_amps(-10.0)),
            InputCurrent::new(Current::from_amps(5.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(-0.2)),
        );
        firmware.set_imu_ready(true);
        let mut state = FloatOutBoyPackageState::new(
            sample_all_data_payloads_with_ride_state(FloatOutBoyRunState::Running, mode)
                .with_ride_state(
                    crate::protocol::FloatOutBoyRideState::new(
                        FloatOutBoyRunState::Running,
                        mode,
                        adj,
                        crate::protocol::FloatOutBoyStopCondition::None,
                    )
                    .with_darkride(darkride),
                ),
        );
        state.trail_config = calibrated_trail_config(TrailMode::TrailFeel);
        state.trail_active_config = state.trail_config;
        state.handle_imu_control_sample_with_inputs(
            sample,
            Angle::from_degrees(3.0),
            Angle::ZERO,
            &firmware.motor(),
            TimestampTicks::from_ticks(1_000),
        );
        assert_f32_eq!(state.trail_setpoint_output.theta_load.as_degrees(), 0.0);
        assert_f32_eq!(state.trail_brake_output.theta_brake.as_degrees(), 0.0);
        assert_f32_eq!(state.trail_turn_output.theta_turn.as_degrees(), 0.0);
        assert_f32_eq!(state.trail_allocator_output.i_ff_granted.as_amps(), 0.0);
    }
}

#[test]
fn online_id_stays_isolated_and_clears_when_auto_calibrate_disabled() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_imu_ready(true);
    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    state.trail_config = calibrated_trail_config(TrailMode::TrailFeel);
    state.trail_config.auto_calibrate_ka_enable = false;
    state.trail_online_id_output = crate::trail::OnlineIdOutput {
        r_pack_valid: true,
        r_s_valid: true,
        r_pack_ohm: 5.0,
        r_s_est_ohm: 2.5,
        ..crate::trail::OnlineIdOutput::default()
    };

    let hw = state.trail_hardware_headroom_input();
    assert_f32_eq!(hw.r_pack.as_ohms(), state.trail_config.r_pack_default_ohm);
    assert_f32_eq!(
        hw.foc_motor_r.as_ohms(),
        state.motor_config.foc_motor_r.as_ohms()
    );

    // Ticking while auto_calibrate_ka_enable is false clears stale `trail_online_id_output` immediately.
    state.refresh_imu_runtime_state(&firmware.imu(), TimestampTicks::from_ticks(1_000));
    assert_eq!(
        state.trail_online_id_output,
        crate::trail::OnlineIdOutput::default()
    );
}

#[test]
fn deferred_trail_config_write_in_flight_blocks_ready_engagement() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_imu_ready(true);
    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    let mut next_cfg = calibrated_trail_config(TrailMode::TrailFeel);
    next_cfg.calibration_id = 55;
    let prepared =
        state.prepare_trail_config_update(&next_cfg.encode(), TimestampTicks::from_ticks(1_000));
    assert_eq!(prepared.config.calibration_id, 55);
    assert_eq!(
        prepared.disposition,
        crate::package::state::TrailConfigUpdateDisposition::AppliedInMemoryOnly
    );
    state
        .all_data_payloads
        .set_ride_state(crate::protocol::FloatOutBoyRideState::new(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
            crate::protocol::FloatOutBoySetpointAdjustment::None,
            crate::protocol::FloatOutBoyStopCondition::None,
        ));
    assert!(state.deferred_trail_config_persistence_ready(TimestampTicks::from_ticks(7_000)));
    let pending = state
        .begin_deferred_trail_config_persistence(TimestampTicks::from_ticks(7_000))
        .expect("deferred write must start after settle delay");
    assert!(state.config_persistence_blocks_engagement());

    let engage_adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        engage_adc,
        engage_adc,
        TimestampTicks::from_ticks(7_020),
    );
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );

    state.finish_trail_config_persistence(&pending, true, TimestampTicks::from_ticks(7_020));
    assert!(!state.config_persistence_blocks_engagement());
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        engage_adc,
        engage_adc,
        TimestampTicks::from_ticks(7_040),
    );
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
}

#[test]
fn trail_feel_reversestop_engages_legacy_control_without_trail_output() {
    let sample = crate::package::test_support::stationary_imu_sample(Angle::from_degrees(3.0));
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let reverse_fw = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(-1_000.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(-2.5)),
            TotalMotorCurrent::new(Current::from_amps(-15.0)),
            InputCurrent::new(Current::from_amps(6.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(-0.2)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(-15.0)))
        .with_signed_trip_distance(vescpkg_rs::SignedTripDistance::new(
            vescpkg_rs::Distance::from_meters(-0.03),
        ))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    reverse_fw.set_imu_ready(true);
    let mut rev_state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    let mut cfg_bytes = rev_state.serialized_config;
    assert!(cfg_bytes.editor().set(
        crate::config::FloatOutBoyFaultConfig::REVERSESTOP_FIELD,
        true
    ));
    assert!(rev_state.store_serialized_config(cfg_bytes.as_bytes()));
    rev_state.refresh_motor_config_runtime_state(&reverse_fw.telemetry(), reverse_fw.settings());
    rev_state.trail_config = TrailConfigV1 {
        ff_load_gain: 0.0,
        ff_hit_gain: 0.0,
        gains_enable: false,
        ..calibrated_trail_config(TrailMode::TrailFeel)
    };
    rev_state.trail_active_config = rev_state.trail_config;
    let _ = tick_float_out_boy_main_thread_with(
        &mut rev_state,
        &reverse_fw.telemetry(),
        &reverse_fw.imu(),
        &reverse_fw.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_000),
    );
    assert_eq!(
        rev_state
            .all_data_payloads()
            .ride_state()
            .setpoint_adjustment(),
        crate::protocol::FloatOutBoySetpointAdjustment::ReverseStop
    );
    for step in 0_u32..5 {
        rev_state.handle_imu_control_sample_with_inputs(
            sample,
            Angle::from_degrees(3.0),
            Angle::ZERO,
            &reverse_fw.motor(),
            TimestampTicks::from_ticks(1_002 + step * 2),
        );
    }
    assert_f32_eq!(rev_state.trail_allocator_output.i_ff_granted.as_amps(), 0.0);
    assert_f32_eq!(rev_state.trail_setpoint_output.theta_load.as_degrees(), 0.0);
    let rev_cmd = reverse_fw.commanded_current().current().as_amps();
    assert!(rev_cmd.abs() > 5.0);
}

#[test]
fn trail_feel_bumpless_config_update_preserves_feedback_ema() {
    let sample = crate::package::test_support::stationary_imu_sample(Angle::from_degrees(3.0));
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let firmware = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_200.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.0)),
            TotalMotorCurrent::new(Current::from_amps(15.0)),
            InputCurrent::new(Current::from_amps(8.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(15.0)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    firmware.set_imu_ready(true);

    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    let base_cfg = TrailConfigV1 {
        ff_load_gain: 0.0,
        ff_hit_gain: 0.0,
        gains_enable: false,
        ..calibrated_trail_config(TrailMode::TrailFeel)
    };
    let _ = state.prepare_trail_config_update(&base_cfg.encode(), TimestampTicks::from_ticks(990));
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_000),
    );

    let mut pre_cmd = 0.0_f32;
    for step in 0_u32..10 {
        state.handle_imu_control_sample_with_inputs(
            sample,
            Angle::from_degrees(3.0),
            Angle::ZERO,
            &firmware.motor(),
            TimestampTicks::from_ticks(1_002 + step * 2),
        );
        pre_cmd = firmware.commanded_current().current().as_amps();
    }
    assert!(pre_cmd.abs() > 5.0);

    // Update gains config mid-ride; first IMU tick after main refresh must not sag toward zero.
    let active_cfg = TrailConfigV1 {
        gains_enable: true,
        ..base_cfg
    };
    let _ =
        state.prepare_trail_config_update(&active_cfg.encode(), TimestampTicks::from_ticks(1_030));
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_040),
    );
    state.handle_imu_control_sample_with_inputs(
        sample,
        Angle::from_degrees(3.0),
        Angle::ZERO,
        &firmware.motor(),
        TimestampTicks::from_ticks(1_042),
    );
    let handoff_cmd = firmware.commanded_current().current().as_amps();
    assert!(state.trail_allocator_output.emitted_motor.as_amps().abs() > 0.0);
    assert!(
        handoff_cmd * pre_cmd > 0.0 && (handoff_cmd - pre_cmd).abs() <= pre_cmd.abs() * 0.25,
        "expected signed bumpless handoff from {pre_cmd} A, got {handoff_cmd} A"
    );
}

#[test]
fn async_trail_config_update_while_running_defers_imu_handoff_until_main_refresh() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.5)),
            TotalMotorCurrent::new(Current::from_amps(12.0)),
            InputCurrent::new(Current::from_amps(6.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(12.0)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    firmware.set_imu_ready(true);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let sample = crate::package::test_support::stationary_imu_sample(Angle::from_degrees(3.0));

    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    let initial = calibrated_trail_config(TrailMode::TrailFeel);
    let _ = state.prepare_trail_config_update(&initial.encode(), TimestampTicks::from_ticks(999));
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_000),
    );
    assert_eq!(state.trail_active_config, initial);

    // Mid-ride parameter update must wait for main refresh before altering active IMU config.
    let tuned = TrailConfigV1 {
        gains_enable: false,
        ff_load_gain: 0.0,
        ..initial
    };
    let _ = state.prepare_trail_config_update(&tuned.encode(), TimestampTicks::from_ticks(1_030));
    assert!(!state.trail_config.gains_enable);
    assert!(state.trail_active_config.gains_enable);
    assert_ne!(
        state.trail_active_config_revision,
        state.trail_config_revision
    );
    state.handle_imu_control_sample_with_inputs(
        sample,
        Angle::from_degrees(3.0),
        Angle::ZERO,
        &firmware.motor(),
        TimestampTicks::from_ticks(1_032),
    );
    assert!(state.trail_active_config.gains_enable);
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_040),
    );
    assert_eq!(state.trail_active_config, tuned);
    assert_eq!(
        state.trail_active_config_revision,
        state.trail_config_revision
    );
}

#[test]
fn regression_session_info_startup_race_and_parked_retry_backoff() {
    use crate::package::test_support::sample_all_data_payloads_with_ride_state;
    use crate::protocol::FloatOutBoyMode;
    use float_out_boy_protocol::trail_telemetry::TRAIL_GATE_CONFIG_PERSIST_FAILED;

    let _firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    let mut next_cfg = TrailConfigV1::DEFAULT;
    next_cfg.load_gain_up_deg_per_m_s2 = 1.5;
    next_cfg.calibration_id = 777;
    let _ =
        state.prepare_trail_config_update(&next_cfg.encode(), TimestampTicks::from_ticks(1_000));
    assert_eq!(state.trail_session_info().mode, TrailMode::TrailFeel);
    assert_eq!(state.trail_session_info().calibration_id, 0);

    let mut race_state = FloatOutBoyPackageState::default();
    let stale_loaded = vescpkg_rs::test_support::with_firmware_effects(load_companion_trail_config);
    let startup_rev = race_state.trail_config_revision();
    let mut command_cfg = TrailConfigV1::DEFAULT;
    command_cfg.calibration_id = 4242;
    let _ = race_state
        .prepare_trail_config_update(&command_cfg.encode(), TimestampTicks::from_ticks(100));
    assert!(!race_state.apply_persisted_trail_config_if_current(&stale_loaded, startup_rev));
    assert_eq!(race_state.trail_config().calibration_id, 4242);

    let mut retry_state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    let _ = retry_state
        .prepare_trail_config_update(&next_cfg.encode(), TimestampTicks::from_ticks(10_000));
    retry_state.all_data_payloads.set_ride_state(
        retry_state
            .all_data_payloads
            .ride_state()
            .with_run_state(FloatOutBoyRunState::Ready),
    );
    retry_state
        .disengage_ticks
        .restart(TimestampTicks::from_ticks(10_000));
    let t0 = TimestampTicks::from_ticks(30_000);
    let initial = retry_state
        .begin_deferred_trail_config_persistence(t0)
        .expect("initial deferred attempt");
    retry_state.finish_trail_config_persistence(&initial, false, t0);
    assert!(!retry_state.is_trail_config_persist_failed());
    assert!(
        !retry_state.deferred_trail_config_persistence_ready(TimestampTicks::from_ticks(40_000))
    );
    for attempt in 0..3_u32 {
        let t_retry = TimestampTicks::from_ticks(55_000 + attempt * 25_000);
        assert!(retry_state.deferred_trail_config_persistence_ready(t_retry));
        let retry_cfg = retry_state
            .begin_deferred_trail_config_persistence(t_retry)
            .expect("retry attempt");
        retry_state.finish_trail_config_persistence(&retry_cfg, false, t_retry);
    }
    assert!(retry_state.is_trail_config_persist_failed());
    assert!(
        !retry_state.deferred_trail_config_persistence_ready(TimestampTicks::from_ticks(200_000))
    );
    retry_state.record_trail_tick_telemetry(&crate::trail::TrailControlCompensationSnapshot {
        config_persist_failed: retry_state.is_trail_config_persist_failed(),
        ..crate::trail::TrailControlCompensationSnapshot::default()
    });
    let snap = retry_state.take_trail_telemetry_snapshot(TimestampTicks::from_ticks(200_000));
    assert!(snap.gate_mask.contains(TRAIL_GATE_CONFIG_PERSIST_FAILED));
}

#[test]
fn regression_bms_stale_hv_and_pushback_zero_slew() {
    use crate::package::test_support::sample_all_data_payloads_with_ride_state;
    use crate::protocol::{
        FloatOutBoyMode, FloatOutBoySetpointAdjustment, FloatOutBoyWheelSlipState,
    };
    use vescpkg_rs::*;

    let mut bms_state = FloatOutBoyPackageState::default();
    let mut bms_cfg = *crate::config::FloatOutBoyConfigImage::defaults().as_bytes();
    bms_cfg[190] = 1;
    assert!(bms_state.store_serialized_config(&bms_cfg));
    let hv_sample = vescpkg_rs::BmsSample::try_from_telemetry(4.0, 4.4, 4, 25, 30, 4.0).unwrap();
    bms_state.bms.record_sample(hv_sample);
    bms_state.refresh_bms_runtime_state(TimestampTicks::from_ticks(0));
    assert!(bms_state.bms.is_hv_alert_active());
    bms_state.refresh_bms_runtime_state(TimestampTicks::from_ticks(15_000));
    assert!(bms_state.bms.is_hv_alert_active());
    let ok_sample = vescpkg_rs::BmsSample::try_from_telemetry(4.0, 4.1, 4, 25, 30, 0.0).unwrap();
    bms_state.bms.record_sample(ok_sample);
    bms_state.refresh_bms_runtime_state(TimestampTicks::from_ticks(16_000));
    assert!(!bms_state.bms.is_hv_alert_active());

    let mut bad_speed = crate::config::FloatOutBoyConfigImage::defaults();
    assert!(bad_speed.write_payload_bytes(47, &(-100_i16).to_be_bytes()));
    assert!(crate::config::FloatOutBoyConfigImage::from_serialized(bad_speed.as_bytes()).is_none());
    let mut bad_lv_speed = crate::config::FloatOutBoyConfigImage::defaults();
    assert!(bad_lv_speed.write_payload_bytes(53, &(3100_i16).to_be_bytes()));
    assert!(
        crate::config::FloatOutBoyConfigImage::from_serialized(bad_lv_speed.as_bytes()).is_none()
    );

    let slip_fw = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.5)),
            TotalMotorCurrent::new(Current::from_amps(12.0)),
            InputCurrent::new(Current::from_amps(6.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.96)),
        )
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(85.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    slip_fw.set_imu_ready(true);
    let mut pb_state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    assert!(
        pb_state
            .serialized_config
            .write_payload_bytes(47, &0_i16.to_be_bytes())
    );
    assert!(
        pb_state
            .serialized_config
            .write_payload_bytes(58, &0_i16.to_be_bytes())
    );
    pb_state.refresh_motor_config_runtime_state(&slip_fw.telemetry(), slip_fw.settings());
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let _ = tick_float_out_boy_main_thread_with(
        &mut pb_state,
        &slip_fw.telemetry(),
        &slip_fw.imu(),
        &slip_fw.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_020),
    );
    assert!(pb_state.runtime_board_setpoint.as_degrees() > 0.0);
    pb_state.motor_config.duty_max_with_margin =
        DutyCycleLimit::new(Ratio::from_ratio_const(0.001));
    pb_state
        .wheelslip_ticks
        .restart(TimestampTicks::from_ticks(1_039));
    pb_state.all_data_payloads.set_ride_state(
        pb_state
            .all_data_payloads
            .ride_state()
            .with_wheelslip(FloatOutBoyWheelSlipState::Detected)
            .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::PushbackDuty),
    );
    let _ = tick_float_out_boy_main_thread_with(
        &mut pb_state,
        &slip_fw.telemetry(),
        &slip_fw.imu(),
        &slip_fw.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_040),
    );
    assert_eq!(pb_state.runtime_board_setpoint, Angle::ZERO);
}

#[test]
fn regression_flywheel_autostop_led_bar_sync_and_brake_kp_scale() {
    use crate::leds::{
        FloatOutBoyHardwareLedsConfig, FloatOutBoyLedBarConfig, FloatOutBoyLedColor,
        FloatOutBoyLedMode, FloatOutBoyLedStripOrder, FloatOutBoyLedsConfig,
    };
    use crate::package::test_support::{sample_all_data_payloads_with_ride_state, strip_of};
    use crate::protocol::FloatOutBoyMode;
    use vescpkg_rs::*;

    let mut fw_state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Flywheel,
    ));
    fw_state.trigger_data_recorder(true);
    fw_state.prepare_flywheel_restore();
    assert!(
        !fw_state
            .data_recorder
            .flags()
            .contains(vescpkg_rs::DataRecorderFlags::RECORDING)
    );

    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    let mut led_cfg = FloatOutBoyLedsConfig {
        on: true,
        headlights_on: false,
        front: FloatOutBoyLedBarConfig {
            primary_color: FloatOutBoyLedColor::Red,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut renderer = crate::leds::FloatOutBoyLedRenderer::new(hardware, led_cfg, 0.0);
    led_cfg.front.primary_color = FloatOutBoyLedColor::Blue;
    renderer.sync_bar_configs(&led_cfg);
    assert!(renderer.update(
        led_cfg,
        crate::leds::FloatOutBoyLedUpdate {
            run_state: FloatOutBoyRunState::Ready,
            ..Default::default()
        },
        0.5,
    ));

    let brake_fw = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.5)),
            TotalMotorCurrent::new(Current::from_amps(-25.0)),
            InputCurrent::new(Current::from_amps(-10.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.25)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(-25.0)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    brake_fw.set_imu_ready(true);
    let mut brk_state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    let cfg = &mut brk_state.serialized_config;
    assert!(cfg.write_payload_bytes(4, &(100_i16).to_be_bytes()));
    brk_state.trail_config = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        gains_enable: false,
        theta_brake_max_deg: 6.0,
        ..calibrated_trail_config(TrailMode::TrailFeel)
    };
    brk_state.trail_observer_output = crate::trail::ObserverOutput {
        prime_state: crate::trail::ObserverPrimeState::Primed,
        held_dir: 1.0,
        s_v: 1.0,
        confidence: 1.0,
        ..Default::default()
    };
    brk_state.trail_allocator_output.feedback_ema_motor =
        crate::trail::MotorCurrent::from_amps(-25.0);
    brk_state.refresh_motor_config_runtime_state(&brake_fw.telemetry(), brake_fw.settings());
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let mut dt_ticks = 2_000_u32;
    for _ in 0..80 {
        dt_ticks += 20;
        let _ = tick_float_out_boy_main_thread_with(
            &mut brk_state,
            &brake_fw.telemetry(),
            &brake_fw.imu(),
            &brake_fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(dt_ticks),
        );
    }
    assert!(brk_state.trail_brake_output.theta_brake.as_degrees() <= 0.501);
}
