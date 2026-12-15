use super::FloatOutBoyPackageState;
use crate::beeper::FloatOutBoyBeeperLevel;
use crate::package::test_support::FloatOutBoyAppDataTestExt;
use crate::package::test_support::{
    FloatOutBoyConfigTestBytes, balance_filter_with_pitch, collect_beeper_ticks,
    default_float_out_boy_config_bytes, edit_config, editable_config_from_state,
    run_stationary_imu_tick, sample_all_data_payloads_with_ride_state,
    tick_float_out_boy_state_and_handle_packet,
};
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAllDataPayloads, FloatOutBoyAppDataCommand,
    FloatOutBoyBeepReason, FloatOutBoyChargingState, FloatOutBoyFootpadSample,
    FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRealtimeRuntimeSetpoints,
    FloatOutBoyRideState, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyWheelSlipState,
};
use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{BmsSample, BmsTemperature};

use std::cell::Cell;
use std::vec::Vec;

#[test]
fn startup_expires_disengage_epoch_one_minute_like_fixed_refloat() {
    let now = SystemInstant::from_ticks(1_000_000);
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    state.initialize_time_epochs(now);

    assert_eq!(state.engage_ticks.started(), now);
    assert_eq!(
        state.disengage_ticks.started(),
        SystemInstant::from_ticks(now.as_ticks().wrapping_sub(600_000))
    );
    assert_eq!(state.idle_ticks.started(), now);
}

#[test]
fn startup_epoch_also_controls_bms_connection_grace_like_refloat() {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    enable_bms(&mut state);
    state.initialize_time_epochs(SystemInstant::from_ticks(10_000));

    state.refresh_bms_runtime_state(SystemInstant::from_ticks(60_001));

    assert_eq!(
        state.bms_faults_for_test(),
        vescpkg_rs::BmsFaults::CONNECTION
    );
}

#[test]
fn startup_ready_gate_refreshes_imu_attitude_like_float_out_boy() {
    let app_data = SystemInstant::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        Angle::from_radians(0.25),
        Angle::from_radians(-0.125),
        Angle::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );
    assert_f32_eq!(payloads.roll().as_radians(), 0.25);
    assert_f32_eq!(payloads.pitch().as_radians(), -0.125);
}

#[test]
fn startup_ready_above_low_voltage_margin_schedules_one_long_beep_like_float_out_boy() {
    let telemetry = FirmwareTest::new()
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(60.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s battery"));
    telemetry.set_imu_ready(true);
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    enable_beeper(&mut state);

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        SystemInstant::from_ticks(0),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let changes = collect_beeper_ticks(&mut state, 1..=900);

    assert_eq!(
        changes,
        [
            (1, FloatOutBoyBeeperLevel::Low),
            (26, FloatOutBoyBeeperLevel::Low),
            (52, FloatOutBoyBeeperLevel::High),
            (78, FloatOutBoyBeeperLevel::Low),
        ]
    );
}

#[test]
fn startup_ready_below_low_voltage_margin_reports_low_battery_and_beeps_twice() {
    let telemetry = FirmwareTest::new()
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(58.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s battery"));
    telemetry.set_imu_ready(true);
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    enable_beeper(&mut state);

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        SystemInstant::from_ticks(0),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    assert_eq!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::LowBattery
    );
    let changes = collect_beeper_ticks(&mut state, 1..=1_500);
    assert_eq!(
        changes,
        [
            (1, FloatOutBoyBeeperLevel::Low),
            (26, FloatOutBoyBeeperLevel::Low),
            (52, FloatOutBoyBeeperLevel::High),
            (78, FloatOutBoyBeeperLevel::Low),
            (104, FloatOutBoyBeeperLevel::High),
            (130, FloatOutBoyBeeperLevel::Low),
        ]
    );
}

#[test]
fn startup_ready_beep_count_truncates_and_caps_voltage_deficit_like_float_out_boy() {
    let warning_threshold = Voltage::from_volts(59.0);
    let cases = [
        (Voltage::from_volts(60.0), 1),
        (Voltage::from_volts(58.9), 1),
        (Voltage::from_volts(58.0), 2),
        (Voltage::from_volts(57.0), 3),
        (Voltage::from_volts(56.0), 4),
        (Voltage::from_volts(55.0), 5),
        (Voltage::from_volts(54.0), 6),
        (Voltage::from_volts(53.0), 7),
        (Voltage::from_volts(40.0), 7),
    ];

    for (battery_voltage, expected) in cases {
        assert_eq!(
            super::imu_runtime::startup_ready_beep_count(warning_threshold, battery_voltage),
            expected,
            "battery voltage: {battery_voltage:?}"
        );
    }
}

#[test]
fn startup_balance_filter_uses_firmware_orientation_like_float_out_boy_data_init() {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.initialize_balance_filter(ImuOrientation::from_quaternion(
        ImuQuaternion::from_components(
            ImuQuaternionW::new(0.995_004_2),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(0.099_833_42),
            ImuQuaternionZ::new(0.0),
        ),
    ));

    assert!((state.balance_filter.pitch().as_radians() - 0.2).abs() < 1.0e-5);
}

#[test]
fn startup_ready_gate_does_not_engage_active_footpads_until_next_loop() {
    let app_data = SystemInstant::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Startup,
        FloatOutBoyMode::Normal,
    ));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    // C map: `STATE_STARTUP` sets READY and breaks at
    // `third_party/float-out-boy/src/main.c:833-852`; READY engagement cannot run
    // until the next main-loop iteration.
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready,
    );
}

#[test]
fn startup_ready_resets_runtime_vars_like_float_out_boy() {
    let app_data = SystemInstant::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        Angle::from_radians(0.0),
        Angle::from_radians(0.25),
        Angle::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::from_radians(1.2)));
    state.balance_loop.pid.integral_torque = state
        .motor_torque_constant()
        .torque_from_motor_current(MotorCurrent::new(Current::from_amps(8.0)));
    state.balance_loop.pid.kp_brake_scale = PidScale::new(0.2);
    state.balance_loop.pid.kp2_brake_scale = PidScale::new(0.3);
    state.balance_loop.pid.kp_accel_scale = PidScale::new(0.4);
    state.balance_loop.pid.kp2_accel_scale = PidScale::new(0.5);

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );
    // Float Out Boy calls `reset_runtime_vars(d)` before READY at
    // `third_party/float-out-boy/src/main.c:833-837`; reset clears
    // `balance_current` at `third_party/float-out-boy/src/main.c:246`, resets
    // module setpoints at `third_party/float-out-boy/src/main.c:239-244`, then
    // seeds only the board setpoint from balance pitch at
    // `third_party/float-out-boy/src/main.c:249-252`.
    assert_f32_eq!(payloads.balance_current().current().as_amps(), 0.0);
    assert_f32_eq!(payloads.booster_torque().as_newton_meters(), 0.0);
    assert_eq!(
        state
            .motor_torque_constant()
            .motor_current_from_torque(state.balance_loop.pid.integral_torque)
            .current(),
        Current::ZERO
    );
    assert_eq!(state.balance_loop.pid.kp_brake_scale, PidScale::new(1.0));
    assert_eq!(state.balance_loop.pid.kp2_brake_scale, PidScale::new(1.0));
    assert_eq!(state.balance_loop.pid.kp_accel_scale, PidScale::new(1.0));
    assert_eq!(state.balance_loop.pid.kp2_accel_scale, PidScale::new(1.0));
    let expected_startup_setpoint = Angle::from_radians(1.2).as_degrees();
    assert!((payloads.setpoints().board().as_degrees() - expected_startup_setpoint).abs() < 0.0001);
    for setpoint in [
        payloads.setpoints().atr(),
        payloads.setpoints().brake_tilt(),
        payloads.setpoints().torque_tilt(),
        payloads.setpoints().turn_tilt(),
        payloads.setpoints().remote(),
    ] {
        assert_f32_eq!(setpoint.as_degrees(), 0.0);
    }
}

#[test]
fn disabled_config_applies_before_startup_ready_like_float_out_boy() {
    let app_data = SystemInstant::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut incoming = default_float_out_boy_config_bytes();
    incoming.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
            true
        ));
    });
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    assert!(state.store_serialized_config(&incoming));
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    // Upstream `configure(d)` applies `disabled` before the control-loop
    // startup gate at `third_party/float-out-boy/src/main.c:184-190`; `state_set_disabled` forces
    // `STATE_DISABLED` at `third_party/float-out-boy/src/state.c:41-47`, so `third_party/float-out-boy/src/main.c:833-838`
    // cannot promote STARTUP to READY in this configuration.
    assert!(editable_config_from_state(&state).metadata().disabled());
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Disabled,
    );
}

#[test]
fn ready_engage_resets_runtime_vars_like_float_out_boy() {
    let app_data = SystemInstant::from_ticks(0);
    let telemetry = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_000.0)),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.5)),
    );
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let bindings = telemetry.motor();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    let mut state =
        FloatOutBoyPackageState::new(payloads.with_balance_pitch(Angle::from_radians(0.05)));
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::from_radians(0.05)));
    state.balance_loop.pid.integral_torque = state
        .motor_torque_constant()
        .torque_from_motor_current(MotorCurrent::new(Current::from_amps(8.0)));
    state.balance_loop.pid.kp_brake_scale = PidScale::new(0.2);
    state.balance_loop.pid.kp2_brake_scale = PidScale::new(0.3);
    state.balance_loop.pid.kp_accel_scale = PidScale::new(0.4);
    state.balance_loop.pid.kp2_accel_scale = PidScale::new(0.5);

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let payloads = state.all_data_payloads();
    let ride_state = payloads.ride_state();
    // Upstream `engage(d)` calls `reset_runtime_vars(d)` before
    // `state_engage(d)` at `third_party/float-out-boy/src/main.c:263-270`, then
    // breaks out of the READY branch without running the RUNNING
    // balance-current loop.
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Running);
    assert_f32_eq!(payloads.balance_current().current().as_amps(), 0.0);
    assert_f32_eq!(payloads.booster_torque().as_newton_meters(), 0.0);
    let expected_engage_setpoint = Angle::from_radians(0.05).as_degrees();
    assert_f32_eq!(
        payloads.setpoints().board().as_degrees(),
        expected_engage_setpoint
    );
    for setpoint in [
        payloads.setpoints().atr(),
        payloads.setpoints().brake_tilt(),
        payloads.setpoints().torque_tilt(),
        payloads.setpoints().turn_tilt(),
        payloads.setpoints().remote(),
    ] {
        assert_f32_eq!(setpoint.as_degrees(), 0.0);
    }
    assert_eq!(
        state
            .motor_torque_constant()
            .motor_current_from_torque(state.balance_loop.pid.integral_torque)
            .current(),
        Current::ZERO
    );
    assert_eq!(state.balance_loop.pid.kp_brake_scale, PidScale::new(1.0));
    assert_eq!(state.balance_loop.pid.kp2_brake_scale, PidScale::new(1.0));
    assert_eq!(state.balance_loop.pid.kp_accel_scale, PidScale::new(1.0));
    assert_eq!(state.balance_loop.pid.kp2_accel_scale, PidScale::new(1.0));
    assert_eq!(
        state.motor_kinematics.0.average(),
        vescpkg_rs::RpmPerSecond::ZERO
    );
    assert_eq!(
        payloads.duty_cycle(),
        DutyCycle::new(SignedRatio::from_ratio_const(0.0))
    );
    assert!(!state.apply_requested_motor_current(&bindings));
}

#[test]
fn ready_normal_charging_does_not_engage_like_float_out_boy_can_engage() {
    let app_data = SystemInstant::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    let charging_state = payloads
        .ride_state()
        .with_charging(FloatOutBoyChargingState::Charging);
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_balance_pitch(Angle::from_radians(0.05))
            .with_ride_state(charging_state),
    );

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    // Upstream `can_engage(d)` rejects charging state before checking
    // footpads at `third_party/float-out-boy/src/main.c:328-331`.
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(ride_state.charging(), FloatOutBoyChargingState::Charging);
}

#[test]
fn motor_payload_refreshes_like_float_out_boy_motor_data_update() {
    let app_data = SystemInstant::from_ticks(0);
    let telemetry = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1234.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(5.5)),
            TotalMotorCurrent::new(Current::from_amps(12.25)),
            InputCurrent::new(Current::from_amps(4.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(-0.375)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(-6.75)));
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.reconfigure_active_config();

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::GetAllData.id(),
            0,
        ],
    ));

    let payloads = state.all_data_payloads();
    assert_f32_eq!(
        payloads
            .electrical_speed()
            .rpm()
            .as_revolutions_per_minute(),
        1234.0
    );
    assert_f32_eq!(payloads.vehicle_speed().speed().as_meters_per_second(), 5.5);
    assert_f32_eq!(payloads.motor_current().current().as_amps(), 12.25);
    assert_f32_eq!(
        payloads.directional_motor_current().current().as_amps(),
        -6.75
    );
    let normalized_frequency = 5.0 / 500.0;
    let k = vescpkg_rs::tan(core::f32::consts::PI * normalized_frequency);
    let first_filtered_sample = -6.75 * k * k / (1.0 + k / 0.707 + k * k);
    assert!(
        (payloads.filtered_motor_current().current().as_amps() - first_filtered_sample).abs()
            < 0.0001
    );
    let alpha = vescpkg_rs::ema_alpha(Frequency::from_hertz(1.0), SampleRate::from_hertz(500.0));
    assert_f32_eq!(payloads.battery_current().current().as_amps(), 4.0 * alpha);
    assert_f32_eq!(payloads.duty_cycle().ratio().as_ratio(), 0.375 * alpha);
}

#[test]
fn foc_id_current_refreshes_like_float_out_boy_all_data() {
    // Float Out Boy v1.2.1 encodes `fabsf(VESC_IF->foc_get_id()) * 3` for
    // compact all-data at `third_party/float-out-boy/src/main.c:1364-1368`.
    let now = SystemInstant::from_ticks(0);
    let telemetry =
        FirmwareTest::new().with_d_axis_current(Some(DCurrent::new(Current::from_amps(-4.0))));
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.refresh_runtime_state(&telemetry.telemetry(), &imu, now);

    let mut packet = Vec::new();
    let mut now = || now;
    let mut reply = |bytes: &[u8]| {
        packet.extend_from_slice(bytes);
        true
    };
    assert!(state.dispatch_app_data_packet_with_runtime(
        &telemetry.telemetry(),
        &imu,
        &mut now,
        &mut reply,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::GetAllData.id(),
            0,
        ],
    ));

    let payloads = state.all_data_payloads();
    assert_f32_eq!(
        payloads
            .foc_id_current()
            .expect("measured Id current")
            .current()
            .as_amps(),
        -4.0
    );
    assert_eq!(packet[33], 12);
}

fn running_runtime_fixture() -> (SystemInstant, FirmwareTest, FloatOutBoyPackageState) {
    // C map: this fixture shapes the RUNNING loop's cached runtime state the
    // same way Float Out Boy refreshes it before balance-current and motor-control math.
    let now = SystemInstant::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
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
            .with_balance_current(MotorCurrent::new(Current::from_amps(4.75)))
            .with_balance_pitch(Angle::from_degrees(1.0))
            .with_setpoints(setpoints)
            .with_booster_torque(MotorTorque::ZERO),
    );
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::from_degrees(1.0)));

    (now, telemetry, state)
}

fn ready_bms_fixture() -> (FirmwareTest, FloatOutBoyPackageState) {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    let state = FloatOutBoyPackageState::new(payloads.with_footpad(FloatOutBoyFootpadSample::new(
        Voltage::ZERO,
        Voltage::ZERO,
        FloatOutBoyFootpadState::None,
    )));

    (telemetry, state)
}

#[test]
fn running_enters_reverse_stop_from_reverse_distance_like_refloat() {
    let app_data = SystemInstant::from_ticks(0);
    let telemetry = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(-500.0)),
            VehicleSpeed::new(Speed::ZERO),
            TotalMotorCurrent::new(Current::ZERO),
            InputCurrent::new(Current::ZERO),
            DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
        )
        .with_signed_trip_distance(SignedTripDistance::new(Distance::from_meters(-0.03)));
    telemetry.set_imu_ready(true);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyFaultConfig::REVERSESTOP_FIELD,
            true
        ));
    });

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    // Refloat starts reverse-stop after more than two approximate motor steps
    // of reverse travel.
    assert_eq!(
        state.all_data_payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::ReverseStop,
    );
}

#[test]
fn reverse_erpm_without_distance_does_not_enter_refloat_reverse_stop() {
    let app_data = SystemInstant::from_ticks(0);
    let telemetry = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(-1_000.0)),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
    );
    telemetry.set_imu_ready(true);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyFaultConfig::REVERSESTOP_FIELD,
            true
        ));
    });

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None,
    );
}

fn running_protective_pushback_fixture(
    duty_ratio: SignedRatio,
    motor_erpm: Rpm,
    adjustment: FloatOutBoySetpointAdjustment,
    input_voltage: InputVoltage,
) -> (SystemInstant, FirmwareTest, FloatOutBoyPackageState) {
    let app_data = SystemInstant::from_ticks(0);
    let duty_cycle = DutyCycle::new(duty_ratio);
    let telemetry = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(motor_erpm),
            VehicleSpeed::new(Speed::from_meters_per_second(0.0)),
            TotalMotorCurrent::new(Current::from_amps(0.0)),
            InputCurrent::new(Current::from_amps(0.0)),
            duty_cycle,
        )
        .with_input_voltage(input_voltage)
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s battery"));
    telemetry.set_imu_ready(true);
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let ride_state = payloads.ride_state().with_setpoint_adjustment(adjustment);
    let board_setpoint = match adjustment {
        FloatOutBoySetpointAdjustment::Centering => Angle::from_degrees(1.0),
        FloatOutBoySetpointAdjustment::PushbackDuty => Angle::from_degrees(5.0),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
        | FloatOutBoySetpointAdjustment::PushbackLowVoltage
        | FloatOutBoySetpointAdjustment::PushbackTemperature => Angle::from_degrees(8.0),
        _ => Angle::ZERO,
    };
    let board_setpoint = if motor_erpm.is_negative() {
        -board_setpoint
    } else {
        board_setpoint
    };
    let setpoints = payloads.setpoints().with_board(board_setpoint);
    let state = FloatOutBoyPackageState::new(
        payloads
            .with_ride_state(ride_state)
            .with_setpoints(setpoints)
            .with_duty_cycle(duty_cycle),
    );

    (app_data, telemetry, state)
}

fn running_speed_or_sag_fixture(
    input_voltage: InputVoltage,
    directional_current: DirectionalMotorCurrent,
    vehicle_speed: VehicleSpeed,
) -> (SystemInstant, FirmwareTest, FloatOutBoyPackageState) {
    let motor_erpm = Rpm::from_revolutions_per_minute(1_000.0);
    let duty_cycle = DutyCycle::new(SignedRatio::from_ratio_const(0.10));
    let (now, telemetry, state) = running_protective_pushback_fixture(
        duty_cycle.ratio(),
        motor_erpm,
        FloatOutBoySetpointAdjustment::None,
        input_voltage,
    );
    let telemetry = telemetry
        .with_runtime_motor(
            ElectricalSpeed::new(motor_erpm),
            vehicle_speed,
            TotalMotorCurrent::new(Current::ZERO),
            InputCurrent::new(Current::ZERO),
            duty_cycle,
        )
        .with_directional_motor_current(directional_current);
    (now, telemetry, state)
}

#[test]
fn running_input_tilt_ramps_remote_and_board_setpoints_like_float_out_boy() {
    let (now, telemetry, mut state) = running_speed_or_sag_fixture(
        InputVoltage::new(Voltage::from_volts(72.0)),
        DirectionalMotorCurrent::new(Current::ZERO),
        VehicleSpeed::new(Speed::ZERO),
    );
    state
        .remote_control
        .set_input(SignedRatio::from_ratio_const(0.5));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::INPUT_TILT_ANGLE_LIMIT_FIELD,
            Angle::from_degrees(10.0)
        ));
    });

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let setpoints = state.all_data_payloads().setpoints();
    // Pinned Refloat SmoothSetpoint first step at 500 Hz for a five-degree target.
    let expected = 0.000_089_363_82;
    let remote = setpoints.remote().as_degrees();
    let board = setpoints.board().as_degrees();
    assert!((remote - expected).abs() < 0.000_001, "remote={remote}");
    assert!((board - expected).abs() < 0.000_001, "board={board}");
}

#[test]
fn controller_input_selects_connected_uart_or_ppm_and_applies_deadband_like_float_out_boy() {
    for (remote_type, ppm, uart, expected) in
        [(1, 0.8, 0.6, -0.5), (2, 0.6, 0.8, -0.5), (0, 0.8, 0.8, 0.0)]
    {
        let firmware = FirmwareTest::new();
        firmware.set_ppm_input(
            PpmInput::new(SignedRatio::from_ratio_const(ppm)),
            PpmAge::new(VescSeconds::from_seconds(0.498)),
        );
        firmware.set_remote_input(
            JoystickY::new(SignedRatio::from_ratio_const(uart)),
            RemoteAge::new(VescSeconds::from_seconds(0.4999)),
        );
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        edit_config(&mut state, |config| {
            assert!(config.set(
                crate::config::FloatOutBoyConfigImage::INPUT_TILT_REMOTE_TYPE_FIELD,
                vescpkg_rs::WireByte::new(remote_type)
            ));
            assert!(config.set(
                crate::config::FloatOutBoyConfigImage::INPUT_TILT_DEADBAND_FIELD,
                Ratio::from_ratio_const(0.2)
            ));
            assert!(config.set(
                crate::config::FloatOutBoyConfigImage::INPUT_TILT_INVERT_FIELD,
                true
            ));
        });

        let source = state.controller_input_source();
        let sample = super::remote_control::ControllerInputSnapshot::sample(
            source,
            firmware.inputs(),
            || vescpkg_rs::HighResInstant::from_ticks(0),
        );
        state.refresh_controller_input(sample, SystemInstant::from_ticks(0), VescSeconds::ZERO);

        let actual = state.remote_control.input().as_ratio();
        assert!(
            (actual - expected).abs() < 0.000_001,
            "remote_type={remote_type}, actual={actual}"
        );
    }

    for remote_type in [1, 2] {
        let firmware = FirmwareTest::new();
        firmware.set_ppm_input(
            PpmInput::new(SignedRatio::from_ratio_const(0.8)),
            PpmAge::new(VescSeconds::from_seconds(0.5)),
        );
        firmware.set_remote_input(
            JoystickY::new(SignedRatio::from_ratio_const(0.8)),
            RemoteAge::new(VescSeconds::from_seconds(0.5)),
        );
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        edit_config(&mut state, |config| {
            assert!(config.set(
                crate::config::FloatOutBoyConfigImage::INPUT_TILT_REMOTE_TYPE_FIELD,
                vescpkg_rs::WireByte::new(remote_type)
            ));
        });

        let source = state.controller_input_source();
        let sample = super::remote_control::ControllerInputSnapshot::sample(
            source,
            firmware.inputs(),
            || vescpkg_rs::HighResInstant::from_ticks(0),
        );
        state.refresh_controller_input(sample, SystemInstant::from_ticks(0), VescSeconds::ZERO);

        assert!(state.remote_control.input().as_ratio().abs() < f32::EPSILON);
    }
}

#[test]
fn controller_input_fails_closed_when_the_selected_optional_slot_is_absent() {
    for remote_type in [1, 2] {
        let firmware = FirmwareTest::new();
        firmware.set_remote_supported(remote_type != 1);
        firmware.set_ppm_available(remote_type != 2);
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        edit_config(&mut state, |config| {
            assert!(config.set(
                crate::config::FloatOutBoyConfigImage::INPUT_TILT_REMOTE_TYPE_FIELD,
                vescpkg_rs::WireByte::new(remote_type)
            ));
        });

        let source = state.controller_input_source();
        let sample = super::remote_control::ControllerInputSnapshot::sample(
            source,
            firmware.inputs(),
            || vescpkg_rs::HighResInstant::from_ticks(0),
        );
        state.refresh_controller_input(sample, SystemInstant::from_ticks(0), VescSeconds::ZERO);

        assert_f32_eq!(state.remote_control.input().as_ratio(), 0.0);
    }
}

#[test]
fn controller_input_discards_a_sample_when_its_configured_source_changes() {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::INPUT_TILT_REMOTE_TYPE_FIELD,
            vescpkg_rs::WireByte::new(1)
        ));
    });
    state
        .remote_control
        .set_input(SignedRatio::from_ratio_const(0.8));
    state
        .remote_control
        .set_move_target_for_test(Some(Speed::from_kilometers_per_hour(5.0)));

    let sample = super::remote_control::ControllerInputSnapshot::sample_with(
        super::remote_control::ControllerInputSource::Remote,
        || {
            Some((
                SignedRatio::from_ratio_const(0.8),
                VescSeconds::from_seconds(0.1),
            ))
        },
        || vescpkg_rs::HighResInstant::from_ticks(0),
    );
    assert!(state.remote_control.input().as_ratio() > 0.0);
    assert!(state.remote_control.move_target_for_test().is_some());

    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::INPUT_TILT_REMOTE_TYPE_FIELD,
            vescpkg_rs::WireByte::new(2)
        ));
    });

    state.refresh_controller_input(sample, SystemInstant::from_ticks(0), VescSeconds::ZERO);

    assert_f32_eq!(state.remote_control.input().as_ratio(), 0.0);
    assert_eq!(state.remote_control.move_target_for_test(), None);
}

#[test]
fn controller_input_sample_that_ages_past_timeout_before_commit_is_discarded() {
    let firmware = FirmwareTest::new();
    firmware.set_remote_input(
        JoystickY::new(SignedRatio::from_ratio_const(0.8)),
        RemoteAge::new(VescSeconds::from_seconds(0.4999)),
    );
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::INPUT_TILT_REMOTE_TYPE_FIELD,
            vescpkg_rs::WireByte::new(1)
        ));
    });
    state
        .remote_control
        .set_input(SignedRatio::from_ratio_const(0.6));
    state
        .remote_control
        .set_move_target_for_test(Some(Speed::from_kilometers_per_hour(5.0)));

    let sampled_at = u32::MAX - 100;
    firmware.set_timer_ticks(sampled_at);
    let sample = super::remote_control::ControllerInputSnapshot::sample(
        state.controller_input_source(),
        firmware.inputs(),
        || firmware.clock().high_res_now(),
    );
    firmware.set_timer_ticks(100);
    state.refresh_controller_input(
        sample,
        firmware.clock().now(),
        firmware.clock().high_res_elapsed_since(sample.sampled_at()),
    );

    assert_f32_eq!(state.remote_control.input().as_ratio(), 0.0);
    assert_eq!(state.remote_control.move_target_for_test(), None);
}

#[test]
fn controller_input_expires_when_the_system_timestamp_stalls_between_real_ticks() {
    let firmware = FirmwareTest::new();
    firmware.set_remote_input(
        JoystickY::new(SignedRatio::from_ratio_const(0.8)),
        RemoteAge::new(VescSeconds::from_seconds(0.4999)),
    );
    firmware.set_clock_ticks(20_480_000);
    firmware.set_timer_ticks(1_000);
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::INPUT_TILT_REMOTE_TYPE_FIELD,
            vescpkg_rs::WireByte::new(1)
        ));
    });
    state
        .remote_control
        .set_input(SignedRatio::from_ratio_const(0.6));
    state
        .remote_control
        .set_move_target_for_test(Some(Speed::from_kilometers_per_hour(5.0)));

    let sample = super::remote_control::ControllerInputSnapshot::sample(
        state.controller_input_source(),
        firmware.inputs(),
        || firmware.clock().high_res_now(),
    );
    let system_timestamp = firmware.clock().now();
    firmware.set_timer_ticks(1_100);
    assert_eq!(firmware.clock().now(), system_timestamp);

    state.refresh_controller_input(
        sample,
        firmware.clock().now(),
        firmware.clock().high_res_elapsed_since(sample.sampled_at()),
    );

    assert_f32_eq!(state.remote_control.input().as_ratio(), 0.0);
    assert_eq!(state.remote_control.move_target_for_test(), None);
}

#[test]
fn controller_input_sample_expires_at_the_exact_half_second_boundary() {
    let firmware = FirmwareTest::new();
    firmware.set_remote_input(
        JoystickY::new(SignedRatio::from_ratio_const(0.8)),
        RemoteAge::new(VescSeconds::from_seconds(0.4998)),
    );
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::INPUT_TILT_REMOTE_TYPE_FIELD,
            vescpkg_rs::WireByte::new(1)
        ));
    });
    state
        .remote_control
        .set_input(SignedRatio::from_ratio_const(0.6));
    state
        .remote_control
        .set_move_target_for_test(Some(Speed::from_kilometers_per_hour(5.0)));

    let sample = super::remote_control::ControllerInputSnapshot::sample(
        state.controller_input_source(),
        firmware.inputs(),
        || vescpkg_rs::HighResInstant::from_ticks(0),
    );
    state.refresh_controller_input(
        sample,
        SystemInstant::from_ticks(2),
        VescSeconds::from_seconds(0.0002),
    );

    assert_f32_eq!(state.remote_control.input().as_ratio(), 0.0);
    assert_eq!(state.remote_control.move_target_for_test(), None);
}

#[test]
fn controller_ppm_age_truncation_cannot_keep_input_after_the_timeout() {
    let firmware = FirmwareTest::new();
    firmware.set_ppm_input(
        PpmInput::new(SignedRatio::from_ratio_const(0.8)),
        // The firmware reports PPM age as whole milliseconds. A reported
        // 0.499 s may represent an actual age just under 0.500 s.
        PpmAge::new(VescSeconds::from_seconds(0.499)),
    );
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::INPUT_TILT_REMOTE_TYPE_FIELD,
            vescpkg_rs::WireByte::new(2)
        ));
    });
    state
        .remote_control
        .set_input(SignedRatio::from_ratio_const(0.6));
    state
        .remote_control
        .set_move_target_for_test(Some(Speed::from_kilometers_per_hour(5.0)));

    let sample = super::remote_control::ControllerInputSnapshot::sample(
        state.controller_input_source(),
        firmware.inputs(),
        || firmware.clock().high_res_now(),
    );
    firmware.set_timer_ticks(200);
    state.refresh_controller_input(
        sample,
        firmware.clock().now(),
        firmware.clock().high_res_elapsed_since(sample.sampled_at()),
    );

    assert_f32_eq!(state.remote_control.input().as_ratio(), 0.0);
    assert_eq!(state.remote_control.move_target_for_test(), None);
}

#[test]
fn controller_input_sub_tick_age_rounding_cannot_accept_an_expired_sample() {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::INPUT_TILT_REMOTE_TYPE_FIELD,
            vescpkg_rs::WireByte::new(1)
        ));
    });
    state
        .remote_control
        .set_input(SignedRatio::from_ratio_const(0.6));
    state
        .remote_control
        .set_move_target_for_test(Some(Speed::from_kilometers_per_hour(5.0)));

    let sample = super::remote_control::ControllerInputSnapshot::sample_with(
        super::remote_control::ControllerInputSource::Remote,
        || {
            Some((
                SignedRatio::from_ratio_const(0.8),
                VescSeconds::from_seconds(0.49994),
            ))
        },
        || vescpkg_rs::HighResInstant::from_ticks(0),
    );
    state.refresh_controller_input(
        sample,
        SystemInstant::from_ticks(0),
        VescSeconds::from_seconds(0.00008),
    );

    assert_f32_eq!(state.remote_control.input().as_ratio(), 0.0);
    assert_eq!(state.remote_control.move_target_for_test(), None);
}

#[test]
fn controller_input_sample_anchors_before_reading_firmware_age() {
    let age = Cell::new(VescSeconds::from_seconds(0.1));
    let clock_reads = Cell::new(0);

    let sample = super::remote_control::ControllerInputSnapshot::sample_with(
        super::remote_control::ControllerInputSource::Remote,
        || {
            assert_eq!(clock_reads.get(), 1);
            Some((SignedRatio::from_ratio_const(0.8), age.get()))
        },
        || {
            clock_reads.set(clock_reads.get() + 1);
            age.set(VescSeconds::from_seconds(0.2));
            vescpkg_rs::HighResInstant::from_ticks(0)
        },
    );

    assert_eq!(
        sample.raw_at(VescSeconds::from_seconds(0.299)),
        Some(SignedRatio::from_ratio_const(0.8))
    );
    assert_eq!(sample.raw_at(VescSeconds::from_seconds(0.301)), None);
    assert_eq!(
        sample.sampled_at(),
        vescpkg_rs::HighResInstant::from_ticks(0)
    );
    assert_eq!(clock_reads.get(), 1);
}

#[test]
fn controller_input_sample_ages_from_before_the_firmware_read() {
    let age = Cell::new(VescSeconds::from_seconds(0.4999));
    let firmware = FirmwareTest::new();

    let sample = super::remote_control::ControllerInputSnapshot::sample_with(
        super::remote_control::ControllerInputSource::Remote,
        || {
            firmware.set_timer_ticks(100);
            Some((SignedRatio::from_ratio_const(0.8), age.get()))
        },
        || firmware.clock().high_res_now(),
    );

    assert_eq!(
        sample.sampled_at(),
        vescpkg_rs::HighResInstant::from_ticks(0)
    );
    assert_eq!(
        sample.raw_at(firmware.clock().high_res_elapsed_since(sample.sampled_at())),
        None
    );
}

#[test]
fn controller_input_sample_fails_closed_when_firmware_age_is_unavailable() {
    let clock_ticks = Cell::new(0);
    let clock_reads = Cell::new(0);
    let sample = super::remote_control::ControllerInputSnapshot::sample_with(
        super::remote_control::ControllerInputSource::Remote,
        || None,
        || {
            clock_reads.set(clock_reads.get() + 1);
            clock_ticks.set(30);
            vescpkg_rs::HighResInstant::from_ticks(clock_ticks.get())
        },
    );

    assert_eq!(clock_reads.get(), 1);
    assert_eq!(sample.raw_at(VescSeconds::from_seconds(0.003)), None);
}

#[test]
fn running_nose_angling_changes_the_production_setpoint_like_float_out_boy() {
    let (now, telemetry, mut state) = running_speed_or_sag_fixture(
        InputVoltage::new(Voltage::from_volts(72.0)),
        DirectionalMotorCurrent::new(Current::ZERO),
        VehicleSpeed::new(Speed::ZERO),
    );
    let telemetry = telemetry.with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_000.0)),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.1)),
    );
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::TILTBACK_CONSTANT_ANGLE_FIELD,
            Angle::from_degrees(2.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::TILTBACK_CONSTANT_ERPM_FIELD,
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(500.0))
        ));
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_RATE_FIELD,
            PidScale::new(1.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_MAX_FIELD,
            Angle::from_degrees(3.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::TILTBACK_VARIABLE_ERPM_FIELD,
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_000.0))
        ));
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::NOSE_ANGLING_SPEED_FIELD,
            AngularVelocity::from_degrees_per_second(100.0)
        ));
    });

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let expected = 100.0 / crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE.as_hertz();
    let board = state.all_data_payloads().setpoints().board().as_degrees();
    assert!((board - expected).abs() < 0.000_001, "board={board}");
}

#[test]
fn running_torque_and_atr_update_runtime_setpoints_like_float_out_boy() {
    let (now, telemetry, mut state) = running_speed_or_sag_fixture(
        InputVoltage::new(Voltage::from_volts(72.0)),
        DirectionalMotorCurrent::new(Current::from_amps(30.0)),
        VehicleSpeed::new(Speed::ZERO),
    );
    let telemetry = telemetry
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(3_000.0)),
            VehicleSpeed::new(Speed::ZERO),
            TotalMotorCurrent::new(Current::from_amps(30.0)),
            InputCurrent::new(Current::ZERO),
            DutyCycle::new(SignedRatio::from_ratio_const(0.1)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(30.0)));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_START_CURRENT_FIELD,
            MotorCurrent::new(Current::ZERO)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_STRENGTH_FIELD,
            PidScale::new(0.1)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_ANGLE_LIMIT_FIELD,
            Angle::from_degrees(10.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_FILTER_ON_SPEED_LIMIT_FIELD,
            AngularVelocity::from_degrees_per_second(100.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::ATR_STRENGTH_UP_FIELD,
            PidScale::new(1.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::ATR_STRENGTH_DOWN_FIELD,
            PidScale::new(1.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::ATR_THRESHOLD_UP_FIELD,
            Angle::ZERO
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::ATR_THRESHOLD_DOWN_FIELD,
            Angle::ZERO
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::ATR_FILTER_ON_SPEED_LIMIT_FIELD,
            AngularVelocity::from_degrees_per_second(100.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::ATR_FILTER_OFF_SPEED_LIMIT_FIELD,
            AngularVelocity::from_degrees_per_second(100.0)
        ));
    });

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let setpoints = state.all_data_payloads().setpoints();
    assert!(setpoints.torque_tilt().is_positive());
    assert!(setpoints.atr().is_negative());
}

fn set_protective_ride_state(
    state: &mut FloatOutBoyPackageState,
    mode: FloatOutBoyMode,
    adjustment: FloatOutBoySetpointAdjustment,
    wheelslip: FloatOutBoyWheelSlipState,
) {
    let payloads = state.all_data_payloads();
    let previous = payloads.ride_state();
    let ride_state = FloatOutBoyRideState::new(
        previous.run_state(),
        mode,
        adjustment,
        previous.stop_condition(),
    )
    .with_charging(previous.charging())
    .with_wheelslip(wheelslip)
    .with_darkride(previous.darkride());
    let payloads = payloads.with_ride_state(ride_state);
    state.all_data_payloads = if matches!(mode, FloatOutBoyMode::Flywheel) {
        payloads.with_footpad(FloatOutBoyFootpadSample::new(
            Voltage::ZERO,
            Voltage::ZERO,
            FloatOutBoyFootpadState::None,
        ))
    } else {
        payloads
    };
}

fn settle_motor_acceleration(state: &mut FloatOutBoyPackageState, motor_erpm: Rpm) {
    for _ in 0..255 {
        state
            .motor_kinematics
            .0
            .record(motor_erpm, VescSeconds::from_seconds(1.0 / 720.0));
    }
}

fn tick_running_protective_pushback(
    state: &mut FloatOutBoyPackageState,
    telemetry: &FirmwareTest,
    now: SystemInstant,
) {
    assert!(tick_float_out_boy_state_and_handle_packet(
        state,
        now,
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
}

fn enable_bms(state: &mut FloatOutBoyPackageState) {
    let mut config = default_float_out_boy_config_bytes();
    config[271] = 1;
    assert!(state.store_serialized_config(&config));
}

fn enable_beeper(state: &mut FloatOutBoyPackageState) {
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    state.refresh_config_runtime_state();
}

fn first_beeper_high_tick(state: &mut FloatOutBoyPackageState, limit: usize) -> Option<usize> {
    (1..=limit).find(|_| matches!(state.tick_beeper(), Some(FloatOutBoyBeeperLevel::High)))
}

#[test]
fn running_temperature_warning_uses_float_out_boy_margin_priority_and_long_alert() {
    let cases = [
        (
            MosfetTemperature::new(Temperature::from_degrees_celsius(82.5)),
            MotorTemperature::new(Temperature::from_degrees_celsius(20.0)),
            FloatOutBoyBeepReason::MosfetTemperature,
        ),
        (
            MosfetTemperature::new(Temperature::from_degrees_celsius(20.0)),
            MotorTemperature::new(Temperature::from_degrees_celsius(92.5)),
            FloatOutBoyBeepReason::MotorTemperature,
        ),
        (
            MosfetTemperature::new(Temperature::from_degrees_celsius(82.5)),
            MotorTemperature::new(Temperature::from_degrees_celsius(92.5)),
            FloatOutBoyBeepReason::MosfetTemperature,
        ),
    ];

    for (mosfet_temperature, motor_temperature, expected_reason) in cases {
        let (app_data, telemetry, mut state) = running_protective_pushback_fixture(
            SignedRatio::from_ratio_const(0.0),
            Rpm::from_revolutions_per_minute(1_000.0),
            FloatOutBoySetpointAdjustment::None,
            InputVoltage::new(Voltage::from_volts(72.0)),
        );
        let telemetry = telemetry
            .with_temperature_limit_starts(
                TemperatureLimitStart::new(Temperature::from_degrees_celsius(85.0)),
                TemperatureLimitStart::new(Temperature::from_degrees_celsius(95.0)),
            )
            .with_temperatures(mosfet_temperature, motor_temperature);
        enable_beeper(&mut state);

        tick_running_protective_pushback(&mut state, &telemetry, app_data);

        let payloads = state.all_data_payloads();
        assert_eq!(payloads.beep_reason(), expected_reason);
        assert_eq!(
            payloads.ride_state().setpoint_adjustment(),
            FloatOutBoySetpointAdjustment::None
        );
        assert_eq!(first_beeper_high_tick(&mut state, 52), Some(52));
    }
}

fn record_bms_sample(
    state: &mut FloatOutBoyPackageState,
    cell_low_voltage: Voltage,
    cell_high_voltage: Voltage,
    cell_low_temperature: BmsTemperature,
    cell_high_temperature: BmsTemperature,
    bms_high_temperature: BmsTemperature,
    message_age: VescSeconds,
) {
    state.record_bms_sample(BmsSample::new(
        cell_low_voltage,
        cell_high_voltage,
        cell_low_temperature,
        cell_high_temperature,
        bms_high_temperature,
        message_age,
    ));
}

#[test]
fn running_enters_duty_pushback_above_configured_threshold_like_float_out_boy() {
    let (app_data, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.81),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    // Default Float Out Boy duty pushback targets 5 degrees above 0.80 duty and
    // moves by `duty_pushback_speed / hertz` each loop.
    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackDuty,
    );
    assert_eq!(
        payloads.setpoints().board(),
        state.runtime_duty_pushback_step(),
    );
}

#[test]
fn running_enters_pack_low_voltage_pushback_below_sag_allowance_like_float_out_boy() {
    let (now, telemetry, mut state) = running_speed_or_sag_fixture(
        InputVoltage::new(Voltage::from_volts(51.9)),
        DirectionalMotorCurrent::new(Current::from_amps(40.0)),
        VehicleSpeed::new(Speed::ZERO),
    );

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackLowVoltage
    );
    assert_eq!(payloads.setpoints().board(), Angle::from_degrees(0.002));
    assert_eq!(payloads.beep_reason(), FloatOutBoyBeepReason::LowVoltage);
}

#[test]
fn running_enters_speed_pushback_above_configured_threshold_like_float_out_boy() {
    let (now, telemetry, mut state) = running_speed_or_sag_fixture(
        InputVoltage::new(Voltage::from_volts(72.0)),
        DirectionalMotorCurrent::new(Current::ZERO),
        VehicleSpeed::new(Speed::from_kilometers_per_hour(10.1)),
    );
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::SPEED_PUSHBACK_THRESHOLD_FIELD,
            vescpkg_rs::WireByte::new(10)
        ));
    });

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackSpeed
    );
    assert_eq!(payloads.beep_reason(), FloatOutBoyBeepReason::Speed);
    assert_eq!(
        payloads.setpoints().board(),
        state.runtime_duty_pushback_step()
    );
}

#[test]
fn running_pack_low_voltage_sag_boundaries_match_float_out_boy() {
    for (volts, amps, expected) in [
        (52.0, 40.0, FloatOutBoySetpointAdjustment::None),
        (53.0, 20.0, FloatOutBoySetpointAdjustment::None),
        (
            53.0,
            19.9,
            FloatOutBoySetpointAdjustment::PushbackLowVoltage,
        ),
        (53.9, 5.0, FloatOutBoySetpointAdjustment::None),
        (53.9, 4.9, FloatOutBoySetpointAdjustment::PushbackLowVoltage),
    ] {
        let (now, telemetry, mut state) = running_speed_or_sag_fixture(
            InputVoltage::new(Voltage::from_volts(volts)),
            DirectionalMotorCurrent::new(Current::from_amps(amps)),
            VehicleSpeed::new(Speed::ZERO),
        );

        tick_running_protective_pushback(&mut state, &telemetry, now);
        run_stationary_imu_tick(&mut state, Angle::ZERO);

        assert_eq!(
            state.all_data_payloads().ride_state().setpoint_adjustment(),
            expected,
            "volts={volts}, amps={amps}"
        );
    }
}

#[test]
fn running_pack_sag_clears_existing_low_voltage_pushback_like_float_out_boy() {
    let (now, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.10),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::PushbackLowVoltage,
        InputVoltage::new(Voltage::from_volts(52.0)),
    );
    let telemetry = telemetry
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(40.0)));

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );
    assert_eq!(
        payloads.setpoints().board(),
        Angle::from_degrees(8.0) - state.runtime_tiltback_return_step()
    );
}

#[test]
fn running_speed_pushback_boundaries_direction_and_disable_match_float_out_boy() {
    for (threshold, speed, expected, expected_angle) in [
        (10, 10.0, FloatOutBoySetpointAdjustment::None, 0.0),
        (10, 10.1, FloatOutBoySetpointAdjustment::PushbackSpeed, 1.0),
        (
            10,
            -10.1,
            FloatOutBoySetpointAdjustment::PushbackSpeed,
            -1.0,
        ),
        (0, 20.0, FloatOutBoySetpointAdjustment::None, 0.0),
    ] {
        let (now, telemetry, mut state) = running_speed_or_sag_fixture(
            InputVoltage::new(Voltage::from_volts(72.0)),
            DirectionalMotorCurrent::new(Current::ZERO),
            VehicleSpeed::new(Speed::from_kilometers_per_hour(speed)),
        );
        edit_config(&mut state, |config| {
            assert!(config.set(
                crate::config::FloatOutBoyConfigImage::SPEED_PUSHBACK_THRESHOLD_FIELD,
                vescpkg_rs::WireByte::new(threshold)
            ));
        });

        tick_running_protective_pushback(&mut state, &telemetry, now);
        run_stationary_imu_tick(&mut state, Angle::ZERO);

        let payloads = state.all_data_payloads();
        assert_eq!(
            payloads.ride_state().setpoint_adjustment(),
            expected,
            "threshold={threshold}, speed={speed}"
        );
        assert_eq!(
            payloads.setpoints().board(),
            state.runtime_duty_pushback_step() * expected_angle,
            "threshold={threshold}, speed={speed}"
        );
    }
}

#[test]
fn running_protective_priority_is_duty_then_pack_voltage_then_speed_like_float_out_boy() {
    for (duty, voltage, expected) in [
        (0.81, 51.0, FloatOutBoySetpointAdjustment::PushbackDuty),
        (
            0.10,
            51.0,
            FloatOutBoySetpointAdjustment::PushbackLowVoltage,
        ),
    ] {
        let duty_cycle = DutyCycle::new(SignedRatio::from_ratio(duty).expect("test duty"));
        let motor_erpm = Rpm::from_revolutions_per_minute(1_000.0);
        let (now, telemetry, mut state) = running_protective_pushback_fixture(
            duty_cycle.ratio(),
            motor_erpm,
            FloatOutBoySetpointAdjustment::None,
            InputVoltage::new(Voltage::from_volts(voltage)),
        );
        let telemetry = telemetry
            .with_runtime_motor(
                ElectricalSpeed::new(motor_erpm),
                VehicleSpeed::new(Speed::from_kilometers_per_hour(20.0)),
                TotalMotorCurrent::new(Current::ZERO),
                InputCurrent::new(Current::ZERO),
                duty_cycle,
            )
            .with_directional_motor_current(DirectionalMotorCurrent::new(Current::ZERO));
        edit_config(&mut state, |config| {
            assert!(config.set(
                crate::config::FloatOutBoyConfigImage::SPEED_PUSHBACK_THRESHOLD_FIELD,
                vescpkg_rs::WireByte::new(10)
            ));
        });

        tick_running_protective_pushback(&mut state, &telemetry, now);
        run_stationary_imu_tick(&mut state, Angle::ZERO);

        assert_eq!(
            state.all_data_payloads().ride_state().setpoint_adjustment(),
            expected,
            "duty={duty}, voltage={voltage}"
        );
    }
}

#[test]
fn running_non_finite_speed_and_sag_current_fail_without_pushback_or_panic() {
    let (now, telemetry, mut state) = running_speed_or_sag_fixture(
        InputVoltage::new(Voltage::from_volts(53.9)),
        DirectionalMotorCurrent::new(Current::from_amps(f32::NAN)),
        VehicleSpeed::new(Speed::from_meters_per_second(f32::NAN)),
    );
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::SPEED_PUSHBACK_THRESHOLD_FIELD,
            vescpkg_rs::WireByte::new(10)
        ));
    });

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );
}

#[test]
fn upright_wheelslip_after_darkride_keeps_freewheeling_like_refloat_main() {
    let (now, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.50),
        Rpm::from_revolutions_per_minute(3_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );
    set_protective_ride_state(
        &mut state,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyWheelSlipState::Detected,
    );
    // Represents freewheeling carried from a preceding darkride wheelslip.
    state.traction_control = true;

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    // Refloat main carries `traction_control` across an upright detection and
    // resets the balance current EMA to zero until acceleration slows.
    assert!(state.traction_control);
    assert_eq!(
        state.all_data_payloads().balance_current().current(),
        Current::ZERO
    );
}

#[test]
fn darkride_with_wheelslip_freezes_ride_modifiers_until_upright_resume() {
    let (_, telemetry, mut state) = running_speed_or_sag_fixture(
        InputVoltage::new(Voltage::from_volts(72.0)),
        DirectionalMotorCurrent::new(Current::from_amps(30.0)),
        VehicleSpeed::new(Speed::ZERO),
    );
    let telemetry = telemetry
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(200.0)),
            VehicleSpeed::new(Speed::ZERO),
            TotalMotorCurrent::new(Current::from_amps(30.0)),
            InputCurrent::new(Current::ZERO),
            DutyCycle::new(SignedRatio::from_ratio_const(0.20)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(30.0)));
    edit_config(&mut state, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::DARKRIDE_FIELD, true));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_START_CURRENT_FIELD,
            MotorCurrent::new(Current::ZERO)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_STRENGTH_FIELD,
            PidScale::new(0.5)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_ANGLE_LIMIT_FIELD,
            Angle::from_degrees(5.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_FILTER_ON_SPEED_LIMIT_FIELD,
            AngularVelocity::from_degrees_per_second(100.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_FILTER_OFF_SPEED_LIMIT_FIELD,
            AngularVelocity::from_degrees_per_second(50.0)
        ));
    });
    state.reconfigure_main_loop_filters(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE);

    // Build non-zero torque tilt while upright so the modifier state is seeded.
    for tick in 1..=20 {
        tick_running_protective_pushback(&mut state, &telemetry, SystemInstant::from_ticks(tick));
    }
    let seeded_torque = state.all_data_payloads().setpoints().torque_tilt();
    assert!(seeded_torque.as_degrees() > 0.0);

    // Activate darkride together with wheelslip: modifiers must freeze (no wind-down)
    // and contribute zero to `board_setpoint`, while preserving frozen telemetry channels.
    telemetry.set_imu_attitude(Angle::from_degrees(160.0), Angle::ZERO, Angle::ZERO);
    let darkride_wheelslip = state
        .all_data_payloads()
        .ride_state()
        .with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    state.all_data_payloads = state
        .all_data_payloads()
        .with_footpad(FloatOutBoyFootpadSample::new(
            Voltage::ZERO,
            Voltage::ZERO,
            FloatOutBoyFootpadState::None,
        ))
        .with_ride_state(darkride_wheelslip);
    tick_running_protective_pushback(&mut state, &telemetry, SystemInstant::from_ticks(21));
    let during_darkride = state.all_data_payloads().setpoints();
    assert_eq!(
        state.all_data_payloads().ride_state().darkride(),
        crate::protocol::FloatOutBoyDarkRideState::Active
    );
    assert_eq!(during_darkride.torque_tilt(), seeded_torque);
    assert_eq!(during_darkride.board(), Angle::ZERO);

    // Return upright with wheelslip still active: modifiers resume and wind down from frozen state.
    telemetry.set_imu_attitude(Angle::ZERO, Angle::ZERO, Angle::ZERO);
    state.all_data_payloads =
        state
            .all_data_payloads()
            .with_footpad(FloatOutBoyFootpadSample::new(
                Voltage::from_volts(3.0),
                Voltage::from_volts(3.0),
                FloatOutBoyFootpadState::Both,
            ));
    tick_running_protective_pushback(&mut state, &telemetry, SystemInstant::from_ticks(22));
    let resumed = state.all_data_payloads().setpoints();
    assert_eq!(
        state.all_data_payloads().ride_state().darkride(),
        crate::protocol::FloatOutBoyDarkRideState::Upright
    );
    assert!(resumed.torque_tilt() < seeded_torque);
    assert!(resumed.board().is_positive());
}

#[test]
fn running_wheelslip_refreshes_timer_and_zeros_target_above_max_duty_like_float_out_boy() {
    let (_, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.91),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::PushbackDuty,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );
    set_protective_ride_state(
        &mut state,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::PushbackDuty,
        FloatOutBoyWheelSlipState::Detected,
    );
    settle_motor_acceleration(&mut state, Rpm::from_revolutions_per_minute(1_000.0));
    state.traction_control = true;
    state.wheelslip_ticks.restart(SystemInstant::from_ticks(1));
    let now = SystemInstant::from_ticks(5_000);

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    assert_eq!(state.wheelslip_ticks.started(), now);
    assert!(!state.traction_control);
    assert_eq!(
        state.all_data_payloads().ride_state().wheelslip(),
        FloatOutBoyWheelSlipState::Detected
    );
    assert_eq!(
        state.all_data_payloads().setpoints().board(),
        Angle::from_degrees(5.0) - state.runtime_duty_pushback_step()
    );
}

#[test]
fn running_wheelslip_exit_uses_strict_timer_and_raw_duty_thresholds_like_float_out_boy() {
    let (_, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.84),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );
    set_protective_ride_state(
        &mut state,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyWheelSlipState::Detected,
    );
    settle_motor_acceleration(&mut state, Rpm::from_revolutions_per_minute(1_000.0));
    state.wheelslip_ticks.restart(SystemInstant::from_ticks(0));

    tick_running_protective_pushback(&mut state, &telemetry, SystemInstant::from_ticks(2_000));
    assert_eq!(
        state.all_data_payloads().ride_state().wheelslip(),
        FloatOutBoyWheelSlipState::Detected
    );

    tick_running_protective_pushback(&mut state, &telemetry, SystemInstant::from_ticks(2_001));
    assert_eq!(
        state.all_data_payloads().ride_state().wheelslip(),
        FloatOutBoyWheelSlipState::None
    );
    drop(telemetry);

    let (_, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.85),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );
    set_protective_ride_state(
        &mut state,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyWheelSlipState::Detected,
    );
    settle_motor_acceleration(&mut state, Rpm::from_revolutions_per_minute(1_000.0));
    state.wheelslip_ticks.restart(SystemInstant::from_ticks(0));

    tick_running_protective_pushback(&mut state, &telemetry, SystemInstant::from_ticks(2_001));
    assert_eq!(
        state.all_data_payloads().ride_state().wheelslip(),
        FloatOutBoyWheelSlipState::Detected
    );
}

#[test]
fn reverse_stop_entry_precedes_wheelslip_detection_like_float_out_boy() {
    let (now, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.50),
        Rpm::from_revolutions_per_minute(-3_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );
    let telemetry =
        telemetry.with_signed_trip_distance(SignedTripDistance::new(Distance::from_meters(-0.03)));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyFaultConfig::REVERSESTOP_FIELD,
            true
        ));
    });

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(
        ride_state.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::ReverseStop
    );
    assert_eq!(ride_state.wheelslip(), FloatOutBoyWheelSlipState::None);
}

#[test]
fn running_reversestop_exit_with_active_wheelslip_skips_protective_setpoint() {
    let (now, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.81),
        Rpm::from_revolutions_per_minute(-1_000.0),
        FloatOutBoySetpointAdjustment::ReverseStop,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );
    set_protective_ride_state(
        &mut state,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::ReverseStop,
        FloatOutBoyWheelSlipState::Detected,
    );

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );
    assert_eq!(
        payloads.ride_state().wheelslip(),
        FloatOutBoyWheelSlipState::Detected
    );
    assert_eq!(payloads.setpoints().board(), Angle::ZERO);
}

#[test]
fn running_centering_exit_with_clear_wheelslip_skips_same_tick_pushback_like_refloat() {
    let (now, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.81),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::Centering,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );
    state.runtime_board_setpoint = Angle::ZERO;

    tick_running_protective_pushback(&mut state, &telemetry, now);

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );
    assert_eq!(
        payloads.ride_state().wheelslip(),
        FloatOutBoyWheelSlipState::None
    );
    assert_eq!(payloads.setpoints().board(), Angle::ZERO);
}

#[test]
fn running_reversestop_exit_with_clear_wheelslip_skips_same_tick_pushback_like_refloat() {
    let (now, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.81),
        Rpm::from_revolutions_per_minute(-1_000.0),
        FloatOutBoySetpointAdjustment::ReverseStop,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );

    tick_running_protective_pushback(&mut state, &telemetry, now);

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );
    assert_eq!(
        payloads.ride_state().wheelslip(),
        FloatOutBoyWheelSlipState::None
    );
    assert_eq!(payloads.setpoints().board(), Angle::ZERO);
}

#[test]
fn reverse_stop_tracks_distance_across_active_darkride_and_enters_on_upright_return() {
    let telemetry = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(-500.0)),
            VehicleSpeed::new(Speed::ZERO),
            TotalMotorCurrent::new(Current::ZERO),
            InputCurrent::new(Current::ZERO),
            DutyCycle::new(SignedRatio::from_ratio_const(0.10)),
        )
        .with_signed_trip_distance(SignedTripDistance::new(Distance::from_meters(-0.03)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)));
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(Angle::from_degrees(170.0), Angle::ZERO, Angle::ZERO);
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    )
    .with_footpad(FloatOutBoyFootpadSample::new(
        Voltage::ZERO,
        Voltage::ZERO,
        FloatOutBoyFootpadState::None,
    ));
    let ride_state = payloads
        .ride_state()
        .with_darkride(crate::protocol::FloatOutBoyDarkRideState::Active);
    let mut state = FloatOutBoyPackageState::new(payloads.with_ride_state(ride_state));
    edit_config(&mut state, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::DARKRIDE_FIELD, true));
        assert!(config.set(
            crate::config::FloatOutBoyFaultConfig::REVERSESTOP_FIELD,
            true
        ));
    });

    // While darkride is active, reverse_stop.update tracks reverse travel without entering.
    tick_running_protective_pushback(&mut state, &telemetry, SystemInstant::from_ticks(1));
    assert!(state.reverse_stop.active());
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );

    // Returning upright immediately enters ReverseStop using the distance tracked during darkride.
    telemetry.set_imu_attitude(Angle::ZERO, Angle::ZERO, Angle::ZERO);
    state.all_data_payloads =
        state
            .all_data_payloads()
            .with_footpad(FloatOutBoyFootpadSample::new(
                Voltage::from_volts(3.0),
                Voltage::from_volts(3.0),
                FloatOutBoyFootpadState::Both,
            ));
    tick_running_protective_pushback(&mut state, &telemetry, SystemInstant::from_ticks(2));
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::ReverseStop
    );
}

#[test]
fn running_traction_loss_clears_pushback_and_enables_wheelslip() {
    let (now, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.50),
        Rpm::from_revolutions_per_minute(3_000.0),
        FloatOutBoySetpointAdjustment::PushbackDuty,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );
    state.motor_kinematics.0.reset_acceleration();
    // Single step from 0 to 3000 ERPM at 500 Hz yields > 10_000 ERPM/s average acceleration.
    for _ in 0..40 {
        state.motor_kinematics.0.record(
            Rpm::from_revolutions_per_minute(0.0),
            VescSeconds::from_seconds(0.002),
        );
    }

    tick_running_protective_pushback(&mut state, &telemetry, now);

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.wheelslip(), FloatOutBoyWheelSlipState::Detected);
    assert_eq!(
        ride_state.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );
    assert!(!state.traction_control);
}

#[test]
fn running_duty_pushback_uses_negative_target_for_reverse_erpm_like_float_out_boy() {
    let (app_data, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.81),
        Rpm::from_revolutions_per_minute(-1_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    assert_eq!(
        state.all_data_payloads().setpoints().board(),
        -state.runtime_duty_pushback_step(),
    );
}

#[test]
fn running_duty_at_threshold_does_not_push_back_like_float_out_boy() {
    let (app_data, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.80),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None,
    );
    assert_eq!(payloads.setpoints().board(), Angle::ZERO);
}

#[test]
fn running_duty_pushback_clears_below_threshold_like_float_out_boy() {
    let (app_data, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.79),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::PushbackDuty,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None,
    );
    assert_eq!(
        payloads.setpoints().board(),
        Angle::from_degrees(5.0) - state.runtime_tiltback_return_step(),
    );
}

#[test]
fn running_enters_high_voltage_pushback_one_volt_above_threshold_like_float_out_boy() {
    let (app_data, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.10),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(78.5)),
    );

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage,
    );
    assert_eq!(payloads.setpoints().board(), Angle::from_degrees(0.002));
}

#[test]
fn bms_cell_over_voltage_enters_immediate_high_voltage_pushback_like_float_out_boy() {
    let now = SystemInstant::from_ticks(10_000);
    let (_, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.10),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );
    enable_bms(&mut state);
    enable_beeper(&mut state);
    record_bms_sample(
        &mut state,
        Voltage::from_volts(4.0),
        Voltage::from_volts(4.4),
        BmsTemperature::from_degrees_celsius(20),
        BmsTemperature::from_degrees_celsius(30),
        BmsTemperature::from_degrees_celsius(35),
        VescSeconds::ZERO,
    );
    state.refresh_bms_runtime_state(now);

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage,
    );
    assert_eq!(payloads.setpoints().board(), Angle::from_degrees(0.002));
    assert_eq!(
        payloads.beep_reason(),
        FloatOutBoyBeepReason::CellHighVoltage
    );
    assert_eq!(
        state.high_voltage_ticks.started(),
        SystemInstant::from_ticks(0)
    );
    assert_eq!(first_beeper_high_tick(&mut state, 12), Some(12));
}

#[test]
fn bms_connection_fault_uses_high_voltage_angle_and_error_pushback_like_float_out_boy() {
    let (_, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.10),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );
    enable_bms(&mut state);
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyConfigImage::HIGH_VOLTAGE_PUSHBACK_SPEED_FIELD,
        AngularVelocity::from_degrees_per_second(2.0)
    ));
    enable_beeper(&mut state);
    record_bms_sample(
        &mut state,
        Voltage::from_volts(4.0),
        Voltage::from_volts(4.1),
        BmsTemperature::from_degrees_celsius(20),
        BmsTemperature::from_degrees_celsius(30),
        BmsTemperature::from_degrees_celsius(35),
        VescSeconds::from_seconds(6.0),
    );
    state.refresh_bms_runtime_state(SystemInstant::from_ticks(0));
    let now = SystemInstant::from_ticks(50_001);
    state.refresh_bms_runtime_state(now);

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackError,
    );
    assert_eq!(payloads.setpoints().board(), Angle::from_degrees(0.004));
    assert_eq!(payloads.beep_reason(), FloatOutBoyBeepReason::BmsConnection);
    assert_eq!(first_beeper_high_tick(&mut state, 52), Some(52));
    let limit = Angle::from_degrees(8.0);
    state.runtime_board_setpoint = limit - Angle::from_degrees(0.001);
    tick_running_protective_pushback(&mut state, &telemetry, now);
    assert_eq!(state.runtime_board_setpoint, limit);
}

#[test]
fn bms_temperature_faults_use_low_voltage_angle_and_source_reason_order() {
    let cases = [
        (
            BmsTemperature::from_degrees_celsius(20),
            BmsTemperature::from_degrees_celsius(46),
            BmsTemperature::from_degrees_celsius(35),
            FloatOutBoyBeepReason::CellOverTemperature,
        ),
        (
            BmsTemperature::from_degrees_celsius(-1),
            BmsTemperature::from_degrees_celsius(30),
            BmsTemperature::from_degrees_celsius(35),
            FloatOutBoyBeepReason::CellUnderTemperature,
        ),
        (
            BmsTemperature::from_degrees_celsius(20),
            BmsTemperature::from_degrees_celsius(30),
            BmsTemperature::from_degrees_celsius(61),
            FloatOutBoyBeepReason::BmsOverTemperature,
        ),
    ];

    for (cell_low_temperature, cell_high_temperature, bms_temperature, expected_reason) in cases {
        let (_, telemetry, mut state) = running_protective_pushback_fixture(
            SignedRatio::from_ratio_const(0.10),
            Rpm::from_revolutions_per_minute(1_000.0),
            FloatOutBoySetpointAdjustment::None,
            InputVoltage::new(Voltage::from_volts(72.0)),
        );
        enable_bms(&mut state);
        assert!(state.serialized_config.editor().set(
            crate::config::FloatOutBoyConfigImage::HIGH_VOLTAGE_PUSHBACK_SPEED_FIELD,
            AngularVelocity::from_degrees_per_second(2.0)
        ));
        enable_beeper(&mut state);
        record_bms_sample(
            &mut state,
            Voltage::from_volts(4.0),
            Voltage::from_volts(4.1),
            cell_low_temperature,
            cell_high_temperature,
            bms_temperature,
            VescSeconds::ZERO,
        );
        let now = SystemInstant::from_ticks(0);
        state.refresh_bms_runtime_state(now);

        tick_running_protective_pushback(&mut state, &telemetry, now);
        run_stationary_imu_tick(&mut state, Angle::ZERO);

        let payloads = state.all_data_payloads();
        assert_eq!(
            payloads.ride_state().setpoint_adjustment(),
            FloatOutBoySetpointAdjustment::PushbackTemperature,
        );
        assert_eq!(payloads.setpoints().board(), Angle::from_degrees(0.004));
        assert_eq!(payloads.beep_reason(), expected_reason);
        assert_eq!(first_beeper_high_tick(&mut state, 52), Some(52));
        let limit = Angle::from_degrees(10.0);
        state.runtime_board_setpoint = limit - Angle::from_degrees(0.001);
        tick_running_protective_pushback(&mut state, &telemetry, now);
        assert_eq!(state.runtime_board_setpoint, limit);
    }
}

#[test]
fn bms_cell_under_voltage_bypasses_pack_sag_checks_like_float_out_boy() {
    let (_, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.10),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(72.0)),
    );
    enable_bms(&mut state);
    enable_beeper(&mut state);
    record_bms_sample(
        &mut state,
        Voltage::from_volts(2.6),
        Voltage::from_volts(2.7),
        BmsTemperature::from_degrees_celsius(20),
        BmsTemperature::from_degrees_celsius(30),
        BmsTemperature::from_degrees_celsius(35),
        VescSeconds::ZERO,
    );
    let now = SystemInstant::from_ticks(0);
    state.refresh_bms_runtime_state(now);

    tick_running_protective_pushback(&mut state, &telemetry, now);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackLowVoltage,
    );
    assert_eq!(payloads.setpoints().board(), Angle::from_degrees(0.002));
    assert_eq!(
        payloads.beep_reason(),
        FloatOutBoyBeepReason::CellLowVoltage
    );
    assert_eq!(first_beeper_high_tick(&mut state, 12), Some(12));
}

#[test]
fn ready_bms_connection_alert_uses_strict_fifteen_second_timer_like_float_out_boy() {
    let (telemetry, mut state) = ready_bms_fixture();
    enable_bms(&mut state);
    record_bms_sample(
        &mut state,
        Voltage::from_volts(4.0),
        Voltage::from_volts(4.1),
        BmsTemperature::from_degrees_celsius(20),
        BmsTemperature::from_degrees_celsius(30),
        BmsTemperature::from_degrees_celsius(35),
        VescSeconds::from_seconds(6.0),
    );
    state.refresh_bms_runtime_state(SystemInstant::from_ticks(0));
    state.refresh_bms_runtime_state(SystemInstant::from_ticks(50_001));

    state.refresh_imu_runtime_state(&telemetry.imu(), SystemInstant::from_ticks(150_000));
    assert_ne!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::BmsConnection,
    );

    state.refresh_imu_runtime_state(&telemetry.imu(), SystemInstant::from_ticks(150_001));
    assert_eq!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::BmsConnection,
    );
}

#[test]
fn ready_bms_connection_alert_schedules_four_short_beeps_like_float_out_boy() {
    let (telemetry, mut state) = ready_bms_fixture();
    enable_bms(&mut state);
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    state.refresh_config_runtime_state();
    record_bms_sample(
        &mut state,
        Voltage::from_volts(4.0),
        Voltage::from_volts(4.1),
        BmsTemperature::from_degrees_celsius(20),
        BmsTemperature::from_degrees_celsius(30),
        BmsTemperature::from_degrees_celsius(35),
        VescSeconds::from_seconds(6.0),
    );
    state.refresh_bms_runtime_state(SystemInstant::from_ticks(0));
    state.refresh_bms_runtime_state(SystemInstant::from_ticks(50_001));
    state.refresh_imu_runtime_state(&telemetry.imu(), SystemInstant::from_ticks(150_001));

    let changes = collect_beeper_ticks(&mut state, 1..=720);

    // The main loop's preceding footpad `beep_off(false)` writes low before
    // the BMS alert is queued; the four-beep sequence still contributes the
    // following nine transitions exactly like Float Out Boy.
    assert_eq!(changes.len(), 10);
    assert_eq!(changes.first(), Some(&(1, FloatOutBoyBeeperLevel::Low)));
    assert_eq!(changes.last(), Some(&(54, FloatOutBoyBeeperLevel::Low)));
}

#[test]
fn ready_bms_cell_balance_alert_requires_disengage_and_alert_delays_like_float_out_boy() {
    let (telemetry, mut state) = ready_bms_fixture();
    enable_bms(&mut state);
    record_bms_sample(
        &mut state,
        Voltage::from_volts(3.8),
        Voltage::from_volts(4.1),
        BmsTemperature::from_degrees_celsius(20),
        BmsTemperature::from_degrees_celsius(30),
        BmsTemperature::from_degrees_celsius(35),
        VescSeconds::ZERO,
    );
    state.refresh_bms_runtime_state(SystemInstant::from_ticks(0));
    state
        .disengage_ticks
        .restart(SystemInstant::from_ticks(100_000));

    state.refresh_imu_runtime_state(&telemetry.imu(), SystemInstant::from_ticks(150_000));
    assert_ne!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::CellBalance,
    );

    state.refresh_imu_runtime_state(&telemetry.imu(), SystemInstant::from_ticks(150_001));
    assert_eq!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::CellBalance,
    );
}

#[test]
fn ready_idle_nag_waits_for_stable_voltage_and_beeps_every_minute_like_float_out_boy() {
    let (telemetry, mut state) = ready_bms_fixture();
    enable_beeper(&mut state);
    let imu = telemetry.imu();

    state.refresh_imu_runtime_state(&imu, SystemInstant::from_ticks(18_000_000));
    assert_ne!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::Idle,
    );

    state.refresh_imu_runtime_state(&imu, SystemInstant::from_ticks(18_600_000));
    assert_ne!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::Idle,
    );

    state.refresh_imu_runtime_state(&imu, SystemInstant::from_ticks(18_600_001));
    assert_ne!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::Idle,
    );

    state.refresh_imu_runtime_state(&imu, SystemInstant::from_ticks(19_200_001));
    assert_ne!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::Idle,
    );

    state.refresh_imu_runtime_state(&imu, SystemInstant::from_ticks(19_200_002));
    assert_eq!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::Idle,
    );
    assert_eq!(first_beeper_high_tick(&mut state, 52), Some(52));
}

#[test]
fn running_high_voltage_pushback_uses_strict_half_second_delay_like_float_out_boy() {
    let (_, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.10),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(78.0)),
    );

    tick_running_protective_pushback(&mut state, &telemetry, SystemInstant::from_ticks(5_000));
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None,
    );
    assert_eq!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::HighVoltage,
    );

    tick_running_protective_pushback(&mut state, &telemetry, SystemInstant::from_ticks(5_001));
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage,
    );
}

#[test]
fn running_low_voltage_refreshes_high_voltage_timer_before_every_selection_branch_like_float_out_boy()
 {
    let cases = [
        (
            FloatOutBoyMode::Normal,
            FloatOutBoySetpointAdjustment::Centering,
            FloatOutBoyWheelSlipState::None,
        ),
        (
            FloatOutBoyMode::Normal,
            FloatOutBoySetpointAdjustment::ReverseStop,
            FloatOutBoyWheelSlipState::None,
        ),
        (
            FloatOutBoyMode::Normal,
            FloatOutBoySetpointAdjustment::None,
            FloatOutBoyWheelSlipState::Detected,
        ),
        (
            FloatOutBoyMode::Flywheel,
            FloatOutBoySetpointAdjustment::None,
            FloatOutBoyWheelSlipState::None,
        ),
    ];
    let now = SystemInstant::from_ticks(10_000);

    for (mode, adjustment, wheelslip) in cases {
        let (_, telemetry, mut state) = running_protective_pushback_fixture(
            SignedRatio::from_ratio_const(0.10),
            Rpm::from_revolutions_per_minute(-1_000.0),
            adjustment,
            InputVoltage::new(Voltage::from_volts(72.0)),
        );
        set_protective_ride_state(&mut state, mode, adjustment, wheelslip);
        tick_running_protective_pushback(&mut state, &telemetry, now);
        run_stationary_imu_tick(&mut state, Angle::ZERO);

        // Float Out Boy refreshes this timer before every setpoint-adjustment branch
        // at `third_party/float-out-boy/src/main.c:512-518`.
        assert_eq!(
            state.high_voltage_ticks.started(),
            now,
            "mode={mode:?}, adjustment={adjustment:?}, wheelslip={wheelslip:?}",
        );
    }
}

#[test]
fn running_high_voltage_pushback_uses_negative_target_for_reverse_erpm_like_float_out_boy() {
    let (app_data, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.10),
        Rpm::from_revolutions_per_minute(-1_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(78.5)),
    );

    tick_running_protective_pushback(&mut state, &telemetry, app_data);

    assert_eq!(
        state.all_data_payloads().setpoints().board(),
        Angle::from_degrees(-0.002),
    );
}

#[test]
fn running_duty_pushback_precedes_high_voltage_like_float_out_boy() {
    let (app_data, telemetry, mut state) = running_protective_pushback_fixture(
        SignedRatio::from_ratio_const(0.81),
        Rpm::from_revolutions_per_minute(1_000.0),
        FloatOutBoySetpointAdjustment::None,
        InputVoltage::new(Voltage::from_volts(78.5)),
    );

    tick_running_protective_pushback(&mut state, &telemetry, app_data);

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackDuty,
    );
    assert_eq!(
        payloads.setpoints().board(),
        state.runtime_duty_pushback_step(),
    );
}

#[test]
fn running_runtime_requests_balance_current_like_float_out_boy_loop() {
    let (app_data, telemetry, mut state) = running_runtime_fixture();
    let imu = telemetry.imu();

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    // Upstream RUNNING computes `d->balance_current` and applies it from the
    // IMU control callback.
    assert_eq!(
        telemetry.commanded_current(),
        state.all_data_payloads().balance_current()
    );
}

#[test]
fn running_motor_apply_uses_current_branch_like_float_out_boy_loop() {
    let (app_data, telemetry, mut state) = running_runtime_fixture();
    let imu = telemetry.imu();

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        app_data,
        &telemetry.telemetry(),
        &imu,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    telemetry.set_clock_ticks(1);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    // Upstream RUNNING computes balance current and applies motor control via
    // the current branch (`mc_set_current`) from the IMU callback.
    assert_eq!(telemetry.current_command_count(), 1);
    assert_eq!(telemetry.brake_current_command_count(), 0);
    assert_eq!(telemetry.duty_command_count(), 0);
    assert_eq!(
        telemetry.commanded_current(),
        state.all_data_payloads().balance_current()
    );
}

#[test]
fn engage_reset_preserves_configured_ride_modifier_filters() {
    let firmware = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.0)),
            TotalMotorCurrent::new(Current::from_amps(60.0)),
            InputCurrent::new(Current::from_amps(10.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(60.0)));
    firmware.set_imu_ready(true);
    firmware.set_imu_attitude(Angle::ZERO, Angle::ZERO, Angle::ZERO);
    let mut state = FloatOutBoyPackageState::new(
        sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
        )
        .with_footpad(FloatOutBoyFootpadSample::new(
            Voltage::from_volts(3.0),
            Voltage::from_volts(3.0),
            FloatOutBoyFootpadState::Both,
        )),
    );
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_START_CURRENT_FIELD,
            MotorCurrent::new(Current::from_amps(1.0))
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_STRENGTH_FIELD,
            PidScale::new(0.1)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_ANGLE_LIMIT_FIELD,
            Angle::from_degrees(3.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_FILTER_ON_SPEED_LIMIT_FIELD,
            AngularVelocity::from_degrees_per_second(100.0),
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_FILTER_OFF_SPEED_LIMIT_FIELD,
            AngularVelocity::from_degrees_per_second(50.0),
        ));
    });

    for tick in 0..20 {
        state.refresh_main_loop_runtime_state(
            &firmware.telemetry(),
            &firmware.imu(),
            &firmware.motor(),
            AdcVoltage::new(Voltage::from_volts(3.0)),
            AdcVoltage::new(Voltage::from_volts(3.0)),
            SystemInstant::from_ticks(tick * 20),
        );
    }

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
    assert!(
        payloads.filtered_motor_current().current().as_amps() > 1.0,
        "filtered current did not advance: {:?}",
        payloads.filtered_motor_current()
    );
    assert!(
        payloads.setpoints().torque_tilt().as_degrees() > 0.0,
        "torque tilt stayed unconfigured after engage reset: {:?}",
        payloads.setpoints()
    );
}

#[test]
fn running_config_write_preserves_motor_kinematics_acceleration_history() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    state.motor_kinematics.0.record(
        Rpm::from_revolutions_per_minute(1_500.0),
        VescSeconds::from_seconds(0.002),
    );
    let before = state.motor_kinematics.0.average();
    assert_ne!(before, vescpkg_rs::RpmPerSecond::ZERO);

    edit_config(&mut state, |config| {
        assert!(config.set(crate::config::FloatOutBoyConfigImage::LEDS_ON_FIELD, false));
    });

    assert_eq!(state.motor_kinematics.0.average(), before);
}

#[test]
fn refloat_voltage_pushback_follows_configured_rate_and_stops_at_target() {
    for (volts, offset, limit, adjustment) in [
        (
            78.5,
            73,
            8.0,
            FloatOutBoySetpointAdjustment::PushbackHighVoltage,
        ),
        (
            51.0,
            79,
            10.0,
            FloatOutBoySetpointAdjustment::PushbackLowVoltage,
        ),
    ] {
        for direction in [-1.0, 1.0] {
            for hundredths in [0_i16, 25, 100, 375, 1000] {
                let (now, telemetry, mut state) = running_protective_pushback_fixture(
                    SignedRatio::from_ratio_const(0.10),
                    Rpm::from_revolutions_per_minute(direction * 1000.0),
                    FloatOutBoySetpointAdjustment::None,
                    InputVoltage::new(Voltage::from_volts(volts)),
                );
                let mut bytes = *state.serialized_config();
                bytes[offset..offset + 2].copy_from_slice(&hundredths.to_be_bytes());
                assert!(state.store_serialized_config(&bytes));
                let step = f32::from(hundredths) / 100.0 / 500.0;
                for tick in 1_u16..=4 {
                    tick_running_protective_pushback(&mut state, &telemetry, now);
                    let data = state.all_data_payloads();
                    assert_eq!(data.ride_state().setpoint_adjustment(), adjustment);
                    let actual = data.setpoints().board().as_degrees();
                    let expected = direction * step * f32::from(tick);
                    assert!(
                        (actual - expected).abs() < 1e-6,
                        "{adjustment:?} {actual} vs {expected}"
                    );
                }
                if step > 0.0 {
                    state.runtime_board_setpoint =
                        Angle::from_degrees(direction * (limit - step / 2.0));
                    tick_running_protective_pushback(&mut state, &telemetry, now);
                    assert_eq!(
                        state.runtime_board_setpoint,
                        Angle::from_degrees(direction * limit)
                    );
                }
            }
        }
    }
}

#[test]
fn voltage_warning_holds_applied_angle_without_continuing_an_old_duty_ramp() {
    for direction in [-1.0, 1.0] {
        let (now, telemetry, mut state) = running_protective_pushback_fixture(
            SignedRatio::from_ratio_const(0.10),
            Rpm::from_revolutions_per_minute(direction * 1000.0),
            FloatOutBoySetpointAdjustment::PushbackDuty,
            InputVoltage::new(Voltage::from_volts(78.0)),
        );
        let applied = Angle::from_degrees(0.5 * direction);
        state.runtime_board_setpoint = applied;
        tick_running_protective_pushback(&mut state, &telemetry, now);
        assert_eq!(
            state.all_data_payloads().beep_reason(),
            FloatOutBoyBeepReason::HighVoltage
        );
        assert_eq!(
            state.all_data_payloads().ride_state().setpoint_adjustment(),
            FloatOutBoySetpointAdjustment::None
        );
        assert_eq!(state.runtime_board_setpoint, applied);
    }
}
