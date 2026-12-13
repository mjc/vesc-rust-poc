use super::*;
use crate::beeper::FloatOutBoyBeeperLevel;
use crate::package::test_support::FloatOutBoyAppDataTestExt;
use crate::package::test_support::{
    balance_filter_with_pitch, collect_beeper_ticks, editable_config_from_bytes,
    editable_config_from_state, sample_all_data_payloads_with_ride_state,
    tick_float_out_boy_state_and_handle_packet,
};
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyMode,
    FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyRideState, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition,
};
use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;

#[test]
fn handtest_request_selects_mode_only_while_ready_like_float_out_boy() {
    let _firmware = FirmwareTest::new();
    for (run_state, mode, expected) in [
        (
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
            FloatOutBoyMode::HandTest,
        ),
        (
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
            FloatOutBoyMode::Normal,
        ),
        (
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Flywheel,
            FloatOutBoyMode::Flywheel,
        ),
    ] {
        let mut state =
            FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(run_state, mode));
        assert!(!state.apply_handtest_request(true));
        assert_eq!(state.all_data_payloads().ride_state().mode(), expected);
    }
}

#[test]
fn handtest_packet_toggles_ready_mode_and_safety_config_like_float_out_boy_qml() {
    let firmware = FirmwareTest::new();
    // QML sends COMMAND_HANDTEST at `float-out-boy/ui.qml.in:764-768`; C toggles
    // mode and temporary safety config at `third_party/float-out-boy/src/main.c:1421-1450`.
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let original_config = *state.serialized_config();

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |_| true,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::HandTest.id(),
            1,
        ],
    ));
    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::HandTest
    );
    let mut expected_handtest_config = editable_config_from_bytes(&original_config);
    expected_handtest_config
        .editor()
        .apply_handtest_safety_overrides();
    assert_eq!(
        state.serialized_config(),
        expected_handtest_config.as_bytes()
    );

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |_| true,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::HandTest.id(),
            0,
        ],
    ));
    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal
    );
    assert_eq!(state.serialized_config(), &original_config);
}

#[test]
fn handtest_disable_only_refreshes_idle_epoch_like_refloat_configure() {
    let firmware = FirmwareTest::new();
    firmware.set_clock_ticks(42);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    state.idle_ticks.restart(TimestampTicks::from_ticks(7));

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(99),
        &mut |_| true,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::HandTest.id(),
            1,
        ],
    ));
    assert_eq!(state.idle_ticks.started(), TimestampTicks::from_ticks(7));

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(99),
        &mut |_| true,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::HandTest.id(),
            0,
        ],
    ));
    assert_eq!(state.idle_ticks.started(), TimestampTicks::from_ticks(99));
}

#[test]
fn handtest_disable_restores_eeprom_not_the_enable_time_image_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let mut persisted = editable_config_from_state(&state);
    assert!(persisted.editor().set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        AngleCurrentGain::new(1.2)
    ));
    assert!(persisted.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    let persisted = *persisted.as_bytes();
    assert!(state.store_serialized_config(&persisted));
    for _ in 0..240 {
        let _ = state.tick_beeper();
    }

    let mut volatile = editable_config_from_state(&state);
    assert!(volatile.editor().set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        AngleCurrentGain::new(-9.0)
    ));
    state.replace_serialized_config_for_test(&volatile);

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |_| true,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::HandTest.id(),
            1,
        ],
    ));
    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |_| true,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::HandTest.id(),
            0,
        ],
    ));

    assert_f32_eq!(
        state
            .serialized_config
            .balance()
            .kp()
            .effective_amps_per_degree(),
        1.2
    );
    let changes = collect_beeper_ticks(&mut state, 1..=18);
    assert_eq!(
        changes,
        [
            (6, FloatOutBoyBeeperLevel::Low),
            (12, FloatOutBoyBeeperLevel::High),
            (18, FloatOutBoyBeeperLevel::Low),
        ],
    );
}

#[test]
fn app_data_handtest_running_recenters_start_setpoint_like_float_out_boy_loop() {
    let lifecycle = TimestampTicks::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::HandTest,
    );
    let ride_state = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::HandTest,
        FloatOutBoySetpointAdjustment::Centering,
        FloatOutBoyStopCondition::None,
    );
    let board = Angle::from_degrees(2.0);
    let zero = Angle::from_degrees(0.0);
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(board, zero, zero, zero, zero, zero);
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(0.0)))
            .with_balance_pitch(Angle::from_radians(0.0))
            .with_ride_state(ride_state)
            .with_setpoints(setpoints)
            .with_booster_torque(MotorTorque::ZERO),
    );
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::from_radians(0.0)));
    let mut config = editable_config_from_state(&state);
    assert!(config.editor().set(
        crate::config::FloatOutBoyStartupConfig::SPEED_FIELD,
        AngularVelocity::from_degrees_per_second(50.0)
    ));
    state.replace_serialized_config_for_test(&config);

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

    let payloads = state.all_data_payloads();
    // Float Out Boy RUNNING `SAT_CENTERING` uses startup speed and the fixed
    // 500 Hz main loop via
    // `get_setpoint_adjustment_step_size` at
    // `third_party/float-out-boy/src/main.c:304-310`; `rate_limitf` applies that
    // step toward target zero at `third_party/float-out-boy/src/utils.c:25-33`,
    // and the main loop publishes the new setpoint at
    // `third_party/float-out-boy/src/main.c:869-875`.
    assert_f32_eq!(payloads.setpoints().board().as_degrees(), 1.9);
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::Centering
    );
}
