use super::super::test_support::{
    FloatOutBoyFirmwareTestExt, balance_filter_with_pitch, configure_startup_click, edit_config,
    sample_all_data_payloads_with_ride_state, tick_float_out_boy_state_and_handle_packet,
};
use super::FloatOutBoyPackageState;
use crate::protocol::{
    FloatOutBoyAllDataPayloads, FloatOutBoyDarkRideState, FloatOutBoyFootpadSample,
    FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRunState, FloatOutBoyStopCondition,
    FloatOutBoyWheelSlipState,
};
use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;

fn running_payloads(mode: FloatOutBoyMode) -> FloatOutBoyAllDataPayloads {
    sample_all_data_payloads_with_ride_state(FloatOutBoyRunState::Running, mode)
}

fn darkride_payloads(mode: FloatOutBoyMode) -> FloatOutBoyAllDataPayloads {
    let payloads = running_payloads(mode);
    let ride_state = payloads
        .ride_state()
        .with_darkride(FloatOutBoyDarkRideState::Active);
    payloads.with_ride_state(ride_state)
}

fn darkride_no_footpads_payloads(mode: FloatOutBoyMode) -> FloatOutBoyAllDataPayloads {
    let no_footpads = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.0),
        Voltage::from_volts(0.0),
        FloatOutBoyFootpadState::None,
    );
    darkride_payloads(mode).with_footpad(no_footpads)
}

fn upright_no_footpads_payloads() -> FloatOutBoyAllDataPayloads {
    let no_footpads =
        FloatOutBoyFootpadSample::new(Voltage::ZERO, Voltage::ZERO, FloatOutBoyFootpadState::None);
    running_payloads(FloatOutBoyMode::Normal).with_footpad(no_footpads)
}

#[test]
fn running_simple_start_heel_lifts_after_its_one_second_grace_like_refloat_time_update() {
    for (adc1, adc2, erpm, expected_footpad, should_dismount) in [
        (2.5, 0.0, 0.0, FloatOutBoyFootpadState::Left, true),
        (0.0, 2.5, 0.0, FloatOutBoyFootpadState::Right, true),
        (2.5, 0.0, 199.0, FloatOutBoyFootpadState::Left, true),
        (0.0, 2.5, 200.0, FloatOutBoyFootpadState::Right, false),
    ] {
        let expected_final_state = if should_dismount {
            FloatOutBoyRunState::Ready
        } else {
            FloatOutBoyRunState::Running
        };
        let telemetry = FirmwareTest::new().with_motor_erpm(erpm);
        telemetry.set_imu_ready(true);
        let mut state = FloatOutBoyPackageState::new(running_payloads(FloatOutBoyMode::Normal));
        state.initialize_time_epochs(TimestampTicks::from_ticks(0));
        edit_config(&mut state, |config| {
            assert!(config.set(
                crate::config::FloatOutBoyStartupConfig::SIMPLESTART_FIELD,
                true
            ));
            assert!(config.set(
                crate::config::FloatOutBoyFaultConfig::DUAL_SWITCH_FIELD,
                false
            ));
        });

        assert!(tick_float_out_boy_state_and_handle_packet(
            &mut state,
            TimestampTicks::from_ticks(30_000),
            &telemetry.telemetry(),
            &telemetry.imu(),
            &[
                crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
            ],
        ));
        state.refresh_footpad_runtime_state(
            AdcVoltage::new(Voltage::from_volts(adc1)),
            AdcVoltage::new(Voltage::from_volts(adc2)),
        );
        assert_eq!(
            state.all_data_payloads().footpad().state(),
            expected_footpad
        );

        for (ticks, expected_run_state) in [
            (32_500, FloatOutBoyRunState::Running),
            (32_501, expected_final_state),
        ] {
            assert!(tick_float_out_boy_state_and_handle_packet(
                &mut state,
                TimestampTicks::from_ticks(ticks),
                &telemetry.telemetry(),
                &telemetry.imu(),
                &[
                    crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                    crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
                ],
            ));
            assert_eq!(
                state.all_data_payloads().ride_state().run_state(),
                expected_run_state,
                "footpad={expected_footpad:?} ticks={ticks}",
            );
        }
        assert_eq!(
            state.all_data_payloads().ride_state().stop_condition(),
            if should_dismount {
                FloatOutBoyStopCondition::SwitchHalf
            } else {
                FloatOutBoyStopCondition::None
            },
        );
    }
}

#[test]
fn running_both_footpads_at_zero_erpm_keep_balancing_past_refloat_switch_delays() {
    let telemetry = FirmwareTest::new().with_zero_motor();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(AngleRadians::ZERO, AngleRadians::ZERO, AngleRadians::ZERO);
    let mut state = FloatOutBoyPackageState::new(running_payloads(FloatOutBoyMode::Normal));

    for ticks in [0, 2_501, 10_001] {
        assert!(tick_float_out_boy_state_and_handle_packet(
            &mut state,
            TimestampTicks::from_ticks(ticks),
            &telemetry.telemetry(),
            &telemetry.imu(),
            &[
                crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
            ],
        ));
        let ride_state = state.all_data_payloads().ride_state();
        assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Running);
        assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::None);
    }

    assert!(state.apply_motor_control(
        &telemetry.motor(),
        FloatOutBoyRunState::Running,
        TimestampTicks::from_ticks(10_001),
    ));
    assert_eq!(telemetry.current_command_count(), 1);
}

#[test]
fn running_darkride_activates_and_clears_with_float_out_boy_roll_hysteresis() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(upright_no_footpads_payloads());
    edit_config(&mut state, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::DARKRIDE_FIELD, true));
    });
    let packet = [
        crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
    ];

    for (ticks, roll, expected) in [
        (0, 0.0, FloatOutBoyDarkRideState::Upright),
        (1, 150.0, FloatOutBoyDarkRideState::Upright),
        (2, 151.0, FloatOutBoyDarkRideState::Active),
        (3, 120.0, FloatOutBoyDarkRideState::Active),
        (4, 119.0, FloatOutBoyDarkRideState::Upright),
    ] {
        telemetry.set_imu_attitude(
            AngleRadians::from_degrees(roll),
            AngleRadians::ZERO,
            AngleRadians::ZERO,
        );
        assert!(tick_float_out_boy_state_and_handle_packet(
            &mut state,
            TimestampTicks::from_ticks(ticks),
            &telemetry.telemetry(),
            &imu,
            &packet,
        ));
        assert_eq!(
            state.all_data_payloads().ride_state().darkride(),
            expected,
            "roll={roll}"
        );
    }
}

#[test]
fn running_darkride_stays_upright_when_feature_is_disabled() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(upright_no_footpads_payloads());
    let packet = [
        crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
    ];

    for (ticks, roll) in [(0, 0.0), (1, 151.0)] {
        telemetry.set_imu_attitude(
            AngleRadians::from_degrees(roll),
            AngleRadians::ZERO,
            AngleRadians::ZERO,
        );
        assert!(tick_float_out_boy_state_and_handle_packet(
            &mut state,
            TimestampTicks::from_ticks(ticks),
            &telemetry.telemetry(),
            &imu,
            &packet,
        ));
    }

    assert_eq!(
        state.all_data_payloads().ride_state().darkride(),
        FloatOutBoyDarkRideState::Upright
    );
}

#[test]
fn running_darkride_wheelslip_uses_float_out_boy_thirty_millisecond_runaway_stop() {
    let telemetry = FirmwareTest::new().with_motor_erpm(1500.0);
    telemetry.set_imu_ready(true);
    let payloads = darkride_no_footpads_payloads(FloatOutBoyMode::Normal);
    let ride_state = payloads
        .ride_state()
        .with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let mut state = FloatOutBoyPackageState::new(payloads.with_ride_state(ride_state));
    state
        .darkride
        .start_fault_timer_for_test(TimestampTicks::from_ticks(0));
    state
        .faults
        .switch
        .restart(TimestampTicks::from_ticks(10_000));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(10_301),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        ride_state.stop_condition(),
        FloatOutBoyStopCondition::ReverseStop
    );
}

#[test]
fn running_upright_wheelslip_does_not_use_darkride_runaway_timer() {
    let telemetry = FirmwareTest::new().with_motor_erpm(1500.0);
    telemetry.set_imu_ready(true);
    let payloads = running_payloads(FloatOutBoyMode::Normal);
    let ride_state = payloads
        .ride_state()
        .with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let mut state = FloatOutBoyPackageState::new(payloads.with_ride_state(ride_state));
    state
        .darkride
        .start_fault_timer_for_test(TimestampTicks::from_ticks(0));
    state
        .faults
        .switch
        .restart(TimestampTicks::from_ticks(10_000));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(10_301),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
}

#[test]
fn app_data_running_flywheel_pressed_footpad_stops_like_upstream_fix() {
    // Refloat commit 9dbd1b0 broadens RUNNING FLYWHEEL shutdown from both
    // footpads to any pressed sensor before writing READY through `state_stop`.
    let lifecycle = TimestampTicks::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Flywheel,
    ));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        &telemetry.telemetry(),
        &imu,
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        ride_state.stop_condition(),
        FloatOutBoyStopCondition::SwitchHalf
    );
}

#[test]
fn app_data_running_flywheel_stop_clears_wheelslip_like_float_out_boy_state_stop() {
    // C map: the same `state_stop` write that makes the run state READY also
    // clears wheelslip at `third_party/float-out-boy/src/state.c:29-33`.
    let lifecycle = TimestampTicks::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Flywheel,
    );
    let ride_state = payloads
        .ride_state()
        .with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let mut state = FloatOutBoyPackageState::new(payloads.with_ride_state(ride_state));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        &telemetry.telemetry(),
        &imu,
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.wheelslip(), FloatOutBoyWheelSlipState::None);
}

#[test]
fn app_data_running_darkride_footpads_stop_like_float_out_boy_fault_check() {
    // C map: darkride still hits the shared `can_engage(d)` stop branch at
    // `third_party/float-out-boy/src/main.c:387-390` and then writes READY through
    // `state_stop` at `third_party/float-out-boy/src/state.c:29-33`.
    let lifecycle = TimestampTicks::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(darkride_payloads(FloatOutBoyMode::Normal));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        &telemetry.telemetry(),
        &imu,
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        ride_state.stop_condition(),
        FloatOutBoyStopCondition::SwitchHalf
    );
}

#[test]
fn app_data_running_darkride_timed_low_erpm_stops_like_float_out_boy_fault_check() {
    // C map: darkride reverse-stops above 300 ERPM after 500ms at
    // `third_party/float-out-boy/src/main.c:374-383`.
    let lifecycle = TimestampTicks::from_ticks(5_001);
    let telemetry = FirmwareTest::new().with_motor_erpm(500.0);
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(darkride_payloads(FloatOutBoyMode::Normal));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        &telemetry.telemetry(),
        &imu,
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        ride_state.stop_condition(),
        FloatOutBoyStopCondition::ReverseStop
    );
}

#[test]
fn app_data_running_darkride_enabled_high_roll_stops_like_float_out_boy_fault_check() {
    // C map: non-darkride `check_faults(d)` stops immediately when darkride
    // faults are enabled and roll is 100-135 degrees at
    // `third_party/float-out-boy/src/main.c:465-470`.
    let lifecycle = TimestampTicks::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(110.0),
        AngleRadians::from_radians(0.0),
        AngleRadians::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let payloads = running_payloads(FloatOutBoyMode::Normal);
    let no_footpads = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.0),
        Voltage::from_volts(0.0),
        FloatOutBoyFootpadState::None,
    );
    let mut state = FloatOutBoyPackageState::new(payloads.with_footpad(no_footpads));
    edit_config(&mut state, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::DARKRIDE_FIELD, true));
    });

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        &telemetry.telemetry(),
        &imu,
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::Roll);
}

#[test]
fn app_data_running_darkride_no_footpads_does_not_use_normal_full_switch_fault() {
    // C map: darkride still uses the dedicated fault branch, not the normal
    // full-switch path at `third_party/float-out-boy/src/main.c:392-425`.
    let lifecycle = TimestampTicks::from_ticks(0);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state =
        FloatOutBoyPackageState::new(darkride_no_footpads_payloads(FloatOutBoyMode::Normal));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        &telemetry.telemetry(),
        &imu,
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Running);
    assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::None);
}

fn full_switch_stopped_state(
    dirty_landings_enabled: bool,
) -> (FloatOutBoyPackageState, FirmwareTest, TimestampTicks) {
    full_switch_stopped_state_with_pitch(dirty_landings_enabled, AngleRadians::ZERO)
}

fn full_switch_stopped_state_with_pitch(
    dirty_landings_enabled: bool,
    pitch: AngleRadians,
) -> (FloatOutBoyPackageState, FirmwareTest, TimestampTicks) {
    let stop_ticks = TimestampTicks::from_ticks(100_000);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(AngleRadians::ZERO, pitch, AngleRadians::ZERO);
    let mut state = FloatOutBoyPackageState::new(upright_no_footpads_payloads());
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
            AngleDegrees::from_degrees(4.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::DIRTY_LANDINGS_FIELD,
            dirty_landings_enabled
        ));
    });

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        stop_ticks,
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    assert_eq!(
        state.all_data_payloads().ride_state().stop_condition(),
        FloatOutBoyStopCondition::SwitchFull
    );
    (state, telemetry, stop_ticks)
}

fn prepare_ready_engagement(state: &mut FloatOutBoyPackageState, pitch: AngleRadians) {
    state.all_data_payloads =
        state
            .all_data_payloads()
            .with_footpad(FloatOutBoyFootpadSample::new(
                Voltage::from_volts(0.8),
                Voltage::from_volts(0.8),
                FloatOutBoyFootpadState::Both,
            ));
    state.set_balance_filter_for_test(balance_filter_with_pitch(pitch));
}

fn tick_ready_engagement(
    state: &mut FloatOutBoyPackageState,
    telemetry: &FirmwareTest,
    ticks: TimestampTicks,
) -> FloatOutBoyRunState {
    assert!(tick_float_out_boy_state_and_handle_packet(
        state,
        ticks,
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    state.all_data_payloads().ride_state().run_state()
}

#[test]
fn full_switch_stop_temporarily_adds_dirty_landing_pitch_margin_like_refloat() {
    let (mut state, telemetry, stop_ticks) = full_switch_stopped_state(true);
    prepare_ready_engagement(&mut state, AngleRadians::from_degrees(8.0));

    assert_eq!(
        tick_ready_engagement(
            &mut state,
            &telemetry,
            TimestampTicks::from_ticks(stop_ticks.as_ticks() + 1),
        ),
        FloatOutBoyRunState::Running
    );
}

#[test]
fn dirty_landing_margin_requires_the_config_flag() {
    let (mut state, telemetry, stop_ticks) = full_switch_stopped_state(false);
    prepare_ready_engagement(&mut state, AngleRadians::from_degrees(8.0));

    assert_eq!(
        tick_ready_engagement(
            &mut state,
            &telemetry,
            TimestampTicks::from_ticks(stop_ticks.as_ticks() + 1),
        ),
        FloatOutBoyRunState::Ready
    );
}

#[test]
fn dirty_landing_margin_expires_strictly_after_one_second_like_refloat() {
    for (elapsed_ticks, expected) in [
        (10_000, FloatOutBoyRunState::Running),
        (10_001, FloatOutBoyRunState::Ready),
    ] {
        let (mut state, telemetry, stop_ticks) = full_switch_stopped_state(true);
        prepare_ready_engagement(&mut state, AngleRadians::from_degrees(8.0));

        assert_eq!(
            tick_ready_engagement(
                &mut state,
                &telemetry,
                TimestampTicks::from_ticks(stop_ticks.as_ticks() + elapsed_ticks),
            ),
            expected
        );
    }
}

#[test]
fn full_switch_stop_refreshes_dirty_landing_window_while_pitch_fault_is_pending() {
    let (mut state, telemetry, stop_ticks) =
        full_switch_stopped_state_with_pitch(true, AngleRadians::from_degrees(70.0));
    telemetry.set_imu_attitude(AngleRadians::ZERO, AngleRadians::ZERO, AngleRadians::ZERO);
    prepare_ready_engagement(&mut state, AngleRadians::from_degrees(8.0));

    assert_eq!(
        tick_ready_engagement(
            &mut state,
            &telemetry,
            TimestampTicks::from_ticks(stop_ticks.as_ticks() + 1),
        ),
        FloatOutBoyRunState::Running
    );
}

#[test]
fn dirty_landing_window_uses_current_config_instead_of_refloat_stale_cache() {
    let (mut state, telemetry, stop_ticks) = full_switch_stopped_state(true);
    prepare_ready_engagement(&mut state, AngleRadians::from_degrees(8.0));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::DIRTY_LANDINGS_FIELD,
            false
        ));
    });

    assert_eq!(
        tick_ready_engagement(
            &mut state,
            &telemetry,
            TimestampTicks::from_ticks(stop_ticks.as_ticks() + 1),
        ),
        FloatOutBoyRunState::Ready
    );
}

#[test]
fn app_data_running_roll_stopped_after_delay_like_float_out_boy_fault_check() {
    // C map: roll stops above `fault_roll` after `fault_delay_roll` at
    // `third_party/float-out-boy/src/main.c:474-482`.
    let lifecycle = TimestampTicks::from_ticks(3_000);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(70.0),
        AngleRadians::from_radians(0.0),
        AngleRadians::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(running_payloads(FloatOutBoyMode::Normal));
    let setpoints_before_stop = state.all_data_payloads().setpoints();

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        &telemetry.telemetry(),
        &imu,
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::Roll);
    // Upstream `state_stop` leaves modifier state intact; READY suppresses motor
    // output, and the next `engage` clears it through `reset_runtime_vars`.
    assert_eq!(state.all_data_payloads().setpoints(), setpoints_before_stop);
    assert!(!state.apply_requested_motor_current(&telemetry.motor()));
    assert_eq!(telemetry.current_command_count(), 0);
}

#[test]
fn app_data_running_pitch_stopped_after_delay_like_float_out_boy_fault_check() {
    // C map: pitch stops above `fault_pitch` after `fault_delay_pitch` when
    // remote setpoint is below 30 degrees at
    // `third_party/float-out-boy/src/main.c:497-503`.
    let lifecycle = TimestampTicks::from_ticks(3_000);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_radians(0.0),
        AngleRadians::from_degrees(70.0),
        AngleRadians::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(running_payloads(FloatOutBoyMode::Normal));
    state.initialize_frequency_tracking(
        SampleRate::from_hertz(832.0),
        TimestampTicks::from_ticks(0),
    );
    configure_startup_click(&mut state, WireByte::new(6));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
            AngleDegrees::from_degrees(4.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::DIRTY_LANDINGS_FIELD,
            true
        ));
    });

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        &telemetry.telemetry(),
        &imu,
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::Pitch);
    assert!(state.apply_motor_control(&telemetry.motor(), ride_state.run_state(), lifecycle));
    assert_f32_eq!(telemetry.commanded_current().current().as_amps(), 6.0);

    telemetry.set_imu_attitude(AngleRadians::ZERO, AngleRadians::ZERO, AngleRadians::ZERO);
    prepare_ready_engagement(&mut state, AngleRadians::from_degrees(8.0));
    assert_eq!(
        tick_ready_engagement(
            &mut state,
            &telemetry,
            TimestampTicks::from_ticks(lifecycle.as_ticks() + 1),
        ),
        FloatOutBoyRunState::Ready
    );
}

#[test]
fn app_data_running_darkride_simple_start_single_footpad_stops_during_engage_grace() {
    // C map: darkride's `can_engage(d)` branch stops immediately when a single
    // footpad becomes eligible to engage again at
    // `third_party/float-out-boy/src/main.c:387-390`.
    let lifecycle = TimestampTicks::from_ticks(5_000);
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let ride_state = payloads
        .ride_state()
        .with_darkride(FloatOutBoyDarkRideState::Active);
    let single_footpad = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.8),
        Voltage::from_volts(0.0),
        FloatOutBoyFootpadState::Left,
    );
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_ride_state(ride_state)
            .with_footpad(single_footpad),
    );
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::SIMPLESTART_FIELD,
            true
        ));
    });

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        &telemetry.telemetry(),
        &imu,
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        ride_state.stop_condition(),
        FloatOutBoyStopCondition::SwitchHalf
    );
}

#[test]
fn app_data_running_darkride_high_erpm_stops_like_float_out_boy_fault_check() {
    // C map: darkride high-ERPM stops through the reverse-stop branch at
    // `third_party/float-out-boy/src/main.c:361-380` before `state_stop` writes READY.
    let lifecycle = TimestampTicks::from_ticks(0);
    let telemetry = FirmwareTest::new().with_motor_erpm(2100.0);
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(darkride_payloads(FloatOutBoyMode::Normal));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        &telemetry.telemetry(),
        &imu,
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        ride_state.stop_condition(),
        FloatOutBoyStopCondition::ReverseStop
    );
}

#[test]
fn engage_refreshes_switch_fault_timers() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    let mut state = FloatOutBoyPackageState::new(payloads);
    state.set_balance_filter_for_test(balance_filter_with_pitch(AngleRadians::ZERO));
    state.refresh_footpad_runtime_state(
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(3.0)),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(3.0)),
    );
    let tick = TimestampTicks::from_ticks(50_000);
    let initial = TimestampTicks::from_ticks(0);
    state.faults.switch.restart(initial);
    state.faults.switch_half.restart(initial);
    state.faults.angle_roll.restart(initial);
    state.faults.angle_pitch.restart(initial);

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        tick,
        &telemetry.telemetry(),
        &imu,
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
    assert_eq!(state.faults.switch.started(), tick);
    assert_eq!(state.faults.switch_half.started(), tick);
    assert_eq!(state.faults.angle_roll.started(), tick);
    assert_eq!(state.faults.angle_pitch.started(), tick);
}

#[test]
fn imu_timeout_stops_running_and_requires_recovery_grace_before_engaging() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let motor = telemetry.motor();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let mut state = FloatOutBoyPackageState::new(payloads);
    state.set_balance_filter_for_test(balance_filter_with_pitch(AngleRadians::ZERO));
    state.initialize_imu_timeout(TimestampTicks::from_ticks(0));

    // > 0.1s (1,000 ticks at 10 kHz) without IMU samples triggers timeout.
    let timeout_tick = TimestampTicks::from_ticks(1_001);
    let _ = state.refresh_main_loop_runtime_state(
        &telemetry.telemetry(),
        &imu,
        &motor,
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(3.0)),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(3.0)),
        timeout_tick,
    );

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        ride_state.stop_condition(),
        FloatOutBoyStopCondition::ImuTimeout
    );
    assert_eq!(
        state.all_data_payloads().beep_reason(),
        crate::protocol::FloatOutBoyBeepReason::Error
    );
    assert_eq!(state.alert_tracker.active_alert_mask(), 0b10);

    // Samples resume at tick 2_000, clearing the timeout, yet engage stays
    // blocked across the 0.2s (2,000-tick) recovery grace window.
    state
        .imu_timeout
        .record_sample(TimestampTicks::from_ticks(2_000));
    let _ = state.refresh_main_loop_runtime_state(
        &telemetry.telemetry(),
        &imu,
        &motor,
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(3.0)),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(3.0)),
        TimestampTicks::from_ticks(2_500),
    );
    assert_eq!(state.alert_tracker.active_alert_mask(), 0);
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );

    // Strictly past 0.2s after timeout_ticks cleared (1_001 + 2_001 = 3_002)
    // with fresh IMU sample at 3_000 allows normal READY -> RUNNING engagement.
    state
        .imu_timeout
        .record_sample(TimestampTicks::from_ticks(3_000));
    let _ = state.refresh_main_loop_runtime_state(
        &telemetry.telemetry(),
        &imu,
        &motor,
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(3.0)),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(3.0)),
        TimestampTicks::from_ticks(3_002),
    );
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
}

#[test]
fn imu_timeout_keeps_darkride_ready_until_settled_and_preserves_fw_fault_beep_priority() {
    let telemetry = FirmwareTest::new()
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let motor = telemetry.motor();
    let mut state = FloatOutBoyPackageState::new(darkride_payloads(FloatOutBoyMode::Normal));
    state.set_balance_filter_for_test(balance_filter_with_pitch(AngleRadians::ZERO));
    state.initialize_imu_timeout(TimestampTicks::from_ticks(0));

    let _ = state.refresh_main_loop_runtime_state(
        &telemetry.telemetry(),
        &imu,
        &motor,
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        TimestampTicks::from_ticks(1_001),
    );

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        ride_state.stop_condition(),
        FloatOutBoyStopCondition::ImuTimeout
    );
    assert_eq!(
        state.all_data_payloads().beep_reason(),
        crate::protocol::FloatOutBoyBeepReason::FirmwareFault
    );
}

#[test]
fn ready_idle_alert_does_not_overwrite_imu_timeout_or_fw_fault_beep_reason() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let motor = telemetry.motor();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    state.set_balance_filter_for_test(balance_filter_with_pitch(AngleRadians::ZERO));
    state.initialize_imu_timeout(TimestampTicks::from_ticks(18_600_000));

    // > 30 min idle + > 60s nag triggers READY idle alert while IMU timeout is active.
    let _ = state.refresh_main_loop_runtime_state(
        &telemetry.telemetry(),
        &imu,
        &motor,
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        TimestampTicks::from_ticks(18_610_000),
    );
    let _ = state.refresh_main_loop_runtime_state(
        &telemetry.telemetry(),
        &imu,
        &motor,
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        TimestampTicks::from_ticks(19_300_000),
    );

    assert_eq!(
        state.all_data_payloads().beep_reason(),
        crate::protocol::FloatOutBoyBeepReason::Error
    );

    let telemetry =
        telemetry.with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    let _ = state.refresh_main_loop_runtime_state(
        &telemetry.telemetry(),
        &telemetry.imu(),
        &telemetry.motor(),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        TimestampTicks::from_ticks(19_910_000),
    );
    assert_eq!(
        state.all_data_payloads().beep_reason(),
        crate::protocol::FloatOutBoyBeepReason::FirmwareFault
    );
}

#[test]
fn darkride_active_does_not_trigger_upright_quickstop_like_refloat() {
    let telemetry = FirmwareTest::new().with_motor_erpm(50.0);
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(170.0),
        AngleRadians::from_degrees(20.0),
        AngleRadians::ZERO,
    );
    let mut state =
        FloatOutBoyPackageState::new(darkride_no_footpads_payloads(FloatOutBoyMode::Normal));
    edit_config(&mut state, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::DARKRIDE_FIELD, true));
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::QUICKSTOP_FIELD, true));
    });

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(1),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Running);
    assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::None);
}

#[test]
fn darkride_active_does_not_trigger_upright_reversestop_no_footpads_like_refloat() {
    let telemetry = FirmwareTest::new().with_motor_erpm(0.0);
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(170.0),
        AngleRadians::ZERO,
        AngleRadians::ZERO,
    );
    let payloads = darkride_no_footpads_payloads(FloatOutBoyMode::Normal);
    let ride_state = payloads
        .ride_state()
        .with_setpoint_adjustment(crate::protocol::FloatOutBoySetpointAdjustment::ReverseStop);
    let mut state = FloatOutBoyPackageState::new(payloads.with_ride_state(ride_state));
    edit_config(&mut state, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::DARKRIDE_FIELD, true));
        assert!(config.set(
            crate::config::FloatOutBoyFaultConfig::REVERSESTOP_FIELD,
            true
        ));
    });

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(1),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Running);
    assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::None);
}

#[test]
fn reverse_stop_no_footpads_refreshes_dirty_landing_window_and_ready_ticks_do_not_extend_it() {
    let stop_ticks = TimestampTicks::from_ticks(100_000);
    let telemetry = FirmwareTest::new().with_motor_erpm(-300.0);
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::ZERO,
        AngleRadians::from_degrees(70.0),
        AngleRadians::ZERO,
    );
    let payloads = upright_no_footpads_payloads();
    let ride_state = payloads
        .ride_state()
        .with_setpoint_adjustment(crate::protocol::FloatOutBoySetpointAdjustment::ReverseStop);
    let build_stopped_state = || {
        let mut s = FloatOutBoyPackageState::new(payloads.with_ride_state(ride_state));
        edit_config(&mut s, |config| {
            assert!(config.set(
                crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
                AngleDegrees::from_degrees(4.0)
            ));
            assert!(config.set(
                crate::config::FloatOutBoyStartupConfig::DIRTY_LANDINGS_FIELD,
                true
            ));
        });
        // Pitch fault is pending (started 100 ms before stop, below pitch delay), while
        // switch timers were refreshed so ReverseStopNoFootpads owns the SwitchFull stop.
        s.faults.switch.restart(TimestampTicks::from_ticks(99_900));
        s.faults
            .angle_pitch
            .restart(TimestampTicks::from_ticks(99_000));

        assert!(tick_float_out_boy_state_and_handle_packet(
            &mut s,
            stop_ticks,
            &telemetry.telemetry(),
            &telemetry.imu(),
            &[
                crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
            ],
        ));
        assert_eq!(
            s.all_data_payloads().ride_state().stop_condition(),
            FloatOutBoyStopCondition::SwitchFull
        );
        s
    };
    let mut state = build_stopped_state();
    let mut expiring_state = build_stopped_state();

    // An intermediate Ready tick with no footpads must not extend the 1 s dirty-landing window.
    telemetry.set_imu_attitude(AngleRadians::ZERO, AngleRadians::ZERO, AngleRadians::ZERO);
    assert_eq!(
        tick_ready_engagement(&mut state, &telemetry, TimestampTicks::from_ticks(105_000),),
        FloatOutBoyRunState::Ready
    );
    prepare_ready_engagement(&mut state, AngleRadians::from_degrees(8.0));
    assert_eq!(
        tick_ready_engagement(&mut state, &telemetry, TimestampTicks::from_ticks(109_500),),
        FloatOutBoyRunState::Running
    );

    // After the intermediate Ready tick at 105_000, the window still expires at 110_001.
    assert_eq!(
        tick_ready_engagement(
            &mut expiring_state,
            &telemetry,
            TimestampTicks::from_ticks(105_000),
        ),
        FloatOutBoyRunState::Ready
    );
    prepare_ready_engagement(&mut expiring_state, AngleRadians::from_degrees(8.0));
    assert_eq!(
        tick_ready_engagement(
            &mut expiring_state,
            &telemetry,
            TimestampTicks::from_ticks(110_001),
        ),
        FloatOutBoyRunState::Ready
    );
}

#[test]
fn darkride_low_erpm_timer_survives_brief_high_erpm_excursion_like_refloat() {
    let telemetry = FirmwareTest::new().with_motor_erpm(0.0);
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(170.0),
        AngleRadians::ZERO,
        AngleRadians::ZERO,
    );
    let mut state =
        FloatOutBoyPackageState::new(darkride_no_footpads_payloads(FloatOutBoyMode::Normal));
    edit_config(&mut state, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::DARKRIDE_FIELD, true));
    });
    let packet = [
        crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
    ];

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(0),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    let telemetry = telemetry.with_motor_erpm(500.0);
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(4_000),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );

    // Brief excursion above 1000 ERPM (< 100 ms) must not reset the 300..1000 ERPM timer.
    let telemetry = telemetry.with_motor_erpm(1_200.0);
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(4_500),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );

    let telemetry = telemetry.with_motor_erpm(500.0);
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(5_001),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        ride_state.stop_condition(),
        FloatOutBoyStopCondition::ReverseStop
    );
}

#[test]
fn production_upright_fault_collisions_preserve_refloat_priority() {
    let packet = [
        crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
    ];

    // Half-switch takes priority over simultaneous expired pitch fault.
    let telemetry = FirmwareTest::new().with_motor_erpm(0.0);
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::ZERO,
        AngleRadians::from_degrees(70.0),
        AngleRadians::ZERO,
    );
    let half_footpad = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(3.0),
        Voltage::ZERO,
        FloatOutBoyFootpadState::Left,
    );
    let mut half_vs_pitch = FloatOutBoyPackageState::new(
        running_payloads(FloatOutBoyMode::Normal).with_footpad(half_footpad),
    );
    edit_config(&mut half_vs_pitch, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyFaultConfig::DUAL_SWITCH_FIELD,
            false
        ));
    });
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut half_vs_pitch,
        TimestampTicks::from_ticks(10_000),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    assert_eq!(
        half_vs_pitch
            .all_data_payloads()
            .ride_state()
            .stop_condition(),
        FloatOutBoyStopCondition::SwitchHalf
    );
    drop(telemetry);

    // QuickStop takes priority over simultaneous expired pitch fault when switch timer is fresh.
    let telemetry = FirmwareTest::new().with_motor_erpm(50.0);
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::ZERO,
        AngleRadians::from_degrees(70.0),
        AngleRadians::ZERO,
    );
    let mut quickstop_vs_pitch = FloatOutBoyPackageState::new(upright_no_footpads_payloads());
    edit_config(&mut quickstop_vs_pitch, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::QUICKSTOP_FIELD, true));
    });
    quickstop_vs_pitch
        .faults
        .switch
        .restart(TimestampTicks::from_ticks(10_000));
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut quickstop_vs_pitch,
        TimestampTicks::from_ticks(10_000),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    assert_eq!(
        quickstop_vs_pitch
            .all_data_payloads()
            .ride_state()
            .stop_condition(),
        FloatOutBoyStopCondition::QuickStop
    );
}

#[test]
fn production_darkride_fault_collisions_preserve_refloat_priority() {
    let packet = [
        crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
    ];

    let telemetry = FirmwareTest::new().with_motor_erpm(2_100.0);
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(170.0),
        AngleRadians::from_degrees(70.0),
        AngleRadians::ZERO,
    );
    let mut erpm_vs_engage =
        FloatOutBoyPackageState::new(darkride_payloads(FloatOutBoyMode::Normal));
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut erpm_vs_engage,
        TimestampTicks::from_ticks(10_000),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    assert_eq!(
        erpm_vs_engage
            .all_data_payloads()
            .ride_state()
            .stop_condition(),
        FloatOutBoyStopCondition::ReverseStop
    );
    drop(telemetry);

    let telemetry = FirmwareTest::new().with_motor_erpm(0.0);
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(170.0),
        AngleRadians::from_degrees(70.0),
        AngleRadians::ZERO,
    );
    let mut engage_vs_pitch =
        FloatOutBoyPackageState::new(darkride_payloads(FloatOutBoyMode::Normal));
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut engage_vs_pitch,
        TimestampTicks::from_ticks(10_000),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    assert_eq!(
        engage_vs_pitch
            .all_data_payloads()
            .ride_state()
            .stop_condition(),
        FloatOutBoyStopCondition::SwitchHalf
    );
}

#[test]
fn flip_upright_to_darkride_preserves_shared_switch_timer_continuity() {
    let packet = [
        crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
    ];
    let telemetry = FirmwareTest::new().with_motor_erpm(1_200.0);
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(AngleRadians::ZERO, AngleRadians::ZERO, AngleRadians::ZERO);
    let mut flip_state = FloatOutBoyPackageState::new(upright_no_footpads_payloads());
    edit_config(&mut flip_state, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::DARKRIDE_FIELD, true));
    });

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut flip_state,
        TimestampTicks::from_ticks(0),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    assert_eq!(
        flip_state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );

    // At 120 ms (below upright switch delay, above darkride 100 ms high-ERPM delay), flip > 150 deg.
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(160.0),
        AngleRadians::ZERO,
        AngleRadians::ZERO,
    );
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut flip_state,
        TimestampTicks::from_ticks(1_200),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    let ride_state = flip_state.all_data_payloads().ride_state();
    assert_eq!(ride_state.darkride(), FloatOutBoyDarkRideState::Active);
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        ride_state.stop_condition(),
        FloatOutBoyStopCondition::ReverseStop
    );
}

#[test]
fn upright_reversestop_footpad_release_beats_quickstop() {
    let packet = [
        crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
    ];
    let telemetry = FirmwareTest::new().with_motor_erpm(-175.0);
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::ZERO,
        AngleRadians::from_degrees(-15.0),
        AngleRadians::ZERO,
    );
    let payloads = upright_no_footpads_payloads();
    let payloads = payloads.with_ride_state(
        payloads
            .ride_state()
            .with_setpoint_adjustment(crate::protocol::FloatOutBoySetpointAdjustment::ReverseStop),
    );
    let mut state = FloatOutBoyPackageState::new(payloads);
    edit_config(&mut state, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::QUICKSTOP_FIELD, true));
    });
    state
        .faults
        .switch
        .restart(TimestampTicks::from_ticks(10_000));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(10_000),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        ride_state.stop_condition(),
        FloatOutBoyStopCondition::SwitchFull
    );
}

#[test]
fn flywheel_footpad_press_latches_abort_even_when_roll_fault_expires() {
    let packet = [
        crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
    ];
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(80.0),
        AngleRadians::ZERO,
        AngleRadians::ZERO,
    );
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Flywheel,
    ));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(5_000),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    let stopped = state.all_data_payloads().ride_state();
    assert_eq!(stopped.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        stopped.stop_condition(),
        FloatOutBoyStopCondition::SwitchHalf
    );

    // Releasing the footpad on the next READY tick still restores Normal mode.
    state.all_data_payloads =
        state
            .all_data_payloads()
            .with_footpad(FloatOutBoyFootpadSample::new(
                Voltage::ZERO,
                Voltage::ZERO,
                FloatOutBoyFootpadState::None,
            ));
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(5_010),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal
    );
}

#[test]
fn engage_restarts_angle_fault_timers_for_first_running_ticks() {
    let packet = [
        crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
    ];
    let telemetry = FirmwareTest::new().with_motor_erpm(0.0);
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(180.0),
        AngleRadians::from_degrees(65.0),
        AngleRadians::ZERO,
    );
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    let mut state = FloatOutBoyPackageState::new(
        payloads.with_ride_state(
            payloads
                .ride_state()
                .with_darkride(FloatOutBoyDarkRideState::Active),
        ),
    );
    state.set_balance_filter_for_test(balance_filter_with_pitch(AngleRadians::ZERO));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
            AngleDegrees::from_degrees(70.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyFaultConfig::PITCH_FIELD,
            WireByte::new(60)
        ));
    });

    // Waited 0.6 s in READY (stale angle timers from tick 0); engage resets them.
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(6_000),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );

    // First RUNNING tick at 500 ERPM and 65 deg pitch must not immediately stop.
    drop(telemetry);
    let running_telemetry = FirmwareTest::new().with_motor_erpm(500.0);
    running_telemetry.set_imu_ready(true);
    running_telemetry.set_imu_attitude(
        AngleRadians::from_degrees(180.0),
        AngleRadians::from_degrees(65.0),
        AngleRadians::ZERO,
    );
    state.all_data_payloads =
        state
            .all_data_payloads()
            .with_footpad(FloatOutBoyFootpadSample::new(
                Voltage::ZERO,
                Voltage::ZERO,
                FloatOutBoyFootpadState::None,
            ));
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(6_050),
        &running_telemetry.telemetry(),
        &running_telemetry.imu(),
        &packet,
    ));
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
}
