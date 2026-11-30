use super::super::test_support::{
    balance_filter_with_pitch, configure_startup_click, edit_config,
    sample_all_data_payloads_with_ride_state, tick_float_out_boy_state_and_handle_packet,
};
use super::FloatOutBoyPackageState;
use crate::domain::{
    FloatOutBoyAllDataBasePayload, FloatOutBoyAllDataPayloads, FloatOutBoyAllDataStatus,
    FloatOutBoyDarkRideState, FloatOutBoyFootpadSample, FloatOutBoyFootpadState, FloatOutBoyMode,
    FloatOutBoyRunState, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};
use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;

fn running_payloads(mode: FloatOutBoyMode) -> FloatOutBoyAllDataPayloads {
    sample_all_data_payloads_with_ride_state(FloatOutBoyRunState::Running, mode)
}

fn darkride_payloads(mode: FloatOutBoyMode) -> FloatOutBoyAllDataPayloads {
    let payloads = running_payloads(mode);
    let base = payloads.base();
    let ride_state = base
        .status()
        .ride_state()
        .with_darkride(FloatOutBoyDarkRideState::Active);
    FloatOutBoyAllDataPayloads::from_groups(
        FloatOutBoyAllDataBasePayload::new(
            base.balance_current(),
            base.attitude(),
            FloatOutBoyAllDataStatus::new(ride_state, base.status().beep_reason()),
            base.footpad(),
            base.setpoints(),
            base.booster_torque(),
            base.motor(),
        ),
        payloads.mode2(),
        payloads.mode3(),
        payloads.mode4(),
    )
}

fn darkride_no_footpads_payloads(mode: FloatOutBoyMode) -> FloatOutBoyAllDataPayloads {
    let payloads = darkride_payloads(mode);
    let base = payloads.base();
    let no_footpads = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.0),
        Voltage::from_volts(0.0),
        FloatOutBoyFootpadState::None,
    );
    FloatOutBoyAllDataPayloads::from_groups(
        FloatOutBoyAllDataBasePayload::new(
            base.balance_current(),
            base.attitude(),
            base.status(),
            no_footpads,
            base.setpoints(),
            base.booster_torque(),
            base.motor(),
        ),
        payloads.mode2(),
        payloads.mode3(),
        payloads.mode4(),
    )
}

fn upright_no_footpads_payloads() -> FloatOutBoyAllDataPayloads {
    let payloads = running_payloads(FloatOutBoyMode::Normal);
    let base = payloads.base();
    let no_footpads =
        FloatOutBoyFootpadSample::new(Voltage::ZERO, Voltage::ZERO, FloatOutBoyFootpadState::None);
    FloatOutBoyAllDataPayloads::from_groups(
        FloatOutBoyAllDataBasePayload::new(
            base.balance_current(),
            base.attitude(),
            base.status(),
            no_footpads,
            base.setpoints(),
            base.booster_torque(),
            base.motor(),
        ),
        payloads.mode2(),
        payloads.mode3(),
        payloads.mode4(),
    )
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
        let telemetry = FirmwareTest::new().with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(erpm)),
            VehicleSpeed::new(Speed::ZERO),
            TotalMotorCurrent::new(Current::ZERO),
            InputCurrent::new(Current::ZERO),
            DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
        );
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
            telemetry.telemetry(),
            telemetry.imu(),
            &[
                crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
            ],
        ));
        state.refresh_footpad_runtime_state(
            AdcVoltage::new(Voltage::from_volts(adc1)),
            AdcVoltage::new(Voltage::from_volts(adc2)),
        );
        assert_eq!(
            state.all_data_payloads().base().footpad().state(),
            expected_footpad
        );

        for (ticks, expected_run_state) in [
            (32_500, FloatOutBoyRunState::Running),
            (32_501, expected_final_state),
        ] {
            assert!(tick_float_out_boy_state_and_handle_packet(
                &mut state,
                TimestampTicks::from_ticks(ticks),
                telemetry.telemetry(),
                telemetry.imu(),
                &[
                    crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                    crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
                ],
            ));
            assert_eq!(
                state
                    .all_data_payloads()
                    .base()
                    .status()
                    .ride_state()
                    .run_state(),
                expected_run_state,
                "footpad={expected_footpad:?} ticks={ticks}",
            );
        }
        assert_eq!(
            state
                .all_data_payloads()
                .base()
                .status()
                .ride_state()
                .stop_condition(),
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
    let telemetry = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::ZERO),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
    );
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(AngleRadians::ZERO, AngleRadians::ZERO, AngleRadians::ZERO);
    let mut state = FloatOutBoyPackageState::new(running_payloads(FloatOutBoyMode::Normal));

    for ticks in [0, 2_501, 10_001] {
        assert!(tick_float_out_boy_state_and_handle_packet(
            &mut state,
            TimestampTicks::from_ticks(ticks),
            telemetry.telemetry(),
            telemetry.imu(),
            &[
                crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
            ],
        ));
        let ride_state = state.all_data_payloads().ride_state();
        assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Running);
        assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::None);
    }

    assert!(state.apply_motor_control(
        telemetry.motor(),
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
        crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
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
            telemetry.telemetry(),
            imu,
            &packet,
        ));
        assert_eq!(
            state
                .all_data_payloads()
                .base()
                .status()
                .ride_state()
                .darkride(),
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
        crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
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
            telemetry.telemetry(),
            imu,
            &packet,
        ));
    }

    assert_eq!(
        state
            .all_data_payloads()
            .base()
            .status()
            .ride_state()
            .darkride(),
        FloatOutBoyDarkRideState::Upright
    );
}

#[test]
fn running_darkride_wheelslip_uses_float_out_boy_thirty_millisecond_runaway_stop() {
    let telemetry = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1500.0)),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
    );
    telemetry.set_imu_ready(true);
    let payloads = darkride_no_footpads_payloads(FloatOutBoyMode::Normal);
    let base = payloads.base();
    let ride_state = base
        .status()
        .ride_state()
        .with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let base = FloatOutBoyAllDataBasePayload::new(
        base.balance_current(),
        base.attitude(),
        FloatOutBoyAllDataStatus::new(ride_state, base.status().beep_reason()),
        base.footpad(),
        base.setpoints(),
        base.booster_torque(),
        base.motor(),
    );
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::from_groups(
        base,
        payloads.mode2(),
        payloads.mode3(),
        payloads.mode4(),
    ));
    state.upside_down_flags.started = true;
    state
        .upside_down_fault_ticks
        .restart(TimestampTicks::from_ticks(0));
    state
        .fault_switch_ticks
        .restart(TimestampTicks::from_ticks(10_000));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(10_301),
        telemetry.telemetry(),
        telemetry.imu(),
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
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
    let telemetry = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1500.0)),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
    );
    telemetry.set_imu_ready(true);
    let payloads = running_payloads(FloatOutBoyMode::Normal);
    let base = payloads.base();
    let ride_state = base
        .status()
        .ride_state()
        .with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let base = FloatOutBoyAllDataBasePayload::new(
        base.balance_current(),
        base.attitude(),
        FloatOutBoyAllDataStatus::new(ride_state, base.status().beep_reason()),
        base.footpad(),
        base.setpoints(),
        base.booster_torque(),
        base.motor(),
    );
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::from_groups(
        base,
        payloads.mode2(),
        payloads.mode3(),
        payloads.mode4(),
    ));
    state.upside_down_flags.started = true;
    state
        .upside_down_fault_ticks
        .restart(TimestampTicks::from_ticks(0));
    state
        .fault_switch_ticks
        .restart(TimestampTicks::from_ticks(10_000));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(10_301),
        telemetry.telemetry(),
        telemetry.imu(),
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    assert_eq!(
        state
            .all_data_payloads()
            .base()
            .status()
            .ride_state()
            .run_state(),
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
        telemetry.telemetry(),
        imu,
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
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
    let base = payloads.base();
    let ride_state = base
        .status()
        .ride_state()
        .with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let base = FloatOutBoyAllDataBasePayload::new(
        base.balance_current(),
        base.attitude(),
        FloatOutBoyAllDataStatus::new(ride_state, base.status().beep_reason()),
        base.footpad(),
        base.setpoints(),
        base.booster_torque(),
        base.motor(),
    );
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::from_groups(
        base,
        payloads.mode2(),
        payloads.mode3(),
        payloads.mode4(),
    ));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        telemetry.telemetry(),
        imu,
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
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
        telemetry.telemetry(),
        imu,
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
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
    let telemetry = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(500.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(0.0)),
        TotalMotorCurrent::new(Current::from_amps(0.0)),
        InputCurrent::new(Current::from_amps(0.0)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
    );
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(darkride_payloads(FloatOutBoyMode::Normal));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        telemetry.telemetry(),
        imu,
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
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
    let base = payloads.base();
    let no_footpads = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.0),
        Voltage::from_volts(0.0),
        FloatOutBoyFootpadState::None,
    );
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::from_groups(
        FloatOutBoyAllDataBasePayload::new(
            base.balance_current(),
            base.attitude(),
            base.status(),
            no_footpads,
            base.setpoints(),
            base.booster_torque(),
            base.motor(),
        ),
        payloads.mode2(),
        payloads.mode3(),
        payloads.mode4(),
    ));
    edit_config(&mut state, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::DARKRIDE_FIELD, true));
    });

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        telemetry.telemetry(),
        imu,
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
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
        telemetry.telemetry(),
        imu,
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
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
        telemetry.telemetry(),
        telemetry.imu(),
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    assert_eq!(
        state
            .all_data_payloads()
            .base()
            .status()
            .ride_state()
            .stop_condition(),
        FloatOutBoyStopCondition::SwitchFull
    );
    (state, telemetry, stop_ticks)
}

fn prepare_ready_engagement(state: &mut FloatOutBoyPackageState, pitch: AngleRadians) {
    let payloads = state.all_data_payloads();
    let base = payloads.base();
    state.all_data_payloads = FloatOutBoyAllDataPayloads::from_groups(
        FloatOutBoyAllDataBasePayload::new(
            base.balance_current(),
            base.attitude(),
            base.status(),
            FloatOutBoyFootpadSample::new(
                Voltage::from_volts(0.8),
                Voltage::from_volts(0.8),
                FloatOutBoyFootpadState::Both,
            ),
            base.setpoints(),
            base.booster_torque(),
            base.motor(),
        ),
        payloads.mode2(),
        payloads.mode3(),
        payloads.mode4(),
    );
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
        telemetry.telemetry(),
        telemetry.imu(),
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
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
        telemetry.telemetry(),
        imu,
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::Roll);
    // Upstream `state_stop` leaves modifier state intact; READY suppresses motor
    // output, and the next `engage` clears it through `reset_runtime_vars`.
    assert_eq!(
        state.all_data_payloads().base().setpoints(),
        setpoints_before_stop
    );
    assert!(!state.apply_requested_motor_current(telemetry.motor()));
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
        telemetry.telemetry(),
        imu,
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::Pitch);
    assert!(state.apply_motor_control(telemetry.motor(), ride_state.run_state(), lifecycle));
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
    let base = payloads.base();
    let ride_state = base
        .status()
        .ride_state()
        .with_darkride(FloatOutBoyDarkRideState::Active);
    let single_footpad = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.8),
        Voltage::from_volts(0.0),
        FloatOutBoyFootpadState::Left,
    );
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::from_groups(
        FloatOutBoyAllDataBasePayload::new(
            base.balance_current(),
            base.attitude(),
            FloatOutBoyAllDataStatus::new(ride_state, base.status().beep_reason()),
            single_footpad,
            base.setpoints(),
            base.booster_torque(),
            base.motor(),
        ),
        payloads.mode2(),
        payloads.mode3(),
        payloads.mode4(),
    ));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::SIMPLESTART_FIELD,
            true
        ));
    });

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        telemetry.telemetry(),
        imu,
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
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
    let telemetry = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2100.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(0.0)),
        TotalMotorCurrent::new(Current::from_amps(0.0)),
        InputCurrent::new(Current::from_amps(0.0)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
    );
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(darkride_payloads(FloatOutBoyMode::Normal));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        lifecycle,
        telemetry.telemetry(),
        imu,
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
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
    state
        .fault_switch_ticks
        .restart(TimestampTicks::from_ticks(0));
    state
        .fault_switch_half_ticks
        .restart(TimestampTicks::from_ticks(0));

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        tick,
        telemetry.telemetry(),
        imu,
        &[
            crate::domain::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::domain::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
    assert_eq!(state.fault_switch_ticks.started(), tick);
    assert_eq!(state.fault_switch_half_ticks.started(), tick);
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
        telemetry.telemetry(),
        imu,
        motor,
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
        crate::domain::FloatOutBoyBeepReason::Error
    );
    assert_eq!(state.alert_tracker.active_alert_mask(), 0b10);

    // Samples resume at tick 2_000, clearing the timeout, yet engage stays
    // blocked across the 0.2s (2,000-tick) recovery grace window.
    state
        .imu_timeout
        .record_sample(TimestampTicks::from_ticks(2_000));
    let _ = state.refresh_main_loop_runtime_state(
        telemetry.telemetry(),
        imu,
        motor,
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
        telemetry.telemetry(),
        imu,
        motor,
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
        telemetry.telemetry(),
        imu,
        motor,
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
        crate::domain::FloatOutBoyBeepReason::FirmwareFault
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
        telemetry.telemetry(),
        imu,
        motor,
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        TimestampTicks::from_ticks(18_610_000),
    );
    let _ = state.refresh_main_loop_runtime_state(
        telemetry.telemetry(),
        imu,
        motor,
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        TimestampTicks::from_ticks(19_300_000),
    );

    assert_eq!(
        state.all_data_payloads().beep_reason(),
        crate::domain::FloatOutBoyBeepReason::Error
    );

    let telemetry =
        telemetry.with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    let _ = state.refresh_main_loop_runtime_state(
        telemetry.telemetry(),
        telemetry.imu(),
        telemetry.motor(),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        vescpkg_rs::AdcVoltage::new(Voltage::from_volts(0.0)),
        TimestampTicks::from_ticks(19_910_000),
    );
    assert_eq!(
        state.all_data_payloads().beep_reason(),
        crate::domain::FloatOutBoyBeepReason::FirmwareFault
    );
}
