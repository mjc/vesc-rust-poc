use super::super::test_support::{
    edit_config, sample_all_data_payloads_with_ride_state,
    tick_float_out_boy_state_and_handle_packet,
};
use super::FloatOutBoyPackageState;
use crate::protocol::{
    FloatOutBoyAllDataPayloads, FloatOutBoyDarkRideState, FloatOutBoyMode, FloatOutBoyRunState,
    FloatOutBoyStopCondition,
};
use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;

fn ready_darkride_payloads() -> FloatOutBoyAllDataPayloads {
    // C map: darkride READY fixtures keep the same startup payload shape
    // while forcing `FloatOutBoyDarkRideState::Active` for the READY branch in
    // `third_party/float-out-boy/src/main.c:1038-1054`.
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    let ride_state = payloads
        .ride_state()
        .with_darkride(FloatOutBoyDarkRideState::Active);
    payloads
        .with_balance_pitch(AngleRadians::ZERO)
        .with_ride_state(ride_state)
}

fn configure_ready_darkride_imu(firmware: &FirmwareTest) {
    // C map: Float Out Boy's darkride READY gate wants a near-upside-down roll
    // sample while pitch and yaw stay neutral.
    firmware.set_imu_ready(true);
    firmware.set_imu_attitude(
        AngleRadians::from_degrees(170.0),
        AngleRadians::ZERO,
        AngleRadians::ZERO,
    );
}

#[test]
fn app_data_ready_darkride_first_second_engages_without_roll_gate_like_float_out_boy() {
    let lifecycle = TimestampTicks::from_ticks(5_000);
    let telemetry = FirmwareTest::new();
    configure_ready_darkride_imu(&telemetry);
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(ready_darkride_payloads());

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
    // Upstream READY darkride ignores roll during the first second after
    // disengage at `third_party/float-out-boy/src/main.c:1038-1054`.
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Running);
    assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::None);
}

#[test]
fn app_data_ready_darkride_after_grace_engages_with_upside_down_roll_like_float_out_boy() {
    let lifecycle = TimestampTicks::from_ticks(10_001);
    let telemetry = FirmwareTest::new();
    configure_ready_darkride_imu(&telemetry);
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(ready_darkride_payloads());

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
    // Upstream READY darkride engages after one second when roll is near
    // upside-down at `third_party/float-out-boy/src/main.c:1038-1054`.
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Running);
    assert_eq!(ride_state.stop_condition(), FloatOutBoyStopCondition::None);
}

#[test]
fn app_data_ready_darkride_reverse_stop_blocks_first_second_even_upside_down() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(180.0),
        AngleRadians::ZERO,
        AngleRadians::ZERO,
    );
    let payloads = ready_darkride_payloads();
    let payloads = payloads.with_ride_state(
        payloads
            .ride_state()
            .with_stop_condition(FloatOutBoyStopCondition::ReverseStop),
    );
    let packet = [
        crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
    ];

    let mut within_grace = FloatOutBoyPackageState::new(payloads);
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut within_grace,
        TimestampTicks::from_ticks(5_000),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    let within_ride_state = within_grace.all_data_payloads().ride_state();
    assert_eq!(within_ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        within_ride_state.stop_condition(),
        FloatOutBoyStopCondition::ReverseStop
    );

    let mut after_grace = FloatOutBoyPackageState::new(payloads);
    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut after_grace,
        TimestampTicks::from_ticks(10_001),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &packet,
    ));
    let after_ride_state = after_grace.all_data_payloads().ride_state();
    assert_eq!(after_ride_state.run_state(), FloatOutBoyRunState::Running);
    assert_eq!(
        after_ride_state.stop_condition(),
        FloatOutBoyStopCondition::None
    );
}

#[test]
fn ready_darkride_disables_and_alerts_after_ten_seconds_like_float_out_boy() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(90.0),
        AngleRadians::ZERO,
        AngleRadians::ZERO,
    );
    let imu = telemetry.imu();

    for (ticks, expected_darkride, expected_first_high) in [
        (100_000, FloatOutBoyDarkRideState::Active, None),
        (100_001, FloatOutBoyDarkRideState::Upright, Some(52)),
    ] {
        let mut state = FloatOutBoyPackageState::new(ready_darkride_payloads());
        assert!(state.serialized_config.editor().set(
            crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
            true
        ));
        state.refresh_config_runtime_state();

        assert!(tick_float_out_boy_state_and_handle_packet(
            &mut state,
            TimestampTicks::from_ticks(ticks),
            &telemetry.telemetry(),
            &imu,
            &[
                crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
            ],
        ));

        let ride_state = state.all_data_payloads().ride_state();
        assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
        assert_eq!(ride_state.darkride(), expected_darkride);
        assert_eq!(
            (1..=600).find(|_| matches!(
                state.tick_beeper(),
                Some(crate::beeper::FloatOutBoyBeeperLevel::High)
            )),
            expected_first_high,
        );
    }
}

#[test]
fn ready_darkride_timeout_prevents_same_tick_reactivation_like_float_out_boy() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    telemetry.set_imu_attitude(
        AngleRadians::from_degrees(151.0),
        AngleRadians::ZERO,
        AngleRadians::ZERO,
    );
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    edit_config(&mut state, |config| {
        assert!(config.set(crate::config::FloatOutBoyFaultConfig::DARKRIDE_FIELD, true));
    });
    state.darkride.enable_for_test();

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        TimestampTicks::from_ticks(100_001),
        &telemetry.telemetry(),
        &telemetry.imu(),
        &[
            crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            crate::protocol::FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(ride_state.darkride(), FloatOutBoyDarkRideState::Upright);
}

#[test]
fn ready_darkride_engagement_rejects_nan_balance_pitch() {
    let payloads = ready_darkride_payloads();
    let disengage_ticks = vescpkg_rs::WrappingTimer::started_at(TimestampTicks::from_ticks(0));
    let now = TimestampTicks::from_ticks(1_000);
    assert!(!super::darkride::DarkRide::can_engage_ready(
        payloads.ride_state(),
        true,
        AngleDegrees::from_degrees(f32::NAN),
        AngleDegrees::from_degrees(5.0),
        AngleDegrees::from_degrees(180.0),
        AngleDegrees::from_degrees(15.0),
        disengage_ticks,
        now,
    ));
    assert!(super::darkride::DarkRide::can_engage_ready(
        payloads.ride_state(),
        true,
        AngleDegrees::ZERO,
        AngleDegrees::from_degrees(5.0),
        AngleDegrees::from_degrees(180.0),
        AngleDegrees::from_degrees(15.0),
        disengage_ticks,
        now,
    ));
}
