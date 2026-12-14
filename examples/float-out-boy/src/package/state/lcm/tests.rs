use super::*;
use crate::package::test_support::FloatOutBoyAppDataTestExt;
use crate::package::test_support::send_app_data_reply;
use crate::protocol::{FloatOutBoyAllDataPayloads, FloatOutBoyRunState};
use std::vec::Vec;
use vescpkg_rs::test_support::FirmwareTest;

#[test]
fn brightness_stays_within_percent_bounds_for_wire_and_ratio_inputs() {
    assert_eq!(Brightness::from_percent_clamped(0).as_percent(), 0);
    assert_eq!(Brightness::from_percent_clamped(100).as_percent(), 100);
    assert_eq!(Brightness::from_percent_clamped(u8::MAX).as_percent(), 100);
    assert_eq!(Brightness::from_ratio_clamped(-0.5).as_percent(), 0);
    assert_eq!(Brightness::from_ratio_clamped(0.375).as_percent(), 37);
    assert_eq!(Brightness::from_ratio_clamped(1.5).as_percent(), 100);
}

fn external_state() -> FloatOutBoyPackageState {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.set_lcm_hardware_mode_for_test(FloatOutBoyLedMode::External);
    state
}

fn dispatch(
    state: &mut FloatOutBoyPackageState,
    firmware: &FirmwareTest,
    packet: &[u8],
) -> Vec<u8> {
    let (handled, response) = send_app_data_reply(
        state,
        &firmware.telemetry(),
        vescpkg_rs::prelude::TimestampTicks::from_ticks(0),
        packet,
    );
    assert!(handled);
    response
}

#[test]
fn lcm_dispatch_recognizes_exactly_its_six_refloat_commands() {
    let firmware = FirmwareTest::new();

    for command_id in 0..=u8::MAX {
        let mut state = external_state();
        let command = FloatOutBoyAppDataCommand::try_from(command_id);
        let expected_lcm = matches!(
            command,
            Ok(FloatOutBoyAppDataCommand::LightsControl
                | FloatOutBoyAppDataCommand::LcmPoll
                | FloatOutBoyAppDataCommand::LcmLightInfo
                | FloatOutBoyAppDataCommand::LcmLightControl
                | FloatOutBoyAppDataCommand::LcmDeviceInfo
                | FloatOutBoyAppDataCommand::LcmGetBattery)
        );
        if !expected_lcm {
            continue;
        }
        let mut replies = 0;
        let handled = state.dispatch_app_data_packet(
            &firmware.telemetry(),
            &mut || vescpkg_rs::prelude::TimestampTicks::from_ticks(0),
            &mut |_| {
                replies += 1;
                true
            },
            &[FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, command_id],
        );
        let expected_replies =
            usize::from(command != Ok(FloatOutBoyAppDataCommand::LcmLightControl));

        assert!(handled, "command {command_id}");
        assert_eq!(replies, expected_replies, "command {command_id}");
    }

    for packet in [&[][..], &[101][..], &[100, 24][..]] {
        let mut state = external_state();
        assert!(!state.dispatch_app_data_packet(
            &firmware.telemetry(),
            &mut || vescpkg_rs::prelude::TimestampTicks::from_ticks(0),
            &mut |_| true,
            packet,
        ));
    }
}

#[test]
fn every_lcm_response_starts_with_the_refloat_package_and_command_ids() {
    let state = LcmState::new(FloatOutBoyLedMode::External, false);
    assert_eq!(
        &state.light_info_response().as_bytes()[..2],
        [
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::LcmLightInfo.id(),
        ]
    );
    assert_eq!(
        &state.device_info_response().as_bytes()[..2],
        [
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::LcmDeviceInfo.id(),
        ]
    );
}

#[test]
fn light_info_and_lights_control_match_refloat_wire_contract() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();

    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LcmLightInfo.id()]
        ),
        [101, 25, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    );

    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[
                101,
                FloatOutBoyAppDataCommand::LightsControl.id(),
                0,
                0,
                0,
                3,
                3,
            ]
        ),
        [101, 20, 3]
    );
}

#[test]
fn startup_lights_control_reflects_serialized_led_flags() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();

    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LightsControl.id()]
        ),
        [101, 20, 3]
    );
}

#[test]
fn external_lcm_configuration_uses_serialized_led_brightness_like_refloat() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut config = state.serialized_config.as_bytes().to_vec();
    config[232] = crate::leds::FloatOutBoyLedMode::External.id();
    assert!(state.store_serialized_config(&config));

    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LcmLightInfo.id()]
        ),
        [101, 25, 3, 50, 50, 20, 0, 0, 0, 0, 0, 0]
    );
}

#[test]
fn lights_control_is_temporary_across_later_config_writes() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut config = state.serialized_config.as_bytes().to_vec();
    config[232] = crate::leds::FloatOutBoyLedMode::External.id();
    assert!(state.store_serialized_config(&config));

    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[
                101,
                FloatOutBoyAppDataCommand::LightsControl.id(),
                0,
                0,
                0,
                3,
                0
            ]
        ),
        [101, 20, 0]
    );
    assert!(state.serialized_config.leds_enabled());
    assert!(state.serialized_config.headlights_enabled());

    config[137] = 40;
    assert!(state.store_serialized_config(&config));
    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LightsControl.id()]
        ),
        [101, 20, 0]
    );
    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LcmLightInfo.id()]
        ),
        [101, 25, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    );
}

#[test]
fn lights_control_partial_mask_tracks_unoverridden_config_field() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut config = state.serialized_config.as_bytes().to_vec();
    config[232] = crate::leds::FloatOutBoyLedMode::External.id();
    assert!(state.store_serialized_config(&config));

    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[
                101,
                FloatOutBoyAppDataCommand::LightsControl.id(),
                0,
                0,
                0,
                1,
                0
            ]
        ),
        [101, 20, 2]
    );

    config[181] = 0;
    assert!(state.store_serialized_config(&config));
    assert_eq!(
        dispatch(
            &mut state,
            &firmware,
            &[101, FloatOutBoyAppDataCommand::LightsControl.id()]
        ),
        [101, 20, 0]
    );
}

#[test]
fn lights_control_preserves_live_internal_renderer_state_like_refloat() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(
        crate::package::test_support::sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
        ),
    );
    state.all_data_payloads =
        state
            .all_data_payloads
            .with_footpad(crate::protocol::FloatOutBoyFootpadSample::new(
                vescpkg_rs::prelude::Voltage::ZERO,
                vescpkg_rs::prelude::Voltage::ZERO,
                crate::protocol::FloatOutBoyFootpadState::None,
            ));
    let mut config = state.serialized_config.as_bytes().to_vec();
    config[232] = crate::leds::FloatOutBoyLedMode::Both.id();
    assert!(state.store_serialized_config(&config));
    let mut tick = crate::package::threads::prepare_float_out_boy_aux_thread_tick(
        &mut state,
        vescpkg_rs::prelude::TimestampTicks::from_ticks(0),
    );
    tick.run(&firmware.telemetry(), 1.0, |_| {});
    state.finish_internal_led_tick(tick);
    assert!(!state.aux_backup_due(vescpkg_rs::prelude::OdometerMeters::from_meters(0)));
    let before = state.internal_led_renderer_for_test().unwrap();

    dispatch(
        &mut state,
        &firmware,
        &[
            101,
            FloatOutBoyAppDataCommand::LightsControl.id(),
            0,
            0,
            0,
            2,
            0,
        ],
    );

    assert_eq!(state.internal_led_renderer_for_test(), Some(before));
}

#[test]
fn light_control_payload_is_forwarded_once_by_poll_and_device_info_echoes_name() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || vescpkg_rs::prelude::TimestampTicks::from_ticks(0),
        &mut |_| true,
        &[101, 26, 10, 20, 30, 0xaa, 0x55],
    ));

    let first = dispatch(&mut state, &firmware, &[101, 24, b'L', b'C', b'M', 0]);
    assert_eq!(&first[..2], &[101, 24]);
    assert_eq!(&first[11..], &[10, 20, 30, 0xaa, 0x55]);

    let second = dispatch(&mut state, &firmware, &[101, 24]);
    assert_eq!(second.len(), 14);
    assert_eq!(
        dispatch(&mut state, &firmware, &[101, 27]),
        [101, 27, b'L', b'C', b'M', 0]
    );
}

#[test]
fn lcm_name_reserves_its_final_storage_byte_for_a_terminator() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();
    let mut poll = vec![101, 24];
    poll.extend(b'A'..=b'T');

    dispatch(&mut state, &firmware, &poll);

    let response = dispatch(&mut state, &firmware, &[101, 27]);
    assert_eq!(&response[..2], &[101, 27]);
    assert_eq!(&response[2..21], &(b'A'..=b'S').collect::<Vec<_>>());
    assert_eq!(response[21], 0);
}

#[test]
fn lcm_light_control_clamps_all_brightness_channels_to_percent() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();

    dispatch(&mut state, &firmware, &[101, 26, 101, 200, u8::MAX]);

    assert_eq!(
        dispatch(&mut state, &firmware, &[101, 25]),
        [101, 25, 3, 100, 100, 100, 0, 0, 0, 0, 0, 0]
    );
}

#[test]
fn valid_lcm_light_control_without_extra_bytes_clears_pending_payload() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();

    dispatch(&mut state, &firmware, &[101, 26, 10, 20, 30, 0xaa, 0x55]);
    dispatch(&mut state, &firmware, &[101, 26, 40, 50, 60]);

    let response = dispatch(&mut state, &firmware, &[101, 24]);
    assert_eq!(response.len(), 14);
    assert_eq!(&response[11..14], &[40, 50, 60]);
}

#[test]
fn light_control_relay_is_safely_capped_at_refloats_64_byte_storage() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();
    let mut command = vec![101, 26, 10, 20, 30];
    command.extend(0_u8..70);

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || vescpkg_rs::prelude::TimestampTicks::from_ticks(0),
        &mut |_| true,
        &command,
    ));

    let response = dispatch(&mut state, &firmware, &[101, 24]);
    assert_eq!(response.len(), 14 + MAX_LCM_PAYLOAD_LENGTH);
    assert_eq!(&response[14..], &(0_u8..64).collect::<Vec<_>>());
}

#[test]
fn refloat_reserved_lcm_debug_command_remains_undispatched() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();
    let mut sent = false;

    assert!(!state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || vescpkg_rs::prelude::TimestampTicks::from_ticks(0),
        &mut |_| {
            sent = true;
            true
        },
        &[101, FloatOutBoyAppDataCommand::LcmDebug.id()],
    ));
    assert!(!sent);
}

#[test]
fn shorter_lcm_name_replaces_the_previous_name_without_a_stale_suffix() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();

    dispatch(&mut state, &firmware, &[101, 24, b'L', b'O', b'N', b'G', 0]);
    dispatch(&mut state, &firmware, &[101, 24, b'N']);

    assert_eq!(
        dispatch(&mut state, &firmware, &[101, 27]),
        [101, 27, b'N', 0]
    );
}

#[test]
fn lcm_name_stops_at_nul_and_reserves_a_terminator_at_refloats_twenty_byte_limit() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();

    dispatch(&mut state, &firmware, &[101, 24, b'A', 0, b'B']);
    assert_eq!(
        dispatch(&mut state, &firmware, &[101, 27]),
        [101, 27, b'A', 0]
    );

    let max_len = u8::try_from(MAX_LCM_NAME_LENGTH).expect("max LCM name length fits in u8");
    let mut poll = vec![101, 24];
    poll.extend(1_u8..=max_len + 1);
    dispatch(&mut state, &firmware, &poll);
    let mut expected = vec![101, 27];
    expected.extend(1_u8..max_len);
    expected.push(0);
    assert_eq!(dispatch(&mut state, &firmware, &[101, 27]), expected);
}

#[test]
fn battery_response_uses_float32_auto_and_disabled_lcm_stays_minimal() {
    let firmware = FirmwareTest::new();
    let mut state = external_state();
    assert_eq!(dispatch(&mut state, &firmware, &[101, 29]).len(), 6);

    state.set_lcm_hardware_mode_for_test(FloatOutBoyLedMode::Off);
    assert_eq!(dispatch(&mut state, &firmware, &[101, 25]), [101, 25, 0]);
    assert_eq!(dispatch(&mut state, &firmware, &[101, 24]), [101, 24]);
}

#[test]
fn lcm_poll_uses_filtered_duty_and_unfiltered_battery_current_like_refloat() {
    let firmware = FirmwareTest::new()
        .with_runtime_motor(
            vescpkg_rs::ElectricalSpeed::new(vescpkg_rs::Rpm::ZERO),
            vescpkg_rs::VehicleSpeed::new(vescpkg_rs::Speed::from_meters_per_second(0.0)),
            vescpkg_rs::TotalMotorCurrent::new(vescpkg_rs::Current::ZERO),
            vescpkg_rs::InputCurrent::new(vescpkg_rs::Current::from_amps(5.0)),
            vescpkg_rs::DutyCycle::new(vescpkg_rs::SignedRatio::from_ratio_const(0.88)),
        )
        .with_battery_current_unfiltered(vescpkg_rs::InputCurrent::new(
            vescpkg_rs::Current::from_amps(19.0),
        ));
    let mut state = FloatOutBoyPackageState::new(
        crate::package::test_support::sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        )
        .with_duty_cycle(vescpkg_rs::DutyCycle::new(
            vescpkg_rs::SignedRatio::from_ratio_const(0.31),
        )),
    );
    state.set_lcm_hardware_mode_for_test(FloatOutBoyLedMode::External);

    let poll = dispatch(&mut state, &firmware, &[101, 24]);
    // Byte 4 is EMA-filtered duty (31%), not instantaneous telemetry duty (88%).
    assert_eq!(poll[4], 31);
    // Bytes 7..9 are unfiltered battery current (19 A), not filtered battery current (5 A).
    assert_eq!(i16::from_be_bytes([poll[7], poll[8]]), 19);
}
