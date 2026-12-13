use super::*;
use crate::package::test_support::FloatOutBoyAppDataTestExt;
use crate::package::test_support::{sample_all_data_payloads, send_app_data_reply};
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use std::vec::Vec;
use vescpkg_rs::prelude::{FirmwareFault, FirmwareFaultId};
use vescpkg_rs::test_support::FirmwareTest;

fn selected_packet(flags: u8, mask1: u32, mask2: &[u8]) -> Vec<u8> {
    let mut packet = vec![
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::RealtimeDataSelected.id(),
        flags,
    ];
    packet.extend_from_slice(&mask1.to_be_bytes());
    packet.extend_from_slice(mask2);
    packet
}

#[test]
fn typed_dispatch_uses_the_decoded_command_without_rebuilding_its_wire_header() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut response = Vec::new();

    assert!(state.dispatch_app_data_command(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |bytes| {
            response.extend_from_slice(bytes);
            true
        },
        FloatOutBoyAppDataCommand::RealtimeDataIds,
        &[],
    ));
    assert_eq!(
        response[..2],
        [
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeDataIds.id(),
        ]
    );
}

#[test]
fn selected_realtime_handler_rejects_truncated_required_payload() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    for payload_len in 0..5 {
        let mut packet = vec![
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeDataSelected.id(),
        ];
        packet.resize(2 + payload_len, 0);
        assert!(!state.dispatch_app_data_packet(
            &firmware.telemetry(),
            &mut || TimestampTicks::from_ticks(0),
            &mut |_| true,
            &packet,
        ));
    }
}

#[test]
fn selected_realtime_handler_treats_partial_mask2_as_zero() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    for partial in [&[0xaa][..], &[0xaa, 0xbb][..], &[0xaa, 0xbb, 0xcc][..]] {
        let mut response = Vec::new();
        assert!(state.dispatch_app_data_packet(
            &firmware.telemetry(),
            &mut || TimestampTicks::from_ticks(7),
            &mut |bytes| {
                response.extend_from_slice(bytes);
                true
            },
            &selected_packet(0, 0, partial),
        ));
        assert_eq!(response, [101, 33, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7]);
    }
}

#[test]
fn selected_realtime_handler_refreshes_live_telemetry_before_encoding() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut response = Vec::new();

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(9),
        &mut |bytes| {
            response.extend_from_slice(bytes);
            true
        },
        &selected_packet(0, 0, &(1_u32 << 0).to_be_bytes()),
    ));

    assert_eq!(
        &response[..15],
        &[101, 33, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 9]
    );
    assert_eq!(&response[15..], &[0, 0, 0, 0]);
}

#[test]
fn selected_realtime_handler_fails_closed_without_requested_gnss() {
    let firmware = FirmwareTest::new();
    firmware.set_gnss_available(false);
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut replied = false;

    assert!(!state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |_| {
            replied = true;
            true
        },
        &selected_packet(0, 0, &(1_u32 << 9).to_be_bytes()),
    ));
    assert!(!replied);
}

#[test]
fn realtime_packet_response_uses_system_ticks_like_float_out_boy() {
    let app_data = TimestampTicks::from_ticks(0x0102_0304);
    let telemetry = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let (handled, packet) = send_app_data_reply(
        &mut state,
        &telemetry.telemetry(),
        app_data,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    );
    assert!(handled);

    // Float Out Boy v1.2.1 writes `d->time.now` into realtime packets at
    // `third_party/float-out-boy/src/main.c:1931`; VESC system ticks are 100 us ticks.
    assert_eq!(&packet[4..8], &[1, 2, 3, 4]);
}

#[test]
fn all_data_response_retains_last_beep_reason_like_upstream_fix() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetAllData.id(),
        0,
    ];
    let (handled_first, first) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        TimestampTicks::from_ticks(0),
        &request,
    );
    assert!(handled_first);
    let (handled_second, second) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        TimestampTicks::from_ticks(0),
        &request,
    );
    assert!(handled_second);

    assert_ne!(first[10] >> 4, 0);
    assert_eq!(second[10] >> 4, first[10] >> 4);
}

#[test]
fn all_data_fault_response_preserves_pending_beep_reason_like_refloat() {
    let faulted = FirmwareTest::new()
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetAllData.id(),
        0,
    ];

    assert!(state.dispatch_app_data_packet(
        &faulted.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |_| true,
        &request,
    ));
    drop(faulted);

    let healthy = FirmwareTest::new();
    let (handled, response) = send_app_data_reply(
        &mut state,
        &healthy.telemetry(),
        TimestampTicks::from_ticks(0),
        &request,
    );
    assert!(handled);
    assert_ne!(response[10] >> 4, 0);
}

#[test]
fn rejected_all_data_send_retains_last_beep_reason_like_upstream_fix() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetAllData.id(),
        0,
    ];

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |_| false,
        &request,
    ));

    let (handled, response) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        TimestampTicks::from_ticks(0),
        &request,
    );
    assert!(handled);
    assert_ne!(response[10] >> 4, 0);
}

#[test]
fn malformed_all_data_request_preserves_pending_beep_reason_like_refloat() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    assert!(!state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |_| true,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::GetAllData.id(),
        ],
    ));

    let (handled, response) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        TimestampTicks::from_ticks(0),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::GetAllData.id(),
            0,
        ],
    );
    assert!(handled);
    assert_ne!(response[10] >> 4, 0);
}

#[test]
fn realtime_packet_reports_live_firmware_fault_alert_like_float_out_boy() {
    let now = TimestampTicks::from_ticks(42);
    let firmware = FirmwareTest::new()
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.refresh_runtime_state(&firmware.telemetry(), &firmware.imu(), now);
    let (handled, packet) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        now,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    );
    assert!(handled);

    assert_ne!(
        u32::from_be_bytes([packet[8], packet[9], packet[10], packet[11]]) & (1 << 20),
        0
    );
    assert_eq!(&packet[packet.len() - 9..packet.len() - 5], &[0, 0, 0, 1]);
    assert_eq!(packet.last(), Some(&5));
}

#[test]
fn alerts_list_command_returns_source_header_when_empty() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let (handled, packet) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        TimestampTicks::from_ticks(0),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::AlertsList.id(),
        ],
    );
    assert!(handled);

    assert_eq!(packet, [101, 35, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
}

#[test]
fn alerts_list_command_returns_firmware_fault_name_and_record() {
    let now = TimestampTicks::from_ticks(42);
    let firmware = FirmwareTest::new()
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.refresh_runtime_state(&firmware.telemetry(), &firmware.imu(), now);
    let (handled, packet) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        now,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::AlertsList.id(),
        ],
    );
    assert!(handled);

    let name = b"OVER_TEMP_FET";
    assert_eq!(&packet[..11], &[101, 35, 0, 0, 0, 1, 0, 0, 0, 0, 5]);
    assert_eq!(packet[11], u8::try_from(name.len()).unwrap_or(u8::MAX));
    assert_eq!(&packet[12..25], name);
    assert_eq!(&packet[25..34], &[1, 0, 0, 0, 42, 1, 1, 5, 13]);
    assert_eq!(&packet[34..], name);
}

#[test]
fn alerts_list_uses_each_historical_fault_code_for_its_name() {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let firmware = FirmwareTest::new()
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverVoltage));
    state.refresh_runtime_state(
        &firmware.telemetry(),
        &firmware.imu(),
        TimestampTicks::from_ticks(1),
    );
    let firmware =
        firmware.with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    state.refresh_runtime_state(
        &firmware.telemetry(),
        &firmware.imu(),
        TimestampTicks::from_ticks(2),
    );
    let (handled, packet) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        TimestampTicks::from_ticks(2),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::AlertsList.id(),
        ],
    );
    assert!(handled);

    assert!(
        packet
            .windows(b"OVER_VOLTAGE".len())
            .any(|name| name == b"OVER_VOLTAGE")
    );
    assert!(
        packet
            .windows(b"OVER_TEMP_FET".len())
            .any(|name| name == b"OVER_TEMP_FET")
    );
}

#[test]
fn alerts_control_clears_the_persistent_fatal_without_hiding_the_live_fault() {
    let now = TimestampTicks::from_ticks(42);
    let firmware = FirmwareTest::new()
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.refresh_runtime_state(&firmware.telemetry(), &firmware.imu(), now);

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || now,
        &mut |_| true,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::AlertsControl.id(),
            1,
        ],
    ));

    let (handled, packet) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        now,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    );
    assert!(handled);

    assert_eq!(packet[3] & 0x08, 0);
    assert_eq!(&packet[packet.len() - 9..packet.len() - 5], &[0, 0, 0, 1]);
    assert_eq!(packet.last(), Some(&5));
}

#[test]
fn metadata_packet_response_defaults_to_legacy_info_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let (handled, packet) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        TimestampTicks::from_ticks(0),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Info.id(),
        ],
    );
    assert!(handled);

    assert_eq!(packet, [101, 0, 1, 0, 0]);
}

#[test]
fn metadata_packet_response_sends_realtime_ids_directly() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let (handled, packet) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        TimestampTicks::from_ticks(0),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeDataIds.id(),
        ],
    );
    assert!(handled);

    // C map: QML asks for this packet at `ui.qml.in:704-705`; Float Out Boy C replies
    // from `third_party/float-out-boy/src/main.c:1876-1901`.
    assert_eq!(packet.len(), 386);
    assert_eq!(
        &packet[..3],
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeDataIds.id(),
            19,
        ]
    );
}

#[test]
fn alerts_list_command_encodes_imu_timeout_alert_without_fault_name() {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.alert_tracker.record_alert(
        crate::package::state::alerts::IMU_TIMEOUT_ALERT_ID,
        true,
        TimestampTicks::from_ticks(75),
    );
    let mut packet = Vec::new();

    assert!(state.dispatch_app_data_packet(
        &FirmwareTest::new().telemetry(),
        &mut || TimestampTicks::from_ticks(75),
        &mut |bytes| {
            packet.extend_from_slice(bytes);
            true
        },
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::AlertsList.id(),
        ],
    ));

    assert_eq!(
        packet,
        [101, 35, 0, 0, 0, 2, 0, 0, 0, 0, 0, 1, 0, 0, 0, 75, 2, 1, 0]
    );
}

#[test]
fn alerts_list_since_zero_returns_records_past_signed_32bit_tick_halfway() {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let late_tick = 0x8000_0042_u32;
    state.alert_tracker.record_alert(
        crate::package::state::alerts::IMU_TIMEOUT_ALERT_ID,
        true,
        TimestampTicks::from_ticks(late_tick),
    );
    let (handled, packet) = send_app_data_reply(
        &mut state,
        &FirmwareTest::new().telemetry(),
        TimestampTicks::from_ticks(late_tick),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::AlertsList.id(),
            0,
            0,
            0,
            0,
        ],
    );
    assert!(handled);
    assert_eq!(packet[11], 1);
    assert_eq!(&packet[12..16], &late_tick.to_be_bytes());
}

#[test]
fn realtime_data_internal_encodes_full_active_alert_mask_including_imu_timeout() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.alert_tracker.record_alert(
        crate::package::state::alerts::IMU_TIMEOUT_ALERT_ID,
        true,
        TimestampTicks::from_ticks(10),
    );
    let (handled, packet) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        TimestampTicks::from_ticks(10),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    );
    assert!(handled);
    let tail_start = packet.len() - 9;
    let alert_mask = u32::from_be_bytes([
        packet[tail_start],
        packet[tail_start + 1],
        packet[tail_start + 2],
        packet[tail_start + 3],
    ]);
    assert_eq!(
        alert_mask,
        1 << (crate::package::state::alerts::IMU_TIMEOUT_ALERT_ID - 1)
    );
}

#[test]
fn all_data_encodes_unfiltered_motor_duty_raw() {
    let firmware = FirmwareTest::new().with_runtime_motor(
        vescpkg_rs::ElectricalSpeed::new(vescpkg_rs::Rpm::ZERO),
        vescpkg_rs::VehicleSpeed::new(vescpkg_rs::Speed::from_meters_per_second(0.0)),
        vescpkg_rs::TotalMotorCurrent::new(vescpkg_rs::Current::ZERO),
        vescpkg_rs::InputCurrent::new(vescpkg_rs::Current::ZERO),
        vescpkg_rs::DutyCycle::new(SignedRatio::from_ratio_const(-0.75)),
    );
    let imu = firmware.imu();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.refresh_runtime_state(&firmware.telemetry(), &imu, TimestampTicks::from_ticks(10));

    let (handled, packet) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        TimestampTicks::from_ticks(10),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::GetAllData.id(),
            1,
        ],
    );
    assert!(handled);
    // Byte 32 is `d->motor.duty_raw * 100 + 128` = 75 + 128 = 203 (not EMA ~128).
    assert_eq!(packet[32], 203);
}

#[test]
fn info_v2_advertises_gnss_capability_when_gnss_has_updated() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let (handled, packet) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        TimestampTicks::from_ticks(42),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Info.id(),
            2,
            0,
        ],
    );
    assert!(handled);
    let capabilities = u32::from_be_bytes([packet[55], packet[56], packet[57], packet[58]]);
    assert_ne!(capabilities & (1 << 2), 0);

    firmware.set_gnss_available(false);
    let (handled_off, packet_off) = send_app_data_reply(
        &mut state,
        &firmware.telemetry(),
        TimestampTicks::from_ticks(42),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Info.id(),
            2,
            0,
        ],
    );
    assert!(handled_off);
    let capabilities_off = u32::from_be_bytes([
        packet_off[55],
        packet_off[56],
        packet_off[57],
        packet_off[58],
    ]);
    assert_eq!(capabilities_off & (1 << 2), 0);
}
