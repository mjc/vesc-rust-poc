use super::FloatOutBoyPackageState;
use crate::package::test_support::FloatOutBoyAppDataTestExt;
use crate::package::test_support::sample_all_data_payloads;
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use std::vec::Vec;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{SampleRate, SystemInstant};

fn handle(state: &mut FloatOutBoyPackageState, request: &[u8]) -> (bool, Vec<Vec<u8>>) {
    let firmware = FirmwareTest::new();
    let mut now = || SystemInstant::from_ticks(123);
    let mut replies = Vec::new();
    let mut reply = |bytes: &[u8]| {
        replies.push(bytes.to_vec());
        true
    };
    let handled =
        state.dispatch_app_data_packet(&firmware.telemetry(), &mut now, &mut reply, request);
    (handled, replies)
}

fn request(command: FloatOutBoyAppDataCommand, payload: &[u8]) -> Vec<u8> {
    let mut bytes = vec![FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, command.id()];
    bytes.extend_from_slice(payload);
    bytes
}

#[test]
fn recorder_control_updates_live_realtime_flags() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    let (handled, sent) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    assert!(handled);
    assert_eq!(sent, [vec![101, 41, 1, 0b111, 1, 0, 3]]);

    let (_, sent) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::RealtimeData, &[]),
    );
    assert_eq!(sent[0][3], 1);
}

#[test]
fn package_stop_clears_live_recorder_activity() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );

    crate::package::stop(&mut state);

    let (_, sent) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::RealtimeData, &[]),
    );
    assert_eq!(sent[0][3] & 0x07, 0);

    let (_, sent) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::Info, &[2, 0]),
    );
    assert_eq!(
        u32::from_be_bytes([sent[0][55], sent[0][56], sent[0][57], sent[0][58]]) & (1 << 31),
        0
    );
}

#[test]
fn recorder_samples_and_streams_source_wire_packets() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    state.sample_data_recorder(SystemInstant::from_ticks(0x0102_0304));

    let (_, header) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    assert_eq!(&header[0][..7], &[101, 42, 0, 0, 0, 1, 14]);

    let (_, data) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 0],
        ),
    );
    assert_eq!(
        &data[0][..11],
        &[101, 43, 0, 0, 0, 0, 1, 2, 3, 4, 0b0000_1101]
    );
    assert_eq!(data[0].len(), 39);
}

#[test]
fn recorder_control_preserves_autostart_and_autostop_policy() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 2, 0]),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 3, 0]),
    );
    let (_, sent) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::RealtimeData, &[]),
    );
    assert_eq!(sent[0][3] & 0x07, 0);
}

#[test]
fn recorder_status_and_each_control_return_the_complete_cutoff_state() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    for (payload, expected) in [
        (&[1, 0][..], [101, 41, 1, 0b110, 1, 0, 3]),
        (&[1, 2, 0][..], [101, 41, 1, 0b100, 1, 0, 3]),
        (&[1, 3, 0][..], [101, 41, 1, 0, 1, 0, 3]),
        (&[1, 4, 0][..], [101, 41, 1, 0, 1, 0, 3]),
        (&[1, 4, 3][..], [101, 41, 1, 0, 3, 0, 3]),
        (&[1, 1, 1][..], [101, 41, 1, 1, 3, 0, 3]),
    ] {
        let (_, sent) = handle(
            &mut state,
            &request(FloatOutBoyAppDataCommand::DataRecordRequest, payload),
        );
        assert_eq!(sent, [expected.to_vec()], "payload {payload:?}");
    }
}

#[test]
fn recorder_auto_decimation_tracks_live_rate_until_manually_overridden() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.configure_data_recorder_sample_rate(SampleRate::from_hertz(48.0));

    let (_, initial) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 0]),
    );
    assert_eq!(initial, [vec![101, 41, 1, 0b110, 20, 0, 50]]);

    state.configure_data_recorder_sample_rate(SampleRate::from_hertz(24.0));
    let (_, refreshed) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 0]),
    );
    assert_eq!(refreshed, [vec![101, 41, 1, 0b110, 10, 0, 100]]);

    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 4, 7]),
    );
    state.configure_data_recorder_sample_rate(SampleRate::from_hertz(48.0));
    let (_, manual) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 0]),
    );
    assert_eq!(manual, [vec![101, 41, 1, 0b110, 7, 0, 50]]);
}

#[test]
fn recorder_decimation_records_only_every_nth_sample_and_start_resets_the_counter() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 4, 3]),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    for timestamp in 1..=3 {
        state.sample_data_recorder(SystemInstant::from_ticks(timestamp));
    }

    let (_, header) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    assert_eq!(&header[0][2..6], &[0, 0, 0, 1]);

    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    state.sample_data_recorder(SystemInstant::from_ticks(4));
    state.sample_data_recorder(SystemInstant::from_ticks(5));
    let (_, restarted_header) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    assert_eq!(&restarted_header[0][2..6], &[0, 0, 0, 0]);
}

#[test]
fn recorder_makes_duplicate_and_regressing_timestamps_strictly_increasing() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    for timestamp in [0, 0, 1, 1] {
        state.sample_data_recorder(SystemInstant::from_ticks(timestamp));
    }

    let (_, data) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 0],
        ),
    );
    for (offset, expected) in [(6, 1), (39, 2), (72, 3), (105, 4)] {
        assert_eq!(&data[0][offset..offset + 4], &u32::to_be_bytes(expected));
    }
}

#[test]
fn recorder_triggers_and_overwrites_the_oldest_sample_like_refloat() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.trigger_data_recorder(true);
    for timestamp in 1..=25 {
        state.sample_data_recorder(SystemInstant::from_ticks(timestamp));
    }
    state.trigger_data_recorder(false);
    state.sample_data_recorder(SystemInstant::from_ticks(6));

    let (_, header) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    assert_eq!(
        u32::from_be_bytes([header[0][2], header[0][3], header[0][4], header[0][5]]),
        24
    );

    let (_, data) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 0],
        ),
    );
    assert_eq!(
        u32::from_be_bytes([data[0][6], data[0][7], data[0][8], data[0][9]]),
        2
    );
}

#[test]
fn experiment_command_is_recognized_as_the_source_noop() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let (handled, sent) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::Experiment, &[]),
    );

    assert!(handled);
    assert!(sent.is_empty(), "unexpected packets: {sent:?}");
}

#[test]
fn print_info_command_is_recognized_as_the_source_noop() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let (handled, sent) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::PrintInfo, &[]),
    );

    assert!(handled);
    assert!(sent.is_empty(), "unexpected packets: {sent:?}");
}

#[test]
fn unavailable_recorder_fails_closed_across_commands_flags_and_capability() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.stop_data_recorder();

    let (handled, recorder_response) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    assert!(!handled);
    assert!(
        recorder_response.is_empty(),
        "unexpected recorder response: {recorder_response:?}"
    );

    let (_, realtime_response) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::RealtimeData, &[]),
    );
    assert_eq!(realtime_response[0][3] & 0x07, 0);

    let (_, info_response) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::Info, &[2, 0]),
    );
    assert_eq!(
        u32::from_be_bytes([
            info_response[0][55],
            info_response[0][56],
            info_response[0][57],
            info_response[0][58],
        ]) & (1 << 31),
        0
    );
}

#[test]
fn malformed_and_unknown_recorder_requests_are_recognized_noops() {
    for payload in [
        &[][..],
        &[1][..],
        &[1, 1][..],
        &[2, 2][..],
        &[2, 2, 0, 0, 0][..],
        &[9, 9, 9][..],
    ] {
        let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
        let (handled, sent) = handle(
            &mut state,
            &request(FloatOutBoyAppDataCommand::DataRecordRequest, payload),
        );
        assert!(!handled, "payload {payload:?}");
        assert!(sent.is_empty(), "payload {payload:?}");
    }

    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let (handled, sent) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 9, 1]),
    );
    assert!(handled);
    assert_eq!(sent, [vec![101, 41, 1, 0b110, 1, 0, 3]]);
}

#[test]
fn manual_stop_preserves_samples_and_manual_start_clears_them() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    state.sample_data_recorder(SystemInstant::from_ticks(1));
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 0]),
    );

    let (_, stopped_header) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    assert_eq!(&stopped_header[0][2..6], &[0, 0, 0, 1]);

    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    let (_, restarted_header) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    assert_eq!(&restarted_header[0][2..6], &[0, 0, 0, 0]);
}

#[test]
fn empty_and_out_of_range_data_requests_match_refloat_response_policy() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    let (_, empty) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 0],
        ),
    );
    assert!(empty.is_empty(), "unexpected recorder response: {empty:?}");

    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    state.sample_data_recorder(SystemInstant::from_ticks(1));
    let (_, out_of_range) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 1],
        ),
    );
    assert_eq!(out_of_range, [vec![101, 43, 0, 0, 0, 1]]);
}

#[test]
fn engage_and_disengage_cover_every_autostart_autostop_combination() {
    for (autostart, autostop, expected_after_engage, expected_after_disengage) in [
        (false, false, false, false),
        (false, true, false, false),
        (true, false, true, true),
        (true, true, true, false),
    ] {
        let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
        for (submode, enabled) in [(2, autostart), (3, autostop)] {
            let _ = handle(
                &mut state,
                &request(
                    FloatOutBoyAppDataCommand::DataRecordRequest,
                    &[1, submode, u8::from(enabled)],
                ),
            );
        }

        state.trigger_data_recorder(true);
        let (_, engaged) = handle(
            &mut state,
            &request(FloatOutBoyAppDataCommand::RealtimeData, &[]),
        );
        assert_eq!(engaged[0][3] & 1 != 0, expected_after_engage);

        state.trigger_data_recorder(false);
        let (_, disengaged) = handle(
            &mut state,
            &request(FloatOutBoyAppDataCommand::RealtimeData, &[]),
        );
        assert_eq!(disengaged[0][3] & 1 != 0, expected_after_disengage);
    }
}

#[test]
fn data_response_paginates_at_the_refloat_send_buffer_boundary() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    for timestamp in 1..=24 {
        state.sample_data_recorder(SystemInstant::from_ticks(timestamp));
    }

    let (_, first_page) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 0],
        ),
    );
    assert_eq!(first_page[0].len(), 501);
    assert_eq!(&first_page[0][2..6], &[0, 0, 0, 0]);
    assert_eq!(&first_page[0][6..10], &[0, 0, 0, 1]);
    assert_eq!(&first_page[0][468..472], &[0, 0, 0, 15]);

    let (_, second_page) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 15],
        ),
    );
    assert_eq!(second_page[0].len(), 303);
    assert_eq!(&second_page[0][2..6], &[0, 0, 0, 15]);
    assert_eq!(&second_page[0][6..10], &[0, 0, 0, 16]);
    assert_eq!(&second_page[0][270..274], &[0, 0, 0, 24]);
}

#[test]
fn data_reply_snapshot_rejects_a_sample_length_larger_than_the_wire_buffer() {
    let mut response = [0; 511];
    let snapshot = super::data_recorder::DataRecorderReplySnapshot::Data {
        offset: 0,
        sample_len: 506,
    };

    assert_eq!(snapshot.write_to(&mut response), None);
}

#[test]
fn refloat_recording_advertises_and_delivers_latency_at_every_page_offset() {
    // RT_DATA_ALL_ITEMS in e96ddab, restricted to R entries by VISIT_REC.
    let ids = [
        "control.dt",
        "control.freq",
        "control.latency",
        "erpm",
        "dir_current",
        "duty_cycle",
        "batt_voltage",
        "pitch",
        "balance_pitch",
        "setpoint",
        "atr.setpoint",
        "torque_tilt.setpoint",
        "balance_current",
        "atr.transition_boost",
    ];
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.trigger_data_recorder(true);
    let dt = vescpkg_rs::VescSeconds::from_seconds(0.001);
    let mut stamp = 14_000;
    for initial in [0, stamp] {
        state.update_imu_latency(true, vescpkg_rs::HighResInstant::from_ticks(initial), dt);
    }
    for tick in 1..=24 {
        stamp += 28_000;
        state.update_imu_latency(true, vescpkg_rs::HighResInstant::from_ticks(stamp), dt);
        state.sample_data_recorder(SystemInstant::from_ticks(tick));
    }
    let command = FloatOutBoyAppDataCommand::DataRecordRequest;
    let (_, header) = handle(&mut state, &request(command, &[2, 1]));
    let mut cursor = &header[0][7..];
    assert_eq!(usize::from(header[0][6]), ids.len());
    for id in ids {
        let (len, rest) = cursor.split_first().unwrap();
        let (name, rest) = rest.split_at(usize::from(*len));
        assert_eq!(name, id.as_bytes());
        cursor = rest;
    }
    assert_eq!(cursor, []);
    for offset in 0_u8..24 {
        let (_, reply) = handle(&mut state, &request(command, &[2, 2, 0, 0, 0, offset]));
        let records = &reply[0][6..];
        let size = 5 + 2 * ids.len();
        assert_eq!(
            records.len(),
            (24 - usize::from(offset)).min(505 / size) * size
        );
        for (record, tick) in records.chunks_exact(size).zip(offset + 1..) {
            assert_eq!(record[..4], u32::from(tick).to_be_bytes());
            assert_eq!(
                record[9..11],
                vescpkg_rs::protocol_buffer::float16_auto_bits(f32::from(tick)).to_be_bytes()
            );
        }
    }
}

#[test]
fn zero_imu_sample_rate_falls_back_to_refloat_620hz_for_data_recorder() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.initialize_frequency_tracking(SampleRate::from_hertz(0.0), SystemInstant::from_ticks(10));
    let (_, replies) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 0]),
    );
    assert_eq!(replies.len(), 1);
    let mut expected = FloatOutBoyPackageState::new(sample_all_data_payloads());
    expected.initialize_frequency_tracking(
        SampleRate::from_hertz(620.0),
        SystemInstant::from_ticks(10),
    );
    let (_, expected_replies) = handle(
        &mut expected,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 0]),
    );
    assert_eq!(replies, expected_replies);
}
