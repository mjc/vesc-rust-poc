use super::FloatOutBoyPackageState;
use crate::package::test_support::sample_all_data_payloads;
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use std::vec::Vec;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{SampleRate, TimestampTicks};

fn handle(state: &mut FloatOutBoyPackageState, request: &[u8]) -> (bool, Vec<Vec<u8>>) {
    let firmware = FirmwareTest::new();
    let mut now = || TimestampTicks::from_ticks(123);
    let mut replies = Vec::new();
    let mut reply = |bytes: &[u8]| {
        replies.push(bytes.to_vec());
        true
    };
    let handled =
        state.handle_packet_with_telemetry(&firmware.telemetry(), &mut now, &mut reply, request);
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
    use core::num::NonZeroU8;
    use float_out_boy_protocol::trail_telemetry::{TrailTuningHeaderV1, TrailTuningSampleV1};

    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.configure_data_recorder_sample_rate(SampleRate::from_hertz(620.0));
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 4, 1]),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    state.sample_data_recorder(TimestampTicks::from_ticks(0x0102_0304));
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 0]),
    );

    let (_, header) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    assert_eq!(
        TrailTuningHeaderV1::decode_response(&header[0]),
        Ok(TrailTuningHeaderV1 {
            sample_count: 1,
            schema_version: 1,
            sample_size: 31,
            sample_rate_hz: 620,
            decimation: NonZeroU8::MIN,
        })
    );

    let (_, data) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 0],
        ),
    );
    assert_eq!(&data[0][..10], &[101, 43, 0, 0, 0, 0, 1, 2, 3, 4]);
    assert_eq!(data[0].len(), 37);
    let sample = TrailTuningSampleV1::decode(&data[0][6..37]).expect("valid sample");
    assert_eq!(sample.timestamp_ticks, 0x0102_0304);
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
        state.sample_data_recorder(TimestampTicks::from_ticks(timestamp));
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
    state.sample_data_recorder(TimestampTicks::from_ticks(4));
    state.sample_data_recorder(TimestampTicks::from_ticks(5));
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
        state.sample_data_recorder(TimestampTicks::from_ticks(timestamp));
    }
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 0]),
    );

    let (_, data) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 0],
        ),
    );
    for (offset, expected) in [(6, 1), (37, 2), (68, 3), (99, 4)] {
        assert_eq!(&data[0][offset..offset + 4], &u32::to_be_bytes(expected));
    }
}

#[test]
fn recorder_triggers_and_overwrites_the_oldest_sample_like_refloat() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.trigger_data_recorder(true);
    for timestamp in 1..=25 {
        state.sample_data_recorder(TimestampTicks::from_ticks(timestamp));
    }
    state.trigger_data_recorder(false);
    state.sample_data_recorder(TimestampTicks::from_ticks(6));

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
    assert!(sent.is_empty());
}

#[test]
fn print_info_command_is_recognized_as_the_source_noop() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let (handled, sent) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::PrintInfo, &[]),
    );

    assert!(handled);
    assert!(sent.is_empty());
}

#[test]
fn unavailable_recorder_fails_closed_across_commands_flags_and_capability() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.stop_data_recorder();

    let (handled, recorder_response) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    assert!(handled);
    assert!(recorder_response.is_empty());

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
        assert!(handled, "payload {payload:?}");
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
    state.sample_data_recorder(TimestampTicks::from_ticks(1));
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
    assert!(empty.is_empty());

    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    state.sample_data_recorder(TimestampTicks::from_ticks(1));
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 0]),
    );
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
        state.sample_data_recorder(TimestampTicks::from_ticks(timestamp));
    }
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 0]),
    );

    let (_, first_page) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 0],
        ),
    );
    assert_eq!(first_page[0].len(), 502);
    assert_eq!(&first_page[0][2..6], &[0, 0, 0, 0]);
    assert_eq!(&first_page[0][6..10], &[0, 0, 0, 1]);
    assert_eq!(&first_page[0][471..475], &[0, 0, 0, 16]);

    let (_, second_page) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 16],
        ),
    );
    assert_eq!(second_page[0].len(), 254);
    assert_eq!(&second_page[0][2..6], &[0, 0, 0, 16]);
    assert_eq!(&second_page[0][6..10], &[0, 0, 0, 17]);
    assert_eq!(&second_page[0][223..227], &[0, 0, 0, 24]);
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
fn trail_tuning_profile_is_default_and_rejects_legacy_compact_selection() {
    use core::num::NonZeroU8;
    use float_out_boy_protocol::trail_contact::TrailContactHeaderV1;
    use float_out_boy_protocol::trail_telemetry::{
        DataRecorderProfile, TrailTuningHeaderV1, decode_data_recorder_profile_ack,
    };

    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.configure_data_recorder_sample_rate(SampleRate::from_hertz(620.0));

    let (_, query_default) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5]),
    );
    assert_eq!(query_default, [vec![101, 41, 1, 5, 1]]);
    assert_eq!(
        decode_data_recorder_profile_ack(&query_default[0]),
        Ok(DataRecorderProfile::TrailTuning)
    );

    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 4, 1]),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    state.sample_data_recorder(TimestampTicks::from_ticks(11));
    let (_, pre_switch_hdr) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    assert_eq!(
        TrailTuningHeaderV1::decode_response(&pre_switch_hdr[0]).map(|h| h.sample_count),
        Ok(1)
    );

    // Selecting legacy Compact (0) is ignored and preserves the active capture.
    let (_, reject_compact) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 0]),
    );
    assert_eq!(reject_compact, [vec![101, 41, 1, 5, 1]]);
    let (_, preserved_hdr) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    assert_eq!(
        TrailTuningHeaderV1::decode_response(&preserved_hdr[0]).map(|h| h.sample_count),
        Ok(1)
    );

    let (_, switch_contact) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 2]),
    );
    assert_eq!(switch_contact, [vec![101, 41, 1, 5, 2]]);
    let (_, contact_hdr) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    assert_eq!(
        TrailContactHeaderV1::decode_response(&contact_hdr[0]).map(|h| h.sample_count),
        Ok(0)
    );

    let (_, switch_trail) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 1]),
    );
    assert_eq!(switch_trail, [vec![101, 41, 1, 5, 1]]);

    let (_, unknown_profile) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 99]),
    );
    assert_eq!(unknown_profile, [vec![101, 41, 1, 5, 1]]);

    let (_, cleared_hdr) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    assert_eq!(
        TrailTuningHeaderV1::decode_response(&cleared_hdr[0]),
        Ok(TrailTuningHeaderV1 {
            sample_count: 0,
            schema_version: 1,
            sample_size: 31,
            sample_rate_hz: 620,
            decimation: NonZeroU8::MIN,
        })
    );
}

#[test]
fn trail_tuning_profile_records_bit31_masks_and_wraps() {
    use float_out_boy_protocol::trail_telemetry::{
        TRAIL_LIMIT_HIGH_BIT_DIAG, TRAIL_TUNING_SAMPLE_BYTES, TrailTuningHeaderV1,
        TrailTuningSampleV1,
    };

    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.configure_data_recorder_sample_rate(SampleRate::from_hertz(620.0));
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 1]),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 4, 1]),
    );

    state.all_data_payloads.set_ride_state(
        state
            .all_data_payloads
            .ride_state()
            .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::Detected),
    );
    let mut cfg = crate::trail::TrailConfigV1::DEFAULT;
    cfg.mode = crate::trail::TrailMode::TrailFeel;
    state.trail_config = cfg;
    state.set_trail_active_config(cfg);
    state.trail_observer_output = crate::trail::ObserverOutput {
        prime_state: crate::trail::ObserverPrimeState::Primed,
        v_board: crate::trail::BoardSpeed::from_meters_per_second(5.5),
        a_load: crate::trail::Acceleration::from_meters_per_second_squared(1.75),
        s_v: 0.96,
        ..crate::trail::ObserverOutput::default()
    };
    state.balance_loop.balance_current =
        vescpkg_rs::MotorCurrent::new(vescpkg_rs::prelude::Current::from_amps(24.5));
    state.all_data_payloads.set_setpoints(
        crate::protocol::FloatOutBoyRealtimeRuntimeSetpoints::new(
            vescpkg_rs::Angle::from_degrees(-1.5),
            vescpkg_rs::Angle::ZERO,
            vescpkg_rs::Angle::ZERO,
            vescpkg_rs::Angle::ZERO,
            vescpkg_rs::Angle::ZERO,
            vescpkg_rs::Angle::ZERO,
        ),
    );
    state.record_trail_tick_telemetry(&crate::trail::TrailControlCompensationSnapshot {
        theta_load_active: vescpkg_rs::Angle::from_degrees(-1.8),
        setpoint_active: vescpkg_rs::Angle::from_degrees(-1.5),
        i_cmd_active: vescpkg_rs::MotorCurrent::from_amps(24.5),
        limit_flags: TRAIL_LIMIT_HIGH_BIT_DIAG,
        ..crate::trail::TrailControlCompensationSnapshot::default()
    });

    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    for tick in 100..128_u32 {
        state.sample_data_recorder(TimestampTicks::from_ticks(tick));
    }

    let (_, hdr) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    let decoded_hdr =
        TrailTuningHeaderV1::decode_response(&hdr[0]).expect("TrailTuning header decodes");
    assert_eq!(decoded_hdr.sample_count, 24);
    assert_eq!(decoded_hdr.sample_size, 31);
    assert_eq!(decoded_hdr.sample_rate_hz, 620);

    let (_, page0) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 0],
        ),
    );
    assert_eq!(page0[0].len(), 6 + 16 * TRAIL_TUNING_SAMPLE_BYTES);
    let first = TrailTuningSampleV1::decode(&page0[0][6..6 + TRAIL_TUNING_SAMPLE_BYTES])
        .expect("sample 0 decodes");
    assert_eq!(first.timestamp_ticks, 104);
    assert_eq!(first.mode, crate::trail::TrailMode::TrailFeel);
    assert!(first.observer_valid);
    assert!(
        first.gate_mask.contains(
            float_out_boy_protocol::trail_telemetry::TRAIL_GATE_PROTECTION_OR_FAULT_PRESENT
        )
    );
    assert!(first.limit_mask.contains(TRAIL_LIMIT_HIGH_BIT_DIAG));
    assert!((first.v_board_m_s - 5.5).abs() <= 0.01);
    assert!((first.a_load_m_s2 - 1.75).abs() <= 0.002);
    assert!((first.setpoint_active_deg - (-1.5)).abs() <= 0.01);
    assert!((first.i_cmd_active_a - 24.5).abs() <= 0.02);
}

#[test]
fn data_recorder_falls_back_to_620hz_when_imu_filter_frequency_is_zero() {
    use float_out_boy_protocol::trail_telemetry::TrailTuningHeaderV1;

    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.configure_data_recorder_sample_rate(vescpkg_rs::SampleRate::ZERO);
    assert_eq!(state.data_recorder_sample_rate_hz, 620);

    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 1]),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    for tick in 100..128_u32 {
        state.sample_data_recorder(TimestampTicks::from_ticks(tick));
    }
    let (_, hdr) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    let decoded_hdr =
        TrailTuningHeaderV1::decode_response(&hdr[0]).expect("TrailTuning header decodes");
    assert_eq!(decoded_hdr.sample_rate_hz, 620);

    state.configure_data_recorder_sample_rate(vescpkg_rs::SampleRate::from_hertz(832.0));
    assert_eq!(state.data_recorder_sample_rate_hz, 832);
    let (_, rate_832_status) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 0]),
    );
    // 24 slots @ 832 Hz -> duration = floor(24 * 100 / 832) = 2 cs.
    assert_eq!(rate_832_status, [vec![101, 41, 1, 0b110, 255, 0, 2]]);

    // Returning to ZERO after 832 Hz falls both header and ring rate back to 620 Hz.
    state.configure_data_recorder_sample_rate(vescpkg_rs::SampleRate::ZERO);
    assert_eq!(state.data_recorder_sample_rate_hz, 620);
    let (_, fallback_status) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 0]),
    );
    assert_eq!(fallback_status, [vec![101, 41, 1, 0b110, 255, 0, 3]]);

    // Fractional rate rounds identically for header and ring (619.6 -> 620).
    state.configure_data_recorder_sample_rate(vescpkg_rs::SampleRate::from_hertz(619.6));
    assert_eq!(state.data_recorder_sample_rate_hz, 620);
    let (_, fractional_status) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 0]),
    );
    assert_eq!(fractional_status, [vec![101, 41, 1, 0b110, 255, 0, 3]]);
}

#[test]
fn trail_tuning_recorder_uses_current_imu_tick_fast_fields_and_retains_capture_decimation() {
    use float_out_boy_protocol::trail_telemetry::{TrailTuningHeaderV1, TrailTuningSampleV1};

    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.configure_data_recorder_sample_rate(SampleRate::from_hertz(620.0));
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 1]),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 4, 1]),
    );
    let mut cfg = crate::trail::TrailConfigV1::DEFAULT;
    cfg.mode = crate::trail::TrailMode::TrailFeel;
    state.trail_config = cfg;
    state.set_trail_active_config(cfg);
    state.record_trail_tick_telemetry(&crate::trail::TrailControlCompensationSnapshot {
        i_cmd_active: vescpkg_rs::MotorCurrent::from_amps(5.0),
        setpoint_active: vescpkg_rs::Angle::from_degrees(0.25),
        ..crate::trail::TrailControlCompensationSnapshot::default()
    });

    // Advance fast-loop state on the IMU tick without refreshing `record_trail_tick_telemetry`.
    state.balance_loop.balance_current =
        vescpkg_rs::MotorCurrent::new(vescpkg_rs::prelude::Current::from_amps(31.5));
    state.all_data_payloads.set_setpoints(
        crate::protocol::FloatOutBoyRealtimeRuntimeSetpoints::new(
            vescpkg_rs::Angle::from_degrees(-1.75),
            vescpkg_rs::Angle::ZERO,
            vescpkg_rs::Angle::ZERO,
            vescpkg_rs::Angle::ZERO,
            vescpkg_rs::Angle::ZERO,
            vescpkg_rs::Angle::ZERO,
        ),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    state.sample_data_recorder(TimestampTicks::from_ticks(42));
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 0]),
    );

    // Changing decimation after stopping must not relabel the retained capture's header.
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 4, 4]),
    );
    let (_, hdr) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    let decoded_hdr =
        TrailTuningHeaderV1::decode_response(&hdr[0]).expect("TrailTuning header decodes");
    assert_eq!(decoded_hdr.sample_count, 1);
    assert_eq!(decoded_hdr.decimation.get(), 1);

    let (_, page) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 0],
        ),
    );
    let sample = TrailTuningSampleV1::decode(&page[0][6..]).expect("sample decodes");
    assert!((sample.i_cmd_active_a - 31.5).abs() <= 0.02);
    assert!((sample.setpoint_active_deg - (-1.75)).abs() <= 0.01);
}

#[test]
fn trail_tuning_recorder_rejects_data_page_while_recording_is_active() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 1]),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    state.sample_data_recorder(TimestampTicks::from_ticks(10));

    let (_, while_recording) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 0],
        ),
    );
    assert!(while_recording.is_empty());

    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    let (_, after_header) = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &[2, 2, 0, 0, 0, 0],
        ),
    );
    assert_eq!(after_header.len(), 1);
}

#[cfg(test)]
fn make_contact_recorder_test_state(capacity_samples: usize) -> FloatOutBoyPackageState {
    use crate::package::test_support::sample_all_data_payloads_with_ride_state;
    use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
    use float_out_boy_protocol::trail_contact::TRAIL_CONTACT_SAMPLE_BYTES;

    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    state.initialize_data_recorder(Some(vescpkg_rs::FirmwareDataRecorderBuffer::for_test(
        capacity_samples * TRAIL_CONTACT_SAMPLE_BYTES,
    )));
    state.trail_config = crate::trail::TrailConfigV1 {
        mode: crate::trail::TrailMode::TrailFeel,
        wheel_radius_m: 0.133,
        ..crate::trail::TrailConfigV1::DEFAULT
    };
    state.trail_active_config = state.trail_config;
    state
}

#[test]
fn profile2_storage_swap_500hz_only_wrapping_and_page_packing() {
    use crate::package::threads::tick_float_out_boy_main_thread_with_elapsed;
    use float_out_boy_protocol::trail_contact::{
        TRAIL_CONTACT_HEADER_PROFILE_TAG, TRAIL_CONTACT_SAMPLE_BYTES, TrailContactHeaderV1,
        TrailContactSampleV1,
    };
    use float_out_boy_protocol::trail_telemetry::{
        DataRecorderProfile, decode_data_recorder_profile_ack,
    };
    use vescpkg_rs::*;

    let mut state = make_contact_recorder_test_state(10);
    let (_, ack2) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 2]),
    );
    assert_eq!(
        decode_data_recorder_profile_ack(&ack2[0]),
        Ok(DataRecorderProfile::TrailContactInput)
    );
    assert!(state.data_recorder_has_capability());
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 0]),
    );
    assert!(state.data_recorder_has_capability());
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 2]),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );

    for tick in 0_u32..10 {
        state.sample_data_recorder(TimestampTicks::from_ticks(tick));
    }
    assert_eq!(state.trail_contact_recorder_len(), 0);

    let (first, last) = {
        let fw = FirmwareTest::new();
        fw.set_imu_ready(true);
        let adc = AdcVoltage::new(Voltage::from_volts(3.0));
        let elapsed = VescSeconds::from_seconds(0.002);
        for step in 0_u32..14 {
            let _ = tick_float_out_boy_main_thread_with_elapsed(
                &mut state,
                &fw.telemetry(),
                &fw.imu(),
                &fw.motor(),
                adc,
                adc,
                TimestampTicks::from_ticks((step + 1) * 20 + u32::from(step == 13) * 3),
                elapsed,
            );
        }
        drop(fw);

        let (_, blocked) = handle(
            &mut state,
            &request(
                FloatOutBoyAppDataCommand::DataRecordRequest,
                &[2, 2, 0, 0, 0, 0],
            ),
        );
        assert!(blocked.is_empty());

        let (_, hdr_pkt) = handle(
            &mut state,
            &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
        );
        assert_eq!(hdr_pkt[0][6], TRAIL_CONTACT_HEADER_PROFILE_TAG);
        let hdr = TrailContactHeaderV1::decode_response(&hdr_pkt[0]).expect("header decodes");
        assert_eq!(
            (hdr.sample_count, hdr.sample_rate_hz, hdr.decimation),
            (10, 500, 1)
        );

        let (_, page0) = handle(
            &mut state,
            &request(
                FloatOutBoyAppDataCommand::DataRecordRequest,
                &[2, 2, 0, 0, 0, 0],
            ),
        );
        assert_eq!(page0[0].len(), 6 + 9 * TRAIL_CONTACT_SAMPLE_BYTES);
        let first = TrailContactSampleV1::decode(&page0[0][6..6 + TRAIL_CONTACT_SAMPLE_BYTES])
            .expect("first sample decodes");
        let (_, page1) = handle(
            &mut state,
            &request(
                FloatOutBoyAppDataCommand::DataRecordRequest,
                &[2, 2, 0, 0, 0, 9],
            ),
        );
        assert_eq!(page1[0].len(), 6 + TRAIL_CONTACT_SAMPLE_BYTES);
        let last = TrailContactSampleV1::decode(&page1[0][6..6 + TRAIL_CONTACT_SAMPLE_BYTES])
            .expect("last sample decodes");
        (first, last)
    };
    assert_eq!(last.seq, first.seq.wrapping_add(9));
    assert_eq!(first.dt_us, 2_000);
    assert_eq!(last.dt_us, 2_300);
}

#[cfg(test)]
fn step_profile2_freefall_ticks(state: &mut FloatOutBoyPackageState, tick: &mut u32, count: u16) {
    use crate::package::threads::tick_float_out_boy_main_thread_with_elapsed;
    use vescpkg_rs::*;
    let elapsed = VescSeconds::from_seconds(0.002);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let freefall = vescpkg_rs::ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::ZERO),
            ImuAccelerationY::new(AccelerationG::ZERO),
            ImuAccelerationZ::new(AccelerationG::from_g(0.15)),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::ZERO),
            ImuAngularRatePitch::new(AngularVelocity::ZERO),
            ImuAngularRateYaw::new(AngularVelocity::ZERO),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::ZERO),
            ImuMagneticFieldY::new(MagneticFluxDensity::ZERO),
            ImuMagneticFieldZ::new(MagneticFluxDensity::ZERO),
        ),
        elapsed,
    );
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    for _ in 0..count {
        *tick += 20;
        state.handle_imu_control_sample_with_inputs(
            freefall,
            Angle::ZERO,
            Angle::ZERO,
            &fw.motor(),
            TimestampTicks::from_ticks(*tick),
        );
        let _ = tick_float_out_boy_main_thread_with_elapsed(
            state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(*tick),
            elapsed,
        );
    }
}

#[test]
fn profile2_stop_triggers_manual_holdoff_and_config_change_without_observer_reset() {
    use crate::package::threads::tick_float_out_boy_main_thread_with_elapsed;
    use float_out_boy_protocol::trail_contact::{
        ContactFlags, encode_trail_contact_trigger_payload,
    };
    use vescpkg_rs::*;

    let mut state = make_contact_recorder_test_state(64);
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 2]),
    );
    let trigger_payload =
        encode_trail_contact_trigger_payload(ContactFlags::AIRBORNE_CONFIRMED, 20);
    let _ = handle(
        &mut state,
        &request(
            FloatOutBoyAppDataCommand::DataRecordRequest,
            &trigger_payload,
        ),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );

    let mut tick = 0_u32;
    step_profile2_freefall_ticks(&mut state, &mut tick, 45);
    assert!(
        !state
            .data_recorder_available_flags()
            .contains(vescpkg_rs::DataRecorderFlags::RECORDING)
    );
    assert!(state.trail_contact_recorder_len() > 25);

    let gen_before = state.trail_contact_telemetry.reset_generation();
    let no_trig = encode_trail_contact_trigger_payload(ContactFlags::EMPTY, 0);
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &no_trig),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    let elapsed = VescSeconds::from_seconds(0.002);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    {
        let fw = FirmwareTest::new();
        fw.set_imu_ready(true);
        tick += 20;
        let _ = tick_float_out_boy_main_thread_with_elapsed(
            &mut state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(tick),
            elapsed,
        );
        assert!(
            state
                .data_recorder_available_flags()
                .contains(vescpkg_rs::DataRecorderFlags::RECORDING)
        );
        let next_config = crate::trail::TrailConfigV1 {
            wheel_radius_m: 0.145,
            ..state.trail_config
        };
        let _ = state
            .prepare_trail_config_update(&next_config.encode(), TimestampTicks::from_ticks(tick));
        tick += 20;
        let _ = tick_float_out_boy_main_thread_with_elapsed(
            &mut state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(tick),
            elapsed,
        );
    }
    assert!(
        !state
            .data_recorder_available_flags()
            .contains(vescpkg_rs::DataRecorderFlags::RECORDING)
    );
    assert_eq!(state.trail_contact_telemetry.reset_generation(), gen_before);
    let (_, frozen_hdr_pkt) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    let frozen_hdr = float_out_boy_protocol::trail_contact::TrailContactHeaderV1::decode_response(
        &frozen_hdr_pkt[0],
    )
    .expect("frozen header decodes after config-change stop");
    assert!((frozen_hdr.wheel_radius_m - 0.133).abs() < 1.0e-6);
}

#[test]
fn review_r2_guards_signed_zero_crc_zero_sample_meta_and_rejected_switch() {
    use crate::package::threads::tick_float_out_boy_main_thread_with_elapsed;
    use float_out_boy_protocol::trail_contact::{ContactFlags, TrailContactHeaderV1};
    use float_out_boy_protocol::trail_telemetry::{
        DataRecorderProfile, decode_data_recorder_profile_ack, encode_trail_contact_trigger_payload,
    };
    use vescpkg_rs::FirmwareDataRecorderBuffer;
    use vescpkg_rs::*;

    let mut state = make_contact_recorder_test_state(8);
    let cfg_pos = crate::trail::TrailConfigV1 {
        rolling_resistance_accel_m_s2: 0.0,
        ..crate::trail::TrailConfigV1::DEFAULT
    };
    let mut cfg_neg = cfg_pos;
    cfg_neg.rolling_resistance_accel_m_s2 = -0.0;
    state.set_trail_active_config(cfg_pos);
    let crc_pos = state.cached_trail_active_config_crc32();
    state.set_trail_active_config(cfg_neg);
    let crc_neg = state.cached_trail_active_config_crc32();
    assert_ne!(crc_pos, crc_neg);

    let no_trig = encode_trail_contact_trigger_payload(ContactFlags::EMPTY, 0);
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 2]),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &no_trig),
    );
    let _ = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    let next_config = crate::trail::TrailConfigV1 {
        wheel_radius_m: 0.15,
        ..state.trail_config
    };
    let _ =
        state.prepare_trail_config_update(&next_config.encode(), TimestampTicks::from_ticks(19));
    {
        let fw = FirmwareTest::new();
        fw.set_imu_ready(true);
        let adc = AdcVoltage::new(Voltage::from_volts(3.0));
        let _ = tick_float_out_boy_main_thread_with_elapsed(
            &mut state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(20),
            VescSeconds::from_seconds(0.002),
        );
    }
    assert!(
        !state
            .data_recorder_available_flags()
            .contains(DataRecorderFlags::RECORDING)
    );
    assert_eq!(state.trail_contact_recorder_len(), 0);
    let (_, zero_hdr_pkt) = handle(
        &mut state,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[2, 1]),
    );
    let zero_hdr =
        TrailContactHeaderV1::decode_response(&zero_hdr_pkt[0]).expect("zero-sample frozen header");
    assert!((zero_hdr.wheel_radius_m - 0.133).abs() < 1.0e-6);

    let mut small = FloatOutBoyPackageState::new(sample_all_data_payloads());
    small.initialize_data_recorder(Some(FirmwareDataRecorderBuffer::for_test(32)));
    let _ = handle(
        &mut small,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 4, 1]),
    );
    let _ = handle(
        &mut small,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 1, 1]),
    );
    small.sample_data_recorder(TimestampTicks::from_ticks(10));
    assert_eq!(small.data_recorder.records().len(), 1);
    let (_, ack) = handle(
        &mut small,
        &request(FloatOutBoyAppDataCommand::DataRecordRequest, &[1, 5, 2]),
    );
    assert_eq!(
        decode_data_recorder_profile_ack(&ack[0]),
        Ok(DataRecorderProfile::TrailTuning)
    );
    assert!(
        small
            .data_recorder_available_flags()
            .contains(DataRecorderFlags::RECORDING)
    );
    assert_eq!(small.data_recorder.records().len(), 1);
}
