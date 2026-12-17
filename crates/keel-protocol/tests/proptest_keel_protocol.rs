//! Property-based tests for `keel-protocol`.
#![cfg(not(target_arch = "arm"))]

use keel_protocol::{
    ArmCommand, ArmMode, ConfigReply, ConfigWritePayload, DecodeError, DiagnosticsReply,
    EquilibriumMode, KeelRequest, PersistenceReply, Request, StatusReply, StatusRequest,
    TimingReply, TracePageHeader, TraceRequest, TraceRow, TraceSummaryReply, TraceTargetsHeader,
    TraceTargetsReply,
};
use proptest::prelude::*;

proptest! {
    #![proptest_config(ProptestConfig { cases: 256, failure_persistence: None, .. ProptestConfig::default() })]

    #[test]
    fn arbitrary_request_bytes_never_panic(bytes in proptest::collection::vec(any::<u8>(), 0..160)) {
        let _ = Request::parse(&bytes);
    }

    #[test]
    fn equilibrium_wire_mapping_is_total_for_known_and_rejects_unknown(code in any::<u8>()) {
        for mode in [EquilibriumMode::Physical, EquilibriumMode::Integral] {
            prop_assert_eq!(EquilibriumMode::from_wire_id(mode.wire_code()), Some(mode));
        }
        if code > 1 { prop_assert_eq!(EquilibriumMode::from_wire_id(code), None); }
    }

    #[test]
    fn encoded_request_variants_parse(bytes in any::<[u8; 4]>(), offset in any::<u16>()) {
        let token = u32::from_le_bytes(bytes);
        for (packet, expected) in [
            (b"KEEL\x02\x00".to_vec(), Request::Status),
            (b"KEEL\x02\x03".to_vec(), Request::Stop),
            (b"KEEL\x02\x05".to_vec(), Request::Timing),
            (b"KEEL\x02\x06".to_vec(), Request::Trace(TraceRequest::Summary)),
            (b"KEEL\x02\x0a".to_vec(), Request::ConfigRead),
            (b"KEEL\x02\x0c".to_vec(), Request::Diagnostics),
            (b"KEEL\x02\x0d".to_vec(), Request::Persistence),
            ([b"KEEL\x02\x04".as_slice(), &bytes].concat(), Request::Arm { mode: ArmMode::Handtest, token }),
            ([b"KEEL\x02\x09".as_slice(), &bytes].concat(), Request::Arm { mode: ArmMode::Ride, token }),
            ([b"KEEL\x02\x08".as_slice(), &bytes].concat(), Request::Trace(TraceRequest::Resume { id: token })),
        ] { prop_assert_eq!(Request::parse(&packet), Ok(expected)); }
        let _ = offset;
    }

    #[test]
    fn timing_reply_round_trips_and_rejects_bad_bool(value in any::<bool>(), stop in any::<u8>(), count in any::<u32>()) {
        let reply = keel_protocol::TimingReply { armed: value, stop, count, ..keel_protocol::TimingReply::default() };
        let encoded = reply.to_wire_bytes();
        prop_assert_eq!(keel_protocol::TimingReply::decode(&encoded), Some(reply));
        let mut malformed = encoded;
        malformed[6] = 2;
        prop_assert_eq!(keel_protocol::TimingReply::decode(&malformed), None);
        prop_assert_eq!(keel_protocol::TimingReply::decode(&encoded[..encoded.len()-1]), None);
    }

    #[test]
    fn reserved_config_bytes_are_rejected(byte in 1u8..=255) {
        let mut payload = keel_protocol::ConfigWritePayload { reserved_mode: 0, radius_m: 0.2, kt_nm_per_a: 1.0, mass_kg: 80.0, wheel_inertia_kg_m2: 0.1, posture_gain_deg_per_grade: 0.0, drive_a: 10.0, brake_a: 10.0, discharge_a: 10.0, charge_a: 2.0, min_v: 30.0, max_v: 60.0, pole_pairs: 15, reserved: [0; 2] }.to_wire_bytes();
        payload[0] = byte;
        prop_assert_eq!(keel_protocol::ConfigWritePayload::decode_validated(&payload), Err(DecodeError::Reserved));
    }
}

fn finite_f32() -> proptest::num::f32::Any {
    proptest::num::f32::POSITIVE
        | proptest::num::f32::NEGATIVE
        | proptest::num::f32::NORMAL
        | proptest::num::f32::SUBNORMAL
        | proptest::num::f32::ZERO
}

fn check_wire_invariants<T, const N: usize>(
    msg: T,
    encoded: [u8; N],
    decode: fn(&[u8]) -> Option<T>,
    prefix_len: usize,
    bool_offsets: &[usize],
    bad_bool: u8,
    extra: &[u8],
) -> Result<(), TestCaseError>
where
    T: core::fmt::Debug + PartialEq,
{
    prop_assert_eq!(decode(&encoded), Some(msg));

    for prefix_idx in 0..prefix_len {
        let mut corrupted = encoded;
        corrupted[prefix_idx] ^= 0x01;
        prop_assert_eq!(decode(&corrupted), None);
    }

    for len in 0..N {
        prop_assert_eq!(decode(&encoded[..len]), None);
    }

    let mut with_trailing = Vec::with_capacity(N + extra.len().max(1));
    with_trailing.extend_from_slice(&encoded);
    if extra.is_empty() {
        with_trailing.push(0);
    } else {
        with_trailing.extend_from_slice(extra);
    }
    prop_assert_eq!(decode(&with_trailing), None);

    for &offset in bool_offsets {
        let mut malformed = encoded;
        malformed[offset] = bad_bool;
        prop_assert_eq!(decode(&malformed), None);
    }

    Ok(())
}

fn trailing_bytes() -> impl Strategy<Value = Vec<u8>> {
    proptest::collection::vec(any::<u8>(), 1..=16)
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 256, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn status_reply_wire_round_trip_and_rejections(
        accepted in any::<bool>(),
        header in any::<[u8; 2]>(),
        counters in any::<[u32; 5]>(),
        floats in proptest::array::uniform9(finite_f32()),
        bad_bool in 2u8..=255,
        extra in trailing_bytes(),
    ) {
        let msg = StatusReply {
            accepted,
            mode: header[0],
            stage: header[1],
            time_ticks: counters[0],
            count: counters[1],
            processed: counters[2],
            max_work_us: counters[3],
            adc0: floats[0],
            adc1: floats[1],
            pitch: floats[2],
            erpm: floats[3],
            iq: floats[4],
            issued: floats[5],
            volts: floats[6],
            predicted: floats[7],
            roll: floats[8],
            acquired_ticks: counters[4],
        };
        check_wire_invariants(
            msg,
            msg.to_wire_bytes(),
            StatusReply::decode,
            5,
            &[5],
            bad_bool,
            &extra,
        )?;
    }

    #[test]
    fn config_reply_wire_round_trip_and_rejections(
        operation in any::<u8>(),
        accepted in any::<bool>(),
        mode in any::<u8>(),
        floats in proptest::array::uniform11(finite_f32()),
        pole_pairs in any::<u16>(),
        reserved in any::<[u8; 10]>(),
        bad_bool in 2u8..=255,
        extra in trailing_bytes(),
    ) {
        let msg = ConfigReply {
            operation,
            accepted,
            mode,
            radius_m: floats[0],
            kt_nm_per_a: floats[1],
            mass_kg: floats[2],
            wheel_inertia_kg_m2: floats[3],
            posture_gain_deg_per_grade: floats[4],
            drive_a: floats[5],
            brake_a: floats[6],
            discharge_a: floats[7],
            charge_a: floats[8],
            min_v: floats[9],
            max_v: floats[10],
            pole_pairs,
            reserved,
        };
        check_wire_invariants(
            msg,
            msg.to_wire_bytes(),
            ConfigReply::decode,
            5,
            &[6],
            bad_bool,
            &extra,
        )?;
    }

    #[test]
    fn config_write_payload_wire_round_trip_and_rejections(
        reserved_mode in any::<u8>(),
        floats in proptest::array::uniform11(finite_f32()),
        pole_pairs in any::<u16>(),
        reserved in any::<[u8; 2]>(),
        extra in trailing_bytes(),
    ) {
        let msg = ConfigWritePayload {
            reserved_mode,
            radius_m: floats[0],
            kt_nm_per_a: floats[1],
            mass_kg: floats[2],
            wheel_inertia_kg_m2: floats[3],
            posture_gain_deg_per_grade: floats[4],
            drive_a: floats[5],
            brake_a: floats[6],
            discharge_a: floats[7],
            charge_a: floats[8],
            min_v: floats[9],
            max_v: floats[10],
            pole_pairs,
            reserved,
        };
        let encoded = msg.to_wire_bytes();
        check_wire_invariants(
            msg,
            encoded,
            ConfigWritePayload::decode,
            0,
            &[],
            2,
            &extra,
        )?;

        for len in 0..ConfigWritePayload::WIRE_LEN {
            prop_assert_eq!(
                ConfigWritePayload::decode_validated(&encoded[..len]),
                Err(DecodeError::Shape)
            );
        }
        let mut with_trailing = Vec::with_capacity(encoded.len() + extra.len());
        with_trailing.extend_from_slice(&encoded);
        with_trailing.extend_from_slice(&extra);
        prop_assert_eq!(
            ConfigWritePayload::decode_validated(&with_trailing),
            Err(DecodeError::Shape)
        );

        let clean = ConfigWritePayload {
            reserved_mode: 0,
            reserved: [0; 2],
            ..msg
        };
        let clean_bytes = clean.to_wire_bytes();
        prop_assert_eq!(ConfigWritePayload::decode_validated(&clean_bytes), Ok(clean));

        if reserved_mode != 0 || reserved != [0; 2] {
            prop_assert_eq!(
                ConfigWritePayload::decode_validated(&encoded),
                Err(DecodeError::Reserved)
            );
        }
    }

    #[test]
    fn diagnostics_reply_wire_round_trip_and_rejections(
        mode in any::<u8>(),
        stage in any::<u8>(),
        time_ticks in any::<u32>(),
        floats in proptest::array::uniform9(finite_f32()),
        reserved in any::<[u8; 16]>(),
        extra in trailing_bytes(),
    ) {
        let msg = DiagnosticsReply {
            mode,
            stage,
            time_ticks,
            speed: floats[0],
            equilibrium: floats[1],
            attitude: floats[2],
            pushback: floats[3],
            margin: floats[4],
            duty: floats[5],
            motor_c: floats[6],
            fet_c: floats[7],
            grade_x100: floats[8],
            reserved,
        };
        check_wire_invariants(
            msg,
            msg.to_wire_bytes(),
            DiagnosticsReply::decode,
            6,
            &[],
            2,
            &extra,
        )?;
    }

    #[test]
    fn persistence_reply_wire_round_trip_and_rejections(
        accepted in any::<bool>(),
        status in any::<u8>(),
        generation in any::<u32>(),
        has_saved_generation in any::<bool>(),
        saved_generation in any::<u32>(),
        reserved in any::<[u8; 47]>(),
        bad_bool in 2u8..=255,
        extra in trailing_bytes(),
    ) {
        let msg = PersistenceReply {
            accepted,
            status,
            generation,
            has_saved_generation,
            saved_generation,
            reserved,
        };
        check_wire_invariants(
            msg,
            msg.to_wire_bytes(),
            PersistenceReply::decode,
            6,
            &[6, 12],
            bad_bool,
            &extra,
        )?;
    }

    #[test]
    fn timing_reply_full_wire_round_trip_and_rejections(
        armed in any::<bool>(),
        stop in any::<u8>(),
        counters in any::<[u32; 14]>(),
        bad_bool in 2u8..=255,
        extra in trailing_bytes(),
    ) {
        let msg = TimingReply {
            armed,
            stop,
            count: counters[0],
            max_callback_gap_ticks: counters[1],
            max_period_error_us: counters[2],
            period_errors: counters[3],
            max_wait_ticks: counters[4],
            max_age_ticks: counters[5],
            late: counters[6],
            skipped: counters[7],
            superseded: counters[8],
            max_worker_gap_ticks: counters[9],
            worker_gaps: counters[10],
            callback_gaps: counters[11],
            min_callback_gap_ticks: counters[12],
            max_sensor_period_us: counters[13],
        };
        check_wire_invariants(
            msg,
            msg.to_wire_bytes(),
            TimingReply::decode,
            6,
            &[6],
            bad_bool,
            &extra,
        )?;
    }

    #[test]
    fn trace_row_wire_round_trip_and_rejections(
        time_ticks in any::<u32>(),
        command_age_ticks in any::<u16>(),
        signed in any::<[i16; 9]>(),
        extra in trailing_bytes(),
    ) {
        let msg = TraceRow {
            time_ticks,
            period_us: signed[0],
            command_age_ticks,
            pitch: signed[1],
            rate: signed[2],
            speed: signed[3],
            erpm: signed[4],
            iq: signed[5],
            amps: signed[6],
            adc0: signed[7],
            adc1: signed[8],
        };
        check_wire_invariants(
            msg,
            msg.to_wire_bytes(),
            TraceRow::decode,
            0,
            &[],
            2,
            &extra,
        )?;
    }

    #[test]
    fn trace_summary_and_targets_replies_wire_round_trip_and_rejections(
        stopped in any::<bool>(),
        stop in any::<u8>(),
        id in any::<u32>(),
        row_count in any::<u16>(),
        offset in any::<u16>(),
        rows in any::<[u8; 48]>(),
        bad_bool in 2u8..=255,
        extra in trailing_bytes(),
    ) {
        let summary = TraceSummaryReply {
            stopped,
            stop,
            id,
            row_count,
            offset,
            rows,
        };
        check_wire_invariants(
            summary,
            summary.to_wire_bytes(),
            TraceSummaryReply::decode,
            6,
            &[6],
            bad_bool,
            &extra,
        )?;

        let targets = TraceTargetsReply {
            stopped,
            stop,
            id,
            row_count,
            offset,
            rows,
        };
        check_wire_invariants(
            targets,
            targets.to_wire_bytes(),
            TraceTargetsReply::decode,
            6,
            &[6],
            bad_bool,
            &extra,
        )?;
    }

    #[test]
    fn trace_headers_and_commands_wire_round_trip_and_rejections(
        id in any::<u32>(),
        offset in any::<u16>(),
        action in any::<u8>(),
        body in any::<[u8; 49]>(),
        extra in trailing_bytes(),
    ) {
        let page_header = TracePageHeader { id, offset };
        check_wire_invariants(
            page_header,
            page_header.to_wire_bytes(),
            TracePageHeader::decode,
            6,
            &[],
            2,
            &extra,
        )?;

        let targets_header = TraceTargetsHeader { id, offset };
        check_wire_invariants(
            targets_header,
            targets_header.to_wire_bytes(),
            TraceTargetsHeader::decode,
            6,
            &[],
            2,
            &extra,
        )?;

        let status_req = StatusRequest;
        check_wire_invariants(
            status_req,
            status_req.to_wire_bytes(),
            StatusRequest::decode,
            6,
            &[],
            2,
            &extra,
        )?;

        let arm = ArmCommand { action, token: id };
        check_wire_invariants(
            arm,
            arm.to_wire_bytes(),
            ArmCommand::decode,
            5,
            &[],
            2,
            &extra,
        )?;

        let keel_req = KeelRequest { action, body };
        check_wire_invariants(
            keel_req,
            keel_req.to_wire_bytes(),
            KeelRequest::decode,
            5,
            &[],
            2,
            &extra,
        )?;
    }
}
