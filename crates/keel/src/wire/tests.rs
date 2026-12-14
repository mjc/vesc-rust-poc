use super::*;

#[test]
fn fixed_wire_lengths_match_protocol() {
    assert_eq!(StatusReply::WIRE_LEN, 64);
    assert_eq!(ConfigReply::WIRE_LEN, 64);
    assert_eq!(ConfigWritePayload::WIRE_LEN, 49);
    assert_eq!(DiagnosticsReply::WIRE_LEN, 64);
    assert_eq!(TimingReply::WIRE_LEN, 64);
    assert_eq!(TraceRow::WIRE_LEN, 24);
    assert_eq!(TraceSummaryReply::WIRE_LEN, 64);
    assert_eq!(TracePageHeader::WIRE_LEN, 12);
}

#[test]
fn trace_row_round_trips_little_endian_bytes() {
    let row = TraceRow {
        time_ticks: 0x1234_5678,
        period_us: -2,
        command_age_ticks: u16::MAX,
        pitch: 1,
        rate: -1,
        speed: 2,
        erpm: -2,
        iq: 3,
        amps: -3,
        adc0: 4,
        adc1: -4,
    };
    let expected = [
        0x78, 0x56, 0x34, 0x12, 0xfe, 0xff, 0xff, 0xff, 1, 0, 0xff, 0xff, 2, 0, 0xfe, 0xff, 3, 0,
        0xfd, 0xff, 4, 0, 0xfc, 0xff,
    ];
    assert_eq!(row.to_wire_bytes(), expected);
    assert_eq!(TraceRow::decode(&expected), Some(row));
}

#[test]
fn reply_prefixes_and_zero_filled_tails_are_exact() {
    let timing = TimingReply {
        armed: true,
        stop: 5,
        count: 0,
        max_callback_gap_ticks: 0,
        max_period_error_us: 0,
        period_errors: 0,
        max_wait_ticks: 0,
        max_age_ticks: 0,
        late: 0,
        skipped: 0,
        superseded: 0,
        max_worker_gap_ticks: 0,
        worker_gaps: 0,
        callback_gaps: 0,
        min_callback_gap_ticks: 0,
        max_sensor_period_us: 0,
    };
    let mut expected = [0; 64];
    expected[..8].copy_from_slice(b"KEEL\x02\x05\x01\x05");
    assert_eq!(timing.to_wire_bytes(), expected);
    assert_eq!(TimingReply::decode(&expected), Some(timing));

    let diagnostics = DiagnosticsReply {
        mode: 1,
        stage: 2,
        time_ticks: 0x1234_5678,
        speed: 0.0,
        equilibrium: 0.0,
        attitude: 0.0,
        pushback: 0.0,
        margin: 0.0,
        duty: 0.0,
        motor_c: 0.0,
        fet_c: 0.0,
        grade_x100: 0.0,
        reserved: [0; 16],
    };
    let mut expected = [0; 64];
    expected[..12].copy_from_slice(b"KEEL\x02\x0c\x01\x02\x78\x56\x34\x12");
    assert_eq!(diagnostics.to_wire_bytes(), expected);
    assert_eq!(DiagnosticsReply::decode(&expected), Some(diagnostics));
}
