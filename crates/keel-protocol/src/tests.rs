use super::*;

#[test]
fn trace_stop_reason_codes_are_stable_and_named() {
    for (reason, code, name) in [
        (StopReason::None, 0, "none"),
        (StopReason::Timing, 5, "timing"),
        (StopReason::Sensor, 6, "sensor"),
        (StopReason::LimitsUnspecified, 7, "limits_unspecified"),
        (StopReason::Contact, 8, "contact"),
        (StopReason::Attitude, 9, "attitude"),
        (StopReason::Speed, 10, "speed"),
        (StopReason::OutputFailed, 11, "output_failed"),
        (StopReason::Invalid, 32, "invalid"),
        (StopReason::Firmware, 33, "firmware"),
        (StopReason::OutputDisabled, 34, "output_disabled"),
        (StopReason::Calibration, 35, "calibration"),
        (StopReason::ImuInitializing, 36, "imu_initializing"),
        (StopReason::Traction, 37, "traction"),
        (StopReason::UnderVoltage, 38, "under_voltage"),
        (StopReason::OverVoltage, 39, "over_voltage"),
        (StopReason::MotorTemperature, 40, "motor_temperature"),
        (StopReason::FetTemperature, 41, "fet_temperature"),
        (StopReason::Supply, 42, "supply"),
        (StopReason::Duty, 43, "duty"),
        (StopReason::Unloaded, 44, "unloaded"),
        (StopReason::Bounds, 45, "bounds"),
        (StopReason::RequestedCurrent, 46, "requested_current"),
        (StopReason::HandtestCurrent, 47, "handtest_current"),
        (StopReason::BrakeAuthority, 48, "brake_authority"),
        (StopReason::Bms, 49, "bms"),
    ] {
        assert_eq!(reason.id(), code);
        assert_eq!(StopReason::from_wire_id(code), Some(reason));
        assert_eq!(reason.as_str(), name);
    }
    assert_eq!(StopReason::from_wire_id(31), None);
}

fn zero_config() -> ConfigWritePayload {
    ConfigWritePayload {
        reserved_mode: 0,
        radius_m: 0.0,
        kt_nm_per_a: 0.0,
        mass_kg: 0.0,
        wheel_inertia_kg_m2: 0.0,
        posture_gain_deg_per_grade: 0.0,
        drive_a: 0.0,
        brake_a: 0.0,
        discharge_a: 0.0,
        charge_a: 0.0,
        min_v: 0.0,
        max_v: 0.0,
        pole_pairs: 0,
        reserved: [0; 2],
    }
}

#[test]
fn status_config_and_diagnostics_keep_golden_layouts() {
    assert_eq!(StatusRequest.to_wire_bytes(), *b"KEEL\x02\x00");
    assert_eq!(StatusReply::WIRE_LEN, 64);
    assert_eq!(ConfigReply::WIRE_LEN, 64);
    assert_eq!(PersistenceReply::WIRE_LEN, 64);
    assert_eq!(ConfigWritePayload::WIRE_LEN, 49);
    assert_eq!(DiagnosticsReply::WIRE_LEN, 64);

    let mut status = [0; 64];
    status[..5].copy_from_slice(b"KEEL\x02");
    assert_eq!(
        StatusReply {
            accepted: false,
            mode: 0,
            stage: 0,
            time_ticks: 0,
            count: 0,
            processed: 0,
            max_work_us: 0,
            adc0: 0.0,
            adc1: 0.0,
            pitch: 0.0,
            erpm: 0.0,
            iq: 0.0,
            issued: 0.0,
            volts: 0.0,
            predicted: 0.0,
            roll: 0.0,
            acquired_ticks: 0,
        }
        .to_wire_bytes(),
        status
    );

    let mut config = [0; 64];
    config[..6].copy_from_slice(b"KEEL\x02\x0a");
    assert_eq!(
        ConfigReply {
            operation: 10,
            accepted: false,
            mode: 0,
            radius_m: 0.0,
            kt_nm_per_a: 0.0,
            mass_kg: 0.0,
            wheel_inertia_kg_m2: 0.0,
            posture_gain_deg_per_grade: 0.0,
            drive_a: 0.0,
            brake_a: 0.0,
            discharge_a: 0.0,
            charge_a: 0.0,
            min_v: 0.0,
            max_v: 0.0,
            pole_pairs: 0,
            reserved: [0; 10],
        }
        .to_wire_bytes(),
        config
    );

    let mut persistence = [0; 64];
    persistence[..6].copy_from_slice(b"KEEL\x02\x0d");
    assert_eq!(
        PersistenceReply {
            accepted: false,
            status: 0,
            generation: 0,
            has_saved_generation: false,
            saved_generation: 0,
            reserved: [0; 47],
        }
        .to_wire_bytes(),
        persistence
    );

    assert_eq!(zero_config().to_wire_bytes(), [0; 49]);

    let mut diagnostics = [0; 64];
    diagnostics[..6].copy_from_slice(b"KEEL\x02\x0c");
    assert_eq!(
        DiagnosticsReply {
            mode: 0,
            stage: 0,
            time_ticks: 0,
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
        }
        .to_wire_bytes(),
        diagnostics
    );
}

#[test]
fn timing_trace_and_requests_keep_golden_layouts() {
    assert_eq!(TimingReply::WIRE_LEN, 64);
    assert_eq!(TraceRow::WIRE_LEN, 24);
    assert_eq!(TraceSummaryReply::WIRE_LEN, 64);
    assert_eq!(TracePageHeader::WIRE_LEN, 12);

    let mut timing = [0; 64];
    timing[..6].copy_from_slice(b"KEEL\x02\x05");
    assert_eq!(
        TimingReply {
            armed: false,
            stop: 0,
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
        }
        .to_wire_bytes(),
        timing
    );

    assert_eq!(
        TraceRow {
            time_ticks: 0,
            period_us: 0,
            command_age_ticks: 0,
            pitch: 0,
            rate: 0,
            speed: 0,
            erpm: 0,
            iq: 0,
            amps: 0,
            adc0: 0,
            adc1: 0,
        }
        .to_wire_bytes(),
        [0; 24]
    );

    let mut summary = [0; 64];
    summary[..6].copy_from_slice(b"KEEL\x02\x06");
    assert_eq!(
        TraceSummaryReply {
            stopped: false,
            stop: 0,
            id: 0,
            row_count: 0,
            offset: 0,
            rows: [0; 48],
        }
        .to_wire_bytes(),
        summary
    );

    let mut page = [0; 12];
    page[..6].copy_from_slice(b"KEEL\x02\x07");
    assert_eq!(TracePageHeader { id: 0, offset: 0 }.to_wire_bytes(), page);

    let mut arm = [0; 10];
    arm[..6].copy_from_slice(b"KEEL\x02\x04");
    arm[6..].copy_from_slice(&0x1234_5678_u32.to_le_bytes());
    assert_eq!(
        ArmCommand {
            action: 4,
            token: 0x1234_5678
        }
        .to_wire_bytes(),
        arm
    );

    let mut request = [0; 55];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    assert_eq!(
        KeelRequest {
            action: 11,
            body: [0; 49]
        }
        .to_wire_bytes(),
        request
    );
}

#[test]
fn action_and_trace_resume_keep_golden_layouts() {
    assert_eq!(
        ActionRequest { action: 6 }.to_wire_bytes(),
        *b"KEEL\x02\x06"
    );

    assert_eq!(TraceResumeRequest::WIRE_LEN, 10);
    assert_eq!(TraceResumeReply::WIRE_LEN, 64);
    let mut resume_req = [0; 10];
    resume_req[..6].copy_from_slice(b"KEEL\x02\x08");
    resume_req[6..].copy_from_slice(&0x1234_5678_u32.to_le_bytes());
    assert_eq!(
        TraceResumeRequest { id: 0x1234_5678 }.to_wire_bytes(),
        resume_req
    );
    let mut resume_ack = [0; 64];
    resume_ack[..6].copy_from_slice(b"KEEL\x02\x08");
    resume_ack[8..12].copy_from_slice(&0x1234_5678_u32.to_le_bytes());
    assert_eq!(
        TraceResumeReply::for_id(0x1234_5678).to_wire_bytes(),
        resume_ack
    );
    assert_eq!(
        TraceResumeReply::decode(&resume_ack),
        Some(TraceResumeReply::for_id(0x1234_5678))
    );
}

#[test]
fn trace_targets_request_and_reply_keep_golden_layouts() {
    assert_eq!(TraceTargetsHeader::WIRE_LEN, 12);
    assert_eq!(TraceTargetsReply::WIRE_LEN, 64);

    let mut request = [0; 12];
    request[..6].copy_from_slice(b"KEEL\x02\x0e");
    request[6..10].copy_from_slice(&0x1234_5678_u32.to_le_bytes());
    request[10..12].copy_from_slice(&0x0102_u16.to_le_bytes());
    assert_eq!(
        TraceTargetsHeader {
            id: 0x1234_5678,
            offset: 0x0102
        }
        .to_wire_bytes(),
        request
    );

    let mut reply = [0; 64];
    reply[..6].copy_from_slice(b"KEEL\x02\x0e");
    reply[6] = 1;
    reply[7] = 42;
    reply[8..12].copy_from_slice(&0x1234_5678_u32.to_le_bytes());
    reply[12..14].copy_from_slice(&0x0201_u16.to_le_bytes());
    reply[14..16].copy_from_slice(&0x0102_u16.to_le_bytes());
    reply[16..18].copy_from_slice(&(-123_i16).to_le_bytes());
    reply[18..20].copy_from_slice(&i16::MIN.to_le_bytes());
    let mut rows = [0; 48];
    rows[..2].copy_from_slice(&(-123_i16).to_le_bytes());
    rows[2..4].copy_from_slice(&i16::MIN.to_le_bytes());
    assert_eq!(
        TraceTargetsReply {
            stopped: true,
            stop: 42,
            id: 0x1234_5678,
            row_count: 0x0201,
            offset: 0x0102,
            rows
        }
        .to_wire_bytes(),
        reply
    );
}

#[test]
fn parser_accepts_each_existing_v2_request_and_rejects_unknown_shapes() {
    let cases: &[(&[u8], Request)] = &[
        (b"KEEL\x02\x00", Request::Status),
        (b"KEEL\x02\x03", Request::Stop),
        (b"KEEL\x02\x05", Request::Timing),
        (b"KEEL\x02\x06", Request::Trace(TraceRequest::Summary)),
        (
            b"KEEL\x02\x0e\x78\x56\x34\x12\x02\x01",
            Request::Trace(TraceRequest::Targets {
                id: 0x1234_5678,
                offset: 0x0102,
            }),
        ),
        (
            b"KEEL\x02\x08\x78\x56\x34\x12",
            Request::Trace(TraceRequest::Resume { id: 0x1234_5678 }),
        ),
        (
            b"KEEL\x02\x09\x78\x56\x34\x12",
            Request::Arm {
                mode: ArmMode::Ride,
                token: 0x1234_5678,
            },
        ),
        (
            b"KEEL\x02\x04\x78\x56\x34\x12",
            Request::Arm {
                mode: ArmMode::Handtest,
                token: 0x1234_5678,
            },
        ),
        (b"KEEL\x02\x0a", Request::ConfigRead),
        (b"KEEL\x02\x0c", Request::Diagnostics),
        (b"KEEL\x02\x0d", Request::Persistence),
    ];
    for (packet, expected) in cases {
        assert_eq!(Request::parse(packet), Ok(*expected));
    }

    assert_eq!(
        Request::parse(b"KEEL\x02\x07\x78\x56\x34\x12\x02\x01"),
        Ok(Request::Trace(TraceRequest::Page {
            id: 0x1234_5678,
            offset: 0x0102
        }))
    );
    for packet in [
        b"NOPE\x02\x00".as_slice(),
        b"KEEL\x01\x00",
        b"KEEL\x02\x01",
        b"KEEL\x02\x07\0",
    ] {
        assert!(Request::parse(packet).is_err(), "accepted {packet:?}");
    }
}

#[test]
fn parser_rejects_unknown_modes_truncation_and_reserved_config_bytes() {
    let mut packet = [0; 56];
    packet[..7].copy_from_slice(b"KEEL\x02\x0b\x00");
    assert!(matches!(
        Request::parse(&packet),
        Ok(Request::ConfigWrite {
            mode: EquilibriumMode::Physical,
            ..
        })
    ));

    packet[6] = 1;
    assert!(matches!(
        Request::parse(&packet),
        Ok(Request::ConfigWrite {
            mode: EquilibriumMode::Integral,
            ..
        })
    ));
    packet[6] = 2;
    assert_eq!(Request::parse(&packet), Err(DecodeError::EquilibriumMode));

    packet[6] = 0;
    packet[7] = 1;
    assert_eq!(Request::parse(&packet), Err(DecodeError::Reserved));
    packet[7] = 0;
    packet[54] = 1;
    assert_eq!(Request::parse(&packet), Err(DecodeError::Reserved));

    assert_eq!(Request::parse(&packet[..55]), Err(DecodeError::Shape));
}

#[test]
fn every_wire_boolean_rejects_noncanonical_values() {
    let mut cases = [
        (StatusReply::default().to_wire_bytes(), 5),
        (ConfigReply::default().to_wire_bytes(), 6),
        (PersistenceReply::default().to_wire_bytes(), 6),
        (PersistenceReply::default().to_wire_bytes(), 12),
        (TimingReply::default().to_wire_bytes(), 6),
        (TraceSummaryReply::default().to_wire_bytes(), 6),
        (TraceTargetsReply::default().to_wire_bytes(), 6),
    ];
    for (bytes, index) in &mut cases {
        bytes[*index] = 2;
    }
    assert!(StatusReply::decode(&cases[0].0).is_none());
    assert!(ConfigReply::decode(&cases[1].0).is_none());
    assert!(PersistenceReply::decode(&cases[2].0).is_none());
    assert!(PersistenceReply::decode(&cases[3].0).is_none());
    assert!(TimingReply::decode(&cases[4].0).is_none());
    assert!(TraceSummaryReply::decode(&cases[5].0).is_none());
    assert!(TraceTargetsReply::decode(&cases[6].0).is_none());
}

impl Default for StatusReply {
    fn default() -> Self {
        Self {
            accepted: false,
            mode: 0,
            stage: 0,
            time_ticks: 0,
            count: 0,
            processed: 0,
            max_work_us: 0,
            adc0: 0.0,
            adc1: 0.0,
            pitch: 0.0,
            erpm: 0.0,
            iq: 0.0,
            issued: 0.0,
            volts: 0.0,
            predicted: 0.0,
            roll: 0.0,
            acquired_ticks: 0,
        }
    }
}

impl Default for ConfigReply {
    fn default() -> Self {
        Self {
            operation: 10,
            accepted: false,
            mode: 0,
            radius_m: 0.0,
            kt_nm_per_a: 0.0,
            mass_kg: 0.0,
            wheel_inertia_kg_m2: 0.0,
            posture_gain_deg_per_grade: 0.0,
            drive_a: 0.0,
            brake_a: 0.0,
            discharge_a: 0.0,
            charge_a: 0.0,
            min_v: 0.0,
            max_v: 0.0,
            pole_pairs: 0,
            reserved: [0; 10],
        }
    }
}

impl Default for PersistenceReply {
    fn default() -> Self {
        Self {
            accepted: false,
            status: 0,
            generation: 0,
            has_saved_generation: false,
            saved_generation: 0,
            reserved: [0; 47],
        }
    }
}

impl Default for TraceSummaryReply {
    fn default() -> Self {
        Self {
            stopped: false,
            stop: 0,
            id: 0,
            row_count: 0,
            offset: 0,
            rows: [0; 48],
        }
    }
}

impl Default for TraceTargetsReply {
    fn default() -> Self {
        Self {
            stopped: false,
            stop: 0,
            id: 0,
            row_count: 0,
            offset: 0,
            rows: [0; 48],
        }
    }
}
