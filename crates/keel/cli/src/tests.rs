use std::collections::VecDeque;
use std::io::{Read, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use keel_protocol::{
    ArmMode, ConfigReply, DiagnosticsReply, EquilibriumMode, PersistenceReply, Request,
    StatusReply, TimingReply, TraceRow, TraceSummaryReply, TraceTargetsReply,
};
use tempfile::tempdir;
use vescpkg_client::{
    BleSelector, DeviceTarget, PacketDecoder, VescClientFailure, VescSession, encode_packet,
};
use vescpkg_rs_units::SystemInstant;

use crate::cli::{CliEquilibriumMode, Command, ConfigArgs, parse_args};
use crate::commands::{KeelCliError, KeelExchange, execute_command};
use crate::protocol::{
    CHALLENGE_MAX_AGE_TICKS, ChallengeToken, Config, ConfigOpcode, EmptyRequest,
    PersistenceReadback, ProtocolDecodeError, ReplyKind, TimingStopCause, TransportError,
    config_persistence_readback, decode_arm_reply, decode_config, decode_config_persistence,
    decode_diagnostics, decode_status, decode_timing, empty_request, encode_arm_request,
    encode_config_write,
};
use crate::trace::{
    DecodedTraceRow, TraceSnapshot, TraceStopState, decode_trace_row,
    download_and_save_aligned_trace, download_and_save_trace, encode_page_request,
    encode_resume_request, encode_targets_request, validate_resume_ack,
};
use crate::transport::{SessionTransport, execute_on_session};

struct ScriptedExchange {
    requests: Vec<Vec<u8>>,
    replies: VecDeque<Result<Vec<u8>, TransportError>>,
}

impl ScriptedExchange {
    fn from_replies(replies: impl IntoIterator<Item = Result<Vec<u8>, TransportError>>) -> Self {
        Self {
            requests: Vec::new(),
            replies: replies.into_iter().collect(),
        }
    }
}

impl KeelExchange for ScriptedExchange {
    fn exchange(&mut self, request: &[u8]) -> Result<Vec<u8>, TransportError> {
        self.requests.push(request.to_vec());
        self.replies.pop_front().unwrap_or_else(|| {
            Err(TransportError::Custom(
                "unexpected request in scripted exchange".to_owned(),
            ))
        })
    }
}

fn sample_status_reply(accepted: bool, mode: u8, stage: u8, time_ticks: u32) -> [u8; 64] {
    StatusReply {
        accepted,
        mode,
        stage,
        time_ticks,
        count: 100,
        processed: 99,
        max_work_us: 250,
        adc0: 3.1,
        adc1: 3.2,
        pitch: -1.5,
        erpm: 420.0,
        iq: 2.5,
        issued: 1.75,
        volts: 58.4,
        predicted: 0.8,
        roll: 0.25,
        acquired_ticks: time_ticks.wrapping_sub(2),
    }
    .to_wire_bytes()
}

fn sample_diagnostics_reply() -> [u8; 64] {
    DiagnosticsReply {
        mode: 0,
        stage: 0,
        time_ticks: 102,
        speed: 1.25,
        equilibrium: 4.5,
        attitude: 0.75,
        pushback: 0.5,
        margin: 0.92,
        duty: 0.12,
        motor_c: 36.5,
        fet_c: 31.0,
        grade_x100: 3.5,
        reserved: [0; 16],
    }
    .to_wire_bytes()
}

fn sample_config() -> Config {
    Config::from_values(
        EquilibriumMode::Physical,
        [
            0.14, 0.62775, 80.3, 0.06, 0.0, 55.0, 35.0, 22.0, 6.0, 45.0, 66.0,
        ],
        15,
    )
}

fn sample_config_reply(op: u8, accepted: bool, config: Config) -> [u8; 64] {
    ConfigReply {
        operation: op,
        accepted,
        mode: config.eq_mode.wire_code(),
        radius_m: config.radius_m,
        kt_nm_per_a: config.kt,
        mass_kg: config.mass_kg,
        wheel_inertia_kg_m2: config.wheel_inertia,
        posture_gain_deg_per_grade: config.posture_gain,
        drive_a: config.drive_a,
        brake_a: config.brake_a,
        discharge_a: config.discharge_a,
        charge_a: config.charge_a,
        min_v: config.min_v,
        max_v: config.max_v,
        pole_pairs: config.pole_pairs,
        reserved: [0; 10],
    }
    .to_wire_bytes()
}

fn sample_persistence_reply(accepted: bool, status: u8) -> [u8; 64] {
    PersistenceReply {
        accepted,
        status,
        generation: 4,
        has_saved_generation: true,
        saved_generation: 3,
        reserved: [0; 47],
    }
    .to_wire_bytes()
}

fn trace_page_fixture(id: u32, row_count: u16, offset: u16, stopped: bool, stop: u8) -> [u8; 64] {
    let mut rows = [0; 48];
    for (slot, chunk) in rows.as_chunks_mut::<24>().0.iter_mut().enumerate() {
        let row = TraceRow {
            time_ticks: 1000 + u32::from(offset) * 20 + u32::try_from(slot).unwrap() * 20,
            period_us: 2000,
            command_age_ticks: if offset == 0 && slot == 0 {
                u16::MAX
            } else {
                12
            },
            pitch: -500, // -0.05 rad at 10_000 counts/rad
            rate: 1000,  // 1.0 rad/s at 1_000 counts/(rad/s)
            speed: -250, // -0.25 m/s at 1_000 counts/(m/s)
            erpm: 34,
            iq: -200,   // -1.0 A at 200 counts/A
            amps: 460,  // 2.3 A at 200 counts/A
            adc0: 3,    // 0.003 V at 1_000 counts/V
            adc1: 3200, // 3.200 V at 1_000 counts/V
        }
        .to_wire_bytes();
        chunk.copy_from_slice(&row);
    }
    TraceSummaryReply {
        stopped,
        stop,
        id,
        row_count,
        offset,
        rows,
    }
    .to_wire_bytes()
}

fn resume_ack(id: u32) -> [u8; 64] {
    let mut ack = [0; 64];
    ack[..6].copy_from_slice(b"KEEL\x02\x08");
    ack[8..12].copy_from_slice(&id.to_le_bytes());
    ack
}

#[test]
fn clap_parses_all_subcommands_and_flags() {
    let Command::Status(status) = parse_args([
        "vescpkg-keel",
        "status",
        "--device",
        "VESC BLE UART",
        "--json",
    ])
    .unwrap() else {
        panic!("expected status");
    };
    assert!(status.json);
    assert_eq!(
        status.device.clone().try_into_target(),
        Ok(DeviceTarget::Ble(BleSelector::Name(
            "VESC BLE UART".to_owned()
        )))
    );

    let Command::Status(status_addr) = parse_args([
        "vescpkg-keel",
        "status",
        "--device",
        "VESC BLE UART",
        "--address",
        "AA:BB:CC:DD:EE:FF",
    ])
    .unwrap() else {
        panic!("expected status with address");
    };
    assert_eq!(
        status_addr.device.clone().try_into_target(),
        Ok(DeviceTarget::Ble(BleSelector::NameAndAddress {
            name: "VESC BLE UART".to_owned(),
            address: "AA:BB:CC:DD:EE:FF".to_owned(),
        }))
    );

    let Command::Config(config) = parse_args([
        "vescpkg-keel",
        "config",
        "--mass-kg",
        "82.5",
        "--posture-gain",
        "-2.5",
        "--eq-mode",
        "integral",
        "--usb",
        "--json",
    ])
    .unwrap() else {
        panic!("expected config");
    };
    assert_eq!(config.mass_kg, Some(82.5));
    assert_eq!(config.posture_gain, Some(-2.5));
    assert_eq!(config.eq_mode, Some(CliEquilibriumMode::Integral));
    assert_eq!(
        config.device.clone().try_into_target(),
        Ok(DeviceTarget::Usb)
    );
    assert!(config.json);

    let Command::Trace(trace) = parse_args([
        "vescpkg-keel",
        "trace",
        "--output",
        "out.csv",
        "--resume",
        "--json",
    ])
    .unwrap() else {
        panic!("expected trace");
    };
    assert_eq!(trace.output.to_string_lossy(), "out.csv");
    assert!(trace.resume);
    assert!(trace.json);
    assert_eq!(
        trace.device.clone().try_into_target(),
        Ok(DeviceTarget::Auto)
    );

    let Command::Timing(timing) =
        parse_args(["vescpkg-keel", "timing", "--port", "/dev/ttyACM0", "--json"]).unwrap()
    else {
        panic!("expected timing");
    };
    assert_eq!(
        timing.device.clone().try_into_target(),
        Ok(DeviceTarget::SerialPort("/dev/ttyACM0".to_owned()))
    );
    assert!(timing.json);

    assert!(parse_args(["vescpkg-keel", "status", "--usb", "--device", "VESC"]).is_err());
    assert!(parse_args(["vescpkg-keel", "status", "--usb", "--port", "/dev/ttyACM0"]).is_err());
    assert!(
        parse_args([
            "vescpkg-keel",
            "status",
            "--port",
            "/dev/ttyACM0",
            "--address",
            "AA:BB"
        ])
        .is_err()
    );
}

#[test]
fn clap_parses_trace_rundown_offline_options() {
    let Command::TraceRundown(rundown) = parse_args([
        "vescpkg-keel",
        "trace-rundown",
        "trace.csv",
        "--motion",
        "motion.csv",
        "--json",
    ])
    .unwrap() else {
        panic!("expected trace rundown");
    };
    assert_eq!(rundown.input.to_string_lossy(), "trace.csv");
    assert_eq!(rundown.motion.unwrap().to_string_lossy(), "motion.csv");
    assert!(rundown.json);
}

#[test]
fn request_encoders_round_trip_through_keel_protocol() {
    assert_eq!(
        Request::parse(&empty_request(EmptyRequest::Status)),
        Ok(Request::Status)
    );
    assert_eq!(
        Request::parse(&empty_request(EmptyRequest::Stop)),
        Ok(Request::Stop)
    );
    assert_eq!(
        Request::parse(&empty_request(EmptyRequest::Timing)),
        Ok(Request::Timing)
    );
    assert_eq!(
        Request::parse(&empty_request(EmptyRequest::TraceSummary)),
        Ok(Request::Trace(keel_protocol::TraceRequest::Summary))
    );
    assert_eq!(
        Request::parse(&empty_request(EmptyRequest::ConfigRead)),
        Ok(Request::ConfigRead)
    );
    assert_eq!(
        Request::parse(&empty_request(EmptyRequest::Diagnostics)),
        Ok(Request::Diagnostics)
    );
    assert_eq!(
        Request::parse(&empty_request(EmptyRequest::Persistence)),
        Ok(Request::Persistence)
    );

    let page_req = encode_page_request(0x1234_5678, 14);
    assert_eq!(
        Request::parse(&page_req),
        Ok(Request::Trace(keel_protocol::TraceRequest::Page {
            id: 0x1234_5678,
            offset: 14,
        }))
    );

    let resume_req = encode_resume_request(0x1234_5678);
    assert_eq!(
        Request::parse(&resume_req),
        Ok(Request::Trace(keel_protocol::TraceRequest::Resume {
            id: 0x1234_5678,
        }))
    );

    let arm_req = encode_arm_request(ArmMode::Ride, ChallengeToken::from_ticks(0xdead_beef));
    assert_eq!(
        Request::parse(&arm_req),
        Ok(Request::Arm {
            mode: ArmMode::Ride,
            token: 0xdead_beef,
        })
    );

    let cfg_req = encode_config_write(sample_config()).unwrap();
    assert!(matches!(
        Request::parse(&cfg_req),
        Ok(Request::ConfigWrite {
            mode: keel_protocol::EquilibriumMode::Physical,
            ..
        })
    ));
}

#[test]
fn decoders_reject_malformed_lengths_nonfinite_values_invalid_bytes_and_wrong_ops() {
    // Malformed lengths.
    assert!(decode_status(&[0; 63]).is_err());
    assert!(decode_status(&[0; 65]).is_err());
    assert!(decode_diagnostics(&[0; 63]).is_err());
    assert!(decode_config(&[0; 63], ConfigOpcode::Read).is_err());
    assert!(decode_config_persistence(&[0; 63]).is_err());
    assert!(decode_timing(&[0; 63]).is_err());
    assert!(decode_trace_row(&[0; 23]).is_err());
    assert!(validate_resume_ack(&resume_ack(7)[..63], 7).is_err());

    // Wrong operation bytes.
    let cfg = sample_config();
    assert!(decode_config(&sample_config_reply(11, true, cfg), ConfigOpcode::Read).is_err());
    assert!(decode_config(&sample_config_reply(10, true, cfg), ConfigOpcode::Write).is_err());
    let mut timing_bytes = TimingReply::default().to_wire_bytes();
    timing_bytes[5] = 0;
    assert!(decode_timing(&timing_bytes).is_err());
    let mut diag_bytes = sample_diagnostics_reply();
    diag_bytes[5] = 0;
    assert!(decode_diagnostics(&diag_bytes).is_err());
    let mut persist_bytes = sample_persistence_reply(true, 0);
    persist_bytes[5] = 10;
    assert!(decode_config_persistence(&persist_bytes).is_err());
    let mut bad_ack = resume_ack(7);
    bad_ack[5] = 6;
    assert!(validate_resume_ack(&bad_ack, 7).is_err());

    // Invalid mode/stage/persistence/stop bytes and reserved bytes.
    assert!(decode_status(&sample_status_reply(true, 3, 0, 10)).is_err());
    assert!(decode_status(&sample_status_reply(true, 0, 13, 10)).is_err());

    assert!(decode_status(&sample_status_reply(true, 2, 13, 10)).is_ok());
    assert!(decode_status(&sample_status_reply(true, 2, 14, 10)).is_err());
    let mut braking = sample_diagnostics_reply();
    braking[6] = 2;
    braking[7] = 13;
    assert!(decode_diagnostics(&braking).is_ok());
    braking[7] = 14;
    assert!(decode_diagnostics(&braking).is_err());

    let mut bad_diag = sample_diagnostics_reply();
    bad_diag[48] = 1; // reserved byte
    assert!(decode_diagnostics(&bad_diag).is_err());

    let mut bad_cfg = sample_config_reply(10, true, cfg);
    bad_cfg[7] = 2; // invalid equilibrium mode
    assert!(decode_config(&bad_cfg, ConfigOpcode::Read).is_err());
    let mut bad_cfg_reserved = sample_config_reply(10, true, cfg);
    bad_cfg_reserved[54] = 1;
    assert!(decode_config(&bad_cfg_reserved, ConfigOpcode::Read).is_err());

    assert!(decode_config_persistence(&sample_persistence_reply(false, 0)).is_err());
    assert!(decode_config_persistence(&sample_persistence_reply(true, 6)).is_err());
    let mut bad_persist_saved = PersistenceReply {
        accepted: true,
        status: 0,
        generation: 1,
        has_saved_generation: false,
        saved_generation: 5,
        reserved: [0; 47],
    }
    .to_wire_bytes();
    assert!(decode_config_persistence(&bad_persist_saved).is_err());
    bad_persist_saved[13..17].copy_from_slice(&0_u32.to_le_bytes());
    bad_persist_saved[63] = 1;
    assert!(decode_config_persistence(&bad_persist_saved).is_err());

    let bad_timing = TimingReply {
        stop: 7,
        ..TimingReply::default()
    }
    .to_wire_bytes();
    assert!(decode_timing(&bad_timing).is_err());

    // Non-finite config/status/diagnostics values.
    let mut nan_cfg = cfg;
    nan_cfg.mass_kg = f32::NAN;
    assert!(decode_config(&sample_config_reply(10, true, nan_cfg), ConfigOpcode::Read).is_err());
    assert!(encode_config_write(nan_cfg).is_err());

    let mut inf_cfg = cfg;
    assert!(
        inf_cfg
            .apply_overrides(&ConfigArgs {
                radius_m: Some(f32::INFINITY),
                ..ConfigArgs::default()
            })
            .is_err()
    );

    let mut nan_status = sample_status_reply(true, 0, 0, 10);
    nan_status[24..28].copy_from_slice(&f32::NAN.to_le_bytes());
    assert!(decode_status(&nan_status).is_err());

    let mut inf_diag = sample_diagnostics_reply();
    inf_diag[12..16].copy_from_slice(&f32::NEG_INFINITY.to_le_bytes());
    assert!(decode_diagnostics(&inf_diag).is_err());
}

#[test]
fn challenge_tokens_reject_armed_rejected_and_stale_tokens() {
    let armed = decode_status(&sample_status_reply(true, 1, 2, 100)).unwrap();
    assert!(armed.challenge_token().is_err());

    let rejected_status = decode_status(&sample_status_reply(false, 0, 0, 100)).unwrap();
    assert!(rejected_status.challenge_token().is_err());

    let disarmed = decode_status(&sample_status_reply(true, 0, 0, u32::MAX - 10)).unwrap();
    let token = disarmed.challenge_token().unwrap();
    assert_eq!(token.ticks(), u32::MAX - 10);

    // Within 7_500 ticks across wraparound is valid.
    assert!(
        token
            .validate_fresh(SystemInstant::from_ticks(7_489))
            .is_ok()
    );
    // The first tick beyond the inclusive window is stale.
    assert!(
        token
            .validate_fresh(SystemInstant::from_ticks(7_490))
            .is_err()
    );
    assert!(
        ChallengeToken::from_ticks(100)
            .validate_fresh(SystemInstant::from_ticks(100 + CHALLENGE_MAX_AGE_TICKS + 1))
            .is_err()
    );

    // Rejected or mismatched mode arm replies are rejected.
    let rejected_arm = sample_status_reply(false, 0, 0, 200);
    assert!(decode_arm_reply(&rejected_arm, ArmMode::Ride).is_err());
    let wrong_mode_arm = sample_status_reply(true, 1, 1, 200);
    assert!(decode_arm_reply(&wrong_mode_arm, ArmMode::Ride).is_err());
    let valid_arm = sample_status_reply(true, 2, 1, 200);
    assert!(decode_arm_reply(&valid_arm, ArmMode::Ride).is_ok());
}

#[test]
fn trace_decoder_uses_firmware_pitch_scale_10000_and_validates_snapshot_before_resume() {
    // Direct row decoding check: pitch=-500 -> -0.05 rad (NOT -0.005).
    let raw = TraceRow {
        time_ticks: 42,
        period_us: 2000,
        command_age_ticks: u16::MAX,
        pitch: -500,
        rate: 1000,
        speed: -250,
        erpm: 34,
        iq: -200,
        amps: 460,
        adc0: 3,
        adc1: 3200,
    }
    .to_wire_bytes();
    let row = decode_trace_row(&raw).unwrap();
    assert!((row.dt_s.unwrap() - 0.002).abs() < 1e-7);
    assert_eq!(row.cmd_age_ticks, None);
    assert!((row.pitch_rad - (-0.05)).abs() < 1e-6);
    assert!((row.rate_rad_s - 1.0).abs() < 1e-6);
    assert!((row.speed_mps - (-0.25)).abs() < 1e-6);
    assert!((row.erpm - 34.0).abs() < 1e-6);
    assert!((row.iq_a - (-1.0)).abs() < 1e-6);
    assert!((row.cmd_a - 2.3).abs() < 1e-6);
    assert!((row.adc0_v.unwrap() - 0.003).abs() < 1e-6);
    assert!((row.adc1_v.unwrap() - 3.2).abs() < 1e-6);

    // Valid multi-page download + CSV + resume ACK matching snapshot ID 42.
    let dir = tempdir().unwrap();
    let csv_path = dir.path().join("trace.csv");
    let mut exchange = ScriptedExchange::from_replies([
        Ok(trace_page_fixture(42, 3, 0, false, 0).to_vec()),
        Ok(trace_page_fixture(42, 3, 2, false, 0).to_vec()),
        Ok(resume_ack(42).to_vec()),
    ]);
    let snapshot = download_and_save_trace(&mut exchange, &csv_path, true).unwrap();
    assert_eq!(snapshot.id, 42);
    assert_eq!(snapshot.count(), 3);
    assert_eq!(exchange.requests.len(), 3);
    assert_eq!(exchange.requests[0], b"KEEL\x02\x06");
    assert_eq!(exchange.requests[1], encode_page_request(42, 2));
    assert_eq!(exchange.requests[2], encode_resume_request(42));

    let csv = std::fs::read_to_string(&csv_path).unwrap();
    let lines: Vec<&str> = csv.lines().collect();
    assert_eq!(lines.len(), 5);
    assert_eq!(
        lines[0],
        "# snapshot_id=42 count=3 stop_stage=false stop_reason=0"
    );
    assert_eq!(
        lines[1],
        "time_ticks,dt_s,cmd_age_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a,adc0_v,adc1_v"
    );
    assert_eq!(
        lines[2],
        "1000,0.002000,,-0.050000,1.000000,-0.250000,34.000,-1.000,2.300,0.003,3.200"
    );
    assert_eq!(
        lines[4],
        "1040,0.002000,12,-0.050000,1.000000,-0.250000,34.000,-1.000,2.300,0.003,3.200"
    );
}

#[test]
fn trace_rejects_bad_summary_offset_page_mismatch_and_mismatched_resume_ack() {
    let dir = tempdir().unwrap();

    // Non-zero summary offset never pages or writes CSV or resumes.
    let bad_summary_path = dir.path().join("bad-summary.csv");
    let mut exchange =
        ScriptedExchange::from_replies([Ok(trace_page_fixture(42, 3, 2, false, 0).to_vec())]);
    assert!(download_and_save_trace(&mut exchange, &bad_summary_path, true).is_err());
    assert_eq!(exchange.requests.len(), 1);
    assert!(!bad_summary_path.exists());

    // Mixed snapshot ID / count / stop / offset on page 2 aborts before writing CSV or resuming.
    for bad_page in [
        trace_page_fixture(99, 3, 2, false, 0),
        trace_page_fixture(42, 4, 2, false, 0),
        trace_page_fixture(42, 3, 2, true, 0),
        trace_page_fixture(42, 3, 2, false, 8),
        trace_page_fixture(42, 3, 4, false, 0),
    ] {
        let out_path = dir.path().join("mixed.csv");
        let mut ex = ScriptedExchange::from_replies([
            Ok(trace_page_fixture(42, 3, 0, false, 0).to_vec()),
            Ok(bad_page.to_vec()),
        ]);
        assert!(download_and_save_trace(&mut ex, &out_path, true).is_err());
        assert_eq!(ex.requests.len(), 2);
        assert!(!out_path.exists());
    }

    // Mismatched resume ACK snapshot ID returns Err.
    let ack_mismatch_path = dir.path().join("ack-mismatch.csv");
    let mut ex = ScriptedExchange::from_replies([
        Ok(trace_page_fixture(42, 1, 0, false, 0).to_vec()),
        Ok(resume_ack(99).to_vec()),
    ]);
    assert!(download_and_save_trace(&mut ex, &ack_mismatch_path, true).is_err());
    assert_eq!(ex.requests.len(), 2);
}

#[test]
fn aligned_trace_fetches_target_pages_and_does_not_resume_after_target_failure() {
    let dir = tempdir().unwrap();
    let mut target_rows = [0; 48];
    target_rows[..2].copy_from_slice(&1250_i16.to_le_bytes());
    target_rows[2..4].copy_from_slice(&(-2500_i16).to_le_bytes());
    target_rows[4..6].copy_from_slice(&i16::MIN.to_le_bytes());
    let target_page = TraceTargetsReply {
        stopped: false,
        stop: 0,
        id: 42,
        row_count: 3,
        offset: 0,
        rows: target_rows,
    }
    .to_wire_bytes();
    let path = dir.path().join("aligned.csv");
    let mut exchange = ScriptedExchange::from_replies([
        Ok(trace_page_fixture(42, 3, 0, false, 0).to_vec()),
        Ok(trace_page_fixture(42, 3, 2, false, 0).to_vec()),
        Ok(target_page.to_vec()),
        Ok(resume_ack(42).to_vec()),
    ]);
    download_and_save_aligned_trace(&mut exchange, &path, true).unwrap();
    assert_eq!(exchange.requests[2], encode_targets_request(42, 0));
    assert_eq!(exchange.requests[3], encode_resume_request(42));
    let csv = std::fs::read_to_string(&path).unwrap();
    assert!(csv.contains("elapsed_s,cmd_time_s,target_pitch_rad"));
    assert!(csv.lines().any(|line| line.ends_with(",0.125000,,")));
    assert!(csv.lines().any(|line| line.ends_with(",-0.250000,,")));
    assert!(csv.lines().any(|line| line.ends_with(",,,")));

    let preserve_path = dir.path().join("preserve.csv");
    std::fs::write(&preserve_path, "keep me").unwrap();
    let mut failed = ScriptedExchange::from_replies([
        Ok(trace_page_fixture(42, 1, 0, false, 0).to_vec()),
        Err(TransportError::Custom("target page timeout".to_owned())),
    ]);
    assert!(download_and_save_aligned_trace(&mut failed, &preserve_path, true).is_err());
    assert_eq!(failed.requests.len(), 2);
    assert_eq!(std::fs::read_to_string(&preserve_path).unwrap(), "keep me");

    let mut stale = ScriptedExchange::from_replies([Ok(TraceTargetsReply {
        id: 99,
        ..TraceTargetsReply::decode(&target_page).unwrap()
    }
    .to_wire_bytes()
    .to_vec())]);
    let dummy_row = DecodedTraceRow {
        time_ticks: 0,
        dt_s: None,
        cmd_age_ticks: None,
        pitch_rad: 0.0,
        rate_rad_s: 0.0,
        speed_mps: 0.0,
        erpm: 0.0,
        iq_a: 0.0,
        cmd_a: 0.0,
        action: None,
        elapsed_s: None,
        cmd_time_s: None,
        adc0_v: None,
        adc1_v: None,
    };
    let snapshot = TraceSnapshot {
        id: 42,
        stop: TraceStopState::Running,
        rows: vec![dummy_row; 3],
    };
    assert!(crate::trace::download_targets(&mut stale, &snapshot).is_err());
    assert_eq!(stale.requests.len(), 1);
}

#[test]
fn aligned_target_download_pages_at_offset_24() {
    let template = TraceTargetsReply {
        stopped: false,
        stop: 0,
        id: 42,
        row_count: 25,
        offset: 0,
        rows: [0; 48],
    };
    let target_page0 = template.to_wire_bytes();
    let target_page24 = TraceTargetsReply {
        offset: 24,
        ..template
    }
    .to_wire_bytes();
    let mut exchange =
        ScriptedExchange::from_replies([Ok(target_page0.to_vec()), Ok(target_page24.to_vec())]);
    let dummy_row = DecodedTraceRow {
        time_ticks: 0,
        dt_s: None,
        cmd_age_ticks: None,
        pitch_rad: 0.0,
        rate_rad_s: 0.0,
        speed_mps: 0.0,
        erpm: 0.0,
        iq_a: 0.0,
        cmd_a: 0.0,
        action: None,
        elapsed_s: None,
        cmd_time_s: None,
        adc0_v: None,
        adc1_v: None,
    };
    let snapshot = TraceSnapshot {
        id: 42,
        stop: TraceStopState::Running,
        rows: vec![dummy_row; 25],
    };

    assert_eq!(
        crate::trace::download_targets(&mut exchange, &snapshot)
            .unwrap()
            .len(),
        25
    );
    assert_eq!(exchange.requests[1], encode_targets_request(42, 24));
}

#[test]
fn aligned_trace_decodes_brake_and_park_markers_separately_from_drive() {
    let dir = tempdir().unwrap();
    let path = dir.path().join("post-contact.csv");
    let mut braking_page = trace_page_fixture(42, 3, 0, true, 8);
    let mut parked_page = trace_page_fixture(42, 3, 2, true, 8);
    // `amps` is the signed drive command at byte 18 of each 24-byte wire row.
    braking_page[34..36].copy_from_slice(&0_i16.to_le_bytes());
    braking_page[58..60].copy_from_slice(&0_i16.to_le_bytes());
    parked_page[34..36].copy_from_slice(&0_i16.to_le_bytes());
    let mut target_rows = [0; 48];
    target_rows[..2].copy_from_slice(&1000_i16.to_le_bytes());
    target_rows[2..4].copy_from_slice(&keel_protocol::TRACE_BRAKE_6A.to_le_bytes());
    target_rows[4..6].copy_from_slice(&keel_protocol::TRACE_PARK_ZERO_DUTY.to_le_bytes());
    let target_page = TraceTargetsReply {
        stopped: true,
        stop: 8,
        id: 42,
        row_count: 3,
        offset: 0,
        rows: target_rows,
    }
    .to_wire_bytes();
    let mut exchange = ScriptedExchange::from_replies([
        Ok(braking_page.to_vec()),
        Ok(parked_page.to_vec()),
        Ok(target_page.to_vec()),
        Ok(resume_ack(42).to_vec()),
    ]);
    download_and_save_aligned_trace(&mut exchange, &path, true).unwrap();

    let csv = std::fs::read_to_string(path).unwrap();
    let rows = csv.lines().skip(2).collect::<Vec<_>>();
    assert!(rows[0].ends_with(",0.100000,,"));
    assert!(rows[1].ends_with(",,6.000,"));
    assert!(rows[2].ends_with(",,,true"));
    assert!(
        rows[1..]
            .iter()
            .all(|row| row.contains(",-1.000,0.000,0.003,3.200,"))
    );
    assert!(!csv.contains("-3.2767"));
}

#[test]
fn command_status_and_config_execute_in_human_and_json_modes() {
    let mut ex = ScriptedExchange::from_replies([
        Ok(sample_status_reply(true, 0, 0, 100).to_vec()),
        Ok(sample_diagnostics_reply().to_vec()),
    ]);
    let mut stdout = Vec::new();
    let mut stderr = Vec::new();
    let cmd = parse_args(["vescpkg-keel", "status", "--json"]).unwrap();
    execute_command(&cmd, &mut ex, &mut stdout, &mut stderr).unwrap();
    let status_json: serde_json::Value = serde_json::from_slice(&stdout).unwrap();
    assert_eq!(status_json["accepted"], true);
    assert_eq!(status_json["mode"], 0);
    assert_eq!(status_json["battery_v"], serde_json::json!(58.4_f32));
    assert_eq!(status_json["equilibrium_a"], serde_json::json!(4.5));

    let initial = sample_config();
    let mut updated = initial;
    updated.mass_kg = 84.0;
    updated.eq_mode = EquilibriumMode::Integral;
    let mut ex = ScriptedExchange::from_replies([
        Ok(sample_config_reply(10, true, initial).to_vec()),
        Ok(sample_config_reply(11, true, updated).to_vec()),
        Ok(sample_config_reply(10, true, updated).to_vec()),
        Ok(sample_persistence_reply(true, 3).to_vec()),
    ]);
    let mut stdout = Vec::new();
    let cmd = parse_args([
        "vescpkg-keel",
        "config",
        "--mass-kg",
        "84.0",
        "--eq-mode",
        "integral",
        "--json",
    ])
    .unwrap();
    execute_command(&cmd, &mut ex, &mut stdout, &mut stderr).unwrap();
    assert_eq!(ex.requests.len(), 4);
    let cfg_json: serde_json::Value = serde_json::from_slice(&stdout).unwrap();
    assert_eq!(cfg_json["eq_mode"], 1);
    assert_eq!(cfg_json["eq_mode_name"], "integral");
    assert_eq!(cfg_json["mass_kg"], serde_json::json!(84.0));
    assert_eq!(cfg_json["persistence"]["status"], "writing-with-pending");
    assert_eq!(cfg_json["persistence"]["generation"], 4);
    assert_eq!(cfg_json["persistence"]["saved_generation"], 3);

    let mut ex_bad_persist = ScriptedExchange::from_replies([
        Ok(sample_config_reply(10, true, initial).to_vec()),
        Ok(sample_persistence_reply(true, 9).to_vec()),
    ]);
    let cmd_read = parse_args(["vescpkg-keel", "config"]).unwrap();
    assert!(execute_command(&cmd_read, &mut ex_bad_persist, &mut stdout, &mut stderr).is_err());

    assert_eq!(
        config_persistence_readback(Err(TransportError::Custom("unsupported".to_owned()))),
        PersistenceReadback::Unavailable
    );
}

#[test]
fn command_timing_and_trace_execute_in_human_and_json_modes() {
    let timing_reply = TimingReply {
        armed: true,
        stop: TimingStopCause::Superseded.wire_code(),
        count: 55,
        max_callback_gap_ticks: 24,
        max_period_error_us: 120,
        period_errors: 1,
        max_wait_ticks: 5,
        max_age_ticks: 9,
        late: 0,
        skipped: 0,
        superseded: 1,
        max_worker_gap_ticks: 22,
        worker_gaps: 0,
        callback_gaps: 0,
        min_callback_gap_ticks: 19,
        max_sensor_period_us: 2010,
    }
    .to_wire_bytes();

    let mut ex = ScriptedExchange::from_replies([Ok(timing_reply.to_vec())]);
    let mut stdout = Vec::new();
    let mut stderr = Vec::new();
    let cmd = parse_args(["vescpkg-keel", "timing", "--json"]).unwrap();
    execute_command(&cmd, &mut ex, &mut stdout, &mut stderr).unwrap();
    let timing_json: serde_json::Value = serde_json::from_slice(&stdout).unwrap();
    assert_eq!(timing_json["armed"], true);
    assert_eq!(timing_json["stop"], 4);
    assert_eq!(timing_json["stop_name"], "superseded");
    assert_eq!(timing_json["count"], 55);
    assert_eq!(timing_json["max_sensor_period_us"], 2010);

    let mut ex = ScriptedExchange::from_replies([Ok(timing_reply.to_vec())]);
    let mut stdout = Vec::new();
    let cmd = parse_args(["vescpkg-keel", "timing"]).unwrap();
    execute_command(&cmd, &mut ex, &mut stdout, &mut stderr).unwrap();
    let timing_text = String::from_utf8(stdout).unwrap();
    assert!(timing_text.contains("armed=true stop=4 (superseded) count=55"));
    assert!(timing_text.contains("callback_gap_ticks=19..24"));

    let dir = tempdir().unwrap();
    let out_csv = dir.path().join("cmd-trace.csv");
    let mut ex = ScriptedExchange::from_replies([
        Ok(trace_page_fixture(7, 1, 0, true, keel_protocol::StopReason::Duty.id()).to_vec()),
        Ok(resume_ack(7).to_vec()),
    ]);
    let mut stdout = Vec::new();
    let mut stderr = Vec::new();
    let cmd = parse_args([
        "vescpkg-keel",
        "trace",
        "--output",
        out_csv.to_str().unwrap(),
        "--resume",
        "--json",
    ])
    .unwrap();
    execute_command(&cmd, &mut ex, &mut stdout, &mut stderr).unwrap();
    let trace_json: serde_json::Value = serde_json::from_slice(&stdout).unwrap();
    assert_eq!(trace_json["snapshot_id"], 7);
    assert_eq!(trace_json["count"], 1);
    assert_eq!(trace_json["stop_stage"], true);
    assert_eq!(
        trace_json["stop_reason"],
        keel_protocol::StopReason::Duty.id()
    );
    assert_eq!(trace_json["stop_name"], "duty");
    assert_eq!(trace_json["resumed"], true);
    assert!(out_csv.is_file());
    let csv = std::fs::read_to_string(out_csv).unwrap();
    assert!(csv.contains("stop_reason=43"));

    let human_csv = dir.path().join("cmd-trace-human.csv");
    let mut ex = ScriptedExchange::from_replies([Ok(trace_page_fixture(
        9,
        1,
        0,
        true,
        keel_protocol::StopReason::Duty.id(),
    )
    .to_vec())]);
    let mut stdout = Vec::new();
    let mut stderr = Vec::new();
    let cmd = parse_args([
        "vescpkg-keel",
        "trace",
        "--output",
        human_csv.to_str().unwrap(),
    ])
    .unwrap();
    execute_command(&cmd, &mut ex, &mut stdout, &mut stderr).unwrap();
    let human = String::from_utf8(stderr).unwrap();
    assert!(human.contains("stop_reason=43 stop_name=duty"));
}

#[test]
fn config_write_rejects_unaccepted_write_mismatched_readback_and_stale_challenges() {
    let initial = sample_config();
    let mut updated = initial;
    updated.mass_kg = 84.0;
    let mut stdout = Vec::new();
    let mut stderr = Vec::new();

    // 1. Pre-write disarmed status issues a challenge token, then a config write
    // invalidates it (firmware rejects any subsequent arm with that stale challenge).
    let pre_write_status = decode_status(&sample_status_reply(true, 0, 0, u32::MAX - 20)).unwrap();
    let pre_write_token = pre_write_status.challenge_token().unwrap();
    let _arm_req = encode_arm_request(ArmMode::Ride, pre_write_token);

    let mut ex_write = ScriptedExchange::from_replies([
        Ok(sample_config_reply(10, true, initial).to_vec()),
        Ok(sample_config_reply(11, true, updated).to_vec()),
        Ok(sample_config_reply(10, true, updated).to_vec()),
        Ok(sample_persistence_reply(true, 1).to_vec()),
    ]);
    let cmd_write = parse_args(["vescpkg-keel", "config", "--mass-kg", "84.0"]).unwrap();
    execute_command(&cmd_write, &mut ex_write, &mut stdout, &mut stderr).unwrap();

    // Stale pre-write challenge (both post-write invalidation reply and tick expiry) is rejected.
    assert!(
        pre_write_token
            .validate_fresh(SystemInstant::from_ticks(7_481))
            .is_err()
    );
    let post_write_arm_reject = sample_status_reply(false, 0, 0, 10);
    assert!(decode_arm_reply(&post_write_arm_reject, ArmMode::Ride).is_err());

    // 2. Rejected config write (`accepted = false`, e.g. armed/stale state) aborts
    // before RAM readback (`op 10`) or persistence (`op 13`).
    let mut ex_rejected_write = ScriptedExchange::from_replies([
        Ok(sample_config_reply(10, true, initial).to_vec()),
        Ok(sample_config_reply(11, false, initial).to_vec()),
    ]);
    let err = execute_command(&cmd_write, &mut ex_rejected_write, &mut stdout, &mut stderr)
        .expect_err("rejected config write must fail");
    assert!(matches!(err, KeelCliError::ConfigWriteMismatch), "{err}");
    assert!(err.to_string().contains("mismatch"), "{err}");
    assert_eq!(ex_rejected_write.requests.len(), 2);

    // 3. RAM readback returning stale/unapplied values or `accepted = false` also fails.
    let mut ex_stale_readback = ScriptedExchange::from_replies([
        Ok(sample_config_reply(10, true, initial).to_vec()),
        Ok(sample_config_reply(11, true, updated).to_vec()),
        Ok(sample_config_reply(10, true, initial).to_vec()),
    ]);
    let err = execute_command(&cmd_write, &mut ex_stale_readback, &mut stdout, &mut stderr)
        .expect_err("stale RAM readback must fail");
    assert!(matches!(err, KeelCliError::ConfigReadbackMismatch), "{err}");
    assert!(err.to_string().contains("RAM readback"), "{err}");
    assert_eq!(ex_stale_readback.requests.len(), 3);
}

fn make_trace_page(
    id: u32,
    row_count: u16,
    offset: u16,
    stop: u8,
    r0: TraceRow,
    r1: TraceRow,
) -> [u8; 64] {
    let mut rows = [0; 48];
    rows[..24].copy_from_slice(&r0.to_wire_bytes());
    rows[24..48].copy_from_slice(&r1.to_wire_bytes());
    TraceSummaryReply {
        stopped: stop != 0,
        stop,
        id,
        row_count,
        offset,
        rows,
    }
    .to_wire_bytes()
}

fn wrapped_trace_rows() -> [TraceRow; 4] {
    [
        TraceRow {
            time_ticks: u32::MAX - 25,
            period_us: 2000,
            command_age_ticks: u16::MAX,
            pitch: -1234,
            rate: 567,
            speed: 2345,
            erpm: -890,
            iq: -400,
            amps: 300,
            adc0: 1500,
            adc1: 2750,
        },
        TraceRow {
            time_ticks: u32::MAX - 5,
            period_us: 2010,
            command_age_ticks: 12,
            pitch: 2500,
            rate: -1500,
            speed: -125,
            erpm: 120,
            iq: 500,
            amps: -250,
            adc0: 3100,
            adc1: 45,
        },
        TraceRow {
            time_ticks: 15,
            period_us: 1995,
            command_age_ticks: u16::MAX,
            pitch: 0,
            rate: 0,
            speed: 0,
            erpm: 0,
            iq: 0,
            amps: 0,
            adc0: 3250,
            adc1: 3250,
        },
        TraceRow {
            time_ticks: 35,
            period_us: 2005,
            command_age_ticks: 4,
            pitch: 4321,
            rate: -250,
            speed: 1000,
            erpm: 450,
            iq: 150,
            amps: 200,
            adc0: 3300,
            adc1: 3299,
        },
    ]
}

#[test]
fn trace_capture_across_clock_wrap_and_dropped_sample_gaps_preserves_order_and_scales() {
    let [row0, row1, row2, row3] = wrapped_trace_rows();
    let dir = tempdir().unwrap();
    let csv_path = dir.path().join("wrapped-trace.csv");
    let mut exchange = ScriptedExchange::from_replies([
        Ok(make_trace_page(91, 4, 0, 3, row0, row1).to_vec()),
        Ok(make_trace_page(91, 4, 2, 3, row2, row3).to_vec()),
        Ok(resume_ack(91).to_vec()),
    ]);

    let snapshot = download_and_save_trace(&mut exchange, &csv_path, true).unwrap();
    assert_eq!(snapshot.id, 91);
    assert_eq!(snapshot.count(), 4);
    assert!(snapshot.stop.is_stopped());
    assert_eq!(snapshot.stop.wire_code(), 3);
    assert_eq!(
        snapshot
            .rows
            .iter()
            .map(|r| (r.time_ticks, r.cmd_age_ticks))
            .collect::<Vec<_>>(),
        vec![
            (u32::MAX - 25, None),
            (u32::MAX - 5, Some(12)),
            (15, None),
            (35, Some(4)),
        ]
    );

    assert!((snapshot.rows[0].dt_s.unwrap() - 0.002).abs() < 1e-7);
    assert!((snapshot.rows[0].pitch_rad - (-0.1234)).abs() < 1e-6);
    assert!((snapshot.rows[0].rate_rad_s - 0.567).abs() < 1e-6);
    assert!((snapshot.rows[0].speed_mps - 2.345).abs() < 1e-6);
    assert!((snapshot.rows[0].erpm - (-890.0)).abs() < 1e-6);
    assert!((snapshot.rows[0].iq_a - (-2.0)).abs() < 1e-6);
    assert!((snapshot.rows[0].cmd_a - 1.5).abs() < 1e-6);
    assert!((snapshot.rows[0].adc0_v.unwrap() - 1.5).abs() < 1e-6);
    assert!((snapshot.rows[0].adc1_v.unwrap() - 2.75).abs() < 1e-6);

    assert!((snapshot.rows[3].dt_s.unwrap() - 0.002_005).abs() < 1e-7);
    assert!((snapshot.rows[3].pitch_rad - 0.4321).abs() < 1e-6);
    assert!((snapshot.rows[3].rate_rad_s - (-0.25)).abs() < 1e-6);
    assert!((snapshot.rows[3].speed_mps - 1.0).abs() < 1e-6);
    assert!((snapshot.rows[3].erpm - 450.0).abs() < 1e-6);
    assert!((snapshot.rows[3].iq_a - 0.75).abs() < 1e-6);
    assert!((snapshot.rows[3].cmd_a - 1.0).abs() < 1e-6);
    assert!((snapshot.rows[3].adc0_v.unwrap() - 3.3).abs() < 1e-6);
    assert!((snapshot.rows[3].adc1_v.unwrap() - 3.299).abs() < 1e-6);

    let csv = std::fs::read_to_string(&csv_path).unwrap();
    let csv_snapshot = keel_trace::read_trace_csv(&csv).unwrap();
    assert_eq!(
        csv_snapshot, snapshot,
        "shared CSV decoder preserves wire rows"
    );
    let lines: Vec<&str> = csv.lines().collect();
    assert_eq!(lines.len(), 6);
    assert_eq!(
        lines[0],
        "# snapshot_id=91 count=4 stop_stage=true stop_reason=3"
    );
    assert_eq!(
        lines[2],
        format!(
            "{},0.002000,,-0.123400,0.567000,2.345000,-890.000,-2.000,1.500,1.500,2.750",
            u32::MAX - 25
        )
    );
    assert_eq!(
        lines[3],
        format!(
            "{},0.002010,12,0.250000,-1.500000,-0.125000,120.000,2.500,-1.250,3.100,0.045",
            u32::MAX - 5
        )
    );
    assert_eq!(
        lines[4],
        "15,0.001995,,0.000000,0.000000,0.000000,0.000,0.000,0.000,3.250,3.250"
    );
    assert_eq!(
        lines[5],
        "35,0.002005,4,0.432100,-0.250000,1.000000,450.000,0.750,1.000,3.300,3.299"
    );
}

const COMM_PRINT: u8 = 8;
const COMM_CUSTOM_APP_DATA: u8 = 36;

struct ChannelReader {
    rx: mpsc::Receiver<Vec<u8>>,
    pending: Vec<u8>,
    offset: usize,
    timeout: Duration,
}

impl ChannelReader {
    fn new(rx: mpsc::Receiver<Vec<u8>>, timeout: Duration) -> Self {
        Self {
            rx,
            pending: Vec::new(),
            offset: 0,
            timeout,
        }
    }
}

impl Read for ChannelReader {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        if self.offset < self.pending.len() {
            let count = buf.len().min(self.pending.len() - self.offset);
            buf[..count].copy_from_slice(&self.pending[self.offset..self.offset + count]);
            self.offset += count;
            if self.offset == self.pending.len() {
                self.pending.clear();
                self.offset = 0;
            }
            return Ok(count);
        }
        match self.rx.recv_timeout(self.timeout) {
            Ok(chunk) if chunk.is_empty() => Ok(0),
            Ok(chunk) => {
                let count = buf.len().min(chunk.len());
                buf[..count].copy_from_slice(&chunk[..count]);
                if count < chunk.len() {
                    self.pending = chunk[count..].to_vec();
                    self.offset = 0;
                }
                Ok(count)
            }
            Err(mpsc::RecvTimeoutError::Timeout) => Err(std::io::Error::new(
                std::io::ErrorKind::TimedOut,
                "read timed out",
            )),
            Err(mpsc::RecvTimeoutError::Disconnected) => Ok(0),
        }
    }
}

struct ChannelWriter {
    tx: mpsc::Sender<Vec<u8>>,
}

impl Write for ChannelWriter {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.tx
            .send(buf.to_vec())
            .map_err(|_| std::io::Error::new(std::io::ErrorKind::BrokenPipe, "closed"))?;
        Ok(buf.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

fn app_data_packet(payload: &[u8]) -> Vec<u8> {
    let mut frame = Vec::with_capacity(1 + payload.len());
    frame.push(COMM_CUSTOM_APP_DATA);
    frame.extend_from_slice(payload);
    encode_packet(&frame).expect("encode app-data packet")
}

fn spawn_stream_session<F>(
    timeout: Duration,
    handler: F,
) -> (SessionTransport, thread::JoinHandle<()>)
where
    F: FnOnce(mpsc::Receiver<Vec<u8>>, mpsc::Sender<Vec<u8>>) + Send + 'static,
{
    let (host_to_dev_tx, host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();
    let device = thread::spawn(move || handler(host_to_dev_rx, dev_to_host_tx));
    let session = VescSession::from_stream(
        Box::new(ChannelReader::new(
            dev_to_host_rx,
            Duration::from_millis(10),
        )),
        Box::new(ChannelWriter { tx: host_to_dev_tx }),
    );
    (SessionTransport::with_timeout(session, timeout), device)
}

#[test]
fn session_transport_routes_keel_commands_and_queues_unrelated_frames() {
    let dir = tempdir().unwrap();
    let out_csv = dir.path().join("live-trace.csv");

    let (mut transport, device) = spawn_stream_session(Duration::from_secs(2), |rx, tx| {
        let mut decoder = PacketDecoder::default();
        while let Ok(bytes) = rx.recv() {
            for packet in decoder.push(&bytes).expect("host wire packet") {
                if packet.first().copied() != Some(COMM_CUSTOM_APP_DATA) {
                    continue;
                }
                let keel_req = &packet[1..];
                match Request::parse(keel_req).expect("valid keel request") {
                    Request::Trace(keel_protocol::TraceRequest::Summary) => {
                        let mut batch = encode_packet(&[COMM_PRINT, b'b', b'o', b'o', b't'])
                            .expect("encode print");
                        batch.extend_from_slice(&app_data_packet(b"PKG\x01unrelated"));
                        batch.extend_from_slice(&app_data_packet(&trace_page_fixture(
                            55, 3, 0, false, 0,
                        )));
                        batch.extend_from_slice(
                            &encode_packet(&[COMM_PRINT, b't', b'a', b'i', b'l']).expect("print"),
                        );
                        tx.send(batch).expect("send trace summary batch");
                    }
                    Request::Trace(keel_protocol::TraceRequest::Page { id: 55, offset: 2 }) => {
                        tx.send(app_data_packet(&trace_page_fixture(55, 3, 2, false, 0)))
                            .expect("send page 2");
                    }
                    Request::Trace(keel_protocol::TraceRequest::Resume { id: 55 }) => {
                        tx.send(app_data_packet(&resume_ack(55)))
                            .expect("send resume ack");
                    }
                    other => panic!("unexpected request: {other:?}"),
                }
            }
        }
    });

    let cmd = parse_args([
        "vescpkg-keel",
        "trace",
        "--output",
        out_csv.to_str().unwrap(),
        "--resume",
        "--json",
    ])
    .unwrap();
    let mut stdout = Vec::new();
    let mut stderr = Vec::new();
    execute_command(&cmd, &mut transport, &mut stdout, &mut stderr).unwrap();

    let summary: serde_json::Value = serde_json::from_slice(&stdout).unwrap();
    assert_eq!(summary["snapshot_id"], 55);
    assert_eq!(summary["count"], 3);
    assert_eq!(summary["resumed"], true);
    assert!(out_csv.is_file());

    // Unrelated frames arrived during the first exchange remain queued cleanly.
    assert_eq!(
        transport
            .session_mut()
            .receive_unsolicited_packet(Duration::ZERO)
            .unwrap(),
        Some(vec![COMM_PRINT, b'b', b'o', b'o', b't'])
    );
    assert_eq!(
        transport
            .session_mut()
            .receive_unsolicited_packet(Duration::ZERO)
            .unwrap(),
        Some(vec![
            COMM_CUSTOM_APP_DATA,
            b'P',
            b'K',
            b'G',
            0x01,
            b'u',
            b'n',
            b'r',
            b'e',
            b'l',
            b'a',
            b't',
            b'e',
            b'd',
        ])
    );
    assert_eq!(
        transport
            .session_mut()
            .receive_unsolicited_packet(Duration::ZERO)
            .unwrap(),
        Some(vec![COMM_PRINT, b't', b'a', b'i', b'l'])
    );
    assert_eq!(
        transport
            .session_mut()
            .receive_unsolicited_packet(Duration::ZERO)
            .unwrap(),
        None
    );

    transport.disconnect().unwrap();
    device.join().unwrap();
}

#[test]
fn session_transport_rejects_malformed_and_wrong_keel_replies_immediately() {
    let (mut transport, device) = spawn_stream_session(Duration::from_secs(5), |rx, tx| {
        let mut decoder = PacketDecoder::default();
        while let Ok(bytes) = rx.recv() {
            for packet in decoder.push(&bytes).expect("host wire packet") {
                if packet.first().copied() != Some(COMM_CUSTOM_APP_DATA) {
                    continue;
                }
                match Request::parse(&packet[1..]).expect("valid keel request") {
                    Request::Status => {
                        let mut batch = app_data_packet(&sample_diagnostics_reply());
                        batch.extend_from_slice(
                            &encode_packet(&[COMM_PRINT, b'a', b'f', b't', b'e', b'r'])
                                .expect("print"),
                        );
                        let _ = tx.send(batch);
                    }
                    Request::Timing => {
                        let _ = tx.send(app_data_packet(b"KEEL\x02\x05bad"));
                    }
                    Request::Trace(keel_protocol::TraceRequest::Page { id: 7, offset: 2 }) => {
                        let _ = tx.send(app_data_packet(&trace_page_fixture(7, 4, 4, false, 0)));
                    }
                    other => panic!("unexpected request: {other:?}"),
                }
            }
        }
    });

    // 1. Wrong KEEL\x02 opcode (diagnostics instead of status) stops before timeout and is not queued.
    let started = Instant::now();
    let err = transport
        .exchange(&empty_request(EmptyRequest::Status))
        .expect_err("wrong KEEL opcode must be rejected immediately");
    assert!(started.elapsed() < Duration::from_millis(500));
    assert!(matches!(err, TransportError::ReplyRejected(_)), "{err}");
    assert!(err.to_string().contains("rejected"), "{err}");
    assert_eq!(
        transport
            .session_mut()
            .receive_unsolicited_packet(Duration::ZERO)
            .unwrap(),
        Some(vec![COMM_PRINT, b'a', b'f', b't', b'e', b'r'])
    );
    assert_eq!(
        transport
            .session_mut()
            .receive_unsolicited_packet(Duration::ZERO)
            .unwrap(),
        None
    );

    // 2. Truncated KEEL\x02 frame stops immediately.
    let started = Instant::now();
    let err = transport
        .exchange(&empty_request(EmptyRequest::Timing))
        .expect_err("truncated KEEL frame must be rejected immediately");
    assert!(started.elapsed() < Duration::from_millis(500));
    assert!(matches!(err, TransportError::ReplyRejected(_)), "{err}");
    assert!(err.to_string().contains("rejected"), "{err}");

    // 3. Out-of-order trace page offset stops immediately.
    let started = Instant::now();
    let err = transport
        .exchange(&encode_page_request(7, 2))
        .expect_err("mismatched trace page offset must be rejected immediately");
    assert!(started.elapsed() < Duration::from_millis(500));
    assert!(matches!(err, TransportError::ReplyRejected(_)), "{err}");
    assert!(err.to_string().contains("rejected"), "{err}");

    transport.disconnect().unwrap();
    device.join().unwrap();
}

#[test]
fn session_transport_unrelated_traffic_does_not_extend_deadline() {
    let stop = Arc::new((Mutex::new(false), Condvar::new()));
    let flood_exhausted = Arc::new(AtomicBool::new(false));
    let device_stop = Arc::clone(&stop);
    let device_exhausted = Arc::clone(&flood_exhausted);

    let (mut transport, device) =
        spawn_stream_session(Duration::from_millis(100), move |rx, tx| {
            let mut decoder = PacketDecoder::default();
            while let Ok(bytes) = rx.recv() {
                for packet in decoder.push(&bytes).expect("host wire packet") {
                    if packet.first().copied() == Some(COMM_CUSTOM_APP_DATA) {
                        for index in 0_u16..500 {
                            let tag = u8::try_from(index & 0xff).expect("masked byte");
                            if tx.send(app_data_packet(&[b'N', b'O', b'P', tag])).is_err() {
                                return;
                            }
                            let (lock, cvar) = &*device_stop;
                            let guard = lock.lock().expect("stop mutex");
                            if *guard {
                                return;
                            }
                            let (guard, _) = cvar
                                .wait_timeout(guard, Duration::from_millis(10))
                                .expect("stop condvar");
                            if *guard {
                                return;
                            }
                        }
                        device_exhausted.store(true, Ordering::Release);
                    }
                }
            }
        });

    let err = transport
        .exchange(&empty_request(EmptyRequest::Status))
        .expect_err("unrelated app-data flood must time out");
    let exhausted_before_timeout = flood_exhausted.load(Ordering::Acquire);
    {
        let (lock, cvar) = &*stop;
        *lock.lock().expect("stop mutex") = true;
        cvar.notify_all();
    }
    assert!(
        matches!(err, TransportError::Client(ref client) if client.step() == VescClientFailure::ReplyTimeout),
        "{err}"
    );
    assert!(err.to_string().contains("ReplyTimeout"), "{err}");
    assert!(
        !exhausted_before_timeout,
        "deadline must fire before the unrelated-traffic flood completes"
    );

    let mut drained = 0_usize;
    while transport
        .session_mut()
        .receive_unsolicited_packet(Duration::ZERO)
        .unwrap()
        .is_some()
    {
        drained += 1;
    }
    assert!(drained > 0, "expected unrelated traffic before timeout");

    transport.disconnect().unwrap();
    device.join().unwrap();
}

#[test]
fn session_transport_config_persistence_timeout_vs_malformed_reply() {
    let cfg = sample_config();

    // Older firmware that ignores action 13 times out -> persistence reports unknown.
    let (transport_old, device_old) =
        spawn_stream_session(Duration::from_millis(40), move |rx, tx| {
            let mut decoder = PacketDecoder::default();
            while let Ok(bytes) = rx.recv() {
                for packet in decoder.push(&bytes).expect("host wire packet") {
                    if packet.first().copied() != Some(COMM_CUSTOM_APP_DATA) {
                        continue;
                    }
                    match Request::parse(&packet[1..]).expect("valid keel request") {
                        Request::ConfigRead => {
                            let _ = tx.send(app_data_packet(&sample_config_reply(10, true, cfg)));
                        }
                        Request::Persistence => {}
                        other => panic!("unexpected request: {other:?}"),
                    }
                }
            }
        });

    let cmd = parse_args(["vescpkg-keel", "config", "--json"]).unwrap();
    let mut stdout = Vec::new();
    let mut stderr = Vec::new();
    execute_on_session(&cmd, transport_old, &mut stdout, &mut stderr).unwrap();
    device_old.join().unwrap();
    let parsed: serde_json::Value = serde_json::from_slice(&stdout).unwrap();
    assert_eq!(parsed["persistence"]["status"], "unknown");

    // Firmware returning a malformed persistence reply (status = 9) must fail immediately.
    let (transport_bad, device_bad) =
        spawn_stream_session(Duration::from_secs(5), move |rx, tx| {
            let mut decoder = PacketDecoder::default();
            while let Ok(bytes) = rx.recv() {
                for packet in decoder.push(&bytes).expect("host wire packet") {
                    if packet.first().copied() != Some(COMM_CUSTOM_APP_DATA) {
                        continue;
                    }
                    match Request::parse(&packet[1..]).expect("valid keel request") {
                        Request::ConfigRead => {
                            let _ = tx.send(app_data_packet(&sample_config_reply(10, true, cfg)));
                        }
                        Request::Persistence => {
                            let _ = tx.send(app_data_packet(&sample_persistence_reply(true, 9)));
                        }
                        other => panic!("unexpected request: {other:?}"),
                    }
                }
            }
        });

    let started = Instant::now();
    let mut stdout = Vec::new();
    let mut stderr = Vec::new();
    let err = execute_on_session(&cmd, transport_bad, &mut stdout, &mut stderr)
        .expect_err("malformed persistence reply must fail config command");
    assert!(started.elapsed() < Duration::from_millis(500));
    assert!(
        matches!(
            err,
            KeelCliError::Transport(TransportError::ReplyRejected(
                ProtocolDecodeError::InvalidPersistenceState(9)
            ))
        ),
        "{err}"
    );
    assert!(err.to_string().contains("persistence"), "{err}");
    assert!(std::error::Error::source(&err).is_some());
    device_bad.join().unwrap();
}

#[test]
fn config_reports_saved_pending_failed_and_unknown_durability_in_human_and_json_modes() {
    let cfg = sample_config();
    for (status_byte, has_saved, saved_gen, expected_name) in [
        (0_u8, true, 4_u32, "saved"),
        (1_u8, false, 0_u32, "pending"),
        (4_u8, true, 3_u32, "failed"),
    ] {
        let persistence = PersistenceReply {
            accepted: true,
            status: status_byte,
            generation: 4,
            has_saved_generation: has_saved,
            saved_generation: saved_gen,
            reserved: [0; 47],
        }
        .to_wire_bytes();
        for json_mode in [false, true] {
            let mut ex = ScriptedExchange::from_replies([
                Ok(sample_config_reply(10, true, cfg).to_vec()),
                Ok(persistence.to_vec()),
            ]);
            let cmd = if json_mode {
                parse_args(["vescpkg-keel", "config", "--json"]).unwrap()
            } else {
                parse_args(["vescpkg-keel", "config"]).unwrap()
            };
            let mut stdout = Vec::new();
            let mut stderr = Vec::new();
            execute_command(&cmd, &mut ex, &mut stdout, &mut stderr).unwrap();
            let text = String::from_utf8(stdout).unwrap();
            if json_mode {
                let parsed: serde_json::Value = serde_json::from_str(&text).unwrap();
                assert_eq!(parsed["persistence"]["status"], expected_name);
                assert_eq!(parsed["persistence"]["generation"], 4);
                let expected_saved = has_saved
                    .then_some(serde_json::json!(saved_gen))
                    .unwrap_or(serde_json::Value::Null);
                assert_eq!(parsed["persistence"]["saved_generation"], expected_saved);
            } else {
                assert!(
                    text.contains(&format!("persistence={expected_name} generation=4")),
                    "{text}"
                );
                let expected_saved = if has_saved {
                    format!("saved_generation={saved_gen}")
                } else {
                    "saved_generation=unknown".to_owned()
                };
                assert!(text.contains(&expected_saved), "{text}");
            }
        }
    }

    let mut ex_unknown_human = ScriptedExchange::from_replies([
        Ok(sample_config_reply(10, true, cfg).to_vec()),
        Err(TransportError::Custom(
            "timeout waiting for persistence reply".to_owned(),
        )),
    ]);
    let mut stdout = Vec::new();
    let mut stderr = Vec::new();
    let cmd_human = parse_args(["vescpkg-keel", "config"]).unwrap();
    execute_command(&cmd_human, &mut ex_unknown_human, &mut stdout, &mut stderr).unwrap();
    let human = String::from_utf8(stdout).unwrap();
    assert!(
        human.contains("persistence=unknown generation=unknown saved_generation=unknown"),
        "{human}"
    );
}

#[test]
fn status_and_diagnostics_reject_stage_12_and_disarmed_nonzero_stages() {
    let diag_with_state = |mode: u8, stage: u8| {
        let mut bytes = sample_diagnostics_reply();
        bytes[6] = mode;
        bytes[7] = stage;
        bytes
    };

    // Valid combinations: mode 0 => stage 0; mode 1 | 2 => stage 0..=11 or 13.
    assert!(decode_status(&sample_status_reply(true, 0, 0, 10)).is_ok());
    assert!(decode_diagnostics(&diag_with_state(0, 0)).is_ok());
    for mode in [1_u8, 2] {
        for stage in (0_u8..=11).chain([13]) {
            assert!(
                decode_status(&sample_status_reply(true, mode, stage, 10)).is_ok(),
                "status should accept mode={mode} stage={stage}"
            );
            assert!(
                decode_diagnostics(&diag_with_state(mode, stage)).is_ok(),
                "diagnostics should accept mode={mode} stage={stage}"
            );
        }
    }

    // Nonexistent stage 12 is rejected for all modes.
    for mode in 0_u8..=2 {
        assert_eq!(
            decode_status(&sample_status_reply(true, mode, 12, 10)),
            Err(ProtocolDecodeError::InvalidState {
                kind: ReplyKind::Status,
                mode,
                stage: 12,
            })
        );
        assert_eq!(
            decode_diagnostics(&diag_with_state(mode, 12)),
            Err(ProtocolDecodeError::InvalidState {
                kind: ReplyKind::Diagnostics,
                mode,
                stage: 12,
            })
        );
    }

    // Disarmed (mode == 0) rejects stages 1..=13.
    for stage in 1_u8..=13 {
        assert_eq!(
            decode_status(&sample_status_reply(true, 0, stage, 10)),
            Err(ProtocolDecodeError::InvalidState {
                kind: ReplyKind::Status,
                mode: 0,
                stage,
            })
        );
        assert_eq!(
            decode_diagnostics(&diag_with_state(0, stage)),
            Err(ProtocolDecodeError::InvalidState {
                kind: ReplyKind::Diagnostics,
                mode: 0,
                stage,
            })
        );
    }
}

#[test]
fn typed_errors_preserve_std_error_source_chains() {
    use std::error::Error;

    let transport_err = TransportError::ReplyRejected(ProtocolDecodeError::InvalidState {
        kind: ReplyKind::Status,
        mode: 0,
        stage: 12,
    });
    assert!(transport_err.source().is_some());

    let cli_err = KeelCliError::from(transport_err);
    let source = cli_err.source().expect("KeelCliError wraps TransportError");
    assert!(source.source().is_some());
}
