use crate::cli::{Command, parse_args};

#[test]
fn fob_trail_log_parses_and_writes_decoded_csv_with_u32_masks() {
    let Command::FobTrailLog(args) = parse_args([
        "cargo-vescpkg",
        "fob-trail-log",
        "trail.csv",
        "--samples",
        "50",
        "--interval-ms",
        "20",
    ])
    .expect("fob-trail-log args") else {
        panic!("expected FobTrailLog command");
    };
    assert_eq!(args.output, std::path::PathBuf::from("trail.csv"));
    assert_eq!(args.samples.get(), 50);
    assert_eq!(args.interval_ms.get(), 20);

    let info = float_out_boy_protocol::trail_telemetry::TrailSessionInfoV1::from_resolved_config(
        &float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
        float_out_boy_protocol::trail::WheelRadius::DEFAULT,
        float_out_boy_protocol::trail::TorqueConstant::DEFAULT,
    );
    let sample = float_out_boy_protocol::trail_telemetry::TrailTelemetryV1 {
        schema_version: 1,
        device_time_us: 20_000,
        imu_seq: 40,
        main_seq: 10,
        motor_sample_age_ms: 1,
        interval_sample_count: 10,
        mode: float_out_boy_protocol::trail::TrailMode::TrailFeel,
        observer_status: float_out_boy_protocol::trail_telemetry::TrailObserverStatus::PrimedActive,
        config_persist_status:
            float_out_boy_protocol::trail_telemetry::TrailConfigPersistStatus::Synced,
        config_save_readiness:
            float_out_boy_protocol::trail_telemetry::TrailConfigSaveReadiness::SettlingAfterDisengage,
        ride_state_raw: 0x0201,
        gate_mask: float_out_boy_protocol::trail_telemetry::TrailGateMask::from_bits(0x8000_009F),
        limit_mask: float_out_boy_protocol::trail_telemetry::TrailLimitMask::from_bits(0x8000_0001),
        latched_gate_mask: float_out_boy_protocol::trail_telemetry::TrailGateMask::from_bits(
            0x8000_00BF,
        ),
        latched_limit_mask: float_out_boy_protocol::trail_telemetry::TrailLimitMask::from_bits(
            0x8000_0101,
        ),
        v_vesc_m_s: 3.5,
        gyro_axle_rad_s: 0.25,
        v_board_m_s: 3.46675,
        i_q_meas_a: 18.0,
        a_meas_board_m_s2: 0.1,
        a_free_board_m_s2: 1.5,
        a_load_m_s2: 1.4,
        s_v: 1.0,
        theta_load_active_deg: 0.0,
        setpoint_active_deg: 0.5,
        i_cmd_active_a: 12.0,
        optional_current_a: -1.0,
        source_quality: 0x63,
        a_load_min_m_s2: -0.2,
        a_load_max_m_s2: 2.0,
        i_q_meas_min_a: 2.0,
        i_q_meas_max_a: 25.0,
        theta_load_peak_abs_deg: 1.12,
        experiments_valid_mask:
            float_out_boy_protocol::trail_telemetry::TrailExperimentsMask::from_bits(0x0000_005F),
        accel_norm_g: 1.0,
        accel_norm_min_g: 0.92,
        f_z_world_mps2: 9.81,
        f_z_world_max_mps2: 11.4,
        slip_imu_mps2: 0.05,
        curvature_grad_rate: 0.12,
        pitch_aided_deg: 1.2,
        roll_aided_deg: -6.0,
        pitch_unaided_deg: 2.8,
        roll_unaided_deg: -3.2,
        rls_k_a_est: 0.095,
        rls_a_rr_est: 0.14,
        rls_k_v_est: 0.004,
        r_pack_ohm: 0.21,
        r_s_est_ohm: 0.045,
        foc_duty_pred: 0.22,
        learned_mass_kg: 82.0,
    };
    let report = super::deploy::FobTrailLogReport::new(
        crate::package_transport::FirmwareVersion::new(6, 5),
        info,
        vec![super::deploy::FobTrailLogSample::new(
            std::time::Duration::from_millis(20),
            sample,
        )],
    );
    let mut buf = Vec::new();
    super::write_fob_trail_log_csv(&mut buf, &report).expect("write CSV");
    let text = String::from_utf8(buf).expect("UTF-8 CSV");
    let mut lines = text.lines();
    let meta = lines.next().expect("metadata line");
    assert!(meta.starts_with("# schema_version=1 firmware=6.5 "));
    let header = lines.next().expect("header line");
    assert_eq!(header, super::TRAIL_LOG_CSV_HEADER);
    assert_eq!(header.split(',').count(), 49);
    let row = lines.next().expect("row line");
    assert_eq!(row.split(',').count(), 49);
    assert!(
        row.starts_with("20,20000,40,10,1,10,2,1,513,0x8000009f,0x80000001,0x800000bf,0x80000101,")
    );
    assert!(row.contains(",0x0000005f,"));
    assert!(row.ends_with(",2,99,-1.000000"));
    assert!(!row.contains("-2147"));
}

#[test]
fn fob_trail_dump_parses_decodes_page_and_writes_csv_with_bit31_masks() {
    let Command::FobTrailDump(args) = parse_args([
        "cargo-vescpkg",
        "fob-trail-dump",
        "ccm.csv",
        "--arm",
        "--decimation",
        "2",
        "--start",
    ])
    .expect("fob-trail-dump args") else {
        panic!("expected FobTrailDump command");
    };
    assert_eq!(args.output, std::path::PathBuf::from("ccm.csv"));
    assert!(args.arm);
    assert_eq!(args.decimation.map(std::num::NonZeroU8::get), Some(2));
    assert!(args.start);
    assert_eq!(
        args.action(),
        super::TrailDumpAction::Arm {
            decimation: std::num::NonZeroU8::new(2),
            start: true,
        }
    );

    let Command::FobTrailDump(download_args) =
        parse_args(["cargo-vescpkg", "fob-trail-dump", "download.csv"])
            .expect("parse trail download")
    else {
        panic!("expected FobTrailDump command");
    };
    assert_eq!(
        download_args.action(),
        super::TrailDumpAction::Download {
            output: "download.csv".into(),
        }
    );

    assert!(parse_args(["cargo-vescpkg", "fob-trail-dump", "--compact"]).is_err());
    assert!(parse_args(["cargo-vescpkg", "fob-trail-dump", "--start"]).is_err());
    assert!(parse_args(["cargo-vescpkg", "fob-trail-dump", "--decimation", "2"]).is_err());

    let sample = float_out_boy_protocol::trail_telemetry::TrailTuningSampleV1 {
        timestamp_ticks: 1000,
        mode: float_out_boy_protocol::trail::TrailMode::TrailFeel,
        observer_valid: true,
        gate_mask: float_out_boy_protocol::trail_telemetry::TrailGateMask::from_bits(0x8000_009F),
        limit_mask: float_out_boy_protocol::trail_telemetry::TrailLimitMask::from_bits(0x8000_0305),
        v_board_m_s: 4.5,
        i_q_meas_a: 22.0,
        a_load_m_s2: 1.85,
        s_v: 0.99,
        theta_load_active_deg: -1.75,
        setpoint_active_deg: -1.4,
        i_cmd_active_a: 25.0,
    };
    let mut page = vec![101_u8, 43, 0, 0, 0, 7];
    page.extend_from_slice(&sample.encode());
    let (offset, decoded) =
        super::deploy::decode_trail_tuning_data_page(&page).expect("decoded page");
    assert_eq!(offset, 7);
    assert_eq!(decoded.len(), 1);
    assert_eq!(
        decoded[0].gate_mask,
        float_out_boy_protocol::trail_telemetry::TrailGateMask::from_bits(0x8000_009F)
    );
    assert_eq!(
        decoded[0].limit_mask,
        float_out_boy_protocol::trail_telemetry::TrailLimitMask::from_bits(0x8000_0305)
    );

    let info = float_out_boy_protocol::trail_telemetry::TrailSessionInfoV1::from_resolved_config(
        &float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
        float_out_boy_protocol::trail::WheelRadius::DEFAULT,
        float_out_boy_protocol::trail::TorqueConstant::DEFAULT,
    );
    let hdr = float_out_boy_protocol::trail_telemetry::TrailTuningHeaderV1 {
        sample_count: 1,
        schema_version: 1,
        sample_size: 31,
        sample_rate_hz: 620,
        decimation: std::num::NonZeroU8::MIN,
    };
    let report = super::deploy::FobTrailDumpReport::new(
        crate::package_transport::FirmwareVersion::new(6, 5),
        info,
        hdr,
        decoded,
    );
    let mut buf = Vec::new();
    super::write_fob_trail_dump_csv(&mut buf, &report).expect("write CSV");
    let text = String::from_utf8(buf).expect("UTF-8 CSV");
    let mut lines = text.lines();
    let meta = lines.next().expect("metadata line");
    assert!(meta.contains("profile=TrailTuning sample_rate_hz=620 decimation=1"));
    assert!(meta.contains("download_calibration_id="));
    assert!(meta.contains("download_config_crc32=0x"));
    let header = lines.next().expect("header line");
    assert_eq!(header, super::TRAIL_DUMP_CSV_HEADER);
    assert_eq!(header.split(',').count(), 14);
    let row = lines.next().expect("row line");
    assert_eq!(row.split(',').count(), 14);
    assert!(row.starts_with("0,2,1,1,0x8000009f,0x80000305,"));
    assert!(row.ends_with(",1000"));
}
