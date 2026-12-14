use std::time::Duration;

use crate::cli::{Command, parse_args};

#[test]
fn fob_contact_log_parses_writes_csv_and_summarizes_episodes() {
    use float_out_boy_protocol::trail_telemetry::{
        ContactFlags, ContactRegime, TrailContactTelemetryV1, TrailSessionInfoV1,
    };

    let Command::FobContactLog(args) = parse_args([
        "cargo-vescpkg",
        "fob-contact-log",
        "contact.csv",
        "--samples",
        "60",
        "--interval-ms",
        "250",
    ])
    .expect("fob-contact-log args") else {
        panic!("expected FobContactLog command");
    };
    assert_eq!(args.output, std::path::PathBuf::from("contact.csv"));
    assert_eq!(args.samples.get(), 60);
    assert_eq!(args.interval_ms.get(), 250);

    let info = TrailSessionInfoV1::from_resolved_config(
        &float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
        float_out_boy_protocol::trail::WheelRadius::DEFAULT,
        float_out_boy_protocol::trail::TorqueConstant::DEFAULT,
    );
    let p1 = TrailContactTelemetryV1 {
        schema_version: 1,
        device_time_us: 1_000_000,
        interval_sample_count: 125,
        reset_generation: 1,
        regime_latest: ContactRegime::ObstacleContact,
        valid_latest: true,
        flags_latest: ContactFlags::IMPACT_HORIZONTAL | ContactFlags::OBSTACLE_BLOCKED,
        flags_latched: ContactFlags::IMPACT_HORIZONTAL | ContactFlags::OBSTACLE_BLOCKED,
        normal_load_g_latest: 1.12,
        obstacle_memory_latest: 0.75,
        traction_coupling_min: 0.91,
        runaway_spin_max: 0.04,
        obstacle_contact_max: 0.88,
        admittance_excess_max_mps2: 2.1,
        slip_med_max_mps2: 0.35,
        kinematics_aid_trust_latest: 0.82,
        apparent_mass_ratio_latest: 1.05,
        unloaded_spin_episodes: 0,
        airborne_episodes: 0,
        obstacle_episodes_total: 1,
        obstacle_episodes_ge_80ms: 1,
        obstacle_max_episode_ms: 96,
        unloaded_spin_max_episode_ms: 0,
    };
    let p2 = TrailContactTelemetryV1 {
        device_time_us: 1_250_000,
        interval_sample_count: 100,
        reset_generation: 2,
        regime_latest: ContactRegime::Grounded,
        valid_latest: true,
        flags_latest: ContactFlags::EMPTY,
        flags_latched: ContactFlags::RUNAWAY_SPIN,
        unloaded_spin_episodes: 1,
        airborne_episodes: 2,
        obstacle_episodes_total: 1,
        obstacle_episodes_ge_80ms: 0,
        obstacle_max_episode_ms: 40,
        unloaded_spin_max_episode_ms: 32,
        ..TrailContactTelemetryV1::DEFAULT
    };
    let report = super::deploy::FobContactLogReport::new(
        crate::package_transport::FirmwareVersion::new(7, 0),
        info,
        vec![
            super::deploy::FobContactLogSample::new(Duration::from_millis(250), p1),
            super::deploy::FobContactLogSample::new(Duration::from_millis(500), p2),
        ],
    );
    let summary = super::summarize_contact_log_episodes(report.samples());
    assert_eq!(summary.total_samples, 225);
    assert_eq!(summary.unloaded_spin_episodes, 1);
    assert_eq!(summary.airborne_episodes, 2);
    assert_eq!(summary.obstacle_episodes_total, 2);
    assert_eq!(summary.obstacle_episodes_ge_80ms, 1);
    assert_eq!(summary.obstacle_max_episode_ms, 96);
    assert_eq!(summary.unloaded_spin_max_episode_ms, 32);
    assert_eq!(summary.reset_count, 1);
    assert_eq!(summary.last_reset_generation, 2);

    let mut buf = Vec::new();
    super::write_fob_contact_log_csv(&mut buf, &report).expect("write contact CSV");
    let text = String::from_utf8(buf).expect("UTF-8 CSV");
    let mut lines = text.lines();
    let meta = lines.next().expect("metadata line");
    assert!(meta.starts_with("# command=48 firmware=7.0 "));
    let header = lines.next().expect("header line");
    assert_eq!(header, super::CONTACT_LOG_CSV_HEADER);
    assert_eq!(header.split(',').count(), 23);
    let row1 = lines.next().expect("row 1");
    assert_eq!(row1.split(',').count(), 23);
    assert!(row1.starts_with("250,1000000,125,1,6,1,0x0014,0x0014,"));
    let row2 = lines.next().expect("row 2");
    assert_eq!(row2.split(',').count(), 23);
    assert!(row2.contains(",NaN,NaN,"));

    // Verify incremental streaming sink matches write_fob_contact_log_csv byte-for-byte
    // and ContactLogEpisodeSummary::push_sample matches summarize_contact_log_episodes.
    let streamed_buf = Vec::new();
    let mut sink = super::ContactLogCsvSink::start(
        streamed_buf,
        report.firmware_version(),
        report.session_info(),
        &report.samples()[0],
    )
    .expect("start streaming sink");
    for sample in &report.samples()[1..] {
        sink.push_sample(sample).expect("push streaming sample");
    }
    assert_eq!(sink.summary, summary);
    assert_eq!(String::from_utf8(sink.writer).expect("UTF-8"), text);
}

#[test]
fn fob_contact_dump_parses_flags_decodes_pages_and_encodes_ccm_and_csv() {
    use float_out_boy_protocol::trail::{ConfigCrc32, TrailConfigV1, TrailMode};
    use float_out_boy_protocol::trail_telemetry::{
        ContactFlags, TRAIL_CONTACT_HEADER_BYTES, TRAIL_CONTACT_SAMPLE_BYTES, TrailContactHeaderV1,
        TrailContactSampleFlags, TrailContactSampleV1, TrailSessionInfoV1,
    };

    let Command::FobContactDump(arm_args) = parse_args([
        "cargo-vescpkg",
        "fob-contact-dump",
        "--arm",
        "--start",
        "--trigger-flags",
        "impact-horizontal,obstacle_blocked,runaway-spin",
        "--trigger-holdoff-ms",
        "750",
    ])
    .expect("fob-contact-dump --arm args") else {
        panic!("expected FobContactDump command");
    };
    assert!(arm_args.arm);
    assert!(arm_args.start);
    assert_eq!(arm_args.trigger_holdoff_ms, 750);
    assert_eq!(
        arm_args.action().expect("typed arm action"),
        super::ContactDumpAction::Arm {
            trigger_mask: Some(
                ContactFlags::IMPACT_HORIZONTAL
                    | ContactFlags::OBSTACLE_BLOCKED
                    | ContactFlags::RUNAWAY_SPIN,
            ),
            holdoff_ms: 750,
            start: true,
        }
    );
    let parsed_mask = super::parse_contact_flags(
        arm_args
            .trigger_flags
            .as_deref()
            .expect("trigger flags string"),
    )
    .expect("valid flag names");
    assert_eq!(
        parsed_mask,
        ContactFlags::IMPACT_HORIZONTAL
            | ContactFlags::OBSTACLE_BLOCKED
            | ContactFlags::RUNAWAY_SPIN
    );
    assert_eq!(
        super::parse_contact_flags("0x0014").expect("hex mask"),
        ContactFlags::IMPACT_HORIZONTAL | ContactFlags::OBSTACLE_BLOCKED
    );
    assert!(super::parse_contact_flags("bogus_flag").is_err());

    let Command::FobContactDump(dl_args) = parse_args([
        "cargo-vescpkg",
        "fob-contact-dump",
        "curb.ccm",
        "--stop",
        "--csv",
        "curb.csv",
    ])
    .expect("fob-contact-dump download args") else {
        panic!("expected FobContactDump download command");
    };
    assert!(dl_args.stop);
    assert_eq!(dl_args.output, std::path::PathBuf::from("curb.ccm"));
    assert_eq!(dl_args.csv, Some(std::path::PathBuf::from("curb.csv")));
    assert_eq!(
        dl_args.action().expect("typed download action"),
        super::ContactDumpAction::Download {
            output: "curb.ccm".into(),
            csv: Some("curb.csv".into()),
            stop_first: true,
        }
    );
    assert!(parse_args(["cargo-vescpkg", "fob-contact-dump", "--arm", "--stop"]).is_err());
    assert!(parse_args(["cargo-vescpkg", "fob-contact-dump", "--start"]).is_err());
    assert!(parse_args(["cargo-vescpkg", "fob-contact-dump", "--compact"]).is_err());

    let s1 = TrailContactSampleV1 {
        ts_us: 2_000,
        seq: 1,
        dt_us: 2_000,
        flags: TrailContactSampleFlags::ELIGIBLE
            | TrailContactSampleFlags::OBSERVER_VALID
            | TrailContactSampleFlags::IMU_VALID,
        a_free_raw_m_s2: Some(1.25),
        accel_g: [0.0, 0.0, 1.0],
        gyro_rad_s: [0.0, 0.0, 0.0],
        quat_wxyz: Some([1.0, 0.0, 0.0, 0.0]),
        v_vesc_m_s: 3.0,
        i_q_meas_a: 12.0,
        propulsion_gain_m_s2_per_a: Some(0.054),
        r_slow_m_s2: Some(0.1),
        latched: None,
        landing_fallback: None,
        held_dir: 1.0,
    };
    let encoded = s1.encode();
    let mut page = vec![101_u8, 43, 0, 0, 0, 4];
    page.extend_from_slice(&encoded);
    let (offset, raw_bytes, decoded) =
        super::deploy::decode_trail_contact_data_page(&page).expect("decodes 54 B page");
    assert_eq!(offset, 4);
    assert_eq!(raw_bytes.len(), TRAIL_CONTACT_SAMPLE_BYTES);
    assert_eq!(decoded.len(), 1);
    assert_eq!(decoded[0].ts_us, 2_000);
    assert!(super::deploy::decode_trail_contact_data_page(&[101, 43, 0, 0, 0, 0, 1, 2]).is_err());

    let hdr = TrailContactHeaderV1 {
        sample_count: 1,
        schema_version: 1,
        sample_size: 54,
        sample_rate_hz: 500,
        decimation: 1,
        config_crc32: ConfigCrc32::from_raw(0x1234_5678),
        wheel_radius_m: 0.135,
        rho_body_m: [-0.22, 0.0, 0.05],
        trail_mode: TrailMode::TrailFeel,
    };
    let info = TrailSessionInfoV1::from_resolved_config(
        &TrailConfigV1::DEFAULT,
        float_out_boy_protocol::trail::WheelRadius::DEFAULT,
        float_out_boy_protocol::trail::TorqueConstant::DEFAULT,
    );
    let dump = super::deploy::FobContactDumpReport::new(
        crate::package_transport::FirmwareVersion::new(7, 0),
        info,
        hdr,
        raw_bytes,
        decoded,
    );
    let ccm = dump.encode_ccm_bytes();
    assert_eq!(
        ccm.len(),
        TRAIL_CONTACT_HEADER_BYTES + TRAIL_CONTACT_SAMPLE_BYTES
    );
    assert_eq!(
        TrailContactHeaderV1::decode_response(&ccm[..TRAIL_CONTACT_HEADER_BYTES]),
        Ok(hdr)
    );
    assert!(TrailContactSampleV1::decode(&ccm[TRAIL_CONTACT_HEADER_BYTES..]).is_ok());

    let mut csv_buf = Vec::new();
    super::write_fob_contact_dump_csv(&mut csv_buf, &dump).expect("write dump CSV");
    let csv_text = String::from_utf8(csv_buf).expect("UTF-8 dump CSV");
    let mut lines = csv_text.lines();
    let meta = lines.next().expect("meta line");
    assert!(meta.contains("profile=TrailContactInput sample_size=54 sample_rate_hz=500"));
    assert_eq!(lines.next(), Some(super::CONTACT_DUMP_CSV_HEADER));
    let row = lines.next().expect("sample row");
    assert_eq!(
        row.split(',').count(),
        super::CONTACT_DUMP_CSV_HEADER.split(',').count()
    );
}
