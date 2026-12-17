use super::*;

fn quat_angle_deg(a: [f32; 4], b: [f32; 4]) -> f64 {
    let dot: f64 = a
        .iter()
        .zip(b.iter())
        .map(|(&x, &y)| f64::from(x) * f64::from(y))
        .sum();
    let sign = if dot < 0.0 { -1.0 } else { 1.0 };
    let diff_norm = a
        .iter()
        .zip(b.iter())
        .map(|(&x, &y)| {
            let d = f64::from(x) - sign * f64::from(y);
            d * d
        })
        .sum::<f64>()
        .sqrt();
    let sum_norm = a
        .iter()
        .zip(b.iter())
        .map(|(&x, &y)| {
            let s = f64::from(x) + sign * f64::from(y);
            s * s
        })
        .sum::<f64>()
        .sqrt();
    2.0 * diff_norm.atan2(sum_norm).to_degrees()
}

#[test]
fn contact_header_round_trips_and_validates_fields() {
    let hdr = TrailContactHeaderV1 {
        sample_count: 1175,
        schema_version: 1,
        sample_size: 54,
        sample_rate_hz: 500,
        decimation: 1,
        config_crc32: ConfigCrc32::from_raw(0xDEAD_BEEF),
        wheel_radius_m: 0.133,
        rho_body_m: [-0.22, 0.01, 0.04],
        trail_mode: TrailMode::TrailFeel,
    };
    let wire = hdr.encode_response();
    assert_eq!(wire.len(), 33);
    assert_eq!(wire[0], 101);
    assert_eq!(wire[1], 42);
    assert_eq!(&wire[2..6], &1175_u32.to_be_bytes());
    assert_eq!(wire[6], 0x82);
    assert_eq!(TrailContactHeaderV1::decode_response(&wire), Ok(hdr));

    let mut bad_tag = wire;
    bad_tag[6] = 0x81;
    assert_eq!(
        TrailContactHeaderV1::decode_response(&bad_tag),
        Err(TrailContactError::UnexpectedHeader)
    );
    let mut bad_dec = wire;
    bad_dec[11] = 0;
    assert_eq!(
        TrailContactHeaderV1::decode_response(&bad_dec),
        Err(TrailContactError::InvalidDecimation)
    );
    let mut bad_size = wire;
    bad_size[8] = 31;
    assert_eq!(
        TrailContactHeaderV1::decode_response(&bad_size),
        Err(TrailContactError::InvalidSampleSize {
            expected: 54,
            actual: 31,
        })
    );
}

#[test]
fn quat_smallest_three_bounds_worst_case_error_under_0_0045_deg() {
    let cases = [
        [1.0_f32, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.5, 0.5, 0.5, 0.5],
        [-0.5, 0.5, -0.5, 0.5],
        [0.707_106_77, 0.707_106_77, 0.0, 0.0],
        [0.123, -0.456, 0.789, -0.391],
        [-0.923_879_5, 0.220_942_4, 0.220_942_4, 0.220_942_4],
    ];
    for raw in cases {
        let norm = (raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2] + raw[3] * raw[3]).sqrt();
        let unit = [raw[0] / norm, raw[1] / norm, raw[2] / norm, raw[3] / norm];
        let (drop, packed) = encode_quat_smallest_three(Some(unit));
        let decoded = decode_quat_smallest_three(drop, packed).expect("valid quat");
        let err_deg = quat_angle_deg(unit, decoded);
        assert!(
            err_deg <= 0.0045,
            "unit={unit:?} decoded={decoded:?} err_deg={err_deg}"
        );
    }
    assert_eq!(encode_quat_smallest_three(None).1[0], i16::MIN);
    assert_eq!(
        encode_quat_smallest_three(Some([0.0, 0.0, 0.0, 0.0])).1[0],
        i16::MIN
    );
    assert_eq!(decode_quat_smallest_three(0, [i16::MIN, 0, 0]), None);
}

#[test]
fn contact_sample_round_trips_latched_fallback_and_sentinels() {
    let latched_sample = TrailContactSampleV1 {
        ts_us: 0x1234_5678,
        seq: 42_001,
        dt_us: 2000,
        flags: TrailContactSampleFlags::ELIGIBLE
            | TrailContactSampleFlags::OBSERVER_VALID
            | TrailContactSampleFlags::IS_AIDED
            | TrailContactSampleFlags::IMU_VALID
            | TrailContactSampleFlags::KA_CONVERGED
            | TrailContactSampleFlags::ANY_AHRS_TIMED_OUT,
        a_free_raw_m_s2: Some(2.45),
        accel_g: [-0.25, 0.12, 1.05],
        gyro_rad_s: [0.15, -1.85, 0.62],
        quat_wxyz: Some([0.5, 0.5, 0.5, 0.5]),
        v_vesc_m_s: 6.42,
        i_q_meas_a: 28.15,
        propulsion_gain_m_s2_per_a: Some(0.0885),
        r_slow_m_s2: Some(1.32),
        latched: Some(TrailContactLatchedSample {
            accel_norm_min_g: Some(0.28),
            f_z_world_max_mps2: Some(19.45),
            had_non_low_g: true,
            post_leading_f_z_max_mps2: None,
            post_self_arm_f_z_max_mps2: Some(18.10),
            leading_low_g_us: Some(40_000),
            trailing_low_g_us: Some(0),
            max_contiguous_low_g_us: Some(42_000),
        }),
        landing_fallback: None,
        held_dir: -1.0,
    };
    let wire = latched_sample.encode();
    assert_eq!(wire.len(), 54);
    assert_eq!(&wire[0..4], &0x1234_5678_u32.to_le_bytes());
    assert_eq!(wire[53], 0);
    let dec = TrailContactSampleV1::decode(&wire).expect("decodes latched");
    assert_eq!(dec.ts_us, latched_sample.ts_us);
    assert_eq!(dec.seq, latched_sample.seq);
    assert_eq!(dec.dt_us, 2000);
    assert_eq!(dec.flags, latched_sample.flags);
    assert!((dec.a_free_raw_m_s2.unwrap() - 2.45).abs() <= 0.01);
    assert!((dec.propulsion_gain_m_s2_per_a.unwrap() - 0.0885).abs() <= 1.0e-4);
    let dec_latched = dec.latched.expect("latched present");
    assert!(dec_latched.had_non_low_g);
    assert!(dec_latched.post_leading_f_z_max_mps2.is_none());
    assert!((dec_latched.post_self_arm_f_z_max_mps2.unwrap() - 18.10).abs() <= 0.01);
    assert_eq!(dec_latched.leading_low_g_us, Some(40_000));
    assert!((dec.held_dir - (-1.0)).abs() <= 0.01);

    // Fallback + non-finite sentinels round-trip cleanly without saturating to sentinel.
    let fallback_sample = TrailContactSampleV1 {
        dt_us: 0,
        a_free_raw_m_s2: None,
        accel_g: [f32::NAN, f32::INFINITY, -50.0],
        gyro_rad_s: [f32::NEG_INFINITY, 0.0, 50.0],
        quat_wxyz: None,
        v_vesc_m_s: f32::NAN,
        i_q_meas_a: 500.0,
        propulsion_gain_m_s2_per_a: None,
        r_slow_m_s2: None,
        latched: None,
        landing_fallback: Some(TrailContactFallbackSample {
            accel_norm_min_g: Some(0.95),
            f_z_world_max_mps2: Some(9.81),
        }),
        held_dir: f32::NAN,
        ..TrailContactSampleV1::default()
    };
    let dec_fb = TrailContactSampleV1::decode(&fallback_sample.encode()).expect("decodes fallback");
    assert!(dec_fb.dt_s().is_none());
    assert!(dec_fb.a_free_raw_m_s2.is_none());
    assert!(dec_fb.accel_g[0].is_nan());
    assert!(dec_fb.accel_g[1].is_nan());
    assert!((dec_fb.accel_g[2] - (-32.767)).abs() < 1.0e-3);
    assert!(dec_fb.quat_wxyz.is_none());
    assert!(dec_fb.v_vesc_m_s.is_nan());
    assert!((dec_fb.i_q_meas_a - 327.67).abs() < 1.0e-2);
    assert!(dec_fb.latched.is_none());
    let fb = dec_fb.landing_fallback.expect("fallback present");
    assert!((fb.accel_norm_min_g.unwrap() - 0.95).abs() <= 0.001);
    assert!((fb.f_z_world_max_mps2.unwrap() - 9.81).abs() <= 0.01);
    assert!(dec_fb.held_dir.is_nan());

    let mut conflicting_meta = fallback_sample.encode();
    conflicting_meta[8] |= 0x20;
    conflicting_meta[9] |= 0x10;
    assert_eq!(
        TrailContactSampleV1::decode(&conflicting_meta),
        Err(TrailContactError::InvalidMeta(u16::from_le_bytes([
            conflicting_meta[8],
            conflicting_meta[9],
        ])))
    );

    let mut non_latched_low_g = fallback_sample.encode();
    non_latched_low_g[8] |= 0x10;
    assert_eq!(
        TrailContactSampleV1::decode(&non_latched_low_g),
        Err(TrailContactError::InvalidMeta(u16::from_le_bytes([
            non_latched_low_g[8],
            non_latched_low_g[9],
        ])))
    );
}

#[test]
fn contact_telemetry_packet_round_trips_72_bytes() {
    let pkt = TrailContactTelemetryV1 {
        schema_version: CONTACT_TELEMETRY_SCHEMA_VERSION,
        device_time_us: 9_876_543_210,
        interval_sample_count: 25,
        reset_generation: 3,
        regime_latest: ContactRegime::ObstacleContact,
        valid_latest: true,
        flags_latest: ContactFlags::IMPACT_HORIZONTAL | ContactFlags::OBSTACLE_BLOCKED,
        flags_latched: ContactFlags::ALL,
        normal_load_g_latest: 1.15,
        obstacle_memory_latest: 0.72,
        traction_coupling_min: 0.88,
        runaway_spin_max: 0.05,
        obstacle_contact_max: 0.91,
        admittance_excess_max_mps2: 2.34,
        slip_med_max_mps2: 0.42,
        kinematics_aid_trust_latest: 0.95,
        apparent_mass_ratio_latest: 1.04,
        unloaded_spin_episodes: 1,
        airborne_episodes: 2,
        obstacle_episodes_total: 4,
        obstacle_episodes_ge_80ms: 3,
        obstacle_max_episode_ms: 140,
        unloaded_spin_max_episode_ms: 85,
    };
    let wire = pkt.encode_response();
    assert_eq!(wire.len(), 72);
    assert_eq!(&wire[0..2], &[101, 48]);
    assert_eq!(TrailContactTelemetryV1::decode_response(&wire), Ok(pkt));

    let default_wire = TrailContactTelemetryV1::default().encode_response();
    let default_dec =
        TrailContactTelemetryV1::decode_response(&default_wire).expect("default decodes");
    assert!(default_dec.normal_load_g_latest.is_nan());
    assert!(default_dec.apparent_mass_ratio_latest.is_nan());
}
