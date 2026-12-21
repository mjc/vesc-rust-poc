use super::*;

#[test]
fn default_telemetry_round_trips_with_active_schema_version() {
    let default = TrailTelemetryV1::default();
    assert_eq!(default.schema_version, TRAIL_TELEMETRY_SCHEMA_VERSION);
    let wire = default.encode_response();
    assert_eq!(TrailTelemetryV1::decode_response(&wire), Ok(default));
}

#[test]
fn strict_boolean_decoding_rejects_non_binary_wire_bytes() {
    let info = TrailSessionInfoV1::from_resolved_config(
        &TrailConfigV1::DEFAULT,
        WheelRadius::DEFAULT,
        TorqueConstant::DEFAULT,
    );
    let mut info_wire = info.encode_response();
    info_wire[5] = 2;
    assert_eq!(
        TrailSessionInfoV1::decode_response(&info_wire),
        Err(TrailTelemetryError::InvalidBool(2))
    );

    let mut tel_wire = TrailTelemetryV1::default().encode_response();
    tel_wire[25] = 7;
    assert_eq!(
        TrailTelemetryV1::decode_response(&tel_wire),
        Err(TrailTelemetryError::InvalidBool(7))
    );

    let mut bad_status_wire = TrailTelemetryV1::default().encode_response();
    bad_status_wire[80] = 99;
    assert_eq!(
        TrailTelemetryV1::decode_response(&bad_status_wire),
        Err(TrailTelemetryError::InvalidObserverStatus(99))
    );

    let mut bad_persist_wire = TrailTelemetryV1::default().encode_response();
    bad_persist_wire[81] = 77;
    assert_eq!(
        TrailTelemetryV1::decode_response(&bad_persist_wire),
        Err(TrailTelemetryError::InvalidConfigPersistStatus(77))
    );

    let mut bad_readiness_wire = TrailTelemetryV1::default().encode_response();
    bad_readiness_wire[82] = 55;
    assert_eq!(
        TrailTelemetryV1::decode_response(&bad_readiness_wire),
        Err(TrailTelemetryError::InvalidConfigSaveReadiness(55))
    );

    let mut mismatch_wire = TrailTelemetryV1::default().encode_response();
    mismatch_wire[25] = 1;
    assert_eq!(
        TrailTelemetryV1::decode_response(&mismatch_wire),
        Err(TrailTelemetryError::StatusMismatch {
            observer_valid: true,
            status: TrailObserverStatus::StandbyReady,
        })
    );
}

#[test]
fn observer_status_wire_ids_are_contiguous_and_primed_only_on_active() {
    for (idx, status) in TrailObserverStatus::ALL.into_iter().enumerate() {
        assert_eq!(usize::from(status.id()), idx);
        assert_eq!(TrailObserverStatus::from_wire_id(status.id()), Some(status));
        assert!(!status.label().is_empty(), "{status:?} has empty label");
        assert_eq!(
            status.is_primed(),
            status == TrailObserverStatus::PrimedActive
        );
    }
    for (idx, status) in TrailConfigPersistStatus::ALL.into_iter().enumerate() {
        assert_eq!(usize::from(status.id()), idx);
        assert_eq!(
            TrailConfigPersistStatus::from_wire_id(status.id()),
            Some(status)
        );
        assert!(!status.label().is_empty(), "{status:?} has empty label");
    }
    for (idx, readiness) in TrailConfigSaveReadiness::ALL.into_iter().enumerate() {
        assert_eq!(usize::from(readiness.id()), idx);
        assert_eq!(
            TrailConfigSaveReadiness::from_wire_id(readiness.id()),
            Some(readiness)
        );
        assert!(
            !readiness.label().is_empty(),
            "{readiness:?} has empty label"
        );
        assert_eq!(
            readiness.is_parked(),
            readiness == TrailConfigSaveReadiness::ParkedReady
        );
    }
}

#[test]
fn trail_bitmask_methods_and_associated_constants_work_in_const() {
    const MASK: TrailGateMask = TrailGateMask::MODE_ENABLED
        .with(TrailGateMask::RUNNING)
        .with_set(TrailGateMask::TRAIL_FEEL_ACTIVE, true)
        .without(TrailGateMask::RUNNING);
    assert!(MASK.contains(TrailGateMask::MODE_ENABLED));
    assert!(MASK.contains(TrailGateMask::TRAIL_FEEL_ACTIVE));
    assert!(!MASK.contains(TrailGateMask::RUNNING));
    assert!(!TrailGateMask::ALL.is_empty());
    assert!(TrailGateMask::ALL.is_all());
}

#[test]
fn session_info_round_trips_exact_fields_and_crc() {
    let cfg = TrailConfigV1 {
        calibration_id: 77,
        wheel_radius_m: 0.135,
        mass_kg: 90.0,
        torque_constant_nm_per_a: 0.45,
        observer_tau_s: 0.11,
        load_gain_up_deg_per_m_s2: 1.2,
        theta_load_max_up_deg: 4.0,
        ..TrailConfigV1::DEFAULT
    };
    let radius = cfg.wheel_radius_override().expect("explicit wheel radius");
    let torque_constant = cfg
        .torque_constant_override()
        .expect("explicit torque constant");
    let info = TrailSessionInfoV1::from_resolved_config(&cfg, radius, torque_constant);
    let wire = info.encode_response();
    assert_eq!(wire.len(), TrailSessionInfoV1::RESPONSE_BYTES);
    assert_eq!(TrailSessionInfoV1::decode_response(&wire), Ok(info));

    let mut modified = cfg;
    modified.theta_brake_max_deg += 0.5;
    let modified_info =
        TrailSessionInfoV1::from_resolved_config(&modified, radius, torque_constant);
    assert_ne!(modified_info.config_crc32, info.config_crc32);
    assert_ne!(info.config_crc32, ConfigCrc32::from_raw(0x2144_DF1C));
}

#[test]
fn telemetry_packet_round_trips_and_preserves_bit_31_u32_masks() {
    let sample = TrailTelemetryV1 {
        schema_version: TRAIL_TELEMETRY_SCHEMA_VERSION,
        mode: TrailMode::TrailFeel,
        device_time_us: 12_345_678_901,
        imu_seq: 99_100,
        main_seq: 49_550,
        motor_sample_age_ms: 2,
        interval_sample_count: 10,
        observer_status: TrailObserverStatus::PrimedActive,
        config_persist_status: TrailConfigPersistStatus::UnsavedInRam,
        config_save_readiness: TrailConfigSaveReadiness::ParkedReady,
        ride_state_raw: 0x0312,
        gate_mask: TrailGateMask::from_bits(0x8000_009F),
        limit_mask: TrailLimitMask::from_bits(0x8000_0101),
        latched_gate_mask: TrailGateMask::from_bits(0x8000_02BF),
        latched_limit_mask: TrailLimitMask::from_bits(0x8000_03FF),
        v_vesc_m_s: 4.25,
        gyro_axle_rad_s: -0.35,
        v_board_m_s: 4.296_55,
        i_q_meas_a: 28.5,
        a_meas_board_m_s2: 0.12,
        a_free_board_m_s2: 1.95,
        a_load_m_s2: 1.83,
        s_v: 1.0,
        theta_load_active_deg: 1.45,
        setpoint_active_deg: 1.45,
        i_cmd_active_a: 29.0,
        optional_current_a: -1.25,
        source_quality: 0x63,
        a_load_min_m_s2: -0.4,
        a_load_max_m_s2: 2.3,
        i_q_meas_min_a: -5.0,
        i_q_meas_max_a: 35.0,
        theta_load_peak_abs_deg: 2.1,
        experiments_valid_mask: TrailExperimentsMask::HIGH_BIT_DIAG
            | TrailExperimentsMask::IMU_VALID
            | TrailExperimentsMask::RLS_VALID,
        accel_norm_g: 1.02,
        accel_norm_min_g: 0.35,
        f_z_world_mps2: 10.0,
        f_z_world_max_mps2: 19.2,
        slip_imu_mps2: -0.15,
        curvature_grad_rate: 0.42,
        pitch_aided_deg: 2.1,
        roll_aided_deg: -14.5,
        pitch_unaided_deg: 6.4,
        roll_unaided_deg: -8.0,
        rls_k_a_est: 0.088,
        rls_a_rr_est: 0.16,
        rls_k_v_est: 0.0045,
        r_pack_ohm: 0.24,
        r_s_est_ohm: 0.055,
        foc_duty_pred: 0.41,
        learned_mass_kg: 84.5,
    };
    let wire = sample.encode_response();
    assert_eq!(wire.len(), TrailTelemetryV1::RESPONSE_BYTES);
    assert_eq!(wire[25], 1);
    assert_eq!(wire[80], TrailObserverStatus::PrimedActive.id());
    assert_eq!(wire[81], TrailConfigPersistStatus::UnsavedInRam.id());
    assert_eq!(wire[82], TrailConfigSaveReadiness::ParkedReady.id());
    assert_eq!(wire[83], 0x63);
    let decoded = TrailTelemetryV1::decode_response(&wire).expect("valid telemetry");
    assert_eq!(decoded, sample);
    assert_eq!(decoded.gate_mask, TrailGateMask::from_bits(0x8000_009F));
    assert_eq!(decoded.limit_mask, TrailLimitMask::from_bits(0x8000_0101));
    assert_eq!(
        decoded.latched_gate_mask,
        TrailGateMask::from_bits(0x8000_02BF)
    );
    assert_eq!(
        decoded.latched_limit_mask,
        TrailLimitMask::from_bits(0x8000_03FF)
    );
    assert_eq!(
        decoded.experiments_valid_mask,
        TrailExperimentsMask::HIGH_BIT_DIAG
            | TrailExperimentsMask::IMU_VALID
            | TrailExperimentsMask::RLS_VALID
    );
}

#[test]
fn data_recorder_profile_and_trail_tuning_header_round_trip() {
    let req = encode_data_recorder_select_profile(DataRecorderProfile::TrailTuning);
    assert_eq!(req, [101, 41, 1, 5, 1]);
    assert_eq!(
        decode_data_recorder_profile_ack(&req),
        Ok(DataRecorderProfile::TrailTuning)
    );
    assert!(decode_data_recorder_profile_ack(&[101, 41, 1, 0, 1, 0, 3]).is_err());

    let hdr = TrailTuningHeaderV1 {
        sample_count: 1984,
        schema_version: 1,
        sample_size: 31,
        sample_rate_hz: 620,
        decimation: NonZeroU8::new(2).expect("non-zero"),
    };
    let encoded = hdr.encode_response();
    assert_eq!(encoded.len(), TrailTuningHeaderV1::RESPONSE_BYTES);
    assert_eq!(TrailTuningHeaderV1::decode_response(&encoded), Ok(hdr));

    // Zero decimation on the wire is rejected.
    let mut zero_dec = encoded;
    zero_dec[11] = 0;
    assert_eq!(
        TrailTuningHeaderV1::decode_response(&zero_dec),
        Err(TrailTuningHeaderError::InvalidDecimation)
    );

    // Compact header byte 6 = item count (13 != 0x81) is rejected cleanly.
    let mut compact = encoded;
    compact[6] = 13;
    assert_eq!(
        TrailTuningHeaderV1::decode_response(&compact),
        Err(TrailTuningHeaderError::UnexpectedHeader)
    );

    // Invalid sample size is distinguished from wrong slice length.
    let mut bad_sample_size = encoded;
    bad_sample_size[8] = 29;
    assert_eq!(
        TrailTuningHeaderV1::decode_response(&bad_sample_size),
        Err(TrailTuningHeaderError::InvalidSampleSize {
            expected: 31,
            actual: 29,
        })
    );
    assert_eq!(
        TrailTuningHeaderV1::decode_response(&encoded[..4]),
        Err(TrailTuningHeaderError::InvalidLength { actual: 4 })
    );
    assert_eq!(
        DataRecorderProfile::try_from(7).map_err(vesc_protocol::UnknownWireId::get),
        Err(7)
    );
}

#[test]
fn trail_tuning_sample_round_trips_and_enforces_flag_mask_consistency() {
    let telemetry = TrailTelemetryV1 {
        observer_status: TrailObserverStatus::PrimedActive,
        config_persist_status: TrailConfigPersistStatus::UnsavedInRam,
        config_save_readiness: TrailConfigSaveReadiness::ParkedReady,
        gate_mask: TrailGateMask::from_bits(0x8000_00AF),
        limit_mask: TrailLimitMask::from_bits(0x8000_0305),
        v_board_m_s: -6.42,
        i_q_meas_a: 34.84,
        a_load_m_s2: 2.416,
        s_v: 0.987,
        theta_load_active_deg: -2.75,
        setpoint_active_deg: -2.25,
        i_cmd_active_a: 29.50,
        ..TrailTelemetryV1::default()
    };
    let bytes = encode_trail_tuning_sample_from_telemetry(0x0102_0304, &telemetry);
    assert_eq!(bytes.len(), 31);
    let decoded = TrailTuningSampleV1::decode(&bytes).expect("valid trail tuning sample");
    assert_eq!(decoded.timestamp_ticks, 0x0102_0304);
    assert_eq!(decoded.mode, TrailMode::TrailFeel);
    assert!(decoded.observer_valid);
    assert!(decoded.running());
    assert_eq!(decoded.gate_mask, TrailGateMask::from_bits(0x8000_00AF));
    assert_eq!(decoded.limit_mask, TrailLimitMask::from_bits(0x8000_0305));
    assert!((decoded.v_board_m_s - (-6.42)).abs() <= 0.01);
    assert!((decoded.i_q_meas_a - 34.84).abs() <= 0.02);
    assert!((decoded.a_load_m_s2 - 2.416).abs() <= 0.002);
    assert!((decoded.s_v - 0.987).abs() <= 0.001);
    assert!((decoded.theta_load_active_deg - (-2.75)).abs() <= 0.01);
    assert!((decoded.setpoint_active_deg - (-2.25)).abs() <= 0.01);
    assert!((decoded.i_cmd_active_a - 29.50).abs() <= 0.02);

    let mut nonzero_reserved = bytes;
    nonzero_reserved[30] = 1;
    assert!(matches!(
        TrailTuningSampleV1::decode(&nonzero_reserved),
        Err(TrailTelemetryError::InvalidReserved(_))
    ));
    assert!(matches!(
        TrailTuningSampleV1::decode(&bytes[..30]),
        Err(TrailTelemetryError::InvalidLength { .. })
    ));

    // Flag/mask disagreement is rejected.
    let mut mismatched_flags = bytes;
    mismatched_flags[4] &= !FLAG_RUNNING;
    assert_eq!(
        TrailTuningSampleV1::decode(&mismatched_flags),
        Err(TrailTelemetryError::InvalidFlags(mismatched_flags[4]))
    );

    // Legacy v1 recordings with retired shadow bit (0x10) still decode cleanly,
    // while newly encoded samples keep 0x10 clear.
    assert_eq!(bytes[4] & FLAG_LEGACY_SHADOW_ENABLED, 0);
    let mut legacy_shadow_flags = bytes;
    legacy_shadow_flags[4] |= FLAG_LEGACY_SHADOW_ENABLED;
    let decoded_legacy =
        TrailTuningSampleV1::decode(&legacy_shadow_flags).expect("legacy 0x10 flag decodes");
    assert_eq!(decoded_legacy.mode, TrailMode::TrailFeel);
    assert!(decoded_legacy.observer_valid);
    assert!(decoded_legacy.running());

    // Reserved flag bits are rejected.
    let mut reserved_flags = bytes;
    reserved_flags[4] |= 0x20;
    assert_eq!(
        TrailTuningSampleV1::decode(&reserved_flags),
        Err(TrailTelemetryError::InvalidFlags(reserved_flags[4]))
    );

    // Non-finite floats saturate deterministically to zero instead of garbage.
    let non_finite = TrailTuningSampleV1 {
        v_board_m_s: f32::NAN,
        a_load_m_s2: f32::INFINITY,
        i_cmd_active_a: f32::NEG_INFINITY,
        ..TrailTuningSampleV1::default()
    };
    let dec_nf = TrailTuningSampleV1::decode(&non_finite.encode()).expect("valid");
    assert_eq!(dec_nf.v_board_m_s.to_bits(), 0);
    assert_eq!(dec_nf.a_load_m_s2.to_bits(), 0);
    assert_eq!(dec_nf.i_cmd_active_a.to_bits(), 0);
}
