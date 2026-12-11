use super::*;

#[test]
fn trail_config_v1_round_trips_and_fits_eeprom_budget() {
    const { assert!(TrailConfigV1::BYTES <= TRAIL_CONFIG_MAX_BYTES) };
    let cfg = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        gains_enable: true,
        unloaded_spinup_cap_enable: true,
        airborne_iq_cap_enable: true,
        early_hv_pushback_enable: true,
        calibration_id: 42,
        wheel_radius_m: 0.135,
        mass_kg: 92.5,
        torque_constant_nm_per_a: 0.42,
        rolling_resistance_accel_m_s2: 0.22,
        aero_drag_coeff_n_per_mps2: 0.15,
        observer_tau_s: 0.14,
        load_gain_up_deg_per_m_s2: 1.1,
        load_velocity_damping_deg_per_m_s: 0.25,
        load_deadband_m_s2: 0.3,
        theta_load_max_up_deg: 4.5,
        theta_load_rate_deg_per_s: 15.0,
        theta_load_release_rate_deg_per_s: 20.0,
        min_speed_m_s: 0.6,
        load_gain_down_deg_per_m_s2: 0.65,
        load_bump_gain_deg_per_m_s2: 0.55,
        theta_load_max_down_deg: 3.2,
        theta_load_reversal_boost: 1.75,
        load_speed_boost: 0.25,
        load_steep_ramp: 0.3,
        ..TrailConfigV1::DEFAULT
    };
    assert_eq!(
        cfg.flags(),
        TrailConfigFlags::GAINS_ENABLE
            | TrailConfigFlags::UNLOADED_SPINUP_CAP_ENABLE
            | TrailConfigFlags::AIRBORNE_IQ_CAP_ENABLE
            | TrailConfigFlags::EARLY_HV_PUSHBACK_ENABLE
    );
    let encoded = cfg.encode();
    assert_eq!(TrailConfigV1::decode(&encoded), Ok(cfg));
}

#[test]
fn trail_config_flags_cover_all_seven_active_bits_and_v3_rejects_other_versions() {
    assert_eq!(
        TrailConfigFlags::try_from(0xFE),
        Ok(TrailConfigFlags::GAINS_ENABLE
            | TrailConfigFlags::UNLOADED_SPINUP_CAP_ENABLE
            | TrailConfigFlags::AIRBORNE_IQ_CAP_ENABLE
            | TrailConfigFlags::EARLY_HV_PUSHBACK_ENABLE
            | TrailConfigFlags::AIDED_AHRS_ENABLE
            | TrailConfigFlags::SLIP_TC_ENABLE
            | TrailConfigFlags::AUTO_CALIBRATE_KA_ENABLE)
    );
    assert_eq!(
        TrailConfigFlags::try_from(0x01),
        Err(TrailConfigError::InvalidFlags(0x01))
    );

    let mut old_ver = TrailConfigV1::DEFAULT.encode();
    old_ver[4..6].copy_from_slice(&2_u16.to_le_bytes());
    let crc = crc32_ieee(&old_ver[..TrailConfigV1::BYTES - 4]);
    old_ver[TrailConfigV1::BYTES - 4..].copy_from_slice(&crc.to_le_bytes());
    assert_eq!(
        TrailConfigV1::decode(&old_ver),
        Err(TrailConfigError::UnsupportedVersion(2))
    );
}

#[test]
fn wheel_radius_m_defaults_to_auto_and_validates_zero_or_in_range_overrides() {
    assert_eq!(TrailConfigV1::VERSION, 3);
    assert_eq!(TrailConfigV1::BYTES, 184);
    assert_eq!(
        TrailConfigV1::DEFAULT.wheel_radius_m.to_bits(),
        0.0_f32.to_bits()
    );
    assert!(TrailConfigV1::DEFAULT.validate().is_ok());
    assert_eq!(
        TrailConfigV1::decode(&TrailConfigV1::DEFAULT.encode()),
        Ok(TrailConfigV1::DEFAULT)
    );

    for valid_radius in [0.0_f32, 0.05, 0.133, 0.50] {
        let cfg = TrailConfigV1 {
            wheel_radius_m: valid_radius,
            ..TrailConfigV1::DEFAULT
        };
        assert!(
            cfg.validate().is_ok(),
            "expected valid radius {valid_radius}"
        );
        assert_eq!(TrailConfigV1::decode(&cfg.encode()), Ok(cfg));
    }

    for invalid_radius in [-0.0_f32, -0.1, -1.0e-5, 0.04, 0.51, f32::NAN, f32::INFINITY] {
        let cfg = TrailConfigV1 {
            wheel_radius_m: invalid_radius,
            ..TrailConfigV1::DEFAULT
        };
        assert_eq!(
            cfg.validate(),
            Err(TrailConfigError::OutOfRangeParameter(
                TrailConfigField::WheelRadiusM
            )),
            "expected rejection for radius {invalid_radius:?}"
        );
    }
    assert_eq!(
        TrailConfigV1 {
            torque_constant_nm_per_a: -0.0,
            ..TrailConfigV1::DEFAULT
        }
        .validate(),
        Err(TrailConfigError::OutOfRangeParameter(
            TrailConfigField::TorqueConstantNmPerA
        ))
    );
}

#[test]
fn guard_flags_encode_expected_bits_and_reject_reserved_bits() {
    for (idx, cfg) in [
        TrailConfigV1 {
            unloaded_spinup_cap_enable: true,
            ..TrailConfigV1::DEFAULT
        },
        TrailConfigV1 {
            airborne_iq_cap_enable: true,
            ..TrailConfigV1::DEFAULT
        },
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            ..TrailConfigV1::DEFAULT
        },
        TrailConfigV1 {
            aided_ahrs_enable: true,
            ..TrailConfigV1::DEFAULT
        },
        TrailConfigV1 {
            slip_tc_enable: true,
            ..TrailConfigV1::DEFAULT
        },
        TrailConfigV1 {
            auto_calibrate_ka_enable: true,
            ..TrailConfigV1::DEFAULT
        },
    ]
    .into_iter()
    .enumerate()
    {
        let encoded = cfg.encode();
        assert_eq!(
            encoded[7],
            (1_u8 << (idx + 2)) | TrailConfigFlags::GAINS_ENABLE.bits()
        );
        assert_eq!(TrailConfigV1::decode(&encoded), Ok(cfg));
    }

    assert_eq!(
        TrailConfigV1::DEFAULT.encode()[7],
        TrailConfigFlags::GAINS_ENABLE.bits()
    );
}

#[test]
fn shaping_fields_validate_exact_bounds() {
    let valid_cases = [
        TrailConfigV1 {
            load_gain_down_deg_per_m_s2: 10.0,
            load_bump_gain_deg_per_m_s2: 6.0,
            theta_load_max_down_deg: 15.0,
            theta_load_reversal_boost: 4.0,
            load_speed_boost: -0.5,
            load_steep_ramp: 1.0,
            ..TrailConfigV1::DEFAULT
        },
        TrailConfigV1 {
            load_speed_boost: 1.0,
            ..TrailConfigV1::DEFAULT
        },
    ];
    for cfg in valid_cases {
        assert!(cfg.validate().is_ok());
        assert_eq!(TrailConfigV1::decode(&cfg.encode()), Ok(cfg));
    }

    let invalid_cases = [
        (
            TrailConfigV1 {
                load_gain_down_deg_per_m_s2: -0.1,
                ..TrailConfigV1::DEFAULT
            },
            TrailConfigField::LoadGainDownDegPerMS2,
        ),
        (
            TrailConfigV1 {
                load_bump_gain_deg_per_m_s2: 6.1,
                ..TrailConfigV1::DEFAULT
            },
            TrailConfigField::LoadBumpGainDegPerMS2,
        ),
        (
            TrailConfigV1 {
                theta_load_max_down_deg: 15.1,
                ..TrailConfigV1::DEFAULT
            },
            TrailConfigField::ThetaLoadMaxDownDeg,
        ),
        (
            TrailConfigV1 {
                theta_load_reversal_boost: 0.99,
                ..TrailConfigV1::DEFAULT
            },
            TrailConfigField::ThetaLoadReversalBoost,
        ),
        (
            TrailConfigV1 {
                load_speed_boost: -0.51,
                ..TrailConfigV1::DEFAULT
            },
            TrailConfigField::LoadSpeedBoost,
        ),
        (
            TrailConfigV1 {
                load_steep_ramp: 1.01,
                ..TrailConfigV1::DEFAULT
            },
            TrailConfigField::LoadSteepRamp,
        ),
    ];
    for (cfg, field) in invalid_cases {
        assert_eq!(
            cfg.validate(),
            Err(TrailConfigError::OutOfRangeParameter(field))
        );
    }
}

#[test]
fn torque_constant_newtype_enforces_valid_bounds() {
    assert!(TorqueConstant::try_new(0.0).is_none());
    assert!(TorqueConstant::try_new(-0.0).is_none());
    assert!(TorqueConstant::try_new(0.049).is_none());
    assert!(TorqueConstant::try_new(5.01).is_none());
    assert!(TorqueConstant::try_new(f32::NAN).is_none());
    assert!(TorqueConstant::try_new(f32::INFINITY).is_none());

    let low = TorqueConstant::try_new(TorqueConstant::MIN_NM_PER_A).expect("min K_t");
    let high = TorqueConstant::try_new(TorqueConstant::MAX_NM_PER_A).expect("max K_t");
    assert!((low.as_nm_per_a() - 0.05).abs() < 1e-6);
    assert!((high.as_nm_per_a() - 5.0).abs() < 1e-6);
    assert!((TorqueConstant::DEFAULT.as_nm_per_a() - 0.6075).abs() < 1e-6);
}

#[test]
fn corrupt_crc_bad_magic_and_out_of_range_floats_are_rejected() {
    let mut encoded = TrailConfigV1::DEFAULT.encode();
    encoded[TrailConfigV1::BYTES - 1] ^= 0xff;
    assert!(matches!(
        TrailConfigV1::decode(&encoded),
        Err(TrailConfigError::CrcMismatch { .. })
    ));

    let mut bad_magic = TrailConfigV1::DEFAULT.encode();
    bad_magic[0] ^= 0x01;
    assert!(matches!(
        TrailConfigV1::decode(&bad_magic),
        Err(TrailConfigError::InvalidMagic(_))
    ));

    let invalid_nan = TrailConfigV1 {
        load_gain_up_deg_per_m_s2: f32::NAN,
        ..TrailConfigV1::DEFAULT
    };
    assert_eq!(
        invalid_nan.validate(),
        Err(TrailConfigError::OutOfRangeParameter(
            TrailConfigField::LoadGainUpDegPerMS2
        ))
    );

    let invalid_kt = TrailConfigV1 {
        torque_constant_nm_per_a: 0.01,
        ..TrailConfigV1::DEFAULT
    };
    assert_eq!(
        invalid_kt.validate(),
        Err(TrailConfigError::OutOfRangeParameter(
            TrailConfigField::TorqueConstantNmPerA
        ))
    );

    let invalid_combined_ff = TrailConfigV1 {
        ff_load_gain: 0.35,
        ff_hit_gain: 0.30,
        ..TrailConfigV1::DEFAULT
    };
    assert_eq!(
        invalid_combined_ff.validate(),
        Err(TrailConfigError::OutOfRangeParameter(
            TrailConfigField::CombinedFeedforwardGain
        ))
    );

    // Erased EEPROM is rejected on magic immediately without matching CRC.
    assert_eq!(
        TrailConfigV1::decode(&[0xff; TrailConfigV1::BYTES]),
        Err(TrailConfigError::InvalidMagic(0xffff_ffff))
    );
}

#[test]
fn request_and_response_frames_round_trip() {
    assert_eq!(encode_get_trail_config_request(), [101, 44]);
    let cfg = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        calibration_id: 7,
        ..TrailConfigV1::DEFAULT
    };
    let set_req = encode_set_trail_config_request(&cfg);
    assert_eq!(&set_req[..2], &[101, 45]);
    assert_eq!(TrailConfigV1::decode(&set_req[2..]), Ok(cfg));

    let mut get_resp = encode_get_trail_config_response(&cfg);
    assert_eq!(decode_get_trail_config_response(&get_resp), Ok(cfg));

    get_resp[0] = 99;
    assert_eq!(
        decode_get_trail_config_response(&get_resp),
        Err(TrailConfigError::Frame(
            FixedAppDataRequestError::PackageId { value: 99 }
        ))
    );
    get_resp[0] = FLOAT_OUT_BOY_PACKAGE_ID;
    get_resp[1] = 12;
    assert_eq!(
        decode_get_trail_config_response(&get_resp),
        Err(TrailConfigError::Frame(FixedAppDataRequestError::Command {
            value: 12
        }))
    );

    let set_resp =
        encode_set_trail_config_response(TrailConfigAckStatus::AppliedAndPersisted, &cfg);
    assert_eq!(
        decode_set_trail_config_response(&set_resp),
        Ok((TrailConfigAckStatus::AppliedAndPersisted, cfg))
    );
}

#[test]
fn decode_persisted_migrates_legacy_shadow_flag_and_retired_modes_without_failing_closed() {
    let base = TrailConfigV1 {
        unloaded_spinup_cap_enable: true,
        mass_kg: 92.5,
        calibration_id: 42,
        ..TrailConfigV1::DEFAULT
    };

    let mut with_shadow = base.encode();
    with_shadow[7] |= 0x01;
    let crc = crc32_ieee(&with_shadow[..TrailConfigV1::BYTES - 4]);
    with_shadow[TrailConfigV1::BYTES - 4..].copy_from_slice(&crc.to_le_bytes());

    assert_eq!(
        TrailConfigV1::decode(&with_shadow),
        Err(TrailConfigError::InvalidFlags(base.flags().bits() | 0x01))
    );
    assert_eq!(TrailConfigV1::decode_persisted(&with_shadow), Ok(base));

    for legacy_mode in [0_u8, 1_u8] {
        let mut legacy = base.encode();
        legacy[6] = legacy_mode;
        legacy[7] |= 0x01;
        let crc = crc32_ieee(&legacy[..TrailConfigV1::BYTES - 4]);
        legacy[TrailConfigV1::BYTES - 4..].copy_from_slice(&crc.to_le_bytes());

        assert_eq!(
            TrailConfigV1::decode(&legacy),
            Err(TrailConfigError::InvalidMode(legacy_mode))
        );
        let migrated = TrailConfigV1::decode_persisted(&legacy).expect("legacy v3 EEPROM migrates");
        assert_eq!(migrated.mode, TrailMode::TrailFeel);
        assert!(!migrated.gains_enable);
        assert_eq!(
            migrated.load_gain_up_deg_per_m_s2.to_bits(),
            0.0_f32.to_bits()
        );
        assert_eq!(migrated.mass_kg.to_bits(), 92.5_f32.to_bits());
        assert_eq!(migrated.calibration_id, 42);
        assert!(migrated.unloaded_spinup_cap_enable);
    }
}

#[test]
fn decode_set_payload_supports_legacy_and_explicit_write_modes() {
    let cfg = TrailConfigV1::DEFAULT;
    assert_eq!(
        TrailConfigV1::decode_set_payload(&cfg.encode()),
        Ok((cfg, TrailConfigWriteMode::ApplyAndDeferPersist))
    );

    let ram_pkt =
        encode_set_trail_config_with_mode_request(&cfg, TrailConfigWriteMode::ApplyInMemoryOnly);
    assert_eq!(ram_pkt.len(), TrailConfigV1::SET_WITH_MODE_REQUEST_BYTES);
    assert_eq!(
        TrailConfigV1::decode_set_payload(&ram_pkt[2..]),
        Ok((cfg, TrailConfigWriteMode::ApplyInMemoryOnly))
    );

    let save_pkt =
        encode_set_trail_config_with_mode_request(&cfg, TrailConfigWriteMode::SaveWhenParked);
    assert_eq!(
        TrailConfigV1::decode_set_payload(&save_pkt[2..]),
        Ok((cfg, TrailConfigWriteMode::SaveWhenParked))
    );

    let defer_pkt =
        encode_set_trail_config_with_mode_request(&cfg, TrailConfigWriteMode::ApplyAndDeferPersist);
    assert_eq!(
        TrailConfigV1::decode_set_payload(&defer_pkt[2..]),
        Ok((cfg, TrailConfigWriteMode::ApplyAndDeferPersist))
    );

    let mut bad_mode = save_pkt;
    bad_mode[TrailConfigV1::SET_WITH_MODE_REQUEST_BYTES - 1] = 3;
    assert_eq!(
        TrailConfigV1::decode_set_payload(&bad_mode[2..]),
        Err(TrailConfigError::InvalidWriteMode(3))
    );
}
