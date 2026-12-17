use super::{
    APPCONF_MAX_LEN, APPCONF_SIGNATURE_LEN, APPCONF_V6_06_LEN, APPCONF_V6_06_SIGNATURE,
    APPCONF_V7_00_LEN, APPCONF_V7_00_SIGNATURE, AppConfError, AppConfFieldSpec, AppConfFieldValue,
    AppConfImage, AppConfImuAhrs, AppConfNoWriteReason, AppConfSchemaVersion, AppConfWireType,
    AppConfWriteMode, AppConfWriteOutcome, COMM_GET_APPCONF, COMM_GET_APPCONF_DEFAULT, COMM_REBOOT,
    COMM_SET_APPCONF, COMM_SET_APPCONF_NO_STORE, DurablePersistenceProof,
};

fn crc32c_castagnoli(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = if (crc & 1) != 0 { 0xFFFF_FFFF_u32 } else { 0 };
            crc = (crc >> 1) ^ (0x82F6_3B78 & mask);
        }
    }
    !crc
}

fn compute_schema_crc32c(fields: &[AppConfFieldSpec]) -> u32 {
    let mut payload = std::vec::Vec::new();
    for spec in fields {
        payload.extend_from_slice(spec.name.as_bytes());
        let (cfg_t, v_tx, names): (u8, u8, &[&str]) = match spec.wire_type {
            AppConfWireType::Double16 { .. } => (1, 7, &[]),
            AppConfWireType::Double32 { .. } => (1, 8, &[]),
            AppConfWireType::Double32Auto => (1, 9, &[]),
            AppConfWireType::U8 => (2, 1, &[]),
            AppConfWireType::I8 => (2, 2, &[]),
            AppConfWireType::U16 => (2, 3, &[]),
            AppConfWireType::I16 => (2, 4, &[]),
            AppConfWireType::U32 => (2, 5, &[]),
            AppConfWireType::I32 => (2, 6, &[]),
            AppConfWireType::Enum { variants } => (4, 0, variants),
            AppConfWireType::Bool => (5, 0, &[]),
            AppConfWireType::Bitfield { bits } => (6, 0, bits),
        };
        payload.extend_from_slice(std::format!("{cfg_t}{v_tx}").as_bytes());
        for label in names {
            payload.extend_from_slice(label.as_bytes());
        }
    }
    crc32c_castagnoli(&payload)
}

fn blank_image(schema: AppConfSchemaVersion, fill: u8) -> AppConfImage {
    let mut raw = [fill; APPCONF_MAX_LEN];
    raw[..APPCONF_SIGNATURE_LEN].copy_from_slice(&schema.signature().to_be_bytes());
    AppConfImage::parse(&raw[..schema.byte_len()]).expect("valid blank image")
}

#[test]
fn wire_constants_and_schema_metadata_match_pinned_versions() {
    assert_eq!(COMM_SET_APPCONF, 16);
    assert_eq!(COMM_GET_APPCONF, 17);
    assert_eq!(COMM_GET_APPCONF_DEFAULT, 18);
    assert_eq!(COMM_REBOOT, 29);
    assert_eq!(COMM_SET_APPCONF_NO_STORE, 149);
    assert_eq!(APPCONF_SIGNATURE_LEN, 4);
    assert_eq!(APPCONF_V6_06_SIGNATURE, 0x7D21_7EB8);
    assert_eq!(APPCONF_V6_06_LEN, 278);
    assert_eq!(APPCONF_V7_00_SIGNATURE, 0x8E19_5E93);
    assert_eq!(APPCONF_V7_00_LEN, 284);
    assert_eq!(APPCONF_MAX_LEN, 284);

    assert_eq!(
        AppConfSchemaVersion::from_signature(APPCONF_V6_06_SIGNATURE),
        Some(AppConfSchemaVersion::V6_06)
    );
    assert_eq!(
        AppConfSchemaVersion::from_signature(APPCONF_V7_00_SIGNATURE),
        Some(AppConfSchemaVersion::V7_00)
    );
    assert_eq!(AppConfSchemaVersion::from_signature(0xDEAD_BEEF), None);

    assert_eq!(
        AppConfSchemaVersion::from_firmware_version(6, 6),
        Some(AppConfSchemaVersion::V6_06)
    );
    assert_eq!(
        AppConfSchemaVersion::from_firmware_version(7, 0),
        Some(AppConfSchemaVersion::V7_00)
    );
    assert_eq!(AppConfSchemaVersion::from_firmware_version(6, 5), None);

    assert_eq!(AppConfSchemaVersion::V6_06.firmware_label(), "6.06");
    assert_eq!(AppConfSchemaVersion::V7_00.firmware_label(), "7.00");
    assert_eq!(std::format!("{}", AppConfSchemaVersion::V6_06), "6.06");
    assert_eq!(std::format!("{}", AppConfSchemaVersion::V7_00), "7.00");
}

#[test]
fn schema_tables_are_contiguous_unique_and_match_crc32c_signatures() {
    for (schema, expected_fields, expected_len, expected_sig, expected_imu_offset) in [
        (
            AppConfSchemaVersion::V6_06,
            119_usize,
            278_usize,
            0x7D21_7EB8_u32,
            226_usize,
        ),
        (
            AppConfSchemaVersion::V7_00,
            121_usize,
            284_usize,
            0x8E19_5E93_u32,
            232_usize,
        ),
    ] {
        let fields = schema.fields();
        assert_eq!(fields.len(), expected_fields);
        assert_eq!(schema.byte_len(), expected_len);
        assert_eq!(schema.signature(), expected_sig);
        assert_eq!(schema.imu_ahrs_offset(), expected_imu_offset);

        let mut cursor = APPCONF_SIGNATURE_LEN;
        let mut names = std::collections::BTreeSet::new();
        for spec in fields {
            assert!(
                names.insert(spec.name),
                "duplicate field name {} in {schema}",
                spec.name
            );
            assert_eq!(
                spec.offset, cursor,
                "gap or overlap at {} in {schema}",
                spec.name
            );
            assert!(spec.byte_len() > 0);
            cursor += spec.byte_len();
        }
        assert_eq!(cursor, expected_len);
        assert_eq!(compute_schema_crc32c(fields), expected_sig);

        let controller_spec = fields
            .iter()
            .find(|spec| spec.name == "controller_id")
            .expect("controller_id present");
        assert_eq!(controller_spec.offset, 4);

        let decay_spec = fields
            .iter()
            .find(|spec| spec.name == "imu_conf.accel_confidence_decay")
            .expect("imu_conf.accel_confidence_decay present");
        assert_eq!(decay_spec.offset, expected_imu_offset);

        let proportional_spec = fields
            .iter()
            .find(|spec| spec.name == "imu_conf.mahony_kp")
            .expect("imu_conf.mahony_kp present");
        assert_eq!(proportional_spec.offset, expected_imu_offset + 4);

        let integral_spec = fields
            .iter()
            .find(|spec| spec.name == "imu_conf.mahony_ki")
            .expect("imu_conf.mahony_ki present");
        assert_eq!(integral_spec.offset, expected_imu_offset + 8);
    }
}

#[test]
fn parse_and_parse_for_schema_reject_invalid_headers_and_lengths() {
    assert_eq!(
        AppConfImage::parse(&[1, 2, 3]),
        Err(AppConfError::TruncatedSignature { actual: 3 })
    );
    assert_eq!(
        AppConfImage::parse(&[0x12, 0x34, 0x56, 0x78]),
        Err(AppConfError::UnknownSignature {
            signature: 0x1234_5678
        })
    );

    let v6 = blank_image(AppConfSchemaVersion::V6_06, 0xAA);
    let mut with_trailing = std::vec::Vec::from(v6.as_bytes());
    with_trailing.push(0x00);
    assert_eq!(
        AppConfImage::parse(&with_trailing),
        Err(AppConfError::InvalidLength {
            expected: APPCONF_V6_06_LEN,
            actual: APPCONF_V6_06_LEN + 1,
        })
    );
    assert_eq!(
        AppConfImage::parse(&v6.as_bytes()[..APPCONF_V6_06_LEN - 1]),
        Err(AppConfError::InvalidLength {
            expected: APPCONF_V6_06_LEN,
            actual: APPCONF_V6_06_LEN - 1,
        })
    );
    assert_eq!(
        AppConfImage::parse_for_schema(AppConfSchemaVersion::V7_00, v6.as_bytes()),
        Err(AppConfError::SchemaMismatch {
            expected: AppConfSchemaVersion::V7_00,
            actual_signature: APPCONF_V6_06_SIGNATURE,
        })
    );
    assert_eq!(
        AppConfImage::parse_for_schema(AppConfSchemaVersion::V6_06, v6.as_bytes()),
        Ok(v6)
    );
}

#[test]
fn parse_get_reply_accepts_get_and_default_replies_only() {
    let v7 = blank_image(AppConfSchemaVersion::V7_00, 0x55);
    for cmd in [COMM_GET_APPCONF, COMM_GET_APPCONF_DEFAULT] {
        let mut packet = std::vec![cmd];
        packet.extend_from_slice(v7.as_bytes());
        assert_eq!(AppConfImage::parse_get_reply(&packet), Ok(v7));
    }

    assert_eq!(
        AppConfImage::parse_get_reply(&[]),
        Err(AppConfError::InvalidLength {
            expected: 5,
            actual: 0
        })
    );
    let mut wrong_cmd = std::vec![COMM_SET_APPCONF];
    wrong_cmd.extend_from_slice(v7.as_bytes());
    assert_eq!(
        AppConfImage::parse_get_reply(&wrong_cmd),
        Err(AppConfError::UnexpectedGetReplyCommand {
            actual: COMM_SET_APPCONF
        })
    );
}

#[test]
fn partial_patch_preserves_all_other_bytes_and_rolls_back_atomically() {
    let mut img = blank_image(AppConfSchemaVersion::V6_06, 0xA5);
    let before = img.as_bytes().to_vec();
    assert_eq!(img.controller_id(), 0xA5);

    img.set_controller_id(42);
    assert_eq!(img.controller_id(), 42);
    assert_eq!(
        img.get_field("controller_id"),
        Ok(AppConfFieldValue::U8(42))
    );
    for (idx, (&a, &b)) in img.as_bytes().iter().zip(before.iter()).enumerate() {
        if idx == 4 {
            assert_eq!(a, 42);
        } else {
            assert_eq!(a, b, "byte {idx} mutated unexpectedly");
        }
    }

    let snapshot = img;
    let err = img.apply_patch([
        ("timeout_msec", AppConfFieldValue::U32(2_500)),
        ("app_to_use", AppConfFieldValue::Enum(250)),
    ]);
    assert_eq!(
        err,
        Err(AppConfError::EnumOutOfRange {
            field: "app_to_use",
            value: 250,
            variant_count: 11,
        })
    );
    assert_eq!(img, snapshot, "failed patch must leave image untouched");

    img.apply_patch([
        ("timeout_msec", AppConfFieldValue::U32(2_500)),
        ("shutdown_mode", AppConfFieldValue::Enum(3)),
        ("app_ppm_conf.multi_esc", AppConfFieldValue::Bool(true)),
        ("app_adc_conf.voltage_start", AppConfFieldValue::Float(0.25)),
        ("timeout_brake_current", AppConfFieldValue::Float(12.5)),
    ])
    .expect("valid atomic patch");

    assert_eq!(
        img.get_field("timeout_msec"),
        Ok(AppConfFieldValue::U32(2_500))
    );
    assert_eq!(
        img.get_field("shutdown_mode"),
        Ok(AppConfFieldValue::Enum(3))
    );
    assert_eq!(
        img.get_field("app_ppm_conf.multi_esc"),
        Ok(AppConfFieldValue::Bool(true))
    );
    assert_eq!(
        img.get_field("app_adc_conf.voltage_start"),
        Ok(AppConfFieldValue::Float(0.25))
    );
    assert_eq!(
        img.get_field("timeout_brake_current"),
        Ok(AppConfFieldValue::Float(12.5))
    );
}

#[test]
fn imu_ahrs_and_field_validation_enforce_bounds_and_finiteness() {
    assert_eq!(
        AppConfImuAhrs::new(f32::NAN, 0.2, 0.0),
        Err(AppConfError::NonFiniteFloat {
            field: "imu_conf.accel_confidence_decay"
        })
    );
    assert_eq!(
        AppConfImuAhrs::new(1.0, f32::INFINITY, 0.0),
        Err(AppConfError::NonFiniteFloat {
            field: "imu_conf.mahony_kp"
        })
    );
    assert_eq!(
        AppConfImuAhrs::new(1.0, 0.2, f32::NEG_INFINITY),
        Err(AppConfError::NonFiniteFloat {
            field: "imu_conf.mahony_ki"
        })
    );

    let mut img = blank_image(AppConfSchemaVersion::V7_00, 0x00);
    let ahrs = AppConfImuAhrs::new(1.0, 0.2, 0.001).expect("finite ahrs");
    img.set_imu_ahrs(ahrs).expect("write ahrs");
    assert_eq!(img.imu_ahrs(), ahrs);
    assert_eq!(
        img.get_field("imu_conf.accel_confidence_decay"),
        Ok(AppConfFieldValue::Float(1.0))
    );
    assert_eq!(
        img.get_field("imu_conf.mahony_kp"),
        Ok(AppConfFieldValue::Float(0.2))
    );
    assert_eq!(
        img.get_field("imu_conf.mahony_ki"),
        Ok(AppConfFieldValue::Float(0.001))
    );

    let invalid_ahrs = AppConfImuAhrs {
        accel_confidence_decay: 0.5,
        mahony_kp: f32::NAN,
        mahony_ki: 0.01,
    };
    let before = img;
    assert_eq!(
        img.set_imu_ahrs(invalid_ahrs),
        Err(AppConfError::NonFiniteFloat {
            field: "imu_conf.mahony_kp"
        })
    );
    assert_eq!(img, before);

    assert_eq!(
        img.set_field("controller_id", AppConfFieldValue::U16(1)),
        Err(AppConfError::TypeMismatch {
            field: "controller_id"
        })
    );
    assert_eq!(
        img.set_field("unknown_field_xyz", AppConfFieldValue::U8(1)),
        Err(AppConfError::UnknownField)
    );
    assert_eq!(
        img.set_field(
            "app_adc_conf.voltage_start",
            AppConfFieldValue::Float(100.0)
        ),
        Err(AppConfError::ScaledFloatOutOfRange {
            field: "app_adc_conf.voltage_start"
        })
    );

    let mut bad_bool = blank_image(AppConfSchemaVersion::V6_06, 0x02);
    assert_eq!(
        bad_bool.get_field("app_ppm_conf.multi_esc"),
        Err(AppConfError::InvalidBoolValue {
            field: "app_ppm_conf.multi_esc",
            value: 2
        })
    );
    bad_bool
        .set_field("app_ppm_conf.multi_esc", AppConfFieldValue::Bool(false))
        .expect("canonical bool");
    assert_eq!(
        bad_bool.get_field("app_ppm_conf.multi_esc"),
        Ok(AppConfFieldValue::Bool(false))
    );
}

#[test]
fn set_commands_ack_and_persistence_proof_enforce_durability_boundary() {
    let expected = blank_image(AppConfSchemaVersion::V6_06, 0x11);
    let mut packet = [0_u8; APPCONF_MAX_LEN + 1];
    let written = expected
        .encode_set_command(AppConfWriteMode::Store, &mut packet)
        .expect("encode store");
    assert_eq!(written, APPCONF_V6_06_LEN + 1);
    assert_eq!(packet[0], COMM_SET_APPCONF);
    assert_eq!(&packet[1..written], expected.as_bytes());

    let mut short = [0xCC_u8; 10];
    assert_eq!(
        expected.encode_set_command(AppConfWriteMode::NoStore, &mut short),
        Err(AppConfError::OutputBufferTooShort {
            available: 10,
            required: APPCONF_V6_06_LEN + 1,
        })
    );
    assert!(short.iter().all(|&b| b == 0xCC));

    assert_eq!(
        AppConfImage::validate_set_ack(AppConfWriteMode::Store, &[COMM_SET_APPCONF]),
        Ok(())
    );
    assert_eq!(
        AppConfImage::validate_set_ack(AppConfWriteMode::NoStore, &[COMM_SET_APPCONF_NO_STORE]),
        Ok(())
    );
    assert_eq!(
        AppConfImage::validate_set_ack(AppConfWriteMode::Store, &[COMM_SET_APPCONF_NO_STORE]),
        Err(AppConfError::UnexpectedCommand {
            expected: COMM_SET_APPCONF,
            actual: COMM_SET_APPCONF_NO_STORE,
        })
    );
    assert_eq!(
        AppConfImage::validate_set_ack(AppConfWriteMode::Store, &[COMM_SET_APPCONF, 0]),
        Err(AppConfError::InvalidLength {
            expected: 1,
            actual: 2
        })
    );

    let mut different = expected;
    different.set_controller_id(99);
    assert_eq!(
        DurablePersistenceProof::verify_post_reboot(&expected, &different),
        Err(AppConfError::PostRebootMismatch)
    );

    let other_schema = blank_image(AppConfSchemaVersion::V7_00, 0x11);
    assert_eq!(
        DurablePersistenceProof::verify_post_reboot(&expected, &other_schema),
        Err(AppConfError::SchemaMismatch {
            expected: AppConfSchemaVersion::V6_06,
            actual_signature: APPCONF_V7_00_SIGNATURE,
        })
    );

    let proof = DurablePersistenceProof::verify_post_reboot(&expected, &expected)
        .expect("identical post-reboot readback proves durability");
    assert_eq!(proof.schema(), AppConfSchemaVersion::V6_06);

    assert!(
        !AppConfWriteOutcome::NoWrite {
            reason: AppConfNoWriteReason::AlreadyMatches
        }
        .is_durably_verified()
    );
    assert!(
        !AppConfWriteOutcome::LiveAccepted {
            live_readback_verified: true
        }
        .is_durably_verified()
    );
    assert!(
        !AppConfWriteOutcome::StoreRequested {
            live_readback_verified: true
        }
        .is_durably_verified()
    );
    assert!(AppConfWriteOutcome::DurableVerified { proof }.is_durably_verified());
}
