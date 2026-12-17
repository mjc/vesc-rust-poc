#![cfg(not(target_arch = "arm"))]
#![allow(clippy::cast_possible_truncation)]
//! Property-based tests for `vesc_protocol::appconf` schema parsing, partial-update
//! byte preservation, atomic patch rollback, and post-reboot durability proofs.

use proptest::prelude::*;
use proptest::test_runner::TestCaseError;
use vesc_protocol::appconf::{
    APPCONF_SIGNATURE_LEN, AppConfError, AppConfFieldSpec, AppConfFieldValue, AppConfImage,
    AppConfImuAhrs, AppConfNoWriteReason, AppConfSchemaVersion, AppConfWireType, AppConfWriteMode,
    AppConfWriteOutcome, COMM_GET_APPCONF, COMM_GET_APPCONF_DEFAULT, COMM_SET_APPCONF,
    COMM_SET_APPCONF_NO_STORE, DurablePersistenceProof,
};

fn ok_or_fail<T, E: core::fmt::Debug>(res: Result<T, E>) -> Result<T, TestCaseError> {
    res.map_err(|err| TestCaseError::fail(format!("{err:?}")))
}

fn prop_config() -> ProptestConfig {
    ProptestConfig {
        cases: 192,
        failure_persistence: None,
        ..ProptestConfig::default()
    }
}

fn arb_schema() -> impl Strategy<Value = AppConfSchemaVersion> {
    prop_oneof![
        Just(AppConfSchemaVersion::V6_06),
        Just(AppConfSchemaVersion::V7_00),
    ]
}

fn arb_write_mode() -> impl Strategy<Value = AppConfWriteMode> {
    prop_oneof![
        Just(AppConfWriteMode::NoStore),
        Just(AppConfWriteMode::Store),
    ]
}

fn arb_image_with_payload(schema: AppConfSchemaVersion) -> impl Strategy<Value = AppConfImage> {
    let payload_len = schema.byte_len() - APPCONF_SIGNATURE_LEN;
    proptest::collection::vec(any::<u8>(), payload_len..=payload_len).prop_map(move |payload| {
        let mut raw = Vec::with_capacity(schema.byte_len());
        raw.extend_from_slice(&schema.signature().to_be_bytes());
        raw.extend_from_slice(&payload);
        AppConfImage::parse(&raw).expect("exact schema length and signature")
    })
}

fn arb_valid_value_for_spec(spec: &AppConfFieldSpec) -> BoxedStrategy<AppConfFieldValue> {
    match spec.wire_type {
        AppConfWireType::U8 => any::<u8>().prop_map(AppConfFieldValue::U8).boxed(),
        AppConfWireType::I8 => any::<i8>().prop_map(AppConfFieldValue::I8).boxed(),
        AppConfWireType::U16 => any::<u16>().prop_map(AppConfFieldValue::U16).boxed(),
        AppConfWireType::I16 => any::<i16>().prop_map(AppConfFieldValue::I16).boxed(),
        AppConfWireType::U32 => any::<u32>().prop_map(AppConfFieldValue::U32).boxed(),
        AppConfWireType::I32 => any::<i32>().prop_map(AppConfFieldValue::I32).boxed(),
        AppConfWireType::Bool => any::<bool>().prop_map(AppConfFieldValue::Bool).boxed(),
        AppConfWireType::Enum { variants } => (0..variants.len())
            .prop_map(|idx| AppConfFieldValue::Enum(u8::try_from(idx).expect("enum < 256")))
            .boxed(),
        AppConfWireType::Bitfield { .. } => {
            any::<u8>().prop_map(AppConfFieldValue::Bitfield).boxed()
        }
        AppConfWireType::Double16 { scale } => (-32_767_i16..=32_767_i16)
            .prop_map(move |raw| AppConfFieldValue::Float((f64::from(raw) / scale) as f32))
            .boxed(),
        AppConfWireType::Double32 { scale } => (-2_000_000_000_i32..=2_000_000_000_i32)
            .prop_map(move |raw| AppConfFieldValue::Float((f64::from(raw) / scale) as f32))
            .boxed(),
        AppConfWireType::Double32Auto => any::<u32>()
            .prop_filter_map("finite f32", |bits| {
                let value = f32::from_bits(bits);
                value.is_finite().then_some(AppConfFieldValue::Float(value))
            })
            .boxed(),
    }
}

fn arb_schema_image_and_field_update()
-> impl Strategy<Value = (AppConfImage, usize, AppConfFieldValue)> {
    arb_schema().prop_flat_map(|schema| {
        let field_count = schema.fields().len();
        (arb_image_with_payload(schema), 0..field_count).prop_flat_map(move |(image, field_idx)| {
            let spec = &schema.fields()[field_idx];
            arb_valid_value_for_spec(spec).prop_map(move |value| (image, field_idx, value))
        })
    })
}

proptest! {
    #![proptest_config(prop_config())]

    #[test]
    fn arbitrary_bytes_never_panic_on_parse_get_or_ack(
        bytes in proptest::collection::vec(any::<u8>(), 0..=320),
        expected_schema in arb_schema(),
        mode in arb_write_mode(),
    ) {
        let parsed = AppConfImage::parse(&bytes);
        if bytes.len() < APPCONF_SIGNATURE_LEN {
            prop_assert_eq!(
                parsed,
                Err(AppConfError::TruncatedSignature { actual: bytes.len() })
            );
        } else {
            let sig = u32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
            match AppConfSchemaVersion::from_signature(sig) {
                None => {
                    prop_assert_eq!(parsed, Err(AppConfError::UnknownSignature { signature: sig }));
                }
                Some(schema) if bytes.len() != schema.byte_len() => {
                    prop_assert_eq!(
                        parsed,
                        Err(AppConfError::InvalidLength {
                            expected: schema.byte_len(),
                            actual: bytes.len(),
                        })
                    );
                }
                Some(schema) => {
                    let img = ok_or_fail(parsed)?;
                    prop_assert_eq!(img.schema(), schema);
                    prop_assert_eq!(img.as_bytes(), bytes.as_slice());
                    let _ = img.imu_ahrs();
                    for spec in schema.fields() {
                        let _ = img.get_field(spec.name);
                    }
                }
            }
        }

        let _ = AppConfImage::parse_for_schema(expected_schema, &bytes);
        let _ = AppConfImage::parse_get_reply(&bytes);

        let ack_res = AppConfImage::validate_set_ack(mode, &bytes);
        let expected_cmd = mode.command_id();
        if bytes.as_slice() == [expected_cmd] {
            prop_assert_eq!(ack_res, Ok(()));
        } else {
            prop_assert!(ack_res.is_err());
        }
    }

    #[test]
    fn get_reply_round_trips_both_commands_and_schemas(
        use_default_cmd in any::<bool>(),
        image in arb_schema().prop_flat_map(arb_image_with_payload),
    ) {
        let cmd = if use_default_cmd {
            COMM_GET_APPCONF_DEFAULT
        } else {
            COMM_GET_APPCONF
        };
        let mut reply = Vec::with_capacity(1 + image.as_bytes().len());
        reply.push(cmd);
        reply.extend_from_slice(image.as_bytes());
        let decoded = ok_or_fail(AppConfImage::parse_get_reply(&reply))?;
        prop_assert_eq!(decoded, image);
    }

    #[test]
    fn partial_patch_preserves_every_non_target_byte_across_all_fields(
        (mut image, field_idx, value) in arb_schema_image_and_field_update()
    ) {
        let before = image.as_bytes().to_vec();
        let spec = &image.schema().fields()[field_idx];
        let start = spec.offset;
        let end = start + spec.byte_len();

        ok_or_fail(image.set_field(spec.name, value))?;
        let after = image.as_bytes();
        prop_assert_eq!(after.len(), before.len());
        prop_assert_eq!(&after[..start], &before[..start]);
        prop_assert_eq!(&after[end..], &before[end..]);

        let read_back = ok_or_fail(image.get_field(spec.name))?;
        match (spec.wire_type, value, read_back) {
            (
                AppConfWireType::Double16 { scale } | AppConfWireType::Double32 { scale },
                AppConfFieldValue::Float(expected),
                AppConfFieldValue::Float(actual),
            ) => {
                let tol = (1.0_f64 / scale) as f32 + expected.abs() * 1e-5_f32 + 1e-6_f32;
                prop_assert!((actual - expected).abs() <= tol);
            }
            (AppConfWireType::Double32Auto, AppConfFieldValue::Float(expected), AppConfFieldValue::Float(actual)) => {
                if expected.abs() < 1.5e-38_f32 {
                    prop_assert_eq!(actual.to_bits(), 0.0_f32.to_bits());
                } else {
                    prop_assert_eq!(actual.to_bits(), expected.to_bits());
                }
            }
            _ => prop_assert_eq!(read_back, value),
        }
    }

    #[test]
    fn atomic_patch_rolls_back_on_invalid_update(
        schema in arb_schema(),
        new_id in any::<u8>(),
        new_timeout in any::<u32>(),
        bad_kind in 0_u8..4_u8,
    ) {
        let mut raw = vec![0x5A_u8; schema.byte_len()];
        raw[..APPCONF_SIGNATURE_LEN].copy_from_slice(&schema.signature().to_be_bytes());
        let mut image = ok_or_fail(AppConfImage::parse(&raw))?;
        let snapshot = image;

        let bad_update: (&str, AppConfFieldValue) = match bad_kind {
            0 => ("does_not_exist", AppConfFieldValue::U8(1)),
            1 => ("controller_id", AppConfFieldValue::U32(99)),
            2 => ("app_to_use", AppConfFieldValue::Enum(200)),
            _ => ("timeout_brake_current", AppConfFieldValue::Float(f32::NAN)),
        };

        let res = image.apply_patch([
            ("controller_id", AppConfFieldValue::U8(new_id)),
            ("timeout_msec", AppConfFieldValue::U32(new_timeout)),
            bad_update,
        ]);
        prop_assert!(res.is_err());
        prop_assert_eq!(image, snapshot);
    }

    #[test]
    fn imu_ahrs_round_trips_and_rejects_non_finite(
        (decay, kp, ki) in (any::<u32>(), any::<u32>(), any::<u32>()),
        schema in arb_schema(),
    ) {
        let f_decay = f32::from_bits(decay);
        let f_kp = f32::from_bits(kp);
        let f_ki = f32::from_bits(ki);
        let res = AppConfImuAhrs::new(f_decay, f_kp, f_ki);
        if f_decay.is_finite() && f_kp.is_finite() && f_ki.is_finite() {
            let ahrs = ok_or_fail(res)?;
            let mut raw = vec![0_u8; schema.byte_len()];
            raw[..APPCONF_SIGNATURE_LEN].copy_from_slice(&schema.signature().to_be_bytes());
            let mut image = ok_or_fail(AppConfImage::parse(&raw))?;
            ok_or_fail(image.set_imu_ahrs(ahrs))?;

            let read = image.imu_ahrs();
            for (actual, expected) in [
                (read.accel_confidence_decay, f_decay),
                (read.mahony_kp, f_kp),
                (read.mahony_ki, f_ki),
            ] {
                if expected.abs() < 1.5e-38_f32 {
                    prop_assert_eq!(actual.to_bits(), 0.0_f32.to_bits());
                } else {
                    prop_assert_eq!(actual.to_bits(), expected.to_bits());
                }
            }
        } else {
            prop_assert!(
                matches!(res, Err(AppConfError::NonFiniteFloat { .. })),
                "expected NonFiniteFloat error, got {res:?}"
            );
        }
    }

    #[test]
    fn durable_persistence_proof_rejects_any_payload_mutation_or_schema_mismatch(
        schema in arb_schema(),
        payload_offset in 0_usize..274_usize,
        xor_mask in 1_u8..=u8::MAX,
    ) {
        let mut raw_a = vec![0x22_u8; schema.byte_len()];
        raw_a[..APPCONF_SIGNATURE_LEN].copy_from_slice(&schema.signature().to_be_bytes());
        let expected = ok_or_fail(AppConfImage::parse(&raw_a))?;

        let proof = ok_or_fail(DurablePersistenceProof::verify_post_reboot(&expected, &expected))?;
        prop_assert_eq!(proof.schema(), schema);
        let durable = AppConfWriteOutcome::DurableVerified { proof };
        let store_req = AppConfWriteOutcome::StoreRequested {
            live_readback_verified: true,
        };
        let live_ok = AppConfWriteOutcome::LiveAccepted {
            live_readback_verified: true,
        };
        let no_write = AppConfWriteOutcome::NoWrite {
            reason: AppConfNoWriteReason::AlreadyMatches,
        };
        prop_assert!(durable.is_durably_verified());
        prop_assert!(!store_req.is_durably_verified());
        prop_assert!(!live_ok.is_durably_verified());
        prop_assert!(!no_write.is_durably_verified());

        let byte_idx = APPCONF_SIGNATURE_LEN + (payload_offset % (schema.byte_len() - APPCONF_SIGNATURE_LEN));
        let mut raw_b = raw_a.clone();
        raw_b[byte_idx] ^= xor_mask;
        let mutated = ok_or_fail(AppConfImage::parse(&raw_b))?;
        prop_assert_eq!(
            DurablePersistenceProof::verify_post_reboot(&expected, &mutated),
            Err(AppConfError::PostRebootMismatch)
        );

        let other_schema = match schema {
            AppConfSchemaVersion::V6_06 => AppConfSchemaVersion::V7_00,
            AppConfSchemaVersion::V7_00 => AppConfSchemaVersion::V6_06,
        };
        let mut raw_other = vec![0x22_u8; other_schema.byte_len()];
        raw_other[..APPCONF_SIGNATURE_LEN]
            .copy_from_slice(&other_schema.signature().to_be_bytes());
        let other = ok_or_fail(AppConfImage::parse(&raw_other))?;
        prop_assert_eq!(
            DurablePersistenceProof::verify_post_reboot(&expected, &other),
            Err(AppConfError::SchemaMismatch {
                expected: schema,
                actual_signature: other_schema.signature(),
            })
        );

        let mut encoded = [0_u8; 285];
        let written = ok_or_fail(expected.encode_set_command(AppConfWriteMode::Store, &mut encoded))?;
        prop_assert_eq!(encoded[0], COMM_SET_APPCONF);
        prop_assert_eq!(&encoded[1..written], expected.as_bytes());
        let written_no_store =
            ok_or_fail(expected.encode_set_command(AppConfWriteMode::NoStore, &mut encoded))?;
        prop_assert_eq!(encoded[0], COMM_SET_APPCONF_NO_STORE);
        prop_assert_eq!(&encoded[1..written_no_store], expected.as_bytes());
    }
}
