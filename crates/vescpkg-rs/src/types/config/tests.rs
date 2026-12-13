use super::custom_config::{finite_i16, finite_rounded_i16, finite_rounded_u16, finite_u16};
use super::{
    BatteryCellCount, CustomConfigCursor, CustomConfigDurationField,
    CustomConfigElectricalSpeedField, CustomConfigEnumField, CustomConfigFlagField,
    CustomConfigImage, CustomConfigResetField, CustomConfigSampleRateField,
    CustomConfigScaledField, CustomConfigVoltageField, CustomConfigWireByteField,
    CustomConfigWireU16Field, GearRatio, MotorPoleCount, WireByte,
};
use crate::{Angle, ElectricalSpeed, Frequency, SampleRate, VescSeconds, Voltage};

const SIGNATURE: [u8; 4] = [0x90, 0xb7, 0xa9, 0xba];

crate::generated_custom_config_view! {
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct TestConfigView<'a>(&'a CustomConfigImage<3>);
    len: 3;
    fields {
        ENABLED_FIELD: CustomConfigFlagField => enabled -> bool, offset: 0;
        ANGLE_FIELD: CustomConfigScaledField<Angle> => angle -> Angle,
            offset: 1, scale: 10.0;
    }
}

struct TestConfigImage(CustomConfigImage<3>);

impl core::ops::Deref for TestConfigImage {
    type Target = CustomConfigImage<3>;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl TestConfigImage {
    crate::generated_custom_config_image_fields! {
        len: 3;
        visibility: pub(super),
        ENABLED_FIELD: CustomConfigFlagField => enabled -> bool, offset: 0;
        ANGLE_FIELD: CustomConfigScaledField<Angle> => angle -> Angle,
            offset: 1, scale: 10.0;
        #[cfg(test)]
        BYTE_FIELD: CustomConfigWireByteField => byte -> u8, offset: 2,
            map: WireByte::as_u8;
    }
}

#[test]
fn generated_config_view_owns_typed_fields_and_default_fallbacks() {
    let image = CustomConfigImage::from_raw_bytes([1, 0, 25]);
    let view = TestConfigView(&image);

    assert!(view.enabled());
    assert_eq!(view.angle(), Angle::from_degrees(2.5));
}

#[test]
fn generated_config_image_fields_read_through_typed_wrapper() {
    let image = TestConfigImage(CustomConfigImage::from_raw_bytes([1, 0, 25]));

    assert!(image.enabled());
    assert_eq!(image.angle(), Angle::from_degrees(2.5));
    assert_eq!(image.byte(), 25);
}

#[test]
fn wire_u16_field_reads_writes_and_handles_out_of_range() {
    crate::generated_custom_config_view! {
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        struct WireU16View<'a>(&'a CustomConfigImage<4>);
        len: 4;
        fields {
            BOOST_FIELD: CustomConfigWireU16Field => boost -> u16, offset: 1;
            OOB_FIELD: CustomConfigWireU16Field => oob -> u16, offset: 3;
        }
    }

    let mut image = CustomConfigImage::from_raw_bytes([0, 0x01, 0x2C, 0]);
    let view = WireU16View(&image);
    assert_eq!(view.boost(), 300);
    assert_eq!(view.oob(), 0);
    assert_eq!(WireU16View::OOB_FIELD.read(&image), None);

    let mut editor = image.editor();
    assert!(editor.set(WireU16View::BOOST_FIELD, 10_000));
    assert!(!editor.set(WireU16View::OOB_FIELD, 1));
    assert_eq!(WireU16View(&image).boost(), 10_000);
}

#[test]
fn config_cursor_decodes_sequential_generated_values() {
    #[derive(Debug, PartialEq, Eq)]
    enum Mode {
        Active,
    }

    impl TryFrom<u8> for Mode {
        type Error = u8;

        fn try_from(value: u8) -> Result<Self, Self::Error> {
            (value == 7).then_some(Self::Active).ok_or(value)
        }
    }

    let mut cursor = CustomConfigCursor::new(&[99, 2, 0x01, 0xf4, 0x13, 0x88, 7], 1);

    assert_eq!(cursor.boolean(), Some(true));
    assert_eq!(cursor.be_u16(), Some(500));
    assert_eq!(
        cursor.scaled_ratio(10_000.0),
        Some(crate::Ratio::from_ratio_const(0.5))
    );
    assert_eq!(cursor.enum_value(), Some(Mode::Active));
    assert_eq!(cursor.offset(), 7);
    assert_eq!(cursor.byte(), None);
    assert_eq!(cursor.offset(), 7);
    assert_eq!(cursor.byte(), None);
    assert_eq!(cursor.offset(), 7);
}

#[test]
fn config_cursor_does_not_advance_past_eof_on_empty_or_short_reads() {
    let mut empty = CustomConfigCursor::new(&[], 0);
    assert_eq!(empty.byte(), None);
    assert_eq!(empty.offset(), 0);
    assert_eq!(empty.be_u16(), None);
    assert_eq!(empty.offset(), 0);

    let mut single = CustomConfigCursor::new(&[0xab], 0);
    assert_eq!(single.be_u16(), None);
    assert_eq!(single.offset(), 0);
    assert_eq!(single.byte(), Some(0xab));
    assert_eq!(single.byte(), None);
    assert_eq!(single.offset(), 1);
}

#[test]
fn config_cursor_failed_conversions_are_transactional() {
    #[derive(Debug, PartialEq, Eq)]
    struct Mode;

    impl TryFrom<u8> for Mode {
        type Error = u8;

        fn try_from(value: u8) -> Result<Self, Self::Error> {
            Err(value)
        }
    }

    for len in 0..=2 {
        for start in 0..=len {
            let bytes = [0x01, 0x02];
            let mut cursor = CustomConfigCursor::new(&bytes[..len], start);
            let before = cursor.offset();
            assert_eq!(
                cursor.be_u16(),
                (start
                    .checked_add(2)
                    .filter(|end| *end <= len)
                    .map(|_| 0x0102))
            );
            if before + 2 > len {
                assert_eq!(cursor.offset(), before);
            }
        }
    }

    let mut enum_cursor = CustomConfigCursor::new(&[8], 0);
    assert_eq!(enum_cursor.enum_value::<Mode>(), None);
    assert_eq!(enum_cursor.offset(), 0);

    let mut zero_scale = CustomConfigCursor::new(&[0, 1], 0);
    assert_eq!(zero_scale.scaled_ratio(0.0), None);
    assert_eq!(zero_scale.offset(), 0);
    let mut infinite_scale = CustomConfigCursor::new(&[0, 1], 0);
    assert_eq!(infinite_scale.scaled_ratio(f32::INFINITY), None);
    assert_eq!(infinite_scale.offset(), 0);
    let mut out_of_range_ratio = CustomConfigCursor::new(&[1, 0], 0);
    assert_eq!(out_of_range_ratio.scaled_ratio(1.0), None);
    assert_eq!(out_of_range_ratio.offset(), 0);
}

#[test]
fn custom_config_image_diagnostics_preserve_compatible_failures_and_bytes() {
    use super::CustomConfigImageError;

    assert_eq!(
        CustomConfigImage::<6>::try_from_serialized(&[1; 5], SIGNATURE),
        Err(CustomConfigImageError::InvalidLength {
            expected: 6,
            actual: 5
        }),
    );
    assert_eq!(
        CustomConfigImage::<6>::try_from_serialized(&[0; 6], SIGNATURE),
        Err(CustomConfigImageError::SignatureMismatch),
    );
    assert_eq!(
        CustomConfigImage::<6>::try_from_serialized(&[0; 7], SIGNATURE),
        Err(CustomConfigImageError::InvalidLength {
            expected: 6,
            actual: 7
        }),
    );

    let mut image = CustomConfigImage::from_raw_bytes([0x90, 0xb7, 0xa9, 0xba, 4, 5]);
    let original = *image.as_bytes();
    assert_eq!(
        image.try_copy_from_serialized(&[0; 6], SIGNATURE),
        Err(CustomConfigImageError::SignatureMismatch),
    );
    assert_eq!(image.as_bytes(), &original);
    assert_eq!(
        image.try_copy_from_serialized(&[1; 5], SIGNATURE),
        Err(CustomConfigImageError::InvalidLength {
            expected: 6,
            actual: 5
        }),
    );
    assert_eq!(image.as_bytes(), &original);
    assert_eq!(
        image.try_write_payload_bytes(usize::MAX, &[1]),
        Err(CustomConfigImageError::RangeOverflow),
    );
    assert_eq!(image.as_bytes(), &original);
    assert_eq!(
        image.try_write_payload_bytes(3, &[1]),
        Err(CustomConfigImageError::SignatureProtected),
    );
    assert_eq!(image.as_bytes(), &original);
    assert_eq!(
        image.try_write_payload_bytes(5, &[1, 2]),
        Err(CustomConfigImageError::OutOfBounds),
    );
    assert_eq!(image.as_bytes(), &original);
    assert_eq!(image.try_write_payload_bytes(4, &[8, 9]), Ok(()));
    assert_eq!(image.as_bytes(), &[0x90, 0xb7, 0xa9, 0xba, 8, 9]);

    assert_eq!(
        CustomConfigImage::<6>::from_serialized(&[0; 5], SIGNATURE),
        None
    );
    assert!(!image.copy_from_serialized(&[0; 6], SIGNATURE));
    assert!(!image.write_payload_bytes(3, &[0]));
}

#[test]
fn custom_config_image_protects_signature_during_checked_copy_and_payload_writes() {
    let mut image =
        CustomConfigImage::<6>::from_serialized(&[0x90, 0xb7, 0xa9, 0xba, 0x00, 0x01], SIGNATURE)
            .expect("valid signature");

    assert!(!image.copy_from_serialized(&[0x00, 0xb7, 0xa9, 0xba, 0x02, 0x03], SIGNATURE));
    assert!(!image.copy_from_serialized(&SIGNATURE, SIGNATURE));
    assert_eq!(image.as_bytes(), &[0x90, 0xb7, 0xa9, 0xba, 0x00, 0x01]);

    assert!(image.copy_from_serialized(&[0x90, 0xb7, 0xa9, 0xba, 0x02, 0x03], SIGNATURE));
    assert_eq!(image.as_bytes(), &[0x90, 0xb7, 0xa9, 0xba, 0x02, 0x03]);

    assert!(!image.write_payload_bytes(0, &[0x11, 0x22]));
    assert!(!image.write_payload_bytes(3, &[0x11]));
    assert!(!image.write_payload_bytes(5, &[0x11, 0x22]));
    assert!(image.write_payload_bytes(4, &[0xaa, 0xbb]));
    assert_eq!(image.as_bytes(), &[0x90, 0xb7, 0xa9, 0xba, 0xaa, 0xbb]);
}

#[test]
fn scaled_angle_current_gain_encodes_effective_gain() {
    let field = crate::generated_custom_config_field!(
        CustomConfigScaledField<crate::AngleCurrentGain>,
        len: 2,
        offset: 0,
        scale: 10.0
    );
    let mut image = CustomConfigImage::from_raw_bytes([0; 2]);
    let gain = crate::AngleCurrentGain::new(12.0).scaled_by(crate::PidScale::new(0.5));

    assert_eq!(field.write(&mut image.editor(), gain), Some(()));
    assert_eq!(image.as_bytes(), &60_i16.to_be_bytes());
    assert_eq!(field.read(&image), Some(crate::AngleCurrentGain::new(6.0)));
}

#[test]
fn wire_byte_field_round_trips_without_erasing_its_type() {
    let field = crate::generated_custom_config_field!(
        CustomConfigWireByteField,
        len: 1,
        offset: 0
    );
    let mut image = CustomConfigImage::from_raw_bytes([7]);

    assert_eq!(WireByte::from(7), WireByte::new(7));
    assert_eq!(field.read(&image), Some(WireByte::new(7)));
    assert_eq!(
        field.write(&mut image.editor(), WireByte::new(42)),
        Some(())
    );
    assert_eq!(field.read(&image), Some(WireByte::new(42)));
}

#[test]
fn custom_config_image_rejects_wrong_length_or_signature() {
    assert!(CustomConfigImage::<6>::from_serialized(&SIGNATURE, SIGNATURE).is_none());

    let mut bytes = [0x90, 0xb7, 0xa9, 0xba, 0x00, 0x01];
    assert!(CustomConfigImage::<6>::from_serialized(&bytes, SIGNATURE).is_some());

    bytes[0] = 0;
    assert!(CustomConfigImage::<6>::from_serialized(&bytes, SIGNATURE).is_none());
}

#[test]
fn sample_rate_field_decodes_big_endian_hertz() {
    let field = crate::generated_custom_config_field!(
        CustomConfigSampleRateField,
        len: 2,
        offset: 0
    );
    let mut image = CustomConfigImage::from_raw_bytes([0x00, 0xc8]);

    assert_eq!(field.read(&image), Some(SampleRate::from_hertz(200.0)));
    assert_eq!(
        field.write(&mut image.editor(), SampleRate::from_hertz(500.0)),
        Some(()),
    );
    assert_eq!(image.as_bytes(), &[0x01, 0xf4]);
}

#[test]
fn scaled_frequency_field_round_trips_hertz() {
    let field = crate::generated_custom_config_field!(
        CustomConfigScaledField<Frequency>,
        len: 2,
        offset: 0,
        scale: 100.0
    );
    let mut image = CustomConfigImage::from_raw_bytes([0x01, 0xf4]);

    assert_eq!(field.read(&image), Some(Frequency::from_hertz(5.0)));
    assert_eq!(
        field.write(&mut image.editor(), Frequency::from_hertz(7.5)),
        Some(()),
    );
    assert_eq!(image.as_bytes(), &[0x02, 0xee]);
}

#[test]
fn electrical_speed_field_decodes_big_endian_erpm() {
    let field = crate::generated_custom_config_field!(
        CustomConfigElectricalSpeedField,
        len: 2,
        offset: 0
    );
    let mut image = CustomConfigImage::from_raw_bytes([0x30, 0x39]);

    assert_eq!(
        field.read(&image),
        Some(ElectricalSpeed::from_revolutions_per_minute(12_345.0)),
    );
    let speed = ElectricalSpeed::from_revolutions_per_minute(5432.0);
    assert_eq!(field.write(&mut image.editor(), speed), Some(()));
    assert_eq!(field.read(&image), Some(speed));
}

#[test]
fn voltage_field_decodes_big_endian_millivolts() {
    let field = crate::generated_custom_config_field!(
        CustomConfigVoltageField,
        len: 2,
        offset: 0
    );
    let mut image = CustomConfigImage::from_raw_bytes([0x0c, 0xe4]);

    assert_eq!(field.read(&image), Some(Voltage::from_volts(3.3)));
    assert_eq!(
        field.write(&mut image.editor(), Voltage::from_volts(4.2)),
        Some(()),
    );
    assert_eq!(field.read(&image), Some(Voltage::from_volts(4.2)));
}

#[test]
fn duration_field_decodes_big_endian_milliseconds() {
    let field = crate::generated_custom_config_field!(
        CustomConfigDurationField,
        len: 2,
        offset: 0
    );
    let mut image = CustomConfigImage::from_raw_bytes([0x04, 0xe2]);

    assert_eq!(field.read(&image), Some(VescSeconds::from_seconds(1.25)));
    assert_eq!(
        field.write(&mut image.editor(), VescSeconds::from_seconds(2.5)),
        Some(()),
    );
    assert_eq!(field.read(&image), Some(VescSeconds::from_seconds(2.5)));
}

#[test]
fn flag_field_reads_and_writes_boolean_values() {
    let mut image = CustomConfigImage::from_raw_bytes([0, 1]);
    let flag = crate::generated_custom_config_field!(
        CustomConfigFlagField,
        len: 2,
        offset: 1
    );

    assert_eq!(flag.read(&image), Some(true));
    assert_eq!(flag.write(&mut image.editor(), false), Some(()));
    assert_eq!(flag.read(&image), Some(false));
}

#[test]
fn config_editor_sets_heterogeneous_typed_fields() {
    let flag = crate::generated_custom_config_field!(
        CustomConfigFlagField,
        len: 3,
        offset: 0
    );
    let speed = crate::generated_custom_config_field!(
        CustomConfigElectricalSpeedField,
        len: 3,
        offset: 1
    );
    let mut image = CustomConfigImage::from_raw_bytes([0; 3]);
    let mut editor = image.editor();

    assert!(editor.set(flag, true));
    assert!(editor.set(
        speed,
        ElectricalSpeed::from_revolutions_per_minute(12_345.0)
    ));
    assert_eq!(image.as_bytes(), &[1, 0x30, 0x39]);
}

#[test]
fn scaled_fields_decode_and_encode_semantic_values() {
    macro_rules! field {
        ($value:ty) => {
            crate::generated_custom_config_field!(
                CustomConfigScaledField<$value>,
                len: 2,
                offset: 0,
                scale: 10.0
            )
        };
    }

    let mut image = CustomConfigImage::from_raw_bytes([0x00, 0x7b]);

    assert_eq!(
        field!(crate::MotorCurrent).read(&image),
        Some(crate::MotorCurrent::from_amps(12.3))
    );
    assert_eq!(field!(Angle).read(&image), Some(Angle::from_degrees(12.3)));
    assert_eq!(
        field!(crate::AngularVelocity).read(&image),
        Some(crate::AngularVelocity::from_degrees_per_second(12.3))
    );
    assert_eq!(
        field!(crate::VescSeconds).read(&image),
        Some(crate::VescSeconds::from_seconds(12.3))
    );
    assert_eq!(
        field!(crate::Voltage).read(&image),
        Some(crate::Voltage::from_volts(12.3))
    );
    assert_eq!(
        field!(crate::MahonyPitchGain).read(&image),
        Some(crate::MahonyPitchGain::new(12.3))
    );
    assert_eq!(
        field!(crate::MahonyRollGain).read(&image),
        Some(crate::MahonyRollGain::new(12.3))
    );
    assert_eq!(
        field!(crate::AngleCurrentGain).read(&image),
        Some(crate::AngleCurrentGain::new(12.3))
    );
    assert_eq!(
        field!(crate::RateCurrentGain).read(&image),
        Some(crate::RateCurrentGain::new(12.3))
    );
    assert_eq!(
        field!(crate::IntegralCurrentGain).read(&image),
        Some(crate::IntegralCurrentGain::new(12.3))
    );
    assert_eq!(
        field!(crate::PidScale).read(&image),
        Some(crate::PidScale::new(12.3))
    );

    image = CustomConfigImage::from_raw_bytes([0x00, 0x08]);
    assert_eq!(
        field!(crate::Ratio).read(&image),
        Some(crate::Ratio::from_ratio_const(0.8))
    );
    assert_eq!(
        field!(crate::Ratio).write(&mut image.editor(), crate::Ratio::from_ratio_const(0.5)),
        Some(())
    );
    assert_eq!(image.as_bytes(), &[0x00, 0x05]);

    field!(Angle)
        .write(&mut image.editor(), Angle::from_degrees(-4.2))
        .expect("valid generated field");
    assert_eq!(image.as_bytes(), &[0xff, 0xd6]);
}

#[test]
fn config_fields_reject_incomplete_or_unrepresentable_values() {
    let image = CustomConfigImage::from_raw_bytes([0x12]);
    assert_eq!(image.be_u16_at(0), None);
    assert_eq!(image.be_u16_at(usize::MAX), None);

    let mut image = CustomConfigImage::from_raw_bytes([0_u8; 2]);
    assert!(
        crate::generated_custom_config_field!(
            CustomConfigDurationField,
            len: 2,
            offset: 0
        )
        .write(&mut image.editor(), crate::VescSeconds::from_seconds(-1.0))
        .is_none()
    );
    assert!(
        crate::generated_custom_config_field!(CustomConfigVoltageField, len: 2, offset: 0)
            .write(
                &mut image.editor(),
                crate::units::Voltage::from_volts(f32::INFINITY)
            )
            .is_none()
    );
    assert!(
        crate::generated_custom_config_field!(
            CustomConfigSampleRateField,
            len: 2,
            offset: 0
        )
        .write(&mut image.editor(), crate::SampleRate::from_hertz(f32::NAN))
        .is_none()
    );
    assert!(
        crate::generated_custom_config_field!(
            CustomConfigScaledField<Angle>,
            len: 2,
            offset: 0,
            scale: 10.0
        )
        .write(&mut image.editor(), Angle::from_degrees(4_000.0))
        .is_none()
    );
}

#[test]
fn field_batch_reports_whether_every_generated_write_succeeded() {
    let first = crate::generated_custom_config_field!(
        CustomConfigFlagField,
        len: 2,
        offset: 0
    );
    let second = crate::generated_custom_config_field!(
        CustomConfigFlagField,
        len: 2,
        offset: 1
    );
    let invalid = crate::generated_custom_config_field!(
        CustomConfigFlagField,
        len: 2,
        offset: 2
    );
    let mut image = CustomConfigImage::from_raw_bytes([0; 2]);
    let mut editor = image.editor();

    assert!(crate::set_custom_config_fields!(editor;
        first => true,
        second => true,
    ));
    assert!(!crate::set_custom_config_fields!(editor;
        first => false,
        invalid => true,
    ));
    assert_eq!(image.as_bytes(), &[0, 1]);
}

#[test]
fn finite_integer_conversions_document_wire_rounding_and_bounds() {
    assert_eq!(finite_u16(12.9), Some(12));
    assert_eq!(finite_u16(f32::from(u16::MAX)), Some(u16::MAX));
    assert_eq!(finite_u16(65_536.0), None);
    assert_eq!(finite_u16(-1.0), None);
    assert_eq!(finite_u16(f32::INFINITY), None);

    assert_eq!(finite_i16(-12.9), Some(-12));
    assert_eq!(finite_i16(f32::from(i16::MIN)), Some(i16::MIN));
    assert_eq!(finite_i16(f32::from(i16::MAX)), Some(i16::MAX));
    assert_eq!(finite_i16(-32_769.0), None);
    assert_eq!(finite_i16(32_768.0), None);
    assert_eq!(finite_i16(f32::NAN), None);

    // `0.59 * 100.0` evaluates below 59.0 in `f32`; nearest rounding preserves it.
    assert_eq!(finite_rounded_i16(0.59_f32 * 100.0), Some(59));
    assert_eq!(finite_rounded_i16(-0.59_f32 * 100.0), Some(-59));
    assert_eq!(finite_rounded_i16(-32_768.4), Some(-32_768));
    assert_eq!(finite_rounded_i16(-32_768.5), None);
    assert_eq!(finite_rounded_u16(0.59_f32 * 100.0), Some(59));
    assert_eq!(finite_rounded_u16(65_535.4), Some(65_535));
    assert_eq!(finite_rounded_u16(65_535.5), None);
    assert_eq!(finite_rounded_u16(-0.2), None);
    assert_eq!(finite_rounded_u16(-0.0), Some(0));
}

#[test]
fn wire_byte_maps_directly_into_semantic_scaled_values() {
    let byte = WireByte::new(42);

    assert_eq!(
        byte.scaled(0.5, -1.0, Angle::from_degrees),
        Angle::from_degrees(20.0)
    );
    assert_eq!(
        byte.scaled_ratio(1.0, 2.0, -1.0, Angle::from_degrees),
        Angle::from_degrees(20.0)
    );
}

#[test]
fn wire_byte_uses_default_only_for_zero_before_scaling() {
    let default = Angle::from_degrees(2.0);

    assert_eq!(
        WireByte::new(0).scaled_or(default, 0.1, Angle::from_degrees),
        default,
    );
    assert_eq!(
        WireByte::new(30).scaled_or(default, 0.1, Angle::from_degrees),
        Angle::from_degrees(3.0),
    );
}

#[test]
fn wire_byte_extracts_protocol_nibbles() {
    assert_eq!(
        WireByte::nibbles(0xab),
        (WireByte::new(0x0b), WireByte::new(0x0a))
    );
    assert_eq!(WireByte::low_nibble(0xab).as_u8(), 0x0b);
    assert_eq!(WireByte::high_nibble(0xab).as_u8(), 0x0a);
    assert_eq!(
        WireByte::low_nibble(0xab).divided(2.0, -1.0, Angle::from_degrees),
        Angle::from_degrees(4.5),
    );
}

#[test]
fn wire_byte_uses_zero_for_invalid_ratio_denominators() {
    for denominator in [0.0, f32::INFINITY, f32::NEG_INFINITY, f32::NAN] {
        assert_eq!(
            WireByte::new(42).scaled_ratio(1.0, denominator, 0.0, Angle::from_degrees),
            Angle::ZERO
        );
    }
}

#[test]
fn enum_and_reset_fields_hide_generated_storage() {
    #[derive(Debug, PartialEq, Eq)]
    enum Mode {
        Known,
        Unknown(u8),
    }

    impl From<u8> for Mode {
        fn from(value: u8) -> Self {
            if value == 1 {
                Self::Known
            } else {
                Self::Unknown(value)
            }
        }
    }

    impl From<Mode> for u8 {
        fn from(value: Mode) -> Self {
            match value {
                Mode::Known => 1,
                Mode::Unknown(value) => value,
            }
        }
    }

    let mut image = CustomConfigImage::from_raw_bytes([7, 0x12, 0x34]);
    crate::generated_custom_config_field!(
        CustomConfigEnumField<Mode>,
        len: 3,
        offset: 0
    )
    .write(&mut image.editor(), Mode::Known)
    .expect("valid generated field");
    assert_eq!(
        crate::generated_custom_config_field!(
            CustomConfigEnumField<Mode>,
            len: 3,
            offset: 0
        )
        .read(&image),
        Some(Mode::Known)
    );

    crate::generated_custom_config_field!(CustomConfigResetField, len: 3, offset: 1)
        .clear(&mut image.editor())
        .expect("valid generated field");
    assert_eq!(image.as_bytes(), &[1, 0, 0]);
}

#[test]
fn gear_ratio_rejects_non_finite_values() {
    assert!(GearRatio::try_new(f32::INFINITY).is_err());
    assert!(GearRatio::try_new(f32::NEG_INFINITY).is_err());
    assert!(GearRatio::try_new(f32::NAN).is_err());
}

#[test]
fn gear_ratio_composes_with_ratio_and_typed_motion_and_torque() {
    let underdrive = GearRatio::try_from(crate::Ratio::from_ratio_const(0.5)).expect("valid");
    assert_eq!(
        underdrive.as_ratio(),
        Some(crate::Ratio::from_ratio_const(0.5))
    );
    assert!(GearRatio::try_from(crate::Ratio::ZERO).is_err());

    let reduction = GearRatio::try_new(2.5).expect("valid");
    assert_eq!(reduction.as_ratio(), None);
    assert_eq!(GearRatio::UNITY.as_ratio(), Some(crate::Ratio::FULL));
    assert_f32_eq!(
        (crate::Rpm::from_revolutions_per_minute(1_000.0) * reduction).as_revolutions_per_minute(),
        2_500.0
    );
    assert_f32_eq!(
        (crate::Rpm::from_revolutions_per_minute(2_500.0) / reduction).as_revolutions_per_minute(),
        1_000.0
    );
    assert_f32_eq!(
        (crate::Speed::from_meters_per_second(10.0) / reduction).as_meters_per_second(),
        4.0
    );
    assert_f32_eq!(
        (crate::Distance::from_meters(10.0) / reduction).as_meters(),
        4.0
    );
    assert_f32_eq!(
        (crate::MotorTorque::from_newton_meters(4.0) * reduction).as_newton_meters(),
        10.0
    );
    assert_eq!(
        crate::MotorTorqueConstant::UNITY
            .with_gear_ratio(reduction)
            .expect("valid")
            .as_newton_meters_per_amp(),
        2.5
    );
}

#[test]
fn battery_cell_count_and_pole_count_reject_zero_and_scale_voltage() {
    assert_eq!(
        BatteryCellCount::try_new(0)
            .expect_err("zero cells must be rejected")
            .value(),
        0,
    );
    let cells = BatteryCellCount::try_new(18).expect("18s battery");
    assert_eq!(cells.as_u16(), 18);
    assert_f32_eq!((Voltage::from_volts(4.3) * cells).as_volts(), 77.4);
    assert_f32_eq!((cells * Voltage::from_volts(4.3)).as_volts(), 77.4);

    assert_eq!(
        MotorPoleCount::try_new(0)
            .expect_err("zero poles must be rejected")
            .value(),
        0,
    );
    assert_eq!(MotorPoleCount::try_from(14).expect("14 poles").as_u16(), 14);
}

#[test]
fn large_offsets_fall_back_from_packed_pow10_reader() {
    let mut bytes = [0_u8; 8_194];
    bytes[8_191..8_193].copy_from_slice(&1_250_u16.to_be_bytes());
    let image = CustomConfigImage::from_raw_bytes(bytes);

    let duration_8191 = crate::generated_custom_config_field!(
        CustomConfigDurationField,
        len: 8_194,
        offset: 8_191
    );
    let voltage_8191 = crate::generated_custom_config_field!(
        CustomConfigVoltageField,
        len: 8_194,
        offset: 8_191
    );
    let erpm_8191 = crate::generated_custom_config_field!(
        CustomConfigElectricalSpeedField,
        len: 8_194,
        offset: 8_191
    );
    let rate_8191 = crate::generated_custom_config_field!(
        CustomConfigSampleRateField,
        len: 8_194,
        offset: 8_191
    );
    let scaled_8191 = crate::generated_custom_config_field!(
        CustomConfigScaledField<Angle>,
        len: 8_194,
        offset: 8_191,
        scale: 100.0
    );

    assert_eq!(
        duration_8191.__read_or_default(&image),
        VescSeconds::from_seconds(1.25)
    );
    assert_eq!(
        voltage_8191.__read_or_default(&image),
        Voltage::from_volts(1.25)
    );
    assert_eq!(
        erpm_8191.__read_or_default(&image),
        ElectricalSpeed::from_revolutions_per_minute(1_250.0)
    );
    assert_eq!(
        rate_8191.__read_or_default(&image),
        SampleRate::from_hertz(1_250.0)
    );
    assert_eq!(
        scaled_8191.__read_or_default(&image),
        Angle::from_degrees(12.5)
    );

    let mut bytes_8192 = [0_u8; 8_194];
    bytes_8192[8_192..8_194].copy_from_slice(&2_500_u16.to_be_bytes());
    let image_8192 = CustomConfigImage::from_raw_bytes(bytes_8192);
    let duration_8192 = crate::generated_custom_config_field!(
        CustomConfigDurationField,
        len: 8_194,
        offset: 8_192
    );
    let scaled_8192 = crate::generated_custom_config_field!(
        CustomConfigScaledField<Angle>,
        len: 8_194,
        offset: 8_192,
        scale: 100.0
    );
    assert_eq!(
        duration_8192.__read_or_default(&image_8192),
        VescSeconds::from_seconds(2.5)
    );
    assert_eq!(
        scaled_8192.__read_or_default(&image_8192),
        Angle::from_degrees(25.0)
    );

    let out_of_bounds = crate::generated_custom_config_field!(
        CustomConfigDurationField,
        len: 8_194,
        offset: 8_193
    );
    assert_eq!(out_of_bounds.read(&image_8192), None);
    assert_eq!(
        out_of_bounds.__read_or_default(&image_8192),
        VescSeconds::default()
    );
    let small_image = CustomConfigImage::from_raw_bytes([0xff_u8; 4]);
    assert_eq!(duration_8192.read(&small_image), None);
    assert_eq!(
        duration_8192.__read_or_default(&small_image),
        VescSeconds::default()
    );
}

#[test]
#[expect(
    clippy::large_stack_arrays,
    reason = "host test exercises u16::MAX sentinel on a 65538-byte config image"
)]
fn invalid_offset_sentinel_stays_inert_on_large_images() {
    let mut image = CustomConfigImage::from_raw_bytes([0xff_u8; 65_538]);
    let sentinel_flag = crate::generated_custom_config_field!(
        CustomConfigFlagField,
        len: 4,
        offset: 4
    );
    let high_flag = crate::generated_custom_config_field!(
        CustomConfigFlagField,
        len: 65_538,
        offset: 65_535
    );
    let high_byte = crate::generated_custom_config_field!(
        CustomConfigWireByteField,
        len: 65_538,
        offset: 65_535
    );
    let high_enum = crate::generated_custom_config_field!(
        CustomConfigEnumField<u8>,
        len: 65_538,
        offset: 65_535
    );
    let high_reset = crate::generated_custom_config_field!(
        CustomConfigResetField,
        len: 65_538,
        offset: 65_535
    );
    let high_duration = crate::generated_custom_config_field!(
        CustomConfigDurationField,
        len: 65_538,
        offset: 65_535
    );
    let high_scaled = crate::generated_custom_config_field!(
        CustomConfigScaledField<Angle>,
        len: 65_538,
        offset: 65_535,
        scale: 100.0
    );

    assert_eq!(sentinel_flag.read(&image), None);
    assert!(!sentinel_flag.__read_or_default(&image));
    assert_eq!(high_flag.read(&image), None);
    assert_eq!(high_byte.read(&image), None);
    assert_eq!(high_enum.read(&image), None);
    assert_eq!(high_duration.read(&image), None);
    assert_eq!(
        high_duration.__read_or_default(&image),
        VescSeconds::default()
    );
    assert_eq!(high_scaled.read(&image), None);
    assert_eq!(high_scaled.__read_or_default(&image), Angle::default());

    let mut editor = image.editor();
    assert_eq!(sentinel_flag.write(&mut editor, false), None);
    assert_eq!(high_flag.write(&mut editor, false), None);
    assert_eq!(high_byte.write(&mut editor, WireByte::new(0)), None);
    assert_eq!(high_enum.write(&mut editor, 0), None);
    assert_eq!(high_reset.clear(&mut editor), None);
    assert_eq!(
        high_duration.write(&mut editor, VescSeconds::from_seconds(1.0)),
        None
    );
    assert_eq!(
        high_scaled.write(&mut editor, Angle::from_degrees(1.0)),
        None
    );
    assert!(!editor.set_raw_u8(high_byte.raw_field(), 0));
    assert!(!editor.set_raw_u16(high_duration.raw_field(), 0));
    assert!(!editor.set_raw_i16(high_scaled.raw_field(), 0));
    assert_eq!(&image.as_bytes()[65_535..], &[0xff, 0xff, 0xff]);
}
