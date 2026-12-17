use crate::{
    leds::FloatOutBoyLedMode,
    leds::{
        FloatOutBoyLedAnimationMode, FloatOutBoyLedColor, FloatOutBoyLedColorOrder,
        FloatOutBoyLedPin, FloatOutBoyLedPinConfig, FloatOutBoyLedStripOrder,
        FloatOutBoyLedTransition,
    },
};

use super::{
    FLOAT_OUT_BOY_DEFAULT_CONFIG, FloatOutBoyConfigImage, decode_led_config, validate_led_config,
};

#[test]
fn decodes_pinned_refloat_cutoff_default_led_config() {
    let (hardware, leds) = FloatOutBoyConfigImage::defaults()
        .led_configs()
        .expect("generated default LED fields are valid");

    assert_eq!(hardware.mode, FloatOutBoyLedMode::Off);
    assert_eq!(hardware.pin, FloatOutBoyLedPin::B7);
    assert_eq!(hardware.pin_config, FloatOutBoyLedPinConfig::PullupTo5v);
    assert_eq!(
        (
            hardware.status.order,
            hardware.status.count,
            hardware.status.color_order,
            hardware.status.reverse,
        ),
        (
            FloatOutBoyLedStripOrder::First,
            10,
            FloatOutBoyLedColorOrder::Grb,
            false,
        )
    );
    assert!(leds.on);
    assert!(leds.headlights_on);
    assert_eq!(leds.headlights_transition, FloatOutBoyLedTransition::Fade);
    assert_eq!(leds.direction_transition, FloatOutBoyLedTransition::Fade);
    assert!(leds.lifted.lights_off);
    assert!(leds.lifted.status_on_front);
    assert_eq!(
        leds.front.animation_mode,
        FloatOutBoyLedAnimationMode::KnightRider
    );
    assert_eq!(leds.front.primary_color, FloatOutBoyLedColor::Red);
    assert_eq!(leds.rear.primary_color, FloatOutBoyLedColor::Azure);
    assert_eq!(
        leds.headlights.primary_color,
        FloatOutBoyLedColor::WhiteFull
    );
    assert_eq!(leds.taillights.primary_color, FloatOutBoyLedColor::Red);
    assert!(leds.status.show_sensors_while_running);
    assert_eq!(leds.status.idle_timeout, 0);
}

#[test]
fn decodes_hardware_mode_from_cutoff_byte_232() {
    let mut bytes = FLOAT_OUT_BOY_DEFAULT_CONFIG;
    bytes[229] = FloatOutBoyLedColor::Fuchsia.id();
    bytes[232] = FloatOutBoyLedMode::Both.id();
    bytes[233] = FloatOutBoyLedPin::C9.id();
    bytes[234] = FloatOutBoyLedPinConfig::NoPullup.id();
    bytes[235] = FloatOutBoyLedStripOrder::Third.id();
    bytes[237] = FloatOutBoyLedColorOrder::Wrgb.id();
    bytes[238] = 1;

    let image = FloatOutBoyConfigImage::from_serialized(&bytes).expect("valid image");
    let (hardware, _) = image.led_configs().expect("valid LED fields");

    let mode: FloatOutBoyLedMode = image.hardware_led_mode();
    assert_eq!(mode, FloatOutBoyLedMode::Both);
    assert_eq!(hardware.mode, FloatOutBoyLedMode::Both);
    assert_eq!(hardware.pin, FloatOutBoyLedPin::C9);
    assert_eq!(hardware.pin_config, FloatOutBoyLedPinConfig::NoPullup);
    assert_eq!(hardware.status.order, FloatOutBoyLedStripOrder::Third);
    assert_eq!(hardware.status.color_order, FloatOutBoyLedColorOrder::Wrgb);
    assert!(hardware.status.reverse);
}

#[test]
fn serialized_image_rejects_out_of_range_refloat_led_enums() {
    for offset in [182, 186, 189, 232, 233, 234, 235, 237] {
        let mut bytes = FLOAT_OUT_BOY_DEFAULT_CONFIG;
        bytes[offset] = u8::MAX;

        assert!(
            FloatOutBoyConfigImage::from_serialized(&bytes).is_none(),
            "offset {offset}"
        );
    }
}

#[test]
fn serialized_image_rejects_out_of_range_led_ratios() {
    for offset in [187, 194, 201, 208, 214, 216, 219, 221, 226] {
        let mut max_valid = FLOAT_OUT_BOY_DEFAULT_CONFIG;
        max_valid[offset..offset + 2].copy_from_slice(&10_000_u16.to_be_bytes());
        assert!(
            FloatOutBoyConfigImage::from_serialized(&max_valid).is_some(),
            "offset {offset} should accept 10_000 (1.0)"
        );

        let mut out_of_range = FLOAT_OUT_BOY_DEFAULT_CONFIG;
        out_of_range[offset..offset + 2].copy_from_slice(&10_001_u16.to_be_bytes());
        assert!(
            FloatOutBoyConfigImage::from_serialized(&out_of_range).is_none(),
            "offset {offset} should reject 10_001 (> 1.0)"
        );
    }
}

#[test]
fn serialized_image_rejects_noncanonical_led_boolean_bytes() {
    for offset in [180, 181, 184, 185, 218] {
        let mut bytes = FLOAT_OUT_BOY_DEFAULT_CONFIG;
        bytes[offset] = 2;

        assert!(
            FloatOutBoyConfigImage::from_serialized(&bytes).is_none(),
            "offset {offset}"
        );
    }
}

#[test]
fn led_validation_acceptance_matches_typed_decode_for_every_single_byte_mutation() {
    for offset in 180..247 {
        for value in u8::MIN..=u8::MAX {
            let mut bytes = FLOAT_OUT_BOY_DEFAULT_CONFIG;
            bytes[offset] = value;

            assert_eq!(
                validate_led_config(&bytes).is_some(),
                decode_led_config(&bytes).is_some(),
                "different acceptance at offset {offset} for value {value}"
            );
        }
    }
}

#[cfg(not(target_arch = "arm"))]
mod proptests {
    use proptest::collection::vec;
    use proptest::prelude::{ProptestConfig, Strategy, any, prop_assert, prop_assert_eq, proptest};

    use super::super::{
        FLOAT_OUT_BOY_DEFAULT_CONFIG, FloatOutBoyConfigImage, decode_led_config,
        validate_led_config,
    };

    fn write_bar(
        out: &mut [u8],
        anim_mode: u8,
        brightness: u16,
        primary: u8,
        secondary: u8,
        speed: u16,
    ) {
        out[0] = anim_mode;
        out[1..3].copy_from_slice(&brightness.to_be_bytes());
        out[3] = primary;
        out[4] = secondary;
        out[5..7].copy_from_slice(&speed.to_be_bytes());
    }

    fn write_strip(out: &mut [u8], order: u8, count: u8, color_order: u8, reverse: u8) {
        out[0] = order;
        out[1] = count;
        out[2] = color_order;
        out[3] = reverse;
    }

    fn arb_bar_fields() -> impl Strategy<Value = (u8, u16, u8, u8, u16)> {
        (0_u8..=8, 0_u16..=10_000, 0_u8..=31, 0_u8..=31, any::<u16>())
    }

    fn arb_strip_fields() -> impl Strategy<Value = (u8, u8, u8, u8)> {
        (0_u8..=3, any::<u8>(), 0_u8..=3, 0_u8..=1)
    }

    fn arb_valid_led_slice() -> impl Strategy<Value = [u8; 67]> {
        (
            (0_u8..=1, 0_u8..=1, 0_u8..=3, 0_u8..=3, 0_u8..=1, 0_u8..=1),
            (
                arb_bar_fields(),
                arb_bar_fields(),
                arb_bar_fields(),
                arb_bar_fields(),
                arb_bar_fields(),
            ),
            (
                0_u16..=10_000,
                0_u16..=10_000,
                0_u8..=1,
                0_u16..=10_000,
                0_u16..=10_000,
                any::<u16>(),
            ),
            (0_u8..=3, 0_u8..=2, 0_u8..=1),
            (arb_strip_fields(), arb_strip_fields(), arb_strip_fields()),
        )
            .prop_map(|(header, bars, status, hw, strips)| {
                let mut slice = [0_u8; 67];
                slice[0] = header.0;
                slice[1] = header.1;
                slice[2] = header.2;
                slice[3] = header.3;
                slice[4] = header.4;
                slice[5] = header.5;
                write_bar(
                    &mut slice[6..13],
                    bars.0.0,
                    bars.0.1,
                    bars.0.2,
                    bars.0.3,
                    bars.0.4,
                );
                write_bar(
                    &mut slice[13..20],
                    bars.1.0,
                    bars.1.1,
                    bars.1.2,
                    bars.1.3,
                    bars.1.4,
                );
                write_bar(
                    &mut slice[20..27],
                    bars.2.0,
                    bars.2.1,
                    bars.2.2,
                    bars.2.3,
                    bars.2.4,
                );
                write_bar(
                    &mut slice[27..34],
                    bars.3.0,
                    bars.3.1,
                    bars.3.2,
                    bars.3.3,
                    bars.3.4,
                );
                slice[34..36].copy_from_slice(&status.0.to_be_bytes());
                slice[36..38].copy_from_slice(&status.1.to_be_bytes());
                slice[38] = status.2;
                slice[39..41].copy_from_slice(&status.3.to_be_bytes());
                slice[41..43].copy_from_slice(&status.4.to_be_bytes());
                slice[43..45].copy_from_slice(&status.5.to_be_bytes());
                write_bar(
                    &mut slice[45..52],
                    bars.4.0,
                    bars.4.1,
                    bars.4.2,
                    bars.4.3,
                    bars.4.4,
                );
                slice[52] = hw.0;
                slice[53] = hw.1;
                slice[54] = hw.2;
                write_strip(
                    &mut slice[55..59],
                    strips.0.0,
                    strips.0.1,
                    strips.0.2,
                    strips.0.3,
                );
                write_strip(
                    &mut slice[59..63],
                    strips.1.0,
                    strips.1.1,
                    strips.1.2,
                    strips.1.3,
                );
                write_strip(
                    &mut slice[63..67],
                    strips.2.0,
                    strips.2.1,
                    strips.2.2,
                    strips.2.3,
                );
                slice
            })
    }

    proptest! {
        #![proptest_config(ProptestConfig {
            cases: 128,
            failure_persistence: None,
            ..ProptestConfig::default()
        })]

        #[test]
        fn arbitrary_67_byte_led_slices_agree_between_validate_and_decode(
            led_slice in vec(any::<u8>(), 67),
        ) {
            let mut bytes = FLOAT_OUT_BOY_DEFAULT_CONFIG;
            bytes[180..247].copy_from_slice(&led_slice);

            let validated = validate_led_config(&bytes);
            let decoded = decode_led_config(&bytes);
            let serialized = FloatOutBoyConfigImage::from_serialized(&bytes);

            prop_assert_eq!(
                validated.is_some(),
                decoded.is_some(),
                "validate_led_config and decode_led_config must agree for arbitrary 67-byte slices"
            );
            prop_assert_eq!(
                serialized.is_some(),
                validated.is_some(),
                "from_serialized must agree with validate_led_config when only LED bytes vary"
            );
            if let Some(image) = serialized {
                prop_assert_eq!(
                    image.led_configs(),
                    decoded,
                    "decoded LED configs from serialized image must match decode_led_config"
                );
            }
        }

        #[test]
        fn valid_led_slices_accept_and_invalid_booleans_enums_ratios_or_divisors_reject(
            led_slice in arb_valid_led_slice(),
            bool_idx in 0_usize..8,
            bad_bool in 2_u8..=u8::MAX,
            enum_idx in 0_usize..10,
            enum_val in any::<u8>(),
            ratio_idx in 0_usize..9,
            bad_ratio in 10_001_u16..=u16::MAX,
            divisor_idx in 0_usize..5,
        ) {
            let mut valid_bytes = FLOAT_OUT_BOY_DEFAULT_CONFIG;
            valid_bytes[180..247].copy_from_slice(&led_slice);

            prop_assert!(
                validate_led_config(&valid_bytes).is_some(),
                "generated valid LED slice must pass validate_led_config"
            );
            prop_assert!(
                decode_led_config(&valid_bytes).is_some(),
                "generated valid LED slice must pass decode_led_config"
            );
            prop_assert!(
                FloatOutBoyConfigImage::from_serialized(&valid_bytes).is_some(),
                "generated valid LED slice must pass from_serialized"
            );

            let bool_offsets = [180_usize, 181, 184, 185, 218, 238, 242, 246];
            let mut bad_bool_bytes = valid_bytes;
            bad_bool_bytes[bool_offsets[bool_idx]] = bad_bool;
            prop_assert!(
                validate_led_config(&bad_bool_bytes).is_none(),
                "noncanonical boolean byte must fail validate_led_config"
            );
            prop_assert!(
                decode_led_config(&bad_bool_bytes).is_none(),
                "noncanonical boolean byte must fail decode_led_config"
            );
            prop_assert!(
                FloatOutBoyConfigImage::from_serialized(&bad_bool_bytes).is_none(),
                "noncanonical boolean byte must fail from_serialized"
            );

            let enum_specs = [
                (182_usize, 4_u8),
                (183, 4),
                (186, 9),
                (189, 32),
                (190, 32),
                (232, 4),
                (233, 3),
                (234, 2),
                (235, 4),
                (237, 4),
            ];
            let (enum_offset, first_invalid) = enum_specs[enum_idx];
            let bad_enum = first_invalid.saturating_add(enum_val % (u8::MAX - first_invalid + 1));
            let mut bad_enum_bytes = valid_bytes;
            bad_enum_bytes[enum_offset] = bad_enum;
            prop_assert!(
                validate_led_config(&bad_enum_bytes).is_none(),
                "out-of-range enum byte must fail validate_led_config"
            );
            prop_assert!(
                decode_led_config(&bad_enum_bytes).is_none(),
                "out-of-range enum byte must fail decode_led_config"
            );
            prop_assert!(
                FloatOutBoyConfigImage::from_serialized(&bad_enum_bytes).is_none(),
                "out-of-range enum byte must fail from_serialized"
            );

            let ratio_offsets = [187_usize, 194, 201, 208, 214, 216, 219, 221, 226];
            let mut bad_ratio_bytes = valid_bytes;
            let ratio_offset = ratio_offsets[ratio_idx];
            bad_ratio_bytes[ratio_offset..ratio_offset + 2]
                .copy_from_slice(&bad_ratio.to_be_bytes());
            prop_assert!(
                validate_led_config(&bad_ratio_bytes).is_none(),
                "out-of-range scaled ratio must fail validate_led_config"
            );
            prop_assert!(
                decode_led_config(&bad_ratio_bytes).is_none(),
                "out-of-range scaled ratio must fail decode_led_config"
            );
            prop_assert!(
                FloatOutBoyConfigImage::from_serialized(&bad_ratio_bytes).is_none(),
                "out-of-range scaled ratio must fail from_serialized"
            );

            let divisor_specs = [
                (153_usize, 2_usize),
                (155, 1),
                (250, 2),
                (254, 2),
                (258, 2),
            ];
            let (divisor_offset, divisor_width) = divisor_specs[divisor_idx];
            let mut bad_divisor_bytes = valid_bytes;
            bad_divisor_bytes[divisor_offset..divisor_offset + divisor_width].fill(0);
            prop_assert!(
                validate_led_config(&bad_divisor_bytes).is_some(),
                "non-LED semantic divisor mutation must leave LED validation valid"
            );
            prop_assert!(
                FloatOutBoyConfigImage::from_serialized(&bad_divisor_bytes).is_none(),
                "zero semantic divisor must be rejected by from_serialized"
            );
        }
    }
}
