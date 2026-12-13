//! Compatibility with the wire data shipped before the SDK migration.
use super::FloatOutBoyConfigImage as Image;
use vescpkg_rs::{ConfigError, VescConfig};

const DEPLOYED: &[u8; 282] = include_bytes!("../conf/default_config.dat");

#[test]
fn imported_configuration_keeps_the_deployed_packet_and_metadata() {
    assert_eq!(Image::LEN, DEPLOYED.len());
    assert_eq!(Image::SIGNATURE, 0x191a_6c1b);
    assert_eq!(&Image::DEFAULT_BYTES, DEPLOYED);
    assert_eq!(
        Image::XML,
        include_bytes!("../conf/float_out_boy_config.dat")
    );
    assert_eq!(Image::default().encode().unwrap(), *DEPLOYED);
    assert_eq!(Image::decode(DEPLOYED).unwrap().as_bytes(), DEPLOYED);
    assert_eq!(core::mem::size_of::<Image>(), DEPLOYED.len());
}

#[test]
fn schema_distinguishes_bad_length_signature_and_semantics() {
    for len in 0..DEPLOYED.len() {
        assert_eq!(Image::decode(&DEPLOYED[..len]), Err(ConfigError::Length));
    }
    assert_eq!(Image::decode(&[0; 283]), Err(ConfigError::Length));
    for i in 0..4 {
        let mut bytes = *DEPLOYED;
        bytes[i] ^= 1;
        assert_eq!(Image::decode(&bytes), Err(ConfigError::Signature));
    }
    let mut bytes = *DEPLOYED;
    bytes[18..20].fill(0);
    assert!(matches!(
        Image::decode(&bytes),
        Err(ConfigError::InvalidValue(_))
    ));
}

#[test]
fn every_single_bit_edit_preserves_the_existing_acceptance_policy_and_wire_bytes() {
    let mut settings = vescpkg_rs::Settings::<Image>::default();
    for byte in 0..DEPLOYED.len() {
        for bit in 0..8 {
            let mut bytes = *DEPLOYED;
            bytes[byte] ^= 1 << bit;
            let candidate = Image(vescpkg_rs::CustomConfigImage::from_raw_bytes(bytes));
            let accepted = bytes[..4] == DEPLOYED[..4] && candidate.has_valid_semantics();
            let before = settings.encode().unwrap();
            assert_eq!(
                settings.apply_bytes(&bytes).is_ok(),
                accepted,
                "byte {byte}, bit {bit}"
            );
            let expected = if accepted { bytes } else { before };
            assert_eq!(settings.as_bytes(), expected);
            assert_eq!(settings.encode().unwrap(), expected);
        }
    }
}

#[test]
fn tune_reset_touches_only_the_deployed_tuning_fields() {
    for i in 0..Image::LEN {
        assert_eq!(
            super::is_tune_default_byte(i),
            matches!(
                i, 4..=17 | 24..=27 | 87..=94 | 97..=98 | 108..=117 | 119..=134 | 143..=179 | 248
            ),
            "wire offset {i}"
        );
    }
}

#[test]
fn shared_led_cursor_uses_matching_scales_for_each_bar_and_status_ratio() {
    for scale in [
        Image::SCALE_LEDS_REAR_BRIGHTNESS,
        Image::SCALE_LEDS_HEADLIGHTS_BRIGHTNESS,
        Image::SCALE_LEDS_TAILLIGHTS_BRIGHTNESS,
        Image::SCALE_LEDS_STATUS_IDLE_BRIGHTNESS,
        Image::SCALE_LEDS_STATUS_BRIGHTNESS_HEADLIGHTS_OFF,
        Image::SCALE_LEDS_STATUS_BRIGHTNESS_HEADLIGHTS_ON,
        Image::SCALE_LEDS_STATUS_MOTOR_UTILIZATION_THRESHOLD,
        Image::SCALE_LEDS_STATUS_RED_BAR_PERCENTAGE,
    ] {
        assert_eq!(
            scale.to_bits(),
            Image::SCALE_LEDS_FRONT_BRIGHTNESS.to_bits()
        );
    }
    for scale in [
        Image::SCALE_LEDS_REAR_SPEED,
        Image::SCALE_LEDS_HEADLIGHTS_SPEED,
        Image::SCALE_LEDS_TAILLIGHTS_SPEED,
        Image::SCALE_LEDS_STATUS_IDLE_SPEED,
    ] {
        assert_eq!(scale.to_bits(), Image::SCALE_LEDS_FRONT_SPEED.to_bits());
    }
}
