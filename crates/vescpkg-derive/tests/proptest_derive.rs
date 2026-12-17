//! Property-based tests for `vescpkg-derive` macros.

use proptest::prelude::*;
use vescpkg_rs::{VescConfig, VescMessage};

#[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
struct PropertyMessage {
    flag: bool,
    byte: u8,
    word: u16,
    signed: i32,
    #[vesc_message(float32_auto)]
    compact: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
#[vesc_message(endian = "le")]
struct LittleEndianMessage {
    word: u32,
    flag: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
enum SingleVariant {
    #[vesc_message(id = 7)]
    Value(#[vesc_message(scale = 10.0, wire = i16)] f32),
}

#[derive(Debug, Clone, Copy, PartialEq, VescConfig)]
#[vesc_config(signature = [0x11, 0x22, 0x33, 0x44])]
struct PropertyConfig {
    enabled: bool,
    counter: u32,
    bytes: [u8; 3],
    #[vesc_config(scale = 100.0, wire = i16)]
    scaled: f32,
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 192, failure_persistence: None, .. ProptestConfig::default() })]

    #[test]
    fn message_round_trip_and_length_validation(flag in any::<bool>(), byte in any::<u8>(), word in any::<u16>(), signed in any::<i32>(), compact in -1000.0_f32..1000.0) {
        let value = PropertyMessage { flag, byte, word, signed, compact };
        let bytes = value.to_wire_bytes();
        let decoded = PropertyMessage::decode(&bytes).expect("decode generated message");
        prop_assert_eq!(decoded.flag, value.flag);
        prop_assert_eq!(decoded.byte, value.byte);
        prop_assert_eq!(decoded.word, value.word);
        prop_assert_eq!(decoded.signed, value.signed);
        prop_assert!(decoded.compact.is_finite());
        prop_assert_eq!(PropertyMessage::decode(&bytes[..bytes.len() - 1]), None);
        let mut trailing = bytes.to_vec();
        trailing.push(0);
        prop_assert_eq!(PropertyMessage::decode(&trailing), None);
        for invalid in 2_u8..=u8::MAX {
            let mut malformed = bytes;
            malformed[0] = invalid;
            prop_assert!(PropertyMessage::decode(&malformed).is_none());
        }
    }

    #[test]
    fn config_round_trip_and_truncation(enabled in any::<bool>(), counter in any::<u32>(), bytes in any::<[u8; 3]>(), scaled in -300.0_f32..300.0) {
        let config = PropertyConfig { enabled, counter, bytes, scaled };
        let image = config.to_image().expect("representable config");
        let decoded = PropertyConfig::from_serialized(image.as_bytes()).expect("decode config");
        prop_assert_eq!(decoded.enabled, config.enabled);
        prop_assert_eq!(decoded.counter, config.counter);
        prop_assert_eq!(decoded.bytes, config.bytes);
        prop_assert!((decoded.scaled - config.scaled).abs() <= 0.01);
        prop_assert!(PropertyConfig::from_serialized(&image.as_bytes()[..PropertyConfig::CONFIG_LEN - 1]).is_none());
    }

    #[test]
    fn little_endian_and_enum_payload_round_trip(word in any::<u32>(), flag in any::<bool>(), value in -3000.0_f32..3000.0) {
        let message = LittleEndianMessage { word, flag };
        prop_assert_eq!(LittleEndianMessage::decode(&message.to_wire_bytes()), Some(message));
        let variant = SingleVariant::Value(value);
        let mut bytes = [0_u8; SingleVariant::MAX_WIRE_LEN];
        let len = variant.encode(&mut bytes).expect("variant fits output");
        prop_assert!(SingleVariant::decode(&bytes[..len]).is_some());
    }

    #[test]
    fn arbitrary_bytes_never_panic(bytes in proptest::collection::vec(any::<u8>(), 0..256)) {
        let _ = PropertyMessage::decode(&bytes);
        let _ = LittleEndianMessage::decode(&bytes);
        let _ = SingleVariant::decode(&bytes);
        let _ = PropertyConfig::from_serialized(&bytes);
    }
}
