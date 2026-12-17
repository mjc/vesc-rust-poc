//! Property-based tests for `vescpkg-rs-sys` Express parsers.
#![cfg(not(target_arch = "arm"))]

use proptest::prelude::*;
use vescpkg_rs_sys::express::{
    EXPRESS_NATIVE_LIB_MAGIC, EXPRESS_NATIVE_LIB_RELOC_MAGIC, ExpressNativeContainer,
    ExpressNativeImage, ExpressTable, ExpressTarget,
};

proptest! {
    #![proptest_config(ProptestConfig { cases: 192, failure_persistence: None, .. ProptestConfig::default() })]

    #[test]
    fn arbitrary_image_bytes_never_panic(target in 0_u8..4, bytes in proptest::collection::vec(any::<u8>(), 0..4096)) {
        let target = match target { 0 => ExpressTarget::Esp32C3, 1 => ExpressTarget::Esp32C6, 2 => ExpressTarget::Esp32P4, _ => ExpressTarget::Esp32S3 };
        let _ = ExpressNativeImage::parse(target, &bytes);
    }

    #[test]
    fn arbitrary_container_bytes_never_panic(bytes in proptest::collection::vec(any::<u8>(), 0..4096)) {
        let _ = ExpressNativeContainer::parse(&bytes);
    }

    #[test]
    fn arbitrary_table_words_never_panic(words in proptest::collection::vec(any::<u32>(), 0..512)) {
        let _ = ExpressTable::load(&words);
    }
}

fn valid_container(relocation_offset: u32) -> Vec<u8> {
    let mut bytes = Vec::new();
    bytes.extend_from_slice(&EXPRESS_NATIVE_LIB_RELOC_MAGIC.to_be_bytes());
    bytes.extend_from_slice(&2_u32.to_le_bytes());
    bytes.extend_from_slice(&4_u32.to_le_bytes());
    bytes.extend_from_slice(&8_u32.to_le_bytes());
    bytes.extend_from_slice(&0_u32.to_le_bytes());
    bytes.extend_from_slice(&1_u32.to_le_bytes());
    bytes.extend_from_slice(&relocation_offset.to_le_bytes());
    bytes.extend_from_slice(&[0; 12]);
    bytes
}

#[test]
fn valid_empty_relocation_container_parses_and_invalid_offsets_fail() {
    let bytes = valid_container(0);
    let parsed = ExpressNativeContainer::parse(&bytes).expect("valid container");
    assert_eq!(parsed.code_size(), 4);
    assert_eq!(parsed.data_size(), 8);

    for offset in [1, 2, 3, 4, 8, u32::MAX] {
        let malformed = valid_container(offset);
        assert!(ExpressNativeContainer::parse(&malformed).is_err());
    }
}

#[test]
fn xip_image_header_is_checked() {
    let mut bytes = vec![0; 13];
    bytes[..4].copy_from_slice(&EXPRESS_NATIVE_LIB_MAGIC.to_be_bytes());
    assert!(ExpressNativeImage::parse(ExpressTarget::Esp32C3, &bytes).is_ok());
    bytes[0] ^= 1;
    assert!(ExpressNativeImage::parse(ExpressTarget::Esp32C3, &bytes).is_err());
}
