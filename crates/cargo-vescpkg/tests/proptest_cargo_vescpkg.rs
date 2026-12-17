//! Property-based tests for `cargo-vescpkg` package decoding, QML inflation, and digests.

use cargo_vescpkg::package::{Package, sha256_hex};
use proptest::collection::vec;
use proptest::prelude::{ProptestConfig, Strategy, any, prop_assert, prop_assert_eq, proptest};

fn utf8_string(max_chars: usize) -> impl Strategy<Value = String> {
    vec(any::<char>(), 0..=max_chars).prop_map(|chars| chars.into_iter().collect())
}

fn non_empty_utf8_string(max_chars: usize) -> impl Strategy<Value = String> {
    vec(any::<char>(), 1..=max_chars).prop_map(|chars| chars.into_iter().collect())
}

fn adler32(bytes: &[u8]) -> u32 {
    const MOD_ADLER: u32 = 65_521;
    let mut s1 = 1_u32;
    let mut s2 = 0_u32;
    for &byte in bytes {
        s1 = (s1 + u32::from(byte)) % MOD_ADLER;
        s2 = (s2 + s1) % MOD_ADLER;
    }
    (s2 << 16) | s1
}

fn q_compress_stored(data: &[u8]) -> Vec<u8> {
    let total_len = u32::try_from(data.len()).expect("test payload fits u32");
    let mut out = Vec::with_capacity(4 + 2 + data.len() + 16);
    out.extend_from_slice(&total_len.to_be_bytes());
    out.extend_from_slice(&[0x78, 0x01]);
    if data.is_empty() {
        out.extend_from_slice(&[0x01, 0x00, 0x00, 0xff, 0xff]);
    } else {
        let mut chunks = data.chunks(65_535).peekable();
        while let Some(chunk) = chunks.next() {
            let is_last = chunks.peek().is_none();
            let len = u16::try_from(chunk.len()).expect("chunk fits u16");
            let nlen = !len;
            out.push(u8::from(is_last));
            out.extend_from_slice(&len.to_le_bytes());
            out.extend_from_slice(&nlen.to_le_bytes());
            out.extend_from_slice(chunk);
        }
    }
    out.extend_from_slice(&adler32(data).to_be_bytes());
    out
}

fn append_wire_field(raw: &mut Vec<u8>, key: &str, value: &[u8]) {
    raw.extend_from_slice(key.as_bytes());
    raw.push(0);
    raw.extend_from_slice(
        &i32::try_from(value.len())
            .expect("field fits i32")
            .to_be_bytes(),
    );
    raw.extend_from_slice(value);
}

fn encode_wire_package(
    name: &str,
    description: &str,
    description_md: &str,
    lisp_data: &[u8],
    qml_file: Option<&str>,
    fullscreen: bool,
    mode_before_qml: bool,
) -> Vec<u8> {
    let mut raw = b"VESC Packet\0".to_vec();
    append_wire_field(&mut raw, "name", name.as_bytes());
    append_wire_field(&mut raw, "description", description.as_bytes());
    append_wire_field(&mut raw, "description_md", description_md.as_bytes());
    if !lisp_data.is_empty() {
        append_wire_field(&mut raw, "lispData", lisp_data);
    }
    if let Some(qml) = qml_file {
        let flag = [u8::from(fullscreen)];
        if mode_before_qml {
            append_wire_field(&mut raw, "qmlIsFullscreen", &flag);
            append_wire_field(&mut raw, "qmlFile", qml.as_bytes());
        } else {
            append_wire_field(&mut raw, "qmlFile", qml.as_bytes());
            append_wire_field(&mut raw, "qmlIsFullscreen", &flag);
        }
    }
    q_compress_stored(&raw)
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 96, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn package_wire_round_trips_arbitrary_utf8_payloads_and_fullscreen_mode(
        name in utf8_string(64),
        description in utf8_string(128),
        description_md in utf8_string(128),
        lisp_data in vec(any::<u8>(), 0..512),
        qml_opt in proptest::option::of(non_empty_utf8_string(256)),
        fullscreen in any::<bool>(),
        mode_before_qml in any::<bool>(),
    ) {
        let (lisp_payload, qml_payload) = if lisp_data.is_empty() && qml_opt.is_none() {
            (vec![0_u8, 0], None)
        } else {
            (lisp_data, qml_opt)
        };

        let encoded = encode_wire_package(
            &name,
            &description,
            &description_md,
            &lisp_payload,
            qml_payload.as_deref(),
            fullscreen,
            mode_before_qml,
        );
        let decoded = Package::from_bytes(&encoded).expect("valid encoded package");

        prop_assert_eq!(decoded.name, name);
        prop_assert_eq!(decoded.description, description);
        prop_assert_eq!(decoded.description_md, description_md);
        prop_assert_eq!(decoded.lisp_data, lisp_payload);
        match qml_payload {
            Some(expected_qml) => {
                let ui = decoded.qml_app_ui.expect("QML UI present");
                prop_assert_eq!(ui.source(), expected_qml.as_str());
                prop_assert_eq!(ui.is_fullscreen(), fullscreen);
            }
            None => prop_assert!(decoded.qml_app_ui.is_none()),
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 256, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn arbitrary_package_bytes_never_panic(bytes in vec(any::<u8>(), 0..2048)) {
        if let Ok(pkg) = Package::from_bytes(&bytes) {
            prop_assert!(!pkg.lisp_data.is_empty() || pkg.qml_app_ui.is_some());
        }
    }

    #[test]
    fn sha256_hex_is_deterministic_64_char_lowercase_hex(bytes in vec(any::<u8>(), 0..1024)) {
        let digest = sha256_hex(&bytes);
        prop_assert_eq!(digest.len(), 64);
        prop_assert!(digest.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f')));
        prop_assert_eq!(digest, sha256_hex(&bytes));
    }
}

#[cfg(feature = "cli")]
mod cli_proptests {
    use cargo_vescpkg::package_install::qml_uncompress;
    use proptest::collection::vec;
    use proptest::prelude::{ProptestConfig, any, prop_assert_eq, proptest};

    use super::{q_compress_stored, utf8_string};

    proptest! {
        #![proptest_config(ProptestConfig { cases: 96, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn qml_uncompress_round_trips_stored_zlib_utf8(script in utf8_string(512)) {
            let compressed = q_compress_stored(script.as_bytes());
            let decoded = qml_uncompress(&compressed).expect("valid qCompress UTF-8 QML");
            prop_assert_eq!(decoded, script);
        }
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: 256, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn qml_uncompress_arbitrary_bytes_never_panics(bytes in vec(any::<u8>(), 0..1024)) {
            let _ = qml_uncompress(&bytes);
        }
    }
}
