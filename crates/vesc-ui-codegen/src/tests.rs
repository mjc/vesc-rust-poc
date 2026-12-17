use super::{
    CodegenError, GeneratedUiBundle, UiMetadata, bundle::safe_path, stage_generated_bundle,
};
use std::path::Path;

fn banner(title: &str) -> GeneratedUiBundle {
    let layout = crate::vesc_ui! {
        metadata: UiMetadata {
            package_id: "display".into(), title: "Display".into(),
            version: "2".into(), fullscreen: false, description: None,
        },
        screen home("Home") {
            section info("Information") {
                status_banner notice(title, "Use the controls")
            }
        }
    }
    .unwrap();
    GeneratedUiBundle::generate(&layout).unwrap()
}

#[test]
fn minimal_layout_has_balanced_qml_and_only_needed_components() {
    let bundle = banner("Ready");
    let mut depth = 0;
    for ch in bundle.ui_qml.chars() {
        if ch == '{' {
            depth += 1;
        }
        if ch == '}' {
            depth -= 1;
        }
        assert!(depth >= 0);
    }
    assert_eq!(depth, 0);
    assert_eq!(
        bundle
            .components
            .keys()
            .map(String::as_str)
            .collect::<Vec<_>>(),
        ["VescSectionCard.qml", "VescStatusBanner.qml"]
    );
    assert!(!bundle.ui_qml.contains("mCommands"));
}

#[test]
fn strings_cannot_terminate_bindings() {
    let bundle = banner("a\\\"\n\r\t\u{2028}\u{2029}b");
    assert!(bundle.ui_qml.contains(r#""a\\\"\n\r\t\u2028\u2029b""#));
}

#[test]
fn manifest_describes_all_non_manifest_bytes() {
    let bundle = banner("Temperature °C");
    let json: serde_json::Value = serde_json::from_str(&bundle.manifest_json).unwrap();
    let expected = bundle
        .files()
        .into_iter()
        .filter(|f| f.relative_path != "ui-manifest.json")
        .map(|f| {
            let digest = cargo_vescpkg::package::sha256_hex(f.contents.as_bytes());
            assert_eq!(digest, f.sha256);
            serde_json::json!({"path":f.relative_path,"bytes":f.contents.len(),"sha256":digest})
        })
        .collect::<Vec<_>>();
    assert_eq!(json["files"], serde_json::Value::Array(expected));
    assert_eq!(json["version"], "2");
    assert_eq!(json["package_id"], "display");
    assert_eq!(json["fullscreen"], false);
    assert_eq!(
        super::manifest::sha256_hex(b"abc"),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
}

#[test]
fn unsafe_paths_fail_before_writes() {
    let root = Path::new("invalid-assets");
    for name in [
        "../escape",
        "/absolute",
        "src/package_lib.bin",
        "C:\\outside",
        "a/../b",
        "a/./b",
    ] {
        assert!(matches!(
            safe_path(root, name),
            Err(CodegenError::UnsafePath(_))
        ));
    }
    let mut bundle = banner("Notice");
    bundle.components.insert("../ui.qml".into(), String::new());
    assert!(matches!(
        stage_generated_bundle(&bundle, root),
        Err(CodegenError::UnsafePath(_))
    ));
}

proptest::proptest! {
 #[test]
 fn qml_literal_round_trips(text in ".{1,100}"){
 let literal=super::qml::quote(&text).unwrap();
 proptest::prop_assert_eq!(serde_json::from_str::<String>(&literal).unwrap(),text);
 }
}
