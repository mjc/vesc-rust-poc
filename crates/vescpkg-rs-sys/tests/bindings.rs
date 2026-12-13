//! Regenerate and verify the checked-in target-side bindgen declarations.

use std::{fs, path::PathBuf, string::ToString};

use quote::ToTokens;

#[test]
fn checked_in_bindgen_output_matches_the_pinned_header() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let header = manifest_dir.join("vendor/vesc_pkg_lib/vesc_c_if.h");
    let bindings_path = manifest_dir.join("vendor/vesc_pkg_lib/bindings.rs");
    let generated = ::bindgen::Builder::default()
        .header(header.to_string_lossy())
        .allowlist_type("^(vesc_c_if|lbm_array_header_t)$")
        .clang_arg("-DIS_VESC_LIB")
        .clang_arg("--target=arm-none-eabi")
        .clang_arg("-mcpu=cortex-m4")
        .clang_arg("-mfpu=fpv4-sp-d16")
        .clang_arg("-mfloat-abi=hard")
        .use_core()
        .layout_tests(false)
        .generate_comments(false)
        .generate()
        .expect("generate VESC C ABI bindings from the vendored header")
        .to_string();

    if std::env::var_os("UPDATE_VESC_BINDINGS").is_some() {
        fs::write(&bindings_path, &generated).expect("write regenerated VESC bindings");
    }

    let checked_in = fs::read_to_string(bindings_path).expect("read checked-in VESC bindings");
    let generated_tokens = syn::parse_file(&generated)
        .expect("parse regenerated VESC bindings")
        .to_token_stream()
        .to_string();
    let checked_in_tokens = syn::parse_file(&checked_in)
        .expect("parse checked-in VESC bindings")
        .to_token_stream()
        .to_string();
    assert_eq!(
        checked_in_tokens, generated_tokens,
        "VESC bindings differ from bindgen output"
    );
}
