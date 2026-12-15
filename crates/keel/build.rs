//! Builds Keel package assets, ARM linker config, and release `.vescpkg` archive.

#![deny(warnings, clippy::pedantic)]

#[path = "build_support.rs"]
mod build_support;

fn main() {
    generate_settings_assets();
    vescpkg_build_support::build_current_package();
    cargo_vescpkg::build_script::build_release_package();
}

fn generate_settings_assets() {
    use flate2::{Compression, write::ZlibEncoder};
    use std::{env, fs, io::Write as _, path::PathBuf};

    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("manifest dir"));
    let output = PathBuf::from(env::var_os("OUT_DIR").expect("output dir"));
    let schema_path = manifest.join("config.schema");
    println!("cargo::rerun-if-changed={}", schema_path.display());
    let schema = fs::read_to_string(&schema_path).expect("read Keel settings declaration");
    let (xml, rust, _) = build_support::generate(&schema).unwrap_or_else(|error| {
        panic!(
            "invalid Keel settings declaration {}: {error}",
            schema_path.display()
        );
    });
    let mut compressed = Vec::new();
    compressed.extend_from_slice(
        &u32::try_from(xml.len())
            .expect("XML length fits u32")
            .to_be_bytes(),
    );
    let mut encoder = ZlibEncoder::new(Vec::new(), Compression::default());
    encoder
        .write_all(xml.as_bytes())
        .expect("compress Keel settings XML");
    compressed.extend_from_slice(
        &encoder
            .finish()
            .expect("finish Keel settings XML compression"),
    );
    fs::write(output.join("config_xml.xml"), xml).expect("write generated Keel XML");
    fs::write(output.join("config_xml.dat"), compressed).expect("write compressed Keel XML");
    fs::write(output.join("keel_settings.rs"), rust)
        .expect("write generated Keel setting constants");
}
