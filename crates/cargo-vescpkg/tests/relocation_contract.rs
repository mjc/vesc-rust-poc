//! End-to-end flat-image rejection.

use std::fs;
use std::path::Path;
use std::process::{Command, Output};

fn build_fixture_in_target(feature: Option<&str>, target_dir: &Path) -> Output {
    let fixture = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/relocation-package");
    let workspace = tempfile::tempdir().expect("standalone fixture workspace");
    for path in ["Cargo.lock", "Cargo.toml", "src/main.rs"] {
        let destination = workspace.path().join(path);
        fs::create_dir_all(destination.parent().expect("fixture file parent"))
            .expect("fixture directory");
        fs::copy(fixture.join(path), destination).expect("copy fixture file");
    }
    let manifest = workspace.path().join("Cargo.toml");
    let mut command = Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"));
    command
        .args(["build", "-p", "relocation-package", "--manifest-path"])
        .arg(manifest)
        .env("CARGO_TARGET_DIR", target_dir);
    if let Some(feature) = feature {
        command.args(["--features", feature]);
    }
    command.output().expect("run cargo-vescpkg fixture build")
}

fn build_fixture(feature: Option<&str>) -> Output {
    let target = tempfile::tempdir().expect("fixture target directory");
    build_fixture_in_target(feature, target.path())
}

#[test]
fn rejects_a_writable_pointer_bearing_static() {
    let output = build_fixture(None);

    assert!(!output.status.success());
    let error = String::from_utf8_lossy(&output.stderr);
    assert!(error.contains("unmarked image-offset symbol"), "{error}");
}

#[test]
fn rejects_an_unmarked_pic_function_pointer() {
    let output = build_fixture(Some("unmarked-image-offset"));

    assert!(!output.status.success());
    let error = String::from_utf8_lossy(&output.stderr);
    assert!(error.contains("unmarked image-offset symbol"), "{error}");
}

#[test]
fn builds_a_standalone_staticlib_with_valid_loader_entrypoints() {
    let target = tempfile::tempdir().expect("fixture target directory");
    let output = build_fixture_in_target(Some("marked-image-offset"), target.path());

    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );

    let elf = target
        .path()
        .join("thumbv7em-none-eabihf/release/librelocation_package.elf");
    let pkg = target.path().join(
        "vescpkg/Relocation-rejection-fixture-0.1.0/Relocation-rejection-fixture-0.1.0.vescpkg",
    );
    let elf_arg = elf.to_string_lossy().into_owned();
    let pkg_arg = pkg.to_string_lossy().into_owned();
    let report = Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .args([
            "size-report",
            "--elf",
            &elf_arg,
            "--vescpkg",
            &pkg_arg,
            "--compare",
            &pkg_arg,
            "--json",
        ])
        .output()
        .expect("run cargo-vescpkg size-report");
    assert!(
        report.status.success(),
        "{}",
        String::from_utf8_lossy(&report.stderr)
    );
    let parsed: serde_json::Value =
        serde_json::from_slice(&report.stdout).expect("parse size-report JSON");
    assert!(parsed["total_alloc_bytes"].as_u64().unwrap_or(0) > 0);
    assert_eq!(parsed["double_soft_float_bytes"], 0);
    assert_eq!(parsed["comparison"]["vescpkg_delta_bytes"], 0);
    assert_eq!(parsed["comparison"]["native_payload_delta_bytes"], 0);
}
