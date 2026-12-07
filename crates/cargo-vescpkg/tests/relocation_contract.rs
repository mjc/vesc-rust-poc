//! End-to-end flat-image rejection.

use std::fs;
use std::path::Path;
use std::process::{Command, Output};

fn run_cargo_vescpkg_with_target(args: &[&str], target_dir: &Path) -> Output {
    Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .args(args)
        .env("CARGO_TARGET_DIR", target_dir)
        .output()
        .expect("run cargo-vescpkg")
}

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
fn builds_and_audits_a_standalone_staticlib_with_valid_loader_entrypoints() {
    let target = tempfile::tempdir().expect("fixture target directory");
    let output = build_fixture_in_target(Some("clean"), target.path());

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
    let audit = run_cargo_vescpkg_with_target(
        &["elf-audit", "--no-builtins", "--elf", &elf_arg],
        target.path(),
    );
    assert!(
        audit.status.success(),
        "{}",
        String::from_utf8_lossy(&audit.stderr)
    );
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

#[test]
fn elf_audit_no_builtins_keeps_strict_got_enforcement_for_marked_image_offset() {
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
    let elf_arg = elf.to_string_lossy().into_owned();
    let audit = run_cargo_vescpkg_with_target(
        &["elf-audit", "--no-builtins", "--elf", &elf_arg],
        target.path(),
    );
    assert!(
        !audit.status.success(),
        "elf-audit --no-builtins --elf must keep strict writable/GOT enforcement"
    );
    let error = String::from_utf8_lossy(&audit.stderr);
    assert!(error.contains(".got"), "{error}");
}

#[test]
fn elf_audit_and_build_reject_an_oversized_init_call_chain() {
    let target = tempfile::tempdir().expect("fixture target directory");
    let output = build_fixture_in_target(Some("oversized-init-stack"), target.path());

    assert!(!output.status.success());
    let error = String::from_utf8_lossy(&output.stderr);
    assert!(error.contains("1024-byte package init budget"), "{error}");

    let elf = target
        .path()
        .join("thumbv7em-none-eabihf/release/librelocation_package.elf");
    let elf_arg = elf.to_string_lossy().into_owned();
    let audit = run_cargo_vescpkg_with_target(&["elf-audit", "--elf", &elf_arg], target.path());
    assert!(!audit.status.success());
    let audit_error = String::from_utf8_lossy(&audit.stderr);
    assert!(
        audit_error.contains("1024-byte package init budget"),
        "{audit_error}"
    );
}

#[test]
fn elf_audit_and_build_reject_explicit_callback_and_undersized_thread_via_stack_audit() {
    let packet_target = tempfile::tempdir().expect("packet fixture target directory");
    let packet_output =
        build_fixture_in_target(Some("oversized-packet-stack-audit"), packet_target.path());
    assert!(!packet_output.status.success());
    let packet_error = String::from_utf8_lossy(&packet_output.stderr);
    assert!(
        packet_error.contains("read_settings") && packet_error.contains("1536"),
        "{packet_error}"
    );

    let thread_target = tempfile::tempdir().expect("thread fixture target directory");
    let thread_output =
        build_fixture_in_target(Some("oversized-thread-stack-audit"), thread_target.path());
    assert!(!thread_output.status.success());
    let thread_error = String::from_utf8_lossy(&thread_output.stderr);
    assert!(
        thread_error.contains("worker_thread_entry") && thread_error.contains("608-byte"),
        "{thread_error}"
    );
}
