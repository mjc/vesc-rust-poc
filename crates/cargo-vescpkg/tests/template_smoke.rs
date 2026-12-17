//! Standalone smoke tests for all `cargo vescpkg new` templates.
//!
//! Exercises host `FirmwareTest` simulation, strict ELF/builtin/panic auditing,
//! `.vescpkg` packaging, `size-report`, `inspect`, and `doctor` outside the
//! workspace tree without requiring hardware or network access.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .expect("workspace root")
        .to_path_buf()
}

fn cargo_vescpkg_bin() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_cargo-vescpkg"))
}

fn run_checked(command: &mut Command, label: &str) -> String {
    let output = command.output().expect(label);
    assert!(
        output.status.success(),
        "{label} failed (status {:?}):\nstdout:\n{}\nstderr:\n{}",
        output.status,
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );
    String::from_utf8(output.stdout).expect("UTF-8 stdout")
}

#[test]
fn doctor_json_reports_ready_host_toolchain() {
    let stdout = run_checked(
        Command::new(cargo_vescpkg_bin()).args(["doctor", "--json"]),
        "cargo vescpkg doctor --json",
    );
    let report: serde_json::Value = serde_json::from_str(&stdout).expect("doctor JSON");
    assert_eq!(report["ok"], serde_json::Value::Bool(true));
    assert_eq!(report["arm_target"], "thumbv7em-none-eabihf");
}

#[test]
fn all_generated_templates_test_audit_size_and_inspect_standalone() {
    let sdk_root = workspace_root();
    let temp = tempfile::tempdir().expect("standalone temp dir");
    let bin = cargo_vescpkg_bin();
    let shared_target_dir = temp.path().join("shared-target");

    for (template, pkg_name) in [
        ("minimal", "smoke-minimal"),
        ("monitor", "smoke-monitor"),
        ("worker", "smoke-worker"),
    ] {
        let pkg_dir = temp.path().join(pkg_name);
        run_checked(
            Command::new(&bin)
                .args(["new", pkg_name, "--template", template, "--path"])
                .arg(&pkg_dir)
                .arg("--sdk-path")
                .arg(&sdk_root),
            &format!("scaffold {template} template"),
        );

        // Reuse workspace Cargo.lock so standalone builds resolve completely offline.
        fs::copy(sdk_root.join("Cargo.lock"), pkg_dir.join("Cargo.lock"))
            .expect("copy Cargo.lock for offline resolution");

        let manifest_path = pkg_dir.join("Cargo.toml");

        // 1. Run built-in host FirmwareTest simulation.
        run_checked(
            Command::new(env!("CARGO"))
                .env("CARGO_TARGET_DIR", &shared_target_dir)
                .args(["test", "--offline", "--manifest-path"])
                .arg(&manifest_path),
            &format!("host FirmwareTest simulation for {template}"),
        );

        // 2. Run `cargo vescpkg check` (builds ARM release ELF, runs strict builtin + panic audit,
        //    packs and validates `.vescpkg`).
        let archive_stdout = run_checked(
            Command::new(&bin)
                .env("CARGO_TARGET_DIR", &shared_target_dir)
                .args(["check", "--manifest-path"])
                .arg(&manifest_path)
                .args(["-p", pkg_name, "--compression", "fast"]),
            &format!("cargo vescpkg check for {template}"),
        );
        let archive_path = PathBuf::from(
            archive_stdout
                .trim()
                .strip_prefix("Package check passed: ")
                .unwrap_or_else(|| {
                    panic!("expected `Package check passed: <path>`, got `{archive_stdout}`")
                }),
        );
        assert!(
            archive_path.is_file(),
            "check must emit archive path, got `{}`",
            archive_path.display()
        );

        // 3. Run explicit `audit` alias against the package (strict builtins + panic check).
        run_checked(
            Command::new(&bin)
                .env("CARGO_TARGET_DIR", &shared_target_dir)
                .args(["audit", "--manifest-path"])
                .arg(&manifest_path)
                .args(["-p", pkg_name]),
            &format!("cargo vescpkg audit for {template}"),
        );

        // 4. Run `inspect --json` on the assembled `.vescpkg`.
        let inspect_stdout = run_checked(
            Command::new(&bin)
                .args(["inspect", "--json"])
                .arg(&archive_path),
            &format!("cargo vescpkg inspect --json for {template}"),
        );
        let inspected: serde_json::Value =
            serde_json::from_str(&inspect_stdout).expect("inspect JSON");
        assert!(
            inspected["lisp_data_bytes"].as_u64().unwrap_or(0) > 0,
            "expected non-empty Lisp loader payload for {template}: {inspected}"
        );

        // 5. Run `size` alias with `--vescpkg --json`.
        let size_stdout = run_checked(
            Command::new(&bin)
                .args(["size", "--vescpkg"])
                .arg(&archive_path)
                .arg("--json"),
            &format!("cargo vescpkg size --vescpkg --json for {template}"),
        );
        let size_report: serde_json::Value = serde_json::from_str(&size_stdout).expect("size JSON");
        assert!(
            size_report["package"]["vescpkg_bytes"]
                .as_u64()
                .unwrap_or(0)
                > 0,
            "expected archive bytes in size report for {template}: {size_report}"
        );
    }
}
