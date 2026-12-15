//! End-to-end checks for plain `cargo build --release` packaging of `crates/keel`.

#![deny(warnings, clippy::pedantic)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::OnceLock;
use std::time::Duration;

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .and_then(Path::parent)
        .expect("workspace root")
        .to_path_buf()
}

fn run_cargo(cwd: &Path, args: &[&str], target_dir: &Path) -> Output {
    Command::new(env!("CARGO"))
        .current_dir(cwd)
        .args(args)
        .env("CARGO_TARGET_DIR", target_dir)
        .output()
        .expect("run cargo")
}

fn cargo_vescpkg_bin(root: &Path) -> PathBuf {
    static BIN: OnceLock<PathBuf> = OnceLock::new();
    BIN.get_or_init(|| {
        let out = Command::new(env!("CARGO"))
            .current_dir(root)
            .args([
                "build",
                "--quiet",
                "-p",
                "cargo-vescpkg",
                "--bin",
                "cargo-vescpkg",
                "--message-format=json",
            ])
            .output()
            .expect("build cargo-vescpkg binary");
        assert!(
            out.status.success(),
            "failed to build cargo-vescpkg binary:\n{}",
            String::from_utf8_lossy(&out.stderr)
        );
        let stdout = String::from_utf8(out.stdout).expect("utf8 cargo json output");
        for line in stdout.lines() {
            let Ok(value) = serde_json::from_str::<serde_json::Value>(line) else {
                continue;
            };
            if value.get("reason").and_then(serde_json::Value::as_str) == Some("compiler-artifact")
                && value
                    .pointer("/target/name")
                    .and_then(serde_json::Value::as_str)
                    == Some("cargo-vescpkg")
                && let Some(exe) = value.get("executable").and_then(serde_json::Value::as_str)
            {
                return PathBuf::from(exe);
            }
        }
        panic!("cargo-vescpkg executable path not found in cargo build JSON output");
    })
    .clone()
}

fn run_cargo_vescpkg(root: &Path, cwd: &Path, args: &[&str], target_dir: &Path) -> Output {
    Command::new(cargo_vescpkg_bin(root))
        .current_dir(cwd)
        .args(args)
        .env("CARGO_TARGET_DIR", target_dir)
        .output()
        .expect("run cargo-vescpkg")
}

fn assert_keel_excludes_cli_dependency(root: &Path, keel_dir: &Path) {
    let keel_manifest =
        fs::read_to_string(keel_dir.join("Cargo.toml")).expect("read crates/keel/Cargo.toml");
    assert!(
        !keel_manifest.contains("vescpkg-keel"),
        "firmware crate crates/keel must not depend on vescpkg-keel"
    );
    let tree = Command::new(env!("CARGO"))
        .current_dir(root)
        .args([
            "tree", "-p", "keel", "--edges", "normal", "--prefix", "none",
        ])
        .output()
        .expect("run cargo tree -p keel");
    assert!(
        tree.status.success(),
        "cargo tree -p keel failed:\n{}",
        String::from_utf8_lossy(&tree.stderr)
    );
    let tree_stdout = String::from_utf8_lossy(&tree.stdout);
    assert!(
        !tree_stdout.contains("vescpkg-keel"),
        "keel normal dependency graph must not include vescpkg-keel:\n{tree_stdout}"
    );
}

fn assert_decoded_vescpkg(keel_dir: &Path, expected_pkg: &Path) -> Vec<u8> {
    assert!(
        expected_pkg.is_file(),
        "expected generated archive at {}",
        expected_pkg.display()
    );
    let pkg_bytes = fs::read(expected_pkg).expect("read generated Keel .vescpkg");
    assert!(
        !pkg_bytes.is_empty(),
        "generated .vescpkg must be non-empty"
    );
    let expected_readme =
        fs::read_to_string(keel_dir.join("package/README.md")).expect("read Keel package README");
    let expected_qml =
        fs::read_to_string(keel_dir.join("package/ui.qml")).expect("read Keel package QML");
    let decoded =
        cargo_vescpkg::package::Package::from_bytes(&pkg_bytes).expect("decode Keel .vescpkg");
    assert_eq!(decoded.name, "Keel");
    assert_eq!(decoded.description_md, expected_readme);
    assert!(decoded.description.contains("Keel"));
    assert!(!decoded.lisp_data.is_empty());
    let qml = decoded.qml_app_ui.expect("Keel must include QML UI");
    assert_eq!(qml.source(), expected_qml);
    assert!(!qml.is_fullscreen());
    pkg_bytes
}

fn assert_elf_audit_and_size_report(root: &Path, target_dir: &Path, pkg_len: usize) {
    let stale = target_dir.join("thumbv7em-none-eabihf/release/keel");
    fs::create_dir_all(stale.parent().expect("stale parent dir")).expect("create stale parent");
    fs::write(stale, b"stale direct build").expect("write stale direct build");
    let audit = run_cargo_vescpkg(root, root, &["elf-audit", "-p", "keel"], target_dir);
    assert!(
        audit.status.success(),
        "elf-audit -p keel failed:\n{}",
        String::from_utf8_lossy(&audit.stderr)
    );
    let report = run_cargo_vescpkg(
        root,
        root,
        &["size-report", "-p", "keel", "--json"],
        target_dir,
    );
    assert!(
        report.status.success(),
        "size-report -p keel failed:\n{}",
        String::from_utf8_lossy(&report.stderr)
    );
    let parsed: serde_json::Value =
        serde_json::from_slice(&report.stdout).expect("parse size-report JSON");
    assert!(parsed["total_alloc_bytes"].as_u64().unwrap_or(0) > 0);
    assert!(parsed["flat_bin_bytes"].as_u64().unwrap_or(0) > 0);
    assert_eq!(
        parsed["package"]["vescpkg_bytes"].as_u64(),
        Some(pkg_len as u64)
    );
    assert!(
        parsed["package"]["native_import_bytes"]
            .as_u64()
            .unwrap_or(0)
            > 0
    );
}

#[test]
fn plain_cargo_build_release_generates_and_regenerates_deployable_keel_vescpkg() {
    let root = workspace_root();
    let keel_dir = root.join("crates/keel");
    assert!(
        keel_dir.join("Cargo.toml").is_file(),
        "expected crates/keel/Cargo.toml to exist"
    );
    assert!(
        !root.join("examples/keel").exists(),
        "examples/keel should be moved to crates/keel"
    );
    assert_keel_excludes_cli_dependency(&root, &keel_dir);

    let target_dir = tempfile::tempdir().expect("isolated target dir");
    let expected_pkg = target_dir
        .path()
        .join("vescpkg/Keel-0.1.0/Keel-0.1.0.vescpkg");

    // 1. Clean build via `cargo build --release -p keel` from workspace root.
    let clean = run_cargo(
        &root,
        &["build", "--release", "-p", "keel"],
        target_dir.path(),
    );
    assert!(
        clean.status.success(),
        "clean `cargo build --release -p keel` failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&clean.stdout),
        String::from_utf8_lossy(&clean.stderr),
    );
    let pkg_bytes = assert_decoded_vescpkg(&keel_dir, &expected_pkg);
    assert_elf_audit_and_size_report(&root, target_dir.path(), pkg_bytes.len());

    // 2. Delete the generated archive and rebuild with plain `cargo build --release` from `crates/keel`.
    fs::remove_file(&expected_pkg).expect("delete generated .vescpkg");
    assert!(!expected_pkg.exists());
    let from_crate_dir = run_cargo(&keel_dir, &["build", "--release"], target_dir.path());
    assert!(
        from_crate_dir.status.success(),
        "`cargo build --release` from crates/keel failed:\n{}",
        String::from_utf8_lossy(&from_crate_dir.stderr)
    );
    assert!(
        expected_pkg.is_file(),
        "deleted .vescpkg must be regenerated by `cargo build --release` from crates/keel"
    );
    let regenerated = fs::read(&expected_pkg).expect("read regenerated Keel .vescpkg");
    assert_eq!(regenerated, pkg_bytes, "regenerated archive should match");

    // 3. Steady-state incremental builds do not keep rewriting the archive.
    let _ = run_cargo(
        &root,
        &["build", "--release", "-p", "keel"],
        target_dir.path(),
    );
    let mtime_before = fs::metadata(&expected_pkg)
        .expect("archive metadata")
        .modified()
        .expect("archive mtime");
    std::thread::sleep(Duration::from_millis(50));
    let steady = run_cargo(
        &root,
        &["build", "--release", "-p", "keel"],
        target_dir.path(),
    );
    assert!(
        steady.status.success(),
        "steady-state `cargo build --release -p keel` failed:\n{}",
        String::from_utf8_lossy(&steady.stderr)
    );
    let mtime_after = fs::metadata(&expected_pkg)
        .expect("archive metadata")
        .modified()
        .expect("archive mtime");
    assert_eq!(
        mtime_before, mtime_after,
        "steady-state incremental build should not rewrite an up-to-date archive"
    );
}
