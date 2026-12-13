//! End-to-end tests for plain `cargo build --release` packaging of `crates/keel`.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::time::Duration;

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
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

fn run_cargo_vescpkg(cwd: &Path, args: &[&str], target_dir: &Path) -> Output {
    Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .current_dir(cwd)
        .args(args)
        .env("CARGO_TARGET_DIR", target_dir)
        .output()
        .expect("run cargo-vescpkg")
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
    assert!(
        expected_pkg.is_file(),
        "expected generated archive at {}",
        expected_pkg.display()
    );

    // Verify archive decodes and contains Keel's README, QML, and native payload.
    let pkg_bytes = fs::read(&expected_pkg).expect("read generated Keel .vescpkg");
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

    // Existing cargo-vescpkg inspection workflows work against the generated artifacts.
    // A previous direct ARM build can coexist with the host release build.
    // Audit and report on the ELF matching the newly staged package.
    let stale = target_dir.path().join("thumbv7em-none-eabihf/release/keel");
    fs::create_dir_all(stale.parent().unwrap()).unwrap();
    fs::write(stale, b"stale direct build").unwrap();
    let audit = run_cargo_vescpkg(&root, &["elf-audit", "-p", "keel"], target_dir.path());
    assert!(
        audit.status.success(),
        "elf-audit -p keel failed:\n{}",
        String::from_utf8_lossy(&audit.stderr)
    );
    let report = run_cargo_vescpkg(
        &root,
        &["size-report", "-p", "keel", "--json"],
        target_dir.path(),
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
        Some(pkg_bytes.len() as u64)
    );
    assert!(
        parsed["package"]["native_import_bytes"]
            .as_u64()
            .unwrap_or(0)
            > 0
    );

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

#[test]
fn build_script_rebuilds_vescpkg_when_assets_sources_or_local_deps_change() {
    let root = workspace_root();
    let temp = tempfile::tempdir().expect("standalone test workspace");
    let ws = temp.path();

    fs::create_dir_all(ws.join(".cargo")).expect("create .cargo");
    fs::write(
        ws.join(".cargo/config.toml"),
        "[target.thumbv7em-none-eabihf]\nlinker = \"arm-none-eabi-gcc\"\n",
    )
    .expect("write .cargo/config.toml");

    fs::write(
        ws.join("Cargo.toml"),
        "[workspace]\nmembers = [\"dep\", \"app\"]\nresolver = \"2\"\n\n[profile.release]\npanic = \"abort\"\nlto = true\ncodegen-units = 1\nopt-level = \"z\"\n\n[profile.dev]\npanic = \"abort\"\n",
    )
    .expect("write workspace Cargo.toml");

    fs::create_dir_all(ws.join("dep/src")).expect("create dep/src");
    fs::write(
        ws.join("dep/Cargo.toml"),
        "[package]\nname = \"incr-dep\"\nversion = \"0.1.0\"\nedition = \"2024\"\n",
    )
    .expect("write dep/Cargo.toml");
    fs::write(
        ws.join("dep/src/lib.rs"),
        "#![no_std]\npub const MAGIC: u32 = 0x1111_2222;\n",
    )
    .expect("write dep/src/lib.rs");

    fs::create_dir_all(ws.join("app/src")).expect("create app/src");
    fs::create_dir_all(ws.join("app/package")).expect("create app/package");
    fs::write(
        ws.join("app/Cargo.toml"),
        format!(
            "[package]\nname = \"incr-app\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n[package.metadata.vescpkg]\nname = \"Incr App\"\nversion = \"0.1.0\"\n\n[dependencies]\nincr-dep = {{ path = \"../dep\" }}\n\n[build-dependencies]\ncargo-vescpkg = {{ path = {:?}, default-features = false }}\nvescpkg-build-support = {{ path = {:?} }}\n",
            root.join("crates/cargo-vescpkg").display(),
            root.join("crates/vescpkg-build-support").display(),
        ),
    )
    .expect("write app/Cargo.toml");
    fs::write(
        ws.join("app/build.rs"),
        "fn main() {\n    vescpkg_build_support::build_current_package();\n    cargo_vescpkg::build_script::build_release_package();\n}\n",
    )
    .expect("write app/build.rs");
    let app_main = |offset: u32| {
        format!(
            "#![cfg_attr(target_arch = \"arm\", no_std)]\n\
             #![cfg_attr(target_arch = \"arm\", no_main)]\n\
             #[cfg(target_arch = \"arm\")]\n\
             #[used]\n\
             #[unsafe(export_name = \"prog_ptr\")]\n\
             #[unsafe(link_section = \".program_ptr\")]\n\
             static PROG_PTR: u32 = 0;\n\
             #[cfg(target_arch = \"arm\")]\n\
             #[unsafe(no_mangle)]\n\
             #[unsafe(link_section = \".init_fun\")]\n\
             pub extern \"C\" fn init(_info: *mut core::ffi::c_void) -> bool {{\n\
                 check(core::hint::black_box(incr_dep::MAGIC))\n\
             }}\n\
             #[cfg(target_arch = \"arm\")]\n\
             #[inline(never)]\n\
             fn check(value: u32) -> bool {{\n\
                 value.wrapping_add({offset}) != 0\n\
             }}\n\
             #[cfg(target_arch = \"arm\")]\n\
             #[panic_handler]\n\
             fn panic(_: &core::panic::PanicInfo<'_>) -> ! {{ loop {{}} }}\n\
             #[cfg(not(target_arch = \"arm\"))]\n\
             fn main() {{}}\n"
        )
    };
    fs::write(ws.join("app/src/main.rs"), app_main(1)).expect("write app/src/main.rs");
    fs::write(ws.join("app/package/README.md"), "# Version 1\n").expect("write README v1");
    fs::write(
        ws.join("app/package/code.lisp"),
        "(import \"src/package_lib.bin\" 'package-lib)\n(load-native-lib package-lib)\n",
    )
    .expect("write code.lisp");
    fs::write(
        ws.join("app/package/ui.qml"),
        "import QtQuick 2.15\nItem { property int v: 1 }\n",
    )
    .expect("write ui.qml v1");

    // Reuse workspace Cargo.lock so offline resolution needs no network access.
    fs::copy(root.join("Cargo.lock"), ws.join("Cargo.lock")).expect("copy Cargo.lock");

    // Use explicit `--target-dir` flag (without CARGO_TARGET_DIR env) to verify CLI flag resolution.
    let cli_target_dir = ws.join("cli-target");
    let run_cli_build = |cwd: &Path| {
        Command::new(env!("CARGO"))
            .current_dir(cwd)
            .env_remove("CARGO_TARGET_DIR")
            .args(["build", "--offline", "--release", "--target-dir"])
            .arg(&cli_target_dir)
            .output()
            .expect("run incremental cargo build")
    };

    let pkg_path = cli_target_dir.join("vescpkg/Incr-App-0.1.0/Incr-App-0.1.0.vescpkg");

    // 1. Clean build from crate dir with explicit `--target-dir`.
    let out1 = run_cli_build(&ws.join("app"));
    assert!(
        out1.status.success(),
        "initial fixture release build failed:\n{}",
        String::from_utf8_lossy(&out1.stderr)
    );
    assert!(
        !ws.join("target").exists(),
        "explicit --target-dir must not fall back to default workspace target/"
    );
    let decoded1 = cargo_vescpkg::package::Package::read(&pkg_path).expect("decode v1");
    assert_eq!(decoded1.description_md, "# Version 1\n");
    assert!(
        decoded1
            .qml_app_ui
            .as_ref()
            .expect("qml v1")
            .source()
            .contains("v: 1")
    );

    // 2. Edit package assets -> archive must update.
    std::thread::sleep(Duration::from_millis(50));
    fs::write(ws.join("app/package/README.md"), "# Version 2\n").expect("write README v2");
    fs::write(
        ws.join("app/package/ui.qml"),
        "import QtQuick 2.15\nItem { property int v: 2 }\n",
    )
    .expect("write ui.qml v2");
    let out2 = run_cli_build(&ws.join("app"));
    assert!(
        out2.status.success(),
        "asset-edit release build failed:\n{}",
        String::from_utf8_lossy(&out2.stderr)
    );
    let decoded2 = cargo_vescpkg::package::Package::read(&pkg_path).expect("decode v2");
    assert_eq!(decoded2.description_md, "# Version 2\n");
    assert!(
        decoded2
            .qml_app_ui
            .as_ref()
            .expect("qml v2")
            .source()
            .contains("v: 2")
    );
    assert_eq!(decoded2.lisp_data, decoded1.lisp_data);

    // 3. Edit local path dependency -> native payload inside lisp_data must update.
    std::thread::sleep(Duration::from_millis(50));
    fs::write(
        ws.join("dep/src/lib.rs"),
        "#![no_std]\npub const MAGIC: u32 = 0x5555_6666;\n",
    )
    .expect("write dep/src/lib.rs v2");
    let out3 = run_cli_build(&ws.join("app"));
    assert!(
        out3.status.success(),
        "dep-edit release build failed:\n{}",
        String::from_utf8_lossy(&out3.stderr)
    );
    let decoded3 = cargo_vescpkg::package::Package::read(&pkg_path).expect("decode v3");
    assert_ne!(
        decoded3.lisp_data, decoded2.lisp_data,
        "editing a local path dependency must rebuild the embedded native payload"
    );

    // 4. Edit app Rust source -> native payload inside lisp_data must update.
    std::thread::sleep(Duration::from_millis(50));
    fs::write(ws.join("app/src/main.rs"), app_main(99)).expect("write app/src/main.rs v2");
    let out4 = run_cli_build(&ws.join("app"));
    assert!(
        out4.status.success(),
        "source-edit release build failed:\n{}",
        String::from_utf8_lossy(&out4.stderr)
    );
    let decoded4 = cargo_vescpkg::package::Package::read(&pkg_path).expect("decode v4");
    assert_ne!(
        decoded4.lisp_data, decoded3.lisp_data,
        "editing crate Rust source must rebuild the embedded native payload"
    );
}
