//! Compile a standalone package and decode the archive as the installer would.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

fn run(command: &mut Command) -> String {
    let output = command.output().expect("run package command");
    assert!(
        output.status.success(),
        "{command:?}\n{}\n{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );
    String::from_utf8(output.stdout).expect("UTF-8 command output")
}

#[test]
fn standalone_init_builds_an_installable_stm32_archive() {
    let temp = tempfile::tempdir().unwrap();
    let project = temp.path().join("demo-package");
    let sdk = Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .unwrap();
    let cli = env!("CARGO_BIN_EXE_cargo-vescpkg");
    let initialized = run(Command::new(cli)
        .current_dir(temp.path())
        .args(["vescpkg", "init", "demo-package", "--sdk-path"])
        .arg(sdk));
    assert!(initialized.contains(&project.display().to_string()));
    assert!(initialized.contains("edit src/app.rs"));
    assert!(initialized.contains("cargo run -- ping"));
    assert!(initialized.contains("cargo test"));
    assert!(initialized.contains("cargo vescpkg build"));
    assert!(initialized.contains("cargo vescpkg doctor"));

    let target = temp.path().join("build output");
    run(Command::new(env!("CARGO"))
        .current_dir(&project)
        .args(["test", "--offline"])
        .env("CARGO_TARGET_DIR", &target));

    let ping = run(Command::new(env!("CARGO"))
        .current_dir(&project)
        .args(["run", "--offline", "--quiet", "--", "ping"])
        .env("CARGO_TARGET_DIR", &target));
    assert_eq!(ping, "pong\n");

    let echo = run(Command::new(env!("CARGO"))
        .current_dir(&project)
        .args(["run", "--offline", "--quiet", "--", "hello"])
        .env("CARGO_TARGET_DIR", &target));
    assert_eq!(echo, "hello\n");

    let default_ping = run(Command::new(env!("CARGO"))
        .current_dir(&project)
        .args(["run", "--offline", "--quiet"])
        .env("CARGO_TARGET_DIR", &target));
    assert_eq!(default_ping, "pong\n");

    let max_message = "x".repeat(511);
    let max_echo = run(Command::new(env!("CARGO"))
        .current_dir(&project)
        .args(["run", "--offline", "--quiet", "--", &max_message])
        .env("CARGO_TARGET_DIR", &target));
    assert_eq!(max_echo, format!("{max_message}\n"));

    let oversized_message = "x".repeat(512);
    let oversized = Command::new(env!("CARGO"))
        .current_dir(&project)
        .args(["run", "--offline", "--quiet", "--", &oversized_message])
        .env("CARGO_TARGET_DIR", &target)
        .output()
        .expect("run oversized host message");
    assert!(!oversized.status.success());
    assert!(String::from_utf8_lossy(&oversized.stderr).contains("VESC 511-byte app-data limit"));

    // Neither the workspace's .cargo/config.toml nor its target directory
    // should be necessary to compile the generated package.
    let stdout = run(Command::new(cli)
        .current_dir(&project)
        .args(["vescpkg", "build"])
        .env("CARGO_NET_OFFLINE", "true")
        .env("CARGO_TARGET_DIR", &target));
    let archive = PathBuf::from(stdout.trim());
    assert_eq!(archive.extension().unwrap(), "vescpkg");
    let package = cargo_vescpkg::package_install::read_package_from_path(&archive).unwrap();
    assert_eq!(package.name, "demo package");
    let native = fs::read(archive.with_file_name("src").join("package_lib.bin")).unwrap();
    assert!(!native.is_empty());
    assert!(
        package
            .lisp_data
            .windows(native.len())
            .any(|bytes| bytes == native)
    );

    // A host test cannot detect absolute addresses in capability tables.
    // Make the real ARM linker and relocation audit exercise each subsystem.
    fs::write(
        project.join("src/main.rs"),
        r#"#![no_std]
#![no_main]
#![forbid(unsafe_code)]
vescpkg_rs::vesc_package! {
    struct Logger {
        requires: [nvm, settings, imu, inputs, motor_telemetry, motor, can_bus, audio, uart, advanced_foc],
    }
}
"#,
    ).unwrap();
    run(Command::new(cli)
        .current_dir(temp.path())
        .args([
            "vescpkg",
            "build",
            "--manifest-path",
            "demo-package/Cargo.toml",
        ])
        .env("CARGO_NET_OFFLINE", "true")
        .env("CARGO_TARGET_DIR", &target));
}
