//! Exercise a standalone stateful app on the host and audit its STM32 payload.

use std::process::Command;

fn run(command: &mut Command) -> String {
    let output = command.output().expect("run generated monitor command");
    assert!(
        output.status.success(),
        "{command:?}\n{}\n{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );
    String::from_utf8(output.stdout).expect("UTF-8 output")
}

#[test]
fn monitor_template_simulates_read_only_motor_samples() {
    let temp = tempfile::tempdir().unwrap();
    let project = temp.path().join("my-monitor");
    let sdk = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .unwrap();
    let cli = env!("CARGO_BIN_EXE_cargo-vescpkg");
    let initialized = run(Command::new(cli)
        .current_dir(temp.path())
        .args([
            "vescpkg",
            "init",
            "my-monitor",
            "--template",
            "monitor",
            "--sdk-path",
        ])
        .arg(sdk));
    assert!(initialized.contains("cargo run -- 1200 0 900"));
    let target = temp.path().join("target");
    run(Command::new(env!("CARGO"))
        .current_dir(&project)
        .args(["test", "--offline"])
        .env("CARGO_TARGET_DIR", &target));
    assert_eq!(
        run(Command::new(env!("CARGO"))
            .current_dir(&project)
            .args(["run", "--offline", "--quiet", "--", "1200", "0", "900"])
            .env("CARGO_TARGET_DIR", &target)),
        "Motor status: moving\nMotor status: stopped\nMotor status: moving\n"
    );
    assert_eq!(
        run(Command::new(env!("CARGO"))
            .current_dir(&project)
            .args(["run", "--offline", "--quiet", "--", "0", "0", "0"])
            .env("CARGO_TARGET_DIR", &target)),
        "Motor status: stopped\nMotor status: stopped\nMotor status: stopped\n"
    );

    let invalid = Command::new(env!("CARGO"))
        .current_dir(&project)
        .args(["run", "--offline", "--quiet", "--", "abc"])
        .env("CARGO_TARGET_DIR", &target)
        .output()
        .unwrap();
    assert_eq!(invalid.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&invalid.stderr).contains("Invalid ERPM sample"));

    let archive_output = run(Command::new(cli)
        .current_dir(temp.path())
        .args(["vescpkg", "build", "--manifest-path"])
        .arg(project.join("Cargo.toml"))
        .env("CARGO_NET_OFFLINE", "true")
        .env("CARGO_TARGET_DIR", &target));
    let archive = std::path::PathBuf::from(archive_output.trim());
    assert_eq!(
        archive.extension().and_then(|value| value.to_str()),
        Some("vescpkg")
    );
    let package = cargo_vescpkg::package_install::read_package_from_path(&archive).unwrap();
    assert_eq!(package.name, "my monitor");
    let native = std::fs::read(archive.with_file_name("src").join("package_lib.bin")).unwrap();
    assert!(!native.is_empty());
    assert!(
        package
            .lisp_data
            .windows(native.len())
            .any(|bytes| bytes == native)
    );
    if Command::new("rustc")
        .args(["-C", "jump-tables=no", "--print", "sysroot"])
        .output()
        .unwrap()
        .status
        .success()
    {
        exercise_static_replies(cli, &project, &target);
    }
}

// A normal match over static replies can become a table of pointers. Keep
// this case separate from the template, which also supports older compilers.
fn exercise_static_replies(cli: &str, project: &std::path::Path, target: &std::path::Path) {
    std::fs::write(
        project.join("src/app.rs"),
        r#"
use vescpkg_rs::{AppDataReply, AppInputs, VescApp};

pub struct Monitor(Option<bool>);

impl VescApp for Monitor {
    fn start() -> Self { Self(None) }

    fn update(&mut self, inputs: AppInputs) {
        self.0 = inputs.erpm.map(|v| v.abs() > 1.0);
    }

    fn on_message(&mut self, _: &[u8], reply: &mut AppDataReply<'_>) {
        let bytes: &[u8] = match self.0 {
            Some(false) => b"stopped",
            Some(true) => b"moving",
            None => b"unknown",
        };
        let _ = reply.write(bytes);
    }
}
"#,
    )
    .unwrap();
    let path = run(Command::new(cli)
        .current_dir(project)
        .args(["vescpkg", "build"])
        .env("CARGO_NET_OFFLINE", "true")
        .env("CARGO_TARGET_DIR", target));
    cargo_vescpkg::package_install::read_package_from_path(std::path::Path::new(path.trim()))
        .unwrap();
}
