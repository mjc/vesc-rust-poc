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
        "ERPM magnitude: above threshold\nERPM magnitude: at or below threshold\nERPM magnitude: above threshold\n"
    );
    assert_eq!(
        run(Command::new(env!("CARGO"))
            .current_dir(&project)
            .args(["run", "--offline", "--quiet", "--", "0", "0", "0"])
            .env("CARGO_TARGET_DIR", &target)),
        "ERPM magnitude: at or below threshold\nERPM magnitude: at or below threshold\nERPM magnitude: at or below threshold\n"
    );
    assert_eq!(
        run(Command::new(env!("CARGO"))
            .current_dir(&project)
            .args([
                "run",
                "--offline",
                "--quiet",
                "--",
                "--threshold",
                "1000",
                "900",
                "-1000",
                "1200"
            ])
            .env("CARGO_TARGET_DIR", &target)),
        "ERPM magnitude: at or below threshold\nERPM magnitude: at or below threshold\nERPM magnitude: above threshold\n"
    );

    let report_path = temp.path().join("monitor-simulation.html");
    let simulation = run(Command::new(cli)
        .current_dir(&project)
        .args([
            "vescpkg",
            "simulate",
            "--manifest-path",
            "Cargo.toml",
            "--scenario",
            "hill-climb",
            "--samples",
            "3",
            "--interval-ms",
            "17",
            "--compare",
            "Cargo.toml",
            "--html",
        ])
        .arg(&report_path)
        .env("CARGO_TARGET_DIR", &target));
    let simulation: serde_json::Value =
        serde_json::from_str(&simulation).expect("machine-readable simulation comparison");
    assert_eq!(simulation["same"], true);
    assert_eq!(simulation["current"][0]["timestamp_ms"], 0);
    assert_eq!(simulation["current"][1]["timestamp_ms"], 17);
    assert_eq!(simulation["current"][2]["timestamp_ms"], 34);
    assert_eq!(simulation["current"][0]["telemetry"][0]["key"], 1);
    assert_eq!(
        simulation["current"][0]["telemetry"][0]["name"],
        "motor.erpm"
    );
    assert!(
        std::fs::read_to_string(report_path)
            .unwrap()
            .contains("<canvas")
    );

    run(Command::new(cli)
        .current_dir(&project)
        .args([
            "vescpkg",
            "simulate",
            "--scenario",
            "hill-climb",
            "--samples",
            "2",
            "--set",
            "threshold=5000",
        ])
        .env("CARGO_TARGET_DIR", &target));

    let rejected = Command::new(env!("CARGO"))
        .current_dir(&project)
        .args(["run", "--offline", "--quiet", "--", "--threshold", "60001"])
        .env("CARGO_TARGET_DIR", &target)
        .output()
        .unwrap();
    assert_eq!(rejected.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&rejected.stderr).contains("invalid value for threshold"));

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
    let inspection = run(Command::new(cli)
        .current_dir(&project)
        .args(["vescpkg", "inspect"])
        .arg(&archive)
        .arg("--json")
        .env("CARGO_TARGET_DIR", &target));
    let inspection: serde_json::Value =
        serde_json::from_str(&inspection).expect("package inspection JSON");
    assert_eq!(inspection["name"], "my monitor");
    let native = std::fs::read(archive.with_file_name("src").join("package_lib.bin")).unwrap();
    let xml = monitor_xml(&native).expect("packaged VESC settings descriptor");
    assert!(xml.contains("<longName>ERPM threshold</longName>"));
    assert!(xml.contains("<maxInt>60000</maxInt>"));
    assert!(xml.contains("<suffix>ERPM</suffix>"));
    assert!(xml.contains("<param>threshold</param>"));
    assert!(xml.contains("<ser>threshold</ser>"));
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

// Decode the length-prefixed zlib data from the actual STM32 image.
fn monitor_xml(native: &[u8]) -> Option<String> {
    use std::io::Read;
    native.windows(6).enumerate().find_map(|(offset, header)| {
        if header[4] != 0x78 {
            return None;
        }
        let len = u32::from_be_bytes(header[..4].try_into().ok()?) as usize;
        if !(1..=64 * 1024).contains(&len) {
            return None;
        }
        let mut xml = String::new();
        flate2::read::ZlibDecoder::new(&native[offset + 4..])
            .take(len as u64 + 1)
            .read_to_string(&mut xml)
            .ok()?;
        (xml.len() == len && xml.contains("<ConfigParams>")).then_some(xml)
    })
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
    std::fs::write(
        project.join("src/main.rs"),
        r#"#![no_std]
#![no_main]
#![forbid(unsafe_code)]
mod app;
vescpkg_rs::vesc_app!(Package, state = crate::app::Monitor, library);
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
