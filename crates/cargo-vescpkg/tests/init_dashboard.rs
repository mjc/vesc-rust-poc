//! Compile the generated dashboard on the host and package its STM32 image.

use std::process::Command;

fn run(command: &mut Command) -> String {
    let output = command.output().expect("run generated dashboard command");
    assert!(
        output.status.success(),
        "{command:?}\n{}\n{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );
    String::from_utf8(output.stdout).expect("UTF-8 output")
}

#[test]
fn dashboard_template_runs_preview_simulation_messages_and_arm_package_build() {
    let temp = tempfile::tempdir().unwrap();
    let project = temp.path().join("my-dashboard");
    let sdk = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .unwrap();
    let cli = env!("CARGO_BIN_EXE_cargo-vescpkg");
    run(Command::new(cli)
        .current_dir(temp.path())
        .args([
            "vescpkg",
            "init",
            "my-dashboard",
            "--template",
            "dashboard",
            "--sdk-path",
        ])
        .arg(sdk));

    let target = temp.path().join("target");
    run(Command::new(env!("CARGO"))
        .current_dir(&project)
        .args(["test", "--offline"])
        .env("CARGO_TARGET_DIR", &target));

    let preview = run(Command::new(env!("CARGO"))
        .current_dir(&project)
        .args([
            "run",
            "--offline",
            "--quiet",
            "--",
            "--vescpkg-preview-metadata",
        ])
        .env("CARGO_TARGET_DIR", &target));
    assert!(preview.contains("field\terpm_alert\tERPM threshold"));
    assert!(preview.contains("field\tlow_battery_cutoff\tLow battery cutoff"));
    let cutoff = preview
        .lines()
        .find(|line| line.starts_with("field\tlow_battery_cutoff\t"))
        .expect("low battery cutoff metadata");
    let cutoff: Vec<_> = cutoff.split('\t').collect();
    assert_eq!(cutoff[11], "V");
    assert_eq!(cutoff[14], "0.5");
    assert_eq!(cutoff[15], "1");
    assert!(preview.contains("--xml--\n"));
    assert!(preview.contains("<ConfigParams>"));

    run(Command::new(cli)
        .current_dir(&project)
        .args([
            "vescpkg",
            "preview",
            "--manifest-path",
            "Cargo.toml",
            "--qml-output",
            "package/ui.qml",
        ])
        .env("CARGO_TARGET_DIR", &target));
    assert!(
        std::fs::read_to_string(project.join("package/ui.qml"))
            .unwrap()
            .contains("Save settings")
    );
    run(Command::new(cli)
        .current_dir(&project)
        .args([
            "vescpkg",
            "preview",
            "--overwrite",
            "--manifest-path",
            "Cargo.toml",
            "--qml-output",
            "package/ui.qml",
            "--messages-output",
            "package/messages.js",
        ])
        .env("CARGO_TARGET_DIR", &target));
    let messages = std::fs::read_to_string(project.join("package/messages.js")).unwrap();
    for symbol in [
        "encodeGetStatus",
        "decodeStatusReply",
        "encodeSetAlert",
        "decodeSetAlertReply",
    ] {
        assert!(messages.contains(symbol), "missing {symbol} in messages.js");
    }

    let report = run(Command::new(cli)
        .current_dir(&project)
        .args([
            "vescpkg",
            "simulate",
            "--scenario",
            "hill-climb",
            "--samples",
            "2",
            "--compare",
            "Cargo.toml",
        ])
        .env("CARGO_TARGET_DIR", &target));
    let report: serde_json::Value = serde_json::from_str(&report).expect("simulation JSON");
    assert_eq!(report["same"], true);
    assert!(report["current"][0]["telemetry"].as_array().unwrap().len() >= 2);
    assert_eq!(report["current"][0]["telemetry"][0]["name"], "motor.erpm");
    assert_eq!(report["current"][0]["events"][0]["code"], 1);

    let tuned = run(Command::new(cli)
        .current_dir(&project)
        .args([
            "vescpkg",
            "simulate",
            "--scenario",
            "hill-climb",
            "--samples",
            "2",
            "--set",
            "erpm_alert=1000",
            "--compare-set",
            "erpm_alert=5000",
        ])
        .env("CARGO_TARGET_DIR", &target));
    let tuned: serde_json::Value = serde_json::from_str(&tuned).expect("A/B simulation JSON");
    assert_eq!(tuned["same"], false);
    assert!(!tuned["differences"].as_array().unwrap().is_empty());

    let thermal_report_path = temp.path().join("thermal-throttle.html");
    let thermal_report = run(Command::new(cli)
        .current_dir(&project)
        .args([
            "vescpkg",
            "simulate",
            "--scenario",
            "thermal-throttle",
            "--samples",
            "2",
            "--html",
        ])
        .arg(&thermal_report_path)
        .env("CARGO_TARGET_DIR", &target));
    let thermal_report: serde_json::Value =
        serde_json::from_str(&thermal_report).expect("thermal simulation JSON");
    assert_eq!(thermal_report.as_array().unwrap().len(), 2);
    assert!(
        thermal_report[0]["telemetry"]
            .as_array()
            .unwrap()
            .iter()
            .any(|entry| entry["name"] == "motor.mosfet_temp_c")
    );
    assert!(
        std::fs::read_to_string(thermal_report_path)
            .unwrap()
            .contains("<canvas")
    );

    run(Command::new(cli)
        .current_dir(&project)
        .args([
            "vescpkg",
            "check",
            "--manifest-path",
            "Cargo.toml",
            "--skip-host-tests",
            "--size",
        ])
        .env("CARGO_TARGET_DIR", &target));

    let archive_path = run(Command::new(cli)
        .current_dir(temp.path())
        .args(["vescpkg", "build", "--manifest-path"])
        .arg(project.join("Cargo.toml"))
        .env("CARGO_NET_OFFLINE", "true")
        .env("CARGO_TARGET_DIR", &target));
    let archive = std::path::PathBuf::from(archive_path.trim());
    assert_eq!(
        archive.extension().and_then(|value| value.to_str()),
        Some("vescpkg")
    );
    let package = cargo_vescpkg::package_install::read_package_from_path(&archive).unwrap();
    assert_eq!(package.name, "my dashboard");
    let inspection = run(Command::new(cli)
        .current_dir(&project)
        .args(["vescpkg", "inspect"])
        .arg(&archive)
        .arg("--json")
        .env("CARGO_TARGET_DIR", &target));
    let inspection: serde_json::Value =
        serde_json::from_str(&inspection).expect("package inspection JSON");
    assert_eq!(inspection["name"], "my dashboard");
    assert_eq!(inspection["has_qml"], true);
    for key in ["archive_bytes", "lisp_bytes", "qml_bytes"] {
        assert!(inspection[key].as_u64().unwrap_or_default() > 0, "{key}");
    }
}
