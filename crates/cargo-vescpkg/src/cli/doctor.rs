use std::ffi::OsStr;
use std::path::PathBuf;
use std::process::{Command, ExitCode};

use clap::Args;

use super::extensions;

const ARM_TARGET: &str = "thumbv7em-none-eabihf";

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct DoctorArgs {
    /// Emit a structured JSON environment report.
    #[arg(long)]
    pub(super) json: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct ToolCheck {
    name: &'static str,
    required: bool,
    ok: bool,
    detail: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct CompanionSummary {
    namespace: String,
    path: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct DoctorReport {
    ok: bool,
    arm_target: &'static str,
    checks: Vec<ToolCheck>,
    companions: Vec<CompanionSummary>,
    warnings: Vec<String>,
}

impl DoctorReport {
    fn to_json_value(&self) -> serde_json::Value {
        serde_json::json!({
            "ok": self.ok,
            "arm_target": self.arm_target,
            "checks": self.checks.iter().map(|check| serde_json::json!({
                "name": check.name,
                "required": check.required,
                "ok": check.ok,
                "detail": check.detail,
            })).collect::<Vec<_>>(),
            "companions": self.companions.iter().map(|companion| serde_json::json!({
                "namespace": companion.namespace,
                "path": companion.path,
            })).collect::<Vec<_>>(),
            "warnings": self.warnings,
        })
    }
}

pub(super) fn run_doctor(args: DoctorArgs) -> ExitCode {
    let report = collect_report(std::env::var_os("PATH").as_deref());
    if args.json {
        match serde_json::to_string_pretty(&report.to_json_value()) {
            Ok(output) => println!("{output}"),
            Err(error) => {
                eprintln!("cargo vescpkg doctor: failed to encode JSON report: {error}");
                return ExitCode::FAILURE;
            }
        }
    } else {
        println!(
            "cargo vescpkg doctor ({})",
            if report.ok { "ok" } else { "issues found" }
        );
        for check in &report.checks {
            let status = if check.ok {
                "ok"
            } else if check.required {
                "MISSING"
            } else {
                "optional-missing"
            };
            println!("  [{status}] {}: {}", check.name, check.detail);
        }
        if report.companions.is_empty() {
            println!("  companions: none found on PATH");
        } else {
            let names = report
                .companions
                .iter()
                .map(|c| c.namespace.as_str())
                .collect::<Vec<_>>()
                .join(", ");
            println!("  companions: {names}");
        }
        for warning in &report.warnings {
            println!("  {warning}");
        }
    }

    if report.ok {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn collect_report(path_env: Option<&OsStr>) -> DoctorReport {
    let checks = vec![
        probe_command("rustc", &["--version"], true),
        probe_command("cargo", &["--version"], true),
        probe_arm_target(),
        probe_command("arm-none-eabi-gcc", &["--version"], true),
        probe_command("arm-none-eabi-objdump", &["--version"], true),
        probe_command("arm-none-eabi-objcopy", &["--version"], true),
        probe_command("arm-none-eabi-size", &["--version"], false),
    ];
    let discovery = extensions::discover(path_env);
    let companions = discovery
        .companions
        .into_iter()
        .map(|companion| CompanionSummary {
            namespace: companion.namespace,
            path: companion.active.map(|p| p.display().to_string()),
        })
        .collect();
    let ok = checks.iter().all(|check| !check.required || check.ok);
    DoctorReport {
        ok,
        arm_target: ARM_TARGET,
        checks,
        companions,
        warnings: discovery.warnings,
    }
}

fn probe_command(name: &'static str, args: &[&str], required: bool) -> ToolCheck {
    match Command::new(name).args(args).output() {
        Ok(output) if output.status.success() => {
            let stdout = String::from_utf8_lossy(&output.stdout);
            let first_line = stdout
                .lines()
                .find(|line| !line.trim().is_empty())
                .unwrap_or("available")
                .trim()
                .to_owned();
            ToolCheck {
                name,
                required,
                ok: true,
                detail: first_line,
            }
        }
        Ok(output) => {
            let stderr = String::from_utf8_lossy(&output.stderr).trim().to_owned();
            ToolCheck {
                name,
                required,
                ok: false,
                detail: if stderr.is_empty() {
                    format!("exited with {}", output.status)
                } else {
                    stderr
                },
            }
        }
        Err(error) => ToolCheck {
            name,
            required,
            ok: false,
            detail: error.to_string(),
        },
    }
}

fn probe_arm_target() -> ToolCheck {
    let output = Command::new("rustc")
        .args(["--print", "target-libdir", "--target", ARM_TARGET])
        .output();
    match output {
        Ok(output) if output.status.success() => {
            let libdir = PathBuf::from(String::from_utf8_lossy(&output.stdout).trim());
            let has_core = libdir.is_dir()
                && std::fs::read_dir(&libdir)
                    .ok()
                    .into_iter()
                    .flatten()
                    .flatten()
                    .any(|entry| {
                        entry
                            .file_name()
                            .to_str()
                            .is_some_and(|name| name.starts_with("libcore-"))
                    });
            if has_core {
                ToolCheck {
                    name: "rust-target-thumbv7em-none-eabihf",
                    required: true,
                    ok: true,
                    detail: libdir.display().to_string(),
                }
            } else {
                ToolCheck {
                    name: "rust-target-thumbv7em-none-eabihf",
                    required: true,
                    ok: false,
                    detail: format!(
                        "libcore missing in {}; install target `{ARM_TARGET}`",
                        libdir.display()
                    ),
                }
            }
        }
        Ok(output) => ToolCheck {
            name: "rust-target-thumbv7em-none-eabihf",
            required: true,
            ok: false,
            detail: String::from_utf8_lossy(&output.stderr).trim().to_owned(),
        },
        Err(error) => ToolCheck {
            name: "rust-target-thumbv7em-none-eabihf",
            required: true,
            ok: false,
            detail: error.to_string(),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::collect_report;

    #[test]
    fn doctor_report_succeeds_in_configured_dev_environment() {
        let report = collect_report(std::env::var_os("PATH").as_deref());
        assert!(report.ok, "doctor checks should pass: {report:#?}");
        assert!(
            report
                .checks
                .iter()
                .any(|c| c.name == "rust-target-thumbv7em-none-eabihf" && c.ok)
        );
        assert!(
            report
                .checks
                .iter()
                .any(|c| c.name == "arm-none-eabi-gcc" && c.ok)
        );
    }
}
