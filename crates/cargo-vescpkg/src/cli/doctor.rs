use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};

use crate::build::{OBJCOPY_CANDIDATES, VESC_TARGET};

#[derive(Debug)]
pub(super) struct DoctorInputs {
    pub(super) target_core: Result<PathBuf, String>,
    pub(super) arm_gcc: bool,
    pub(super) arm_objdump: bool,
    pub(super) objcopy: Option<PathBuf>,
}

#[derive(Debug, PartialEq, Eq)]
pub(super) struct DoctorReport {
    pub(super) output: String,
    pub(super) ready: bool,
}

pub(super) fn run() -> ExitCode {
    let report = report(probe());
    print!("{}", report.output);
    if report.ready {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

pub(super) fn report(inputs: DoctorInputs) -> DoctorReport {
    let mut lines = Vec::new();
    let mut ready = true;

    match inputs.target_core {
        Ok(path) => lines.push(format!("[ok] Rust target core: {}", path.display())),
        Err(reason) => {
            ready = false;
            lines.push(format!(
                "[missing] Rust target {VESC_TARGET}: {reason}\n       Install it with `rustup target add {VESC_TARGET}` or enable this repository's devenv."
            ));
        }
    }

    for (tool, found) in [
        ("arm-none-eabi-gcc", inputs.arm_gcc),
        ("arm-none-eabi-objdump", inputs.arm_objdump),
    ] {
        if found {
            lines.push(format!("[ok] {tool}"));
        } else {
            ready = false;
            lines.push(format!("[missing] {tool}\n       Install the GNU Arm Embedded Toolchain or enable this repository's devenv with `direnv allow`."));
        }
    }

    match inputs.objcopy {
        Some(path) => lines.push(format!("[ok] ELF extraction: {}", path.display())),
        None => {
            ready = false;
            lines.push(
                "[missing] rust-objcopy or arm-none-eabi-objcopy\n       Install cargo-binutils and `rustup component add llvm-tools-preview`, or install GNU Arm binutils. This repository's devenv includes these tools. Enable it with `direnv allow`.".to_owned(),
            );
        }
    }

    DoctorReport {
        output: format!("{}\n", lines.join("\n")),
        ready,
    }
}

// A rust-objcopy shim can exist without the underlying LLVM tools.
fn working_tool(names: &[&str]) -> Option<PathBuf> {
    names.iter().find_map(|name| {
        Command::new(name)
            .arg("--version")
            .output()
            .ok()?
            .status
            .success()
            .then(|| PathBuf::from(name))
    })
}

pub(super) fn probe() -> DoctorInputs {
    DoctorInputs {
        target_core: target_core_path(),
        arm_gcc: working_tool(&["arm-none-eabi-gcc"]).is_some(),
        arm_objdump: working_tool(&["arm-none-eabi-objdump"]).is_some(),
        objcopy: working_tool(&OBJCOPY_CANDIDATES),
    }
}

fn target_core_path() -> Result<PathBuf, String> {
    let output = Command::new("rustc")
        .args(["--print", "target-libdir", "--target", VESC_TARGET])
        .output()
        .map_err(|error| {
            if error.kind() == std::io::ErrorKind::NotFound {
                "`rustc` is not on PATH".to_owned()
            } else {
                format!("failed to run rustc: {error}")
            }
        })?;
    if !output.status.success() {
        return Err(format!(
            "rustc could not locate the target library directory: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        ));
    }
    let target_libdir = PathBuf::from(String::from_utf8_lossy(&output.stdout).trim());
    if has_core_library(&target_libdir) {
        Ok(target_libdir)
    } else {
        Err(format!(
            "no linkable libcore rlib found under {}",
            target_libdir.display()
        ))
    }
}

fn has_core_library(target_libdir: &Path) -> bool {
    fs::read_dir(target_libdir).is_ok_and(|entries| {
        entries.flatten().any(|entry| {
            entry.file_name().to_string_lossy().starts_with("libcore-")
                && entry.path().is_file()
                && matches!(
                    entry
                        .path()
                        .extension()
                        .and_then(|extension| extension.to_str()),
                    Some("rlib")
                )
        })
    })
}

#[cfg(test)]
mod tests {
    use super::{DoctorInputs, has_core_library, report, working_tool};
    use std::fs;
    use std::path::PathBuf;

    #[test]
    fn missing_required_tools_fail_with_install_instructions() {
        let report = report(DoctorInputs {
            target_core: Err("no libcore found".to_owned()),
            arm_gcc: false,
            arm_objdump: false,
            objcopy: None,
        });

        assert!(!report.ready);
        assert!(
            report
                .output
                .contains("rustup target add thumbv7em-none-eabihf")
        );
        assert!(report.output.contains("arm-none-eabi-gcc"));
        assert!(report.output.contains("arm-none-eabi-objdump"));
        assert!(
            report
                .output
                .contains("rust-objcopy or arm-none-eabi-objcopy")
        );
    }

    #[test]
    fn complete_toolchain_report_is_ready() {
        let report = report(DoctorInputs {
            target_core: Ok(PathBuf::from("/rust/lib/rustlib/thumbv7em-none-eabihf/lib")),
            arm_gcc: true,
            arm_objdump: true,
            objcopy: Some(PathBuf::from("/bin/rust-objcopy")),
        });

        assert!(report.ready);
        assert!(
            report
                .output
                .contains("[ok] ELF extraction: /bin/rust-objcopy")
        );
    }

    #[test]
    fn core_probe_requires_a_linkable_library() {
        let directory = tempfile::tempdir().expect("tempdir");
        fs::write(directory.path().join("libcore-hash.rmeta"), []).expect("rmeta");
        assert!(!has_core_library(directory.path()));

        fs::remove_file(directory.path().join("libcore-hash.rmeta")).expect("remove rmeta");
        fs::write(directory.path().join("libcore-other.rlib"), []).expect("rlib");
        assert!(has_core_library(directory.path()));
    }

    #[cfg(unix)]
    #[test]
    fn skips_tools_that_cannot_run() {
        let found = working_tool(&["/dev/null", "rustc"]);
        assert_eq!(found, Some(PathBuf::from("rustc")));
    }
}
