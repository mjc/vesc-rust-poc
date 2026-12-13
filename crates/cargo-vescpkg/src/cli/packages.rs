use std::path::{Path, PathBuf};
use std::process::ExitCode;

use super::{
    BuildArgs, DeployArgs, ElfAuditArgs, PackageEraseArgs, PackageInstallArgs, PackagePackArgs,
    SizeReportArgs,
};
use crate::{build, deploy, elf_audit, package_format, package_install, size_report};

pub(super) fn run_control_loop_deploy(command: DeployArgs) -> ExitCode {
    let target = command.device.into_target();
    let compression = command.build.compression;
    let package_path = match build_package(command.build) {
        Ok(package_path) => package_path,
        Err(error) => {
            eprintln!("control-loop-deploy build failed: {error}");
            return ExitCode::from(1);
        }
    };
    let options = package_install::PackageInstallOptions {
        skip_qml: command.skip_qml,
        compression,
        plain_progress: command.plain_progress,
    };
    match package_install::install_over_ble_with_options(&package_path, target.clone(), options) {
        Ok(report) => println!("Installed {}", report.package_name),
        Err(error) => {
            eprintln!("control-loop-deploy install failed: {error}");
            return ExitCode::from(1);
        }
    }
    match deploy::run_control_loop_probe(target, |event| println!("control-loop: {event}")) {
        Ok(report) => {
            println!(
                "control-loop-deploy ok: samples={} elapsed={:?} jitter={:?}",
                report.statuses().len(),
                report.elapsed(),
                report.timing().jitter(),
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("control-loop-deploy probe failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_deploy(command: DeployArgs) -> ExitCode {
    let compression = command.build.compression;
    match build_package(command.build) {
        Ok(package_path) => run_package_install(PackageInstallArgs {
            package_path,
            device: command.device,
            skip_qml: command.skip_qml,
            compression,
            plain_progress: command.plain_progress,
        }),
        Err(error) => {
            eprintln!("deploy failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_build(args: BuildArgs) -> ExitCode {
    match build_package(args) {
        Ok(path) => {
            println!("{}", path.display());
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("cargo vescpkg package failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_elf_audit(args: &ElfAuditArgs) -> ExitCode {
    let result = if let Some(path) = &args.elf {
        elf_audit::audit_elf_path(
            path,
            elf_audit::AuditOptions {
                audit_builtins: !args.no_builtins,
                strict_writable_and_got: true,
                deny_panic: args.deny_panic,
            },
        )
        .map(|()| path.clone())
    } else {
        match std::env::current_dir() {
            Ok(root) => build::audit_built_package_elf(
                &root,
                &args.package,
                &args.target,
                &args.profile,
                args.no_builtins.then_some(false),
                args.deny_panic,
            ),
            Err(error) => Err(build::BuildError::from(error)),
        }
    };
    match result {
        Ok(path) => {
            println!("elf-audit: ok ({})", path.display());
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("elf-audit failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_size_report(args: &SizeReportArgs) -> ExitCode {
    let request = if args.elf.is_some() || args.vescpkg.is_some() {
        let label = args
            .vescpkg
            .as_deref()
            .or(args.elf.as_deref())
            .and_then(Path::file_name)
            .map_or_else(
                || args.package.clone(),
                |n| n.to_string_lossy().into_owned(),
            );
        let vescpkg = match args.vescpkg.clone() {
            Some(path) => size_report::VescpkgInput::Required(path),
            None => size_report::VescpkgInput::None,
        };
        size_report::SizeReportRequest {
            label,
            elf_path: args.elf.clone(),
            flat_bin_path: None,
            vescpkg,
            compare_vescpkg_path: args.compare.clone(),
            top_symbols_limit: args.top,
            compression: args.compression,
        }
    } else {
        let root = match std::env::current_dir() {
            Ok(root) => root,
            Err(error) => {
                eprintln!("size-report failed: {error}");
                return ExitCode::from(1);
            }
        };
        let options = build::BuildOptions {
            package: args.package.clone(),
            manifest_path: args.manifest_path.clone(),
            target: args.target.clone(),
            profile: args.profile.clone(),
            features: args.features.clone(),
            compression: args.compression,
        };
        let paths = match build::resolve_package_artifacts(&root, &options, args.build) {
            Ok(paths) => paths,
            Err(error) => {
                eprintln!("size-report failed: {error}");
                return ExitCode::from(1);
            }
        };
        let vescpkg = match (paths.vescpkg_path, args.compare.is_some()) {
            (Some(path), true) => size_report::VescpkgInput::Required(path),
            (Some(path), false) => size_report::VescpkgInput::Optional(path),
            (None, true) => {
                eprintln!(
                    "size-report failed: no up-to-date staged `.vescpkg` matches the current build \
                     (re-run with `--build` or pass `--vescpkg` explicitly for `--compare`)"
                );
                return ExitCode::from(1);
            }
            (None, false) => size_report::VescpkgInput::None,
        };
        size_report::SizeReportRequest {
            label: format!("{} ({})", paths.display_name, paths.package_name),
            elf_path: Some(paths.elf_path),
            flat_bin_path: paths.flat_bin_path,
            vescpkg,
            compare_vescpkg_path: args.compare.clone(),
            top_symbols_limit: args.top,
            compression: args.compression,
        }
    };

    match size_report::generate_size_report(&request) {
        Ok(report) => {
            if args.json {
                match serde_json::to_string_pretty(&size_report::report_to_json(&report)) {
                    Ok(rendered) => println!("{rendered}"),
                    Err(error) => {
                        eprintln!("size-report JSON serialization failed: {error}");
                        return ExitCode::from(1);
                    }
                }
            } else {
                print!("{}", size_report::format_text_report(&report));
            }
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("size-report failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn build_package(args: BuildArgs) -> Result<PathBuf, String> {
    let root = std::env::current_dir()
        .map_err(|error| format!("failed to resolve current directory: {error}"))?;

    let options = build::BuildOptions {
        package: args.package,
        manifest_path: args.manifest_path,
        target: args.target,
        profile: args.profile,
        features: args.features,
        compression: args.compression,
    };
    build::build_package(&root, &options).map_err(|error| error.to_string())
}

pub(super) fn run_package_pack(command: &PackagePackArgs) -> ExitCode {
    match package_format::pack_vesc_package_from_descriptor_with_options(
        &command.descriptor_path,
        command.output.as_deref(),
        package_format::VescPackageBuildOptions {
            reduce_lisp: command.reduce_lisp,
            compression: command.compression,
        },
    ) {
        Ok(report) => {
            println!(
                "Packed {} -> {} (lisp_data={} bytes, archive={} bytes)",
                report.package_name,
                report.output_path.display(),
                report.lisp_data_len,
                report.package_bytes_len,
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("package pack failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_package_install(command: PackageInstallArgs) -> ExitCode {
    let target = command.device.into_target();
    let options = package_install::PackageInstallOptions {
        skip_qml: command.skip_qml,
        compression: command.compression,
        plain_progress: command.plain_progress,
    };
    match package_install::install_over_ble_with_options(command.package_path, target, options) {
        Ok(report) => {
            println!("Installed {}", report.package_name);
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("package install failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_package_erase(command: PackageEraseArgs) -> ExitCode {
    let target = command.device.into_target();
    match package_install::erase_over_ble_with_options(
        target,
        command.no_preflight,
        command.plain_progress,
    ) {
        Ok(_) => {
            println!("Package erased");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("package erase failed: {error}");
            ExitCode::from(1)
        }
    }
}
