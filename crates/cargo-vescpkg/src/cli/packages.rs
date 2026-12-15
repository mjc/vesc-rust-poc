use std::path::PathBuf;
use std::process::ExitCode;

use super::{
    BuildArgs, DeployArgs, ElfAuditArgs, InspectArgs, PackageEraseArgs, PackageInstallArgs,
    PackagePackArgs, SizeReportArgs, SizeReportInput,
};
use crate::{build, deploy, elf_audit, package_format, package_install, size_report};

pub(super) fn run_control_loop_deploy(command: DeployArgs) -> ExitCode {
    let target = match command.device.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("control-loop-deploy failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    let plan = PackageBuildPlan::from_build_args(command.build);
    let compression = plan.compression();
    let package_path = match build_package(&plan) {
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
    let plan = PackageBuildPlan::from_build_args(command.build);
    let compression = plan.compression();
    let device_target = match command.device.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("deploy failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match build_package(&plan) {
        Ok(package_path) => run_package_install_with_target(
            package_path,
            device_target,
            command.skip_qml,
            compression,
            command.plain_progress,
        ),
        Err(error) => {
            eprintln!("deploy failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_build(args: BuildArgs) -> ExitCode {
    let plan = PackageBuildPlan::from_build_args(args);
    match build_package(&plan) {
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

pub(super) fn run_check(args: BuildArgs) -> ExitCode {
    let plan = PackageBuildPlan::from_build_args(args);
    match build_package(&plan) {
        Ok(path) => {
            println!("Package check passed: {}", path.display());
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("cargo vescpkg check failed: {error}");
            ExitCode::FAILURE
        }
    }
}

pub(super) fn run_inspect(args: InspectArgs) -> ExitCode {
    let package = match package_install::read_package_from_path(&args.package) {
        Ok(package) => package,
        Err(error) => {
            eprintln!("package inspect failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    if args.json {
        let report = package_inspection_json(&package, &args.package);
        match serde_json::to_string_pretty(&report) {
            Ok(json) => println!("{json}"),
            Err(error) => {
                eprintln!("package inspect failed to render JSON: {error}");
                return ExitCode::FAILURE;
            }
        }
    } else {
        let qml = package.qml_app_ui.as_ref();
        println!("Package: {}", package.name);
        println!("Path: {}", args.package.display());
        println!("Lisp data: {} bytes", package.lisp_data.len());
        match qml {
            Some(qml) => println!(
                "QML: {} bytes ({})",
                qml.source().len(),
                if qml.is_fullscreen() {
                    "fullscreen"
                } else {
                    "embedded"
                }
            ),
            None => println!("QML: none"),
        }
    }
    ExitCode::SUCCESS
}

fn package_inspection_json(
    package: &package_install::VescPackage,
    path: &std::path::Path,
) -> serde_json::Value {
    let qml = package.qml_app_ui.as_ref();
    serde_json::json!({
        "path": path,
        "name": package.name,
        "description": package.description_md,
        "lisp_data_bytes": package.lisp_data.len(),
        "qml": qml.map(|qml| serde_json::json!({
            "source_bytes": qml.source().len(),
            "fullscreen": qml.is_fullscreen(),
        })),
    })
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
        let plan = PackageBuildPlan::from_audit_args(args);
        match std::env::current_dir() {
            Ok(root) => {
                plan.audit_built_elf(&root, args.no_builtins.then_some(false), args.deny_panic)
            }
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

pub(super) fn run_size_report(args: SizeReportArgs) -> ExitCode {
    let compare = args.compare.clone();
    let has_compare = args.compare.is_some();
    let json = args.json;
    let top_symbols_limit = args.top;
    let compression = args.compression;
    let request = match args.try_into_input() {
        Err(error) => {
            eprintln!("size-report failed: {error}");
            return ExitCode::FAILURE;
        }
        Ok(input) => match input {
            SizeReportInput::Explicit { package, artifacts } => {
                let (label_path, elf_path, vescpkg) = match artifacts {
                    super::ExplicitArtifacts::Elf(path) => {
                        (path.clone(), Some(path), size_report::VescpkgInput::None)
                    }
                    super::ExplicitArtifacts::Vescpkg(path) => (
                        path.clone(),
                        None,
                        size_report::VescpkgInput::Required(path),
                    ),
                    super::ExplicitArtifacts::ElfAndVescpkg { elf, vescpkg } => (
                        elf.clone(),
                        Some(elf),
                        size_report::VescpkgInput::Required(vescpkg),
                    ),
                };
                let label = label_path
                    .file_name()
                    .map_or(package, |name| name.to_string_lossy().into_owned());
                size_report::SizeReportRequest {
                    label,
                    elf_path,
                    flat_bin_path: None,
                    vescpkg,
                    compare_vescpkg_path: compare.clone(),
                    top_symbols_limit,
                    compression,
                }
            }
            SizeReportInput::PackageBuild {
                package,
                manifest_path,
                target,
                profile,
                features,
                build: should_build,
            } => {
                let root = match std::env::current_dir() {
                    Ok(root) => root,
                    Err(error) => {
                        eprintln!("size-report failed: {error}");
                        return ExitCode::from(1);
                    }
                };
                let plan = PackageBuildPlan::from_size_report_selection(
                    package,
                    manifest_path,
                    target,
                    profile,
                    features,
                    compression,
                );
                let paths = match plan.resolve_artifacts(&root, should_build) {
                    Ok(paths) => paths,
                    Err(error) => {
                        eprintln!("size-report failed: {error}");
                        return ExitCode::from(1);
                    }
                };
                let vescpkg = match (paths.vescpkg_path, has_compare) {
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
                    compare_vescpkg_path: compare,
                    top_symbols_limit,
                    compression,
                }
            }
        },
    };

    match size_report::generate_size_report(&request) {
        Ok(report) => {
            if json {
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

#[derive(Debug, Clone, PartialEq, Eq)]
struct PackageBuildPlan {
    options: build::BuildOptions,
}

impl PackageBuildPlan {
    fn from_build_args(args: BuildArgs) -> Self {
        Self::from_selection(
            args.package,
            args.manifest_path,
            args.target,
            args.profile,
            args.features,
            args.compression,
        )
    }

    fn from_audit_args(args: &ElfAuditArgs) -> Self {
        Self::from_selection(
            args.package.clone(),
            None,
            args.target.clone(),
            args.profile.clone(),
            None,
            crate::package_format::PackageCompression::Fast,
        )
    }

    fn from_size_report_selection(
        package: String,
        manifest_path: Option<PathBuf>,
        target: String,
        profile: String,
        features: Option<String>,
        compression: crate::package_format::PackageCompression,
    ) -> Self {
        Self::from_selection(
            package,
            manifest_path,
            target,
            profile,
            features,
            compression,
        )
    }

    fn from_selection(
        package: String,
        manifest_path: Option<PathBuf>,
        target: String,
        profile: String,
        features: Option<String>,
        compression: crate::package_format::PackageCompression,
    ) -> Self {
        Self {
            options: build::BuildOptions {
                package,
                manifest_path,
                target,
                profile,
                features,
                compression,
            },
        }
    }

    fn compression(&self) -> crate::package_format::PackageCompression {
        self.options.compression
    }

    fn build(&self, root: &std::path::Path) -> Result<PathBuf, String> {
        build::build_package(root, &self.options).map_err(|error| error.to_string())
    }

    fn resolve_artifacts(
        &self,
        root: &std::path::Path,
        build_first: bool,
    ) -> Result<build::PackageArtifactPaths, build::BuildError> {
        build::resolve_package_artifacts(root, &self.options, build_first)
    }

    fn audit_built_elf(
        &self,
        root: &std::path::Path,
        audit_builtins: Option<bool>,
        deny_panic: bool,
    ) -> Result<PathBuf, build::BuildError> {
        build::audit_built_package_elf(
            root,
            &self.options.package,
            &self.options.target,
            &self.options.profile,
            audit_builtins,
            deny_panic,
        )
    }
}

fn build_package(plan: &PackageBuildPlan) -> Result<PathBuf, String> {
    let root = std::env::current_dir()
        .map_err(|error| format!("failed to resolve current directory: {error}"))?;
    plan.build(&root)
}

#[cfg(test)]
mod tests;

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
    let target = match command.device.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("package install failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    run_package_install_with_target(
        command.package_path,
        target,
        command.skip_qml,
        command.compression,
        command.plain_progress,
    )
}

fn run_package_install_with_target(
    package_path: PathBuf,
    target: crate::loopback::LoopbackTarget,
    skip_qml: bool,
    compression: crate::package_format::PackageCompression,
    plain_progress: bool,
) -> ExitCode {
    let options = package_install::PackageInstallOptions {
        skip_qml,
        compression,
        plain_progress,
    };
    match package_install::install_over_ble_with_options(package_path, target, options) {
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
    let target = match command.device.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("package erase failed: {error}");
            return ExitCode::FAILURE;
        }
    };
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
