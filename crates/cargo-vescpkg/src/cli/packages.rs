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
    let compression = command.build.compression;
    let plan = PackageBuildPlan::from_build_args(command.build);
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
    let compression = command.build.compression;
    let plan = PackageBuildPlan::from_build_args(command.build);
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
    let InspectArgs {
        package: path,
        json,
    } = args;
    let plan = PackageBuildPlan::from_inspect_archive(path);
    let (path, package) = match plan.inspect_archive() {
        Ok(package) => package,
        Err(error) => {
            eprintln!("package inspect failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    if json {
        let report = package_inspection_json(&package, &path);
        match serde_json::to_string_pretty(&report) {
            Ok(json) => println!("{json}"),
            Err(error) => {
                eprintln!("package inspect failed to render JSON: {error}");
                return ExitCode::FAILURE;
            }
        }
    } else {
        print!("{}", package_inspection_text(&package, &path));
    }
    ExitCode::SUCCESS
}

fn package_inspection_text(
    package: &package_install::VescPackage,
    path: &std::path::Path,
) -> String {
    let mut report = format!(
        "Package: {}\nDescription: {}\nPath: {}\nLisp data: {} bytes\n",
        package.name,
        package.description_md,
        path.display(),
        package.lisp_data.len()
    );
    match package.qml_app_ui.as_ref() {
        Some(qml) => {
            use std::fmt::Write as _;
            let mode = if qml.is_fullscreen() {
                "fullscreen"
            } else {
                "embedded"
            };
            let _ = writeln!(report, "QML: {} bytes ({mode})", qml.source().len());
        }
        None => report.push_str("QML: none\n"),
    }
    report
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
    let json = args.json;
    let top_symbols_limit = args.top;
    let compression = args.compression;
    let input = match args.try_into_input() {
        Err(error) => {
            eprintln!("size-report failed: {error}");
            return ExitCode::FAILURE;
        }
        Ok(input) => input,
    };
    let (plan, should_build) = PackageBuildPlan::from_size_report_input(input, compression);
    let root = if plan.requires_cargo_root() {
        match std::env::current_dir() {
            Ok(root) => Some(root),
            Err(error) => {
                eprintln!("size-report failed: {error}");
                return ExitCode::from(1);
            }
        }
    } else {
        None
    };
    let request = match plan.size_report_request(
        root.as_deref(),
        should_build,
        compare,
        top_symbols_limit,
        compression,
    ) {
        Ok(request) => request,
        Err(error) => {
            eprintln!("size-report failed: {error}");
            return ExitCode::from(1);
        }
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
enum PackageBuildPlan {
    Cargo(build::BuildOptions),
    ExplicitSizeReport {
        package: String,
        artifacts: super::ExplicitArtifacts,
    },
    InspectArchive(PathBuf),
}

impl PackageBuildPlan {
    fn from_inspect_archive(path: PathBuf) -> Self {
        Self::InspectArchive(path)
    }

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
            args.manifest_path.clone(),
            args.target.clone(),
            args.profile.clone(),
            args.features.clone(),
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

    fn from_size_report_input(
        input: SizeReportInput,
        compression: crate::package_format::PackageCompression,
    ) -> (Self, bool) {
        match input {
            SizeReportInput::Explicit { package, artifacts } => {
                (Self::ExplicitSizeReport { package, artifacts }, false)
            }
            SizeReportInput::PackageBuild {
                package,
                manifest_path,
                target,
                profile,
                features,
                build,
            } => (
                Self::from_size_report_selection(
                    package,
                    manifest_path,
                    target,
                    profile,
                    features,
                    compression,
                ),
                build,
            ),
        }
    }

    fn from_selection(
        package: String,
        manifest_path: Option<PathBuf>,
        target: String,
        profile: String,
        features: Option<String>,
        compression: crate::package_format::PackageCompression,
    ) -> Self {
        Self::Cargo(build::BuildOptions {
            package,
            manifest_path,
            target,
            profile,
            features,
            compression,
        })
    }

    fn cargo_options(&self) -> Result<&build::BuildOptions, build::BuildError> {
        match self {
            Self::Cargo(options) => Ok(options),
            Self::ExplicitSizeReport { .. } | Self::InspectArchive(_) => Err(build::BuildError(
                "non-Cargo package plan has no Cargo package selection".to_owned(),
            )),
        }
    }

    fn requires_cargo_root(&self) -> bool {
        matches!(self, Self::Cargo(_))
    }

    fn build(&self, root: &std::path::Path) -> Result<PathBuf, String> {
        let options = self.cargo_options().map_err(|error| error.to_string())?;
        build::build_package(root, options).map_err(|error| error.to_string())
    }

    fn resolve_artifacts(
        &self,
        root: &std::path::Path,
        build_first: bool,
    ) -> Result<build::PackageArtifactPaths, build::BuildError> {
        build::resolve_package_artifacts(root, self.cargo_options()?, build_first)
    }

    fn inspect_archive(&self) -> Result<(PathBuf, package_install::VescPackage), String> {
        let Self::InspectArchive(path) = self else {
            return Err("Cargo package plan does not contain an archive to inspect".to_owned());
        };
        package_install::read_package_from_path(path)
            .map(|package| (path.clone(), package))
            .map_err(|error| error.to_string())
    }

    fn size_report_request(
        &self,
        root: Option<&std::path::Path>,
        build_first: bool,
        compare_vescpkg_path: Option<PathBuf>,
        top_symbols_limit: usize,
        compression: crate::package_format::PackageCompression,
    ) -> Result<size_report::SizeReportRequest, String> {
        match self {
            Self::ExplicitSizeReport { package, artifacts } => {
                let (label_path, elf_path, vescpkg) = match artifacts {
                    super::ExplicitArtifacts::Elf(path) => (
                        path.clone(),
                        Some(path.clone()),
                        size_report::VescpkgInput::None,
                    ),
                    super::ExplicitArtifacts::Vescpkg(path) => (
                        path.clone(),
                        None,
                        size_report::VescpkgInput::Required(path.clone()),
                    ),
                    super::ExplicitArtifacts::ElfAndVescpkg { elf, vescpkg } => (
                        elf.clone(),
                        Some(elf.clone()),
                        size_report::VescpkgInput::Required(vescpkg.clone()),
                    ),
                };
                let label = label_path.file_name().map_or_else(
                    || package.clone(),
                    |name| name.to_string_lossy().into_owned(),
                );
                Ok(size_report::SizeReportRequest {
                    label,
                    elf_path,
                    flat_bin_path: None,
                    vescpkg,
                    compare_vescpkg_path,
                    top_symbols_limit,
                    compression,
                })
            }
            Self::Cargo(_) => {
                let root = root.ok_or_else(|| {
                    "failed to resolve current directory for Cargo package selection".to_owned()
                })?;
                let paths = self
                    .resolve_artifacts(root, build_first)
                    .map_err(|error| error.to_string())?;
                let has_compare = compare_vescpkg_path.is_some();
                let vescpkg = match (paths.vescpkg_path, has_compare) {
                    (Some(path), true) => size_report::VescpkgInput::Required(path),
                    (Some(path), false) => size_report::VescpkgInput::Optional(path),
                    (None, true) => {
                        return Err("no up-to-date staged `.vescpkg` matches the current build (re-run with `--build` or pass `--vescpkg` explicitly for `--compare`)".to_owned());
                    }
                    (None, false) => size_report::VescpkgInput::None,
                };
                Ok(size_report::SizeReportRequest {
                    label: format!("{} ({})", paths.display_name, paths.package_name),
                    elf_path: Some(paths.elf_path),
                    flat_bin_path: paths.flat_bin_path,
                    vescpkg,
                    compare_vescpkg_path,
                    top_symbols_limit,
                    compression,
                })
            }
            Self::InspectArchive(_) => {
                Err("archive inspection plan cannot generate a size report".to_owned())
            }
        }
    }

    fn audit_built_elf(
        &self,
        root: &std::path::Path,
        audit_builtins: Option<bool>,
        deny_panic: bool,
    ) -> Result<PathBuf, build::BuildError> {
        let options = self.cargo_options()?;
        build::audit_built_package_elf(root, options, audit_builtins, deny_panic)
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
