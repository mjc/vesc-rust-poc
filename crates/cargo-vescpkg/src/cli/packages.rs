use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::process::ExitCode;
use std::thread;
use std::time::{Duration, SystemTime};

use super::{
    BuildArgs, DeployArgs, ElfAuditArgs, InspectArgs, LispRunAction, PackageEraseArgs,
    PackageInstallArgs, PackagePackArgs, PackageRunArgs, SizeReportArgs, SizeReportInput,
    WatchArgs,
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

    const fn requires_cargo_root(&self) -> bool {
        match self {
            Self::Cargo(_) => true,
            Self::ExplicitSizeReport { .. } | Self::InspectArchive(_) => false,
        }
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
                    super::ExplicitArtifacts::Elf(path) => {
                        if compare_vescpkg_path.is_some() {
                            return Err(
                                "`--compare` requires a current `.vescpkg` archive (pass `--vescpkg <PATH>` or `--build`)"
                                    .to_owned(),
                            );
                        }
                        (
                            path.clone(),
                            Some(path.clone()),
                            size_report::VescpkgInput::None,
                        )
                    }
                    super::ExplicitArtifacts::Vescpkg(path) => (
                        path.clone(),
                        None,
                        size_report::VescpkgInput::Required {
                            path: path.clone(),
                            compare_path: compare_vescpkg_path,
                        },
                    ),
                    super::ExplicitArtifacts::ElfAndVescpkg { elf, vescpkg } => (
                        elf.clone(),
                        Some(elf.clone()),
                        size_report::VescpkgInput::Required {
                            path: vescpkg.clone(),
                            compare_path: compare_vescpkg_path,
                        },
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
                let vescpkg = match (paths.vescpkg_path, compare_vescpkg_path) {
                    (Some(path), Some(compare_path)) => size_report::VescpkgInput::Required {
                        path,
                        compare_path: Some(compare_path),
                    },
                    (Some(path), None) => size_report::VescpkgInput::Optional(path),
                    (None, Some(_)) => {
                        return Err("no up-to-date staged `.vescpkg` matches the current build (re-run with `--build` or pass `--vescpkg` explicitly for `--compare`)".to_owned());
                    }
                    (None, None) => size_report::VescpkgInput::None,
                };
                Ok(size_report::SizeReportRequest {
                    label: format!("{} ({})", paths.display_name, paths.package_name),
                    elf_path: Some(paths.elf_path),
                    flat_bin_path: paths.flat_bin_path,
                    vescpkg,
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

pub(super) fn run_package_run(command: PackageRunArgs) -> ExitCode {
    let target = match command.device.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("package run failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    let running = match command.action {
        LispRunAction::Start => true,
        LispRunAction::Stop => false,
    };
    match package_install::set_lisp_running_over_ble_with_options(
        target,
        running,
        command.plain_progress,
    ) {
        Ok(()) => {
            println!("Package {}", if running { "started" } else { "stopped" });
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("package run failed: {error}");
            ExitCode::FAILURE
        }
    }
}

enum WatchInstallMode {
    BuildOnly,
    AutoInstall(crate::loopback::LoopbackTarget),
}

pub(super) fn run_watch(args: WatchArgs) -> ExitCode {
    let WatchArgs {
        build,
        device,
        auto_install,
        poll_interval_ms,
        skip_qml,
        plain_progress,
    } = args;
    let compression = build.compression;
    let options = build::BuildOptions {
        package: build.package,
        manifest_path: build.manifest_path,
        target: build.target,
        profile: build.profile,
        features: build.features,
        compression,
    };
    let root = match std::env::current_dir() {
        Ok(root) => root,
        Err(error) => {
            eprintln!("watch failed to resolve current directory: {error}");
            return ExitCode::FAILURE;
        }
    };
    let roots = match build::package_watch_roots(&root, &options) {
        Ok(roots) => roots,
        Err(error) => {
            eprintln!("watch failed to resolve package inputs: {error}");
            return ExitCode::FAILURE;
        }
    };
    let install_mode = if auto_install {
        match device.try_into_loopback_target() {
            Ok(target) => WatchInstallMode::AutoInstall(target),
            Err(error) => {
                eprintln!("watch --auto-install requires a valid device target: {error}");
                return ExitCode::FAILURE;
            }
        }
    } else {
        WatchInstallMode::BuildOnly
    };
    let install_options = package_install::PackageInstallOptions {
        skip_qml,
        compression,
        plain_progress,
    };
    let mut snapshot = match InputSnapshot::capture(&roots) {
        Ok(snapshot) => snapshot,
        Err(error) => {
            eprintln!("watch failed to inspect package inputs: {error}");
            return ExitCode::FAILURE;
        }
    };

    eprintln!("watch: building selected package");
    report_watch_cycle(run_watch_cycle(
        &options,
        &root,
        &install_mode,
        install_options,
    ));

    let poll_interval = Duration::from_millis(u64::from(poll_interval_ms.get()));
    loop {
        thread::sleep(poll_interval);
        let observed = match InputSnapshot::capture(&roots) {
            Ok(snapshot) => snapshot,
            Err(error) => {
                eprintln!("watch failed to inspect package inputs: {error}");
                continue;
            }
        };
        if observed == snapshot {
            continue;
        }

        let mut stable = observed;
        loop {
            thread::sleep(poll_interval);
            match InputSnapshot::capture(&roots) {
                Ok(next) if next == stable => break,
                Ok(next) => stable = next,
                Err(error) => {
                    eprintln!("watch failed to inspect package inputs: {error}");
                    stable = snapshot.clone();
                    break;
                }
            }
        }
        if stable == snapshot {
            continue;
        }
        snapshot = stable;
        eprintln!("watch: package inputs changed; rebuilding selected package");
        report_watch_cycle(run_watch_cycle(
            &options,
            &root,
            &install_mode,
            install_options,
        ));
    }
}

fn run_watch_cycle(
    options: &build::BuildOptions,
    root: &std::path::Path,
    install_mode: &WatchInstallMode,
    install_options: package_install::PackageInstallOptions,
) -> Result<PathBuf, WatchCycleError> {
    let build = || build::build_package(root, options).map_err(|error| error.to_string());
    match install_mode {
        WatchInstallMode::BuildOnly => build_then_maybe_install(false, build, |_| Ok(())),
        WatchInstallMode::AutoInstall(target) => build_then_maybe_install(true, build, |path| {
            package_install::install_over_ble_with_options(path, target.clone(), install_options)
                .map(|report| eprintln!("watch: installed {}", report.package_name))
                .map_err(|error| error.to_string())
        }),
    }
}

#[derive(Debug, PartialEq, Eq)]
enum WatchCycleError {
    Build(String),
    Install(String),
}

fn build_then_maybe_install(
    auto_install: bool,
    build: impl FnOnce() -> Result<PathBuf, String>,
    install: impl FnOnce(&std::path::Path) -> Result<(), String>,
) -> Result<PathBuf, WatchCycleError> {
    let package_path = build().map_err(WatchCycleError::Build)?;
    if auto_install {
        install(&package_path).map_err(WatchCycleError::Install)?;
    }
    Ok(package_path)
}

fn report_watch_cycle(result: Result<PathBuf, WatchCycleError>) {
    match result {
        Ok(path) => eprintln!("watch: validated package ready at {}", path.display()),
        Err(WatchCycleError::Build(error)) => {
            eprintln!("watch: build failed; not installing until inputs change: {error}");
        }
        Err(WatchCycleError::Install(error)) => {
            eprintln!("watch: install failed; will not retry until inputs change: {error}");
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct InputSnapshot(BTreeMap<PathBuf, InputStamp>);

#[derive(Debug, Clone, PartialEq, Eq)]
struct InputStamp {
    length: u64,
    modified: SystemTime,
}

impl InputSnapshot {
    fn capture(roots: &[PathBuf]) -> std::io::Result<Self> {
        let mut files = BTreeMap::new();
        for root in roots {
            collect_package_inputs(root, &mut files)?;
        }
        Ok(Self(files))
    }
}

fn collect_package_inputs(
    path: &std::path::Path,
    files: &mut BTreeMap<PathBuf, InputStamp>,
) -> std::io::Result<()> {
    let metadata = match fs::symlink_metadata(path) {
        Ok(metadata) => metadata,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(()),
        Err(error) => return Err(error),
    };
    if metadata.file_type().is_symlink() {
        return Ok(());
    }
    if metadata.is_dir() {
        let name = path.file_name().and_then(|name| name.to_str());
        let is_generated = match name {
            Some("target" | ".git" | ".direnv" | "node_modules") => true,
            Some(_) | None => false,
        };
        if is_generated {
            return Ok(());
        }
        let mut entries = fs::read_dir(path)?.collect::<Result<Vec<_>, _>>()?;
        entries.sort_by_key(std::fs::DirEntry::path);
        for entry in entries {
            collect_package_inputs(&entry.path(), files)?;
        }
    } else if metadata.is_file() {
        files.insert(
            path.to_path_buf(),
            InputStamp {
                length: metadata.len(),
                modified: metadata.modified().unwrap_or(SystemTime::UNIX_EPOCH),
            },
        );
    }
    Ok(())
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
