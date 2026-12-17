use std::fs;
use std::path::{Component, Path, PathBuf};
use std::process::ExitCode;

use clap::{Args, ValueEnum};

const CARGO_VESCPKG_MANIFEST_DIR: &str = env!("CARGO_MANIFEST_DIR");

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ValueEnum)]
pub(super) enum PackageTemplate {
    /// Stateless echo app-data package with host `FirmwareTest` coverage.
    #[default]
    Minimal,
    /// Stateful telemetry responder returning a typed `VescMessage` snapshot.
    Monitor,
    /// Periodic `Worker` thread with shared state and typed status responses.
    Worker,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct SdkSourceArgs {
    /// Package template to scaffold (`minimal`, `monitor`, or `worker`).
    #[arg(long, value_enum, default_value_t = PackageTemplate::Minimal)]
    pub(super) template: PackageTemplate,
    /// VESC Rust SDK checkout to use for local path dependencies.
    #[arg(long, conflicts_with_all = ["sdk_git", "sdk_rev", "sdk_branch", "sdk_tag"])]
    pub(super) sdk_path: Option<PathBuf>,
    /// Git repository URL for pinned SDK dependencies (`vescpkg-rs`, `vescpkg-build-support`).
    #[arg(long, conflicts_with = "sdk_path")]
    pub(super) sdk_git: Option<String>,
    /// Git revision (commit SHA) to pin when using `--sdk-git`.
    #[arg(long, requires = "sdk_git", conflicts_with_all = ["sdk_branch", "sdk_tag"])]
    pub(super) sdk_rev: Option<String>,
    /// Git branch to track when using `--sdk-git`.
    #[arg(long, requires = "sdk_git", conflicts_with_all = ["sdk_rev", "sdk_tag"])]
    pub(super) sdk_branch: Option<String>,
    /// Git tag to pin when using `--sdk-git`.
    #[arg(long, requires = "sdk_git", conflicts_with_all = ["sdk_rev", "sdk_branch"])]
    pub(super) sdk_tag: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum SdkSource {
    LocalPath(PathBuf),
    Git { url: String, spec: Option<GitRef> },
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum GitRef {
    Rev(String),
    Branch(String),
    Tag(String),
}

impl SdkSourceArgs {
    fn resolve(&self) -> Result<SdkSource, String> {
        if let Some(url) = &self.sdk_git {
            validate_git_token("SDK git URL", url)?;
            let spec = if let Some(rev) = &self.sdk_rev {
                validate_git_token("SDK git rev", rev)?;
                Some(GitRef::Rev(rev.clone()))
            } else if let Some(branch) = &self.sdk_branch {
                validate_git_token("SDK git branch", branch)?;
                Some(GitRef::Branch(branch.clone()))
            } else if let Some(tag) = &self.sdk_tag {
                validate_git_token("SDK git tag", tag)?;
                Some(GitRef::Tag(tag.clone()))
            } else {
                None
            };
            return Ok(SdkSource::Git {
                url: url.clone(),
                spec,
            });
        }
        let sdk_root = self
            .sdk_path
            .clone()
            .or_else(|| find_sdk_root(Path::new(CARGO_VESCPKG_MANIFEST_DIR)))
            .ok_or_else(|| {
                "could not locate the VESC Rust SDK checkout; pass `--sdk-path <checkout>` or `--sdk-git <url>`".to_owned()
            })?;
        validate_sdk_root(&sdk_root)?;
        Ok(SdkSource::LocalPath(sdk_root))
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct NewArgs {
    /// Cargo package name.
    pub(super) name: String,
    /// Directory to create. Defaults to a directory named after the package.
    #[arg(long)]
    pub(super) path: Option<PathBuf>,
    #[command(flatten)]
    pub(super) sdk: SdkSourceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct InitArgs {
    /// Existing empty directory to initialize (defaults to the current directory).
    pub(super) path: Option<PathBuf>,
    /// Cargo package name (defaults to the directory name).
    #[arg(long)]
    pub(super) name: Option<String>,
    #[command(flatten)]
    pub(super) sdk: SdkSourceArgs,
}

pub(super) fn run_new(args: NewArgs) -> ExitCode {
    let path = args.path.unwrap_or_else(|| PathBuf::from(&args.name));
    run_initialize(&args.name, &path, &args.sdk, true)
}

pub(super) fn run_init(args: InitArgs) -> ExitCode {
    let path = args.path.unwrap_or_else(|| PathBuf::from("."));
    let name = args.name.or_else(|| {
        path.file_name()
            .and_then(|value| value.to_str())
            .map(str::to_owned)
    });
    let Some(name) = name else {
        eprintln!("cargo vescpkg init failed: pass --name when initializing `.`");
        return ExitCode::FAILURE;
    };
    run_initialize(&name, &path, &args.sdk, false)
}

fn run_initialize(
    name: &str,
    path: &Path,
    sdk: &SdkSourceArgs,
    create_directory: bool,
) -> ExitCode {
    match initialize(name, path, sdk, create_directory) {
        Ok(()) => {
            println!(
                "Initialized Rust VESC package `{name}` ({}) in {}",
                template_name(sdk.template),
                path.display()
            );
            println!(
                "Test it with `cargo test --manifest-path {}/Cargo.toml`",
                path.display()
            );
            println!(
                "Check & package it with `cargo vescpkg check --manifest-path {}/Cargo.toml -p {name}`",
                path.display()
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("cargo vescpkg init failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn initialize(
    name: &str,
    path: &Path,
    sdk: &SdkSourceArgs,
    create_directory: bool,
) -> Result<(), String> {
    validate_package_name(name)?;
    let source = sdk.resolve()?;

    if create_directory {
        if path.exists()
            && (!path.is_dir()
                || fs::read_dir(path)
                    .map_err(|error| error.to_string())?
                    .next()
                    .is_some())
        {
            return Err(format!(
                "destination `{}` already exists and is not empty",
                path.display()
            ));
        }
        fs::create_dir_all(path).map_err(|error| error.to_string())?;
    } else if !path.is_dir() {
        return Err(format!("directory `{}` does not exist", path.display()));
    }

    let manifest_dir = path.canonicalize().map_err(|error| error.to_string())?;
    let (rs_dep, rs_dev_dep, build_support_dep) = match &source {
        SdkSource::LocalPath(sdk_root) => {
            let sdk_root = sdk_root.canonicalize().map_err(|error| error.to_string())?;
            let rs_path = relative_path(&manifest_dir, &sdk_root.join("crates/vescpkg-rs"))?;
            let build_support_path = relative_path(
                &manifest_dir,
                &sdk_root.join("crates/vescpkg-build-support"),
            )?;
            let rs_path = toml_escape(&rs_path);
            let build_support_path = toml_escape(&build_support_path);
            (
                format!(
                    "{{ path = \"{rs_path}\", default-features = false, features = [\"macros\", \"panic-never\"] }}"
                ),
                format!("{{ path = \"{rs_path}\", features = [\"macros\", \"test-support\"] }}"),
                format!("{{ path = \"{build_support_path}\" }}"),
            )
        }
        SdkSource::Git { url, spec } => {
            let git_clause = format_git_dependency_clause(url, spec.as_ref());
            (
                format!(
                    "{{ {git_clause}, default-features = false, features = [\"macros\", \"panic-never\"] }}"
                ),
                format!("{{ {git_clause}, features = [\"macros\", \"test-support\"] }}"),
                format!("{{ {git_clause} }}"),
            )
        }
    };

    let display_name = display_name(name);
    let files = [
        (
            ".cargo/config.toml",
            "[target.thumbv7em-none-eabihf]\nlinker = \"arm-none-eabi-gcc\"\n".to_owned(),
        ),
        (
            "Cargo.toml",
            format!(
                "[package]\nname = \"{name}\"\nversion = \"0.1.0\"\nedition = \"2024\"\ndescription = \"Rust VESC package\"\npublish = false\n\n[package.metadata.vescpkg]\nname = \"{}\"\nversion = \"0.1.0\"\naudit-builtins = true\ndeny-panic = true\n\n[dependencies]\nvescpkg-rs = {rs_dep}\n\n[dev-dependencies]\nvescpkg-rs = {rs_dev_dep}\n\n[build-dependencies]\nvescpkg-build-support = {build_support_dep}\n\n[profile.release]\npanic = \"abort\"\nlto = true\ncodegen-units = 1\nopt-level = \"z\"\n\n[workspace]\n",
                toml_escape(&display_name),
            ),
        ),
        (
            "build.rs",
            "fn main() {\n    vescpkg_build_support::build_current_package();\n}\n".to_owned(),
        ),
        ("src/main.rs", render_template_main(sdk.template).to_owned()),
        (
            "package/README.md",
            format!(
                "# {display_name}\n\n{}\n",
                template_readme_summary(sdk.template)
            ),
        ),
    ];
    for (relative, _) in &files {
        if manifest_dir.join(relative).exists() {
            return Err(format!(
                "refusing to overwrite `{}`",
                manifest_dir.join(relative).display()
            ));
        }
    }
    for (relative, contents) in files {
        let destination = manifest_dir.join(relative);
        if let Some(parent) = destination.parent() {
            fs::create_dir_all(parent).map_err(|error| error.to_string())?;
        }
        fs::write(destination, contents).map_err(|error| error.to_string())?;
    }
    Ok(())
}

fn format_git_dependency_clause(url: &str, spec: Option<&GitRef>) -> String {
    let mut clause = format!("git = \"{}\"", toml_escape(url));
    match spec {
        Some(GitRef::Rev(rev)) => {
            clause.push_str(&format!(", rev = \"{}\"", toml_escape(rev)));
        }
        Some(GitRef::Branch(branch)) => {
            clause.push_str(&format!(", branch = \"{}\"", toml_escape(branch)));
        }
        Some(GitRef::Tag(tag)) => {
            clause.push_str(&format!(", tag = \"{}\"", toml_escape(tag)));
        }
        None => {}
    }
    clause
}

fn template_name(template: PackageTemplate) -> &'static str {
    match template {
        PackageTemplate::Minimal => "minimal",
        PackageTemplate::Monitor => "monitor",
        PackageTemplate::Worker => "worker",
    }
}

fn template_readme_summary(template: PackageTemplate) -> &'static str {
    match template {
        PackageTemplate::Minimal => "A minimal no-alloc Rust VESC package.",
        PackageTemplate::Monitor => "A typed telemetry monitor Rust VESC package.",
        PackageTemplate::Worker => "A periodic worker Rust VESC package with typed status replies.",
    }
}

fn render_template_main(template: PackageTemplate) -> &'static str {
    match template {
        PackageTemplate::Minimal => {
            r#"#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![forbid(unsafe_code)]

use vescpkg_rs::prelude::*;

struct Package;
struct EchoAppData;

impl VescPackage for Package {
    type State = ();

    fn start(start: PackageStart<'_>) -> Result<StatefulPackageStart<'_, ()>, PackageStartError> {
        let mut started = start.install_stateless()?;
        started.register_app_data::<EchoAppData>()?;
        Ok(started)
    }
}

vescpkg_rs::vesc_package!(Package, app_data = EchoAppData);

impl AppDataHandler for EchoAppData {
    type State = ();

    fn handle(
        _context: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        let bytes = packet.as_bytes();
        let _ = reply.write_prefix(bytes, bytes.len());
    }
}

#[cfg(test)]
mod tests {
    use super::Package;
    use vescpkg_rs::testing::FirmwareTest;

    #[test]
    fn echoes_app_data_packets_through_production_handler() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<Package>().expect("start package");

        let reply = pkg.dispatch_app_data(b"vesc").expect("dispatch");
        assert_eq!(reply.as_bytes(), Some(&b"vesc"[..]));
        assert!(pkg.stop());
    }
}
"#
        }
        PackageTemplate::Monitor => {
            r#"#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![forbid(unsafe_code)]

use vescpkg_rs::prelude::*;
use vescpkg_rs::FirmwareMotorTelemetry;

const STATUS_COMMAND: u8 = 1;

#[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
#[vesc_message(id = STATUS_COMMAND, endian = "be")]
struct MonitorStatus {
    #[vesc_message(wire = u16, scale = 100.0)]
    voltage_v: f32,
    #[vesc_message(wire = i16, scale = 10.0)]
    mosfet_temp_c: f32,
    #[vesc_message(wire = i16, scale = 10.0)]
    motor_temp_c: f32,
    queries: u32,
}

struct MonitorState {
    telemetry: FirmwareMotorTelemetry,
    queries: u32,
}

struct Package;
struct MonitorAppData;

impl VescPackage for Package {
    type State = MonitorState;

    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        let telemetry = start.firmware().telemetry();
        let mut started = start.install_runtime_state(MonitorState {
            telemetry,
            queries: 0,
        })?;
        started.register_app_data::<MonitorAppData>()?;
        Ok(started)
    }
}

vescpkg_rs::vesc_package!(Package, state = MonitorState, app_data = MonitorAppData);

impl AppDataHandler for MonitorAppData {
    type State = MonitorState;

    fn handle(
        context: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        if packet.as_bytes() != [STATUS_COMMAND] {
            return;
        }
        let mut encoded = [0_u8; MonitorStatus::WIRE_LEN];
        let Some(len) = context.with_state_mut(|state| {
            state.queries = state.queries.saturating_add(1);
            let status = MonitorStatus {
                voltage_v: state.telemetry.input_voltage().voltage().as_volts(),
                mosfet_temp_c: state
                    .telemetry
                    .mosfet_temperature()
                    .temperature()
                    .as_degrees_celsius(),
                motor_temp_c: state
                    .telemetry
                    .motor_temperature()
                    .temperature()
                    .as_degrees_celsius(),
                queries: state.queries,
            };
            status.encode(&mut encoded)
        }) else {
            return;
        };
        let _ = reply.write_prefix(&encoded, len);
    }
}

#[cfg(test)]
mod tests {
    use super::{MonitorStatus, Package, STATUS_COMMAND};
    use vescpkg_rs::prelude::{Temperature, Voltage};
    use vescpkg_rs::testing::FirmwareTest;
    use vescpkg_rs::{InputVoltage, MosfetTemperature, MotorTemperature};

    #[test]
    fn monitor_reports_live_telemetry_through_production_handler() {
        let fw = FirmwareTest::new();
        fw.set_input_voltage_and_temperatures(
            InputVoltage::new(Voltage::from_volts(50.4)),
            MosfetTemperature::new(Temperature::from_degrees_celsius(32.5)),
            MotorTemperature::new(Temperature::from_degrees_celsius(41.0)),
        );
        let pkg = fw.start_package::<Package>().expect("start package");

        let reply = pkg.dispatch_app_data(&[STATUS_COMMAND]).expect("dispatch");
        let status = MonitorStatus::decode(reply.as_bytes().expect("reply bytes"))
            .expect("decode status");
        assert!((status.voltage_v - 50.4).abs() < 0.02);
        assert!((status.mosfet_temp_c - 32.5).abs() < 0.2);
        assert!((status.motor_temp_c - 41.0).abs() < 0.2);
        assert_eq!(status.queries, 1);
        assert!(pkg.stop());
    }
}
"#
        }
        PackageTemplate::Worker => {
            r#"#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![forbid(unsafe_code)]

use core::time::Duration;
use vescpkg_rs::prelude::*;

const STATUS_COMMAND: u8 = 1;
const WORKER_PERIOD: Duration = Duration::from_millis(50);

#[derive(Debug, Clone, Copy, PartialEq, Eq, VescMessage)]
#[vesc_message(id = STATUS_COMMAND, endian = "le")]
struct WorkerStatus {
    ticks: u32,
}

struct WorkerState {
    ticks: u32,
}

struct Package;
struct LoopWorker;
struct WorkerAppData;

impl Worker for LoopWorker {
    type State = WorkerState;

    fn start(_context: &mut ThreadContext<Self::State>) -> Option<Self> {
        Some(Self)
    }

    fn step(&mut self, context: &mut ThreadContext<Self::State>) -> Option<Duration> {
        let _ = context.with_state_mut(|state| {
            state.ticks = state.ticks.saturating_add(1);
        });
        Some(WORKER_PERIOD)
    }
}

impl AppDataHandler for WorkerAppData {
    type State = WorkerState;

    fn handle(
        context: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        if packet.as_bytes() != [STATUS_COMMAND] {
            return;
        }
        let mut encoded = [0_u8; WorkerStatus::WIRE_LEN];
        let Some(len) = context.with_state(|state| {
            WorkerStatus { ticks: state.ticks }.encode(&mut encoded)
        }) else {
            return;
        };
        let _ = reply.write_prefix(&encoded, len);
    }
}

impl VescPackage for Package {
    type State = WorkerState;

    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        const STACK_BYTES: usize = 1_024;
        let mut started = start.install_runtime_state(WorkerState { ticks: 0 })?;
        started.spawn_threads([ThreadSpec::worker::<LoopWorker, STACK_BYTES>(
            vescpkg_rs::thread_name!("Package Worker"),
        )])?;
        started.register_app_data::<WorkerAppData>()?;
        Ok(started)
    }
}

vescpkg_rs::vesc_package!(Package, state = WorkerState, app_data = WorkerAppData);

#[cfg(test)]
mod tests {
    use super::{LoopWorker, Package, STATUS_COMMAND, WORKER_PERIOD, WorkerStatus};
    use vescpkg_rs::testing::FirmwareTest;

    #[test]
    fn worker_advances_state_and_reports_status() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<Package>().expect("start package");
        let mut worker = pkg.worker::<LoopWorker>().expect("spawned worker");

        assert_eq!(worker.step(), Some(WORKER_PERIOD));
        assert_eq!(worker.step(), Some(WORKER_PERIOD));

        let reply = pkg.dispatch_app_data(&[STATUS_COMMAND]).expect("dispatch");
        let status = WorkerStatus::decode(reply.as_bytes().expect("reply bytes"))
            .expect("decode status");
        assert_eq!(status.ticks, 2);
        assert!(pkg.stop());
    }
}
"#
        }
    }
}

fn validate_package_name(name: &str) -> Result<(), String> {
    if name.is_empty()
        || !name.as_bytes()[0].is_ascii_alphanumeric()
        || !name
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || byte == b'-' || byte == b'_')
    {
        return Err(format!(
            "invalid Cargo package name `{name}`; use ASCII letters, digits, `-`, or `_`"
        ));
    }
    Ok(())
}

fn validate_git_token(label: &str, value: &str) -> Result<(), String> {
    if value.is_empty()
        || value
            .chars()
            .any(|ch| ch.is_whitespace() || ch.is_control())
    {
        return Err(format!(
            "invalid {label} `{value}`; must be non-empty without whitespace or control characters"
        ));
    }
    Ok(())
}

fn validate_sdk_root(root: &Path) -> Result<(), String> {
    for relative in [
        "crates/vescpkg-rs/Cargo.toml",
        "crates/vescpkg-build-support/Cargo.toml",
    ] {
        if !root.join(relative).is_file() {
            return Err(format!(
                "SDK checkout `{}` is missing `{relative}`",
                root.display()
            ));
        }
    }
    Ok(())
}

fn find_sdk_root(start: &Path) -> Option<PathBuf> {
    start.ancestors().find_map(|ancestor| {
        (ancestor.join("crates/vescpkg-rs/Cargo.toml").is_file()
            && ancestor
                .join("crates/vescpkg-build-support/Cargo.toml")
                .is_file())
        .then(|| ancestor.to_path_buf())
    })
}

fn relative_path(from: &Path, to: &Path) -> Result<String, String> {
    let from_components = from.components().collect::<Vec<_>>();
    let to_components = to.components().collect::<Vec<_>>();
    let common = from_components
        .iter()
        .zip(&to_components)
        .take_while(|(left, right)| left == right)
        .count();
    if common == 0
        || is_prefix_component(from_components.first())
            != is_prefix_component(to_components.first())
    {
        return Err(
            "SDK checkout and package directory must be on a compatible filesystem root".to_owned(),
        );
    }
    let mut parts = vec!["..".to_owned(); from_components.len() - common];
    parts.extend(
        to_components[common..]
            .iter()
            .map(|component| component.as_os_str().to_string_lossy().into_owned()),
    );
    if parts.is_empty() {
        parts.push(".".to_owned());
    }
    Ok(parts.join("/"))
}

const fn is_prefix_component(component: Option<&Component<'_>>) -> bool {
    match component {
        Some(Component::Prefix(_)) => true,
        Some(
            Component::RootDir | Component::CurDir | Component::ParentDir | Component::Normal(_),
        )
        | None => false,
    }
}

fn display_name(name: &str) -> String {
    name.split(['-', '_'])
        .map(|part| {
            let mut chars = part.chars();
            chars.next().map_or_else(String::new, |first| {
                first.to_uppercase().chain(chars).collect()
            })
        })
        .collect::<Vec<_>>()
        .join(" ")
}

fn toml_escape(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    for ch in value.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{08}' => out.push_str("\\b"),
            '\u{0c}' => out.push_str("\\f"),
            ch if ch.is_control() => {
                use std::fmt::Write as _;
                let code = u32::from(ch);
                if code <= 0xFFFF {
                    let _ = write!(out, "\\u{code:04X}");
                } else {
                    let _ = write!(out, "\\U{code:08X}");
                }
            }
            ch => out.push(ch),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::{PackageTemplate, SdkSourceArgs, find_sdk_root, initialize};
    use std::path::{Path, PathBuf};

    fn sdk_root() -> PathBuf {
        find_sdk_root(Path::new(env!("CARGO_MANIFEST_DIR"))).expect("locate SDK checkout")
    }

    fn local_sdk(template: PackageTemplate) -> SdkSourceArgs {
        SdkSourceArgs {
            template,
            sdk_path: Some(sdk_root()),
            sdk_git: None,
            sdk_rev: None,
            sdk_branch: None,
            sdk_tag: None,
        }
    }

    #[test]
    fn new_creates_buildable_minimal_package_from_native_template() {
        let root = tempfile::tempdir().expect("temp root");
        let package = root.path().join("sample-package");

        initialize(
            "sample-package",
            &package,
            &local_sdk(PackageTemplate::Minimal),
            true,
        )
        .expect("initialize package");

        assert!(package.join(".cargo/config.toml").is_file());
        assert!(package.join("Cargo.toml").is_file());
        assert!(package.join("build.rs").is_file());
        assert!(package.join("src/main.rs").is_file());
        assert!(package.join("package/README.md").is_file());
        let manifest = std::fs::read_to_string(package.join("Cargo.toml")).expect("manifest");
        assert!(manifest.contains("audit-builtins = true"));
        assert!(manifest.contains("deny-panic = true"));
        assert!(manifest.contains("features = [\"macros\", \"panic-never\"]"));
        assert!(manifest.contains("features = [\"macros\", \"test-support\"]"));
        assert!(manifest.contains("[workspace]"));
        assert!(manifest.contains("path = \"../"));
        assert!(manifest.contains(
            "[profile.release]\npanic = \"abort\"\nlto = true\ncodegen-units = 1\nopt-level = \"z\""
        ));
        let entrypoint = std::fs::read_to_string(package.join("src/main.rs")).expect("entrypoint");
        assert!(entrypoint.contains("#![forbid(unsafe_code)]"));
        assert!(entrypoint.contains("vescpkg_rs::vesc_package!(Package, app_data = EchoAppData);"));
        assert!(entrypoint.contains("FirmwareTest::new()"));
    }

    #[test]
    fn new_supports_monitor_worker_and_pinned_git_sdk_templates() {
        let root = tempfile::tempdir().expect("temp root");
        let monitor_dir = root.path().join("battery-monitor");
        initialize(
            "battery-monitor",
            &monitor_dir,
            &SdkSourceArgs {
                template: PackageTemplate::Monitor,
                sdk_path: None,
                sdk_git: Some("https://example.invalid/vesc-rust-poc.git".to_owned()),
                sdk_rev: Some("0123456789abcdef".to_owned()),
                sdk_branch: None,
                sdk_tag: None,
            },
            true,
        )
        .expect("initialize git monitor");
        let manifest = std::fs::read_to_string(monitor_dir.join("Cargo.toml")).expect("manifest");
        assert!(manifest.contains(
            "git = \"https://example.invalid/vesc-rust-poc.git\", rev = \"0123456789abcdef\""
        ));
        let monitor_main =
            std::fs::read_to_string(monitor_dir.join("src/main.rs")).expect("monitor main");
        assert!(monitor_main.contains("struct MonitorStatus"));
        assert!(monitor_main.contains("VescMessage"));

        let worker_dir = root.path().join("periodic-worker");
        initialize(
            "periodic-worker",
            &worker_dir,
            &local_sdk(PackageTemplate::Worker),
            true,
        )
        .expect("initialize worker");
        let worker_main =
            std::fs::read_to_string(worker_dir.join("src/main.rs")).expect("worker main");
        assert!(worker_main.contains("impl Worker for LoopWorker"));
        assert!(worker_main.contains("ThreadSpec::worker"));
    }

    #[test]
    fn init_adds_scaffold_to_existing_directory_without_overwriting_files() {
        let root = tempfile::tempdir().expect("temp root");
        std::fs::write(root.path().join("keep.txt"), "preserve").expect("sentinel");

        initialize(
            "sample-package",
            root.path(),
            &local_sdk(PackageTemplate::Minimal),
            false,
        )
        .expect("initialize package");

        assert!(root.path().join("Cargo.toml").is_file());
        assert_eq!(
            std::fs::read_to_string(root.path().join("keep.txt")).expect("sentinel"),
            "preserve"
        );
    }

    #[test]
    fn init_refuses_to_overwrite_a_manifest() {
        let root = tempfile::tempdir().expect("temp root");
        std::fs::write(root.path().join("Cargo.toml"), "keep manifest").expect("manifest");

        let error = initialize(
            "sample-package",
            root.path(),
            &local_sdk(PackageTemplate::Minimal),
            false,
        )
        .expect_err("existing manifest must be rejected");

        assert!(error.contains("refusing to overwrite"));
        assert_eq!(
            std::fs::read_to_string(root.path().join("Cargo.toml")).expect("manifest"),
            "keep manifest"
        );
    }

    #[test]
    fn package_name_validation_rejects_paths_and_leading_punctuation() {
        for name in ["../escape", "-leading", "bad name"] {
            let root = tempfile::tempdir().expect("temp root");
            assert!(
                initialize(
                    name,
                    &root.path().join("package"),
                    &local_sdk(PackageTemplate::Minimal),
                    true,
                )
                .is_err()
            );
        }
    }
}
