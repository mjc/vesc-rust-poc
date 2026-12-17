use std::num::NonZeroU16;
use std::path::PathBuf;
use std::process::ExitCode;

use clap::{Args, Parser, Subcommand, ValueEnum};
use vescpkg_client::DeviceArgs;
#[cfg(test)]
use vescpkg_client::{BleSelector, DeviceTarget};

use crate::package_format::PackageCompression;

mod discovery;
mod doctor;
mod extensions;
mod init;
mod packages;
mod probes;
mod profiles;
mod qml;

#[cfg(test)]
mod tests;

#[derive(Debug, Parser)]
#[command(
    name = "cargo-vescpkg",
    bin_name = "cargo vescpkg",
    about = "Build, install, and probe Rust VESC packages; run installed companions or select workspace companions with --local <namespace>",
    arg_required_else_help = true
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum Command {
    /// List external companions available on PATH without running them.
    Extensions(ExtensionsArgs),
    /// Check host Rust, ARM toolchain, and companion readiness without touching hardware.
    Doctor(doctor::DoctorArgs),
    /// Discover nearby VESC BLE and USB serial devices.
    Scan(discovery::ScanArgs),
    /// Compile, audit, assemble, and validate a package artifact.
    Check(BuildArgs),
    Build(BuildArgs),
    #[command(name = "elf-audit", visible_alias = "audit")]
    ElfAudit(ElfAuditArgs),
    #[command(name = "size-report", visible_alias = "size")]
    SizeReport(SizeReportArgs),
    /// Rebuild a Cargo package after its inputs change.
    Watch(WatchArgs),
    /// Validate and summarize a `.vescpkg` archive without connecting to a device.
    Inspect(InspectArgs),
    /// Create a new Rust VESC package from a built-in native template (`minimal`, `monitor`, or `worker`).
    New(init::NewArgs),
    /// Initialize a Rust VESC package scaffold in an existing directory without overwriting files.
    Init(init::InitArgs),
    #[command(name = "package-pack")]
    PackagePack(PackagePackArgs),
    AudioBeep(DeviceArgs),
    #[command(name = "loopback")]
    Probe(DeviceArgs),
    CustomAppData(CustomAppDataArgs),
    CustomConfig(CustomConfigArgs),
    FirmwareValues(DeviceArgs),
    /// Stream read-only firmware IMU and wheel observations to a new CSV.
    MotionLog {
        #[command(flatten)]
        device: DeviceArgs,
        #[arg(long)]
        output: PathBuf,
        #[arg(long, default_value = "100")]
        samples: NonZeroU16,
    },
    FirmwareImu(FirmwareImuArgs),
    LispStats(DeviceArgs),
    #[command(name = "qml-read")]
    QmlRead(QmlReadArgs),
    #[command(name = "control-loop")]
    ControlLoopProbe(DeviceArgs),
    #[command(name = "control-loop-deploy")]
    ControlLoopDeploy(DeployArgs),
    Device(DeviceCliArgs),
    PackageInstall(PackageInstallArgs),
    /// Explicitly start or stop the installed LispBM package.
    Run(PackageRunArgs),
    ErasePackage(PackageEraseArgs),
    Deploy(DeployArgs),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum LispRunAction {
    Start,
    Stop,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct PackageRunArgs {
    /// Start or stop the installed package.
    action: LispRunAction,
    #[command(flatten)]
    device: DeviceArgs,
    #[arg(long)]
    plain_progress: bool,
}

#[derive(Debug, Clone, PartialEq, Args)]
struct DeviceCliArgs {
    #[command(subcommand)]
    command: DeviceCommand,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum DeviceCommand {
    Config(DeviceConfigArgs),
    Firmware(DeviceFirmwareArgs),
    Message(DeviceMessageArgs),
    /// Stream read-only firmware setup values as a table, JSONL, or CSV.
    Monitor(DeviceMonitorArgs),
    /// Manage saved user-owned VESC device profiles (add, rename, remove, list, show, resolve).
    Profile(profiles::DeviceProfileArgs),
    Qml(DeviceQmlArgs),
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ValueEnum)]
enum DeviceMonitorFormat {
    #[default]
    Table,
    Jsonl,
    Csv,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct DeviceMonitorArgs {
    #[command(flatten)]
    device: DeviceArgs,
    /// Output format (`table`, `jsonl`, or `csv`).
    #[arg(long, value_enum, default_value_t = DeviceMonitorFormat::Table)]
    format: DeviceMonitorFormat,
    /// Polling interval in milliseconds (50–60000).
    #[arg(long, default_value_t = 250, value_parser = clap::value_parser!(u16).range(50..=60000))]
    interval_ms: u16,
    /// Optional finite number of samples to record before exiting.
    #[arg(long)]
    samples: Option<NonZeroU16>,
    /// Write samples to a new file instead of stdout.
    #[arg(short = 'o', long)]
    output: Option<PathBuf>,
}

#[derive(Debug, Clone, PartialEq, Args)]
struct DeviceFirmwareArgs {
    #[command(subcommand)]
    command: DeviceFirmwareCommand,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum DeviceFirmwareCommand {
    /// Read hardware name, firmware version, and the reported controller UUID.
    Identity(DeviceArgs),
    /// Read odometer and uptime from firmware setup values.
    Values(DeviceArgs),
    /// Read LispBM runtime statistics.
    LispStats(DeviceArgs),
}

#[derive(Debug, Clone, PartialEq, Args)]
struct DeviceConfigArgs {
    #[command(subcommand)]
    command: DeviceConfigCommand,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum DeviceConfigCommand {
    Imu(FirmwareImuArgs),
    Custom(DeviceCustomConfigArgs),
}

#[derive(Debug, Clone, PartialEq, Args)]
struct DeviceCustomConfigArgs {
    #[command(subcommand)]
    command: DeviceCustomConfigCommand,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum DeviceCustomConfigCommand {
    /// Read raw bytes from an indexed firmware custom configuration.
    Read(CustomConfigArgs),
}

#[derive(Debug, Clone, PartialEq, Args)]
struct DeviceMessageArgs {
    #[command(subcommand)]
    command: DeviceMessageCommand,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum DeviceMessageCommand {
    /// Send package-defined payload bytes to the installed package app-data handler.
    AppData(CustomAppDataArgs),
    /// Send one raw VESC command and wait for a matching reply; command effects are firmware-defined.
    Raw(RawMessageArgs),
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct RawMessageArgs {
    /// Raw VESC command byte.
    #[arg(long)]
    command: u8,
    /// Raw command payload bytes as decimal values, comma separated (maximum 511 bytes).
    #[arg(long, value_delimiter = ',', num_args = 1.., value_parser = clap::value_parser!(u8))]
    payload: Vec<u8>,
    /// Expected reply command byte; defaults to --command.
    #[arg(long)]
    reply_command: Option<u8>,
    /// Reply wait timeout in milliseconds (1–60000). Requests are never retried.
    #[arg(long, default_value_t = 2000, value_parser = clap::value_parser!(u16).range(1..=60000))]
    timeout_ms: u16,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Args)]
struct DeviceQmlArgs {
    #[command(subcommand)]
    command: DeviceQmlCommand,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum DeviceQmlCommand {
    Read(QmlReadArgs),
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct WatchArgs {
    #[command(flatten)]
    build: BuildArgs,
    #[command(flatten)]
    device: DeviceArgs,
    /// Install each successfully rebuilt package on the selected VESC.
    #[arg(long)]
    auto_install: bool,
    #[arg(long, default_value = "500")]
    /// Poll interval used while watching package inputs, in milliseconds.
    poll_interval_ms: NonZeroU16,
    #[arg(long)]
    skip_qml: bool,
    #[arg(long)]
    plain_progress: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct ExtensionsArgs {
    /// Emit a JSON inventory.
    #[arg(long)]
    json: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
#[group(skip)]
struct BuildArgs {
    #[arg(short = 'p', long)]
    package: String,
    #[arg(long)]
    manifest_path: Option<PathBuf>,
    #[arg(long, default_value = "thumbv7em-none-eabihf")]
    target: String,
    #[arg(long, default_value = "release")]
    profile: String,
    #[arg(long)]
    features: Option<String>,
    /// Compression strategy for `.vescpkg` and QML `qCompress` payloads.
    #[arg(long, value_enum, default_value_t = PackageCompression::Zopfli)]
    compression: PackageCompression,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct CustomAppDataArgs {
    /// Bytes passed to the installed package; their meaning is package-defined.
    #[arg(value_delimiter = ',', num_args = 1..)]
    payload: Vec<u8>,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct CustomConfigArgs {
    /// Custom configuration index to read.
    #[arg(long, default_value_t = 0)]
    index: u8,
    /// Atomically replace this file with the exact response bytes; existing files are overwritten.
    #[arg(short, long)]
    output: Option<PathBuf>,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Args)]
struct FirmwareImuArgs {
    #[arg(long, num_args = 3, value_names = ["KP", "KI", "DECAY"])]
    set_live: Option<Vec<f32>>,
    #[arg(long, requires = "set_live")]
    store: bool,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct ElfAuditArgs {
    #[arg(short = 'p', long, default_value = "vesc-example-float-out-boy")]
    package: String,
    #[arg(long)]
    manifest_path: Option<PathBuf>,
    #[arg(long)]
    elf: Option<PathBuf>,
    #[arg(long, default_value = "thumbv7em-none-eabihf")]
    target: String,
    #[arg(long, default_value = "release")]
    profile: String,
    #[arg(long)]
    features: Option<String>,
    #[arg(long)]
    no_builtins: bool,
    #[arg(long)]
    deny_panic: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct SizeReportArgs {
    #[arg(short = 'p', long, default_value = "vesc-example-float-out-boy")]
    package: String,
    #[arg(long, conflicts_with_all = ["elf", "vescpkg"])]
    manifest_path: Option<PathBuf>,
    #[arg(long, default_value = "thumbv7em-none-eabihf")]
    target: String,
    #[arg(long, default_value = "release")]
    profile: String,
    #[arg(long, conflicts_with_all = ["elf", "vescpkg"])]
    features: Option<String>,
    /// Build the package before collecting size metrics.
    #[arg(long, conflicts_with_all = ["elf", "vescpkg"])]
    build: bool,
    /// Inspect an explicit ARM ELF32 file directly instead of resolving via Cargo metadata.
    #[arg(long)]
    elf: Option<PathBuf>,
    /// Inspect an explicit `.vescpkg` file directly instead of resolving via Cargo metadata.
    #[arg(long)]
    vescpkg: Option<PathBuf>,
    /// Compare against a supplied upstream `.vescpkg` archive without rebuilding upstream.
    #[arg(long, value_name = "PATH")]
    compare: Option<PathBuf>,
    /// Number of largest loaded symbols to display.
    #[arg(long, default_value = "20")]
    top: usize,
    /// Emit machine-readable JSON instead of text tables.
    #[arg(long)]
    json: bool,
    /// Compression strategy for `--build` archives and QML `qCompress` measurement.
    #[arg(long, value_enum, default_value_t = PackageCompression::Zopfli)]
    compression: PackageCompression,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct InspectArgs {
    /// Package archive to inspect.
    package: PathBuf,
    /// Emit machine-readable JSON instead of human-readable text.
    #[arg(long)]
    json: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum ExplicitArtifacts {
    Elf(PathBuf),
    Vescpkg(PathBuf),
    ElfAndVescpkg { elf: PathBuf, vescpkg: PathBuf },
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum SizeReportInput {
    PackageBuild {
        package: String,
        manifest_path: Option<PathBuf>,
        target: String,
        profile: String,
        features: Option<String>,
        build: bool,
    },
    Explicit {
        package: String,
        artifacts: ExplicitArtifacts,
    },
}

impl SizeReportArgs {
    pub(super) fn try_into_input(self) -> Result<SizeReportInput, String> {
        let Self {
            package,
            manifest_path,
            target,
            profile,
            features,
            build,
            elf,
            vescpkg,
            ..
        } = self;
        let has_build_options = build || manifest_path.is_some() || features.is_some();
        match (elf, vescpkg) {
            (None, None) => Ok(SizeReportInput::PackageBuild {
                package,
                manifest_path,
                target,
                profile,
                features,
                build,
            }),
            (Some(_), _) | (_, Some(_)) if has_build_options => Err(
                "--elf/--vescpkg cannot be combined with --build, --manifest-path, or --features"
                    .to_owned(),
            ),
            (Some(path), None) => Ok(SizeReportInput::Explicit {
                package,
                artifacts: ExplicitArtifacts::Elf(path),
            }),
            (None, Some(path)) => Ok(SizeReportInput::Explicit {
                package,
                artifacts: ExplicitArtifacts::Vescpkg(path),
            }),
            (Some(elf), Some(vescpkg)) => Ok(SizeReportInput::Explicit {
                package,
                artifacts: ExplicitArtifacts::ElfAndVescpkg { elf, vescpkg },
            }),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct PackagePackArgs {
    descriptor_path: PathBuf,
    #[arg(short = 'o', long)]
    output: Option<PathBuf>,
    #[arg(long)]
    reduce_lisp: bool,
    /// Compression strategy for the `.vescpkg` `qCompress` archive stream.
    #[arg(long, value_enum, default_value_t = PackageCompression::Zopfli)]
    compression: PackageCompression,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct PackageInstallArgs {
    package_path: PathBuf,
    #[command(flatten)]
    device: DeviceArgs,
    #[arg(long)]
    skip_qml: bool,
    /// Compression strategy for the QML App UI `qCompress` upload payload.
    #[arg(long, value_enum, default_value_t = PackageCompression::Zopfli)]
    compression: PackageCompression,
    #[arg(long)]
    plain_progress: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct DeployArgs {
    #[command(flatten)]
    build: BuildArgs,
    #[command(flatten)]
    device: DeviceArgs,
    #[arg(long)]
    skip_qml: bool,
    #[arg(long)]
    plain_progress: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct QmlReadArgs {
    #[arg(long)]
    vescpkg: Option<PathBuf>,
    #[arg(short = 'o', long)]
    output: Option<PathBuf>,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct PackageEraseArgs {
    #[command(flatten)]
    device: DeviceArgs,
    #[arg(long)]
    no_preflight: bool,
    #[arg(long)]
    plain_progress: bool,
}

/// Run a parsed CLI invocation and return the process exit code.
pub fn run_args<I, S>(args: I) -> ExitCode
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    run_os_args(
        args.into_iter()
            .map(|arg| std::ffi::OsString::from(arg.as_ref())),
    )
}

/// Run CLI arguments without requiring them to be valid UTF-8.
pub fn run_os_args<I>(args: I) -> ExitCode
where
    I: IntoIterator<Item = std::ffi::OsString>,
{
    let args = normalize_args(args);
    if args.get(1).is_some_and(|arg| arg == "--local") {
        if args.len() < 3 {
            eprintln!("cargo vescpkg: usage: cargo vescpkg --local <namespace> <args...>");
            return ExitCode::FAILURE;
        }
        return extensions::run_local(&args[2], &args[3..]);
    }
    match Cli::try_parse_from(args.iter()) {
        Ok(cli) => run_command(cli.command),
        Err(error) if error.kind() == clap::error::ErrorKind::InvalidSubcommand => {
            let Some(name) = legacy_dispatch_name(&args) else {
                return print_clap_error(error);
            };
            let forwarded_args = args
                .iter()
                .skip_while(|arg| arg != &name)
                .skip(1)
                .cloned()
                .collect::<Vec<_>>();
            extensions::run_legacy(name, &forwarded_args)
        }
        Err(error) => print_clap_error(error),
    }
}

fn run_command(command: Command) -> ExitCode {
    match command {
        Command::Extensions(args) => extensions::run_discovery(args.json),
        Command::Doctor(args) => doctor::run_doctor(args),
        Command::Scan(args) => discovery::run_scan(args),
        Command::Check(args) => packages::run_check(args),
        Command::Build(args) => packages::run_build(args),
        Command::ElfAudit(args) => packages::run_elf_audit(&args),
        Command::SizeReport(args) => packages::run_size_report(args),
        Command::Watch(args) => packages::run_watch(args),
        Command::Inspect(args) => packages::run_inspect(args),
        Command::New(args) => init::run_new(args),
        Command::Init(args) => init::run_init(args),
        Command::PackagePack(command) => packages::run_package_pack(&command),
        Command::AudioBeep(command) => probes::run_audio_beep(command),
        Command::Probe(command) => probes::run_probe(command),
        Command::CustomAppData(command) => probes::run_custom_app_data(command),
        Command::CustomConfig(command) => probes::run_custom_config(command),
        Command::FirmwareValues(command) => probes::run_firmware_values(command),
        Command::MotionLog {
            device,
            output,
            samples,
        } => match device.try_into_loopback_target() {
            Err(error) => {
                eprintln!("Motion capture failed: {error}");
                ExitCode::FAILURE
            }
            Ok(target) => match crate::package_transport::motion::log(target, &output, samples) {
                Ok(()) => {
                    println!("Recorded {samples} motion samples in {}", output.display());
                    ExitCode::SUCCESS
                }
                Err(error) => {
                    eprintln!("Motion capture failed: {error}");
                    ExitCode::FAILURE
                }
            },
        },
        Command::FirmwareImu(command) => probes::run_firmware_imu(command),
        Command::LispStats(command) => probes::run_lisp_stats(command),
        Command::QmlRead(command) => qml::run_qml_read(&command),
        Command::ControlLoopProbe(command) => probes::run_control_loop_probe(command),
        Command::ControlLoopDeploy(command) => packages::run_control_loop_deploy(command),
        Command::Device(command) => match command.command {
            DeviceCommand::Config(config) => match config.command {
                DeviceConfigCommand::Imu(args) => probes::run_firmware_imu(args),
                DeviceConfigCommand::Custom(config) => match config.command {
                    DeviceCustomConfigCommand::Read(args) => probes::run_custom_config(args),
                },
            },
            DeviceCommand::Firmware(firmware) => match firmware.command {
                DeviceFirmwareCommand::Identity(args) => probes::run_firmware_identity(args),
                DeviceFirmwareCommand::Values(args) => probes::run_firmware_values(args),
                DeviceFirmwareCommand::LispStats(args) => probes::run_lisp_stats(args),
            },
            DeviceCommand::Message(message) => match message.command {
                DeviceMessageCommand::AppData(args) => probes::run_custom_app_data(args),
                DeviceMessageCommand::Raw(args) => probes::run_raw_message(args),
            },
            DeviceCommand::Monitor(args) => match args.device.try_into_loopback_target() {
                Err(error) => {
                    eprintln!("Device monitor failed: {error}");
                    ExitCode::FAILURE
                }
                Ok(target) => {
                    let format = match args.format {
                        DeviceMonitorFormat::Table => {
                            crate::package_transport::motion::MonitorFormat::Table
                        }
                        DeviceMonitorFormat::Jsonl => {
                            crate::package_transport::motion::MonitorFormat::Jsonl
                        }
                        DeviceMonitorFormat::Csv => {
                            crate::package_transport::motion::MonitorFormat::Csv
                        }
                    };
                    let options = crate::package_transport::motion::MonitorOptions {
                        format,
                        interval: std::time::Duration::from_millis(u64::from(args.interval_ms)),
                        samples: args.samples,
                        output: args.output.clone(),
                    };
                    match crate::package_transport::motion::monitor(target, &options) {
                        Ok(count) => {
                            if let Some(path) = &args.output {
                                eprintln!("Recorded {count} monitor samples in {}", path.display());
                            }
                            ExitCode::SUCCESS
                        }
                        Err(error) => {
                            eprintln!("Device monitor failed: {error}");
                            ExitCode::FAILURE
                        }
                    }
                }
            },
            DeviceCommand::Profile(args) => profiles::run_device_profile(args),
            DeviceCommand::Qml(qml) => match qml.command {
                DeviceQmlCommand::Read(args) => qml::run_qml_read(&args),
            },
        },
        Command::Deploy(command) => packages::run_deploy(command),
        Command::PackageInstall(command) => packages::run_package_install(command),
        Command::Run(command) => packages::run_package_run(command),
        Command::ErasePackage(command) => packages::run_package_erase(command),
    }
}

fn print_clap_error(error: clap::Error) -> ExitCode {
    let exit_code = u8::try_from(error.exit_code()).unwrap_or(2);
    let _ = error.print();
    ExitCode::from(exit_code)
}

fn normalize_args<I>(args: I) -> Vec<std::ffi::OsString>
where
    I: IntoIterator<Item = std::ffi::OsString>,
{
    let mut args = args.into_iter().collect::<Vec<_>>();
    if args.get(1).is_some_and(|arg| arg == "vescpkg") {
        args.remove(1);
    }
    args
}

#[cfg(test)]
fn parse_args<I, S>(args: I) -> Result<Command, clap::Error>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let args = normalize_args(
        args.into_iter()
            .map(|arg| std::ffi::OsString::from(arg.as_ref())),
    );
    Cli::try_parse_from(args).map(|cli| cli.command)
}

fn first_subcommand_token(args: &[std::ffi::OsString]) -> Option<&std::ffi::OsStr> {
    args.iter()
        .skip(1)
        .find(|arg| !arg.to_string_lossy().starts_with('-'))
        .map(std::ffi::OsString::as_os_str)
}

fn legacy_dispatch_name(args: &[std::ffi::OsString]) -> Option<&std::ffi::OsStr> {
    let name = first_subcommand_token(args)?;
    let mut command = <Cli as clap::CommandFactory>::command();
    command.build();
    command
        .find_subcommand(name.to_str()?)
        .is_none()
        .then_some(name)
}
