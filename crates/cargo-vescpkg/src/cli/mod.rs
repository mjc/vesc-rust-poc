use std::num::{NonZeroU8, NonZeroU16};
use std::path::PathBuf;
use std::process::ExitCode;

use clap::{Args, Parser, Subcommand, ValueEnum};

use crate::package_format::PackageCompression;

mod check;
mod contract;
mod doctor;
mod fob;
mod init;
mod inspect;
mod packages;
mod preview;
mod probes;
mod qml;
mod setup;
mod simulate;

#[cfg(test)]
mod tests;

#[derive(Debug, Parser)]
#[command(
    name = "cargo-vescpkg",
    bin_name = "cargo vescpkg",
    version = cli_version(),
    about = "Build, install, and probe Rust VESC packages",
    arg_required_else_help = true
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum Command {
    /// Check the local Rust and ARM tools needed to build VESC packages.
    Doctor,
    /// Check build tools and optionally install the Rust target.
    Setup(SetupArgs),
    /// Compile, audit, and pack a Rust crate for STM32.
    Build(BuildArgs),
    /// Run host tests and audit the ARM ELF without packaging it.
    Check(CheckArgs),
    /// Create a standalone Rust VESC package in a new or empty directory.
    Init(InitArgs),
    /// Run a deterministic host simulation of the current app.
    Simulate(SimulateArgs),
    /// Generate a settings UI and desktop HTML preview for an opted-in package.
    Preview(PreviewArgs),
    /// Inspect a built `.vescpkg` archive's metadata, native payload, QML UI, and embedded config summary.
    Inspect(InspectArgs),
    /// Show the non-loadable package contract embedded in an ARM ELF.
    Contract(ContractArgs),
    /// Update generated Git SDK pins in the current Cargo manifest.
    Upgrade(UpgradeArgs),
    #[command(name = "elf-audit")]
    ElfAudit(ElfAuditArgs),
    #[command(name = "size-report")]
    SizeReport(SizeReportArgs),
    #[command(name = "package-pack")]
    PackagePack(PackagePackArgs),
    AudioBeep(DeviceArgs),
    #[command(name = "loopback")]
    Probe(DeviceArgs),
    CustomAppData(CustomAppDataArgs),
    CustomConfig(DeviceArgs),
    FirmwareValues(DeviceArgs),
    FirmwareImu(FirmwareImuArgs),
    FobLog(FobLogArgs),
    #[command(name = "fob-trail-config")]
    FobTrailConfig(FobTrailConfigArgs),
    #[command(name = "fob-trail-log")]
    FobTrailLog(FobTrailLogArgs),
    #[command(name = "fob-trail-dump")]
    FobTrailDump(FobTrailDumpArgs),
    #[command(name = "fob-contact-log")]
    FobContactLog(FobContactLogArgs),
    #[command(name = "fob-contact-dump")]
    FobContactDump(FobContactDumpArgs),
    LispStats(DeviceArgs),
    #[command(name = "qml-read")]
    QmlRead(QmlReadArgs),
    #[command(name = "control-loop")]
    ControlLoopProbe(DeviceArgs),
    #[command(name = "control-loop-deploy")]
    ControlLoopDeploy(DeployArgs),
    PackageInstall(PackageInstallArgs),
    ErasePackage(PackageEraseArgs),
    Deploy(DeployArgs),
}

fn cli_version() -> &'static str {
    static VERSION: std::sync::LazyLock<String> = std::sync::LazyLock::new(|| {
        format!("{} (SDK {})", env!("CARGO_PKG_VERSION"), init::SDK_REV)
    });
    VERSION.as_str()
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
#[group(skip)]
struct BuildArgs {
    /// Package to build. Required by deploy commands; `build` infers a sole package.
    #[arg(short = 'p', long)]
    package: Option<String>,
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
struct ContractArgs {
    #[command(subcommand)]
    command: ContractSubcommand,
}

#[derive(Debug, Clone, PartialEq, Eq, Subcommand)]
enum ContractSubcommand {
    Show {
        elf: PathBuf,
        #[arg(long)]
        json: bool,
    },
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
#[group(skip)]
struct CheckArgs {
    /// Package to check. The sole package is selected automatically.
    #[arg(short = 'p', long)]
    package: Option<String>,
    /// Cargo manifest for the package or workspace.
    #[arg(long)]
    manifest_path: Option<PathBuf>,
    #[arg(long, default_value = "thumbv7em-none-eabihf")]
    target: String,
    #[arg(long, default_value = "release")]
    profile: String,
    /// Comma-separated Cargo features.
    #[arg(long)]
    features: Option<String>,
    /// Skip host cargo test and run only the ARM build and ELF audit.
    #[arg(long)]
    skip_host_tests: bool,
    /// Print ELF flash/RAM section sizes and top symbols after the audit.
    #[arg(long)]
    size: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum InitTemplate {
    /// Reply to messages with a single function.
    Starter,
    /// Simulate a periodic motor speed monitor.
    Monitor,
    /// Demonstrate typed readings, settings preview, outputs, and messages.
    Dashboard,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct InitArgs {
    /// Directory to initialize.
    #[arg(default_value = ".")]
    path: PathBuf,
    /// Override the package name inferred from the directory.
    #[arg(long)]
    name: Option<String>,
    /// Use a local vesc-rust-poc checkout instead of the pinned Git revision.
    #[arg(long, value_name = "PATH")]
    sdk_path: Option<PathBuf>,
    /// Starter project to generate.
    #[arg(long, value_enum, default_value = "starter")]
    template: InitTemplate,
    /// List available project templates without creating files.
    #[arg(long)]
    list_templates: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Args)]
struct SetupArgs {
    /// Install the required Rust target with rustup when it is missing.
    #[arg(long)]
    install_rust_target: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
#[group(skip)]
struct SimulateArgs {
    /// Cargo manifest for the app to run (defaults to ./Cargo.toml).
    #[arg(long)]
    manifest_path: Option<PathBuf>,
    /// Select one package from a workspace.
    #[arg(short = 'p', long)]
    package: Option<String>,
    /// Built-in ride scenario to simulate.
    #[arg(long, conflicts_with = "replay")]
    scenario: Option<String>,
    /// CSV ride file with `timestamp_ms,erpm,input_voltage,pitch_radians` columns.
    #[arg(long, value_name = "CSV", conflicts_with = "scenario")]
    replay: Option<PathBuf>,
    /// Run the same samples against another package's Cargo.toml.
    #[arg(long, value_name = "CARGO_TOML")]
    compare: Option<PathBuf>,
    /// Override a derived `VescConfig` field for this simulation run (repeatable).
    #[arg(long = "set", value_name = "KEY=VALUE")]
    set: Vec<String>,
    /// Override a derived `VescConfig` field on the comparison baseline run (repeatable); compares against the current manifest when `--compare` is omitted.
    #[arg(long = "compare-set", value_name = "KEY=VALUE")]
    compare_set: Vec<String>,
    /// Write a standalone HTML report.
    #[arg(long, value_name = "HTML")]
    html: Option<PathBuf>,
    /// List built-in simulation scenarios without running the app.
    #[arg(long)]
    list_scenarios: bool,
    /// Sample count for a generated scenario.
    #[arg(long, default_value_t = 100, conflicts_with = "replay")]
    samples: usize,
    /// Sample spacing in milliseconds for a generated scenario.
    #[arg(long, default_value_t = 100, conflicts_with = "replay")]
    interval_ms: u64,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct UpgradeArgs {
    /// Explicitly select a 40-character SDK Git revision.
    #[arg(long)]
    revision: Option<String>,
    /// Cargo manifest to update (defaults to ./Cargo.toml).
    #[arg(long)]
    manifest_path: Option<PathBuf>,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct PreviewArgs {
    /// Cargo manifest for the opted-in package.
    #[arg(long, default_value = "Cargo.toml")]
    manifest_path: PathBuf,
    /// Select a package from a workspace.
    #[arg(short = 'p', long)]
    package: Option<String>,
    /// Write standalone QML; choose `package/ui.qml` to include it in the next build.
    #[arg(long, default_value = "settings-preview.qml")]
    qml_output: PathBuf,
    /// Write an interactive desktop HTML preview.
    #[arg(long, default_value = "settings-preview.html")]
    html_output: PathBuf,
    /// Also generate the package's QML JavaScript message codec bundle.
    #[arg(long, value_name = "JS")]
    messages_output: Option<PathBuf>,
    /// Overwrite existing QML and HTML output files.
    #[arg(short = 'f', long)]
    overwrite: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct InspectArgs {
    /// `.vescpkg` archive to inspect.
    path: PathBuf,
    /// Print a machine-readable JSON object.
    #[arg(long)]
    json: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct DeviceArgs {
    #[arg(long = "device", conflicts_with_all = ["port", "usb"])]
    device_name: Option<String>,
    #[arg(long, conflicts_with_all = ["port", "usb"])]
    address: Option<String>,
    #[arg(long, value_name = "PATH", conflicts_with_all = ["device_name", "address", "usb"])]
    port: Option<String>,
    #[arg(long, conflicts_with_all = ["device_name", "address", "port"])]
    usb: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct CustomAppDataArgs {
    #[arg(value_delimiter = ',', num_args = 1..)]
    payload: Vec<u8>,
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
struct FobLogArgs {
    output: Option<PathBuf>,
    #[arg(long, default_value = "100")]
    samples: NonZeroU16,
    #[arg(long, default_value = "100")]
    interval_ms: NonZeroU16,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct FobTrailLogArgs {
    output: PathBuf,
    #[arg(long, default_value = "200")]
    samples: NonZeroU16,
    #[arg(long, default_value = "20")]
    interval_ms: NonZeroU16,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct FobTrailDumpArgs {
    #[arg(default_value = "trail-dump.csv")]
    output: PathBuf,
    /// Select the `TrailTuning` CCM RAM profile without downloading samples yet.
    #[arg(long)]
    arm: bool,
    /// Override recorder subsample decimation (`1` = full 620 Hz).
    #[arg(long, requires = "arm")]
    decimation: Option<NonZeroU8>,
    /// Start recording immediately after arming.
    #[arg(long, requires = "arm")]
    start: bool,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct FobContactLogArgs {
    /// CSV output path for polled command `48` frames (`trail-contact-log.csv` by default).
    #[arg(default_value = "trail-contact-log.csv")]
    output: PathBuf,
    #[arg(long, default_value = "200")]
    samples: NonZeroU16,
    #[arg(long, default_value = "100")]
    interval_ms: NonZeroU16,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct FobContactDumpArgs {
    /// Output `.ccm` capture path (`33 B` header + `54 B * N` frames for `cargo xtask fob-contact-replay`).
    #[arg(default_value = "contact-dump.ccm")]
    output: PathBuf,
    /// Select the `TrailContactInput` (`Profile 2`) 500 Hz wrapping-ring recorder without downloading.
    #[arg(long, conflicts_with_all = ["stop", "csv"])]
    arm: bool,
    /// Stop active recording on-device before downloading the retained 2.350 s ring buffer.
    #[arg(long, conflicts_with = "arm")]
    stop: bool,
    /// Comma-separated `ContactFlags` names (or hex/decimal mask) triggering auto-stop holdoff.
    #[arg(long, requires = "arm")]
    trigger_flags: Option<String>,
    /// Post-trigger holdoff delay in milliseconds (`0..=65535`) before freezing the ring.
    #[arg(long, requires = "arm", default_value = "500")]
    trigger_holdoff_ms: u16,
    /// Start recording immediately after arming `Profile 2`.
    #[arg(long, requires = "arm")]
    start: bool,
    /// Also write decoded 54-byte contact input rows to a CSV file after writing `.ccm`.
    #[arg(long)]
    csv: Option<PathBuf>,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum CliTrailPreset {
    Balanced,
    Snowboard,
    Skateboard,
    Longboard,
    Trail,
}

impl From<CliTrailPreset> for float_out_boy_protocol::trail_presets::TrailRidePreset {
    fn from(preset: CliTrailPreset) -> Self {
        match preset {
            CliTrailPreset::Balanced => Self::Balanced,
            CliTrailPreset::Snowboard => Self::Snowboard,
            CliTrailPreset::Skateboard => Self::Skateboard,
            CliTrailPreset::Longboard => Self::Longboard,
            CliTrailPreset::Trail => Self::Trail,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Args)]
struct FobTrailConfigArgs {
    /// Apply a board-sport ride preset before individual flag overrides.
    #[arg(long, value_enum)]
    preset: Option<CliTrailPreset>,
    // Accept the old spelling without turning a read into an EEPROM write.
    #[arg(long, hide = true, value_parser = ["trail-feel"])]
    mode: Option<String>,
    #[arg(long)]
    gains_enable: Option<bool>,
    #[arg(long)]
    unloaded_spinup_cap: Option<bool>,
    #[arg(long)]
    airborne_iq_cap: Option<bool>,
    #[arg(long)]
    early_hv_pushback: Option<bool>,
    #[arg(long)]
    aided_ahrs: Option<bool>,
    #[arg(long)]
    aided_ahrs_strength: Option<f32>,
    #[arg(long)]
    slip_tc: Option<bool>,
    #[arg(long)]
    slip_tc_threshold: Option<f32>,
    #[arg(long)]
    slip_tc_derate: Option<f32>,
    #[arg(long)]
    auto_calibrate_ka: Option<bool>,
    #[arg(long)]
    hv_margin_v: Option<f32>,
    #[arg(long)]
    ff_load_gain: Option<f32>,
    #[arg(long)]
    ff_hit_gain: Option<f32>,
    #[arg(long)]
    calibration_id: Option<u32>,
    #[arg(long)]
    wheel_radius_m: Option<f32>,
    #[arg(long)]
    mass_kg: Option<f32>,
    #[arg(long)]
    torque_constant: Option<f32>,
    #[arg(long)]
    a_rr: Option<f32>,
    #[arg(long)]
    aero_drag: Option<f32>,
    #[arg(long)]
    tau_s: Option<f32>,
    #[arg(long, alias = "load-gain", alias = "k-a")]
    load_gain_up: Option<f32>,
    #[arg(long)]
    load_gain_down: Option<f32>,
    #[arg(long)]
    load_bump_gain: Option<f32>,
    #[arg(long)]
    k_v: Option<f32>,
    #[arg(long)]
    deadband: Option<f32>,
    #[arg(long, alias = "theta-load-max", alias = "theta-max-deg")]
    theta_load_max_up: Option<f32>,
    #[arg(long)]
    theta_load_max_down: Option<f32>,
    #[arg(long)]
    rate_deg_s: Option<f32>,
    #[arg(long)]
    release_rate_deg_s: Option<f32>,
    #[arg(long)]
    theta_load_reversal_boost: Option<f32>,
    #[arg(long, allow_hyphen_values = true)]
    load_speed_boost: Option<f32>,
    #[arg(long)]
    load_steep_ramp: Option<f32>,
    #[arg(long)]
    min_speed_m_s: Option<f32>,
    /// Seed `wheel_radius_m` and `torque_constant` physics prior from motor/wheel geometry.
    #[arg(long)]
    seed_ka_prior: bool,
    /// Loaded wheel diameter in meters (for `--seed-ka-prior`, e.g. `0.2921` for 11.5").
    #[arg(long)]
    wheel_diameter_m: Option<f32>,
    /// Total motor magnetic poles (for `--seed-ka-prior`, e.g. `30`, not pole pairs).
    #[arg(long)]
    motor_poles: Option<u16>,
    /// Drivetrain gear reduction ratio (for `--seed-ka-prior`, default `1.0`).
    #[arg(long)]
    gear_ratio: Option<f32>,
    /// FOC motor flux linkage in Webers (for `--seed-ka-prior`, e.g. `0.027`).
    #[arg(long)]
    flux_linkage_wb: Option<f32>,
    #[arg(long)]
    reset_defaults: bool,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct ElfAuditArgs {
    #[arg(short = 'p', long, default_value = "float-out-boy")]
    package: String,
    #[arg(long)]
    elf: Option<PathBuf>,
    #[arg(long, default_value = "thumbv7em-none-eabihf")]
    target: String,
    #[arg(long, default_value = "release")]
    profile: String,
    #[arg(long)]
    no_builtins: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct SizeReportArgs {
    #[arg(short = 'p', long, default_value = "float-out-boy")]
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
#[command(mut_arg("package", |arg| arg.required(true)))]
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
    match parse_args(args) {
        Ok(Command::Doctor) => doctor::run(),
        Ok(Command::Setup(args)) => setup::run(args),
        Ok(Command::Build(args)) => packages::run_build(args),
        Ok(Command::Check(args)) => check::run(&args),
        Ok(Command::Init(args)) => init::run_init(&args),
        Ok(Command::Simulate(args)) => simulate::run(&args),
        Ok(Command::Preview(args)) => preview::run(args),
        Ok(Command::Inspect(args)) => inspect::run(&args),
        Ok(Command::Contract(args)) => contract::run(args),
        Ok(Command::Upgrade(args)) => setup::run_upgrade(args),
        Ok(Command::ElfAudit(args)) => packages::run_elf_audit(&args),
        Ok(Command::SizeReport(args)) => packages::run_size_report(&args),
        Ok(Command::PackagePack(command)) => packages::run_package_pack(&command),
        Ok(Command::AudioBeep(command)) => probes::run_audio_beep(command),
        Ok(Command::Probe(command)) => probes::run_probe(command),
        Ok(Command::CustomAppData(command)) => probes::run_custom_app_data(command),
        Ok(Command::CustomConfig(command)) => probes::run_custom_config(command),
        Ok(Command::FirmwareValues(command)) => probes::run_firmware_values(command),
        Ok(Command::FirmwareImu(command)) => probes::run_firmware_imu(command),
        Ok(Command::FobLog(command)) => fob::run_fob_log(command),
        Ok(Command::FobTrailConfig(command)) => fob::run_fob_trail_config(command),
        Ok(Command::FobTrailLog(command)) => fob::run_fob_trail_log(command),
        Ok(Command::FobTrailDump(command)) => fob::run_fob_trail_dump(command),
        Ok(Command::FobContactLog(command)) => fob::run_fob_contact_log(command),
        Ok(Command::FobContactDump(command)) => fob::run_fob_contact_dump(command),
        Ok(Command::LispStats(command)) => probes::run_lisp_stats(command),
        Ok(Command::QmlRead(command)) => qml::run_qml_read(&command),
        Ok(Command::ControlLoopProbe(command)) => probes::run_control_loop_probe(command),
        Ok(Command::ControlLoopDeploy(command)) => packages::run_control_loop_deploy(command),
        Ok(Command::Deploy(command)) => packages::run_deploy(command),
        Ok(Command::PackageInstall(command)) => packages::run_package_install(command),
        Ok(Command::ErasePackage(command)) => packages::run_package_erase(command),
        Err(error) => {
            let exit_code = u8::try_from(error.exit_code()).unwrap_or(2);
            let _ = error.print();
            ExitCode::from(exit_code)
        }
    }
}

fn parse_args<I, S>(args: I) -> Result<Command, clap::Error>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let mut args = args
        .into_iter()
        .map(|arg| arg.as_ref().to_owned())
        .collect::<Vec<_>>();
    if args.get(1).is_some_and(|arg| arg == "vescpkg") {
        args.remove(1);
    }
    Cli::try_parse_from(args).map(|cli| cli.command)
}
