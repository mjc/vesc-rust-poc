//! Command-line tool for building, installing, and debugging Rust VESC packages.

use std::num::{NonZeroU8, NonZeroU16};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Duration;

use clap::{Args, Parser, Subcommand, ValueEnum};
use package_format::PackageCompression;

mod build;
mod elf_audit;
mod package;
mod package_format;
mod package_wire;
mod size_report;

#[derive(Debug, Parser)]
#[command(
    name = "cargo-vescpkg",
    bin_name = "cargo vescpkg",
    about = "Build, install, and probe Rust VESC packages",
    arg_required_else_help = true
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Clone, PartialEq, Subcommand)]
enum Command {
    Build(BuildArgs),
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
enum CliTrailMode {
    Disabled,
    ObserverOnly,
    TrailFeel,
}

impl From<CliTrailMode> for float_out_boy_protocol::trail::TrailMode {
    fn from(mode: CliTrailMode) -> Self {
        match mode {
            CliTrailMode::Disabled => Self::Disabled,
            CliTrailMode::ObserverOnly => Self::ObserverOnly,
            CliTrailMode::TrailFeel => Self::TrailFeel,
        }
    }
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
    #[arg(long, value_enum)]
    mode: Option<CliTrailMode>,
    #[arg(long)]
    shadow_eval: Option<bool>,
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

impl FobTrailConfigArgs {
    const fn has_mutations(&self) -> bool {
        self.reset_defaults
            || self.seed_ka_prior
            || self.preset.is_some()
            || self.mode.is_some()
            || self.shadow_eval.is_some()
            || self.gains_enable.is_some()
            || self.unloaded_spinup_cap.is_some()
            || self.airborne_iq_cap.is_some()
            || self.early_hv_pushback.is_some()
            || self.aided_ahrs.is_some()
            || self.aided_ahrs_strength.is_some()
            || self.slip_tc.is_some()
            || self.slip_tc_threshold.is_some()
            || self.slip_tc_derate.is_some()
            || self.auto_calibrate_ka.is_some()
            || self.hv_margin_v.is_some()
            || self.ff_load_gain.is_some()
            || self.ff_hit_gain.is_some()
            || self.calibration_id.is_some()
            || self.wheel_radius_m.is_some()
            || self.mass_kg.is_some()
            || self.torque_constant.is_some()
            || self.a_rr.is_some()
            || self.aero_drag.is_some()
            || self.tau_s.is_some()
            || self.load_gain_up.is_some()
            || self.load_gain_down.is_some()
            || self.load_bump_gain.is_some()
            || self.k_v.is_some()
            || self.deadband.is_some()
            || self.theta_load_max_up.is_some()
            || self.theta_load_max_down.is_some()
            || self.rate_deg_s.is_some()
            || self.release_rate_deg_s.is_some()
            || self.theta_load_reversal_boost.is_some()
            || self.load_speed_boost.is_some()
            || self.load_steep_ramp.is_some()
            || self.min_speed_m_s.is_some()
    }
}

impl DeviceArgs {
    fn into_target(self) -> loopback::LoopbackTarget {
        if let Some(port) = self.port {
            return loopback::LoopbackTarget::serial_port(port);
        }
        if self.usb {
            return loopback::LoopbackTarget::usb();
        }
        loopback_target(self.address, self.device_name)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
struct ElfAuditArgs {
    #[arg(short = 'p', long, default_value = "vesc-example-float-out-boy")]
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
    match parse_args(args) {
        Ok(Command::Build(args)) => run_build(args),
        Ok(Command::ElfAudit(args)) => run_elf_audit(&args),
        Ok(Command::SizeReport(args)) => run_size_report(&args),
        Ok(Command::PackagePack(command)) => run_package_pack(&command),
        Ok(Command::AudioBeep(command)) => run_audio_beep(command),
        Ok(Command::Probe(command)) => run_probe(command),
        Ok(Command::CustomAppData(command)) => run_custom_app_data(command),
        Ok(Command::CustomConfig(command)) => run_custom_config(command),
        Ok(Command::FirmwareValues(command)) => run_firmware_values(command),
        Ok(Command::FirmwareImu(command)) => run_firmware_imu(command),
        Ok(Command::FobLog(command)) => run_fob_log(command),
        Ok(Command::FobTrailConfig(command)) => run_fob_trail_config(command),
        Ok(Command::FobTrailLog(command)) => run_fob_trail_log(command),
        Ok(Command::FobTrailDump(command)) => run_fob_trail_dump(command),
        Ok(Command::FobContactLog(command)) => run_fob_contact_log(command),
        Ok(Command::FobContactDump(command)) => run_fob_contact_dump(command),
        Ok(Command::LispStats(command)) => run_lisp_stats(command),
        Ok(Command::QmlRead(command)) => run_qml_read(&command),
        Ok(Command::ControlLoopProbe(command)) => run_control_loop_probe(command),
        Ok(Command::ControlLoopDeploy(command)) => run_control_loop_deploy(command),
        Ok(Command::Deploy(command)) => run_deploy(command),
        Ok(Command::PackageInstall(command)) => run_package_install(command),
        Ok(Command::ErasePackage(command)) => run_package_erase(command),
        Err(error) => {
            let exit_code = u8::try_from(error.exit_code()).unwrap_or(2);
            let _ = error.print();
            ExitCode::from(exit_code)
        }
    }
}

fn run_custom_config(command: DeviceArgs) -> ExitCode {
    match deploy::run_custom_config_probe(command.into_target()) {
        Ok(config) => {
            println!("custom config: {config:02x?}");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("custom config failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn run_lisp_stats(command: DeviceArgs) -> ExitCode {
    match deploy::run_lisp_stats_probe(command.into_target()) {
        Ok(stats) => {
            println!(
                "lisp stats: cpu={:.2}% heap={:.2}% memory={:.2}% stack={:.2}% result={}",
                stats.cpu_usage(),
                stats.heap_usage(),
                stats.memory_usage(),
                stats.stack_usage(),
                stats.result(),
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("lisp stats failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn first_byte_mismatch(actual: &[u8], expected: &[u8]) -> Option<(usize, Option<u8>, Option<u8>)> {
    let common = actual.len().min(expected.len());
    for index in 0..common {
        if actual[index] != expected[index] {
            return Some((index, Some(actual[index]), Some(expected[index])));
        }
    }
    if actual.len() != expected.len() {
        return Some((
            common,
            actual.get(common).copied(),
            expected.get(common).copied(),
        ));
    }
    None
}

fn paths_refer_to_same_file(first: &Path, second: &Path) -> bool {
    if first == second {
        return true;
    }
    let (Ok(first_meta), Ok(second_meta)) = (std::fs::metadata(first), std::fs::metadata(second))
    else {
        return false;
    };
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        if first_meta.dev() == second_meta.dev() && first_meta.ino() == second_meta.ino() {
            return true;
        }
    }
    if let (Ok(first_canon), Ok(second_canon)) =
        (std::fs::canonicalize(first), std::fs::canonicalize(second))
    {
        return first_canon == second_canon;
    }
    false
}

fn validate_qml_read_paths(output: Option<&Path>, package: Option<&Path>) -> Result<(), String> {
    if let (Some(output_path), Some(package_path)) = (output, package)
        && paths_refer_to_same_file(output_path, package_path)
    {
        return Err(format!(
            "qml-read: output path {} refers to the same file as --vescpkg {}",
            output_path.display(),
            package_path.display()
        ));
    }
    Ok(())
}

fn write_file_atomically(output_path: &Path, contents: &[u8]) -> std::io::Result<()> {
    use std::fs::OpenOptions;
    use std::io::Write;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

    let parent = output_path
        .parent()
        .filter(|path| !path.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let pid = std::process::id();

    let (temp_path, mut file) = loop {
        let seq = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let candidate = parent.join(format!(".cargo-vescpkg-tmp-{pid}-{seq}"));
        match OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&candidate)
        {
            Ok(file) => break (candidate, file),
            Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(error) => return Err(error),
        }
    };

    let write_result = file.write_all(contents).and_then(|()| file.flush());
    drop(file);
    if let Err(error) = write_result {
        let _ = std::fs::remove_file(&temp_path);
        return Err(error);
    }
    if let Err(error) = std::fs::rename(&temp_path, output_path) {
        let _ = std::fs::remove_file(&temp_path);
        return Err(error);
    }
    Ok(())
}

fn run_qml_read(command: &QmlReadArgs) -> ExitCode {
    if let Err(error) =
        validate_qml_read_paths(command.output.as_deref(), command.vescpkg.as_deref())
    {
        eprintln!("{error}");
        return ExitCode::from(1);
    }
    let report = match deploy::run_qml_read_probe(command.device.clone().into_target()) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("qml-read failed: {error}");
            return ExitCode::from(1);
        }
    };

    let meta = report.metadata();
    let version = meta.version();
    let hw_crc = meta
        .hw_conf_crc()
        .map_or_else(|| "none".to_owned(), |crc| format!("0x{crc:08x}"));
    let (decompressed_len, tab_title, decoded_source, decompress_error) = match report.payload() {
        deploy::QmlAppPayload::Empty => (0, "<none>", None, None),
        deploy::QmlAppPayload::Decoded { source, tab_title } => (
            source.len(),
            tab_title.as_deref().unwrap_or("<none>"),
            Some(source.as_str()),
            None,
        ),
        deploy::QmlAppPayload::DecompressFailed(error) => (0, "<none>", None, Some(error)),
    };
    println!(
        "qml-read: firmware={}.{} custom_configs={} qml_app_flags={} hw_conf_crc={} compressed={} decompressed={} tab_title={:?}",
        version.major(),
        version.minor(),
        meta.custom_config_num(),
        meta.qml_app_flags(),
        hw_crc,
        report.compressed().len(),
        decompressed_len,
        tab_title,
    );

    if let Some(error) = decompress_error {
        eprintln!("qml-read decompression failed: {error}");
        return ExitCode::from(1);
    }

    if let Some(output_path) = command.output.as_ref() {
        let Some(qml_text) = decoded_source else {
            eprintln!("qml-read: controller returned no QML App UI to write");
            return ExitCode::from(1);
        };
        if let Err(error) = write_file_atomically(output_path, qml_text.as_bytes()) {
            eprintln!(
                "qml-read failed to write {}: {error}",
                output_path.display()
            );
            return ExitCode::from(1);
        }
        println!("wrote {}", output_path.display());
    }

    if let Some(package_path) = command.vescpkg.as_ref() {
        let package = match package_install::read_package_from_path(package_path) {
            Ok(package) => package,
            Err(error) => {
                eprintln!(
                    "qml-read failed to read {}: {error}",
                    package_path.display()
                );
                return ExitCode::from(1);
            }
        };
        let Some(app_ui) = package.qml_app_ui.as_ref() else {
            eprintln!(
                "qml-read: {} has no embedded QML App UI",
                package_path.display()
            );
            return ExitCode::from(1);
        };
        let expected_compressed =
            match package_install::qml_compress(&app_ui.source, PackageCompression::default()) {
                Ok(bytes) => bytes,
                Err(error) => {
                    eprintln!("qml-read failed to compress expected QML: {error}");
                    return ExitCode::from(1);
                }
            };
        let expected_qml = package_install::qml_with_vesc_imports(&app_ui.source);
        let compressed_match = first_byte_mismatch(report.compressed(), &expected_compressed);
        let source_match = decoded_source.is_some_and(|actual| actual == expected_qml);
        if source_match {
            if let Some(mismatch) = compressed_match {
                println!(
                    "matches_vescpkg=true ({}) compressed_mismatch={mismatch:?}",
                    package_path.display()
                );
            } else {
                println!("matches_vescpkg=true ({})", package_path.display());
            }
        } else {
            eprintln!(
                "matches_vescpkg=false ({}) source_match={} compressed_mismatch={:?}",
                package_path.display(),
                source_match,
                compressed_match,
            );
            return ExitCode::from(1);
        }
    }

    ExitCode::SUCCESS
}

fn run_firmware_values(command: DeviceArgs) -> ExitCode {
    match deploy::run_firmware_values_probe(command.into_target()) {
        Ok(report) => {
            let version = report.firmware_version();
            let values = report.values();
            println!(
                "firmware {}.{} values: odometer={}m uptime={}ms",
                version.major(),
                version.minor(),
                values.odometer_meters(),
                values.uptime_ms(),
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("firmware values failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn run_fob_log(command: FobLogArgs) -> ExitCode {
    let report = match deploy::run_fob_log_probe(
        command.device.into_target(),
        usize::from(command.samples.get()),
        Duration::from_millis(u64::from(command.interval_ms.get())),
    ) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("FOB log failed: {error}");
            return ExitCode::from(1);
        }
    };

    let stdout = std::io::stdout();
    let mut stdout = std::io::BufWriter::new(stdout.lock());
    let version = report.firmware_version();
    if let Err(error) = write_fob_log_output(
        command.output.as_deref(),
        (version.major(), version.minor()),
        report.samples(),
        &mut stdout,
    ) {
        eprintln!("{error}");
        return ExitCode::from(1);
    }
    ExitCode::SUCCESS
}

fn write_fob_log_output(
    output_path: Option<&Path>,
    firmware_version: (i8, i8),
    samples: &[deploy::FobLogSample],
    stdout: &mut impl std::io::Write,
) -> Result<(), String> {
    use std::io::Write as _;

    if let Some(path) = output_path {
        let file = std::fs::File::create(path)
            .map_err(|error| format!("FOB log failed to create {}: {error}", path.display()))?;
        let mut output = std::io::BufWriter::new(file);
        write_fob_log_csv(&mut output, samples)
            .and_then(|()| output.flush())
            .map_err(|error| format!("FOB log failed to write {}: {error}", path.display()))?;

        let (major, minor) = firmware_version;
        writeln!(
            stdout,
            "FOB log: firmware={major}.{minor} samples={} output={}",
            samples.len(),
            path.display(),
        )
        .and_then(|()| stdout.flush())
        .map_err(|error| format!("FOB log failed to write stdout: {error}"))
    } else {
        write_fob_log_csv(stdout, samples)
            .and_then(|()| stdout.flush())
            .map_err(|error| format!("FOB log failed to write stdout: {error}"))
    }
}

fn write_fob_log_csv(
    output: &mut impl std::io::Write,
    samples: &[deploy::FobLogSample],
) -> std::io::Result<()> {
    use std::fmt::Write as _;

    writeln!(output, "host_elapsed_ms,response_len,response_hex")?;
    for sample in samples {
        let mut hex = String::with_capacity(sample.response().len() * 2);
        for byte in sample.response() {
            write!(hex, "{byte:02x}").expect("writing to a String cannot fail");
        }
        writeln!(
            output,
            "{},{},{}",
            sample.elapsed().as_millis(),
            sample.response().len(),
            hex,
        )?;
    }
    Ok(())
}

struct CliMotorWheelGeometry {
    wheel_radius: float_out_boy_protocol::trail::WheelRadius,
    torque_constant: float_out_boy_protocol::trail::TorqueConstant,
}

fn derive_cli_motor_wheel_geometry(
    wheel_diameter_m: f32,
    motor_poles: u16,
    gear_ratio: f32,
    flux_linkage_wb: f32,
    total_mass_kg: f32,
) -> Option<CliMotorWheelGeometry> {
    let wheel_radius = float_out_boy_protocol::trail::WheelRadius::try_new(0.5 * wheel_diameter_m)?;
    if motor_poles < 2
        || !gear_ratio.is_finite()
        || gear_ratio <= 0.0
        || !flux_linkage_wb.is_finite()
        || flux_linkage_wb <= 0.001
        || !total_mass_kg.is_finite()
        || total_mass_kg < 20.0
    {
        return None;
    }
    let torque_constant = float_out_boy_protocol::trail::TorqueConstant::try_new(
        1.5 * 0.5 * f32::from(motor_poles) * flux_linkage_wb * gear_ratio,
    )?;
    let _ka_prior = vescpkg_rs_units::PropulsionGain::try_new(
        torque_constant.as_nm_per_a() / (wheel_radius.as_meters() * total_mass_kg),
    )?;
    Some(CliMotorWheelGeometry {
        wheel_radius,
        torque_constant,
    })
}

fn apply_trail_config_patch(
    current: float_out_boy_protocol::trail::TrailConfigV1,
    args: &FobTrailConfigArgs,
) -> Result<float_out_boy_protocol::trail::TrailConfigV1, String> {
    let mut next = if args.reset_defaults {
        float_out_boy_protocol::trail::TrailConfigV1::DEFAULT
    } else {
        current
    };
    if let Some(preset) = args.preset {
        let preset: float_out_boy_protocol::trail_presets::TrailRidePreset = preset.into();
        next = preset.apply_to(next);
    }
    if let Some(mode) = args.mode {
        next.mode = mode.into();
    }
    if let Some(shadow_eval) = args.shadow_eval {
        next.shadow_eval = shadow_eval;
    }
    if let Some(gains_enable) = args.gains_enable {
        next.gains_enable = gains_enable;
    }
    if let Some(enable) = args.unloaded_spinup_cap {
        next.unloaded_spinup_cap_enable = enable;
    }
    if let Some(enable) = args.airborne_iq_cap {
        next.airborne_iq_cap_enable = enable;
    }
    if let Some(enable) = args.early_hv_pushback {
        next.early_hv_pushback_enable = enable;
    }
    if let Some(enable) = args.aided_ahrs {
        next.aided_ahrs_enable = enable;
    }
    if let Some(v) = args.aided_ahrs_strength {
        next.aided_ahrs_strength = v;
    }
    if let Some(enable) = args.slip_tc {
        next.slip_tc_enable = enable;
    }
    if let Some(v) = args.slip_tc_threshold {
        next.slip_tc_threshold_m_s2 = v;
    }
    if let Some(v) = args.slip_tc_derate {
        next.slip_tc_derate_max = v;
    }
    if let Some(enable) = args.auto_calibrate_ka {
        next.auto_calibrate_ka_enable = enable;
    }
    if let Some(v) = args.hv_margin_v {
        next.hv_margin_v = v;
    }
    if let Some(v) = args.ff_load_gain {
        next.ff_load_gain = v;
    }
    if let Some(v) = args.ff_hit_gain {
        next.ff_hit_gain = v;
    }
    if let Some(calibration_id) = args.calibration_id {
        next.calibration_id = calibration_id;
    }
    if let Some(v) = args.wheel_radius_m {
        next.wheel_radius_m = v;
    }
    if let Some(v) = args.mass_kg {
        next.mass_kg = v;
    }
    if let Some(v) = args.torque_constant {
        next.torque_constant_nm_per_a = v;
    }
    if let Some(v) = args.a_rr {
        next.rolling_resistance_accel_m_s2 = v;
    }
    if let Some(v) = args.aero_drag {
        next.aero_drag_coeff_n_per_mps2 = v;
    }
    if let Some(v) = args.tau_s {
        next.observer_tau_s = v;
    }
    if let Some(v) = args.load_gain_up {
        next.load_gain_up_deg_per_m_s2 = v;
    }
    if let Some(v) = args.load_gain_down {
        next.load_gain_down_deg_per_m_s2 = v;
    }
    if let Some(v) = args.load_bump_gain {
        next.load_bump_gain_deg_per_m_s2 = v;
    }
    if let Some(v) = args.k_v {
        next.load_velocity_damping_deg_per_m_s = v;
    }
    if let Some(v) = args.deadband {
        next.load_deadband_m_s2 = v;
    }
    if let Some(v) = args.theta_load_max_up {
        next.theta_load_max_up_deg = v;
    }
    if let Some(v) = args.theta_load_max_down {
        next.theta_load_max_down_deg = v;
    }
    if let Some(v) = args.rate_deg_s {
        next.theta_load_rate_deg_per_s = v;
    }
    if let Some(v) = args.release_rate_deg_s {
        next.theta_load_release_rate_deg_per_s = v;
    }
    if let Some(v) = args.theta_load_reversal_boost {
        next.theta_load_reversal_boost = v;
    }
    if let Some(v) = args.load_speed_boost {
        next.load_speed_boost = v;
    }
    if let Some(v) = args.load_steep_ramp {
        next.load_steep_ramp = v;
    }
    if let Some(v) = args.min_speed_m_s {
        next.min_speed_m_s = v;
    }
    if args.seed_ka_prior {
        let poles = args
            .motor_poles
            .ok_or_else(|| "--seed-ka-prior requires --motor-poles".to_owned())?;
        let flux_wb = args
            .flux_linkage_wb
            .ok_or_else(|| "--seed-ka-prior requires --flux-linkage-wb".to_owned())?;
        let gear = args.gear_ratio.unwrap_or(1.0);
        let wheel_diameter_m = if let Some(d) = args.wheel_diameter_m {
            d
        } else if let Some(radius) = next.wheel_radius_override() {
            2.0 * radius.as_meters()
        } else if next.wheel_radius_m.to_bits() == 0.0_f32.to_bits() {
            return Err(
                "--seed-ka-prior requires --wheel-diameter-m when wheel_radius_m is 0.0 (auto)"
                    .to_owned(),
            );
        } else {
            return Err(format!(
                "invalid Trail Feel config parameter: wheel_radius_m ({})",
                next.wheel_radius_m
            ));
        };
        let geometry =
            derive_cli_motor_wheel_geometry(wheel_diameter_m, poles, gear, flux_wb, next.mass_kg)
                .ok_or_else(|| "invalid physics inputs for --seed-ka-prior".to_owned())?;
        next.wheel_radius_m = geometry.wheel_radius.as_meters();
        next.torque_constant_nm_per_a = geometry.torque_constant.as_nm_per_a();
    }
    next.validate()
        .map_err(|error| format!("invalid Trail Feel config parameter: {error}"))?;
    Ok(next)
}

fn format_trail_config_summary(cfg: &float_out_boy_protocol::trail::TrailConfigV1) -> String {
    let ka_prior = match (cfg.torque_constant_override(), cfg.wheel_radius_override()) {
        (Some(kt), Some(radius)) if cfg.mass_kg.is_finite() && cfg.mass_kg > 0.0 => {
            vescpkg_rs_units::PropulsionGain::try_new(
                kt.as_nm_per_a() / (radius.as_meters() * cfg.mass_kg),
            )
            .map_or(0.0, vescpkg_rs_units::PropulsionGain::as_m_s2_per_a)
        }
        _ => 0.0,
    };
    let preset_name = float_out_boy_protocol::trail_presets::TrailRidePreset::detect(cfg).map_or(
        "custom",
        float_out_boy_protocol::trail_presets::TrailRidePreset::name,
    );
    let wheel_radius_display = cfg.wheel_radius_override().map_or_else(
        || "auto".to_owned(),
        |radius| format!("{}", radius.as_meters()),
    );
    let torque_constant_display = cfg
        .torque_constant_override()
        .map_or_else(|| "auto".to_owned(), |kt| format!("{}", kt.as_nm_per_a()));
    format!(
        "preset={preset_name} mode={:?} shadow_eval={} gains_enable={} unloaded_spinup_cap={} airborne_iq_cap={} early_hv_pushback={} aided_ahrs={} aided_ahrs_strength={} slip_tc={} slip_tc_threshold={} slip_tc_derate={} auto_calibrate_ka={} hv_margin_v={} ff_load_gain={} ff_hit_gain={} calibration_id={} wheel_radius_m={} mass_kg={} torque_constant_nm_per_a={} k_a_prior_m_s2_per_a={:.6} a_rr={} aero_drag={} observer_tau_s={} load_gain_up={} load_gain_down={} load_bump_gain={} k_v={} deadband={} theta_load_max_up_deg={} theta_load_max_down_deg={} rate_deg_s={} release_rate_deg_s={} theta_load_reversal_boost={} load_speed_boost={} load_steep_ramp={} min_speed_m_s={}",
        cfg.mode,
        cfg.shadow_eval,
        cfg.gains_enable,
        cfg.unloaded_spinup_cap_enable,
        cfg.airborne_iq_cap_enable,
        cfg.early_hv_pushback_enable,
        cfg.aided_ahrs_enable,
        cfg.aided_ahrs_strength,
        cfg.slip_tc_enable,
        cfg.slip_tc_threshold_m_s2,
        cfg.slip_tc_derate_max,
        cfg.auto_calibrate_ka_enable,
        cfg.hv_margin_v,
        cfg.ff_load_gain,
        cfg.ff_hit_gain,
        cfg.calibration_id,
        wheel_radius_display,
        cfg.mass_kg,
        torque_constant_display,
        ka_prior,
        cfg.rolling_resistance_accel_m_s2,
        cfg.aero_drag_coeff_n_per_mps2,
        cfg.observer_tau_s,
        cfg.load_gain_up_deg_per_m_s2,
        cfg.load_gain_down_deg_per_m_s2,
        cfg.load_bump_gain_deg_per_m_s2,
        cfg.load_velocity_damping_deg_per_m_s,
        cfg.load_deadband_m_s2,
        cfg.theta_load_max_up_deg,
        cfg.theta_load_max_down_deg,
        cfg.theta_load_rate_deg_per_s,
        cfg.theta_load_release_rate_deg_per_s,
        cfg.theta_load_reversal_boost,
        cfg.load_speed_boost,
        cfg.load_steep_ramp,
        cfg.min_speed_m_s,
    )
}

fn print_trail_config_report(report: &deploy::FobTrailConfigProbeReport) {
    let version = report.firmware_version();
    let cfg = report.config();
    if let Some(ack) = report.ack_status() {
        println!(
            "trail config updated firmware={}.{} status={ack:?}",
            version.major(),
            version.minor()
        );
    } else {
        println!(
            "trail config firmware={}.{}",
            version.major(),
            version.minor()
        );
    }
    println!("{}", format_trail_config_summary(&cfg));
}

fn run_fob_trail_log(command: FobTrailLogArgs) -> ExitCode {
    let report = match deploy::run_fob_trail_log_probe(
        command.device.into_target(),
        usize::from(command.samples.get()),
        Duration::from_millis(u64::from(command.interval_ms.get())),
    ) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("trail log failed: {error}");
            return ExitCode::from(1);
        }
    };

    let file = match std::fs::File::create(&command.output) {
        Ok(file) => file,
        Err(error) => {
            eprintln!(
                "trail log failed to create {}: {error}",
                command.output.display()
            );
            return ExitCode::from(1);
        }
    };
    let mut output = std::io::BufWriter::new(file);
    if let Err(error) = write_fob_trail_log_csv(&mut output, &report) {
        eprintln!(
            "trail log failed to write {}: {error}",
            command.output.display()
        );
        return ExitCode::from(1);
    }

    let version = report.firmware_version();
    println!(
        "trail log: firmware={}.{} samples={} output={}",
        version.major(),
        version.minor(),
        report.samples().len(),
        command.output.display(),
    );
    ExitCode::SUCCESS
}

const TRAIL_LOG_CSV_HEADER: &str = "host_elapsed_ms,device_time_us,imu_seq,main_seq,motor_sample_age_ms,interval_sample_count,mode,observer_valid,ride_state_raw,gate_mask,limit_mask,latched_gate_mask,latched_limit_mask,v_vesc_m_s,gyro_axle_rad_s,v_board_m_s,i_q_meas_a,a_meas_board_m_s2,a_free_board_m_s2,a_load_m_s2,s_v,theta_load_active_deg,theta_load_shadow_deg,setpoint_active_deg,setpoint_shadow_deg,i_cmd_active_a,i_cmd_shadow_a,a_load_min_m_s2,a_load_max_m_s2,i_q_meas_min_a,i_q_meas_max_a,theta_load_peak_abs_deg,experiments_valid_mask,accel_norm_g,accel_norm_min_g,f_z_world_mps2,f_z_world_max_mps2,slip_imu_mps2,curvature_grad_rate,pitch_aided_deg,roll_aided_deg,pitch_unaided_deg,roll_unaided_deg,rls_k_a_est,rls_a_rr_est,rls_k_v_est,r_pack_ohm,r_s_est_ohm,foc_duty_pred";

fn write_fob_trail_log_csv(
    output: &mut impl std::io::Write,
    report: &deploy::FobTrailLogReport,
) -> std::io::Result<()> {
    let fw = report.firmware_version();
    let info = report.session_info();
    writeln!(
        output,
        "# schema_version={} firmware={}.{} mode={:?} shadow_eval={} calibration_id={} config_crc32=0x{:08x} wheel_radius_m={} mass_kg={} torque_constant_nm_per_a={} observer_tau_s={} k_a={} theta_max_deg={}",
        info.schema_version,
        fw.major(),
        fw.minor(),
        info.mode,
        info.shadow_eval,
        info.calibration_id,
        info.config_crc32.as_u32(),
        info.wheel_radius_m,
        info.mass_kg,
        info.torque_constant_nm_per_a,
        info.observer_tau_s,
        info.load_gain_deg_per_m_s2,
        info.theta_load_max_deg,
    )?;
    writeln!(output, "{TRAIL_LOG_CSV_HEADER}")?;
    for sample in report.samples() {
        let t = sample.telemetry();
        writeln!(
            output,
            "{},{},{},{},{},{},{},{},{},0x{:08x},0x{:08x},0x{:08x},0x{:08x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},0x{:08x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6}",
            sample.elapsed().as_millis(),
            t.device_time_us,
            t.imu_seq,
            t.main_seq,
            t.motor_sample_age_ms,
            t.interval_sample_count,
            u8::from(t.mode),
            u8::from(t.observer_valid),
            t.ride_state_raw,
            t.gate_mask,
            t.limit_mask,
            t.latched_gate_mask,
            t.latched_limit_mask,
            t.v_vesc_m_s,
            t.gyro_axle_rad_s,
            t.v_board_m_s,
            t.i_q_meas_a,
            t.a_meas_board_m_s2,
            t.a_free_board_m_s2,
            t.a_load_m_s2,
            t.s_v,
            t.theta_load_active_deg,
            t.theta_load_shadow_deg,
            t.setpoint_active_deg,
            t.setpoint_shadow_deg,
            t.i_cmd_active_a,
            t.i_cmd_shadow_a,
            t.a_load_min_m_s2,
            t.a_load_max_m_s2,
            t.i_q_meas_min_a,
            t.i_q_meas_max_a,
            t.theta_load_peak_abs_deg,
            t.experiments_valid_mask,
            t.accel_norm_g,
            t.accel_norm_min_g,
            t.f_z_world_mps2,
            t.f_z_world_max_mps2,
            t.slip_imu_mps2,
            t.curvature_grad_rate,
            t.pitch_aided_deg,
            t.roll_aided_deg,
            t.pitch_unaided_deg,
            t.roll_unaided_deg,
            t.rls_k_a_est,
            t.rls_a_rr_est,
            t.rls_k_v_est,
            t.r_pack_ohm,
            t.r_s_est_ohm,
            t.foc_duty_pred,
        )?;
    }
    output.flush()
}

fn run_fob_trail_dump(command: FobTrailDumpArgs) -> ExitCode {
    let report = match deploy::run_fob_trail_dump_probe(
        command.device.into_target(),
        command.arm,
        command.decimation,
        command.start,
    ) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("trail dump failed: {error}");
            return ExitCode::from(1);
        }
    };

    let fw = report.firmware_version();
    let hdr = report.header();
    if command.arm {
        println!(
            "trail dump armed: firmware={}.{} profile=TrailTuning sample_rate_hz={} decimation={} started={}",
            fw.major(),
            fw.minor(),
            hdr.sample_rate_hz,
            hdr.decimation,
            command.start,
        );
        return ExitCode::SUCCESS;
    }

    let file = match std::fs::File::create(&command.output) {
        Ok(file) => file,
        Err(error) => {
            eprintln!(
                "trail dump failed to create {}: {error}",
                command.output.display()
            );
            return ExitCode::from(1);
        }
    };
    let mut output = std::io::BufWriter::new(file);
    if let Err(error) = write_fob_trail_dump_csv(&mut output, &report) {
        eprintln!(
            "trail dump failed to write {}: {error}",
            command.output.display()
        );
        return ExitCode::from(1);
    }

    println!(
        "trail dump: firmware={}.{} samples={} rate_hz={} decimation={} output={}",
        fw.major(),
        fw.minor(),
        report.samples().len(),
        hdr.sample_rate_hz,
        hdr.decimation,
        command.output.display(),
    );
    ExitCode::SUCCESS
}

const TRAIL_DUMP_CSV_HEADER: &str = "device_time_us,mode,observer_valid,running,shadow_eval,gate_mask,limit_mask,v_board_m_s,i_q_meas_a,a_load_m_s2,s_v,theta_load_active_deg,setpoint_active_deg,setpoint_shadow_deg,i_cmd_active_a,i_cmd_shadow_a,timestamp_ticks";

fn write_fob_trail_dump_csv(
    output: &mut impl std::io::Write,
    report: &deploy::FobTrailDumpReport,
) -> std::io::Result<()> {
    let fw = report.firmware_version();
    let info = report.session_info();
    let hdr = report.header();
    writeln!(
        output,
        "# schema_version={} firmware={}.{} profile=TrailTuning sample_rate_hz={} decimation={} download_mode={:?} download_shadow_eval={} download_calibration_id={} download_config_crc32=0x{:08x} download_wheel_radius_m={} download_mass_kg={} download_torque_constant_nm_per_a={} download_observer_tau_s={} download_k_a={} download_theta_max_deg={}",
        info.schema_version,
        fw.major(),
        fw.minor(),
        hdr.sample_rate_hz,
        hdr.decimation,
        info.mode,
        info.shadow_eval,
        info.calibration_id,
        info.config_crc32.as_u32(),
        info.wheel_radius_m,
        info.mass_kg,
        info.torque_constant_nm_per_a,
        info.observer_tau_s,
        info.load_gain_deg_per_m_s2,
        info.theta_load_max_deg,
    )?;
    writeln!(output, "{TRAIL_DUMP_CSV_HEADER}")?;
    let first_tick = report
        .samples()
        .first()
        .map_or(0_u32, |sample| sample.timestamp_ticks);
    for sample in report.samples() {
        let elapsed_us = u64::from(sample.timestamp_ticks.wrapping_sub(first_tick)) * 100;
        writeln!(
            output,
            "{},{},{},{},{},0x{:08x},0x{:08x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{}",
            elapsed_us,
            u8::from(sample.mode),
            u8::from(sample.observer_valid),
            u8::from(sample.running()),
            u8::from(sample.shadow_eval()),
            sample.gate_mask,
            sample.limit_mask,
            sample.v_board_m_s,
            sample.i_q_meas_a,
            sample.a_load_m_s2,
            sample.s_v,
            sample.theta_load_active_deg,
            sample.setpoint_active_deg,
            sample.setpoint_shadow_deg,
            sample.i_cmd_active_a,
            sample.i_cmd_shadow_a,
            sample.timestamp_ticks,
        )?;
    }
    output.flush()
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct ContactLogEpisodeSummary {
    total_samples: u64,
    unloaded_spin_episodes: u64,
    airborne_episodes: u64,
    obstacle_episodes_total: u64,
    obstacle_episodes_ge_80ms: u64,
    obstacle_max_episode_ms: u16,
    unloaded_spin_max_episode_ms: u16,
    reset_count: u64,
    last_reset_generation: u16,
    prev_reset_generation: Option<u16>,
}

impl ContactLogEpisodeSummary {
    fn push_sample(&mut self, sample: &deploy::FobContactLogSample) {
        let t = sample.telemetry();
        self.total_samples = self
            .total_samples
            .saturating_add(u64::from(t.interval_sample_count));
        self.unloaded_spin_episodes = self
            .unloaded_spin_episodes
            .saturating_add(u64::from(t.unloaded_spin_episodes));
        self.airborne_episodes = self
            .airborne_episodes
            .saturating_add(u64::from(t.airborne_episodes));
        self.obstacle_episodes_total = self
            .obstacle_episodes_total
            .saturating_add(u64::from(t.obstacle_episodes_total));
        self.obstacle_episodes_ge_80ms = self
            .obstacle_episodes_ge_80ms
            .saturating_add(u64::from(t.obstacle_episodes_ge_80ms));
        self.obstacle_max_episode_ms = self.obstacle_max_episode_ms.max(t.obstacle_max_episode_ms);
        self.unloaded_spin_max_episode_ms = self
            .unloaded_spin_max_episode_ms
            .max(t.unloaded_spin_max_episode_ms);
        if let Some(prev) = self.prev_reset_generation
            && t.reset_generation != prev
        {
            self.reset_count = self.reset_count.saturating_add(1);
        }
        self.prev_reset_generation = Some(t.reset_generation);
        self.last_reset_generation = t.reset_generation;
    }
}

#[cfg(test)]
fn summarize_contact_log_episodes(
    samples: &[deploy::FobContactLogSample],
) -> ContactLogEpisodeSummary {
    let mut summary = ContactLogEpisodeSummary::default();
    for sample in samples {
        summary.push_sample(sample);
    }
    summary
}

const CONTACT_LOG_CSV_HEADER: &str = "host_elapsed_ms,device_time_us,interval_sample_count,reset_generation,regime_latest,valid_latest,flags_latest,flags_latched,normal_load_g_latest,obstacle_memory_latest,traction_coupling_min,runaway_spin_max,obstacle_contact_max,admittance_excess_max_mps2,slip_med_max_mps2,kinematics_aid_trust_latest,apparent_mass_ratio_latest,unloaded_spin_episodes,airborne_episodes,obstacle_episodes_total,obstacle_episodes_ge_80ms,obstacle_max_episode_ms,unloaded_spin_max_episode_ms";

fn write_fob_contact_log_header(
    output: &mut impl std::io::Write,
    fw: package_transport::FirmwareVersion,
    info: float_out_boy_protocol::trail_telemetry::TrailSessionInfoV1,
) -> std::io::Result<()> {
    writeln!(
        output,
        "# command=48 firmware={}.{} mode={:?} shadow_eval={} config_crc32=0x{:08x} wheel_radius_m={} mass_kg={} torque_constant_nm_per_a={}",
        fw.major(),
        fw.minor(),
        info.mode,
        info.shadow_eval,
        info.config_crc32.as_u32(),
        info.wheel_radius_m,
        info.mass_kg,
        info.torque_constant_nm_per_a,
    )?;
    writeln!(output, "{CONTACT_LOG_CSV_HEADER}")
}

fn write_fob_contact_log_row(
    output: &mut impl std::io::Write,
    sample: &deploy::FobContactLogSample,
) -> std::io::Result<()> {
    let t = sample.telemetry();
    writeln!(
        output,
        "{},{},{},{},{},{},0x{:04x},0x{:04x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{},{},{},{},{},{}",
        sample.elapsed().as_millis(),
        t.device_time_us,
        t.interval_sample_count,
        t.reset_generation,
        u8::from(t.regime_latest),
        u8::from(t.valid_latest),
        t.flags_latest.bits(),
        t.flags_latched.bits(),
        t.normal_load_g_latest,
        t.obstacle_memory_latest,
        t.traction_coupling_min,
        t.runaway_spin_max,
        t.obstacle_contact_max,
        t.admittance_excess_max_mps2,
        t.slip_med_max_mps2,
        t.kinematics_aid_trust_latest,
        t.apparent_mass_ratio_latest,
        t.unloaded_spin_episodes,
        t.airborne_episodes,
        t.obstacle_episodes_total,
        t.obstacle_episodes_ge_80ms,
        t.obstacle_max_episode_ms,
        t.unloaded_spin_max_episode_ms,
    )
}

#[cfg(test)]
fn write_fob_contact_log_csv(
    output: &mut impl std::io::Write,
    report: &deploy::FobContactLogReport,
) -> std::io::Result<()> {
    write_fob_contact_log_header(output, report.firmware_version(), report.session_info())?;
    for sample in report.samples() {
        write_fob_contact_log_row(output, sample)?;
    }
    output.flush()
}

struct ContactLogCsvSink<W: std::io::Write> {
    writer: W,
    summary: ContactLogEpisodeSummary,
}

impl<W: std::io::Write> ContactLogCsvSink<W> {
    fn start(
        mut writer: W,
        fw: package_transport::FirmwareVersion,
        info: float_out_boy_protocol::trail_telemetry::TrailSessionInfoV1,
        first_sample: &deploy::FobContactLogSample,
    ) -> std::io::Result<Self> {
        write_fob_contact_log_header(&mut writer, fw, info)?;
        write_fob_contact_log_row(&mut writer, first_sample)?;
        writer.flush()?;
        let mut summary = ContactLogEpisodeSummary::default();
        summary.push_sample(first_sample);
        Ok(Self { writer, summary })
    }

    fn push_sample(&mut self, sample: &deploy::FobContactLogSample) -> std::io::Result<()> {
        write_fob_contact_log_row(&mut self.writer, sample)?;
        self.writer.flush()?;
        self.summary.push_sample(sample);
        Ok(())
    }
}

fn print_fob_contact_log_summary(
    fw: package_transport::FirmwareVersion,
    polls_captured: usize,
    summary: &ContactLogEpisodeSummary,
    output_path: &Path,
) {
    println!(
        "contact log: firmware={}.{} polls={} control_ticks={} spin_ep={} (max_ms={}) air_ep={} obs_ep={} (ge_80ms={} max_ms={}) resets={} (gen={}) output={}",
        fw.major(),
        fw.minor(),
        polls_captured,
        summary.total_samples,
        summary.unloaded_spin_episodes,
        summary.unloaded_spin_max_episode_ms,
        summary.airborne_episodes,
        summary.obstacle_episodes_total,
        summary.obstacle_episodes_ge_80ms,
        summary.obstacle_max_episode_ms,
        summary.reset_count,
        summary.last_reset_generation,
        output_path.display(),
    );
}

fn run_fob_contact_log(command: FobContactLogArgs) -> ExitCode {
    let sink: std::cell::RefCell<Option<ContactLogCsvSink<std::io::BufWriter<std::fs::File>>>> =
        std::cell::RefCell::new(None);
    let outcome =
        match deploy::run_fob_contact_log_stream(
            command.device.into_target(),
            usize::from(command.samples.get()),
            Duration::from_millis(u64::from(command.interval_ms.get())),
            |fw, info, first_sample| {
                let file = std::fs::File::create(&command.output).map_err(|error| {
                    deploy::DeployError::Transport(package_install::PackageInstallError::Io(
                        format!("failed to create {}: {error}", command.output.display()),
                    ))
                })?;
                let writer = std::io::BufWriter::new(file);
                let created =
                    ContactLogCsvSink::start(writer, fw, info, first_sample).map_err(|error| {
                        deploy::DeployError::Transport(package_install::PackageInstallError::Io(
                            format!("failed to write {}: {error}", command.output.display()),
                        ))
                    })?;
                *sink.borrow_mut() = Some(created);
                Ok(())
            },
            |sample| {
                let mut guard = sink.borrow_mut();
                let active = guard.as_mut().ok_or_else(|| {
                    deploy::DeployError::Transport(package_install::PackageInstallError::Io(
                        "contact log stream delivered sample before start".to_owned(),
                    ))
                })?;
                active.push_sample(sample).map_err(|error| {
                    deploy::DeployError::Transport(package_install::PackageInstallError::Io(
                        format!("failed to write {}: {error}", command.output.display()),
                    ))
                })
            },
        ) {
            Ok(outcome) => outcome,
            Err(error) => {
                eprintln!("contact log failed: {error}");
                return ExitCode::from(1);
            }
        };

    let summary = sink.into_inner().map(|s| s.summary).unwrap_or_default();
    print_fob_contact_log_summary(
        outcome.firmware_version,
        outcome.polls_captured,
        &summary,
        &command.output,
    );
    if let Some(error) = outcome.interrupted_by {
        eprintln!(
            "contact log interrupted after {} poll(s) (partial CSV preserved at {}): {error}",
            outcome.polls_captured,
            command.output.display(),
        );
        return ExitCode::from(1);
    }
    ExitCode::SUCCESS
}

fn parse_contact_flags(
    raw: &str,
) -> Result<float_out_boy_protocol::trail_telemetry::ContactFlags, String> {
    use float_out_boy_protocol::trail_telemetry::ContactFlags;

    let mut mask = ContactFlags::EMPTY;
    for part in raw.split(',') {
        let trimmed = part.trim();
        if trimmed.is_empty() {
            return Err("empty entry in --trigger-flags".to_owned());
        }
        let flag = if let Some(hex) = trimmed
            .strip_prefix("0x")
            .or_else(|| trimmed.strip_prefix("0X"))
        {
            let bits = u16::from_str_radix(hex, 16)
                .map_err(|error| format!("invalid hex trigger flag `{trimmed}`: {error}"))?;
            ContactFlags::from_bits(bits)
        } else if trimmed.bytes().all(|b| b.is_ascii_digit()) {
            let bits = trimmed
                .parse::<u16>()
                .map_err(|error| format!("invalid numeric trigger flag `{trimmed}`: {error}"))?;
            ContactFlags::from_bits(bits)
        } else {
            let norm = trimmed.to_ascii_lowercase().replace('-', "_");
            match norm.as_str() {
                "airborne" | "airborne_confirmed" => ContactFlags::AIRBORNE_CONFIRMED,
                "impact_vertical" | "vertical" => ContactFlags::IMPACT_VERTICAL,
                "impact_horizontal" | "horizontal" => ContactFlags::IMPACT_HORIZONTAL,
                "runaway_spin" | "runaway" | "spin" => ContactFlags::RUNAWAY_SPIN,
                "obstacle_blocked" | "blocked" => ContactFlags::OBSTACLE_BLOCKED,
                "aided_orientation" | "aided" => ContactFlags::AIDED_ORIENTATION,
                "low_speed_floor" | "low_speed" => ContactFlags::LOW_SPEED_FLOOR,
                "resistance_ambiguous" => ContactFlags::RESISTANCE_AMBIGUOUS,
                "apparent_mass_valid" => ContactFlags::APPARENT_MASS_VALID,
                "ka_uncalibrated" => ContactFlags::KA_UNCALIBRATED,
                "ahrs_hold_request" | "ahrs_hold" => ContactFlags::AHRS_HOLD_REQUEST,
                "post_timeout_reacquire_ready" => ContactFlags::POST_TIMEOUT_REACQUIRE_READY,
                "all" => ContactFlags::ALL,
                _ => {
                    return Err(format!(
                        "unknown contact flag `{trimmed}` (expected e.g. airborne,impact-horizontal,obstacle-blocked,runaway-spin or 0x...)"
                    ));
                }
            }
        };
        mask |= flag;
    }
    Ok(mask)
}

const CONTACT_DUMP_CSV_HEADER: &str = "ts_us,seq,dt_us,flags_bits,a_free_raw_m_s2,ax_g,ay_g,az_g,gx_rad_s,gy_rad_s,gz_rad_s,qw,qx,qy,qz,v_vesc_m_s,i_q_meas_a,k_a_m_s2_per_a,r_slow_m_s2,held_dir,has_latched,has_fallback,norm_min_g,fz_max_mps2,post_lead_fz_mps2,post_arm_fz_mps2,lead_us,trail_us,max_us";

fn opt_f32_csv(value: Option<f32>) -> f32 {
    value.unwrap_or(f32::NAN)
}

fn opt_u32_csv(value: Option<u32>) -> String {
    value.map_or_else(String::new, |v| v.to_string())
}

fn write_fob_contact_dump_csv(
    output: &mut impl std::io::Write,
    report: &deploy::FobContactDumpReport,
) -> std::io::Result<()> {
    let fw = report.firmware_version();
    let hdr = report.header();
    writeln!(
        output,
        "# schema_version={} firmware={}.{} profile=TrailContactInput sample_size={} sample_rate_hz={} decimation={} config_crc32=0x{:08x} wheel_radius_m={} rho_body_m=[{},{},{}] mode={:?}",
        hdr.schema_version,
        fw.major(),
        fw.minor(),
        hdr.sample_size,
        hdr.sample_rate_hz,
        hdr.decimation,
        hdr.config_crc32.as_u32(),
        hdr.wheel_radius_m,
        hdr.rho_body_m[0],
        hdr.rho_body_m[1],
        hdr.rho_body_m[2],
        hdr.trail_mode,
    )?;
    writeln!(output, "{CONTACT_DUMP_CSV_HEADER}")?;
    for sample in report.samples() {
        let [qw, qx, qy, qz] = sample.quat_wxyz.unwrap_or([f32::NAN; 4]);
        let (has_latched, has_fallback, norm_min, fz_max, post_lead, post_arm, lead, trail, max_d) =
            if let Some(latched) = sample.latched {
                (
                    1_u8,
                    0_u8,
                    latched.accel_norm_min_g,
                    latched.f_z_world_max_mps2,
                    latched.post_leading_f_z_max_mps2,
                    latched.post_self_arm_f_z_max_mps2,
                    latched.leading_low_g_us,
                    latched.trailing_low_g_us,
                    latched.max_contiguous_low_g_us,
                )
            } else if let Some(fb) = sample.landing_fallback {
                (
                    0_u8,
                    1_u8,
                    fb.accel_norm_min_g,
                    fb.f_z_world_max_mps2,
                    None,
                    None,
                    None,
                    None,
                    None,
                )
            } else {
                (0_u8, 0_u8, None, None, None, None, None, None, None)
            };
        writeln!(
            output,
            "{},{},{},0x{:02x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{},{},{:.6},{:.6},{:.6},{:.6},{},{},{}",
            sample.ts_us,
            sample.seq,
            sample.dt_us,
            sample.flags.bits(),
            opt_f32_csv(sample.a_free_raw_m_s2),
            sample.accel_g[0],
            sample.accel_g[1],
            sample.accel_g[2],
            sample.gyro_rad_s[0],
            sample.gyro_rad_s[1],
            sample.gyro_rad_s[2],
            qw,
            qx,
            qy,
            qz,
            sample.v_vesc_m_s,
            sample.i_q_meas_a,
            opt_f32_csv(sample.propulsion_gain_m_s2_per_a),
            opt_f32_csv(sample.r_slow_m_s2),
            sample.held_dir,
            has_latched,
            has_fallback,
            opt_f32_csv(norm_min),
            opt_f32_csv(fz_max),
            opt_f32_csv(post_lead),
            opt_f32_csv(post_arm),
            opt_u32_csv(lead.map(u32::from)),
            opt_u32_csv(trail.map(u32::from)),
            opt_u32_csv(max_d.map(u32::from)),
        )?;
    }
    output.flush()
}

fn run_fob_contact_dump(command: FobContactDumpArgs) -> ExitCode {
    let action = if command.arm {
        let trigger_mask = match command.trigger_flags.as_deref() {
            Some(raw) => match parse_contact_flags(raw) {
                Ok(mask) => Some(mask),
                Err(error) => {
                    eprintln!("contact dump failed: {error}");
                    return ExitCode::from(2);
                }
            },
            None => None,
        };
        deploy::ContactDumpAction::Arm {
            trigger_mask,
            holdoff_ms: command.trigger_holdoff_ms,
            start: command.start,
        }
    } else {
        deploy::ContactDumpAction::Download {
            stop_first: command.stop,
        }
    };

    let report = match deploy::run_fob_contact_dump_probe(command.device.into_target(), action) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("contact dump failed: {error}");
            return ExitCode::from(1);
        }
    };

    let fw = report.firmware_version();
    let hdr = report.header();
    if command.arm {
        println!(
            "contact dump armed: firmware={}.{} profile=TrailContactInput sample_rate_hz={} decimation={} started={} holdoff_ms={} wheel_radius_m={:.4} rho_body_m={:?}",
            fw.major(),
            fw.minor(),
            hdr.sample_rate_hz,
            hdr.decimation,
            command.start,
            command.trigger_holdoff_ms,
            hdr.wheel_radius_m,
            hdr.rho_body_m,
        );
        return ExitCode::SUCCESS;
    }

    let ccm_bytes = report.encode_ccm_bytes();
    if let Err(error) = std::fs::write(&command.output, &ccm_bytes) {
        eprintln!(
            "contact dump failed to write {}: {error}",
            command.output.display()
        );
        return ExitCode::from(1);
    }

    if let Some(csv_path) = &command.csv {
        let file = match std::fs::File::create(csv_path) {
            Ok(file) => file,
            Err(error) => {
                eprintln!(
                    "contact dump failed to create {}: {error}",
                    csv_path.display()
                );
                return ExitCode::from(1);
            }
        };
        let mut writer = std::io::BufWriter::new(file);
        if let Err(error) = write_fob_contact_dump_csv(&mut writer, &report) {
            eprintln!(
                "contact dump failed to write {}: {error}",
                csv_path.display()
            );
            return ExitCode::from(1);
        }
    }

    println!(
        "contact dump: firmware={}.{} samples={} bytes={} rate_hz={} wheel_radius_m={:.4} rho_body_m={:?} output={}",
        fw.major(),
        fw.minor(),
        report.samples().len(),
        ccm_bytes.len(),
        hdr.sample_rate_hz,
        hdr.wheel_radius_m,
        hdr.rho_body_m,
        command.output.display(),
    );
    ExitCode::SUCCESS
}

fn run_fob_trail_config(command: FobTrailConfigArgs) -> ExitCode {
    let target = command.device.clone().into_target();
    let result = if command.has_mutations() {
        deploy::run_fob_trail_config_update(target, |current| {
            apply_trail_config_patch(current, &command)
        })
    } else {
        deploy::run_fob_trail_config_get(target)
    };
    match result {
        Ok(report) => {
            print_trail_config_report(&report);
            exit_code_for_trail_config_ack(report.ack_status())
        }
        Err(error) => {
            eprintln!("trail config failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn exit_code_for_trail_config_ack(
    ack_status: Option<float_out_boy_protocol::trail::TrailConfigAckStatus>,
) -> ExitCode {
    match ack_status {
        Some(
            float_out_boy_protocol::trail::TrailConfigAckStatus::RejectedInvalidPayload
            | float_out_boy_protocol::trail::TrailConfigAckStatus::AppliedPersistenceFailed,
        ) => {
            eprintln!("trail config update did not complete cleanly: {ack_status:?}");
            ExitCode::from(1)
        }
        None
        | Some(
            float_out_boy_protocol::trail::TrailConfigAckStatus::AppliedAndPersisted
            | float_out_boy_protocol::trail::TrailConfigAckStatus::AppliedInMemoryOnly,
        ) => ExitCode::SUCCESS,
    }
}

fn run_firmware_imu(command: FirmwareImuArgs) -> ExitCode {
    let settings = command
        .set_live
        .map(|values| package_transport::FirmwareImuSettings::new(values[0], values[1], values[2]));
    match deploy::run_firmware_imu_probe(command.device.into_target(), settings, command.store) {
        Ok(settings) => {
            println!(
                "firmware IMU: mahony-kp={} mahony-ki={} acceleration-confidence-decay={}",
                settings.mahony_kp(),
                settings.mahony_ki(),
                settings.acceleration_confidence_decay(),
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("firmware IMU read failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn run_custom_app_data(command: CustomAppDataArgs) -> ExitCode {
    let target = command.device.into_target();
    match deploy::run_custom_app_data_probe(target, &command.payload) {
        Ok(report) => {
            let version = report.firmware_version();
            let response = report.response();
            println!(
                "custom app-data firmware={}.{} response: {response:02x?}",
                version.major(),
                version.minor()
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("custom app-data failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn run_audio_beep(command: DeviceArgs) -> ExitCode {
    use vesc_protocol::audio_smoke::{BeepResponse, BeepStatus, encode_beep_command};

    let target = command.into_target();
    match deploy::run_custom_app_data_probe(target, &encode_beep_command()) {
        Ok(report) => match BeepResponse::decode(report.response()).map(BeepResponse::status) {
            Ok(BeepStatus::Played) => {
                let version = report.firmware_version();
                println!(
                    "audio beep accepted on firmware={}.{}",
                    version.major(),
                    version.minor()
                );
                ExitCode::SUCCESS
            }
            Ok(status) => {
                eprintln!("audio beep was not played: {status:?}");
                ExitCode::from(1)
            }
            Err(error) => {
                eprintln!("audio beep returned an invalid response: {error:?}");
                ExitCode::from(1)
            }
        },
        Err(error) => {
            eprintln!("audio beep failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn format_target_summary(target: &loopback::LoopbackTarget) -> String {
    if let Some(port) = target.serial_port_path() {
        format!("port={port}")
    } else if target.is_usb_auto() {
        "transport=usb".to_owned()
    } else {
        format!(
            "device={} service={}",
            target.device_name_hint(),
            target.service_name_hint()
        )
    }
}

fn print_loopback_report(report: &loopback::LoopbackReport) {
    println!(
        "loopback ok on {}: {:?}",
        format_target_summary(report.target()),
        report.commands()
    );
}

fn run_probe(command: DeviceArgs) -> ExitCode {
    let target = command.into_target();
    match deploy::run_loopback_probe(target, |event| println!("loopback: {event}")) {
        Ok(report) => {
            print_loopback_report(&report);
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("loopback failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn run_control_loop_probe(command: DeviceArgs) -> ExitCode {
    let target = command.into_target();
    match deploy::run_control_loop_probe(target, |event| println!("control-loop: {event}")) {
        Ok(report) => {
            let first = report
                .statuses()
                .first()
                .map_or(0, |status| status.tick_count());
            let last = report
                .statuses()
                .last()
                .map_or(0, |status| status.tick_count());
            println!(
                "control-loop ok on {}: ticks={first}->{last} elapsed={:?} tick-period={:?}..{:?} jitter={:?}",
                format_target_summary(report.target()),
                report.elapsed(),
                report.timing().min_tick_period(),
                report.timing().max_tick_period(),
                report.timing().jitter(),
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("control-loop failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn run_control_loop_deploy(command: DeployArgs) -> ExitCode {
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

fn run_deploy(command: DeployArgs) -> ExitCode {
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

fn run_build(args: BuildArgs) -> ExitCode {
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

fn run_elf_audit(args: &ElfAuditArgs) -> ExitCode {
    let result = if let Some(path) = &args.elf {
        elf_audit::audit_elf_path(
            path,
            elf_audit::AuditOptions {
                audit_builtins: !args.no_builtins,
                strict_writable_and_got: true,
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

fn run_size_report(args: &SizeReportArgs) -> ExitCode {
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

fn loopback_target(
    address: Option<String>,
    device_name: Option<String>,
) -> loopback::LoopbackTarget {
    match (address, device_name) {
        (Some(address), _) => loopback::LoopbackTarget::addressed(address),
        (None, Some(device_name)) => loopback::LoopbackTarget::named(device_name),
        (None, None) => loopback::LoopbackTarget::default(),
    }
}

fn run_package_pack(command: &PackagePackArgs) -> ExitCode {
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

fn run_package_install(command: PackageInstallArgs) -> ExitCode {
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

fn run_package_erase(command: PackageEraseArgs) -> ExitCode {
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

mod ble_discovery;

pub mod deploy;
/// Loopback target and report types.
pub mod loopback;
pub mod package_install;
/// Package install transport implementations and BLE command helpers.
pub mod package_transport;
/// VESC UART packet encoding, decoding, and checksum helpers.
pub mod vesc_uart;

#[cfg(test)]
mod tests {
    use super::{
        BuildArgs, Command, DeployArgs, DeviceArgs, PackageCompression, PackageEraseArgs,
        PackageInstallArgs, PackagePackArgs, deploy, parse_args, write_fob_log_output,
    };
    use std::path::PathBuf;
    use std::time::Duration;

    #[test]
    fn command_reference_inventories_every_clap_subcommand() {
        let reference = include_str!("../../../docs/cargo-vescpkg-command.md");
        let cmd = <super::Cli as clap::CommandFactory>::command();
        let subcommands: Vec<_> = cmd
            .get_subcommands()
            .filter(|sub| sub.get_name() != "help")
            .collect();
        assert!(!subcommands.is_empty());
        for sub in subcommands {
            let name = sub.get_name();
            let row = format!("| `{name}` |");
            assert!(
                reference.contains(&row),
                "command reference is missing `{row}`"
            );
        }
    }

    #[test]
    fn parse_args_builds_typed_package_options() {
        let command = parse_args([
            "cargo-vescpkg",
            "build",
            "--package",
            "minimal-package",
            "--target",
            "thumbv7em-none-eabihf",
        ])
        .expect("parse build command");

        let Command::Build(args) = command else {
            panic!("expected build command");
        };
        assert_eq!(args.package, "minimal-package");
        assert_eq!(args.target, "thumbv7em-none-eabihf");
        assert_eq!(args.profile, "release");
        assert_eq!(args.compression, PackageCompression::Zopfli);

        let Command::Build(fast_args) = parse_args([
            "cargo-vescpkg",
            "build",
            "-p",
            "minimal-package",
            "--compression",
            "fast",
        ])
        .expect("parse fast build command") else {
            panic!("expected build command");
        };
        assert_eq!(fast_args.compression, PackageCompression::Fast);
    }

    #[test]
    fn parse_args_accepts_the_cargo_subcommand_shim() {
        let command = parse_args([
            "cargo-vescpkg",
            "vescpkg",
            "build",
            "--package",
            "minimal-package",
        ])
        .expect("parse Cargo subcommand invocation");

        assert!(matches!(command, Command::Build(_)));
    }

    #[test]
    fn parse_args_supports_elf_audit_options() {
        let command = parse_args([
            "cargo-vescpkg",
            "elf-audit",
            "-p",
            "vesc-example-float-out-boy",
            "--no-builtins",
        ])
        .expect("parse elf-audit command");

        let Command::ElfAudit(args) = command else {
            panic!("expected elf-audit command");
        };
        assert_eq!(args.package, "vesc-example-float-out-boy");
        assert!(args.no_builtins);
        assert!(args.elf.is_none());
    }

    #[test]
    fn parse_args_builds_a_typed_custom_app_data_probe() {
        let command = parse_args([
            "cargo-vescpkg",
            "custom-app-data",
            "101,0,2",
            "--device",
            "VESC BLE UART",
        ])
        .expect("parse custom app-data probe");

        let Command::CustomAppData(args) = command else {
            panic!("expected custom app-data command");
        };
        assert_eq!(args.payload, [101, 0, 2]);
        assert_eq!(args.device.device_name.as_deref(), Some("VESC BLE UART"));
    }

    #[test]
    fn parse_args_builds_a_read_only_custom_config_probe() {
        let command = parse_args([
            "cargo-vescpkg",
            "custom-config",
            "--device",
            "VESC BLE UART",
        ])
        .expect("parse custom-config probe");

        let Command::CustomConfig(args) = command else {
            panic!("expected custom-config command");
        };
        assert_eq!(args.device_name.as_deref(), Some("VESC BLE UART"));
    }

    #[test]
    fn parse_args_builds_a_fixed_audio_beep_probe() {
        let command = parse_args(["cargo-vescpkg", "audio-beep", "--device", "VESC BLE UART"])
            .expect("parse audio-beep probe");

        let Command::AudioBeep(args) = command else {
            panic!("expected audio-beep command");
        };
        assert_eq!(args.device_name.as_deref(), Some("VESC BLE UART"));
    }

    #[test]
    fn parse_args_builds_a_read_only_lisp_stats_probe() {
        let command = parse_args(["cargo-vescpkg", "lisp-stats", "--device", "VESC BLE UART"])
            .expect("parse Lisp stats probe");

        let Command::LispStats(args) = command else {
            panic!("expected Lisp stats command");
        };
        assert_eq!(args.device_name.as_deref(), Some("VESC BLE UART"));
    }

    #[test]
    fn parse_args_builds_a_read_only_firmware_values_probe() {
        let command = parse_args([
            "cargo-vescpkg",
            "firmware-values",
            "--device",
            "VESC BLE UART",
        ])
        .expect("parse firmware values probe");

        let Command::FirmwareValues(args) = command else {
            panic!("expected firmware values command");
        };
        assert_eq!(args.device_name.as_deref(), Some("VESC BLE UART"));
    }

    #[test]
    fn parse_args_accepts_fob_log_with_no_parameters() {
        let command = parse_args(["cargo-vescpkg", "fob-log"]).expect("parse no-arg FOB log");

        let Command::FobLog(args) = command else {
            panic!("expected FOB log command");
        };
        assert_eq!(args.output, None);
        assert_eq!(args.samples.get(), 100);
        assert_eq!(args.interval_ms.get(), 100);
        assert_eq!(args.device.device_name, None);
        assert_eq!(args.device.address, None);
    }

    #[test]
    fn parse_args_builds_a_bounded_fob_log() {
        let command = parse_args([
            "cargo-vescpkg",
            "fob-log",
            "ride.csv",
            "--samples",
            "12",
            "--interval-ms",
            "50",
        ])
        .expect("parse FOB log");

        let Command::FobLog(args) = command else {
            panic!("expected FOB log command");
        };
        assert_eq!(args.output, Some(PathBuf::from("ride.csv")));
        assert_eq!(args.samples.get(), 12);
        assert_eq!(args.interval_ms.get(), 50);
    }

    #[test]
    fn write_fob_log_output_writes_csv_to_stdout_when_no_path_given() {
        let samples = vec![deploy::FobLogSample::new_for_test(
            Duration::from_millis(42),
            vec![0x65, 0x1f, 0x04],
        )];
        let mut stdout = Vec::new();

        write_fob_log_output(None, (7, 0), &samples, &mut stdout).expect("write CSV to stdout");

        assert_eq!(
            String::from_utf8(stdout).expect("UTF-8 CSV"),
            "host_elapsed_ms,response_len,response_hex\n42,3,651f04\n"
        );
    }

    #[test]
    fn write_fob_log_output_writes_file_and_summary_when_path_given() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("ride.csv");
        let samples = vec![deploy::FobLogSample::new_for_test(
            Duration::from_millis(42),
            vec![0x65, 0x1f, 0x04],
        )];
        let mut stdout = Vec::new();

        write_fob_log_output(Some(&path), (7, 0), &samples, &mut stdout).expect("write CSV file");

        assert_eq!(
            std::fs::read_to_string(&path).expect("read CSV file"),
            "host_elapsed_ms,response_len,response_hex\n42,3,651f04\n"
        );
        assert_eq!(
            String::from_utf8(stdout).expect("UTF-8 summary"),
            format!(
                "FOB log: firmware=7.0 samples=1 output={}\n",
                path.display()
            )
        );
    }

    #[test]
    fn parse_args_builds_a_read_only_firmware_imu_probe() {
        let command = parse_args(["cargo-vescpkg", "firmware-imu", "--device", "VESC BLE UART"])
            .expect("parse firmware IMU probe");

        let Command::FirmwareImu(args) = command else {
            panic!("expected firmware IMU command");
        };
        assert_eq!(args.set_live, None);
        assert!(!args.store);
        assert_eq!(args.device.device_name.as_deref(), Some("VESC BLE UART"));
    }

    #[test]
    fn parse_args_builds_a_live_only_firmware_imu_update() {
        let command = parse_args([
            "cargo-vescpkg",
            "firmware-imu",
            "--set-live",
            "0.4",
            "0.0",
            "0.1",
        ])
        .expect("parse live firmware IMU update");

        let Command::FirmwareImu(args) = command else {
            panic!("expected firmware IMU command");
        };
        assert_eq!(args.set_live, Some(vec![0.4, 0.0, 0.1]));
        assert!(!args.store);
    }

    #[test]
    fn parse_args_requires_values_for_a_stored_firmware_imu_update() {
        assert!(parse_args(["cargo-vescpkg", "firmware-imu", "--store"]).is_err());
        let command = parse_args([
            "cargo-vescpkg",
            "firmware-imu",
            "--set-live",
            "2.0",
            "0.2",
            "0.3",
            "--store",
        ])
        .expect("parse stored firmware IMU update");
        let Command::FirmwareImu(args) = command else {
            panic!("expected firmware IMU command");
        };
        assert!(args.store);
    }

    #[test]
    fn parse_args_maps_commands_and_shared_device_flags() {
        assert_eq!(
            parse_args([
                "cargo-vescpkg",
                "loopback",
                "--device",
                "Floatwheel PintV",
                "--address",
                "AA:BB:CC:DD:EE:FF",
            ])
            .expect("loopback"),
            Command::Probe(DeviceArgs {
                device_name: Some("Floatwheel PintV".to_owned()),
                address: Some("AA:BB:CC:DD:EE:FF".to_owned()),
                port: None,
                usb: false,
            })
        );
        assert_eq!(
            parse_args([
                "cargo-vescpkg",
                "control-loop",
                "--device",
                "Floatwheel PintV",
            ])
            .expect("control-loop"),
            Command::ControlLoopProbe(DeviceArgs {
                device_name: Some("Floatwheel PintV".to_owned()),
                address: None,
                port: None,
                usb: false,
            })
        );
        assert_eq!(
            parse_args([
                "cargo-vescpkg",
                "control-loop-deploy",
                "-p",
                "vesc-example-control-loop-smoke",
                "--device",
                "Floatwheel PintV",
            ])
            .expect("control-loop-deploy"),
            Command::ControlLoopDeploy(DeployArgs {
                build: BuildArgs {
                    package: "vesc-example-control-loop-smoke".to_owned(),
                    manifest_path: None,
                    target: "thumbv7em-none-eabihf".to_owned(),
                    profile: "release".to_owned(),
                    features: None,
                    compression: PackageCompression::Zopfli,
                },
                device: DeviceArgs {
                    device_name: Some("Floatwheel PintV".to_owned()),
                    address: None,
                    port: None,
                    usb: false,
                },
                skip_qml: false,
                plain_progress: false,
            })
        );
        assert_eq!(
            parse_args([
                "cargo-vescpkg",
                "control-loop-deploy",
                "-p",
                "vesc-example-control-loop-smoke",
                "--skip-qml",
            ])
            .expect("control-loop-deploy skip-qml"),
            Command::ControlLoopDeploy(DeployArgs {
                build: BuildArgs {
                    package: "vesc-example-control-loop-smoke".to_owned(),
                    manifest_path: None,
                    target: "thumbv7em-none-eabihf".to_owned(),
                    profile: "release".to_owned(),
                    features: None,
                    compression: PackageCompression::Zopfli,
                },
                device: DeviceArgs {
                    device_name: None,
                    address: None,
                    port: None,
                    usb: false,
                },
                skip_qml: true,
                plain_progress: false,
            })
        );
    }

    #[test]
    fn parse_args_uses_clap_errors_for_invalid_commands() {
        assert_eq!(
            parse_args(["cargo-vescpkg"])
                .expect_err("missing subcommand")
                .kind(),
            clap::error::ErrorKind::DisplayHelpOnMissingArgumentOrSubcommand
        );
        assert_eq!(
            parse_args(["cargo-vescpkg", "spoon"])
                .expect_err("unknown subcommand")
                .kind(),
            clap::error::ErrorKind::InvalidSubcommand
        );
        assert_eq!(
            parse_args(["cargo-vescpkg", "erase-package", "--force"])
                .expect_err("unknown argument")
                .kind(),
            clap::error::ErrorKind::UnknownArgument
        );
    }

    #[test]
    fn parse_args_maps_probe_and_package_commands() {
        for flag in ["-o", "--output"] {
            assert_eq!(
                parse_args([
                    "cargo-vescpkg",
                    "package-pack",
                    "pkgdesc.qml",
                    flag,
                    "out/refloat.vescpkg",
                ])
                .expect("package pack"),
                Command::PackagePack(PackagePackArgs {
                    descriptor_path: "pkgdesc.qml".into(),
                    output: Some("out/refloat.vescpkg".into()),
                    reduce_lisp: false,
                    compression: PackageCompression::Zopfli,
                })
            );
        }
        assert_eq!(
            parse_args([
                "cargo-vescpkg",
                "package-pack",
                "pkgdesc.qml",
                "--reduce-lisp",
                "--compression",
                "fast",
            ])
            .expect("package pack reduce lisp"),
            Command::PackagePack(PackagePackArgs {
                descriptor_path: "pkgdesc.qml".into(),
                output: None,
                reduce_lisp: true,
                compression: PackageCompression::Fast,
            })
        );
        assert_eq!(
            parse_args([
                "cargo-vescpkg",
                "package-install",
                "foo.vescpkg",
                "--address",
                "AA:BB:CC:DD:EE:FF",
                "--skip-qml",
                "--compression",
                "fast",
            ])
            .expect("package install"),
            Command::PackageInstall(PackageInstallArgs {
                package_path: "foo.vescpkg".into(),
                device: DeviceArgs {
                    device_name: None,
                    address: Some("AA:BB:CC:DD:EE:FF".to_owned()),
                    port: None,
                    usb: false,
                },
                skip_qml: true,
                compression: PackageCompression::Fast,
                plain_progress: false,
            })
        );
        assert_eq!(
            parse_args([
                "cargo-vescpkg",
                "erase-package",
                "--device",
                "VESC BLE UART",
                "--no-preflight",
            ])
            .expect("erase package"),
            Command::ErasePackage(PackageEraseArgs {
                device: DeviceArgs {
                    device_name: Some("VESC BLE UART".to_owned()),
                    address: None,
                    port: None,
                    usb: false,
                },
                no_preflight: true,
                plain_progress: false,
            })
        );
    }

    #[test]
    fn parse_args_maps_deploy_package_and_device_flags() {
        assert_eq!(
            parse_args([
                "cargo-vescpkg",
                "deploy",
                "-p",
                "vesc-example-loopback",
                "--device",
                "VESC BLE UART",
            ])
            .expect("deploy package"),
            Command::Deploy(DeployArgs {
                build: BuildArgs {
                    package: "vesc-example-loopback".to_owned(),
                    manifest_path: None,
                    target: "thumbv7em-none-eabihf".to_owned(),
                    profile: "release".to_owned(),
                    features: None,
                    compression: PackageCompression::Zopfli,
                },
                device: DeviceArgs {
                    device_name: Some("VESC BLE UART".to_owned()),
                    address: None,
                    port: None,
                    usb: false,
                },
                skip_qml: false,
                plain_progress: false,
            })
        );
        assert_eq!(
            parse_args([
                "cargo-vescpkg",
                "deploy",
                "-p",
                "vesc-example-loopback",
                "--skip-qml",
                "--compression",
                "fast",
                "--plain-progress",
            ])
            .expect("deploy skip-qml"),
            Command::Deploy(DeployArgs {
                build: BuildArgs {
                    package: "vesc-example-loopback".to_owned(),
                    manifest_path: None,
                    target: "thumbv7em-none-eabihf".to_owned(),
                    profile: "release".to_owned(),
                    features: None,
                    compression: PackageCompression::Fast,
                },
                device: DeviceArgs {
                    device_name: None,
                    address: None,
                    port: None,
                    usb: false,
                },
                skip_qml: true,
                plain_progress: true,
            })
        );
        let Command::PackageInstall(install_plain) = parse_args([
            "cargo-vescpkg",
            "package-install",
            "foo.vescpkg",
            "--plain-progress",
        ])
        .expect("package-install --plain-progress") else {
            panic!("expected PackageInstall");
        };
        assert!(install_plain.plain_progress);
        let Command::ErasePackage(erase_plain) =
            parse_args(["cargo-vescpkg", "erase-package", "--plain-progress"])
                .expect("erase-package --plain-progress")
        else {
            panic!("expected ErasePackage");
        };
        assert!(erase_plain.plain_progress);
    }

    #[test]
    fn parse_args_maps_serial_port_and_usb_flags_and_rejects_ble_conflicts() {
        let Command::PackageInstall(install_port) = parse_args([
            "cargo-vescpkg",
            "package-install",
            "foo.vescpkg",
            "--port",
            "/dev/cu.usbmodem303",
        ])
        .expect("package-install with --port") else {
            panic!("expected PackageInstall");
        };
        assert_eq!(
            install_port.device.into_target(),
            super::loopback::LoopbackTarget::serial_port("/dev/cu.usbmodem303")
        );

        let Command::Deploy(deploy_usb) = parse_args([
            "cargo-vescpkg",
            "deploy",
            "-p",
            "vesc-example-loopback",
            "--usb",
        ])
        .expect("deploy with --usb") else {
            panic!("expected Deploy");
        };
        assert_eq!(
            deploy_usb.device.into_target(),
            super::loopback::LoopbackTarget::usb()
        );

        let Command::FobTrailConfig(trail_usb) =
            parse_args(["cargo-vescpkg", "fob-trail-config", "--usb"])
                .expect("fob-trail-config with --usb")
        else {
            panic!("expected FobTrailConfig");
        };
        assert!(trail_usb.device.usb);
        assert!(trail_usb.device.port.is_none());

        for conflicting in [
            vec![
                "cargo-vescpkg",
                "loopback",
                "--port",
                "/dev/cu.usbmodem303",
                "--usb",
            ],
            vec![
                "cargo-vescpkg",
                "loopback",
                "--port",
                "/dev/cu.usbmodem303",
                "--device",
                "VESC",
            ],
            vec![
                "cargo-vescpkg",
                "loopback",
                "--port",
                "/dev/cu.usbmodem303",
                "--address",
                "AA:BB",
            ],
            vec!["cargo-vescpkg", "loopback", "--usb", "--device", "VESC"],
            vec!["cargo-vescpkg", "loopback", "--usb", "--address", "AA:BB"],
        ] {
            assert_eq!(
                parse_args(conflicting)
                    .expect_err("serial selectors conflict with each other and BLE selectors")
                    .kind(),
                clap::error::ErrorKind::ArgumentConflict
            );
        }
        assert_eq!(
            super::format_target_summary(&super::loopback::LoopbackTarget::serial_port(
                "/dev/cu.usbmodem303"
            )),
            "port=/dev/cu.usbmodem303"
        );
        assert_eq!(
            super::format_target_summary(&super::loopback::LoopbackTarget::usb()),
            "transport=usb"
        );
        assert_eq!(
            super::format_target_summary(&super::loopback::LoopbackTarget::named(
                "Floatwheel PintV"
            )),
            "device=Floatwheel PintV service=vesc-loopback-service"
        );
    }

    #[test]
    fn parse_args_requires_a_package() {
        assert_eq!(
            parse_args(["cargo-vescpkg", "build"])
                .expect_err("missing package")
                .kind(),
            clap::error::ErrorKind::MissingRequiredArgument
        );
    }

    #[test]
    fn parse_args_and_patch_map_fob_trail_config_flags() {
        let Command::FobTrailConfig(args) = parse_args([
            "cargo-vescpkg",
            "fob-trail-config",
            "--mode",
            "observer-only",
            "--shadow-eval",
            "true",
            "--calibration-id",
            "12",
            "--k-a",
            "1.25",
            "--a-rr",
            "0.2",
        ])
        .expect("fob-trail-config args") else {
            panic!("expected FobTrailConfig command");
        };
        assert!(args.has_mutations());
        let patched = super::apply_trail_config_patch(
            float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
            &args,
        )
        .expect("valid patch");
        assert_eq!(
            patched.mode,
            float_out_boy_protocol::trail::TrailMode::ObserverOnly
        );
        assert!(patched.shadow_eval);
        assert_eq!(patched.calibration_id, 12);
        assert_eq!(patched.load_gain_up_deg_per_m_s2, 1.25);
        assert_eq!(patched.rolling_resistance_accel_m_s2, 0.2);

        let Command::FobTrailConfig(bad_args) =
            parse_args(["cargo-vescpkg", "fob-trail-config", "--mass-kg", "1000"])
                .expect("parsed bad mass arg")
        else {
            panic!("expected FobTrailConfig command");
        };
        assert!(
            super::apply_trail_config_patch(
                float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
                &bad_args
            )
            .is_err()
        );

        let Command::FobTrailConfig(seed_args) = parse_args([
            "cargo-vescpkg",
            "fob-trail-config",
            "--seed-ka-prior",
            "--wheel-diameter-m",
            "0.2921",
            "--motor-poles",
            "30",
            "--flux-linkage-wb",
            "0.027",
            "--mass-kg",
            "100",
        ])
        .expect("parsed seed ka args") else {
            panic!("expected FobTrailConfig command");
        };
        let seeded = super::apply_trail_config_patch(
            float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
            &seed_args,
        )
        .expect("valid seed ka prior");
        assert!((seeded.wheel_radius_m - 0.14605).abs() < 1e-5);
        assert!((seeded.torque_constant_nm_per_a - 0.6075).abs() < 1e-5);
        let ka_prior = seeded.torque_constant_nm_per_a / (seeded.wheel_radius_m * seeded.mass_kg);
        assert!((ka_prior - 0.041_595).abs() < 1e-5);

        let Command::FobTrailConfig(missing_diameter_args) = parse_args([
            "cargo-vescpkg",
            "fob-trail-config",
            "--seed-ka-prior",
            "--motor-poles",
            "30",
            "--flux-linkage-wb",
            "0.027",
            "--mass-kg",
            "100",
        ])
        .expect("parsed seed ka args without wheel diameter") else {
            panic!("expected FobTrailConfig command");
        };
        let err = super::apply_trail_config_patch(
            float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
            &missing_diameter_args,
        )
        .expect_err("omitting --wheel-diameter-m when wheel_radius_m is auto must error");
        assert!(err.contains("--wheel-diameter-m"), "unexpected err: {err}");

        let with_explicit_radius = super::apply_trail_config_patch(
            float_out_boy_protocol::trail::TrailConfigV1 {
                wheel_radius_m: 0.14605,
                ..float_out_boy_protocol::trail::TrailConfigV1::DEFAULT
            },
            &missing_diameter_args,
        )
        .expect("existing non-zero wheel_radius_m should allow omitting --wheel-diameter-m");
        assert!((with_explicit_radius.wheel_radius_m - 0.14605).abs() < 1e-5);
        assert!((with_explicit_radius.torque_constant_nm_per_a - 0.6075).abs() < 1e-5);

        let default_line = super::format_trail_config_summary(
            &float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
        );
        assert!(default_line.contains("wheel_radius_m=auto"));
        assert!(default_line.contains("torque_constant_nm_per_a=auto"));
        assert!(default_line.contains("k_a_prior_m_s2_per_a=0.000000"));
        assert!(!default_line.contains("inf") && !default_line.contains("NaN"));

        let auto_radius_explicit_kt_line =
            super::format_trail_config_summary(&float_out_boy_protocol::trail::TrailConfigV1 {
                torque_constant_nm_per_a: 0.6075,
                ..float_out_boy_protocol::trail::TrailConfigV1::DEFAULT
            });
        assert!(auto_radius_explicit_kt_line.contains("wheel_radius_m=auto"));
        assert!(auto_radius_explicit_kt_line.contains("k_a_prior_m_s2_per_a=0.000000"));
        assert!(
            !auto_radius_explicit_kt_line.contains("inf")
                && !auto_radius_explicit_kt_line.contains("NaN")
        );

        let seeded_line = super::format_trail_config_summary(&seeded);
        assert!(seeded_line.contains("wheel_radius_m=0.14605"));
        assert!(seeded_line.contains("k_a_prior_m_s2_per_a=0.041595"));
    }

    #[test]
    fn fob_trail_log_parses_and_writes_decoded_csv_with_u32_masks() {
        let Command::FobTrailLog(args) = parse_args([
            "cargo-vescpkg",
            "fob-trail-log",
            "trail.csv",
            "--samples",
            "50",
            "--interval-ms",
            "20",
        ])
        .expect("fob-trail-log args") else {
            panic!("expected FobTrailLog command");
        };
        assert_eq!(args.output, std::path::PathBuf::from("trail.csv"));
        assert_eq!(args.samples.get(), 50);
        assert_eq!(args.interval_ms.get(), 20);

        let info =
            float_out_boy_protocol::trail_telemetry::TrailSessionInfoV1::from_resolved_config(
                &float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
                float_out_boy_protocol::trail::WheelRadius::DEFAULT,
                float_out_boy_protocol::trail::TorqueConstant::DEFAULT,
            );
        let sample =
            float_out_boy_protocol::trail_telemetry::TrailTelemetryV1 {
                schema_version: 1,
                device_time_us: 20_000,
                imu_seq: 40,
                main_seq: 10,
                motor_sample_age_ms: 1,
                interval_sample_count: 10,
                mode: float_out_boy_protocol::trail::TrailMode::ObserverOnly,
                observer_valid: true,
                ride_state_raw: 0x0201,
                gate_mask: float_out_boy_protocol::trail_telemetry::TrailGateMask::from_bits(
                    0x8000_005F,
                ),
                limit_mask: float_out_boy_protocol::trail_telemetry::TrailLimitMask::from_bits(
                    0x8000_0001,
                ),
                latched_gate_mask:
                    float_out_boy_protocol::trail_telemetry::TrailGateMask::from_bits(0x8000_007F),
                latched_limit_mask:
                    float_out_boy_protocol::trail_telemetry::TrailLimitMask::from_bits(0x8000_0101),
                v_vesc_m_s: 3.5,
                gyro_axle_rad_s: 0.25,
                v_board_m_s: 3.46675,
                i_q_meas_a: 18.0,
                a_meas_board_m_s2: 0.1,
                a_free_board_m_s2: 1.5,
                a_load_m_s2: 1.4,
                s_v: 1.0,
                theta_load_active_deg: 0.0,
                theta_load_shadow_deg: -1.12,
                setpoint_active_deg: 0.5,
                setpoint_shadow_deg: -0.62,
                i_cmd_active_a: 12.0,
                i_cmd_shadow_a: 9.5,
                a_load_min_m_s2: -0.2,
                a_load_max_m_s2: 2.0,
                i_q_meas_min_a: 2.0,
                i_q_meas_max_a: 25.0,
                theta_load_peak_abs_deg: 1.12,
                experiments_valid_mask:
                    float_out_boy_protocol::trail_telemetry::TrailExperimentsMask::from_bits(
                        0x0000_005F,
                    ),
                accel_norm_g: 1.0,
                accel_norm_min_g: 0.92,
                f_z_world_mps2: 9.81,
                f_z_world_max_mps2: 11.4,
                slip_imu_mps2: 0.05,
                curvature_grad_rate: 0.12,
                pitch_aided_deg: 1.2,
                roll_aided_deg: -6.0,
                pitch_unaided_deg: 2.8,
                roll_unaided_deg: -3.2,
                rls_k_a_est: 0.095,
                rls_a_rr_est: 0.14,
                rls_k_v_est: 0.004,
                r_pack_ohm: 0.21,
                r_s_est_ohm: 0.045,
                foc_duty_pred: 0.22,
            };
        let report = super::deploy::FobTrailLogReport::new(
            crate::package_transport::FirmwareVersion::new(6, 5),
            info,
            vec![super::deploy::FobTrailLogSample::new(
                std::time::Duration::from_millis(20),
                sample,
            )],
        );
        let mut buf = Vec::new();
        super::write_fob_trail_log_csv(&mut buf, &report).expect("write CSV");
        let text = String::from_utf8(buf).expect("UTF-8 CSV");
        let mut lines = text.lines();
        let meta = lines.next().expect("metadata line");
        assert!(meta.starts_with("# schema_version=1 firmware=6.5 "));
        let header = lines.next().expect("header line");
        assert_eq!(header, super::TRAIL_LOG_CSV_HEADER);
        assert_eq!(header.split(',').count(), 49);
        let row = lines.next().expect("row line");
        assert_eq!(row.split(',').count(), 49);
        assert!(row.starts_with(
            "20,20000,40,10,1,10,1,1,513,0x8000005f,0x80000001,0x8000007f,0x80000101,"
        ));
        assert!(row.contains(",0x0000005f,"));
        assert!(!row.contains("-2147"));
    }

    #[test]
    fn fob_trail_dump_parses_decodes_page_and_writes_csv_with_bit31_masks() {
        let Command::FobTrailDump(args) = parse_args([
            "cargo-vescpkg",
            "fob-trail-dump",
            "ccm.csv",
            "--arm",
            "--decimation",
            "2",
            "--start",
        ])
        .expect("fob-trail-dump args") else {
            panic!("expected FobTrailDump command");
        };
        assert_eq!(args.output, std::path::PathBuf::from("ccm.csv"));
        assert!(args.arm);
        assert_eq!(args.decimation.map(std::num::NonZeroU8::get), Some(2));
        assert!(args.start);

        assert!(parse_args(["cargo-vescpkg", "fob-trail-dump", "--compact"]).is_err());
        assert!(parse_args(["cargo-vescpkg", "fob-trail-dump", "--start"]).is_err());
        assert!(parse_args(["cargo-vescpkg", "fob-trail-dump", "--decimation", "2"]).is_err());

        let sample = float_out_boy_protocol::trail_telemetry::TrailTuningSampleV1 {
            timestamp_ticks: 1000,
            mode: float_out_boy_protocol::trail::TrailMode::TrailFeel,
            observer_valid: true,
            gate_mask: float_out_boy_protocol::trail_telemetry::TrailGateMask::from_bits(
                0x8000_00DF,
            ),
            limit_mask: float_out_boy_protocol::trail_telemetry::TrailLimitMask::from_bits(
                0x8000_0305,
            ),
            v_board_m_s: 4.5,
            i_q_meas_a: 22.0,
            a_load_m_s2: 1.85,
            s_v: 0.99,
            theta_load_active_deg: -1.75,
            setpoint_active_deg: -1.4,
            setpoint_shadow_deg: 0.35,
            i_cmd_active_a: 25.0,
            i_cmd_shadow_a: 21.0,
        };
        let mut page = vec![101_u8, 43, 0, 0, 0, 7];
        page.extend_from_slice(&sample.encode());
        let (offset, decoded) =
            super::deploy::decode_trail_tuning_data_page(&page).expect("decoded page");
        assert_eq!(offset, 7);
        assert_eq!(decoded.len(), 1);
        assert_eq!(
            decoded[0].gate_mask,
            float_out_boy_protocol::trail_telemetry::TrailGateMask::from_bits(0x8000_00DF)
        );
        assert_eq!(
            decoded[0].limit_mask,
            float_out_boy_protocol::trail_telemetry::TrailLimitMask::from_bits(0x8000_0305)
        );

        let info =
            float_out_boy_protocol::trail_telemetry::TrailSessionInfoV1::from_resolved_config(
                &float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
                float_out_boy_protocol::trail::WheelRadius::DEFAULT,
                float_out_boy_protocol::trail::TorqueConstant::DEFAULT,
            );
        let hdr = float_out_boy_protocol::trail_telemetry::TrailTuningHeaderV1 {
            sample_count: 1,
            schema_version: 1,
            sample_size: 31,
            sample_rate_hz: 620,
            decimation: std::num::NonZeroU8::MIN,
        };
        let report = super::deploy::FobTrailDumpReport::new(
            crate::package_transport::FirmwareVersion::new(6, 5),
            info,
            hdr,
            decoded,
        );
        let mut buf = Vec::new();
        super::write_fob_trail_dump_csv(&mut buf, &report).expect("write CSV");
        let text = String::from_utf8(buf).expect("UTF-8 CSV");
        let mut lines = text.lines();
        let meta = lines.next().expect("metadata line");
        assert!(meta.contains("profile=TrailTuning sample_rate_hz=620 decimation=1"));
        assert!(meta.contains("download_calibration_id="));
        assert!(meta.contains("download_config_crc32=0x"));
        let header = lines.next().expect("header line");
        assert_eq!(header, super::TRAIL_DUMP_CSV_HEADER);
        assert_eq!(header.split(',').count(), 17);
        let row = lines.next().expect("row line");
        assert_eq!(row.split(',').count(), 17);
        assert!(row.starts_with("0,2,1,1,1,0x800000df,0x80000305,"));
        assert!(row.ends_with(",1000"));
    }

    #[test]
    fn fob_trail_config_exit_code_fails_on_reject_or_persistence_failure() {
        use float_out_boy_protocol::trail::TrailConfigAckStatus;

        assert_eq!(
            super::exit_code_for_trail_config_ack(None),
            std::process::ExitCode::SUCCESS
        );
        assert_eq!(
            super::exit_code_for_trail_config_ack(Some(TrailConfigAckStatus::AppliedAndPersisted)),
            std::process::ExitCode::SUCCESS
        );
        assert_eq!(
            super::exit_code_for_trail_config_ack(Some(TrailConfigAckStatus::AppliedInMemoryOnly)),
            std::process::ExitCode::SUCCESS
        );
        assert_ne!(
            super::exit_code_for_trail_config_ack(Some(
                TrailConfigAckStatus::RejectedInvalidPayload
            )),
            std::process::ExitCode::SUCCESS
        );
        assert_ne!(
            super::exit_code_for_trail_config_ack(Some(
                TrailConfigAckStatus::AppliedPersistenceFailed
            )),
            std::process::ExitCode::SUCCESS
        );
    }

    #[test]
    fn parse_args_supports_size_report_options() {
        let Command::SizeReport(args) = parse_args([
            "cargo-vescpkg",
            "size-report",
            "-p",
            "vesc-example-float-out-boy",
            "--build",
            "--compare",
            "upstream-refloat.vescpkg",
            "--top",
            "15",
            "--json",
        ])
        .expect("size-report flags parse") else {
            panic!("expected SizeReport command");
        };
        assert_eq!(args.package, "vesc-example-float-out-boy");
        assert!(args.build);
        assert_eq!(
            args.compare,
            Some(PathBuf::from("upstream-refloat.vescpkg"))
        );
        assert_eq!(args.top, 15);
        assert!(args.json);
        assert_eq!(args.compression, PackageCompression::Zopfli);

        let Command::SizeReport(fast_args) =
            parse_args(["cargo-vescpkg", "size-report", "--compression", "fast"])
                .expect("size-report fast compression parses")
        else {
            panic!("expected SizeReport command");
        };
        assert_eq!(fast_args.compression, PackageCompression::Fast);

        assert!(
            parse_args([
                "cargo-vescpkg",
                "size-report",
                "--build",
                "--elf",
                "foo.elf",
            ])
            .is_err(),
            "--build must conflict with --elf"
        );
        assert!(
            parse_args([
                "cargo-vescpkg",
                "size-report",
                "--features",
                "foo",
                "--vescpkg",
                "bar.vescpkg",
            ])
            .is_err(),
            "--features must conflict with --vescpkg"
        );
    }

    #[test]
    fn fob_trail_config_parses_and_patches_guard_flags() {
        let Command::FobTrailConfig(args) = parse_args([
            "cargo-vescpkg",
            "fob-trail-config",
            "--mode",
            "trail-feel",
            "--gains-enable",
            "true",
            "--unloaded-spinup-cap",
            "true",
            "--airborne-iq-cap",
            "true",
            "--early-hv-pushback",
            "true",
            "--aided-ahrs",
            "true",
            "--aided-ahrs-strength",
            "0.75",
            "--slip-tc",
            "true",
            "--slip-tc-threshold",
            "1.1",
            "--slip-tc-derate",
            "0.4",
            "--auto-calibrate-ka",
            "true",
            "--hv-margin-v",
            "3.5",
            "--ff-load-gain",
            "0.15",
            "--ff-hit-gain",
            "0.2",
        ])
        .expect("fob-trail-config flags parse") else {
            panic!("expected FobTrailConfig command");
        };
        assert!(args.has_mutations());
        let patched = super::apply_trail_config_patch(
            float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
            &args,
        )
        .expect("valid patched config");
        assert_eq!(
            patched.mode,
            float_out_boy_protocol::trail::TrailMode::TrailFeel
        );
        assert!(patched.gains_enable);
        assert!(patched.unloaded_spinup_cap_enable);
        assert!(patched.airborne_iq_cap_enable);
        assert!(patched.early_hv_pushback_enable);
        assert!(patched.aided_ahrs_enable);
        assert!((patched.aided_ahrs_strength - 0.75).abs() < 1e-6);
        assert!(patched.slip_tc_enable);
        assert!((patched.slip_tc_threshold_m_s2 - 1.1).abs() < 1e-6);
        assert!((patched.slip_tc_derate_max - 0.4).abs() < 1e-6);
        assert!(patched.auto_calibrate_ka_enable);
        assert!((patched.hv_margin_v - 3.5).abs() < 1e-6);
        assert!((patched.ff_load_gain - 0.15).abs() < 1e-6);
        assert!((patched.ff_hit_gain - 0.2).abs() < 1e-6);
    }

    #[test]
    fn fob_trail_config_preset_applies_before_overrides_and_prints_preset_name() {
        let Command::FobTrailConfig(args) = parse_args([
            "cargo-vescpkg",
            "fob-trail-config",
            "--preset",
            "trail",
            "--mass-kg",
            "98.0",
            "--load-gain-up",
            "2.1",
            "--load-gain-down",
            "0.6",
            "--load-bump-gain",
            "0.9",
            "--theta-load-max-up",
            "8.0",
            "--theta-load-max-down",
            "4.0",
            "--theta-load-reversal-boost",
            "2.2",
            "--load-speed-boost",
            "-0.2",
            "--load-steep-ramp",
            "0.45",
        ])
        .expect("fob-trail-config preset args parse") else {
            panic!("expected FobTrailConfig command");
        };
        assert!(args.has_mutations());

        let base = float_out_boy_protocol::trail::TrailConfigV1 {
            wheel_radius_m: 0.145,
            calibration_id: 77,
            ..float_out_boy_protocol::trail::TrailConfigV1::DEFAULT
        };
        let patched = super::apply_trail_config_patch(base, &args).expect("valid preset patch");
        assert!((patched.wheel_radius_m - 0.145).abs() < 1e-6);
        assert_eq!(patched.calibration_id, 77);
        assert!((patched.mass_kg - 98.0).abs() < 1e-6);
        assert!(patched.slip_tc_enable);
        assert!((patched.load_gain_up_deg_per_m_s2 - 2.1).abs() < 1e-6);
        assert!((patched.load_gain_down_deg_per_m_s2 - 0.6).abs() < 1e-6);
        assert!((patched.load_bump_gain_deg_per_m_s2 - 0.9).abs() < 1e-6);
        assert!((patched.theta_load_max_up_deg - 8.0).abs() < 1e-6);
        assert!((patched.theta_load_max_down_deg - 4.0).abs() < 1e-6);
        assert!((patched.theta_load_reversal_boost - 2.2).abs() < 1e-6);
        assert!((patched.load_speed_boost - (-0.2)).abs() < 1e-6);
        assert!((patched.load_steep_ramp - 0.45).abs() < 1e-6);
        let custom_summary = super::format_trail_config_summary(&patched);
        assert!(custom_summary.contains("preset=custom "));
        assert!(custom_summary.contains("load_bump_gain=0.9"));

        let Command::FobTrailConfig(pure_preset_args) =
            parse_args(["cargo-vescpkg", "fob-trail-config", "--preset", "snowboard"])
                .expect("pure preset parses")
        else {
            panic!("expected FobTrailConfig command");
        };
        let snowboard = super::apply_trail_config_patch(base, &pure_preset_args)
            .expect("pure preset applies cleanly");
        let snowboard_summary = super::format_trail_config_summary(&snowboard);
        assert!(snowboard_summary.contains("preset=snowboard "));

        // Verify --load-gain and --theta-load-max aliases work as documented.
        let Command::FobTrailConfig(alias_args) = parse_args([
            "cargo-vescpkg",
            "fob-trail-config",
            "--load-gain",
            "1.3",
            "--theta-load-max",
            "5.5",
        ])
        .expect("alias flags parse") else {
            panic!("expected FobTrailConfig command");
        };
        let aliased = super::apply_trail_config_patch(base, &alias_args).expect("alias patch");
        assert!((aliased.load_gain_up_deg_per_m_s2 - 1.3).abs() < 1e-6);
        assert!((aliased.theta_load_max_up_deg - 5.5).abs() < 1e-6);
    }

    #[test]
    fn qml_read_parses_flags_and_extracts_tab_title() {
        let Command::QmlRead(args) = parse_args([
            "cargo-vescpkg",
            "qml-read",
            "--vescpkg",
            "Float-Out-Boy-0.1.0.vescpkg",
            "-o",
            "dump.qml",
        ])
        .expect("qml-read flags parse") else {
            panic!("expected QmlRead command");
        };
        assert_eq!(
            args.vescpkg,
            Some(PathBuf::from("Float-Out-Boy-0.1.0.vescpkg"))
        );
        assert_eq!(args.output, Some(PathBuf::from("dump.qml")));
        assert_eq!(
            deploy::extract_qml_tab_title(
                "Item{id:mainItem\nproperty string tabTitle:\"Float Out Boy\"\n}"
            ),
            Some("Float Out Boy".to_owned())
        );
        assert_eq!(
            deploy::extract_qml_tab_title(
                "// tabTitle is shown below\n/* property string tabTitle: \"ignored\" */\nItem {\n  property string otherTabTitle: \"nope\"\n  property string tabTitle: \"Float \\\"Out\\\" Boy\"\n}"
            ),
            Some("Float \"Out\" Boy".to_owned())
        );
        assert_eq!(
            deploy::extract_qml_tab_title("// property string tabTitle: \"only in comment\""),
            None
        );
        assert_eq!(
            deploy::extract_qml_tab_title(
                "Item {\n  var s = cond ? tabTitle : \"Fallback\";\n  var r = /[']/;\n  var u = `café`;\n  property string tabTitle: \"Real Title\"\n}"
            ),
            Some("Real Title".to_owned())
        );

        let dir = tempfile::tempdir().expect("temp dir");
        let pkg = dir.path().join("Float-Out-Boy.vescpkg");
        let other = dir.path().join("dump.qml");
        let hardlink = dir.path().join("pkg-hardlink.vescpkg");
        std::fs::write(&pkg, b"vescpkg").expect("write pkg");
        std::fs::hard_link(&pkg, &hardlink).expect("create hard link");
        assert!(super::validate_qml_read_paths(Some(&pkg), Some(&pkg)).is_err());
        assert!(super::validate_qml_read_paths(Some(&hardlink), Some(&pkg)).is_err());
        #[cfg(unix)]
        {
            let symlink = dir.path().join("pkg-symlink.vescpkg");
            std::os::unix::fs::symlink(&pkg, &symlink).expect("create symlink");
            assert!(super::validate_qml_read_paths(Some(&symlink), Some(&pkg)).is_err());
        }
        assert!(super::validate_qml_read_paths(Some(&other), Some(&pkg)).is_ok());

        // Atomic write must replace symlink/hardlink directory entries rather than truncating `pkg`.
        let alias_target = dir.path().join("alias-out.qml");
        std::fs::hard_link(&pkg, &alias_target).expect("create alias hard link");
        super::write_file_atomically(&alias_target, b"Item {}").expect("atomic write");
        assert_eq!(std::fs::read(&pkg).expect("read pkg"), b"vescpkg");
        assert_eq!(
            std::fs::read(&alias_target).expect("read output"),
            b"Item {}"
        );
        #[cfg(unix)]
        {
            let sym_out = dir.path().join("sym-out.qml");
            std::os::unix::fs::symlink(&pkg, &sym_out).expect("create alias symlink");
            super::write_file_atomically(&sym_out, b"Item { id: x }")
                .expect("atomic symlink write");
            assert_eq!(
                std::fs::read(&pkg).expect("read pkg after symlink write"),
                b"vescpkg"
            );
            assert_eq!(
                std::fs::read(&sym_out).expect("read sym output"),
                b"Item { id: x }"
            );
        }

        assert_eq!(super::first_byte_mismatch(b"abc", b"abc"), None);
        assert_eq!(
            super::first_byte_mismatch(b"abc", b"axc"),
            Some((1, Some(b'b'), Some(b'x')))
        );
        assert_eq!(
            super::first_byte_mismatch(b"ab", b"abc"),
            Some((2, None, Some(b'c')))
        );
    }

    #[test]
    fn fob_contact_log_parses_writes_csv_and_summarizes_episodes() {
        use float_out_boy_protocol::trail_telemetry::{
            ContactFlags, ContactRegime, TrailContactTelemetryV1, TrailSessionInfoV1,
        };

        let Command::FobContactLog(args) = parse_args([
            "cargo-vescpkg",
            "fob-contact-log",
            "contact.csv",
            "--samples",
            "60",
            "--interval-ms",
            "250",
        ])
        .expect("fob-contact-log args") else {
            panic!("expected FobContactLog command");
        };
        assert_eq!(args.output, std::path::PathBuf::from("contact.csv"));
        assert_eq!(args.samples.get(), 60);
        assert_eq!(args.interval_ms.get(), 250);

        let info = TrailSessionInfoV1::from_resolved_config(
            &float_out_boy_protocol::trail::TrailConfigV1::DEFAULT,
            float_out_boy_protocol::trail::WheelRadius::DEFAULT,
            float_out_boy_protocol::trail::TorqueConstant::DEFAULT,
        );
        let p1 = TrailContactTelemetryV1 {
            schema_version: 1,
            device_time_us: 1_000_000,
            interval_sample_count: 125,
            reset_generation: 1,
            regime_latest: ContactRegime::ObstacleContact,
            valid_latest: true,
            flags_latest: ContactFlags::IMPACT_HORIZONTAL | ContactFlags::OBSTACLE_BLOCKED,
            flags_latched: ContactFlags::IMPACT_HORIZONTAL | ContactFlags::OBSTACLE_BLOCKED,
            normal_load_g_latest: 1.12,
            obstacle_memory_latest: 0.75,
            traction_coupling_min: 0.91,
            runaway_spin_max: 0.04,
            obstacle_contact_max: 0.88,
            admittance_excess_max_mps2: 2.1,
            slip_med_max_mps2: 0.35,
            kinematics_aid_trust_latest: 0.82,
            apparent_mass_ratio_latest: 1.05,
            unloaded_spin_episodes: 0,
            airborne_episodes: 0,
            obstacle_episodes_total: 1,
            obstacle_episodes_ge_80ms: 1,
            obstacle_max_episode_ms: 96,
            unloaded_spin_max_episode_ms: 0,
        };
        let p2 = TrailContactTelemetryV1 {
            device_time_us: 1_250_000,
            interval_sample_count: 100,
            reset_generation: 2,
            regime_latest: ContactRegime::Grounded,
            valid_latest: true,
            flags_latest: ContactFlags::EMPTY,
            flags_latched: ContactFlags::RUNAWAY_SPIN,
            unloaded_spin_episodes: 1,
            airborne_episodes: 2,
            obstacle_episodes_total: 1,
            obstacle_episodes_ge_80ms: 0,
            obstacle_max_episode_ms: 40,
            unloaded_spin_max_episode_ms: 32,
            ..TrailContactTelemetryV1::DEFAULT
        };
        let report = super::deploy::FobContactLogReport::new(
            crate::package_transport::FirmwareVersion::new(7, 0),
            info,
            vec![
                super::deploy::FobContactLogSample::new(Duration::from_millis(250), p1),
                super::deploy::FobContactLogSample::new(Duration::from_millis(500), p2),
            ],
        );
        let summary = super::summarize_contact_log_episodes(report.samples());
        assert_eq!(summary.total_samples, 225);
        assert_eq!(summary.unloaded_spin_episodes, 1);
        assert_eq!(summary.airborne_episodes, 2);
        assert_eq!(summary.obstacle_episodes_total, 2);
        assert_eq!(summary.obstacle_episodes_ge_80ms, 1);
        assert_eq!(summary.obstacle_max_episode_ms, 96);
        assert_eq!(summary.unloaded_spin_max_episode_ms, 32);
        assert_eq!(summary.reset_count, 1);
        assert_eq!(summary.last_reset_generation, 2);

        let mut buf = Vec::new();
        super::write_fob_contact_log_csv(&mut buf, &report).expect("write contact CSV");
        let text = String::from_utf8(buf).expect("UTF-8 CSV");
        let mut lines = text.lines();
        let meta = lines.next().expect("metadata line");
        assert!(meta.starts_with("# command=48 firmware=7.0 "));
        let header = lines.next().expect("header line");
        assert_eq!(header, super::CONTACT_LOG_CSV_HEADER);
        assert_eq!(header.split(',').count(), 23);
        let row1 = lines.next().expect("row 1");
        assert_eq!(row1.split(',').count(), 23);
        assert!(row1.starts_with("250,1000000,125,1,6,1,0x0014,0x0014,"));
        let row2 = lines.next().expect("row 2");
        assert_eq!(row2.split(',').count(), 23);
        assert!(row2.contains(",NaN,NaN,"));

        // Verify incremental streaming sink matches write_fob_contact_log_csv byte-for-byte
        // and ContactLogEpisodeSummary::push_sample matches summarize_contact_log_episodes.
        let streamed_buf = Vec::new();
        let mut sink = super::ContactLogCsvSink::start(
            streamed_buf,
            report.firmware_version(),
            report.session_info(),
            &report.samples()[0],
        )
        .expect("start streaming sink");
        for sample in &report.samples()[1..] {
            sink.push_sample(sample).expect("push streaming sample");
        }
        assert_eq!(sink.summary, summary);
        assert_eq!(String::from_utf8(sink.writer).expect("UTF-8"), text);
    }

    #[test]
    fn fob_contact_dump_parses_flags_decodes_pages_and_encodes_ccm_and_csv() {
        use float_out_boy_protocol::trail::{ConfigCrc32, TrailConfigV1, TrailMode};
        use float_out_boy_protocol::trail_telemetry::{
            ContactFlags, TRAIL_CONTACT_HEADER_BYTES, TRAIL_CONTACT_SAMPLE_BYTES,
            TrailContactHeaderV1, TrailContactSampleFlags, TrailContactSampleV1,
            TrailSessionInfoV1,
        };

        let Command::FobContactDump(arm_args) = parse_args([
            "cargo-vescpkg",
            "fob-contact-dump",
            "--arm",
            "--start",
            "--trigger-flags",
            "impact-horizontal,obstacle_blocked,runaway-spin",
            "--trigger-holdoff-ms",
            "750",
        ])
        .expect("fob-contact-dump --arm args") else {
            panic!("expected FobContactDump command");
        };
        assert!(arm_args.arm);
        assert!(arm_args.start);
        assert_eq!(arm_args.trigger_holdoff_ms, 750);
        let parsed_mask = super::parse_contact_flags(
            arm_args
                .trigger_flags
                .as_deref()
                .expect("trigger flags string"),
        )
        .expect("valid flag names");
        assert_eq!(
            parsed_mask,
            ContactFlags::IMPACT_HORIZONTAL
                | ContactFlags::OBSTACLE_BLOCKED
                | ContactFlags::RUNAWAY_SPIN
        );
        assert_eq!(
            super::parse_contact_flags("0x0014").expect("hex mask"),
            ContactFlags::IMPACT_HORIZONTAL | ContactFlags::OBSTACLE_BLOCKED
        );
        assert!(super::parse_contact_flags("bogus_flag").is_err());

        let Command::FobContactDump(dl_args) = parse_args([
            "cargo-vescpkg",
            "fob-contact-dump",
            "curb.ccm",
            "--stop",
            "--csv",
            "curb.csv",
        ])
        .expect("fob-contact-dump download args") else {
            panic!("expected FobContactDump download command");
        };
        assert!(dl_args.stop);
        assert_eq!(dl_args.output, std::path::PathBuf::from("curb.ccm"));
        assert_eq!(dl_args.csv, Some(std::path::PathBuf::from("curb.csv")));
        assert!(parse_args(["cargo-vescpkg", "fob-contact-dump", "--arm", "--stop"]).is_err());
        assert!(parse_args(["cargo-vescpkg", "fob-contact-dump", "--start"]).is_err());
        assert!(parse_args(["cargo-vescpkg", "fob-contact-dump", "--compact"]).is_err());

        let s1 = TrailContactSampleV1 {
            ts_us: 2_000,
            seq: 1,
            dt_us: 2_000,
            flags: TrailContactSampleFlags::ELIGIBLE
                | TrailContactSampleFlags::OBSERVER_VALID
                | TrailContactSampleFlags::IMU_VALID,
            a_free_raw_m_s2: Some(1.25),
            accel_g: [0.0, 0.0, 1.0],
            gyro_rad_s: [0.0, 0.0, 0.0],
            quat_wxyz: Some([1.0, 0.0, 0.0, 0.0]),
            v_vesc_m_s: 3.0,
            i_q_meas_a: 12.0,
            propulsion_gain_m_s2_per_a: Some(0.054),
            r_slow_m_s2: Some(0.1),
            latched: None,
            landing_fallback: None,
            held_dir: 1.0,
        };
        let encoded = s1.encode();
        let mut page = vec![101_u8, 43, 0, 0, 0, 4];
        page.extend_from_slice(&encoded);
        let (offset, raw_bytes, decoded) =
            super::deploy::decode_trail_contact_data_page(&page).expect("decodes 54 B page");
        assert_eq!(offset, 4);
        assert_eq!(raw_bytes.len(), TRAIL_CONTACT_SAMPLE_BYTES);
        assert_eq!(decoded.len(), 1);
        assert_eq!(decoded[0].ts_us, 2_000);
        assert!(
            super::deploy::decode_trail_contact_data_page(&[101, 43, 0, 0, 0, 0, 1, 2]).is_err()
        );

        let hdr = TrailContactHeaderV1 {
            sample_count: 1,
            schema_version: 1,
            sample_size: 54,
            sample_rate_hz: 500,
            decimation: 1,
            config_crc32: ConfigCrc32::from_raw(0x1234_5678),
            wheel_radius_m: 0.135,
            rho_body_m: [-0.22, 0.0, 0.05],
            trail_mode: TrailMode::ObserverOnly,
        };
        let info = TrailSessionInfoV1::from_resolved_config(
            &TrailConfigV1::DEFAULT,
            float_out_boy_protocol::trail::WheelRadius::DEFAULT,
            float_out_boy_protocol::trail::TorqueConstant::DEFAULT,
        );
        let dump = super::deploy::FobContactDumpReport::new(
            crate::package_transport::FirmwareVersion::new(7, 0),
            info,
            hdr,
            raw_bytes,
            decoded,
        );
        let ccm = dump.encode_ccm_bytes();
        assert_eq!(
            ccm.len(),
            TRAIL_CONTACT_HEADER_BYTES + TRAIL_CONTACT_SAMPLE_BYTES
        );
        assert_eq!(
            TrailContactHeaderV1::decode_response(&ccm[..TRAIL_CONTACT_HEADER_BYTES]),
            Ok(hdr)
        );
        assert!(TrailContactSampleV1::decode(&ccm[TRAIL_CONTACT_HEADER_BYTES..]).is_ok());

        let mut csv_buf = Vec::new();
        super::write_fob_contact_dump_csv(&mut csv_buf, &dump).expect("write dump CSV");
        let csv_text = String::from_utf8(csv_buf).expect("UTF-8 dump CSV");
        let mut lines = csv_text.lines();
        let meta = lines.next().expect("meta line");
        assert!(meta.contains("profile=TrailContactInput sample_size=54 sample_rate_hz=500"));
        assert_eq!(lines.next(), Some(super::CONTACT_DUMP_CSV_HEADER));
        let row = lines.next().expect("sample row");
        assert_eq!(
            row.split(',').count(),
            super::CONTACT_DUMP_CSV_HEADER.split(',').count()
        );
    }
}
