//! Clap command-line parser for `vescpkg-keel`.

use std::path::PathBuf;

use clap::{Args, Parser, Subcommand, ValueEnum};
pub use vescpkg_client::DeviceArgs;

/// Top-level `vescpkg-keel` CLI arguments.
#[derive(Debug, Parser)]
#[command(
    name = "vescpkg-keel",
    bin_name = "vescpkg-keel",
    about = "Keel balance companion CLI",
    arg_required_else_help = true
)]
pub struct Cli {
    /// Selected Keel subcommand.
    #[command(subcommand)]
    pub command: Command,
}

/// Supported `vescpkg-keel` subcommands.
#[derive(Debug, Clone, PartialEq, Subcommand)]
pub enum Command {
    /// Read live Keel status and diagnostics.
    Status(StatusArgs),
    /// Read or update Keel configuration and persistence state.
    Config(ConfigArgs),
    /// Download and export a frozen Keel trace capture to CSV.
    Trace(TraceArgs),
    /// Align an archived v2 trace CSV without opening a device.
    TraceAlign(TraceAlignArgs),
    /// Summarize an archived Keel trace and optional VESC motion log offline.
    TraceRundown(TraceRundownArgs),
    /// Read Keel control-loop timing diagnostics.
    Timing(TimingArgs),
}

impl Command {
    /// Return the shared device route flags for this subcommand.
    #[must_use]
    pub const fn device(&self) -> Option<&DeviceArgs> {
        match self {
            Self::Status(args) => Some(&args.device),
            Self::Config(args) => Some(&args.device),
            Self::Trace(args) => Some(&args.device),
            Self::TraceAlign(_) | Self::TraceRundown(_) => None,
            Self::Timing(args) => Some(&args.device),
        }
    }
}

/// Arguments for offline trace alignment.
#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub struct TraceAlignArgs {
    /// Input trace CSV.
    pub input: PathBuf,
}

/// Arguments for an offline rundown report.
#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub struct TraceRundownArgs {
    /// Input trace CSV.
    pub input: PathBuf,
    /// Optional motion CSV from the same session.
    #[arg(long)]
    pub motion: Option<PathBuf>,
    /// Emit machine-readable JSON instead of human-readable text.
    #[arg(long)]
    pub json: bool,
}

/// Arguments for `vescpkg-keel status`.
#[derive(Debug, Clone, Default, PartialEq, Eq, Args)]
pub struct StatusArgs {
    /// Emit machine-readable JSON instead of human-readable text.
    #[arg(long)]
    pub json: bool,
    /// Target device route.
    #[command(flatten)]
    pub device: DeviceArgs,
}

/// Equilibrium algorithm option for `vescpkg-keel config --eq-mode`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum CliEquilibriumMode {
    /// Physics-based sustaining torque estimate (`0`).
    Physical,
    /// Integral-load equilibrium estimate (`1`).
    Integral,
}

impl CliEquilibriumMode {
    /// Canonical lowercase CLI/JSON name.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Physical => "physical",
            Self::Integral => "integral",
        }
    }
}

impl From<CliEquilibriumMode> for keel_protocol::EquilibriumMode {
    fn from(mode: CliEquilibriumMode) -> Self {
        match mode {
            CliEquilibriumMode::Physical => Self::Physical,
            CliEquilibriumMode::Integral => Self::Integral,
        }
    }
}

/// Arguments for `vescpkg-keel config`.
#[derive(Debug, Clone, Default, PartialEq, Args)]
pub struct ConfigArgs {
    /// Wheel radius in meters.
    #[arg(long)]
    pub radius_m: Option<f32>,
    /// Motor torque constant in N*m/A.
    #[arg(long)]
    pub kt: Option<f32>,
    /// Total rider + board mass in kilograms.
    #[arg(long)]
    pub mass_kg: Option<f32>,
    /// Wheel rotational inertia in kg*m^2.
    #[arg(long)]
    pub wheel_inertia: Option<f32>,
    /// Posture gain in degrees per unit grade.
    #[arg(long, allow_hyphen_values = true)]
    pub posture_gain: Option<f32>,
    /// Maximum drive current in amps.
    #[arg(long)]
    pub drive_a: Option<f32>,
    /// Maximum brake current in amps.
    #[arg(long)]
    pub brake_a: Option<f32>,
    /// Maximum battery discharge current in amps.
    #[arg(long)]
    pub discharge_a: Option<f32>,
    /// Maximum battery charge/regen current in amps.
    #[arg(long)]
    pub charge_a: Option<f32>,
    /// Minimum battery voltage cutoff in volts.
    #[arg(long)]
    pub min_v: Option<f32>,
    /// Maximum battery voltage cutoff in volts.
    #[arg(long)]
    pub max_v: Option<f32>,
    /// Motor magnetic pole pairs.
    #[arg(long)]
    pub pole_pairs: Option<u16>,
    /// Equilibrium estimation algorithm.
    #[arg(long, value_enum)]
    pub eq_mode: Option<CliEquilibriumMode>,
    /// Emit machine-readable JSON instead of human-readable text.
    #[arg(long)]
    pub json: bool,
    /// Target device route.
    #[command(flatten)]
    pub device: DeviceArgs,
}

/// Arguments for `vescpkg-keel trace`.
#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub struct TraceArgs {
    /// Output CSV file path.
    #[arg(long, default_value = "keel-trace.csv")]
    pub output: PathBuf,
    /// Acknowledge the snapshot and resume passive trace capture after export.
    #[arg(long)]
    pub resume: bool,
    /// Fetch target pages and export aligned time/target columns.
    #[arg(long)]
    pub aligned: bool,
    /// Emit machine-readable JSON summary to stdout after writing the CSV.
    #[arg(long)]
    pub json: bool,
    /// Target device route.
    #[command(flatten)]
    pub device: DeviceArgs,
}

impl Default for TraceArgs {
    fn default() -> Self {
        Self {
            output: PathBuf::from("keel-trace.csv"),
            resume: false,
            aligned: false,
            json: false,
            device: DeviceArgs::default(),
        }
    }
}

/// Arguments for `vescpkg-keel timing`.
#[derive(Debug, Clone, Default, PartialEq, Eq, Args)]
pub struct TimingArgs {
    /// Emit machine-readable JSON instead of human-readable text.
    #[arg(long)]
    pub json: bool,
    /// Target device route.
    #[command(flatten)]
    pub device: DeviceArgs,
}

/// Parse CLI arguments into a [`Command`].
///
/// # Errors
///
/// Returns `clap::Error` when arguments fail validation or help/version is requested.
pub fn parse_args<I, S>(args: I) -> Result<Command, clap::Error>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let owned: Vec<String> = args.into_iter().map(|s| s.as_ref().to_owned()).collect();
    Cli::try_parse_from(owned).map(|cli| cli.command)
}
