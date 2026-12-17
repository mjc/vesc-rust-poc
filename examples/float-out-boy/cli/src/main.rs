//! Float Out Boy companion command line interface.

use std::num::NonZeroU16;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Duration;

use clap::{Args, Parser, Subcommand};
use vescpkg_client::{DeviceArgs, DeviceTarget};
use vescpkg_fob::FobError;

#[derive(Debug, Parser)]
#[command(name = "vescpkg-fob", about = "Float Out Boy companion tools")]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Capture realtime Float Out Boy command 31 responses from current firmware.
    Log(LogArgs),
    /// Commands for historical Trail Feel and Contact firmware protocols.
    #[command(subcommand, name = "historical")]
    Historical(HistoricalCommand),
    /// Legacy forwarding alias for `historical trail-config`.
    #[command(hide = true, name = "trail-config")]
    TrailConfig(historical::TrailConfigArgs),
    /// Legacy forwarding alias for `historical trail-log`.
    #[command(hide = true, name = "trail-log")]
    TrailLog(historical::CaptureArgs),
    /// Legacy forwarding alias for `historical trail-dump`.
    #[command(hide = true, name = "trail-dump")]
    TrailDump(historical::DumpArgs),
    /// Legacy forwarding alias for `historical contact-log`.
    #[command(hide = true, name = "contact-log")]
    ContactLog(historical::CaptureArgs),
    /// Legacy forwarding alias for `historical contact-dump`.
    #[command(hide = true, name = "contact-dump")]
    ContactDump(historical::DumpArgs),
    /// Replay historical contact captures offline.
    ContactReplay(OfflineArgs),
    /// Score historical contact CSV logs offline.
    ContactScore(OfflineArgs),
}

#[derive(Debug, Args)]
struct LogArgs {
    /// Number of responses to capture.
    #[arg(long, default_value = "100")]
    samples: u16,
    /// Delay between requests in milliseconds.
    #[arg(long, default_value = "100")]
    interval_ms: u16,
    /// Optional CSV output path. CSV is written to stdout when omitted.
    output: Option<PathBuf>,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct LogRequest {
    samples: NonZeroU16,
    interval: Duration,
    output: Option<PathBuf>,
    target: DeviceTarget,
}

impl LogArgs {
    fn try_into_request(self) -> Result<LogRequest, FobError> {
        let samples = NonZeroU16::new(self.samples)
            .ok_or_else(|| FobError::invalid_input("--samples must be greater than zero"))?;
        let target = self
            .device
            .try_into_target()
            .map_err(FobError::DeviceTarget)?;
        Ok(LogRequest {
            samples,
            interval: Duration::from_millis(u64::from(self.interval_ms)),
            output: self.output,
            target,
        })
    }
}

#[derive(Debug, Args)]
struct OfflineArgs {
    #[arg(required = true, trailing_var_arg = true, allow_hyphen_values = true)]
    args: Vec<String>,
}

#[derive(Debug, Subcommand)]
enum HistoricalCommand {
    /// Read or update Trail Feel configuration on historical firmware.
    TrailConfig(historical::TrailConfigArgs),
    /// Capture decoded historical Trail Feel telemetry to CSV.
    TrailLog(historical::CaptureArgs),
    /// Arm or download the historical `TrailTuning` recorder.
    TrailDump(historical::DumpArgs),
    /// Capture command 48 historical Contact telemetry to CSV.
    ContactLog(historical::CaptureArgs),
    /// Arm or download the historical Contact recorder.
    ContactDump(historical::DumpArgs),
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    match cli.command {
        Command::Log(args) => run_log(args),
        Command::Historical(command) => historical::run(command),
        Command::TrailConfig(args) => historical::run(HistoricalCommand::TrailConfig(args)),
        Command::TrailLog(args) => historical::run(HistoricalCommand::TrailLog(args)),
        Command::TrailDump(args) => historical::run(HistoricalCommand::TrailDump(args)),
        Command::ContactLog(args) => historical::run(HistoricalCommand::ContactLog(args)),
        Command::ContactDump(args) => historical::run(HistoricalCommand::ContactDump(args)),
        Command::ContactReplay(args) => {
            run_offline(vescpkg_fob::contact_replay::run_fob_contact_replay, &args)
        }
        Command::ContactScore(args) => {
            run_offline(vescpkg_fob::contact_score::run_fob_contact_score, &args)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Cli, Command};
    use clap::{CommandFactory, Parser};

    #[test]
    fn historical_commands_and_legacy_aliases_parse() {
        for args in [
            vec!["vescpkg-fob", "historical", "trail-config"],
            vec![
                "vescpkg-fob",
                "historical",
                "trail-config",
                "--preset",
                "snowboard",
                "--reset-defaults",
                "--seed-ka-prior",
                "--motor-poles",
                "14",
                "--flux-linkage-wb",
                "0.002",
            ],
            vec!["vescpkg-fob", "trail-config"],
            vec!["vescpkg-fob", "historical", "trail-log"],
            vec!["vescpkg-fob", "trail-log"],
            vec!["vescpkg-fob", "historical", "trail-dump", "--arm"],
            vec!["vescpkg-fob", "trail-dump", "--arm"],
            vec!["vescpkg-fob", "historical", "contact-log"],
            vec!["vescpkg-fob", "contact-log"],
            vec!["vescpkg-fob", "historical", "contact-dump"],
            vec![
                "vescpkg-fob",
                "historical",
                "contact-dump",
                "--csv",
                "contact.csv",
                "--trigger-flags",
                "IMPACT_VERTICAL",
                "--trigger-holdoff-ms",
                "400",
            ],
            vec!["vescpkg-fob", "contact-dump"],
        ] {
            assert!(Cli::try_parse_from(args).is_ok());
        }
        let cli = Cli::command();
        for name in [
            "trail-config",
            "trail-log",
            "trail-dump",
            "contact-log",
            "contact-dump",
        ] {
            assert!(
                cli.find_subcommand(name)
                    .is_some_and(clap::Command::is_hide_set)
            );
        }
        assert!(matches!(
            Cli::try_parse_from(["vescpkg-fob", "contact-dump"])
                .unwrap()
                .command,
            Command::ContactDump(_)
        ));
    }

    #[test]
    fn historical_trail_config_accepts_full_legacy_flag_set() {
        let args = [
            "vescpkg-fob",
            "historical",
            "trail-config",
            "--preset",
            "trail",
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
            "0.7",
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
            "--calibration-id",
            "12",
            "--wheel-radius-m",
            "0.14",
            "--mass-kg",
            "90",
            "--torque-constant",
            "0.6",
            "--a-rr",
            "0.2",
            "--aero-drag",
            "0.01",
            "--tau-s",
            "0.2",
            "--load-gain-up",
            "1.2",
            "--load-gain-down",
            "0.6",
            "--load-bump-gain",
            "0.9",
            "--k-v",
            "0.1",
            "--deadband",
            "0.2",
            "--theta-load-max-up",
            "8",
            "--theta-load-max-down",
            "4",
            "--rate-deg-s",
            "12",
            "--release-rate-deg-s",
            "20",
            "--theta-load-reversal-boost",
            "2",
            "--load-speed-boost",
            "0.2",
            "--load-steep-ramp",
            "0.4",
            "--min-speed-m-s",
            "1",
            "--wheel-diameter-m",
            "0.28",
            "--motor-poles",
            "14",
            "--gear-ratio",
            "1",
            "--flux-linkage-wb",
            "0.002",
            "--seed-ka-prior",
            "--reset-defaults",
        ];
        assert!(Cli::try_parse_from(args).is_ok());
    }
}

fn run_offline(run: fn(&[String]) -> Result<(), crate::FobError>, args: &OfflineArgs) -> ExitCode {
    match run(&args.args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("vescpkg-fob error: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run_log(args: LogArgs) -> ExitCode {
    let result = (|| -> Result<(), FobError> {
        let request = args.try_into_request()?;
        let report = vescpkg_fob::realtime::capture(
            &request.target,
            usize::from(request.samples.get()),
            request.interval,
        )?;
        vescpkg_fob::realtime::write_csv(request.output.as_deref(), &report)
    })();
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("FOB log failed: {error}");
            ExitCode::FAILURE
        }
    }
}

#[path = "historical.rs"]
mod historical;
