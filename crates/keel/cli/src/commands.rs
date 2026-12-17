//! Subcommand execution handlers for `vescpkg-keel`.

use std::fmt;
use std::io::Write;
use std::path::PathBuf;

use keel_trace::TraceError;
use serde_json::json;

use crate::cli::{
    Command, ConfigArgs, StatusArgs, TimingArgs, TraceAlignArgs, TraceArgs, TraceRundownArgs,
};
use crate::protocol::{
    Config, ConfigOpcode, EmptyRequest, PersistenceDurability, PersistenceReadback,
    ProtocolDecodeError, TransportError, config_persistence_readback, decode_config,
    decode_diagnostics, decode_status, decode_timing, empty_request, encode_config_write,
    format_status, format_timing,
};
use crate::rundown::RundownError;
use crate::trace::{TraceDownloadError, download_and_save_aligned_trace, download_and_save_trace};

pub use crate::protocol::KeelExchange;

/// Typed error returned by `vescpkg-keel` command execution.
#[derive(Debug)]
pub enum KeelCliError {
    /// Transport or device session failure.
    Transport(TransportError),
    /// Protocol packet decoding or boundary validation failure.
    Protocol(ProtocolDecodeError),
    /// Live trace download, alignment, or export failure.
    Trace(TraceDownloadError),
    /// Offline trace CSV parsing, alignment, or encoding failure.
    TraceCodec(TraceError),
    /// Offline trace rundown analysis or reporting failure.
    Rundown(RundownError),
    /// File or stream I/O failure.
    Io {
        /// Associated file path, when applicable.
        path: Option<PathBuf>,
        /// Underlying I/O error.
        source: std::io::Error,
    },
    /// JSON serialization failure.
    Json(serde_json::Error),
    /// Firmware rejected a configuration read request.
    ConfigReadRejected,
    /// Firmware configuration write was rejected or echoed mismatched values.
    ConfigWriteMismatch,
    /// Configuration RAM readback after write failed or mismatched.
    ConfigReadbackMismatch,
    /// Disconnecting the live transport failed after the command itself failed.
    DisconnectAfterFailure {
        /// Primary command failure.
        command: Box<Self>,
        /// Disconnect failure returned while closing the session.
        disconnect: TransportError,
    },
}

impl fmt::Display for KeelCliError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Transport(error) => error.fmt(formatter),
            Self::Protocol(error) => error.fmt(formatter),
            Self::Trace(error) => error.fmt(formatter),
            Self::TraceCodec(error) => error.fmt(formatter),
            Self::Rundown(error) => error.fmt(formatter),
            Self::Io {
                path: Some(path),
                source,
            } => write!(formatter, "{}: {source}", path.display()),
            Self::Io { path: None, source } => source.fmt(formatter),
            Self::Json(error) => error.fmt(formatter),
            Self::ConfigReadRejected => formatter.write_str("Keel rejected config read"),
            Self::ConfigWriteMismatch => formatter.write_str("Keel config write/readback mismatch"),
            Self::ConfigReadbackMismatch => {
                formatter.write_str("Keel config RAM readback mismatch")
            }
            Self::DisconnectAfterFailure {
                command,
                disconnect,
            } => write!(formatter, "{command} (disconnect failed: {disconnect})"),
        }
    }
}

impl std::error::Error for KeelCliError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Transport(error) => Some(error),
            Self::Protocol(error) => Some(error),
            Self::Trace(error) => Some(error),
            Self::TraceCodec(error) => Some(error),
            Self::Rundown(error) => Some(error),
            Self::Io { source, .. } => Some(source),
            Self::Json(error) => Some(error),
            Self::DisconnectAfterFailure { command, .. } => Some(&**command),
            Self::ConfigReadRejected | Self::ConfigWriteMismatch | Self::ConfigReadbackMismatch => {
                None
            }
        }
    }
}

impl From<TransportError> for KeelCliError {
    fn from(error: TransportError) -> Self {
        Self::Transport(error)
    }
}

impl From<ProtocolDecodeError> for KeelCliError {
    fn from(error: ProtocolDecodeError) -> Self {
        Self::Protocol(error)
    }
}

impl From<TraceDownloadError> for KeelCliError {
    fn from(error: TraceDownloadError) -> Self {
        Self::Trace(error)
    }
}

impl From<TraceError> for KeelCliError {
    fn from(error: TraceError) -> Self {
        Self::TraceCodec(error)
    }
}

impl From<RundownError> for KeelCliError {
    fn from(error: RundownError) -> Self {
        Self::Rundown(error)
    }
}

impl From<std::io::Error> for KeelCliError {
    fn from(source: std::io::Error) -> Self {
        Self::Io { path: None, source }
    }
}

impl From<serde_json::Error> for KeelCliError {
    fn from(error: serde_json::Error) -> Self {
        Self::Json(error)
    }
}

/// Execute a parsed [`Command`] against any [`KeelExchange`] implementation.
///
/// # Errors
///
/// Returns [`KeelCliError`] if the transport exchange, protocol decoding,
/// validation, or file export fails.
pub fn execute_command(
    command: &Command,
    exchange: &mut impl KeelExchange,
    stdout: &mut impl Write,
    stderr: &mut impl Write,
) -> Result<(), KeelCliError> {
    match command {
        Command::Status(args) => run_status(args, exchange, stdout),
        Command::Config(args) => run_config(args, exchange, stdout),
        Command::Trace(args) => run_trace(args, exchange, stdout, stderr),
        Command::TraceAlign(args) => run_trace_align(args, stdout),
        Command::TraceRundown(args) => run_trace_rundown(args, stdout),
        Command::Timing(args) => run_timing(args, exchange, stdout),
    }
}

/// Execute `vescpkg-keel status` and write human-readable or JSON output.
///
/// # Errors
///
/// Returns [`KeelCliError`] if the status/diagnostics exchange, decoding, or output write fails.
pub fn run_status(
    args: &StatusArgs,
    exchange: &mut impl KeelExchange,
    stdout: &mut impl Write,
) -> Result<(), KeelCliError> {
    let status_bytes = exchange.exchange(&empty_request(EmptyRequest::Status))?;
    let status = decode_status(&status_bytes)?;
    let diagnostics_bytes = exchange.exchange(&empty_request(EmptyRequest::Diagnostics))?;
    let diagnostics = decode_diagnostics(&diagnostics_bytes)?;

    if args.json {
        let payload = json!({
            "accepted": status.accepted,
            "mode": status.mode,
            "stage": status.stage,
            "time_ticks": status.time_ticks,
            "count": status.count,
            "processed": status.processed,
            "max_work_us": status.max_work_us,
            "adc0_v": status.adc0,
            "adc1_v": status.adc1,
            "pitch_deg": status.pitch_deg,
            "roll_deg": status.roll_deg,
            "erpm": status.erpm,
            "iq_a": status.iq_a,
            "issued_a": status.issued_a,
            "battery_v": status.battery_v,
            "preview_a": status.preview_a,
            "acquired_ticks": status.acquired_ticks,
            "diagnostics_time_ticks": diagnostics.time_ticks,
            "speed_mps": diagnostics.speed_mps,
            "equilibrium_a": diagnostics.equilibrium_a,
            "attitude_a": diagnostics.attitude_a,
            "pushback_deg": diagnostics.pushback_deg,
            "margin": diagnostics.margin,
            "duty": diagnostics.duty,
            "motor_c": diagnostics.motor_c,
            "fet_c": diagnostics.fet_c,
            "load_pct": diagnostics.load_pct,
        });
        write_json_line(stdout, &payload)
    } else {
        writeln!(stdout, "{}", format_status(&status, &diagnostics))?;
        Ok(())
    }
}

/// Execute `vescpkg-keel config` (read, optional write+readback, and persistence query).
///
/// # Errors
///
/// Returns [`KeelCliError`] if reading, validating, writing, verifying RAM readback,
/// or decoding persistence fails.
pub fn run_config(
    args: &ConfigArgs,
    exchange: &mut impl KeelExchange,
    stdout: &mut impl Write,
) -> Result<(), KeelCliError> {
    let mut config = read_config(exchange)?;
    let changed = config.apply_overrides(args)?;
    if changed {
        write_and_verify_config(exchange, config)?;
    }
    let persistence = read_persistence(exchange)?;

    if args.json {
        let persistence_json = match persistence {
            PersistenceDurability::Known(p) => json!({
                "status": p.label(),
                "generation": p.generation,
                "saved_generation": p.saved_generation,
            }),
            PersistenceDurability::Unknown => json!({
                "status": "unknown",
                "generation": serde_json::Value::Null,
                "saved_generation": serde_json::Value::Null,
            }),
        };
        let payload = json!({
            "eq_mode": config.eq_mode.wire_code(),
            "eq_mode_name": config.eq_mode_name(),
            "radius_m": config.radius_m,
            "kt_nm_per_a": config.kt,
            "mass_kg": config.mass_kg,
            "wheel_inertia_kg_m2": config.wheel_inertia,
            "posture_gain_deg_per_grade": config.posture_gain,
            "drive_a": config.drive_a,
            "brake_a": config.brake_a,
            "discharge_a": config.discharge_a,
            "charge_a": config.charge_a,
            "min_v": config.min_v,
            "max_v": config.max_v,
            "pole_pairs": config.pole_pairs,
            "persistence": persistence_json,
        });
        write_json_line(stdout, &payload)
    } else {
        let (persistence_name, generation, saved_generation) = persistence.display_fields();
        writeln!(
            stdout,
            "Keel config: eq_mode={} values={:?} pole_pairs={} persistence={} generation={} saved_generation={}",
            config.eq_mode.wire_code(),
            config.values(),
            config.pole_pairs,
            persistence_name,
            generation,
            saved_generation
        )?;
        Ok(())
    }
}

/// Execute `vescpkg-keel trace` and write the exported CSV + optional JSON summary.
///
/// # Errors
///
/// Returns [`KeelCliError`] if snapshot download, validation, CSV writing, or resume fails.
pub fn run_trace(
    args: &TraceArgs,
    exchange: &mut impl KeelExchange,
    stdout: &mut impl Write,
    stderr: &mut impl Write,
) -> Result<(), KeelCliError> {
    let snapshot = if args.aligned {
        download_and_save_aligned_trace(exchange, &args.output, args.resume)?
    } else {
        download_and_save_trace(exchange, &args.output, args.resume)?
    };
    if args.json {
        let payload = json!({
            "snapshot_id": snapshot.id,
            "count": snapshot.count(),
            "stop_stage": snapshot.stop.is_stopped(),
            "stop_reason": snapshot.stop.wire_code(),
            "stop_name": snapshot.stop_name(),
            "resumed": args.resume,
            "output": args.output.display().to_string(),
        });
        write_json_line(stdout, &payload)
    } else {
        writeln!(
            stderr,
            "Keel trace snapshot_id={} count={} stop_stage={} stop_reason={} stop_name={}",
            snapshot.id,
            snapshot.count(),
            snapshot.stop.is_stopped(),
            snapshot.stop.wire_code(),
            snapshot.stop_name()
        )?;
        writeln!(stdout, "Keel trace saved to {}", args.output.display())?;
        Ok(())
    }
}

/// Align an archived capture entirely offline and write the normalized CSV to stdout.
///
/// # Errors
///
/// Returns [`KeelCliError`] if the input cannot be read or decoded, its clock is ambiguous,
/// or writing the aligned output fails.
pub fn run_trace_align(args: &TraceAlignArgs, stdout: &mut impl Write) -> Result<(), KeelCliError> {
    let input = std::fs::read_to_string(&args.input).map_err(|source| KeelCliError::Io {
        path: Some(args.input.clone()),
        source,
    })?;
    let mut snapshot = keel_trace::read_trace_csv(&input)?;
    keel_trace::align_trace_clock(&mut snapshot)?;
    keel_trace::write_aligned_trace_csv(stdout, &snapshot)?;
    Ok(())
}

/// Summarize an archived trace and optional matching motion capture offline.
///
/// # Errors
///
/// Returns [`KeelCliError`] if either CSV cannot be read or decoded, clock alignment
/// fails, or the report cannot be written.
pub fn run_trace_rundown(
    args: &TraceRundownArgs,
    stdout: &mut impl Write,
) -> Result<(), KeelCliError> {
    crate::rundown::write_report(args, stdout)?;
    Ok(())
}

/// Execute `vescpkg-keel timing` (`KEEL\x02\x05`) and write human-readable or JSON output.
///
/// # Errors
///
/// Returns [`KeelCliError`] if the timing exchange, decoding, or output write fails.
pub fn run_timing(
    args: &TimingArgs,
    exchange: &mut impl KeelExchange,
    stdout: &mut impl Write,
) -> Result<(), KeelCliError> {
    let reply = exchange.exchange(&empty_request(EmptyRequest::Timing))?;
    let timing = decode_timing(&reply)?;
    if args.json {
        let payload = json!({
            "armed": timing.armed,
            "stop": timing.stop.wire_code(),
            "stop_name": timing.stop.as_str(),
            "count": timing.count,
            "max_callback_gap_ticks": timing.max_callback_gap_ticks,
            "min_callback_gap_ticks": timing.min_callback_gap_ticks,
            "callback_gaps": timing.callback_gaps,
            "max_sensor_period_us": timing.max_sensor_period_us,
            "max_period_error_us": timing.max_period_error_us,
            "period_errors": timing.period_errors,
            "max_wait_ticks": timing.max_wait_ticks,
            "max_age_ticks": timing.max_age_ticks,
            "late": timing.late,
            "skipped": timing.skipped,
            "superseded": timing.superseded,
            "max_worker_gap_ticks": timing.max_worker_gap_ticks,
            "worker_gaps": timing.worker_gaps,
        });
        write_json_line(stdout, &payload)
    } else {
        writeln!(stdout, "{}", format_timing(&timing))?;
        Ok(())
    }
}

fn read_config(exchange: &mut impl KeelExchange) -> Result<Config, KeelCliError> {
    let read = exchange.exchange(&empty_request(EmptyRequest::ConfigRead))?;
    let (accepted, config) = decode_config(&read, ConfigOpcode::Read)?;
    if !accepted {
        return Err(KeelCliError::ConfigReadRejected);
    }
    Ok(config)
}

fn write_and_verify_config(
    exchange: &mut impl KeelExchange,
    config: Config,
) -> Result<(), KeelCliError> {
    let request = encode_config_write(config)?;
    let reply = exchange.exchange(&request)?;
    let (accepted, written) = decode_config(&reply, ConfigOpcode::Write)?;
    if !accepted || written != config {
        return Err(KeelCliError::ConfigWriteMismatch);
    }
    let readback = exchange.exchange(&empty_request(EmptyRequest::ConfigRead))?;
    let (accepted, verified) = decode_config(&readback, ConfigOpcode::Read)?;
    if !accepted || verified != config {
        return Err(KeelCliError::ConfigReadbackMismatch);
    }
    Ok(())
}

fn read_persistence(
    exchange: &mut impl KeelExchange,
) -> Result<PersistenceDurability, KeelCliError> {
    match exchange.exchange_optional(&empty_request(EmptyRequest::Persistence))? {
        Some(reply) => match config_persistence_readback::<TransportError>(Ok(reply)) {
            PersistenceReadback::Known(status) => Ok(PersistenceDurability::Known(status)),
            PersistenceReadback::Invalid(error) => Err(error.into()),
            PersistenceReadback::Unavailable => Ok(PersistenceDurability::Unknown),
        },
        None => Ok(PersistenceDurability::Unknown),
    }
}

fn write_json_line(stdout: &mut impl Write, value: &serde_json::Value) -> Result<(), KeelCliError> {
    let rendered = serde_json::to_string_pretty(value)?;
    writeln!(stdout, "{rendered}")?;
    Ok(())
}
