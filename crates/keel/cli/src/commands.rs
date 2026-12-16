//! Subcommand execution handlers for `vescpkg-keel`.

use std::io::Write;

use serde_json::json;

use crate::cli::{
    Command, ConfigArgs, StatusArgs, TimingArgs, TraceAlignArgs, TraceArgs, TraceRundownArgs,
};
use crate::protocol::{
    Config, PersistenceDurability, PersistenceReadback, config_persistence_readback, decode_config,
    decode_diagnostics, decode_status, decode_timing, empty_request, encode_config_write,
    format_status, format_timing,
};
use crate::trace::{download_and_save_aligned_trace, download_and_save_trace};

pub use crate::protocol::KeelExchange;

/// Execute a parsed [`Command`] against any [`KeelExchange`] implementation.
///
/// # Errors
///
/// Returns a human-readable error if the transport exchange, protocol decoding,
/// validation, or file export fails.
pub fn execute_command(
    command: &Command,
    exchange: &mut impl KeelExchange,
    stdout: &mut impl Write,
    stderr: &mut impl Write,
) -> Result<(), String> {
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
/// Returns an error if the status/diagnostics exchange or decoding fails.
pub fn run_status(
    args: &StatusArgs,
    exchange: &mut impl KeelExchange,
    stdout: &mut impl Write,
) -> Result<(), String> {
    let status_bytes = exchange.exchange(&empty_request(0))?;
    let status = decode_status(&status_bytes)?;
    let diagnostics_bytes = exchange.exchange(&empty_request(12))?;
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
        writeln!(stdout, "{}", format_status(&status, &diagnostics)).map_err(|e| e.to_string())
    }
}

/// Execute `vescpkg-keel config` (read, optional write+readback, and persistence query).
///
/// # Errors
///
/// Returns an error if reading, validating, writing, verifying RAM readback,
/// or decoding persistence fails.
pub fn run_config(
    args: &ConfigArgs,
    exchange: &mut impl KeelExchange,
    stdout: &mut impl Write,
) -> Result<(), String> {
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
            "eq_mode": config.eq_mode,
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
            config.eq_mode,
            config.values(),
            config.pole_pairs,
            persistence_name,
            generation,
            saved_generation
        )
        .map_err(|e| e.to_string())
    }
}

/// Execute `vescpkg-keel trace` and write the exported CSV + optional JSON summary.
///
/// # Errors
///
/// Returns an error if snapshot download, validation, CSV writing, or resume fails.
pub fn run_trace(
    args: &TraceArgs,
    exchange: &mut impl KeelExchange,
    stdout: &mut impl Write,
    stderr: &mut impl Write,
) -> Result<(), String> {
    let snapshot = if args.aligned {
        download_and_save_aligned_trace(exchange, &args.output, args.resume)?
    } else {
        download_and_save_trace(exchange, &args.output, args.resume)?
    };
    if args.json {
        let payload = json!({
            "snapshot_id": snapshot.id,
            "count": snapshot.count,
            "stop_stage": snapshot.stopped,
            "stop_reason": snapshot.stop_reason,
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
            snapshot.count,
            snapshot.stopped,
            snapshot.stop_reason,
            snapshot.stop_name()
        )
        .map_err(|e| e.to_string())?;
        writeln!(stdout, "Keel trace saved to {}", args.output.display()).map_err(|e| e.to_string())
    }
}

/// Align an archived capture entirely offline and write the normalized CSV to stdout.
///
/// # Errors
///
/// Returns an error if the input cannot be read or decoded, its clock is ambiguous,
/// or writing the aligned output fails.
pub fn run_trace_align(args: &TraceAlignArgs, stdout: &mut impl Write) -> Result<(), String> {
    let input = std::fs::read_to_string(&args.input)
        .map_err(|error| format!("{}: {error}", args.input.display()))?;
    let mut snapshot = keel_trace::read_trace_csv(&input).map_err(|error| error.to_string())?;
    keel_trace::align_trace_clock(&mut snapshot).map_err(|error| error.to_string())?;
    keel_trace::write_aligned_trace_csv(stdout, &snapshot).map_err(|error| error.to_string())
}

/// Summarize an archived trace and optional matching motion capture offline.
///
/// # Errors
///
/// Returns an error if either CSV cannot be read or decoded, clock alignment
/// fails, or the report cannot be written.
pub fn run_trace_rundown(args: &TraceRundownArgs, stdout: &mut impl Write) -> Result<(), String> {
    crate::rundown::write_report(args, stdout)
}

/// Execute `vescpkg-keel timing` (`KEEL\x02\x05`) and write human-readable or JSON output.
///
/// # Errors
///
/// Returns an error if the timing exchange or decoding fails.
pub fn run_timing(
    args: &TimingArgs,
    exchange: &mut impl KeelExchange,
    stdout: &mut impl Write,
) -> Result<(), String> {
    let reply = exchange.exchange(&empty_request(5))?;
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
        writeln!(stdout, "{}", format_timing(&timing)).map_err(|e| e.to_string())
    }
}

fn read_config(exchange: &mut impl KeelExchange) -> Result<Config, String> {
    let read = exchange.exchange(&empty_request(10))?;
    let (accepted, config) = decode_config(&read, 10)?;
    if !accepted {
        return Err("Keel rejected config read".to_owned());
    }
    Ok(config)
}

fn write_and_verify_config(exchange: &mut impl KeelExchange, config: Config) -> Result<(), String> {
    let request = encode_config_write(config)?;
    let reply = exchange.exchange(&request)?;
    let (accepted, written) = decode_config(&reply, 11)?;
    if !accepted || written != config {
        return Err("Keel config write/readback mismatch".to_owned());
    }
    let readback = exchange.exchange(&empty_request(10))?;
    let (accepted, verified) = decode_config(&readback, 10)?;
    if !accepted || verified != config {
        return Err("Keel config RAM readback mismatch".to_owned());
    }
    Ok(())
}

fn read_persistence(exchange: &mut impl KeelExchange) -> Result<PersistenceDurability, String> {
    match exchange.exchange_optional(&empty_request(13))? {
        Some(reply) => match config_persistence_readback(Ok(reply)) {
            PersistenceReadback::Known(status) => Ok(PersistenceDurability::Known(status)),
            PersistenceReadback::Invalid(error) => Err(error.to_string()),
            PersistenceReadback::Unavailable => Ok(PersistenceDurability::Unknown),
        },
        None => Ok(PersistenceDurability::Unknown),
    }
}

fn write_json_line(stdout: &mut impl Write, value: &serde_json::Value) -> Result<(), String> {
    let rendered = serde_json::to_string_pretty(value).map_err(|e| e.to_string())?;
    writeln!(stdout, "{rendered}").map_err(|e| e.to_string())
}
