//! Offline analysis and presentation for Keel trace rundown captures.

use std::fmt;
use std::io::Write;
use std::path::{Path, PathBuf};

use keel_trace::rundown::RundownReport;
use keel_trace::{DecodedTraceRow, TraceActionMarker, TraceError, TraceSnapshot};
use serde_json::json;

use crate::cli::TraceRundownArgs;
use crate::rundown::motion::{MotionLogError, MotionSummary};

pub mod motion;

/// Error returned while reading, analyzing, or formatting a trace rundown report.
#[derive(Debug)]
pub enum RundownError {
    /// Failed to read the input trace CSV file.
    ReadTrace {
        /// Trace CSV path.
        path: PathBuf,
        /// Underlying I/O error.
        source: std::io::Error,
    },
    /// Failed to parse or analyze the trace CSV.
    Trace(TraceError),
    /// Report referenced a trace row index outside the snapshot.
    RowIndexOutOfBounds {
        /// Requested row index.
        index: usize,
        /// Total rows in the snapshot.
        count: usize,
    },
    /// Failed to read the optional motion CSV file.
    ReadMotion {
        /// Motion CSV path.
        path: PathBuf,
        /// Underlying I/O error.
        source: std::io::Error,
    },
    /// Failed to parse or correlate the optional motion CSV.
    Motion {
        /// Motion CSV path.
        path: PathBuf,
        /// Underlying motion log error.
        source: MotionLogError,
    },
    /// Failed to serialize JSON report output.
    Json(serde_json::Error),
    /// Failed to write report output.
    Io(std::io::Error),
}

impl fmt::Display for RundownError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ReadTrace { path, source } | Self::ReadMotion { path, source } => {
                write!(formatter, "{}: {source}", path.display())
            }
            Self::Trace(error) => error.fmt(formatter),
            Self::RowIndexOutOfBounds { index, count } => write!(
                formatter,
                "rundown report referenced row {index} in a {count}-row trace snapshot"
            ),
            Self::Motion { path, source } => write!(formatter, "{}: {source}", path.display()),
            Self::Json(error) => error.fmt(formatter),
            Self::Io(error) => error.fmt(formatter),
        }
    }
}

impl std::error::Error for RundownError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::ReadTrace { source, .. } | Self::ReadMotion { source, .. } => Some(source),
            Self::Trace(error) => Some(error),
            Self::Motion { source, .. } => Some(source),
            Self::Json(error) => Some(error),
            Self::Io(error) => Some(error),
            Self::RowIndexOutOfBounds { .. } => None,
        }
    }
}

impl From<TraceError> for RundownError {
    fn from(error: TraceError) -> Self {
        Self::Trace(error)
    }
}

impl From<serde_json::Error> for RundownError {
    fn from(error: serde_json::Error) -> Self {
        Self::Json(error)
    }
}

impl From<std::io::Error> for RundownError {
    fn from(error: std::io::Error) -> Self {
        Self::Io(error)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ReferenceKind {
    FirstMarkerSample,
    PreMarkerSample,
    TraceEndFallback,
}

impl ReferenceKind {
    const fn classify(report: RundownReport) -> Self {
        match (report.anchor_index, report.brake_index, report.park_index) {
            (0, Some(0), _) | (0, _, Some(0)) => Self::FirstMarkerSample,
            (_, Some(_), _) | (_, _, Some(_)) => Self::PreMarkerSample,
            (_, None, None) => Self::TraceEndFallback,
        }
    }

    const fn json_name(self) -> &'static str {
        match self {
            Self::FirstMarkerSample => "first_marker_sample",
            Self::PreMarkerSample => "pre_marker_sample",
            Self::TraceEndFallback => "trace_end_fallback",
        }
    }

    const fn human_description(self) -> &'static str {
        match self {
            Self::FirstMarkerSample => "first brake or park marker sample",
            Self::PreMarkerSample => "sample before first brake or park marker",
            Self::TraceEndFallback => {
                "trace end (reference only; no brake or park marker recorded)"
            }
        }
    }
}

/// Read, align, and summarize a trace plus an optional matching motor log.
///
/// # Errors
///
/// Returns [`RundownError`] when either input cannot be read, decoded, analyzed, or
/// reported.
pub fn write_report(args: &TraceRundownArgs, output: &mut impl Write) -> Result<(), RundownError> {
    let input = std::fs::read_to_string(&args.input).map_err(|source| RundownError::ReadTrace {
        path: args.input.clone(),
        source,
    })?;
    let mut snapshot = keel_trace::read_trace_csv(&input)?;
    let report = keel_trace::rundown::analyze(&mut snapshot)?;
    let anchor = row_at(&snapshot, report.anchor_index)?;
    let motion = args
        .motion
        .as_ref()
        .map(|path| read_motion(path, anchor.time_ticks))
        .transpose()?;

    if args.json {
        write_json(
            output,
            &args.input,
            args.motion.as_deref(),
            &snapshot,
            report,
            motion.as_ref(),
        )
    } else {
        write_human(
            output,
            &args.input,
            args.motion.as_deref(),
            &snapshot,
            report,
            motion.as_ref(),
        )
    }
}

fn read_motion(path: &Path, anchor_ticks: u32) -> Result<MotionSummary, RundownError> {
    let input = std::fs::read_to_string(path).map_err(|source| RundownError::ReadMotion {
        path: path.to_path_buf(),
        source,
    })?;
    motion::summarize(&input, anchor_ticks).map_err(|source| RundownError::Motion {
        path: path.to_path_buf(),
        source,
    })
}

fn row_at(snapshot: &TraceSnapshot, index: usize) -> Result<&DecodedTraceRow, RundownError> {
    snapshot
        .rows
        .get(index)
        .ok_or(RundownError::RowIndexOutOfBounds {
            index,
            count: snapshot.count(),
        })
}

const fn marker_fields(action: Option<TraceActionMarker>) -> (Option<f32>, Option<bool>) {
    match action {
        Some(TraceActionMarker::Brake(amps)) => (Some(amps), None),
        Some(TraceActionMarker::ParkZeroDuty) => (None, Some(true)),
        Some(TraceActionMarker::TargetPitch(_)) | None => (None, None),
    }
}

fn write_json(
    output: &mut impl Write,
    trace_path: &Path,
    motion_path: Option<&Path>,
    snapshot: &TraceSnapshot,
    report: RundownReport,
    motion: Option<&MotionSummary>,
) -> Result<(), RundownError> {
    let anchor = row_at(snapshot, report.anchor_index)?;
    let release_s = report
        .release_index
        .map(|index| row_at(snapshot, index))
        .transpose()?
        .and_then(|row| row.elapsed_s);
    let brake_row = report
        .brake_index
        .map(|index| row_at(snapshot, index))
        .transpose()?;
    let brake_issue_s = brake_row.and_then(|row| row.cmd_time_s);
    let marker = |index: Option<usize>| -> Result<Option<serde_json::Value>, RundownError> {
        let Some(row_index) = index else {
            return Ok(None);
        };
        let row = row_at(snapshot, row_index)?;
        let (brake_a, park_zero_duty) = marker_fields(row.action);
        Ok(Some(json!({
            "index": row_index,
            "elapsed_s": row.elapsed_s,
            "cmd_time_s": row.cmd_time_s,
            "brake_a": brake_a,
            "park_zero_duty": park_zero_duty,
        })))
    };
    let first_sampled_zero_erpm = report
        .first_zero_index
        .map(|index| {
            let row = row_at(snapshot, index)?;
            Ok::<_, RundownError>(json!({
                "index": index,
                "elapsed_s": row.elapsed_s,
                "erpm": row.erpm,
            }))
        })
        .transpose()?;
    let payload = json!({
        "trace": trace_path.display().to_string(),
        "snapshot_id": snapshot.id,
        "samples": snapshot.count(),
        "stop_reason": snapshot.stop.wire_code(),
        "stop_name": snapshot.stop_name(),
        "stopped": snapshot.stop.is_stopped(),
        "reference": {
            "kind": ReferenceKind::classify(report).json_name(),
            "index": report.anchor_index,
            "time_ticks": anchor.time_ticks,
            "elapsed_s": anchor.elapsed_s,
            "erpm": anchor.erpm,
        },
        "pad_release": marker(report.release_index)?,
        "clear_to_reference_ms": release_s.zip(anchor.elapsed_s).map(|(release, reference)| (reference - release) * 1_000.0),
        "clear_to_brake_issue_ms": release_s.zip(brake_issue_s).map(|(release, issue)| (issue - release) * 1_000.0),
        "brake_issue_from_reference_ms": anchor.elapsed_s.zip(brake_issue_s).map(|(reference, issue)| (issue - reference) * 1_000.0),
        "brake": marker(report.brake_index)?,
        "park": marker(report.park_index)?,
        "first_sampled_zero_erpm": first_sampled_zero_erpm,
        "measured_at_brake": brake_row.map(|row| json!({
            "iq_a": row.iq_a,
            "erpm": row.erpm,
        })),
        "final_sample": snapshot.rows.last().map(|row| json!({
            "elapsed_s": row.elapsed_s,
            "iq_a": row.iq_a,
            "erpm": row.erpm,
        })),
        "largest_post_reference_gap_ms": report.max_gap_ms,
        "motion_file": motion_path.map(|path| path.display().to_string()),
        "motion": motion.map(|summary| json!({
            "before_ms": summary.before_ms,
            "before_erpm": summary.before_erpm,
            "first_after_ms": summary.first_after_ms,
            "first_after_erpm": summary.first_after_erpm,
            "first_zero_ms": summary.first_zero_ms,
            "last_moving_ms": summary.last_moving.map(|sample| sample.ms),
            "last_moving_erpm": summary.last_moving.map(|sample| sample.erpm),
            "peak_abs_motor_a": summary.peak_abs_motor_a,
            "fault_samples": summary.fault_samples,
            "max_gap_ms": summary.max_gap_ms,
            "samples_after": summary.samples_after,
        })),
        "motion_note": motion_path.map(|_| "Motion samples are a separate recording. motor_total_a is not a Keel brake command, and first sampled zero is not an exact stopping time. Use files from the same session for comparison."),
    });
    serde_json::to_writer(&mut *output, &payload)?;
    writeln!(output)?;
    Ok(())
}

fn write_human(
    output: &mut impl Write,
    trace_path: &Path,
    motion_path: Option<&Path>,
    snapshot: &TraceSnapshot,
    report: RundownReport,
    motion: Option<&MotionSummary>,
) -> Result<(), RundownError> {
    let anchor = row_at(snapshot, report.anchor_index)?;
    let reference = ReferenceKind::classify(report).human_description();
    writeln!(
        output,
        "Keel trace rundown: {} ({} samples, stop={} / {})",
        trace_path.display(),
        snapshot.count(),
        snapshot.stop.wire_code(),
        snapshot.stop_name()
    )?;
    writeln!(
        output,
        "Reference: {reference}, row {}, tick {}, ERPM {:.1}",
        report.anchor_index, anchor.time_ticks, anchor.erpm
    )?;
    write_pad_intervals(output, snapshot, report, anchor.elapsed_s)?;
    let release_s = report
        .release_index
        .map(|index| row_at(snapshot, index))
        .transpose()?
        .and_then(|row| row.elapsed_s);
    write_marker(
        output,
        "First brake request",
        report.brake_index,
        snapshot,
        anchor.elapsed_s,
        release_s,
    )?;
    write_trace_samples(output, snapshot, report)?;
    writeln!(
        output,
        "Largest post-reference sample gap: {:.1} ms",
        report.max_gap_ms
    )?;

    if let Some(summary) = motion {
        writeln!(
            output,
            "Motion file: {} (separate capture)",
            motion_path.map_or("<unknown>".to_owned(), |path| path.display().to_string())
        )?;
        write_motion(output, summary)?;
        writeln!(
            output,
            "Motion motor_total_a is not a Keel brake command; first sampled zero is not an exact stopping time. Compare files from the same session."
        )?;
    } else {
        writeln!(output, "Motion data: not supplied")?;
    }
    Ok(())
}

fn write_pad_intervals(
    output: &mut impl Write,
    snapshot: &TraceSnapshot,
    report: RundownReport,
    reference_s: Option<f64>,
) -> Result<(), RundownError> {
    write_optional_sample(output, "Both pads clear", report.release_index, snapshot)?;
    let release_s = report
        .release_index
        .map(|index| row_at(snapshot, index))
        .transpose()?
        .and_then(|row| row.elapsed_s);
    if let Some(delta_ms) = release_s
        .zip(reference_s)
        .map(|(release, reference)| (reference - release) * 1_000.0)
    {
        writeln!(output, "Clear to reference: {delta_ms:.1} ms")?;
    } else {
        writeln!(output, "Clear to reference: unavailable")?;
    }
    if let (Some(release_s), Some(marker_index)) = (
        release_s,
        first_marker_index(report.brake_index, report.park_index),
    ) {
        if let Some(marker_s) = row_at(snapshot, marker_index)?.elapsed_s {
            writeln!(
                output,
                "Clear to first output marker: {:.1} ms",
                (marker_s - release_s) * 1_000.0
            )?;
        }
    } else {
        writeln!(
            output,
            "Clear to output marker: unavailable (pad transition or marker missing)"
        )?;
    }
    Ok(())
}

fn write_trace_samples(
    output: &mut impl Write,
    snapshot: &TraceSnapshot,
    report: RundownReport,
) -> Result<(), RundownError> {
    if let Some(index) = report.brake_index {
        let row = row_at(snapshot, index)?;
        writeln!(
            output,
            "  measured at brake: Iq {:.2} A, {:.1} ERPM",
            row.iq_a, row.erpm
        )?;
    }
    write_park(output, report.park_index, snapshot)?;
    write_optional_sample(
        output,
        "First sampled zero ERPM",
        report.first_zero_index,
        snapshot,
    )?;
    if let Some(row) = snapshot.rows.last() {
        writeln!(
            output,
            "Final sample: Iq {:.2} A, {:.1} ERPM",
            row.iq_a, row.erpm
        )?;
    }
    Ok(())
}

fn write_marker(
    output: &mut impl Write,
    label: &str,
    index: Option<usize>,
    snapshot: &TraceSnapshot,
    reference_s: Option<f64>,
    release_s: Option<f64>,
) -> Result<(), RundownError> {
    if let Some(index) = index {
        let row = row_at(snapshot, index)?;
        let brake_a = match row.action {
            Some(TraceActionMarker::Brake(amps)) => amps,
            Some(TraceActionMarker::TargetPitch(_) | TraceActionMarker::ParkZeroDuty) | None => 0.0,
        };
        writeln!(
            output,
            "{label}: {:.2} A, issue time {} (reference {}, clear {})",
            brake_a,
            format_time(row.cmd_time_s),
            format_delta(
                row.cmd_time_s
                    .zip(reference_s)
                    .map(|(issued, reference)| issued - reference)
            ),
            format_delta(
                row.cmd_time_s
                    .zip(release_s)
                    .map(|(issued, release)| issued - release)
            ),
        )?;
    } else {
        writeln!(output, "{label}: not recorded")?;
    }
    Ok(())
}

fn write_park(
    output: &mut impl Write,
    index: Option<usize>,
    snapshot: &TraceSnapshot,
) -> Result<(), RundownError> {
    if let Some(index) = index {
        let row = row_at(snapshot, index)?;
        writeln!(
            output,
            "First park: zero-duty marker at row {index}, sample time {}",
            format_time(row.elapsed_s)
        )?;
    } else {
        writeln!(output, "First park: not recorded")?;
    }
    Ok(())
}

fn first_marker_index(brake: Option<usize>, park: Option<usize>) -> Option<usize> {
    brake.into_iter().chain(park).min()
}

fn write_optional_sample(
    output: &mut impl Write,
    label: &str,
    index: Option<usize>,
    snapshot: &TraceSnapshot,
) -> Result<(), RundownError> {
    if let Some(index) = index {
        let row = row_at(snapshot, index)?;
        writeln!(
            output,
            "{label}: row {index}, {:.3} s, {:.1} ERPM",
            row.elapsed_s.unwrap_or_default(),
            row.erpm
        )?;
    } else {
        writeln!(output, "{label}: not established from this trace")?;
    }
    Ok(())
}

fn format_time(time_s: Option<f64>) -> String {
    time_s.map_or_else(|| "unavailable".to_owned(), |value| format!("{value:.3} s"))
}

fn format_delta(delta_s: Option<f64>) -> String {
    delta_s.map_or_else(
        || "unavailable".to_owned(),
        |value| format!("{:.1} ms", value * 1_000.0),
    )
}

fn write_motion(output: &mut impl Write, summary: &MotionSummary) -> Result<(), RundownError> {
    writeln!(
        output,
        "  samples after reference: {}; first after: {:.1} ms at {:.1} ERPM; first sampled zero: {}; last moving before zero: {}",
        summary.samples_after,
        summary.first_after_ms,
        summary.first_after_erpm,
        format_milliseconds(summary.first_zero_ms),
        format_milliseconds(summary.last_moving.map(|sample| sample.ms)),
    )?;
    writeln!(
        output,
        "  before: {:.1} ms at {:.1} ERPM; last moving ERPM: {}; peak |motor_total_a|: {:.2} A; faults: {}; largest gap: {:.1} ms",
        summary.before_ms,
        summary.before_erpm,
        format_optional(summary.last_moving.map(|sample| sample.erpm)),
        summary.peak_abs_motor_a,
        summary.fault_samples,
        summary.max_gap_ms
    )?;
    Ok(())
}

fn format_milliseconds(value: Option<f64>) -> String {
    value.map_or_else(
        || "unavailable".to_owned(),
        |number| format!("{number:.1} ms"),
    )
}

fn format_optional(value: Option<f64>) -> String {
    value.map_or_else(|| "unavailable".to_owned(), |number| format!("{number:.1}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cli::parse_args;

    const TRACE: &str = "time_ticks,dt_s,cmd_age_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a,adc0_v,adc1_v,elapsed_s,cmd_time_s,target_pitch_rad,brake_a,park_zero_duty\n100,0.01,,0,0,0,16050,0,-1,2.1,2.1,,,,,\n200,0.01,,0,0,0,16051,0,-1,0.6,0.6,,,,,\n300,0.01,50,0,0,0,16052,-2,0,0.6,0.6,,, ,6,\n";

    #[test]
    fn trace_rundown_reports_reference_brake_and_missing_motion() {
        let directory = tempfile::tempdir().expect("temporary directory");
        let path = directory.path().join("trace.csv");
        std::fs::write(&path, TRACE).expect("write trace");
        let args = parse_args([
            "vescpkg-keel",
            "trace-rundown",
            path.to_str().expect("UTF-8 temp path"),
        ])
        .expect("parse args");
        let crate::cli::Command::TraceRundown(args) = args else {
            panic!("expected trace-rundown command");
        };
        let mut output = Vec::new();
        write_report(&args, &mut output).expect("write report");
        let rendered = String::from_utf8(output).expect("UTF-8 report");
        assert!(rendered.contains("sample before first brake or park marker, row 1"));
        assert!(rendered.contains("Clear to reference: 0.0 ms"));
        assert!(rendered.contains("First brake request: 6.00 A"));
        assert!(rendered.contains("Motion data: not supplied"));
    }

    #[test]
    fn trace_rundown_json_preserves_missing_evidence_as_null() {
        let directory = tempfile::tempdir().expect("temporary directory");
        let path = directory.path().join("trace.csv");
        std::fs::write(&path, TRACE).expect("write trace");
        let args = parse_args([
            "vescpkg-keel",
            "trace-rundown",
            path.to_str().expect("UTF-8 temp path"),
            "--json",
        ])
        .expect("parse args");
        let crate::cli::Command::TraceRundown(args) = args else {
            panic!("expected trace-rundown command");
        };
        let mut output = Vec::new();
        write_report(&args, &mut output).expect("write report");
        let payload: serde_json::Value = serde_json::from_slice(&output).expect("JSON report");
        assert_eq!(payload["reference"]["index"], 1);
        assert_eq!(payload["brake"]["brake_a"], 6.0);
        assert!(
            (payload["clear_to_brake_issue_ms"]
                .as_f64()
                .expect("brake issue interval")
                - 5.0)
                .abs()
                < f64::EPSILON * 8.0
        );
        assert!(payload["motion"].is_null());
        assert!(payload["park"].is_null());
    }
}
