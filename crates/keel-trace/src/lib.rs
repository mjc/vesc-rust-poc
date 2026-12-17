//! Shared Keel trace recording model, wire decoding, and CSV compatibility.

#![deny(warnings, clippy::pedantic)]
#![forbid(unsafe_code)]
#![forbid(unused_extern_crates)]
#![cfg_attr(
    not(test),
    deny(
        clippy::panic,
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::indexing_slicing
    )
)]

use std::io::Write;

use keel_protocol::TraceRow as WireTraceRow;

pub mod rundown;

const PITCH_COUNTS_PER_RAD: f32 = 10_000.0;
const RATE_COUNTS_PER_RAD_S: f32 = 1_000.0;
const SPEED_COUNTS_PER_MPS: f32 = 1_000.0;
const CURRENT_COUNTS_PER_AMP: f32 = 200.0;
const ADC_COUNTS_PER_VOLT: f32 = 1_000.0;
const MICROS_PER_SECOND: f32 = 1_000_000.0;

/// Saturated wire sentinel for command age (`u16::MAX - 1`), omitted from `cmd_time_s`.
pub const MAX_MEASURED_COMMAND_AGE_TICKS: u16 = 65_534;

/// Mutually exclusive action marker carried by an aligned trace row.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TraceActionMarker {
    /// Target pitch in radians when an aligned capture contains it.
    TargetPitch(f32),
    /// Brake request recorded by aligned firmware trace, in amps.
    Brake(f32),
    /// Aligned trace recorded parked zero duty.
    ParkZeroDuty,
}

/// One decoded Keel trace row in SI/VESC units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DecodedTraceRow {
    /// Acquisition timestamp in 10 kHz system ticks.
    pub time_ticks: u32,
    /// Sample period in seconds, when the recording contains it.
    pub dt_s: Option<f32>,
    /// Age of previous issued command in ticks, or `None` when absent.
    pub cmd_age_ticks: Option<u16>,
    /// Pitch angle in radians.
    pub pitch_rad: f32,
    /// Pitch angular rate in rad/s.
    pub rate_rad_s: f32,
    /// Wheel linear speed in m/s.
    pub speed_mps: f32,
    /// Electrical RPM.
    pub erpm: f32,
    /// Measured motor phase current in amps.
    pub iq_a: f32,
    /// Previous issued motor current command in amps.
    pub cmd_a: f32,
    /// Exclusive aligned action marker, when present.
    pub action: Option<TraceActionMarker>,
    /// Aligned time from the first acquisition in seconds.
    pub elapsed_s: Option<f64>,
    /// Previous command issue time relative to first acquisition, in seconds.
    pub cmd_time_s: Option<f64>,
    /// Left footpad ADC voltage in volts, when present in the recording.
    pub adc0_v: Option<f32>,
    /// Right footpad ADC voltage in volts, when present in the recording.
    pub adc1_v: Option<f32>,
}

/// Stop state recorded for a trace snapshot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TraceStopState {
    /// Snapshot was captured while running without entering a stop stage.
    #[default]
    Running,
    /// Snapshot was frozen in a stop stage with a recognized protocol reason
    /// ([`keel_protocol::StopReason::None`] indicates disarmed without a fault reason).
    Stopped(keel_protocol::StopReason),
    /// Snapshot was frozen in a stop stage with an unrecognized legacy wire code.
    Unknown(u8),
}

impl TraceStopState {
    /// Construct from wire or CSV `(stopped, stop_reason)` metadata fields.
    #[must_use]
    pub const fn from_wire(stopped: bool, code: u8) -> Self {
        if !stopped {
            Self::Running
        } else if let Some(reason) = keel_protocol::StopReason::from_wire_id(code) {
            Self::Stopped(reason)
        } else {
            Self::Unknown(code)
        }
    }

    /// Whether the snapshot was frozen due to a stop condition.
    #[must_use]
    pub const fn is_stopped(self) -> bool {
        match self {
            Self::Running => false,
            Self::Stopped(_) | Self::Unknown(_) => true,
        }
    }

    /// Raw wire/CSV stop-reason code (`0` when running or disarmed).
    #[must_use]
    pub const fn wire_code(self) -> u8 {
        match self {
            Self::Running => 0,
            Self::Stopped(reason) => reason.id(),
            Self::Unknown(code) => code,
        }
    }

    /// Stable human-readable stop name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Running => "none",
            Self::Stopped(keel_protocol::StopReason::None) => "disarmed",
            Self::Stopped(reason) => reason.as_str(),
            Self::Unknown(_) => "unknown",
        }
    }
}

/// A validated trace snapshot with rows in oldest-first order.
#[derive(Clone, Debug, PartialEq)]
pub struct TraceSnapshot {
    /// Snapshot identifier, or zero for legacy recordings without metadata.
    pub id: u32,
    /// Stop state recorded for this snapshot.
    pub stop: TraceStopState,
    /// Decoded rows ordered oldest-first.
    pub rows: Vec<DecodedTraceRow>,
}

impl TraceSnapshot {
    /// Number of rows in the snapshot.
    #[must_use]
    pub fn count(&self) -> usize {
        self.rows.len()
    }

    /// Return the stable human-readable name for a known stop reason.
    #[must_use]
    pub const fn stop_name(&self) -> &'static str {
        self.stop.name()
    }
}

/// Return the stable name for a trace stop-reason code, or `unknown` for an
/// unrecognized legacy code.
#[must_use]
pub const fn stop_reason_name(code: u8) -> &'static str {
    match keel_protocol::StopReason::from_wire_id(code) {
        Some(reason) => reason.as_str(),
        None => "unknown",
    }
}

/// A trace payload or CSV was malformed, inconsistent, or unsupported.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TraceError {
    /// Wire payload length did not match [`keel_protocol::TraceRow::WIRE_LEN`].
    RowLength {
        /// Actual byte length received.
        actual: usize,
        /// Expected wire row length.
        expected: usize,
    },
    /// CSV declared an unsupported `# keel_trace_version=N`.
    UnsupportedVersion(u32),
    /// A `#` metadata line appeared after the header or data rows.
    MetadataAfterRows {
        /// One-based line number of the misplaced metadata line.
        line: usize,
    },
    /// A `#` metadata line contained an unrecognized or malformed key.
    UnknownMetadataKey {
        /// One-based line number of the metadata line.
        line: usize,
        /// Unrecognized key or field.
        key: String,
    },
    /// A `#` metadata value failed validation.
    InvalidMetadataValue {
        /// One-based line number of the metadata line.
        line: usize,
        /// Metadata key name.
        key: &'static str,
        /// Raw value string.
        value: String,
    },
    /// `stop_stage=false` was paired with a nonzero `stop_reason`.
    ConflictingStopMetadata {
        /// One-based line number of the metadata line.
        line: usize,
    },
    /// Metadata `count` did not match the parsed row count.
    MetadataCountMismatch {
        /// Row count declared in metadata.
        expected: usize,
        /// Actual row count parsed.
        actual: usize,
    },
    /// CSV input had no header line.
    MissingHeader,
    /// CSV header omitted a required column.
    MissingColumn {
        /// Name of the missing required column.
        column: &'static str,
    },
    /// CSV header listed the same column name twice.
    DuplicateColumn {
        /// One-based line number of the header line.
        line: usize,
        /// Duplicated column name.
        column: String,
    },
    /// A CSV data row did not have the same column count as the header.
    RowColumnCount {
        /// One-based line number of the row.
        line: usize,
        /// Expected number of columns.
        expected: usize,
        /// Actual number of values in the row.
        actual: usize,
    },
    /// A CSV row field could not be parsed into its target type.
    InvalidValue {
        /// One-based line number of the row.
        line: usize,
        /// Column name.
        column: &'static str,
        /// Raw field value.
        value: String,
    },
    /// A floating-point value was `NaN` or infinite during CSV read or write.
    NonFiniteValue {
        /// One-based CSV line number when reading, or `None` when writing.
        line: Option<usize>,
        /// Zero-based row index when writing, or `None` when reading.
        row: Option<usize>,
        /// Column or field name.
        column: &'static str,
    },
    /// A CSV row specified multiple mutually exclusive action markers.
    ConflictingActionMarkers {
        /// One-based line number of the row.
        line: usize,
    },
    /// Target page length did not match snapshot row count.
    TargetCountMismatch {
        /// Number of decoded targets.
        targets: usize,
        /// Number of snapshot rows.
        rows: usize,
    },
    /// Wrapping 32-bit trace clock stepped backward ambiguously.
    ClockRollback {
        /// Zero-based row index where rollback occurred.
        row: usize,
        /// Wrapping delta from the preceding timestamp.
        delta_ticks: u32,
    },
    /// Unwrapped 64-bit trace tick counter overflowed.
    ClockOverflow {
        /// Zero-based row index where overflow occurred.
        row: usize,
    },
    /// Trace contained no rows for rundown analysis.
    EmptyTrace,
    /// Action marker had an invalid parameter (such as non-positive brake amps).
    InvalidActionMarker {
        /// Zero-based row index.
        row: usize,
    },
    /// Brake or park marker appeared alongside a nonzero signed command.
    NonZeroMarkerCommand {
        /// Zero-based row index.
        row: usize,
    },
    /// Underlying I/O error while writing trace CSV output.
    Io {
        /// I/O error kind.
        kind: std::io::ErrorKind,
        /// Formatted I/O error message.
        message: String,
    },
}

impl From<std::io::Error> for TraceError {
    fn from(error: std::io::Error) -> Self {
        Self::Io {
            kind: error.kind(),
            message: error.to_string(),
        }
    }
}

impl core::fmt::Display for TraceError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::RowLength { actual, expected } => write!(
                f,
                "invalid Keel trace row length: expected {expected} bytes, got {actual}"
            ),
            Self::UnsupportedVersion(version) => write!(
                f,
                "unsupported Keel trace CSV version {version}; supported versions are 1 and 2"
            ),
            Self::MetadataAfterRows { line } => write!(
                f,
                "line {line}: Keel trace metadata cannot appear after header or data rows"
            ),
            Self::UnknownMetadataKey { line, key } => {
                write!(f, "line {line}: unknown Keel trace metadata key `{key}`")
            }
            Self::InvalidMetadataValue { line, key, value } => {
                write!(f, "line {line}: invalid {key} `{value}`")
            }
            Self::ConflictingStopMetadata { line } => write!(
                f,
                "line {line}: stop_stage=false cannot carry a nonzero stop_reason"
            ),
            Self::MetadataCountMismatch { expected, actual } => write!(
                f,
                "trace metadata count {expected} does not match {actual} rows"
            ),
            Self::MissingHeader => f.write_str("Keel trace CSV is missing its header"),
            Self::MissingColumn { column } => write!(
                f,
                "unsupported Keel trace CSV header: missing required column `{column}`"
            ),
            Self::DuplicateColumn { line, column } => {
                write!(f, "line {line}: duplicate Keel trace CSV column `{column}`")
            }
            Self::RowColumnCount {
                line,
                expected,
                actual,
            } => write!(
                f,
                "line {line}: expected {expected} columns, found {actual}"
            ),
            Self::InvalidValue {
                line,
                column,
                value,
            } => write!(f, "line {line}: invalid {column} `{value}`"),
            Self::NonFiniteValue { line, row, column } => match (line, row) {
                (Some(line), _) => write!(f, "line {line}: {column} must be finite"),
                (None, Some(row)) => write!(f, "row {row}: {column} must be finite"),
                (None, None) => write!(f, "{column} must be finite"),
            },
            Self::ConflictingActionMarkers { line } => write!(
                f,
                "line {line}: multiple mutually exclusive action markers in one row"
            ),
            Self::TargetCountMismatch { targets, rows } => write!(
                f,
                "target page count ({targets}) does not match trace row count ({rows})"
            ),
            Self::ClockRollback { row, delta_ticks } => write!(
                f,
                "ambiguous reverse step in Keel trace clock at row {row} (delta {delta_ticks} ticks)"
            ),
            Self::ClockOverflow { row } => {
                write!(f, "Keel trace clock tick counter overflowed at row {row}")
            }
            Self::EmptyTrace => f.write_str("cannot analyze an empty Keel trace"),
            Self::InvalidActionMarker { row } => {
                write!(f, "inconsistent brake or park marker at trace row {row}")
            }
            Self::NonZeroMarkerCommand { row } => write!(
                f,
                "brake or park marker has nonzero signed command at trace row {row}"
            ),
            Self::Io { message, .. } => f.write_str(message),
        }
    }
}

impl std::error::Error for TraceError {}

/// Decode one 24-byte `keel_protocol::TraceRow` using firmware quantization scales.
///
/// # Errors
///
/// Returns [`TraceError::RowLength`] when the payload length is not the wire row length.
pub fn decode_trace_row(bytes: &[u8]) -> Result<DecodedTraceRow, TraceError> {
    let row = WireTraceRow::decode(bytes).ok_or(TraceError::RowLength {
        actual: bytes.len(),
        expected: WireTraceRow::WIRE_LEN,
    })?;
    Ok(DecodedTraceRow {
        time_ticks: row.time_ticks,
        dt_s: Some(f32::from(row.period_us) / MICROS_PER_SECOND),
        cmd_age_ticks: (row.command_age_ticks != u16::MAX).then_some(row.command_age_ticks),
        pitch_rad: f32::from(row.pitch) / PITCH_COUNTS_PER_RAD,
        rate_rad_s: f32::from(row.rate) / RATE_COUNTS_PER_RAD_S,
        speed_mps: f32::from(row.speed) / SPEED_COUNTS_PER_MPS,
        erpm: f32::from(row.erpm),
        iq_a: f32::from(row.iq) / CURRENT_COUNTS_PER_AMP,
        cmd_a: f32::from(row.amps) / CURRENT_COUNTS_PER_AMP,
        action: None,
        elapsed_s: None,
        cmd_time_s: None,
        adc0_v: Some(f32::from(row.adc0) / ADC_COUNTS_PER_VOLT),
        adc1_v: Some(f32::from(row.adc1) / ADC_COUNTS_PER_VOLT),
    })
}

struct CsvMetadata {
    id: u32,
    expected_count: Option<usize>,
    stopped: bool,
    stop_reason: u8,
    stop_line: usize,
    version: u32,
}

impl Default for CsvMetadata {
    fn default() -> Self {
        Self {
            id: 0,
            expected_count: None,
            stopped: false,
            stop_reason: 0,
            stop_line: 1,
            version: 1,
        }
    }
}

fn parse_metadata_line(
    metadata: &str,
    line_number: usize,
    state: &mut CsvMetadata,
) -> Result<(), TraceError> {
    for field in metadata.split_whitespace() {
        let Some((key, value)) = field.split_once('=') else {
            return Err(TraceError::UnknownMetadataKey {
                line: line_number,
                key: field.to_owned(),
            });
        };
        match key {
            "keel_trace_version" => {
                let parsed =
                    value
                        .parse::<u32>()
                        .map_err(|_| TraceError::InvalidMetadataValue {
                            line: line_number,
                            key: "keel_trace_version",
                            value: value.to_owned(),
                        })?;
                if parsed != 1 && parsed != 2 {
                    return Err(TraceError::UnsupportedVersion(parsed));
                }
                state.version = parsed;
            }
            "snapshot_id" => state.id = parse_metadata_u32(value, "snapshot_id", line_number)?,
            "count" => {
                state.expected_count = Some(parse_metadata_usize(value, "count", line_number)?);
            }
            "stop_stage" => {
                state.stopped =
                    value
                        .parse::<bool>()
                        .map_err(|_| TraceError::InvalidMetadataValue {
                            line: line_number,
                            key: "stop_stage",
                            value: value.to_owned(),
                        })?;
                state.stop_line = line_number;
            }
            "stop_reason" => {
                state.stop_reason =
                    value
                        .parse::<u8>()
                        .map_err(|_| TraceError::InvalidMetadataValue {
                            line: line_number,
                            key: "stop_reason",
                            value: value.to_owned(),
                        })?;
                state.stop_line = line_number;
            }
            other => {
                return Err(TraceError::UnknownMetadataKey {
                    line: line_number,
                    key: other.to_owned(),
                });
            }
        }
    }
    Ok(())
}

/// Read a versioned Keel trace CSV while retaining support for the original headers.
///
/// The original format has no version marker. Its named columns identify version 1.
/// Newer files may set `# keel_trace_version=N`. Unknown versions fail explicitly.
/// The `dt_s`, `cmd_age_ticks`, `adc0_v`, and `adc1_v` columns are optional for old
/// recordings. Absent values remain `None`. Aligned files may include `brake_a` and
/// `park_zero_duty` to distinguish the brake request and parked output from drive
/// targets and measured `iq_a`.
///
/// # Errors
///
/// Returns a [`TraceError`] for an unsupported version, metadata after header/rows,
/// unknown metadata key, missing required column, malformed metadata, row width
/// mismatch, conflicting action markers, invalid number, or non-finite physical value.
pub fn read_trace_csv(input: &str) -> Result<TraceSnapshot, TraceError> {
    let mut metadata = CsvMetadata::default();
    let mut header = None;
    let mut rows = Vec::new();

    for (line_index, raw_line) in input.lines().enumerate() {
        let line_number = line_index + 1;
        let line = raw_line.trim();
        if line.is_empty() {
            continue;
        }
        if let Some(meta) = line.strip_prefix('#') {
            if header.is_some() || !rows.is_empty() {
                return Err(TraceError::MetadataAfterRows { line: line_number });
            }
            parse_metadata_line(meta, line_number, &mut metadata)?;
            continue;
        }

        let Some(columns) = header.as_deref() else {
            let columns = line.split(',').map(str::trim).collect::<Vec<_>>();
            validate_header(&columns, line_number)?;
            header = Some(columns);
            continue;
        };

        rows.push(parse_csv_row(line, line_number, columns)?);
    }

    let Some(columns) = header.as_deref() else {
        return Err(TraceError::MissingHeader);
    };
    if metadata.version == 2 {
        for required in ["elapsed_s", "cmd_time_s", "target_pitch_rad"] {
            if !columns.contains(&required) {
                return Err(TraceError::MissingColumn { column: required });
            }
        }
    }
    if !metadata.stopped && metadata.stop_reason != 0 {
        return Err(TraceError::ConflictingStopMetadata {
            line: metadata.stop_line,
        });
    }
    if let Some(expected) = metadata.expected_count
        && expected != rows.len()
    {
        return Err(TraceError::MetadataCountMismatch {
            expected,
            actual: rows.len(),
        });
    }

    Ok(TraceSnapshot {
        id: metadata.id,
        stop: TraceStopState::from_wire(metadata.stopped, metadata.stop_reason),
        rows,
    })
}

fn parse_finite_f32(
    raw: &str,
    column: &'static str,
    line_number: usize,
) -> Result<f32, TraceError> {
    let parsed = raw.parse::<f32>().map_err(|_| TraceError::InvalidValue {
        line: line_number,
        column,
        value: raw.to_owned(),
    })?;
    if parsed.is_finite() {
        Ok(parsed)
    } else {
        Err(TraceError::NonFiniteValue {
            line: Some(line_number),
            row: None,
            column,
        })
    }
}

fn parse_finite_f64(
    raw: &str,
    column: &'static str,
    line_number: usize,
) -> Result<f64, TraceError> {
    let parsed = raw.parse::<f64>().map_err(|_| TraceError::InvalidValue {
        line: line_number,
        column,
        value: raw.to_owned(),
    })?;
    if parsed.is_finite() {
        Ok(parsed)
    } else {
        Err(TraceError::NonFiniteValue {
            line: Some(line_number),
            row: None,
            column,
        })
    }
}

fn parse_csv_row(
    line: &str,
    line_number: usize,
    columns: &[&str],
) -> Result<DecodedTraceRow, TraceError> {
    let values = line.split(',').map(str::trim).collect::<Vec<_>>();
    if values.len() != columns.len() {
        return Err(TraceError::RowColumnCount {
            line: line_number,
            expected: columns.len(),
            actual: values.len(),
        });
    }

    let value = |name: &str| -> Option<&str> {
        columns
            .iter()
            .position(|column| *column == name)
            .and_then(|index| values.get(index).copied())
    };
    let number = |name: &'static str| -> Result<f32, TraceError> {
        let raw = value(name).ok_or(TraceError::MissingColumn { column: name })?;
        parse_finite_f32(raw, name, line_number)
    };
    let optional_number = |name: &'static str| -> Result<Option<f32>, TraceError> {
        value(name)
            .filter(|raw| !raw.is_empty())
            .map(|raw| parse_finite_f32(raw, name, line_number))
            .transpose()
    };
    let optional_f64 = |name: &'static str| -> Result<Option<f64>, TraceError> {
        value(name)
            .filter(|raw| !raw.is_empty())
            .map(|raw| parse_finite_f64(raw, name, line_number))
            .transpose()
    };

    let time_ticks = parse_u32(
        value("time_ticks").ok_or(TraceError::MissingColumn {
            column: "time_ticks",
        })?,
        "time_ticks",
        line_number,
    )?;
    let cmd_age_ticks = value("cmd_age_ticks")
        .filter(|raw| !raw.is_empty())
        .map(|raw| {
            raw.parse::<u16>().map_err(|_| TraceError::InvalidValue {
                line: line_number,
                column: "cmd_age_ticks",
                value: raw.to_owned(),
            })
        })
        .transpose()?
        .filter(|age| *age != u16::MAX);
    let target_pitch_rad = optional_number("target_pitch_rad")?;
    let brake_a = optional_number("brake_a")?;
    let park_zero_duty =
        parse_optional_bool(value("park_zero_duty"), "park_zero_duty", line_number)?;
    let action = parse_action_marker(target_pitch_rad, brake_a, park_zero_duty, line_number)?;

    Ok(DecodedTraceRow {
        time_ticks,
        dt_s: optional_number("dt_s")?,
        cmd_age_ticks,
        pitch_rad: number("pitch_rad")?,
        rate_rad_s: number("rate_rad_s")?,
        speed_mps: number("speed_mps")?,
        erpm: number("erpm")?,
        iq_a: number("iq_a")?,
        cmd_a: number("cmd_a")?,
        action,
        elapsed_s: optional_f64("elapsed_s")?,
        cmd_time_s: optional_f64("cmd_time_s")?,
        adc0_v: optional_number("adc0_v")?,
        adc1_v: optional_number("adc1_v")?,
    })
}

fn parse_action_marker(
    target_pitch_rad: Option<f32>,
    brake_a: Option<f32>,
    park_zero_duty: Option<bool>,
    line_number: usize,
) -> Result<Option<TraceActionMarker>, TraceError> {
    match (target_pitch_rad, brake_a, park_zero_duty) {
        (Some(pitch), None, None | Some(false)) => Ok(Some(TraceActionMarker::TargetPitch(pitch))),
        (None, Some(amps), None | Some(false)) => Ok(Some(TraceActionMarker::Brake(amps))),
        (None, None, Some(true)) => Ok(Some(TraceActionMarker::ParkZeroDuty)),
        (None, None, None | Some(false)) => Ok(None),
        _ => Err(TraceError::ConflictingActionMarkers { line: line_number }),
    }
}

fn parse_optional_bool(
    raw: Option<&str>,
    name: &'static str,
    line_number: usize,
) -> Result<Option<bool>, TraceError> {
    raw.filter(|value| !value.is_empty())
        .map(|value| match value {
            "true" => Ok(true),
            "false" => Ok(false),
            _ => Err(TraceError::InvalidValue {
                line: line_number,
                column: name,
                value: value.to_owned(),
            }),
        })
        .transpose()
}

/// Add target pitch and aligned clock columns to a decoded v2 trace snapshot.
///
/// `targets` contains one optional target per acquisition, in snapshot order.
/// The 32-bit acquisition clock is unwrapped modulo 2^32. Reverse steps that
/// cannot be distinguished from a clock discontinuity are rejected.
///
/// # Errors
///
/// Returns [`TraceError::TargetCountMismatch`] if target count differs from row count,
/// or [`TraceError::ClockRollback`] / [`TraceError::ClockOverflow`] if clock order is
/// ambiguous or overflows.
pub fn align_trace_snapshot(
    snapshot: &mut TraceSnapshot,
    targets: &[Option<i16>],
) -> Result<(), TraceError> {
    if targets.len() != snapshot.rows.len() {
        return Err(TraceError::TargetCountMismatch {
            targets: targets.len(),
            rows: snapshot.rows.len(),
        });
    }
    align_trace_clock(snapshot)?;
    for (row, target) in snapshot.rows.iter_mut().zip(targets) {
        row.action = match target {
            Some(value) if *value == keel_protocol::TRACE_BRAKE_6A => {
                Some(TraceActionMarker::Brake(6.0))
            }
            Some(value) if *value == keel_protocol::TRACE_PARK_ZERO_DUTY => {
                Some(TraceActionMarker::ParkZeroDuty)
            }
            Some(value) if *value != i16::MIN => Some(TraceActionMarker::TargetPitch(
                f32::from(*value) / PITCH_COUNTS_PER_RAD,
            )),
            _ => None,
        };
    }
    Ok(())
}

/// Recompute aligned clock columns while preserving target values already in a CSV.
///
/// Leaves `snapshot` untouched if any row fails clock validation.
///
/// # Errors
///
/// Returns [`TraceError::ClockRollback`] when a reverse clock step is ambiguous, or
/// [`TraceError::ClockOverflow`] if the unwrapped tick counter overflows `u64`.
pub fn align_trace_clock(snapshot: &mut TraceSnapshot) -> Result<(), TraceError> {
    let mut aligned = Vec::with_capacity(snapshot.rows.len());
    let mut elapsed_ticks = 0_u64;
    let mut previous = None;
    for (row_index, row) in snapshot.rows.iter().enumerate() {
        if let Some(last) = previous {
            let delta = row.time_ticks.wrapping_sub(last);
            if delta >= (1_u32 << 31) {
                return Err(TraceError::ClockRollback {
                    row: row_index,
                    delta_ticks: delta,
                });
            }
            elapsed_ticks = elapsed_ticks
                .checked_add(u64::from(delta))
                .ok_or(TraceError::ClockOverflow { row: row_index })?;
        }
        let elapsed_as_f64_ticks = ticks_as_f64(elapsed_ticks);
        let elapsed_seconds = elapsed_as_f64_ticks / 10_000.0;
        let cmd_time_s = row
            .cmd_age_ticks
            .filter(|age| *age != MAX_MEASURED_COMMAND_AGE_TICKS)
            .map(|age| (elapsed_as_f64_ticks - f64::from(age)) / 10_000.0);
        aligned.push((elapsed_seconds, cmd_time_s));
        previous = Some(row.time_ticks);
    }
    for (row, (elapsed_s, cmd_time_s)) in snapshot.rows.iter_mut().zip(aligned) {
        row.elapsed_s = Some(elapsed_s);
        row.cmd_time_s = cmd_time_s;
    }
    Ok(())
}

fn ticks_as_f64(ticks: u64) -> f64 {
    let [b0, b1, b2, b3, b4, b5, b6, b7] = ticks.to_le_bytes();
    let low = u32::from_le_bytes([b0, b1, b2, b3]);
    let high = u32::from_le_bytes([b4, b5, b6, b7]);
    f64::from(high) * 4_294_967_296.0 + f64::from(low)
}

fn require_finite_f32(
    value: f32,
    row_index: usize,
    column: &'static str,
) -> Result<(), TraceError> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(TraceError::NonFiniteValue {
            line: None,
            row: Some(row_index),
            column,
        })
    }
}

fn require_finite_f64(
    value: f64,
    row_index: usize,
    column: &'static str,
) -> Result<(), TraceError> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(TraceError::NonFiniteValue {
            line: None,
            row: Some(row_index),
            column,
        })
    }
}

fn validate_v1_write_floats(rows: &[DecodedTraceRow]) -> Result<(), TraceError> {
    for (row_index, row) in rows.iter().enumerate() {
        if let Some(dt_s) = row.dt_s {
            require_finite_f32(dt_s, row_index, "dt_s")?;
        }
        require_finite_f32(row.pitch_rad, row_index, "pitch_rad")?;
        require_finite_f32(row.rate_rad_s, row_index, "rate_rad_s")?;
        require_finite_f32(row.speed_mps, row_index, "speed_mps")?;
        require_finite_f32(row.erpm, row_index, "erpm")?;
        require_finite_f32(row.iq_a, row_index, "iq_a")?;
        require_finite_f32(row.cmd_a, row_index, "cmd_a")?;
        if let Some(adc0_v) = row.adc0_v {
            require_finite_f32(adc0_v, row_index, "adc0_v")?;
        }
        if let Some(adc1_v) = row.adc1_v {
            require_finite_f32(adc1_v, row_index, "adc1_v")?;
        }
    }
    Ok(())
}

fn validate_aligned_write_floats(rows: &[DecodedTraceRow]) -> Result<(), TraceError> {
    validate_v1_write_floats(rows)?;
    for (row_index, row) in rows.iter().enumerate() {
        if let Some(elapsed_s) = row.elapsed_s {
            require_finite_f64(elapsed_s, row_index, "elapsed_s")?;
        }
        if let Some(cmd_time_s) = row.cmd_time_s {
            require_finite_f64(cmd_time_s, row_index, "cmd_time_s")?;
        }
        match row.action {
            Some(TraceActionMarker::TargetPitch(pitch)) => {
                require_finite_f32(pitch, row_index, "target_pitch_rad")?;
            }
            Some(TraceActionMarker::Brake(amps)) => {
                require_finite_f32(amps, row_index, "brake_a")?;
            }
            Some(TraceActionMarker::ParkZeroDuty) | None => {}
        }
    }
    Ok(())
}

/// Write an aligned CSV while retaining every column in the original recording.
///
/// # Errors
///
/// Returns [`TraceError::NonFiniteValue`] if any float field is non-finite, or
/// [`TraceError::Io`] if writing or flushing fails.
pub fn write_aligned_trace_csv(
    out: &mut impl Write,
    snapshot: &TraceSnapshot,
) -> Result<(), TraceError> {
    validate_aligned_write_floats(&snapshot.rows)?;
    writeln!(
        out,
        "# keel_trace_version=2 snapshot_id={} count={} stop_stage={} stop_reason={}",
        snapshot.id,
        snapshot.count(),
        snapshot.stop.is_stopped(),
        snapshot.stop.wire_code(),
    )?;
    writeln!(
        out,
        "time_ticks,dt_s,cmd_age_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a,adc0_v,adc1_v,elapsed_s,cmd_time_s,target_pitch_rad,brake_a,park_zero_duty"
    )?;
    for row in &snapshot.rows {
        let (target_pitch_rad, brake_a, park_zero_duty) = match row.action {
            Some(TraceActionMarker::TargetPitch(v)) => {
                (format!("{v:.6}"), String::new(), String::new())
            }
            Some(TraceActionMarker::Brake(v)) => (String::new(), format!("{v:.3}"), String::new()),
            Some(TraceActionMarker::ParkZeroDuty) => {
                (String::new(), String::new(), String::from("true"))
            }
            None => (String::new(), String::new(), String::new()),
        };
        writeln!(
            out,
            "{},{},{},{:.6},{:.6},{:.6},{:.3},{:.3},{:.3},{},{},{},{},{target_pitch_rad},{brake_a},{park_zero_duty}",
            row.time_ticks,
            row.dt_s.map_or(String::new(), |v| format!("{v:.6}")),
            row.cmd_age_ticks.map_or(String::new(), |v| v.to_string()),
            row.pitch_rad,
            row.rate_rad_s,
            row.speed_mps,
            row.erpm,
            row.iq_a,
            row.cmd_a,
            row.adc0_v.map_or(String::new(), |v| format!("{v:.3}")),
            row.adc1_v.map_or(String::new(), |v| format!("{v:.3}")),
            row.elapsed_s.map_or(String::new(), |v| format!("{v:.6}")),
            row.cmd_time_s.map_or(String::new(), |v| format!("{v:.6}")),
        )?;
    }
    out.flush().map_err(TraceError::from)
}

/// Write a trace snapshot using the canonical Keel CSV header and metadata.
///
/// # Errors
///
/// Returns [`TraceError::NonFiniteValue`] if any float field is non-finite, or
/// [`TraceError::Io`] if writing or flushing fails.
pub fn write_trace_csv(out: &mut impl Write, snapshot: &TraceSnapshot) -> Result<(), TraceError> {
    validate_v1_write_floats(&snapshot.rows)?;
    writeln!(
        out,
        "# snapshot_id={} count={} stop_stage={} stop_reason={}",
        snapshot.id,
        snapshot.count(),
        snapshot.stop.is_stopped(),
        snapshot.stop.wire_code(),
    )?;
    writeln!(
        out,
        "time_ticks,dt_s,cmd_age_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a,adc0_v,adc1_v"
    )?;
    for row in &snapshot.rows {
        writeln!(
            out,
            "{},{},{},{:.6},{:.6},{:.6},{:.3},{:.3},{:.3},{},{}",
            row.time_ticks,
            row.dt_s
                .map_or(String::new(), |value| format!("{value:.6}")),
            row.cmd_age_ticks
                .map_or(String::new(), |value| value.to_string()),
            row.pitch_rad,
            row.rate_rad_s,
            row.speed_mps,
            row.erpm,
            row.iq_a,
            row.cmd_a,
            row.adc0_v
                .map_or(String::new(), |value| format!("{value:.3}")),
            row.adc1_v
                .map_or(String::new(), |value| format!("{value:.3}")),
        )?;
    }
    out.flush().map_err(TraceError::from)
}

fn validate_header(columns: &[&str], line_number: usize) -> Result<(), TraceError> {
    for required in [
        "time_ticks",
        "pitch_rad",
        "rate_rad_s",
        "speed_mps",
        "erpm",
        "iq_a",
        "cmd_a",
    ] {
        if !columns.contains(&required) {
            return Err(TraceError::MissingColumn { column: required });
        }
    }
    let mut seen = std::collections::BTreeSet::new();
    for column in columns {
        if !seen.insert(column) {
            return Err(TraceError::DuplicateColumn {
                line: line_number,
                column: (*column).to_owned(),
            });
        }
    }
    Ok(())
}

fn parse_metadata_u32(raw: &str, name: &'static str, line: usize) -> Result<u32, TraceError> {
    raw.parse::<u32>()
        .map_err(|_| TraceError::InvalidMetadataValue {
            line,
            key: name,
            value: raw.to_owned(),
        })
}

fn parse_metadata_usize(raw: &str, name: &'static str, line: usize) -> Result<usize, TraceError> {
    raw.parse::<usize>()
        .map_err(|_| TraceError::InvalidMetadataValue {
            line,
            key: name,
            value: raw.to_owned(),
        })
}

fn parse_u32(raw: &str, name: &'static str, line: usize) -> Result<u32, TraceError> {
    raw.parse::<u32>().map_err(|_| TraceError::InvalidValue {
        line,
        column: name,
        value: raw.to_owned(),
    })
}

#[cfg(test)]
mod stop_name_tests {
    use super::*;

    fn snapshot(stopped: bool, stop_reason: u8) -> TraceSnapshot {
        TraceSnapshot {
            id: 1,
            stop: TraceStopState::from_wire(stopped, stop_reason),
            rows: Vec::new(),
        }
    }

    #[test]
    fn disarmed_and_passive_zero_reasons_have_distinct_names() {
        assert_eq!(snapshot(true, 0).stop_name(), "disarmed");
        assert_eq!(snapshot(false, 0).stop_name(), "none");
        assert_eq!(snapshot(true, 7).stop_name(), "limits_unspecified");
        assert_eq!(snapshot(true, 250).stop_name(), "unknown");
        assert_eq!(snapshot(true, 0).count(), 0);
    }
}

#[cfg(test)]
mod aligned_tests {
    use super::*;

    fn row(time_ticks: u32, age: Option<u16>) -> DecodedTraceRow {
        DecodedTraceRow {
            time_ticks,
            dt_s: Some(0.001),
            cmd_age_ticks: age,
            pitch_rad: 0.1,
            rate_rad_s: 0.2,
            speed_mps: 1.0,
            erpm: 100.0,
            iq_a: 2.0,
            cmd_a: 3.0,
            action: None,
            elapsed_s: None,
            cmd_time_s: None,
            adc0_v: Some(1.0),
            adc1_v: Some(2.0),
        }
    }

    #[test]
    fn aligns_rollover_and_preserves_missing_and_saturated_command_times() {
        let mut capture = TraceSnapshot {
            id: 9,
            stop: TraceStopState::from_wire(true, 2),
            rows: vec![
                row(u32::MAX - 4, Some(50)),
                row(5, Some(MAX_MEASURED_COMMAND_AGE_TICKS)),
                row(15, None),
            ],
        };
        assert_eq!(capture.count(), 3);
        align_trace_snapshot(&mut capture, &[Some(-1250), None, Some(500)]).unwrap();
        assert_eq!(capture.rows[0].elapsed_s, Some(0.0));
        assert_eq!(capture.rows[1].elapsed_s, Some(0.001));
        assert_eq!(capture.rows[0].cmd_time_s, Some(-0.005));
        assert_eq!(capture.rows[1].cmd_time_s, None);
        assert_eq!(capture.rows[2].cmd_time_s, None);
        assert_eq!(
            capture.rows[0].action,
            Some(TraceActionMarker::TargetPitch(-0.125))
        );
        let mut csv = Vec::new();
        write_aligned_trace_csv(&mut csv, &capture).unwrap();
        let restored = read_trace_csv(std::str::from_utf8(&csv).unwrap()).unwrap();
        assert_eq!(restored.count(), 3);
        assert_eq!(restored.stop, TraceStopState::Unknown(2));
        assert_eq!(
            restored.rows[0].action,
            Some(TraceActionMarker::TargetPitch(-0.125))
        );
        assert_eq!(restored.rows[1].cmd_time_s, None);
    }

    #[test]
    fn rejects_ambiguous_reverse_clock_steps_atomically() {
        let mut capture = TraceSnapshot {
            id: 1,
            stop: TraceStopState::Running,
            rows: vec![row(100, Some(10)), row(120, Some(10)), row(99, None)],
        };
        let err = align_trace_clock(&mut capture).unwrap_err();
        assert!(matches!(
            err,
            TraceError::ClockRollback {
                row: 2,
                delta_ticks: _
            }
        ));
        assert_eq!(capture.rows[0].elapsed_s, None);
        assert_eq!(capture.rows[0].cmd_time_s, None);
        assert_eq!(capture.rows[1].elapsed_s, None);
        assert_eq!(capture.rows[1].cmd_time_s, None);
    }

    #[test]
    fn aligned_output_markers_round_trip_without_becoming_pitch_targets() {
        let mut capture = TraceSnapshot {
            id: 4,
            stop: TraceStopState::from_wire(true, 8),
            rows: vec![row(100, Some(20)), row(120, Some(20)), row(140, Some(20))],
        };
        align_trace_snapshot(
            &mut capture,
            &[
                Some(1_250),
                Some(keel_protocol::TRACE_BRAKE_6A),
                Some(keel_protocol::TRACE_PARK_ZERO_DUTY),
            ],
        )
        .unwrap();

        assert_eq!(
            capture.rows[0].action,
            Some(TraceActionMarker::TargetPitch(0.125))
        );
        assert_eq!(capture.rows[1].action, Some(TraceActionMarker::Brake(6.0)));
        assert_eq!(
            capture.rows[2].action,
            Some(TraceActionMarker::ParkZeroDuty)
        );
        assert!((capture.rows[1].cmd_a - 3.0).abs() < f32::EPSILON);
        assert!((capture.rows[1].iq_a - 2.0).abs() < f32::EPSILON);

        let mut csv = Vec::new();
        write_aligned_trace_csv(&mut csv, &capture).unwrap();
        let csv = String::from_utf8(csv).unwrap();
        assert!(csv.contains("target_pitch_rad,brake_a,park_zero_duty"));
        assert!(!csv.contains("-3.2767"));
        let restored = read_trace_csv(&csv).unwrap();
        assert_eq!(
            restored.rows[0].action,
            Some(TraceActionMarker::TargetPitch(0.125))
        );
        assert_eq!(restored.rows[1].action, Some(TraceActionMarker::Brake(6.0)));
        assert_eq!(
            restored.rows[2].action,
            Some(TraceActionMarker::ParkZeroDuty)
        );
        assert_eq!(restored.rows[1].cmd_time_s, Some(0.0));
    }

    #[test]
    fn hardens_csv_metadata_markers_and_non_finite_writes() {
        let after_rows = "time_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a\n10,0,0,0,0,0,0\n# snapshot_id=1\n";
        assert_eq!(
            read_trace_csv(after_rows).unwrap_err(),
            TraceError::MetadataAfterRows { line: 3 }
        );

        let unknown_meta =
            "# unknown_key=1\ntime_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a\n";
        assert_eq!(
            read_trace_csv(unknown_meta).unwrap_err(),
            TraceError::UnknownMetadataKey {
                line: 1,
                key: String::from("unknown_key"),
            }
        );

        let conflicting_markers = "time_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a,target_pitch_rad,brake_a,park_zero_duty\n10,0,0,0,0,0,0,0.1,6.0,\n";
        assert_eq!(
            read_trace_csv(conflicting_markers).unwrap_err(),
            TraceError::ConflictingActionMarkers { line: 2 }
        );

        let mut bad_row = row(10, None);
        bad_row.pitch_rad = f32::NAN;
        let bad_v1 = TraceSnapshot {
            id: 1,
            stop: TraceStopState::Running,
            rows: vec![bad_row],
        };
        let mut out = Vec::new();
        assert_eq!(
            write_trace_csv(&mut out, &bad_v1).unwrap_err(),
            TraceError::NonFiniteValue {
                line: None,
                row: Some(0),
                column: "pitch_rad",
            }
        );
        assert!(out.is_empty());

        let mut bad_aligned_row = row(10, None);
        bad_aligned_row.action = Some(TraceActionMarker::Brake(f32::INFINITY));
        let bad_v2 = TraceSnapshot {
            id: 1,
            stop: TraceStopState::Running,
            rows: vec![bad_aligned_row],
        };
        assert_eq!(
            write_aligned_trace_csv(&mut out, &bad_v2).unwrap_err(),
            TraceError::NonFiniteValue {
                line: None,
                row: Some(0),
                column: "brake_a",
            }
        );
        assert!(out.is_empty());

        assert_eq!(
            decode_trace_row(&[0_u8; 3]).unwrap_err(),
            TraceError::RowLength {
                actual: 3,
                expected: WireTraceRow::WIRE_LEN,
            }
        );
    }
}
