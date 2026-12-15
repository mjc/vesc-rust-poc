//! Shared Keel trace recording model, wire decoding, and CSV compatibility.

use std::io::Write;

use keel_protocol::TraceRow as WireTraceRow;

const PITCH_COUNTS_PER_RAD: f32 = 10_000.0;
const RATE_COUNTS_PER_RAD_S: f32 = 1_000.0;
const SPEED_COUNTS_PER_MPS: f32 = 1_000.0;
const CURRENT_COUNTS_PER_AMP: f32 = 200.0;
const ADC_COUNTS_PER_VOLT: f32 = 1_000.0;
const MICROS_PER_SECOND: f32 = 1_000_000.0;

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
    /// Left footpad ADC voltage in volts, when present in the recording.
    pub adc0_v: Option<f32>,
    /// Right footpad ADC voltage in volts, when present in the recording.
    pub adc1_v: Option<f32>,
}

/// A validated trace snapshot with rows in oldest-first order.
#[derive(Clone, Debug, PartialEq)]
pub struct TraceSnapshot {
    /// Snapshot identifier, or zero for legacy recordings without metadata.
    pub id: u32,
    /// Number of rows in the snapshot.
    pub count: usize,
    /// Whether the snapshot was frozen due to a stop condition.
    pub stopped: bool,
    /// Firmware stop code, or zero when passive or absent.
    pub stop_reason: u8,
    /// Decoded rows ordered oldest-first.
    pub rows: Vec<DecodedTraceRow>,
}

impl TraceSnapshot {
    /// Return the stable human-readable name for a known stop reason.
    #[must_use]
    pub fn stop_name(&self) -> &'static str {
        if self.stopped && self.stop_reason == keel_protocol::StopReason::None.id() {
            "disarmed"
        } else {
            stop_reason_name(self.stop_reason)
        }
    }
}

/// Return the stable name for a trace stop-reason code, or `unknown` for an
/// unrecognized legacy code.
#[must_use]
pub fn stop_reason_name(code: u8) -> &'static str {
    keel_protocol::StopReason::from_wire_id(code)
        .map_or("unknown", keel_protocol::StopReason::as_str)
}

/// A trace CSV was malformed or declared an unsupported recording version.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TraceCsvError(String);

impl TraceCsvError {
    fn new(message: impl Into<String>) -> Self {
        Self(message.into())
    }
}

impl core::fmt::Display for TraceCsvError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for TraceCsvError {}

/// Decode one 24-byte `keel_protocol::TraceRow` using firmware quantization scales.
///
/// # Errors
///
/// Returns an error when the payload length is not the wire row length.
pub fn decode_trace_row(bytes: &[u8]) -> Result<DecodedTraceRow, TraceCsvError> {
    let row = WireTraceRow::decode(bytes)
        .ok_or_else(|| TraceCsvError::new("invalid Keel trace row length"))?;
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
        adc0_v: Some(f32::from(row.adc0) / ADC_COUNTS_PER_VOLT),
        adc1_v: Some(f32::from(row.adc1) / ADC_COUNTS_PER_VOLT),
    })
}

/// Read a versioned Keel trace CSV while retaining support for the original headers.
///
/// The original format has no version marker; its named columns identify version 1.
/// Newer files may set `# keel_trace_version=N`. Unknown versions fail explicitly.
/// The `dt_s`, `cmd_age_ticks`, `adc0_v`, and `adc1_v` columns are optional for old
/// recordings; absent values remain `None`.
///
/// # Errors
///
/// Returns an error for an unsupported version, missing required column, malformed
/// metadata, row width mismatch, invalid number, or non-finite physical value.
pub fn read_trace_csv(input: &str) -> Result<TraceSnapshot, TraceCsvError> {
    let mut id = 0;
    let mut expected_count = None;
    let mut stopped = false;
    let mut stop_reason = 0;
    let mut header = None;
    let mut rows = Vec::new();

    for (line_index, raw_line) in input.lines().enumerate() {
        let line = raw_line.trim();
        if line.is_empty() {
            continue;
        }
        if let Some(metadata) = line.strip_prefix('#') {
            for field in metadata.split_whitespace() {
                let (key, value) = field.split_once('=').unwrap_or((field, ""));
                match key {
                    "keel_trace_version" => {
                        let parsed = value.parse::<u32>().map_err(|_| {
                            TraceCsvError::new(format!(
                                "line {}: invalid Keel trace CSV version `{value}`",
                                line_index + 1
                            ))
                        })?;
                        if parsed != 1 {
                            return Err(TraceCsvError::new(format!(
                                "unsupported Keel trace CSV version {parsed}; supported version is 1"
                            )));
                        }
                    }
                    "snapshot_id" => id = parse_u32(value, "snapshot_id", line_index + 1)?,
                    "count" => {
                        expected_count = Some(parse_usize(value, "count", line_index + 1)?);
                    }
                    "stop_stage" => {
                        stopped = value.parse::<bool>().map_err(|_| {
                            TraceCsvError::new(format!(
                                "line {}: invalid stop_stage `{value}`",
                                line_index + 1
                            ))
                        })?;
                    }
                    "stop_reason" => {
                        stop_reason = value.parse::<u8>().map_err(|_| {
                            TraceCsvError::new(format!(
                                "line {}: invalid stop_reason `{value}`",
                                line_index + 1
                            ))
                        })?;
                    }
                    _ => {}
                }
            }
            continue;
        }

        if header.is_none() {
            let columns = line.split(',').map(str::trim).collect::<Vec<_>>();
            validate_header(&columns)?;
            header = Some(columns);
            continue;
        }

        let columns = header
            .as_deref()
            .ok_or_else(|| TraceCsvError::new("Keel trace CSV is missing its header"))?;
        rows.push(parse_csv_row(line, line_index + 1, columns)?);
    }

    if header.is_none() {
        return Err(TraceCsvError::new("Keel trace CSV is missing its header"));
    }
    if let Some(expected) = expected_count
        && expected != rows.len()
    {
        return Err(TraceCsvError::new(format!(
            "trace metadata count {expected} does not match {} rows",
            rows.len()
        )));
    }

    Ok(TraceSnapshot {
        id,
        count: rows.len(),
        stopped,
        stop_reason,
        rows,
    })
}

fn parse_csv_row(
    line: &str,
    line_number: usize,
    columns: &[&str],
) -> Result<DecodedTraceRow, TraceCsvError> {
    let values = line.split(',').map(str::trim).collect::<Vec<_>>();
    if values.len() != columns.len() {
        return Err(TraceCsvError::new(format!(
            "line {line_number}: expected {} columns, found {}",
            columns.len(),
            values.len()
        )));
    }

    let value = |name: &str| -> Option<&str> {
        columns
            .iter()
            .position(|column| *column == name)
            .and_then(|index| values.get(index).copied())
    };
    let number = |name: &str| -> Result<f32, TraceCsvError> {
        let raw = value(name).ok_or_else(|| TraceCsvError::new(format!("missing {name}")))?;
        let parsed = raw.parse::<f32>().map_err(|_| {
            TraceCsvError::new(format!("line {line_number}: invalid {name} `{raw}`"))
        })?;
        if !parsed.is_finite() {
            return Err(TraceCsvError::new(format!(
                "line {line_number}: {name} must be finite"
            )));
        }
        Ok(parsed)
    };
    let optional_number = |name: &str| -> Result<Option<f32>, TraceCsvError> {
        value(name)
            .filter(|raw| !raw.is_empty())
            .map(|raw| {
                let parsed = raw.parse::<f32>().map_err(|_| {
                    TraceCsvError::new(format!("line {line_number}: invalid {name} `{raw}`"))
                })?;
                if parsed.is_finite() {
                    Ok(parsed)
                } else {
                    Err(TraceCsvError::new(format!(
                        "line {line_number}: {name} must be finite"
                    )))
                }
            })
            .transpose()
    };

    let time_ticks = parse_u32(
        value("time_ticks")
            .ok_or_else(|| TraceCsvError::new("missing required time_ticks column"))?,
        "time_ticks",
        line_number,
    )?;
    let cmd_age_ticks = value("cmd_age_ticks")
        .filter(|raw| !raw.is_empty())
        .map(|raw| {
            raw.parse::<u16>().map_err(|_| {
                TraceCsvError::new(format!("line {line_number}: invalid cmd_age_ticks `{raw}`"))
            })
        })
        .transpose()?
        .filter(|age| *age != u16::MAX);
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
        adc0_v: optional_number("adc0_v")?,
        adc1_v: optional_number("adc1_v")?,
    })
}

/// Write a trace snapshot using the canonical Keel CSV header and metadata.
///
/// # Errors
///
/// Returns an error if writing or flushing fails.
pub fn write_trace_csv(
    out: &mut impl Write,
    snapshot: &TraceSnapshot,
) -> Result<(), std::io::Error> {
    writeln!(
        out,
        "# snapshot_id={} count={} stop_stage={} stop_reason={}",
        snapshot.id, snapshot.count, snapshot.stopped, snapshot.stop_reason,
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
    out.flush()
}

fn validate_header(columns: &[&str]) -> Result<(), TraceCsvError> {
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
            return Err(TraceCsvError::new(format!(
                "unsupported Keel trace CSV header: missing required column `{required}`"
            )));
        }
    }
    let mut seen = std::collections::BTreeSet::new();
    for column in columns {
        if !seen.insert(column) {
            return Err(TraceCsvError::new(format!(
                "duplicate Keel trace CSV column `{column}`"
            )));
        }
    }
    Ok(())
}

fn parse_u32(raw: &str, name: &str, line: usize) -> Result<u32, TraceCsvError> {
    raw.parse::<u32>()
        .map_err(|_| TraceCsvError::new(format!("line {line}: invalid {name} `{raw}`")))
}

fn parse_usize(raw: &str, name: &str, line: usize) -> Result<usize, TraceCsvError> {
    raw.parse::<usize>()
        .map_err(|_| TraceCsvError::new(format!("line {line}: invalid {name} `{raw}`")))
}

#[cfg(test)]
mod stop_name_tests {
    use super::*;

    fn snapshot(stopped: bool, stop_reason: u8) -> TraceSnapshot {
        TraceSnapshot {
            id: 1,
            count: 0,
            stopped,
            stop_reason,
            rows: Vec::new(),
        }
    }

    #[test]
    fn disarmed_and_passive_zero_reasons_have_distinct_names() {
        assert_eq!(snapshot(true, 0).stop_name(), "disarmed");
        assert_eq!(snapshot(false, 0).stop_name(), "none");
        assert_eq!(snapshot(true, 7).stop_name(), "limits_unspecified");
        assert_eq!(snapshot(true, 250).stop_name(), "unknown");
    }
}
