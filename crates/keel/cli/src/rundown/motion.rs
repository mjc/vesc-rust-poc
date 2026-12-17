//! Correlate a cargo-vescpkg motion log with a firmware trace clock.

use std::fmt;

/// Last recorded non-zero motion sample before zero ERPM (or end of log).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct MovingSample {
    pub(super) ms: f64,
    pub(super) erpm: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub(super) struct MotionSummary {
    pub(super) before_ms: f64,
    pub(super) before_erpm: f64,
    pub(super) first_after_ms: f64,
    pub(super) first_after_erpm: f64,
    pub(super) first_zero_ms: Option<f64>,
    pub(super) last_moving: Option<MovingSample>,
    pub(super) peak_abs_motor_a: f64,
    pub(super) fault_samples: usize,
    pub(super) max_gap_ms: f64,
    pub(super) samples_after: usize,
}

/// Error returned when a VESC motion CSV cannot be parsed or correlated with a trace anchor.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MotionLogError {
    /// Motion CSV contained no header row.
    EmptyLog,
    /// Motion CSV contained a header row but no data rows.
    NoDataRows,
    /// Required CSV column was absent from the header.
    MissingColumn {
        /// Name of the missing column.
        column: &'static str,
    },
    /// CSV header listed the same column more than once.
    DuplicateColumn {
        /// Name of the duplicated column.
        column: &'static str,
    },
    /// Data row column count did not match the header.
    RowFieldCount {
        /// One-based CSV line number.
        line: usize,
        /// Number of fields found in the row.
        actual: usize,
        /// Number of fields declared in the header.
        expected: usize,
    },
    /// Expected column index was missing from a parsed row.
    MissingField {
        /// One-based CSV line number.
        line: usize,
        /// Expected column name.
        column: &'static str,
    },
    /// Integer field failed parsing.
    InvalidInteger {
        /// One-based CSV line number.
        line: usize,
        /// Column name.
        column: &'static str,
        /// Raw cell string.
        value: String,
        /// Underlying integer parse error.
        source: std::num::ParseIntError,
    },
    /// Floating-point field failed parsing.
    InvalidNumber {
        /// One-based CSV line number.
        line: usize,
        /// Column name.
        column: &'static str,
        /// Raw cell string.
        value: String,
        /// Underlying float parse error.
        source: std::num::ParseFloatError,
    },
    /// Floating-point field was `NaN` or infinite.
    NonFiniteNumber {
        /// One-based CSV line number.
        line: usize,
        /// Column name.
        column: &'static str,
        /// Raw cell string.
        value: String,
    },
    /// `uptime_ms` exceeded the supported `u32` range for 10 kHz tick conversion.
    UptimeOutOfRange(u64),
    /// Motion log switched `controller_id` mid-file.
    DifferentControllerId {
        /// One-based CSV line number.
        line: usize,
        /// First observed controller ID.
        expected: u64,
        /// Controller ID encountered on this line.
        actual: u64,
    },
    /// Motion log reported multiple controllers rather than one.
    MultipleControllers {
        /// One-based CSV line number.
        line: usize,
        /// Reported controller count.
        count: u64,
    },
    /// Two consecutive rows resolved to identical 10 kHz clock ticks.
    RepeatedClockTicks,
    /// A row timestamp fell exactly half a 10 kHz clock epoch from the anchor.
    HalfEpochFromAnchor,
    /// Motion log timestamp stepped backward or jumped ambiguously.
    BackwardOrAmbiguousClock,
    /// `uptime_ms` reset or stepped backward.
    UptimeResetOrBackward,
    /// `uptime_ms` jumped by more than a full 10 kHz 32-bit epoch.
    EpochJumpAlias,
    /// Signed deltas from the anchor wrapped ambiguously across epochs.
    AmbiguousRepeatedEpoch,
    /// Motion log had no sample at or before the trace anchor.
    NoSampleAtOrBeforeAnchor,
    /// Motion log had no sample after the trace anchor.
    NoSampleAfterAnchor,
}

impl fmt::Display for MotionLogError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyLog => formatter.write_str("motion log is empty; expected a header row"),
            Self::NoDataRows => formatter.write_str("motion log has no data rows"),
            Self::MissingColumn { column } => {
                write!(formatter, "motion log is missing required column {column}")
            }
            Self::DuplicateColumn { column } => {
                write!(formatter, "motion log has duplicate column {column}")
            }
            Self::RowFieldCount {
                line,
                actual,
                expected,
            } => write!(
                formatter,
                "motion log row {line} has {actual} fields; expected {expected}"
            ),
            Self::MissingField { line, column } => write!(
                formatter,
                "motion log row {line} is missing required field {column}"
            ),
            Self::InvalidInteger {
                line,
                column,
                value,
                ..
            } => write!(
                formatter,
                "motion log row {line} has invalid integer {column}: {value:?}"
            ),
            Self::InvalidNumber {
                line,
                column,
                value,
                ..
            } => write!(
                formatter,
                "motion log row {line} has invalid number {column}: {value:?}"
            ),
            Self::NonFiniteNumber {
                line,
                column,
                value,
            } => write!(
                formatter,
                "motion log row {line} has non-finite number {column}: {value:?}"
            ),
            Self::UptimeOutOfRange(_) => {
                formatter.write_str("motion log uptime_ms exceeds the supported u32 range")
            }
            Self::DifferentControllerId { line, .. } => {
                write!(
                    formatter,
                    "motion log row {line} has a different controller_id"
                )
            }
            Self::MultipleControllers { line, count } => write!(
                formatter,
                "motion log row {line} reports {count} controllers; expected one"
            ),
            Self::RepeatedClockTicks => {
                formatter.write_str("motion log has repeated 10kHz clock ticks")
            }
            Self::HalfEpochFromAnchor => formatter.write_str(
                "motion log timestamp is exactly half a 10kHz clock epoch from the anchor",
            ),
            Self::BackwardOrAmbiguousClock => formatter
                .write_str("motion log uptime_ms runs backward or has an ambiguous clock jump"),
            Self::UptimeResetOrBackward => {
                formatter.write_str("motion log uptime_ms resets or runs backward")
            }
            Self::EpochJumpAlias => {
                formatter.write_str("motion log uptime_ms jump aliases a full 10kHz clock epoch")
            }
            Self::AmbiguousRepeatedEpoch => {
                formatter.write_str("motion log spans an ambiguous repeated 10kHz clock epoch")
            }
            Self::NoSampleAtOrBeforeAnchor => formatter
                .write_str("motion log does not overlap the anchor: no sample at or before it"),
            Self::NoSampleAfterAnchor => {
                formatter.write_str("motion log does not overlap the anchor: no sample after it")
            }
        }
    }
}

impl std::error::Error for MotionLogError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::InvalidInteger { source, .. } => Some(source),
            Self::InvalidNumber { source, .. } => Some(source),
            Self::EmptyLog
            | Self::NoDataRows
            | Self::MissingColumn { .. }
            | Self::DuplicateColumn { .. }
            | Self::RowFieldCount { .. }
            | Self::MissingField { .. }
            | Self::NonFiniteNumber { .. }
            | Self::UptimeOutOfRange(_)
            | Self::DifferentControllerId { .. }
            | Self::MultipleControllers { .. }
            | Self::RepeatedClockTicks
            | Self::HalfEpochFromAnchor
            | Self::BackwardOrAmbiguousClock
            | Self::UptimeResetOrBackward
            | Self::EpochJumpAlias
            | Self::AmbiguousRepeatedEpoch
            | Self::NoSampleAtOrBeforeAnchor
            | Self::NoSampleAfterAnchor => None,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Sample {
    uptime_ms: u64,
    ticks: u32,
    erpm: f64,
    motor_a: f64,
    fault: f64,
}

#[derive(Debug, Clone, Copy)]
struct ClockedSample {
    sample: Sample,
    delta_ticks: i32,
}

pub(super) fn summarize(input: &str, anchor_ticks: u32) -> Result<MotionSummary, MotionLogError> {
    let samples = parse_motion_log(input)?;
    let clocked = validate_and_clock(samples, anchor_ticks)?;
    let after_index = clocked.partition_point(|row| row.delta_ticks <= 0);
    let (before_rows, after) = clocked.split_at(after_index);
    let before = before_rows
        .last()
        .ok_or(MotionLogError::NoSampleAtOrBeforeAnchor)?;
    let first_after = after.first().ok_or(MotionLogError::NoSampleAfterAnchor)?;
    Ok(summarize_window(before, first_after, after))
}

fn parse_motion_log(input: &str) -> Result<Vec<Sample>, MotionLogError> {
    let mut lines = input.lines();
    let header_line = lines.next().ok_or(MotionLogError::EmptyLog)?;
    let headers: Vec<&str> = header_line.split(',').map(str::trim).collect();
    let uptime_index = unique_column(&headers, "uptime_ms")?;
    let erpm_index = unique_column(&headers, "erpm")?;
    let motor_index = unique_column(&headers, "motor_total_a")?;
    let fault_index = unique_column(&headers, "fault")?;
    let controller_id_column = unique_column(&headers, "controller_id")?;
    let controller_count_column = optional_unique_column(&headers, "controllers")?;

    let mut samples = Vec::new();
    let mut controller_id = None;
    for (line_index, line) in lines.enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        let line_number = line_index + 2;
        let row: Vec<&str> = line.split(',').map(str::trim).collect();
        if row.len() != headers.len() {
            return Err(MotionLogError::RowFieldCount {
                line: line_number,
                actual: row.len(),
                expected: headers.len(),
            });
        }
        let uptime_ms = parse_u64(
            field(&row, uptime_index, line_number, "uptime_ms")?,
            "uptime_ms",
            line_number,
        )?;
        let uptime_tick_base =
            u32::try_from(uptime_ms).map_err(|_| MotionLogError::UptimeOutOfRange(uptime_ms))?;
        let ticks = uptime_tick_base.wrapping_mul(10);
        let erpm = parse_finite(
            field(&row, erpm_index, line_number, "erpm")?,
            "erpm",
            line_number,
        )?;
        let motor_a = parse_finite(
            field(&row, motor_index, line_number, "motor_total_a")?,
            "motor_total_a",
            line_number,
        )?;
        let fault = parse_finite(
            field(&row, fault_index, line_number, "fault")?,
            "fault",
            line_number,
        )?;
        let row_controller_id = parse_u64(
            field(&row, controller_id_column, line_number, "controller_id")?,
            "controller_id",
            line_number,
        )?;
        if let Some(expected) = controller_id
            && expected != row_controller_id
        {
            return Err(MotionLogError::DifferentControllerId {
                line: line_number,
                expected,
                actual: row_controller_id,
            });
        }
        controller_id = Some(row_controller_id);
        if let Some(index) = controller_count_column {
            let controllers = parse_u64(
                field(&row, index, line_number, "controllers")?,
                "controllers",
                line_number,
            )?;
            if controllers != 1 {
                return Err(MotionLogError::MultipleControllers {
                    line: line_number,
                    count: controllers,
                });
            }
        }
        samples.push(Sample {
            uptime_ms,
            ticks,
            erpm,
            motor_a,
            fault,
        });
    }

    if samples.is_empty() {
        return Err(MotionLogError::NoDataRows);
    }

    Ok(samples)
}

fn validate_and_clock(
    samples: Vec<Sample>,
    anchor_ticks: u32,
) -> Result<Vec<ClockedSample>, MotionLogError> {
    let mut clocked = Vec::with_capacity(samples.len());
    let mut previous_ticks = None;
    let mut previous_delta = None;
    let mut previous_uptime_ms = None;
    for sample in samples {
        if previous_ticks.is_some_and(|previous| previous == sample.ticks) {
            return Err(MotionLogError::RepeatedClockTicks);
        }
        let delta_ticks = signed_tick_delta(sample.ticks, anchor_ticks);
        if delta_ticks == i32::MIN {
            return Err(MotionLogError::HalfEpochFromAnchor);
        }
        if let Some(previous) = previous_ticks {
            let step = signed_tick_delta(sample.ticks, previous);
            if step <= 0 {
                return Err(MotionLogError::BackwardOrAmbiguousClock);
            }
        }
        if let Some(previous_ms) = previous_uptime_ms {
            let elapsed_ms = sample
                .uptime_ms
                .checked_sub(previous_ms)
                .ok_or(MotionLogError::UptimeResetOrBackward)?;
            if elapsed_ms * 10 > u64::from(u32::MAX) {
                return Err(MotionLogError::EpochJumpAlias);
            }
        }
        if previous_delta.is_some_and(|previous| delta_ticks <= previous) {
            return Err(MotionLogError::AmbiguousRepeatedEpoch);
        }
        previous_ticks = Some(sample.ticks);
        previous_delta = Some(delta_ticks);
        previous_uptime_ms = Some(sample.uptime_ms);
        clocked.push(ClockedSample {
            sample,
            delta_ticks,
        });
    }
    Ok(clocked)
}

fn summarize_window(
    before: &ClockedSample,
    first_after: &ClockedSample,
    after: &[ClockedSample],
) -> MotionSummary {
    let mut has_moved = before.sample.erpm != 0.0;
    let mut first_zero = None;
    let mut last_moving = has_moved.then_some(before);
    let mut peak_abs_motor_a: f64 = 0.0;
    let mut fault_samples = 0;
    for row in after {
        let sample = row.sample;
        peak_abs_motor_a = peak_abs_motor_a.max(sample.motor_a.abs());
        if sample.fault != 0.0 {
            fault_samples += 1;
        }
        if first_zero.is_none() {
            if sample.erpm != 0.0 {
                has_moved = true;
                last_moving = Some(row);
            } else if has_moved {
                first_zero = Some(f64::from(row.delta_ticks) / 10.0);
            }
        }
    }

    let max_gap_ms = after
        .iter()
        .scan(before.delta_ticks, |previous_delta, row| {
            let gap = row.delta_ticks - *previous_delta;
            *previous_delta = row.delta_ticks;
            Some(f64::from(gap) / 10.0)
        })
        .fold(0.0_f64, f64::max);

    MotionSummary {
        before_ms: f64::from(before.delta_ticks) / 10.0,
        before_erpm: before.sample.erpm,
        first_after_ms: f64::from(first_after.delta_ticks) / 10.0,
        first_after_erpm: first_after.sample.erpm,
        first_zero_ms: first_zero,
        last_moving: last_moving.map(|row| MovingSample {
            ms: f64::from(row.delta_ticks) / 10.0,
            erpm: row.sample.erpm,
        }),
        peak_abs_motor_a,
        fault_samples,
        max_gap_ms,
        samples_after: after.len(),
    }
}

fn signed_tick_delta(ticks: u32, reference: u32) -> i32 {
    i32::from_ne_bytes(ticks.wrapping_sub(reference).to_ne_bytes())
}

fn unique_column(headers: &[&str], name: &'static str) -> Result<usize, MotionLogError> {
    let matches: Vec<usize> = headers
        .iter()
        .enumerate()
        .filter_map(|(index, header)| (*header == name).then_some(index))
        .collect();
    match matches.as_slice() {
        [index] => Ok(*index),
        [] => Err(MotionLogError::MissingColumn { column: name }),
        _ => Err(MotionLogError::DuplicateColumn { column: name }),
    }
}

fn optional_unique_column(
    headers: &[&str],
    name: &'static str,
) -> Result<Option<usize>, MotionLogError> {
    let matches: Vec<usize> = headers
        .iter()
        .enumerate()
        .filter_map(|(index, header)| (*header == name).then_some(index))
        .collect();
    match matches.as_slice() {
        [] => Ok(None),
        [index] => Ok(Some(*index)),
        _ => Err(MotionLogError::DuplicateColumn { column: name }),
    }
}

fn field<'a>(
    row: &'a [&str],
    index: usize,
    line: usize,
    column: &'static str,
) -> Result<&'a str, MotionLogError> {
    row.get(index)
        .copied()
        .ok_or(MotionLogError::MissingField { line, column })
}

fn parse_u64(value: &str, column: &'static str, line: usize) -> Result<u64, MotionLogError> {
    value
        .parse::<u64>()
        .map_err(|source| MotionLogError::InvalidInteger {
            line,
            column,
            value: value.to_owned(),
            source,
        })
}

fn parse_finite(value: &str, column: &'static str, line: usize) -> Result<f64, MotionLogError> {
    let parsed = value
        .parse::<f64>()
        .map_err(|source| MotionLogError::InvalidNumber {
            line,
            column,
            value: value.to_owned(),
            source,
        })?;
    if !parsed.is_finite() {
        return Err(MotionLogError::NonFiniteNumber {
            line,
            column,
            value: value.to_owned(),
        });
    }
    Ok(parsed)
}

#[cfg(test)]
mod tests;
