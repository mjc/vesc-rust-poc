//! Correlate a cargo-vescpkg motion log with a firmware trace clock.

#[derive(Debug, Clone, PartialEq)]
pub(super) struct MotionSummary {
    pub(super) before_ms: f64,
    pub(super) before_erpm: f64,
    pub(super) first_after_ms: f64,
    pub(super) first_after_erpm: f64,
    pub(super) first_zero_ms: Option<f64>,
    pub(super) last_moving_ms: Option<f64>,
    pub(super) last_moving_erpm: Option<f64>,
    pub(super) peak_abs_motor_a: f64,
    pub(super) fault_samples: usize,
    pub(super) max_gap_ms: f64,
    pub(super) samples_after: usize,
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

pub(super) fn summarize(input: &str, anchor_ticks: u32) -> Result<MotionSummary, String> {
    let samples = parse_motion_log(input)?;
    let clocked = validate_and_clock(samples, anchor_ticks)?;
    let after_index = clocked.partition_point(|row| row.delta_ticks <= 0);
    let (before_rows, after) = clocked.split_at(after_index);
    let before = before_rows.last().ok_or_else(|| {
        "motion log does not overlap the anchor: no sample at or before it".to_owned()
    })?;
    let first_after = after
        .first()
        .ok_or_else(|| "motion log does not overlap the anchor: no sample after it".to_owned())?;
    Ok(summarize_window(before, first_after, after))
}

fn parse_motion_log(input: &str) -> Result<Vec<Sample>, String> {
    let mut lines = input.lines();
    let header_line = lines
        .next()
        .ok_or_else(|| "motion log is empty; expected a header row".to_owned())?;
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
        let row: Vec<&str> = line.split(',').map(str::trim).collect();
        if row.len() != headers.len() {
            return Err(format!(
                "motion log row {} has {} fields; expected {}",
                line_index + 2,
                row.len(),
                headers.len()
            ));
        }
        let uptime_ms = parse_u64(field(&row, uptime_index)?, "uptime_ms", line_index)?;
        let uptime_tick_base = u32::try_from(uptime_ms)
            .map_err(|_| "motion log uptime_ms exceeds the supported u32 range".to_owned())?;
        let ticks = uptime_tick_base.wrapping_mul(10);
        let erpm = parse_finite(field(&row, erpm_index)?, "erpm", line_index)?;
        let motor_a = parse_finite(field(&row, motor_index)?, "motor_total_a", line_index)?;
        let fault = parse_finite(field(&row, fault_index)?, "fault", line_index)?;
        let row_controller_id = parse_u64(
            field(&row, controller_id_column)?,
            "controller_id",
            line_index,
        )?;
        if controller_id.is_some_and(|id| id != row_controller_id) {
            return Err(format!(
                "motion log row {} has a different controller_id",
                line_index + 2
            ));
        }
        controller_id = Some(row_controller_id);
        if let Some(index) = controller_count_column {
            let controllers = parse_u64(field(&row, index)?, "controllers", line_index)?;
            if controllers != 1 {
                return Err(format!(
                    "motion log row {} reports {controllers} controllers; expected one",
                    line_index + 2
                ));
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
        return Err("motion log has no data rows".to_owned());
    }

    Ok(samples)
}

fn validate_and_clock(
    samples: Vec<Sample>,
    anchor_ticks: u32,
) -> Result<Vec<ClockedSample>, String> {
    let mut clocked = Vec::with_capacity(samples.len());
    let mut previous_ticks = None;
    let mut previous_delta = None;
    let mut previous_uptime_ms = None;
    for sample in samples {
        if previous_ticks.is_some_and(|previous| previous == sample.ticks) {
            return Err("motion log has repeated 10kHz clock ticks".to_owned());
        }
        let delta_ticks = signed_tick_delta(sample.ticks, anchor_ticks);
        if delta_ticks == i32::MIN {
            return Err(
                "motion log timestamp is exactly half a 10kHz clock epoch from the anchor"
                    .to_owned(),
            );
        }
        if let Some(previous) = previous_ticks {
            let step = signed_tick_delta(sample.ticks, previous);
            if step <= 0 {
                return Err(
                    "motion log uptime_ms runs backward or has an ambiguous clock jump".to_owned(),
                );
            }
        }
        if let Some(previous_ms) = previous_uptime_ms {
            let elapsed_ms = sample
                .uptime_ms
                .checked_sub(previous_ms)
                .ok_or_else(|| "motion log uptime_ms resets or runs backward".to_owned())?;
            if elapsed_ms * 10 > u64::from(u32::MAX) {
                return Err("motion log uptime_ms jump aliases a full 10kHz clock epoch".to_owned());
            }
        }
        if previous_delta.is_some_and(|previous| delta_ticks <= previous) {
            return Err("motion log spans an ambiguous repeated 10kHz clock epoch".to_owned());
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
        last_moving_ms: last_moving.map(|row| f64::from(row.delta_ticks) / 10.0),
        last_moving_erpm: last_moving.map(|row| row.sample.erpm),
        peak_abs_motor_a,
        fault_samples,
        max_gap_ms,
        samples_after: after.len(),
    }
}

fn signed_tick_delta(ticks: u32, reference: u32) -> i32 {
    i32::from_ne_bytes(ticks.wrapping_sub(reference).to_ne_bytes())
}

fn unique_column(headers: &[&str], name: &str) -> Result<usize, String> {
    let matches: Vec<usize> = headers
        .iter()
        .enumerate()
        .filter_map(|(index, header)| (*header == name).then_some(index))
        .collect();
    match matches.as_slice() {
        [index] => Ok(*index),
        [] => Err(format!("motion log is missing required column {name}")),
        _ => Err(format!("motion log has duplicate column {name}")),
    }
}

fn optional_unique_column(headers: &[&str], name: &str) -> Result<Option<usize>, String> {
    let matches: Vec<usize> = headers
        .iter()
        .enumerate()
        .filter_map(|(index, header)| (*header == name).then_some(index))
        .collect();
    match matches.as_slice() {
        [] => Ok(None),
        [index] => Ok(Some(*index)),
        _ => Err(format!("motion log has duplicate column {name}")),
    }
}

fn field<'a>(row: &'a [&str], index: usize) -> Result<&'a str, String> {
    row.get(index)
        .copied()
        .ok_or_else(|| "motion log row is missing a required field".to_owned())
}

fn parse_u64(value: &str, column: &str, row_index: usize) -> Result<u64, String> {
    value.parse::<u64>().map_err(|_| {
        format!(
            "motion log row {} has invalid integer {column}: {value:?}",
            row_index + 2
        )
    })
}

fn parse_finite(value: &str, column: &str, row_index: usize) -> Result<f64, String> {
    let parsed = value.parse::<f64>().map_err(|_| {
        format!(
            "motion log row {} has invalid number {column}: {value:?}",
            row_index + 2
        )
    })?;
    if !parsed.is_finite() {
        return Err(format!(
            "motion log row {} has non-finite number {column}: {value:?}",
            row_index + 2
        ));
    }
    Ok(parsed)
}

#[cfg(test)]
mod tests;
