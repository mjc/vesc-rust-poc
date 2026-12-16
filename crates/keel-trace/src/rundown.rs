//! Pure analysis of aligned brake traces for offline rundown reports.

use crate::{TraceCsvError, TraceSnapshot, align_trace_clock};

const PAD_MAX_V: f32 = 3.35;
const PAD_ACTIVE_V: f32 = 2.0;
const PAD_RELEASED_V: f32 = 0.6;

/// Trace row positions and timing summary for a brake rundown.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RundownReport {
    /// Reference sample immediately before the first brake or park marker.
    pub anchor_index: usize,
    /// First sample in the final both-released run at or before the anchor.
    pub release_index: Option<usize>,
    /// First explicit brake request marker, when present.
    pub brake_index: Option<usize>,
    /// First explicit park marker, when present.
    pub park_index: Option<usize>,
    /// First zero ERPM sample after a marker, following recorded motion.
    pub first_zero_index: Option<usize>,
    /// Largest adjacent sample gap from the anchor through the end, in ms.
    pub max_gap_ms: f64,
}

/// Recompute timing from raw ticks and summarize explicit brake trace markers.
///
/// Pad release is reported only for a final run of samples where both pad ADCs
/// are at or below the firmware's released threshold, preceded by an observable
/// contact sample on at least one pad while both ADC channels are in range.
/// Known indeterminate readings may occur between them; missing or out-of-range
/// ADC values break the evidence chain.
///
/// # Errors
///
/// Returns an error for an empty trace, ambiguous clock ordering, or internally
/// inconsistent brake and park markers.
pub fn analyze(snapshot: &mut TraceSnapshot) -> Result<RundownReport, TraceCsvError> {
    if snapshot.rows.is_empty() {
        return Err(TraceCsvError::new("cannot analyze an empty Keel trace"));
    }
    align_trace_clock(snapshot)?;
    validate_markers(snapshot)?;

    let brake_index = snapshot.rows.iter().position(|row| row.brake_a.is_some());
    let park_index = snapshot
        .rows
        .iter()
        .position(|row| row.park_zero_duty == Some(true));
    let first_marker = snapshot
        .rows
        .iter()
        .position(|row| row.brake_a.is_some() || row.park_zero_duty == Some(true));
    let anchor_index =
        first_marker.map_or(snapshot.rows.len() - 1, |index| index.saturating_sub(1));
    let release_index = release_before(snapshot, anchor_index);
    let first_zero_index =
        first_marker.and_then(|index| first_zero_after_motion(snapshot, index, anchor_index));
    let max_gap_ms = snapshot.rows[anchor_index..]
        .windows(2)
        .filter_map(|pair| Some((pair[1].elapsed_s? - pair[0].elapsed_s?) * 1_000.0))
        .fold(0.0_f64, f64::max);

    Ok(RundownReport {
        anchor_index,
        release_index,
        brake_index,
        park_index,
        first_zero_index,
        max_gap_ms,
    })
}

fn validate_markers(snapshot: &TraceSnapshot) -> Result<(), TraceCsvError> {
    for (index, row) in snapshot.rows.iter().enumerate() {
        let brake = row.brake_a.is_some();
        let parked = row.park_zero_duty == Some(true);
        if row
            .brake_a
            .is_some_and(|amps| !amps.is_finite() || amps <= 0.0)
            || (brake && row.target_pitch_rad.is_some())
            || (parked && row.target_pitch_rad.is_some())
            || (brake && parked)
        {
            return Err(TraceCsvError::new(format!(
                "inconsistent brake or park marker at trace row {index}"
            )));
        }
        if (parked || brake) && row.cmd_a != 0.0 {
            return Err(TraceCsvError::new(format!(
                "brake or park marker has nonzero signed command at trace row {index}"
            )));
        }
    }
    Ok(())
}

fn release_before(snapshot: &TraceSnapshot, anchor: usize) -> Option<usize> {
    if !both_released(&snapshot.rows[anchor]) {
        return None;
    }
    let mut first = anchor;
    while first > 0 && both_released(&snapshot.rows[first - 1]) {
        first -= 1;
    }
    for prior in (0..first).rev() {
        match has_known_contact(&snapshot.rows[prior]) {
            true => return Some(first),
            false if channels_known(&snapshot.rows[prior]) => {}
            false => return None,
        }
    }
    None
}

fn first_zero_after_motion(
    snapshot: &TraceSnapshot,
    marker: usize,
    anchor: usize,
) -> Option<usize> {
    let mut had_motion = false;
    for (index, row) in snapshot.rows.iter().enumerate().skip(anchor) {
        if row.erpm.is_finite() && row.erpm != 0.0 {
            had_motion = true;
        } else if index >= marker && row.erpm.is_finite() && row.erpm == 0.0 && had_motion {
            return Some(index);
        }
    }
    None
}

fn channel(value: Option<f32>) -> PadChannel {
    match value {
        Some(voltage) if voltage.is_finite() && (0.0..=PAD_MAX_V).contains(&voltage) => {
            if voltage > PAD_ACTIVE_V {
                PadChannel::Active
            } else if voltage <= PAD_RELEASED_V {
                PadChannel::Released
            } else {
                PadChannel::Indeterminate
            }
        }
        _ => PadChannel::Unknown,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PadChannel {
    Active,
    Released,
    Indeterminate,
    Unknown,
}

fn both_released(row: &crate::DecodedTraceRow) -> bool {
    channel(row.adc0_v) == PadChannel::Released && channel(row.adc1_v) == PadChannel::Released
}

fn has_known_contact(row: &crate::DecodedTraceRow) -> bool {
    let channels = [channel(row.adc0_v), channel(row.adc1_v)];
    channels.contains(&PadChannel::Active) && channels.iter().all(|pad| *pad != PadChannel::Unknown)
}

fn channels_known(row: &crate::DecodedTraceRow) -> bool {
    [channel(row.adc0_v), channel(row.adc1_v)]
        .iter()
        .all(|pad| *pad != PadChannel::Unknown)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::DecodedTraceRow;

    fn row(tick: u32) -> DecodedTraceRow {
        DecodedTraceRow {
            time_ticks: tick,
            dt_s: None,
            cmd_age_ticks: None,
            pitch_rad: 0.0,
            rate_rad_s: 0.0,
            speed_mps: 0.0,
            erpm: 0.0,
            iq_a: 0.0,
            cmd_a: 0.0,
            target_pitch_rad: Some(0.0),
            brake_a: None,
            park_zero_duty: None,
            elapsed_s: Some(900.0),
            cmd_time_s: Some(900.0),
            adc0_v: None,
            adc1_v: None,
        }
    }

    fn snapshot(rows: Vec<DecodedTraceRow>) -> TraceSnapshot {
        TraceSnapshot {
            id: 1,
            count: rows.len(),
            stopped: false,
            stop_reason: 0,
            rows,
        }
    }

    #[test]
    fn explicit_marker_sets_anchor_and_recomputes_derived_clock() {
        let mut rows = vec![row(100), row(200), row(300), row(400)];
        rows[0].adc0_v = Some(2.1);
        rows[0].adc1_v = Some(2.2);
        rows[1].adc0_v = Some(0.6);
        rows[1].adc1_v = Some(0.6);
        rows[2].brake_a = Some(6.0);
        rows[2].cmd_a = 0.0;
        rows[2].target_pitch_rad = None;
        rows[1].erpm = -1.0;
        rows[2].erpm = 0.0;
        let mut trace = snapshot(rows);
        let report = analyze(&mut trace).expect("valid trace");
        assert_eq!(report.anchor_index, 1);
        assert_eq!(report.release_index, Some(1));
        assert_eq!(report.brake_index, Some(2));
        assert_eq!(report.park_index, None);
        assert_eq!(report.first_zero_index, Some(2));
        assert!((report.max_gap_ms - 10.0).abs() < f64::EPSILON);
        assert_eq!(trace.rows[2].elapsed_s, Some(0.02));
        assert_eq!(trace.rows[2].cmd_time_s, None);
    }

    #[test]
    fn unknown_or_saturated_pad_age_does_not_make_a_release_edge() {
        let mut rows = vec![row(0), row(100), row(200)];
        rows[0].adc0_v = Some(2.1);
        rows[0].adc1_v = Some(2.1);
        rows[1].adc0_v = Some(0.6);
        rows[1].adc1_v = None;
        rows[1].cmd_age_ticks = Some(u16::MAX);
        rows[2].brake_a = Some(6.0);
        rows[2].cmd_a = 0.0;
        rows[2].target_pitch_rad = None;
        rows[2].cmd_age_ticks = Some(65_534);
        let mut trace = snapshot(rows);
        assert_eq!(
            analyze(&mut trace).expect("valid trace").release_index,
            None
        );
        assert_eq!(trace.rows[2].cmd_time_s, None);
    }

    #[test]
    fn unmarked_capture_finds_final_release_after_indeterminate_and_all_clear_has_no_edge() {
        let mut rows = vec![row(0), row(100), row(200), row(300)];
        rows[0].adc0_v = Some(2.1);
        rows[0].adc1_v = Some(2.1);
        rows[1].adc0_v = Some(1.0);
        rows[1].adc1_v = Some(2.1);
        rows[2].adc0_v = Some(0.6);
        rows[2].adc1_v = Some(0.6);
        rows[3].adc0_v = Some(0.6);
        rows[3].adc1_v = Some(0.6);
        let mut trace = snapshot(rows);
        let report = analyze(&mut trace).expect("valid unmarked trace");
        assert_eq!(report.anchor_index, 3);
        assert_eq!(report.release_index, Some(2));

        let mut clear = snapshot(vec![row(0), row(100)]);
        for sample in &mut clear.rows {
            sample.adc0_v = Some(0.6);
            sample.adc1_v = Some(0.6);
        }
        assert_eq!(
            analyze(&mut clear).expect("valid trace").release_index,
            None
        );
    }

    #[test]
    fn brake_and_park_markers_may_appear_in_separate_rows() {
        let mut rows = vec![row(0), row(10), row(20), row(30)];
        rows[1].brake_a = Some(6.0);
        rows[1].target_pitch_rad = None;
        rows[2].park_zero_duty = Some(true);
        rows[2].target_pitch_rad = None;
        let mut trace = snapshot(rows);
        let report = analyze(&mut trace).expect("sequential marker trace");
        assert_eq!(report.brake_index, Some(1));
        assert_eq!(report.park_index, Some(2));
    }

    #[test]
    fn marker_first_capture_finds_zero_after_later_motion_but_all_zero_does_not() {
        let mut rows = vec![row(0), row(10), row(20), row(30)];
        rows[0].brake_a = Some(6.0);
        rows[0].target_pitch_rad = None;
        rows[1].erpm = 12.0;
        rows[2].erpm = -5.0;
        let mut trace = snapshot(rows);
        assert_eq!(
            analyze(&mut trace).expect("moving trace").first_zero_index,
            Some(3)
        );

        let mut stopped = snapshot(vec![row(0), row(10)]);
        stopped.rows[0].brake_a = Some(6.0);
        stopped.rows[0].target_pitch_rad = None;
        assert_eq!(
            analyze(&mut stopped)
                .expect("stationary trace")
                .first_zero_index,
            None
        );
    }

    #[test]
    fn release_can_follow_single_pad_contact_and_unknown_breaks_history() {
        let mut rows = vec![row(0), row(10), row(20)];
        rows[0].adc0_v = Some(2.1);
        rows[0].adc1_v = Some(1.0);
        rows[1].adc0_v = Some(0.6);
        rows[1].adc1_v = Some(0.6);
        rows[2].adc0_v = Some(0.6);
        rows[2].adc1_v = Some(0.6);
        let mut trace = snapshot(rows.clone());
        assert_eq!(
            analyze(&mut trace).expect("one-pad contact").release_index,
            Some(1)
        );

        rows[0].adc1_v = None;
        let mut unknown = snapshot(rows);
        assert_eq!(
            analyze(&mut unknown)
                .expect("unknown history")
                .release_index,
            None
        );
    }

    #[test]
    fn marked_braking_and_park_rows_require_zero_signed_command() {
        for command in [-0.1, 0.1] {
            let mut braking = snapshot(vec![row(0)]);
            braking.rows[0].brake_a = Some(6.0);
            braking.rows[0].target_pitch_rad = None;
            braking.rows[0].cmd_a = command;
            assert!(analyze(&mut braking).is_err());

            let mut parked = snapshot(vec![row(0)]);
            parked.rows[0].park_zero_duty = Some(true);
            parked.rows[0].target_pitch_rad = None;
            parked.rows[0].cmd_a = command;
            assert!(analyze(&mut parked).is_err());
        }
    }

    #[test]
    fn recontact_uses_the_final_release_run_and_reverse_direction_motion() {
        let mut rows = vec![row(0), row(10), row(20), row(30), row(40)];
        for index in [0, 2] {
            rows[index].adc0_v = Some(2.1);
            rows[index].adc1_v = Some(2.1);
        }
        for index in [1, 3] {
            rows[index].adc0_v = Some(0.6);
            rows[index].adc1_v = Some(0.6);
        }
        rows[3].erpm = -25.0;
        rows[4].brake_a = Some(6.0);
        rows[4].cmd_a = 0.0;
        rows[4].target_pitch_rad = None;
        let mut trace = snapshot(rows);
        let report = analyze(&mut trace).expect("valid trace");
        assert_eq!(report.release_index, Some(3));
        assert_eq!(report.first_zero_index, Some(4));
    }

    #[test]
    fn invalid_marker_combinations_and_empty_or_reversed_traces_fail() {
        assert!(analyze(&mut snapshot(Vec::new())).is_err());

        let mut bad = vec![row(0), row(10)];
        bad[1].brake_a = Some(6.0);
        bad[1].park_zero_duty = Some(true);
        bad[1].target_pitch_rad = None;
        assert!(analyze(&mut snapshot(bad)).is_err());

        let mut reverse = snapshot(vec![row(100), row(50)]);
        assert!(analyze(&mut reverse).is_err());
    }
}
