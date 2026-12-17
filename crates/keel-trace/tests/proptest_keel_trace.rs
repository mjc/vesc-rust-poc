//! Property-based tests for `keel-trace` decoding, CSV, clock alignment, and rundown analysis.

use keel_protocol::StopReason;
use keel_trace::{
    DecodedTraceRow, TraceSnapshot, TraceStopState, align_trace_clock, read_trace_csv, rundown,
    write_trace_csv,
};
use proptest::prelude::*;

fn row(time_ticks: u32, pitch_rad: f32, cmd_age_ticks: Option<u16>) -> DecodedTraceRow {
    DecodedTraceRow {
        time_ticks,
        dt_s: Some(0.002),
        cmd_age_ticks,
        pitch_rad,
        rate_rad_s: 0.1,
        speed_mps: 0.2,
        erpm: 100.0,
        iq_a: 1.0,
        cmd_a: 0.0,
        action: None,
        elapsed_s: None,
        cmd_time_s: None,
        adc0_v: Some(0.3),
        adc1_v: Some(0.4),
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 192, failure_persistence: None, .. ProptestConfig::default() })]

    #[test]
    fn csv_round_trip_preserves_supported_snapshot_fields(id in any::<u32>(), start in any::<u32>(), steps in proptest::collection::vec(1u32..1000, 0..20), pitch in proptest::collection::vec(-3.0f32..3.0, 0..20)) {
        let count = steps.len().min(pitch.len());
        let mut ticks = start;
        let mut rows = Vec::with_capacity(count);
        for index in 0..count {
            if let Some(step) = steps.get(index) { ticks = ticks.wrapping_add(*step); }
            if let Some(angle) = pitch.get(index) { rows.push(row(ticks, *angle, Some(20))); }
        }
        let snapshot = TraceSnapshot { id, stop: TraceStopState::Stopped(StopReason::Timing), rows };
        let mut csv = Vec::new();
        write_trace_csv(&mut csv, &snapshot).unwrap();
        let text = String::from_utf8(csv).unwrap();
        let decoded = read_trace_csv(&text).unwrap();
        prop_assert_eq!(decoded.id, snapshot.id);
        prop_assert_eq!(decoded.stop, snapshot.stop);
        prop_assert_eq!(decoded.rows.len(), snapshot.rows.len());
        for (actual, expected) in decoded.rows.iter().zip(&snapshot.rows) {
            prop_assert_eq!(actual.time_ticks, expected.time_ticks);
            prop_assert_eq!(actual.cmd_age_ticks, expected.cmd_age_ticks);
            prop_assert!((actual.pitch_rad - expected.pitch_rad).abs() <= 0.000_001);
        }
    }

    #[test]
    fn csv_string_fuzz_never_panics(text in "[\\PC]{0,256}") {
        let _ = read_trace_csv(&text);
    }

    #[test]
    fn aligned_wrapping_ticks_are_monotone_and_errors_are_atomic(start in any::<u32>(), steps in proptest::collection::vec(0u32..100_000, 1..20)) {
        let mut ticks = start;
        let mut rows = vec![row(ticks, 0.0, Some(2))];
        for step in &steps { ticks = ticks.wrapping_add(*step); rows.push(row(ticks, 0.0, Some(2))); }
        let mut snapshot = TraceSnapshot { id: 1, stop: TraceStopState::Running, rows };
        align_trace_clock(&mut snapshot).unwrap();
        for pair in snapshot.rows.windows(2) {
            let first = pair.first().and_then(|item| item.elapsed_s).unwrap_or(0.0);
            let second = pair.get(1).and_then(|item| item.elapsed_s).unwrap_or(0.0);
            prop_assert!(second >= first);
        }

        let mut ambiguous = TraceSnapshot { id: 2, stop: TraceStopState::Running, rows: vec![row(0, 0.0, None), row(1u32 << 31, 0.0, None)] };
        let before = ambiguous.clone();
        prop_assert!(align_trace_clock(&mut ambiguous).is_err());
        prop_assert_eq!(ambiguous, before);
    }

    #[test]
    fn rundown_keeps_report_indices_within_snapshot(count in 1usize..40, start in any::<u32>()) {
        let rows = (0..count).map(|index| row(start.wrapping_add(u32::try_from(index).unwrap_or(0).wrapping_mul(20)), 0.0, None)).collect();
        let mut snapshot = TraceSnapshot { id: 3, stop: TraceStopState::Unknown(250), rows };
        if let Ok(report) = rundown::analyze(&mut snapshot) {
            prop_assert!(report.anchor_index < snapshot.rows.len());
            prop_assert!(report.release_index.is_none_or(|index| index < snapshot.rows.len()));
            prop_assert!(report.brake_index.is_none_or(|index| index < snapshot.rows.len()));
            prop_assert!(report.park_index.is_none_or(|index| index < snapshot.rows.len()));
            prop_assert!(report.first_zero_index.is_none_or(|index| index < snapshot.rows.len()));
        }
    }
}
