use super::{MotionLogError, summarize};

const HEADER: &str = "uptime_ms,erpm,motor_total_a,fault,controller_id,controllers";

fn log(rows: &[&str]) -> String {
    format!("{HEADER}\n{}\n", rows.join("\n"))
}

fn assert_close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 0.001, "{actual} != {expected}");
}

#[test]
fn correlates_across_10khz_rollover_and_tracks_reverse_motion() {
    let input = log(&[
        "429496728,100,1.0,0,7,1",
        "429496730,-150,2.5,1,7,1",
        "429496731,-67,-3.0,0,7,1",
        "429496732,0,0.0,0,7,1",
    ]);
    let summary = summarize(&input, 4_294_967_290).expect("valid rollover log");
    assert_close(summary.before_ms, -1.0);
    assert_close(summary.before_erpm, 100.0);
    assert_close(summary.first_after_ms, 1.0);
    assert_close(summary.first_after_erpm, -150.0);
    let last_moving = summary.last_moving.expect("moving sample");
    assert_close(last_moving.ms, 2.0);
    assert_close(last_moving.erpm, -67.0);
    assert_close(summary.first_zero_ms.expect("zero sample"), 3.0);
    assert_close(summary.peak_abs_motor_a, 3.0);
    assert_eq!(summary.fault_samples, 1);
    assert_close(summary.max_gap_ms, 2.0);
    assert_eq!(summary.samples_after, 3);
}

#[test]
fn rejects_a_log_without_samples_on_both_sides_of_anchor() {
    let input = log(&["100,10,0.5,0,7,1", "101,0,0.0,0,7,1"]);
    let after_error = summarize(&input, 9_999).expect_err("anchor after log must fail");
    assert_eq!(after_error, MotionLogError::NoSampleAfterAnchor);

    let before_error = summarize(&input, 500).expect_err("anchor before log must fail");
    assert_eq!(before_error, MotionLogError::NoSampleAtOrBeforeAnchor);
}

#[test]
fn rejects_invalid_numeric_fields() {
    let input = log(&["100,not-a-number,0.5,0,7,1", "102,0,0.0,0,7,1"]);
    let error = summarize(&input, 1_001).expect_err("invalid numeric field must fail");
    assert!(matches!(
        error,
        MotionLogError::InvalidNumber {
            line: 2,
            column: "erpm",
            ..
        }
    ));
    assert!(std::error::Error::source(&error).is_some());
}

#[test]
fn rejects_multiple_controller_ids_and_controller_count() {
    let mixed_ids = log(&["100,10,0.5,0,7,1", "102,0,0.0,0,8,1"]);
    assert_eq!(
        summarize(&mixed_ids, 1_001).expect_err("mixed controller IDs must fail"),
        MotionLogError::DifferentControllerId {
            line: 3,
            expected: 7,
            actual: 8,
        }
    );

    let multiple_controllers = log(&["100,10,0.5,0,7,2", "102,0,0.0,0,7,2"]);
    assert_eq!(
        summarize(&multiple_controllers, 1_001).expect_err("multiple controllers must fail"),
        MotionLogError::MultipleControllers { line: 2, count: 2 }
    );
}

#[test]
fn rejects_reverse_and_repeated_clock_samples() {
    let backward = log(&["102,10,0.5,0,7,1", "100,0,0.0,0,7,1"]);
    assert_eq!(
        summarize(&backward, 1_010).expect_err("backward clock must fail"),
        MotionLogError::BackwardOrAmbiguousClock
    );

    let repeated = log(&["100,10,0.5,0,7,1", "100,0,0.0,0,7,1"]);
    assert_eq!(
        summarize(&repeated, 1_000).expect_err("repeated clock must fail"),
        MotionLogError::RepeatedClockTicks
    );
}

#[test]
fn last_moving_sample_stops_at_first_zero_even_if_motion_resumes() {
    let input = log(&[
        "100,100,0.5,0,7,1",
        "101,-67,1.0,0,7,1",
        "102,0,0.0,0,7,1",
        "103,900,2.0,0,7,1",
    ]);
    let summary = summarize(&input, 1_000).expect("valid resumed motion log");
    assert_close(summary.first_zero_ms.expect("zero sample"), 2.0);
    let last_moving = summary.last_moving.expect("moving sample");
    assert_close(last_moving.ms, 1.0);
    assert_close(last_moving.erpm, -67.0);
}

#[test]
fn rejects_raw_clock_resets_and_full_epoch_aliasing() {
    let reset = log(&["102,10,0.5,0,7,1", "100,0,0.0,0,7,1"]);
    assert_eq!(
        summarize(&reset, 1_010).expect_err("raw uptime reset must fail"),
        MotionLogError::BackwardOrAmbiguousClock
    );

    let alias = log(&["100,10,0.5,0,7,1", "429496830,0,0.0,0,7,1"]);
    assert_eq!(
        summarize(&alias, 1_000).expect_err("a full clock epoch jump must fail"),
        MotionLogError::EpochJumpAlias
    );
}

#[test]
fn rejects_uptime_values_outside_the_supported_u32_range() {
    let input = log(&["4294967296,10,0.5,0,7,1", "4294967297,0,0.0,0,7,1"]);
    assert_eq!(
        summarize(&input, 1_000).expect_err("out of range uptime must fail"),
        MotionLogError::UptimeOutOfRange(4_294_967_296)
    );
}

#[test]
fn matches_the_saved_pintv_motion_capture() {
    let input = log(&[
        "538927,200,0.0,0,23,1",
        "539006,15144,2.0,0,23,1",
        "539606,-67,5.0,0,23,1",
        "539666,0,0.0,0,23,1",
    ]);
    let summary = summarize(&input, 5_389_279).expect("handtest motion timing fixture");
    assert_close(summary.first_after_ms, 78.1);
    assert_close(summary.first_after_erpm, 15_144.0);
    let last_moving = summary.last_moving.expect("moving sample");
    assert_close(last_moving.ms, 678.1);
    assert_close(last_moving.erpm, -67.0);
    assert_close(summary.first_zero_ms.expect("zero sample"), 738.1);
}
