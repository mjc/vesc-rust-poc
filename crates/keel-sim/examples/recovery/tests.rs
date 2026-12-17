use super::{
    baseline::{Ablation, KeelRideAdapter, KeelRollingAdapter, TrailBaselineAdapter, TrailPreset},
    plant::{
        Direction, ElectricalModel, ExitReason, Scenario, SensorProfile, StepRecord, run_isolated,
    },
    sustained_ride_scenario, validation_scenarios,
};

#[test]
fn isolated_runs_share_no_state_and_record_all_per_tick_fields() {
    let scenario = sustained_ride_scenario(2, 1.5);
    let mut rows_a = Vec::new();
    let mut rows_b = Vec::new();

    let mut ctrl_a =
        TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::Full, scenario.mass_kg);
    let summary_a = run_isolated(scenario, &mut ctrl_a, |row| rows_a.push(row));

    let mut ctrl_b =
        TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::Full, scenario.mass_kg);
    let summary_b = run_isolated(scenario, &mut ctrl_b, |row| rows_b.push(row));

    assert_eq!(rows_a.len(), rows_b.len());
    assert!(!rows_a.is_empty());
    assert_eq!(summary_a.ticks_run, summary_b.ticks_run);
    assert_eq!(
        summary_a.peak_pitch_deg.to_bits(),
        summary_b.peak_pitch_deg.to_bits()
    );
    assert_eq!(
        summary_a.final_speed_mps.to_bits(),
        summary_b.final_speed_mps.to_bits()
    );
    // Verify scripted inputs stay separate from closed-loop outputs and limits are logged.
    assert!(rows_a.iter().any(|r| r.resistance_mps2 > 1.0));
    assert!(rows_a.iter().any(|r| r.accel_demand_mps2 > 0.5));
    assert!(rows_a.iter().any(|r| r.lateral_g > 0.2));
    assert!(
        rows_a
            .iter()
            .all(|r| r.limit_min_a < 0.0 && r.limit_max_a > 0.0)
    );
}

#[test]
fn all_five_presets_and_seven_ablations_run_and_differentiate_optional_paths() {
    let scenario = sustained_ride_scenario(2, 4.0);
    let mut no_opt_peaks = Vec::new();
    let mut full_peaks = Vec::new();

    for preset in TrailPreset::ALL {
        let mut baseline_summary = None;
        let mut distinct_ablations = 0_usize;
        for ablation in Ablation::ALL {
            let mut ctrl = TrailBaselineAdapter::new(preset, ablation, scenario.mass_kg);
            let summary = run_isolated(scenario, &mut ctrl, |_| {});
            assert!(
                summary.peak_pitch_deg.is_finite() && summary.final_speed_mps.is_finite(),
                "{preset:?} {ablation:?} produced non-finite output"
            );
            if matches!(ablation, Ablation::NoOptional) {
                baseline_summary = Some(summary);
                no_opt_peaks.push(summary.peak_pitch_deg);
            } else {
                if matches!(ablation, Ablation::Full) {
                    full_peaks.push(summary.peak_pitch_deg);
                }
                if let Some(base) = baseline_summary
                    && (summary.peak_pitch_deg - base.peak_pitch_deg).abs() > 1e-4
                {
                    distinct_ablations += 1;
                }
            }
        }
        assert!(
            distinct_ablations >= 4,
            "{preset:?}: expected optional path ablations to alter response, got {distinct_ablations}"
        );
    }

    // With all optional paths removed, all five presets must collapse to the exact same base PID.
    for peak in &no_opt_peaks[1..] {
        assert!(
            (peak - no_opt_peaks[0]).abs() < 1e-12,
            "NoOptional should be identical across presets: {no_opt_peaks:?}"
        );
    }
    // With full optional paths active, presets must differ from one another.
    let spread = full_peaks.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        - full_peaks.iter().copied().fold(f64::INFINITY, f64::min);
    assert!(spread > 0.05, "presets did not diverge: {full_peaks:?}");
}

#[test]
fn synthetic_heavy_acceleration_and_descent_braking_exit_at_zero_damping_and_respond_to_damping() {
    for scenario_fn in [Scenario::heavy_acceleration, Scenario::descent_braking] {
        let undamped = scenario_fn(2, 0.0, 60.0);
        let mut no_opt = TrailBaselineAdapter::new(
            TrailPreset::Balanced,
            Ablation::NoOptional,
            undamped.mass_kg,
        );
        let mut trace: Vec<StepRecord> = Vec::new();
        let undamped_summary = run_isolated(undamped, &mut no_opt, |r| trace.push(r));
        assert_eq!(
            undamped_summary.first_exit_reason,
            Some(ExitReason::AngleExceeded),
            "{}: expected >15 deg exit at b=0 even without optional current",
            undamped.name
        );
        assert!(undamped_summary.first_exit_tick.is_some());
        assert_eq!(
            trace.last().and_then(|r| r.exit),
            Some(ExitReason::AngleExceeded)
        );

        // Increasing damping and testing authority sensitivity should improve or preserve survival.
        let damped = scenario_fn(2, 4.0, 60.0);
        let mut damped_ctrl =
            TrailBaselineAdapter::new(TrailPreset::Balanced, Ablation::NoOptional, damped.mass_kg);
        let damped_summary = run_isolated(damped, &mut damped_ctrl, |_| {});
        assert!(
            damped_summary.completed()
                || damped_summary.first_exit_tick > undamped_summary.first_exit_tick,
            "{}: b=4 should survive longer than b=0 ({damped_summary:?} vs {undamped_summary:?})",
            damped.name
        );

        // Authority sweep (35 A vs 60 A) must never silently hide failures.
        let low_auth = scenario_fn(2, 1.5, 35.0);
        let mut low_ctrl =
            TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::Full, low_auth.mass_kg);
        let low_summary = run_isolated(low_auth, &mut low_ctrl, |_| {});
        assert!(low_summary.peak_applied_a <= 35.0 + 1e-6);
    }
}

#[test]
fn production_keel_rolling_matches_standalone_transient_ride_wiring() {
    let scenario = sustained_ride_scenario(2, 4.0);
    let mut ride_rows = Vec::new();
    let mut rolling_rows = Vec::new();

    let mut ride = KeelRideAdapter::new(scenario.mass_kg, true);
    let ride_summary = run_isolated(scenario, &mut ride, |r| ride_rows.push(r));

    let mut rolling = KeelRollingAdapter::new(scenario.mass_kg);
    let rolling_summary = run_isolated(scenario, &mut rolling, |r| rolling_rows.push(r));

    assert!(
        ride_summary.completed(),
        "keel_transient exited: {ride_summary:?}"
    );
    assert!(
        rolling_summary.completed(),
        "keel_rolling exited: {rolling_summary:?}"
    );
    assert_eq!(ride_rows.len(), rolling_rows.len());
    // After the initial mount warm-up settles, Rolling::with_params tracks Ride::with_transient_support closely.
    let max_pitch_diff = ride_rows
        .iter()
        .zip(&rolling_rows)
        .map(|(a, b)| (a.pitch_deg - b.pitch_deg).abs())
        .fold(0.0_f64, f64::max);
    assert!(
        max_pitch_diff < 0.25,
        "Rolling runtime wiring diverged from Ride::with_transient_support by {max_pitch_diff} deg"
    );
}

#[test]
fn separate_validation_covers_unequal_ages_jitter_stalls_direction_and_dynamic_pack_limits() {
    let forward = sustained_ride_scenario(2, 4.0);
    let reverse = Scenario {
        name: "reverse_direction",
        direction: Direction::Reverse,
        ..forward
    };
    let mut fwd_ctrl =
        TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::Full, forward.mass_kg);
    let mut rev_ctrl =
        TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::Full, reverse.mass_kg);
    let fwd_summary = run_isolated(forward, &mut fwd_ctrl, |_| {});
    let rev_summary = run_isolated(reverse, &mut rev_ctrl, |_| {});
    assert!(
        (fwd_summary.peak_pitch_deg - rev_summary.peak_pitch_deg).abs() < 1e-6,
        "bidirectional symmetry mismatch: {fwd_summary:?} vs {rev_summary:?}"
    );
    assert!(
        (fwd_summary.final_speed_mps + rev_summary.final_speed_mps).abs() < 1e-6,
        "reversed speed did not mirror forward speed"
    );

    // Dynamic pack limits must tighten drive authority well below fixed 60 A at 7 m/s.
    let dynamic_bounds = ElectricalModel::DynamicPack { limit_a: 60.0 }.bounds(7.0);
    assert!(
        dynamic_bounds.1 < 50.0 && dynamic_bounds.1 > 20.0,
        "expected pack-limited drive bound at 7 m/s, got {dynamic_bounds:?}"
    );
    assert!(
        dynamic_bounds.0 < -20.0 && dynamic_bounds.0 >= -60.0,
        "expected feasible regen bound at 7 m/s, got {dynamic_bounds:?}"
    );

    // Motor stall window must force applied current to exactly zero during the stall ticks.
    let stalled = Scenario {
        name: "stall_check",
        sensors: SensorProfile {
            imu_delay_ticks: 2,
            encoder_delay_ticks: 2,
            current_delay_ticks: 2,
            jitter_cadence: false,
            stall_window: Some((200, 215)),
        },
        ..forward
    };
    let mut stall_rows = Vec::new();
    let mut keel = KeelRideAdapter::new(stalled.mass_kg, true);
    let _ = run_isolated(stalled, &mut keel, |r| stall_rows.push(r));
    assert!(
        stall_rows
            .iter()
            .filter(|r| (200..215).contains(&r.tick))
            .all(|r| r.applied_current_a.abs() < 1e-12),
        "motor stall window did not force zero applied current"
    );

    // Exercise every validation scenario across baseline and production Keel.
    for scenario in validation_scenarios() {
        let mut base =
            TrailBaselineAdapter::new(TrailPreset::Balanced, Ablation::Full, scenario.mass_kg);
        let base_s = run_isolated(scenario, &mut base, |_| {});
        assert!(base_s.peak_pitch_deg.is_finite());

        let mut keel_t = KeelRideAdapter::new(scenario.mass_kg, true);
        let keel_s = run_isolated(scenario, &mut keel_t, |_| {});
        assert!(keel_s.peak_pitch_deg.is_finite());
    }
}
