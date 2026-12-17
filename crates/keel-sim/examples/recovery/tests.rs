use super::{
    baseline::{Ablation, KeelRideAdapter, KeelRollingAdapter, TrailBaselineAdapter, TrailPreset},
    clock::{AdmissionDisposition, CancellationCause, CommonClockRow, reconstruct_disposition},
    common_clock_diagnostic_scenario,
    downhill::{downhill_scenario, measure_downhill},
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
            stall_window: Some((200, 215)),
            ..SensorProfile::matched(2)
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

#[test]
fn common_clock_reconstructs_sign_change_headroom_protection_stale_and_recovery() {
    let scenario = common_clock_diagnostic_scenario();
    let mut rows: Vec<CommonClockRow> = Vec::new();
    let mut trail = TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::Full, scenario.mass_kg);
    let summary = run_isolated(scenario, &mut trail, |r| rows.push(r.clock));
    assert!(summary.completed(), "diagnostic run exited: {summary:?}");

    // Every tick's independently reconstructed disposition must match reported disposition.
    for row in &rows {
        assert_eq!(
            reconstruct_disposition(row),
            row.disposition,
            "tick {} reconstruction mismatch",
            row.tick
        );
        // Unequal sensor delays must show distinct sample ages on valid ticks after warmup.
        if row.tick > 10 && row.sample_valid {
            assert!(row.encoder_age_ms > row.imu_age_ms);
            assert!(row.current_age_ms > row.imu_age_ms);
        }
    }

    // Verify protection entry, stale measurement, sign-change hard cancellation,
    // headroom shedding/clipping, and clean post-event recovery all appear distinctly.
    assert!(rows.iter().any(|r| {
        (320..350).contains(&r.tick)
            && r.disposition
                == AdmissionDisposition::HardCancellation(CancellationCause::ProtectionEntry)
            && r.granted_optional_a == Some(0.0)
    }));
    assert!(rows.iter().any(|r| {
        (420..440).contains(&r.tick)
            && !r.sample_valid
            && r.imu_age_ms > 10.0
            && r.disposition
                == AdmissionDisposition::HardCancellation(CancellationCause::StaleMeasurement)
            && r.granted_optional_a == Some(0.0)
    }));
    assert!(rows.iter().any(|r| {
        (220..260).contains(&r.tick)
            && matches!(
                r.disposition,
                AdmissionDisposition::NormalShedding | AdmissionDisposition::HeadroomClipped
            )
    }));
    assert!(rows.iter().any(|r| {
        r.disposition == AdmissionDisposition::HardCancellation(CancellationCause::SignChange)
    }));
    // Recovery after stale window restores FullGrant with valid samples.
    assert!(rows.iter().any(|r| {
        r.tick > 500 && r.sample_valid && r.disposition == AdmissionDisposition::FullGrant
    }));

    // Production Keel controller does not invent optional modifier shares -> explicitly Unobserved.
    let mut keel_rows = Vec::new();
    let mut keel = KeelRideAdapter::new(scenario.mass_kg, true);
    let _ = run_isolated(scenario, &mut keel, |r| keel_rows.push(r.clock));
    assert!(keel_rows.iter().all(|r| {
        r.disposition == AdmissionDisposition::Unobserved
            && r.requested_load_deg.is_none()
            && r.granted_optional_a.is_none()
            && reconstruct_disposition(r) == AdmissionDisposition::Unobserved
    }));
}

#[test]
fn downhill_launch_guard_step_matches_0_52_deg_and_45_case_sweep_isolates_oscillation() {
    // Static launch-guard discontinuity at -1.0 m/s^2 travel-frame load: 0.149 vs 0.151 m/s^2.
    for direction in [Direction::Forward, Direction::Reverse] {
        let (below, guard_below) = TrailBaselineAdapter::static_downhill_target_deg(
            TrailPreset::Balanced,
            Ablation::Full,
            direction,
            -1.0,
            0.149,
        );
        let (above, guard_above) = TrailBaselineAdapter::static_downhill_target_deg(
            TrailPreset::Balanced,
            Ablation::Full,
            direction,
            -1.0,
            0.151,
        );
        assert!(!guard_below && guard_above);
        assert!(
            ((below - above).abs() - 0.52).abs() < 1e-6,
            "{direction:?}: expected 0.52 deg Balanced step, got below={below} above={above}"
        );
        // Removing launch guard eliminates the discontinuity completely.
        let (no_guard_above, guard_off) = TrailBaselineAdapter::static_downhill_target_deg(
            TrailPreset::Balanced,
            Ablation::NoLaunchGuard,
            direction,
            -1.0,
            0.151,
        );
        assert!(!guard_off);
        assert!((no_guard_above - below).abs() < 1e-6);
    }

    // 45-case smooth downhill matrix (5 presets x 3 delays x 3 dampings) + ablations.
    let mut total_cases = 0_usize;
    for &delay_ticks in &[1_usize, 2, 4] {
        for &damping in &[0.0_f64, 1.5, 4.0] {
            let scenario = downhill_scenario(delay_ticks, damping);
            for preset in TrailPreset::ALL {
                let mut full_ctrl =
                    TrailBaselineAdapter::new(preset, Ablation::Full, scenario.mass_kg);
                let full_m = measure_downhill(scenario, &mut full_ctrl);
                assert!(
                    full_m.completed,
                    "{preset:?} d={delay_ticks} b={damping} exited"
                );
                assert!(full_m.pitch_p2p_full_deg >= full_m.pitch_p2p_10ms_deg - 1e-9);
                total_cases += 1;
            }
        }
    }
    assert_eq!(total_cases, 45);

    // Verify all four downhill ablations + production Keel on Balanced 4 ms, b = 1.5.
    let probe = downhill_scenario(2, 1.5);
    for ablation in Ablation::DOWNHILL {
        let mut ctrl = TrailBaselineAdapter::new(TrailPreset::Balanced, ablation, probe.mass_kg);
        let m = measure_downhill(probe, &mut ctrl);
        assert!(m.completed, "Balanced {ablation:?} exited");
        if matches!(
            ablation,
            Ablation::NoDownhillAngle | Ablation::NoLaunchGuard | Ablation::NoOptional
        ) {
            assert_eq!(
                m.guard_switches, 0,
                "{ablation:?} should produce zero launch-guard switches"
            );
        }
    }
    let mut keel = KeelRideAdapter::new(probe.mass_kg, true);
    let keel_m = measure_downhill(probe, &mut keel);
    assert!(keel_m.completed && keel_m.pitch_p2p_full_deg < 0.05);
}

#[test]
fn continuous_downhill_synthetic_probes_reject_launch_and_shift_step() {
    // 400 ms flat launch (pred = +0.91, meas = +1.74 m/s^2): continuous bound returns 0
    // across all 5 presets and both directions while unrestricted negative residual triggers.
    for direction in [Direction::Forward, Direction::Reverse] {
        for preset in TrailPreset::ALL {
            let (cont_onset, cont_peak, cont_final) =
                TrailBaselineAdapter::replay_synthetic_downhill_step(
                    preset,
                    Ablation::ContinuousDownhill,
                    direction,
                    0.91,
                    1.74,
                    200,
                );
            assert!(
                cont_onset.is_none() && cont_peak == 0.0 && cont_final == 0.0,
                "{preset:?} {direction:?}: continuous bound leaked on flat launch: peak={cont_peak}"
            );
            let (_, no_guard_peak, _) = TrailBaselineAdapter::replay_synthetic_downhill_step(
                preset,
                Ablation::NoLaunchGuard,
                direction,
                0.91,
                1.74,
                200,
            );
            assert!(
                no_guard_peak > 0.05,
                "{preset:?} {direction:?}: unrestricted negative residual should fire on flat launch"
            );
        }
    }

    // 80 ms brake onset (pred = -0.54, meas = +0.44 m/s^2): Skateboard shows small nonzero onset
    // under continuous bound in both directions.
    for direction in [Direction::Forward, Direction::Reverse] {
        let (_, skate_peak, _) = TrailBaselineAdapter::replay_synthetic_downhill_step(
            TrailPreset::Skateboard,
            Ablation::ContinuousDownhill,
            direction,
            -0.54,
            0.44,
            40,
        );
        assert!(
            skate_peak > 0.01 && skate_peak < 0.25,
            "Skateboard {direction:?} brake onset peak={skate_peak}"
        );
    }

    // Synthetic Balanced step (-1.0 / 0.07 m/s^2): settled request moves from -0.576 to -0.520 deg
    // and onset is delayed relative to stock.
    let (stock_onset, _, stock_final) = TrailBaselineAdapter::replay_synthetic_downhill_step(
        TrailPreset::Balanced,
        Ablation::Full,
        Direction::Forward,
        -1.0,
        0.07,
        500,
    );
    let (cont_onset, _, cont_final) = TrailBaselineAdapter::replay_synthetic_downhill_step(
        TrailPreset::Balanced,
        Ablation::ContinuousDownhill,
        Direction::Forward,
        -1.0,
        0.07,
        500,
    );
    assert!(
        (stock_final + 0.576).abs() < 0.01,
        "stock_final={stock_final}"
    );
    assert!((cont_final + 0.520).abs() < 0.01, "cont_final={cont_final}");
    assert!(
        cont_onset.unwrap_or(0.0) > stock_onset.unwrap_or(f64::INFINITY),
        "continuous onset {cont_onset:?} should be delayed past stock {stock_onset:?}"
    );
}

#[test]
fn continuous_downhill_45_case_sweep_and_edge_scenarios() {
    use super::downhill::{
        continuous_downhill_edge_scenarios, downhill_scenario, measure_downhill,
    };

    // Closed-loop 45-case sweep: continuous_downhill dramatically cuts oscillation vs stock full.
    let mut full_osc = 0_usize;
    let mut cont_osc = 0_usize;
    for &delay_ticks in &[1_usize, 2, 4] {
        for &damping in &[0.0_f64, 1.5, 4.0] {
            let scenario = downhill_scenario(delay_ticks, damping);
            for preset in TrailPreset::ALL {
                let mut f = TrailBaselineAdapter::new(preset, Ablation::Full, scenario.mass_kg);
                let mut c = TrailBaselineAdapter::new(
                    preset,
                    Ablation::ContinuousDownhill,
                    scenario.mass_kg,
                );
                let fm = measure_downhill(scenario, &mut f);
                let cm = measure_downhill(scenario, &mut c);
                assert!(cm.completed);
                if fm.pitch_p2p_full_deg >= 0.5 {
                    full_osc += 1;
                }
                if cm.pitch_p2p_full_deg >= 0.5 {
                    cont_osc += 1;
                }
            }
        }
    }
    assert!(
        2 * cont_osc < full_osc || (full_osc == 0 && cont_osc == 0),
        "continuous_downhill osc={cont_osc} should drop sharply below full osc={full_osc}"
    );

    // Closed-loop edge scenarios complete cleanly.
    for (label, scenario, assumed_mass_kg) in continuous_downhill_edge_scenarios() {
        let mut c = TrailBaselineAdapter::new(
            TrailPreset::Balanced,
            Ablation::ContinuousDownhill,
            assumed_mass_kg,
        );
        let summary = run_isolated(scenario, &mut c, |_| {});
        assert!(summary.completed(), "{label} failed to complete");
    }
}

#[test]
fn brake_compensation_rejected_in_braking_leaks_post_release_and_discard_matches_removal() {
    use super::maneuvers::{brake_release_scenario, measure_brake_release};

    // Isolated Balanced probe (+1.4 deg nose-up braking pitch, 6 m/s, -33 A): ~+9.68 A requested, 0 A granted.
    let (theta_deg, req_a, granted_a, disp) =
        TrailBaselineAdapter::isolated_brake_probe(TrailPreset::Balanced, 1.4, 6.0, -33.0);
    assert!((theta_deg - 0.5).abs() < 1e-3, "theta_deg={theta_deg}");
    assert!(req_a > 8.0 && req_a < 11.0, "req_a={req_a}");
    assert!(granted_a.abs() < 1e-12);
    assert_eq!(
        disp,
        AdmissionDisposition::HardCancellation(CancellationCause::SignChange)
    );

    // Fast release (160 ms, Balanced, 4 ms, b = 1.5): full leaks post-release command difference,
    // while discarding stale brake angle matches removing the modifier altogether.
    let scenario = brake_release_scenario(
        "fast_release_160ms",
        2,
        1.5,
        Direction::Forward,
        80,
        0.4,
        0.0,
        0.0,
    );
    let full_m = measure_brake_release(scenario, TrailPreset::Balanced, Ablation::Full);
    let discard_m =
        measure_brake_release(scenario, TrailPreset::Balanced, Ablation::DiscardStaleBrake);
    assert!(full_m.completed && discard_m.completed);
    assert!(
        full_m.release_peak_cmd_diff_a > 1.0,
        "expected post-release leak > 1 A, got {:.4}",
        full_m.release_peak_cmd_diff_a
    );
    assert!(
        full_m.release_peak_cmd_diff_a > full_m.brake_peak_cmd_diff_a,
        "post-release leak ({:.4} A) should exceed in-braking effect ({:.4} A)",
        full_m.release_peak_cmd_diff_a,
        full_m.brake_peak_cmd_diff_a
    );
    assert!(
        discard_m.release_peak_cmd_diff_a < full_m.release_peak_cmd_diff_a * 0.5
            && discard_m.release_peak_pitch_diff_deg < full_m.release_peak_pitch_diff_deg * 0.5,
        "discard_stale_brake should cut post-release leak vs full (cmd {:.4} vs {:.4} A, pitch {:.4} vs {:.4} deg)",
        discard_m.release_peak_cmd_diff_a,
        full_m.release_peak_cmd_diff_a,
        discard_m.release_peak_pitch_diff_deg,
        full_m.release_peak_pitch_diff_deg,
    );
    // At higher damping (b = 4.0), braking ends cleanly before feedback crossing and
    // discarding stale brake tilt matches removing the modifier almost identically.
    let damped = brake_release_scenario(
        "fast_release_160ms_damped",
        2,
        4.0,
        Direction::Forward,
        80,
        0.4,
        0.0,
        0.0,
    );
    let full_damped = measure_brake_release(damped, TrailPreset::Balanced, Ablation::Full);
    let discard_damped =
        measure_brake_release(damped, TrailPreset::Balanced, Ablation::DiscardStaleBrake);
    assert!(full_damped.release_peak_cmd_diff_a > 2.0);
    assert!(
        discard_damped.release_peak_cmd_diff_a < 0.25
            && discard_damped.release_peak_pitch_diff_deg < 0.02,
        "damped discard_stale_brake should closely match no_brake_tilt (cmd={:.4} A, pitch={:.4} deg)",
        discard_damped.release_peak_cmd_diff_a,
        discard_damped.release_peak_pitch_diff_deg,
    );
}

#[test]
fn carve_support_acts_under_drive_is_cancelled_under_braking_and_is_symmetric() {
    use super::maneuvers::{carve_scenarios, measure_carve};

    // Isolated Balanced 0.25 g carve probe: granted under drive, cancelled under braking.
    let (turn_deg, req_a, drive_granted, drive_disp) =
        TrailBaselineAdapter::isolated_carve_probe(TrailPreset::Balanced, 0.25, 6.0, 0.5);
    let (_, _, brake_granted, brake_disp) =
        TrailBaselineAdapter::isolated_carve_probe(TrailPreset::Balanced, 0.25, 6.0, -0.5);
    assert!(turn_deg > 0.5 && req_a > 5.0);
    assert!(drive_granted > 5.0 && drive_disp == AdmissionDisposition::FullGrant);
    assert!(brake_granted.abs() < 1e-12);
    assert_eq!(
        brake_disp,
        AdmissionDisposition::HardCancellation(CancellationCause::SignChange)
    );

    // Closed-loop 10-scenario sweep: all complete, drive delivers pitch/current delta,
    // braking cancels turn optional current, left/right and forward/reverse are symmetric.
    let scenarios = carve_scenarios();
    let drive_m = measure_carve(scenarios[2], TrailPreset::Balanced);
    let brake_m = measure_carve(scenarios[3], TrailPreset::Balanced);
    let left_m = measure_carve(scenarios[4], TrailPreset::Balanced);
    let rev_m = measure_carve(scenarios[5], TrailPreset::Balanced);
    for scenario in scenarios {
        let m = measure_carve(scenario, TrailPreset::Balanced);
        assert!(m.completed, "{} failed to complete", scenario.name);
    }
    assert!(
        drive_m.peak_cmd_delta_a > 2.0 && drive_m.peak_pitch_delta_deg.abs() > 0.1,
        "sustained drive carve should act at actuator: cmd={:.4} pitch={:.4}",
        drive_m.peak_cmd_delta_a,
        drive_m.peak_pitch_delta_deg
    );
    // Reverse brake probe mirrors forward sign; low-speed carve probe scales to zero.
    let (rev_theta, rev_req, rev_granted, rev_disp) =
        TrailBaselineAdapter::isolated_brake_probe(TrailPreset::Balanced, -1.4, -6.0, 33.0);
    assert!((rev_theta + 0.5).abs() < 1e-3 && rev_req < -8.0 && rev_granted.abs() < 1e-12);
    assert_eq!(
        rev_disp,
        AdmissionDisposition::HardCancellation(CancellationCause::SignChange)
    );
    let (low_turn, low_req, low_granted, _) =
        TrailBaselineAdapter::isolated_carve_probe(TrailPreset::Balanced, 0.25, 0.8, 0.5);
    assert!(low_turn.abs() < 1e-12 && low_req.abs() < 1e-12 && low_granted.abs() < 1e-12);

    assert!(
        brake_m.aggregate_cancel_ticks > 200
            && brake_m.peak_cmd_delta_a < drive_m.peak_cmd_delta_a * 0.2,
        "braking carve should suppress turn support: aggregate_cancel_ticks={} cmd={:.4}",
        brake_m.aggregate_cancel_ticks,
        brake_m.peak_cmd_delta_a
    );
    assert!(
        (left_m.peak_pitch_delta_deg - rev_m.peak_pitch_delta_deg).abs() < 1e-3,
        "left ({:.4}) vs reverse ({:.4}) carve should mirror symmetrically",
        left_m.peak_pitch_delta_deg,
        rev_m.peak_pitch_delta_deg
    );
}

#[test]
fn propulsion_mismatch_creates_apparent_load_and_false_release_bump() {
    use super::studies::{measure_mismatch_trail, mismatch_cases};

    let cases = mismatch_cases();
    let cal_85 = measure_mismatch_trail(&cases[0], TrailPreset::Trail);
    let m60_uncal = measure_mismatch_trail(&cases[1], TrailPreset::Trail);
    let m60_cal = measure_mismatch_trail(&cases[2], TrailPreset::Trail);
    let m110_uncal = measure_mismatch_trail(&cases[3], TrailPreset::Trail);
    let m110_cal = measure_mismatch_trail(&cases[4], TrailPreset::Trail);

    for case in &cases {
        if matches!(case.name, "mass_110_matched" | "validation_loss_stale_110") {
            continue;
        }
        let m = measure_mismatch_trail(case, TrailPreset::Trail);
        assert!(m.completed, "mismatch case {} exited", case.name);
    }

    // ±25 kg on 2.0 m/s^2 flat acceleration + 0.18 rolling produces large opposite-sign
    // apparent load (~+0.72 / -0.82 m/s^2 in closed loop; ~±0.64 m/s^2 static sensitivity).
    let delta_up = m110_uncal.mean_accel_residual_mps2 - cal_85.mean_accel_residual_mps2;
    let delta_down = m60_uncal.mean_accel_residual_mps2 - cal_85.mean_accel_residual_mps2;
    assert!(
        delta_up > 0.55 && delta_down < -0.55,
        "expected strong ±apparent load, got up={delta_up:.4} down={delta_down:.4}"
    );
    // Matched-mass controls restore nominal apparent load.
    assert!((m60_cal.mean_accel_residual_mps2 - cal_85.mean_accel_residual_mps2).abs() < 0.05);
    assert!((m110_cal.mean_accel_residual_mps2 - cal_85.mean_accel_residual_mps2).abs() < 0.05);
    // Uncalibrated 110 kg flat accel injects false optional current; 60 kg release creates a
    // positive false bump transient without any real impact.
    assert!(
        m110_uncal.opt_impulse_as > cal_85.opt_impulse_as + 1.0,
        "110 kg mismatch should inject false optional impulse ({:.4} vs {:.4})",
        m110_uncal.opt_impulse_as,
        cal_85.opt_impulse_as
    );
    assert!(
        m60_uncal.false_bump_peak_mps2 > cal_85.false_bump_peak_mps2 * 2.0,
        "60 kg release from negative residual should produce positive false bump ({:.4} vs {:.4})",
        m60_uncal.false_bump_peak_mps2,
        cal_85.false_bump_peak_mps2
    );
}

#[test]
fn load_and_bump_paths_differentiate_contributions_and_flat_control_stays_quiet() {
    use super::studies::{load_path_scenarios, measure_load_path};

    let specs = load_path_scenarios();
    for spec in specs {
        for ablation in Ablation::LOAD_PATHS {
            let mut ctrl =
                TrailBaselineAdapter::new(TrailPreset::Trail, ablation, spec.scenario.mass_kg);
            let m = measure_load_path(spec, &mut ctrl);
            assert!(m.completed, "{} {ablation:?} exited", spec.name);
        }
        let mut keel = KeelRideAdapter::new(spec.scenario.mass_kg, true);
        let km = measure_load_path(spec, &mut keel);
        assert!(km.completed, "{} keel_transient exited", spec.name);
    }

    // Lossless flat negative control stays quiet with zero optional impulse across paths.
    let mut flat_full = TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::Full, 85.0);
    let flat_m = measure_load_path(specs[5], &mut flat_full);
    assert!(
        flat_m.peak_opt_a < 1e-6 && flat_m.peak_pitch_deg < 1e-6,
        "flat control should stay quiet: opt={:.4} pitch={:.4}",
        flat_m.peak_opt_a,
        flat_m.peak_pitch_deg
    );

    // Impact pulse and double impact differentiate full, sustained-only, and clean decomposition.
    let mut imp_full = TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::Full, 85.0);
    let mut imp_sust =
        TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::SustainedAngleOnly, 85.0);
    let mut dbl_full = TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::Full, 85.0);
    let mut dbl_clean =
        TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::CleanSustainedTransient, 85.0);
    let mf = measure_load_path(specs[0], &mut imp_full);
    let ms = measure_load_path(specs[0], &mut imp_sust);
    let df = measure_load_path(specs[4], &mut dbl_full);
    let dc = measure_load_path(specs[4], &mut dbl_clean);
    assert!(
        mf.peak_opt_a > ms.peak_opt_a + 1.0 && mf.peak_pitch_deg < ms.peak_pitch_deg,
        "transient paths should add impact response: full=({:.4} A, {:.4} deg) sust=({:.4} A, {:.4} deg)",
        mf.peak_opt_a,
        mf.peak_pitch_deg,
        ms.peak_opt_a,
        ms.peak_pitch_deg
    );
    assert!(
        dc.post_release_impulse_as < df.post_release_impulse_as * 0.25,
        "clean_sustained_transient should cut double-impact post-release impulse ({:.4} vs {:.4})",
        dc.post_release_impulse_as,
        df.post_release_impulse_as
    );
}

#[test]
fn matched_reference_rides_compare_keel_package_against_presets_with_bidirectional_and_zero_regen()
{
    use super::matched_rides::{matched_maneuvers, measure_matched_ride};

    let maneuvers = matched_maneuvers();
    // All 11 non-zero-regen maneuvers complete within tolerance for bare Keel Ride and
    // production KeelRollingAdapter; zero_regen_climb is kept visible as a negative control.
    for spec in &maneuvers[..11] {
        let mut bare = KeelRideAdapter::new(spec.scenario.mass_kg, false);
        let mut rolling = KeelRollingAdapter::new(spec.scenario.mass_kg);
        let mut bal =
            TrailBaselineAdapter::new(TrailPreset::Balanced, Ablation::Full, spec.scenario.mass_kg);
        let m_bare = measure_matched_ride(*spec, &mut bare);
        let m_roll = measure_matched_ride(*spec, &mut rolling);
        let m_bal = measure_matched_ride(*spec, &mut bal);
        assert!(
            m_bare.completed && m_bare.within_tolerance,
            "keel_ride failed {}: completed={} peak={:.4} osc={:.4}",
            spec.name,
            m_bare.completed,
            m_bare.peak_pitch_deg,
            m_bare.tail_osc_p2p_deg,
        );
        assert!(
            m_roll.completed && m_roll.within_tolerance,
            "keel_rolling failed {}: completed={} peak={:.4} osc={:.4}",
            spec.name,
            m_roll.completed,
            m_roll.peak_pitch_deg,
            m_roll.tail_osc_p2p_deg,
        );
        assert!(m_bal.completed, "balanced failed {}", spec.name);
    }

    // Bidirectional symmetry on climb, descent, and brake release for keel_ride and keel_rolling.
    for (fwd_idx, rev_idx) in [(0, 1), (2, 3), (4, 5)] {
        let mut f_ctrl = KeelRideAdapter::new(85.0, false);
        let mut r_ctrl = KeelRideAdapter::new(85.0, false);
        let mf = measure_matched_ride(maneuvers[fwd_idx], &mut f_ctrl);
        let mr = measure_matched_ride(maneuvers[rev_idx], &mut r_ctrl);
        assert!(
            (mf.peak_pitch_deg - mr.peak_pitch_deg).abs() < 1e-6
                && (mf.current_impulse_as - mr.current_impulse_as).abs() < 1e-6,
            "bidirectional mismatch on {}: fwd=({:.4}, {:.4}) rev=({:.4}, {:.4})",
            maneuvers[fwd_idx].name,
            mf.peak_pitch_deg,
            mf.current_impulse_as,
            mr.peak_pitch_deg,
            mr.current_impulse_as,
        );
    }

    // Zero-regen restriction: production KeelRollingAdapter emits 0 A (refusing to balance
    // without braking authority), and raw Ride never emits negative braking current.
    let mut zr_rolling = KeelRollingAdapter::new(85.0);
    let m_zr_roll = measure_matched_ride(maneuvers[11], &mut zr_rolling);
    assert!(
        m_zr_roll.current_impulse_as < 1e-9 && !m_zr_roll.completed,
        "keel_rolling should refuse to engage under zero-regen bounds: impulse={:.4}",
        m_zr_roll.current_impulse_as
    );
    let mut zr_ride = KeelRideAdapter::new(85.0, true);
    let mut min_cmd = f64::INFINITY;
    let _ = run_isolated(maneuvers[11].scenario, &mut zr_ride, |row| {
        min_cmd = min_cmd.min(row.emitted_current_a);
    });
    assert!(
        min_cmd >= -1e-9,
        "zero-regen climb emitted negative braking current {min_cmd}"
    );
}
