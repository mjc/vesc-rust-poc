//! Matched reference-ride comparison (`--matched-rides`) comparing the greenfield
//! Keel package (`keel_rolling`, `keel_transient`, `keel_ride`) against five reference
//! preset curves and `no_optional` at identical speed, mass, sensor age, and electrical
//! authority, including bidirectional, jitter/stale, constrained-braking, protection,
//! and zero-regen cases.

use super::{
    baseline::{Ablation, KeelRideAdapter, KeelRollingAdapter, TrailBaselineAdapter, TrailPreset},
    plant::{
        Direction, ElectricalModel, RecoveryController, Scenario, SensorProfile, StimulusProfile,
        TerrainEvent, run_isolated,
    },
};

pub(crate) const MATCHED_RIDES_HEADER: &str = "maneuver,controller,role,direction,electrical,completed,peak_pitch_deg,peak_rate_deg_s,current_impulse_as,response_delay_ms,tail_osc_p2p_deg,saturated_ticks,return_to_neutral_ms,max_pitch_tol_deg,max_osc_tol_deg,within_tolerance,delta_pitch_vs_balanced_deg,exceeds_mdd_0_3deg";

/// Minimum detectable deck-pitch difference threshold for reporting observable deltas.
const MDD_PITCH_DEG: f64 = 0.3;

/// Pre-specified maneuver definition and tolerance envelope evaluated before tuning.
#[derive(Clone, Copy, Debug)]
pub(crate) struct MatchedManeuver {
    pub(crate) name: &'static str,
    pub(crate) scenario: Scenario,
    pub(crate) stimulus_start_tick: u32,
    pub(crate) release_tick: u32,
    pub(crate) max_pitch_tol_deg: f64,
    pub(crate) max_osc_tol_deg: f64,
}

/// Measured comparison metrics for one `(maneuver, controller)` run.
#[derive(Clone, Copy, Debug)]
pub(crate) struct MatchedRideMetrics {
    pub(crate) completed: bool,
    pub(crate) peak_pitch_deg: f64,
    pub(crate) peak_rate_deg_s: f64,
    pub(crate) current_impulse_as: f64,
    pub(crate) response_delay_ms: Option<f64>,
    pub(crate) tail_osc_p2p_deg: f64,
    pub(crate) saturated_ticks: u32,
    pub(crate) return_to_neutral_ms: Option<f64>,
    pub(crate) within_tolerance: bool,
}

const fn base_matched_scenario(
    name: &'static str,
    direction: Direction,
    profile: StimulusProfile,
) -> Scenario {
    Scenario {
        name,
        mass_kg: 85.0,
        initial_speed_mps: 6.0,
        rolling_resistance_mps2: 0.18,
        damping_s_inv: 1.5,
        direction,
        sensors: SensorProfile::matched(2),
        electrical: ElectricalModel::Fixed { limit_a: 60.0 },
        duration_ticks: 1_800,
        profile,
    }
}

const fn maneuver(
    name: &'static str,
    scenario: Scenario,
    stimulus_start_tick: u32,
    release_tick: u32,
    max_pitch_tol_deg: f64,
    max_osc_tol_deg: f64,
) -> MatchedManeuver {
    MatchedManeuver {
        name,
        scenario,
        stimulus_start_tick,
        release_tick,
        max_pitch_tol_deg,
        max_osc_tol_deg,
    }
}

const fn core_bidirectional_maneuvers() -> [MatchedManeuver; 6] {
    let climb = StimulusProfile::Terrain(TerrainEvent::ImpactPulse {
        start: 200,
        duration: 500,
        resistance_mps2: 1.5,
        second_start: None,
    });
    let descent = StimulusProfile::SmoothGradeTransition {
        transition_start: 200,
        transition_ticks: 100,
        target_extra_resistance_mps2: -1.0,
    };
    let brake_rel = StimulusProfile::BrakeRelease {
        brake_start: 250,
        brake_ramp_ticks: 150,
        brake_demand_mps2: -1.6,
        release_start: 1_000,
        release_ramp_ticks: 80,
        release_target_mps2: 0.4,
        extra_resistance_mps2: 0.0,
        lateral_g: 0.0,
    };
    [
        maneuver(
            "climb_forward",
            base_matched_scenario("climb_forward", Direction::Forward, climb),
            200,
            700,
            6.0,
            0.5,
        ),
        maneuver(
            "climb_reverse",
            base_matched_scenario("climb_reverse", Direction::Reverse, climb),
            200,
            700,
            6.0,
            0.5,
        ),
        maneuver(
            "descent_forward",
            Scenario {
                rolling_resistance_mps2: 0.0,
                duration_ticks: 3_500,
                ..base_matched_scenario("descent_forward", Direction::Forward, descent)
            },
            200,
            2_800,
            6.0,
            0.5,
        ),
        maneuver(
            "descent_reverse",
            Scenario {
                rolling_resistance_mps2: 0.0,
                duration_ticks: 3_500,
                ..base_matched_scenario("descent_reverse", Direction::Reverse, descent)
            },
            200,
            2_800,
            6.0,
            0.5,
        ),
        maneuver(
            "brake_release_forward",
            Scenario {
                duration_ticks: 2_500,
                ..base_matched_scenario("brake_release_forward", Direction::Forward, brake_rel)
            },
            250,
            1_000,
            8.0,
            0.6,
        ),
        maneuver(
            "brake_release_reverse",
            Scenario {
                duration_ticks: 2_500,
                ..base_matched_scenario("brake_release_reverse", Direction::Reverse, brake_rel)
            },
            250,
            1_000,
            8.0,
            0.6,
        ),
    ]
}

const fn pulse_profile(duration: u32, resistance_mps2: f64) -> StimulusProfile {
    StimulusProfile::Terrain(TerrainEvent::ImpactPulse {
        start: 200,
        duration,
        resistance_mps2,
        second_start: None,
    })
}

const fn boundary_and_fault_maneuvers() -> [MatchedManeuver; 6] {
    let flat = pulse_profile(0, 0.0);
    let impact = pulse_profile(25, 3.0);
    let climb_1_2 = pulse_profile(500, 1.2);
    let brake_1_4 = StimulusProfile::SustainedDemand {
        start_tick: 200,
        end_tick: 700,
        demand_mps2: -1.4,
        extra_resistance_mps2: 0.0,
        lateral_g: 0.0,
    };
    [
        maneuver(
            "flat_negative_control",
            Scenario {
                rolling_resistance_mps2: 0.0,
                ..base_matched_scenario("flat_negative_control", Direction::Forward, flat)
            },
            200,
            200,
            0.5,
            0.1,
        ),
        maneuver(
            "impact_bump_forward",
            base_matched_scenario("impact_bump_forward", Direction::Forward, impact),
            200,
            225,
            6.0,
            0.5,
        ),
        maneuver(
            "jitter_stale_climb",
            Scenario {
                sensors: SensorProfile {
                    jitter_cadence: true,
                    stale_window: Some((300, 320)),
                    ..SensorProfile::matched(2)
                },
                ..base_matched_scenario("jitter_stale_climb", Direction::Forward, climb_1_2)
            },
            200,
            700,
            8.0,
            0.5,
        ),
        maneuver(
            "constrained_brake_35a",
            Scenario {
                electrical: ElectricalModel::Fixed { limit_a: 35.0 },
                ..base_matched_scenario("constrained_brake_35a", Direction::Forward, brake_1_4)
            },
            200,
            700,
            8.0,
            0.5,
        ),
        maneuver(
            "protection_transition_climb",
            Scenario {
                sensors: SensorProfile {
                    protection_window: Some((350, 380)),
                    ..SensorProfile::matched(2)
                },
                ..base_matched_scenario(
                    "protection_transition_climb",
                    Direction::Forward,
                    climb_1_2,
                )
            },
            200,
            700,
            8.0,
            0.5,
        ),
        maneuver(
            "zero_regen_climb",
            Scenario {
                electrical: ElectricalModel::ZeroRegen {
                    drive_limit_a: 60.0,
                },
                ..base_matched_scenario("zero_regen_climb", Direction::Forward, climb_1_2)
            },
            200,
            700,
            8.0,
            0.5,
        ),
    ]
}

/// All 12 matched reference-ride maneuvers covering both directions, fault/jitter,
/// constrained braking, protection transitions, and zero-regen restriction.
pub(crate) fn matched_maneuvers() -> [MatchedManeuver; 12] {
    let [c0, c1, c2, c3, c4, c5] = core_bidirectional_maneuvers();
    let [b0, b1, b2, b3, b4, b5] = boundary_and_fault_maneuvers();
    [c0, c1, c2, c3, c4, c5, b0, b1, b2, b3, b4, b5]
}

/// Run one controller on a matched maneuver and measure pitch, rate, impulse,
/// response delay, tail oscillation, saturation, and return to neutral.
pub(crate) fn measure_matched_ride<C: RecoveryController>(
    spec: MatchedManeuver,
    controller: &mut C,
) -> MatchedRideMetrics {
    let tail_start = spec.scenario.duration_ticks.saturating_sub(250);
    let mut baseline_cmd_a: Option<f64> = None;
    let mut max_cmd_delta = 0.0_f64;
    let mut cmd_deltas: Vec<(u32, f64)> = Vec::new();
    let mut current_impulse_as = 0.0_f64;
    let mut min_tail_pitch = f64::INFINITY;
    let mut max_tail_pitch = f64::NEG_INFINITY;
    let mut quiet_streak = 0_u32;
    let mut return_to_neutral_ms = None;

    let summary = run_isolated(spec.scenario, controller, |row| {
        if row.tick + 1 == spec.stimulus_start_tick {
            baseline_cmd_a = Some(row.emitted_current_a);
        }
        if row.tick >= spec.stimulus_start_tick {
            let delta = (row.emitted_current_a - baseline_cmd_a.unwrap_or(0.0)).abs();
            max_cmd_delta = max_cmd_delta.max(delta);
            cmd_deltas.push((row.tick, delta));
        }
        current_impulse_as += row.emitted_current_a.abs() * row.dt_s;
        if row.tick >= tail_start {
            min_tail_pitch = min_tail_pitch.min(row.pitch_deg);
            max_tail_pitch = max_tail_pitch.max(row.pitch_deg);
        }
        if row.tick >= spec.release_tick && return_to_neutral_ms.is_none() {
            if row.pitch_deg.abs() <= 1.0 && row.rate_deg_s.abs() <= 5.0 {
                quiet_streak = quiet_streak.saturating_add(1);
                if quiet_streak >= 125 {
                    let settled_tick = row.tick.saturating_sub(124);
                    return_to_neutral_ms =
                        Some(f64::from(settled_tick.saturating_sub(spec.release_tick)) * 2.0);
                }
            } else {
                quiet_streak = 0;
            }
        }
    });

    let response_delay_ms = if max_cmd_delta > 0.5 {
        let thresh = 0.1 * max_cmd_delta;
        cmd_deltas
            .iter()
            .find(|&&(_, d)| d >= thresh)
            .map(|&(t, _)| f64::from(t.saturating_sub(spec.stimulus_start_tick)) * 2.0)
    } else {
        None
    };
    let tail_osc_p2p_deg = if min_tail_pitch.is_finite() {
        max_tail_pitch - min_tail_pitch
    } else {
        0.0
    };
    let within_tolerance = summary.completed()
        && summary.peak_pitch_deg <= spec.max_pitch_tol_deg
        && tail_osc_p2p_deg <= spec.max_osc_tol_deg;

    MatchedRideMetrics {
        completed: summary.completed(),
        peak_pitch_deg: summary.peak_pitch_deg,
        peak_rate_deg_s: summary.peak_rate_deg_s,
        current_impulse_as,
        response_delay_ms,
        tail_osc_p2p_deg,
        saturated_ticks: summary.saturated_ticks,
        return_to_neutral_ms,
        within_tolerance,
    }
}

fn print_matched_row(
    spec: MatchedManeuver,
    controller: &str,
    role: &str,
    m: MatchedRideMetrics,
    balanced_peak_pitch: f64,
) {
    let delay = m
        .response_delay_ms
        .map_or_else(String::new, |v| format!("{v:.1}"));
    let rtn = m
        .return_to_neutral_ms
        .map_or_else(String::new, |v| format!("{v:.1}"));
    let delta_pitch = m.peak_pitch_deg - balanced_peak_pitch;
    let exceeds_mdd = delta_pitch.abs() >= MDD_PITCH_DEG;
    println!(
        "{},{controller},{role},{},{},{},{:.4},{:.4},{:.4},{delay},{:.4},{},{rtn},{:.2},{:.2},{},{:.4},{exceeds_mdd}",
        spec.name,
        spec.scenario.direction.label(),
        spec.scenario.electrical.label(),
        m.completed,
        m.peak_pitch_deg,
        m.peak_rate_deg_s,
        m.current_impulse_as,
        m.tail_osc_p2p_deg,
        m.saturated_ticks,
        spec.max_pitch_tol_deg,
        spec.max_osc_tol_deg,
        m.within_tolerance,
        delta_pitch,
    );
}

/// Emit the full matched reference-ride comparison table (`--matched-rides`).
pub(crate) fn run_matched_rides_table() {
    println!("{MATCHED_RIDES_HEADER}");
    for spec in matched_maneuvers() {
        let mut bal_ctrl =
            TrailBaselineAdapter::new(TrailPreset::Balanced, Ablation::Full, spec.scenario.mass_kg);
        let bal_m = measure_matched_ride(spec, &mut bal_ctrl);
        let bal_pitch = bal_m.peak_pitch_deg;

        // Production greenfield package adapters (evaluated independently of presets).
        let mut rolling = KeelRollingAdapter::new(spec.scenario.mass_kg);
        let m_rolling = measure_matched_ride(spec, &mut rolling);
        print_matched_row(spec, "keel_rolling", "keel_package", m_rolling, bal_pitch);

        let mut transient = KeelRideAdapter::new(spec.scenario.mass_kg, true);
        let m_trans = measure_matched_ride(spec, &mut transient);
        print_matched_row(spec, "keel_transient", "keel_core", m_trans, bal_pitch);

        let mut bare = KeelRideAdapter::new(spec.scenario.mass_kg, false);
        let m_bare = measure_matched_ride(spec, &mut bare);
        print_matched_row(spec, "keel_ride", "keel_bare", m_bare, bal_pitch);

        // Reference preset curves + no_optional control.
        print_matched_row(spec, "balanced", "reference_preset", bal_m, bal_pitch);
        for preset in [
            TrailPreset::Snowboard,
            TrailPreset::Skateboard,
            TrailPreset::Longboard,
            TrailPreset::Trail,
        ] {
            let mut ctrl = TrailBaselineAdapter::new(preset, Ablation::Full, spec.scenario.mass_kg);
            let m = measure_matched_ride(spec, &mut ctrl);
            print_matched_row(spec, preset.name(), "reference_preset", m, bal_pitch);
        }
        let mut no_opt = TrailBaselineAdapter::new(
            TrailPreset::Balanced,
            Ablation::NoOptional,
            spec.scenario.mass_kg,
        );
        let m_no_opt = measure_matched_ride(spec, &mut no_opt);
        print_matched_row(
            spec,
            "no_optional",
            "reference_control",
            m_no_opt,
            bal_pitch,
        );
    }
}
