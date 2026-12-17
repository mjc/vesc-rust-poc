//! Downhill oscillation reproduction and launch-guard isolation (`--downhill`).
//!
//! Exercises the 11 s smooth downhill transition (`-1.0 m/s^2` resistance over 200 ms
//! starting at 0.5 s, zero rider acceleration demand) across all five presets, three
//! sensor delays (2/4/8 ms), three damping values (`b = 0, 1.5, 4 s^-1`), and four
//! isolated ablations (`no_brake_tilt`, `no_downhill_angle`, `no_launch_guard`, `no_optional`),
//! measuring the final 3 s at both 500 Hz full rate and 10 ms logging cadence.

use super::{
    baseline::{Ablation, KeelRideAdapter, TrailBaselineAdapter, TrailPreset},
    plant::{
        Direction, ElectricalModel, KT_NM_PER_A, RADIUS_M, RecoveryController, Scenario,
        SensorProfile, StimulusProfile, run_isolated,
    },
};

/// 11 s duration at 500 Hz (`5,500` ticks).
const DOWNHILL_DURATION_TICKS: u32 = 5_500;
/// Last 3 s measurement window (`t = 8.0..11.0 s`, `ticks 4000..5500`).
const WINDOW_START_TICK: u32 = 4_000;
/// 10 ms logging stride (`5` ticks at 500 Hz).
const LOG_STRIDE_TICKS: u32 = 5;

pub(crate) const DOWNHILL_HEADER: &str = "scenario,controller,ablation,delay_ms,damping_s_inv,completed,pitch_p2p_full_deg,pitch_p2p_10ms_deg,rms_rate_deg_s,guard_switches,current_ripple_a,net_work_j,residual_range_mps2,first_switch_tick,peak_pitch_lag_ticks";

pub(crate) const DOWNHILL_EVAL_HEADER: &str = "probe,controller,ablation,direction,completed,onset_ms,peak_abs_deg,final_deg,pitch_p2p_deg,rms_rate_deg_s,peak_pitch_deg";

/// Metrics measured over the final 3 s window of an 11 s smooth downhill run.
#[derive(Clone, Copy, Debug)]
pub(crate) struct DownhillMetrics {
    pub(crate) completed: bool,
    pub(crate) pitch_p2p_full_deg: f64,
    pub(crate) pitch_p2p_10ms_deg: f64,
    pub(crate) rms_rate_deg_s: f64,
    pub(crate) guard_switches: u32,
    pub(crate) current_ripple_a: f64,
    pub(crate) net_work_j: f64,
    pub(crate) residual_range_mps2: f64,
    pub(crate) first_switch_tick: Option<u32>,
    pub(crate) peak_pitch_lag_ticks: Option<i64>,
}

/// Construct the 11 s smooth 200 ms downhill transition (`-1.0 m/s^2` resistance at 0.5 s).
pub(crate) const fn downhill_scenario(delay_ticks: usize, damping_s_inv: f64) -> Scenario {
    Scenario {
        name: "smooth_downhill_11s",
        mass_kg: 85.0,
        initial_speed_mps: 7.0,
        rolling_resistance_mps2: 0.0,
        damping_s_inv,
        direction: Direction::Forward,
        sensors: SensorProfile::matched(delay_ticks),
        electrical: ElectricalModel::Fixed { limit_a: 60.0 },
        duration_ticks: DOWNHILL_DURATION_TICKS,
        profile: StimulusProfile::SmoothGradeTransition {
            transition_start: 250,
            transition_ticks: 100,
            target_extra_resistance_mps2: -1.0,
        },
    }
}

/// Run one 11 s downhill trial and collect full-rate + 10 ms oscillation and phase metrics.
pub(crate) fn measure_downhill<C: RecoveryController>(
    scenario: Scenario,
    controller: &mut C,
) -> DownhillMetrics {
    let mut min_pitch_full = f64::INFINITY;
    let mut max_pitch_full = f64::NEG_INFINITY;
    let mut min_pitch_10ms = f64::INFINITY;
    let mut max_pitch_10ms = f64::NEG_INFINITY;
    let mut min_iq = f64::INFINITY;
    let mut max_iq = f64::NEG_INFINITY;
    let mut min_res = f64::INFINITY;
    let mut max_res = f64::NEG_INFINITY;
    let mut rate_sq_sum = 0.0_f64;
    let mut window_count = 0_u32;
    let mut net_work_j = 0.0_f64;
    let mut prev_guard: Option<bool> = None;
    let mut guard_switches = 0_u32;
    let mut first_switch_tick = None;
    let mut peak_pitch_after_switch_abs = -1.0_f64;
    let mut peak_pitch_after_switch_tick = None;

    let summary = run_isolated(scenario, controller, |row| {
        if row.tick < WINDOW_START_TICK {
            return;
        }
        window_count = window_count.saturating_add(1);
        min_pitch_full = min_pitch_full.min(row.pitch_deg);
        max_pitch_full = max_pitch_full.max(row.pitch_deg);
        if row.tick.is_multiple_of(LOG_STRIDE_TICKS) {
            min_pitch_10ms = min_pitch_10ms.min(row.pitch_deg);
            max_pitch_10ms = max_pitch_10ms.max(row.pitch_deg);
        }
        rate_sq_sum += row.rate_deg_s * row.rate_deg_s;
        min_iq = min_iq.min(row.applied_current_a);
        max_iq = max_iq.max(row.applied_current_a);
        let wheel_force_n = (KT_NM_PER_A / RADIUS_M) * row.applied_current_a;
        net_work_j += wheel_force_n * row.speed_mps * row.dt_s;

        if let Some(res) = row.clock.observer_residual_mps2 {
            min_res = min_res.min(res);
            max_res = max_res.max(res);
        }
        if let Some(guard) = row.clock.launch_guard_active {
            if let Some(prev) = prev_guard
                && prev != guard
            {
                guard_switches = guard_switches.saturating_add(1);
                if first_switch_tick.is_none() {
                    first_switch_tick = Some(row.tick);
                }
            }
            prev_guard = Some(guard);
        }
        if first_switch_tick.is_some() && row.pitch_deg.abs() > peak_pitch_after_switch_abs {
            peak_pitch_after_switch_abs = row.pitch_deg.abs();
            peak_pitch_after_switch_tick = Some(row.tick);
        }
    });

    let rms_rate_deg_s = if window_count > 0 {
        (rate_sq_sum / f64::from(window_count)).sqrt()
    } else {
        0.0
    };
    let pitch_p2p_full_deg = if min_pitch_full.is_finite() {
        max_pitch_full - min_pitch_full
    } else {
        0.0
    };
    let pitch_p2p_10ms_deg = if min_pitch_10ms.is_finite() {
        max_pitch_10ms - min_pitch_10ms
    } else {
        0.0
    };
    let current_ripple_a = if min_iq.is_finite() {
        max_iq - min_iq
    } else {
        0.0
    };
    let residual_range_mps2 = if min_res.is_finite() {
        max_res - min_res
    } else {
        0.0
    };
    let peak_pitch_lag_ticks = match (first_switch_tick, peak_pitch_after_switch_tick) {
        (Some(sw), Some(pk)) => Some(i64::from(pk) - i64::from(sw)),
        _ => None,
    };

    DownhillMetrics {
        completed: summary.completed(),
        pitch_p2p_full_deg,
        pitch_p2p_10ms_deg,
        rms_rate_deg_s,
        guard_switches,
        current_ripple_a,
        net_work_j,
        residual_range_mps2,
        first_switch_tick,
        peak_pitch_lag_ticks,
    }
}

/// Emit the static `0.149 vs 0.151 m/s^2` launch-guard probe and the full
/// 5 presets × 3 delays × 3 dampings + ablations + Keel downhill table.
pub(crate) fn run_downhill_table() {
    println!("{DOWNHILL_HEADER}");
    for direction in [Direction::Forward, Direction::Reverse] {
        let (below, _) = TrailBaselineAdapter::static_downhill_target_deg(
            TrailPreset::Balanced,
            Ablation::Full,
            direction,
            -1.0,
            0.149,
        );
        let (above, _) = TrailBaselineAdapter::static_downhill_target_deg(
            TrailPreset::Balanced,
            Ablation::Full,
            direction,
            -1.0,
            0.151,
        );
        let step = (below - above).abs();
        println!(
            "launch_guard_probe_{},balanced,full,0,0.0,true,{step:.4},{step:.4},0.0000,1,0.0000,0.00,0.0020,,",
            direction.label()
        );
    }
    for &delay_ticks in &[1_usize, 2, 4] {
        for &damping in &[0.0_f64, 1.5, 4.0] {
            let scenario = downhill_scenario(delay_ticks, damping);
            for preset in TrailPreset::ALL {
                for ablation in Ablation::DOWNHILL {
                    let mut ctrl = TrailBaselineAdapter::new(preset, ablation, scenario.mass_kg);
                    let m = measure_downhill(scenario, &mut ctrl);
                    print_downhill_row(scenario, preset.name(), ablation.name(), m);
                }
            }
            for (name, transient) in [("keel_ride", false), ("keel_transient", true)] {
                let mut ctrl = KeelRideAdapter::new(scenario.mass_kg, transient);
                let m = measure_downhill(scenario, &mut ctrl);
                print_downhill_row(scenario, name, "production", m);
            }
        }
    }
}

fn print_downhill_row(scenario: Scenario, controller: &str, ablation: &str, m: DownhillMetrics) {
    let first_sw = m
        .first_switch_tick
        .map_or_else(String::new, |t| t.to_string());
    let lag = m
        .peak_pitch_lag_ticks
        .map_or_else(String::new, |d| d.to_string());
    println!(
        "{},{controller},{ablation},{},{:.1},{},{:.4},{:.4},{:.4},{},{:.4},{:.2},{:.4},{first_sw},{lag}",
        scenario.name,
        scenario.sensors.imu_delay_ticks.saturating_mul(2),
        scenario.damping_s_inv,
        m.completed,
        m.pitch_p2p_full_deg,
        m.pitch_p2p_10ms_deg,
        m.rms_rate_deg_s,
        m.guard_switches,
        m.current_ripple_a,
        m.net_work_j,
        m.residual_range_mps2,
    );
}

/// Closed-loop edge scenarios for continuous downhill evaluation: short transition,
/// matched downhill braking, genuinely accelerating descent, and mass mismatch (±25 kg).
pub(crate) fn continuous_downhill_edge_scenarios() -> [(&'static str, Scenario, f64); 5] {
    [
        (
            "short_80ms_descent",
            Scenario {
                name: "short_80ms_descent",
                mass_kg: 85.0,
                initial_speed_mps: 7.0,
                rolling_resistance_mps2: 0.0,
                damping_s_inv: 1.5,
                direction: Direction::Forward,
                sensors: SensorProfile::matched(2),
                electrical: ElectricalModel::Fixed { limit_a: 60.0 },
                duration_ticks: 2_500,
                profile: StimulusProfile::SmoothGradeTransition {
                    transition_start: 250,
                    transition_ticks: 40,
                    target_extra_resistance_mps2: -1.0,
                },
            },
            85.0,
        ),
        (
            "downhill_matched_braking",
            Scenario {
                name: "downhill_matched_braking",
                mass_kg: 85.0,
                initial_speed_mps: 7.0,
                rolling_resistance_mps2: 0.0,
                damping_s_inv: 1.5,
                direction: Direction::Forward,
                sensors: SensorProfile::matched(2),
                electrical: ElectricalModel::Fixed { limit_a: 60.0 },
                duration_ticks: 2_500,
                profile: StimulusProfile::DownhillWithDemand {
                    transition_start: 250,
                    transition_ticks: 100,
                    target_extra_resistance_mps2: -1.0,
                    demand_start: 750,
                    demand_end: 1_500,
                    demand_mps2: -1.0,
                },
            },
            85.0,
        ),
        (
            "accelerating_descent",
            Scenario {
                name: "accelerating_descent",
                mass_kg: 85.0,
                initial_speed_mps: 7.0,
                rolling_resistance_mps2: 0.0,
                damping_s_inv: 1.5,
                direction: Direction::Forward,
                sensors: SensorProfile::matched(2),
                electrical: ElectricalModel::Fixed { limit_a: 60.0 },
                duration_ticks: 2_500,
                profile: StimulusProfile::DownhillWithDemand {
                    transition_start: 250,
                    transition_ticks: 100,
                    target_extra_resistance_mps2: -1.0,
                    demand_start: 750,
                    demand_end: 1_500,
                    demand_mps2: 0.6,
                },
            },
            85.0,
        ),
        (
            "downhill_mass_under_60kg",
            Scenario {
                name: "downhill_mass_under_60kg",
                mass_kg: 60.0,
                ..downhill_scenario(2, 1.5)
            },
            85.0,
        ),
        (
            "downhill_mass_over_110kg",
            Scenario {
                name: "downhill_mass_over_110kg",
                mass_kg: 110.0,
                ..downhill_scenario(2, 1.5)
            },
            85.0,
        ),
    ]
}

/// Evaluate continuous downhill support against launch, brake onset, step latency,
/// short transitions, downhill braking, accelerating descents, and mass error.
pub(crate) fn run_downhill_eval_table() {
    println!("{DOWNHILL_EVAL_HEADER}");
    let ablations = [
        Ablation::Full,
        Ablation::ContinuousDownhill,
        Ablation::NoDownhillAngle,
        Ablation::NoLaunchGuard,
    ];
    let synthetic_probes = [
        ("launch_400ms", 0.91_f64, 1.74_f64, 200_u32),
        ("brake_onset_80ms", -0.54_f64, 0.44_f64, 40_u32),
        ("balanced_step_1000ms", -1.0_f64, 0.07_f64, 500_u32),
    ];
    for (probe, pred, meas, ticks) in synthetic_probes {
        for direction in [Direction::Forward, Direction::Reverse] {
            for preset in TrailPreset::ALL {
                if probe == "balanced_step_1000ms" && preset != TrailPreset::Balanced {
                    continue;
                }
                for ablation in ablations {
                    let (onset_ms, peak_abs, final_deg) =
                        TrailBaselineAdapter::replay_synthetic_downhill_step(
                            preset, ablation, direction, pred, meas, ticks,
                        );
                    let onset_str = onset_ms.map_or_else(String::new, |ms| format!("{ms:.1}"));
                    println!(
                        "{probe},{},{},{},true,{onset_str},{peak_abs:.4},{final_deg:.4},0.0000,0.0000,0.0000",
                        preset.name(),
                        ablation.name(),
                        direction.label(),
                    );
                }
            }
        }
    }

    for (label, scenario, assumed_mass_kg) in continuous_downhill_edge_scenarios() {
        for ablation in ablations {
            let mut ctrl =
                TrailBaselineAdapter::new(TrailPreset::Balanced, ablation, assumed_mass_kg);
            let mut min_pitch = f64::INFINITY;
            let mut max_pitch = f64::NEG_INFINITY;
            let mut rate_sq_sum = 0.0_f64;
            let mut count = 0_u32;
            let summary = run_isolated(scenario, &mut ctrl, |row| {
                if row.tick >= scenario.duration_ticks.saturating_sub(1_000) {
                    min_pitch = min_pitch.min(row.pitch_deg);
                    max_pitch = max_pitch.max(row.pitch_deg);
                    rate_sq_sum += row.rate_deg_s * row.rate_deg_s;
                    count = count.saturating_add(1);
                }
            });
            let p2p = if min_pitch.is_finite() {
                max_pitch - min_pitch
            } else {
                0.0
            };
            let rms = if count > 0 {
                (rate_sq_sum / f64::from(count)).sqrt()
            } else {
                0.0
            };
            println!(
                "{label},balanced,{},{},{},,0.0000,{:.4},{p2p:.4},{rms:.4},{:.4}",
                ablation.name(),
                scenario.direction.label(),
                summary.completed(),
                summary.final_pitch_deg,
                summary.peak_pitch_deg,
            );
        }
        let mut keel = KeelRideAdapter::new(assumed_mass_kg, true);
        let mut min_pitch = f64::INFINITY;
        let mut max_pitch = f64::NEG_INFINITY;
        let mut rate_sq_sum = 0.0_f64;
        let mut count = 0_u32;
        let summary = run_isolated(scenario, &mut keel, |row| {
            if row.tick >= scenario.duration_ticks.saturating_sub(1_000) {
                min_pitch = min_pitch.min(row.pitch_deg);
                max_pitch = max_pitch.max(row.pitch_deg);
                rate_sq_sum += row.rate_deg_s * row.rate_deg_s;
                count = count.saturating_add(1);
            }
        });
        let p2p = if min_pitch.is_finite() {
            max_pitch - min_pitch
        } else {
            0.0
        };
        let rms = if count > 0 {
            (rate_sq_sum / f64::from(count)).sqrt()
        } else {
            0.0
        };
        println!(
            "{label},keel_transient,production,{},{},,0.0000,{:.4},{p2p:.4},{rms:.4},{:.4}",
            scenario.direction.label(),
            summary.completed(),
            summary.final_pitch_deg,
            summary.peak_pitch_deg,
        );
    }
}
