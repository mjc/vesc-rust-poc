//! Propulsion-mismatch sensitivity (`--mismatch`) and actuator-level load/bump
//! path contribution (`--loads`) studies.

use super::{
    baseline::{Ablation, KeelRideAdapter, TrailBaselineAdapter, TrailPreset},
    clock::AdmissionDisposition,
    plant::{
        Direction, ElectricalModel, PlantPerturbation, RecoveryController, Scenario, SensorProfile,
        StimulusProfile, TerrainEvent, run_isolated_with_perturbation,
    },
};

pub(crate) const MISMATCH_HEADER: &str = "case,controller,calibration,actual_mass_kg,assumed_mass_kg,completed,mean_accel_residual_mps2,peak_abs_residual_mps2,false_bump_peak_mps2,peak_opt_a,opt_impulse_as,peak_pitch_deg,final_speed_mps";

pub(crate) const LOADS_HEADER: &str = "scenario,controller,ablation,completed,peak_opt_a,opt_impulse_as,post_release_peak_a,post_release_impulse_as,cancel_ticks,limit_ticks,peak_pitch_deg,peak_jerk_mps3,settle_ms";

/// Accel window `[250, 650)` (0.8 s) and release window `[650, 1000)` (0.7 s) at 500 Hz.
const MISMATCH_ACCEL_START: u32 = 250;
const MISMATCH_ACCEL_END: u32 = 650;
const MISMATCH_DURATION: u32 = 1_100;

/// Single mismatch case specification.
#[derive(Clone, Copy, Debug)]
pub(crate) struct MismatchCase {
    pub(crate) name: &'static str,
    pub(crate) calibration: &'static str,
    pub(crate) assumed_mass_kg: f64,
    pub(crate) scenario: Scenario,
    pub(crate) perturbation: PlantPerturbation,
}

/// Measured outputs for one propulsion-mismatch trial.
#[derive(Clone, Copy, Debug)]
pub(crate) struct MismatchMetrics {
    pub(crate) completed: bool,
    pub(crate) mean_accel_residual_mps2: f64,
    pub(crate) peak_abs_residual_mps2: f64,
    pub(crate) false_bump_peak_mps2: f64,
    pub(crate) peak_opt_a: f64,
    pub(crate) opt_impulse_as: f64,
    pub(crate) peak_pitch_deg: f64,
    pub(crate) final_speed_mps: f64,
}

const fn flat_accel_scenario(name: &'static str, mass_kg: f64, rolling_mps2: f64) -> Scenario {
    Scenario {
        name,
        mass_kg,
        initial_speed_mps: 6.0,
        rolling_resistance_mps2: rolling_mps2,
        damping_s_inv: 1.5,
        direction: Direction::Forward,
        sensors: SensorProfile::matched(2),
        electrical: ElectricalModel::Fixed { limit_a: 60.0 },
        duration_ticks: MISMATCH_DURATION,
        profile: StimulusProfile::SustainedDemand {
            start_tick: MISMATCH_ACCEL_START,
            end_tick: MISMATCH_ACCEL_END,
            demand_mps2: 2.0,
            extra_resistance_mps2: 0.0,
            lateral_g: 0.0,
        },
    }
}

const fn mismatch_case(
    name: &'static str,
    calibration: &'static str,
    actual_mass_kg: f64,
    assumed_mass_kg: f64,
    rolling_mps2: f64,
    perturbation: PlantPerturbation,
) -> MismatchCase {
    MismatchCase {
        name,
        calibration,
        assumed_mass_kg,
        scenario: flat_accel_scenario(name, actual_mass_kg, rolling_mps2),
        perturbation,
    }
}

fn terrain_and_fault_mismatch_cases() -> [MismatchCase; 4] {
    let n = PlantPerturbation::NOMINAL;
    [
        MismatchCase {
            scenario: Scenario {
                sensors: SensorProfile {
                    imu_delay_ticks: 2,
                    encoder_delay_ticks: 6,
                    current_delay_ticks: 1,
                    ..SensorProfile::matched(2)
                },
                ..flat_accel_scenario("channel_delay_mismatch", 85.0, 0.18)
            },
            ..mismatch_case(
                "channel_delay_mismatch",
                "uncalibrated",
                85.0,
                85.0,
                0.18,
                n,
            )
        },
        MismatchCase {
            scenario: Scenario {
                sensors: SensorProfile {
                    stale_window: Some((350, 400)),
                    ..SensorProfile::matched(2)
                },
                ..flat_accel_scenario("validation_loss_stale_110", 110.0, 0.18)
            },
            ..mismatch_case(
                "validation_loss_stale_110",
                "validation_loss",
                110.0,
                85.0,
                0.18,
                n,
            )
        },
        MismatchCase {
            scenario: Scenario {
                profile: StimulusProfile::SustainedDemand {
                    start_tick: MISMATCH_ACCEL_START,
                    end_tick: MISMATCH_ACCEL_END,
                    demand_mps2: 0.0,
                    extra_resistance_mps2: 0.64,
                    lateral_g: 0.0,
                },
                ..flat_accel_scenario("true_climb_0_64_matched", 85.0, 0.18)
            },
            ..mismatch_case("true_climb_0_64_matched", "calibrated", 85.0, 85.0, 0.18, n)
        },
        MismatchCase {
            scenario: Scenario {
                profile: StimulusProfile::Terrain(TerrainEvent::ImpactPulse {
                    start: 300,
                    duration: 25,
                    resistance_mps2: 3.0,
                    second_start: None,
                }),
                ..flat_accel_scenario("true_impact_50ms_matched", 85.0, 0.18)
            },
            ..mismatch_case(
                "true_impact_50ms_matched",
                "calibrated",
                85.0,
                85.0,
                0.18,
                n,
            )
        },
    ]
}

/// Build the full propulsion-mismatch vs terrain case matrix.
pub(crate) fn mismatch_cases() -> Vec<MismatchCase> {
    let n = PlantPerturbation::NOMINAL;
    let mut cases = vec![
        mismatch_case("mass_85_calibrated", "calibrated", 85.0, 85.0, 0.18, n),
        mismatch_case("mass_60_vs_85", "uncalibrated", 60.0, 85.0, 0.18, n),
        mismatch_case("mass_60_matched", "calibrated", 60.0, 60.0, 0.18, n),
        mismatch_case("mass_110_vs_85", "uncalibrated", 110.0, 85.0, 0.18, n),
        mismatch_case("mass_110_matched", "calibrated", 110.0, 110.0, 0.18, n),
        mismatch_case(
            "radius_plus_5pct",
            "uncalibrated",
            85.0,
            85.0,
            0.18,
            PlantPerturbation {
                radius_scale: 1.05,
                ..n
            },
        ),
        mismatch_case(
            "radius_minus_5pct",
            "uncalibrated",
            85.0,
            85.0,
            0.18,
            PlantPerturbation {
                radius_scale: 0.95,
                ..n
            },
        ),
        mismatch_case(
            "kt_plus_10pct",
            "uncalibrated",
            85.0,
            85.0,
            0.18,
            PlantPerturbation {
                kt_scale: 1.10,
                ..n
            },
        ),
        mismatch_case(
            "kt_minus_10pct",
            "uncalibrated",
            85.0,
            85.0,
            0.18,
            PlantPerturbation {
                kt_scale: 0.90,
                ..n
            },
        ),
        mismatch_case("resistance_high_0_45", "uncalibrated", 85.0, 85.0, 0.45, n),
        mismatch_case(
            "aero_drag_headwind",
            "uncalibrated",
            85.0,
            85.0,
            0.18,
            PlantPerturbation {
                aero_drag_inv_m: 0.008,
                ..n
            },
        ),
    ];
    cases.extend(terrain_and_fault_mismatch_cases());
    cases
}

/// Measure one mismatch case with a `TrailBaselineAdapter` (capturing apparent load,
/// post-release false bump transient, and optional current impulse).
pub(crate) fn measure_mismatch_trail(case: &MismatchCase, preset: TrailPreset) -> MismatchMetrics {
    let mut ctrl = TrailBaselineAdapter::new(preset, Ablation::Full, case.assumed_mass_kg);
    let mut max_rel_transient = 0.0_f64;
    let mut spy = TransientRecorder {
        inner: &mut ctrl,
        window_start: MISMATCH_ACCEL_END,
        window_end: MISMATCH_ACCEL_END + 200,
        tick: 0,
        max_positive_transient: &mut max_rel_transient,
    };
    let mut res_sum = 0.0_f64;
    let mut res_count = 0_u32;
    let mut peak_abs_res = 0.0_f64;
    let mut peak_opt_a = 0.0_f64;
    let mut opt_impulse_as = 0.0_f64;

    let summary = run_isolated_with_perturbation(case.scenario, case.perturbation, &mut spy, |r| {
        if let Some(res) = r.clock.observer_residual_mps2 {
            peak_abs_res = peak_abs_res.max(res.abs());
            if r.tick >= MISMATCH_ACCEL_START + 100 && r.tick < MISMATCH_ACCEL_END {
                res_sum += res;
                res_count = res_count.saturating_add(1);
            }
        }
        if let Some(opt) = r.clock.granted_optional_a {
            peak_opt_a = peak_opt_a.max(opt.abs());
            opt_impulse_as += opt.abs() * r.dt_s;
        }
    });

    let mean_accel_residual_mps2 = if res_count > 0 {
        res_sum / f64::from(res_count)
    } else {
        0.0
    };
    MismatchMetrics {
        completed: summary.completed(),
        mean_accel_residual_mps2,
        peak_abs_residual_mps2: peak_abs_res,
        false_bump_peak_mps2: max_rel_transient,
        peak_opt_a,
        opt_impulse_as,
        peak_pitch_deg: summary.peak_pitch_deg,
        final_speed_mps: summary.final_speed_mps,
    }
}

struct TransientRecorder<'a> {
    inner: &'a mut TrailBaselineAdapter,
    window_start: u32,
    window_end: u32,
    tick: u32,
    max_positive_transient: &'a mut f64,
}

impl RecoveryController for TransientRecorder<'_> {
    fn step_with_telemetry(
        &mut self,
        obs: super::plant::DelayedObservation,
    ) -> super::clock::ControlDecision {
        let decision = self.inner.step_with_telemetry(obs);
        if self.tick >= self.window_start && self.tick < self.window_end {
            let tr = self.inner.last_r_transient();
            if tr > *self.max_positive_transient {
                *self.max_positive_transient = tr;
            }
        }
        self.tick = self.tick.saturating_add(1);
        decision
    }
}

/// Emit the propulsion-mismatch vs terrain table (`--mismatch`).
pub(crate) fn run_mismatch_table() {
    println!("{MISMATCH_HEADER}");
    for case in mismatch_cases() {
        let m = measure_mismatch_trail(&case, TrailPreset::Trail);
        println!(
            "{},trail,{},{:.1},{:.1},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}",
            case.name,
            case.calibration,
            case.scenario.mass_kg,
            case.assumed_mass_kg,
            m.completed,
            m.mean_accel_residual_mps2,
            m.peak_abs_residual_mps2,
            m.false_bump_peak_mps2,
            m.peak_opt_a,
            m.opt_impulse_as,
            m.peak_pitch_deg,
            m.final_speed_mps,
        );
        let mut keel = KeelRideAdapter::new(case.assumed_mass_kg, true);
        let summary =
            run_isolated_with_perturbation(case.scenario, case.perturbation, &mut keel, |_| {});
        println!(
            "{},keel_transient,{},{:.1},{:.1},{},0.0000,0.0000,0.0000,0.0000,0.0000,{:.4},{:.4}",
            case.name,
            case.calibration,
            case.scenario.mass_kg,
            case.assumed_mass_kg,
            summary.completed(),
            summary.peak_pitch_deg,
            summary.final_speed_mps,
        );
    }
}

/// Specification for one load/bump path contribution scenario (`--loads`).
#[derive(Clone, Copy, Debug)]
pub(crate) struct LoadPathScenario {
    pub(crate) name: &'static str,
    pub(crate) scenario: Scenario,
    pub(crate) release_tick: u32,
}

/// Actuator-level metrics for one load/bump path ablation run.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LoadPathMetrics {
    pub(crate) completed: bool,
    pub(crate) peak_opt_a: f64,
    pub(crate) opt_impulse_as: f64,
    pub(crate) post_release_peak_a: f64,
    pub(crate) post_release_impulse_as: f64,
    pub(crate) cancel_ticks: u32,
    pub(crate) limit_ticks: u32,
    pub(crate) peak_pitch_deg: f64,
    pub(crate) peak_jerk_mps3: f64,
    pub(crate) settle_ms: Option<f64>,
}

const fn base_load_scenario(name: &'static str, profile: StimulusProfile) -> Scenario {
    Scenario {
        name,
        mass_kg: 85.0,
        initial_speed_mps: 7.0,
        rolling_resistance_mps2: 0.18,
        damping_s_inv: 1.5,
        direction: Direction::Forward,
        sensors: SensorProfile::matched(2),
        electrical: ElectricalModel::Fixed { limit_a: 60.0 },
        duration_ticks: 1_500,
        profile,
    }
}

const fn load_spec(name: &'static str, scenario: Scenario, release_tick: u32) -> LoadPathScenario {
    LoadPathScenario {
        name,
        scenario,
        release_tick,
    }
}

const fn adversarial_impact_specs(pulse: StimulusProfile) -> [LoadPathScenario; 4] {
    [
        load_spec(
            "impact_delayed_jitter",
            Scenario {
                sensors: SensorProfile {
                    jitter_cadence: true,
                    ..SensorProfile::matched(4)
                },
                ..base_load_scenario("impact_delayed_jitter", pulse)
            },
            225,
        ),
        load_spec(
            "impact_protection_window",
            Scenario {
                sensors: SensorProfile {
                    protection_window: Some((210, 240)),
                    ..SensorProfile::matched(2)
                },
                ..base_load_scenario("impact_protection_window", pulse)
            },
            225,
        ),
        load_spec(
            "impact_reduced_35a",
            Scenario {
                electrical: ElectricalModel::Fixed { limit_a: 35.0 },
                ..base_load_scenario("impact_reduced_35a", pulse)
            },
            225,
        ),
        load_spec(
            "impact_reverse_dir",
            Scenario {
                direction: Direction::Reverse,
                ..base_load_scenario("impact_reverse_dir", pulse)
            },
            225,
        ),
    ]
}

/// Construct the 6 core terrain load/bump profiles plus 4 adversarial checks.
pub(crate) fn load_path_scenarios() -> [LoadPathScenario; 10] {
    let pulse = StimulusProfile::Terrain(TerrainEvent::ImpactPulse {
        start: 200,
        duration: 25,
        resistance_mps2: 3.0,
        second_start: None,
    });
    let climb = StimulusProfile::Terrain(TerrainEvent::ImpactPulse {
        start: 200,
        duration: 500,
        resistance_mps2: 1.5,
        second_start: None,
    });
    let crest = StimulusProfile::Terrain(TerrainEvent::Crest {
        climb_start: 150,
        crest_start: 550,
        crest_ticks: 50,
        climb_mps2: 1.5,
    });
    let reversal = StimulusProfile::Terrain(TerrainEvent::GradeReversal {
        transition_start: 300,
        transition_ticks: 75,
        from_mps2: -1.5,
        to_mps2: 1.5,
    });
    let double_impact = StimulusProfile::Terrain(TerrainEvent::ImpactPulse {
        start: 200,
        duration: 25,
        resistance_mps2: 3.0,
        second_start: Some(285),
    });
    let flat = StimulusProfile::Terrain(TerrainEvent::ImpactPulse {
        start: 200,
        duration: 0,
        resistance_mps2: 0.0,
        second_start: None,
    });
    let [adv0, adv1, adv2, adv3] = adversarial_impact_specs(pulse);
    [
        load_spec(
            "impact_pulse_50ms",
            base_load_scenario("impact_pulse_50ms", pulse),
            225,
        ),
        load_spec(
            "sustained_climb_1_5",
            base_load_scenario("sustained_climb_1_5", climb),
            700,
        ),
        load_spec("crest_100ms", base_load_scenario("crest_100ms", crest), 600),
        load_spec(
            "reversal_150ms",
            base_load_scenario("reversal_150ms", reversal),
            375,
        ),
        load_spec(
            "double_impact_release",
            base_load_scenario("double_impact_release", double_impact),
            310,
        ),
        load_spec(
            "flat_negative_control",
            Scenario {
                rolling_resistance_mps2: 0.0,
                ..base_load_scenario("flat_negative_control", flat)
            },
            225,
        ),
        adv0,
        adv1,
        adv2,
        adv3,
    ]
}

/// Measure actuator-level contribution metrics for one controller on a load/bump scenario.
pub(crate) fn measure_load_path<C: RecoveryController>(
    spec: LoadPathScenario,
    controller: &mut C,
) -> LoadPathMetrics {
    let mut peak_opt_a = 0.0_f64;
    let mut opt_impulse_as = 0.0_f64;
    let mut post_release_peak_a = 0.0_f64;
    let mut post_release_impulse_as = 0.0_f64;
    let mut cancel_ticks = 0_u32;
    let mut limit_ticks = 0_u32;
    let mut peak_jerk_mps3 = 0.0_f64;
    let mut prev_accel: Option<f64> = None;
    let mut quiet_streak = 0_u32;
    let mut settle_ms = None;

    let summary = run_isolated_with_perturbation(
        spec.scenario,
        PlantPerturbation::NOMINAL,
        controller,
        |row| {
            if let Some(prev) = prev_accel
                && row.dt_s > 0.0
            {
                peak_jerk_mps3 =
                    peak_jerk_mps3.max(((row.realized_accel_mps2 - prev) / row.dt_s).abs());
            }
            prev_accel = Some(row.realized_accel_mps2);

            if let Some(opt) = row.clock.granted_optional_a {
                peak_opt_a = peak_opt_a.max(opt.abs());
                opt_impulse_as += opt.abs() * row.dt_s;
                if row.tick >= spec.release_tick {
                    post_release_peak_a = post_release_peak_a.max(opt.abs());
                    post_release_impulse_as += opt.abs() * row.dt_s;
                }
            }
            match row.clock.disposition {
                AdmissionDisposition::HardCancellation(_) => {
                    cancel_ticks = cancel_ticks.saturating_add(1);
                }
                AdmissionDisposition::NormalShedding | AdmissionDisposition::HeadroomClipped => {
                    limit_ticks = limit_ticks.saturating_add(1);
                }
                AdmissionDisposition::FullGrant | AdmissionDisposition::Unobserved => {}
            }
            if row.tick >= spec.release_tick && settle_ms.is_none() {
                if row.pitch_deg.abs() <= 0.5 && row.rate_deg_s.abs() <= 3.0 {
                    quiet_streak = quiet_streak.saturating_add(1);
                    if quiet_streak >= 50 {
                        let start_tick = row.tick.saturating_sub(49);
                        settle_ms =
                            Some(f64::from(start_tick.saturating_sub(spec.release_tick)) * 2.0);
                    }
                } else {
                    quiet_streak = 0;
                }
            }
        },
    );

    LoadPathMetrics {
        completed: summary.completed(),
        peak_opt_a,
        opt_impulse_as,
        post_release_peak_a,
        post_release_impulse_as,
        cancel_ticks,
        limit_ticks,
        peak_pitch_deg: summary.peak_pitch_deg,
        peak_jerk_mps3,
        settle_ms,
    }
}

/// Emit the actuator-level load and bump path contribution table (`--loads`).
pub(crate) fn run_loads_table() {
    println!("{LOADS_HEADER}");
    for spec in load_path_scenarios() {
        for ablation in Ablation::LOAD_PATHS {
            let mut ctrl =
                TrailBaselineAdapter::new(TrailPreset::Trail, ablation, spec.scenario.mass_kg);
            let m = measure_load_path(spec, &mut ctrl);
            print_load_row(spec.name, "trail", ablation.name(), m);
        }
        let mut keel = KeelRideAdapter::new(spec.scenario.mass_kg, true);
        let m = measure_load_path(spec, &mut keel);
        print_load_row(spec.name, "keel_transient", "production", m);
    }
}

fn print_load_row(scenario: &str, controller: &str, ablation: &str, m: LoadPathMetrics) {
    let settle = m.settle_ms.map_or_else(String::new, |v| format!("{v:.1}"));
    println!(
        "{scenario},{controller},{ablation},{},{:.4},{:.4},{:.4},{:.4},{},{},{:.4},{:.4},{settle}",
        m.completed,
        m.peak_opt_a,
        m.opt_impulse_as,
        m.post_release_peak_a,
        m.post_release_impulse_as,
        m.cancel_ticks,
        m.limit_ticks,
        m.peak_pitch_deg,
        m.peak_jerk_mps3,
    );
}
