//! Braking-release lag (`--brake`) and carve-support (`--carve`) matched-plant studies.
//!
//! Compares identical independent plants across `full`, `no_brake_tilt`,
//! `discard_stale_brake`, `no_turn_tilt`, and production `keel_transient`.

use super::{
    baseline::{Ablation, KeelRideAdapter, TrailBaselineAdapter, TrailPreset},
    clock::AdmissionDisposition,
    plant::{
        Direction, ElectricalModel, RecoveryController, Scenario, SensorProfile, StimulusProfile,
        run_isolated,
    },
};

pub(crate) const BRAKE_HEADER: &str = "scenario,controller,ablation,delay_ms,damping_s_inv,direction,completed,intent_end_ms,fb_cross_ms,brake_opt_impulse_as,release_opt_impulse_as,brake_peak_cmd_diff_a,release_peak_cmd_diff_a,release_peak_diff_ms,brake_peak_pitch_diff_deg,release_peak_pitch_diff_deg,brake_decel_diff_mps2,probe_angle_deg,probe_req_a,probe_granted_a,probe_disposition";

pub(crate) const CARVE_HEADER: &str = "scenario,controller,ablation,direction,completed,peak_req_turn_deg,mean_granted_opt_a,opt_impulse_as,peak_pitch_delta_deg,mean_pitch_delta_deg,peak_cmd_delta_a,speed_drift_delta_mps,exit_pitch_delta_deg,aggregate_cancel_ticks,probe_req_a,probe_granted_a,probe_disposition";

/// Tick window bounds for the smooth braking-and-release schedule (`500 Hz`).
const BRAKE_START_TICK: u32 = 250; // 0.5 s
const BRAKE_RAMP_TICKS: u32 = 150; // 300 ms
const RELEASE_START_TICK: u32 = 1_000; // 2.0 s
const RELEASE_WINDOW_END_TICK: u32 = 1_300; // 2.6 s (first 600 ms of release)
const BRAKE_DURATION_TICKS: u32 = 1_600; // 3.2 s

/// Tick window bounds for the 0.25 g carve maneuvers (`500 Hz`).
const CARVE_START_TICK: u32 = 250; // 0.5 s
const CARVE_END_TICK: u32 = 1_250; // 2.5 s
const CARVE_DURATION_TICKS: u32 = 1_750; // 3.5 s

#[derive(Clone, Debug)]
struct CapturedRun {
    completed: bool,
    emitted_a: Vec<f64>,
    pitch_deg: Vec<f64>,
    speed_mps: Vec<f64>,
    realized_accel_mps2: Vec<f64>,
    feedback_filtered_a: Vec<Option<f64>>,
    granted_opt_a: Vec<Option<f64>>,
    requested_turn_deg: Vec<Option<f64>>,
    disposition: Vec<AdmissionDisposition>,
    demand_mps2: Vec<f64>,
}

fn capture_run<C: RecoveryController>(scenario: Scenario, controller: &mut C) -> CapturedRun {
    let cap = usize::try_from(scenario.duration_ticks).unwrap_or(0);
    let mut emitted_a = Vec::with_capacity(cap);
    let mut pitch_deg = Vec::with_capacity(cap);
    let mut speed_mps = Vec::with_capacity(cap);
    let mut realized_accel_mps2 = Vec::with_capacity(cap);
    let mut feedback_filtered_a = Vec::with_capacity(cap);
    let mut granted_opt_a = Vec::with_capacity(cap);
    let mut requested_turn_deg = Vec::with_capacity(cap);
    let mut disposition = Vec::with_capacity(cap);
    let mut demand_mps2 = Vec::with_capacity(cap);

    let summary = run_isolated(scenario, controller, |row| {
        emitted_a.push(row.emitted_current_a);
        pitch_deg.push(row.pitch_deg);
        speed_mps.push(row.speed_mps);
        realized_accel_mps2.push(row.realized_accel_mps2);
        feedback_filtered_a.push(row.clock.feedback_filtered_a);
        granted_opt_a.push(row.clock.granted_optional_a);
        requested_turn_deg.push(row.clock.requested_turn_deg);
        disposition.push(row.clock.disposition);
        demand_mps2.push(row.accel_demand_mps2);
    });

    CapturedRun {
        completed: summary.completed(),
        emitted_a,
        pitch_deg,
        speed_mps,
        realized_accel_mps2,
        feedback_filtered_a,
        granted_opt_a,
        requested_turn_deg,
        disposition,
        demand_mps2,
    }
}

/// Metrics comparing a braking variant against the matched `no_brake_tilt` control.
#[derive(Clone, Copy, Debug)]
pub(crate) struct BrakeReleaseMetrics {
    pub(crate) completed: bool,
    pub(crate) intent_end_ms: Option<f64>,
    pub(crate) fb_cross_ms: Option<f64>,
    pub(crate) brake_opt_impulse_as: f64,
    pub(crate) release_opt_impulse_as: f64,
    pub(crate) brake_peak_cmd_diff_a: f64,
    pub(crate) release_peak_cmd_diff_a: f64,
    pub(crate) release_peak_diff_ms: f64,
    pub(crate) brake_peak_pitch_diff_deg: f64,
    pub(crate) release_peak_pitch_diff_deg: f64,
    pub(crate) brake_decel_diff_mps2: f64,
}

/// Construct a brake-and-release scenario.
#[expect(
    clippy::too_many_arguments,
    reason = "Scenario parameters map directly to physical test dimensions"
)]
pub(crate) const fn brake_release_scenario(
    name: &'static str,
    delay_ticks: usize,
    damping_s_inv: f64,
    direction: Direction,
    release_ramp_ticks: u32,
    release_target_mps2: f64,
    extra_resistance_mps2: f64,
    lateral_g: f64,
) -> Scenario {
    Scenario {
        name,
        mass_kg: 85.0,
        initial_speed_mps: 6.0,
        rolling_resistance_mps2: 0.18,
        damping_s_inv,
        direction,
        sensors: SensorProfile::matched(delay_ticks),
        electrical: ElectricalModel::Fixed { limit_a: 60.0 },
        duration_ticks: BRAKE_DURATION_TICKS,
        profile: StimulusProfile::BrakeRelease {
            brake_start: BRAKE_START_TICK,
            brake_ramp_ticks: BRAKE_RAMP_TICKS,
            brake_demand_mps2: -1.6,
            release_start: RELEASE_START_TICK,
            release_ramp_ticks,
            release_target_mps2,
            extra_resistance_mps2,
            lateral_g,
        },
    }
}

/// Compare `variant` against the matched `no_brake_tilt` run on identical plant inputs.
pub(crate) fn measure_brake_release(
    scenario: Scenario,
    preset: TrailPreset,
    ablation: Ablation,
) -> BrakeReleaseMetrics {
    let mut base_ctrl = TrailBaselineAdapter::new(preset, Ablation::NoBrakeTilt, scenario.mass_kg);
    let base = capture_run(scenario, &mut base_ctrl);
    let mut var_ctrl = TrailBaselineAdapter::new(preset, ablation, scenario.mass_kg);
    let var = capture_run(scenario, &mut var_ctrl);
    compare_brake_runs(scenario.direction, &var, &base)
}

fn compare_brake_runs(
    direction: Direction,
    var: &CapturedRun,
    base: &CapturedRun,
) -> BrakeReleaseMetrics {
    let dir = direction.sign();
    let n = var.emitted_a.len().min(base.emitted_a.len());
    let brake_start = usize::try_from(BRAKE_START_TICK).unwrap_or(0);
    let release_start = usize::try_from(RELEASE_START_TICK).unwrap_or(0);
    let release_end = usize::try_from(RELEASE_WINDOW_END_TICK).unwrap_or(0).min(n);

    let mut intent_end_ms = None;
    let mut fb_cross_ms = None;
    let mut brake_opt_impulse_as = 0.0_f64;
    let mut release_opt_impulse_as = 0.0_f64;
    let mut brake_peak_cmd_diff_a = 0.0_f64;
    let mut release_peak_cmd_diff_a = 0.0_f64;
    let mut release_peak_diff_ms = 0.0_f64;
    let mut brake_peak_pitch_diff_deg = 0.0_f64;
    let mut release_peak_pitch_diff_deg = 0.0_f64;
    let mut brake_decel_diff_sum = 0.0_f64;
    let mut brake_ticks = 0_u32;

    for i in brake_start..release_end {
        let opt = var.granted_opt_a[i].unwrap_or(0.0) * dir;
        let cmd_diff = (var.emitted_a[i] - base.emitted_a[i]).abs();
        let pitch_diff = (var.pitch_deg[i] - base.pitch_deg[i]).abs();
        if i < release_start {
            brake_opt_impulse_as += opt * 0.002;
            brake_peak_cmd_diff_a = brake_peak_cmd_diff_a.max(cmd_diff);
            brake_peak_pitch_diff_deg = brake_peak_pitch_diff_deg.max(pitch_diff);
            brake_decel_diff_sum +=
                (var.realized_accel_mps2[i] - base.realized_accel_mps2[i]) * dir;
            brake_ticks = brake_ticks.saturating_add(1);
        } else {
            let elapsed_ms = f64::from(u32::try_from(i - release_start).unwrap_or(0)) * 2.0;
            if intent_end_ms.is_none() && var.demand_mps2[i] * dir >= 0.0 {
                intent_end_ms = Some(elapsed_ms);
            }
            if fb_cross_ms.is_none() && var.feedback_filtered_a[i].unwrap_or(0.0) * dir > 0.0 {
                fb_cross_ms = Some(elapsed_ms);
            }
            release_opt_impulse_as += opt * 0.002;
            if cmd_diff > release_peak_cmd_diff_a {
                release_peak_cmd_diff_a = cmd_diff;
                release_peak_diff_ms = elapsed_ms;
            }
            release_peak_pitch_diff_deg = release_peak_pitch_diff_deg.max(pitch_diff);
        }
    }

    let brake_decel_diff_mps2 = if brake_ticks > 0 {
        brake_decel_diff_sum / f64::from(brake_ticks)
    } else {
        0.0
    };

    BrakeReleaseMetrics {
        completed: var.completed && base.completed,
        intent_end_ms,
        fb_cross_ms,
        brake_opt_impulse_as,
        release_opt_impulse_as,
        brake_peak_cmd_diff_a,
        release_peak_cmd_diff_a,
        release_peak_diff_ms,
        brake_peak_pitch_diff_deg,
        release_peak_pitch_diff_deg,
        brake_decel_diff_mps2,
    }
}

fn fmt_opt_f64(v: Option<f64>, prec: usize) -> String {
    v.map_or_else(String::new, |x| format!("{x:.prec$}"))
}

fn print_brake_row(scenario: Scenario, controller: &str, ablation: &str, m: BrakeReleaseMetrics) {
    let intent_end = fmt_opt_f64(m.intent_end_ms, 1);
    let fb_cross = fmt_opt_f64(m.fb_cross_ms, 1);
    println!(
        "{},{controller},{ablation},{},{:.1},{},{},{intent_end},{fb_cross},{:.4},{:.4},{:.4},{:.4},{:.1},{:.4},{:.4},{:.4},,,,",
        scenario.name,
        scenario.sensors.imu_delay_ticks.saturating_mul(2),
        scenario.damping_s_inv,
        scenario.direction.label(),
        m.completed,
        m.brake_opt_impulse_as,
        m.release_opt_impulse_as,
        m.brake_peak_cmd_diff_a,
        m.release_peak_cmd_diff_a,
        m.release_peak_diff_ms,
        m.brake_peak_pitch_diff_deg,
        m.release_peak_pitch_diff_deg,
        m.brake_decel_diff_mps2,
    );
}

fn print_keel_brake_row(scenario: Scenario, run: &CapturedRun) {
    let dir = scenario.direction.sign();
    let release_start = usize::try_from(RELEASE_START_TICK).unwrap_or(0);
    let release_end = usize::try_from(RELEASE_WINDOW_END_TICK)
        .unwrap_or(0)
        .min(run.demand_mps2.len());
    let mut intent_end_ms = None;
    for i in release_start..release_end {
        if run.demand_mps2[i] * dir >= 0.0 {
            intent_end_ms = Some(f64::from(u32::try_from(i - release_start).unwrap_or(0)) * 2.0);
            break;
        }
    }
    let intent_end = fmt_opt_f64(intent_end_ms, 1);
    // Leave unobserved optional telemetry and paired-delta columns empty rather than
    // reporting a self-comparison as zero.
    println!(
        "{},keel_transient,production,{},{:.1},{},{},{intent_end},,,,,,,,,,,,,",
        scenario.name,
        scenario.sensors.imu_delay_ticks.saturating_mul(2),
        scenario.damping_s_inv,
        scenario.direction.label(),
        run.completed,
    );
}

/// Run the isolated braking probe, 45-case fast-release sweep, and slow/coast/reverse/descent/carve checks.
pub(crate) fn run_brake_release_table() {
    println!("{BRAKE_HEADER}");
    let (theta_deg, req_a, granted_a, disp) =
        TrailBaselineAdapter::isolated_brake_probe(TrailPreset::Balanced, 1.4, 6.0, -33.0);
    println!(
        "isolated_brake_probe,balanced,isolated_probe,0,0.0,forward,true,,,,,,,,,,,{theta_deg:.4},{req_a:.4},{granted_a:.4},{disp}",
    );

    // 45 fast-release cases: 5 presets x 3 delays (2/4/8 ms) x 3 damping levels (0/1.5/4.0).
    for &delay_ticks in &[1_usize, 2, 4] {
        for &damping in &[0.0_f64, 1.5, 4.0] {
            let scenario = brake_release_scenario(
                "fast_release_160ms",
                delay_ticks,
                damping,
                Direction::Forward,
                80,
                0.4,
                0.0,
                0.0,
            );
            for preset in TrailPreset::ALL {
                for ablation in [Ablation::Full, Ablation::DiscardStaleBrake] {
                    let m = measure_brake_release(scenario, preset, ablation);
                    print_brake_row(scenario, preset.name(), ablation.name(), m);
                }
            }
        }
    }

    // Slow release, coast release, reverse, descent, and carving contexts on Balanced.
    let extra_cases = [
        brake_release_scenario(
            "slow_release_550ms",
            2,
            1.5,
            Direction::Forward,
            275,
            0.4,
            0.0,
            0.0,
        ),
        brake_release_scenario(
            "coast_release_160ms",
            2,
            1.5,
            Direction::Forward,
            80,
            0.0,
            0.0,
            0.0,
        ),
        brake_release_scenario(
            "reverse_fast_release",
            2,
            1.5,
            Direction::Reverse,
            80,
            0.4,
            0.0,
            0.0,
        ),
        brake_release_scenario(
            "descent_fast_release",
            2,
            1.5,
            Direction::Forward,
            80,
            0.4,
            -1.0,
            0.0,
        ),
        brake_release_scenario(
            "carve_fast_release",
            2,
            1.5,
            Direction::Forward,
            80,
            0.4,
            0.0,
            0.25,
        ),
    ];
    for scenario in extra_cases {
        for ablation in [Ablation::Full, Ablation::DiscardStaleBrake] {
            let m = measure_brake_release(scenario, TrailPreset::Balanced, ablation);
            print_brake_row(scenario, TrailPreset::Balanced.name(), ablation.name(), m);
        }
        let mut keel = KeelRideAdapter::new(scenario.mass_kg, true);
        let k_run = capture_run(scenario, &mut keel);
        print_keel_brake_row(scenario, &k_run);
    }
}

/// Metrics comparing a carve run against the matched `no_turn_tilt` control.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CarveMetrics {
    pub(crate) completed: bool,
    pub(crate) peak_req_turn_deg: f64,
    pub(crate) mean_granted_opt_a: f64,
    pub(crate) opt_impulse_as: f64,
    pub(crate) peak_pitch_delta_deg: f64,
    pub(crate) mean_pitch_delta_deg: f64,
    pub(crate) peak_cmd_delta_a: f64,
    pub(crate) speed_drift_delta_mps: f64,
    pub(crate) exit_pitch_delta_deg: f64,
    pub(crate) aggregate_cancel_ticks: u32,
}

/// Construct a 0.25 g carve scenario at 6 m/s.
pub(crate) const fn carve_scenario(
    name: &'static str,
    direction: Direction,
    lateral_g: f64,
    s_turn_switch_tick: Option<u32>,
    demand_mps2: f64,
    extra_resistance_mps2: f64,
    rough_pulse_mps2: f64,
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
        duration_ticks: CARVE_DURATION_TICKS,
        profile: StimulusProfile::CarveManeuver {
            carve_start: CARVE_START_TICK,
            carve_end: CARVE_END_TICK,
            lateral_g,
            s_turn_switch_tick,
            demand_mps2,
            extra_resistance_mps2,
            rough_pulse_mps2,
        },
    }
}

/// Compare `full` (turn tilt enabled) against matched `no_turn_tilt` on identical plants.
pub(crate) fn measure_carve(scenario: Scenario, preset: TrailPreset) -> CarveMetrics {
    let mut base_ctrl = TrailBaselineAdapter::new(preset, Ablation::NoTurnTilt, scenario.mass_kg);
    let base = capture_run(scenario, &mut base_ctrl);
    let mut full_ctrl = TrailBaselineAdapter::new(preset, Ablation::Full, scenario.mass_kg);
    let full = capture_run(scenario, &mut full_ctrl);
    compare_carve_runs(scenario.direction, &full, &base)
}

fn compare_carve_runs(
    direction: Direction,
    full: &CapturedRun,
    base: &CapturedRun,
) -> CarveMetrics {
    let dir = direction.sign();
    let n = full.emitted_a.len().min(base.emitted_a.len());
    let start = usize::try_from(CARVE_START_TICK).unwrap_or(0);
    let end = usize::try_from(CARVE_END_TICK).unwrap_or(0).min(n);

    let mut peak_req_turn_deg = 0.0_f64;
    let mut granted_sum = 0.0_f64;
    let mut pitch_delta_sum = 0.0_f64;
    let mut peak_pitch_delta_deg = 0.0_f64;
    let mut peak_cmd_delta_a = 0.0_f64;
    let mut cancel_ticks = 0_u32;
    let mut carve_ticks = 0_u32;
    let mut exit_pitch_delta_deg = 0.0_f64;

    for i in start..n {
        let p_delta = (full.pitch_deg[i] - base.pitch_deg[i]) * dir;
        if i < end {
            peak_req_turn_deg =
                peak_req_turn_deg.max(full.requested_turn_deg[i].unwrap_or(0.0).abs());
            let granted = full.granted_opt_a[i].unwrap_or(0.0) * dir;
            granted_sum += granted;
            pitch_delta_sum += p_delta;
            if p_delta.abs() > peak_pitch_delta_deg.abs() {
                peak_pitch_delta_deg = p_delta;
            }
            peak_cmd_delta_a = peak_cmd_delta_a.max((full.emitted_a[i] - base.emitted_a[i]).abs());
            if matches!(
                full.disposition[i],
                AdmissionDisposition::HardCancellation(_) | AdmissionDisposition::HeadroomClipped
            ) {
                cancel_ticks = cancel_ticks.saturating_add(1);
            }
            carve_ticks = carve_ticks.saturating_add(1);
        } else {
            exit_pitch_delta_deg = exit_pitch_delta_deg.max(p_delta.abs());
        }
    }

    let mean_granted_opt_a = if carve_ticks > 0 {
        granted_sum / f64::from(carve_ticks)
    } else {
        0.0
    };
    let mean_pitch_delta_deg = if carve_ticks > 0 {
        pitch_delta_sum / f64::from(carve_ticks)
    } else {
        0.0
    };
    let speed_drift_delta_mps = if end > 0 {
        (full.speed_mps[end - 1] - base.speed_mps[end - 1]) * dir
    } else {
        0.0
    };

    CarveMetrics {
        completed: full.completed && base.completed,
        peak_req_turn_deg,
        mean_granted_opt_a,
        opt_impulse_as: granted_sum * 0.002,
        peak_pitch_delta_deg,
        mean_pitch_delta_deg,
        peak_cmd_delta_a,
        speed_drift_delta_mps,
        exit_pitch_delta_deg,
        aggregate_cancel_ticks: cancel_ticks,
    }
}

/// Core + extended carve scenarios (neutral, light/sustained drive, braking, left/right,
/// reverse, S-turn, climb/descent slopes, and rough surface).
pub(crate) fn carve_scenarios() -> [Scenario; 10] {
    [
        carve_scenario(
            "carve_neutral_coast",
            Direction::Forward,
            0.25,
            None,
            0.0,
            0.0,
            0.0,
        ),
        carve_scenario(
            "carve_light_drive",
            Direction::Forward,
            0.25,
            None,
            0.3,
            0.0,
            0.0,
        ),
        carve_scenario(
            "carve_sustained_drive",
            Direction::Forward,
            0.25,
            None,
            1.0,
            0.0,
            0.0,
        ),
        carve_scenario(
            "carve_braking",
            Direction::Forward,
            0.25,
            None,
            -1.0,
            0.0,
            0.0,
        ),
        carve_scenario(
            "carve_left_drive",
            Direction::Forward,
            -0.25,
            None,
            0.6,
            0.0,
            0.0,
        ),
        carve_scenario(
            "carve_reverse_drive",
            Direction::Reverse,
            0.25,
            None,
            0.6,
            0.0,
            0.0,
        ),
        carve_scenario(
            "carve_s_turn_drive",
            Direction::Forward,
            0.25,
            Some(750),
            0.6,
            0.0,
            0.0,
        ),
        carve_scenario(
            "carve_climb_slope",
            Direction::Forward,
            0.25,
            None,
            0.6,
            1.0,
            0.0,
        ),
        carve_scenario(
            "carve_descent_slope",
            Direction::Forward,
            0.25,
            None,
            0.0,
            -1.0,
            0.0,
        ),
        carve_scenario(
            "carve_rough_surface",
            Direction::Forward,
            0.25,
            None,
            0.6,
            0.0,
            1.5,
        ),
    ]
}

/// Emit the isolated Balanced carve probes and full matched-plant carve sweep.
pub(crate) fn run_carve_table() {
    println!("{CARVE_HEADER}");
    for (label, pitch_err_deg) in [
        ("isolated_carve_drive_0_5deg", 0.5_f64),
        ("isolated_carve_drive_0_1deg", 0.1_f64),
        ("isolated_carve_neutral_0deg", 0.0_f64),
        ("isolated_carve_braking_neg0_5deg", -0.5_f64),
    ] {
        let (turn_deg, req_a, granted_a, disp) = TrailBaselineAdapter::isolated_carve_probe(
            TrailPreset::Balanced,
            0.25,
            6.0,
            pitch_err_deg,
        );
        println!(
            "{label},balanced,isolated_probe,forward,true,{turn_deg:.4},,,,,,,,,{req_a:.4},{granted_a:.4},{disp}",
        );
    }

    let scenarios = carve_scenarios();
    for (idx, scenario) in scenarios.into_iter().enumerate() {
        let presets: &[TrailPreset] = if idx < 4 {
            &TrailPreset::ALL
        } else {
            &[TrailPreset::Balanced]
        };
        for &preset in presets {
            let m = measure_carve(scenario, preset);
            println!(
                "{},{},full_vs_no_turn,{},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{},,,",
                scenario.name,
                preset.name(),
                scenario.direction.label(),
                m.completed,
                m.peak_req_turn_deg,
                m.mean_granted_opt_a,
                m.opt_impulse_as,
                m.peak_pitch_delta_deg,
                m.mean_pitch_delta_deg,
                m.peak_cmd_delta_a,
                m.speed_drift_delta_mps,
                m.exit_pitch_delta_deg,
                m.aggregate_cancel_ticks,
            );
        }
        let mut keel = KeelRideAdapter::new(scenario.mass_kg, true);
        let k_run = capture_run(scenario, &mut keel);
        // Leave unobserved optional telemetry and paired-delta columns empty for Keel.
        println!(
            "{},keel_transient,production,{},{},,,,,,,,,,,,",
            scenario.name,
            scenario.direction.label(),
            k_run.completed,
        );
    }
}
