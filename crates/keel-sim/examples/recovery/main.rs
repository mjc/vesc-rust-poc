//! Package-independent sustained riding recovery and matched-control fixture.
//!
//! Runs isolated 500 Hz 1 m linearized inverted-pendulum experiments comparing
//! five Trail Feel baseline presets (full, optional current removed, and per-path
//! ablations) alongside production `keel_core::ride::Ride` and `keel_core::lifecycle::Rolling`.

mod baseline;
mod clock;
mod downhill;
mod maneuvers;
mod matched_rides;
mod plant;
mod studies;
#[cfg(test)]
mod tests;

use std::{env, process::ExitCode};

use baseline::{Ablation, KeelRideAdapter, KeelRollingAdapter, TrailBaselineAdapter, TrailPreset};
use clock::{COMMON_CLOCK_HEADER, format_common_clock_row};
use downhill::{run_downhill_eval_table, run_downhill_table};
use maneuvers::{run_brake_release_table, run_carve_table};
use matched_rides::run_matched_rides_table;
use plant::{
    Direction, ElectricalModel, RecoveryController, RunSummary, Scenario, SensorProfile,
    StimulusProfile, run_isolated,
};
use studies::{run_loads_table, run_mismatch_table};

const HELP: &str = "usage: recovery [--summary | --presets | --sensitivity | --validation | --clock | --downhill | --downhill-eval | --brake | --carve | --mismatch | --loads | --matched-rides | --trace <SCENARIO>]

Commands:
  --summary        Run all matched-control, sensitivity, and validation tables (default)
  --presets        Compare all five presets (full, no_optional, per-path ablations) and Keel
  --sensitivity    Run heavy acceleration (110 kg, 1.8 m/s^2) and descent braking across b and authority
  --validation     Run unequal sensor ages, cadence jitter, motor stalls, reverse travel, and dynamic pack limits
  --clock          Emit common-clock aligned angle/headroom/admission trace across sign change, headroom drop, protection, and stale samples
  --downhill       Run 11 s smooth downhill oscillation sweep (5 presets x 3 delays x 3 dampings + ablations)
  --downhill-eval  Evaluate continuous downhill bound on launch, brake onset, step latency, and edge descents
  --brake          Compare brake compensation vs removal and stale-request discard across fast/slow/coast releases
  --carve          Compare 0.25 g carve support vs turn-disabled across neutral, drive, braking, S-turn, slopes, and rough surface
  --mismatch       Compare propulsion model mismatch (mass, radius, Kt, drag, delay, stale) against matched terrain
  --loads          Measure individual load, bump-lead, and feedforward path contributions at the actuator
  --matched-rides  Compare Keel package (rolling/transient/bare) against five reference presets across 12 matched rides
  --trace <NAME>   Emit per-tick CSV trace (sustained_ride, heavy_accel_110kg, descent_brake, dynamic_pack)";

const SUMMARY_HEADER: &str = "section,scenario,controller,ablation,mass_kg,delay_ms,damping_s_inv,authority_a,electrical,direction,ticks_run,completed,exit_reason,exit_tick,peak_pitch_deg,peak_rate_deg_s,peak_emitted_a,peak_applied_a,final_speed_mps,final_pitch_deg,saturated_ticks,limited_ticks,settled";
const TRACE_HEADER: &str = "controller,ablation,tick,time_ms,dt_s,accel_demand_mps2,resistance_mps2,lateral_g,emitted_current_a,applied_current_a,realized_accel_mps2,speed_mps,pitch_deg,rate_deg_s,limit_min_a,limit_max_a,exit";

fn print_summary_row(
    section: &str,
    scenario: Scenario,
    controller: &str,
    ablation: &str,
    summary: RunSummary,
) {
    let exit_reason = summary
        .first_exit_reason
        .map_or_else(String::new, |r| r.to_string());
    let exit_tick = summary
        .first_exit_tick
        .map_or_else(String::new, |t| t.to_string());
    println!(
        "{section},{},{controller},{ablation},{:.1},{},{:.1},{:.1},{},{},{},{},{exit_reason},{exit_tick},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{},{},{}",
        scenario.name,
        scenario.mass_kg,
        scenario.sensors.imu_delay_ticks.saturating_mul(2),
        scenario.damping_s_inv,
        scenario.electrical.phase_limit_a(),
        scenario.electrical.label(),
        scenario.direction.label(),
        summary.ticks_run,
        summary.completed(),
        summary.peak_pitch_deg,
        summary.peak_rate_deg_s,
        summary.peak_emitted_a,
        summary.peak_applied_a,
        summary.final_speed_mps,
        summary.final_pitch_deg,
        summary.saturated_ticks,
        summary.actuator_limited_ticks,
        summary.settled,
    );
}

pub(crate) fn sustained_ride_scenario(delay_ticks: usize, damping_s_inv: f64) -> Scenario {
    Scenario::reference_base(
        "sustained_ride",
        delay_ticks,
        damping_s_inv,
        StimulusProfile::SustainedRideWithPulse {
            pulse_start: 150,
            pulse_end: 300,
            pulse_resistance_mps2: 1.5,
            demand_start: 450,
            demand_end: 1050,
            demand_mps2: 0.9,
            lateral_g: 0.25,
        },
    )
}

fn run_presets_table() {
    for &delay_ticks in &[1_usize, 2, 4] {
        for &damping in &[0.0_f64, 1.5, 4.0] {
            let scenario = sustained_ride_scenario(delay_ticks, damping);
            for preset in TrailPreset::ALL {
                for ablation in Ablation::ALL {
                    let mut ctrl = TrailBaselineAdapter::new(preset, ablation, scenario.mass_kg);
                    let summary = run_isolated(scenario, &mut ctrl, |_| {});
                    print_summary_row("presets", scenario, preset.name(), ablation.name(), summary);
                }
            }
            for (name, transient) in [("keel_ride", false), ("keel_transient", true)] {
                let mut ctrl = KeelRideAdapter::new(scenario.mass_kg, transient);
                let summary = run_isolated(scenario, &mut ctrl, |_| {});
                print_summary_row("presets", scenario, name, "production", summary);
            }
            let mut rolling = KeelRollingAdapter::new(scenario.mass_kg);
            let summary = run_isolated(scenario, &mut rolling, |_| {});
            print_summary_row("presets", scenario, "keel_rolling", "runtime", summary);
        }
    }
}

fn run_sensitivity_table() {
    for &delay_ticks in &[1_usize, 2, 4] {
        for &damping in &[0.0_f64, 1.5, 4.0] {
            for &limit_a in &[35.0_f64, 45.0, 60.0] {
                for scenario in [
                    Scenario::heavy_acceleration(delay_ticks, damping, limit_a),
                    Scenario::descent_braking(delay_ticks, damping, limit_a),
                ] {
                    for ablation in [Ablation::NoOptional, Ablation::Full] {
                        let mut ctrl = TrailBaselineAdapter::new(
                            TrailPreset::Trail,
                            ablation,
                            scenario.mass_kg,
                        );
                        let summary = run_isolated(scenario, &mut ctrl, |_| {});
                        print_summary_row(
                            "sensitivity",
                            scenario,
                            TrailPreset::Trail.name(),
                            ablation.name(),
                            summary,
                        );
                    }
                    let mut keel = KeelRideAdapter::new(scenario.mass_kg, true);
                    let summary = run_isolated(scenario, &mut keel, |_| {});
                    print_summary_row(
                        "sensitivity",
                        scenario,
                        "keel_transient",
                        "production",
                        summary,
                    );
                }
            }
        }
    }
}

pub(crate) fn validation_scenarios() -> [Scenario; 5] {
    let base = sustained_ride_scenario(2, 1.5);
    [
        Scenario {
            name: "unequal_sensor_ages",
            sensors: SensorProfile {
                imu_delay_ticks: 1,
                encoder_delay_ticks: 4,
                current_delay_ticks: 2,
                ..SensorProfile::matched(2)
            },
            ..base
        },
        Scenario {
            name: "cadence_jitter",
            sensors: SensorProfile {
                jitter_cadence: true,
                ..SensorProfile::matched(2)
            },
            ..base
        },
        Scenario {
            name: "motor_stall_window",
            sensors: SensorProfile {
                stall_window: Some((200, 215)),
                ..SensorProfile::matched(2)
            },
            ..base
        },
        Scenario {
            name: "reverse_direction",
            direction: Direction::Reverse,
            ..base
        },
        Scenario {
            name: "dynamic_pack_limits",
            electrical: ElectricalModel::DynamicPack { limit_a: 60.0 },
            ..base
        },
    ]
}

pub(crate) fn common_clock_diagnostic_scenario() -> Scenario {
    Scenario {
        name: "common_clock_events",
        sensors: SensorProfile {
            imu_delay_ticks: 1,
            encoder_delay_ticks: 3,
            current_delay_ticks: 2,
            jitter_cadence: false,
            stall_window: None,
            // Sudden headroom drop -> protection entry -> stale measurement -> clean recovery.
            headroom_drop_window: Some((220, 260, 14.0)),
            protection_window: Some((320, 350)),
            stale_window: Some((420, 440)),
        },
        duration_ticks: 700,
        ..sustained_ride_scenario(2, 4.0)
    }
}

fn run_clock_trace() {
    let scenario = common_clock_diagnostic_scenario();
    println!("{COMMON_CLOCK_HEADER}");
    let mut trail = TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::Full, scenario.mass_kg);
    let _ = run_isolated(scenario, &mut trail, |row| {
        println!("{}", format_common_clock_row("trail_full", &row.clock));
    });
    let mut keel = KeelRideAdapter::new(scenario.mass_kg, true);
    let _ = run_isolated(scenario, &mut keel, |row| {
        println!("{}", format_common_clock_row("keel_transient", &row.clock));
    });
}

fn run_validation_table() {
    for scenario in validation_scenarios() {
        for preset in [TrailPreset::Balanced, TrailPreset::Trail] {
            for ablation in [Ablation::NoOptional, Ablation::Full] {
                let mut ctrl = TrailBaselineAdapter::new(preset, ablation, scenario.mass_kg);
                let summary = run_isolated(scenario, &mut ctrl, |_| {});
                print_summary_row(
                    "validation",
                    scenario,
                    preset.name(),
                    ablation.name(),
                    summary,
                );
            }
        }
        for (name, transient) in [("keel_ride", false), ("keel_transient", true)] {
            let mut ctrl = KeelRideAdapter::new(scenario.mass_kg, transient);
            let summary = run_isolated(scenario, &mut ctrl, |_| {});
            print_summary_row("validation", scenario, name, "production", summary);
        }
    }
}

fn emit_trace<C: RecoveryController>(
    scenario: Scenario,
    controller_name: &str,
    ablation_name: &str,
    controller: &mut C,
) {
    let _ = run_isolated(scenario, controller, |row| {
        let exit = row.exit.map_or_else(String::new, |r| r.to_string());
        println!(
            "{controller_name},{ablation_name},{},{:.3},{:.5},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{exit}",
            row.tick,
            row.time_ms,
            row.dt_s,
            row.accel_demand_mps2,
            row.resistance_mps2,
            row.lateral_g,
            row.emitted_current_a,
            row.applied_current_a,
            row.realized_accel_mps2,
            row.speed_mps,
            row.pitch_deg,
            row.rate_deg_s,
            row.limit_min_a,
            row.limit_max_a,
        );
    });
}

fn run_trace(name: &str) -> Result<(), String> {
    let scenario = match name {
        "sustained_ride" => sustained_ride_scenario(2, 1.5),
        "heavy_accel_110kg" => Scenario::heavy_acceleration(2, 0.0, 60.0),
        "descent_brake" => Scenario::descent_braking(2, 0.0, 60.0),
        "dynamic_pack" => Scenario {
            name: "dynamic_pack_limits",
            electrical: ElectricalModel::DynamicPack { limit_a: 60.0 },
            ..sustained_ride_scenario(2, 1.5)
        },
        other => {
            return Err(format!("unknown trace scenario `{other}`\n{HELP}"));
        }
    };
    println!("{TRACE_HEADER}");
    let mut no_opt =
        TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::NoOptional, scenario.mass_kg);
    emit_trace(scenario, "trail", "no_optional", &mut no_opt);
    let mut full = TrailBaselineAdapter::new(TrailPreset::Trail, Ablation::Full, scenario.mass_kg);
    emit_trace(scenario, "trail", "full", &mut full);
    let mut keel = KeelRideAdapter::new(scenario.mass_kg, true);
    emit_trace(scenario, "keel_transient", "production", &mut keel);
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        None | Some("--summary") => {
            println!("{SUMMARY_HEADER}");
            run_presets_table();
            run_sensitivity_table();
            run_validation_table();
            ExitCode::SUCCESS
        }
        Some("--presets") => {
            println!("{SUMMARY_HEADER}");
            run_presets_table();
            ExitCode::SUCCESS
        }
        Some("--sensitivity") => {
            println!("{SUMMARY_HEADER}");
            run_sensitivity_table();
            ExitCode::SUCCESS
        }
        Some("--validation") => {
            println!("{SUMMARY_HEADER}");
            run_validation_table();
            ExitCode::SUCCESS
        }
        Some("--clock") => {
            run_clock_trace();
            ExitCode::SUCCESS
        }
        Some("--downhill") => {
            run_downhill_table();
            ExitCode::SUCCESS
        }
        Some("--downhill-eval") => {
            run_downhill_eval_table();
            ExitCode::SUCCESS
        }
        Some("--brake") => {
            run_brake_release_table();
            ExitCode::SUCCESS
        }
        Some("--carve") => {
            run_carve_table();
            ExitCode::SUCCESS
        }
        Some("--mismatch") => {
            run_mismatch_table();
            ExitCode::SUCCESS
        }
        Some("--loads") => {
            run_loads_table();
            ExitCode::SUCCESS
        }
        Some("--matched-rides") => {
            run_matched_rides_table();
            ExitCode::SUCCESS
        }
        Some("--trace") => {
            let Some(name) = args.get(1) else {
                eprintln!("--trace requires a scenario name\n{HELP}");
                return ExitCode::FAILURE;
            };
            if let Err(err) = run_trace(name) {
                eprintln!("{err}");
                return ExitCode::FAILURE;
            }
            ExitCode::SUCCESS
        }
        Some("-h" | "--help") => {
            println!("{HELP}");
            ExitCode::SUCCESS
        }
        Some(other) => {
            eprintln!("unknown argument `{other}`\n{HELP}");
            ExitCode::FAILURE
        }
    }
}
