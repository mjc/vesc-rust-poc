//! Host-only handling qualification from prescribed references and independent traces.
//! Prescribed kinematics are never treated as observed steering or rider effort.

use crate::{Path, Setup, TurnDirection, simulate};

#[cfg(test)]
mod tests;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Entry,
    SteadyArc,
    EdgeReversal,
    Exit,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Travel {
    Forward,
    Reverse,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Load {
    Drive,
    Coast,
    Brake,
}

#[derive(Clone, Copy, Debug)]
struct Context {
    path: &'static str,
    surface: &'static str,
    stance: &'static str,
    tire: &'static str,
    pressure_kpa: f64,
    speed_m_s: f64,
    direction: &'static str,
    travel: Travel,
    load: Load,
}

#[derive(Clone, Copy, Debug)]
struct Sample {
    time_s: f64,
    phase: Phase,
    reference_x_m: f64,
    reference_y_m: f64,
    cue_edge: Option<f64>,
    measured_edge: Option<f64>,
    x_m: Option<f64>,
    y_m: Option<f64>,
    roll_rad: Option<f64>,
    yaw_rate_rad_s: Option<f64>,
    pitch_rad: Option<f64>,
    speed_m_s: Option<f64>,
}

#[derive(Debug)]
struct Metrics {
    initiation_delay_s: Option<f64>,
    line_rms_m: Option<f64>,
    extra_corrections: Option<usize>,
    roll_peak_rad: Option<f64>,
    yaw_peak_rad_s: Option<f64>,
    roll_peak_time_s: Option<f64>,
    yaw_peak_time_s: Option<f64>,
    pitch_peak_rad: Option<f64>,
    speed_drift_m_s: Option<f64>,
    exit_overshoot_m: Option<f64>,
}

fn peak(values: impl Iterator<Item = f64>) -> Option<f64> {
    values
        .filter(|v| v.is_finite())
        .map(f64::abs)
        .reduce(f64::max)
}

fn phase_samples(samples: &[Sample], phase: Phase) -> impl Iterator<Item = &Sample> {
    samples.iter().filter(move |s| s.phase == phase)
}

fn edge_delay(samples: &[Sample]) -> Option<f64> {
    samples
        .iter()
        .filter_map(|cue| {
            let target = cue.cue_edge?;
            if !target.is_finite() || target == 0. {
                return None;
            }
            let response = samples.iter().find(|s| {
                s.time_s >= cue.time_s
                    && s.measured_edge
                        .is_some_and(|v| v.is_finite() && v != 0. && v.signum() == target.signum())
            })?;
            Some(response.time_s - cue.time_s)
        })
        .reduce(f64::max)
}

fn corrections(samples: &[Sample]) -> Option<usize> {
    let mut count = 0;
    let mut observed = false;
    for phase in [
        Phase::Entry,
        Phase::SteadyArc,
        Phase::EdgeReversal,
        Phase::Exit,
    ] {
        let values: Vec<_> = phase_samples(samples, phase)
            .filter_map(|s| s.measured_edge)
            .collect();
        observed |= values.len() >= 3;
        // Only count changes in corrective motion inside a phase. The planned
        // edge transition between phases is excluded by construction.
        let signs: Vec<_> = values
            .windows(2)
            .filter_map(|w| {
                let delta = w[1] - w[0];
                (delta != 0.).then_some(delta.signum())
            })
            .collect();
        count += signs.windows(2).filter(|w| w[0] != w[1]).count();
    }
    observed.then_some(count)
}

fn analyze(samples: &[Sample]) -> Metrics {
    let errors = samples
        .iter()
        .filter_map(|s| Some((s.x_m? - s.reference_x_m).hypot(s.y_m? - s.reference_y_m)));
    let errors: Vec<_> = errors.collect();
    let line_rms_m = (!errors.is_empty())
        .then(|| (errors.iter().map(|e| e * e).sum::<f64>() / errors.len() as f64).sqrt());
    let speed: Vec<_> = samples.iter().filter_map(|s| s.speed_m_s).collect();
    let speed_drift_m_s = (speed.len() >= 2).then(|| speed.last().unwrap() - speed[0]);
    let exit_overshoot_m = phase_samples(samples, Phase::Exit)
        .filter_map(|s| Some((s.x_m? - s.reference_x_m).hypot(s.y_m? - s.reference_y_m)))
        .reduce(f64::max);
    Metrics {
        initiation_delay_s: edge_delay(samples),
        line_rms_m,
        extra_corrections: corrections(samples),
        roll_peak_rad: peak(samples.iter().filter_map(|s| s.roll_rad)),
        yaw_peak_rad_s: peak(samples.iter().filter_map(|s| s.yaw_rate_rad_s)),
        roll_peak_time_s: samples
            .iter()
            .filter_map(|s| s.roll_rad.map(|v| (v.abs(), s.time_s)))
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, t)| t),
        yaw_peak_time_s: samples
            .iter()
            .filter_map(|s| s.yaw_rate_rad_s.map(|v| (v.abs(), s.time_s)))
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, t)| t),
        pitch_peak_rad: peak(samples.iter().filter_map(|s| s.pitch_rad)),
        speed_drift_m_s,
        exit_overshoot_m,
    }
}

fn rows() -> Vec<String> {
    let mut rows = vec!["case,path,surface,stance,tire,pressure_kpa,speed_m_s,direction,travel,load,phase,initiation_delay_s,line_rms_m,extra_corrections,roll_peak_rad,yaw_rate_peak_rad_s,roll_peak_time_s,yaw_rate_peak_time_s,pitch_peak_rad,speed_drift_m_s,exit_overshoot_m,rider_effort".to_owned()];
    let cfg = Setup::parse(["3", "6", "70", "15", "1"]).expect("demo setup is valid");
    let phases = [
        Phase::Entry,
        Phase::SteadyArc,
        Phase::EdgeReversal,
        Phase::Exit,
    ];
    for path in [Path::Circle, Path::Carve] {
        let path_name = if matches!(path, Path::Circle) {
            "circle"
        } else {
            "s_turn"
        };
        for direction in TurnDirection::ALL {
            for travel in [Travel::Forward, Travel::Reverse] {
                for load in [Load::Drive, Load::Coast, Load::Brake] {
                    let context = Context {
                        path: path_name,
                        surface: "unknown",
                        stance: "unknown",
                        tire: "unknown",
                        pressure_kpa: f64::NAN,
                        speed_m_s: 3.,
                        direction: direction.label(),
                        travel,
                        load,
                    };
                    let trace = simulate(cfg, path, direction);
                    let last = trace.len() - 1;
                    let count = 80usize;
                    let samples: Vec<_> = (0..count)
                        .map(|i| {
                            let index = i * last / (count - 1);
                            let row = &trace[index];
                            let phase = if i < 8 {
                                Phase::Entry
                            } else if i >= count - 8 {
                                Phase::Exit
                            } else if matches!(path, Path::Carve) && (39..=43).contains(&i) {
                                Phase::EdgeReversal
                            } else {
                                Phase::SteadyArc
                            };
                            let sign = if matches!(path, Path::Carve) && i >= 39 {
                                -direction.sign()
                            } else {
                                direction.sign()
                            };
                            let edge = if matches!(path, Path::Carve) && (i == 39 || i == 40) {
                                direction.sign()
                            } else {
                                sign
                            };
                            let offset = if i % 13 == 0 { 0.02 } else { 0. };
                            let travel_sign = match travel {
                                Travel::Forward => 1.,
                                Travel::Reverse => -1.,
                            };
                            let x = travel_sign * row.x.as_meters();
                            Sample {
                                time_s: row.time.as_seconds(),
                                phase,
                                reference_x_m: x,
                                reference_y_m: row.y.as_meters(),
                                cue_edge: (i == 0 || (matches!(path, Path::Carve) && i == 39))
                                    .then_some(sign),
                                measured_edge: Some(edge),
                                x_m: Some(x),
                                y_m: Some(row.y.as_meters() + offset),
                                roll_rad: Some(0.12 * edge),
                                yaw_rate_rad_s: Some(travel_sign * row.yaw.as_radians_per_second()),
                                pitch_rad: Some(match load {
                                    Load::Drive => 0.02,
                                    Load::Brake => -0.03,
                                    Load::Coast => 0.,
                                }),
                                speed_m_s: Some(
                                    context.speed_m_s
                                        - match load {
                                            Load::Drive => -0.02,
                                            Load::Coast => 0.,
                                            Load::Brake => 0.04,
                                        } * row.time.as_seconds(),
                                ),
                            }
                        })
                        .collect();
                    let travel = match context.travel {
                        Travel::Forward => "forward",
                        Travel::Reverse => "reverse",
                    };
                    let load = match context.load {
                        Load::Drive => "drive",
                        Load::Coast => "coast",
                        Load::Brake => "brake",
                    };
                    let show = |v: Option<f64>| {
                        v.map_or_else(|| "unknown".to_owned(), |n| format!("{n:.6}"))
                    };
                    for (case, observed) in [("prescribed", false), ("synthetic-observed", true)] {
                        let evidence: Vec<_> = samples
                            .iter()
                            .copied()
                            .map(|mut s| {
                                if !observed {
                                    s.cue_edge = None;
                                    s.measured_edge = None;
                                    s.x_m = None;
                                    s.y_m = None;
                                    s.yaw_rate_rad_s = None;
                                    s.roll_rad = None;
                                    s.pitch_rad = None;
                                    s.speed_m_s = None;
                                }
                                s
                            })
                            .collect();
                        for phase in phases {
                            if matches!(path, Path::Circle) && phase == Phase::EdgeReversal {
                                continue;
                            }
                            let phase_rows: Vec<_> = evidence
                                .iter()
                                .filter(|s| s.phase == phase)
                                .copied()
                                .collect();
                            let metric = analyze(&phase_rows);
                            let correction = metric
                                .extra_corrections
                                .map_or_else(|| "unknown".to_owned(), |n| n.to_string());
                            let phase_name = match phase {
                                Phase::Entry => "entry",
                                Phase::SteadyArc => "steady_arc",
                                Phase::EdgeReversal => "edge_reversal",
                                Phase::Exit => "exit",
                            };
                            let pressure = show(
                                context
                                    .pressure_kpa
                                    .is_finite()
                                    .then_some(context.pressure_kpa),
                            );
                            rows.push(format!("{case},{},{},{},{},{pressure},{:.3},{},{travel},{load},{phase_name},{},{},{correction},{},{},{},{},{},{},{},unknown",
                                context.path, context.surface, context.stance, context.tire, context.speed_m_s, context.direction,
                                show(metric.initiation_delay_s), show(metric.line_rms_m), show(metric.roll_peak_rad), show(metric.yaw_peak_rad_s),
                                show(metric.roll_peak_time_s), show(metric.yaw_peak_time_s), show(metric.pitch_peak_rad),
                                show(metric.speed_drift_m_s), show(metric.exit_overshoot_m)));
                        }
                    }
                }
            }
        }
    }
    rows
}

pub(super) fn print_demo() {
    for row in rows() {
        println!("{row}");
    }
    eprintln!(
        "Minimum paired signals: independent rider cue with timestamp; measured x/y trajectory and planned reference; synchronized roll, yaw rate, pitch and speed; load state; phase labels. Record surface, stance, tire profile, pressure and speed. Prescribed turns cannot establish steering response or rider effort; effort needs an independent signal."
    );
}
