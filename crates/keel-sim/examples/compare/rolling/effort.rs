//! Phase-separated mechanical estimates from matched rolling simulations.
use super::{Controller, DT, Finish, Oracle, POUND, Plant, Road, Row, Trial, run};

// Ticks align with the rider goal below. Windows are half-open.
const PHASES: [(&str, u32, u32); 7] = [
    ("accel-entry", 350, 750),
    ("accel-hold", 750, 1850),
    ("accel-release", 1850, 2350),
    ("brake-entry", 3500, 3900),
    ("brake-hold", 3900, 5000),
    ("brake-release", 5000, 5500),
    ("recovery", 5500, 5700),
];

struct Metrics {
    rms_ankle: f64,
    holding_moment: f64,
    feedback_rms: f64,
    torque_rate_rms: f64,
    shift_m: f64,
    correction_rms: Option<f64>,
    work_j: f64,
}

fn window(rows: &[Row], start: u32, end: u32) -> Option<&[Row]> {
    let index = start.checked_sub(rows.first()?.tick)? as usize;
    let len = end.checked_sub(start)? as usize;
    let slice = rows.get(index..index + len)?;
    (slice.len() >= 2
        && slice
            .iter()
            .zip(start..end)
            .all(|(row, tick)| row.tick == tick))
    .then_some(slice)
}

fn phase(
    rows: &[Row],
    plant: Plant,
    (start, end): (u32, u32),
    paired: Option<&[Row]>,
) -> Option<Metrics> {
    let selected = window(rows, start, end)?;
    let n = f64::from(end - start);
    let rms = |sample: fn(&Row) -> f64| {
        (selected.iter().map(|r| sample(r).powi(2)).sum::<f64>() / n).sqrt()
    };
    let holding_moment = selected.iter().map(|r| r.holding).sum::<f64>() / n;
    let torque_rate_rms = (selected
        .windows(2)
        .map(|w| ((w[1].ankle - w[0].ankle) / DT).powi(2))
        .sum::<f64>()
        / (n - 1.))
        .sqrt();
    let shift_m = plant.rider().height().as_meters()
        * selected
            .iter()
            .map(|r| r.state.rider().sin().abs())
            .fold(0., f64::max);
    let work_j = selected
        .iter()
        .map(|r| {
            r.ankle * (r.state.rider_rate() - r.state.deck_rate()).as_radians_per_second() * DT
        })
        .sum();
    // This difference includes changes in the desired holding moment. Do
    // not add it to the feedback term, which is referenced to the rider goal.
    let correction_rms = paired.and_then(|r| window(r, start, end)).map(|reference| {
        (selected
            .iter()
            .zip(reference)
            .map(|(a, b)| (a.ankle - b.ankle).powi(2))
            .sum::<f64>()
            / n)
            .sqrt()
    });
    Some(Metrics {
        rms_ankle: rms(|r| r.ankle),
        holding_moment,
        feedback_rms: rms(|r| r.ankle - r.holding),
        torque_rate_rms,
        shift_m,
        correction_rms,
        work_j,
    })
}

struct Trace {
    rows: Vec<Row>,
    outcome: Result<Finish, String>,
}

impl Trace {
    fn run(controller: &mut Controller, trial: Trial, sign: f64, road: Road) -> Self {
        let mut rows = Vec::new();
        let outcome = run(trial, controller, sign, road, |row| rows.push(row));
        Self { rows, outcome }
    }

    // Compare mean achieved acceleration only during the sustained ramps.
    fn error_pct(&self, sign: f64, braking: bool) -> Option<f64> {
        let (_, start, end) = PHASES[if braking { 4 } else { 1 }];
        let rows = window(&self.rows, start, end + 1)?;
        let dv = (rows.last()?.state.speed() - rows.first()?.state.speed()).as_meters_per_second();
        let accel = sign * dv / (f64::from(end - start) * DT);
        Some(100. * (accel - if braking { -1. } else { 1. }).abs())
    }
}

fn comparison(
    total: f64,
    feedback: f64,
    other: &Metrics,
    matched: bool,
    hold: bool,
) -> &'static str {
    if !matched {
        "unmatched"
    } else if total > other.rms_ankle * 1.05 {
        "effort_regression"
    } else if !hold {
        "within_bound"
    } else if feedback <= other.feedback_rms * 0.90 {
        "target_met"
    } else {
        "target_missed"
    }
}

pub(super) fn effort_report(binary: Option<&str>) {
    println!(
        "policy,controller,direction,road,phase,status,rms_ankle_nm,signed_holding_nm,feedback_rms_nm,torque_rate_rms_nm_s,peak_shift_m,paired_extra_rms_nm,work_j,response_error_pct,within_5pct,keel_vs_controller"
    );
    for trial in [Trial::Ride, Trial::Axle] {
        for sign in [-1., 1.] {
            let plant = Road::Flat.plant_for(sign, 177. * POUND);
            let reference = if binary.is_some() {
                "RefloatRolling"
            } else {
                "RefloatLevel"
            };
            let traces = ["Keel", reference, "TrailFeel", "Integral"].map(|name| {
                let [flat, rise] = [Road::Flat, Road::Rise].map(|road| {
                    let mut ctrl = match name {
                        "Keel" => Controller::Keel,
                        "Integral" => Controller::Integral,
                        "TrailFeel" => {
                            Controller::TrailFeel(super::TrailFeel::new(super::TrailPreset::Trail))
                        }
                        _ => match binary {
                            Some(path) => Controller::Refloat(Oracle::new(path, false)),
                            None => Controller::RefloatLevel(super::super::Refloat::new()),
                        },
                    };
                    let trace = Trace::run(&mut ctrl, trial, sign, road);
                    if let Controller::Refloat(c) = ctrl {
                        c.finish();
                    }
                    trace
                });
                (name, flat, rise)
            });
            for road in [Road::Flat, Road::Rise] {
                for (label, start, end) in PHASES {
                    let mut baseline = None;
                    for (name, flat, rise) in &traces {
                        let (trace, reference) = if road == Road::Flat {
                            (flat, None)
                        } else {
                            (rise, Some(flat.rows.as_slice()))
                        };
                        let status = match &trace.outcome {
                            Ok(Finish::HeelLift) => "heel_lift",
                            Ok(Finish::Cruise) => "cruise",
                            Ok(Finish::ContactAt(_)) => "contact",
                            Err(reason) => reason.split_whitespace().next().unwrap_or("exit"),
                        };
                        let error = trace.error_pct(sign, start >= 3500);
                        let matched =
                            trace.outcome.is_ok() && error.is_some_and(within_five_percent);
                        let fmt =
                            |v: Option<f64>| v.map_or_else(String::new, |n| format!("{n:.8}"));
                        let key = format!("{trial:?},{name},{sign},{road:?},{label},{status}");
                        let Some(m) = phase(&trace.rows, plant, (start, end), reference) else {
                            println!("{key},,,,,,,,,false,incomplete");
                            continue;
                        };
                        let guard = if *name == "Keel" {
                            baseline = Some((m.rms_ankle, m.feedback_rms, matched));
                            "baseline"
                        } else if *name == "TrailFeel" {
                            "reference_only"
                        } else if let Some((total, feedback, ok)) = baseline {
                            comparison(total, feedback, &m, ok && matched, label.ends_with("hold"))
                        } else {
                            "incomplete"
                        };
                        println!(
                            "{key},{:.8},{:.8},{:.8},{:.8},{:.8},{},{:.8},{},{matched},{guard}",
                            m.rms_ankle,
                            m.holding_moment,
                            m.feedback_rms,
                            m.torque_rate_rms,
                            m.shift_m,
                            fmt(m.correction_rms),
                            m.work_j,
                            fmt(error)
                        );
                    }
                }
            }
        }
    }
}
fn within_five_percent(error: f64) -> bool {
    error.is_finite() && error <= 5.0
}

#[cfg(test)]
mod tests {
    use super::super::{Angle, Pads, PlantState};
    use super::*;

    fn row(tick: u32, ankle: f64, rider: f64, rate: f64) -> Row {
        let state = PlantState::at_rest()
            .try_with_rider(Angle::from_radians(rider))
            .unwrap()
            .try_with_rider_rate(keel_sim::units::AngularVelocity::from_radians_per_second(
                rate,
            ))
            .unwrap();
        Row {
            tick,
            state,
            request: 0.,
            iq: 0.,
            vertical: 0.,
            pads: Pads::Both,
            atr: 0.,
            torque_tilt: 0.,
            ankle,
            holding: ankle,
            integral: 0.,
            #[cfg(test)]
            margin: 1.,
            #[cfg(test)]
            duty: 0.,
            #[cfg(test)]
            pushback_deg: 0.,
        }
    }

    #[test]
    fn static_hold_has_sustained_torque_without_angular_work() {
        let rows: Vec<_> = (0..500).map(|tick| row(tick, 12., 0.2, 0.)).collect();
        let m = phase(&rows, Plant::default_fixture(), (0, 500), None).unwrap();
        assert!((m.rms_ankle - 12.).abs() < 1e-12);
        assert!((m.holding_moment - 12.).abs() < 1e-12);
        assert!(m.work_j.abs() < 1e-12);
    }

    #[test]
    fn paired_trace_measures_known_corrective_torque_without_double_counting() {
        let baseline: Vec<_> = (0..500).map(|tick| row(tick, 8., 0., 0.)).collect();
        let mut perturbed = baseline.clone();
        for r in &mut perturbed[100..400] {
            r.ankle += 3.;
        }
        let m = phase(
            &perturbed,
            Plant::default_fixture(),
            (100, 400),
            Some(&baseline),
        )
        .unwrap();
        assert!((m.rms_ankle - 11.).abs() < 1e-12);
        assert_eq!(m.correction_rms, Some(3.));
    }

    #[test]
    fn undisturbed_maneuver_does_not_report_paired_correction() {
        let rows: Vec<_> = (0..500).map(|tick| row(tick, 5., 0., 0.)).collect();
        let m = phase(&rows, Plant::default_fixture(), (0, 500), Some(&rows)).unwrap();
        assert!((m.rms_ankle - 5.).abs() < 1e-12);
        assert_eq!(m.correction_rms, Some(0.));
    }

    #[test]
    fn torque_rate_is_zero_at_constant_rate_and_response_limit_is_inclusive() {
        let rows: Vec<_> = (0..500).map(|tick| row(tick, 5., 0., 0.)).collect();
        let m = phase(&rows, Plant::default_fixture(), (0, 500), None).unwrap();
        assert!(m.torque_rate_rms.abs() < 1e-12);
        assert!(within_five_percent(5.));
        assert!(!within_five_percent(5.000_001));
        assert!(!within_five_percent(f64::NAN));
    }
}

#[test]
fn partial_or_shifted_windows_cannot_report_a_matched_correction() {
    let mut rows = Vec::new();
    run(Trial::Ride, &mut Controller::Keel, 1., Road::Flat, |r| {
        rows.push(r);
    })
    .unwrap();
    let plant = Road::Flat.plant(1.);
    let (_, start, end) = PHASES[1];
    let baseline = phase(&rows, plant, (start, end), Some(&rows)).unwrap();
    assert_eq!(baseline.correction_rms, Some(0.));
    assert_eq!(
        comparison(baseline.rms_ankle, 0., &baseline, false, true),
        "unmatched"
    );
    assert_eq!(
        comparison(
            baseline.rms_ankle,
            baseline.feedback_rms,
            &baseline,
            true,
            true
        ),
        "target_missed"
    );
    assert_eq!(
        comparison(1.06 * baseline.rms_ankle, 0., &baseline, true, true),
        "effort_regression"
    );
    assert_eq!(
        comparison(
            baseline.rms_ankle,
            0.9 * baseline.feedback_rms,
            &baseline,
            true,
            true
        ),
        "target_met"
    );
    rows.remove(start as usize);
    assert!(phase(&rows, plant, (start, end), None).is_none());
}
