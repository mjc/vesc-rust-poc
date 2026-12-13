use super::*;
use crate::Loads;
#[test]
fn equilibrium_balances_weight_motor_reaction_and_power() {
    for direction in [-1., 1.] {
        for mass in [55., 85., 115.] {
            let case = Case {
                direction,
                mass,
                ..Case::default()
            };
            for grade in [-0.05_f64, 0., 0.05] {
                let model = Model {
                    grade: grade.atan() * direction,
                    ..case.model()
                };
                let trim = Trim::solve(case, Mode::Predictive, model).unwrap();
                let s = State {
                    speed: direction * CRUISE,
                    rider: trim.lean,
                    deck: trim.pitch,
                    ..State::default()
                };
                let loads = Loads {
                    motor: KT * trim.iq,
                    ankle: trim.ankle,
                    force: 0.,
                };
                let r = model.evaluate(s, loads).unwrap();
                assert!(r.axle.abs() + r.rider.abs() + r.deck.abs() < 1e-9);
                let climbing_power = mass * 9.81 * model.grade.sin() * s.speed;
                assert!((model.power(s, loads) - climbing_power).abs() < 1e-8);
                assert!(
                    (trim.iq * KT - mass * 9.81 * model.radius * model.grade.sin()).abs() < 1e-10
                );
            }
        }
    }
}

#[test]
fn a_grade_requiring_more_than_the_phase_limit_has_no_trim() {
    let case = Case::default();
    let model = Model {
        grade: 0.6,
        ..case.model()
    };
    assert!(Trim::solve(case, Mode::Predictive, model).is_none());
}

#[test]
fn no_hidden_startup_when_the_grade_is_already_established() {
    for mode in [Mode::Predictive, Mode::Coupled] {
        check_established(mode);
    }
}

fn check_established(mode: Mode) {
    for direction in [1., -1.] {
        for mass in [55., 85., 115.] {
            let c = Case {
                direction,
                mass,
                rider_rate_gain: 0.05,
                ..Case::default()
            };
            for grade in [-0.05_f64, 0.05] {
                let m = Model {
                    grade: grade.atan() * direction,
                    ..c.model()
                };
                let trim = Trim::solve(c, mode, m).unwrap();
                let run = Run::simulate::<40>(
                    c,
                    m,
                    crate::riders::Profile::Reduced,
                    Approach::Established,
                    trim,
                );
                assert!(run.rows.len() > 600);
                for row in &run.rows[..600] {
                    assert!((row.current - trim.iq).abs() < 1e-6);
                    assert!((row.state.deck - trim.pitch).abs() < 1e-7);
                    assert!((row.state.speed - direction * CRUISE).abs() < 1e-7);
                }
            }
        }
    }
}

#[test]
fn matched_grade_requests_share_the_coast_history_and_report_signed_response() {
    for mode in [Mode::Predictive, Mode::Coupled] {
        check_response(mode);
    }
}

fn check_response(mode: Mode) {
    use crate::{Maneuver, riders::Profile};
    let case = Case {
        maneuver: Maneuver::Coast,
        rider_rate_gain: 0.1,
        ..Case::default()
    };
    let model = Model {
        grade: 0.05_f64.atan(),
        ..case.model()
    };
    let trim = Trim::solve(case, mode, model).unwrap();
    for approach in [Approach::Entry, Approach::Established] {
        let simulate = |case| Run::simulate::<10>(case, model, Profile::Reduced, approach, trim);
        let coast = simulate(case);
        assert_eq!(coast.exit, None);
        for (maneuver, sign) in [(Maneuver::Accelerate, 1.), (Maneuver::Brake, -1.)] {
            let active = Case { maneuver, ..case };
            let run = simulate(active);
            assert_eq!(run.exit, None);
            for (a, b) in run
                .rows
                .iter()
                .zip(&coast.rows)
                .take((LEAD + crate::START) as usize)
            {
                assert_eq!(a.request.to_bits(), b.request.to_bits());
                assert_eq!(a.ankle.to_bits(), b.ankle.to_bits());
            }
            let csv = run.metrics(active, trim, &coast);
            let fields: Vec<_> = csv.split(',').collect();
            assert_eq!(fields.len(), 9);
            let metric = |index: usize| fields[index].parse::<f64>().unwrap();
            assert!(sign * metric(6) > 0., "{csv}");
            assert!(metric(7) > 0. && metric(8) > 0., "{csv}");
        }
    }
}
