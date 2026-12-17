use super::*;
use keel_sim::{
    AppliedLoads, GRAVITY, GradeAngle, GradeProfile, Plant, TerrainProfile,
    units::{Angle, Force, Torque},
};

fn plant_with_grade(case: Case, radians: f64) -> Plant {
    let grade_angle = GradeAngle::try_new(Angle::from_radians(radians)).unwrap();
    case.plant()
        .with_terrain(TerrainProfile::from_grade(GradeProfile::constant(
            grade_angle,
        )))
}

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
                let plant = plant_with_grade(case, grade.atan() * direction);
                let grade_angle = plant.terrain().grade().nominal_grade();
                let trim = Trim::solve(case, Mode::Predictive, plant).unwrap();
                let s = trim.state(case);
                let loads = AppliedLoads::try_new(
                    Torque::from_newton_meters(KT * trim.iq),
                    Torque::from_newton_meters(trim.ankle),
                    Force::ZERO,
                )
                .unwrap();
                let r = plant.evaluate(s, loads).unwrap();
                assert!(
                    r.axle().abs().as_meters_per_second_squared()
                        + r.rider().abs().as_radians_per_second_squared()
                        + r.deck().abs().as_radians_per_second_squared()
                        < 1e-9
                );
                let climbing_power = mass
                    * GRAVITY.as_meters_per_second_squared()
                    * grade_angle.sin()
                    * s.speed().as_meters_per_second();
                assert!((plant.power(s, loads).as_watts() - climbing_power).abs() < 1e-8);
                assert!(
                    (trim.iq * KT
                        - mass
                            * GRAVITY.as_meters_per_second_squared()
                            * plant.board().radius().as_meters()
                            * grade_angle.sin())
                    .abs()
                        < 1e-10
                );
            }
        }
    }
}

#[test]
fn a_grade_requiring_more_than_the_phase_limit_has_no_trim() {
    let case = Case::default();
    let plant = plant_with_grade(case, 0.6);
    assert!(Trim::solve(case, Mode::Predictive, plant).is_none());
}

#[test]
fn no_hidden_startup_when_the_grade_is_already_established() {
    for mode in [Mode::Predictive, Mode::Coupled] {
        check_established(mode);
    }
}

fn check_established(mode: Mode<'_>) {
    for direction in [1., -1.] {
        for mass in [55., 85., 115.] {
            let c = Case {
                direction,
                mass,
                rider_rate_gain: 0.05,
                ..Case::default()
            };
            for grade in [-0.05_f64, 0.05] {
                let plant = plant_with_grade(c, grade.atan() * direction);
                let trim = Trim::solve(c, mode, plant).unwrap();
                let run = Run::simulate::<40>(
                    c,
                    plant,
                    crate::riders::Profile::Reduced,
                    Approach::Established,
                    trim,
                );
                assert!(run.rows.len() > 600);
                for row in &run.rows[..600] {
                    assert!((row.current - trim.iq).abs() < 1e-6);
                    assert!((row.state.deck().as_radians() - trim.pitch).abs() < 1e-7);
                    assert!(
                        (row.state.speed().as_meters_per_second() - direction * CRUISE).abs()
                            < 1e-7
                    );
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

fn check_response(mode: Mode<'_>) {
    use crate::{Maneuver, riders::Profile};
    let case = Case {
        maneuver: Maneuver::Coast,
        rider_rate_gain: 0.1,
        ..Case::default()
    };
    let plant = plant_with_grade(case, 0.05_f64.atan());
    let trim = Trim::solve(case, mode, plant).unwrap();
    for approach in [Approach::Entry, Approach::Established] {
        let simulate = |case| Run::simulate::<10>(case, plant, Profile::Reduced, approach, trim);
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
