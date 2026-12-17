use super::*;
use keel_sim::{
    AppliedLoads, PlantState,
    units::{Angle, Force, Speed, Torque},
};

#[test]
fn recover_applied_resistance_despite_internal_and_motor_torque() {
    for mass in [55., 85., 115.] {
        let plant = Plant::new(
            BoardMechanics::default_fixture(),
            RiderMechanics::default_fixture()
                .try_with_mass(Mass::from_kilograms(mass - 15.))
                .expect("valid rider mass"),
            TerrainProfile::flat(),
        );
        let radius = plant.board().radius().as_meters();
        for ankle in [-30., 0., 30.] {
            for motor in [-20., 0., 20.] {
                for force in [-mass, 0., mass] {
                    let response = plant
                        .evaluate(
                            PlantState::at_rest(),
                            AppliedLoads::try_new(
                                Torque::from_newton_meters(motor),
                                Torque::from_newton_meters(ankle),
                                Force::from_newtons(force),
                            )
                            .unwrap(),
                        )
                        .unwrap();
                    let start = Sample {
                        tick: u32::MAX,
                        rotor: 55.,
                        gyro: 0.,
                        mean_iq: 0.,
                    };
                    let end = Sample {
                        tick: 0,
                        rotor: start.rotor
                            + DT * (response.axle().as_meters_per_second_squared() / radius
                                - response.deck().as_radians_per_second_squared()),
                        gyro: DT * response.deck().as_radians_per_second_squared(),
                        mean_iq: motor / KT,
                    };
                    let [_, estimated] = residual(plant, start, end).unwrap();
                    assert!(
                        (estimated + force).abs() < 1e-8,
                        "{mass} {ankle} {motor} {force}: {estimated}"
                    );
                }
            }
        }
    }
}

#[test]
fn never_differentiate_across_a_gap_or_bad_sample() {
    let s = Sample {
        tick: 9,
        rotor: 50.,
        gyro: 0.,
        mean_iq: 0.,
    };
    for bad in [
        s,
        Sample { tick: 11, ..s },
        Sample {
            tick: 10,
            gyro: f64::NAN,
            ..s
        },
        Sample {
            tick: 10,
            mean_iq: f64::INFINITY,
            ..s
        },
    ] {
        assert!(residual(Plant::default_fixture(), s, bad).is_none());
    }
}

fn row(tick: u32) -> Row {
    Row {
        tick,
        state: PlantState::at_rest(),
        request: 55.,
        current: 0.,
        ankle: 0.,
        force: 0.,
        accel: 0.,
        contact: None,
    }
}

#[test]
fn delayed_readings_use_delivered_current_and_never_see_future_motion() {
    let plant = Plant::default_fixture();
    let radius = plant.board().radius().as_meters();
    let mut rows: Vec<_> = (0..=11).map(row).collect();
    rows[5].current = 1.;
    rows[6].current = -50.;
    rows[7].state = rows[7]
        .state
        .try_with_speed(Speed::from_meters_per_second(9.))
        .unwrap();
    let mut audit = Audit::new(120, Input::Clean);
    for i in 0..10 {
        let available = audit.arrive(&rows[..=i], 4, plant);
        if i < 5 {
            assert!(available.is_none());
        } else {
            assert!(available.unwrap().into_iter().all(|v| v.abs() < 1e-12));
        }
    }
    let [rigid, _] = audit.arrive(&rows[..=10], 4, plant).unwrap();
    assert!((rigid - KT / radius * (-(-DT / 0.12).exp_m1())).abs() < 1e-10);
    // Repeated history is stale. Restart the filter after a gap.
    assert!(audit.arrive(&rows[..=10], 4, plant).is_none());
    rows[6].current = 0.;
    rows[7].state = rows[7].state.try_with_speed(Speed::ZERO).unwrap();
    assert!(
        audit
            .arrive(&rows, 4, plant)
            .unwrap()
            .into_iter()
            .all(|v| v.abs() < 1e-12)
    );
}

#[test]
fn work_uses_relative_joint_and_motor_angles() {
    let mut a = row(1);
    a.ankle = 4.;
    a.current = -2. / KT;
    let mut b = row(2);
    b.state = b
        .state
        .try_with_deck(Angle::from_radians(0.04))
        .unwrap()
        .try_with_rider(Angle::from_radians(0.01))
        .unwrap();
    let mut w = Window::default();
    w.observe(a, b, [0.; 2]);
    assert!((w.ankle_j + 0.12).abs() < 1e-12);
    assert!((w.motor_deck_j - 0.08).abs() < 1e-12);
}

#[test]
fn lean_is_not_identifiable_as_external_resistance() {
    let plant = Plant::default_fixture();
    let radius = plant.board().radius().as_meters();
    let state = PlantState::at_rest()
        .try_with_rider(Angle::from_radians(0.02))
        .unwrap();
    let a = plant.evaluate(state, AppliedLoads::zero()).unwrap();
    let from = Sample {
        tick: 0,
        rotor: 0.,
        gyro: 0.,
        mean_iq: 0.,
    };
    let to = Sample {
        tick: 1,
        rotor: DT
            * (a.axle().as_meters_per_second_squared() / radius
                - a.deck().as_radians_per_second_squared()),
        gyro: DT * a.deck().as_radians_per_second_squared(),
        mean_iq: 0.,
    };
    let [_, load] = residual(plant, from, to).unwrap();
    assert!(load > 10. && load < 15.);
}

#[test]
fn matched_filters_have_the_specified_step_response() {
    let plant = Plant::default_fixture();
    let radius = plant.board().radius().as_meters();
    let rows: Vec<_> = (0..100)
        .map(|tick| Row {
            current: 1.,
            ..row(tick)
        })
        .collect();
    for ms in [10, 30, 120] {
        let mut audit = Audit::new(ms, Input::Clean);
        for i in 3..100 {
            let [rigid, _] = audit.arrive(&rows[..=i], 2, plant).unwrap();
            let elapsed = f64::from(rows[i - 2].tick) * DT;
            let expected = KT / radius * (1. - (-elapsed * 1000. / f64::from(ms)).exp());
            assert!((rigid - expected).abs() < 1e-10);
        }
    }
}

#[test]
fn repeatable_perturbations_are_bounded_and_keep_measurements_paired() {
    let radius = BoardMechanics::default_fixture().radius().as_meters();
    let mut gyro = Vec::new();
    for t in 1..1000 {
        let a = Input::Noisy.sample(row(t), 0.);
        let b = Input::Noisy.sample(row(t), 0.);
        assert_eq!(a.gyro.to_bits(), b.gyro.to_bits());
        assert!(a.gyro.abs() <= 0.5_f64.to_radians());
        assert!(a.rotor.abs() * radius <= 0.01);
        assert!(a.mean_iq.abs() <= 0.5);
        gyro.push(a.gyro);
    }
    assert!(gyro.iter().any(|v| *v > 0.008));
    assert!(gyro.iter().any(|v| *v < -0.008));
}

#[test]
fn real_release_trace_and_truncated_trials_keep_separate_windows() {
    let case = Case {
        mass: 115.,
        rider_rate_gain: 0.05,
        maneuver: crate::Maneuver::Accelerate,
        ..Case::default()
    };
    let plant = case.plant();
    let mut rows = Vec::new();
    let score = crate::run::<2, 10>(case, Mode::Keel, |row| rows.push(row));
    assert!(score.is_completed());
    let audit = || Audit::new(30, Input::Clean);
    let [active, release] = audit().windows(case, 2, plant, &rows);
    assert_eq!(active.samples, 350);
    assert_eq!(release.samples, 500);
    assert!(release.squared_error[1] < release.squared_error[0]);
    assert!(release.ankle_j > 0. && release.motor_deck_j < 0.);
    let [partial, missing] = audit().windows(case, 2, plant, &rows[..130]);
    assert_eq!(partial.samples, 29);
    assert_eq!(missing.samples, 0);
}
