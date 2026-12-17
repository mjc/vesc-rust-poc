use super::*;
use crate::{Maneuver, START};
use keel_sim::{
    AppliedLoads, Plant, PlantState,
    units::{Angle, AngularVelocity, Force, Speed, Torque},
};

fn request() -> Case {
    Case {
        maneuver: Maneuver::Accelerate,
        ..Case::default()
    }
}

#[test]
fn moving_base_changes_only_the_feedback_and_open_loop_keeps_the_request() {
    let plant = Plant::default_fixture();
    let apply = |variant, body| {
        Rider::new(variant)
            .loads(request(), START, body, plant)
            .ankle()
            .as_newton_meters()
    };
    let input = apply(Profile::Original, (0., 0.));
    let leaning = (0.1, -0.05);
    let raw = apply(Profile::Original, leaning) - input;
    assert!(input > 0. && raw.abs() > 1.);
    assert!((apply(Profile::OpenLoop, leaning) - input).abs() < 1e-10);
    assert!((apply(Profile::Reduced, (0., 0.)) - input).abs() < 1e-10);
    // With a level deck, a change in internal torque requires an equal
    // opposing motor torque. Compare the rider accelerations against a
    // stationary-motor control using the full plant equations.
    let response = |torque, motor| {
        plant
            .evaluate(
                PlantState::at_rest(),
                AppliedLoads::try_new(
                    Torque::from_newton_meters(motor),
                    Torque::from_newton_meters(torque),
                    Force::ZERO,
                )
                .unwrap(),
            )
            .unwrap()
            .rider()
            .as_radians_per_second_squared()
    };
    let scaled = apply(Profile::Reduced, leaning) - input;
    assert!((response(scaled, -scaled) - response(raw, 0.)).abs() < 1e-10);
}

#[test]
fn smoothing_the_input_preserves_angular_impulse_in_both_directions() {
    for sign in [1., -1.] {
        let c = Case {
            direction: sign,
            ..request()
        };
        let plant = Plant::default_fixture();
        let trace = |profile| {
            let mut r = Rider::new(profile);
            (START..=c.release())
                .map(|k| r.loads(c, k, (0., 0.), plant).ankle().as_newton_meters())
                .collect::<Vec<_>>()
        };
        let step = trace(Profile::Original);
        let ramp = trace(Profile::Ramp);
        assert!(ramp[0].abs() < step[0].abs() / 50.);
        assert!(ramp[349].abs() < step[349].abs() / 50.);
        assert!(ramp[350].abs() < 1e-12);
        assert!((step.iter().sum::<f64>() - ramp.iter().sum::<f64>()).abs() * DT < 1e-10);
    }
}

#[test]
fn activation_has_memory_and_a_torque_bound_is_symmetric() {
    let plant = Plant::default_fixture();
    let mut lag = Rider::new(Profile::Lag);
    let mut total = 0.;
    for k in START..request().release() + 500 {
        let command = lag
            .loads(request(), k, (0., 0.), plant)
            .ankle()
            .as_newton_meters();
        if k == START {
            assert!(command > 0. && command < 1.);
        }
        if k == request().release() {
            assert!(command > 10.);
        }
        total += command * DT;
    }
    assert!((total - 0.7 * 0.35 * 3_f64.to_radians() * 70. * 9.81).abs() < 1e-8);
    for sign in [-1., 1.] {
        let mut capped = Rider::new(Profile::Capped);
        let torque = capped
            .loads(request(), START, (sign, 0.), plant)
            .ankle()
            .as_newton_meters();
        assert!((torque + sign * 70. * 9.81 * 0.05).abs() < 1e-10);
    }
}

#[test]
fn small_impulse_can_grow_even_within_the_settling_band() {
    let c = Case {
        maneuver: Maneuver::Probe,
        mass: 115.,
        rider_rate_gain: 0.05,
        ..Case::default()
    };
    let mut motion = Motion::default();
    let mut count = 0;
    let s = trial::<2, 40>(c, Mode::Keel, Profile::Reduced, |r| {
        count += 1;
        motion.record(c, r, c.end());
        if r.tick == START {
            assert!((r.force + 1.15).abs() < 1e-10);
        }
    });
    assert_eq!(count, 6250);
    assert!(s.is_completed());
    assert_eq!(s.settle_ms(), Some(0));
    assert_eq!(motion.trend(&s), "larger");
    let exit = trial::<2, 40>(c, Mode::Keel, Profile::Original, |_| {});
    assert_eq!(motion.trend(&exit), "exit");
    assert!(motion.early < 0.1 && motion.late > 2. * motion.early);
}

#[test]
fn release_delta_speed_is_relative_to_travel_not_the_sign_of_the_axle() {
    for profile in PROFILES {
        for mode in [Mode::Keel, Mode::Refloat] {
            let c = request();
            let measure = |case| {
                let mut m = Motion::default();
                let s = trial::<2, 0>(case, mode, profile, |r| m.record(case, r, case.end()));
                (s.exit(), m.at_release.map(|(v, _)| v))
            };
            let (exit, v) = measure(c);
            let (reverse_exit, reverse_v) = measure(Case {
                direction: -1.,
                ..c
            });
            assert_eq!(exit, reverse_exit);
            assert_eq!(v.map(f64::to_bits), reverse_v.map(f64::to_bits));
        }
    }
}

#[test]
fn moving_the_axle_under_the_rider_need_not_move_the_center_of_mass() {
    let plant = Plant::default_fixture();
    let mut s = PlantState::at_rest()
        .try_with_speed(Speed::from_meters_per_second(
            7. + 0.25 * plant.rider().mass().as_kilograms() / plant.total_mass().as_kilograms(),
        ))
        .unwrap()
        .try_with_rider_rate(AngularVelocity::from_radians_per_second(-0.25))
        .unwrap();
    assert!((com_speed(s, plant) - 7.).abs() < 1e-12);
    s = s
        .try_with_rider(Angle::from_radians(core::f64::consts::FRAC_PI_2))
        .unwrap();
    assert!((com_speed(s, plant) - s.speed().as_meters_per_second()).abs() < 1e-12);
}

#[test]
fn release_impulse_matches_external_contact_forces() {
    let c = request();
    let plant = c.plant();
    let mut rows = Vec::new();
    let mut motion = Motion::default();
    let score = trial::<2, 0>(c, Mode::Keel, Profile::Original, |r| {
        motion.record(c, r, c.end());
        if (c.release()..=c.release() + 500).contains(&r.tick) {
            rows.push(r);
        }
    });
    assert!(score.is_completed());
    assert_eq!(rows.len(), 501);
    let wheel_inertia = plant.board().wheel_inertia().as_kilogram_meters_squared();
    let radius = plant.board().radius().as_meters();
    let expected: f64 = rows
        .windows(2)
        .map(|w| {
            let wheel = wheel_inertia
                * (w[1].state.speed().as_meters_per_second()
                    - w[0].state.speed().as_meters_per_second())
                / radius.powi(2);
            ((w[0].current * crate::KT / radius + w[0].force) * DT - wheel).abs()
        })
        .sum();
    assert!(expected > 1.);
    assert!(
        (motion.com_impulse - expected).abs() < 1e-4,
        "{} vs {expected}",
        motion.com_impulse
    );
}

#[test]
fn scaling_every_term_holds_the_ratio_between_request_and_correction() {
    for total in [55., 85., 115.] {
        let c = Case {
            mass: total,
            ..request()
        };
        let plant = c.plant();
        let rider_mass = plant.rider().mass().as_kilograms();
        let height = plant.rider().height().as_meters();
        let radius = plant.board().radius().as_meters();
        let fixed =
            plant.rider().inertia().as_kilogram_meters_squared() + rider_mass * height.powi(2);
        let translation = plant.total_mass().as_kilograms()
            + plant.board().wheel_inertia().as_kilogram_meters_squared() / radius.powi(2);
        let ratio = 1. - (rider_mass * height).powi(2) / (translation * fixed);
        let original = |profile, body| {
            Rider::new(profile)
                .loads(c, START, body, plant)
                .ankle()
                .as_newton_meters()
        };
        for body in [(0., 0.), (0.01, -0.3), (-0.02, 0.2)] {
            let base = original(Profile::Original, body);
            let all = original(Profile::AllReduced, body);
            let matched = original(Profile::InertiaMatched, body);
            assert!((all - base * Profile::Reduced.feedback(plant)).abs() < 1e-10);
            assert!((matched - ratio * all).abs() < 1e-10);
        }
    }
}

#[test]
fn the_full_window_includes_both_edges_of_the_ramp() {
    let c = request();
    let mut m = Motion::default();
    for tick in START..=c.release() + 500 {
        let change = if tick < START + 1 {
            0.
        } else if tick < c.release() - 50 {
            1.
        } else if tick <= c.release() {
            -1.
        } else {
            2.
        };
        let row = Row {
            tick,
            state: PlantState::at_rest()
                .try_with_speed(Speed::from_meters_per_second(CRUISE + change))
                .unwrap(),
            current: 0.,
            request: 0.,
            force: 0.,
            ankle: 0.,
            accel: 0.,
            contact: None,
        };
        m.record(c, row, c.end());
    }
    assert!((m.com_impulse - 3. * c.mass).abs() < 1e-8);
    assert!((m.full_impulse - 6. * c.mass).abs() < 1e-8);
    assert!((m.transition_impulse - 5. * c.mass).abs() < 1e-8);
}
