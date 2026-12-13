use super::*;

fn shaped(height: f64) -> Model {
    Model {
        feature: Some(Feature {
            center: 0.,
            length: 4.,
            height,
        }),
        ..Model::default()
    }
}

#[test]
fn a_crest_unloads_the_tire_and_a_dip_loads_it_at_the_same_speed() {
    for height in [-0.03, 0.03, 0.1] {
        for speed in [-7., 0., 7.] {
            let model = shaped(height);
            let s = State {
                speed,
                ..State::default()
            };
            let r = model.evaluate(s, Loads::default()).unwrap();
            let normal = G - height * (core::f64::consts::PI / 2.).powi(2) * speed * speed;
            assert!((r.normal - model.mass * normal).abs() < 1e-9);
            assert!((model.observe(s, Loads::default()).unwrap().up - normal).abs() < 1e-9);
            assert_eq!(r.exit(s, 0.8), (normal <= 0.).then_some(Exit::Lift));
        }
    }
}

#[test]
fn curved_track_obeys_power_balance_with_nonzero_lean() {
    let loads = Loads {
        motor: 5.,
        ankle: -6.,
        force: 8.,
    };
    for height in [-0.025, 0.025] {
        for grade in [-0.04, 0., 0.04] {
            let m = Model {
                grade,
                ..shaped(height)
            };
            for speed in [-7., -3., 3., 7.] {
                for rider in [-0.08, 0., 0.08] {
                    for index in -24..=24 {
                        let s = State {
                            x: f64::from(index) / 10.,
                            speed,
                            deck: 0.02,
                            deck_rate: 0.35,
                            rider,
                            rider_rate: -0.45,
                        };
                        let rate = m.derivative(s, loads).unwrap();
                        let dt = 1e-6;
                        let observed = (m.energy(s.offset(rate, dt))
                            - m.energy(s.offset(rate, -dt)))
                            / (2. * dt);
                        assert!(
                            (observed - m.power(s, loads)).abs() < 2e-5,
                            "{s:?} {height} {grade} {observed}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn a_spatial_feature_does_no_net_work_without_dissipation() {
    let m = Model {
        damping: 0.,
        ..shaped(0.02)
    };
    let mut s = State {
        x: -2.1,
        speed: 7.,
        ..State::default()
    };
    let start = m.energy(s);
    let mut minimum = f64::INFINITY;
    for _ in 0..640 {
        let r = m.evaluate(s, Loads::default()).unwrap();
        assert!(r.exit(s, 0.8).is_none());
        minimum = minimum.min(r.normal);
        s = m.step(s, Loads::default(), 0.001).unwrap();
        assert!((m.energy(s) - start).abs() < 2e-5);
    }
    assert!(s.x > 2. && minimum < 0.85 * m.mass * G);
}

#[test]
fn reject_a_path_that_cannot_be_parameterized_by_arc_length() {
    for height in [f64::NAN, f64::INFINITY, 1.1] {
        let model = shaped(height);
        assert!(
            model
                .step(State::default(), Loads::default(), 0.002)
                .is_none()
        );
    }
    for length in [0., -1., f64::INFINITY] {
        let model = Model {
            feature: Some(Feature {
                center: 2.,
                length,
                height: 0.02,
            }),
            ..Model::default()
        };
        assert!(model.evaluate(State::default(), Loads::default()).is_none());
    }
}

#[test]
fn curved_path_accelerometer_rotates_world_acceleration_into_deck_axes() {
    let m = shaped(-0.03);
    let s = State {
        x: 0.35,
        speed: 5.,
        deck: 0.09,
        rider: 0.03,
        ..State::default()
    };
    let l = Loads {
        motor: 8.,
        ..Loads::default()
    };
    let obs = m.observe(s, l).unwrap();
    let delta = 1e-6;
    let derivative = m.derivative(s, l).unwrap();
    let velocity = |offset| {
        let point = s.offset(derivative, offset);
        let slope = m.path(point.x).angle;
        (point.speed * slope.cos(), point.speed * slope.sin())
    };
    let (x1, y1) = velocity(-delta);
    let (x2, y2) = velocity(delta);
    let ax = (x2 - x1) / (2. * delta);
    let ay = (y2 - y1) / (2. * delta) + G;
    assert!((obs.forward - (ax * s.deck.cos() - ay * s.deck.sin())).abs() < 1e-7);
    assert!((obs.up - (ax * s.deck.sin() + ay * s.deck.cos())).abs() < 1e-7);
}

#[test]
fn reject_curvature_too_sharp_for_a_rolling_wheel() {
    let m = Model {
        feature: Some(Feature {
            center: 0.,
            length: 0.25,
            height: 0.02,
        }),
        ..Model::default()
    };
    assert!(m.evaluate(State::default(), Loads::default()).is_none());
}

#[test]
fn transition_starts_flat_and_reaches_the_full_slope_smoothly() {
    for end in [-7., 7.] {
        for grade in [-0.05, 0.05] {
            let m = Model {
                grade,
                grade_entry: Some(end),
                ..Model::default()
            };
            for (progress, expected) in [(-1., 0.), (0., 0.), (1., grade), (2., grade)] {
                let path = m.path(end * progress);
                assert!((path.angle - expected).abs() < 1e-12);
                assert!(path.curvature.abs() < 1e-12);
            }
            for tick in 0..=100 {
                let x = end * f64::from(tick) * 0.01;
                let dx = 1e-5;
                let before = m.path(x - dx);
                let after = m.path(x + dx);
                let here = m.path(x);
                assert!(
                    ((after.elevation - before.elevation) / (2. * dx) - here.angle.sin()).abs()
                        < 1e-8
                );
                assert!(((after.angle - before.angle) / (2. * dx) - here.curvature).abs() < 1e-7);
            }
            let s = State {
                x: 0.4 * end,
                speed: end,
                rider: 0.04,
                rider_rate: 0.15,
                ..State::default()
            };
            let l = Loads {
                motor: 4.,
                ankle: 2.,
                force: 0.,
            };
            let rate = m.derivative(s, l).unwrap();
            let dt = 1e-6;
            let power = (m.energy(s.offset(rate, dt)) - m.energy(s.offset(rate, -dt))) / (2. * dt);
            assert!((power - m.power(s, l)).abs() < 2e-5);
        }
    }
}

#[test]
fn reject_invalid_entry_lengths() {
    for end in [0., f64::NAN, f64::INFINITY] {
        let model = Model {
            grade_entry: Some(end),
            ..Model::default()
        };
        assert!(model.evaluate(State::default(), Loads::default()).is_none());
    }
}

#[test]
fn crest_transition_returns_smoothly_to_flat_and_obeys_power_balance() {
    for dir in [-1., 1.] {
        let end = dir * 7.;
        let start = dir * 20.;
        let length = 7.;
        let grade = dir * 0.05_f64.atan();
        let m = Model {
            grade,
            grade_entry: Some(end),
            grade_exit: Some((start, length)),
            ..Model::default()
        };
        for (x, expected) in [
            (0., 0.),
            (end, grade),
            (start, grade),
            (start + dir * length, 0.),
            (start + dir * 2. * length, 0.),
        ] {
            let path = m.path(x);
            assert!((path.angle - expected).abs() < 1e-12);
            assert!(path.curvature.abs() < 1e-12);
        }
        for tick in 0..=100 {
            let x = start + dir * length * f64::from(tick) * 0.01;
            let dx = 1e-5;
            let before = m.path(x - dx);
            let after = m.path(x + dx);
            let here = m.path(x);
            assert!(
                ((after.elevation - before.elevation) / (2. * dx) - here.angle.sin()).abs() < 1e-8
            );
            assert!(((after.angle - before.angle) / (2. * dx) - here.curvature).abs() < 1e-7);
        }
        let s = State {
            x: start + dir * 0.4 * length,
            speed: dir * 5.,
            rider: dir * 0.03,
            rider_rate: dir * 0.1,
            ..State::default()
        };
        let l = Loads {
            motor: dir * 4.,
            ankle: dir * 2.,
            force: 0.,
        };
        let rate = m.derivative(s, l).unwrap();
        let dt = 1e-6;
        let power = (m.energy(s.offset(rate, dt)) - m.energy(s.offset(rate, -dt))) / (2. * dt);
        assert!((power - m.power(s, l)).abs() < 2e-5);
    }
    for bad in [(0., 5.), (10., 0.), (10., -1.), (-10., 5.), (5., 5.)] {
        let model = Model {
            grade: 0.05,
            grade_entry: Some(7.),
            grade_exit: Some(bad),
            ..Model::default()
        };
        assert!(model.evaluate(State::default(), Loads::default()).is_none());
    }
}
