use super::*;

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-9 * (1.0 + expected.abs()),
        "{actual} != {expected}"
    );
}

#[test]
fn forward_wheel_torque_pitches_deck_back_and_accelerates_axle() {
    let model = Model::default();
    let initial = State::default();
    let external = Loads {
        motor: 5.0,
        ..Loads::default()
    };
    let response = model.evaluate(initial, external).unwrap();
    assert!(response.axle > 0.0);
    assert!(response.rider < 0.0);
    close(response.deck * model.deck_inertia, -5.0);
    close(response.normal, model.mass * G);
    // Only the tire accelerates the center of mass on level ground.
    close(
        response.friction,
        model.mass * response.axle + model.rider_mass * model.height * response.rider,
    );
}

#[test]
fn torque_pair_on_a_free_joint_cannot_create_net_momentum() {
    let model = Model::default();
    let r = model
        .evaluate(
            State::default(),
            Loads {
                ankle: 3.0,
                ..Loads::default()
            },
        )
        .unwrap();
    close(model.deck_inertia * r.deck, -3.0);
    close(
        model.rider_inertia * r.rider
            + model.height * model.rider_mass * (r.axle + model.height * r.rider),
        3.0,
    );
    close(
        model.wheel_inertia * r.axle / model.radius,
        -model.radius * r.friction,
    );
}

#[test]
fn resting_on_level_ground_is_an_equilibrium() {
    let r = Model::default()
        .evaluate(State::default(), Loads::default())
        .unwrap();
    for value in [r.axle, r.deck, r.rider, r.friction] {
        close(value, 0.0);
    }
}

const MOVING: State = State {
    x: 0.3,
    speed: 3.0,
    deck: -0.02,
    deck_rate: 0.31,
    rider: 0.065,
    rider_rate: -0.22,
};

#[test]
fn two_different_rider_accelerations_can_produce_the_same_board_readings() {
    let flat = Model::default();
    let rest = State::default();
    let reference = flat.observe(rest, Loads::default()).unwrap();
    for lean in [-0.12_f64, -0.07, 0.04, 0.1] {
        let h = (flat.rider_mass * flat.height).powi(2)
            / (flat.mass * (flat.rider_inertia + flat.rider_mass * flat.height.powi(2)));
        let grade = (-h * lean.sin() * lean.cos()).atan2(1.0 - h * lean.sin().powi(2));
        let slope = Model { grade, ..flat };
        let state = State {
            rider: lean,
            ..rest
        };
        let loads = Loads {
            ankle: flat.stiffness * lean,
            ..Loads::default()
        };
        let actual = slope.observe(state, loads).unwrap();
        close(actual.forward, reference.forward);
        close(actual.up, reference.up);
        close(actual.gyro, reference.gyro);
        close(actual.rotor_rate, reference.rotor_rate);
        let r = slope.evaluate(state, loads).unwrap();
        close(r.axle, 0.0);
        close(r.deck, 0.0);
        assert!(r.rider.abs() > 0.1);
    }
}

#[test]
fn rolling_contact_and_angle_boundaries_are_explicit() {
    let r = Response {
        friction: -50.0,
        normal: 100.0,
        ..Model::default().evaluate(MOVING, Loads::default()).unwrap()
    };
    assert_eq!(r.exit(MOVING, 0.5), None);
    assert_eq!(r.exit(MOVING, 0.49), Some(Exit::Slip));
    assert_eq!(
        Response { normal: 0.0, ..r }.exit(MOVING, 0.5),
        Some(Exit::Lift)
    );
    for direction in [-1.0, 1.0] {
        let angle = direction * 15.01_f64.to_radians();
        for state in [
            State {
                deck: angle,
                ..MOVING
            },
            State {
                rider: angle,
                ..MOVING
            },
        ] {
            assert_eq!(r.exit(state, 0.5), Some(Exit::Angle));
        }
    }
}

#[test]
fn conservative_motion_converges_as_the_step_shrinks() {
    let model = Model {
        grade: 0.03,
        damping: 0.0,
        ..Model::default()
    };
    let run = |steps: u32| {
        let mut s = MOVING;
        for _ in 0..steps {
            s = model
                .step(s, Loads::default(), 0.3 / f64::from(steps))
                .unwrap();
        }
        s
    };
    let fine = run(1200);
    let err = |n| (run(n).deck - fine.deck).abs();
    assert!(err(30) > 10.0 * err(60));
    assert!(err(60) > 10.0 * err(120));
    close(model.energy(fine), model.energy(MOVING));
}

#[test]
fn loss_and_work_account_for_rotor_motion_relative_to_the_deck() {
    let m = Model {
        grade: -0.07,
        ..Model::default()
    };
    let loads = Loads {
        motor: 4.0,
        ankle: -5.0,
        force: 14.0,
    };
    let start = MOVING;
    let obs = m.observe(start, loads).unwrap();
    close(obs.rotor_rate, start.speed / m.radius - start.deck_rate);
    let relative = start.rider_rate - start.deck_rate;
    let power = loads.motor * obs.rotor_rate + loads.force * start.speed + loads.ankle * relative
        - m.damping * relative.powi(2);
    let dt = 1e-5;
    let mid = m.step(start, loads, dt).unwrap();
    let end = m.step(mid, loads, dt).unwrap();
    let power_mid = m.power(mid, loads);
    close(m.power(start, loads), power);
    assert!(((m.energy(end) - m.energy(start)) / (2.0 * dt) - power_mid).abs() < 1e-5);
}

#[test]
fn invalid_step_never_advances_the_model() {
    for dt in [0.0, -0.1, f64::NAN, f64::INFINITY] {
        assert!(
            Model::default()
                .step(MOVING, Loads::default(), dt)
                .is_none()
        );
    }
}

#[test]
fn steady_climb_and_descent_need_torque_even_at_constant_speed() {
    for grade in [-0.1, 0.1] {
        let m = Model {
            grade,
            ..Model::default()
        };
        let motor = m.mass * G * m.radius * grade.sin();
        let rider = (motor / (m.rider_mass * G * m.height)).asin();
        for speed in [-6.0, 6.0] {
            for deck in [-0.035, 0.0, 0.035] {
                let s = State {
                    speed,
                    deck,
                    rider,
                    ..State::default()
                };
                let loads = Loads {
                    motor,
                    ankle: m.stiffness * (rider - deck) - motor,
                    force: 0.0,
                };
                let r = m.evaluate(s, loads).unwrap();
                for v in [r.axle, r.deck, r.rider] {
                    close(v, 0.0);
                }
                close(m.power(s, loads), m.mass * G * speed * grade.sin());
                assert!(r.friction.abs() > 1.0);
            }
        }
    }
}

#[test]
fn world_force_and_moment_balance_across_parameter_grid() {
    // Independent Newton-Euler residuals in world axes. Recover the pivot
    // force from the rider's acceleration instead of solving a mass matrix.
    let grid = [
        [55.0, 85.0, 115.0],
        [0.8, 1.0, 1.2],
        [5.6, 8.0, 10.4],
        [0.0, 4.2, 7.8],
        [-0.15, 0.0, 0.15],
        [-0.21, 0.0, 0.21],
        [-7.0, 0.0, 7.0],
        [-22.0, 0.0, 22.0],
        [0.97, 1.0, 1.03],
        [84.0, 120.0, 156.0],
    ];
    // One base-three digit per axis. Each index reproduces one case.
    for mut index in 0..3_usize.pow(10) {
        let [
            mass,
            height,
            rider_inertia,
            damping,
            grade,
            rider,
            speed,
            motor,
            radius_scale,
            stiffness,
        ] = grid.map(|axis| {
            let value = axis[index % 3];
            index /= 3;
            value
        });
        let model = Model {
            mass,
            rider_mass: mass - 15.0,
            height,
            rider_inertia,
            damping,
            grade,
            radius: 0.1325 * radius_scale,
            stiffness,
            ..Model::default()
        };
        let state = State {
            speed,
            rider,
            ..MOVING
        };
        let loads = Loads {
            motor,
            ankle: -8.0,
            force: 17.0,
        };
        check_world_balance(model, state, loads);
        check_mirror(model, state, loads);
    }
}

fn check_world_balance(m: Model, s: State, loads: Loads) {
    let r = m.evaluate(s, loads).unwrap();
    let (sin, cos) = m.grade.sin_cos();
    let (sx, sy) = (m.height * s.rider.sin(), m.height * s.rider.cos());
    let pivot_x = m.rider_mass * (r.axle * cos + sy * r.rider - sx * s.rider_rate.powi(2));
    let pivot_y = m.rider_mass * (r.axle * sin - sx * r.rider - sy * s.rider_rate.powi(2) + G);
    let joint =
        loads.ankle + m.stiffness * (s.deck - s.rider) + m.damping * (s.deck_rate - s.rider_rate);
    close(
        m.rider_inertia * r.rider,
        joint - sy * pivot_x + sx * pivot_y,
    );
    close(m.deck_inertia * r.deck, -joint - loads.motor);
    close(
        m.wheel_inertia * r.axle / m.radius,
        loads.motor - m.radius * r.friction,
    );
    let board = m.mass - m.rider_mass;
    close(
        board * r.axle * cos,
        (loads.force + r.friction) * cos - r.normal * sin - pivot_x,
    );
    close(
        board * (r.axle * sin + G),
        (loads.force + r.friction) * sin + r.normal * cos - pivot_y,
    );
}

fn check_mirror(model: Model, state: State, loads: Loads) {
    let mirror = Model {
        grade: -model.grade,
        ..model
    };
    let reverse = State {
        x: -state.x,
        speed: -state.speed,
        deck: -state.deck,
        deck_rate: -state.deck_rate,
        rider: -state.rider,
        rider_rate: -state.rider_rate,
    };
    let opposite = Loads {
        force: -loads.force,
        ankle: -loads.ankle,
        motor: -loads.motor,
    };
    let a = model.evaluate(state, loads).unwrap();
    let b = mirror.evaluate(reverse, opposite).unwrap();
    close(a.axle, -b.axle);
    close(a.rider, -b.rider);
    close(a.deck, -b.deck);
    close(a.normal, b.normal);
    close(a.friction, -b.friction);
    close(model.energy(state), mirror.energy(reverse));
    close(model.power(state, loads), mirror.power(reverse, opposite));
    let left = model.observe(state, loads).unwrap();
    let right = mirror.observe(reverse, opposite).unwrap();
    close(left.forward, -right.forward);
    close(left.up, right.up);
    close(left.gyro, -right.gyro);
    close(left.rotor_rate, -right.rotor_rate);
    // Rotate measured specific force back to the world axes.
    close(
        left.forward * state.deck.cos() + left.up * state.deck.sin(),
        a.axle * model.grade.cos(),
    );
    close(
        -left.forward * state.deck.sin() + left.up * state.deck.cos(),
        a.axle * model.grade.sin() + G,
    );
}
