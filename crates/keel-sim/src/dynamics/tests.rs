use super::*;
use crate::state::{ENVELOPE_ANGLE_LIMIT, EnvelopeExit, FrictionLimit, TimeStep};
use crate::terrain::{
    GradeAngle, GradeEntry, GradeExit, GradeProfile, SurfaceFeature, TerrainProfile,
};
use vescpkg_rs_units::mechanics::{
    Distance, Force, Mass, MomentOfInertia, RotationalDamping, RotationalStiffness, Seconds, Torque,
};

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-9 * (1.0 + expected.abs()),
        "{actual} != {expected}"
    );
}

fn state(
    position: f64,
    speed: f64,
    deck: f64,
    deck_rate: f64,
    rider: f64,
    rider_rate: f64,
) -> PlantState {
    PlantState::try_new(
        Distance::from_meters(position),
        Speed::from_meters_per_second(speed),
        Angle::from_radians(deck),
        AngularVelocity::from_radians_per_second(deck_rate),
        Angle::from_radians(rider),
        AngularVelocity::from_radians_per_second(rider_rate),
    )
    .unwrap()
}

fn loads(motor: f64, ankle: f64, force: f64) -> AppliedLoads {
    AppliedLoads::try_new(
        Torque::from_newton_meters(motor),
        Torque::from_newton_meters(ankle),
        Force::from_newtons(force),
    )
    .unwrap()
}

fn moving_state() -> PlantState {
    state(0.3, 3.0, -0.02, 0.31, 0.065, -0.22)
}

fn terrain_with_grade(grade_rad: f64) -> TerrainProfile {
    let angle = GradeAngle::try_new(Angle::from_radians(grade_rad)).unwrap();
    TerrainProfile::from_grade(GradeProfile::constant(angle))
}

fn terrain_with_feature(
    grade_rad: f64,
    center_m: f64,
    length_m: f64,
    height_m: f64,
) -> TerrainProfile {
    let angle = GradeAngle::try_new(Angle::from_radians(grade_rad)).unwrap();
    let feature = SurfaceFeature::try_new(
        Distance::from_meters(center_m),
        Distance::from_meters(length_m),
        Distance::from_meters(height_m),
    )
    .unwrap();
    TerrainProfile::try_new(GradeProfile::constant(angle), Some(feature)).unwrap()
}

fn plant_with_terrain(terrain: TerrainProfile) -> Plant {
    let base = Plant::default();
    Plant::new(base.board(), base.rider(), terrain)
}

fn plant_with_grade(grade_rad: f64) -> Plant {
    plant_with_terrain(terrain_with_grade(grade_rad))
}

fn shaped(height_m: f64) -> Plant {
    plant_with_terrain(terrain_with_feature(0.0, 0.0, 4.0, height_m))
}

#[test]
fn forward_wheel_torque_pitches_deck_back_and_accelerates_axle() {
    let plant = Plant::default();
    let initial = PlantState::default();
    let external = loads(5.0, 0.0, 0.0);
    let response = plant.evaluate(initial, external).unwrap();
    assert!(response.axle().as_meters_per_second_squared() > 0.0);
    assert!(response.rider().as_radians_per_second_squared() < 0.0);
    close(
        (response.deck() * plant.board().deck_inertia()).as_newton_meters(),
        -5.0,
    );
    close(
        response.normal().as_newtons(),
        (plant.total_mass() * GRAVITY).as_newtons(),
    );
    // Only the tire accelerates the center of mass on level ground.
    close(
        response.friction().as_newtons(),
        (plant.total_mass() * response.axle()).as_newtons()
            + plant.rider().lever_arm_kg_m() * response.rider().as_radians_per_second_squared(),
    );
}

#[test]
fn torque_pair_on_a_free_joint_cannot_create_net_momentum() {
    let plant = Plant::default();
    let response = plant
        .evaluate(PlantState::default(), loads(0.0, 3.0, 0.0))
        .unwrap();
    close(
        (plant.board().deck_inertia() * response.deck()).as_newton_meters(),
        -3.0,
    );
    close(
        (plant.rider().inertia() * response.rider()).as_newton_meters()
            + plant.rider().lever_arm_kg_m()
                * (response.axle().as_meters_per_second_squared()
                    + plant.rider().height().as_meters()
                        * response.rider().as_radians_per_second_squared()),
        3.0,
    );
    close(
        plant.board().wheel_inertia().as_kilogram_meters_squared()
            * response.axle().as_meters_per_second_squared()
            / plant.board().radius().as_meters(),
        (-plant.board().radius() * response.friction()).as_newton_meters(),
    );
}

#[test]
fn resting_on_level_ground_is_an_equilibrium() {
    let response = Plant::default()
        .evaluate(PlantState::default(), AppliedLoads::zero())
        .unwrap();
    for value in [
        response.axle().as_meters_per_second_squared(),
        response.deck().as_radians_per_second_squared(),
        response.rider().as_radians_per_second_squared(),
        response.friction().as_newtons(),
    ] {
        close(value, 0.0);
    }
}

#[test]
fn two_different_rider_accelerations_can_produce_the_same_board_readings() {
    let flat = Plant::default();
    let rest = PlantState::default();
    let reference = flat.observe(rest, AppliedLoads::zero()).unwrap();
    for lean in [-0.12_f64, -0.07, 0.04, 0.1] {
        let coupling_ratio = flat.rider().lever_arm_kg_m().powi(2)
            / (flat.total_mass().as_kilograms()
                * flat
                    .rider()
                    .inertia_about_axle()
                    .as_kilogram_meters_squared());
        let grade = (-coupling_ratio * lean.sin() * lean.cos())
            .atan2(1.0 - coupling_ratio * lean.sin().powi(2));
        let slope = plant_with_grade(grade);
        let tilted_state = state(0.0, 0.0, 0.0, 0.0, lean, 0.0);
        let balancing_loads = AppliedLoads::try_new(
            Torque::ZERO,
            flat.rider().stiffness() * Angle::from_radians(lean),
            Force::ZERO,
        )
        .unwrap();
        let actual = slope.observe(tilted_state, balancing_loads).unwrap();
        close(
            actual.forward().as_meters_per_second_squared(),
            reference.forward().as_meters_per_second_squared(),
        );
        close(
            actual.up().as_meters_per_second_squared(),
            reference.up().as_meters_per_second_squared(),
        );
        close(
            actual.gyro().as_radians_per_second(),
            reference.gyro().as_radians_per_second(),
        );
        close(
            actual.rotor_rate().as_radians_per_second(),
            reference.rotor_rate().as_radians_per_second(),
        );
        let response = slope.evaluate(tilted_state, balancing_loads).unwrap();
        close(response.axle().as_meters_per_second_squared(), 0.0);
        close(response.deck().as_radians_per_second_squared(), 0.0);
        assert!(response.rider().as_radians_per_second_squared().abs() > 0.1);
    }
}

#[test]
fn rolling_contact_and_angle_boundaries_are_explicit() {
    let moving = moving_state();
    let base = Plant::default()
        .evaluate(moving, AppliedLoads::zero())
        .unwrap();
    let response = Response::try_new(
        base.axle(),
        base.deck(),
        base.rider(),
        Force::from_newtons(-50.0),
        Force::from_newtons(100.0),
    )
    .unwrap();
    assert_eq!(
        response.check_envelope(moving, FrictionLimit::try_new(0.5).unwrap()),
        Ok(())
    );
    assert_eq!(
        response.check_envelope(moving, FrictionLimit::try_new(0.49).unwrap()),
        Err(EnvelopeExit::Slip)
    );
    let lifted = Response::try_new(
        base.axle(),
        base.deck(),
        base.rider(),
        Force::from_newtons(-50.0),
        Force::ZERO,
    )
    .unwrap();
    assert_eq!(
        lifted.check_envelope(moving, FrictionLimit::try_new(0.5).unwrap()),
        Err(EnvelopeExit::Lift)
    );
    assert!(ENVELOPE_ANGLE_LIMIT.as_radians() < 15.01_f64.to_radians());
    for direction in [-1.0, 1.0] {
        let angle = direction * 15.01_f64.to_radians();
        for exceeded in [
            state(
                moving.position().as_meters(),
                moving.speed().as_meters_per_second(),
                angle,
                moving.deck_rate().as_radians_per_second(),
                moving.rider().as_radians(),
                moving.rider_rate().as_radians_per_second(),
            ),
            state(
                moving.position().as_meters(),
                moving.speed().as_meters_per_second(),
                moving.deck().as_radians(),
                moving.deck_rate().as_radians_per_second(),
                angle,
                moving.rider_rate().as_radians_per_second(),
            ),
        ] {
            assert_eq!(
                response.check_envelope(exceeded, FrictionLimit::try_new(0.5).unwrap()),
                Err(EnvelopeExit::Angle)
            );
        }
    }
}

#[test]
fn conservative_motion_converges_as_the_step_shrinks() {
    let base = Plant::default();
    let base_rider = base.rider();
    let undamped_rider = RiderMechanics::try_new(
        base_rider.mass(),
        base_rider.height(),
        base_rider.inertia(),
        base_rider.stiffness(),
        RotationalDamping::ZERO,
    )
    .unwrap();
    let plant = Plant::new(base.board(), undamped_rider, terrain_with_grade(0.03));
    let start = moving_state();
    let run = |steps: u32| {
        let dt = TimeStep::try_new(Seconds::from_seconds(0.3 / f64::from(steps))).unwrap();
        let mut current = start;
        for _ in 0..steps {
            current = plant.step(current, AppliedLoads::zero(), dt).unwrap();
        }
        current
    };
    let fine = run(1200);
    let err = |steps| (run(steps).deck().as_radians() - fine.deck().as_radians()).abs();
    assert!(err(30) > 10.0 * err(60));
    assert!(err(60) > 10.0 * err(120));
    close(
        plant.energy(fine).as_joules(),
        plant.energy(start).as_joules(),
    );
}

#[test]
fn loss_and_work_account_for_rotor_motion_relative_to_the_deck() {
    let plant = plant_with_grade(-0.07);
    let applied = loads(4.0, -5.0, 14.0);
    let start = moving_state();
    let observation = plant.observe(start, applied).unwrap();
    close(
        observation.rotor_rate().as_radians_per_second(),
        (start.speed() / plant.board().radius() - start.deck_rate()).as_radians_per_second(),
    );
    let relative =
        start.rider_rate().as_radians_per_second() - start.deck_rate().as_radians_per_second();
    let expected_power = applied.motor().as_newton_meters()
        * observation.rotor_rate().as_radians_per_second()
        + applied.force().as_newtons() * start.speed().as_meters_per_second()
        + applied.ankle().as_newton_meters() * relative
        - plant.rider().damping().as_newton_meter_seconds_per_radian() * relative.powi(2);
    let dt_seconds = 1e-5;
    let dt = TimeStep::try_new(Seconds::from_seconds(dt_seconds)).unwrap();
    let mid = plant.step(start, applied, dt).unwrap();
    let end = plant.step(mid, applied, dt).unwrap();
    let power_mid = plant.power(mid, applied).as_watts();
    close(plant.power(start, applied).as_watts(), expected_power);
    assert!(
        ((plant.energy(end).as_joules() - plant.energy(start).as_joules()) / (2.0 * dt_seconds)
            - power_mid)
            .abs()
            < 1e-5
    );
}

#[test]
fn invalid_step_never_advances_the_model() {
    for dt in [0.0, -0.1, f64::NAN, f64::INFINITY] {
        assert!(TimeStep::try_new(Seconds::from_seconds(dt)).is_err());
    }
}

#[test]
fn steady_climb_and_descent_need_torque_even_at_constant_speed() {
    for grade in [-0.1, 0.1] {
        let plant = plant_with_grade(grade);
        let motor = plant.total_mass().as_kilograms()
            * GRAVITY.as_meters_per_second_squared()
            * plant.board().radius().as_meters()
            * grade.sin();
        let rider = (motor
            / (plant.rider().lever_arm_kg_m() * GRAVITY.as_meters_per_second_squared()))
        .asin();
        for speed in [-6.0, 6.0] {
            for deck in [-0.035, 0.0, 0.035] {
                let sample_state = state(0.0, speed, deck, 0.0, rider, 0.0);
                let steady_loads = loads(
                    motor,
                    plant.rider().stiffness().as_newton_meters_per_radian() * (rider - deck)
                        - motor,
                    0.0,
                );
                let response = plant.evaluate(sample_state, steady_loads).unwrap();
                for value in [
                    response.axle().as_meters_per_second_squared(),
                    response.deck().as_radians_per_second_squared(),
                    response.rider().as_radians_per_second_squared(),
                ] {
                    close(value, 0.0);
                }
                close(
                    plant.power(sample_state, steady_loads).as_watts(),
                    plant.total_mass().as_kilograms()
                        * GRAVITY.as_meters_per_second_squared()
                        * speed
                        * grade.sin(),
                );
                assert!(response.friction().as_newtons().abs() > 1.0);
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
    let default_board = Plant::default().board();
    let moving = moving_state();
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
        let board = BoardMechanics::try_new(
            Mass::from_kilograms(15.0),
            Distance::from_meters(0.1325 * radius_scale),
            default_board.wheel_inertia(),
            default_board.deck_inertia(),
        )
        .unwrap();
        let rider_mech = RiderMechanics::try_new(
            Mass::from_kilograms(mass - 15.0),
            Distance::from_meters(height),
            MomentOfInertia::from_kilogram_meters_squared(rider_inertia),
            RotationalStiffness::from_newton_meters_per_radian(stiffness),
            RotationalDamping::from_newton_meter_seconds_per_radian(damping),
        )
        .unwrap();
        let plant = Plant::new(board, rider_mech, terrain_with_grade(grade));
        let sample_state = state(
            moving.position().as_meters(),
            speed,
            moving.deck().as_radians(),
            moving.deck_rate().as_radians_per_second(),
            rider,
            moving.rider_rate().as_radians_per_second(),
        );
        let sample_loads = loads(motor, -8.0, 17.0);
        check_world_balance(plant, sample_state, sample_loads);
        check_mirror(plant, sample_state, sample_loads, grade);
    }
}

fn check_world_balance(plant: Plant, sample_state: PlantState, sample_loads: AppliedLoads) {
    let response = plant.evaluate(sample_state, sample_loads).unwrap();
    let board = plant.board();
    let rider = plant.rider();
    let track_angle = plant.terrain().sample(sample_state.position()).angle();
    let (sin_grade, cos_grade) = track_angle.sin_cos();
    let height_m = rider.height().as_meters();
    let (lever_x, lever_y) = (
        height_m * sample_state.rider().sin(),
        height_m * sample_state.rider().cos(),
    );
    let axle_accel = response.axle().as_meters_per_second_squared();
    let rider_accel = response.rider().as_radians_per_second_squared();
    let rider_rate = sample_state.rider_rate().as_radians_per_second();
    let rider_mass = rider.mass().as_kilograms();
    let gravity = GRAVITY.as_meters_per_second_squared();
    let pivot_x = rider_mass
        * (axle_accel * cos_grade + lever_y * rider_accel - lever_x * rider_rate.powi(2));
    let pivot_y = rider_mass
        * (axle_accel * sin_grade - lever_x * rider_accel - lever_y * rider_rate.powi(2) + gravity);
    let joint = (sample_loads.ankle()
        + rider.stiffness() * (sample_state.deck() - sample_state.rider())
        + rider.damping() * (sample_state.deck_rate() - sample_state.rider_rate()))
    .as_newton_meters();

    close(
        (rider.inertia() * response.rider()).as_newton_meters(),
        joint - lever_y * pivot_x + lever_x * pivot_y,
    );
    close(
        (board.deck_inertia() * response.deck()).as_newton_meters(),
        -joint - sample_loads.motor().as_newton_meters(),
    );
    close(
        board.wheel_inertia().as_kilogram_meters_squared() * axle_accel
            / board.radius().as_meters(),
        sample_loads.motor().as_newton_meters()
            - (board.radius() * response.friction()).as_newton_meters(),
    );
    let board_mass = board.mass().as_kilograms();
    let tangential_total = (sample_loads.force() + response.friction()).as_newtons();
    let normal_force = response.normal().as_newtons();
    close(
        board_mass * axle_accel * cos_grade,
        tangential_total * cos_grade - normal_force * sin_grade - pivot_x,
    );
    close(
        board_mass * (axle_accel * sin_grade + gravity),
        tangential_total * sin_grade + normal_force * cos_grade - pivot_y,
    );
}

fn check_mirror(
    plant: Plant,
    sample_state: PlantState,
    sample_loads: AppliedLoads,
    grade_rad: f64,
) {
    let mirror = Plant::new(plant.board(), plant.rider(), terrain_with_grade(-grade_rad));
    let reverse = sample_state.mirrored();
    let opposite = sample_loads.negated();
    let forward = plant.evaluate(sample_state, sample_loads).unwrap();
    let mirrored = mirror.evaluate(reverse, opposite).unwrap();
    close(
        forward.axle().as_meters_per_second_squared(),
        -mirrored.axle().as_meters_per_second_squared(),
    );
    close(
        forward.rider().as_radians_per_second_squared(),
        -mirrored.rider().as_radians_per_second_squared(),
    );
    close(
        forward.deck().as_radians_per_second_squared(),
        -mirrored.deck().as_radians_per_second_squared(),
    );
    close(
        forward.normal().as_newtons(),
        mirrored.normal().as_newtons(),
    );
    close(
        forward.friction().as_newtons(),
        -mirrored.friction().as_newtons(),
    );
    close(
        plant.energy(sample_state).as_joules(),
        mirror.energy(reverse).as_joules(),
    );
    close(
        plant.power(sample_state, sample_loads).as_watts(),
        mirror.power(reverse, opposite).as_watts(),
    );
    let left = plant.observe(sample_state, sample_loads).unwrap();
    let right = mirror.observe(reverse, opposite).unwrap();
    close(
        left.forward().as_meters_per_second_squared(),
        -right.forward().as_meters_per_second_squared(),
    );
    close(
        left.up().as_meters_per_second_squared(),
        right.up().as_meters_per_second_squared(),
    );
    close(
        left.gyro().as_radians_per_second(),
        -right.gyro().as_radians_per_second(),
    );
    close(
        left.rotor_rate().as_radians_per_second(),
        -right.rotor_rate().as_radians_per_second(),
    );
    // Rotate measured specific force back to the world axes.
    let (deck_sin, deck_cos) = sample_state.deck().sin_cos();
    let (grade_sin, grade_cos) = Angle::from_radians(grade_rad).sin_cos();
    let left_forward = left.forward().as_meters_per_second_squared();
    let left_up = left.up().as_meters_per_second_squared();
    let axle_accel = forward.axle().as_meters_per_second_squared();
    close(
        left_forward * deck_cos + left_up * deck_sin,
        axle_accel * grade_cos,
    );
    close(
        -left_forward * deck_sin + left_up * deck_cos,
        axle_accel * grade_sin + GRAVITY.as_meters_per_second_squared(),
    );
}

#[test]
fn a_crest_unloads_the_tire_and_a_dip_loads_it_at_the_same_speed() {
    let gravity = GRAVITY.as_meters_per_second_squared();
    for height in [-0.03, 0.03, 0.1] {
        for speed in [-7.0, 0.0, 7.0] {
            let plant = shaped(height);
            let sample_state = state(0.0, speed, 0.0, 0.0, 0.0, 0.0);
            let response = plant.evaluate(sample_state, AppliedLoads::zero()).unwrap();
            let normal = gravity - height * (core::f64::consts::PI / 2.0).powi(2) * speed * speed;
            assert!(
                (response.normal().as_newtons() - plant.total_mass().as_kilograms() * normal).abs()
                    < 1e-9
            );
            assert!(
                (plant
                    .observe(sample_state, AppliedLoads::zero())
                    .unwrap()
                    .up()
                    .as_meters_per_second_squared()
                    - normal)
                    .abs()
                    < 1e-9
            );
            let expected = if normal <= 0.0 {
                Err(EnvelopeExit::Lift)
            } else {
                Ok(())
            };
            assert_eq!(
                response.check_envelope(sample_state, FrictionLimit::try_new(0.8).unwrap()),
                expected
            );
        }
    }
}

#[test]
fn curved_track_obeys_power_balance_with_nonzero_lean() {
    let applied = loads(5.0, -6.0, 8.0);
    for height in [-0.025, 0.025] {
        for grade in [-0.04, 0.0, 0.04] {
            let plant = plant_with_terrain(terrain_with_feature(grade, 0.0, 4.0, height));
            for speed in [-7.0, -3.0, 3.0, 7.0] {
                for rider in [-0.08, 0.0, 0.08] {
                    for index in -24..=24 {
                        let sample_state =
                            state(f64::from(index) / 10.0, speed, 0.02, 0.35, rider, -0.45);
                        let rate = plant.derivative(sample_state, applied).unwrap();
                        let dt = 1e-6;
                        let forward = sample_state
                            .advance_by(rate, Seconds::from_seconds(dt))
                            .unwrap();
                        let backward = sample_state
                            .advance_by(rate, Seconds::from_seconds(-dt))
                            .unwrap();
                        let observed = (plant.energy(forward).as_joules()
                            - plant.energy(backward).as_joules())
                            / (2.0 * dt);
                        let expected = plant.power(sample_state, applied).as_watts();
                        assert!(
                            (observed - expected).abs() < 2e-5,
                            "{sample_state:?} {height} {grade} {observed}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn a_spatial_feature_does_no_net_work_without_dissipation() {
    let base = shaped(0.02);
    let base_rider = base.rider();
    let undamped_rider = RiderMechanics::try_new(
        base_rider.mass(),
        base_rider.height(),
        base_rider.inertia(),
        base_rider.stiffness(),
        RotationalDamping::ZERO,
    )
    .unwrap();
    let plant = Plant::new(base.board(), undamped_rider, base.terrain());
    let mut current = state(-2.1, 7.0, 0.0, 0.0, 0.0, 0.0);
    let start_energy = plant.energy(current).as_joules();
    let dt = TimeStep::try_new(Seconds::from_seconds(0.001)).unwrap();
    let friction_limit = FrictionLimit::try_new(0.8).unwrap();
    let mut minimum_normal = f64::INFINITY;
    for _ in 0..640 {
        let response = plant.evaluate(current, AppliedLoads::zero()).unwrap();
        assert!(response.check_envelope(current, friction_limit).is_ok());
        minimum_normal = minimum_normal.min(response.normal().as_newtons());
        current = plant.step(current, AppliedLoads::zero(), dt).unwrap();
        assert!((plant.energy(current).as_joules() - start_energy).abs() < 2e-5);
    }
    assert!(
        current.position().as_meters() > 2.0
            && minimum_normal < 0.85 * (plant.total_mass() * GRAVITY).as_newtons()
    );
}

#[test]
fn curved_path_accelerometer_rotates_world_acceleration_into_deck_axes() {
    let plant = shaped(-0.03);
    let sample_state = state(0.35, 5.0, 0.09, 0.0, 0.03, 0.0);
    let applied = loads(8.0, 0.0, 0.0);
    let observation = plant.observe(sample_state, applied).unwrap();
    let delta = 1e-6;
    let derivative = plant.derivative(sample_state, applied).unwrap();
    let velocity = |offset| {
        let point = sample_state
            .advance_by(derivative, Seconds::from_seconds(offset))
            .unwrap();
        let slope = plant.terrain().sample(point.position()).angle();
        let speed = point.speed().as_meters_per_second();
        (speed * slope.cos(), speed * slope.sin())
    };
    let (x1, y1) = velocity(-delta);
    let (x2, y2) = velocity(delta);
    let ax = (x2 - x1) / (2.0 * delta);
    let ay = (y2 - y1) / (2.0 * delta) + GRAVITY.as_meters_per_second_squared();
    let (deck_sin, deck_cos) = sample_state.deck().sin_cos();
    assert!(
        (observation.forward().as_meters_per_second_squared() - (ax * deck_cos - ay * deck_sin))
            .abs()
            < 1e-7
    );
    assert!(
        (observation.up().as_meters_per_second_squared() - (ax * deck_sin + ay * deck_cos)).abs()
            < 1e-7
    );
}

#[test]
fn reject_curvature_too_sharp_for_a_rolling_wheel() {
    let plant = plant_with_terrain(terrain_with_feature(0.0, 0.0, 0.25, 0.02));
    assert_eq!(
        plant
            .evaluate(PlantState::default(), AppliedLoads::zero())
            .unwrap_err(),
        PhysicsError::CurvatureCusp
    );
}

#[test]
fn entry_ramp_obeys_power_balance() {
    for end in [-7.0, 7.0] {
        for grade in [-0.05, 0.05] {
            let entry = GradeEntry::try_new(Distance::from_meters(end)).unwrap();
            let angle = GradeAngle::try_new(Angle::from_radians(grade)).unwrap();
            let terrain = TerrainProfile::from_grade(GradeProfile::ramped(angle, entry));
            let plant = plant_with_terrain(terrain);
            let sample_state = state(0.4 * end, end, 0.0, 0.0, 0.04, 0.15);
            let applied = loads(4.0, 2.0, 0.0);
            let rate = plant.derivative(sample_state, applied).unwrap();
            let dt = 1e-6;
            let forward = sample_state
                .advance_by(rate, Seconds::from_seconds(dt))
                .unwrap();
            let backward = sample_state
                .advance_by(rate, Seconds::from_seconds(-dt))
                .unwrap();
            let power = (plant.energy(forward).as_joules() - plant.energy(backward).as_joules())
                / (2.0 * dt);
            assert!((power - plant.power(sample_state, applied).as_watts()).abs() < 2e-5);
        }
    }
}

#[test]
fn crest_transition_obeys_power_balance() {
    for dir in [-1.0, 1.0] {
        let end = dir * 7.0;
        let start = dir * 20.0;
        let length = 7.0;
        let grade = dir * 0.05_f64.atan();
        let entry = GradeEntry::try_new(Distance::from_meters(end)).unwrap();
        let exit = GradeExit::try_new(Distance::from_meters(start), Distance::from_meters(length))
            .unwrap();
        let angle = GradeAngle::try_new(Angle::from_radians(grade)).unwrap();
        let terrain =
            TerrainProfile::from_grade(GradeProfile::ramped_with_exit(angle, entry, exit).unwrap());
        let plant = plant_with_terrain(terrain);
        let sample_state = state(
            start + dir * 0.4 * length,
            dir * 5.0,
            0.0,
            0.0,
            dir * 0.03,
            dir * 0.1,
        );
        let applied = loads(dir * 4.0, dir * 2.0, 0.0);
        let rate = plant.derivative(sample_state, applied).unwrap();
        let dt = 1e-6;
        let forward = sample_state
            .advance_by(rate, Seconds::from_seconds(dt))
            .unwrap();
        let backward = sample_state
            .advance_by(rate, Seconds::from_seconds(-dt))
            .unwrap();
        let power =
            (plant.energy(forward).as_joules() - plant.energy(backward).as_joules()) / (2.0 * dt);
        assert!((power - plant.power(sample_state, applied).as_watts()).abs() < 2e-5);
    }
}

#[test]
fn physics_error_formats_clear_messages() {
    let cusp = PhysicsError::CurvatureCusp.to_string();
    let singular = PhysicsError::SingularMassMatrix.to_string();
    let non_finite = PhysicsError::NonFiniteOutput.to_string();
    assert!(!cusp.is_empty(), "empty CurvatureCusp display");
    assert!(!singular.is_empty(), "empty SingularMassMatrix display");
    assert!(!non_finite.is_empty(), "empty NonFiniteOutput display");
    assert_ne!(cusp, singular);
    assert_ne!(singular, non_finite);
}
