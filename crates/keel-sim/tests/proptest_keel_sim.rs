//! Property-based tests for `keel-sim` physics and terrain models.

use keel_sim::units::{
    Angle, AngularVelocity, Distance, Force, Mass, MomentOfInertia, RotationalDamping,
    RotationalStiffness, Seconds, Speed, Torque,
};
use keel_sim::{
    AppliedLoads, BoardMechanics, ContactMode, ContactState, FrictionLimit, GRAVITY, GradeAngle,
    GradeEntry, GradeExit, GradeProfile, PhysicsError, Plant, PlantState, RiderMechanics,
    StateError, SurfaceFeature, TerrainError, TerrainProfile, TimeStep, TrackSample,
};
use proptest::prelude::*;

fn arb_board() -> impl Strategy<Value = BoardMechanics> {
    (
        5.0_f64..=25.0,
        0.08_f64..=0.25,
        0.02_f64..=0.15,
        0.1_f64..=1.5,
    )
        .prop_map(|(mass, radius, wheel_inertia, deck_inertia)| {
            BoardMechanics::try_new(
                Mass::from_kilograms(mass),
                Distance::from_meters(radius),
                MomentOfInertia::from_kilogram_meters_squared(wheel_inertia),
                MomentOfInertia::from_kilogram_meters_squared(deck_inertia),
            )
            .expect("valid board")
        })
}

fn arb_rider(damping: impl Strategy<Value = f64>) -> impl Strategy<Value = RiderMechanics> {
    (
        40.0_f64..=110.0,
        0.6_f64..=1.4,
        3.0_f64..=16.0,
        0.0_f64..=200.0,
        damping,
    )
        .prop_map(|(mass, height, inertia, stiffness, damp)| {
            RiderMechanics::try_new(
                Mass::from_kilograms(mass),
                Distance::from_meters(height),
                MomentOfInertia::from_kilogram_meters_squared(inertia),
                RotationalStiffness::from_newton_meters_per_radian(stiffness),
                RotationalDamping::from_newton_meter_seconds_per_radian(damp),
            )
            .expect("valid rider")
        })
}

fn arb_state() -> impl Strategy<Value = PlantState> {
    (
        -15.0_f64..=15.0,
        -8.0_f64..=8.0,
        -0.25_f64..=0.25,
        -2.5_f64..=2.5,
        -0.25_f64..=0.25,
        -2.5_f64..=2.5,
    )
        .prop_map(|(pos, speed, deck, deck_rate, rider, rider_rate)| {
            PlantState::try_new(
                Distance::from_meters(pos),
                Speed::from_meters_per_second(speed),
                Angle::from_radians(deck),
                AngularVelocity::from_radians_per_second(deck_rate),
                Angle::from_radians(rider),
                AngularVelocity::from_radians_per_second(rider_rate),
            )
            .expect("valid state")
        })
}

fn arb_loads() -> impl Strategy<Value = AppliedLoads> {
    (-25.0_f64..=25.0, -25.0_f64..=25.0, -30.0_f64..=30.0).prop_map(|(motor, ankle, force)| {
        AppliedLoads::try_new(
            Torque::from_newton_meters(motor),
            Torque::from_newton_meters(ankle),
            Force::from_newtons(force),
        )
        .expect("valid loads")
    })
}

fn arb_gentle_terrain() -> impl Strategy<Value = TerrainProfile> {
    (
        prop_oneof![
            Just(GradeProfile::flat()),
            (-0.20_f64..=0.20).prop_map(|rad| {
                GradeProfile::constant(
                    GradeAngle::try_new(Angle::from_radians(rad)).expect("valid grade"),
                )
            }),
            (-0.20_f64..=0.20, 3.0_f64..=10.0).prop_map(|(rad, end)| {
                GradeProfile::ramped(
                    GradeAngle::try_new(Angle::from_radians(rad)).expect("valid grade"),
                    GradeEntry::try_new(Distance::from_meters(end)).expect("valid entry"),
                )
            }),
        ],
        prop_oneof![
            Just(None),
            (-10.0_f64..=10.0, 3.0_f64..=8.0, -0.08_f64..=0.08).prop_map(|(center, len, h)| {
                Some(
                    SurfaceFeature::try_new(
                        Distance::from_meters(center),
                        Distance::from_meters(len),
                        Distance::from_meters(h),
                    )
                    .expect("valid feature"),
                )
            }),
        ],
    )
        .prop_filter_map("non-steep gentle terrain", |(grade, feature)| {
            TerrainProfile::try_new(grade, feature).ok()
        })
}

fn arb_calculus_terrain() -> impl Strategy<Value = TerrainProfile> {
    let grade = prop_oneof![
        Just(GradeProfile::flat()),
        (-0.5_f64..=0.5).prop_map(|rad| {
            GradeProfile::constant(
                GradeAngle::try_new(Angle::from_radians(rad)).expect("valid grade"),
            )
        }),
        (
            -0.5_f64..=0.5,
            prop_oneof![-12.0_f64..=-1.0, 1.0_f64..=12.0],
        )
            .prop_map(|(rad, end)| {
                GradeProfile::ramped(
                    GradeAngle::try_new(Angle::from_radians(rad)).expect("valid grade"),
                    GradeEntry::try_new(Distance::from_meters(end)).expect("valid entry"),
                )
            }),
        (
            -0.5_f64..=0.5,
            1.0_f64..=10.0,
            0.0_f64..=8.0,
            1.0_f64..=10.0,
        )
            .prop_map(|(rad, entry_end, gap, exit_len)| {
                let g = GradeAngle::try_new(Angle::from_radians(rad)).expect("valid grade");
                let entry =
                    GradeEntry::try_new(Distance::from_meters(entry_end)).expect("valid entry");
                let exit = GradeExit::try_new(
                    Distance::from_meters(entry_end + gap),
                    Distance::from_meters(exit_len),
                )
                .expect("valid exit");
                GradeProfile::ramped_with_exit(g, entry, exit).expect("valid ramped_with_exit")
            }),
        (
            -0.5_f64..=0.5,
            prop_oneof![-15.0_f64..=-1.0, 1.0_f64..=15.0],
            1.0_f64..=10.0,
        )
            .prop_map(|(rad, start, len)| {
                GradeProfile::crested(
                    GradeAngle::try_new(Angle::from_radians(rad)).expect("valid grade"),
                    GradeExit::try_new(Distance::from_meters(start), Distance::from_meters(len))
                        .expect("valid exit"),
                )
            }),
    ];

    let feature = prop_oneof![
        Just(None),
        (-20.0_f64..=20.0, 2.0_f64..=10.0, -0.20_f64..=0.20).prop_map(|(center, len, h)| {
            Some(
                SurfaceFeature::try_new(
                    Distance::from_meters(center),
                    Distance::from_meters(len),
                    Distance::from_meters(h),
                )
                .expect("valid feature"),
            )
        }),
    ];

    (grade, feature).prop_filter_map("valid combined slope", |(g, f)| {
        TerrainProfile::try_new(g, f).ok()
    })
}

fn contact_energy(plant: Plant, contact: ContactState) -> f64 {
    let state = contact.state();
    let wheel_v = contact.wheel_speed().as_meters_per_second();
    let axle_v = state.speed().as_meters_per_second();
    let wheel_ke_delta = 0.5
        * plant.board().reflected_wheel_mass().as_kilograms()
        * (wheel_v * wheel_v - axle_v * axle_v);
    let gap_pe = plant.total_mass().as_kilograms()
        * GRAVITY.as_meters_per_second_squared()
        * contact.gap().as_meters();
    plant.energy(state).as_joules() + wheel_ke_delta + gap_pe
}

fn assert_states_close(lhs: PlantState, rhs: PlantState, tol: f64) {
    assert!(
        (lhs.position().as_meters() - rhs.position().as_meters()).abs() <= tol,
        "position mismatch: {} vs {}",
        lhs.position().as_meters(),
        rhs.position().as_meters()
    );
    assert!(
        (lhs.speed().as_meters_per_second() - rhs.speed().as_meters_per_second()).abs() <= tol,
        "speed mismatch: {} vs {}",
        lhs.speed().as_meters_per_second(),
        rhs.speed().as_meters_per_second()
    );
    assert!(
        (lhs.deck().as_radians() - rhs.deck().as_radians()).abs() <= tol,
        "deck mismatch: {} vs {}",
        lhs.deck().as_radians(),
        rhs.deck().as_radians()
    );
    assert!(
        (lhs.deck_rate().as_radians_per_second() - rhs.deck_rate().as_radians_per_second()).abs()
            <= tol,
        "deck_rate mismatch: {} vs {}",
        lhs.deck_rate().as_radians_per_second(),
        rhs.deck_rate().as_radians_per_second()
    );
    assert!(
        (lhs.rider().as_radians() - rhs.rider().as_radians()).abs() <= tol,
        "rider mismatch: {} vs {}",
        lhs.rider().as_radians(),
        rhs.rider().as_radians()
    );
    assert!(
        (lhs.rider_rate().as_radians_per_second() - rhs.rider_rate().as_radians_per_second()).abs()
            <= tol,
        "rider_rate mismatch: {} vs {}",
        lhs.rider_rate().as_radians_per_second(),
        rhs.rider_rate().as_radians_per_second()
    );
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 64, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn flat_plant_and_contact_step_obey_mirror_symmetry(
        board in arb_board(),
        rider in arb_rider(0.0_f64..=15.0),
        state in arb_state(),
        loads in arb_loads(),
        dt_s in 0.0005_f64..=0.004,
        mu in 0.1_f64..=1.5,
    ) {
        let plant = Plant::new(board, rider, TerrainProfile::flat());
        let dt = TimeStep::try_new(Seconds::from_seconds(dt_s)).expect("valid dt");

        let resp_fwd = plant.evaluate(state, loads).expect("forward evaluate");
        let resp_rev = plant
            .evaluate(state.mirrored(), loads.negated())
            .expect("mirrored evaluate");
        prop_assert!(
            (resp_fwd.axle().as_meters_per_second_squared()
                + resp_rev.axle().as_meters_per_second_squared())
            .abs()
                <= 1e-11
        );
        prop_assert!(
            (resp_fwd.deck().as_radians_per_second_squared()
                + resp_rev.deck().as_radians_per_second_squared())
            .abs()
                <= 1e-11
        );
        prop_assert!(
            (resp_fwd.rider().as_radians_per_second_squared()
                + resp_rev.rider().as_radians_per_second_squared())
            .abs()
                <= 1e-11
        );
        prop_assert!(
            (resp_fwd.friction().as_newtons() + resp_rev.friction().as_newtons()).abs() <= 1e-10
        );
        prop_assert!(
            (resp_fwd.normal().as_newtons() - resp_rev.normal().as_newtons()).abs() <= 1e-10
        );

        let mut fwd = state;
        let mut rev = state.mirrored();
        for _ in 0..4 {
            fwd = plant.step(fwd, loads, dt).expect("forward step");
            rev = plant.step(rev, loads.negated(), dt).expect("mirrored step");
        }
        assert_states_close(rev, fwd.mirrored(), 1e-10);

        let limit = FrictionLimit::try_new(mu).expect("valid friction limit");
        let mut c_fwd = ContactState::try_new(plant, state, limit).expect("forward contact");
        let mut c_rev =
            ContactState::try_new(plant, state.mirrored(), limit).expect("mirrored contact");
        for _ in 0..4 {
            c_fwd = c_fwd.step(loads, dt).expect("forward contact step");
            c_rev = c_rev
                .step(loads.negated(), dt)
                .expect("mirrored contact step");
        }
        prop_assert_eq!(c_fwd.mode(), c_rev.mode());
        assert_states_close(c_rev.state(), c_fwd.state().mirrored(), 1e-9);
        prop_assert!(
            (c_fwd.wheel_speed().as_meters_per_second()
                + c_rev.wheel_speed().as_meters_per_second())
            .abs()
                <= 1e-9
        );
        prop_assert!((c_fwd.gap().as_meters() - c_rev.gap().as_meters()).abs() <= 1e-9);
    }

    #[test]
    fn rolling_steps_satisfy_work_energy_consistency(
        board in arb_board(),
        rider in arb_rider(prop_oneof![Just(0.0_f64), 0.1_f64..=12.0]),
        terrain in arb_gentle_terrain(),
        mut state in arb_state(),
        loads in arb_loads(),
    ) {
        let plant = Plant::new(board, rider, terrain);
        let dt_s = 0.0005_f64;
        let half_dt = TimeStep::try_new(Seconds::from_seconds(0.5 * dt_s)).expect("valid half dt");
        let dt = TimeStep::try_new(Seconds::from_seconds(dt_s)).expect("valid dt");

        let conservative = rider.damping().as_newton_meter_seconds_per_radian() == 0.0;
        let mut total_work = 0.0_f64;
        let e_initial = plant.energy(state).as_joules();

        for _ in 0..8 {
            let e0 = plant.energy(state).as_joules();
            let p0 = plant.power(state, loads).as_watts();
            let mid = plant.step(state, loads, half_dt).expect("rolling half-step 1");
            let p_mid = plant.power(mid, loads).as_watts();
            let next = plant.step(mid, loads, half_dt).expect("rolling half-step 2");
            let e1 = plant.energy(next).as_joules();
            let p1 = plant.power(next, loads).as_watts();
            // Simpson's rule matches RK4 order on stiff/heavily damped boards.
            let step_work = (dt_s / 6.0) * (p0 + 4.0 * p_mid + p1);
            total_work += step_work;

            prop_assert!(
                ((e1 - e0) - step_work).abs() <= 1e-4 * (1.0 + step_work.abs()),
                "step work-energy mismatch: dE={}, W={step_work}",
                e1 - e0
            );
            state = next;
        }

        let e_final = plant.energy(state).as_joules();
        prop_assert!(
            ((e_final - e_initial) - total_work).abs() <= 5e-4 * (1.0 + total_work.abs())
        );

        if conservative {
            let mut free_state = state;
            let e_start = plant.energy(free_state).as_joules();
            for _ in 0..8 {
                free_state = plant
                    .step(free_state, AppliedLoads::zero(), dt)
                    .expect("conservative step");
            }
            let e_end = plant.energy(free_state).as_joules();
            prop_assert!(
                (e_end - e_start).abs() <= 1e-5,
                "conservative energy drift: {} -> {}",
                e_start,
                e_end
            );
        }
    }

    #[test]
    fn contact_transitions_are_dissipative_and_keep_forces_bounded(
        board in arb_board(),
        rider in arb_rider(Just(0.0_f64)),
        speed in -6.0_f64..=6.0,
        deck in -0.2_f64..=0.2,
        deck_rate in -2.0_f64..=2.0,
        rider_angle in -0.2_f64..=0.2,
        rider_rate in -8.0_f64..=8.0,
        mu in 0.0_f64..=1.2,
        loads in arb_loads(),
    ) {
        let plant = Plant::new(board, rider, TerrainProfile::flat());
        let state = PlantState::try_new(
            Distance::ZERO,
            Speed::from_meters_per_second(speed),
            Angle::from_radians(deck),
            AngularVelocity::from_radians_per_second(deck_rate),
            Angle::from_radians(rider_angle),
            AngularVelocity::from_radians_per_second(rider_rate),
        )
        .expect("valid state");
        let limit = FrictionLimit::try_new(mu).expect("valid limit");
        let dt = TimeStep::try_new(Seconds::from_seconds(0.001)).expect("valid dt");

        // Zero-load, undamped contact transitions must never create unbounded energy.
        let mut free_contact = ContactState::try_new(plant, state, limit).expect("valid contact");
        let e0 = contact_energy(plant, free_contact);
        for _ in 0..12 {
            free_contact = free_contact
                .step(AppliedLoads::zero(), dt)
                .expect("free contact step");
            let resp = free_contact
                .evaluate(AppliedLoads::zero())
                .expect("free contact eval");
            let normal = resp.normal().as_newtons();
            let friction = resp.friction().as_newtons();
            prop_assert!(normal.is_finite() && normal >= 0.0);
            prop_assert!(friction.is_finite() && friction.abs() <= mu * normal + 1e-8);
            if free_contact.mode() == ContactMode::Airborne {
                prop_assert_eq!(resp.normal(), Force::ZERO);
                prop_assert_eq!(resp.friction(), Force::ZERO);
            }
            prop_assert!(free_contact.gap().as_meters().is_finite() && free_contact.gap().as_meters() >= 0.0);
            prop_assert!(free_contact.wheel_speed().is_finite());
        }
        let e_end = contact_energy(plant, free_contact);
        prop_assert!(e_end.is_finite());
        if free_contact.mode() != ContactMode::Airborne {
            let drift_tol = 1e-3 * (1.0 + e0.abs());
            prop_assert!(
                e_end <= e0 + drift_tol,
                "grounded contact created energy without input: {e0} -> {e_end} (tol={drift_tol})"
            );
        }

        // Loaded contact steps must also maintain bounded, finite contact forces.
        let mut loaded_contact = ContactState::try_new(plant, state, limit).expect("valid contact");
        for _ in 0..8 {
            loaded_contact = loaded_contact.step(loads, dt).expect("loaded contact step");
            let resp = loaded_contact.evaluate(loads).expect("loaded contact eval");
            let normal = resp.normal().as_newtons();
            let friction = resp.friction().as_newtons();
            prop_assert!(normal.is_finite() && normal >= 0.0);
            prop_assert!(friction.is_finite() && friction.abs() <= mu * normal + 1e-8);
            if loaded_contact.mode() == ContactMode::Airborne {
                prop_assert_eq!(resp.normal(), Force::ZERO);
                prop_assert_eq!(resp.friction(), Force::ZERO);
            }
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 160, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn contact_and_state_reject_invalid_inputs(
        bad in prop_oneof![Just(f64::NAN), Just(f64::INFINITY), Just(f64::NEG_INFINITY)],
        neg_mu in -10.0_f64..-1e-9,
        non_pos_dt in -1.0_f64..=0.0,
    ) {
        prop_assert_eq!(
            FrictionLimit::try_new(bad),
            Err(StateError::InvalidFrictionLimit)
        );
        prop_assert_eq!(
            FrictionLimit::try_new(neg_mu),
            Err(StateError::InvalidFrictionLimit)
        );
        prop_assert_eq!(
            TimeStep::try_new(Seconds::from_seconds(bad)),
            Err(StateError::InvalidTimeStep)
        );
        prop_assert_eq!(
            TimeStep::try_new(Seconds::from_seconds(non_pos_dt)),
            Err(StateError::InvalidTimeStep)
        );
        prop_assert!(PlantState::at_rest().try_with_position(Distance::from_meters(bad)).is_err());
        prop_assert!(PlantState::at_rest().try_with_speed(Speed::from_meters_per_second(bad)).is_err());
        prop_assert!(AppliedLoads::zero().try_with_motor(Torque::from_newton_meters(bad)).is_err());

        // Curvature cusp at the wheel contact offset is rejected by ContactState::try_new.
        let cusp_bump = SurfaceFeature::try_new(
            Distance::ZERO,
            Distance::from_meters(1.0),
            Distance::from_meters(0.22),
        )
        .expect("valid bump");
        let cusp_terrain =
            TerrainProfile::try_new(GradeProfile::flat(), Some(cusp_bump)).expect("valid terrain");
        let plant = Plant::default().with_terrain(cusp_terrain);
        let limit = FrictionLimit::try_new(0.8).expect("valid limit");
        prop_assert_eq!(
            ContactState::try_new(plant, PlantState::at_rest(), limit),
            Err(PhysicsError::CurvatureCusp)
        );
    }

    #[test]
    fn terrain_derivatives_match_sin_angle_and_curvature_and_handle_non_finite(
        terrain in arb_calculus_terrain(),
        pos in -40.0_f64..=40.0,
        bad in prop_oneof![Just(f64::NAN), Just(f64::INFINITY), Just(f64::NEG_INFINITY)],
    ) {
        let h = 1e-6_f64;
        let before = terrain.sample(Distance::from_meters(pos - h));
        let after = terrain.sample(Distance::from_meters(pos + h));
        let here = terrain.sample(Distance::from_meters(pos));

        let dz_dx = (after.elevation().as_meters() - before.elevation().as_meters()) / (2.0 * h);
        let dtheta_dx = (after.angle().as_radians() - before.angle().as_radians()) / (2.0 * h);

        prop_assert!(
            (dz_dx - here.angle().as_radians().sin()).abs() < 1e-7,
            "dz/dx mismatch at {pos}: {dz_dx} vs {}",
            here.angle().as_radians().sin()
        );
        prop_assert!(
            (dtheta_dx - here.curvature().as_per_meter()).abs() < 1e-5,
            "curvature mismatch at {pos}: {dtheta_dx} vs {}",
            here.curvature().as_per_meter()
        );

        let bad_sample = terrain.sample(Distance::from_meters(bad));
        prop_assert_eq!(bad_sample, TrackSample::FLAT);
        prop_assert_eq!(terrain.grade().sample(Distance::from_meters(bad)), TrackSample::FLAT);
    }

    #[test]
    fn terrain_constructors_reject_invalid_angles_and_steep_combinations(
        bad_angle in prop_oneof![
            Just(core::f64::consts::FRAC_PI_2),
            Just(-core::f64::consts::FRAC_PI_2),
            Just(f64::NAN),
            Just(f64::INFINITY),
        ],
        bad_len in -5.0_f64..=0.0,
    ) {
        prop_assert_eq!(
            GradeAngle::try_new(Angle::from_radians(bad_angle)),
            Err(TerrainError::InvalidGradeAngle)
        );
        prop_assert_eq!(
            GradeEntry::try_new(Distance::ZERO),
            Err(TerrainError::InvalidEntryDistance)
        );
        prop_assert_eq!(
            GradeExit::try_new(Distance::from_meters(5.0), Distance::from_meters(bad_len)),
            Err(TerrainError::InvalidExitLength)
        );
        prop_assert_eq!(
            SurfaceFeature::try_new(
                Distance::ZERO,
                Distance::from_meters(bad_len),
                Distance::from_meters(0.05),
            ),
            Err(TerrainError::InvalidFeatureLength)
        );
        let steep = SurfaceFeature::try_new(
            Distance::ZERO,
            Distance::from_meters(2.0),
            Distance::from_meters(0.6),
        )
        .expect("individually valid steep feature");
        prop_assert_eq!(
            TerrainProfile::try_new(GradeProfile::flat(), Some(steep)),
            Err(TerrainError::PathTooSteep)
        );
    }
}
