use super::*;
use std::f64::consts::TAU;

#[test]
fn a_held_pitch_recovers_fixed_stiffness_after_a_soft_start() {
    for angle in [-0.02, 0.02] {
        let mut memory = Filter::default();
        for tick in 0..2500 {
            let torque = memory.torque(Law::Lagged, angle, 0.);
            let expected = (512. - 392. * (-f64::from(tick) * DT / 0.5).exp()) * angle;
            assert!((torque - expected).abs() < 1e-10);
        }
    }
}

#[test]
fn inertial_torque_opposes_a_change_in_rate_then_vanishes() {
    let mut memory = Filter::default();
    let rate = 0.3;
    for tick in 0..500 {
        let torque = memory.torque(Law::Inertia, 0., rate);
        let expected = (27.2 + 0.25 / 0.02 * (-f64::from(tick) * DT / 0.02).exp()) * rate;
        assert!((torque - expected).abs() < 1e-10);
    }
}

// A prescribed deck motion isolates the sign of the commanded reaction
// work, before transport delay, saturation or any motion of the wheel.
fn work(law: Law, period: i32) -> f64 {
    let mut filter = Filter::default();
    let omega = TAU / (f64::from(period) * DT);
    let mut joules = 0.;
    for tick in -5000..period {
        let (sin, cos) = (omega * f64::from(tick) * DT).sin_cos();
        let rate = 0.01 * omega * cos;
        let torque = filter.torque(law, 0.01 * sin, rate);
        if tick >= 0 {
            joules -= torque * rate * DT;
        }
    }
    joules
}

#[test]
fn delayed_stiffness_drives_slow_rocking_even_though_it_damps_fast_motion() {
    assert!(work(Law::Lagged, 1000) > 0.);
    assert!(work(Law::Lagged, 250) < 0.);
    for period in [100, 250, 500, 1000, 2000] {
        assert!(work(Law::Inertia, period) < 0.);
    }
}

fn sample(tick: u32) -> Row {
    Row {
        tick,
        state: keel_sim::PlantState::at_rest(),
        request: 0.,
        current: 0.,
        ankle: 0.,
        force: 0.,
        accel: 0.,
        contact: None,
    }
}

#[test]
fn release_compares_against_the_same_coast_and_keeps_both_impulse_signs() {
    use keel_sim::units::Speed;
    let case = Case {
        maneuver: Maneuver::Accelerate,
        ..Case::default()
    };
    let coast: Vec<_> = (0..TICKS)
        .map(|t| {
            let mut row = sample(t);
            row.state = row
                .state
                .try_with_speed(Speed::from_meters_per_second(f64::from(t) * DT))
                .unwrap();
            row.accel = 1.;
            row.ankle = 7.;
            row
        })
        .collect();
    let mut actual = coast.clone();
    for row in &mut actual {
        if (START..case.release()).contains(&row.tick) {
            row.ankle += 3.;
        }
        if row.tick == case.release() {
            row.state = row
                .state
                .try_with_speed(Speed::from_meters_per_second(
                    row.state.speed().as_meters_per_second() + 0.5,
                ))
                .unwrap();
        }
        if (case.release()..case.release() + 500).contains(&row.tick) {
            row.accel += if row.tick % 2 == 0 { 1. } else { -1. };
        }
    }
    let m = paired(case.plant(), &actual, &coast, case.release()).unwrap();
    assert!((m.delta_speed - 0.5).abs() < 1e-10);
    assert!((m.absolute - 85.).abs() < 1e-9);
    assert!(m.signed.abs() < 1e-9);
    assert!((m.effort - 3.).abs() < 1e-10);
    assert!(paired(case.plant(), &actual, &coast[..500], case.release()).is_none());
    assert!(paired(case.plant(), &actual[..500], &coast, case.release()).is_none());
}

#[test]
fn along_track_speed_includes_the_rider_on_a_grade() {
    use keel_sim::{
        GradeAngle, GradeProfile, TerrainProfile,
        units::{Angle, AngularVelocity, Distance, Speed},
    };
    let grade = GradeAngle::try_new(Angle::from_radians(0.12)).unwrap();
    let plant = Plant::default_fixture()
        .with_terrain(TerrainProfile::from_grade(GradeProfile::constant(grade)));
    let mut row = sample(0);
    row.state = keel_sim::PlantState::try_new(
        Distance::ZERO,
        Speed::from_meters_per_second(3.),
        Angle::ZERO,
        AngularVelocity::ZERO,
        Angle::from_radians(0.05),
        AngularVelocity::from_radians_per_second(0.78),
    )
    .unwrap();
    let expected = 3. + 70. / 85. * 0.78 * 0.17_f64.cos();
    assert!((along_track(plant, row) - expected).abs() < 1e-10);
}

#[test]
fn extra_damping_matches_initial_inertial_torque_but_persists_at_constant_rate() {
    for pitch in [-0.01, 0., 0.01] {
        for rate in [-0.4, 0., 0.4] {
            let mut damping = Filter::default();
            let mut inertia = Filter::default();
            let first = inertia.torque(Law::Inertia, pitch, rate);
            for _ in 0..100 {
                assert!((damping.torque(Law::Damping, pitch, rate) - first).abs() < 1e-10);
                inertia.torque(Law::Inertia, pitch, rate);
            }
            assert!(
                (first - inertia.torque(Law::Inertia, pitch, rate) - 12.5 * rate).abs() < 0.001
            );
        }
    }
}

#[test]
fn crossing_a_feature_does_not_make_a_later_exit_a_completion() {
    let case = Case {
        maneuver: Maneuver::Coast,
        ..Case::default()
    };
    let plant = Terrain::Rise.model(case);
    let mut row = sample(101);
    row.state = row
        .state
        .try_with_position(keel_sim::units::Distance::from_meters(6.))
        .unwrap();
    let trace = Trace {
        score: Score {
            outcome: crate::RunOutcome::Exited {
                tick: 101,
                reason: crate::Exit::Angle,
            },
            ..Score::default()
        },
        rows: (0..101).map(sample).chain([row]).collect(),
    };
    let csv = trace.outcome(case, plant, None);
    let fields: Vec<_> = csv.split(',').collect();
    assert_eq!(fields.len(), 16);
    assert_eq!(fields[0], "Angle@202ms");
    assert_eq!(fields[4], "202");
    assert!(fields[5..].iter().all(|v| v.is_empty()));
}

// Prescribed motion with the same sensor and actuator delays as trial_on.
// Use the mean torque actually applied to the deck over each angle increment.
fn delivered_work(law: Law, period: u32) -> f64 {
    use keel_sim::{
        CurrentAuthority, FiniteCurrent, MotorLag, TimeStep,
        units::{Angle, AngularVelocity, Current, Distance, Seconds, Speed},
    };
    let mut rig = crate::Experiment::<2, 0>::default();
    let omega = TAU / (f64::from(period) * DT);
    let dt = TimeStep::try_new(Seconds::from_seconds(DT)).unwrap();
    let lag = MotorLag::try_new(Seconds::from_seconds(0.002)).unwrap();
    let authority = CurrentAuthority::symmetric(Current::from_amps(crate::LIMIT)).unwrap();
    let plant = Plant::default_fixture();
    let mut energy = 0.;
    for tick in 0..5000 + period {
        let phase = omega * f64::from(tick) * DT;
        let deck = Angle::from_radians(0.002 * phase.sin());
        let state = keel_sim::PlantState::try_new(
            Distance::ZERO,
            Speed::ZERO,
            deck,
            AngularVelocity::from_radians_per_second(0.002 * omega * phase.cos()),
            Angle::ZERO,
            AngularVelocity::ZERO,
        )
        .unwrap();
        let iq = rig
            .command(tick, state, plant, Mode::Impedance(law))
            .unwrap();
        assert!(iq.abs() < crate::LIMIT);
        let request = FiniteCurrent::try_new(Current::from_amps(iq)).unwrap();
        let delivered = rig.motor.advance(request, authority, dt, lag);
        if tick >= 5000 {
            let next = 0.002 * (phase + omega * DT).sin();
            energy -= crate::KT * delivered.mean().as_amps() * (next - deck.as_radians());
        }
    }
    energy
}

#[test]
fn actuator_lag_can_reverse_the_sign_of_deck_work_below_saturation() {
    for law in [Law::Inertia, Law::Damping] {
        assert!(work(law, 20) < 0.);
        assert!(delivered_work(law, 100) < 0.);
        assert!(delivered_work(law, 20) > 0.);
    }
}

#[test]
fn delayed_graded_requests_reflect_through_the_entire_control_loop() {
    for law in [
        Law::Yield,
        Law::Lagged,
        Law::Short,
        Law::Inertia,
        Law::Damping,
    ] {
        for terrain in [Terrain::Uphill, Terrain::Dip] {
            let [a, b] = [-1., 1.].map(|direction| {
                let c = Case {
                    maneuver: Maneuver::Accelerate,
                    direction,
                    rider_rate_gain: 0.05,
                    ..Case::default()
                };
                Trace::run::<0>(c, Mode::Impedance(law), Profile::Original, terrain.model(c))
            });
            assert_eq!(a.score.outcome, b.score.outcome);
            assert_eq!(a.rows.len(), b.rows.len());
            assert!(a.rows.iter().any(|r| r.current.abs() > 0.1));
            for (f, r) in a.rows.iter().zip(b.rows) {
                assert!((f.current + r.current).abs() < 1e-9);
                assert!((f.state.deck().as_radians() + r.state.deck().as_radians()).abs() < 1e-9);
            }
        }
    }
}

#[test]
fn a_quiet_deck_can_hide_continued_acceleration_on_a_grade() {
    let case = Case {
        maneuver: Maneuver::Coast,
        rider_rate_gain: 0.1,
        ..Case::default()
    };
    let plant = Terrain::Uphill.model(case);
    let mode = Mode::Study(Policy::Support, Stress::Clean);
    let original = Trace::run::<10>(case, mode, Profile::Original, plant);
    let reduced = Trace::run::<10>(case, mode, Profile::Reduced, plant);
    for trace in [&original, &reduced] {
        assert!(trace.score.is_completed());
        let tail = &trace.rows[trace.rows.len() - 250..];
        assert!(
            tail.iter()
                .all(|r| r.state.deck_rate().as_degrees_per_second().abs() < 0.2)
        );
    }
    assert!(original.final_acceleration().abs() < 0.05);
    assert!(reduced.final_acceleration() > 0.5);
}

#[test]
fn the_same_rider_can_damp_a_small_perturbation_and_fail_the_climb() {
    let case = Case {
        maneuver: Maneuver::Probe,
        mass: 115.,
        rider_rate_gain: 0.05,
        ..Case::default()
    };
    let mode = Mode::Study(Policy::Support, Stress::Clean);
    let probe = Trace::run::<40>(case, mode, Profile::Reduced, case.plant());
    assert!(probe.score.is_completed());
    assert!(
        probe.rows.iter().rev().take(250).all(|r| r
            .state
            .rider()
            .abs()
            .max(r.state.deck().abs())
            .as_degrees()
            < 0.001)
    );
    let climb = Case {
        maneuver: Maneuver::Coast,
        ..case
    };
    let slope = Terrain::Uphill.model(climb);
    let baseline = Trace::run::<40>(climb, Mode::Keel, Profile::Reduced, slope);
    let support = Trace::run::<40>(climb, mode, Profile::Reduced, slope);
    assert!(support.score.exit().unwrap().0 < baseline.score.exit().unwrap().0);
    assert!(matches!(
        support.score.outcome,
        crate::RunOutcome::Exited {
            reason: crate::Exit::Angle,
            ..
        }
    ));
}

#[test]
fn forward_inputs_preserve_separate_masses_and_geometry_on_a_rise() {
    let setup = ForwardSetup::parse(["65", "12", "0.94", "0.128"]).unwrap();
    let case = setup.case();
    let plant = setup.plant(Terrain::Rise, case);
    assert!((case.direction - 1.).abs() < 1e-12);
    assert!((case.mass - 77.).abs() < 1e-12);
    assert!((plant.total_mass().as_kilograms() - 77.).abs() < 1e-12);
    assert!((plant.rider().mass().as_kilograms() - 65.).abs() < 1e-12);
    assert!((plant.board().mass().as_kilograms() - 12.).abs() < 1e-12);
    assert!((plant.rider().height().as_meters() - 0.94).abs() < 1e-12);
    assert!((plant.board().radius().as_meters() - 0.128).abs() < 1e-12);
    assert!(plant.terrain().feature().unwrap().center().as_meters() > 0.);
    let trace = Trace::run::<10>(case, Mode::Predictive, Profile::Reduced, plant);
    assert!(trace.score.peak_shift > 0.);
    assert!(trace.release(case, plant).is_some());
}

#[test]
fn invalid_forward_parameters_are_rejected_before_simulation() {
    for value in ["NaN", "inf", "0", "-2", "501", "oops"] {
        for index in 0..4 {
            let mut args = ["70", "15", "1", "0.1325"];
            args[index] = value;
            assert!(ForwardSetup::parse(args).is_err());
        }
    }
}

#[test]
fn forward_plant_builds_light_setups_across_all_terrains_without_panicking() {
    let setup = ForwardSetup::parse(["5", "5", "1", "0.1325"]).unwrap();
    let case = setup.case();
    for terrain in [
        Terrain::Level,
        Terrain::Uphill,
        Terrain::Downhill,
        Terrain::Rise,
        Terrain::Dip,
        Terrain::Crest,
    ] {
        let plant = setup.plant(terrain, case);
        assert!((plant.rider().mass().as_kilograms() - 5.).abs() < 1e-12);
        assert!((plant.board().mass().as_kilograms() - 5.).abs() < 1e-12);
        assert!((plant.total_mass().as_kilograms() - 10.).abs() < 1e-12);
        assert!((plant.rider().height().as_meters() - 1.).abs() < 1e-12);
        assert!((plant.board().radius().as_meters() - 0.1325).abs() < 1e-12);
        assert_eq!(plant.terrain(), terrain.profile(case.direction));
    }
}
