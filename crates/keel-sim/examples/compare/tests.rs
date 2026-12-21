use super::*;

#[test]
fn paired_conditions_reach_the_plant_and_the_actuator() {
    let case = Case {
        maneuver: Maneuver::Accelerate,
        direction: -1.,
        ..Case::default()
    };
    let conditions = Conditions {
        speed_m_s: 3.,
        limit_a: 0.25,
        bump: true,
        ..Conditions::default()
    };
    for mode in [Mode::Ride, Mode::Refloat, Mode::Trail] {
        let mut trace = Vec::new();
        let score = trial_with::<2, 0>(
            case,
            mode,
            riders::Profile::Reduced,
            case.plant(),
            START + 52,
            conditions,
            |row| trace.push(row),
        );
        assert_eq!(score.exit(), None);
        assert!((trace[0].state.speed().as_meters_per_second() + 3.).abs() < 1e-12);
        assert_eq!(trace.iter().filter(|r| r.force > 0.).count(), 50);
        assert!(trace[START as usize].ankle.abs() > 1.);
        assert!(score.constrained_ms > 0);
        assert!(trace.iter().all(|r| r.current.abs() <= 0.25 + 1e-12));
    }
}

#[test]
fn pitch_and_rate_have_separate_physical_effects() {
    assert!(keel(0.01, 0.0) > 0.0);
    assert!(keel(0.0, 0.1) > 0.0);
    assert!(keel(0.01, -0.5) < 0.0);
    assert!((keel(1.0, 1.0) - 60.0).abs() < 1e-10);
}

#[test]
fn both_controllers_preserve_level_coasting() {
    for mode in [Mode::Refloat, Mode::Keel] {
        let s = Case {
            maneuver: Maneuver::Coast,
            ..Case::default()
        };
        let result = run::<2, 40>(s, mode, |_| {});
        assert_eq!(result.exit(), None);
        assert!(result.peak_deg.abs() + result.rms_a.abs() + result.delta_speed.abs() < 1e-12);
    }
}

#[test]
fn reversing_every_input_mirrors_the_whole_trajectory() {
    for mode in [Mode::Refloat, Mode::Keel] {
        for maneuver in [Maneuver::Accelerate, Maneuver::Brake, Maneuver::Bump] {
            let forward = Case {
                maneuver,
                ..Case::default()
            };
            let reverse = Case {
                direction: -1.0,
                ..forward
            };
            let mut a = Vec::new();
            let mut b = Vec::new();
            let first = run::<4, 40>(forward, mode, |t| a.push(t));
            let second = run::<4, 40>(reverse, mode, |t| b.push(t));
            assert_eq!(first.outcome, second.outcome);
            assert_eq!(a.len(), b.len());
            assert!(first.peak_deg > 0.0);
            for (left, right) in a.iter().zip(b) {
                assert!(
                    (left.state.deck().as_radians() + right.state.deck().as_radians()).abs() < 1e-9
                );
                assert!((left.current + right.current).abs() < 1e-9);
                assert!(
                    (left.state.speed().as_meters_per_second()
                        + right.state.speed().as_meters_per_second())
                    .abs()
                        < 1e-9
                );
            }
        }
    }
}

#[test]
fn failure_sample_survives_and_cannot_be_scored_as_settled() {
    let mut rows = Vec::new();
    let result = run::<1, 40>(
        Case {
            initial_pitch: 0.27,
            ..Case::default()
        },
        Mode::Keel,
        |row| rows.push(row),
    );
    assert_eq!(
        result.outcome,
        RunOutcome::Exited {
            tick: 0,
            reason: Exit::Angle,
        }
    );
    assert_eq!(rows.len(), 1);
    assert!(result.peak_deg > 15.0);
    assert_eq!(result.settle_ms(), None);
}

#[test]
fn incomplete_runs_do_not_produce_performance_deltas() {
    let ok = Score {
        peak_deg: 2.0,
        outcome: RunOutcome::Completed(Settlement::Settled { ms: 32 }),
        ..Score::default()
    };
    let bad = Score {
        outcome: RunOutcome::Exited {
            tick: 6,
            reason: Exit::Angle,
        },
        ..Score::default()
    };
    assert!(differences(&ok, &bad).is_none());
    assert!(differences(&bad, &ok).is_none());
    let other = Score {
        peak_deg: 1.5,
        outcome: RunOutcome::Completed(Settlement::Settled { ms: 35 }),
        ..Score::default()
    };
    let delta = differences(&ok, &other).unwrap();
    assert!((delta.peak + 0.5).abs() < 1e-9);
    assert_eq!(delta.settle, Some(3));
    assert_eq!(differences(&ok, &Score::default()).unwrap().settle, None);
}

#[test]
fn refloat_saturation_is_visible_before_smoothing() {
    let mut r = Refloat::new();
    let request = r.step(refloat::StepInput::try_new(0.20, 0.0, 0.0, DT).unwrap());
    assert!(request.abs() < LIMIT);
    assert!(r.limited());
    r.step(refloat::StepInput::try_new(0.0, 0.0, 0.0, DT).unwrap());
    assert!(!r.limited());
}

#[test]
fn sanity_checks_preserve_every_regression_even_when_current_improves() {
    let reference = Score {
        peak_deg: 2.0,
        outcome: RunOutcome::Completed(Settlement::Settled { ms: 50 }),
        impulse: 20.0,
        rms_a: 10.0,
        ..Score::default()
    };
    let mut candidate = Score {
        peak_deg: 2.25,
        outcome: RunOutcome::Completed(Settlement::Settled { ms: 100 }),
        impulse: 21.0,
        rms_a: 5.0,
        ..Score::default()
    };
    let actual_flags = flags(&reference, &candidate);
    assert!(
        actual_flags.is_empty(),
        "unexpected comparison flags: {actual_flags}"
    );
    candidate.peak_deg = 2.26;
    candidate.impulse = 21.01;
    candidate.outcome = RunOutcome::Completed(Settlement::Settled { ms: 101 });
    assert_eq!(flags(&reference, &candidate), "pitch|impulse|settling");
    candidate.outcome = RunOutcome::Completed(Settlement::Unsettled);
    assert_eq!(flags(&reference, &candidate), "pitch|impulse|unsettled");
    candidate.outcome = RunOutcome::Exited {
        tick: 100,
        reason: Exit::Angle,
    };
    assert_eq!(flags(&reference, &candidate), "new_exit");
    let later = Score {
        outcome: RunOutcome::Exited {
            tick: 101,
            reason: Exit::Angle,
        },
        ..Score::default()
    };
    assert_eq!(flags(&later, &candidate), "earlier_exit");
    assert_eq!(flags(&candidate, &later), "both_exited");
}

#[test]
fn equal_inputs_do_not_require_equal_current_or_pitch() {
    let reference = Score {
        peak_deg: 2.0,
        rms_a: 10.0,
        outcome: RunOutcome::Completed(Settlement::Settled { ms: 50 }),
        ..Score::default()
    };
    let candidate = Score {
        peak_deg: 1.1,
        rms_a: 8.0,
        outcome: RunOutcome::Completed(Settlement::Settled { ms: 60 }),
        ..Score::default()
    };
    let actual_flags = flags(&reference, &candidate);
    assert!(
        actual_flags.is_empty(),
        "unexpected comparison flags: {actual_flags}"
    );
    assert!(differences(&reference, &candidate).unwrap().peak < 0.0);
}

#[test]
fn predictive_replays_only_aligned_delayed_measurements() {
    for mode in [Mode::Predictive, Mode::Coupled] {
        check_replay(mode);
    }
}

fn check_replay(mode: Mode<'_>) {
    let case = Case {
        maneuver: Maneuver::Accelerate,
        rider_rate_gain: 0.05,
        ..Case::default()
    };
    let mut rows = Vec::new();
    run::<2, 10>(case, mode, |r| rows.push(r));
    let mut replay = predictive::Predictive::default();
    replay.coupled = matches!(mode, Mode::Coupled);
    let mut motor = Drive::<3>::default();
    let authority = CurrentAuthority::symmetric(Current::from_amps(LIMIT)).unwrap();
    let dt = TimeStep::try_new(Seconds::from_seconds(DT)).unwrap();
    let lag = MotorLag::try_new(Seconds::from_seconds(0.002)).unwrap();
    let radius = case.plant().board().radius();
    let mut peak = 0_f64;
    for (tick, row) in rows.iter().enumerate() {
        let expected = if let Some(t) = tick.checked_sub(2) {
            let s = rows[t].state;
            let rotor = (s.speed() / radius - s.deck_rate()).as_radians_per_second();
            let iq = t.checked_sub(1).map_or(0., |k| rows[k].current);
            replay.command(
                s.deck().as_radians(),
                s.deck_rate().as_radians_per_second(),
                rotor,
                iq,
            )
        } else {
            0.
        };
        assert!(expected.is_finite() && expected.abs() <= LIMIT);
        assert!(
            (row.request - expected).abs() < 1e-10,
            "request at tick {tick}"
        );
        let delivered = motor.advance(
            FiniteCurrent::try_new(Current::from_amps(expected)).unwrap(),
            authority,
            dt,
            lag,
        );
        assert!(
            (row.current - delivered.mean().as_amps()).abs() < 1e-10,
            "motor at tick {tick}"
        );
        peak = peak.max(expected.abs());
    }
    assert!(peak > 0.1);
}

#[test]
fn predictor_preserves_uniform_motion_and_mirrors_slope_and_rider_inputs() {
    for mode in [Mode::Predictive, Mode::Coupled] {
        check_mirrors(mode);
    }
}

fn check_mirrors(mode: Mode<'_>) {
    use terrain::Terrain;
    for (surface, maneuver) in [
        (Terrain::Level, Maneuver::Coast),
        (Terrain::Uphill, Maneuver::Brake),
        (Terrain::Downhill, Maneuver::Accelerate),
        (Terrain::Rise, Maneuver::Coast),
        (Terrain::Dip, Maneuver::Coast),
    ] {
        let [a, b] = [-1., 1.].map(|direction| {
            let c = Case {
                direction,
                maneuver,
                rider_rate_gain: 0.05,
                ..Case::default()
            };
            let mut currents = Vec::new();
            let score = trial_on::<2, 10>(
                c,
                mode,
                riders::Profile::Original,
                surface.model(c),
                2500,
                |row| {
                    assert!(row.request.is_finite() && row.request.abs() <= LIMIT);
                    currents.push(row.current);
                },
            );
            if matches!(surface, Terrain::Level) {
                assert!(score.is_completed());
                assert!(score.delta_speed.abs() + score.rms_a.abs() < 1e-9);
            }
            (score.outcome, currents)
        });
        assert_eq!(a.0, b.0);
        assert_eq!(a.1.len(), b.1.len());
        assert!(a.1.iter().zip(b.1).all(|(x, y)| (x + y).abs() < 1e-8));
    }
}

#[test]
fn ride_responds_to_measured_terrain_and_mirrors_travel() {
    for surface in [
        terrain::Terrain::Rise,
        terrain::Terrain::Dip,
        terrain::Terrain::Uphill,
    ] {
        let traces = [-1., 1.].map(|direction| {
            let case = Case {
                direction,
                maneuver: Maneuver::Coast,
                rider_rate_gain: 0.05,
                ..Case::default()
            };
            let mut trace = Vec::new();
            let score = trial_on::<2, 0>(
                case,
                Mode::Ride,
                riders::Profile::Original,
                surface.model(case),
                END,
                |row| trace.push(direction * row.request),
            );
            assert_eq!(score.exit(), None, "{surface:?}: {score:?}");
            assert!(trace.iter().any(|x| x.abs() > 0.1));
            if !matches!(surface, terrain::Terrain::Uphill) {
                assert!(trace[..102].iter().all(|x| x.abs() < 1e-6));
            }
            trace
        });
        assert_eq!(traces[0], traces[1]);
    }
}

#[test]
fn ride_waits_for_both_measurements_at_the_same_capture_tick() {
    fn check<const N: usize>() {
        let case = Case::default();
        let plant = case.plant();
        let mut experiment = Experiment::<N, 0>::default();
        let mut replay = keel_core::ride::Ride::default();
        let mut samples = Vec::new();
        for tick in 0_u32..40 {
            let t = f64::from(tick);
            let pitch = t * 0.0002;
            let speed = 3. + t * 0.001;
            let state = PlantState::at_rest()
                .try_with_speed(Speed::from_meters_per_second(speed))
                .unwrap()
                .try_with_deck(Angle::from_radians(pitch))
                .unwrap();
            experiment.delivered_mean = t * 0.02;
            experiment.acceleration = t * 0.01;
            samples.push((
                pitch,
                speed / plant.board().radius().as_meters(),
                experiment.delivered_mean,
                experiment.acceleration,
            ));
            let expected = (tick as usize).checked_sub(N.max(2)).map_or(0., |i| {
                let (angle, rotor, iq, vertical) = samples[i];
                ride_command(&mut replay, angle, 0., rotor, iq, vertical, LIMIT).unwrap()
            });
            let actual = experiment.command(tick, state, plant, Mode::Ride).unwrap();
            assert!((actual - expected).abs() < 1e-10, "delay {N}, tick {tick}");
        }
    }
    check::<1>();
    check::<2>();
    check::<4>();
}

#[test]
fn rejected_ride_observation_ends_only_the_affected_run() {
    let result = run::<1, 40>(Case::default(), Mode::Ride, |_| {});
    assert!(matches!(
        result.outcome,
        RunOutcome::Exited {
            reason: Exit::Invalid,
            ..
        }
    ));
    assert!(matches!(
        result.invalid_detail,
        Some(InvalidDetail::RideRateOutOfRange { rate_rad_s, limit_rad_s: 12.0 })
            if rate_rad_s.abs() > 12.0
    ));
}
