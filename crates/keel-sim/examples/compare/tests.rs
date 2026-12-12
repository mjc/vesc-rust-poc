use super::*;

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
        assert_eq!(result.exit, None);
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
            assert_eq!(first.exit, second.exit);
            assert_eq!(a.len(), b.len());
            assert!(first.peak_deg > 0.0);
            for (left, right) in a.iter().zip(b) {
                assert!((left.state.deck + right.state.deck).abs() < 1e-9);
                assert!((left.current + right.current).abs() < 1e-9);
                assert!((left.state.speed + right.state.speed).abs() < 1e-9);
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
    assert_eq!(result.exit, Some((0, Exit::Angle)));
    assert_eq!(rows.len(), 1);
    assert!(result.peak_deg > 15.0);
    assert_eq!(result.settle_ms, None);
}

#[test]
fn incomplete_runs_do_not_produce_performance_deltas() {
    let ok = Score {
        peak_deg: 2.0,
        settle_ms: Some(32),
        ..Score::default()
    };
    let bad = Score {
        exit: Some((6, Exit::Angle)),
        ..Score::default()
    };
    assert!(differences(&ok, &bad).is_none());
    assert!(differences(&bad, &ok).is_none());
    let other = Score {
        peak_deg: 1.5,
        settle_ms: Some(35),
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
    let request = r.step(0.20, 0.0, 0.0, DT);
    assert!(request.abs() < LIMIT);
    assert!(r.limited());
    r.step(0.0, 0.0, 0.0, DT);
    assert!(!r.limited());
}

#[test]
fn sanity_checks_preserve_every_regression_even_when_current_improves() {
    let reference = Score {
        peak_deg: 2.0,
        settle_ms: Some(50),
        impulse: 20.0,
        rms_a: 10.0,
        ..Score::default()
    };
    let mut candidate = Score {
        peak_deg: 2.25,
        settle_ms: Some(100),
        impulse: 21.0,
        rms_a: 5.0,
        ..Score::default()
    };
    assert_eq!(flags(&reference, &candidate), "");
    candidate.peak_deg = 2.26;
    candidate.impulse = 21.01;
    candidate.settle_ms = Some(101);
    assert_eq!(flags(&reference, &candidate), "pitch|impulse|settling");
    candidate.settle_ms = None;
    assert_eq!(flags(&reference, &candidate), "pitch|impulse|unsettled");
    candidate.exit = Some((100, Exit::Angle));
    assert_eq!(flags(&reference, &candidate), "new_exit");
    let later = Score {
        exit: Some((101, Exit::Angle)),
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
        settle_ms: Some(50),
        ..Score::default()
    };
    let candidate = Score {
        peak_deg: 1.1,
        rms_a: 8.0,
        settle_ms: Some(60),
        ..Score::default()
    };
    assert!(flags(&reference, &candidate).is_empty());
    assert!(differences(&reference, &candidate).unwrap().peak < 0.0);
}
