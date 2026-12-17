use super::*;

#[test]
fn shaping_is_bounded_and_separates_support_and_onset_variants() {
    let mut firm = Filter::default();
    let mut light = Filter::default();
    let mut gradual = Filter::default();
    let firm_quick = firm.command(Variant::FirmQuick, 20.0, 0.01, 0.0);
    let light_quick = light.command(Variant::LightQuick, 20.0, 0.01, 0.0);
    let firm_gradual = gradual.command(Variant::FirmGradual, 20.0, 0.01, 0.0);

    assert!(firm_quick > light_quick);
    assert!(firm_quick > firm_gradual);
    assert!(firm_quick <= 60.0);
}

#[test]
fn release_filter_unwinds_without_unbounded_tail() {
    let mut filter = Filter::default();
    for _ in 0..500 {
        filter.command(Variant::FirmGradual, 10.0, 0.02, 0.0);
    }
    let mut last = filter.command(Variant::FirmGradual, 0.0, 0.0, 0.0);
    for _ in 0..1000 {
        let next = filter.command(Variant::FirmGradual, 0.0, 0.0, 0.0);
        assert!(next.abs() <= last.abs());
        last = next;
    }
    assert!(last.abs() < 0.01);
}

#[test]
#[expect(
    clippy::float_cmp,
    reason = "bypass must return the unmodified command"
)]
fn recovery_bypasses_and_clears_optional_support() {
    let mut filter = Filter::default();
    for _ in 0..80 {
        filter.command(Variant::FirmQuick, 5., 0.01, 0.);
    }
    assert_eq!(filter.command(Variant::FirmQuick, -32., 0.12, 0.), -32.);
    assert_eq!(filter.command(Variant::FirmQuick, 0., 0., 0.), 0.);
    assert_eq!(filter.command(Variant::LightQuick, 10., 0.01, 1.), 10.);
}

#[test]
fn missing_windows_never_pass_a_screen_or_report_zero_effort() {
    let incomplete = Run {
        score: Score::default(),
        rows: Vec::new(),
    };
    let case = Case::default();
    assert!(incomplete.measure(case).is_none());
    assert!(incomplete.guard(case, &incomplete).contains("incomplete"));
}

#[test]
fn measured_effort_and_onset_are_observable_for_a_completed_acceleration() {
    let case = Case {
        maneuver: Maneuver::Accelerate,
        rider_rate_gain: 0.05,
        ..Case::default()
    };
    let scenario = Scenario {
        case,
        profile: Profile::Original,
        terrain: Terrain::Level,
        holdout: false,
    };
    let metrics = Variant::ALL.map(|variant| {
        scenario
            .run(Mode::Support(variant), None)
            .measure(case)
            .unwrap()
    });
    assert!(
        metrics
            .iter()
            .all(|m| m.onset_ms.is_some() && m.effort > 0.)
    );
    assert!((metrics[0].effort - metrics[2].effort).abs() > 1e-9);
    assert!((metrics[0].response - metrics[1].response).abs() > 1e-9);
}

#[test]
fn upstream_option_covers_the_same_48_cases_including_reverse_and_crest_exits() {
    let scenarios = scenarios();
    assert_eq!(scenarios.len(), 48);
    assert!(scenarios.iter().any(|scenario| {
        (scenario.case.mass - 97.).abs() < 1e-9
            && scenario.case.direction.is_sign_negative()
            && scenario.holdout
            && matches!(scenario.terrain, Terrain::Crest)
            && scenario.case.maneuver == Maneuver::Brake
    }));
    assert!(scenarios.iter().any(|scenario| {
        (scenario.case.mass - 85.).abs() < 1e-9
            && matches!(scenario.terrain, Terrain::Crest)
            && scenario.case.direction.is_sign_positive()
    }));
    assert!(scenarios.iter().any(|scenario| {
        (scenario.case.mass - 85.).abs() < 1e-9
            && matches!(scenario.terrain, Terrain::Crest)
            && scenario.case.direction.is_sign_negative()
    }));
}
