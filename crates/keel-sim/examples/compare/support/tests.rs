use super::super::{CRUISE, ContactSample, LIMIT};
use super::*;
use crate::PlantState;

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
            .run(Mode::Support(variant), None, false, LimitFixture::Original)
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

#[test]
#[expect(
    clippy::float_cmp,
    reason = "fixture selection compares exact configured current-limit constants"
)]
fn matched_contact_limit_selects_35_amp_holdouts_and_preserves_the_60_amp_base() {
    let holdout = Scenario {
        case: Case {
            mass: 97.,
            direction: -1.,
            ..Case::default()
        },
        profile: Profile::Original,
        terrain: Terrain::Crest,
        holdout: true,
    };
    let ordinary = Scenario {
        holdout: false,
        ..holdout
    };

    let holdout_conditions = holdout.conditions(true, LimitFixture::Matched55_35);
    assert_eq!(holdout_conditions.limit_a, 35.);
    assert_eq!(holdout_conditions.speed_m_s, 5.);
    assert!(holdout_conditions.jitter);
    assert_eq!(holdout_conditions.contact_model, ContactModel::Tire);
    assert_eq!(holdout_conditions.limit_fixture, LimitFixture::Matched55_35);
    assert_eq!(LimitFixture::Matched55_35.ride_limit(1., 10.), 55.);
    assert_eq!(LimitFixture::Matched55_35.ride_limit(1., -10.), 35.);

    let ordinary_conditions = ordinary.conditions(true, LimitFixture::Matched55_35);
    assert_eq!(ordinary_conditions.limit_a, LIMIT);
    assert_eq!(ordinary_conditions.speed_m_s, CRUISE);
    assert!(!ordinary_conditions.jitter);
    assert_eq!(ordinary_conditions.contact_model, ContactModel::Tire);
    assert_eq!(
        ordinary_conditions.limit_fixture,
        LimitFixture::Matched55_35
    );

    let symmetric = ordinary.conditions(true, LimitFixture::Symmetric35);
    assert_eq!(symmetric.limit_a, 35.);
    assert_eq!(symmetric.limit_fixture, LimitFixture::Symmetric35);
    assert_eq!(symmetric.limit_fixture.ride_limit(1., 10.), 35.);
    assert_eq!(symmetric.limit_fixture.ride_limit(1., -10.), 35.);

    let original = ordinary.conditions(true, LimitFixture::Original);
    assert_eq!(original.limit_a, LIMIT);
    assert_eq!(original.limit_fixture.ride_limit(1., 10.), LIMIT);
}

#[test]
#[expect(
    clippy::float_cmp,
    reason = "load fixtures compare exact masses and limit constants"
)]
fn support_load_report_covers_bidirectional_holdouts_and_heavier_riders() {
    let scenarios = load_scenarios();
    let board_mass_kg = BoardMechanics::default_fixture().mass().as_kilograms();
    assert_eq!(scenarios.len(), 24);
    assert_eq!(board_mass_kg, 15.);

    for load in &scenarios {
        assert_eq!(load.scenario.case.mass, load.rider_mass_kg + board_mass_kg);
        assert_eq!(load.board_mass_kg, board_mass_kg);
        assert!(load.scenario.holdout);
        assert!(matches!(
            load.scenario.case.maneuver,
            Maneuver::Accelerate | Maneuver::Brake
        ));
        assert!(matches!(
            load.scenario.terrain,
            Terrain::Uphill | Terrain::Crest
        ));
        let conditions = load.scenario.conditions(true, LimitFixture::Original);
        assert_eq!(conditions.speed_m_s, 5.);
        assert_eq!(conditions.limit_a, 35.);
        assert!(conditions.jitter);
        assert_eq!(conditions.contact_model, ContactModel::Tire);
    }

    for rider_mass_kg in [97. - board_mass_kg, 97., 113.] {
        for direction in [1., -1.] {
            for profile in [Profile::Original, Profile::Reduced] {
                for maneuver in [Maneuver::Accelerate, Maneuver::Brake] {
                    assert!(scenarios.iter().any(|load| {
                        load.rider_mass_kg == rider_mass_kg
                            && load.scenario.case.direction == direction
                            && matches!(
                                (load.scenario.profile, profile),
                                (Profile::Original, Profile::Original)
                                    | (Profile::Reduced, Profile::Reduced)
                            )
                            && load.scenario.case.maneuver == maneuver
                    }));
                }
            }
        }
    }
}

#[test]
#[expect(
    clippy::float_cmp,
    reason = "the 97 kg holdout uses exact fixture masses and current limits"
)]
fn transient_keel_completes_97kg_holdouts_with_settled_contact_at_all_limits() {
    let board_mass_kg = BoardMechanics::default_fixture().mass().as_kilograms();
    let holdouts = load_scenarios()
        .into_iter()
        .filter(|load| load.scenario.case.mass == 97.)
        .collect::<Vec<_>>();
    assert_eq!(holdouts.len(), 8);

    for fixture in [
        LimitFixture::Original,
        LimitFixture::Matched55_35,
        LimitFixture::Symmetric35,
    ] {
        for load in &holdouts {
            assert_eq!(load.rider_mass_kg, 97. - board_mass_kg);
            assert_eq!(load.scenario.case.mass, load.rider_mass_kg + board_mass_kg);
            let conditions = load.scenario.conditions(true, fixture);
            assert_eq!(conditions.limit_a, 35.);
            assert_eq!(conditions.speed_m_s, 5.);
            assert!(conditions.jitter);
            let run = load.scenario.run(Mode::RideTransient, None, true, fixture);
            assert!(
                run.score.is_completed(),
                "{fixture:?} {:?} {:?} direction={} failed: {:?}",
                load.scenario.profile,
                load.scenario.case.maneuver,
                load.scenario.case.direction,
                run.score.exit()
            );
            let (_, final_contact) = run
                .score
                .final_contact
                .expect("tire-contact trial should retain final contact");
            assert_eq!(final_contact.mode, ContactMode::Rolling);
            let contact = run
                .contact_fields()
                .split(',')
                .map(str::to_owned)
                .collect::<Vec<_>>();
            assert_eq!(contact[9], "rolling");
            assert_eq!(contact[10], "true");
            assert_eq!(contact[11], "settled");
            assert!(
                run.rows
                    .iter()
                    .all(|row| row.current.abs() <= conditions.limit_a)
            );
        }
    }
}

#[test]
fn contact_metrics_report_events_slip_and_an_unresolved_final_mode() {
    let sample = |mode, gap_m, wheel_speed_m_s, axle_speed_m_s| ContactSample {
        mode,
        gap_m,
        wheel_speed_m_s,
        axle_speed_m_s,
    };
    let samples = [
        (0, sample(ContactMode::Rolling, 0.0, 0.0, 0.0)),
        (1, sample(ContactMode::Slipping, 0.001, 0.2, 0.1)),
        (2, sample(ContactMode::Airborne, 0.004, 0.5, 0.1)),
        (3, sample(ContactMode::Airborne, 0.006, 0.8, 0.1)),
        (4, sample(ContactMode::Rolling, 0.0, 0.1, 0.1)),
    ];
    let run = Run {
        score: Score {
            final_contact: Some(samples[4]),
            ..Score::default()
        },
        rows: samples
            .iter()
            .map(|(tick, contact)| Row {
                tick: *tick,
                state: PlantState::at_rest(),
                request: 0.0,
                current: 0.0,
                ankle: 0.0,
                force: 0.0,
                accel: 0.0,
                contact: Some(*contact),
            })
            .collect(),
    };
    let fields = run.contact_fields();
    let fields = fields.split(',').collect::<Vec<_>>();
    assert_eq!(fields.len(), 12);
    assert_eq!(
        &fields[..8],
        ["2", "4", "1", "slip", "2", "4", "8", "6.000"]
    );
    assert_eq!(fields[8], "0.700000");
    assert_eq!(fields[9], "rolling");
    assert_eq!(fields[10], "false");
    assert_eq!(fields[11], "contacted_unsettled");

    let mut unresolved = run;
    unresolved.score.final_contact = Some((5, sample(ContactMode::Airborne, 0.007, 0.9, 0.1)));
    let fields = unresolved.contact_fields();
    assert!(fields.ends_with(",airborne,false,unresolved_airborne"));
}

#[test]
fn contact_scenario_samples_contact_while_legacy_support_keeps_empty_contact_data() {
    let case = Case {
        maneuver: Maneuver::Coast,
        mass: 85.0,
        direction: 1.0,
        rider_rate_gain: 0.05,
        ..Case::default()
    };
    let scenario = Scenario {
        case,
        profile: Profile::Original,
        terrain: Terrain::Level,
        holdout: false,
    };
    let legacy = scenario.run(Mode::Ride, None, false, LimitFixture::Original);
    assert!(legacy.rows.iter().all(|row| row.contact.is_none()));
    let contact = scenario.run(Mode::Ride, None, true, LimitFixture::Original);
    assert!(!contact.rows.is_empty());
    assert!(contact.rows.iter().all(|row| row.contact.is_some()));
    assert!(contact.score.final_contact.is_some());
}

#[test]
fn crest_contact_restarts_and_continues_past_the_legacy_exit() {
    let case = Case {
        maneuver: Maneuver::Coast,
        mass: 85.0,
        direction: 1.0,
        rider_rate_gain: 0.05,
        ..Case::default()
    };
    let scenario = Scenario {
        case,
        profile: Profile::Original,
        terrain: Terrain::Crest,
        holdout: false,
    };
    let legacy = scenario.run(Mode::Ride, None, false, LimitFixture::Original);
    let (legacy_exit_tick, legacy_exit) = legacy
        .score
        .exit()
        .expect("legacy crest has an early envelope exit");
    assert!(
        matches!(
            legacy_exit,
            super::super::Exit::Lift | super::super::Exit::Slip
        ),
        "unexpected early crest exit: {legacy_exit:?}"
    );

    let contact = scenario.run(Mode::Ride, None, true, LimitFixture::Original);
    let last_tick = contact.rows.last().expect("contact crest trace").tick;
    assert!(last_tick > legacy_exit_tick);
    assert!(
        contact
            .rows
            .iter()
            .filter_map(|row| row.contact)
            .any(|sample| { matches!(sample.mode, ContactMode::Airborne | ContactMode::Slipping) })
    );
    assert!(
        contact
            .contact_fields()
            .split(',')
            .nth(2)
            .unwrap()
            .parse::<u32>()
            .unwrap()
            > 0
    );
}

#[test]
fn original_85kg_crest_recovery_settles_in_both_directions_at_limited_current() {
    for fixture in [LimitFixture::Symmetric35, LimitFixture::Matched55_35] {
        for direction in [1.0, -1.0] {
            for maneuver in [Maneuver::Coast, Maneuver::Brake] {
                let case = Case {
                    maneuver,
                    direction,
                    mass: 85.0,
                    rider_rate_gain: 0.05,
                    ..Case::default()
                };
                let scenario = Scenario {
                    case,
                    profile: Profile::Original,
                    terrain: Terrain::Crest,
                    holdout: false,
                };
                let run = scenario.run(Mode::Ride, None, true, fixture);
                let label = format!("{fixture:?} {maneuver:?} direction={direction}");

                assert!(
                    run.score.is_completed(),
                    "{label}: expected completed Ride trial, got {:?}",
                    run.score.exit()
                );
                let (_, final_contact) = run
                    .score
                    .final_contact
                    .expect("tire-contact trial should retain final contact");
                assert_eq!(
                    final_contact.mode,
                    ContactMode::Rolling,
                    "{label}: final contact should be rolling"
                );
                let contact_fields = run.contact_fields();
                let fields = contact_fields.split(',').collect::<Vec<_>>();
                assert!(
                    !fields[3].is_empty(),
                    "{label}: expected an observed contact loss event: {contact_fields}"
                );
                assert_eq!(fields[10], "true", "{label}: final contact did not settle");
                assert_eq!(
                    fields[11], "settled",
                    "{label}: contact remained unresolved"
                );
            }
        }
    }
}

type QualifiedRegression = (
    Profile,
    Maneuver,
    Terrain,
    f64,
    f64,
    f64,
    bool,
    &'static [usize],
);

fn qualified_run<const N: usize>(
    case: Case,
    profile: Profile,
    terrain: Terrain,
    conditions: Conditions,
    mode: Mode,
) -> Run {
    let mut rows = Vec::new();
    let score = trial_with_oracle::<N, 0>(
        case,
        profile,
        terrain.model(case),
        2500,
        conditions,
        (mode, None),
        |row| rows.push(row),
    );
    Run { score, rows }
}

fn assert_qualified_case<const N: usize>(
    case: Case,
    profile: Profile,
    terrain: Terrain,
    conditions: Conditions,
    imu_ms: usize,
) {
    for mode in [Mode::Ride, Mode::RideTransient] {
        assert_qualified_mode::<N>(case, profile, terrain, conditions, mode, imu_ms);
    }
}

fn assert_qualified_mode<const N: usize>(
    case: Case,
    profile: Profile,
    terrain: Terrain,
    conditions: Conditions,
    mode: Mode,
    imu_ms: usize,
) {
    let run = qualified_run::<N>(case, profile, terrain, conditions, mode);
    let label = format!(
        "{profile:?} {:?} {terrain:?}, mass={} kg, speed={} m/s, authority={} A, \
         jitter={}, IMU={imu_ms} ms, direction={}, mode={mode:?}",
        case.maneuver,
        case.mass,
        conditions.speed_m_s,
        conditions.limit_a,
        conditions.jitter,
        case.direction
    );
    let exit = run.score.exit().map_or_else(
        || "completed".to_owned(),
        |(tick, reason)| format!("{reason:?}@{}ms", 2 * tick),
    );
    assert!(run.score.is_completed(), "{label}: got {exit}");
    let (_, final_contact) = run
        .score
        .final_contact
        .expect("tire-contact trial should retain final contact");
    assert_eq!(final_contact.mode, ContactMode::Rolling, "{label}");
    let contact = run.contact_fields();
    let fields = contact.split(',').collect::<Vec<_>>();
    assert_eq!(fields[10], "true", "{label}: final contact did not settle");
    assert_eq!(
        fields[11], "settled",
        "{label}: contact remained unresolved"
    );
    assert!(
        run.rows
            .iter()
            .all(|row| row.current.abs() <= conditions.limit_a),
        "{label}: delivered current exceeded external authority"
    );
}

#[expect(
    clippy::float_cmp,
    reason = "load fixtures use exact configured speed and current values"
)]
fn assert_transient_load<const N: usize>(load: LoadScenario) {
    for fixture in [
        LimitFixture::Original,
        LimitFixture::Matched55_35,
        LimitFixture::Symmetric35,
    ] {
        let scenario = load.scenario;
        let conditions = scenario.conditions(true, fixture);
        assert_eq!(conditions.speed_m_s, 5.);
        assert_eq!(conditions.limit_a, 35.);
        assert!(conditions.jitter);
        assert_qualified_mode::<N>(
            scenario.case,
            scenario.profile,
            scenario.terrain,
            conditions,
            Mode::RideTransient,
            2 * N,
        );
    }
}

#[test]
fn qualified_uphill_transient_support_completes_for_heavier_riders() {
    let loads = load_scenarios()
        .into_iter()
        .filter(|load| {
            [97., 113.].contains(&load.rider_mass_kg)
                && load.scenario.case.maneuver == Maneuver::Accelerate
                && matches!(load.scenario.terrain, Terrain::Uphill)
        })
        .collect::<Vec<_>>();
    assert_eq!(loads.len() * 2 * 3, 48);
    for load in loads {
        assert_transient_load::<2>(load);
        assert_transient_load::<3>(load);
    }
}

#[test]
#[expect(
    clippy::float_cmp,
    reason = "load scenarios use the exact 97 kg rider fixture"
)]
fn qualified_97kg_rider_brake_crest_transient_support_completes() {
    let loads = load_scenarios()
        .into_iter()
        .filter(|load| {
            load.rider_mass_kg == 97.
                && load.scenario.case.maneuver == Maneuver::Brake
                && matches!(load.scenario.terrain, Terrain::Crest)
        })
        .collect::<Vec<_>>();
    assert_eq!(loads.len() * 2 * 3, 24);
    for load in loads {
        assert_transient_load::<2>(load);
        assert_transient_load::<3>(load);
    }
}

#[test]
#[expect(
    clippy::float_cmp,
    reason = "load scenarios use the exact 113 kg rider fixture"
)]
fn qualified_113kg_rider_brake_crest_transient_support_completes() {
    let loads = load_scenarios()
        .into_iter()
        .filter(|load| {
            load.rider_mass_kg == 113.
                && load.scenario.case.maneuver == Maneuver::Brake
                && matches!(load.scenario.terrain, Terrain::Crest)
        })
        .collect::<Vec<_>>();
    assert_eq!(loads.len() * 2 * 3, 24);
    for load in loads {
        assert_transient_load::<2>(load);
        assert_transient_load::<3>(load);
    }
    // Also verify high-authority (60 A) braking recovery does not overshoot nose-down on release.
    for direction in [1., -1.] {
        let case = Case {
            maneuver: Maneuver::Brake,
            direction,
            mass: 128.,
            rider_rate_gain: 0.05,
            ..Case::default()
        };
        let conditions = Conditions {
            speed_m_s: 5.,
            limit_a: 60.,
            jitter: true,
            contact_model: ContactModel::Tire,
            ..Conditions::default()
        };
        assert_qualified_mode::<2>(
            case,
            Profile::Reduced,
            Terrain::Crest,
            conditions,
            Mode::RideTransient,
            4,
        );
        assert_qualified_mode::<3>(
            case,
            Profile::Reduced,
            Terrain::Crest,
            conditions,
            Mode::RideTransient,
            6,
        );
    }
}

#[test]
fn qualified_transient_support_regressions_complete_with_contact_in_both_directions() {
    use Maneuver::{Brake, Coast};
    use Profile::{Original, Reduced};
    use Terrain::{Crest, Level};

    let regressions: [QualifiedRegression; 16] = [
        (Reduced, Brake, Crest, 85., 2., 35., true, &[2, 3]),
        (Reduced, Brake, Crest, 97., 4., 35., true, &[2, 3]),
        (Reduced, Brake, Crest, 97., 4.5, 35., true, &[2, 3]),
        (Reduced, Brake, Crest, 105., 4., 35., true, &[2, 3]),
        (Reduced, Brake, Crest, 105., 4.5, 35., true, &[2, 3]),
        (Reduced, Brake, Crest, 112., 4., 35., true, &[2, 3]),
        (Original, Coast, Crest, 112., 5.75, 35., true, &[3]),
        (Original, Coast, Crest, 128., 5.5, 35., true, &[2]),
        (Reduced, Brake, Level, 128., 5.5, 60., false, &[2, 3]),
        (Original, Brake, Level, 105., 5.75, 35., true, &[3]),
        (Original, Brake, Crest, 85., 5.15, 35., true, &[3]),
        (Original, Brake, Crest, 97., 5.15, 35., true, &[3]),
        (Reduced, Coast, Crest, 128., 5.25, 35., true, &[2, 3]),
        (Original, Brake, Level, 105., 4.65, 35., true, &[3]),
        (Original, Brake, Level, 105., 5.65, 35., true, &[3]),
        (Reduced, Brake, Crest, 112., 5., 60., true, &[2]),
    ];
    assert_eq!(regressions.iter().map(|row| row.7.len()).sum::<usize>(), 24);

    for &(profile, maneuver, terrain, mass, speed, authority, jitter, delays) in &regressions {
        for &imu_ticks in delays {
            let imu_ms = 2 * imu_ticks;
            for direction in [1., -1.] {
                let case = Case {
                    maneuver,
                    direction,
                    mass,
                    rider_rate_gain: 0.05,
                    ..Case::default()
                };
                let conditions = Conditions {
                    speed_m_s: speed,
                    limit_a: authority,
                    jitter,
                    contact_model: ContactModel::Tire,
                    ..Conditions::default()
                };
                match imu_ticks {
                    2 => assert_qualified_case::<2>(case, profile, terrain, conditions, imu_ms),
                    3 => assert_qualified_case::<3>(case, profile, terrain, conditions, imu_ms),
                    _ => unreachable!("fixture IMU delays must be 2 or 3 ticks"),
                }
            }
        }
    }
}
