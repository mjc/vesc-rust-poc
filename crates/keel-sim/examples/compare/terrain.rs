use super::{
    Case, Maneuver, Mode, Plant, RunOutcome, Settlement,
    momentum::{Policy, Stress},
    riders::Profile,
    status, trial_on,
};
use keel_sim::{
    GradeAngle, GradeProfile, SurfaceFeature, TerrainProfile,
    units::{Angle, Distance},
};

const ENTRY: f64 = 1.4;
const LENGTH: f64 = 4.;

#[derive(Clone, Copy, Debug)]
pub(super) enum Terrain {
    Level,
    Uphill,
    Downhill,
    Rise,
    Dip,
    Crest,
}

fn constant_grade(radians: f64) -> TerrainProfile {
    let grade = GradeAngle::try_new(Angle::from_radians(radians)).expect("valid grade angle");
    TerrainProfile::from_grade(GradeProfile::constant(grade))
}

fn feature_profile(direction: f64, height: f64) -> TerrainProfile {
    let feature = SurfaceFeature::try_new(
        Distance::from_meters(direction * (ENTRY + LENGTH / 2.)),
        Distance::from_meters(LENGTH),
        Distance::from_meters(height),
    )
    .expect("valid surface feature");
    TerrainProfile::try_new(GradeProfile::flat(), Some(feature)).expect("valid terrain profile")
}

impl Terrain {
    pub(super) fn profile(self, direction: f64) -> TerrainProfile {
        match self {
            Self::Level => TerrainProfile::flat(),
            Self::Uphill => constant_grade(direction * 0.05_f64.atan()),
            Self::Downhill => constant_grade(-direction * 0.05_f64.atan()),
            Self::Rise => feature_profile(direction, 0.03),
            Self::Dip => feature_profile(direction, -0.03),
            Self::Crest => feature_profile(direction, 0.10),
        }
    }

    pub(super) fn model(self, case: Case) -> Plant {
        case.plant().with_terrain(self.profile(case.direction))
    }
}

const TICKS: u32 = 2500;

fn final_band(case: Case, score: &super::Score) -> bool {
    // settle_ms counts from the scorer's release tick even on coast.
    match score.outcome {
        RunOutcome::Completed(Settlement::Settled { ms }) => {
            ms + 500 <= 2 * (TICKS - case.release())
        }
        RunOutcome::Completed(Settlement::Unsettled) | RunOutcome::Exited { .. } => false,
    }
}

// The feature is fixed in space. Clearing it and remaining inside the
// model for the whole trial are distinct events.
fn sweep<const N: usize, const R: usize>(case: Case) {
    for terrain in [
        Terrain::Level,
        Terrain::Uphill,
        Terrain::Downhill,
        Terrain::Rise,
        Terrain::Dip,
        Terrain::Crest,
    ] {
        let plant = terrain.model(case);
        for (name, mode) in [
            ("Refloat", Mode::Refloat),
            ("Ride", Mode::Ride),
            ("Fixed", Mode::Keel),
            ("Soft", Mode::Study(Policy::Soft, Stress::Clean)),
            ("Linear", Mode::Study(Policy::Linear, Stress::Clean)),
            ("Angular", Mode::Study(Policy::Angular, Stress::Clean)),
            ("Rotor", Mode::Study(Policy::Rotor, Stress::Clean)),
        ] {
            let mut cleared = None;
            let mut distance = 0.;
            let score = trial_on::<N, R>(case, mode, Profile::Original, plant, TICKS, |r| {
                distance = case.direction * r.state.position().as_meters();
                if plant.terrain().feature().is_some() && distance >= ENTRY + LENGTH {
                    cleared.get_or_insert(2 * r.tick);
                }
            });
            let clear_ms = cleared.map_or_else(String::new, |ms| ms.to_string());
            let (low, high) = score
                .normal_range
                .expect("terrain generated a valid initial state");
            println!(
                "{terrain:?},{},{},{},{},{},{name},{},{clear_ms},{distance:.6},{:.6},{low:.6},{high:.6},{:.6},{},{}",
                case.mass,
                case.direction,
                N * 2,
                R * 2,
                case.rider_rate_gain,
                status(&score),
                score.peak_deg,
                score.rms_a,
                score.constrained_ms,
                final_band(case, &score)
            );
        }
    }
}

pub(super) fn report() {
    println!(
        "terrain,mass_kg,direction,imu_ms,rider_ms,rider_rate_gain_s,controller,status,clear_ms,last_distance_m,peak_deck_deg,min_normal_weight,max_normal_weight,rms_a,limit_ms,final_deck_in_band"
    );
    for mass in [55., 85., 115.] {
        for direction in [-1., 1.] {
            for rider_rate_gain in [0.05, 0.10, 0.20, 0.40] {
                let case = Case {
                    maneuver: Maneuver::Coast,
                    mass,
                    direction,
                    rider_rate_gain,
                    ..Case::default()
                };
                sweep::<2, 0>(case);
                sweep::<2, 10>(case);
                sweep::<2, 20>(case);
                sweep::<2, 40>(case);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn require_the_whole_last_half_second_in_band() {
        let c = Case {
            maneuver: Maneuver::Coast,
            ..Case::default()
        };
        let mut score = crate::Score {
            outcome: RunOutcome::Completed(Settlement::Settled { ms: 3600 }),
            ..crate::Score::default()
        };
        assert!(final_band(c, &score));
        score.outcome = RunOutcome::Completed(Settlement::Settled { ms: 3602 });
        assert!(!final_band(c, &score));
        score.outcome = RunOutcome::Completed(Settlement::Unsettled);
        assert!(!final_band(c, &score));
    }

    #[test]
    fn a_crest_terminates_the_rolling_model_before_recovery_is_scored() {
        for direction in [-1., 1.] {
            let c = Case {
                direction,
                maneuver: Maneuver::Coast,
                ..Case::default()
            };
            let mut distance = 0.;
            let s = trial_on::<2, 0>(
                c,
                Mode::Keel,
                Profile::Original,
                Terrain::Crest.model(c),
                TICKS,
                |r| {
                    distance = direction * r.state.position().as_meters();
                    assert!(r.force.abs() < 1e-12);
                },
            );
            assert!(matches!(
                s.outcome,
                RunOutcome::Exited {
                    reason: crate::Exit::Lift | crate::Exit::Slip,
                    ..
                }
            ));
            assert!((ENTRY..ENTRY + LENGTH).contains(&distance));
            assert_eq!(s.settle_ms(), None);
        }
    }

    #[test]
    fn slope_and_height_reflect_with_travel_direction() {
        for terrain in [
            Terrain::Uphill,
            Terrain::Downhill,
            Terrain::Rise,
            Terrain::Dip,
        ] {
            let paired = [-1., 1.].map(|direction| {
                let c = Case {
                    direction,
                    maneuver: Maneuver::Coast,
                    rider_rate_gain: 0.05,
                    ..Case::default()
                };
                let mut trace = Vec::new();
                let score = trial_on::<2, 0>(
                    c,
                    Mode::Keel,
                    Profile::Original,
                    terrain.model(c),
                    TICKS,
                    |r| {
                        trace.push((
                            direction * r.state.deck().as_radians(),
                            direction * r.current,
                        ));
                    },
                );
                assert!(score.peak_deg > 0.);
                (trace, score.outcome)
            });
            assert_eq!(paired[0], paired[1]);
        }
    }
}
