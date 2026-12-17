//! Host-only support shaping around the existing ride command.
use super::{
    BoardMechanics, Case, Conditions, ContactMode, ContactModel, DT, LIMIT, Maneuver, Mode, Row,
    RunOutcome, START, Score, Settlement, flags, riders::Profile, status, terrain::Terrain,
    trial_with_oracle,
};

#[cfg(test)]
mod tests;

/// Optional shaping variants. These affect only the command presented to the
/// simulated motor; they do not alter recovery, limits, or the plant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Variant {
    FirmQuick,
    FirmGradual,
    LightQuick,
    LightGradual,
    SlowRelease,
    ExtraDamping,
}

impl Variant {
    const ALL: [Self; 6] = [
        Self::FirmQuick,
        Self::FirmGradual,
        Self::LightQuick,
        Self::LightGradual,
        Self::SlowRelease,
        Self::ExtraDamping,
    ];

    fn scale(self) -> f64 {
        match self {
            Self::FirmQuick | Self::FirmGradual | Self::SlowRelease | Self::ExtraDamping => 40.,
            Self::LightQuick | Self::LightGradual => -40.,
        }
    }

    fn tau(self) -> f64 {
        match self {
            Self::FirmQuick | Self::LightQuick | Self::SlowRelease | Self::ExtraDamping => 0.025,
            Self::FirmGradual | Self::LightGradual => 0.180,
        }
    }
}

/// One causal filter per trial. Inputs are measurements from completed
/// intervals, so the output is used only on the next interval.
#[derive(Default)]
pub(super) struct Filter {
    shaped: f64,
}

impl Filter {
    pub(super) fn command(
        &mut self,
        variant: Variant,
        keel_amps: f64,
        pitch: f64,
        rate: f64,
    ) -> f64 {
        // Never delay or scale the underlying balance loop. Drop the optional
        // offset on large excursions, during rapid recovery or near saturation.
        if pitch.abs() >= 4_f64.to_radians() || rate.abs() >= 0.5 || keel_amps.abs() >= 30. {
            self.shaped = 0.;
            return keel_amps;
        }
        let damping = if variant == Variant::ExtraDamping {
            2. * rate
        } else {
            0.
        };
        let target = (variant.scale() * pitch + damping).clamp(-1., 1.);
        let releasing = target.abs() < self.shaped.abs() || target * self.shaped < 0.;
        let tau = if !releasing {
            variant.tau()
        } else if variant == Variant::SlowRelease {
            0.120
        } else {
            0.025
        };
        self.shaped += -(-DT / tau).exp_m1() * (target - self.shaped);
        keel_amps + self.shaped
    }
}

#[derive(Clone, Copy)]
struct Scenario {
    case: Case,
    profile: Profile,
    terrain: Terrain,
    holdout: bool,
}

#[derive(Clone, Copy)]
struct LoadScenario {
    scenario: Scenario,
    rider_mass_kg: f64,
    board_mass_kg: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) enum LimitFixture {
    #[default]
    Original,
    Matched55_35,
    Symmetric35,
}

impl LimitFixture {
    pub(super) fn parse(value: &str) -> Option<Self> {
        match value {
            "55-35" => Some(Self::Matched55_35),
            "35" => Some(Self::Symmetric35),
            _ => None,
        }
    }

    pub(super) fn external_limit(self, holdout: bool) -> f64 {
        match self {
            Self::Original | Self::Matched55_35 if holdout => 35.,
            Self::Original | Self::Matched55_35 => LIMIT,
            Self::Symmetric35 => 35.,
        }
    }

    pub(super) fn ride_limit(self, rotor: f64, iq: f64) -> f64 {
        match self {
            Self::Original => LIMIT,
            Self::Matched55_35 if iq * rotor.signum() < 0. => 35.,
            Self::Matched55_35 => 55.,
            Self::Symmetric35 => 35.,
        }
    }

    pub(super) const fn is_symmetric_35(self) -> bool {
        match self {
            Self::Symmetric35 => true,
            Self::Original | Self::Matched55_35 => false,
        }
    }
}

struct Run {
    score: Score,
    rows: Vec<Row>,
}

impl Scenario {
    fn conditions(self, contact_model: bool, fixture: LimitFixture) -> Conditions {
        let contact_model = if contact_model {
            ContactModel::Tire
        } else {
            ContactModel::Legacy
        };
        if self.holdout {
            Conditions {
                speed_m_s: 5.,
                limit_a: fixture.external_limit(true),
                jitter: true,
                contact_model,
                limit_fixture: fixture,
                ..Conditions::default()
            }
        } else {
            Conditions {
                limit_a: fixture.external_limit(false),
                contact_model,
                limit_fixture: fixture,
                ..Conditions::default()
            }
        }
    }

    fn run(self, mode: Mode<'_>, contact_model: bool, fixture: LimitFixture) -> Run {
        let mut rows = Vec::new();
        let conditions = self.conditions(contact_model, fixture);
        let score = trial_with_oracle::<2, 0>(
            self.case,
            self.profile,
            self.terrain.model(self.case),
            2500,
            conditions,
            mode,
            |row| rows.push(row),
        );
        Run { score, rows }
    }
}

struct Measures {
    response: f64,
    effort: f64,
    onset_ms: Option<u32>,
    release_peak_deg: f64,
    jerk: f64,
    tail: f64,
}

impl Run {
    // Keep censored runs in the output, without scoring an incomplete window.
    fn measure(&self, case: Case) -> Option<Measures> {
        if !self.score.is_completed() {
            return None;
        }
        let release = case.release() as usize;
        let input = self.rows.get(START as usize..=release)?;
        let after = self.rows.get(release..release + 500)?;
        let initial = input.first()?.state.speed().as_meters_per_second();
        let speed_change =
            |r: &Row| case.direction * (r.state.speed().as_meters_per_second() - initial);
        let sign = match case.maneuver {
            Maneuver::Accelerate => 1.,
            Maneuver::Brake => -1.,
            Maneuver::Coast | Maneuver::Bump | Maneuver::Probe => 0.,
        };
        let onset_ms = input
            .iter()
            .find(|r| sign * speed_change(r) >= 0.015)
            .map(|r| (r.tick - START) * 2);
        let jerk = self
            .rows
            .windows(2)
            .map(|w| (w[1].accel - w[0].accel).abs() / DT)
            .fold(0., f64::max);
        let sum_sq = self.rows.iter().map(|row| row.ankle.powi(2)).sum::<f64>();
        let n = u32::try_from(self.rows.len()).ok()?;
        Some(Measures {
            effort: (sum_sq / f64::from(n)).sqrt(),
            response: speed_change(input.last()?),
            onset_ms,
            release_peak_deg: after
                .iter()
                .map(|r| r.state.deck().as_degrees().abs())
                .fold(0., f64::max),
            jerk,
            tail: after.last()?.state.speed().as_meters_per_second()
                - after.first()?.state.speed().as_meters_per_second(),
        })
    }

    fn guard(&self, case: Case, reference: &Run) -> String {
        let mut violations = Vec::new();
        let existing = flags(&reference.score, &self.score);
        if !existing.is_empty() {
            violations.push(existing.as_str());
        }
        if let (Some(a), Some(b)) = (self.measure(case), reference.measure(case)) {
            if a.effort > b.effort * 1.05 {
                violations.push("effort");
            }
            if a.jerk > b.jerk * 1.05 {
                violations.push("jerk");
            }
            if (case.maneuver == Maneuver::Accelerate || case.maneuver == Maneuver::Brake)
                && (a.onset_ms.is_none()
                    || b.onset_ms.is_none()
                    || (a.response - b.response).abs() > 0.05 * b.response.abs())
            {
                violations.push("response_miss");
            }
            if case.maneuver == Maneuver::Bump {
                if self.score.peak_deg > 8. {
                    violations.push("bump_pitch");
                }
                match self.score.outcome {
                    RunOutcome::Completed(Settlement::Settled { ms: 0..=750 }) => {}
                    RunOutcome::Completed(Settlement::Settled { .. } | Settlement::Unsettled)
                    | RunOutcome::Exited { .. } => {
                        violations.push("bump_recovery");
                    }
                }
                if self.score.impulse > reference.score.impulse * 0.85 {
                    violations.push("bump_impulse");
                }
            }
        } else {
            violations.push("incomplete");
        }
        if violations.is_empty() {
            "screen_clear".into()
        } else {
            violations.join("|")
        }
    }

    fn fields(&self, case: Case) -> String {
        let mut result = format!(
            "{},{:.6},{}",
            status(&self.score),
            self.score.peak_deg,
            self.score.constrained_ms
        );
        let Some(m) = self.measure(case) else {
            result.push_str(",,,,,,,,");
            return result;
        };
        let onset = m.onset_ms.map_or_else(String::new, |x| x.to_string());
        let settlement = match self.score.outcome {
            RunOutcome::Completed(Settlement::Settled { ms }) => ms.to_string(),
            RunOutcome::Completed(Settlement::Unsettled) | RunOutcome::Exited { .. } => {
                "unsettled".to_string()
            }
        };
        format!(
            "{result},{:.8},{:.8},{onset},{:.6},{:.6},{:.6},{:.6},{settlement}",
            m.response, m.effort, m.jerk, m.release_peak_deg, m.tail, self.score.impulse
        )
    }

    fn contact_fields(&self) -> String {
        let mut samples = self
            .rows
            .iter()
            .filter_map(|row| row.contact.map(|sample| (row.tick, sample)))
            .collect::<Vec<_>>();
        if let Some((tick, sample)) = self.score.final_contact
            && samples
                .last()
                .is_none_or(|(last_tick, _)| tick > *last_tick)
        {
            samples.push((tick, sample));
        }
        let Some((_, final_sample)) = samples.last().copied() else {
            return "0,0,0,,,,,0.000,0.000,unobserved,false,unobserved".into();
        };
        let exit_tick = self.score.exit().map(|(tick, _)| tick);
        let slip_ms = self
            .rows
            .iter()
            .filter(|row| exit_tick != Some(row.tick))
            .filter_map(|row| row.contact)
            .filter(|sample| sample.mode == ContactMode::Slipping)
            .count()
            * 2;
        let airborne_ms = self
            .rows
            .iter()
            .filter(|row| exit_tick != Some(row.tick))
            .filter_map(|row| row.contact)
            .filter(|sample| sample.mode == ContactMode::Airborne)
            .count()
            * 2;
        let mut first_event = None;
        let mut first_lift = None;
        let mut first_touchdown = None;
        let mut recontacts = 0;
        if let Some((tick, sample)) = samples.first()
            && sample.mode != ContactMode::Rolling
        {
            let name = if sample.mode == ContactMode::Slipping {
                "slip"
            } else {
                "airborne"
            };
            first_event = Some((*tick * 2, name));
            if sample.mode == ContactMode::Airborne {
                first_lift = Some(*tick * 2);
            }
        }
        for pair in samples.windows(2) {
            let ((_, before), (tick, after)) = (pair[0], pair[1]);
            if before.mode == ContactMode::Rolling && after.mode == ContactMode::Slipping {
                first_event.get_or_insert((tick * 2, "slip"));
            }
            if before.mode != ContactMode::Airborne && after.mode == ContactMode::Airborne {
                first_event.get_or_insert((tick * 2, "airborne"));
                first_lift.get_or_insert(tick * 2);
            }
            if before.mode == ContactMode::Airborne && after.mode != ContactMode::Airborne {
                recontacts += 1;
                first_touchdown.get_or_insert(tick * 2);
            }
        }
        let peak_gap_mm = samples
            .iter()
            .map(|(_, sample)| sample.gap_m.max(0.0) * 1000.0)
            .fold(0.0, f64::max);
        let peak_slip = samples
            .iter()
            .map(|(_, sample)| (sample.wheel_speed_m_s - sample.axle_speed_m_s).abs())
            .fold(0.0, f64::max);
        let settled = samples
            .iter()
            .rev()
            .take(125)
            .all(|(_, sample)| sample.mode == ContactMode::Rolling && sample.gap_m <= 0.001)
            && samples.len() >= 125;
        let contact_end = match final_sample.mode {
            ContactMode::Slipping => "unresolved_slip",
            ContactMode::Airborne => "unresolved_airborne",
            ContactMode::Rolling if settled => "settled",
            ContactMode::Rolling => "contacted_unsettled",
        };
        let event_name = first_event.map_or_else(String::new, |(_, name)| name.to_string());
        let event_ms = first_event.map_or_else(String::new, |(ms, _)| ms.to_string());
        let lift_ms = first_lift.map_or_else(String::new, |ms| ms.to_string());
        let touchdown_ms = first_touchdown.map_or_else(String::new, |ms| ms.to_string());
        format!(
            "{slip_ms},{airborne_ms},{recontacts},{event_name},{event_ms},{lift_ms},{touchdown_ms},{peak_gap_mm:.3},{peak_slip:.6},{},{settled},{contact_end}",
            final_sample.mode_name()
        )
    }
}

fn compare(
    s: Scenario,
    binary: Option<&str>,
    contact_model: bool,
    fixture: LimitFixture,
    load: Option<(f64, f64)>,
) {
    let case = s.case;
    let key = load.map_or_else(
        || {
            format!(
                "{:?},{:?},{:?},{},{},{}",
                s.profile, case.maneuver, s.terrain, case.direction, case.mass, s.holdout
            )
        },
        |(rider_mass_kg, board_mass_kg)| {
            format!(
                "{:?},{:?},{:?},{direction},{rider_mass_kg},{board_mass_kg},{total_mass_kg},{}",
                s.profile,
                case.maneuver,
                s.terrain,
                s.holdout,
                direction = case.direction,
                total_mass_kg = case.mass,
            )
        },
    );
    let baseline = s.run(Mode::Ride, contact_model, fixture);
    let reference = s.run(Mode::Refloat, contact_model, fixture);
    let trail = s.run(Mode::Trail, contact_model, fixture);
    for (name, run) in [
        ("Keel", &baseline),
        ("RefloatLevel", &reference),
        ("TrailFeel", &trail),
    ] {
        if contact_model {
            println!(
                "{key},{name},{},,,{}",
                run.fields(case),
                run.contact_fields()
            );
        } else {
            println!("{key},{name},{},,", run.fields(case));
        }
    }
    if load.is_some() {
        let transient = s.run(Mode::RideTransient, contact_model, fixture);
        if contact_model {
            println!(
                "{key},KeelTransient,{},,,{}",
                transient.fields(case),
                transient.contact_fields()
            );
        } else {
            println!("{key},KeelTransient,{},,", transient.fields(case));
        }
    }
    let rolling_reference =
        binary.map(|binary| s.run(Mode::RefloatRolling(binary), contact_model, fixture));
    if let Some(run) = &rolling_reference {
        if contact_model {
            println!(
                "{key},RefloatRolling,{},,,{}",
                run.fields(case),
                run.contact_fields()
            );
        } else {
            println!("{key},RefloatRolling,{},,", run.fields(case));
        }
    }
    let refloat_guard = rolling_reference.as_ref().unwrap_or(&reference);
    for variant in Variant::ALL {
        let run = s.run(Mode::Support(variant), contact_model, fixture);
        if contact_model {
            println!(
                "{key},{variant:?},{},{},{},{}",
                run.fields(case),
                run.guard(case, &baseline),
                run.guard(case, refloat_guard),
                run.contact_fields()
            );
        } else {
            println!(
                "{key},{variant:?},{},{},{}",
                run.fields(case),
                run.guard(case, &baseline),
                run.guard(case, refloat_guard)
            );
        }
    }
}

fn scenarios() -> Vec<Scenario> {
    let mut scenarios = Vec::with_capacity(48);
    for profile in [Profile::Original, Profile::Reduced] {
        for (mass, direction, holdout) in [(85., 1., false), (85., -1., false), (97., -1., true)] {
            for (maneuver, terrain) in [
                (Maneuver::Coast, Terrain::Level),
                (Maneuver::Accelerate, Terrain::Level),
                (Maneuver::Brake, Terrain::Level),
                (Maneuver::Bump, Terrain::Level),
                (Maneuver::Coast, Terrain::Uphill),
                (Maneuver::Coast, Terrain::Crest),
                (Maneuver::Accelerate, Terrain::Uphill),
                (Maneuver::Brake, Terrain::Crest),
            ] {
                let case = Case {
                    maneuver,
                    direction,
                    mass,
                    rider_rate_gain: 0.05,
                    ..Case::default()
                };
                scenarios.push(Scenario {
                    case,
                    profile,
                    terrain,
                    holdout,
                });
            }
        }
    }
    scenarios
}

fn load_scenarios() -> Vec<LoadScenario> {
    let board_mass_kg = BoardMechanics::default_fixture().mass().as_kilograms();
    let rider_masses_kg = [97. - board_mass_kg, 97., 113.];
    let mut scenarios = Vec::with_capacity(24);
    for profile in [Profile::Original, Profile::Reduced] {
        for rider_mass_kg in rider_masses_kg {
            let total_mass_kg = rider_mass_kg + board_mass_kg;
            for direction in [1., -1.] {
                for (maneuver, terrain) in [
                    (Maneuver::Accelerate, Terrain::Uphill),
                    (Maneuver::Brake, Terrain::Crest),
                ] {
                    scenarios.push(LoadScenario {
                        scenario: Scenario {
                            case: Case {
                                maneuver,
                                direction,
                                mass: total_mass_kg,
                                rider_rate_gain: 0.05,
                                ..Case::default()
                            },
                            profile,
                            terrain,
                            holdout: true,
                        },
                        rider_mass_kg,
                        board_mass_kg,
                    });
                }
            }
        }
    }
    scenarios
}

pub(super) fn report(binary: Option<&str>) {
    report_with_contact(binary, false, LimitFixture::Original);
}

pub(super) fn report_contact(binary: &str, fixture: LimitFixture) {
    report_with_contact(Some(binary), true, fixture);
}

pub(super) fn report_loads(binary: &str, fixture: LimitFixture) {
    println!(
        "policy,maneuver,terrain,direction,rider_kg,board_kg,total_kg,holdout,variant,status,peak_deg,constrained_ms,delta_speed_mps,rms_ankle_nm,onset_ms,peak_jerk_mps3,release_peak_deg,release_speed_drift_mps,release_impulse_ns,settle_ms,vs_keel,vs_refloat,slip_ms,airborne_ms,recontacts,first_event,first_event_ms,first_lift_ms,first_touchdown_ms,peak_gap_mm,peak_slip_mps,final_contact_mode,contact_settled,contact_end"
    );
    for load in load_scenarios() {
        compare(
            load.scenario,
            Some(binary),
            true,
            fixture,
            Some((load.rider_mass_kg, load.board_mass_kg)),
        );
    }
}

fn report_with_contact(binary: Option<&str>, contact_model: bool, fixture: LimitFixture) {
    let header = "policy,maneuver,terrain,direction,mass_kg,holdout,variant,status,peak_deg,constrained_ms,delta_speed_mps,rms_ankle_nm,onset_ms,peak_jerk_mps3,release_peak_deg,release_speed_drift_mps,release_impulse_ns,settle_ms,vs_keel,vs_refloat";
    if contact_model {
        println!(
            "{header},slip_ms,airborne_ms,recontacts,first_event,first_event_ms,first_lift_ms,first_touchdown_ms,peak_gap_mm,peak_slip_mps,final_contact_mode,contact_settled,contact_end"
        );
    } else {
        println!("{header}");
    }
    for scenario in scenarios() {
        compare(scenario, binary, contact_model, fixture, None);
    }
}
