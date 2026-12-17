//! Host-only support shaping around the existing ride command.
use super::{
    Case, Conditions, DT, Maneuver, Mode, Row, RunOutcome, START, Score, Settlement, flags,
    riders::Profile, status, terrain::Terrain, trial_with_oracle,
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

struct Run {
    score: Score,
    rows: Vec<Row>,
}

impl Scenario {
    fn run(self, mode: Mode, binary: Option<&str>) -> Run {
        let mut rows = Vec::new();
        let conditions = if self.holdout {
            Conditions {
                speed_m_s: 5.,
                limit_a: 35.,
                jitter: true,
                ..Conditions::default()
            }
        } else {
            Conditions::default()
        };
        let score = trial_with_oracle::<2, 0>(
            self.case,
            self.profile,
            self.terrain.model(self.case),
            2500,
            conditions,
            (mode, binary),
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
            _ => 0.,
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
            if matches!(case.maneuver, Maneuver::Accelerate | Maneuver::Brake)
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
                if !matches!(
                    self.score.outcome,
                    RunOutcome::Completed(Settlement::Settled { ms: 0..=750 })
                ) {
                    violations.push("bump_recovery");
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
            _ => "unsettled".to_string(),
        };
        format!(
            "{result},{:.8},{:.8},{onset},{:.6},{:.6},{:.6},{:.6},{settlement}",
            m.response, m.effort, m.jerk, m.release_peak_deg, m.tail, self.score.impulse
        )
    }
}

fn compare(s: Scenario, binary: Option<&str>) {
    let case = s.case;
    let key = format!(
        "{:?},{:?},{:?},{},{},{}",
        s.profile, case.maneuver, s.terrain, case.direction, case.mass, s.holdout
    );
    let baseline = s.run(Mode::Ride, None);
    let reference = s.run(Mode::Refloat, None);
    let trail = s.run(Mode::Trail, None);
    for (name, run) in [
        ("Keel", &baseline),
        ("RefloatLevel", &reference),
        ("TrailFeel", &trail),
    ] {
        println!("{key},{name},{},,", run.fields(case));
    }
    let rolling_reference = binary.map(|binary| s.run(Mode::RefloatRolling, Some(binary)));
    if let Some(run) = &rolling_reference {
        println!("{key},RefloatRolling,{},,", run.fields(case));
    }
    let refloat_guard = rolling_reference.as_ref().unwrap_or(&reference);
    for variant in Variant::ALL {
        let run = s.run(Mode::Support(variant), None);
        println!(
            "{key},{variant:?},{},{},{}",
            run.fields(case),
            run.guard(case, &baseline),
            run.guard(case, refloat_guard)
        );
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

pub(super) fn report(binary: Option<&str>) {
    println!(
        "policy,maneuver,terrain,direction,mass_kg,holdout,variant,status,peak_deg,constrained_ms,delta_speed_mps,rms_ankle_nm,onset_ms,peak_jerk_mps3,release_peak_deg,release_speed_drift_mps,release_impulse_ns,settle_ms,vs_keel,vs_refloat"
    );
    for scenario in scenarios() {
        compare(scenario, binary);
    }
}
