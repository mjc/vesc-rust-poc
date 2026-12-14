//! Host-only comparisons of dynamic stiffness at the deck.
use super::{
    Case, DT, Maneuver, Mode, Model, Row, START, Score,
    momentum::{Policy, Stress},
    riders::Profile,
    status,
    terrain::Terrain,
    trial_on,
};
use std::fmt::Write;

#[cfg(test)]
mod tests;

#[derive(Debug, Clone, Copy)]
pub(super) enum Law {
    Yield,
    Lagged,
    Short,
    Inertia,
    Damping,
}

#[derive(Default)]
pub(super) struct Filter(f64);

impl Filter {
    // One state per run, initialized at the equilibrium before the stimulus.
    // Apply the current sample to the interval *after* its acquisition.
    fn low_pass(&mut self, input: f64, tau: f64) -> f64 {
        let previous = self.0;
        self.0 += -(-DT / tau).exp_m1() * (input - self.0);
        previous
    }

    pub(super) fn torque(&mut self, law: Law, pitch: f64, rate: f64) -> f64 {
        const INERTIA: f64 = 0.25; // kg m²
        const TAU: f64 = 0.020; // seconds
        let torque = match law {
            Law::Damping => 512. * pitch + (INERTIA / TAU) * rate,
            Law::Yield => 120. * pitch,
            Law::Short => 120. * pitch + 392. * self.low_pass(pitch, 0.040),
            Law::Lagged => 120. * pitch + 392. * self.low_pass(pitch, 0.5),
            Law::Inertia => {
                // Filtered angular acceleration, without differencing the gyro.
                let accel = (rate - self.low_pass(rate, TAU)) / TAU;
                512. * pitch + INERTIA * accel
            }
        };
        torque + 27.2 * rate
    }
}

const TICKS: u32 = 2500;

struct Response {
    delta_speed: f64,
    absolute: f64,
    signed: f64,
    effort: f64,
}

// Scoring only. The projection is along the constant slope at release.
// For a rise or dip this is evaluated after leaving the feature.
fn along_track(model: Model, row: Row) -> f64 {
    let s = row.state;
    s.speed
        + model.rider_mass * model.height / model.mass
            * (s.rider + model.grade).cos()
            * s.rider_rate
}

// The no-request run uses an independent plant with the same initial
// conditions. A grade can drive both trajectories before the rider acts.
fn paired(model: Model, actual: &[Row], coast: &[Row], release: u32) -> Option<Response> {
    let stop = release.checked_add(500)? as usize;
    let split = release as usize;
    if release <= START || actual.len().min(coast.len()) < stop {
        return None;
    }
    let delta_speed = along_track(model, actual[split]) - along_track(model, coast[split]);
    let squares: f64 = actual[START as usize..split]
        .iter()
        .zip(&coast[START as usize..split])
        .map(|(a, b)| (a.ankle - b.ankle).powi(2))
        .sum();
    let mut absolute = 0.;
    let mut signed = 0.;
    for (a, b) in actual[split..stop].iter().zip(&coast[split..stop]) {
        let impulse = model.mass * (a.accel - b.accel) * DT;
        absolute += impulse.abs();
        signed += impulse;
    }
    Some(Response {
        delta_speed,
        absolute,
        signed,
        effort: (squares / f64::from(release - START)).sqrt(),
    })
}

struct Trace {
    score: Score,
    rows: Vec<Row>,
}

impl Trace {
    fn final_acceleration(&self) -> f64 {
        let tail = &self.rows[self.rows.len() - 250..];
        tail.iter().map(|r| r.accel).sum::<f64>() / 250.
    }

    fn run<const R: usize>(case: Case, mode: Mode, profile: Profile, model: Model) -> Self {
        let end = case.end().max(TICKS);
        let mut rows = Vec::with_capacity(end as usize);
        let score = trial_on::<2, R>(case, mode, profile, model, end, |r| rows.push(r));
        Self { score, rows }
    }

    fn release(&self, case: Case, model: Model) -> Option<u32> {
        if let Some(feature) = model.feature {
            let end = case.direction * feature.center + feature.length / 2.;
            return self
                .rows
                .iter()
                .find(|r| case.direction * r.state.x >= end)
                .map(|r| r.tick);
        }
        (case.maneuver != Maneuver::Coast).then(|| case.release())
    }

    fn outcome(&self, case: Case, model: Model, coast: Option<&Self>) -> String {
        let release = self.release(case, model);
        let crossing = release
            .filter(|t| (*t as usize) < self.rows.len())
            .map_or_else(String::new, |t| (2 * t).to_string());
        let mut result = format!(
            "{},{:.8},{:.8},{},{crossing}",
            status(&self.score),
            self.score.peak_deg,
            self.score.rms_a,
            self.score.constrained_ms
        );
        if self.score.exit.is_some() {
            result.push_str(",,,,,,,,,,,");
            return result;
        }
        let tail = &self.rows[self.rows.len() - 250..];
        let angle = |r: &Row| case.direction * r.state.deck.to_degrees();
        let mean = tail.iter().map(angle).sum::<f64>() / 250.;
        let min = tail.iter().map(angle).fold(f64::INFINITY, f64::min);
        let max = tail.iter().map(angle).fold(f64::NEG_INFINITY, f64::max);
        let peak_rate = tail
            .iter()
            .map(|r| r.state.deck_rate.to_degrees().abs())
            .fold(0., f64::max);
        let work: f64 = self
            .rows
            .iter()
            .map(|r| (r.ankle * (r.state.rider_rate - r.state.deck_rate)).abs() * DT)
            .sum();
        let mut steady = String::new();
        if let Some(start) = release {
            let last = self.rows.iter().rev().find(|r| {
                r.state.deck.to_degrees().abs() > 1. || r.state.deck_rate.to_degrees().abs() > 5.
            });
            let tick = start.max(last.map_or(0, |r| r.tick + 1));
            if tick + 125 <= case.end().max(TICKS) {
                steady = (2 * (tick - start)).to_string();
            }
        }
        write!(
            result,
            ",{mean:.8},{:.8},{peak_rate:.8},{work:.8},{steady}",
            max - min
        )
        .unwrap();
        let response = coast
            .filter(|c| c.score.exit.is_none())
            .and_then(|c| paired(model, &self.rows, &c.rows, release?));
        if let Some(v) = response {
            write!(
                result,
                ",{:.8},{:.8},{:.8},{:.8}",
                case.direction * v.delta_speed,
                v.effort,
                case.direction * v.signed,
                v.absolute
            )
            .unwrap();
        } else {
            result.push_str(",,,,");
        }
        write!(
            result,
            ",{:.8},{:.8}",
            case.direction * self.score.delta_speed,
            case.direction * self.final_acceleration()
        )
        .unwrap();
        result
    }
}

#[derive(Clone, Copy)]
pub(super) struct Forward {
    rider: f64,
    board: f64,
    height: f64,
    radius: f64,
}

impl Forward {
    pub(super) fn parse(args: [&str; 4]) -> Option<Self> {
        let [Some(rider), Some(board), Some(height), Some(radius)] =
            args.map(|v| v.parse::<f64>().ok().filter(|x| x.is_finite() && *x > 0.))
        else {
            return None;
        };
        let total = rider + board;
        (total.is_finite() && total > rider && total > board).then_some(Self {
            rider,
            board,
            height,
            radius,
        })
    }

    fn case(self) -> Case {
        Case {
            mass: self.rider + self.board,
            direction: 1.,
            maneuver: Maneuver::Coast,
            ..Case::default()
        }
    }

    fn model(self, terrain: Terrain, case: Case) -> Model {
        Model {
            rider_mass: self.rider,
            height: self.height,
            radius: self.radius,
            ..terrain.model(case)
        }
    }

    pub(super) fn report(self) {
        println!("{HEADER},rider_kg,board_kg,com_height_m,radius_m,peak_shift_m");
        sweep_riders(self.case(), Some(self));
    }
}

fn sweep<const R: usize>(case: Case, setup: Option<Forward>) {
    for profile in [Profile::Original, Profile::Reduced] {
        for (name, mode) in [
            ("Predictive", Mode::Predictive),
            ("Coupled", Mode::Coupled),
            ("Refloat", Mode::Refloat),
            ("Fixed", Mode::Keel),
            ("Yield", Mode::Impedance(Law::Yield)),
            ("Lagged", Mode::Impedance(Law::Lagged)),
            ("Short", Mode::Impedance(Law::Short)),
            ("Inertia", Mode::Impedance(Law::Inertia)),
            ("Damping", Mode::Impedance(Law::Damping)),
            ("Rotor", Mode::Study(Policy::Rotor, Stress::Clean)),
            ("Support", Mode::Study(Policy::Support, Stress::Clean)),
        ] {
            let key = format!(
                "{},{},{},{},{profile:?},{name}",
                case.mass,
                case.direction,
                R * 2,
                case.rider_rate_gain
            );
            let mut level = None;
            for terrain in [
                Terrain::Level,
                Terrain::Uphill,
                Terrain::Downhill,
                Terrain::Rise,
                Terrain::Dip,
                Terrain::Crest,
            ] {
                let model = match setup {
                    Some(inputs) => inputs.model(terrain, case),
                    None => terrain.model(case),
                };
                let emit = |run: &Trace, active: Case, reference: Option<&Trace>| {
                    let mut fields = run.outcome(active, model, reference);
                    if let Some(inputs) = setup {
                        write!(
                            fields,
                            ",{},{},{},{},{:.8}",
                            model.rider_mass,
                            inputs.board,
                            model.height,
                            model.radius,
                            run.score.peak_shift
                        )
                        .unwrap();
                    }
                    println!("{key},{terrain:?},{:?},{fields}", active.maneuver);
                };
                let coast = Trace::run::<R>(case, mode, profile, model);
                let reference = if model.feature.is_some() {
                    level.as_ref()
                } else {
                    None
                };
                emit(&coast, case, reference);
                if model.feature.is_some() {
                    continue;
                }
                for maneuver in [
                    Maneuver::Accelerate,
                    Maneuver::Brake,
                    Maneuver::Bump,
                    Maneuver::Probe,
                ] {
                    if model.grade.abs() > 0. && matches_maneuver_for_grade(maneuver) {
                        continue;
                    }
                    let active = Case { maneuver, ..case };
                    let run = Trace::run::<R>(active, mode, profile, model);
                    emit(&run, active, Some(&coast));
                }
                if let Terrain::Level = terrain {
                    level = Some(coast);
                }
            }
        }
    }
}

fn matches_maneuver_for_grade(maneuver: Maneuver) -> bool {
    match maneuver {
        Maneuver::Bump | Maneuver::Probe => true,
        Maneuver::Coast | Maneuver::Accelerate | Maneuver::Brake => false,
    }
}

const HEADER: &str = "mass_kg,direction,rider_ms,rider_rate_gain_s,profile,controller,terrain,maneuver,status,peak_deck_deg,rms_a,limit_ms,release_ms,final_mean_deg,final_range_deg,final_peak_rate_deg_s,ankle_abs_work_j,settle_ms,paired_com_dv_mps,paired_ankle_rms_nm,paired_signed_ns,paired_abs_ns,final_axle_dv_mps,final_mean_accel_mps2";

fn sweep_riders(mut case: Case, setup: Option<Forward>) {
    for gain in [0.05, 0.1, 0.2, 0.4] {
        case.rider_rate_gain = gain;
        sweep::<0>(case, setup);
        sweep::<10>(case, setup);
        sweep::<20>(case, setup);
        sweep::<40>(case, setup);
    }
}

pub(super) fn report() {
    println!("{HEADER}");
    for mass in [55., 85., 115.] {
        for direction in [1., -1.] {
            sweep_riders(
                Case {
                    mass,
                    direction,
                    maneuver: Maneuver::Coast,
                    ..Case::default()
                },
                None,
            );
        }
    }
}
