//! Host-only comparisons of dynamic stiffness at the deck.
use super::{
    Case, DT, Maneuver, Mode, Plant, Row, RunOutcome, START, Score,
    momentum::{Policy, Stress},
    riders::Profile,
    status,
    terrain::Terrain,
    trial_on,
};
use keel_sim::{
    BoardMechanics, RiderMechanics,
    units::{Distance, Mass},
};
use std::fmt::Write;
use std::ops::RangeInclusive;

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
fn along_track(plant: Plant, row: Row) -> f64 {
    let s = row.state;
    let grade = plant.terrain().grade().nominal_grade().angle();
    s.speed().as_meters_per_second()
        + plant.rider().lever_arm_kg_m() / plant.total_mass().as_kilograms()
            * (s.rider() + grade).cos()
            * s.rider_rate().as_radians_per_second()
}

// The no-request run uses an independent plant with the same initial
// conditions. A grade can drive both trajectories before the rider acts.
fn paired(plant: Plant, actual: &[Row], coast: &[Row], release: u32) -> Option<Response> {
    let stop = release.checked_add(500)? as usize;
    let split = release as usize;
    if release <= START || actual.len().min(coast.len()) < stop {
        return None;
    }
    let delta_speed = along_track(plant, actual[split]) - along_track(plant, coast[split]);
    let squares: f64 = actual[START as usize..split]
        .iter()
        .zip(&coast[START as usize..split])
        .map(|(a, b)| (a.ankle - b.ankle).powi(2))
        .sum();
    let mass = plant.total_mass().as_kilograms();
    let mut absolute = 0.;
    let mut signed = 0.;
    for (a, b) in actual[split..stop].iter().zip(&coast[split..stop]) {
        let impulse = mass * (a.accel - b.accel) * DT;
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

    fn run<const R: usize>(case: Case, mode: Mode<'_>, profile: Profile, plant: Plant) -> Self {
        let end = case.end().max(TICKS);
        let mut rows = Vec::with_capacity(end as usize);
        let score = trial_on::<2, R>(case, mode, profile, plant, end, |r| rows.push(r));
        Self { score, rows }
    }

    fn release(&self, case: Case, plant: Plant) -> Option<u32> {
        if let Some(feature) = plant.terrain().feature() {
            let end =
                case.direction * feature.center().as_meters() + feature.length().as_meters() / 2.;
            return self
                .rows
                .iter()
                .find(|r| case.direction * r.state.position().as_meters() >= end)
                .map(|r| r.tick);
        }
        (case.maneuver != Maneuver::Coast).then(|| case.release())
    }

    fn outcome(&self, case: Case, plant: Plant, coast: Option<&Self>) -> String {
        let release = self.release(case, plant);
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
        match self.score.outcome {
            RunOutcome::Exited { .. } => result.push_str(",,,,,,,,,,,"),
            RunOutcome::Completed(_) => {
                let tail = &self.rows[self.rows.len() - 250..];
                let angle = |r: &Row| case.direction * r.state.deck().as_degrees();
                let mean = tail.iter().map(angle).sum::<f64>() / 250.;
                let min = tail.iter().map(angle).fold(f64::INFINITY, f64::min);
                let max = tail.iter().map(angle).fold(f64::NEG_INFINITY, f64::max);
                let peak_rate = tail
                    .iter()
                    .map(|r| r.state.deck_rate().as_degrees_per_second().abs())
                    .fold(0., f64::max);
                let work: f64 = self
                    .rows
                    .iter()
                    .map(|r| {
                        (r.ankle
                            * (r.state.rider_rate() - r.state.deck_rate()).as_radians_per_second())
                        .abs()
                            * DT
                    })
                    .sum();
                let mut steady = String::new();
                if let Some(start) = release {
                    let last = self.rows.iter().rev().find(|r| {
                        r.state.deck().as_degrees().abs() > 1.
                            || r.state.deck_rate().as_degrees_per_second().abs() > 5.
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
                    .filter(|c| c.score.is_completed())
                    .and_then(|c| paired(plant, &self.rows, &c.rows, release?));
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
            }
        }
        result
    }
}

#[derive(Clone, Copy)]
pub(super) struct ForwardSetup {
    rider: f64,
    board: f64,
    height: f64,
    radius: f64,
}

impl ForwardSetup {
    const RIDER_RANGE: RangeInclusive<f64> = 1.0..=500.0;
    const BOARD_RANGE: RangeInclusive<f64> = 1.0..=100.0;
    const HEIGHT_RANGE: RangeInclusive<f64> = 0.1..=3.0;
    const RADIUS_RANGE: RangeInclusive<f64> = 0.05..=1.0;

    fn parse_field(raw: &str, range: &RangeInclusive<f64>, field: &str) -> Result<f64, String> {
        raw.parse::<f64>()
            .ok()
            .filter(|value| value.is_finite() && range.contains(value))
            .ok_or_else(|| format!("expected {field} in {range:?}, got {raw}"))
    }

    pub(super) fn parse(args: [&str; 4]) -> Result<Self, String> {
        let [rider, board, height, radius] = args;
        let rider = Self::parse_field(rider, &Self::RIDER_RANGE, "rider mass")?;
        let board = Self::parse_field(board, &Self::BOARD_RANGE, "board mass")?;
        let height = Self::parse_field(height, &Self::HEIGHT_RANGE, "COM height")?;
        let radius = Self::parse_field(radius, &Self::RADIUS_RANGE, "rolling radius")?;
        Ok(Self {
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

    fn plant(self, terrain: Terrain, case: Case) -> Plant {
        let board = BoardMechanics::default_fixture()
            .try_with_mass(Mass::from_kilograms(self.board))
            .and_then(|board| board.try_with_radius(Distance::from_meters(self.radius)))
            .expect("valid forward board mechanics");
        let rider = RiderMechanics::default_fixture()
            .try_with_mass(Mass::from_kilograms(self.rider))
            .and_then(|rider| rider.try_with_height(Distance::from_meters(self.height)))
            .expect("valid forward rider mechanics");
        Plant::new(board, rider, terrain.profile(case.direction))
    }

    pub(super) fn report(self) {
        println!("{HEADER},rider_kg,board_kg,com_height_m,radius_m,peak_shift_m");
        sweep_riders(self.case(), Some(self));
    }
}

fn sweep<const R: usize>(case: Case, setup: Option<ForwardSetup>) {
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
                let plant = match setup {
                    Some(inputs) => inputs.plant(terrain, case),
                    None => terrain.model(case),
                };
                let emit = |run: &Trace, active: Case, reference: Option<&Trace>| {
                    let mut fields = run.outcome(active, plant, reference);
                    if let Some(inputs) = setup {
                        write!(
                            fields,
                            ",{},{},{},{},{:.8}",
                            plant.rider().mass().as_kilograms(),
                            inputs.board,
                            plant.rider().height().as_meters(),
                            plant.board().radius().as_meters(),
                            run.score.peak_shift
                        )
                        .unwrap();
                    }
                    println!("{key},{terrain:?},{:?},{fields}", active.maneuver);
                };
                let coast = Trace::run::<R>(case, mode, profile, plant);
                let reference = if plant.terrain().feature().is_some() {
                    level.as_ref()
                } else {
                    None
                };
                emit(&coast, case, reference);
                if plant.terrain().feature().is_some() {
                    continue;
                }
                for maneuver in [
                    Maneuver::Accelerate,
                    Maneuver::Brake,
                    Maneuver::Bump,
                    Maneuver::Probe,
                ] {
                    if !plant.terrain().grade().nominal_grade().angle().is_zero()
                        && matches_maneuver_for_grade(maneuver)
                    {
                        continue;
                    }
                    let active = Case { maneuver, ..case };
                    let run = Trace::run::<R>(active, mode, profile, plant);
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

fn sweep_riders(mut case: Case, setup: Option<ForwardSetup>) {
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
