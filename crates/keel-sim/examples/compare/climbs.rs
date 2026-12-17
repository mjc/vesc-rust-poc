//! Find a mechanically consistent history for an established climb.
//! Only the fixture knows the slope and the rider's equilibrium posture.
use keel_sim::{
    FrictionLimit, GRAVITY, GradeAngle, GradeEntry, GradeProfile, Plant, PlantState,
    TerrainProfile, TimeStep,
    timing::{CurrentAuthority, FiniteCurrent, MotorLag},
    units::{Angle, AngularVelocity, Current, Distance, Seconds, Speed, Torque},
};

use super::{CRUISE, Case, DT, Exit, Experiment, KT, LIMIT, Mode};
#[derive(Clone, Copy, Debug)]
struct Trim<'a> {
    mode: Mode<'a>,
    pitch: f64,
    lean: f64,
    ankle: f64,
    iq: f64,
}

impl<'a> Trim<'a> {
    // At constant speed the motor supplies the gravity load at the rim.
    // Invert only the steady *measured* response to find the deck angle.
    // Reject a missing or discontinuous root rather than assuming one.
    fn solve(case: Case, mode: Mode<'a>, plant: Plant) -> Option<Self> {
        let grade = plant.terrain().grade().nominal_grade();
        let torque = plant.total_mass().as_kilograms()
            * GRAVITY.as_meters_per_second_squared()
            * plant.board().radius().as_meters()
            * grade.sin();
        let iq = torque / KT;
        let lean = (torque
            / (plant.rider().mass().as_kilograms()
                * GRAVITY.as_meters_per_second_squared()
                * plant.rider().height().as_meters()))
        .asin();
        let limit = 15_f64.to_radians();
        if !(iq.abs() < LIMIT && lean.abs() < limit) {
            return None;
        }
        let error = |pitch| {
            let mut rig = Experiment::<2, 0> {
                delivered_mean: iq,
                ..Experiment::default()
            };
            let state = PlantState::try_new(
                Distance::ZERO,
                Speed::from_meters_per_second(case.direction * CRUISE),
                Angle::from_radians(pitch),
                AngularVelocity::ZERO,
                Angle::ZERO,
                AngularVelocity::ZERO,
            )
            .expect("valid trim state");
            let mut request = 0.;
            for t in 0..HISTORY {
                request = rig.command(t, state, plant, mode)?;
            }
            Some(request - iq)
        };
        let (mut lo, mut hi) = (-limit, limit);
        if error(lo)? > 0. || error(hi)? < 0. {
            return None;
        }
        for _ in 0..48 {
            let mid = lo.midpoint(hi);
            if error(mid)? < 0. {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let pitch = lo.midpoint(hi);
        if !(error(pitch)?.abs() < 1e-8 && pitch.abs() < limit) {
            return None;
        }
        Some(Self {
            mode,
            pitch,
            lean,
            ankle: plant.rider().stiffness().as_newton_meters_per_radian() * (lean - pitch)
                - torque,
            iq,
        })
    }

    fn state(self, case: Case) -> PlantState {
        PlantState::try_new(
            Distance::ZERO,
            Speed::from_meters_per_second(case.direction * CRUISE),
            Angle::from_radians(self.pitch),
            AngularVelocity::ZERO,
            Angle::from_radians(self.lean),
            AngularVelocity::ZERO,
        )
        .expect("valid trim state")
    }

    fn initialize<const R: usize>(self, case: Case, plant: Plant) -> Option<Experiment<2, R>> {
        let mut rig = Experiment::<2, R> {
            delivered_mean: self.iq,
            ..Experiment::default()
        };
        let state = self.state(case);
        let dt = TimeStep::try_new(Seconds::from_seconds(DT)).expect("valid timestep");
        let lag = MotorLag::try_new(Seconds::from_seconds(DT)).expect("valid motor lag");
        let authority =
            CurrentAuthority::symmetric(Current::from_amps(LIMIT)).expect("valid authority");
        let request = FiniteCurrent::try_new(Current::from_amps(self.iq)).expect("valid current");
        for t in 0..HISTORY {
            // Store deviation from the desired posture, already zero.
            rig.body.sample(t, Some((0., 0.)));
            rig.command(t, state, plant, self.mode)?;
            rig.motor.advance(request, authority, dt, lag);
        }
        Some(rig)
    }
}

// Long enough to fill every delayed channel. Only measured pitch, gyro,
// rotor and interval current reach the controller while filling it.
const HISTORY: u32 = 256;

#[derive(Clone, Copy, Debug)]
enum Approach {
    Established,
    Entry,
}

const LEAD: u32 = 500;
const END: u32 = 2500;

struct Run {
    rows: Vec<super::Row>,
    exit: Option<(u32, Exit)>,
}

impl Run {
    fn simulate<const R: usize>(
        case: Case,
        mut plant: Plant,
        profile: super::riders::Profile,
        approach: Approach,
        trim: Trim,
    ) -> Self {
        use super::{Row, riders::Rider};
        let initial = match approach {
            Approach::Established => trim,
            Approach::Entry => {
                let entry = GradeEntry::try_new(Distance::from_meters(CRUISE * case.direction))
                    .expect("valid grade entry");
                let grade = plant.terrain().grade().nominal_grade();
                plant = plant.with_terrain(TerrainProfile::from_grade(GradeProfile::ramped(
                    grade, entry,
                )));
                Trim {
                    mode: trim.mode,
                    pitch: 0.,
                    lean: 0.,
                    ankle: 0.,
                    iq: 0.,
                }
            }
        };
        let mut state = initial.state(case);
        let mut run = Self {
            rows: Vec::with_capacity(END as usize),
            exit: None,
        };
        let Some(mut rig) = initial.initialize::<R>(case, plant) else {
            run.exit = Some((0, Exit::Invalid));
            return run;
        };
        let mut rider = Rider::new(profile);
        let dt = TimeStep::try_new(Seconds::from_seconds(DT)).expect("valid timestep");
        let friction_limit = FrictionLimit::try_new(0.8).expect("valid friction limit");
        for tick in 0..END {
            let now = tick + HISTORY;
            // For entry the rider anticipates a one-second change in
            // posture at cruise. Tracking is based on delayed body state.
            let weight = match approach {
                Approach::Established => 1.,
                Approach::Entry => {
                    let u = (f64::from(tick) / f64::from(LEAD)).min(1.);
                    u * u * (3. - 2. * u)
                }
            };
            let body = rig
                .body
                .sample(
                    now,
                    Some((
                        state.rider().as_radians() - weight * trim.lean,
                        state.rider_rate().as_radians_per_second(),
                    )),
                )
                .unwrap();
            let loads = rider.loads(case, tick.saturating_sub(LEAD), body.value, plant);
            let loads = loads
                .try_with_ankle(Torque::from_newton_meters(
                    loads.ankle().as_newton_meters() + weight * trim.ankle,
                ))
                .expect("valid ankle torque");
            let Some(request) = rig.command(now, state, plant, trim.mode) else {
                run.exit = Some((tick, Exit::Invalid));
                break;
            };
            let Some(delivered) = rig.apply(request) else {
                run.exit = Some((tick, Exit::Invalid));
                break;
            };
            let Ok(loads) =
                loads.try_with_motor(Torque::from_newton_meters(KT * delivered.mean().as_amps()))
            else {
                run.exit = Some((tick, Exit::Invalid));
                break;
            };
            let Ok(response) = plant.evaluate(state, loads) else {
                run.exit = Some((tick, Exit::Invalid));
                break;
            };
            run.rows.push(Row {
                tick,
                state,
                request,
                current: delivered.mean().as_amps(),
                ankle: loads.ankle().as_newton_meters(),
                force: loads.force().as_newtons(),
                accel: response.axle().as_meters_per_second_squared(),
                contact: None,
            });
            if let Err(exit) = response.check_envelope(state, friction_limit) {
                run.exit = Some((tick, exit.into()));
                break;
            }
            let Ok(next) = plant.step(state, loads, dt) else {
                run.exit = Some((tick, Exit::Invalid));
                break;
            };
            state = next;
        }
        run
    }

    fn metrics(&self, c: Case, trim: Trim, coast: &Self) -> String {
        let mut peak = 0_f64;
        for r in &self.rows {
            peak = peak.max(r.state.deck().abs().as_degrees());
        }
        if let Some((tick, reason)) = self.exit {
            return format!("{reason:?}@{}ms,{peak:.8},,,,,,,", tick * 2);
        }
        let tail = &self.rows[self.rows.len() - 250..];
        let final_dv =
            c.direction * tail.last().unwrap().state.speed().as_meters_per_second() - CRUISE;
        let accel = c.direction * tail.iter().map(|r| r.accel).sum::<f64>() / 250.;
        let mean = c.direction
            * tail
                .iter()
                .map(|r| r.state.deck().as_degrees())
                .sum::<f64>()
            / 250.;
        let swing = tail
            .iter()
            .map(|r| r.state.deck().as_degrees())
            .fold(f64::NEG_INFINITY, f64::max)
            - tail
                .iter()
                .map(|r| r.state.deck().as_degrees())
                .fold(f64::INFINITY, f64::min);
        let prefix = format!("complete,{peak:.8},{final_dv:.8},{accel:.8},{mean:.8},{swing:.8}");
        if coast.exit.is_some() {
            return format!("{prefix},,,");
        }
        let start = (LEAD + super::START) as usize;
        let release = (LEAD + c.release()) as usize;
        let response = c.direction
            * (self.rows[release].state.speed().as_meters_per_second()
                - coast.rows[release].state.speed().as_meters_per_second());
        let effort = (self.rows[start..release]
            .iter()
            .map(|r| (r.ankle - trim.ankle).powi(2))
            .sum::<f64>()
            / f64::from(c.release() - super::START))
        .sqrt();
        let work: f64 = self.rows[start..release + 500]
            .iter()
            .map(|r| {
                ((r.ankle - trim.ankle)
                    * (r.state.rider_rate() - r.state.deck_rate()).as_radians_per_second())
                .abs()
                    * DT
            })
            .sum();
        format!("{prefix},{response:.8},{effort:.8},{work:.8}")
    }
}

fn compare<const R: usize>(case: Case, plant: Plant, trim: Trim, prefix: &str) {
    use super::{Maneuver, riders::Profile};
    for profile in [Profile::Original, Profile::Reduced] {
        for approach in [Approach::Established, Approach::Entry] {
            let coast = Run::simulate::<R>(case, plant, profile, approach, trim);
            let key = format!(
                "{prefix}{},{},{:.2},{},{},{profile:?},{approach:?},{:.8},{:.8},{:.8},{:.8}",
                case.mass,
                case.direction,
                plant
                    .terrain()
                    .grade()
                    .nominal_grade()
                    .angle()
                    .as_radians()
                    .tan()
                    * case.direction,
                R * 2,
                case.rider_rate_gain,
                case.direction * trim.pitch.to_degrees(),
                case.direction * trim.lean.to_degrees(),
                case.direction * trim.ankle,
                case.direction * trim.iq * KT
            );
            println!("{key},Coast,{}", coast.metrics(case, trim, &coast));
            for maneuver in [Maneuver::Bump, Maneuver::Accelerate, Maneuver::Brake] {
                let active = Case { maneuver, ..case };
                let run = Run::simulate::<R>(active, plant, profile, approach, trim);
                println!("{key},{maneuver:?},{}", run.metrics(active, trim, &coast));
            }
        }
    }
}

pub(super) fn report(paired: bool) {
    let controllers: &[(Mode<'_>, &str)] = if paired {
        &[
            (Mode::Predictive, "Predictive,"),
            (Mode::Coupled, "Coupled,"),
        ]
    } else {
        &[(Mode::Predictive, "")]
    };
    if paired {
        print!("controller,");
    }
    println!(
        "mass_kg,direction,grade,rider_ms,rider_rate_gain_s,profile,approach,trim_pitch_deg,trim_lean_deg,trim_ankle_nm,trim_motor_nm,maneuver,status,peak_deck_deg,final_dv_mps,final_accel_mps2,final_mean_deg,final_range_deg,paired_axle_dv_mps,ankle_rms_above_trim_nm,ankle_work_above_trim_j"
    );
    for mass in [55., 85., 115.] {
        for direction in [1., -1.] {
            let c = Case {
                direction,
                mass,
                maneuver: super::Maneuver::Coast,
                ..Case::default()
            };
            for grade in [-0.05_f64, 0.05] {
                let grade_angle =
                    GradeAngle::try_new(Angle::from_radians(direction * grade.atan()))
                        .expect("valid grade angle");
                let plant =
                    c.plant()
                        .with_terrain(TerrainProfile::from_grade(GradeProfile::constant(
                            grade_angle,
                        )));
                for &(mode, prefix) in controllers {
                    let trim = Trim::solve(c, mode, plant).expect("no steady pitch for grade");
                    for rider_rate_gain in [0.05, 0.1, 0.2, 0.4] {
                        let case = Case {
                            rider_rate_gain,
                            ..c
                        };
                        compare::<0>(case, plant, trim, prefix);
                        compare::<10>(case, plant, trim, prefix);
                        compare::<20>(case, plant, trim, prefix);
                        compare::<40>(case, plant, trim, prefix);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests;
