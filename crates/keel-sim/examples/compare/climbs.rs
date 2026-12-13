//! Find a mechanically consistent history for an established climb.
//! Only the fixture knows the slope and the rider's equilibrium posture.
use super::{CRUISE, Case, DT, Experiment, KT, LIMIT, Mode, Model, State};
#[derive(Clone, Copy, Debug)]
struct Trim {
    mode: Mode,
    pitch: f64,
    lean: f64,
    ankle: f64,
    iq: f64,
}

impl Trim {
    // At constant speed the motor supplies the gravity load at the rim.
    // Invert only the steady *measured* response to find the deck angle.
    // Reject a missing or discontinuous root rather than assuming one.
    fn solve(case: Case, mode: Mode, model: Model) -> Option<Self> {
        let torque = model.mass * 9.81 * model.radius * model.grade.sin();
        let iq = torque / KT;
        let lean = (torque / (model.rider_mass * 9.81 * model.height)).asin();
        let limit = 15_f64.to_radians();
        if !(iq.abs() < LIMIT && lean.abs() < limit) {
            return None;
        }
        let error = |pitch| {
            let mut rig = Experiment::<2, 0> {
                delivered_mean: iq,
                ..Experiment::default()
            };
            let state = State {
                deck: pitch,
                speed: case.direction * CRUISE,
                ..State::default()
            };
            let mut request = 0.;
            for t in 0..HISTORY {
                request = rig.command(t, state, model, mode);
            }
            request - iq
        };
        let (mut lo, mut hi) = (-limit, limit);
        if error(lo) > 0. || error(hi) < 0. {
            return None;
        }
        for _ in 0..48 {
            let mid = lo.midpoint(hi);
            if error(mid) < 0. {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let pitch = lo.midpoint(hi);
        if !(error(pitch).abs() < 1e-8 && pitch.abs() < limit) {
            return None;
        }
        Some(Self {
            mode,
            pitch,
            lean,
            ankle: model.stiffness * (lean - pitch) - torque,
            iq,
        })
    }

    fn state(self, case: Case) -> State {
        State {
            speed: case.direction * CRUISE,
            deck: self.pitch,
            rider: self.lean,
            ..State::default()
        }
    }

    fn initialize<const R: usize>(self, case: Case, model: Model) -> Experiment<2, R> {
        let mut rig = Experiment::<2, R> {
            delivered_mean: self.iq,
            ..Experiment::default()
        };
        let state = self.state(case);
        for t in 0..HISTORY {
            // Store deviation from the desired posture, already zero.
            rig.body.sample(t, Some((0., 0.)));
            rig.command(t, state, model, self.mode);
            rig.motor.advance(self.iq, (-LIMIT, LIMIT), DT, DT).unwrap();
        }
        rig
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
    exit: Option<(u32, keel_sim::Exit)>,
}

impl Run {
    fn simulate<const R: usize>(
        case: Case,
        mut model: Model,
        profile: super::riders::Profile,
        approach: Approach,
        trim: Trim,
    ) -> Self {
        use super::{Row, riders::Rider};
        let initial = match approach {
            Approach::Established => trim,
            Approach::Entry => {
                model.grade_entry = Some(CRUISE * case.direction);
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
        let mut rig = initial.initialize::<R>(case, model);
        let mut run = Self {
            rows: Vec::with_capacity(END as usize),
            exit: None,
        };
        let mut rider = Rider::new(profile);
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
                    Some((state.rider - weight * trim.lean, state.rider_rate)),
                )
                .unwrap();
            let mut loads = rider.loads(case, tick.saturating_sub(LEAD), body.value, model);
            loads.ankle += weight * trim.ankle;
            let request = rig.command(now, state, model, trim.mode);
            let Some(delivered) = rig.apply(request) else {
                run.exit = Some((tick, keel_sim::Exit::Invalid));
                break;
            };
            loads.motor = KT * delivered.mean;
            let Some(response) = model.evaluate(state, loads) else {
                run.exit = Some((tick, keel_sim::Exit::Invalid));
                break;
            };
            run.rows.push(Row {
                tick,
                state,
                request,
                current: delivered.mean,
                ankle: loads.ankle,
                force: loads.force,
                accel: response.axle,
            });
            if let Some(exit) = response.exit(state, 0.8) {
                run.exit = Some((tick, exit));
                break;
            }
            let Some(next) = model.step(state, loads, DT) else {
                run.exit = Some((tick, keel_sim::Exit::Invalid));
                break;
            };
            state = next;
        }
        run
    }

    fn metrics(&self, c: Case, trim: Trim, coast: &Self) -> String {
        let mut peak = 0_f64;
        for r in &self.rows {
            peak = peak.max(r.state.deck.abs().to_degrees());
        }
        if let Some((tick, reason)) = self.exit {
            return format!("{reason:?}@{}ms,{peak:.8},,,,,,,", tick * 2);
        }
        let tail = &self.rows[self.rows.len() - 250..];
        let final_dv = c.direction * tail.last().unwrap().state.speed - CRUISE;
        let accel = c.direction * tail.iter().map(|r| r.accel).sum::<f64>() / 250.;
        let mean = c.direction * tail.iter().map(|r| r.state.deck.to_degrees()).sum::<f64>() / 250.;
        let swing = tail
            .iter()
            .map(|r| r.state.deck.to_degrees())
            .fold(f64::NEG_INFINITY, f64::max)
            - tail
                .iter()
                .map(|r| r.state.deck.to_degrees())
                .fold(f64::INFINITY, f64::min);
        let prefix = format!("complete,{peak:.8},{final_dv:.8},{accel:.8},{mean:.8},{swing:.8}");
        if coast.exit.is_some() {
            return format!("{prefix},,,");
        }
        let start = (LEAD + super::START) as usize;
        let release = (LEAD + c.release()) as usize;
        let response =
            c.direction * (self.rows[release].state.speed - coast.rows[release].state.speed);
        let effort = (self.rows[start..release]
            .iter()
            .map(|r| (r.ankle - trim.ankle).powi(2))
            .sum::<f64>()
            / f64::from(c.release() - super::START))
        .sqrt();
        let work: f64 = self.rows[start..release + 500]
            .iter()
            .map(|r| ((r.ankle - trim.ankle) * (r.state.rider_rate - r.state.deck_rate)).abs() * DT)
            .sum();
        format!("{prefix},{response:.8},{effort:.8},{work:.8}")
    }
}

fn compare<const R: usize>(case: Case, model: Model, trim: Trim, prefix: &str) {
    use super::{Maneuver, riders::Profile};
    for profile in [Profile::Original, Profile::Reduced] {
        for approach in [Approach::Established, Approach::Entry] {
            let coast = Run::simulate::<R>(case, model, profile, approach, trim);
            let key = format!(
                "{prefix}{},{},{:.2},{},{},{profile:?},{approach:?},{:.8},{:.8},{:.8},{:.8}",
                case.mass,
                case.direction,
                model.grade.tan() * case.direction,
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
                let run = Run::simulate::<R>(active, model, profile, approach, trim);
                println!("{key},{maneuver:?},{}", run.metrics(active, trim, &coast));
            }
        }
    }
}

pub(super) fn report(paired: bool) {
    let controllers: &[(Mode, &str)] = if paired {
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
                let model = Model {
                    grade: direction * grade.atan(),
                    ..c.model()
                };
                for &(mode, prefix) in controllers {
                    let trim = Trim::solve(c, mode, model).expect("no steady pitch for grade");
                    for rider_rate_gain in [0.05, 0.1, 0.2, 0.4] {
                        let case = Case {
                            rider_rate_gain,
                            ..c
                        };
                        compare::<0>(case, model, trim, prefix);
                        compare::<10>(case, model, trim, prefix);
                        compare::<20>(case, model, trim, prefix);
                        compare::<40>(case, model, trim, prefix);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests;
