//! Vary only the synthetic rider. The controller never sees this policy.
use super::{CRUISE, Case, DT, Loads, Maneuver, Mode, Model, Row, START, Score, status, trial};

#[cfg(test)]
mod tests;

#[derive(Clone, Copy, Debug)]
pub(super) enum Profile {
    Original,
    Reduced,
    AllReduced,
    InertiaMatched,
    OpenLoop,
    Ramp,
    Lag,
    Capped,
    Combined,
    CombinedReduced,
}

const EDGE_TICKS: u32 = 75;
const PROFILES: [Profile; 10] = [
    Profile::Original,
    Profile::Reduced,
    Profile::AllReduced,
    Profile::InertiaMatched,
    Profile::OpenLoop,
    Profile::Ramp,
    Profile::Lag,
    Profile::Capped,
    Profile::Combined,
    Profile::CombinedReduced,
];

impl Profile {
    fn feedback(self, m: Model) -> f64 {
        match self {
            Self::OpenLoop => 0.,
            Self::Reduced | Self::CombinedReduced | Self::AllReduced | Self::InertiaMatched => {
                // With the deck held level, T_motor = -T_joint. Wheel
                // acceleration adds leverage to the rider's joint torque.
                let mass = m.mass + m.wheel_inertia / m.radius.powi(2);
                let arm = m.rider_mass * m.height;
                let leverage = 1. + arm / (m.radius * mass);
                if let Self::InertiaMatched = self {
                    // Eliminating axle acceleration also reduces the
                    // apparent inertia seen by the rider's active torque.
                    let fixed = m.rider_inertia + arm * m.height;
                    (fixed - arm.powi(2) / mass) / (fixed * leverage)
                } else {
                    1. / leverage
                }
            }
            _ => 1.,
        }
    }

    fn envelope(self, tick: u32, duration: u32) -> f64 {
        match self {
            Self::Ramp | Self::Combined | Self::CombinedReduced => {
                // Midpoint samples exactly integrate the linear 150 ms
                // edges. Normalize the plateau to keep the original area.
                let width = EDGE_TICKS.min(duration / 2);
                let edge = tick.min(duration - 1 - tick);
                let gain = ((f64::from(edge) + 0.5) / f64::from(width)).min(1.);
                gain * f64::from(duration) / f64::from(duration - width)
            }
            _ => 1.,
        }
    }
}

pub(super) struct Rider {
    profile: Profile,
    activation: f64,
}

impl Rider {
    pub(super) fn new(profile: Profile) -> Self {
        Self {
            profile,
            activation: 0.,
        }
    }

    // Exact interval mean for a held torque target and a 30 ms activation
    // time constant. This lag follows the existing sensory delay.
    fn activate(&mut self, command: f64) -> f64 {
        match self.profile {
            Profile::Lag | Profile::Combined | Profile::CombinedReduced => {
                let change = (command - self.activation) * -(-DT / 0.030).exp_m1();
                self.activation += change;
                command - change * (0.030 / DT)
            }
            _ => command,
        }
    }

    pub(super) fn loads(&mut self, case: Case, tick: u32, body: (f64, f64), m: Model) -> Loads {
        let (target, force) = if (START..case.release()).contains(&tick) {
            let angle = case.direction * 3_f64.to_radians();
            let resistance = -m.mass * case.direction;
            match case.maneuver {
                Maneuver::Accelerate | Maneuver::Brake => {
                    let gain = self.profile.envelope(tick - START, case.release() - START);
                    let sign = if case.maneuver == Maneuver::Accelerate {
                        1.
                    } else {
                        -1.
                    };
                    (sign * angle * gain, 0.)
                }
                Maneuver::Bump => (0., resistance),
                Maneuver::Probe => (0., resistance * 0.01),
                Maneuver::Coast => (0., 0.),
            }
        } else {
            (0., 0.)
        };
        let (lean, rate) = body;
        let scale = self.profile.feedback(m);
        let target = match self.profile {
            Profile::AllReduced | Profile::InertiaMatched => target * scale,
            _ => target,
        };
        let weight = m.rider_mass * 9.81;
        let request = weight
            * m.height
            * (0.35 * target - scale * 1.25 * lean - scale * case.rider_rate_gain * rate);
        let command = match self.profile {
            Profile::Capped | Profile::Combined | Profile::CombinedReduced => {
                let cap = weight * 0.05;
                request.clamp(-cap, cap)
            }
            _ => request,
        };
        Loads {
            ankle: self.activate(command),
            force,
            motor: 0.,
        }
    }
}

// Horizontal velocity of the combined rider and board on level ground.
// Used only in scoring. The controllers never receive the rider state.
fn com_speed(s: keel_sim::State, m: Model) -> f64 {
    s.speed + (m.rider_mass / m.mass) * m.height * s.rider.cos() * s.rider_rate
}

#[derive(Default)]
struct Motion {
    at_release: Option<(f64, f64)>,
    last_com: Option<f64>,
    com_impulse: f64,
    full_impulse: f64,
    transition_impulse: f64,
    early: f64,
    late: f64,
    peak_rider: f64,
    peak_ankle: f64,
}

impl Motion {
    fn trend(&self, score: &Score) -> &'static str {
        if score.exit.is_some() {
            "exit"
        } else if self.late > self.early {
            "larger"
        } else if self.late < self.early {
            "smaller"
        } else {
            "equal"
        }
    }

    fn record(&mut self, c: Case, r: Row) {
        if (START..=c.release() + 500).contains(&r.tick) {
            let speed = com_speed(r.state, c.model());
            if let Some(prev) = self.last_com.replace(speed) {
                let impulse = c.mass * (speed - prev).abs();
                self.full_impulse += impulse;
                // Tick t closes [t-1,t]. Include the whole falling edge.
                if r.tick > c.release() - EDGE_TICKS {
                    self.transition_impulse += impulse;
                }
                if r.tick > c.release() {
                    self.com_impulse += impulse;
                }
            }
            if r.tick == c.release() {
                self.at_release = Some((
                    c.direction * r.state.speed - CRUISE,
                    c.direction * speed - CRUISE,
                ));
            }
        }
        self.peak_rider = self.peak_rider.max(r.state.rider.abs().to_degrees());
        self.peak_ankle = self.peak_ankle.max(r.ankle.abs());
        let angle = r.state.deck.abs().max(r.state.rider.abs()).to_degrees();
        if (c.release()..c.release() + 250).contains(&r.tick) {
            self.early = self.early.max(angle);
        }
        if r.tick >= c.end() - 250 {
            self.late = self.late.max(angle);
        }
    }
}

pub(super) fn report<const N: usize, const R: usize>(key: &str, case: Case) {
    for profile in PROFILES {
        for mode in [Mode::Refloat, Mode::Keel] {
            let mut motion = Motion::default();
            let s = trial::<N, R>(case, mode, profile, |r| motion.record(case, r));
            let (release, com) = motion
                .at_release
                .map(|(axle, body)| (format!("{axle:.8}"), format!("{body:.8}")))
                .unwrap_or_default();
            let impulses = if s.exit.is_some() {
                ",,".to_owned()
            } else {
                format!(
                    "{:.8},{:.8},{:.8}",
                    motion.com_impulse, motion.transition_impulse, motion.full_impulse
                )
            };
            let trend = motion.trend(&s);
            let complete = if s.exit.is_none() {
                let settle = s.settle_ms.map_or_else(String::new, |ms| ms.to_string());
                format!(
                    "{:.8},{:.8},{:.8},{:.8},{settle}",
                    case.direction * s.delta_speed,
                    s.impulse,
                    motion.early,
                    motion.late
                )
            } else {
                ",,,,".into()
            };
            println!(
                "{key},{profile:?},{mode:?},{},{:.8},{:.8},{:.8},{},{release},{complete},{trend},{com},{impulses}",
                status(&s),
                s.peak_deg,
                motion.peak_rider,
                motion.peak_ankle,
                s.constrained_ms
            );
        }
    }
}
