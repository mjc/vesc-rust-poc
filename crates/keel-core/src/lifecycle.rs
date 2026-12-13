//! Bench-only engagement policy. Treat a missing interlock or pad as a stop.
//! This intentionally excludes riding, moving dismounts and high-speed recovery.
use crate::balance::{Bounds, Controller, Observation};

/// Independent left and right zones after sensor validation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pads {
    /// Neither zone is active.
    Released,
    /// Exactly one zone is active.
    One,
    /// Both zones are active.
    Both,
    /// Missing, contradictory or out-of-range readings.
    Invalid,
}

/// Electrical and traction interlock result, obtained independently of control.
#[derive(Clone, Copy, Debug)]
pub enum Protection {
    /// All required checks passed with these signed phase current limits.
    Available(Bounds),
    /// A limit is unknown, a check failed or firmware reports a fault.
    Blocked,
}

/// A single paired sensor acquisition, on a wrapping microsecond clock.
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    /// Deck and motor data.
    pub sample: Observation,
    /// Roll angle, radians.
    pub roll: f32,
    /// Time of the oldest observation, microseconds.
    pub acquired_us: u32,
    /// Both footpad zones sampled at acquisition.
    pub pads: Pads,
    /// Current authority for this frame.
    pub protection: Protection,
}

/// First cause of bench inhibition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// Stale, repeated, future or discontinuous input.
    Timing,
    /// Unusable IMU or motor observation.
    Sensor,
    /// Unavailable current authority or failed external check.
    Limits,
    /// Unexpected pad reading or loss of contact.
    Contact,
    /// Outside the bench pitch or roll envelope.
    Attitude,
    /// Outside the near-stationary bench speed envelope.
    Speed,
}

/// Only Request carries a simulated phase current. All other states revoke it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Decision {
    /// Require both pads clear continuously after startup or an interruption.
    Waiting,
    /// Released and waiting for both zones.
    Ready,
    /// Verifying stable level contact.
    Settling,
    /// Proposed current in amps for the test recorder.
    Request(f32),
    /// Discard control history and require release.
    Stopped(Stop),
}

#[derive(Default)]
enum Phase {
    #[default]
    Locked,
    Releasing(u32),
    Ready,
    Settling(u32),
    Engaged,
}

// The rig delays measurements by two 2 ms steps. Losing a callback
// is a separate failure even if the next acquisition looks fresh.
const MAX_AGE_US: u32 = 4000;
const MAX_GAP_US: u32 = 3000;

/// Firmware IMU period bounds in seconds for the bench controller.
pub const IMU_PERIOD: core::ops::RangeInclusive<f32> = 0.0005..=0.003;

/// One session of the near-stationary rig. Drop on unload.
#[derive(Default)]
pub struct Fixture<C> {
    phase: Phase,
    last_acquired: Option<u32>,
    last_arrival: Option<u32>,
    controller: C,
}

/// Rolling fixture with the coupled rider model.
pub type Bench = Fixture<Controller>;
/// Unloaded handtest with a free rotor.
pub type Handtest = Fixture<FreeRotor>;

/// Estimate rotor momentum from delivered current over one engagement.
#[derive(Default)]
pub struct FreeRotor {
    surface_speed: Option<f32>,
}

impl Bench {
    /// Consume each acquisition at most once. The simulator supplies the
    /// previous issued current. Inhibition discards all queued predictions.
    pub fn tick(&mut self, f: Frame, now_us: u32, issued: f32) -> Decision {
        self.tick_with(f, now_us, issued, Controller::update)
    }
}

impl Handtest {
    /// Apply the same contact and freshness checks as the rolling fixture.
    pub fn tick(&mut self, f: Frame, now_us: u32, issued: f32) -> Decision {
        self.tick_with(f, now_us, issued, |rotor, s, _, bounds| {
            rotor.update(s, bounds)
        })
    }

    /// Wheel surface speed limit in m/s, also enforced by the IMU callback.
    pub const SPEED_LIMIT: f32 = 0.75;

    /// Disarmed first move from rest, without accumulating a simulated command.
    #[must_use]
    pub fn preview(s: Observation, bounds: Bounds) -> Option<f32> {
        FreeRotor::default().update(s, bounds)
    }
}

impl FreeRotor {
    /// Replan a two-interval free-deck maneuver on each measured frame.
    pub fn update(&mut self, s: Observation, bounds: Bounds) -> Option<f32> {
        const DECK: f32 = 0.5;
        const RADIUS: f32 = 0.1325;
        const KT: f32 = 0.62775;
        const H: f32 = 0.05;
        // Low end of the free-wheel inertia sweep, kg m². The bench logger
        // stops at 500 ERPM (~0.463 m/s). Aim below it to allow for lag.
        const WHEEL: f32 = 0.04;
        const TARGET: f32 = 0.40;
        const ACCEL_PER_AMP: f32 = KT * RADIUS / WHEEL;
        if !(IMU_PERIOD.contains(&s.dt)
            && s.pitch.abs() <= 0.27
            && s.rate.abs() <= 12.
            && s.iq.abs() <= 150.
            && s.speed.abs() <= Handtest::SPEED_LIMIT
            && (-60. ..0.).contains(&bounds.low)
            && bounds.high > 0.
            && bounds.high <= 60.)
        {
            self.surface_speed = None;
            return None;
        }
        // The first Iq predates engagement. After that, integrate directional
        // current because ERPM may still read zero while the wheel spins up.
        let predicted = self
            .surface_speed
            .map_or(s.speed, |v| v + s.dt * s.iq * ACCEL_PER_AMP);
        self.surface_speed = Some(predicted);
        // Two constant accelerations over H each, ending at zero pitch and
        // zero rate. Solving for the first gives -pitch/H² - 1.5*rate/H.
        let request = DECK / KT * (s.pitch / (H * H) + 1.5 * s.rate / H);
        // Budget the impulse of a linear ramp from the request to zero
        // over one move (average current = half the initial current).
        // Wheel speed can only reduce a request, never create or reverse one.
        let amps_per_mps = 2. / (ACCEL_PER_AMP * H);
        let low = bounds
            .low
            .max((-TARGET - s.speed.min(predicted)).min(0.) * amps_per_mps);
        let high = bounds
            .high
            .min((TARGET - s.speed.max(predicted)).max(0.) * amps_per_mps);
        Some(request.clamp(low, high))
    }
}

impl<C: Default> Fixture<C> {
    fn tick_with(
        &mut self,
        f: Frame,
        now_us: u32,
        issued: f32,
        solve: impl FnOnce(&mut C, Observation, f32, Bounds) -> Option<f32>,
    ) -> Decision {
        match self.advance(f, now_us, issued, solve) {
            Ok(d) => d,
            Err(reason) => {
                *self = Self::default();
                Decision::Stopped(reason)
            }
        }
    }

    fn advance(
        &mut self,
        f: Frame,
        now: u32,
        issued: f32,
        solve: impl FnOnce(&mut C, Observation, f32, Bounds) -> Option<f32>,
    ) -> Result<Decision, Stop> {
        let time = f.acquired_us;
        let s = f.sample;
        if now.wrapping_sub(time) > MAX_AGE_US
            || self.expire(now).is_some()
            || !IMU_PERIOD.contains(&s.dt)
        {
            return Err(Stop::Timing);
        }
        // Firmware measures dt before attitude processing. Callback timestamps
        // include variable dispatch latency. Bound each interval independently
        // and leave the firmware dt intact for the controller.
        if let Some(last) = self.last_acquired
            && !(500..=MAX_GAP_US).contains(&time.wrapping_sub(last))
        {
            return Err(Stop::Timing);
        }
        self.last_acquired = Some(time);
        self.last_arrival = Some(now);
        let Protection::Available(bounds) = f.protection else {
            return Err(Stop::Limits);
        };
        if !((-60. ..0.).contains(&bounds.low) && bounds.high > 0. && bounds.high <= 60.) {
            return Err(Stop::Limits);
        }
        if !(s.pitch.is_finite()
            && f.roll.is_finite()
            && s.speed.is_finite()
            && s.rate.abs() <= 12.
            && s.iq.abs() <= 150.
            && issued.abs() <= 60.)
        {
            return Err(Stop::Sensor);
        }
        if f.pads == Pads::Invalid {
            return Err(Stop::Contact);
        }
        if !matches!(self.phase, Phase::Engaged)
            && (s.speed.abs() > 0.1
                || s.pitch.abs() > 0.035
                || f.roll.abs() > 0.05
                || s.rate.abs() > 0.15)
        {
            self.phase = Phase::Locked;
            return Ok(Decision::Waiting);
        }
        match self.phase {
            Phase::Locked | Phase::Releasing(_) => {
                if f.pads != Pads::Released {
                    self.phase = Phase::Locked;
                    return Ok(Decision::Waiting);
                }
                let since = if let Phase::Releasing(start) = self.phase {
                    start
                } else {
                    time
                };
                if time.wrapping_sub(since) >= 100_000 {
                    self.phase = Phase::Ready;
                    return Ok(Decision::Ready);
                }
                self.phase = Phase::Releasing(since);
                Ok(Decision::Waiting)
            }
            Phase::Ready | Phase::Settling(_) => {
                if f.pads != Pads::Both {
                    self.phase = Phase::Ready;
                    return Ok(Decision::Ready);
                }
                let since = if let Phase::Settling(start) = self.phase {
                    start
                } else {
                    time
                };
                if time.wrapping_sub(since) >= 150_000 {
                    self.phase = Phase::Engaged;
                    return solve(&mut self.controller, s, 0., bounds)
                        .map(Decision::Request)
                        .ok_or(Stop::Sensor);
                }
                self.phase = Phase::Settling(since);
                Ok(Decision::Settling)
            }
            Phase::Engaged => {
                if f.pads != Pads::Both {
                    return Err(Stop::Contact);
                }
                if s.pitch.abs() > 0.20 || f.roll.abs() > 0.15 {
                    return Err(Stop::Attitude);
                }
                if s.speed.abs() > 1.5 {
                    return Err(Stop::Speed);
                }
                solve(&mut self.controller, s, issued, bounds)
                    .map(Decision::Request)
                    .ok_or(Stop::Sensor)
            }
        }
    }
}

#[cfg(test)]
mod tests;

mod protection;
pub use protection::{Electrical, Envelope};

impl<C: Default> Fixture<C> {
    /// Check from the independent recorder clock, even if callbacks stop.
    /// A resumed stream must pass the full release sequence.
    pub fn expire(&mut self, now_us: u32) -> Option<Stop> {
        if self
            .last_arrival
            .is_some_and(|last| now_us.wrapping_sub(last) > MAX_GAP_US)
        {
            *self = Self::default();
            Some(Stop::Timing)
        } else {
            None
        }
    }
}
