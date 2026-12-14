//! Acquisition, contact and output ownership. Handtest requires both zones
//! continuously. Rolling contact has its own mount and dismount policy.
use crate::balance::{Bounds, Controller, Observation};
use crate::ride::Ride;

/// Independent left and right zones after sensor validation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pads {
    /// Neither zone is active.
    Released,
    /// Exactly one zone is active.
    One,
    /// Both zones are active.
    Both,
    /// Valid ADC values that indicate neither active nor fully released pads.
    Indeterminate,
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
    /// Gravity-removed world vertical acceleration, m/s².
    pub vertical: f32,
    /// Roll angle, radians.
    pub roll: f32,
    /// Time of the oldest observation, microseconds.
    pub acquired_us: u32,
    /// Both footpad zones sampled at acquisition.
    pub pads: Pads,
    /// Current authority for this frame.
    pub protection: Protection,
}

/// First cause of inhibition.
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
    /// Outside the pitch or roll envelope.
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

impl Phase {
    const fn engaged(&self) -> bool {
        match self {
            Self::Engaged => true,
            Self::Locked | Self::Releasing(_) | Self::Ready | Self::Settling(_) => false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TimingOutcome {
    Clean,
    ToleratedGlitch,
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
/// The normal controller with bench engagement checks and restricted current.
pub type Handtest = Fixture<Ride>;

impl Bench {
    /// Consume each acquisition at most once. The simulator supplies the
    /// previous issued current. Inhibition discards all queued predictions.
    pub fn tick(&mut self, f: Frame, now_us: u32, issued: f32) -> Decision {
        self.tick_with(f, now_us, issued, Controller::update)
    }
}

impl Handtest {
    /// Create a handtest fixture using proven-valid vehicle parameters.
    #[must_use]
    pub fn with_params(params: crate::ride::BoardParams) -> Self {
        Self {
            controller: Ride::with_params(params),
            ..Self::default()
        }
    }

    /// Apply the same contact and freshness checks as the rolling fixture.
    pub fn tick(&mut self, f: Frame, now_us: u32, issued: f32) -> Decision {
        let controller = self.controller.cleared();
        let decision = self.tick_with(f, now_us, issued, |feedback, s, _, bounds| {
            feedback.update(s, f.vertical, Self::limit(bounds))
        });
        if let Decision::Stopped(_) = decision {
            self.controller = controller;
        }
        decision
    }

    /// Compute a disarmed proposal. The owner discards this fixture on arming.
    pub fn preview(&mut self, frame: Frame) -> Decision {
        if let Protection::Available(bounds) = frame.protection
            && bounds.bidirectional()
            && let Some(amps) =
                self.controller
                    .update(frame.sample, frame.vertical, Self::limit(bounds))
        {
            return Decision::Request(amps);
        }
        self.controller = self.controller.cleared();
        Decision::Waiting
    }

    fn limit(bounds: Bounds) -> Bounds {
        Bounds::from_validated(
            bounds.low().max(-Self::CURRENT_LIMIT),
            bounds.high().min(Self::CURRENT_LIMIT),
        )
    }

    /// Refloat `MODE_HANDTEST` phase-current ceiling, in amps.
    pub const CURRENT_LIMIT: f32 = 7.;

    /// Wheel surface speed limit in m/s for the handtest fixture.
    pub const SPEED_LIMIT: f32 = 0.75;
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

    fn acquire(&mut self, f: Frame, now: u32, issued: f32) -> Result<Bounds, Stop> {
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
        if !(s.pitch.is_finite()
            && f.roll.is_finite()
            && f.vertical.is_finite()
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
        Ok(bounds)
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
        let bounds = self.acquire(f, now, issued)?;
        if !bounds.bidirectional() {
            return Err(Stop::Limits);
        }
        if !self.phase.engaged()
            && (s.speed.abs() > 0.1
                || s.pitch.abs() > 0.035
                || f.roll.abs() > 0.05
                || s.rate.abs() > 0.15)
        {
            self.phase = Phase::Locked;
            return Ok(Decision::Waiting);
        }
        match self.phase {
            Phase::Locked => Ok(self.advance_release(f, time, time)),
            Phase::Releasing(since) => Ok(self.advance_release(f, time, since)),
            Phase::Ready => self.advance_settling(f, time, time, bounds, solve),
            Phase::Settling(since) => self.advance_settling(f, time, since, bounds, solve),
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

    fn advance_release(&mut self, f: Frame, time: u32, since: u32) -> Decision {
        if f.pads != Pads::Released {
            self.phase = Phase::Locked;
            return Decision::Waiting;
        }
        if time.wrapping_sub(since) >= 100_000 {
            self.phase = Phase::Ready;
            return Decision::Ready;
        }
        self.phase = Phase::Releasing(since);
        Decision::Waiting
    }

    fn advance_settling(
        &mut self,
        f: Frame,
        time: u32,
        since: u32,
        bounds: Bounds,
        solve: impl FnOnce(&mut C, Observation, f32, Bounds) -> Option<f32>,
    ) -> Result<Decision, Stop> {
        if f.pads != Pads::Both {
            self.phase = Phase::Ready;
            return Ok(Decision::Ready);
        }
        if time.wrapping_sub(since) >= 150_000 {
            self.phase = Phase::Engaged;
            return solve(&mut self.controller, f.sample, 0., bounds)
                .map(Decision::Request)
                .ok_or(Stop::Sensor);
        }
        self.phase = Phase::Settling(since);
        Ok(Decision::Settling)
    }
}

#[cfg(test)]
mod tests;

mod rolling;
pub use rolling::Rolling;

mod protection;
pub use protection::{
    Electrical, ElectricalError, Envelope, EnvelopeError, RawElectrical, RawEnvelope, RawSupply,
    Supply, SupplyError,
};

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
