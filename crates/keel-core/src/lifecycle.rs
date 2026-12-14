//! Acquisition, contact and output ownership. Handtest requires both zones
//! continuously. Rolling contact has its own mount and dismount policy.
use crate::balance::{Bounds, Controller, Observation};
use crate::ride::Ride;
use vescpkg_rs_units::{Current, Speed};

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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum ValidPads {
    Released,
    One,
    Both,
    Indeterminate,
}

impl ValidPads {
    pub(super) const fn parse(pads: Pads) -> Result<Self, Stop> {
        match pads {
            Pads::Released => Ok(Self::Released),
            Pads::One => Ok(Self::One),
            Pads::Both => Ok(Self::Both),
            Pads::Indeterminate => Ok(Self::Indeterminate),
            Pads::Invalid => Err(Stop::Contact),
        }
    }
}

#[derive(Clone, Copy, Default)]
enum Phase {
    #[default]
    Locked,
    Releasing(u32),
    Ready,
    Settling(u32),
    Engaged,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TimingOutcome {
    Clean,
    ToleratedGlitch,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum UnengagedAttitude {
    Still,
    Disturbed,
}

// The rig delays measurements by two 2 ms steps. Losing a callback
// is a separate failure even if the next acquisition looks fresh.
const MAX_AGE_US: u32 = 4000;
const MIN_GAP_US: u32 = 500;
const MAX_GAP_US: u32 = 3000;
pub(super) const MAX_RATE_RAD_S: f32 = 12.0;
pub(super) const MAX_IQ: Current = Current::from_amps(150.0);
const MAX_ISSUED: Current = Current::from_amps(60.0);
const RELEASE_HOLD_US: u32 = 100_000;
const SETTLE_HOLD_US: u32 = 150_000;
const ENGAGED_MAX_PITCH_RAD: f32 = 0.20;
const ENGAGED_MAX_ROLL_RAD: f32 = 0.15;
const ENGAGED_MAX_SPEED: Speed = Speed::from_meters_per_second(1.5);
const SETTLE_MAX_PITCH_RAD: f32 = 0.035;
const SETTLE_MAX_ROLL_RAD: f32 = 0.05;
const SETTLE_MAX_RATE_RAD_S: f32 = 0.15;
const UNENGAGED_MAX_SPEED: Speed = Speed::from_meters_per_second(0.1);

#[derive(Clone, Copy, Debug)]
struct ValidatedFixtureFrame {
    bounds: Bounds,
    pads: ValidPads,
    sample: Observation,
    roll: f32,
    acquired_us: u32,
}

fn parse_fresh_timestamp(now_us: u32, acquired_us: u32) -> Result<u32, Stop> {
    if now_us.wrapping_sub(acquired_us) <= MAX_AGE_US {
        Ok(acquired_us)
    } else {
        Err(Stop::Timing)
    }
}

fn parse_imu_period(dt: f32) -> Result<f32, Stop> {
    if IMU_PERIOD.contains(&dt) {
        Ok(dt)
    } else {
        Err(Stop::Timing)
    }
}

fn parse_sample_gap(last_acquired: Option<u32>, acquired_us: u32) -> Result<(), Stop> {
    match last_acquired {
        Some(last) if !(MIN_GAP_US..=MAX_GAP_US).contains(&acquired_us.wrapping_sub(last)) => {
            Err(Stop::Timing)
        }
        Some(_) | None => Ok(()),
    }
}

pub(super) fn parse_available_bounds(protection: Protection) -> Result<Bounds, Stop> {
    match protection {
        Protection::Available(bounds) => Ok(bounds),
        Protection::Blocked => Err(Stop::Limits),
    }
}

pub(super) fn parse_finite_f32(value: f32) -> Result<f32, Stop> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(Stop::Sensor)
    }
}

pub(super) fn parse_bounded_abs(value: f32, limit: f32) -> Result<f32, Stop> {
    if value.abs() <= limit {
        Ok(value)
    } else {
        Err(Stop::Sensor)
    }
}

fn check_unengaged_attitude(sample: Observation, roll_rad: f32) -> UnengagedAttitude {
    if sample.speed.abs() > UNENGAGED_MAX_SPEED.as_meters_per_second() {
        return UnengagedAttitude::Disturbed;
    }
    if sample.pitch.abs() > SETTLE_MAX_PITCH_RAD {
        return UnengagedAttitude::Disturbed;
    }
    if roll_rad.abs() > SETTLE_MAX_ROLL_RAD {
        return UnengagedAttitude::Disturbed;
    }
    if sample.rate.abs() > SETTLE_MAX_RATE_RAD_S {
        return UnengagedAttitude::Disturbed;
    }
    UnengagedAttitude::Still
}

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

    fn acquire(&mut self, f: Frame, now: u32, issued: f32) -> Result<ValidatedFixtureFrame, Stop> {
        let acquired_us = parse_fresh_timestamp(now, f.acquired_us)?;
        if let Some(reason) = self.expire(now) {
            return Err(reason);
        }
        // Firmware measures dt before attitude processing. Callback timestamps
        // include variable dispatch latency. Bound each interval independently
        // and leave the firmware dt intact for the controller.
        let dt = parse_imu_period(f.sample.dt)?;
        parse_sample_gap(self.last_acquired, acquired_us)?;
        self.last_acquired = Some(acquired_us);
        self.last_arrival = Some(now);

        let bounds = parse_available_bounds(f.protection)?;
        let sample = Observation {
            pitch: parse_finite_f32(f.sample.pitch)?,
            rate: parse_bounded_abs(f.sample.rate, MAX_RATE_RAD_S)?,
            speed: parse_finite_f32(f.sample.speed)?,
            iq: parse_bounded_abs(f.sample.iq, MAX_IQ.as_amps())?,
            dt,
        };
        let roll = parse_finite_f32(f.roll)?;
        let _ = parse_finite_f32(f.vertical)?;
        let _ = parse_bounded_abs(issued, MAX_ISSUED.as_amps())?;
        let pads = ValidPads::parse(f.pads)?;

        Ok(ValidatedFixtureFrame {
            bounds,
            pads,
            sample,
            roll,
            acquired_us,
        })
    }

    fn advance(
        &mut self,
        f: Frame,
        now: u32,
        issued: f32,
        solve: impl FnOnce(&mut C, Observation, f32, Bounds) -> Option<f32>,
    ) -> Result<Decision, Stop> {
        let frame = self.acquire(f, now, issued)?;
        if !frame.bounds.bidirectional() {
            return Err(Stop::Limits);
        }
        let s = frame.sample;
        match (self.phase, check_unengaged_attitude(s, frame.roll)) {
            (Phase::Engaged, _) => {
                if frame.pads != ValidPads::Both {
                    return Err(Stop::Contact);
                }
                if s.pitch.abs() > ENGAGED_MAX_PITCH_RAD || frame.roll.abs() > ENGAGED_MAX_ROLL_RAD
                {
                    return Err(Stop::Attitude);
                }
                if s.speed.abs() > ENGAGED_MAX_SPEED.as_meters_per_second() {
                    return Err(Stop::Speed);
                }
                solve(&mut self.controller, s, issued, frame.bounds)
                    .map(Decision::Request)
                    .ok_or(Stop::Sensor)
            }
            (
                Phase::Locked | Phase::Releasing(_) | Phase::Ready | Phase::Settling(_),
                UnengagedAttitude::Disturbed,
            ) => {
                self.phase = Phase::Locked;
                Ok(Decision::Waiting)
            }
            (Phase::Locked, UnengagedAttitude::Still) => {
                Ok(self.advance_release(frame.pads, frame.acquired_us, frame.acquired_us))
            }
            (Phase::Releasing(since), UnengagedAttitude::Still) => {
                Ok(self.advance_release(frame.pads, frame.acquired_us, since))
            }
            (Phase::Ready, UnengagedAttitude::Still) => {
                self.advance_settling(frame, frame.acquired_us, solve)
            }
            (Phase::Settling(since), UnengagedAttitude::Still) => {
                self.advance_settling(frame, since, solve)
            }
        }
    }

    fn advance_release(&mut self, pads: ValidPads, time: u32, since: u32) -> Decision {
        if pads != ValidPads::Released {
            self.phase = Phase::Locked;
            return Decision::Waiting;
        }
        if time.wrapping_sub(since) >= RELEASE_HOLD_US {
            self.phase = Phase::Ready;
            return Decision::Ready;
        }
        self.phase = Phase::Releasing(since);
        Decision::Waiting
    }

    fn advance_settling(
        &mut self,
        frame: ValidatedFixtureFrame,
        since: u32,
        solve: impl FnOnce(&mut C, Observation, f32, Bounds) -> Option<f32>,
    ) -> Result<Decision, Stop> {
        if frame.pads != ValidPads::Both {
            self.phase = Phase::Ready;
            return Ok(Decision::Ready);
        }
        if frame.acquired_us.wrapping_sub(since) >= SETTLE_HOLD_US {
            self.phase = Phase::Engaged;
            return solve(&mut self.controller, frame.sample, 0., frame.bounds)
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
