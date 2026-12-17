//! Acquisition, contact and output ownership. Handtest requires both zones
//! continuously. Rolling contact has its own mount and dismount policy.
use crate::balance::{Bounds, Controller, Observation};
use crate::ride::Ride;
pub mod engagement;
use crate::{SystemInstant, TickDuration};
use vescpkg_rs_units::{Acceleration, Angle, AngularVelocity, Current, Speed, VescSeconds};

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
    /// Low normal acceleration with electrically safe readings; hold zero current briefly.
    Unloaded,
    /// A limit is unknown, a check failed or firmware reports a fault.
    Blocked(RollingLimit),
}

/// Whether voltage and thermal conditions permit a full moving brake request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BrakeMargin {
    /// Voltage and both thermal margins retain full headroom.
    Full,
    /// The named voltage or thermal condition has reduced headroom.
    Inhibited(RollingLimit),
}

/// A single paired sensor acquisition, on a wrapping 10 kHz system tick clock.
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    /// Deck and motor data.
    pub sample: Observation,
    /// Gravity-removed world vertical acceleration.
    pub vertical: Acceleration,
    /// Roll angle.
    pub roll: Angle,
    /// Time of the oldest observation on the wrapping 10 kHz system tick clock.
    pub acquired: SystemInstant,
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
    /// A typed protection or control authority limit.
    Limit(RollingLimit),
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
    /// Proposed current for the test recorder.
    Request(Current),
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
    Releasing(SystemInstant),
    Ready,
    Settling(SystemInstant),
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
const MAX_AGE: TickDuration = TickDuration::from_ticks(40);
const MIN_GAP: TickDuration = TickDuration::from_ticks(5);
const MAX_GAP: TickDuration = TickDuration::from_ticks(30);
pub(super) const MAX_RATE_RAD_S: f32 = 12.0;
pub(super) const MAX_IQ: Current = Current::from_amps(150.0);
const MAX_ISSUED: Current = Current::from_amps(60.0);
const RELEASE_HOLD: TickDuration = TickDuration::from_ticks(1_000);
const SETTLE_HOLD: TickDuration = TickDuration::from_ticks(1_500);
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
    roll: Angle,
    acquired: SystemInstant,
}

fn parse_fresh_timestamp(
    now: SystemInstant,
    acquired: SystemInstant,
) -> Result<SystemInstant, Stop> {
    if now.wrapping_duration_since(acquired) <= MAX_AGE {
        Ok(acquired)
    } else {
        Err(Stop::Timing)
    }
}

fn parse_imu_period(dt: VescSeconds) -> Result<VescSeconds, Stop> {
    if IMU_PERIOD.contains(&dt) {
        Ok(dt)
    } else {
        Err(Stop::Timing)
    }
}

fn parse_sample_gap(
    last_acquired: Option<SystemInstant>,
    acquired: SystemInstant,
) -> Result<(), Stop> {
    match last_acquired {
        Some(last) if !(MIN_GAP..=MAX_GAP).contains(&acquired.wrapping_duration_since(last)) => {
            Err(Stop::Timing)
        }
        Some(_) | None => Ok(()),
    }
}

pub(super) fn parse_available_bounds(protection: Protection) -> Result<Bounds, Stop> {
    match protection {
        Protection::Available(bounds) => Ok(bounds),
        Protection::Unloaded => Err(Stop::Limit(RollingLimit::Unloaded)),
        Protection::Blocked(reason) => Err(Stop::Limit(reason)),
    }
}

pub(super) fn parse_finite_angle(value: Angle) -> Result<Angle, Stop> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(Stop::Sensor)
    }
}

pub(super) fn parse_finite_speed(value: Speed) -> Result<Speed, Stop> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(Stop::Sensor)
    }
}

pub(super) fn parse_finite_acceleration(value: Acceleration) -> Result<Acceleration, Stop> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(Stop::Sensor)
    }
}

pub(super) fn parse_bounded_rate(rate: AngularVelocity) -> Result<AngularVelocity, Stop> {
    if rate.as_radians_per_second().abs() <= MAX_RATE_RAD_S {
        Ok(rate)
    } else {
        Err(Stop::Sensor)
    }
}

pub(super) fn parse_bounded_current(value: Current, limit: Current) -> Result<Current, Stop> {
    if value.abs() <= limit {
        Ok(value)
    } else {
        Err(Stop::Sensor)
    }
}

fn check_unengaged_attitude(sample: Observation, roll: Angle) -> UnengagedAttitude {
    if sample.speed.abs() > UNENGAGED_MAX_SPEED {
        return UnengagedAttitude::Disturbed;
    }
    if sample.pitch.as_radians().abs() > SETTLE_MAX_PITCH_RAD {
        return UnengagedAttitude::Disturbed;
    }
    if roll.as_radians().abs() > SETTLE_MAX_ROLL_RAD {
        return UnengagedAttitude::Disturbed;
    }
    if sample.rate.as_radians_per_second().abs() > SETTLE_MAX_RATE_RAD_S {
        return UnengagedAttitude::Disturbed;
    }
    UnengagedAttitude::Still
}

/// Firmware IMU period bounds in seconds for the bench controller.
pub const IMU_PERIOD: core::ops::RangeInclusive<VescSeconds> =
    VescSeconds::from_seconds(0.0005)..=VescSeconds::from_seconds(0.003);

/// One session of the near-stationary rig. Drop on unload.
#[derive(Default)]
pub struct Fixture<C> {
    phase: Phase,
    last_acquired: Option<SystemInstant>,
    last_arrival: Option<SystemInstant>,
    controller: C,
}

/// Rolling fixture with the coupled rider model.
pub type Bench = Fixture<Controller>;
/// The normal controller with bench engagement checks and restricted current.
pub type Handtest = Fixture<Ride>;

impl Bench {
    /// Consume each acquisition at most once. The simulator supplies the
    /// previous issued current. Inhibition discards all queued predictions.
    pub fn tick(&mut self, f: Frame, now: SystemInstant, issued: Current) -> Decision {
        self.tick_with(f, now, issued, Controller::update)
    }

    /// Check from the independent recorder clock, even if callbacks stop.
    /// A resumed stream must pass the full release sequence.
    pub fn expire(&mut self, now: SystemInstant) -> Option<Stop> {
        self.expire_with(now, |_| Controller::default())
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
    pub fn tick(&mut self, f: Frame, now: SystemInstant, issued: Current) -> Decision {
        let controller = self.controller.cleared();
        let decision = self.tick_with(f, now, issued, |feedback, s, _, bounds| {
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
            && let Some(current) =
                self.controller
                    .update(frame.sample, frame.vertical, Self::limit(bounds))
        {
            return Decision::Request(current);
        }
        self.controller = self.controller.cleared();
        Decision::Waiting
    }

    fn limit(bounds: Bounds) -> Bounds {
        Bounds::from_validated(
            bounds.low().max(-Self::CURRENT_LIMIT.as_amps()),
            bounds.high().min(Self::CURRENT_LIMIT.as_amps()),
        )
    }

    /// Check from the independent recorder clock, even if callbacks stop.
    /// A resumed stream must pass the full release sequence, preserving board parameters.
    pub fn expire(&mut self, now: SystemInstant) -> Option<Stop> {
        self.expire_with(now, Ride::cleared)
    }

    /// Refloat `MODE_HANDTEST` phase-current ceiling.
    pub const CURRENT_LIMIT: Current = Current::from_amps(7.0);

    /// Wheel surface speed limit for the handtest fixture.
    pub const SPEED_LIMIT: Speed = Speed::from_meters_per_second(0.75);
}

impl<C: Default> Fixture<C> {
    fn tick_with(
        &mut self,
        f: Frame,
        now: SystemInstant,
        issued: Current,
        solve: impl FnOnce(&mut C, Observation, Current, Bounds) -> Option<Current>,
    ) -> Decision {
        match self.advance(f, now, issued, solve) {
            Ok(d) => d,
            Err(reason) => {
                *self = Self::default();
                Decision::Stopped(reason)
            }
        }
    }

    fn acquire(
        &mut self,
        f: Frame,
        now: SystemInstant,
        issued: Current,
    ) -> Result<ValidatedFixtureFrame, Stop> {
        let acquired = parse_fresh_timestamp(now, f.acquired)?;
        if self
            .last_arrival
            .is_some_and(|last| now.wrapping_duration_since(last) > MAX_GAP)
        {
            return Err(Stop::Timing);
        }
        // Firmware measures dt before attitude processing. Callback timestamps
        // include variable dispatch latency. Bound each interval independently
        // and leave the firmware dt intact for the controller.
        let dt = parse_imu_period(f.sample.dt)?;
        parse_sample_gap(self.last_acquired, acquired)?;
        self.last_acquired = Some(acquired);
        self.last_arrival = Some(now);

        let bounds = parse_available_bounds(f.protection)?;
        let sample = Observation {
            pitch: parse_finite_angle(f.sample.pitch)?,
            rate: parse_bounded_rate(f.sample.rate)?,
            speed: parse_finite_speed(f.sample.speed)?,
            iq: parse_bounded_current(f.sample.iq, MAX_IQ)?,
            dt,
        };
        let roll = parse_finite_angle(f.roll)?;
        let _ = parse_finite_acceleration(f.vertical)?;
        let _ = parse_bounded_current(issued, MAX_ISSUED)?;
        let pads = ValidPads::parse(f.pads)?;

        Ok(ValidatedFixtureFrame {
            bounds,
            pads,
            sample,
            roll,
            acquired,
        })
    }

    fn advance(
        &mut self,
        f: Frame,
        now: SystemInstant,
        issued: Current,
        solve: impl FnOnce(&mut C, Observation, Current, Bounds) -> Option<Current>,
    ) -> Result<Decision, Stop> {
        let frame = self.acquire(f, now, issued)?;
        if !frame.bounds.bidirectional() {
            return Err(Stop::Limit(RollingLimit::Bounds));
        }
        let s = frame.sample;
        match (self.phase, check_unengaged_attitude(s, frame.roll)) {
            (Phase::Engaged, _) => {
                if frame.pads != ValidPads::Both {
                    return Err(Stop::Contact);
                }
                if s.pitch.as_radians().abs() > ENGAGED_MAX_PITCH_RAD
                    || frame.roll.as_radians().abs() > ENGAGED_MAX_ROLL_RAD
                {
                    return Err(Stop::Attitude);
                }
                if s.speed.abs() > ENGAGED_MAX_SPEED {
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
                Ok(self.advance_release(frame.pads, frame.acquired, frame.acquired))
            }
            (Phase::Releasing(since), UnengagedAttitude::Still) => {
                Ok(self.advance_release(frame.pads, frame.acquired, since))
            }
            (Phase::Ready, UnengagedAttitude::Still) => {
                self.advance_settling(frame, frame.acquired, solve)
            }
            (Phase::Settling(since), UnengagedAttitude::Still) => {
                self.advance_settling(frame, since, solve)
            }
        }
    }

    fn advance_release(
        &mut self,
        pads: ValidPads,
        time: SystemInstant,
        since: SystemInstant,
    ) -> Decision {
        if pads != ValidPads::Released {
            self.phase = Phase::Locked;
            return Decision::Waiting;
        }
        if time.wrapping_duration_since(since) >= RELEASE_HOLD {
            self.phase = Phase::Ready;
            return Decision::Ready;
        }
        self.phase = Phase::Releasing(since);
        Decision::Waiting
    }

    fn advance_settling(
        &mut self,
        frame: ValidatedFixtureFrame,
        since: SystemInstant,
        solve: impl FnOnce(&mut C, Observation, Current, Bounds) -> Option<Current>,
    ) -> Result<Decision, Stop> {
        if frame.pads != ValidPads::Both {
            self.phase = Phase::Ready;
            return Ok(Decision::Ready);
        }
        if frame.acquired.wrapping_duration_since(since) >= SETTLE_HOLD {
            self.phase = Phase::Engaged;
            return solve(
                &mut self.controller,
                frame.sample,
                Current::ZERO,
                frame.bounds,
            )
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
    RollingLimit, Supply, SupplyError,
};

impl<C: Default> Fixture<C> {
    fn expire_with(&mut self, now: SystemInstant, clear: impl FnOnce(&C) -> C) -> Option<Stop> {
        if self
            .last_arrival
            .is_some_and(|last| now.wrapping_duration_since(last) > MAX_GAP)
        {
            let controller = clear(&self.controller);
            *self = Self::default();
            self.controller = controller;
            Some(Stop::Timing)
        } else {
            None
        }
    }
}
