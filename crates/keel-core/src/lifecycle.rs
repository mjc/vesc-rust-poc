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
pub type Handtest = Fixture<HandtestFeedback>;

/// Handtest only. Center from the engagement angle and filter pitch feedback.
#[derive(Default)]
pub struct HandtestFeedback {
    center: Option<f32>,
    rate_limit: f32,
    filtered: f32,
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
        self.tick_with(f, now_us, issued, |feedback, s, _, bounds| {
            feedback.update(s, bounds)
        })
    }

    /// Refloat MODE_HANDTEST phase-current ceiling, in amps.
    pub const CURRENT_LIMIT: f32 = 7.;

    /// Wheel surface speed limit in m/s, also enforced by the IMU callback.
    pub const SPEED_LIMIT: f32 = 0.75;
}

impl HandtestFeedback {
    /// Refloat handtest profile with the Trail Feel elapsed-time feedback filter.
    pub fn update(&mut self, s: Observation, bounds: Bounds) -> Option<f32> {
        // Refloat e96ddab: reset_runtime_vars, SAT_CENTERING, cmd_handtest
        // and pid_control. The selected motor model uses 0.62775 N m/A.
        const SCALE: f32 = 0.6075 / 0.62775;
        if !(IMU_PERIOD.contains(&s.dt)
            && s.pitch.abs() <= 0.27
            && s.rate.abs() <= 12.
            && s.iq.abs() <= 150.
            && s.speed.abs() <= Handtest::SPEED_LIMIT
            && (-60. ..0.).contains(&bounds.low)
            && bounds.high > 0.
            && bounds.high <= 60.)
        {
            *self = Self::default();
            return None;
        }
        let pitch = s.pitch.to_degrees();
        let center = self.center.map_or(pitch, |previous| {
            (previous.abs() - 30. * s.dt).max(0.).copysign(previous)
        });
        self.center = Some(center);
        let rate = (0.6 * s.rate.to_degrees() * SCALE).clamp(-self.rate_limit, self.rate_limit);
        self.rate_limit = (self.rate_limit + 100. * s.dt).min(60.);
        let request = 20. * (pitch - center) * SCALE + rate;
        // Clamp on both sides of the 25 Hz EMA so a lower hardware limit
        // takes effect immediately. Speed and contact stops bypass this path.
        let low = bounds.low.max(-Handtest::CURRENT_LIMIT);
        let high = bounds.high.min(Handtest::CURRENT_LIMIT);
        let alpha = crate::balance::relax(core::f32::consts::TAU * 25. * s.dt);
        self.filtered =
            (self.filtered + alpha * (request.clamp(low, high) - self.filtered)).clamp(low, high);
        Some(self.filtered)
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
