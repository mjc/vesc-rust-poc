//! Predictive bench controller. No firmware access or motor output.
//! Uses the nominal 100 ms horizon and inertia of the Predictive experiment.

mod horizon;

use core::ops::RangeInclusive;

use crate::ride::KT;
use horizon::{Model, optimize};
use vescpkg_rs_units::{Angle, AngularVelocity, Current, Speed, Torque, VescSeconds};

const MAX_AUTHORITY: Current = Current::from_amps(60.0);
const DT_RANGE: RangeInclusive<VescSeconds> =
    VescSeconds::from_seconds(0.0005)..=VescSeconds::from_seconds(0.004);
const MAX_PITCH_RAD: f32 = 0.27;
const MAX_RATE_RAD_S: f32 = 12.0;
const MAX_SPEED: Speed = Speed::from_meters_per_second(40.0);
const MAX_IQ: Current = Current::from_amps(150.0);
const MAX_ISSUED: Current = Current::from_amps(60.0);

const MOTOR_LAG: VescSeconds = VescSeconds::from_seconds(0.002);
const CURRENT_CORRECTION_GAIN: f32 = 0.65;
const MAX_SPEED_STEP_ACCEL_MPS2: f32 = 25.0;
const SURGE_TAU: VescSeconds = VescSeconds::from_seconds(0.5);
const DECK_INERTIA: f32 = 0.5;
const ANKLE_STIFFNESS: f32 = 120.0;
const ANKLE_DAMPING: f32 = 6.0;
const DISTURBANCE_TAU: VescSeconds = VescSeconds::from_seconds(0.025);
const MAX_DISTURBANCE: Torque = Torque::from_newton_meters(80.0);

/// Time-aligned observations. Positive pitch and rate mean nose down.
#[derive(Clone, Copy, Debug)]
pub struct Observation {
    /// Pitch relative to level, positive nose down.
    pub pitch: Angle,
    /// Pitch rate, positive nose down.
    pub rate: AngularVelocity,
    /// Axle velocity along the ground.
    pub speed: Speed,
    /// Measured mean q-axis current during the preceding interval.
    pub iq: Current,
    /// Elapsed measurement time.
    pub dt: VescSeconds,
}

/// Signed current authority in A after all independent limits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    /// Negative direction (zero if unavailable).
    low: Current,
    /// Positive direction (zero if unavailable).
    high: Current,
}

/// Reason current authority could not be parsed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoundsError {
    /// A limit is not finite.
    NonFinite,
    /// The negative limit is outside `-60..=0` A.
    LowOutOfRange,
    /// The positive limit is outside `0..=60` A.
    HighOutOfRange,
    /// The interval is empty or inverted.
    EmptyOrInverted,
}

impl core::fmt::Display for BoundsError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{self:?}")
    }
}
impl core::error::Error for BoundsError {}

fn parse_finite_current(amps: f32) -> Result<Current, BoundsError> {
    if amps.is_finite() {
        Ok(Current::from_amps(amps))
    } else {
        Err(BoundsError::NonFinite)
    }
}

fn parse_low_bound(low: Current) -> Result<Current, BoundsError> {
    if (-MAX_AUTHORITY..=Current::ZERO).contains(&low) {
        Ok(low)
    } else {
        Err(BoundsError::LowOutOfRange)
    }
}

fn parse_high_bound(high: Current) -> Result<Current, BoundsError> {
    if (Current::ZERO..=MAX_AUTHORITY).contains(&high) {
        Ok(high)
    } else {
        Err(BoundsError::HighOutOfRange)
    }
}

fn parse_ordered_bounds(low: Current, high: Current) -> Result<Bounds, BoundsError> {
    if low < high {
        Ok(Bounds { low, high })
    } else {
        Err(BoundsError::EmptyOrInverted)
    }
}

impl Bounds {
    /// Parse signed current authority, enforcing current range and ordering.
    ///
    /// # Errors
    ///
    /// Returns [`BoundsError`] if a limit is non-finite, out of range, or ordered incorrectly.
    pub fn parse(low: f32, high: f32) -> Result<Self, BoundsError> {
        let low = parse_finite_current(low)?;
        let high = parse_finite_current(high)?;
        let low = parse_low_bound(low)?;
        let high = parse_high_bound(high)?;
        parse_ordered_bounds(low, high)
    }

    /// Project an observation into the feasible current and state envelope.
    ///
    /// # Errors
    ///
    /// Returns [`BoundsError::NonFinite`] for a non-finite limit, or
    /// [`BoundsError::HighOutOfRange`] unless the limit is in `(0, 60]`.
    pub fn try_symmetric(limit: f32) -> Result<Self, BoundsError> {
        let high = parse_high_bound(parse_finite_current(limit)?)?;
        parse_ordered_bounds(-high, high).map_err(|_| BoundsError::HighOutOfRange)
    }

    pub(crate) const fn from_validated(low: f32, high: f32) -> Self {
        Self {
            low: Current::from_amps(low),
            high: Current::from_amps(high),
        }
    }

    /// Negative current authority in amps.
    #[must_use]
    pub const fn low(self) -> f32 {
        self.low.as_amps()
    }

    /// Positive current authority in amps.
    #[must_use]
    pub const fn high(self) -> f32 {
        self.high.as_amps()
    }

    /// Negative current authority.
    #[must_use]
    pub const fn low_current(self) -> Current {
        self.low
    }

    /// Positive current authority.
    #[must_use]
    pub const fn high_current(self) -> Current {
        self.high
    }

    /// Whether authority is available in both current directions.
    #[must_use]
    pub const fn bidirectional(self) -> bool {
        self.low.is_negative() && self.high.is_positive()
    }

    /// Equal current authority in either direction.
    pub(crate) fn project(self, x: f32) -> f32 {
        Current::from_amps(x).clamp(self.low, self.high).as_amps()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[expect(
    clippy::enum_variant_names,
    reason = "each variant names the specific sample field that failed validation"
)]
enum BalanceSampleError {
    DtOutOfRange,
    PitchOutOfRange,
    RateOutOfRange,
    SpeedOutOfRange,
    IqOutOfRange,
    IssuedOutOfRange,
}

fn parse_dt(dt: VescSeconds) -> Result<VescSeconds, BalanceSampleError> {
    if dt.is_finite() && DT_RANGE.contains(&dt) {
        Ok(dt)
    } else {
        Err(BalanceSampleError::DtOutOfRange)
    }
}

fn parse_pitch(pitch: Angle) -> Result<Angle, BalanceSampleError> {
    if pitch.is_finite() && pitch.as_radians().abs() <= MAX_PITCH_RAD {
        Ok(pitch)
    } else {
        Err(BalanceSampleError::PitchOutOfRange)
    }
}

fn parse_rate(rate: AngularVelocity) -> Result<AngularVelocity, BalanceSampleError> {
    if rate.is_finite() && rate.as_radians_per_second().abs() <= MAX_RATE_RAD_S {
        Ok(rate)
    } else {
        Err(BalanceSampleError::RateOutOfRange)
    }
}

fn parse_speed(speed: Speed) -> Result<Speed, BalanceSampleError> {
    if speed.is_finite() && speed.abs() <= MAX_SPEED {
        Ok(speed)
    } else {
        Err(BalanceSampleError::SpeedOutOfRange)
    }
}

fn parse_iq(iq: Current) -> Result<Current, BalanceSampleError> {
    if iq.is_finite() && iq.abs() <= MAX_IQ {
        Ok(iq)
    } else {
        Err(BalanceSampleError::IqOutOfRange)
    }
}

fn parse_issued(issued: Current) -> Result<Current, BalanceSampleError> {
    if issued.is_finite() && issued.abs() <= MAX_ISSUED {
        Ok(issued)
    } else {
        Err(BalanceSampleError::IssuedOutOfRange)
    }
}

#[derive(Clone, Copy, Debug)]
struct ValidatedBalanceSample {
    pitch: Angle,
    rate: AngularVelocity,
    speed: Speed,
    iq: Current,
    dt: VescSeconds,
    issued: Current,
}

impl ValidatedBalanceSample {
    fn parse(s: Observation, issued: Current) -> Result<Self, BalanceSampleError> {
        Ok(Self {
            dt: parse_dt(s.dt)?,
            pitch: parse_pitch(s.pitch)?,
            rate: parse_rate(s.rate)?,
            speed: parse_speed(s.speed)?,
            iq: parse_iq(s.iq)?,
            issued: parse_issued(issued)?,
        })
    }

    const fn as_observation(self) -> Observation {
        Observation {
            pitch: self.pitch,
            rate: self.rate,
            speed: self.speed,
            iq: self.iq,
            dt: self.dt,
        }
    }

    const fn as_previous(self) -> PreviousSample {
        PreviousSample {
            rate: self.rate,
            speed: self.speed,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct PreviousSample {
    rate: AngularVelocity,
    speed: Speed,
}

/// Five measured intervals from acquisition to command entry in the test rig.
/// Retain only issued commands. An inhibited actuator never fills this queue
/// with hypothetical predictions.
#[derive(Default)]
pub struct Controller {
    previous: Option<PreviousSample>,
    pending: [Current; 5],
    surge: Speed,
    disturbance: Torque,
    current: Current,
    plan: [f32; 4],
}

// 1 - exp(-x), via the [2/2] Pade approximation. Only used for 0 <= x <= 2.
pub(crate) fn relax(x: f32) -> f32 {
    12. * x / (12. + x * (6. + x))
}

fn advance_current_estimate(
    current: Current,
    delivered: Current,
    iq: Current,
    dt: VescSeconds,
) -> Current {
    let ratio = dt / MOTOR_LAG;
    let fraction = relax(ratio);
    let mean = current + (delivered - current).scaled_by(1.0 - fraction / ratio);
    (current
        + (delivered - current).scaled_by(fraction)
        + (iq - mean).scaled_by(CURRENT_CORRECTION_GAIN))
    .clamp(-MAX_AUTHORITY, MAX_AUTHORITY)
}

fn advance_surge_estimate(
    surge: Speed,
    speed: Speed,
    previous_speed: Speed,
    dt: VescSeconds,
) -> Speed {
    let max_step = Speed::from_meters_per_second(MAX_SPEED_STEP_ACCEL_MPS2 * dt.as_seconds());
    surge.scaled_by(1.0 - relax(dt / SURGE_TAU))
        + (speed - previous_speed).clamp(-max_step, max_step)
}

fn advance_disturbance_estimate(
    disturbance: Torque,
    sample: ValidatedBalanceSample,
    previous_rate: AngularVelocity,
    iq: Current,
) -> Torque {
    let rate_rad_s = sample.rate.as_radians_per_second();
    let torque = Torque::from_newton_meters(
        DECK_INERTIA * (rate_rad_s - previous_rate.as_radians_per_second())
            / sample.dt.as_seconds()
            + KT * iq.as_amps()
            + ANKLE_STIFFNESS * sample.pitch.as_radians()
            + ANKLE_DAMPING * rate_rad_s,
    );
    (disturbance + (torque - disturbance).scaled_by(relax(sample.dt / DISTURBANCE_TAU)))
        .clamp(-MAX_DISTURBANCE, MAX_DISTURBANCE)
}

impl Controller {
    /// Advance the observer and return a proposal. The caller supplies the
    /// current actually issued last tick, zero during passive measurement.
    /// Invalid data clears the observer, delayed commands and warm start.
    pub fn update(&mut self, s: Observation, issued: Current, bounds: Bounds) -> Option<Current> {
        let Ok(sample) = ValidatedBalanceSample::parse(s, issued) else {
            *self = Self::default();
            return None;
        };
        self.step_validated(sample, bounds)
    }

    fn step_validated(
        &mut self,
        sample: ValidatedBalanceSample,
        bounds: Bounds,
    ) -> Option<Current> {
        let iq = sample.iq.clamp(-MAX_AUTHORITY, MAX_AUTHORITY);
        // Keep this fixed delay in registers. A slice rotation links memmove on ARM.
        let [delivered, next, second, third, fourth] = self.pending;
        self.pending = [next, second, third, fourth, sample.issued];
        if let Some(last) = self.previous {
            self.current = advance_current_estimate(self.current, delivered, iq, sample.dt);
            self.surge = advance_surge_estimate(self.surge, sample.speed, last.speed, sample.dt);
            self.disturbance =
                advance_disturbance_estimate(self.disturbance, sample, last.rate, iq);
        } else {
            self.current = iq;
        }
        self.previous = Some(sample.as_previous());
        let mut state = Model::new(
            sample.as_observation(),
            self.current.as_amps(),
            self.surge.as_meters_per_second(),
            self.disturbance.as_newton_meters(),
        );
        for &queued in &self.pending {
            state.advance(queued.as_amps());
        }
        if let Some(plan) = optimize(state, self.plan, sample.issued.as_amps(), bounds) {
            self.plan = plan;
            let [proposal, ..] = plan;
            Some(Current::from_amps(proposal))
        } else {
            *self = Self::default();
            None
        }
    }
}

#[cfg(test)]
mod tests;
