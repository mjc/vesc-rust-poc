//! Predictive bench controller. No firmware access or motor output.
//! Uses the nominal 100 ms horizon and inertia of the Predictive experiment.

mod horizon;

use core::ops::RangeInclusive;

use horizon::{Model, optimize};
use vescpkg_rs_units::{Current, Speed, Torque, VescSeconds};

const MAX_AUTHORITY: Current = Current::from_amps(60.0);
const DT_RANGE: RangeInclusive<f32> = 0.0005..=0.004;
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
const NOMINAL_KT: f32 = 0.62775;
const ANKLE_STIFFNESS: f32 = 120.0;
const ANKLE_DAMPING: f32 = 6.0;
const DISTURBANCE_TAU: VescSeconds = VescSeconds::from_seconds(0.025);
const MAX_DISTURBANCE: Torque = Torque::from_newton_meters(80.0);

/// Time-aligned observations. Positive pitch and rate mean nose down.
#[derive(Clone, Copy, Debug)]
pub struct Observation {
    /// Pitch relative to level, radians.
    pub pitch: f32,
    /// Pitch rate, radians/s.
    pub rate: f32,
    /// Axle velocity along the ground, m/s.
    pub speed: f32,
    /// Measured mean q-axis current during the preceding interval, A.
    pub iq: f32,
    /// Elapsed measurement time, seconds.
    pub dt: f32,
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

    /// Equal current authority in either direction.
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
#[expect(clippy::enum_variant_names)]
enum BalanceSampleError {
    DtOutOfRange,
    PitchOutOfRange,
    RateOutOfRange,
    SpeedOutOfRange,
    IqOutOfRange,
    IssuedOutOfRange,
}

fn parse_dt(dt_s: f32) -> Result<VescSeconds, BalanceSampleError> {
    if DT_RANGE.contains(&dt_s) {
        Ok(VescSeconds::from_seconds(dt_s))
    } else {
        Err(BalanceSampleError::DtOutOfRange)
    }
}

fn parse_pitch(pitch_rad: f32) -> Result<f32, BalanceSampleError> {
    if pitch_rad.abs() <= MAX_PITCH_RAD {
        Ok(pitch_rad)
    } else {
        Err(BalanceSampleError::PitchOutOfRange)
    }
}

fn parse_rate(rate_rad_s: f32) -> Result<f32, BalanceSampleError> {
    if rate_rad_s.abs() <= MAX_RATE_RAD_S {
        Ok(rate_rad_s)
    } else {
        Err(BalanceSampleError::RateOutOfRange)
    }
}

fn parse_speed(speed_mps: f32) -> Result<Speed, BalanceSampleError> {
    if speed_mps.abs() <= MAX_SPEED.as_meters_per_second() {
        Ok(Speed::from_meters_per_second(speed_mps))
    } else {
        Err(BalanceSampleError::SpeedOutOfRange)
    }
}

fn parse_iq(iq_a: f32) -> Result<Current, BalanceSampleError> {
    if iq_a.abs() <= MAX_IQ.as_amps() {
        Ok(Current::from_amps(iq_a))
    } else {
        Err(BalanceSampleError::IqOutOfRange)
    }
}

fn parse_issued(issued_a: f32) -> Result<Current, BalanceSampleError> {
    if issued_a.abs() <= MAX_ISSUED.as_amps() {
        Ok(Current::from_amps(issued_a))
    } else {
        Err(BalanceSampleError::IssuedOutOfRange)
    }
}

#[derive(Clone, Copy, Debug)]
struct ValidatedBalanceSample {
    pitch_rad: f32,
    rate_rad_s: f32,
    speed: Speed,
    iq: Current,
    dt: VescSeconds,
    issued: Current,
}

impl ValidatedBalanceSample {
    fn parse(s: Observation, issued: f32) -> Result<Self, BalanceSampleError> {
        Ok(Self {
            dt: parse_dt(s.dt)?,
            pitch_rad: parse_pitch(s.pitch)?,
            rate_rad_s: parse_rate(s.rate)?,
            speed: parse_speed(s.speed)?,
            iq: parse_iq(s.iq)?,
            issued: parse_issued(issued)?,
        })
    }

    const fn as_observation(self) -> Observation {
        Observation {
            pitch: self.pitch_rad,
            rate: self.rate_rad_s,
            speed: self.speed.as_meters_per_second(),
            iq: self.iq.as_amps(),
            dt: self.dt.as_seconds(),
        }
    }

    const fn as_previous(self) -> PreviousSample {
        PreviousSample {
            rate_rad_s: self.rate_rad_s,
            speed: self.speed,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct PreviousSample {
    rate_rad_s: f32,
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
    previous_rate_rad_s: f32,
    iq: Current,
) -> Torque {
    let torque = Torque::from_newton_meters(
        DECK_INERTIA * (sample.rate_rad_s - previous_rate_rad_s) / sample.dt.as_seconds()
            + NOMINAL_KT * iq.as_amps()
            + ANKLE_STIFFNESS * sample.pitch_rad
            + ANKLE_DAMPING * sample.rate_rad_s,
    );
    (disturbance + (torque - disturbance).scaled_by(relax(sample.dt / DISTURBANCE_TAU)))
        .clamp(-MAX_DISTURBANCE, MAX_DISTURBANCE)
}

impl Controller {
    /// Advance the observer and return a proposal. The caller supplies the
    /// current actually issued last tick, zero during passive measurement.
    /// Invalid data clears the observer, delayed commands and warm start.
    pub fn update(&mut self, s: Observation, issued: f32, bounds: Bounds) -> Option<f32> {
        let Ok(sample) = ValidatedBalanceSample::parse(s, issued) else {
            *self = Self::default();
            return None;
        };
        self.step_validated(sample, bounds).map(Current::as_amps)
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
                advance_disturbance_estimate(self.disturbance, sample, last.rate_rad_s, iq);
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
