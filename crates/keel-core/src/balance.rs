//! Predictive bench controller. No firmware access or motor output.
//! Uses the nominal 100 ms horizon and inertia of the Predictive experiment.

mod horizon;
use horizon::{Model, optimize};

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
    low: f32,
    /// Positive direction (zero if unavailable).
    high: f32,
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

impl Bounds {
    /// Parse signed current authority, enforcing current range and ordering.
    ///
    /// # Errors
    ///
    /// Returns [`BoundsError`] if a limit is non-finite, out of range, or ordered incorrectly.
    pub fn parse(low: f32, high: f32) -> Result<Self, BoundsError> {
        if !low.is_finite() || !high.is_finite() {
            return Err(BoundsError::NonFinite);
        }
        if !(-60.0..=0.0).contains(&low) {
            return Err(BoundsError::LowOutOfRange);
        }
        if !(0.0..=60.0).contains(&high) {
            return Err(BoundsError::HighOutOfRange);
        }
        if low >= high {
            return Err(BoundsError::EmptyOrInverted);
        }
        Ok(Self { low, high })
    }

    /// Equal current authority in either direction.
    ///
    /// # Errors
    ///
    /// Returns [`BoundsError::NonFinite`] for a non-finite limit, or
    /// [`BoundsError::HighOutOfRange`] unless the limit is in `(0, 60]`.
    pub fn try_symmetric(limit: f32) -> Result<Self, BoundsError> {
        if !limit.is_finite() {
            return Err(BoundsError::NonFinite);
        }
        if !(limit > 0.0 && limit <= 60.0) {
            return Err(BoundsError::HighOutOfRange);
        }
        Ok(Self {
            low: -limit,
            high: limit,
        })
    }

    pub(crate) const fn from_validated(low: f32, high: f32) -> Self {
        Self { low, high }
    }

    /// Negative current authority in amps.
    #[must_use]
    pub const fn low(self) -> f32 {
        self.low
    }

    /// Positive current authority in amps.
    #[must_use]
    pub const fn high(self) -> f32 {
        self.high
    }

    /// Whether authority is available in both current directions.
    #[must_use]
    pub const fn bidirectional(self) -> bool {
        self.low < 0. && self.high > 0.
    }
    /// Equal current authority in either direction.
    pub(crate) fn project(self, x: f32) -> f32 {
        crate::clamp_f32(x, self.low(), self.high())
    }
}

/// Five measured intervals from acquisition to command entry in the test rig.
/// Retain only issued commands. An inhibited actuator never fills this queue
/// with hypothetical predictions.
#[derive(Default)]
pub struct Controller {
    previous: Option<Observation>,
    pending: [f32; 5],
    surge: f32,
    disturbance: f32,
    current: f32,
    plan: [f32; 4],
}

// 1 - exp(-x), via the [2/2] Pade approximation. Only used for 0 <= x <= 2.
pub(crate) fn relax(x: f32) -> f32 {
    12. * x / (12. + x * (6. + x))
}

impl Controller {
    /// Advance the observer and return a proposal. The caller supplies the
    /// current actually issued last tick, zero during passive measurement.
    /// Invalid data clears the observer, delayed commands and warm start.
    pub fn update(&mut self, s: Observation, issued: f32, bounds: Bounds) -> Option<f32> {
        if !((0.0005..=0.004).contains(&s.dt)
            && s.pitch.abs() <= 0.27
            && s.rate.abs() <= 12.
            && s.speed.abs() <= 40.
            && s.iq.abs() <= 150.
            && issued.abs() <= 60.)
        {
            *self = Self::default();
            return None;
        }
        let iq = crate::clamp_f32(s.iq, -60., 60.);
        // Keep this fixed delay in registers. A slice rotation links memmove on ARM.
        let [delivered, next, second, third, fourth] = self.pending;
        self.pending = [next, second, third, fourth, issued];
        if let Some(last) = self.previous {
            let ratio = s.dt / 0.002;
            let fraction = relax(ratio);
            let mean = self.current + (1. - fraction / ratio) * (delivered - self.current);
            self.current = crate::clamp_f32(
                self.current + fraction * (delivered - self.current) + 0.65 * (iq - mean),
                -60.,
                60.,
            );
            let max_step = 25. * s.dt;
            self.surge = (1. - relax(s.dt / 0.5)) * self.surge
                + crate::clamp_f32(s.speed - last.speed, -max_step, max_step);
            let torque =
                0.5 * (s.rate - last.rate) / s.dt + 0.62775 * iq + 120. * s.pitch + 6. * s.rate;
            self.disturbance = crate::clamp_f32(
                self.disturbance + relax(s.dt / 0.025) * (torque - self.disturbance),
                -80.,
                80.,
            );
        } else {
            self.current = iq;
        }
        self.previous = Some(s);
        let mut state = Model::new(s, self.current, self.surge, self.disturbance);
        for &queued in &self.pending {
            state.advance(queued);
        }
        if let Some(plan) = optimize(state, self.plan, issued, bounds) {
            self.plan = plan;
            Some(plan[0])
        } else {
            *self = Self::default();
            None
        }
    }
}

#[cfg(test)]
mod tests;
