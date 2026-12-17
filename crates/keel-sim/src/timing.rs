//! Separate delay lines for sampled sensors and the realized current.

use vescpkg_rs_units::mechanics::{Current, Seconds};

use crate::state::TimeStep;

#[cfg(test)]
mod tests;

#[derive(Clone, Debug)]
struct Delay<T, const N: usize> {
    slots: [Option<T>; N],
    next: usize,
}

impl<T: Copy, const N: usize> Default for Delay<T, N> {
    fn default() -> Self {
        Self {
            slots: [None; N],
            next: 0,
        }
    }
}

impl<T, const N: usize> Delay<T, N> {
    fn push(&mut self, input: Option<T>) -> Option<T> {
        if N == 0 {
            return input;
        }
        let slot = self.slots.get_mut(self.next)?;
        let old = core::mem::replace(slot, input);
        self.next += 1;
        if self.next >= N {
            self.next = 0;
        }
        old
    }
}

/// A measurement with its original acquisition tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reading<T> {
    /// Hardware reading at capture time.
    pub value: T,
    /// Acquisition tick in the caller's timebase.
    pub tick: u32,
}

impl<T> Reading<T> {
    /// Elapsed ticks assuming less than one full clock period between readings.
    #[must_use]
    pub const fn age(&self, now: u32) -> u32 {
        now.wrapping_sub(self.tick)
    }
}

/// One independently delayed measurement channel. `N` is a count of simulation
/// steps. Use the acquisition tick to measure age under timing jitter.
#[derive(Clone, Debug)]
pub struct Sensor<T, const N: usize> {
    line: Delay<Reading<T>, N>,
    latest: Option<Reading<T>>,
}

impl<T: Copy, const N: usize> Default for Sensor<T, N> {
    fn default() -> Self {
        Self {
            line: Delay::default(),
            latest: None,
        }
    }
}

impl<T: Copy, const N: usize> Sensor<T, N> {
    /// Call once per step, passing `None` when acquisition stalls. Old readings
    /// retain their original timestamp, even when an identical value repeats.
    pub fn sample(&mut self, tick: u32, value: Option<T>) -> Option<Reading<T>> {
        let capture = value.map(|value| Reading { value, tick });
        if let Some(arrived) = self.line.push(capture) {
            self.latest = Some(arrived);
        }
        self.latest
    }
}

/// Validation failure for actuator current, authority, or lag parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimingError {
    /// Current value is `NaN` or infinite.
    NonFiniteCurrent,
    /// Authority bounds are non-finite, inverted, exclude zero, or have infinite span.
    InvalidCurrentAuthority,
    /// Motor lag time constant is negative or non-finite.
    InvalidMotorLag,
}

impl core::fmt::Display for TimingError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::NonFiniteCurrent => f.write_str("current must be finite"),
            Self::InvalidCurrentAuthority => f.write_str(
                "current authority bounds must be finite, include zero, and have finite span",
            ),
            Self::InvalidMotorLag => f.write_str("motor lag must be finite and non-negative"),
        }
    }
}

impl core::error::Error for TimingError {}

/// Finite electrical current validated at the simulation boundary.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FiniteCurrent(Current);

impl FiniteCurrent {
    /// Zero current.
    pub const ZERO: Self = Self(Current::ZERO);

    /// Construct a validated finite current.
    ///
    /// # Errors
    ///
    /// Returns [`TimingError::NonFiniteCurrent`] when `current` is `NaN` or infinite.
    pub fn try_new(current: Current) -> Result<Self, TimingError> {
        if current.is_finite() {
            Ok(Self(current))
        } else {
            Err(TimingError::NonFiniteCurrent)
        }
    }

    /// Return the validated current value.
    #[must_use]
    pub const fn current(self) -> Current {
        self.0
    }
}

/// Signed feasible current interval `[min, max]` that always includes zero.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurrentAuthority {
    min: Current,
    max: Current,
}

impl CurrentAuthority {
    /// Construct a validated current authority interval `[min, max]`.
    ///
    /// # Errors
    ///
    /// Returns [`TimingError::InvalidCurrentAuthority`] when either bound is
    /// non-finite, `min > 0`, `max < 0`, or `max - min` overflows to infinity.
    pub fn try_new(min: Current, max: Current) -> Result<Self, TimingError> {
        if min.is_finite()
            && max.is_finite()
            && min.as_amps() <= 0.0
            && max.as_amps() >= 0.0
            && (max.as_amps() - min.as_amps()).is_finite()
        {
            Ok(Self { min, max })
        } else {
            Err(TimingError::InvalidCurrentAuthority)
        }
    }

    /// Construct a symmetric current authority interval `[-limit, limit]`.
    ///
    /// # Errors
    ///
    /// Returns [`TimingError::InvalidCurrentAuthority`] when `limit` is negative,
    /// non-finite, or `2 * limit` overflows to infinity.
    pub fn symmetric(limit: Current) -> Result<Self, TimingError> {
        if limit.is_finite() && limit.as_amps() >= 0.0 {
            Self::try_new(-limit, limit)
        } else {
            Err(TimingError::InvalidCurrentAuthority)
        }
    }

    /// Return the lower current bound.
    #[must_use]
    pub const fn min(self) -> Current {
        self.min
    }

    /// Return the upper current bound.
    #[must_use]
    pub const fn max(self) -> Current {
        self.max
    }

    /// Clamp `current` into `[self.min(), self.max()]`.
    #[must_use]
    pub const fn clamp(self, current: FiniteCurrent) -> FiniteCurrent {
        FiniteCurrent(current.current().clamp(self.min, self.max))
    }

    /// Return `true` when `current` lies within `[self.min(), self.max()]`.
    #[must_use]
    pub const fn contains(self, current: Current) -> bool {
        current.as_amps() >= self.min.as_amps() && current.as_amps() <= self.max.as_amps()
    }
}

/// Non-negative, finite first-order motor current time constant.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorLag(Seconds);

impl MotorLag {
    /// Zero motor lag (instantaneous step response).
    pub const ZERO: Self = Self(Seconds::ZERO);

    /// Construct a validated motor lag duration.
    ///
    /// # Errors
    ///
    /// Returns [`TimingError::InvalidMotorLag`] when `duration` is negative or non-finite.
    pub fn try_new(duration: Seconds) -> Result<Self, TimingError> {
        if duration.is_finite() && duration.as_seconds() >= 0.0 {
            Ok(Self(duration))
        } else {
            Err(TimingError::InvalidMotorLag)
        }
    }

    /// Return the validated lag time constant.
    #[must_use]
    pub const fn duration(self) -> Seconds {
        self.0
    }
}

/// Current delivered over one interval of constant authority and demand.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Delivered {
    mean: Current,
    end: Current,
    limited: bool,
}

impl Delivered {
    /// Mean current for computing mechanical impulse.
    #[must_use]
    pub const fn mean(self) -> Current {
        self.mean
    }

    /// Current at the end of the interval.
    #[must_use]
    pub const fn end(self) -> Current {
        self.end
    }

    /// Return `true` when the delayed target or starting current exceeded instantaneous authority.
    #[must_use]
    pub const fn is_limited(self) -> bool {
        self.limited
    }
}

/// Delayed first-order motor response, initially at rest.
#[derive(Clone, Debug, Default)]
pub struct Drive<const N: usize> {
    commands: Delay<FiniteCurrent, N>,
    current: FiniteCurrent,
}

fn step_response_gains(dt: TimeStep, lag: MotorLag) -> (f64, f64) {
    // Exact integral of the step response. The series avoids losing the
    // entire mean increment when dt is tiny relative to the time constant.
    let ratio = if lag.duration().is_zero() {
        f64::INFINITY
    } else {
        dt.duration() / lag.duration()
    };
    let gain = -(-ratio).exp_m1();
    let mean_gain = if ratio < 1e-5 {
        ratio * (0.5 - ratio / 6.0)
    } else {
        1.0 - gain / ratio
    };
    (gain, mean_gain)
}

impl<const N: usize> Drive<N> {
    /// Advance by `dt`. `authority` is the signed feasible interval at the motor
    /// now, independent of authority at command issue time. This ideal hard limit
    /// omits firmware modulation and winding transients.
    pub fn advance(
        &mut self,
        request: FiniteCurrent,
        authority: CurrentAuthority,
        dt: TimeStep,
        lag: MotorLag,
    ) -> Delivered {
        let delayed = self.commands.push(Some(request)).unwrap_or_default();
        let start = authority.clamp(self.current);
        let target = authority.clamp(delayed);
        let limited =
            !authority.contains(delayed.current()) || !authority.contains(self.current.current());
        let (gain, mean_gain) = step_response_gains(dt, lag);
        let start_a = start.current().as_amps();
        let target_a = target.current().as_amps();
        let at = |weight: f64| {
            authority.clamp(FiniteCurrent(Current::from_amps(
                start_a + (target_a - start_a) * weight,
            )))
        };
        self.current = at(gain);
        Delivered {
            mean: at(mean_gain).current(),
            end: self.current.current(),
            limited,
        }
    }
}
