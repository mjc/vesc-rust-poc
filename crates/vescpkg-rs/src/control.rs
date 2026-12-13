//! Allocation-free control and signal-conditioning utilities.

use core::time::Duration;

#[allow(
    clippy::cast_precision_loss,
    reason = "Cortex-M4F converts u32 seconds/nanos in hardware without 64-bit soft-float helpers"
)]
fn duration_secs_f32(duration: Duration) -> Option<f32> {
    let secs = u32::try_from(duration.as_secs()).ok()?;
    Some((secs as f32) + (duration.subsec_nanos() as f32) * 1.0e-9)
}

#[allow(
    clippy::cast_precision_loss,
    reason = "the fallback intentionally rounds the largest representable u32 duration"
)]
fn duration_secs_f32_saturating(duration: Duration) -> f32 {
    duration_secs_f32(duration).unwrap_or(u32::MAX as f32)
}

/// Configuration supplied to a control utility is invalid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlConfigError {
    /// A low-pass filter time constant is zero or cannot be represented as `f32` seconds.
    InvalidTimeConstant,
    /// A low-pass filter cutoff frequency is not finite and positive.
    InvalidCutoffFrequency,
    /// A slew-rate limit is not finite and positive.
    InvalidRateLimit,
    /// Hysteresis thresholds are non-finite or reversed.
    InvalidThresholds,
    /// PID values are non-finite or their bounds are reversed.
    InvalidPidConfig,
}

impl core::fmt::Display for ControlConfigError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str(match self {
            Self::InvalidTimeConstant => "time constant must be finite and greater than zero",
            Self::InvalidCutoffFrequency => "cutoff frequency must be finite and greater than zero",
            Self::InvalidRateLimit => "rate limits must be finite and greater than zero",
            Self::InvalidThresholds => "thresholds must be finite and ordered",
            Self::InvalidPidConfig => "PID gains and bounds must be finite and ordered",
        })
    }
}

impl core::error::Error for ControlConfigError {}

/// First-order low-pass filter using the stable backward-Euler update.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LowPassFilter {
    tau_seconds: f32,
    value: Option<f32>,
}

impl LowPassFilter {
    /// Creates a filter with the given positive time constant.
    ///
    /// # Errors
    ///
    /// Returns [`ControlConfigError::InvalidTimeConstant`] when `tau` is zero or
    /// its seconds representation is not finite.
    pub fn from_time_constant(tau: Duration) -> Result<Self, ControlConfigError> {
        let Some(tau_seconds) = duration_secs_f32(tau) else {
            return Err(ControlConfigError::InvalidTimeConstant);
        };
        if tau.is_zero() || !tau_seconds.is_finite() {
            return Err(ControlConfigError::InvalidTimeConstant);
        }
        Ok(Self {
            tau_seconds,
            value: None,
        })
    }

    /// Creates a filter from a positive cutoff frequency in hertz.
    ///
    /// # Errors
    ///
    /// Returns [`ControlConfigError::InvalidCutoffFrequency`] when the cutoff
    /// is non-finite, non-positive, or yields an invalid time constant.
    pub fn from_cutoff_hz(cutoff_hz: f32) -> Result<Self, ControlConfigError> {
        if !cutoff_hz.is_finite() || cutoff_hz <= 0.0 {
            return Err(ControlConfigError::InvalidCutoffFrequency);
        }
        let tau_seconds = 1.0 / (2.0 * core::f32::consts::PI * cutoff_hz);
        if !tau_seconds.is_finite() || tau_seconds <= 0.0 {
            return Err(ControlConfigError::InvalidCutoffFrequency);
        }
        Ok(Self {
            tau_seconds,
            value: None,
        })
    }

    /// Updates the filter and returns its current output, if initialized.
    ///
    /// Non-finite samples are ignored. The first finite sample initializes the
    /// filter, and zero elapsed time holds the current output.
    pub fn update(&mut self, sample: f32, dt: Duration) -> Option<f32> {
        if !sample.is_finite() {
            return self.value;
        }
        let Some(current) = self.value else {
            self.value = Some(sample);
            return self.value;
        };
        let dt_seconds = duration_secs_f32_saturating(dt);
        if dt.is_zero() {
            return self.value;
        }
        let alpha = if dt_seconds >= self.tau_seconds {
            1.0 / (1.0 + self.tau_seconds / dt_seconds)
        } else {
            let ratio = dt_seconds / self.tau_seconds;
            ratio / (1.0 + ratio)
        };
        let next = current + alpha * (sample - current);
        self.value = Some(next);
        self.value
    }

    /// Returns the current output, if the filter has received a finite sample.
    #[must_use]
    pub const fn value(&self) -> Option<f32> {
        self.value
    }

    /// Clears the filter's initialized state.
    pub fn reset(&mut self) {
        self.value = None;
    }
}

/// Rate limiter with independent rising and falling limits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SlewRateLimiter {
    rise_rate: f32,
    fall_rate: f32,
    value: Option<f32>,
}

impl SlewRateLimiter {
    /// Creates a limiter with the same positive rate in both directions.
    ///
    /// # Errors
    ///
    /// Returns [`ControlConfigError::InvalidRateLimit`] when the rate is not
    /// finite and greater than zero.
    pub fn new(max_rate_per_second: f32) -> Result<Self, ControlConfigError> {
        Self::asymmetric(max_rate_per_second, max_rate_per_second)
    }

    /// Creates a limiter with separate positive rise and fall rates.
    ///
    /// # Errors
    ///
    /// Returns [`ControlConfigError::InvalidRateLimit`] when either rate is
    /// not finite and greater than zero.
    pub fn asymmetric(
        rise_rate_per_second: f32,
        fall_rate_per_second: f32,
    ) -> Result<Self, ControlConfigError> {
        if !rise_rate_per_second.is_finite()
            || rise_rate_per_second <= 0.0
            || !fall_rate_per_second.is_finite()
            || fall_rate_per_second <= 0.0
        {
            return Err(ControlConfigError::InvalidRateLimit);
        }
        Ok(Self {
            rise_rate: rise_rate_per_second,
            fall_rate: fall_rate_per_second,
            value: None,
        })
    }

    /// Moves toward a finite target by no more than the configured rate times `dt`.
    pub fn update(&mut self, target: f32, dt: Duration) -> Option<f32> {
        if !target.is_finite() {
            return self.value;
        }
        let Some(current) = self.value else {
            self.value = Some(target);
            return self.value;
        };
        let dt_seconds = duration_secs_f32_saturating(dt);
        let max_rise = self.rise_rate * dt_seconds;
        let max_fall = self.fall_rate * dt_seconds;
        let delta = target - current;
        let limited = if delta > max_rise {
            max_rise
        } else if delta < -max_fall {
            -max_fall
        } else {
            delta
        };
        self.value = Some(current + limited);
        self.value
    }

    /// Returns the current output, if initialized.
    #[must_use]
    pub const fn value(&self) -> Option<f32> {
        self.value
    }

    /// Clears the limiter's initialized state.
    pub fn reset(&mut self) {
        self.value = None;
    }
}

/// Two thresholds that retain their state inside the deadband.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HysteresisThreshold {
    clear_below: f32,
    trigger_above: f32,
    active: bool,
}

impl HysteresisThreshold {
    /// Creates a threshold pair where the clear level is at or below the trigger level.
    ///
    /// # Errors
    ///
    /// Returns [`ControlConfigError::InvalidThresholds`] for non-finite or
    /// reversed thresholds.
    pub fn new(clear_below: f32, trigger_above: f32) -> Result<Self, ControlConfigError> {
        if !clear_below.is_finite() || !trigger_above.is_finite() || clear_below > trigger_above {
            return Err(ControlConfigError::InvalidThresholds);
        }
        Ok(Self {
            clear_below,
            trigger_above,
            active: false,
        })
    }

    /// Updates the state; non-finite samples leave it unchanged.
    pub fn update(&mut self, sample: f32) -> bool {
        if sample.is_finite() {
            if sample >= self.trigger_above {
                self.active = true;
            } else if sample <= self.clear_below {
                self.active = false;
            }
        }
        self.active
    }

    /// Returns whether the threshold is active.
    #[must_use]
    pub const fn is_active(&self) -> bool {
        self.active
    }

    /// Clears the active state.
    pub fn reset(&mut self) {
        self.active = false;
    }
}

/// Accumulates how long a boolean condition has remained true.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DebounceTimer {
    required: Duration,
    elapsed: Duration,
}

impl DebounceTimer {
    /// Creates a timer that activates after `required` continuous time.
    #[must_use]
    pub const fn new(required: Duration) -> Self {
        Self {
            required,
            elapsed: Duration::ZERO,
        }
    }

    /// Updates elapsed time and returns whether the debounce interval is complete.
    pub fn update(&mut self, condition: bool, dt: Duration) -> bool {
        if !condition {
            self.elapsed = Duration::ZERO;
            return false;
        }
        self.elapsed = self.elapsed.saturating_add(dt).min(self.required);
        self.elapsed >= self.required
    }

    /// Returns the accumulated duration, capped at the required duration.
    #[must_use]
    pub const fn elapsed(&self) -> Duration {
        self.elapsed
    }

    /// Returns whether the required duration has elapsed.
    #[must_use]
    pub fn is_active(&self) -> bool {
        self.elapsed >= self.required
    }

    /// Clears accumulated time.
    pub fn reset(&mut self) {
        self.elapsed = Duration::ZERO;
    }
}

/// Gains and output and integral bounds for a PID controller.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PidConfig {
    /// Proportional gain.
    pub kp: f32,
    /// Integral gain.
    pub ki: f32,
    /// Derivative gain.
    pub kd: f32,
    /// Minimum controller output.
    pub output_min: f32,
    /// Maximum controller output.
    pub output_max: f32,
    /// Minimum accumulated integral error.
    pub integral_min: f32,
    /// Maximum accumulated integral error.
    pub integral_max: f32,
}

/// PID controller with clamped integral state and derivative-on-measurement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PidController {
    config: PidConfig,
    integral: f32,
    previous_measurement: Option<f32>,
}

impl PidController {
    /// Creates a controller after validating all gains and bounds.
    ///
    /// # Errors
    ///
    /// Returns [`ControlConfigError::InvalidPidConfig`] when a field is
    /// non-finite or either minimum exceeds its maximum.
    pub fn new(config: PidConfig) -> Result<Self, ControlConfigError> {
        let finite = config.kp.is_finite()
            && config.ki.is_finite()
            && config.kd.is_finite()
            && config.output_min.is_finite()
            && config.output_max.is_finite()
            && config.integral_min.is_finite()
            && config.integral_max.is_finite();
        if !finite
            || config.output_min > config.output_max
            || config.integral_min > config.integral_max
        {
            return Err(ControlConfigError::InvalidPidConfig);
        }
        Ok(Self {
            config,
            integral: 0.0,
            previous_measurement: None,
        })
    }

    /// Computes a bounded output, returning `None` for non-finite inputs.
    ///
    /// The derivative is taken from measurement changes, preventing a setpoint
    /// step from producing a derivative kick. A zero `dt` skips integral and
    /// derivative updates.
    pub fn update(&mut self, setpoint: f32, measurement: f32, dt: Duration) -> Option<f32> {
        if !setpoint.is_finite() || !measurement.is_finite() {
            return None;
        }
        let error = setpoint - measurement;
        if !dt.is_zero() {
            let dt_seconds = duration_secs_f32_saturating(dt);
            self.integral = (self.integral + error * dt_seconds)
                .clamp(self.config.integral_min, self.config.integral_max);
        }
        let derivative = if dt.is_zero() {
            0.0
        } else if let Some(previous) = self.previous_measurement {
            -self.config.kd * (measurement - previous) / duration_secs_f32_saturating(dt)
        } else {
            0.0
        };
        self.previous_measurement = Some(measurement);
        let output = (self.config.kp * error + self.config.ki * self.integral + derivative)
            .clamp(self.config.output_min, self.config.output_max);
        Some(output)
    }

    /// Returns the accumulated, clamped integral error.
    #[must_use]
    pub const fn integral(&self) -> f32 {
        self.integral
    }

    /// Clears the integral and previous-measurement state.
    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.previous_measurement = None;
    }
}
