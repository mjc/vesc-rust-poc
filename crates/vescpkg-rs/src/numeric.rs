use core::ops::{Add, Sub};

use crate::{
    AngleDegrees, AngularVelocity, Frequency, Ratio, Rpm, RpmPerSecond, SampleRate, VescSeconds,
};

mod smooth_setpoint;
pub use smooth_setpoint::{
    SmoothSetpoint, SmoothSetpointConfig, SmoothSetpointDirection, SmoothSetpointMultiplier,
};

/// Cursor for replacing the oldest value in a small fixed-size ring.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct FixedRingIndex<const N: usize>(u8);

impl<const N: usize> FixedRingIndex<N> {
    const VALID_LENGTH: () = assert!(N > 0 && N <= 256);

    /// Replace the current slot, advance with wraparound, and return its old value.
    pub fn replace_and_advance<T: Copy>(&mut self, values: &mut [T; N], value: T) -> T {
        let () = Self::VALID_LENGTH;
        let index = usize::from(self.0);
        let Some(slot) = values.get_mut(index) else {
            return value;
        };
        let previous = core::mem::replace(slot, value);
        self.0 = if index.saturating_add(1) == N {
            0
        } else {
            self.0.saturating_add(1)
        };
        previous
    }
}

#[cfg(feature = "math")]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum BiquadState {
    #[default]
    Bypassed,
    Active {
        a0: f32,
        a1: f32,
        a2: f32,
        b1: f32,
        b2: f32,
        z1: f32,
        z2: f32,
    },
}

/// Allocation-free direct-form biquad low-pass filter.
#[cfg(feature = "math")]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct BiquadLowPass(BiquadState);

#[cfg(feature = "math")]
#[inline]
fn biquad_tangent(radians: f32) -> f32 {
    let x = radians.min(core::f32::consts::FRAC_PI_2 - 1e-5);
    let invert = x > core::f32::consts::FRAC_PI_4;
    let u = if invert {
        core::f32::consts::FRAC_PI_2 - x
    } else {
        x
    };
    let u2 = u * u;
    let numerator = u * (135_135.0 - u2 * (17_325.0 - u2 * (378.0 - u2)));
    let denominator = 135_135.0 - u2 * (62_370.0 - u2 * (3_150.0 - 28.0 * u2));
    let tangent = numerator / denominator;
    if invert { 1.0 / tangent } else { tangent }
}

#[cfg(feature = "math")]
impl BiquadLowPass {
    /// Configure the cutoff, sample rate, and quality factor.
    pub fn configure(&mut self, frequency: Frequency, sample_rate: SampleRate, quality: f32) {
        let cutoff = frequency.as_hertz();
        let rate = sample_rate.as_hertz();
        let ratio = cutoff / rate;
        let valid = cutoff.is_finite()
            && cutoff > 0.0
            && rate.is_finite()
            && rate > 0.0
            && quality.is_finite()
            && quality > 0.0
            && ratio.is_finite()
            && ratio > 0.0;
        if !valid {
            self.0 = BiquadState::Bypassed;
            return;
        }
        let k = biquad_tangent(core::f32::consts::PI * ratio);
        let norm = 1.0 / (1.0 + k / quality + k * k);
        if !norm.is_finite() {
            self.0 = BiquadState::Bypassed;
            return;
        }
        let a0 = k * k * norm;
        let a1 = 2.0 * a0;
        let a2 = a0;
        let b1 = 2.0 * (k * k - 1.0) * norm;
        let b2 = (1.0 - k / quality + k * k) * norm;
        let (z1, z2) = match self.0 {
            BiquadState::Bypassed => (0.0, 0.0),
            BiquadState::Active { z1, z2, .. } => (z1, z2),
        };
        self.0 = BiquadState::Active {
            a0,
            a1,
            a2,
            b1,
            b2,
            z1,
            z2,
        };
    }

    /// Filter one sample, or return it unchanged while disabled.
    pub fn process(&mut self, input: f32) -> f32 {
        match &mut self.0 {
            BiquadState::Bypassed => input,
            BiquadState::Active {
                a0,
                a1,
                a2,
                b1,
                b2,
                z1,
                z2,
            } => {
                let output = input * *a0 + *z1;
                *z1 = input * *a1 + *z2 - *b1 * output;
                *z2 = input * *a2 - *b2 * output;
                output
            }
        }
    }

    /// Clear filter history without changing its configuration.
    pub fn reset(&mut self) {
        if let BiquadState::Active { z1, z2, .. } = &mut self.0 {
            *z1 = 0.0;
            *z2 = 0.0;
        }
    }
}

/// Fixed-storage motor speed and acceleration tracker.
///
/// The acceleration value is the rolling average of successive ERPM/s rates;
/// absolute ERPM is independently smoothed with the caller's chosen ratio.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorKinematics<const N: usize> {
    last_erpm: Rpm,
    smoothed_abs_erpm: Rpm,
    absolute_speed_smoothing: Ratio,
    average: RpmPerSecond,
    history: [RpmPerSecond; N],
    next: usize,
    window: usize,
}

/// Cutoff-based configuration for a fixed-storage motor kinematics tracker.
#[cfg(feature = "math")]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorKinematicsConfig {
    absolute_speed_cutoff: Frequency,
    acceleration_cutoff: Frequency,
}

#[cfg(feature = "math")]
impl MotorKinematicsConfig {
    /// Define the absolute-speed EMA and acceleration-window cutoffs.
    #[must_use]
    pub const fn new(absolute_speed_cutoff: Frequency, acceleration_cutoff: Frequency) -> Self {
        Self {
            absolute_speed_cutoff,
            acceleration_cutoff,
        }
    }

    /// Configure a tracker for one package sample rate.
    pub fn configure<const N: usize>(
        self,
        tracker: &mut MotorKinematics<N>,
        sample_rate: SampleRate,
    ) {
        let smoothing = Ratio::clamped(ema_alpha(self.absolute_speed_cutoff, sample_rate));
        let normalized_cutoff = self.acceleration_cutoff.as_hertz() / sample_rate.as_hertz();
        let window = if normalized_cutoff.is_finite() && normalized_cutoff > 0.0 {
            usize::try_from(crate::protocol_buffer::saturating_trunc_f32_to_u32(
                crate::sqrt(0.196_202 + normalized_cutoff * normalized_cutoff) / normalized_cutoff,
            ))
            .unwrap_or(N)
        } else {
            1
        };
        tracker.configure(smoothing, window);
    }
}

impl<const N: usize> Default for MotorKinematics<N> {
    fn default() -> Self {
        const {
            assert!(N > 0, "MotorKinematics capacity must be greater than zero");
        }
        Self {
            last_erpm: Rpm::ZERO,
            smoothed_abs_erpm: Rpm::ZERO,
            absolute_speed_smoothing: Ratio::from_ratio_const(0.0),
            average: RpmPerSecond::ZERO,
            history: [RpmPerSecond::ZERO; N],
            next: 0,
            window: 1,
        }
    }
}

impl<const N: usize> MotorKinematics<N> {
    /// Configure speed smoothing and the active acceleration window.
    pub fn configure(&mut self, absolute_speed_smoothing: Ratio, window: usize) {
        const {
            assert!(N > 0, "MotorKinematics capacity must be greater than zero");
        }
        self.absolute_speed_smoothing = absolute_speed_smoothing;
        let window = window.clamp(1, N);
        if self.window != window {
            self.window = window;
            self.reset_acceleration();
        }
    }

    /// Record one electrical motor-speed sample using measured elapsed time.
    pub fn record(&mut self, motor_erpm: Rpm, elapsed: VescSeconds) {
        let previous_abs_erpm = self.smoothed_abs_erpm.as_revolutions_per_minute();
        let current_abs_erpm = motor_erpm.abs().as_revolutions_per_minute();
        self.smoothed_abs_erpm = Rpm::from_revolutions_per_minute(
            previous_abs_erpm
                + self.absolute_speed_smoothing.as_ratio() * (current_abs_erpm - previous_abs_erpm),
        );

        let delta = motor_erpm - self.last_erpm;
        self.last_erpm = motor_erpm;
        let seconds = elapsed.as_seconds();
        if !seconds.is_finite() || seconds <= 0.0 {
            return;
        }
        let current = delta / elapsed;
        let previous = self
            .history
            .get_mut(self.next)
            .map_or(RpmPerSecond::ZERO, |slot| core::mem::replace(slot, current));
        let divisor = f32::from(u16::try_from(self.window).unwrap_or(u16::MAX));
        self.average = self.average + (current - previous) / divisor;
        let next = self.next.saturating_add(1);
        self.next = if next < self.window { next } else { 0 };
    }

    /// Clear acceleration history while retaining speed smoothing state.
    pub fn reset_acceleration(&mut self) {
        self.average = RpmPerSecond::ZERO;
        self.history.fill(RpmPerSecond::ZERO);
        self.next = 0;
    }

    /// Return the rolling average ERPM/s acceleration.
    #[must_use]
    pub const fn average(&self) -> RpmPerSecond {
        self.average
    }

    /// Return the smoothed absolute ERPM.
    #[must_use]
    pub const fn smoothed_abs_erpm(&self) -> Rpm {
        self.smoothed_abs_erpm
    }
}

/// Fixed-state angular motion tracker with degree-wrap correction.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct WrappedAngleMotion {
    last: AngleDegrees,
    rate: AngularVelocity,
    aggregate: AngleDegrees,
}

impl WrappedAngleMotion {
    /// Build an explicit motion state for host-side fixtures.
    #[cfg(any(test, feature = "test-support"))]
    #[must_use]
    pub const fn from_parts(
        last: AngleDegrees,
        rate: AngularVelocity,
        aggregate: AngleDegrees,
    ) -> Self {
        Self {
            last,
            rate,
            aggregate,
        }
    }

    /// Observe an angle, low-pass its wrapped rate, and aggregate sustained motion.
    pub fn observe(
        &mut self,
        angle: AngleDegrees,
        elapsed: VescSeconds,
        rate_limit: AngularVelocity,
        smoothing: Ratio,
        aggregate_threshold: AngularVelocity,
    ) {
        let mut delta = angle - self.last;
        self.last = angle;
        if delta < AngleDegrees::from_degrees(-180.0) {
            delta = delta + AngleDegrees::from_degrees(360.0);
        } else if delta > AngleDegrees::from_degrees(180.0) {
            delta = delta - AngleDegrees::from_degrees(360.0);
        }
        let seconds = elapsed.as_seconds();
        if !seconds.is_finite() || seconds <= 0.0 {
            return;
        }
        let limit = rate_limit.abs().as_degrees_per_second();
        let raw_rate = delta.as_degrees() / seconds;
        let limited = if raw_rate < -limit {
            -limit
        } else if raw_rate > limit {
            limit
        } else {
            raw_rate
        };
        self.rate = AngularVelocity::from_degrees_per_second(
            self.rate.as_degrees_per_second() * smoothing.complement().as_ratio()
                + limited * smoothing.as_ratio(),
        );
        if self.rate.is_negative() != self.aggregate.is_negative() {
            self.aggregate = AngleDegrees::ZERO;
        }
        if self.rate.abs() > aggregate_threshold {
            self.aggregate = self.aggregate + delta;
        }
    }

    /// Return the filtered wrapped angular rate.
    #[must_use]
    pub const fn rate(&self) -> AngularVelocity {
        self.rate
    }

    /// Return the same-direction accumulated delta.
    #[must_use]
    pub const fn aggregate(&self) -> AngleDegrees {
        self.aggregate
    }

    /// Clear filtered and aggregated motion while retaining the last angle.
    #[cfg(any(test, feature = "test-support"))]
    pub fn clear_motion(&mut self) {
        self.rate = AngularVelocity::ZERO;
        self.aggregate = AngleDegrees::ZERO;
    }
}

/// Move `value` toward `target` by at most `step`.
///
/// `step` is expected to be non-negative. The generic bounds keep this usable
/// for both primitive floats and VESC unit types without discarding units.
pub fn slew_toward<T>(value: T, target: T, step: T) -> T
where
    T: Copy + PartialOrd + Add<Output = T> + Sub<Output = T>,
{
    let difference = if target > value {
        target - value
    } else {
        value - target
    };
    if difference < step {
        target
    } else if target > value {
        value + step
    } else {
        value - step
    }
}

/// Convert an angular velocity and measured elapsed time into one typed control-loop step.
#[must_use]
pub fn angle_step(speed: AngularVelocity, elapsed: VescSeconds) -> AngleDegrees {
    if elapsed.as_seconds().is_finite() && elapsed.is_positive() {
        AngleDegrees::from(speed * elapsed)
    } else {
        AngleDegrees::ZERO
    }
}

/// Return Refloat's frequency-normalized exponential smoothing coefficient.
#[must_use]
pub fn ema_alpha(cutoff: Frequency, update_rate: SampleRate) -> f32 {
    let omega = (2.0 * core::f32::consts::PI * cutoff.as_hertz() / update_rate.as_hertz()).min(0.5);
    omega - 0.5 * omega * omega
}

/// Return [`ema_alpha`] for one measured elapsed step, or `0.0` when `elapsed` is not positive.
#[must_use]
pub fn ema_alpha_elapsed(cutoff: Frequency, elapsed: VescSeconds) -> f32 {
    elapsed
        .as_sample_rate()
        .map_or(0.0, |rate| ema_alpha(cutoff, rate))
}

/// Fixed-state smoothed, rate-limited angle output.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct SmoothedAngleSlew {
    ramped_step: AngleDegrees,
    setpoint: AngleDegrees,
}

impl SmoothedAngleSlew {
    /// Advance toward `target` with caller-owned smoothing and center-window policy.
    pub fn advance(
        &mut self,
        target: AngleDegrees,
        step: AngleDegrees,
        smoothing: Ratio,
        center_window: AngleDegrees,
    ) -> AngleDegrees {
        let diff = target - self.setpoint;
        let smoothing = smoothing.as_ratio();
        if diff.abs() < center_window {
            self.ramped_step =
                step * (smoothing * diff.as_degrees() / 2.0) + self.ramped_step * (1.0 - smoothing);
            let centering = self
                .ramped_step
                .abs()
                .min(step * (diff.as_degrees().abs() / 2.0))
                * diff.signum();
            self.setpoint = if diff.abs() < centering.abs() {
                target
            } else {
                self.setpoint + centering
            };
        } else {
            self.ramped_step =
                step * (smoothing * diff.signum()) + self.ramped_step * (1.0 - smoothing);
            self.setpoint = self.setpoint + self.ramped_step;
        }
        self.setpoint
    }

    /// Return the current output without advancing it.
    #[must_use]
    pub const fn setpoint(self) -> AngleDegrees {
        self.setpoint
    }
}

/// State for a smoothed, rate-limited angle target.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct SmoothAngle {
    /// Most recently requested target.
    pub target: AngleDegrees,
    /// Smoothed step applied on the last update.
    pub ramped_step: AngleDegrees,
    /// Current rate-limited output.
    pub setpoint: AngleDegrees,
}

impl SmoothAngle {
    /// Advance toward `target` with the source-compatible 1.5 degree center window.
    pub fn advance(&mut self, target: AngleDegrees, step: AngleDegrees, smoothing: f32) {
        self.target = target;
        let diff = target - self.setpoint;
        if diff.abs() < AngleDegrees::from_degrees(1.5) {
            self.ramped_step =
                step * (smoothing * diff.as_degrees() / 2.0) + self.ramped_step * (1.0 - smoothing);
            let centering = self
                .ramped_step
                .abs()
                .min(step * (diff.as_degrees().abs() / 2.0))
                * diff.signum();
            self.setpoint = if diff.abs() < centering.abs() {
                target
            } else {
                self.setpoint + centering
            };
        } else {
            self.ramped_step =
                step * (smoothing * diff.signum()) + self.ramped_step * (1.0 - smoothing);
            self.setpoint = self.setpoint + self.ramped_step;
        }
    }
}

#[cfg(test)]
mod tests {
    #[cfg(feature = "math")]
    use super::BiquadLowPass;
    #[cfg(feature = "math")]
    use super::MotorKinematicsConfig;
    use super::{
        FixedRingIndex, MotorKinematics, SmoothAngle, SmoothSetpoint, SmoothSetpointConfig,
        SmoothSetpointDirection, SmoothSetpointMultiplier, SmoothedAngleSlew, WrappedAngleMotion,
        angle_step, slew_toward,
    };
    use crate::{
        AngleDegrees, AngularVelocity, Frequency, Ratio, Rpm, RpmPerSecond, SampleRate, VescSeconds,
    };

    #[test]
    fn smooth_setpoint_preserves_the_refloat_second_order_step() {
        let mut state = SmoothSetpoint::default();
        state.configure(
            SmoothSetpointConfig {
                time_constant: VescSeconds::from_seconds(0.2),
                on_speed_time_constant: VescSeconds::from_seconds(0.08),
                off_speed_time_constant: VescSeconds::from_seconds(0.16),
                winddown_time_constant: VescSeconds::from_seconds(0.2),
                on_speed_up: AngularVelocity::from_degrees_per_second(24.0),
                off_speed_up: AngularVelocity::from_degrees_per_second(12.0),
                on_speed_down: AngularVelocity::from_degrees_per_second(20.0),
                off_speed_down: AngularVelocity::from_degrees_per_second(10.0),
            },
            SampleRate::from_hertz(500.0),
        );

        state.update(
            AngleDegrees::from_degrees(10.0),
            SmoothSetpointDirection::Forward,
            SmoothSetpointMultiplier::ONE,
            VescSeconds::from_seconds(0.002),
        );

        assert!((state.value().as_degrees() - 0.000_112_55).abs() < 0.000_000_1);
    }

    #[test]
    fn typed_angle_ramp_preserves_centering_and_per_sample_step() {
        let step = angle_step(
            AngularVelocity::from_degrees_per_second(30.0),
            VescSeconds::from_seconds(0.01),
        );
        let mut state = SmoothAngle::default();

        state.advance(AngleDegrees::from_degrees(3.0), step, 0.04);
        assert!((step.as_degrees() - 0.3).abs() <= f32::EPSILON);
        assert_eq!(state.target, AngleDegrees::from_degrees(3.0));
        assert!((state.ramped_step.as_degrees() - 0.012).abs() <= f32::EPSILON);
        assert_eq!(state.setpoint, state.ramped_step);
    }

    #[test]
    fn smoothed_angle_slew_keeps_fixed_state_and_custom_center_window() {
        let mut state = SmoothedAngleSlew::default();
        let output = state.advance(
            AngleDegrees::from_degrees(1.0),
            AngleDegrees::from_degrees(0.25),
            Ratio::from_ratio_const(0.02),
            AngleDegrees::from_degrees(2.0),
        );

        assert_eq!(core::mem::size_of::<SmoothedAngleSlew>(), 8);
        assert_eq!(output.as_degrees().to_bits(), 0.0025_f32.to_bits());
    }

    #[test]
    fn clamps_without_overshooting_in_either_direction() {
        assert_eq!(slew_toward(1.0_f32, 1.25, 0.5), 1.25);
        assert_eq!(slew_toward(1.0_f32, 0.75, 0.5), 0.75);
    }

    #[test]
    fn advances_by_one_step_in_either_direction() {
        assert_eq!(slew_toward(1.0_f32, 3.0, 0.5), 1.5);
        assert_eq!(slew_toward(1.0_f32, -1.0, 0.5), 0.5);
    }

    #[test]
    fn preserves_typed_units() {
        assert_eq!(
            slew_toward(
                AngleDegrees::from_degrees(1.0),
                AngleDegrees::from_degrees(3.0),
                AngleDegrees::from_degrees(0.5),
            ),
            AngleDegrees::from_degrees(1.5),
        );
    }

    #[test]
    fn preserves_source_nan_behavior() {
        assert_eq!(slew_toward(1.0_f32, f32::NAN, 0.5), 0.5);
        assert!(slew_toward(f32::NAN, 1.0, 0.5).is_nan());
    }

    #[test]
    fn fixed_ring_index_replaces_the_oldest_slot_and_wraps() {
        let mut values = [0; 3];
        let mut index = FixedRingIndex::default();

        assert_eq!(index.replace_and_advance(&mut values, 1), 0);
        assert_eq!(index.replace_and_advance(&mut values, 2), 0);
        assert_eq!(index.replace_and_advance(&mut values, 3), 0);
        assert_eq!(index.replace_and_advance(&mut values, 4), 1);
        assert_eq!(values, [4, 2, 3]);
    }

    #[test]
    fn motor_kinematics_tracks_smoothed_speed_and_rolling_delta_average() {
        let mut tracker = MotorKinematics::<3>::default();
        let smoothing = Ratio::from_ratio_const(0.1);
        tracker.configure(smoothing, 3);

        tracker.record(
            Rpm::from_revolutions_per_minute(-10.0),
            VescSeconds::from_seconds(1.0),
        );
        tracker.record(
            Rpm::from_revolutions_per_minute(20.0),
            VescSeconds::from_seconds(1.0),
        );
        tracker.record(
            Rpm::from_revolutions_per_minute(50.0),
            VescSeconds::from_seconds(1.0),
        );

        assert_f32_eq!(
            tracker.smoothed_abs_erpm().as_revolutions_per_minute(),
            7.61
        );
        let average = tracker.average().as_rpm_per_second();
        assert!((average - 50.0 / 3.0).abs() <= f32::EPSILON * average.abs());

        tracker.record(
            Rpm::from_revolutions_per_minute(110.0),
            VescSeconds::from_seconds(1.0),
        );
        assert_f32_eq!(tracker.average().as_rpm_per_second(), 40.0);
    }

    #[test]
    #[cfg(feature = "math")]
    fn motor_kinematics_config_preserves_cutoff_based_smoothing_and_windows() {
        let config =
            MotorKinematicsConfig::new(Frequency::from_hertz(10.0), Frequency::from_hertz(8.0));
        let mut at_500_hz = MotorKinematics::<222>::default();
        config.configure(&mut at_500_hz, SampleRate::from_hertz(500.0));
        let mut at_832_hz = MotorKinematics::<222>::default();
        config.configure(&mut at_832_hz, SampleRate::from_hertz(832.0));
        assert_eq!(at_500_hz.window, 27);
        assert_eq!(at_832_hz.window, 46);

        for step in 1_u8..=27 {
            at_500_hz.record(
                Rpm::from_revolutions_per_minute(f32::from(step) * 10.0),
                VescSeconds::from_seconds(0.002),
            );
        }
        for step in 1_u8..=46 {
            at_832_hz.record(
                Rpm::from_revolutions_per_minute(f32::from(step) * 10.0),
                VescSeconds::from_seconds(1.0 / 832.0),
            );
        }

        let assert_close = |actual: f32, expected: f32| {
            assert!((actual - expected).abs() <= f32::EPSILON * expected * 4.0);
        };
        assert_close(at_500_hz.average().as_rpm_per_second(), 5_000.0);
        assert_close(at_832_hz.average().as_rpm_per_second(), 8_320.0);

        let mut smoothing = MotorKinematics::<222>::default();
        config.configure(&mut smoothing, SampleRate::from_hertz(500.0));
        smoothing.record(
            Rpm::from_revolutions_per_minute(-1_000.0),
            VescSeconds::from_seconds(0.002),
        );
        assert_close(
            smoothing.smoothed_abs_erpm().as_revolutions_per_minute(),
            117.768_03,
        );
    }

    #[test]
    fn motor_kinematics_resets_only_acceleration_history() {
        let mut tracker = MotorKinematics::<2>::default();
        tracker.configure(Ratio::from_ratio_const(0.5), 2);
        tracker.record(
            Rpm::from_revolutions_per_minute(100.0),
            VescSeconds::from_seconds(1.0),
        );

        tracker.reset_acceleration();

        assert_eq!(tracker.average(), RpmPerSecond::ZERO);
        assert_eq!(
            tracker.smoothed_abs_erpm(),
            Rpm::from_revolutions_per_minute(50.0),
        );
        tracker.record(
            Rpm::from_revolutions_per_minute(110.0),
            VescSeconds::from_seconds(1.0),
        );
        assert_eq!(tracker.average(), RpmPerSecond::from_rpm_per_second(5.0));
    }

    #[test]
    fn motor_kinematics_configure_preserves_acceleration_when_window_is_unchanged() {
        let mut tracker = MotorKinematics::<2>::default();
        tracker.configure(Ratio::from_ratio_const(0.5), 2);
        tracker.record(
            Rpm::from_revolutions_per_minute(100.0),
            VescSeconds::from_seconds(1.0),
        );
        let before = tracker.average();
        assert_ne!(before, RpmPerSecond::ZERO);

        tracker.configure(Ratio::from_ratio_const(0.25), 2);
        assert_eq!(tracker.average(), before);
    }

    #[test]
    fn motor_kinematics_ignores_non_positive_or_non_finite_elapsed() {
        let mut tracker = MotorKinematics::<3>::default();
        tracker.configure(Ratio::from_ratio_const(0.5), 3);
        tracker.record(
            Rpm::from_revolutions_per_minute(100.0),
            VescSeconds::from_seconds(1.0),
        );
        let before = tracker.average();

        for bad_elapsed in [0.0, -0.5, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            tracker.record(
                Rpm::from_revolutions_per_minute(200.0),
                VescSeconds::from_seconds(bad_elapsed),
            );
            assert_eq!(tracker.average(), before);
            assert!(tracker.average().as_rpm_per_second().is_finite());
        }
    }

    #[test]
    #[cfg(feature = "math")]
    fn biquad_low_pass_remains_finite_and_stable_at_and_above_nyquist() {
        let mut at_nyquist = BiquadLowPass::default();
        at_nyquist.configure(
            Frequency::from_hertz(250.0),
            SampleRate::from_hertz(500.0),
            0.707,
        );
        let at_out = at_nyquist.process(-6.75);
        assert!(at_out.is_finite());
        assert!((at_out - -6.75).abs() < 0.001);

        let mut above_nyquist = BiquadLowPass::default();
        above_nyquist.configure(
            Frequency::from_hertz(300.0),
            SampleRate::from_hertz(500.0),
            0.707,
        );
        for _ in 0..8 {
            let out = above_nyquist.process(12.5);
            assert!(out.is_finite());
            assert!((out - 12.5).abs() < 0.001);
        }
    }

    #[test]
    #[cfg(feature = "math")]
    fn biquad_low_pass_preserves_disabled_samples_and_layout() {
        let mut filter = BiquadLowPass::default();

        filter.configure(Frequency::ZERO, SampleRate::from_hertz(500.0), 0.707);

        assert_eq!(filter.process(-6.75), -6.75);
        assert!(core::mem::size_of::<BiquadLowPass>() <= 32);
    }

    #[test]
    #[cfg(feature = "math")]
    fn biquad_low_pass_filters_and_resets_direct_form_history() {
        let mut filter = BiquadLowPass::default();
        filter.configure(
            Frequency::from_hertz(10.0),
            SampleRate::from_hertz(500.0),
            0.707,
        );

        let first = filter.process(20.0);
        assert!((first - 0.072_432_75).abs() < 0.000_001);
        assert!(filter.process(20.0) > first);

        filter.reset();
        assert_eq!(filter.process(0.0), 0.0);
    }

    #[test]
    #[cfg(feature = "math")]
    fn biquad_low_pass_bypasses_when_configured_with_invalid_parameters() {
        for (cutoff, rate, quality) in [
            (10.0, 500.0, 0.0),
            (10.0, 500.0, -0.707),
            (10.0, 500.0, f32::NAN),
            (10.0, 500.0, f32::INFINITY),
            (10.0, 500.0, f32::NEG_INFINITY),
            (-10.0, 500.0, 0.707),
            (f32::NAN, 500.0, 0.707),
            (f32::INFINITY, 500.0, 0.707),
            (10.0, 0.0, 0.707),
            (10.0, -500.0, 0.707),
            (10.0, f32::NAN, 0.707),
            (10.0, f32::INFINITY, 0.707),
        ] {
            let mut filter = BiquadLowPass::default();
            filter.configure(
                Frequency::from_hertz(cutoff),
                SampleRate::from_hertz(rate),
                quality,
            );
            assert_f32_eq!(filter.process(12.5), 12.5);
        }
    }

    #[test]
    fn wrapped_angle_motion_filters_boundary_crossings_and_aggregates_motion() {
        let mut motion = WrappedAngleMotion::default();
        let elapsed = VescSeconds::from_seconds(0.01);
        let limit = AngularVelocity::from_degrees_per_second(10.0);
        let smoothing = Ratio::from_ratio_const(0.2);
        let threshold = AngularVelocity::from_degrees_per_second(1.0);

        motion.observe(
            AngleDegrees::from_degrees(179.95),
            elapsed,
            limit,
            smoothing,
            threshold,
        );
        motion.observe(
            AngleDegrees::from_degrees(-179.95),
            elapsed,
            limit,
            smoothing,
            threshold,
        );

        assert!(motion.rate().is_positive());
        assert!(motion.aggregate().is_positive());
        assert!(motion.rate() <= limit);
    }

    #[test]
    fn wrapped_angle_motion_clears_aggregate_when_filtered_direction_reverses() {
        let mut motion = WrappedAngleMotion::default();
        let elapsed = VescSeconds::from_seconds(1.0);
        let limit = AngularVelocity::from_degrees_per_second(1.0);
        let smoothing = Ratio::from_ratio_const(1.0);
        let threshold = AngularVelocity::from_degrees_per_second(0.01);

        motion.observe(
            AngleDegrees::from_degrees(1.0),
            elapsed,
            limit,
            smoothing,
            threshold,
        );
        motion.observe(AngleDegrees::ZERO, elapsed, limit, smoothing, threshold);

        assert!(motion.rate().is_negative());
        assert_eq!(motion.aggregate(), AngleDegrees::from_degrees(-1.0));
    }

    #[test]
    fn wrapped_angle_motion_preserves_layout_wrap_and_zero_delta_filtering() {
        assert_eq!(core::mem::size_of::<WrappedAngleMotion>(), 12);
        let elapsed = VescSeconds::from_seconds(0.01);
        let limit = AngularVelocity::from_degrees_per_second(10.0);
        let smoothing = Ratio::from_ratio_const(0.2);
        let threshold = AngularVelocity::from_degrees_per_second(4.0);
        let mut wrapped = WrappedAngleMotion::from_parts(
            AngleDegrees::from_degrees(179.95),
            AngularVelocity::ZERO,
            AngleDegrees::ZERO,
        );
        wrapped.observe(
            AngleDegrees::from_degrees(-179.95),
            elapsed,
            limit,
            smoothing,
            threshold,
        );
        assert!((wrapped.rate().as_degrees_per_second() - 2.0).abs() < 0.000_1);

        let mut stationary = WrappedAngleMotion::from_parts(
            AngleDegrees::from_degrees(10.0),
            AngularVelocity::from_degrees_per_second(10.0),
            AngleDegrees::ZERO,
        );
        stationary.observe(
            AngleDegrees::from_degrees(10.0),
            elapsed,
            limit,
            smoothing,
            threshold,
        );
        assert!((stationary.rate().as_degrees_per_second() - 8.0).abs() < 0.000_01);
    }

    #[test]
    fn ema_alpha_elapsed_handles_positive_and_non_positive_steps() {
        assert_eq!(
            super::ema_alpha_elapsed(Frequency::from_hertz(25.0), VescSeconds::from_seconds(0.0)),
            0.0
        );
        assert_eq!(
            super::ema_alpha_elapsed(
                Frequency::from_hertz(2.0),
                VescSeconds::from_seconds(0.03125)
            ),
            super::ema_alpha(Frequency::from_hertz(2.0), SampleRate::from_hertz(32.0))
        );
    }
}
