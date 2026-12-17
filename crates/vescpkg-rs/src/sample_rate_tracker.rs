//! Allocation-free observed sample-rate tracking.

use core::num::NonZeroU32;
use core::{error::Error, fmt};

use crate::{Frequency, Ratio, SampleRate, SystemInstant, VescSeconds};

const STABLE_TOLERANCE: f32 = 0.01;

/// Invalid field in a sample-rate tracking policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleRateTrackingPolicyError {
    /// The estimator cutoff must be finite and positive.
    InvalidCutoff,
    /// The relative rate-change threshold must be finite and within zero to one.
    InvalidMinimumRelativeChange,
}

impl fmt::Display for SampleRateTrackingPolicyError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidCutoff => formatter.write_str("cutoff must be finite and positive"),
            Self::InvalidMinimumRelativeChange => formatter
                .write_str("minimum relative change must be finite and between zero and one"),
        }
    }
}

impl Error for SampleRateTrackingPolicyError {}

fn parse_cutoff(cutoff: Frequency) -> Result<Frequency, SampleRateTrackingPolicyError> {
    let hz = cutoff.as_hertz();
    if !hz.is_finite() || hz <= 0.0 {
        return Err(SampleRateTrackingPolicyError::InvalidCutoff);
    }
    Ok(cutoff)
}

fn parse_minimum_relative_change(
    minimum_relative_change: Ratio,
) -> Result<Ratio, SampleRateTrackingPolicyError> {
    let ratio = minimum_relative_change.as_ratio();
    if !ratio.is_finite() || !(0.0..=1.0).contains(&ratio) {
        return Err(SampleRateTrackingPolicyError::InvalidMinimumRelativeChange);
    }
    Ok(minimum_relative_change)
}

const fn estimator_time_constant(cutoff: Frequency) -> f32 {
    let hz = cutoff.as_hertz();
    1.0 / (2.0 * core::f32::consts::PI * hz)
}

#[allow(
    clippy::cast_precision_loss,
    reason = "whole-second settling windows fit f32 mantissa cleanly"
)]
fn reading_period(settle_seconds: NonZeroU32) -> VescSeconds {
    VescSeconds::from_seconds((settle_seconds.get() as f32) * 0.5)
}

/// Policy controlling when an observed sample rate becomes the new filter rate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SampleRateTrackingPolicy {
    cutoff: Frequency,
    settle_seconds: NonZeroU32,
    minimum_relative_change: Ratio,
}

impl SampleRateTrackingPolicy {
    /// Default estimator cutoff and rate-change acceptance boundary.
    pub const DEFAULT: Self = Self {
        cutoff: Frequency::from_hertz(1.0),
        settle_seconds: NonZeroU32::MIN,
        minimum_relative_change: Ratio::from_ratio_const(0.03),
    };

    /// Validate the estimator cutoff and rate-change acceptance boundary.
    ///
    /// # Errors
    ///
    /// Returns [`SampleRateTrackingPolicyError`] when the cutoff or relative-change ratio is invalid.
    pub fn try_new(
        cutoff: Frequency,
        settle_seconds: NonZeroU32,
        minimum_relative_change: Ratio,
    ) -> Result<Self, SampleRateTrackingPolicyError> {
        Ok(Self {
            cutoff: parse_cutoff(cutoff)?,
            settle_seconds,
            minimum_relative_change: parse_minimum_relative_change(minimum_relative_change)?,
        })
    }

    /// Return the estimator cutoff frequency.
    #[must_use]
    pub const fn cutoff(self) -> Frequency {
        self.cutoff
    }

    /// Return the settling interval in whole seconds.
    #[must_use]
    pub const fn settle_seconds(self) -> NonZeroU32 {
        self.settle_seconds
    }

    /// Return the relative change required to adopt a new rate.
    #[must_use]
    pub const fn minimum_relative_change(self) -> Ratio {
        self.minimum_relative_change
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TrackerRunMode {
    Idle,
    Running,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TrackerCalibration {
    Calibrating,
    Settled,
}

/// Time-weighted observed sample rate with stability-gated filter updates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SampleRateTracker {
    elapsed: VescSeconds,
    frequency: SampleRate,
    filter_frequency: SampleRate,
    time_constant: f32,
    run_mode: TrackerRunMode,
    calibration: TrackerCalibration,
    last_reading: Option<SampleRate>,
    last_reading_ticks: SystemInstant,
}

impl SampleRateTracker {
    /// Seed a tracker from the expected rate and current firmware timestamp.
    #[must_use]
    pub const fn new(
        frequency: SampleRate,
        now: SystemInstant,
        policy: SampleRateTrackingPolicy,
    ) -> Self {
        Self {
            elapsed: VescSeconds::ZERO,
            frequency,
            filter_frequency: frequency,
            time_constant: estimator_time_constant(policy.cutoff()),
            run_mode: TrackerRunMode::Idle,
            calibration: TrackerCalibration::Calibrating,
            last_reading: None,
            last_reading_ticks: now,
        }
    }

    /// Restart calibration from a known configured rate without waiting for running state.
    pub const fn recalibrate(&mut self, frequency: SampleRate, now: SystemInstant) {
        self.frequency = frequency;
        self.last_reading = None;
        self.last_reading_ticks = now;
        self.calibration = TrackerCalibration::Calibrating;
    }

    /// Incorporate one observed sample period weighted by the elapsed time it covers.
    pub fn update(&mut self, elapsed: VescSeconds) {
        let dt = elapsed.as_seconds();
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        self.elapsed = elapsed;
        let current = self.frequency.as_hertz();
        let current = if current.is_finite() && current >= 0.0 {
            current
        } else {
            0.0
        };
        let next = current + (1.0 - current * dt) / dt.max(self.time_constant);
        if next.is_finite() && next >= 0.0 {
            self.frequency = SampleRate::from_hertz(next);
        }
    }

    /// Adopt a stable, sufficiently changed rate after two consistent readings.
    pub fn check(
        &mut self,
        running: bool,
        now: SystemInstant,
        policy: SampleRateTrackingPolicy,
    ) -> Option<SampleRate> {
        self.time_constant = estimator_time_constant(policy.cutoff());
        let next_mode = if running {
            TrackerRunMode::Running
        } else {
            TrackerRunMode::Idle
        };
        match (self.run_mode, next_mode) {
            (TrackerRunMode::Idle, TrackerRunMode::Running) => {
                self.last_reading = None;
                self.last_reading_ticks = now;
            }
            (TrackerRunMode::Idle, TrackerRunMode::Idle)
            | (TrackerRunMode::Running, TrackerRunMode::Idle | TrackerRunMode::Running) => {}
        }
        self.run_mode = next_mode;

        if now.wrapping_duration_since(self.last_reading_ticks)
            <= reading_period(policy.settle_seconds()).saturating_to_ticks()
        {
            return None;
        }
        self.last_reading_ticks = now;

        let frequency = self.frequency.as_hertz();
        if !frequency.is_finite() || frequency <= 0.0 {
            return None;
        }
        let stable = self
            .last_reading
            .is_some_and(|prev| (frequency - prev.as_hertz()).abs() < STABLE_TOLERANCE * frequency);
        self.last_reading = Some(self.frequency);
        if !stable {
            return None;
        }

        let allow_reconfigure = match (self.run_mode, self.calibration) {
            (TrackerRunMode::Running, _)
            | (TrackerRunMode::Idle, TrackerCalibration::Calibrating) => true,
            (TrackerRunMode::Idle, TrackerCalibration::Settled) => false,
        };
        self.calibration = TrackerCalibration::Settled;
        if !allow_reconfigure {
            return None;
        }

        let changed = !self.filter_frequency.is_finite()
            || !self.filter_frequency.is_positive()
            || (1.0 - self.frequency / self.filter_frequency).abs()
                > policy.minimum_relative_change().as_ratio();
        if changed {
            self.filter_frequency = self.frequency;
            Some(self.filter_frequency)
        } else {
            None
        }
    }

    /// Return the rate used to configure dependent filters.
    #[must_use]
    pub const fn filter_frequency(self) -> SampleRate {
        self.filter_frequency
    }

    /// Return the latest observed sample period.
    #[must_use]
    pub const fn elapsed(self) -> VescSeconds {
        self.elapsed
    }

    /// Return the smoothed observed sample rate.
    #[must_use]
    pub const fn frequency(self) -> SampleRate {
        self.frequency
    }
}

#[cfg(test)]
mod tests {
    use core::num::NonZeroU32;

    use super::{SampleRateTracker, SampleRateTrackingPolicy, SampleRateTrackingPolicyError};
    use crate::{Frequency, Ratio, SampleRate, SystemInstant, VescSeconds};

    const POLICY: SampleRateTrackingPolicy = SampleRateTrackingPolicy::DEFAULT;

    fn tracker() -> SampleRateTracker {
        SampleRateTracker::new(
            SampleRate::from_hertz(500.0),
            SystemInstant::from_ticks(0),
            POLICY,
        )
    }

    #[test]
    fn policy_constructor_accepts_valid_values_and_rejects_invalid_fields() {
        let policy = SampleRateTrackingPolicy::try_new(
            Frequency::from_hertz(2.0),
            NonZeroU32::new(5).unwrap(),
            Ratio::from_ratio_const(0.03),
        )
        .unwrap();
        assert_eq!(policy.cutoff(), Frequency::from_hertz(2.0));
        assert_eq!(policy.settle_seconds().get(), 5);
        assert_eq!(
            policy.minimum_relative_change(),
            Ratio::from_ratio_const(0.03)
        );

        for cutoff in [0.0, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(
                SampleRateTrackingPolicy::try_new(
                    Frequency::from_hertz(cutoff),
                    NonZeroU32::MIN,
                    Ratio::from_ratio_const(0.03),
                ),
                Err(SampleRateTrackingPolicyError::InvalidCutoff),
            );
        }
        assert_eq!(
            SampleRateTrackingPolicy::try_new(
                Frequency::from_hertz(1.0),
                NonZeroU32::MIN,
                Ratio::from_ratio_const(0.03),
            )
            .unwrap()
            .minimum_relative_change(),
            Ratio::from_ratio_const(0.03),
        );
        for minimum_relative_change in [Ratio::ZERO, Ratio::FULL] {
            assert!(
                SampleRateTrackingPolicy::try_new(
                    Frequency::from_hertz(1.0),
                    NonZeroU32::MIN,
                    minimum_relative_change,
                )
                .is_ok()
            );
        }
    }

    #[test]
    fn stable_cadence_preserves_the_seed_rate() {
        let mut tracker = tracker();
        tracker.update(VescSeconds::from_seconds(0.002));

        assert_eq!(tracker.elapsed(), VescSeconds::from_seconds(0.002));
        assert_eq!(tracker.frequency(), SampleRate::from_hertz(500.0));
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(10_001), POLICY),
            None,
        );
    }

    #[test]
    fn changed_rate_is_adopted_after_two_stable_readings() {
        let mut tracker = tracker();
        for _ in 0..500 {
            tracker.update(VescSeconds::from_seconds(0.004));
        }

        // Exact 0.5s boundary (5,000 ticks at 10 kHz) is not strictly older.
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(5_000), POLICY),
            None,
        );
        // First stable reading records `last_reading` without reconfiguring yet.
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(5_001), POLICY),
            None,
        );
        let changed = tracker
            .check(false, SystemInstant::from_ticks(10_002), POLICY)
            .expect("frequency changed");
        assert!(changed.as_hertz() < 300.0);

        // Once initial calibration finishes on the first stable reading, idle
        // deviations do not reconfigure until running or recalibrate().
        for _ in 0..500 {
            tracker.update(VescSeconds::from_seconds(0.002));
        }
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(15_003), POLICY),
            None,
        );
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(20_004), POLICY),
            None,
        );
    }

    #[test]
    fn entering_running_state_restarts_the_reading_pair() {
        let mut tracker = tracker();
        for _ in 0..500 {
            tracker.update(VescSeconds::from_seconds(0.004));
        }

        assert_eq!(
            tracker.check(true, SystemInstant::from_ticks(20_000), POLICY),
            None,
        );
        assert_eq!(
            tracker.check(true, SystemInstant::from_ticks(25_001), POLICY),
            None,
        );
        assert!(
            tracker
                .check(true, SystemInstant::from_ticks(30_002), POLICY)
                .is_some()
        );
    }

    #[test]
    fn recalibrate_re_enables_idle_adoption_and_zero_elapsed_stays_bounded() {
        let mut tracker = tracker();
        // Two stable readings finish startup calibration while matching seed rate.
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(5_001), POLICY),
            None,
        );
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(10_002), POLICY),
            None,
        );

        tracker.recalibrate(
            SampleRate::from_hertz(250.0),
            SystemInstant::from_ticks(11_000),
        );
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(16_001), POLICY),
            None,
        );
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(21_002), POLICY),
            Some(SampleRate::from_hertz(250.0)),
        );

        let before = tracker.frequency().as_hertz();
        for bad_elapsed in [0.0, -0.002, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            tracker.update(VescSeconds::from_seconds(bad_elapsed));
            assert_eq!(tracker.frequency().as_hertz(), before);
        }
    }

    #[test]
    fn policy_cutoff_and_settle_seconds_govern_estimator_and_adoption() {
        let slow_policy = SampleRateTrackingPolicy::try_new(
            Frequency::from_hertz(2.0),
            NonZeroU32::new(5).unwrap(),
            Ratio::from_ratio_const(0.03),
        )
        .unwrap();
        let mut tracker = SampleRateTracker::new(
            SampleRate::from_hertz(500.0),
            SystemInstant::from_ticks(0),
            slow_policy,
        );

        let before = tracker.frequency().as_hertz();
        tracker.update(VescSeconds::from_seconds(0.001));
        assert!(
            (tracker.frequency().as_hertz() - (before + 2.0 * core::f32::consts::PI)).abs()
                < 1.0e-4
        );

        for _ in 0..500 {
            tracker.update(VescSeconds::from_seconds(0.004));
        }

        // Five-second settle window uses 2.5s (25,000 ticks at 10 kHz) per reading pair.
        assert_eq!(
            tracker.check(true, SystemInstant::from_ticks(1), slow_policy),
            None,
        );
        assert_eq!(
            tracker.check(true, SystemInstant::from_ticks(25_001), slow_policy),
            None,
        );
        assert_eq!(
            tracker.check(true, SystemInstant::from_ticks(25_002), slow_policy),
            None,
        );
        assert_eq!(
            tracker.check(true, SystemInstant::from_ticks(50_002), slow_policy),
            None,
        );
        assert!(
            tracker
                .check(true, SystemInstant::from_ticks(50_003), slow_policy)
                .is_some()
        );
    }

    #[test]
    fn zero_or_negative_nominal_rate_does_not_divide_by_zero_in_check() {
        for seed in [0.0, -100.0, f32::NAN] {
            let mut tracker = SampleRateTracker::new(
                SampleRate::from_hertz(seed),
                SystemInstant::from_ticks(0),
                POLICY,
            );
            // Before any valid sample is observed, check() stays inert.
            assert_eq!(
                tracker.check(true, SystemInstant::from_ticks(5_001), POLICY),
                None,
            );

            for _ in 0..500 {
                tracker.update(VescSeconds::from_seconds(0.002));
            }
            assert!(tracker.frequency().as_hertz().is_finite());
            assert_eq!(
                tracker.check(true, SystemInstant::from_ticks(10_002), POLICY),
                None,
            );
            let adopted = tracker
                .check(true, SystemInstant::from_ticks(15_003), POLICY)
                .expect("stable observed rate replaces invalid nominal seed");
            assert!(adopted.as_hertz().is_finite());
            assert!((adopted.as_hertz() - 500.0).abs() < 5.0);
        }
    }

    #[test]
    fn calibration_survives_brief_running_burst_and_recalibrate_while_running() {
        let dt_832 = VescSeconds::from_seconds(1.0 / 832.0);
        let mut tracker = SampleRateTracker::new(
            SampleRate::from_hertz(620.0),
            SystemInstant::from_ticks(0),
            POLICY,
        );
        for _ in 0..800 {
            tracker.update(dt_832);
        }
        // Engage briefly (< 1 s) before startup calibration completes, then disengage.
        assert_eq!(
            tracker.check(true, SystemInstant::from_ticks(3_000), POLICY),
            None
        );
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(8_000), POLICY),
            None
        );
        // Idle calibration must still converge after two 0.5 s readings.
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(13_001), POLICY),
            None
        );
        let adopted = tracker
            .check(false, SystemInstant::from_ticks(18_002), POLICY)
            .expect("startup calibration should finish while idle after brief running burst");
        assert!((adopted.as_hertz() - 832.0).abs() < 5.0);

        // Recalibrate called while running must still complete after disengaging.
        assert_eq!(
            tracker.check(true, SystemInstant::from_ticks(20_000), POLICY),
            None
        );
        tracker.recalibrate(
            SampleRate::from_hertz(400.0),
            SystemInstant::from_ticks(20_000),
        );
        let dt_400 = VescSeconds::from_seconds(1.0 / 400.0);
        for _ in 0..500 {
            tracker.update(dt_400);
        }
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(22_000), POLICY),
            None
        );
        assert_eq!(
            tracker.check(false, SystemInstant::from_ticks(27_001), POLICY),
            None
        );
        let recalibrated = tracker
            .check(false, SystemInstant::from_ticks(32_002), POLICY)
            .expect("recalibration started while running should finish after disengage");
        assert!((recalibrated.as_hertz() - 400.0).abs() < 5.0);
    }
}
