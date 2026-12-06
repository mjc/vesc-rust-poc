//! Allocation-free observed sample-rate tracking.

use core::num::NonZeroU32;

use crate::{Frequency, Ratio, SampleRate, TimestampTicks, VescSeconds};

const DEFAULT_TIME_CONSTANT: f32 = 1.0 / (2.0 * core::f32::consts::PI);
const STABLE_TOLERANCE: f32 = 0.01;

const fn estimator_time_constant(cutoff: Frequency) -> f32 {
    let hz = cutoff.as_hertz();
    if hz.is_finite() && hz > 0.0 {
        1.0 / (2.0 * core::f32::consts::PI * hz)
    } else {
        DEFAULT_TIME_CONSTANT
    }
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
    /// Define the estimator cutoff and rate-change acceptance boundary.
    #[must_use]
    pub const fn new(
        cutoff: Frequency,
        settle_seconds: NonZeroU32,
        minimum_relative_change: Ratio,
    ) -> Self {
        Self {
            cutoff,
            settle_seconds,
            minimum_relative_change,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum TrackingState {
    Calibrating {
        last_reading: Option<SampleRate>,
        last_reading_ticks: TimestampTicks,
    },
    Idle,
    Running {
        last_reading: Option<SampleRate>,
        last_reading_ticks: TimestampTicks,
    },
}

/// Time-weighted observed sample rate with stability-gated filter updates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SampleRateTracker {
    elapsed: VescSeconds,
    frequency: SampleRate,
    filter_frequency: SampleRate,
    time_constant: f32,
    state: TrackingState,
}

impl SampleRateTracker {
    /// Seed a tracker from the expected rate and current firmware timestamp.
    #[must_use]
    pub const fn new(
        frequency: SampleRate,
        now: TimestampTicks,
        policy: SampleRateTrackingPolicy,
    ) -> Self {
        Self {
            elapsed: VescSeconds::ZERO,
            frequency,
            filter_frequency: frequency,
            time_constant: estimator_time_constant(policy.cutoff),
            state: TrackingState::Calibrating {
                last_reading: None,
                last_reading_ticks: now,
            },
        }
    }

    /// Restart calibration from a known configured rate without waiting for running state.
    pub const fn recalibrate(&mut self, frequency: SampleRate, now: TimestampTicks) {
        self.frequency = frequency;
        self.state = match self.state {
            TrackingState::Running { .. } => TrackingState::Running {
                last_reading: None,
                last_reading_ticks: now,
            },
            TrackingState::Calibrating { .. } | TrackingState::Idle => TrackingState::Calibrating {
                last_reading: None,
                last_reading_ticks: now,
            },
        };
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
        now: TimestampTicks,
        policy: SampleRateTrackingPolicy,
    ) -> Option<SampleRate> {
        self.time_constant = estimator_time_constant(policy.cutoff);
        match (&mut self.state, running) {
            (TrackingState::Calibrating { .. } | TrackingState::Idle, true) => {
                self.state = TrackingState::Running {
                    last_reading: None,
                    last_reading_ticks: now,
                };
                None
            }
            (TrackingState::Running { .. } | TrackingState::Idle, false) => {
                self.state = TrackingState::Idle;
                None
            }
            (
                TrackingState::Calibrating {
                    last_reading,
                    last_reading_ticks,
                },
                false,
            ) => {
                match sample_stable_rate(
                    self.frequency,
                    &mut self.filter_frequency,
                    last_reading,
                    last_reading_ticks,
                    now,
                    policy,
                ) {
                    StableRateOutcome::Settling => None,
                    StableRateOutcome::Unchanged => {
                        self.state = TrackingState::Idle;
                        None
                    }
                    StableRateOutcome::Changed(rate) => {
                        self.state = TrackingState::Idle;
                        Some(rate)
                    }
                }
            }
            (
                TrackingState::Running {
                    last_reading,
                    last_reading_ticks,
                },
                true,
            ) => match sample_stable_rate(
                self.frequency,
                &mut self.filter_frequency,
                last_reading,
                last_reading_ticks,
                now,
                policy,
            ) {
                StableRateOutcome::Changed(rate) => Some(rate),
                StableRateOutcome::Settling | StableRateOutcome::Unchanged => None,
            },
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

enum StableRateOutcome {
    Settling,
    Unchanged,
    Changed(SampleRate),
}

fn sample_stable_rate(
    observed: SampleRate,
    filter_frequency: &mut SampleRate,
    last_reading: &mut Option<SampleRate>,
    last_reading_ticks: &mut TimestampTicks,
    now: TimestampTicks,
    policy: SampleRateTrackingPolicy,
) -> StableRateOutcome {
    if !crate::timer_older(
        now,
        *last_reading_ticks,
        reading_period(policy.settle_seconds),
    ) {
        return StableRateOutcome::Settling;
    }
    *last_reading_ticks = now;

    let frequency = observed.as_hertz();
    if !frequency.is_finite() || frequency <= 0.0 {
        return StableRateOutcome::Settling;
    }
    let stable = last_reading
        .is_some_and(|prev| (frequency - prev.as_hertz()).abs() < STABLE_TOLERANCE * frequency);
    *last_reading = Some(observed);
    if !stable {
        return StableRateOutcome::Settling;
    }

    let current_filter = filter_frequency.as_hertz();
    let changed = !current_filter.is_finite()
        || current_filter <= 0.0
        || (1.0 - frequency / current_filter).abs() > policy.minimum_relative_change.as_ratio();
    if changed {
        *filter_frequency = observed;
        StableRateOutcome::Changed(*filter_frequency)
    } else {
        StableRateOutcome::Unchanged
    }
}

#[cfg(test)]
mod tests {
    use core::num::NonZeroU32;

    use super::{SampleRateTracker, SampleRateTrackingPolicy};
    use crate::{Frequency, Ratio, SampleRate, TimestampTicks, VescSeconds};

    const POLICY: SampleRateTrackingPolicy = SampleRateTrackingPolicy::new(
        Frequency::from_hertz(1.0),
        NonZeroU32::MIN,
        Ratio::from_ratio_const(0.03),
    );

    fn tracker() -> SampleRateTracker {
        SampleRateTracker::new(
            SampleRate::from_hertz(500.0),
            TimestampTicks::from_ticks(0),
            POLICY,
        )
    }

    #[test]
    fn stable_cadence_preserves_the_seed_rate() {
        let mut tracker = tracker();
        tracker.update(VescSeconds::from_seconds(0.002));

        assert_eq!(tracker.elapsed(), VescSeconds::from_seconds(0.002));
        assert_eq!(tracker.frequency(), SampleRate::from_hertz(500.0));
        assert_eq!(
            tracker.check(false, TimestampTicks::from_ticks(10_001), POLICY),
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
            tracker.check(false, TimestampTicks::from_ticks(5_000), POLICY),
            None,
        );
        // First stable reading records `last_reading` without reconfiguring yet.
        assert_eq!(
            tracker.check(false, TimestampTicks::from_ticks(5_001), POLICY),
            None,
        );
        let changed = tracker
            .check(false, TimestampTicks::from_ticks(10_002), POLICY)
            .expect("frequency changed");
        assert!(changed.as_hertz() < 300.0);

        // Once initial calibration finishes on the first stable reading, idle
        // deviations do not reconfigure until running or recalibrate().
        for _ in 0..500 {
            tracker.update(VescSeconds::from_seconds(0.002));
        }
        assert_eq!(
            tracker.check(false, TimestampTicks::from_ticks(15_003), POLICY),
            None,
        );
        assert_eq!(
            tracker.check(false, TimestampTicks::from_ticks(20_004), POLICY),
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
            tracker.check(true, TimestampTicks::from_ticks(20_000), POLICY),
            None,
        );
        assert_eq!(
            tracker.check(true, TimestampTicks::from_ticks(25_001), POLICY),
            None,
        );
        assert!(
            tracker
                .check(true, TimestampTicks::from_ticks(30_002), POLICY)
                .is_some()
        );
    }

    #[test]
    fn recalibrate_re_enables_idle_adoption_and_zero_elapsed_stays_bounded() {
        let mut tracker = tracker();
        // Two stable readings finish startup calibration while matching seed rate.
        assert_eq!(
            tracker.check(false, TimestampTicks::from_ticks(5_001), POLICY),
            None,
        );
        assert_eq!(
            tracker.check(false, TimestampTicks::from_ticks(10_002), POLICY),
            None,
        );

        tracker.recalibrate(
            SampleRate::from_hertz(250.0),
            TimestampTicks::from_ticks(11_000),
        );
        assert_eq!(
            tracker.check(false, TimestampTicks::from_ticks(16_001), POLICY),
            None,
        );
        assert_eq!(
            tracker.check(false, TimestampTicks::from_ticks(21_002), POLICY),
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
        let slow_policy = SampleRateTrackingPolicy::new(
            Frequency::from_hertz(2.0),
            NonZeroU32::new(5).unwrap(),
            Ratio::from_ratio_const(0.03),
        );
        let mut tracker = SampleRateTracker::new(
            SampleRate::from_hertz(500.0),
            TimestampTicks::from_ticks(0),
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
            tracker.check(true, TimestampTicks::from_ticks(1), slow_policy),
            None,
        );
        assert_eq!(
            tracker.check(true, TimestampTicks::from_ticks(25_001), slow_policy),
            None,
        );
        assert_eq!(
            tracker.check(true, TimestampTicks::from_ticks(25_002), slow_policy),
            None,
        );
        assert_eq!(
            tracker.check(true, TimestampTicks::from_ticks(50_002), slow_policy),
            None,
        );
        assert!(
            tracker
                .check(true, TimestampTicks::from_ticks(50_003), slow_policy)
                .is_some()
        );
    }

    #[test]
    fn zero_or_negative_nominal_rate_does_not_divide_by_zero_in_check() {
        for seed in [0.0, -100.0, f32::NAN] {
            let mut tracker = SampleRateTracker::new(
                SampleRate::from_hertz(seed),
                TimestampTicks::from_ticks(0),
                POLICY,
            );
            // Before any valid sample is observed, check() stays inert.
            assert_eq!(
                tracker.check(true, TimestampTicks::from_ticks(5_001), POLICY),
                None,
            );

            for _ in 0..500 {
                tracker.update(VescSeconds::from_seconds(0.002));
            }
            assert!(tracker.frequency().as_hertz().is_finite());
            assert_eq!(
                tracker.check(true, TimestampTicks::from_ticks(10_002), POLICY),
                None,
            );
            let adopted = tracker
                .check(true, TimestampTicks::from_ticks(15_003), POLICY)
                .expect("stable observed rate replaces invalid nominal seed");
            assert!(adopted.as_hertz().is_finite());
            assert!((adopted.as_hertz() - 500.0).abs() < 5.0);
        }
    }
}
