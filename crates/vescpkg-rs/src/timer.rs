//! Sleep scheduling for fixed-rate package loops.

use core::time::Duration;

use crate::{SYSTEM_TICK_RATE_HZ, SampleRate, TickDuration, VescSeconds};

#[expect(
    clippy::cast_precision_loss,
    reason = "10 kHz is exactly representable in f32"
)]
const TICKS_PER_SECOND: f32 = SYSTEM_TICK_RATE_HZ as f32;

/// System-tick timing for a fixed-rate package loop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedRateLoopTiming {
    period: TickDuration,
}

impl FixedRateLoopTiming {
    /// Build loop timing from a requested sample rate.
    #[must_use]
    pub fn from_sample_rate(sample_rate: SampleRate) -> Self {
        let ticks = crate::protocol_buffer::saturating_trunc_f32_to_u32(
            TICKS_PER_SECOND / sample_rate.as_hertz(),
        )
        .max(1);
        Self {
            period: TickDuration::from_ticks(ticks),
        }
    }

    /// Return the nominal sleep duration before accounting for loop work.
    #[must_use]
    pub fn nominal_sleep(self) -> Duration {
        self.period.into()
    }

    /// Return the remaining sleep after rounding work time to system ticks.
    #[must_use]
    pub fn sleep_after_work(self, elapsed: VescSeconds) -> Duration {
        let elapsed = elapsed.as_seconds();
        if !elapsed.is_finite() || elapsed < 0.0 {
            return self.nominal_sleep();
        }
        let work_ticks =
            crate::protocol_buffer::saturating_trunc_f32_to_u32(elapsed * TICKS_PER_SECOND + 0.5);
        Duration::from(TickDuration::from_ticks(
            self.period.as_ticks().saturating_sub(work_ticks).max(1),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::FixedRateLoopTiming;
    use crate::{SampleRate, VescSeconds};
    use core::time::Duration;

    #[test]
    fn fixed_rate_loop_timing_rounds_work_to_system_ticks() {
        let timing = FixedRateLoopTiming::from_sample_rate(SampleRate::from_hertz(832.0));

        assert_eq!(timing.nominal_sleep(), Duration::from_micros(1_200));
        assert_eq!(
            timing.sleep_after_work(VescSeconds::from_seconds(0.000_31)),
            Duration::from_micros(900),
        );
    }

    #[test]
    fn tick_conversion_handles_boundaries_without_wide_division() {
        use crate::TickDuration;
        for (ticks, expected) in [
            (0, Duration::ZERO),
            (1, Duration::from_micros(100)),
            (9_999, Duration::from_micros(999_900)),
            (10_000, Duration::from_secs(1)),
            (u32::MAX, Duration::new(429_496, 729_500_000)),
        ] {
            assert_eq!(Duration::from(TickDuration::from_ticks(ticks)), expected);
        }
    }

    #[test]
    fn fixed_rate_loop_timing_retains_one_tick_after_delays() {
        let timing = FixedRateLoopTiming::from_sample_rate(SampleRate::from_hertz(500.0));

        assert_eq!(
            timing.sleep_after_work(VescSeconds::from_seconds(0.025)),
            Duration::from_micros(100),
        );
        assert_eq!(
            timing.sleep_after_work(VescSeconds::from_seconds(f32::NAN)),
            timing.nominal_sleep(),
        );
    }
}
