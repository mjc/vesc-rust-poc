//! Time aliases for VESC's 10 kHz system tick clock and VESC float seconds.
//!
//! Prefer [`SystemTicks`] and [`TimestampTicks`] for normal package time arithmetic.
//! [`VescSeconds`] models firmware APIs that expose durations as `f32` seconds.

use crate::{scalar_int_unit, scalar_unit};

/// VESC system tick rate: 100 us resolution.
pub const SYSTEM_TICK_RATE_HZ: u64 = 10_000;

/// Duration measured in VESC 100 us system ticks.
pub type SystemTicks = fugit::TimerDurationU32<SYSTEM_TICK_RATE_HZ>;

scalar_int_unit!(TimestampTicks, from_ticks, as_ticks, u32, "system ticks");
scalar_unit!(VescSeconds, from_seconds, as_seconds, "VESC float seconds");
scalar_unit!(Frequency, from_hertz, as_hertz, "hertz");
scalar_unit!(SampleRate, from_hertz, as_hertz, "hertz");

impl TimestampTicks {
    /// Return the unsigned wrapping duration since an earlier VESC timestamp.
    #[must_use]
    pub const fn wrapping_duration_since(self, earlier: Self) -> SystemTicks {
        SystemTicks::from_ticks(self.as_ticks().wrapping_sub(earlier.as_ticks()))
    }

    /// Return this timestamp truncated to whole milliseconds since boot.
    #[must_use]
    pub const fn as_millis(self) -> u32 {
        SystemTicks::from_ticks(self.as_ticks()).as_millis()
    }

    /// Convert this firmware timestamp to VESC's floating-point seconds representation.
    #[must_use]
    pub fn as_vesc_seconds(self) -> VescSeconds {
        VescSeconds::from_seconds(system_ticks_as_secs_f32(SystemTicks::from_ticks(
            self.as_ticks(),
        )))
    }
}

impl VescSeconds {
    /// Convert a positive, finite duration into its equivalent sample rate.
    #[must_use]
    pub fn as_sample_rate(self) -> Option<SampleRate> {
        let rate = 1.0 / self.as_seconds();
        (rate.is_finite() && rate > 0.0).then(|| SampleRate::from_hertz(rate))
    }
}

impl SampleRate {
    /// Return the duration of one sample at this rate.
    #[must_use]
    pub fn sample_period(self) -> Option<VescSeconds> {
        let seconds = 1.0 / self.as_hertz();
        (seconds.is_finite() && seconds > 0.0).then(|| VescSeconds::from_seconds(seconds))
    }
}

// A firmware tick counter has 32 integer bits, while `f32` stores 24 significant
// bits. Converting a large counter therefore rounds away some low-order ticks.
// That is intentional here: VESC exposes this boundary as floating-point
// seconds, and callers needing exact timing retain the typed `SystemTicks`.
pub(crate) fn system_ticks_as_secs_f32(ticks: SystemTicks) -> f32 {
    let [low0, low1, high0, high1] = ticks.as_ticks().to_le_bytes();
    let low = f32::from(u16::from_le_bytes([low0, low1]));
    let high = f32::from(u16::from_le_bytes([high0, high1]));
    let ticks_per_second = u16::try_from(SYSTEM_TICK_RATE_HZ).map_or(f32::NAN, f32::from);
    (high * 65_536.0 + low) / ticks_per_second
}
