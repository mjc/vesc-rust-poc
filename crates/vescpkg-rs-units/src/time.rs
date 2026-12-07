//! Time units for VESC's 10 kHz system tick clock and VESC float seconds.
//!
//! Prefer [`SystemTicks`] and [`TimestampTicks`] for normal package time arithmetic.
//! [`VescSeconds`] models firmware APIs that expose durations as `f32` seconds.

use core::time::Duration;

use crate::{scalar_int_unit, scalar_unit};

/// VESC system tick rate: 100 us resolution.
pub const SYSTEM_TICK_RATE_HZ: u64 = 10_000;

const TICKS_PER_SECOND: u32 = 10_000;
const NANOS_PER_TICK: u32 = 1_000_000_000 / TICKS_PER_SECOND;
const _: () = assert!(SYSTEM_TICK_RATE_HZ == 10_000);

/// Duration measured in VESC 100 us system ticks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(transparent)]
pub struct SystemTicks(fugit::TimerDurationU32<SYSTEM_TICK_RATE_HZ>);

impl Default for SystemTicks {
    fn default() -> Self {
        Self::ZERO
    }
}

impl core::hash::Hash for SystemTicks {
    fn hash<H: core::hash::Hasher>(&self, state: &mut H) {
        self.as_ticks().hash(state);
    }
}

impl SystemTicks {
    /// Zero system-tick duration.
    pub const ZERO: Self = Self::from_ticks(0);

    /// Construct a duration from VESC 100 us ticks.
    #[must_use]
    pub const fn from_ticks(ticks: u32) -> Self {
        Self(fugit::TimerDurationU32::from_ticks(ticks))
    }

    /// Return the raw 100 us tick count.
    #[must_use]
    pub const fn as_ticks(self) -> u32 {
        self.0.as_ticks()
    }

    /// Return this duration truncated to whole milliseconds.
    #[must_use]
    pub const fn as_millis(self) -> u32 {
        self.0.as_millis()
    }

    /// Convert this duration to VESC's floating-point seconds representation.
    #[must_use]
    pub fn as_vesc_seconds(self) -> VescSeconds {
        VescSeconds::from_seconds(system_ticks_as_secs_f32(self))
    }

    /// Wrap a `fugit` 10 kHz duration.
    #[must_use]
    pub const fn from_fugit(duration: fugit::TimerDurationU32<SYSTEM_TICK_RATE_HZ>) -> Self {
        Self(duration)
    }

    /// Unwrap into the underlying `fugit` 10 kHz duration.
    #[must_use]
    pub const fn into_fugit(self) -> fugit::TimerDurationU32<SYSTEM_TICK_RATE_HZ> {
        self.0
    }
}

impl From<fugit::TimerDurationU32<SYSTEM_TICK_RATE_HZ>> for SystemTicks {
    fn from(duration: fugit::TimerDurationU32<SYSTEM_TICK_RATE_HZ>) -> Self {
        Self(duration)
    }
}

impl From<SystemTicks> for fugit::TimerDurationU32<SYSTEM_TICK_RATE_HZ> {
    fn from(ticks: SystemTicks) -> Self {
        ticks.0
    }
}

impl From<SystemTicks> for Duration {
    fn from(ticks: SystemTicks) -> Self {
        let raw = ticks.as_ticks();
        #[expect(
            clippy::arithmetic_side_effects,
            reason = "TICKS_PER_SECOND is nonzero and (raw % TICKS_PER_SECOND) * NANOS_PER_TICK < 1_000_000_000"
        )]
        Self::new(
            u64::from(raw / TICKS_PER_SECOND),
            (raw % TICKS_PER_SECOND) * NANOS_PER_TICK,
        )
    }
}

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

    /// Advance this timestamp in 32-bit wrapping tick space.
    #[must_use]
    pub const fn wrapping_add(self, duration: SystemTicks) -> Self {
        Self::from_ticks(self.as_ticks().wrapping_add(duration.as_ticks()))
    }

    /// Move this timestamp backward in 32-bit wrapping tick space.
    #[must_use]
    pub const fn wrapping_sub(self, duration: SystemTicks) -> Self {
        Self::from_ticks(self.as_ticks().wrapping_sub(duration.as_ticks()))
    }

    /// Return whether `self` is strictly later than `earlier` in 32-bit
    /// wrapping tick space using signed half-range comparison.
    #[must_use]
    pub const fn is_after(self, earlier: Self) -> bool {
        self.as_ticks()
            .wrapping_sub(earlier.as_ticks())
            .cast_signed()
            > 0
    }

    /// Return whether `self` is strictly earlier than `later` in 32-bit
    /// wrapping tick space using signed half-range comparison.
    #[must_use]
    pub const fn is_before(self, later: Self) -> bool {
        later.is_after(self)
    }

    /// Return this timestamp truncated to whole milliseconds since boot.
    #[must_use]
    pub const fn as_millis(self) -> u32 {
        SystemTicks::from_ticks(self.as_ticks()).as_millis()
    }

    /// Convert this firmware timestamp to VESC's floating-point seconds representation.
    #[must_use]
    pub fn as_vesc_seconds(self) -> VescSeconds {
        SystemTicks::from_ticks(self.as_ticks()).as_vesc_seconds()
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

impl core::ops::Mul<VescSeconds> for Frequency {
    type Output = f32;

    fn mul(self, rhs: VescSeconds) -> Self::Output {
        self.as_hertz() * rhs.as_seconds()
    }
}

impl core::ops::Mul<Frequency> for VescSeconds {
    type Output = f32;

    fn mul(self, rhs: Frequency) -> Self::Output {
        self.as_seconds() * rhs.as_hertz()
    }
}

impl core::ops::Mul<VescSeconds> for SampleRate {
    type Output = f32;

    fn mul(self, rhs: VescSeconds) -> Self::Output {
        self.as_hertz() * rhs.as_seconds()
    }
}

impl core::ops::Mul<SampleRate> for VescSeconds {
    type Output = f32;

    fn mul(self, rhs: SampleRate) -> Self::Output {
        self.as_seconds() * rhs.as_hertz()
    }
}

impl core::ops::Div<SampleRate> for Frequency {
    type Output = f32;

    fn div(self, rhs: SampleRate) -> Self::Output {
        self.as_hertz() / rhs.as_hertz()
    }
}

impl core::ops::Div<Frequency> for SampleRate {
    type Output = f32;

    fn div(self, rhs: Frequency) -> Self::Output {
        self.as_hertz() / rhs.as_hertz()
    }
}

// A firmware tick counter has 32 integer bits, while `f32` stores 24 significant
// bits. Converting a large counter therefore rounds away some low-order ticks.
// That is intentional here: VESC exposes this boundary as floating-point
// seconds, and callers needing exact timing retain the typed `SystemTicks`.
#[expect(
    clippy::as_conversions,
    clippy::cast_precision_loss,
    reason = "single hardware vcvt.f32.u32 avoids splitting u32 ticks into u16 halves"
)]
pub(crate) fn system_ticks_as_secs_f32(ticks: SystemTicks) -> f32 {
    (ticks.as_ticks() as f32) / (SYSTEM_TICK_RATE_HZ as f32)
}
