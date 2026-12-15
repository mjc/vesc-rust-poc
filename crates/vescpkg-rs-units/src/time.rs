//! Time units for VESC's 10 kHz system tick clock and VESC float seconds.
//!
//! Prefer [`TickDuration`] and [`SystemInstant`] for normal package time arithmetic.
//! [`VescSeconds`] models firmware APIs that expose durations as `f32` seconds.

use core::time::Duration;

use crate::scalar_unit;

/// VESC system tick rate: 100 us resolution.
pub const SYSTEM_TICK_RATE_HZ: u32 = 10_000;

#[expect(
    clippy::as_conversions,
    reason = "fugit takes the clock frequency as a u64 const parameter"
)]
type Ticks = fugit::TimerDurationU32<{ SYSTEM_TICK_RATE_HZ as u64 }>;
const NANOS_PER_TICK: u32 = 1_000_000_000 / SYSTEM_TICK_RATE_HZ;

/// Duration measured in VESC 100 us system ticks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(transparent)]
pub struct TickDuration(Ticks);

impl Default for TickDuration {
    fn default() -> Self {
        Self::ZERO
    }
}

impl core::hash::Hash for TickDuration {
    fn hash<H: core::hash::Hasher>(&self, state: &mut H) {
        self.as_ticks().hash(state);
    }
}

impl TickDuration {
    /// The smallest interval the system counter can measure.
    pub const RESOLUTION: Duration = Duration::new(0, NANOS_PER_TICK);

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

    /// Convert a standard duration only if it fits in whole system ticks.
    #[must_use]
    pub fn checked_from_duration(duration: Duration) -> Option<Self> {
        let nanos = duration.subsec_nanos();
        if !nanos.is_multiple_of(NANOS_PER_TICK) {
            return None;
        }
        let whole = u32::try_from(duration.as_secs())
            .ok()?
            .checked_mul(SYSTEM_TICK_RATE_HZ)?;
        whole
            .checked_add(nanos / NANOS_PER_TICK)
            .map(Self::from_ticks)
    }

    /// Convert whole seconds, clamping at the largest representable interval.
    #[must_use]
    pub const fn saturating_from_secs(seconds: u32) -> Self {
        Self::from_ticks(seconds.saturating_mul(SYSTEM_TICK_RATE_HZ))
    }

    /// Convert milliseconds, clamping at the largest representable interval.
    #[must_use]
    pub const fn saturating_from_millis(millis: u32) -> Self {
        Self::from_ticks(millis.saturating_mul(SYSTEM_TICK_RATE_HZ / 1_000))
    }

    /// Return the exact number of microseconds, including intervals longer than an hour.
    #[must_use]
    pub fn as_micros(self) -> u64 {
        u64::from(self.as_ticks()).saturating_mul(u64::from(NANOS_PER_TICK / 1_000))
    }
}

impl From<Ticks> for TickDuration {
    fn from(duration: Ticks) -> Self {
        Self(duration)
    }
}

impl From<TickDuration> for Ticks {
    fn from(ticks: TickDuration) -> Self {
        ticks.0
    }
}

impl From<TickDuration> for Duration {
    fn from(ticks: TickDuration) -> Self {
        let raw = ticks.as_ticks();
        #[expect(
            clippy::arithmetic_side_effects,
            reason = "SYSTEM_TICK_RATE_HZ is nonzero and (raw % SYSTEM_TICK_RATE_HZ) * NANOS_PER_TICK < 1_000_000_000"
        )]
        Self::new(
            u64::from(raw / SYSTEM_TICK_RATE_HZ),
            (raw % SYSTEM_TICK_RATE_HZ) * NANOS_PER_TICK,
        )
    }
}

/// A reading of the wrapping 10 kHz system counter.
///
/// Use [`Self::checked_duration_since`] when observations may arrive out of order.
/// With two readings alone, elapsed times of half a counter cycle or more
/// cannot be distinguished from a reversed pair.
///
/// ```compile_fail
/// use vescpkg_rs_units::SystemInstant;
/// let _ = SystemInstant::from_ticks(1) > SystemInstant::from_ticks(u32::MAX);
/// ```
///
/// ```compile_fail
/// use vescpkg_rs_units::SystemInstant;
/// let now = SystemInstant::from_ticks(10);
/// let _ = now.wrapping_add(now);
/// ```
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct SystemInstant(u32);

scalar_unit!(VescSeconds, from_seconds, as_seconds, "VESC float seconds");
scalar_unit!(Frequency, from_hertz, as_hertz, "hertz");
scalar_unit!(SampleRate, from_hertz, as_hertz, "hertz");

impl SystemInstant {
    /// Read a raw firmware or wire counter.
    #[must_use]
    pub const fn from_ticks(ticks: u32) -> Self {
        Self(ticks)
    }

    /// Return the raw counter for firmware or wire output.
    #[must_use]
    pub const fn as_ticks(self) -> u32 {
        self.0
    }

    /// Return the counter offset since zero, which resets on every wrap.
    #[must_use]
    pub const fn since_wrap(self) -> TickDuration {
        TickDuration::from_ticks(self.0)
    }

    /// Return elapsed time for equal or forward readings less than half a cycle apart.
    #[must_use]
    pub const fn checked_duration_since(self, earlier: Self) -> Option<TickDuration> {
        let elapsed = self.wrapping_duration_since(earlier);
        if elapsed.as_ticks() < 1 << 31 {
            Some(elapsed)
        } else {
            None
        }
    }

    /// Return the unsigned wrapping duration since an earlier VESC timestamp.
    #[must_use]
    pub const fn wrapping_duration_since(self, earlier: Self) -> TickDuration {
        TickDuration::from_ticks(self.as_ticks().wrapping_sub(earlier.as_ticks()))
    }

    /// Advance this timestamp in 32-bit wrapping tick space.
    #[must_use]
    pub const fn wrapping_add(self, duration: TickDuration) -> Self {
        Self::from_ticks(self.as_ticks().wrapping_add(duration.as_ticks()))
    }

    /// Move this timestamp backward in 32-bit wrapping tick space.
    #[must_use]
    pub const fn wrapping_sub(self, duration: TickDuration) -> Self {
        Self::from_ticks(self.as_ticks().wrapping_sub(duration.as_ticks()))
    }

    /// Return whether `self` is strictly later than `earlier` in 32-bit
    /// wrapping tick space within the forward half-cycle.
    #[must_use]
    pub const fn is_after(self, earlier: Self) -> bool {
        self.0 != earlier.0 && self.checked_duration_since(earlier).is_some()
    }

    /// Return whether `self` is strictly earlier than `later` in 32-bit
    /// wrapping tick space within the forward half-cycle.
    #[must_use]
    pub const fn is_before(self, later: Self) -> bool {
        later.is_after(self)
    }
}

impl VescSeconds {
    /// Truncate a firmware timeout to whole ticks. Negative values and NaN
    /// map to zero. Overflow and positive infinity saturate at the maximum.
    #[must_use]
    #[expect(
        clippy::as_conversions,
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss,
        reason = "the tick rate is exact in f32 and the firmware timeout conversion truncates and saturates"
    )]
    pub const fn saturating_to_ticks(self) -> TickDuration {
        TickDuration::from_ticks((self.as_seconds() * SYSTEM_TICK_RATE_HZ as f32) as u32)
    }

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
// seconds, and callers needing exact timing retain the typed `TickDuration`.
#[expect(
    clippy::as_conversions,
    clippy::cast_precision_loss,
    reason = "single hardware vcvt.f32.u32 avoids splitting u32 ticks into u16 halves"
)]
pub(crate) fn system_ticks_as_secs_f32(ticks: TickDuration) -> f32 {
    (ticks.as_ticks() as f32) / (SYSTEM_TICK_RATE_HZ as f32)
}
