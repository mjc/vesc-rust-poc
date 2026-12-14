//! Wrapping 32-bit microsecond timestamps and microsecond durations.
//!
//! [`TimestampUs`] represents a point on a wrapping 32-bit microsecond clock and
//! intentionally omits [`Ord`] and [`PartialOrd`] so callers measure intervals
//! with [`TimestampUs::elapsed_since`] instead of comparing raw counters across
//! rollover. [`Micros`] represents an elapsed microsecond duration and supports
//! total ordering and saturating arithmetic.

use vescpkg_rs_units::{SystemTicks, TimestampTicks};

/// Elapsed duration measured in microseconds.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct Micros(u32);

impl Micros {
    /// Zero microsecond duration.
    pub const ZERO: Self = Self(0);

    /// Construct a duration from raw microseconds.
    #[must_use]
    pub const fn from_micros(us: u32) -> Self {
        Self(us)
    }

    /// Construct a duration from milliseconds, saturating at `u32::MAX` microseconds.
    #[must_use]
    pub const fn from_millis(ms: u32) -> Self {
        Self(ms.saturating_mul(1_000))
    }

    /// Return the duration in raw microseconds.
    #[must_use]
    pub const fn as_micros(self) -> u32 {
        self.0
    }

    /// Add two durations, saturating at `u32::MAX` microseconds.
    #[must_use]
    pub const fn saturating_add(self, rhs: Self) -> Self {
        Self(self.0.saturating_add(rhs.0))
    }

    /// Subtract `rhs` from `self`, saturating at zero.
    #[must_use]
    pub const fn saturating_sub(self, rhs: Self) -> Self {
        Self(self.0.saturating_sub(rhs.0))
    }

    /// Convert a VESC 100 us system-tick duration to microseconds, saturating on overflow.
    #[must_use]
    pub const fn from_system_ticks(ticks: SystemTicks) -> Self {
        Self(ticks.as_ticks().saturating_mul(100))
    }
}

impl From<SystemTicks> for Micros {
    fn from(ticks: SystemTicks) -> Self {
        Self::from_system_ticks(ticks)
    }
}

/// Instant on a wrapping 32-bit microsecond clock.
///
/// This type intentionally does not implement [`Ord`] or [`PartialOrd`] because
/// 32-bit microsecond counters wrap every ~71.6 minutes. Measure elapsed time
/// with [`TimestampUs::elapsed_since`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct TimestampUs(u32);

impl TimestampUs {
    /// Zero microsecond timestamp.
    pub const ZERO: Self = Self(0);

    /// Construct a timestamp from raw wrapping microseconds.
    #[must_use]
    pub const fn from_micros(us: u32) -> Self {
        Self(us)
    }

    /// Convert a wrapping VESC 100 us system-tick timestamp to wrapping microseconds.
    #[must_use]
    pub const fn from_system_ticks(ticks: TimestampTicks) -> Self {
        Self(ticks.as_ticks().wrapping_mul(100))
    }

    /// Return the raw wrapping microsecond counter value.
    #[must_use]
    pub const fn as_micros(self) -> u32 {
        self.0
    }

    /// Return the wrapping elapsed duration from `earlier` to `self`.
    #[must_use]
    pub const fn elapsed_since(self, earlier: Self) -> Micros {
        Micros::from_micros(self.0.wrapping_sub(earlier.0))
    }

    /// Advance this timestamp by `delta` in wrapping 32-bit microsecond space.
    #[must_use]
    pub const fn wrapping_add(self, delta: Micros) -> Self {
        Self(self.0.wrapping_add(delta.as_micros()))
    }

    /// Move this timestamp backward by `delta` in wrapping 32-bit microsecond space.
    #[must_use]
    pub const fn wrapping_sub(self, delta: Micros) -> Self {
        Self(self.0.wrapping_sub(delta.as_micros()))
    }
}

impl From<TimestampTicks> for TimestampUs {
    fn from(ticks: TimestampTicks) -> Self {
        Self::from_system_ticks(ticks)
    }
}

#[cfg(test)]
mod tests {
    use core::cmp::Ordering;

    use vescpkg_rs_units::{SystemTicks, TimestampTicks};

    use super::{Micros, TimestampUs};

    #[test]
    fn from_millis_scales_and_saturates() {
        assert_eq!(Micros::from_millis(0), Micros::ZERO);
        assert_eq!(Micros::from_millis(25), Micros::from_micros(25_000));
        assert_eq!(
            Micros::from_millis(4_294_967),
            Micros::from_micros(4_294_967_000)
        );
        assert_eq!(
            Micros::from_millis(4_294_968),
            Micros::from_micros(u32::MAX)
        );
        assert_eq!(Micros::from_millis(u32::MAX), Micros::from_micros(u32::MAX));
    }

    #[test]
    fn from_system_ticks_converts_durations_and_timestamps() {
        let ticks = SystemTicks::from_ticks(42);
        assert_eq!(Micros::from_system_ticks(ticks), Micros::from_micros(4_200));
        assert_eq!(Micros::from(ticks), Micros::from_micros(4_200));

        let saturating_ticks = SystemTicks::from_ticks(u32::MAX);
        assert_eq!(
            Micros::from_system_ticks(saturating_ticks),
            Micros::from_micros(u32::MAX)
        );

        let ts_ticks = TimestampTicks::from_ticks(123);
        assert_eq!(
            TimestampUs::from_system_ticks(ts_ticks),
            TimestampUs::from_micros(12_300)
        );
        assert_eq!(
            TimestampUs::from(ts_ticks),
            TimestampUs::from_micros(12_300)
        );

        let wrapping_ticks = TimestampTicks::from_ticks(u32::MAX);
        assert_eq!(
            TimestampUs::from_system_ticks(wrapping_ticks),
            TimestampUs::from_micros(u32::MAX.wrapping_mul(100))
        );
    }

    #[test]
    fn elapsed_since_handles_wraparound() {
        let earlier = TimestampUs::from_micros(u32::MAX - 99);
        let later = TimestampUs::from_micros(50);
        assert_eq!(later.elapsed_since(earlier), Micros::from_micros(150));
        assert_eq!(earlier.elapsed_since(earlier), Micros::ZERO);
        assert_eq!(
            TimestampUs::from_micros(500).elapsed_since(TimestampUs::from_micros(200)),
            Micros::from_micros(300)
        );
    }

    #[test]
    fn wrapping_add_and_sub_round_trip_across_rollover() {
        let delta = Micros::from_micros(250);
        for raw in [0, 100, u32::MAX - 100, u32::MAX] {
            let start = TimestampUs::from_micros(raw);
            let advanced = start.wrapping_add(delta);
            assert_eq!(advanced.elapsed_since(start), delta);
            assert_eq!(advanced.wrapping_sub(delta), start);
            assert_eq!(start.wrapping_sub(delta).wrapping_add(delta), start);
        }
    }

    #[test]
    fn micros_ordering_and_saturating_arithmetic() {
        let a = Micros::from_micros(100);
        let b = Micros::from_micros(500);
        assert_eq!(a.cmp(&b), Ordering::Less);
        assert_eq!(b.cmp(&a), Ordering::Greater);
        assert_eq!(a.cmp(&Micros::from_micros(100)), Ordering::Equal);
        assert!(Micros::ZERO < a && a < b);

        assert_eq!(a.saturating_add(b), Micros::from_micros(600));
        assert_eq!(
            Micros::from_micros(u32::MAX).saturating_add(a),
            Micros::from_micros(u32::MAX)
        );
        assert_eq!(b.saturating_sub(a), Micros::from_micros(400));
        assert_eq!(a.saturating_sub(b), Micros::ZERO);
    }
}
