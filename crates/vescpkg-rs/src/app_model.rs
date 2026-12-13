//! Core time and typed acquisition models for package applications.

use core::time::Duration;

use crate::TimestampTicks;

/// A single application update's timing information.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tick {
    /// Current wrapping hardware timestamp.
    pub now: TimestampTicks,
    /// Monotonic elapsed time since the clock's origin.
    pub elapsed: Duration,
    /// Time since the previous update.
    pub delta: Duration,
    /// Number of updates observed by this clock.
    pub sequence: u32,
    /// Number of full fixed-rate deadlines missed since the previous update.
    pub missed_deadlines: u32,
}

/// Scheduling strategy used by an application task.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SchedulePolicy {
    /// Wait one nominal period after each completed update.
    FixedDelay,
    /// Preserve nominal deadlines and account for missed periods.
    FixedRate,
    /// Run in response to a hardware event.
    HardwareEvent,
    /// Run only when explicitly requested.
    OnDemand,
    /// Run when deferred work is available.
    Deferred,
}

/// Action to take when a fixed-rate update misses deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OverrunPolicy {
    /// Skip missed updates and resume at the next deadline.
    SkipMissed,
    /// Run one catch-up update.
    CatchUpSingle,
}

/// Convert 10 kHz ticks to a duration using 32-bit tick arithmetic.
#[must_use]
pub fn duration_from_10khz_ticks(ticks: u32) -> Duration {
    Duration::new(u64::from(ticks / 10_000), (ticks % 10_000) * 100_000)
}

/// Wrapping-safe accumulator for a 10 kHz hardware clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PeriodicClock {
    previous_ticks: Option<u32>,
    elapsed_secs: u64,
    elapsed_subsec_nanos: u32,
    sequence: u32,
    nominal_now: u32,
}

impl PeriodicClock {
    /// Create an unstarted clock.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            previous_ticks: None,
            elapsed_secs: 0,
            elapsed_subsec_nanos: 0,
            sequence: 0,
            nominal_now: 0,
        }
    }

    /// Advance from a hardware timestamp.
    pub fn advance_ticks(
        &mut self,
        now: TimestampTicks,
        nominal_period: Duration,
        policy: SchedulePolicy,
    ) -> Tick {
        let current = now.as_ticks();
        let Some(previous) = self.previous_ticks else {
            let elapsed = duration_from_10khz_ticks(current);
            self.previous_ticks = Some(current);
            self.elapsed_secs = elapsed.as_secs();
            self.elapsed_subsec_nanos = elapsed.subsec_nanos();
            self.sequence = 1;
            return Tick {
                now,
                elapsed,
                delta: Duration::ZERO,
                sequence: 1,
                missed_deadlines: 0,
            };
        };

        let delta_ticks = current.wrapping_sub(previous);
        self.previous_ticks = Some(current);
        let delta = duration_from_10khz_ticks(delta_ticks);
        self.accumulate(delta_ticks);
        self.sequence = self.sequence.wrapping_add(1);
        let nominal_ticks = duration_to_10khz_ticks(nominal_period);
        let missed_deadlines = if policy == SchedulePolicy::FixedRate
            && nominal_period > Duration::ZERO
            && nominal_ticks > 0
            && delta_ticks > nominal_ticks
        {
            (delta_ticks / nominal_ticks).saturating_sub(1)
        } else {
            0
        };
        Tick {
            now,
            elapsed: self.elapsed(),
            delta,
            sequence: self.sequence,
            missed_deadlines,
        }
    }

    /// Advance by a nominal period when a hardware timestamp is unavailable.
    pub fn advance_nominal(&mut self, nominal_period: Duration) -> Tick {
        let first = self.sequence == 0;
        let nominal_ticks = duration_to_10khz_ticks(nominal_period);
        self.nominal_now = self.nominal_now.wrapping_add(nominal_ticks);
        let now = TimestampTicks::from_ticks(self.nominal_now);
        self.sequence = self.sequence.wrapping_add(1);
        if first {
            self.elapsed_secs = nominal_period.as_secs();
            self.elapsed_subsec_nanos = nominal_period.subsec_nanos();
            Tick {
                now,
                elapsed: nominal_period,
                delta: Duration::ZERO,
                sequence: self.sequence,
                missed_deadlines: 0,
            }
        } else {
            self.accumulate(nominal_ticks);
            Tick {
                now,
                elapsed: self.elapsed(),
                delta: nominal_period,
                sequence: self.sequence,
                missed_deadlines: 0,
            }
        }
    }

    fn accumulate(&mut self, delta_ticks: u32) {
        let delta_nanos = (delta_ticks % 10_000) * 100_000;
        let nanos = self.elapsed_subsec_nanos + delta_nanos;
        self.elapsed_secs = self
            .elapsed_secs
            .saturating_add(u64::from(delta_ticks / 10_000))
            .saturating_add(u64::from(nanos / 1_000_000_000));
        self.elapsed_subsec_nanos = nanos % 1_000_000_000;
    }

    fn elapsed(&self) -> Duration {
        Duration::new(self.elapsed_secs, self.elapsed_subsec_nanos)
    }
}

impl Default for PeriodicClock {
    fn default() -> Self {
        Self::new()
    }
}

#[allow(
    clippy::cast_possible_truncation,
    reason = "the low 32 bits preserve wrapping tick arithmetic for oversized nominal durations"
)]
fn duration_to_10khz_ticks(duration: Duration) -> u32 {
    let whole = (duration.as_secs() as u32).wrapping_mul(10_000);
    whole.wrapping_add(duration.subsec_nanos() / 100_000)
}

/// A value paired with the hardware time at which it was acquired.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample<T> {
    /// Acquired value.
    pub value: T,
    /// Acquisition timestamp.
    pub sampled_at: TimestampTicks,
}

impl<T> Sample<T> {
    /// Create a timestamped sample.
    #[must_use]
    pub const fn new(value: T, sampled_at: TimestampTicks) -> Self {
        Self { value, sampled_at }
    }

    /// Return the wrapping-safe age at `now`.
    #[must_use]
    pub const fn age_at(&self, now: TimestampTicks) -> Duration {
        let ticks = now.as_ticks().wrapping_sub(self.sampled_at.as_ticks());
        Duration::new((ticks / 10_000) as u64, (ticks % 10_000) * 100_000)
    }

    /// Whether this sample is no older than `max_age`.
    #[must_use]
    pub fn is_fresh_at(&self, now: TimestampTicks, max_age: Duration) -> bool {
        self.age_at(now) <= max_age
    }
}

/// Why a typed reading is unavailable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unavailable {
    /// The device does not support this reading.
    Unsupported,
    /// No sample is ready yet.
    NotReady,
    /// The acquired value is invalid.
    Invalid,
    /// The last sample is too old.
    Stale,
    /// Acquisition failed.
    ReadFailed,
}

impl core::fmt::Display for Unavailable {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Unsupported => "unsupported",
            Self::NotReady => "not ready",
            Self::Invalid => "invalid",
            Self::Stale => "stale",
            Self::ReadFailed => "read failed",
        })
    }
}

impl core::error::Error for Unavailable {}

/// A reading that may be unavailable.
pub type Reading<T> = Result<Sample<T>, Unavailable>;

/// Convenience operations for typed readings.
pub trait ReadingExt<T> {
    /// Consume the reading and return its value when available.
    fn value(self) -> Option<T>;
    /// Consume the reading and return its value only while fresh.
    fn fresh_value(self, now: TimestampTicks, max_age: Duration) -> Option<T>;
}

impl<T> ReadingExt<T> for Reading<T> {
    fn value(self) -> Option<T> {
        self.ok().map(|sample| sample.value)
    }
    fn fresh_value(self, now: TimestampTicks, max_age: Duration) -> Option<T> {
        self.ok()
            .filter(|sample| sample.is_fresh_at(now, max_age))
            .map(|sample| sample.value)
    }
}

/// Shared controller configuration alias.
pub type ControllerConfig = crate::AppSettings;
