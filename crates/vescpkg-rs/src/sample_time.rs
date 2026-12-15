//! Allocation-free timing provenance and staleness classification for sampled inputs.

use crate::units::{SystemTicks, TimestampTicks};

/// Timing provenance for one sampled measurement or snapshot.
///
/// Distinguishes hardware/protocol-timestamped acquisitions from synchronous
/// firmware getter reads whose observation time only records when the read
/// completed, as well as values without an available clock reference.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SampleTime {
    /// Hardware or protocol source reported this acquisition tick.
    KnownAcquisition(TimestampTicks),
    /// Synchronous getter finished reading at this tick without source acquisition provenance.
    ReadCompleted(TimestampTicks),
    /// Source acquisition time and observation time are unavailable.
    #[default]
    Unavailable,
}

/// Caller-evaluated freshness state of a [`SampleTime`] or [`TimedSnapshot`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleFreshness {
    /// Source-timestamped sample lies within the caller's `max_age` budget.
    FreshKnown {
        /// Wrapped age from source acquisition to evaluation time.
        age: SystemTicks,
    },
    /// Synchronous getter read completed within `max_age`, with no source acquisition timestamp.
    FreshReadOnly {
        /// Wrapped duration from read completion to evaluation time.
        elapsed: SystemTicks,
    },
    /// Observed elapsed time exceeds the caller's `max_age` budget.
    Stale {
        /// Wrapped elapsed ticks exceeding `max_age`.
        age: SystemTicks,
    },
    /// No source acquisition or observation timestamp is available.
    Unknown,
}

impl SampleFreshness {
    /// Return whether the sample has known source provenance within the caller's age budget.
    #[must_use]
    pub const fn is_known_fresh(self) -> bool {
        match self {
            Self::FreshKnown { .. } => true,
            Self::FreshReadOnly { .. } | Self::Stale { .. } | Self::Unknown => false,
        }
    }

    /// Return whether any observed sample (source-timed or read-timed) is within budget.
    #[must_use]
    pub const fn is_observed_fresh(self) -> bool {
        match self {
            Self::FreshKnown { .. } | Self::FreshReadOnly { .. } => true,
            Self::Stale { .. } | Self::Unknown => false,
        }
    }

    /// Return whether the sample exceeded the caller's `max_age` budget.
    #[must_use]
    pub const fn is_stale(self) -> bool {
        match self {
            Self::Stale { .. } => true,
            Self::FreshKnown { .. } | Self::FreshReadOnly { .. } | Self::Unknown => false,
        }
    }

    /// Return the wrapped age when a source or read timestamp was present.
    #[must_use]
    pub const fn age(self) -> Option<SystemTicks> {
        match self {
            Self::FreshKnown { age } | Self::Stale { age } => Some(age),
            Self::FreshReadOnly { elapsed } => Some(elapsed),
            Self::Unknown => None,
        }
    }
}

impl SampleTime {
    /// Construct provenance from a true hardware or protocol acquisition timestamp.
    #[must_use]
    pub const fn from_source(acquired: TimestampTicks) -> Self {
        Self::KnownAcquisition(acquired)
    }

    /// Construct provenance for a synchronous getter read that only knows completion time.
    #[must_use]
    pub const fn from_read(completed: TimestampTicks) -> Self {
        Self::ReadCompleted(completed)
    }

    /// Return the true acquisition timestamp only when supplied by the sample source.
    #[must_use]
    pub const fn known_acquisition(self) -> Option<TimestampTicks> {
        match self {
            Self::KnownAcquisition(acquired) => Some(acquired),
            Self::ReadCompleted(_) | Self::Unavailable => None,
        }
    }

    /// Return the read-completion timestamp when sampled via a getter without source provenance.
    #[must_use]
    pub const fn read_completed(self) -> Option<TimestampTicks> {
        match self {
            Self::ReadCompleted(completed) => Some(completed),
            Self::KnownAcquisition(_) | Self::Unavailable => None,
        }
    }

    /// Return whichever tick timestamp is attached (`KnownAcquisition` or `ReadCompleted`).
    #[must_use]
    pub const fn timestamp(self) -> Option<TimestampTicks> {
        match self {
            Self::KnownAcquisition(ts) | Self::ReadCompleted(ts) => Some(ts),
            Self::Unavailable => None,
        }
    }

    /// Return elapsed ticks since a known source acquisition, or `None` for getter/missing reads.
    #[must_use]
    pub const fn known_age(self, now: TimestampTicks) -> Option<SystemTicks> {
        match self {
            Self::KnownAcquisition(acquired) => Some(now.wrapping_duration_since(acquired)),
            Self::ReadCompleted(_) | Self::Unavailable => None,
        }
    }

    /// Return wrapped ticks since acquisition or read completion, or `None` when unavailable.
    #[must_use]
    pub const fn observed_elapsed(self, now: TimestampTicks) -> Option<SystemTicks> {
        match self {
            Self::KnownAcquisition(ts) | Self::ReadCompleted(ts) => {
                Some(now.wrapping_duration_since(ts))
            }
            Self::Unavailable => None,
        }
    }

    /// Classify freshness at `now` against a caller-chosen `max_age` budget.
    #[must_use]
    pub const fn freshness(self, now: TimestampTicks, max_age: SystemTicks) -> SampleFreshness {
        match self {
            Self::KnownAcquisition(acquired) => {
                let age = now.wrapping_duration_since(acquired);
                if age.as_ticks() > max_age.as_ticks() {
                    SampleFreshness::Stale { age }
                } else {
                    SampleFreshness::FreshKnown { age }
                }
            }
            Self::ReadCompleted(completed) => {
                let elapsed = now.wrapping_duration_since(completed);
                if elapsed.as_ticks() > max_age.as_ticks() {
                    SampleFreshness::Stale { age: elapsed }
                } else {
                    SampleFreshness::FreshReadOnly { elapsed }
                }
            }
            Self::Unavailable => SampleFreshness::Unknown,
        }
    }
}

/// Outcome of attempting to update a [`TimedSnapshot`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleUpdate {
    /// Snapshot was replaced with newer source data or a getter observation.
    Updated,
    /// Existing snapshot and provenance were kept (same source sample or getter blocked by source time).
    RetainedExisting,
}

impl SampleUpdate {
    /// Return whether the snapshot changed to the new candidate value and timestamp.
    #[must_use]
    pub const fn is_updated(self) -> bool {
        match self {
            Self::Updated => true,
            Self::RetainedExisting => false,
        }
    }

    /// Return whether the existing snapshot and provenance were retained unchanged.
    #[must_use]
    pub const fn is_retained(self) -> bool {
        !self.is_updated()
    }
}

/// Allocation-free typed sample paired with its timing provenance.
///
/// ```
/// use vescpkg_rs::{
///     SampleFreshness, SampleTime, SampleUpdate, Speed, SystemTicks, TimedSnapshot,
///     TimestampTicks,
/// };
///
/// let acquired = TimestampTicks::from_ticks(u32::MAX - 5);
/// let mut gnss_speed = TimedSnapshot::from_source(Speed::from_meters_per_second(4.2), acquired);
/// let now = TimestampTicks::from_ticks(14);
///
/// // Across 32-bit tick wraparound, age is 20 ticks (within a 25-tick caller budget).
/// assert_eq!(
///     gnss_speed.freshness(now, SystemTicks::from_ticks(25)),
///     SampleFreshness::FreshKnown {
///         age: SystemTicks::from_ticks(20),
///     }
/// );
///
/// // Re-reading a timestamp-less synchronous getter cannot refresh a known older sample.
/// assert_eq!(
///     gnss_speed.refresh_from_getter(Speed::from_meters_per_second(0.0), now),
///     SampleUpdate::RetainedExisting
/// );
/// assert_eq!(gnss_speed.time(), SampleTime::KnownAcquisition(acquired));
///
/// // A synchronous getter read without source provenance stays ReadCompleted.
/// let getter_speed = TimedSnapshot::from_getter_read(Speed::from_meters_per_second(3.0), now);
/// assert_eq!(getter_speed.time().known_acquisition(), None);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimedSnapshot<T> {
    value: T,
    time: SampleTime,
}

impl<T> TimedSnapshot<T> {
    /// Pair `value` with explicit [`SampleTime`] provenance.
    #[must_use]
    pub const fn new(value: T, time: SampleTime) -> Self {
        Self { value, time }
    }

    /// Pair `value` with a source-reported acquisition timestamp.
    #[must_use]
    pub const fn from_source(value: T, acquired: TimestampTicks) -> Self {
        Self {
            value,
            time: SampleTime::KnownAcquisition(acquired),
        }
    }

    /// Pair `value` from a synchronous getter with its read-completion timestamp.
    #[must_use]
    pub const fn from_getter_read(value: T, read_completed: TimestampTicks) -> Self {
        Self {
            value,
            time: SampleTime::ReadCompleted(read_completed),
        }
    }

    /// Construct a snapshot when no source or observation clock is available.
    #[must_use]
    pub const fn without_timestamp(value: T) -> Self {
        Self {
            value,
            time: SampleTime::Unavailable,
        }
    }

    /// Borrow the sampled value.
    #[must_use]
    pub const fn value(&self) -> &T {
        &self.value
    }

    /// Return the sampled value by copy.
    #[must_use]
    pub const fn get(self) -> T
    where
        T: Copy,
    {
        self.value
    }

    /// Return the timing provenance attached to this sample.
    #[must_use]
    pub const fn time(&self) -> SampleTime {
        self.time
    }

    /// Classify freshness at `now` against a caller-chosen `max_age` budget.
    #[must_use]
    pub const fn freshness(&self, now: TimestampTicks, max_age: SystemTicks) -> SampleFreshness {
        self.time.freshness(now, max_age)
    }

    /// Refresh from a source-timestamped reading unless the same acquisition tick is re-read.
    pub fn refresh_from_source(&mut self, value: T, acquired: TimestampTicks) -> SampleUpdate {
        if let SampleTime::KnownAcquisition(previous) = self.time
            && previous == acquired
        {
            return SampleUpdate::RetainedExisting;
        }
        self.value = value;
        self.time = SampleTime::KnownAcquisition(acquired);
        SampleUpdate::Updated
    }

    /// Refresh from a synchronous getter without fabricating source acquisition time.
    ///
    /// Returns [`SampleUpdate::RetainedExisting`] without mutating the snapshot when
    /// it already holds a [`SampleTime::KnownAcquisition`] sample, ensuring a
    /// timestamp-less getter read cannot refresh or erase an older known measurement.
    pub fn refresh_from_getter(
        &mut self,
        value: T,
        read_completed: TimestampTicks,
    ) -> SampleUpdate {
        match self.time {
            SampleTime::KnownAcquisition(_) => SampleUpdate::RetainedExisting,
            SampleTime::ReadCompleted(_) | SampleTime::Unavailable => {
                self.value = value;
                self.time = SampleTime::ReadCompleted(read_completed);
                SampleUpdate::Updated
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        AccelerationG, AngularVelocity, ImuAcceleration, ImuAccelerationX, ImuAccelerationY,
        ImuAccelerationZ, ImuAngularRate, ImuAngularRatePitch, ImuAngularRateRoll,
        ImuAngularRateYaw, ImuMagneticField, ImuMagneticFieldX, ImuMagneticFieldY,
        ImuMagneticFieldZ, ImuReadSample, MagneticFluxDensity, Speed, VescSeconds,
    };

    #[test]
    fn wraparound_preserves_elapsed_and_freshness_boundaries() {
        let acquired = TimestampTicks::from_ticks(u32::MAX - 5);
        let read_at = TimestampTicks::from_ticks(u32::MAX - 2);
        let now = TimestampTicks::from_ticks(14);

        let source_time = SampleTime::from_source(acquired);
        assert_eq!(
            source_time.known_age(now),
            Some(SystemTicks::from_ticks(20))
        );
        assert_eq!(
            source_time.freshness(now, SystemTicks::from_ticks(20)),
            SampleFreshness::FreshKnown {
                age: SystemTicks::from_ticks(20),
            }
        );
        assert_eq!(
            source_time.freshness(now, SystemTicks::from_ticks(19)),
            SampleFreshness::Stale {
                age: SystemTicks::from_ticks(20),
            }
        );

        let getter_time = SampleTime::from_read(read_at);
        assert_eq!(getter_time.known_acquisition(), None);
        assert_eq!(getter_time.known_age(now), None);
        assert_eq!(
            getter_time.observed_elapsed(now),
            Some(SystemTicks::from_ticks(17))
        );
        assert_eq!(
            getter_time.freshness(now, SystemTicks::from_ticks(17)),
            SampleFreshness::FreshReadOnly {
                elapsed: SystemTicks::from_ticks(17),
            }
        );
        assert_eq!(
            getter_time.freshness(now, SystemTicks::from_ticks(16)),
            SampleFreshness::Stale {
                age: SystemTicks::from_ticks(17),
            }
        );
    }

    #[test]
    fn stale_classification_tracks_caller_acceptable_age_policy() {
        let acquired = TimestampTicks::from_ticks(100);
        let now = TimestampTicks::from_ticks(120);
        let snapshot = TimedSnapshot::from_source(Speed::from_meters_per_second(2.5), acquired);

        let fast_budget = snapshot.freshness(now, SystemTicks::from_ticks(15));
        assert!(fast_budget.is_stale());
        assert!(!fast_budget.is_observed_fresh());
        assert_eq!(fast_budget.age(), Some(SystemTicks::from_ticks(20)));

        let relaxed_budget = snapshot.freshness(now, SystemTicks::from_ticks(30));
        assert!(relaxed_budget.is_known_fresh());
        assert!(!relaxed_budget.is_stale());
    }

    #[test]
    fn two_reads_of_one_source_sample_keep_original_acquisition_time() {
        let t0 = TimestampTicks::from_ticks(1_000);
        let t1 = TimestampTicks::from_ticks(1_020);
        let mut snapshot = TimedSnapshot::from_source(Speed::from_meters_per_second(3.0), t0);

        assert_eq!(
            snapshot.refresh_from_source(Speed::from_meters_per_second(99.0), t0),
            SampleUpdate::RetainedExisting
        );
        assert_eq!(snapshot.get(), Speed::from_meters_per_second(3.0));
        assert_eq!(snapshot.time(), SampleTime::KnownAcquisition(t0));

        assert_eq!(
            snapshot.refresh_from_source(Speed::from_meters_per_second(3.5), t1),
            SampleUpdate::Updated
        );
        assert_eq!(snapshot.get(), Speed::from_meters_per_second(3.5));
        assert_eq!(snapshot.time(), SampleTime::KnownAcquisition(t1));
    }

    #[test]
    fn getter_reads_and_missing_timestamps_never_invent_or_refresh_source_time() {
        let older_source = TimestampTicks::from_ticks(50);
        let read_time = TimestampTicks::from_ticks(200);
        let mut source_snapshot =
            TimedSnapshot::from_source(Speed::from_meters_per_second(1.5), older_source);

        assert_eq!(
            source_snapshot.refresh_from_getter(Speed::from_meters_per_second(2.0), read_time),
            SampleUpdate::RetainedExisting
        );
        assert_eq!(source_snapshot.get(), Speed::from_meters_per_second(1.5));
        assert_eq!(
            source_snapshot.time(),
            SampleTime::KnownAcquisition(older_source)
        );
        assert!(
            source_snapshot
                .freshness(read_time, SystemTicks::from_ticks(40))
                .is_stale()
        );

        let missing = TimedSnapshot::without_timestamp(Speed::from_meters_per_second(1.0));
        assert_eq!(missing.time().timestamp(), None);
        assert_eq!(missing.time().known_age(read_time), None);
        assert_eq!(missing.time().observed_elapsed(read_time), None);
        assert_eq!(
            missing.freshness(read_time, SystemTicks::from_ticks(100)),
            SampleFreshness::Unknown
        );

        let mut getter_snapshot =
            TimedSnapshot::without_timestamp(Speed::from_meters_per_second(1.0));
        assert_eq!(
            getter_snapshot.refresh_from_getter(Speed::from_meters_per_second(1.2), read_time),
            SampleUpdate::Updated
        );
        assert_eq!(getter_snapshot.time(), SampleTime::ReadCompleted(read_time));
        assert_eq!(getter_snapshot.time().known_acquisition(), None);
        assert_eq!(getter_snapshot.time().known_age(read_time), None);
    }

    #[test]
    fn unequal_sensor_rates_preserve_distinct_provenance_for_imu_and_slow_sources() {
        let imu = ImuReadSample::from_parts(
            ImuAcceleration::from_axes(
                ImuAccelerationX::new(AccelerationG::from_g(0.0)),
                ImuAccelerationY::new(AccelerationG::from_g(0.0)),
                ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
            ),
            ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(0.0)),
                ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(5.0)),
                ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(0.0)),
            ),
            ImuMagneticField::from_axes(
                ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(0.0)),
                ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(0.0)),
                ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(0.0)),
            ),
            VescSeconds::from_seconds(0.002),
        );

        let slow_acquired = TimestampTicks::from_ticks(100);
        let fast_read = TimestampTicks::from_ticks(1_120);
        let imu_snapshot = imu.timed_at_read(fast_read);
        let slow_snapshot =
            TimedSnapshot::from_source(Speed::from_meters_per_second(4.0), slow_acquired);

        let eval_at = TimestampTicks::from_ticks(1_130);
        assert_eq!(
            imu_snapshot.freshness(eval_at, SystemTicks::from_ticks(30)),
            SampleFreshness::FreshReadOnly {
                elapsed: SystemTicks::from_ticks(10),
            }
        );
        assert_eq!(
            slow_snapshot.freshness(eval_at, SystemTicks::from_ticks(200)),
            SampleFreshness::Stale {
                age: SystemTicks::from_ticks(1_030),
            }
        );
    }
}
