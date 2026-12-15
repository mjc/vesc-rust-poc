//! Timing evidence for sampled inputs.

use crate::{SystemInstant, TickDuration};

/// What the producer knows about a measurement on the system clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SampleTime {
    /// The source supplied the acquisition time.
    Acquired(SystemInstant),
    /// A getter returned at this instant. The measurement may be older.
    ReadCompleted(SystemInstant),
    /// Neither time is available.
    #[default]
    Unavailable,
}

impl SampleTime {
    /// Age of the measurement itself, if known and within the forward half-cycle.
    #[must_use]
    pub const fn acquisition_age(self, now: SystemInstant) -> Option<TickDuration> {
        match self {
            Self::Acquired(at) => now.checked_duration_since(at),
            Self::ReadCompleted(_) | Self::Unavailable => None,
        }
    }

    /// Time since acquisition or getter completion, if the clock order is clear.
    #[must_use]
    pub const fn observed_elapsed(self, now: SystemInstant) -> Option<TickDuration> {
        match self {
            Self::Acquired(at) | Self::ReadCompleted(at) => now.checked_duration_since(at),
            Self::Unavailable => None,
        }
    }

    const fn supersedes(self, previous: Self) -> bool {
        use SampleTime::{Acquired, ReadCompleted, Unavailable};
        match (self, previous) {
            (Acquired(next), Acquired(last)) | (ReadCompleted(next), ReadCompleted(last)) => {
                next.is_after(last)
            }
            (Acquired(_), ReadCompleted(_) | Unavailable) | (ReadCompleted(_), Unavailable) => true,
            (ReadCompleted(_), Acquired(_)) | (Unavailable, _) => false,
        }
    }
}

/// A value and its sampling time, stored together without allocation.
///
/// ```
/// use vescpkg_rs::{SampleTime, Speed, SystemInstant, TickDuration, TimedSnapshot};
///
/// let at = SystemInstant::from_ticks(u32::MAX - 5);
/// let now = SystemInstant::from_ticks(14);
/// let mut speed = TimedSnapshot::new(Speed::from_meters_per_second(4.2), SampleTime::Acquired(at));
/// let budget = TickDuration::from_ticks(20);
/// assert!(speed.time().acquisition_age(now).is_some_and(|age| age <= budget));
///
/// let read = TimedSnapshot::new(Speed::ZERO, SampleTime::ReadCompleted(now));
/// assert_eq!(read.time().acquisition_age(now), None);
/// assert!(!speed.update(read));
/// assert_eq!(speed.time(), SampleTime::Acquired(at));
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimedSnapshot<T> {
    value: T,
    time: SampleTime,
}

impl<T> TimedSnapshot<T> {
    /// Pair a sample with the timing information available to its producer.
    #[must_use]
    pub const fn new(value: T, time: SampleTime) -> Self {
        Self { value, time }
    }

    /// Borrow the measurement.
    #[must_use]
    pub const fn value(&self) -> &T {
        &self.value
    }

    /// Return the sampling time and its origin.
    #[must_use]
    pub const fn time(&self) -> SampleTime {
        self.time
    }

    /// Replace the pair when the candidate has stronger or newer timing evidence.
    ///
    /// Acquisition takes precedence over read completion. Within one kind, only
    /// a strictly later instant within half a counter cycle wins. Reinitialize
    /// after a clock reset or longer interruption. Returns whether the pair changed.
    pub fn update(&mut self, candidate: Self) -> bool {
        if candidate.time.supersedes(self.time) {
            *self = candidate;
            true
        } else {
            false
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

    use SampleTime::{Acquired, ReadCompleted, Unavailable};

    #[test]
    fn age_budgets_are_caller_owned_and_preserve_wrap() {
        let at = SystemInstant::from_ticks(u32::MAX - 5);
        let now = SystemInstant::from_ticks(14);
        let source = Acquired(at);
        let read = ReadCompleted(at);
        let age = TickDuration::from_ticks(20);
        assert_eq!(source.acquisition_age(now), Some(age));
        assert_eq!(source.observed_elapsed(now), Some(age));
        assert_eq!(read.observed_elapsed(now), Some(age));
        assert_eq!(read.acquisition_age(now), None);
        assert_eq!(Unavailable.acquisition_age(now), None);
        assert_eq!(Unavailable.observed_elapsed(now), None);
        assert_eq!(Acquired(now).acquisition_age(at), None);
        assert_eq!(ReadCompleted(now).observed_elapsed(at), None);
        for (limit, fresh) in [(19, false), (20, true), (30, true)] {
            let budget = TickDuration::from_ticks(limit);
            assert_eq!(
                source
                    .acquisition_age(now)
                    .is_some_and(|elapsed| elapsed <= budget),
                fresh
            );
        }
    }

    #[test]
    fn delayed_source_cannot_replace_newer_value_across_wrap() {
        let previous = SystemInstant::from_ticks(u32::MAX);
        let now = SystemInstant::from_ticks(1);
        let mut sample = TimedSnapshot::new(1, Acquired(previous));
        assert!(sample.update(TimedSnapshot::new(2, Acquired(now))));
        for time in [
            Acquired(now),
            Acquired(previous),
            Acquired(SystemInstant::from_ticks(0x8000_0001)),
            ReadCompleted(SystemInstant::from_ticks(10)),
            Unavailable,
        ] {
            assert!(!sample.update(TimedSnapshot::new(3, time)));
            assert_eq!(*sample.value(), 2);
            assert_eq!(sample.time(), Acquired(now));
        }
    }

    #[test]
    fn rereading_does_not_hide_an_old_acquisition() {
        let earlier = SystemInstant::from_ticks(50);
        let now = SystemInstant::from_ticks(200);
        let mut sample = TimedSnapshot::new(0, Unavailable);
        assert!(sample.update(TimedSnapshot::new(1, ReadCompleted(earlier))));
        assert!(sample.update(TimedSnapshot::new(2, ReadCompleted(now))));
        assert!(!sample.update(TimedSnapshot::new(3, ReadCompleted(earlier))));
        assert!(sample.update(TimedSnapshot::new(4, Acquired(earlier))));
        assert!(!sample.update(TimedSnapshot::new(5, ReadCompleted(now))));
        assert_eq!(*sample.value(), 4);
        assert_eq!(
            sample.time().acquisition_age(now),
            Some(TickDuration::from_ticks(150))
        );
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

        let slow_acquired = SystemInstant::from_ticks(100);
        let fast_read = SystemInstant::from_ticks(1_120);
        let imu_snapshot = imu.timed_at_read(fast_read);
        let slow_snapshot =
            TimedSnapshot::new(Speed::from_meters_per_second(4.0), Acquired(slow_acquired));
        let eval_at = SystemInstant::from_ticks(1_130);
        assert_eq!(imu_snapshot.time().acquisition_age(eval_at), None);
        assert_eq!(
            imu_snapshot.time().observed_elapsed(eval_at),
            Some(TickDuration::from_ticks(10))
        );
        assert_eq!(
            slow_snapshot.time().acquisition_age(eval_at),
            Some(TickDuration::from_ticks(1_030))
        );
    }
}
