//! Owned GNSS snapshots copied from the optional firmware record.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use crate::{GnssHdop, Height, Latitude, Longitude, Speed, TimestampTicks};

/// Failure returned by the GNSS capability.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum GnssError {
    /// The firmware does not expose a GNSS record slot or current record.
    Unavailable,
}

impl_error!(GnssError {
    Unavailable => "GNSS data is unavailable",
});

/// Owned copy of one firmware GNSS record.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct GnssSnapshot {
    latitude: Latitude,
    longitude: Longitude,
    altitude: Height,
    speed: Speed,
    hdop: GnssHdop,
    last_update: TimestampTicks,
    milliseconds_today: i32,
    year: i8,
    month: i8,
    day: i8,
}

impl GnssSnapshot {
    pub(crate) fn from_raw(data: vescpkg_rs_sys::raw::GnssData) -> Self {
        Self {
            latitude: Latitude::from_degrees(data.lat),
            longitude: Longitude::from_degrees(data.lon),
            altitude: Height::from_meters(data.height),
            speed: Speed::from_meters_per_second(data.speed),
            hdop: GnssHdop::from_unitless(data.hdop),
            last_update: TimestampTicks::from_ticks(data.last_update),
            milliseconds_today: data.ms_today,
            year: data.yy,
            month: data.mo,
            day: data.dd,
        }
    }

    /// Return typed latitude.
    #[must_use]
    pub const fn latitude(self) -> Latitude {
        self.latitude
    }
    /// Return typed longitude.
    #[must_use]
    pub const fn longitude(self) -> Longitude {
        self.longitude
    }
    /// Return typed altitude.
    #[must_use]
    pub const fn altitude(self) -> Height {
        self.altitude
    }
    /// Return typed ground speed.
    #[must_use]
    pub const fn speed(self) -> Speed {
        self.speed
    }
    /// Return horizontal dilution of precision.
    #[must_use]
    pub const fn hdop(self) -> GnssHdop {
        self.hdop
    }
    /// Return the firmware update timestamp.
    #[must_use]
    pub const fn last_update(self) -> TimestampTicks {
        self.last_update
    }
    /// Return source acquisition provenance anchored at [`Self::last_update`].
    #[must_use]
    pub const fn sample_time(self) -> crate::SampleTime {
        crate::SampleTime::from_source(self.last_update)
    }
    /// Return milliseconds since midnight in the firmware date record.
    #[must_use]
    pub const fn milliseconds_today(self) -> i32 {
        self.milliseconds_today
    }
    /// Return the firmware GNSS year field.
    #[must_use]
    pub const fn year(self) -> i8 {
        self.year
    }
    /// Return the firmware GNSS month field.
    #[must_use]
    pub const fn month(self) -> i8 {
        self.month
    }
    /// Return the firmware GNSS day field.
    #[must_use]
    pub const fn day(self) -> i8 {
        self.day
    }
}

/// Optional GNSS capability handle.
#[derive(Debug, Clone, Copy)]
pub struct Gnss {
    _private: (),
}

impl Gnss {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Copy the current firmware-owned GNSS record.
    pub fn snapshot(&self) -> Result<GnssSnapshot, GnssError> {
        // SAFETY: `mc_gnss` takes no pointers and copies the firmware GNSS record by value.
        unsafe { crate::ffi::mc_gnss() }
            .map(GnssSnapshot::from_raw)
            .ok_or(GnssError::Unavailable)
    }
}

impl crate::Firmware {
    /// Return the optional GNSS capability handle.
    #[must_use]
    pub fn gnss(&self) -> Gnss {
        Gnss::new()
    }
}

#[cfg(all(feature = "test-support", not(test)))]
impl crate::test_support::FirmwareTest {
    /// Return the optional GNSS capability handle.
    #[must_use]
    pub fn gnss(&self) -> Gnss {
        Gnss::new()
    }
}
