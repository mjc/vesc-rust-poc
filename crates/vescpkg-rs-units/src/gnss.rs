//! GNSS-adjacent generic unit newtypes.

use crate::{scalar_unit, scalar_unit_f64};

/// Failure while validating a GNSS coordinate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GnssCoordinateError {
    /// Coordinate was NaN or infinite.
    NonFinite,
    /// Coordinate was outside its legal inclusive range.
    OutOfRange,
}

impl core::fmt::Display for GnssCoordinateError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::NonFinite => f.write_str("GNSS coordinate must be finite"),
            Self::OutOfRange => f.write_str("GNSS coordinate is outside its valid range"),
        }
    }
}

impl core::error::Error for GnssCoordinateError {}

scalar_unit_f64!(Latitude, from_degrees, as_degrees, "degrees latitude");
scalar_unit_f64!(Longitude, from_degrees, as_degrees, "degrees longitude");
scalar_unit!(Height, from_meters, as_meters, "meters height");

impl Latitude {
    /// Construct a finite latitude in the inclusive range `-90..=90` degrees.
    ///
    /// # Errors
    ///
    /// Returns [`GnssCoordinateError::NonFinite`] when `value` is `NaN` or infinite, or
    /// [`GnssCoordinateError::OutOfRange`] when `value` is outside `-90..=90` degrees.
    pub fn try_from_degrees(value: f64) -> Result<Self, GnssCoordinateError> {
        if !value.is_finite() {
            return Err(GnssCoordinateError::NonFinite);
        }
        if !(-90.0..=90.0).contains(&value) {
            return Err(GnssCoordinateError::OutOfRange);
        }
        Ok(Self::from_degrees(value))
    }
}

impl Longitude {
    /// Construct a finite longitude in the inclusive range `-180..=180` degrees.
    ///
    /// # Errors
    ///
    /// Returns [`GnssCoordinateError::NonFinite`] when `value` is `NaN` or infinite, or
    /// [`GnssCoordinateError::OutOfRange`] when `value` is outside `-180..=180` degrees.
    pub fn try_from_degrees(value: f64) -> Result<Self, GnssCoordinateError> {
        if !value.is_finite() {
            return Err(GnssCoordinateError::NonFinite);
        }
        if !(-180.0..=180.0).contains(&value) {
            return Err(GnssCoordinateError::OutOfRange);
        }
        Ok(Self::from_degrees(value))
    }
}
