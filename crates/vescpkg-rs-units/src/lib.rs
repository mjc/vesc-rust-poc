//! Reusable `no_std` measurement newtypes for VESC-related Rust code.
//!
//! This crate owns physical units only. VESC-specific meanings such as motor
//! current versus battery current belong in `vescpkg-rs-types`; raw firmware ABI
//! values belong in `vescpkg-rs-sys`; raw protocol byte conversion belongs in
//! `vesc-protocol`.
//!
//! This is an unofficial Rust crate for VESC package experiments; it is not an
//! official VESC project or endorsed package API.
//!
//! The default build has no `std` and no `alloc`; third-party unit facades are
//! intentionally out of scope for this core embedded layer.
//
// Unit conversions in this crate are deliberately checked against exact
// expected results. A tolerance would let an accidentally changed conversion
// constant pass, so the test build keeps exact floating-point comparisons.
//!
//! # Unit Boundary
//!
//! Use these local newtypes as the normal public API for physical measurements:
//!
//! ```
//! use vescpkg_rs_units::prelude::*;
//!
//! let pack_voltage = Voltage::from_volts(50.4);
//! let speed = Speed::from_kilometers_per_hour(36.0);
//! let stored = Energy::from_watt_hours(2.0);
//! let ratio = Ratio::from_ratio(0.25).expect("in range");
//!
//! assert_eq!(pack_voltage.as_volts(), 50.4);
//! assert_eq!(speed.as_meters_per_second(), 10.0);
//! assert_eq!(stored.as_watt_hours(), 2.0);
//! assert_eq!(ratio.as_ratio(), 0.25);
//! ```
//!
//! Raw primitive values are explicit boundary conversions, not the default way
//! to pass measurements around:
//!
//! ```
//! use vescpkg_rs_units::Voltage;
//!
//! let voltage = Voltage::from_volts(57.0);
//! let abi_value: f32 = voltage.as_volts();
//!
//! assert_eq!(abi_value, 57.0);
//! ```
//!
//! Implicit primitive erasure is intentionally not available:
//!
//! ```compile_fail
//! use vescpkg_rs_units::Voltage;
//!
//! let _: f32 = Voltage::from_volts(57.0).into();
//! ```
//!
//! ```compile_fail
//! use vescpkg_rs_units::Ratio;
//!
//! let ratio = Ratio::from_ratio(0.75).expect("valid");
//! let _: f32 = ratio.into();
//! ```
//!
//! VESC-specific meanings belong in a separate domain layer. For example,
//! motor current and battery current should be distinct domain types even though
//! both can contain [`Current`].

#![cfg_attr(not(feature = "std"), no_std)]
#![deny(warnings, clippy::pedantic)]
#![forbid(unused_extern_crates)]
#![deny(unsafe_code)]
// Embedded package code has no unwinder or operator console. Reject explicit
// crash paths in production while still allowing ordinary assertions in tests.
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

#[cfg(all(test, not(feature = "std")))]
extern crate std;

mod macros;
pub(crate) use macros::{
    bounded_unit, scalar_int_unit, scalar_unit, scalar_unit_f64, scalar_unit_f64_ops,
};

pub mod battery;
pub mod electrical;
pub mod gnss;
pub mod mechanics;
pub mod motion;
pub mod ratio;
pub mod temperature;
pub mod time;

pub use battery::{Charge, DistancePerEnergy, Energy, EnergyPerDistance};
pub use electrical::{
    Current, DeciampCurrent, FluxLinkage, Inductance, MagneticFluxDensity, Power, Resistance,
    Voltage,
};
pub use gnss::{GnssCoordinateError, Height, Latitude, Longitude};
pub use motion::{
    Acceleration, AccelerationG, Angle, AngularVelocity, Distance, PropulsionGain,
    PropulsionGainError, Rpm, RpmPerSecond, STANDARD_GRAVITY_MPS2, Speed, TachometerSteps, Torque,
};
pub use ratio::{Percent, Ratio, SignedRatio};
pub use temperature::Temperature;
pub use time::{
    Frequency, SYSTEM_TICK_RATE_HZ, SampleRate, SystemInstant, TickDuration, VescSeconds,
};
/// Common package-author imports for typed unit calculations.
pub mod prelude {
    pub use crate::{
        Acceleration, AccelerationG, Angle, AngularVelocity, BoundedUnitError, Charge, Current,
        DeciampCurrent, Distance, DistancePerEnergy, Energy, EnergyPerDistance, Finite,
        FiniteScalarValue, FluxLinkage, Frequency, Height, Inductance, Latitude, Longitude,
        MagneticFluxDensity, NonFiniteValueError, Percent, Power, PropulsionGain,
        PropulsionGainError, Ratio, Resistance, Rpm, RpmPerSecond, STANDARD_GRAVITY_MPS2,
        SYSTEM_TICK_RATE_HZ, SampleRate, SignedRatio, Speed, SystemInstant, TachometerSteps,
        Temperature, TickDuration, Torque, VescSeconds, Voltage,
    };
}

#[cfg(test)]
mod tests;

/// Error returned when a bounded unit rejects an out-of-range value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoundedUnitError {
    value: f32,
    min: f32,
    max: f32,
}

/// Error returned when a scalar measurement contains a non-finite value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NonFiniteValueError;

impl core::fmt::Display for NonFiniteValueError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("value must be finite")
    }
}

impl core::error::Error for NonFiniteValueError {}

/// A value known to be finite.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct Finite<T>(T);

impl<T: FiniteScalarValue> Finite<T> {
    /// Construct a finite-value witness.
    ///
    /// # Errors
    ///
    /// Returns [`NonFiniteValueError`] when `value` is `NaN` or infinite.
    pub fn try_new(value: T) -> Result<Self, NonFiniteValueError> {
        if value.is_finite_value() {
            Ok(Self(value))
        } else {
            Err(NonFiniteValueError)
        }
    }

    /// Return the wrapped finite value.
    #[must_use]
    pub const fn get(self) -> T {
        self.0
    }
}

/// A scalar unit whose primitive representation can be checked for finiteness.
pub trait FiniteScalarValue: Copy {
    /// Return whether this value is finite.
    fn is_finite_value(self) -> bool;
}

impl BoundedUnitError {
    /// Create a bounded-unit error.
    #[must_use]
    pub const fn new(value: f32, min: f32, max: f32) -> Self {
        Self { value, min, max }
    }

    /// Return the rejected value.
    #[must_use]
    pub const fn value(self) -> f32 {
        self.value
    }

    /// Return the inclusive lower bound.
    #[must_use]
    pub const fn min(self) -> f32 {
        self.min
    }

    /// Return the inclusive upper bound.
    #[must_use]
    pub const fn max(self) -> f32 {
        self.max
    }
}

impl core::fmt::Display for BoundedUnitError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        #[cfg(any(test, feature = "fmt"))]
        {
            write!(f, "{} is outside {}..={}", self.value, self.min, self.max)
        }
        #[cfg(not(any(test, feature = "fmt")))]
        {
            f.write_str("value is outside unit bounds")
        }
    }
}

impl core::error::Error for BoundedUnitError {}
