//! High-precision `f64`-backed SI mechanical units for host physics simulation.
//!
//! These types mirror the embedded `f32` unit newtypes where applicable while
//! keeping full IEEE-754 double precision and SI-radian storage for `keel-sim`.
//! They are intentionally not re-exported at the crate root or in [`crate::prelude`]
//! so embedded `f32` unit names are never shadowed.

use core::ops::{Div, Mul};

use crate::scalar_unit_f64_ops;

const RADIANS_PER_DEGREE: f64 = core::f64::consts::PI / 180.0;
const DEGREES_PER_RADIAN: f64 = 180.0 / core::f64::consts::PI;
const MILLISECONDS_PER_SECOND: f64 = 1000.0;

scalar_unit_f64_ops!(Mass, from_kilograms, as_kilograms, "kilograms");
scalar_unit_f64_ops!(Distance, from_meters, as_meters, "meters");
scalar_unit_f64_ops!(
    Speed,
    from_meters_per_second,
    as_meters_per_second,
    "meters per second"
);
scalar_unit_f64_ops!(
    Acceleration,
    from_meters_per_second_squared,
    as_meters_per_second_squared,
    "meters per second squared"
);
scalar_unit_f64_ops!(Angle, from_radians, as_radians, "radians");
scalar_unit_f64_ops!(
    AngularVelocity,
    from_radians_per_second,
    as_radians_per_second,
    "radians per second"
);
scalar_unit_f64_ops!(
    AngularAcceleration,
    from_radians_per_second_squared,
    as_radians_per_second_squared,
    "radians per second squared"
);
scalar_unit_f64_ops!(Curvature, from_per_meter, as_per_meter, "inverse meters");
scalar_unit_f64_ops!(Force, from_newtons, as_newtons, "newtons");
scalar_unit_f64_ops!(
    Torque,
    from_newton_meters,
    as_newton_meters,
    "newton-meters"
);
scalar_unit_f64_ops!(
    MomentOfInertia,
    from_kilogram_meters_squared,
    as_kilogram_meters_squared,
    "kilogram square meters"
);
scalar_unit_f64_ops!(
    RotationalStiffness,
    from_newton_meters_per_radian,
    as_newton_meters_per_radian,
    "newton-meters per radian"
);
scalar_unit_f64_ops!(
    RotationalDamping,
    from_newton_meter_seconds_per_radian,
    as_newton_meter_seconds_per_radian,
    "newton-meter seconds per radian"
);
scalar_unit_f64_ops!(Current, from_amps, as_amps, "amps");
scalar_unit_f64_ops!(Energy, from_joules, as_joules, "joules");
scalar_unit_f64_ops!(Power, from_watts, as_watts, "watts");
scalar_unit_f64_ops!(Seconds, from_seconds, as_seconds, "seconds");

impl Angle {
    /// Create an angle value from degrees.
    #[must_use]
    pub const fn from_degrees(value: f64) -> Self {
        Self::from_radians(value * RADIANS_PER_DEGREE)
    }

    /// Return this angle value in degrees.
    #[must_use]
    pub const fn as_degrees(self) -> f64 {
        self.as_radians() * DEGREES_PER_RADIAN
    }

    /// Compute the sine of this angle.
    #[cfg(feature = "std")]
    #[must_use]
    pub fn sin(self) -> f64 {
        self.as_radians().sin()
    }

    /// Compute the cosine of this angle.
    #[cfg(feature = "std")]
    #[must_use]
    pub fn cos(self) -> f64 {
        self.as_radians().cos()
    }

    /// Simultaneously compute the sine and cosine of this angle.
    #[cfg(feature = "std")]
    #[must_use]
    pub fn sin_cos(self) -> (f64, f64) {
        self.as_radians().sin_cos()
    }

    /// Compute the arcsine of `ratio` as an [`Angle`] in radians.
    #[cfg(feature = "std")]
    #[must_use]
    pub fn asin(ratio: f64) -> Self {
        Self::from_radians(ratio.asin())
    }
}

impl AngularVelocity {
    /// Create an angular velocity from degrees per second.
    #[must_use]
    pub const fn from_degrees_per_second(value: f64) -> Self {
        Self::from_radians_per_second(value * RADIANS_PER_DEGREE)
    }

    /// Return this angular velocity in degrees per second.
    #[must_use]
    pub const fn as_degrees_per_second(self) -> f64 {
        self.as_radians_per_second() * DEGREES_PER_RADIAN
    }
}

impl Seconds {
    /// Create a duration from milliseconds.
    #[must_use]
    pub const fn from_milliseconds(value: f64) -> Self {
        Self::from_seconds(value / MILLISECONDS_PER_SECOND)
    }

    /// Return this duration in milliseconds.
    #[must_use]
    pub const fn as_milliseconds(self) -> f64 {
        self.as_seconds() * MILLISECONDS_PER_SECOND
    }
}

macro_rules! impl_from_f32_unit {
    ($src:ty, $src_get:ident, $dst:ty, $dst_new:ident) => {
        impl From<$src> for $dst {
            fn from(value: $src) -> Self {
                Self::$dst_new(f64::from(value.$src_get()))
            }
        }
    };
}

impl_from_f32_unit!(crate::Distance, as_meters, Distance, from_meters);
impl_from_f32_unit!(
    crate::Speed,
    as_meters_per_second,
    Speed,
    from_meters_per_second
);
impl_from_f32_unit!(
    crate::Acceleration,
    as_meters_per_second_squared,
    Acceleration,
    from_meters_per_second_squared
);
impl_from_f32_unit!(crate::Angle, as_radians, Angle, from_radians);
impl_from_f32_unit!(
    crate::AngularVelocity,
    as_radians_per_second,
    AngularVelocity,
    from_radians_per_second
);
impl_from_f32_unit!(crate::Torque, as_newton_meters, Torque, from_newton_meters);
impl_from_f32_unit!(crate::Current, as_amps, Current, from_amps);
impl_from_f32_unit!(crate::Energy, as_joules, Energy, from_joules);
impl_from_f32_unit!(crate::Power, as_watts, Power, from_watts);
impl_from_f32_unit!(crate::VescSeconds, as_seconds, Seconds, from_seconds);

macro_rules! impl_mul {
    ($lhs:ty, $lhs_get:ident, $rhs:ty, $rhs_get:ident, $out:ty, $out_new:ident) => {
        impl Mul<$rhs> for $lhs {
            type Output = $out;

            fn mul(self, rhs: $rhs) -> Self::Output {
                <$out>::$out_new(self.$lhs_get() * rhs.$rhs_get())
            }
        }
    };
}

macro_rules! impl_mul_comm {
    ($a:ty, $a_get:ident, $b:ty, $b_get:ident, $out:ty, $out_new:ident) => {
        impl_mul!($a, $a_get, $b, $b_get, $out, $out_new);
        impl_mul!($b, $b_get, $a, $a_get, $out, $out_new);
    };
}

macro_rules! impl_div {
    ($lhs:ty, $lhs_get:ident, $rhs:ty, $rhs_get:ident, $out:ty, $out_new:ident) => {
        impl Div<$rhs> for $lhs {
            type Output = $out;

            fn div(self, rhs: $rhs) -> Self::Output {
                <$out>::$out_new(self.$lhs_get() / rhs.$rhs_get())
            }
        }
    };
}

impl_mul_comm!(
    Speed,
    as_meters_per_second,
    Seconds,
    as_seconds,
    Distance,
    from_meters
);
impl_div!(
    Distance,
    as_meters,
    Seconds,
    as_seconds,
    Speed,
    from_meters_per_second
);

impl_mul_comm!(
    Acceleration,
    as_meters_per_second_squared,
    Seconds,
    as_seconds,
    Speed,
    from_meters_per_second
);
impl_div!(
    Speed,
    as_meters_per_second,
    Seconds,
    as_seconds,
    Acceleration,
    from_meters_per_second_squared
);

impl_mul_comm!(
    AngularVelocity,
    as_radians_per_second,
    Seconds,
    as_seconds,
    Angle,
    from_radians
);
impl_div!(
    Angle,
    as_radians,
    Seconds,
    as_seconds,
    AngularVelocity,
    from_radians_per_second
);

impl_mul_comm!(
    AngularAcceleration,
    as_radians_per_second_squared,
    Seconds,
    as_seconds,
    AngularVelocity,
    from_radians_per_second
);
impl_div!(
    AngularVelocity,
    as_radians_per_second,
    Seconds,
    as_seconds,
    AngularAcceleration,
    from_radians_per_second_squared
);

impl_mul_comm!(
    Mass,
    as_kilograms,
    Acceleration,
    as_meters_per_second_squared,
    Force,
    from_newtons
);
impl_div!(
    Force,
    as_newtons,
    Mass,
    as_kilograms,
    Acceleration,
    from_meters_per_second_squared
);

impl_div!(
    Torque,
    as_newton_meters,
    Distance,
    as_meters,
    Force,
    from_newtons
);
impl_mul_comm!(
    Force,
    as_newtons,
    Distance,
    as_meters,
    Torque,
    from_newton_meters
);

impl_div!(
    Speed,
    as_meters_per_second,
    Distance,
    as_meters,
    AngularVelocity,
    from_radians_per_second
);
impl_mul_comm!(
    AngularVelocity,
    as_radians_per_second,
    Distance,
    as_meters,
    Speed,
    from_meters_per_second
);

impl_mul_comm!(
    RotationalStiffness,
    as_newton_meters_per_radian,
    Angle,
    as_radians,
    Torque,
    from_newton_meters
);

impl_mul_comm!(
    RotationalDamping,
    as_newton_meter_seconds_per_radian,
    AngularVelocity,
    as_radians_per_second,
    Torque,
    from_newton_meters
);

impl_div!(
    Torque,
    as_newton_meters,
    MomentOfInertia,
    as_kilogram_meters_squared,
    AngularAcceleration,
    from_radians_per_second_squared
);
impl_mul_comm!(
    MomentOfInertia,
    as_kilogram_meters_squared,
    AngularAcceleration,
    as_radians_per_second_squared,
    Torque,
    from_newton_meters
);

impl_mul_comm!(
    Force,
    as_newtons,
    Speed,
    as_meters_per_second,
    Power,
    from_watts
);

impl_mul_comm!(
    Torque,
    as_newton_meters,
    AngularVelocity,
    as_radians_per_second,
    Power,
    from_watts
);

impl_mul_comm!(Power, as_watts, Seconds, as_seconds, Energy, from_joules);
impl_div!(Energy, as_joules, Seconds, as_seconds, Power, from_watts);

impl Mul<Distance> for Curvature {
    type Output = f64;

    fn mul(self, rhs: Distance) -> Self::Output {
        self.as_per_meter() * rhs.as_meters()
    }
}

impl Mul<Curvature> for Distance {
    type Output = f64;

    fn mul(self, rhs: Curvature) -> Self::Output {
        self.as_meters() * rhs.as_per_meter()
    }
}

#[cfg(test)]
mod tests;
