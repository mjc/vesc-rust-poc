macro_rules! scalar_unit {
    ($name:ident, $from:ident, $as:ident, $unit:literal) => {
        #[doc = concat!("Generic measurement value stored in ", $unit, ".")]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(f32);

        impl $name {
            /// Zero value for this unit.
            pub const ZERO: Self = Self(0.0);

            #[doc = concat!("Create a value from ", $unit, ".")]
            #[must_use]
            pub const fn $from(value: f32) -> Self {
                Self(value)
            }

            #[doc = concat!("Return this value in ", $unit, ".")]
            #[must_use]
            pub const fn $as(self) -> f32 {
                self.0
            }

            /// Scale this value without converting it to its primitive representation.
            #[must_use]
            #[inline(always)]
            pub const fn scaled_by(self, factor: f32) -> Self {
                Self(self.0 * factor)
            }

            /// Return the absolute magnitude in the same unit.
            #[must_use]
            pub const fn abs(self) -> Self {
                Self(self.0.abs())
            }

            /// Return -1.0 for negative values and 1.0 otherwise, matching VESC `SIGN`.
            #[must_use]
            pub const fn signum(self) -> f32 {
                if self.0 < 0.0 { -1.0 } else { 1.0 }
            }

            /// Return true when this value is greater than zero.
            #[must_use]
            pub const fn is_positive(self) -> bool {
                self.0 > 0.0
            }

            /// Return true when this value is less than zero.
            #[must_use]
            pub const fn is_negative(self) -> bool {
                self.0 < 0.0
            }

            /// Return true when this value is exactly zero.
            #[must_use]
            pub const fn is_zero(self) -> bool {
                self.0 == 0.0
            }

            /// Return true when this value is greater than another same-unit value.
            #[must_use]
            #[inline(always)]
            pub const fn is_greater_than(self, other: Self) -> bool {
                self.0 > other.0
            }

            /// Return true when this value and `other` lie on the same side of zero (`SIGN`).
            #[must_use]
            pub const fn has_same_sign(self, other: Self) -> bool {
                self.is_negative() == other.is_negative()
            }

            /// Linearly interpolate toward `target` by `alpha`.
            #[must_use]
            pub fn lerp(self, target: Self, alpha: f32) -> Self {
                Self(self.0 + (target.0 - self.0) * alpha)
            }

            /// Return true when this value is finite.
            #[must_use]
            pub const fn is_finite(self) -> bool {
                self.0.is_finite()
            }

            /// Return a finite-value witness for this measurement.
            ///
            /// # Errors
            ///
            /// Returns [`crate::NonFiniteValueError`] when this value is `NaN` or infinite.
            pub fn checked_finite(self) -> Result<crate::Finite<Self>, crate::NonFiniteValueError> {
                crate::Finite::try_new(self)
            }

            /// Return the smaller same-unit value.
            #[must_use]
            pub fn min(self, rhs: Self) -> Self {
                Self(self.0.min(rhs.0))
            }

            /// Return the larger same-unit value.
            #[must_use]
            pub fn max(self, rhs: Self) -> Self {
                Self(self.0.max(rhs.0))
            }

            /// Clamp this value into the inclusive range `min..=max` without panicking.
            #[must_use]
            pub const fn clamp(self, min: Self, max: Self) -> Self {
                if self.0.is_nan() || min.0.is_nan() || max.0.is_nan() {
                    return Self(f32::NAN);
                }
                let (lo, hi) = if min.0 <= max.0 {
                    (min, max)
                } else {
                    (max, min)
                };
                if self.0 < lo.0 {
                    lo
                } else if self.0 > hi.0 {
                    hi
                } else {
                    self
                }
            }
        }

        impl crate::FiniteScalarValue for $name {
            fn is_finite_value(self) -> bool {
                self.is_finite()
            }
        }

        impl core::ops::Add for $name {
            type Output = Self;

            fn add(self, rhs: Self) -> Self::Output {
                Self(self.0 + rhs.0)
            }
        }

        impl core::ops::AddAssign for $name {
            fn add_assign(&mut self, rhs: Self) {
                self.0 += rhs.0;
            }
        }

        impl core::ops::Sub for $name {
            type Output = Self;

            fn sub(self, rhs: Self) -> Self::Output {
                Self(self.0 - rhs.0)
            }
        }

        impl core::ops::SubAssign for $name {
            fn sub_assign(&mut self, rhs: Self) {
                self.0 -= rhs.0;
            }
        }

        impl core::ops::Mul<f32> for $name {
            type Output = Self;

            fn mul(self, rhs: f32) -> Self::Output {
                self.scaled_by(rhs)
            }
        }

        impl core::ops::MulAssign<f32> for $name {
            fn mul_assign(&mut self, rhs: f32) {
                self.0 *= rhs;
            }
        }

        impl core::ops::Mul<crate::Ratio> for $name {
            type Output = Self;

            fn mul(self, rhs: crate::Ratio) -> Self::Output {
                self.scaled_by(rhs.as_ratio())
            }
        }

        impl core::ops::Mul<$name> for crate::Ratio {
            type Output = $name;

            fn mul(self, rhs: $name) -> Self::Output {
                rhs.scaled_by(self.as_ratio())
            }
        }

        impl core::ops::Mul<crate::SignedRatio> for $name {
            type Output = Self;

            fn mul(self, rhs: crate::SignedRatio) -> Self::Output {
                self.scaled_by(rhs.as_ratio())
            }
        }

        impl core::ops::Mul<$name> for crate::SignedRatio {
            type Output = $name;

            fn mul(self, rhs: $name) -> Self::Output {
                rhs.scaled_by(self.as_ratio())
            }
        }

        impl core::ops::Div<f32> for $name {
            type Output = Self;

            fn div(self, rhs: f32) -> Self::Output {
                Self(self.0 / rhs)
            }
        }

        impl core::ops::DivAssign<f32> for $name {
            fn div_assign(&mut self, rhs: f32) {
                self.0 /= rhs;
            }
        }

        impl core::ops::Div for $name {
            type Output = f32;

            fn div(self, rhs: Self) -> Self::Output {
                self.0 / rhs.0
            }
        }

        impl core::ops::Neg for $name {
            type Output = Self;

            fn neg(self) -> Self::Output {
                Self(-self.0)
            }
        }
    };
}

macro_rules! scalar_unit_f64 {
    ($name:ident, $from:ident, $as:ident, $unit:literal) => {
        #[doc = concat!("Generic measurement value stored in ", $unit, ".")]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(f64);

        impl $name {
            #[doc = concat!("Create a value from ", $unit, ".")]
            #[must_use]
            pub const fn $from(value: f64) -> Self {
                Self(value)
            }

            #[doc = concat!("Return this value in ", $unit, ".")]
            #[must_use]
            pub const fn $as(self) -> f64 {
                self.0
            }

            /// Return true when this value is finite.
            #[must_use]
            pub const fn is_finite(self) -> bool {
                self.0.is_finite()
            }

            /// Return a finite-value witness for this measurement.
            ///
            /// # Errors
            ///
            /// Returns [`crate::NonFiniteValueError`] when this value is `NaN` or infinite.
            pub fn checked_finite(self) -> Result<crate::Finite<Self>, crate::NonFiniteValueError> {
                crate::Finite::try_new(self)
            }
        }

        impl crate::FiniteScalarValue for $name {
            fn is_finite_value(self) -> bool {
                self.is_finite()
            }
        }
    };
}

macro_rules! scalar_unit_f64_ops {
    ($name:ident, $from:ident, $as:ident, $unit:literal) => {
        #[doc = concat!("High-precision measurement value stored in ", $unit, ".")]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(f64);

        impl $name {
            /// Zero value for this unit.
            pub const ZERO: Self = Self(0.0);

            #[doc = concat!("Create a value from ", $unit, ".")]
            #[must_use]
            pub const fn $from(value: f64) -> Self {
                Self(value)
            }

            #[doc = concat!("Return this value in ", $unit, ".")]
            #[must_use]
            pub const fn $as(self) -> f64 {
                self.0
            }

            /// Scale this value without converting it to its primitive representation.
            #[must_use]
            #[inline(always)]
            pub const fn scaled_by(self, factor: f64) -> Self {
                Self(self.0 * factor)
            }

            /// Return the absolute magnitude in the same unit.
            #[must_use]
            pub const fn abs(self) -> Self {
                Self(self.0.abs())
            }

            /// Return -1.0 for negative values and 1.0 otherwise, matching VESC `SIGN`.
            #[must_use]
            pub const fn signum(self) -> f64 {
                if self.0 < 0.0 { -1.0 } else { 1.0 }
            }

            /// Return true when this value is greater than zero.
            #[must_use]
            pub const fn is_positive(self) -> bool {
                self.0 > 0.0
            }

            /// Return true when this value is less than zero.
            #[must_use]
            pub const fn is_negative(self) -> bool {
                self.0 < 0.0
            }

            /// Return true when this value is exactly zero.
            #[must_use]
            pub const fn is_zero(self) -> bool {
                self.0 == 0.0
            }

            /// Return true when this value is finite.
            #[must_use]
            pub const fn is_finite(self) -> bool {
                self.0.is_finite()
            }

            /// Return a finite-value witness for this measurement.
            ///
            /// # Errors
            ///
            /// Returns [`crate::NonFiniteValueError`] when this value is `NaN` or infinite.
            pub fn checked_finite(self) -> Result<crate::Finite<Self>, crate::NonFiniteValueError> {
                crate::Finite::try_new(self)
            }

            /// Return the smaller same-unit value.
            #[must_use]
            pub fn min(self, rhs: Self) -> Self {
                Self(self.0.min(rhs.0))
            }

            /// Return the larger same-unit value.
            #[must_use]
            pub fn max(self, rhs: Self) -> Self {
                Self(self.0.max(rhs.0))
            }

            /// Clamp this value into the inclusive range `min..=max` without panicking.
            #[must_use]
            pub const fn clamp(self, min: Self, max: Self) -> Self {
                if self.0.is_nan() || min.0.is_nan() || max.0.is_nan() {
                    return Self(f64::NAN);
                }
                let (lo, hi) = if min.0 <= max.0 {
                    (min, max)
                } else {
                    (max, min)
                };
                if self.0 < lo.0 {
                    lo
                } else if self.0 > hi.0 {
                    hi
                } else {
                    self
                }
            }
        }

        impl core::ops::Add for $name {
            type Output = Self;

            fn add(self, rhs: Self) -> Self::Output {
                Self(self.0 + rhs.0)
            }
        }

        impl core::ops::AddAssign for $name {
            fn add_assign(&mut self, rhs: Self) {
                self.0 += rhs.0;
            }
        }

        impl core::ops::Sub for $name {
            type Output = Self;

            fn sub(self, rhs: Self) -> Self::Output {
                Self(self.0 - rhs.0)
            }
        }

        impl core::ops::SubAssign for $name {
            fn sub_assign(&mut self, rhs: Self) {
                self.0 -= rhs.0;
            }
        }

        impl core::ops::Mul<f64> for $name {
            type Output = Self;

            fn mul(self, rhs: f64) -> Self::Output {
                self.scaled_by(rhs)
            }
        }

        impl core::ops::Mul<$name> for f64 {
            type Output = $name;

            fn mul(self, rhs: $name) -> Self::Output {
                rhs.scaled_by(self)
            }
        }

        impl core::ops::MulAssign<f64> for $name {
            fn mul_assign(&mut self, rhs: f64) {
                self.0 *= rhs;
            }
        }

        impl core::ops::Div<f64> for $name {
            type Output = Self;

            fn div(self, rhs: f64) -> Self::Output {
                Self(self.0 / rhs)
            }
        }

        impl core::ops::DivAssign<f64> for $name {
            fn div_assign(&mut self, rhs: f64) {
                self.0 /= rhs;
            }
        }

        impl core::ops::Div for $name {
            type Output = f64;

            fn div(self, rhs: Self) -> Self::Output {
                self.0 / rhs.0
            }
        }

        impl core::ops::Neg for $name {
            type Output = Self;

            fn neg(self) -> Self::Output {
                Self(-self.0)
            }
        }

        impl crate::FiniteScalarValue for $name {
            fn is_finite_value(self) -> bool {
                self.is_finite()
            }
        }
    };
}

macro_rules! scalar_int_unit {
    ($name:ident, $from:ident, $as:ident, $storage:ty, $unit:literal) => {
        #[doc = concat!("Generic measurement value stored in ", $unit, ".")]
        #[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        #[repr(transparent)]
        pub struct $name($storage);

        impl $name {
            #[doc = concat!("Create a value from ", $unit, ".")]
            #[must_use]
            pub const fn $from(value: $storage) -> Self {
                Self(value)
            }

            #[doc = concat!("Return this value in ", $unit, ".")]
            #[must_use]
            pub const fn $as(self) -> $storage {
                self.0
            }
        }
    };
}

macro_rules! bounded_unit {
    ($name:ident, $from:ident, $from_const:ident, $as:ident, $min:expr, $max:expr, $unit:literal) => {
        #[doc = concat!("Bounded generic measurement value stored in ", $unit, ".")]
        #[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(f32);

        impl Default for $name {
            fn default() -> Self {
                const {
                    assert!(
                        $min <= 0.0 && 0.0 <= $max,
                        "bounded_unit! Default requires 0.0 to lie within bounds",
                    );
                }
                Self(0.0)
            }
        }

        impl $name {
            /// Inclusive lower bound for this unit.
            pub const MIN: f32 = $min;

            /// Inclusive upper bound for this unit.
            pub const MAX: f32 = $max;

            #[doc = concat!("Create a checked value from ", $unit, ".")]
            ///
            /// # Errors
            ///
            /// Returns an error when `value` is outside the inclusive bounds.
            pub const fn $from(value: f32) -> Result<Self, crate::BoundedUnitError> {
                if value >= Self::MIN && value <= Self::MAX {
                    Ok(Self(value))
                } else {
                    Err(crate::BoundedUnitError::new(value, Self::MIN, Self::MAX))
                }
            }

            #[doc = concat!("Create a known-good package constant from ", $unit, ".")]
            ///
            /// This is for embedded configuration constants. Invalid values are
            /// clamped so an accidentally runtime-supplied value cannot panic an
            /// embedded package. Use the checked constructor when the caller needs
            /// to distinguish invalid input.
            #[must_use]
            pub const fn $from_const(value: f32) -> Self {
                Self::clamped(value)
            }

            #[doc = concat!("Clamp a primitive value into the valid ", $unit, " range.")]
            #[must_use]
            pub const fn clamped(value: f32) -> Self {
                if value.is_nan() || value < Self::MIN {
                    Self(Self::MIN)
                } else if value > Self::MAX {
                    Self(Self::MAX)
                } else {
                    Self(value)
                }
            }

            /// Return true when this value is finite.
            #[must_use]
            pub const fn is_finite(self) -> bool {
                self.0.is_finite()
            }

            /// Return a finite-value witness for this measurement.
            ///
            /// # Errors
            ///
            /// Returns [`crate::NonFiniteValueError`] when this value is `NaN` or infinite.
            pub fn checked_finite(self) -> Result<crate::Finite<Self>, crate::NonFiniteValueError> {
                crate::Finite::try_new(self)
            }

            /// Clamp this bounded value into the inclusive range `min..=max` without panicking.
            #[must_use]
            pub const fn clamp(self, min: Self, max: Self) -> Self {
                let (lo, hi) = if min.0 <= max.0 {
                    (min, max)
                } else {
                    (max, min)
                };
                if self.0 < lo.0 {
                    lo
                } else if self.0 > hi.0 {
                    hi
                } else {
                    self
                }
            }

            #[doc = concat!("Return this value in ", $unit, ".")]
            #[must_use]
            pub const fn $as(self) -> f32 {
                self.0
            }
        }

        impl crate::FiniteScalarValue for $name {
            fn is_finite_value(self) -> bool {
                self.0.is_finite()
            }
        }

        impl TryFrom<f32> for $name {
            type Error = crate::BoundedUnitError;

            fn try_from(value: f32) -> Result<Self, Self::Error> {
                Self::$from(value)
            }
        }
    };
}

pub(crate) use bounded_unit;
pub(crate) use scalar_int_unit;
pub(crate) use scalar_unit;
pub(crate) use scalar_unit_f64;
pub(crate) use scalar_unit_f64_ops;
