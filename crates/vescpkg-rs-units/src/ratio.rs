//! Unitless ratio and percent newtypes.

use crate::bounded_unit;

bounded_unit!(
    Ratio,
    from_ratio,
    from_ratio_const,
    as_ratio,
    0.0,
    1.0,
    "normalized ratio"
);

impl Ratio {
    /// Empty ratio.
    pub const ZERO: Self = Self(Self::MIN);

    /// Full ratio.
    pub const FULL: Self = Self(Self::MAX);

    /// Return the remaining fraction to one.
    #[must_use]
    pub const fn complement(self) -> Self {
        Self(1.0 - self.0)
    }

    /// Return the smaller ratio.
    #[must_use]
    pub fn min(self, rhs: Self) -> Self {
        Self(self.0.min(rhs.0))
    }

    /// Return the larger ratio.
    #[must_use]
    pub fn max(self, rhs: Self) -> Self {
        Self(self.0.max(rhs.0))
    }

    /// Linearly interpolate toward another ratio and clamp the result.
    #[must_use]
    pub fn lerp(self, target: Self, progress: f32) -> Self {
        Self::clamped_runtime(self.0 + (target.0 - self.0) * progress)
    }

    /// Add another ratio and clamp the result into `0.0..=1.0`.
    #[must_use]
    pub const fn saturating_add(self, rhs: Self) -> Self {
        Self::clamped(self.0 + rhs.0)
    }

    /// Subtract another ratio and clamp the result into `0.0..=1.0`.
    #[must_use]
    pub const fn saturating_sub(self, rhs: Self) -> Self {
        Self::clamped(self.0 - rhs.0)
    }

    /// Scale this ratio by a scalar factor and clamp into `0.0..=1.0`.
    #[must_use]
    pub const fn scaled_by(self, factor: f32) -> Self {
        Self::clamped(self.0 * factor)
    }

    /// Move toward `target` by at most the bounded ratio `step`.
    #[must_use]
    pub fn slew_toward(self, target: impl Into<Self>, step: Self) -> Self {
        self.slew_toward_inner(target.into(), step)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn slew_toward_inner(self, target: Self, step: Self) -> Self {
        let difference = (target.0 - self.0).abs();
        if difference < step.0 {
            target
        } else if target.0 > self.0 {
            Self(self.0 + step.0)
        } else {
            Self(self.0 - step.0)
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn clamped_runtime(value: f32) -> Self {
        Self::clamped(value)
    }

    /// Return whether this ratio is zero.
    #[must_use]
    pub const fn is_zero(self) -> bool {
        self.0 <= Self::MIN
    }

    /// Return whether this ratio is one.
    #[must_use]
    pub const fn is_full(self) -> bool {
        self.0 >= Self::MAX
    }
}

impl From<bool> for Ratio {
    fn from(value: bool) -> Self {
        if value { Self::FULL } else { Self::ZERO }
    }
}

impl core::ops::Mul for Ratio {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self::Output {
        Self(self.0 * rhs.0)
    }
}

impl core::ops::MulAssign for Ratio {
    fn mul_assign(&mut self, rhs: Self) {
        self.0 *= rhs.0;
    }
}

bounded_unit!(
    SignedRatio,
    from_ratio,
    from_ratio_const,
    as_ratio,
    -1.0,
    1.0,
    "signed normalized ratio"
);

impl SignedRatio {
    /// Zero signed ratio.
    pub const ZERO: Self = Self(0.0);

    /// Return the non-negative magnitude as an unsigned [`Ratio`].
    #[must_use]
    pub const fn abs(self) -> Ratio {
        Ratio(self.0.abs())
    }

    /// Return whether this signed ratio is exactly zero.
    #[must_use]
    pub const fn is_zero(self) -> bool {
        self.0 == 0.0
    }

    /// Return whether this signed ratio is strictly negative.
    #[must_use]
    pub const fn is_negative(self) -> bool {
        self.0 < 0.0
    }

    /// Return whether this signed ratio is strictly positive.
    #[must_use]
    pub const fn is_positive(self) -> bool {
        self.0 > 0.0
    }

    /// Linearly interpolate toward another signed ratio and clamp into `-1.0..=1.0`.
    #[must_use]
    pub fn lerp(self, target: Self, progress: f32) -> Self {
        Self::clamped(self.0 + (target.0 - self.0) * progress)
    }
}

impl core::ops::Mul for SignedRatio {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self::Output {
        Self(self.0 * rhs.0)
    }
}

impl core::ops::Mul<Ratio> for SignedRatio {
    type Output = Self;

    fn mul(self, rhs: Ratio) -> Self::Output {
        Self(self.0 * rhs.0)
    }
}

impl core::ops::Mul<SignedRatio> for Ratio {
    type Output = SignedRatio;

    fn mul(self, rhs: SignedRatio) -> Self::Output {
        SignedRatio(self.0 * rhs.0)
    }
}

impl core::ops::Neg for SignedRatio {
    type Output = Self;

    fn neg(self) -> Self::Output {
        Self(-self.0)
    }
}

impl From<Ratio> for SignedRatio {
    fn from(ratio: Ratio) -> Self {
        Self(ratio.0)
    }
}

impl TryFrom<SignedRatio> for Ratio {
    type Error = crate::BoundedUnitError;

    fn try_from(ratio: SignedRatio) -> Result<Self, Self::Error> {
        Self::from_ratio(ratio.0)
    }
}

bounded_unit!(
    Percent,
    from_percent,
    from_percent_const,
    as_percent,
    0.0,
    100.0,
    "percent"
);

impl From<Ratio> for Percent {
    fn from(ratio: Ratio) -> Self {
        Self::clamped(ratio.0 * 100.0)
    }
}

impl From<Percent> for Ratio {
    fn from(percent: Percent) -> Self {
        Self::clamped(percent.0 / 100.0)
    }
}
