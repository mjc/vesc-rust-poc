//! Motion, distance, angle, torque, and count unit newtypes.

use core::ops::{Div, Mul};

use crate::electrical::Current;
use crate::time::{Frequency, SampleRate, TickDuration, VescSeconds};
use crate::{scalar_int_unit, scalar_unit};

/// Standard gravity in `m/s^2` used for `g <-> m/s^2` acceleration conversions.
pub const STANDARD_GRAVITY_MPS2: f32 = 9.806_65;

scalar_unit!(
    Rpm,
    from_revolutions_per_minute,
    as_revolutions_per_minute,
    "revolutions per minute"
);
scalar_unit!(
    RpmPerSecond,
    from_rpm_per_second,
    as_rpm_per_second,
    "revolutions per minute per second"
);
scalar_unit!(Distance, from_meters, as_meters, "meters");
scalar_unit!(
    Speed,
    from_meters_per_second,
    as_meters_per_second,
    "meters per second"
);
scalar_unit!(Angle, from_degrees, as_degrees, "degrees");
scalar_unit!(
    Torque,
    from_newton_meters,
    as_newton_meters,
    "newton-meters"
);
scalar_unit!(
    Acceleration,
    from_meters_per_second_squared,
    as_meters_per_second_squared,
    "meters per second squared"
);
scalar_unit!(AccelerationG, from_g, as_g, "g");
scalar_unit!(
    AngularVelocity,
    from_degrees_per_second,
    as_degrees_per_second,
    "degrees per second"
);
scalar_int_unit!(
    TachometerSteps,
    from_steps,
    as_steps,
    i32,
    "tachometer steps"
);

const RADIANS_PER_DEGREE: f32 = core::f32::consts::PI / 180.0;
const DEGREES_PER_RADIAN: f32 = 180.0 / core::f32::consts::PI;
const RADIANS_PER_SECOND_PER_RPM: f32 = core::f32::consts::TAU / 60.0;

impl Rpm {
    /// Return this rotational speed in radians per second.
    #[must_use]
    pub const fn as_radians_per_second(self) -> f32 {
        self.as_revolutions_per_minute() * RADIANS_PER_SECOND_PER_RPM
    }
}

impl Angle {
    /// Create an angle value from radians.
    #[must_use]
    pub fn from_radians(value: f32) -> Self {
        Self::from_degrees(value * DEGREES_PER_RADIAN)
    }

    /// Return this angle value in radians.
    #[must_use]
    pub fn as_radians(self) -> f32 {
        self.as_degrees() * RADIANS_PER_DEGREE
    }
}

impl AngularVelocity {
    /// Create an angular velocity from radians per second.
    #[must_use]
    pub fn from_radians_per_second(value: f32) -> Self {
        Self::from_degrees_per_second(value * DEGREES_PER_RADIAN)
    }

    /// Return this angular velocity in radians per second.
    #[must_use]
    pub fn as_radians_per_second(self) -> f32 {
        self.as_degrees_per_second() * RADIANS_PER_DEGREE
    }
}

impl Mul<VescSeconds> for AngularVelocity {
    type Output = Angle;

    fn mul(self, rhs: VescSeconds) -> Self::Output {
        Angle::from_degrees(self.as_degrees_per_second() * rhs.as_seconds())
    }
}

impl Mul<AngularVelocity> for VescSeconds {
    type Output = Angle;

    fn mul(self, rhs: AngularVelocity) -> Self::Output {
        Angle::from_degrees(self.as_seconds() * rhs.as_degrees_per_second())
    }
}

impl Div<VescSeconds> for Angle {
    type Output = AngularVelocity;

    fn div(self, rhs: VescSeconds) -> Self::Output {
        AngularVelocity::from_degrees_per_second(self.as_degrees() / rhs.as_seconds())
    }
}

impl Div<SampleRate> for AngularVelocity {
    type Output = Angle;

    fn div(self, rhs: SampleRate) -> Self::Output {
        Angle::from_degrees(self.as_degrees_per_second() / rhs.as_hertz())
    }
}

impl Div<Frequency> for AngularVelocity {
    type Output = Angle;

    fn div(self, rhs: Frequency) -> Self::Output {
        Angle::from_degrees(self.as_degrees_per_second() / rhs.as_hertz())
    }
}

impl Mul<SampleRate> for Angle {
    type Output = AngularVelocity;

    fn mul(self, rhs: SampleRate) -> Self::Output {
        AngularVelocity::from_degrees_per_second(self.as_degrees() * rhs.as_hertz())
    }
}

impl Mul<Angle> for SampleRate {
    type Output = AngularVelocity;

    fn mul(self, rhs: Angle) -> Self::Output {
        AngularVelocity::from_degrees_per_second(self.as_hertz() * rhs.as_degrees())
    }
}

impl Speed {
    /// Create a speed value from kilometers per hour.
    #[must_use]
    pub const fn from_kilometers_per_hour(value: f32) -> Self {
        Self::from_meters_per_second(value / 3.6)
    }

    /// Return this speed value in kilometers per hour.
    #[must_use]
    pub const fn as_kilometers_per_hour(self) -> f32 {
        self.as_meters_per_second() * 3.6
    }

    /// Create a speed value from miles per hour.
    #[must_use]
    pub const fn from_miles_per_hour(value: f32) -> Self {
        Self::from_meters_per_second(value * 0.447_04)
    }

    /// Return this speed value in miles per hour.
    #[must_use]
    pub const fn as_miles_per_hour(self) -> f32 {
        self.as_meters_per_second() / 0.447_04
    }
}

impl Mul<TickDuration> for Speed {
    type Output = Distance;

    fn mul(self, rhs: TickDuration) -> Self::Output {
        Distance::from_meters(self.as_meters_per_second() * rhs.as_vesc_seconds().as_seconds())
    }
}

impl Mul<VescSeconds> for Speed {
    type Output = Distance;

    fn mul(self, rhs: VescSeconds) -> Self::Output {
        Distance::from_meters(self.as_meters_per_second() * rhs.as_seconds())
    }
}

impl Mul<Speed> for VescSeconds {
    type Output = Distance;

    fn mul(self, rhs: Speed) -> Self::Output {
        Distance::from_meters(self.as_seconds() * rhs.as_meters_per_second())
    }
}

impl Div<TickDuration> for Distance {
    type Output = Speed;

    fn div(self, rhs: TickDuration) -> Self::Output {
        Speed::from_meters_per_second(self.as_meters() / rhs.as_vesc_seconds().as_seconds())
    }
}

impl Div<VescSeconds> for Distance {
    type Output = Speed;

    fn div(self, rhs: VescSeconds) -> Self::Output {
        Speed::from_meters_per_second(self.as_meters() / rhs.as_seconds())
    }
}

impl Div<VescSeconds> for Rpm {
    type Output = RpmPerSecond;

    fn div(self, rhs: VescSeconds) -> Self::Output {
        RpmPerSecond::from_rpm_per_second(self.as_revolutions_per_minute() / rhs.as_seconds())
    }
}

impl Div<SampleRate> for RpmPerSecond {
    type Output = Rpm;

    fn div(self, rhs: SampleRate) -> Self::Output {
        Rpm::from_revolutions_per_minute(self.as_rpm_per_second() / rhs.as_hertz())
    }
}

impl Mul<VescSeconds> for RpmPerSecond {
    type Output = Rpm;

    fn mul(self, rhs: VescSeconds) -> Self::Output {
        Rpm::from_revolutions_per_minute(self.as_rpm_per_second() * rhs.as_seconds())
    }
}

impl Mul<RpmPerSecond> for VescSeconds {
    type Output = Rpm;

    fn mul(self, rhs: RpmPerSecond) -> Self::Output {
        Rpm::from_revolutions_per_minute(self.as_seconds() * rhs.as_rpm_per_second())
    }
}

/// Error returned when a propulsion gain is non-finite or non-positive.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PropulsionGainError {
    /// The supplied gain was NaN or infinite.
    NonFinite,
    /// The supplied gain was zero or negative.
    NonPositive,
}

impl core::fmt::Display for PropulsionGainError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::NonFinite => "propulsion gain must be finite",
            Self::NonPositive => "propulsion gain must be positive",
        })
    }
}

impl core::error::Error for PropulsionGainError {}

/// Longitudinal propulsion gain `k_a = K_t / (r_w * m)` in `(m/s^2) / A`.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct PropulsionGain(f32);

impl PropulsionGain {
    /// Construct a validated positive finite propulsion gain in `(m/s^2) / A`.
    #[must_use]
    pub const fn try_new(m_s2_per_a: f32) -> Option<Self> {
        if m_s2_per_a.is_finite() && m_s2_per_a > 0.0 {
            Some(Self(m_s2_per_a))
        } else {
            None
        }
    }

    /// Return the propulsion gain in `(m/s^2) / A`.
    #[must_use]
    pub const fn as_m_s2_per_a(self) -> f32 {
        self.0
    }
}

impl TryFrom<f32> for PropulsionGain {
    type Error = PropulsionGainError;

    fn try_from(value: f32) -> Result<Self, Self::Error> {
        if !value.is_finite() {
            return Err(PropulsionGainError::NonFinite);
        }
        Self::try_new(value).ok_or(PropulsionGainError::NonPositive)
    }
}

impl Acceleration {
    /// Standard `1 g` acceleration (`9.80665 m/s^2`).
    pub const STANDARD_GRAVITY: Self = Self::from_meters_per_second_squared(STANDARD_GRAVITY_MPS2);
    /// Negative-infinity sentinel for peak-tracking accumulators.
    pub const NEG_INFINITY: Self = Self::from_meters_per_second_squared(f32::NEG_INFINITY);

    /// Convert a standard-gravity acceleration (`g`) into SI `m/s^2`.
    #[must_use]
    pub const fn from_g(value: AccelerationG) -> Self {
        Self::from_meters_per_second_squared(value.as_g() * STANDARD_GRAVITY_MPS2)
    }

    /// Convert this SI acceleration (`m/s^2`) into standard-gravity `g`.
    #[must_use]
    pub const fn as_g(self) -> AccelerationG {
        AccelerationG::from_g(self.as_meters_per_second_squared() / STANDARD_GRAVITY_MPS2)
    }

    /// Excess above `1 g` expressed in `g` (`(a - g) / g`, returning `0.0` for non-finite inputs).
    #[must_use]
    pub const fn excess_over_gravity_g(self) -> f32 {
        let value = self.as_meters_per_second_squared();
        if value.is_finite() {
            (value - STANDARD_GRAVITY_MPS2) / STANDARD_GRAVITY_MPS2
        } else {
            0.0
        }
    }
}

impl AccelerationG {
    /// Standard `1.0 g` acceleration.
    pub const ONE: Self = Self::from_g(1.0);

    /// Convert this acceleration in `g` into SI `m/s^2`.
    #[must_use]
    pub const fn as_acceleration(self) -> Acceleration {
        Acceleration::from_g(self)
    }
}

impl Div<VescSeconds> for Speed {
    type Output = Acceleration;

    fn div(self, rhs: VescSeconds) -> Self::Output {
        Acceleration::from_meters_per_second_squared(self.as_meters_per_second() / rhs.as_seconds())
    }
}

impl Mul<VescSeconds> for Acceleration {
    type Output = Speed;

    fn mul(self, rhs: VescSeconds) -> Self::Output {
        Speed::from_meters_per_second(self.as_meters_per_second_squared() * rhs.as_seconds())
    }
}

impl Mul<Acceleration> for VescSeconds {
    type Output = Speed;

    fn mul(self, rhs: Acceleration) -> Self::Output {
        Speed::from_meters_per_second(self.as_seconds() * rhs.as_meters_per_second_squared())
    }
}

impl Mul<Current> for PropulsionGain {
    type Output = Acceleration;

    fn mul(self, rhs: Current) -> Self::Output {
        Acceleration::from_meters_per_second_squared(self.as_m_s2_per_a() * rhs.as_amps())
    }
}

impl Mul<PropulsionGain> for Current {
    type Output = Acceleration;

    fn mul(self, rhs: PropulsionGain) -> Self::Output {
        Acceleration::from_meters_per_second_squared(self.as_amps() * rhs.as_m_s2_per_a())
    }
}

impl Div<PropulsionGain> for Acceleration {
    type Output = Current;

    fn div(self, rhs: PropulsionGain) -> Self::Output {
        Current::from_amps(self.as_meters_per_second_squared() / rhs.as_m_s2_per_a())
    }
}

impl From<PropulsionGain> for f32 {
    fn from(gain: PropulsionGain) -> Self {
        gain.0
    }
}
