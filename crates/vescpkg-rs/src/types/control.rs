use core::ops::{Mul, Neg};

use crate::{Angle, AngularVelocity, Current, MotorCurrent, MotorTorque};

/// Mahony pitch feedback gain.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
#[repr(transparent)]
pub struct MahonyPitchGain(f32);

impl MahonyPitchGain {
    /// Create a Mahony pitch feedback gain.
    #[must_use]
    pub const fn new(value: f32) -> Self {
        Self(value)
    }

    /// Return the scalar gain used by the feedback filter.
    #[must_use]
    pub const fn value(self) -> f32 {
        self.0
    }
}

/// Mahony roll feedback gain.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
#[repr(transparent)]
pub struct MahonyRollGain(f32);

impl MahonyRollGain {
    /// Create a Mahony roll feedback gain.
    #[must_use]
    pub const fn new(value: f32) -> Self {
        Self(value)
    }

    /// Return the scalar gain used by the feedback filter.
    #[must_use]
    pub const fn value(self) -> f32 {
        self.0
    }
}

/// Dimensionless scale applied to a motor-current control gain.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
#[repr(transparent)]
pub struct PidScale(f32);

impl PidScale {
    /// Unity control-gain scale (`1.0`).
    pub const UNITY: Self = Self(1.0);

    /// Create a control-gain scale.
    #[must_use]
    pub const fn new(value: f32) -> Self {
        Self(value)
    }

    /// Return the dimensionless scale.
    #[must_use]
    pub const fn value(self) -> f32 {
        self.0
    }

    /// Apply another dimensionless control scale.
    #[must_use]
    pub const fn scaled_by(self, scale: Self) -> Self {
        Self(self.0 * scale.0)
    }

    /// Move this scale toward a target by a dimensionless fraction.
    #[must_use]
    pub const fn lerp(self, target: Self, amount: f32) -> Self {
        Self(self.0 + (target.0 - self.0) * amount)
    }
}

impl MotorCurrent {
    /// Apply a dimensionless control-gain scale without erasing the current type.
    #[must_use]
    pub const fn scaled_by(self, scale: PidScale) -> Self {
        Self::new(self.current().scaled_by(scale.0))
    }
}

impl Mul for PidScale {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self::Output {
        self.scaled_by(rhs)
    }
}

impl Mul<f32> for PidScale {
    type Output = Self;

    fn mul(self, rhs: f32) -> Self::Output {
        Self(self.0 * rhs)
    }
}

impl Mul<PidScale> for MotorCurrent {
    type Output = Self;

    fn mul(self, rhs: PidScale) -> Self::Output {
        self.scaled_by(rhs)
    }
}

impl Mul<MotorCurrent> for PidScale {
    type Output = MotorCurrent;

    fn mul(self, rhs: MotorCurrent) -> Self::Output {
        rhs.scaled_by(self)
    }
}

impl Mul<PidScale> for MotorTorque {
    type Output = Self;

    fn mul(self, rhs: PidScale) -> Self::Output {
        self.scaled_by(rhs.0)
    }
}

impl Mul<MotorTorque> for PidScale {
    type Output = MotorTorque;

    fn mul(self, rhs: MotorTorque) -> Self::Output {
        rhs.scaled_by(self.0)
    }
}

/// Board-angle error to motor-current gain.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AngleCurrentGain {
    amps_per_degree: f32,
    scale: PidScale,
}

impl Default for AngleCurrentGain {
    fn default() -> Self {
        Self::new(0.0)
    }
}

impl AngleCurrentGain {
    /// Create a gain in amps per degree with unity scale.
    #[must_use]
    pub const fn new(amps_per_degree: f32) -> Self {
        Self {
            amps_per_degree,
            scale: PidScale::new(1.0),
        }
    }

    /// Multiply the current dimensionless scale by `scale`.
    #[must_use]
    pub const fn scaled_by(self, scale: PidScale) -> Self {
        Self {
            scale: self.scale.scaled_by(scale),
            ..self
        }
    }

    /// Return the unscaled base gain in amps per degree.
    #[must_use]
    pub const fn base_amps_per_degree(self) -> f32 {
        self.amps_per_degree
    }

    /// Return the effective gain in amps per degree after applying `scale`.
    #[must_use]
    pub const fn effective_amps_per_degree(self) -> f32 {
        self.amps_per_degree * self.scale.value()
    }

    /// Return the accumulated dimensionless control-gain scale.
    #[must_use]
    pub const fn scale(self) -> PidScale {
        self.scale
    }
}

impl Mul<AngleCurrentGain> for Angle {
    type Output = MotorCurrent;

    fn mul(self, rhs: AngleCurrentGain) -> Self::Output {
        // C map: Float Out Boy multiplies degree error by `kp` and side scale at
        // `third_party/float-out-boy/src/pid.c:40-70`.
        MotorCurrent::new(Current::from_amps(
            (self.as_degrees() * rhs.amps_per_degree) * rhs.scale.value(),
        ))
    }
}

impl Mul<Angle> for AngleCurrentGain {
    type Output = MotorCurrent;

    fn mul(self, rhs: Angle) -> Self::Output {
        rhs * self
    }
}

/// Angular-rate error to motor-current gain.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
#[repr(transparent)]
pub struct RateCurrentGain(f32);

impl RateCurrentGain {
    /// Create a gain in amps per degree per second.
    #[must_use]
    pub const fn new(amps_per_degree_per_second: f32) -> Self {
        Self(amps_per_degree_per_second)
    }

    /// Apply a dimensionless control-gain scale.
    #[must_use]
    pub const fn scaled_by(self, scale: PidScale) -> Self {
        Self(self.0 * scale.0)
    }

    /// Return the gain in amps per degree per second.
    #[must_use]
    pub const fn as_amps_per_degree_per_second(self) -> f32 {
        self.0
    }
}

impl Neg for RateCurrentGain {
    type Output = Self;

    fn neg(self) -> Self::Output {
        Self(-self.0)
    }
}

impl Mul<RateCurrentGain> for AngularVelocity {
    type Output = MotorCurrent;

    fn mul(self, rhs: RateCurrentGain) -> Self::Output {
        // C map: Float Out Boy exposes degrees/second at
        // `third_party/float-out-boy/src/imu.c:43-53` and applies `kp2` at
        // `third_party/float-out-boy/src/pid.c:71-72`.
        MotorCurrent::new(Current::from_amps(self.as_degrees_per_second() * rhs.0))
    }
}

impl Mul<AngularVelocity> for RateCurrentGain {
    type Output = MotorCurrent;

    fn mul(self, rhs: AngularVelocity) -> Self::Output {
        rhs * self
    }
}

/// Per-update board-angle error to accumulated motor-current gain.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
#[repr(transparent)]
pub struct IntegralCurrentGain(f32);

impl IntegralCurrentGain {
    /// Create a gain in amps per degree per control update.
    #[must_use]
    pub const fn new(amps_per_degree_per_update: f32) -> Self {
        Self(amps_per_degree_per_update)
    }

    /// Return whether this integral gain is strictly positive.
    #[must_use]
    pub const fn is_positive(self) -> bool {
        self.0 > 0.0
    }

    /// Return the gain in amps per degree per control update.
    #[must_use]
    pub const fn as_amps_per_degree_per_tick(self) -> f32 {
        self.0
    }
}

impl Mul<IntegralCurrentGain> for Angle {
    type Output = MotorCurrent;

    fn mul(self, rhs: IntegralCurrentGain) -> Self::Output {
        // C map: Float Out Boy accumulates degree error and applies `ki` at
        // `third_party/float-out-boy/src/pid.c:40-73`.
        MotorCurrent::new(Current::from_amps(self.as_degrees() * rhs.0))
    }
}

impl Mul<Angle> for IntegralCurrentGain {
    type Output = MotorCurrent;

    fn mul(self, rhs: Angle) -> Self::Output {
        rhs * self
    }
}

#[cfg(test)]
mod tests {
    use super::{
        AngleCurrentGain, IntegralCurrentGain, MotorCurrent, MotorTorque, PidScale, RateCurrentGain,
    };
    use crate::{Angle, AngularVelocity, Current};

    #[test]
    fn typed_control_arithmetic_preserves_domain_values() {
        assert_eq!(
            RateCurrentGain::new(2.0)
                .scaled_by(PidScale::new(0.25))
                .as_amps_per_degree_per_second(),
            0.5
        );
        assert_eq!(
            PidScale::new(1.0).lerp(PidScale::new(3.0), 0.01),
            PidScale::new(1.02)
        );
        assert_eq!(
            MotorCurrent::new(Current::from_amps(8.0))
                .scaled_by(PidScale::new(0.25))
                .current()
                .as_amps(),
            2.0
        );
        assert_eq!(
            (MotorCurrent::from_amps(8.0) * PidScale::new(0.25)).as_amps(),
            2.0
        );
        assert_eq!(
            (PidScale::new(0.25) * MotorTorque::from_newton_meters(8.0)).as_newton_meters(),
            2.0
        );
        assert_eq!(
            (MotorTorque::from_newton_meters(8.0) * (PidScale::UNITY * 0.25)).as_newton_meters(),
            2.0
        );
        assert!(!IntegralCurrentGain::new(0.0).is_positive());
        assert!(IntegralCurrentGain::new(0.05).is_positive());
        let rate = AngularVelocity::from_degrees_per_second(4.0);
        let rate_gain = RateCurrentGain::new(0.5);
        assert_eq!(rate * rate_gain, rate_gain * rate);
        let angle = Angle::from_degrees(2.0);
        let ki = IntegralCurrentGain::new(0.25);
        assert_eq!(angle * ki, ki * angle);
    }

    #[test]
    fn angle_current_gain_default_uses_unity_scale() {
        assert_eq!(AngleCurrentGain::default(), AngleCurrentGain::new(0.0));
        assert_eq!(AngleCurrentGain::default().scale(), PidScale::new(1.0));
        assert_eq!(AngleCurrentGain::default().base_amps_per_degree(), 0.0);
        assert_eq!(AngleCurrentGain::default().effective_amps_per_degree(), 0.0);
    }

    #[test]
    fn angle_current_gain_chains_scales_and_separates_base_from_effective() {
        let gain = AngleCurrentGain::new(10.0)
            .scaled_by(PidScale::new(0.5))
            .scaled_by(PidScale::new(0.25));

        assert_eq!(gain.base_amps_per_degree(), 10.0);
        assert_eq!(gain.scale(), PidScale::new(0.125));
        assert_eq!(gain.effective_amps_per_degree(), 1.25);

        let error = Angle::from_degrees(2.0);
        assert_eq!((error * gain).current().as_amps(), 2.5);
    }

    #[test]
    fn angle_current_gain_preserves_left_to_right_multiplication_order() {
        let deg = 0.3_f32;
        let kp = 0.7_f32;
        let scale = 0.1_f32;
        let gain = AngleCurrentGain::new(kp).scaled_by(PidScale::new(scale));
        let expected = (deg * kp) * scale;

        assert_eq!(
            (Angle::from_degrees(deg) * gain)
                .current()
                .as_amps()
                .to_bits(),
            expected.to_bits(),
        );
    }
}
