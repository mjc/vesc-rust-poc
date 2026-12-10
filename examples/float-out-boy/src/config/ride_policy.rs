use core::ops::Mul;

use crate::smooth_setpoint::SmoothSetpointMultiplier;
use vescpkg_rs::prelude::{Angle, AngularVelocity, Rpm};
use vescpkg_rs::{CustomConfigScaledValue, MotorTorque, MotorTorqueConstant};

macro_rules! refloat_policy_scalar {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq)]
        #[repr(transparent)]
        pub(crate) struct $name(f32);

        impl $name {
            /// Construct from a serialized Refloat configuration scalar.
            #[must_use]
            pub(crate) const fn new(value: f32) -> Self {
                Self(value)
            }
        }

        impl CustomConfigScaledValue for $name {
            fn decode_scaled(value: f32) -> Option<Self> {
                Some(Self::new(value))
            }

            fn encode_scaled(self) -> f32 {
                self.0
            }
        }
    };
}

refloat_policy_scalar!(
    TiltbackVariableRate,
    "Refloat variable tiltback slope in degrees per 1000 ERPM."
);
refloat_policy_scalar!(
    TorqueTiltStrength,
    "Refloat torque-tilt response in degrees per amp."
);
refloat_policy_scalar!(TurnTiltStrength, "Refloat turn-tilt response multiplier.");
refloat_policy_scalar!(
    AtrStrength,
    "Refloat ATR response strength in degrees per ERPM."
);
refloat_policy_scalar!(
    AtrSpeedBoost,
    "Refloat ATR speed-dependent boost coefficient."
);
refloat_policy_scalar!(
    AtrTransitionBoost,
    "Refloat ATR direction-transition multiplier."
);
refloat_policy_scalar!(
    AtrAmpsRatio,
    "Refloat ATR expected-acceleration amps-to-ERPM ratio."
);
refloat_policy_scalar!(BrakeTiltStrength, "Refloat brake-tilt response strength.");
refloat_policy_scalar!(
    BrakeTiltLingering,
    "Refloat brake-tilt off-speed lingering divisor."
);

impl TiltbackVariableRate {
    #[inline]
    pub(crate) fn signed_degrees_per_erpm(self, variable_max: Angle) -> f32 {
        self.0 / 1_000.0 * variable_max.signum()
    }

    #[inline]
    pub(crate) fn erpm_for_max_angle(self, variable_max: Angle) -> Rpm {
        let rate = self.signed_degrees_per_erpm(variable_max);
        if rate == 0.0 {
            Rpm::ZERO
        } else {
            Rpm::from_revolutions_per_minute((variable_max.as_degrees() / rate).abs())
        }
    }

    #[inline]
    pub(crate) fn angle_for_erpm(self, erpm: Rpm, variable_max: Angle) -> Angle {
        Angle::from_degrees(
            self.signed_degrees_per_erpm(variable_max) * erpm.as_revolutions_per_minute(),
        )
    }
}

impl TorqueTiltStrength {
    #[cfg(test)]
    #[must_use]
    pub(crate) const fn value(self) -> f32 {
        self.0
    }

    #[cfg(test)]
    #[must_use]
    pub(crate) const fn scaled_by(self, factor: f32) -> Self {
        Self(self.0 * factor)
    }

    #[inline]
    pub(crate) fn angle_for_excess_torque(
        self,
        excess_torque: MotorTorque,
        torque_constant: MotorTorqueConstant,
    ) -> Angle {
        let strength = self.0 / torque_constant.as_newton_meters_per_amp();
        Angle::from_degrees(excess_torque.as_newton_meters() * strength)
    }
}

impl TurnTiltStrength {
    #[cfg(test)]
    #[must_use]
    pub(crate) const fn value(self) -> f32 {
        self.0
    }

    #[inline]
    #[must_use]
    pub(crate) const fn is_zero(self) -> bool {
        self.0 == 0.0
    }
}

impl Mul<TurnTiltStrength> for Angle {
    type Output = Self;

    fn mul(self, rhs: TurnTiltStrength) -> Self::Output {
        self * rhs.0
    }
}

impl Mul<Angle> for TurnTiltStrength {
    type Output = Angle;

    fn mul(self, rhs: Angle) -> Self::Output {
        rhs * self.0
    }
}

impl AtrStrength {
    #[cfg(test)]
    #[must_use]
    pub(crate) const fn value(self) -> f32 {
        self.0
    }

    #[inline]
    #[must_use]
    pub(crate) const fn with_speed_boost(self, speed_boost: f32) -> Self {
        Self(self.0 + self.0 * speed_boost)
    }
}

impl Mul<Rpm> for AtrStrength {
    type Output = Angle;

    fn mul(self, rhs: Rpm) -> Self::Output {
        Angle::from_degrees(self.0 * rhs.as_revolutions_per_minute())
    }
}

impl Mul<AtrStrength> for Rpm {
    type Output = Angle;

    fn mul(self, rhs: AtrStrength) -> Self::Output {
        rhs * self
    }
}

impl AtrSpeedBoost {
    #[inline]
    pub(crate) fn boost_for_erpm(self, abs_erpm: Rpm, boost_start_erpm: Rpm) -> f32 {
        let configured = self.0;
        let divisor = if configured.abs() > 0.4 {
            Rpm::from_revolutions_per_minute((configured.abs() - 0.4) * 5_000.0 + 3_000.0)
        } else {
            boost_start_erpm
        };
        ((abs_erpm - boost_start_erpm) / divisor).min(1.0) * configured
    }
}

impl AtrTransitionBoost {
    #[inline]
    pub(crate) fn multiplier_for_excess(self, excess: Angle) -> SmoothSetpointMultiplier {
        let factor = 1.0 + excess.min(Angle::from_degrees(1.0)).as_degrees() * (self.0 - 1.0);
        SmoothSetpointMultiplier::from_factor(factor).unwrap_or(SmoothSetpointMultiplier::ONE)
    }
}

impl AtrAmpsRatio {
    #[inline]
    pub(crate) const fn torque_factor(self, torque_constant: MotorTorqueConstant) -> f32 {
        self.0 * torque_constant.as_newton_meters_per_amp()
    }
}

impl BrakeTiltStrength {
    #[cfg(test)]
    #[must_use]
    pub(crate) const fn value(self) -> f32 {
        self.0
    }

    #[inline]
    pub(crate) const fn brake_factor(self) -> f32 {
        if self.0 == 0.0 {
            0.0
        } else {
            -(0.5 + (20.0 - self.0) / 5.0)
        }
    }
}

impl BrakeTiltLingering {
    #[inline]
    pub(crate) fn attenuate_off_speed(self, off_speed: AngularVelocity) -> AngularVelocity {
        off_speed / self.0.max(1.0)
    }
}
