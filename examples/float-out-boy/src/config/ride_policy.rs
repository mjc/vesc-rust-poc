use vescpkg_rs::CustomConfigScaledValue;
use vescpkg_rs::prelude::{Angle, Rpm};

/// Variable tiltback slope in degrees per 1000 ERPM.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
#[repr(transparent)]
pub(crate) struct TiltbackVariableRate(f32);

impl TiltbackVariableRate {
    /// Construct from a serialized variable-tiltback slope scalar.
    #[must_use]
    pub(crate) const fn new(value: f32) -> Self {
        Self(value)
    }
}

impl CustomConfigScaledValue for TiltbackVariableRate {
    fn decode_scaled(value: f32) -> Option<Self> {
        Some(Self::new(value))
    }

    fn encode_scaled(self) -> f32 {
        self.0
    }
}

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
