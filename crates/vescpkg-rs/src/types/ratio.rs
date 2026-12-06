//! Controller ratio semantic wrappers.

use crate::units::{Ratio, SignedRatio};

macro_rules! ratio_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(Ratio);

        impl $name {
            /// Wrap a generic ratio with VESC-domain meaning.
            #[must_use]
            pub const fn new(ratio: Ratio) -> Self {
                Self(ratio)
            }

            /// Return the typed ratio without erasing it to a primitive.
            #[must_use]
            pub const fn ratio(self) -> Ratio {
                self.0
            }
        }
    };
}

macro_rules! signed_ratio_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(SignedRatio);

        impl $name {
            /// Wrap a generic signed ratio with VESC-domain meaning.
            #[must_use]
            pub const fn new(ratio: SignedRatio) -> Self {
                Self(ratio)
            }

            /// Return the typed signed ratio without erasing it to a primitive.
            #[must_use]
            pub const fn ratio(self) -> SignedRatio {
                self.0
            }
        }
    };
}

signed_ratio_type!(
    DutyCycle,
    "Signed controller duty-cycle command ratio in `-1.0..=1.0`."
);
ratio_type!(
    DutyCycleLimit,
    "Configured maximum controller duty-cycle ratio in `0.0..=1.0`."
);
ratio_type!(
    DutyCycleMinimum,
    "Configured minimum controller duty-cycle ratio in `0.0..=1.0`."
);

impl DutyCycle {
    /// Return the unsigned magnitude used by firmware protection thresholds.
    #[must_use]
    pub fn magnitude(self) -> Ratio {
        Ratio::clamped(self.ratio().as_ratio().abs())
    }
}

impl DutyCycleLimit {
    /// Reduce this configured limit by a typed safety margin.
    #[must_use]
    pub fn reduced_by(self, margin: Ratio) -> Self {
        Self::new(Ratio::clamped(self.ratio().as_ratio() - margin.as_ratio()))
    }
}
ratio_type!(Pwm, "Normalized PWM output command ratio in `0.0..=1.0`.");
signed_ratio_type!(
    CurrentRelative,
    "Signed relative motor-current command ratio."
);
ratio_type!(
    BrakeCurrentRelative,
    "Relative brake-current command ratio."
);
ratio_type!(HandbrakeRelative, "Relative handbrake command ratio.");
signed_ratio_type!(PpmInput, "Decoded PPM input ratio.");
signed_ratio_type!(JoystickX, "Joystick X input ratio.");
signed_ratio_type!(JoystickY, "Joystick Y input ratio.");
