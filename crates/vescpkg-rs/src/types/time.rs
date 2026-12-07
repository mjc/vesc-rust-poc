//! Time semantic wrappers.

use crate::units::VescSeconds;

macro_rules! seconds_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(VescSeconds);

        impl $name {
            /// Zero seconds in this domain.
            pub const ZERO: Self = Self(VescSeconds::ZERO);

            /// Construct directly from VESC float seconds.
            #[must_use]
            pub const fn from_seconds(seconds: f32) -> Self {
                Self(VescSeconds::from_seconds(seconds))
            }

            /// Return the duration in VESC float seconds.
            #[must_use]
            pub const fn as_seconds(self) -> f32 {
                self.0.as_seconds()
            }

            /// Wrap VESC float seconds with semantic duration meaning.
            #[must_use]
            pub const fn new(seconds: VescSeconds) -> Self {
                Self(seconds)
            }

            /// Return the typed seconds without erasing them to a primitive.
            #[must_use]
            pub const fn duration(self) -> VescSeconds {
                self.0
            }
        }
    };
}

seconds_type!(
    CurrentOffDelay,
    "Motor current off-delay duration in VESC seconds."
);
seconds_type!(
    RemoteAge,
    "Age of the latest remote input sample in VESC seconds."
);
seconds_type!(
    PpmAge,
    "Age of the latest PPM input sample in VESC seconds."
);
