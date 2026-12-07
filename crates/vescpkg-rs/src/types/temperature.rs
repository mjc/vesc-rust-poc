//! Temperature semantic wrappers.

use crate::units::Temperature;

macro_rules! temperature_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(Temperature);

        impl $name {
            /// Zero temperature in degrees Celsius.
            pub const ZERO: Self = Self(Temperature::ZERO);

            /// Construct directly from degrees Celsius.
            #[must_use]
            pub const fn from_degrees_celsius(celsius: f32) -> Self {
                Self(Temperature::from_degrees_celsius(celsius))
            }

            /// Return the temperature in degrees Celsius.
            #[must_use]
            pub const fn as_degrees_celsius(self) -> f32 {
                self.0.as_degrees_celsius()
            }

            /// Wrap a generic temperature with VESC-domain meaning.
            #[must_use]
            pub const fn new(temperature: Temperature) -> Self {
                Self(temperature)
            }

            /// Return the typed temperature without erasing it to a primitive.
            #[must_use]
            pub const fn temperature(self) -> Temperature {
                self.0
            }
        }
    };
}

temperature_type!(MotorTemperature, "Motor temperature.");
temperature_type!(MosfetTemperature, "MOSFET temperature.");
temperature_type!(
    AverageMosfetTemperature,
    "Average MOSFET temperature statistic."
);
temperature_type!(PeakMosfetTemperature, "Peak MOSFET temperature statistic.");
temperature_type!(
    AverageMotorTemperature,
    "Average motor temperature statistic."
);
temperature_type!(PeakMotorTemperature, "Peak motor temperature statistic.");
temperature_type!(TemperatureLimitStart, "Temperature limit start threshold.");
temperature_type!(TemperatureLimitEnd, "Temperature limit end threshold.");
