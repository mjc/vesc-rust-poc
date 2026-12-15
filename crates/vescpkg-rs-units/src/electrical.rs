//! Electrical unit newtypes and obvious dimensional arithmetic.

use core::ops::{Div, Mul};

use crate::battery::Energy;
use crate::time::TickDuration;
use crate::{scalar_int_unit, scalar_unit};

scalar_unit!(Voltage, from_volts, as_volts, "volts");
scalar_unit!(Current, from_amps, as_amps, "amps");
scalar_int_unit!(
    DeciampCurrent,
    from_deciamps,
    as_deciamps,
    i16,
    "tenths of an amp"
);
scalar_unit!(Power, from_watts, as_watts, "watts");
scalar_unit!(Resistance, from_ohms, as_ohms, "ohms");
scalar_unit!(Inductance, from_henries, as_henries, "henries");
scalar_unit!(FluxLinkage, from_webers, as_webers, "webers");
scalar_unit!(
    MagneticFluxDensity,
    from_microteslas,
    as_microteslas,
    "microteslas"
);

impl DeciampCurrent {
    /// Convert the signed fixed-point value to current in amps.
    #[must_use]
    pub fn as_current(self) -> Current {
        Current::from_amps(f32::from(self.as_deciamps()) * 0.1)
    }
}

impl Mul<Current> for Voltage {
    type Output = Power;

    fn mul(self, rhs: Current) -> Self::Output {
        Power::from_watts(self.as_volts() * rhs.as_amps())
    }
}

impl Mul<Voltage> for Current {
    type Output = Power;

    fn mul(self, rhs: Voltage) -> Self::Output {
        Power::from_watts(self.as_amps() * rhs.as_volts())
    }
}

impl Div<Voltage> for Power {
    type Output = Current;

    fn div(self, rhs: Voltage) -> Self::Output {
        Current::from_amps(self.as_watts() / rhs.as_volts())
    }
}

impl Div<Current> for Power {
    type Output = Voltage;

    fn div(self, rhs: Current) -> Self::Output {
        Voltage::from_volts(self.as_watts() / rhs.as_amps())
    }
}

impl Div<Current> for Voltage {
    type Output = Resistance;

    fn div(self, rhs: Current) -> Self::Output {
        Resistance::from_ohms(self.as_volts() / rhs.as_amps())
    }
}

impl Div<Resistance> for Voltage {
    type Output = Current;

    fn div(self, rhs: Resistance) -> Self::Output {
        Current::from_amps(self.as_volts() / rhs.as_ohms())
    }
}

impl Mul<Resistance> for Current {
    type Output = Voltage;

    fn mul(self, rhs: Resistance) -> Self::Output {
        Voltage::from_volts(self.as_amps() * rhs.as_ohms())
    }
}

impl Mul<Current> for Resistance {
    type Output = Voltage;

    fn mul(self, rhs: Current) -> Self::Output {
        Voltage::from_volts(self.as_ohms() * rhs.as_amps())
    }
}

impl Mul<TickDuration> for Power {
    type Output = Energy;

    fn mul(self, rhs: TickDuration) -> Self::Output {
        Energy::from_joules(self.as_watts() * rhs.as_vesc_seconds().as_seconds())
    }
}
