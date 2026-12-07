//! Battery and input semantic wrappers.

use crate::units::{Charge, Current, Energy, Voltage};

macro_rules! current_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(Current);

        impl $name {
            /// Zero current in this domain.
            pub const ZERO: Self = Self(Current::ZERO);

            /// Construct directly from amps.
            #[must_use]
            pub const fn from_amps(amps: f32) -> Self {
                Self(Current::from_amps(amps))
            }

            /// Return the current in amps.
            #[must_use]
            pub const fn as_amps(self) -> f32 {
                self.0.as_amps()
            }

            /// Wrap a generic current with battery/input domain meaning.
            #[must_use]
            pub const fn new(current: Current) -> Self {
                Self(current)
            }

            /// Return the typed current without erasing it to a primitive.
            #[must_use]
            pub const fn current(self) -> Current {
                self.0
            }
        }
    };
}

macro_rules! voltage_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(Voltage);

        impl $name {
            /// Zero voltage in this domain.
            pub const ZERO: Self = Self(Voltage::ZERO);

            /// Construct directly from volts.
            #[must_use]
            pub const fn from_volts(volts: f32) -> Self {
                Self(Voltage::from_volts(volts))
            }

            /// Return the voltage in volts.
            #[must_use]
            pub const fn as_volts(self) -> f32 {
                self.0.as_volts()
            }

            /// Wrap a generic voltage with battery/input domain meaning.
            #[must_use]
            pub const fn new(voltage: Voltage) -> Self {
                Self(voltage)
            }

            /// Return the typed voltage without erasing it to a primitive.
            #[must_use]
            pub const fn voltage(self) -> Voltage {
                self.0
            }
        }
    };
}

macro_rules! energy_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(Energy);

        impl $name {
            /// Zero energy in this domain.
            pub const ZERO: Self = Self(Energy::ZERO);

            /// Construct directly from watt-hours.
            #[must_use]
            pub const fn from_watt_hours(watt_hours: f32) -> Self {
                Self(Energy::from_watt_hours(watt_hours))
            }

            /// Return the energy in watt-hours.
            #[must_use]
            pub const fn as_watt_hours(self) -> f32 {
                self.0.as_watt_hours()
            }

            /// Construct directly from joules.
            #[must_use]
            pub const fn from_joules(joules: f32) -> Self {
                Self(Energy::from_joules(joules))
            }

            /// Return the energy in joules.
            #[must_use]
            pub const fn as_joules(self) -> f32 {
                self.0.as_joules()
            }

            /// Wrap a generic energy value with battery domain meaning.
            #[must_use]
            pub const fn new(energy: Energy) -> Self {
                Self(energy)
            }

            /// Return the typed energy without erasing it to a primitive.
            #[must_use]
            pub const fn energy(self) -> Energy {
                self.0
            }
        }
    };
}

macro_rules! charge_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(Charge);

        impl $name {
            /// Zero charge in this domain.
            pub const ZERO: Self = Self(Charge::ZERO);

            /// Construct directly from amp-hours.
            #[must_use]
            pub const fn from_amp_hours(amp_hours: f32) -> Self {
                Self(Charge::from_amp_hours(amp_hours))
            }

            /// Return the charge in amp-hours.
            #[must_use]
            pub const fn as_amp_hours(self) -> f32 {
                self.0.as_amp_hours()
            }

            /// Wrap a generic charge value with battery domain meaning.
            #[must_use]
            pub const fn new(charge: Charge) -> Self {
                Self(charge)
            }

            /// Return the typed charge without erasing it to a primitive.
            #[must_use]
            pub const fn charge(self) -> Charge {
                self.0
            }
        }
    };
}

current_type!(BatteryCurrent, "Battery-side current.");
current_type!(InputCurrent, "Controller input current.");
voltage_type!(InputVoltage, "Controller input voltage.");
voltage_type!(BatteryVoltage, "Battery pack voltage.");
voltage_type!(CellVoltage, "Battery cell voltage.");
energy_type!(WattHoursDischarged, "Discharged watt-hours.");
energy_type!(WattHoursCharged, "Charged watt-hours.");
energy_type!(WattHoursRemaining, "Remaining watt-hours.");
charge_type!(AmpHoursDischarged, "Discharged amp-hours.");
charge_type!(AmpHoursCharged, "Charged amp-hours.");

/// Firmware-reported battery state-of-charge fraction.
///
/// VESC can report values above `1.0` when the measured voltage exceeds the
/// configured full-voltage threshold, so this is intentionally not a bounded
/// [`crate::Ratio`].
#[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct BatteryLevel(f32);

impl BatteryLevel {
    /// Preserve the raw fraction reported by firmware.
    #[must_use]
    pub const fn from_fraction(fraction: f32) -> Self {
        Self(fraction)
    }

    /// Return the raw firmware fraction.
    #[must_use]
    pub const fn as_fraction(self) -> f32 {
        self.0
    }
}

/// Firmware-reported state of charge and remaining energy.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct BatteryLevelSnapshot {
    level: BatteryLevel,
    watt_hours_remaining: WattHoursRemaining,
}

impl BatteryLevelSnapshot {
    /// Construct a snapshot from the two values returned by firmware.
    #[must_use]
    pub const fn new(level: BatteryLevel, watt_hours_remaining: WattHoursRemaining) -> Self {
        Self {
            level,
            watt_hours_remaining,
        }
    }

    /// Return the firmware state-of-charge fraction.
    #[must_use]
    pub const fn level(self) -> BatteryLevel {
        self.level
    }

    /// Return the firmware-estimated remaining energy.
    #[must_use]
    pub const fn watt_hours_remaining(self) -> WattHoursRemaining {
        self.watt_hours_remaining
    }
}

#[cfg(test)]
mod tests {
    use super::BatteryLevel;

    #[test]
    fn battery_level_preserves_firmware_fraction_above_one() {
        let level = BatteryLevel::from_fraction(1.1);

        assert_f32_eq!(level.as_fraction(), 1.1);
    }
}
