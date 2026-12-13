//! Unit mappings shared by schema consumers.

/// Unit conversion details for a physical unit type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UnitSpec {
    /// Rust type name.
    pub type_name: &'static str,
    /// Getter for the base unit value.
    pub getter: &'static str,
    /// Constructor for the base unit value.
    pub constructor: &'static str,
    /// Suffix used by configuration fields.
    pub config_unit: &'static str,
    /// Suffix used by messages.
    pub message_unit: &'static str,
}

/// Find the conversion mapping for one of the supported physical unit types.
#[must_use]
pub fn unit_spec(type_name: &str) -> Option<UnitSpec> {
    let (canonical_name, getter, constructor, config_unit, message_unit) = match type_name {
        "Speed" => (
            "Speed",
            "as_meters_per_second",
            "from_meters_per_second",
            "m/s",
            "m/s",
        ),
        "Voltage" => ("Voltage", "as_volts", "from_volts", "V", "V"),
        "Current" => ("Current", "as_amps", "from_amps", "A", "A"),
        "Temperature" => (
            "Temperature",
            "as_degrees_celsius",
            "from_degrees_celsius",
            "C",
            "C",
        ),
        "Angle" => ("Angle", "as_radians", "from_radians", "rad", "rad"),
        "Distance" => ("Distance", "as_meters", "from_meters", "m", "m"),
        "Power" => ("Power", "as_watts", "from_watts", "W", "W"),
        "Energy" => ("Energy", "as_watt_hours", "from_watt_hours", "Wh", "Wh"),
        "Charge" => ("Charge", "as_amp_hours", "from_amp_hours", "Ah", "Ah"),
        "Rpm" => (
            "Rpm",
            "as_revolutions_per_minute",
            "from_revolutions_per_minute",
            "RPM",
            "rpm",
        ),
        _ => return None,
    };
    Some(UnitSpec {
        type_name: canonical_name,
        getter,
        constructor,
        config_unit,
        message_unit,
    })
}

/// Return the telemetry suffix for a physical unit or VESC semantic wrapper.
#[must_use]
pub fn telemetry_unit_suffix(type_name: &str) -> &'static str {
    match type_name {
        "Voltage" | "InputVoltage" => "V",
        "Current" | "InputCurrent" | "TotalMotorCurrent" => "A",
        "ElectricalSpeed" | "MechanicalSpeed" | "Rpm" => "RPM",
        "Speed" => "m/s",
        "Temperature" | "MosfetTemperature" | "MotorTemperature" => "C",
        "Angle" => "rad",
        "Distance" => "m",
        "Power" => "W",
        "Energy" => "Wh",
        "Charge" => "Ah",
        "DutyCycle" => "ratio",
        _ => "",
    }
}

#[cfg(test)]
mod tests {
    use super::{telemetry_unit_suffix, unit_spec};

    #[test]
    fn physical_units_have_expected_mappings() {
        let expected = [
            (
                "Speed",
                "as_meters_per_second",
                "from_meters_per_second",
                "m/s",
                "m/s",
            ),
            ("Voltage", "as_volts", "from_volts", "V", "V"),
            ("Current", "as_amps", "from_amps", "A", "A"),
            (
                "Temperature",
                "as_degrees_celsius",
                "from_degrees_celsius",
                "C",
                "C",
            ),
            ("Angle", "as_radians", "from_radians", "rad", "rad"),
            ("Distance", "as_meters", "from_meters", "m", "m"),
            ("Power", "as_watts", "from_watts", "W", "W"),
            ("Energy", "as_watt_hours", "from_watt_hours", "Wh", "Wh"),
            ("Charge", "as_amp_hours", "from_amp_hours", "Ah", "Ah"),
            (
                "Rpm",
                "as_revolutions_per_minute",
                "from_revolutions_per_minute",
                "RPM",
                "rpm",
            ),
        ];
        for (name, getter, constructor, config_unit, message_unit) in expected {
            let spec = unit_spec(name).expect("known unit");
            assert_eq!(
                (
                    spec.type_name,
                    spec.getter,
                    spec.constructor,
                    spec.config_unit,
                    spec.message_unit
                ),
                (name, getter, constructor, config_unit, message_unit)
            );
        }
        assert_eq!(unit_spec("unknown"), None);
    }

    #[test]
    fn semantic_telemetry_units_are_supported() {
        for (name, unit) in [
            ("ElectricalSpeed", "RPM"),
            ("MechanicalSpeed", "RPM"),
            ("MosfetTemperature", "C"),
            ("MotorTemperature", "C"),
            ("InputVoltage", "V"),
            ("InputCurrent", "A"),
            ("TotalMotorCurrent", "A"),
            ("DutyCycle", "ratio"),
        ] {
            assert_eq!(telemetry_unit_suffix(name), unit);
        }
    }
}
