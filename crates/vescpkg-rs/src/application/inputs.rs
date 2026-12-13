//! Snapshot of the live values commonly needed by an application update.

/// Readings for one update. Missing or non-finite readings become `None`.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct AppInputs {
    /// Motor electrical speed in electrical revolutions per minute.
    pub erpm: Option<f32>,
    /// Filtered battery input voltage in volts.
    pub input_voltage: Option<f32>,
    /// IMU pitch in radians, when IMU startup has completed.
    pub pitch_radians: Option<f32>,
}

impl AppInputs {
    /// Read available values from firmware, omitting missing or non-finite readings.
    #[must_use]
    pub fn read(firmware: &crate::Firmware) -> Self {
        Self::sample(*firmware, firmware.capabilities().presence())
    }

    pub(super) fn sample(firmware: crate::Firmware, presence: crate::VescIfPresence) -> Self {
        let erpm = presence
            .contains(vescpkg_rs_sys::VescIfAbi::MC_GET_RPM)
            .then(|| {
                firmware
                    .telemetry()
                    .electrical_speed()
                    .rpm()
                    .as_revolutions_per_minute()
            });
        let input_voltage = presence
            .contains(vescpkg_rs_sys::VescIfAbi::MC_GET_INPUT_VOLTAGE_FILTERED)
            .then(|| firmware.telemetry().input_voltage().voltage().as_volts());
        let pitch_radians = if presence.contains(vescpkg_rs_sys::VescIfAbi::IMU_STARTUP_DONE)
            && presence.contains(vescpkg_rs_sys::VescIfAbi::IMU_GET_PITCH)
        {
            let imu = firmware.imu();
            imu.is_ready().then(|| imu.pitch().as_radians())
        } else {
            None
        };

        Self {
            erpm,
            input_voltage,
            pitch_radians,
        }
        .finite()
    }

    pub(super) fn finite(self) -> Self {
        Self {
            erpm: self.erpm.filter(|n| n.is_finite()),
            input_voltage: self.input_voltage.filter(|n| n.is_finite()),
            pitch_radians: self.pitch_radians.filter(|n| n.is_finite()),
        }
    }
}
