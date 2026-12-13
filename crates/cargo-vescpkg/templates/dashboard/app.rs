use core::time::Duration;

use vescpkg_rs::{
    AppContext, AppDataPacket, AppDataReply, AppInputs, HysteresisThreshold, LowPassFilter,
    MessageRouter, VescApp, VescChoice, VescMessage,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, VescChoice)]
#[repr(u8)]
pub enum AlertMode {
    #[vesc_choice(label = "Disabled")]
    Disabled = 0,
    #[vesc_choice(label = "Enabled", default)]
    Enabled = 1,
}

#[derive(vescpkg_rs::VescConfig)]
#[vesc(preview = true, check = Self::check_thresholds)]
pub struct Preferences {
    #[vesc(
        default = 1,
        choices = "Disabled:0,Enabled:1",
        choice,
        label = "ERPM alert"
    )]
    pub alert_mode: AlertMode,
    #[vesc(
        default = 2000,
        min = 0,
        max = 60000,
        step = 100,
        label = "ERPM threshold",
        unit = "ERPM"
    )]
    pub erpm_alert: u16,
    #[vesc(
        default = 40.0,
        min = 20.0,
        max = 90.0,
        step = 0.5,
        decimals = 1,
        label = "Low battery cutoff"
    )]
    pub low_battery_cutoff: vescpkg_rs::Voltage,
    #[vesc(
        default = 43.0,
        min = 20.0,
        max = 90.0,
        step = 0.5,
        decimals = 1,
        label = "Low battery warning"
    )]
    pub low_battery_warning: vescpkg_rs::Voltage,
}

impl Preferences {
    fn check_thresholds(&self) -> Result<(), vescpkg_rs::ConfigError> {
        if self.low_battery_cutoff.as_volts() < self.low_battery_warning.as_volts() {
            Ok(())
        } else {
            Err(vescpkg_rs::ConfigError::InvalidValue("low_battery_cutoff"))
        }
    }
}

#[derive(Debug, PartialEq, VescMessage)]
#[vesc_message(id = 0x4101)]
pub struct GetStatus {}

#[derive(Debug, PartialEq, VescMessage)]
#[vesc_message(id = 0x4102)]
pub struct StatusReply {
    pub voltage: vescpkg_rs::Voltage,
    pub erpm: vescpkg_rs::Rpm,
}

#[derive(Debug, PartialEq, VescMessage)]
#[vesc_message(id = 0x4103)]
pub struct SetAlert {
    #[vesc_message(choice)]
    pub mode: AlertMode,
    #[vesc_message(min = 0, max = 60000)]
    pub erpm: u16,
}

#[derive(Debug, PartialEq, VescMessage)]
#[vesc_message(id = 0x4104)]
pub struct SetAlertReply {
    pub accepted: bool,
}

pub struct Dashboard {
    pub(crate) settings: vescpkg_rs::Settings<Preferences>,
    voltage: vescpkg_rs::Voltage,
    erpm: vescpkg_rs::Rpm,
    voltage_filter: Option<LowPassFilter>,
    low_battery: Option<HysteresisThreshold>,
}

impl VescApp for Dashboard {
    const USES_TYPED_CONTEXT: bool = true;

    fn start() -> Self {
        Self {
            settings: Default::default(),
            voltage: vescpkg_rs::Voltage::from_volts(0.0),
            erpm: vescpkg_rs::Rpm::from_revolutions_per_minute(0.0),
            voltage_filter: LowPassFilter::from_time_constant(Duration::from_millis(200)).ok(),
            // The negative sample makes a low voltage an increasing threshold value.
            low_battery: HysteresisThreshold::new(-44.0, -43.0).ok(),
        }
    }

    fn update(&mut self, _inputs: AppInputs) {}

    fn update_with_context(&mut self, context: &mut AppContext<'_>) {
        if let Some(speed) = context.motor().electrical_speed() {
            let erpm = speed.as_revolutions_per_minute();
            self.erpm = vescpkg_rs::Rpm::from_revolutions_per_minute(erpm);
            context.outputs().publish_named(1, "motor.erpm", erpm);
            if self.settings.alert_mode == AlertMode::Enabled
                && erpm.abs() > f32::from(self.settings.erpm_alert)
            {
                context.outputs().notify_named(1, "motor.erpm-alert", erpm);
            }
        }

        if let Some(voltage) = context.battery().voltage() {
            let volts = voltage.as_volts();
            self.voltage = vescpkg_rs::Voltage::from_volts(volts);
            context.outputs().publish_named(2, "battery.voltage", volts);
            if let Some(filter) = self.voltage_filter.as_mut()
                && let Some(filtered) = filter.update(volts, context.clock().delta)
            {
                context
                    .outputs()
                    .publish_named(3, "battery.voltage_filtered", filtered);
                if self
                    .low_battery
                    .as_mut()
                    .is_some_and(|threshold| threshold.update(-filtered))
                {
                    context.outputs().notify_named(2, "battery.low", filtered);
                }
            }
        }

        if let Some(temperature) = context.motor().mosfet_temperature() {
            context.outputs().publish_named(
                4,
                "motor.mosfet_temp_c",
                temperature.as_degrees_celsius(),
            );
        }
    }

    fn on_message(&mut self, message: &[u8], reply: &mut AppDataReply<'_>) {
        let status = StatusReply {
            voltage: self.voltage,
            erpm: self.erpm,
        };
        let _ = MessageRouter::new(AppDataPacket::from_bytes(message), reply)
            .on::<GetStatus, StatusReply>(|_| Some(status))
            .on::<SetAlert, SetAlertReply>(|request| {
                let mut config = Preferences::default();
                config.alert_mode = request.mode;
                config.erpm_alert = request.erpm;
                let accepted = self.settings.replace(config).is_ok();
                Some(SetAlertReply { accepted })
            })
            .finish();
    }
}

#[cfg(test)]
mod tests {
    use super::{
        AlertMode, Dashboard, GetStatus, Preferences, SetAlert, SetAlertReply, StatusReply,
    };
    use vescpkg_rs::{
        AppReadings, AppSimulator, ElectricalSpeed, InputVoltage, MosfetTemperature, VescConfig,
        Voltage,
    };

    #[test]
    fn typed_readings_publish_named_outputs_alert_and_status() {
        let settings = Preferences {
            alert_mode: AlertMode::Enabled,
            erpm_alert: 1000,
            low_battery_cutoff: Voltage::from_volts(40.0),
            low_battery_warning: Voltage::from_volts(43.0),
        };
        let mut simulator = AppSimulator::<Dashboard>::with_settings(settings).unwrap();
        simulator.step_readings(
            25,
            AppReadings {
                electrical_speed: Some(ElectricalSpeed::from_revolutions_per_minute(2500.0)),
                battery_voltage: Some(InputVoltage::new(Voltage::from_volts(42.0))),
                mosfet_temperature: Some(MosfetTemperature::from_degrees_celsius(61.0)),
                ..Default::default()
            },
        );
        let outputs = simulator.outputs();
        assert_eq!(outputs.find_telemetry(1), Some(2500.0));
        assert_eq!(outputs.find_telemetry(2), Some(42.0));
        assert_eq!(outputs.find_telemetry(3), Some(42.0));
        assert_eq!(outputs.find_telemetry(4), Some(61.0));
        assert_eq!(outputs.telemetry_name(0), Some("motor.erpm"));
        assert_eq!(outputs.telemetry_name(1), Some("battery.voltage"));
        assert_eq!(outputs.telemetry_name(2), Some("battery.voltage_filtered"));
        assert_eq!(outputs.telemetry_name(3), Some("motor.mosfet_temp_c"));
        assert!(outputs.has_event(1));
        assert!(outputs.has_event(2));
        assert_eq!(
            simulator
                .send_message::<_, StatusReply>(&GetStatus {})
                .unwrap(),
            Some(StatusReply {
                voltage: Voltage::from_volts(42.0),
                erpm: vescpkg_rs::Rpm::from_revolutions_per_minute(2500.0),
            })
        );
    }

    #[test]
    fn set_alert_updates_settings_and_returns_acknowledgment() {
        let mut simulator = AppSimulator::<Dashboard>::new();
        assert_eq!(
            simulator
                .send_message::<_, SetAlertReply>(&SetAlert {
                    mode: AlertMode::Enabled,
                    erpm: 3000,
                })
                .unwrap(),
            Some(SetAlertReply { accepted: true })
        );
        assert_eq!(simulator.settings().erpm_alert, 3000);
        assert_eq!(simulator.settings().alert_mode, AlertMode::Enabled);
    }

    #[test]
    fn battery_thresholds_must_be_ordered() {
        let invalid = Preferences {
            low_battery_cutoff: Voltage::from_volts(43.0),
            low_battery_warning: Voltage::from_volts(43.0),
            ..Preferences::default()
        };
        assert_eq!(
            invalid.validate(),
            Err(vescpkg_rs::ConfigError::InvalidValue("low_battery_cutoff"))
        );
    }
}
