use vescpkg_rs::{
    AppContext, AppDataPacket, AppDataReply, AppInputs, MessageRouter, VescApp, VescChoice,
    VescMessage,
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
#[vesc(preview = true)]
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
}

impl VescApp for Dashboard {
    const USES_TYPED_CONTEXT: bool = true;

    fn start() -> Self {
        Self {
            settings: Default::default(),
            voltage: vescpkg_rs::Voltage::from_volts(0.0),
            erpm: vescpkg_rs::Rpm::from_revolutions_per_minute(0.0),
        }
    }

    fn update(&mut self, _inputs: AppInputs) {}

    fn update_with_context(&mut self, context: &mut AppContext<'_>) {
        if let Some(speed) = context.motor().electrical_speed() {
            let erpm = speed.as_revolutions_per_minute();
            self.erpm = vescpkg_rs::Rpm::from_revolutions_per_minute(erpm);
            // Use record_telemetry when a stable display name is not needed.
            context.outputs().publish_named(1, "motor.erpm", erpm);
            if self.settings.alert_mode == AlertMode::Enabled
                && erpm.abs() > f32::from(self.settings.erpm_alert)
            {
                context.outputs().notify_named(1, "motor.erpm-alert", erpm);
            }
        }
        if let Some(voltage) = context.battery().voltage() {
            self.voltage = vescpkg_rs::Voltage::from_volts(voltage.as_volts());
            context
                .outputs()
                .publish_named(2, "battery.voltage", voltage.as_volts());
        }

        let _elapsed = context.clock().elapsed;
        let _delta = context.clock().delta;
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
    use vescpkg_rs::{AppReadings, AppSimulator, ElectricalSpeed, InputVoltage, Voltage};

    #[test]
    fn typed_readings_publish_named_outputs_and_status() {
        let settings = Preferences {
            alert_mode: AlertMode::Enabled,
            erpm_alert: 1000,
        };
        let mut simulator = AppSimulator::<Dashboard>::with_settings(settings).unwrap();
        simulator.step_readings(
            25,
            AppReadings {
                electrical_speed: Some(ElectricalSpeed::from_revolutions_per_minute(1800.0)),
                battery_voltage: Some(InputVoltage::new(Voltage::from_volts(48.0))),
                ..Default::default()
            },
        );
        assert_eq!(simulator.outputs().find_telemetry(1), Some(1800.0));
        assert!(simulator.outputs().has_event(1));
        assert_eq!(
            simulator
                .send_message::<_, StatusReply>(&GetStatus {})
                .unwrap(),
            Some(StatusReply {
                voltage: Voltage::from_volts(48.0),
                erpm: vescpkg_rs::Rpm::from_revolutions_per_minute(1800.0),
            })
        );
    }

    #[test]
    fn typed_message_updates_settings_and_returns_acknowledgment() {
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
}
