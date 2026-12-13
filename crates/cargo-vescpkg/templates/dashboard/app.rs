use vescpkg_rs::{
    AppContext, AppDataPacket, AppDataReply, AppEvent, AppInputs, AppTelemetry, VescApp,
    VescMessage, dispatch_typed_message,
};

#[derive(vescpkg_rs::VescConfig)]
#[vesc(preview = true)]
pub struct Preferences {
    #[vesc(
        default = 2000,
        min = 0,
        max = 60000,
        label = "ERPM alert",
        unit = "ERPM"
    )]
    pub erpm_alert: u16,
}

#[derive(Debug, PartialEq, VescMessage)]
#[vesc_message(id = 0x4101)]
pub struct SetAlert {
    #[vesc_message(min = 0, max = 60000)]
    pub erpm: u16,
}

#[derive(Debug, PartialEq, VescMessage)]
#[vesc_message(id = 0x4102)]
pub struct SetAlertReply {
    pub accepted: bool,
}

pub struct Dashboard {
    pub(crate) settings: vescpkg_rs::Settings<Preferences>,
}

impl VescApp for Dashboard {
    const USES_TYPED_CONTEXT: bool = true;

    fn start() -> Self {
        Self {
            settings: Default::default(),
        }
    }

    fn update(&mut self, _inputs: AppInputs) {}

    fn update_with_context(&mut self, context: &mut AppContext<'_>) {
        if let Some(speed) = context.readings().electrical_speed {
            let erpm = speed.as_revolutions_per_minute();
            context.outputs().record_telemetry(AppTelemetry {
                key: 1,
                value: erpm,
            });
            if erpm.abs() > f32::from(self.settings.erpm_alert) {
                context.outputs().emit_event(AppEvent {
                    code: 1,
                    value: erpm,
                });
            }
        }
        if let Some(voltage) = context.readings().battery_voltage {
            context.outputs().record_telemetry(AppTelemetry {
                key: 2,
                value: voltage.as_volts(),
            });
        }
    }

    fn on_message(&mut self, message: &[u8], reply: &mut AppDataReply<'_>) {
        let result = dispatch_typed_message::<SetAlert, SetAlertReply>(
            AppDataPacket::from_bytes(message),
            reply,
            |request| {
                let mut config = Preferences::default();
                config.erpm_alert = request.erpm;
                let accepted = self.settings.replace(config).is_ok();
                Some(SetAlertReply { accepted })
            },
        );
        let _ = result;
    }
}

#[cfg(test)]
mod tests {
    use super::{Dashboard, Preferences, SetAlert, SetAlertReply};
    use vescpkg_rs::{
        AppInputs, AppReadings, AppSimulator, ElectricalSpeed, InputVoltage, VescMessage, Voltage,
    };

    #[test]
    fn typed_samples_produce_bounded_dashboard_outputs() {
        let mut simulator = AppSimulator::<Dashboard>::new();
        let mut preferences = Preferences::default();
        preferences.erpm_alert = 1000;
        simulator.configure(preferences).unwrap();
        simulator.set_inputs(AppInputs {
            erpm: Some(1800.0),
            input_voltage: Some(48.0),
            ..Default::default()
        });
        simulator.set_readings(AppReadings {
            electrical_speed: Some(ElectricalSpeed::from_revolutions_per_minute(1800.0)),
            battery_voltage: Some(InputVoltage::new(Voltage::from_volts(48.0))),
            ..Default::default()
        });
        simulator.step_at(25, simulator_inputs(1800.0));
        let output = simulator.outputs();
        assert_eq!(output.events().len(), 1);
        assert_eq!(output.events()[0].code, 1);
        assert_eq!(output.telemetry().len(), 2);
        assert_eq!(output.telemetry()[1].value, 48.0);
    }

    #[test]
    fn typed_message_updates_settings_and_returns_acknowledgment() {
        let mut simulator = AppSimulator::<Dashboard>::new();
        let mut request = [0; SetAlert::LEN];
        SetAlert { erpm: 3000 }.encode(&mut request).unwrap();
        let response = simulator.message(&request).unwrap();
        assert_eq!(
            SetAlertReply::decode(response).unwrap(),
            SetAlertReply { accepted: true }
        );
        assert_eq!(simulator.settings().erpm_alert, 3000);
    }

    fn simulator_inputs(erpm: f32) -> AppInputs {
        AppInputs {
            erpm: Some(erpm),
            input_voltage: Some(48.0),
            ..Default::default()
        }
    }
}
