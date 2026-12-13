use vescpkg_rs::{AppContext, AppDataReply, AppInputs, AppTelemetry};

#[derive(vescpkg_rs::VescConfig)]
#[vesc(preview = true)]
pub struct Preferences {
    #[vesc(
        default = 1,
        min = 0,
        max = 60000,
        label = "ERPM threshold",
        unit = "ERPM"
    )]
    pub threshold: u16,
}

/// Reports whether the latest motor speed is above the configured threshold.
pub struct Monitor {
    pub(crate) settings: vescpkg_rs::Settings<Preferences>,
    status: ThresholdStatus,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ThresholdStatus {
    Unknown,
    AtOrBelow,
    Above,
}

impl vescpkg_rs::VescApp for Monitor {
    const UPDATE_INTERVAL_MS: u16 = 100;

    fn start() -> Self {
        Self {
            settings: Default::default(),
            status: ThresholdStatus::Unknown,
        }
    }

    fn update(&mut self, inputs: AppInputs) {
        self.status = match inputs.erpm {
            Some(erpm) if erpm.abs() > f32::from(self.settings.threshold) => ThresholdStatus::Above,
            Some(_) => ThresholdStatus::AtOrBelow,
            None => ThresholdStatus::Unknown,
        };
    }

    fn update_with_context(&mut self, context: &mut AppContext<'_>) {
        let inputs = context.inputs();
        self.update(inputs);
        if let Some(erpm) = inputs.erpm {
            context.outputs().record_telemetry(AppTelemetry {
                key: 1,
                value: erpm,
            });
        }
    }

    fn on_message(&mut self, message: &[u8], reply: &mut AppDataReply<'_>) {
        if message == b"status" {
            let _ = match self.status {
                ThresholdStatus::Unknown => reply.write(b"unknown"),
                ThresholdStatus::AtOrBelow => reply.write(b"at or below threshold"),
                ThresholdStatus::Above => reply.write(b"above threshold"),
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Monitor, Preferences};
    use vescpkg_rs::{AppInputs, AppSimulator};

    #[test]
    fn compares_the_absolute_sample_with_the_configured_threshold() {
        let mut app = AppSimulator::<Monitor>::new();
        let mut preferences = Preferences::default();
        preferences.threshold = 1000;
        app.configure(preferences).unwrap();
        for (erpm, expected) in [
            (Some(900.0), "at or below threshold"),
            (Some(-1000.0), "at or below threshold"),
            (Some(1200.0), "above threshold"),
            (Some(-1200.0), "above threshold"),
            (None, "unknown"),
        ] {
            app.step(AppInputs {
                erpm,
                ..Default::default()
            });
            assert_eq!(app.message(b"status"), Some(expected.as_bytes()));
        }
    }

    #[test]
    fn serialized_settings_record_survives_an_app_restart() {
        let mut simulator = AppSimulator::<Monitor>::new();
        let mut preferences = Preferences::default();
        preferences.threshold = 2500;
        simulator.configure(preferences).unwrap();
        let record = simulator.settings_record();
        let restarted = AppSimulator::<Monitor>::with_settings_record(&record).unwrap();
        assert_eq!(restarted.settings().threshold, 2500);
        assert_eq!(restarted.settings().as_bytes(), record.as_bytes());
    }
}
