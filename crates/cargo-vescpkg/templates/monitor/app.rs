#[vescpkg_rs::package(library)]
pub mod package {
    use vescpkg_rs::{
        AppDataReply, ElectricalSpeed, Reading, ReadingExt, TelemetryFlush, Update, VescInputs,
    };

    #[settings(preview = true)]
    pub struct Preferences {
        #[setting(
            default = 1,
            min = 0,
            max = 60000,
            label = "ERPM threshold",
            unit = "ERPM"
        )]
        pub threshold: u16,
    }

    #[derive(VescInputs)]
    pub struct Signals {
        pub erpm: Reading<ElectricalSpeed>,
    }

    #[telemetry]
    pub struct Live {
        #[metric(id = 1, name = "motor.erpm")]
        pub erpm: ElectricalSpeed,
    }

    #[derive(Clone, Copy, Default)]
    pub enum ThresholdStatus {
        #[default]
        Unknown,
        AtOrBelow,
        Above,
    }

    #[state]
    #[derive(Default)]
    pub struct Monitor {
        status: ThresholdStatus,
    }

    #[periodic(ms = 100)]
    fn update(state: &mut Monitor, signals: &Signals, cx: &mut Update<'_, Preferences, Live, ()>) {
        state.status = match signals.erpm.value() {
            Some(speed)
                if speed.as_revolutions_per_minute().abs() > f32::from(cx.settings().threshold) =>
            {
                ThresholdStatus::Above
            }
            Some(_) => ThresholdStatus::AtOrBelow,
            None => ThresholdStatus::Unknown,
        };
        if let Some(speed) = signals.erpm.value() {
            cx.telemetry().erpm.set(speed);
        }
    }

    #[raw_request]
    fn on_message(state: &Monitor, message: &[u8], reply: &mut AppDataReply<'_>) {
        if message == b"status" {
            let response = match state.status {
                ThresholdStatus::Unknown => b"unknown".as_slice(),
                ThresholdStatus::AtOrBelow => b"at or below threshold".as_slice(),
                ThresholdStatus::Above => b"above threshold".as_slice(),
            };
            let _ = reply.write(response);
        }
    }

    #[cfg(test)]
    mod tests {
        use super::Preferences;
        use vescpkg_rs::{AppInputs, AppSimulator};

        #[test]
        fn compares_the_absolute_sample_with_the_configured_threshold() {
            let mut app = AppSimulator::<super::App>::new();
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
            let mut simulator = AppSimulator::<super::App>::new();
            let mut preferences = Preferences::default();
            preferences.threshold = 2500;
            simulator.configure(preferences).unwrap();
            let record = simulator.settings_record();
            let restarted = AppSimulator::<super::App>::with_settings_record(&record).unwrap();
            assert_eq!(restarted.settings().threshold, 2500);
            assert_eq!(restarted.settings().as_bytes(), record.as_bytes());
        }
    }
}

#[allow(unused_imports)]
pub use package::*;
