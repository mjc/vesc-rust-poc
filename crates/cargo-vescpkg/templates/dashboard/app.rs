#[vescpkg_rs::package(library)]
pub mod package {
    use core::time::Duration;

    use vescpkg_rs::{
        ElectricalSpeed, EventQueue, LowPassFilter, MosfetTemperature, Reading, ReadingExt, Rpm,
        Update, VescInputs, Voltage,
    };

    #[choice]
    #[repr(u8)]
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum AlertMode {
        #[label("Disabled")]
        Disabled = 0,
        #[label("Enabled")]
        #[default]
        Enabled = 1,
    }

    #[settings(preview = true, check = Self::check_thresholds)]
    #[derive(Clone)]
    pub struct Preferences {
        #[setting(
            default = 1,
            choices = "Disabled:0,Enabled:1",
            choice,
            label = "ERPM alert"
        )]
        pub alert_mode: AlertMode,
        #[setting(
            default = 2000,
            min = 0,
            max = 60000,
            step = 100,
            label = "ERPM threshold",
            unit = "ERPM"
        )]
        pub erpm_alert: u16,
        #[setting(
            default = 40.0,
            min = 20.0,
            max = 90.0,
            step = 0.5,
            decimals = 1,
            label = "Low battery cutoff"
        )]
        pub low_battery_cutoff: Voltage,
        #[setting(
            default = 43.0,
            min = 20.0,
            max = 90.0,
            step = 0.5,
            decimals = 1,
            label = "Low battery warning"
        )]
        pub low_battery_warning: Voltage,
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

    #[derive(VescInputs)]
    pub struct Signals {
        pub erpm: Reading<ElectricalSpeed>,
        pub voltage: Reading<Voltage>,
        pub mosfet_temp: Reading<MosfetTemperature>,
    }

    #[telemetry]
    pub struct Live {
        #[metric(id = 1, name = "motor.erpm")]
        pub erpm: ElectricalSpeed,
        #[metric(id = 2, name = "battery.voltage")]
        pub voltage: Voltage,
        #[metric(id = 3, name = "battery.voltage_filtered")]
        pub filtered_voltage: Voltage,
        #[metric(id = 4, name = "motor.mosfet_temp_c")]
        pub mosfet_temp: MosfetTemperature,
    }

    #[events(capacity = 8)]
    pub enum Alert {
        #[event(id = 1, name = "motor.erpm-alert")]
        SpeedExceeded(ElectricalSpeed),
        #[event(id = 2, name = "battery.low")]
        LowBattery(Voltage),
    }

    #[request(id = 0x4101, reply = StatusReply)]
    #[derive(Debug, PartialEq)]
    pub struct GetStatus {}

    #[message(id = 0x4102)]
    #[derive(Debug, PartialEq)]
    pub struct StatusReply {
        pub voltage: Voltage,
        pub erpm: Rpm,
    }

    #[request(id = 0x4103, reply = SetAlertReply)]
    #[derive(Debug, PartialEq)]
    pub struct SetAlert {
        #[field(choice)]
        pub mode: AlertMode,
        #[field(min = 0, max = 60000)]
        pub erpm: u16,
    }

    #[message(id = 0x4104)]
    #[derive(Debug, PartialEq)]
    pub struct SetAlertReply {
        pub accepted: bool,
    }

    #[state(init = Dashboard::new)]
    pub struct Dashboard {
        last_voltage: Option<Voltage>,
        last_erpm: Option<Rpm>,
        voltage_filter: Option<LowPassFilter>,
        low_battery_active: bool,
    }

    impl Dashboard {
        fn new() -> Self {
            Self {
                last_voltage: None,
                last_erpm: None,
                voltage_filter: LowPassFilter::from_time_constant(Duration::from_millis(200)).ok(),
                low_battery_active: false,
            }
        }
    }

    #[periodic(ms = 100)]
    fn update(
        state: &mut Dashboard,
        signals: &Signals,
        cx: &mut Update<'_, Preferences, Live, EventQueue<Alert, 8>>,
    ) {
        if let Some(speed) = signals.erpm.value() {
            let erpm = speed.as_revolutions_per_minute();
            state.last_erpm = Some(Rpm::from_revolutions_per_minute(erpm));
            cx.telemetry().erpm.set(speed);
            if cx.settings().alert_mode == AlertMode::Enabled
                && erpm.abs() > f32::from(cx.settings().erpm_alert)
            {
                let _ = cx.emit(Alert::SpeedExceeded(speed));
            }
        }

        if let Some(voltage) = signals.voltage.value() {
            state.last_voltage = Some(voltage);
            cx.telemetry().voltage.set(voltage);
            if let Some(filtered) = state
                .voltage_filter
                .as_mut()
                .and_then(|filter| filter.update(voltage.as_volts(), cx.tick().delta))
            {
                let filtered = Voltage::from_volts(filtered);
                cx.telemetry().filtered_voltage.set(filtered);
                if filtered.as_volts() <= cx.settings().low_battery_cutoff.as_volts() {
                    state.low_battery_active = true;
                } else if filtered.as_volts() >= cx.settings().low_battery_warning.as_volts() {
                    state.low_battery_active = false;
                }
                if state.low_battery_active {
                    let _ = cx.emit(Alert::LowBattery(filtered));
                }
            }
        }

        if let Some(temperature) = signals.mosfet_temp.value() {
            cx.telemetry().mosfet_temp.set(temperature);
        }
    }

    #[handle]
    fn get_status(state: &Dashboard, _request: GetStatus) -> Option<StatusReply> {
        state
            .last_voltage
            .zip(state.last_erpm)
            .map(|(voltage, erpm)| StatusReply { voltage, erpm })
    }

    #[handle]
    fn set_alert(
        settings: &mut vescpkg_rs::Settings<Preferences>,
        request: SetAlert,
    ) -> SetAlertReply {
        let accepted = settings
            .edit(|candidate| {
                candidate.alert_mode = request.mode;
                candidate.erpm_alert = request.erpm;
            })
            .is_ok();
        SetAlertReply { accepted }
    }

    #[cfg(test)]
    mod tests {
        use super::{AlertMode, GetStatus, Preferences, SetAlert, SetAlertReply, StatusReply};
        use vescpkg_rs::{
            AppReadings, AppSimulator, ElectricalSpeed, InputVoltage, MosfetTemperature,
            VescConfig, Voltage,
        };

        #[test]
        fn typed_readings_publish_named_outputs_alert_and_status() {
            let settings = Preferences {
                alert_mode: AlertMode::Enabled,
                erpm_alert: 1000,
                low_battery_cutoff: Voltage::from_volts(40.0),
                low_battery_warning: Voltage::from_volts(43.0),
            };
            let mut simulator = AppSimulator::<super::App>::with_settings(settings).unwrap();
            simulator.step_readings(
                25,
                AppReadings {
                    electrical_speed: Some(ElectricalSpeed::from_revolutions_per_minute(2500.0)),
                    battery_voltage: Some(InputVoltage::new(Voltage::from_volts(39.5))),
                    mosfet_temperature: Some(MosfetTemperature::from_degrees_celsius(61.0)),
                    ..Default::default()
                },
            );
            let outputs = simulator.outputs();
            assert_eq!(outputs.find_telemetry(1), Some(2500.0));
            assert_eq!(outputs.find_telemetry(2), Some(39.5));
            assert_eq!(outputs.find_telemetry(3), Some(39.5));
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
                    voltage: Voltage::from_volts(39.5),
                    erpm: vescpkg_rs::Rpm::from_revolutions_per_minute(2500.0),
                })
            );
        }

        #[test]
        fn set_alert_updates_settings_and_returns_acknowledgment() {
            let mut simulator = AppSimulator::<super::App>::new();
            assert_eq!(
                simulator
                    .send_message::<_, SetAlertReply>(&SetAlert {
                        mode: AlertMode::Enabled,
                        erpm: 3000
                    })
                    .unwrap(),
                Some(SetAlertReply { accepted: true })
            );
            assert_eq!(simulator.settings().erpm_alert, 3000);
            assert_eq!(simulator.settings().alert_mode, AlertMode::Enabled);
        }

        #[test]
        fn get_status_is_silent_before_valid_samples() {
            let mut simulator = AppSimulator::<super::App>::new();
            assert_eq!(
                simulator
                    .send_message::<_, StatusReply>(&GetStatus {})
                    .unwrap(),
                None
            );
        }

        #[test]
        fn set_alert_preserves_custom_battery_thresholds() {
            let settings = Preferences {
                low_battery_cutoff: Voltage::from_volts(38.0),
                low_battery_warning: Voltage::from_volts(41.0),
                ..Preferences::default()
            };
            let mut simulator = AppSimulator::<super::App>::with_settings(settings).unwrap();
            assert_eq!(
                simulator
                    .send_message::<_, SetAlertReply>(&SetAlert {
                        mode: AlertMode::Enabled,
                        erpm: 3000
                    })
                    .unwrap(),
                Some(SetAlertReply { accepted: true })
            );
            assert_eq!(
                simulator.settings().low_battery_cutoff,
                Voltage::from_volts(38.0)
            );
            assert_eq!(
                simulator.settings().low_battery_warning,
                Voltage::from_volts(41.0)
            );
        }

        #[test]
        fn low_battery_alarm_follows_configured_cutoff_and_warning() {
            let settings = Preferences {
                low_battery_cutoff: Voltage::from_volts(38.0),
                low_battery_warning: Voltage::from_volts(41.0),
                ..Preferences::default()
            };
            let mut simulator = AppSimulator::<super::App>::with_settings(settings).unwrap();
            let sample = |volts| AppReadings {
                battery_voltage: Some(InputVoltage::new(Voltage::from_volts(volts))),
                ..Default::default()
            };
            simulator.step_readings(0, sample(39.0));
            assert!(!simulator.outputs().has_event(2));
            simulator.step_readings(500, sample(39.5));
            assert!(!simulator.outputs().has_event(2));
            simulator.step_readings(2500, sample(37.0));
            assert!(simulator.outputs().has_event(2));
            simulator.step_readings(2600, sample(39.5));
            assert!(simulator.outputs().has_event(2));
            simulator.step_readings(6000, sample(42.5));
            assert!(!simulator.outputs().has_event(2));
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
}

#[allow(unused_imports)]
pub use package::*;

#[cfg(not(target_arch = "arm"))]
pub fn host_main() -> std::process::ExitCode {
    match package::run_tooling_cli() {
        Ok(true) => std::process::ExitCode::SUCCESS,
        Ok(false) => package::host_main(),
        Err(error) => {
            eprintln!("{error}");
            std::process::ExitCode::from(2)
        }
    }
}
