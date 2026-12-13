//! Typed, allocation-free readings and clock context for application updates.

use core::time::Duration;

use crate::{
    AppInputs, DutyCycle, ElectricalSpeed, GearRatio, ImuOrientation, InputCurrent, InputVoltage,
    MechanicalSpeed, MosfetTemperature, MotorPoleCount, MotorTemperature, Power, PpmSnapshot,
    RemoteInputSnapshot, TotalMotorCurrent, VehicleSpeed,
};

/// Typed firmware readings supplied to one application update.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct AppReadings {
    /// Motor electrical speed in electrical RPM.
    pub electrical_speed: Option<ElectricalSpeed>,
    /// Mechanical motor speed derived from electrical RPM and configured poles.
    pub mechanical_speed: Option<MechanicalSpeed>,
    /// Firmware calculated vehicle speed in meters per second.
    pub vehicle_speed: Option<VehicleSpeed>,
    /// Filtered total motor current in amperes.
    pub motor_current: Option<TotalMotorCurrent>,
    /// Filtered battery input current in amperes.
    pub battery_current: Option<InputCurrent>,
    /// Signed motor duty cycle.
    pub duty_cycle: Option<DutyCycle>,
    /// Filtered motor winding temperature.
    pub motor_temperature: Option<MotorTemperature>,
    /// Filtered MOSFET temperature.
    pub mosfet_temperature: Option<MosfetTemperature>,
    /// Filtered battery input voltage.
    pub battery_voltage: Option<InputVoltage>,
    /// Battery input power in watts, derived from measured current and voltage.
    pub battery_power: Option<Power>,
    /// IMU orientation when the IMU is ready.
    pub imu_orientation: Option<ImuOrientation>,
    /// Decoded remote-control snapshot, when the firmware API supports it.
    pub remote: Option<RemoteInputSnapshot>,
    /// Decoded PPM input and age, when the firmware API supports it.
    pub ppm: Option<PpmSnapshot>,
    /// Explicitly supplied ADC1 voltage; reading pins is never implicit.
    pub adc1: Option<crate::AdcVoltage>,
    /// Explicitly supplied ADC2 voltage; reading pins is never implicit.
    pub adc2: Option<crate::AdcVoltage>,
    /// Explicitly supplied BMS telemetry; the firmware SDK has no passive BMS reader.
    pub bms: Option<crate::BmsSample>,
}

impl AppReadings {
    /// Derive typed speed and voltage from legacy inputs and controller settings.
    #[must_use]
    pub fn from_inputs(inputs: AppInputs, settings: AppSettings) -> Self {
        let inputs = inputs.finite();
        let electrical_speed = inputs
            .erpm
            .map(ElectricalSpeed::from_revolutions_per_minute);
        let mechanical_speed = electrical_speed.and_then(|speed| {
            settings.motor_pole_count.map(|poles| {
                MechanicalSpeed::from_revolutions_per_minute(
                    speed.as_revolutions_per_minute() / (f32::from(poles.as_u16()) / 2.0),
                )
            })
        });
        let battery_voltage = inputs
            .input_voltage
            .map(|volts| InputVoltage::new(crate::Voltage::from_volts(volts)));
        Self {
            electrical_speed,
            mechanical_speed,
            battery_voltage,
            ..Self::default()
        }
    }
}

/// Relevant controller configuration copied for one update.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct AppSettings {
    /// Configured motor pole count.
    pub motor_pole_count: Option<MotorPoleCount>,
    /// Configured motor-to-wheel reduction ratio.
    pub gear_ratio: Option<GearRatio>,
    /// Configured wheel diameter in meters.
    pub wheel_diameter: Option<crate::Distance>,
}

/// Monotonic simulated or package-relative update clock.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct AppClock {
    /// Elapsed time since application updates began.
    pub elapsed: Duration,
    /// Number of scheduled update callbacks so far, starting at one.
    pub tick: u64,
}

/// Simulated or externally reported fault attached to one app update.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppFailure {
    /// One or more sensor readings are unavailable.
    SensorUnavailable,
    /// The simulated controller communication path failed.
    ControllerCommunication,
    /// The simulated settings storage operation failed.
    SettingsStorage,
}

impl AppClock {
    /// Construct a clock snapshot.
    #[must_use]
    pub const fn new(elapsed: Duration, tick: u64) -> Self {
        Self { elapsed, tick }
    }
}

/// Borrowed update context. Values are snapshots and outputs are bounded.
pub struct AppContext<'a> {
    inputs: AppInputs,
    readings: AppReadings,
    settings: AppSettings,
    clock: AppClock,
    failure: Option<AppFailure>,
    outputs: &'a mut super::AppOutputs,
}

impl<'a> AppContext<'a> {
    /// Construct a context from snapshots and a bounded output sink.
    #[must_use]
    pub const fn new(
        inputs: AppInputs,
        readings: AppReadings,
        settings: AppSettings,
        clock: AppClock,
        outputs: &'a mut super::AppOutputs,
    ) -> Self {
        Self::new_with_failure(inputs, readings, settings, clock, None, outputs)
    }

    /// Construct a context with one optional injected simulator failure.
    #[must_use]
    pub const fn new_with_failure(
        inputs: AppInputs,
        readings: AppReadings,
        settings: AppSettings,
        clock: AppClock,
        failure: Option<AppFailure>,
        outputs: &'a mut super::AppOutputs,
    ) -> Self {
        Self {
            inputs,
            readings,
            settings,
            clock,
            failure,
            outputs,
        }
    }
    /// Return the legacy input view.
    #[must_use]
    pub const fn inputs(&self) -> AppInputs {
        self.inputs
    }
    /// Return typed physical readings.
    #[must_use]
    pub const fn readings(&self) -> AppReadings {
        self.readings
    }
    /// Return copied controller settings.
    #[must_use]
    pub const fn settings(&self) -> AppSettings {
        self.settings
    }
    /// Return the elapsed update clock.
    #[must_use]
    pub const fn clock(&self) -> AppClock {
        self.clock
    }
    /// Return the fault injected for this update, if any.
    #[must_use]
    pub const fn failure(&self) -> Option<AppFailure> {
        self.failure
    }
    /// Borrow the output sink to emit events and telemetry.
    pub fn outputs(&mut self) -> &mut super::AppOutputs {
        self.outputs
    }
}

impl<'a> AppContext<'a> {
    pub(super) fn sample(
        firmware: crate::Firmware,
        presence: vescpkg_rs_sys::VescIfPresence,
        inputs: AppInputs,
        clock: AppClock,
        outputs: &'a mut super::AppOutputs,
    ) -> Self {
        let telemetry = firmware.telemetry();
        let has = |slot| presence.contains(slot);
        let input_readings = AppReadings::from_inputs(inputs, AppSettings::default());
        let electrical_speed = input_readings.electrical_speed;
        let vehicle_speed = has(vescpkg_rs_sys::VescIfAbi::MC_GET_SPEED)
            .then(|| telemetry.vehicle_speed())
            .filter(|speed| speed.speed().as_meters_per_second().is_finite());
        let motor_current = has(vescpkg_rs_sys::VescIfAbi::MC_GET_TOT_CURRENT_FILTERED)
            .then(|| telemetry.motor_current())
            .filter(|current| current.as_amps().is_finite());
        let battery_current = has(vescpkg_rs_sys::VescIfAbi::MC_GET_TOT_CURRENT_IN_FILTERED)
            .then(|| telemetry.battery_current())
            .filter(|current| current.as_amps().is_finite());
        let duty_cycle = has(vescpkg_rs_sys::VescIfAbi::MC_GET_DUTY_CYCLE_NOW)
            .then(|| telemetry.duty_cycle())
            .filter(|duty| duty.as_ratio().is_finite());
        let motor_temperature = has(vescpkg_rs_sys::VescIfAbi::MC_TEMP_MOTOR_FILTERED)
            .then(|| telemetry.motor_temperature())
            .filter(|temperature| temperature.as_degrees_celsius().is_finite());
        let mosfet_temperature = has(vescpkg_rs_sys::VescIfAbi::MC_TEMP_FET_FILTERED)
            .then(|| telemetry.mosfet_temperature())
            .filter(|temperature| temperature.as_degrees_celsius().is_finite());
        let battery_voltage = input_readings.battery_voltage;
        let imu_orientation = if has(vescpkg_rs_sys::VescIfAbi::IMU_STARTUP_DONE)
            && has(vescpkg_rs_sys::VescIfAbi::IMU_GET_QUATERNIONS)
        {
            let imu = firmware.imu();
            imu.is_ready().then(|| imu.orientation())
        } else {
            None
        };
        let inputs_capability = firmware.inputs();
        let remote = has(vescpkg_rs_sys::VescIfAbi::GET_REMOTE_STATE)
            .then(|| inputs_capability.remote().ok())
            .flatten();
        let ppm = inputs_capability.ppm().ok();
        let settings = firmware.settings();
        let motor_pole_count = has(vescpkg_rs_sys::VescIfAbi::GET_CFG_INT)
            .then(|| settings.motor_pole_count().ok())
            .flatten();
        let gear_ratio = has(vescpkg_rs_sys::VescIfAbi::GET_CFG_FLOAT)
            .then(|| settings.gear_ratio().ok())
            .flatten();
        let wheel_diameter = if has(vescpkg_rs_sys::VescIfAbi::GET_CFG_FLOAT) {
            let diameter = settings.wheel_diameter();
            (diameter.as_meters().is_finite() && diameter.as_meters() > 0.0).then_some(diameter)
        } else {
            None
        };
        let battery_power = battery_current
            .zip(battery_voltage)
            .and_then(|(current, voltage)| {
                let watts = current.as_amps() * voltage.as_volts();
                watts.is_finite().then(|| Power::from_watts(watts))
            });
        let app_settings = AppSettings {
            motor_pole_count,
            gear_ratio,
            wheel_diameter,
        };
        let base_readings = AppReadings::from_inputs(inputs, app_settings);
        let mechanical_speed = base_readings.mechanical_speed;
        Self::new(
            inputs,
            AppReadings {
                electrical_speed,
                mechanical_speed,
                vehicle_speed,
                motor_current,
                battery_current,
                duty_cycle,
                motor_temperature,
                mosfet_temperature,
                battery_voltage,
                battery_power,
                imu_orientation,
                remote,
                ppm,
                ..AppReadings::default()
            },
            AppSettings {
                motor_pole_count,
                gear_ratio,
                wheel_diameter,
            },
            clock,
            outputs,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{AppEvent, AppTelemetry, VescApp};

    #[test]
    fn electrical_rpm_converts_to_signed_motor_rpm_and_requires_measured_inputs() {
        for (poles, electrical_rpm, expected_mechanical_rpm) in [
            (2, -900.0, -900.0),
            (14, 6_300.0, 900.0),
            (30, -13_500.0, -900.0),
            (14, 0.0, 0.0),
        ] {
            let settings = AppSettings {
                motor_pole_count: Some(MotorPoleCount::try_new(poles).unwrap()),
                ..AppSettings::default()
            };
            let inputs = AppInputs {
                erpm: Some(electrical_rpm),
                input_voltage: Some(f32::NAN),
                pitch_radians: None,
            };
            let readings = AppReadings::from_inputs(inputs, settings);
            assert_f32_eq!(
                readings
                    .electrical_speed
                    .unwrap()
                    .as_revolutions_per_minute(),
                electrical_rpm
            );
            assert_f32_eq!(
                readings
                    .mechanical_speed
                    .unwrap()
                    .as_revolutions_per_minute(),
                expected_mechanical_rpm
            );
            assert_eq!(readings.vehicle_speed, None);
            assert_eq!(readings.battery_voltage, None);
            assert_eq!(
                AppReadings::from_inputs(inputs, AppSettings::default()).mechanical_speed,
                None
            );
        }

        let wheel_only = AppSettings {
            wheel_diameter: Some(crate::Distance::from_meters(0.7)),
            ..AppSettings::default()
        };
        let no_erpm = AppReadings::from_inputs(
            AppInputs {
                input_voltage: None,
                ..AppInputs::default()
            },
            wheel_only,
        );
        assert_eq!(no_erpm.electrical_speed, None);
        assert_eq!(no_erpm.mechanical_speed, None);
        assert_eq!(no_erpm.vehicle_speed, None);
        assert_eq!(no_erpm.battery_voltage, None);
    }

    #[test]
    fn app_context_preserves_missing_and_zero_readings() {
        let mut outputs = super::super::AppOutputs::new();
        let readings = AppReadings {
            electrical_speed: Some(ElectricalSpeed::from_revolutions_per_minute(0.0)),
            ..AppReadings::default()
        };
        let context = AppContext::new(
            AppInputs::default(),
            readings,
            AppSettings::default(),
            AppClock::new(Duration::from_millis(25), 3),
            &mut outputs,
        );
        assert_eq!(
            context
                .readings()
                .electrical_speed
                .unwrap()
                .as_revolutions_per_minute(),
            0.0
        );
        assert_eq!(context.readings().motor_current, None);
        assert_eq!(context.clock(), AppClock::new(Duration::from_millis(25), 3));
    }

    #[test]
    fn app_outputs_are_bounded_and_reject_nonfinite_values() {
        let mut outputs = super::super::AppOutputs::new();
        for index in 0..5 {
            outputs.emit_event(AppEvent {
                code: index,
                value: f32::from(index),
            });
        }
        outputs.record_telemetry(AppTelemetry {
            key: 1,
            value: f32::NAN,
        });
        assert_eq!(outputs.events().len(), super::super::APP_OUTPUT_CAPACITY);
        assert_eq!(outputs.dropped_events(), 1);
        assert!(outputs.telemetry().is_empty());
        assert_eq!(outputs.dropped_telemetry(), 1);
    }

    #[test]
    fn default_context_callback_keeps_legacy_update_behavior() {
        struct LegacyApp(Option<f32>);
        impl VescApp for LegacyApp {
            fn start() -> Self {
                Self(None)
            }
            fn update(&mut self, inputs: AppInputs) {
                self.0 = inputs.erpm;
            }
        }
        let mut app = LegacyApp::start();
        let mut outputs = super::super::AppOutputs::new();
        let mut context = AppContext::new(
            AppInputs {
                erpm: Some(0.0),
                ..AppInputs::default()
            },
            AppReadings::default(),
            AppSettings::default(),
            AppClock::default(),
            &mut outputs,
        );
        app.update_with_context(&mut context);
        assert_eq!(app.0, Some(0.0));
    }
}
