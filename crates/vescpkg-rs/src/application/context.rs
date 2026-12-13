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
    /// Estimated battery charge level.
    pub battery_level: Option<crate::BatteryLevel>,
    /// Absolute trip distance.
    pub trip_distance: Option<crate::TripDistance>,
    /// Stored cumulative odometer distance.
    pub odometer: Option<crate::OdometerMeters>,
    /// Discharged amp-hours.
    pub amp_hours_discharged: Option<crate::AmpHoursDischarged>,
    /// Charged amp-hours.
    pub amp_hours_charged: Option<crate::AmpHoursCharged>,
    /// Discharged watt-hours.
    pub watt_hours_discharged: Option<crate::WattHoursDischarged>,
    /// Charged watt-hours.
    pub watt_hours_charged: Option<crate::WattHoursCharged>,
    /// Active firmware motor fault.
    pub firmware_fault: Option<crate::FirmwareFault>,
    /// Body-frame IMU acceleration.
    pub imu_acceleration: Option<crate::ImuAcceleration>,
    /// Body-frame IMU angular rate.
    pub imu_gyro: Option<crate::ImuAngularRate>,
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
    /// Time since the preceding application update.
    pub delta: Duration,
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
        Self {
            elapsed,
            delta: Duration::ZERO,
            tick,
        }
    }

    /// Construct a clock snapshot with elapsed and per-update durations.
    #[must_use]
    pub const fn with_delta(elapsed: Duration, delta: Duration, tick: u64) -> Self {
        Self {
            elapsed,
            delta,
            tick,
        }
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

    /// Return grouped motor readings.
    #[must_use]
    pub const fn motor(&self) -> MotorView {
        MotorView {
            readings: self.readings,
        }
    }
    /// Return grouped battery readings.
    #[must_use]
    pub const fn battery(&self) -> BatteryView {
        BatteryView {
            readings: self.readings,
        }
    }
    /// Return grouped IMU readings.
    #[must_use]
    pub const fn imu(&self) -> ImuView {
        ImuView {
            readings: self.readings,
        }
    }
    /// Return grouped controller settings.
    #[must_use]
    pub const fn controller(&self) -> ControllerView {
        ControllerView {
            settings: self.settings,
        }
    }
    /// Return grouped control inputs.
    #[must_use]
    pub const fn control_inputs(&self) -> ControlInputsView {
        ControlInputsView {
            readings: self.readings,
        }
    }
}

/// Zero-cost grouped access to motor readings.
#[derive(Debug, Clone, Copy)]
pub struct MotorView {
    readings: AppReadings,
}
impl MotorView {
    /// Electrical motor speed.
    #[must_use]
    pub const fn electrical_speed(self) -> Option<ElectricalSpeed> {
        self.readings.electrical_speed
    }
    /// Mechanical motor speed.
    #[must_use]
    pub const fn mechanical_speed(self) -> Option<MechanicalSpeed> {
        self.readings.mechanical_speed
    }
    /// Vehicle speed.
    #[must_use]
    pub const fn vehicle_speed(self) -> Option<VehicleSpeed> {
        self.readings.vehicle_speed
    }
    /// Total motor current.
    #[must_use]
    pub const fn current(self) -> Option<TotalMotorCurrent> {
        self.readings.motor_current
    }
    /// Motor duty cycle.
    #[must_use]
    pub const fn duty_cycle(self) -> Option<DutyCycle> {
        self.readings.duty_cycle
    }
    /// Motor winding temperature.
    #[must_use]
    pub const fn temperature(self) -> Option<MotorTemperature> {
        self.readings.motor_temperature
    }
    /// MOSFET temperature.
    #[must_use]
    pub const fn mosfet_temperature(self) -> Option<MosfetTemperature> {
        self.readings.mosfet_temperature
    }
    /// Absolute trip distance.
    #[must_use]
    pub const fn trip_distance(self) -> Option<crate::TripDistance> {
        self.readings.trip_distance
    }
    /// Stored odometer distance.
    #[must_use]
    pub const fn odometer(self) -> Option<crate::OdometerMeters> {
        self.readings.odometer
    }
    /// Active firmware fault.
    #[must_use]
    pub const fn fault(self) -> Option<crate::FirmwareFault> {
        self.readings.firmware_fault
    }
}

/// Zero-cost grouped access to battery readings.
#[derive(Debug, Clone, Copy)]
pub struct BatteryView {
    readings: AppReadings,
}
impl BatteryView {
    /// Battery voltage.
    #[must_use]
    pub const fn voltage(self) -> Option<InputVoltage> {
        self.readings.battery_voltage
    }
    /// Battery current.
    #[must_use]
    pub const fn current(self) -> Option<InputCurrent> {
        self.readings.battery_current
    }
    /// Battery input power.
    #[must_use]
    pub const fn power(self) -> Option<Power> {
        self.readings.battery_power
    }
    /// Estimated battery charge level.
    #[must_use]
    pub const fn level(self) -> Option<crate::BatteryLevel> {
        self.readings.battery_level
    }
    /// Discharged amp-hours.
    #[must_use]
    pub const fn amp_hours_discharged(self) -> Option<crate::AmpHoursDischarged> {
        self.readings.amp_hours_discharged
    }
    /// Charged amp-hours.
    #[must_use]
    pub const fn amp_hours_charged(self) -> Option<crate::AmpHoursCharged> {
        self.readings.amp_hours_charged
    }
    /// Discharged watt-hours.
    #[must_use]
    pub const fn watt_hours_discharged(self) -> Option<crate::WattHoursDischarged> {
        self.readings.watt_hours_discharged
    }
    /// Charged watt-hours.
    #[must_use]
    pub const fn watt_hours_charged(self) -> Option<crate::WattHoursCharged> {
        self.readings.watt_hours_charged
    }
}

/// Zero-cost grouped access to IMU readings.
#[derive(Debug, Clone, Copy)]
pub struct ImuView {
    readings: AppReadings,
}
impl ImuView {
    /// IMU orientation.
    #[must_use]
    pub const fn orientation(self) -> Option<ImuOrientation> {
        self.readings.imu_orientation
    }
    /// Euler pitch, when math support is enabled and orientation is available.
    #[cfg(feature = "math")]
    #[must_use]
    pub fn pitch(self) -> Option<crate::Angle> {
        self.orientation().map(ImuOrientation::pitch)
    }
    /// Euler roll, when math support is enabled and orientation is available.
    #[cfg(feature = "math")]
    #[must_use]
    pub fn roll(self) -> Option<crate::Angle> {
        self.orientation().map(ImuOrientation::roll)
    }
    /// Euler yaw derived from orientation, when math support is enabled.
    #[cfg(feature = "math")]
    #[must_use]
    pub fn yaw(self) -> Option<crate::Angle> {
        self.orientation().and_then(|orientation| {
            let [w, x, y, z] = orientation.quaternion().normalized_wxyz()?;
            Some(crate::Angle::from_radians(crate::atan2(
                2.0 * (w * z + x * y),
                1.0 - 2.0 * (y * y + z * z),
            )))
        })
    }
    /// Body-frame acceleration.
    #[must_use]
    pub const fn acceleration(self) -> Option<crate::ImuAcceleration> {
        self.readings.imu_acceleration
    }
    /// Body-frame angular rate.
    #[must_use]
    pub const fn gyro(self) -> Option<crate::ImuAngularRate> {
        self.readings.imu_gyro
    }
}

/// Zero-cost grouped access to controller configuration.
#[derive(Debug, Clone, Copy)]
pub struct ControllerView {
    settings: AppSettings,
}
impl ControllerView {
    /// Configured motor pole count.
    #[must_use]
    pub const fn motor_pole_count(self) -> Option<MotorPoleCount> {
        self.settings.motor_pole_count
    }
    /// Configured motor-to-wheel reduction ratio.
    #[must_use]
    pub const fn gear_ratio(self) -> Option<GearRatio> {
        self.settings.gear_ratio
    }
    /// Configured wheel diameter.
    #[must_use]
    pub const fn wheel_diameter(self) -> Option<crate::Distance> {
        self.settings.wheel_diameter
    }
}

/// Zero-cost grouped access to decoded control inputs.
#[derive(Debug, Clone, Copy)]
pub struct ControlInputsView {
    readings: AppReadings,
}
impl ControlInputsView {
    /// Remote control state.
    #[must_use]
    pub const fn remote(self) -> Option<RemoteInputSnapshot> {
        self.readings.remote
    }
    /// PPM input snapshot.
    #[must_use]
    pub const fn ppm(self) -> Option<PpmSnapshot> {
        self.readings.ppm
    }
    /// Explicit ADC1 sample.
    #[must_use]
    pub const fn adc1(self) -> Option<crate::AdcVoltage> {
        self.readings.adc1
    }
    /// Explicit ADC2 sample.
    #[must_use]
    pub const fn adc2(self) -> Option<crate::AdcVoltage> {
        self.readings.adc2
    }
    /// Explicit BMS sample.
    #[must_use]
    pub const fn bms(self) -> Option<crate::BmsSample> {
        self.readings.bms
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
        let input_readings = AppReadings::from_inputs(inputs, AppSettings::default());
        let settings = sample_settings(firmware, presence);
        let mechanical_speed = AppReadings::from_inputs(inputs, settings).mechanical_speed;
        let motor_battery =
            sample_motor_battery(firmware, presence, input_readings.battery_voltage);
        let imu_inputs = sample_imu_and_inputs(firmware, presence);
        Self::new(
            inputs,
            AppReadings {
                electrical_speed: input_readings.electrical_speed,
                mechanical_speed,
                ..AppReadings {
                    imu_orientation: imu_inputs.imu_orientation,
                    imu_acceleration: imu_inputs.imu_acceleration,
                    imu_gyro: imu_inputs.imu_gyro,
                    remote: imu_inputs.remote,
                    ppm: imu_inputs.ppm,
                    ..motor_battery
                }
            },
            settings,
            clock,
            outputs,
        )
    }
}

fn sample_motor_battery(
    firmware: crate::Firmware,
    presence: vescpkg_rs_sys::VescIfPresence,
    battery_voltage: Option<InputVoltage>,
) -> AppReadings {
    let telemetry = firmware.telemetry();
    let has = |slot| presence.contains(slot);
    let vehicle_speed = has(vescpkg_rs_sys::VescIfAbi::MC_GET_SPEED)
        .then(|| telemetry.vehicle_speed())
        .filter(|speed| speed.speed().as_meters_per_second().is_finite());
    let motor_current = has(vescpkg_rs_sys::VescIfAbi::MC_GET_TOT_CURRENT_FILTERED)
        .then(|| telemetry.motor_current())
        .filter(|current| current.as_amps().is_finite());
    let battery_current = has(vescpkg_rs_sys::VescIfAbi::MC_GET_TOT_CURRENT_IN_FILTERED)
        .then(|| telemetry.battery_current())
        .filter(|current| current.as_amps().is_finite());
    let battery_power = battery_current
        .zip(battery_voltage)
        .and_then(|(current, voltage)| {
            let watts = current.as_amps() * voltage.as_volts();
            watts.is_finite().then(|| Power::from_watts(watts))
        });
    AppReadings {
        vehicle_speed,
        motor_current,
        battery_current,
        duty_cycle: has(vescpkg_rs_sys::VescIfAbi::MC_GET_DUTY_CYCLE_NOW)
            .then(|| telemetry.duty_cycle())
            .filter(|duty| duty.as_ratio().is_finite()),
        motor_temperature: has(vescpkg_rs_sys::VescIfAbi::MC_TEMP_MOTOR_FILTERED)
            .then(|| telemetry.motor_temperature())
            .filter(|temperature| temperature.as_degrees_celsius().is_finite()),
        mosfet_temperature: has(vescpkg_rs_sys::VescIfAbi::MC_TEMP_FET_FILTERED)
            .then(|| telemetry.mosfet_temperature())
            .filter(|temperature| temperature.as_degrees_celsius().is_finite()),
        battery_voltage,
        battery_power,
        battery_level: has(vescpkg_rs_sys::VescIfAbi::MC_GET_BATTERY_LEVEL)
            .then(|| telemetry.battery_level()),
        trip_distance: has(vescpkg_rs_sys::VescIfAbi::MC_GET_DISTANCE_ABS)
            .then(|| telemetry.trip_distance()),
        odometer: has(vescpkg_rs_sys::VescIfAbi::MC_GET_ODOMETER).then(|| telemetry.odometer()),
        amp_hours_discharged: has(vescpkg_rs_sys::VescIfAbi::MC_GET_AMP_HOURS)
            .then(|| telemetry.amp_hours_discharged()),
        amp_hours_charged: has(vescpkg_rs_sys::VescIfAbi::MC_GET_AMP_HOURS_CHARGED)
            .then(|| telemetry.amp_hours_charged()),
        watt_hours_discharged: has(vescpkg_rs_sys::VescIfAbi::MC_GET_WATT_HOURS)
            .then(|| telemetry.watt_hours_discharged()),
        watt_hours_charged: has(vescpkg_rs_sys::VescIfAbi::MC_GET_WATT_HOURS_CHARGED)
            .then(|| telemetry.watt_hours_charged()),
        firmware_fault: has(vescpkg_rs_sys::VescIfAbi::MC_GET_FAULT)
            .then(|| telemetry.firmware_fault()),
        ..AppReadings::default()
    }
}

fn sample_imu_and_inputs(
    firmware: crate::Firmware,
    presence: vescpkg_rs_sys::VescIfPresence,
) -> AppReadings {
    let has = |slot| presence.contains(slot);
    let imu_orientation = if has(vescpkg_rs_sys::VescIfAbi::IMU_STARTUP_DONE)
        && has(vescpkg_rs_sys::VescIfAbi::IMU_GET_QUATERNIONS)
    {
        let imu = firmware.imu();
        imu.is_ready().then(|| imu.orientation())
    } else {
        None
    };
    let input = firmware.inputs();
    AppReadings {
        imu_orientation,
        imu_acceleration: has(vescpkg_rs_sys::VescIfAbi::IMU_GET_ACCEL)
            .then(|| firmware.imu().acceleration()),
        imu_gyro: has(vescpkg_rs_sys::VescIfAbi::IMU_GET_GYRO)
            .then(|| firmware.imu().angular_rate()),
        remote: has(vescpkg_rs_sys::VescIfAbi::GET_REMOTE_STATE)
            .then(|| input.remote().ok())
            .flatten(),
        ppm: input.ppm().ok(),
        ..AppReadings::default()
    }
}

fn sample_settings(
    firmware: crate::Firmware,
    presence: vescpkg_rs_sys::VescIfPresence,
) -> AppSettings {
    let has = |slot| presence.contains(slot);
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
    AppSettings {
        motor_pole_count,
        gear_ratio,
        wheel_diameter,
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
