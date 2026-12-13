//! Typed, selectively sampled application inputs.
#![forbid(unsafe_code)]
#![allow(missing_docs)]
#![allow(clippy::missing_errors_doc)]

use core::ops::BitOr;

use crate::{
    AppInputs, AppReadings, ControllerConfig, DutyCycle, ElectricalSpeed, Firmware, FirmwareFault,
    ImuAcceleration, ImuAngularRate, ImuOrientation, InputCurrent, InputVoltage, MechanicalSpeed,
    MosfetTemperature, MotorTemperature, Reading, Sample, TimestampTicks, TotalMotorCurrent,
    Unavailable,
};
use vescpkg_rs_sys::{VescIfAbi, VescIfPresence, VescIfSlot};

/// A compact set of firmware function-table slots.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RequiredAbi([u64; 4]);

impl RequiredAbi {
    #[must_use]
    pub const fn empty() -> Self {
        Self([0; 4])
    }

    #[must_use]
    pub const fn from_slot(slot: VescIfSlot) -> Self {
        Self::empty().with_slot(slot)
    }

    #[must_use]
    pub const fn with_slot(mut self, slot: VescIfSlot) -> Self {
        let index = slot.slot_index();
        let bit = 1_u64 << (index % 64);
        match index / 64 {
            0 => self.0[0] |= bit,
            1 => self.0[1] |= bit,
            2 => self.0[2] |= bit,
            3 => self.0[3] |= bit,
            _ => {}
        }
        self
    }

    #[must_use]
    pub const fn union(self, other: Self) -> Self {
        let [first0, first1, first2, first3] = self.0;
        let [second0, second1, second2, second3] = other.0;
        Self([
            first0 | second0,
            first1 | second1,
            first2 | second2,
            first3 | second3,
        ])
    }

    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.0[0] == 0 && self.0[1] == 0 && self.0[2] == 0 && self.0[3] == 0
    }

    #[must_use]
    pub const fn contains(self, slot: VescIfSlot) -> bool {
        let index = slot.slot_index();
        match index / 64 {
            0 => self.0[0] & (1_u64 << (index % 64)) != 0,
            1 => self.0[1] & (1_u64 << (index % 64)) != 0,
            2 => self.0[2] & (1_u64 << (index % 64)) != 0,
            3 => self.0[3] & (1_u64 << (index % 64)) != 0,
            _ => false,
        }
    }

    #[must_use]
    pub fn missing_from(self, presence: VescIfPresence) -> Self {
        let mut result = Self::empty();
        let mut index = 0;
        while index < VescIfAbi::FIELD_COUNT {
            if let Some(source) = self.0.get(index / 64)
                && (*source & (1_u64 << (index % 64))) != 0
                && !presence.contains_index(index)
                && let Some(dest) = result.0.get_mut(index / 64)
            {
                *dest |= 1_u64 << (index % 64);
            }
            index += 1;
        }
        result
    }
}

impl BitOr for RequiredAbi {
    type Output = Self;
    fn bitor(self, rhs: Self) -> Self {
        self.union(rhs)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InputSignal {
    ElectricalSpeed,
    MechanicalSpeed,
    MotorCurrent,
    BatteryVoltage,
    BatteryCurrent,
    DutyCycle,
    MosfetTemperature,
    MotorTemperature,
    BatteryLevel,
    FirmwareFault,
    ImuOrientation,
    ImuAcceleration,
    ImuGyro,
}

impl InputSignal {
    #[must_use]
    pub const fn required_abi(self) -> RequiredAbi {
        match self {
            Self::ElectricalSpeed => RequiredAbi::from_slot(VescIfAbi::MC_GET_RPM),
            Self::MechanicalSpeed => {
                RequiredAbi::from_slot(VescIfAbi::MC_GET_RPM).with_slot(VescIfAbi::GET_CFG_INT)
            }
            Self::MotorCurrent => RequiredAbi::from_slot(VescIfAbi::MC_GET_TOT_CURRENT_FILTERED),
            Self::BatteryVoltage => {
                RequiredAbi::from_slot(VescIfAbi::MC_GET_INPUT_VOLTAGE_FILTERED)
            }
            Self::BatteryCurrent => {
                RequiredAbi::from_slot(VescIfAbi::MC_GET_TOT_CURRENT_IN_FILTERED)
            }
            Self::DutyCycle => RequiredAbi::from_slot(VescIfAbi::MC_GET_DUTY_CYCLE_NOW),
            Self::MosfetTemperature => RequiredAbi::from_slot(VescIfAbi::MC_TEMP_FET_FILTERED),
            Self::MotorTemperature => RequiredAbi::from_slot(VescIfAbi::MC_TEMP_MOTOR_FILTERED),
            Self::BatteryLevel => RequiredAbi::from_slot(VescIfAbi::MC_GET_BATTERY_LEVEL),
            Self::FirmwareFault => RequiredAbi::from_slot(VescIfAbi::MC_GET_FAULT),
            Self::ImuOrientation => RequiredAbi::from_slot(VescIfAbi::IMU_STARTUP_DONE)
                .with_slot(VescIfAbi::IMU_GET_QUATERNIONS),
            Self::ImuAcceleration => RequiredAbi::from_slot(VescIfAbi::IMU_GET_ACCEL),
            Self::ImuGyro => RequiredAbi::from_slot(VescIfAbi::IMU_GET_GYRO),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct InputRequirement {
    pub field: &'static str,
    pub signal: InputSignal,
    pub required: bool,
}

pub trait InputSource {
    fn now(&self) -> TimestampTicks;
    fn sample_electrical_speed(&self) -> Reading<ElectricalSpeed>;
    fn sample_mechanical_speed(&self) -> Reading<MechanicalSpeed>;
    fn sample_motor_current(&self) -> Reading<TotalMotorCurrent>;
    fn sample_battery_voltage(&self) -> Reading<InputVoltage>;
    fn sample_battery_current(&self) -> Reading<InputCurrent>;
    fn sample_duty_cycle(&self) -> Reading<DutyCycle>;
    fn sample_mosfet_temperature(&self) -> Reading<MosfetTemperature>;
    fn sample_motor_temperature(&self) -> Reading<MotorTemperature>;
    fn sample_battery_level(&self) -> Reading<crate::BatteryLevel>;
    fn sample_firmware_fault(&self) -> Reading<FirmwareFault>;
    fn sample_imu_orientation(&self) -> Reading<ImuOrientation>;
    fn sample_imu_acceleration(&self) -> Reading<ImuAcceleration>;
    fn sample_imu_gyro(&self) -> Reading<ImuAngularRate>;
}

pub trait TypedInputs: Sized {
    const REQUIREMENTS: &'static [InputRequirement];
    fn required_abi() -> RequiredAbi;
    fn sample_from<S: InputSource + ?Sized>(source: &S) -> Self;
    fn check_presence(presence: VescIfPresence) -> Result<(), RequiredAbi> {
        let missing = Self::required_abi().missing_from(presence);
        if missing.is_empty() {
            Ok(())
        } else {
            Err(missing)
        }
    }
}

impl TypedInputs for () {
    const REQUIREMENTS: &'static [InputRequirement] = &[];
    fn required_abi() -> RequiredAbi {
        RequiredAbi::empty()
    }
    fn sample_from<S: InputSource + ?Sized>(_source: &S) -> Self {}
}

/// Live firmware input adapter, guarded by the observed ABI presence map.
#[derive(Clone, Copy)]
pub struct FirmwareInputSource {
    firmware: Firmware,
    now: TimestampTicks,
    presence: VescIfPresence,
}

impl FirmwareInputSource {
    #[must_use]
    pub const fn new(firmware: Firmware, now: TimestampTicks, presence: VescIfPresence) -> Self {
        Self {
            firmware,
            now,
            presence,
        }
    }
    fn read<T>(
        &self,
        slots: RequiredAbi,
        value: impl FnOnce() -> T,
        valid: impl FnOnce(&T) -> bool,
    ) -> Reading<T> {
        if !self.required_present(slots) {
            return Err(Unavailable::Unsupported);
        }
        let value = value();
        if !valid(&value) {
            return Err(Unavailable::Invalid);
        }
        Ok(Sample::new(value, self.now))
    }
    fn required_present(&self, slots: RequiredAbi) -> bool {
        slots.missing_from(self.presence).is_empty()
    }
}

/// Host adapter over a pre-sampled application snapshot.
#[derive(Clone, Copy)]
pub struct HostInputSource {
    now: TimestampTicks,
    readings: AppReadings,
    unsupported: RequiredAbi,
}

impl HostInputSource {
    #[must_use]
    pub const fn new(now: TimestampTicks, readings: AppReadings) -> Self {
        Self {
            now,
            readings,
            unsupported: RequiredAbi::empty(),
        }
    }
    #[must_use]
    pub const fn with_unsupported(mut self, unsupported: RequiredAbi) -> Self {
        self.unsupported = unsupported;
        self
    }
    #[must_use]
    pub fn from_app_inputs(
        now: TimestampTicks,
        inputs: AppInputs,
        config: ControllerConfig,
    ) -> Self {
        let readings = AppReadings::from_inputs(inputs, config);
        Self::new(now, readings)
    }
    fn sample<T: Copy>(&self, slot: InputSignal, value: Option<T>) -> Reading<T> {
        if self.unsupported.intersects(slot.required_abi()) {
            return Err(Unavailable::Unsupported);
        }
        value
            .map(|value| Sample::new(value, self.now))
            .ok_or(Unavailable::NotReady)
    }
}

impl RequiredAbi {
    fn intersects(self, other: Self) -> bool {
        self.0
            .iter()
            .zip(other.0)
            .any(|(left, right)| left & right != 0)
    }
}

impl InputSource for HostInputSource {
    fn now(&self) -> TimestampTicks {
        self.now
    }
    fn sample_electrical_speed(&self) -> Reading<ElectricalSpeed> {
        self.sample(InputSignal::ElectricalSpeed, self.readings.electrical_speed)
    }
    fn sample_mechanical_speed(&self) -> Reading<MechanicalSpeed> {
        self.sample(InputSignal::MechanicalSpeed, self.readings.mechanical_speed)
    }
    fn sample_motor_current(&self) -> Reading<TotalMotorCurrent> {
        self.sample(InputSignal::MotorCurrent, self.readings.motor_current)
    }
    fn sample_battery_voltage(&self) -> Reading<InputVoltage> {
        self.sample(InputSignal::BatteryVoltage, self.readings.battery_voltage)
    }
    fn sample_battery_current(&self) -> Reading<InputCurrent> {
        self.sample(InputSignal::BatteryCurrent, self.readings.battery_current)
    }
    fn sample_duty_cycle(&self) -> Reading<DutyCycle> {
        self.sample(InputSignal::DutyCycle, self.readings.duty_cycle)
    }
    fn sample_mosfet_temperature(&self) -> Reading<MosfetTemperature> {
        self.sample(
            InputSignal::MosfetTemperature,
            self.readings.mosfet_temperature,
        )
    }
    fn sample_motor_temperature(&self) -> Reading<MotorTemperature> {
        self.sample(
            InputSignal::MotorTemperature,
            self.readings.motor_temperature,
        )
    }
    fn sample_battery_level(&self) -> Reading<crate::BatteryLevel> {
        self.sample(InputSignal::BatteryLevel, self.readings.battery_level)
    }
    fn sample_firmware_fault(&self) -> Reading<FirmwareFault> {
        self.sample(InputSignal::FirmwareFault, self.readings.firmware_fault)
    }
    fn sample_imu_orientation(&self) -> Reading<ImuOrientation> {
        self.sample(InputSignal::ImuOrientation, self.readings.imu_orientation)
    }
    fn sample_imu_acceleration(&self) -> Reading<ImuAcceleration> {
        self.sample(InputSignal::ImuAcceleration, self.readings.imu_acceleration)
    }
    fn sample_imu_gyro(&self) -> Reading<ImuAngularRate> {
        self.sample(InputSignal::ImuGyro, self.readings.imu_gyro)
    }
}

impl InputSource for FirmwareInputSource {
    fn now(&self) -> TimestampTicks {
        self.now
    }
    fn sample_electrical_speed(&self) -> Reading<ElectricalSpeed> {
        self.read(
            InputSignal::ElectricalSpeed.required_abi(),
            || self.firmware.telemetry().electrical_speed(),
            |v| v.as_revolutions_per_minute().is_finite(),
        )
    }
    fn sample_mechanical_speed(&self) -> Reading<MechanicalSpeed> {
        if !self.required_present(InputSignal::MechanicalSpeed.required_abi()) {
            return Err(Unavailable::Unsupported);
        }
        let speed = self.firmware.telemetry().electrical_speed();
        if !speed.as_revolutions_per_minute().is_finite() {
            return Err(Unavailable::Invalid);
        }
        let Ok(poles) = self.firmware.settings().motor_pole_count() else {
            return Err(Unavailable::Invalid);
        };
        let pole_pairs = f32::from(poles.as_u16()) / 2.0;
        if !pole_pairs.is_finite() || pole_pairs <= 0.0 {
            return Err(Unavailable::Invalid);
        }
        Ok(Sample::new(
            MechanicalSpeed::from_revolutions_per_minute(
                speed.as_revolutions_per_minute() / pole_pairs,
            ),
            self.now,
        ))
    }
    fn sample_motor_current(&self) -> Reading<TotalMotorCurrent> {
        self.read(
            InputSignal::MotorCurrent.required_abi(),
            || self.firmware.telemetry().motor_current(),
            |v| v.as_amps().is_finite(),
        )
    }
    fn sample_battery_voltage(&self) -> Reading<InputVoltage> {
        self.read(
            InputSignal::BatteryVoltage.required_abi(),
            || self.firmware.telemetry().input_voltage(),
            |v| v.as_volts().is_finite(),
        )
    }
    fn sample_battery_current(&self) -> Reading<InputCurrent> {
        self.read(
            InputSignal::BatteryCurrent.required_abi(),
            || self.firmware.telemetry().battery_current(),
            |v| v.as_amps().is_finite(),
        )
    }
    fn sample_duty_cycle(&self) -> Reading<DutyCycle> {
        self.read(
            InputSignal::DutyCycle.required_abi(),
            || self.firmware.telemetry().duty_cycle(),
            |v| v.as_ratio().is_finite(),
        )
    }
    fn sample_mosfet_temperature(&self) -> Reading<MosfetTemperature> {
        self.read(
            InputSignal::MosfetTemperature.required_abi(),
            || self.firmware.telemetry().mosfet_temperature(),
            |v| v.as_degrees_celsius().is_finite(),
        )
    }
    fn sample_motor_temperature(&self) -> Reading<MotorTemperature> {
        self.read(
            InputSignal::MotorTemperature.required_abi(),
            || self.firmware.telemetry().motor_temperature(),
            |v| v.as_degrees_celsius().is_finite(),
        )
    }
    fn sample_battery_level(&self) -> Reading<crate::BatteryLevel> {
        self.read(
            InputSignal::BatteryLevel.required_abi(),
            || self.firmware.telemetry().battery_level(),
            |v| v.as_fraction().is_finite(),
        )
    }
    fn sample_firmware_fault(&self) -> Reading<FirmwareFault> {
        self.read(
            InputSignal::FirmwareFault.required_abi(),
            || self.firmware.telemetry().firmware_fault(),
            |_| true,
        )
    }
    fn sample_imu_orientation(&self) -> Reading<ImuOrientation> {
        if !self.required_present(InputSignal::ImuOrientation.required_abi()) {
            return Err(Unavailable::Unsupported);
        }
        let imu = self.firmware.imu();
        if !imu.is_ready() {
            return Err(Unavailable::NotReady);
        }
        let value = imu.orientation();
        let quaternion = value.quaternion();
        if ![
            quaternion.w().as_f32(),
            quaternion.x().as_f32(),
            quaternion.y().as_f32(),
            quaternion.z().as_f32(),
        ]
        .iter()
        .all(|component| component.is_finite())
        {
            return Err(Unavailable::Invalid);
        }
        Ok(Sample::new(value, self.now))
    }
    fn sample_imu_acceleration(&self) -> Reading<ImuAcceleration> {
        self.read(
            InputSignal::ImuAcceleration.required_abi(),
            || self.firmware.imu().acceleration(),
            |v| {
                v.map_axes(|x, y, z| {
                    x.as_g().is_finite() && y.as_g().is_finite() && z.as_g().is_finite()
                })
            },
        )
    }
    fn sample_imu_gyro(&self) -> Reading<ImuAngularRate> {
        self.read(
            InputSignal::ImuGyro.required_abi(),
            || self.firmware.imu().angular_rate(),
            |v| {
                v.map_axes(|roll, pitch, yaw| {
                    roll.as_degrees_per_second().is_finite()
                        && pitch.as_degrees_per_second().is_finite()
                        && yaw.as_degrees_per_second().is_finite()
                })
            },
        )
    }
}
