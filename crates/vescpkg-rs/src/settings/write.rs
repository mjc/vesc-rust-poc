use super::{FirmwareFloatSetting, FirmwareIntSetting, FirmwareSettings, SettingsError};
use crate::ffi;
use crate::{
    Angle, BatteryCellCount, BatteryChemistry, CanApplicationMode, CanBaudRate, Charge, Distance,
    DutyCycleLimit, DutyCycleMinimum, ElectricalSpeed, FluxLinkage, GearRatio,
    ImuAccelerationOffset, ImuAhrsMode, ImuAngularRateOffset, ImuMadgwickBeta,
    ImuMahonyIntegralGain, ImuMahonyProportionalGain, Inductance, InputCurrent, InputVoltage,
    MotorCurrentLimit, MotorPoleCount, Ratio, Resistance, SampleRate, ShutdownMode,
    TemperatureLimitEnd, TemperatureLimitStart,
};

/// Lifetime-bound mutable settings handle scoped to an active [`crate::FirmwareEffects`] phase.
///
/// Dereferences to [`FirmwareSettings`] for read access while exposing all
/// mutating and persistence operations without repeating the effect token.
#[derive(Clone, Copy)]
pub struct SettingsMut<'effects> {
    effects: &'effects crate::FirmwareEffects,
}

impl core::ops::Deref for SettingsMut<'_> {
    type Target = FirmwareSettings;

    fn deref(&self) -> &Self::Target {
        const SETTINGS: FirmwareSettings = FirmwareSettings::new();
        &SETTINGS
    }
}

impl<'effects> SettingsMut<'effects> {
    pub(crate) const fn new(effects: &'effects crate::FirmwareEffects) -> Self {
        Self { effects }
    }

    /// Write a floating-point setting to live firmware state.
    pub fn set_float(self, setting: FirmwareFloatSetting, value: f32) -> Result<(), SettingsError> {
        let _ = self.effects;
        if !value.is_finite() {
            return Err(SettingsError::InvalidValue);
        }
        // SAFETY: `setting.raw()` is a validated `CFG_PARAM_*` scalar ID and `value` is finite.
        unsafe { ffi::set_cfg_float(setting.raw(), value) }
            .then_some(())
            .ok_or(SettingsError::Rejected {
                operation: "float setting",
            })
    }

    /// Update the live motor-current ceiling; persistence still requires [`Self::store`].
    pub fn set_motor_current_max(self, limit: MotorCurrentLimit) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MotorCurrentMax,
            limit.current().as_amps(),
        )
    }

    /// Update the live motor-current floor magnitude; persistence still requires [`Self::store`].
    pub fn set_motor_current_min(self, limit: MotorCurrentLimit) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MotorCurrentMin,
            -limit.current().as_amps(),
        )
    }

    /// Update the live battery/input current ceiling; persistence still requires [`Self::store`].
    pub fn set_input_current_max(self, current: InputCurrent) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::InputCurrentMax,
            current.current().as_amps(),
        )
    }

    /// Update the live minimum battery/input current; persistence still requires [`Self::store`].
    pub fn set_input_current_min(self, current: InputCurrent) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::InputCurrentMin,
            current.current().as_amps(),
        )
    }

    /// Update the live absolute motor-current ceiling; persistence still requires [`Self::store`].
    pub fn set_absolute_current_max(self, limit: MotorCurrentLimit) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::AbsoluteCurrentMax,
            limit.current().as_amps(),
        )
    }

    /// Update the live minimum electrical speed; persistence still requires [`Self::store`].
    pub fn set_minimum_electrical_speed(self, speed: ElectricalSpeed) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MinimumElectricalSpeed,
            speed.rpm().as_revolutions_per_minute(),
        )
    }

    /// Update the live maximum electrical speed; persistence still requires [`Self::store`].
    pub fn set_maximum_electrical_speed(self, speed: ElectricalSpeed) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MaximumElectricalSpeed,
            speed.rpm().as_revolutions_per_minute(),
        )
    }

    /// Update the live electrical-speed ramp-start threshold; persistence still requires [`Self::store`].
    pub fn set_electrical_speed_ramp_start(
        self,
        speed: ElectricalSpeed,
    ) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::ElectricalSpeedRampStart,
            speed.rpm().as_revolutions_per_minute(),
        )
    }

    /// Update the live braking electrical-speed ceiling; persistence still requires [`Self::store`].
    pub fn set_maximum_electrical_speed_brake(
        self,
        speed: ElectricalSpeed,
    ) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MaximumElectricalSpeedBrake,
            speed.rpm().as_revolutions_per_minute(),
        )
    }

    /// Update the live brake-current electrical-speed ceiling; persistence still requires [`Self::store`].
    pub fn set_maximum_electrical_speed_brake_current(
        self,
        speed: ElectricalSpeed,
    ) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MaximumElectricalSpeedBrakeCurrent,
            speed.rpm().as_revolutions_per_minute(),
        )
    }

    /// Update the live firmware IMU sample rate; persistence still requires [`Self::store`].
    pub fn set_imu_sample_rate(self, rate: SampleRate) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::ImuSampleRate, rate.as_hertz())
    }

    /// Update the live IMU roll mounting rotation; persistence still requires [`Self::store`].
    pub fn set_imu_rotation_roll(self, angle: Angle) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::ImuRotationRoll, angle.as_degrees())
    }

    /// Update the live IMU pitch mounting rotation; persistence still requires [`Self::store`].
    pub fn set_imu_rotation_pitch(self, angle: Angle) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::ImuRotationPitch, angle.as_degrees())
    }

    /// Update the live IMU yaw mounting rotation; persistence still requires [`Self::store`].
    pub fn set_imu_rotation_yaw(self, angle: Angle) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::ImuRotationYaw, angle.as_degrees())
    }

    /// Update the live IMU accelerometer-confidence decay ratio; persistence still requires [`Self::store`].
    pub fn set_imu_acceleration_confidence_decay(self, decay: Ratio) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::ImuAccelerationConfidenceDecay,
            decay.as_ratio(),
        )
    }

    /// Update the live firmware Mahony proportional gain; persistence still requires [`Self::store`].
    pub fn set_imu_mahony_proportional_gain(
        self,
        gain: ImuMahonyProportionalGain,
    ) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::ImuMahonyKp, gain.value())
    }

    /// Update the live firmware Mahony integral gain; persistence still requires [`Self::store`].
    pub fn set_imu_mahony_integral_gain(
        self,
        gain: ImuMahonyIntegralGain,
    ) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::ImuMahonyKi, gain.value())
    }

    /// Update the live firmware Madgwick beta gain; persistence still requires [`Self::store`].
    pub fn set_imu_madgwick_beta(self, beta: ImuMadgwickBeta) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::ImuMadgwickBeta, beta.value())
    }

    /// Update the live firmware IMU accelerometer X offset; persistence still requires [`Self::store`].
    pub fn set_imu_acceleration_offset_x(
        self,
        offset: ImuAccelerationOffset,
    ) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::ImuAccelerationOffsetX, offset.as_g())
    }

    /// Update the live firmware IMU accelerometer Y offset; persistence still requires [`Self::store`].
    pub fn set_imu_acceleration_offset_y(
        self,
        offset: ImuAccelerationOffset,
    ) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::ImuAccelerationOffsetY, offset.as_g())
    }

    /// Update the live firmware IMU accelerometer Z offset; persistence still requires [`Self::store`].
    pub fn set_imu_acceleration_offset_z(
        self,
        offset: ImuAccelerationOffset,
    ) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::ImuAccelerationOffsetZ, offset.as_g())
    }

    /// Update the live firmware IMU gyroscope X offset; persistence still requires [`Self::store`].
    pub fn set_imu_gyro_offset_x(self, offset: ImuAngularRateOffset) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::ImuGyroOffsetX,
            offset.as_degrees_per_second(),
        )
    }

    /// Update the live firmware IMU gyroscope Y offset; persistence still requires [`Self::store`].
    pub fn set_imu_gyro_offset_y(self, offset: ImuAngularRateOffset) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::ImuGyroOffsetY,
            offset.as_degrees_per_second(),
        )
    }

    /// Update the live firmware IMU gyroscope Z offset; persistence still requires [`Self::store`].
    pub fn set_imu_gyro_offset_z(self, offset: ImuAngularRateOffset) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::ImuGyroOffsetZ,
            offset.as_degrees_per_second(),
        )
    }

    /// Update the live gear ratio; persistence still requires [`Self::store`].
    pub fn set_gear_ratio(self, ratio: GearRatio) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::GearRatio, ratio.as_f32())
    }

    /// Update the live wheel diameter; persistence still requires [`Self::store`].
    pub fn set_wheel_diameter(self, diameter: Distance) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::WheelDiameter, diameter.as_meters())
    }

    /// Update the live FOC motor resistance; persistence still requires [`Self::store`].
    pub fn set_foc_motor_resistance(self, resistance: Resistance) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::FocMotorResistance,
            resistance.as_ohms(),
        )
    }

    /// Update the live FOC motor inductance; persistence still requires [`Self::store`].
    pub fn set_foc_motor_inductance(self, inductance: Inductance) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::FocMotorInductance,
            inductance.as_henries(),
        )
    }

    /// Update the live FOC motor flux linkage; persistence still requires [`Self::store`].
    pub fn set_foc_motor_flux_linkage(
        self,
        flux_linkage: FluxLinkage,
    ) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::FocMotorFluxLinkage,
            flux_linkage.as_webers(),
        )
    }

    /// Update the live battery capacity; persistence still requires [`Self::store`].
    pub fn set_battery_capacity(self, capacity: Charge) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::BatteryCapacity,
            capacity.as_amp_hours(),
        )
    }

    /// Update the live motor no-load current; persistence still requires [`Self::store`].
    pub fn set_motor_no_load_current(self, current: InputCurrent) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MotorNoLoadCurrent,
            current.current().as_amps(),
        )
    }

    /// Update the live minimum input-voltage cut threshold; persistence still requires [`Self::store`].
    pub fn set_input_voltage_min(self, voltage: InputVoltage) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MinimumInputVoltage,
            voltage.voltage().as_volts(),
        )
    }

    /// Update the live maximum input-voltage cut threshold; persistence still requires [`Self::store`].
    pub fn set_input_voltage_max(self, voltage: InputVoltage) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MaximumInputVoltage,
            voltage.voltage().as_volts(),
        )
    }

    /// Update the live battery cut-start voltage; persistence still requires [`Self::store`].
    pub fn set_battery_cut_start_voltage(self, voltage: InputVoltage) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::BatteryCutStartVoltage,
            voltage.voltage().as_volts(),
        )
    }

    /// Update the live battery cut-end voltage; persistence still requires [`Self::store`].
    pub fn set_battery_cut_end_voltage(self, voltage: InputVoltage) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::BatteryCutEndVoltage,
            voltage.voltage().as_volts(),
        )
    }

    /// Update the live MOSFET temperature limit-start threshold; persistence still requires [`Self::store`].
    pub fn set_mosfet_temperature_start(
        self,
        temperature: TemperatureLimitStart,
    ) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MosfetTemperatureStart,
            temperature.temperature().as_degrees_celsius(),
        )
    }

    /// Update the live MOSFET temperature limit-end threshold; persistence still requires [`Self::store`].
    pub fn set_mosfet_temperature_end(
        self,
        temperature: TemperatureLimitEnd,
    ) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MosfetTemperatureEnd,
            temperature.temperature().as_degrees_celsius(),
        )
    }

    /// Update the live motor temperature limit-start threshold; persistence still requires [`Self::store`].
    pub fn set_motor_temperature_start(
        self,
        temperature: TemperatureLimitStart,
    ) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MotorTemperatureStart,
            temperature.temperature().as_degrees_celsius(),
        )
    }

    /// Update the live motor temperature limit-end threshold; persistence still requires [`Self::store`].
    pub fn set_motor_temperature_end(
        self,
        temperature: TemperatureLimitEnd,
    ) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::MotorTemperatureEnd,
            temperature.temperature().as_degrees_celsius(),
        )
    }

    /// Update the normalized acceleration/deceleration temperature adjustment; persistence still requires [`Self::store`].
    pub fn set_temperature_acceleration_decrease(
        self,
        decrease: Ratio,
    ) -> Result<(), SettingsError> {
        self.set_float(
            FirmwareFloatSetting::TemperatureAccelerationDecrease,
            decrease.as_ratio(),
        )
    }

    /// Update the live duty-cycle limit; persistence still requires [`Self::store`].
    pub fn set_duty_cycle_limit(self, limit: DutyCycleLimit) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::MaxDuty, limit.ratio().as_ratio())
    }

    /// Update the live minimum duty-cycle threshold; persistence still requires [`Self::store`].
    pub fn set_duty_cycle_minimum(self, minimum: DutyCycleMinimum) -> Result<(), SettingsError> {
        self.set_float(FirmwareFloatSetting::MinDuty, minimum.ratio().as_ratio())
    }

    /// Write an integer setting to live firmware state.
    pub fn set_int(self, setting: FirmwareIntSetting, value: i32) -> Result<(), SettingsError> {
        let _ = self.effects;
        if !setting.accepts(value) {
            return Err(SettingsError::InvalidValue);
        }
        // SAFETY: `setting.raw()` is a validated `CFG_PARAM_*` scalar ID and
        // `value` passed `setting.accepts(value)`.
        unsafe { ffi::set_cfg_int(setting.raw(), value) }
            .then_some(())
            .ok_or(SettingsError::Rejected {
                operation: "integer setting",
            })
    }

    /// Write a checked battery-cell count to live firmware state.
    pub fn set_battery_cell_count(self, count: BatteryCellCount) -> Result<(), SettingsError> {
        self.set_int(
            FirmwareIntSetting::BatteryCellCount,
            i32::from(count.as_u16()),
        )
    }

    /// Write a checked motor pole count; persistence still requires [`Self::store`].
    pub fn set_motor_pole_count(self, count: MotorPoleCount) -> Result<(), SettingsError> {
        self.set_int(
            FirmwareIntSetting::MotorPoleCount,
            i32::from(count.as_u16()),
        )
    }

    /// Write a checked battery chemistry; persistence still requires [`Self::store`].
    pub fn set_battery_chemistry(self, chemistry: BatteryChemistry) -> Result<(), SettingsError> {
        self.set_int(
            FirmwareIntSetting::BatteryType,
            i32::from(chemistry.as_u8()),
        )
    }

    /// Write a checked CAN bus baud-rate selector; persistence still requires [`Self::store`].
    pub fn set_can_baud_rate(self, baud_rate: CanBaudRate) -> Result<(), SettingsError> {
        self.set_int(
            FirmwareIntSetting::AppCanBaudRate,
            i32::from(baud_rate.as_u8()),
        )
    }

    /// Write a checked CAN application mode; persistence still requires [`Self::store`].
    pub fn set_can_application_mode(self, mode: CanApplicationMode) -> Result<(), SettingsError> {
        self.set_int(FirmwareIntSetting::AppCanMode, i32::from(mode.as_u8()))
    }

    /// Write a checked firmware AHRS algorithm; persistence still requires [`Self::store`].
    pub fn set_imu_ahrs_mode(self, mode: ImuAhrsMode) -> Result<(), SettingsError> {
        self.set_int(FirmwareIntSetting::ImuAhrsMode, i32::from(mode.as_u8()))
    }

    /// Write a checked automatic shutdown policy; persistence still requires [`Self::store`].
    pub fn set_shutdown_mode(self, mode: ShutdownMode) -> Result<(), SettingsError> {
        self.set_int(FirmwareIntSetting::AppShutdownMode, i32::from(mode.as_u8()))
    }

    /// Persist all accepted setting writes in firmware storage.
    pub fn store(self) -> Result<(), SettingsError> {
        let _ = self.effects;
        // SAFETY: `store_cfg` takes no pointers and persists firmware config through `VESC_IF`.
        unsafe { ffi::store_cfg() }
            .then_some(())
            .ok_or(SettingsError::Rejected {
                operation: "settings persistence",
            })
    }
}
