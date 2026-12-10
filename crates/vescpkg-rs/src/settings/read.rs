use super::{FirmwareFloatSetting, FirmwareIntSetting, SettingsError, SettingsMut};
use crate::ffi;
use crate::{
    Angle, BatteryCellCount, BatteryChemistry, CanApplicationMode, CanBaudRate, Charge, Current,
    Distance, DutyCycleLimit, DutyCycleMinimum, ElectricalSpeed, FluxLinkage, GearRatio,
    ImuAccelerationOffset, ImuAhrsMode, ImuAngularRateOffset, ImuMadgwickBeta,
    ImuMahonyIntegralGain, ImuMahonyProportionalGain, Inductance, InputCurrent, InputVoltage,
    MotorCurrentLimit, MotorPoleCount, Ratio, Resistance, SampleRate, ShutdownMode,
    TemperatureLimitEnd, TemperatureLimitStart, Voltage,
};

/// Checked settings capability backed by the live VESC configuration slots.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareSettings {
    _private: (),
}

impl FirmwareSettings {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Bind this settings handle to an active firmware-effect phase for writes and persistence.
    #[must_use]
    pub const fn with_effects(self, effects: &crate::FirmwareEffects) -> SettingsMut<'_> {
        SettingsMut::new(effects)
    }

    /// Read a floating-point setting from live firmware state.
    #[must_use]
    pub fn get_float(self, setting: FirmwareFloatSetting) -> f32 {
        // SAFETY: `setting.raw()` is a validated `CFG_PARAM_*` scalar enum ID.
        unsafe { ffi::get_cfg_float(setting.raw()) }
    }

    /// Read the positive configured motor-current ceiling without erasing its domain.
    #[must_use]
    pub fn motor_current_max(self) -> MotorCurrentLimit {
        MotorCurrentLimit::new(Current::from_amps(
            self.get_float(FirmwareFloatSetting::MotorCurrentMax),
        ))
    }

    /// Read the positive configured motor-current floor magnitude.
    #[must_use]
    pub fn motor_current_min(self) -> MotorCurrentLimit {
        MotorCurrentLimit::new(Current::from_amps(
            self.get_float(FirmwareFloatSetting::MotorCurrentMin),
        ))
    }

    /// Read the configured battery/input current ceiling.
    #[must_use]
    pub fn input_current_max(self) -> InputCurrent {
        InputCurrent::new(Current::from_amps(
            self.get_float(FirmwareFloatSetting::InputCurrentMax),
        ))
    }

    /// Read the configured minimum battery/input current.
    #[must_use]
    pub fn input_current_min(self) -> InputCurrent {
        InputCurrent::new(Current::from_amps(
            self.get_float(FirmwareFloatSetting::InputCurrentMin),
        ))
    }

    /// Read the configured absolute motor-current ceiling.
    #[must_use]
    pub fn absolute_current_max(self) -> MotorCurrentLimit {
        MotorCurrentLimit::new(Current::from_amps(
            self.get_float(FirmwareFloatSetting::AbsoluteCurrentMax),
        ))
    }

    /// Read the configured minimum electrical speed.
    #[must_use]
    pub fn minimum_electrical_speed(self) -> ElectricalSpeed {
        ElectricalSpeed::new(crate::Rpm::from_revolutions_per_minute(
            self.get_float(FirmwareFloatSetting::MinimumElectricalSpeed),
        ))
    }

    /// Read the configured maximum electrical speed.
    #[must_use]
    pub fn maximum_electrical_speed(self) -> ElectricalSpeed {
        ElectricalSpeed::new(crate::Rpm::from_revolutions_per_minute(
            self.get_float(FirmwareFloatSetting::MaximumElectricalSpeed),
        ))
    }

    /// Read the configured electrical-speed ramp-start threshold.
    #[must_use]
    pub fn electrical_speed_ramp_start(self) -> ElectricalSpeed {
        ElectricalSpeed::new(crate::Rpm::from_revolutions_per_minute(
            self.get_float(FirmwareFloatSetting::ElectricalSpeedRampStart),
        ))
    }

    /// Read the configured maximum electrical speed used during braking.
    #[must_use]
    pub fn maximum_electrical_speed_brake(self) -> ElectricalSpeed {
        ElectricalSpeed::new(crate::Rpm::from_revolutions_per_minute(
            self.get_float(FirmwareFloatSetting::MaximumElectricalSpeedBrake),
        ))
    }

    /// Read the configured maximum electrical speed used during brake-current control.
    #[must_use]
    pub fn maximum_electrical_speed_brake_current(self) -> ElectricalSpeed {
        ElectricalSpeed::new(crate::Rpm::from_revolutions_per_minute(
            self.get_float(FirmwareFloatSetting::MaximumElectricalSpeedBrakeCurrent),
        ))
    }

    /// Read the configured firmware IMU sample rate.
    #[must_use]
    pub fn imu_sample_rate(self) -> SampleRate {
        SampleRate::from_hertz(self.get_float(FirmwareFloatSetting::ImuSampleRate))
    }

    /// Read the configured IMU roll mounting rotation.
    #[must_use]
    pub fn imu_rotation_roll(self) -> Angle {
        Angle::from_degrees(self.get_float(FirmwareFloatSetting::ImuRotationRoll))
    }

    /// Read the configured IMU pitch mounting rotation.
    #[must_use]
    pub fn imu_rotation_pitch(self) -> Angle {
        Angle::from_degrees(self.get_float(FirmwareFloatSetting::ImuRotationPitch))
    }

    /// Read the configured IMU yaw mounting rotation.
    #[must_use]
    pub fn imu_rotation_yaw(self) -> Angle {
        Angle::from_degrees(self.get_float(FirmwareFloatSetting::ImuRotationYaw))
    }

    /// Read the configured IMU accelerometer-confidence decay ratio.
    #[must_use]
    pub fn imu_acceleration_confidence_decay(self) -> Ratio {
        Ratio::clamped(self.get_float(FirmwareFloatSetting::ImuAccelerationConfidenceDecay))
    }

    /// Read the firmware Mahony proportional gain with finite-value validation.
    pub fn imu_mahony_proportional_gain(self) -> Result<ImuMahonyProportionalGain, SettingsError> {
        ImuMahonyProportionalGain::try_new(self.get_float(FirmwareFloatSetting::ImuMahonyKp))
            .ok_or(SettingsError::InvalidValue)
    }

    /// Read the firmware Mahony integral gain with finite-value validation.
    pub fn imu_mahony_integral_gain(self) -> Result<ImuMahonyIntegralGain, SettingsError> {
        ImuMahonyIntegralGain::try_new(self.get_float(FirmwareFloatSetting::ImuMahonyKi))
            .ok_or(SettingsError::InvalidValue)
    }

    /// Read the firmware Madgwick beta gain with finite-value validation.
    pub fn imu_madgwick_beta(self) -> Result<ImuMadgwickBeta, SettingsError> {
        ImuMadgwickBeta::try_new(self.get_float(FirmwareFloatSetting::ImuMadgwickBeta))
            .ok_or(SettingsError::InvalidValue)
    }

    /// Read the firmware IMU accelerometer X calibration offset in g units.
    pub fn imu_acceleration_offset_x(self) -> Result<ImuAccelerationOffset, SettingsError> {
        ImuAccelerationOffset::try_new(crate::AccelerationG::from_g(
            self.get_float(FirmwareFloatSetting::ImuAccelerationOffsetX),
        ))
        .ok_or(SettingsError::InvalidValue)
    }

    /// Read the firmware IMU accelerometer Y calibration offset in g units.
    pub fn imu_acceleration_offset_y(self) -> Result<ImuAccelerationOffset, SettingsError> {
        ImuAccelerationOffset::try_new(crate::AccelerationG::from_g(
            self.get_float(FirmwareFloatSetting::ImuAccelerationOffsetY),
        ))
        .ok_or(SettingsError::InvalidValue)
    }

    /// Read the firmware IMU accelerometer Z calibration offset in g units.
    pub fn imu_acceleration_offset_z(self) -> Result<ImuAccelerationOffset, SettingsError> {
        ImuAccelerationOffset::try_new(crate::AccelerationG::from_g(
            self.get_float(FirmwareFloatSetting::ImuAccelerationOffsetZ),
        ))
        .ok_or(SettingsError::InvalidValue)
    }

    /// Read the firmware IMU gyroscope X calibration offset in degrees per second.
    pub fn imu_gyro_offset_x(self) -> Result<ImuAngularRateOffset, SettingsError> {
        ImuAngularRateOffset::try_new(crate::AngularVelocity::from_degrees_per_second(
            self.get_float(FirmwareFloatSetting::ImuGyroOffsetX),
        ))
        .ok_or(SettingsError::InvalidValue)
    }

    /// Read the firmware IMU gyroscope Y calibration offset in degrees per second.
    pub fn imu_gyro_offset_y(self) -> Result<ImuAngularRateOffset, SettingsError> {
        ImuAngularRateOffset::try_new(crate::AngularVelocity::from_degrees_per_second(
            self.get_float(FirmwareFloatSetting::ImuGyroOffsetY),
        ))
        .ok_or(SettingsError::InvalidValue)
    }

    /// Read the firmware IMU gyroscope Z calibration offset in degrees per second.
    pub fn imu_gyro_offset_z(self) -> Result<ImuAngularRateOffset, SettingsError> {
        ImuAngularRateOffset::try_new(crate::AngularVelocity::from_degrees_per_second(
            self.get_float(FirmwareFloatSetting::ImuGyroOffsetZ),
        ))
        .ok_or(SettingsError::InvalidValue)
    }

    /// Read the configured positive gear ratio, rejecting malformed firmware state.
    pub fn gear_ratio(self) -> Result<GearRatio, SettingsError> {
        GearRatio::try_new(self.get_float(FirmwareFloatSetting::GearRatio))
            .map_err(|_| SettingsError::InvalidValue)
    }

    /// Read the configured wheel diameter.
    #[must_use]
    pub fn wheel_diameter(self) -> Distance {
        Distance::from_meters(self.get_float(FirmwareFloatSetting::WheelDiameter))
    }

    /// Read the configured FOC motor resistance.
    #[must_use]
    pub fn foc_motor_resistance(self) -> Resistance {
        Resistance::from_ohms(self.get_float(FirmwareFloatSetting::FocMotorResistance))
    }

    /// Read the configured FOC motor inductance.
    #[must_use]
    pub fn foc_motor_inductance(self) -> Inductance {
        Inductance::from_henries(self.get_float(FirmwareFloatSetting::FocMotorInductance))
    }

    /// Read the configured FOC motor flux linkage.
    #[must_use]
    pub fn foc_motor_flux_linkage(self) -> FluxLinkage {
        FluxLinkage::from_webers(self.get_float(FirmwareFloatSetting::FocMotorFluxLinkage))
    }

    /// Read the configured battery capacity.
    #[must_use]
    pub fn battery_capacity(self) -> Charge {
        Charge::from_amp_hours(self.get_float(FirmwareFloatSetting::BatteryCapacity))
    }

    /// Read the configured motor no-load current.
    #[must_use]
    pub fn motor_no_load_current(self) -> InputCurrent {
        InputCurrent::new(Current::from_amps(
            self.get_float(FirmwareFloatSetting::MotorNoLoadCurrent),
        ))
    }

    /// Read the configured minimum input voltage.
    #[must_use]
    pub fn input_voltage_min(self) -> InputVoltage {
        InputVoltage::new(Voltage::from_volts(
            self.get_float(FirmwareFloatSetting::MinimumInputVoltage),
        ))
    }

    /// Read the configured maximum input voltage.
    #[must_use]
    pub fn input_voltage_max(self) -> InputVoltage {
        InputVoltage::new(Voltage::from_volts(
            self.get_float(FirmwareFloatSetting::MaximumInputVoltage),
        ))
    }

    /// Read the configured battery cut-start voltage.
    #[must_use]
    pub fn battery_cut_start_voltage(self) -> InputVoltage {
        InputVoltage::new(Voltage::from_volts(
            self.get_float(FirmwareFloatSetting::BatteryCutStartVoltage),
        ))
    }

    /// Read the configured battery cut-end voltage.
    #[must_use]
    pub fn battery_cut_end_voltage(self) -> InputVoltage {
        InputVoltage::new(Voltage::from_volts(
            self.get_float(FirmwareFloatSetting::BatteryCutEndVoltage),
        ))
    }

    /// Read the MOSFET temperature limit-start threshold.
    #[must_use]
    pub fn mosfet_temperature_start(self) -> TemperatureLimitStart {
        TemperatureLimitStart::new(crate::Temperature::from_degrees_celsius(
            self.get_float(FirmwareFloatSetting::MosfetTemperatureStart),
        ))
    }

    /// Read the MOSFET temperature limit-end threshold.
    #[must_use]
    pub fn mosfet_temperature_end(self) -> TemperatureLimitEnd {
        TemperatureLimitEnd::new(crate::Temperature::from_degrees_celsius(
            self.get_float(FirmwareFloatSetting::MosfetTemperatureEnd),
        ))
    }

    /// Read the motor temperature limit-start threshold.
    #[must_use]
    pub fn motor_temperature_start(self) -> TemperatureLimitStart {
        TemperatureLimitStart::new(crate::Temperature::from_degrees_celsius(
            self.get_float(FirmwareFloatSetting::MotorTemperatureStart),
        ))
    }

    /// Read the motor temperature limit-end threshold.
    #[must_use]
    pub fn motor_temperature_end(self) -> TemperatureLimitEnd {
        TemperatureLimitEnd::new(crate::Temperature::from_degrees_celsius(
            self.get_float(FirmwareFloatSetting::MotorTemperatureEnd),
        ))
    }

    /// Read the normalized acceleration/deceleration temperature adjustment.
    #[must_use]
    pub fn temperature_acceleration_decrease(self) -> Ratio {
        Ratio::clamped(self.get_float(FirmwareFloatSetting::TemperatureAccelerationDecrease))
    }

    /// Read the configured maximum duty-cycle ratio, clamping malformed firmware output.
    #[must_use]
    pub fn duty_cycle_limit(self) -> DutyCycleLimit {
        DutyCycleLimit::new(Ratio::clamped(
            self.get_float(FirmwareFloatSetting::MaxDuty),
        ))
    }

    /// Read the configured minimum duty-cycle threshold.
    #[must_use]
    pub fn duty_cycle_minimum(self) -> DutyCycleMinimum {
        DutyCycleMinimum::new(Ratio::clamped(
            self.get_float(FirmwareFloatSetting::MinDuty),
        ))
    }

    /// Read an integer setting from live firmware state.
    #[must_use]
    pub fn get_int(self, setting: FirmwareIntSetting) -> i32 {
        // SAFETY: `setting.raw()` is a validated `CFG_PARAM_*` scalar enum ID.
        unsafe { ffi::get_cfg_int(setting.raw()) }
    }

    /// Read the configured battery-cell count with semantic validation.
    pub fn battery_cell_count(self) -> Result<BatteryCellCount, SettingsError> {
        let raw = self.get_int(FirmwareIntSetting::BatteryCellCount);
        u16::try_from(raw)
            .ok()
            .and_then(|value| BatteryCellCount::try_new(value).ok())
            .ok_or(SettingsError::InvalidValue)
    }

    /// Read the configured motor pole count with semantic validation.
    pub fn motor_pole_count(self) -> Result<MotorPoleCount, SettingsError> {
        let raw = self.get_int(FirmwareIntSetting::MotorPoleCount);
        u16::try_from(raw)
            .ok()
            .and_then(|value| MotorPoleCount::try_new(value).ok())
            .ok_or(SettingsError::InvalidValue)
    }

    /// Read the configured battery chemistry with semantic validation.
    pub fn battery_chemistry(self) -> Result<BatteryChemistry, SettingsError> {
        BatteryChemistry::from_raw(self.get_int(FirmwareIntSetting::BatteryType))
            .ok_or(SettingsError::InvalidValue)
    }

    /// Read the configured CAN bus baud-rate selector with semantic validation.
    pub fn can_baud_rate(self) -> Result<CanBaudRate, SettingsError> {
        CanBaudRate::from_raw(self.get_int(FirmwareIntSetting::AppCanBaudRate))
            .ok_or(SettingsError::InvalidValue)
    }

    /// Read the configured CAN application mode with semantic validation.
    pub fn can_application_mode(self) -> Result<CanApplicationMode, SettingsError> {
        CanApplicationMode::from_raw(self.get_int(FirmwareIntSetting::AppCanMode))
            .ok_or(SettingsError::InvalidValue)
    }

    /// Read the configured firmware AHRS algorithm with semantic validation.
    pub fn imu_ahrs_mode(self) -> Result<ImuAhrsMode, SettingsError> {
        ImuAhrsMode::from_raw(self.get_int(FirmwareIntSetting::ImuAhrsMode))
            .ok_or(SettingsError::InvalidValue)
    }

    /// Read the configured automatic shutdown policy with semantic validation.
    pub fn shutdown_mode(self) -> Result<ShutdownMode, SettingsError> {
        ShutdownMode::from_raw(self.get_int(FirmwareIntSetting::AppShutdownMode))
            .ok_or(SettingsError::InvalidValue)
    }
}
