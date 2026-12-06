//! Capability-aware safe subsystem constructors.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use crate::ffi;
use crate::{
    AdvancedFoc, AngleDegrees, BatteryCellCount, BatteryChemistry, CanApplicationMode, CanBaudRate,
    CanBus, Charge, Current, DutyCycleLimit, DutyCycleMinimum, ElectricalSpeed, FirmwareInputs,
    FocAudio, FocMotorFluxLinkage, FocMotorInductance, FocMotorResistance, GearRatio,
    ImuAccelerationOffset, ImuAhrsMode, ImuAngularRateOffset, ImuMadgwickBeta,
    ImuMahonyIntegralGain, ImuMahonyProportionalGain, ImuSampleRate, InputCurrent, InputVoltage,
    MotorCurrentLimit, MotorPoleCount, Nvm, NvmCapacity, Ratio, ShutdownMode, TemperatureLimitEnd,
    TemperatureLimitStart, Uart, Voltage, WheelDiameter,
};
use core::fmt;
use vescpkg_rs_sys::{AbiError, Stm32AbiRevision, VescIfCapabilities, VescIfPresence};

/// Observed firmware capabilities used to construct safe subsystem handles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareCapabilities {
    inner: VescIfCapabilities,
}

/// A floating-point firmware setting exposed by the pinned VESC ABI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FirmwareFloatSetting {
    /// Maximum motor current (`CFG_PARAM_l_current_max`).
    MotorCurrentMax,
    /// Minimum motor current (`CFG_PARAM_l_current_min`).
    MotorCurrentMin,
    /// Maximum battery/input current (`CFG_PARAM_l_in_current_max`).
    InputCurrentMax,
    /// Minimum battery/input current (`CFG_PARAM_l_in_current_min`).
    InputCurrentMin,
    /// Absolute motor current ceiling (`CFG_PARAM_l_abs_current_max`).
    AbsoluteCurrentMax,
    /// Minimum electrical speed (`CFG_PARAM_l_min_erpm`).
    MinimumElectricalSpeed,
    /// Maximum electrical speed (`CFG_PARAM_l_max_erpm`).
    MaximumElectricalSpeed,
    /// Electrical-speed ramp start (`CFG_PARAM_l_erpm_start`).
    ElectricalSpeedRampStart,
    /// Maximum electrical speed during braking (`CFG_PARAM_l_max_erpm_fbrake`).
    MaximumElectricalSpeedBrake,
    /// Maximum electrical speed during braking-current control (`CFG_PARAM_l_max_erpm_fbrake_cc`).
    MaximumElectricalSpeedBrakeCurrent,
    /// Minimum input voltage (`CFG_PARAM_l_min_vin`).
    MinimumInputVoltage,
    /// Maximum input voltage (`CFG_PARAM_l_max_vin`).
    MaximumInputVoltage,
    /// Battery cut-start voltage (`CFG_PARAM_l_battery_cut_start`).
    BatteryCutStartVoltage,
    /// Battery cut-end voltage (`CFG_PARAM_l_battery_cut_end`).
    BatteryCutEndVoltage,
    /// MOSFET temperature limit-start threshold.
    MosfetTemperatureStart,
    /// MOSFET temperature limit-end threshold.
    MosfetTemperatureEnd,
    /// Motor temperature limit-start threshold.
    MotorTemperatureStart,
    /// Motor temperature limit-end threshold.
    MotorTemperatureEnd,
    /// Temperature-based acceleration/deceleration threshold.
    TemperatureAccelerationDecrease,
    /// Minimum duty-cycle limit.
    MinDuty,
    /// Maximum duty-cycle limit.
    MaxDuty,
    /// IMU accelerometer confidence decay (`CFG_PARAM_IMU_accel_confidence_decay`).
    ImuAccelerationConfidenceDecay,
    /// Mahony proportional gain (`CFG_PARAM_IMU_mahony_kp`).
    ImuMahonyKp,
    /// Mahony integral gain (`CFG_PARAM_IMU_mahony_ki`).
    ImuMahonyKi,
    /// Madgwick beta gain (`CFG_PARAM_IMU_madgwick_beta`).
    ImuMadgwickBeta,
    /// IMU roll mounting rotation (`CFG_PARAM_IMU_rot_roll`).
    ImuRotationRoll,
    /// IMU pitch mounting rotation (`CFG_PARAM_IMU_rot_pitch`).
    ImuRotationPitch,
    /// IMU yaw mounting rotation (`CFG_PARAM_IMU_rot_yaw`).
    ImuRotationYaw,
    /// IMU sample rate (`CFG_PARAM_IMU_sample_rate`).
    ImuSampleRate,
    /// IMU accelerometer X offset (`CFG_PARAM_IMU_accel_offset_x`).
    ImuAccelerationOffsetX,
    /// IMU accelerometer Y offset (`CFG_PARAM_IMU_accel_offset_y`).
    ImuAccelerationOffsetY,
    /// IMU accelerometer Z offset (`CFG_PARAM_IMU_accel_offset_z`).
    ImuAccelerationOffsetZ,
    /// IMU gyro X offset (`CFG_PARAM_IMU_gyro_offset_x`).
    ImuGyroOffsetX,
    /// IMU gyro Y offset (`CFG_PARAM_IMU_gyro_offset_y`).
    ImuGyroOffsetY,
    /// IMU gyro Z offset (`CFG_PARAM_IMU_gyro_offset_z`).
    ImuGyroOffsetZ,
    /// Gear ratio (`CFG_PARAM_si_gear_ratio`).
    GearRatio,
    /// Wheel diameter (`CFG_PARAM_si_wheel_diameter`).
    WheelDiameter,
    /// Battery capacity in amp-hours (`CFG_PARAM_si_battery_ah`).
    BatteryCapacity,
    /// Motor no-load current (`CFG_PARAM_si_motor_nl_current`).
    MotorNoLoadCurrent,
    /// FOC motor resistance (`CFG_PARAM_foc_motor_r`).
    FocMotorResistance,
    /// FOC motor inductance (`CFG_PARAM_foc_motor_l`).
    FocMotorInductance,
    /// FOC motor flux linkage (`CFG_PARAM_foc_motor_flux_linkage`).
    FocMotorFluxLinkage,
}

impl FirmwareFloatSetting {
    pub(crate) const fn raw(self) -> vescpkg_rs_sys::CfgParam {
        use vescpkg_rs_sys::CfgParam;
        match self {
            Self::MotorCurrentMax => CfgParam::L_CURRENT_MAX,
            Self::MotorCurrentMin => CfgParam::L_CURRENT_MIN,
            Self::InputCurrentMax => CfgParam::L_IN_CURRENT_MAX,
            Self::InputCurrentMin => CfgParam::L_IN_CURRENT_MIN,
            Self::AbsoluteCurrentMax => CfgParam::L_ABS_CURRENT_MAX,
            Self::MinimumElectricalSpeed => CfgParam::L_MIN_ERPM,
            Self::MaximumElectricalSpeed => CfgParam::L_MAX_ERPM,
            Self::ElectricalSpeedRampStart => CfgParam::L_ERPM_START,
            Self::MaximumElectricalSpeedBrake => CfgParam::L_MAX_ERPM_FBRAKE,
            Self::MaximumElectricalSpeedBrakeCurrent => CfgParam::L_MAX_ERPM_FBRAKE_CC,
            Self::MinimumInputVoltage => CfgParam::L_MIN_VIN,
            Self::MaximumInputVoltage => CfgParam::L_MAX_VIN,
            Self::BatteryCutStartVoltage => CfgParam::L_BATTERY_CUT_START,
            Self::BatteryCutEndVoltage => CfgParam::L_BATTERY_CUT_END,
            Self::MosfetTemperatureStart => CfgParam::L_TEMP_FET_START,
            Self::MosfetTemperatureEnd => CfgParam::L_TEMP_FET_END,
            Self::MotorTemperatureStart => CfgParam::L_TEMP_MOTOR_START,
            Self::MotorTemperatureEnd => CfgParam::L_TEMP_MOTOR_END,
            Self::TemperatureAccelerationDecrease => CfgParam::L_TEMP_ACCEL_DEC,
            Self::MinDuty => CfgParam::L_MIN_DUTY,
            Self::MaxDuty => CfgParam::L_MAX_DUTY,
            Self::ImuAccelerationConfidenceDecay => CfgParam::IMU_ACCEL_CONFIDENCE_DECAY,
            Self::ImuMahonyKp => CfgParam::IMU_MAHONY_KP,
            Self::ImuMahonyKi => CfgParam::IMU_MAHONY_KI,
            Self::ImuMadgwickBeta => CfgParam::IMU_MADGWICK_BETA,
            Self::ImuRotationRoll => CfgParam::IMU_ROT_ROLL,
            Self::ImuRotationPitch => CfgParam::IMU_ROT_PITCH,
            Self::ImuRotationYaw => CfgParam::IMU_ROT_YAW,
            Self::ImuSampleRate => CfgParam::IMU_SAMPLE_RATE,
            Self::ImuAccelerationOffsetX => CfgParam::IMU_ACCEL_OFFSET_X,
            Self::ImuAccelerationOffsetY => CfgParam::IMU_ACCEL_OFFSET_Y,
            Self::ImuAccelerationOffsetZ => CfgParam::IMU_ACCEL_OFFSET_Z,
            Self::ImuGyroOffsetX => CfgParam::IMU_GYRO_OFFSET_X,
            Self::ImuGyroOffsetY => CfgParam::IMU_GYRO_OFFSET_Y,
            Self::ImuGyroOffsetZ => CfgParam::IMU_GYRO_OFFSET_Z,
            Self::GearRatio => CfgParam::SI_GEAR_RATIO,
            Self::WheelDiameter => CfgParam::SI_WHEEL_DIAMETER,
            Self::BatteryCapacity => CfgParam::SI_BATTERY_AH,
            Self::MotorNoLoadCurrent => CfgParam::SI_MOTOR_NL_CURRENT,
            Self::FocMotorResistance => CfgParam::FOC_MOTOR_R,
            Self::FocMotorInductance => CfgParam::FOC_MOTOR_L,
            Self::FocMotorFluxLinkage => CfgParam::FOC_MOTOR_FLUX_LINKAGE,
        }
    }
}

/// An integer firmware setting exposed by the pinned VESC ABI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FirmwareIntSetting {
    /// CAN application mode (`CFG_PARAM_app_can_mode`).
    AppCanMode,
    /// CAN bus baud-rate selector (`CFG_PARAM_app_can_baud_rate`).
    AppCanBaudRate,
    /// IMU AHRS algorithm selector (`CFG_PARAM_IMU_ahrs_mode`).
    ImuAhrsMode,
    /// Application shutdown mode (`CFG_PARAM_app_shutdown_mode`).
    AppShutdownMode,
    /// Motor pole count (`CFG_PARAM_si_motor_poles`).
    MotorPoleCount,
    /// Battery chemistry selector (`CFG_PARAM_si_battery_type`).
    BatteryType,
    /// Battery cell count (`CFG_PARAM_si_battery_cells`).
    BatteryCellCount,
}

impl FirmwareIntSetting {
    const fn raw(self) -> vescpkg_rs_sys::CfgParam {
        use vescpkg_rs_sys::CfgParam;
        match self {
            Self::AppCanMode => CfgParam::APP_CAN_MODE,
            Self::AppCanBaudRate => CfgParam::APP_CAN_BAUD_RATE,
            Self::ImuAhrsMode => CfgParam::IMU_AHRS_MODE,
            Self::AppShutdownMode => CfgParam::APP_SHUTDOWN_MODE,
            Self::MotorPoleCount => CfgParam::SI_MOTOR_POLES,
            Self::BatteryType => CfgParam::SI_BATTERY_TYPE,
            Self::BatteryCellCount => CfgParam::SI_BATTERY_CELLS,
        }
    }

    #[must_use]
    fn accepts(self, value: i32) -> bool {
        match self {
            Self::AppCanMode => CanApplicationMode::from_raw(value).is_some(),
            Self::AppCanBaudRate => CanBaudRate::from_raw(value).is_some(),
            Self::ImuAhrsMode => ImuAhrsMode::from_raw(value).is_some(),
            Self::AppShutdownMode => ShutdownMode::from_raw(value).is_some(),
            Self::MotorPoleCount => u16::try_from(value)
                .ok()
                .and_then(|value| MotorPoleCount::try_new(value).ok())
                .is_some(),
            Self::BatteryType => BatteryChemistry::from_raw(value).is_some(),
            Self::BatteryCellCount => u16::try_from(value)
                .ok()
                .and_then(|value| BatteryCellCount::try_new(value).ok())
                .is_some(),
        }
    }
}

/// Error returned when firmware rejects a settings write or persistence request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsError {
    /// The firmware rejected the requested operation.
    Rejected {
        /// Operation rejected by firmware.
        operation: &'static str,
    },
    /// The requested value cannot be represented as a live setting.
    InvalidValue,
}

impl fmt::Display for SettingsError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            #[cfg(any(test, feature = "fmt"))]
            Self::Rejected { operation } => write!(formatter, "firmware rejected {operation}"),
            #[cfg(not(any(test, feature = "fmt")))]
            Self::Rejected { .. } => formatter.write_str("firmware rejected setting operation"),
            Self::InvalidValue => formatter.write_str("setting value is invalid"),
        }
    }
}

impl core::error::Error for SettingsError {}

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

    /// Write a floating-point setting to live firmware state.
    pub fn set_float(
        self,
        _effects: &crate::FirmwareEffects,
        setting: FirmwareFloatSetting,
        value: f32,
    ) -> Result<(), SettingsError> {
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

    /// Update the live motor-current ceiling; persistence still requires [`Self::store`].
    pub fn set_motor_current_max(
        self,
        effects: &crate::FirmwareEffects,
        limit: MotorCurrentLimit,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MotorCurrentMax,
            limit.current().as_amps(),
        )
    }

    /// Update the live motor-current floor magnitude; persistence still requires [`Self::store`].
    pub fn set_motor_current_min(
        self,
        effects: &crate::FirmwareEffects,
        limit: MotorCurrentLimit,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MotorCurrentMin,
            -limit.current().as_amps(),
        )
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
    pub fn imu_sample_rate(self) -> ImuSampleRate {
        ImuSampleRate::new(crate::SampleRate::from_hertz(
            self.get_float(FirmwareFloatSetting::ImuSampleRate),
        ))
    }

    /// Read the configured IMU roll mounting rotation.
    #[must_use]
    pub fn imu_rotation_roll(self) -> AngleDegrees {
        AngleDegrees::from_degrees(self.get_float(FirmwareFloatSetting::ImuRotationRoll))
    }

    /// Read the configured IMU pitch mounting rotation.
    #[must_use]
    pub fn imu_rotation_pitch(self) -> AngleDegrees {
        AngleDegrees::from_degrees(self.get_float(FirmwareFloatSetting::ImuRotationPitch))
    }

    /// Read the configured IMU yaw mounting rotation.
    #[must_use]
    pub fn imu_rotation_yaw(self) -> AngleDegrees {
        AngleDegrees::from_degrees(self.get_float(FirmwareFloatSetting::ImuRotationYaw))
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
    pub fn wheel_diameter(self) -> WheelDiameter {
        WheelDiameter::new(crate::Distance::from_meters(
            self.get_float(FirmwareFloatSetting::WheelDiameter),
        ))
    }

    /// Read the configured FOC motor resistance.
    #[must_use]
    pub fn foc_motor_resistance(self) -> FocMotorResistance {
        FocMotorResistance::new(crate::Resistance::from_ohms(
            self.get_float(FirmwareFloatSetting::FocMotorResistance),
        ))
    }

    /// Read the configured FOC motor inductance.
    #[must_use]
    pub fn foc_motor_inductance(self) -> FocMotorInductance {
        FocMotorInductance::new(crate::Inductance::from_henries(
            self.get_float(FirmwareFloatSetting::FocMotorInductance),
        ))
    }

    /// Read the configured FOC motor flux linkage.
    #[must_use]
    pub fn foc_motor_flux_linkage(self) -> FocMotorFluxLinkage {
        FocMotorFluxLinkage::new(crate::FluxLinkage::from_webers(
            self.get_float(FirmwareFloatSetting::FocMotorFluxLinkage),
        ))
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

    /// Update the live battery/input current ceiling; persistence still requires [`Self::store`].
    pub fn set_input_current_max(
        self,
        effects: &crate::FirmwareEffects,
        current: InputCurrent,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::InputCurrentMax,
            current.current().as_amps(),
        )
    }

    /// Update the live minimum battery/input current; persistence still requires [`Self::store`].
    pub fn set_input_current_min(
        self,
        effects: &crate::FirmwareEffects,
        current: InputCurrent,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::InputCurrentMin,
            current.current().as_amps(),
        )
    }

    /// Update the live absolute motor-current ceiling; persistence still requires [`Self::store`].
    pub fn set_absolute_current_max(
        self,
        effects: &crate::FirmwareEffects,
        limit: MotorCurrentLimit,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::AbsoluteCurrentMax,
            limit.current().as_amps(),
        )
    }

    /// Update the live minimum electrical speed; persistence still requires [`Self::store`].
    pub fn set_minimum_electrical_speed(
        self,
        effects: &crate::FirmwareEffects,
        speed: ElectricalSpeed,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MinimumElectricalSpeed,
            speed.rpm().as_revolutions_per_minute(),
        )
    }

    /// Update the live maximum electrical speed; persistence still requires [`Self::store`].
    pub fn set_maximum_electrical_speed(
        self,
        effects: &crate::FirmwareEffects,
        speed: ElectricalSpeed,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MaximumElectricalSpeed,
            speed.rpm().as_revolutions_per_minute(),
        )
    }

    /// Update the live electrical-speed ramp-start threshold; persistence still requires [`Self::store`].
    pub fn set_electrical_speed_ramp_start(
        self,
        effects: &crate::FirmwareEffects,
        speed: ElectricalSpeed,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::ElectricalSpeedRampStart,
            speed.rpm().as_revolutions_per_minute(),
        )
    }

    /// Update the live braking electrical-speed ceiling; persistence still requires [`Self::store`].
    pub fn set_maximum_electrical_speed_brake(
        self,
        effects: &crate::FirmwareEffects,
        speed: ElectricalSpeed,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MaximumElectricalSpeedBrake,
            speed.rpm().as_revolutions_per_minute(),
        )
    }

    /// Update the live brake-current electrical-speed ceiling; persistence still requires [`Self::store`].
    pub fn set_maximum_electrical_speed_brake_current(
        self,
        effects: &crate::FirmwareEffects,
        speed: ElectricalSpeed,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MaximumElectricalSpeedBrakeCurrent,
            speed.rpm().as_revolutions_per_minute(),
        )
    }

    /// Update the live firmware IMU sample rate; persistence still requires [`Self::store`].
    pub fn set_imu_sample_rate(
        self,
        effects: &crate::FirmwareEffects,
        rate: ImuSampleRate,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::ImuSampleRate,
            rate.sample_rate().as_hertz(),
        )
    }

    /// Update the live IMU roll mounting rotation; persistence still requires [`Self::store`].
    pub fn set_imu_rotation_roll(
        self,
        effects: &crate::FirmwareEffects,
        angle: AngleDegrees,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::ImuRotationRoll,
            angle.as_degrees(),
        )
    }

    /// Update the live IMU pitch mounting rotation; persistence still requires [`Self::store`].
    pub fn set_imu_rotation_pitch(
        self,
        effects: &crate::FirmwareEffects,
        angle: AngleDegrees,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::ImuRotationPitch,
            angle.as_degrees(),
        )
    }

    /// Update the live IMU yaw mounting rotation; persistence still requires [`Self::store`].
    pub fn set_imu_rotation_yaw(
        self,
        effects: &crate::FirmwareEffects,
        angle: AngleDegrees,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::ImuRotationYaw,
            angle.as_degrees(),
        )
    }

    /// Update the live IMU accelerometer-confidence decay ratio; persistence still requires [`Self::store`].
    pub fn set_imu_acceleration_confidence_decay(
        self,
        effects: &crate::FirmwareEffects,
        decay: Ratio,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::ImuAccelerationConfidenceDecay,
            decay.as_ratio(),
        )
    }

    /// Update the live firmware Mahony proportional gain; persistence still requires [`Self::store`].
    pub fn set_imu_mahony_proportional_gain(
        self,
        effects: &crate::FirmwareEffects,
        gain: ImuMahonyProportionalGain,
    ) -> Result<(), SettingsError> {
        self.set_float(effects, FirmwareFloatSetting::ImuMahonyKp, gain.value())
    }

    /// Update the live firmware Mahony integral gain; persistence still requires [`Self::store`].
    pub fn set_imu_mahony_integral_gain(
        self,
        effects: &crate::FirmwareEffects,
        gain: ImuMahonyIntegralGain,
    ) -> Result<(), SettingsError> {
        self.set_float(effects, FirmwareFloatSetting::ImuMahonyKi, gain.value())
    }

    /// Update the live firmware Madgwick beta gain; persistence still requires [`Self::store`].
    pub fn set_imu_madgwick_beta(
        self,
        effects: &crate::FirmwareEffects,
        beta: ImuMadgwickBeta,
    ) -> Result<(), SettingsError> {
        self.set_float(effects, FirmwareFloatSetting::ImuMadgwickBeta, beta.value())
    }

    /// Update the live firmware IMU accelerometer X offset; persistence still requires [`Self::store`].
    pub fn set_imu_acceleration_offset_x(
        self,
        effects: &crate::FirmwareEffects,
        offset: ImuAccelerationOffset,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::ImuAccelerationOffsetX,
            offset.as_g(),
        )
    }

    /// Update the live firmware IMU accelerometer Y offset; persistence still requires [`Self::store`].
    pub fn set_imu_acceleration_offset_y(
        self,
        effects: &crate::FirmwareEffects,
        offset: ImuAccelerationOffset,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::ImuAccelerationOffsetY,
            offset.as_g(),
        )
    }

    /// Update the live firmware IMU accelerometer Z offset; persistence still requires [`Self::store`].
    pub fn set_imu_acceleration_offset_z(
        self,
        effects: &crate::FirmwareEffects,
        offset: ImuAccelerationOffset,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::ImuAccelerationOffsetZ,
            offset.as_g(),
        )
    }

    /// Update the live firmware IMU gyroscope X offset; persistence still requires [`Self::store`].
    pub fn set_imu_gyro_offset_x(
        self,
        effects: &crate::FirmwareEffects,
        offset: ImuAngularRateOffset,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::ImuGyroOffsetX,
            offset.as_degrees_per_second(),
        )
    }

    /// Update the live firmware IMU gyroscope Y offset; persistence still requires [`Self::store`].
    pub fn set_imu_gyro_offset_y(
        self,
        effects: &crate::FirmwareEffects,
        offset: ImuAngularRateOffset,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::ImuGyroOffsetY,
            offset.as_degrees_per_second(),
        )
    }

    /// Update the live firmware IMU gyroscope Z offset; persistence still requires [`Self::store`].
    pub fn set_imu_gyro_offset_z(
        self,
        effects: &crate::FirmwareEffects,
        offset: ImuAngularRateOffset,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::ImuGyroOffsetZ,
            offset.as_degrees_per_second(),
        )
    }

    /// Update the live gear ratio; persistence still requires [`Self::store`].
    pub fn set_gear_ratio(
        self,
        effects: &crate::FirmwareEffects,
        ratio: GearRatio,
    ) -> Result<(), SettingsError> {
        self.set_float(effects, FirmwareFloatSetting::GearRatio, ratio.as_f32())
    }

    /// Update the live wheel diameter; persistence still requires [`Self::store`].
    pub fn set_wheel_diameter(
        self,
        effects: &crate::FirmwareEffects,
        diameter: WheelDiameter,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::WheelDiameter,
            diameter.distance().as_meters(),
        )
    }

    /// Update the live FOC motor resistance; persistence still requires [`Self::store`].
    pub fn set_foc_motor_resistance(
        self,
        effects: &crate::FirmwareEffects,
        resistance: FocMotorResistance,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::FocMotorResistance,
            resistance.resistance().as_ohms(),
        )
    }

    /// Update the live FOC motor inductance; persistence still requires [`Self::store`].
    pub fn set_foc_motor_inductance(
        self,
        effects: &crate::FirmwareEffects,
        inductance: FocMotorInductance,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::FocMotorInductance,
            inductance.inductance().as_henries(),
        )
    }

    /// Update the live FOC motor flux linkage; persistence still requires [`Self::store`].
    pub fn set_foc_motor_flux_linkage(
        self,
        effects: &crate::FirmwareEffects,
        flux_linkage: FocMotorFluxLinkage,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::FocMotorFluxLinkage,
            flux_linkage.flux_linkage().as_webers(),
        )
    }

    /// Update the live battery capacity; persistence still requires [`Self::store`].
    pub fn set_battery_capacity(
        self,
        effects: &crate::FirmwareEffects,
        capacity: Charge,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::BatteryCapacity,
            capacity.as_amp_hours(),
        )
    }

    /// Update the live motor no-load current; persistence still requires [`Self::store`].
    pub fn set_motor_no_load_current(
        self,
        effects: &crate::FirmwareEffects,
        current: InputCurrent,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MotorNoLoadCurrent,
            current.current().as_amps(),
        )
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

    /// Update the live minimum input-voltage cut threshold; persistence still requires [`Self::store`].
    pub fn set_input_voltage_min(
        self,
        effects: &crate::FirmwareEffects,
        voltage: InputVoltage,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MinimumInputVoltage,
            voltage.voltage().as_volts(),
        )
    }

    /// Update the live maximum input-voltage cut threshold; persistence still requires [`Self::store`].
    pub fn set_input_voltage_max(
        self,
        effects: &crate::FirmwareEffects,
        voltage: InputVoltage,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MaximumInputVoltage,
            voltage.voltage().as_volts(),
        )
    }

    /// Update the live battery cut-start voltage; persistence still requires [`Self::store`].
    pub fn set_battery_cut_start_voltage(
        self,
        effects: &crate::FirmwareEffects,
        voltage: InputVoltage,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::BatteryCutStartVoltage,
            voltage.voltage().as_volts(),
        )
    }

    /// Update the live battery cut-end voltage; persistence still requires [`Self::store`].
    pub fn set_battery_cut_end_voltage(
        self,
        effects: &crate::FirmwareEffects,
        voltage: InputVoltage,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::BatteryCutEndVoltage,
            voltage.voltage().as_volts(),
        )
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

    /// Update the live MOSFET temperature limit-start threshold; persistence still requires [`Self::store`].
    pub fn set_mosfet_temperature_start(
        self,
        effects: &crate::FirmwareEffects,
        temperature: TemperatureLimitStart,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MosfetTemperatureStart,
            temperature.temperature().as_degrees_celsius(),
        )
    }

    /// Update the live MOSFET temperature limit-end threshold; persistence still requires [`Self::store`].
    pub fn set_mosfet_temperature_end(
        self,
        effects: &crate::FirmwareEffects,
        temperature: TemperatureLimitEnd,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MosfetTemperatureEnd,
            temperature.temperature().as_degrees_celsius(),
        )
    }

    /// Update the live motor temperature limit-start threshold; persistence still requires [`Self::store`].
    pub fn set_motor_temperature_start(
        self,
        effects: &crate::FirmwareEffects,
        temperature: TemperatureLimitStart,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MotorTemperatureStart,
            temperature.temperature().as_degrees_celsius(),
        )
    }

    /// Update the live motor temperature limit-end threshold; persistence still requires [`Self::store`].
    pub fn set_motor_temperature_end(
        self,
        effects: &crate::FirmwareEffects,
        temperature: TemperatureLimitEnd,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MotorTemperatureEnd,
            temperature.temperature().as_degrees_celsius(),
        )
    }

    /// Read the normalized acceleration/deceleration temperature adjustment.
    #[must_use]
    pub fn temperature_acceleration_decrease(self) -> Ratio {
        Ratio::clamped(self.get_float(FirmwareFloatSetting::TemperatureAccelerationDecrease))
    }

    /// Update the normalized acceleration/deceleration temperature adjustment; persistence still requires [`Self::store`].
    pub fn set_temperature_acceleration_decrease(
        self,
        effects: &crate::FirmwareEffects,
        decrease: Ratio,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::TemperatureAccelerationDecrease,
            decrease.as_ratio(),
        )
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

    /// Update the live duty-cycle limit; persistence still requires [`Self::store`].
    pub fn set_duty_cycle_limit(
        self,
        effects: &crate::FirmwareEffects,
        limit: DutyCycleLimit,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MaxDuty,
            limit.ratio().as_ratio(),
        )
    }

    /// Update the live minimum duty-cycle threshold; persistence still requires [`Self::store`].
    pub fn set_duty_cycle_minimum(
        self,
        effects: &crate::FirmwareEffects,
        minimum: DutyCycleMinimum,
    ) -> Result<(), SettingsError> {
        self.set_float(
            effects,
            FirmwareFloatSetting::MinDuty,
            minimum.ratio().as_ratio(),
        )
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

    /// Write an integer setting to live firmware state.
    pub fn set_int(
        self,
        _effects: &crate::FirmwareEffects,
        setting: FirmwareIntSetting,
        value: i32,
    ) -> Result<(), SettingsError> {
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
    pub fn set_battery_cell_count(
        self,
        effects: &crate::FirmwareEffects,
        count: BatteryCellCount,
    ) -> Result<(), SettingsError> {
        self.set_int(
            effects,
            FirmwareIntSetting::BatteryCellCount,
            i32::from(count.as_u16()),
        )
    }

    /// Write a checked motor pole count; persistence still requires [`Self::store`].
    pub fn set_motor_pole_count(
        self,
        effects: &crate::FirmwareEffects,
        count: MotorPoleCount,
    ) -> Result<(), SettingsError> {
        self.set_int(
            effects,
            FirmwareIntSetting::MotorPoleCount,
            i32::from(count.as_u16()),
        )
    }

    /// Write a checked battery chemistry; persistence still requires [`Self::store`].
    pub fn set_battery_chemistry(
        self,
        effects: &crate::FirmwareEffects,
        chemistry: BatteryChemistry,
    ) -> Result<(), SettingsError> {
        self.set_int(
            effects,
            FirmwareIntSetting::BatteryType,
            i32::from(chemistry.as_u8()),
        )
    }

    /// Write a checked CAN bus baud-rate selector; persistence still requires [`Self::store`].
    pub fn set_can_baud_rate(
        self,
        effects: &crate::FirmwareEffects,
        baud_rate: CanBaudRate,
    ) -> Result<(), SettingsError> {
        self.set_int(
            effects,
            FirmwareIntSetting::AppCanBaudRate,
            i32::from(baud_rate.as_u8()),
        )
    }

    /// Write a checked CAN application mode; persistence still requires [`Self::store`].
    pub fn set_can_application_mode(
        self,
        effects: &crate::FirmwareEffects,
        mode: CanApplicationMode,
    ) -> Result<(), SettingsError> {
        self.set_int(
            effects,
            FirmwareIntSetting::AppCanMode,
            i32::from(mode.as_u8()),
        )
    }

    /// Write a checked firmware AHRS algorithm; persistence still requires [`Self::store`].
    pub fn set_imu_ahrs_mode(
        self,
        effects: &crate::FirmwareEffects,
        mode: ImuAhrsMode,
    ) -> Result<(), SettingsError> {
        self.set_int(
            effects,
            FirmwareIntSetting::ImuAhrsMode,
            i32::from(mode.as_u8()),
        )
    }

    /// Write a checked automatic shutdown policy; persistence still requires [`Self::store`].
    pub fn set_shutdown_mode(
        self,
        effects: &crate::FirmwareEffects,
        mode: ShutdownMode,
    ) -> Result<(), SettingsError> {
        self.set_int(
            effects,
            FirmwareIntSetting::AppShutdownMode,
            i32::from(mode.as_u8()),
        )
    }

    /// Persist all accepted setting writes in firmware storage.
    pub fn store(self, _effects: &crate::FirmwareEffects) -> Result<(), SettingsError> {
        // SAFETY: `store_cfg` takes no pointers and persists firmware config through `VESC_IF`.
        unsafe { ffi::store_cfg() }
            .then_some(())
            .ok_or(SettingsError::Rejected {
                operation: "settings persistence",
            })
    }
}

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
        FirmwareSettings::new().set_float(self.effects, setting, value)
    }

    /// Update the live motor-current ceiling; persistence still requires [`Self::store`].
    pub fn set_motor_current_max(self, limit: MotorCurrentLimit) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_motor_current_max(self.effects, limit)
    }

    /// Update the live motor-current floor magnitude; persistence still requires [`Self::store`].
    pub fn set_motor_current_min(self, limit: MotorCurrentLimit) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_motor_current_min(self.effects, limit)
    }

    /// Update the live battery/input current ceiling; persistence still requires [`Self::store`].
    pub fn set_input_current_max(self, current: InputCurrent) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_input_current_max(self.effects, current)
    }

    /// Update the live minimum battery/input current; persistence still requires [`Self::store`].
    pub fn set_input_current_min(self, current: InputCurrent) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_input_current_min(self.effects, current)
    }

    /// Update the live absolute motor-current ceiling; persistence still requires [`Self::store`].
    pub fn set_absolute_current_max(self, limit: MotorCurrentLimit) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_absolute_current_max(self.effects, limit)
    }

    /// Update the live minimum electrical speed; persistence still requires [`Self::store`].
    pub fn set_minimum_electrical_speed(self, speed: ElectricalSpeed) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_minimum_electrical_speed(self.effects, speed)
    }

    /// Update the live maximum electrical speed; persistence still requires [`Self::store`].
    pub fn set_maximum_electrical_speed(self, speed: ElectricalSpeed) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_maximum_electrical_speed(self.effects, speed)
    }

    /// Update the live electrical-speed ramp-start threshold; persistence still requires [`Self::store`].
    pub fn set_electrical_speed_ramp_start(
        self,
        speed: ElectricalSpeed,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_electrical_speed_ramp_start(self.effects, speed)
    }

    /// Update the live braking electrical-speed ceiling; persistence still requires [`Self::store`].
    pub fn set_maximum_electrical_speed_brake(
        self,
        speed: ElectricalSpeed,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_maximum_electrical_speed_brake(self.effects, speed)
    }

    /// Update the live brake-current electrical-speed ceiling; persistence still requires [`Self::store`].
    pub fn set_maximum_electrical_speed_brake_current(
        self,
        speed: ElectricalSpeed,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_maximum_electrical_speed_brake_current(self.effects, speed)
    }

    /// Update the live firmware IMU sample rate; persistence still requires [`Self::store`].
    pub fn set_imu_sample_rate(self, rate: ImuSampleRate) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_sample_rate(self.effects, rate)
    }

    /// Update the live IMU roll mounting rotation; persistence still requires [`Self::store`].
    pub fn set_imu_rotation_roll(self, angle: AngleDegrees) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_rotation_roll(self.effects, angle)
    }

    /// Update the live IMU pitch mounting rotation; persistence still requires [`Self::store`].
    pub fn set_imu_rotation_pitch(self, angle: AngleDegrees) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_rotation_pitch(self.effects, angle)
    }

    /// Update the live IMU yaw mounting rotation; persistence still requires [`Self::store`].
    pub fn set_imu_rotation_yaw(self, angle: AngleDegrees) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_rotation_yaw(self.effects, angle)
    }

    /// Update the live IMU accelerometer-confidence decay ratio; persistence still requires [`Self::store`].
    pub fn set_imu_acceleration_confidence_decay(self, decay: Ratio) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_acceleration_confidence_decay(self.effects, decay)
    }

    /// Update the live firmware Mahony proportional gain; persistence still requires [`Self::store`].
    pub fn set_imu_mahony_proportional_gain(
        self,
        gain: ImuMahonyProportionalGain,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_mahony_proportional_gain(self.effects, gain)
    }

    /// Update the live firmware Mahony integral gain; persistence still requires [`Self::store`].
    pub fn set_imu_mahony_integral_gain(
        self,
        gain: ImuMahonyIntegralGain,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_mahony_integral_gain(self.effects, gain)
    }

    /// Update the live firmware Madgwick beta gain; persistence still requires [`Self::store`].
    pub fn set_imu_madgwick_beta(self, beta: ImuMadgwickBeta) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_madgwick_beta(self.effects, beta)
    }

    /// Update the live firmware IMU accelerometer X offset; persistence still requires [`Self::store`].
    pub fn set_imu_acceleration_offset_x(
        self,
        offset: ImuAccelerationOffset,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_acceleration_offset_x(self.effects, offset)
    }

    /// Update the live firmware IMU accelerometer Y offset; persistence still requires [`Self::store`].
    pub fn set_imu_acceleration_offset_y(
        self,
        offset: ImuAccelerationOffset,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_acceleration_offset_y(self.effects, offset)
    }

    /// Update the live firmware IMU accelerometer Z offset; persistence still requires [`Self::store`].
    pub fn set_imu_acceleration_offset_z(
        self,
        offset: ImuAccelerationOffset,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_acceleration_offset_z(self.effects, offset)
    }

    /// Update the live firmware IMU gyroscope X offset; persistence still requires [`Self::store`].
    pub fn set_imu_gyro_offset_x(self, offset: ImuAngularRateOffset) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_gyro_offset_x(self.effects, offset)
    }

    /// Update the live firmware IMU gyroscope Y offset; persistence still requires [`Self::store`].
    pub fn set_imu_gyro_offset_y(self, offset: ImuAngularRateOffset) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_gyro_offset_y(self.effects, offset)
    }

    /// Update the live firmware IMU gyroscope Z offset; persistence still requires [`Self::store`].
    pub fn set_imu_gyro_offset_z(self, offset: ImuAngularRateOffset) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_gyro_offset_z(self.effects, offset)
    }

    /// Update the live gear ratio; persistence still requires [`Self::store`].
    pub fn set_gear_ratio(self, ratio: GearRatio) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_gear_ratio(self.effects, ratio)
    }

    /// Update the live wheel diameter; persistence still requires [`Self::store`].
    pub fn set_wheel_diameter(self, diameter: WheelDiameter) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_wheel_diameter(self.effects, diameter)
    }

    /// Update the live FOC motor resistance; persistence still requires [`Self::store`].
    pub fn set_foc_motor_resistance(
        self,
        resistance: FocMotorResistance,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_foc_motor_resistance(self.effects, resistance)
    }

    /// Update the live FOC motor inductance; persistence still requires [`Self::store`].
    pub fn set_foc_motor_inductance(
        self,
        inductance: FocMotorInductance,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_foc_motor_inductance(self.effects, inductance)
    }

    /// Update the live FOC motor flux linkage; persistence still requires [`Self::store`].
    pub fn set_foc_motor_flux_linkage(
        self,
        flux_linkage: FocMotorFluxLinkage,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_foc_motor_flux_linkage(self.effects, flux_linkage)
    }

    /// Update the live battery capacity; persistence still requires [`Self::store`].
    pub fn set_battery_capacity(self, capacity: Charge) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_battery_capacity(self.effects, capacity)
    }

    /// Update the live motor no-load current; persistence still requires [`Self::store`].
    pub fn set_motor_no_load_current(self, current: InputCurrent) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_motor_no_load_current(self.effects, current)
    }

    /// Update the live minimum input-voltage cut threshold; persistence still requires [`Self::store`].
    pub fn set_input_voltage_min(self, voltage: InputVoltage) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_input_voltage_min(self.effects, voltage)
    }

    /// Update the live maximum input-voltage cut threshold; persistence still requires [`Self::store`].
    pub fn set_input_voltage_max(self, voltage: InputVoltage) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_input_voltage_max(self.effects, voltage)
    }

    /// Update the live battery cut-start voltage; persistence still requires [`Self::store`].
    pub fn set_battery_cut_start_voltage(self, voltage: InputVoltage) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_battery_cut_start_voltage(self.effects, voltage)
    }

    /// Update the live battery cut-end voltage; persistence still requires [`Self::store`].
    pub fn set_battery_cut_end_voltage(self, voltage: InputVoltage) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_battery_cut_end_voltage(self.effects, voltage)
    }

    /// Update the live MOSFET temperature limit-start threshold; persistence still requires [`Self::store`].
    pub fn set_mosfet_temperature_start(
        self,
        temperature: TemperatureLimitStart,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_mosfet_temperature_start(self.effects, temperature)
    }

    /// Update the live MOSFET temperature limit-end threshold; persistence still requires [`Self::store`].
    pub fn set_mosfet_temperature_end(
        self,
        temperature: TemperatureLimitEnd,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_mosfet_temperature_end(self.effects, temperature)
    }

    /// Update the live motor temperature limit-start threshold; persistence still requires [`Self::store`].
    pub fn set_motor_temperature_start(
        self,
        temperature: TemperatureLimitStart,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_motor_temperature_start(self.effects, temperature)
    }

    /// Update the live motor temperature limit-end threshold; persistence still requires [`Self::store`].
    pub fn set_motor_temperature_end(
        self,
        temperature: TemperatureLimitEnd,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_motor_temperature_end(self.effects, temperature)
    }

    /// Update the normalized acceleration/deceleration temperature adjustment; persistence still requires [`Self::store`].
    pub fn set_temperature_acceleration_decrease(
        self,
        decrease: Ratio,
    ) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_temperature_acceleration_decrease(self.effects, decrease)
    }

    /// Update the live duty-cycle limit; persistence still requires [`Self::store`].
    pub fn set_duty_cycle_limit(self, limit: DutyCycleLimit) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_duty_cycle_limit(self.effects, limit)
    }

    /// Update the live minimum duty-cycle threshold; persistence still requires [`Self::store`].
    pub fn set_duty_cycle_minimum(self, minimum: DutyCycleMinimum) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_duty_cycle_minimum(self.effects, minimum)
    }

    /// Write an integer setting to live firmware state.
    pub fn set_int(self, setting: FirmwareIntSetting, value: i32) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_int(self.effects, setting, value)
    }

    /// Write a checked battery-cell count to live firmware state.
    pub fn set_battery_cell_count(self, count: BatteryCellCount) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_battery_cell_count(self.effects, count)
    }

    /// Write a checked motor pole count; persistence still requires [`Self::store`].
    pub fn set_motor_pole_count(self, count: MotorPoleCount) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_motor_pole_count(self.effects, count)
    }

    /// Write a checked battery chemistry; persistence still requires [`Self::store`].
    pub fn set_battery_chemistry(self, chemistry: BatteryChemistry) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_battery_chemistry(self.effects, chemistry)
    }

    /// Write a checked CAN bus baud-rate selector; persistence still requires [`Self::store`].
    pub fn set_can_baud_rate(self, baud_rate: CanBaudRate) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_can_baud_rate(self.effects, baud_rate)
    }

    /// Write a checked CAN application mode; persistence still requires [`Self::store`].
    pub fn set_can_application_mode(self, mode: CanApplicationMode) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_can_application_mode(self.effects, mode)
    }

    /// Write a checked firmware AHRS algorithm; persistence still requires [`Self::store`].
    pub fn set_imu_ahrs_mode(self, mode: ImuAhrsMode) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_imu_ahrs_mode(self.effects, mode)
    }

    /// Write a checked automatic shutdown policy; persistence still requires [`Self::store`].
    pub fn set_shutdown_mode(self, mode: ShutdownMode) -> Result<(), SettingsError> {
        FirmwareSettings::new().set_shutdown_mode(self.effects, mode)
    }

    /// Persist all accepted setting writes in firmware storage.
    pub fn store(self) -> Result<(), SettingsError> {
        FirmwareSettings::new().store(self.effects)
    }
}

impl FirmwareCapabilities {
    /// Inspect the active firmware ABI capabilities for the current execution target.
    ///
    /// On STM32 ARM targets this snapshots [`vescpkg_rs_sys::VescIfAbi::FIELD_COUNT`]
    /// slots from `VESC_IF` assuming firmware zero-pads its `.vesc_if` region;
    /// for custom or truncated tables with a shorter mapped span, pass a verified
    /// slot count to `vescpkg_rs_sys::raw::vesc_if_presence_from` (or a bounded
    /// word slice to `VescIfPresence::from_words`) before calling [`Self::new`].
    pub(crate) fn current() -> Self {
        #[cfg(all(not(test), target_arch = "arm"))]
        {
            // SAFETY: on VESC ARM targets, `VescIfAbi::BASE_ADDR` points to the
            // live firmware function table of `VescIfAbi::FIELD_COUNT` 32-bit slots.
            let presence = unsafe { crate::ffi::vesc_if_presence() };
            Self::new(presence)
        }
        #[cfg(all(not(test), feature = "test-support", not(target_arch = "arm")))]
        {
            Self::new(crate::test_ffi::presence())
        }
        #[cfg(any(test, all(not(feature = "test-support"), not(target_arch = "arm"))))]
        {
            Self::new(VescIfPresence::empty())
        }
    }

    /// Construct capabilities from one bounded table-presence snapshot.
    #[must_use]
    pub(crate) const fn new(presence: VescIfPresence) -> Self {
        Self {
            inner: VescIfCapabilities::new(presence),
        }
    }

    /// Return the observed slot presence used by this value.
    #[must_use]
    pub const fn presence(self) -> VescIfPresence {
        self.inner.presence()
    }

    /// Return the descriptive revision inferred from observed pointers.
    #[must_use]
    pub fn revision(self) -> Stm32AbiRevision {
        self.inner.revision()
    }

    /// Construct the complete motor telemetry capability after proving that
    /// every required motor read slot is present.
    pub fn motor_telemetry(self) -> Result<crate::FirmwareMotorTelemetry, AbiError> {
        self.inner
            .motor_telemetry()
            .map(|_| crate::FirmwareMotorTelemetry::new())
    }

    /// Construct the complete motor-command capability after proving that
    /// every required motor command slot is present.
    pub fn motor(self) -> Result<crate::FirmwareMotorOutput, AbiError> {
        self.inner
            .motor()
            .map(|_| crate::FirmwareMotorOutput::new())
    }

    /// Construct a CAN handle only when its observed transmit entry exists.
    pub fn can_bus(self) -> Result<CanBus, AbiError> {
        self.inner.can().map(|_| CanBus::new())
    }

    /// Construct an NVM handle only when its observed read entry exists.
    pub fn nvm(self) -> Result<Nvm, AbiError> {
        self.inner.nvm().map(|_| Nvm::new())
    }

    /// Construct a controller input handle only when its required remote-state and timeout
    /// entries exist.
    ///
    /// Individual input operations still report `InputError::Unsupported` for optional
    /// firmware entries such as PPM, backup storage, and shutdown inhibition.
    pub fn inputs(self) -> Result<FirmwareInputs, AbiError> {
        self.inner.inputs().map(|_| FirmwareInputs::new())
    }

    /// Require controller input support for a constructor that cannot operate without it.
    pub fn require_inputs(self) -> Result<FirmwareInputs, AbiError> {
        self.inner.require_inputs().map(|_| FirmwareInputs::new())
    }

    /// Construct NVM with a separately discovered byte capacity.
    pub fn nvm_with_capacity(self, capacity: NvmCapacity) -> Result<Nvm, AbiError> {
        self.inner.nvm().map(|_| Nvm::with_capacity(capacity))
    }

    /// Construct an FOC audio handle only when its observed beep entry exists.
    pub fn audio(self) -> Result<FocAudio, AbiError> {
        self.inner.audio().map(|_| FocAudio::new())
    }

    /// Construct a UART handle only when its observed start entry exists.
    pub fn uart(self) -> Result<Uart, AbiError> {
        self.inner.uart().map(|_| Uart::new())
    }

    /// Construct a settings marker only when its observed getter exists.
    pub fn settings(self) -> Result<FirmwareSettings, AbiError> {
        self.inner.settings().map(|_| FirmwareSettings::new())
    }

    /// Construct a typed IMU handle only when every operation exposed by [`crate::Imu`] has a
    /// corresponding observed firmware entry.
    pub fn imu(self) -> Result<crate::FirmwareImu, AbiError> {
        self.inner.imu().map(|_| crate::FirmwareImu::new())
    }

    /// Construct the explicitly unsafe open-loop FOC handle only when every
    /// open-loop operation is present in the observed firmware table.
    pub fn advanced_foc(self) -> Result<AdvancedFoc, AbiError> {
        self.inner.advanced_foc().map(|_| AdvancedFoc::new())
    }

    /// Require CAN for a constructor that cannot operate without it.
    pub fn require_can(self) -> Result<CanBus, AbiError> {
        self.inner.require_can().map(|_| CanBus::new())
    }

    /// Require settings for a constructor that cannot operate without it.
    pub fn require_settings(self) -> Result<FirmwareSettings, AbiError> {
        self.inner
            .require_settings()
            .map(|_| FirmwareSettings::new())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vescpkg_rs_sys::VescIfAbi;

    #[test]
    fn setting_ids_match_the_pinned_cfg_param_enum() {
        let floats = [
            (FirmwareFloatSetting::MotorCurrentMax, 0),
            (FirmwareFloatSetting::MotorCurrentMin, 1),
            (FirmwareFloatSetting::InputCurrentMax, 2),
            (FirmwareFloatSetting::InputCurrentMin, 3),
            (FirmwareFloatSetting::AbsoluteCurrentMax, 4),
            (FirmwareFloatSetting::MinimumElectricalSpeed, 5),
            (FirmwareFloatSetting::MaximumElectricalSpeed, 6),
            (FirmwareFloatSetting::ElectricalSpeedRampStart, 7),
            (FirmwareFloatSetting::MaximumElectricalSpeedBrake, 8),
            (FirmwareFloatSetting::MaximumElectricalSpeedBrakeCurrent, 9),
            (FirmwareFloatSetting::MinimumInputVoltage, 10),
            (FirmwareFloatSetting::MaximumInputVoltage, 11),
            (FirmwareFloatSetting::BatteryCutStartVoltage, 12),
            (FirmwareFloatSetting::BatteryCutEndVoltage, 13),
            (FirmwareFloatSetting::MosfetTemperatureStart, 16),
            (FirmwareFloatSetting::MosfetTemperatureEnd, 17),
            (FirmwareFloatSetting::MotorTemperatureStart, 18),
            (FirmwareFloatSetting::MotorTemperatureEnd, 19),
            (FirmwareFloatSetting::TemperatureAccelerationDecrease, 20),
            (FirmwareFloatSetting::MinDuty, 21),
            (FirmwareFloatSetting::MaxDuty, 22),
            (FirmwareFloatSetting::ImuAccelerationConfidenceDecay, 23),
            (FirmwareFloatSetting::ImuMahonyKp, 24),
            (FirmwareFloatSetting::ImuMahonyKi, 25),
            (FirmwareFloatSetting::ImuMadgwickBeta, 26),
            (FirmwareFloatSetting::ImuRotationRoll, 27),
            (FirmwareFloatSetting::ImuRotationPitch, 28),
            (FirmwareFloatSetting::ImuRotationYaw, 29),
            (FirmwareFloatSetting::ImuSampleRate, 31),
            (FirmwareFloatSetting::ImuAccelerationOffsetX, 32),
            (FirmwareFloatSetting::ImuAccelerationOffsetY, 33),
            (FirmwareFloatSetting::ImuAccelerationOffsetZ, 34),
            (FirmwareFloatSetting::ImuGyroOffsetX, 35),
            (FirmwareFloatSetting::ImuGyroOffsetY, 36),
            (FirmwareFloatSetting::ImuGyroOffsetZ, 37),
            (FirmwareFloatSetting::GearRatio, 40),
            (FirmwareFloatSetting::WheelDiameter, 41),
            (FirmwareFloatSetting::BatteryCapacity, 44),
            (FirmwareFloatSetting::MotorNoLoadCurrent, 45),
            (FirmwareFloatSetting::FocMotorResistance, 46),
            (FirmwareFloatSetting::FocMotorInductance, 47),
            (FirmwareFloatSetting::FocMotorFluxLinkage, 48),
        ];
        assert!(
            floats
                .into_iter()
                .all(|(setting, raw)| setting.raw().raw() == raw)
        );

        let integers = [
            (FirmwareIntSetting::AppCanMode, 14),
            (FirmwareIntSetting::AppCanBaudRate, 15),
            (FirmwareIntSetting::ImuAhrsMode, 30),
            (FirmwareIntSetting::AppShutdownMode, 38),
            (FirmwareIntSetting::MotorPoleCount, 39),
            (FirmwareIntSetting::BatteryType, 42),
            (FirmwareIntSetting::BatteryCellCount, 43),
        ];
        assert!(
            integers
                .into_iter()
                .all(|(setting, raw)| setting.raw().raw() == raw)
        );
    }

    #[test]
    fn safe_capability_constructors_follow_observed_presence() {
        let mut words = [0_u32; VescIfAbi::FIELD_COUNT];
        for slot in [
            VescIfAbi::CAN_TRANSMIT_SID,
            VescIfAbi::CAN_TRANSMIT_EID,
            VescIfAbi::CAN_SEND_BUFFER,
            VescIfAbi::CAN_SET_SID_CB,
            VescIfAbi::CAN_SET_EID_CB,
            VescIfAbi::CAN_PING,
            VescIfAbi::CAN_SET_DUTY,
            VescIfAbi::CAN_SET_CURRENT,
            VescIfAbi::CAN_SET_CURRENT_OFF_DELAY,
            VescIfAbi::CAN_SET_CURRENT_BRAKE,
            VescIfAbi::CAN_SET_RPM,
            VescIfAbi::CAN_SET_POS,
            VescIfAbi::CAN_SET_CURRENT_REL,
            VescIfAbi::CAN_SET_CURRENT_REL_OFF_DELAY,
            VescIfAbi::CAN_SET_CURRENT_BRAKE_REL,
            VescIfAbi::CAN_GET_STATUS_MSG_INDEX,
            VescIfAbi::CAN_GET_STATUS_MSG_ID,
            VescIfAbi::CAN_GET_STATUS_MSG_2_INDEX,
            VescIfAbi::CAN_GET_STATUS_MSG_2_ID,
            VescIfAbi::CAN_GET_STATUS_MSG_3_INDEX,
            VescIfAbi::CAN_GET_STATUS_MSG_3_ID,
            VescIfAbi::CAN_GET_STATUS_MSG_4_INDEX,
            VescIfAbi::CAN_GET_STATUS_MSG_4_ID,
            VescIfAbi::CAN_GET_STATUS_MSG_5_INDEX,
            VescIfAbi::CAN_GET_STATUS_MSG_5_ID,
            VescIfAbi::CAN_GET_STATUS_MSG_6_INDEX,
            VescIfAbi::CAN_GET_STATUS_MSG_6_ID,
            VescIfAbi::READ_NVM,
            VescIfAbi::WRITE_NVM,
            VescIfAbi::WIPE_NVM,
            VescIfAbi::GET_REMOTE_STATE,
            VescIfAbi::TIMEOUT_RESET,
            VescIfAbi::TIMEOUT_HAS_TIMEOUT,
            VescIfAbi::TIMEOUT_SECS_SINCE_UPDATE,
        ] {
            words[slot.slot_index()] = 1;
        }
        let capabilities = FirmwareCapabilities::new(VescIfPresence::from_words(&words));

        assert!(capabilities.can_bus().is_ok());
        assert!(capabilities.nvm().is_ok());
        assert!(capabilities.inputs().is_ok());
        let mut remote_only = [0_u32; VescIfAbi::FIELD_COUNT];
        remote_only[VescIfAbi::GET_REMOTE_STATE.slot_index()] = 1;
        assert_eq!(
            FirmwareCapabilities::new(VescIfPresence::from_words(&remote_only))
                .inputs()
                .unwrap_err()
                .slot(),
            VescIfAbi::TIMEOUT_RESET
        );
        assert_eq!(
            capabilities
                .nvm_with_capacity(NvmCapacity::new(32).unwrap())
                .unwrap()
                .capacity()
                .unwrap()
                .get(),
            32
        );
        assert_eq!(capabilities.audio().unwrap_err().capability(), "FOC audio");
        assert_eq!(capabilities.uart().unwrap_err().capability(), "UART");
        assert_eq!(
            capabilities.settings().unwrap_err().capability(),
            "settings"
        );
        let mut advanced_foc_words = [0_u32; VescIfAbi::FIELD_COUNT];
        for slot in [
            VescIfAbi::FOC_SET_OPENLOOP_CURRENT,
            VescIfAbi::FOC_SET_OPENLOOP_PHASE,
            VescIfAbi::FOC_SET_OPENLOOP_DUTY,
            VescIfAbi::FOC_SET_OPENLOOP_DUTY_PHASE,
        ] {
            advanced_foc_words[slot.slot_index()] = 1;
        }
        assert!(
            FirmwareCapabilities::new(VescIfPresence::from_words(&advanced_foc_words))
                .advanced_foc()
                .is_ok()
        );
    }

    #[test]
    fn safe_required_constructor_preserves_missing_slot_diagnostics() {
        let capabilities = FirmwareCapabilities::new(VescIfPresence::empty());

        assert_eq!(
            capabilities
                .require_can()
                .err()
                .map(|error| (error.capability(), error.slot())),
            Some(("CAN", VescIfAbi::CAN_TRANSMIT_SID))
        );
        assert_eq!(
            capabilities
                .inputs()
                .err()
                .map(|error| (error.capability(), error.slot())),
            Some(("inputs", VescIfAbi::GET_REMOTE_STATE))
        );
        assert_eq!(
            capabilities.require_inputs().unwrap_err().capability(),
            "inputs"
        );
        assert_eq!(
            capabilities.require_inputs().unwrap_err().slot(),
            VescIfAbi::GET_REMOTE_STATE
        );
        assert_eq!(capabilities.revision(), Stm32AbiRevision::UnknownCompatible);
        assert_eq!(
            capabilities.require_settings().unwrap_err().capability(),
            "settings"
        );
    }

    #[test]
    fn invalid_setting_error_describes_domain_rejection() {
        assert_eq!(
            std::format!("{}", SettingsError::InvalidValue),
            "setting value is invalid"
        );
    }

    #[test]
    fn integer_setting_validation_rejects_invalid_domains() {
        assert!(!FirmwareIntSetting::AppCanMode.accepts(99));
        assert!(!FirmwareIntSetting::BatteryCellCount.accepts(0));
        assert!(!FirmwareIntSetting::MotorPoleCount.accepts(-1));
        assert!(FirmwareIntSetting::AppShutdownMode.accepts(9));
    }
}
