use crate::{
    BatteryCellCount, BatteryChemistry, CanApplicationMode, CanBaudRate, ImuAhrsMode,
    MotorPoleCount, ShutdownMode,
};
use core::fmt;

/// Observed firmware capabilities used to construct safe subsystem handles.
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
    pub(super) const fn raw(self) -> vescpkg_rs_sys::CfgParam {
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
    pub(super) fn accepts(self, value: i32) -> bool {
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
