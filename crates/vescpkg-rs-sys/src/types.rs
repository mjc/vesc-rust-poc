#![expect(
    clippy::must_use_candidate,
    reason = "transparent ABI wrappers expose intentional scalar accessors"
)]

use crate::bindgen;

/// Transparent `LispBM` value wrapper (`lbm_value`).
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LbmValue(pub u32);

/// Non-null firmware allocation pointer owned by Rust-side package code.
#[repr(transparent)]
#[derive(Debug, PartialEq, Eq)]
pub struct OwnedFirmwareAllocation<T>(pub core::ptr::NonNull<T>);

/// Firmware `CFG_PARAM` enum representation.
///
/// The numeric value is kept open-ended so newer firmware parameters remain
/// passable without changing this ABI crate.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CfgParam(pub u32);

impl CfgParam {
    /// `CFG_PARAM_l_current_max`.
    pub const L_CURRENT_MAX: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_current_max);
    /// `CFG_PARAM_l_current_min`.
    pub const L_CURRENT_MIN: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_current_min);
    /// `CFG_PARAM_l_in_current_max`.
    pub const L_IN_CURRENT_MAX: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_in_current_max);
    /// `CFG_PARAM_l_in_current_min`.
    pub const L_IN_CURRENT_MIN: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_in_current_min);
    /// `CFG_PARAM_l_abs_current_max`.
    pub const L_ABS_CURRENT_MAX: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_abs_current_max);
    /// `CFG_PARAM_l_min_erpm`.
    pub const L_MIN_ERPM: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_min_erpm);
    /// `CFG_PARAM_l_max_erpm`.
    pub const L_MAX_ERPM: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_max_erpm);
    /// `CFG_PARAM_l_erpm_start`.
    pub const L_ERPM_START: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_erpm_start);
    /// `CFG_PARAM_l_max_erpm_fbrake`.
    pub const L_MAX_ERPM_FBRAKE: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_max_erpm_fbrake);
    /// `CFG_PARAM_l_max_erpm_fbrake_cc`.
    pub const L_MAX_ERPM_FBRAKE_CC: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_max_erpm_fbrake_cc);
    /// `CFG_PARAM_l_min_vin`.
    pub const L_MIN_VIN: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_min_vin);
    /// `CFG_PARAM_l_max_vin`.
    pub const L_MAX_VIN: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_max_vin);
    /// `CFG_PARAM_l_battery_cut_start`.
    pub const L_BATTERY_CUT_START: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_battery_cut_start);
    /// `CFG_PARAM_l_battery_cut_end`.
    pub const L_BATTERY_CUT_END: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_battery_cut_end);
    /// `CFG_PARAM_app_can_mode`.
    pub const APP_CAN_MODE: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_app_can_mode);
    /// `CFG_PARAM_app_can_baud_rate`.
    pub const APP_CAN_BAUD_RATE: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_app_can_baud_rate);
    /// `CFG_PARAM_l_temp_fet_start`.
    pub const L_TEMP_FET_START: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_temp_fet_start);
    /// `CFG_PARAM_l_temp_fet_end`.
    pub const L_TEMP_FET_END: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_temp_fet_end);
    /// `CFG_PARAM_l_temp_motor_start`.
    pub const L_TEMP_MOTOR_START: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_temp_motor_start);
    /// `CFG_PARAM_l_temp_motor_end`.
    pub const L_TEMP_MOTOR_END: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_temp_motor_end);
    /// `CFG_PARAM_l_temp_accel_dec`.
    pub const L_TEMP_ACCEL_DEC: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_temp_accel_dec);
    /// `CFG_PARAM_l_min_duty`.
    pub const L_MIN_DUTY: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_min_duty);
    /// `CFG_PARAM_l_max_duty`.
    pub const L_MAX_DUTY: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_l_max_duty);
    /// `CFG_PARAM_IMU_accel_confidence_decay`.
    pub const IMU_ACCEL_CONFIDENCE_DECAY: Self =
        Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_accel_confidence_decay);
    /// `CFG_PARAM_IMU_mahony_kp`.
    pub const IMU_MAHONY_KP: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_mahony_kp);
    /// `CFG_PARAM_IMU_mahony_ki`.
    pub const IMU_MAHONY_KI: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_mahony_ki);
    /// `CFG_PARAM_IMU_madgwick_beta`.
    pub const IMU_MADGWICK_BETA: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_madgwick_beta);
    /// `CFG_PARAM_IMU_rot_roll`.
    pub const IMU_ROT_ROLL: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_rot_roll);
    /// `CFG_PARAM_IMU_rot_pitch`.
    pub const IMU_ROT_PITCH: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_rot_pitch);
    /// `CFG_PARAM_IMU_rot_yaw`.
    pub const IMU_ROT_YAW: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_rot_yaw);
    /// `CFG_PARAM_IMU_ahrs_mode`.
    pub const IMU_AHRS_MODE: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_ahrs_mode);
    /// `CFG_PARAM_IMU_sample_rate`.
    pub const IMU_SAMPLE_RATE: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_sample_rate);
    /// `CFG_PARAM_IMU_accel_offset_x`.
    pub const IMU_ACCEL_OFFSET_X: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_accel_offset_x);
    /// `CFG_PARAM_IMU_accel_offset_y`.
    pub const IMU_ACCEL_OFFSET_Y: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_accel_offset_y);
    /// `CFG_PARAM_IMU_accel_offset_z`.
    pub const IMU_ACCEL_OFFSET_Z: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_accel_offset_z);
    /// `CFG_PARAM_IMU_gyro_offset_x`.
    pub const IMU_GYRO_OFFSET_X: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_gyro_offset_x);
    /// `CFG_PARAM_IMU_gyro_offset_y`.
    pub const IMU_GYRO_OFFSET_Y: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_gyro_offset_y);
    /// `CFG_PARAM_IMU_gyro_offset_z`.
    pub const IMU_GYRO_OFFSET_Z: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_IMU_gyro_offset_z);
    /// `CFG_PARAM_app_shutdown_mode`.
    pub const APP_SHUTDOWN_MODE: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_app_shutdown_mode);
    /// `CFG_PARAM_si_motor_poles`.
    pub const SI_MOTOR_POLES: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_si_motor_poles);
    /// `CFG_PARAM_si_gear_ratio`.
    pub const SI_GEAR_RATIO: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_si_gear_ratio);
    /// `CFG_PARAM_si_wheel_diameter`.
    pub const SI_WHEEL_DIAMETER: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_si_wheel_diameter);
    /// `CFG_PARAM_si_battery_type`.
    pub const SI_BATTERY_TYPE: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_si_battery_type);
    /// `CFG_PARAM_si_battery_cells`.
    pub const SI_BATTERY_CELLS: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_si_battery_cells);
    /// `CFG_PARAM_si_battery_ah`.
    pub const SI_BATTERY_AH: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_si_battery_ah);
    /// `CFG_PARAM_si_motor_nl_current`.
    pub const SI_MOTOR_NL_CURRENT: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_si_motor_nl_current);
    /// `CFG_PARAM_foc_motor_r`.
    pub const FOC_MOTOR_R: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_foc_motor_r);
    /// `CFG_PARAM_foc_motor_l`.
    pub const FOC_MOTOR_L: Self = Self(bindgen::CFG_PARAM_CFG_PARAM_foc_motor_l);
    /// `CFG_PARAM_foc_motor_flux_linkage`.
    pub const FOC_MOTOR_FLUX_LINKAGE: Self =
        Self(bindgen::CFG_PARAM_CFG_PARAM_foc_motor_flux_linkage);

    /// Return the underlying C enum value.
    pub const fn raw(self) -> u32 {
        self.0
    }
}

/// Firmware `HW_TYPE` enum representation.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HardwareType(pub u32);

impl HardwareType {
    /// Standard VESC motor controller (`HW_TYPE_VESC`).
    pub const VESC: Self = Self(bindgen::HW_TYPE_HW_TYPE_VESC);
    /// VESC BMS (`HW_TYPE_VESC_BMS`).
    pub const VESC_BMS: Self = Self(bindgen::HW_TYPE_HW_TYPE_VESC_BMS);
    /// Custom module (`HW_TYPE_CUSTOM_MODULE`).
    pub const CUSTOM_MODULE: Self = Self(bindgen::HW_TYPE_HW_TYPE_CUSTOM_MODULE);

    /// Return the underlying C enum value.
    pub const fn raw(self) -> u32 {
        self.0
    }
}

/// Firmware `CAN_BAUD` enum representation.
///
/// The ABI currently does not pass this enum through a function-table slot,
/// but keeping its wire values here prevents callers from treating the C enum
/// as an untyped integer when constructing configuration payloads.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CanBaud(pub u32);

impl CanBaud {
    /// 125 kbit/s.
    pub const K125: Self = Self(0);
    /// 250 kbit/s.
    pub const K250: Self = Self(1);
    /// 500 kbit/s.
    pub const K500: Self = Self(2);
    /// 1 Mbit/s.
    pub const M1: Self = Self(3);
    /// 10 kbit/s.
    pub const K10: Self = Self(4);
    /// 20 kbit/s.
    pub const K20: Self = Self(5);
    /// 50 kbit/s.
    pub const K50: Self = Self(6);
    /// 75 kbit/s.
    pub const K75: Self = Self(7);
    /// 100 kbit/s.
    pub const K100: Self = Self(8);

    /// Return the underlying C enum value.
    pub const fn raw(self) -> u32 {
        self.0
    }
}

/// Firmware `VESC_PIN` enum representation.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VescPin(pub u32);

impl VescPin {
    /// `VESC_PIN_COMM_RX`.
    pub const COMM_RX: Self = Self(bindgen::VESC_PIN_VESC_PIN_COMM_RX);
    /// `VESC_PIN_COMM_TX`.
    pub const COMM_TX: Self = Self(bindgen::VESC_PIN_VESC_PIN_COMM_TX);
    /// `VESC_PIN_SWDIO`.
    pub const SWDIO: Self = Self(bindgen::VESC_PIN_VESC_PIN_SWDIO);
    /// `VESC_PIN_SWCLK`.
    pub const SWCLK: Self = Self(bindgen::VESC_PIN_VESC_PIN_SWCLK);
    /// `VESC_PIN_HALL1`.
    pub const HALL1: Self = Self(bindgen::VESC_PIN_VESC_PIN_HALL1);
    /// `VESC_PIN_HALL2`.
    pub const HALL2: Self = Self(bindgen::VESC_PIN_VESC_PIN_HALL2);
    /// `VESC_PIN_HALL3`.
    pub const HALL3: Self = Self(bindgen::VESC_PIN_VESC_PIN_HALL3);
    /// `VESC_PIN_ADC1`.
    pub const ADC1: Self = Self(bindgen::VESC_PIN_VESC_PIN_ADC1);
    /// `VESC_PIN_ADC2`.
    pub const ADC2: Self = Self(bindgen::VESC_PIN_VESC_PIN_ADC2);
    /// `VESC_PIN_HALL4`.
    pub const HALL4: Self = Self(bindgen::VESC_PIN_VESC_PIN_HALL4);
    /// `VESC_PIN_HALL5`.
    pub const HALL5: Self = Self(bindgen::VESC_PIN_VESC_PIN_HALL5);
    /// `VESC_PIN_HALL6`.
    pub const HALL6: Self = Self(bindgen::VESC_PIN_VESC_PIN_HALL6);
    /// `VESC_PIN_PPM`.
    pub const PPM: Self = Self(bindgen::VESC_PIN_VESC_PIN_PPM);
    /// `VESC_PIN_HW_1`.
    pub const HW_1: Self = Self(bindgen::VESC_PIN_VESC_PIN_HW_1);
    /// `VESC_PIN_HW_2`.
    pub const HW_2: Self = Self(bindgen::VESC_PIN_VESC_PIN_HW_2);

    /// Return the underlying C enum value.
    pub const fn raw(self) -> u32 {
        self.0
    }
}

/// Firmware `VESC_PIN_MODE` enum representation.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VescPinMode(pub u32);

impl VescPinMode {
    /// `VESC_PIN_MODE_INPUT_NOPULL`.
    pub const INPUT_NOPULL: Self = Self(bindgen::VESC_PIN_MODE_VESC_PIN_MODE_INPUT_NOPULL);
    /// `VESC_PIN_MODE_INPUT_PULL_UP`.
    pub const INPUT_PULL_UP: Self = Self(bindgen::VESC_PIN_MODE_VESC_PIN_MODE_INPUT_PULL_UP);
    /// `VESC_PIN_MODE_INPUT_PULL_DOWN`.
    pub const INPUT_PULL_DOWN: Self = Self(bindgen::VESC_PIN_MODE_VESC_PIN_MODE_INPUT_PULL_DOWN);
    /// `VESC_PIN_MODE_OUTPUT`.
    pub const OUTPUT: Self = Self(bindgen::VESC_PIN_MODE_VESC_PIN_MODE_OUTPUT);
    /// `VESC_PIN_MODE_OUTPUT_OPEN_DRAIN`.
    pub const OUTPUT_OPEN_DRAIN: Self =
        Self(bindgen::VESC_PIN_MODE_VESC_PIN_MODE_OUTPUT_OPEN_DRAIN);
    /// `VESC_PIN_MODE_OUTPUT_OPEN_DRAIN_PULL_UP`.
    pub const OUTPUT_OPEN_DRAIN_PULL_UP: Self =
        Self(bindgen::VESC_PIN_MODE_VESC_PIN_MODE_OUTPUT_OPEN_DRAIN_PULL_UP);
    /// `VESC_PIN_MODE_OUTPUT_OPEN_DRAIN_PULL_DOWN`.
    pub const OUTPUT_OPEN_DRAIN_PULL_DOWN: Self =
        Self(bindgen::VESC_PIN_MODE_VESC_PIN_MODE_OUTPUT_OPEN_DRAIN_PULL_DOWN);
    /// `VESC_PIN_MODE_ANALOG`.
    pub const ANALOG: Self = Self(bindgen::VESC_PIN_MODE_VESC_PIN_MODE_ANALOG);

    /// Return the underlying C enum value.
    pub const fn raw(self) -> u32 {
        self.0
    }
}

/// Firmware motor fault enum representation from `mc_fault_code`.
///
/// The numeric value is kept open-ended so newer firmware fault codes remain
/// observable without changing this ABI crate.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaultCode(pub u32);

impl FaultCode {
    /// `FAULT_CODE_NONE`.
    pub const NONE: Self = Self(bindgen::mc_fault_code_FAULT_CODE_NONE);
    /// `FAULT_CODE_OVER_VOLTAGE`.
    pub const OVER_VOLTAGE: Self = Self(bindgen::mc_fault_code_FAULT_CODE_OVER_VOLTAGE);
    /// `FAULT_CODE_UNDER_VOLTAGE`.
    pub const UNDER_VOLTAGE: Self = Self(bindgen::mc_fault_code_FAULT_CODE_UNDER_VOLTAGE);
    /// `FAULT_CODE_DRV`.
    pub const DRV: Self = Self(bindgen::mc_fault_code_FAULT_CODE_DRV);
    /// `FAULT_CODE_ABS_OVER_CURRENT`.
    pub const ABS_OVER_CURRENT: Self = Self(bindgen::mc_fault_code_FAULT_CODE_ABS_OVER_CURRENT);
    /// `FAULT_CODE_OVER_TEMP_FET`.
    pub const OVER_TEMP_FET: Self = Self(bindgen::mc_fault_code_FAULT_CODE_OVER_TEMP_FET);
    /// `FAULT_CODE_OVER_TEMP_MOTOR`.
    pub const OVER_TEMP_MOTOR: Self = Self(bindgen::mc_fault_code_FAULT_CODE_OVER_TEMP_MOTOR);
    /// `FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE`.
    pub const GATE_DRIVER_OVER_VOLTAGE: Self =
        Self(bindgen::mc_fault_code_FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE);
    /// `FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE`.
    pub const GATE_DRIVER_UNDER_VOLTAGE: Self =
        Self(bindgen::mc_fault_code_FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE);
    /// `FAULT_CODE_MCU_UNDER_VOLTAGE`.
    pub const MCU_UNDER_VOLTAGE: Self = Self(bindgen::mc_fault_code_FAULT_CODE_MCU_UNDER_VOLTAGE);
    /// `FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET`.
    pub const BOOTING_FROM_WATCHDOG_RESET: Self =
        Self(bindgen::mc_fault_code_FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET);
    /// `FAULT_CODE_ENCODER_SPI`.
    pub const ENCODER_SPI: Self = Self(bindgen::mc_fault_code_FAULT_CODE_ENCODER_SPI);
    /// `FAULT_CODE_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE`.
    pub const ENCODER_SINCOS_BELOW_MIN_AMPLITUDE: Self =
        Self(bindgen::mc_fault_code_FAULT_CODE_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE);
    /// `FAULT_CODE_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE`.
    pub const ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE: Self =
        Self(bindgen::mc_fault_code_FAULT_CODE_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE);
    /// `FAULT_CODE_FLASH_CORRUPTION`.
    pub const FLASH_CORRUPTION: Self = Self(bindgen::mc_fault_code_FAULT_CODE_FLASH_CORRUPTION);
    /// `FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_1`.
    pub const HIGH_OFFSET_CURRENT_SENSOR_1: Self =
        Self(bindgen::mc_fault_code_FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_1);
    /// `FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_2`.
    pub const HIGH_OFFSET_CURRENT_SENSOR_2: Self =
        Self(bindgen::mc_fault_code_FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_2);
    /// `FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_3`.
    pub const HIGH_OFFSET_CURRENT_SENSOR_3: Self =
        Self(bindgen::mc_fault_code_FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_3);
    /// `FAULT_CODE_UNBALANCED_CURRENTS`.
    pub const UNBALANCED_CURRENTS: Self =
        Self(bindgen::mc_fault_code_FAULT_CODE_UNBALANCED_CURRENTS);
    /// `FAULT_CODE_BRK`.
    pub const BRK: Self = Self(bindgen::mc_fault_code_FAULT_CODE_BRK);
    /// `FAULT_CODE_RESOLVER_LOT`.
    pub const RESOLVER_LOT: Self = Self(bindgen::mc_fault_code_FAULT_CODE_RESOLVER_LOT);
    /// `FAULT_CODE_RESOLVER_DOS`.
    pub const RESOLVER_DOS: Self = Self(bindgen::mc_fault_code_FAULT_CODE_RESOLVER_DOS);
    /// `FAULT_CODE_RESOLVER_LOS`.
    pub const RESOLVER_LOS: Self = Self(bindgen::mc_fault_code_FAULT_CODE_RESOLVER_LOS);
    /// `FAULT_CODE_FLASH_CORRUPTION_APP_CFG`.
    pub const FLASH_CORRUPTION_APP_CFG: Self =
        Self(bindgen::mc_fault_code_FAULT_CODE_FLASH_CORRUPTION_APP_CFG);
    /// `FAULT_CODE_FLASH_CORRUPTION_MC_CFG`.
    pub const FLASH_CORRUPTION_MC_CFG: Self =
        Self(bindgen::mc_fault_code_FAULT_CODE_FLASH_CORRUPTION_MC_CFG);
    /// `FAULT_CODE_ENCODER_NO_MAGNET`.
    pub const ENCODER_NO_MAGNET: Self = Self(bindgen::mc_fault_code_FAULT_CODE_ENCODER_NO_MAGNET);
    /// `FAULT_CODE_ENCODER_MAGNET_TOO_STRONG`.
    pub const ENCODER_MAGNET_TOO_STRONG: Self =
        Self(bindgen::mc_fault_code_FAULT_CODE_ENCODER_MAGNET_TOO_STRONG);
    /// `FAULT_CODE_PHASE_FILTER`.
    pub const PHASE_FILTER: Self = Self(bindgen::mc_fault_code_FAULT_CODE_PHASE_FILTER);

    /// Return the underlying C enum value.
    pub const fn raw(self) -> u32 {
        self.0
    }
}
