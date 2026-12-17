//! Pinned VESC 7.00 `app_configuration` serialization table (121 fields, 284 bytes).

use super::{AppConfFieldSpec, AppConfWireType};

pub(super) const FIELDS: [AppConfFieldSpec; 121] = [
    AppConfFieldSpec {
        name: "controller_id",
        offset: 4,
        wire_type: AppConfWireType::U8,
    },
    AppConfFieldSpec {
        name: "timeout_msec",
        offset: 5,
        wire_type: AppConfWireType::U32,
    },
    AppConfFieldSpec {
        name: "timeout_brake_current",
        offset: 9,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "can_status_rate_1",
        offset: 13,
        wire_type: AppConfWireType::U16,
    },
    AppConfFieldSpec {
        name: "can_status_rate_2",
        offset: 15,
        wire_type: AppConfWireType::U16,
    },
    AppConfFieldSpec {
        name: "can_status_msgs_r1",
        offset: 17,
        wire_type: AppConfWireType::Bitfield {
            bits: &[
                "Status 1", "Status 2", "Status 3", "Status 4", "Status 5", "Status 6", "Unused",
                "Unused",
            ],
        },
    },
    AppConfFieldSpec {
        name: "can_status_msgs_r2",
        offset: 18,
        wire_type: AppConfWireType::Bitfield {
            bits: &[
                "Status 1", "Status 2", "Status 3", "Status 4", "Status 5", "Status 6", "Unused",
                "Unused",
            ],
        },
    },
    AppConfFieldSpec {
        name: "can_baud_rate",
        offset: 19,
        wire_type: AppConfWireType::Enum {
            variants: &[
                "CAN_BAUD_125K",
                "CAN_BAUD_250K",
                "CAN_BAUD_500K",
                "CAN_BAUD_1M",
                "CAN_BAUD_10K",
                "CAN_BAUD_20K",
                "CAN_BAUD_50K",
                "CAN_BAUD_75K",
                "CAN_BAUD_100K",
            ],
        },
    },
    AppConfFieldSpec {
        name: "pairing_done",
        offset: 20,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "permanent_uart_enabled",
        offset: 21,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "shutdown_mode",
        offset: 22,
        wire_type: AppConfWireType::Enum {
            variants: &[
                "ALWAYS_OFF",
                "ALWAYS_ON",
                "TOGGLE_BUTTON_ONLY",
                "OFF_AFTER_10S",
                "OFF_AFTER_1M",
                "OFF_AFTER_5M",
                "OFF_AFTER_10M",
                "OFF_AFTER_30M",
                "OFF_AFTER_1H",
                "OFF_AFTER_5H",
            ],
        },
    },
    AppConfFieldSpec {
        name: "can_mode",
        offset: 23,
        wire_type: AppConfWireType::Enum {
            variants: &["VESC", "UAVCAN", "Comm Bridge", "Unused", "UAVCAN and VESC"],
        },
    },
    AppConfFieldSpec {
        name: "uavcan_esc_index",
        offset: 24,
        wire_type: AppConfWireType::U8,
    },
    AppConfFieldSpec {
        name: "uavcan_raw_mode",
        offset: 25,
        wire_type: AppConfWireType::Enum {
            variants: &[
                "Current Control",
                "Current No Reverse Brake",
                "Duty Cycle Control",
                "RPM Control",
            ],
        },
    },
    AppConfFieldSpec {
        name: "uavcan_raw_rpm_max",
        offset: 26,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "uavcan_status_current_mode",
        offset: 30,
        wire_type: AppConfWireType::Enum {
            variants: &["Motor Current", "Input Current"],
        },
    },
    AppConfFieldSpec {
        name: "servo_out_enable",
        offset: 31,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "kill_sw_mode",
        offset: 32,
        wire_type: AppConfWireType::Enum {
            variants: &["Disabled", "PPM Low", "PPM High", "ADC2 Low", "ADC2 High"],
        },
    },
    AppConfFieldSpec {
        name: "app_to_use",
        offset: 33,
        wire_type: AppConfWireType::Enum {
            variants: &[
                "No App",
                "PPM",
                "ADC",
                "UART",
                "PPM and UART",
                "ADC and UART",
                "Nunchuk (I2C, Nyko Kama)",
                "NRF",
                "Custom User App",
                "PAS",
                "ADC and PAS",
            ],
        },
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.ctrl_type",
        offset: 34,
        wire_type: AppConfWireType::Enum {
            variants: &[
                "Off",
                "Current",
                "Current No Reverse",
                "Current No Reverse With Brake",
                "Duty Cycle",
                "Duty Cycle No Reverse",
                "PID Speed Control",
                "PID Speed Control No Reverse",
                "Current Hyst Reverse With Brake",
                "Current Smart Reverse",
                "PID Position Control: 180°",
                "PID Position Control: 360°",
            ],
        },
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.pid_max_erpm",
        offset: 35,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.hyst",
        offset: 39,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.pulse_start",
        offset: 43,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.pulse_end",
        offset: 47,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.pulse_center",
        offset: 51,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.median_filter",
        offset: 55,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.safe_start",
        offset: 56,
        wire_type: AppConfWireType::Enum {
            variants: &["Disabled", "Regular", "No Fault"],
        },
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.throttle_exp",
        offset: 57,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.throttle_exp_brake",
        offset: 61,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.throttle_exp_mode",
        offset: 65,
        wire_type: AppConfWireType::Enum {
            variants: &["Exponential", "Natural", "Polynomial"],
        },
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.ramp_time_pos",
        offset: 66,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.ramp_time_neg",
        offset: 70,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.multi_esc",
        offset: 74,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.tc",
        offset: 75,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.tc_max_diff",
        offset: 76,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.max_erpm_for_dir",
        offset: 80,
        wire_type: AppConfWireType::Double16 { scale: 1.0 },
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.smart_rev_max_duty",
        offset: 82,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_ppm_conf.smart_rev_ramp_time",
        offset: 86,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_adc_conf.ctrl_type",
        offset: 90,
        wire_type: AppConfWireType::Enum {
            variants: &[
                "Off",
                "Current",
                "Current Reverse Center",
                "Current Reverse Button",
                "Current Reverse ADC2 Brake Button",
                "Current Reverse Button Brake Center",
                "Current No Reverse Brake Center",
                "Current No Reverse Brake Button",
                "Current No Reverse Brake ADC2",
                "Duty Cycle",
                "Duty Cycle Reverse Center",
                "Duty Cycle Reverse Button",
                "PID Speed",
                "PID Speed Reverse Center",
                "PID Speed Reverse Button",
            ],
        },
    },
    AppConfFieldSpec {
        name: "app_adc_conf.hyst",
        offset: 91,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_adc_conf.voltage_start",
        offset: 95,
        wire_type: AppConfWireType::Double16 { scale: 1000.0 },
    },
    AppConfFieldSpec {
        name: "app_adc_conf.voltage_end",
        offset: 97,
        wire_type: AppConfWireType::Double16 { scale: 1000.0 },
    },
    AppConfFieldSpec {
        name: "app_adc_conf.voltage_min",
        offset: 99,
        wire_type: AppConfWireType::Double16 { scale: 1000.0 },
    },
    AppConfFieldSpec {
        name: "app_adc_conf.voltage_max",
        offset: 101,
        wire_type: AppConfWireType::Double16 { scale: 1000.0 },
    },
    AppConfFieldSpec {
        name: "app_adc_conf.voltage_center",
        offset: 103,
        wire_type: AppConfWireType::Double16 { scale: 1000.0 },
    },
    AppConfFieldSpec {
        name: "app_adc_conf.voltage2_start",
        offset: 105,
        wire_type: AppConfWireType::Double16 { scale: 1000.0 },
    },
    AppConfFieldSpec {
        name: "app_adc_conf.voltage2_end",
        offset: 107,
        wire_type: AppConfWireType::Double16 { scale: 1000.0 },
    },
    AppConfFieldSpec {
        name: "app_adc_conf.use_filter",
        offset: 109,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_adc_conf.safe_start",
        offset: 110,
        wire_type: AppConfWireType::Enum {
            variants: &["Disabled", "Regular", "No Fault"],
        },
    },
    AppConfFieldSpec {
        name: "app_adc_conf.buttons",
        offset: 111,
        wire_type: AppConfWireType::Bitfield {
            bits: &[
                "Enable Cruise Control",
                "Invert CC Button",
                "Invert Reverse Button",
                "Unused",
                "Unused",
                "Unused",
                "Unused",
                "Unused",
            ],
        },
    },
    AppConfFieldSpec {
        name: "app_adc_conf.voltage_inverted",
        offset: 112,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_adc_conf.voltage2_inverted",
        offset: 113,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_adc_conf.throttle_exp",
        offset: 114,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_adc_conf.throttle_exp_brake",
        offset: 118,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_adc_conf.throttle_exp_mode",
        offset: 122,
        wire_type: AppConfWireType::Enum {
            variants: &["Exponential", "Natural", "Polynomial"],
        },
    },
    AppConfFieldSpec {
        name: "app_adc_conf.ramp_time_pos",
        offset: 123,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_adc_conf.ramp_time_neg",
        offset: 127,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_adc_conf.multi_esc",
        offset: 131,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_adc_conf.tc",
        offset: 132,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_adc_conf.tc_max_diff",
        offset: 133,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_adc_conf.update_rate_hz",
        offset: 137,
        wire_type: AppConfWireType::U16,
    },
    AppConfFieldSpec {
        name: "app_uart_baudrate",
        offset: 139,
        wire_type: AppConfWireType::U32,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.ctrl_type",
        offset: 143,
        wire_type: AppConfWireType::Enum {
            variants: &[
                "Off",
                "Current",
                "Current No Reverse",
                "Current Bidirectional",
            ],
        },
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.hyst",
        offset: 144,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.ramp_time_pos",
        offset: 148,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.ramp_time_neg",
        offset: 152,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.stick_erpm_per_s_in_cc",
        offset: 156,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.throttle_exp",
        offset: 160,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.throttle_exp_brake",
        offset: 164,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.throttle_exp_mode",
        offset: 168,
        wire_type: AppConfWireType::Enum {
            variants: &["Exponential", "Natural", "Polynomial"],
        },
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.multi_esc",
        offset: 169,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.tc",
        offset: 170,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.tc_max_diff",
        offset: 171,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.use_smart_rev",
        offset: 175,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.smart_rev_max_duty",
        offset: 176,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.smart_rev_ramp_time",
        offset: 180,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.coast_brake_level",
        offset: 184,
        wire_type: AppConfWireType::Double16 { scale: 1000.0 },
    },
    AppConfFieldSpec {
        name: "app_chuk_conf.coast_brake_ramp_time",
        offset: 186,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "app_nrf_conf.speed",
        offset: 190,
        wire_type: AppConfWireType::Enum {
            variants: &["250 Kbit/s", "1 MBit/s", "2 MBit/s"],
        },
    },
    AppConfFieldSpec {
        name: "app_nrf_conf.power",
        offset: 191,
        wire_type: AppConfWireType::Enum {
            variants: &["-18 dBm", "-12 dBm", "-6 dBm", "0 dBm", "OFF"],
        },
    },
    AppConfFieldSpec {
        name: "app_nrf_conf.crc_type",
        offset: 192,
        wire_type: AppConfWireType::Enum {
            variants: &["Disabled", "1 Byte", "2 Byte"],
        },
    },
    AppConfFieldSpec {
        name: "app_nrf_conf.retry_delay",
        offset: 193,
        wire_type: AppConfWireType::Enum {
            variants: &[
                "250 µS", "500 µS", "750 µS", "1000 µS", "1250 µS", "1500 µS", "1750 µS",
                "2000 µS", "2250 µS", "2500 µS", "2750 µS", "3000 µS", "3250 µS", "3500 µS",
                "3750 µS", "4000 µS",
            ],
        },
    },
    AppConfFieldSpec {
        name: "app_nrf_conf.retries",
        offset: 194,
        wire_type: AppConfWireType::I8,
    },
    AppConfFieldSpec {
        name: "app_nrf_conf.channel",
        offset: 195,
        wire_type: AppConfWireType::I8,
    },
    AppConfFieldSpec {
        name: "app_nrf_conf.address__0",
        offset: 196,
        wire_type: AppConfWireType::U8,
    },
    AppConfFieldSpec {
        name: "app_nrf_conf.address__1",
        offset: 197,
        wire_type: AppConfWireType::U8,
    },
    AppConfFieldSpec {
        name: "app_nrf_conf.address__2",
        offset: 198,
        wire_type: AppConfWireType::U8,
    },
    AppConfFieldSpec {
        name: "app_nrf_conf.send_crc_ack",
        offset: 199,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_pas_conf.ctrl_type",
        offset: 200,
        wire_type: AppConfWireType::Enum {
            variants: &["Off", "Cadence", "Constant Torque"],
        },
    },
    AppConfFieldSpec {
        name: "app_pas_conf.sensor_type",
        offset: 201,
        wire_type: AppConfWireType::Enum {
            variants: &["Quadrature"],
        },
    },
    AppConfFieldSpec {
        name: "app_pas_conf.current_scaling",
        offset: 202,
        wire_type: AppConfWireType::Double16 { scale: 1000.0 },
    },
    AppConfFieldSpec {
        name: "app_pas_conf.pedal_rpm_start",
        offset: 204,
        wire_type: AppConfWireType::Double16 { scale: 10.0 },
    },
    AppConfFieldSpec {
        name: "app_pas_conf.pedal_rpm_end",
        offset: 206,
        wire_type: AppConfWireType::Double16 { scale: 10.0 },
    },
    AppConfFieldSpec {
        name: "app_pas_conf.invert_pedal_direction",
        offset: 208,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_pas_conf.magnets",
        offset: 209,
        wire_type: AppConfWireType::U16,
    },
    AppConfFieldSpec {
        name: "app_pas_conf.use_filter",
        offset: 211,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "app_pas_conf.ramp_time_pos",
        offset: 212,
        wire_type: AppConfWireType::Double16 { scale: 100.0 },
    },
    AppConfFieldSpec {
        name: "app_pas_conf.ramp_time_neg",
        offset: 214,
        wire_type: AppConfWireType::Double16 { scale: 100.0 },
    },
    AppConfFieldSpec {
        name: "app_pas_conf.update_rate_hz",
        offset: 216,
        wire_type: AppConfWireType::U16,
    },
    AppConfFieldSpec {
        name: "imu_conf.type",
        offset: 218,
        wire_type: AppConfWireType::Enum {
            variants: &[
                "IMU_TYPE_OFF",
                "IMU_TYPE_INTERNAL",
                "IMU_TYPE_EXTERNAL_MPU9X50",
                "IMU_TYPE_EXTERNAL_ICM20948",
                "IMU_TYPE_EXTERNAL_BMI160",
                "IMU_TYPE_EXTERNAL_LSM6DS3",
            ],
        },
    },
    AppConfFieldSpec {
        name: "imu_conf.mode",
        offset: 219,
        wire_type: AppConfWireType::Enum {
            variants: &[
                "AHRS_MODE_MADGWICK",
                "AHRS_MODE_MAHONY",
                "AHRS_MODE_MADGWICK_FUSION",
            ],
        },
    },
    AppConfFieldSpec {
        name: "imu_conf.filter",
        offset: 220,
        wire_type: AppConfWireType::Enum {
            variants: &["IMU_FILTER_LOW", "IMU_FILTER_MEDIUM", "IMU_FILTER_HIGH"],
        },
    },
    AppConfFieldSpec {
        name: "imu_conf.accel_lowpass_filter_x",
        offset: 221,
        wire_type: AppConfWireType::Double16 { scale: 1.0 },
    },
    AppConfFieldSpec {
        name: "imu_conf.accel_lowpass_filter_y",
        offset: 223,
        wire_type: AppConfWireType::Double16 { scale: 1.0 },
    },
    AppConfFieldSpec {
        name: "imu_conf.accel_lowpass_filter_z",
        offset: 225,
        wire_type: AppConfWireType::Double16 { scale: 1.0 },
    },
    AppConfFieldSpec {
        name: "imu_conf.gyro_lowpass_filter",
        offset: 227,
        wire_type: AppConfWireType::Double16 { scale: 1.0 },
    },
    AppConfFieldSpec {
        name: "imu_conf.sample_rate_hz",
        offset: 229,
        wire_type: AppConfWireType::U16,
    },
    AppConfFieldSpec {
        name: "imu_conf.use_magnetometer",
        offset: 231,
        wire_type: AppConfWireType::Bool,
    },
    AppConfFieldSpec {
        name: "imu_conf.accel_confidence_decay",
        offset: 232,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "imu_conf.mahony_kp",
        offset: 236,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "imu_conf.mahony_ki",
        offset: 240,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "imu_conf.madgwick_beta",
        offset: 244,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "imu_conf.rot_roll",
        offset: 248,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "imu_conf.rot_pitch",
        offset: 252,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "imu_conf.rot_yaw",
        offset: 256,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "imu_conf.accel_offsets__0",
        offset: 260,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "imu_conf.accel_offsets__1",
        offset: 264,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "imu_conf.accel_offsets__2",
        offset: 268,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "imu_conf.gyro_offsets__0",
        offset: 272,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "imu_conf.gyro_offsets__1",
        offset: 276,
        wire_type: AppConfWireType::Double32Auto,
    },
    AppConfFieldSpec {
        name: "imu_conf.gyro_offsets__2",
        offset: 280,
        wire_type: AppConfWireType::Double32Auto,
    },
];
