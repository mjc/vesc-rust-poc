#![allow(
    clippy::bool_to_int_with_if,
    clippy::cast_lossless,
    clippy::cast_precision_loss,
    clippy::unnecessary_wraps,
    clippy::used_underscore_binding
)]

use core::ffi::{CStr, c_char, c_int, c_void};
use core::hint::spin_loop;
use core::sync::atomic::{
    AtomicBool, AtomicI32, AtomicU8, AtomicU32, AtomicU64, AtomicUsize, Ordering,
};

use crate::{
    AmpHoursCharged, AmpHoursDischarged, Angle, BatteryLevel, DCurrent, DirectionalMotorCurrent,
    DutyCycle, ElectricalSpeed, FirmwareFault, ImuAngularRate, ImuOrientation, InputCurrent,
    InputCurrentLimit, InputVoltage, MosfetTemperature, MotorCurrentLimit, MotorTemperature,
    OdometerMeters, TotalMotorCurrent, TripDistance, VehicleSpeed, WattHoursCharged,
    WattHoursDischarged, WattHoursRemaining,
};
use vescpkg_rs_sys::raw::{
    AttitudeInfo, CanStatusMsg, CanStatusMsg2, CanStatusMsg3, CanStatusMsg4, CanStatusMsg5,
    CanStatusMsg6, EepromVar, GnssData, LbmFlatValue, PacketState, RemoteState,
};
use vescpkg_rs_sys::{CfgParam, FaultCode, HardwareType, LbmValue, VescPin, VescPinMode};

const LBM_VALUE_SHIFT: u32 = 4;
const LBM_VALUE_TAG_MASK: u32 = (1 << LBM_VALUE_SHIFT) - 1;
const LBM_INT_TAG: u32 = 0x08;
const LBM_FLOAT_TAG: u32 = 0x05;
const LBM_FLOAT_VALUE: u32 = LBM_FLOAT_TAG;
const LBM_FLOAT_SLOT_SHIFT: u32 = 8;
const LBM_FLOAT_SLOTS: usize = 64;
const LOG_CAPACITY: usize = 256;
const REGISTERED_EXTENSION_CAPACITY: usize = 16;
const REGISTERED_EXTENSION_NAME_CAPACITY: usize = 48;
static LOG_BYTES: [AtomicU8; LOG_CAPACITY] = [const { AtomicU8::new(0) }; LOG_CAPACITY];
static LOG_LEN: AtomicUsize = AtomicUsize::new(0);
static EXTENSION_REGISTRY_LOCK: AtomicBool = AtomicBool::new(false);

struct RegisteredExtension {
    name: [AtomicU8; REGISTERED_EXTENSION_NAME_CAPACITY],
    len: AtomicUsize,
    handler: AtomicUsize,
}

static REGISTERED_EXTENSIONS: [RegisteredExtension; REGISTERED_EXTENSION_CAPACITY] = [const {
    RegisteredExtension {
        name: [const { AtomicU8::new(0) }; REGISTERED_EXTENSION_NAME_CAPACITY],
        len: AtomicUsize::new(0),
        handler: AtomicUsize::new(0),
    }
};
    REGISTERED_EXTENSION_CAPACITY];

struct ExtensionRegistryGuard;

impl ExtensionRegistryGuard {
    fn acquire() -> Self {
        while EXTENSION_REGISTRY_LOCK
            .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            spin_loop();
        }
        Self
    }
}

impl Drop for ExtensionRegistryGuard {
    fn drop(&mut self) {
        EXTENSION_REGISTRY_LOCK.store(false, Ordering::Release);
    }
}

pub fn registered_extension_count() -> usize {
    let _guard = ExtensionRegistryGuard::acquire();
    REGISTERED_EXTENSIONS
        .iter()
        .filter(|entry| entry.len.load(Ordering::Relaxed) != 0)
        .count()
}

pub fn registered_extension(name: &str) -> Option<vescpkg_rs_sys::ExtensionHandler> {
    let _guard = ExtensionRegistryGuard::acquire();
    let entry = REGISTERED_EXTENSIONS.iter().find(|entry| {
        let len = entry.len.load(Ordering::Relaxed);
        len == name.len()
            && entry
                .name
                .iter()
                .zip(name.as_bytes())
                .take(len)
                .all(|(byte, expected)| byte.load(Ordering::Relaxed) == *expected)
    })?;
    let address = entry.handler.load(Ordering::Relaxed);
    (address != 0).then(|| {
        // SAFETY: addresses are written only from `ExtensionHandler` values.
        unsafe { core::mem::transmute::<usize, vescpkg_rs_sys::ExtensionHandler>(address) }
    })
}

pub fn clear_registered_extensions() {
    let _guard = ExtensionRegistryGuard::acquire();
    for entry in &REGISTERED_EXTENSIONS {
        entry.len.store(0, Ordering::Relaxed);
        entry.handler.store(0, Ordering::Relaxed);
        for byte in &entry.name {
            byte.store(0, Ordering::Relaxed);
        }
    }
}
static ADC1_VOLTAGE: AtomicU32 = AtomicU32::new(1.2_f32.to_bits());
static ADC2_VOLTAGE: AtomicU32 = AtomicU32::new(3.4_f32.to_bits());

const fn decode_lbm_integer(value: LbmValue) -> i32 {
    value.0.cast_signed() >> LBM_VALUE_SHIFT
}

/// Host replacement for the firmware `%s` logging path.
pub unsafe fn printf_data(message: *const c_char) -> Option<()> {
    if message.is_null() {
        return None;
    }
    // SAFETY: the firmware logging contract requires a readable NUL-terminated string.
    let message = unsafe { CStr::from_ptr(message) }.to_bytes();
    let len = message.len().min(LOG_CAPACITY);
    for (slot, byte) in LOG_BYTES.iter().zip(message).take(len) {
        slot.store(*byte, Ordering::Relaxed);
    }
    LOG_LEN.store(len, Ordering::Release);
    Some(())
}

pub unsafe fn io_set_mode(_pin: VescPin, _mode: VescPinMode) -> bool {
    true
}

static STM32_GPIO: u8 = 0;

pub unsafe fn io_get_st_pin(pin: VescPin, gpio: *mut *mut c_void, st_pin: *mut u32) -> bool {
    // SAFETY: the caller guarantees non-null `gpio` and `st_pin` are valid, aligned output pointers.
    let (Some(gpio), Some(st_pin)) = (unsafe { gpio.as_mut() }, unsafe { st_pin.as_mut() }) else {
        return false;
    };
    *gpio = core::ptr::addr_of!(STM32_GPIO).cast_mut().cast();
    *st_pin = pin.0;
    true
}

pub unsafe fn set_pad_mode(_gpio: *mut c_void, _pin: u32, _mode: u32) {}

pub unsafe fn set_pad(_gpio: *mut c_void, _pin: u32) {}

pub unsafe fn clear_pad(_gpio: *mut c_void, _pin: u32) {}

pub unsafe fn io_write(_pin: VescPin, _level: i32) -> bool {
    DIGITAL_WRITE_COUNT.fetch_add(1, Ordering::Relaxed);
    LAST_DIGITAL_WRITE_PIN.store(_pin.0, Ordering::Relaxed);
    LAST_DIGITAL_WRITE_LEVEL.store(_level, Ordering::Release);
    true
}

pub unsafe fn io_read(_pin: VescPin) -> bool {
    false
}

pub unsafe fn io_read_analog(pin: VescPin) -> f32 {
    match pin.0 {
        7 => f32::from_bits(ADC1_VOLTAGE.load(Ordering::Relaxed)),
        8 => f32::from_bits(ADC2_VOLTAGE.load(Ordering::Relaxed)),
        _ => 0.0,
    }
}

pub unsafe fn app_is_output_disabled() -> Option<bool> {
    OUTPUT_DISABLED_AVAILABLE
        .load(Ordering::Relaxed)
        .then_some(false)
}

pub unsafe fn store_backup_data() -> Option<bool> {
    BACKUP_AVAILABLE.load(Ordering::Relaxed).then_some(true)
}

// C map: these host replacements model the motor slots declared at
// `third_party/vesc_pkg_lib/vesc_c_if.h:435-476`. Float Out Boy reads them in
// `third_party/float-out-boy/src/motor_data.c:75-125` and writes motor commands in
// `third_party/float-out-boy/src/motor_control.c:92-117`.
// IMU replacements preserve `third_party/vesc/imu/imu.c:414-443`; the typed
// SDK values feed `third_party/float-out-boy/src/balance_filter.c:54-59`.
// Thread replacements model `third_party/vesc_pkg_lib/vesc_c_if.h:387-403`
// as used by `third_party/float-out-boy/src/main.c:1075-1080,2439-2445`.

static LOCKED: AtomicBool = AtomicBool::new(false);
static RESET_TIMEOUT_COUNT: AtomicUsize = AtomicUsize::new(0);
static CURRENT_OFF_DELAY_COUNT: AtomicUsize = AtomicUsize::new(0);
static CURRENT_COUNT: AtomicUsize = AtomicUsize::new(0);
static DIGITAL_WRITE_COUNT: AtomicUsize = AtomicUsize::new(0);
static LAST_DIGITAL_WRITE_PIN: AtomicU32 = AtomicU32::new(u32::MAX);
static LAST_DIGITAL_WRITE_LEVEL: AtomicI32 = AtomicI32::new(0);
static DUTY_COUNT: AtomicUsize = AtomicUsize::new(0);
static BRAKE_CURRENT_COUNT: AtomicUsize = AtomicUsize::new(0);
static CURRENT_OFF_DELAY: AtomicU32 = AtomicU32::new(0);
static CURRENT: AtomicU32 = AtomicU32::new(0);
static DUTY: AtomicU32 = AtomicU32::new(0);
static BRAKE_CURRENT: AtomicU32 = AtomicU32::new(0);
static AUDIO_SAMPLE_TABLE: [f32; 3] = [0.1, 0.2, 0.3];
static ELECTRICAL_SPEED: AtomicU32 = AtomicU32::new(0);
static VEHICLE_SPEED: AtomicU32 = AtomicU32::new(0);
static MOTOR_CURRENT: AtomicU32 = AtomicU32::new(0);
static DIRECTIONAL_MOTOR_CURRENT: AtomicU32 = AtomicU32::new(0);
static MOTOR_CURRENT_MAX: AtomicU32 = AtomicU32::new(0);
static MOTOR_CURRENT_MIN: AtomicU32 = AtomicU32::new(0);
static INPUT_CURRENT_MAX: AtomicU32 = AtomicU32::new(0);
static INPUT_CURRENT_MIN: AtomicU32 = AtomicU32::new(0);
static ABSOLUTE_CURRENT_MAX: AtomicU32 = AtomicU32::new(0);
static ELECTRICAL_SPEED_MIN: AtomicU32 = AtomicU32::new(0);
static ELECTRICAL_SPEED_MAX: AtomicU32 = AtomicU32::new(0);
static ELECTRICAL_SPEED_RAMP_START: AtomicU32 = AtomicU32::new(0);
static ELECTRICAL_SPEED_BRAKE_MAX: AtomicU32 = AtomicU32::new(0);
static ELECTRICAL_SPEED_BRAKE_CURRENT_MAX: AtomicU32 = AtomicU32::new(0);
static IMU_SAMPLE_RATE: AtomicU32 = AtomicU32::new(0);
static IMU_ROTATION_ROLL: AtomicU32 = AtomicU32::new(0);
static IMU_ROTATION_PITCH: AtomicU32 = AtomicU32::new(0);
static IMU_ROTATION_YAW: AtomicU32 = AtomicU32::new(0);
static DUTY_CYCLE_MINIMUM: AtomicU32 = AtomicU32::new(0);
static IMU_ACCELERATION_CONFIDENCE_DECAY: AtomicU32 = AtomicU32::new(0);
static IMU_MAHONY_KP: AtomicU32 = AtomicU32::new(0);
static IMU_MAHONY_KI: AtomicU32 = AtomicU32::new(0);
static IMU_MADGWICK_BETA: AtomicU32 = AtomicU32::new(0);
static IMU_ACCELERATION_OFFSET_X: AtomicU32 = AtomicU32::new(0);
static IMU_ACCELERATION_OFFSET_Y: AtomicU32 = AtomicU32::new(0);
static IMU_ACCELERATION_OFFSET_Z: AtomicU32 = AtomicU32::new(0);
static IMU_GYRO_OFFSET_X: AtomicU32 = AtomicU32::new(0);
static IMU_GYRO_OFFSET_Y: AtomicU32 = AtomicU32::new(0);
static IMU_GYRO_OFFSET_Z: AtomicU32 = AtomicU32::new(0);
static GEAR_RATIO: AtomicU32 = AtomicU32::new(0);
static WHEEL_DIAMETER: AtomicU32 = AtomicU32::new(0);
static FOC_MOTOR_RESISTANCE: AtomicU32 = AtomicU32::new(0);
static FOC_MOTOR_INDUCTANCE: AtomicU32 = AtomicU32::new(0);
static FOC_MOTOR_FLUX_LINKAGE: AtomicU32 = AtomicU32::new(0);
static BATTERY_CAPACITY: AtomicU32 = AtomicU32::new(0);
static MOTOR_NO_LOAD_CURRENT: AtomicU32 = AtomicU32::new(0);
static INPUT_VOLTAGE_MIN: AtomicU32 = AtomicU32::new(0);
static INPUT_VOLTAGE_MAX: AtomicU32 = AtomicU32::new(0);
static BATTERY_CUT_START_VOLTAGE: AtomicU32 = AtomicU32::new(0);
static BATTERY_CUT_END_VOLTAGE: AtomicU32 = AtomicU32::new(0);
static MOSFET_TEMPERATURE_LIMIT_START: AtomicU32 = AtomicU32::new(0);
static MOSFET_TEMPERATURE_LIMIT_END: AtomicU32 = AtomicU32::new(0);
static MOTOR_TEMPERATURE_LIMIT_START: AtomicU32 = AtomicU32::new(0);
static MOTOR_TEMPERATURE_LIMIT_END: AtomicU32 = AtomicU32::new(0);
static TEMPERATURE_ACCELERATION_DECREASE: AtomicU32 = AtomicU32::new(0);
static DUTY_CYCLE_LIMIT: AtomicU32 = AtomicU32::new(0);
static BATTERY_CELL_COUNT: AtomicI32 = AtomicI32::new(0);
static BATTERY_TYPE: AtomicI32 = AtomicI32::new(0);
static APP_CAN_BAUD_RATE: AtomicI32 = AtomicI32::new(0);
static APP_CAN_MODE: AtomicI32 = AtomicI32::new(0);
static IMU_AHRS_MODE: AtomicI32 = AtomicI32::new(0);
static APP_SHUTDOWN_MODE: AtomicI32 = AtomicI32::new(0);
static MOTOR_POLE_COUNT: AtomicI32 = AtomicI32::new(0);
static CONFIG_WRITE_OK: AtomicBool = AtomicBool::new(true);
const CONFIG_FLOAT_WRITE_RESULT_CAPACITY: usize = 8;
static CONFIG_FLOAT_WRITE_RESULTS: [AtomicBool; CONFIG_FLOAT_WRITE_RESULT_CAPACITY] =
    [const { AtomicBool::new(true) }; CONFIG_FLOAT_WRITE_RESULT_CAPACITY];
static CONFIG_FLOAT_WRITE_RESULT_COUNT: AtomicUsize = AtomicUsize::new(0);
static CONFIG_FLOAT_WRITE_RESULT_INDEX: AtomicUsize = AtomicUsize::new(0);
static CONFIG_FLOAT_WRITE_COUNT: AtomicUsize = AtomicUsize::new(0);
static CONFIG_STORE_OK: AtomicBool = AtomicBool::new(true);
static CONFIG_STORE_COUNT: AtomicUsize = AtomicUsize::new(0);
static INPUT_CURRENT: AtomicU32 = AtomicU32::new(0);
static INPUT_CURRENT_UNFILTERED: AtomicU32 = AtomicU32::new(0);
static DUTY_CYCLE: AtomicU32 = AtomicU32::new(0);
static FOC_IQ_CURRENT: AtomicU32 = AtomicU32::new(2.5_f32.to_bits());
static RELEASE_COUNT: AtomicUsize = AtomicUsize::new(0);
static FOC_ID_CURRENT: AtomicU32 = AtomicU32::new(0);
static HAS_FOC_ID_CURRENT: AtomicBool = AtomicBool::new(false);
static FOC_AUDIO_AVAILABLE: AtomicBool = AtomicBool::new(true);
static FOC_AUDIO_STOP_AVAILABLE: AtomicBool = AtomicBool::new(true);
static FOC_AUDIO_TABLE_INSTALLED: AtomicBool = AtomicBool::new(false);
static FOC_TONE_COUNT: AtomicUsize = AtomicUsize::new(0);
static FOC_TONE_CHANNEL: AtomicI32 = AtomicI32::new(0);
static FOC_TONE_FREQUENCY: AtomicU32 = AtomicU32::new(0);
static FOC_TONE_VOLTAGE: AtomicU32 = AtomicU32::new(0);
static FOC_OPEN_LOOP_AVAILABLE: AtomicBool = AtomicBool::new(true);
static FOC_FW_OVERRIDE_AVAILABLE: AtomicBool = AtomicBool::new(true);
static BULK_EEPROM_AVAILABLE: AtomicBool = AtomicBool::new(true);
static FW_VERSION_MAJOR: AtomicU8 = AtomicU8::new(7);
static FW_VERSION_MINOR: AtomicU8 = AtomicU8::new(0);
const MAX_TERMINAL_REPLY_LEN: usize = 64;
static TERMINAL_REPLY_BYTES: [AtomicU8; MAX_TERMINAL_REPLY_LEN] =
    [const { AtomicU8::new(0) }; MAX_TERMINAL_REPLY_LEN];
static TERMINAL_REPLY_LEN: AtomicUsize = AtomicUsize::new(0);
static UART_AVAILABLE: AtomicBool = AtomicBool::new(true);
static PACKET_AVAILABLE: AtomicBool = AtomicBool::new(true);
static COMMANDS_AVAILABLE: AtomicBool = AtomicBool::new(true);
static TERMINAL_AVAILABLE: AtomicBool = AtomicBool::new(true);
static ENCODER_AVAILABLE: AtomicBool = AtomicBool::new(true);
static PLOT_AVAILABLE: AtomicBool = AtomicBool::new(true);
static GNSS_AVAILABLE: AtomicBool = AtomicBool::new(true);
static PWM_AVAILABLE: AtomicBool = AtomicBool::new(true);
static CAN_AVAILABLE: AtomicBool = AtomicBool::new(true);
static BACKUP_AVAILABLE: AtomicBool = AtomicBool::new(true);
static NVM_AVAILABLE: AtomicBool = AtomicBool::new(true);
static TIMEOUT_OCCURRED: AtomicBool = AtomicBool::new(true);
static DISTANCE_ABS: AtomicU32 = AtomicU32::new(0);
static SIGNED_DISTANCE: AtomicU32 = AtomicU32::new(0);
static TACHOMETER_VALUE: AtomicI32 = AtomicI32::new(1234);
static TACHOMETER_ABS_VALUE: AtomicI32 = AtomicI32::new(5678);
static SELECTED_MOTOR: AtomicI32 = AtomicI32::new(1);
static ISR_ACTIVE_MOTOR: AtomicI32 = AtomicI32::new(0);
static MOSFET_TEMPERATURE: AtomicU32 = AtomicU32::new(0);
static MOTOR_TEMPERATURE: AtomicU32 = AtomicU32::new(0);
static ODOMETER: AtomicU64 = AtomicU64::new(0);
static PID_POSITION_OFFSET: AtomicU32 = AtomicU32::new(0);
static PID_POSITION_OFFSET_STORED: AtomicBool = AtomicBool::new(false);
static AMP_HOURS_DISCHARGED: AtomicU32 = AtomicU32::new(0);
static AMP_HOURS_CHARGED: AtomicU32 = AtomicU32::new(0);
static WATT_HOURS_DISCHARGED: AtomicU32 = AtomicU32::new(0);
static WATT_HOURS_CHARGED: AtomicU32 = AtomicU32::new(0);
static BATTERY_LEVEL: AtomicU32 = AtomicU32::new(0);
static BATTERY_WATT_HOURS_REMAINING: AtomicU32 = AtomicU32::new(0);
static FIRMWARE_FAULT: AtomicU32 = AtomicU32::new(0);
static INPUT_VOLTAGE: AtomicU32 = AtomicU32::new(0);
static PPM_INPUT: AtomicU32 = AtomicU32::new(0);
static PPM_AGE: AtomicU32 = AtomicU32::new(0);
static PPM_SUPPORTED: AtomicBool = AtomicBool::new(true);
static PPM_AVAILABLE: AtomicBool = AtomicBool::new(true);
static PPM_AGE_AVAILABLE: AtomicBool = AtomicBool::new(true);
static OUTPUT_DISABLED_AVAILABLE: AtomicBool = AtomicBool::new(true);
static REMOTE_INPUT_Y: AtomicU32 = AtomicU32::new(0);
static REMOTE_AGE: AtomicU32 = AtomicU32::new(0);
static REMOTE_SUPPORTED: AtomicBool = AtomicBool::new(true);
static IMU_STARTUP_DONE: AtomicBool = AtomicBool::new(false);
static IMU_ROLL: AtomicU32 = AtomicU32::new(0);
static IMU_PITCH: AtomicU32 = AtomicU32::new(0);
static IMU_YAW: AtomicU32 = AtomicU32::new(0);
static IMU_GYRO: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static IMU_ACCEL: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static IMU_QUATERNION: [AtomicU32; 4] = [const { AtomicU32::new(0) }; 4];
static IMU_CALIBRATION_VALID: AtomicBool = AtomicBool::new(true);
static FLAT_BUFFER: [u8; 256] = [0; 256];
static CAN_STATUS: CanStatusMsg = CanStatusMsg {
    id: 7,
    rx_time: 123,
    rpm: 1200.0,
    current: 4.5,
    duty: 0.25,
};
static CAN_STATUS_DUTY_BITS: AtomicU32 = AtomicU32::new(0x3e80_0000);
static CAN_STATUS_2: CanStatusMsg2 = CanStatusMsg2 {
    id: 7,
    rx_time: 123,
    amp_hours: 1.25,
    amp_hours_charged: 2.5,
};
static CAN_STATUS_3: CanStatusMsg3 = CanStatusMsg3 {
    id: 7,
    rx_time: 123,
    watt_hours: 10.0,
    watt_hours_charged: 4.0,
};
static CAN_STATUS_4: CanStatusMsg4 = CanStatusMsg4 {
    id: 7,
    rx_time: 123,
    temp_fet: 45.0,
    temp_motor: 50.0,
    current_in: 3.0,
    pid_pos_now: 12.0,
};
static CAN_STATUS_5: CanStatusMsg5 = CanStatusMsg5 {
    id: 7,
    rx_time: 123,
    v_in: 48.0,
    tacho_value: 1234,
};
static CAN_STATUS_6: CanStatusMsg6 = CanStatusMsg6 {
    id: 7,
    rx_time: 123,
    adc_1: 1.0,
    adc_2: 2.0,
    adc_3: 3.0,
    ppm: 0.5,
};
static CAN_STATUS_PPM_BITS: AtomicU32 = AtomicU32::new(0x3f00_0000);
static THREAD_SPAWN_COUNT: AtomicUsize = AtomicUsize::new(0);
static THREAD_SPAWN_STACKS: [AtomicUsize; 2] = [const { AtomicUsize::new(0) }; 2];
static THREAD_SPAWN_RESULTS: [AtomicUsize; 2] = [AtomicUsize::new(1), AtomicUsize::new(2)];
static THREAD_TERMINATE_COUNT: AtomicUsize = AtomicUsize::new(0);
static THREAD_TERMINATED: [AtomicUsize; 2] = [const { AtomicUsize::new(0) }; 2];
static THREAD_TERMINATE_CHECKS: AtomicUsize = AtomicUsize::new(0);
static THREAD_TERMINATE_AFTER: AtomicUsize = AtomicUsize::new(usize::MAX);
static THREAD_SLEEP_COUNT: AtomicUsize = AtomicUsize::new(0);
static THREAD_SLEEP_MICROS: [AtomicU32; 2] = [const { AtomicU32::new(0) }; 2];
static THREAD_PRIORITY_COUNT: AtomicUsize = AtomicUsize::new(0);
static THREAD_PRIORITIES: [AtomicI32; 2] = [const { AtomicI32::new(0) }; 2];
const EEPROM_WORDS: usize = 128;
static EEPROM: [AtomicU32; EEPROM_WORDS] = [const { AtomicU32::new(0) }; EEPROM_WORDS];
static EEPROM_PRESENT: [AtomicBool; EEPROM_WORDS] =
    [const { AtomicBool::new(false) }; EEPROM_WORDS];
static EEPROM_READ_FAILURE: AtomicI32 = AtomicI32::new(-1);
static EEPROM_WRITE_FAILURE: AtomicI32 = AtomicI32::new(-1);
static EEPROM_WRITE_COUNT: AtomicUsize = AtomicUsize::new(0);
static BULK_EEPROM_CALL_COUNT: AtomicUsize = AtomicUsize::new(0);
static EEPROM_WRITE_FAILURE_AT_COUNT: AtomicUsize = AtomicUsize::new(usize::MAX);
const MAX_COMMAND_RECORDS: usize = 8;
const MAX_COMMAND_RECORD_LEN: usize = 64;
static COMMAND_RECORD_COUNT: AtomicUsize = AtomicUsize::new(0);
static COMMAND_RECORD_LENS: [AtomicUsize; MAX_COMMAND_RECORDS] =
    [const { AtomicUsize::new(0) }; MAX_COMMAND_RECORDS];
static COMMAND_RECORD_BYTES: [[AtomicU8; MAX_COMMAND_RECORD_LEN]; MAX_COMMAND_RECORDS] =
    [const { [const { AtomicU8::new(0) }; MAX_COMMAND_RECORD_LEN] }; MAX_COMMAND_RECORDS];
const NVM_BYTES: usize = 256;
static NVM: [AtomicU8; NVM_BYTES] = [const { AtomicU8::new(0) }; NVM_BYTES];
static NVM_FAILURE: AtomicBool = AtomicBool::new(false);
static NVM_SUPPORTED: AtomicBool = AtomicBool::new(true);
static LBM_FLOAT_TABLE: [AtomicU32; LBM_FLOAT_SLOTS] =
    [const { AtomicU32::new(0) }; LBM_FLOAT_SLOTS];
static LBM_FLOAT_NEXT: AtomicUsize = AtomicUsize::new(0);
static LBM_CONS_CAR: AtomicU32 = AtomicU32::new(0);
static LBM_CONS_CDR: AtomicU32 = AtomicU32::new(0);
static LBM_SYMBOL_ID: AtomicU32 = AtomicU32::new(0);
static LBM_MESSAGE_FAILURE: AtomicBool = AtomicBool::new(false);
static LBM_EVAL_PAUSED: AtomicBool = AtomicBool::new(false);
static LBM_STRING: &CStr = c"vesc";
const LBM_BYTE_ARRAY: u32 = 0x03;
static CLOCK_TICKS: AtomicU32 = AtomicU32::new(0);
static NEXT_SPEED_DELAY_US: AtomicU32 = AtomicU32::new(0);
static TIMER_TICKS: AtomicU32 = AtomicU32::new(0);
static CLOCK_REMAINDER_US: AtomicU32 = AtomicU32::new(0);
static REGISTERED_APP_DATA: AtomicUsize = AtomicUsize::new(0);
static REGISTERED_IMU_READ: AtomicUsize = AtomicUsize::new(0);
static REGISTERED_CUSTOM_GET: AtomicUsize = AtomicUsize::new(0);
static REGISTERED_CUSTOM_SET: AtomicUsize = AtomicUsize::new(0);
static REGISTERED_CUSTOM_XML: AtomicUsize = AtomicUsize::new(0);
static SPAWNED_TYPE_LOCK: AtomicBool = AtomicBool::new(false);
struct SpawnedTypesSync(
    core::cell::UnsafeCell<[Option<(core::any::TypeId, bool)>; crate::thread::MAX_PACKAGE_THREADS]>,
);
// SAFETY: all access to the array is guarded by SPAWNED_TYPE_LOCK.
unsafe impl Sync for SpawnedTypesSync {}
static SPAWNED_TYPES: SpawnedTypesSync = SpawnedTypesSync(core::cell::UnsafeCell::new(
    [None; crate::thread::MAX_PACKAGE_THREADS],
));
static REGISTERED_CUSTOM_LEN: AtomicUsize = AtomicUsize::new(0);
static REGISTERED_TERMINAL: AtomicUsize = AtomicUsize::new(0);
struct SpawnedTypeGuard;

impl Drop for SpawnedTypeGuard {
    fn drop(&mut self) {
        SPAWNED_TYPE_LOCK.store(false, Ordering::Release);
    }
}

struct PlotState {
    current_graph: i32,
    points: crate::rust_alloc::vec::Vec<(i32, f32, f32)>,
}

struct PlotStateSync(core::cell::UnsafeCell<PlotState>);

// SAFETY: all access to `PlotState` is serialized by `PLOT_STATE_LOCK`.
unsafe impl Sync for PlotStateSync {}

static PLOT_STATE_LOCK: AtomicBool = AtomicBool::new(false);
static PLOT_STATE: PlotStateSync = PlotStateSync(core::cell::UnsafeCell::new(PlotState {
    current_graph: 0,
    points: crate::rust_alloc::vec::Vec::new(),
}));

struct PlotStateGuard;

impl Drop for PlotStateGuard {
    fn drop(&mut self) {
        PLOT_STATE_LOCK.store(false, Ordering::Release);
    }
}

fn with_plot_state<R>(f: impl FnOnce(&mut PlotState) -> R) -> R {
    while PLOT_STATE_LOCK
        .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        spin_loop();
    }
    let _guard = PlotStateGuard;
    // SAFETY: `PLOT_STATE_LOCK` grants exclusive access to `PLOT_STATE`.
    f(unsafe { &mut *PLOT_STATE.0.get() })
}

fn reset_plot_state() {
    with_plot_state(|state| {
        state.current_graph = 0;
        state.points.clear();
    });
}

pub(crate) fn plot_points() -> crate::rust_alloc::vec::Vec<(i32, f32, f32)> {
    with_plot_state(|state| state.points.clone())
}
static LAST_APP_DATA_REPLY: [AtomicU8; crate::MAX_APP_DATA_PAYLOAD_LEN] =
    [const { AtomicU8::new(0) }; crate::MAX_APP_DATA_PAYLOAD_LEN];
static LAST_APP_DATA_REPLY_LEN: AtomicUsize = AtomicUsize::new(0);
static HAS_APP_DATA_REPLY: AtomicBool = AtomicBool::new(false);
static MUTEX_TOKEN: u8 = 0;
static MUTEX_LOCK_COUNT: AtomicUsize = AtomicUsize::new(0);
static MUTEX_UNLOCK_COUNT: AtomicUsize = AtomicUsize::new(0);
static MUTEX_FREE_COUNT: AtomicUsize = AtomicUsize::new(0);
static MUTEX_CREATE_FAILURE: AtomicBool = AtomicBool::new(false);
static SEMAPHORE_TOKEN: u8 = 0;
static SEMAPHORE_CREATE_FAILURE: AtomicBool = AtomicBool::new(false);
static SEMAPHORE_TIMEOUT_FAILURE: AtomicBool = AtomicBool::new(false);
static SEMAPHORE_WAIT_COUNT: AtomicUsize = AtomicUsize::new(0);
static SEMAPHORE_TIMED_WAIT_TICKS: AtomicU32 = AtomicU32::new(u32::MAX);
static SEMAPHORE_SIGNAL_COUNT: AtomicUsize = AtomicUsize::new(0);
static SEMAPHORE_RESET_COUNT: AtomicUsize = AtomicUsize::new(0);
static SEMAPHORE_FREE_COUNT: AtomicUsize = AtomicUsize::new(0);
static SHUTDOWN_DISABLE_SUPPORTED: AtomicBool = AtomicBool::new(true);
static PRESENCE_OVERRIDE_SET: AtomicBool = AtomicBool::new(false);
static PRESENCE_OVERRIDE_BITS: [AtomicU64; vescpkg_rs_sys::VescIfPresence::WORD_COUNT] =
    [const { AtomicU64::new(0) }; vescpkg_rs_sys::VescIfPresence::WORD_COUNT];
static SHUTDOWN_DISABLED: AtomicBool = AtomicBool::new(false);

pub(crate) struct MotorOutputState {
    pub reset_timeout_count: usize,
    pub current_off_delay_count: usize,
    pub current_count: usize,
    pub duty_count: usize,
    pub brake_current_count: usize,
    pub foc_tone_count: usize,
    pub current_off_delay: f32,
    pub current: f32,
    pub duty: f32,
    pub brake_current: f32,
    pub foc_tone_channel: i32,
    pub foc_tone_frequency: f32,
    pub foc_tone_voltage: f32,
}

pub(crate) struct FirmwareLockGuard;

impl Drop for FirmwareLockGuard {
    fn drop(&mut self) {
        LOCKED.store(false, Ordering::Release);
    }
}

fn reset_temperature_settings() {
    MOSFET_TEMPERATURE_LIMIT_START.store(85.0_f32.to_bits(), Ordering::Relaxed);
    MOSFET_TEMPERATURE_LIMIT_END.store(90.0_f32.to_bits(), Ordering::Relaxed);
    MOTOR_TEMPERATURE_LIMIT_START.store(85.0_f32.to_bits(), Ordering::Relaxed);
    MOTOR_TEMPERATURE_LIMIT_END.store(95.0_f32.to_bits(), Ordering::Relaxed);
    TEMPERATURE_ACCELERATION_DECREASE.store(0.0_f32.to_bits(), Ordering::Relaxed);
}

#[allow(clippy::too_many_lines, reason = "resets the flat fake-firmware state")]
fn reset_motor_state() {
    clear_digital_writes();
    RESET_TIMEOUT_COUNT.store(0, Ordering::Relaxed);
    CURRENT_OFF_DELAY_COUNT.store(0, Ordering::Relaxed);
    CURRENT_COUNT.store(0, Ordering::Relaxed);
    DUTY_COUNT.store(0, Ordering::Relaxed);
    BRAKE_CURRENT_COUNT.store(0, Ordering::Relaxed);
    FOC_TONE_COUNT.store(0, Ordering::Relaxed);
    CURRENT_OFF_DELAY.store(0.0_f32.to_bits(), Ordering::Relaxed);
    CURRENT.store(0.0_f32.to_bits(), Ordering::Relaxed);
    DUTY.store(0.0_f32.to_bits(), Ordering::Relaxed);
    BRAKE_CURRENT.store(0.0_f32.to_bits(), Ordering::Relaxed);
    FOC_TONE_CHANNEL.store(0, Ordering::Relaxed);
    FOC_TONE_FREQUENCY.store(0.0_f32.to_bits(), Ordering::Relaxed);
    FOC_TONE_VOLTAGE.store(0.0_f32.to_bits(), Ordering::Relaxed);
    ELECTRICAL_SPEED.store(0.0_f32.to_bits(), Ordering::Relaxed);
    VEHICLE_SPEED.store(0.0_f32.to_bits(), Ordering::Relaxed);
    MOTOR_CURRENT.store(0.0_f32.to_bits(), Ordering::Relaxed);
    DIRECTIONAL_MOTOR_CURRENT.store(0.0_f32.to_bits(), Ordering::Relaxed);
    MOTOR_CURRENT_MAX.store(100.0_f32.to_bits(), Ordering::Relaxed);
    MOTOR_CURRENT_MIN.store((-100.0_f32).to_bits(), Ordering::Relaxed);
    INPUT_CURRENT_MAX.store(60.0_f32.to_bits(), Ordering::Relaxed);
    INPUT_CURRENT_MIN.store((-60.0_f32).to_bits(), Ordering::Relaxed);
    ABSOLUTE_CURRENT_MAX.store(150.0_f32.to_bits(), Ordering::Relaxed);
    ELECTRICAL_SPEED_MIN.store(0.0_f32.to_bits(), Ordering::Relaxed);
    ELECTRICAL_SPEED_MAX.store(12_000.0_f32.to_bits(), Ordering::Relaxed);
    ELECTRICAL_SPEED_RAMP_START.store(500.0_f32.to_bits(), Ordering::Relaxed);
    ELECTRICAL_SPEED_BRAKE_MAX.store(10_000.0_f32.to_bits(), Ordering::Relaxed);
    ELECTRICAL_SPEED_BRAKE_CURRENT_MAX.store(8_000.0_f32.to_bits(), Ordering::Relaxed);
    IMU_SAMPLE_RATE.store(500.0_f32.to_bits(), Ordering::Relaxed);
    IMU_ROTATION_ROLL.store(0.0_f32.to_bits(), Ordering::Relaxed);
    IMU_ROTATION_PITCH.store(0.0_f32.to_bits(), Ordering::Relaxed);
    IMU_ROTATION_YAW.store(0.0_f32.to_bits(), Ordering::Relaxed);
    IMU_MAHONY_KP.store(2.0_f32.to_bits(), Ordering::Relaxed);
    IMU_MAHONY_KI.store(0.05_f32.to_bits(), Ordering::Relaxed);
    IMU_MADGWICK_BETA.store(0.1_f32.to_bits(), Ordering::Relaxed);
    IMU_ACCELERATION_CONFIDENCE_DECAY.store(1.0_f32.to_bits(), Ordering::Relaxed);
    IMU_ACCELERATION_OFFSET_X.store(0.0_f32.to_bits(), Ordering::Relaxed);
    IMU_ACCELERATION_OFFSET_Y.store(0.0_f32.to_bits(), Ordering::Relaxed);
    IMU_ACCELERATION_OFFSET_Z.store(0.0_f32.to_bits(), Ordering::Relaxed);
    IMU_GYRO_OFFSET_X.store(0.0_f32.to_bits(), Ordering::Relaxed);
    IMU_GYRO_OFFSET_Y.store(0.0_f32.to_bits(), Ordering::Relaxed);
    IMU_GYRO_OFFSET_Z.store(0.0_f32.to_bits(), Ordering::Relaxed);
    GEAR_RATIO.store(2.5_f32.to_bits(), Ordering::Relaxed);
    WHEEL_DIAMETER.store(0.165_f32.to_bits(), Ordering::Relaxed);
    FOC_MOTOR_RESISTANCE.store(0.03_f32.to_bits(), Ordering::Relaxed);
    FOC_MOTOR_INDUCTANCE.store(0.000_012_f32.to_bits(), Ordering::Relaxed);
    FOC_MOTOR_FLUX_LINKAGE.store(0.004_f32.to_bits(), Ordering::Relaxed);
    BATTERY_CAPACITY.store(20.0_f32.to_bits(), Ordering::Relaxed);
    MOTOR_NO_LOAD_CURRENT.store(1.5_f32.to_bits(), Ordering::Relaxed);
    INPUT_VOLTAGE_MIN.store(20.0_f32.to_bits(), Ordering::Relaxed);
    INPUT_VOLTAGE_MAX.store(60.0_f32.to_bits(), Ordering::Relaxed);
    BATTERY_CUT_START_VOLTAGE.store(30.0_f32.to_bits(), Ordering::Relaxed);
    BATTERY_CUT_END_VOLTAGE.store(28.0_f32.to_bits(), Ordering::Relaxed);
    reset_temperature_settings();
    DUTY_CYCLE_LIMIT.store(0.95_f32.to_bits(), Ordering::Relaxed);
    DUTY_CYCLE_MINIMUM.store(0.05_f32.to_bits(), Ordering::Relaxed);
    TEMPERATURE_ACCELERATION_DECREASE.store(0.5_f32.to_bits(), Ordering::Relaxed);
    CAN_STATUS_DUTY_BITS.store(0x3e80_0000, Ordering::Relaxed);
    CAN_STATUS_PPM_BITS.store(0x3f00_0000, Ordering::Relaxed);
    BATTERY_CELL_COUNT.store(0, Ordering::Relaxed);
    BATTERY_TYPE.store(0, Ordering::Relaxed);
    APP_CAN_BAUD_RATE.store(2, Ordering::Relaxed);
    APP_CAN_MODE.store(2, Ordering::Relaxed);
    IMU_AHRS_MODE.store(0, Ordering::Relaxed);
    APP_SHUTDOWN_MODE.store(1, Ordering::Relaxed);
    MOTOR_POLE_COUNT.store(14, Ordering::Relaxed);
    CONFIG_WRITE_OK.store(true, Ordering::Relaxed);
    CONFIG_FLOAT_WRITE_RESULT_COUNT.store(0, Ordering::Relaxed);
    CONFIG_FLOAT_WRITE_RESULT_INDEX.store(0, Ordering::Relaxed);
    CONFIG_FLOAT_WRITE_COUNT.store(0, Ordering::Relaxed);
    CONFIG_STORE_OK.store(true, Ordering::Relaxed);
    CONFIG_STORE_COUNT.store(0, Ordering::Relaxed);
    INPUT_CURRENT.store(0.0_f32.to_bits(), Ordering::Relaxed);
    INPUT_CURRENT_UNFILTERED.store(8.0_f32.to_bits(), Ordering::Relaxed);
    DUTY_CYCLE.store(0.0_f32.to_bits(), Ordering::Relaxed);
    RELEASE_COUNT.store(0, Ordering::Relaxed);
    FOC_IQ_CURRENT.store(2.5_f32.to_bits(), Ordering::Relaxed);
    FOC_ID_CURRENT.store(0.0_f32.to_bits(), Ordering::Relaxed);
    HAS_FOC_ID_CURRENT.store(false, Ordering::Relaxed);
    FOC_AUDIO_AVAILABLE.store(true, Ordering::Relaxed);
    FOC_AUDIO_STOP_AVAILABLE.store(true, Ordering::Relaxed);
    FOC_AUDIO_TABLE_INSTALLED.store(false, Ordering::Relaxed);
    FOC_TONE_COUNT.store(0, Ordering::Relaxed);
    FOC_TONE_FREQUENCY.store(0, Ordering::Relaxed);
    FOC_TONE_VOLTAGE.store(0, Ordering::Relaxed);
    FOC_OPEN_LOOP_AVAILABLE.store(true, Ordering::Relaxed);
    FOC_FW_OVERRIDE_AVAILABLE.store(true, Ordering::Relaxed);
    BULK_EEPROM_AVAILABLE.store(true, Ordering::Relaxed);
    FW_VERSION_MAJOR.store(7, Ordering::Relaxed);
    FW_VERSION_MINOR.store(0, Ordering::Relaxed);
    TERMINAL_REPLY_LEN.store(0, Ordering::Relaxed);
    UART_AVAILABLE.store(true, Ordering::Relaxed);
    PACKET_AVAILABLE.store(true, Ordering::Relaxed);
    COMMANDS_AVAILABLE.store(true, Ordering::Relaxed);
    TERMINAL_AVAILABLE.store(true, Ordering::Relaxed);
    ENCODER_AVAILABLE.store(true, Ordering::Relaxed);
    PLOT_AVAILABLE.store(true, Ordering::Relaxed);
    GNSS_AVAILABLE.store(true, Ordering::Relaxed);
    PWM_AVAILABLE.store(true, Ordering::Relaxed);
    CAN_AVAILABLE.store(true, Ordering::Relaxed);
    BACKUP_AVAILABLE.store(true, Ordering::Relaxed);
    NVM_AVAILABLE.store(true, Ordering::Relaxed);
    TIMEOUT_OCCURRED.store(true, Ordering::Relaxed);
    DISTANCE_ABS.store(0.0_f32.to_bits(), Ordering::Relaxed);
    SIGNED_DISTANCE.store(0.0_f32.to_bits(), Ordering::Relaxed);
    TACHOMETER_VALUE.store(1234, Ordering::Relaxed);
    TACHOMETER_ABS_VALUE.store(5678, Ordering::Relaxed);
    SELECTED_MOTOR.store(1, Ordering::Relaxed);
    ISR_ACTIVE_MOTOR.store(0, Ordering::Relaxed);
    MOSFET_TEMPERATURE.store(0.0_f32.to_bits(), Ordering::Relaxed);
    MOTOR_TEMPERATURE.store(0.0_f32.to_bits(), Ordering::Relaxed);
    ODOMETER.store(0, Ordering::Relaxed);
    PID_POSITION_OFFSET.store(0.0_f32.to_bits(), Ordering::Relaxed);
    PID_POSITION_OFFSET_STORED.store(false, Ordering::Relaxed);
    AMP_HOURS_DISCHARGED.store(0.0_f32.to_bits(), Ordering::Relaxed);
    AMP_HOURS_CHARGED.store(0.0_f32.to_bits(), Ordering::Relaxed);
    WATT_HOURS_DISCHARGED.store(0.0_f32.to_bits(), Ordering::Relaxed);
    WATT_HOURS_CHARGED.store(0.0_f32.to_bits(), Ordering::Relaxed);
    BATTERY_LEVEL.store(0.0_f32.to_bits(), Ordering::Relaxed);
    BATTERY_WATT_HOURS_REMAINING.store(0.0_f32.to_bits(), Ordering::Relaxed);
    FIRMWARE_FAULT.store(0, Ordering::Relaxed);
    INPUT_VOLTAGE.store(0.0_f32.to_bits(), Ordering::Relaxed);
    PPM_INPUT.store(0.5_f32.to_bits(), Ordering::Relaxed);
    PPM_AGE.store(0.1_f32.to_bits(), Ordering::Relaxed);
    PPM_SUPPORTED.store(true, Ordering::Relaxed);
    PPM_AVAILABLE.store(true, Ordering::Relaxed);
    PPM_AGE_AVAILABLE.store(true, Ordering::Relaxed);
    OUTPUT_DISABLED_AVAILABLE.store(true, Ordering::Relaxed);
    REMOTE_INPUT_Y.store(0.75_f32.to_bits(), Ordering::Relaxed);
    REMOTE_AGE.store(0.2_f32.to_bits(), Ordering::Relaxed);
    REMOTE_SUPPORTED.store(true, Ordering::Relaxed);
}

fn reset_imu_and_threads() {
    IMU_STARTUP_DONE.store(false, Ordering::Relaxed);
    IMU_CALIBRATION_VALID.store(true, Ordering::Relaxed);
    store(&IMU_ROLL, 0.0);
    store(&IMU_PITCH, 0.0);
    store(&IMU_YAW, 0.0);
    for axis in &IMU_GYRO {
        store(axis, 0.0);
    }
    for (value, axis) in [1.0, 2.0, 3.0].into_iter().zip(&IMU_ACCEL) {
        store(axis, value);
    }
    for (value, component) in [1.0, 0.0, 0.0, 0.0].into_iter().zip(&IMU_QUATERNION) {
        store(component, value);
    }
    THREAD_SPAWN_COUNT.store(0, Ordering::Relaxed);
    for slot in &THREAD_SPAWN_STACKS {
        slot.store(0, Ordering::Relaxed);
    }
    for (value, slot) in [1, 2].into_iter().zip(&THREAD_SPAWN_RESULTS) {
        slot.store(value, Ordering::Relaxed);
    }
    THREAD_TERMINATE_COUNT.store(0, Ordering::Relaxed);
    for slot in &THREAD_TERMINATED {
        slot.store(0, Ordering::Relaxed);
    }
    THREAD_TERMINATE_CHECKS.store(0, Ordering::Relaxed);
    THREAD_TERMINATE_AFTER.store(usize::MAX, Ordering::Relaxed);
    THREAD_SLEEP_COUNT.store(0, Ordering::Relaxed);
    for slot in &THREAD_SLEEP_MICROS {
        slot.store(0, Ordering::Relaxed);
    }
    THREAD_PRIORITY_COUNT.store(0, Ordering::Relaxed);
    for slot in &THREAD_PRIORITIES {
        slot.store(0, Ordering::Relaxed);
    }
}

fn reset_storage_and_sync() {
    ADC1_VOLTAGE.store(1.2_f32.to_bits(), Ordering::Relaxed);
    ADC2_VOLTAGE.store(3.4_f32.to_bits(), Ordering::Relaxed);
    LOG_LEN.store(0, Ordering::Relaxed);
    for slot in &EEPROM_PRESENT {
        slot.store(false, Ordering::Relaxed);
    }
    EEPROM_READ_FAILURE.store(-1, Ordering::Relaxed);
    EEPROM_WRITE_FAILURE.store(-1, Ordering::Relaxed);
    EEPROM_WRITE_COUNT.store(0, Ordering::Relaxed);
    BULK_EEPROM_CALL_COUNT.store(0, Ordering::Relaxed);
    EEPROM_WRITE_FAILURE_AT_COUNT.store(usize::MAX, Ordering::Relaxed);
    COMMAND_RECORD_COUNT.store(0, Ordering::Relaxed);
    for slot in &COMMAND_RECORD_LENS {
        slot.store(0, Ordering::Relaxed);
    }
    for byte in &NVM {
        byte.store(0, Ordering::Relaxed);
    }
    NVM_FAILURE.store(false, Ordering::Relaxed);
    NVM_SUPPORTED.store(true, Ordering::Relaxed);
    CLOCK_TICKS.store(0, Ordering::Relaxed);
    NEXT_SPEED_DELAY_US.store(0, Ordering::Relaxed);
    TIMER_TICKS.store(0, Ordering::Relaxed);
    CLOCK_REMAINDER_US.store(0, Ordering::Relaxed);
    reset_registrations();
    reset_plot_state();
    MUTEX_LOCK_COUNT.store(0, Ordering::Relaxed);
    MUTEX_UNLOCK_COUNT.store(0, Ordering::Relaxed);
    MUTEX_FREE_COUNT.store(0, Ordering::Relaxed);
    MUTEX_CREATE_FAILURE.store(false, Ordering::Relaxed);
    SEMAPHORE_WAIT_COUNT.store(0, Ordering::Relaxed);
    SEMAPHORE_TIMED_WAIT_TICKS.store(u32::MAX, Ordering::Relaxed);
    SEMAPHORE_SIGNAL_COUNT.store(0, Ordering::Relaxed);
    SEMAPHORE_RESET_COUNT.store(0, Ordering::Relaxed);
    SEMAPHORE_FREE_COUNT.store(0, Ordering::Relaxed);
    SEMAPHORE_CREATE_FAILURE.store(false, Ordering::Relaxed);
    SEMAPHORE_TIMEOUT_FAILURE.store(false, Ordering::Relaxed);
    SHUTDOWN_DISABLE_SUPPORTED.store(true, Ordering::Relaxed);
    SHUTDOWN_DISABLED.store(false, Ordering::Relaxed);
    PRESENCE_OVERRIDE_SET.store(false, Ordering::Relaxed);
    for word in &PRESENCE_OVERRIDE_BITS {
        word.store(0, Ordering::Relaxed);
    }
    crate::eeprom::reset_provisional_bulk_eeprom_cache();
}

pub(crate) fn copy_last_log(output: &mut [u8]) -> usize {
    let len = LOG_LEN.load(Ordering::Acquire).min(output.len());
    for (output, stored) in output.iter_mut().zip(&LOG_BYTES).take(len) {
        *output = stored.load(Ordering::Relaxed);
    }
    len
}

pub(crate) fn digital_write_count() -> usize {
    DIGITAL_WRITE_COUNT.load(Ordering::Acquire)
}

pub(crate) fn last_digital_write() -> Option<(crate::DigitalPin, crate::DigitalOutputLevel)> {
    if DIGITAL_WRITE_COUNT.load(Ordering::Acquire) == 0 {
        return None;
    }
    let pin = crate::DigitalPin::from_raw(LAST_DIGITAL_WRITE_PIN.load(Ordering::Relaxed))?;
    let level = match LAST_DIGITAL_WRITE_LEVEL.load(Ordering::Acquire) {
        0 => crate::DigitalOutputLevel::Low,
        1 => crate::DigitalOutputLevel::High,
        _ => return None,
    };
    Some((pin, level))
}

pub(crate) fn clear_digital_writes() {
    DIGITAL_WRITE_COUNT.store(0, Ordering::Relaxed);
    LAST_DIGITAL_WRITE_PIN.store(u32::MAX, Ordering::Relaxed);
    LAST_DIGITAL_WRITE_LEVEL.store(0, Ordering::Relaxed);
}

pub(crate) fn lock_firmware() -> FirmwareLockGuard {
    while LOCKED
        .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        spin_loop();
    }
    reset_motor_state();
    reset_imu_and_threads();
    reset_storage_and_sync();
    FirmwareLockGuard
}

pub unsafe fn read_eeprom_var(word: *mut EepromVar, address: i32) -> bool {
    if EEPROM_READ_FAILURE.load(Ordering::Relaxed) == address {
        return false;
    }
    let Some((stored, present)) = usize::try_from(address)
        .ok()
        .and_then(|index| EEPROM.get(index).zip(EEPROM_PRESENT.get(index)))
    else {
        return false;
    };
    if !present.load(Ordering::Relaxed) {
        return false;
    }
    // SAFETY: the fake firmware accepts either null or one writable word.
    if let Some(word) = unsafe { word.as_mut() } {
        word.as_u32 = stored.load(Ordering::Relaxed);
        true
    } else {
        false
    }
}

pub unsafe fn store_eeprom_var(word: *mut EepromVar, address: i32) -> bool {
    let Some((stored, present)) = usize::try_from(address)
        .ok()
        .and_then(|index| EEPROM.get(index).zip(EEPROM_PRESENT.get(index)))
    else {
        return false;
    };
    let write_count = EEPROM_WRITE_COUNT.fetch_add(1, Ordering::Relaxed);
    if EEPROM_WRITE_FAILURE.load(Ordering::Relaxed) == address
        || EEPROM_WRITE_FAILURE_AT_COUNT.load(Ordering::Relaxed) == write_count
    {
        return false;
    }
    // SAFETY: the fake firmware accepts either null or one readable word.
    let Some(word) = (unsafe { word.as_ref() }) else {
        return false;
    };
    // SAFETY: host test storage writes and reads all `EepromVar` bits through `as_u32`.
    stored.store(unsafe { word.as_u32 }, Ordering::Relaxed);
    present.store(true, Ordering::Relaxed);
    true
}

#[cfg(feature = "provisional-bulk-eeprom")]
pub unsafe fn store_eeprom_vars(
    values: *const EepromVar,
    start_address: i32,
    count: usize,
) -> Option<bool> {
    if !BULK_EEPROM_AVAILABLE.load(Ordering::Acquire) {
        return None;
    }
    BULK_EEPROM_CALL_COUNT.fetch_add(1, Ordering::Relaxed);
    if values.is_null() {
        return Some(false);
    }
    let Ok(start) = usize::try_from(start_address) else {
        return Some(false);
    };
    if start >= EEPROM_WORDS || count > EEPROM_WORDS - start {
        return Some(false);
    }
    for offset in 0..count {
        // SAFETY: `offset < count` stays inside the caller's contiguous `values` buffer.
        let mut word = unsafe { *values.add(offset) };
        let Some(addr) = i32::try_from(start + offset).ok() else {
            return Some(false);
        };
        // SAFETY: `&raw mut word` points to an initialized local `EepromVar` for this call.
        if !unsafe { store_eeprom_var(&raw mut word, addr) } {
            return Some(false);
        }
    }
    Some(true)
}

pub(crate) fn fail_eeprom_read(offset: crate::EepromWordOffset) {
    if let Ok(address) = offset.checked_address() {
        EEPROM_READ_FAILURE.store(address, Ordering::Relaxed);
    }
}

pub(crate) fn fail_eeprom_write(offset: crate::EepromWordOffset) {
    if let Ok(address) = offset.checked_address() {
        EEPROM_WRITE_FAILURE.store(address, Ordering::Relaxed);
    }
}

pub(crate) fn fail_eeprom_write_after(successful_writes: usize) {
    let failure = EEPROM_WRITE_COUNT
        .load(Ordering::Relaxed)
        .saturating_add(successful_writes);
    EEPROM_WRITE_FAILURE_AT_COUNT.store(failure, Ordering::Relaxed);
}

pub(crate) fn eeprom_write_count() -> usize {
    EEPROM_WRITE_COUNT.load(Ordering::Relaxed)
}

pub unsafe fn read_nvm(buffer: *mut u8, len: u32, address: u32) -> Option<bool> {
    if !NVM_SUPPORTED.load(Ordering::Relaxed) || !NVM_AVAILABLE.load(Ordering::Relaxed) {
        return None;
    }
    let Some(end) = address
        .checked_add(len)
        .and_then(|end| usize::try_from(end).ok())
    else {
        return Some(false);
    };
    let start = usize::try_from(address).ok()?;
    let Some(buffer) = core::ptr::NonNull::new(buffer) else {
        return Some(false);
    };
    if end > NVM_BYTES || NVM_FAILURE.load(Ordering::Relaxed) {
        return Some(false);
    }
    for index in 0..usize::try_from(len).ok()? {
        let Some(stored) = start.checked_add(index).and_then(|offset| NVM.get(offset)) else {
            return Some(false);
        };
        // SAFETY: `index < len`, and the caller provides a writable `len`-byte buffer.
        let destination = unsafe { buffer.as_ptr().add(index) };
        // SAFETY: `destination` identifies one byte inside that writable buffer.
        unsafe { destination.write(stored.load(Ordering::Relaxed)) };
    }
    Some(true)
}

pub unsafe fn write_nvm(buffer: *mut u8, len: u32, address: u32) -> Option<bool> {
    if !NVM_SUPPORTED.load(Ordering::Relaxed) || !NVM_AVAILABLE.load(Ordering::Relaxed) {
        return None;
    }
    let Some(end) = address
        .checked_add(len)
        .and_then(|end| usize::try_from(end).ok())
    else {
        return Some(false);
    };
    let start = usize::try_from(address).ok()?;
    let Some(buffer) = core::ptr::NonNull::new(buffer) else {
        return Some(false);
    };
    if end > NVM_BYTES || NVM_FAILURE.load(Ordering::Relaxed) {
        return Some(false);
    }
    for index in 0..usize::try_from(len).ok()? {
        let Some(stored) = start.checked_add(index).and_then(|offset| NVM.get(offset)) else {
            return Some(false);
        };
        // SAFETY: `index < len`, and the caller provides a readable `len`-byte buffer.
        let source = unsafe { buffer.as_ptr().add(index) };
        // SAFETY: `source` identifies one initialized byte inside that buffer.
        let byte = unsafe { source.read() };
        stored.store(byte, Ordering::Relaxed);
    }
    Some(true)
}

pub unsafe fn wipe_nvm() -> Option<bool> {
    if !NVM_SUPPORTED.load(Ordering::Relaxed) || !NVM_AVAILABLE.load(Ordering::Relaxed) {
        return None;
    }
    if NVM_FAILURE.load(Ordering::Relaxed) {
        return Some(false);
    }
    for byte in &NVM {
        byte.store(0, Ordering::Relaxed);
    }
    Some(true)
}

pub(crate) fn fail_nvm_operations(fail: bool) {
    NVM_FAILURE.store(fail, Ordering::Relaxed);
}

pub(crate) fn set_nvm_supported(supported: bool) {
    NVM_SUPPORTED.store(supported, Ordering::Relaxed);
}

pub unsafe fn lbm_is_number(value: LbmValue) -> bool {
    value.0 & LBM_VALUE_TAG_MASK == LBM_INT_TAG || float_slot(value).is_some()
}

fn float_slot(value: LbmValue) -> Option<usize> {
    if value.0 & LBM_VALUE_TAG_MASK != LBM_FLOAT_TAG {
        return None;
    }
    let slot = (value.0 >> LBM_FLOAT_SLOT_SHIFT) as usize;
    (slot < LBM_FLOAT_SLOTS).then_some(slot)
}

fn encode_lbm_float_slot(slot: usize) -> LbmValue {
    let slot = u32::from(u8::try_from(slot).unwrap_or_default());
    LbmValue((slot << LBM_FLOAT_SLOT_SHIFT) | LBM_FLOAT_VALUE)
}

pub unsafe fn lbm_dec_as_u32(value: LbmValue) -> u32 {
    decode_lbm_integer(value).cast_unsigned()
}

pub unsafe fn lbm_dec_as_i32(value: LbmValue) -> i32 {
    decode_lbm_integer(value)
}

pub unsafe fn lbm_dec_as_float(value: LbmValue) -> f32 {
    if let Some(slot) = float_slot(value) {
        LBM_FLOAT_TABLE
            .get(slot)
            .map_or(0.0, |bits| f32::from_bits(bits.load(Ordering::Relaxed)))
    } else if value.0 & LBM_VALUE_TAG_MASK == LBM_INT_TAG {
        decode_lbm_integer(value) as f32
    } else {
        0.0
    }
}

pub unsafe fn lbm_dec_str(_value: LbmValue) -> *mut c_char {
    LBM_STRING.as_ptr().cast_mut()
}

pub unsafe fn lbm_enc_i(value: i32) -> LbmValue {
    LbmValue(value.wrapping_shl(LBM_VALUE_SHIFT).cast_unsigned() | LBM_INT_TAG)
}

pub unsafe fn lbm_enc_float(value: f32) -> LbmValue {
    let bits = value.to_bits();
    let populated_slots = LBM_FLOAT_NEXT.load(Ordering::Relaxed).min(LBM_FLOAT_SLOTS);
    for (slot, stored_bits) in LBM_FLOAT_TABLE.iter().enumerate().take(populated_slots) {
        if stored_bits.load(Ordering::Relaxed) == bits {
            return encode_lbm_float_slot(slot);
        }
    }

    let slot = LBM_FLOAT_NEXT.fetch_add(1, Ordering::Relaxed) % LBM_FLOAT_SLOTS;
    if let Some(stored_bits) = LBM_FLOAT_TABLE.get(slot) {
        stored_bits.store(bits, Ordering::Relaxed);
    }
    encode_lbm_float_slot(slot)
}

pub unsafe fn lbm_dec_char(value: LbmValue) -> u8 {
    u8::try_from(value.0 >> 4).unwrap_or(u8::MAX)
}

pub unsafe fn lbm_enc_char(value: u8) -> LbmValue {
    LbmValue(u32::from(value) << 4 | 0x04)
}

pub unsafe fn lbm_enc_u32(value: u32) -> LbmValue {
    LbmValue(value << 4 | 0x08)
}

pub unsafe fn lbm_cons(car: LbmValue, cdr: LbmValue) -> LbmValue {
    LBM_CONS_CAR.store(car.0, Ordering::Relaxed);
    LBM_CONS_CDR.store(cdr.0, Ordering::Relaxed);
    LbmValue(0x20)
}

pub unsafe fn lbm_car(_value: LbmValue) -> LbmValue {
    LbmValue(LBM_CONS_CAR.load(Ordering::Relaxed))
}

pub unsafe fn lbm_cdr(_value: LbmValue) -> LbmValue {
    LbmValue(LBM_CONS_CDR.load(Ordering::Relaxed))
}

pub unsafe fn lbm_list_destructive_reverse(value: LbmValue) -> LbmValue {
    value
}

pub unsafe fn lbm_enc_sym(symbol: u32) -> LbmValue {
    LBM_SYMBOL_ID.store(symbol, Ordering::Relaxed);
    LbmValue(0x40)
}

pub unsafe fn lbm_dec_sym(_value: LbmValue) -> u32 {
    LBM_SYMBOL_ID.load(Ordering::Relaxed)
}

pub unsafe fn lbm_get_symbol_by_name(name: *const c_char, symbol: *mut u32) -> c_int {
    if name.is_null() || symbol.is_null() {
        return 0;
    }
    // SAFETY: the caller guarantees `name` is a valid NUL-terminated C string.
    if unsafe { CStr::from_ptr(name) }.to_bytes() == b"missing" {
        return 0;
    }
    // SAFETY: `symbol` was checked non-null and the caller guarantees it is writable.
    unsafe { *symbol = 7 };
    1
}

pub unsafe fn lbm_send_message(_context: u32, _message: LbmValue) -> c_int {
    if LBM_MESSAGE_FAILURE.load(Ordering::Relaxed) {
        0
    } else {
        1
    }
}

pub unsafe fn lbm_get_current_cid() -> u32 {
    9
}

pub unsafe fn lbm_block_ctx_from_extension() {}

pub unsafe fn lbm_pause_eval_with_gc(_minimum_free: u32) {
    LBM_EVAL_PAUSED.store(true, Ordering::Relaxed);
}

pub unsafe fn lbm_continue_eval() {
    LBM_EVAL_PAUSED.store(false, Ordering::Relaxed);
}

pub unsafe fn lbm_eval_is_paused() -> bool {
    LBM_EVAL_PAUSED.load(Ordering::Relaxed)
}

pub unsafe fn lbm_set_error_reason(reason: *mut c_char) -> c_int {
    if reason.is_null() { 0 } else { 1 }
}

pub unsafe fn lbm_unblock_ctx_unboxed(_context: u32, _value: LbmValue) -> Option<bool> {
    Some(true)
}

pub unsafe fn lbm_start_flatten(value: *mut LbmFlatValue, buffer_size: usize) -> Option<bool> {
    // SAFETY: the caller guarantees `value` is null or points to a writable `LbmFlatValue`.
    let value = unsafe { value.as_mut()? };
    if buffer_size > FLAT_BUFFER.len() {
        return Some(false);
    }
    value.buf = core::ptr::addr_of!(FLAT_BUFFER).cast::<u8>().cast_mut();
    value.buf_size = u32::try_from(buffer_size).unwrap_or(u32::MAX);
    value.buf_pos = 0;
    Some(true)
}

pub unsafe fn lbm_finish_flatten(_value: *mut LbmFlatValue) -> Option<bool> {
    Some(true)
}

pub unsafe fn f_i64(value: *mut LbmFlatValue, _number: i64) -> Option<bool> {
    // SAFETY: the caller guarantees `value` is null or points to an exclusively borrowed `LbmFlatValue`.
    unsafe { value.as_mut() }.map(|value| {
        value.buf_pos = value.buf_pos.saturating_add(9);
        true
    })
}

pub unsafe fn f_cons(value: *mut LbmFlatValue) -> Option<bool> {
    // SAFETY: the caller guarantees `value` is null or points to an exclusively borrowed `LbmFlatValue`.
    unsafe { value.as_mut() }.map(|value| {
        value.buf_pos = value.buf_pos.saturating_add(1);
        true
    })
}

pub unsafe fn f_sym(value: *mut LbmFlatValue, _symbol: u32) -> Option<bool> {
    // SAFETY: the caller guarantees `value` is null or points to an exclusively borrowed `LbmFlatValue`.
    unsafe { value.as_mut() }.map(|value| {
        value.buf_pos = value.buf_pos.saturating_add(5);
        true
    })
}

pub unsafe fn f_b(value: *mut LbmFlatValue, _byte: u8) -> Option<bool> {
    // SAFETY: the caller guarantees `value` is null or points to an exclusively borrowed `LbmFlatValue`.
    unsafe { value.as_mut() }.map(|value| {
        value.buf_pos = value.buf_pos.saturating_add(2);
        true
    })
}

pub unsafe fn f_i32(value: *mut LbmFlatValue, _number: i32) -> Option<bool> {
    // SAFETY: the caller guarantees `value` is null or points to an exclusively borrowed `LbmFlatValue`.
    unsafe { value.as_mut() }.map(|value| {
        value.buf_pos = value.buf_pos.saturating_add(5);
        true
    })
}

pub unsafe fn f_i(value: *mut LbmFlatValue, _number: i32) -> Option<bool> {
    // SAFETY: the caller guarantees `value` is null or points to an exclusively borrowed `LbmFlatValue`.
    unsafe { value.as_mut() }.map(|value| {
        value.buf_pos = value.buf_pos.saturating_add(5);
        true
    })
}

pub unsafe fn f_u32(value: *mut LbmFlatValue, _number: u32) -> Option<bool> {
    // SAFETY: the caller guarantees `value` is null or points to an exclusively borrowed `LbmFlatValue`.
    unsafe { value.as_mut() }.map(|value| {
        value.buf_pos = value.buf_pos.saturating_add(5);
        true
    })
}

pub unsafe fn f_float(value: *mut LbmFlatValue, _number: f32) -> Option<bool> {
    // SAFETY: the caller guarantees `value` is null or points to an exclusively borrowed `LbmFlatValue`.
    unsafe { value.as_mut() }.map(|value| {
        value.buf_pos = value.buf_pos.saturating_add(5);
        true
    })
}

pub unsafe fn f_u64(value: *mut LbmFlatValue, _number: u64) -> Option<bool> {
    // SAFETY: the caller guarantees `value` is null or points to an exclusively borrowed `LbmFlatValue`.
    unsafe { value.as_mut() }.map(|value| {
        value.buf_pos = value.buf_pos.saturating_add(9);
        true
    })
}

pub unsafe fn f_lbm_array(value: *mut LbmFlatValue, count: u32, _data: *mut u8) -> Option<bool> {
    // SAFETY: the caller guarantees `value` is null or points to an exclusively borrowed `LbmFlatValue`.
    unsafe { value.as_mut() }.map(|value| {
        value.buf_pos = value.buf_pos.saturating_add(count);
        true
    })
}

pub unsafe fn lbm_unblock_ctx(_context: u32, _value: *mut LbmFlatValue) -> Option<bool> {
    Some(true)
}

pub(crate) fn fail_lisp_messages(fail: bool) {
    LBM_MESSAGE_FAILURE.store(fail, Ordering::Relaxed);
}
pub unsafe fn lbm_is_char(value: LbmValue) -> bool {
    value.0 & 0x0f == 0x04
}

pub unsafe fn lbm_is_symbol(value: LbmValue) -> bool {
    value.0 == 0x40
}

pub unsafe fn lbm_is_cons(value: LbmValue) -> bool {
    value.0 == 0x20
}

pub unsafe fn lbm_is_byte_array(value: LbmValue) -> bool {
    value.0 == LBM_BYTE_ARRAY
}

pub unsafe fn lbm_create_byte_array(value: *mut LbmValue, _len: u32) -> bool {
    // SAFETY: the fake firmware accepts either null or one writable value.
    let Some(value) = (unsafe { value.as_mut() }) else {
        return false;
    };
    *value = LbmValue(LBM_BYTE_ARRAY);
    true
}

pub unsafe fn system_time_ticks() -> Option<u32> {
    Some(CLOCK_TICKS.load(Ordering::Relaxed))
}

pub unsafe fn system_time() -> f32 {
    crate::SystemInstant::from_ticks(CLOCK_TICKS.load(Ordering::Relaxed))
        .since_wrap()
        .as_vesc_seconds()
        .as_seconds()
}

pub unsafe fn ts_to_age_s(timestamp: u32) -> f32 {
    crate::SystemInstant::from_ticks(CLOCK_TICKS.load(Ordering::Relaxed))
        .wrapping_duration_since(crate::SystemInstant::from_ticks(timestamp))
        .as_vesc_seconds()
        .as_seconds()
}

pub unsafe fn timer_time_now() -> u32 {
    TIMER_TICKS.load(Ordering::Relaxed)
}

pub unsafe fn timer_seconds_elapsed_since(timestamp: u32) -> f32 {
    crate::test_timer_seconds(TIMER_TICKS.load(Ordering::Relaxed).wrapping_sub(timestamp))
}

pub(crate) fn set_clock_ticks(ticks: u32) {
    CLOCK_TICKS.store(ticks, Ordering::Relaxed);
    CLOCK_REMAINDER_US.store(0, Ordering::Relaxed);
}

pub(crate) fn set_timer_ticks(ticks: u32) {
    TIMER_TICKS.store(ticks, Ordering::Relaxed);
}

pub(crate) fn advance_us(micros: u64) {
    #[allow(
        clippy::cast_possible_truncation,
        reason = "firmware counters intentionally wrap at 32 bits"
    )]
    let timer_delta = micros as u32;
    TIMER_TICKS.fetch_add(timer_delta, Ordering::Relaxed);
    let tick_us = u64::from(crate::TickDuration::RESOLUTION.subsec_micros());
    let fractional_us = micros % tick_us + u64::from(CLOCK_REMAINDER_US.load(Ordering::Relaxed));
    #[allow(
        clippy::cast_possible_truncation,
        reason = "the fractional remainder is always below 100 microseconds"
    )]
    let remainder = (fractional_us % tick_us) as u32;
    CLOCK_REMAINDER_US.store(remainder, Ordering::Relaxed);
    #[allow(
        clippy::cast_possible_truncation,
        reason = "firmware counters intentionally wrap at 32 bits"
    )]
    let clock_delta = (micros / tick_us + fractional_us / tick_us) as u32;
    CLOCK_TICKS.fetch_add(clock_delta, Ordering::Relaxed);
}

fn reset_registrations() {
    LBM_FLOAT_NEXT.store(0, Ordering::Relaxed);
    for slot in &LBM_FLOAT_TABLE {
        slot.store(0, Ordering::Relaxed);
    }
    REGISTERED_APP_DATA.store(0, Ordering::Relaxed);
    REGISTERED_IMU_READ.store(0, Ordering::Relaxed);
    REGISTERED_CUSTOM_GET.store(0, Ordering::Relaxed);
    REGISTERED_CUSTOM_SET.store(0, Ordering::Relaxed);
    REGISTERED_CUSTOM_XML.store(0, Ordering::Relaxed);
    REGISTERED_CUSTOM_LEN.store(0, Ordering::Relaxed);
    REGISTERED_TERMINAL.store(0, Ordering::Relaxed);
    clear_spawned_threads();
    clear_captured_app_data_reply();
    clear_registered_extensions();
}

fn with_spawned_types<R>(
    f: impl FnOnce(&mut [Option<(core::any::TypeId, bool)>; crate::thread::MAX_PACKAGE_THREADS]) -> R,
) -> R {
    while SPAWNED_TYPE_LOCK
        .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        spin_loop();
    }
    let _guard = SpawnedTypeGuard;
    // SAFETY: the spinlock grants exclusive access to the fixed array.
    f(unsafe { &mut *SPAWNED_TYPES.0.get() })
}

pub(crate) fn record_spawned_thread_type(id: core::any::TypeId) {
    with_spawned_types(|entries| {
        if let Some(slot) = entries.iter_mut().find(|slot| slot.is_none()) {
            *slot = Some((id, false));
        }
    });
}

pub(crate) fn claim_spawned_thread_type(id: core::any::TypeId) -> bool {
    with_spawned_types(|entries| {
        let Some((_, claimed)) = entries
            .iter_mut()
            .flatten()
            .find(|(entry_id, claimed)| *entry_id == id && !*claimed)
        else {
            return false;
        };
        *claimed = true;
        true
    })
}

pub(crate) fn clear_spawned_threads() {
    with_spawned_types(|entries| entries.fill(None));
}

pub(crate) fn register_custom_config_len(len: usize) {
    REGISTERED_CUSTOM_LEN.store(len, Ordering::Release);
}

pub(crate) fn registered_custom_config_len() -> usize {
    REGISTERED_CUSTOM_LEN.load(Ordering::Acquire)
}

pub(crate) fn has_registered_app_data() -> bool {
    REGISTERED_APP_DATA.load(Ordering::Acquire) != 0
}

pub(crate) fn has_registered_imu_read() -> bool {
    REGISTERED_IMU_READ.load(Ordering::Acquire) != 0
}

pub(crate) fn has_registered_custom_config() -> bool {
    REGISTERED_CUSTOM_GET.load(Ordering::Acquire) != 0
        || REGISTERED_CUSTOM_SET.load(Ordering::Acquire) != 0
        || REGISTERED_CUSTOM_XML.load(Ordering::Acquire) != 0
}

pub(crate) fn invoke_registered_app_data(data: *mut u8, len: u32) -> bool {
    let pointer = REGISTERED_APP_DATA.load(Ordering::Acquire);
    if pointer == 0 {
        return false;
    }
    // SAFETY: the pointer was stored from the registered C ABI callback.
    let callback: vescpkg_rs_sys::AppDataHandler = unsafe { core::mem::transmute(pointer) };
    // SAFETY: caller provides a valid packet buffer for the callback duration.
    unsafe { callback(data, len) };
    true
}

pub(crate) fn invoke_registered_imu_read(
    accel: *mut f32,
    gyro: *mut f32,
    mag: *mut f32,
    dt: f32,
) -> bool {
    let pointer = REGISTERED_IMU_READ.load(Ordering::Acquire);
    if pointer == 0 {
        return false;
    }
    // SAFETY: pointer came from the matching IMU callback registration.
    let callback: vescpkg_rs_sys::raw::ImuReadCallback = unsafe { core::mem::transmute(pointer) };
    // SAFETY: caller provides three writable three-float arrays.
    unsafe { callback(accel, gyro, mag, dt) };
    true
}

pub(crate) fn invoke_registered_custom_config_get(out: *mut u8, is_default: bool) -> Option<usize> {
    let pointer = REGISTERED_CUSTOM_GET.load(Ordering::Acquire);
    if pointer == 0 {
        return None;
    }
    // SAFETY: pointer came from the matching custom config registration.
    let callback: vescpkg_rs_sys::raw::CustomConfigGet = unsafe { core::mem::transmute(pointer) };
    // SAFETY: caller provides output storage of the configured callback size.
    let len = unsafe { callback(out, is_default) };
    usize::try_from(len).ok()
}

pub(crate) fn invoke_registered_custom_config_set(bytes: *mut u8) -> Option<bool> {
    let pointer = REGISTERED_CUSTOM_SET.load(Ordering::Acquire);
    if pointer == 0 {
        return None;
    }
    // SAFETY: pointer came from the matching custom config registration.
    let callback: vescpkg_rs_sys::raw::CustomConfigSet = unsafe { core::mem::transmute(pointer) };
    // SAFETY: caller provides a mutable configuration buffer of the registered size.
    Some(unsafe { callback(bytes) })
}

pub(crate) fn clear_captured_app_data_reply() {
    LAST_APP_DATA_REPLY_LEN.store(0, Ordering::Relaxed);
    HAS_APP_DATA_REPLY.store(false, Ordering::Release);
}

pub(crate) fn take_captured_app_data_reply()
-> Option<([u8; crate::MAX_APP_DATA_PAYLOAD_LEN], usize)> {
    if !HAS_APP_DATA_REPLY.swap(false, Ordering::AcqRel) {
        return None;
    }
    let len = LAST_APP_DATA_REPLY_LEN
        .load(Ordering::Acquire)
        .min(crate::MAX_APP_DATA_PAYLOAD_LEN);
    let mut bytes = [0; crate::MAX_APP_DATA_PAYLOAD_LEN];
    for (dst, src) in bytes.iter_mut().zip(&LAST_APP_DATA_REPLY).take(len) {
        *dst = src.load(Ordering::Relaxed);
    }
    Some((bytes, len))
}

pub(crate) fn set_analog_voltages(adc1: f32, adc2: f32) {
    ADC1_VOLTAGE.store(adc1.to_bits(), Ordering::Relaxed);
    ADC2_VOLTAGE.store(adc2.to_bits(), Ordering::Relaxed);
}

pub unsafe fn mutex_create() -> Option<*mut c_void> {
    if MUTEX_CREATE_FAILURE.load(Ordering::Relaxed) {
        return Some(core::ptr::null_mut());
    }
    Some(core::ptr::addr_of!(MUTEX_TOKEN).cast::<c_void>().cast_mut())
}

pub unsafe fn mutex_lock(_mutex: *mut c_void) {
    MUTEX_LOCK_COUNT.fetch_add(1, Ordering::Relaxed);
}

pub unsafe fn mutex_unlock(_mutex: *mut c_void) {
    MUTEX_UNLOCK_COUNT.fetch_add(1, Ordering::Relaxed);
}

pub unsafe fn sem_create() -> Option<*mut c_void> {
    if SEMAPHORE_CREATE_FAILURE.load(Ordering::Relaxed) {
        return Some(core::ptr::null_mut());
    }
    Some(
        core::ptr::addr_of!(SEMAPHORE_TOKEN)
            .cast::<c_void>()
            .cast_mut(),
    )
}

pub unsafe fn sem_wait(_semaphore: *mut c_void) {
    SEMAPHORE_WAIT_COUNT.fetch_add(1, Ordering::Relaxed);
}

pub unsafe fn sem_wait_to(_semaphore: *mut c_void, ticks: u32) -> bool {
    SEMAPHORE_TIMED_WAIT_TICKS.store(ticks, Ordering::Relaxed);
    !SEMAPHORE_TIMEOUT_FAILURE.load(Ordering::Relaxed)
}

pub unsafe fn sem_signal(_semaphore: *mut c_void) {
    SEMAPHORE_SIGNAL_COUNT.fetch_add(1, Ordering::Relaxed);
}

pub unsafe fn sem_reset(_semaphore: *mut c_void) {
    SEMAPHORE_RESET_COUNT.fetch_add(1, Ordering::Relaxed);
}

pub unsafe fn free(pointer: *mut c_void) {
    if core::ptr::eq(
        pointer.cast_const(),
        core::ptr::addr_of!(FLAT_BUFFER).cast::<c_void>(),
    ) {
        return;
    }
    if core::ptr::eq(
        pointer.cast_const(),
        core::ptr::addr_of!(SEMAPHORE_TOKEN).cast::<c_void>(),
    ) {
        SEMAPHORE_FREE_COUNT.fetch_add(1, Ordering::Relaxed);
    } else {
        MUTEX_FREE_COUNT.fetch_add(1, Ordering::Relaxed);
    }
}

pub unsafe fn can_transmit_sid(_id: u32, _data: *const u8, _len: u8) -> Option<()> {
    CAN_AVAILABLE.load(Ordering::Relaxed).then_some(())
}

pub unsafe fn can_transmit_eid(_id: u32, _data: *const u8, _len: u8) -> Option<()> {
    CAN_AVAILABLE.load(Ordering::Relaxed).then_some(())
}

pub unsafe fn can_set_sid_cb(
    _callback: Option<unsafe extern "C" fn(u32, *mut u8, u8) -> bool>,
) -> Option<()> {
    Some(())
}

pub unsafe fn can_set_eid_cb(
    _callback: Option<unsafe extern "C" fn(u32, *mut u8, u8) -> bool>,
) -> Option<()> {
    Some(())
}

pub unsafe fn can_set_duty(_controller: u8, _duty: f32) -> Option<()> {
    Some(())
}

pub unsafe fn can_set_current(_controller: u8, _current: f32) -> Option<()> {
    Some(())
}

pub unsafe fn can_set_current_brake(_controller: u8, _current: f32) -> Option<()> {
    Some(())
}

pub unsafe fn can_set_current_brake_rel(_controller: u8, _current: f32) -> Option<()> {
    Some(())
}

pub unsafe fn can_set_current_off_delay(
    _controller: u8,
    _current: f32,
    _delay_seconds: f32,
) -> Option<()> {
    Some(())
}

pub unsafe fn can_set_current_rel(_controller: u8, _current: f32) -> Option<()> {
    Some(())
}

pub unsafe fn can_set_current_rel_off_delay(
    _controller: u8,
    _current: f32,
    _delay_seconds: f32,
) -> Option<()> {
    Some(())
}

pub unsafe fn can_set_rpm(_controller: u8, _rpm: f32) -> Option<()> {
    Some(())
}

pub unsafe fn can_set_pos(_controller: u8, _position: f32) -> Option<()> {
    Some(())
}

pub unsafe fn can_ping(_controller: u8) -> Option<(bool, HardwareType)> {
    CAN_AVAILABLE
        .load(Ordering::Relaxed)
        .then_some((true, HardwareType(0)))
}

pub unsafe fn can_get_status_msg_id(_id: i32) -> Option<CanStatusMsg> {
    Some(CanStatusMsg {
        duty: f32::from_bits(CAN_STATUS_DUTY_BITS.load(Ordering::Relaxed)),
        ..CAN_STATUS
    })
}

pub unsafe fn can_get_status_msg_2_id(_id: i32) -> Option<CanStatusMsg2> {
    Some(CAN_STATUS_2)
}

pub unsafe fn can_get_status_msg_3_id(_id: i32) -> Option<CanStatusMsg3> {
    Some(CAN_STATUS_3)
}

pub unsafe fn can_get_status_msg_4_id(_id: i32) -> Option<CanStatusMsg4> {
    Some(CAN_STATUS_4)
}

pub unsafe fn can_get_status_msg_5_id(_id: i32) -> Option<CanStatusMsg5> {
    Some(CAN_STATUS_5)
}

pub unsafe fn can_get_status_msg_6_id(_id: i32) -> Option<CanStatusMsg6> {
    Some(CanStatusMsg6 {
        ppm: f32::from_bits(CAN_STATUS_PPM_BITS.load(Ordering::Relaxed)),
        ..CAN_STATUS_6
    })
}

pub(crate) fn set_can_status_duty(duty: f32) {
    CAN_STATUS_DUTY_BITS.store(duty.to_bits(), Ordering::Relaxed);
}

pub(crate) fn set_can_status_ppm(ppm: f32) {
    CAN_STATUS_PPM_BITS.store(ppm.to_bits(), Ordering::Relaxed);
}

pub(crate) fn mutex_lock_count() -> usize {
    MUTEX_LOCK_COUNT.load(Ordering::Relaxed)
}

pub(crate) fn mutex_unlock_count() -> usize {
    MUTEX_UNLOCK_COUNT.load(Ordering::Relaxed)
}

pub(crate) fn mutex_free_count() -> usize {
    MUTEX_FREE_COUNT.load(Ordering::Relaxed)
}

pub(crate) fn semaphore_wait_count() -> usize {
    SEMAPHORE_WAIT_COUNT.load(Ordering::Relaxed)
}

pub(crate) fn semaphore_timed_wait_ticks() -> Option<u32> {
    match SEMAPHORE_TIMED_WAIT_TICKS.load(Ordering::Relaxed) {
        u32::MAX => None,
        ticks => Some(ticks),
    }
}

pub(crate) fn semaphore_signal_count() -> usize {
    SEMAPHORE_SIGNAL_COUNT.load(Ordering::Relaxed)
}

pub(crate) fn semaphore_reset_count() -> usize {
    SEMAPHORE_RESET_COUNT.load(Ordering::Relaxed)
}

pub(crate) fn semaphore_free_count() -> usize {
    SEMAPHORE_FREE_COUNT.load(Ordering::Relaxed)
}

pub(crate) fn fail_mutex_creation(fail: bool) {
    MUTEX_CREATE_FAILURE.store(fail, Ordering::Relaxed);
}

pub(crate) fn fail_semaphore_creation(fail: bool) {
    SEMAPHORE_CREATE_FAILURE.store(fail, Ordering::Relaxed);
}

pub(crate) fn fail_semaphore_timeout(fail: bool) {
    SEMAPHORE_TIMEOUT_FAILURE.store(fail, Ordering::Relaxed);
}

fn load(value: &AtomicU32) -> f32 {
    f32::from_bits(value.load(Ordering::Relaxed))
}

fn store(value: &AtomicU32, raw: f32) {
    value.store(raw.to_bits(), Ordering::Relaxed);
}

pub(crate) fn set_runtime_motor(
    electrical_speed: ElectricalSpeed,
    vehicle_speed: VehicleSpeed,
    motor_current: TotalMotorCurrent,
    input_current: InputCurrent,
    duty_cycle: DutyCycle,
) {
    store(
        &ELECTRICAL_SPEED,
        electrical_speed.rpm().as_revolutions_per_minute(),
    );
    store(&VEHICLE_SPEED, vehicle_speed.speed().as_meters_per_second());
    store(&MOTOR_CURRENT, motor_current.current().as_amps());
    store(&INPUT_CURRENT, input_current.current().as_amps());
    store(&DUTY_CYCLE, duty_cycle.ratio().as_ratio());
}

pub(crate) fn set_motor_current_limits(max: MotorCurrentLimit, min: MotorCurrentLimit) {
    store(&MOTOR_CURRENT_MAX, max.current().as_amps());
    store(&MOTOR_CURRENT_MIN, -min.current().as_amps());
}

pub(crate) fn set_input_current_limits(max: InputCurrentLimit, min: InputCurrentLimit) {
    store(&INPUT_CURRENT_MAX, max.current().as_amps());
    store(&INPUT_CURRENT_MIN, -min.current().as_amps());
}

pub(crate) fn set_duty_cycle_limit(limit: crate::DutyCycleLimit) {
    store(&DUTY_CYCLE_LIMIT, limit.ratio().as_ratio());
}

pub(crate) fn set_isr_active_motor(motor: Option<crate::ActiveMotor>) {
    ISR_ACTIVE_MOTOR.store(
        motor.map_or(0, crate::ActiveMotor::index),
        Ordering::Relaxed,
    );
}

pub(crate) fn set_temperature_limit_starts(
    mosfet: crate::TemperatureLimitStart,
    motor: crate::TemperatureLimitStart,
) {
    store(
        &MOSFET_TEMPERATURE_LIMIT_START,
        mosfet.temperature().as_degrees_celsius(),
    );
    store(
        &MOTOR_TEMPERATURE_LIMIT_START,
        motor.temperature().as_degrees_celsius(),
    );
}

pub(crate) fn set_battery_cell_count(count: crate::BatteryCellCount) {
    BATTERY_CELL_COUNT.store(i32::from(count.as_u16()), Ordering::Relaxed);
}

pub(crate) fn set_raw_battery_cell_count(value: i32) {
    BATTERY_CELL_COUNT.store(value, Ordering::Relaxed);
}

pub(crate) fn set_directional_motor_current(current: DirectionalMotorCurrent) {
    store(&DIRECTIONAL_MOTOR_CURRENT, current.current().as_amps());
}

pub(crate) fn set_battery_current_unfiltered(current: InputCurrent) {
    store(&INPUT_CURRENT_UNFILTERED, current.current().as_amps());
}

pub(crate) fn set_distance_abs(distance: TripDistance) {
    store(&DISTANCE_ABS, distance.distance().as_meters());
}

pub(crate) fn set_signed_distance(distance: crate::SignedTripDistance) {
    store(&SIGNED_DISTANCE, distance.distance().as_meters());
}

pub(crate) fn set_temperatures(mosfet: MosfetTemperature, motor: MotorTemperature) {
    store(
        &MOSFET_TEMPERATURE,
        mosfet.temperature().as_degrees_celsius(),
    );
    store(&MOTOR_TEMPERATURE, motor.temperature().as_degrees_celsius());
}

pub(crate) fn set_ride_totals(
    odometer: OdometerMeters,
    amp_hours_discharged: AmpHoursDischarged,
    amp_hours_charged: AmpHoursCharged,
    watt_hours_discharged: WattHoursDischarged,
    watt_hours_charged: WattHoursCharged,
    battery_level: BatteryLevel,
) {
    ODOMETER.store(odometer.as_meters(), Ordering::Relaxed);
    store(
        &AMP_HOURS_DISCHARGED,
        amp_hours_discharged.charge().as_amp_hours(),
    );
    store(
        &AMP_HOURS_CHARGED,
        amp_hours_charged.charge().as_amp_hours(),
    );
    store(
        &WATT_HOURS_DISCHARGED,
        watt_hours_discharged.energy().as_watt_hours(),
    );
    store(
        &WATT_HOURS_CHARGED,
        watt_hours_charged.energy().as_watt_hours(),
    );
    store(&BATTERY_LEVEL, battery_level.as_fraction());
}

pub(crate) fn set_battery_level_remaining(remaining: WattHoursRemaining) {
    store(
        &BATTERY_WATT_HOURS_REMAINING,
        remaining.energy().as_watt_hours(),
    );
}

pub(crate) fn set_firmware_fault(fault: FirmwareFault) {
    let raw = match fault {
        FirmwareFault::None => 0,
        FirmwareFault::Active(fault) => u32::from(fault.wire_code().wire_code()),
        FirmwareFault::Unknown => u32::MAX,
    };
    FIRMWARE_FAULT.store(raw, Ordering::Relaxed);
}

pub(crate) fn set_input_voltage(voltage: InputVoltage) {
    store(&INPUT_VOLTAGE, voltage.voltage().as_volts());
}

pub(crate) fn set_ppm_input(input: crate::PpmInput, age: crate::VescSeconds) {
    store(&PPM_INPUT, input.ratio().as_ratio());
    store(&PPM_AGE, age.as_seconds());
}

pub(crate) fn set_remote_input(input: crate::JoystickY, age: crate::VescSeconds) {
    store(&REMOTE_INPUT_Y, input.ratio().as_ratio());
    store(&REMOTE_AGE, age.as_seconds());
}

pub(crate) fn set_foc_id_current(current: Option<DCurrent>) {
    HAS_FOC_ID_CURRENT.store(current.is_some(), Ordering::Relaxed);
    if let Some(value) = current {
        store(&FOC_ID_CURRENT, value.current().as_amps());
    }
}

pub(crate) fn set_foc_audio_available(available: bool) {
    FOC_AUDIO_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_foc_audio_stop_available(available: bool) {
    FOC_AUDIO_STOP_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_foc_open_loop_available(available: bool) {
    FOC_OPEN_LOOP_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_foc_fw_override_available(available: bool) {
    FOC_FW_OVERRIDE_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_bulk_eeprom_available(available: bool) {
    BULK_EEPROM_AVAILABLE.store(available, Ordering::Relaxed);
}

#[cfg(feature = "provisional-bulk-eeprom")]
pub(crate) fn bulk_eeprom_slot_present() -> bool {
    BULK_EEPROM_AVAILABLE.load(Ordering::Relaxed)
}

pub(crate) fn set_fw_version(major: u8, minor: u8) {
    FW_VERSION_MAJOR.store(major, Ordering::Relaxed);
    FW_VERSION_MINOR.store(minor, Ordering::Relaxed);
    crate::eeprom::reset_provisional_bulk_eeprom_cache();
}

pub(crate) fn set_terminal_reply(reply: &[u8]) {
    let len = reply.len().min(MAX_TERMINAL_REPLY_LEN);
    for (dst, &byte) in TERMINAL_REPLY_BYTES.iter().zip(reply).take(len) {
        dst.store(byte, Ordering::Relaxed);
    }
    TERMINAL_REPLY_LEN.store(len, Ordering::Release);
}

pub(crate) fn bulk_eeprom_call_count() -> usize {
    BULK_EEPROM_CALL_COUNT.load(Ordering::Relaxed)
}

pub(crate) fn set_uart_available(available: bool) {
    UART_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_packet_available(available: bool) {
    PACKET_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_commands_available(available: bool) {
    COMMANDS_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_terminal_available(available: bool) {
    TERMINAL_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_encoder_available(available: bool) {
    ENCODER_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_plot_available(available: bool) {
    PLOT_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_gnss_available(available: bool) {
    GNSS_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_pwm_available(available: bool) {
    PWM_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_can_available(available: bool) {
    CAN_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_backup_available(available: bool) {
    BACKUP_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_nvm_available(available: bool) {
    NVM_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_presence(presence: vescpkg_rs_sys::VescIfPresence) {
    for (slot, word) in PRESENCE_OVERRIDE_BITS.iter().zip(presence.into_bits()) {
        slot.store(word, Ordering::Relaxed);
    }
    PRESENCE_OVERRIDE_SET.store(true, Ordering::Release);
}

const CAN_PRESENCE_SLOTS: [vescpkg_rs_sys::VescIfSlot; 27] = [
    vescpkg_rs_sys::VescIfAbi::CAN_TRANSMIT_SID,
    vescpkg_rs_sys::VescIfAbi::CAN_TRANSMIT_EID,
    vescpkg_rs_sys::VescIfAbi::CAN_SEND_BUFFER,
    vescpkg_rs_sys::VescIfAbi::CAN_SET_SID_CB,
    vescpkg_rs_sys::VescIfAbi::CAN_SET_EID_CB,
    vescpkg_rs_sys::VescIfAbi::CAN_PING,
    vescpkg_rs_sys::VescIfAbi::CAN_SET_DUTY,
    vescpkg_rs_sys::VescIfAbi::CAN_SET_CURRENT,
    vescpkg_rs_sys::VescIfAbi::CAN_SET_CURRENT_OFF_DELAY,
    vescpkg_rs_sys::VescIfAbi::CAN_SET_CURRENT_BRAKE,
    vescpkg_rs_sys::VescIfAbi::CAN_SET_RPM,
    vescpkg_rs_sys::VescIfAbi::CAN_SET_POS,
    vescpkg_rs_sys::VescIfAbi::CAN_SET_CURRENT_REL,
    vescpkg_rs_sys::VescIfAbi::CAN_SET_CURRENT_REL_OFF_DELAY,
    vescpkg_rs_sys::VescIfAbi::CAN_SET_CURRENT_BRAKE_REL,
    vescpkg_rs_sys::VescIfAbi::CAN_GET_STATUS_MSG_INDEX,
    vescpkg_rs_sys::VescIfAbi::CAN_GET_STATUS_MSG_ID,
    vescpkg_rs_sys::VescIfAbi::CAN_GET_STATUS_MSG_2_INDEX,
    vescpkg_rs_sys::VescIfAbi::CAN_GET_STATUS_MSG_2_ID,
    vescpkg_rs_sys::VescIfAbi::CAN_GET_STATUS_MSG_3_INDEX,
    vescpkg_rs_sys::VescIfAbi::CAN_GET_STATUS_MSG_3_ID,
    vescpkg_rs_sys::VescIfAbi::CAN_GET_STATUS_MSG_4_INDEX,
    vescpkg_rs_sys::VescIfAbi::CAN_GET_STATUS_MSG_4_ID,
    vescpkg_rs_sys::VescIfAbi::CAN_GET_STATUS_MSG_5_INDEX,
    vescpkg_rs_sys::VescIfAbi::CAN_GET_STATUS_MSG_5_ID,
    vescpkg_rs_sys::VescIfAbi::CAN_GET_STATUS_MSG_6_INDEX,
    vescpkg_rs_sys::VescIfAbi::CAN_GET_STATUS_MSG_6_ID,
];
const NVM_PRESENCE_SLOTS: [vescpkg_rs_sys::VescIfSlot; 3] = [
    vescpkg_rs_sys::VescIfAbi::READ_NVM,
    vescpkg_rs_sys::VescIfAbi::WRITE_NVM,
    vescpkg_rs_sys::VescIfAbi::WIPE_NVM,
];
const AUDIO_PRESENCE_SLOTS: [vescpkg_rs_sys::VescIfSlot; 5] = [
    vescpkg_rs_sys::VescIfAbi::FOC_BEEP,
    vescpkg_rs_sys::VescIfAbi::FOC_PLAY_TONE,
    vescpkg_rs_sys::VescIfAbi::FOC_PLAY_AUDIO_SAMPLES,
    vescpkg_rs_sys::VescIfAbi::FOC_SET_AUDIO_SAMPLE_TABLE,
    vescpkg_rs_sys::VescIfAbi::FOC_GET_AUDIO_SAMPLE_TABLE,
];
const OPEN_LOOP_PRESENCE_SLOTS: [vescpkg_rs_sys::VescIfSlot; 4] = [
    vescpkg_rs_sys::VescIfAbi::FOC_SET_OPENLOOP_CURRENT,
    vescpkg_rs_sys::VescIfAbi::FOC_SET_OPENLOOP_PHASE,
    vescpkg_rs_sys::VescIfAbi::FOC_SET_OPENLOOP_DUTY,
    vescpkg_rs_sys::VescIfAbi::FOC_SET_OPENLOOP_DUTY_PHASE,
];
const UART_PRESENCE_SLOTS: [vescpkg_rs_sys::VescIfSlot; 3] = [
    vescpkg_rs_sys::VescIfAbi::UART_START,
    vescpkg_rs_sys::VescIfAbi::UART_READ,
    vescpkg_rs_sys::VescIfAbi::UART_WRITE,
];
const COMMAND_PRESENCE_SLOTS: [vescpkg_rs_sys::VescIfSlot; 2] = [
    vescpkg_rs_sys::VescIfAbi::COMMANDS_PROCESS_PACKET,
    vescpkg_rs_sys::VescIfAbi::COMMANDS_UNREGISTER_REPLY_FUNC,
];

pub(crate) fn presence() -> vescpkg_rs_sys::VescIfPresence {
    use vescpkg_rs_sys::{VescIfAbi, VescIfPresence, VescIfSlot};

    if PRESENCE_OVERRIDE_SET.load(Ordering::Acquire) {
        let mut bits = [0_u64; VescIfPresence::WORD_COUNT];
        for (dst, src) in bits.iter_mut().zip(&PRESENCE_OVERRIDE_BITS) {
            *dst = src.load(Ordering::Relaxed);
        }
        return VescIfPresence::from_bits(bits);
    }

    let mut words = [1_u32; VescIfAbi::FIELD_COUNT];
    let gated_slots: [(bool, &[VescIfSlot]); 18] = [
        (CAN_AVAILABLE.load(Ordering::Relaxed), &CAN_PRESENCE_SLOTS),
        (
            NVM_SUPPORTED.load(Ordering::Relaxed) && NVM_AVAILABLE.load(Ordering::Relaxed),
            &NVM_PRESENCE_SLOTS,
        ),
        (
            FOC_AUDIO_AVAILABLE.load(Ordering::Relaxed),
            &AUDIO_PRESENCE_SLOTS,
        ),
        (
            FOC_AUDIO_STOP_AVAILABLE.load(Ordering::Relaxed),
            &[VescIfAbi::FOC_STOP_AUDIO],
        ),
        (
            FOC_OPEN_LOOP_AVAILABLE.load(Ordering::Relaxed),
            &OPEN_LOOP_PRESENCE_SLOTS,
        ),
        (
            FOC_FW_OVERRIDE_AVAILABLE.load(Ordering::Relaxed),
            &[VescIfAbi::FOC_SET_FW_OVERRIDE],
        ),
        (
            BULK_EEPROM_AVAILABLE.load(Ordering::Relaxed),
            &[VescIfAbi::STORE_EEPROM_VARS],
        ),
        (UART_AVAILABLE.load(Ordering::Relaxed), &UART_PRESENCE_SLOTS),
        (
            REMOTE_SUPPORTED.load(Ordering::Relaxed),
            &[VescIfAbi::GET_REMOTE_STATE],
        ),
        (
            PPM_SUPPORTED.load(Ordering::Relaxed) && PPM_AVAILABLE.load(Ordering::Relaxed),
            &[VescIfAbi::GET_PPM],
        ),
        (
            PPM_SUPPORTED.load(Ordering::Relaxed) && PPM_AGE_AVAILABLE.load(Ordering::Relaxed),
            &[VescIfAbi::GET_PPM_AGE],
        ),
        (
            OUTPUT_DISABLED_AVAILABLE.load(Ordering::Relaxed),
            &[VescIfAbi::APP_IS_OUTPUT_DISABLED],
        ),
        (
            BACKUP_AVAILABLE.load(Ordering::Relaxed),
            &[VescIfAbi::STORE_BACKUP_DATA],
        ),
        (
            SHUTDOWN_DISABLE_SUPPORTED.load(Ordering::Relaxed),
            &[VescIfAbi::SHUTDOWN_DISABLE],
        ),
        (
            COMMANDS_AVAILABLE.load(Ordering::Relaxed),
            &COMMAND_PRESENCE_SLOTS,
        ),
        (
            ENCODER_AVAILABLE.load(Ordering::Relaxed),
            &[VescIfAbi::ENCODER_SET_CUSTOM_CALLBACKS],
        ),
        (
            PWM_AVAILABLE.load(Ordering::Relaxed),
            &[VescIfAbi::MC_SET_PWM_CALLBACK],
        ),
        (
            GNSS_AVAILABLE.load(Ordering::Relaxed),
            &[VescIfAbi::MC_GNSS],
        ),
    ];
    for (available, slots) in gated_slots {
        if !available {
            for slot in slots {
                if let Some(entry) = words.get_mut(slot.slot_index()) {
                    *entry = 0;
                }
            }
        }
    }
    VescIfPresence::from_words(&words)
}

pub(crate) fn set_imu_startup_done(done: bool) {
    IMU_STARTUP_DONE.store(done, Ordering::Relaxed);
}

pub(crate) fn set_imu_calibration_valid(valid: bool) {
    IMU_CALIBRATION_VALID.store(valid, Ordering::Relaxed);
}

pub(crate) fn set_imu_attitude(roll: Angle, pitch: Angle, yaw: Angle) {
    store(&IMU_ROLL, roll.as_radians());
    store(&IMU_PITCH, pitch.as_radians());
    store(&IMU_YAW, yaw.as_radians());
}

pub(crate) fn set_imu_angular_rate(rate: ImuAngularRate) {
    [rate.roll(), rate.pitch(), rate.yaw()]
        .into_iter()
        .zip(&IMU_GYRO)
        .for_each(|(axis, slot)| store(slot, axis.as_degrees_per_second()));
}

pub(crate) fn set_imu_acceleration(accel: crate::ImuAcceleration) {
    let values = accel.map_axes(|x, y, z| {
        [
            x.acceleration().as_g(),
            y.acceleration().as_g(),
            z.acceleration().as_g(),
        ]
    });
    values
        .into_iter()
        .zip(&IMU_ACCEL)
        .for_each(|(axis, slot)| store(slot, axis));
}

pub(crate) fn set_imu_orientation(orientation: ImuOrientation) {
    let quaternion = orientation.quaternion();
    [
        quaternion.w().as_f32(),
        quaternion.x().as_f32(),
        quaternion.y().as_f32(),
        quaternion.z().as_f32(),
    ]
    .into_iter()
    .zip(&IMU_QUATERNION)
    .for_each(|(component, slot)| store(slot, component));
}

pub(crate) fn fail_second_thread_spawn() {
    THREAD_SPAWN_RESULTS[1].store(0, Ordering::Relaxed);
}

pub(crate) fn terminate_threads_after_checks(checks: usize) {
    THREAD_TERMINATE_AFTER.store(checks, Ordering::Relaxed);
}

pub(crate) fn thread_spawn_count() -> usize {
    THREAD_SPAWN_COUNT.load(Ordering::Relaxed)
}
pub(crate) fn thread_spawn_stacks() -> [usize; 2] {
    THREAD_SPAWN_STACKS
        .each_ref()
        .map(|slot| slot.load(Ordering::Relaxed))
}
pub(crate) fn thread_termination_count() -> usize {
    THREAD_TERMINATE_COUNT.load(Ordering::Relaxed)
}
pub(crate) fn thread_terminated() -> [usize; 2] {
    THREAD_TERMINATED
        .each_ref()
        .map(|slot| slot.load(Ordering::Relaxed))
}
pub(crate) fn thread_termination_check_count() -> usize {
    THREAD_TERMINATE_CHECKS.load(Ordering::Relaxed)
}
pub(crate) fn thread_sleep_count() -> usize {
    THREAD_SLEEP_COUNT.load(Ordering::Relaxed)
}
pub(crate) fn thread_sleep_micros() -> [u32; 2] {
    THREAD_SLEEP_MICROS
        .each_ref()
        .map(|slot| slot.load(Ordering::Relaxed))
}
pub(crate) fn thread_priority_count() -> usize {
    THREAD_PRIORITY_COUNT.load(Ordering::Relaxed)
}
pub(crate) fn thread_priorities() -> [i32; 2] {
    THREAD_PRIORITIES
        .each_ref()
        .map(|slot| slot.load(Ordering::Relaxed))
}

pub(crate) fn motor_output() -> MotorOutputState {
    MotorOutputState {
        reset_timeout_count: RESET_TIMEOUT_COUNT.load(Ordering::Relaxed),
        current_off_delay_count: CURRENT_OFF_DELAY_COUNT.load(Ordering::Relaxed),
        current_count: CURRENT_COUNT.load(Ordering::Relaxed),
        duty_count: DUTY_COUNT.load(Ordering::Relaxed),
        brake_current_count: BRAKE_CURRENT_COUNT.load(Ordering::Relaxed),
        foc_tone_count: FOC_TONE_COUNT.load(Ordering::Relaxed),
        current_off_delay: f32::from_bits(CURRENT_OFF_DELAY.load(Ordering::Relaxed)),
        current: f32::from_bits(CURRENT.load(Ordering::Relaxed)),
        duty: f32::from_bits(DUTY.load(Ordering::Relaxed)),
        brake_current: f32::from_bits(BRAKE_CURRENT.load(Ordering::Relaxed)),
        foc_tone_channel: FOC_TONE_CHANNEL.load(Ordering::Relaxed),
        foc_tone_frequency: f32::from_bits(FOC_TONE_FREQUENCY.load(Ordering::Relaxed)),
        foc_tone_voltage: f32::from_bits(FOC_TONE_VOLTAGE.load(Ordering::Relaxed)),
    }
}

pub(crate) fn pid_position_offset() -> f32 {
    f32::from_bits(PID_POSITION_OFFSET.load(Ordering::Relaxed))
}

pub(crate) fn pid_position_offset_stored() -> bool {
    PID_POSITION_OFFSET_STORED.load(Ordering::Relaxed)
}

pub unsafe fn timeout_reset() {
    RESET_TIMEOUT_COUNT.fetch_add(1, Ordering::Relaxed);
    TIMEOUT_OCCURRED.store(false, Ordering::Relaxed);
}

pub unsafe fn timeout_has_timeout() -> bool {
    TIMEOUT_OCCURRED.load(Ordering::Relaxed)
}

pub unsafe fn timeout_secs_since_update() -> f32 {
    1.5
}

pub unsafe fn shutdown_disable(disable: bool) -> Option<()> {
    if !SHUTDOWN_DISABLE_SUPPORTED.load(Ordering::Relaxed) {
        return None;
    }
    SHUTDOWN_DISABLED.store(disable, Ordering::Relaxed);
    Some(())
}

pub(crate) fn set_shutdown_disable_supported(supported: bool) {
    SHUTDOWN_DISABLE_SUPPORTED.store(supported, Ordering::Relaxed);
}

pub(crate) fn shutdown_disabled() -> bool {
    SHUTDOWN_DISABLED.load(Ordering::Relaxed)
}

pub(crate) fn set_settings_write_ok(ok: bool) {
    CONFIG_WRITE_OK.store(ok, Ordering::Relaxed);
}

pub(crate) fn set_float_setting_write_results(results: &[bool]) {
    assert!(results.len() <= CONFIG_FLOAT_WRITE_RESULT_CAPACITY);
    for (slot, result) in CONFIG_FLOAT_WRITE_RESULTS.iter().zip(results) {
        slot.store(*result, Ordering::Relaxed);
    }
    CONFIG_FLOAT_WRITE_RESULT_INDEX.store(0, Ordering::Relaxed);
    CONFIG_FLOAT_WRITE_RESULT_COUNT.store(results.len(), Ordering::Relaxed);
}

pub(crate) fn clear_settings_write_observations() {
    CONFIG_FLOAT_WRITE_COUNT.store(0, Ordering::Relaxed);
    CONFIG_STORE_COUNT.store(0, Ordering::Relaxed);
}

pub(crate) fn float_setting_write_count() -> usize {
    CONFIG_FLOAT_WRITE_COUNT.load(Ordering::Relaxed)
}

pub(crate) fn settings_store_count() -> usize {
    CONFIG_STORE_COUNT.load(Ordering::Relaxed)
}

pub(crate) fn set_settings_store_ok(ok: bool) {
    CONFIG_STORE_OK.store(ok, Ordering::Relaxed);
}

pub unsafe fn mc_set_current_off_delay(seconds: f32) {
    CURRENT_OFF_DELAY_COUNT.fetch_add(1, Ordering::Relaxed);
    CURRENT_OFF_DELAY.store(seconds.to_bits(), Ordering::Relaxed);
}

pub unsafe fn mc_select_motor_thread(motor: i32) {
    SELECTED_MOTOR.store(motor, Ordering::Relaxed);
}

pub unsafe fn mc_set_current(amps: f32) {
    CURRENT_COUNT.fetch_add(1, Ordering::Relaxed);
    CURRENT.store(amps.to_bits(), Ordering::Relaxed);
}

pub unsafe fn mc_set_current_rel(_ratio: f32) {}

pub unsafe fn mc_set_brake_current_rel(_ratio: f32) {}

pub unsafe fn mc_set_pid_speed(_rpm: f32) {}

pub unsafe fn mc_set_pid_pos(_position: f32) {}

pub unsafe fn mc_set_duty(duty: f32) {
    DUTY_COUNT.fetch_add(1, Ordering::Relaxed);
    DUTY.store(duty.to_bits(), Ordering::Relaxed);
}

pub unsafe fn mc_set_duty_noramp(_duty: f32) {}

pub unsafe fn mc_set_brake_current(amps: f32) {
    BRAKE_CURRENT_COUNT.fetch_add(1, Ordering::Relaxed);
    BRAKE_CURRENT.store(amps.to_bits(), Ordering::Relaxed);
}

pub unsafe fn mc_set_handbrake(_amps: f32) {}

pub unsafe fn mc_set_handbrake_rel(_ratio: f32) {}

pub unsafe fn mc_get_tachometer_value(reset: bool) -> i32 {
    let value = TACHOMETER_VALUE.load(Ordering::Relaxed);
    if reset {
        TACHOMETER_VALUE.store(0, Ordering::Relaxed);
    }
    value
}

pub unsafe fn mc_set_tachometer_value(steps: i32) -> i32 {
    TACHOMETER_VALUE.swap(steps, Ordering::Relaxed)
}

pub unsafe fn mc_get_tot_current() -> f32 {
    12.0
}

pub unsafe fn mc_get_tot_current_directional() -> f32 {
    -12.5
}

pub unsafe fn mc_get_tot_current_in() -> f32 {
    load(&INPUT_CURRENT_UNFILTERED)
}

pub unsafe fn mc_stat_power_avg() -> f32 {
    120.0
}

pub unsafe fn mc_stat_power_max() -> f32 {
    240.0
}

pub unsafe fn mc_stat_speed_avg() -> f32 {
    4.0
}

pub unsafe fn mc_stat_speed_max() -> f32 {
    8.0
}

pub unsafe fn mc_stat_current_avg() -> f32 {
    6.0
}

pub unsafe fn mc_stat_current_max() -> f32 {
    18.0
}

pub unsafe fn mc_stat_temp_mosfet_avg() -> f32 {
    45.0
}

pub unsafe fn mc_stat_temp_mosfet_max() -> f32 {
    60.0
}

pub unsafe fn mc_stat_temp_motor_avg() -> f32 {
    40.0
}

pub unsafe fn mc_stat_temp_motor_max() -> f32 {
    55.0
}

pub unsafe fn mc_stat_count_time() -> f32 {
    90.0
}

pub unsafe fn mc_stat_reset() {}

pub unsafe fn mc_get_tachometer_abs_value(reset: bool) -> i32 {
    let value = TACHOMETER_ABS_VALUE.load(Ordering::Relaxed);
    if reset {
        TACHOMETER_ABS_VALUE.store(0, Ordering::Relaxed);
    }
    value
}

pub unsafe fn mc_get_sampling_frequency_now() -> f32 {
    20_000.0
}

pub unsafe fn mc_release_motor() {
    RELEASE_COUNT.fetch_add(1, Ordering::Relaxed);
}

pub(crate) fn motor_release_count() -> usize {
    RELEASE_COUNT.load(Ordering::Relaxed)
}

pub unsafe fn mc_wait_for_motor_release(_timeout: f32) -> bool {
    true
}

pub unsafe fn mc_get_rpm() -> f32 {
    load(&ELECTRICAL_SPEED)
}

pub(crate) fn delay_next_speed_read(micros: u32) {
    NEXT_SPEED_DELAY_US.store(micros, Ordering::Relaxed);
}

pub unsafe fn mc_get_speed() -> f32 {
    let delay = NEXT_SPEED_DELAY_US.swap(0, Ordering::Relaxed);
    if delay != 0 {
        advance_us(u64::from(delay));
    }
    load(&VEHICLE_SPEED)
}

pub unsafe fn mc_get_tot_current_filtered() -> f32 {
    load(&MOTOR_CURRENT)
}

pub unsafe fn mc_get_tot_current_directional_filtered() -> f32 {
    load(&DIRECTIONAL_MOTOR_CURRENT)
}

pub unsafe fn get_cfg_float(param: CfgParam) -> f32 {
    match param.0 {
        0 => load(&MOTOR_CURRENT_MAX),
        1 => load(&MOTOR_CURRENT_MIN),
        2 => load(&INPUT_CURRENT_MAX),
        3 => load(&INPUT_CURRENT_MIN),
        4 => load(&ABSOLUTE_CURRENT_MAX),
        5 => load(&ELECTRICAL_SPEED_MIN),
        6 => load(&ELECTRICAL_SPEED_MAX),
        7 => load(&ELECTRICAL_SPEED_RAMP_START),
        8 => load(&ELECTRICAL_SPEED_BRAKE_MAX),
        9 => load(&ELECTRICAL_SPEED_BRAKE_CURRENT_MAX),
        31 => load(&IMU_SAMPLE_RATE),
        24 => load(&IMU_MAHONY_KP),
        25 => load(&IMU_MAHONY_KI),
        26 => load(&IMU_MADGWICK_BETA),
        27 => load(&IMU_ROTATION_ROLL),
        28 => load(&IMU_ROTATION_PITCH),
        29 => load(&IMU_ROTATION_YAW),
        32 => load(&IMU_ACCELERATION_OFFSET_X),
        33 => load(&IMU_ACCELERATION_OFFSET_Y),
        34 => load(&IMU_ACCELERATION_OFFSET_Z),
        35 => load(&IMU_GYRO_OFFSET_X),
        36 => load(&IMU_GYRO_OFFSET_Y),
        37 => load(&IMU_GYRO_OFFSET_Z),
        21 => load(&DUTY_CYCLE_MINIMUM),
        23 => load(&IMU_ACCELERATION_CONFIDENCE_DECAY),
        40 => load(&GEAR_RATIO),
        41 => load(&WHEEL_DIAMETER),
        46 => load(&FOC_MOTOR_RESISTANCE),
        47 => load(&FOC_MOTOR_INDUCTANCE),
        48 => load(&FOC_MOTOR_FLUX_LINKAGE),
        44 => load(&BATTERY_CAPACITY),
        45 => load(&MOTOR_NO_LOAD_CURRENT),
        10 => load(&INPUT_VOLTAGE_MIN),
        11 => load(&INPUT_VOLTAGE_MAX),
        12 => load(&BATTERY_CUT_START_VOLTAGE),
        13 => load(&BATTERY_CUT_END_VOLTAGE),
        16 => load(&MOSFET_TEMPERATURE_LIMIT_START),
        17 => load(&MOSFET_TEMPERATURE_LIMIT_END),
        18 => load(&MOTOR_TEMPERATURE_LIMIT_START),
        19 => load(&MOTOR_TEMPERATURE_LIMIT_END),
        20 => load(&TEMPERATURE_ACCELERATION_DECREASE),
        22 => load(&DUTY_CYCLE_LIMIT),
        _ => 0.0,
    }
}

pub unsafe fn get_cfg_int(param: CfgParam) -> i32 {
    match param.0 {
        14 => APP_CAN_MODE.load(Ordering::Relaxed),
        15 => APP_CAN_BAUD_RATE.load(Ordering::Relaxed),
        30 => IMU_AHRS_MODE.load(Ordering::Relaxed),
        38 => APP_SHUTDOWN_MODE.load(Ordering::Relaxed),
        39 => MOTOR_POLE_COUNT.load(Ordering::Relaxed),
        42 => BATTERY_TYPE.load(Ordering::Relaxed),
        43 => BATTERY_CELL_COUNT.load(Ordering::Relaxed),
        _ => 0,
    }
}

pub unsafe fn set_cfg_float(param: CfgParam, value: f32) -> bool {
    CONFIG_FLOAT_WRITE_COUNT.fetch_add(1, Ordering::Relaxed);
    let result_index = CONFIG_FLOAT_WRITE_RESULT_INDEX.fetch_add(1, Ordering::Relaxed);
    let scripted_result_count = CONFIG_FLOAT_WRITE_RESULT_COUNT.load(Ordering::Relaxed);
    let write_ok = if result_index < scripted_result_count {
        CONFIG_FLOAT_WRITE_RESULTS.get(result_index).map_or_else(
            || CONFIG_WRITE_OK.load(Ordering::Relaxed),
            |flag| flag.load(Ordering::Relaxed),
        )
    } else {
        CONFIG_WRITE_OK.load(Ordering::Relaxed)
    };
    if !write_ok {
        return false;
    }
    match param.0 {
        0 => MOTOR_CURRENT_MAX.store(value.to_bits(), Ordering::Relaxed),
        1 => MOTOR_CURRENT_MIN.store(value.to_bits(), Ordering::Relaxed),
        2 => INPUT_CURRENT_MAX.store(value.to_bits(), Ordering::Relaxed),
        3 => INPUT_CURRENT_MIN.store(value.to_bits(), Ordering::Relaxed),
        4 => ABSOLUTE_CURRENT_MAX.store(value.to_bits(), Ordering::Relaxed),
        5 => ELECTRICAL_SPEED_MIN.store(value.to_bits(), Ordering::Relaxed),
        6 => ELECTRICAL_SPEED_MAX.store(value.to_bits(), Ordering::Relaxed),
        7 => ELECTRICAL_SPEED_RAMP_START.store(value.to_bits(), Ordering::Relaxed),
        8 => ELECTRICAL_SPEED_BRAKE_MAX.store(value.to_bits(), Ordering::Relaxed),
        9 => ELECTRICAL_SPEED_BRAKE_CURRENT_MAX.store(value.to_bits(), Ordering::Relaxed),
        31 => IMU_SAMPLE_RATE.store(value.to_bits(), Ordering::Relaxed),
        24 => IMU_MAHONY_KP.store(value.to_bits(), Ordering::Relaxed),
        25 => IMU_MAHONY_KI.store(value.to_bits(), Ordering::Relaxed),
        26 => IMU_MADGWICK_BETA.store(value.to_bits(), Ordering::Relaxed),
        27 => IMU_ROTATION_ROLL.store(value.to_bits(), Ordering::Relaxed),
        28 => IMU_ROTATION_PITCH.store(value.to_bits(), Ordering::Relaxed),
        29 => IMU_ROTATION_YAW.store(value.to_bits(), Ordering::Relaxed),
        32 => IMU_ACCELERATION_OFFSET_X.store(value.to_bits(), Ordering::Relaxed),
        33 => IMU_ACCELERATION_OFFSET_Y.store(value.to_bits(), Ordering::Relaxed),
        34 => IMU_ACCELERATION_OFFSET_Z.store(value.to_bits(), Ordering::Relaxed),
        35 => IMU_GYRO_OFFSET_X.store(value.to_bits(), Ordering::Relaxed),
        36 => IMU_GYRO_OFFSET_Y.store(value.to_bits(), Ordering::Relaxed),
        37 => IMU_GYRO_OFFSET_Z.store(value.to_bits(), Ordering::Relaxed),
        21 => DUTY_CYCLE_MINIMUM.store(value.to_bits(), Ordering::Relaxed),
        23 => IMU_ACCELERATION_CONFIDENCE_DECAY.store(value.to_bits(), Ordering::Relaxed),
        40 => GEAR_RATIO.store(value.to_bits(), Ordering::Relaxed),
        41 => WHEEL_DIAMETER.store(value.to_bits(), Ordering::Relaxed),
        46 => FOC_MOTOR_RESISTANCE.store(value.to_bits(), Ordering::Relaxed),
        47 => FOC_MOTOR_INDUCTANCE.store(value.to_bits(), Ordering::Relaxed),
        48 => FOC_MOTOR_FLUX_LINKAGE.store(value.to_bits(), Ordering::Relaxed),
        44 => BATTERY_CAPACITY.store(value.to_bits(), Ordering::Relaxed),
        45 => MOTOR_NO_LOAD_CURRENT.store(value.to_bits(), Ordering::Relaxed),
        10 => INPUT_VOLTAGE_MIN.store(value.to_bits(), Ordering::Relaxed),
        11 => INPUT_VOLTAGE_MAX.store(value.to_bits(), Ordering::Relaxed),
        12 => BATTERY_CUT_START_VOLTAGE.store(value.to_bits(), Ordering::Relaxed),
        13 => BATTERY_CUT_END_VOLTAGE.store(value.to_bits(), Ordering::Relaxed),
        16 => MOSFET_TEMPERATURE_LIMIT_START.store(value.to_bits(), Ordering::Relaxed),
        17 => MOSFET_TEMPERATURE_LIMIT_END.store(value.to_bits(), Ordering::Relaxed),
        18 => MOTOR_TEMPERATURE_LIMIT_START.store(value.to_bits(), Ordering::Relaxed),
        19 => MOTOR_TEMPERATURE_LIMIT_END.store(value.to_bits(), Ordering::Relaxed),
        20 => TEMPERATURE_ACCELERATION_DECREASE.store(value.to_bits(), Ordering::Relaxed),
        22 => DUTY_CYCLE_LIMIT.store(value.to_bits(), Ordering::Relaxed),
        _ => return false,
    }
    true
}

pub unsafe fn set_cfg_int(param: CfgParam, value: i32) -> bool {
    if !CONFIG_WRITE_OK.load(Ordering::Relaxed) {
        return false;
    }
    match param.0 {
        14 => APP_CAN_MODE.store(value, Ordering::Relaxed),
        15 => APP_CAN_BAUD_RATE.store(value, Ordering::Relaxed),
        30 => IMU_AHRS_MODE.store(value, Ordering::Relaxed),
        38 => APP_SHUTDOWN_MODE.store(value, Ordering::Relaxed),
        39 => MOTOR_POLE_COUNT.store(value, Ordering::Relaxed),
        42 => BATTERY_TYPE.store(value, Ordering::Relaxed),
        43 => BATTERY_CELL_COUNT.store(value, Ordering::Relaxed),
        _ => return false,
    }
    true
}

pub unsafe fn store_cfg() -> bool {
    CONFIG_STORE_COUNT.fetch_add(1, Ordering::Relaxed);
    CONFIG_STORE_OK.load(Ordering::Relaxed)
}

pub unsafe fn mc_get_tot_current_in_filtered() -> f32 {
    load(&INPUT_CURRENT)
}

pub unsafe fn mc_get_duty_cycle_now() -> f32 {
    load(&DUTY_CYCLE)
}

pub unsafe fn foc_get_id() -> Option<f32> {
    HAS_FOC_ID_CURRENT
        .load(Ordering::Relaxed)
        .then(|| load(&FOC_ID_CURRENT))
}

pub(crate) fn set_foc_iq_current(value: crate::QCurrent) {
    store(&FOC_IQ_CURRENT, value.as_amps());
}

pub unsafe fn foc_get_iq() -> Option<f32> {
    Some(load(&FOC_IQ_CURRENT))
}

pub unsafe fn foc_get_vd() -> Option<f32> {
    Some(3.5)
}

pub unsafe fn foc_get_vq() -> Option<f32> {
    Some(4.5)
}

pub unsafe fn foc_set_openloop_current(_current: f32, _rpm: f32) -> Option<()> {
    FOC_OPEN_LOOP_AVAILABLE
        .load(Ordering::Relaxed)
        .then_some(())
}

pub unsafe fn foc_set_openloop_phase(_current: f32, _phase: f32) -> Option<()> {
    FOC_OPEN_LOOP_AVAILABLE
        .load(Ordering::Relaxed)
        .then_some(())
}

pub unsafe fn foc_set_openloop_duty(_duty: f32, _rpm: f32) -> Option<()> {
    FOC_OPEN_LOOP_AVAILABLE
        .load(Ordering::Relaxed)
        .then_some(())
}

pub unsafe fn foc_set_openloop_duty_phase(_duty: f32, _phase: f32) -> Option<()> {
    FOC_OPEN_LOOP_AVAILABLE
        .load(Ordering::Relaxed)
        .then_some(())
}

pub unsafe fn foc_set_fw_override(_current: f32) -> Option<()> {
    FOC_FW_OVERRIDE_AVAILABLE
        .load(Ordering::Relaxed)
        .then_some(())
}

pub unsafe fn foc_beep(_frequency: f32, _duration: f32, _voltage: f32) -> Option<bool> {
    FOC_AUDIO_AVAILABLE.load(Ordering::Relaxed).then_some(true)
}

pub unsafe fn foc_play_tone(channel: c_int, frequency: f32, voltage: f32) -> Option<bool> {
    let _ = (channel, frequency, voltage);
    if FOC_AUDIO_AVAILABLE.load(Ordering::Relaxed) {
        FOC_TONE_COUNT.fetch_add(1, Ordering::Relaxed);
        FOC_TONE_FREQUENCY.store(frequency.to_bits(), Ordering::Relaxed);
        FOC_TONE_VOLTAGE.store(voltage.to_bits(), Ordering::Relaxed);
        Some(true)
    } else {
        None
    }
}

pub unsafe fn foc_stop_audio(reset: bool) -> Option<()> {
    if !FOC_AUDIO_STOP_AVAILABLE.load(Ordering::Relaxed) {
        return None;
    }
    if reset {
        FOC_AUDIO_TABLE_INSTALLED.store(false, Ordering::Relaxed);
    }
    Some(())
}

pub unsafe fn foc_stop_audio_available() -> bool {
    FOC_AUDIO_STOP_AVAILABLE.load(Ordering::Relaxed)
}

pub unsafe fn foc_set_audio_sample_table(
    _channel: c_int,
    _samples: *const f32,
    _length: c_int,
) -> Option<bool> {
    if FOC_AUDIO_AVAILABLE.load(Ordering::Relaxed) {
        FOC_AUDIO_TABLE_INSTALLED.store(true, Ordering::Relaxed);
        Some(true)
    } else {
        None
    }
}

pub unsafe fn foc_get_audio_sample_table(_channel: c_int) -> Option<*const f32> {
    (FOC_AUDIO_AVAILABLE.load(Ordering::Relaxed)
        && FOC_AUDIO_TABLE_INSTALLED.load(Ordering::Relaxed))
    .then_some(AUDIO_SAMPLE_TABLE.as_ptr())
}

pub unsafe fn foc_play_audio_samples(
    _samples: *const i8,
    _length: c_int,
    _sample_rate: f32,
    _voltage: f32,
) -> Option<bool> {
    FOC_AUDIO_AVAILABLE.load(Ordering::Relaxed).then_some(true)
}

pub unsafe fn uart_start(_baudrate: u32, _half_duplex: bool) -> Option<bool> {
    UART_AVAILABLE.load(Ordering::Relaxed).then_some(true)
}

pub unsafe fn uart_write_available() -> bool {
    UART_AVAILABLE.load(Ordering::Relaxed)
}

pub unsafe fn uart_write(_data: *const u8, _size: u32) -> Option<bool> {
    UART_AVAILABLE.load(Ordering::Relaxed).then_some(true)
}

#[cfg_attr(not(feature = "embedded-io"), allow(dead_code))]
pub unsafe fn uart_read_available() -> bool {
    UART_AVAILABLE.load(Ordering::Relaxed)
}

pub unsafe fn uart_read() -> Option<i32> {
    UART_AVAILABLE
        .load(Ordering::Relaxed)
        .then_some(i32::from(b'A'))
}

pub unsafe fn packet_init(
    _send: unsafe extern "C" fn(*mut u8, u32),
    _process: unsafe extern "C" fn(*mut u8, u32),
    _state: *mut PacketState,
) -> Option<()> {
    PACKET_AVAILABLE.load(Ordering::Relaxed).then_some(())
}

pub unsafe fn packet_reset(_state: *mut PacketState) -> Option<()> {
    PACKET_AVAILABLE.load(Ordering::Relaxed).then_some(())
}

pub unsafe fn packet_process_byte(_byte: u8, _state: *mut PacketState) -> Option<()> {
    PACKET_AVAILABLE.load(Ordering::Relaxed).then_some(())
}

pub unsafe fn packet_send_packet(
    _data: *mut u8,
    _len: u32,
    _state: *mut PacketState,
) -> Option<()> {
    PACKET_AVAILABLE.load(Ordering::Relaxed).then_some(())
}

pub unsafe fn mc_gnss() -> Option<GnssData> {
    GNSS_AVAILABLE.load(Ordering::Relaxed).then_some(GnssData {
        lat: 40.0,
        lon: -105.0,
        height: 1600.0,
        speed: 3.5,
        hdop: 0.9,
        ms_today: 12_345,
        yy: 26,
        mo: 7,
        dd: 22,
        last_update: 42,
    })
}

pub unsafe fn commands_process_packet(
    data: *mut u8,
    len: u32,
    reply: unsafe extern "C" fn(*mut u8, u32),
) -> Option<()> {
    if !COMMANDS_AVAILABLE.load(Ordering::Relaxed) {
        return None;
    }
    if !data.is_null() {
        let len = (len as usize).min(MAX_COMMAND_RECORD_LEN);
        // SAFETY: caller provides `len` readable bytes at `data`.
        let bytes = unsafe { core::slice::from_raw_parts(data, len) };
        if bytes == [0] {
            let mut fw_reply = [
                0,
                FW_VERSION_MAJOR.load(Ordering::Relaxed),
                FW_VERSION_MINOR.load(Ordering::Relaxed),
            ];
            let fw_len = u32::try_from(fw_reply.len()).unwrap_or(0);
            // SAFETY: `fw_reply` points to `fw_len` initialized bytes for this synchronous callback.
            unsafe { reply(fw_reply.as_mut_ptr(), fw_len) };
            return Some(());
        }
        let index = COMMAND_RECORD_COUNT.fetch_add(1, Ordering::Relaxed);
        if let (Some(slot), Some(slot_len)) = (
            COMMAND_RECORD_BYTES.get(index),
            COMMAND_RECORD_LENS.get(index),
        ) {
            for (dst, &byte) in slot.iter().zip(bytes) {
                dst.store(byte, Ordering::Relaxed);
            }
            slot_len.store(len, Ordering::Release);
        }
        if bytes.first() == Some(&20) {
            let reply_len = TERMINAL_REPLY_LEN
                .load(Ordering::Acquire)
                .min(MAX_TERMINAL_REPLY_LEN);
            if reply_len > 0 {
                let mut print_packet = [0_u8; MAX_TERMINAL_REPLY_LEN + 1];
                print_packet[0] = 21;
                if let Some(body) = print_packet.get_mut(1..=reply_len) {
                    for (dst, src) in body.iter_mut().zip(&TERMINAL_REPLY_BYTES) {
                        *dst = src.load(Ordering::Relaxed);
                    }
                }
                let pkt_len = u32::try_from(reply_len + 1).unwrap_or(0);
                // SAFETY: `print_packet` points to `pkt_len` initialized bytes for the callback.
                unsafe { reply(print_packet.as_mut_ptr(), pkt_len) };
            }
        }
    }
    Some(())
}

pub(crate) fn recorded_command_count() -> usize {
    COMMAND_RECORD_COUNT
        .load(Ordering::Acquire)
        .min(MAX_COMMAND_RECORDS)
}

pub(crate) fn copy_recorded_command(index: usize, output: &mut [u8]) -> Option<usize> {
    let total = recorded_command_count();
    if index >= total {
        return None;
    }
    let len = COMMAND_RECORD_LENS
        .get(index)?
        .load(Ordering::Acquire)
        .min(output.len());
    let slot = COMMAND_RECORD_BYTES.get(index)?;
    for (dst, src) in output.iter_mut().zip(slot).take(len) {
        *dst = src.load(Ordering::Relaxed);
    }
    Some(len)
}

pub unsafe fn commands_unregister_reply_func(
    _reply: unsafe extern "C" fn(*mut u8, u32),
) -> Option<()> {
    Some(())
}

pub unsafe fn plot_init(_title: *const c_char, _channel: *const c_char) -> Option<()> {
    PLOT_AVAILABLE.load(Ordering::Relaxed).then_some(())
}

pub unsafe fn plot_add_graph(_name: *const c_char) -> Option<()> {
    PLOT_AVAILABLE.load(Ordering::Relaxed).then_some(())
}

pub unsafe fn plot_set_graph(index: i32) -> Option<()> {
    if !PLOT_AVAILABLE.load(Ordering::Relaxed) {
        return None;
    }
    with_plot_state(|state| {
        state.current_graph = index;
    });
    Some(())
}

pub unsafe fn plot_send_points(x: f32, y: f32) -> Option<()> {
    if !PLOT_AVAILABLE.load(Ordering::Relaxed) {
        return None;
    }
    with_plot_state(|state| {
        state.points.push((state.current_graph, x, y));
    });
    Some(())
}

pub unsafe fn terminal_register_command_callback(
    _command: *const c_char,
    _help: *const c_char,
    _arg_names: *const c_char,
    callback: unsafe extern "C" fn(i32, *mut *const c_char),
) -> Option<()> {
    if !TERMINAL_AVAILABLE.load(Ordering::Relaxed) {
        return None;
    }
    REGISTERED_TERMINAL.store(callback as usize, Ordering::Release);
    Some(())
}

pub unsafe fn terminal_unregister_callback(
    _callback: unsafe extern "C" fn(i32, *mut *const c_char),
) -> Option<()> {
    if !TERMINAL_AVAILABLE.load(Ordering::Relaxed) {
        return None;
    }
    REGISTERED_TERMINAL.store(0, Ordering::Release);
    Some(())
}

pub(crate) fn invoke_registered_terminal(args: &[&core::ffi::CStr]) -> bool {
    let pointer = REGISTERED_TERMINAL.load(Ordering::Acquire);
    if pointer == 0 {
        return false;
    }
    let Ok(arg_count) = i32::try_from(args.len()) else {
        return false;
    };
    let mut ptrs: crate::rust_alloc::vec::Vec<*const c_char> =
        args.iter().map(|arg| arg.as_ptr()).collect();
    // SAFETY: the pointer was stored from the registered C ABI terminal callback.
    let callback: unsafe extern "C" fn(i32, *mut *const c_char) =
        unsafe { core::mem::transmute(pointer) };
    // SAFETY: `ptrs` remains valid for the duration of the synchronous callback call.
    unsafe { callback(arg_count, ptrs.as_mut_ptr()) };
    true
}

pub unsafe fn encoder_set_custom_callbacks(
    _read: unsafe extern "C" fn() -> f32,
    _fault: unsafe extern "C" fn() -> bool,
    _info: unsafe extern "C" fn() -> *mut c_char,
) -> Option<()> {
    ENCODER_AVAILABLE.load(Ordering::Relaxed).then_some(())
}

pub unsafe fn mc_get_distance_abs() -> f32 {
    load(&DISTANCE_ABS)
}

pub unsafe fn mc_get_distance() -> f32 {
    load(&SIGNED_DISTANCE)
}

pub unsafe fn mc_get_pid_pos_set() -> f32 {
    42.0
}

pub unsafe fn mc_get_pid_pos_now() -> f32 {
    12.0
}

pub unsafe fn mc_update_pid_pos_offset(angle_now: f32, store: bool) {
    PID_POSITION_OFFSET.store(angle_now.to_bits(), Ordering::Relaxed);
    PID_POSITION_OFFSET_STORED.store(store, Ordering::Relaxed);
}

pub unsafe fn mc_temp_fet_filtered() -> f32 {
    load(&MOSFET_TEMPERATURE)
}

pub unsafe fn mc_temp_motor_filtered() -> f32 {
    load(&MOTOR_TEMPERATURE)
}

pub unsafe fn mc_get_odometer() -> u64 {
    ODOMETER.load(Ordering::Relaxed)
}

pub unsafe fn mc_set_odometer(meters: u64) {
    ODOMETER.store(meters, Ordering::Relaxed);
}

pub unsafe fn mc_get_amp_hours(reset: bool) -> f32 {
    let value = load(&AMP_HOURS_DISCHARGED);
    if reset {
        store(&AMP_HOURS_DISCHARGED, 0.0);
    }
    value
}

pub unsafe fn mc_get_amp_hours_charged(reset: bool) -> f32 {
    let value = load(&AMP_HOURS_CHARGED);
    if reset {
        store(&AMP_HOURS_CHARGED, 0.0);
    }
    value
}

pub unsafe fn mc_get_watt_hours(reset: bool) -> f32 {
    let value = load(&WATT_HOURS_DISCHARGED);
    if reset {
        store(&WATT_HOURS_DISCHARGED, 0.0);
    }
    value
}

pub unsafe fn mc_get_watt_hours_charged(reset: bool) -> f32 {
    let value = load(&WATT_HOURS_CHARGED);
    if reset {
        store(&WATT_HOURS_CHARGED, 0.0);
    }
    value
}

pub unsafe fn mc_get_battery_level(wh_left: *mut f32) -> f32 {
    // SAFETY: the caller guarantees `wh_left` is null or points to a writable `f32`.
    if let Some(wh_left) = unsafe { wh_left.as_mut() } {
        *wh_left = load(&BATTERY_WATT_HOURS_REMAINING);
    }
    load(&BATTERY_LEVEL)
}

pub unsafe fn mc_get_fault() -> FaultCode {
    FaultCode(FIRMWARE_FAULT.load(Ordering::Relaxed))
}

pub unsafe fn mc_get_motor_thread() -> i32 {
    SELECTED_MOTOR.load(Ordering::Relaxed)
}

pub unsafe fn mc_motor_now() -> i32 {
    let isr = ISR_ACTIVE_MOTOR.load(Ordering::Relaxed);
    if isr != 0 {
        return isr;
    }
    match SELECTED_MOTOR.load(Ordering::Relaxed) {
        0 => 1,
        other => other,
    }
}

pub unsafe fn mc_dccal_done() -> bool {
    true
}

pub unsafe fn mc_fault_to_string(fault: FaultCode) -> *const c_char {
    match fault.0 {
        1 => c"FAULT_CODE_OVER_VOLTAGE".as_ptr().cast(),
        5 => c"FAULT_CODE_OVER_TEMP_FET".as_ptr().cast(),
        _ => c"TEST_FAULT".as_ptr().cast(),
    }
}

pub unsafe fn mc_set_pwm_callback(_callback: Option<unsafe extern "C" fn()>) -> Option<()> {
    PWM_AVAILABLE.load(Ordering::Relaxed).then_some(())
}

pub unsafe fn mc_get_input_voltage_filtered() -> f32 {
    load(&INPUT_VOLTAGE)
}

pub unsafe fn get_ppm() -> Option<f32> {
    (PPM_SUPPORTED.load(Ordering::Relaxed) && PPM_AVAILABLE.load(Ordering::Relaxed))
        .then(|| load(&PPM_INPUT))
}

pub unsafe fn get_ppm_age() -> Option<f32> {
    (PPM_SUPPORTED.load(Ordering::Relaxed) && PPM_AGE_AVAILABLE.load(Ordering::Relaxed))
        .then(|| load(&PPM_AGE))
}

pub unsafe fn get_remote_state() -> Option<RemoteState> {
    REMOTE_SUPPORTED
        .load(Ordering::Relaxed)
        .then(|| RemoteState {
            js_x: -0.25,
            js_y: load(&REMOTE_INPUT_Y),
            bt_c: true,
            bt_z: false,
            is_rev: true,
            age_s: load(&REMOTE_AGE),
        })
}

pub(crate) fn set_ppm_supported(supported: bool) {
    PPM_SUPPORTED.store(supported, Ordering::Relaxed);
}

pub(crate) fn set_ppm_available(available: bool) {
    PPM_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_ppm_age_available(available: bool) {
    PPM_AGE_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_output_disabled_available(available: bool) {
    OUTPUT_DISABLED_AVAILABLE.store(available, Ordering::Relaxed);
}

pub(crate) fn set_remote_supported(supported: bool) {
    REMOTE_SUPPORTED.store(supported, Ordering::Relaxed);
}

pub unsafe fn imu_startup_done() -> bool {
    IMU_STARTUP_DONE.load(Ordering::Relaxed)
}

pub unsafe fn imu_get_roll() -> f32 {
    load(&IMU_ROLL)
}

pub unsafe fn imu_get_rpy(values: *mut f32) {
    // SAFETY: the caller guarantees `values` is null or points to three writable floats.
    if let Some(values) = unsafe { values.cast::<[f32; 3]>().as_mut() } {
        *values = [load(&IMU_ROLL), load(&IMU_PITCH), load(&IMU_YAW)];
    }
}

pub unsafe fn imu_get_calibration(_yaw: f32, values: *mut f32) {
    // SAFETY: the caller guarantees `values` is null or points to nine writable floats.
    if let Some(values) = unsafe { values.cast::<[f32; 9]>().as_mut() } {
        *values = if IMU_CALIBRATION_VALID.load(Ordering::Relaxed) {
            [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0]
        } else {
            [f32::NAN; 9]
        };
    }
}

pub unsafe fn imu_get_pitch() -> f32 {
    load(&IMU_PITCH)
}

pub unsafe fn imu_get_yaw() -> f32 {
    load(&IMU_YAW)
}

pub unsafe fn imu_set_yaw(yaw_degrees: f32) {
    store(&IMU_YAW, yaw_degrees.to_radians());
}

pub unsafe fn imu_get_accel(values: *mut f32) {
    // SAFETY: the caller guarantees `values` is null or points to three writable floats.
    if let Some(values) = unsafe { values.cast::<[f32; 3]>().as_mut() } {
        values
            .iter_mut()
            .zip(&IMU_ACCEL)
            .for_each(|(value, axis)| *value = load(axis));
    }
}

pub unsafe fn imu_get_gyro(values: *mut f32) {
    // SAFETY: the fake firmware callback contract provides three writable floats.
    if let Some(values) = unsafe { values.cast::<[f32; 3]>().as_mut() } {
        values
            .iter_mut()
            .zip(&IMU_GYRO)
            .for_each(|(value, axis)| *value = load(axis));
    }
}

pub unsafe fn imu_get_mag(values: *mut f32) {
    // SAFETY: the caller guarantees `values` is null or points to three writable floats.
    if let Some(values) = unsafe { values.cast::<[f32; 3]>().as_mut() } {
        *values = [10.0, 20.0, 30.0];
    }
}

pub unsafe fn imu_derotate(_input: *const f32, output: *mut f32) {
    // SAFETY: the caller guarantees `output` is null or points to three writable floats.
    if let Some(output) = unsafe { output.cast::<[f32; 3]>().as_mut() } {
        *output = [4.0, 5.0, 6.0];
    }
}

pub unsafe fn imu_get_accel_derotated(values: *mut f32) {
    // SAFETY: the caller guarantees `values` is null or points to three writable floats.
    if let Some(values) = unsafe { values.cast::<[f32; 3]>().as_mut() } {
        *values = [4.0, 5.0, 6.0];
    }
}

pub unsafe fn imu_get_gyro_derotated(values: *mut f32) {
    // SAFETY: the caller guarantees `values` is null or points to three writable floats.
    if let Some(values) = unsafe { values.cast::<[f32; 3]>().as_mut() } {
        *values = [7.0, 8.0, 9.0];
    }
}

pub unsafe fn imu_get_quaternions(values: *mut f32) {
    // SAFETY: the fake firmware callback contract provides four writable floats.
    if let Some(values) = unsafe { values.cast::<[f32; 4]>().as_mut() } {
        values
            .iter_mut()
            .zip(&IMU_QUATERNION)
            .for_each(|(value, component)| *value = load(component));
    }
}

pub unsafe fn imu_set_read_callback(
    callback: Option<unsafe extern "C" fn(*mut f32, *mut f32, *mut f32, f32)>,
) {
    REGISTERED_IMU_READ.store(
        callback.map_or(0, |callback| callback as usize),
        Ordering::Release,
    );
}

pub unsafe fn ahrs_init_attitude_info(attitude: *mut AttitudeInfo) {
    // SAFETY: the caller guarantees `attitude` is null or points to a writable `AttitudeInfo`.
    let Some(attitude) = (unsafe { attitude.as_mut() }) else {
        return;
    };
    *attitude = AttitudeInfo {
        q0: 1.0,
        q1: 0.0,
        q2: 0.0,
        q3: 0.0,
        integralFBx: 0.0,
        integralFBy: 0.0,
        integralFBz: 0.0,
        accMagP: 1.0,
        initialUpdateDone: 0,
        acc_confidence_decay: 0.25,
        kp: 2.0,
        ki: 0.05,
        beta: 0.1,
    };
}

pub unsafe fn ahrs_update_initial_orientation(
    _acceleration: *const f32,
    _magnetic: *const f32,
    attitude: *mut AttitudeInfo,
) {
    // SAFETY: the caller guarantees `attitude` is null or points to a writable `AttitudeInfo`.
    let Some(attitude) = (unsafe { attitude.as_mut() }) else {
        return;
    };
    attitude.q0 = 0.9;
    attitude.q1 = 0.1;
    attitude.q2 = 0.2;
    attitude.q3 = 0.3;
    attitude.initialUpdateDone = 1;
}

pub unsafe fn ahrs_update_mahony_imu(
    gyro: *const f32,
    _acceleration: *const f32,
    dt: f32,
    attitude: *mut AttitudeInfo,
) {
    // SAFETY: the caller guarantees `attitude` is null or points to a writable `AttitudeInfo`.
    let Some(attitude) = (unsafe { attitude.as_mut() }) else {
        return;
    };
    // SAFETY: the caller guarantees `gyro` is null or points to three readable floats.
    let gyro = unsafe { gyro.cast::<[f32; 3]>().as_ref() }
        .copied()
        .unwrap_or([0.0; 3]);
    attitude.integralFBx += gyro[0] * dt;
    attitude.integralFBy += gyro[1] * dt;
    attitude.integralFBz += gyro[2] * dt;
    attitude.accMagP = 1.25;
}

pub unsafe fn ahrs_update_madgwick_imu(
    _gyro: *const f32,
    _acceleration: *const f32,
    _dt: f32,
    attitude: *mut AttitudeInfo,
) {
    // SAFETY: the caller guarantees `attitude` is null or points to a writable `AttitudeInfo`.
    if let Some(attitude) = unsafe { attitude.as_mut() } {
        attitude.beta = 0.2;
    }
}

pub unsafe fn ahrs_get_roll(attitude: *const AttitudeInfo) -> f32 {
    // SAFETY: the caller guarantees `attitude` is null or points to a readable `AttitudeInfo`.
    unsafe { attitude.as_ref() }.map_or(0.0, |attitude| attitude.q1)
}

pub unsafe fn ahrs_get_pitch(attitude: *const AttitudeInfo) -> f32 {
    // SAFETY: the caller guarantees `attitude` is null or points to a readable `AttitudeInfo`.
    unsafe { attitude.as_ref() }.map_or(0.0, |attitude| attitude.q2)
}

pub unsafe fn ahrs_get_yaw(attitude: *const AttitudeInfo) -> f32 {
    // SAFETY: the caller guarantees `attitude` is null or points to a readable `AttitudeInfo`.
    unsafe { attitude.as_ref() }.map_or(0.0, |attitude| attitude.q3)
}

pub unsafe fn spawn(
    _entry: unsafe extern "C" fn(*mut c_void),
    stack_bytes: usize,
    _name: *const c_char,
    _arg: *mut c_void,
) -> *mut c_void {
    let call = THREAD_SPAWN_COUNT.fetch_add(1, Ordering::Relaxed);
    let index = call.min(1);
    let Some((stack, result)) = THREAD_SPAWN_STACKS
        .get(index)
        .zip(THREAD_SPAWN_RESULTS.get(index))
    else {
        return core::ptr::null_mut();
    };
    stack.store(stack_bytes, Ordering::Relaxed);
    core::ptr::with_exposed_provenance_mut(result.load(Ordering::Relaxed))
}

pub unsafe fn request_terminate(thread: *mut c_void) {
    let call = THREAD_TERMINATE_COUNT.fetch_add(1, Ordering::Relaxed);
    if let Some(slot) = THREAD_TERMINATED.get(call.min(1)) {
        slot.store(thread.addr(), Ordering::Relaxed);
    }
}

pub unsafe fn should_terminate() -> bool {
    THREAD_TERMINATE_CHECKS
        .fetch_add(1, Ordering::Relaxed)
        .saturating_add(1)
        >= THREAD_TERMINATE_AFTER.load(Ordering::Relaxed)
}

pub unsafe fn sleep_us(micros: u32) {
    let call = THREAD_SLEEP_COUNT.fetch_add(1, Ordering::Relaxed);
    if let Some(slot) = THREAD_SLEEP_MICROS.get(call.min(1)) {
        slot.store(micros, Ordering::Relaxed);
    }
}

pub unsafe fn thread_set_priority(priority: i32) -> Option<()> {
    let call = THREAD_PRIORITY_COUNT.fetch_add(1, Ordering::Relaxed);
    THREAD_PRIORITIES.get(call.min(1)).map(|slot| {
        slot.store(priority, Ordering::Relaxed);
    })
}

pub unsafe fn lbm_add_extension(
    name: *const c_char,
    handler: vescpkg_rs_sys::ExtensionHandler,
) -> bool {
    if name.is_null() {
        return false;
    }
    // SAFETY: the registration API receives a NUL-terminated static extension name.
    let Ok(name) = (unsafe { CStr::from_ptr(name) }).to_str() else {
        return false;
    };
    let bytes = name.as_bytes();
    if bytes.is_empty() || bytes.len() > REGISTERED_EXTENSION_NAME_CAPACITY {
        return false;
    }

    let _guard = ExtensionRegistryGuard::acquire();
    let existing = REGISTERED_EXTENSIONS.iter().position(|entry| {
        let len = entry.len.load(Ordering::Relaxed);
        len == bytes.len()
            && entry
                .name
                .iter()
                .zip(bytes)
                .take(len)
                .all(|(byte, expected)| byte.load(Ordering::Relaxed) == *expected)
    });
    let slot = existing.or_else(|| {
        REGISTERED_EXTENSIONS
            .iter()
            .position(|entry| entry.len.load(Ordering::Relaxed) == 0)
    });
    if let Some(entry) = slot.and_then(|index| REGISTERED_EXTENSIONS.get(index)) {
        for (slot, byte) in entry.name.iter().zip(bytes) {
            slot.store(*byte, Ordering::Relaxed);
        }
        entry.handler.store(handler as usize, Ordering::Relaxed);
        entry.len.store(bytes.len(), Ordering::Relaxed);
    }
    slot.is_some()
}

#[cfg(test)]
mod extension_registration_tests {
    use super::*;

    unsafe extern "C" fn handler(_args: *mut u32, _count: u32) -> u32 {
        0
    }

    #[test]
    fn extension_registry_reports_capacity_and_allows_replacement() {
        clear_registered_extensions();
        for index in 0..REGISTERED_EXTENSION_CAPACITY {
            let name = [b'e', b'0' + index as u8, 0];
            // SAFETY: each name is NUL-terminated and the handler has the ABI type.
            assert!(unsafe { lbm_add_extension(name.as_ptr().cast(), handler) });
        }
        // Replacing an existing name succeeds with every slot occupied.
        // SAFETY: this name is NUL-terminated and the handler has the ABI type.
        assert!(unsafe { lbm_add_extension(c"e0".as_ptr(), handler) });
        // A seventeenth distinct name cannot be stored.
        // SAFETY: the name is NUL-terminated and the handler has the ABI type.
        assert!(!unsafe { lbm_add_extension(c"overflow".as_ptr(), handler) });
        clear_registered_extensions();
    }
}

pub unsafe fn set_app_data_handler(handler: Option<vescpkg_rs_sys::AppDataHandler>) -> bool {
    REGISTERED_APP_DATA.store(
        handler.map_or(0, |handler| handler as usize),
        Ordering::Release,
    );
    true
}

pub unsafe fn conf_custom_add_config(
    get_cfg: vescpkg_rs_sys::raw::CustomConfigGet,
    set_cfg: vescpkg_rs_sys::raw::CustomConfigSet,
    get_cfg_xml: vescpkg_rs_sys::raw::CustomConfigXml,
) {
    REGISTERED_CUSTOM_LEN.store(0, Ordering::Release);
    REGISTERED_CUSTOM_GET.store(get_cfg as usize, Ordering::Release);
    REGISTERED_CUSTOM_SET.store(set_cfg as usize, Ordering::Release);
    REGISTERED_CUSTOM_XML.store(get_cfg_xml as usize, Ordering::Release);
}

pub unsafe fn conf_custom_clear_configs() {
    REGISTERED_CUSTOM_GET.store(0, Ordering::Release);
    REGISTERED_CUSTOM_SET.store(0, Ordering::Release);
    REGISTERED_CUSTOM_XML.store(0, Ordering::Release);
    REGISTERED_CUSTOM_LEN.store(0, Ordering::Release);
}

pub unsafe fn get_arg(_prog_addr: u32) -> *mut *mut c_void {
    core::ptr::null_mut()
}

pub unsafe fn send_app_data(data: *mut u8, len: u32) {
    if len == 0 || data.is_null() {
        return;
    }
    let copy_len = usize::try_from(len)
        .unwrap_or(usize::MAX)
        .min(crate::MAX_APP_DATA_PAYLOAD_LEN);
    // SAFETY: firmware sends a readable reply of `len` bytes for this call.
    let bytes = unsafe { core::slice::from_raw_parts(data, copy_len) };
    for (slot, byte) in LAST_APP_DATA_REPLY.iter().zip(bytes) {
        slot.store(*byte, Ordering::Relaxed);
    }
    LAST_APP_DATA_REPLY_LEN.store(copy_len, Ordering::Release);
    HAS_APP_DATA_REPLY.store(true, Ordering::Release);
}
