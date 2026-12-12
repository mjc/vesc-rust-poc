#![allow(
    clippy::all,
    clippy::pedantic,
    clippy::cast_possible_wrap,
    clippy::cast_precision_loss,
    clippy::ptr_cast_constness,
    clippy::ref_as_ptr,
    clippy::as_conversions,
    clippy::borrow_as_ptr,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::float_cmp,
    clippy::indexing_slicing,
    clippy::missing_transmute_annotations,
    clippy::too_many_lines
)]

use core::ffi::{c_char, c_int, c_uchar, c_uint, c_void};
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicUsize, Ordering};

use crate::c_vesc_if;
use crate::test_support::{empty_table, with_table};
use crate::{
    AppDataHandler, ExtensionHandler, FaultCode, LbmValue, VescIfAbi, VescIfSlot, VescPin,
    VescPinMode,
};

use super::{
    CanStatusMsg, CustomConfigGet, CustomConfigSet, CustomConfigXml, EepromVar, GnssData,
    RemoteState, VescIf, app_is_output_disabled, can_get_status_msg_index, can_transmit_eid,
    can_transmit_sid, conf_custom_add_config, conf_custom_clear_configs, foc_get_id,
    foc_set_fw_override, get_ppm, get_ppm_age, get_remote_state, io_read, io_read_analog,
    io_set_mode, io_write, lbm_add_extension, lbm_add_extension_with_table_base,
    lbm_block_ctx_from_extension, lbm_car, lbm_cdr, lbm_cons, lbm_create_byte_array,
    lbm_dec_as_float, lbm_dec_as_i32, lbm_dec_char, lbm_dec_str, lbm_dec_sym, lbm_enc_char,
    lbm_enc_i, lbm_enc_sym, lbm_enc_sym_eerror, lbm_enc_sym_merror, lbm_enc_sym_nil,
    lbm_enc_sym_terror, lbm_enc_sym_true, lbm_get_current_cid, lbm_is_number,
    lbm_list_destructive_reverse, lbm_send_message, lbm_start_flatten, lbm_unblock_ctx,
    lbm_unblock_ctx_unboxed, mc_get_amp_hours, mc_get_amp_hours_charged, mc_get_battery_level,
    mc_get_distance_abs, mc_get_duty_cycle_now, mc_get_fault, mc_get_input_voltage_filtered,
    mc_get_odometer, mc_get_rpm, mc_get_speed, mc_get_tot_current_directional_filtered,
    mc_get_tot_current_filtered, mc_get_tot_current_in_filtered, mc_get_watt_hours,
    mc_get_watt_hours_charged, mc_gnss, mc_temp_fet_filtered, mc_temp_motor_filtered, mutex_create,
    mutex_lock, mutex_unlock, read_eeprom_var, read_nvm, send_app_data, set_app_data_handler,
    sleep_us, store_backup_data, store_eeprom_var, store_eeprom_vars, system_time_ticks,
    thread_set_priority, timeout_has_timeout, timeout_secs_since_update, wipe_nvm, write_nvm,
};

struct SyncCounter(AtomicUsize);

static LBM_STRING: &core::ffi::CStr = c"vesc";

impl SyncCounter {
    const fn new() -> Self {
        Self(AtomicUsize::new(0))
    }

    fn get(&self) -> usize {
        self.0.load(Ordering::Relaxed)
    }

    fn inc(&self) {
        self.0.fetch_add(1, Ordering::Relaxed);
    }

    fn set(&self, value: usize) {
        self.0.store(value, Ordering::Relaxed);
    }
}

struct SyncI32(AtomicI32);

impl SyncI32 {
    const fn new() -> Self {
        Self(AtomicI32::new(0))
    }

    fn get(&self) -> i32 {
        self.0.load(Ordering::Relaxed)
    }

    fn set(&self, value: i32) {
        self.0.store(value, Ordering::Relaxed);
    }
}

struct SyncU32(AtomicU32);

impl SyncU32 {
    const fn new() -> Self {
        Self(AtomicU32::new(0))
    }

    fn get(&self) -> u32 {
        self.0.load(Ordering::Relaxed)
    }

    fn set(&self, value: u32) {
        self.0.store(value, Ordering::Relaxed);
    }
}

struct SyncF32(AtomicU32);

impl SyncF32 {
    const fn new() -> Self {
        Self(AtomicU32::new(0.0_f32.to_bits()))
    }

    fn get(&self) -> f32 {
        f32::from_bits(self.0.load(Ordering::Relaxed))
    }

    fn set(&self, value: f32) {
        self.0.store(value.to_bits(), Ordering::Relaxed);
    }
}

struct SyncBool(AtomicBool);

impl SyncBool {
    const fn new() -> Self {
        Self(AtomicBool::new(false))
    }

    fn get(&self) -> bool {
        self.0.load(Ordering::Relaxed)
    }

    fn set(&self, value: bool) {
        self.0.store(value, Ordering::Relaxed);
    }
}

static LBM_ADD_EXTENSION: SyncCounter = SyncCounter::new();
static LBM_DEC_AS_I32: SyncCounter = SyncCounter::new();
static LBM_DEC_AS_FLOAT: SyncCounter = SyncCounter::new();
static LBM_ENC_I: SyncCounter = SyncCounter::new();
static LBM_IS_NUMBER: SyncCounter = SyncCounter::new();
static SET_APP_DATA_HANDLER: SyncCounter = SyncCounter::new();
static SEND_APP_DATA: SyncCounter = SyncCounter::new();
static SEND_APP_DATA_LEN: SyncU32 = SyncU32::new();
static CONF_CUSTOM_ADD_CONFIG: SyncCounter = SyncCounter::new();
static CONF_CUSTOM_CLEAR_CONFIGS: SyncCounter = SyncCounter::new();
static CUSTOM_CONFIG_GET: SyncCounter = SyncCounter::new();
static CUSTOM_CONFIG_SET: SyncCounter = SyncCounter::new();
static CUSTOM_CONFIG_XML: SyncCounter = SyncCounter::new();
static SLEEP_US: SyncCounter = SyncCounter::new();
static THREAD_SET_PRIORITY: SyncCounter = SyncCounter::new();
static FOC_SET_FW_OVERRIDE: SyncCounter = SyncCounter::new();
static MUTEX_CREATE: SyncCounter = SyncCounter::new();
static MUTEX_LOCK: SyncCounter = SyncCounter::new();
static MUTEX_UNLOCK: SyncCounter = SyncCounter::new();
static SYSTEM_TIME: SyncCounter = SyncCounter::new();
static SYSTEM_TIME_TICKS: SyncCounter = SyncCounter::new();
static IO_SET_MODE: SyncCounter = SyncCounter::new();
static IO_WRITE: SyncCounter = SyncCounter::new();
static IO_READ: SyncCounter = SyncCounter::new();
static IO_READ_ANALOG: SyncCounter = SyncCounter::new();
static MC_GET_DISTANCE_ABS: SyncCounter = SyncCounter::new();
static MC_GET_RPM: SyncCounter = SyncCounter::new();
static MC_GET_SPEED: SyncCounter = SyncCounter::new();
static MC_GET_TOT_CURRENT_FILTERED: SyncCounter = SyncCounter::new();
static MC_GET_TOT_CURRENT_DIRECTIONAL_FILTERED: SyncCounter = SyncCounter::new();
static MC_GET_TOT_CURRENT_IN_FILTERED: SyncCounter = SyncCounter::new();
static MC_GET_DUTY_CYCLE_NOW: SyncCounter = SyncCounter::new();
static FOC_GET_ID: SyncCounter = SyncCounter::new();
static MC_TEMP_FET_FILTERED: SyncCounter = SyncCounter::new();
static MC_TEMP_MOTOR_FILTERED: SyncCounter = SyncCounter::new();
static MC_GET_AMP_HOURS: SyncCounter = SyncCounter::new();
static MC_GET_AMP_HOURS_CHARGED: SyncCounter = SyncCounter::new();
static MC_GET_WATT_HOURS: SyncCounter = SyncCounter::new();
static MC_GET_WATT_HOURS_CHARGED: SyncCounter = SyncCounter::new();
static MC_GET_BATTERY_LEVEL: SyncCounter = SyncCounter::new();
static MC_GET_ODOMETER: SyncCounter = SyncCounter::new();
static MC_GET_FAULT: SyncCounter = SyncCounter::new();
static MC_GET_INPUT_VOLTAGE_FILTERED: SyncCounter = SyncCounter::new();
static READ_EEPROM_VAR: SyncCounter = SyncCounter::new();
static STORE_EEPROM_VAR: SyncCounter = SyncCounter::new();
static STORE_EEPROM_VARS: SyncCounter = SyncCounter::new();
static LAST_PIN: SyncI32 = SyncI32::new();
static LAST_MODE: SyncI32 = SyncI32::new();
static LAST_LEVEL: SyncI32 = SyncI32::new();
static LAST_LBM_VALUE: SyncU32 = SyncU32::new();
static LAST_SLEEP_US: SyncU32 = SyncU32::new();
static LAST_THREAD_PRIORITY: SyncI32 = SyncI32::new();
static LAST_FW_OVERRIDE: SyncF32 = SyncF32::new();
static LAST_FOC_ID: SyncF32 = SyncF32::new();
static LAST_HANDLER_INSTALLED: SyncBool = SyncBool::new();
static LAST_CUSTOM_CONFIG_DEFAULT: SyncBool = SyncBool::new();
static LAST_EEPROM_ADDRESS: SyncI32 = SyncI32::new();
static LAST_EEPROM_WORD: SyncU32 = SyncU32::new();
static CAN_STATUS: CanStatusMsg = CanStatusMsg {
    id: 17,
    rx_time: 1234,
    rpm: 1500.0,
    current: 4.5,
    duty: 0.25,
};
static GNSS: GnssData = GnssData {
    lat: 40.015,
    lon: -105.2705,
    height: 1624.0,
    speed: 3.5,
    hdop: 0.9,
    ms_today: 12_345,
    yy: 26,
    mo: 7,
    dd: 21,
    last_update: 9876,
};

fn reset_counters() {
    for counter in [
        &LBM_ADD_EXTENSION,
        &LBM_DEC_AS_I32,
        &LBM_DEC_AS_FLOAT,
        &LBM_ENC_I,
        &LBM_IS_NUMBER,
        &SET_APP_DATA_HANDLER,
        &SEND_APP_DATA,
        &CONF_CUSTOM_ADD_CONFIG,
        &CONF_CUSTOM_CLEAR_CONFIGS,
        &CUSTOM_CONFIG_GET,
        &CUSTOM_CONFIG_SET,
        &CUSTOM_CONFIG_XML,
        &SLEEP_US,
        &THREAD_SET_PRIORITY,
        &FOC_SET_FW_OVERRIDE,
        &MUTEX_CREATE,
        &MUTEX_LOCK,
        &MUTEX_UNLOCK,
        &SYSTEM_TIME,
        &SYSTEM_TIME_TICKS,
        &IO_SET_MODE,
        &IO_WRITE,
        &IO_READ,
        &IO_READ_ANALOG,
        &MC_GET_RPM,
        &MC_GET_SPEED,
        &MC_GET_TOT_CURRENT_FILTERED,
        &MC_GET_TOT_CURRENT_DIRECTIONAL_FILTERED,
        &MC_GET_TOT_CURRENT_IN_FILTERED,
        &MC_GET_DUTY_CYCLE_NOW,
        &FOC_GET_ID,
        &MC_GET_DISTANCE_ABS,
        &MC_TEMP_FET_FILTERED,
        &MC_TEMP_MOTOR_FILTERED,
        &MC_GET_AMP_HOURS,
        &MC_GET_AMP_HOURS_CHARGED,
        &MC_GET_WATT_HOURS,
        &MC_GET_WATT_HOURS_CHARGED,
        &MC_GET_BATTERY_LEVEL,
        &MC_GET_ODOMETER,
        &MC_GET_FAULT,
        &MC_GET_INPUT_VOLTAGE_FILTERED,
        &READ_EEPROM_VAR,
        &STORE_EEPROM_VAR,
        &STORE_EEPROM_VARS,
    ] {
        counter.set(0);
    }
    SEND_APP_DATA_LEN.set(0);
    LAST_PIN.set(0);
    LAST_MODE.set(0);
    LAST_LEVEL.set(0);
    LAST_LBM_VALUE.set(0);
    LAST_SLEEP_US.set(0);
    LAST_THREAD_PRIORITY.set(0);
    LAST_FOC_ID.set(0.0);
    LAST_HANDLER_INSTALLED.set(false);
    LAST_CUSTOM_CONFIG_DEFAULT.set(false);
    LAST_EEPROM_ADDRESS.set(0);
    LAST_EEPROM_WORD.set(0);
}

extern "C" fn stub_lbm_add_extension(_name: *mut c_char, _handler: ExtensionHandler) -> bool {
    LBM_ADD_EXTENSION.inc();
    true
}

extern "C" fn stub_lbm_dec_as_i32(value: u32) -> i32 {
    LBM_DEC_AS_I32.inc();
    LAST_LBM_VALUE.set(value);
    value as i32
}

extern "C" fn stub_lbm_dec_as_float(value: LbmValue) -> f32 {
    LBM_DEC_AS_FLOAT.inc();
    LAST_LBM_VALUE.set(value.0);
    4.25
}

extern "C" fn stub_lbm_enc_i(value: i32) -> u32 {
    LBM_ENC_I.inc();
    value as u32 + 1
}

extern "C" fn stub_lbm_dec_char(value: LbmValue) -> u8 {
    value.0 as u8
}

extern "C" fn stub_lbm_enc_char(value: u8) -> LbmValue {
    LbmValue(value as u32)
}

extern "C" fn stub_lbm_cons(_car: LbmValue, _cdr: LbmValue) -> LbmValue {
    LbmValue(0x20)
}

extern "C" fn stub_lbm_car(_value: LbmValue) -> LbmValue {
    LbmValue(0x11)
}

extern "C" fn stub_lbm_cdr(_value: LbmValue) -> LbmValue {
    LbmValue(0x22)
}

extern "C" fn stub_lbm_list_destructive_reverse(value: LbmValue) -> LbmValue {
    value
}

extern "C" fn stub_lbm_dec_str(_value: LbmValue) -> *mut c_char {
    LBM_STRING.as_ptr().cast_mut().cast()
}

extern "C" fn stub_lbm_create_byte_array(value: *mut LbmValue, _len: u32) -> bool {
    let Some(value) = (unsafe { value.as_mut() }) else {
        return false;
    };
    *value = LbmValue(0x30);
    true
}

extern "C" fn stub_lbm_enc_sym(symbol: u32) -> LbmValue {
    LbmValue(symbol + 0x40)
}

extern "C" fn stub_lbm_dec_sym(value: LbmValue) -> u32 {
    value.0 - 0x40
}

extern "C" fn stub_lbm_send_message(_context: u32, _message: LbmValue) -> c_int {
    1
}

extern "C" fn stub_lbm_get_current_cid() -> u32 {
    9
}

extern "C" fn stub_lbm_block_ctx_from_extension() {}

extern "C" fn stub_lbm_unblock_ctx_unboxed(_context: u32, _value: LbmValue) -> bool {
    true
}

extern "C" fn stub_lbm_is_number(value: u32) -> bool {
    LBM_IS_NUMBER.inc();
    LAST_LBM_VALUE.set(value);
    value == 7
}

extern "C" fn stub_read_eeprom_var(word: *mut super::EepromVar, address: c_int) -> bool {
    READ_EEPROM_VAR.inc();
    LAST_EEPROM_ADDRESS.set(address);
    let Some(word) = (unsafe { word.cast::<u32>().as_mut() }) else {
        return false;
    };
    *word = 0x1234_5678;
    true
}

extern "C" fn stub_store_eeprom_var(word: *mut super::EepromVar, address: c_int) -> bool {
    STORE_EEPROM_VAR.inc();
    LAST_EEPROM_ADDRESS.set(address);
    let Some(word) = (unsafe { word.cast::<u32>().as_ref() }) else {
        return false;
    };
    LAST_EEPROM_WORD.set(*word);
    true
}

extern "C" fn stub_store_eeprom_vars(
    values: *const super::EepromVar,
    start_address: c_int,
    count: usize,
) -> bool {
    STORE_EEPROM_VARS.inc();
    LAST_EEPROM_ADDRESS.set(start_address);
    if values.is_null() || start_address < 0 {
        return false;
    }
    if let Some(last) = count.checked_sub(1) {
        let word = unsafe { &*values.add(last).cast::<u32>() };
        LAST_EEPROM_WORD.set(*word);
    }
    true
}

extern "C" fn stub_can_get_status_msg_index(_index: c_int) -> *mut CanStatusMsg {
    &CAN_STATUS as *const CanStatusMsg as *mut CanStatusMsg
}

extern "C" fn stub_can_transmit_sid(_id: u32, _data: *const u8, _len: u8) {}

extern "C" fn stub_can_transmit_eid(_id: u32, _data: *const u8, _len: u8) {}

extern "C" fn stub_mc_gnss() -> *mut GnssData {
    &GNSS as *const GnssData as *mut GnssData
}

extern "C" fn stub_get_remote_state() -> RemoteState {
    RemoteState {
        js_x: -0.25,
        js_y: 0.75,
        bt_c: true,
        bt_z: false,
        is_rev: true,
        age_s: 0.5,
    }
}

extern "C" fn stub_set_app_data_handler(handler: Option<AppDataHandler>) -> bool {
    SET_APP_DATA_HANDLER.inc();
    LAST_HANDLER_INSTALLED.set(handler.is_some());
    handler.is_some()
}

extern "C" fn stub_send_app_data(_data: *mut c_uchar, len: u32) {
    SEND_APP_DATA.inc();
    SEND_APP_DATA_LEN.set(len);
}

extern "C" fn stub_conf_custom_add_config(
    get_cfg: CustomConfigGet,
    set_cfg: CustomConfigSet,
    get_cfg_xml: CustomConfigXml,
) {
    CONF_CUSTOM_ADD_CONFIG.inc();
    unsafe {
        let _ = get_cfg(core::ptr::null_mut(), true);
        let _ = set_cfg(core::ptr::null_mut());
        let _ = get_cfg_xml(core::ptr::null_mut());
    }
}

extern "C" fn stub_conf_custom_clear_configs() {
    CONF_CUSTOM_CLEAR_CONFIGS.inc();
}

unsafe extern "C" fn custom_config_get(_buffer: *mut u8, is_default: bool) -> c_int {
    CUSTOM_CONFIG_GET.inc();
    LAST_CUSTOM_CONFIG_DEFAULT.set(is_default);
    11
}

unsafe extern "C" fn custom_config_set(_buffer: *mut u8) -> bool {
    CUSTOM_CONFIG_SET.inc();
    true
}

unsafe extern "C" fn custom_config_xml(_buffer: *mut *mut u8) -> c_int {
    CUSTOM_CONFIG_XML.inc();
    12
}

extern "C" fn stub_system_time_ticks() -> u32 {
    SYSTEM_TIME_TICKS.inc();
    42
}

extern "C" fn stub_system_time() -> f32 {
    SYSTEM_TIME.inc();
    1.25
}

extern "C" fn stub_sleep_us(micros: u32) {
    SLEEP_US.inc();
    LAST_SLEEP_US.set(micros);
}

extern "C" fn stub_thread_set_priority(priority: c_int) {
    THREAD_SET_PRIORITY.inc();
    LAST_THREAD_PRIORITY.set(priority);
}

extern "C" fn stub_foc_set_fw_override(current: f32) {
    FOC_SET_FW_OVERRIDE.inc();
    LAST_FW_OVERRIDE.set(current);
}

extern "C" fn stub_mutex_create() -> *mut c_void {
    MUTEX_CREATE.inc();
    0xCAFEusize as *mut c_void
}

extern "C" fn stub_mutex_lock(mutex: *mut c_void) {
    assert_eq!(mutex as usize, 0xCAFE);
    MUTEX_LOCK.inc();
}

extern "C" fn stub_mutex_unlock(mutex: *mut c_void) {
    assert_eq!(mutex as usize, 0xCAFE);
    MUTEX_UNLOCK.inc();
}

extern "C" fn stub_io_set_mode(pin: c_int, mode: c_int) -> bool {
    IO_SET_MODE.inc();
    LAST_PIN.set(pin);
    LAST_MODE.set(mode);
    true
}

extern "C" fn stub_io_write(pin: c_int, level: c_int) -> bool {
    IO_WRITE.inc();
    LAST_PIN.set(pin);
    LAST_LEVEL.set(level);
    true
}

extern "C" fn stub_io_read(pin: c_int) -> bool {
    IO_READ.inc();
    LAST_PIN.set(pin);
    pin == 3
}

extern "C" fn stub_io_read_analog(pin: c_int) -> f32 {
    IO_READ_ANALOG.inc();
    LAST_PIN.set(pin);
    0.25 * pin as f32
}

extern "C" fn stub_mc_get_distance_abs() -> f32 {
    MC_GET_DISTANCE_ABS.inc();
    12.5
}

extern "C" fn stub_mc_get_rpm() -> f32 {
    MC_GET_RPM.inc();
    3210.0
}

extern "C" fn stub_mc_get_speed() -> f32 {
    MC_GET_SPEED.inc();
    12.25
}

extern "C" fn stub_mc_get_tot_current_filtered() -> f32 {
    MC_GET_TOT_CURRENT_FILTERED.inc();
    33.5
}

extern "C" fn stub_mc_get_tot_current_directional_filtered() -> f32 {
    MC_GET_TOT_CURRENT_DIRECTIONAL_FILTERED.inc();
    -21.25
}

extern "C" fn stub_mc_get_tot_current_in_filtered() -> f32 {
    MC_GET_TOT_CURRENT_IN_FILTERED.inc();
    -8.25
}

extern "C" fn stub_mc_get_duty_cycle_now() -> f32 {
    MC_GET_DUTY_CYCLE_NOW.inc();
    -0.42
}

extern "C" fn stub_foc_get_id() -> f32 {
    FOC_GET_ID.inc();
    LAST_FOC_ID.set(1.5);
    1.5
}

extern "C" fn stub_mc_temp_fet_filtered() -> f32 {
    MC_TEMP_FET_FILTERED.inc();
    44.0
}

extern "C" fn stub_mc_temp_motor_filtered() -> f32 {
    MC_TEMP_MOTOR_FILTERED.inc();
    51.5
}

extern "C" fn stub_mc_get_amp_hours(reset: bool) -> f32 {
    MC_GET_AMP_HOURS.inc();
    if reset { -1.0 } else { 3.2 }
}

extern "C" fn stub_mc_get_amp_hours_charged(reset: bool) -> f32 {
    MC_GET_AMP_HOURS_CHARGED.inc();
    if reset { -1.0 } else { 0.8 }
}

extern "C" fn stub_mc_get_watt_hours(reset: bool) -> f32 {
    MC_GET_WATT_HOURS.inc();
    if reset { -1.0 } else { 170.0 }
}

extern "C" fn stub_mc_get_watt_hours_charged(reset: bool) -> f32 {
    MC_GET_WATT_HOURS_CHARGED.inc();
    if reset { -1.0 } else { 18.5 }
}

extern "C" fn stub_mc_get_battery_level(wh_left: *mut f32) -> f32 {
    MC_GET_BATTERY_LEVEL.inc();
    if let Some(wh_left) = unsafe { wh_left.as_mut() } {
        *wh_left = 42.0;
    }
    0.72
}

extern "C" fn stub_mc_get_odometer() -> u64 {
    MC_GET_ODOMETER.inc();
    123_456
}

extern "C" fn stub_mc_get_fault() -> FaultCode {
    MC_GET_FAULT.inc();
    FaultCode(5)
}

extern "C" fn stub_mc_get_input_voltage_filtered() -> f32 {
    MC_GET_INPUT_VOLTAGE_FILTERED.inc();
    84.2
}

unsafe extern "C" fn stub_read_nvm(buffer: *mut u8, len: c_uint, address: c_uint) -> bool {
    let Some(buffer) = (unsafe { buffer.cast::<[u8; 4]>().as_mut() }) else {
        return false;
    };
    if len != buffer.len() as c_uint {
        return false;
    }
    buffer.copy_from_slice(&[
        address as u8,
        address.wrapping_add(1) as u8,
        address.wrapping_add(2) as u8,
        address.wrapping_add(3) as u8,
    ]);
    true
}

unsafe extern "C" fn stub_write_nvm(_buffer: *mut u8, len: c_uint, _address: c_uint) -> bool {
    len != 0
}

unsafe extern "C" fn stub_wipe_nvm() -> bool {
    true
}

fn populated_table() -> VescIf {
    let mut table = empty_table();
    macro_rules! install {
        ($field:ident, $function:ident) => {
            table.$field =
                Some(unsafe { core::mem::transmute::<usize, _>($function as *const () as usize) });
        };
    }
    install!(lbm_add_extension, stub_lbm_add_extension);
    install!(lbm_dec_as_float, stub_lbm_dec_as_float);
    table.lbm_dec_as_i32 = Some(stub_lbm_dec_as_i32);
    install!(lbm_dec_char, stub_lbm_dec_char);
    install!(lbm_enc_i, stub_lbm_enc_i);
    install!(lbm_enc_char, stub_lbm_enc_char);
    install!(lbm_cons, stub_lbm_cons);
    install!(lbm_car, stub_lbm_car);
    install!(lbm_cdr, stub_lbm_cdr);
    install!(
        lbm_list_destructive_reverse,
        stub_lbm_list_destructive_reverse
    );
    install!(lbm_dec_str, stub_lbm_dec_str);
    install!(lbm_create_byte_array, stub_lbm_create_byte_array);
    install!(lbm_enc_sym, stub_lbm_enc_sym);
    install!(lbm_dec_sym, stub_lbm_dec_sym);
    install!(lbm_send_message, stub_lbm_send_message);
    install!(lbm_get_current_cid, stub_lbm_get_current_cid);
    install!(
        lbm_block_ctx_from_extension,
        stub_lbm_block_ctx_from_extension
    );
    install!(lbm_unblock_ctx_unboxed, stub_lbm_unblock_ctx_unboxed);
    install!(lbm_is_number, stub_lbm_is_number);
    table.lbm_enc_sym_nil = 0xAABB_0000;
    table.lbm_enc_sym_true = 0xAABB_1100;
    table.lbm_enc_sym_terror = 0xAABB_2200;
    table.lbm_enc_sym_eerror = 0xAABB_CC00;
    table.lbm_enc_sym_merror = 0xAABB_DD00;
    table.read_eeprom_var = Some(stub_read_eeprom_var);
    table.store_eeprom_var = Some(stub_store_eeprom_var);
    table.store_eeprom_vars = Some(stub_store_eeprom_vars);
    table.can_get_status_msg_index = Some(stub_can_get_status_msg_index);
    table.can_transmit_sid = Some(stub_can_transmit_sid);
    table.can_transmit_eid = Some(stub_can_transmit_eid);
    table.mc_gnss = Some(stub_mc_gnss);
    table.get_remote_state = Some(stub_get_remote_state);
    table.set_app_data_handler = Some(stub_set_app_data_handler);
    table.send_app_data = Some(stub_send_app_data);
    install!(conf_custom_add_config, stub_conf_custom_add_config);
    table.conf_custom_clear_configs = Some(stub_conf_custom_clear_configs);
    table.sleep_us = Some(stub_sleep_us);
    table.thread_set_priority = Some(stub_thread_set_priority);
    table.foc_set_fw_override = Some(stub_foc_set_fw_override);
    table.mutex_create = Some(stub_mutex_create);
    table.mutex_lock = Some(stub_mutex_lock);
    table.mutex_unlock = Some(stub_mutex_unlock);
    table.system_time = Some(stub_system_time);
    table.system_time_ticks = Some(stub_system_time_ticks);
    install!(io_set_mode, stub_io_set_mode);
    install!(io_write, stub_io_write);
    install!(io_read, stub_io_read);
    install!(io_read_analog, stub_io_read_analog);
    table.mc_get_rpm = Some(stub_mc_get_rpm);
    table.mc_get_speed = Some(stub_mc_get_speed);
    table.mc_get_tot_current_filtered = Some(stub_mc_get_tot_current_filtered);
    table.mc_get_tot_current_directional_filtered =
        Some(stub_mc_get_tot_current_directional_filtered);
    table.mc_get_tot_current_in_filtered = Some(stub_mc_get_tot_current_in_filtered);
    table.mc_get_duty_cycle_now = Some(stub_mc_get_duty_cycle_now);
    table.foc_get_id = Some(stub_foc_get_id);
    table.mc_get_distance_abs = Some(stub_mc_get_distance_abs);
    table.mc_temp_fet_filtered = Some(stub_mc_temp_fet_filtered);
    table.mc_temp_motor_filtered = Some(stub_mc_temp_motor_filtered);
    table.mc_get_amp_hours = Some(stub_mc_get_amp_hours);
    table.mc_get_amp_hours_charged = Some(stub_mc_get_amp_hours_charged);
    table.mc_get_watt_hours = Some(stub_mc_get_watt_hours);
    table.mc_get_watt_hours_charged = Some(stub_mc_get_watt_hours_charged);
    table.mc_get_battery_level = Some(stub_mc_get_battery_level);
    table.mc_get_odometer = Some(stub_mc_get_odometer);
    install!(mc_get_fault, stub_mc_get_fault);
    table.mc_get_input_voltage_filtered = Some(stub_mc_get_input_voltage_filtered);
    table
}

fn with_populated_table<R>(body: impl FnOnce() -> R) -> R {
    let table = populated_table();
    with_table(&table, || {
        reset_counters();
        body()
    })
}

#[test]
fn nvm_dispatch_reports_firmware_results_and_absence() {
    let mut table = populated_table();
    table.read_nvm = Some(stub_read_nvm);
    table.write_nvm = Some(stub_write_nvm);
    table.wipe_nvm = Some(stub_wipe_nvm);

    with_table(&table, || unsafe {
        let mut bytes = [0; 4];
        assert_eq!(
            read_nvm(bytes.as_mut_ptr(), bytes.len() as c_uint, 7),
            Some(true)
        );
        assert_eq!(bytes, [7, 8, 9, 10]);
        assert_eq!(
            write_nvm(bytes.as_mut_ptr(), bytes.len() as c_uint, 7),
            Some(true)
        );
        assert_eq!(wipe_nvm(), Some(true));
    });

    let table = populated_table();
    with_table(&table, || unsafe {
        let mut bytes = [0; 4];
        assert_eq!(read_nvm(bytes.as_mut_ptr(), bytes.len() as c_uint, 0), None);
        assert_eq!(
            write_nvm(bytes.as_mut_ptr(), bytes.len() as c_uint, 0),
            None
        );
        assert_eq!(wipe_nvm(), None);
    });
}

#[test]
fn lbm_add_extension_forwards_through_mock_table() {
    with_populated_table(|| unsafe {
        extern "C" fn handler(_: *mut u32, _: u32) -> u32 {
            0
        }

        assert!(lbm_add_extension(c"ext-test".as_ptr(), handler));
        assert_eq!(LBM_ADD_EXTENSION.get(), 1);
    });
}

#[test]
fn lbm_add_extension_with_table_base_uses_mock_when_base_matches_firmware_addr() {
    with_populated_table(|| unsafe {
        extern "C" fn handler(_: *mut u32, _: u32) -> u32 {
            0
        }

        assert!(lbm_add_extension_with_table_base(
            VescIfAbi::BASE_ADDR.0 as u32,
            c"ext-test".as_ptr(),
            handler
        ));
        assert_eq!(LBM_ADD_EXTENSION.get(), 1);
    });
}

#[test]
fn lbm_value_helpers_forward_through_mock_table() {
    with_populated_table(|| unsafe {
        assert_eq!(lbm_dec_as_float(LbmValue(9)), 4.25);
        assert_eq!(LAST_LBM_VALUE.get(), 9);
        assert_eq!(LBM_DEC_AS_FLOAT.get(), 1);
        assert_eq!(lbm_dec_as_i32(LbmValue(9)), 9);
        assert_eq!(lbm_enc_i(4), LbmValue(5));
        assert!(lbm_is_number(LbmValue(7)));
        assert!(!lbm_is_number(LbmValue(8)));
        assert_eq!(lbm_enc_sym_nil(), LbmValue(0xAABB_0000));
        assert_eq!(lbm_enc_sym_true(), LbmValue(0xAABB_1100));
        assert_eq!(lbm_enc_sym_terror(), LbmValue(0xAABB_2200));
        assert_eq!(lbm_enc_sym_eerror(), LbmValue(0xAABB_CC00));
        assert_eq!(lbm_enc_sym_merror(), LbmValue(0xAABB_DD00));
    });
}

#[test]
fn lbm_character_helpers_forward_through_mock_table() {
    with_populated_table(|| unsafe {
        let value = lbm_enc_char(b'V');
        assert_eq!(value, LbmValue(0x56));
        assert_eq!(lbm_dec_char(value), b'V');
    });
}

#[test]
fn lbm_cons_helpers_forward_through_mock_table() {
    with_populated_table(|| unsafe {
        let pair = lbm_cons(LbmValue(1), LbmValue(2));
        assert_eq!(pair, LbmValue(0x20));
        assert_eq!(lbm_car(pair), LbmValue(0x11));
        assert_eq!(lbm_cdr(pair), LbmValue(0x22));
    });
}

#[test]
fn lbm_list_reverse_forwards_through_mock_table() {
    with_populated_table(|| unsafe {
        assert_eq!(lbm_list_destructive_reverse(LbmValue(0x20)), LbmValue(0x20));
    });
}

#[test]
fn lbm_string_decode_forwards_through_mock_table() {
    with_populated_table(|| unsafe {
        let pointer = lbm_dec_str(LbmValue(1));
        assert_eq!(
            core::slice::from_raw_parts(pointer.cast::<u8>(), 5),
            c"vesc".to_bytes_with_nul()
        );
    });
}

#[test]
fn lbm_byte_array_creation_forwards_through_mock_table() {
    with_populated_table(|| unsafe {
        let mut value = LbmValue(0);
        assert!(lbm_create_byte_array(&mut value, 4));
        assert_eq!(value, LbmValue(0x30));
    });
}

#[test]
fn lbm_symbol_helpers_forward_through_mock_table() {
    with_populated_table(|| unsafe {
        let value = lbm_enc_sym(7);
        assert_eq!(value, LbmValue(0x47));
        assert_eq!(lbm_dec_sym(value), 7);
    });
}

#[test]
fn lbm_message_send_forwards_through_mock_table() {
    with_populated_table(|| unsafe {
        assert_eq!(lbm_send_message(9, LbmValue(7)), 1);
    });
}

#[test]
fn lbm_process_controls_forward_through_mock_table() {
    with_populated_table(|| unsafe {
        assert_eq!(lbm_get_current_cid(), 9);
        lbm_block_ctx_from_extension();
        assert_eq!(lbm_unblock_ctx_unboxed(9, LbmValue(7)), Some(true));
    });
}

#[test]
fn flat_value_slots_report_absence_without_calling_null_entries() {
    let table = populated_table();
    with_table(&table, || unsafe {
        let mut value = super::LbmFlatValue {
            buf: core::ptr::null_mut(),
            buf_size: 0,
            buf_pos: 0,
        };
        assert_eq!(lbm_start_flatten(&mut value, 16), None);
        assert_eq!(lbm_unblock_ctx(9, &mut value), None);
    });
}

#[test]
fn eeprom_helpers_forward_word_pointers_and_addresses() {
    with_populated_table(|| unsafe {
        let mut read_word = EepromVar { as_u32: 0 };
        assert!(read_eeprom_var(&raw mut read_word, 7));
        assert_eq!(read_word.as_u32, 0x1234_5678);
        assert_eq!(READ_EEPROM_VAR.get(), 1);
        assert_eq!(LAST_EEPROM_ADDRESS.get(), 7);

        let mut stored_word = EepromVar {
            as_u32: 0xAABB_CCDD,
        };
        assert!(store_eeprom_var(&raw mut stored_word, 9));
        assert_eq!(STORE_EEPROM_VAR.get(), 1);
        assert_eq!(LAST_EEPROM_ADDRESS.get(), 9);
        assert_eq!(LAST_EEPROM_WORD.get(), stored_word.as_u32);

        let batch = [
            EepromVar {
                as_u32: 0x1122_3344,
            },
            EepromVar {
                as_u32: 0x5566_7788,
            },
        ];
        assert_eq!(
            store_eeprom_vars(batch.as_ptr(), 12, batch.len()),
            Some(true)
        );
        assert_eq!(STORE_EEPROM_VARS.get(), 1);
        assert_eq!(LAST_EEPROM_ADDRESS.get(), 12);
        assert_eq!(LAST_EEPROM_WORD.get(), 0x5566_7788);
    });

    let mut without_bulk = populated_table();
    without_bulk.store_eeprom_vars = None;
    with_table(&without_bulk, || unsafe {
        reset_counters();
        let word = EepromVar {
            as_u32: 0xDEAD_BEEF,
        };
        assert_eq!(store_eeprom_vars(&raw const word, 0, 1), None);
        assert_eq!(STORE_EEPROM_VARS.get(), 0);
    });
}

#[test]
fn can_status_loader_copies_firmware_owned_records() {
    with_populated_table(|| unsafe {
        let status = can_get_status_msg_index(3).expect("mock CAN status record");
        assert_eq!(status.id, 17);
        assert_eq!(status.rx_time, 1234);
        assert_eq!(status.rpm, 1500.0);
        assert_eq!(status.current, 4.5);
        assert_eq!(status.duty, 0.25);
    });
}

#[test]
fn absent_can_status_loader_returns_none_without_calling_a_null_slot() {
    let table = empty_table();
    with_table(&table, || unsafe {
        assert!(can_get_status_msg_index(0).is_none());
    });
}

#[test]
fn can_transmit_wrappers_report_optional_slot_presence() {
    with_populated_table(|| unsafe {
        let payload = [1_u8, 2];
        assert_eq!(can_transmit_sid(0x123, payload.as_ptr(), 2), Some(()));
        assert_eq!(can_transmit_eid(0x12_3456, payload.as_ptr(), 2), Some(()));
    });

    let table = empty_table();
    with_table(&table, || unsafe {
        assert_eq!(can_transmit_sid(0x123, core::ptr::null(), 0), None);
        assert_eq!(can_transmit_eid(0x123, core::ptr::null(), 0), None);
    });
}

extern "C" fn stub_get_ppm() -> f32 {
    0.5
}

extern "C" fn stub_get_ppm_age() -> f32 {
    0.25
}

extern "C" fn stub_output_disabled() -> bool {
    true
}

extern "C" fn stub_store_backup() -> bool {
    false
}

extern "C" fn stub_timeout_has_timeout() -> bool {
    true
}

extern "C" fn stub_timeout_secs_since_update() -> f32 {
    1.25
}

#[test]
fn input_and_timeout_wrappers_report_optional_slot_presence() {
    let mut table = empty_table();
    table.get_ppm = Some(stub_get_ppm);
    table.get_ppm_age = Some(stub_get_ppm_age);
    table.app_is_output_disabled = Some(stub_output_disabled);
    table.store_backup_data = Some(stub_store_backup);
    table.timeout_has_timeout = Some(stub_timeout_has_timeout);
    table.timeout_secs_since_update = Some(stub_timeout_secs_since_update);
    with_table(&table, || unsafe {
        assert_eq!(get_ppm(), Some(0.5));
        assert_eq!(get_ppm_age(), Some(0.25));
        assert_eq!(app_is_output_disabled(), Some(true));
        assert_eq!(store_backup_data(), Some(false));
        assert!(timeout_has_timeout());
        assert_eq!(timeout_secs_since_update(), 1.25);
    });

    let table = empty_table();
    with_table(&table, || unsafe {
        assert_eq!(get_ppm(), None);
        assert_eq!(get_ppm_age(), None);
        assert_eq!(app_is_output_disabled(), None);
        assert_eq!(store_backup_data(), None);
    });
}

#[test]
fn gnss_and_remote_loaders_copy_firmware_owned_records() {
    with_populated_table(|| unsafe {
        let gnss = mc_gnss().expect("mock GNSS record");
        assert_eq!(gnss.lat, 40.015);
        assert_eq!(gnss.lon, -105.2705);
        assert_eq!(gnss.last_update, 9876);

        let remote = get_remote_state();
        assert_eq!(remote.js_x, -0.25);
        assert_eq!(remote.js_y, 0.75);
        assert!(remote.bt_c);
        assert!(remote.is_rev);
    });
}

#[test]
fn absent_gnss_loader_returns_none_without_dereferencing_a_null_record() {
    let table = empty_table();
    with_table(&table, || unsafe {
        assert!(mc_gnss().is_none());
    });
}

#[test]
fn app_data_helpers_forward_through_mock_table() {
    with_populated_table(|| unsafe {
        extern "C" fn handler(_: *mut u8, _: u32) {}

        assert!(set_app_data_handler(Some(handler)));
        assert!(LAST_HANDLER_INSTALLED.get());
        assert!(!set_app_data_handler(None));
        assert!(!LAST_HANDLER_INSTALLED.get());

        let mut payload = [1_u8, 2, 3];
        send_app_data(payload.as_mut_ptr(), payload.len() as u32);
        assert_eq!(SEND_APP_DATA.get(), 1);
        assert_eq!(SEND_APP_DATA_LEN.get(), 3);
    });
}

#[test]
fn custom_config_helpers_forward_through_mock_table() {
    // Float Out Boy v1.2.1 registers these callbacks in `src/main.c:2456`, clears them
    // in `src/main.c:2403`, and gets the ABI slots from `vesc_pkg_lib/vesc_c_if.h:549-553`.
    with_populated_table(|| unsafe {
        conf_custom_add_config(custom_config_get, custom_config_set, custom_config_xml);
        assert_eq!(CONF_CUSTOM_ADD_CONFIG.get(), 1);
        assert_eq!(CUSTOM_CONFIG_GET.get(), 1);
        assert_eq!(CUSTOM_CONFIG_SET.get(), 1);
        assert_eq!(CUSTOM_CONFIG_XML.get(), 1);
        assert!(LAST_CUSTOM_CONFIG_DEFAULT.get());

        conf_custom_clear_configs();
        assert_eq!(CONF_CUSTOM_CLEAR_CONFIGS.get(), 1);
    });
}

#[test]
fn system_time_ticks_forwards_through_mock_table() {
    with_populated_table(|| unsafe {
        assert_eq!(system_time_ticks(), Some(42));
        assert_eq!(SYSTEM_TIME_TICKS.get(), 1);
        assert_eq!(SYSTEM_TIME.get(), 0);
    });
}

#[test]
fn system_time_ticks_reports_absence_when_tick_slot_is_null() {
    let mut table = populated_table();
    table.system_time_ticks = None;

    with_table(&table, || {
        reset_counters();
        let ticks = unsafe { system_time_ticks() };

        assert_eq!(ticks, None);
        assert_eq!(SYSTEM_TIME_TICKS.get(), 0);
        assert_eq!(SYSTEM_TIME.get(), 0);
    });
}

#[test]
fn sleep_us_forwards_through_mock_table() {
    with_populated_table(|| unsafe {
        sleep_us(1201);

        assert_eq!(SLEEP_US.get(), 1);
        assert_eq!(LAST_SLEEP_US.get(), 1201);
    });
}

#[test]
#[should_panic(expected = "required VESC_IF slot is unavailable")]
fn missing_required_slot_fails_loudly() {
    let mut table = populated_table();
    table.sleep_us = None;

    with_table(&table, || unsafe {
        sleep_us(1);
    });
}

#[test]
fn thread_set_priority_forwards_through_mock_table() {
    with_populated_table(|| unsafe {
        assert_eq!(thread_set_priority(-1), Some(()));

        assert_eq!(THREAD_SET_PRIORITY.get(), 1);
        assert_eq!(LAST_THREAD_PRIORITY.get(), -1);
    });
}

#[test]
fn thread_set_priority_reports_absence_on_pre_6_06_tables() {
    let mut table = populated_table();
    table.thread_set_priority = None;

    with_table(&table, || unsafe {
        reset_counters();
        assert_eq!(thread_set_priority(-1), None);
        assert_eq!(THREAD_SET_PRIORITY.get(), 0);
    });
}

#[test]
fn field_weakening_override_forwards_through_firmware_7_slot() {
    with_populated_table(|| unsafe {
        assert_eq!(foc_set_fw_override(4.25), Some(()));
        assert_eq!(FOC_SET_FW_OVERRIDE.get(), 1);
        assert_eq!(LAST_FW_OVERRIDE.get(), 4.25);
    });
}

#[test]
fn field_weakening_override_reports_absence_on_pre_7_00_tables() {
    let mut table = populated_table();
    table.foc_set_fw_override = None;

    with_table(&table, || unsafe {
        reset_counters();
        assert_eq!(foc_set_fw_override(4.25), None);
        assert_eq!(FOC_SET_FW_OVERRIDE.get(), 0);
    });
}

#[test]
fn mutex_helpers_forward_through_mock_table() {
    with_populated_table(|| unsafe {
        let mutex = mutex_create().expect("mutex slot present");
        mutex_lock(mutex);
        mutex_unlock(mutex);

        assert_eq!(MUTEX_CREATE.get(), 1);
        assert_eq!(MUTEX_LOCK.get(), 1);
        assert_eq!(MUTEX_UNLOCK.get(), 1);
    });
}

#[test]
fn runtime_motor_helpers_forward_through_mock_table() {
    with_populated_table(|| unsafe {
        assert_eq!(mc_get_rpm(), 3210.0);
        assert_eq!(mc_get_speed(), 12.25);
        assert_eq!(mc_get_tot_current_filtered(), 33.5);
        assert_eq!(mc_get_tot_current_directional_filtered(), -21.25);
        assert_eq!(mc_get_tot_current_in_filtered(), -8.25);
        assert_eq!(mc_get_duty_cycle_now(), -0.42);
        assert_eq!(foc_get_id(), Some(1.5));

        assert_eq!(MC_GET_RPM.get(), 1);
        assert_eq!(MC_GET_SPEED.get(), 1);
        assert_eq!(MC_GET_TOT_CURRENT_FILTERED.get(), 1);
        assert_eq!(MC_GET_TOT_CURRENT_DIRECTIONAL_FILTERED.get(), 1);
        assert_eq!(MC_GET_TOT_CURRENT_IN_FILTERED.get(), 1);
        assert_eq!(MC_GET_DUTY_CYCLE_NOW.get(), 1);
        assert_eq!(FOC_GET_ID.get(), 1);
        assert_eq!(LAST_FOC_ID.get(), 1.5);
    });
}

#[test]
fn foc_get_id_reports_absence_when_the_motor_does_not_expose_it() {
    let mut table = populated_table();
    table.foc_get_id = None;

    with_table(&table, || unsafe {
        assert_eq!(foc_get_id(), None);
        assert_eq!(FOC_GET_ID.get(), 0);
    });
}

#[test]
fn gpio_helpers_forward_through_mock_table() {
    with_populated_table(|| unsafe {
        let pin = VescPin(3);
        let mode = VescPinMode(2);

        assert!(io_set_mode(pin, mode));
        assert!(io_write(pin, 1));
        assert!(io_read(pin));
        assert_eq!(io_read_analog(pin), 0.75);
        assert_eq!(LAST_PIN.get(), 3);
        assert_eq!(LAST_MODE.get(), 2);
        assert_eq!(LAST_LEVEL.get(), 1);
    });
}

#[test]
fn motor_data_helpers_forward_through_mock_table() {
    with_populated_table(|| unsafe {
        assert_eq!(mc_get_distance_abs(), 12.5);
        assert_eq!(mc_temp_fet_filtered(), 44.0);
        assert_eq!(mc_temp_motor_filtered(), 51.5);
        assert_eq!(mc_get_amp_hours(false), 3.2);
        assert_eq!(mc_get_amp_hours_charged(false), 0.8);
        assert_eq!(mc_get_watt_hours(false), 170.0);
        assert_eq!(mc_get_watt_hours_charged(false), 18.5);
        assert_eq!(mc_get_battery_level(core::ptr::null_mut()), 0.72);
        assert_eq!(mc_get_odometer(), 123_456);
        let fault: crate::FaultCode = mc_get_fault();
        assert_eq!(fault.0, 5);
        assert_eq!(mc_get_input_voltage_filtered(), 84.2);
        assert_eq!(MC_GET_DISTANCE_ABS.get(), 1);
        assert_eq!(MC_TEMP_FET_FILTERED.get(), 1);
        assert_eq!(MC_TEMP_MOTOR_FILTERED.get(), 1);
        assert_eq!(MC_GET_AMP_HOURS.get(), 1);
        assert_eq!(MC_GET_AMP_HOURS_CHARGED.get(), 1);
        assert_eq!(MC_GET_WATT_HOURS.get(), 1);
        assert_eq!(MC_GET_WATT_HOURS_CHARGED.get(), 1);
        assert_eq!(MC_GET_BATTERY_LEVEL.get(), 1);
        assert_eq!(MC_GET_ODOMETER.get(), 1);
        assert_eq!(MC_GET_FAULT.get(), 1);
        assert_eq!(MC_GET_INPUT_VOLTAGE_FILTERED.get(), 1);
    });
}

#[test]
fn generated_vesc_if_inventory_matches_pinned_upstream_header() {
    assert_eq!(
        VescIfAbi::SOURCE_REPOSITORY,
        "https://github.com/vedderb/bldc"
    );
    assert_eq!(
        VescIfAbi::SOURCE_COMMIT,
        "0fc12dab64f2c06c2801bfdebf61256b0989ee06"
    );
    assert_eq!(VescIfAbi::SOURCE_HEADER, "lispBM/c_libs/vesc_c_if.h");
    assert_eq!(c_vesc_if::FIELD_COUNT, 255);
    assert_eq!(VescIfAbi::FIELD_COUNT, c_vesc_if::FIELD_COUNT);

    assert_eq!(c_vesc_if::ALL_SLOTS[0].name(), "lbm_add_extension");
    assert_eq!(c_vesc_if::ALL_SLOTS[0].slot_index(), 0);
    assert_eq!(c_vesc_if::ALL_SLOTS[0].vesc32_byte_offset(), 0);
    assert_eq!(c_vesc_if::ALL_SLOTS[0].header_line(), 325);
    assert_eq!(c_vesc_if::ALL_SLOTS[148].name(), "send_app_data");
    assert_eq!(c_vesc_if::ALL_SLOTS[149].name(), "set_app_data_handler");
    assert_eq!(c_vesc_if::ALL_SLOTS[92].name(), "mc_get_fault");
    assert_eq!(c_vesc_if::ALL_SLOTS[238].name(), "system_time_ticks");
    assert_eq!(c_vesc_if::ALL_SLOTS[252].name(), "shutdown_disable");
    assert_eq!(c_vesc_if::ALL_SLOTS[252].header_line(), 671);
    assert_eq!(c_vesc_if::ALL_SLOTS[253].name(), "foc_set_fw_override");
    assert_eq!(c_vesc_if::ALL_SLOTS[253].header_line(), 674);
    assert_eq!(c_vesc_if::ALL_SLOTS[253].vesc32_byte_offset(), 253 * 4);
    assert_eq!(c_vesc_if::ALL_SLOTS[254].name(), "store_eeprom_vars");
    assert_eq!(c_vesc_if::ALL_SLOTS[254].header_line(), 677);
    assert_eq!(c_vesc_if::ALL_SLOTS[254].vesc32_byte_offset(), 254 * 4);
}

#[test]
fn public_vesc_if_slots_are_projected_from_generated_inventory() {
    for slot in VescIfAbi::ALL_SLOTS {
        let generated = c_vesc_if::ALL_SLOTS
            .iter()
            .find(|generated| generated.name() == slot.name())
            .expect("used slot must exist in generated upstream inventory");

        assert_eq!(generated.slot_index(), slot.slot_index());
        assert_eq!(generated.vesc32_byte_offset(), slot.vesc32_byte_offset());
    }
}

#[test]
fn vesc_if_abi_gpio_offsets_match_struct_layout() {
    let pointer_size = core::mem::size_of::<usize>();
    let host = |slot: VescIfSlot| {
        VescIfAbi::ALL_ENTRIES[..slot.slot_index()]
            .iter()
            .fold(0, |offset, entry| {
                let field_size = if entry.is_callable() { pointer_size } else { 4 };
                let aligned = (offset + field_size - 1) & !(field_size - 1);
                aligned + field_size
            })
    };

    assert_eq!(
        host(VescIfAbi::IO_SET_MODE),
        core::mem::offset_of!(VescIf, io_set_mode)
    );
    assert_eq!(
        host(VescIfAbi::IO_WRITE),
        core::mem::offset_of!(VescIf, io_write)
    );
    assert_eq!(
        host(VescIfAbi::IO_READ),
        core::mem::offset_of!(VescIf, io_read)
    );
    assert_eq!(
        host(VescIfAbi::IO_READ_ANALOG),
        core::mem::offset_of!(VescIf, io_read_analog)
    );
}

#[test]
fn vesc_if_abi_custom_config_offsets_match_struct_layout() {
    // Refloat v1.2.1 uses `src/main.c:2456` and `src/main.c:2403`; the matching
    // ABI slots are declared in `vesc_pkg_lib/vesc_c_if.h:549-553`.
    let pointer_size = core::mem::size_of::<usize>();
    let host = |slot: VescIfSlot| {
        VescIfAbi::ALL_ENTRIES[..slot.slot_index()]
            .iter()
            .fold(0, |offset, entry| {
                let field_size = if entry.is_callable() { pointer_size } else { 4 };
                let aligned = (offset + field_size - 1) & !(field_size - 1);
                aligned + field_size
            })
    };

    assert_eq!(
        host(VescIfAbi::CONF_CUSTOM_ADD_CONFIG),
        core::mem::offset_of!(VescIf, conf_custom_add_config)
    );
    assert_eq!(
        host(VescIfAbi::CONF_CUSTOM_CLEAR_CONFIGS),
        core::mem::offset_of!(VescIf, conf_custom_clear_configs)
    );
}

#[test]
fn vesc_if_abi_motor_data_offsets_match_struct_layout() {
    let pointer_size = core::mem::size_of::<usize>();
    let host = |slot: VescIfSlot| {
        VescIfAbi::ALL_ENTRIES[..slot.slot_index()]
            .iter()
            .fold(0, |offset, entry| {
                let field_size = if entry.is_callable() { pointer_size } else { 4 };
                let aligned = (offset + field_size - 1) & !(field_size - 1);
                aligned + field_size
            })
    };

    assert_eq!(
        host(VescIfAbi::MC_GET_AMP_HOURS),
        core::mem::offset_of!(VescIf, mc_get_amp_hours)
    );
    assert_eq!(
        host(VescIfAbi::MC_GET_AMP_HOURS_CHARGED),
        core::mem::offset_of!(VescIf, mc_get_amp_hours_charged)
    );
    assert_eq!(
        host(VescIfAbi::MC_GET_WATT_HOURS),
        core::mem::offset_of!(VescIf, mc_get_watt_hours)
    );
    assert_eq!(
        host(VescIfAbi::MC_GET_WATT_HOURS_CHARGED),
        core::mem::offset_of!(VescIf, mc_get_watt_hours_charged)
    );
    assert_eq!(
        host(VescIfAbi::MC_GET_DISTANCE_ABS),
        core::mem::offset_of!(VescIf, mc_get_distance_abs)
    );
    assert_eq!(
        host(VescIfAbi::MC_TEMP_FET_FILTERED),
        core::mem::offset_of!(VescIf, mc_temp_fet_filtered)
    );
    assert_eq!(
        host(VescIfAbi::MC_TEMP_MOTOR_FILTERED),
        core::mem::offset_of!(VescIf, mc_temp_motor_filtered)
    );
    assert_eq!(
        host(VescIfAbi::MC_GET_BATTERY_LEVEL),
        core::mem::offset_of!(VescIf, mc_get_battery_level)
    );
    assert_eq!(
        host(VescIfAbi::MC_GET_ODOMETER),
        core::mem::offset_of!(VescIf, mc_get_odometer)
    );
    assert_eq!(
        host(VescIfAbi::MC_GET_FAULT),
        core::mem::offset_of!(VescIf, mc_get_fault)
    );
    assert_eq!(
        host(VescIfAbi::MC_GET_INPUT_VOLTAGE_FILTERED),
        core::mem::offset_of!(VescIf, mc_get_input_voltage_filtered)
    );
}
