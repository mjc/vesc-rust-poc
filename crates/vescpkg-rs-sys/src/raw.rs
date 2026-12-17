use crate::{AppDataHandler, ExtensionHandler, LbmValue, VescIfAbi, VescIfPresence, c_vesc_if};
use core::ffi::{c_char, c_int, c_uchar, c_uint, c_void};

/// Bindgen-generated `lbm_flat_value_t` layout.
pub type LbmFlatValue = crate::bindgen::lbm_flat_value_t;
/// Bindgen-generated `lbm_array_header_t` layout.
pub type LbmArrayHeader = crate::bindgen::lbm_array_header_t;
/// Bindgen-generated `eeprom_var` layout.
pub type EepromVar = crate::bindgen::eeprom_var;
/// Bindgen-generated `can_status_msg` layout.
pub type CanStatusMsg = crate::bindgen::can_status_msg;
/// Bindgen-generated `can_status_msg_2` layout.
pub type CanStatusMsg2 = crate::bindgen::can_status_msg_2;
/// Bindgen-generated `can_status_msg_3` layout.
pub type CanStatusMsg3 = crate::bindgen::can_status_msg_3;
/// Bindgen-generated `can_status_msg_4` layout.
pub type CanStatusMsg4 = crate::bindgen::can_status_msg_4;
/// Bindgen-generated `can_status_msg_5` layout.
pub type CanStatusMsg5 = crate::bindgen::can_status_msg_5;
/// Bindgen-generated `can_status_msg_6` layout.
pub type CanStatusMsg6 = crate::bindgen::can_status_msg_6;
/// Bindgen-generated `gnss_data` layout.
pub type GnssData = crate::bindgen::gnss_data;
/// Bindgen-generated `ATTITUDE_INFO` layout.
pub type AttitudeInfo = crate::bindgen::ATTITUDE_INFO;
/// Bindgen-generated `remote_state` layout.
pub type RemoteState = crate::bindgen::remote_state;
/// Bindgen-generated `PACKET_STATE_t` layout.
pub type PacketState = crate::bindgen::PACKET_STATE_t;

/// VESC CAN receive callback ABI.
pub type CanReceiverCallback = unsafe extern "C" fn(u32, *mut u8, u8) -> bool;
type PacketSendCallback = unsafe extern "C" fn(*mut c_uchar, c_uint);
type PacketProcessCallback = unsafe extern "C" fn(*mut c_uchar, c_uint);
type ReplyCallback = unsafe extern "C" fn(*mut c_uchar, c_uint);
type TerminalCallback = unsafe extern "C" fn(c_int, *mut *const c_char);
type EncoderReadCallback = unsafe extern "C" fn() -> f32;
type EncoderFaultCallback = unsafe extern "C" fn() -> bool;
type EncoderInfoCallback = unsafe extern "C" fn() -> *mut c_char;
type PwmCallback = unsafe extern "C" fn();

/// Maximum packet payload length from the pinned VESC header.
pub const PACKET_MAX_PL_LEN: usize = 512;
/// Packet framing buffer length from the pinned VESC header.
pub const PACKET_BUFFER_LEN: usize = PACKET_MAX_PL_LEN + 8;
#[cfg(all(target_arch = "arm", not(test)))]
const _: () = {
    assert!(core::mem::size_of::<LbmFlatValue>() == 12);
    assert!(core::mem::offset_of!(LbmFlatValue, buf_size) == 4);
    assert!(core::mem::offset_of!(LbmFlatValue, buf_pos) == 8);
    assert!(core::mem::size_of::<LbmArrayHeader>() == 8);
    assert!(core::mem::offset_of!(LbmArrayHeader, data) == 4);
    assert!(core::mem::size_of::<PacketState>() == 1060);
    assert!(core::mem::offset_of!(PacketState, rx_read_ptr) == 8);
    assert!(core::mem::offset_of!(PacketState, rx_buffer) == 20);
    assert!(core::mem::offset_of!(PacketState, tx_buffer) == 540);
};

/// Refloat/VESC Tool custom-config serializer callback.
///
/// Float Out Boy `v1.2.1` passes `get_cfg` to `conf_custom_add_config` in
/// `src/main.c:2456`; the callback is declared in
/// `vesc_pkg_lib/vesc_c_if.h:549-550`.
pub type CustomConfigGet = unsafe extern "C" fn(*mut u8, bool) -> c_int;
/// Float Out Boy/VESC Tool custom-config deserializer callback.
///
/// Float Out Boy `v1.2.1` passes `set_cfg` to `conf_custom_add_config` in
/// `src/main.c:2456`; the callback is declared in
/// `vesc_pkg_lib/vesc_c_if.h:551`.
pub type CustomConfigSet = unsafe extern "C" fn(*mut u8) -> bool;
/// Float Out Boy/VESC Tool custom-config XML callback.
///
/// Float Out Boy `v1.2.1` passes `get_cfg_xml` to `conf_custom_add_config` in
/// `src/main.c:2456`; the callback is declared in
/// `vesc_pkg_lib/vesc_c_if.h:552`.
pub type CustomConfigXml = unsafe extern "C" fn(*mut *mut u8) -> c_int;
/// Float Out Boy/VESC IMU read callback.
///
/// Float Out Boy `v1.2.1` registers `imu_ref_callback` with this slot at
/// `src/main.c:2455`; the callback itself updates the balance filter at
/// `src/main.c:760-764`.
pub type ImuReadCallback = unsafe extern "C" fn(*mut f32, *mut f32, *mut f32, f32);

/// Raw firmware function table generated from the pinned VESC package header.
///
/// This alias deliberately keeps bindgen's names private to the sys crate while
/// making the C header the single source of field order and signatures.
pub type VescIf = crate::bindgen::vesc_c_if;

#[expect(
    clippy::type_complexity,
    non_snake_case,
    reason = "generated slot names preserve the C ABI surface"
)]
mod generated_slots {
    use crate::bindgen::{
        ATTITUDE_INFO, CFG_PARAM, HW_TYPE, PACKET_STATE_t, VESC_PIN, VESC_PIN_MODE, can_status_msg,
        can_status_msg_2, can_status_msg_3, can_status_msg_4, can_status_msg_5, can_status_msg_6,
        eeprom_var, gnss_data, lbm_cid, lbm_flat_value_t, lbm_int, lbm_uint, lbm_value, lib_mutex,
        lib_semaphore, lib_thread, load_extension_fptr, mc_fault_code, remote_state, systime_t,
    };

    include!(concat!(env!("OUT_DIR"), "/raw_slots.rs"));
}

pub use generated_slots::*;

impl VescIf {
    /// Inspect this host-side table without exposing its raw fields.
    #[must_use]
    pub fn presence(&self) -> VescIfPresence {
        crate::c_vesc_if::presence(self)
    }
}

#[cfg(target_pointer_width = "32")]
const _: () = {
    assert!(core::mem::size_of::<VescIf>() == VescIfAbi::FIELD_COUNT * 4);
    assert!(
        core::mem::offset_of!(VescIf, lbm_enc_sym_nil)
            == VescIfAbi::LBM_ENC_SYM_NIL.vesc32_byte_offset()
    );
    assert!(
        core::mem::offset_of!(VescIf, shutdown_disable)
            == VescIfAbi::SHUTDOWN_DISABLE.vesc32_byte_offset()
    );
};

/// Inspect a 32-bit target `VESC_IF` table while bounding reads to
/// `available_slots` contiguous `u32` ABI words.
///
/// # Safety
///
/// When `available_slots > 0`, `base` must be the 4-byte-aligned address of at
/// least `available_slots.min(VescIfAbi::FIELD_COUNT)` contiguous readable
/// 32-bit ABI words whose provenance has been exposed (or valid mapped target
/// memory on a 32-bit VESC target).
#[must_use]
pub unsafe fn vesc_if_presence_from(base: usize, available_slots: usize) -> VescIfPresence {
    let slot_count = core::cmp::min(available_slots, VescIfAbi::FIELD_COUNT);
    if slot_count == 0 {
        return VescIfPresence::empty();
    }
    let ptr = core::ptr::with_exposed_provenance::<u32>(base);
    // SAFETY: caller guarantees `ptr` is 4-byte aligned and valid for `slot_count` readable `u32` words.
    let words = unsafe { core::slice::from_raw_parts(ptr, slot_count) };
    VescIfPresence::from_words(words)
}

/// Inspect the live firmware `VESC_IF` table for slot presence.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid and cover
/// [`VescIfAbi::FIELD_COUNT`] 32-bit ABI slots.
#[cfg(all(target_arch = "arm", not(test)))]
#[must_use]
pub unsafe fn vesc_if_presence() -> VescIfPresence {
    // SAFETY: caller guarantees the firmware table at `VescIfAbi::BASE_ADDR` covers `FIELD_COUNT` slots.
    unsafe { vesc_if_presence_from(VescIfAbi::BASE_ADDR.0, VescIfAbi::FIELD_COUNT) }
}

#[cfg(not(all(target_arch = "arm", not(test))))]
#[expect(
    clippy::inline_always,
    reason = "host and test table lookup should inline into each slot wrapper"
)]
#[inline(always)]
unsafe fn vesc_if() -> *const VescIf {
    #[cfg(test)]
    if let Some(table) = crate::test_support::current_table() {
        return table;
    }
    core::ptr::with_exposed_provenance::<VescIf>(VescIfAbi::BASE_ADDR.0)
}

#[cfg(all(target_arch = "arm", not(test)))]
#[expect(
    clippy::inline_always,
    reason = "ARM Thumb slot loads must inline to a single ldr instruction"
)]
#[inline(always)]
unsafe fn load_vesc_if_word_from<const OFFSET: usize>(vesc_if: usize) -> usize {
    let word: usize;
    // SAFETY: caller guarantees `vesc_if + OFFSET` points to a readable 32-bit word in `VESC_IF`.
    unsafe {
        core::arch::asm!(
            "ldr {word}, [{vesc_if}, #{offset}]",
            vesc_if = in(reg) vesc_if,
            word = out(reg) word,
            offset = const OFFSET,
            options(pure, readonly, nostack, preserves_flags),
        );
    }
    word
}

#[cfg(all(target_arch = "arm", not(test)))]
#[cold]
#[inline(never)]
fn halt_missing_required_slot() -> ! {
    loop {
        core::hint::spin_loop();
    }
}

#[expect(
    clippy::inline_always,
    reason = "startup extension loader inlines directly into the entry path"
)]
#[inline(always)]
unsafe fn resolve_lbm_add_extension_from(
    vesc_if_base: usize,
) -> unsafe extern "C" fn(*mut c_char, crate::bindgen::extension_fptr) -> bool {
    let resolved: crate::bindgen::load_extension_fptr = if vesc_if_base == VescIfAbi::BASE_ADDR.0 {
        // SAFETY: caller guarantees the firmware `VESC_IF` table is valid.
        unsafe { generated_slots::resolve_lbm_add_extension() }
    } else {
        #[cfg(all(target_arch = "arm", not(test)))]
        {
            // SAFETY: caller guarantees `vesc_if_base` points to a readable `VescIf` table.
            let address = unsafe {
                load_vesc_if_word_from::<{ core::mem::offset_of!(VescIf, lbm_add_extension) }>(
                    vesc_if_base,
                )
            };
            // SAFETY: the 32-bit target ABI table word matches `load_extension_fptr` layout.
            unsafe { core::mem::transmute::<usize, crate::bindgen::load_extension_fptr>(address) }
        }
        #[cfg(not(all(target_arch = "arm", not(test))))]
        {
            let table = core::ptr::with_exposed_provenance::<VescIf>(vesc_if_base);
            // SAFETY: `table` points to an initialized `VescIf` table for this read.
            unsafe { (*table).lbm_add_extension }
        }
    };

    expect_required_slot(resolved)
}

#[expect(
    clippy::inline_always,
    reason = "required-slot unwrap must inline cleanly on ARM Thumb-2"
)]
#[cfg_attr(
    all(not(test), not(target_arch = "arm")),
    expect(
        clippy::expect_used,
        reason = "host and test builds trap missing required VESC_IF slots with expect"
    )
)]
#[inline(always)]
fn expect_required_slot<F>(resolved: Option<F>) -> F {
    #[cfg(all(target_arch = "arm", not(test)))]
    let Some(func) = resolved else {
        halt_missing_required_slot();
    };
    #[cfg(not(all(target_arch = "arm", not(test))))]
    let func = resolved.expect("required VESC_IF slot is unavailable");
    func
}

macro_rules! call_required {
    ($resolver:ident $(, $arg:expr)* $(,)?) => {{
        // SAFETY: caller guarantees the firmware `VESC_IF` table is valid.
        let func = expect_required_slot(unsafe { generated_slots::$resolver() });
        // SAFETY: `func` comes directly from bindgen's `vesc_c_if` slot signature
        // and the caller upholds all call preconditions.
        unsafe { func($($arg),*) }
    }};
}

macro_rules! call_optional {
    ($resolver:ident $(, $arg:expr)* $(,)?) => {{
        // SAFETY: caller guarantees the firmware `VESC_IF` table is valid.
        let resolved = unsafe { generated_slots::$resolver() };
        resolved.map(|func| {
            // SAFETY: `func` was verified non-null and comes directly from bindgen's
            // `vesc_c_if` slot signature; caller upholds all call preconditions.
            unsafe { func($($arg),*) }
        })
    }};
}

macro_rules! scalar_lbm_symbol {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        ///
        /// # Safety
        ///
        /// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
        #[must_use]
        pub unsafe fn $name() -> LbmValue {
            #[cfg(all(target_arch = "arm", not(test)))]
            let raw = {
                // SAFETY: caller guarantees `VESC_IF` at `VescIfAbi::BASE_ADDR` is valid.
                let word = unsafe {
                    load_vesc_if_word_from::<{ core::mem::offset_of!(VescIf, $name) }>(
                        VescIfAbi::BASE_ADDR.0,
                    )
                };
                u32::try_from(word).unwrap_or(0)
            };
            #[cfg(not(all(target_arch = "arm", not(test))))]
            let raw = {
                // SAFETY: caller guarantees the active host or test `VESC_IF` table is valid.
                let table = unsafe { vesc_if() };
                // SAFETY: `table` points to an initialized `VescIf` table for this read.
                unsafe { (*table).$name }
            };
            LbmValue(raw)
        }
    };
}

/// Forward a NUL-terminated message through the firmware's `%s` formatter.
///
/// The wrapper never treats message bytes as a format string.
///
/// # Safety
///
/// `message` must point to a readable, NUL-terminated C string for the duration
/// of the firmware call.
#[must_use]
pub unsafe fn printf_data(message: *const c_char) -> Option<()> {
    // SAFETY: caller guarantees the firmware `VESC_IF` table is valid.
    let printf = unsafe { generated_slots::resolve_printf() }?;
    // SAFETY: `printf` is a non-null firmware slot and `message` is a valid NUL-terminated C string.
    unsafe {
        printf(c"%s".as_ptr(), message);
    }
    Some(())
}

/// # Safety
///
/// `name` must point to a valid, NUL-terminated extension name and
/// `handler` must use the firmware `LispBM` extension ABI.
#[must_use]
pub unsafe fn lbm_add_extension(name: *const c_char, handler: ExtensionHandler) -> bool {
    let base = u32::try_from(VescIfAbi::BASE_ADDR.0).unwrap_or(0);
    // SAFETY: `base` is `VescIfAbi::BASE_ADDR` and caller upholds `name`/`handler` preconditions.
    unsafe { lbm_add_extension_with_table_base(base, name, handler) }
}

/// # Safety
///
/// `vesc_if_base` must be the firmware VESC function table address and
/// `name`/`handler` must satisfy the same requirements as
/// [`lbm_add_extension`].
#[must_use]
#[expect(
    clippy::inline_always,
    reason = "startup extension registration inlines directly into the entry path"
)]
#[inline(always)]
pub unsafe fn lbm_add_extension_with_table_base(
    vesc_if_base: u32,
    name: *const c_char,
    handler: ExtensionHandler,
) -> bool {
    let base = usize::try_from(vesc_if_base).unwrap_or(0);
    // SAFETY: caller guarantees `vesc_if_base` is the live firmware `VESC_IF` base address.
    let add_extension = unsafe { resolve_lbm_add_extension_from(base) };
    // SAFETY: `name` is a valid NUL-terminated C string and `handler` matches the firmware ABI.
    unsafe { add_extension(name.cast_mut(), Some(handler)) }
}

/// # Safety
///
/// `value` must be a `LispBM` value supplied by the firmware.
#[must_use]
pub unsafe fn lbm_dec_as_float(value: LbmValue) -> f32 {
    call_required!(resolve_lbm_dec_as_float, value.0)
}

/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_enc_float(value: f32) -> LbmValue {
    LbmValue(call_required!(resolve_lbm_enc_float, value))
}

/// # Safety
///
/// `value` must be a `LispBM` value supplied by the firmware.
#[must_use]
pub unsafe fn lbm_dec_as_u32(value: LbmValue) -> u32 {
    call_required!(resolve_lbm_dec_as_u32, value.0)
}

/// # Safety
///
/// `value` must be a `LispBM` value supplied by the firmware.
#[must_use]
pub unsafe fn lbm_dec_as_i32(value: LbmValue) -> i32 {
    call_required!(resolve_lbm_dec_as_i32, value.0)
}

/// # Safety
///
/// `value` must be a `LispBM` character value supplied by the firmware.
#[must_use]
pub unsafe fn lbm_dec_char(value: LbmValue) -> u8 {
    call_required!(resolve_lbm_dec_char, value.0)
}

/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_enc_i(value: i32) -> LbmValue {
    LbmValue(call_required!(resolve_lbm_enc_i, value))
}

/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_enc_char(value: u8) -> LbmValue {
    LbmValue(call_required!(resolve_lbm_enc_char, value))
}

/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_enc_u32(value: u32) -> LbmValue {
    LbmValue(call_required!(resolve_lbm_enc_u32, value))
}

/// # Safety
///
/// `value` must be a `LispBM` string/byte-array value whose firmware-owned
/// storage remains valid for the duration of the call.
#[must_use]
pub unsafe fn lbm_dec_str(value: LbmValue) -> *mut c_char {
    call_required!(resolve_lbm_dec_str, value.0)
}

/// # Safety
///
/// `value` must be a `LispBM` value supplied by the firmware.
#[must_use]
pub unsafe fn lbm_is_number(value: LbmValue) -> bool {
    call_required!(resolve_lbm_is_number, value.0)
}

/// # Safety
///
/// `value` must be a `LispBM` value supplied by the firmware.
#[must_use]
pub unsafe fn lbm_is_char(value: LbmValue) -> bool {
    call_required!(resolve_lbm_is_char, value.0)
}

/// # Safety
///
/// `value` must be a `LispBM` value supplied by the firmware.
#[must_use]
pub unsafe fn lbm_is_symbol(value: LbmValue) -> bool {
    call_required!(resolve_lbm_is_symbol, value.0)
}

/// # Safety
///
/// `value` must be a `LispBM` value supplied by the firmware.
#[must_use]
pub unsafe fn lbm_is_cons(value: LbmValue) -> bool {
    call_required!(resolve_lbm_is_cons, value.0)
}

/// # Safety
///
/// `value` must be a `LispBM` value supplied by the firmware.
#[must_use]
pub unsafe fn lbm_is_byte_array(value: LbmValue) -> bool {
    call_required!(resolve_lbm_is_byte_array, value.0)
}

/// Allocate a `LispBM` byte array through the firmware allocator.
///
/// # Safety
///
/// `value` must be valid for one writable [`LbmValue`], and the firmware
/// function table must remain valid for the duration of the call.
#[must_use]
pub unsafe fn lbm_create_byte_array(value: *mut LbmValue, len: u32) -> bool {
    call_required!(resolve_lbm_create_byte_array, value.cast(), len)
}

/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_cons(car: LbmValue, cdr: LbmValue) -> LbmValue {
    LbmValue(call_required!(resolve_lbm_cons, car.0, cdr.0))
}

/// # Safety
///
/// `value` must be a `LispBM` cons cell supplied by the firmware.
#[must_use]
pub unsafe fn lbm_car(value: LbmValue) -> LbmValue {
    LbmValue(call_required!(resolve_lbm_car, value.0))
}

/// # Safety
///
/// `value` must be a `LispBM` cons cell supplied by the firmware.
#[must_use]
pub unsafe fn lbm_cdr(value: LbmValue) -> LbmValue {
    LbmValue(call_required!(resolve_lbm_cdr, value.0))
}

/// # Safety
///
/// `value` must be a mutable `LispBM` list owned by the current evaluation.
#[must_use]
pub unsafe fn lbm_list_destructive_reverse(value: LbmValue) -> LbmValue {
    LbmValue(call_required!(
        resolve_lbm_list_destructive_reverse,
        value.0
    ))
}

/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_enc_sym(symbol: u32) -> LbmValue {
    LbmValue(call_required!(resolve_lbm_enc_sym, symbol))
}

/// # Safety
///
/// `value` must be a `LispBM` symbol supplied by the firmware.
#[must_use]
pub unsafe fn lbm_dec_sym(value: LbmValue) -> u32 {
    call_required!(resolve_lbm_dec_sym, value.0)
}

/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_send_message(context: u32, message: LbmValue) -> c_int {
    call_required!(resolve_lbm_send_message, context, message.0)
}

/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_get_current_cid() -> u32 {
    call_required!(resolve_lbm_get_current_cid)
}

/// # Safety
///
/// The current callback must be running in a blockable `LispBM` extension context.
pub unsafe fn lbm_block_ctx_from_extension() {
    call_required!(resolve_lbm_block_ctx_from_extension);
}

/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must remain valid.
#[must_use]
pub unsafe fn lbm_unblock_ctx_unboxed(context: u32, value: LbmValue) -> Option<bool> {
    call_optional!(resolve_lbm_unblock_ctx_unboxed, context, value.0)
}

/// Start an optional firmware 6.05 flat-value buffer.
///
/// # Safety
///
/// `value` must point to writable storage for one [`LbmFlatValue`].
#[must_use]
pub unsafe fn lbm_start_flatten(value: *mut LbmFlatValue, buffer_size: usize) -> Option<bool> {
    call_optional!(resolve_lbm_start_flatten, value, buffer_size)
}

/// Finish an optional firmware 6.05 flat-value buffer.
///
/// # Safety
///
/// `value` must be a buffer previously initialized by [`lbm_start_flatten`].
#[must_use]
pub unsafe fn lbm_finish_flatten(value: *mut LbmFlatValue) -> Option<bool> {
    call_optional!(resolve_lbm_finish_flatten, value)
}

macro_rules! flat_value_bool_call {
    ($name:ident, $resolver:ident, $($arg:ident : $ty:ty),* $(,)?) => {
        /// Call an optional firmware 6.05 flat-value constructor.
        ///
        /// # Safety
        ///
        /// `value` must be a live buffer initialized by [`lbm_start_flatten`] and
        /// each argument must remain valid for the duration of the call.
        #[must_use]
        pub unsafe fn $name(value: *mut LbmFlatValue, $($arg: $ty),*) -> Option<bool> {
            call_optional!($resolver, value $(, $arg)*)
        }
    };
}

flat_value_bool_call!(f_i64, resolve_f_i64, number: i64);
flat_value_bool_call!(f_u64, resolve_f_u64, number: u64);
flat_value_bool_call!(f_lbm_array, resolve_f_lbm_array, count: u32, data: *mut u8);
flat_value_bool_call!(f_sym, resolve_f_sym, symbol: u32);
flat_value_bool_call!(f_b, resolve_f_b, byte: u8);
flat_value_bool_call!(f_i32, resolve_f_i32, number: i32);
flat_value_bool_call!(f_i, resolve_f_i, integer: i32);
flat_value_bool_call!(f_u32, resolve_f_u32, number: u32);
flat_value_bool_call!(f_float, resolve_f_float, number: f32);

/// Append a cons marker to an optional firmware 6.05 flat value.
///
/// # Safety
///
/// `value` must be a live buffer initialized by [`lbm_start_flatten`].
#[must_use]
pub unsafe fn f_cons(value: *mut LbmFlatValue) -> Option<bool> {
    call_optional!(resolve_f_cons, value)
}

/// Unblock a context with an optional firmware 6.05 flat value.
///
/// # Safety
///
/// `value` must be a finished buffer initialized by [`lbm_start_flatten`].
#[must_use]
pub unsafe fn lbm_unblock_ctx(context: u32, value: *mut LbmFlatValue) -> Option<bool> {
    call_optional!(resolve_lbm_unblock_ctx, context, value)
}

scalar_lbm_symbol!(lbm_enc_sym_nil, "Read the firmware `nil` symbol constant.");
scalar_lbm_symbol!(
    lbm_enc_sym_true,
    "Read the firmware `true` symbol constant."
);
scalar_lbm_symbol!(
    lbm_enc_sym_terror,
    "Read the firmware `terror` symbol constant."
);
scalar_lbm_symbol!(
    lbm_enc_sym_eerror,
    "Read the firmware `eerror` symbol constant."
);
scalar_lbm_symbol!(
    lbm_enc_sym_merror,
    "Read the firmware `merror` symbol constant."
);

/// Set the `LispBM` error reason string.
///
/// # Safety
///
/// The VESC function table must be valid, and `reason` must point to a valid
/// writable NUL-terminated C string.
pub unsafe fn lbm_set_error_reason(reason: *mut c_char) -> c_int {
    call_required!(resolve_lbm_set_error_reason, reason)
}

/// Pause `LispBM` evaluation while retaining the requested free-cell budget.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn lbm_pause_eval_with_gc(num_free: u32) {
    call_required!(resolve_lbm_pause_eval_with_gc, num_free);
}

/// Continue a previously paused `LispBM` evaluation.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn lbm_continue_eval() {
    call_required!(resolve_lbm_continue_eval);
}

/// Return whether `LispBM` evaluation is paused.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_eval_is_paused() -> bool {
    call_required!(resolve_lbm_eval_is_paused)
}

/// Add a constant `LispBM` symbol and write its numeric identifier.
///
/// # Safety
///
/// The VESC function table must be valid, `name` must point to a valid
/// NUL-terminated C string, and `symbol` must be writable for one `u32`.
pub unsafe fn lbm_add_symbol_const(name: *const c_char, symbol: *mut u32) -> c_int {
    call_required!(resolve_lbm_add_symbol_const, name, symbol)
}

/// Look up a `LispBM` symbol by name and write its numeric identifier.
///
/// # Safety
///
/// The VESC function table must be valid, `name` must point to a valid
/// NUL-terminated C string, and `symbol` must be writable for one `u32`.
pub unsafe fn lbm_get_symbol_by_name(name: *const c_char, symbol: *mut u32) -> c_int {
    call_required!(resolve_lbm_get_symbol_by_name, name, symbol)
}

/// Encode an unsigned `LispBM` integer.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_enc_u(value: u32) -> LbmValue {
    LbmValue(call_required!(resolve_lbm_enc_u, value))
}

/// Encode a signed 32-bit `LispBM` integer.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_enc_i32(value: i32) -> LbmValue {
    LbmValue(call_required!(resolve_lbm_enc_i32, value))
}

/// Test whether a `LispBM` symbol is `nil`.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_is_symbol_nil(symbol: u32) -> bool {
    call_required!(resolve_lbm_is_symbol_nil, symbol)
}

/// Test whether a `LispBM` symbol is `true`.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn lbm_is_symbol_true(symbol: u32) -> bool {
    call_required!(resolve_lbm_is_symbol_true, symbol)
}

/// Read one firmware EEPROM word.
///
/// # Safety
///
/// The VESC function table must be valid, and `word` must point to writable
/// storage for one [`EepromVar`].
#[must_use]
pub unsafe fn read_eeprom_var(word: *mut EepromVar, address: c_int) -> bool {
    call_required!(resolve_read_eeprom_var, word, address)
}

/// Store one firmware EEPROM word.
///
/// # Safety
///
/// The VESC function table must be valid, and `word` must point to readable
/// storage for one [`EepromVar`].
#[must_use]
pub unsafe fn store_eeprom_var(word: *mut EepromVar, address: c_int) -> bool {
    call_required!(resolve_store_eeprom_var, word, address)
}

/// Store contiguous custom EEPROM words in one firmware maintenance cycle
/// when the provisional bulk extension slot (`mjc/bldc#31`) is present.
///
/// Provisional ABI: `store_eeprom_vars` tracks an unmerged upstream extension
/// whose final `vesc_c_if` slot position is subject to change before merge.
/// Returns `None` when the firmware leaves the slot null (including unmodified
/// VESC 7.00).
///
/// # Safety
///
/// The VESC function table must be valid, and `values` must point to at least
/// `count` readable [`EepromVar`] elements.
#[must_use]
pub unsafe fn store_eeprom_vars(
    values: *const EepromVar,
    start_address: c_int,
    count: usize,
) -> Option<bool> {
    call_optional!(resolve_store_eeprom_vars, values, start_address, count)
}

/// Read a byte range from firmware NVM when the optional slot is present.
///
/// # Safety
///
/// `buffer` must be valid for `len` writable bytes, and the firmware function
/// table must remain valid for the duration of the call.
#[must_use]
pub unsafe fn read_nvm(buffer: *mut u8, len: c_uint, address: c_uint) -> Option<bool> {
    call_optional!(resolve_read_nvm, buffer, len, address)
}

/// Write a byte range to firmware NVM when the optional slot is present.
///
/// # Safety
///
/// `buffer` must be valid for `len` readable bytes, and the firmware function
/// table must remain valid for the duration of the call.
#[must_use]
pub unsafe fn write_nvm(buffer: *mut u8, len: c_uint, address: c_uint) -> Option<bool> {
    call_optional!(resolve_write_nvm, buffer, len, address)
}

/// Wipe firmware NVM when the optional slot is present.
///
/// # Safety
///
/// The firmware function table must remain valid for the duration of the call.
#[must_use]
pub unsafe fn wipe_nvm() -> Option<bool> {
    call_optional!(resolve_wipe_nvm)
}

/// Install or clear the firmware application-data callback.
///
/// # Safety
///
/// The VESC function table must be valid, and any non-null `callback` must
/// remain valid until cleared or replaced.
#[must_use]
pub unsafe fn set_app_data_handler(callback: Option<AppDataHandler>) -> bool {
    call_required!(resolve_set_app_data_handler, callback)
}

/// Send an application-data payload through the firmware slot.
///
/// # Safety
///
/// The VESC function table must be valid, and `data` must point to at least
/// `len` readable bytes for the duration of the call.
pub unsafe fn send_app_data(data: *mut c_uchar, len: c_uint) {
    call_required!(resolve_send_app_data, data, len);
}

/// Register firmware custom-config callbacks.
///
/// # Safety
///
/// The callbacks must remain valid until package stop clears them or the
/// firmware replaces them.
pub unsafe fn conf_custom_add_config(
    get_cfg: CustomConfigGet,
    set_cfg: CustomConfigSet,
    get_cfg_xml: CustomConfigXml,
) {
    call_required!(
        resolve_conf_custom_add_config,
        Some(get_cfg),
        Some(set_cfg),
        Some(get_cfg_xml)
    );
}

/// Clear firmware custom-config callbacks.
///
/// # Safety
///
/// Must only be called while the firmware `VESC_IF` table is valid.
pub unsafe fn conf_custom_clear_configs() {
    call_required!(resolve_conf_custom_clear_configs);
}

/// Allocate a firmware mutex handle when the optional slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid. Any
/// non-null handle returned must eventually be released with [`free`].
#[must_use]
pub unsafe fn mutex_create() -> Option<*mut c_void> {
    call_optional!(resolve_mutex_create)
}

/// Lock a firmware mutex.
///
/// # Safety
///
/// The VESC function table must be valid, and `mutex` must be a live handle
/// returned by [`mutex_create`] and not already locked by the current thread.
pub unsafe fn mutex_lock(mutex: *mut c_void) {
    call_required!(resolve_mutex_lock, mutex);
}

/// Unlock a firmware mutex.
///
/// # Safety
///
/// The VESC function table must be valid, and `mutex` must be a live handle
/// currently locked by the calling thread.
pub unsafe fn mutex_unlock(mutex: *mut c_void) {
    call_required!(resolve_mutex_unlock, mutex);
}

/// Allocate a firmware semaphore handle when the optional slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid. Any
/// non-null handle returned must eventually be released with [`free`].
#[must_use]
pub unsafe fn sem_create() -> Option<*mut c_void> {
    call_optional!(resolve_sem_create)
}

/// Wait on a firmware semaphore.
///
/// # Safety
///
/// The VESC function table must be valid, and `semaphore` must be a live handle
/// returned by [`sem_create`].
pub unsafe fn sem_wait(semaphore: *mut c_void) {
    call_required!(resolve_sem_wait, semaphore);
}

/// Signal a firmware semaphore.
///
/// # Safety
///
/// The VESC function table must be valid, and `semaphore` must be a live handle
/// returned by [`sem_create`].
pub unsafe fn sem_signal(semaphore: *mut c_void) {
    call_required!(resolve_sem_signal, semaphore);
}

/// Wait on a firmware semaphore with a tick timeout.
///
/// # Safety
///
/// The VESC function table must be valid, and `semaphore` must be a live handle
/// returned by [`sem_create`].
#[must_use]
pub unsafe fn sem_wait_to(semaphore: *mut c_void, ticks: u32) -> bool {
    call_required!(resolve_sem_wait_to, semaphore, ticks)
}

/// Reset a firmware semaphore.
///
/// # Safety
///
/// The VESC function table must be valid, and `semaphore` must be a live handle
/// returned by [`sem_create`].
pub unsafe fn sem_reset(semaphore: *mut c_void) {
    call_required!(resolve_sem_reset, semaphore);
}

/// Allocate firmware-owned memory.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid. Any
/// non-null pointer returned must eventually be freed with [`free`].
#[must_use]
pub unsafe fn malloc(bytes: usize) -> *mut c_void {
    call_required!(resolve_malloc, bytes)
}

/// Free memory allocated by [`malloc`] or a handle returned by
/// [`mutex_create`] or [`sem_create`].
///
/// # Safety
///
/// The VESC function table must be valid, and `pointer` must be null or a live
/// allocation or handle returned by firmware [`malloc`], [`mutex_create`], or
/// [`sem_create`] that has not already been freed.
pub unsafe fn free(pointer: *mut c_void) {
    call_required!(resolve_free, pointer);
}

/// Spawn a firmware thread.
///
/// # Safety
///
/// The VESC function table must be valid; `entry`, `name`, and `argument` must
/// satisfy the firmware thread-spawn lifetime and ABI contract.
#[must_use]
pub unsafe fn spawn(
    entry: unsafe extern "C" fn(*mut c_void),
    stack_bytes: usize,
    name: *const c_char,
    argument: *mut c_void,
) -> *mut c_void {
    call_required!(resolve_spawn, Some(entry), stack_bytes, name, argument)
}

/// Request termination of a firmware thread.
///
/// # Safety
///
/// The VESC function table must be valid, and `thread` must be null or a live
/// thread handle returned by [`spawn`].
pub unsafe fn request_terminate(thread: *mut c_void) {
    call_required!(resolve_request_terminate, thread);
}

/// Return whether the current firmware thread should terminate.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn should_terminate() -> bool {
    call_required!(resolve_should_terminate)
}

/// Return the package argument pointer for a program address.
///
/// # Safety
///
/// The VESC function table must be valid, and `program_address` must be the
/// native library base address passed by the VESC loader.
#[must_use]
pub unsafe fn get_arg(program_address: u32) -> *mut *mut c_void {
    call_required!(resolve_get_arg, program_address)
}

/// Sleep for a firmware millisecond interval.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn sleep_ms(milliseconds: u32) {
    call_required!(resolve_sleep_ms, milliseconds);
}

/// Sleep for firmware microseconds.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn sleep_us(microseconds: u32) {
    call_required!(resolve_sleep_us, microseconds);
}

/// Return firmware uptime in seconds.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn system_time() -> f32 {
    call_required!(resolve_system_time)
}

/// Convert a firmware timestamp to age in seconds.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn ts_to_age_s(timestamp: u32) -> f32 {
    call_required!(resolve_ts_to_age_s, timestamp)
}

/// Return system time ticks when the optional slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn system_time_ticks() -> Option<u32> {
    call_optional!(resolve_system_time_ticks)
}

/// Sleep for system ticks when the optional slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn sleep_ticks(ticks: u32) -> Option<()> {
    call_optional!(resolve_sleep_ticks, ticks)
}

/// Set the current thread priority when the optional slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn thread_set_priority(priority: c_int) -> Option<()> {
    call_optional!(resolve_thread_set_priority, priority)
}

/// Disable or re-enable automatic shutdown when supported.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn shutdown_disable(disable: bool) -> Option<()> {
    call_optional!(resolve_shutdown_disable, disable)
}

/// Return the current high-resolution firmware timer tick value.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn timer_time_now() -> u32 {
    call_required!(resolve_timer_time_now)
}

/// Return high-resolution elapsed seconds from the firmware timer.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn timer_seconds_elapsed_since(timestamp: u32) -> f32 {
    call_required!(resolve_timer_seconds_elapsed_since, timestamp)
}

/// Sleep for a high-resolution firmware timer interval.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn timer_sleep(seconds: f32) {
    call_required!(resolve_timer_sleep, seconds);
}

/// Lock the firmware system lock.
///
/// # Safety
///
/// The VESC function table must be valid, and calls must obey `ChibiOS` system
/// lock nesting and ISR rules.
pub unsafe fn sys_lock() {
    call_required!(resolve_sys_lock);
}

/// Unlock the firmware system lock.
///
/// # Safety
///
/// The VESC function table must be valid, and the firmware system lock must
/// currently be held by the caller.
pub unsafe fn sys_unlock() {
    call_required!(resolve_sys_unlock);
}

/// Configure a low-level STM32 GPIO pad.
///
/// # Safety
///
/// The VESC function table must be valid, and `gpio` must be a valid STM32
/// GPIO port pointer for `pin`.
pub unsafe fn set_pad_mode(gpio: *mut c_void, pin: u32, mode: u32) {
    call_required!(resolve_set_pad_mode, gpio, pin, mode);
}

/// Set a low-level STM32 GPIO pad.
///
/// # Safety
///
/// The VESC function table must be valid, and `gpio` must be a valid STM32
/// GPIO port pointer for `pin`.
pub unsafe fn set_pad(gpio: *mut c_void, pin: u32) {
    call_required!(resolve_set_pad, gpio, pin);
}

/// Clear a low-level STM32 GPIO pad.
///
/// # Safety
///
/// The VESC function table must be valid, and `gpio` must be a valid STM32
/// GPIO port pointer for `pin`.
pub unsafe fn clear_pad(gpio: *mut c_void, pin: u32) {
    call_required!(resolve_clear_pad, gpio, pin);
}

/// Configure an abstract VESC GPIO pin mode.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn io_set_mode(pin: crate::VescPin, mode: crate::VescPinMode) -> bool {
    call_required!(resolve_io_set_mode, pin.0, mode.0)
}

/// Write a digital level to an abstract VESC GPIO pin.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn io_write(pin: crate::VescPin, level: c_int) -> bool {
    call_required!(resolve_io_write, pin.0, level)
}

/// Read a digital level from an abstract VESC GPIO pin.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn io_read(pin: crate::VescPin) -> bool {
    call_required!(resolve_io_read, pin.0)
}

/// Read an analog voltage from an abstract VESC GPIO pin.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
#[expect(
    clippy::inline_always,
    reason = "hot-path analog pin reads inline directly into footpad sampling loops"
)]
#[inline(always)]
pub unsafe fn io_read_analog(pin: crate::VescPin) -> f32 {
    call_required!(resolve_io_read_analog, pin.0)
}

/// Resolve a VESC pin to its low-level GPIO port and pin number.
///
/// # Safety
///
/// The VESC function table must be valid, `gpio` must be writable for one
/// `*mut c_void`, and `st_pin` must be writable for one `u32`.
#[must_use]
pub unsafe fn io_get_st_pin(pin: crate::VescPin, gpio: *mut *mut c_void, st_pin: *mut u32) -> bool {
    call_required!(resolve_io_get_st_pin, pin.0, gpio, st_pin)
}

/// Resolve a `LispBM` symbol to its STM32 GPIO port and pin.
///
/// # Safety
///
/// The VESC function table must be valid, `gpio` must be writable for one
/// `*mut c_void`, and `pin` must be writable for one `u32`.
#[must_use]
pub unsafe fn lbm_symbol_to_io(symbol: u32, gpio: *mut *mut c_void, pin: *mut u32) -> bool {
    call_required!(resolve_lbm_symbol_to_io, symbol, gpio, pin)
}

/// Transmit one bounded standard CAN frame when the optional slot is present.
///
/// # Safety
///
/// `data` must point to `len` readable bytes for the duration of the call.
#[must_use]
pub unsafe fn can_transmit_sid(id: u32, data: *const u8, len: u8) -> Option<()> {
    call_optional!(resolve_can_transmit_sid, id, data, len)
}

/// Install or clear the standard-ID CAN receiver callback.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid, and any non-null `callback` must
/// remain valid until cleared or replaced.
#[must_use]
pub unsafe fn can_set_sid_cb(callback: Option<CanReceiverCallback>) -> Option<()> {
    call_optional!(resolve_can_set_sid_cb, callback)
}

/// Install or clear the extended-ID CAN receiver callback.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid, and any non-null `callback` must
/// remain valid until cleared or replaced.
#[must_use]
pub unsafe fn can_set_eid_cb(callback: Option<CanReceiverCallback>) -> Option<()> {
    call_optional!(resolve_can_set_eid_cb, callback)
}

/// Transmit one bounded extended CAN frame when the optional slot is present.
///
/// # Safety
///
/// `data` must point to `len` readable bytes for the duration of the call.
#[must_use]
pub unsafe fn can_transmit_eid(id: u32, data: *const u8, len: u8) -> Option<()> {
    call_optional!(resolve_can_transmit_eid, id, data, len)
}

/// Send a raw CAN buffer when the optional slot is present.
///
/// # Safety
///
/// The VESC function table must be valid, and `data` must point to `len`
/// readable bytes for the duration of the call.
#[must_use]
pub unsafe fn can_send_buffer(controller: u8, data: *mut u8, len: c_uint, send: u8) -> Option<()> {
    call_optional!(resolve_can_send_buffer, controller, data, len, send)
}

/// Send a remote motor duty command when the optional slot is present.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn can_set_duty(controller: u8, duty: f32) -> Option<()> {
    call_optional!(resolve_can_set_duty, controller, duty)
}

/// Ping one remote controller and copy its reported hardware type.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn can_ping(controller: u8) -> Option<(bool, crate::HardwareType)> {
    // SAFETY: caller guarantees the firmware `VESC_IF` table is valid.
    let ping = unsafe { generated_slots::resolve_can_ping() }?;
    let mut hardware: crate::bindgen::HW_TYPE = 0;
    // SAFETY: `ping` is a non-null firmware slot and `&raw mut hardware` is writable storage for one `HW_TYPE`.
    let ok = unsafe { ping(controller, &raw mut hardware) };
    Some((ok, crate::HardwareType(hardware)))
}

/// Send a remote motor current command when the optional slot is present.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn can_set_current(controller: u8, current: f32) -> Option<()> {
    call_optional!(resolve_can_set_current, controller, current)
}

/// Send a remote motor relative-current command when the optional slot is present.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn can_set_current_rel(controller: u8, current: f32) -> Option<()> {
    call_optional!(resolve_can_set_current_rel, controller, current)
}

/// Send a remote motor relative-current command with an off-delay when the optional slot is present.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn can_set_current_rel_off_delay(
    controller: u8,
    current: f32,
    delay_seconds: f32,
) -> Option<()> {
    call_optional!(
        resolve_can_set_current_rel_off_delay,
        controller,
        current,
        delay_seconds
    )
}

/// Send a remote motor brake-current command when the optional slot is present.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn can_set_current_brake(controller: u8, current: f32) -> Option<()> {
    call_optional!(resolve_can_set_current_brake, controller, current)
}

/// Send a remote motor relative brake-current command when the optional slot is present.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn can_set_current_brake_rel(controller: u8, current: f32) -> Option<()> {
    call_optional!(resolve_can_set_current_brake_rel, controller, current)
}

/// Send a remote motor current command with an off-delay when the optional slot is present.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn can_set_current_off_delay(
    controller: u8,
    current: f32,
    delay_seconds: f32,
) -> Option<()> {
    call_optional!(
        resolve_can_set_current_off_delay,
        controller,
        current,
        delay_seconds
    )
}

/// Send a remote motor electrical-speed command when the optional slot is present.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn can_set_rpm(controller: u8, rpm: f32) -> Option<()> {
    call_optional!(resolve_can_set_rpm, controller, rpm)
}

/// Send a remote motor position command when the optional slot is present.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn can_set_pos(controller: u8, position: f32) -> Option<()> {
    call_optional!(resolve_can_set_pos, controller, position)
}

/// Copy a firmware-owned record using a volatile read, returning `None` when
/// `record` is null.
///
/// The raw pointer is never turned into a Rust shared reference (`&T`) because
/// firmware may concurrently update CAN status slots or `volatile gnss_data`.
///
/// # Safety
///
/// When non-null, `record` must be properly aligned and point to a readable,
/// initialized `T` that remains valid for the duration of the read. Because a
/// multi-word volatile read is not atomic across fields, callers must tolerate
/// torn snapshots unless external firmware synchronization prevents concurrent
/// writes.
unsafe fn copy_firmware_record<T: Copy>(record: *const T) -> Option<T> {
    if record.is_null() {
        return None;
    }
    // SAFETY: caller guarantees non-null `record` is aligned, initialized, and readable.
    Some(unsafe { core::ptr::read_volatile(record) })
}

macro_rules! copy_optional_status {
    ($wrapper:ident, $resolver:ident, $status:ty) => {
        /// Copy one firmware-owned CAN status record using a volatile read,
        /// returning `None` when the slot or indexed record is unavailable.
        ///
        /// # Safety
        ///
        /// The VESC function table and any non-null record pointer returned by
        /// firmware must remain valid, aligned, and initialized for the
        /// duration of this call. Concurrent firmware updates can cause torn
        /// multi-word snapshots unless synchronized externally.
        #[must_use]
        pub unsafe fn $wrapper(index: c_int) -> Option<$status> {
            // SAFETY: caller guarantees the firmware `VESC_IF` table is valid.
            let loader = unsafe { generated_slots::$resolver() }?;
            // SAFETY: `loader` is a non-null firmware CAN status lookup slot.
            let record = unsafe { loader(index) };
            // SAFETY: caller guarantees any non-null record returned by firmware is valid and aligned.
            unsafe { copy_firmware_record(record) }
        }
    };
}

copy_optional_status!(
    can_get_status_msg_index,
    resolve_can_get_status_msg_index,
    CanStatusMsg
);
copy_optional_status!(
    can_get_status_msg_id,
    resolve_can_get_status_msg_id,
    CanStatusMsg
);
copy_optional_status!(
    can_get_status_msg_2_index,
    resolve_can_get_status_msg_2_index,
    CanStatusMsg2
);
copy_optional_status!(
    can_get_status_msg_2_id,
    resolve_can_get_status_msg_2_id,
    CanStatusMsg2
);
copy_optional_status!(
    can_get_status_msg_3_index,
    resolve_can_get_status_msg_3_index,
    CanStatusMsg3
);
copy_optional_status!(
    can_get_status_msg_3_id,
    resolve_can_get_status_msg_3_id,
    CanStatusMsg3
);
copy_optional_status!(
    can_get_status_msg_4_index,
    resolve_can_get_status_msg_4_index,
    CanStatusMsg4
);
copy_optional_status!(
    can_get_status_msg_4_id,
    resolve_can_get_status_msg_4_id,
    CanStatusMsg4
);
copy_optional_status!(
    can_get_status_msg_5_index,
    resolve_can_get_status_msg_5_index,
    CanStatusMsg5
);
copy_optional_status!(
    can_get_status_msg_5_id,
    resolve_can_get_status_msg_5_id,
    CanStatusMsg5
);
copy_optional_status!(
    can_get_status_msg_6_index,
    resolve_can_get_status_msg_6_index,
    CanStatusMsg6
);
copy_optional_status!(
    can_get_status_msg_6_id,
    resolve_can_get_status_msg_6_id,
    CanStatusMsg6
);

/// Copy the firmware-owned GNSS record using a volatile read, returning `None`
/// when the slot or current GNSS record is unavailable.
///
/// # Safety
///
/// The VESC function table and any non-null `volatile gnss_data` pointer
/// returned by firmware must remain valid, aligned, and initialized for the
/// duration of this call. Concurrent firmware updates can cause torn
/// multi-word snapshots unless synchronized externally.
#[must_use]
pub unsafe fn mc_gnss() -> Option<GnssData> {
    // SAFETY: caller guarantees the firmware `VESC_IF` table is valid.
    let loader = unsafe { generated_slots::resolve_mc_gnss() }?;
    // SAFETY: `loader` is a non-null firmware GNSS accessor slot.
    let record = unsafe { loader() };
    // SAFETY: caller guarantees any non-null GNSS record returned by firmware is valid and aligned.
    unsafe { copy_firmware_record(record) }
}

/// Copy the current remote-control state returned by firmware.
///
/// # Safety
///
/// The VESC function table must be valid for the duration of this call.
#[must_use]
pub unsafe fn get_remote_state() -> RemoteState {
    call_required!(resolve_get_remote_state)
}

/// Read the decoded PPM input when the optional slot is present.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn get_ppm() -> Option<f32> {
    call_optional!(resolve_get_ppm)
}

/// Read the age of the latest decoded PPM input when supported.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn get_ppm_age() -> Option<f32> {
    call_optional!(resolve_get_ppm_age)
}

/// Read whether firmware currently asks applications to disable output.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn app_is_output_disabled() -> Option<bool> {
    call_optional!(resolve_app_is_output_disabled)
}

/// Persist firmware backup data when the optional capability is present.
///
/// # Safety
///
/// The firmware `VESC_IF` table must be valid.
#[must_use]
pub unsafe fn store_backup_data() -> Option<bool> {
    call_optional!(resolve_store_backup_data)
}

/// Return the active motor fault code, or zero for no fault.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_fault() -> crate::FaultCode {
    crate::FaultCode(call_required!(resolve_mc_get_fault))
}

/// Return the calling thread's stored motor-selection index (`0` last-used, `1` motor 1, `2` motor 2).
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_motor_thread() -> c_int {
    call_required!(resolve_mc_get_motor_thread)
}

/// Return the resolved active motor index (`1` motor 1, `2` motor 2).
///
/// Resolves FOC ISR context first, then the thread selection, falling back from
/// `0` (last-used) to motor 1.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_motor_now() -> c_int {
    call_required!(resolve_mc_motor_now)
}

/// Return whether firmware DC calibration has completed.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_dccal_done() -> bool {
    call_required!(resolve_mc_dccal_done)
}

/// Return the firmware fault description pointer.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid. The returned
/// pointer borrows firmware-owned static string storage.
#[must_use]
pub unsafe fn mc_fault_to_string(code: crate::FaultCode) -> *const c_char {
    call_required!(resolve_mc_fault_to_string, code.0)
}

/// Return the current motor electrical RPM.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_rpm() -> f32 {
    call_required!(resolve_mc_get_rpm)
}

/// Return firmware-calculated vehicle speed in meters per second.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_speed() -> f32 {
    call_required!(resolve_mc_get_speed)
}

/// Return filtered total motor current.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_tot_current_filtered() -> f32 {
    call_required!(resolve_mc_get_tot_current_filtered)
}

/// Return the instantaneous total motor current.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_tot_current() -> f32 {
    call_required!(resolve_mc_get_tot_current)
}

/// Return direction-adjusted filtered motor current.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_tot_current_directional_filtered() -> f32 {
    call_required!(resolve_mc_get_tot_current_directional_filtered)
}

/// Return the instantaneous total motor current with motor direction applied.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_tot_current_directional() -> f32 {
    call_required!(resolve_mc_get_tot_current_directional)
}

/// Return filtered input/battery current.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_tot_current_in_filtered() -> f32 {
    call_required!(resolve_mc_get_tot_current_in_filtered)
}

/// Return the instantaneous battery/input current.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_tot_current_in() -> f32 {
    call_required!(resolve_mc_get_tot_current_in)
}

/// Read a firmware motor configuration float by [`CfgParam`](crate::CfgParam).
///
/// # Safety
///
/// The firmware VESC function table must be valid and `param` must be a valid
/// firmware configuration parameter id for a float-valued setting.
#[must_use]
pub unsafe fn get_cfg_float(param: crate::CfgParam) -> f32 {
    call_required!(resolve_get_cfg_float, param.0)
}

/// Read a firmware motor configuration integer by [`CfgParam`](crate::CfgParam).
///
/// # Safety
///
/// The firmware VESC function table must be valid and `param` must be a valid
/// firmware configuration parameter id for an integer-valued setting.
#[must_use]
pub unsafe fn get_cfg_int(param: crate::CfgParam) -> c_int {
    call_required!(resolve_get_cfg_int, param.0)
}

/// Set a floating-point configuration parameter.
///
/// # Safety
///
/// The VESC function table must be valid, and `param` must be a valid
/// firmware float configuration parameter identifier.
#[must_use]
pub unsafe fn set_cfg_float(param: crate::CfgParam, value: f32) -> bool {
    call_required!(resolve_set_cfg_float, param.0, value)
}

/// Set an integer configuration parameter.
///
/// # Safety
///
/// The VESC function table must be valid, and `param` must be a valid
/// firmware integer configuration parameter identifier.
#[must_use]
pub unsafe fn set_cfg_int(param: crate::CfgParam, value: c_int) -> bool {
    call_required!(resolve_set_cfg_int, param.0, value)
}

/// Persist firmware configuration changes.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn store_cfg() -> bool {
    call_required!(resolve_store_cfg)
}

/// Reset the firmware motor-command safety timeout.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn timeout_reset() {
    call_required!(resolve_timeout_reset);
}

/// Return whether the firmware command timeout is active.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn timeout_has_timeout() -> bool {
    call_required!(resolve_timeout_has_timeout)
}

/// Return seconds since the firmware command timeout was last refreshed.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn timeout_secs_since_update() -> f32 {
    call_required!(resolve_timeout_secs_since_update)
}

/// Keep current control enabled after a current command.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_set_current_off_delay(seconds: f32) {
    call_required!(resolve_mc_set_current_off_delay, seconds);
}

/// Select the active firmware motor-control thread.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_select_motor_thread(motor: c_int) {
    call_required!(resolve_mc_select_motor_thread, motor);
}

/// Install or clear a PWM callback when the optional slot is present.
///
/// # Safety
///
/// The VESC function table must be valid, and any non-null `callback` must
/// remain valid and ISR-safe until cleared or replaced.
#[must_use]
pub unsafe fn mc_set_pwm_callback(callback: Option<PwmCallback>) -> Option<()> {
    call_optional!(resolve_mc_set_pwm_callback, callback)
}

/// Set the motor current command in amps.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_set_current(amps: f32) {
    call_required!(resolve_mc_set_current, amps);
}

/// Set relative motor current.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_set_current_rel(ratio: f32) {
    call_required!(resolve_mc_set_current_rel, ratio);
}

/// Set relative braking current.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_set_brake_current_rel(ratio: f32) {
    call_required!(resolve_mc_set_brake_current_rel, ratio);
}

/// Set the firmware PID speed target in electrical RPM.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_set_pid_speed(rpm: f32) {
    call_required!(resolve_mc_set_pid_speed, rpm);
}

/// Set the firmware PID position target in electrical degrees.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_set_pid_pos(position: f32) {
    call_required!(resolve_mc_set_pid_pos, position);
}

/// Set the motor duty-cycle command.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_set_duty(duty_cycle: f32) {
    call_required!(resolve_mc_set_duty, duty_cycle);
}

/// Set the motor duty-cycle command without ramping.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_set_duty_noramp(duty_cycle: f32) {
    call_required!(resolve_mc_set_duty_noramp, duty_cycle);
}

/// Set the motor brake current command in amps.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_set_brake_current(amps: f32) {
    call_required!(resolve_mc_set_brake_current, amps);
}

/// Set the motor handbrake current.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_set_handbrake(amps: f32) {
    call_required!(resolve_mc_set_handbrake, amps);
}

/// Set the motor relative handbrake command.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_set_handbrake_rel(ratio: f32) {
    call_required!(resolve_mc_set_handbrake_rel, ratio);
}

/// Read the relative motor tachometer, optionally resetting it.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_tachometer_value(reset: bool) -> c_int {
    call_required!(resolve_mc_get_tachometer_value, reset)
}

/// Read the absolute motor tachometer, optionally resetting it.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_tachometer_abs_value(reset: bool) -> c_int {
    call_required!(resolve_mc_get_tachometer_abs_value, reset)
}

/// Set the motor tachometer and return the firmware result.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_set_tachometer_value(steps: c_int) -> c_int {
    call_required!(resolve_mc_set_tachometer_value, steps)
}

/// Return the configured PID position setpoint in degrees.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_pid_pos_set() -> f32 {
    call_required!(resolve_mc_get_pid_pos_set)
}

/// Return the current PID position in degrees.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_pid_pos_now() -> f32 {
    call_required!(resolve_mc_get_pid_pos_now)
}

/// Update the PID position offset, optionally persisting it in firmware.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_update_pid_pos_offset(angle_now: f32, store: bool) {
    call_required!(resolve_mc_update_pid_pos_offset, angle_now, store);
}

/// Read the average motor power statistic.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_stat_power_avg() -> f32 {
    call_required!(resolve_mc_stat_power_avg)
}

/// Read the peak motor power statistic.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_stat_power_max() -> f32 {
    call_required!(resolve_mc_stat_power_max)
}

/// Read the average vehicle speed statistic.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_stat_speed_avg() -> f32 {
    call_required!(resolve_mc_stat_speed_avg)
}

/// Read the peak vehicle speed statistic.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_stat_speed_max() -> f32 {
    call_required!(resolve_mc_stat_speed_max)
}

/// Read the average motor current statistic.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_stat_current_avg() -> f32 {
    call_required!(resolve_mc_stat_current_avg)
}

/// Read the peak motor current statistic.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_stat_current_max() -> f32 {
    call_required!(resolve_mc_stat_current_max)
}

/// Read the average MOSFET temperature statistic.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_stat_temp_mosfet_avg() -> f32 {
    call_required!(resolve_mc_stat_temp_mosfet_avg)
}

/// Read the peak MOSFET temperature statistic.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_stat_temp_mosfet_max() -> f32 {
    call_required!(resolve_mc_stat_temp_mosfet_max)
}

/// Read the average motor temperature statistic.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_stat_temp_motor_avg() -> f32 {
    call_required!(resolve_mc_stat_temp_motor_avg)
}

/// Read the peak motor temperature statistic.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_stat_temp_motor_max() -> f32 {
    call_required!(resolve_mc_stat_temp_motor_max)
}

/// Read the elapsed motor-statistics count time in seconds.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_stat_count_time() -> f32 {
    call_required!(resolve_mc_stat_count_time)
}

/// Reset motor power and related statistics.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_stat_reset() {
    call_required!(resolve_mc_stat_reset);
}

/// Read the motor control sampling frequency.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_sampling_frequency_now() -> f32 {
    call_required!(resolve_mc_get_sampling_frequency_now)
}

/// Release motor control ownership.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_release_motor() {
    call_required!(resolve_mc_release_motor);
}

/// Wait until motor control ownership has been released.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_wait_for_motor_release(timeout: f32) -> bool {
    call_required!(resolve_mc_wait_for_motor_release, timeout)
}

/// Return the current duty cycle.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_duty_cycle_now() -> f32 {
    call_required!(resolve_mc_get_duty_cycle_now)
}

/// Return FOC d-axis Id current when the firmware slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn foc_get_id() -> Option<f32> {
    call_optional!(resolve_foc_get_id)
}

/// Return FOC q-axis Iq current when the firmware slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn foc_get_iq() -> Option<f32> {
    call_optional!(resolve_foc_get_iq)
}

/// Return FOC d-axis Vd voltage when the firmware slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn foc_get_vd() -> Option<f32> {
    call_optional!(resolve_foc_get_vd)
}

/// Return FOC q-axis Vq voltage when the firmware slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn foc_get_vq() -> Option<f32> {
    call_optional!(resolve_foc_get_vq)
}

/// Apply open-loop current at electrical speed when the slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid. Open-loop
/// FOC commands bypass normal closed-loop current protection.
#[must_use]
pub unsafe fn foc_set_openloop_current(current: f32, rpm: f32) -> Option<()> {
    call_optional!(resolve_foc_set_openloop_current, current, rpm)
}

/// Apply open-loop current at electrical phase when the slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid. Open-loop
/// FOC commands bypass normal closed-loop current protection.
#[must_use]
pub unsafe fn foc_set_openloop_phase(current: f32, phase: f32) -> Option<()> {
    call_optional!(resolve_foc_set_openloop_phase, current, phase)
}

/// Apply open-loop duty at electrical speed when the slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid. Open-loop
/// FOC commands bypass normal closed-loop current protection.
#[must_use]
pub unsafe fn foc_set_openloop_duty(duty: f32, rpm: f32) -> Option<()> {
    call_optional!(resolve_foc_set_openloop_duty, duty, rpm)
}

/// Apply open-loop duty at electrical phase when the slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid. Open-loop
/// FOC commands bypass normal closed-loop current protection.
#[must_use]
pub unsafe fn foc_set_openloop_duty_phase(duty: f32, phase: f32) -> Option<()> {
    call_optional!(resolve_foc_set_openloop_duty_phase, duty, phase)
}

/// Set the firmware 7.00 field-weakening current override when the slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn foc_set_fw_override(current: f32) -> Option<()> {
    call_optional!(resolve_foc_set_fw_override, current)
}

/// Trigger a FOC audio beep when the firmware slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn foc_beep(frequency: f32, duration: f32, voltage: f32) -> Option<bool> {
    call_optional!(resolve_foc_beep, frequency, duration, voltage)
}

/// Play a FOC audio tone on a channel when the firmware slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn foc_play_tone(channel: c_int, frequency: f32, voltage: f32) -> Option<bool> {
    call_optional!(resolve_foc_play_tone, channel, frequency, voltage)
}

/// Stop FOC audio when the firmware slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn foc_stop_audio(reset: bool) -> Option<()> {
    call_optional!(resolve_foc_stop_audio, reset)
}

/// Return whether the FOC audio stop slot is present without invoking it.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn foc_stop_audio_available() -> bool {
    // SAFETY: caller guarantees the firmware `VESC_IF` table is valid.
    unsafe { generated_slots::resolve_foc_stop_audio() }.is_some()
}

/// Install a FOC audio sample table when the firmware slot is present.
///
/// # Safety
///
/// The VESC function table must be valid. If `samples` is non-null, it must
/// point to at least `length` readable `f32` samples that remain valid until
/// replaced or audio is stopped.
#[must_use]
pub unsafe fn foc_set_audio_sample_table(
    channel: c_int,
    samples: *const f32,
    length: c_int,
) -> Option<bool> {
    call_optional!(resolve_foc_set_audio_sample_table, channel, samples, length)
}

/// Return the firmware-owned FOC audio sample table pointer when present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn foc_get_audio_sample_table(channel: c_int) -> Option<*const f32> {
    call_optional!(resolve_foc_get_audio_sample_table, channel)
}

/// Play signed FOC audio samples when the firmware slot is present.
///
/// # Safety
///
/// The VESC function table must be valid, and `samples` must point to at least
/// `length` readable `i8` values for the duration required by firmware.
#[must_use]
pub unsafe fn foc_play_audio_samples(
    samples: *const i8,
    length: c_int,
    sample_rate: f32,
    voltage: f32,
) -> Option<bool> {
    call_optional!(
        resolve_foc_play_audio_samples,
        samples,
        length,
        sample_rate,
        voltage
    )
}

/// Start the optional UART peripheral.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn uart_start(baudrate: u32, half_duplex: bool) -> Option<bool> {
    call_optional!(resolve_uart_start, baudrate, half_duplex)
}

/// Return whether the optional UART write slot is populated without invoking it.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn uart_write_available() -> bool {
    // SAFETY: caller guarantees the firmware `VESC_IF` table is valid.
    unsafe { generated_slots::resolve_uart_write() }.is_some()
}

/// Write bytes through the optional UART peripheral.
///
/// # Safety
///
/// The VESC function table must be valid, and `data` must point to at least
/// `size` readable bytes for the duration of the call.
#[must_use]
pub unsafe fn uart_write(data: *const u8, size: u32) -> Option<bool> {
    call_optional!(resolve_uart_write, data, size)
}

/// Return whether the optional UART read slot is populated without invoking it.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn uart_read_available() -> bool {
    // SAFETY: caller guarantees the firmware `VESC_IF` table is valid.
    unsafe { generated_slots::resolve_uart_read() }.is_some()
}

/// Read one byte from the optional UART peripheral, or report no byte.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn uart_read() -> Option<i32> {
    call_optional!(resolve_uart_read)
}

/// Initialize packet framing state when the optional packet slots are present.
///
/// # Safety
///
/// The VESC function table must be valid, `state` must point to writable
/// storage for one [`PacketState`], and `send`/`process` must remain valid
/// while `state` is in use.
#[must_use]
pub unsafe fn packet_init(
    send: PacketSendCallback,
    process: PacketProcessCallback,
    state: *mut PacketState,
) -> Option<()> {
    call_optional!(resolve_packet_init, Some(send), Some(process), state)
}

/// Reset packet framing state when the optional slot is present.
///
/// # Safety
///
/// The VESC function table must be valid, and `state` must point to a valid
/// [`PacketState`] initialized by [`packet_init`].
#[must_use]
pub unsafe fn packet_reset(state: *mut PacketState) -> Option<()> {
    call_optional!(resolve_packet_reset, state)
}

/// Feed one byte into packet framing state when the optional slot is present.
///
/// # Safety
///
/// The VESC function table must be valid, and `state` must point to a valid
/// [`PacketState`] initialized by [`packet_init`].
#[must_use]
pub unsafe fn packet_process_byte(byte: u8, state: *mut PacketState) -> Option<()> {
    call_optional!(resolve_packet_process_byte, byte, state)
}

/// Send a packet through packet framing state when the optional slot is present.
///
/// # Safety
///
/// The VESC function table must be valid, `data` must point to `len` readable
/// bytes, and `state` must point to a valid [`PacketState`] initialized by
/// [`packet_init`].
#[must_use]
pub unsafe fn packet_send_packet(
    data: *mut c_uchar,
    len: c_uint,
    state: *mut PacketState,
) -> Option<()> {
    call_optional!(resolve_packet_send_packet, data, len, state)
}

/// Process one command packet and register its reply callback when present.
///
/// # Safety
///
/// The VESC function table must be valid, `data` must point to `len` valid
/// bytes for the duration of the call, and `reply` must remain valid until
/// unregistered.
#[must_use]
pub unsafe fn commands_process_packet(
    data: *mut c_uchar,
    len: c_uint,
    reply: ReplyCallback,
) -> Option<()> {
    call_optional!(resolve_commands_process_packet, data, len, Some(reply))
}

/// Unregister a command reply callback when the cleanup slot is present.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn commands_unregister_reply_func(reply: ReplyCallback) -> Option<()> {
    call_optional!(resolve_commands_unregister_reply_func, Some(reply))
}

/// Initialize optional firmware plotting output.
///
/// # Safety
///
/// The VESC function table must be valid, and `title` and `channel` must point
/// to valid NUL-terminated C strings.
#[must_use]
pub unsafe fn plot_init(title: *const c_char, channel: *const c_char) -> Option<()> {
    call_optional!(resolve_plot_init, title, channel)
}

/// Add a named graph to optional firmware plotting output.
///
/// # Safety
///
/// The VESC function table must be valid, and `name` must point to a valid
/// NUL-terminated C string.
#[must_use]
pub unsafe fn plot_add_graph(name: *const c_char) -> Option<()> {
    call_optional!(resolve_plot_add_graph, name)
}

/// Select a graph in optional firmware plotting output.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn plot_set_graph(index: c_int) -> Option<()> {
    call_optional!(resolve_plot_set_graph, index)
}

/// Send one point to optional firmware plotting output.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn plot_send_points(x: f32, y: f32) -> Option<()> {
    call_optional!(resolve_plot_send_points, x, y)
}

/// Register an optional terminal command callback.
///
/// # Safety
///
/// The VESC function table must be valid; `command`, `help`, `arg_names` must
/// point to valid NUL-terminated C strings (or null where permitted by firmware)
/// that remain valid alongside `callback` until unregistered.
#[must_use]
pub unsafe fn terminal_register_command_callback(
    command: *const c_char,
    help: *const c_char,
    arg_names: *const c_char,
    callback: TerminalCallback,
) -> Option<()> {
    call_optional!(
        resolve_terminal_register_command_callback,
        command,
        help,
        arg_names,
        Some(callback)
    )
}

/// Unregister an optional terminal command callback.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn terminal_unregister_callback(callback: TerminalCallback) -> Option<()> {
    call_optional!(resolve_terminal_unregister_callback, Some(callback))
}

/// Install optional custom encoder callbacks.
///
/// # Safety
///
/// The VESC function table must be valid, and `read`, `fault`, and `info` must
/// remain valid until replaced or package teardown.
#[must_use]
pub unsafe fn encoder_set_custom_callbacks(
    read: EncoderReadCallback,
    fault: EncoderFaultCallback,
    info: EncoderInfoCallback,
) -> Option<()> {
    call_optional!(
        resolve_encoder_set_custom_callbacks,
        Some(read),
        Some(fault),
        Some(info)
    )
}

/// Return the filtered input/battery voltage.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_input_voltage_filtered() -> f32 {
    call_required!(resolve_mc_get_input_voltage_filtered)
}

/// Return the discharged amp-hours counter.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_amp_hours(reset: bool) -> f32 {
    call_required!(resolve_mc_get_amp_hours, reset)
}

/// Return the charged amp-hours counter.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_amp_hours_charged(reset: bool) -> f32 {
    call_required!(resolve_mc_get_amp_hours_charged, reset)
}

/// Return the discharged watt-hours counter.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_watt_hours(reset: bool) -> f32 {
    call_required!(resolve_mc_get_watt_hours, reset)
}

/// Return the charged watt-hours counter.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_watt_hours_charged(reset: bool) -> f32 {
    call_required!(resolve_mc_get_watt_hours_charged, reset)
}

/// Return the estimated battery level as a ratio.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid. If
/// `wh_left` is not null, it must be valid for firmware to write one `f32`.
#[must_use]
pub unsafe fn mc_get_battery_level(wh_left: *mut f32) -> f32 {
    call_required!(resolve_mc_get_battery_level, wh_left)
}

/// Return the absolute motor distance in meters.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_distance_abs() -> f32 {
    call_required!(resolve_mc_get_distance_abs)
}

/// Return signed motor distance in meters.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_distance() -> f32 {
    call_required!(resolve_mc_get_distance)
}

/// Return the odometer distance in meters.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_get_odometer() -> u64 {
    call_required!(resolve_mc_get_odometer)
}

/// Set the firmware odometer distance in meters.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn mc_set_odometer(meters: u64) {
    call_required!(resolve_mc_set_odometer, meters);
}

/// Return the filtered MOSFET/FET temperature in degrees Celsius.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_temp_fet_filtered() -> f32 {
    call_required!(resolve_mc_temp_fet_filtered)
}

/// Return the filtered motor temperature in degrees Celsius.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn mc_temp_motor_filtered() -> f32 {
    call_required!(resolve_mc_temp_motor_filtered)
}

/// Return whether firmware IMU startup has completed.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn imu_startup_done() -> bool {
    call_required!(resolve_imu_startup_done)
}

/// Return firmware IMU roll in radians.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn imu_get_roll() -> f32 {
    call_required!(resolve_imu_get_roll)
}

/// Return firmware IMU pitch in radians.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn imu_get_pitch() -> f32 {
    call_required!(resolve_imu_get_pitch)
}

/// Return firmware IMU yaw in radians.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
#[must_use]
pub unsafe fn imu_get_yaw() -> f32 {
    call_required!(resolve_imu_get_yaw)
}

/// Set firmware IMU yaw in degrees.
///
/// # Safety
///
/// The VESC function table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn imu_set_yaw(yaw_degrees: f32) {
    call_required!(resolve_imu_set_yaw, yaw_degrees);
}

/// Write roll, pitch, and yaw radians into `rpy`.
///
/// # Safety
///
/// The VESC function table must be valid, and `rpy` must point to three
/// writable `f32` values.
pub unsafe fn imu_get_rpy(rpy: *mut f32) {
    call_required!(resolve_imu_get_rpy, rpy);
}

/// Write firmware IMU acceleration axes in g into `xyz`.
///
/// # Safety
///
/// `xyz` must point to three writable `f32` values, and the VESC function
/// table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn imu_get_accel(xyz: *mut f32) {
    call_required!(resolve_imu_get_accel, xyz);
}

/// Write firmware IMU gyro axes in degrees/sec into `xyz`.
///
/// # Safety
///
/// `xyz` must point to three writable `f32` values, and the VESC function
/// table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn imu_get_gyro(xyz: *mut f32) {
    call_required!(resolve_imu_get_gyro, xyz);
}

/// Write firmware IMU magnetic-field axes in microteslas into `xyz`.
///
/// # Safety
///
/// `xyz` must point to three writable `f32` values, and the VESC function
/// table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn imu_get_mag(xyz: *mut f32) {
    call_required!(resolve_imu_get_mag, xyz);
}

/// Derotate a three-axis IMU vector into the firmware frame.
///
/// # Safety
///
/// `input` must point to three readable `f32` values, `output` must point to
/// three writable `f32` values, and the VESC function table must be valid.
pub unsafe fn imu_derotate(input: *const f32, output: *mut f32) {
    call_required!(resolve_imu_derotate, input, output);
}

/// Write derotated firmware IMU acceleration axes in g into `xyz`.
///
/// # Safety
///
/// `xyz` must point to three writable `f32` values, and the VESC function
/// table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn imu_get_accel_derotated(xyz: *mut f32) {
    call_required!(resolve_imu_get_accel_derotated, xyz);
}

/// Write derotated firmware IMU gyro axes in degrees/sec into `xyz`.
///
/// # Safety
///
/// `xyz` must point to three writable `f32` values, and the VESC function
/// table at [`VescIfAbi::BASE_ADDR`] must be valid.
pub unsafe fn imu_get_gyro_derotated(xyz: *mut f32) {
    call_required!(resolve_imu_get_gyro_derotated, xyz);
}

/// Write the firmware quaternion into four consecutive floats.
///
/// # Safety
///
/// The VESC function table must be valid, and `quaternions` must point to four
/// writable `f32` values.
pub unsafe fn imu_get_quaternions(quaternions: *mut f32) {
    call_required!(resolve_imu_get_quaternions, quaternions);
}

/// Write firmware IMU calibration values for the requested yaw.
///
/// # Safety
///
/// The VESC function table must be valid, and `calibration` must point to
/// writable calibration storage expected by firmware.
pub unsafe fn imu_get_calibration(yaw: f32, calibration: *mut f32) {
    call_required!(resolve_imu_get_calibration, yaw, calibration);
}

/// Install or clear the firmware IMU read callback.
///
/// # Safety
///
/// The VESC function table must be valid, and any non-null `callback` must
/// remain valid until cleared or replaced.
pub unsafe fn imu_set_read_callback(callback: Option<ImuReadCallback>) {
    call_required!(resolve_imu_set_read_callback, callback);
}

/// Initialize a firmware AHRS attitude state.
///
/// # Safety
///
/// The VESC function table must be valid, and `attitude` must point to writable
/// storage for one [`AttitudeInfo`].
pub unsafe fn ahrs_init_attitude_info(attitude: *mut AttitudeInfo) {
    call_required!(resolve_ahrs_init_attitude_info, attitude);
}

/// Set initial firmware AHRS orientation from acceleration and magnetic vectors.
///
/// # Safety
///
/// The VESC function table must be valid, `acceleration` and `magnetic` must
/// point to three readable `f32` values each, and `attitude` must point to an
/// initialized writable [`AttitudeInfo`].
pub unsafe fn ahrs_update_initial_orientation(
    acceleration: *const f32,
    magnetic: *const f32,
    attitude: *mut AttitudeInfo,
) {
    call_required!(
        resolve_ahrs_update_initial_orientation,
        acceleration,
        magnetic,
        attitude
    );
}

/// Apply one firmware Mahony AHRS update.
///
/// # Safety
///
/// The VESC function table must be valid, `gyro` and `acceleration` must point
/// to three readable `f32` values each, and `attitude` must point to an
/// initialized writable [`AttitudeInfo`].
pub unsafe fn ahrs_update_mahony_imu(
    gyro: *const f32,
    acceleration: *const f32,
    dt: f32,
    attitude: *mut AttitudeInfo,
) {
    call_required!(
        resolve_ahrs_update_mahony_imu,
        gyro,
        acceleration,
        dt,
        attitude
    );
}

/// Apply one firmware Madgwick AHRS update.
///
/// # Safety
///
/// The VESC function table must be valid, `gyro` and `acceleration` must point
/// to three readable `f32` values each, and `attitude` must point to an
/// initialized writable [`AttitudeInfo`].
pub unsafe fn ahrs_update_madgwick_imu(
    gyro: *const f32,
    acceleration: *const f32,
    dt: f32,
    attitude: *mut AttitudeInfo,
) {
    call_required!(
        resolve_ahrs_update_madgwick_imu,
        gyro,
        acceleration,
        dt,
        attitude
    );
}

/// Read firmware AHRS roll from an initialized attitude state.
///
/// # Safety
///
/// The VESC function table must be valid, and `attitude` must point to an
/// initialized readable [`AttitudeInfo`].
#[must_use]
pub unsafe fn ahrs_get_roll(attitude: *const AttitudeInfo) -> f32 {
    call_required!(resolve_ahrs_get_roll, attitude)
}

/// Read firmware AHRS pitch from an initialized attitude state.
///
/// # Safety
///
/// The VESC function table must be valid, and `attitude` must point to an
/// initialized readable [`AttitudeInfo`].
#[must_use]
pub unsafe fn ahrs_get_pitch(attitude: *const AttitudeInfo) -> f32 {
    call_required!(resolve_ahrs_get_pitch, attitude)
}

/// Read firmware AHRS yaw from an initialized attitude state.
///
/// # Safety
///
/// The VESC function table must be valid, and `attitude` must point to an
/// initialized readable [`AttitudeInfo`].
#[must_use]
pub unsafe fn ahrs_get_yaw(attitude: *const AttitudeInfo) -> f32 {
    call_required!(resolve_ahrs_get_yaw, attitude)
}

/// Call firmware `printf` with a format string that takes no variadic values.
///
/// # Safety
///
/// The VESC function table must be valid, and `format` must point to a valid
/// NUL-terminated format string containing no format specifiers expecting
/// variadic arguments.
#[must_use]
pub unsafe fn printf(format: *const c_char) -> Option<c_int> {
    call_optional!(resolve_printf, format)
}

macro_rules! assert_raw_callable_shims {
    ($($name:ident),+ $(,)?) => {
        const _: () = {
            $(let _ = $name;)+
        };
    };
}

c_vesc_if::define_vesc_if_callable_names!(assert_raw_callable_shims);

#[cfg(test)]
mod abi_audit;
#[cfg(test)]
mod dispatch_tests;
