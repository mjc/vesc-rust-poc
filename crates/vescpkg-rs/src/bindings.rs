//! Testable binding traits and the live firmware binding set.

use core::ffi::c_char;

use crate::ffi::{CustomConfigGet, CustomConfigSet, CustomConfigXml, ImuReadCallback};
use crate::firmware::MAX_APP_DATA_PAYLOAD_LEN;
use crate::{PackageArgument, PackageProgramAddress};
use core::ptr::NonNull;
use vescpkg_rs_sys::AppDataHandler;
use vescpkg_rs_sys::ExtensionHandler;
use vescpkg_rs_sys::LbmValue;

/// LispBM-related firmware calls required by the SDK lifecycle layer.
pub(crate) trait LbmBindings {
    /// # Safety
    /// `name` must be a valid NUL-terminated string for the duration of the call,
    /// and `handler` must obey the firmware's extension callback ABI.
    unsafe fn add_extension(&self, name: *const c_char, handler: ExtensionHandler) -> bool;
    /// # Safety
    /// `value` must be a valid firmware-provided `LispBM` value.
    unsafe fn is_number(&self, value: LbmValue) -> bool;
    /// # Safety
    /// `value` must be a valid firmware-provided `LispBM` value.
    unsafe fn decode_f32(&self, value: LbmValue) -> f32;
    /// # Safety
    /// `value` must be a valid firmware-provided `LispBM` value.
    unsafe fn decode_i32(&self, value: LbmValue) -> i32;
    /// Return the firmware's true symbol.
    #[cfg(all(not(test), target_arch = "arm"))]
    fn encode_true(&self) -> LbmValue;
    /// Return the firmware's nil symbol.
    #[cfg(all(not(test), target_arch = "arm"))]
    fn encode_nil(&self) -> LbmValue;
}

impl<B: LbmBindings + ?Sized> LbmBindings for &B {
    unsafe fn add_extension(&self, name: *const c_char, handler: ExtensionHandler) -> bool {
        // SAFETY: the caller supplied a NUL-terminated name and a handler with
        // the firmware callback ABI; forwarding both values preserves that guarantee.
        unsafe { (**self).add_extension(name, handler) }
    }

    unsafe fn is_number(&self, value: LbmValue) -> bool {
        // SAFETY: the caller supplied a firmware-created LispBM value.
        unsafe { (**self).is_number(value) }
    }

    unsafe fn decode_i32(&self, value: LbmValue) -> i32 {
        // SAFETY: the caller supplied a firmware-created LispBM value.
        unsafe { (**self).decode_i32(value) }
    }

    unsafe fn decode_f32(&self, value: LbmValue) -> f32 {
        // SAFETY: the caller supplied a firmware-created LispBM value.
        unsafe { (**self).decode_f32(value) }
    }

    #[cfg(all(not(test), target_arch = "arm"))]
    fn encode_true(&self) -> LbmValue {
        (**self).encode_true()
    }

    #[cfg(all(not(test), target_arch = "arm"))]
    fn encode_nil(&self) -> LbmValue {
        (**self).encode_nil()
    }
}

/// Firmware calls used by the app-data and system-time helpers.
#[allow(dead_code)]
pub(crate) trait AppDataBindings {
    /// # Safety
    /// `handler` must remain valid until it is replaced or cleared.
    unsafe fn set_app_data_handler(&self, handler: AppDataHandler) -> bool;

    /// Clear this package's app-data handler.
    unsafe fn clear_app_data_handler(&self) -> bool;

    /// Return the current firmware tick counter.
    fn system_time_ticks(&self) -> u32;

    /// Return firmware uptime in floating-point seconds.
    fn system_time_seconds(&self) -> f32;

    /// Return the firmware-computed age of a system timestamp in seconds.
    fn timestamp_age_seconds(&self, timestamp: u32) -> f32;

    /// Return the current high-resolution timer instant.
    fn timer_time_now(&self) -> u32;

    /// Return high-resolution elapsed time since a timer instant.
    fn timer_seconds_elapsed_since(&self, timestamp: u32) -> f32;

    /// Return the package `ARG` pointer stored by the firmware loader.
    ///
    /// C map: VESC package `ARG` calls `VESC_IF->get_arg(PROG_ADDR)` in
    /// `third_party/vesc_pkg_lib/vesc_c_if.h:697-700`; firmware resolves that
    /// by matching the loaded image base in
    /// `third_party/vesc/lispBM/lispif_c_lib.c:151-156`.
    fn arg(&self, prog_addr: PackageProgramAddress) -> Option<PackageArgument>;

    /// Return the typed package-state pointer stored in `ARG` for `prog_addr`.
    ///
    /// # Safety
    ///
    /// The firmware argument must point to a live `T`, and the caller must
    /// coordinate all shared and mutable access to that value.
    unsafe fn arg_state_ptr<T: 'static>(
        &self,
        prog_addr: PackageProgramAddress,
    ) -> Option<NonNull<T>> {
        self.arg(prog_addr)
            // SAFETY: the caller guarantees that `ARG` points to a live `T`.
            .map(|argument| unsafe { argument.state_ptr() })
    }

    /// # Safety
    ///
    /// `data` must point to at least `len` bytes that remain valid for the duration
    /// of the firmware call.
    unsafe fn send_app_data(&self, data: *const u8, len: u32);

    /// Send app-data bytes through the firmware callback.
    fn send_app_data_bytes(&self, data: &[u8]) -> bool {
        u32::try_from(data.len())
            .ok()
            .filter(|_| data.len() <= MAX_APP_DATA_PAYLOAD_LEN)
            .map(|len| {
                // SAFETY: `data` is a live slice of `len` readable bytes for the
                // duration of this call.
                unsafe { self.send_app_data(data.as_ptr(), len) }
            })
            .is_some()
    }
}

impl<B: AppDataBindings + ?Sized> AppDataBindings for &B {
    unsafe fn set_app_data_handler(&self, handler: AppDataHandler) -> bool {
        // SAFETY: the caller guarantees that the handler remains valid until
        // firmware replaces or clears it; forwarding it does not shorten that lifetime.
        unsafe { (**self).set_app_data_handler(handler) }
    }

    unsafe fn clear_app_data_handler(&self) -> bool {
        // SAFETY: the caller guarantees that the live firmware binding may
        // clear this package's registered handler.
        unsafe { (**self).clear_app_data_handler() }
    }

    fn system_time_ticks(&self) -> u32 {
        (**self).system_time_ticks()
    }

    fn system_time_seconds(&self) -> f32 {
        (**self).system_time_seconds()
    }

    fn timestamp_age_seconds(&self, timestamp: u32) -> f32 {
        (**self).timestamp_age_seconds(timestamp)
    }

    fn timer_time_now(&self) -> u32 {
        (**self).timer_time_now()
    }

    fn timer_seconds_elapsed_since(&self, timestamp: u32) -> f32 {
        (**self).timer_seconds_elapsed_since(timestamp)
    }

    fn arg(&self, prog_addr: PackageProgramAddress) -> Option<PackageArgument> {
        (**self).arg(prog_addr)
    }

    unsafe fn send_app_data(&self, data: *const u8, len: u32) {
        // SAFETY: the caller guarantees that `data` remains readable for
        // `len` bytes while the delegated firmware call runs.
        unsafe { (**self).send_app_data(data, len) }
    }
}

/// Firmware calls used by VESC Tool custom-config callback registration.
pub(crate) trait CustomConfigBindings {
    /// Register package-owned custom-config callbacks.
    ///
    /// Float Out Boy `v1.2.1` registers `get_cfg`, `set_cfg`, and `get_cfg_xml` at
    /// `src/main.c:2456`; the VESC function-table slot is declared in
    /// `vesc_pkg_lib/vesc_c_if.h:549-552`.
    ///
    /// # Safety
    ///
    /// Must only be called while the firmware `VESC_IF` table is valid. The
    /// callbacks must remain valid until package stop clears them or firmware
    /// replaces them.
    unsafe fn register_custom_config(
        &self,
        get_cfg: CustomConfigGet,
        set_cfg: CustomConfigSet,
        get_cfg_xml: CustomConfigXml,
    );

    /// Register package-owned custom-config callbacks.
    ///
    /// # Safety
    ///
    /// Must only be called while the firmware `VESC_IF` table is valid. All
    /// three function pointers must be valid, executable callbacks matching
    /// VESC's C ABI and must remain valid until package stop clears them or
    /// firmware replaces them.
    unsafe fn register_custom_config_callbacks(
        &self,
        get_cfg: CustomConfigGet,
        set_cfg: CustomConfigSet,
        get_cfg_xml: CustomConfigXml,
    ) {
        // SAFETY: the caller upholds the live-table and callback-lifetime
        // preconditions required by `register_custom_config`.
        unsafe { self.register_custom_config(get_cfg, set_cfg, get_cfg_xml) }
    }

    /// Clear this package's custom-config callbacks.
    unsafe fn clear_custom_configs(&self);
}

impl<B: CustomConfigBindings + ?Sized> CustomConfigBindings for &B {
    unsafe fn register_custom_config(
        &self,
        get_cfg: CustomConfigGet,
        set_cfg: CustomConfigSet,
        get_cfg_xml: CustomConfigXml,
    ) {
        // SAFETY: the caller guarantees a live firmware table and callbacks
        // that remain valid until they are cleared or replaced.
        unsafe { (**self).register_custom_config(get_cfg, set_cfg, get_cfg_xml) }
    }

    unsafe fn clear_custom_configs(&self) {
        // SAFETY: the caller guarantees that the live firmware table owns this
        // package's custom-config registrations.
        unsafe { (**self).clear_custom_configs() }
    }
}

/// Firmware calls used by package-owned IMU read callbacks.
pub(crate) trait ImuReadCallbackBindings {
    /// Register a package-owned IMU read callback.
    ///
    /// Float Out Boy `v1.2.1` registers `imu_ref_callback` at `src/main.c:2455`;
    /// that callback updates the balance filter at `src/main.c:760-764`.
    ///
    /// # Safety
    ///
    /// Must only be called while the firmware `VESC_IF` table is valid. The
    /// callback must remain valid until package stop clears it or firmware
    /// replaces it.
    unsafe fn set_imu_read_callback(&self, callback: ImuReadCallback);

    /// Register a package-owned IMU read callback.
    ///
    /// # Safety
    ///
    /// Must only be called while the firmware `VESC_IF` table is valid.
    /// `callback` must be a valid, executable function pointer matching VESC's
    /// IMU callback C ABI and must remain valid until package stop clears it or
    /// firmware replaces it.
    unsafe fn set_imu_read_callback_handler(&self, callback: ImuReadCallback) {
        // SAFETY: the caller upholds the live-table and callback-lifetime
        // preconditions required by `set_imu_read_callback`.
        unsafe { self.set_imu_read_callback(callback) }
    }

    /// Clear this package's IMU callback.
    unsafe fn clear_imu_read_callback(&self);
}

impl<B: ImuReadCallbackBindings + ?Sized> ImuReadCallbackBindings for &B {
    unsafe fn set_imu_read_callback(&self, callback: ImuReadCallback) {
        // SAFETY: the caller guarantees a live firmware table and a callback
        // that remains valid until firmware clears or replaces it.
        unsafe { (**self).set_imu_read_callback(callback) }
    }

    unsafe fn clear_imu_read_callback(&self) {
        // SAFETY: the caller guarantees that the live firmware table owns this
        // package's IMU callback registration.
        unsafe { (**self).clear_imu_read_callback() }
    }
}

/// Concrete bindings that forward calls into the live `vescpkg-rs-sys` ABI.
#[derive(Clone, Copy)]
pub struct RealBindings;

impl LbmBindings for RealBindings {
    unsafe fn add_extension(&self, name: *const c_char, handler: ExtensionHandler) -> bool {
        // SAFETY: the caller guarantees `name` is a valid NUL-terminated string
        // and `handler` obeys the firmware extension callback C ABI.
        unsafe { crate::ffi::lbm_add_extension(name, handler) }
    }

    unsafe fn is_number(&self, value: LbmValue) -> bool {
        // SAFETY: the caller guarantees `value` is a live firmware `LispBM` value.
        unsafe { crate::ffi::lbm_is_number(value) }
    }

    unsafe fn decode_i32(&self, value: LbmValue) -> i32 {
        // SAFETY: the caller guarantees `value` is a live firmware `LispBM` value.
        unsafe { crate::ffi::lbm_dec_as_i32(value) }
    }

    unsafe fn decode_f32(&self, value: LbmValue) -> f32 {
        // SAFETY: the caller guarantees `value` is a live firmware `LispBM` value.
        unsafe { crate::ffi::lbm_dec_as_float(value) }
    }

    #[cfg(target_arch = "arm")]
    fn encode_true(&self) -> LbmValue {
        // SAFETY: `lbm_enc_sym_true` reads the firmware's static symbol constant
        // through the initialized `VESC_IF` table.
        unsafe { crate::ffi::lbm_enc_sym_true() }
    }

    #[cfg(target_arch = "arm")]
    fn encode_nil(&self) -> LbmValue {
        // SAFETY: `lbm_enc_sym_nil` reads the firmware's static symbol constant
        // through the initialized `VESC_IF` table.
        unsafe { crate::ffi::lbm_enc_sym_nil() }
    }
}

impl CustomConfigBindings for RealBindings {
    unsafe fn register_custom_config(
        &self,
        get_cfg: CustomConfigGet,
        set_cfg: CustomConfigSet,
        get_cfg_xml: CustomConfigXml,
    ) {
        // SAFETY: the caller guarantees a live `VESC_IF` table and valid
        // callbacks that outlive the registration.
        unsafe { crate::ffi::conf_custom_add_config(get_cfg, set_cfg, get_cfg_xml) };
    }

    unsafe fn clear_custom_configs(&self) {
        // SAFETY: the caller guarantees a live `VESC_IF` table and exclusive
        // teardown of this package's custom-config registrations.
        unsafe { crate::ffi::conf_custom_clear_configs() };
    }
}

impl AppDataBindings for RealBindings {
    unsafe fn set_app_data_handler(&self, handler: AppDataHandler) -> bool {
        // SAFETY: the caller guarantees `handler` remains valid until replaced
        // or cleared by firmware.
        unsafe { crate::ffi::set_app_data_handler(Some(handler)) }
    }

    unsafe fn clear_app_data_handler(&self) -> bool {
        // SAFETY: the caller guarantees a live `VESC_IF` table when clearing
        // this package's registered app-data handler.
        let _ = unsafe { crate::ffi::set_app_data_handler(None) };
        true
    }

    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "fallback tick conversion matches ChibiOS 10 kHz systime_t range"
    )]
    fn system_time_ticks(&self) -> u32 {
        // SAFETY: `system_time_ticks` takes no pointers and reads the
        // firmware's monotonic tick counter through `VESC_IF`, falling back to
        // `system_time()` on pre-6.06 tables where `system_time_ticks` is absent.
        unsafe { crate::ffi::system_time_ticks() }
            .unwrap_or_else(|| (self.system_time_seconds() * 10_000.0) as u32)
    }

    fn system_time_seconds(&self) -> f32 {
        // SAFETY: `system_time` takes no pointers and reads
        // firmware uptime through `VESC_IF`.
        unsafe { crate::ffi::system_time() }
    }

    fn timestamp_age_seconds(&self, timestamp: u32) -> f32 {
        // SAFETY: `ts_to_age_s` takes a scalar tick value with
        // no pointer preconditions.
        unsafe { crate::ffi::ts_to_age_s(timestamp) }
    }

    fn timer_time_now(&self) -> u32 {
        // SAFETY: `timer_time_now` takes no pointers and reads the
        // firmware high-resolution timer counter through `VESC_IF`.
        unsafe { crate::ffi::timer_time_now() }
    }

    fn timer_seconds_elapsed_since(&self, timestamp: u32) -> f32 {
        // SAFETY: `timer_seconds_elapsed_since` takes a scalar timer value
        // with no pointer preconditions.
        unsafe { crate::ffi::timer_seconds_elapsed_since(timestamp) }
    }

    fn arg(&self, prog_addr: PackageProgramAddress) -> Option<PackageArgument> {
        // SAFETY: `get_arg` accepts a loaded package base address and
        // returns either null or the loader's argument pointer slot.
        let slot = unsafe { crate::ffi::get_arg(prog_addr.get()) };
        // SAFETY: a non-null slot is loader-owned storage for one pointer; reading
        // copies the pointer value without taking ownership of the slot.
        let arg = unsafe { core::ptr::NonNull::new(slot)?.as_ptr().read() };
        core::ptr::NonNull::new(arg).map(PackageArgument::new)
    }

    unsafe fn send_app_data(&self, data: *const u8, len: u32) {
        // SAFETY: the caller guarantees `data` points to `len` readable bytes
        // for the duration of the firmware call.
        unsafe { crate::ffi::send_app_data(data.cast_mut(), len) };
    }
}

impl ImuReadCallbackBindings for RealBindings {
    unsafe fn set_imu_read_callback(&self, callback: ImuReadCallback) {
        // SAFETY: the caller guarantees a live `VESC_IF` table and a callback
        // that remains valid until cleared or replaced.
        unsafe { crate::ffi::imu_set_read_callback(Some(callback)) };
    }

    unsafe fn clear_imu_read_callback(&self) {
        // SAFETY: the caller guarantees a live `VESC_IF` table when clearing
        // this package's IMU read callback.
        unsafe { crate::ffi::imu_set_read_callback(None) };
    }
}
