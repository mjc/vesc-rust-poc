use core::cell::UnsafeCell;
use core::ptr::NonNull;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
use super::FirmwareRuntimeHeader;
use super::RuntimeLifecycle;
use super::mutex::{RuntimeMutex, RuntimeMutexGuard};
#[cfg(target_arch = "arm")]
use super::{
    firmware_runtime_header_from_untyped, firmware_runtime_untyped_data_recorder_claimed,
    firmware_runtime_untyped_gpio_leases, update_firmware_callbacks,
};

#[cfg(target_arch = "arm")]
const APP_DATA_CALLBACK: u8 = 1;
#[cfg(target_arch = "arm")]
const CUSTOM_CONFIG_CALLBACKS: u8 = 1 << 1;
#[cfg(target_arch = "arm")]
const IMU_CALLBACK: u8 = 1 << 2;

#[derive(Clone, Copy, Default)]
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) struct CallbackRegistrations {
    pub(super) app_data: bool,
    pub(super) custom_config: bool,
    pub(super) imu: bool,
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
impl CallbackRegistrations {
    const fn new() -> Self {
        Self {
            app_data: false,
            custom_config: false,
            imu: false,
        }
    }

    pub(crate) fn clear_registered<B>(self, bindings: &B)
    where
        B: crate::bindings::AppDataBindings
            + crate::bindings::CustomConfigBindings
            + crate::bindings::ImuReadCallbackBindings,
    {
        if self.imu {
            // SAFETY: this clears the package callback recorded in `self`.
            unsafe { bindings.clear_imu_read_callback() };
        }
        if self.app_data {
            // SAFETY: this clears the package callback recorded in `self`.
            let _ = unsafe { bindings.clear_app_data_handler() };
        }
        if self.custom_config {
            // SAFETY: this clears the package callbacks recorded in `self`.
            unsafe { bindings.clear_custom_configs() };
        }
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn release_host_slots(self) {
        if self.app_data {
            release_app_data_registration();
        }
        if self.custom_config {
            release_custom_config_registration();
        }
    }
}

pub(crate) const MAX_TERMINAL_PROBE_PREFIX: usize = 63;

pub(crate) struct ProbePatternSlot {
    pub(crate) len: AtomicU8,
    pub(crate) bytes: [AtomicU8; MAX_TERMINAL_PROBE_PREFIX],
}

impl ProbePatternSlot {
    #[cfg(not(target_arch = "arm"))]
    pub(crate) const fn new() -> Self {
        Self {
            len: AtomicU8::new(0),
            bytes: [const { AtomicU8::new(0) }; MAX_TERMINAL_PROBE_PREFIX],
        }
    }

    pub(crate) fn clear(&self) {
        self.len.store(0, Ordering::Release);
    }

    pub(crate) fn active_len(&self) -> usize {
        usize::from(self.len.load(Ordering::Acquire)).min(self.bytes.len())
    }
}

pub(crate) struct RuntimeProbeState {
    #[cfg(feature = "provisional-bulk-eeprom")]
    pub(crate) fw_version_reply: AtomicU32,
    #[cfg(feature = "provisional-bulk-eeprom")]
    pub(crate) provisional_bulk_eeprom_state: AtomicU8,
    pub(crate) terminal_state: AtomicU32,
    pub(crate) deadline_started_timer: AtomicU32,
    pub(crate) deadline_budget_ms: AtomicU32,
    pub(crate) primary_prefix: ProbePatternSlot,
    pub(crate) primary_contains: ProbePatternSlot,
    pub(crate) secondary_prefix: ProbePatternSlot,
    pub(crate) reject_prefix: ProbePatternSlot,
}

impl RuntimeProbeState {
    #[cfg(not(target_arch = "arm"))]
    pub(crate) const fn new() -> Self {
        Self {
            #[cfg(feature = "provisional-bulk-eeprom")]
            fw_version_reply: AtomicU32::new(0),
            #[cfg(feature = "provisional-bulk-eeprom")]
            provisional_bulk_eeprom_state: AtomicU8::new(0),
            terminal_state: AtomicU32::new(0),
            deadline_started_timer: AtomicU32::new(0),
            deadline_budget_ms: AtomicU32::new(0),
            primary_prefix: ProbePatternSlot::new(),
            primary_contains: ProbePatternSlot::new(),
            secondary_prefix: ProbePatternSlot::new(),
            reject_prefix: ProbePatternSlot::new(),
        }
    }

    #[cfg(target_arch = "arm")]
    /// Initialize `dst` directly in place so large pattern arrays are never staged on the init stack.
    ///
    /// # Safety
    /// `dst` must point to writable, aligned storage for `RuntimeProbeState`.
    pub(crate) unsafe fn init_in_place(dst: *mut Self) {
        // SAFETY: every field in `RuntimeProbeState` is an `AtomicU8`, `AtomicU32`,
        // or `[AtomicU8; N]` wrapper whose all-zero representation is `0`.
        unsafe { dst.write_bytes(0, 1) };
    }

    pub(crate) const fn as_state(&self) -> &Self {
        self
    }
}

/// Shared mutex-protected runtime metadata (threads and callback registrations)
/// embedded in both host [`super::RuntimeSlot`] and ARM `FirmwareRuntimePayload`.
pub(super) struct RuntimePayloadMeta {
    pub(super) state_lock: RuntimeMutex,
    pub(super) threads: UnsafeCell<Option<crate::thread::ThreadGroup>>,
    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    pub(super) callbacks: UnsafeCell<CallbackRegistrations>,
    #[cfg(target_arch = "arm")]
    pub(super) probe: RuntimeProbeState,
}

// SAFETY: `threads` and `callbacks` are only accessed while `state_lock` is held.
unsafe impl Sync for RuntimePayloadMeta {}

impl RuntimePayloadMeta {
    #[cfg(not(target_arch = "arm"))]
    pub(super) const fn new_const() -> Self {
        Self {
            state_lock: RuntimeMutex::new_const(),
            threads: UnsafeCell::new(None),
            #[cfg(any(test, feature = "test-support"))]
            callbacks: UnsafeCell::new(CallbackRegistrations::new()),
        }
    }

    #[cfg(any(test, target_arch = "arm"))]
    /// Initialize `dst` directly in place without staging `RuntimeProbeState` on the stack.
    ///
    /// # Safety
    /// `dst` must point to writable, aligned storage for `RuntimePayloadMeta`.
    pub(super) unsafe fn init_in_place(dst: *mut Self) {
        // SAFETY: caller provides writable aligned storage for `RuntimePayloadMeta`.
        unsafe {
            (&raw mut (*dst).state_lock).write(RuntimeMutex::new());
            (&raw mut (*dst).threads).write(UnsafeCell::new(None));
            (&raw mut (*dst).callbacks).write(UnsafeCell::new(CallbackRegistrations::new()));
            #[cfg(target_arch = "arm")]
            RuntimeProbeState::init_in_place(&raw mut (*dst).probe);
        }
    }

    pub(super) fn lock(&self) -> RuntimeMutexGuard<'_> {
        self.state_lock.lock()
    }

    pub(super) fn install_threads(
        &self,
        lifecycle: &RuntimeLifecycle,
        threads: &mut Option<crate::thread::ThreadGroup>,
    ) -> bool {
        let _borrow = self.lock();
        if !lifecycle.is_admitting() {
            return false;
        }
        // SAFETY: `self.state_lock` prevents any simultaneous access to `self.threads`.
        let slot = unsafe { &mut *self.threads.get() };
        if slot.is_some() {
            false
        } else {
            *slot = threads.take();
            true
        }
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    pub(super) fn take_threads(&self) -> Option<crate::thread::ThreadGroup> {
        let _borrow = self.lock();
        // SAFETY: `self.state_lock` prevents any simultaneous access to `self.threads`.
        unsafe { &mut *self.threads.get() }.take()
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    pub(super) fn update_callbacks(
        &self,
        lifecycle: &RuntimeLifecycle,
        update: impl FnOnce(&mut CallbackRegistrations),
    ) -> bool {
        let _borrow = self.lock();
        if !lifecycle.is_admitting() {
            return false;
        }
        // SAFETY: `self.state_lock` prevents any simultaneous access to `self.callbacks`.
        update(unsafe { &mut *self.callbacks.get() });
        true
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    pub(super) fn take_callbacks(&self) -> CallbackRegistrations {
        let _borrow = self.lock();
        // SAFETY: `self.state_lock` prevents any simultaneous access to `self.callbacks`.
        core::mem::take(unsafe { &mut *self.callbacks.get() })
    }
}

/// Disable every typed callback trampoline owned by the SDK before package
/// state is torn down. Raw callback registration remains an explicit unsafe
/// escape hatch and is not touched by this fail-closed gate.
#[cfg(all(not(target_arch = "arm"), feature = "test-support", not(test)))]
pub(crate) fn disable_callback_dispatch() {
    crate::can_bus::disable_callback_dispatch();
    crate::commands::disable_callback_dispatch();
    crate::encoder::disable_callback_dispatch();
    crate::imu::disable_callback_dispatch();
    crate::packet::disable_callback_dispatch();
    crate::pwm::disable_callback_dispatch();
    crate::terminal::disable_callback_dispatch();
}

#[cfg(not(target_arch = "arm"))]
static APP_DATA_REGISTRATION_LIVE: AtomicBool = AtomicBool::new(false);
#[cfg(not(target_arch = "arm"))]
static CUSTOM_CONFIG_REGISTRATION_LIVE: AtomicBool = AtomicBool::new(false);

/// Claim the package-global app-data callback slot.
pub(crate) fn claim_app_data_registration() -> bool {
    #[cfg(target_arch = "arm")]
    {
        // The firmware app-data setter returns a registration result on ARM;
        // avoid adding writable package statics to the flat image.
        true
    }
    #[cfg(not(target_arch = "arm"))]
    {
        APP_DATA_REGISTRATION_LIVE
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_ok()
    }
}

/// Release a failed or stopped app-data callback registration.
pub(crate) fn release_app_data_registration() {
    #[cfg(not(target_arch = "arm"))]
    APP_DATA_REGISTRATION_LIVE.store(false, Ordering::Release);
}

/// Claim the package-global custom-config callback slot.
pub(crate) fn claim_custom_config_registration() -> bool {
    #[cfg(target_arch = "arm")]
    {
        // The pinned custom-config registration slot has no status return;
        // collision detection remains a provider/firmware boundary on ARM.
        true
    }
    #[cfg(not(target_arch = "arm"))]
    {
        CUSTOM_CONFIG_REGISTRATION_LIVE
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_ok()
    }
}

/// Release a failed or stopped custom-config callback registration.
pub(crate) fn release_custom_config_registration() {
    #[cfg(not(target_arch = "arm"))]
    CUSTOM_CONFIG_REGISTRATION_LIVE.store(false, Ordering::Release);
}

/// Release callback slots owned by the package lifecycle.
#[cfg(target_arch = "arm")]
pub(crate) fn release_callback_registrations() {
    release_app_data_registration();
    release_custom_config_registration();
}

#[cfg(not(target_arch = "arm"))]
#[cfg(any(test, feature = "test-support"))]
#[derive(Clone, Copy)]
pub(crate) struct CallbackRecorder {
    state: NonNull<core::ffi::c_void>,
    header: NonNull<FirmwareRuntimeHeader>,
    finish_start: unsafe fn(NonNull<core::ffi::c_void>, bool) -> bool,
    app_data: unsafe fn(NonNull<core::ffi::c_void>) -> bool,
    clear_app_data: unsafe fn(NonNull<core::ffi::c_void>) -> bool,
    custom_config: unsafe fn(NonNull<core::ffi::c_void>) -> bool,
    clear_custom_config: unsafe fn(NonNull<core::ffi::c_void>) -> bool,
    imu: unsafe fn(NonNull<core::ffi::c_void>) -> bool,
}

#[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
#[derive(Clone, Copy)]
pub(crate) struct CallbackRecorder;

#[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
impl CallbackRecorder {
    pub(crate) fn new<T: crate::PackageRuntimeState>(_: NonNull<T>) -> Self {
        Self
    }

    pub(crate) const fn finish_start(self, started: bool) -> bool {
        started
    }

    pub(crate) const fn record_app_data(self) -> bool {
        true
    }

    pub(crate) const fn clear_app_data(self) -> bool {
        true
    }

    pub(crate) const fn record_custom_config(self) -> bool {
        true
    }

    pub(crate) const fn clear_custom_config(self) -> bool {
        true
    }

    pub(crate) const fn record_imu(self) -> bool {
        true
    }
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
impl CallbackRecorder {
    pub(crate) fn new<T: crate::PackageRuntimeState>(
        state: NonNull<T>,
        header: NonNull<FirmwareRuntimeHeader>,
    ) -> Self {
        unsafe fn app_data<T: crate::PackageRuntimeState>(
            state: NonNull<core::ffi::c_void>,
        ) -> bool {
            T::runtime_store().record_app_data_callback(state.cast())
        }
        unsafe fn clear_app_data<T: crate::PackageRuntimeState>(
            state: NonNull<core::ffi::c_void>,
        ) -> bool {
            T::runtime_store().clear_app_data_registration(state.cast())
        }
        unsafe fn finish_start<T: crate::PackageRuntimeState>(
            state: NonNull<core::ffi::c_void>,
            started: bool,
        ) -> bool {
            T::runtime_store().finish_start(state.cast(), started)
        }
        unsafe fn custom_config<T: crate::PackageRuntimeState>(
            state: NonNull<core::ffi::c_void>,
        ) -> bool {
            T::runtime_store().record_custom_config_callbacks(state.cast())
        }
        unsafe fn clear_custom_config<T: crate::PackageRuntimeState>(
            state: NonNull<core::ffi::c_void>,
        ) -> bool {
            T::runtime_store().clear_custom_config_registration(state.cast())
        }
        unsafe fn imu<T: crate::PackageRuntimeState>(state: NonNull<core::ffi::c_void>) -> bool {
            T::runtime_store().record_imu_callback(state.cast())
        }

        Self {
            state: state.cast(),
            header,
            finish_start: finish_start::<T>,
            app_data: app_data::<T>,
            clear_app_data: clear_app_data::<T>,
            custom_config: custom_config::<T>,
            clear_custom_config: clear_custom_config::<T>,
            imu: imu::<T>,
        }
    }

    pub(crate) fn finish_start(self, started: bool) -> bool {
        // SAFETY: `new` pairs this erased pointer with the matching `T` function.
        let running = unsafe { (self.finish_start)(self.state, started) };
        // SAFETY: `self.header` points to the live `FirmwareRuntimeHeader` allocated
        // for this package generation.
        let _ = unsafe { self.header.as_ref() }
            .lifecycle
            .finish_start(running);
        running
    }

    pub(crate) fn record_app_data(self) -> bool {
        // SAFETY: `new` pairs this erased pointer with the matching `T` function.
        unsafe { (self.app_data)(self.state) }
    }

    pub(crate) fn clear_app_data(self) -> bool {
        // SAFETY: `new` pairs this erased pointer with the matching `T` function.
        unsafe { (self.clear_app_data)(self.state) }
    }

    pub(crate) fn record_custom_config(self) -> bool {
        // SAFETY: `new` pairs this erased pointer with the matching `T` function.
        unsafe { (self.custom_config)(self.state) }
    }

    pub(crate) fn clear_custom_config(self) -> bool {
        // SAFETY: `new` pairs this erased pointer with the matching `T` function.
        unsafe { (self.clear_custom_config)(self.state) }
    }

    pub(crate) fn record_imu(self) -> bool {
        // SAFETY: `new` pairs this erased pointer with the matching `T` function.
        unsafe { (self.imu)(self.state) }
    }
}

#[cfg(target_arch = "arm")]
#[derive(Clone, Copy)]
pub(crate) struct CallbackRecorder(NonNull<core::ffi::c_void>);

#[cfg(target_arch = "arm")]
impl CallbackRecorder {
    pub(crate) fn new<T: crate::PackageRuntimeState>(handle: NonNull<T>) -> Self {
        Self(handle.cast())
    }

    pub(crate) fn gpio_leases(self) -> Option<&'static AtomicU32> {
        // SAFETY: `CallbackRecorder::new` receives the live `FirmwareRuntimeHeader` pointer.
        unsafe { firmware_runtime_untyped_gpio_leases(self.0) }
    }

    pub(crate) fn data_recorder_claimed(self) -> Option<&'static AtomicBool> {
        // SAFETY: `CallbackRecorder::new` receives the live `FirmwareRuntimeHeader` pointer.
        unsafe { firmware_runtime_untyped_data_recorder_claimed(self.0) }
    }

    fn update(self, flag: u8, registered: bool) -> bool {
        // SAFETY: `CallbackRecorder::new` receives the live `FirmwareRuntimeHeader` pointer.
        unsafe {
            update_firmware_callbacks(self.0, |callbacks| match flag {
                APP_DATA_CALLBACK => callbacks.app_data = registered,
                CUSTOM_CONFIG_CALLBACKS => callbacks.custom_config = registered,
                IMU_CALLBACK => callbacks.imu = registered,
                _ => {}
            })
        }
    }

    pub(crate) fn finish_start(self, started: bool) -> bool {
        // SAFETY: this recorder retains the live `FirmwareRuntimeHeader` pointer.
        let Some(header) = (unsafe { firmware_runtime_header_from_untyped(self.0) }) else {
            return false;
        };
        header.lifecycle.finish_start(started)
    }

    pub(crate) fn record_app_data(self) -> bool {
        self.update(APP_DATA_CALLBACK, true)
    }

    pub(crate) fn clear_app_data(self) -> bool {
        self.update(APP_DATA_CALLBACK, false)
    }

    pub(crate) fn record_custom_config(self) -> bool {
        self.update(CUSTOM_CONFIG_CALLBACKS, true)
    }

    pub(crate) fn clear_custom_config(self) -> bool {
        self.update(CUSTOM_CONFIG_CALLBACKS, false)
    }

    pub(crate) fn record_imu(self) -> bool {
        self.update(IMU_CALLBACK, true)
    }
}
