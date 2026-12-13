use core::cell::UnsafeCell;
use core::ptr::NonNull;
#[cfg(target_arch = "arm")]
use core::sync::atomic::{AtomicBool, AtomicU32};
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::{AtomicBool, Ordering};

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
use super::FirmwareRuntimeHeader;
use super::RuntimeLifecycle;
use super::mutex::{RuntimeMutex, RuntimeMutexGuard};
#[cfg(target_arch = "arm")]
use super::{
    firmware_runtime_header_from_untyped, firmware_runtime_untyped_data_recorder_claimed,
    firmware_runtime_untyped_gpio_leases, update_firmware_callbacks,
};

/// One firmware singleton. ARM tracks ownership in the loader's runtime
/// payload. Host tests additionally share a simulated firmware table.
#[derive(Clone, Copy)]
pub(crate) enum CallbackSlot {
    AppData,
    CustomConfig,
    Imu,
}

impl CallbackSlot {
    fn conflict(self) -> crate::PackageStartError {
        match self {
            Self::AppData => crate::PackageStartError::AppDataHandlerAlreadyRegistered,
            Self::CustomConfig => crate::PackageStartError::CustomConfigHandlerAlreadyRegistered,
            Self::Imu => crate::PackageStartError::ImuHandlerAlreadyRegistered,
        }
    }

    #[cfg(not(target_arch = "arm"))]
    fn host_owner(self) -> &'static AtomicBool {
        static APP_DATA: AtomicBool = AtomicBool::new(false);
        static CUSTOM_CONFIG: AtomicBool = AtomicBool::new(false);
        static IMU: AtomicBool = AtomicBool::new(false);
        match self {
            Self::AppData => &APP_DATA,
            Self::CustomConfig => &CUSTOM_CONFIG,
            Self::Imu => &IMU,
        }
    }

    #[cfg(not(target_arch = "arm"))]
    fn release(self) {
        self.host_owner().store(false, Ordering::Release);
    }
}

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
        if self.imu {
            CallbackSlot::Imu.release();
        }
        if self.app_data {
            CallbackSlot::AppData.release();
        }
        if self.custom_config {
            CallbackSlot::CustomConfig.release();
        }
    }
}

/// Shared mutex-protected runtime metadata (threads and callback registrations)
/// embedded in both host [`super::RuntimeSlot`] and ARM `FirmwareRuntimePayload`.
pub(super) struct RuntimePayloadMeta {
    pub(super) state_lock: RuntimeMutex,
    pub(super) threads: UnsafeCell<Option<crate::thread::ThreadGroup>>,
    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    pub(super) callbacks: UnsafeCell<CallbackRegistrations>,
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
    pub(super) fn new() -> Self {
        Self {
            state_lock: RuntimeMutex::new(),
            threads: UnsafeCell::new(None),
            callbacks: UnsafeCell::new(CallbackRegistrations::new()),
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
    // Return the previous value, or None when the lifecycle disallows changes.
    pub(super) fn update_callback(
        &self,
        lifecycle: &RuntimeLifecycle,
        slot: CallbackSlot,
        registered: bool,
    ) -> Option<bool> {
        let _borrow = self.lock();
        if !lifecycle.is_admitting() {
            return None;
        }
        // SAFETY: state_lock excludes all other access to the callback record.
        let callbacks = unsafe { &mut *self.callbacks.get() };
        let flag = match slot {
            CallbackSlot::AppData => &mut callbacks.app_data,
            CallbackSlot::CustomConfig => &mut callbacks.custom_config,
            CallbackSlot::Imu => &mut callbacks.imu,
        };
        Some(core::mem::replace(flag, registered))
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

impl CallbackRecorder {
    /// Reserve before calling a firmware setter so a second registration
    /// cannot overwrite the handler that teardown is responsible for.
    pub(crate) fn claim(self, slot: CallbackSlot) -> Result<(), crate::PackageStartError> {
        #[cfg(not(target_arch = "arm"))]
        slot.host_owner()
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .map_err(|_| slot.conflict())?;

        match self.update(slot, true) {
            Some(false) => Ok(()),
            Some(true) => Err(slot.conflict()),
            None => {
                #[cfg(not(target_arch = "arm"))]
                slot.release();
                // Preserve the public rejection error for app-data setters.
                Err(match slot {
                    CallbackSlot::AppData => crate::PackageStartError::AppDataHandlerRejected,
                    _ => crate::PackageStartError::LoaderUnavailable,
                })
            }
        }
    }

    /// The caller has already unregistered the callback or its setter failed.
    pub(crate) fn rollback(self, slot: CallbackSlot) {
        let _ = self.update(slot, false);
        #[cfg(not(target_arch = "arm"))]
        slot.release();
    }
}

#[cfg(not(target_arch = "arm"))]
#[cfg(any(test, feature = "test-support"))]
#[derive(Clone, Copy)]
pub(crate) struct CallbackRecorder {
    state: NonNull<core::ffi::c_void>,
    header: NonNull<FirmwareRuntimeHeader>,
    finish_start: unsafe fn(NonNull<core::ffi::c_void>, bool) -> bool,
    update: fn(NonNull<core::ffi::c_void>, CallbackSlot, bool) -> Option<bool>,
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

    const fn update(self, _: CallbackSlot, _: bool) -> Option<bool> {
        Some(false)
    }
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
impl CallbackRecorder {
    pub(crate) fn new<T: crate::PackageRuntimeState>(
        state: NonNull<T>,
        header: NonNull<FirmwareRuntimeHeader>,
    ) -> Self {
        fn update<T: crate::PackageRuntimeState>(
            state: NonNull<core::ffi::c_void>,
            slot: CallbackSlot,
            registered: bool,
        ) -> Option<bool> {
            T::runtime_store().update_callback(state.cast(), slot, registered)
        }
        unsafe fn finish_start<T: crate::PackageRuntimeState>(
            state: NonNull<core::ffi::c_void>,
            started: bool,
        ) -> bool {
            T::runtime_store().finish_start(state.cast(), started)
        }
        Self {
            state: state.cast(),
            header,
            finish_start: finish_start::<T>,
            update: update::<T>,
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

    fn update(self, slot: CallbackSlot, registered: bool) -> Option<bool> {
        (self.update)(self.state, slot, registered)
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

    fn update(self, slot: CallbackSlot, registered: bool) -> Option<bool> {
        // SAFETY: the recorder holds this startup generation's live header.
        unsafe { update_firmware_callbacks(self.0, slot, registered) }
    }

    pub(crate) fn finish_start(self, started: bool) -> bool {
        // SAFETY: this recorder retains the live `FirmwareRuntimeHeader` pointer.
        let Some(header) = (unsafe { firmware_runtime_header_from_untyped(self.0) }) else {
            return false;
        };
        header.lifecycle.finish_start(started)
    }
}
