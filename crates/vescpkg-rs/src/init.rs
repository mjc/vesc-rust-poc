//! Native VESC package loader helpers shared across package payloads.

use crate::ffi;
use crate::runtime::CallbackRecorder;
use core::any::TypeId;

const MAX_CUSTOM_CONFIG_LEN: usize = 510;

#[cfg(test)]
fn state_allocation_size<T>() -> Option<usize> {
    core::mem::size_of::<T>()
        .max(1)
        .checked_add(core::mem::align_of::<T>() - 1)
}

#[cfg(all(not(test), target_arch = "arm"))]
fn state_allocation_size<T>() -> Option<usize> {
    crate::runtime::firmware_runtime_allocation_size::<T>()
}

#[cfg(test)]
fn align_state_pointer<T>(
    allocation: core::ptr::NonNull<core::ffi::c_void>,
) -> core::ptr::NonNull<T> {
    let align = core::mem::align_of::<T>();
    let aligned = allocation
        .as_ptr()
        .map_addr(|address| (address + align - 1) & !(align - 1))
        .cast::<T>();
    // SAFETY: `allocation` is non-null and rounding up to `align` stays non-null.
    unsafe { core::ptr::NonNull::new_unchecked(aligned) }
}

#[cfg(all(not(test), target_arch = "arm"))]
fn align_state_pointer<T>(
    allocation: core::ptr::NonNull<core::ffi::c_void>,
) -> core::ptr::NonNull<T> {
    // SAFETY: startup passes the allocation sized by `state_allocation_size::<T>`.
    unsafe { crate::runtime::firmware_runtime_state_pointer(allocation) }
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
unsafe fn destroy_owned_package_state<T>(state: core::ptr::NonNull<T>) {
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        // SAFETY: the caller exclusively owns the initialized state.
        unsafe { state.as_ptr().drop_in_place() };
        // VESC cannot unregister LispBM extensions or quiesce callbacks that
        // already loaded this ARG. Keep the allocation as a STOPPED admission
        // tombstone; late callbacks inspect it without touching dropped `T`.
    }
    #[cfg(not(target_arch = "arm"))]
    {
        // SAFETY: host startup allocated this state with `Box::into_raw`.
        drop(unsafe { crate::rust_alloc::boxed::Box::from_raw(state.as_ptr()) });
    }
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
unsafe fn quiesce_package_callbacks_and_threads<T: crate::PackageRuntimeState>(
    state: core::ptr::NonNull<T>,
) {
    #[cfg(not(target_arch = "arm"))]
    let _ = state;
    crate::runtime::release_callback_registrations();
    crate::gpio::reset_leases();
    #[cfg(target_arch = "arm")]
    // SAFETY: the caller supplies the live package state pointer allocated with
    // a `FirmwareRuntime` header immediately preceding `T`.
    unsafe {
        crate::runtime::reset_firmware_runtime_gpio_leases(state);
        crate::runtime::disable_firmware_runtime_callback_dispatch(state);
    };
    #[cfg(all(not(target_arch = "arm"), feature = "test-support"))]
    crate::runtime::disable_callback_dispatch();
    #[cfg(all(not(test), any(feature = "test-support", target_arch = "arm")))]
    {
        #[cfg(not(target_arch = "arm"))]
        {
            T::runtime_store()
                .take_callbacks(state)
                .clear_registered(&crate::bindings::RealBindings);
            if let Some(threads) = T::runtime_store().take_threads(state) {
                threads.terminate_reverse(&crate::thread::ThreadApi::new(
                    crate::thread::RealThreadBindings,
                ));
            }
        }
        #[cfg(target_arch = "arm")]
        {
            crate::PackageStateStore::<T>::take_callbacks(state)
                .clear_registered(&crate::bindings::RealBindings);
            if let Some(threads) = crate::PackageStateStore::<T>::take_threads(state) {
                threads.terminate_reverse(&crate::thread::ThreadApi::new(
                    crate::thread::RealThreadBindings,
                ));
            }
        }
    }
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
unsafe extern "C" fn stop_owned_package_state<T: crate::PackageRuntimeState>(
    arg: *mut core::ffi::c_void,
) {
    let Some(mut state) = core::ptr::NonNull::new(arg.cast::<T>()) else {
        return;
    };
    #[cfg(not(target_arch = "arm"))]
    let runtime = T::runtime_store();
    #[cfg(not(target_arch = "arm"))]
    if !runtime.begin_stop(state) {
        return;
    }
    #[cfg(target_arch = "arm")]
    if !crate::PackageStateStore::<T>::begin_stop(state) {
        return;
    }
    // SAFETY: begin-stop admission exclusively owns this live state.
    unsafe { quiesce_package_callbacks_and_threads(state) };
    #[cfg(not(target_arch = "arm"))]
    runtime.finish_stop(state);
    #[cfg(target_arch = "arm")]
    crate::PackageStateStore::<T>::finish_stop(state);
    // SAFETY: stop owns the live state exclusively after callback and thread draining.
    let disposition = unsafe { state.as_mut() }.stop();
    if matches!(disposition, crate::PackageStopDisposition::Drop) {
        // SAFETY: stop owns the state exclusively and reported it safe to destroy.
        unsafe { destroy_owned_package_state(state) };
    }
}

unsafe extern "C" fn stop_package(_arg: *mut core::ffi::c_void) {
    #[cfg(test)]
    {
        record_stop_call_for_tests();
    }
}

/// Install the package stop hook into loader metadata.
fn install_stop_hook(info: *mut ffi::LibInfo) -> Result<(), PackageStartError> {
    // SAFETY: startup receives exclusive loader metadata for this operation.
    let Some(info) = (unsafe { crate::loader_info_mut(info) }) else {
        return Err(PackageStartError::LoaderUnavailable);
    };
    if info.stop_fun.is_some() {
        return Err(PackageStartError::StateAlreadyInstalled);
    }
    info.stop_fun = Some(crate::firmware::stop_handler_for_loader(info, stop_package));
    Ok(())
}

/// Failure while preparing package startup against firmware loader metadata.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum PackageStartError {
    /// The firmware did not provide loader metadata for this package.
    LoaderUnavailable,
    /// Firmware could not allocate the requested package state.
    AllocationFailed,
    /// Package startup already installed runtime state.
    StateAlreadyInstalled,
    /// A state-backed operation named a different runtime state type.
    StateTypeMismatch,
    /// Firmware could not start every requested package thread.
    ThreadSpawnFailed,
    /// Package startup already installed its firmware thread group.
    ThreadsAlreadyInstalled,
    /// Firmware rejected the package app-data handler.
    AppDataHandlerRejected,
    /// Another package already owns the app-data callback slot.
    AppDataHandlerAlreadyRegistered,
    /// Another package already owns the custom-config callback slots.
    CustomConfigHandlerAlreadyRegistered,
    /// Serialized custom config cannot fit in the firmware packet buffer.
    CustomConfigTooLarge,
    /// Extension registration requires a retained package image.
    PackageNotRetained,
    /// Firmware rejected at least one required `LispBM` extension.
    ExtensionRegistrationIncomplete,
}

impl core::fmt::Display for PackageStartError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::LoaderUnavailable => "package loader metadata is unavailable",
            Self::AllocationFailed => "firmware could not allocate package state",
            Self::StateAlreadyInstalled => "package state is already installed",
            Self::StateTypeMismatch => "package operation uses the wrong state type",
            Self::ThreadSpawnFailed => "firmware could not spawn a package thread",
            Self::ThreadsAlreadyInstalled => "package threads are already installed",
            Self::AppDataHandlerRejected => "firmware rejected the app-data handler",
            Self::AppDataHandlerAlreadyRegistered => {
                "another package already owns the app-data handler"
            }
            Self::CustomConfigHandlerAlreadyRegistered => {
                "another package already owns the custom-config handlers"
            }
            Self::CustomConfigTooLarge => "custom config exceeds the firmware packet limit",
            Self::PackageNotRetained => "package image is not retained",
            Self::ExtensionRegistrationIncomplete => {
                "firmware rejected a required LispBM extension"
            }
        })
    }
}

impl core::error::Error for PackageStartError {}

impl From<crate::ThreadWorkingAreaSizeError> for PackageStartError {
    fn from(_: crate::ThreadWorkingAreaSizeError) -> Self {
        Self::ThreadSpawnFailed
    }
}

/// Safe startup context for package authors.
///
/// VESC can load up to ten native libraries in one Lisp package, but its IMU,
/// app-data, and custom-config callbacks are package-global singleton slots.
/// One coordinator library must own those registrations for the package;
/// secondary libraries must communicate through that owner instead of replacing
/// the global handlers.
pub struct PackageStart<'info> {
    info: *mut crate::LoaderInfo,
    state_type: Option<TypeId>,
    callback_recorder: Option<CallbackRecorder>,
    extension_image_pinned: bool,
    data_recorder_buffer_taken: bool,
    _info: core::marker::PhantomData<&'info mut crate::LoaderInfo>,
}

fn register_resolved_app_data<B: crate::bindings::AppDataBindings>(
    handler: ffi::AppDataHandler,
    recorder: CallbackRecorder,
    bindings: &B,
) -> Result<(), PackageStartError> {
    if !crate::runtime::claim_app_data_registration() {
        return Err(PackageStartError::AppDataHandlerAlreadyRegistered);
    }
    if !recorder.record_app_data() {
        crate::runtime::release_app_data_registration();
        return Err(PackageStartError::AppDataHandlerRejected);
    }
    // SAFETY: the handler is a static package function and remains registered
    // until package cleanup clears it.
    if unsafe { bindings.set_app_data_handler(handler) } {
        return Ok(());
    }
    let _ = recorder.clear_app_data();
    crate::runtime::release_app_data_registration();
    Err(PackageStartError::AppDataHandlerRejected)
}

impl<'info> PackageStart<'info> {
    #[cfg(all(not(test), target_arch = "arm"))]
    fn runtime_gpio_leases(&self) -> Option<&'static core::sync::atomic::AtomicU32> {
        let _ = self.state_type?;
        self.callback_recorder?.gpio_leases()
    }

    /// Access firmware capabilities during startup.
    #[cfg(not(test))]
    #[must_use]
    pub fn firmware(&self) -> crate::Firmware {
        #[cfg(target_arch = "arm")]
        {
            crate::Firmware::from_gpio_leases(self.runtime_gpio_leases())
        }
        #[cfg(not(target_arch = "arm"))]
        {
            crate::Firmware::new()
        }
    }

    /// Access firmware capabilities during startup.
    #[cfg(test)]
    #[must_use]
    pub fn firmware(&self) -> crate::Firmware {
        crate::Firmware::test()
    }

    /// Build a startup context tied to borrowed loader metadata.
    #[doc(hidden)]
    pub fn from_info(info: &'info mut crate::LoaderInfo) -> Self {
        Self {
            info,
            state_type: None,
            callback_recorder: None,
            extension_image_pinned: false,
            data_recorder_buffer_taken: false,
            _info: core::marker::PhantomData,
        }
    }

    /// Build a startup context from the firmware ABI pointer.
    pub(crate) unsafe fn from_raw(info: *mut crate::LoaderInfo) -> Self {
        Self {
            info,
            state_type: None,
            callback_recorder: None,
            extension_image_pinned: false,
            data_recorder_buffer_taken: false,
            _info: core::marker::PhantomData,
        }
    }

    /// Run one startup firmware-effect phase.
    ///
    /// The effect permission cannot escape this closure or overlap a mutable
    /// runtime-state phase through this startup context.
    pub fn with_effects<R>(
        &mut self,
        operation: impl for<'effects> FnOnce(&'effects crate::FirmwareEffects) -> R,
    ) -> R {
        #[cfg(all(not(test), target_arch = "arm"))]
        {
            crate::FirmwareEffects::with_gpio_leases(self.runtime_gpio_leases(), operation)
        }
        #[cfg(not(all(not(test), target_arch = "arm")))]
        {
            crate::FirmwareEffects::with(operation)
        }
    }

    #[cfg(test)]
    pub(crate) fn from_lib_info(info: &'info mut ffi::LibInfo) -> Self {
        Self {
            info: core::ptr::from_mut(info).cast(),
            state_type: None,
            callback_recorder: None,
            extension_image_pinned: false,
            data_recorder_buffer_taken: false,
            _info: core::marker::PhantomData,
        }
    }

    fn raw_info_mut(&mut self) -> Option<&mut ffi::LibInfo> {
        // SAFETY: `PackageStart` owns the exclusive loader borrow for `'info`.
        unsafe { crate::loader_info_mut(self.info.cast()) }
    }

    /// Take this lifecycle's recorder buffer on compatible special firmware.
    ///
    /// The linked firmware exposes one global buffer without a claim service.
    /// Only one native recorder package may be loaded at a time.
    pub fn take_data_recorder_buffer(&mut self) -> Option<crate::FirmwareDataRecorderBuffer> {
        if self.state_type.is_none()
            || core::mem::replace(&mut self.data_recorder_buffer_taken, true)
        {
            return None;
        }
        #[cfg(target_arch = "arm")]
        {
            let claimed = self.callback_recorder?.data_recorder_claimed()?;
            crate::FirmwareDataRecorderBuffer::discover(claimed)
        }
        #[cfg(not(target_arch = "arm"))]
        {
            None
        }
    }

    /// Install the default package stop hook into loader metadata.
    ///
    /// C map: the loader stores this callback in `LibInfo.stop_fun` at
    /// `third_party/float-out-boy/vesc_pkg_lib/vesc_c_if.h:675-677`; the matching
    /// package state is later exposed through `ARG` at `:698-699`.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when loader metadata is unavailable.
    pub fn install_stop_hook(&mut self) -> Result<(), PackageStartError> {
        install_stop_hook(self.info.cast())?;
        Ok(())
    }

    /// Allocate loader-owned package state and publish it for callbacks.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when allocation or state installation fails.
    pub fn install_runtime_state<T: crate::PackageRuntimeState>(
        &mut self,
        state_value: T,
    ) -> Result<(), PackageStartError> {
        self.install_runtime_state_using(
            |state| {
                state.write(state_value);
            },
            |state, allocation| {
                #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
                {
                    // SAFETY: this allocation owns `state` until package stop.
                    unsafe { T::runtime_store().install_owned(state, allocation) }
                }
                #[cfg(target_arch = "arm")]
                {
                    // SAFETY: this allocation owns `state` until package stop.
                    unsafe { crate::PackageStateStore::<T>::install_owned(state, allocation) }
                }
                #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
                {
                    let _ = (state, allocation);
                    false
                }
            },
        )
    }

    /// Allocate and initialize package state directly in its final storage.
    ///
    /// Use this for state too large to materialize on the loader's stack. The
    /// initializer writes one field at a time into the firmware allocation.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when loader validation, allocation, or
    /// state installation fails.
    #[cfg(feature = "in-place-init")]
    pub fn install_runtime_state_in_place<T, I>(&mut self, init: I) -> Result<(), PackageStartError>
    where
        T: crate::PackageRuntimeState + Unpin,
        I: pin_init::Init<T, core::convert::Infallible>,
    {
        self.install_runtime_state_using(
            |state| {
                // SAFETY: both allocation paths keep this slot stable until
                // initialization completes, and `T: Unpin` ends the temporary
                // pin before the state is exposed through the runtime store.
                let state = unsafe { pin_init::PinUninit::new(state) };
                let Ok(ready) = state.init(init) else {
                    unreachable!("infallible initializer failed")
                };
                let _ = core::pin::Pin::into_inner(ready.into_inner());
            },
            |state, allocation| {
                #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
                {
                    // SAFETY: this allocation owns `state` until package stop.
                    unsafe { T::runtime_store().install_owned(state, allocation) }
                }
                #[cfg(target_arch = "arm")]
                {
                    // SAFETY: this allocation owns `state` until package stop.
                    unsafe { crate::PackageStateStore::<T>::install_owned(state, allocation) }
                }
                #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
                {
                    let _ = (state, allocation);
                    false
                }
            },
        )
    }

    /// Allocate loader-owned package state, publish it, then initialize it in place.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when state installation or lookup fails.
    pub fn install_runtime_state_with<T: crate::PackageRuntimeState>(
        &mut self,
        state_value: T,
        initialize: impl FnOnce(&mut T),
    ) -> Result<(), PackageStartError> {
        self.install_runtime_state(state_value)?;
        self.with_runtime_state(initialize)
            .ok_or(PackageStartError::StateTypeMismatch)
    }

    fn install_runtime_state_using<T: crate::PackageRuntimeState>(
        &mut self,
        initialize: impl FnOnce(&mut core::mem::MaybeUninit<T>),
        install: impl FnOnce(&mut T, core::ptr::NonNull<core::ffi::c_void>) -> bool,
    ) -> Result<(), PackageStartError> {
        let info = self
            .raw_info_mut()
            .ok_or(PackageStartError::LoaderUnavailable)?;
        // VESC marks loader slots free by clearing `stop_fun`; it intentionally
        // leaves the previous package's `arg` behind when reusing the slot.
        if info.stop_fun.is_some() {
            return Err(PackageStartError::StateAlreadyInstalled);
        }

        #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
        {
            let _ = (initialize, install);
            Err(PackageStartError::LoaderUnavailable)
        }

        #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
        {
            #[cfg(target_arch = "arm")]
            let (mut state_ptr, allocation) = {
                let bytes =
                    state_allocation_size::<T>().ok_or(PackageStartError::AllocationFailed)?;
                // SAFETY: `VESC_IF` is live during package startup; `vesc_malloc`
                // returns null or an owned block of `bytes` bytes.
                let allocation = core::ptr::NonNull::new(unsafe { crate::ffi::vesc_malloc(bytes) })
                    .ok_or(PackageStartError::AllocationFailed)?;
                let state = align_state_pointer::<T>(allocation);
                // SAFETY: the aligned allocation has space for one uninitialized `T`.
                let slot = unsafe { state.cast::<core::mem::MaybeUninit<T>>().as_mut() };
                initialize(slot);
                (state, allocation)
            };
            #[cfg(target_arch = "arm")]
            // SAFETY: the state was initialized immediately above and is exclusively owned.
            let state = unsafe { state_ptr.as_mut() };

            #[cfg(not(target_arch = "arm"))]
            let mut owned_state = {
                // A user-provided in-place initializer may panic after initializing
                // pinned fields. Leak the allocation during unwinding so their drop
                // guarantee is not violated; device panics already do not unwind.
                let mut state =
                    core::mem::ManuallyDrop::new(crate::rust_alloc::boxed::Box::<T>::new_uninit());
                initialize(&mut state);
                // SAFETY: initialization completed, so ownership can leave the
                // unwind guard and become a normal initialized box.
                let state = unsafe { core::mem::ManuallyDrop::take(&mut state) };
                // SAFETY: every internal initializer writes one complete `T`.
                unsafe { state.assume_init() }
            };
            #[cfg(not(target_arch = "arm"))]
            let state = owned_state.as_mut();
            #[cfg(not(target_arch = "arm"))]
            let allocation = core::ptr::NonNull::from(&mut *state).cast();

            let state_ptr = core::ptr::from_mut(state);
            if !install(state, allocation) {
                #[cfg(target_arch = "arm")]
                {
                    // SAFETY: installation failed before publishing the initialized state.
                    unsafe { state_ptr.drop_in_place() };
                    // SAFETY: `allocation` was returned by `vesc_malloc` above
                    // and was not published to any firmware callback.
                    unsafe { crate::ffi::vesc_free(allocation.as_ptr()) };
                }
                return Err(PackageStartError::StateAlreadyInstalled);
            }
            info.arg = state_ptr.cast();
            info.stop_fun = Some(crate::firmware::stop_handler_for_loader(
                info,
                stop_owned_package_state::<T>,
            ));
            let callback_recorder = CallbackRecorder::new(core::ptr::NonNull::from(&mut *state));
            #[cfg(not(target_arch = "arm"))]
            let _ = crate::rust_alloc::boxed::Box::into_raw(owned_state);
            self.state_type = Some(TypeId::of::<T>());
            self.callback_recorder = Some(callback_recorder);
            Ok(())
        }
    }

    /// Commit a successful package start, or stop and roll back a failed start.
    ///
    /// An image that has already published a LispBM extension cannot be rolled
    /// back because VESC does not expose extension removal through `VESC_IF`.
    /// Such an image remains loaded until the package-wide Lisp restart.
    ///
    /// C map: VESC uses the init result as the Lisp load result, but selects a
    /// reusable loader slot by `stop_fun == NULL` and only clears that field on
    /// unload/stop (`lispBM/lispif_c_lib.c:1087-1155`). Float Out Boy returns false
    /// for allocation and thread-spawn failures (`src/main.c:2664-2702`), so a
    /// failed Rust start must both run its stop hook and release the loader slot.
    #[doc(hidden)]
    #[must_use]
    pub fn finish_start(mut self, started: bool) -> bool {
        // VESC_IF can add LispBM extensions but cannot remove them. Once a
        // handler is published, keep its native image and runtime alive until
        // the package-wide Lisp restart resets the extension table.
        let started = started || self.extension_image_pinned;
        #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
        let running = self
            .callback_recorder
            .map_or(started, |recorder| recorder.finish_start(started));
        #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
        let running = started;
        if !running && let Some(info) = self.raw_info_mut() {
            let arg = info.arg;
            if let Some(stop) = info.stop_fun.take() {
                // SAFETY: the loader stored this stop function together with its `ARG`.
                // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
                unsafe { stop(arg) };
            }
        }
        running
    }

    fn state_type_matches<T: 'static>(&self) -> bool {
        self.state_type == Some(TypeId::of::<T>())
    }

    /// Run startup work with loader-owned package state.
    pub fn with_runtime_state<T: crate::PackageRuntimeState, R>(
        &mut self,
        operation: impl FnOnce(&mut T) -> R,
    ) -> Option<R> {
        if !self.state_type_matches::<T>() {
            return None;
        }
        let state = self
            .raw_info_mut()
            .and_then(|info| core::ptr::NonNull::new(info.arg.cast::<T>()))?;
        let expected = crate::runtime::ExpectedState::Exact(state);
        #[cfg(not(target_arch = "arm"))]
        {
            T::runtime_store().with_expected_mut(expected, operation)
        }
        #[cfg(target_arch = "arm")]
        {
            crate::PackageStateStore::<T>::with_expected_mut(expected, operation)
        }
    }

    /// Start and retain package-owned firmware threads.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when a thread cannot be spawned or retained.
    #[cfg(not(test))]
    pub fn spawn_threads<T: crate::PackageRuntimeState, const N: usize>(
        &mut self,
        specs: [crate::ThreadSpec<T>; N],
    ) -> Result<(), PackageStartError> {
        self.spawn_threads_with_bindings(specs, crate::thread::RealThreadBindings)
    }

    pub(crate) fn spawn_threads_with_bindings<T, B, const N: usize>(
        &mut self,
        specs: [crate::ThreadSpec<T>; N],
        bindings: B,
    ) -> Result<(), PackageStartError>
    where
        T: crate::PackageRuntimeState,
        B: crate::thread::ThreadBindings,
    {
        if !self.state_type_matches::<T>() {
            return Err(PackageStartError::StateTypeMismatch);
        }
        let state = self
            .raw_info_mut()
            .and_then(|info| core::ptr::NonNull::new(info.arg.cast::<T>()))
            .ok_or(PackageStartError::LoaderUnavailable)?;
        let expected = crate::runtime::ExpectedState::Exact(state);
        #[cfg(not(target_arch = "arm"))]
        T::runtime_store()
            .with_expected(expected, |_| ())
            .ok_or(PackageStartError::LoaderUnavailable)?;
        #[cfg(target_arch = "arm")]
        crate::PackageStateStore::<T>::with_expected(expected, |_| ())
            .ok_or(PackageStartError::LoaderUnavailable)?;
        let threads = crate::thread::ThreadApi::new(&bindings)
            .spawn_threads(specs, state)
            .ok_or(PackageStartError::ThreadSpawnFailed)?;
        let mut threads = Some(threads);
        #[cfg(not(target_arch = "arm"))]
        let installed = T::runtime_store().install_threads(state, &mut threads);
        #[cfg(target_arch = "arm")]
        let installed = crate::PackageStateStore::<T>::install_threads(state, &mut threads);
        if installed {
            Ok(())
        } else {
            if let Some(threads) = threads {
                threads.terminate_reverse(&crate::thread::ThreadApi::new(bindings));
            }
            Err(PackageStartError::ThreadsAlreadyInstalled)
        }
    }

    /// Borrow the loader-backed native image identity for this package.
    pub(crate) fn native_image(&mut self) -> Option<ffi::NativeImage> {
        self.raw_info_mut()
            .map(|info| ffi::NativeImage::from_info(&*info))
    }

    /// Register typed state-backed custom-config callbacks for this package.
    ///
    /// The callback macro supplies concrete package-local symbols. VESC validates and
    /// stores those resolved addresses at `third_party/vesc/conf_custom.c:34-42`.
    pub(crate) fn register_stateful_custom_config_with_bindings<B, T, const LEN: usize>(
        &mut self,
        bindings: &B,
    ) -> Result<(), PackageStartError>
    where
        B: crate::bindings::CustomConfigBindings,
        T: crate::__macro_support::PackageCustomConfigCallback<LEN>,
    {
        if LEN > MAX_CUSTOM_CONFIG_LEN {
            return Err(PackageStartError::CustomConfigTooLarge);
        }
        let image = self
            .native_image()
            .ok_or(PackageStartError::LoaderUnavailable)?;
        if !self.state_type_matches::<T::State>() {
            return Err(PackageStartError::StateTypeMismatch);
        }
        let recorder = self
            .callback_recorder
            .ok_or(PackageStartError::StateTypeMismatch)?;
        if !crate::runtime::claim_custom_config_registration() {
            return Err(PackageStartError::CustomConfigHandlerAlreadyRegistered);
        }
        let (get, set, xml) = T::image_addresses();
        // SAFETY: the callback trait supplies package-local addresses for the
        // matching C ABI function types, and `image` resolves that package.
        let get =
            unsafe { core::mem::transmute::<usize, ffi::CustomConfigGet>(image.resolve_addr(get)) };
        // SAFETY: the same trait contract identifies the set callback address.
        let set =
            unsafe { core::mem::transmute::<usize, ffi::CustomConfigSet>(image.resolve_addr(set)) };
        // SAFETY: the same trait contract identifies the XML callback address.
        let xml =
            unsafe { core::mem::transmute::<usize, ffi::CustomConfigXml>(image.resolve_addr(xml)) };
        let callbacks = (get, set, xml);
        // SAFETY: `VESC_IF` is live during package startup, and all three
        // callbacks are resolved package-local C ABI functions kept live until
        // package stop clears them.
        unsafe {
            bindings.register_custom_config_callbacks(callbacks.0, callbacks.1, callbacks.2);
        }
        if recorder.record_custom_config() {
            Ok(())
        } else {
            // SAFETY: this clears the callbacks registered immediately above.
            unsafe { bindings.clear_custom_configs() };
            crate::runtime::release_custom_config_registration();
            Err(PackageStartError::StateTypeMismatch)
        }
    }

    /// Register this package's typed app-data callback directly with live firmware.
    ///
    /// This claims the package-global app-data callback slot. Call it only from
    /// the package's designated coordinator native library.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when loader metadata is unavailable, state
    /// is missing or mismatched, or firmware rejects or already owns the slot.
    #[cfg(not(test))]
    pub fn register_app_data<T: crate::__macro_support::PackageAppDataCallback>(
        &mut self,
    ) -> Result<(), PackageStartError> {
        self.register_app_data_with_bindings::<T, _>(&crate::bindings::RealBindings)
    }

    fn resolve_app_data_callback<T: crate::__macro_support::PackageAppDataCallback>(
        &mut self,
    ) -> Result<(ffi::AppDataHandler, CallbackRecorder), PackageStartError> {
        let image = self
            .native_image()
            .ok_or(PackageStartError::LoaderUnavailable)?;
        let Some(state_type) = T::state_type() else {
            return Err(PackageStartError::StateTypeMismatch);
        };
        if self.state_type != Some(state_type) {
            return Err(PackageStartError::StateTypeMismatch);
        }
        let recorder = self
            .callback_recorder
            .ok_or(PackageStartError::StateTypeMismatch)?;
        let address = image.resolve_addr(T::image_address());
        // SAFETY: the callback trait supplies an address with the app-data C ABI.
        let handler = unsafe { core::mem::transmute::<usize, ffi::AppDataHandler>(address) };
        Ok((handler, recorder))
    }

    pub(crate) fn register_app_data_with_bindings<T, B>(
        &mut self,
        bindings: &B,
    ) -> Result<(), PackageStartError>
    where
        T: crate::__macro_support::PackageAppDataCallback,
        B: crate::bindings::AppDataBindings,
    {
        let (handler, recorder) = self.resolve_app_data_callback::<T>()?;
        register_resolved_app_data(handler, recorder, bindings)
    }

    /// Register a concrete package-local typed IMU callback.
    ///
    /// This claims the package-global IMU callback slot. Call it only from the
    /// package's designated coordinator native library.
    ///
    /// C map: Float Out Boy registers `imu_ref_callback` at
    /// `third_party/float-out-boy/src/main.c:2454`; VESC stores and invokes it through
    /// `third_party/vesc/imu/imu.c:581-582` and `:704-727`.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when the image, state, or callback slot is invalid.
    #[cfg(not(test))]
    pub fn register_imu_read_callback<T: crate::__macro_support::PackageImuReadCallback>(
        &mut self,
    ) -> Result<(), PackageStartError> {
        self.register_imu_read_callback_with_bindings::<T, _>(&crate::bindings::RealBindings)
    }

    fn register_imu_read_callback_with_bindings<T, B>(
        &mut self,
        bindings: &B,
    ) -> Result<(), PackageStartError>
    where
        T: crate::__macro_support::PackageImuReadCallback,
        B: crate::bindings::ImuReadCallbackBindings,
    {
        let image = self
            .native_image()
            .ok_or(PackageStartError::LoaderUnavailable)?;
        if !self.state_type_matches::<T::State>() {
            return Err(PackageStartError::StateTypeMismatch);
        }
        let recorder = self
            .callback_recorder
            .ok_or(PackageStartError::StateTypeMismatch)?;
        let address = image.resolve_addr(T::image_address());
        // SAFETY: the callback trait supplies an address with the IMU callback C ABI.
        let callback = unsafe { core::mem::transmute::<usize, ffi::ImuReadCallback>(address) };
        // SAFETY: `VESC_IF` is live during package startup, and `callback` is
        // a resolved package-local C ABI function kept live until package stop
        // clears it.
        unsafe { bindings.set_imu_read_callback_handler(callback) };
        if recorder.record_imu() {
            Ok(())
        } else {
            // SAFETY: this clears the callback registered immediately above.
            unsafe { bindings.clear_imu_read_callback() };
            Err(PackageStartError::StateTypeMismatch)
        }
    }

    /// Register this package's typed custom config and app-data callback.
    ///
    /// This claims package-global callback slots. Call it only from the
    /// package's designated coordinator native library.
    ///
    /// The app-data callback is resolved before either firmware call, while
    /// firmware receives custom config before app data.
    ///
    /// C map: Float Out Boy registers custom config and then `on_command_received` at
    /// `third_party/float-out-boy/src/main.c:2455-2456`. VESC stores the app-data
    /// callback at `third_party/vesc/comm/commands.c:1820-1828`.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when callback resolution or registration fails.
    #[cfg(not(test))]
    pub fn register_callbacks<C, A, const LEN: usize>(&mut self) -> Result<(), PackageStartError>
    where
        C: crate::__macro_support::PackageCustomConfigCallback<LEN>,
        A: crate::__macro_support::PackageAppDataCallback,
    {
        self.register_callbacks_with_bindings::<C, A, LEN, _>(&crate::bindings::RealBindings)
    }

    fn register_callbacks_with_bindings<C, A, const LEN: usize, B>(
        &mut self,
        bindings: &B,
    ) -> Result<(), PackageStartError>
    where
        C: crate::__macro_support::PackageCustomConfigCallback<LEN>,
        A: crate::__macro_support::PackageAppDataCallback,
        B: crate::bindings::AppDataBindings + crate::bindings::CustomConfigBindings,
    {
        let (handler, recorder) = self.resolve_app_data_callback::<A>()?;
        self.register_stateful_custom_config_with_bindings::<B, C, LEN>(bindings)?;
        if let Err(error) = register_resolved_app_data(handler, recorder, bindings) {
            // SAFETY: this clears the callbacks registered by the preceding call.
            unsafe { bindings.clear_custom_configs() };
            crate::runtime::release_custom_config_registration();
            let _ = recorder.clear_custom_config();
            return Err(error);
        }
        Ok(())
    }

    /// Register extension descriptors using loader metadata for this package image.
    fn register_extensions_with_lifecycle<B, const N: usize>(
        &mut self,
        lifecycle: &crate::lifecycle_core::PackageLifecycle<B>,
        descriptors: [crate::ExtensionDescriptor; N],
    ) -> Result<crate::ExtensionRegistration, PackageStartError>
    where
        B: crate::bindings::LbmBindings,
    {
        if descriptors.iter().copied().any(|descriptor| {
            descriptor
                .state_type()
                .is_some_and(|state_type| self.state_type != Some(state_type))
        }) {
            return Err(PackageStartError::StateTypeMismatch);
        }
        let info = self
            .raw_info_mut()
            .ok_or(PackageStartError::LoaderUnavailable)?;
        if info.stop_fun.is_none() {
            return Err(PackageStartError::PackageNotRetained);
        }
        // SAFETY: `info` is the loader metadata just installed for this package
        // image, so extension descriptor pointers are resolved against the image
        // that owns them.
        let registration = unsafe {
            lifecycle.register_extensions_from_image(ffi::NativeImage::from_info(info), descriptors)
        };
        self.extension_image_pinned |= registration.registered() != 0;
        Ok(registration)
    }

    /// Register extension descriptors through a lifecycle binding seam, returning partial progress.
    #[cfg(any(test, feature = "test-support"))]
    pub(crate) fn register_extensions_partial_with<B, const N: usize>(
        &mut self,
        lifecycle: &crate::lifecycle_core::PackageLifecycle<B>,
        descriptors: [crate::ExtensionDescriptor; N],
    ) -> Result<crate::ExtensionRegistration, PackageStartError>
    where
        B: crate::bindings::LbmBindings,
    {
        self.register_extensions_with_lifecycle(lifecycle, descriptors)
    }

    /// Register extension descriptors through a lifecycle binding seam, failing unless all succeed.
    #[cfg(test)]
    pub(crate) fn register_extensions_with<B, const N: usize>(
        &mut self,
        lifecycle: &crate::lifecycle_core::PackageLifecycle<B>,
        descriptors: [crate::ExtensionDescriptor; N],
    ) -> Result<(), PackageStartError>
    where
        B: crate::bindings::LbmBindings,
    {
        let registration = self.register_extensions_with_lifecycle(lifecycle, descriptors)?;
        registration
            .is_complete()
            .then_some(())
            .ok_or(PackageStartError::ExtensionRegistrationIncomplete)
    }

    /// Register extension descriptors with the live firmware bindings and report partial acceptance.
    ///
    /// Firmware may accept only part of the table. The returned report exposes
    /// that outcome, and any accepted handler pins this native image until the
    /// package-wide Lisp restart.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when the package image is unavailable or
    /// not retained, or when a stateful descriptor names the wrong state type.
    /// Firmware rejection is reported in the returned
    /// [`crate::ExtensionRegistration`], including when it accepts no descriptors.
    #[cfg(not(test))]
    pub fn register_extensions_partial<const N: usize>(
        &mut self,
        descriptors: [crate::ExtensionDescriptor; N],
    ) -> Result<crate::ExtensionRegistration, PackageStartError> {
        let lifecycle = crate::lifecycle_core::PackageLifecycle::new(crate::bindings::RealBindings);
        self.register_extensions_with_lifecycle(&lifecycle, descriptors)
    }

    /// Register every extension descriptor with the live firmware bindings.
    ///
    /// Any accepted handler still pins this native image until the package-wide
    /// Lisp restart, even if a later descriptor is rejected.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError::ExtensionRegistrationIncomplete`] when
    /// firmware does not accept every requested descriptor, or another
    /// [`PackageStartError`] when the package image is unavailable, not
    /// retained, or mismatches a stateful descriptor's runtime state type.
    #[cfg(not(test))]
    pub fn register_extensions<const N: usize>(
        &mut self,
        descriptors: [crate::ExtensionDescriptor; N],
    ) -> Result<(), PackageStartError> {
        let registration = self.register_extensions_partial(descriptors)?;
        registration
            .is_complete()
            .then_some(())
            .ok_or(PackageStartError::ExtensionRegistrationIncomplete)
    }
}

/// Macro helper adapting package start return values (`Result<(), PackageStartError>` or `Result<S, PackageStartError>`).
#[doc(hidden)]
pub trait __PackageStartReturn<S: crate::PackageRuntimeState> {
    #[doc(hidden)]
    fn __commit(self, start: &mut PackageStart<'_>) -> bool;
}

impl<S: crate::PackageRuntimeState> __PackageStartReturn<S> for Result<(), PackageStartError> {
    fn __commit(self, _start: &mut PackageStart<'_>) -> bool {
        self.is_ok()
    }
}

impl<S: crate::PackageRuntimeState> __PackageStartReturn<S> for Result<S, PackageStartError> {
    fn __commit(self, start: &mut PackageStart<'_>) -> bool {
        match self {
            Ok(state) => start.install_runtime_state(state).is_ok(),
            Err(_) => false,
        }
    }
}

/// Construct the startup context for the exported package entry trampoline.
#[doc(hidden)]
///
/// # Safety
///
/// `info` must be null or point to loader metadata that remains valid for package startup.
pub unsafe fn __package_start_from_raw<'info>(info: *mut crate::LoaderInfo) -> PackageStart<'info> {
    // SAFETY: this entrypoint forwards the loader metadata contract unchanged.
    unsafe { PackageStart::from_raw(info) }
}

/// Define the VESC firmware entrypoints for a package start function.
///
/// Supported forms:
/// - `package_start!(start)`: stateless package (`start(&mut PackageStart<'_>) -> Result<(), PackageStartError>`).
/// - `package_start!(start, State [, stop])`: declares the `PackageStateStore<State>` and accepts either `Result<(), PackageStartError>` (if `start` installs state manually) or `Result<State, PackageStartError>` (auto-installed).
/// - `package_start!(start, State = init [, stop])`: installs `init` before calling `start(&mut PackageStart<'_>) -> Result<(), PackageStartError>`.
#[macro_export]
macro_rules! package_start {
    ($start:path, $state:ty = $init:expr, $stop:path) => {
        static __VESCPKG_PACKAGE_STATE: $crate::PackageStateStore<$state> =
            $crate::PackageStateStore::new();

        impl $crate::PackageRuntimeState for $state {
            fn runtime_store() -> &'static $crate::PackageStateStore<Self> {
                &__VESCPKG_PACKAGE_STATE
            }

            fn stop(&mut self) -> $crate::PackageStopDisposition {
                $stop(self)
            }
        }

        $crate::package_start!(@entry $start, |start: &mut $crate::PackageStart<'_>| {
            start.install_runtime_state::<$state>($init).is_ok() && $start(start).is_ok()
        });
    };
    ($start:path, $state:ty = $init:expr) => {
        static __VESCPKG_PACKAGE_STATE: $crate::PackageStateStore<$state> =
            $crate::PackageStateStore::new();

        impl $crate::PackageRuntimeState for $state {
            fn runtime_store() -> &'static $crate::PackageStateStore<Self> {
                &__VESCPKG_PACKAGE_STATE
            }
        }

        $crate::package_start!(@entry $start, |start: &mut $crate::PackageStart<'_>| {
            start.install_runtime_state::<$state>($init).is_ok() && $start(start).is_ok()
        });
    };
    ($start:path, $state:ty, $stop:path) => {
        static __VESCPKG_PACKAGE_STATE: $crate::PackageStateStore<$state> =
            $crate::PackageStateStore::new();

        impl $crate::PackageRuntimeState for $state {
            fn runtime_store() -> &'static $crate::PackageStateStore<Self> {
                &__VESCPKG_PACKAGE_STATE
            }

            fn stop(&mut self) -> $crate::PackageStopDisposition {
                $stop(self)
            }
        }

        $crate::package_start!(@entry $start, |start: &mut $crate::PackageStart<'_>| {
            $crate::__macro_support::__PackageStartReturn::<$state>::__commit($start(start), start)
        });
    };
    ($start:path, $state:ty) => {
        static __VESCPKG_PACKAGE_STATE: $crate::PackageStateStore<$state> =
            $crate::PackageStateStore::new();

        impl $crate::PackageRuntimeState for $state {
            fn runtime_store() -> &'static $crate::PackageStateStore<Self> {
                &__VESCPKG_PACKAGE_STATE
            }
        }

        $crate::package_start!(@entry $start, |start: &mut $crate::PackageStart<'_>| {
            $crate::__macro_support::__PackageStartReturn::<$state>::__commit($start(start), start)
        });
    };
    ($start:path) => {
        $crate::package_start!(@entry $start, |start: &mut $crate::PackageStart<'_>| {
            $start(start).is_ok()
        });
    };
    (@entry $start:path, $invoke:expr) => {
        #[cfg(all(not(test), target_arch = "arm"))]
        #[used]
        #[unsafe(no_mangle)]
        #[unsafe(link_section = ".program_ptr")]
        pub(crate) static prog_ptr: u32 = 0;

        /// Return this package's loaded image base for stateful callbacks.
        #[cfg(all(not(test), target_arch = "arm"))]
        #[doc(hidden)]
        #[inline(never)]
        #[unsafe(no_mangle)]
        #[unsafe(link_section = ".program_address")]
        pub extern "C" fn __vescpkg_program_address() -> u32 {
            let address: u32;
            // SAFETY: `prog_ptr` is the first word in the package image and
            // this helper is linked into the adjacent program-address section, within the
            // range of Thumb's PC-relative `adr` instruction.
            unsafe {
                core::arch::asm!(
                    "adr {address}, prog_ptr",
                    address = out(reg) address,
                    options(readonly, nostack, preserves_flags),
                );
            }
            address
        }

        /// Firmware loader entrypoint that runs the package start function.
        #[inline(never)]
        #[cfg_attr(not(test), unsafe(no_mangle))]
        extern "C" fn package_lib_init(info: *mut $crate::__macro_support::LoaderInfo) -> bool {
            // SAFETY: firmware invokes `init` with null or an exclusively
            // borrowed `LoaderInfo` valid for the package startup call.
            let mut start = unsafe { $crate::__macro_support::__package_start_from_raw(info) };
            let invoke = $invoke;
            let started = invoke(&mut start);
            start.finish_start(started)
        }

        /// ARM package initializer placed in the firmware init section.
        #[cfg(all(not(test), target_arch = "arm"))]
        #[unsafe(no_mangle)]
        #[unsafe(link_section = ".init_fun")]
        pub extern "C" fn init(info: *mut $crate::__macro_support::LoaderInfo) -> bool {
            package_lib_init(info)
        }
    };
}

#[cfg(test)]
mod test_state {
    use core::sync::atomic::{AtomicUsize, Ordering};

    static INIT_CALLS: AtomicUsize = AtomicUsize::new(0);
    static STOP_CALLS: AtomicUsize = AtomicUsize::new(0);

    pub fn record_init_call() {
        INIT_CALLS.fetch_add(1, Ordering::SeqCst);
    }

    #[cfg(test)]
    pub fn record_stop_call() {
        STOP_CALLS.fetch_add(1, Ordering::SeqCst);
    }

    pub fn reset() {
        INIT_CALLS.store(0, Ordering::SeqCst);
        STOP_CALLS.store(0, Ordering::SeqCst);
    }

    pub fn init_calls() -> usize {
        INIT_CALLS.load(Ordering::SeqCst)
    }

    #[cfg(test)]
    pub fn stop_calls() -> usize {
        STOP_CALLS.load(Ordering::SeqCst)
    }
}

#[cfg(test)]
fn record_stop_call_for_tests() {
    test_state::record_stop_call();
}

/// Test helper that mirrors the device `package_lib_init` stop-hook path.
#[cfg(test)]
pub fn init_for_tests(info: *mut ffi::LibInfo) -> Result<(), PackageStartError> {
    let result = install_stop_hook(info);
    test_state::record_init_call();
    result
}

/// Resets the package init call counter used by tests.
#[cfg(test)]
pub fn reset_init_call_count_for_tests() {
    test_state::reset();
}

/// Returns how many times the package init entrypoint has been called in tests.
#[cfg(test)]
pub fn init_call_count_for_tests() -> usize {
    test_state::init_calls()
}

/// Returns how many times the package stop hook has been called in tests.
#[cfg(test)]
pub fn stop_call_count_for_tests() -> usize {
    test_state::stop_calls()
}

#[cfg(test)]
mod tests {
    use super::{
        PackageStartError, align_state_pointer, init_for_tests, install_stop_hook,
        reset_init_call_count_for_tests, state_allocation_size,
    };
    use crate::ffi;
    use crate::test_support::FakeAppDataBindings;
    use core::sync::atomic::{AtomicUsize, Ordering};

    struct TestPackageImuRead;
    struct WrongPackageImuRead;

    static TEST_IMU_STATE: crate::PackageStateStore<TestImuState> = crate::PackageStateStore::new();
    static OWNED_STATE: crate::PackageStateStore<OwnedState> = crate::PackageStateStore::new();
    static OWNED_STATE_STOPS: AtomicUsize = AtomicUsize::new(0);
    static OWNED_STATE_DROPS: AtomicUsize = AtomicUsize::new(0);
    static RETAINED_STATE: crate::PackageStateStore<RetainedState> =
        crate::PackageStateStore::new();
    static RETAINED_STATE_DROPS: AtomicUsize = AtomicUsize::new(0);
    static FAILED_STATE: crate::PackageStateStore<FailedState> = crate::PackageStateStore::new();
    static FAILED_STATE_DROPS: AtomicUsize = AtomicUsize::new(0);
    static EXTENSION_REGISTRATION_STATE: crate::PackageStateStore<ExtensionRegistrationState> =
        crate::PackageStateStore::new();
    static REGISTRATION_STATE: crate::PackageStateStore<RegistrationState> =
        crate::PackageStateStore::new();
    static RELOAD_STATE: crate::PackageStateStore<ReloadState> = crate::PackageStateStore::new();
    static SPAWN_STATE: crate::PackageStateStore<SpawnState> = crate::PackageStateStore::new();

    #[cfg_attr(feature = "in-place-init", pin_init::pin_init)]
    struct OwnedState(u32);
    struct RetainedState;
    struct FailedState;
    struct ExtensionRegistrationState;
    struct RegistrationState;
    struct ReloadState;
    struct SpawnState;
    struct TestImuState;
    struct WrongImuState;

    mod failing_entrypoint {
        fn start(_: &mut crate::PackageStart<'_>) -> Result<(), crate::PackageStartError> {
            Err(crate::PackageStartError::LoaderUnavailable)
        }

        crate::package_start!(start);

        pub(super) fn run(info: &mut crate::LoaderInfo) -> bool {
            package_lib_init(info)
        }
    }

    impl crate::PackageRuntimeState for ExtensionRegistrationState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &EXTENSION_REGISTRATION_STATE
        }
    }

    impl crate::PackageRuntimeState for TestImuState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &TEST_IMU_STATE
        }
    }

    impl crate::PackageRuntimeState for WrongImuState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            unreachable!("registration rejects the mismatched type before callback dispatch")
        }
    }

    impl crate::PackageRuntimeState for ReloadState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &RELOAD_STATE
        }
    }

    impl crate::PackageRuntimeState for RegistrationState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &REGISTRATION_STATE
        }
    }

    impl crate::PackageRuntimeState for SpawnState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &SPAWN_STATE
        }
    }

    #[repr(align(64))]
    struct AlignedState([u8; 64]);

    #[test]
    fn state_allocation_preserves_alignment_and_supports_zero_sized_state() {
        assert_eq!(AlignedState([0; 64]).0.len(), 64);
        assert_eq!(state_allocation_size::<AlignedState>(), Some(127));
        assert_eq!(state_allocation_size::<()>(), Some(1));

        let allocation = core::ptr::NonNull::new(65_usize as *mut core::ffi::c_void).unwrap();
        assert_eq!(
            align_state_pointer::<AlignedState>(allocation).as_ptr() as usize,
            128
        );
    }

    impl crate::PackageRuntimeState for OwnedState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &OWNED_STATE
        }

        fn stop(&mut self) -> crate::PackageStopDisposition {
            OWNED_STATE_STOPS.fetch_add(1, Ordering::Relaxed);
            crate::PackageStopDisposition::Drop
        }
    }

    impl crate::PackageRuntimeState for RetainedState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &RETAINED_STATE
        }

        fn stop(&mut self) -> crate::PackageStopDisposition {
            crate::PackageStopDisposition::Retain
        }
    }

    impl Drop for RetainedState {
        fn drop(&mut self) {
            RETAINED_STATE_DROPS.fetch_add(1, Ordering::Relaxed);
        }
    }

    impl crate::PackageRuntimeState for FailedState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &FAILED_STATE
        }
    }

    impl Drop for FailedState {
        fn drop(&mut self) {
            FAILED_STATE_DROPS.fetch_add(1, Ordering::Relaxed);
        }
    }

    impl Drop for OwnedState {
        fn drop(&mut self) {
            OWNED_STATE_DROPS.fetch_add(1, Ordering::Relaxed);
        }
    }

    impl crate::ImuReadHandler for TestPackageImuRead {
        type State = TestImuState;

        fn read(
            _context: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _sample: crate::ImuReadSample,
        ) {
        }
    }

    // SAFETY: `stubs::imu_read_callback` has the exact VESC IMU callback C ABI.
    unsafe impl crate::__macro_support::PackageImuReadCallback for TestPackageImuRead {
        fn image_address() -> usize {
            crate::test_support::stubs::imu_read_callback as *const () as usize
        }
    }

    impl crate::ImuReadHandler for WrongPackageImuRead {
        type State = WrongImuState;

        fn read(
            _context: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _sample: crate::ImuReadSample,
        ) {
        }
    }

    // SAFETY: `stubs::imu_read_callback` has the exact VESC IMU callback C ABI.
    unsafe impl crate::__macro_support::PackageImuReadCallback for WrongPackageImuRead {
        fn image_address() -> usize {
            crate::test_support::stubs::imu_read_callback as *const () as usize
        }
    }

    static CALLBACK_REGISTRATION_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    #[test]
    fn package_init_records_device_initialization() {
        reset_init_call_count_for_tests();

        assert_eq!(
            init_for_tests(core::ptr::null_mut()),
            Err(PackageStartError::LoaderUnavailable)
        );
        assert_eq!(super::init_call_count_for_tests(), 1);
    }

    #[test]
    fn package_init_installs_a_stop_hook() {
        reset_init_call_count_for_tests();
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };

        assert_eq!(init_for_tests(&raw mut info), Ok(()));

        let stop_fun = info.stop_fun.expect("stop hook");
        // SAFETY: `stop_fun` and `info.arg` were installed by `init_for_tests`.
        unsafe {
            stop_fun(info.arg);
        }
        assert_eq!(super::stop_call_count_for_tests(), 1);
    }

    #[test]
    fn package_entrypoint_propagates_start_failure() {
        let mut info = crate::LoaderInfo::new();

        assert!(!failing_entrypoint::run(&mut info));
    }

    #[test]
    fn install_stop_hook_rejects_null_loader_metadata() {
        assert_eq!(
            install_stop_hook(core::ptr::null_mut()),
            Err(PackageStartError::LoaderUnavailable)
        );
    }

    #[test]
    fn package_start_owns_runtime_state_until_stop() {
        OWNED_STATE_STOPS.store(0, Ordering::Relaxed);
        OWNED_STATE_DROPS.store(0, Ordering::Relaxed);
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);

        assert_eq!(start.install_runtime_state(OwnedState(37)), Ok(()));
        assert_eq!(
            start.install_runtime_state(OwnedState(99)),
            Err(super::PackageStartError::StateAlreadyInstalled)
        );
        assert_eq!(
            start.with_runtime_state::<OwnedState, _>(|state| state.0),
            Some(37)
        );
        assert_eq!(
            OWNED_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
            Some(37)
        );

        let stop = start
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("owned state stop hook");
        let arg = start.raw_info_mut().unwrap().arg;
        assert!(start.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };

        assert_eq!(OWNED_STATE_STOPS.load(Ordering::Relaxed), 1);
        assert_eq!(OWNED_STATE_DROPS.load(Ordering::Relaxed), 2);
        assert_eq!(
            OWNED_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
            None
        );
    }

    #[cfg(feature = "in-place-init")]
    #[test]
    fn runtime_state_initializer_writes_final_storage() {
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);

        assert_eq!(
            start.install_runtime_state_in_place(pin_init::init_pin!(OwnedState(41))),
            Ok(())
        );
        assert_eq!(
            start.with_runtime_state::<OwnedState, _>(|state| state.0),
            Some(41)
        );

        assert!(!start.finish_start(false));
    }

    #[test]
    fn package_stop_can_retain_state_when_hardware_cannot_quiesce() {
        RETAINED_STATE_DROPS.store(0, Ordering::Relaxed);
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);
        assert_eq!(start.install_runtime_state(RetainedState), Ok(()));
        let stop = start
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("retained state stop hook");
        let arg = start.raw_info_mut().unwrap().arg;
        assert!(start.finish_start(true));

        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };

        assert_eq!(RETAINED_STATE_DROPS.load(Ordering::Relaxed), 0);
        assert_eq!(
            RETAINED_STATE.with_expected(crate::runtime::ExpectedState::Any, |_| ()),
            None
        );

        let mut replacement_info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut replacement = super::PackageStart::from_lib_info(&mut replacement_info);
        assert_eq!(replacement.install_runtime_state(RetainedState), Ok(()));
        let replacement_stop = replacement
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("replacement retained state stop hook");
        let replacement_arg = replacement.raw_info_mut().unwrap().arg;
        assert!(replacement.finish_start(true));
        assert_eq!(
            RETAINED_STATE.with_expected(crate::runtime::ExpectedState::Any, |_| ()),
            Some(())
        );
        // SAFETY: `replacement_stop` and `replacement_arg` were installed immediately above.
        unsafe { replacement_stop(replacement_arg) };
        assert_eq!(
            RETAINED_STATE.with_expected(crate::runtime::ExpectedState::Any, |_| ()),
            None
        );
        assert_eq!(RETAINED_STATE_DROPS.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn package_start_initializes_runtime_state_after_installing_it() {
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);

        assert_eq!(
            start.install_runtime_state_with(OwnedState(37), |state| state.0 = 42),
            Ok(())
        );
        assert!(!start.raw_info_mut().unwrap().arg.is_null());
        assert_eq!(
            start.with_runtime_state::<OwnedState, _>(|state| state.0),
            Some(42)
        );

        let stop = start.raw_info_mut().unwrap().stop_fun.unwrap();
        let arg = start.raw_info_mut().unwrap().arg;
        assert!(start.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
    }

    #[test]
    fn failed_package_start_rolls_back_owned_runtime_state() {
        OWNED_STATE_STOPS.store(0, Ordering::Relaxed);
        OWNED_STATE_DROPS.store(0, Ordering::Relaxed);
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);

        start.install_runtime_state(OwnedState(37)).unwrap();
        assert!(!start.finish_start(false));

        assert_eq!(OWNED_STATE_STOPS.load(Ordering::Relaxed), 1);
        assert_eq!(OWNED_STATE_DROPS.load(Ordering::Relaxed), 1);
        assert_eq!(
            OWNED_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
            None
        );
        assert!(info.stop_fun.is_none());
    }

    #[test]
    fn runtime_install_failure_drops_state_before_publishing_loader_metadata() {
        FAILED_STATE_DROPS.store(0, Ordering::Relaxed);
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);

        let result = start.install_runtime_state_using(
            |state| {
                state.write(FailedState);
            },
            |_, _| false,
        );

        assert_eq!(result, Err(PackageStartError::StateAlreadyInstalled));
        assert_eq!(FAILED_STATE_DROPS.load(Ordering::Relaxed), 1);
        assert!(info.arg.is_null());
        assert!(info.stop_fun.is_none());
        assert!(!FAILED_STATE.is_installed());
    }

    #[test]
    fn package_start_reuses_a_loader_slot_with_a_stopped_tombstone() {
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };

        let mut start = super::PackageStart::from_lib_info(&mut info);
        start.install_runtime_state(ReloadState).unwrap();
        let stop = start
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("first stop hook");
        let arg = start.raw_info_mut().unwrap().arg;
        assert!(start.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };

        info.stop_fun = None;
        assert_eq!(info.arg, arg);
        let mut reloaded = super::PackageStart::from_lib_info(&mut info);
        assert_eq!(reloaded.install_runtime_state(ReloadState), Ok(()));
        assert!(!reloaded.raw_info_mut().unwrap().arg.is_null());
        assert!(reloaded.finish_start(true));
    }

    #[test]
    fn package_start_spawns_threads_with_the_loader_state_identity() {
        unsafe extern "C" fn thread_entry(_arg: *mut core::ffi::c_void) {}

        let bindings = crate::thread::test_support::FakeThreadBindings::new();
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let (stop, arg) = {
            let mut start = super::PackageStart::from_lib_info(&mut info);
            start.install_runtime_state(SpawnState).unwrap();
            let state_arg = start.raw_info_mut().unwrap().arg as usize;
            let specs = [
                crate::ThreadSpec::<SpawnState>::from_stateful_entry(
                    thread_entry,
                    crate::ThreadWorkingAreaSize::try_from_bytes(1_536).unwrap(),
                    crate::thread_name!("main"),
                ),
                crate::ThreadSpec::<SpawnState>::from_stateless_entry(
                    thread_entry,
                    crate::ThreadWorkingAreaSize::try_from_bytes(1_024).unwrap(),
                    crate::thread_name!("aux"),
                ),
            ];

            assert_eq!(start.spawn_threads_with_bindings(specs, &bindings), Ok(()));
            assert_eq!(bindings.spawn_args.get(), [state_arg, 0, 0]);
            let stop = (
                start.raw_info_mut().unwrap().stop_fun.unwrap(),
                start.raw_info_mut().unwrap().arg,
            );
            assert!(start.finish_start(true));
            stop
        };
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
    }

    #[test]
    fn fresh_package_start_rejects_a_poisoned_loader_arg_before_state_access() {
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::without_provenance_mut(1),
            base_addr: 0,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);

        assert_eq!(
            start.with_runtime_state::<OwnedState, _>(|state| state.0),
            None
        );
    }

    #[test]
    fn fresh_package_start_rejects_thread_spawn_before_reading_a_poisoned_arg() {
        unsafe extern "C" fn thread_entry(_arg: *mut core::ffi::c_void) {}

        let bindings = crate::thread::test_support::FakeThreadBindings::new();
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::without_provenance_mut(1),
            base_addr: 0,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);
        let specs = [
            crate::ThreadSpec::<SpawnState>::from_stateful_entry(
                thread_entry,
                crate::ThreadWorkingAreaSize::try_from_bytes(1_536).unwrap(),
                crate::thread_name!("main"),
            ),
            crate::ThreadSpec::<SpawnState>::from_stateless_entry(
                thread_entry,
                crate::ThreadWorkingAreaSize::try_from_bytes(1_024).unwrap(),
                crate::thread_name!("aux"),
            ),
        ];

        assert_eq!(
            start.spawn_threads_with_bindings(specs, &bindings),
            Err(PackageStartError::StateTypeMismatch)
        );
        assert_eq!(bindings.spawn_calls.get(), 0);
    }

    #[test]
    fn package_start_exposes_native_image_identity_internally() {
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x2000,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);

        let image = start.native_image().expect("native image");
        assert_eq!(image.rebase_addr(0x31), 0x2031);
    }

    #[test]
    fn package_start_clears_custom_config_when_app_data_is_rejected() {
        unsafe extern "C" fn handler(_data: *mut u8, _len: u32) {}

        struct Callback;
        struct Config;
        struct ConfigState;

        static CONFIG_STATE: crate::PackageStateStore<ConfigState> =
            crate::PackageStateStore::new();

        impl crate::PackageRuntimeState for ConfigState {
            fn runtime_store() -> &'static crate::PackageStateStore<Self> {
                &CONFIG_STATE
            }
        }

        impl crate::AppDataHandler for Callback {
            type State = ConfigState;

            fn handle(
                _: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _: crate::AppDataPacket<'_>,
                _: &mut crate::AppDataReply<'_>,
            ) {
            }
        }

        // SAFETY: `handler` has the exact VESC app-data C ABI.
        unsafe impl crate::__macro_support::PackageAppDataCallback for Callback {
            fn image_address() -> usize {
                handler as *const () as usize
            }
        }

        impl crate::StatefulCustomConfigCallback<1> for Config {
            type State = ConfigState;
            type Error = ();

            fn default_config() -> crate::ConfigBytes<'static, 1> {
                crate::ConfigBytes::new(&[0])
            }

            fn current_config(_state: &Self::State) -> crate::ConfigBytes<'_, 1> {
                crate::ConfigBytes::new(&[0])
            }

            fn set_config(
                _context: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _config: crate::ConfigBytes<'_, 1>,
            ) -> Result<(), Self::Error> {
                Ok(())
            }

            fn config_xml() -> crate::ConfigXml<'static> {
                crate::ConfigXml::new(b"<Config/>")
            }
        }
        crate::firmware_stateful_custom_config_callbacks!(
            test_config_get,
            test_config_set,
            test_config_xml,
            Config,
            1
        );

        let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let bindings = FakeAppDataBindings::with_set_handler_result(false);
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x3000,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);
        start.install_runtime_state(ConfigState).unwrap();

        assert_eq!(
            start.register_callbacks_with_bindings::<Config, Callback, 1, _>(&bindings),
            Err(PackageStartError::AppDataHandlerRejected)
        );
        assert_eq!(bindings.custom_config_register_calls.get(), 1);
        assert_eq!(bindings.handler_calls.get(), 1);
        assert_eq!(bindings.custom_config_clear_calls.get(), 1);

        let stop = start
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("second config state stop hook");
        let arg = start.raw_info_mut().unwrap().arg;
        assert!(start.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
    }

    #[test]
    fn app_data_registration_rejects_replacement_until_package_stop() {
        unsafe extern "C" fn handler(_data: *mut u8, _len: u32) {}

        struct State;
        struct Callback;
        static STATE: crate::PackageStateStore<State> = crate::PackageStateStore::new();

        impl crate::PackageRuntimeState for State {
            fn runtime_store() -> &'static crate::PackageStateStore<Self> {
                &STATE
            }
        }

        impl crate::AppDataHandler for Callback {
            type State = State;

            fn handle(
                _: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _: crate::AppDataPacket<'_>,
                _: &mut crate::AppDataReply<'_>,
            ) {
            }
        }

        // SAFETY: `handler` has the exact VESC app-data C ABI.
        unsafe impl crate::__macro_support::PackageAppDataCallback for Callback {
            fn image_address() -> usize {
                handler as *const () as usize
            }
        }

        let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let bindings = FakeAppDataBindings::new();
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);
        start.install_runtime_state(State).unwrap();

        start
            .register_app_data_with_bindings::<Callback, _>(&bindings)
            .expect("first callback registration");
        assert_eq!(
            start.register_app_data_with_bindings::<Callback, _>(&bindings),
            Err(PackageStartError::AppDataHandlerAlreadyRegistered)
        );
        assert_eq!(bindings.handler_calls.get(), 1);

        let stop = start
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("app-data state stop hook");
        let arg = start.raw_info_mut().unwrap().arg;
        assert!(start.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };

        let mut reloaded_info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut reloaded = super::PackageStart::from_lib_info(&mut reloaded_info);
        reloaded.install_runtime_state(State).unwrap();
        reloaded
            .register_app_data_with_bindings::<Callback, _>(&bindings)
            .expect("stop releases app-data registration");
        let stop = reloaded
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("reloaded app-data stop hook");
        let arg = reloaded.raw_info_mut().unwrap().arg;
        assert!(reloaded.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
    }

    #[test]
    fn app_data_registration_checks_runtime_recording_before_calling_firmware() {
        struct State;
        struct Callback;
        static STATE: crate::PackageStateStore<State> = crate::PackageStateStore::new();

        impl crate::PackageRuntimeState for State {
            fn runtime_store() -> &'static crate::PackageStateStore<Self> {
                &STATE
            }
        }

        impl crate::AppDataHandler for Callback {
            type State = State;

            fn handle(
                _context: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _packet: crate::AppDataPacket<'_>,
                _reply: &mut crate::AppDataReply<'_>,
            ) {
            }
        }

        // SAFETY: synthetic address used only with `FakeAppDataBindings`, never invoked.
        unsafe impl crate::__macro_support::PackageAppDataCallback for Callback {
            fn image_address() -> usize {
                0x200
            }
        }

        let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let bindings = FakeAppDataBindings::new();
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);
        start.install_runtime_state(State).unwrap();
        let state_ptr = core::ptr::NonNull::new(start.raw_info_mut().unwrap().arg.cast::<State>())
            .expect("installed state");
        assert!(STATE.begin_stop(state_ptr));

        assert_eq!(
            start.register_app_data_with_bindings::<Callback, _>(&bindings),
            Err(PackageStartError::AppDataHandlerRejected)
        );
        assert_eq!(bindings.handler_calls.get(), 0);

        let stop = start.raw_info_mut().unwrap().stop_fun.expect("stop hook");
        let arg = start.raw_info_mut().unwrap().arg;
        assert!(!start.finish_start(true));
        STATE.finish_stop(state_ptr);
        // SAFETY: `arg` was boxed by `install_runtime_state` and detached by `finish_stop`.
        drop(unsafe { crate::rust_alloc::boxed::Box::from_raw(arg.cast::<State>()) });
        let _ = stop;
    }

    #[test]
    fn custom_config_registration_rejects_replacement_until_package_stop() {
        struct State;
        struct Config;
        static STATE: crate::PackageStateStore<State> = crate::PackageStateStore::new();

        impl crate::PackageRuntimeState for State {
            fn runtime_store() -> &'static crate::PackageStateStore<Self> {
                &STATE
            }
        }

        impl crate::StatefulCustomConfigCallback<1> for Config {
            type State = State;
            type Error = ();

            fn default_config() -> crate::ConfigBytes<'static, 1> {
                crate::ConfigBytes::new(&[0])
            }

            fn current_config(_: &Self::State) -> crate::ConfigBytes<'_, 1> {
                crate::ConfigBytes::new(&[0])
            }

            fn set_config(
                _: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _: crate::ConfigBytes<'_, 1>,
            ) -> Result<(), Self::Error> {
                Ok(())
            }

            fn config_xml() -> crate::ConfigXml<'static> {
                crate::ConfigXml::new(b"<Config/>")
            }
        }

        crate::firmware_stateful_custom_config_callbacks!(
            collision_config_get,
            collision_config_set,
            collision_config_xml,
            Config,
            1
        );

        let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let bindings = FakeAppDataBindings::new();
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);
        start.install_runtime_state(State).unwrap();

        start
            .register_stateful_custom_config_with_bindings::<_, Config, 1>(&bindings)
            .expect("first custom-config registration");
        assert_eq!(
            start.register_stateful_custom_config_with_bindings::<_, Config, 1>(&bindings),
            Err(PackageStartError::CustomConfigHandlerAlreadyRegistered)
        );
        assert_eq!(bindings.custom_config_register_calls.get(), 1);

        let stop = start
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("custom-config state stop hook");
        let arg = start.raw_info_mut().unwrap().arg;
        assert!(start.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
    }

    #[test]
    fn package_start_rejects_custom_config_larger_than_the_firmware_buffer() {
        struct Config;
        struct ConfigState;

        static CONFIG_STATE: crate::PackageStateStore<ConfigState> =
            crate::PackageStateStore::new();
        static CONFIG: [u8; 511] = [0; 511];

        impl crate::PackageRuntimeState for ConfigState {
            fn runtime_store() -> &'static crate::PackageStateStore<Self> {
                &CONFIG_STATE
            }
        }

        impl crate::StatefulCustomConfigCallback<511> for Config {
            type State = ConfigState;
            type Error = ();

            fn default_config() -> crate::ConfigBytes<'static, 511> {
                crate::ConfigBytes::new(&CONFIG)
            }

            fn current_config(_state: &Self::State) -> crate::ConfigBytes<'_, 511> {
                crate::ConfigBytes::new(&CONFIG)
            }

            fn set_config(
                _context: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _config: crate::ConfigBytes<'_, 511>,
            ) -> Result<(), Self::Error> {
                Ok(())
            }

            fn config_xml() -> crate::ConfigXml<'static> {
                crate::ConfigXml::new(b"<Config/>")
            }
        }
        crate::firmware_stateful_custom_config_callbacks!(
            oversized_config_get,
            oversized_config_set,
            oversized_config_xml,
            Config,
            511
        );

        let bindings = FakeAppDataBindings::new();
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x3000,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);

        assert_eq!(
            start.register_stateful_custom_config_with_bindings::<_, Config, 511>(&bindings),
            Err(PackageStartError::CustomConfigTooLarge)
        );
        assert_eq!(bindings.custom_config_register_calls.get(), 0);
    }

    #[test]
    fn package_start_registers_typed_imu_callback_from_loader_image() {
        let bindings = FakeAppDataBindings::new();
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x3000,
        };
        let image = ffi::NativeImage::from_info(&info);
        let mut start = super::PackageStart::from_lib_info(&mut info);
        start.install_runtime_state(TestImuState).unwrap();

        assert_eq!(
            start.register_imu_read_callback_with_bindings::<TestPackageImuRead, _>(&bindings),
            Ok(())
        );
        // C map: Float Out Boy registers `imu_ref_callback` at
        // `third_party/float-out-boy/src/main.c:2454`; VESC stores the resolved pointer
        // at `third_party/vesc/imu/imu.c:581-582`.
        assert_eq!(bindings.imu_read_callback_calls.get(), 1);
        assert_eq!(
            bindings.last_imu_read_callback.get(),
            image.resolve_addr(
                <TestPackageImuRead as crate::__macro_support::PackageImuReadCallback>::image_address()
            )
        );

        let stop = start
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("IMU state stop hook");
        let arg = start.raw_info_mut().unwrap().arg;
        assert!(start.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
    }

    #[test]
    fn package_start_rejects_a_callback_for_a_different_runtime_state() {
        unsafe extern "C" fn handler(_data: *mut u8, _len: u32) {}

        struct WrongAppDataCallback;

        impl crate::AppDataHandler for WrongAppDataCallback {
            type State = WrongImuState;

            fn handle(
                _: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _: crate::AppDataPacket<'_>,
                _: &mut crate::AppDataReply<'_>,
            ) {
            }
        }

        // SAFETY: `handler` has the exact VESC app-data C ABI.
        unsafe impl crate::__macro_support::PackageAppDataCallback for WrongAppDataCallback {
            fn image_address() -> usize {
                handler as *const () as usize
            }
        }

        let bindings = FakeAppDataBindings::new();
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x3000,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);
        start.install_runtime_state(RegistrationState).unwrap();

        assert_eq!(
            start.register_imu_read_callback_with_bindings::<WrongPackageImuRead, _>(&bindings),
            Err(super::PackageStartError::StateTypeMismatch)
        );
        assert_eq!(
            start.register_app_data_with_bindings::<WrongAppDataCallback, _>(&bindings),
            Err(super::PackageStartError::StateTypeMismatch)
        );

        let stop = start
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("registration state stop hook");
        let arg = start.raw_info_mut().unwrap().arg;
        assert!(start.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
    }

    #[test]
    fn package_start_rejects_imu_callback_without_loader_metadata() {
        let bindings = FakeAppDataBindings::new();
        // SAFETY: `PackageStart::from_raw` explicitly accepts null loader metadata.
        let mut start = unsafe { super::PackageStart::from_raw(core::ptr::null_mut()) };

        assert_eq!(
            start.register_imu_read_callback_with_bindings::<TestPackageImuRead, _>(&bindings),
            Err(PackageStartError::LoaderUnavailable)
        );
        assert_eq!(bindings.imu_read_callback_calls.get(), 0);
    }

    #[test]
    fn package_start_registers_extensions_from_loader_metadata() {
        use crate::test_support::{FakeBindings, stubs};

        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x2000,
        };
        let bindings = FakeBindings::new();
        let lifecycle = crate::lifecycle_core::PackageLifecycle::new(&bindings);
        let mut start = super::PackageStart::from_lib_info(&mut info);
        start.install_stop_hook().unwrap();
        let descriptor = crate::ExtensionDescriptor::from_handler(
            crate::extension_name!("ext-start-probe"),
            stubs::extension_handler,
        );

        assert_eq!(
            start.register_extensions_partial_with(&lifecycle, [descriptor]),
            Ok(crate::ExtensionRegistration::new(1, 1))
        );
        assert_eq!(
            start.register_extensions_with(&lifecycle, [descriptor]),
            Ok(())
        );
        assert_eq!(bindings.add_calls.get(), 2);
        assert_eq!(
            bindings.last_name.get(),
            descriptor.name().as_cstr().as_ptr() as usize
        );
        assert_eq!(bindings.last_handler.get(), descriptor.handler() as usize);

        let mut rejected_info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x2000,
        };
        let rejecting_bindings = FakeBindings::rejecting();
        let rejecting_lifecycle = crate::lifecycle_core::PackageLifecycle::new(&rejecting_bindings);
        let mut rejecting_start = super::PackageStart::from_lib_info(&mut rejected_info);
        rejecting_start.install_stop_hook().unwrap();

        assert_eq!(
            rejecting_start.register_extensions_partial_with(&rejecting_lifecycle, [descriptor]),
            Ok(crate::ExtensionRegistration::new(1, 0))
        );
        assert_eq!(
            rejecting_start.register_extensions_with(&rejecting_lifecycle, [descriptor]),
            Err(PackageStartError::ExtensionRegistrationIncomplete)
        );
    }

    #[test]
    fn package_start_keeps_an_extension_image_loaded_after_later_failure() {
        use crate::test_support::{FakeBindings, stubs};

        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x2000,
        };
        let bindings = FakeBindings::with_add_results([true, false]);
        let lifecycle = crate::lifecycle_core::PackageLifecycle::new(&bindings);
        let mut start = super::PackageStart::from_lib_info(&mut info);
        start.install_stop_hook().unwrap();
        let first = crate::ExtensionDescriptor::from_handler(
            crate::extension_name!("ext-start-a"),
            stubs::extension_handler,
        );
        let second = crate::ExtensionDescriptor::from_handler(
            crate::extension_name!("ext-start-b"),
            stubs::extension_handler,
        );

        assert_eq!(
            start.register_extensions_with(&lifecycle, [first, second]),
            Err(PackageStartError::ExtensionRegistrationIncomplete)
        );
        assert!(start.finish_start(false));
    }

    #[test]
    fn package_start_rejects_extensions_before_the_image_is_retained() {
        use crate::test_support::{FakeBindings, stubs};

        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x2000,
        };
        let bindings = FakeBindings::new();
        let lifecycle = crate::lifecycle_core::PackageLifecycle::new(&bindings);
        let mut start = super::PackageStart::from_lib_info(&mut info);
        let descriptor = crate::ExtensionDescriptor::from_handler(
            crate::extension_name!("ext-unretained"),
            stubs::extension_handler,
        );

        assert_eq!(
            start.register_extensions_with(&lifecycle, [descriptor]),
            Err(PackageStartError::PackageNotRetained)
        );
        assert_eq!(bindings.add_calls.get(), 0);
    }

    #[test]
    fn package_start_rejects_an_extension_for_a_different_runtime_state() {
        struct WrongState;
        struct WrongExtension;

        static WRONG_STATE: crate::PackageStateStore<WrongState> = crate::PackageStateStore::new();

        impl crate::PackageRuntimeState for WrongState {
            fn runtime_store() -> &'static crate::PackageStateStore<Self> {
                &WRONG_STATE
            }
        }

        impl crate::StatefulLbmExtension for WrongExtension {
            type State = WrongState;

            fn call(_state: &mut Self::State, _args: crate::LispArgs<'_>) -> crate::LispValue {
                unreachable!("registration rejects the mismatched extension")
            }
        }

        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x2000,
        };
        let bindings = crate::test_support::FakeBindings::new();
        let lifecycle = crate::lifecycle_core::PackageLifecycle::new(&bindings);
        let mut start = super::PackageStart::from_lib_info(&mut info);
        start
            .install_runtime_state(ExtensionRegistrationState)
            .unwrap();
        let descriptor = crate::ExtensionDescriptor::stateful::<WrongExtension>(
            crate::extension_name!("ext-wrong-state"),
        );

        assert_eq!(
            start.register_extensions_with(&lifecycle, [descriptor]),
            Err(PackageStartError::StateTypeMismatch)
        );
        assert_eq!(bindings.add_calls.get(), 0);

        let stop = start
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("extension state stop hook");
        let arg = start.raw_info_mut().unwrap().arg;
        assert!(start.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
    }

    mod symbol_free_test_fixtures {
        pub(super) struct StateA;
        pub(super) struct StateB;
        pub(super) struct AppDataA;
        pub(super) struct AppDataB;
        pub(super) struct ImuA;
        pub(super) struct ImuB;
        pub(super) struct ConfigA;
        pub(super) struct ConfigB;

        static STATE_A: crate::PackageStateStore<StateA> = crate::PackageStateStore::new();
        static STATE_B: crate::PackageStateStore<StateB> = crate::PackageStateStore::new();

        impl crate::PackageRuntimeState for StateA {
            fn runtime_store() -> &'static crate::PackageStateStore<Self> {
                &STATE_A
            }
        }
        impl crate::PackageRuntimeState for StateB {
            fn runtime_store() -> &'static crate::PackageStateStore<Self> {
                &STATE_B
            }
        }
        impl crate::AppDataHandler for AppDataA {
            type State = StateA;
            fn handle(
                _: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _: crate::AppDataPacket<'_>,
                _: &mut crate::AppDataReply<'_>,
            ) {
            }
        }
        impl crate::AppDataHandler for AppDataB {
            type State = StateB;
            fn handle(
                _: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _: crate::AppDataPacket<'_>,
                _: &mut crate::AppDataReply<'_>,
            ) {
            }
        }
        impl crate::ImuReadHandler for ImuA {
            type State = StateA;
            fn read(
                _: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _: crate::ImuReadSample,
            ) {
            }
        }
        impl crate::ImuReadHandler for ImuB {
            type State = StateB;
            fn read(
                _: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _: crate::ImuReadSample,
            ) {
            }
        }
        impl crate::StatefulCustomConfigCallback<1> for ConfigA {
            type State = StateA;
            type Error = ();
            fn default_config() -> crate::ConfigBytes<'static, 1> {
                crate::ConfigBytes::new(&[0])
            }
            fn current_config(_: &Self::State) -> crate::ConfigBytes<'_, 1> {
                crate::ConfigBytes::new(&[0])
            }
            fn set_config(
                _: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _: crate::ConfigBytes<'_, 1>,
            ) -> Result<(), Self::Error> {
                Ok(())
            }
            fn config_xml() -> crate::ConfigXml<'static> {
                crate::ConfigXml::new(b"<A/>")
            }
        }
        impl crate::StatefulCustomConfigCallback<1> for ConfigB {
            type State = StateB;
            type Error = ();
            fn default_config() -> crate::ConfigBytes<'static, 1> {
                crate::ConfigBytes::new(&[1])
            }
            fn current_config(_: &Self::State) -> crate::ConfigBytes<'_, 1> {
                crate::ConfigBytes::new(&[1])
            }
            fn set_config(
                _: &mut crate::StatefulCallbackContext<'_, Self::State>,
                _: crate::ConfigBytes<'_, 1>,
            ) -> Result<(), Self::Error> {
                Ok(())
            }
            fn config_xml() -> crate::ConfigXml<'static> {
                crate::ConfigXml::new(b"<B/>")
            }
        }

        crate::firmware_stateful_app_data_callback!(AppDataA);
        crate::firmware_stateful_app_data_callback!(AppDataB);
        crate::firmware_imu_read_callback!(ImuA);
        crate::firmware_imu_read_callback!(ImuB);
        crate::firmware_stateful_custom_config_callbacks!(ConfigA, 1);
        crate::firmware_stateful_custom_config_callbacks!(ConfigB, 1);
    }

    #[test]
    fn symbol_free_callback_macros_support_multiple_handlers() {
        use symbol_free_test_fixtures::{AppDataA, AppDataB, ConfigA, ConfigB, ImuA, ImuB, StateA};

        let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let bindings = FakeAppDataBindings::new();
        // SAFETY: `PackageStart::from_raw` explicitly accepts null loader metadata.
        let mut unretained = unsafe { super::PackageStart::from_raw(core::ptr::null_mut()) };
        assert_eq!(
            unretained.register_app_data_with_bindings::<AppDataA, _>(&bindings),
            Err(PackageStartError::LoaderUnavailable)
        );

        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x2000,
        };
        let mut start = super::PackageStart::from_lib_info(&mut info);
        start.install_runtime_state(StateA).unwrap();
        assert_eq!(
            start.register_app_data_with_bindings::<AppDataB, _>(&bindings),
            Err(PackageStartError::StateTypeMismatch)
        );
        assert_eq!(
            start.register_imu_read_callback_with_bindings::<ImuB, _>(&bindings),
            Err(PackageStartError::StateTypeMismatch)
        );
        assert_eq!(
            start.register_stateful_custom_config_with_bindings::<_, ConfigB, 1>(&bindings),
            Err(PackageStartError::StateTypeMismatch)
        );
        assert_eq!(
            start.register_app_data_with_bindings::<AppDataA, _>(&bindings),
            Ok(())
        );
        assert_eq!(
            start.register_imu_read_callback_with_bindings::<ImuA, _>(&bindings),
            Ok(())
        );
        assert_eq!(
            start.register_stateful_custom_config_with_bindings::<_, ConfigA, 1>(&bindings),
            Ok(())
        );

        let stop = start.raw_info_mut().unwrap().stop_fun.unwrap();
        let arg = start.raw_info_mut().unwrap().arg;
        assert!(start.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
    }

    #[test]
    fn package_start_macro_supports_auto_install_and_state_return() {
        use crate::PackageRuntimeState;

        mod auto_install {
            #[derive(Debug, PartialEq, Eq)]
            pub(super) struct AutoState(pub(super) u32);

            fn start(start: &mut crate::PackageStart<'_>) -> Result<(), crate::PackageStartError> {
                let value = start
                    .with_runtime_state::<AutoState, _>(|state| state.0)
                    .ok_or(crate::PackageStartError::StateTypeMismatch)?;
                assert_eq!(value, 77);
                Ok(())
            }

            crate::package_start!(start, AutoState = AutoState(77));

            pub(super) fn run(info: &mut crate::LoaderInfo) -> bool {
                package_lib_init(info)
            }
        }

        mod return_state {
            #[derive(Debug, PartialEq, Eq)]
            pub(super) struct ReturnedState(pub(super) u32);

            fn start(
                start: &mut crate::PackageStart<'_>,
            ) -> Result<ReturnedState, crate::PackageStartError> {
                if start.raw_info_mut().is_none() {
                    return Err(crate::PackageStartError::LoaderUnavailable);
                }
                Ok(ReturnedState(88))
            }

            crate::package_start!(start, ReturnedState);

            pub(super) fn run(info: &mut crate::LoaderInfo) -> bool {
                package_lib_init(info)
            }
        }

        let mut auto_info = crate::LoaderInfo::new();
        assert!(auto_install::run(&mut auto_info));
        assert_eq!(
            auto_install::AutoState::runtime_store()
                .with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
            Some(77)
        );
        assert!(auto_info.stop_for_test());

        let mut return_info = crate::LoaderInfo::new();
        assert!(return_state::run(&mut return_info));
        assert_eq!(
            return_state::ReturnedState::runtime_store()
                .with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
            Some(88)
        );
        assert!(return_info.stop_for_test());
    }

    #[test]
    fn working_area_size_error_converts_to_package_start_error() {
        let error: PackageStartError = crate::ThreadWorkingAreaSize::try_from_bytes(64)
            .unwrap_err()
            .into();
        assert_eq!(error, PackageStartError::ThreadSpawnFailed);
    }
}
