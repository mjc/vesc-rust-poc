//! Native VESC package loader helpers shared across package payloads.

use crate::ffi;
use crate::runtime::CallbackRecorder;

const MAX_CUSTOM_CONFIG_LEN: usize = 510;

#[cfg(test)]
fn state_allocation_size<T>() -> Option<usize> {
    core::mem::size_of::<T>()
        .max(1)
        .checked_add(core::mem::align_of::<T>() - 1)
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

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
unsafe fn destroy_owned_package_state<T>(state: core::ptr::NonNull<T>) {
    // SAFETY: host startup allocated this state with `Box::into_raw`.
    drop(unsafe { crate::rust_alloc::boxed::Box::from_raw(state.as_ptr()) });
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
    #[cfg(not(target_arch = "arm"))]
    {
        let Some(mut state) = core::ptr::NonNull::new(arg.cast::<T>()) else {
            return;
        };
        let runtime = T::runtime_store();
        if !runtime.begin_stop(state) {
            return;
        }
        // SAFETY: begin-stop admission exclusively owns this live state.
        unsafe { quiesce_package_callbacks_and_threads(state) };
        runtime.finish_stop(state);
        // SAFETY: stop owns the live state exclusively after callback and thread draining.
        let disposition = unsafe { state.as_mut() }.stop();
        if matches!(disposition, crate::PackageStopDisposition::Drop) {
            // SAFETY: stop owns the state exclusively and reported it safe to destroy.
            unsafe { destroy_owned_package_state(state) };
        }
    }
    #[cfg(target_arch = "arm")]
    {
        let Some(handle) = core::ptr::NonNull::new(arg.cast::<T>()) else {
            return;
        };
        if !crate::PackageStateStore::<T>::begin_stop(handle) {
            return;
        }
        // SAFETY: begin-stop admission exclusively owns this live runtime handle.
        unsafe { quiesce_package_callbacks_and_threads(handle) };
        let Some(mut payload) = crate::PackageStateStore::<T>::finish_stop_and_take_payload(handle)
        else {
            return;
        };
        // SAFETY: stop drained every active guard and took exclusive ownership
        // of the heap-allocated payload (`T`, reply buffer, thread group, locks).
        let disposition = unsafe { payload.as_mut().state_mut() }.stop();
        if matches!(disposition, crate::PackageStopDisposition::Drop) {
            // SAFETY: stop owns `payload` exclusively and reported it safe to
            // drop and free back to the VESC heap, leaving only the tiny
            // `STOPPED` admission header as a reload tombstone.
            unsafe { crate::runtime::drop_and_free_firmware_payload(payload) };
        }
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

/// Safe startup context for package authors before runtime state is installed.
///
/// Transition into [`StatefulPackageStart`] with [`Self::install_runtime_state`],
/// [`Self::install_runtime_state_in_place`], or [`Self::install_stateless`] to
/// spawn threads or register state-backed callbacks and extensions.
///
/// Dropping this context without calling [`Self::finish_start`] rolls back any
/// non-pinned stop hook installed during startup.
///
/// VESC can load up to ten native libraries in one Lisp package, but its IMU,
/// app-data, and custom-config callbacks are package-global singleton slots.
/// One coordinator library must own those registrations for the package;
/// secondary libraries must communicate through that owner instead of replacing
/// the global handlers.
pub struct PackageStart<'info> {
    info: *mut crate::LoaderInfo,
    stop_hook_installed: bool,
    extension_image_pinned: bool,
    finished: bool,
    _info: core::marker::PhantomData<&'info mut crate::LoaderInfo>,
}

/// Safe startup context with runtime state `S` installed and statically typed.
///
/// All state-backed operations know `S` at compile time without turbofish or
/// runtime type checks. Dropping without calling [`Self::finish_start`] rolls
/// back startup, releases the `active = 1` lifecycle startup hold, runs the
/// package stop hook, and frees installed state so shutdown never hangs.
pub struct StatefulPackageStart<'info, S: crate::PackageRuntimeState> {
    info: *mut crate::LoaderInfo,
    state: core::ptr::NonNull<S>,
    callback_recorder: CallbackRecorder,
    extension_image_pinned: bool,
    data_recorder_buffer_taken: bool,
    finished: bool,
    #[cfg(all(not(test), not(feature = "test-support"), not(target_arch = "arm")))]
    _unreachable: core::convert::Infallible,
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

impl Drop for PackageStart<'_> {
    fn drop(&mut self) {
        if !self.finished {
            let _ = self.finish_inner(false);
        }
    }
}

impl<S: crate::PackageRuntimeState> Drop for StatefulPackageStart<'_, S> {
    fn drop(&mut self) {
        if !self.finished {
            let _ = self.finish_inner(false);
        }
    }
}

impl<'info> PackageStart<'info> {
    /// Access firmware capabilities during startup.
    #[must_use]
    pub fn firmware(&self) -> crate::Firmware {
        #[cfg(target_arch = "arm")]
        {
            crate::Firmware::from_gpio_leases(None)
        }
        #[cfg(not(target_arch = "arm"))]
        {
            crate::Firmware::new()
        }
    }

    /// Build a startup context tied to borrowed loader metadata.
    #[doc(hidden)]
    pub fn from_info(info: &'info mut crate::LoaderInfo) -> Self {
        Self {
            info,
            stop_hook_installed: false,
            extension_image_pinned: false,
            finished: false,
            _info: core::marker::PhantomData,
        }
    }

    /// Build a startup context from the firmware ABI pointer.
    pub(crate) unsafe fn from_raw(info: *mut crate::LoaderInfo) -> Self {
        Self {
            info,
            stop_hook_installed: false,
            extension_image_pinned: false,
            finished: false,
            _info: core::marker::PhantomData,
        }
    }

    /// Run one startup firmware-effect phase.
    ///
    /// The effect permission cannot escape this closure.
    pub fn with_effects<R>(
        &mut self,
        operation: impl for<'effects> FnOnce(&'effects crate::FirmwareEffects) -> R,
    ) -> R {
        #[cfg(all(not(test), target_arch = "arm"))]
        {
            crate::FirmwareEffects::with_gpio_leases(None, operation)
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
            stop_hook_installed: false,
            extension_image_pinned: false,
            finished: false,
            _info: core::marker::PhantomData,
        }
    }

    fn raw_info_mut(&mut self) -> Option<&mut ffi::LibInfo> {
        // SAFETY: `PackageStart` owns the exclusive loader borrow for `'info`.
        unsafe { crate::loader_info_mut(self.info.cast()) }
    }

    /// Borrow the loader-backed native image identity for this package.
    #[cfg(test)]
    pub(crate) fn native_image(&mut self) -> Option<ffi::NativeImage> {
        self.raw_info_mut()
            .map(|info| ffi::NativeImage::from_info(&*info))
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
        self.stop_hook_installed = true;
        Ok(())
    }

    /// Transition into a stateless [`StatefulPackageStart`] backed by `()`.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when allocation or state installation fails.
    pub fn install_stateless(self) -> Result<StatefulPackageStart<'info, ()>, PackageStartError> {
        self.install_runtime_state(())
    }

    /// Allocate loader-owned package state and publish it for callbacks.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when allocation or state installation fails.
    pub fn install_runtime_state<S: crate::PackageRuntimeState>(
        self,
        state_value: S,
    ) -> Result<StatefulPackageStart<'info, S>, PackageStartError> {
        self.install_runtime_state_using(|state| {
            state.write(state_value);
        })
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
    pub fn install_runtime_state_in_place<S, I>(
        self,
        init: I,
    ) -> Result<StatefulPackageStart<'info, S>, PackageStartError>
    where
        S: crate::PackageRuntimeState + Unpin,
        I: pin_init::Init<S, core::convert::Infallible>,
    {
        self.install_runtime_state_using(|state| {
            // SAFETY: both allocation paths keep this slot stable until
            // initialization completes, and `S: Unpin` ends the temporary
            // pin before the state is exposed through the runtime store.
            let state = unsafe { pin_init::PinUninit::new(state) };
            let Ok(ready) = state.init(init) else {
                unreachable!("infallible initializer failed")
            };
            let _ = core::pin::Pin::into_inner(ready.into_inner());
        })
    }

    /// Allocate loader-owned package state, publish it, then initialize it in place.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when state installation fails.
    pub fn install_runtime_state_with<S: crate::PackageRuntimeState>(
        self,
        state_value: S,
        initialize: impl FnOnce(&mut S),
    ) -> Result<StatefulPackageStart<'info, S>, PackageStartError> {
        let mut started = self.install_runtime_state(state_value)?;
        started.with_runtime_state_mut(initialize);
        Ok(started)
    }

    fn install_runtime_state_using<S: crate::PackageRuntimeState>(
        mut self,
        initialize: impl FnOnce(&mut core::mem::MaybeUninit<S>),
    ) -> Result<StatefulPackageStart<'info, S>, PackageStartError> {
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
            let _ = initialize;
            Err(PackageStartError::LoaderUnavailable)
        }

        #[cfg(target_arch = "arm")]
        {
            let handle = crate::runtime::allocate_and_install_firmware_runtime::<S>(initialize)
                .ok_or(PackageStartError::AllocationFailed)?;
            info.arg = handle.as_ptr().cast();
            info.stop_fun = Some(crate::firmware::stop_handler_for_loader(
                info,
                stop_owned_package_state::<S>,
            ));
            let callback_recorder = CallbackRecorder::new(handle);
            let info_ptr = self.info;
            let extension_image_pinned = self.extension_image_pinned;
            self.finished = true;
            Ok(StatefulPackageStart {
                info: info_ptr,
                state: handle,
                callback_recorder,
                extension_image_pinned,
                data_recorder_buffer_taken: false,
                finished: false,
                _info: core::marker::PhantomData,
            })
        }

        #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
        {
            let mut owned_state = {
                // A user-provided in-place initializer may panic after initializing
                // pinned fields. Leak the allocation during unwinding so their drop
                // guarantee is not violated; device panics already do not unwind.
                let mut state =
                    core::mem::ManuallyDrop::new(crate::rust_alloc::boxed::Box::<S>::new_uninit());
                initialize(&mut state);
                // SAFETY: initialization completed, so ownership can leave the
                // unwind guard and become a normal initialized box.
                let state = unsafe { core::mem::ManuallyDrop::take(&mut state) };
                // SAFETY: every internal initializer writes one complete `S`.
                unsafe { state.assume_init() }
            };
            let state = owned_state.as_mut();
            // SAFETY: this allocation owns `state` until package stop.
            if !unsafe { S::runtime_store().install_owned(state) } {
                return Err(PackageStartError::StateAlreadyInstalled);
            }
            let handle = core::ptr::NonNull::from(&mut *state);
            info.arg = handle.as_ptr().cast();
            info.stop_fun = Some(crate::firmware::stop_handler_for_loader(
                info,
                stop_owned_package_state::<S>,
            ));
            let callback_recorder = CallbackRecorder::new(handle);
            let _ = crate::rust_alloc::boxed::Box::into_raw(owned_state);
            let info_ptr = self.info;
            let extension_image_pinned = self.extension_image_pinned;
            self.finished = true;
            Ok(StatefulPackageStart {
                info: info_ptr,
                state: handle,
                callback_recorder,
                extension_image_pinned,
                data_recorder_buffer_taken: false,
                finished: false,
                _info: core::marker::PhantomData,
            })
        }
    }

    /// Register stateless extension descriptors using loader metadata for this package image.
    fn register_extensions_with_lifecycle<B, const N: usize>(
        &mut self,
        lifecycle: &crate::lifecycle_core::PackageLifecycle<B>,
        descriptors: [crate::ExtensionDescriptor; N],
    ) -> Result<crate::ExtensionRegistration, PackageStartError>
    where
        B: crate::bindings::LbmBindings,
    {
        if descriptors
            .iter()
            .any(|descriptor| descriptor.is_stateful())
        {
            return Err(PackageStartError::PackageNotRetained);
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

    /// Register stateless extension descriptors through a lifecycle binding seam, returning partial progress.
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

    /// Register stateless extension descriptors through a lifecycle binding seam, failing unless all succeed.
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

    /// Register stateless extension descriptors with the live firmware bindings and report partial acceptance.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when the package image is unavailable or
    /// not retained.
    pub fn register_extensions_partial<const N: usize>(
        &mut self,
        descriptors: [crate::ExtensionDescriptor; N],
    ) -> Result<crate::ExtensionRegistration, PackageStartError> {
        let lifecycle = crate::lifecycle_core::PackageLifecycle::new(crate::bindings::RealBindings);
        self.register_extensions_with_lifecycle(&lifecycle, descriptors)
    }

    /// Register every stateless extension descriptor with the live firmware bindings.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError::ExtensionRegistrationIncomplete`] when
    /// firmware does not accept every requested descriptor, or another
    /// [`PackageStartError`] when the package image is unavailable or not retained.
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

    fn finish_inner(&mut self, started: bool) -> bool {
        self.finished = true;
        let running = started || self.extension_image_pinned;
        if !running
            && self.stop_hook_installed
            && let Some(info) = self.raw_info_mut()
        {
            let arg = info.arg;
            if let Some(stop) = info.stop_fun.take() {
                // SAFETY: `stop` and `arg` were installed by this startup context.
                unsafe { stop(arg) };
            }
        }
        running
    }

    /// Commit a successful package start, or stop and roll back a failed start.
    #[doc(hidden)]
    #[must_use]
    pub fn finish_start(mut self, started: bool) -> bool {
        self.finish_inner(started)
    }
}

impl<S: crate::PackageRuntimeState> StatefulPackageStart<'_, S> {
    #[cfg(target_arch = "arm")]
    fn runtime_gpio_leases(&self) -> Option<&'static core::sync::atomic::AtomicU32> {
        self.callback_recorder.gpio_leases()
    }

    /// Access firmware capabilities during startup.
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

    /// Run one startup firmware-effect phase.
    ///
    /// The effect permission cannot escape this closure or overlap a runtime-state
    /// phase through this startup context.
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

    fn raw_info_mut(&mut self) -> Option<&mut ffi::LibInfo> {
        // SAFETY: `StatefulPackageStart` owns the exclusive loader borrow for `'info`.
        unsafe { crate::loader_info_mut(self.info.cast()) }
    }

    /// Take this lifecycle's recorder buffer on compatible special firmware or host tests.
    ///
    /// The linked firmware exposes one global buffer without a claim service.
    /// Only one native recorder package may be loaded at a time.
    pub fn take_data_recorder_buffer(&mut self) -> Option<crate::FirmwareDataRecorderBuffer> {
        if core::mem::replace(&mut self.data_recorder_buffer_taken, true) {
            return None;
        }
        #[cfg(target_arch = "arm")]
        {
            let claimed = self.callback_recorder.data_recorder_claimed()?;
            crate::FirmwareDataRecorderBuffer::discover(claimed)
        }
        #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
        {
            crate::FirmwareDataRecorderBuffer::discover_host()
        }
        #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
        {
            None
        }
    }

    /// Read loader-owned package state during startup.
    pub fn with_runtime_state<R>(
        &mut self,
        operation: impl for<'state> FnOnce(&'state S) -> R,
    ) -> R {
        #[cfg(all(not(test), not(feature = "test-support"), not(target_arch = "arm")))]
        {
            let _ = operation;
            match self._unreachable {}
        }
        #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
        {
            // SAFETY: `StatefulPackageStart` holds the `active = 1` startup hold
            // for `self.state`, keeping it live and installed until `finish_start` or `Drop`.
            unsafe { S::runtime_store().with_startup_state(self.state, operation) }
        }
        #[cfg(target_arch = "arm")]
        {
            // SAFETY: `StatefulPackageStart` holds the `active = 1` startup hold
            // for `self.state`, keeping its payload live until `finish_start` or `Drop`.
            unsafe { crate::PackageStateStore::<S>::with_startup_state(self.state, operation) }
        }
    }

    /// Mutate loader-owned package state during startup.
    pub fn with_runtime_state_mut<R>(
        &mut self,
        operation: impl for<'state> FnOnce(&'state mut S) -> R,
    ) -> R {
        #[cfg(all(not(test), not(feature = "test-support"), not(target_arch = "arm")))]
        {
            let _ = operation;
            match self._unreachable {}
        }
        #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
        {
            // SAFETY: `StatefulPackageStart` holds the `active = 1` startup hold
            // for `self.state`, keeping it live and installed until `finish_start` or `Drop`.
            unsafe { S::runtime_store().with_startup_state_mut(self.state, operation) }
        }
        #[cfg(target_arch = "arm")]
        {
            // SAFETY: `StatefulPackageStart` holds the `active = 1` startup hold
            // for `self.state`, keeping its payload live until `finish_start` or `Drop`.
            unsafe { crate::PackageStateStore::<S>::with_startup_state_mut(self.state, operation) }
        }
    }

    /// Start and retain package-owned firmware threads.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when a thread cannot be spawned or retained.
    pub fn spawn_threads<const N: usize>(
        &mut self,
        specs: [crate::ThreadSpec<S>; N],
    ) -> Result<(), PackageStartError> {
        const {
            assert!(
                N <= crate::thread::MAX_PACKAGE_THREADS,
                "cannot spawn more than MAX_PACKAGE_THREADS (20) threads in one call"
            );
        }
        self.spawn_threads_with_bindings(specs, crate::thread::RealThreadBindings)
    }

    pub(crate) fn spawn_threads_with_bindings<B, const N: usize>(
        &mut self,
        specs: [crate::ThreadSpec<S>; N],
        bindings: B,
    ) -> Result<(), PackageStartError>
    where
        B: crate::thread::ThreadBindings,
    {
        const {
            assert!(
                N <= crate::thread::MAX_PACKAGE_THREADS,
                "cannot spawn more than MAX_PACKAGE_THREADS (20) threads in one call"
            );
        }
        let state = self.state;
        let expected = crate::runtime::ExpectedState::Exact(state);
        #[cfg(not(target_arch = "arm"))]
        S::runtime_store()
            .with_expected(expected, |_| ())
            .ok_or(PackageStartError::LoaderUnavailable)?;
        #[cfg(target_arch = "arm")]
        crate::PackageStateStore::<S>::with_expected(expected, |_| ())
            .ok_or(PackageStartError::LoaderUnavailable)?;
        let threads = crate::thread::ThreadApi::new(&bindings)
            .spawn_threads(specs, state)
            .ok_or(PackageStartError::ThreadSpawnFailed)?;
        let mut threads = Some(threads);
        #[cfg(not(target_arch = "arm"))]
        let installed = S::runtime_store().install_threads(state, &mut threads);
        #[cfg(target_arch = "arm")]
        let installed = crate::PackageStateStore::<S>::install_threads(state, &mut threads);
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
        T: crate::__macro_support::PackageCustomConfigCallback<LEN, State = S>,
    {
        if LEN > MAX_CUSTOM_CONFIG_LEN {
            return Err(PackageStartError::CustomConfigTooLarge);
        }
        let image = self
            .native_image()
            .ok_or(PackageStartError::LoaderUnavailable)?;
        let recorder = self.callback_recorder;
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
            Err(PackageStartError::LoaderUnavailable)
        }
    }

    /// Register this package's typed app-data callback directly with live firmware.
    ///
    /// This claims the package-global app-data callback slot. Call it only from
    /// the package's designated coordinator native library.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when loader metadata is unavailable, or
    /// firmware rejects or already owns the slot.
    pub fn register_app_data<T>(&mut self) -> Result<(), PackageStartError>
    where
        T: crate::__macro_support::PackageAppDataCallback<State = S>,
    {
        self.register_app_data_with_bindings::<T, _>(&crate::bindings::RealBindings)
    }

    fn resolve_app_data_callback<T>(
        &mut self,
    ) -> Result<(ffi::AppDataHandler, CallbackRecorder), PackageStartError>
    where
        T: crate::__macro_support::PackageAppDataCallback<State = S>,
    {
        let image = self
            .native_image()
            .ok_or(PackageStartError::LoaderUnavailable)?;
        let recorder = self.callback_recorder;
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
        T: crate::__macro_support::PackageAppDataCallback<State = S>,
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
    /// Returns [`PackageStartError`] when the image or callback slot is invalid.
    pub fn register_imu_read_callback<T>(&mut self) -> Result<(), PackageStartError>
    where
        T: crate::__macro_support::PackageImuReadCallback<State = S>,
    {
        self.register_imu_read_callback_with_bindings::<T, _>(&crate::bindings::RealBindings)
    }

    fn register_imu_read_callback_with_bindings<T, B>(
        &mut self,
        bindings: &B,
    ) -> Result<(), PackageStartError>
    where
        T: crate::__macro_support::PackageImuReadCallback<State = S>,
        B: crate::bindings::ImuReadCallbackBindings,
    {
        let image = self
            .native_image()
            .ok_or(PackageStartError::LoaderUnavailable)?;
        let recorder = self.callback_recorder;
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
            Err(PackageStartError::LoaderUnavailable)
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
    pub fn register_callbacks<C, A, const LEN: usize>(&mut self) -> Result<(), PackageStartError>
    where
        C: crate::__macro_support::PackageCustomConfigCallback<LEN, State = S>,
        A: crate::__macro_support::PackageAppDataCallback<State = S>,
    {
        self.register_callbacks_with_bindings::<C, A, LEN, _>(&crate::bindings::RealBindings)
    }

    fn register_callbacks_with_bindings<C, A, const LEN: usize, B>(
        &mut self,
        bindings: &B,
    ) -> Result<(), PackageStartError>
    where
        C: crate::__macro_support::PackageCustomConfigCallback<LEN, State = S>,
        A: crate::__macro_support::PackageAppDataCallback<State = S>,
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
        descriptors: [crate::ExtensionDescriptor<S>; N],
    ) -> Result<crate::ExtensionRegistration, PackageStartError>
    where
        B: crate::bindings::LbmBindings,
    {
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
        descriptors: [crate::ExtensionDescriptor<S>; N],
    ) -> Result<crate::ExtensionRegistration, PackageStartError>
    where
        B: crate::bindings::LbmBindings,
    {
        self.register_extensions_with_lifecycle(lifecycle, descriptors)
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
    /// not retained. Firmware rejection is reported in the returned
    /// [`crate::ExtensionRegistration`], including when it accepts no descriptors.
    pub fn register_extensions_partial<const N: usize>(
        &mut self,
        descriptors: [crate::ExtensionDescriptor<S>; N],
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
    /// [`PackageStartError`] when the package image is unavailable or not retained.
    pub fn register_extensions<const N: usize>(
        &mut self,
        descriptors: [crate::ExtensionDescriptor<S>; N],
    ) -> Result<(), PackageStartError> {
        let registration = self.register_extensions_partial(descriptors)?;
        registration
            .is_complete()
            .then_some(())
            .ok_or(PackageStartError::ExtensionRegistrationIncomplete)
    }

    fn finish_inner(&mut self, started: bool) -> bool {
        self.finished = true;
        // VESC_IF can add LispBM extensions but cannot remove them. Once a
        // handler is published, keep its native image and runtime alive until
        // the package-wide Lisp restart resets the extension table.
        let started = started || self.extension_image_pinned;
        #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
        let running = self.callback_recorder.finish_start(started);
        #[cfg(not(any(test, feature = "test-support", target_arch = "arm")))]
        let running = started;
        if !running && let Some(info) = self.raw_info_mut() {
            let arg = info.arg;
            if let Some(stop) = info.stop_fun.take() {
                // SAFETY: `stop` and `arg` were installed by `install_runtime_state`.
                unsafe { stop(arg) };
            }
        }
        running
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
        self.finish_inner(started)
    }
}

/// Package lifecycle entrypoint implemented by a VESC native package type.
pub trait VescPackage {
    /// Runtime state owned by this package until unload.
    ///
    /// Use `()` for stateless packages.
    type State: crate::PackageRuntimeState;

    /// Install runtime state, spawn threads, and register callbacks and extensions.
    ///
    /// Dropping a [`StatefulPackageStart`] on error automatically rolls back
    /// any installed state, threads, and callbacks.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when startup fails and should roll back.
    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError>;

    /// Stop package-owned resources on unload and report whether state can be dropped.
    fn stop(_state: &mut Self::State) -> crate::PackageStopDisposition {
        crate::PackageStopDisposition::Drop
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

/// Define VESC firmware entrypoints, optional state storage, host `main`, and
/// PIC callback trampolines for a [`VescPackage`] implementation.
///
/// Options (comma-separated, in any order):
/// - `state = StateType`: declares private runtime state storage and implements
///   [`crate::PackageRuntimeState`] for `StateType` (omit for stateless `State = ()` packages).
/// - `app_data = HandlerType`: emits the PIC app-data callback trampoline.
/// - `imu_read = HandlerType`: emits the PIC IMU read callback trampoline.
/// - `custom_config = (HandlerType, LEN)`: emits the PIC custom-config callback trampolines.
/// - `library`: suppresses the host `fn main() {}` stub (use in `lib.rs` crates).
#[macro_export]
macro_rules! vesc_package {
    ($package:path $(, $($rest:tt)*)?) => {
        $crate::vesc_package!(@parse
            package = $package,
            has_main = true,
            options = [$($($rest)*)?],
        );
    };
    (@parse
        package = $package:path,
        has_main = $has_main:tt,
        options = [],
    ) => {
        $crate::vesc_package!(@emit_main $has_main);
        $crate::vesc_package!(@emit_entry $package);
    };
    (@parse
        package = $package:path,
        has_main = $has_main:tt,
        options = [,],
    ) => {
        $crate::vesc_package!(@emit_main $has_main);
        $crate::vesc_package!(@emit_entry $package);
    };
    (@parse
        package = $package:path,
        has_main = $has_main:tt,
        options = [state = $state:ty $(, $($rest:tt)*)?],
    ) => {
        const _: () = {
            static __VESCPKG_PACKAGE_STATE: $crate::PackageStateStore<$state> =
                $crate::PackageStateStore::new();

            impl $crate::PackageRuntimeState for $state {
                fn runtime_store() -> &'static $crate::PackageStateStore<Self> {
                    &__VESCPKG_PACKAGE_STATE
                }

                fn stop(&mut self) -> $crate::PackageStopDisposition {
                    <$package as $crate::VescPackage>::stop(self)
                }
            }
        };
        $crate::vesc_package!(@parse
            package = $package,
            has_main = $has_main,
            options = [$($($rest)*)?],
        );
    };
    (@parse
        package = $package:path,
        has_main = $has_main:tt,
        options = [app_data = $handler:ty $(, $($rest:tt)*)?],
    ) => {
        $crate::firmware_stateful_app_data_callback!($handler);
        $crate::vesc_package!(@parse
            package = $package,
            has_main = $has_main,
            options = [$($($rest)*)?],
        );
    };
    (@parse
        package = $package:path,
        has_main = $has_main:tt,
        options = [imu_read = $handler:ty $(, $($rest:tt)*)?],
    ) => {
        $crate::firmware_imu_read_callback!($handler);
        $crate::vesc_package!(@parse
            package = $package,
            has_main = $has_main,
            options = [$($($rest)*)?],
        );
    };
    (@parse
        package = $package:path,
        has_main = $has_main:tt,
        options = [custom_config = ($handler:ty, $len:expr) $(, $($rest:tt)*)?],
    ) => {
        $crate::firmware_stateful_custom_config_callbacks!($handler, $len);
        $crate::vesc_package!(@parse
            package = $package,
            has_main = $has_main,
            options = [$($($rest)*)?],
        );
    };
    (@parse
        package = $package:path,
        has_main = $_has_main:tt,
        options = [library $(, $($rest:tt)*)?],
    ) => {
        $crate::vesc_package!(@parse
            package = $package,
            has_main = false,
            options = [$($($rest)*)?],
        );
    };
    (@emit_main true) => {
        #[cfg(all(not(target_arch = "arm"), not(test)))]
        fn main() {}
    };
    (@emit_main false) => {};
    (@emit_entry $package:path) => {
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
        #[cfg(not(test))]
        #[doc(hidden)]
        #[inline(never)]
        #[unsafe(no_mangle)]
        extern "C" fn package_lib_init(info: *mut $crate::__macro_support::LoaderInfo) -> bool {
            // SAFETY: firmware invokes `init` with null or an exclusively
            // borrowed `LoaderInfo` valid for the package startup call.
            let start = unsafe { $crate::__macro_support::__package_start_from_raw(info) };
            match <$package as $crate::VescPackage>::start(start) {
                Ok(started) => started.finish_start(true),
                Err(_) => false,
            }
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

/// Define the VESC firmware entrypoints for a package start function.
///
/// Prefer [`vesc_package!`] with [`VescPackage`] for new packages.
///
/// Supported forms:
/// - `package_start!(start)`: stateless package (`start(&mut PackageStart<'_>) -> Result<(), PackageStartError>`).
/// - `package_start!(start, State [, stop])`: declares the `PackageStateStore<State>` and calls `start(PackageStart<'_>) -> Result<StatefulPackageStart<'_, State>, PackageStartError>`.
/// - `package_start!(start, State = init [, stop])`: installs `init` before calling `start(&mut StatefulPackageStart<'_, State>) -> Result<(), PackageStartError>`.
#[macro_export]
macro_rules! package_start {
    ($start:path, $state:ty = $init:expr, $stop:path) => {
        const _: () = {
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
        };

        $crate::package_start!(@entry $start, |start: $crate::PackageStart<'_>| {
            let Ok(mut started) = start.install_runtime_state::<$state>($init) else {
                return false;
            };
            let ok = $start(&mut started).is_ok();
            started.finish_start(ok)
        });
    };
    ($start:path, $state:ty = $init:expr) => {
        const _: () = {
            static __VESCPKG_PACKAGE_STATE: $crate::PackageStateStore<$state> =
                $crate::PackageStateStore::new();

            impl $crate::PackageRuntimeState for $state {
                fn runtime_store() -> &'static $crate::PackageStateStore<Self> {
                    &__VESCPKG_PACKAGE_STATE
                }
            }
        };

        $crate::package_start!(@entry $start, |start: $crate::PackageStart<'_>| {
            let Ok(mut started) = start.install_runtime_state::<$state>($init) else {
                return false;
            };
            let ok = $start(&mut started).is_ok();
            started.finish_start(ok)
        });
    };
    ($start:path, $state:ty, $stop:path) => {
        const _: () = {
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
        };

        $crate::package_start!(@entry $start, |start: $crate::PackageStart<'_>| {
            match $start(start) {
                Ok(started) => started.finish_start(true),
                Err(_) => false,
            }
        });
    };
    ($start:path, $state:ty) => {
        const _: () = {
            static __VESCPKG_PACKAGE_STATE: $crate::PackageStateStore<$state> =
                $crate::PackageStateStore::new();

            impl $crate::PackageRuntimeState for $state {
                fn runtime_store() -> &'static $crate::PackageStateStore<Self> {
                    &__VESCPKG_PACKAGE_STATE
                }
            }
        };

        $crate::package_start!(@entry $start, |start: $crate::PackageStart<'_>| {
            match $start(start) {
                Ok(started) => started.finish_start(true),
                Err(_) => false,
            }
        });
    };
    ($start:path) => {
        $crate::package_start!(@entry $start, |mut start: $crate::PackageStart<'_>| {
            let ok = $start(&mut start).is_ok();
            start.finish_start(ok)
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
            let start = unsafe { $crate::__macro_support::__package_start_from_raw(info) };
            let invoke = $invoke;
            invoke(start)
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

/// Initialize a struct in place as a [`crate::pin_init::Init`] value without
/// requiring a direct `pin-init` dependency in downstream crates.
///
/// Each field expression may be either a plain field value `T` or any nested
/// [`crate::pin_init::Init<T, E>`] initializer. Missing, duplicate, or packed
/// fields are rejected at compile time.
#[cfg(feature = "in-place-init")]
#[macro_export]
macro_rules! init_in_place {
    ($($seg:ident)::+ ( $init:expr $(,)? )) => {
        $crate::pin_init::init_from_closure(
            move |mut __vescpkg_slot: $crate::pin_init::PinUninit<'_, $($seg)::+>| {
                let _ = || -> $($seg)::+ {
                    fn __vescpkg_never<T>() -> T {
                        loop {}
                    }
                    $($seg)::+(__vescpkg_never())
                };
                let _ = |__vescpkg_ref: &$($seg)::+| {
                    let _ = &__vescpkg_ref.0;
                };
                let __vescpkg_base: *mut $($seg)::+ = __vescpkg_slot.get_mut().as_mut_ptr();
                let __vescpkg_res = '__vescpkg_init: {
                    let __vescpkg_committed = ::core::cell::Cell::new(false);
                    let __vescpkg_init = $init;
                    let __vescpkg_field_ptr = {
                        // SAFETY: `__vescpkg_base` points to valid, aligned, uninitialized
                        // storage for the tuple struct, and the compile-time closures above verify
                        // it is a non-packed single-field tuple struct.
                        unsafe { ::core::ptr::addr_of_mut!((*__vescpkg_base).0) }
                    };
                    // SAFETY: `__vescpkg_field_ptr` points to the exclusively owned,
                    // uninitialized field slot.
                    let _vescpkg_guard = match unsafe {
                        $crate::__macro_support::init_field_in_place(
                            __vescpkg_field_ptr,
                            __vescpkg_init,
                            &__vescpkg_committed,
                        )
                    } {
                        ::core::result::Result::Ok(guard) => guard,
                        ::core::result::Result::Err(err) => {
                            #[allow(unreachable_code)]
                            break '__vescpkg_init ::core::result::Result::Err(err);
                        }
                    };
                    __vescpkg_committed.set(true);
                    ::core::result::Result::Ok(())
                };
                // SAFETY: When `__vescpkg_res` is `Ok(())`, field `0` was initialized
                // and the drop guard was disarmed by setting `__vescpkg_committed` to `true`.
                unsafe {
                    $crate::__macro_support::finish_init_in_place(__vescpkg_slot, __vescpkg_res)
                }
            },
        )
    };
    ($ty:path { $($field:ident : $init:expr),* $(,)? }) => {
        $crate::pin_init::init_from_closure(
            move |mut __vescpkg_slot: $crate::pin_init::PinUninit<'_, $ty>| {
                let _ = || -> $ty {
                    fn __vescpkg_never<T>() -> T {
                        loop {}
                    }
                    $ty {
                        $( $field: __vescpkg_never(), )*
                    }
                };
                let _ = |__vescpkg_ref: &$ty| {
                    $( let _ = &__vescpkg_ref.$field; )*
                };
                let __vescpkg_base: *mut $ty = __vescpkg_slot.get_mut().as_mut_ptr();
                let __vescpkg_res = '__vescpkg_init: {
                    let __vescpkg_committed = ::core::cell::Cell::new(false);
                    $(
                        let __vescpkg_init = $init;
                        let __vescpkg_field_ptr = {
                            // SAFETY: `__vescpkg_base` points to valid, aligned, uninitialized
                            // storage for `$ty`, and the compile-time closures above verify
                            // every field is unique, exhaustive, and not unaligned/packed.
                            unsafe { ::core::ptr::addr_of_mut!((*__vescpkg_base).$field) }
                        };
                        // SAFETY: `__vescpkg_field_ptr` points to the exclusively owned,
                        // uninitialized field slot; `_vescpkg_guard` drops the field if any
                        // later field fails or unwinds.
                        let _vescpkg_guard = match unsafe {
                            $crate::__macro_support::init_field_in_place(
                                __vescpkg_field_ptr,
                                __vescpkg_init,
                                &__vescpkg_committed,
                            )
                        } {
                            ::core::result::Result::Ok(guard) => guard,
                            ::core::result::Result::Err(err) => {
                                #[allow(unreachable_code)]
                                break '__vescpkg_init ::core::result::Result::Err(err);
                            }
                        };
                    )*
                    __vescpkg_committed.set(true);
                    ::core::result::Result::Ok(())
                };
                // SAFETY: When `__vescpkg_res` is `Ok(())`, every field of `$ty` was
                // initialized and all drop guards were disarmed by setting `__vescpkg_committed`
                // to `true`.
                unsafe {
                    $crate::__macro_support::finish_init_in_place(__vescpkg_slot, __vescpkg_res)
                }
            },
        )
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

    static TEST_IMU_STATE: crate::PackageStateStore<TestImuState> = crate::PackageStateStore::new();
    static OWNED_STATE: crate::PackageStateStore<OwnedState> = crate::PackageStateStore::new();
    static OWNED_STATE_STOPS: AtomicUsize = AtomicUsize::new(0);
    static OWNED_STATE_DROPS: AtomicUsize = AtomicUsize::new(0);
    static RETAINED_STATE: crate::PackageStateStore<RetainedState> =
        crate::PackageStateStore::new();
    static RETAINED_STATE_DROPS: AtomicUsize = AtomicUsize::new(0);
    static FAILED_STATE: crate::PackageStateStore<FailedState> = crate::PackageStateStore::new();
    static FAILED_STATE_DROPS: AtomicUsize = AtomicUsize::new(0);
    static RELOAD_STATE: crate::PackageStateStore<ReloadState> = crate::PackageStateStore::new();
    static SPAWN_STATE: crate::PackageStateStore<SpawnState> = crate::PackageStateStore::new();

    #[cfg_attr(feature = "in-place-init", pin_init::pin_init)]
    struct OwnedState(u32);
    struct RetainedState;
    struct FailedState;
    struct ReloadState;
    struct SpawnState;
    struct TestImuState;

    mod failing_entrypoint {
        fn start(_: &mut crate::PackageStart<'_>) -> Result<(), crate::PackageStartError> {
            Err(crate::PackageStartError::LoaderUnavailable)
        }

        crate::package_start!(start);

        pub(super) fn run(info: &mut crate::LoaderInfo) -> bool {
            package_lib_init(info)
        }
    }

    impl crate::PackageRuntimeState for TestImuState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &TEST_IMU_STATE
        }
    }

    impl crate::PackageRuntimeState for ReloadState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &RELOAD_STATE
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
        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(OwnedState(37))
            .expect("install state");

        assert_eq!(started.with_runtime_state(|state| state.0), 37);
        assert_eq!(
            OWNED_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
            Some(37)
        );

        let stop = started
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("owned state stop hook");
        let arg = started.raw_info_mut().unwrap().arg;
        assert!(started.finish_start(true));

        let mut dup_info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        assert_eq!(
            super::PackageStart::from_lib_info(&mut dup_info)
                .install_runtime_state(OwnedState(99))
                .err(),
            Some(super::PackageStartError::StateAlreadyInstalled)
        );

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
        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state_in_place(pin_init::init_pin!(OwnedState(41)))
            .expect("in-place install");

        assert_eq!(started.with_runtime_state(|state| state.0), 41);

        assert!(!started.finish_start(false));
    }

    #[test]
    fn package_stop_can_retain_state_when_hardware_cannot_quiesce() {
        RETAINED_STATE_DROPS.store(0, Ordering::Relaxed);
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(RetainedState)
            .expect("install retained state");
        let stop = started
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("retained state stop hook");
        let arg = started.raw_info_mut().unwrap().arg;
        assert!(started.finish_start(true));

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
        let mut replacement = super::PackageStart::from_lib_info(&mut replacement_info)
            .install_runtime_state(RetainedState)
            .expect("install replacement retained state");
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
        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state_with(OwnedState(37), |state| state.0 = 42)
            .expect("install and init state");

        assert!(!started.raw_info_mut().unwrap().arg.is_null());
        assert_eq!(started.with_runtime_state(|state| state.0), 42);

        let stop = started.raw_info_mut().unwrap().stop_fun.unwrap();
        let arg = started.raw_info_mut().unwrap().arg;
        assert!(started.finish_start(true));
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
        let started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(OwnedState(37))
            .unwrap();
        assert!(!started.finish_start(false));

        assert_eq!(OWNED_STATE_STOPS.load(Ordering::Relaxed), 1);
        assert_eq!(OWNED_STATE_DROPS.load(Ordering::Relaxed), 1);
        assert_eq!(
            OWNED_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
            None
        );
        assert!(info.stop_fun.is_none());
    }

    #[test]
    fn dropping_stateful_package_start_without_finish_rolls_back_and_allows_reinstall() {
        OWNED_STATE_STOPS.store(0, Ordering::Relaxed);
        OWNED_STATE_DROPS.store(0, Ordering::Relaxed);
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };

        {
            let mut started = super::PackageStart::from_lib_info(&mut info)
                .install_runtime_state(OwnedState(55))
                .expect("install state");
            assert_eq!(started.with_runtime_state(|state| state.0), 55);
            // Drop `started` without calling `finish_start`.
        }

        assert_eq!(OWNED_STATE_STOPS.load(Ordering::Relaxed), 1);
        assert_eq!(OWNED_STATE_DROPS.load(Ordering::Relaxed), 1);
        assert!(info.stop_fun.is_none());
        assert_eq!(
            OWNED_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
            None
        );

        // Immediately reinstalling proves the `active = 1` startup hold was released.
        let mut reloaded = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(OwnedState(88))
            .expect("reinstall after drop rollback");
        assert_eq!(reloaded.with_runtime_state(|state| state.0), 88);
        let stop = reloaded.raw_info_mut().unwrap().stop_fun.unwrap();
        let arg = reloaded.raw_info_mut().unwrap().arg;
        assert!(reloaded.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
        assert_eq!(OWNED_STATE_STOPS.load(Ordering::Relaxed), 2);
        assert_eq!(OWNED_STATE_DROPS.load(Ordering::Relaxed), 2);
    }

    #[test]
    fn runtime_install_failure_drops_state_before_publishing_loader_metadata() {
        FAILED_STATE_DROPS.store(0, Ordering::Relaxed);
        let mut existing = core::mem::ManuallyDrop::new(FailedState);
        // SAFETY: `existing` stays live until `FAILED_STATE.clear()` below.
        assert!(unsafe { FAILED_STATE.install(&mut existing) });

        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let start = super::PackageStart::from_lib_info(&mut info);

        let result = start.install_runtime_state(FailedState);

        assert_eq!(result.err(), Some(PackageStartError::StateAlreadyInstalled));
        assert_eq!(FAILED_STATE_DROPS.load(Ordering::Relaxed), 1);
        assert!(info.arg.is_null());
        assert!(info.stop_fun.is_none());

        FAILED_STATE.clear();
        assert!(!FAILED_STATE.is_installed());
    }

    #[test]
    fn package_start_reuses_a_loader_slot_with_a_stopped_tombstone() {
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };

        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(ReloadState)
            .unwrap();
        let stop = started
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("first stop hook");
        let arg = started.raw_info_mut().unwrap().arg;
        assert!(started.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };

        info.stop_fun = None;
        assert_eq!(info.arg, arg);
        let mut reloaded = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(ReloadState)
            .expect("reload into tombstone slot");
        assert!(!reloaded.raw_info_mut().unwrap().arg.is_null());
        let stop = reloaded.raw_info_mut().unwrap().stop_fun.unwrap();
        let arg = reloaded.raw_info_mut().unwrap().arg;
        assert!(reloaded.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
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
            let mut started = super::PackageStart::from_lib_info(&mut info)
                .install_runtime_state(SpawnState)
                .unwrap();
            let state_arg = started.raw_info_mut().unwrap().arg as usize;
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
                started.spawn_threads_with_bindings(specs, &bindings),
                Ok(())
            );
            assert_eq!(bindings.spawn_args.get(), [state_arg, 0, 0]);
            let stop = (
                started.raw_info_mut().unwrap().stop_fun.unwrap(),
                started.raw_info_mut().unwrap().arg,
            );
            assert!(started.finish_start(true));
            stop
        };
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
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
        assert_eq!(image.rebase_addr(0x31), Some(0x2031));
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
        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(ConfigState)
            .unwrap();

        assert_eq!(
            started.register_callbacks_with_bindings::<Config, Callback, 1, _>(&bindings),
            Err(PackageStartError::AppDataHandlerRejected)
        );
        assert_eq!(bindings.custom_config_register_calls.get(), 1);
        assert_eq!(bindings.handler_calls.get(), 1);
        assert_eq!(bindings.custom_config_clear_calls.get(), 1);

        let stop = started
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("second config state stop hook");
        let arg = started.raw_info_mut().unwrap().arg;
        assert!(started.finish_start(true));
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
        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(State)
            .unwrap();

        started
            .register_app_data_with_bindings::<Callback, _>(&bindings)
            .expect("first callback registration");
        assert_eq!(
            started.register_app_data_with_bindings::<Callback, _>(&bindings),
            Err(PackageStartError::AppDataHandlerAlreadyRegistered)
        );
        assert_eq!(bindings.handler_calls.get(), 1);

        let stop = started
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("app-data state stop hook");
        let arg = started.raw_info_mut().unwrap().arg;
        assert!(started.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };

        let mut reloaded_info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0,
        };
        let mut reloaded = super::PackageStart::from_lib_info(&mut reloaded_info)
            .install_runtime_state(State)
            .unwrap();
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
        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(State)
            .unwrap();
        let state_ptr =
            core::ptr::NonNull::new(started.raw_info_mut().unwrap().arg.cast::<State>())
                .expect("installed state");
        assert!(STATE.begin_stop(state_ptr));

        assert_eq!(
            started.register_app_data_with_bindings::<Callback, _>(&bindings),
            Err(PackageStartError::AppDataHandlerRejected)
        );
        assert_eq!(bindings.handler_calls.get(), 0);

        let stop = started.raw_info_mut().unwrap().stop_fun.expect("stop hook");
        let arg = started.raw_info_mut().unwrap().arg;
        assert!(!started.finish_start(true));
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
        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(State)
            .unwrap();

        started
            .register_stateful_custom_config_with_bindings::<_, Config, 1>(&bindings)
            .expect("first custom-config registration");
        assert_eq!(
            started.register_stateful_custom_config_with_bindings::<_, Config, 1>(&bindings),
            Err(PackageStartError::CustomConfigHandlerAlreadyRegistered)
        );
        assert_eq!(bindings.custom_config_register_calls.get(), 1);

        let stop = started
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("custom-config state stop hook");
        let arg = started.raw_info_mut().unwrap().arg;
        assert!(started.finish_start(true));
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
        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(ConfigState)
            .unwrap();

        assert_eq!(
            started.register_stateful_custom_config_with_bindings::<_, Config, 511>(&bindings),
            Err(PackageStartError::CustomConfigTooLarge)
        );
        assert_eq!(bindings.custom_config_register_calls.get(), 0);
        assert!(!started.finish_start(false));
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
        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(TestImuState)
            .unwrap();

        assert_eq!(
            started.register_imu_read_callback_with_bindings::<TestPackageImuRead, _>(&bindings),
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

        let stop = started
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("IMU state stop hook");
        let arg = started.raw_info_mut().unwrap().arg;
        assert!(started.finish_start(true));
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
        unsafe { stop(arg) };
    }

    #[test]
    fn package_start_rejects_state_install_without_loader_metadata() {
        // SAFETY: `PackageStart::from_raw` explicitly accepts null loader metadata.
        let start = unsafe { super::PackageStart::from_raw(core::ptr::null_mut()) };

        assert_eq!(
            start.install_runtime_state(TestImuState).err(),
            Some(PackageStartError::LoaderUnavailable)
        );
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
        use symbol_free_test_fixtures::{
            AppDataA, AppDataB, ConfigA, ConfigB, ImuA, ImuB, StateA, StateB,
        };

        let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let bindings = FakeAppDataBindings::new();

        let mut info_a = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x2000,
        };
        let mut started_a = super::PackageStart::from_lib_info(&mut info_a)
            .install_runtime_state(StateA)
            .unwrap();
        assert_eq!(
            started_a.register_app_data_with_bindings::<AppDataA, _>(&bindings),
            Ok(())
        );
        assert_eq!(
            started_a.register_imu_read_callback_with_bindings::<ImuA, _>(&bindings),
            Ok(())
        );
        assert_eq!(
            started_a.register_stateful_custom_config_with_bindings::<_, ConfigA, 1>(&bindings),
            Ok(())
        );
        let stop_a = started_a.raw_info_mut().unwrap().stop_fun.unwrap();
        let arg_a = started_a.raw_info_mut().unwrap().arg;
        assert!(started_a.finish_start(true));
        // SAFETY: `stop_a` and `arg_a` were installed by `install_runtime_state` above.
        unsafe { stop_a(arg_a) };

        let mut info_b = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x2000,
        };
        let mut started_b = super::PackageStart::from_lib_info(&mut info_b)
            .install_runtime_state(StateB)
            .unwrap();
        assert_eq!(
            started_b.register_app_data_with_bindings::<AppDataB, _>(&bindings),
            Ok(())
        );
        assert_eq!(
            started_b.register_imu_read_callback_with_bindings::<ImuB, _>(&bindings),
            Ok(())
        );
        assert_eq!(
            started_b.register_stateful_custom_config_with_bindings::<_, ConfigB, 1>(&bindings),
            Ok(())
        );
        let stop_b = started_b.raw_info_mut().unwrap().stop_fun.unwrap();
        let arg_b = started_b.raw_info_mut().unwrap().arg;
        assert!(started_b.finish_start(true));
        // SAFETY: `stop_b` and `arg_b` were installed by `install_runtime_state` above.
        unsafe { stop_b(arg_b) };
    }

    #[test]
    fn package_start_macro_supports_auto_install_and_typestate_return() {
        use crate::PackageRuntimeState;

        mod auto_install {
            #[derive(Debug, PartialEq, Eq)]
            pub(super) struct AutoState(pub(super) u32);

            #[allow(clippy::unnecessary_wraps)]
            fn start(
                start: &mut crate::StatefulPackageStart<'_, AutoState>,
            ) -> Result<(), crate::PackageStartError> {
                let value = start.with_runtime_state(|state| state.0);
                assert_eq!(value, 77);
                Ok(())
            }

            crate::package_start!(start, AutoState = AutoState(77));

            pub(super) fn run(info: &mut crate::LoaderInfo) -> bool {
                package_lib_init(info)
            }
        }

        mod return_started {
            #[derive(Debug, PartialEq, Eq)]
            pub(super) struct ReturnedState(pub(super) u32);

            fn start(
                start: crate::PackageStart<'_>,
            ) -> Result<crate::StatefulPackageStart<'_, ReturnedState>, crate::PackageStartError>
            {
                start.install_runtime_state(ReturnedState(88))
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
        assert!(return_started::run(&mut return_info));
        assert_eq!(
            return_started::ReturnedState::runtime_store()
                .with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
            Some(88)
        );
        assert!(return_info.stop_for_test());
    }

    #[test]
    fn vesc_package_macro_supports_stateless_and_stateful_packages() {
        use crate::PackageRuntimeState;

        mod stateless_pkg {
            pub(super) struct StatelessPkg;

            impl crate::VescPackage for StatelessPkg {
                type State = ();

                fn start(
                    start: crate::PackageStart<'_>,
                ) -> Result<crate::StatefulPackageStart<'_, ()>, crate::PackageStartError>
                {
                    start.install_stateless()
                }
            }

            crate::vesc_package!(StatelessPkg, library);
        }

        mod stateful_pkg {
            pub(super) struct PkgState(pub(super) u32);
            pub(super) struct StatefulPkg;

            impl crate::VescPackage for StatefulPkg {
                type State = PkgState;

                fn start(
                    start: crate::PackageStart<'_>,
                ) -> Result<crate::StatefulPackageStart<'_, PkgState>, crate::PackageStartError>
                {
                    let mut started = start.install_runtime_state(PkgState(12))?;
                    started.with_runtime_state_mut(|state| state.0 += 30);
                    Ok(started)
                }
            }

            crate::vesc_package!(StatefulPkg, state = PkgState, library);
        }

        let mut stateless_info = crate::LoaderInfo::new();
        let started = <stateless_pkg::StatelessPkg as crate::VescPackage>::start(
            crate::PackageStart::from_info(&mut stateless_info),
        )
        .expect("stateless start");
        assert!(started.finish_start(true));
        assert!(stateless_info.stop_for_test());

        let mut stateful_info = crate::LoaderInfo::new();
        let started = <stateful_pkg::StatefulPkg as crate::VescPackage>::start(
            crate::PackageStart::from_info(&mut stateful_info),
        )
        .expect("stateful start");
        assert!(started.finish_start(true));
        assert_eq!(
            stateful_pkg::PkgState::runtime_store()
                .with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
            Some(42)
        );
        assert!(stateful_info.stop_for_test());
    }

    #[test]
    fn working_area_size_error_converts_to_package_start_error() {
        let error: PackageStartError = crate::ThreadWorkingAreaSize::try_from_bytes(64)
            .unwrap_err()
            .into();
        assert_eq!(error, PackageStartError::ThreadSpawnFailed);
    }

    #[cfg(feature = "in-place-init")]
    #[test]
    fn init_in_place_initializes_fields_and_drops_previous_fields_on_error() {
        use core::cell::RefCell;
        use pin_init::PtrPinWith;
        extern crate alloc;
        use alloc::boxed::Box;
        use alloc::vec::Vec;

        struct Inner(u32);

        struct DropRecorder<'a> {
            id: u8,
            log: &'a RefCell<Vec<u8>>,
        }

        impl Drop for DropRecorder<'_> {
            fn drop(&mut self) {
                self.log.borrow_mut().push(self.id);
            }
        }

        struct Composite<'a> {
            first: DropRecorder<'a>,
            inner: Inner,
            second: DropRecorder<'a>,
            third: u32,
        }

        let log = RefCell::new(Vec::new());
        let log_ref = &log;
        {
            let value =
                Box::pin_with::<core::convert::Infallible, _>(crate::init_in_place!(Composite {
                    first: DropRecorder {
                        id: 1,
                        log: log_ref
                    },
                    inner: crate::init_in_place!(Inner(42)),
                    second: DropRecorder {
                        id: 2,
                        log: log_ref
                    },
                    third: 7,
                }))
                .expect("infallible in-place init");
            assert_eq!(value.inner.0, 42);
            assert_eq!(value.third, 7);
            assert!(log.borrow().is_empty());
        }
        assert_eq!(*log.borrow(), [1, 2]);

        log.borrow_mut().clear();
        let failed: Result<core::pin::Pin<Box<Composite<'_>>>, &'static str> =
            Box::pin_with(crate::init_in_place!(Composite {
                first: DropRecorder {
                    id: 10,
                    log: log_ref
                },
                inner: crate::init_in_place!(Inner(99)),
                second: DropRecorder {
                    id: 20,
                    log: log_ref
                },
                third: pin_init::init_from_closure(|slot: pin_init::PinUninit<'_, u32>| {
                    Err(slot.init_err("boom"))
                }),
            }));
        assert_eq!(failed.err(), Some("boom"));
        // Already-initialized fields must be dropped in reverse order on error.
        assert_eq!(*log.borrow(), [20, 10]);
    }
}
