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

#[cfg(target_arch = "arm")]
unsafe fn quiesce_package_callbacks_and_threads<T: crate::PackageRuntimeState>(
    state: core::ptr::NonNull<T>,
) {
    crate::runtime::release_callback_registrations();
    crate::gpio::reset_leases();
    // SAFETY: the caller supplies the live package state pointer allocated with
    // a `FirmwareRuntime` header immediately preceding `T`.
    unsafe {
        crate::runtime::reset_firmware_runtime_gpio_leases(state);
        crate::runtime::disable_firmware_runtime_callback_dispatch(state);
    };
    #[cfg(not(test))]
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

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
unsafe fn quiesce_host_package_callbacks_and_threads<T: crate::PackageRuntimeState>(
    state: core::ptr::NonNull<T>,
    runtime_owned: bool,
) {
    let runtime = T::runtime_store();
    if runtime_owned || !runtime.is_installed() {
        let callbacks = runtime.take_callbacks_for_stop(state);
        callbacks.release_host_slots();
        crate::gpio::reset_leases();
        #[cfg(all(feature = "test-support", not(test)))]
        crate::runtime::disable_callback_dispatch();
        #[cfg(not(test))]
        callbacks.clear_registered(&crate::bindings::RealBindings);
    }
    #[cfg(not(test))]
    if runtime_owned && let Some(threads) = runtime.take_threads(state) {
        threads.terminate_reverse(&crate::thread::ThreadApi::new(
            crate::thread::RealThreadBindings,
        ));
    }
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
unsafe extern "C" fn stop_owned_package_state<T: crate::PackageRuntimeState>(
    arg: *mut core::ffi::c_void,
) {
    #[cfg(not(target_arch = "arm"))]
    {
        let Some(handle) = core::ptr::NonNull::new(arg) else {
            return;
        };
        let Some((header, mut state)) = crate::runtime::host_header_and_state_for_stop::<T>(handle)
        else {
            return;
        };
        if !header.begin_stop() {
            return;
        }
        let runtime = T::runtime_store();
        let runtime_owned = runtime.begin_stop(state);
        // SAFETY: `header.begin_stop()` exclusively owns this live host installation.
        unsafe { quiesce_host_package_callbacks_and_threads(state, runtime_owned) };
        if runtime_owned {
            runtime.finish_stop(state);
        }
        let Some(taken) = crate::runtime::finish_stop_host_header::<T>(header) else {
            return;
        };
        debug_assert_eq!(taken, state);
        // SAFETY: stop owns the live state exclusively after callback and thread draining.
        let disposition = unsafe { state.as_mut() }.stop();
        match disposition {
            crate::PackageStopDisposition::Drop => {
                // SAFETY: stop owns the state exclusively and reported it safe to destroy,
                // leaving only the `STOPPED` admission header as a reload tombstone.
                unsafe { destroy_owned_package_state(state) };
            }
            crate::PackageStopDisposition::Retain => {}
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
        match disposition {
            crate::PackageStopDisposition::Drop => {
                // SAFETY: stop owns `payload` exclusively and reported it safe to
                // drop and free back to the VESC heap, leaving only the tiny
                // `STOPPED` admission header as a reload tombstone.
                unsafe { crate::runtime::drop_and_free_firmware_payload(payload) };
            }
            crate::PackageStopDisposition::Retain => {}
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
    info.arg = core::ptr::null_mut();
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
    /// Host loader slot reached [`crate::MAX_RETAINED_TOMBSTONE_GENERATIONS`] in this session.
    ///
    /// Host fixtures track per-slot reload generations in trusted host-owned
    /// metadata and fail closed at [`crate::MAX_RETAINED_TOMBSTONE_GENERATIONS`].
    /// On ARM firmware, `VESC_IF` exposes no loader-side slot provenance or
    /// callback-drain barrier, so ARM `init` checks `stop_fun == NULL` without
    /// dereferencing stale `LibInfo.arg`.
    ReloadTombstoneLimitReached,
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
            Self::ReloadTombstoneLimitReached => {
                "loader slot reached the in-session reload tombstone limit"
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

/// Explicit startup outcome for an optional package resource or handler.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ServiceStatus<T, E> {
    /// The optional service was acquired or registered and is active.
    Active(T),
    /// Firmware or package configuration does not expose this optional service.
    Unavailable,
    /// Startup attempted the optional service and firmware or allocation failed.
    Failed(E),
}

impl<T, E> ServiceStatus<T, E> {
    /// Return whether the optional service is active.
    #[must_use]
    pub const fn is_active(&self) -> bool {
        match self {
            Self::Active(_) => true,
            Self::Unavailable | Self::Failed(_) => false,
        }
    }

    /// Return whether the optional service was unavailable on this firmware.
    #[must_use]
    pub const fn is_unavailable(&self) -> bool {
        match self {
            Self::Unavailable => true,
            Self::Active(_) | Self::Failed(_) => false,
        }
    }

    /// Return whether starting the optional service failed with an error.
    #[must_use]
    pub const fn is_failed(&self) -> bool {
        match self {
            Self::Failed(_) => true,
            Self::Active(_) | Self::Unavailable => false,
        }
    }

    /// Extract the active value when the optional service succeeded.
    #[must_use]
    pub fn active(self) -> Option<T> {
        match self {
            Self::Active(value) => Some(value),
            Self::Unavailable | Self::Failed(_) => None,
        }
    }

    /// Extract the startup error when the optional service failed.
    #[must_use]
    pub fn error(self) -> Option<E> {
        match self {
            Self::Failed(error) => Some(error),
            Self::Active(_) | Self::Unavailable => None,
        }
    }

    /// Borrow the active value or startup error by reference.
    #[must_use]
    pub const fn as_ref(&self) -> ServiceStatus<&T, &E> {
        match self {
            Self::Active(value) => ServiceStatus::Active(value),
            Self::Unavailable => ServiceStatus::Unavailable,
            Self::Failed(error) => ServiceStatus::Failed(error),
        }
    }

    /// Transform the active value while preserving `Unavailable` and `Failed`.
    pub fn map<U>(self, f: impl FnOnce(T) -> U) -> ServiceStatus<U, E> {
        match self {
            Self::Active(value) => ServiceStatus::Active(f(value)),
            Self::Unavailable => ServiceStatus::Unavailable,
            Self::Failed(error) => ServiceStatus::Failed(error),
        }
    }

    /// Transform the failure value while preserving `Active` and `Unavailable`.
    pub fn map_err<F>(self, f: impl FnOnce(E) -> F) -> ServiceStatus<T, F> {
        match self {
            Self::Active(value) => ServiceStatus::Active(value),
            Self::Unavailable => ServiceStatus::Unavailable,
            Self::Failed(error) => ServiceStatus::Failed(f(error)),
        }
    }

    /// Chain a fallible optional-service step on an active value.
    pub fn and_then<U>(self, f: impl FnOnce(T) -> ServiceStatus<U, E>) -> ServiceStatus<U, E> {
        match self {
            Self::Active(value) => f(value),
            Self::Unavailable => ServiceStatus::Unavailable,
            Self::Failed(error) => ServiceStatus::Failed(error),
        }
    }

    /// Convert an optional capability into `Active` or `Unavailable`.
    #[must_use]
    pub fn from_option(value: Option<T>) -> Self {
        match value {
            Some(value) => Self::Active(value),
            None => Self::Unavailable,
        }
    }

    /// Convert a fallible startup result into `Active` or `Failed`.
    #[must_use]
    pub fn from_result(result: Result<T, E>) -> Self {
        match result {
            Ok(value) => Self::Active(value),
            Err(error) => Self::Failed(error),
        }
    }

    /// Convert an optional fallible startup result into `Active`, `Unavailable`, or `Failed`.
    #[must_use]
    pub fn from_optional_result(result: Option<Result<T, E>>) -> Self {
        match result {
            Some(Ok(value)) => Self::Active(value),
            Some(Err(error)) => Self::Failed(error),
            None => Self::Unavailable,
        }
    }

    /// Promote this optional service outcome into a required `Result`.
    ///
    /// # Errors
    ///
    /// Returns the original error on `Failed`, or `unavailable()` on `Unavailable`.
    pub fn into_result(self, unavailable: impl FnOnce() -> E) -> Result<T, E> {
        match self {
            Self::Active(value) => Ok(value),
            Self::Unavailable => Err(unavailable()),
            Self::Failed(error) => Err(error),
        }
    }
}

fn try_optional_service_with<Ctx, C, T, E>(
    ctx: &mut Ctx,
    capabilities: crate::FirmwareCapabilities,
    probe: impl FnOnce(crate::FirmwareCapabilities) -> Result<C, crate::AbiError>,
    init: impl FnOnce(&mut Ctx, C) -> Result<T, E>,
) -> ServiceStatus<T, E> {
    match probe(capabilities) {
        Ok(capability) => ServiceStatus::from_result(init(ctx, capability)),
        Err(_) => ServiceStatus::Unavailable,
    }
}

fn try_optional_semaphore_with(
    capabilities: crate::FirmwareCapabilities,
) -> ServiceStatus<crate::FirmwareSemaphore, PackageStartError> {
    if !capabilities
        .presence()
        .contains(vescpkg_rs_sys::VescIfAbi::SEM_CREATE)
    {
        return ServiceStatus::Unavailable;
    }
    match crate::FirmwareSemaphore::new() {
        Some(semaphore) => ServiceStatus::Active(semaphore),
        None => ServiceStatus::Failed(PackageStartError::AllocationFailed),
    }
}

fn try_optional_audio_with(
    capabilities: crate::FirmwareCapabilities,
) -> ServiceStatus<crate::FocAudio, core::convert::Infallible> {
    match capabilities.audio() {
        Ok(audio) => ServiceStatus::Active(audio),
        Err(_) => ServiceStatus::Unavailable,
    }
}

fn try_optional_plot_with(
    firmware: crate::Firmware,
    title: &core::ffi::CStr,
    channel: &core::ffi::CStr,
) -> ServiceStatus<crate::InitializedPlot, crate::PlotError> {
    match firmware.plot().init(title, channel) {
        Ok(plot) => ServiceStatus::Active(plot),
        Err(crate::PlotError::Unavailable) => ServiceStatus::Unavailable,
        Err(error) => ServiceStatus::Failed(error),
    }
}

fn optional_extensions_outcome(
    result: Result<crate::ExtensionRegistration, PackageStartError>,
) -> ServiceStatus<crate::ExtensionRegistration, PackageStartError> {
    match result {
        Ok(registration) if registration.is_complete() => ServiceStatus::Active(registration),
        Ok(_) => ServiceStatus::Failed(PackageStartError::ExtensionRegistrationIncomplete),
        Err(error) => ServiceStatus::Failed(error),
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
    /// On stop, `T`, the 511-byte reply buffer, spawned thread handles, and
    /// `RuntimeMutex` OS handles are dropped and freed, leaving only a tiny
    /// `STOPPED` admission tombstone so late callbacks fail closed. On host
    /// test fixtures, trusted host-owned slot metadata enforces
    /// [`crate::MAX_RETAINED_TOMBSTONE_GENERATIONS`] per loader slot.
    ///
    /// # Errors
    ///
    /// Returns [`PackageStartError`] when allocation fails, the slot is already
    /// occupied, or [`PackageStartError::ReloadTombstoneLimitReached`] is hit.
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

        #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
        {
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

            #[cfg(not(target_arch = "arm"))]
            {
                crate::runtime::prepare_host_slot_install(info)?;
                let mut owned_state = {
                    // A user-provided in-place initializer may panic after initializing
                    // pinned fields. Leak the allocation during unwinding so their drop
                    // guarantee is not violated; device panics already do not unwind.
                    let mut state = core::mem::ManuallyDrop::new(
                        crate::rust_alloc::boxed::Box::<S>::new_uninit(),
                    );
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
                let header =
                    crate::runtime::alloc_and_register_host_runtime_header::<S>(info, handle);
                info.arg = header.as_ptr().cast();
                info.stop_fun = Some(crate::firmware::stop_handler_for_loader(
                    info,
                    stop_owned_package_state::<S>,
                ));
                let callback_recorder = CallbackRecorder::new(handle, header);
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

    /// Run an optional startup probe without aborting package initialization on failure.
    pub fn try_optional_resource<T, E>(
        &mut self,
        init: impl FnOnce(&mut Self) -> ServiceStatus<T, E>,
    ) -> ServiceStatus<T, E> {
        init(self)
    }

    /// Probe an optional firmware capability and run its startup initializer when present.
    pub fn try_optional_service<C, T, E>(
        &mut self,
        probe: impl FnOnce(crate::FirmwareCapabilities) -> Result<C, crate::AbiError>,
        init: impl FnOnce(&mut Self, C) -> Result<T, E>,
    ) -> ServiceStatus<T, E> {
        let capabilities = self.firmware().capabilities();
        try_optional_service_with(self, capabilities, probe, init)
    }

    /// Acquire an optional [`crate::FirmwareSemaphore`], distinguishing absence from allocation failure.
    #[must_use]
    pub fn try_optional_semaphore(
        &mut self,
    ) -> ServiceStatus<crate::FirmwareSemaphore, PackageStartError> {
        try_optional_semaphore_with(self.firmware().capabilities())
    }

    /// Probe the optional FOC audio subsystem without failing startup when absent.
    #[must_use]
    pub fn try_optional_audio(
        &mut self,
    ) -> ServiceStatus<crate::FocAudio, core::convert::Infallible> {
        try_optional_audio_with(self.firmware().capabilities())
    }

    /// Initialize an optional firmware plot channel without failing startup when absent.
    #[must_use]
    pub fn try_optional_plot(
        &mut self,
        title: &core::ffi::CStr,
        channel: &core::ffi::CStr,
    ) -> ServiceStatus<crate::InitializedPlot, crate::PlotError> {
        try_optional_plot_with(self.firmware(), title, channel)
    }

    /// Register optional stateless `LispBM` extensions and report a typed status instead of failing startup.
    #[must_use]
    pub fn register_optional_extensions<const N: usize>(
        &mut self,
        descriptors: [crate::ExtensionDescriptor; N],
    ) -> ServiceStatus<crate::ExtensionRegistration, PackageStartError> {
        if !self
            .firmware()
            .capabilities()
            .presence()
            .contains(vescpkg_rs_sys::VescIfAbi::LBM_ADD_EXTENSION)
        {
            return ServiceStatus::Unavailable;
        }
        optional_extensions_outcome(self.register_extensions_partial(descriptors))
    }

    #[cfg(any(test, feature = "test-support"))]
    #[allow(dead_code, reason = "used by init lifecycle unit tests")]
    pub(crate) fn register_optional_extensions_with<B, const N: usize>(
        &mut self,
        lifecycle: &crate::lifecycle_core::PackageLifecycle<B>,
        descriptors: [crate::ExtensionDescriptor; N],
    ) -> ServiceStatus<crate::ExtensionRegistration, PackageStartError>
    where
        B: crate::bindings::LbmBindings,
    {
        optional_extensions_outcome(self.register_extensions_partial_with(lifecycle, descriptors))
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

    /// Take this lifecycle's recorder buffer and distinguish unavailable hardware from duplicate claims.
    #[must_use]
    pub fn try_optional_data_recorder_buffer(
        &mut self,
    ) -> ServiceStatus<crate::FirmwareDataRecorderBuffer, PackageStartError> {
        if self.data_recorder_buffer_taken {
            return ServiceStatus::Failed(PackageStartError::StateAlreadyInstalled);
        }
        ServiceStatus::from_option(self.take_data_recorder_buffer())
    }

    /// Run an optional startup probe without aborting package initialization on failure.
    pub fn try_optional_resource<T, E>(
        &mut self,
        init: impl FnOnce(&mut Self) -> ServiceStatus<T, E>,
    ) -> ServiceStatus<T, E> {
        init(self)
    }

    /// Probe an optional firmware capability and run its startup initializer when present.
    pub fn try_optional_service<C, T, E>(
        &mut self,
        probe: impl FnOnce(crate::FirmwareCapabilities) -> Result<C, crate::AbiError>,
        init: impl FnOnce(&mut Self, C) -> Result<T, E>,
    ) -> ServiceStatus<T, E> {
        let capabilities = self.firmware().capabilities();
        try_optional_service_with(self, capabilities, probe, init)
    }

    /// Acquire an optional [`crate::FirmwareSemaphore`], distinguishing absence from allocation failure.
    #[must_use]
    pub fn try_optional_semaphore(
        &mut self,
    ) -> ServiceStatus<crate::FirmwareSemaphore, PackageStartError> {
        try_optional_semaphore_with(self.firmware().capabilities())
    }

    /// Probe the optional FOC audio subsystem without failing startup when absent.
    #[must_use]
    pub fn try_optional_audio(
        &mut self,
    ) -> ServiceStatus<crate::FocAudio, core::convert::Infallible> {
        try_optional_audio_with(self.firmware().capabilities())
    }

    /// Initialize an optional firmware plot channel without failing startup when absent.
    #[must_use]
    pub fn try_optional_plot(
        &mut self,
        title: &core::ffi::CStr,
        channel: &core::ffi::CStr,
    ) -> ServiceStatus<crate::InitializedPlot, crate::PlotError> {
        try_optional_plot_with(self.firmware(), title, channel)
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
    pub fn spawn_threads<G>(&mut self, specs: G) -> Result<(), PackageStartError>
    where
        G: crate::thread::ThreadSpecGroup<S>,
    {
        self.spawn_threads_with_bindings(specs, crate::thread::RealThreadBindings)
    }

    pub(crate) fn spawn_threads_with_bindings<B, G>(
        &mut self,
        specs: G,
        bindings: B,
    ) -> Result<(), PackageStartError>
    where
        B: crate::thread::ThreadBindings,
        G: crate::thread::ThreadSpecGroup<S>,
    {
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
        #[cfg(all(feature = "test-support", not(test)))]
        crate::test_ffi::register_custom_config_len(LEN);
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

    /// Register optional `LispBM` extensions and report a typed status instead of failing startup.
    #[must_use]
    pub fn register_optional_extensions<const N: usize>(
        &mut self,
        descriptors: [crate::ExtensionDescriptor<S>; N],
    ) -> ServiceStatus<crate::ExtensionRegistration, PackageStartError> {
        if !self
            .firmware()
            .capabilities()
            .presence()
            .contains(vescpkg_rs_sys::VescIfAbi::LBM_ADD_EXTENSION)
        {
            return ServiceStatus::Unavailable;
        }
        optional_extensions_outcome(self.register_extensions_partial(descriptors))
    }

    #[cfg(any(test, feature = "test-support"))]
    #[allow(dead_code, reason = "used by init lifecycle unit tests")]
    pub(crate) fn register_optional_extensions_with<B, const N: usize>(
        &mut self,
        lifecycle: &crate::lifecycle_core::PackageLifecycle<B>,
        descriptors: [crate::ExtensionDescriptor<S>; N],
    ) -> ServiceStatus<crate::ExtensionRegistration, PackageStartError>
    where
        B: crate::bindings::LbmBindings,
    {
        optional_extensions_outcome(self.register_extensions_partial_with(lifecycle, descriptors))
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

mod macros;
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
mod tests;

#[cfg(test)]
mod optional_service_tests {
    use super::{PackageStartError, ServiceStatus};
    use crate::ffi;
    use crate::test_support::{FakeBindings, stubs};

    #[test]
    fn service_status_combinators_preserve_active_unavailable_and_failed_states() {
        let active: ServiceStatus<u32, &'static str> = ServiceStatus::from_option(Some(10));
        assert!(active.is_active());
        assert!(!active.is_unavailable());
        assert!(!active.is_failed());
        assert_eq!(active.as_ref().active(), Some(&10));
        assert_eq!(active.map(|v| v * 2).active(), Some(20));
        assert_eq!(
            active
                .and_then(|v| ServiceStatus::Active(v + 5))
                .into_result(|| "missing"),
            Ok(15)
        );

        let unavailable: ServiceStatus<u32, &'static str> = ServiceStatus::from_option(None);
        assert!(unavailable.is_unavailable());
        assert_eq!(unavailable.error(), None);
        assert_eq!(
            unavailable.into_result(|| "unavailable"),
            Err("unavailable")
        );

        let failed: ServiceStatus<u32, u8> = ServiceStatus::from_optional_result(Some(Err(7)));
        assert!(failed.is_failed());
        assert_eq!(failed.map_err(|e| e + 1).error(), Some(8));
        assert_eq!(
            ServiceStatus::<u32, u8>::from_optional_result(None),
            ServiceStatus::Unavailable
        );
        assert_eq!(
            ServiceStatus::<u32, u8>::from_result(Ok(3)),
            ServiceStatus::Active(3)
        );
    }

    #[test]
    fn register_optional_extensions_with_reports_complete_and_incomplete_statuses() {
        let mut info = ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x2000,
        };
        let accepting = FakeBindings::new();
        let lifecycle = crate::lifecycle_core::PackageLifecycle::new(&accepting);
        let mut start = super::PackageStart::from_lib_info(&mut info);
        start.install_stop_hook().unwrap();
        let first = crate::ExtensionDescriptor::from_handler(
            crate::extension_name!("ext-opt-a"),
            stubs::extension_handler,
        );
        let second = crate::ExtensionDescriptor::from_handler(
            crate::extension_name!("ext-opt-b"),
            stubs::extension_handler,
        );

        assert_eq!(
            start.register_optional_extensions_with(&lifecycle, [first]),
            ServiceStatus::Active(crate::ExtensionRegistration::new(1, 1))
        );

        let partial = FakeBindings::with_add_results([true, false]);
        let partial_lifecycle = crate::lifecycle_core::PackageLifecycle::new(&partial);
        assert_eq!(
            start.register_optional_extensions_with(&partial_lifecycle, [first, second]),
            ServiceStatus::Failed(PackageStartError::ExtensionRegistrationIncomplete)
        );
        assert!(start.finish_start(false));
    }
}
