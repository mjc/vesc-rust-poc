//! Package state shared by startup and firmware callbacks.

#[cfg(any(test, target_arch = "arm"))]
use core::any::TypeId;
use core::cell::UnsafeCell;
#[cfg(not(target_arch = "arm"))]
use core::hint::spin_loop;
use core::marker::PhantomData;
use core::ptr::NonNull;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::AtomicPtr;
#[cfg(any(test, target_arch = "arm"))]
use core::sync::atomic::AtomicU32;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicUsize, Ordering};

#[cfg(not(target_arch = "arm"))]
const EMPTY: u8 = 0;
const INSTALLING: u8 = 1;
const RUNNING: u8 = 2;
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
const STOPPING: u8 = 3;
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
const STOPPED: u8 = 4;
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
const CLAIMING: u8 = 5;
#[cfg(target_arch = "arm")]
const APP_DATA_CALLBACK: u8 = 1;
#[cfg(target_arch = "arm")]
const CUSTOM_CONFIG_CALLBACKS: u8 = 1 << 1;
#[cfg(target_arch = "arm")]
const IMU_CALLBACK: u8 = 1 << 2;

#[derive(Clone, Copy, Default)]
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) struct CallbackRegistrations {
    app_data: bool,
    custom_config: bool,
    imu: bool,
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
impl CallbackRegistrations {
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
}

/// Disable every typed callback trampoline owned by the SDK before package
/// state is torn down. Raw callback registration remains an explicit unsafe
/// escape hatch and is not touched by this fail-closed gate.
#[cfg(not(target_arch = "arm"))]
#[cfg_attr(test, allow(dead_code))]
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
pub(crate) fn release_callback_registrations() {
    release_app_data_registration();
    release_custom_config_registration();
}

#[cfg(not(target_arch = "arm"))]
#[cfg(any(test, feature = "test-support"))]
#[derive(Clone, Copy)]
pub(crate) struct CallbackRecorder {
    state: NonNull<core::ffi::c_void>,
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
    pub(crate) fn new<T: crate::PackageRuntimeState>(state: NonNull<T>) -> Self {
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
        unsafe { (self.finish_start)(self.state, started) }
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
    pub(crate) fn new<T: crate::PackageRuntimeState>(state: NonNull<T>) -> Self {
        Self(state.cast())
    }

    pub(crate) fn gpio_leases(self) -> Option<&'static AtomicU32> {
        // SAFETY: `CallbackRecorder::new` receives the live package state pointer.
        unsafe { firmware_runtime_untyped_gpio_leases(self.0) }
    }

    pub(crate) fn data_recorder_claimed(self) -> Option<&'static AtomicBool> {
        // SAFETY: `CallbackRecorder::new` receives the live package state pointer.
        unsafe { firmware_runtime_untyped_data_recorder_claimed(self.0) }
    }

    fn update(self, flag: u8, registered: bool) -> bool {
        // SAFETY: `CallbackRecorder::new` receives the live package state pointer.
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
        // SAFETY: this recorder retains the live state pointer supplied at construction.
        let Some(runtime) = (unsafe { firmware_runtime_from_untyped_state(self.0) }) else {
            return false;
        };
        finish_firmware_start(runtime, started)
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

/// Package-state identity shared by firmware startup and callbacks.
///
/// On firmware this is a zero-sized marker: mutable lifecycle state lives in
/// firmware heap RAM beside `T`, never in the flash-backed package image.
/// Callers use [`Self::with`] or [`Self::with_mut`] so temporary state borrows
/// remain scoped to a callback.
pub struct PackageStateStore<T> {
    #[cfg(not(target_arch = "arm"))]
    state: AtomicPtr<T>,
    #[cfg(not(target_arch = "arm"))]
    phase: AtomicU8,
    #[cfg(not(target_arch = "arm"))]
    active: AtomicUsize,
    #[cfg(not(target_arch = "arm"))]
    host_lock: AtomicBool,
    #[cfg(not(target_arch = "arm"))]
    threads: UnsafeCell<Option<crate::thread::ThreadGroup>>,
    #[cfg(not(target_arch = "arm"))]
    #[cfg(any(test, feature = "test-support"))]
    callbacks: UnsafeCell<CallbackRegistrations>,
    _state: PhantomData<UnsafeCell<T>>,
}

#[cfg(target_arch = "arm")]
const _: [(); 0] = [(); core::mem::size_of::<PackageStateStore<()>>()];

#[cfg(any(test, target_arch = "arm"))]
const RUNTIME_MAGIC: u32 = 0x5652_5354;

#[cfg(any(test, target_arch = "arm"))]
pub(crate) struct CallbackFlags {
    pub(crate) can_sid_registered: AtomicBool,
    pub(crate) can_eid_registered: AtomicBool,
    pub(crate) can_sid_active: AtomicBool,
    pub(crate) can_eid_active: AtomicBool,
    pub(crate) command_reply_owned: AtomicBool,
    pub(crate) command_reply_active: AtomicBool,
    pub(crate) encoder_owned: AtomicBool,
    pub(crate) encoder_active: AtomicBool,
    pub(crate) imu_lease_registered: AtomicBool,
    pub(crate) imu_lease_active: AtomicBool,
    pub(crate) packet_codec_registered: AtomicBool,
    pub(crate) packet_codec_active: AtomicBool,
    pub(crate) pwm_callback_registered: AtomicBool,
    pub(crate) pwm_callback_active: AtomicBool,
    pub(crate) terminal_owned: AtomicBool,
    pub(crate) terminal_active: AtomicBool,
}

#[cfg(any(test, target_arch = "arm"))]
impl CallbackFlags {
    pub(crate) const fn new() -> Self {
        Self {
            can_sid_registered: AtomicBool::new(false),
            can_eid_registered: AtomicBool::new(false),
            can_sid_active: AtomicBool::new(false),
            can_eid_active: AtomicBool::new(false),
            command_reply_owned: AtomicBool::new(false),
            command_reply_active: AtomicBool::new(false),
            encoder_owned: AtomicBool::new(false),
            encoder_active: AtomicBool::new(false),
            imu_lease_registered: AtomicBool::new(false),
            imu_lease_active: AtomicBool::new(false),
            packet_codec_registered: AtomicBool::new(false),
            packet_codec_active: AtomicBool::new(false),
            pwm_callback_registered: AtomicBool::new(false),
            pwm_callback_active: AtomicBool::new(false),
            terminal_owned: AtomicBool::new(false),
            terminal_active: AtomicBool::new(false),
        }
    }

    pub(crate) fn disable_all(&self) {
        self.can_sid_active.store(false, Ordering::Release);
        self.can_eid_active.store(false, Ordering::Release);
        self.command_reply_active.store(false, Ordering::Release);
        self.encoder_active.store(false, Ordering::Release);
        self.imu_lease_active.store(false, Ordering::Release);
        self.packet_codec_active.store(false, Ordering::Release);
        self.pwm_callback_active.store(false, Ordering::Release);
        self.terminal_active.store(false, Ordering::Release);
    }
}

#[cfg(any(test, target_arch = "arm"))]
#[repr(C)]
struct FirmwareRuntime {
    magic: u32,
    state_type: TypeId,
    state: *mut core::ffi::c_void,
    state_lock: AtomicBool,
    app_data_reply_buffer_lock: AtomicBool,
    app_data_reply_buffer: UnsafeCell<crate::firmware::AppDataReplyBuffer>,
    phase: AtomicU8,
    active: AtomicUsize,
    gpio_leases: AtomicU32,
    data_recorder_claimed: AtomicBool,
    callback_flags: CallbackFlags,
    threads: UnsafeCell<Option<crate::thread::ThreadGroup>>,
    callbacks: UnsafeCell<CallbackRegistrations>,
}

#[cfg(target_arch = "arm")]
pub(crate) unsafe fn firmware_runtime_gpio_leases<T: 'static>(
    state: NonNull<T>,
) -> Option<&'static AtomicU32> {
    // SAFETY: the state pointer is supplied by the typed thread entrypoint and
    // was allocated with the runtime backlink immediately before `T`.
    unsafe { firmware_runtime_from_state(state) }.map(|runtime| &runtime.gpio_leases)
}

#[cfg(target_arch = "arm")]
pub(crate) unsafe fn firmware_runtime_untyped_gpio_leases(
    state: NonNull<core::ffi::c_void>,
) -> Option<&'static AtomicU32> {
    // SAFETY: the caller guarantees `state` was allocated via `firmware_runtime_state_pointer`.
    unsafe { firmware_runtime_from_untyped_state(state) }.map(|runtime| &runtime.gpio_leases)
}

#[cfg(target_arch = "arm")]
pub(crate) unsafe fn firmware_runtime_untyped_data_recorder_claimed(
    state: NonNull<core::ffi::c_void>,
) -> Option<&'static AtomicBool> {
    // SAFETY: the caller guarantees `state` was allocated via `firmware_runtime_state_pointer`.
    unsafe { firmware_runtime_from_untyped_state(state) }
        .map(|runtime| &runtime.data_recorder_claimed)
}

#[cfg(target_arch = "arm")]
pub(crate) unsafe fn reset_firmware_runtime_gpio_leases<T: 'static>(state: NonNull<T>) {
    // SAFETY: the caller supplies the live package state allocated with a
    // `FirmwareRuntime` backlink immediately before `T`.
    if let Some(leases) = unsafe { firmware_runtime_gpio_leases(state) } {
        leases.store(0, Ordering::Release);
    }
}

#[cfg(target_arch = "arm")]
pub(crate) unsafe fn disable_firmware_runtime_callback_dispatch<T: 'static>(state: NonNull<T>) {
    // SAFETY: the caller supplies the live package state allocated with a
    // `FirmwareRuntime` backlink immediately before `T`.
    if let Some(runtime) = unsafe { firmware_runtime_from_state(state) } {
        runtime.callback_flags.disable_all();
    }
}

#[cfg(all(not(test), target_arch = "arm"))]
pub(crate) fn current_native_image() -> vescpkg_rs_sys::NativeImage {
    unsafe extern "C" {
        fn __vescpkg_program_address() -> u32;
    }
    // SAFETY: `package_start!` emits `__vescpkg_program_address` in every ARM
    // native package image to return `&prog_ptr` without relocations.
    vescpkg_rs_sys::NativeImage::new(unsafe { __vescpkg_program_address() })
}

#[cfg(all(not(test), target_arch = "arm"))]
pub(crate) fn current_callback_flags() -> Option<&'static CallbackFlags> {
    unsafe extern "C" {
        fn __vescpkg_program_address() -> u32;
    }
    // SAFETY: `package_start!` emits `__vescpkg_program_address` in every ARM
    // native package image.
    let prog_addr = unsafe { __vescpkg_program_address() };
    // SAFETY: `prog_addr` is this loaded package's base address; `vesc_get_arg`
    // returns null or the loader's argument pointer slot for this package.
    let slot = unsafe { crate::ffi::vesc_get_arg(prog_addr) };
    // SAFETY: a non-null slot is loader-owned storage for one pointer; reading
    // copies the pointer value without taking ownership of the slot.
    let arg = unsafe { NonNull::new(slot)?.as_ptr().read() };
    let state = NonNull::new(arg)?;
    // SAFETY: `state` comes from this package's ARG slot; the lookup validates
    // `RUNTIME_MAGIC` and `runtime.state == state`, and the runtime tombstone
    // stays allocated for the firmware process lifetime.
    let runtime = unsafe { firmware_runtime_from_untyped_state(state) }?;
    matches!(runtime.phase.load(Ordering::Acquire), INSTALLING | RUNNING)
        .then_some(&runtime.callback_flags)
}

#[cfg(any(test, target_arch = "arm"))]
// SAFETY: every mutable field is accessed while `state_lock` is held, except the
// atomic lifecycle counters used to admit and drain those locked accesses.
unsafe impl Sync for FirmwareRuntime {}

#[cfg(any(test, target_arch = "arm"))]
const fn firmware_state_alignment<T>() -> usize {
    let pointer = core::mem::align_of::<*mut FirmwareRuntime>();
    let state = core::mem::align_of::<T>();
    if state > pointer { state } else { pointer }
}

#[cfg(any(test, target_arch = "arm"))]
pub(crate) fn firmware_runtime_allocation_size<T>() -> Option<usize> {
    core::mem::size_of::<FirmwareRuntime>()
        .checked_add(core::mem::size_of::<*mut FirmwareRuntime>())?
        .checked_add(firmware_state_alignment::<T>().saturating_sub(1))?
        .checked_add(if core::mem::size_of::<T>() == 0 {
            1
        } else {
            core::mem::size_of::<T>()
        })
}

#[cfg(any(test, target_arch = "arm"))]
/// Return the `T` address within a runtime allocation and install its backlink.
///
/// # Safety
///
/// `allocation` must point to writable firmware heap memory of at least
/// `firmware_runtime_allocation_size::<T>()` bytes.
pub(crate) unsafe fn firmware_runtime_state_pointer<T>(
    allocation: NonNull<core::ffi::c_void>,
) -> NonNull<T> {
    let after_runtime = allocation.as_ptr().cast::<u8>().wrapping_add(
        core::mem::size_of::<FirmwareRuntime>()
            .saturating_add(core::mem::size_of::<*mut FirmwareRuntime>()),
    );
    let align = firmware_state_alignment::<T>();
    let alignment_mask = align.saturating_sub(1);
    let state = after_runtime
        .map_addr(|address| address.saturating_add(alignment_mask) & !alignment_mask)
        .cast::<T>();
    let backlink = state.cast::<*mut FirmwareRuntime>().wrapping_sub(1);
    // SAFETY: the allocation-size calculation reserves this pointer-sized slot
    // immediately before the aligned state address.
    unsafe { backlink.write(allocation.as_ptr().cast()) };
    // SAFETY: adding an in-bounds offset to a non-null allocation cannot yield null.
    unsafe { NonNull::new_unchecked(state) }
}

#[cfg(any(test, target_arch = "arm"))]
/// Resolve the live runtime header installed immediately before `state`.
///
/// # Safety
///
/// `state` must be the `T` pointer produced by [`firmware_runtime_state_pointer`]
/// and its allocation must remain live for the returned reference.
unsafe fn firmware_runtime_from_state<T: 'static>(
    state: NonNull<T>,
) -> Option<&'static FirmwareRuntime> {
    // SAFETY: the caller's contract is identical after erasing `T`.
    let runtime = unsafe { firmware_runtime_from_untyped_state(state.cast()) }?;
    (runtime.state_type == TypeId::of::<T>()).then_some(runtime)
}

#[cfg(any(test, target_arch = "arm"))]
unsafe fn firmware_runtime_from_untyped_state(
    state: NonNull<core::ffi::c_void>,
) -> Option<&'static FirmwareRuntime> {
    let backlink = state
        .cast::<*mut FirmwareRuntime>()
        .as_ptr()
        .wrapping_sub(1);
    // SAFETY: the caller guarantees `state` was produced by the layout helper,
    // which initialized the in-bounds backlink slot.
    let runtime = unsafe { NonNull::new(backlink.read()) }?;
    // SAFETY: the caller also guarantees the runtime allocation remains live.
    let runtime = unsafe { runtime.as_ref() };
    (runtime.magic == RUNTIME_MAGIC && runtime.state == state.as_ptr()).then_some(runtime)
}

#[cfg(any(test, target_arch = "arm"))]
struct FirmwareRuntimeBorrow<'a>(&'a FirmwareRuntime);

#[cfg(any(test, target_arch = "arm"))]
impl Drop for FirmwareRuntimeBorrow<'_> {
    fn drop(&mut self) {
        #[cfg(target_arch = "arm")]
        release_firmware_runtime_borrow(self.0);
        #[cfg(not(target_arch = "arm"))]
        self.0.state_lock.store(false, Ordering::Release);
    }
}

#[cfg(target_arch = "arm")]
#[inline(never)]
fn release_firmware_runtime_borrow(runtime: &FirmwareRuntime) {
    runtime.state_lock.store(false, Ordering::Release);
}

#[cfg(target_arch = "arm")]
struct FirmwareStateLockGuard(&'static FirmwareRuntime);

#[cfg(target_arch = "arm")]
impl Drop for FirmwareStateLockGuard {
    fn drop(&mut self) {
        release_firmware_state_lock(self.0);
    }
}

#[cfg(target_arch = "arm")]
#[inline(never)]
fn release_firmware_state_lock(runtime: &'static FirmwareRuntime) {
    runtime.state_lock.store(false, Ordering::Release);
    runtime.active.fetch_sub(1, Ordering::AcqRel);
}

#[cfg(target_arch = "arm")]
#[inline(never)]
fn acquire_firmware_state_lock(
    runtime: &'static FirmwareRuntime,
) -> Option<FirmwareStateLockGuard> {
    if !enter_firmware(runtime) {
        return None;
    }
    let borrow = borrow_firmware_runtime(runtime);
    if matches!(runtime.phase.load(Ordering::Acquire), INSTALLING | RUNNING) {
        core::mem::forget(borrow);
        Some(FirmwareStateLockGuard(runtime))
    } else {
        drop(borrow);
        runtime.active.fetch_sub(1, Ordering::AcqRel);
        None
    }
}

#[cfg(any(test, target_arch = "arm"))]
fn borrow_firmware_runtime(runtime: &FirmwareRuntime) -> FirmwareRuntimeBorrow<'_> {
    while runtime
        .state_lock
        .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        #[cfg(target_arch = "arm")]
        unsafe {
            // SAFETY: firmware callbacks and package threads run in ChibiOS thread context.
            crate::ffi::vesc_sleep_us(1);
        }
        #[cfg(not(target_arch = "arm"))]
        spin_loop();
    }
    FirmwareRuntimeBorrow(runtime)
}

#[cfg(any(test, target_arch = "arm"))]
struct FirmwareAppDataReplyBufferBorrow<'a>(&'a FirmwareRuntime);

#[cfg(any(test, target_arch = "arm"))]
impl Drop for FirmwareAppDataReplyBufferBorrow<'_> {
    fn drop(&mut self) {
        self.0
            .app_data_reply_buffer_lock
            .store(false, Ordering::Release);
    }
}

#[cfg(any(test, target_arch = "arm"))]
fn borrow_firmware_app_data_reply_buffer(
    runtime: &FirmwareRuntime,
) -> FirmwareAppDataReplyBufferBorrow<'_> {
    while runtime
        .app_data_reply_buffer_lock
        .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        #[cfg(target_arch = "arm")]
        unsafe {
            // SAFETY: firmware callbacks run in ChibiOS thread context.
            crate::ffi::vesc_sleep_us(1);
        }
        #[cfg(not(target_arch = "arm"))]
        spin_loop();
    }
    FirmwareAppDataReplyBufferBorrow(runtime)
}

#[cfg(target_arch = "arm")]
unsafe fn update_firmware_callbacks(
    state: NonNull<core::ffi::c_void>,
    update: impl FnOnce(&mut CallbackRegistrations),
) -> bool {
    // SAFETY: the caller guarantees this is the live firmware runtime state.
    let Some(runtime) = (unsafe { firmware_runtime_from_untyped_state(state) }) else {
        return false;
    };
    let _borrow = borrow_firmware_runtime(runtime);
    let running = matches!(runtime.phase.load(Ordering::Acquire), INSTALLING | RUNNING);
    if running {
        // SAFETY: the runtime borrow serializes callback registration access.
        update(unsafe { &mut *runtime.callbacks.get() });
    }
    running
}

// SAFETY: all access to `T` is serialized by the runtime state lock on device and
// by the host-only test lock otherwise. Moving access between firmware threads
// therefore requires `T: Send`, not `T: Sync`.
unsafe impl<T: Send> Sync for PackageStateStore<T> {}

/// Whether stopped package state can be destroyed safely.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PackageStopDisposition {
    /// Drop the state after package-owned resources stop.
    Drop,
    /// Keep the allocation alive because external hardware may still reference it.
    Retain,
}

/// Loader-owned package state with package-specific stop behavior.
pub trait PackageRuntimeState: Sized + Send + 'static {
    /// Return the callback-visible slot for this state.
    fn runtime_store() -> &'static PackageStateStore<Self>;

    /// Stop package-owned resources and report whether the state is safe to free.
    fn stop(&mut self) -> PackageStopDisposition {
        PackageStopDisposition::Drop
    }
}

#[cfg(not(target_arch = "arm"))]
struct PackageStateBorrow<'a, T> {
    store: &'a PackageStateStore<T>,
    _state: PhantomData<&'a T>,
}

#[cfg(not(target_arch = "arm"))]
impl<T> Drop for PackageStateBorrow<'_, T> {
    fn drop(&mut self) {
        self.store.host_lock.store(false, Ordering::Release);
    }
}

struct PackageStateEntry<'a, T> {
    #[cfg(not(target_arch = "arm"))]
    store: &'a PackageStateStore<T>,
    #[cfg(target_arch = "arm")]
    runtime: &'a FirmwareRuntime,
    _state: PhantomData<&'a T>,
}

impl<T> Drop for PackageStateEntry<'_, T> {
    fn drop(&mut self) {
        #[cfg(target_arch = "arm")]
        self.runtime.active.fetch_sub(1, Ordering::AcqRel);
        #[cfg(not(target_arch = "arm"))]
        self.store.active.fetch_sub(1, Ordering::AcqRel);
    }
}

#[cfg(any(test, target_arch = "arm"))]
fn finish_firmware_runtime(runtime: &FirmwareRuntime) {
    runtime.phase.store(STOPPED, Ordering::Release);
}

#[cfg(any(test, target_arch = "arm"))]
fn enter_firmware(runtime: &FirmwareRuntime) -> bool {
    if !matches!(runtime.phase.load(Ordering::Acquire), INSTALLING | RUNNING) {
        return false;
    }
    runtime.active.fetch_add(1, Ordering::AcqRel);
    if matches!(runtime.phase.load(Ordering::Acquire), INSTALLING | RUNNING) {
        true
    } else {
        runtime.active.fetch_sub(1, Ordering::AcqRel);
        false
    }
}

#[cfg(target_arch = "arm")]
fn finish_firmware_start(runtime: &FirmwareRuntime, started: bool) -> bool {
    let running = started
        && runtime
            .phase
            .compare_exchange(INSTALLING, RUNNING, Ordering::AcqRel, Ordering::Acquire)
            .is_ok();
    runtime.active.fetch_sub(1, Ordering::AcqRel);
    running
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
fn begin_stop_phase(phase: &AtomicU8) -> bool {
    loop {
        let current = phase.load(Ordering::Acquire);
        if !matches!(current, INSTALLING | RUNNING) {
            return false;
        }
        if phase
            .compare_exchange(current, STOPPING, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            return true;
        }
    }
}

enum StateIdentity<T> {
    #[cfg(not(target_arch = "arm"))]
    Installed,
    Firmware(unsafe fn() -> Option<NonNull<T>>),
}

pub(crate) enum ExpectedState<T> {
    #[cfg(not(target_arch = "arm"))]
    Any,
    Exact(NonNull<T>),
}

impl<T> Clone for ExpectedState<T> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<T> Copy for ExpectedState<T> {}

impl<T> Clone for StateIdentity<T> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<T> Copy for StateIdentity<T> {}

/// Package state shared by package callbacks.
///
/// C map: `ARG(PROG_ADDR)` resolves the package's loader-owned state at
/// `third_party/vesc_pkg_lib/vesc_c_if.h:697-700`; VESC implements that lookup
/// in `third_party/vesc/lispBM/lispif_c_lib.c:151-158`. The runtime slot is the
/// Rust-owned fast path, while `fallback` preserves the firmware lookup used by
/// callbacks that can run without that slot installed.
pub struct PackageStateAccess<'a, T: Send + 'static> {
    #[cfg(not(target_arch = "arm"))]
    runtime: &'a PackageStateStore<T>,
    #[cfg(target_arch = "arm")]
    _runtime: PhantomData<&'a PackageStateStore<T>>,
    identity: StateIdentity<T>,
}

/// One admitted callback session with scoped package-state phases.
///
/// The lifecycle entry keeps package state alive for the whole callback while
/// each [`Self::with_state`] call independently acquires and releases the state
/// lock.
pub(crate) struct PackageStateSession<'a, T: Send + 'static> {
    state: NonNull<T>,
    entry: PackageStateEntry<'a, T>,
}

impl<T: Send + 'static> PackageStateSession<'_, T> {
    #[cfg(target_arch = "arm")]
    pub(crate) fn gpio_leases(&self) -> Option<&'static AtomicU32> {
        // SAFETY: `self.state` stays live for the admitted callback session.
        unsafe { firmware_runtime_gpio_leases(self.state) }
    }

    pub(crate) fn with_state<R>(
        &mut self,
        operation: impl for<'state> FnOnce(&'state mut T) -> R,
    ) -> R {
        #[cfg(not(target_arch = "arm"))]
        let _borrow = self.entry.store.borrow_exclusive();
        #[cfg(target_arch = "arm")]
        let _borrow = borrow_firmware_runtime(self.entry.runtime);
        let mut state = self.state;
        // SAFETY: the callback session's lifecycle entry keeps `state` live,
        // and the scoped runtime borrow provides exclusive mutable access.
        operation(unsafe { state.as_mut() })
    }
}

impl<'a, T: Send + 'static> PackageStateAccess<'a, T> {
    /// Build a source backed only by the installed runtime slot.
    #[must_use]
    #[cfg(not(target_arch = "arm"))]
    pub const fn runtime(runtime: &'a mut PackageStateStore<T>) -> Self {
        Self {
            runtime,
            identity: StateIdentity::Installed,
        }
    }

    #[must_use]
    #[cfg(not(target_arch = "arm"))]
    pub(crate) const fn from_store(runtime: &'a PackageStateStore<T>) -> Self {
        Self {
            runtime,
            identity: StateIdentity::Installed,
        }
    }

    /// Build access that prefers the store and falls back to firmware state.
    ///
    /// # Safety
    ///
    /// The fallback must return a non-null pointer to a live `T` whenever it returns
    /// `Some`. The pointed-to state must remain valid for the duration of each callback,
    /// and all callback access to that state must be coordinated through this store.
    pub(crate) const unsafe fn with_firmware_fallback(
        #[cfg(not(target_arch = "arm"))] runtime: &'a PackageStateStore<T>,
        #[cfg(target_arch = "arm")] _runtime: &'a PackageStateStore<T>,
        firmware_state: unsafe fn() -> Option<NonNull<T>>,
    ) -> Self {
        Self {
            #[cfg(not(target_arch = "arm"))]
            runtime,
            #[cfg(target_arch = "arm")]
            _runtime: PhantomData,
            identity: StateIdentity::Firmware(firmware_state),
        }
    }

    /// Run `f` with package state, preferring the runtime slot over loader state.
    #[must_use]
    pub fn with<R>(&mut self, f: impl for<'state> FnOnce(&'state T) -> R) -> Option<R> {
        let expected = self.expected_state()?;
        #[cfg(not(target_arch = "arm"))]
        {
            self.runtime.with_expected(expected, f)
        }
        #[cfg(target_arch = "arm")]
        {
            PackageStateStore::<T>::with_expected(expected, f)
        }
    }

    /// Run `f` with mutable package state, preferring the runtime slot over loader state.
    #[must_use]
    pub fn with_mut<R>(&mut self, f: impl for<'state> FnOnce(&'state mut T) -> R) -> Option<R> {
        let expected = self.expected_state()?;
        #[cfg(not(target_arch = "arm"))]
        {
            self.runtime.with_expected_mut(expected, f)
        }
        #[cfg(target_arch = "arm")]
        {
            PackageStateStore::<T>::with_expected_mut(expected, f)
        }
    }

    pub(crate) fn begin_callback(&self) -> Option<PackageStateSession<'a, T>> {
        let expected = self.expected_state()?;
        #[cfg(not(target_arch = "arm"))]
        {
            let entry = self.runtime.enter()?;
            let state = self.runtime.running_state(expected)?;
            Some(PackageStateSession { state, entry })
        }
        #[cfg(target_arch = "arm")]
        {
            let (state, runtime) = PackageStateStore::<T>::running_firmware(expected)?;
            let entry = PackageStateStore::<T>::enter(runtime)?;
            Some(PackageStateSession { state, entry })
        }
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn with_app_data_reply_buffer<R>(
        &self,
        f: impl FnOnce(&mut crate::firmware::AppDataReplyBuffer) -> R,
    ) -> Option<R> {
        let expected = self.expected_state()?;
        PackageStateStore::<T>::with_app_data_reply_buffer(expected, f)
    }

    fn expected_state(&self) -> Option<ExpectedState<T>> {
        match self.identity {
            #[cfg(not(target_arch = "arm"))]
            StateIdentity::Installed => Some(ExpectedState::Any),
            // SAFETY: construction requires this function to return the live
            // state installed for the same package type.
            StateIdentity::Firmware(state) => unsafe { state() }.map(ExpectedState::Exact),
        }
    }
}

impl<T: Send + 'static> PackageStateStore<T> {
    /// Create an empty package-state slot.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            #[cfg(not(target_arch = "arm"))]
            state: AtomicPtr::new(core::ptr::null_mut()),
            #[cfg(not(target_arch = "arm"))]
            phase: AtomicU8::new(EMPTY),
            #[cfg(not(target_arch = "arm"))]
            active: AtomicUsize::new(0),
            #[cfg(not(target_arch = "arm"))]
            host_lock: AtomicBool::new(false),
            #[cfg(not(target_arch = "arm"))]
            threads: UnsafeCell::new(None),
            #[cfg(not(target_arch = "arm"))]
            #[cfg(any(test, feature = "test-support"))]
            callbacks: UnsafeCell::new(CallbackRegistrations {
                app_data: false,
                custom_config: false,
                imu: false,
            }),
            _state: PhantomData,
        }
    }

    #[cfg(not(target_arch = "arm"))]
    fn borrow_exclusive(&self) -> PackageStateBorrow<'_, T> {
        while self
            .host_lock
            .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            spin_loop();
        }
        PackageStateBorrow {
            store: self,
            _state: PhantomData,
        }
    }

    #[cfg(not(target_arch = "arm"))]
    fn owns(&self, state: NonNull<T>) -> bool {
        NonNull::new(self.state.load(Ordering::Acquire)) == Some(state)
    }

    #[cfg(target_arch = "arm")]
    fn borrow_exclusive(runtime: &FirmwareRuntime) -> FirmwareRuntimeBorrow<'_> {
        borrow_firmware_runtime(runtime)
    }

    /// Install package state for later callback access.
    ///
    /// # Safety
    ///
    /// `state` must outlive every callback that can access this slot, and the
    /// caller must clear the slot before freeing it.
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) unsafe fn install(&self, state: &mut T) -> bool {
        let state_ptr = NonNull::from(&mut *state);
        // SAFETY: the caller's lifetime guarantee covers the state and its
        // allocation identity until this store is cleared.
        if !unsafe { self.install_owned(state, state_ptr.cast()) } {
            return false;
        }
        self.finish_start(state_ptr, true)
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) unsafe fn install_owned(
        &self,
        state: &mut T,
        allocation: NonNull<core::ffi::c_void>,
    ) -> bool {
        let phase = self.phase.load(Ordering::Acquire);
        if !matches!(phase, EMPTY | STOPPED)
            || self
                .phase
                .compare_exchange(phase, CLAIMING, Ordering::AcqRel, Ordering::Acquire)
                .is_err()
        {
            return false;
        }
        // `CLAIMING` blocks concurrent installers, `enter()`, and `begin_stop()`
        // while we initialize `state` and increment `active` before publishing
        // `INSTALLING`. Using `fetch_add` instead of `store(1)` avoids clobbering
        // a concurrent `enter()` that passed its initial phase check on a prior
        // lifecycle and is about to observe `CLAIMING` and decrement `active`.
        self.state
            .store(core::ptr::from_mut(state), Ordering::Release);
        let _ = allocation;
        self.active.fetch_add(1, Ordering::AcqRel);
        self.phase.store(INSTALLING, Ordering::Release);
        true
    }

    #[cfg(target_arch = "arm")]
    pub(crate) unsafe fn install_owned(
        state: &mut T,
        allocation: NonNull<core::ffi::c_void>,
    ) -> bool {
        let runtime = allocation.cast::<FirmwareRuntime>();
        // SAFETY: `allocation` reserves and aligns a `FirmwareRuntime` header
        // before `state`; startup has exclusive ownership of it here.
        unsafe {
            runtime.as_ptr().write(FirmwareRuntime {
                magic: RUNTIME_MAGIC,
                state_type: TypeId::of::<T>(),
                state: core::ptr::from_mut(state).cast(),
                state_lock: AtomicBool::new(false),
                app_data_reply_buffer_lock: AtomicBool::new(false),
                app_data_reply_buffer: UnsafeCell::new(crate::firmware::AppDataReplyBuffer::new()),
                phase: AtomicU8::new(INSTALLING),
                active: AtomicUsize::new(1),
                gpio_leases: AtomicU32::new(0),
                data_recorder_claimed: AtomicBool::new(false),
                callback_flags: CallbackFlags::new(),
                threads: UnsafeCell::new(None),
                callbacks: UnsafeCell::new(CallbackRegistrations::default()),
            });
        }
        true
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn finish_start(&self, state: NonNull<T>, started: bool) -> bool {
        let Some(runtime_state) = NonNull::new(self.state.load(Ordering::Acquire)) else {
            return false;
        };
        if runtime_state != state {
            return false;
        }
        let (phase, active) = (&self.phase, &self.active);
        let running = started
            && phase
                .compare_exchange(INSTALLING, RUNNING, Ordering::AcqRel, Ordering::Acquire)
                .is_ok();
        active.fetch_sub(1, Ordering::AcqRel);
        running
    }

    /// Clear the installed state pointer.
    #[cfg(all(any(test, feature = "test-support"), not(target_arch = "arm")))]
    pub(crate) fn clear(&self) {
        let Some(state) = NonNull::new(self.state.load(Ordering::Acquire)) else {
            return;
        };
        if !self.begin_stop(state) {
            return;
        }
        let _ = self.take_threads(state);
        self.finish_stop(state);
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn begin_stop(&self, state: NonNull<T>) -> bool {
        if !self.owns(state) {
            return false;
        }
        begin_stop_phase(&self.phase)
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn begin_stop(state: NonNull<T>) -> bool {
        // SAFETY: lifecycle methods receive the exact live loader state pointer.
        let Some(phase) =
            (unsafe { firmware_runtime_from_state(state) }).map(|runtime| &runtime.phase)
        else {
            return false;
        };
        begin_stop_phase(phase)
    }

    #[cfg(not(target_arch = "arm"))]
    pub(crate) fn install_threads(
        &self,
        state: NonNull<T>,
        threads: &mut Option<crate::thread::ThreadGroup>,
    ) -> bool {
        let _borrow = self.borrow_exclusive();
        let (phase, slot) = {
            if !self.owns(state) {
                return false;
            }
            (&self.phase, &self.threads)
        };
        if !matches!(phase.load(Ordering::Acquire), INSTALLING | RUNNING) {
            return false;
        }
        // SAFETY: `borrow_exclusive` prevents any simultaneous slot access.
        let slot = unsafe { &mut *slot.get() };
        if slot.is_some() {
            false
        } else {
            *slot = threads.take();
            true
        }
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn install_threads(
        state: NonNull<T>,
        threads: &mut Option<crate::thread::ThreadGroup>,
    ) -> bool {
        // SAFETY: thread installation receives the exact live loader state pointer.
        let Some(runtime) = (unsafe { firmware_runtime_from_state(state) }) else {
            return false;
        };
        let _borrow = Self::borrow_exclusive(runtime);
        let (phase, slot) = (&runtime.phase, &runtime.threads);
        if !matches!(phase.load(Ordering::Acquire), INSTALLING | RUNNING) {
            return false;
        }
        // SAFETY: the exclusive runtime borrow prevents simultaneous slot access.
        let slot = unsafe { &mut *slot.get() };
        if slot.is_some() {
            false
        } else {
            *slot = threads.take();
            true
        }
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn take_threads(&self, state: NonNull<T>) -> Option<crate::thread::ThreadGroup> {
        let _borrow = self.borrow_exclusive();
        let slot = {
            if !self.owns(state) {
                return None;
            }
            &self.threads
        };
        // SAFETY: `borrow_exclusive` prevents any simultaneous slot access.
        unsafe { &mut *slot.get() }.take()
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn take_threads(state: NonNull<T>) -> Option<crate::thread::ThreadGroup> {
        // SAFETY: stop receives the exact loader state pointer retained by the
        // runtime tombstone for the lifetime of the firmware process.
        let runtime = unsafe { firmware_runtime_from_state(state) }?;
        let _borrow = Self::borrow_exclusive(runtime);
        let slot = &runtime.threads;
        // SAFETY: the exclusive runtime borrow prevents simultaneous slot access.
        unsafe { &mut *slot.get() }.take()
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn record_app_data_callback(&self, state: NonNull<T>) -> bool {
        self.update_callbacks(state, |callbacks| callbacks.app_data = true)
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn clear_app_data_registration(&self, state: NonNull<T>) -> bool {
        self.update_callbacks(state, |callbacks| callbacks.app_data = false)
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn record_custom_config_callbacks(&self, state: NonNull<T>) -> bool {
        self.update_callbacks(state, |callbacks| callbacks.custom_config = true)
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn clear_custom_config_registration(&self, state: NonNull<T>) -> bool {
        self.update_callbacks(state, |callbacks| callbacks.custom_config = false)
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn record_imu_callback(&self, state: NonNull<T>) -> bool {
        self.update_callbacks(state, |callbacks| callbacks.imu = true)
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    fn update_callbacks(
        &self,
        state: NonNull<T>,
        update: impl FnOnce(&mut CallbackRegistrations),
    ) -> bool {
        #[cfg(not(target_arch = "arm"))]
        let _borrow = self.borrow_exclusive();
        #[cfg(not(target_arch = "arm"))]
        let (phase, callbacks) = {
            if !self.owns(state) {
                return false;
            }
            (&self.phase, &self.callbacks)
        };
        #[cfg(target_arch = "arm")]
        let Some(runtime) = (unsafe { firmware_runtime_from_state(state) }) else {
            return false;
        };
        #[cfg(target_arch = "arm")]
        let _borrow = Self::borrow_exclusive(runtime);
        #[cfg(target_arch = "arm")]
        let (phase, callbacks) = (&runtime.phase, &runtime.callbacks);
        if !matches!(phase.load(Ordering::Acquire), INSTALLING | RUNNING) {
            return false;
        }
        // SAFETY: the exclusive runtime borrow prevents simultaneous callback access.
        update(unsafe { &mut *callbacks.get() });
        true
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn take_callbacks(&self, state: NonNull<T>) -> CallbackRegistrations {
        let _borrow = self.borrow_exclusive();
        let callbacks = {
            if !self.owns(state) {
                return CallbackRegistrations::default();
            }
            &self.callbacks
        };
        // SAFETY: `_borrow` holds the exclusive runtime borrow for `self.callbacks`.
        core::mem::take(unsafe { &mut *callbacks.get() })
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn take_callbacks(state: NonNull<T>) -> CallbackRegistrations {
        // SAFETY: stop supplies the exact live loader state pointer.
        let Some(runtime) = (unsafe { firmware_runtime_from_state(state) }) else {
            return CallbackRegistrations::default();
        };
        let _borrow = Self::borrow_exclusive(runtime);
        let callbacks = &runtime.callbacks;
        // SAFETY: the exclusive runtime borrow prevents simultaneous callback access.
        core::mem::take(unsafe { &mut *callbacks.get() })
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn finish_stop(&self, state: NonNull<T>) {
        let active = {
            if !self.owns(state) {
                return;
            }
            &self.active
        };
        while active.load(Ordering::Acquire) != 0 {
            spin_loop();
        }
        let borrow = self.borrow_exclusive();
        self.state.store(core::ptr::null_mut(), Ordering::Release);
        drop(borrow);
        self.phase.store(STOPPED, Ordering::Release);
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn finish_stop(state: NonNull<T>) {
        // SAFETY: stop receives the exact loader state pointer retained by the
        // runtime tombstone for the lifetime of the firmware process.
        let Some(runtime) = (unsafe { firmware_runtime_from_state(state) }) else {
            // The loader supplied a state pointer without the backlink written
            // during installation. There is no state we can safely wait on or
            // destroy, so stopping must remain inert.
            return;
        };
        let active = &runtime.active;
        while active.load(Ordering::Acquire) != 0 {
            unsafe {
                // SAFETY: VESC sleep is valid in the stop callback's thread context.
                crate::ffi::vesc_sleep_us(1);
            }
        }
        let borrow = Self::borrow_exclusive(runtime);
        drop(borrow);
        finish_firmware_runtime(runtime);
    }

    /// Whether startup has installed state.
    #[must_use]
    #[cfg(all(any(test, feature = "test-support"), not(target_arch = "arm")))]
    pub fn is_installed(&self) -> bool {
        !self.state.load(Ordering::Acquire).is_null()
    }

    /// Run `f` with installed package state, when present.
    #[must_use]
    #[cfg(not(target_arch = "arm"))]
    pub fn with<R>(&mut self, f: impl for<'state> FnOnce(&'state T) -> R) -> Option<R> {
        self.with_expected(ExpectedState::Any, f)
    }

    /// Run `f` with installed mutable package state, when present.
    #[must_use]
    #[cfg(not(target_arch = "arm"))]
    pub fn with_mut<R>(&mut self, f: impl for<'state> FnOnce(&'state mut T) -> R) -> Option<R> {
        self.with_expected_mut(ExpectedState::Any, f)
    }

    #[cfg(not(target_arch = "arm"))]
    pub(crate) fn with_expected<R>(
        &self,
        expected: ExpectedState<T>,
        f: impl for<'state> FnOnce(&'state T) -> R,
    ) -> Option<R> {
        let _entry = self.enter()?;
        let _borrow = self.borrow_exclusive();
        let state = self.running_state(expected)?;
        // SAFETY: the entry and exclusive borrow keep the validated state live.
        Some(f(unsafe { state.as_ref() }))
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn with_expected<R>(
        expected: ExpectedState<T>,
        f: impl for<'state> FnOnce(&'state T) -> R,
    ) -> Option<R> {
        let (state, runtime) = Self::running_firmware(expected)?;
        let _lock = acquire_firmware_state_lock(runtime)?;
        Some({
            // SAFETY: the entry and exclusive borrow keep the validated state live.
            f(unsafe { state.as_ref() })
        })
    }

    #[cfg(not(target_arch = "arm"))]
    pub(crate) fn with_expected_mut<R>(
        &self,
        expected: ExpectedState<T>,
        f: impl for<'state> FnOnce(&'state mut T) -> R,
    ) -> Option<R> {
        let _entry = self.enter()?;
        let _borrow = self.borrow_exclusive();
        let mut state = self.running_state(expected)?;
        // SAFETY: the entry and exclusive borrow keep the validated state live
        // and prevent any competing mutable access.
        Some(f(unsafe { state.as_mut() }))
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn with_expected_mut<R>(
        expected: ExpectedState<T>,
        f: impl for<'state> FnOnce(&'state mut T) -> R,
    ) -> Option<R> {
        let (mut state, runtime) = Self::running_firmware(expected)?;
        let _lock = acquire_firmware_state_lock(runtime)?;
        Some({
            // SAFETY: the entry and exclusive borrow keep the validated state
            // live and prevent any competing mutable access.
            f(unsafe { state.as_mut() })
        })
    }

    #[cfg(target_arch = "arm")]
    fn with_app_data_reply_buffer<R>(
        expected: ExpectedState<T>,
        f: impl FnOnce(&mut crate::firmware::AppDataReplyBuffer) -> R,
    ) -> Option<R> {
        let (_, runtime) = Self::running_firmware(expected)?;
        let _entry = Self::enter(runtime)?;
        let _borrow = borrow_firmware_app_data_reply_buffer(runtime);
        matches!(runtime.phase.load(Ordering::Acquire), INSTALLING | RUNNING).then(|| {
            // SAFETY: the reply-buffer borrow serializes mutable access while the
            // active entry keeps the runtime allocation live.
            f(unsafe { &mut *runtime.app_data_reply_buffer.get() })
        })
    }

    #[cfg(not(target_arch = "arm"))]
    fn enter(&self) -> Option<PackageStateEntry<'_, T>> {
        matches!(self.phase.load(Ordering::Acquire), INSTALLING | RUNNING).then_some(())?;
        self.active.fetch_add(1, Ordering::AcqRel);
        if matches!(self.phase.load(Ordering::Acquire), INSTALLING | RUNNING) {
            Some(PackageStateEntry {
                store: self,
                _state: PhantomData,
            })
        } else {
            self.active.fetch_sub(1, Ordering::AcqRel);
            None
        }
    }

    #[cfg(target_arch = "arm")]
    fn enter(runtime: &FirmwareRuntime) -> Option<PackageStateEntry<'_, T>> {
        enter_firmware(runtime).then(|| PackageStateEntry {
            runtime,
            _state: PhantomData,
        })
    }

    #[cfg(not(target_arch = "arm"))]
    fn running_state(&self, expected: ExpectedState<T>) -> Option<NonNull<T>> {
        matches!(self.phase.load(Ordering::Acquire), INSTALLING | RUNNING).then_some(())?;
        let state = NonNull::new(self.state.load(Ordering::Acquire))?;
        match expected {
            #[cfg(not(target_arch = "arm"))]
            ExpectedState::Any => Some(state),
            ExpectedState::Exact(expected) if expected == state => Some(state),
            ExpectedState::Exact(_) => None,
        }
    }

    #[cfg(test)]
    fn running_firmware(
        expected: ExpectedState<T>,
    ) -> Option<(NonNull<T>, &'static FirmwareRuntime)> {
        let state = match expected {
            ExpectedState::Exact(state) => state,
            ExpectedState::Any => return None,
        };
        // SAFETY: target `ExpectedState::Exact` originates from the loader ARG
        // or a thread argument installed by this runtime.
        let runtime = unsafe { firmware_runtime_from_state(state) }?;
        matches!(runtime.phase.load(Ordering::Acquire), INSTALLING | RUNNING)
            .then_some((state, runtime))
    }

    #[cfg(target_arch = "arm")]
    fn running_firmware(
        expected: ExpectedState<T>,
    ) -> Option<(NonNull<T>, &'static FirmwareRuntime)> {
        let ExpectedState::Exact(state) = expected;
        // SAFETY: target `ExpectedState::Exact` originates from the loader ARG
        // or a thread argument installed by this runtime.
        let runtime = unsafe { firmware_runtime_from_state(state) }?;
        matches!(runtime.phase.load(Ordering::Acquire), INSTALLING | RUNNING)
            .then_some((state, runtime))
    }
}

impl<T: Send + 'static> Default for PackageStateStore<T> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{
        ExpectedState, FirmwareRuntime, PackageStateAccess, PackageStateStore, RUNNING,
        RUNTIME_MAGIC, STOPPED, STOPPING, enter_firmware, finish_firmware_runtime,
        firmware_runtime_allocation_size, firmware_runtime_from_state,
        firmware_runtime_state_pointer,
    };
    use core::any::TypeId;
    use core::cell::UnsafeCell;
    use core::ptr::NonNull;
    use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU8, AtomicU32, AtomicUsize, Ordering};
    use std::boxed::Box;

    #[derive(Debug, PartialEq, Eq)]
    struct State {
        value: u32,
    }

    #[repr(transparent)]
    struct WrongState(u32);

    static FALLBACK: AtomicPtr<State> = AtomicPtr::new(core::ptr::null_mut());

    unsafe fn fallback() -> Option<NonNull<State>> {
        NonNull::new(FALLBACK.load(Ordering::Acquire))
    }

    #[test]
    fn firmware_runtime_owns_independent_state_and_app_data_reply_buffer_locks() {
        let runtime = FirmwareRuntime {
            magic: RUNTIME_MAGIC,
            state_type: TypeId::of::<State>(),
            state: core::ptr::null_mut(),
            state_lock: AtomicBool::new(false),
            app_data_reply_buffer_lock: AtomicBool::new(false),
            app_data_reply_buffer: UnsafeCell::new(crate::firmware::AppDataReplyBuffer::new()),
            phase: AtomicU8::new(RUNNING),
            active: AtomicUsize::new(0),
            gpio_leases: AtomicU32::new(0),
            data_recorder_claimed: AtomicBool::new(false),
            callback_flags: super::CallbackFlags::new(),
            threads: UnsafeCell::new(None),
            callbacks: UnsafeCell::new(super::CallbackRegistrations::default()),
        };

        let borrow = super::borrow_firmware_runtime(&runtime);
        assert!(runtime.state_lock.load(Ordering::Acquire));
        assert!(!runtime.app_data_reply_buffer_lock.load(Ordering::Acquire));

        let reply_buffer_borrow = super::borrow_firmware_app_data_reply_buffer(&runtime);
        assert!(runtime.state_lock.load(Ordering::Acquire));
        assert!(runtime.app_data_reply_buffer_lock.load(Ordering::Acquire));

        drop(borrow);
        assert!(!runtime.state_lock.load(Ordering::Acquire));
        assert!(runtime.app_data_reply_buffer_lock.load(Ordering::Acquire));

        drop(reply_buffer_borrow);
        assert!(!runtime.app_data_reply_buffer_lock.load(Ordering::Acquire));
    }

    #[test]
    fn callback_flags_disable_all_clears_every_active_flag_without_dropping_ownership() {
        let flags = super::CallbackFlags::new();
        for flag in [
            &flags.can_sid_registered,
            &flags.can_eid_registered,
            &flags.can_sid_active,
            &flags.can_eid_active,
            &flags.command_reply_owned,
            &flags.command_reply_active,
            &flags.encoder_owned,
            &flags.encoder_active,
            &flags.imu_lease_registered,
            &flags.imu_lease_active,
            &flags.packet_codec_registered,
            &flags.packet_codec_active,
            &flags.pwm_callback_registered,
            &flags.pwm_callback_active,
            &flags.terminal_owned,
            &flags.terminal_active,
        ] {
            flag.store(true, Ordering::Release);
        }

        flags.disable_all();

        for active in [
            &flags.can_sid_active,
            &flags.can_eid_active,
            &flags.command_reply_active,
            &flags.encoder_active,
            &flags.imu_lease_active,
            &flags.packet_codec_active,
            &flags.pwm_callback_active,
            &flags.terminal_active,
        ] {
            assert!(!active.load(Ordering::Acquire));
        }
        for owned in [
            &flags.can_sid_registered,
            &flags.can_eid_registered,
            &flags.command_reply_owned,
            &flags.encoder_owned,
            &flags.imu_lease_registered,
            &flags.packet_codec_registered,
            &flags.pwm_callback_registered,
            &flags.terminal_owned,
        ] {
            assert!(owned.load(Ordering::Acquire));
        }
    }

    #[test]
    fn firmware_runtime_rejects_a_caller_claiming_the_wrong_state_type() {
        let bytes = firmware_runtime_allocation_size::<State>().expect("runtime allocation size");
        let words = bytes.div_ceil(core::mem::size_of::<usize>());
        let mut backing = std::vec![0usize; words];
        let allocation = NonNull::new(backing.as_mut_ptr().cast()).expect("allocation");
        // SAFETY: `backing` is sized by `firmware_runtime_allocation_size::<State>()`.
        let state = unsafe { firmware_runtime_state_pointer::<State>(allocation) };
        let runtime = allocation.cast::<FirmwareRuntime>();
        // SAFETY: `runtime` points to aligned uninitialized storage inside `backing`.
        unsafe {
            runtime.as_ptr().write(FirmwareRuntime {
                magic: RUNTIME_MAGIC,
                state_type: TypeId::of::<State>(),
                state: state.as_ptr().cast(),
                state_lock: AtomicBool::new(false),
                app_data_reply_buffer_lock: AtomicBool::new(false),
                app_data_reply_buffer: UnsafeCell::new(crate::firmware::AppDataReplyBuffer::new()),
                phase: AtomicU8::new(RUNNING),
                active: AtomicUsize::new(0),
                gpio_leases: AtomicU32::new(0),
                data_recorder_claimed: AtomicBool::new(false),
                callback_flags: super::CallbackFlags::new(),
                threads: UnsafeCell::new(None),
                callbacks: UnsafeCell::new(super::CallbackRegistrations::default()),
            });
        }

        // SAFETY: `state` has a valid `FirmwareRuntime` backlink written immediately above.
        assert!(unsafe { firmware_runtime_from_state(state.cast::<WrongState>()) }.is_none());
    }

    #[test]
    fn stopped_firmware_runtime_remains_a_tombstone_for_late_callbacks() {
        let bytes = firmware_runtime_allocation_size::<State>().expect("runtime allocation size");
        let words = bytes.div_ceil(core::mem::size_of::<usize>());
        let mut backing = std::vec![0usize; words];
        let allocation = NonNull::new(backing.as_mut_ptr().cast()).expect("allocation");
        // SAFETY: `backing` is sized by `firmware_runtime_allocation_size::<State>()`.
        let state = unsafe { firmware_runtime_state_pointer::<State>(allocation) };
        let runtime = allocation.cast::<FirmwareRuntime>();
        // SAFETY: `runtime` points to aligned uninitialized storage inside `backing`.
        unsafe {
            runtime.as_ptr().write(FirmwareRuntime {
                magic: RUNTIME_MAGIC,
                state_type: TypeId::of::<State>(),
                state: state.as_ptr().cast(),
                state_lock: AtomicBool::new(false),
                app_data_reply_buffer_lock: AtomicBool::new(false),
                app_data_reply_buffer: UnsafeCell::new(crate::firmware::AppDataReplyBuffer::new()),
                phase: AtomicU8::new(STOPPING),
                active: AtomicUsize::new(0),
                gpio_leases: AtomicU32::new(0),
                data_recorder_claimed: AtomicBool::new(false),
                callback_flags: super::CallbackFlags::new(),
                threads: UnsafeCell::new(None),
                callbacks: UnsafeCell::new(super::CallbackRegistrations::default()),
            });
        }
        // SAFETY: `runtime` was initialized immediately above and stays live for this test.
        let runtime = unsafe { runtime.as_ref() };

        finish_firmware_runtime(runtime);

        assert_eq!(runtime.phase.load(Ordering::Acquire), STOPPED);
        // SAFETY: `state` has a valid `FirmwareRuntime` backlink inside `backing`.
        assert!(unsafe { firmware_runtime_from_state(state) }.is_some());
        assert!(
            PackageStateStore::<State>::running_firmware(ExpectedState::Exact(state)).is_none()
        );
    }

    #[test]
    fn callback_resolving_state_before_stop_cannot_enter_after_stop() {
        let bytes = firmware_runtime_allocation_size::<State>().expect("runtime allocation size");
        let words = bytes.div_ceil(core::mem::size_of::<usize>());
        let mut backing = std::vec![0usize; words];
        let allocation = NonNull::new(backing.as_mut_ptr().cast()).expect("allocation");
        // SAFETY: `backing` is sized by `firmware_runtime_allocation_size::<State>()`.
        let state = unsafe { firmware_runtime_state_pointer::<State>(allocation) };
        let runtime = allocation.cast::<FirmwareRuntime>();
        // SAFETY: `runtime` points to aligned uninitialized storage inside `backing`.
        unsafe {
            runtime.as_ptr().write(FirmwareRuntime {
                magic: RUNTIME_MAGIC,
                state_type: TypeId::of::<State>(),
                state: state.as_ptr().cast(),
                state_lock: AtomicBool::new(false),
                app_data_reply_buffer_lock: AtomicBool::new(false),
                app_data_reply_buffer: UnsafeCell::new(crate::firmware::AppDataReplyBuffer::new()),
                phase: AtomicU8::new(RUNNING),
                active: AtomicUsize::new(0),
                gpio_leases: AtomicU32::new(0),
                data_recorder_claimed: AtomicBool::new(false),
                callback_flags: super::CallbackFlags::new(),
                threads: UnsafeCell::new(None),
                callbacks: UnsafeCell::new(super::CallbackRegistrations::default()),
            });
        }
        // SAFETY: `runtime` was initialized immediately above and outlives the joined thread.
        let runtime = unsafe { runtime.as_ref() };
        let state_address = state.as_ptr() as usize;
        let (resolved_tx, resolved_rx) = std::sync::mpsc::channel();
        let (resume_tx, resume_rx) = std::sync::mpsc::channel();
        let callback = std::thread::spawn(move || {
            let state = NonNull::new(state_address as *mut State).expect("state");
            // SAFETY: `backing` stays live on the parent thread until `callback.join()`.
            let runtime = unsafe { firmware_runtime_from_state(state) }.expect("runtime");
            resolved_tx.send(()).expect("resolved");
            resume_rx.recv().expect("resume");
            enter_firmware(runtime)
        });

        resolved_rx.recv().expect("callback resolved state");
        runtime.phase.store(STOPPING, Ordering::Release);
        finish_firmware_runtime(runtime);
        resume_tx.send(()).expect("resume callback");

        assert!(!callback.join().expect("callback"));
        assert_eq!(runtime.active.load(Ordering::Acquire), 0);
    }

    #[test]
    fn runtime_slot_scopes_state_access() {
        let mut slot = PackageStateStore::new();
        let state = Box::leak(Box::new(State { value: 1 }));

        assert!(!slot.is_installed());
        // SAFETY: test `state` is leaked and remains live for the slot lifetime.
        assert!(unsafe { slot.install(state) });
        assert_eq!(slot.with(|state| state.value), Some(1));
        assert_eq!(slot.with_mut(|state| state.value += 10), Some(()));
        assert_eq!(slot.with(|state| state.value), Some(11));

        slot.clear();
        assert!(!slot.is_installed());
    }

    #[test]
    fn duplicate_install_does_not_replace_running_state() {
        let mut slot = PackageStateStore::new();
        let first = Box::leak(Box::new(State { value: 1 }));
        let second = Box::leak(Box::new(State { value: 2 }));

        // SAFETY: `first` is leaked and remains live until `slot.clear()`.
        assert!(unsafe { slot.install(first) });
        // SAFETY: `second` is leaked; duplicate install returns `false`.
        assert!(!unsafe { slot.install(second) });
        assert_eq!(slot.with(|state| state.value), Some(1));

        slot.clear();
    }

    #[test]
    fn contended_state_access_waits_without_dropping_mutation() {
        let slot: &'static PackageStateStore<State> = Box::leak(Box::new(PackageStateStore::new()));
        let state = Box::leak(Box::new(State { value: 1 }));
        // SAFETY: test `state` is leaked and remains live for the slot lifetime.
        assert!(unsafe { slot.install(state) });
        let (first_entered_tx, first_entered_rx) = std::sync::mpsc::channel();
        let (release_first_tx, release_first_rx) = std::sync::mpsc::channel();
        let (second_done_tx, second_done_rx) = std::sync::mpsc::channel();

        let first = std::thread::spawn(move || {
            slot.with_expected_mut(ExpectedState::Any, |state| {
                first_entered_tx.send(()).unwrap();
                release_first_rx.recv().unwrap();
                state.value += 1;
            })
        });
        first_entered_rx.recv().unwrap();

        let second = std::thread::spawn(move || {
            second_done_tx
                .send(slot.with_expected_mut(ExpectedState::Any, |state| state.value += 1))
                .unwrap();
        });

        assert!(
            second_done_rx
                .recv_timeout(std::time::Duration::from_millis(20))
                .is_err()
        );
        release_first_tx.send(()).unwrap();
        assert_eq!(first.join().unwrap(), Some(()));
        assert_eq!(second_done_rx.recv().unwrap(), Some(()));
        second.join().unwrap();
        assert_eq!(
            slot.with_expected(ExpectedState::Any, |state| state.value),
            Some(3)
        );
    }

    #[test]
    fn clear_waits_for_every_admitted_state_access() {
        let slot: &'static PackageStateStore<State> = Box::leak(Box::new(PackageStateStore::new()));
        let state = Box::leak(Box::new(State { value: 0 }));
        // SAFETY: test `state` is leaked and remains live for the slot lifetime.
        assert!(unsafe { slot.install(state) });
        let admitted = slot.enter().unwrap();
        let (clear_done_tx, clear_done_rx) = std::sync::mpsc::channel();

        let clear = std::thread::spawn(move || {
            slot.clear();
            clear_done_tx.send(()).unwrap();
        });
        assert!(
            clear_done_rx
                .recv_timeout(std::time::Duration::from_millis(20))
                .is_err()
        );

        drop(admitted);
        assert_eq!(clear_done_rx.recv().unwrap(), ());
        clear.join().unwrap();
        assert_eq!(
            slot.with_expected(ExpectedState::Any, |state| state.value),
            None
        );
    }

    #[test]
    fn callback_session_releases_state_between_phases_but_holds_lifecycle_admission() {
        let slot: &'static PackageStateStore<State> = Box::leak(Box::new(PackageStateStore::new()));
        let state = Box::leak(Box::new(State { value: 0 }));
        let state_ptr = NonNull::from(&mut *state);
        // SAFETY: test `state` is leaked and remains live for the slot lifetime.
        assert!(unsafe { slot.install(state) });
        let mut callback = PackageStateAccess::from_store(slot)
            .begin_callback()
            .unwrap();

        callback.with_state(|state| state.value += 1);
        assert_eq!(
            slot.with_expected(ExpectedState::Any, |state| state.value),
            Some(1)
        );

        assert!(slot.begin_stop(state_ptr));
        let (stop_done_tx, stop_done_rx) = std::sync::mpsc::channel();
        let state_address = state_ptr.as_ptr() as usize;
        let stop = std::thread::spawn(move || {
            let state_ptr = NonNull::new(state_address as *mut State).unwrap();
            slot.finish_stop(state_ptr);
            stop_done_tx.send(()).unwrap();
        });
        assert!(
            stop_done_rx
                .recv_timeout(std::time::Duration::from_millis(20))
                .is_err()
        );

        callback.with_state(|state| state.value += 1);
        drop(callback);

        assert_eq!(stop_done_rx.recv().unwrap(), ());
        stop.join().unwrap();
        assert_eq!(state.value, 2);
        assert_eq!(
            slot.with_expected(ExpectedState::Any, |state| state.value),
            None
        );
    }

    #[test]
    fn stop_during_install_waits_for_start_to_finish() {
        let slot: &'static PackageStateStore<State> = Box::leak(Box::new(PackageStateStore::new()));
        let state = Box::leak(Box::new(State { value: 0 }));
        let state_ptr = NonNull::from(&mut *state);
        // SAFETY: `state` is leaked and outlives the `stop` thread.
        assert!(unsafe { slot.install_owned(state, state_ptr.cast()) });
        assert!(slot.begin_stop(state_ptr));
        let (stop_done_tx, stop_done_rx) = std::sync::mpsc::channel();
        let state_address = state_ptr.as_ptr() as usize;

        let stop = std::thread::spawn(move || {
            let state_ptr = NonNull::new(state_address as *mut State).unwrap();
            slot.finish_stop(state_ptr);
            stop_done_tx.send(()).unwrap();
        });
        assert!(
            stop_done_rx
                .recv_timeout(std::time::Duration::from_millis(20))
                .is_err()
        );

        assert!(!slot.finish_start(state_ptr, true));
        assert_eq!(stop_done_rx.recv().unwrap(), ());
        stop.join().unwrap();
    }

    #[test]
    fn stop_takes_threads_before_termination_without_holding_the_state_gate() {
        let slot = PackageStateStore::new();
        let state = Box::leak(Box::new(State { value: 0 }));
        let state_ptr = NonNull::from(&mut *state);
        // SAFETY: test `state` is leaked and remains live for the slot lifetime.
        assert!(unsafe { slot.install(state) });
        let mut first_token = 0_u8;
        let mut second_token = 0_u8;
        // SAFETY: non-null synthetic thread handle token used only for test bookkeeping.
        let first = unsafe {
            crate::thread::ThreadHandle::from_firmware(core::ptr::from_mut(&mut first_token).cast())
        }
        .unwrap();
        // SAFETY: non-null synthetic thread handle token used only for test bookkeeping.
        let second = unsafe {
            crate::thread::ThreadHandle::from_firmware(
                core::ptr::from_mut(&mut second_token).cast(),
            )
        }
        .unwrap();
        let mut threads = Some(crate::thread::ThreadGroup::from_handles([first, second]));
        assert!(slot.install_threads(state_ptr, &mut threads));
        assert!(threads.is_none());

        assert!(slot.begin_stop(state_ptr));
        let _threads = slot
            .take_threads(state_ptr)
            .expect("installed thread group");

        assert!(!slot.host_lock.load(Ordering::Acquire));
        slot.finish_stop(state_ptr);
    }

    #[test]
    fn firmware_state_source_requires_installed_pointer_identity() {
        let runtime = PackageStateStore::new();
        // SAFETY: `fallback` returns null or a leaked `State` pointer in this test.
        let mut source = unsafe { PackageStateAccess::with_firmware_fallback(&runtime, fallback) };
        let runtime_state = Box::leak(Box::new(State { value: 11 }));
        let other_state = Box::leak(Box::new(State { value: 22 }));

        FALLBACK.store(other_state, Ordering::Release);
        assert_eq!(source.with(|state| state.value), None);
        // SAFETY: `runtime_state` is leaked and remains live until `runtime.clear()`.
        assert!(unsafe { runtime.install(runtime_state) });
        assert_eq!(source.with(|state| state.value), None);
        FALLBACK.store(runtime_state, Ordering::Release);
        assert_eq!(source.with_mut(|state| state.value = 33), Some(()));
        assert_eq!(source.with(|state| state.value), Some(33));
        assert_eq!(other_state.value, 22);

        runtime.clear();
        assert_eq!(source.with(|state| state.value), None);
        FALLBACK.store(core::ptr::null_mut(), Ordering::Release);
    }

    #[test]
    fn concurrent_enter_never_observes_uninitialized_install_or_clobbered_active_count() {
        let slot: &'static PackageStateStore<State> = Box::leak(Box::new(PackageStateStore::new()));
        let done: &'static AtomicBool = Box::leak(Box::new(AtomicBool::new(false)));

        let reader = std::thread::spawn(move || {
            let mut observed = 0usize;
            while !done.load(Ordering::Acquire) {
                if let Some(value) = slot.with_expected(ExpectedState::Any, |state| state.value) {
                    assert_eq!(value, 42);
                    observed += 1;
                }
            }
            observed
        });

        for _ in 0..2_000 {
            let mut state = State { value: 42 };
            let ptr = NonNull::from(&mut state);
            // SAFETY: `state` stays live on the stack until `slot.clear()` drains readers.
            assert!(unsafe { slot.install_owned(&mut state, ptr.cast()) });
            assert!(slot.finish_start(ptr, true));
            slot.clear();
        }

        done.store(true, Ordering::Release);
        let _ = reader.join().expect("reader thread");
        assert_eq!(slot.active.load(Ordering::Acquire), 0);
    }

    #[test]
    fn stop_clears_only_callbacks_registered_by_the_package() {
        let runtime = PackageStateStore::new();
        let state = Box::leak(Box::new(State { value: 0 }));
        let state_ptr = NonNull::from(&mut *state);
        // SAFETY: `state` is leaked and remains live until `runtime.clear()`.
        assert!(unsafe { runtime.install(state) });
        assert!(runtime.record_app_data_callback(state_ptr));
        assert!(runtime.record_imu_callback(state_ptr));

        let bindings = crate::test_support::FakeAppDataBindings::new();
        runtime
            .take_callbacks(state_ptr)
            .clear_registered(&bindings);
        assert_eq!(bindings.handler_calls.get(), 1);
        assert_eq!(bindings.custom_config_clear_calls.get(), 0);
        assert_eq!(bindings.imu_read_callback_calls.get(), 1);

        super::CallbackRegistrations::default().clear_registered(&bindings);
        assert_eq!(bindings.handler_calls.get(), 1);
        assert_eq!(bindings.custom_config_clear_calls.get(), 0);
        assert_eq!(bindings.imu_read_callback_calls.get(), 1);
        runtime.clear();
    }

    #[test]
    fn stale_state_cannot_stop_or_update_the_current_installation() {
        let runtime = PackageStateStore::new();
        let installed = Box::leak(Box::new(State { value: 0 }));
        let foreign = Box::leak(Box::new(State { value: 0 }));
        let installed_id = NonNull::from(&mut *installed);
        let foreign_id = NonNull::from(&mut *foreign);
        // SAFETY: `installed` is leaked and remains live until `runtime.clear()`.
        assert!(unsafe { runtime.install(installed) });

        assert!(!runtime.begin_stop(foreign_id));
        assert!(!runtime.record_app_data_callback(foreign_id));
        runtime.take_callbacks(foreign_id);
        assert!(runtime.record_app_data_callback(installed_id));

        runtime.clear();
    }
}
