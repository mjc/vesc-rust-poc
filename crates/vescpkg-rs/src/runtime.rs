//! Package state shared by startup and firmware callbacks.

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
use core::any::TypeId;
use core::cell::UnsafeCell;
use core::marker::PhantomData;
use core::ptr::NonNull;
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
use core::sync::atomic::AtomicU32;
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU8, AtomicUsize, Ordering};

/// Maximum number of package runtime generations retained as `STOPPED`
/// tombstones in one host loader slot fixture within a single `LispBM` session.
///
/// Each `unload-native-lib` / `load-native-lib` cycle in the same loader slot
/// drops and frees `T`, the 511-byte `AppDataReplyBuffer`, `ThreadGroup`
/// handles, and both `RuntimeMutex` OS handles (`state_lock` and
/// `app_data_reply_buffer_lock`), leaving only a minimal `STOPPED`
/// `FirmwareRuntimeHeader` tombstone so late callbacks fail closed before
/// touching any payload or mutex.
///
/// # VESC / provider synchronization boundaries
///
/// - **Host (`test` / `test-support`)**: `vescpkg-rs` tracks per-slot reload
///   generations and active headers strictly in trusted host-owned slot
///   metadata (never dereferencing untrusted `LibInfo.arg` pointers) and fails
///   closed with [`crate::PackageStartError::ReloadTombstoneLimitReached`] once
///   a slot reaches this bound, even if a prior C package set `LibInfo.arg =
///   NULL` or left a foreign pointer.
/// - **ARM firmware**: ARM native packages cannot hold writable `.bss`/`.data`
///   statics, and `VESC_IF` (`vesc_c_if.h`) provides no loader-slot provenance,
///   session-scoped slot storage, `LibInfo.arg` clearing, extension
///   unregistration, or callback-exit barrier. Therefore ARM `init` never
///   dereferences stale `LibInfo.arg` (using `stop_fun == NULL` as the sole
///   slot-ownership check) and reclaims the full payload + OS mutexes on every
///   stop while retaining the minimal `FirmwareRuntimeHeader` tombstone;
///   enforcing a per-slot generation budget across reloads or reclaiming the
///   tombstone header itself on ARM requires VESC loader support.
pub const MAX_RETAINED_TOMBSTONE_GENERATIONS: usize = 32;

#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum LifecyclePhase {
    Empty = 0,
    Installing = 1,
    Running = 2,
    Stopping = 3,
    Stopped = 4,
    Claiming = 5,
}

impl LifecyclePhase {
    const fn from_raw(raw: u8) -> Self {
        match raw {
            0 => Self::Empty,
            1 => Self::Installing,
            2 => Self::Running,
            3 => Self::Stopping,
            5 => Self::Claiming,
            _ => Self::Stopped,
        }
    }

    const fn as_raw(self) -> u8 {
        self as u8
    }
}
#[cfg(target_arch = "arm")]
const APP_DATA_CALLBACK: u8 = 1;
#[cfg(target_arch = "arm")]
const CUSTOM_CONFIG_CALLBACKS: u8 = 1 << 1;
#[cfg(target_arch = "arm")]
const IMU_CALLBACK: u8 = 1 << 2;

#[inline]
fn yield_wait() {
    #[cfg(target_arch = "arm")]
    // SAFETY: every runtime state-lock and drain caller runs in ChibiOS thread
    // context (`init`/`stop`, spawned `FirmwareThread`s, `AppDataHandler`,
    // `StatefulCustomConfigCallback`, `ImuReadHandler`, `StatefulLbmExtension`).
    // ISR callbacks (such as `PwmCallbackHandler`) are stateless and only read
    // lock-free atomics in `CallbackFlags`.
    unsafe {
        crate::ffi::sleep_us(1);
    }
    #[cfg(not(target_arch = "arm"))]
    core::hint::spin_loop();
}

/// Shared package lifecycle admission and drain state machine.
///
/// Both ARM [`FirmwareRuntimeHeader`] and host [`RuntimeSlot`] delegate all
/// phase and active-guard transitions to this single state machine so host
/// unit tests exercise the exact same lifecycle rules that run on firmware.
struct RuntimeLifecycle {
    phase: AtomicU8,
    active: AtomicUsize,
}

struct LifecycleEntry<'a> {
    lifecycle: &'a RuntimeLifecycle,
}

impl Drop for LifecycleEntry<'_> {
    fn drop(&mut self) {
        self.lifecycle.leave();
    }
}

#[cfg(target_arch = "arm")]
struct FirmwareLifecycleEntry {
    header: &'static FirmwareRuntimeHeader,
}

#[cfg(target_arch = "arm")]
impl Drop for FirmwareLifecycleEntry {
    fn drop(&mut self) {
        self.header.lifecycle.leave();
    }
}

impl RuntimeLifecycle {
    #[cfg(not(target_arch = "arm"))]
    const fn new_empty() -> Self {
        Self {
            phase: AtomicU8::new(LifecyclePhase::Empty.as_raw()),
            active: AtomicUsize::new(0),
        }
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    const fn new_installing() -> Self {
        Self {
            phase: AtomicU8::new(LifecyclePhase::Installing.as_raw()),
            active: AtomicUsize::new(1),
        }
    }

    fn load_phase(&self) -> LifecyclePhase {
        LifecyclePhase::from_raw(self.phase.load(Ordering::Acquire))
    }

    fn is_admitting(&self) -> bool {
        match self.load_phase() {
            LifecyclePhase::Installing | LifecyclePhase::Running => true,
            LifecyclePhase::Empty
            | LifecyclePhase::Stopping
            | LifecyclePhase::Stopped
            | LifecyclePhase::Claiming => false,
        }
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    fn try_claim_for_install(&self) -> bool {
        let phase = self.load_phase();
        match phase {
            LifecyclePhase::Empty | LifecyclePhase::Stopped => self
                .phase
                .compare_exchange(
                    phase.as_raw(),
                    LifecyclePhase::Claiming.as_raw(),
                    Ordering::AcqRel,
                    Ordering::Acquire,
                )
                .is_ok(),
            LifecyclePhase::Installing
            | LifecyclePhase::Running
            | LifecyclePhase::Stopping
            | LifecyclePhase::Claiming => false,
        }
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    fn publish_installing(&self) {
        // `CLAIMING` blocks concurrent installers, `enter()`, and `begin_stop()`
        // while we initialize `state` and increment `active` before publishing
        // `INSTALLING`. Using `fetch_add` instead of `store(1)` avoids clobbering
        // a concurrent `enter()` that passed its initial phase check on a prior
        // lifecycle and is about to observe `CLAIMING` and decrement `active`.
        self.active.fetch_add(1, Ordering::AcqRel);
        self.phase
            .store(LifecyclePhase::Installing.as_raw(), Ordering::Release);
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    fn finish_start(&self, started: bool) -> bool {
        let running = started
            && self
                .phase
                .compare_exchange(
                    LifecyclePhase::Installing.as_raw(),
                    LifecyclePhase::Running.as_raw(),
                    Ordering::AcqRel,
                    Ordering::Acquire,
                )
                .is_ok();
        self.active.fetch_sub(1, Ordering::AcqRel);
        running
    }

    fn try_enter_raw(&self) -> bool {
        if !self.is_admitting() {
            return false;
        }
        self.active.fetch_add(1, Ordering::AcqRel);
        if self.is_admitting() {
            true
        } else {
            self.active.fetch_sub(1, Ordering::AcqRel);
            false
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn leave(&self) {
        self.active.fetch_sub(1, Ordering::AcqRel);
    }

    fn enter(&self) -> Option<LifecycleEntry<'_>> {
        self.try_enter_raw()
            .then(|| LifecycleEntry { lifecycle: self })
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    fn begin_stop(&self) -> bool {
        loop {
            let current = self.load_phase();
            match current {
                LifecyclePhase::Installing | LifecyclePhase::Running => {}
                LifecyclePhase::Empty
                | LifecyclePhase::Stopping
                | LifecyclePhase::Stopped
                | LifecyclePhase::Claiming => return false,
            }
            if self
                .phase
                .compare_exchange(
                    current.as_raw(),
                    LifecyclePhase::Stopping.as_raw(),
                    Ordering::AcqRel,
                    Ordering::Acquire,
                )
                .is_ok()
            {
                return true;
            }
        }
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    fn drain_active(&self) {
        while self.active.load(Ordering::Acquire) != 0 {
            yield_wait();
        }
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    fn mark_stopped(&self) {
        self.phase
            .store(LifecyclePhase::Stopped.as_raw(), Ordering::Release);
    }
}

/// Exclusive lock serializing runtime state and app-data reply buffer access.
///
/// # Firmware context contract
///
/// All callers of `state_lock` and `app_data_reply_buffer_lock` execute in
/// `ChibiOS` thread context (`init`/`stop` on the `LispBM` loader thread, spawned
/// `FirmwareThread`s, `AppDataHandler` and `StatefulCustomConfigCallback` on
/// VESC comm threads, `ImuReadHandler` on VESC's `imu_read` thread, and
/// `StatefulLbmExtension` on the `LispBM` evaluator thread) and release locks in
/// strict closure-scoped LIFO order. ISR-context callbacks such as
/// `PwmCallbackHandler` are stateless and only read lock-free atomics in
/// [`CallbackFlags`].
///
/// On ARM firmware this acquires a priority-inheriting `ChibiOS` mutex via
/// `VESC_IF->mutex_create` / `mutex_lock` / `mutex_unlock` (preventing priority
/// inversion between the IMU, main, aux, and comm threads) and falls back to an
/// atomic spin-sleep (`vesc_sleep_us(1)`) if `mutex_create` is absent or OOM.
/// On host builds it uses an atomic spinlock so cross-thread host tests get
/// real mutual exclusion without perturbing `FirmwareTest`'s user-mutex counters.
struct RuntimeMutex {
    #[cfg(any(test, target_arch = "arm"))]
    os_mutex: Option<NonNull<core::ffi::c_void>>,
    #[cfg(test)]
    os_mutex_free: Option<unsafe fn(*mut core::ffi::c_void)>,
    fallback_lock: AtomicBool,
}

// SAFETY: `RuntimeMutex` serializes access via either a ChibiOS `mutex_t*`
// (designed for cross-thread priority-inheriting locking) or `fallback_lock`.
unsafe impl Send for RuntimeMutex {}

// SAFETY: concurrent threads may safely lock and unlock `&RuntimeMutex`;
// `Drop` runs only after exclusive ownership is reclaimed.
unsafe impl Sync for RuntimeMutex {}

struct RuntimeMutexGuard<'a> {
    mutex: &'a RuntimeMutex,
}

impl Drop for RuntimeMutexGuard<'_> {
    fn drop(&mut self) {
        #[cfg(target_arch = "arm")]
        // SAFETY: this guard locked `self.mutex` and releases it in LIFO order.
        unsafe {
            self.mutex.unlock_raw();
        }
        #[cfg(not(target_arch = "arm"))]
        self.mutex.fallback_lock.store(false, Ordering::Release);
    }
}

#[cfg(target_arch = "arm")]
struct HeaderStateLockGuard<'a> {
    header: &'a FirmwareRuntimeHeader,
}

#[cfg(target_arch = "arm")]
impl Drop for HeaderStateLockGuard<'_> {
    #[inline(never)]
    fn drop(&mut self) {
        // SAFETY: `HeaderStateLockGuard` is only constructed while holding a live
        // `FirmwareLifecycleEntry` on `self.header`, so `payload` remains live
        // and its offset-0 `RuntimePayloadMeta` holds the locked `state_lock`.
        if let Some(meta) = unsafe { self.header.payload_meta() } {
            // SAFETY: this guard locked `meta.state_lock` and releases it in LIFO order.
            unsafe { meta.state_lock.unlock_raw() };
        }
    }
}

#[cfg(target_arch = "arm")]
struct HeaderEntryStateLockGuard<'a> {
    header: &'a FirmwareRuntimeHeader,
}

#[cfg(target_arch = "arm")]
impl Drop for HeaderEntryStateLockGuard<'_> {
    #[inline(never)]
    fn drop(&mut self) {
        // SAFETY: `HeaderEntryStateLockGuard` holds both a live lifecycle entry
        // on `self.header` and `meta.state_lock`, so `payload` remains live
        // until `leave()` runs below.
        if let Some(meta) = unsafe { self.header.payload_meta() } {
            // SAFETY: this guard locked `meta.state_lock` and releases it before leaving.
            unsafe { meta.state_lock.unlock_raw() };
        }
        self.header.lifecycle.leave();
    }
}

#[cfg(any(test, target_arch = "arm"))]
impl Drop for RuntimeMutex {
    fn drop(&mut self) {
        if let Some(handle) = self.os_mutex {
            #[cfg(target_arch = "arm")]
            // SAFETY: `handle` was allocated by `mutex_create`, no guard
            // can outlive `self`, and it is freed exactly once here.
            unsafe {
                crate::ffi::free(handle.as_ptr());
            }
            #[cfg(all(test, not(target_arch = "arm")))]
            if let Some(free) = self.os_mutex_free {
                // SAFETY: `handle` was allocated by the test mutex hook paired
                // with `free`, no guard can outlive `self`, and it is freed once.
                unsafe { free(handle.as_ptr()) };
            }
        }
    }
}

impl RuntimeMutex {
    #[cfg(not(target_arch = "arm"))]
    const fn new_const() -> Self {
        Self {
            #[cfg(test)]
            os_mutex: None,
            #[cfg(test)]
            os_mutex_free: None,
            fallback_lock: AtomicBool::new(false),
        }
    }

    #[cfg(any(test, target_arch = "arm"))]
    fn new() -> Self {
        #[cfg(target_arch = "arm")]
        // SAFETY: `mutex_create` takes no pointers and returns `None` or null when
        // unavailable or OOM, in which case `fallback_lock` is used instead.
        let os_mutex = unsafe { crate::ffi::mutex_create() }.and_then(NonNull::new);
        #[cfg(all(test, not(target_arch = "arm")))]
        let (os_mutex, os_mutex_free) = test_mutex_hooks::create();
        Self {
            #[cfg(any(test, target_arch = "arm"))]
            os_mutex,
            #[cfg(all(test, target_arch = "arm"))]
            os_mutex_free: None,
            #[cfg(all(test, not(target_arch = "arm")))]
            os_mutex_free,
            fallback_lock: AtomicBool::new(false),
        }
    }

    #[cfg(target_arch = "arm")]
    #[inline(never)]
    fn lock_raw(&self) {
        if let Some(handle) = self.os_mutex {
            // SAFETY: `handle` is a live ChibiOS mutex owned by `self` and
            // every caller executes in ChibiOS thread context.
            unsafe { crate::ffi::mutex_lock(handle.as_ptr()) };
            return;
        }
        while self
            .fallback_lock
            .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            yield_wait();
        }
    }

    #[cfg(target_arch = "arm")]
    #[inline(never)]
    unsafe fn unlock_raw(&self) {
        if let Some(handle) = self.os_mutex {
            // SAFETY: `handle` was created by `mutex_create` and locked
            // by the caller; `os_mutex` is immutable for the lifetime of
            // `RuntimeMutex`, and unlocks occur in LIFO order.
            unsafe { crate::ffi::mutex_unlock(handle.as_ptr()) };
            return;
        }
        self.fallback_lock.store(false, Ordering::Release);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn lock(&self) -> RuntimeMutexGuard<'_> {
        #[cfg(target_arch = "arm")]
        {
            self.lock_raw();
            RuntimeMutexGuard { mutex: self }
        }
        #[cfg(not(target_arch = "arm"))]
        {
            while self
                .fallback_lock
                .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
                .is_err()
            {
                yield_wait();
            }
            RuntimeMutexGuard { mutex: self }
        }
    }
}

#[derive(Clone, Copy, Default)]
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) struct CallbackRegistrations {
    app_data: bool,
    custom_config: bool,
    imu: bool,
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

/// Shared mutex-protected runtime metadata (threads and callback registrations)
/// embedded in both host [`RuntimeSlot`] and ARM [`FirmwareRuntimePayload`].
struct RuntimePayloadMeta {
    state_lock: RuntimeMutex,
    threads: UnsafeCell<Option<crate::thread::ThreadGroup>>,
    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    callbacks: UnsafeCell<CallbackRegistrations>,
}

// SAFETY: `threads` and `callbacks` are only accessed while `state_lock` is held.
unsafe impl Sync for RuntimePayloadMeta {}

impl RuntimePayloadMeta {
    #[cfg(not(target_arch = "arm"))]
    const fn new_const() -> Self {
        Self {
            state_lock: RuntimeMutex::new_const(),
            threads: UnsafeCell::new(None),
            #[cfg(any(test, feature = "test-support"))]
            callbacks: UnsafeCell::new(CallbackRegistrations::new()),
        }
    }

    #[cfg(any(test, target_arch = "arm"))]
    fn new() -> Self {
        Self {
            state_lock: RuntimeMutex::new(),
            threads: UnsafeCell::new(None),
            callbacks: UnsafeCell::new(CallbackRegistrations::new()),
        }
    }

    fn lock(&self) -> RuntimeMutexGuard<'_> {
        self.state_lock.lock()
    }

    fn install_threads(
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
    fn take_threads(&self) -> Option<crate::thread::ThreadGroup> {
        let _borrow = self.lock();
        // SAFETY: `self.state_lock` prevents any simultaneous access to `self.threads`.
        unsafe { &mut *self.threads.get() }.take()
    }

    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    fn update_callbacks(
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
    fn take_callbacks(&self) -> CallbackRegistrations {
        let _borrow = self.lock();
        // SAFETY: `self.state_lock` prevents any simultaneous access to `self.callbacks`.
        core::mem::take(unsafe { &mut *self.callbacks.get() })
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

/// Host runtime slot backed by the shared [`RuntimeLifecycle`] and
/// [`RuntimePayloadMeta`] state-machine core.
#[cfg(not(target_arch = "arm"))]
struct RuntimeSlot<T> {
    lifecycle: RuntimeLifecycle,
    state: AtomicPtr<T>,
    meta: RuntimePayloadMeta,
}

#[cfg(not(target_arch = "arm"))]
impl<T> RuntimeSlot<T> {
    const fn new() -> Self {
        Self {
            lifecycle: RuntimeLifecycle::new_empty(),
            state: AtomicPtr::new(core::ptr::null_mut()),
            meta: RuntimePayloadMeta::new_const(),
        }
    }

    fn owns(&self, state: NonNull<T>) -> bool {
        NonNull::new(self.state.load(Ordering::Acquire)) == Some(state)
    }
}

/// Package-state identity shared by firmware startup and callbacks.
///
/// On firmware this is a zero-sized marker: the tiny admission header and the
/// separately freed heap payload live in firmware heap RAM, never in the
/// flash-backed package image. Callers use [`Self::with`] or [`Self::with_mut`]
/// so temporary state borrows remain scoped to a callback.
pub struct PackageStateStore<T> {
    #[cfg(not(target_arch = "arm"))]
    slot: RuntimeSlot<T>,
    _state: PhantomData<UnsafeCell<T>>,
}

#[cfg(target_arch = "arm")]
const _: () = {
    assert!(core::mem::size_of::<PackageStateStore<()>>() == 0);
};

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
const RUNTIME_MAGIC: u32 = 0x5652_5354;

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
#[cfg_attr(
    not(target_arch = "arm"),
    allow(
        dead_code,
        reason = "host builds retain ARM callback-flag fields in FirmwareRuntimeHeader for layout parity"
    )
)]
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

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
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

    #[cfg(any(test, target_arch = "arm"))]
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

/// Tiny fixed-size admission and lifecycle header stored in `LibInfo.arg`.
///
/// # Why tombstones are retained until session restart
///
/// VESC cannot unregister `LispBM` extensions or provide a loader-side barrier
/// proving every late callback has left erased package code and stopped reading
/// `ARG`. Therefore, this small header stays allocated as a `STOPPED` tombstone
/// after `stop()` so late callbacks fail closed on `header.lifecycle` before
/// touching any payload or mutex.
///
/// All large runtime state (`T`, 511-byte `AppDataReplyBuffer`, `ThreadGroup`,
/// and `ChibiOS` mutex handles) lives in [`FirmwareRuntimePayload<T>`], which is
/// dropped and freed back to the VESC heap once active guards drain.
///
/// # VESC / provider synchronization boundary
///
/// Because ARM native packages cannot hold writable `.bss`/`.data` statics and
/// `VESC_IF` (`vesc_c_if.h`) exposes no loader-slot provenance or session-scoped
/// storage, ARM `init` never dereferences stale `LibInfo.arg` (using
/// `stop_fun == NULL` as the sole slot-ownership check). Full tombstone
/// reclamation, per-slot generation bounds on device, and `LibInfo.arg`
/// sanitization across foreign C libraries require VESC loader support
/// (extension unregistration, callback-drain barrier, and clearing `LibInfo.arg`).
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
#[cfg_attr(
    not(target_arch = "arm"),
    allow(
        dead_code,
        reason = "host builds retain the exact ARM tombstone header layout for size and lifecycle parity"
    )
)]
#[repr(C)]
pub(crate) struct FirmwareRuntimeHeader {
    magic: u32,
    state_type: TypeId,
    lifecycle: RuntimeLifecycle,
    payload: AtomicPtr<core::ffi::c_void>,
    gpio_leases: AtomicU32,
    #[cfg_attr(
        not(all(not(test), target_arch = "arm", feature = "alloc")),
        allow(
            dead_code,
            reason = "ws2812 leases are only read on ARM builds with the alloc feature"
        )
    )]
    ws2812_leases: AtomicU8,
    data_recorder_claimed: AtomicBool,
    callback_flags: CallbackFlags,
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
// SAFETY: every field in `FirmwareRuntimeHeader` is immutable (`magic`,
// `state_type`) or synchronized atomically (`lifecycle`, `payload`, leases,
// `callback_flags`).
unsafe impl Sync for FirmwareRuntimeHeader {}

#[cfg(target_arch = "arm")]
const _: () = {
    assert!(core::mem::size_of::<FirmwareRuntimeHeader>() <= 64);
    assert!(core::mem::align_of::<FirmwareRuntimeHeader>() >= 4);
};

/// Heap-allocated runtime payload owned by [`FirmwareRuntimeHeader`] while active
/// and dropped + freed on package `stop()` once active guards drain.
///
/// `#[repr(C)]` pins `meta` at offset 0 so untyped startup helpers (such as
/// `CallbackRecorder`) can safely borrow `&RuntimePayloadMeta` while holding a
/// live lifecycle entry without knowing `T`.
#[cfg(any(test, target_arch = "arm"))]
#[repr(C)]
pub(crate) struct FirmwareRuntimePayload<T> {
    meta: RuntimePayloadMeta,
    app_data_reply_buffer_lock: RuntimeMutex,
    app_data_reply_buffer: UnsafeCell<crate::firmware::AppDataReplyBuffer>,
    state: UnsafeCell<T>,
}

#[cfg(any(test, target_arch = "arm"))]
// SAFETY: `meta` and `state` are serialized by `meta.state_lock`, and
// `app_data_reply_buffer` is serialized by `app_data_reply_buffer_lock`.
unsafe impl<T: Send> Sync for FirmwareRuntimePayload<T> {}

#[cfg(target_arch = "arm")]
impl<T> FirmwareRuntimePayload<T> {
    /// Return exclusive mutable access to `T` after stop has drained every guard.
    ///
    /// # Safety
    ///
    /// The caller must hold exclusive ownership of this payload (after
    /// `finish_stop_and_take_payload` drained active guards to zero).
    pub(crate) unsafe fn state_mut(&mut self) -> &mut T {
        self.state.get_mut()
    }
}

#[cfg(any(test, target_arch = "arm"))]
const fn aligned_block_alignment<U>() -> usize {
    let pointer = core::mem::align_of::<*mut core::ffi::c_void>();
    let value = core::mem::align_of::<U>();
    if value > pointer { value } else { pointer }
}

#[cfg(any(test, target_arch = "arm"))]
pub(crate) fn aligned_block_size<U>() -> Option<usize> {
    let value_size = core::mem::size_of::<U>().max(1);
    core::mem::size_of::<*mut core::ffi::c_void>()
        .checked_add(aligned_block_alignment::<U>().saturating_sub(1))?
        .checked_add(value_size)
}

#[cfg(any(test, target_arch = "arm"))]
/// Align `raw` for `U` and store the original `raw` pointer immediately before
/// the aligned address so it can be reclaimed on free.
///
/// # Safety
///
/// `raw` must point to at least `aligned_block_size::<U>()` writable bytes.
unsafe fn aligned_block_ptr<U>(raw: NonNull<core::ffi::c_void>) -> NonNull<U> {
    let after_backlink = raw
        .as_ptr()
        .cast::<u8>()
        .wrapping_add(core::mem::size_of::<*mut core::ffi::c_void>());
    let align = aligned_block_alignment::<U>();
    let mask = align.saturating_sub(1);
    let aligned = after_backlink
        .map_addr(|addr| addr.saturating_add(mask) & !mask)
        .cast::<U>();
    let backlink = aligned.cast::<*mut core::ffi::c_void>().wrapping_sub(1);
    // SAFETY: `aligned_block_size::<U>()` reserves `size_of::<*mut c_void>()`
    // bytes before the aligned `U` slot, and `align >= align_of::<*mut c_void>()`.
    unsafe { backlink.write(raw.as_ptr()) };
    // SAFETY: offsetting within the non-null allocation cannot produce null.
    unsafe { NonNull::new_unchecked(aligned) }
}

#[cfg(any(test, target_arch = "arm"))]
/// Recover the original allocator pointer stored before `aligned`.
///
/// # Safety
///
/// `aligned` must have been produced by [`aligned_block_ptr`].
unsafe fn aligned_block_raw<U>(aligned: NonNull<U>) -> *mut core::ffi::c_void {
    let backlink = aligned
        .as_ptr()
        .cast::<*mut core::ffi::c_void>()
        .wrapping_sub(1);
    // SAFETY: `aligned_block_ptr` initialized `backlink` within the same block.
    unsafe { backlink.read() }
}

#[cfg(all(test, not(target_arch = "arm")))]
mod test_mutex_hooks {
    use core::cell::Cell;
    use core::ffi::c_void;
    use core::ptr::NonNull;

    type CreateFn = unsafe fn() -> *mut c_void;
    type FreeFn = unsafe fn(*mut c_void);

    std::thread_local! {
        static HOOKS: Cell<Option<(CreateFn, FreeFn)>> = const { Cell::new(None) };
    }

    pub(super) struct Guard(Option<(CreateFn, FreeFn)>);

    impl Drop for Guard {
        fn drop(&mut self) {
            HOOKS.with(|cell| cell.set(self.0));
        }
    }

    pub(super) unsafe fn install(create_fn: CreateFn, free_fn: FreeFn) -> Guard {
        let prev = HOOKS.with(|cell| cell.replace(Some((create_fn, free_fn))));
        Guard(prev)
    }

    pub(super) fn create() -> (Option<NonNull<c_void>>, Option<FreeFn>) {
        HOOKS.with(|cell| match cell.get() {
            Some((create_fn, free_fn)) => {
                // SAFETY: caller installed a paired `create_fn`/`free_fn` via `install`.
                let ptr = NonNull::new(unsafe { create_fn() });
                (ptr, ptr.map(|_| free_fn))
            }
            None => (None, None),
        })
    }
}

#[cfg(any(test, target_arch = "arm"))]
/// Allocate and initialize the split `FirmwareRuntimeHeader` + `FirmwareRuntimePayload<T>`.
///
/// Initializes `T` and `AppDataReplyBuffer` directly in heap memory so large
/// package state is never staged on the loader's stack. If header allocation
/// fails after payload initialization, the payload is dropped and freed cleanly.
///
/// # Safety
///
/// `malloc` and `free` must be a matching allocator pair returning writable
/// unaligned blocks of at least the requested byte count (or null on failure).
pub(crate) unsafe fn allocate_and_install_firmware_runtime_with<T: 'static>(
    malloc: unsafe fn(usize) -> *mut core::ffi::c_void,
    free: unsafe fn(*mut core::ffi::c_void),
    initialize: impl FnOnce(&mut core::mem::MaybeUninit<T>),
) -> Option<NonNull<FirmwareRuntimeHeader>> {
    let payload_bytes = aligned_block_size::<FirmwareRuntimePayload<T>>()?;
    // SAFETY: caller supplies a valid allocator pair.
    let raw_payload = NonNull::new(unsafe { malloc(payload_bytes) })?;
    // SAFETY: `raw_payload` has at least `payload_bytes` writable bytes.
    let payload_ptr = unsafe { aligned_block_ptr::<FirmwareRuntimePayload<T>>(raw_payload) };
    let payload = payload_ptr.as_ptr();
    // SAFETY: `payload` points to aligned uninitialized storage for
    // `FirmwareRuntimePayload<T>`; every field is initialized before exposure.
    unsafe {
        (&raw mut (*payload).meta).write(RuntimePayloadMeta::new());
        (&raw mut (*payload).app_data_reply_buffer_lock).write(RuntimeMutex::new());
        crate::firmware::AppDataReplyBuffer::init_in_place(
            (&raw mut (*payload).app_data_reply_buffer).cast(),
        );
    }
    // SAFETY: `UnsafeCell<T>` has the exact same layout as `MaybeUninit<T>`
    // and is exclusively owned here.
    let state_uninit =
        unsafe { &mut *(&raw mut (*payload).state).cast::<core::mem::MaybeUninit<T>>() };
    initialize(state_uninit);

    let Some(header_bytes) = aligned_block_size::<FirmwareRuntimeHeader>() else {
        // SAFETY: `payload_ptr` was completely initialized immediately above.
        unsafe { drop_and_free_firmware_payload_with(payload_ptr, free) };
        return None;
    };
    // SAFETY: caller supplies a valid allocator pair.
    let Some(raw_header) = NonNull::new(unsafe { malloc(header_bytes) }) else {
        // SAFETY: `payload_ptr` was completely initialized and not yet published.
        unsafe { drop_and_free_firmware_payload_with(payload_ptr, free) };
        return None;
    };
    // SAFETY: `raw_header` has at least `header_bytes` writable bytes.
    let header_ptr = unsafe { aligned_block_ptr::<FirmwareRuntimeHeader>(raw_header) };
    // SAFETY: `header_ptr` points to aligned uninitialized `FirmwareRuntimeHeader` storage.
    unsafe {
        header_ptr.as_ptr().write(FirmwareRuntimeHeader {
            magic: RUNTIME_MAGIC,
            state_type: TypeId::of::<T>(),
            lifecycle: RuntimeLifecycle::new_installing(),
            payload: AtomicPtr::new(payload.cast()),
            gpio_leases: AtomicU32::new(0),
            ws2812_leases: AtomicU8::new(0),
            data_recorder_claimed: AtomicBool::new(false),
            callback_flags: CallbackFlags::new(),
        });
    }
    Some(header_ptr)
}

#[cfg(all(test, not(target_arch = "arm")))]
/// Allocate and initialize the split runtime with explicit mutex hooks.
///
/// # Safety
///
/// `malloc`, `free`, and `mutex_create` must be a matching allocator/mutex
/// pair where handles returned by `mutex_create` can be released by `free`.
unsafe fn allocate_and_install_firmware_runtime_with_hooks<T: 'static>(
    malloc: unsafe fn(usize) -> *mut core::ffi::c_void,
    free: unsafe fn(*mut core::ffi::c_void),
    mutex_create: unsafe fn() -> *mut core::ffi::c_void,
    initialize: impl FnOnce(&mut core::mem::MaybeUninit<T>),
) -> Option<NonNull<FirmwareRuntimeHeader>> {
    // SAFETY: caller upholds the allocator and mutex-create/free contracts.
    let _guard = unsafe { test_mutex_hooks::install(mutex_create, free) };
    // SAFETY: caller upholds the allocator contract.
    unsafe { allocate_and_install_firmware_runtime_with(malloc, free, initialize) }
}

#[cfg(target_arch = "arm")]
/// Allocate and install a split firmware runtime using `VESC_IF->malloc`/`free`.
pub(crate) fn allocate_and_install_firmware_runtime<T: 'static>(
    initialize: impl FnOnce(&mut core::mem::MaybeUninit<T>),
) -> Option<NonNull<T>> {
    // SAFETY: `malloc` and `free` are the matching firmware allocator
    // pair while `VESC_IF` is live during package startup.
    unsafe {
        allocate_and_install_firmware_runtime_with::<T>(
            crate::ffi::malloc,
            crate::ffi::free,
            initialize,
        )
    }
    .map(NonNull::cast)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
struct HostSlotRecord {
    generations: usize,
    active_header: Option<NonNull<FirmwareRuntimeHeader>>,
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
struct HostHeaderRecord {
    header: NonNull<FirmwareRuntimeHeader>,
    slot_addr: usize,
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
struct HostSlotRegistry {
    slots: crate::rust_alloc::collections::BTreeMap<usize, HostSlotRecord>,
    headers: crate::rust_alloc::collections::BTreeMap<usize, HostHeaderRecord>,
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
impl HostSlotRegistry {
    const fn new() -> Self {
        Self {
            slots: crate::rust_alloc::collections::BTreeMap::new(),
            headers: crate::rust_alloc::collections::BTreeMap::new(),
        }
    }
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
struct HostSlotRegistryCell {
    lock: RuntimeMutex,
    registry: UnsafeCell<HostSlotRegistry>,
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
// SAFETY: every access to `registry` holds `self.lock`.
unsafe impl Sync for HostSlotRegistryCell {}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
static HOST_SLOTS: HostSlotRegistryCell = HostSlotRegistryCell {
    lock: RuntimeMutex::new_const(),
    registry: UnsafeCell::new(HostSlotRegistry::new()),
};

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
fn with_host_slot_registry<R>(f: impl FnOnce(&mut HostSlotRegistry) -> R) -> R {
    let _guard = HOST_SLOTS.lock.lock();
    // SAFETY: `_guard` provides exclusive access to `HOST_SLOTS.registry`.
    f(unsafe { &mut *HOST_SLOTS.registry.get() })
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
/// Verify a host loader slot is eligible for a new runtime installation without
/// dereferencing untrusted `LibInfo.arg` pointers.
pub(crate) fn prepare_host_slot_install(
    info: &crate::ffi::LibInfo,
) -> Result<(), crate::PackageStartError> {
    let slot_addr = core::ptr::from_ref(info).addr();
    with_host_slot_registry(|registry| {
        let Some(slot) = registry.slots.get(&slot_addr) else {
            return Ok(());
        };
        if let Some(active) = slot.active_header
            && let Some(record) = registry.headers.get(&active.as_ptr().addr())
        {
            // SAFETY: `record.header` was allocated by `alloc_and_register_host_runtime_header`
            // and stays retained as a `'static` tombstone for the host session.
            let header = unsafe { record.header.as_ref() };
            if header.lifecycle.load_phase() != LifecyclePhase::Stopped {
                return Err(crate::PackageStartError::StateAlreadyInstalled);
            }
        }
        if slot.generations >= MAX_RETAINED_TOMBSTONE_GENERATIONS {
            return Err(crate::PackageStartError::ReloadTombstoneLimitReached);
        }
        Ok(())
    })
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn alloc_and_register_host_runtime_header<T: 'static>(
    info: &crate::ffi::LibInfo,
    state: NonNull<T>,
) -> NonNull<FirmwareRuntimeHeader> {
    let slot_addr = core::ptr::from_ref(info).addr();
    let boxed = crate::rust_alloc::boxed::Box::new(FirmwareRuntimeHeader {
        magic: RUNTIME_MAGIC,
        state_type: TypeId::of::<T>(),
        lifecycle: RuntimeLifecycle::new_installing(),
        payload: AtomicPtr::new(state.as_ptr().cast()),
        gpio_leases: AtomicU32::new(0),
        ws2812_leases: AtomicU8::new(0),
        data_recorder_claimed: AtomicBool::new(false),
        callback_flags: CallbackFlags::new(),
    });
    // SAFETY: `Box::into_raw` returns a non-null aligned pointer retained in
    // `HOST_SLOTS.headers` as the slot's reload tombstone for the host session.
    let header = unsafe { NonNull::new_unchecked(crate::rust_alloc::boxed::Box::into_raw(boxed)) };
    with_host_slot_registry(|registry| {
        registry.headers.insert(
            header.as_ptr().addr(),
            HostHeaderRecord { header, slot_addr },
        );
        let slot = registry.slots.entry(slot_addr).or_insert(HostSlotRecord {
            generations: 0,
            active_header: None,
        });
        slot.generations = slot.generations.saturating_add(1);
        slot.active_header = Some(header);
    });
    header
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_header_and_state_for_stop<T: 'static>(
    arg: NonNull<core::ffi::c_void>,
) -> Option<(&'static FirmwareRuntimeHeader, NonNull<T>)> {
    let header = with_host_slot_registry(|registry| {
        let record = registry.headers.get(&arg.as_ptr().addr())?;
        // SAFETY: `record.header` was allocated by `alloc_and_register_host_runtime_header`
        // and stays retained for `'static` in `HOST_SLOTS.headers`.
        Some(unsafe { record.header.as_ref() })
    })?;
    if header.state_type != TypeId::of::<T>() {
        return None;
    }
    let state = NonNull::new(header.payload.load(Ordering::Acquire).cast::<T>())?;
    Some((header, state))
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn finish_stop_host_header<T: 'static>(
    header: &'static FirmwareRuntimeHeader,
) -> Option<NonNull<T>> {
    let state = header.finish_stop_host::<T>();
    let header_addr = core::ptr::from_ref(header).addr();
    with_host_slot_registry(|registry| {
        if let Some(record) = registry.headers.get(&header_addr)
            && let Some(slot) = registry.slots.get_mut(&record.slot_addr)
            && slot.active_header.map(|ptr| ptr.as_ptr().addr()) == Some(header_addr)
        {
            slot.active_header = None;
        }
    });
    state
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn unregister_host_loader_slot(info: &crate::ffi::LibInfo) {
    let slot_addr = core::ptr::from_ref(info).addr();
    let arg_addr = NonNull::new(info.arg).map(|ptr| ptr.as_ptr().addr());
    with_host_slot_registry(|registry| {
        registry.slots.remove(&slot_addr);
        if let Some(arg_addr) = arg_addr
            && let Some(record) = registry.headers.get(&arg_addr)
        {
            let recorded_slot = record.slot_addr;
            registry.slots.remove(&recorded_slot);
        }
    });
}

#[cfg(all(not(target_arch = "arm"), test))]
pub(crate) fn probe_live_host_header_for_tests<T: 'static>(
    arg: *mut core::ffi::c_void,
) -> Option<()> {
    let ptr = NonNull::new(arg)?;
    let header = with_host_slot_registry(|registry| {
        let record = registry.headers.get(&ptr.as_ptr().addr())?;
        // SAFETY: `record.header` stays retained for `'static` in `HOST_SLOTS.headers`.
        Some(unsafe { record.header.as_ref() })
    })?;
    if header.state_type != TypeId::of::<T>() {
        return None;
    }
    if !header.lifecycle.is_admitting() {
        return None;
    }
    if header.payload.load(Ordering::Acquire).is_null() {
        return None;
    }
    Some(())
}

#[cfg(any(test, target_arch = "arm"))]
/// Drop `FirmwareRuntimePayload<T>` in place (dropping `T`, `AppDataReplyBuffer`,
/// `ThreadGroup`, and freeing `ChibiOS` mutex handles) and free its heap block.
///
/// # Safety
///
/// `payload` must have been allocated by [`allocate_and_install_firmware_runtime_with`]
/// using the matching `free` function, and the caller must hold exclusive
/// ownership after draining every active guard to zero.
pub(crate) unsafe fn drop_and_free_firmware_payload_with<T>(
    payload: NonNull<FirmwareRuntimePayload<T>>,
    free: unsafe fn(*mut core::ffi::c_void),
) {
    // SAFETY: `payload` was produced by `aligned_block_ptr`.
    let raw = unsafe { aligned_block_raw(payload) };
    // SAFETY: the caller holds exclusive ownership of the initialized payload.
    unsafe { payload.as_ptr().drop_in_place() };
    // SAFETY: `raw` was returned by the matching `malloc` and is freed once.
    unsafe { free(raw) };
}

#[cfg(target_arch = "arm")]
/// Drop and free `FirmwareRuntimePayload<T>` back to the VESC firmware heap.
///
/// # Safety
///
/// `payload` must come from [`PackageStateStore::finish_stop_and_take_payload`]
/// after draining all active guards.
pub(crate) unsafe fn drop_and_free_firmware_payload<T>(
    payload: NonNull<FirmwareRuntimePayload<T>>,
) {
    // SAFETY: `payload` was allocated via `malloc` and is exclusively owned.
    unsafe { drop_and_free_firmware_payload_with(payload, crate::ffi::free) };
}

#[cfg(any(test, target_arch = "arm"))]
/// Validate an untyped `LibInfo.arg` handle as a live [`FirmwareRuntimeHeader`].
///
/// # Safety
///
/// `handle` must point to a [`FirmwareRuntimeHeader`] allocated by
/// [`allocate_and_install_firmware_runtime_with`] that stays live for `'static`
/// (or for the duration of the caller's test).
unsafe fn firmware_runtime_header_from_untyped(
    handle: NonNull<core::ffi::c_void>,
) -> Option<&'static FirmwareRuntimeHeader> {
    // SAFETY: caller guarantees `handle` is an aligned, live `FirmwareRuntimeHeader`.
    let header = unsafe { handle.cast::<FirmwareRuntimeHeader>().as_ref() };
    (header.magic == RUNTIME_MAGIC).then_some(header)
}

#[cfg(any(test, target_arch = "arm"))]
/// Validate a typed handle as a live [`FirmwareRuntimeHeader`] for state type `T`.
///
/// # Safety
///
/// `handle` must originate from this package's `LibInfo.arg` or thread argument
/// produced by [`allocate_and_install_firmware_runtime_with`].
unsafe fn firmware_runtime_header_from_handle<T: 'static>(
    handle: NonNull<T>,
) -> Option<&'static FirmwareRuntimeHeader> {
    // SAFETY: same contract after erasing `T`.
    let header = unsafe { firmware_runtime_header_from_untyped(handle.cast()) }?;
    (header.state_type == TypeId::of::<T>()).then_some(header)
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
impl FirmwareRuntimeHeader {
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn begin_stop(&self) -> bool {
        self.lifecycle.begin_stop()
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn finish_stop_host<T: 'static>(&self) -> Option<NonNull<T>> {
        if self.state_type != TypeId::of::<T>() {
            return None;
        }
        self.lifecycle.drain_active();
        let state = NonNull::new(self.payload.swap(core::ptr::null_mut(), Ordering::AcqRel))
            .map(NonNull::cast::<T>);
        self.lifecycle.mark_stopped();
        state
    }

    /// Borrow the typed payload while the caller holds a live [`LifecycleEntry`]
    /// or exclusive stop ownership before `payload` is cleared.
    ///
    /// # Safety
    ///
    /// `T` must match `self.state_type`, and the caller must ensure `payload`
    /// cannot be freed for the returned borrow's lifetime (e.g., by holding a
    /// `LifecycleEntry` or executing inside `stop` prior to `finish_stop`).
    #[cfg(any(test, target_arch = "arm"))]
    unsafe fn payload_ref<T: 'static>(&self) -> Option<&FirmwareRuntimePayload<T>> {
        let ptr = NonNull::new(self.payload.load(Ordering::Acquire))?;
        // SAFETY: `self.state_type == TypeId::of::<T>()` guarantees the heap
        // allocation is a live `FirmwareRuntimePayload<T>`, and the caller keeps
        // it live for the borrow.
        Some(unsafe { ptr.cast::<FirmwareRuntimePayload<T>>().as_ref() })
    }

    /// Borrow the offset-0 [`RuntimePayloadMeta`] while holding a live entry.
    ///
    /// # Safety
    ///
    /// The caller must hold a live `LifecycleEntry` so the payload cannot be
    /// freed for the returned borrow's lifetime.
    #[cfg(target_arch = "arm")]
    unsafe fn payload_meta(&self) -> Option<&RuntimePayloadMeta> {
        let ptr = NonNull::new(self.payload.load(Ordering::Acquire))?;
        // SAFETY: `FirmwareRuntimePayload<T>` is `#[repr(C)]` with `meta` at
        // offset 0 and alignment >= `align_of::<RuntimePayloadMeta>()`.
        Some(unsafe { ptr.cast::<RuntimePayloadMeta>().as_ref() })
    }

    #[cfg(target_arch = "arm")]
    #[inline(never)]
    unsafe fn acquire_session_state_lock(
        &self,
    ) -> (HeaderStateLockGuard<'_>, *mut core::ffi::c_void) {
        let payload = self.payload.load(Ordering::Acquire);
        // SAFETY: caller guarantees `self.payload` is non-null, aligned, and kept
        // live by either a `FirmwareLifecycleEntry` or the startup hold, and `meta`
        // is at offset 0 of `FirmwareRuntimePayload<T>`.
        unsafe { &*payload.cast::<RuntimePayloadMeta>() }
            .state_lock
            .lock_raw();
        (HeaderStateLockGuard { header: self }, payload)
    }

    #[cfg(target_arch = "arm")]
    #[inline(never)]
    fn acquire_state_lock(
        &'static self,
    ) -> Option<(
        HeaderEntryStateLockGuard<'static>,
        NonNull<core::ffi::c_void>,
    )> {
        if !self.lifecycle.try_enter_raw() {
            return None;
        }
        let guard = FirmwareLifecycleEntry { header: self };
        let payload = NonNull::new(self.payload.load(Ordering::Acquire))?;
        // SAFETY: `guard` keeps `payload` live for this call, and `meta` is at offset 0.
        unsafe { payload.cast::<RuntimePayloadMeta>().as_ref() }
            .state_lock
            .lock_raw();
        if self.lifecycle.is_admitting() {
            let _ = core::mem::ManuallyDrop::new(guard);
            Some((HeaderEntryStateLockGuard { header: self }, payload))
        } else {
            // SAFETY: we just locked `state_lock` above while holding `guard`.
            unsafe {
                payload
                    .cast::<RuntimePayloadMeta>()
                    .as_ref()
                    .state_lock
                    .unlock_raw();
            }
            None
        }
    }

    #[cfg(any(test, target_arch = "arm"))]
    fn finish_stop_and_take_payload<T: 'static>(
        &self,
    ) -> Option<NonNull<FirmwareRuntimePayload<T>>> {
        if self.state_type != TypeId::of::<T>() {
            return None;
        }
        self.lifecycle.drain_active();
        let payload = NonNull::new(self.payload.swap(core::ptr::null_mut(), Ordering::AcqRel))
            .map(NonNull::cast::<FirmwareRuntimePayload<T>>);
        if let Some(payload) = payload {
            // SAFETY: `drain_active` reached 0 and `self.payload` is now null,
            // so `payload` is exclusively owned; locking and unlocking ensures
            // a clean release fence with any prior lock holder.
            let _borrow = unsafe { payload.as_ref() }.meta.lock();
        }
        self.lifecycle.mark_stopped();
        payload
    }
}

#[cfg(target_arch = "arm")]
pub(crate) unsafe fn firmware_runtime_gpio_leases<T: 'static>(
    handle: NonNull<T>,
) -> Option<&'static AtomicU32> {
    // SAFETY: `handle` is the live `FirmwareRuntimeHeader` pointer from thread entry.
    unsafe { firmware_runtime_header_from_handle(handle) }.map(|header| &header.gpio_leases)
}

#[cfg(target_arch = "arm")]
pub(crate) unsafe fn firmware_runtime_untyped_gpio_leases(
    handle: NonNull<core::ffi::c_void>,
) -> Option<&'static AtomicU32> {
    // SAFETY: `handle` is the live `FirmwareRuntimeHeader` pointer.
    unsafe { firmware_runtime_header_from_untyped(handle) }.map(|header| &header.gpio_leases)
}

#[cfg(target_arch = "arm")]
pub(crate) unsafe fn firmware_runtime_untyped_data_recorder_claimed(
    handle: NonNull<core::ffi::c_void>,
) -> Option<&'static AtomicBool> {
    // SAFETY: `handle` is the live `FirmwareRuntimeHeader` pointer.
    unsafe { firmware_runtime_header_from_untyped(handle) }
        .map(|header| &header.data_recorder_claimed)
}

#[cfg(target_arch = "arm")]
pub(crate) unsafe fn reset_firmware_runtime_gpio_leases<T: 'static>(handle: NonNull<T>) {
    // SAFETY: `handle` is the live `FirmwareRuntimeHeader` pointer.
    if let Some(leases) = unsafe { firmware_runtime_gpio_leases(handle) } {
        leases.store(0, Ordering::Release);
    }
}

#[cfg(target_arch = "arm")]
pub(crate) unsafe fn disable_firmware_runtime_callback_dispatch<T: 'static>(handle: NonNull<T>) {
    // SAFETY: `handle` is the live `FirmwareRuntimeHeader` pointer.
    if let Some(header) = unsafe { firmware_runtime_header_from_handle(handle) } {
        header.callback_flags.disable_all();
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
fn current_firmware_header() -> Option<&'static FirmwareRuntimeHeader> {
    unsafe extern "C" {
        fn __vescpkg_program_address() -> u32;
    }
    // SAFETY: `package_start!` emits `__vescpkg_program_address` in every ARM
    // native package image.
    let prog_addr = unsafe { __vescpkg_program_address() };
    // SAFETY: `prog_addr` is this loaded package's base address; `get_arg`
    // returns null or the loader's argument pointer slot for this package.
    let slot = unsafe { crate::ffi::get_arg(prog_addr) };
    // SAFETY: a non-null slot is loader-owned storage for one pointer; reading
    // copies the pointer value without taking ownership of the slot.
    let arg = unsafe { NonNull::new(slot)?.as_ptr().read() };
    let handle = NonNull::new(arg)?;
    // SAFETY: `handle` comes from this package's ARG slot; the lookup validates
    // `RUNTIME_MAGIC`, and the tiny admission header stays allocated as a
    // reload tombstone for the firmware process lifetime.
    unsafe { firmware_runtime_header_from_untyped(handle) }
}

#[cfg(all(not(test), target_arch = "arm"))]
pub(crate) fn current_callback_flags() -> Option<&'static CallbackFlags> {
    let header = current_firmware_header()?;
    header
        .lifecycle
        .is_admitting()
        .then_some(&header.callback_flags)
}

#[cfg(all(not(test), target_arch = "arm"))]
pub(crate) fn current_gpio_leases() -> Option<&'static AtomicU32> {
    let header = current_firmware_header()?;
    header
        .lifecycle
        .is_admitting()
        .then_some(&header.gpio_leases)
}

#[cfg(all(not(test), target_arch = "arm", feature = "alloc"))]
pub(crate) fn current_ws2812_leases() -> Option<&'static AtomicU8> {
    let header = current_firmware_header()?;
    header
        .lifecycle
        .is_admitting()
        .then_some(&header.ws2812_leases)
}

#[cfg(target_arch = "arm")]
unsafe fn update_firmware_callbacks(
    handle: NonNull<core::ffi::c_void>,
    update: impl FnOnce(&mut CallbackRegistrations),
) -> bool {
    // SAFETY: caller supplies the live `FirmwareRuntimeHeader` pointer.
    let Some(header) = (unsafe { firmware_runtime_header_from_untyped(handle) }) else {
        return false;
    };
    let Some(_entry) = header.lifecycle.enter() else {
        return false;
    };
    // SAFETY: `_entry` keeps the payload live for this call.
    let Some(meta) = (unsafe { header.payload_meta() }) else {
        return false;
    };
    meta.update_callbacks(&header.lifecycle, update)
}

// SAFETY: all access to `T` is serialized by the runtime mutex on device and
// on host. Moving access between firmware threads therefore requires `T: Send`,
// not `T: Sync`.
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

static UNIT_PACKAGE_STATE: PackageStateStore<()> = PackageStateStore::new();

impl PackageRuntimeState for () {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &UNIT_PACKAGE_STATE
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
/// each [`Self::with_state`] or [`Self::with_state_mut`] call independently
/// acquires and releases the state lock.
#[cfg(not(target_arch = "arm"))]
enum PackageStateSessionInner<'a, T: Send + 'static> {
    Installed {
        store: &'a PackageStateStore<T>,
        state: NonNull<T>,
        _entry: LifecycleEntry<'a>,
    },
    #[cfg(any(test, feature = "test-support"))]
    Direct(&'a mut T),
}

#[cfg(not(target_arch = "arm"))]
pub(crate) struct PackageStateSession<'a, T: Send + 'static>(PackageStateSessionInner<'a, T>);

/// One admitted callback session with scoped package-state phases.
#[cfg(target_arch = "arm")]
pub(crate) struct PackageStateSession<'a, T: Send + 'static> {
    entry: FirmwareLifecycleEntry,
    _marker: PhantomData<&'a T>,
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
impl<'a, T: Send + 'static> PackageStateSession<'a, T> {
    pub(crate) fn direct(state: &'a mut T) -> Self {
        Self(PackageStateSessionInner::Direct(state))
    }
}

impl<T: Send + 'static> PackageStateSession<'_, T> {
    #[cfg(target_arch = "arm")]
    pub(crate) fn gpio_leases(&self) -> &'static AtomicU32 {
        &self.entry.header.gpio_leases
    }

    pub(crate) fn with_state<R>(
        &mut self,
        operation: impl for<'state> FnOnce(&'state T) -> R,
    ) -> R {
        #[cfg(not(target_arch = "arm"))]
        match &mut self.0 {
            PackageStateSessionInner::Installed { store, state, .. } => {
                let _borrow = store.slot.meta.lock();
                // SAFETY: `_entry` keeps `state` live and `_borrow` serializes access.
                operation(unsafe { state.as_ref() })
            }
            #[cfg(any(test, feature = "test-support"))]
            PackageStateSessionInner::Direct(state) => operation(&**state),
        }
        #[cfg(target_arch = "arm")]
        {
            // SAFETY: `begin_callback` verified `self.entry.header`'s type and
            // non-null payload, and `self.entry` keeps `payload` live for this session.
            let (_borrow, payload) = unsafe { self.entry.header.acquire_session_state_lock() };
            // SAFETY: `self.entry` keeps `payload` live for `T`.
            let payload = unsafe { &*payload.cast::<FirmwareRuntimePayload<T>>() };
            // SAFETY: `self.entry` keeps `payload` live and `_borrow` serializes access.
            operation(unsafe { &*payload.state.get() })
        }
    }

    pub(crate) fn with_state_mut<R>(
        &mut self,
        operation: impl for<'state> FnOnce(&'state mut T) -> R,
    ) -> R {
        #[cfg(not(target_arch = "arm"))]
        match &mut self.0 {
            PackageStateSessionInner::Installed { store, state, .. } => {
                let _borrow = store.slot.meta.lock();
                let mut state = *state;
                // SAFETY: `_entry` keeps `state` live and `_borrow` serializes mutable access.
                operation(unsafe { state.as_mut() })
            }
            #[cfg(any(test, feature = "test-support"))]
            PackageStateSessionInner::Direct(state) => operation(&mut **state),
        }
        #[cfg(target_arch = "arm")]
        {
            // SAFETY: `begin_callback` verified `self.entry.header`'s type and
            // non-null payload, and `self.entry` keeps `payload` live for this session.
            let (_borrow, payload) = unsafe { self.entry.header.acquire_session_state_lock() };
            // SAFETY: `self.entry` keeps `payload` live for `T`.
            let payload = unsafe { &*payload.cast::<FirmwareRuntimePayload<T>>() };
            // SAFETY: `self.entry` keeps `payload` live and `_borrow` serializes mutable access.
            operation(unsafe { &mut *payload.state.get() })
        }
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
            let entry = self.runtime.slot.lifecycle.enter()?;
            let state = self.runtime.running_state(expected)?;
            Some(PackageStateSession(PackageStateSessionInner::Installed {
                store: self.runtime,
                state,
                _entry: entry,
            }))
        }
        #[cfg(target_arch = "arm")]
        {
            let header = PackageStateStore::<T>::running_firmware_header(expected)?;
            if !header.lifecycle.try_enter_raw() {
                return None;
            }
            let entry = FirmwareLifecycleEntry { header };
            // SAFETY: `entry` keeps `header`'s payload live while we verify it is non-null.
            let _ = unsafe { header.payload_ref::<T>() }?;
            Some(PackageStateSession {
                entry,
                _marker: PhantomData,
            })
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
            // state/header handle installed for the same package type.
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
            slot: RuntimeSlot::new(),
            _state: PhantomData,
        }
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
        // SAFETY: the caller's lifetime guarantee covers the state until cleared.
        if !unsafe { self.install_owned(state) } {
            return false;
        }
        self.finish_start(state_ptr, true)
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) unsafe fn install_owned(&self, state: &mut T) -> bool {
        if !self.slot.lifecycle.try_claim_for_install() {
            return false;
        }
        self.slot
            .state
            .store(core::ptr::from_mut(state), Ordering::Release);
        self.slot.lifecycle.publish_installing();
        true
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn finish_start(&self, state: NonNull<T>, started: bool) -> bool {
        if !self.slot.owns(state) {
            return false;
        }
        self.slot.lifecycle.finish_start(started)
    }

    /// Clear the installed state pointer.
    #[cfg(all(any(test, feature = "test-support"), not(target_arch = "arm")))]
    pub(crate) fn clear(&self) {
        let Some(state) = NonNull::new(self.slot.state.load(Ordering::Acquire)) else {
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
        self.slot.owns(state) && self.slot.lifecycle.begin_stop()
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn begin_stop(handle: NonNull<T>) -> bool {
        // SAFETY: lifecycle methods receive the exact live `FirmwareRuntimeHeader` pointer.
        let Some(header) = (unsafe { firmware_runtime_header_from_handle(handle) }) else {
            return false;
        };
        header.lifecycle.begin_stop()
    }

    #[cfg(not(target_arch = "arm"))]
    pub(crate) fn install_threads(
        &self,
        state: NonNull<T>,
        threads: &mut Option<crate::thread::ThreadGroup>,
    ) -> bool {
        if !self.slot.owns(state) {
            return false;
        }
        self.slot
            .meta
            .install_threads(&self.slot.lifecycle, threads)
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn install_threads(
        handle: NonNull<T>,
        threads: &mut Option<crate::thread::ThreadGroup>,
    ) -> bool {
        // SAFETY: thread installation receives the exact live `FirmwareRuntimeHeader` pointer.
        let Some(header) = (unsafe { firmware_runtime_header_from_handle(handle) }) else {
            return false;
        };
        let Some(_entry) = header.lifecycle.enter() else {
            return false;
        };
        // SAFETY: `_entry` keeps `payload` live for this call.
        let Some(payload) = (unsafe { header.payload_ref::<T>() }) else {
            return false;
        };
        payload.meta.install_threads(&header.lifecycle, threads)
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn take_threads(&self, state: NonNull<T>) -> Option<crate::thread::ThreadGroup> {
        if !self.slot.owns(state) {
            return None;
        }
        self.slot.meta.take_threads()
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn take_threads(handle: NonNull<T>) -> Option<crate::thread::ThreadGroup> {
        // SAFETY: stop receives the exact `FirmwareRuntimeHeader` pointer prior
        // to `finish_stop_and_take_payload`, so `payload` is still live.
        let header = unsafe { firmware_runtime_header_from_handle(handle) }?;
        // SAFETY: stop holds exclusive `STOPPING` ownership prior to freeing payload.
        let payload = unsafe { header.payload_ref::<T>() }?;
        payload.meta.take_threads()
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
        if !self.slot.owns(state) {
            return false;
        }
        self.slot
            .meta
            .update_callbacks(&self.slot.lifecycle, update)
    }

    #[cfg(all(not(target_arch = "arm"), test))]
    pub(crate) fn take_callbacks(&self, state: NonNull<T>) -> CallbackRegistrations {
        if !self.slot.owns(state) {
            return CallbackRegistrations::default();
        }
        self.slot.meta.take_callbacks()
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn take_callbacks_for_stop(&self, state: NonNull<T>) -> CallbackRegistrations {
        if self.slot.owns(state) || self.slot.state.load(Ordering::Acquire).is_null() {
            self.slot.meta.take_callbacks()
        } else {
            CallbackRegistrations::default()
        }
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn take_callbacks(handle: NonNull<T>) -> CallbackRegistrations {
        // SAFETY: stop supplies the exact `FirmwareRuntimeHeader` pointer prior
        // to `finish_stop_and_take_payload`, so `payload` is still live.
        let Some(header) = (unsafe { firmware_runtime_header_from_handle(handle) }) else {
            return CallbackRegistrations::default();
        };
        // SAFETY: stop holds exclusive `STOPPING` ownership prior to freeing payload.
        let Some(payload) = (unsafe { header.payload_ref::<T>() }) else {
            return CallbackRegistrations::default();
        };
        payload.meta.take_callbacks()
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn finish_stop(&self, state: NonNull<T>) {
        if !self.slot.owns(state) {
            return;
        }
        self.slot.lifecycle.drain_active();
        let borrow = self.slot.meta.lock();
        self.slot
            .state
            .store(core::ptr::null_mut(), Ordering::Release);
        drop(borrow);
        self.slot.lifecycle.mark_stopped();
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn finish_stop_and_take_payload(
        handle: NonNull<T>,
    ) -> Option<NonNull<FirmwareRuntimePayload<T>>> {
        // SAFETY: stop receives the exact `FirmwareRuntimeHeader` pointer retained
        // as the reload tombstone for the lifetime of the firmware process.
        let header = unsafe { firmware_runtime_header_from_handle(handle) }?;
        header.finish_stop_and_take_payload::<T>()
    }

    /// Whether startup has installed state.
    #[must_use]
    #[cfg(all(any(test, feature = "test-support"), not(target_arch = "arm")))]
    pub fn is_installed(&self) -> bool {
        !self.slot.state.load(Ordering::Acquire).is_null()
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
        let _entry = self.slot.lifecycle.enter()?;
        let _borrow = self.slot.meta.lock();
        let state = self.running_state(expected)?;
        // SAFETY: `_entry` and `_borrow` keep the validated state live.
        Some(f(unsafe { state.as_ref() }))
    }

    #[cfg(target_arch = "arm")]
    #[inline(never)]
    fn acquire_expected_payload(
        expected: ExpectedState<T>,
    ) -> Option<(
        HeaderEntryStateLockGuard<'static>,
        &'static FirmwareRuntimePayload<T>,
    )> {
        let header = Self::running_firmware_header(expected)?;
        let (guard, payload) = header.acquire_state_lock()?;
        // SAFETY: `header.state_type == TypeId::of::<T>()` was verified by
        // `running_firmware_header`, and `guard` keeps `payload` live.
        Some((guard, unsafe {
            payload.cast::<FirmwareRuntimePayload<T>>().as_ref()
        }))
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn with_expected<R>(
        expected: ExpectedState<T>,
        f: impl for<'state> FnOnce(&'state T) -> R,
    ) -> Option<R> {
        let (_guard, payload) = Self::acquire_expected_payload(expected)?;
        // SAFETY: `_guard` keeps `payload.state` live and serialized.
        Some(f(unsafe { &*payload.state.get() }))
    }

    #[cfg(not(target_arch = "arm"))]
    pub(crate) unsafe fn with_startup_state<R>(
        &self,
        state: NonNull<T>,
        f: impl for<'state> FnOnce(&'state T) -> R,
    ) -> R {
        let _borrow = self.slot.meta.lock();
        // SAFETY: the caller holds the startup `active = 1` lifecycle guard for `state`
        // and `_borrow` serializes access.
        f(unsafe { state.as_ref() })
    }

    #[cfg(not(target_arch = "arm"))]
    pub(crate) unsafe fn with_startup_state_mut<R>(
        &self,
        mut state: NonNull<T>,
        f: impl for<'state> FnOnce(&'state mut T) -> R,
    ) -> R {
        let _borrow = self.slot.meta.lock();
        // SAFETY: the caller holds the startup `active = 1` lifecycle guard for `state`
        // and `_borrow` serializes mutable access.
        f(unsafe { state.as_mut() })
    }

    #[cfg(target_arch = "arm")]
    pub(crate) unsafe fn with_startup_state<R>(
        handle: NonNull<T>,
        f: impl for<'state> FnOnce(&'state T) -> R,
    ) -> R {
        // SAFETY: `handle` is the live `FirmwareRuntimeHeader` allocated by
        // `allocate_and_install_firmware_runtime::<T>` whose startup hold keeps
        // its payload allocated and initialized for the duration of startup.
        let header = unsafe { handle.cast::<FirmwareRuntimeHeader>().as_ref() };
        // SAFETY: the startup hold guarantees `payload` is non-null and live.
        let (_borrow, payload) = unsafe { header.acquire_session_state_lock() };
        // SAFETY: startup hold keeps `payload` live for `T`.
        let payload = unsafe { &*payload.cast::<FirmwareRuntimePayload<T>>() };
        // SAFETY: startup hold and `_borrow` keep `payload.state` live and serialized.
        f(unsafe { &*payload.state.get() })
    }

    #[cfg(target_arch = "arm")]
    pub(crate) unsafe fn with_startup_state_mut<R>(
        handle: NonNull<T>,
        f: impl for<'state> FnOnce(&'state mut T) -> R,
    ) -> R {
        // SAFETY: `handle` is the live `FirmwareRuntimeHeader` allocated by
        // `allocate_and_install_firmware_runtime::<T>` whose startup hold keeps
        // its payload allocated and initialized for the duration of startup.
        let header = unsafe { handle.cast::<FirmwareRuntimeHeader>().as_ref() };
        // SAFETY: the startup hold guarantees `payload` is non-null and live.
        let (_borrow, payload) = unsafe { header.acquire_session_state_lock() };
        // SAFETY: startup hold keeps `payload` live for `T`.
        let payload = unsafe { &*payload.cast::<FirmwareRuntimePayload<T>>() };
        // SAFETY: startup hold and `_borrow` keep `payload.state` live and exclusive.
        f(unsafe { &mut *payload.state.get() })
    }

    #[cfg(not(target_arch = "arm"))]
    pub(crate) fn with_expected_mut<R>(
        &self,
        expected: ExpectedState<T>,
        f: impl for<'state> FnOnce(&'state mut T) -> R,
    ) -> Option<R> {
        let _entry = self.slot.lifecycle.enter()?;
        let _borrow = self.slot.meta.lock();
        let mut state = self.running_state(expected)?;
        // SAFETY: `_entry` and `_borrow` keep the validated state live and exclusive.
        Some(f(unsafe { state.as_mut() }))
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn with_expected_mut<R>(
        expected: ExpectedState<T>,
        f: impl for<'state> FnOnce(&'state mut T) -> R,
    ) -> Option<R> {
        let (_guard, payload) = Self::acquire_expected_payload(expected)?;
        // SAFETY: `_guard` keeps `payload.state` live and exclusive.
        Some(f(unsafe { &mut *payload.state.get() }))
    }

    #[cfg(any(test, target_arch = "arm"))]
    fn with_app_data_reply_buffer<R>(
        expected: ExpectedState<T>,
        f: impl FnOnce(&mut crate::firmware::AppDataReplyBuffer) -> R,
    ) -> Option<R> {
        let header = Self::running_firmware_header(expected)?;
        let _entry = header.lifecycle.enter()?;
        // SAFETY: `_entry` keeps `payload` live for this call.
        let payload = unsafe { header.payload_ref::<T>() }?;
        let _borrow = payload.app_data_reply_buffer_lock.lock();
        header.lifecycle.is_admitting().then(|| {
            // SAFETY: `_borrow` serializes mutable access while `_entry` keeps
            // the payload allocation live.
            f(unsafe { &mut *payload.app_data_reply_buffer.get() })
        })
    }

    #[cfg(not(target_arch = "arm"))]
    fn running_state(&self, expected: ExpectedState<T>) -> Option<NonNull<T>> {
        self.slot.lifecycle.is_admitting().then_some(())?;
        let state = NonNull::new(self.slot.state.load(Ordering::Acquire))?;
        match expected {
            ExpectedState::Any => Some(state),
            ExpectedState::Exact(expected) if expected == state => Some(state),
            ExpectedState::Exact(_) => None,
        }
    }

    #[cfg(any(test, target_arch = "arm"))]
    fn running_firmware_header(
        expected: ExpectedState<T>,
    ) -> Option<&'static FirmwareRuntimeHeader> {
        #[cfg(target_arch = "arm")]
        let ExpectedState::Exact(handle) = expected;
        #[cfg(not(target_arch = "arm"))]
        let ExpectedState::Exact(handle) = expected else {
            return None;
        };
        // SAFETY: `ExpectedState::Exact` originates from the loader ARG or a
        // thread argument installed by this runtime.
        let header = unsafe { firmware_runtime_header_from_handle(handle) }?;
        header.lifecycle.is_admitting().then_some(header)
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
        ExpectedState, FirmwareRuntimeHeader, FirmwareRuntimePayload, LifecyclePhase,
        PackageStateAccess, PackageStateStore, aligned_block_raw, aligned_block_size,
        allocate_and_install_firmware_runtime_with, drop_and_free_firmware_payload_with,
        firmware_runtime_header_from_handle,
    };
    use core::alloc::Layout;
    use core::cell::RefCell;
    use core::ffi::c_void;
    use core::ptr::NonNull;
    use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicUsize, Ordering};
    use std::boxed::Box;
    use std::collections::BTreeMap;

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

    struct TrackingAllocatorState {
        live: BTreeMap<usize, Layout>,
        alloc_count: usize,
        free_count: usize,
        fail_after: Option<usize>,
    }

    std::thread_local! {
        static TRACKING_ALLOC: RefCell<Option<TrackingAllocatorState>> = const { RefCell::new(None) };
    }

    struct TrackingAllocatorGuard;

    #[allow(
        clippy::unused_self,
        reason = "methods require a live TrackingAllocatorGuard witness for thread-local allocator state"
    )]
    impl TrackingAllocatorGuard {
        fn new() -> Self {
            TRACKING_ALLOC.with(|cell| {
                assert!(cell.borrow().is_none(), "nested tracking allocator");
                *cell.borrow_mut() = Some(TrackingAllocatorState {
                    live: BTreeMap::new(),
                    alloc_count: 0,
                    free_count: 0,
                    fail_after: None,
                });
            });
            Self
        }

        fn fail_after(&self, successes: usize) {
            TRACKING_ALLOC.with(|cell| {
                cell.borrow_mut()
                    .as_mut()
                    .expect("tracking allocator active")
                    .fail_after = Some(successes);
            });
        }

        fn alloc_count(&self) -> usize {
            TRACKING_ALLOC.with(|cell| {
                cell.borrow()
                    .as_ref()
                    .expect("tracking allocator active")
                    .alloc_count
            })
        }

        fn free_count(&self) -> usize {
            TRACKING_ALLOC.with(|cell| {
                cell.borrow()
                    .as_ref()
                    .expect("tracking allocator active")
                    .free_count
            })
        }

        fn live_count(&self) -> usize {
            TRACKING_ALLOC.with(|cell| {
                cell.borrow()
                    .as_ref()
                    .expect("tracking allocator active")
                    .live
                    .len()
            })
        }

        fn live_bytes(&self) -> usize {
            TRACKING_ALLOC.with(|cell| {
                cell.borrow()
                    .as_ref()
                    .expect("tracking allocator active")
                    .live
                    .values()
                    .map(Layout::size)
                    .sum()
            })
        }
    }

    impl Drop for TrackingAllocatorGuard {
        fn drop(&mut self) {
            let state = TRACKING_ALLOC.with(|cell| cell.borrow_mut().take());
            if let Some(state) = state {
                for (addr, layout) in state.live {
                    let ptr = core::ptr::with_exposed_provenance_mut::<u8>(addr);
                    // SAFETY: each live entry came from `std::alloc::alloc(layout)`.
                    unsafe { std::alloc::dealloc(ptr, layout) };
                }
            }
        }
    }

    unsafe fn tracking_malloc(bytes: usize) -> *mut c_void {
        TRACKING_ALLOC.with(|cell| {
            let mut borrow = cell.borrow_mut();
            let state = borrow.as_mut().expect("tracking allocator active");
            if let Some(limit) = state.fail_after
                && state.alloc_count >= limit
            {
                return core::ptr::null_mut();
            }
            state.alloc_count += 1;
            let layout = Layout::from_size_align(bytes.max(1), 1).expect("valid layout");
            // SAFETY: non-zero layout.
            let ptr = unsafe { std::alloc::alloc(layout) };
            if ptr.is_null() {
                return core::ptr::null_mut();
            }
            state.live.insert(ptr.expose_provenance(), layout);
            ptr.cast()
        })
    }

    unsafe fn tracking_free(ptr: *mut c_void) {
        if ptr.is_null() {
            return;
        }
        TRACKING_ALLOC.with(|cell| {
            let mut borrow = cell.borrow_mut();
            let state = borrow.as_mut().expect("tracking allocator active");
            state.free_count += 1;
            let layout = state
                .live
                .remove(&ptr.addr())
                .expect("free called on unknown or already-freed pointer");
            // SAFETY: `ptr` matches `layout` recorded on allocation.
            unsafe { std::alloc::dealloc(ptr.cast::<u8>(), layout) };
        });
    }

    unsafe fn free_test_header(header: NonNull<FirmwareRuntimeHeader>) {
        // SAFETY: `header` was produced by `allocate_and_install_firmware_runtime_with`.
        let raw = unsafe { aligned_block_raw(header) };
        // SAFETY: test owns `header` exclusively at cleanup time.
        unsafe { header.as_ptr().drop_in_place() };
        // SAFETY: `raw` came from `tracking_malloc`.
        unsafe { tracking_free(raw) };
    }

    #[test]
    fn firmware_runtime_owns_independent_state_and_app_data_reply_buffer_locks() {
        let alloc = TrackingAllocatorGuard::new();
        // SAFETY: `tracking_malloc`/`tracking_free` are active for this test.
        let header_ptr = unsafe {
            allocate_and_install_firmware_runtime_with::<State>(
                tracking_malloc,
                tracking_free,
                |slot| {
                    slot.write(State { value: 7 });
                },
            )
        }
        .expect("allocated split runtime");
        // SAFETY: `header_ptr` stays live until cleaned up below.
        let header = unsafe { header_ptr.as_ref() };
        assert!(header.lifecycle.finish_start(true));
        let entry = header.lifecycle.enter().expect("admitted");
        // SAFETY: `entry` keeps payload live.
        let payload = unsafe { header.payload_ref::<State>() }.expect("payload");

        let borrow = payload.meta.lock();
        assert!(
            payload
                .meta
                .state_lock
                .fallback_lock
                .load(Ordering::Acquire)
        );
        assert!(
            !payload
                .app_data_reply_buffer_lock
                .fallback_lock
                .load(Ordering::Acquire)
        );

        let reply_buffer_borrow = payload.app_data_reply_buffer_lock.lock();
        assert!(
            payload
                .meta
                .state_lock
                .fallback_lock
                .load(Ordering::Acquire)
        );
        assert!(
            payload
                .app_data_reply_buffer_lock
                .fallback_lock
                .load(Ordering::Acquire)
        );

        drop(reply_buffer_borrow);
        assert!(
            payload
                .meta
                .state_lock
                .fallback_lock
                .load(Ordering::Acquire)
        );
        assert!(
            !payload
                .app_data_reply_buffer_lock
                .fallback_lock
                .load(Ordering::Acquire)
        );

        drop(borrow);
        assert!(
            !payload
                .meta
                .state_lock
                .fallback_lock
                .load(Ordering::Acquire)
        );
        drop(entry);

        assert!(header.lifecycle.begin_stop());
        let taken = header
            .finish_stop_and_take_payload::<State>()
            .expect("payload taken");
        // SAFETY: `taken` is exclusively owned after stop drained.
        unsafe { drop_and_free_firmware_payload_with(taken, tracking_free) };
        // SAFETY: test cleanup frees tombstone header.
        unsafe { free_test_header(header_ptr) };
        assert_eq!(alloc.live_count(), 0);
    }

    #[test]
    fn split_firmware_runtime_drops_and_frees_payload_on_stop_leaving_only_tiny_header() {
        struct LargeTrackedState {
            _pad: [u8; 2048],
            drops: &'static AtomicUsize,
        }

        impl Drop for LargeTrackedState {
            fn drop(&mut self) {
                self.drops.fetch_add(1, Ordering::AcqRel);
            }
        }

        static DROPS: AtomicUsize = AtomicUsize::new(0);
        DROPS.store(0, Ordering::Release);

        // Admission header must stay tiny and independent of `T` or the 511-byte reply buffer.
        assert!(core::mem::size_of::<FirmwareRuntimeHeader>() < 128);
        assert!(
            core::mem::size_of::<FirmwareRuntimePayload<LargeTrackedState>>()
                > 2048 + crate::MAX_APP_DATA_PAYLOAD_LEN
        );

        let alloc = TrackingAllocatorGuard::new();
        // SAFETY: `tracking_malloc`/`tracking_free` are active for this test.
        let header_ptr = unsafe {
            allocate_and_install_firmware_runtime_with::<LargeTrackedState>(
                tracking_malloc,
                tracking_free,
                |slot| {
                    slot.write(LargeTrackedState {
                        _pad: [0x5a; 2048],
                        drops: &DROPS,
                    });
                },
            )
        }
        .expect("allocated split runtime");
        let handle = header_ptr.cast::<LargeTrackedState>();

        assert_eq!(alloc.alloc_count(), 2);
        assert_eq!(alloc.live_count(), 2);

        // SAFETY: `header_ptr` stays live for the test.
        let header = unsafe { header_ptr.as_ref() };
        assert!(header.lifecycle.finish_start(true));
        assert_eq!(header.lifecycle.load_phase(), LifecyclePhase::Running);

        // Verify reply buffer access works through the split payload while running.
        assert_eq!(
            PackageStateStore::<LargeTrackedState>::with_app_data_reply_buffer(
                ExpectedState::Exact(handle),
                |_| 123_u32
            ),
            Some(123)
        );

        // Stop and free payload (simulating PackageStopDisposition::Drop).
        assert!(header.lifecycle.begin_stop());
        let payload = header
            .finish_stop_and_take_payload::<LargeTrackedState>()
            .expect("payload reclaimed on stop");
        assert_eq!(DROPS.load(Ordering::Acquire), 0);
        // SAFETY: stop drained active guards and transferred exclusive ownership.
        unsafe { drop_and_free_firmware_payload_with(payload, tracking_free) };

        // Entire payload (`T` + 511-byte reply buffer + ThreadGroup + locks) is dropped and freed.
        assert_eq!(DROPS.load(Ordering::Acquire), 1);
        assert_eq!(alloc.free_count(), 1);
        assert_eq!(alloc.live_count(), 1);
        assert_eq!(
            alloc.live_bytes(),
            aligned_block_size::<FirmwareRuntimeHeader>().expect("header size")
        );

        // Tiny tombstone header stays valid and fails closed for late callbacks.
        assert_eq!(header.lifecycle.load_phase(), LifecyclePhase::Stopped);
        assert!(header.payload.load(Ordering::Acquire).is_null());
        assert!(
            PackageStateStore::<LargeTrackedState>::running_firmware_header(ExpectedState::Exact(
                handle
            ))
            .is_none()
        );
        assert!(
            PackageStateStore::<LargeTrackedState>::with_app_data_reply_buffer(
                ExpectedState::Exact(handle),
                |_| ()
            )
            .is_none()
        );

        // SAFETY: test cleanup frees tombstone header.
        unsafe { free_test_header(header_ptr) };
        assert_eq!(alloc.live_count(), 0);
    }

    #[test]
    fn split_firmware_runtime_retains_payload_without_dropping_when_stop_retains() {
        struct RetainTrackedState {
            drops: &'static AtomicUsize,
        }

        impl Drop for RetainTrackedState {
            fn drop(&mut self) {
                self.drops.fetch_add(1, Ordering::AcqRel);
            }
        }

        static DROPS: AtomicUsize = AtomicUsize::new(0);
        DROPS.store(0, Ordering::Release);

        let alloc = TrackingAllocatorGuard::new();
        // SAFETY: `tracking_malloc`/`tracking_free` are active for this test.
        let header_ptr = unsafe {
            allocate_and_install_firmware_runtime_with::<RetainTrackedState>(
                tracking_malloc,
                tracking_free,
                |slot| {
                    slot.write(RetainTrackedState { drops: &DROPS });
                },
            )
        }
        .expect("allocated split runtime");
        // SAFETY: `header_ptr` stays live for the test.
        let header = unsafe { header_ptr.as_ref() };
        assert!(header.lifecycle.finish_start(true));
        assert!(header.lifecycle.begin_stop());

        // Take payload on stop, then intentionally retain it (PackageStopDisposition::Retain).
        let _retained_payload = header
            .finish_stop_and_take_payload::<RetainTrackedState>()
            .expect("payload taken");
        assert_eq!(DROPS.load(Ordering::Acquire), 0);
        assert_eq!(alloc.free_count(), 0);
        assert_eq!(alloc.live_count(), 2);
        assert_eq!(header.lifecycle.load_phase(), LifecyclePhase::Stopped);
        assert!(header.payload.load(Ordering::Acquire).is_null());
        // `TrackingAllocatorGuard::drop` reclaims raw bytes at test exit without running `Drop` on `T`.
    }

    #[test]
    fn split_firmware_runtime_rolls_back_payload_when_header_allocation_fails() {
        struct RollbackState {
            drops: &'static AtomicUsize,
        }

        impl Drop for RollbackState {
            fn drop(&mut self) {
                self.drops.fetch_add(1, Ordering::AcqRel);
            }
        }

        static DROPS: AtomicUsize = AtomicUsize::new(0);
        DROPS.store(0, Ordering::Release);

        let alloc = TrackingAllocatorGuard::new();
        // Allow payload allocation (1st call), fail header allocation (2nd call).
        alloc.fail_after(1);
        // SAFETY: `tracking_malloc`/`tracking_free` are active for this test.
        let result = unsafe {
            allocate_and_install_firmware_runtime_with::<RollbackState>(
                tracking_malloc,
                tracking_free,
                |slot| {
                    slot.write(RollbackState { drops: &DROPS });
                },
            )
        };
        assert!(result.is_none());
        assert_eq!(DROPS.load(Ordering::Acquire), 1);
        assert_eq!(alloc.live_count(), 0);
        assert_eq!(alloc.free_count(), 1);
    }

    #[test]
    fn split_firmware_runtime_preserves_high_alignment_for_payload_state() {
        #[repr(align(64))]
        struct AlignedState([u8; 64]);

        let alloc = TrackingAllocatorGuard::new();
        // SAFETY: `tracking_malloc`/`tracking_free` are active for this test.
        let header_ptr = unsafe {
            allocate_and_install_firmware_runtime_with::<AlignedState>(
                tracking_malloc,
                tracking_free,
                |slot| {
                    slot.write(AlignedState([0xab; 64]));
                },
            )
        }
        .expect("allocated aligned split runtime");
        // SAFETY: `header_ptr` stays live until cleanup below.
        let header = unsafe { header_ptr.as_ref() };
        assert!(header.lifecycle.finish_start(true));
        let entry = header.lifecycle.enter().expect("admitted");
        // SAFETY: `entry` keeps payload live.
        let payload = unsafe { header.payload_ref::<AlignedState>() }.expect("payload");
        assert_eq!(payload.state.get().addr() % 64, 0);
        // SAFETY: exclusively accessed in this test.
        assert_eq!(unsafe { &*payload.state.get() }.0, [0xab; 64]);
        drop(entry);

        assert!(header.lifecycle.begin_stop());
        let taken = header
            .finish_stop_and_take_payload::<AlignedState>()
            .expect("payload taken");
        // SAFETY: stop drained active guards.
        unsafe { drop_and_free_firmware_payload_with(taken, tracking_free) };
        // SAFETY: test cleanup frees tombstone header.
        unsafe { free_test_header(header_ptr) };
        assert_eq!(alloc.live_count(), 0);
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
        let alloc = TrackingAllocatorGuard::new();
        // SAFETY: `tracking_malloc`/`tracking_free` are active for this test.
        let header_ptr = unsafe {
            allocate_and_install_firmware_runtime_with::<State>(
                tracking_malloc,
                tracking_free,
                |slot| {
                    slot.write(State { value: 1 });
                },
            )
        }
        .expect("allocated split runtime");

        // SAFETY: `header_ptr` is a live `FirmwareRuntimeHeader` for `State`, not `WrongState`.
        let mismatched =
            unsafe { firmware_runtime_header_from_handle(header_ptr.cast::<WrongState>()) };
        assert!(mismatched.is_none());

        // Clean up.
        // SAFETY: `header_ptr` stays live until cleaned up below.
        let header = unsafe { header_ptr.as_ref() };
        assert!(header.lifecycle.finish_start(true));
        assert!(header.lifecycle.begin_stop());
        let taken = header
            .finish_stop_and_take_payload::<State>()
            .expect("payload taken");
        // SAFETY: stop drained active guards.
        unsafe { drop_and_free_firmware_payload_with(taken, tracking_free) };
        // SAFETY: test cleanup frees tombstone header.
        unsafe { free_test_header(header_ptr) };
        assert_eq!(alloc.live_count(), 0);
    }

    #[test]
    fn stopped_firmware_runtime_remains_a_tombstone_for_late_callbacks() {
        let alloc = TrackingAllocatorGuard::new();
        // SAFETY: `tracking_malloc`/`tracking_free` are active for this test.
        let header_ptr = unsafe {
            allocate_and_install_firmware_runtime_with::<State>(
                tracking_malloc,
                tracking_free,
                |slot| {
                    slot.write(State { value: 5 });
                },
            )
        }
        .expect("allocated split runtime");
        // SAFETY: `header_ptr` stays live until cleaned up below.
        let header = unsafe { header_ptr.as_ref() };
        assert!(header.lifecycle.finish_start(true));
        assert!(header.lifecycle.begin_stop());
        let taken = header
            .finish_stop_and_take_payload::<State>()
            .expect("payload taken");
        // SAFETY: stop drained active guards.
        unsafe { drop_and_free_firmware_payload_with(taken, tracking_free) };

        assert_eq!(header.lifecycle.load_phase(), LifecyclePhase::Stopped);
        // SAFETY: `header_ptr` remains a live tombstone header.
        let tombstone = unsafe { firmware_runtime_header_from_handle(header_ptr.cast::<State>()) };
        assert!(tombstone.is_some());
        assert!(
            PackageStateStore::<State>::running_firmware_header(ExpectedState::Exact(
                header_ptr.cast()
            ))
            .is_none()
        );

        // SAFETY: test cleanup frees tombstone header.
        unsafe { free_test_header(header_ptr) };
        assert_eq!(alloc.live_count(), 0);
    }

    #[test]
    fn callback_resolving_state_before_stop_cannot_enter_after_stop() {
        let alloc = TrackingAllocatorGuard::new();
        // SAFETY: `tracking_malloc`/`tracking_free` are active for this test.
        let header_ptr = unsafe {
            allocate_and_install_firmware_runtime_with::<State>(
                tracking_malloc,
                tracking_free,
                |slot| {
                    slot.write(State { value: 9 });
                },
            )
        }
        .expect("allocated split runtime");
        // SAFETY: `header_ptr` outlives the joined thread.
        let header = unsafe { header_ptr.as_ref() };
        assert!(header.lifecycle.finish_start(true));

        let header_address = header_ptr.as_ptr() as usize;
        let (resolved_tx, resolved_rx) = std::sync::mpsc::channel();
        let (resume_tx, resume_rx) = std::sync::mpsc::channel();
        let callback = std::thread::spawn(move || {
            let handle = NonNull::new(header_address as *mut State).expect("handle");
            // SAFETY: `header_ptr` stays live on the parent thread until `callback.join()`.
            let header = unsafe { firmware_runtime_header_from_handle(handle) }.expect("header");
            resolved_tx.send(()).expect("resolved");
            resume_rx.recv().expect("resume");
            header.lifecycle.enter().is_some()
        });

        resolved_rx.recv().expect("callback resolved header");
        assert!(header.lifecycle.begin_stop());
        let taken = header
            .finish_stop_and_take_payload::<State>()
            .expect("payload taken");
        // SAFETY: stop drained active guards before callback tried to enter.
        unsafe { drop_and_free_firmware_payload_with(taken, tracking_free) };
        resume_tx.send(()).expect("resume callback");

        assert!(!callback.join().expect("callback"));
        assert_eq!(header.lifecycle.active.load(Ordering::Acquire), 0);

        // SAFETY: test cleanup frees tombstone header.
        unsafe { free_test_header(header_ptr) };
        assert_eq!(alloc.live_count(), 0);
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
        let admitted = slot.slot.lifecycle.enter().unwrap();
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

        callback.with_state_mut(|state| state.value += 1);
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

        callback.with_state_mut(|state| state.value += 1);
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
        assert!(unsafe { slot.install_owned(state) });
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

        assert!(
            !slot
                .slot
                .meta
                .state_lock
                .fallback_lock
                .load(Ordering::Acquire)
        );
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
            assert!(unsafe { slot.install_owned(&mut state) });
            assert!(slot.finish_start(ptr, true));
            slot.clear();
        }

        done.store(true, Ordering::Release);
        let _ = reader.join().expect("reader thread");
        assert_eq!(slot.slot.lifecycle.active.load(Ordering::Acquire), 0);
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

    unsafe fn tracking_mutex_create() -> *mut c_void {
        // Synthetic 24-byte ChibiOS `mutex_t` allocation backed by `tracking_malloc`.
        // SAFETY: `tracking_malloc` and `tracking_free` are paired under `TrackingAllocatorGuard`.
        unsafe { tracking_malloc(24) }
    }

    struct LargeReloadState {
        _pad: [u8; 2048],
        generation: u16,
        drops: &'static AtomicUsize,
    }

    impl Drop for LargeReloadState {
        fn drop(&mut self) {
            self.drops.fetch_add(1, Ordering::AcqRel);
        }
    }

    fn run_reload_generation(
        alloc: &TrackingAllocatorGuard,
        info: &mut vescpkg_rs_sys::LibInfo,
        expected_gen: usize,
        header_block: usize,
        drops: &'static AtomicUsize,
    ) -> NonNull<FirmwareRuntimeHeader> {
        super::prepare_host_slot_install(info).expect("generation within in-session bound");

        let allocs_before = alloc.alloc_count();
        // SAFETY: `tracking_malloc`/`tracking_free`/`tracking_mutex_create` share `TrackingAllocatorGuard`.
        let header_ptr = unsafe {
            super::allocate_and_install_firmware_runtime_with_hooks::<LargeReloadState>(
                tracking_malloc,
                tracking_free,
                tracking_mutex_create,
                |slot| {
                    slot.write(LargeReloadState {
                        _pad: [0x3c; 2048],
                        generation: expected_gen as u16,
                        drops,
                    });
                },
            )
        }
        .expect("allocated split runtime");
        // 1 payload + 2 ChibiOS mutex handles + 1 tombstone header = 4 allocations.
        assert_eq!(alloc.alloc_count() - allocs_before, 4);
        assert_eq!(alloc.live_count(), expected_gen + 3);

        // Register in trusted host slot metadata using a fake state ptr for slot accounting.
        let host_header =
            super::alloc_and_register_host_runtime_header(info, header_ptr.cast::<u8>());
        // SAFETY: `host_header` stays retained in `HOST_SLOTS.headers`.
        assert!(unsafe { host_header.as_ref() }.lifecycle.finish_start(true));
        info.arg = header_ptr.as_ptr().cast();
        // SAFETY: `header_ptr` stays live until test cleanup.
        let header = unsafe { header_ptr.as_ref() };
        assert!(header.lifecycle.finish_start(true));

        let handle = header_ptr.cast::<LargeReloadState>();
        assert_eq!(
            PackageStateStore::<LargeReloadState>::with_app_data_reply_buffer(
                ExpectedState::Exact(handle),
                |_| expected_gen as u32
            ),
            Some(expected_gen as u32)
        );
        {
            let entry = header.lifecycle.enter().expect("admitted while running");
            // SAFETY: `entry` keeps payload live.
            let payload =
                unsafe { header.payload_ref::<LargeReloadState>() }.expect("payload live");
            // SAFETY: exclusively checked inside test while holding payload.
            let state_ref = unsafe { &*payload.state.get() };
            assert_eq!(state_ref.generation, expected_gen as u16);
            drop(entry);
        }

        // Simulate VESC unload: stop drains and frees payload + reply buffer + 2 mutexes,
        // leaving only the `STOPPED` tombstone header while VESC clears `stop_fun = NULL`.
        assert!(header.lifecycle.begin_stop());
        let taken = header
            .finish_stop_and_take_payload::<LargeReloadState>()
            .expect("payload reclaimed on stop");
        // SAFETY: stop drained active guards and transferred exclusive ownership.
        unsafe { drop_and_free_firmware_payload_with(taken, tracking_free) };
        // SAFETY: `host_header` stays retained in `HOST_SLOTS.headers`.
        let _ = super::finish_stop_host_header::<u8>(unsafe { host_header.as_ref() });
        info.stop_fun = None;

        assert_eq!(drops.load(Ordering::Acquire), expected_gen);
        assert_eq!(alloc.live_count(), expected_gen);
        assert_eq!(alloc.live_bytes(), expected_gen * header_block);
        header_ptr
    }

    fn assert_tombstone_inert(header_ptr: NonNull<FirmwareRuntimeHeader>) {
        // SAFETY: every tombstone stays live until cleanup.
        let header = unsafe { header_ptr.as_ref() };
        assert_eq!(header.lifecycle.load_phase(), LifecyclePhase::Stopped);
        assert!(header.payload.load(Ordering::Acquire).is_null());
        assert!(header.lifecycle.enter().is_none());
        let handle = header_ptr.cast::<LargeReloadState>();
        assert!(
            PackageStateStore::<LargeReloadState>::running_firmware_header(ExpectedState::Exact(
                handle
            ))
            .is_none()
        );
        assert!(
            PackageStateStore::<LargeReloadState>::with_app_data_reply_buffer(
                ExpectedState::Exact(handle),
                |_| ()
            )
            .is_none()
        );
    }

    struct HostSlotGuard(vescpkg_rs_sys::LibInfo);
    impl Drop for HostSlotGuard {
        fn drop(&mut self) {
            super::unregister_host_loader_slot(&self.0);
        }
    }

    #[test]
    fn repeated_reload_cycles_free_payload_and_mutexes_and_bound_tombstone_bytes() {
        static DROPS: AtomicUsize = AtomicUsize::new(0);
        DROPS.store(0, Ordering::Release);

        let header_size = core::mem::size_of::<FirmwareRuntimeHeader>();
        let header_block =
            aligned_block_size::<FirmwareRuntimeHeader>().expect("aligned header block size");
        assert!(
            header_size <= 72,
            "unexpectedly large header: {header_size}"
        );
        assert!(
            header_block < 128,
            "unexpectedly large header block: {header_block}"
        );

        let alloc = TrackingAllocatorGuard::new();
        let mut info = HostSlotGuard(vescpkg_rs_sys::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x2000,
        });
        let mut retained_tombstones = std::vec::Vec::new();

        for expected_gen in 1..=super::MAX_RETAINED_TOMBSTONE_GENERATIONS {
            retained_tombstones.push(run_reload_generation(
                &alloc,
                &mut info.0,
                expected_gen,
                header_block,
                &DROPS,
            ));
        }

        // Next in-session load into the same slot hits the bound and fails closed with zero allocs.
        let allocs_at_bound = alloc.alloc_count();
        assert_eq!(
            super::prepare_host_slot_install(&info.0),
            Err(crate::PackageStartError::ReloadTombstoneLimitReached)
        );
        assert_eq!(alloc.alloc_count(), allocs_at_bound);
        assert_eq!(
            alloc.live_count(),
            super::MAX_RETAINED_TOMBSTONE_GENERATIONS
        );
        assert_eq!(
            alloc.live_bytes(),
            super::MAX_RETAINED_TOMBSTONE_GENERATIONS * header_block
        );

        for header_ptr in &retained_tombstones {
            assert_tombstone_inert(*header_ptr);
        }

        super::unregister_host_loader_slot(&info.0);
        for header_ptr in retained_tombstones {
            // SAFETY: test cleanup frees every retained tombstone header.
            unsafe { free_test_header(header_ptr) };
        }
        assert_eq!(alloc.live_count(), 0);
    }

    #[test]
    fn host_slot_budget_tracks_slot_metadata_without_dereferencing_untrusted_arg() {
        let mut info = HostSlotGuard(vescpkg_rs_sys::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr: 0x2000,
        });
        assert_eq!(super::prepare_host_slot_install(&info.0), Ok(()));

        // Unaligned, 4-byte, and 64-byte foreign `arg` pointers left by a prior C occupant
        // must never be dereferenced during init or stop lookup.
        let unaligned = NonNull::new(core::ptr::without_provenance_mut::<c_void>(1)).unwrap();
        assert!(super::host_header_and_state_for_stop::<State>(unaligned).is_none());
        info.0.arg = unaligned.as_ptr();
        assert_eq!(super::prepare_host_slot_install(&info.0), Ok(()));

        let mut foreign_u32 = 0xdead_beef_u32;
        let foreign_u32_ptr = NonNull::from(&mut foreign_u32).cast::<c_void>();
        assert!(super::host_header_and_state_for_stop::<State>(foreign_u32_ptr).is_none());
        info.0.arg = foreign_u32_ptr.as_ptr();
        assert_eq!(super::prepare_host_slot_install(&info.0), Ok(()));

        let mut foreign_words = [0x1234_5678_u64; 8];
        let foreign_words_ptr = NonNull::from(&mut foreign_words).cast::<c_void>();
        assert!(super::host_header_and_state_for_stop::<State>(foreign_words_ptr).is_none());
        info.0.arg = foreign_words_ptr.as_ptr();
        assert_eq!(super::prepare_host_slot_install(&info.0), Ok(()));

        // Install an active host header; overwriting `stop_fun = None` without stopping it
        // still fails closed with `StateAlreadyInstalled`.
        let state = Box::into_raw(Box::new(State { value: 1 }));
        let state_ptr = NonNull::new(state).unwrap();
        let header_ptr = super::alloc_and_register_host_runtime_header(&info.0, state_ptr);
        info.0.arg = header_ptr.as_ptr().cast();
        // SAFETY: `header_ptr` stays retained in `HOST_SLOTS.headers`.
        let header = unsafe { header_ptr.as_ref() };
        assert_eq!(
            super::prepare_host_slot_install(&info.0),
            Err(crate::PackageStartError::StateAlreadyInstalled)
        );
        assert!(header.lifecycle.finish_start(true));
        assert_eq!(
            super::prepare_host_slot_install(&info.0),
            Err(crate::PackageStartError::StateAlreadyInstalled)
        );

        // Stop the header and reclaim the state box.
        assert!(header.begin_stop());
        let taken = super::finish_stop_host_header::<State>(header).expect("stopped state");
        assert_eq!(taken, state_ptr);
        // SAFETY: `taken` was allocated via `Box::into_raw` above.
        drop(unsafe { Box::from_raw(taken.as_ptr()) });

        // Simulate a replacement C package that sets `info.arg = NULL` or a 4-byte ptr
        // and clears `info.stop_fun = None`: the host slot budget MUST NOT reset.
        info.0.arg = core::ptr::null_mut();
        assert_eq!(super::prepare_host_slot_install(&info.0), Ok(()));
        info.0.arg = foreign_u32_ptr.as_ptr();
        assert_eq!(super::prepare_host_slot_install(&info.0), Ok(()));

        for _ in 2..=super::MAX_RETAINED_TOMBSTONE_GENERATIONS {
            assert_eq!(super::prepare_host_slot_install(&info.0), Ok(()));
            let s = NonNull::new(Box::into_raw(Box::new(State { value: 2 }))).unwrap();
            let h = super::alloc_and_register_host_runtime_header(&info.0, s);
            // SAFETY: `h` stays retained in `HOST_SLOTS.headers`.
            let h_ref = unsafe { h.as_ref() };
            assert!(h_ref.lifecycle.finish_start(true));
            assert!(h_ref.begin_stop());
            let taken = super::finish_stop_host_header::<State>(h_ref).expect("stopped state");
            // SAFETY: `taken` was allocated via `Box::into_raw` above.
            drop(unsafe { Box::from_raw(taken.as_ptr()) });
            // Replacement C package clears `arg = NULL`.
            info.0.arg = core::ptr::null_mut();
        }

        assert_eq!(
            super::prepare_host_slot_install(&info.0),
            Err(crate::PackageStartError::ReloadTombstoneLimitReached)
        );
        super::unregister_host_loader_slot(&info.0);
        assert_eq!(super::prepare_host_slot_install(&info.0), Ok(()));
        super::unregister_host_loader_slot(&info.0);
    }
}
