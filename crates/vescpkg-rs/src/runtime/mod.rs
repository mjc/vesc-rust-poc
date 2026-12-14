//! Package state shared by startup and firmware callbacks.

use core::cell::UnsafeCell;
use core::marker::PhantomData;
use core::ptr::NonNull;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::AtomicPtr;
#[cfg(target_arch = "arm")]
use core::sync::atomic::AtomicU32;
use core::sync::atomic::{AtomicU8, AtomicUsize, Ordering};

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

mod callbacks;
mod firmware;
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
mod host;
mod mutex;
#[cfg(test)]
mod tests;

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) use callbacks::CallbackRegistrations;
#[cfg(not(target_arch = "arm"))]
use callbacks::RuntimePayloadMeta;
#[cfg(all(not(target_arch = "arm"), feature = "test-support", not(test)))]
pub(crate) use callbacks::disable_callback_dispatch;
#[cfg(target_arch = "arm")]
pub(crate) use callbacks::release_callback_registrations;
pub(crate) use callbacks::{
    CallbackRecorder, ProbePatternSlot, RuntimeProbeState, claim_app_data_registration,
    claim_custom_config_registration, release_app_data_registration,
    release_custom_config_registration,
};

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
#[cfg_attr(
    not(target_arch = "arm"),
    allow(unused_imports, reason = "re-exported for ARM and host tests")
)]
pub(crate) use firmware::CallbackFlags;
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) use firmware::FirmwareRuntimeHeader;
#[cfg(all(test, not(target_arch = "arm")))]
use firmware::allocate_and_install_firmware_runtime_with_hooks;
#[cfg(all(not(test), target_arch = "arm", feature = "alloc"))]
pub(crate) use firmware::current_ws2812_leases;
#[cfg(not(target_arch = "arm"))]
pub(crate) use firmware::enter_runtime_probe;
#[cfg(target_arch = "arm")]
use firmware::firmware_runtime_header_from_untyped;
#[cfg(target_arch = "arm")]
use firmware::update_firmware_callbacks;
#[cfg(any(test, target_arch = "arm"))]
use firmware::{FirmwareRuntimePayload, firmware_runtime_header_from_handle};
#[cfg(test)]
use firmware::{
    aligned_block_raw, aligned_block_size, allocate_and_install_firmware_runtime_with,
    drop_and_free_firmware_payload_with,
};
#[cfg(target_arch = "arm")]
pub(crate) use firmware::{
    allocate_and_install_firmware_runtime, disable_firmware_runtime_callback_dispatch,
    drop_and_free_firmware_payload, firmware_runtime_gpio_leases,
    firmware_runtime_untyped_data_recorder_claimed, firmware_runtime_untyped_gpio_leases,
    reset_firmware_runtime_gpio_leases,
};
#[cfg(all(not(test), target_arch = "arm"))]
pub(crate) use firmware::{
    current_callback_flags, current_gpio_leases, current_native_image, enter_runtime_probe,
};
#[cfg(target_arch = "arm")]
use mutex::HeaderEntryStateLockGuard;

#[cfg(all(not(target_arch = "arm"), test))]
pub(crate) use host::probe_live_host_header_for_tests;
#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) use host::{
    alloc_and_register_host_runtime_header, finish_stop_host_header,
    host_header_and_state_for_stop, prepare_host_slot_install, unregister_host_loader_slot,
};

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
/// each [`PackageStateSession::with_state`] or
/// [`PackageStateSession::with_state_mut`] call independently acquires and
/// releases the state lock.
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
