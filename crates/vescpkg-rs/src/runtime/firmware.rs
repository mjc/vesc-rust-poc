#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
use core::any::TypeId;
#[cfg(any(test, target_arch = "arm"))]
use core::cell::UnsafeCell;
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
use core::ptr::NonNull;
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU8, AtomicU16, AtomicU32, Ordering};

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
use super::RuntimeLifecycle;
#[cfg(all(test, not(target_arch = "arm")))]
use super::mutex::test_mutex_hooks;
#[cfg(target_arch = "arm")]
use super::{
    CallbackRegistrations, FirmwareLifecycleEntry,
    mutex::{HeaderEntryStateLockGuard, HeaderStateLockGuard},
};
#[cfg(any(test, target_arch = "arm"))]
use super::{callbacks::RuntimePayloadMeta, mutex::RuntimeMutex};

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(super) const RUNTIME_MAGIC: u32 = 0x5652_5354;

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
    pub(crate) command_reply_state: AtomicU16,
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
    pub(crate) shutdown_inhibit_live: AtomicBool,
    pub(crate) audio_sample_table_lease: AtomicBool,
}

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
impl CallbackFlags {
    pub(crate) const fn new() -> Self {
        Self {
            can_sid_registered: AtomicBool::new(false),
            can_eid_registered: AtomicBool::new(false),
            can_sid_active: AtomicBool::new(false),
            can_eid_active: AtomicBool::new(false),
            command_reply_state: AtomicU16::new(0),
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
            shutdown_inhibit_live: AtomicBool::new(false),
            audio_sample_table_lease: AtomicBool::new(false),
        }
    }

    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) fn disable_all(&self) {
        self.can_sid_active.store(false, Ordering::Release);
        self.can_eid_active.store(false, Ordering::Release);
        self.command_reply_state.fetch_and(!1, Ordering::Release);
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
/// and `ChibiOS` mutex handles) lives in `FirmwareRuntimePayload<T>`, which is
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
    pub(super) magic: u32,
    pub(super) state_type: TypeId,
    pub(super) lifecycle: RuntimeLifecycle,
    pub(super) payload: AtomicPtr<core::ffi::c_void>,
    pub(super) gpio_leases: AtomicU32,
    #[cfg_attr(
        not(all(not(test), target_arch = "arm", feature = "alloc")),
        allow(
            dead_code,
            reason = "ws2812 leases are only read on ARM builds with the alloc feature"
        )
    )]
    pub(super) ws2812_leases: AtomicU8,
    pub(super) data_recorder_claimed: AtomicBool,
    pub(super) callback_flags: CallbackFlags,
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
    pub(super) meta: RuntimePayloadMeta,
    pub(super) app_data_reply_buffer_lock: RuntimeMutex,
    pub(super) app_data_reply_buffer: UnsafeCell<crate::firmware::AppDataReplyBuffer>,
    pub(super) state: UnsafeCell<T>,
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
pub(super) unsafe fn aligned_block_raw<U>(aligned: NonNull<U>) -> *mut core::ffi::c_void {
    let backlink = aligned
        .as_ptr()
        .cast::<*mut core::ffi::c_void>()
        .wrapping_sub(1);
    // SAFETY: `aligned_block_ptr` initialized `backlink` within the same block.
    unsafe { backlink.read() }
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
        RuntimePayloadMeta::init_in_place(&raw mut (*payload).meta);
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
pub(super) unsafe fn allocate_and_install_firmware_runtime_with_hooks<T: 'static>(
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
/// `payload` must come from [`super::PackageStateStore::finish_stop_and_take_payload`]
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
pub(super) unsafe fn firmware_runtime_header_from_untyped(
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
pub(super) unsafe fn firmware_runtime_header_from_handle<T: 'static>(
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

    /// Borrow the typed payload while the caller holds a live [`super::LifecycleEntry`]
    /// or exclusive stop ownership before `payload` is cleared.
    ///
    /// # Safety
    ///
    /// `T` must match `self.state_type`, and the caller must ensure `payload`
    /// cannot be freed for the returned borrow's lifetime (e.g., by holding a
    /// `LifecycleEntry` or executing inside `stop` prior to `finish_stop`).
    #[cfg(any(test, target_arch = "arm"))]
    pub(super) unsafe fn payload_ref<T: 'static>(&self) -> Option<&FirmwareRuntimePayload<T>> {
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
    pub(super) unsafe fn payload_meta(&self) -> Option<&RuntimePayloadMeta> {
        let ptr = NonNull::new(self.payload.load(Ordering::Acquire))?;
        // SAFETY: `FirmwareRuntimePayload<T>` is `#[repr(C)]` with `meta` at
        // offset 0 and alignment >= `align_of::<RuntimePayloadMeta>()`.
        Some(unsafe { ptr.cast::<RuntimePayloadMeta>().as_ref() })
    }

    #[cfg(target_arch = "arm")]
    #[inline(never)]
    pub(super) unsafe fn acquire_session_state_lock(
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
    pub(super) fn acquire_state_lock(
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
    pub(super) fn finish_stop_and_take_payload<T: 'static>(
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
pub(crate) struct RuntimeProbeGuard<'a> {
    probe: &'a super::callbacks::RuntimeProbeState,
    entry: Option<super::LifecycleEntry<'a>>,
}

#[cfg(all(not(test), target_arch = "arm"))]
impl core::ops::Deref for RuntimeProbeGuard<'_> {
    type Target = super::callbacks::RuntimeProbeState;

    fn deref(&self) -> &Self::Target {
        self.probe
    }
}

#[cfg(all(not(test), target_arch = "arm"))]
impl Drop for RuntimeProbeGuard<'_> {
    #[inline(never)]
    fn drop(&mut self) {
        self.entry.take();
    }
}

#[cfg(all(not(test), target_arch = "arm"))]
#[inline(never)]
pub(crate) fn enter_runtime_probe() -> Option<RuntimeProbeGuard<'static>> {
    let header = current_firmware_header()?;
    let entry = header.lifecycle.enter()?;
    // SAFETY: `entry` keeps `FirmwareRuntimePayload` live for the guard's lifetime.
    let meta = unsafe { header.payload_meta()? };
    Some(RuntimeProbeGuard {
        probe: &meta.probe,
        entry: Some(entry),
    })
}

#[cfg(not(target_arch = "arm"))]
static HOST_RUNTIME_PROBE: super::callbacks::RuntimeProbeState =
    super::callbacks::RuntimeProbeState::new();

#[cfg(not(target_arch = "arm"))]
#[allow(
    clippy::unnecessary_wraps,
    reason = "ARM resolves Option dynamically from RuntimePayloadMeta"
)]
pub(crate) fn enter_runtime_probe() -> Option<&'static super::callbacks::RuntimeProbeState> {
    Some(&HOST_RUNTIME_PROBE)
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
pub(super) unsafe fn update_firmware_callbacks(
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
