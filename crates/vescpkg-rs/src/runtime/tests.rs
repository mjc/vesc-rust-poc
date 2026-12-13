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
        crate::thread::ThreadHandle::from_firmware(core::ptr::from_mut(&mut second_token).cast())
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
    assert_eq!(
        runtime.update_callback(state_ptr, super::CallbackSlot::AppData, true),
        Some(false)
    );
    assert_eq!(
        runtime.update_callback(state_ptr, super::CallbackSlot::Imu, true),
        Some(false)
    );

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
    assert_eq!(
        runtime.update_callback(foreign_id, super::CallbackSlot::AppData, true),
        None
    );
    runtime.take_callbacks(foreign_id);
    assert_eq!(
        runtime.update_callback(installed_id, super::CallbackSlot::AppData, true),
        Some(false)
    );
    assert_eq!(
        runtime.update_callback(installed_id, super::CallbackSlot::AppData, true),
        Some(true)
    );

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
    let host_header = super::alloc_and_register_host_runtime_header(info, header_ptr.cast::<u8>());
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
        let payload = unsafe { header.payload_ref::<LargeReloadState>() }.expect("payload live");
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
