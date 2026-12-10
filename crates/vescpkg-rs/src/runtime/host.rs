use core::any::TypeId;
use core::cell::UnsafeCell;
use core::ptr::NonNull;
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU8, AtomicU32, Ordering};

use super::firmware::{CallbackFlags, FirmwareRuntimeHeader, RUNTIME_MAGIC};
use super::mutex::RuntimeMutex;
use super::{LifecyclePhase, MAX_RETAINED_TOMBSTONE_GENERATIONS, RuntimeLifecycle};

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
