//! Firmware allocator support for VESC native packages.
//!
//! With the `alloc` feature enabled, package crates may install
//! [`VescAllocator`] as their package-local `#[global_allocator]` and then use
//! Rust `alloc` collections such as `Vec`, `Box`, and `String`. The adapter
//! over-allocates and stores the original firmware pointer before the aligned
//! user pointer so Rust allocation layouts can request alignments larger than
//! the firmware `malloc` API exposes directly. Out-of-memory is reported by
//! returning null from `GlobalAlloc::alloc`; `alloc` collection methods that
//! panic or abort on allocation failure keep their normal behavior, while
//! `try_reserve` reports the failure to the package.

#[cfg(feature = "alloc")]
use core::alloc::{GlobalAlloc, Layout};
#[cfg(feature = "alloc")]
use core::ffi::c_void;
#[cfg(feature = "alloc")]
use core::mem::{ManuallyDrop, MaybeUninit, size_of};
#[cfg(feature = "alloc")]
use core::ops::{Deref, DerefMut};
#[cfg(feature = "alloc")]
use core::ptr;
#[cfg(feature = "alloc")]
use core::ptr::NonNull;
#[cfg(feature = "alloc")]
use core::sync::atomic::{AtomicUsize, Ordering, fence};
#[cfg(feature = "alloc")]
use rust_alloc::alloc::{alloc, alloc_zeroed, dealloc};

#[cfg(feature = "alloc")]
const HEADER_BYTES: usize = size_of::<*mut c_void>();
#[cfg(feature = "alloc")]
const HEADER_ALIGN: usize = core::mem::align_of::<*mut c_void>();

#[cfg(feature = "alloc")]
#[derive(Debug, Clone, Copy)]
struct AllocationHeader;

#[cfg(feature = "alloc")]
impl AllocationHeader {
    fn request_bytes(layout: Layout) -> Result<usize, AllocationSizeOverflow> {
        let align = effective_align(layout.align());
        layout
            .size()
            .checked_add(HEADER_BYTES)
            .and_then(|bytes| bytes.checked_add(align.saturating_sub(1)))
            .ok_or(AllocationSizeOverflow)
    }

    unsafe fn write_before(user: NonNull<u8>, original: NonNull<u8>) {
        let original = original.as_ptr().cast::<c_void>();
        let header = user.as_ptr().wrapping_sub(HEADER_BYTES);
        // SAFETY: `aligned_user_ptr` reserves `HEADER_BYTES` immediately before
        // `user`; the source is a live pointer value and the regions do not overlap.
        unsafe {
            ptr::copy_nonoverlapping((&raw const original).cast::<u8>(), header, HEADER_BYTES);
        };
    }

    unsafe fn read_before(user: NonNull<u8>) -> *mut c_void {
        let mut original = ptr::null_mut::<c_void>();
        let header = user.as_ptr().wrapping_sub(HEADER_BYTES);
        // SAFETY: `user` came from `aligned_user_ptr`, which initialized this
        // header, and `original` has space for exactly `HEADER_BYTES`.
        unsafe { ptr::copy_nonoverlapping(header, (&raw mut original).cast::<u8>(), HEADER_BYTES) };
        original
    }
}

/// VESC firmware allocator adapter for package-local Rust `alloc` use.
///
/// Install this type with `#[global_allocator]` in a package crate that
/// intentionally enables `vescpkg-rs/alloc` and wants `alloc` collections to
/// consume firmware heap.
///
/// ```ignore
/// use vescpkg_rs::VescAllocator;
///
/// #[global_allocator]
/// static ALLOCATOR: VescAllocator = VescAllocator;
/// ```
#[cfg(feature = "alloc")]
#[derive(Debug, Clone, Copy, Default)]
pub struct VescAllocator;

/// A fallibly allocated single value with normal shared, mutable, and drop semantics.
#[cfg(feature = "alloc")]
#[derive(Debug)]
pub struct FallibleBox<T> {
    pointer: NonNull<T>,
}

// SAFETY: this is the same exclusive ownership contract as `Box<T>`.
#[cfg(feature = "alloc")]
unsafe impl<T: Send> Send for FallibleBox<T> {}

// SAFETY: shared references may cross threads exactly when `T` permits it.
#[cfg(feature = "alloc")]
unsafe impl<T: Sync> Sync for FallibleBox<T> {}

#[cfg(feature = "alloc")]
impl<T> FallibleBox<T> {
    /// Allocate and initialize one value, returning it on allocation failure.
    ///
    /// # Errors
    ///
    /// Returns the original value when the global allocator cannot reserve its slot.
    pub fn try_new(value: T) -> Result<Self, T> {
        let Some(mut uninit) = Self::try_new_uninit() else {
            return Err(value);
        };
        uninit.write(value);
        // SAFETY: `uninit.write(value)` initialized the slot completely.
        Ok(unsafe { uninit.assume_init() })
    }

    /// Allocate an uninitialized heap slot without staging `T` on the stack first.
    ///
    /// Returns `None` when the global allocator cannot reserve memory for `T`.
    #[must_use]
    pub fn try_new_uninit() -> Option<FallibleBox<MaybeUninit<T>>> {
        let layout = Layout::new::<MaybeUninit<T>>();
        let pointer: NonNull<MaybeUninit<T>> = if layout.size() == 0 {
            NonNull::dangling()
        } else {
            // SAFETY: `layout` is non-zero and valid for one `MaybeUninit<T>`.
            NonNull::new(unsafe { alloc(layout) })?.cast()
        };
        Some(FallibleBox { pointer })
    }

    /// Allocate a zero-initialized heap slot without staging `T` on the stack first.
    ///
    /// Returns `None` when the global allocator cannot reserve memory for `T`.
    #[must_use]
    pub fn try_new_zeroed() -> Option<FallibleBox<MaybeUninit<T>>> {
        let layout = Layout::new::<MaybeUninit<T>>();
        let pointer: NonNull<MaybeUninit<T>> = if layout.size() == 0 {
            NonNull::dangling()
        } else {
            // SAFETY: `layout` is non-zero and valid for one `MaybeUninit<T>`.
            NonNull::new(unsafe { alloc_zeroed(layout) })?.cast()
        };
        Some(FallibleBox { pointer })
    }

    /// Allocate a heap slot and populate it using `init`.
    ///
    /// Returns `None` when the global allocator cannot reserve memory for `T`.
    pub fn try_init_with(init: impl FnOnce() -> T) -> Option<Self> {
        let mut uninit = Self::try_new_uninit()?;
        uninit.write(init());
        // SAFETY: `uninit.write(...)` initialized the slot completely.
        Some(unsafe { uninit.assume_init() })
    }
}

#[cfg(feature = "alloc")]
impl<T> FallibleBox<MaybeUninit<T>> {
    /// Convert an initialized slot into an owned [`FallibleBox<T>`].
    ///
    /// # Safety
    ///
    /// The caller must have fully initialized the value stored in this box
    /// before calling `assume_init`.
    #[must_use]
    pub unsafe fn assume_init(self) -> FallibleBox<T> {
        let this = ManuallyDrop::new(self);
        let pointer: NonNull<T> = this.pointer.cast();
        FallibleBox { pointer }
    }
}

#[cfg(feature = "alloc")]
impl<T> Deref for FallibleBox<T> {
    type Target = T;

    fn deref(&self) -> &Self::Target {
        // SAFETY: construction initializes this exclusively owned slot, and it
        // remains allocated until `Drop` after all borrows have ended.
        unsafe { self.pointer.as_ref() }
    }
}

#[cfg(feature = "alloc")]
impl<T> DerefMut for FallibleBox<T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        // SAFETY: `&mut self` proves exclusive access to the initialized slot.
        unsafe { self.pointer.as_mut() }
    }
}

#[cfg(feature = "alloc")]
impl<T: PartialEq> PartialEq for FallibleBox<T> {
    fn eq(&self, other: &Self) -> bool {
        **self == **other
    }
}

#[cfg(feature = "alloc")]
impl<T: Eq> Eq for FallibleBox<T> {}

#[cfg(feature = "alloc")]
impl<T> Drop for FallibleBox<T> {
    fn drop(&mut self) {
        // SAFETY: this owner initialized the value exactly once and has not
        // moved or dropped it since, so its destructor must run exactly once.
        unsafe { ptr::drop_in_place(self.pointer.as_ptr()) };
        deallocate_value(self.pointer);
    }
}

#[cfg(feature = "alloc")]
struct ArcInner<T> {
    strong: AtomicUsize,
    value: T,
}

/// A fallibly allocated thread-safe reference-counted pointer with no OOM panic path.
#[cfg(feature = "alloc")]
#[derive(Debug)]
pub struct FallibleArc<T> {
    pointer: NonNull<ArcInner<T>>,
}

// SAFETY: shared ownership can move between threads when the value is Send and Sync.
#[cfg(feature = "alloc")]
unsafe impl<T: Send + Sync> Send for FallibleArc<T> {}

// SAFETY: the value is only exposed through shared references and is Sync.
#[cfg(feature = "alloc")]
unsafe impl<T: Send + Sync> Sync for FallibleArc<T> {}

#[cfg(feature = "alloc")]
impl<T> FallibleArc<T> {
    /// Allocate and initialize one shared value, returning it on allocation failure.
    ///
    /// # Errors
    ///
    /// Returns the original value when the global allocator cannot reserve memory.
    pub fn try_new(value: T) -> Result<Self, T> {
        let layout = Layout::new::<ArcInner<T>>();
        // ArcInner is non-zero-sized because it contains AtomicUsize.
        // SAFETY: `layout` is valid for one ArcInner<T> allocation.
        let Some(pointer) = NonNull::new(unsafe { alloc(layout) }.cast::<ArcInner<T>>()) else {
            return Err(value);
        };
        // SAFETY: pointer is a fresh allocation for one ArcInner<T> with this layout.
        unsafe {
            pointer.as_ptr().write(ArcInner {
                strong: AtomicUsize::new(1),
                value,
            });
        };
        Ok(Self { pointer })
    }

    /// Try to create another shared owner, returning `None` if the count is saturated.
    #[must_use]
    pub fn try_clone(&self) -> Option<Self> {
        // SAFETY: `self` owns a live strong reference to this allocation.
        let strong = unsafe { &self.pointer.as_ref().strong };
        let limit = usize::try_from(isize::MAX).unwrap_or(usize::MAX / 2);
        let mut current = strong.load(Ordering::Relaxed);
        loop {
            if current >= limit {
                return None;
            }
            match strong.compare_exchange_weak(
                current,
                current + 1,
                Ordering::Relaxed,
                Ordering::Relaxed,
            ) {
                Ok(_) => {
                    return Some(Self {
                        pointer: self.pointer,
                    });
                }
                Err(actual) => current = actual,
            }
        }
    }

    /// Return the number of live shared owners.
    #[must_use]
    pub fn strong_count(&self) -> usize {
        // SAFETY: `self` owns a live strong reference to this allocation.
        unsafe { self.pointer.as_ref().strong.load(Ordering::Acquire) }
    }
}

#[cfg(feature = "alloc")]
impl<T> Deref for FallibleArc<T> {
    type Target = T;

    fn deref(&self) -> &Self::Target {
        // SAFETY: a live strong reference keeps ArcInner allocated and immutable.
        unsafe { &self.pointer.as_ref().value }
    }
}

#[cfg(feature = "alloc")]
impl<T: PartialEq> PartialEq for FallibleArc<T> {
    fn eq(&self, other: &Self) -> bool {
        **self == **other
    }
}

#[cfg(feature = "alloc")]
impl<T: Eq> Eq for FallibleArc<T> {}

#[cfg(feature = "alloc")]
impl<T> Drop for FallibleArc<T> {
    fn drop(&mut self) {
        // SAFETY: `self` owns a live strong reference to this allocation.
        if unsafe { self.pointer.as_ref() }
            .strong
            .fetch_sub(1, Ordering::Release)
            != 1
        {
            return;
        }
        fence(Ordering::Acquire);
        // SAFETY: this was the final strong owner, so the value is dropped once.
        unsafe { ptr::drop_in_place(self.pointer.as_ptr()) };
        deallocate_value(self.pointer);
    }
}

#[cfg(feature = "alloc")]
fn deallocate_value<T>(pointer: NonNull<T>) {
    let layout = Layout::new::<T>();
    if layout.size() != 0 {
        // SAFETY: `pointer` came from the global allocator with exactly
        // `Layout::new::<T>()` and the owning wrapper calls this only once.
        unsafe { dealloc(pointer.cast().as_ptr(), layout) };
    }
}

#[cfg(feature = "alloc")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct AllocationSizeOverflow;

#[cfg(all(feature = "alloc", not(test)))]
unsafe fn firmware_malloc(bytes: usize) -> *mut c_void {
    // SAFETY: the caller invokes this only while the firmware `VESC_IF` table
    // is live; `malloc` returns null or a firmware-heap block of `bytes`.
    unsafe { crate::ffi::malloc(bytes) }
}

#[cfg(all(feature = "alloc", not(test)))]
unsafe fn firmware_free(ptr: *mut c_void) {
    // SAFETY: the caller guarantees `ptr` is null or an unfreed block returned
    // by `firmware_malloc`.
    unsafe { crate::ffi::free(ptr) };
}

#[cfg(all(feature = "alloc", test))]
unsafe fn firmware_malloc(bytes: usize) -> *mut c_void {
    // SAFETY: test callers activate the thread-local mock heap before exercising
    // `VescAllocator` directly.
    unsafe { test_heap::malloc(bytes) }
}

#[cfg(all(feature = "alloc", test))]
unsafe fn firmware_free(ptr: *mut c_void) {
    // SAFETY: `ptr` came from `firmware_malloc` in the active mock heap or is null.
    unsafe { test_heap::free(ptr) }
}

#[cfg(feature = "alloc")]
// SAFETY: every returned pointer comes from the VESC allocator, satisfies the
// requested layout, and retains its original firmware pointer for deallocation.
// `alloc_zeroed` and `realloc` rely on `GlobalAlloc`'s standard defaults.
unsafe impl GlobalAlloc for VescAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        match AllocationHeader::request_bytes(layout) {
            Ok(request) => {
                // SAFETY: `request` is the byte count computed for `layout` plus
                // alignment padding and the stored header pointer.
                let raw = unsafe { firmware_malloc(request) }.cast::<u8>();
                let Some(user) = aligned_user_ptr(raw, layout.align()) else {
                    if !raw.is_null() {
                        // SAFETY: `raw` is a non-null pointer just returned by
                        // `firmware_malloc` and has not been exposed to callers.
                        unsafe { firmware_free(raw.cast()) };
                    }
                    return ptr::null_mut();
                };
                user.as_ptr()
            }
            Err(AllocationSizeOverflow) => ptr::null_mut(),
        }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, _layout: Layout) {
        if ptr.is_null() {
            return;
        }

        // SAFETY: the null case returned above, so `ptr` is non-null.
        let user = unsafe { NonNull::new_unchecked(ptr) };
        // SAFETY: `GlobalAlloc::dealloc` requires `ptr` to have been returned by
        // this allocator, which means `aligned_user_ptr` initialized its header.
        let original = unsafe { AllocationHeader::read_before(user) };
        // SAFETY: `original` is the firmware pointer stored when `ptr` was allocated.
        unsafe { firmware_free(original) };
    }
}

#[cfg(feature = "alloc")]
fn aligned_user_ptr(raw: *mut u8, align: usize) -> Option<NonNull<u8>> {
    let raw = NonNull::new(raw)?;
    let align = effective_align(align);
    let start = raw.as_ptr().wrapping_add(HEADER_BYTES);
    let offset = start.align_offset(align);
    if offset == usize::MAX {
        return None;
    }
    let user = NonNull::new(start.wrapping_add(offset))?;

    // SAFETY: the request reserved the header plus alignment padding before
    // `user`, and both pointers belong to the same live firmware allocation.
    unsafe { AllocationHeader::write_before(user, raw) };

    Some(user)
}

#[cfg(feature = "alloc")]
const fn effective_align(requested: usize) -> usize {
    if requested > HEADER_ALIGN {
        requested
    } else {
        HEADER_ALIGN
    }
}

#[cfg(all(test, feature = "alloc"))]
unsafe fn stored_original_ptr(user: NonNull<u8>) -> *mut c_void {
    // SAFETY: tests pass a pointer returned by `aligned_user_ptr`.
    unsafe { AllocationHeader::read_before(user) }
}

#[cfg(all(test, feature = "alloc"))]
pub(crate) mod test_heap {
    use core::alloc::Layout;
    use core::cell::RefCell;
    use core::ffi::c_void;
    use core::ptr;
    use std::collections::BTreeMap;

    struct MockHeapState {
        live: BTreeMap<usize, Layout>,
        fail_next_alloc: bool,
        alloc_calls: usize,
        free_calls: usize,
        fill_byte: u8,
    }

    std::thread_local! {
        static MOCK_HEAP: RefCell<Option<MockHeapState>> = const { RefCell::new(None) };
    }

    pub(crate) struct MockHeapGuard;

    #[expect(
        clippy::unused_self,
        reason = "methods require an active MockHeapGuard witness"
    )]
    impl MockHeapGuard {
        pub(crate) fn new(fill_byte: u8) -> Self {
            MOCK_HEAP.with(|cell| {
                assert!(
                    cell.borrow().is_none(),
                    "nested mock firmware heap is not supported"
                );
                *cell.borrow_mut() = Some(MockHeapState {
                    live: BTreeMap::new(),
                    fail_next_alloc: false,
                    alloc_calls: 0,
                    free_calls: 0,
                    fill_byte,
                });
            });
            Self
        }

        pub(crate) fn fail_next_alloc(&self) {
            MOCK_HEAP.with(|cell| {
                cell.borrow_mut()
                    .as_mut()
                    .expect("mock heap active")
                    .fail_next_alloc = true;
            });
        }

        pub(crate) fn alloc_calls(&self) -> usize {
            MOCK_HEAP.with(|cell| {
                cell.borrow()
                    .as_ref()
                    .expect("mock heap active")
                    .alloc_calls
            })
        }

        pub(crate) fn live_count(&self) -> usize {
            MOCK_HEAP.with(|cell| cell.borrow().as_ref().expect("mock heap active").live.len())
        }
    }

    impl Drop for MockHeapGuard {
        fn drop(&mut self) {
            let state = MOCK_HEAP.with(|cell| cell.borrow_mut().take());
            if let Some(state) = state {
                for (addr, layout) in state.live {
                    let ptr = ptr::with_exposed_provenance_mut::<u8>(addr);
                    // SAFETY: every address in `live` was allocated with `layout`
                    // by `std::alloc::alloc` and has not yet been deallocated.
                    unsafe { std::alloc::dealloc(ptr, layout) };
                }
            }
        }
    }

    pub(super) unsafe fn malloc(bytes: usize) -> *mut c_void {
        MOCK_HEAP.with(|cell| {
            let mut borrow = cell.borrow_mut();
            let state = borrow.as_mut().expect("mock firmware heap must be active");
            state.alloc_calls += 1;
            if state.fail_next_alloc || bytes == 0 {
                state.fail_next_alloc = false;
                return ptr::null_mut();
            }
            let Ok(layout) = Layout::from_size_align(bytes, 1) else {
                return ptr::null_mut();
            };
            // SAFETY: `bytes > 0` and `layout` is valid.
            let raw = unsafe { std::alloc::alloc(layout) };
            if raw.is_null() {
                return ptr::null_mut();
            }
            // SAFETY: `raw` is a fresh allocation of `bytes` writable bytes.
            unsafe { ptr::write_bytes(raw, state.fill_byte, bytes) };
            let addr = raw.expose_provenance();
            state.live.insert(addr, layout);
            raw.cast()
        })
    }

    pub(super) unsafe fn free(pointer: *mut c_void) {
        if pointer.is_null() {
            return;
        }
        MOCK_HEAP.with(|cell| {
            let mut borrow = cell.borrow_mut();
            let state = borrow.as_mut().expect("mock firmware heap must be active");
            state.free_calls += 1;
            let addr = pointer.addr();
            let layout = state
                .live
                .remove(&addr)
                .expect("free called on unknown or already-freed pointer");
            // SAFETY: `pointer` matches the allocation recorded for `layout`.
            unsafe { std::alloc::dealloc(pointer.cast::<u8>(), layout) };
        });
    }
}

#[cfg(test)]
mod tests {
    #[cfg(feature = "alloc")]
    use super::{
        AllocationHeader, FallibleBox, HEADER_ALIGN, HEADER_BYTES, VescAllocator, aligned_user_ptr,
        stored_original_ptr, test_heap::MockHeapGuard,
    };
    #[cfg(feature = "alloc")]
    use core::alloc::{GlobalAlloc, Layout};
    #[cfg(feature = "alloc")]
    #[test]
    fn fallible_arc_shares_and_drops_once() {
        use std::sync::{
            Arc,
            atomic::{AtomicUsize, Ordering},
        };

        #[derive(Debug)]
        struct DropCounter(Arc<AtomicUsize>);
        impl Drop for DropCounter {
            fn drop(&mut self) {
                self.0.fetch_add(1, Ordering::Relaxed);
            }
        }

        let drops = Arc::new(AtomicUsize::new(0));
        let first = super::FallibleArc::try_new(DropCounter(Arc::clone(&drops))).expect("allocate");
        assert_eq!(first.strong_count(), 1);
        let second = first.try_clone().expect("clone");
        assert_eq!(first.strong_count(), 2);
        drop(first);
        assert_eq!(second.strong_count(), 1);
        assert_eq!(drops.load(Ordering::Relaxed), 0);
        drop(second);
        assert_eq!(drops.load(Ordering::Relaxed), 1);
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn fallible_arc_is_send_and_sync_for_send_sync_inner() {
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<super::FallibleArc<u32>>();
    }
    #[cfg(feature = "alloc")]
    #[test]
    fn allocation_request_includes_alignment_and_header_space() {
        let layout = Layout::from_size_align(7, 32).expect("valid layout");

        assert_eq!(
            AllocationHeader::request_bytes(layout),
            Ok(7 + HEADER_BYTES + 31)
        );
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn allocation_request_keeps_pointer_alignment_for_low_alignment_layouts() {
        let layout = Layout::from_size_align(1, 1).expect("valid layout");

        assert_eq!(
            AllocationHeader::request_bytes(layout),
            Ok(1 + HEADER_BYTES + HEADER_ALIGN - 1)
        );
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn aligned_user_ptr_returns_requested_alignment_and_preserves_original_pointer() {
        let mut backing = [0_u8; 128];
        let raw = backing.as_mut_ptr();
        let user = aligned_user_ptr(raw, 64).expect("aligned pointer");

        assert_eq!(user.as_ptr().addr() % 64, 0);
        // SAFETY: `user` was returned by `aligned_user_ptr` inside `backing`.
        assert_eq!(unsafe { stored_original_ptr(user) }, raw.cast());
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn aligned_user_ptr_aligns_unaligned_firmware_pointer_without_losing_original() {
        let mut backing = [0_u8; 128];
        let raw = backing.as_mut_ptr().wrapping_add(1);
        let user = aligned_user_ptr(raw, 16).expect("aligned pointer");

        assert_eq!(user.as_ptr().addr() % 16, 0);
        // SAFETY: `user` was returned by `aligned_user_ptr` inside `backing`.
        assert_eq!(unsafe { stored_original_ptr(user) }, raw.cast());
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn aligned_user_ptr_preserves_original_pointer_for_low_alignment_layouts() {
        let mut backing = [0_u8; 128];
        let raw = backing.as_mut_ptr();
        let user = aligned_user_ptr(raw, 1).expect("aligned pointer");

        // SAFETY: `user` was returned by `aligned_user_ptr` inside `backing`.
        assert_eq!(unsafe { stored_original_ptr(user) }, raw.cast());
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn aligned_user_ptr_maps_null_firmware_allocation_to_none() {
        assert_eq!(aligned_user_ptr(core::ptr::null_mut(), 4), None);
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn vesc_allocator_alloc_zeroed_clears_firmware_bytes_and_preserves_alignment() {
        let heap = MockHeapGuard::new(0xaa);
        let layout = Layout::from_size_align(24, 32).expect("valid layout");

        // SAFETY: `MockHeapGuard` is active and `layout` has non-zero size.
        let ptr = unsafe { VescAllocator.alloc_zeroed(layout) };
        assert!(!ptr.is_null());
        assert_eq!(ptr.addr() % 32, 0);
        // SAFETY: `ptr` was allocated and zeroed for `layout.size()` bytes above.
        let bytes = unsafe { core::slice::from_raw_parts(ptr, layout.size()) };
        assert_eq!(bytes, &[0_u8; 24]);

        // SAFETY: `ptr` was allocated by `VescAllocator` with `layout`.
        unsafe { VescAllocator.dealloc(ptr, layout) };
        assert_eq!(heap.live_count(), 0);
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn vesc_allocator_realloc_grows_shrinks_and_preserves_original_on_oom() {
        let heap = MockHeapGuard::new(0xcc);
        let initial_layout = Layout::from_size_align(8, 16).expect("valid layout");

        // SAFETY: `MockHeapGuard` is active and `initial_layout` has non-zero size.
        let ptr = unsafe { VescAllocator.alloc(initial_layout) };
        assert!(!ptr.is_null());
        assert_eq!(ptr.addr() % 16, 0);
        let initial_data = [1_u8, 2, 3, 4, 5, 6, 7, 8];
        // SAFETY: `ptr` points to 8 exclusively owned writable bytes.
        unsafe { core::slice::from_raw_parts_mut(ptr, 8).copy_from_slice(&initial_data) };

        // Grow
        // SAFETY: `ptr` was allocated by `VescAllocator` with `initial_layout`.
        let grown = unsafe { VescAllocator.realloc(ptr, initial_layout, 20) };
        assert!(!grown.is_null());
        assert_eq!(grown.addr() % 16, 0);
        assert_eq!(heap.live_count(), 1);
        assert_eq!(
            // SAFETY: `grown` preserves the first 8 initialized bytes after realloc.
            unsafe { core::slice::from_raw_parts(grown, 8) },
            initial_data
        );

        // Shrink
        let grown_layout = Layout::from_size_align(20, 16).expect("valid layout");
        // SAFETY: `grown` was returned by `VescAllocator::realloc` with `grown_layout`.
        let shrunk = unsafe { VescAllocator.realloc(grown, grown_layout, 5) };
        assert!(!shrunk.is_null());
        assert_eq!(shrunk.addr() % 16, 0);
        assert_eq!(heap.live_count(), 1);
        assert_eq!(
            // SAFETY: `shrunk` preserves the first 5 initialized bytes after realloc.
            unsafe { core::slice::from_raw_parts(shrunk, 5) },
            &initial_data[..5]
        );

        // OOM during realloc leaves the original allocation live and intact.
        let shrunk_layout = Layout::from_size_align(5, 16).expect("valid layout");
        heap.fail_next_alloc();
        // SAFETY: `shrunk` was returned by `VescAllocator::realloc` with `shrunk_layout`.
        let failed = unsafe { VescAllocator.realloc(shrunk, shrunk_layout, 64) };
        assert!(failed.is_null());
        assert_eq!(heap.live_count(), 1);
        assert_eq!(
            // SAFETY: failed realloc leaves `shrunk` live with its 5 initialized bytes.
            unsafe { core::slice::from_raw_parts(shrunk, 5) },
            &initial_data[..5]
        );

        // SAFETY: `shrunk` is still live with `shrunk_layout` and freed once here.
        unsafe { VescAllocator.dealloc(shrunk, shrunk_layout) };
        assert_eq!(heap.live_count(), 0);
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn fallible_box_initializes_in_place_and_drops_the_value_once() {
        use std::{cell::Cell, rc::Rc};

        #[derive(Debug)]
        struct DropCounter {
            drops: Rc<Cell<u8>>,
            value: u8,
        }

        impl Drop for DropCounter {
            fn drop(&mut self) {
                self.drops.set(self.drops.get().saturating_add(1));
            }
        }

        let drops = Rc::new(Cell::new(0));
        let mut allocation = FallibleBox::try_new(DropCounter {
            drops: Rc::clone(&drops),
            value: 0,
        })
        .expect("host allocation succeeds");
        assert_eq!(drops.get(), 0);
        allocation.value = 7;
        assert_eq!(allocation.value, 7);
        assert_eq!(drops.get(), 0);
        drop(allocation);
        assert_eq!(drops.get(), 1);
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn fallible_box_owner_preserves_pointer_sized_optional_layout() {
        assert_eq!(
            core::mem::size_of::<Option<super::FallibleBox<u32>>>(),
            core::mem::size_of::<*mut u32>()
        );
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn fallible_box_uninit_zeroed_and_init_with_manage_lifetime_correctly() {
        use std::{cell::Cell, rc::Rc};

        #[derive(Debug)]
        struct DropCounter {
            drops: Rc<Cell<u8>>,
            value: u32,
        }

        impl Drop for DropCounter {
            fn drop(&mut self) {
                self.drops.set(self.drops.get().saturating_add(1));
            }
        }

        // Uninit box dropped before assume_init must not run inner Drop.
        let uninit = FallibleBox::<DropCounter>::try_new_uninit().expect("uninit allocation");
        drop(uninit);

        // Uninit -> write -> assume_init drops the initialized value exactly once.
        let drops = Rc::new(Cell::new(0));
        let mut uninit = FallibleBox::<DropCounter>::try_new_uninit().expect("uninit allocation");
        uninit.write(DropCounter {
            drops: Rc::clone(&drops),
            value: 0x1234_5678,
        });
        // SAFETY: `uninit.write(...)` initialized `DropCounter` immediately above.
        let boxed = unsafe { uninit.assume_init() };
        assert_eq!(boxed.value, 0x1234_5678);
        assert_eq!(drops.get(), 0);
        drop(boxed);
        assert_eq!(drops.get(), 1);

        // Zeroed box provides all-zero bytes before assume_init.
        let zeroed = FallibleBox::<[u32; 4]>::try_new_zeroed().expect("zeroed allocation");
        // SAFETY: all-zero bit patterns are valid for `[u32; 4]`.
        let zeroed = unsafe { zeroed.assume_init() };
        assert_eq!(*zeroed, [0_u32; 4]);

        // Safe try_init_with initializes and drops once.
        let init_drops = Rc::new(Cell::new(0));
        let built = FallibleBox::try_init_with(|| DropCounter {
            drops: Rc::clone(&init_drops),
            value: 99,
        })
        .expect("init_with allocation");
        assert_eq!(built.value, 99);
        drop(built);
        assert_eq!(init_drops.get(), 1);

        // Zero-sized types work cleanly across all constructors.
        let zst_uninit = FallibleBox::<()>::try_new_uninit().expect("zst uninit");
        // SAFETY: `()` is zero-sized and has no uninitialized bytes.
        let _ = unsafe { zst_uninit.assume_init() };
        let zst_zeroed = FallibleBox::<()>::try_new_zeroed().expect("zst zeroed");
        // SAFETY: `()` is zero-sized and has no uninitialized bytes.
        let _ = unsafe { zst_zeroed.assume_init() };
        let _ = FallibleBox::try_init_with(|| ()).expect("zst init_with");
    }
}
