//! RAII wrappers for firmware-owned synchronization primitives.

use core::cell::UnsafeCell;
use core::ffi::c_void;
use core::ptr::NonNull;
use core::sync::atomic::{AtomicBool, Ordering};

use crate::types::SystemDuration;
use crate::units::SystemTicks;

/// Outcome of a bounded firmware semaphore wait.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SemaphoreWaitOutcome {
    /// The semaphore was signaled before the timeout elapsed.
    Signaled,
    /// The timeout elapsed before the semaphore was signaled.
    TimedOut,
}

impl SemaphoreWaitOutcome {
    /// Return whether the wait acquired a signal.
    #[must_use]
    pub const fn is_signaled(self) -> bool {
        matches!(self, Self::Signaled)
    }

    /// Return whether the wait elapsed without acquiring a signal.
    #[must_use]
    pub const fn is_timed_out(self) -> bool {
        matches!(self, Self::TimedOut)
    }
}

/// Owned `ChibiOS` mutex handle freed on drop.
struct RawFirmwareMutex(NonNull<c_void>);

impl Drop for RawFirmwareMutex {
    fn drop(&mut self) {
        // SAFETY: `self.0` was allocated by `vesc_mutex_create`, is no longer
        // locked (every `with_lock` scope exits before `FirmwareMutex` can be
        // dropped or consumed), and is freed exactly once here.
        unsafe { crate::ffi::vesc_free(self.0.as_ptr()) };
    }
}

/// An owned, closure-scoped firmware mutex protecting a value `T`.
///
/// The underlying `ChibiOS` mutex handle is allocated from the VESC package heap
/// and freed automatically on drop. Locking is strictly closure-scoped via
/// [`Self::with_lock`] so safe code cannot `mem::forget` a lock guard (leaving
/// a freed mutex linked on `ChibiOS`'s `mtxlist`) or unlock two mutexes out of
/// `ChibiOS`'s required LIFO order.
///
/// Re-entering [`Self::with_lock`] on the same `FirmwareMutex` from the thread
/// that already holds it is unsupported and deadlocks (`ChibiOS` mutexes are
/// non-recursive).
///
/// ```
/// use vescpkg_rs::FirmwareMutex;
/// fn requires_send_sync<T: Send + Sync>() {}
/// requires_send_sync::<FirmwareMutex<u32>>();
/// ```
pub struct FirmwareMutex<T> {
    data: UnsafeCell<T>,
    locked: AtomicBool,
    handle: RawFirmwareMutex,
}

// SAFETY: moving `FirmwareMutex<T>` to another thread transfers exclusive
// ownership of `T` (which requires `T: Send`) and the unlocked ChibiOS
// heap-allocated `mutex_t*` handle (no `with_lock` borrow can exist while
// moving `self`).
unsafe impl<T: Send> Send for FirmwareMutex<T> {}

// SAFETY: `&FirmwareMutex<T>` only grants `&mut T` to one thread at a time
// inside `with_lock`, serialized by `vesc_mutex_lock`/`vesc_mutex_unlock` on
// firmware and by the atomic `locked` guard on host mocks. Transferring
// exclusive access to `T` across threads requires `T: Send`.
unsafe impl<T: Send> Sync for FirmwareMutex<T> {}

impl<T> FirmwareMutex<T> {
    /// Create a firmware mutex wrapping `value`, returning `None` when firmware
    /// mutex support is unavailable or heap allocation fails.
    #[must_use]
    pub fn try_new(value: T) -> Option<Self> {
        // SAFETY: `vesc_mutex_create` takes no pointers and allocates a fresh
        // firmware mutex handle (or returns null on failure).
        let handle = NonNull::new(unsafe { crate::ffi::vesc_mutex_create() })?;
        Some(Self {
            data: UnsafeCell::new(value),
            locked: AtomicBool::new(false),
            handle: RawFirmwareMutex(handle),
        })
    }

    /// Lock this mutex for the duration of `f` and provide exclusive access to
    /// the protected value.
    ///
    /// Unlocks reliably on scope exit (including unwind on host) so `ChibiOS`
    /// mutexes are always released in strict LIFO order before the mutex can
    /// be dropped.
    ///
    /// # Non-reentrancy
    ///
    /// `ChibiOS` mutexes are non-recursive. Calling `with_lock` again on the same
    /// `FirmwareMutex` from inside `f` on the same thread will deadlock.
    pub fn with_lock<R>(&self, f: impl FnOnce(&mut T) -> R) -> R {
        struct UnlockGuard<'a> {
            handle: &'a RawFirmwareMutex,
            locked: &'a AtomicBool,
        }

        impl Drop for UnlockGuard<'_> {
            fn drop(&mut self) {
                self.locked.store(false, Ordering::Release);
                // SAFETY: `self.handle.0` is a live firmware mutex locked when
                // this guard was created.
                unsafe { crate::ffi::vesc_mutex_unlock(self.handle.0.as_ptr()) };
            }
        }

        // SAFETY: `self.handle.0` is a live firmware mutex owned by `self`.
        unsafe { crate::ffi::vesc_mutex_lock(self.handle.0.as_ptr()) };
        while self
            .locked
            .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            core::hint::spin_loop();
        }
        let guard = UnlockGuard {
            handle: &self.handle,
            locked: &self.locked,
        };
        // SAFETY: `self.handle` (ChibiOS mutex) and `self.locked` (atomic
        // mutual-exclusion guard) ensure exclusive access to `self.data`, and
        // the `&mut T` borrow ends when `f` returns before `guard` unlocks.
        let result = f(unsafe { &mut *self.data.get() });
        drop(guard);
        result
    }

    /// Return a mutable reference to the protected value without locking.
    ///
    /// Because this requires `&mut self`, Rust's borrow checker statically
    /// guarantees no other thread holds a reference to the mutex.
    #[must_use]
    pub fn get_mut(&mut self) -> &mut T {
        self.data.get_mut()
    }

    /// Consume this mutex, freeing its firmware mutex handle and returning the
    /// protected value.
    #[must_use]
    pub fn into_inner(self) -> T {
        // `self.handle` drops at scope exit, freeing the firmware mutex handle.
        self.data.into_inner()
    }
}

/// An owned firmware binary semaphore allocated from the VESC package heap.
///
/// `ChibiOS` `binary_semaphore_t` (`vesc_sem_*`) is designed for cross-thread
/// wait and signal synchronization, so `FirmwareSemaphore` is `Send + Sync`.
///
/// ```
/// use vescpkg_rs::FirmwareSemaphore;
/// fn requires_send_sync<T: Send + Sync>() {}
/// requires_send_sync::<FirmwareSemaphore>();
/// ```
pub struct FirmwareSemaphore {
    handle: NonNull<c_void>,
}

// SAFETY: `vesc_sem_create` allocates a ChibiOS `binary_semaphore_t` on the
// firmware heap for cross-thread synchronization; transferring ownership of the
// handle across threads does not alias or invalidate firmware state.
unsafe impl Send for FirmwareSemaphore {}

// SAFETY: ChibiOS binary semaphore wait/signal/reset operations are thread-safe
// by kernel contract, and `Drop` requires exclusive ownership (`&mut self`)
// after all shared borrows end.
unsafe impl Sync for FirmwareSemaphore {}

impl FirmwareSemaphore {
    /// Create a firmware semaphore, returning `None` when unavailable or allocation fails.
    #[must_use]
    pub fn new() -> Option<Self> {
        // SAFETY: `vesc_sem_create` takes no pointers and allocates a fresh
        // firmware semaphore handle (or returns null on failure).
        NonNull::new(unsafe { crate::ffi::vesc_sem_create() }).map(|handle| Self { handle })
    }

    /// Block until the semaphore is signaled.
    pub fn wait(&self) {
        // SAFETY: `self.handle` is a live firmware semaphore owned by `self`.
        unsafe { crate::ffi::vesc_sem_wait(self.handle.as_ptr()) };
    }

    /// Wait for at most `timeout` system ticks and report the outcome.
    #[must_use]
    pub fn wait_timeout(&self, timeout: SystemTicks) -> SemaphoreWaitOutcome {
        // SAFETY: `self.handle` is a live firmware semaphore owned by `self`.
        semaphore_wait_outcome(unsafe {
            crate::ffi::vesc_sem_wait_to(self.handle.as_ptr(), timeout.as_ticks())
        })
    }

    /// Wait for a typed system-clock duration and report the outcome.
    #[must_use]
    pub fn wait_timeout_duration(&self, timeout: SystemDuration) -> SemaphoreWaitOutcome {
        self.wait_timeout(timeout.duration())
    }

    /// Signal the semaphore.
    pub fn signal(&self) {
        // SAFETY: `self.handle` is a live firmware semaphore owned by `self`.
        unsafe { crate::ffi::vesc_sem_signal(self.handle.as_ptr()) };
    }

    /// Reset the semaphore to its unsignaled state.
    pub fn reset(&self) {
        // SAFETY: `self.handle` is a live firmware semaphore owned by `self`.
        unsafe { crate::ffi::vesc_sem_reset(self.handle.as_ptr()) };
    }
}

fn semaphore_wait_outcome(signaled: bool) -> SemaphoreWaitOutcome {
    if signaled {
        SemaphoreWaitOutcome::Signaled
    } else {
        SemaphoreWaitOutcome::TimedOut
    }
}

impl Drop for FirmwareSemaphore {
    fn drop(&mut self) {
        // SAFETY: `self.handle` was allocated by `vesc_sem_create` and is
        // freed exactly once here.
        unsafe { crate::ffi::vesc_free(self.handle.as_ptr()) };
    }
}
