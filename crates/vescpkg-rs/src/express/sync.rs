//! RAII synchronization handles for the Express shared runtime.

use core::cell::UnsafeCell;
use core::ffi::c_void;
use core::ptr::NonNull;
use core::sync::atomic::{AtomicBool, Ordering};

use super::ExpressRuntime;
use vescpkg_rs_sys::express::{ExpressCallError, MutexUnlock};

/// Error returned while creating an Express synchronization handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExpressSyncError {
    /// The corresponding firmware function slot was absent.
    Unavailable(ExpressCallError),
    /// Firmware returned a null handle.
    NullHandle,
}

impl core::fmt::Display for ExpressSyncError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Unavailable(error) => {
                write!(
                    formatter,
                    "Express synchronization slot unavailable: {error}"
                )
            }
            Self::NullHandle => {
                formatter.write_str("Express firmware returned a null synchronization handle")
            }
        }
    }
}

impl core::error::Error for ExpressSyncError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Unavailable(error) => Some(error),
            Self::NullHandle => None,
        }
    }
}

#[derive(Debug)]
struct RawExpressMutex<'a> {
    runtime: ExpressRuntime<'a>,
    handle: NonNull<c_void>,
}

impl Drop for RawExpressMutex<'_> {
    fn drop(&mut self) {
        // SAFETY: `self.handle` was created by `self.runtime.mutex_create`, is no
        // longer locked because every `with_lock` scope exits before the mutex can
        // drop, and is freed once here.
        let _ = unsafe { self.runtime.free(self.handle.as_ptr()) };
    }
}

/// Firmware-owned, closure-scoped Express mutex protecting a value `T`.
///
/// Locking is strictly closure-scoped via [`Self::with_lock`] so callers cannot
/// leak or drop a guard out of order.
#[derive(Debug)]
pub struct ExpressMutex<'a, T> {
    data: UnsafeCell<T>,
    locked: AtomicBool,
    handle: RawExpressMutex<'a>,
}

// SAFETY: moving `ExpressMutex<T>` to another thread transfers exclusive
// ownership of `T` (`T: Send`) and the unlocked firmware mutex handle (no
// `with_lock` borrow can exist while moving `self`).
unsafe impl<T: Send> Send for ExpressMutex<'_, T> {}

// SAFETY: `&ExpressMutex<T>` only grants `&mut T` to one thread at a time
// inside `with_lock`, serialized by `mutex_lock`/`mutex_unlock` on firmware
// and by the atomic `locked` flag; `T: Send` permits exclusive access across threads.
unsafe impl<T: Send> Sync for ExpressMutex<'_, T> {}

impl<'a, T> ExpressMutex<'a, T> {
    /// Create a firmware mutex wrapping `value` and retain ownership until drop.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressSyncError`] when the slot is absent or firmware returns null.
    pub fn new(runtime: ExpressRuntime<'a>, value: T) -> Result<Self, ExpressSyncError> {
        let raw_handle = runtime
            .mutex_create()
            .map_err(ExpressSyncError::Unavailable)?;
        let Some(handle) = NonNull::new(raw_handle) else {
            return Err(ExpressSyncError::NullHandle);
        };
        Ok(Self {
            data: UnsafeCell::new(value),
            locked: AtomicBool::new(false),
            handle: RawExpressMutex { runtime, handle },
        })
    }

    /// Lock the mutex for the duration of `f` and provide exclusive access to `T`.
    ///
    /// Unlocks reliably when `f` returns or unwinds.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `mutex_lock` or `mutex_unlock`
    /// slot is absent.
    pub fn with_lock<R>(&self, f: impl FnOnce(&mut T) -> R) -> Result<R, ExpressCallError> {
        struct UnlockGuard<'mutex, 'runtime> {
            handle: &'mutex RawExpressMutex<'runtime>,
            locked: &'mutex AtomicBool,
            unlock: MutexUnlock,
        }

        impl Drop for UnlockGuard<'_, '_> {
            fn drop(&mut self) {
                self.locked.store(false, Ordering::Release);
                // SAFETY: `self.handle.handle` is a live firmware mutex locked when
                // this guard was created, and `self.unlock` was resolved from
                // `self.handle.runtime` with the `MutexUnlock` C ABI.
                unsafe { (self.unlock)(self.handle.handle.as_ptr()) };
            }
        }

        let unlock = self.handle.runtime.resolve_mutex_unlock()?;
        // SAFETY: `self.handle.handle` is a live non-null mutex handle created by `self.handle.runtime`.
        unsafe { self.handle.runtime.mutex_lock(self.handle.handle.as_ptr()) }?;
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
            unlock,
        };
        // SAFETY: firmware `mutex_lock` and `self.locked` ensure exclusive access
        // to `self.data`, and `&mut T` ends before `guard` drops.
        let result = f(unsafe { &mut *self.data.get() });
        drop(guard);
        Ok(result)
    }

    /// Return a mutable reference to the protected value without locking.
    #[must_use]
    pub fn get_mut(&mut self) -> &mut T {
        self.data.get_mut()
    }

    /// Consume this mutex, freeing its firmware handle and returning the inner value.
    #[must_use]
    pub fn into_inner(self) -> T {
        // `self.handle` drops at scope exit, freeing the firmware mutex handle.
        self.data.into_inner()
    }
}

/// Firmware-owned Express semaphore released on drop.
#[derive(Debug)]
pub struct ExpressSemaphore<'a> {
    runtime: ExpressRuntime<'a>,
    handle: NonNull<c_void>,
}

// SAFETY: Express binary/counting semaphores are designed for cross-thread
// wait and signal operations, and `ExpressSemaphore` frees its handle once on drop.
unsafe impl Send for ExpressSemaphore<'_> {}

// SAFETY: `&ExpressSemaphore` only passes its opaque handle to firmware
// `sem_*` operations that synchronize internally.
unsafe impl Sync for ExpressSemaphore<'_> {}

impl<'a> ExpressSemaphore<'a> {
    /// Create a firmware semaphore and retain ownership until drop.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressSyncError`] when the slot is absent or firmware returns null.
    pub fn new(runtime: ExpressRuntime<'a>) -> Result<Self, ExpressSyncError> {
        let raw_handle = runtime
            .semaphore_create()
            .map_err(ExpressSyncError::Unavailable)?;
        let Some(handle) = NonNull::new(raw_handle) else {
            return Err(ExpressSyncError::NullHandle);
        };
        Ok(Self { runtime, handle })
    }

    /// Wait until the semaphore is signaled.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `sem_wait` slot is absent.
    pub fn wait(&self) -> Result<(), ExpressCallError> {
        // SAFETY: `self.handle` is a live non-null semaphore handle created by `self.runtime`.
        unsafe { self.runtime.semaphore_wait(self.handle.as_ptr()) }
    }

    /// Signal the semaphore.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `sem_signal` slot is absent.
    pub fn signal(&self) -> Result<(), ExpressCallError> {
        // SAFETY: `self.handle` is a live non-null semaphore handle created by `self.runtime`.
        unsafe { self.runtime.semaphore_signal(self.handle.as_ptr()) }
    }

    /// Wait for at most the supplied firmware ticks.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `sem_wait_to` slot is absent.
    pub fn wait_to(&self, ticks: u32) -> Result<bool, ExpressCallError> {
        // SAFETY: `self.handle` is a live non-null semaphore handle created by `self.runtime`.
        unsafe { self.runtime.semaphore_wait_to(self.handle.as_ptr(), ticks) }
    }

    /// Reset the semaphore.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `sem_reset` slot is absent.
    pub fn reset(&self) -> Result<(), ExpressCallError> {
        // SAFETY: `self.handle` is a live non-null semaphore handle created by `self.runtime`.
        unsafe { self.runtime.semaphore_reset(self.handle.as_ptr()) }
    }
}

impl Drop for ExpressSemaphore<'_> {
    fn drop(&mut self) {
        // SAFETY: `self.handle` was created by `self.runtime.semaphore_create` and is released once on drop.
        let _ = unsafe { self.runtime.free(self.handle.as_ptr()) };
    }
}

#[cfg(test)]
mod tests {
    use core::cell::UnsafeCell;
    use core::ffi::c_void;
    use core::ptr::NonNull;
    use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

    use super::{ExpressMutex, RawExpressMutex};
    use crate::express::{
        EXPRESS_C_IF_VERSION, EXPRESS_IF_SLOT_COUNT, ExpressCallError, ExpressInterface,
        ExpressRuntime, ExpressSlot,
    };

    #[test]
    fn with_lock_resolves_mutex_unlock_before_locking() {
        static LOCK_CALLS: AtomicUsize = AtomicUsize::new(0);
        unsafe extern "C" fn stub_mutex_lock(_: *mut c_void) {
            LOCK_CALLS.fetch_add(1, Ordering::Relaxed);
        }

        let mut words = [0_u32; EXPRESS_IF_SLOT_COUNT];
        words[0] = EXPRESS_C_IF_VERSION;
        words[ExpressSlot::MutexCreate.index()] = 0x1000;
        words[ExpressSlot::MutexLock.index()] =
            u32::try_from(stub_mutex_lock as *const () as usize).unwrap_or(0x2000);

        let interface = ExpressInterface::from_words(&words).expect("valid version");
        assert!(interface.has_function(ExpressSlot::MutexCreate));
        assert!(interface.has_function(ExpressSlot::MutexLock));
        assert!(!interface.has_function(ExpressSlot::MutexUnlock));

        // SAFETY: `interface` has a validated v1 header word; `MutexUnlock` and `Free`
        // are absent so neither slot is invoked.
        let runtime = unsafe { ExpressRuntime::from_interface(interface) };
        let mutex = ExpressMutex {
            data: UnsafeCell::new(7_u32),
            locked: AtomicBool::new(false),
            handle: RawExpressMutex {
                runtime,
                handle: NonNull::dangling(),
            },
        };

        let result = mutex.with_lock(|value| {
            *value += 1;
            *value
        });
        assert_eq!(
            result,
            Err(ExpressCallError {
                slot: ExpressSlot::MutexUnlock
            })
        );
        assert_eq!(LOCK_CALLS.load(Ordering::Relaxed), 0);
        assert!(!mutex.locked.load(Ordering::Relaxed));
        assert_eq!(mutex.into_inner(), 7);
    }
}
