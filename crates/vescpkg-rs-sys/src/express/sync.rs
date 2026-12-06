//! RAII synchronization handles for the Express shared runtime.

use super::functions::{LibMutex, LibSemaphore};
use super::{ExpressCallError, ExpressRuntime};

/// Error returned while creating an Express synchronization handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExpressSyncError {
    /// The corresponding firmware function slot was absent.
    Unavailable(ExpressCallError),
    /// Firmware returned a null handle.
    NullHandle,
}

/// Firmware-owned Express mutex released on drop.
#[derive(Debug)]
pub struct ExpressMutex<'a> {
    runtime: ExpressRuntime<'a>,
    handle: LibMutex,
}

impl<'a> ExpressMutex<'a> {
    /// Create a firmware mutex and retain ownership until drop.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressSyncError`] when the slot is absent or firmware returns null.
    pub fn new(runtime: ExpressRuntime<'a>) -> Result<Self, ExpressSyncError> {
        let handle = runtime
            .mutex_create()
            .map_err(ExpressSyncError::Unavailable)?;
        if handle.is_null() {
            return Err(ExpressSyncError::NullHandle);
        }
        Ok(Self { runtime, handle })
    }

    /// Lock the mutex and return a guard that unlocks on drop.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `mutex_lock` slot is absent.
    pub fn lock(&self) -> Result<ExpressMutexGuard<'_, 'a>, ExpressCallError> {
        // SAFETY: `self.handle` is a live non-null mutex handle created by `self.runtime`.
        unsafe { self.runtime.mutex_lock(self.handle) }?;
        Ok(ExpressMutexGuard { mutex: self })
    }
}

impl Drop for ExpressMutex<'_> {
    fn drop(&mut self) {
        // SAFETY: `self.handle` was created by `self.runtime.mutex_create` and is released once on drop.
        let _ = unsafe { self.runtime.free(self.handle) };
    }
}

/// An Express mutex lock that unlocks when dropped.
#[must_use = "dropping the guard immediately unlocks the Express mutex"]
#[derive(Debug)]
pub struct ExpressMutexGuard<'mutex, 'runtime> {
    mutex: &'mutex ExpressMutex<'runtime>,
}

impl Drop for ExpressMutexGuard<'_, '_> {
    fn drop(&mut self) {
        // SAFETY: this guard witnesses that `self.mutex.handle` is currently locked by this thread.
        let _ = unsafe { self.mutex.runtime.mutex_unlock(self.mutex.handle) };
    }
}

/// Firmware-owned Express semaphore released on drop.
#[derive(Debug)]
pub struct ExpressSemaphore<'a> {
    runtime: ExpressRuntime<'a>,
    handle: LibSemaphore,
}

impl<'a> ExpressSemaphore<'a> {
    /// Create a firmware semaphore and retain ownership until drop.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressSyncError`] when the slot is absent or firmware returns null.
    pub fn new(runtime: ExpressRuntime<'a>) -> Result<Self, ExpressSyncError> {
        let handle = runtime
            .semaphore_create()
            .map_err(ExpressSyncError::Unavailable)?;
        if handle.is_null() {
            return Err(ExpressSyncError::NullHandle);
        }
        Ok(Self { runtime, handle })
    }

    /// Wait until the semaphore is signaled.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `sem_wait` slot is absent.
    pub fn wait(&self) -> Result<(), ExpressCallError> {
        // SAFETY: `self.handle` is a live non-null semaphore handle created by `self.runtime`.
        unsafe { self.runtime.semaphore_wait(self.handle) }
    }

    /// Signal the semaphore.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `sem_signal` slot is absent.
    pub fn signal(&self) -> Result<(), ExpressCallError> {
        // SAFETY: `self.handle` is a live non-null semaphore handle created by `self.runtime`.
        unsafe { self.runtime.semaphore_signal(self.handle) }
    }

    /// Wait for at most the supplied firmware ticks.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `sem_wait_to` slot is absent.
    pub fn wait_to(&self, ticks: u32) -> Result<bool, ExpressCallError> {
        // SAFETY: `self.handle` is a live non-null semaphore handle created by `self.runtime`.
        unsafe { self.runtime.semaphore_wait_to(self.handle, ticks) }
    }

    /// Reset the semaphore.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `sem_reset` slot is absent.
    pub fn reset(&self) -> Result<(), ExpressCallError> {
        // SAFETY: `self.handle` is a live non-null semaphore handle created by `self.runtime`.
        unsafe { self.runtime.semaphore_reset(self.handle) }
    }
}

impl Drop for ExpressSemaphore<'_> {
    fn drop(&mut self) {
        // SAFETY: `self.handle` was created by `self.runtime.semaphore_create` and is released once on drop.
        let _ = unsafe { self.runtime.free(self.handle) };
    }
}
