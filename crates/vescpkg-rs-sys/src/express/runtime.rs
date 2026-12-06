//! Constructor-gated shared Express runtime operations.

use super::functions::{
    Free, GetArg, LibMutex, LibSemaphore, LibThread, Malloc, MutexCreate, MutexLock, MutexUnlock,
    SemaphoreCreate, SemaphoreReset, SemaphoreSignal, SemaphoreWait, SemaphoreWaitTo,
    ShouldTerminate, SleepMs, SleepTicks, SleepUs, Spawn, SpawnFunction, SystemTime,
    SystemTimeTicks, ThreadSetPriority, TimerSecondsElapsedSince, TimerSleep, TimerTimeNow,
    TsToAgeS,
};
use super::{ExpressCallError, ExpressInterface, ExpressSlot, ExpressTarget};

/// Shared Express clock, sleep, and thread-control facade.
///
/// STM32-only motor, CAN, pad, and peripheral operations are intentionally not
/// present on this type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExpressRuntime<'a> {
    interface: ExpressInterface<'a>,
}

impl<'a> ExpressRuntime<'a> {
    /// Adopt a validated Express table as the shared runtime provider.
    ///
    /// # Safety
    ///
    /// The table must be the live v1 Express firmware table on a matching
    /// 32-bit target. Each function slot must retain the exact C ABI declared
    /// by the pinned Express header for the lifetime of this runtime.
    #[must_use]
    pub const unsafe fn from_interface(interface: ExpressInterface<'a>) -> Self {
        Self { interface }
    }

    /// Load the fixed target table and adopt it as the runtime provider.
    ///
    /// # Errors
    ///
    /// Returns [`super::ExpressLoadError`] if the host pointer width is not 32-bit
    /// or the target table fails version validation.
    ///
    /// # Safety
    ///
    /// See [`ExpressInterface::from_target`].
    pub unsafe fn from_target(target: ExpressTarget) -> Result<Self, super::ExpressLoadError> {
        // SAFETY: the caller upholds `ExpressInterface::from_target`'s target and lifetime contract.
        let interface = unsafe { ExpressInterface::from_target(target) }?;
        Ok(Self { interface })
    }

    /// Return the underlying validated Express interface view.
    #[must_use]
    pub const fn interface(self) -> ExpressInterface<'a> {
        self.interface
    }

    /// Sleep for whole milliseconds.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `sleep_ms` slot is absent.
    pub fn sleep_ms(self, milliseconds: u32) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `SleepMs` matches `SleepMs`.
        let sleep: SleepMs = unsafe { self.interface.function(ExpressSlot::SleepMs) }?;
        // SAFETY: `sleep` is a validated firmware `sleep_ms` function pointer taking a scalar duration.
        unsafe { sleep(milliseconds) };
        Ok(())
    }

    /// Sleep for whole microseconds.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `sleep_us` slot is absent.
    pub fn sleep_us(self, microseconds: u32) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `SleepUs` matches `SleepUs`.
        let sleep: SleepUs = unsafe { self.interface.function(ExpressSlot::SleepUs) }?;
        // SAFETY: `sleep` is a validated firmware `sleep_us` function pointer taking a scalar duration.
        unsafe { sleep(microseconds) };
        Ok(())
    }

    /// Return firmware uptime in seconds.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `system_time` slot is absent.
    pub fn system_time(self) -> Result<f32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `SystemTime` matches `SystemTime`.
        let clock: SystemTime = unsafe { self.interface.function(ExpressSlot::SystemTime) }?;
        // SAFETY: `clock` is a validated firmware `system_time` function pointer with no pointer arguments.
        Ok(unsafe { clock() })
    }

    /// Convert a firmware timestamp to age in seconds.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `ts_to_age_s` slot is absent.
    pub fn timestamp_age(self, timestamp: u32) -> Result<f32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `TsToAgeS` matches `TsToAgeS`.
        let age: TsToAgeS = unsafe { self.interface.function(ExpressSlot::TsToAgeS) }?;
        // SAFETY: `age` is a validated firmware `ts_to_age_s` function pointer taking a scalar timestamp.
        Ok(unsafe { age(timestamp) })
    }

    /// Return firmware uptime in system ticks.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `system_time_ticks` slot is absent.
    pub fn system_time_ticks(self) -> Result<u32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `SystemTimeTicks` matches `SystemTimeTicks`.
        let ticks: SystemTimeTicks =
            unsafe { self.interface.function(ExpressSlot::SystemTimeTicks) }?;
        // SAFETY: `ticks` is a validated firmware `system_time_ticks` function pointer with no arguments.
        Ok(unsafe { ticks() })
    }

    /// Sleep for firmware system ticks.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `sleep_ticks` slot is absent.
    pub fn sleep_ticks(self, ticks: u32) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `SleepTicks` matches `SleepTicks`.
        let sleep: SleepTicks = unsafe { self.interface.function(ExpressSlot::SleepTicks) }?;
        // SAFETY: `sleep` is a validated firmware `sleep_ticks` function pointer taking a scalar tick count.
        unsafe { sleep(ticks) };
        Ok(())
    }

    /// Return the high-resolution timer value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `timer_time_now` slot is absent.
    pub fn timer_time_now(self) -> Result<u32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `TimerTimeNow` matches `TimerTimeNow`.
        let now: TimerTimeNow = unsafe { self.interface.function(ExpressSlot::TimerTimeNow) }?;
        // SAFETY: `now` is a validated firmware `timer_time_now` function pointer with no arguments.
        Ok(unsafe { now() })
    }

    /// Return elapsed high-resolution timer seconds.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `timer_seconds_elapsed_since` slot is absent.
    pub fn timer_seconds_elapsed_since(self, timestamp: u32) -> Result<f32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `TimerSecondsElapsedSince` matches its signature.
        let elapsed: TimerSecondsElapsedSince = unsafe {
            self.interface
                .function(ExpressSlot::TimerSecondsElapsedSince)
        }?;
        // SAFETY: `elapsed` is a validated firmware timer function pointer taking a scalar timestamp.
        Ok(unsafe { elapsed(timestamp) })
    }

    /// Busy-sleep for a fractional number of seconds.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `timer_sleep` slot is absent.
    pub fn timer_sleep(self, seconds: f32) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `TimerSleep` matches `TimerSleep`.
        let sleep: TimerSleep = unsafe { self.interface.function(ExpressSlot::TimerSleep) }?;
        // SAFETY: `sleep` is a validated firmware `timer_sleep` function pointer taking a scalar duration.
        unsafe { sleep(seconds) };
        Ok(())
    }

    /// Return whether the current thread was asked to terminate.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `should_terminate` slot is absent.
    pub fn should_terminate(self) -> Result<bool, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `ShouldTerminate` matches `ShouldTerminate`.
        let should_terminate: ShouldTerminate =
            unsafe { self.interface.function(ExpressSlot::ShouldTerminate) }?;
        // SAFETY: `should_terminate` is a validated firmware function pointer with no arguments.
        Ok(unsafe { should_terminate() })
    }

    /// Set the priority of the current thread.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `thread_set_priority` slot is absent.
    pub fn thread_set_priority(self, priority: i32) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `ThreadSetPriority` matches `ThreadSetPriority`.
        let set_priority: ThreadSetPriority =
            unsafe { self.interface.function(ExpressSlot::ThreadSetPriority) }?;
        // SAFETY: `set_priority` is a validated firmware function pointer taking a scalar priority.
        unsafe { set_priority(priority) };
        Ok(())
    }

    /// Return the firmware-owned argument vector for a native program address.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `get_arg` slot is absent.
    ///
    /// # Safety
    ///
    /// `program_address` must identify a live Express native program. The
    /// returned pointer and the argument storage it references are owned by
    /// firmware and may only be inspected under the lifetime rules of that
    /// program; this method does not copy or validate the argument vector.
    pub unsafe fn get_arg(
        self,
        program_address: u32,
    ) -> Result<*mut *mut core::ffi::c_void, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `GetArg` matches `GetArg`.
        let get_arg: GetArg = unsafe { self.interface.function(ExpressSlot::GetArg) }?;
        // SAFETY: the caller guarantees `program_address` identifies a live Express native program.
        Ok(unsafe { get_arg(program_address) })
    }

    /// Spawn a firmware thread.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `spawn` slot is absent.
    ///
    /// # Safety
    ///
    /// `function`, `name`, and `argument` must remain valid for the firmware's
    /// use, and `function` must obey the exact callback ABI from the pinned
    /// Express header. The returned handle is opaque firmware state.
    pub unsafe fn spawn(
        self,
        function: SpawnFunction,
        stack_size: usize,
        name: *const core::ffi::c_char,
        argument: *mut core::ffi::c_void,
    ) -> Result<LibThread, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `Spawn` matches `Spawn`.
        let spawn: Spawn = unsafe { self.interface.function(ExpressSlot::Spawn) }?;
        // SAFETY: the caller guarantees `function`, `name`, and `argument` satisfy the firmware spawn contract.
        Ok(unsafe { spawn(function, stack_size, name, argument) })
    }

    /// Request termination of a firmware thread handle returned by [`Self::spawn`].
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `request_terminate` slot is absent.
    ///
    /// # Safety
    ///
    /// `thread` must be a live handle returned by this Express firmware
    /// provider and must not be used again after termination is requested.
    pub unsafe fn request_terminate(self, thread: LibThread) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `RequestTerminate` matches its signature.
        let request: unsafe extern "C" fn(LibThread) =
            unsafe { self.interface.function(ExpressSlot::RequestTerminate) }?;
        // SAFETY: the caller guarantees `thread` is a live firmware thread handle.
        unsafe { request(thread) };
        Ok(())
    }

    /// Release a firmware-allocated pointer or handle through Express `free`.
    ///
    /// # Safety
    ///
    /// `pointer` must be null or a live allocation/handle obtained from this
    /// Express runtime that has not already been freed and is no longer aliased.
    pub(crate) unsafe fn free(
        self,
        pointer: *mut core::ffi::c_void,
    ) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `Free` matches `Free`.
        let free: Free = unsafe { self.interface.function(ExpressSlot::Free) }?;
        // SAFETY: the caller guarantees `pointer` is valid to pass to firmware `free`.
        unsafe { free(pointer) };
        Ok(())
    }

    pub(crate) fn malloc(self, bytes: usize) -> Result<*mut core::ffi::c_void, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `Malloc` matches `Malloc`.
        let malloc: Malloc = unsafe { self.interface.function(ExpressSlot::Malloc) }?;
        // SAFETY: `malloc` is a validated firmware allocator entrypoint taking a scalar byte count.
        Ok(unsafe { malloc(bytes) })
    }

    pub(crate) fn mutex_create(self) -> Result<LibMutex, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `MutexCreate` matches `MutexCreate`.
        let create: MutexCreate = unsafe { self.interface.function(ExpressSlot::MutexCreate) }?;
        // SAFETY: `create` is a validated firmware `mutex_create` entrypoint with no arguments.
        Ok(unsafe { create() })
    }

    /// Lock a firmware mutex handle.
    ///
    /// # Safety
    ///
    /// `mutex` must be a live, non-null handle returned by [`Self::mutex_create`]
    /// from this runtime and not already locked by the current thread.
    pub(crate) unsafe fn mutex_lock(self, mutex: LibMutex) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `MutexLock` matches `MutexLock`.
        let lock: MutexLock = unsafe { self.interface.function(ExpressSlot::MutexLock) }?;
        // SAFETY: the caller guarantees `mutex` is a live handle created by this runtime.
        unsafe { lock(mutex) };
        Ok(())
    }

    /// Unlock a firmware mutex handle.
    ///
    /// # Safety
    ///
    /// `mutex` must be a live handle returned by [`Self::mutex_create`] and
    /// currently locked by the calling thread.
    pub(crate) unsafe fn mutex_unlock(self, mutex: LibMutex) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `MutexUnlock` matches `MutexUnlock`.
        let unlock: MutexUnlock = unsafe { self.interface.function(ExpressSlot::MutexUnlock) }?;
        // SAFETY: the caller guarantees `mutex` is a live handle currently held by this thread.
        unsafe { unlock(mutex) };
        Ok(())
    }

    pub(crate) fn semaphore_create(self) -> Result<LibSemaphore, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `SemCreate` matches `SemaphoreCreate`.
        let create: SemaphoreCreate = unsafe { self.interface.function(ExpressSlot::SemCreate) }?;
        // SAFETY: `create` is a validated firmware `sem_create` entrypoint with no arguments.
        Ok(unsafe { create() })
    }

    /// Wait until a firmware semaphore handle is signaled.
    ///
    /// # Safety
    ///
    /// `semaphore` must be a live, non-null handle returned by [`Self::semaphore_create`].
    pub(crate) unsafe fn semaphore_wait(
        self,
        semaphore: LibSemaphore,
    ) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `SemWait` matches `SemaphoreWait`.
        let wait: SemaphoreWait = unsafe { self.interface.function(ExpressSlot::SemWait) }?;
        // SAFETY: the caller guarantees `semaphore` is a live handle created by this runtime.
        unsafe { wait(semaphore) };
        Ok(())
    }

    /// Signal a firmware semaphore handle.
    ///
    /// # Safety
    ///
    /// `semaphore` must be a live, non-null handle returned by [`Self::semaphore_create`].
    pub(crate) unsafe fn semaphore_signal(
        self,
        semaphore: LibSemaphore,
    ) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `SemSignal` matches `SemaphoreSignal`.
        let signal: SemaphoreSignal = unsafe { self.interface.function(ExpressSlot::SemSignal) }?;
        // SAFETY: the caller guarantees `semaphore` is a live handle created by this runtime.
        unsafe { signal(semaphore) };
        Ok(())
    }

    /// Wait on a firmware semaphore handle for at most `ticks`.
    ///
    /// # Safety
    ///
    /// `semaphore` must be a live, non-null handle returned by [`Self::semaphore_create`].
    pub(crate) unsafe fn semaphore_wait_to(
        self,
        semaphore: LibSemaphore,
        ticks: u32,
    ) -> Result<bool, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `SemWaitTo` matches `SemaphoreWaitTo`.
        let wait_to: SemaphoreWaitTo = unsafe { self.interface.function(ExpressSlot::SemWaitTo) }?;
        // SAFETY: the caller guarantees `semaphore` is a live handle created by this runtime.
        Ok(unsafe { wait_to(semaphore, ticks) })
    }

    /// Reset a firmware semaphore handle.
    ///
    /// # Safety
    ///
    /// `semaphore` must be a live, non-null handle returned by [`Self::semaphore_create`].
    pub(crate) unsafe fn semaphore_reset(
        self,
        semaphore: LibSemaphore,
    ) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `SemReset` matches `SemaphoreReset`.
        let reset: SemaphoreReset = unsafe { self.interface.function(ExpressSlot::SemReset) }?;
        // SAFETY: the caller guarantees `semaphore` is a live handle created by this runtime.
        unsafe { reset(semaphore) };
        Ok(())
    }
}
