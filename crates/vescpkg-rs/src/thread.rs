//! Firmware thread bindings for native package runtime code.
//!
//! Float Out Boy v1.2.1 uses the VESC thread ABI declared in
//! `vesc_pkg_lib/vesc_c_if.h:376` and `382-384` for startup, stop, sleep, and
//! worker loops.

#![allow(deprecated)]

use core::ffi::{CStr, c_char, c_void};
use core::marker::PhantomData;
use core::ptr::NonNull;
use core::time::Duration;

use crate::PackageRuntimeState;
use crate::bindings::AppDataBindings;
use crate::types::ThreadPriority;
use crate::units::TimestampTicks;
use crate::units::VescSeconds;

mod private {
    pub trait FirmwareThreads {}
}

/// Native package thread entrypoint shape.
pub(crate) type ThreadEntry = unsafe extern "C" fn(*mut c_void);

/// Opaque high-resolution firmware timer instant.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct TimerInstant(u32);

impl TimerInstant {
    /// Construct an instant from the firmware timer's raw counter.
    #[must_use]
    pub const fn from_raw(raw: u32) -> Self {
        Self(raw)
    }

    /// Return the firmware timer counter tick value wrapped in this instant.
    #[must_use]
    pub const fn raw_ticks(self) -> u32 {
        self.0
    }
}

/// Firmware monotonic clock capability available to package code.
#[derive(Clone, Copy)]
pub struct FirmwareClock {
    api: ClockApi<crate::bindings::RealBindings>,
}

impl FirmwareClock {
    pub(crate) fn new() -> Self {
        Self {
            api: ClockApi::new(crate::bindings::RealBindings),
        }
    }

    /// Return the current firmware system timestamp.
    #[must_use]
    pub fn now(&self) -> TimestampTicks {
        self.api.system_timestamp()
    }

    /// Return firmware uptime in the native floating-point seconds domain.
    #[must_use]
    pub fn uptime(&self) -> VescSeconds {
        self.api.system_uptime()
    }

    /// Ask firmware for the age of a timestamp, including its rollover rules.
    #[must_use]
    pub fn age(&self, timestamp: TimestampTicks) -> VescSeconds {
        self.api.timestamp_age(timestamp)
    }

    /// Return the current high-resolution timer instant.
    #[must_use]
    pub fn timer_now(&self) -> TimerInstant {
        self.api.timer_now()
    }

    /// Return high-resolution elapsed time since `earlier`.
    #[must_use]
    pub fn timer_elapsed_since(&self, earlier: TimerInstant) -> VescSeconds {
        self.api.timer_elapsed_since(earlier)
    }
}

/// Internal firmware clock API built on a binding implementation.
#[derive(Clone, Copy)]
pub(crate) struct ClockApi<B> {
    bindings: B,
}

impl<B: AppDataBindings> ClockApi<B> {
    /// Construct a new firmware clock API wrapper.
    pub(crate) fn new(bindings: B) -> Self {
        Self { bindings }
    }

    /// Return the current firmware system time in ticks.
    pub(crate) fn system_timestamp(&self) -> TimestampTicks {
        TimestampTicks::from_ticks(self.bindings.system_time_ticks())
    }

    /// Return firmware uptime in floating-point seconds.
    fn system_uptime(&self) -> VescSeconds {
        VescSeconds::from_seconds(self.bindings.system_time_seconds())
    }

    /// Return firmware-computed age for a system timestamp.
    fn timestamp_age(&self, timestamp: TimestampTicks) -> VescSeconds {
        VescSeconds::from_seconds(self.bindings.timestamp_age_seconds(timestamp.as_ticks()))
    }

    /// Return the current high-resolution timer instant.
    fn timer_now(&self) -> TimerInstant {
        TimerInstant::from_raw(self.bindings.timer_time_now())
    }

    /// Return high-resolution elapsed time since a timer instant.
    fn timer_elapsed_since(&self, earlier: TimerInstant) -> VescSeconds {
        VescSeconds::from_seconds(
            self.bindings
                .timer_seconds_elapsed_since(earlier.raw_ticks()),
        )
    }
}

/// Concrete `Copy` handle for live firmware thread scheduling operations.
#[derive(Debug, Clone, Copy)]
pub struct FirmwareThreadControl {
    api: ThreadApi<RealThreadBindings>,
}

impl FirmwareThreadControl {
    pub(crate) const fn new() -> Self {
        Self {
            api: ThreadApi {
                bindings: RealThreadBindings,
            },
        }
    }
}

impl private::FirmwareThreads for FirmwareThreadControl {}

impl FirmwareThreads for FirmwareThreadControl {
    fn should_terminate(&self) -> bool {
        self.api.should_terminate()
    }

    fn sleep_for(&self, duration: Duration) {
        self.api.sleep_for(duration);
    }

    fn sleep_for_micros(&self, micros: u64) {
        self.api.sleep_for_micros(micros);
    }

    fn set_priority(&self, priority: ThreadPriority) -> Result<(), ThreadError> {
        self.api.set_priority(priority)
    }
}

/// Typed access to the firmware capabilities available to package threads.
#[derive(Clone, Copy)]
pub struct Firmware {
    #[cfg(target_arch = "arm")]
    gpio_leases: Option<&'static core::sync::atomic::AtomicU32>,
}

impl Firmware {
    /// Return the firmware CAN transport and status capability.
    #[must_use]
    pub fn can(&self) -> crate::CanBus {
        crate::CanBus::new()
    }

    /// Return the firmware thread control capability.
    #[must_use]
    pub fn threads(&self) -> FirmwareThreadControl {
        FirmwareThreadControl::new()
    }

    /// Return the firmware monotonic clock.
    #[must_use]
    pub fn clock(&self) -> FirmwareClock {
        FirmwareClock::new()
    }

    /// Return the firmware byte-addressed NVM capability.
    #[must_use]
    pub fn nvm(&self) -> crate::Nvm {
        crate::Nvm::new()
    }

    /// Return the package custom-EEPROM capability.
    #[must_use]
    pub fn eeprom(&self) -> crate::CustomEeprom {
        crate::CustomEeprom::new()
    }

    /// Return firmware GPIO capabilities without exposing the binding type.
    #[must_use]
    pub fn gpio(&self) -> crate::Gpio {
        #[cfg(target_arch = "arm")]
        {
            crate::Gpio::from_runtime_leases(self.gpio_leases)
        }
        #[cfg(not(target_arch = "arm"))]
        {
            crate::Gpio::new()
        }
    }

    /// Return typed PPM and UART controller inputs.
    #[must_use]
    pub fn input(&self) -> crate::ControllerInput {
        crate::ControllerInput::new()
    }

    /// Return the firmware IMU capability handle.
    #[must_use]
    pub fn imu(&self) -> crate::FirmwareImu {
        crate::FirmwareImu::new()
    }

    /// Return the firmware motor telemetry capability handle.
    #[must_use]
    pub fn telemetry(&self) -> crate::FirmwareMotorTelemetry {
        crate::FirmwareMotorTelemetry::new()
    }

    /// Return the firmware motor-control capability handle.
    #[must_use]
    pub fn motor(&self) -> crate::FirmwareMotorOutput {
        crate::FirmwareMotorOutput::new()
    }

    /// Return typed controller input and output-safety state.
    #[must_use]
    pub fn inputs(&self) -> crate::FirmwareInputs {
        crate::FirmwareInputs::new()
    }

    /// Return the typed live firmware settings capability.
    #[must_use]
    pub fn settings(&self) -> crate::FirmwareSettings {
        crate::FirmwareSettings::new()
    }

    /// Inspect observed VESC firmware ABI capabilities.
    #[must_use]
    pub fn capabilities(&self) -> crate::FirmwareCapabilities {
        crate::FirmwareCapabilities::current()
    }

    /// Construct firmware capabilities backed by the live VESC package ABI.
    #[cfg(not(target_arch = "arm"))]
    #[must_use]
    pub(crate) fn new() -> Self {
        Self {}
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn from_gpio_leases(
        gpio_leases: Option<&'static core::sync::atomic::AtomicU32>,
    ) -> Self {
        Self { gpio_leases }
    }
}

/// Runtime context passed to firmware package threads that do not need package state.
pub struct StatelessThreadContext {
    threads: FirmwareThreadControl,
    #[cfg(target_arch = "arm")]
    gpio_leases: Option<&'static core::sync::atomic::AtomicU32>,
}

impl StatelessThreadContext {
    /// Access firmware capabilities during a stateless thread.
    #[must_use]
    pub fn firmware(&self) -> Firmware {
        #[cfg(target_arch = "arm")]
        {
            Firmware::from_gpio_leases(self.gpio_leases)
        }
        #[cfg(not(target_arch = "arm"))]
        {
            Firmware::new()
        }
    }

    /// Return the firmware thread control capability.
    #[must_use]
    pub fn threads(&self) -> FirmwareThreadControl {
        self.threads
    }

    /// Run one slow or potentially re-entrant firmware-effect phase.
    pub fn with_effects<R>(
        &mut self,
        operation: impl for<'effects> FnOnce(&'effects crate::FirmwareEffects) -> R,
    ) -> R {
        #[cfg(all(not(test), target_arch = "arm"))]
        {
            crate::FirmwareEffects::with_gpio_leases(self.gpio_leases, operation)
        }
        #[cfg(not(all(not(test), target_arch = "arm")))]
        {
            crate::FirmwareEffects::with(operation)
        }
    }

    fn with_gpio_leases(gpio_leases: Option<&'static core::sync::atomic::AtomicU32>) -> Self {
        #[cfg(not(target_arch = "arm"))]
        let _ = gpio_leases;
        Self {
            threads: FirmwareThreadControl::new(),
            #[cfg(target_arch = "arm")]
            gpio_leases,
        }
    }
}

/// Runtime context passed to a typed firmware package thread.
pub struct ThreadContext<S: PackageRuntimeState> {
    state: NonNull<S>,
    #[cfg(all(not(test), target_arch = "arm"))]
    gpio_leases: Option<&'static core::sync::atomic::AtomicU32>,
}

impl<S: PackageRuntimeState> ThreadContext<S> {
    /// Build a thread context backed by the live VESC package ABI.
    #[cfg(all(not(test), target_arch = "arm"))]
    fn from_entry(state: NonNull<S>) -> Self {
        // SAFETY: `state` is the live package state allocated with a
        // `FirmwareRuntime` header immediately preceding `S`.
        let gpio_leases = unsafe { crate::runtime::firmware_runtime_gpio_leases(state) };
        Self { state, gpio_leases }
    }

    #[cfg(all(not(test), not(target_arch = "arm")))]
    fn from_entry(state: NonNull<S>) -> Self {
        Self { state }
    }

    #[cfg(test)]
    fn test(state: NonNull<S>) -> Self {
        Self { state }
    }

    /// Run a closure with shared read-only package-state access.
    #[must_use]
    pub fn with_state<R>(
        &mut self,
        operation: impl for<'state> FnOnce(&'state S) -> R,
    ) -> Option<R> {
        let expected = crate::runtime::ExpectedState::Exact(self.state);
        #[cfg(not(target_arch = "arm"))]
        {
            S::runtime_store().with_expected(expected, operation)
        }
        #[cfg(target_arch = "arm")]
        {
            crate::PackageStateStore::<S>::with_expected(expected, operation)
        }
    }

    /// Run a closure with exclusive package-state access.
    #[must_use]
    pub fn with_state_mut<R>(
        &mut self,
        operation: impl for<'state> FnOnce(&'state mut S) -> R,
    ) -> Option<R> {
        let expected = crate::runtime::ExpectedState::Exact(self.state);
        #[cfg(not(target_arch = "arm"))]
        {
            S::runtime_store().with_expected_mut(expected, operation)
        }
        #[cfg(target_arch = "arm")]
        {
            crate::PackageStateStore::<S>::with_expected_mut(expected, operation)
        }
    }

    /// Run one slow or potentially re-entrant firmware-effect phase.
    ///
    /// The exclusive context borrow prevents safe code from nesting this
    /// permission inside [`Self::with_state_mut`] or vice versa.
    pub fn with_effects<R>(
        &mut self,
        operation: impl for<'effects> FnOnce(&'effects crate::FirmwareEffects) -> R,
    ) -> R {
        #[cfg(all(not(test), target_arch = "arm"))]
        {
            crate::FirmwareEffects::with_gpio_leases(self.gpio_leases, operation)
        }
        #[cfg(not(all(not(test), target_arch = "arm")))]
        {
            crate::FirmwareEffects::with(operation)
        }
    }

    /// Return firmware capabilities for this package thread.
    #[must_use]
    pub fn firmware(&self) -> Firmware {
        #[cfg(target_arch = "arm")]
        {
            Firmware::from_gpio_leases(self.gpio_leases)
        }
        #[cfg(not(target_arch = "arm"))]
        {
            Firmware::new()
        }
    }
}

/// Rust implementation for a firmware package thread.
///
/// Implementors may hold owned thread-local state in `Self` (initialized via
/// [`Self::init`], which defaults to [`Default::default`]) and access shared
/// package state through [`ThreadContext`].
pub trait FirmwareThread: Default {
    /// Package state type passed as the thread argument.
    type State: PackageRuntimeState;

    /// Construct thread-local state before entering [`Self::run`].
    #[must_use]
    fn init() -> Self {
        Self::default()
    }

    /// Run the thread body.
    fn run(self, ctx: &mut ThreadContext<Self::State>);
}

/// Rust implementation for a firmware package thread that does not need package state.
pub trait StatelessFirmwareThread: Default {
    /// Construct thread-local state before entering [`Self::run`].
    #[must_use]
    fn init() -> Self {
        Self::default()
    }

    /// Run the thread body.
    fn run(self, ctx: &mut StatelessThreadContext);
}

const RETURNED_THREAD_POLL_INTERVAL: Duration = Duration::from_millis(1);
// `US2ST` in VESC's ChibiOS uses 32-bit arithmetic at 10 kHz.
const VESC_MAX_SAFE_SLEEP_MICROS: u32 = (u32::MAX - 999_999) / 10_000;

fn wait_for_firmware_termination(threads: &impl FirmwareThreads) {
    while !threads.should_terminate() {
        threads.sleep_for(RETURNED_THREAD_POLL_INTERVAL);
    }
}

fn run_firmware_thread_until_terminated<T: FirmwareThread>(
    mut context: ThreadContext<T::State>,
    threads: &impl FirmwareThreads,
) {
    T::init().run(&mut context);
    wait_for_firmware_termination(threads);
}

fn run_stateless_firmware_thread_until_terminated<T: StatelessFirmwareThread>(
    mut context: StatelessThreadContext,
    threads: &impl FirmwareThreads,
) {
    T::init().run(&mut context);
    wait_for_firmware_termination(threads);
}

/// Firmware ABI trampoline for a typed package thread.
///
/// # Safety
///
/// `arg` must point to the live package state installed in `T::State::runtime_store()`.
pub(crate) unsafe extern "C" fn firmware_thread_entry<T: FirmwareThread>(arg: *mut c_void) {
    let Some(state) = NonNull::new(arg.cast::<T::State>()) else {
        return;
    };
    #[cfg(test)]
    {
        let mut ctx = ThreadContext::test(state);
        T::init().run(&mut ctx);
    }
    #[cfg(not(test))]
    run_firmware_thread_until_terminated::<T>(
        ThreadContext::from_entry(state),
        &ThreadApi::new(RealThreadBindings),
    );
}

/// Firmware ABI trampoline for a typed package thread without package state.
///
/// # Safety
///
/// `arg` must be null or point to the package runtime's shared `'static` GPIO lease bitmap.
pub(crate) unsafe extern "C" fn stateless_firmware_thread_entry<T: StatelessFirmwareThread>(
    arg: *mut c_void,
) {
    #[cfg(test)]
    {
        let _ = arg;
        let mut ctx = StatelessThreadContext::with_gpio_leases(None);
        T::init().run(&mut ctx);
    }
    #[cfg(not(test))]
    {
        #[cfg(target_arch = "arm")]
        let leases = NonNull::new(arg.cast::<core::sync::atomic::AtomicU32>())
            // SAFETY: `ThreadSpec::stateless` supplies either null or the
            // runtime's `'static` `gpio_leases` pointer.
            .map(|ptr| unsafe { &*ptr.as_ptr().cast_const() });
        #[cfg(not(target_arch = "arm"))]
        let leases = {
            let _ = arg;
            None
        };
        run_stateless_firmware_thread_until_terminated::<T>(
            StatelessThreadContext::with_gpio_leases(leases),
            &ThreadApi::new(RealThreadBindings),
        );
    }
}

/// Firmware-owned native package thread handle.
#[derive(Debug, PartialEq, Eq)]
pub(crate) struct ThreadHandle(NonNull<c_void>);

// SAFETY: this is an opaque firmware thread identity. Moving ownership of the
// handle does not move or access the firmware thread itself.
unsafe impl Send for ThreadHandle {}

impl ThreadHandle {
    pub(crate) unsafe fn from_firmware(thread: *mut c_void) -> Option<Self> {
        NonNull::new(thread).map(Self)
    }

    /// Return the raw firmware thread handle.
    pub(crate) const fn as_ptr(&self) -> *mut c_void {
        self.0.as_ptr()
    }
}

/// A static name assigned to a firmware thread.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct ThreadName(&'static [u8]);

impl ThreadName {
    /// Build a name from the terminated storage generated by `thread_name!`.
    #[doc(hidden)]
    #[must_use]
    pub const fn __from_terminated(name: &'static str) -> Option<Self> {
        match CStr::from_bytes_with_nul(name.as_bytes()) {
            Ok(_) => Some(Self(name.as_bytes())),
            Err(_) => None,
        }
    }

    /// Supply a type-correct value for the unreachable invalid macro branch.
    #[doc(hidden)]
    #[must_use]
    pub const fn __invalid() -> Self {
        Self(b"invalid-thread\0")
    }

    /// Return the name without its private ABI terminator.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        let bytes = self.0.strip_suffix(&[0]).unwrap_or(self.0);
        // SAFETY: the macro support hook accepts only valid C strings built
        // from UTF-8 Rust string literals.
        unsafe { core::str::from_utf8_unchecked(bytes) }
    }

    pub(crate) const fn as_cstr(self) -> &'static CStr {
        // SAFETY: the macro support hook validates the terminating NUL byte.
        unsafe { CStr::from_bytes_with_nul_unchecked(self.0) }
    }
}

/// Failure returned when firmware rejects a thread operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ThreadError {
    /// The requested thread priority is not supported by this firmware.
    PriorityUnsupported,
}

impl core::fmt::Display for ThreadError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("firmware does not support the requested thread priority")
    }
}

impl core::error::Error for ThreadError {}

/// Create a checked static firmware thread name from a Rust string literal.
#[macro_export]
macro_rules! thread_name {
    ($name:literal) => {
        const {
            const NAME: Option<$crate::ThreadName> =
                $crate::ThreadName::__from_terminated(concat!($name, "\0"));
            // A mismatched array length makes an embedded NUL a compile error
            // without placing a panic path in the package binary.
            const _: [(); 1] = [(); NAME.is_some() as usize];
            match NAME {
                Some(name) => name,
                None => $crate::ThreadName::__invalid(),
            }
        }
    };
}

/// `ChibiOS` working-area size passed to a firmware thread in bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ThreadWorkingAreaSize(usize);

/// Invalid `ChibiOS` thread working-area size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ThreadWorkingAreaSizeError {
    /// The working area cannot hold `ChibiOS`'s required thread metadata and stack.
    TooSmall,
    /// The working-area byte count does not satisfy `ChibiOS` alignment.
    Misaligned,
}

impl core::fmt::Display for ThreadWorkingAreaSizeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::TooSmall => "thread working area must be at least 416 bytes",
            Self::Misaligned => "thread working area must be a multiple of 8 bytes",
        })
    }
}

impl core::error::Error for ThreadWorkingAreaSizeError {}

impl ThreadWorkingAreaSize {
    const F407_OVERHEAD_BYTES: usize = 416;
    const MIN_BYTES: usize = Self::F407_OVERHEAD_BYTES;
    const WORKING_AREA_ALIGNMENT_BYTES: usize = 8;

    /// Build a working-area size at compile time from its firmware byte count.
    ///
    /// # Panics
    ///
    /// Panics if `bytes` is smaller than 416 bytes or not a multiple of 8 bytes.
    #[must_use]
    #[cfg_attr(
        not(test),
        expect(
            clippy::panic,
            reason = "compile-time validated constant constructor; runtime callers use try_from_bytes"
        )
    )]
    pub const fn new_const(bytes: usize) -> Self {
        match Self::try_from_bytes(bytes) {
            Ok(size) => size,
            Err(ThreadWorkingAreaSizeError::TooSmall) => {
                panic!("thread working area must be at least 416 bytes")
            }
            Err(ThreadWorkingAreaSizeError::Misaligned) => {
                panic!("thread working area must be a multiple of 8 bytes")
            }
        }
    }

    /// Build a working-area size from its firmware byte count.
    ///
    /// # Errors
    ///
    /// Returns an error when `bytes` is too small or incorrectly aligned.
    pub const fn try_from_bytes(bytes: usize) -> Result<Self, ThreadWorkingAreaSizeError> {
        if bytes < Self::MIN_BYTES {
            return Err(ThreadWorkingAreaSizeError::TooSmall);
        }
        if !bytes.is_multiple_of(Self::WORKING_AREA_ALIGNMENT_BYTES) {
            return Err(ThreadWorkingAreaSizeError::Misaligned);
        }
        Ok(Self(bytes))
    }

    pub(crate) const fn bytes(self) -> usize {
        self.0
    }

    /// Return ordinary call-stack capacity on the pinned VESC F407 `ChibiOS` layout.
    ///
    /// VESC passes package thread sizes directly to `chThdCreateStatic`, so the
    /// supplied working area also contains the thread metadata, saved ARM/FPU
    /// contexts, and interrupt reserve.
    #[must_use]
    pub const fn usable_stack_bytes(self) -> usize {
        self.0 - Self::F407_OVERHEAD_BYTES
    }
}

impl TryFrom<usize> for ThreadWorkingAreaSize {
    type Error = ThreadWorkingAreaSizeError;

    fn try_from(bytes: usize) -> Result<Self, Self::Error> {
        Self::try_from_bytes(bytes)
    }
}

/// Typed firmware thread spawn settings.
#[derive(Debug)]
pub struct ThreadSpec<S: 'static = ()> {
    entry: ThreadEntry,
    stack_size: ThreadWorkingAreaSize,
    name: ThreadName,
    argument: ThreadArgument,
    _state: PhantomData<fn(&mut S)>,
}

#[derive(Debug, Clone, Copy)]
enum ThreadArgument {
    PackageState,
    GpioLeases,
    #[cfg(test)]
    None,
}

impl<S: 'static> Copy for ThreadSpec<S> {}

impl<S: 'static> Clone for ThreadSpec<S> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<S: 'static> ThreadSpec<S> {
    /// Build spawn settings for a typed firmware thread.
    pub fn new<T>(stack_size: ThreadWorkingAreaSize, name: ThreadName) -> Self
    where
        T: FirmwareThread<State = S>,
    {
        Self::from_entry(
            firmware_thread_entry::<T>,
            stack_size,
            name,
            ThreadArgument::PackageState,
        )
    }

    /// Build spawn settings for a typed firmware thread that ignores package state.
    pub fn stateless<T>(stack_size: ThreadWorkingAreaSize, name: ThreadName) -> Self
    where
        T: StatelessFirmwareThread,
    {
        Self::from_entry(
            stateless_firmware_thread_entry::<T>,
            stack_size,
            name,
            ThreadArgument::GpioLeases,
        )
    }

    /// Build spawn settings from a raw firmware thread entrypoint.
    const fn from_entry(
        entry: ThreadEntry,
        stack_size: ThreadWorkingAreaSize,
        name: ThreadName,
        argument: ThreadArgument,
    ) -> Self {
        Self {
            entry,
            stack_size,
            name,
            argument,
            _state: PhantomData,
        }
    }

    #[cfg(test)]
    pub(crate) const fn from_stateful_entry(
        entry: ThreadEntry,
        stack_size: ThreadWorkingAreaSize,
        name: ThreadName,
    ) -> Self {
        Self::from_entry(entry, stack_size, name, ThreadArgument::PackageState)
    }

    #[cfg(test)]
    pub(crate) const fn from_stateless_entry(
        entry: ThreadEntry,
        stack_size: ThreadWorkingAreaSize,
        name: ThreadName,
    ) -> Self {
        Self::from_entry(entry, stack_size, name, ThreadArgument::None)
    }
}

pub(crate) const MAX_PACKAGE_THREADS: usize = 20;

#[derive(Debug, PartialEq, Eq)]
pub(crate) struct ThreadGroup {
    handles: [Option<ThreadHandle>; MAX_PACKAGE_THREADS],
}

impl ThreadGroup {
    fn new() -> Self {
        Self {
            handles: [const { None }; MAX_PACKAGE_THREADS],
        }
    }

    #[cfg(test)]
    pub(crate) fn from_handles<const N: usize>(handles: [ThreadHandle; N]) -> Self {
        assert!(N <= MAX_PACKAGE_THREADS);
        let mut group = Self::new();
        for (slot, handle) in group.handles.iter_mut().zip(handles) {
            *slot = Some(handle);
        }
        group
    }

    pub(crate) fn terminate_reverse<B: ThreadBindings>(self, threads: &ThreadApi<B>) {
        self.handles
            .into_iter()
            .rev()
            .flatten()
            .for_each(|thread| threads.request_terminate(thread));
    }
}

/// Typed firmware thread operations available to package code.
pub trait FirmwareThreads: private::FirmwareThreads {
    /// Return whether the current package thread should terminate.
    fn should_terminate(&self) -> bool;

    /// Sleep the current package thread for a duration.
    fn sleep_for(&self, duration: Duration);

    /// Sleep the current package thread for a number of microseconds.
    fn sleep_for_micros(&self, micros: u64);

    /// Set the current package thread priority when supported by firmware.
    ///
    /// # Errors
    ///
    /// Returns [`ThreadError`] when firmware does not support or rejects the operation.
    fn set_priority(&self, priority: ThreadPriority) -> Result<(), ThreadError>;
}

/// Binding surface for VESC native package thread functions.
pub trait ThreadBindings {
    /// Spawn a firmware thread.
    ///
    /// # Safety
    ///
    /// `entry`, `name`, and `arg` must remain valid for the duration required
    /// by the firmware `spawn` call. `arg` must point to state that outlives
    /// the spawned thread.
    unsafe fn spawn(
        &self,
        entry: ThreadEntry,
        stack_bytes: usize,
        name: *const c_char,
        arg: *mut c_void,
    ) -> *mut c_void;

    /// Ask a firmware thread to terminate.
    fn request_terminate(&self, thread: ThreadHandle);

    /// Return whether the current package thread should terminate.
    fn should_terminate(&self) -> bool;

    /// Sleep the current package thread for a number of microseconds.
    fn sleep_us(&self, micros: u32);

    /// Set the current package thread priority when firmware exposes the slot.
    fn set_priority(&self, priority: ThreadPriority) -> bool;
}

impl<B: ThreadBindings + ?Sized> ThreadBindings for &B {
    unsafe fn spawn(
        &self,
        entry: ThreadEntry,
        stack_bytes: usize,
        name: *const c_char,
        arg: *mut c_void,
    ) -> *mut c_void {
        // SAFETY: the caller supplied firmware-compatible entry and name
        // pointers, plus state that outlives the spawned thread.
        unsafe { (*self).spawn(entry, stack_bytes, name, arg) }
    }

    fn request_terminate(&self, thread: ThreadHandle) {
        (*self).request_terminate(thread);
    }

    fn should_terminate(&self) -> bool {
        (*self).should_terminate()
    }

    fn sleep_us(&self, micros: u32) {
        (*self).sleep_us(micros);
    }

    fn set_priority(&self, priority: ThreadPriority) -> bool {
        (*self).set_priority(priority)
    }
}

/// Thread binding implementation that forwards to the live firmware ABI.
#[derive(Debug, Clone, Copy)]
pub struct RealThreadBindings;

impl ThreadBindings for RealThreadBindings {
    unsafe fn spawn(
        &self,
        entry: ThreadEntry,
        stack_bytes: usize,
        name: *const c_char,
        arg: *mut c_void,
    ) -> *mut c_void {
        // SAFETY: the caller guarantees `entry`, `name`, and `arg` satisfy
        // VESC's `spawn` C ABI contract for the spawned thread's lifetime.
        unsafe { crate::ffi::vesc_spawn(entry, stack_bytes, name, arg) }
    }

    fn request_terminate(&self, thread: ThreadHandle) {
        // SAFETY: `thread` is a live handle returned by `vesc_spawn` and owned
        // by the caller's `FirmwareThread`.
        unsafe { crate::ffi::vesc_request_terminate(thread.as_ptr()) };
    }

    fn should_terminate(&self) -> bool {
        // SAFETY: `vesc_should_terminate` takes no pointers and queries the
        // current firmware thread's termination flag.
        unsafe { crate::ffi::vesc_should_terminate() }
    }

    fn sleep_us(&self, micros: u32) {
        // SAFETY: `vesc_sleep_us` takes a scalar microsecond duration with no
        // pointer preconditions.
        unsafe { crate::ffi::vesc_sleep_us(micros) };
    }

    fn set_priority(&self, priority: ThreadPriority) -> bool {
        // SAFETY: `vesc_thread_set_priority` takes a validated scalar priority
        // with no pointer preconditions.
        unsafe { crate::ffi::vesc_thread_set_priority(priority.as_i8().into()) }
    }
}

/// High-level firmware thread API built on a binding implementation.
#[derive(Debug, Clone, Copy)]
pub struct ThreadApi<B> {
    bindings: B,
}

impl<B: ThreadBindings> private::FirmwareThreads for ThreadApi<B> {}

impl<B: ThreadBindings> FirmwareThreads for ThreadApi<B> {
    fn should_terminate(&self) -> bool {
        self.should_terminate()
    }

    fn sleep_for(&self, duration: Duration) {
        self.sleep_for(duration);
    }

    fn sleep_for_micros(&self, micros: u64) {
        self.sleep_for_micros(micros);
    }

    fn set_priority(&self, priority: ThreadPriority) -> Result<(), ThreadError> {
        self.set_priority(priority)
    }
}

impl<B: ThreadBindings> ThreadApi<B> {
    /// Construct a new firmware thread API wrapper.
    pub fn new(bindings: B) -> Self {
        Self { bindings }
    }

    /// Spawn firmware threads in order, terminating the started subset if one cannot start.
    ///
    /// C map: Float Out Boy passes its position-independent thread and string addresses
    /// directly to spawn at third_party/float-out-boy/src/main.c:2438-2444.
    /// VESC's `lib_request_terminate` does not return until the thread has
    /// terminated (`lispBM/lispif_c_lib.c:126-145`).
    ///
    /// The 20-slot limit is shared by all native libraries in firmware. This
    /// local bound only prevents one start operation from exceeding that hard
    /// ceiling; firmware remains authoritative when other libraries use slots.
    pub(crate) fn spawn_threads<S, const N: usize>(
        &self,
        specs: [ThreadSpec<S>; N],
        state: NonNull<S>,
    ) -> Option<ThreadGroup> {
        const {
            assert!(
                N <= MAX_PACKAGE_THREADS,
                "cannot spawn more than MAX_PACKAGE_THREADS (20) threads in one call"
            );
        }
        let mut threads = ThreadGroup::new();
        for (slot, spec) in threads.handles.iter_mut().zip(specs) {
            let arg = match spec.argument {
                ThreadArgument::PackageState => state.as_ptr().cast::<c_void>(),
                ThreadArgument::GpioLeases => {
                    #[cfg(target_arch = "arm")]
                    {
                        // SAFETY: `state` is the runtime-installed package state for this group.
                        unsafe {
                            crate::runtime::firmware_runtime_untyped_gpio_leases(state.cast())
                        }
                        .map_or(core::ptr::null_mut(), |leases| {
                            core::ptr::from_ref(leases).cast_mut().cast::<c_void>()
                        })
                    }
                    #[cfg(not(target_arch = "arm"))]
                    {
                        core::ptr::null_mut()
                    }
                }
                #[cfg(test)]
                ThreadArgument::None => core::ptr::null_mut(),
            };
            // C map: lispif_spawn consumes the runtime entry, name, and
            // argument addresses unchanged at
            // third_party/vesc/lispBM/lispif_c_lib.c:98-125.
            // SAFETY: each spec contains static entry/name pointers, and `arg`
            // is either null or the live package state for this thread group.
            let thread = unsafe {
                self.bindings.spawn(
                    spec.entry,
                    spec.stack_size.bytes(),
                    spec.name.as_cstr().as_ptr(),
                    arg,
                )
            };
            // SAFETY: firmware returns null or an opaque live thread handle.
            let Some(handle) = (unsafe { ThreadHandle::from_firmware(thread) }) else {
                threads.terminate_reverse(self);
                return None;
            };
            *slot = Some(handle);
        }
        Some(threads)
    }

    /// Ask a firmware thread to terminate.
    fn request_terminate(&self, thread: ThreadHandle) {
        self.bindings.request_terminate(thread);
    }

    /// Return whether the current package thread should terminate.
    pub fn should_terminate(&self) -> bool {
        self.bindings.should_terminate()
    }

    /// Sleep the current package thread for a duration.
    ///
    /// Float Out Boy's main runtime thread sleeps with `VESC_IF->sleep_us` at
    /// `src/main.c:1080`.
    pub fn sleep_for(&self, duration: Duration) {
        let mut secs = duration.as_secs();
        let mut rem_micros = duration.subsec_nanos().div_ceil(1_000);
        while secs != 0 || rem_micros != 0 {
            if rem_micros < VESC_MAX_SAFE_SLEEP_MICROS && secs != 0 {
                secs -= 1;
                rem_micros += 1_000_000;
            }
            let chunk = rem_micros.min(VESC_MAX_SAFE_SLEEP_MICROS);
            self.bindings.sleep_us(chunk);
            rem_micros -= chunk;
        }
    }

    /// Sleep the current package thread for a checked number of microseconds.
    ///
    /// VESC's native sleep slot accepts a 32-bit count. Long waits are split
    /// into safe chunks so package code cannot silently truncate a duration.
    pub fn sleep_for_micros(&self, mut micros: u64) {
        let max = u64::from(VESC_MAX_SAFE_SLEEP_MICROS);
        while micros != 0 {
            let chunk = u32::try_from(micros.min(max)).unwrap_or(VESC_MAX_SAFE_SLEEP_MICROS);
            self.bindings.sleep_us(chunk);
            micros = micros.saturating_sub(u64::from(chunk));
        }
    }

    /// Set the current package thread priority when supported by firmware.
    ///
    /// Float Out Boy lowers `aux_thd` priority with optional
    /// `VESC_IF->thread_set_priority(-1)` at `src/main.c:1133-1135`; the ABI
    /// slot is declared at `vesc_pkg_lib/vesc_c_if.h:670`.
    pub fn set_priority(&self, priority: ThreadPriority) -> Result<(), ThreadError> {
        self.bindings
            .set_priority(priority)
            .then_some(())
            .ok_or(ThreadError::PriorityUnsupported)
    }
}

#[cfg(test)]
/// Thread test support.
pub mod test_support {
    use super::{ThreadBindings, ThreadEntry, ThreadHandle};
    use crate::types::ThreadPriority;
    use core::cell::Cell;
    use core::ffi::{c_char, c_void};

    /// Private fake binding implementation used by SDK tests.
    pub(crate) struct FakeThreadBindings {
        /// Number of spawn calls observed.
        pub(crate) spawn_calls: Cell<usize>,
        /// Number of terminate calls observed.
        pub(crate) terminate_calls: Cell<usize>,
        /// Number of should-terminate calls observed.
        pub(crate) should_terminate_calls: Cell<usize>,
        /// Number of sleep calls observed.
        pub(crate) sleep_calls: Cell<usize>,
        /// Number of priority calls observed.
        pub(crate) priority_calls: Cell<usize>,
        /// Spawn stack sizes by call order.
        pub(crate) spawn_stacks: Cell<[usize; 3]>,
        /// Spawn names by call order.
        pub(crate) spawn_names: Cell<[*const c_char; 3]>,
        /// Spawn args by call order.
        pub(crate) spawn_args: Cell<[usize; 3]>,
        /// Spawn entries by call order.
        pub(crate) spawn_entries: Cell<[usize; 3]>,
        /// Terminated thread handles by call order.
        pub(crate) terminated_threads: Cell<[usize; 3]>,
        /// Sleep durations by call order.
        pub(crate) sleep_micros: Cell<[u32; 8]>,
        /// Thread priorities by call order.
        pub(crate) priorities: Cell<[i8; 2]>,
        spawn_results: Cell<[usize; 3]>,
        should_terminate_result: Cell<bool>,
        should_terminate_after_calls: Cell<usize>,
        priority_result: Cell<bool>,
    }

    impl Default for FakeThreadBindings {
        fn default() -> Self {
            Self::new()
        }
    }

    impl FakeThreadBindings {
        /// Creates fake thread bindings returning three non-null handles.
        pub fn new() -> Self {
            Self::with_spawn_results([1, 2, 3])
        }

        /// Creates fake thread bindings returning explicit raw spawn handles.
        pub fn with_spawn_results(spawn_results: [usize; 3]) -> Self {
            Self {
                spawn_calls: Cell::new(0),
                terminate_calls: Cell::new(0),
                should_terminate_calls: Cell::new(0),
                sleep_calls: Cell::new(0),
                priority_calls: Cell::new(0),
                spawn_stacks: Cell::new([0, 0, 0]),
                spawn_names: Cell::new([core::ptr::null(), core::ptr::null(), core::ptr::null()]),
                spawn_args: Cell::new([0, 0, 0]),
                spawn_entries: Cell::new([0, 0, 0]),
                terminated_threads: Cell::new([0, 0, 0]),
                sleep_micros: Cell::new([0; 8]),
                priorities: Cell::new([0, 0]),
                spawn_results: Cell::new(spawn_results),
                should_terminate_result: Cell::new(false),
                should_terminate_after_calls: Cell::new(usize::MAX),
                priority_result: Cell::new(true),
            }
        }

        pub(crate) fn with_termination_after_checks(self, checks: usize) -> Self {
            self.should_terminate_after_calls.set(checks);
            self
        }

        pub(crate) fn with_priority_result(self, result: bool) -> Self {
            self.priority_result.set(result);
            self
        }
    }

    impl ThreadBindings for FakeThreadBindings {
        unsafe fn spawn(
            &self,
            entry: ThreadEntry,
            stack_bytes: usize,
            name: *const c_char,
            arg: *mut c_void,
        ) -> *mut c_void {
            let call = self.spawn_calls.get();
            self.spawn_calls.set(call + 1);
            let index = call.min(2);

            let mut stacks = self.spawn_stacks.get();
            stacks[index] = stack_bytes;
            self.spawn_stacks.set(stacks);

            let mut names = self.spawn_names.get();
            names[index] = name;
            self.spawn_names.set(names);

            let mut args = self.spawn_args.get();
            args[index] = arg as usize;
            self.spawn_args.set(args);

            let mut entries = self.spawn_entries.get();
            entries[index] = entry as usize;
            self.spawn_entries.set(entries);

            self.spawn_results.get()[index] as *mut c_void
        }

        fn request_terminate(&self, thread: ThreadHandle) {
            let call = self.terminate_calls.get();
            self.terminate_calls.set(call + 1);
            let index = call.min(2);
            let mut threads = self.terminated_threads.get();
            threads[index] = thread.as_ptr() as usize;
            self.terminated_threads.set(threads);
        }

        fn should_terminate(&self) -> bool {
            let calls = self.should_terminate_calls.get() + 1;
            self.should_terminate_calls.set(calls);
            self.should_terminate_result.get() || calls >= self.should_terminate_after_calls.get()
        }

        fn sleep_us(&self, micros: u32) {
            let call = self.sleep_calls.get();
            self.sleep_calls.set(call + 1);
            let index = call.min(7);
            let mut sleeps = self.sleep_micros.get();
            sleeps[index] = micros;
            self.sleep_micros.set(sleeps);
        }

        fn set_priority(&self, priority: ThreadPriority) -> bool {
            let call = self.priority_calls.get();
            self.priority_calls.set(call + 1);
            let index = call.min(1);
            let mut priorities = self.priorities.get();
            priorities[index] = priority.as_i8();
            self.priorities.set(priorities);
            self.priority_result.get()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        ClockApi, FirmwareThread, StatelessFirmwareThread, StatelessThreadContext, ThreadApi,
        ThreadContext, ThreadSpec, ThreadWorkingAreaSize, ThreadWorkingAreaSizeError,
        VESC_MAX_SAFE_SLEEP_MICROS, firmware_thread_entry, stateless_firmware_thread_entry,
    };
    use core::ffi::CStr;
    use core::ffi::c_void;
    use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
    use core::time::Duration;
    use std::boxed::Box;
    use std::sync::Mutex;

    use crate::thread::test_support::FakeThreadBindings;
    use crate::types::ThreadPriority;
    use crate::units::TimestampTicks;

    #[test]
    fn semantic_clock_capability_hides_binding_shape() {
        let bindings = crate::test_support::FakeAppDataBindings::new();
        let clock = ClockApi::new(&bindings);

        assert_eq!(clock.system_timestamp(), TimestampTicks::from_ticks(0));
    }

    #[test]
    fn semantic_thread_capability_hides_binding_shape() {
        fn accepts_semantic_threads(threads: &impl super::FirmwareThreads) -> bool {
            threads.should_terminate()
        }

        let bindings = FakeThreadBindings::new();
        let threads = ThreadApi::new(&bindings);
        assert!(!accepts_semantic_threads(&threads));
    }

    #[test]
    fn sleep_for_stays_within_vesc_chibios_conversion_range() {
        let zero = FakeThreadBindings::new();
        ThreadApi::new(&zero).sleep_for(Duration::ZERO);
        assert_eq!(zero.sleep_calls.get(), 0);

        let sub_microsecond = FakeThreadBindings::new();
        ThreadApi::new(&sub_microsecond).sleep_for(Duration::from_nanos(1));
        assert_eq!(sub_microsecond.sleep_micros.get()[..2], [1, 0]);

        let overflow = FakeThreadBindings::new();
        ThreadApi::new(&overflow).sleep_for(Duration::from_micros(
            u64::from(VESC_MAX_SAFE_SLEEP_MICROS) + 1,
        ));
        assert_eq!(
            overflow.sleep_micros.get()[..2],
            [VESC_MAX_SAFE_SLEEP_MICROS, 1]
        );

        let direct = FakeThreadBindings::new();
        ThreadApi::new(&direct).sleep_for_micros(u64::from(VESC_MAX_SAFE_SLEEP_MICROS) + 1);
        assert_eq!(
            direct.sleep_micros.get()[..2],
            [VESC_MAX_SAFE_SLEEP_MICROS, 1]
        );

        let one_second = FakeThreadBindings::new();
        ThreadApi::new(&one_second).sleep_for(Duration::from_secs(1));
        assert_eq!(
            one_second.sleep_micros.get()[..3],
            [
                VESC_MAX_SAFE_SLEEP_MICROS,
                VESC_MAX_SAFE_SLEEP_MICROS,
                141_208
            ]
        );

        let two_and_a_half = FakeThreadBindings::new();
        ThreadApi::new(&two_and_a_half).sleep_for(Duration::new(2, 500));
        assert_eq!(
            two_and_a_half.sleep_micros.get()[..5],
            [
                VESC_MAX_SAFE_SLEEP_MICROS,
                VESC_MAX_SAFE_SLEEP_MICROS,
                VESC_MAX_SAFE_SLEEP_MICROS,
                VESC_MAX_SAFE_SLEEP_MICROS,
                282_417
            ]
        );
    }

    #[test]
    fn thread_priority_forwards_checked_values_and_reports_absence() {
        let supported = FakeThreadBindings::new();
        let priority = ThreadPriority::try_new(5).expect("priority is in the ABI range");
        assert_eq!(ThreadApi::new(&supported).set_priority(priority), Ok(()));
        assert_eq!(supported.priority_calls.get(), 1);
        assert_eq!(supported.priorities.get()[0], 5);

        let unsupported = FakeThreadBindings::new().with_priority_result(false);
        assert_eq!(
            ThreadApi::new(&unsupported).set_priority(priority),
            Err(super::ThreadError::PriorityUnsupported)
        );
        assert_eq!(unsupported.priority_calls.get(), 1);
    }

    static RUN_CALLS: AtomicUsize = AtomicUsize::new(0);
    static OBSERVED_STATE: AtomicU32 = AtomicU32::new(0);
    static RETURNED_STATEFUL_RUNS: AtomicUsize = AtomicUsize::new(0);
    static RETURNED_STATELESS_RUNS: AtomicUsize = AtomicUsize::new(0);
    static THREAD_ENTRY_TEST_LOCK: Mutex<()> = Mutex::new(());
    static THREAD_STATE: crate::PackageStateStore<ThreadState> = crate::PackageStateStore::new();

    struct ThreadState(u32);

    impl crate::PackageRuntimeState for ThreadState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &THREAD_STATE
        }
    }

    #[derive(Default)]
    struct RecordingThread;
    #[derive(Default)]
    struct RecordingStatelessThread;
    #[derive(Default)]
    struct ReturningThread;
    #[derive(Default)]
    struct ReturningStatelessThread;
    struct LocalStateThread {
        increment: u32,
    }

    impl Default for LocalStateThread {
        fn default() -> Self {
            Self { increment: 5 }
        }
    }

    impl FirmwareThread for LocalStateThread {
        type State = ThreadState;

        fn run(mut self, ctx: &mut ThreadContext<Self::State>) {
            self.increment += 2;
            let _ = ctx.with_state_mut(|state| {
                state.0 += self.increment;
                OBSERVED_STATE.store(state.0, Ordering::SeqCst);
            });
        }
    }

    impl FirmwareThread for RecordingThread {
        type State = ThreadState;

        fn run(self, ctx: &mut ThreadContext<Self::State>) {
            RUN_CALLS.fetch_add(1, Ordering::SeqCst);
            let _ = ctx.with_state_mut(|state| {
                state.0 += 1;
                OBSERVED_STATE.store(state.0, Ordering::SeqCst);
            });
        }
    }

    impl StatelessFirmwareThread for RecordingStatelessThread {
        fn run(self, _ctx: &mut StatelessThreadContext) {
            RUN_CALLS.fetch_add(1, Ordering::SeqCst);
        }
    }

    impl FirmwareThread for ReturningThread {
        type State = ThreadState;

        fn run(self, _ctx: &mut ThreadContext<Self::State>) {
            RETURNED_STATEFUL_RUNS.fetch_add(1, Ordering::SeqCst);
        }
    }

    impl StatelessFirmwareThread for ReturningStatelessThread {
        fn run(self, _ctx: &mut StatelessThreadContext) {
            RETURNED_STATELESS_RUNS.fetch_add(1, Ordering::SeqCst);
        }
    }

    #[test]
    fn returned_stateful_thread_waits_for_firmware_termination() {
        RETURNED_STATEFUL_RUNS.store(0, Ordering::SeqCst);
        let bindings = FakeThreadBindings::new().with_termination_after_checks(3);
        let threads = ThreadApi::new(&bindings);
        let state = Box::leak(Box::new(ThreadState(0)));

        super::run_firmware_thread_until_terminated::<ReturningThread>(
            ThreadContext::test(core::ptr::NonNull::from(state)),
            &threads,
        );

        assert_eq!(RETURNED_STATEFUL_RUNS.load(Ordering::SeqCst), 1);
        assert_eq!(bindings.should_terminate_calls.get(), 3);
        assert_eq!(bindings.sleep_calls.get(), 2);
        assert_eq!(bindings.sleep_micros.get()[..2], [1_000, 1_000]);
    }

    #[test]
    fn returned_stateless_thread_waits_for_firmware_termination() {
        RETURNED_STATELESS_RUNS.store(0, Ordering::SeqCst);
        let bindings = FakeThreadBindings::new().with_termination_after_checks(3);
        let threads = ThreadApi::new(&bindings);

        super::run_stateless_firmware_thread_until_terminated::<ReturningStatelessThread>(
            StatelessThreadContext::with_gpio_leases(None),
            &threads,
        );

        assert_eq!(RETURNED_STATELESS_RUNS.load(Ordering::SeqCst), 1);
        assert_eq!(bindings.should_terminate_calls.get(), 3);
        assert_eq!(bindings.sleep_calls.get(), 2);
        assert_eq!(bindings.sleep_micros.get()[..2], [1_000, 1_000]);
    }

    #[test]
    fn thread_working_area_size_accepts_chibios_minimum_and_float_out_boy_sizes() {
        const MIN_SIZE: ThreadWorkingAreaSize = ThreadWorkingAreaSize::new_const(416);
        const FOB_SIZE: ThreadWorkingAreaSize = ThreadWorkingAreaSize::new_const(3_072);

        assert_eq!(MIN_SIZE.bytes(), 416);
        assert_eq!(FOB_SIZE.usable_stack_bytes(), 2_656);
        assert_eq!(
            ThreadWorkingAreaSize::try_from(1_024).unwrap().bytes(),
            1_024
        );
        assert_eq!(
            ThreadWorkingAreaSize::try_from_bytes(416).unwrap().bytes(),
            416
        );
        assert_eq!(
            ThreadWorkingAreaSize::try_from_bytes(1_024)
                .unwrap()
                .bytes(),
            1_024
        );
        assert_eq!(
            ThreadWorkingAreaSize::try_from_bytes(1_536)
                .unwrap()
                .bytes(),
            1_536
        );
    }

    #[test]
    fn thread_working_area_reports_f407_usable_stack_bytes() {
        assert_eq!(
            ThreadWorkingAreaSize::try_from_bytes(1_536)
                .unwrap()
                .usable_stack_bytes(),
            1_120,
        );
        assert_eq!(
            ThreadWorkingAreaSize::try_from_bytes(3_072)
                .unwrap()
                .usable_stack_bytes(),
            2_656,
        );
    }

    #[test]
    fn thread_working_area_size_rejects_undersized_values() {
        assert_eq!(
            ThreadWorkingAreaSize::try_from_bytes(408),
            Err(ThreadWorkingAreaSizeError::TooSmall)
        );
    }

    #[test]
    fn thread_working_area_size_rejects_misaligned_values() {
        assert_eq!(
            ThreadWorkingAreaSize::try_from_bytes(420),
            Err(ThreadWorkingAreaSizeError::Misaligned)
        );
    }

    #[test]
    fn firmware_thread_entry_returns_without_state() {
        let _guard = THREAD_ENTRY_TEST_LOCK.lock().unwrap();
        RUN_CALLS.store(0, Ordering::SeqCst);
        OBSERVED_STATE.store(0, Ordering::SeqCst);

        // SAFETY: null `arg` causes `firmware_thread_entry` to return without dereferencing.
        unsafe { firmware_thread_entry::<RecordingThread>(core::ptr::null_mut()) };

        assert_eq!(RUN_CALLS.load(Ordering::SeqCst), 0);
        assert_eq!(OBSERVED_STATE.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn firmware_thread_entry_passes_typed_state_through_context() {
        let _guard = THREAD_ENTRY_TEST_LOCK.lock().unwrap();
        RUN_CALLS.store(0, Ordering::SeqCst);
        OBSERVED_STATE.store(0, Ordering::SeqCst);
        let state = Box::leak(Box::new(ThreadState(41)));
        // SAFETY: `state` is leaked and remains live until `THREAD_STATE.clear()`.
        assert!(unsafe { THREAD_STATE.install(state) });

        // SAFETY: `state` is the installed live `ThreadState` matching `RecordingThread`.
        unsafe {
            firmware_thread_entry::<RecordingThread>(core::ptr::from_mut(state).cast::<c_void>());
        }

        assert_eq!(RUN_CALLS.load(Ordering::SeqCst), 1);
        THREAD_STATE.clear();
        assert_eq!(state.0, 42);
        assert_eq!(OBSERVED_STATE.load(Ordering::SeqCst), 42);
    }

    #[test]
    fn firmware_thread_supports_owned_thread_local_state() {
        let _guard = THREAD_ENTRY_TEST_LOCK.lock().unwrap();
        OBSERVED_STATE.store(0, Ordering::SeqCst);
        let state = Box::leak(Box::new(ThreadState(10)));
        // SAFETY: `state` is leaked and remains live until `THREAD_STATE.clear()`.
        assert!(unsafe { THREAD_STATE.install(state) });

        // SAFETY: `state` is the installed live `ThreadState` matching `LocalStateThread`.
        unsafe {
            firmware_thread_entry::<LocalStateThread>(core::ptr::from_mut(state).cast::<c_void>());
        }

        THREAD_STATE.clear();
        assert_eq!(state.0, 17);
        assert_eq!(OBSERVED_STATE.load(Ordering::SeqCst), 17);
    }

    #[test]
    fn stateless_firmware_thread_entry_ignores_raw_arg() {
        let _guard = THREAD_ENTRY_TEST_LOCK.lock().unwrap();
        RUN_CALLS.store(0, Ordering::SeqCst);
        OBSERVED_STATE.store(0, Ordering::SeqCst);

        // SAFETY: `stateless_firmware_thread_entry` ignores its raw argument pointer.
        unsafe {
            stateless_firmware_thread_entry::<RecordingStatelessThread>(core::ptr::null_mut());
        };

        assert_eq!(RUN_CALLS.load(Ordering::SeqCst), 1);
        assert_eq!(OBSERVED_STATE.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn stateless_firmware_thread_entry_ignores_nonnull_raw_arg() {
        let _guard = THREAD_ENTRY_TEST_LOCK.lock().unwrap();
        RUN_CALLS.store(0, Ordering::SeqCst);
        OBSERVED_STATE.store(0, Ordering::SeqCst);

        // SAFETY: `stateless_firmware_thread_entry` never dereferences its raw argument.
        unsafe {
            stateless_firmware_thread_entry::<RecordingStatelessThread>(
                core::ptr::without_provenance_mut::<c_void>(0x1234),
            );
        }

        assert_eq!(RUN_CALLS.load(Ordering::SeqCst), 1);
        assert_eq!(OBSERVED_STATE.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn stateless_thread_context_can_run_without_firmware_context() {
        let _guard = THREAD_ENTRY_TEST_LOCK.lock().unwrap();
        RUN_CALLS.store(0, Ordering::SeqCst);

        let mut ctx = StatelessThreadContext::with_gpio_leases(None);
        RecordingStatelessThread::init().run(&mut ctx);

        assert_eq!(RUN_CALLS.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn thread_specs_pass_state_only_to_stateful_threads() {
        let bindings = FakeThreadBindings::with_spawn_results([0x1000, 0x2000, 0x3000]);
        let threads = ThreadApi::new(&bindings);
        let first_name = crate::thread_name!("first");
        let second_name = crate::thread_name!("second");
        let third_name = crate::thread_name!("third");
        let specs = [
            ThreadSpec::from_stateful_entry(
                stateless_firmware_thread_entry::<RecordingStatelessThread>,
                ThreadWorkingAreaSize::try_from_bytes(1_536).unwrap(),
                first_name,
            ),
            ThreadSpec::from_stateless_entry(
                stateless_firmware_thread_entry::<RecordingStatelessThread>,
                ThreadWorkingAreaSize::try_from_bytes(1_024).unwrap(),
                second_name,
            ),
            ThreadSpec::from_stateless_entry(
                stateless_firmware_thread_entry::<RecordingStatelessThread>,
                ThreadWorkingAreaSize::try_from_bytes(768).unwrap(),
                third_name,
            ),
        ];
        let entries = specs.map(|spec| spec.entry as usize);
        let mut state = 7_u32;
        let state_arg = core::ptr::from_mut(&mut state).cast::<c_void>() as usize;

        let handles = threads.spawn_threads(specs, core::ptr::NonNull::from(&mut state));

        assert_eq!(
            handles
                .as_ref()
                .and_then(|group| group.handles[0].as_ref())
                .map(super::ThreadHandle::as_ptr),
            Some(0x1000 as *mut c_void)
        );
        assert_eq!(
            handles
                .as_ref()
                .and_then(|group| group.handles[2].as_ref())
                .map(super::ThreadHandle::as_ptr),
            Some(0x3000 as *mut c_void)
        );
        assert_eq!(
            handles
                .as_ref()
                .and_then(|group| group.handles[1].as_ref())
                .map(super::ThreadHandle::as_ptr),
            Some(0x2000 as *mut c_void)
        );
        assert_eq!(bindings.spawn_calls.get(), 3);
        assert_eq!(bindings.spawn_entries.get(), entries);
        assert_eq!(bindings.spawn_stacks.get(), [1_536, 1_024, 768]);
        assert_eq!(
            bindings.spawn_names.get().map(|name| {
                // SAFETY: `spawn_names` records the static NUL-terminated `ThreadName` pointers.
                unsafe { CStr::from_ptr(name) }
            }),
            [
                first_name.as_cstr(),
                second_name.as_cstr(),
                third_name.as_cstr()
            ]
        );
        assert_eq!(bindings.spawn_args.get(), [state_arg, 0, 0]);
        assert_eq!(bindings.terminate_calls.get(), 0);
    }

    #[test]
    fn thread_specs_terminate_started_threads_when_a_later_spawn_fails() {
        let bindings = FakeThreadBindings::with_spawn_results([0x1000, 0x2000, 0]);
        let threads = ThreadApi::new(&bindings);
        let specs = [
            ThreadSpec::from_stateful_entry(
                stateless_firmware_thread_entry::<RecordingStatelessThread>,
                ThreadWorkingAreaSize::try_from_bytes(1_536).unwrap(),
                crate::thread_name!("first"),
            ),
            ThreadSpec::from_stateless_entry(
                stateless_firmware_thread_entry::<RecordingStatelessThread>,
                ThreadWorkingAreaSize::try_from_bytes(1_024).unwrap(),
                crate::thread_name!("second"),
            ),
            ThreadSpec::from_stateless_entry(
                stateless_firmware_thread_entry::<RecordingStatelessThread>,
                ThreadWorkingAreaSize::try_from_bytes(768).unwrap(),
                crate::thread_name!("third"),
            ),
        ];
        let mut state = 7_u32;

        let handles = threads.spawn_threads(specs, core::ptr::NonNull::from(&mut state));

        assert_eq!(handles, None);
        assert_eq!(bindings.spawn_calls.get(), 3);
        assert_eq!(bindings.terminate_calls.get(), 2);
        assert_eq!(bindings.terminated_threads.get(), [0x2000, 0x1000, 0]);
    }

    #[test]
    fn thread_name_exposes_rust_text_without_abi_terminator() {
        let name = crate::thread_name!("Float Out Boy Main");

        assert_eq!(name.as_str(), "Float Out Boy Main");
        assert_eq!(
            super::ThreadName::__from_terminated("Float Out Boy Main\0")
                .map(super::ThreadName::as_str),
            Some("Float Out Boy Main")
        );
        assert!(super::ThreadName::__from_terminated("Float Out Boy Main").is_none());
        assert!(super::ThreadName::__from_terminated("Float Out Boy\0 Main\0").is_none());
    }
}
