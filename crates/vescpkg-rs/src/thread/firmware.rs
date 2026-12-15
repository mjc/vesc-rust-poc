use core::ffi::c_void;
use core::ptr::NonNull;
use core::time::Duration;

use super::{FirmwareThreads, RealThreadBindings, ThreadApi, ThreadError, private};
use crate::PackageRuntimeState;
use crate::clock::FirmwareClock;
use crate::types::ThreadPriority;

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

#[cfg(feature = "embedded-hal")]
impl embedded_hal::delay::DelayNs for FirmwareThreadControl {
    fn delay_ns(&mut self, ns: u32) {
        self.api
            .delay_micros_at_least(u64::from(ns.div_ceil(1_000)));
    }

    fn delay_us(&mut self, us: u32) {
        self.api.delay_micros_at_least(u64::from(us));
    }

    fn delay_ms(&mut self, ms: u32) {
        self.api.delay_micros_at_least(u64::from(ms) * 1_000);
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

    pub(super) fn with_gpio_leases(
        gpio_leases: Option<&'static core::sync::atomic::AtomicU32>,
    ) -> Self {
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
    pub(super) fn test(state: NonNull<S>) -> Self {
        Self { state }
    }

    #[cfg(all(feature = "test-support", not(test), not(target_arch = "arm")))]
    pub(crate) fn from_installed_state() -> Option<Self> {
        let state = S::runtime_store()
            .with_expected(crate::runtime::ExpectedState::Any, |state| {
                NonNull::from(state)
            })?;
        Some(Self { state })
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
const VESC_CHIBIOS_TICK_HZ: u32 = crate::SYSTEM_TICK_RATE_HZ;
#[cfg(feature = "embedded-hal")]
pub(super) const VESC_SLEEP_TICK_MICROS: u32 = 1_000_000 / VESC_CHIBIOS_TICK_HZ;
pub(super) const VESC_MAX_SAFE_SLEEP_MICROS: u32 = (u32::MAX - 999_999) / VESC_CHIBIOS_TICK_HZ;
#[cfg(feature = "embedded-hal")]
pub(super) const VESC_MAX_GUARANTEED_SLEEP_CHUNK_MICROS: u32 =
    VESC_MAX_SAFE_SLEEP_MICROS - VESC_SLEEP_TICK_MICROS;

fn wait_for_firmware_termination(threads: &impl FirmwareThreads) {
    while !threads.should_terminate() {
        threads.sleep_for(RETURNED_THREAD_POLL_INTERVAL);
    }
}

pub(super) fn run_firmware_thread_until_terminated<T: FirmwareThread>(
    mut context: ThreadContext<T::State>,
    threads: &impl FirmwareThreads,
) {
    T::init().run(&mut context);
    wait_for_firmware_termination(threads);
}

pub(super) fn run_stateless_firmware_thread_until_terminated<T: StatelessFirmwareThread>(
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
