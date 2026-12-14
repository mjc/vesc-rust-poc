//! Host-side fake firmware bindings for unit tests in dependent crates.

#![allow(clippy::cast_precision_loss)]
#![allow(deprecated)]
use core::cell::Cell;
use core::ffi::{CStr, c_char};

use crate::bindings::LbmBindings;
#[cfg(test)]
use crate::bindings::{AppDataBindings, CustomConfigBindings, ImuReadCallbackBindings};
#[cfg(test)]
use crate::ffi::{CustomConfigGet, CustomConfigSet, CustomConfigXml, ImuReadCallback};
use crate::lifecycle_core::PackageLifecycle;
pub use crate::types::loader::LoaderInfo;
#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
use crate::{PackageArgument, PackageProgramAddress};
#[cfg(test)]
use vescpkg_rs_sys::AppDataHandler;

/// Run host-test code with lifecycle-scoped firmware-effect permission.
pub fn with_firmware_effects<R>(
    operation: impl for<'effects> FnOnce(&'effects crate::FirmwareEffects) -> R,
) -> R {
    crate::FirmwareEffects::with(operation)
}

/// Invoke a stateful app-data handler through its real phased callback context.
#[must_use]
pub fn invoke_stateful_app_data_handler<T: crate::AppDataHandler>(packet: &[u8]) -> bool {
    crate::firmware::invoke_stateful_app_data_handler::<T>(packet)
}

/// Invoke a stateful app-data handler and count its exclusive state phases.
#[must_use]
pub fn invoke_stateful_app_data_handler_with_phase_count<T: crate::AppDataHandler>(
    packet: &[u8],
) -> Option<usize> {
    crate::firmware::invoke_stateful_app_data_handler_with_phase_count::<T>(packet)
}

/// Invoke a stateful app-data handler, returning its state phase count and staged reply length.
#[must_use]
pub fn invoke_stateful_app_data_handler_with_reply<T: crate::AppDataHandler>(
    packet: &[u8],
    reply_out: &mut [u8],
) -> Option<(usize, Option<usize>)> {
    crate::firmware::invoke_stateful_app_data_handler_with_reply::<T>(packet, reply_out)
}

/// Invoke a stateful custom-config handler through its real phased callback context.
#[must_use]
pub fn invoke_stateful_custom_config_handler<T, const LEN: usize>(config: &[u8; LEN]) -> bool
where
    T: crate::StatefulCustomConfigCallback<LEN>,
{
    crate::firmware::invoke_stateful_custom_config_handler::<T, LEN>(config)
}

/// Invoke a stateful IMU read handler and count its exclusive state phases.
#[must_use]
pub fn invoke_stateful_imu_read_handler_with_phase_count<T: crate::ImuReadHandler>(
    sample: crate::ImuReadSample,
) -> Option<usize> {
    crate::imu::invoke_stateful_imu_read_handler_with_phase_count::<T>(sample)
}

/// Construct [`crate::FirmwareCapabilities`] from a synthetic presence mask in host tests.
#[must_use]
pub const fn firmware_capabilities(
    presence: vescpkg_rs_sys::VescIfPresence,
) -> crate::FirmwareCapabilities {
    crate::FirmwareCapabilities::new(presence)
}

/// Inspect installed package state in a host test without taking `&mut PackageStateStore`.
#[must_use]
#[cfg(not(target_arch = "arm"))]
pub fn with_installed_state<T: Send + 'static, R>(
    store: &crate::PackageStateStore<T>,
    f: impl for<'state> FnOnce(&'state T) -> R,
) -> Option<R> {
    store.with_expected(crate::runtime::ExpectedState::Any, f)
}

/// Return whether runtime state for `S` is currently installed in this process.
#[must_use]
#[cfg(not(target_arch = "arm"))]
pub fn is_package_state_installed<S: crate::PackageRuntimeState>() -> bool {
    S::runtime_store().is_installed()
}

#[cfg(not(target_arch = "arm"))]
static PACKAGE_SLOT_LOCK: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

#[cfg(not(target_arch = "arm"))]
struct PackageSlotGuard;

#[cfg(not(target_arch = "arm"))]
impl PackageSlotGuard {
    fn acquire() -> Self {
        while PACKAGE_SLOT_LOCK
            .compare_exchange_weak(
                false,
                true,
                core::sync::atomic::Ordering::Acquire,
                core::sync::atomic::Ordering::Relaxed,
            )
            .is_err()
        {
            core::hint::spin_loop();
        }
        Self
    }
}

#[cfg(not(target_arch = "arm"))]
impl Drop for PackageSlotGuard {
    fn drop(&mut self) {
        PACKAGE_SLOT_LOCK.store(false, core::sync::atomic::Ordering::Release);
    }
}

/// Fixed-capacity app-data reply captured from a host callback test.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TestAppDataReply {
    bytes: [u8; crate::MAX_APP_DATA_PAYLOAD_LEN],
    len: Option<usize>,
}

impl TestAppDataReply {
    #[cfg(all(feature = "test-support", not(test)))]
    #[allow(
        clippy::large_types_passed_by_value,
        reason = "takes ownership of the one-shot fixed-size capture"
    )]
    fn from_captured(bytes: Option<([u8; crate::MAX_APP_DATA_PAYLOAD_LEN], usize)>) -> Self {
        match bytes {
            Some((bytes, len)) => Self {
                bytes,
                len: Some(len),
            },
            None => Self {
                bytes: [0; crate::MAX_APP_DATA_PAYLOAD_LEN],
                len: None,
            },
        }
    }
    fn from_buffer(buffer: &crate::firmware::AppDataReplyBuffer) -> Self {
        let mut bytes = [0_u8; crate::MAX_APP_DATA_PAYLOAD_LEN];
        let len = buffer.as_bytes().map(|slice| {
            let len = slice.len().min(crate::MAX_APP_DATA_PAYLOAD_LEN);
            if let (Some(dst), Some(src)) = (bytes.get_mut(..len), slice.get(..len)) {
                dst.copy_from_slice(src);
            }
            len
        });
        Self { bytes, len }
    }

    fn from_slice(slice: Option<&[u8]>) -> Self {
        let mut bytes = [0_u8; crate::MAX_APP_DATA_PAYLOAD_LEN];
        let len = slice.map(|slice| {
            let len = slice.len().min(crate::MAX_APP_DATA_PAYLOAD_LEN);
            if let (Some(dst), Some(src)) = (bytes.get_mut(..len), slice.get(..len)) {
                dst.copy_from_slice(src);
            }
            len
        });
        Self { bytes, len }
    }

    /// Borrow the staged reply bytes if the handler wrote a reply.
    #[must_use]
    pub fn as_bytes(&self) -> Option<&[u8]> {
        let len = self.len?;
        self.bytes.get(..len)
    }
}

/// Outcome of invoking an app-data handler in host tests.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TestAppDataOutcome {
    state_phase_count: usize,
    reply: TestAppDataReply,
}

impl TestAppDataOutcome {
    /// Return how many state phases the handler entered during this invocation.
    #[must_use]
    pub const fn state_phase_count(&self) -> usize {
        self.state_phase_count
    }

    /// Borrow the staged reply bytes if the handler wrote a reply.
    #[must_use]
    pub fn reply(&self) -> Option<&[u8]> {
        self.reply.as_bytes()
    }
}

/// RAII host harness for a started [`crate::VescPackage`].
///
/// Serializes package-slot access across tests, exposes typed state access and
/// callback dispatch without touching package-private statics, and runs the
/// package stop hook automatically on drop.
#[cfg(not(target_arch = "arm"))]
pub struct TestPackage<P: crate::VescPackage> {
    info: crate::LoaderInfo,
    _package: core::marker::PhantomData<P>,
    _lock: PackageSlotGuard,
}

#[cfg(not(target_arch = "arm"))]
impl<P: crate::VescPackage> TestPackage<P> {
    /// Start `P` through its production [`crate::VescPackage::start`] entrypoint.
    ///
    /// # Errors
    ///
    /// Returns [`crate::PackageStartError`] if startup fails.
    pub fn start() -> Result<Self, crate::PackageStartError> {
        Self::start_with(P::start)
    }

    /// Start `P` through a custom startup closure with full RAII slot cleanup.
    ///
    /// # Errors
    ///
    /// Returns [`crate::PackageStartError`] if startup fails.
    pub fn start_with(
        start: impl FnOnce(
            crate::PackageStart<'_>,
        ) -> Result<
            crate::StatefulPackageStart<'_, P::State>,
            crate::PackageStartError,
        >,
    ) -> Result<Self, crate::PackageStartError> {
        let lock = PackageSlotGuard::acquire();
        #[cfg(all(feature = "test-support", not(test)))]
        crate::test_ffi::clear_spawned_threads();
        let mut info = crate::LoaderInfo::new();
        let started = start(crate::PackageStart::from_info(&mut info))?;
        if !started.finish_start(true) {
            return Err(crate::PackageStartError::LoaderUnavailable);
        }
        Ok(Self {
            info,
            _package: core::marker::PhantomData,
            _lock: lock,
        })
    }

    /// Return whether `P::State` is currently installed in the runtime store.
    #[must_use]
    pub fn is_state_installed(&self) -> bool {
        <P::State as crate::PackageRuntimeState>::runtime_store().is_installed()
    }

    /// Run a read-only closure against the installed package state.
    pub fn with_state<R>(&self, f: impl for<'state> FnOnce(&'state P::State) -> R) -> Option<R> {
        <P::State as crate::PackageRuntimeState>::runtime_store()
            .with_expected(crate::runtime::ExpectedState::Any, f)
    }

    /// Run a mutable closure against the installed package state.
    pub fn with_state_mut<R>(
        &self,
        f: impl for<'state> FnOnce(&'state mut P::State) -> R,
    ) -> Option<R> {
        <P::State as crate::PackageRuntimeState>::runtime_store()
            .with_expected_mut(crate::runtime::ExpectedState::Any, f)
    }

    /// Invoke a production [`crate::AppDataHandler`] against the installed package state.
    #[must_use]
    pub fn app_data<H>(&self, packet: &[u8]) -> Option<TestAppDataOutcome>
    where
        H: crate::AppDataHandler<State = P::State>,
    {
        let mut reply_buf = [0_u8; crate::MAX_APP_DATA_PAYLOAD_LEN];
        let (state_phase_count, reply_len) =
            invoke_stateful_app_data_handler_with_reply::<H>(packet, &mut reply_buf)?;
        let reply = TestAppDataReply::from_slice(reply_len.and_then(|len| reply_buf.get(..len)));
        Some(TestAppDataOutcome {
            state_phase_count,
            reply,
        })
    }

    /// Invoke a production [`crate::ImuReadHandler`] against the installed package state.
    #[must_use]
    pub fn imu_read<H>(&self, sample: crate::ImuReadSample) -> Option<usize>
    where
        H: crate::ImuReadHandler<State = P::State>,
    {
        invoke_stateful_imu_read_handler_with_phase_count::<H>(sample)
    }

    /// Invoke a production [`crate::StatefulCustomConfigCallback::set_config`]
    /// against the installed package state.
    #[must_use]
    pub fn set_custom_config<C, const LEN: usize>(
        &self,
        config: &[u8; LEN],
    ) -> Option<Result<(), C::Error>>
    where
        C: crate::StatefulCustomConfigCallback<LEN, State = P::State>,
    {
        let source = crate::PackageStateAccess::from_store(
            <P::State as crate::PackageRuntimeState>::runtime_store(),
        );
        let mut context = crate::StatefulCallbackContext::begin(&source)?;
        Some(C::set_config(&mut context, crate::ConfigBytes::new(config)))
    }

    /// Read current custom-config bytes through [`crate::StatefulCustomConfigCallback::current_config`].
    #[must_use]
    pub fn current_custom_config<C, const LEN: usize>(&self) -> Option<[u8; LEN]>
    where
        C: crate::StatefulCustomConfigCallback<LEN, State = P::State>,
    {
        self.with_state(|state| *C::current_config(state).as_bytes())
    }

    /// Dispatch through the app-data callback registered by this package.
    #[cfg(all(feature = "test-support", not(test)))]
    #[must_use]
    pub fn dispatch_app_data(&self, packet: &[u8]) -> Option<TestAppDataReply> {
        if !crate::test_ffi::has_registered_app_data() {
            return None;
        }
        crate::test_ffi::clear_captured_app_data_reply();
        if packet.len() > crate::MAX_APP_DATA_PAYLOAD_LEN {
            return None;
        }
        let len = u32::try_from(packet.len()).ok()?;
        let mut copy = [0_u8; crate::MAX_APP_DATA_PAYLOAD_LEN];
        copy.get_mut(..packet.len())?.copy_from_slice(packet);
        let _ = crate::test_ffi::invoke_registered_app_data(copy.as_mut_ptr(), len);
        Some(TestAppDataReply::from_captured(
            crate::test_ffi::take_captured_app_data_reply(),
        ))
    }

    /// Dispatch through the IMU callback registered by this package.
    #[cfg(all(feature = "test-support", not(test)))]
    #[must_use]
    pub fn dispatch_imu_read(&self, sample: crate::ImuReadSample) -> bool {
        if !crate::test_ffi::has_registered_imu_read() {
            return false;
        }
        let accel = sample.acceleration();
        let gyro = sample.angular_rate();
        let mag = sample.magnetic_field();
        let mut accel = [accel.x().as_g(), accel.y().as_g(), accel.z().as_g()];
        let mut gyro = [
            gyro.roll().as_radians_per_second(),
            gyro.pitch().as_radians_per_second(),
            gyro.yaw().as_radians_per_second(),
        ];
        let mut mag = [
            mag.x().as_microteslas(),
            mag.y().as_microteslas(),
            mag.z().as_microteslas(),
        ];
        crate::test_ffi::invoke_registered_imu_read(
            accel.as_mut_ptr(),
            gyro.as_mut_ptr(),
            mag.as_mut_ptr(),
            sample.period().as_seconds(),
        )
    }

    /// Dispatch through the registered custom-config getter.
    #[cfg(all(feature = "test-support", not(test)))]
    pub fn dispatch_custom_config_get(&self, is_default: bool, out: &mut [u8]) -> Option<usize> {
        if !crate::test_ffi::has_registered_custom_config() {
            return None;
        }
        let registered_len = crate::test_ffi::registered_custom_config_len();
        if registered_len == 0 || registered_len > crate::MAX_APP_DATA_PAYLOAD_LEN {
            return None;
        }
        let mut bytes = crate::rust_alloc::vec![0_u8; registered_len];
        let len =
            crate::test_ffi::invoke_registered_custom_config_get(bytes.as_mut_ptr(), is_default)?;
        if len != registered_len {
            return None;
        }
        let copy_len = len.min(out.len());
        out.get_mut(..copy_len)?
            .copy_from_slice(bytes.get(..copy_len)?);
        Some(len)
    }

    /// Dispatch through the registered custom-config setter.
    #[cfg(all(feature = "test-support", not(test)))]
    #[must_use]
    pub fn dispatch_custom_config_set(&self, bytes: &[u8]) -> Option<bool> {
        let registered_len = crate::test_ffi::registered_custom_config_len();
        if registered_len == 0 || bytes.len() != registered_len {
            return None;
        }
        let mut copy = crate::rust_alloc::vec::Vec::from(bytes);
        crate::test_ffi::invoke_registered_custom_config_set(copy.as_mut_ptr())
    }

    /// Dispatch through the registered terminal command callback.
    #[cfg(all(feature = "test-support", not(test)))]
    #[must_use]
    pub fn dispatch_terminal(&self, args: &[&core::ffi::CStr]) -> bool {
        crate::test_ffi::invoke_registered_terminal(args)
    }

    /// Dispatch through the registered `LispBM` extension handler with raw arguments.
    #[cfg(all(feature = "test-support", not(test)))]
    #[must_use]
    pub fn dispatch_extension(
        &self,
        name: &str,
        args: &[crate::LispValue],
    ) -> Option<crate::LispValue> {
        const MAX_ARGUMENTS: usize = 16;

        let handler = crate::test_ffi::registered_extension(name)?;
        if args.len() > MAX_ARGUMENTS {
            return None;
        }
        let mut raw_args = [vescpkg_rs_sys::LbmValue(0); MAX_ARGUMENTS];
        for (raw, value) in raw_args.iter_mut().zip(args) {
            *raw = value.raw();
        }
        let arg_count = u32::try_from(args.len()).ok()?;
        // SAFETY: the fixed stack buffer contains `arg_count` valid LispBM values,
        // and the registered function pointer has the firmware extension ABI.
        let result = unsafe { handler(raw_args.as_mut_ptr().cast(), arg_count) };
        Some(crate::LispValue::from_raw(vescpkg_rs_sys::LbmValue(result)))
    }

    /// Construct a typed host worker only when this package spawned its adapter.
    #[cfg(all(feature = "test-support", not(test)))]
    #[must_use]
    pub fn worker<W>(&self) -> Option<TestWorker<'_, W>>
    where
        W: crate::Worker<State = P::State> + 'static,
    {
        if !crate::test_ffi::claim_spawned_thread_type(core::any::TypeId::of::<
            crate::WorkerThread<W>,
        >()) {
            return None;
        }
        let mut ctx = crate::ThreadContext::from_installed_state()?;
        let worker = W::start(&mut ctx)?;
        Some(TestWorker {
            worker,
            ctx,
            _package: core::marker::PhantomData,
        })
    }

    /// Explicitly stop the package and return whether its stop hook ran.
    #[must_use]
    pub fn stop(mut self) -> bool {
        let stopped = self.info.stop_for_test();
        #[cfg(all(feature = "test-support", not(test)))]
        crate::test_ffi::clear_spawned_threads();
        stopped
    }
}

/// Host handle that advances one iteration of the same production worker used by firmware.
#[cfg(all(feature = "test-support", not(test), not(target_arch = "arm")))]
pub struct TestWorker<'a, W: crate::Worker> {
    worker: W,
    ctx: crate::ThreadContext<W::State>,
    _package: core::marker::PhantomData<&'a ()>,
}

#[cfg(all(feature = "test-support", not(test), not(target_arch = "arm")))]
impl<W: crate::Worker> TestWorker<'_, W> {
    /// Return the worker's initial firmware delay.
    #[must_use]
    pub fn initial_sleep(&self) -> core::time::Duration {
        self.worker.initial_sleep()
    }

    /// Run one bounded worker iteration.
    pub fn step(&mut self) -> Option<core::time::Duration> {
        self.worker
            .step(&mut self.ctx)
            .map(|delay| delay.max(crate::thread::MIN_WORKER_SLEEP))
    }

    /// Borrow the worker-local state.
    #[must_use]
    pub const fn inner(&self) -> &W {
        &self.worker
    }

    /// Mutably borrow the worker-local state.
    pub fn inner_mut(&mut self) -> &mut W {
        &mut self.worker
    }
}

#[cfg(not(target_arch = "arm"))]
impl<P: crate::VescPackage> Drop for TestPackage<P> {
    fn drop(&mut self) {
        let _ = self.info.stop_for_test();
        #[cfg(all(feature = "test-support", not(test)))]
        crate::test_ffi::clear_spawned_threads();
    }
}

/// Host callback test harness that invokes production stateful callback
/// handlers directly against a local `&mut S` without installing global state.
#[cfg(not(target_arch = "arm"))]
pub struct TestCallbackContext<'a, S: crate::PackageRuntimeState> {
    context: crate::StatefulCallbackContext<'a, S>,
}

#[cfg(not(target_arch = "arm"))]
impl<'a, S: crate::PackageRuntimeState> TestCallbackContext<'a, S> {
    /// Wrap a borrowed package state for direct callback invocation.
    #[must_use]
    pub fn new(state: &'a mut S) -> Self {
        Self {
            context: crate::StatefulCallbackContext::for_test(state),
        }
    }

    /// Borrow the underlying production [`crate::StatefulCallbackContext`].
    #[must_use]
    pub fn context_mut(&mut self) -> &mut crate::StatefulCallbackContext<'a, S> {
        &mut self.context
    }

    /// Return how many state phases this callback context has entered.
    #[must_use]
    pub const fn state_phase_count(&self) -> usize {
        self.context.state_phase_count()
    }

    /// Invoke a closure with the production callback context and a fresh reply buffer.
    pub fn with_reply<R>(
        &mut self,
        operation: impl FnOnce(
            &mut crate::StatefulCallbackContext<'a, S>,
            &mut crate::AppDataReply<'_>,
        ) -> R,
    ) -> (R, TestAppDataReply) {
        let mut buffer = crate::firmware::AppDataReplyBuffer::new();
        let result = {
            let mut reply = crate::AppDataReply::new(&mut buffer);
            operation(&mut self.context, &mut reply)
        };
        (result, TestAppDataReply::from_buffer(&buffer))
    }

    /// Invoke a production [`crate::AppDataHandler`] directly against this state.
    pub fn app_data<H>(&mut self, packet: &[u8]) -> TestAppDataOutcome
    where
        H: crate::AppDataHandler<State = S>,
    {
        let before = self.context.state_phase_count();
        let ((), reply) = self.with_reply(|context, reply| {
            H::handle(context, crate::AppDataPacket::from_bytes(packet), reply);
        });
        TestAppDataOutcome {
            state_phase_count: self.context.state_phase_count().saturating_sub(before),
            reply,
        }
    }

    /// Invoke a production [`crate::ImuReadHandler`] directly against this state.
    pub fn imu_read<H>(&mut self, sample: crate::ImuReadSample) -> usize
    where
        H: crate::ImuReadHandler<State = S>,
    {
        let before = self.context.state_phase_count();
        H::read(&mut self.context, sample);
        self.context.state_phase_count().saturating_sub(before)
    }

    /// Invoke a production [`crate::StatefulCustomConfigCallback::set_config`] directly.
    ///
    /// # Errors
    ///
    /// Returns the callback's typed error.
    pub fn set_custom_config<C, const LEN: usize>(
        &mut self,
        config: &[u8; LEN],
    ) -> Result<(), C::Error>
    where
        C: crate::StatefulCustomConfigCallback<LEN, State = S>,
    {
        C::set_config(&mut self.context, crate::ConfigBytes::new(config))
    }
}

/// Host fixture that observes ordinary `Firmware` calls through the test FFI.
#[cfg(all(feature = "test-support", not(test)))]
pub struct FirmwareTest {
    firmware: crate::Firmware,
    effects: crate::FirmwareEffects,
    _lock: crate::test_ffi::FirmwareLockGuard,
}

#[cfg(all(feature = "test-support", not(test)))]
impl FirmwareTest {
    /// Reset this thread's fake firmware state and construct normal capabilities.
    #[must_use]
    pub fn new() -> Self {
        let lock = crate::test_ffi::lock_firmware();
        crate::gpio::reset_leases();
        crate::stm32::ws2812::reset_host_state();
        crate::can_bus::reset_receiver_registrations();
        crate::inputs::reset_shutdown_inhibit();
        crate::audio::reset_sample_table_lease();
        crate::terminal::reset_registration();
        crate::data_recorder::reset_host_buffer();
        Self {
            firmware: crate::Firmware::new(),
            effects: crate::FirmwareEffects::new(),
            _lock: lock,
        }
    }

    /// Return how many distinct `LispBM` extension names firmware accepted.
    #[must_use]
    pub fn registered_extension_count(&self) -> usize {
        crate::test_ffi::registered_extension_count()
    }

    /// Start a [`crate::VescPackage`] under this host firmware fixture.
    ///
    /// The returned [`TestPackage`] stops the package automatically on drop.
    ///
    /// # Errors
    ///
    /// Returns [`crate::PackageStartError`] if startup fails.
    pub fn start_package<P: crate::VescPackage>(
        &self,
    ) -> Result<TestPackage<P>, crate::PackageStartError> {
        TestPackage::start()
    }

    /// Start a [`crate::VescPackage`] using a custom startup closure under this fixture.
    ///
    /// # Errors
    ///
    /// Returns [`crate::PackageStartError`] if startup fails.
    pub fn start_package_with<P: crate::VescPackage>(
        &self,
        start: impl FnOnce(
            crate::PackageStart<'_>,
        ) -> Result<
            crate::StatefulPackageStart<'_, P::State>,
            crate::PackageStartError,
        >,
    ) -> Result<TestPackage<P>, crate::PackageStartError> {
        TestPackage::start_with(start)
    }

    /// Configure the host-backed data-recorder buffer size discovered during startup.
    pub fn set_data_recorder_buffer_len(&self, len: Option<usize>) {
        crate::data_recorder::set_host_buffer_len(len);
    }

    /// Borrow the underlying firmware handle backed by the test FFI.
    #[must_use]
    pub const fn firmware(&self) -> &crate::Firmware {
        &self.firmware
    }

    /// Return the same typed motor capability package code uses on hardware.
    #[must_use]
    pub fn motor(&self) -> crate::FirmwareMotorOutput {
        self.firmware.motor()
    }

    /// Return the same typed motor telemetry package code uses on hardware.
    #[must_use]
    pub fn telemetry(&self) -> crate::FirmwareMotorTelemetry {
        self.firmware.telemetry()
    }

    /// Return the same typed IMU capability package code uses on hardware.
    #[must_use]
    pub fn imu(&self) -> crate::FirmwareImu {
        self.firmware.imu()
    }

    /// Return typed PPM and UART controller inputs.
    #[must_use]
    pub fn input(&self) -> crate::ControllerInput {
        self.firmware.input()
    }

    /// Configure the latest PPM input sample.
    pub fn set_ppm_input(&self, input: crate::PpmInput, age: crate::VescSeconds) {
        crate::test_ffi::set_ppm_input(input, age);
    }

    /// Configure whether the fake firmware exposes its PPM input slots.
    pub fn set_ppm_supported(&self, supported: bool) {
        crate::test_ffi::set_ppm_supported(supported);
    }

    /// Configure the latest UART remote input sample.
    pub fn set_remote_input(&self, input: crate::JoystickY, age: crate::VescSeconds) {
        crate::test_ffi::set_remote_input(input, age);
    }

    /// Configure whether the fake firmware exposes its UART remote-state slot.
    pub fn set_remote_supported(&self, supported: bool) {
        crate::test_ffi::set_remote_supported(supported);
    }

    /// Access the same package custom-EEPROM range used on hardware.
    #[must_use]
    pub fn eeprom(&self) -> crate::CustomEeprom {
        self.firmware.eeprom()
    }

    /// Inspect observed fake firmware ABI capabilities.
    #[must_use]
    pub fn capabilities(&self) -> crate::FirmwareCapabilities {
        self.firmware.capabilities()
    }

    /// Override the observed ABI presence reported by `capabilities()`.
    pub fn set_presence(&self, presence: vescpkg_rs_sys::VescIfPresence) {
        crate::test_ffi::set_presence(presence);
    }

    /// Run package test code with the same scoped effect permission supplied
    /// by firmware lifecycle contexts.
    pub fn with_effects<R>(
        &self,
        operation: impl for<'effects> FnOnce(&'effects crate::FirmwareEffects) -> R,
    ) -> R {
        with_firmware_effects(operation)
    }

    /// Borrow firmware-effect permission for straightforward host fixtures.
    #[must_use]
    pub const fn effects(&self) -> &crate::FirmwareEffects {
        &self.effects
    }

    /// Copy the most recent firmware log message into `output`.
    pub fn copy_last_log(&self, output: &mut [u8]) -> usize {
        crate::test_ffi::copy_last_log(output)
    }

    /// Access the same byte-addressed NVM capability used on hardware.
    #[must_use]
    pub const fn nvm(&self) -> crate::Nvm {
        crate::Nvm::new()
    }

    /// Return the fake firmware CAN transport used by package tests.
    #[must_use]
    pub fn can(&self) -> crate::CanBus {
        self.firmware.can()
    }

    /// Return the fake firmware GPIO capability used by package tests.
    #[must_use]
    pub fn gpio(&self) -> crate::Gpio {
        self.firmware.gpio()
    }

    /// Return how many digital GPIO writes the fake firmware has observed.
    #[must_use]
    pub fn digital_write_count(&self) -> usize {
        crate::test_ffi::digital_write_count()
    }

    /// Return the most recent fake firmware digital GPIO write.
    #[must_use]
    pub fn last_digital_write(&self) -> Option<(crate::DigitalPin, crate::DigitalOutputLevel)> {
        crate::test_ffi::last_digital_write()
    }

    /// Clear digital GPIO writes recorded by the fake firmware.
    pub fn clear_digital_writes(&self) {
        crate::test_ffi::clear_digital_writes();
    }

    /// Configure the raw firmware values returned for ADC1 and ADC2.
    pub fn set_analog_voltages(&self, adc1: f32, adc2: f32) {
        crate::test_ffi::set_analog_voltages(adc1, adc2);
    }

    /// Return the typed controller input capability used by package code.
    #[must_use]
    pub fn inputs(&self) -> crate::FirmwareInputs {
        self.firmware.inputs()
    }

    /// Return the same typed settings capability package code uses on hardware.
    #[must_use]
    pub fn settings(&self) -> crate::FirmwareSettings {
        self.firmware.settings()
    }

    /// Return the firmware clock capability used on hardware.
    #[must_use]
    pub fn clock(&self) -> crate::FirmwareClock {
        self.firmware.clock()
    }

    /// Set the fake firmware system timestamp.
    pub fn set_clock_ticks(&self, ticks: u32) {
        crate::test_ffi::set_clock_ticks(ticks);
    }

    /// Set the fake high-resolution timer counter.
    pub fn set_timer_ticks(&self, ticks: u32) {
        crate::test_ffi::set_timer_ticks(ticks);
    }

    /// Advance both fake clocks once during the next vehicle speed read.
    pub fn delay_next_speed_read_us(&self, micros: u32) {
        crate::test_ffi::delay_next_speed_read(micros);
    }

    /// Advance the fake system clock and microsecond timer together.
    pub fn advance_us(&self, micros: u64) {
        crate::test_ffi::advance_us(micros);
    }

    /// Configure the fake CAN status duty-cycle value.
    pub fn set_can_status_duty(&self, duty: f32) {
        crate::test_ffi::set_can_status_duty(duty);
    }

    /// Configure the fake CAN status PPM value.
    pub fn set_can_status_ppm(&self, ppm: f32) {
        crate::test_ffi::set_can_status_ppm(ppm);
    }

    /// Override the fake FOC ISR active motor context (`None` clears ISR context).
    pub fn set_isr_active_motor(&self, motor: Option<crate::ActiveMotor>) {
        crate::test_ffi::set_isr_active_motor(motor);
    }

    /// Make the fake firmware reject every NVM operation.
    pub fn fail_nvm_operations(&self) {
        crate::test_ffi::fail_nvm_operations(true);
    }

    /// Configure whether the fake firmware exposes its NVM slots.
    pub fn set_nvm_supported(&self, supported: bool) {
        crate::test_ffi::set_nvm_supported(supported);
    }

    /// Make the fake `LispBM` evaluator reject every process message.
    pub fn fail_lisp_messages(&self) {
        crate::test_ffi::fail_lisp_messages(true);
    }

    /// Return the number of fake firmware mutex locks.
    #[must_use]
    pub fn mutex_lock_count(&self) -> usize {
        crate::test_ffi::mutex_lock_count()
    }

    /// Return the number of fake firmware mutex unlocks.
    #[must_use]
    pub fn mutex_unlock_count(&self) -> usize {
        crate::test_ffi::mutex_unlock_count()
    }

    /// Return the number of fake firmware frees for mutex ownership.
    #[must_use]
    pub fn mutex_free_count(&self) -> usize {
        crate::test_ffi::mutex_free_count()
    }

    /// Return the number of fake firmware semaphore waits.
    #[must_use]
    pub fn semaphore_wait_count(&self) -> usize {
        crate::test_ffi::semaphore_wait_count()
    }

    /// Return the most recent fake timed-wait timeout.
    #[must_use]
    pub fn semaphore_timed_wait_ticks(&self) -> Option<u32> {
        crate::test_ffi::semaphore_timed_wait_ticks()
    }

    /// Return the number of fake firmware semaphore signals.
    #[must_use]
    pub fn semaphore_signal_count(&self) -> usize {
        crate::test_ffi::semaphore_signal_count()
    }

    /// Return the number of fake firmware semaphore resets.
    #[must_use]
    pub fn semaphore_reset_count(&self) -> usize {
        crate::test_ffi::semaphore_reset_count()
    }

    /// Return the number of fake firmware semaphore releases.
    #[must_use]
    pub fn semaphore_free_count(&self) -> usize {
        crate::test_ffi::semaphore_free_count()
    }

    /// Make the fake firmware reject mutex creation.
    pub fn fail_mutex_creation(&self) {
        crate::test_ffi::fail_mutex_creation(true);
    }

    /// Make the fake firmware reject semaphore creation.
    pub fn fail_semaphore_creation(&self) {
        crate::test_ffi::fail_semaphore_creation(true);
    }

    /// Make the fake firmware time out semaphore waits.
    pub fn fail_semaphore_timeout(&self) {
        crate::test_ffi::fail_semaphore_timeout(true);
    }

    /// Configure whether the host WS2812 backend fails hardware setup.
    pub fn set_ws2812_fail_setup(&self, fail: bool) {
        crate::stm32::ws2812::set_host_fail_setup(fail);
    }

    /// Configure whether the host WS2812 backend fails hardware quiesce.
    pub fn set_ws2812_fail_quiesce(&self, fail: bool) {
        crate::stm32::ws2812::set_host_fail_quiesce(fail);
    }

    /// Configure whether the host WS2812 backend fails hardware restart.
    pub fn set_ws2812_fail_restart(&self, fail: bool) {
        crate::stm32::ws2812::set_host_fail_restart(fail);
    }

    /// Configure whether the host WS2812 backend fails hardware teardown.
    pub fn set_ws2812_fail_teardown(&self, fail: bool) {
        crate::stm32::ws2812::set_host_fail_teardown(fail);
    }

    /// Return the number of host WS2812 setup calls.
    #[must_use]
    pub fn ws2812_setup_count(&self) -> usize {
        crate::stm32::ws2812::host_setup_count()
    }

    /// Return the number of host WS2812 quiesce calls.
    #[must_use]
    pub fn ws2812_quiesce_count(&self) -> usize {
        crate::stm32::ws2812::host_quiesce_count()
    }

    /// Return the number of host WS2812 restart calls.
    #[must_use]
    pub fn ws2812_restart_count(&self) -> usize {
        crate::stm32::ws2812::host_restart_count()
    }

    /// Return the number of host WS2812 teardown calls.
    #[must_use]
    pub fn ws2812_teardown_count(&self) -> usize {
        crate::stm32::ws2812::host_teardown_count()
    }

    /// Return the number of WS2812 DMA buffers retained after failed teardown on drop.
    #[must_use]
    pub fn ws2812_retained_buffer_count(&self) -> usize {
        crate::stm32::ws2812::host_retained_buffer_count()
    }

    /// Return the last host WS2812 setup parameters `(pin, drive, pulse_count)`.
    #[must_use]
    pub fn ws2812_last_setup(
        &self,
    ) -> Option<(
        crate::stm32::ws2812::OutputPin,
        crate::stm32::ws2812::OutputDrive,
        usize,
    )> {
        crate::stm32::ws2812::host_last_setup()
    }

    /// Configure whether the fake firmware exposes shutdown inhibition.
    pub fn set_shutdown_disable_supported(&self, supported: bool) {
        crate::test_ffi::set_shutdown_disable_supported(supported);
    }

    /// Make the fake firmware reject configuration writes.
    pub fn fail_settings_writes(&self) {
        crate::test_ffi::set_settings_write_ok(false);
    }

    /// Script successive fake firmware floating-point setting write results.
    ///
    /// Unscripted writes retain the global acceptance configured by
    /// [`Self::fail_settings_writes`].
    pub fn set_float_setting_write_results(&self, results: &[bool]) {
        crate::test_ffi::set_float_setting_write_results(results);
    }

    /// Clear fake firmware setting-write and setting-store observations.
    pub fn clear_settings_write_observations(&self) {
        crate::test_ffi::clear_settings_write_observations();
    }

    /// Return the number of attempted fake firmware floating-point setting writes.
    #[must_use]
    pub fn float_setting_write_count(&self) -> usize {
        crate::test_ffi::float_setting_write_count()
    }

    /// Return the number of attempted fake firmware configuration stores.
    #[must_use]
    pub fn settings_store_count(&self) -> usize {
        crate::test_ffi::settings_store_count()
    }

    /// Seed an unvalidated fake firmware floating-point setting read.
    ///
    /// This bypasses the public typed write boundary so dependent packages can
    /// characterize malformed firmware values.
    pub fn set_raw_float_setting(&self, setting: crate::FirmwareFloatSetting, value: f32) {
        // SAFETY: `set_cfg_float` updates atomic fake firmware state using a scalar ID and float.
        let _ = unsafe { crate::test_ffi::set_cfg_float(setting.raw(), value) };
    }

    /// Make the fake firmware reject configuration persistence.
    pub fn fail_settings_store(&self) {
        crate::test_ffi::set_settings_store_ok(false);
    }

    /// Return whether fake firmware automatic shutdown is currently inhibited.
    #[must_use]
    pub fn shutdown_disabled(&self) -> bool {
        crate::test_ffi::shutdown_disabled()
    }

    /// Make writes to one custom-EEPROM word offset fail.
    pub fn fail_eeprom_write(&self, offset: crate::EepromWordOffset) {
        crate::test_ffi::fail_eeprom_write(offset);
    }

    /// Make reads from one custom-EEPROM word offset fail.
    pub fn fail_eeprom_read(&self, offset: crate::EepromWordOffset) {
        crate::test_ffi::fail_eeprom_read(offset);
    }

    /// Make the next custom-EEPROM write fail after this many successful writes.
    pub fn fail_eeprom_write_after(&self, successful_writes: usize) {
        crate::test_ffi::fail_eeprom_write_after(successful_writes);
    }

    /// Return the number of attempted custom-EEPROM word writes.
    #[must_use]
    pub fn eeprom_write_count(&self) -> usize {
        crate::test_ffi::eeprom_write_count()
    }

    /// Toggle whether the fake firmware exposes the optional bulk custom-EEPROM slot.
    pub fn set_bulk_eeprom_available(&self, available: bool) {
        crate::test_ffi::set_bulk_eeprom_available(available);
    }

    /// Return how many times the bulk custom-EEPROM firmware slot was invoked.
    #[must_use]
    pub fn eeprom_bulk_call_count(&self) -> usize {
        crate::test_ffi::bulk_eeprom_call_count()
    }

    /// Return the number of `commands_process_packet` invocations recorded on the fake firmware.
    #[must_use]
    pub fn command_packet_count(&self) -> usize {
        crate::test_ffi::recorded_command_count()
    }

    /// Copy one recorded `commands_process_packet` payload into `output`, returning its length.
    #[must_use]
    pub fn copy_command_packet(&self, index: usize, output: &mut [u8]) -> Option<usize> {
        crate::test_ffi::copy_recorded_command(index, output)
    }

    /// Configure whether firmware IMU startup has completed.
    pub fn set_imu_ready(&self, done: bool) {
        crate::test_ffi::set_imu_startup_done(done);
    }

    /// Configure whether fake firmware returns finite IMU calibration values.
    pub fn set_imu_calibration_valid(&self, valid: bool) {
        crate::test_ffi::set_imu_calibration_valid(valid);
    }

    /// Configure the typed firmware IMU attitude.
    pub fn set_imu_attitude(&self, roll: crate::Angle, pitch: crate::Angle, yaw: crate::Angle) {
        crate::test_ffi::set_imu_attitude(roll, pitch, yaw);
    }

    /// Configure the typed firmware IMU angular rate.
    pub fn set_imu_angular_rate(&self, rate: crate::ImuAngularRate) {
        crate::test_ffi::set_imu_angular_rate(rate);
    }

    /// Configure the typed firmware IMU acceleration.
    pub fn set_imu_acceleration(&self, accel: crate::ImuAcceleration) {
        crate::test_ffi::set_imu_acceleration(accel);
    }

    /// Configure the typed firmware IMU orientation.
    pub fn set_imu_orientation(&self, orientation: crate::ImuOrientation) {
        crate::test_ffi::set_imu_orientation(orientation);
    }

    /// Toggle whether the fake firmware exposes its optional FOC audio slots.
    pub fn set_audio_available(&self, available: bool) {
        crate::test_ffi::set_foc_audio_available(available);
    }

    /// Toggle whether the fake firmware exposes the FOC audio stop slot.
    pub fn set_audio_stop_available(&self, available: bool) {
        crate::test_ffi::set_foc_audio_stop_available(available);
    }

    /// Toggle whether the fake firmware exposes the PPM value slot.
    pub fn set_ppm_available(&self, available: bool) {
        crate::test_ffi::set_ppm_available(available);
    }

    /// Toggle whether the fake firmware exposes the PPM age slot.
    pub fn set_ppm_age_available(&self, available: bool) {
        crate::test_ffi::set_ppm_age_available(available);
    }

    /// Toggle whether the fake firmware exposes the output-disabled slot.
    pub fn set_output_disabled_available(&self, available: bool) {
        crate::test_ffi::set_output_disabled_available(available);
    }

    /// Toggle whether the fake firmware exposes optional open-loop FOC slots.
    pub fn set_open_loop_foc_available(&self, available: bool) {
        crate::test_ffi::set_foc_open_loop_available(available);
    }

    /// Toggle whether the fake firmware exposes the firmware 7.00 field-weakening slot.
    pub fn set_field_weakening_override_available(&self, available: bool) {
        crate::test_ffi::set_foc_fw_override_available(available);
    }

    /// Toggle whether the fake firmware exposes its optional UART slots.
    pub fn set_uart_available(&self, available: bool) {
        crate::test_ffi::set_uart_available(available);
    }

    /// Toggle whether the fake firmware exposes its packet framing slots.
    pub fn set_packet_available(&self, available: bool) {
        crate::test_ffi::set_packet_available(available);
    }

    /// Toggle whether the fake firmware exposes its optional command slots.
    pub fn set_commands_available(&self, available: bool) {
        crate::test_ffi::set_commands_available(available);
    }

    /// Set the simulated firmware `(major, minor)` version returned by `COMM_FW_VERSION`.
    pub fn set_fw_version(&self, major: u8, minor: u8) {
        crate::test_ffi::set_fw_version(major, minor);
    }

    /// Configure the ASCII reply emitted for simulated `COMM_TERMINAL_CMD` packets.
    pub fn set_terminal_reply(&self, reply: &[u8]) {
        crate::test_ffi::set_terminal_reply(reply);
    }

    /// Toggle whether the fake firmware exposes its optional terminal slots.
    pub fn set_terminal_available(&self, available: bool) {
        crate::test_ffi::set_terminal_available(available);
    }

    /// Toggle whether the fake firmware exposes its optional encoder slots.
    pub fn set_encoder_available(&self, available: bool) {
        crate::test_ffi::set_encoder_available(available);
    }

    /// Toggle whether the fake firmware exposes its optional plotting slots.
    pub fn set_plot_available(&self, available: bool) {
        crate::test_ffi::set_plot_available(available);
    }

    /// Return a snapshot of `(graph_index, x, y)` points recorded by the fake plotter.
    #[must_use]
    pub fn plot_points(&self) -> crate::rust_alloc::vec::Vec<(i32, f32, f32)> {
        crate::test_ffi::plot_points()
    }

    /// Toggle whether the fake firmware exposes its optional GNSS record.
    pub fn set_gnss_available(&self, available: bool) {
        crate::test_ffi::set_gnss_available(available);
    }

    /// Toggle whether the fake firmware exposes its optional PWM callback slot.
    pub fn set_pwm_available(&self, available: bool) {
        crate::test_ffi::set_pwm_available(available);
    }

    /// Toggle whether the fake firmware exposes its optional CAN transmit slots.
    pub fn set_can_available(&self, available: bool) {
        crate::test_ffi::set_can_available(available);
    }

    /// Toggle whether the fake firmware exposes explicit backup persistence.
    pub fn set_backup_available(&self, available: bool) {
        crate::test_ffi::set_backup_available(available);
    }

    /// Toggle whether the fake firmware exposes its optional NVM slots.
    pub fn set_nvm_available(&self, available: bool) {
        crate::test_ffi::set_nvm_available(available);
    }

    /// Return the same typed thread capability package code uses on hardware.
    #[must_use]
    pub fn threads(&self) -> crate::FirmwareThreadControl {
        self.firmware.threads()
    }

    /// Make the second firmware thread spawn fail.
    pub fn fail_second_thread_spawn(&self) {
        crate::test_ffi::fail_second_thread_spawn();
    }

    /// Request loop termination on the given poll.
    pub fn terminate_threads_after_checks(&self, checks: usize) {
        crate::test_ffi::terminate_threads_after_checks(checks);
    }

    #[must_use]
    /// Return the number of attempted firmware thread spawns.
    pub fn thread_spawn_count(&self) -> usize {
        crate::test_ffi::thread_spawn_count()
    }

    #[must_use]
    /// Return valid stack sizes from the first two firmware thread spawns.
    ///
    /// A missing or malformed fake-firmware value is reported as `None`.
    pub fn spawned_thread_working_area_sizes(&self) -> [Option<crate::ThreadWorkingAreaSize>; 2] {
        crate::test_ffi::thread_spawn_stacks().map(|bytes| {
            (bytes != 0)
                .then(|| crate::ThreadWorkingAreaSize::try_from_bytes(bytes))
                .and_then(Result::ok)
        })
    }

    #[must_use]
    /// Return the number of requested thread terminations.
    pub fn thread_termination_count(&self) -> usize {
        crate::test_ffi::thread_termination_count()
    }

    #[must_use]
    /// Return raw addresses from the first two termination requests.
    pub fn terminated_thread_addresses(&self) -> [Option<usize>; 2] {
        crate::test_ffi::thread_terminated().map(|address| (address != 0).then_some(address))
    }

    #[must_use]
    /// Return the number of termination-condition polls.
    pub fn thread_termination_check_count(&self) -> usize {
        crate::test_ffi::thread_termination_check_count()
    }

    #[must_use]
    /// Return the number of firmware sleep requests.
    pub fn thread_sleep_count(&self) -> usize {
        crate::test_ffi::thread_sleep_count()
    }

    #[must_use]
    /// Return durations from the first two firmware sleep requests.
    pub fn thread_sleep_durations(&self) -> [core::time::Duration; 2] {
        crate::test_ffi::thread_sleep_micros()
            .map(|micros| core::time::Duration::from_micros(u64::from(micros)))
    }

    #[must_use]
    /// Return the number of firmware priority changes.
    pub fn thread_priority_change_count(&self) -> usize {
        crate::test_ffi::thread_priority_count()
    }

    #[must_use]
    /// Return priorities from the first two firmware priority changes.
    pub fn thread_priorities(&self) -> [Option<crate::ThreadPriority>; 2] {
        crate::test_ffi::thread_priorities().map(|priority| {
            i8::try_from(priority)
                .ok()
                .and_then(|priority| crate::ThreadPriority::try_new(priority).ok())
        })
    }

    #[must_use]
    /// Configure the typed runtime motor values returned by firmware telemetry.
    pub fn with_runtime_motor(
        self,
        electrical_speed: crate::ElectricalSpeed,
        vehicle_speed: crate::VehicleSpeed,
        motor_current: crate::TotalMotorCurrent,
        input_current: crate::InputCurrent,
        duty_cycle: crate::DutyCycle,
    ) -> Self {
        self.set_runtime_motor(
            electrical_speed,
            vehicle_speed,
            motor_current,
            input_current,
            duty_cycle,
        );
        self
    }

    /// Change the simulated motor telemetry between registered callback invocations.
    pub fn set_runtime_motor(
        &self,
        electrical_speed: crate::ElectricalSpeed,
        vehicle_speed: crate::VehicleSpeed,
        motor_current: crate::TotalMotorCurrent,
        input_current: crate::InputCurrent,
        duty_cycle: crate::DutyCycle,
    ) {
        crate::test_ffi::set_runtime_motor(
            electrical_speed,
            vehicle_speed,
            motor_current,
            input_current,
            duty_cycle,
        );
    }

    #[must_use]
    /// Configure the typed positive and braking motor-current limits.
    pub fn with_motor_current_limits(
        self,
        max: crate::MotorCurrentLimit,
        min: crate::MotorCurrentLimit,
    ) -> Self {
        crate::test_ffi::set_motor_current_limits(max, min);
        self
    }

    #[must_use]
    /// Configure the typed positive and regenerative input-current limits.
    pub fn with_input_current_limits(
        self,
        max: crate::InputCurrentLimit,
        min: crate::InputCurrentLimit,
    ) -> Self {
        crate::test_ffi::set_input_current_limits(max, min);
        self
    }

    #[must_use]
    /// Configure the typed maximum motor duty-cycle limit.
    pub fn with_duty_cycle_limit(self, limit: crate::DutyCycleLimit) -> Self {
        crate::test_ffi::set_duty_cycle_limit(limit);
        self
    }

    #[must_use]
    /// Configure the typed MOSFET and motor temperature limit-start thresholds.
    pub fn with_temperature_limit_starts(
        self,
        mosfet: crate::TemperatureLimitStart,
        motor: crate::TemperatureLimitStart,
    ) -> Self {
        crate::test_ffi::set_temperature_limit_starts(mosfet, motor);
        self
    }

    #[must_use]
    /// Configure the typed firmware battery cell count.
    pub fn with_battery_cell_count(self, count: crate::BatteryCellCount) -> Self {
        crate::test_ffi::set_battery_cell_count(count);
        self
    }

    /// Configure a malformed raw battery-cell count for rejection-path tests.
    #[must_use]
    pub fn with_raw_battery_cell_count(self, count: i32) -> Self {
        crate::test_ffi::set_raw_battery_cell_count(count);
        self
    }

    #[must_use]
    /// Configure the filtered directional motor current.
    pub fn with_directional_motor_current(self, current: crate::DirectionalMotorCurrent) -> Self {
        crate::test_ffi::set_directional_motor_current(current);
        self
    }

    #[must_use]
    /// Configure the unfiltered battery input current returned by `mc_get_tot_current_in`.
    pub fn with_battery_current_unfiltered(self, current: crate::InputCurrent) -> Self {
        crate::test_ffi::set_battery_current_unfiltered(current);
        self
    }

    #[must_use]
    /// Configure the typed absolute trip distance.
    pub fn with_trip_distance(self, distance: crate::TripDistance) -> Self {
        crate::test_ffi::set_distance_abs(distance);
        self
    }

    #[must_use]
    /// Configure the typed signed trip distance.
    pub fn with_signed_trip_distance(self, distance: crate::SignedTripDistance) -> Self {
        crate::test_ffi::set_signed_distance(distance);
        self
    }

    #[must_use]
    /// Configure the typed MOSFET and motor temperatures.
    pub fn with_temperatures(
        self,
        mosfet: crate::MosfetTemperature,
        motor: crate::MotorTemperature,
    ) -> Self {
        crate::test_ffi::set_temperatures(mosfet, motor);
        self
    }

    #[must_use]
    /// Configure the typed accumulated ride totals.
    pub fn with_ride_totals(
        self,
        odometer: crate::OdometerMeters,
        amp_hours_discharged: crate::AmpHoursDischarged,
        amp_hours_charged: crate::AmpHoursCharged,
        watt_hours_discharged: crate::WattHoursDischarged,
        watt_hours_charged: crate::WattHoursCharged,
        battery_level: crate::BatteryLevel,
    ) -> Self {
        crate::test_ffi::set_ride_totals(
            odometer,
            amp_hours_discharged,
            amp_hours_charged,
            watt_hours_discharged,
            watt_hours_charged,
            battery_level,
        );
        self
    }

    #[must_use]
    /// Configure firmware's remaining battery-energy estimate.
    pub fn with_battery_level_remaining(self, remaining: crate::WattHoursRemaining) -> Self {
        crate::test_ffi::set_battery_level_remaining(remaining);
        self
    }

    #[must_use]
    /// Configure the semantic firmware fault result.
    pub fn with_firmware_fault(self, fault: crate::FirmwareFault) -> Self {
        crate::test_ffi::set_firmware_fault(fault);
        self
    }

    #[must_use]
    /// Configure the typed filtered input voltage.
    pub fn with_input_voltage(self, voltage: crate::InputVoltage) -> Self {
        crate::test_ffi::set_input_voltage(voltage);
        self
    }

    #[must_use]
    /// Configure filtered input voltage and motor temperatures together.
    pub fn with_input_voltage_and_temperatures(
        self,
        voltage: crate::InputVoltage,
        mosfet: crate::MosfetTemperature,
        motor: crate::MotorTemperature,
    ) -> Self {
        self.set_input_voltage_and_temperatures(voltage, mosfet, motor);
        self
    }

    /// Change the electrical and thermal readings between simulated callbacks.
    pub fn set_input_voltage_and_temperatures(
        &self,
        voltage: crate::InputVoltage,
        mosfet: crate::MosfetTemperature,
        motor: crate::MotorTemperature,
    ) {
        crate::test_ffi::set_input_voltage(voltage);
        crate::test_ffi::set_temperatures(mosfet, motor);
    }

    #[must_use]
    /// Configure the optional typed FOC d-axis current.
    pub fn with_d_axis_current(self, current: Option<crate::DCurrent>) -> Self {
        crate::test_ffi::set_foc_id_current(current);
        self
    }

    #[must_use]
    /// Set measured FOC q-axis current independently of commanded current.
    pub fn with_q_axis_current(self, current: crate::QCurrent) -> Self {
        crate::test_ffi::set_foc_iq_current(current);
        self
    }

    /// Count explicit motor release requests since fixture creation.
    #[must_use]
    pub fn motor_release_count(&self) -> usize {
        crate::test_ffi::motor_release_count()
    }

    #[must_use]
    /// Return the number of motor-watchdog timeout resets.
    pub fn reset_timeout_count(&self) -> usize {
        crate::test_ffi::motor_output().reset_timeout_count
    }

    #[must_use]
    /// Return the number of current-off-delay writes.
    pub fn current_off_delay_count(&self) -> usize {
        crate::test_ffi::motor_output().current_off_delay_count
    }

    #[must_use]
    /// Return the number of motor-current writes.
    pub fn current_command_count(&self) -> usize {
        crate::test_ffi::motor_output().current_count
    }

    #[must_use]
    /// Return the number of duty-cycle writes.
    pub fn duty_command_count(&self) -> usize {
        crate::test_ffi::motor_output().duty_count
    }

    #[must_use]
    /// Return the number of brake-current writes.
    pub fn brake_current_command_count(&self) -> usize {
        crate::test_ffi::motor_output().brake_current_count
    }

    #[must_use]
    /// Return the number of attempted FOC tone writes.
    pub fn foc_tone_command_count(&self) -> usize {
        crate::test_ffi::motor_output().foc_tone_count
    }

    #[must_use]
    /// Return the last current-off delay in firmware seconds.
    pub fn commanded_current_off_delay(&self) -> crate::VescSeconds {
        crate::VescSeconds::from_seconds(crate::test_ffi::motor_output().current_off_delay)
    }

    #[must_use]
    /// Return the latest motor-current write as the SDK domain type.
    pub fn commanded_current(&self) -> crate::MotorCurrent {
        crate::MotorCurrent::new(crate::Current::from_amps(
            crate::test_ffi::motor_output().current,
        ))
    }

    #[must_use]
    /// Return the latest duty-cycle write as the SDK domain type.
    pub fn commanded_duty(&self) -> crate::DutyCycle {
        crate::DutyCycle::new(crate::SignedRatio::clamped(
            crate::test_ffi::motor_output().duty,
        ))
    }

    #[must_use]
    /// Return the latest brake-current write as the SDK domain type.
    pub fn commanded_brake_current(&self) -> crate::BrakeCurrent {
        crate::BrakeCurrent::new(crate::Current::from_amps(
            crate::test_ffi::motor_output().brake_current,
        ))
    }

    #[must_use]
    /// Return the latest FOC tone channel, if the fake recorded a valid channel.
    pub fn commanded_foc_tone_channel(&self) -> Option<crate::AudioChannel> {
        u8::try_from(crate::test_ffi::motor_output().foc_tone_channel)
            .ok()
            .and_then(|channel| crate::AudioChannel::try_new(channel).ok())
    }

    #[must_use]
    /// Return the latest FOC tone frequency.
    pub fn commanded_foc_tone_frequency(&self) -> crate::Frequency {
        crate::Frequency::from_hertz(crate::test_ffi::motor_output().foc_tone_frequency)
    }

    #[must_use]
    /// Return the latest firmware PID-position offset write.
    pub fn pid_position_offset(&self) -> crate::PidPosition {
        crate::PidPosition::new(crate::Angle::from_degrees(
            crate::test_ffi::pid_position_offset(),
        ))
    }

    #[must_use]
    /// Return the latest FOC tone voltage.
    pub fn commanded_foc_tone_voltage(&self) -> crate::Voltage {
        crate::Voltage::from_volts(crate::test_ffi::motor_output().foc_tone_voltage)
    }

    #[must_use]
    /// Return whether the latest PID-position offset write requested persistence.
    pub fn pid_position_offset_was_stored(&self) -> bool {
        crate::test_ffi::pid_position_offset_stored()
    }
}

#[cfg(all(feature = "test-support", not(test)))]
impl Default for FirmwareTest {
    fn default() -> Self {
        Self::new()
    }
}

use vescpkg_rs_sys::ExtensionHandler;
use vescpkg_rs_sys::LbmValue;

/// Install borrowed state for callback-focused host tests.
///
/// Returns `None` when the store already contains state.
pub fn install_state<'a, T: Send + 'static>(
    store: &'a crate::PackageStateStore<T>,
    state: &'a mut T,
) -> Option<impl Drop + 'a> {
    struct ClearOnDrop<'a, T: Send + 'static>(&'a crate::PackageStateStore<T>);
    impl<T: Send + 'static> Drop for ClearOnDrop<'_, T> {
        fn drop(&mut self) {
            self.0.clear();
        }
    }
    // SAFETY: the returned guard clears the store before the borrowed state can expire.
    unsafe { store.install(state) }.then(|| ClearOnDrop(store))
}

/// Clear package state left behind by a callback-focused host test.
pub fn clear_state<T: Send + 'static>(store: &crate::PackageStateStore<T>) {
    store.clear();
}

/// Build a startup context for a typed loader fixture.
pub fn package_start(info: &mut crate::LoaderInfo) -> crate::PackageStart<'_> {
    crate::PackageStart::from_info(info)
}

/// Run and clear the loader-owned package stop hook.
pub fn stop_package(info: &mut crate::LoaderInfo) -> bool {
    info.stop_for_test()
}

/// Build a startup context with no loader metadata for rejection-path tests.
#[must_use]
pub fn package_start_without_loader() -> crate::PackageStart<'static> {
    // SAFETY: this fixture deliberately models an absent loader with a null pointer.
    unsafe { crate::PackageStart::from_raw(core::ptr::null_mut()) }
}

/// Semantic extension registry for downstream package tests.
pub struct TestExtensionRegistry {
    bindings: FakeBindings,
}

impl TestExtensionRegistry {
    /// Create a registry that accepts extension registration.
    #[must_use]
    pub fn accepting() -> Self {
        Self {
            bindings: FakeBindings::new(),
        }
    }

    /// Create a registry that rejects extension registration.
    #[must_use]
    pub fn rejecting() -> Self {
        Self {
            bindings: FakeBindings::rejecting(),
        }
    }

    /// Register stateless extension descriptors through the package loader test seam.
    ///
    /// # Errors
    ///
    /// Returns [`crate::PackageStartError`] when registration fails.
    pub fn register<const N: usize>(
        &self,
        start: &mut crate::PackageStart<'_>,
        descriptors: [crate::ExtensionDescriptor; N],
    ) -> Result<crate::ExtensionRegistration, crate::PackageStartError> {
        let lifecycle = PackageLifecycle::new(&self.bindings);
        start.register_extensions_partial_with(&lifecycle, descriptors)
    }

    /// Register stateful extension descriptors through the package loader test seam.
    ///
    /// # Errors
    ///
    /// Returns [`crate::PackageStartError`] when registration fails.
    pub fn register_stateful<S: crate::PackageRuntimeState, const N: usize>(
        &self,
        start: &mut crate::StatefulPackageStart<'_, S>,
        descriptors: [crate::ExtensionDescriptor<S>; N],
    ) -> Result<crate::ExtensionRegistration, crate::PackageStartError> {
        let lifecycle = PackageLifecycle::new(&self.bindings);
        start.register_extensions_partial_with(&lifecycle, descriptors)
    }

    /// Number of registration calls observed.
    #[must_use]
    pub fn registration_count(&self) -> usize {
        self.bindings.add_calls.get()
    }

    /// Most recently registered extension name.
    #[must_use]
    pub fn last_registered_name(&self) -> Option<&'static str> {
        let pointer = self.bindings.last_name.get();
        if pointer == 0 {
            return None;
        }

        let pointer = core::ptr::with_exposed_provenance(pointer);
        // SAFETY: `add_extension` stores the pointer to a static, NUL-terminated name.
        unsafe { CStr::from_ptr(pointer) }.to_str().ok()
    }
}

/// Private extension registration bindings used by `TestExtensionRegistry`.
pub(crate) struct FakeBindings {
    /// Number of extension add calls observed.
    pub(crate) add_calls: Cell<usize>,
    /// Last extension name pointer passed to registration.
    pub(crate) last_name: Cell<usize>,
    /// Last handler pointer passed to registration.
    pub(crate) last_handler: Cell<usize>,
    add_results: Cell<[bool; 2]>,
}

impl Default for FakeBindings {
    fn default() -> Self {
        Self::new()
    }
}

impl FakeBindings {
    /// Creates fake bindings that accept both extension registrations.
    pub fn new() -> Self {
        Self::with_add_results([true, true])
    }

    /// Creates fake bindings that reject extension registrations.
    pub fn rejecting() -> Self {
        Self::with_add_results([false, false])
    }

    /// Creates fake bindings with explicit add results for two registrations.
    pub fn with_add_results(add_results: [bool; 2]) -> Self {
        Self {
            add_calls: Cell::new(0),
            last_name: Cell::new(0),
            last_handler: Cell::new(0),
            add_results: Cell::new(add_results),
        }
    }
}

impl LbmBindings for FakeBindings {
    #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
    unsafe fn add_extension(&self, name: *const c_char, handler: ExtensionHandler) -> bool {
        self.add_calls.set(self.add_calls.get().saturating_add(1));
        self.last_name.set(name.addr());
        self.last_handler
            .set(crate::lifecycle_core::extension_handler_address(handler));
        let index = self.add_calls.get().saturating_sub(1).min(1);
        self.add_results.get().get(index).copied().unwrap_or(false)
    }

    unsafe fn is_number(&self, _value: LbmValue) -> bool {
        false
    }

    unsafe fn decode_i32(&self, _value: LbmValue) -> i32 {
        0
    }

    unsafe fn decode_f32(&self, _value: LbmValue) -> f32 {
        0.0
    }
}

/// Fake app-data bindings used by lifecycle and loopback runtime tests.
#[cfg(test)]
pub(crate) struct FakeAppDataBindings {
    /// Number of app-data handler invocations observed.
    pub handler_calls: Cell<usize>,
    /// Tick count returned by the fake timer binding.
    pub ticks: Cell<u32>,
    /// Number of app-data send calls observed.
    pub send_calls: Cell<usize>,
    /// Last app-data handler pointer passed to registration.
    pub last_handler: Cell<usize>,
    /// Last outbound data pointer passed to send.
    pub last_data: Cell<usize>,
    /// Last outbound data length passed to send.
    pub last_len: Cell<u32>,
    /// Number of custom-config registration calls observed.
    pub custom_config_register_calls: Cell<usize>,
    /// Last custom-config get callback pointer passed to registration.
    pub last_custom_config_get: Cell<usize>,
    /// Last custom-config set callback pointer passed to registration.
    pub last_custom_config_set: Cell<usize>,
    /// Last custom-config XML callback pointer passed to registration.
    pub last_custom_config_xml: Cell<usize>,
    /// Number of custom-config clear calls observed.
    pub custom_config_clear_calls: Cell<usize>,
    /// Number of IMU read callback registration calls observed.
    pub imu_read_callback_calls: Cell<usize>,
    /// Last IMU read callback pointer passed to registration.
    pub last_imu_read_callback: Cell<usize>,
    /// Fake package ARG pointer returned by the app-data binding.
    pub app_data_arg: Cell<usize>,
    set_handler_result: Cell<bool>,
}

#[derive(Clone, Copy)]
#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
enum FirmwareCallResult {
    Accept,
    Reject,
}

#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
impl FirmwareCallResult {
    const fn from_bool(value: bool) -> Self {
        if value { Self::Accept } else { Self::Reject }
    }

    const fn accepted(self) -> bool {
        match self {
            Self::Accept => true,
            Self::Reject => false,
        }
    }
}

#[derive(Clone, Copy)]
#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
struct FakeAppDataResults {
    set_handler: FirmwareCallResult,
}

#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
impl FakeAppDataResults {
    const ACCEPT_ALL: Self = Self {
        set_handler: FirmwareCallResult::Accept,
    };
}

#[cfg(test)]
impl Default for FakeAppDataBindings {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
impl FakeAppDataBindings {
    /// Creates fake app-data bindings with zero timer ticks.
    pub fn new() -> Self {
        Self::with_ticks(0)
    }

    /// Creates fake app-data bindings returning `ticks` from the timer.
    pub fn with_ticks(ticks: u32) -> Self {
        Self::with_ticks_and_results(ticks, FakeAppDataResults::ACCEPT_ALL)
    }

    /// Creates fake app-data bindings with an explicit handler registration result.
    #[cfg(test)]
    pub fn with_set_handler_result(set_handler_result: bool) -> Self {
        Self::with_ticks_and_results(
            0,
            FakeAppDataResults {
                set_handler: FirmwareCallResult::from_bool(set_handler_result),
            },
        )
    }

    fn with_ticks_and_results(ticks: u32, results: FakeAppDataResults) -> Self {
        Self {
            handler_calls: Cell::new(0),
            ticks: Cell::new(ticks),
            send_calls: Cell::new(0),
            last_handler: Cell::new(0),
            last_data: Cell::new(0),
            last_len: Cell::new(0),
            custom_config_register_calls: Cell::new(0),
            last_custom_config_get: Cell::new(0),
            last_custom_config_set: Cell::new(0),
            last_custom_config_xml: Cell::new(0),
            custom_config_clear_calls: Cell::new(0),
            imu_read_callback_calls: Cell::new(0),
            last_imu_read_callback: Cell::new(0),
            app_data_arg: Cell::new(0),
            set_handler_result: Cell::new(results.set_handler.accepted()),
        }
    }
}

#[cfg(test)]
impl AppDataBindings for FakeAppDataBindings {
    unsafe fn set_app_data_handler(&self, handler: AppDataHandler) -> bool {
        self.handler_calls.set(self.handler_calls.get() + 1);
        self.last_handler.set(handler as *const () as usize);
        self.set_handler_result.get()
    }

    unsafe fn clear_app_data_handler(&self) -> bool {
        self.handler_calls.set(self.handler_calls.get() + 1);
        self.last_handler.set(0);
        true
    }

    fn system_time_ticks(&self) -> u32 {
        self.ticks.get()
    }

    fn system_time_seconds(&self) -> f32 {
        crate::SystemInstant::from_ticks(self.ticks.get())
            .since_wrap()
            .as_vesc_seconds()
            .as_seconds()
    }

    fn timestamp_age_seconds(&self, timestamp: u32) -> f32 {
        crate::SystemInstant::from_ticks(self.ticks.get())
            .wrapping_duration_since(crate::SystemInstant::from_ticks(timestamp))
            .as_vesc_seconds()
            .as_seconds()
    }

    fn timer_time_now(&self) -> u32 {
        self.ticks.get()
    }

    fn timer_seconds_elapsed_since(&self, timestamp: u32) -> f32 {
        crate::test_timer_seconds(self.ticks.get().wrapping_sub(timestamp))
    }

    fn arg(&self, _prog_addr: PackageProgramAddress) -> Option<PackageArgument> {
        core::ptr::NonNull::new(self.app_data_arg.get() as *mut core::ffi::c_void)
            .map(PackageArgument::new)
    }

    unsafe fn send_app_data(&self, data: *const u8, len: u32) {
        self.send_calls.set(self.send_calls.get() + 1);
        self.last_data.set(data as usize);
        self.last_len.set(len);
    }
}

#[cfg(test)]
impl CustomConfigBindings for FakeAppDataBindings {
    unsafe fn register_custom_config(
        &self,
        get_cfg: CustomConfigGet,
        set_cfg: CustomConfigSet,
        get_cfg_xml: CustomConfigXml,
    ) {
        self.custom_config_register_calls
            .set(self.custom_config_register_calls.get() + 1);
        self.last_custom_config_get
            .set(get_cfg as *const () as usize);
        self.last_custom_config_set
            .set(set_cfg as *const () as usize);
        self.last_custom_config_xml
            .set(get_cfg_xml as *const () as usize);
    }

    unsafe fn clear_custom_configs(&self) {
        self.custom_config_clear_calls
            .set(self.custom_config_clear_calls.get() + 1);
        self.last_custom_config_get.set(0);
        self.last_custom_config_set.set(0);
        self.last_custom_config_xml.set(0);
    }
}

#[cfg(test)]
impl ImuReadCallbackBindings for FakeAppDataBindings {
    unsafe fn set_imu_read_callback(&self, callback: ImuReadCallback) {
        self.imu_read_callback_calls
            .set(self.imu_read_callback_calls.get() + 1);
        self.last_imu_read_callback
            .set(callback as *const () as usize);
    }

    unsafe fn clear_imu_read_callback(&self) {
        self.imu_read_callback_calls
            .set(self.imu_read_callback_calls.get() + 1);
        self.last_imu_read_callback.set(0);
    }
}

/// C ABI stubs linked by host-side tests.
#[cfg(any(test, feature = "test-support"))]
pub(crate) mod stubs {
    /// # Safety
    ///
    /// Test-only no-op; callers must satisfy the real extension handler ABI.
    #[cfg(test)]
    pub unsafe extern "C" fn extension_handler(_args: *mut u32, _count: u32) -> u32 {
        0
    }

    /// # Safety
    ///
    /// Test-only no-op; callers must satisfy the real stop handler ABI.
    #[cfg(test)]
    pub unsafe extern "C" fn stop_handler(_arg: *mut core::ffi::c_void) {}

    /// # Safety
    ///
    /// Test-only no-op; callers must satisfy the real app-data handler ABI.
    #[cfg(test)]
    pub unsafe extern "C" fn app_data_handler(_data: *mut u8, _len: u32) {}

    /// # Safety
    ///
    /// Test-only no-op; callers must satisfy the real IMU callback ABI.
    #[cfg(test)]
    pub unsafe extern "C" fn imu_read_callback(
        _acc: *mut f32,
        _gyro: *mut f32,
        _mag: *mut f32,
        _dt: f32,
    ) {
    }
}

#[cfg(test)]
mod tests {
    use super::{FakeAppDataBindings, FakeBindings, install_state, stubs};
    use crate::bindings::{
        AppDataBindings, CustomConfigBindings, ImuReadCallbackBindings, LbmBindings,
    };
    use crate::ffi::ImuReadCallback;
    use vescpkg_rs_sys::ExtensionHandler;

    struct OwnedTestState;

    static OWNED_TEST_STATE: crate::PackageStateStore<OwnedTestState> =
        crate::PackageStateStore::new();

    impl crate::PackageRuntimeState for OwnedTestState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &OWNED_TEST_STATE
        }
    }

    #[test]
    fn failed_borrowed_state_install_preserves_the_existing_state() {
        let mut store = crate::PackageStateStore::new();
        let mut first = 1_u8;
        let first_guard = install_state(&store, &mut first);
        assert!(first_guard.is_some());

        let mut second = 2_u8;
        assert!(install_state(&store, &mut second).is_none());
        assert_eq!(super::with_installed_state(&store, |state| *state), Some(1));

        drop(first_guard);
        assert_eq!(store.with(|state| *state), None);
    }

    #[test]
    fn stop_package_runs_the_owned_state_stop_hook_once() {
        let mut info = crate::LoaderInfo::new();
        let started = super::package_start(&mut info)
            .install_runtime_state(OwnedTestState)
            .unwrap();
        assert!(started.finish_start(true));

        assert!(super::stop_package(&mut info));
        assert!(!OWNED_TEST_STATE.is_installed());
        assert!(!super::stop_package(&mut info));
    }

    #[test]
    fn test_package_and_test_callback_context_drive_production_handlers() {
        struct HarnessState {
            counter: u32,
            last_byte: u8,
            config: [u8; 2],
        }

        struct HarnessPackage;
        struct HarnessAppData;
        struct HarnessConfig;

        impl crate::VescPackage for HarnessPackage {
            type State = HarnessState;

            fn start(
                start: crate::PackageStart<'_>,
            ) -> Result<crate::StatefulPackageStart<'_, Self::State>, crate::PackageStartError>
            {
                start.install_runtime_state(HarnessState {
                    counter: 1,
                    last_byte: 0,
                    config: [10, 20],
                })
            }
        }

        crate::vesc_package!(HarnessPackage, state = HarnessState, library);

        impl crate::AppDataHandler for HarnessAppData {
            type State = HarnessState;

            fn handle(
                context: &mut crate::StatefulCallbackContext<'_, Self::State>,
                packet: crate::AppDataPacket<'_>,
                reply: &mut crate::AppDataReply<'_>,
            ) {
                let first = packet.as_bytes().first().copied().unwrap_or(0);
                context.with_state_mut(|state| {
                    state.counter += 1;
                    state.last_byte = first;
                });
                let count = context.with_state(|state| state.counter);
                let _ = reply.write(&[first, count as u8]);
            }
        }

        impl crate::StatefulCustomConfigCallback<2> for HarnessConfig {
            type State = HarnessState;
            type Error = u8;

            fn default_config() -> crate::ConfigBytes<'static, 2> {
                crate::ConfigBytes::new(&[0, 0])
            }

            fn current_config(state: &Self::State) -> crate::ConfigBytes<'_, 2> {
                crate::ConfigBytes::new(&state.config)
            }

            fn set_config(
                context: &mut crate::StatefulCallbackContext<'_, Self::State>,
                config: crate::ConfigBytes<'_, 2>,
            ) -> Result<(), Self::Error> {
                let bytes = *config.as_bytes();
                if bytes[0] == 0 {
                    return Err(1);
                }
                context.with_state_mut(|state| state.config = bytes);
                Ok(())
            }

            fn config_xml() -> crate::ConfigXml<'static> {
                crate::ConfigXml::new(b"<Harness/>")
            }
        }

        // Direct local-state callback testing without global install.
        let mut local = HarnessState {
            counter: 10,
            last_byte: 0,
            config: [1, 2],
        };
        {
            let mut ctx = super::TestCallbackContext::new(&mut local);
            let outcome = ctx.app_data::<HarnessAppData>(&[7]);
            assert_eq!(outcome.state_phase_count(), 2);
            assert_eq!(outcome.reply(), Some(&[7, 11][..]));
            assert_eq!(ctx.set_custom_config::<HarnessConfig, 2>(&[0, 9]), Err(1));
            assert_eq!(ctx.set_custom_config::<HarnessConfig, 2>(&[3, 4]), Ok(()));
        }
        assert_eq!(local.counter, 11);
        assert_eq!(local.last_byte, 7);
        assert_eq!(local.config, [3, 4]);

        // Full RAII TestPackage lifecycle + Drop cleanup.
        {
            let package = super::TestPackage::<HarnessPackage>::start().expect("start package");
            assert!(package.is_state_installed());
            let outcome = package
                .app_data::<HarnessAppData>(&[9])
                .expect("dispatch app data");
            assert_eq!(outcome.state_phase_count(), 2);
            assert_eq!(outcome.reply(), Some(&[9, 2][..]));
            assert_eq!(
                package.set_custom_config::<HarnessConfig, 2>(&[5, 6]),
                Some(Ok(()))
            );
            assert_eq!(
                package.current_custom_config::<HarnessConfig, 2>(),
                Some([5, 6])
            );
            assert_eq!(package.with_state(|state| state.last_byte), Some(9));
        }
        assert!(!super::is_package_state_installed::<HarnessState>());
    }

    #[test]
    fn fake_bindings_default_and_rejecting_paths() {
        let accepting = FakeBindings::default();
        let rejecting = FakeBindings::rejecting();

        // SAFETY: static C string literals and stub handler satisfy `FakeBindings::add_extension`.
        unsafe {
            assert!(accepting.add_extension(
                c"ext-a".as_ptr(),
                stubs::extension_handler as ExtensionHandler
            ));
            assert!(!rejecting.add_extension(
                c"ext-b".as_ptr(),
                stubs::extension_handler as ExtensionHandler
            ));
        }

        assert_eq!(accepting.add_calls.get(), 1);
        assert_eq!(rejecting.add_calls.get(), 1);
    }

    #[test]
    fn fake_app_data_bindings_track_handler_send_and_ticks() {
        unsafe extern "C" fn handler(_data: *mut u8, _len: u32) {}
        let bindings = FakeAppDataBindings::with_ticks(999);

        assert_eq!(bindings.system_time_ticks(), 999);
        // SAFETY: `handler` is a static C ABI fn and `[1_u8, 2]` is live for `send_app_data`.
        unsafe {
            assert!(bindings.set_app_data_handler(handler));
            bindings.send_app_data([1_u8, 2].as_ptr(), 2);
            assert!(bindings.clear_app_data_handler());
        }

        assert_eq!(bindings.handler_calls.get(), 2);
        assert_eq!(bindings.send_calls.get(), 1);
        assert_eq!(bindings.last_len.get(), 2);
        assert_eq!(bindings.last_handler.get(), 0);
    }

    #[test]
    fn fake_app_data_bindings_track_custom_config_registration() {
        unsafe extern "C" fn get_cfg(_data: *mut u8, _is_default: bool) -> core::ffi::c_int {
            0
        }

        unsafe extern "C" fn set_cfg(_data: *mut u8) -> bool {
            true
        }

        unsafe extern "C" fn get_cfg_xml(_data: *mut *mut u8) -> core::ffi::c_int {
            0
        }

        let bindings = FakeAppDataBindings::new();
        // SAFETY: all three static C ABI stubs satisfy `FakeAppDataBindings`'s contract.
        unsafe {
            // Float Out Boy v1.2.1 registers these three callbacks at `src/main.c:2456`;
            // the VESC function-table slots are declared in
            // `vesc_pkg_lib/vesc_c_if.h:549-553`.
            bindings.register_custom_config(get_cfg, set_cfg, get_cfg_xml);
            bindings.clear_custom_configs();
        }

        assert_eq!(bindings.custom_config_register_calls.get(), 1);
        assert_eq!(bindings.custom_config_clear_calls.get(), 1);
    }

    #[test]
    fn fake_app_data_bindings_track_imu_read_callback_registration() {
        let bindings = FakeAppDataBindings::new();

        // SAFETY: `stubs::imu_read_callback` is a static C ABI fn matching `ImuReadCallback`.
        unsafe {
            // Float Out Boy v1.2.1 registers `imu_ref_callback` at `src/main.c:2455`
            // and clears it during stop at `src/main.c:2401`.
            bindings.set_imu_read_callback(stubs::imu_read_callback as ImuReadCallback);
        }
        assert_eq!(
            bindings.last_imu_read_callback.get(),
            stubs::imu_read_callback as *const () as usize
        );
        // SAFETY: clears the callback registered on the fake bindings above.
        unsafe {
            bindings.clear_imu_read_callback();
        }

        assert_eq!(bindings.imu_read_callback_calls.get(), 2);
        assert_eq!(bindings.last_imu_read_callback.get(), 0);
    }

    #[test]
    fn stub_handlers_are_callable() {
        // SAFETY: test stubs ignore null pointers with zero lengths.
        unsafe {
            stubs::extension_handler(core::ptr::null_mut(), 0);
            stubs::stop_handler(core::ptr::null_mut());
            stubs::app_data_handler(core::ptr::null_mut(), 0);
        }
    }
}
