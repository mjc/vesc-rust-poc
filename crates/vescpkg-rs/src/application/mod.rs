//! Application lifecycle shared by firmware packages and host simulations.

use core::marker::PhantomData;
use core::time::Duration;

use crate::{
    AppDataReply, FirmwareThread, FirmwareThreads, PackageRuntimeState, PackageStart,
    PackageStartResult, ThreadContext, ThreadSpec,
};

mod inputs;
pub use inputs::AppInputs;
#[cfg(not(target_arch = "arm"))]
mod simulator;
#[cfg(not(target_arch = "arm"))]
pub use simulator::AppSimulator;

/// A stateful app that receives periodic readings and messages.
///
/// The SDK owns one instance per package. Firmware serializes access to it
/// across updates and messages. Keep both methods short and avoid blocking.
/// Use `vesc_app!(Package, state = MyApp)` to connect it to the loader.
/// On the host, use `AppSimulator::<MyApp>::new()` to supply readings and time.
///
/// ```
/// use vescpkg_rs::{AppDataReply, AppInputs, AppSimulator, VescApp};
///
/// struct Meter(u32);
///
/// impl VescApp for Meter {
///     fn start() -> Self { Self(0) }
///
///     fn update(&mut self, inputs: AppInputs) {
///         if inputs.erpm.is_some() {
///             self.0 = self.0.saturating_add(1);
///         }
///     }
///
///     fn on_message(&mut self, message: &[u8], reply: &mut AppDataReply<'_>) {
///         if message == b"count" {
///             let _ = reply.write(&self.0.to_be_bytes());
///         }
///     }
/// }
///
/// let mut app = AppSimulator::<Meter>::new();
/// app.set_inputs(AppInputs { erpm: Some(900.0), ..Default::default() });
/// app.advance_ms(250);
/// assert_eq!(app.message(b"count"), Some(&2_u32.to_be_bytes()[..]));
/// ```
pub trait VescApp: Send + Sized + 'static {
    /// Requested delay in milliseconds before each update, from 1 to 1000.
    /// The controller also spends time sampling and running your code.
    const UPDATE_INTERVAL_MS: u16 = 100;

    /// Construct the state shared by messages and updates.
    fn start() -> Self;

    /// Handle one set of readings. Absent values mean no valid sample.
    fn update(&mut self, _inputs: AppInputs) {}

    /// Write a response to one request or leave the reply empty to stay silent.
    fn on_message(&mut self, _message: &[u8], _reply: &mut AppDataReply<'_>) {}

    /// Called before dropping installed state, including startup rollback.
    fn stop(&mut self) {}
}

const fn interval_ms<A: VescApp>() -> u16 {
    const {
        assert!(
            A::UPDATE_INTERVAL_MS > 0 && A::UPDATE_INTERVAL_MS <= 1000,
            "VescApp::UPDATE_INTERVAL_MS must be between 1 and 1000"
        );
    }
    A::UPDATE_INTERVAL_MS
}

struct Worker<A>(PhantomData<A>);

impl<A> Default for Worker<A> {
    fn default() -> Self {
        Self(PhantomData)
    }
}

impl<A: VescApp + PackageRuntimeState> FirmwareThread for Worker<A> {
    type State = A;

    fn run(self, ctx: &mut ThreadContext<A>) {
        let firmware = ctx.firmware();
        let threads = firmware.threads();
        // The firmware table is fixed for the lifetime of this worker.
        let presence = firmware.capabilities().presence();
        while wait_for_update(&threads, interval_ms::<A>()) {
            let inputs = AppInputs::sample(firmware, presence);
            let _ = ctx.with_state_mut(|app| app.update(inputs));
        }
    }
}

// Firmware waits for the worker to exit during unload. Poll between
// bounded sleeps so a slow sampling rate does not delay shutdown.
fn wait_for_update(threads: &impl FirmwareThreads, mut remaining_ms: u16) -> bool {
    while !threads.should_terminate() {
        if remaining_ms == 0 {
            return true;
        }
        let chunk = remaining_ms.min(25);
        threads.sleep_for(Duration::from_millis(u64::from(chunk)));
        remaining_ms = remaining_ms.saturating_sub(chunk);
    }
    false
}

/// Install the app before publishing any callback or worker.
///
/// # Errors
///
/// Rolls back installed resources if registration or thread creation fails.
#[doc(hidden)]
pub fn start_application<P>(start: PackageStart<'_>) -> PackageStartResult<'_, P::State>
where
    P: crate::__macro_support::PackageAppDataCallback,
    P::State: VescApp,
{
    let mut installed = start.install_runtime_state(P::State::start())?;
    installed.register_app_data::<P>()?;
    installed.spawn_threads([ThreadSpec::stateful::<Worker<P::State>, 2_048>(
        crate::thread_name!("VESC App"),
    )])?;
    Ok(installed)
}

#[cfg(test)]
mod tests {
    use super::wait_for_update;
    use crate::thread::{ThreadApi, test_support::FakeThreadBindings};

    #[test]
    fn worker_waits_one_interval_and_can_stop_during_a_long_wait() {
        let bindings = FakeThreadBindings::new();
        assert!(wait_for_update(&ThreadApi::new(&bindings), 63));
        assert_eq!(&bindings.sleep_micros.get()[..3], &[25_000, 25_000, 13_000]);
        let bindings = FakeThreadBindings::new().with_termination_after_checks(2);
        assert!(!wait_for_update(&ThreadApi::new(&bindings), 1000));
        assert_eq!(bindings.sleep_calls.get(), 1);
        let bindings = FakeThreadBindings::new().with_termination_after_checks(1);
        assert!(!wait_for_update(&ThreadApi::new(&bindings), 1));
        assert_eq!(bindings.sleep_calls.get(), 0);
    }
}
