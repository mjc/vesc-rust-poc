//! Deterministic host-side runner for [`VescApp`](super::VescApp).

use super::{AppInputs, VescApp};
use crate::firmware::AppDataReplyBuffer;

/// Runs an app on the host without sleeping or requiring firmware.
///
/// Call [`step`](Self::step) for each sample. For finer control, set inputs
/// with [`set_inputs`](Self::set_inputs) and advance the clock independently
/// using [`advance_ms`](Self::advance_ms).
pub struct AppSimulator<A: VescApp> {
    state: A,
    inputs: AppInputs,
    elapsed_ms: u64,
    reply: AppDataReplyBuffer,
}

impl<A: VescApp> AppSimulator<A> {
    /// Starts an app and creates its simulator state.
    #[must_use]
    pub fn new() -> Self {
        Self {
            state: A::start(),
            inputs: AppInputs::default(),
            elapsed_ms: 0,
            reply: AppDataReplyBuffer::new(),
        }
    }

    /// Sets the inputs used by subsequent update callbacks.
    pub fn set_inputs(&mut self, inputs: AppInputs) {
        self.inputs = inputs.finite();
    }

    /// Deliver a sample and advance one full update interval.
    /// Any partial interval already elapsed carries over to the next call.
    pub fn step(&mut self, inputs: AppInputs) {
        self.set_inputs(inputs);
        self.advance_ms(u32::from(super::interval_ms::<A>()));
    }

    /// Advances simulated time and runs every update interval that completes.
    pub fn advance_ms(&mut self, ms: u32) {
        let interval = u64::from(super::interval_ms::<A>());
        let total = self.elapsed_ms.saturating_add(u64::from(ms));
        let updates = total / interval;
        self.elapsed_ms = total % interval;
        for _ in 0..updates {
            self.state.update(self.inputs);
        }
    }

    /// Dispatches one message and returns the response bytes, if any.
    ///
    /// Reply storage is reused and cleared for every message, so each returned
    /// slice remains valid until the next call to this method.
    pub fn message(&mut self, message: &[u8]) -> Option<&[u8]> {
        self.reply.clear();
        {
            let mut reply = crate::AppDataReply::new(&mut self.reply);
            self.state.on_message(message, &mut reply);
        }
        self.reply.as_bytes()
    }

    /// Returns the app's current state.
    #[must_use]
    pub fn state(&self) -> &A {
        &self.state
    }

    /// Stops the app. Calling this consumes the simulator and invokes stop once.
    pub fn stop(self) {
        drop(self);
    }
}

impl<A: VescApp> Default for AppSimulator<A> {
    fn default() -> Self {
        Self::new()
    }
}

impl<A: VescApp> Drop for AppSimulator<A> {
    fn drop(&mut self) {
        self.state.stop();
    }
}

impl<A: super::ConfigurableApp> AppSimulator<A> {
    /// Read the configuration that the app sees on its next update.
    #[must_use]
    pub fn settings(&self) -> &crate::Settings<A::Config> {
        self.state.settings()
    }

    /// Edit settings or load a saved record with the same checks as firmware.
    pub fn settings_mut(&mut self) -> &mut crate::Settings<A::Config> {
        self.state.settings_mut()
    }

    /// Apply a new configuration without restarting the app.
    ///
    /// # Errors
    /// Returns a field error and leaves the active settings intact on failure.
    pub fn configure(&mut self, value: A::Config) -> Result<(), crate::ConfigError> {
        self.settings_mut().replace(value)
    }
}
