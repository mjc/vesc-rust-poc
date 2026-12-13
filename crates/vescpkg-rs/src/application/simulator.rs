//! Deterministic host-side runner for [`VescApp`](super::VescApp).

use super::{
    AppClock, AppContext, AppFailure, AppInputs, AppOutputs, AppReadings, AppSettings, VescApp,
};
use crate::Power;
use crate::firmware::AppDataReplyBuffer;
use core::time::Duration;
use std::vec::Vec;

mod simulation;
#[allow(unused_imports)]
pub use simulation::run_simulation_cli_with_config;
pub use simulation::{
    CsvRideReplay, ReplayError, ReplayFrame, ReplayOptions, ScenarioBuilder, ScenarioError,
    ScenarioFrame, SimulatedFailure, SimulationCliError, SimulationScenario, run_simulation_cli,
};

/// Runs an app on the host without sleeping or requiring firmware.
///
/// Call [`step`](Self::step) for each sample. For finer control, set inputs
/// with [`set_inputs`](Self::set_inputs) and advance the clock independently
/// using [`advance_ms`](Self::advance_ms).
pub struct AppSimulator<A: VescApp> {
    state: A,
    inputs: AppInputs,
    elapsed_ms: u64,
    clock_elapsed_ms: u64,
    previous_callback_ms: Option<u64>,
    tick: u64,
    readings: AppReadings,
    app_settings: AppSettings,
    outputs: AppOutputs,
    snapshots: Vec<SimulationSnapshot>,
    dropped_snapshots: u64,
    failures: Vec<SimulationFailureRecord>,
    reply: AppDataReplyBuffer,
}

/// Inputs, clock, and outputs observed during one scheduled app update.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimulationSnapshot {
    /// Clock value for the callback.
    pub clock: AppClock,
    /// Legacy sensor inputs for the callback.
    pub inputs: AppInputs,
    /// Typed controller readings for the callback.
    pub readings: AppReadings,
    /// Bounded events and telemetry emitted by the callback.
    pub outputs: AppOutputs,
}

/// One deliberate fault injected while running a scenario.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimulationFailureRecord {
    /// Scenario time at which the fault was attached.
    pub timestamp_ms: u64,
    /// Kind of fault injected.
    pub failure: SimulatedFailure,
}

/// Maximum output snapshots retained by one simulator.
pub const SIMULATOR_SNAPSHOT_CAPACITY: usize = 100_000;
/// Owned serialized settings that can initialize a fresh simulator instance.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SimulatorSettingsRecord {
    bytes: Vec<u8>,
}

impl SimulatorSettingsRecord {
    /// Serialized configuration bytes, including its schema signature.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes
    }
}

impl<A: VescApp> AppSimulator<A> {
    /// Starts an app and creates its simulator state.
    #[must_use]
    pub fn new() -> Self {
        Self {
            state: A::start(),
            inputs: AppInputs::default(),
            elapsed_ms: 0,
            clock_elapsed_ms: 0,
            previous_callback_ms: None,
            tick: 0,
            readings: AppReadings::default(),
            app_settings: AppSettings::default(),
            outputs: AppOutputs::new(),
            snapshots: Vec::new(),
            dropped_snapshots: 0,
            failures: Vec::new(),
            reply: AppDataReplyBuffer::new(),
        }
    }

    /// Sets the inputs used by subsequent update callbacks.
    pub fn set_inputs(&mut self, inputs: AppInputs) {
        self.inputs = inputs.finite();
        let derived = AppReadings::from_inputs(self.inputs, self.app_settings);
        self.readings.electrical_speed = derived.electrical_speed;
        self.readings.mechanical_speed = derived.mechanical_speed;
        self.readings.battery_voltage = derived.battery_voltage;
        self.readings.battery_power =
            battery_power(self.readings.battery_current, derived.battery_voltage);
    }

    /// Sets typed controller readings used by subsequent updates.
    pub fn set_readings(&mut self, readings: AppReadings) {
        self.readings = AppReadings {
            battery_power: battery_power(readings.battery_current, readings.battery_voltage),
            ..readings
        };
    }

    /// Sets controller settings copied into subsequent update contexts.
    pub fn set_app_settings(&mut self, settings: AppSettings) {
        self.app_settings = settings;
        self.set_inputs(self.inputs);
    }

    /// Deliver a sample and advance one full update interval.
    /// Any partial interval already elapsed carries over to the next call.
    pub fn step(&mut self, inputs: AppInputs) {
        self.set_inputs(inputs);
        self.advance_ms(u32::from(super::interval_ms::<A>()));
    }

    /// Set typed readings and advance one interval without deriving over them from legacy inputs.
    pub fn step_with_readings(&mut self, readings: AppReadings) {
        self.set_readings(readings);
        self.advance_ms(u32::from(super::interval_ms::<A>()));
    }

    /// Set typed readings and invoke one update at an exact timestamp.
    pub fn step_readings(&mut self, timestamp_ms: u64, readings: AppReadings) {
        self.set_readings(readings);
        self.clock_elapsed_ms = timestamp_ms;
        let delta = self
            .previous_callback_ms
            .map_or(0, |previous| timestamp_ms.saturating_sub(previous));
        self.invoke_update(
            AppClock::with_delta(
                Duration::from_millis(timestamp_ms),
                Duration::from_millis(delta),
                self.tick,
            ),
            None,
        );
    }

    /// Advances simulated time and runs every update interval that completes.
    pub fn advance_ms(&mut self, ms: u32) {
        let interval = u64::from(super::interval_ms::<A>());
        let total = self.elapsed_ms.saturating_add(u64::from(ms));
        let updates = total / interval;
        self.elapsed_ms = total % interval;
        for _ in 0..updates {
            let interval = u64::from(super::interval_ms::<A>());
            self.clock_elapsed_ms = self.clock_elapsed_ms.saturating_add(interval);
            let clock = AppClock::with_delta(
                Duration::from_millis(self.clock_elapsed_ms),
                Duration::from_millis(interval),
                self.tick,
            );
            self.invoke_update(clock, None);
        }
    }

    /// Apply one recorded sample and invoke an update at its exact timestamp.
    /// This preserves replay times across apps whose configured update
    /// intervals differ; use [`advance_ms`](Self::advance_ms) for interval scheduling.
    pub fn step_at(&mut self, timestamp_ms: u64, inputs: AppInputs) {
        self.step_at_with_failure(timestamp_ms, inputs, None);
    }

    /// Apply one exact-time input frame with an optional simulated failure.
    pub fn step_at_with_failure(
        &mut self,
        timestamp_ms: u64,
        inputs: AppInputs,
        failure: Option<SimulatedFailure>,
    ) {
        self.set_inputs(inputs);
        self.clock_elapsed_ms = timestamp_ms;
        let delta = self
            .previous_callback_ms
            .map_or(0, |previous| timestamp_ms.saturating_sub(previous));
        let clock = AppClock::with_delta(
            Duration::from_millis(timestamp_ms),
            Duration::from_millis(delta),
            self.tick,
        );
        self.invoke_update(clock, failure.map(app_failure));
    }

    fn invoke_update(&mut self, clock: AppClock, failure: Option<AppFailure>) {
        self.tick = self.tick.saturating_add(1);
        let clock = AppClock::with_delta(clock.elapsed, clock.delta, self.tick);
        self.previous_callback_ms =
            Some(u64::try_from(clock.elapsed.as_millis()).unwrap_or(u64::MAX));
        self.outputs.clear();
        {
            let mut context = AppContext::new_with_failure(
                self.inputs,
                self.readings,
                self.app_settings,
                clock,
                failure,
                &mut self.outputs,
            );
            self.state.update_with_context(&mut context);
        }
        self.deliver_outputs();
        self.capture_snapshot(clock);
    }

    fn deliver_outputs(&mut self) {
        if !self.outputs.events().is_empty() || !self.outputs.telemetry().is_empty() {
            self.state.on_outputs(&self.outputs);
        }
    }

    fn capture_snapshot(&mut self, clock: AppClock) {
        if self.snapshots.len() < SIMULATOR_SNAPSHOT_CAPACITY {
            self.snapshots.push(SimulationSnapshot {
                clock,
                inputs: self.inputs,
                readings: self.readings,
                outputs: self.outputs,
            });
        } else {
            self.dropped_snapshots = self.dropped_snapshots.saturating_add(1);
        }
    }

    /// Bounded per-update snapshots captured so far.
    #[must_use]
    pub fn snapshots(&self) -> &[SimulationSnapshot] {
        &self.snapshots
    }

    /// Number of updates omitted after the snapshot capacity was reached.
    #[must_use]
    pub const fn dropped_snapshots(&self) -> u64 {
        self.dropped_snapshots
    }

    /// Outputs emitted during the most recent update callback.
    #[must_use]
    pub const fn outputs(&self) -> &AppOutputs {
        &self.outputs
    }

    /// Events emitted by the most recent update.
    #[must_use]
    pub fn events(&self) -> &[crate::AppEvent] {
        self.outputs.events()
    }
    /// Telemetry emitted by the most recent update.
    #[must_use]
    pub fn telemetry(&self) -> &[crate::AppTelemetry] {
        self.outputs.telemetry()
    }

    /// Faults requested by the most recently run scenario or replay.
    #[must_use]
    pub fn failures(&self) -> &[SimulationFailureRecord] {
        &self.failures
    }

    /// Invoke one update for each recorded frame at that frame's timestamp.
    /// Each app revision sees the same inputs and time values regardless of its
    /// firmware update interval; use [`advance_ms`](Self::advance_ms) to test
    /// firmware interval scheduling.
    pub fn run_replay(&mut self, replay: &CsvRideReplay) {
        self.reset_capture();
        self.failures.clear();
        for (index, frame) in replay.frames().iter().enumerate() {
            if let Some(readings) = replay.frame_readings(index) {
                self.step_at_rich(frame.timestamp_ms, frame.inputs, &readings, None);
            } else {
                self.step_at(frame.timestamp_ms, frame.inputs);
            }
        }
    }

    /// Run one deterministic built-in or user-built scenario.
    pub fn run_scenario(&mut self, scenario: &SimulationScenario) {
        self.reset_capture();
        self.failures.clear();
        for (index, frame) in scenario.frames().iter().enumerate() {
            if let Some(failure) = frame.failure
                && self.failures.len() < SIMULATOR_SNAPSHOT_CAPACITY
            {
                self.failures.push(SimulationFailureRecord {
                    timestamp_ms: frame.timestamp_ms,
                    failure,
                });
            }
            if let Some(readings) = scenario.frame_readings(index) {
                self.step_at_rich(frame.timestamp_ms, frame.inputs, &readings, frame.failure);
            } else {
                self.step_at_with_failure(frame.timestamp_ms, frame.inputs, frame.failure);
            }
        }
    }

    fn step_at_rich(
        &mut self,
        timestamp_ms: u64,
        inputs: AppInputs,
        rich: &AppReadings,
        failure: Option<SimulatedFailure>,
    ) {
        self.set_inputs(inputs);
        let mut merged = self.readings;
        merged.motor_current = rich.motor_current;
        merged.battery_current = rich.battery_current;
        merged.battery_power = battery_power(merged.battery_current, merged.battery_voltage);
        merged.duty_cycle = rich.duty_cycle;
        merged.mosfet_temperature = rich.mosfet_temperature;
        merged.motor_temperature = rich.motor_temperature;
        merged.battery_level = rich.battery_level;
        merged.imu_orientation = rich.imu_orientation;
        merged.imu_gyro = rich.imu_gyro;
        self.set_readings(merged);
        self.clock_elapsed_ms = timestamp_ms;
        let delta = self
            .previous_callback_ms
            .map_or(0, |previous| timestamp_ms.saturating_sub(previous));
        self.invoke_update(
            AppClock::with_delta(
                Duration::from_millis(timestamp_ms),
                Duration::from_millis(delta),
                self.tick,
            ),
            failure.map(app_failure),
        );
    }

    fn reset_capture(&mut self) {
        self.elapsed_ms = 0;
        self.clock_elapsed_ms = 0;
        self.previous_callback_ms = None;
        self.tick = 0;
        self.snapshots.clear();
        self.dropped_snapshots = 0;
        self.outputs.clear();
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

    /// Encode and dispatch a typed request, then decode its optional typed response.
    ///
    /// # Errors
    /// Returns an error if encoding the request or decoding a response fails.
    pub fn send_message<Req: crate::VescMessage, Resp: crate::VescMessage>(
        &mut self,
        request: &Req,
    ) -> Result<Option<Resp>, crate::MessageError> {
        let mut encoded = std::vec![0_u8; Req::LEN];
        request.encode(&mut encoded)?;
        self.message(&encoded).map(Resp::decode).transpose()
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

fn app_failure(failure: SimulatedFailure) -> AppFailure {
    match failure {
        SimulatedFailure::SensorUnavailable => AppFailure::SensorUnavailable,
        SimulatedFailure::ControllerCommunication => AppFailure::ControllerCommunication,
        SimulatedFailure::SettingsStorage => AppFailure::SettingsStorage,
    }
}

fn battery_power(
    current: Option<crate::InputCurrent>,
    voltage: Option<crate::InputVoltage>,
) -> Option<Power> {
    current.zip(voltage).and_then(|(current, voltage)| {
        let watts = current.as_amps() * voltage.as_volts();
        watts.is_finite().then(|| Power::from_watts(watts))
    })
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
    /// Start a new app with the supplied validated configuration.
    ///
    /// # Errors
    /// Returns the configuration validation error when the supplied settings are invalid.
    pub fn with_settings(config: A::Config) -> Result<Self, crate::ConfigError> {
        let mut simulator = Self::new();
        simulator.settings_mut().replace(config)?;
        Ok(simulator)
    }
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

    /// Snapshot active serialized settings for a later simulator restart.
    #[must_use]
    pub fn settings_record(&self) -> SimulatorSettingsRecord {
        SimulatorSettingsRecord {
            bytes: self.settings().as_bytes().to_vec(),
        }
    }

    /// Restore a saved record through the config schema's normal validation.
    ///
    /// # Errors
    /// Returns the config schema error when record bytes are invalid.
    pub fn restore_settings_record(
        &mut self,
        record: &SimulatorSettingsRecord,
    ) -> Result<(), crate::ConfigError> {
        self.settings_mut().apply_bytes(record.as_bytes())
    }

    /// Start a fresh app instance using a previously captured settings record.
    ///
    /// # Errors
    /// Returns the config schema error when record bytes are invalid.
    pub fn with_settings_record(
        record: &SimulatorSettingsRecord,
    ) -> Result<Self, crate::ConfigError> {
        let mut simulator = Self::new();
        simulator.restore_settings_record(record)?;
        Ok(simulator)
    }
}
