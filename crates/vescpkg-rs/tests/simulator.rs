//! Verify the host runner without enabling the firmware test harness.
#![cfg(not(target_arch = "arm"))]

use core::time::Duration;
use std::sync::atomic::{AtomicUsize, Ordering};
use vescpkg_rs::{
    AppClock, AppContext, AppEvent, AppFailure, AppInputs, AppOutputs, AppReadings, AppSettings,
    AppSimulator, AppTelemetry, InputCurrent, InputVoltage, ScenarioBuilder, SimulatedFailure,
    VescApp,
};

static STARTS: AtomicUsize = AtomicUsize::new(0);
static STOPS: AtomicUsize = AtomicUsize::new(0);

#[derive(Default)]
struct Counter {
    updates: usize,
    inputs: AppInputs,
}

impl VescApp for Counter {
    const UPDATE_INTERVAL_MS: u16 = 10;

    fn start() -> Self {
        Self::default()
    }

    fn update(&mut self, inputs: AppInputs) {
        self.updates += 1;
        self.inputs = inputs;
    }
}

struct Lifecycle;
impl VescApp for Lifecycle {
    fn start() -> Self {
        STARTS.fetch_add(1, Ordering::SeqCst);
        Self
    }

    fn stop(&mut self) {
        STOPS.fetch_add(1, Ordering::SeqCst);
    }
}

#[test]
fn advances_only_complete_intervals_and_keeps_remainder() {
    let mut sim = AppSimulator::<Counter>::new();
    assert_eq!(sim.state().updates, 0);
    sim.advance_ms(9);
    assert_eq!(sim.state().updates, 0);
    sim.advance_ms(1);
    assert_eq!(sim.state().updates, 1);
    sim.advance_ms(25);
    assert_eq!(sim.state().updates, 3);
    sim.advance_ms(5);
    assert_eq!(sim.state().updates, 4);
}

#[test]
fn each_update_observes_the_latest_inputs() {
    let mut sim = AppSimulator::<Counter>::new();
    let expected = AppInputs {
        erpm: Some(321.0),
        input_voltage: Some(48.5),
        pitch_radians: Some(0.25),
    };
    sim.set_inputs(expected);
    sim.advance_ms(10);
    assert_eq!(sim.state().inputs, expected);
}

struct Echo;
impl VescApp for Echo {
    fn start() -> Self {
        Self
    }
    fn on_message(&mut self, message: &[u8], reply: &mut vescpkg_rs::AppDataReply<'_>) {
        if message.first() == Some(&1) {
            let _ = reply.write(&message[1..]);
        }
    }
}

#[test]
fn empty_replies_are_distinct_from_silence_and_overflow() {
    let mut sim = AppSimulator::<Echo>::new();
    assert_eq!(sim.message(&[1, 2, 3]), Some(&[2, 3][..]));
    assert_eq!(sim.message(&[0, 9]), None);
    assert_eq!(sim.message(&[1]), Some(&[][..]));
    assert_eq!(sim.message(&[1; 512]), Some(&[1; 511][..]));
    assert_eq!(sim.message(&[1; 513]), None);
}

#[test]
fn explicit_stop_and_drop_each_stop_exactly_once() {
    STARTS.store(0, Ordering::SeqCst);
    STOPS.store(0, Ordering::SeqCst);
    AppSimulator::<Lifecycle>::new().stop();
    assert_eq!(STARTS.load(Ordering::SeqCst), 1);
    assert_eq!(STOPS.load(Ordering::SeqCst), 1);
    drop(AppSimulator::<Lifecycle>::new());
    assert_eq!(STOPS.load(Ordering::SeqCst), 2);
}

#[test]
fn interval_sweep_is_deterministic_at_boundaries() {
    for total_ms in 0..=2_000u32 {
        let mut sim = AppSimulator::<Counter>::new();
        sim.advance_ms(total_ms);
        assert_eq!(sim.state().updates, (total_ms / 10) as usize);
    }
}

#[test]
fn invalid_simulated_readings_are_unavailable_like_live_readings() {
    let mut sim = AppSimulator::<Counter>::new();
    sim.set_inputs(AppInputs {
        erpm: Some(f32::NAN),
        input_voltage: Some(f32::INFINITY),
        pitch_radians: Some(f32::NEG_INFINITY),
    });
    sim.advance_ms(10);
    assert_eq!(sim.state().inputs, AppInputs::default());
}

#[test]
fn a_step_uses_one_new_sample_and_preserves_partial_time() {
    let mut sim = AppSimulator::<Counter>::new();
    sim.advance_ms(9);
    sim.step(AppInputs {
        erpm: Some(-50.0),
        ..Default::default()
    });
    assert_eq!(sim.state().updates, 1);
    assert_eq!(sim.state().inputs.erpm, Some(-50.0));
    sim.advance_ms(1);
    assert_eq!(sim.state().updates, 2);
}

#[derive(Default)]
struct ContextRecorder {
    observed: Vec<(u64, u64, Option<f32>)>,
    failures: Vec<Option<AppFailure>>,
    output_callbacks: usize,
}

impl VescApp for ContextRecorder {
    const UPDATE_INTERVAL_MS: u16 = 100;
    fn start() -> Self {
        Self::default()
    }
    fn update_with_context(&mut self, context: &mut AppContext<'_>) {
        let erpm = context.inputs().erpm.unwrap_or_default();
        self.observed.push((
            u64::try_from(context.clock().elapsed.as_millis()).unwrap_or(u64::MAX),
            context.clock().tick,
            context
                .readings()
                .electrical_speed
                .map(vescpkg_rs::ElectricalSpeed::as_revolutions_per_minute),
        ));
        self.failures.push(context.failure());
        context.outputs().record_telemetry(AppTelemetry {
            key: 9,
            value: erpm,
        });
        context.outputs().emit_event(AppEvent {
            code: 2,
            value: 1.0,
        });
    }
    fn on_outputs(&mut self, outputs: &AppOutputs) {
        if !outputs.events().is_empty() || !outputs.telemetry().is_empty() {
            self.output_callbacks += 1;
        }
    }
}

#[test]
fn replay_updates_at_recorded_timestamps_and_captures_outputs() {
    let replay = vescpkg_rs::CsvRideReplay::parse(
        "timestamp_ms,erpm,input_voltage,pitch_radians\n0,300,48,0\n17,700,46,0.1\n",
    )
    .unwrap();
    let mut simulator = AppSimulator::<ContextRecorder>::new();
    simulator.run_replay(&replay);
    assert_eq!(
        simulator.state().observed,
        [(0, 1, Some(300.0)), (17, 2, Some(700.0))]
    );
    assert_eq!(simulator.state().output_callbacks, 2);
    assert_eq!(simulator.snapshots().len(), 2);
    assert_eq!(
        simulator.snapshots()[1].outputs.events()[0],
        AppEvent {
            code: 2,
            value: 1.0
        }
    );
    assert_eq!(
        simulator.snapshots()[1].outputs.telemetry()[0],
        AppTelemetry {
            key: 9,
            value: 700.0
        }
    );
}

#[test]
fn scenario_errors_are_recorded_without_affecting_other_frames() {
    let mut builder = ScenarioBuilder::new("faults", 2, 25).unwrap();
    builder
        .push(
            AppInputs {
                erpm: Some(1.0),
                ..Default::default()
            },
            Some(SimulatedFailure::ControllerCommunication),
        )
        .unwrap();
    builder
        .push(
            AppInputs {
                erpm: Some(2.0),
                ..Default::default()
            },
            None,
        )
        .unwrap();
    let mut simulator = AppSimulator::<ContextRecorder>::new();
    simulator.run_scenario(&builder.build().unwrap());
    assert_eq!(simulator.failures().len(), 1);
    assert_eq!(
        simulator.failures()[0].failure,
        SimulatedFailure::ControllerCommunication
    );
    assert_eq!(
        simulator.state().observed,
        [(0, 1, Some(1.0)), (25, 2, Some(2.0))]
    );
    assert_eq!(
        simulator.state().failures,
        [Some(AppFailure::ControllerCommunication), None]
    );
}

#[test]
fn simulator_derives_battery_power_from_injected_current_and_voltage() {
    let mut simulator = AppSimulator::<ContextRecorder>::new();
    simulator.set_readings(AppReadings {
        battery_current: Some(InputCurrent::from_amps(10.0)),
        battery_voltage: Some(InputVoltage::from_volts(48.0)),
        ..Default::default()
    });
    simulator.advance_ms(100);
    assert_eq!(
        simulator.snapshots()[0]
            .readings
            .battery_power
            .map(vescpkg_rs::Power::as_watts),
        Some(480.0)
    );
}

struct FastCounter(usize);
impl VescApp for FastCounter {
    const UPDATE_INTERVAL_MS: u16 = 1;
    fn start() -> Self {
        Self(0)
    }
    fn update(&mut self, _inputs: AppInputs) {
        self.0 += 1;
    }
}

#[test]
fn advance_ms_runs_every_scheduled_interval_with_bounded_capture() {
    let mut simulator = AppSimulator::<FastCounter>::new();
    simulator.advance_ms(100_001);
    assert_eq!(simulator.state().0, 100_001);
    assert_eq!(simulator.snapshots().len(), 100_000);
    assert_eq!(simulator.dropped_snapshots(), 1);
}

#[test]
fn exact_timestamp_step_sets_typed_inputs_and_clock() {
    let mut simulator = AppSimulator::<ContextRecorder>::new();
    simulator.set_app_settings(AppSettings::default());
    simulator.step_at(
        1234,
        AppInputs {
            erpm: Some(50.0),
            input_voltage: Some(43.0),
            ..Default::default()
        },
    );
    assert_eq!(simulator.state().observed, [(1234, 1, Some(50.0))]);
    assert_eq!(
        simulator.snapshots()[0].clock,
        AppClock::new(Duration::from_millis(1234), 1)
    );
    assert_eq!(
        simulator.snapshots()[0]
            .readings
            .battery_voltage
            .map(vescpkg_rs::InputVoltage::as_volts),
        Some(43.0)
    );
}
