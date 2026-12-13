//! Verify the host runner without enabling the firmware test harness.
#![cfg(not(target_arch = "arm"))]

use std::sync::atomic::{AtomicUsize, Ordering};
use vescpkg_rs::{AppInputs, AppSimulator, VescApp};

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
