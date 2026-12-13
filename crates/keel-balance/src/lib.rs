//! Low-speed Keel Balance qualification package. Never arm on load.
#![no_std]
#![forbid(unsafe_code)]

use keel_core::balance::Observation;
use keel_core::lifecycle::{Decision, Frame, Handtest, HandtestFeedback, Pads, Protection, Stop};
use vescpkg_rs::prelude::*;
use vescpkg_rs::{Current, Firmware, MotorCurrent};
mod inputs;
mod panel;
#[cfg(test)]
mod tests;
mod timing;
mod trace;

// Refloat e96ddab, src/main.c pid_control, MODE_HANDTEST.
const HANDTEST_AMPS: f32 = Handtest::CURRENT_LIMIT;

#[derive(Clone, Copy)]
struct Reading {
    frame: Frame,
    adc: [f32; 2],
    volts: f32,
    erpm: f32,
}

/// The IMU callback and panel only share snapshots and output ownership.
/// The worker owns the footpad engagement sequence.
#[derive(Default)]
pub struct Session {
    trace: trace::Trace,
    timing: timing::Timing,
    reading: Option<Reading>,
    count: u32,
    generation: u32,
    armed: bool,
    selected: u32,
    stage: u8,
    issued: f32,
    driving: bool,
    last_command: u32,
    max_work_us: u32,
    predicted: f32,
    processed: u32,
    challenge: Option<u32>,
}

trait Output {
    fn apply(&self, amps: f32) -> bool;
    fn release(&self);
}

impl Output for vescpkg_rs::FirmwareMotorOutput {
    fn apply(&self, amps: f32) -> bool {
        if self
            .set_current(MotorCurrent::new(Current::from_amps(amps)))
            .is_err()
        {
            return false;
        }
        self.reset_timeout();
        true
    }
    fn release(&self) {
        self.release_motor();
    }
}

fn now(fw: Firmware) -> u32 {
    fw.clock().now().as_ticks().wrapping_mul(100)
}

impl Session {
    fn new() -> Result<Self, PackageStartError> {
        Ok(Self {
            trace: trace::Trace::new()?,
            ..Self::default()
        })
    }

    fn stop(&mut self, stage: u8, motor: &impl Output) {
        if self.driving {
            motor.release();
        }
        if self.armed {
            self.trace.freeze(Some(stage));
        }
        self.driving = false;
        self.issued = 0.;
        self.stage = stage;
        self.armed = false;
        self.generation = self.generation.wrapping_add(1);
        self.challenge = None;
    }

    fn watchdog(&mut self, time: u32, motor: &impl Output) {
        if !self.armed {
            return;
        }
        if self
            .reading
            .is_none_or(|r| time.wrapping_sub(r.frame.acquired_us) > 3000)
        {
            self.timing.stop = timing::Cause::Acquisition;
            self.stop(5, motor);
        } else if self.driving && time.wrapping_sub(self.last_command) > 3000 {
            self.timing.stop = timing::Cause::Command;
            self.stop(5, motor);
        } else if time.wrapping_sub(self.selected) > 30_000_000 {
            self.stop(12, motor);
        }
    }

    fn publish(&mut self, reading: Reading, time: u32, motor: &impl Output) {
        // Capture the command in force at acquisition. Release takes priority
        // over writing the terminal sample, including a one-zone contact loss.
        let recording = !self.trace.frozen();
        let previous = self.driving.then_some((self.last_command, self.issued));
        self.watchdog(time, motor);
        if let Some(last) = self.reading {
            self.timing.acquire(last.frame.acquired_us, &reading.frame);
        }
        self.count = self.count.wrapping_add(1);
        self.reading = Some(reading);
        if self.armed
            && let Some(reason) = reading.reject(self.driving)
        {
            self.stop(reason, motor);
        }
        if recording {
            self.trace.record(reading, previous);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn finish(
        &mut self,
        job: &Job,
        result: Decision,
        time: u32,
        elapsed: u32,
        motor: &impl Output,
    ) {
        self.max_work_us = self.max_work_us.max(elapsed);
        let age = time.wrapping_sub(job.frame.acquired_us);
        self.timing.finish(age, job.count != self.count);
        if job.generation != self.generation {
            return;
        }
        if !self.armed {
            if let Decision::Request(a) = result {
                self.predicted = a;
            } else {
                self.predicted = 0.;
            }
            self.processed = self.processed.wrapping_add(1);
            return;
        }
        self.watchdog(time, motor);
        if !self.armed {
            return;
        }
        if job.count != self.count || age > 1500 {
            self.timing.stop = if job.count == self.count {
                timing::Cause::Late
            } else {
                timing::Cause::Superseded
            };
            self.stop(5, motor);
            return;
        }
        match result {
            Decision::Waiting => self.stage = 1,
            Decision::Ready => self.stage = 2,
            Decision::Settling => self.stage = 3,
            Decision::Stopped(reason) => {
                if reason == Stop::Timing {
                    self.timing.stop = timing::Cause::Lifecycle;
                }
                self.stop(stop_code(reason), motor);
            }
            Decision::Request(amps) => {
                if job.frame.pads != Pads::Both || !(-HANDTEST_AMPS..=HANDTEST_AMPS).contains(&amps)
                {
                    self.stop(7, motor);
                    return;
                }
                if !motor.apply(amps) {
                    motor.release();
                    self.driving = false;
                    self.stop(11, motor);
                    return;
                }
                self.driving = true;
                self.stage = 4;
                self.last_command = time;
                self.issued = amps;
            }
        }
    }
}

fn stop_code(reason: Stop) -> u8 {
    match reason {
        Stop::Timing => 5,
        Stop::Sensor => 6,
        Stop::Limits => 7,
        Stop::Contact => 8,
        Stop::Attitude => 9,
        Stop::Speed => 10,
    }
}

struct Job {
    frame: Frame,
    armed: bool,
    generation: u32,
    count: u32,
    issued: f32,
}

#[derive(Default)]
struct Worker {
    generation: u32,
    last: u32,
    bench: Handtest,
    preview: HandtestFeedback,
}

impl Worker {
    fn take(&mut self, state: &mut Session, time: u32, motor: &impl Output) -> Option<Job> {
        state.watchdog(time, motor);
        let reading = state.reading?;
        if self.last == state.count {
            return None;
        }
        let skipped = state.count.wrapping_sub(self.last).wrapping_sub(1);
        state.timing.take(time, reading.frame.acquired_us, skipped);
        if skipped != 0 && state.armed {
            state.timing.stop = timing::Cause::Skipped;
            state.stop(5, motor);
        }
        self.last = state.count;
        Some(Job {
            frame: reading.frame,
            armed: state.armed,
            generation: state.generation,
            count: state.count,
            issued: state.issued,
        })
    }

    fn solve(&mut self, job: &Job, time: u32) -> Decision {
        if self.generation != job.generation {
            self.bench = Handtest::default();
            self.preview = HandtestFeedback::default();
            self.generation = job.generation;
        }
        let mut frame = job.frame;
        if let Protection::Available(ref mut bounds) = frame.protection {
            bounds.low = bounds.low.max(-HANDTEST_AMPS);
            bounds.high = bounds.high.min(HANDTEST_AMPS);
        }
        if !job.armed {
            return match frame.protection {
                Protection::Available(bounds) => self
                    .preview
                    .update(frame.sample, bounds)
                    .map_or(Decision::Waiting, Decision::Request),
                Protection::Blocked => {
                    self.preview = HandtestFeedback::default();
                    Decision::Waiting
                }
            };
        }
        self.bench.tick(frame, time, job.issued)
    }
}

impl vescpkg_rs::FirmwareThread for Worker {
    type State = Session;
    fn run(mut self, ctx: &mut vescpkg_rs::ThreadContext<Session>) {
        let fw = ctx.firmware();
        let motor = fw.motor();
        let mut owns = false;
        while !fw.threads().should_terminate() {
            let Some(next) = ctx.with_state_mut(|s| self.take(s, now(fw), &motor)) else {
                break;
            };
            if let Some(job) = next {
                let start = fw.clock().timer_now();
                let result = self.solve(&job, now(fw));
                let elapsed = vesc_protocol::buffer::saturating_trunc_f32_to_u32(
                    fw.clock().timer_elapsed_since(start).as_seconds() * 1e6,
                );
                let Some(driving) = ctx.with_state_mut(|s| {
                    s.finish(&job, result, now(fw), elapsed, &motor);
                    s.driving
                }) else {
                    break;
                };
                owns = driving;
            }
            fw.threads()
                .sleep_for(core::time::Duration::from_micros(300));
        }
        if owns {
            motor.release();
        }
    }
}

/// Independent package identity keeps the passive Keel build output-free.
pub struct KeelBalance;
struct Panel;
struct Sample;
impl VescPackage for KeelBalance {
    type State = Session;
    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Session>, PackageStartError> {
        let mut runtime = start.install_runtime_state(Session::new()?)?;
        runtime.spawn_threads([vescpkg_rs::ThreadSpec::stateful::<Worker, 3072>(
            vescpkg_rs::thread_name!("Keel"),
        )])?;
        runtime.register_app_data::<Panel>()?;
        runtime.register_imu_read_callback::<Sample>()?;
        Ok(runtime)
    }
}

vescpkg_rs::vesc_package!(
    KeelBalance,
    state = Session,
    app_data = Panel,
    imu_read = Sample,
    library
);
