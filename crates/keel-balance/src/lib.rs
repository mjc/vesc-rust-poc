//! Low-speed Keel Balance qualification package. Never arm on load.
#![no_std]
#![forbid(unsafe_code)]

use keel_core::balance::{Controller, Observation};
use keel_core::lifecycle::{Bench, Decision, Frame, Pads, Protection, Stop};
use vescpkg_rs::prelude::*;
use vescpkg_rs::{Current, Firmware, MotorCurrent};
mod inputs;
mod panel;
#[cfg(test)]
mod tests;

#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum Mode {
    Handtest = 1,
    Balance = 2,
}

impl Mode {
    fn cap(self) -> f32 {
        match self {
            Self::Handtest => 2.,
            Self::Balance => 6.,
        }
    }
}

#[derive(Clone, Copy)]
struct Reading {
    frame: Frame,
    adc: [f32; 2],
    volts: f32,
    erpm: f32,
}

/// The IMU callback and panel only share snapshots and output ownership.
/// The worker owns the predictive solver and its delay line.
#[derive(Default)]
pub struct Session {
    reading: Option<Reading>,
    count: u32,
    generation: u32,
    mode: Option<Mode>,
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
    fn stop(&mut self, stage: u8, motor: &impl Output) {
        if self.driving {
            motor.release();
        }
        self.driving = false;
        self.issued = 0.;
        self.stage = stage;
        self.mode = None;
        self.generation = self.generation.wrapping_add(1);
        self.challenge = None;
    }

    fn watchdog(&mut self, time: u32, motor: &impl Output) {
        if self.mode.is_none() {
            return;
        }
        if self
            .reading
            .is_none_or(|r| time.wrapping_sub(r.frame.acquired_us) > 3000)
            || (self.driving && time.wrapping_sub(self.last_command) > 3000)
        {
            self.stop(5, motor);
        } else if time.wrapping_sub(self.selected) > 30_000_000 {
            self.stop(12, motor);
        }
    }

    fn publish(&mut self, reading: Reading, time: u32, motor: &impl Output) {
        self.watchdog(time, motor);
        self.count = self.count.wrapping_add(1);
        self.reading = Some(reading);
        if self.mode.is_some()
            && let Some(reason) = reading.reject(self.driving)
        {
            self.stop(reason, motor);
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
        if job.generation != self.generation {
            return;
        }
        let Some(mode) = self.mode else {
            if let Decision::Request(a) = result {
                self.predicted = a;
            } else {
                self.predicted = 0.;
            }
            self.processed = self.processed.wrapping_add(1);
            return;
        };
        self.watchdog(time, motor);
        if self.mode.is_none() {
            return;
        }
        if job.count != self.count || time.wrapping_sub(job.frame.acquired_us) > 1500 {
            self.stop(5, motor);
            return;
        }
        match result {
            Decision::Waiting => self.stage = 1,
            Decision::Ready => self.stage = 2,
            Decision::Settling => self.stage = 3,
            Decision::Stopped(reason) => self.stop(stop_code(reason), motor),
            Decision::Request(amps) => {
                if job.frame.pads != Pads::Both || !(-mode.cap()..=mode.cap()).contains(&amps) {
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
    mode: Option<Mode>,
    generation: u32,
    count: u32,
    issued: f32,
}

#[derive(Default)]
struct Worker {
    generation: u32,
    last: u32,
    bench: Bench,
    passive: Controller,
}

impl Worker {
    fn take(&mut self, state: &mut Session, time: u32, motor: &impl Output) -> Option<Job> {
        state.watchdog(time, motor);
        let reading = state.reading?;
        if self.last == state.count {
            return None;
        }
        if self.last.wrapping_add(1) != state.count && state.mode.is_some() {
            state.stop(5, motor);
        }
        self.last = state.count;
        Some(Job {
            frame: reading.frame,
            mode: state.mode,
            generation: state.generation,
            count: state.count,
            issued: state.issued,
        })
    }

    fn solve(&mut self, job: &Job, time: u32) -> Decision {
        if self.generation != job.generation {
            self.bench = Bench::default();
            self.passive = Controller::default();
            self.generation = job.generation;
        }
        let mut frame = job.frame;
        let Some(mode) = job.mode else {
            // Exercise the same solver on the device without feeding its proposal back.
            if let Protection::Available(bounds) = frame.protection {
                return self
                    .passive
                    .update(frame.sample, 0., bounds)
                    .map_or(Decision::Waiting, Decision::Request);
            }
            self.passive = Controller::default();
            return Decision::Waiting;
        };
        if let Protection::Available(ref mut bounds) = frame.protection {
            bounds.low = bounds.low.max(-mode.cap());
            bounds.high = bounds.high.min(mode.cap());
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
        let mut runtime = start.install_runtime_state(Session::default())?;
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
