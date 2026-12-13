//! Low-speed Keel Balance qualification package. Never arm on load.
#![no_std]
#![forbid(unsafe_code)]
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing,
        clippy::unreachable,
        clippy::todo,
        clippy::unimplemented,
    )
)]

extern crate alloc;

use keel_core::balance::Observation;
use keel_core::lifecycle::{Decision, Frame, Handtest, Pads, Protection, Rolling, Stop};
use keel_core::ride::{BoardParams, EquilibriumMode};
use vescpkg_rs::prelude::*;
use vescpkg_rs::{Current, Firmware, MotorCurrent};
mod bms_guard;
mod config_store;
mod feedback;
mod inputs;
mod leds;
mod panel;
mod rt_plot;
mod terminal_cmd;
#[cfg(test)]
mod tests;
mod timing;
mod trace;
mod wire;

#[inline]
pub(crate) fn clamp_f32(x: f32, lo: f32, hi: f32) -> f32 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

#[inline]
pub(crate) fn copy_bytes(dst: &mut [u8], offset: usize, src: &[u8]) {
    for (out, &byte) in dst.iter_mut().skip(offset).zip(src) {
        *out = byte;
    }
}

// Refloat e96ddab, src/main.c pid_control, MODE_HANDTEST.
const HANDTEST_AMPS: f32 = Handtest::CURRENT_LIMIT;

#[derive(Clone, Copy)]
struct Reading {
    frame: Frame,
    adc: [f32; 2],
    volts: f32,
    erpm: f32,
    margin: f32,
    duty: f32,
    motor_c: f32,
    fet_c: f32,
    unloaded: bool,
    config_generation: u32,
}

/// The IMU callback and panel only share snapshots and output ownership.
/// The worker owns the footpad engagement sequence.
#[derive(Default)]
#[allow(clippy::struct_excessive_bools, reason = "runtime session state flags")]
pub struct Session {
    attitude: vescpkg_rs::CentripetalAttitude,
    trace: trace::Trace,
    timing: timing::Timing,
    reading: Option<Reading>,
    count: u32,
    generation: u32,
    config_revision: u32,
    saved_config_revision: Option<u32>,
    mode: ArmMode,
    armed: bool,
    config: Config,
    pub(crate) vesc_tool_config: config_store::VescToolConfigBytes,
    selected: u32,
    selected_timer: Option<vescpkg_rs::WrappingTimer>,
    stage: u8,
    issued: f32,
    driving: bool,
    last_command: u32,
    max_work_us: u32,
    predicted: f32,
    processed: u32,
    challenge: Option<u32>,
    challenge_timer: Option<vescpkg_rs::WrappingTimer>,
    diagnostics: Diagnostics,
    transient_timing_faults: u8,
    late_timing_faults: u8,
    firmware_fault: Option<vescpkg_rs::FirmwareFault>,
    firmware_fault_code: u8,
    resistance_ohm: f32,
    eeprom_persist: vescpkg_rs::DeferredPersistence<(Config, f32)>,
    observed_hz: u32,
    active_fault_code: u8,
    fault_events: u32,
    pub(crate) plot_enabled: bool,
    bms_sample: Option<vescpkg_rs::BmsSample>,
    imu_signal: Option<vescpkg_rs::FallibleArc<vescpkg_rs::FirmwareSemaphore>>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
enum ArmMode {
    #[default]
    Disarmed = 0,
    Handtest = 1,
    Ride = 2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
enum ConfigPersistenceStatus {
    Saved = 0,
    Pending = 1,
    Writing = 2,
    WritingWithPending = 3,
    Failed = 4,
    Unsaved = 5,
}

#[derive(Clone, Copy, PartialEq)]
struct Config {
    board: BoardParams,
    drive_a: f32,
    brake_a: f32,
    discharge_a: f32,
    charge_a: f32,
    min_v: f32,
    max_v: f32,
}
impl Default for Config {
    fn default() -> Self {
        Self::DEFAULT
    }
}
impl Config {
    pub(crate) const DEFAULT: Self = Self {
        board: BoardParams::pint(),
        drive_a: 55.,
        brake_a: 35.,
        discharge_a: 22.,
        charge_a: 6.,
        min_v: 45.,
        max_v: 66.,
    };
}
#[derive(Clone, Copy, Default)]
struct Diagnostics {
    speed: f32,
    equilibrium: f32,
    attitude: f32,
    pushback: f32,
    margin: f32,
    duty: f32,
    motor_c: f32,
    fet_c: f32,
    grade: f32,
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
    pub(crate) fn record_bms_sample(&mut self, sample: vescpkg_rs::BmsSample) {
        self.bms_sample = Some(sample);
    }

    fn config_persistence_status(&self) -> ConfigPersistenceStatus {
        match self.eeprom_persist.status() {
            vescpkg_rs::DeferredPersistenceStatus::Clean => {
                if self.saved_config_revision == Some(self.config_revision) {
                    ConfigPersistenceStatus::Saved
                } else {
                    ConfigPersistenceStatus::Unsaved
                }
            }
            vescpkg_rs::DeferredPersistenceStatus::Pending => ConfigPersistenceStatus::Pending,
            vescpkg_rs::DeferredPersistenceStatus::Writing => ConfigPersistenceStatus::Writing,
            vescpkg_rs::DeferredPersistenceStatus::WritingWithPending => {
                ConfigPersistenceStatus::WritingWithPending
            }
            vescpkg_rs::DeferredPersistenceStatus::Failed => ConfigPersistenceStatus::Failed,
        }
    }
    fn boot_in_place() -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(Session {
            attitude: vescpkg_rs::CentripetalAttitude::default(),
            trace: trace::Trace::default(),
            timing: timing::Timing::default(),
            reading: None,
            count: 0,
            generation: 0,
            config_revision: 0,
            saved_config_revision: None,
            mode: crate::ArmMode::Ride,
            armed: true,
            config: Config::default(),
            vesc_tool_config: config_store::VescToolConfigBytes(
                config_store::encode_vesc_tool_config(Config::default(), 0.05),
            ),
            selected: 0,
            selected_timer: None,
            stage: 1,
            issued: 0.0,
            driving: false,
            last_command: 0,
            max_work_us: 0,
            predicted: 0.0,
            processed: 0,
            challenge: None,
            challenge_timer: None,
            diagnostics: Diagnostics::default(),
            transient_timing_faults: 0,
            late_timing_faults: 0,
            firmware_fault: None,
            firmware_fault_code: 0,
            resistance_ohm: 0.05,
            eeprom_persist: vescpkg_rs::DeferredPersistence::default(),
            observed_hz: 0,
            active_fault_code: 0,
            fault_events: 0,
            plot_enabled: false,
            bms_sample: None,
            imu_signal: None,
        })
    }

    #[allow(dead_code)]
    fn new() -> Result<Self, PackageStartError> {
        Self::new_with(Config::default(), 0.05, None)
    }

    fn new_with(
        config: Config,
        resistance_ohm: f32,
        recorder: Option<vescpkg_rs::FirmwareDataRecorderBuffer>,
    ) -> Result<Self, PackageStartError> {
        let vesc_tool_config = config_store::VescToolConfigBytes(
            config_store::encode_vesc_tool_config(config, resistance_ohm),
        );
        Ok(Self {
            attitude: vescpkg_rs::CentripetalAttitude::default(),
            trace: trace::Trace::new_with_recorder(recorder)?,
            config,
            vesc_tool_config,
            resistance_ohm,
            armed: true,
            mode: ArmMode::Ride,
            stage: 1,
            ..Self::default()
        })
    }

    fn sync_config_image(&mut self) {
        self.vesc_tool_config = config_store::VescToolConfigBytes(
            config_store::encode_vesc_tool_config(self.config, self.resistance_ohm),
        );
    }

    fn lifecycle_stop(&mut self, stage: u8, motor: &impl Output) {
        if self.armed && self.mode == ArmMode::Ride {
            self.disengage_ride(stage, motor);
        } else {
            self.stop(stage, motor);
        }
    }

    fn disengage_ride(&mut self, stage: u8, motor: &impl Output) {
        if self.driving {
            motor.release();
            self.trace.freeze(Some(stage));
        }
        self.generation = self.generation.wrapping_add(1);
        self.driving = false;
        self.issued = 0.;
        self.stage = stage;
        self.transient_timing_faults = 0;
        self.late_timing_faults = 0;
        self.diagnostics.equilibrium = 0.;
        self.diagnostics.attitude = 0.;
        self.diagnostics.pushback = 0.;
        self.diagnostics.grade = 0.;
        self.diagnostics.margin = 0.;
        self.armed = true;
        self.mode = ArmMode::Ride;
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
        self.mode = ArmMode::Disarmed;
        self.generation = self.generation.wrapping_add(1);
        self.challenge = None;
        self.challenge_timer = None;
        self.transient_timing_faults = 0;
        self.late_timing_faults = 0;
        self.diagnostics.equilibrium = 0.;
        self.diagnostics.attitude = 0.;
        self.diagnostics.pushback = 0.;
        self.diagnostics.grade = 0.;
        self.diagnostics.margin = 0.;
    }

    fn watchdog(&mut self, time: u32, motor: &impl Output) {
        self.watchdog_at(time, None, motor);
    }

    fn watchdog_at(
        &mut self,
        time: u32,
        now_ticks: Option<vescpkg_rs::TimestampTicks>,
        motor: &impl Output,
    ) {
        if !self.armed {
            return;
        }
        let acquisition_limit = if self.mode == ArmMode::Ride && self.driving {
            10_000
        } else {
            3000
        };
        if self
            .reading
            .is_some_and(|r| time.wrapping_sub(r.frame.acquired_us) > acquisition_limit)
            || (self.reading.is_none() && self.mode != ArmMode::Ride)
        {
            self.timing.stop = timing::Cause::Acquisition;
            self.lifecycle_stop(5, motor);
        } else if self.driving && time.wrapping_sub(self.last_command) > acquisition_limit {
            self.timing.stop = timing::Cause::Command;
            self.lifecycle_stop(5, motor);
        } else if self.mode == ArmMode::Handtest
            && match (self.selected_timer, now_ticks) {
                (Some(timer), Some(ticks)) => timer.older_than_secs(ticks, 30),
                _ => time.wrapping_sub(self.selected) > 30_000_000,
            }
        {
            self.stop(12, motor);
        }
    }

    #[cfg(test)]
    fn publish(&mut self, reading: Reading, time: u32, motor: &impl Output) {
        self.publish_at(reading, time, None, motor);
    }

    fn publish_at(
        &mut self,
        reading: Reading,
        time: u32,
        now_ticks: Option<vescpkg_rs::TimestampTicks>,
        motor: &impl Output,
    ) {
        if reading.config_generation != self.generation {
            return;
        }
        // Capture the command in force at acquisition. Release takes priority
        // over writing the terminal sample, including a one-zone contact loss.
        let recording = !self.trace.frozen();
        let previous = self.driving.then_some((self.last_command, self.issued));
        self.watchdog_at(time, now_ticks, motor);
        if let Some(last) = self.reading {
            self.timing.acquire(last.frame.acquired_us, &reading.frame);
        }
        self.count = self.count.wrapping_add(1);
        self.reading = Some(reading);
        if self.armed
            && let Some(reason) = reading.reject(self.driving, self.mode == ArmMode::Ride)
        {
            self.lifecycle_stop(reason, motor);
        }
        if recording {
            self.trace.record(reading, previous);
        }
        if let Some(sem) = &self.imu_signal {
            sem.signal();
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn finish(
        &mut self,
        job: &Job,
        result: Decision,
        time: u32,
        elapsed: u32,
        diagnostics: Diagnostics,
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
        if !self.armed || job.generation != self.generation {
            return;
        }
        if job.count != self.count || age > 1500 {
            if self.mode == ArmMode::Ride && self.driving && age <= 8000 {
                self.late_timing_faults = self.late_timing_faults.saturating_add(1);
                if self.late_timing_faults <= 2 {
                    return;
                }
            }
            self.timing.stop = if job.count == self.count {
                timing::Cause::Late
            } else {
                timing::Cause::Superseded
            };
            self.lifecycle_stop(5, motor);
            return;
        }
        self.late_timing_faults = 0;
        self.diagnostics = diagnostics;
        match result {
            Decision::Waiting => self.stage = 1,
            Decision::Ready => self.stage = 2,
            Decision::Settling => self.stage = 3,
            Decision::Stopped(reason) => {
                if reason == Stop::Timing {
                    self.timing.stop = timing::Cause::Lifecycle;
                }
                self.lifecycle_stop(stop_code(reason), motor);
            }
            Decision::Request(amps) => {
                if self.mode == ArmMode::Ride && !self.driving && self.trace.frozen() {
                    self.trace.reset();
                }
                let allowed = match job.mode {
                    ArmMode::Handtest => {
                        job.frame.pads == Pads::Both
                            && (-HANDTEST_AMPS..=HANDTEST_AMPS).contains(&amps)
                    }
                    ArmMode::Ride => {
                        matches!(job.frame.protection, Protection::Available(b) if (b.low..=b.high).contains(&amps))
                            || (job.unloaded && amps == 0.)
                    }
                    ArmMode::Disarmed => false,
                };
                if !allowed {
                    self.lifecycle_stop(7, motor);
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
    mode: ArmMode,
    config: Config,
    margin: f32,
    unloaded: bool,
    speed: f32,
    duty: f32,
    motor_c: f32,
    fet_c: f32,
}

struct Worker {
    generation: u32,
    last: u32,
    bench: Handtest,
    rolling: Option<Rolling>,
    haptic: feedback::HapticFeedback,
    monitors: Option<feedback::RuntimeMonitors>,
    shutdown_guard: Option<vescpkg_rs::ShutdownInhibit>,
    loop_timing: vescpkg_rs::FixedRateLoopTiming,
    bms: bms_guard::BmsGuard,
    plot: rt_plot::RtPlot,
    leds: leds::StatusLeds,
    battery_fraction: f32,
    terminal: Option<vescpkg_rs::StatefulTerminalRegistration<terminal_cmd::KeelTerminal>>,
    owns: bool,
    firmware: Option<Firmware>,
    imu_signal: Option<vescpkg_rs::FallibleArc<vescpkg_rs::FirmwareSemaphore>>,
}

impl Default for Worker {
    fn default() -> Self {
        Self {
            generation: 0,
            last: 0,
            bench: Handtest::default(),
            rolling: None,
            haptic: feedback::HapticFeedback::new(),
            monitors: None,
            shutdown_guard: None,
            loop_timing: feedback::worker_loop_timing(),
            bms: bms_guard::BmsGuard::new(),
            plot: rt_plot::RtPlot::new(),
            leds: leds::StatusLeds::new(),
            battery_fraction: 0.0,
            terminal: None,
            owns: false,
            firmware: None,
            imu_signal: None,
        }
    }
}

impl Worker {
    fn take(
        &mut self,
        state: &mut Session,
        time: u32,
        now_ticks: Option<vescpkg_rs::TimestampTicks>,
        motor: &impl Output,
    ) -> Option<Job> {
        state.watchdog_at(time, now_ticks, motor);
        let reading = state.reading?;
        if self.last == state.count {
            return None;
        }
        let skipped = state.count.wrapping_sub(self.last).wrapping_sub(1);
        state.timing.take(time, reading.frame.acquired_us, skipped);
        if skipped == 0 {
            state.transient_timing_faults = 0;
        }
        if skipped != 0 && state.armed {
            if state.mode == ArmMode::Ride && state.driving && skipped <= 2 {
                state.transient_timing_faults = state
                    .transient_timing_faults
                    .saturating_add(skipped.min(255) as u8);
            } else {
                state.transient_timing_faults = 3;
            }
            if state.transient_timing_faults > 2 {
                state.timing.stop = timing::Cause::Skipped;
                state.lifecycle_stop(5, motor);
            }
        }
        self.last = state.count;
        Some(Job {
            frame: reading.frame,
            armed: state.armed,
            generation: state.generation,
            count: state.count,
            issued: state.issued,
            mode: state.mode,
            config: state.config,
            margin: reading.margin,
            unloaded: reading.unloaded,
            speed: reading.frame.sample.speed,
            duty: reading.duty,
            motor_c: reading.motor_c,
            fet_c: reading.fet_c,
        })
    }

    fn solve(&mut self, job: &Job, time: u32) -> Decision {
        if self.generation != job.generation {
            self.bench = Handtest::with_params(job.config.board).unwrap_or_default();
            self.rolling = None;
            self.generation = job.generation;
        }
        // Firmware reports rotor travel relative to the pitching deck.
        // The callback keeps the raw wheel speed for its independent trip.
        let mut frame = job.frame;
        frame.sample.speed += job.config.board.radius_m * frame.sample.rate;
        if !job.armed {
            return self.bench.preview(frame);
        }
        match job.mode {
            ArmMode::Handtest => self.bench.tick(frame, time, job.issued),
            ArmMode::Ride => {
                let rolling = self.rolling.get_or_insert_with(|| {
                    Rolling::with_params(job.config.board).unwrap_or_default()
                });
                if job.unloaded {
                    rolling.tick_unloaded(frame, time)
                } else {
                    rolling.tick(frame, time, job.margin)
                }
            }
            ArmMode::Disarmed => Decision::Waiting,
        }
    }
    fn process_job(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
        fw: Firmware,
    ) -> Option<()> {
        let motor = fw.motor();
        let job = ctx
            .with_state_mut(|s| self.take(s, now(fw), Some(fw.clock().now()), &motor))
            .flatten();
        if let Some(job) = job {
            let stamp = fw.clock().now();
            let monitors = self.monitors.get_or_insert_with(|| {
                feedback::RuntimeMonitors::new(stamp, fw.settings().imu_sample_rate())
            });
            let fault = fw.telemetry().firmware_fault();
            monitors.observe_fault(fault, stamp);
            monitors.observe_sample(stamp, job.frame.sample.dt);
            let start = fw.clock().timer_now();
            let result = self.solve(&job, now(fw));
            let elapsed = vesc_protocol::buffer::saturating_trunc_f32_to_u32(
                fw.clock().timer_elapsed_since(start).as_seconds() * 1e6,
            );
            let mut diagnostics = Diagnostics {
                speed: job.speed,
                duty: job.duty,
                motor_c: job.motor_c,
                fet_c: job.fet_c,
                ..Diagnostics::default()
            };
            if let Some(r) = self.rolling.as_ref() {
                diagnostics.equilibrium = r.equilibrium_amps();
                diagnostics.attitude = r.attitude_amps();
                diagnostics.pushback = r.pushback_deg();
                diagnostics.grade = r.estimated_grade();
            }
            diagnostics.margin = job.margin;
            let driving = ctx.with_state_mut(|s| {
                s.finish(&job, result, now(fw), elapsed, diagnostics, &motor);
                if let Some(monitors) = self.monitors.as_ref() {
                    s.observed_hz =
                        vesc_protocol::buffer::saturating_trunc_f32_to_u32(monitors.observed_hz());
                    s.active_fault_code = if s.firmware_fault.is_some() {
                        s.firmware_fault_code
                    } else {
                        monitors.active_fault_code()
                    };
                    s.fault_events =
                        u32::try_from(monitors.fault_record_count()).unwrap_or(u32::MAX);
                }
                s.driving
            })?;
            self.owns = driving;
        }
        Some(())
    }

    fn update_indicators(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
        fw: Firmware,
        warning_active: bool,
    ) -> Option<()> {
        let stamp = fw.clock().now();
        let status = self.bms.refresh(stamp);
        let (armed, ride_mode, reading, diagnostics, min_v, max_v) = ctx.with_state(|s| {
            (
                s.armed,
                s.mode == ArmMode::Ride,
                s.reading,
                s.diagnostics,
                s.config.min_v,
                s.config.max_v,
            )
        })?;
        let volts = reading.map_or(0.0, |r| r.volts);
        let voltage_fraction = if max_v > min_v {
            crate::clamp_f32((volts - min_v) / (max_v - min_v), 0.0, 1.0)
        } else {
            0.0
        };
        let soc = fw.telemetry().battery_level().as_fraction();
        let target_battery = if soc.is_finite() {
            crate::clamp_f32(soc, 0.0, 1.0)
        } else {
            voltage_fraction
        };
        self.battery_fraction += 0.1 * (target_battery - self.battery_fraction);
        let plot_sample = rt_plot::PlotSample {
            pitch_deg: reading.map_or(0.0, |r| r.frame.sample.pitch.to_degrees()),
            eq_amps: diagnostics.equilibrium,
            att_amps: diagnostics.attitude,
            margin: diagnostics.margin,
            pushback_deg: diagnostics.pushback,
        };
        let _ = self.plot.emit(fw.plot(), stamp, plot_sample);
        let _ = self.leds.paint(leds::StatusLedSnapshot {
            armed,
            driving: self.owns,
            ride_mode,
            warning: warning_active,
            fault: status.warning_active(),
            pad_left: reading.is_some_and(|r| r.adc[0] >= 1.5),
            pad_right: reading.is_some_and(|r| r.adc[1] >= 1.5),
            battery_fraction: self.battery_fraction,
        });
        Some(())
    }
}

impl vescpkg_rs::Worker for Worker {
    type State = Session;
    fn start(ctx: &mut vescpkg_rs::ThreadContext<Session>) -> Option<Self> {
        let mut self_ = Self::default();
        let fw = ctx.firmware();
        let (config, resistance, persisted) =
            ctx.with_effects(|effects| config_store::load_or_calibrate(fw, effects));
        let _ = ctx.with_state_mut(|s| {
            if !s.driving && !s.eeprom_persist.is_busy() && !s.eeprom_persist.has_pending() {
                let changed =
                    s.config != config || s.resistance_ohm.to_bits() != resistance.to_bits();
                s.config = config;
                s.resistance_ohm = resistance;
                s.sync_config_image();
                if changed {
                    s.generation = s.generation.wrapping_add(1);
                    s.config_revision = s.config_revision.wrapping_add(1);
                }
                s.saved_config_revision = persisted.then_some(s.config_revision);
            }
        });
        self_.firmware = Some(fw);
        self_.monitors = Some(feedback::RuntimeMonitors::new(
            fw.clock().now(),
            fw.settings().imu_sample_rate(),
        ));
        self_.imu_signal = ctx
            .with_state(|s| {
                s.imu_signal
                    .as_ref()
                    .and_then(vescpkg_rs::FallibleArc::try_clone)
            })
            .flatten();
        let _ = self_
            .leds
            .open(fw, vescpkg_rs::stm32::ws2812::OutputPin::B6);
        self_.plot.set_enabled(false);
        self_.terminal = fw
            .terminal()
            .register_stateful::<terminal_cmd::KeelTerminal>(
                c"keel",
                c"Keel Balance status, config, and plot",
                c"[status|config|plot on|plot off]",
            )
            .ok();
        Some(self_)
    }

    fn step(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
    ) -> Option<core::time::Duration> {
        let fw = ctx.firmware();
        if let Some(sem) = &self.imu_signal
            && ctx.with_state(|s| s.reading.is_none() || s.count == self.last)?
        {
            let _ = sem.wait_timeout(vescpkg_rs::SystemTicks::from_ticks(15));
        }
        self.process_job(ctx, fw)?;
        let plot_enabled = ctx.with_state(|s| s.plot_enabled)?;
        self.plot.set_enabled(plot_enabled);
        if let Some(sample) = ctx.with_state_mut(|s| s.bms_sample.take()).flatten() {
            self.bms.record_sample(sample, fw.clock().now());
        }
        self.owns = ctx.with_state(|s| s.driving)?;
        let mut warning_active = false;
        let owns = self.owns;
        if owns && self.shutdown_guard.is_none() {
            self.shutdown_guard = fw.inputs().inhibit_shutdown().ok();
        }
        if !owns {
            self.shutdown_guard = None;
            self.haptic.silence(fw.audio());
            let pending = ctx
                .with_state_mut(|s| {
                    s.eeprom_persist.retry_failed();
                    s.eeprom_persist.begin_pending(!s.driving)
                })
                .flatten();
            if let Some((cfg, res)) = pending {
                let stored =
                    ctx.with_effects(|effects| config_store::persist(fw, effects, cfg, res));
                let _ = ctx.with_state_mut(|s| {
                    s.eeprom_persist.finish((cfg, res), stored);
                    if stored
                        && cfg == s.config
                        && s.eeprom_persist.status() == vescpkg_rs::DeferredPersistenceStatus::Clean
                    {
                        s.saved_config_revision = Some(s.config_revision);
                    }
                });
            }
        } else if let Some((margin, duty, one_sided, motor_c, fet_c, volts, speed, min_v, max_v)) =
            ctx.with_state_mut(|s| {
                s.reading.map(|r| {
                    (
                        r.margin,
                        r.duty_ratio().as_ratio(),
                        r.frame.pads == Pads::One,
                        r.motor_temp().as_degrees_celsius(),
                        r.fet_temp().as_degrees_celsius(),
                        r.bus_voltage().as_volts(),
                        r.wheel_speed().as_meters_per_second(),
                        s.config.min_v,
                        s.config.max_v,
                    )
                })
            })
            .flatten()
        {
            let stamp = fw.clock().now();
            let telemetry = fw.telemetry();
            let current = ctx
                .with_state(|s| s.reading.map(|reading| reading.phase_current().as_amps()))
                .flatten()
                .unwrap_or(0.0);
            let limit = telemetry.drive_current_limit().as_amps();
            let bms = self.bms.refresh(stamp);
            let warning = feedback::HapticFeedback::select_warning_full(
                &mut self.haptic,
                feedback::WarningInput {
                    driving: self.owns,
                    margin,
                    duty,
                    one_sided,
                    motor_c,
                    fet_c,
                    volts,
                    min_v,
                    max_v,
                    current_amps: current,
                    current_limit_amps: limit,
                    bms_high_voltage: bms.hv_alert(),
                    bms_low_voltage: bms.lv_alert(),
                    bms_temp: bms.over_temp,
                },
                stamp,
            );
            warning_active = warning.is_some();
            self.haptic.update(warning, speed, stamp, fw.audio());
            let _ = warning;
        }
        self.update_indicators(ctx, fw, warning_active)?;
        if self.imu_signal.is_some() {
            Some(core::time::Duration::from_micros(100))
        } else {
            Some(feedback::next_worker_sleep(&mut self.loop_timing, fw))
        }
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        if let Some(fw) = self.firmware {
            self.haptic.silence(fw.audio());
            if self.owns {
                fw.motor().release();
            }
        }
        self.owns = false;
        self.shutdown_guard = None;
        self.leds.close();
        self.terminal = None;
    }
}

/// Independent package identity keeps the passive Keel build output-free.
pub struct Keel;
struct Panel;
struct Sample;

#[cfg_attr(target_arch = "arm", inline(never))]
fn install_session_state(
    start: PackageStart<'_>,
) -> Result<StatefulPackageStart<'_, Session>, PackageStartError> {
    let mut runtime = start.install_runtime_state_in_place(Session::boot_in_place())?;
    let recorder = runtime.take_data_recorder_buffer();
    let sem = vescpkg_rs::FirmwareSemaphore::new()
        .and_then(|sem| vescpkg_rs::FallibleArc::try_new(sem).ok());
    let mut attach_err = Ok(());
    runtime.with_runtime_state_mut(|state| {
        attach_err = state.trace.attach_recorder(recorder);
        state.imu_signal = sem;
    });
    attach_err?;
    Ok(runtime)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn check_capabilities(fw: Firmware) -> Result<(), PackageStartError> {
    let capabilities = fw.capabilities();
    capabilities
        .motor()
        .map_err(|_| PackageStartError::LoaderUnavailable)?;
    capabilities
        .motor_telemetry()
        .map_err(|_| PackageStartError::LoaderUnavailable)?;
    capabilities
        .imu()
        .map_err(|_| PackageStartError::LoaderUnavailable)?;
    capabilities
        .settings()
        .map_err(|_| PackageStartError::LoaderUnavailable)?;
    Ok(())
}

impl VescPackage for Keel {
    type State = Session;
    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Session>, PackageStartError> {
        check_capabilities(start.firmware())?;
        let mut runtime = install_session_state(start)?;
        runtime.spawn_threads([vescpkg_rs::ThreadSpec::stateful::<
            vescpkg_rs::WorkerThread<Worker>,
            3072,
        >(vescpkg_rs::thread_name!("Keel"))])?;
        runtime.register_imu_read_callback::<Sample>()?;
        runtime.register_callbacks::<
            config_store::KeelCustomConfig,
            Panel,
            { config_store::VESC_TOOL_CONFIG_LEN },
        >()?;
        runtime.register_extensions([bms_guard::bms_extension_descriptor()])?;
        Ok(runtime)
    }
}

vescpkg_rs::vesc_package!(
    Keel,
    state = Session,
    app_data = Panel,
    imu_read = Sample,
    custom_config = (config_store::KeelCustomConfig, 55),
    library
);
