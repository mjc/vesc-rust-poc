//! Keel Ride boots armed with output inactive until the rider mounts.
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
#[cfg(test)]
use keel_core::ride::BoardParams;
use vescpkg_rs::prelude::*;
use vescpkg_rs::{Current, Firmware, MotorCurrent};
#[cfg(test)]
use vescpkg_rs::{Ratio, Temperature, Voltage};
mod bms_guard;
mod config_store;
mod control;
mod feedback;
mod inputs;
mod leds;
mod panel;
use control::{ArmChallenge, ArmedMode, Command, ControlState, IdleStage, Motion, PanelAccess};
mod rt_plot;
mod services;
mod settings;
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
pub struct Session {
    attitude: vescpkg_rs::CentripetalAttitude,
    trace: trace::Trace,
    timing: timing::Timing,
    reading: Option<Reading>,
    count: u32,
    generation: u32,
    config_revision: u32,
    saved_config_revision: Option<u32>,
    control: ControlState,
    settings: settings::KeelSettings,
    pub(crate) vesc_tool_config: config_store::VescToolConfigBytes,
    max_work_us: u32,
    predicted: f32,
    processed: u32,
    diagnostics: Diagnostics,
    transient_timing_faults: u8,
    late_timing_faults: u8,
    firmware_fault: Option<vescpkg_rs::FirmwareFault>,
    eeprom_persist: vescpkg_rs::DeferredPersistence<(settings::KeelSettings, u32)>,
    observed_hz: u32,
    active_fault_code: u8,
    fault_events: u32,
    pub(crate) plot_enabled: bool,
    bms_sample: Option<vescpkg_rs::BmsSample>,
    imu_signal: Option<vescpkg_rs::FallibleArc<vescpkg_rs::FirmwareSemaphore>>,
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
    const fn is_armed(&self) -> bool {
        self.control.mode().is_some()
    }

    const fn is_driving(&self) -> bool {
        self.control.command().is_some()
    }

    fn mode_code(&self) -> u8 {
        self.control.mode().map_or(0, ArmedMode::mode_code)
    }

    const fn armed_mode(&self) -> Option<ArmedMode> {
        self.control.mode()
    }

    pub(crate) fn apply_settings(
        &mut self,
        next: settings::KeelSettings,
    ) -> Result<(), settings::ConfigApplyError> {
        match &mut self.control {
            ControlState::Driving { .. } => return Err(settings::ConfigApplyError::Driving),
            ControlState::Disarmed { challenge } => *challenge = None,
            ControlState::ArmedIdle { .. } => {}
        }
        self.settings = next;
        self.sync_config_image();
        self.generation = self.generation.wrapping_add(1);
        self.config_revision = self.config_revision.wrapping_add(1);
        let _replaced = self
            .eeprom_persist
            .request((self.settings, self.config_revision), false);
        Ok(())
    }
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
            control: ControlState::waiting(ArmedMode::Ride),
            settings: settings::KeelSettings::DEFAULT,
            vesc_tool_config: config_store::VescToolConfigBytes(
                config_store::encode_vesc_tool_config(settings::KeelSettings::DEFAULT),
            ),
            max_work_us: 0,
            predicted: 0.0,
            processed: 0,
            diagnostics: Diagnostics::default(),
            transient_timing_faults: 0,
            late_timing_faults: 0,
            firmware_fault: None,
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
        Self::new_with(settings::KeelSettings::DEFAULT, None)
    }

    fn new_with(
        settings: settings::KeelSettings,
        recorder: Option<vescpkg_rs::FirmwareDataRecorderBuffer>,
    ) -> Result<Self, PackageStartError> {
        let vesc_tool_config =
            config_store::VescToolConfigBytes(config_store::encode_vesc_tool_config(settings));
        Ok(Self {
            attitude: vescpkg_rs::CentripetalAttitude::default(),
            trace: trace::Trace::new_with_recorder(recorder)?,
            settings,
            vesc_tool_config,
            control: ControlState::waiting(ArmedMode::Ride),
            ..Self::default()
        })
    }

    fn sync_config_image(&mut self) {
        self.vesc_tool_config =
            config_store::VescToolConfigBytes(config_store::encode_vesc_tool_config(self.settings));
    }

    fn lifecycle_stop(&mut self, reason: Stop, motor: &impl Output) {
        let stage = IdleStage::Stopped(reason);
        let mode = match self.control {
            ControlState::Disarmed { .. } => return,
            ControlState::ArmedIdle { mode, .. } => mode,
            ControlState::Driving { mode, .. } => {
                motor.release();
                self.trace.freeze(Some(stage.code()));
                mode
            }
        };
        self.reset_active_state(ControlState::ArmedIdle { mode, stage });
    }

    fn reset_active_state(&mut self, next: ControlState) {
        self.generation = self.generation.wrapping_add(1);
        self.control = next;
        self.transient_timing_faults = 0;
        self.late_timing_faults = 0;
        self.diagnostics.equilibrium = 0.;
        self.diagnostics.attitude = 0.;
        self.diagnostics.pushback = 0.;
        self.diagnostics.grade = 0.;
        self.diagnostics.margin = 0.;
    }

    fn stop(&mut self, motor: &impl Output) {
        match self.control {
            ControlState::Driving { .. } => {
                motor.release();
                self.trace.freeze(Some(0));
            }
            ControlState::ArmedIdle { .. } => self.trace.freeze(Some(0)),
            ControlState::Disarmed { .. } => {}
        }
        self.reset_active_state(ControlState::default());
    }

    fn watchdog_at(&mut self, time: u32, motor: &impl Output) {
        let (limit, command) = match self.control {
            ControlState::Disarmed { .. } => return,
            ControlState::ArmedIdle { .. } => (3000, None),
            ControlState::Driving { command, .. } => (10_000, Some(command)),
        };
        self.timing.stop = if self
            .reading
            .is_none_or(|r| time.wrapping_sub(r.frame.acquired_us) > limit)
        {
            timing::Cause::Acquisition
        } else if command.is_some_and(|cmd| time.wrapping_sub(cmd.time) > limit) {
            timing::Cause::Command
        } else {
            return;
        };
        self.lifecycle_stop(Stop::Timing, motor);
    }

    #[cfg(test)]
    fn publish(&mut self, reading: Reading, time: u32, motor: &impl Output) {
        self.publish_at(reading, time, motor);
    }

    fn publish_at(&mut self, reading: Reading, time: u32, motor: &impl Output) {
        if reading.config_generation != self.generation {
            return;
        }
        // Capture the command in force at acquisition. Release takes priority
        // over writing the terminal sample, including a one-zone contact loss.
        let recording = !self.trace.frozen();
        let previous = self.control.command().map(|cmd| (cmd.time, cmd.issued));
        self.watchdog_at(time, motor);
        if let Some(last) = self.reading {
            self.timing.acquire(last.frame.acquired_us, &reading.frame);
        }
        self.count = self.count.wrapping_add(1);
        self.reading = Some(reading);
        let rejection = match self.control {
            ControlState::Disarmed { .. } => None,
            ControlState::ArmedIdle { .. } => reading.reject(Motion::Idle),
            ControlState::Driving { .. } => reading.reject(Motion::Driving),
        };
        if let Some(reason) = rejection {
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
        self.watchdog_at(time, motor);
        // The worker released the state lock to solve. Only a result from the
        // still-current armed session may proceed to motor authorization.
        let active = match self.control {
            ControlState::Disarmed { .. } => {
                self.predicted = result.preview_amps();
                self.processed = self.processed.wrapping_add(1);
                return;
            }
            ControlState::ArmedIdle { mode, .. } => ActiveJob {
                job,
                mode,
                motion: Motion::Idle,
            },
            ControlState::Driving { mode, .. } => ActiveJob {
                job,
                mode,
                motion: Motion::Driving,
            },
        };
        if job.generation != self.generation || job.mode != Some(active.mode) {
            return;
        }
        match self.classify_completion(&active, age) {
            Completion::Current => {}
            Completion::TransientlyLate => return,
            Completion::Superseded => {
                self.timing.stop = timing::Cause::Superseded;
                self.lifecycle_stop(Stop::Timing, motor);
                return;
            }
            Completion::Late => {
                self.timing.stop = timing::Cause::Late;
                self.lifecycle_stop(Stop::Timing, motor);
                return;
            }
        }
        self.late_timing_faults = 0;
        self.diagnostics = diagnostics;
        self.apply_decision(&active, result, time, motor);
    }

    fn classify_completion(&mut self, active: &ActiveJob<'_>, age: u32) -> Completion {
        let current = active.job.count == self.count;
        match (active.motion, age) {
            (_, 0..=1500) if current => Completion::Current,
            (Motion::Driving, 0..=8000) if self.late_timing_faults < 2 => {
                self.late_timing_faults += 1;
                Completion::TransientlyLate
            }
            _ if current => Completion::Late,
            _ => Completion::Superseded,
        }
    }

    fn apply_decision(
        &mut self,
        active: &ActiveJob<'_>,
        result: Decision,
        time: u32,
        motor: &impl Output,
    ) {
        let mode = active.mode;
        let stage = match result {
            Decision::Waiting => IdleStage::Waiting,
            Decision::Ready => IdleStage::Ready,
            Decision::Settling => IdleStage::Settling,
            Decision::Stopped(reason) => {
                if reason == Stop::Timing {
                    self.timing.stop = timing::Cause::Lifecycle;
                }
                self.lifecycle_stop(reason, motor);
                return;
            }
            Decision::Request(amps) => {
                if active.motion == Motion::Idle && self.trace.frozen() {
                    self.trace.reset();
                }
                if !active.permits_current(amps) {
                    self.lifecycle_stop(Stop::Limits, motor);
                    return;
                }
                if !motor.apply(amps) {
                    motor.release();
                    self.reset_active_state(ControlState::ArmedIdle {
                        mode,
                        stage: IdleStage::OutputFailed,
                    });
                    return;
                }
                self.control = ControlState::Driving {
                    mode,
                    command: Command { time, issued: amps },
                };
                return;
            }
        };
        // A transition back to an idle phase must relinquish any live command.
        if active.motion == Motion::Driving {
            motor.release();
        }
        self.control = ControlState::ArmedIdle { mode, stage };
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Completion {
    Current,
    TransientlyLate,
    Superseded,
    Late,
}

trait DecisionPreview {
    fn preview_amps(self) -> f32;
}

impl DecisionPreview for Decision {
    fn preview_amps(self) -> f32 {
        match self {
            Self::Request(amps) => amps,
            Self::Waiting | Self::Ready | Self::Settling | Self::Stopped(_) => 0.,
        }
    }
}

struct Job {
    frame: Frame,
    generation: u32,
    count: u32,
    mode: Option<ArmedMode>,
    settings: settings::KeelSettings,
    margin: f32,
    unloaded: bool,
    speed: f32,
    duty: f32,
    motor_c: f32,
    fet_c: f32,
}

struct ActiveJob<'a> {
    job: &'a Job,
    mode: ArmedMode,
    motion: Motion,
}

impl ActiveJob<'_> {
    fn permits_current(&self, amps: f32) -> bool {
        let within_protection = match self.job.frame.protection {
            Protection::Available(bounds) => (bounds.low()..=bounds.high()).contains(&amps),
            Protection::Blocked => self.job.unloaded && amps == 0.,
        };
        let within_mode = match self.mode {
            ArmedMode::Handtest => (-HANDTEST_AMPS..=HANDTEST_AMPS).contains(&amps),
            ArmedMode::Ride => true,
        };
        within_protection && within_mode
    }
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
    live_output: Option<vescpkg_rs::FirmwareMotorOutput>,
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
            live_output: None,
            firmware: None,
            imu_signal: None,
        }
    }
}

impl Worker {
    fn take(&mut self, state: &mut Session, time: u32, motor: &impl Output) -> Option<Job> {
        state.watchdog_at(time, motor);
        let reading = state.reading?;
        if self.last == state.count {
            return None;
        }
        let skipped = state.count.wrapping_sub(self.last).wrapping_sub(1);
        self.last = state.count;
        // Drain the slot without giving a sample from a previous session a
        // new mode or new limits. The next publication is consecutive.
        if reading.config_generation != state.generation {
            return None;
        }
        state.timing.take(time, reading.frame.acquired_us, skipped);
        state.transient_timing_faults = match (skipped, state.control) {
            (0, _) | (_, ControlState::Disarmed { .. }) => 0,
            (1..=2, ControlState::Driving { .. }) => state
                .transient_timing_faults
                .saturating_add(u8::try_from(skipped).unwrap_or(u8::MAX)),
            (_, ControlState::ArmedIdle { .. } | ControlState::Driving { .. }) => 3,
        };
        if state.transient_timing_faults > 2 {
            state.timing.stop = timing::Cause::Skipped;
            state.lifecycle_stop(Stop::Timing, motor);
            return None;
        }
        Some(Job {
            frame: reading.frame,
            generation: reading.config_generation,
            count: state.count,
            mode: state.armed_mode(),
            settings: state.settings,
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
            self.bench = Handtest::with_params(job.settings.board());
            self.rolling = None;
            self.generation = job.generation;
        }
        // Firmware reports rotor travel relative to the pitching deck.
        // The callback keeps the raw wheel speed for its independent trip.
        let mut frame = job.frame;
        frame.sample.speed += job.settings.board().radius_m() * frame.sample.rate;
        match job.mode {
            Some(ArmedMode::Handtest | ArmedMode::Ride) => {
                let rolling = self
                    .rolling
                    .get_or_insert_with(|| Rolling::with_params(job.settings.board()));
                if job.unloaded {
                    rolling.tick_unloaded(frame, time)
                } else {
                    rolling.tick(frame, time, job.margin)
                }
            }
            None => self.bench.preview(frame),
        }
    }
    fn process_job(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
        fw: Firmware,
    ) -> Option<()> {
        let motor = fw.motor();
        let (job, observation) = ctx.with_state_mut(|s| {
            let last = self.last;
            let job = self.take(s, now(fw), &motor);
            // A fault may invalidate the job in the callback. Still account
            // for that acquisition once in the diagnostic monitors.
            let observation = s
                .reading
                .filter(|_| last != self.last)
                .map(|r| (r.frame.sample.dt, s.firmware_fault));
            (job, observation)
        })?;
        let Some((dt, fault)) = observation else {
            return Some(());
        };
        let stamp = fw.clock().now();
        let monitors = self.monitors.get_or_insert_with(|| {
            feedback::RuntimeMonitors::new(stamp, fw.settings().imu_sample_rate())
        });
        if let Some(fault) = fault {
            monitors.observe_fault(fault, stamp);
        }
        monitors.observe_sample(stamp, dt);
        let observed_hz =
            vesc_protocol::buffer::saturating_trunc_f32_to_u32(monitors.observed_hz());
        let active_fault = monitors.active_fault_code();
        let events = u32::try_from(monitors.fault_record_count()).unwrap_or(u32::MAX);

        let solution = job.as_ref().map(|job| {
            let start = fw.clock().timer_now();
            let result = self.solve(job, now(fw));
            let elapsed = vesc_protocol::buffer::saturating_trunc_f32_to_u32(
                fw.clock().timer_elapsed_since(start).as_seconds() * 1e6,
            );
            (job, result, elapsed, self.diagnostics(job))
        });
        self.live_output = ctx.with_state_mut(|s| {
            if let Some((job, result, elapsed, diagnostics)) = solution {
                s.finish(job, result, now(fw), elapsed, diagnostics, &motor);
            }
            s.observed_hz = observed_hz;
            s.active_fault_code = s.firmware_fault.map_or(active_fault, |fault| {
                fault.active_and_wire_code().1.wire_code()
            });
            s.fault_events = events;
            s.control.command().map(|_| motor)
        })?;
        Some(())
    }

    fn diagnostics(&self, job: &Job) -> Diagnostics {
        let mut diagnostics = Diagnostics {
            speed: job.speed,
            duty: job.duty,
            motor_c: job.motor_c,
            fet_c: job.fet_c,
            margin: job.margin,
            ..Diagnostics::default()
        };
        if let Some(r) = &self.rolling {
            diagnostics.equilibrium = r.equilibrium_amps();
            diagnostics.attitude = r.attitude_amps();
            diagnostics.pushback = r.pushback_deg();
            diagnostics.grade = r.estimated_grade();
        }
        diagnostics
    }

    fn update_indicators(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
        fw: Firmware,
        warning_active: bool,
    ) -> Option<()> {
        let stamp = fw.clock().now();
        let status = self.bms.refresh(stamp);
        let snapshot = ctx.with_state(|s| IndicatorSnapshot {
            control: s.control,
            reading: s.reading,
            diagnostics: s.diagnostics,
            min_v: s.settings.min_v(),
            max_v: s.settings.max_v(),
        })?;
        let IndicatorSnapshot {
            control,
            reading,
            diagnostics,
            min_v,
            max_v,
        } = snapshot;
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
        let activity = match control {
            ControlState::Disarmed { .. } => leds::LedActivity::Disarmed,
            ControlState::Driving { mode, .. } => leds::LedActivity::Driving {
                ride_mode: mode == ArmedMode::Ride,
                warning: warning_active,
            },
            ControlState::ArmedIdle { .. } => leds::LedActivity::ArmedIdle {
                pad_left: reading.is_some_and(|r| r.adc[0] >= 1.5),
                pad_right: reading.is_some_and(|r| r.adc[1] >= 1.5),
            },
        };
        let _ = self.leds.paint(leds::StatusLedSnapshot {
            activity,
            fault: status.led_fault(),
            battery_fraction: self.battery_fraction,
        });
        Some(())
    }
}

struct IndicatorSnapshot {
    control: ControlState,
    reading: Option<Reading>,
    diagnostics: Diagnostics,
    min_v: f32,
    max_v: f32,
}

impl vescpkg_rs::Worker for Worker {
    type State = Session;
    fn start(ctx: &mut vescpkg_rs::ThreadContext<Session>) -> Option<Self> {
        let mut self_ = Self::default();
        let fw = ctx.firmware();
        let loaded = ctx.with_effects(|effects| config_store::load_or_calibrate(fw, effects));
        ctx.with_state_mut(|s| {
            let (ControlState::Disarmed { .. } | ControlState::ArmedIdle { .. }) = s.control else {
                return;
            };
            if s.eeprom_persist.is_busy() || s.eeprom_persist.has_pending() {
                return;
            }
            if s.settings != loaded.settings {
                s.generation = s.generation.wrapping_add(1);
                s.config_revision = s.config_revision.wrapping_add(1);
            }
            s.settings = loaded.settings;
            s.sync_config_image();
            s.saved_config_revision = match loaded.source {
                settings::SettingsSource::Persisted => Some(s.config_revision),
                settings::SettingsSource::Calibrated => None,
            };
        })?;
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
        if let Some(sample) = ctx.with_state_mut(|s| s.bms_sample.take())? {
            self.bms.record_sample(sample, fw.clock().now());
        }
        let warning_active = self.service_output(ctx, fw)?;
        self.update_indicators(ctx, fw, warning_active)?;
        if self.imu_signal.is_some() {
            Some(core::time::Duration::from_micros(100))
        } else {
            Some(feedback::next_worker_sleep(&self.loop_timing))
        }
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        if let Some(fw) = self.firmware {
            self.haptic.silence(fw.audio());
        }
        if let Some(motor) = self.live_output.take() {
            motor.release();
        }
        self.shutdown_guard = None;
        self.leds.close();
        self.terminal = None;
    }
}

/// Keel balance package.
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
    runtime.with_runtime_state_mut(|state| -> Result<(), PackageStartError> {
        state.trace.attach_recorder(recorder)?;
        state.imu_signal = sem;
        Ok(())
    })?;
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
