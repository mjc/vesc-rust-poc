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
#[cfg(test)]
use keel_core::ride::BoardParams;
use vescpkg_rs::prelude::*;
use vescpkg_rs::{Current, Firmware, MotorCurrent, Ratio, Temperature, Voltage};
mod bms_guard;
mod config_store;
mod feedback;
mod inputs;
mod leds;
mod panel;
mod pdv {
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(super) enum ArmedMode {
        Handtest,
        Ride,
    }

    impl ArmedMode {
        pub(super) const fn mode_code(self) -> u8 {
            match self {
                Self::Handtest => 1,
                Self::Ride => 2,
            }
        }
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(super) struct ArmChallenge {
        pub(super) token: u32,
        pub(super) timer: Option<vescpkg_rs::WrappingTimer>,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(super) enum ControlState {
        Disarmed {
            challenge: Option<ArmChallenge>,
        },
        Armed {
            mode: ArmedMode,
            driving: bool,
            selected_us: u32,
            selected_timer: Option<vescpkg_rs::WrappingTimer>,
        },
    }

    impl ControlState {
        pub(super) const fn is_armed(self) -> bool {
            match self {
                Self::Disarmed { .. } => false,
                Self::Armed { .. } => true,
            }
        }

        pub(super) const fn is_driving(self) -> bool {
            match self {
                Self::Disarmed { .. } => false,
                Self::Armed { driving, .. } => driving,
            }
        }

        pub(super) const fn is_ride(self) -> bool {
            match self {
                Self::Armed {
                    mode: ArmedMode::Ride,
                    ..
                } => true,
                Self::Disarmed { .. }
                | Self::Armed {
                    mode: ArmedMode::Handtest,
                    ..
                } => false,
            }
        }

        pub(super) const fn mode_code(self) -> u8 {
            match self {
                Self::Disarmed { .. } => 0,
                Self::Armed { mode, .. } => mode.mode_code(),
            }
        }

        pub(super) const fn can_edit_or_read_trace(self) -> bool {
            match self {
                Self::Disarmed { .. }
                | Self::Armed {
                    mode: ArmedMode::Ride,
                    driving: false,
                    ..
                } => true,
                Self::Armed { .. } => false,
            }
        }
    }

    impl Default for ControlState {
        fn default() -> Self {
            Self::Disarmed { challenge: None }
        }
    }
}
use pdv::{ArmChallenge, ArmedMode, ControlState};
mod rt_plot;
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
    stage: u8,
    issued: f32,
    last_command: u32,
    max_work_us: u32,
    predicted: f32,
    processed: u32,
    diagnostics: Diagnostics,
    transient_timing_faults: u8,
    late_timing_faults: u8,
    firmware_fault: Option<vescpkg_rs::FirmwareFault>,
    firmware_fault_code: u8,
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
    pub(crate) const fn is_armed(&self) -> bool {
        self.control.is_armed()
    }

    pub(crate) const fn is_driving(&self) -> bool {
        self.control.is_driving()
    }

    pub(crate) const fn is_ride(&self) -> bool {
        self.control.is_ride()
    }

    pub(crate) const fn mode_code(&self) -> u8 {
        self.control.mode_code()
    }

    pub(crate) const fn can_edit_or_read_trace(&self) -> bool {
        self.control.can_edit_or_read_trace() && !(self.is_ride() && self.stage == 3)
    }

    fn set_driving(&mut self, driving: bool) {
        if let ControlState::Armed {
            mode,
            selected_us,
            selected_timer,
            ..
        } = self.control
        {
            self.control = ControlState::Armed {
                mode,
                driving,
                selected_us,
                selected_timer,
            };
        }
    }

    fn selected_time(&self) -> (u32, Option<vescpkg_rs::WrappingTimer>) {
        match self.control {
            ControlState::Armed {
                selected_us,
                selected_timer,
                ..
            } => (selected_us, selected_timer),
            ControlState::Disarmed { .. } => (0, None),
        }
    }

    fn challenge(&self) -> Option<ArmChallenge> {
        match self.control {
            ControlState::Disarmed { challenge } => challenge,
            ControlState::Armed { .. } => None,
        }
    }

    #[cfg(test)]
    pub(crate) fn challenge_token(&self) -> Option<u32> {
        self.challenge().map(|challenge| challenge.token)
    }

    #[cfg(test)]
    pub(crate) fn challenge_timer(&self) -> Option<vescpkg_rs::WrappingTimer> {
        self.challenge().and_then(|challenge| challenge.timer)
    }

    #[cfg(test)]
    fn set_test_control(
        &mut self,
        mode: ArmedMode,
        driving: bool,
        selected_us: u32,
        selected_timer: Option<vescpkg_rs::WrappingTimer>,
    ) {
        self.control = ControlState::Armed {
            mode,
            driving,
            selected_us,
            selected_timer,
        };
    }

    #[cfg(test)]
    fn set_test_selected(
        &mut self,
        selected_us: u32,
        selected_timer: Option<vescpkg_rs::WrappingTimer>,
    ) {
        if let ControlState::Armed { mode, driving, .. } = self.control {
            self.control = ControlState::Armed {
                mode,
                driving,
                selected_us,
                selected_timer,
            };
        }
    }

    fn set_challenge(&mut self, challenge: Option<ArmChallenge>) {
        if let ControlState::Disarmed { .. } = self.control {
            self.control = ControlState::Disarmed { challenge };
        }
    }

    fn is_handtest(&self) -> bool {
        match self.control {
            ControlState::Armed {
                mode: ArmedMode::Handtest,
                ..
            } => true,
            ControlState::Disarmed { .. }
            | ControlState::Armed {
                mode: ArmedMode::Ride,
                ..
            } => false,
        }
    }

    fn armed_mode(&self) -> Option<ArmedMode> {
        match self.control {
            ControlState::Disarmed { .. } => None,
            ControlState::Armed { mode, .. } => Some(mode),
        }
    }

    pub(crate) fn apply_settings(
        &mut self,
        next: settings::KeelSettings,
    ) -> Result<(), settings::ConfigApplyError> {
        if self.is_driving() {
            return Err(settings::ConfigApplyError::Driving);
        }
        self.settings = next;
        self.sync_config_image();
        self.generation = self.generation.wrapping_add(1);
        self.config_revision = self.config_revision.wrapping_add(1);
        self.set_challenge(None);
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
            control: ControlState::Armed {
                mode: ArmedMode::Ride,
                driving: false,
                selected_us: 0,
                selected_timer: None,
            },
            settings: settings::KeelSettings::DEFAULT,
            vesc_tool_config: config_store::VescToolConfigBytes(
                config_store::encode_vesc_tool_config(settings::KeelSettings::DEFAULT),
            ),
            stage: 1,
            issued: 0.0,
            last_command: 0,
            max_work_us: 0,
            predicted: 0.0,
            processed: 0,
            diagnostics: Diagnostics::default(),
            transient_timing_faults: 0,
            late_timing_faults: 0,
            firmware_fault: None,
            firmware_fault_code: 0,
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
            control: ControlState::Armed {
                mode: ArmedMode::Ride,
                driving: false,
                selected_us: 0,
                selected_timer: None,
            },
            stage: 1,
            ..Self::default()
        })
    }

    fn sync_config_image(&mut self) {
        self.vesc_tool_config =
            config_store::VescToolConfigBytes(config_store::encode_vesc_tool_config(self.settings));
    }

    fn lifecycle_stop(&mut self, stage: u8, motor: &impl Output) {
        if self.is_armed() && self.is_ride() {
            self.disengage_ride(stage, motor);
        } else {
            self.stop(stage, motor);
        }
    }

    fn disengage_ride(&mut self, stage: u8, motor: &impl Output) {
        if self.is_driving() {
            motor.release();
            self.trace.freeze(Some(stage));
        }
        self.generation = self.generation.wrapping_add(1);
        self.set_driving(false);
        self.issued = 0.;
        self.stage = stage;
        self.transient_timing_faults = 0;
        self.late_timing_faults = 0;
        self.diagnostics.equilibrium = 0.;
        self.diagnostics.attitude = 0.;
        self.diagnostics.pushback = 0.;
        self.diagnostics.grade = 0.;
        self.diagnostics.margin = 0.;
        if let ControlState::Armed {
            selected_us,
            selected_timer,
            ..
        } = self.control
        {
            self.control = ControlState::Armed {
                mode: ArmedMode::Ride,
                driving: false,
                selected_us,
                selected_timer,
            };
        }
    }

    fn stop(&mut self, stage: u8, motor: &impl Output) {
        if self.is_driving() {
            motor.release();
        }
        if self.is_armed() {
            self.trace.freeze(Some(stage));
        }
        self.set_driving(false);
        self.issued = 0.;
        self.stage = stage;
        self.control = ControlState::Disarmed { challenge: None };
        self.generation = self.generation.wrapping_add(1);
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
        if !self.is_armed() {
            return;
        }
        let acquisition_limit = if self.is_ride() && self.is_driving() {
            10_000
        } else {
            3000
        };
        if self
            .reading
            .is_some_and(|r| time.wrapping_sub(r.frame.acquired_us) > acquisition_limit)
            || (self.reading.is_none() && !self.is_ride())
        {
            self.timing.stop = timing::Cause::Acquisition;
            self.lifecycle_stop(5, motor);
        } else if self.is_driving() && time.wrapping_sub(self.last_command) > acquisition_limit {
            self.timing.stop = timing::Cause::Command;
            self.lifecycle_stop(5, motor);
        } else if self.is_handtest()
            && match (self.selected_time(), now_ticks) {
                ((_, Some(timer)), Some(ticks)) => timer.older_than_secs(ticks, 30),
                ((selected, _), _) => time.wrapping_sub(selected) > 30_000_000,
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
        let previous = self
            .is_driving()
            .then_some((self.last_command, self.issued));
        self.watchdog_at(time, now_ticks, motor);
        if let Some(last) = self.reading {
            self.timing.acquire(last.frame.acquired_us, &reading.frame);
        }
        self.count = self.count.wrapping_add(1);
        self.reading = Some(reading);
        if self.is_armed()
            && let Some(reason) = reading.reject(self.is_driving(), self.is_ride())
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
        if !self.is_armed() {
            if let Decision::Request(a) = result {
                self.predicted = a;
            } else {
                self.predicted = 0.;
            }
            self.processed = self.processed.wrapping_add(1);
            return;
        }
        self.watchdog(time, motor);
        if !self.is_armed() || job.generation != self.generation {
            return;
        }
        if job.count != self.count || age > 1500 {
            if self.is_ride() && self.is_driving() && age <= 8000 {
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
                if self.is_ride() && !self.is_driving() && self.trace.frozen() {
                    self.trace.reset();
                }
                let allowed = match job.mode {
                    Some(ArmedMode::Handtest) => {
                        job.frame.pads == Pads::Both
                            && (-HANDTEST_AMPS..=HANDTEST_AMPS).contains(&amps)
                    }
                    Some(ArmedMode::Ride) => match job.frame.protection {
                        Protection::Available(b) => (b.low()..=b.high()).contains(&amps),
                        Protection::Blocked => job.unloaded && amps == 0.,
                    },
                    None => false,
                };
                if !allowed {
                    self.lifecycle_stop(7, motor);
                    return;
                }
                if !motor.apply(amps) {
                    motor.release();
                    self.set_driving(false);
                    self.stop(11, motor);
                    return;
                }
                self.set_driving(true);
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
    mode: Option<ArmedMode>,
    settings: settings::KeelSettings,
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
        if skipped != 0 && state.is_armed() {
            if state.is_ride() && state.is_driving() && skipped <= 2 {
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
            armed: state.is_armed(),
            generation: state.generation,
            count: state.count,
            issued: state.issued,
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
        if !job.armed {
            return self.bench.preview(frame);
        }
        match job.mode {
            Some(ArmedMode::Handtest) => self.bench.tick(frame, time, job.issued),
            Some(ArmedMode::Ride) => {
                let rolling = self
                    .rolling
                    .get_or_insert_with(|| Rolling::with_params(job.settings.board()));
                if job.unloaded {
                    rolling.tick_unloaded(frame, time)
                } else {
                    rolling.tick(frame, time, job.margin)
                }
            }
            None => Decision::Waiting,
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
                s.is_driving()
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
        let (armed, driving, ride_mode, reading, diagnostics, min_v, max_v) =
            ctx.with_state(|s| {
                (
                    s.is_armed(),
                    s.is_driving(),
                    s.is_ride(),
                    s.reading,
                    s.diagnostics,
                    s.settings.min_v(),
                    s.settings.max_v(),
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
        let activity = if driving {
            leds::LedActivity::Driving {
                ride_mode,
                warning: warning_active,
            }
        } else if armed {
            leds::LedActivity::ArmedIdle {
                pad_left: reading.is_some_and(|r| r.adc[0] >= 1.5),
                pad_right: reading.is_some_and(|r| r.adc[1] >= 1.5),
            }
        } else {
            leds::LedActivity::Disarmed
        };
        let _ = self.leds.paint(leds::StatusLedSnapshot {
            activity,
            fault: match status.availability() {
                bms_guard::BmsAvailability::TimedOut => status.connection_lost(),
                bms_guard::BmsAvailability::Fresh(_) => status.warning_active(),
                bms_guard::BmsAvailability::Disabled | bms_guard::BmsAvailability::Grace => false,
            },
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
        let loaded = ctx.with_effects(|effects| config_store::load_or_calibrate(fw, effects));
        let _ = ctx.with_state_mut(|s| {
            if !s.is_driving() && !s.eeprom_persist.is_busy() && !s.eeprom_persist.has_pending() {
                let changed = s.settings != loaded.settings;
                s.settings = loaded.settings;
                s.sync_config_image();
                if changed {
                    s.generation = s.generation.wrapping_add(1);
                    s.config_revision = s.config_revision.wrapping_add(1);
                }
                s.saved_config_revision = match loaded.source {
                    settings::SettingsSource::Persisted => Some(s.config_revision),
                    settings::SettingsSource::Calibrated => None,
                };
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
        self.owns = ctx.with_state(Session::is_driving)?;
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
                    s.eeprom_persist.begin_pending(!s.is_driving())
                })
                .flatten();
            if let Some((saved_settings, saved_rev)) = pending {
                let stored =
                    ctx.with_effects(|effects| config_store::persist(fw, effects, saved_settings));
                let _ = ctx.with_state_mut(|s| {
                    s.eeprom_persist.finish((saved_settings, saved_rev), stored);
                    if stored {
                        s.saved_config_revision = Some(saved_rev);
                    }
                });
            }
        } else if let Some((warning_conditions, speed)) = ctx
            .with_state_mut(|s| {
                s.reading.map(|r| {
                    let bms = self.bms.refresh(fw.clock().now());
                    let current = r.phase_current();
                    let current_limit = fw.telemetry().drive_current_limit();
                    let duty: Ratio = Ratio::clamped(r.duty_ratio().as_ratio().abs());
                    let motor_temp: Temperature = r.motor_temp();
                    let fet_temp: Temperature = r.fet_temp();
                    (
                        feedback::WarningConditions {
                            contact: if s.is_driving() {
                                feedback::DriveContact::Driving {
                                    one_sided: r.frame.pads == Pads::One,
                                }
                            } else {
                                feedback::DriveContact::Idle
                            },
                            margin: r.margin,
                            duty,
                            motor_temp,
                            fet_temp,
                            battery_voltage: r.bus_voltage(),
                            min_voltage: Voltage::from_volts(s.settings.min_v()),
                            max_voltage: Voltage::from_volts(s.settings.max_v()),
                            current: Current::from_amps(current.as_amps()),
                            current_limit: Current::from_amps(current_limit.as_amps()),
                            bms: feedback::BmsWarningFlags {
                                high_voltage: bms.is_available() && bms.hv_alert(),
                                low_voltage: bms.is_available() && bms.lv_alert(),
                                over_temp: bms.is_available() && bms.over_temp(),
                            },
                        },
                        r.wheel_speed().as_meters_per_second(),
                    )
                })
            })
            .flatten()
        {
            let stamp = fw.clock().now();
            let warning = feedback::HapticFeedback::select_warning_full(
                &mut self.haptic,
                warning_conditions,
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
