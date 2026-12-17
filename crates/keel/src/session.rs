use crate::control::{
    ActiveJob, ArmedMode, AuthorizedCurrent, ControlState, IdleStage, JobAccess, Motion,
    OutputFailed,
};
use crate::sample_handoff::SampleDelivery;
use crate::{
    Angle, Current, Ratio, Rpm, SignedRatio, Speed, SystemInstant, Temperature, TickDuration,
    VescSeconds, Voltage, config_store, sample_handoff::SampleHandoff, settings, timing, trace,
};
use keel_core::lifecycle::{BrakeMargin, Decision, Frame, Protection, RollingLimit, Stop};
use vescpkg_rs::MotorCurrent;
#[cfg(test)]
use vescpkg_rs::PackageStartError;

/// One complete callback observation shared by control, warnings and recording.
#[derive(Clone, Copy)]
pub(crate) struct Reading {
    pub(crate) frame: Frame,
    pub(crate) adc: [Voltage; 2],
    pub(crate) volts: Voltage,
    pub(crate) erpm: Rpm,
    pub(crate) margin: Ratio,
    pub(crate) brake_margin: BrakeMargin,
    pub(crate) duty: SignedRatio,
    pub(crate) motor_temp: Temperature,
    pub(crate) fet_temp: Temperature,
    pub(crate) drive_current_limit: Current,
    pub(crate) firmware_fault: vescpkg_rs::FirmwareFault,
    pub(crate) config_generation: u32,
}

/// The IMU callback and panel only share snapshots and output ownership.
/// The worker owns the footpad engagement sequence.
#[derive(Default)]
pub struct Session {
    pub(crate) attitude: vescpkg_rs::CentripetalAttitude,
    pub(crate) trace: trace::Trace,
    pub(crate) timing: timing::Timing,
    pub(crate) sample_handoff: SampleHandoff<Reading>,
    pub(crate) generation: u32,
    pub(crate) config_revision: u32,
    pub(crate) saved_config_revision: Option<u32>,
    pub(crate) control: ControlState,
    pub(crate) settings: settings::KeelSettings,
    pub(crate) vesc_tool_config: config_store::VescToolConfigBytes,
    pub(crate) max_work: VescSeconds,
    pub(crate) predicted: Current,
    pub(crate) processed: u32,
    pub(crate) diagnostics: Diagnostics,
    pub(crate) transient_timing_faults: u8,
    pub(crate) late_timing_faults: u8,
    pub(crate) eeprom_persist: vescpkg_rs::DeferredPersistence<(settings::KeelSettings, u32)>,
    pub(crate) observed_hz: u32,
    pub(crate) active_fault_code: vescpkg_rs::FirmwareFaultWireCode,
    pub(crate) fault_events: u32,
    pub(crate) plot_enabled: bool,
    pub(crate) lcm_name: [u8; 20],
    pub(crate) bms_sample: Option<vescpkg_rs::BmsSample>,
    pub(crate) bms_brake_inhibited: bool,
    pub(crate) last_limit: Option<RollingLimit>,
    pub(crate) last_motion: Option<SystemInstant>,
    pub(crate) imu_signal: Option<vescpkg_rs::FallibleArc<vescpkg_rs::FirmwareSemaphore>>,
}

pub(crate) type ConfigPersistenceStatus = keel_protocol::PersistenceState;

pub(crate) struct PendingConfigWrite {
    settings: settings::KeelSettings,
    revision: u32,
    token: vescpkg_rs::WriteToken,
}

impl PendingConfigWrite {
    pub(crate) const fn settings(&self) -> settings::KeelSettings {
        self.settings
    }
}

#[derive(Clone, Copy, Default)]
pub(crate) struct Diagnostics {
    pub(crate) speed: Speed,
    pub(crate) equilibrium: Current,
    pub(crate) attitude: Current,
    pub(crate) pushback: Angle,
    pub(crate) pitch_target: Option<Angle>,
    pub(crate) margin: Ratio,
    pub(crate) duty: SignedRatio,
    pub(crate) motor_temp: Temperature,
    pub(crate) fet_temp: Temperature,
    pub(crate) grade: f32,
}

#[derive(Clone, Copy)]
pub(crate) struct CommandSnapshot {
    pub(crate) time: SystemInstant,
    pub(crate) issued: Current,
    pub(crate) pitch_target: trace::TraceTarget,
}

pub(crate) trait Output {
    fn apply(&self, current: AuthorizedCurrent) -> Result<(), OutputFailed>;
    fn brake(&self, current: crate::braking::AuthorizedBrake) -> Result<(), OutputFailed>;
    fn park_zero_duty(
        &self,
        duty: crate::braking::AuthorizedParkingDuty,
    ) -> Result<(), OutputFailed>;
    fn release(&self);
}

impl Output for vescpkg_rs::FirmwareMotorOutput {
    fn apply(&self, current: AuthorizedCurrent) -> Result<(), OutputFailed> {
        self.set_current(MotorCurrent::new(current.current()))
            .map_err(|_| OutputFailed)?;
        self.reset_timeout();
        Ok(())
    }
    fn brake(&self, current: crate::braking::AuthorizedBrake) -> Result<(), OutputFailed> {
        self.set_brake_current(current.current())
            .map_err(|_| OutputFailed)?;
        self.reset_timeout();
        Ok(())
    }
    fn park_zero_duty(
        &self,
        _duty: crate::braking::AuthorizedParkingDuty,
    ) -> Result<(), OutputFailed> {
        self.set_duty_cycle(vescpkg_rs::DutyCycle::new(vescpkg_rs::SignedRatio::ZERO));
        self.reset_timeout();
        Ok(())
    }
    fn release(&self) {
        self.release_motor();
    }
}

impl Session {
    pub(crate) const fn reading(&self) -> Option<Reading> {
        self.sample_handoff.latest()
    }

    #[cfg(test)]
    pub(crate) fn reading_mut(&mut self) -> Option<&mut Reading> {
        self.sample_handoff.latest_mut()
    }

    pub(crate) const fn sample_count(&self) -> u32 {
        self.sample_handoff.sequence()
    }

    #[cfg(test)]
    pub(crate) fn set_sample_count_for_test(&mut self, count: u32) {
        self.sample_handoff.set_sequence_for_test(count);
    }

    pub(crate) fn sample_after(&self, consumed: u32) -> Option<SampleDelivery<Reading>> {
        self.sample_handoff.latest_after(consumed)
    }

    pub(crate) const fn has_pending_sample(&self, consumed: u32) -> bool {
        self.sample_handoff.has_pending(consumed)
    }

    pub(crate) const fn is_armed(&self) -> bool {
        self.control.mode().is_some()
    }

    #[cfg(test)]
    pub(crate) const fn is_driving(&self) -> bool {
        self.control.command().is_some()
    }

    pub(crate) fn mode_code(&self) -> u8 {
        self.control.mode().map_or(0, ArmedMode::mode_code)
    }

    pub(crate) const fn armed_mode(&self) -> Option<ArmedMode> {
        self.control.mode()
    }

    pub(crate) fn apply_settings(
        &mut self,
        next: settings::KeelSettings,
    ) -> Result<(), settings::ConfigApplyError> {
        match &mut self.control {
            ControlState::Driving { .. } | ControlState::Braking { .. } => {
                return Err(settings::ConfigApplyError::Driving);
            }
            ControlState::Disarmed { challenge } => *challenge = None,
            ControlState::ArmedIdle { .. } => {}
        }
        self.settings = next;
        self.sync_config_image();
        self.generation = self.generation.wrapping_add(1);
        self.config_revision = self.config_revision.wrapping_add(1);
        self.eeprom_persist
            .request((self.settings, self.config_revision));
        Ok(())
    }
    pub(crate) fn apply_loaded_settings(&mut self, loaded: settings::LoadedSettings) {
        let (ControlState::Disarmed { .. } | ControlState::ArmedIdle { .. }) = self.control else {
            return;
        };
        if self.eeprom_persist.is_busy() || self.eeprom_persist.has_pending() {
            return;
        }
        if self.settings != loaded.settings {
            self.generation = self.generation.wrapping_add(1);
            self.config_revision = self.config_revision.wrapping_add(1);
        }
        self.settings = loaded.settings;
        self.sync_config_image();
        self.saved_config_revision = match loaded.source {
            settings::SettingsSource::Persisted => Some(self.config_revision),
            settings::SettingsSource::Calibrated => None,
        };
    }

    pub(crate) fn record_worker_metrics(
        &mut self,
        observed_hz: u32,
        active_fault: vescpkg_rs::FirmwareFaultWireCode,
        fault_events: u32,
    ) {
        self.observed_hz = observed_hz;
        self.active_fault_code = self.reading().map_or(active_fault, |reading| {
            reading.firmware_fault.active_and_wire_code().1
        });
        self.fault_events = fault_events;
    }

    pub(crate) fn begin_config_save(&mut self) -> Option<PendingConfigWrite> {
        self.eeprom_persist.retry_failed();
        match self.eeprom_persist.begin_pending() {
            vescpkg_rs::BeginWrite::Started {
                value: (settings, revision),
                token,
            } => Some(PendingConfigWrite {
                settings,
                revision,
                token,
            }),
            vescpkg_rs::BeginWrite::Blocked(_) => None,
        }
    }

    pub(crate) fn finish_config_save(
        &mut self,
        write: PendingConfigWrite,
        outcome: vescpkg_rs::WriteOutcome,
    ) {
        if self.eeprom_persist.finish(write.token, outcome).is_ok()
            && outcome == vescpkg_rs::WriteOutcome::Stored
        {
            self.saved_config_revision = Some(write.revision);
        }
    }

    pub(crate) fn publish_imu_sample(
        &mut self,
        reading: Reading,
        now: SystemInstant,
        motor: &impl Output,
        snapshot: Option<CommandSnapshot>,
    ) {
        if self.generation != reading.config_generation {
            return;
        }
        self.publish_at_with_snapshot(reading, now, motor, snapshot);
    }

    pub(crate) fn install_imu_signal(
        &mut self,
        signal: vescpkg_rs::FallibleArc<vescpkg_rs::FirmwareSemaphore>,
    ) {
        self.imu_signal = Some(signal);
    }

    pub(crate) fn record_bms_sample(&mut self, sample: vescpkg_rs::BmsSample) {
        self.bms_sample = Some(sample);
    }

    pub(crate) fn config_persistence_status(&self) -> ConfigPersistenceStatus {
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
    pub(crate) fn boot_in_place() -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible>
    {
        vescpkg_rs::init_in_place!(Session {
            attitude: vescpkg_rs::CentripetalAttitude::default(),
            trace: trace::Trace::default(),
            timing: timing::Timing::default(),
            sample_handoff: SampleHandoff::default(),
            generation: 0,
            config_revision: 0,
            saved_config_revision: None,
            control: ControlState::waiting(ArmedMode::Ride),
            settings: settings::KeelSettings::DEFAULT,
            vesc_tool_config: config_store::VescToolConfigBytes(
                config_store::encode_vesc_tool_config(settings::KeelSettings::DEFAULT),
            ),
            max_work: VescSeconds::ZERO,
            predicted: Current::ZERO,
            processed: 0,
            diagnostics: Diagnostics::default(),
            transient_timing_faults: 0,
            late_timing_faults: 0,
            eeprom_persist: vescpkg_rs::DeferredPersistence::default(),
            observed_hz: 0,
            active_fault_code: vescpkg_rs::FirmwareFaultWireCode::from_wire_code(0),
            fault_events: 0,
            plot_enabled: false,
            lcm_name: [0; 20],
            bms_sample: None,
            bms_brake_inhibited: false,
            last_limit: None,
            last_motion: None,
            imu_signal: None,
        })
    }

    #[cfg(test)]
    pub(crate) fn new() -> Result<Self, PackageStartError> {
        Self::new_with(settings::KeelSettings::DEFAULT, None)
    }

    #[cfg(test)]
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

    pub(crate) fn sync_config_image(&mut self) {
        self.vesc_tool_config =
            config_store::VescToolConfigBytes(config_store::encode_vesc_tool_config(self.settings));
    }

    pub(crate) fn lifecycle_stop(&mut self, reason: Stop, motor: &impl Output) {
        if let Stop::Limit(limit) = reason
            && self.control.has_live_output()
        {
            self.last_limit = Some(limit);
        }
        let stage = IdleStage::Stopped(reason);
        let mode = match self.control {
            ControlState::Disarmed { .. } => return,
            ControlState::ArmedIdle { mode, .. } => mode,
            ControlState::Driving { mode, .. } | ControlState::Braking { mode, .. } => {
                motor.release();
                mode
            }
        };
        self.trace.freeze(Some(match reason {
            Stop::Limit(limit) => crate::trace::limit_reason(limit),
            Stop::Timing => keel_protocol::StopReason::Timing,
            Stop::Sensor => keel_protocol::StopReason::Sensor,
            Stop::Contact => keel_protocol::StopReason::Contact,
            Stop::Attitude => keel_protocol::StopReason::Attitude,
            Stop::Speed => keel_protocol::StopReason::Speed,
        }));
        self.reset_active_state(ControlState::ArmedIdle { mode, stage });
    }

    pub(super) fn reset_active_state(&mut self, next: ControlState) {
        self.trace.close_rundown();
        self.generation = self.generation.wrapping_add(1);
        self.control = next;
        if let ControlState::ArmedIdle {
            stage: IdleStage::Waiting,
            ..
        } = next
        {
            self.last_limit = None;
        }
        self.last_motion = None;
        self.transient_timing_faults = 0;
        self.late_timing_faults = 0;
        self.diagnostics.equilibrium = Current::ZERO;
        self.diagnostics.attitude = Current::ZERO;
        self.diagnostics.pushback = Angle::ZERO;
        self.diagnostics.pitch_target = None;
        self.diagnostics.grade = 0.;
        self.diagnostics.margin = Ratio::ZERO;
    }

    pub(crate) fn stop(&mut self, motor: &impl Output) {
        match self.control {
            ControlState::Driving { .. } | ControlState::Braking { .. } => {
                motor.release();
                self.trace.freeze(Some(keel_protocol::StopReason::None));
            }
            ControlState::ArmedIdle { .. } => {
                self.trace.freeze(Some(keel_protocol::StopReason::None));
            }
            ControlState::Disarmed { .. } => {}
        }
        self.reset_active_state(ControlState::default());
    }

    pub(crate) fn watchdog_at(&mut self, time: SystemInstant, motor: &impl Output) {
        let reading = self.reading();
        let (limit, command) = match self.control {
            ControlState::Disarmed { .. } => return,
            // Boot starts in Waiting. The worker and panel can poll before
            // the first IMU publication, which itself runs this check.
            ControlState::ArmedIdle {
                stage: IdleStage::Waiting,
                ..
            } if reading.is_none() => return,
            ControlState::ArmedIdle { .. } => (TickDuration::from_ticks(30), None),
            ControlState::Driving { command, .. } => {
                (TickDuration::from_ticks(100), Some(command.time))
            }
            ControlState::Braking { brake, .. } => {
                (TickDuration::from_ticks(30), Some(brake.refreshed))
            }
        };
        self.timing.stop = if reading
            .is_none_or(|sample| time.wrapping_duration_since(sample.frame.acquired) > limit)
        {
            timing::Cause::Acquisition
        } else if command.is_some_and(|cmd| time.wrapping_duration_since(cmd) > limit) {
            timing::Cause::Command
        } else {
            return;
        };
        self.lifecycle_stop(Stop::Timing, motor);
    }

    #[cfg(test)]
    pub(crate) fn publish(&mut self, reading: Reading, time: SystemInstant, motor: &impl Output) {
        self.publish_at(reading, time, motor);
    }

    #[cfg(test)]
    pub(crate) fn publish_at(
        &mut self,
        reading: Reading,
        time: SystemInstant,
        motor: &impl Output,
    ) {
        self.publish_at_with_snapshot(reading, time, motor, self.command_snapshot());
    }

    pub(crate) fn command_snapshot(&self) -> Option<CommandSnapshot> {
        match self.control {
            ControlState::Driving { mode, command } => Some(CommandSnapshot {
                time: command.time,
                issued: command.issued,
                pitch_target: if mode == ArmedMode::Ride {
                    self.diagnostics
                        .pitch_target
                        .map_or(trace::TraceTarget::Absent, trace::TraceTarget::Pitch)
                } else {
                    trace::TraceTarget::Absent
                },
            }),
            ControlState::Braking { brake, .. } => Some(CommandSnapshot {
                time: brake.refreshed,
                issued: Current::ZERO,
                pitch_target: brake.output().trace_target(),
            }),
            ControlState::Disarmed { .. } | ControlState::ArmedIdle { .. } => None,
        }
    }

    pub(crate) fn publish_at_with_snapshot(
        &mut self,
        reading: Reading,
        time: SystemInstant,
        motor: &impl Output,
        snapshot: Option<CommandSnapshot>,
    ) {
        if reading.config_generation != self.generation {
            return;
        }
        // Capture the command in force at acquisition. Release takes priority
        // over writing the terminal sample, including a one-zone contact loss.
        let recording = !self.trace.frozen();
        let previous = snapshot.map(|cmd| (cmd.time, cmd.issued));
        self.watchdog_at(time, motor);
        let target = snapshot.map_or(trace::TraceTarget::Absent, |cmd| cmd.pitch_target);
        if self.control.has_live_output()
            && self.control.mode() == Some(ArmedMode::Ride)
            && reading.erpm.abs() > crate::braking::MOVING_ERPM
        {
            self.last_motion = Some(reading.frame.acquired);
        }
        if let Some(last) = self.reading() {
            self.timing.acquire(last.frame.acquired, &reading.frame);
        }
        self.sample_handoff.publish(reading);
        let rejection = match self.control {
            ControlState::Disarmed { .. } => None,
            ControlState::ArmedIdle { .. } => reading.reject(Motion::Idle),
            ControlState::Driving { .. } => reading.reject(Motion::Driving),
            ControlState::Braking { brake, .. } => reading
                .reject(Motion::Idle)
                .or_else(|| brake.authorize(&reading, &self.settings, time).err()),
        };
        if let Some(reason) = rejection {
            self.lifecycle_stop(reason, motor);
        }
        if recording {
            self.trace.record_with_reference(&reading, previous, target);
        }
        if let Some(sem) = &self.imu_signal {
            sem.signal();
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn finish(
        &mut self,
        job: &Job,
        result: Decision,
        time: SystemInstant,
        elapsed: VescSeconds,
        diagnostics: Diagnostics,
        motor: &impl Output,
    ) {
        if elapsed > self.max_work {
            self.max_work = elapsed;
        }
        let age = time.wrapping_duration_since(job.frame.acquired);
        self.timing.finish(age, job.count != self.sample_count());
        if job.generation != self.generation {
            return;
        }
        self.watchdog_at(time, motor);
        // The worker released the state lock to solve. Only a result from the
        // still-current armed session may proceed to motor authorization.
        let active = match self.job_access(job) {
            JobAccess::Preview => {
                self.predicted = result.preview_current();
                self.processed = self.processed.wrapping_add(1);
                return;
            }
            JobAccess::Active(active) => active,
            JobAccess::Obsolete => return,
        };
        match self.classify_completion(&active, age, job.frame.protection) {
            Completion::Current => {
                let clean = self.late_timing_faults == 0 && self.transient_timing_faults == 0;
                self.late_timing_faults = 0;
                self.diagnostics = diagnostics;
                if clean
                    && active.motion == Motion::Driving
                    && result == Decision::Stopped(Stop::Contact)
                {
                    self.start_rundown(active.mode, time, motor);
                } else {
                    self.apply_decision(&active, result, time, motor);
                }
            }
            Completion::TransientlyLateUnloaded => {
                self.diagnostics = diagnostics;
                self.apply_decision(&active, result, time, motor);
            }
            // A late proposal may be held back, but a decision that revokes
            // output must still release the previous command.
            Completion::TransientlyLateHold => match result {
                Decision::Request(_) => {}
                Decision::Waiting | Decision::Ready | Decision::Settling | Decision::Stopped(_) => {
                    self.apply_decision(&active, result, time, motor);
                }
            },
            Completion::Superseded => {
                self.timing.stop = timing::Cause::Superseded;
                self.lifecycle_stop(Stop::Timing, motor);
            }
            Completion::Late => {
                self.timing.stop = timing::Cause::Late;
                self.lifecycle_stop(Stop::Timing, motor);
            }
        }
    }

    fn classify_completion(
        &mut self,
        active: &ActiveJob<'_>,
        age: TickDuration,
        protection: Protection,
    ) -> Completion {
        let current = active.count() == self.sample_count();
        if !current {
            return Completion::Superseded;
        }
        if age <= TickDuration::from_ticks(15) {
            return Completion::Current;
        }
        if active.motion == Motion::Driving
            && age <= TickDuration::from_ticks(80)
            && self.late_timing_faults < 2
        {
            self.late_timing_faults = self.late_timing_faults.saturating_add(1);
            match protection {
                Protection::Unloaded => Completion::TransientlyLateUnloaded,
                Protection::Available(_) | Protection::Blocked(_) => {
                    Completion::TransientlyLateHold
                }
            }
        } else {
            Completion::Late
        }
    }

    fn apply_decision(
        &mut self,
        active: &ActiveJob<'_>,
        result: Decision,
        time: SystemInstant,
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
            Decision::Request(current) => {
                if active.motion == Motion::Idle && self.trace.frozen() {
                    self.trace.reset();
                    self.last_limit = None;
                }
                let current = match active.authorize(current) {
                    Ok(current) => current,
                    Err(reason) => return self.lifecycle_stop(reason, motor),
                };
                let Ok(command) = current.apply(motor, time) else {
                    motor.release();
                    return self.reset_active_state(ControlState::ArmedIdle {
                        mode,
                        stage: IdleStage::OutputFailed,
                    });
                };
                self.control = ControlState::Driving { mode, command };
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
    TransientlyLateHold,
    TransientlyLateUnloaded,
    Superseded,
    Late,
}

trait DecisionPreview {
    fn preview_current(self) -> Current;
}

impl DecisionPreview for Decision {
    fn preview_current(self) -> Current {
        match self {
            Self::Request(current) => current,
            Self::Waiting | Self::Ready | Self::Settling | Self::Stopped(_) => Current::ZERO,
        }
    }
}

pub(crate) struct Job {
    pub(crate) frame: Frame,
    pub(crate) generation: u32,
    pub(crate) count: u32,
    pub(crate) mode: Option<ArmedMode>,
    pub(crate) settings: settings::KeelSettings,
    pub(crate) margin: Ratio,
    pub(crate) speed: Speed,
    pub(crate) duty: SignedRatio,
    pub(crate) motor_temp: Temperature,
    pub(crate) fet_temp: Temperature,
}
