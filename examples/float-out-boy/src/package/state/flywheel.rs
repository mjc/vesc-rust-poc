use super::{FloatOutBoyBeeperAlert, FloatOutBoyRunState};
use super::{FloatOutBoyMode, FloatOutBoyPackageState, LoopConfig};
use crate::config::FloatOutBoyFlywheelConfig;
use vescpkg_rs::{Angle, Ratio, VescSeconds};

const FLYWHEEL_COMMAND_ARMED: u8 = 0x80;
const FLYWHEEL_COMMAND_MASK: u8 = 0x7f;
const FLYWHEEL_RECALIBRATE: u8 = 2;
const FLYWHEEL_RELAX_ROLL: u8 = 4;

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) enum FloatOutBoyFlywheelOffsets {
    #[default]
    Uncalibrated,
    Calibrated {
        pitch: Angle,
        roll: Angle,
    },
}

impl FloatOutBoyFlywheelOffsets {
    const fn calibrated(pitch: Angle, roll: Angle) -> Self {
        Self::Calibrated { pitch, roll }
    }

    const fn is_calibrated(self) -> bool {
        match self {
            Self::Uncalibrated => false,
            Self::Calibrated { .. } => true,
        }
    }

    fn apply(self, mode: FloatOutBoyMode, pitch: Angle, roll: Angle) -> (Angle, Angle) {
        if mode != FloatOutBoyMode::Flywheel {
            return (pitch, roll);
        }
        let Self::Calibrated {
            pitch: pitch_offset,
            roll: roll_offset,
        } = self
        else {
            return (pitch, roll);
        };

        let pitch = pitch_offset - pitch;
        let roll = roll - roll_offset;
        let roll = if roll < Angle::from_degrees(-200.0) {
            roll + Angle::from_degrees(360.0)
        } else if roll > Angle::from_degrees(200.0) {
            roll - Angle::from_degrees(360.0)
        } else {
            roll
        };
        (pitch, roll)
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum FloatOutBoyFlywheelPhase {
    #[default]
    Inactive,
    Active {
        config: FloatOutBoyFlywheelConfig,
        abort: FlywheelAbort,
    },
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum FlywheelAbort {
    #[default]
    Clear,
    Latched,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct FloatOutBoyFlywheelRuntime {
    offsets: FloatOutBoyFlywheelOffsets,
    phase: FloatOutBoyFlywheelPhase,
}

impl FloatOutBoyFlywheelRuntime {
    pub(super) fn latch_abort(&mut self, abort: bool) {
        if abort && let FloatOutBoyFlywheelPhase::Active { abort, .. } = &mut self.phase {
            *abort = FlywheelAbort::Latched;
        }
    }

    pub(super) const fn should_stop(self, footpad_pressed: bool) -> bool {
        footpad_pressed
            || match self.phase {
                FloatOutBoyFlywheelPhase::Inactive => false,
                FloatOutBoyFlywheelPhase::Active { abort, .. } => match abort {
                    FlywheelAbort::Clear => false,
                    FlywheelAbort::Latched => true,
                },
            }
    }

    const fn config(self) -> Option<FloatOutBoyFlywheelConfig> {
        match self.phase {
            FloatOutBoyFlywheelPhase::Inactive => None,
            FloatOutBoyFlywheelPhase::Active { config, .. } => Some(config),
        }
    }

    pub(super) fn activate(&mut self, config: FloatOutBoyFlywheelConfig) {
        self.phase = FloatOutBoyFlywheelPhase::Active {
            config,
            abort: FlywheelAbort::Clear,
        };
    }

    fn deactivate(&mut self) {
        self.phase = FloatOutBoyFlywheelPhase::Inactive;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FlywheelRestoreAction {
    None,
    RestorePersistedConfig,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FlywheelCalibrationOutcome {
    Proceed,
    Rejected(FlywheelRestoreAction),
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct FloatOutBoyFlywheelStart {
    recalibrate: bool,
    config: FloatOutBoyFlywheelConfig,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum FloatOutBoyFlywheelRequest {
    Stop,
    Start(FloatOutBoyFlywheelStart),
}

impl FloatOutBoyFlywheelRequest {
    fn from_payload(payload: &[u8]) -> Option<Self> {
        let [
            command,
            kp,
            kp2,
            duty_angle,
            duty_threshold,
            _allow_abort,
            optional @ ..,
        ] = payload
        else {
            return None;
        };
        if command & FLYWHEEL_COMMAND_ARMED == 0 {
            return None;
        }

        let command = command & FLYWHEEL_COMMAND_MASK;
        if command == 0 {
            return Some(Self::Stop);
        }

        let duty_speed_half_deg_s = optional
            .first()
            .copied()
            .filter(|speed| (2..100).contains(speed))
            .unwrap_or(10);
        Some(Self::Start(FloatOutBoyFlywheelStart {
            recalibrate: command == FLYWHEEL_RECALIBRATE,
            config: FloatOutBoyFlywheelConfig {
                kp_raw: *kp,
                kp2_raw: *kp2,
                duty_angle_raw: *duty_angle,
                duty_threshold_raw: *duty_threshold,
                duty_speed_half_deg_s,
                relaxed_roll: command & FLYWHEEL_RELAX_ROLL != 0,
            },
        }))
    }

    fn apply_to(self, state: &mut FloatOutBoyPackageState) -> FlywheelRestoreAction {
        let ride_state = state.all_data_payloads.ride_state();
        let request_allowed = match ride_state.mode() {
            FloatOutBoyMode::Normal => ride_state.run_state() == FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Flywheel => true,
            FloatOutBoyMode::HandTest => false,
        };
        if !request_allowed {
            return FlywheelRestoreAction::None;
        }

        match self {
            Self::Stop => {
                state.prepare_flywheel_restore();
                FlywheelRestoreAction::RestorePersistedConfig
            }
            Self::Start(start) => state.start_flywheel(start),
        }
    }
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn prepare_flywheel_command(
        &mut self,
        payload: &[u8],
    ) -> Option<super::PreparedConfigRestore> {
        let request = FloatOutBoyFlywheelRequest::from_payload(payload)?;
        if self.config_eeprom_operation_in_progress() {
            return None;
        }
        match request.apply_to(self) {
            FlywheelRestoreAction::RestorePersistedConfig => {
                let token = self.begin_config_eeprom_read()?;
                Some(super::PreparedConfigRestore::Read(token))
            }
            FlywheelRestoreAction::None => Some(super::PreparedConfigRestore::AcceptedWithoutRead),
        }
    }

    fn accept_flywheel_calibration(&mut self, recalibrate: bool) -> FlywheelCalibrationOutcome {
        if !self.flywheel.offsets.is_calibrated() || recalibrate {
            let pitch = self.all_data_payloads.pitch();
            if pitch.abs() < Angle::from_degrees(70.0) {
                if self.flywheel.config().is_some() {
                    self.prepare_flywheel_restore();
                    return FlywheelCalibrationOutcome::Rejected(
                        FlywheelRestoreAction::RestorePersistedConfig,
                    );
                }
                let ride_state = self
                    .all_data_payloads
                    .ride_state()
                    .with_mode(FloatOutBoyMode::Normal)
                    .with_run_state(FloatOutBoyRunState::Ready)
                    .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::None);
                self.all_data_payloads.set_ride_state(ride_state);
                return FlywheelCalibrationOutcome::Rejected(FlywheelRestoreAction::None);
            }
            self.flywheel.offsets =
                FloatOutBoyFlywheelOffsets::calibrated(pitch, self.all_data_payloads.roll());
            self.alert_beeper(FloatOutBoyBeeperAlert::Long(1));
        } else {
            self.alert_beeper(FloatOutBoyBeeperAlert::Short(3));
        }
        FlywheelCalibrationOutcome::Proceed
    }

    fn start_flywheel(&mut self, start: FloatOutBoyFlywheelStart) -> FlywheelRestoreAction {
        self.set_ride_mode(FloatOutBoyMode::Flywheel);
        match self.accept_flywheel_calibration(start.recalibrate) {
            FlywheelCalibrationOutcome::Proceed => {}
            FlywheelCalibrationOutcome::Rejected(restore) => return restore,
        }
        self.serialized_config
            .editor()
            .apply_flywheel_overrides(start.config);
        self.reconfigure_active_config();
        self.flywheel.activate(start.config);
        FlywheelRestoreAction::None
    }

    pub(super) fn prepare_flywheel_restore(&mut self) {
        self.force_beeper_on();
        let ride_state = self
            .all_data_payloads
            .ride_state()
            .with_mode(FloatOutBoyMode::Normal)
            .with_run_state(FloatOutBoyRunState::Ready)
            .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::None);
        self.all_data_payloads.set_ride_state(ride_state);
        self.flywheel.deactivate();
    }

    pub(super) fn runtime_duty_pushback_threshold(&self) -> Ratio {
        self.flywheel.config().map_or_else(
            || self.serialized_config.duty_pushback_threshold(),
            FloatOutBoyFlywheelConfig::duty_threshold,
        )
    }

    pub(super) fn runtime_duty_pushback_angle(&self) -> Angle {
        self.flywheel.config().map_or_else(
            || self.serialized_config.duty_pushback_angle(),
            FloatOutBoyFlywheelConfig::duty_angle,
        )
    }

    #[cfg(test)]
    pub(super) fn runtime_duty_pushback_step(&self) -> Angle {
        self.runtime_duty_pushback_step_elapsed(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD)
    }

    pub(super) fn runtime_duty_pushback_step_elapsed(&self, elapsed: VescSeconds) -> Angle {
        let speed = self.flywheel.config().map_or_else(
            || self.serialized_config.duty_pushback_speed(),
            FloatOutBoyFlywheelConfig::duty_speed,
        );
        vescpkg_rs::angle_step(speed, elapsed)
    }

    #[cfg(test)]
    pub(super) fn runtime_tiltback_return_step(&self) -> Angle {
        self.runtime_tiltback_return_step_elapsed(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD)
    }

    pub(super) fn runtime_tiltback_return_step_elapsed(&self, elapsed: VescSeconds) -> Angle {
        let speed = self.flywheel.config().map_or_else(
            || self.serialized_config.tiltback_return_speed(),
            FloatOutBoyFlywheelConfig::duty_speed,
        );
        vescpkg_rs::angle_step(speed, elapsed)
    }

    pub(super) fn runtime_balance_loop_config(&self) -> LoopConfig {
        let mut config = self.serialized_config.balance_loop_config();
        if let Some(flywheel) = self.flywheel.config() {
            config.kp = flywheel.kp();
            config.kp2 = flywheel.kp2();
        }
        config
    }

    pub(super) fn flywheel_attitude(
        &self,
        mode: FloatOutBoyMode,
        pitch: Angle,
        roll: Angle,
    ) -> (Angle, Angle) {
        self.flywheel.offsets.apply(mode, pitch, roll)
    }
}
