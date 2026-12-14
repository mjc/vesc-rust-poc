use super::{FloatOutBoyBeeperAlert, FloatOutBoyRunState};
use super::{FloatOutBoyMode, FloatOutBoyPackageState, LoopConfig};
use crate::config::FloatOutBoyFlywheelConfig;
use vescpkg_rs::prelude::{Angle, Ratio, VescSeconds};

const FLYWHEEL_COMMAND_ARMED: u8 = 0x80;
const FLYWHEEL_COMMAND_MASK: u8 = 0x7f;
const FLYWHEEL_RECALIBRATE: u8 = 2;
const FLYWHEEL_RELAX_ROLL: u8 = 4;

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct FloatOutBoyFlywheelOffsets {
    pitch: Angle,
    roll: Angle,
}

impl FloatOutBoyFlywheelOffsets {
    fn calibrated(pitch: Angle, roll: Angle) -> Self {
        Self { pitch, roll }
    }

    fn needs_calibration(self) -> bool {
        self.pitch.is_zero()
    }

    fn apply(self, mode: FloatOutBoyMode, pitch: Angle, roll: Angle) -> (Angle, Angle) {
        if mode != FloatOutBoyMode::Flywheel {
            return (pitch, roll);
        }

        let pitch = self.pitch - pitch;
        let roll = roll - self.roll;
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

#[derive(Debug, Clone, Copy, PartialEq)]
enum FloatOutBoyFlywheelPhase {
    Inactive {
        offsets: FloatOutBoyFlywheelOffsets,
    },
    Active {
        offsets: FloatOutBoyFlywheelOffsets,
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

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct FloatOutBoyFlywheelRuntime {
    phase: FloatOutBoyFlywheelPhase,
}

impl Default for FloatOutBoyFlywheelRuntime {
    fn default() -> Self {
        Self {
            phase: FloatOutBoyFlywheelPhase::Inactive {
                offsets: FloatOutBoyFlywheelOffsets::default(),
            },
        }
    }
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
                FloatOutBoyFlywheelPhase::Inactive { .. } => false,
                FloatOutBoyFlywheelPhase::Active { abort, .. } => match abort {
                    FlywheelAbort::Clear => false,
                    FlywheelAbort::Latched => true,
                },
            }
    }

    fn offsets(self) -> FloatOutBoyFlywheelOffsets {
        match self.phase {
            FloatOutBoyFlywheelPhase::Inactive { offsets }
            | FloatOutBoyFlywheelPhase::Active { offsets, .. } => offsets,
        }
    }

    fn config(self) -> Option<FloatOutBoyFlywheelConfig> {
        match self.phase {
            FloatOutBoyFlywheelPhase::Inactive { .. } => None,
            FloatOutBoyFlywheelPhase::Active { config, .. } => Some(config),
        }
    }

    pub(super) fn activate(&mut self, config: FloatOutBoyFlywheelConfig) {
        self.phase = FloatOutBoyFlywheelPhase::Active {
            offsets: self.offsets(),
            config,
            abort: FlywheelAbort::Clear,
        };
    }

    fn deactivate(&mut self) {
        self.phase = FloatOutBoyFlywheelPhase::Inactive {
            offsets: self.offsets(),
        };
    }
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

    fn apply_to(self, state: &mut FloatOutBoyPackageState) -> bool {
        let ride_state = state.all_data_payloads.ride_state();
        let request_allowed = match ride_state.mode() {
            FloatOutBoyMode::Normal => ride_state.run_state() == FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Flywheel => true,
            FloatOutBoyMode::HandTest => false,
        };
        if !request_allowed {
            return false;
        }

        match self {
            Self::Stop => {
                state.prepare_flywheel_restore();
                true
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
        let restore = request.apply_to(self);
        if restore {
            let token = self.begin_config_eeprom_read()?;
            Some(super::PreparedConfigRestore::Read(token))
        } else {
            Some(super::PreparedConfigRestore::AcceptedWithoutRead)
        }
    }

    fn accept_flywheel_calibration(&mut self, recalibrate: bool) -> Option<bool> {
        if self.flywheel.offsets().needs_calibration() || recalibrate {
            let pitch = self.all_data_payloads.pitch();
            if pitch.abs() < Angle::from_degrees(70.0) {
                if self.flywheel.config().is_some() {
                    self.prepare_flywheel_restore();
                    return Some(true);
                }
                let ride_state = self
                    .all_data_payloads
                    .ride_state()
                    .with_mode(FloatOutBoyMode::Normal)
                    .with_run_state(FloatOutBoyRunState::Ready)
                    .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::None);
                self.all_data_payloads.set_ride_state(ride_state);
                return Some(false);
            }
            self.flywheel.phase = match self.flywheel.phase {
                FloatOutBoyFlywheelPhase::Inactive { .. } => FloatOutBoyFlywheelPhase::Inactive {
                    offsets: FloatOutBoyFlywheelOffsets::calibrated(
                        pitch,
                        self.all_data_payloads.roll(),
                    ),
                },
                FloatOutBoyFlywheelPhase::Active { config, abort, .. } => {
                    FloatOutBoyFlywheelPhase::Active {
                        offsets: FloatOutBoyFlywheelOffsets::calibrated(
                            pitch,
                            self.all_data_payloads.roll(),
                        ),
                        config,
                        abort,
                    }
                }
            };
            self.alert_beeper(FloatOutBoyBeeperAlert::Long(1));
        } else {
            self.alert_beeper(FloatOutBoyBeeperAlert::Short(3));
        }
        None
    }

    fn start_flywheel(&mut self, start: FloatOutBoyFlywheelStart) -> bool {
        self.set_ride_mode(FloatOutBoyMode::Flywheel);
        if let Some(restore) = self.accept_flywheel_calibration(start.recalibrate) {
            return restore;
        }
        self.serialized_config
            .editor()
            .apply_flywheel_overrides(start.config);
        self.reconfigure_active_config();
        self.flywheel.activate(start.config);
        false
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
        self.flywheel.offsets().apply(mode, pitch, roll)
    }
}
