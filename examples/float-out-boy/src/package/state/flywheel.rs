use super::{FloatOutBoyBeeperAlert, FloatOutBoyRunState};
use super::{FloatOutBoyMode, FloatOutBoyPackageState, LoopConfig};
use crate::config::FloatOutBoyFlywheelConfig;
use vescpkg_rs::prelude::{AngleDegrees, Ratio, VescSeconds};

const FLYWHEEL_COMMAND_ARMED: u8 = 0x80;
const FLYWHEEL_COMMAND_MASK: u8 = 0x7f;
const FLYWHEEL_RECALIBRATE: u8 = 2;
const FLYWHEEL_RELAX_ROLL: u8 = 4;

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct FloatOutBoyFlywheelOffsets {
    pitch: AngleDegrees,
    roll: AngleDegrees,
}

impl FloatOutBoyFlywheelOffsets {
    fn calibrated(pitch: AngleDegrees, roll: AngleDegrees) -> Self {
        Self { pitch, roll }
    }

    fn needs_calibration(self) -> bool {
        self.pitch.is_zero()
    }

    fn apply(
        self,
        mode: FloatOutBoyMode,
        pitch: AngleDegrees,
        roll: AngleDegrees,
    ) -> (AngleDegrees, AngleDegrees) {
        if mode != FloatOutBoyMode::Flywheel {
            return (pitch, roll);
        }

        let pitch = self.pitch - pitch;
        let roll = roll - self.roll;
        let roll = if roll < AngleDegrees::from_degrees(-200.0) {
            roll + AngleDegrees::from_degrees(360.0)
        } else if roll > AngleDegrees::from_degrees(200.0) {
            roll - AngleDegrees::from_degrees(360.0)
        } else {
            roll
        };
        (pitch, roll)
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct FloatOutBoyFlywheelRuntime {
    offsets: FloatOutBoyFlywheelOffsets,
    config: Option<FloatOutBoyFlywheelConfig>,
    abort: bool,
}

impl FloatOutBoyFlywheelRuntime {
    pub(super) fn latch_abort(&mut self, abort: bool) {
        self.abort |= abort;
    }

    pub(super) const fn should_stop(self, footpad_pressed: bool) -> bool {
        self.abort || footpad_pressed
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
        if !matches!(
            ride_state.mode(),
            FloatOutBoyMode::Normal | FloatOutBoyMode::Flywheel
        ) || ride_state.run_state() != FloatOutBoyRunState::Ready
            && ride_state.mode() != FloatOutBoyMode::Flywheel
        {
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
    pub(in crate::package) fn prepare_flywheel_command(&mut self, payload: &[u8]) -> Option<bool> {
        let request = FloatOutBoyFlywheelRequest::from_payload(payload)?;
        if self.config_eeprom_operation_in_progress() {
            return None;
        }
        let restore = request.apply_to(self);
        if restore {
            let started = self.begin_config_eeprom_read();
            debug_assert!(started);
        }
        Some(restore)
    }

    fn accept_flywheel_calibration(&mut self, recalibrate: bool) -> Option<bool> {
        if self.flywheel.offsets.needs_calibration() || recalibrate {
            let pitch = AngleDegrees::from(self.all_data_payloads.pitch());
            if pitch.abs() < AngleDegrees::from_degrees(70.0) {
                if self.flywheel.config.is_some() {
                    self.prepare_flywheel_restore();
                    return Some(true);
                }
                self.set_ride_mode(FloatOutBoyMode::Normal);
                return Some(false);
            }
            self.flywheel.offsets = FloatOutBoyFlywheelOffsets::calibrated(
                pitch,
                AngleDegrees::from(self.all_data_payloads.roll()),
            );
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
        self.flywheel.config = Some(start.config);
        self.flywheel.abort = false;
        false
    }

    pub(super) fn prepare_flywheel_restore(&mut self) {
        self.force_beeper_on();
        let ride_state = self.all_data_payloads.ride_state();
        let was_flywheel_running = ride_state.mode() == FloatOutBoyMode::Flywheel
            && ride_state.run_state() == crate::protocol::FloatOutBoyRunState::Running;
        let stopped = if ride_state.mode() == FloatOutBoyMode::Flywheel {
            ride_state
                .with_mode(FloatOutBoyMode::Normal)
                .with_run_state(crate::protocol::FloatOutBoyRunState::Ready)
                .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::None)
        } else {
            ride_state.with_mode(FloatOutBoyMode::Normal)
        };
        self.all_data_payloads.set_ride_state(stopped);
        if was_flywheel_running {
            self.trigger_data_recorder(false);
        }
        self.flywheel.config = None;
        self.flywheel.abort = false;
    }

    pub(super) fn runtime_duty_pushback_threshold(&self) -> Ratio {
        self.flywheel.config.map_or_else(
            || self.serialized_config.duty_pushback_threshold(),
            FloatOutBoyFlywheelConfig::duty_threshold,
        )
    }

    pub(super) fn runtime_duty_pushback_angle(&self) -> AngleDegrees {
        self.flywheel.config.map_or_else(
            || self.serialized_config.duty_pushback_angle(),
            FloatOutBoyFlywheelConfig::duty_angle,
        )
    }

    #[cfg(test)]
    pub(super) fn runtime_duty_pushback_step(&self) -> AngleDegrees {
        self.runtime_duty_pushback_step_elapsed(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD)
    }

    pub(super) fn runtime_duty_pushback_step_elapsed(&self, elapsed: VescSeconds) -> AngleDegrees {
        let speed = self.flywheel.config.map_or_else(
            || self.serialized_config.duty_pushback_speed(),
            FloatOutBoyFlywheelConfig::duty_speed,
        );
        vescpkg_rs::angle_step(speed, elapsed)
    }

    #[cfg(test)]
    pub(super) fn runtime_tiltback_return_step(&self) -> AngleDegrees {
        self.runtime_tiltback_return_step_elapsed(crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD)
    }

    pub(super) fn runtime_tiltback_return_step_elapsed(
        &self,
        elapsed: VescSeconds,
    ) -> AngleDegrees {
        let speed = self.flywheel.config.map_or_else(
            || self.serialized_config.tiltback_return_speed(),
            FloatOutBoyFlywheelConfig::duty_speed,
        );
        vescpkg_rs::angle_step(speed, elapsed)
    }

    pub(super) fn runtime_balance_loop_config(&self) -> LoopConfig {
        let mut config = self.serialized_config.balance_loop_config();
        if let Some(flywheel) = self.flywheel.config {
            config.kp = flywheel.kp();
            config.kp2 = flywheel.kp2();
        }
        config
    }

    pub(super) fn flywheel_attitude(
        &self,
        mode: FloatOutBoyMode,
        pitch: AngleDegrees,
        roll: AngleDegrees,
    ) -> (AngleDegrees, AngleDegrees) {
        self.flywheel.offsets.apply(mode, pitch, roll)
    }
}
