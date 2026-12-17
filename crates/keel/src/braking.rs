//! A moving dismount can request a bounded rundown. A protection trip
//! never enters this state, and a released brake cannot restart itself.
use crate::{
    ArmedMode, ControlState, Current, Output, Pads, Protection, Reading, Session, Speed,
    SystemInstant, TickDuration, control::IdleStage, settings::KeelSettings, timing,
};
use keel_core::lifecycle::{BrakeMargin, RollingLimit, Stop};

// PintV Refloat idle brake magnitude.
const BRAKE: Current = Current::from_amps(6.);
const _: () = assert!(BRAKE.as_amps().to_bits() == 6.0_f32.to_bits());
pub(super) const MOVING_ERPM: vescpkg_rs::Rpm = vescpkg_rs::Rpm::from_revolutions_per_minute(10.);
const PARKING_ERPM: vescpkg_rs::Rpm = vescpkg_rs::Rpm::from_revolutions_per_minute(50.);
const PARKING_RELEASE_ERPM: vescpkg_rs::Rpm = vescpkg_rs::Rpm::from_revolutions_per_minute(2_000.);
const PARKING_TIMEOUT: TickDuration = TickDuration::from_ticks(10_000);
const MAX_HANDTEST_RUNDOWN: TickDuration = TickDuration::from_ticks(10_000);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RundownMode {
    Handtest,
    RideMoving,
    RideParking,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum RundownOutput {
    None,
    Brake,
    Park,
}

impl RundownOutput {
    pub(super) const fn trace_target(self) -> crate::trace::TraceTarget {
        match self {
            Self::None => crate::trace::TraceTarget::Absent,
            Self::Brake => crate::trace::TraceTarget::Brake,
            Self::Park => crate::trace::TraceTarget::Park,
        }
    }
}

pub(super) struct AuthorizedBrake(Current);

pub(super) struct AuthorizedParkingDuty;

impl AuthorizedBrake {
    pub(super) const fn current(self) -> vescpkg_rs::BrakeCurrent {
        vescpkg_rs::BrakeCurrent::new(self.0)
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Rundown {
    started: SystemInstant,
    pub(super) refreshed: SystemInstant,
    forward: bool,
    last_motion: SystemInstant,
    mode: RundownMode,
    pub(super) output: RundownOutput,
}

impl Rundown {
    pub(super) fn authorize(
        self,
        reading: &Reading,
        settings: &KeelSettings,
        time: SystemInstant,
    ) -> Result<AuthorizedBrake, Stop> {
        let frame = &reading.frame;
        if time.wrapping_duration_since(frame.acquired) > TickDuration::from_ticks(15) {
            return Err(Stop::Timing);
        }
        if self.mode == RundownMode::Handtest
            && frame.acquired.wrapping_duration_since(self.started) >= MAX_HANDTEST_RUNDOWN
        {
            return Err(Stop::Contact);
        }
        if !reading.erpm.as_revolutions_per_minute().is_finite() {
            return Err(Stop::Sensor);
        }
        if !keel_core::lifecycle::Rolling::within_attitude_limits(frame.sample.pitch, frame.roll) {
            return Err(Stop::Attitude);
        }
        let speed = frame.sample.speed;
        if frame.pads != Pads::Released || !speed.as_meters_per_second().is_finite() {
            return Err(Stop::Contact);
        }
        let wrong_direction =
            (speed > Speed::ZERO && !self.forward) || (speed < Speed::ZERO && self.forward);
        let heel_speed = settings.board().heel_lift_speed();
        let invalid_speed = match self.mode {
            RundownMode::Handtest => speed.abs() < heel_speed || wrong_direction,
            RundownMode::RideMoving | RundownMode::RideParking => {
                speed.abs() >= heel_speed && wrong_direction
            }
        };
        if invalid_speed {
            return Err(Stop::Contact);
        }
        // The rolling envelope includes motor and supply limits. The
        // firmware chooses torque direction from rotation, so check the
        // opposing signed bound, never issue a signed drive command.
        let bounds = match frame.protection {
            Protection::Available(bounds) => bounds,
            Protection::Blocked(reason) => return Err(Stop::Limit(reason)),
            Protection::Unloaded => return Err(Stop::Limit(RollingLimit::Unloaded)),
        };
        let available = if self.forward {
            -bounds.low_current()
        } else {
            bounds.high_current()
        };
        if let BrakeMargin::Inhibited(reason) = reading.brake_margin {
            return Err(Stop::Limit(reason));
        }
        if reading.firmware_fault.active_and_wire_code().0 {
            return Err(Stop::Limit(RollingLimit::Firmware));
        }
        if !bounds.bidirectional() {
            return Err(Stop::Limit(RollingLimit::Bounds));
        }
        if settings.charge_current() <= Current::ZERO {
            return Err(Stop::Limit(RollingLimit::Supply));
        }
        if available < BRAKE || settings.brake_current() < BRAKE {
            return Err(Stop::Limit(RollingLimit::BrakeAuthority));
        }
        Ok(AuthorizedBrake(BRAKE))
    }
}

impl Session {
    pub(super) fn start_rundown(
        &mut self,
        mode: ArmedMode,
        time: SystemInstant,
        motor: &impl Output,
    ) {
        let Some(reading) = self.reading() else {
            return self.lifecycle_stop(Stop::Timing, motor);
        };
        if time.wrapping_duration_since(reading.frame.acquired) > TickDuration::from_ticks(15) {
            self.timing.stop = timing::Cause::Late;
            return self.lifecycle_stop(Stop::Timing, motor);
        }
        let brake = Rundown {
            started: reading.frame.acquired,
            refreshed: time,
            forward: reading.wheel_speed() > Speed::ZERO,
            last_motion: self.last_motion.unwrap_or(reading.frame.acquired),
            mode: match mode {
                ArmedMode::Handtest => RundownMode::Handtest,
                ArmedMode::Ride if reading.erpm.abs() < PARKING_ERPM => RundownMode::RideParking,
                ArmedMode::Ride => RundownMode::RideMoving,
            },
            output: RundownOutput::None,
        };
        let brake = if mode == ArmedMode::Ride && reading.erpm.abs() > MOVING_ERPM {
            Rundown {
                last_motion: reading.frame.acquired,
                ..brake
            }
        } else {
            brake
        };
        self.last_motion = Some(brake.last_motion);
        self.trace
            .begin_rundown(IdleStage::Stopped(Stop::Contact).code());
        // A BMS update that raced the solve has not been evaluated yet.
        if self.bms_brake_inhibited || self.bms_sample.is_some() {
            return self.brake_limit_veto(RollingLimit::Bms, mode, motor);
        }
        match brake.authorize(&reading, &self.settings, time) {
            Ok(authorized) => {
                self.apply_brake_output(mode, brake, authorized, &reading, time, motor);
            }
            Err(Stop::Limit(limit)) => self.brake_limit_veto(limit, mode, motor),
            Err(reason) => self.lifecycle_stop(reason, motor),
        }
    }

    pub(super) fn refresh_rundown(
        &mut self,
        mode: ArmedMode,
        brake: Rundown,
        reading: &Reading,
        time: SystemInstant,
        motor: &impl Output,
    ) {
        if time.wrapping_duration_since(reading.frame.acquired) > TickDuration::from_ticks(15) {
            self.timing.stop = timing::Cause::Late;
            return self.lifecycle_stop(Stop::Timing, motor);
        }
        if self.bms_brake_inhibited || self.bms_sample.is_some() {
            return self.brake_limit_veto(RollingLimit::Bms, mode, motor);
        }
        let authorized = match brake.authorize(reading, &self.settings, time) {
            Ok(authorized) => authorized,
            Err(reason) => return self.lifecycle_stop(reason, motor),
        };
        self.apply_brake_output(mode, brake, authorized, reading, time, motor);
    }

    fn apply_brake_output(
        &mut self,
        mode: ArmedMode,
        brake: Rundown,
        authorized: AuthorizedBrake,
        reading: &Reading,
        time: SystemInstant,
        motor: &impl Output,
    ) {
        let erpm = reading.erpm.abs();
        let mut refreshed = Rundown {
            refreshed: time,
            ..brake
        };
        if refreshed.mode != RundownMode::Handtest && erpm > MOVING_ERPM {
            refreshed.last_motion = reading.frame.acquired;
        }
        self.last_motion = Some(refreshed.last_motion);
        if refreshed.mode == RundownMode::RideMoving && erpm < PARKING_ERPM {
            refreshed.mode = RundownMode::RideParking;
        }
        if refreshed.mode != RundownMode::Handtest
            && reading
                .frame
                .acquired
                .wrapping_duration_since(refreshed.last_motion)
                > PARKING_TIMEOUT
        {
            return self.finish_rundown(mode, motor);
        }
        if refreshed.mode == RundownMode::RideParking && erpm < PARKING_RELEASE_ERPM {
            if motor.park_zero_duty(AuthorizedParkingDuty).is_err() {
                motor.release();
                return self.reset_active_state(ControlState::ArmedIdle {
                    mode,
                    stage: IdleStage::OutputFailed,
                });
            }
            refreshed.output = RundownOutput::Park;
            self.control = ControlState::Braking {
                mode,
                brake: refreshed,
            };
            return;
        }
        self.issue_brake(mode, refreshed, authorized, motor);
    }

    fn finish_rundown(&mut self, mode: ArmedMode, motor: &impl Output) {
        if motor
            .apply(crate::control::AuthorizedCurrent::zero())
            .is_ok()
        {
            self.reset_active_state(ControlState::ArmedIdle {
                mode,
                stage: IdleStage::Stopped(Stop::Contact),
            });
        } else {
            motor.release();
            self.reset_active_state(ControlState::ArmedIdle {
                mode,
                stage: IdleStage::OutputFailed,
            });
        }
    }

    fn brake_limit_veto(&mut self, limit: RollingLimit, mode: ArmedMode, motor: &impl Output) {
        self.last_limit = Some(limit);
        if matches!(
            self.control,
            ControlState::Driving { .. } | ControlState::Braking { .. }
        ) {
            motor.release();
        }
        self.trace
            .freeze(Some(IdleStage::Stopped(Stop::Contact).code()));
        self.reset_active_state(ControlState::ArmedIdle {
            mode,
            stage: IdleStage::Stopped(Stop::Contact),
        });
    }

    fn issue_brake(
        &mut self,
        mode: ArmedMode,
        brake: Rundown,
        authorized: AuthorizedBrake,
        motor: &impl Output,
    ) {
        if motor.brake(authorized).is_ok() {
            let brake = Rundown {
                output: RundownOutput::Brake,
                ..brake
            };
            self.control = ControlState::Braking { mode, brake };
        } else {
            motor.release();
            self.reset_active_state(ControlState::ArmedIdle {
                mode,
                stage: IdleStage::OutputFailed,
            });
        }
    }
}
