//! A moving dismount can request a bounded rundown. A protection trip
//! never enters this state, and a released brake cannot restart itself.
use crate::{
    ArmedMode, ControlState, Current, Output, Pads, Protection, Ratio, Reading, Session, Speed,
    SystemInstant, TickDuration, control::IdleStage, settings::KeelSettings, timing,
};
use keel_core::lifecycle::Stop;

// PintV Refloat idle brake magnitude. Require authority for the entire
// request, with no parking hold or extension of the total deadline.
const BRAKE: Current = Current::from_amps(6.);
const MAX_RUNDOWN: TickDuration = TickDuration::from_ticks(10_000);

pub(super) struct AuthorizedBrake(Current);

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
}

impl Rundown {
    pub(super) fn check(
        self,
        reading: &Reading,
        settings: &KeelSettings,
        time: SystemInstant,
    ) -> Result<(), Stop> {
        let frame = &reading.frame;
        if !keel_core::lifecycle::Rolling::within_attitude_limits(frame.sample.pitch, frame.roll) {
            return Err(Stop::Attitude);
        }
        let speed = frame.sample.speed;
        if frame.pads != Pads::Released
            || time.wrapping_duration_since(self.started) >= MAX_RUNDOWN
            || !speed.as_meters_per_second().is_finite()
            || speed.abs() < settings.board().heel_lift_speed()
            || (speed > Speed::ZERO) != self.forward
        {
            return Err(Stop::Contact);
        }
        // The rolling envelope includes motor and supply limits. The
        // firmware chooses torque direction from rotation, so check the
        // opposing signed bound, never issue a signed drive command.
        let Protection::Available(bounds) = frame.protection else {
            return Err(Stop::Limits);
        };
        let available = if self.forward {
            -bounds.low_current()
        } else {
            bounds.high_current()
        };
        if !bounds.bidirectional()
            || available < BRAKE
            || reading.margin != Ratio::FULL
            || settings.brake_current() < BRAKE
            || settings.charge_current() <= Current::ZERO
            || reading.firmware_fault.active_and_wire_code().0
        {
            return Err(Stop::Limits);
        }
        Ok(())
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
            return;
        };
        let brake = Rundown {
            started: reading.frame.acquired,
            refreshed: time,
            forward: reading.wheel_speed() > Speed::ZERO,
        };
        // A BMS update that raced the solve has not been evaluated yet.
        if !self.bms_brake_inhibited
            && self.bms_sample.is_none()
            && brake.check(&reading, &self.settings, time).is_ok()
        {
            self.issue_brake(mode, brake, motor);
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
        if self.bms_brake_inhibited {
            return self.lifecycle_stop(Stop::Limits, motor);
        }
        if let Err(reason) = brake.check(reading, &self.settings, time) {
            return self.lifecycle_stop(reason, motor);
        }
        self.issue_brake(
            mode,
            Rundown {
                refreshed: time,
                ..brake
            },
            motor,
        );
    }

    fn issue_brake(&mut self, mode: ArmedMode, brake: Rundown, motor: &impl Output) {
        if motor.brake(AuthorizedBrake(BRAKE)).is_ok() {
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
