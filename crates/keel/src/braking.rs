//! A moving dismount can request a bounded rundown. A protection trip
//! never enters this state, and a released brake cannot restart itself.
use crate::{
    ArmedMode, ControlState, Current, Output, Pads, Protection, Ratio, Reading, Session, Speed,
    SystemInstant, TickDuration, control::IdleStage, settings::KeelSettings, timing,
};
use keel_core::lifecycle::{DutyCutoff, RollingLimit, Stop};

// PintV Refloat idle brake magnitude. Require authority for the entire
// request, with no parking hold or extension of the total deadline.
const BRAKE: Current = Current::from_amps(6.);
const MAX_RUNDOWN: TickDuration = TickDuration::from_ticks(10_000);

pub(super) struct AuthorizedBrake(Current);

#[derive(Clone, Copy, Debug)]
pub(super) struct PendingDismount {
    clear_since: SystemInstant,
    last_seen: SystemInstant,
    forward: bool,
}

impl PendingDismount {
    pub(super) const fn new(
        _cutoff: DutyCutoff,
        clear_since: SystemInstant,
        last_seen: SystemInstant,
        forward: bool,
    ) -> Self {
        Self {
            clear_since,
            last_seen,
            forward,
        }
    }

    pub(super) const fn clear_since(self) -> SystemInstant {
        self.clear_since
    }
    pub(super) const fn last_seen(self) -> SystemInstant {
        self.last_seen
    }
    pub(super) const fn forward(self) -> bool {
        self.forward
    }
    pub(super) const fn refreshed(self, last_seen: SystemInstant) -> Self {
        Self { last_seen, ..self }
    }
}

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
    pub(super) fn authorize(
        self,
        reading: &Reading,
        settings: &KeelSettings,
        time: SystemInstant,
    ) -> Result<AuthorizedBrake, Stop> {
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
        if !bounds.bidirectional()
            || available < BRAKE
            || reading.margin != Ratio::FULL
            || settings.brake_current() < BRAKE
            || settings.charge_current() <= Current::ZERO
            || reading.firmware_fault.active_and_wire_code().0
        {
            return Err(Stop::Limit(RollingLimit::BrakeAuthority));
        }
        Ok(AuthorizedBrake(BRAKE))
    }
}

impl Session {
    pub(super) fn check_pending_reading(
        &self,
        reading: &Reading,
        time: SystemInstant,
        forward: bool,
    ) -> Result<Option<DutyCutoff>, Stop> {
        if time.wrapping_duration_since(reading.frame.acquired) > TickDuration::from_ticks(15) {
            return Err(Stop::Timing);
        }
        if self.late_timing_faults != 0 || self.transient_timing_faults != 0 {
            return Err(Stop::Timing);
        }
        if self.bms_brake_inhibited || self.bms_sample.is_some() {
            return Err(Stop::Limit(RollingLimit::Bms));
        }
        if reading.frame.pads != Pads::Released {
            return Err(Stop::Contact);
        }
        let cutoff = match reading.frame.protection {
            Protection::Available(_) => {
                if let Some(reason) = reading.reject(crate::Motion::Driving) {
                    return Err(reason);
                }
                None
            }
            Protection::Blocked(RollingLimit::Duty(cutoff)) => {
                match reading.reject(crate::Motion::Driving) {
                    Some(Stop::Limit(RollingLimit::Duty(_))) => {}
                    Some(reason) => return Err(reason),
                    None => return Err(Stop::Limit(RollingLimit::Bounds)),
                }
                Some(cutoff)
            }
            Protection::Blocked(reason) => return Err(Stop::Limit(reason)),
            Protection::Unloaded => return Err(Stop::Limit(RollingLimit::Unloaded)),
        };
        if !keel_core::lifecycle::Rolling::within_attitude_limits(
            reading.frame.sample.pitch,
            reading.frame.roll,
        ) {
            return Err(Stop::Attitude);
        }
        let speed = reading.wheel_speed();
        if !speed.as_meters_per_second().is_finite()
            || speed.abs() < self.settings.board().heel_lift_speed()
            || (speed > Speed::ZERO) != forward
        {
            return Err(Stop::Contact);
        }
        Ok(cutoff)
    }

    pub(super) fn continue_pending_dismount(
        &mut self,
        pending: PendingDismount,
        time: SystemInstant,
        motor: &impl Output,
    ) {
        let Some(reading) = self.reading() else {
            return self.lifecycle_stop(Stop::Timing, motor);
        };
        let cutoff = match self.check_pending_reading(&reading, time, pending.forward()) {
            Ok(cutoff) => cutoff,
            Err(reason) => return self.lifecycle_stop(reason, motor),
        };
        let pending = pending.refreshed(reading.frame.acquired);
        self.control = ControlState::Coasting { pending };
        if reading
            .frame
            .acquired
            .wrapping_duration_since(pending.clear_since())
            < keel_core::lifecycle::Rolling::CONTACT_LOSS_HOLD
        {
            return;
        }
        if let Some(cutoff) = cutoff {
            // Deadline is consumed by this first qualifying acquisition.
            return self.lifecycle_stop(Stop::Limit(RollingLimit::Duty(cutoff)), motor);
        }
        let brake = Rundown {
            started: reading.frame.acquired,
            refreshed: time,
            forward: pending.forward(),
        };
        let authorized = match brake.authorize(&reading, &self.settings, time) {
            Ok(authorized) => authorized,
            Err(reason) => return self.lifecycle_stop(reason, motor),
        };
        self.issue_brake(ArmedMode::Ride, brake, authorized, motor);
    }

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
        if self.bms_brake_inhibited || self.bms_sample.is_some() {
            self.last_limit = Some(RollingLimit::Bms);
            return;
        }
        match brake.authorize(&reading, &self.settings, time) {
            Ok(authorized) => self.issue_brake(mode, brake, authorized, motor),
            Err(Stop::Limit(limit)) => self.last_limit = Some(limit),
            Err(_) => {}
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
            return self.lifecycle_stop(Stop::Limit(RollingLimit::Bms), motor);
        }
        let authorized = match brake.authorize(reading, &self.settings, time) {
            Ok(authorized) => authorized,
            Err(reason) => return self.lifecycle_stop(reason, motor),
        };
        self.issue_brake(
            mode,
            Rundown {
                refreshed: time,
                ..brake
            },
            authorized,
            motor,
        );
    }

    fn issue_brake(
        &mut self,
        mode: ArmedMode,
        brake: Rundown,
        authorized: AuthorizedBrake,
        motor: &impl Output,
    ) {
        if motor.brake(authorized).is_ok() {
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
