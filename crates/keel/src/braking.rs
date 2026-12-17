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
enum TravelDirection {
    Forward,
    Reverse,
}

impl TravelDirection {
    const fn wrong_for(self, speed: Speed) -> bool {
        match self {
            Self::Forward => speed.as_meters_per_second() < 0.0,
            Self::Reverse => speed.as_meters_per_second() > 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum MovingOutput {
    None,
    Brake,
}

#[derive(Clone, Copy, Debug)]
enum ParkingOutput {
    None,
    Brake,
    Park,
}

#[derive(Clone, Copy, Debug)]
enum RundownState {
    Handtest {
        started: SystemInstant,
        direction: TravelDirection,
        output: MovingOutput,
    },
    RideMoving {
        direction: TravelDirection,
        last_motion: SystemInstant,
        output: MovingOutput,
    },
    RideParking {
        direction: TravelDirection,
        last_motion: SystemInstant,
        output: ParkingOutput,
    },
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
    pub(super) refreshed: SystemInstant,
    state: RundownState,
}

impl Rundown {
    pub(super) const fn output(self) -> RundownOutput {
        match self.state {
            RundownState::Handtest { output, .. } | RundownState::RideMoving { output, .. } => {
                match output {
                    MovingOutput::None => RundownOutput::None,
                    MovingOutput::Brake => RundownOutput::Brake,
                }
            }
            RundownState::RideParking { output, .. } => match output {
                ParkingOutput::None => RundownOutput::None,
                ParkingOutput::Brake => RundownOutput::Brake,
                ParkingOutput::Park => RundownOutput::Park,
            },
        }
    }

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
        if let RundownState::Handtest { started, .. } = self.state
            && frame.acquired.wrapping_duration_since(started) >= MAX_HANDTEST_RUNDOWN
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
        let (direction, wrong_direction) = match self.state {
            RundownState::Handtest { direction, .. }
            | RundownState::RideMoving { direction, .. }
            | RundownState::RideParking { direction, .. } => {
                (direction, direction.wrong_for(speed))
            }
        };
        let heel_speed = settings.board().heel_lift_speed();
        let invalid_speed = match self.state {
            RundownState::Handtest { .. } => speed.abs() < heel_speed || wrong_direction,
            RundownState::RideMoving { .. } | RundownState::RideParking { .. } => {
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
        let available = if direction == TravelDirection::Forward {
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
        let direction = if reading.wheel_speed() > Speed::ZERO {
            TravelDirection::Forward
        } else {
            TravelDirection::Reverse
        };
        let last_motion = if reading.erpm.abs() > MOVING_ERPM {
            reading.frame.acquired
        } else {
            self.last_motion.unwrap_or(reading.frame.acquired)
        };
        let state = match mode {
            ArmedMode::Handtest => RundownState::Handtest {
                started: reading.frame.acquired,
                direction,
                output: MovingOutput::None,
            },
            ArmedMode::Ride if reading.erpm.abs() < PARKING_ERPM => RundownState::RideParking {
                direction,
                last_motion,
                output: ParkingOutput::None,
            },
            ArmedMode::Ride => RundownState::RideMoving {
                direction,
                last_motion,
                output: MovingOutput::None,
            },
        };
        let brake = Rundown {
            refreshed: time,
            state,
        };
        if mode == ArmedMode::Ride {
            self.last_motion = Some(last_motion);
        }
        self.trace.begin_rundown(keel_protocol::StopReason::Contact);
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
        let direction = match brake.state {
            RundownState::Handtest { direction, .. }
            | RundownState::RideMoving { direction, .. }
            | RundownState::RideParking { direction, .. } => direction,
        };
        let last_motion = match brake.state {
            RundownState::Handtest { .. } => None,
            RundownState::RideMoving { last_motion, .. }
            | RundownState::RideParking { last_motion, .. } => Some(if erpm > MOVING_ERPM {
                reading.frame.acquired
            } else {
                last_motion
            }),
        };
        let state = match brake.state {
            RundownState::Handtest { started, .. } => RundownState::Handtest {
                started,
                direction,
                output: MovingOutput::Brake,
            },
            RundownState::RideMoving { .. } if erpm < PARKING_ERPM => RundownState::RideParking {
                direction,
                last_motion: last_motion.unwrap_or(reading.frame.acquired),
                output: ParkingOutput::Brake,
            },
            RundownState::RideMoving { .. } => RundownState::RideMoving {
                direction,
                last_motion: last_motion.unwrap_or(reading.frame.acquired),
                output: MovingOutput::Brake,
            },
            RundownState::RideParking { .. } => RundownState::RideParking {
                direction,
                last_motion: last_motion.unwrap_or(reading.frame.acquired),
                output: ParkingOutput::Brake,
            },
        };
        if let Some(last_motion) = last_motion {
            self.last_motion = Some(last_motion);
        }
        let mut refreshed = Rundown {
            refreshed: time,
            state,
        };
        if let Some(last_motion) = last_motion
            && reading.frame.acquired.wrapping_duration_since(last_motion) > PARKING_TIMEOUT
        {
            return self.finish_rundown(mode, motor);
        }
        if let RundownState::RideParking { .. } = refreshed.state
            && erpm < PARKING_RELEASE_ERPM
        {
            if motor.park_zero_duty(AuthorizedParkingDuty).is_err() {
                motor.release();
                return self.reset_active_state(ControlState::ArmedIdle {
                    mode,
                    stage: IdleStage::OutputFailed,
                });
            }
            if let RundownState::RideParking {
                direction,
                last_motion,
                ..
            } = refreshed.state
            {
                refreshed.state = RundownState::RideParking {
                    direction,
                    last_motion,
                    output: ParkingOutput::Park,
                };
            }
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
        if self.control.has_live_output() {
            motor.release();
        }
        self.trace.freeze(Some(keel_protocol::StopReason::Contact));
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
            let state = match brake.state {
                RundownState::Handtest {
                    started, direction, ..
                } => RundownState::Handtest {
                    started,
                    direction,
                    output: MovingOutput::Brake,
                },
                RundownState::RideMoving {
                    direction,
                    last_motion,
                    ..
                } => RundownState::RideMoving {
                    direction,
                    last_motion,
                    output: MovingOutput::Brake,
                },
                RundownState::RideParking {
                    direction,
                    last_motion,
                    ..
                } => RundownState::RideParking {
                    direction,
                    last_motion,
                    output: ParkingOutput::Brake,
                },
            };
            let brake = Rundown { state, ..brake };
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
