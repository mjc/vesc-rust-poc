use super::{Current, HANDTEST_CURRENT, Job, Protection, SystemInstant};
use keel_core::lifecycle::{RollingLimit, Stop};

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

#[derive(Clone, Copy, Debug)]
pub(super) struct Command {
    pub(super) time: SystemInstant,
    pub(super) issued: Current,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Motion {
    Idle,
    Driving,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum IdleStage {
    Waiting,
    Ready,
    Settling,
    Stopped(Stop),
    OutputFailed,
}

#[derive(Clone, Copy, Debug)]
pub(super) enum ControlState {
    Disarmed {
        challenge: Option<SystemInstant>,
    },
    ArmedIdle {
        mode: ArmedMode,
        stage: IdleStage,
    },
    Driving {
        mode: ArmedMode,
        command: Command,
    },
    Braking {
        mode: ArmedMode,
        brake: crate::braking::Rundown,
    },
}

impl Default for ControlState {
    fn default() -> Self {
        Self::Disarmed { challenge: None }
    }
}

impl ControlState {
    pub(super) const fn waiting(mode: ArmedMode) -> Self {
        Self::ArmedIdle {
            mode,
            stage: IdleStage::Waiting,
        }
    }

    pub(super) const fn mode(self) -> Option<ArmedMode> {
        match self {
            Self::Disarmed { .. } => None,
            Self::ArmedIdle { mode, .. }
            | Self::Driving { mode, .. }
            | Self::Braking { mode, .. } => Some(mode),
        }
    }

    pub(super) const fn command(self) -> Option<Command> {
        match self {
            Self::Driving { command, .. } => Some(command),
            Self::ArmedIdle { .. } | Self::Braking { .. } | Self::Disarmed { .. } => None,
        }
    }

    pub(super) const fn has_live_output(self) -> bool {
        match self {
            Self::Driving { .. } | Self::Braking { .. } => true,
            Self::Disarmed { .. } | Self::ArmedIdle { .. } => false,
        }
    }

    pub(super) fn issued(self) -> Current {
        self.command()
            .map_or(Current::ZERO, |command| command.issued)
    }

    pub(super) const fn stage(self) -> u8 {
        match self {
            Self::Disarmed { .. } => 0,
            Self::ArmedIdle { stage, .. } => stage.code(),
            Self::Driving { .. } => 4,
            Self::Braking { .. } => 13,
        }
    }

    pub(super) const fn panel_access(self) -> PanelAccess {
        match self {
            Self::ArmedIdle {
                stage: IdleStage::Settling,
                ..
            }
            | Self::Driving { .. }
            | Self::Braking { .. } => PanelAccess::Busy,
            Self::Disarmed { .. } | Self::ArmedIdle { .. } => PanelAccess::Available,
        }
    }
}

pub(super) enum PanelAccess {
    Available,
    Busy,
}

impl IdleStage {
    pub(super) const fn code(self) -> u8 {
        match self {
            Self::Waiting => 1,
            Self::Ready => 2,
            Self::Settling => 3,
            Self::Stopped(Stop::Timing) => 5,
            Self::Stopped(Stop::Sensor) => 6,
            Self::Stopped(Stop::Limit(_)) => 7,
            Self::Stopped(Stop::Contact) => 8,
            Self::Stopped(Stop::Attitude) => 9,
            Self::Stopped(Stop::Speed) => 10,
            Self::OutputFailed => 11,
        }
    }
}

/// Only a result paired with the current armed mode can be authorized.
pub(super) struct ActiveJob<'a> {
    job: &'a Job,
    pub(super) mode: ArmedMode,
    pub(super) motion: Motion,
}

pub(super) enum JobAccess<'a> {
    Obsolete,
    Preview,
    Active(ActiveJob<'a>),
}

impl super::Session {
    pub(super) fn job_access<'a>(&self, job: &'a Job) -> JobAccess<'a> {
        if self.generation != job.generation {
            return JobAccess::Obsolete;
        }
        match (self.control, job.mode) {
            (ControlState::Disarmed { .. }, None) => JobAccess::Preview,
            (ControlState::ArmedIdle { mode, .. }, Some(requested)) if mode == requested => {
                JobAccess::Active(ActiveJob {
                    job,
                    mode,
                    motion: Motion::Idle,
                })
            }
            (ControlState::Driving { mode, .. }, Some(requested)) if mode == requested => {
                JobAccess::Active(ActiveJob {
                    job,
                    mode,
                    motion: Motion::Driving,
                })
            }
            (ControlState::Disarmed { .. }, Some(_))
            | (ControlState::ArmedIdle { .. } | ControlState::Driving { .. }, None | Some(_))
            | (ControlState::Braking { .. }, _) => JobAccess::Obsolete,
        }
    }
}

impl ActiveJob<'_> {
    pub(super) fn count(&self) -> u32 {
        self.job.count
    }

    pub(super) fn authorize(&self, requested: Current) -> Result<AuthorizedCurrent, Stop> {
        match self.job.frame.protection {
            Protection::Available(bounds) => {
                if !(bounds.low_current()..=bounds.high_current()).contains(&requested) {
                    return Err(Stop::Limit(RollingLimit::RequestedCurrent));
                }
            }
            Protection::Unloaded if requested == Current::ZERO => {}
            Protection::Unloaded => return Err(Stop::Limit(RollingLimit::Unloaded)),
            Protection::Blocked(reason) => return Err(Stop::Limit(reason)),
        }
        match self.mode {
            ArmedMode::Handtest if !(-HANDTEST_CURRENT..=HANDTEST_CURRENT).contains(&requested) => {
                Err(Stop::Limit(RollingLimit::HandtestCurrent))
            }
            ArmedMode::Handtest | ArmedMode::Ride => Ok(AuthorizedCurrent(requested)),
        }
    }
}

/// The output boundary accepts only requests checked against both sets of limits.
#[derive(Debug)]
pub(super) struct AuthorizedCurrent(Current);

impl AuthorizedCurrent {
    pub(super) const fn zero() -> Self {
        Self(Current::ZERO)
    }

    pub(super) const fn current(&self) -> Current {
        self.0
    }

    pub(super) fn apply(
        self,
        motor: &impl super::Output,
        time: SystemInstant,
    ) -> Result<Command, OutputFailed> {
        let issued = self.0;
        motor.apply(self)?;
        Ok(Command { time, issued })
    }
}

pub(super) struct OutputFailed;
