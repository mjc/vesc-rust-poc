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

#[derive(Clone, Copy, Debug)]
pub(super) struct Command {
    pub(super) time: u32,
    pub(super) issued: f32,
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
    Stopped(keel_core::lifecycle::Stop),
    OutputFailed,
}

#[derive(Clone, Copy, Debug)]
pub(super) enum ControlState {
    Disarmed { challenge: Option<ArmChallenge> },
    ArmedIdle { mode: ArmedMode, stage: IdleStage },
    Driving { mode: ArmedMode, command: Command },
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
            Self::ArmedIdle { mode, .. } | Self::Driving { mode, .. } => Some(mode),
        }
    }

    pub(super) const fn command(self) -> Option<Command> {
        match self {
            Self::Driving { command, .. } => Some(command),
            Self::ArmedIdle { .. } | Self::Disarmed { .. } => None,
        }
    }

    pub(super) fn issued(self) -> f32 {
        self.command().map_or(0., |command| command.issued)
    }

    pub(super) const fn stage(self) -> u8 {
        match self {
            Self::Disarmed { .. } => 0,
            Self::ArmedIdle { stage, .. } => stage.code(),
            Self::Driving { .. } => 4,
        }
    }

    pub(super) const fn panel_access(self) -> PanelAccess {
        match self {
            Self::ArmedIdle {
                stage: IdleStage::Settling,
                ..
            }
            | Self::Driving { .. } => PanelAccess::Busy,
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
        use keel_core::lifecycle::Stop;
        match self {
            Self::Waiting => 1,
            Self::Ready => 2,
            Self::Settling => 3,
            Self::Stopped(Stop::Timing) => 5,
            Self::Stopped(Stop::Sensor) => 6,
            Self::Stopped(Stop::Limits) => 7,
            Self::Stopped(Stop::Contact) => 8,
            Self::Stopped(Stop::Attitude) => 9,
            Self::Stopped(Stop::Speed) => 10,
            Self::OutputFailed => 11,
        }
    }
}
