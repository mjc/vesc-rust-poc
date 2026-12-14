//! Float Out Boy run-state transition decisions.
//!
//! Source map: upstream `check_faults` stops in
//! `third_party/float-out-boy/src/main.c:357-509`; READY engage checks run in
//! `third_party/float-out-boy/src/main.c:957-1067`; `state_stop` and `state_engage`
//! write the shared state fields in `third_party/float-out-boy/src/state.c:29-39`.

use crate::protocol::{
    FloatOutBoyMode, FloatOutBoyRideState, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};

/// Inputs needed to mirror Float Out Boy's state-transition writes.
///
/// Source map: upstream combines `check_faults`, READY engage, and flywheel abort
/// in `third_party/float-out-boy/src/main.c:357-509` and
/// `third_party/float-out-boy/src/main.c:957-1067`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FloatOutBoyStateTransitionInput {
    pub(crate) previous: FloatOutBoyRideState,
    pub(crate) run_state: FloatOutBoyRunState,
    pub(crate) action: FloatOutBoyStateTransitionAction,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FloatOutBoyStateTransitionAction {
    None,
    RestoreFlywheel,
    Stop(FloatOutBoyStopReason),
    StopAndAbortFlywheel(FloatOutBoyStopReason),
    FlywheelFootpadStop,
    Engage,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FloatOutBoyStopReason {
    Pitch,
    Roll,
    SwitchHalf,
    SwitchFull,
    ReverseStop,
    QuickStop,
    ImuTimeout,
}

impl FloatOutBoyStopReason {
    pub(crate) const fn from_condition(condition: FloatOutBoyStopCondition) -> Option<Self> {
        match condition {
            FloatOutBoyStopCondition::None => None,
            FloatOutBoyStopCondition::Pitch => Some(Self::Pitch),
            FloatOutBoyStopCondition::Roll => Some(Self::Roll),
            FloatOutBoyStopCondition::SwitchHalf => Some(Self::SwitchHalf),
            FloatOutBoyStopCondition::SwitchFull => Some(Self::SwitchFull),
            FloatOutBoyStopCondition::ReverseStop => Some(Self::ReverseStop),
            FloatOutBoyStopCondition::QuickStop => Some(Self::QuickStop),
            FloatOutBoyStopCondition::ImuTimeout => Some(Self::ImuTimeout),
        }
    }

    pub(crate) const fn condition(self) -> FloatOutBoyStopCondition {
        match self {
            Self::Pitch => FloatOutBoyStopCondition::Pitch,
            Self::Roll => FloatOutBoyStopCondition::Roll,
            Self::SwitchHalf => FloatOutBoyStopCondition::SwitchHalf,
            Self::SwitchFull => FloatOutBoyStopCondition::SwitchFull,
            Self::ReverseStop => FloatOutBoyStopCondition::ReverseStop,
            Self::QuickStop => FloatOutBoyStopCondition::QuickStop,
            Self::ImuTimeout => FloatOutBoyStopCondition::ImuTimeout,
        }
    }
}

impl FloatOutBoyStateTransitionAction {
    pub(crate) const fn stop_condition(self) -> Option<FloatOutBoyStopCondition> {
        match self {
            Self::Stop(reason) | Self::StopAndAbortFlywheel(reason) => Some(reason.condition()),
            Self::None | Self::RestoreFlywheel | Self::FlywheelFootpadStop | Self::Engage => None,
        }
    }

    pub(crate) const fn aborts_flywheel(self) -> bool {
        match self {
            Self::StopAndAbortFlywheel(_) | Self::FlywheelFootpadStop => true,
            Self::None | Self::RestoreFlywheel | Self::Stop(_) | Self::Engage => false,
        }
    }
}

/// Lifecycle transition performed by [`float_out_boy_state_transition`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FloatOutBoyStateTransitionEffect {
    Unchanged,
    Stopped,
    Engaged,
}

/// Output state plus the timer-routing decisions owned by the caller.
///
/// Source map: `state_stop` refreshes disengage timing through `float_out_boy_thd`
/// around `third_party/float-out-boy/src/main.c:1071-1074`, while `engage(d)` refreshes
/// engage timing at `third_party/float-out-boy/src/main.c:263-270`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FloatOutBoyStateTransitionOutput {
    pub(crate) ride_state: FloatOutBoyRideState,
    pub(crate) effect: FloatOutBoyStateTransitionEffect,
}

/// Apply Float Out Boy's run-state writes after fault and engage decisions.
///
/// Source map: `state_stop` sets READY, stop condition, and clears wheelslip at
/// `third_party/float-out-boy/src/state.c:29-33`; `state_engage` sets RUNNING,
/// `SAT_CENTERING`, and `STOP_NONE` at `third_party/float-out-boy/src/state.c:36-39`;
/// READY flywheel abort returns to NORMAL before startup checks at
/// `third_party/float-out-boy/src/main.c:957-963` via `third_party/float-out-boy/src/main.c:1869-1873`.
#[inline]
pub(crate) fn float_out_boy_state_transition(
    input: FloatOutBoyStateTransitionInput,
) -> FloatOutBoyStateTransitionOutput {
    let previous = input.previous;
    let mode = match input.action {
        FloatOutBoyStateTransitionAction::RestoreFlywheel => FloatOutBoyMode::Normal,
        FloatOutBoyStateTransitionAction::None
        | FloatOutBoyStateTransitionAction::Stop(_)
        | FloatOutBoyStateTransitionAction::StopAndAbortFlywheel(_)
        | FloatOutBoyStateTransitionAction::FlywheelFootpadStop
        | FloatOutBoyStateTransitionAction::Engage => previous.mode(),
    };
    let mut ride_state = previous.with_run_state(input.run_state).with_mode(mode);
    // C map: stop checks win over READY engagement at
    // `third_party/float-out-boy/src/main.c:357-509,957-1067`.
    let effect = match input.action {
        FloatOutBoyStateTransitionAction::Stop(reason)
        | FloatOutBoyStateTransitionAction::StopAndAbortFlywheel(reason) => {
            ride_state = ride_state
                .with_run_state(FloatOutBoyRunState::Ready)
                .with_stop_condition(reason.condition())
                .with_wheelslip(FloatOutBoyWheelSlipState::None);
            FloatOutBoyStateTransitionEffect::Stopped
        }
        FloatOutBoyStateTransitionAction::FlywheelFootpadStop => {
            ride_state = ride_state
                .with_run_state(FloatOutBoyRunState::Ready)
                .with_wheelslip(FloatOutBoyWheelSlipState::None);
            FloatOutBoyStateTransitionEffect::Stopped
        }
        FloatOutBoyStateTransitionAction::Engage => {
            ride_state = ride_state
                .with_run_state(FloatOutBoyRunState::Running)
                .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::Centering)
                .with_stop_condition(FloatOutBoyStopCondition::None);
            FloatOutBoyStateTransitionEffect::Engaged
        }
        FloatOutBoyStateTransitionAction::None
        | FloatOutBoyStateTransitionAction::RestoreFlywheel => {
            FloatOutBoyStateTransitionEffect::Unchanged
        }
    };

    FloatOutBoyStateTransitionOutput { ride_state, effect }
}

#[cfg(test)]
mod tests;
