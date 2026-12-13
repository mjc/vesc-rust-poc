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
    pub(crate) ready_flywheel_stop: bool,
    pub(crate) flywheel_footpad_stop: bool,
    pub(crate) state_engage: bool,
    pub(crate) stop_condition: Option<FloatOutBoyStopCondition>,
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
    let mode = if input.ready_flywheel_stop {
        FloatOutBoyMode::Normal
    } else {
        previous.mode()
    };
    let mut ride_state = previous.with_run_state(input.run_state).with_mode(mode);
    // C map: stop checks win over READY engagement at
    // `third_party/float-out-boy/src/main.c:357-509,957-1067`.
    let effect = if let Some(condition) = input.stop_condition {
        ride_state = ride_state
            .with_run_state(FloatOutBoyRunState::Ready)
            .with_stop_condition(condition)
            .with_wheelslip(FloatOutBoyWheelSlipState::None);
        FloatOutBoyStateTransitionEffect::Stopped
    } else if input.flywheel_footpad_stop {
        ride_state = ride_state
            .with_run_state(FloatOutBoyRunState::Ready)
            .with_wheelslip(FloatOutBoyWheelSlipState::None);
        FloatOutBoyStateTransitionEffect::Stopped
    } else if input.state_engage {
        ride_state = ride_state
            .with_run_state(FloatOutBoyRunState::Running)
            .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::Centering)
            .with_stop_condition(FloatOutBoyStopCondition::None);
        FloatOutBoyStateTransitionEffect::Engaged
    } else {
        FloatOutBoyStateTransitionEffect::Unchanged
    };

    FloatOutBoyStateTransitionOutput { ride_state, effect }
}

#[cfg(test)]
mod tests;
