use super::*;
use crate::protocol::FloatOutBoyChargingState;

fn running_normal() -> FloatOutBoyRideState {
    FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::None,
    )
}

fn transition_input(previous: FloatOutBoyRideState) -> FloatOutBoyStateTransitionInput {
    FloatOutBoyStateTransitionInput {
        previous,
        run_state: previous.run_state(),
        action: FloatOutBoyStateTransitionAction::None,
    }
}

#[test]
fn state_transition_stop_action_sets_ready_and_clears_wheelslip() {
    let previous = running_normal().with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let output = float_out_boy_state_transition(FloatOutBoyStateTransitionInput {
        action: FloatOutBoyStateTransitionAction::Stop(FloatOutBoyStopReason::QuickStop),
        ..transition_input(previous)
    });

    // Upstream `state_stop` writes READY and clears wheelslip at
    // `third_party/float-out-boy/src/state.c:29-33`; this takes precedence over
    // engage in the caller's ordered loop.
    assert_eq!(output.ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        output.ride_state.stop_condition(),
        FloatOutBoyStopCondition::QuickStop
    );
    assert_eq!(
        output.ride_state.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );
    assert_eq!(
        output.ride_state.wheelslip(),
        FloatOutBoyWheelSlipState::None
    );
    assert_eq!(output.effect, FloatOutBoyStateTransitionEffect::Stopped);
}

#[test]
fn stop_and_flywheel_abort_preserves_both_stop_effects() {
    let action =
        FloatOutBoyStateTransitionAction::StopAndAbortFlywheel(FloatOutBoyStopReason::Roll);

    assert_eq!(
        action.stop_condition(),
        Some(FloatOutBoyStopCondition::Roll)
    );
    assert!(action.aborts_flywheel());
}

#[test]
fn state_transition_flywheel_footpad_stop_preserves_stop_reason() {
    let previous = running_normal()
        .with_stop_condition(FloatOutBoyStopCondition::Pitch)
        .with_wheelslip(FloatOutBoyWheelSlipState::Detected);
    let output = float_out_boy_state_transition(FloatOutBoyStateTransitionInput {
        action: FloatOutBoyStateTransitionAction::FlywheelFootpadStop,
        ..transition_input(previous)
    });

    assert_eq!(output.ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(
        output.ride_state.stop_condition(),
        FloatOutBoyStopCondition::Pitch
    );
    assert_eq!(
        output.ride_state.wheelslip(),
        FloatOutBoyWheelSlipState::None
    );
    assert_eq!(output.effect, FloatOutBoyStateTransitionEffect::Stopped);
}

#[test]
fn state_transition_engage_sets_running_centering_and_clears_stop_like_float_out_boy() {
    let previous = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::Pitch,
    )
    .with_charging(FloatOutBoyChargingState::NotCharging);
    let output = float_out_boy_state_transition(FloatOutBoyStateTransitionInput {
        action: FloatOutBoyStateTransitionAction::Engage,
        ..transition_input(previous)
    });

    // Upstream `state_engage` writes RUNNING, SAT_CENTERING, and STOP_NONE
    // at `third_party/float-out-boy/src/state.c:36-39`.
    assert_eq!(output.ride_state.run_state(), FloatOutBoyRunState::Running);
    assert_eq!(
        output.ride_state.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::Centering
    );
    assert_eq!(
        output.ride_state.stop_condition(),
        FloatOutBoyStopCondition::None
    );
    assert_eq!(output.effect, FloatOutBoyStateTransitionEffect::Engaged);
}

#[test]
fn state_transition_ready_flywheel_stop_returns_to_normal_like_float_out_boy_ready_loop() {
    let previous = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Flywheel,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::None,
    );
    let output = float_out_boy_state_transition(FloatOutBoyStateTransitionInput {
        action: FloatOutBoyStateTransitionAction::RestoreFlywheel,
        ..transition_input(previous)
    });

    // Upstream READY stops FLYWHEEL before startup checks at
    // `third_party/float-out-boy/src/main.c:957-963`.
    assert_eq!(output.ride_state.run_state(), FloatOutBoyRunState::Ready);
    assert_eq!(output.ride_state.mode(), FloatOutBoyMode::Normal);
}

#[test]
fn state_transition_preserves_pushback_without_stop_or_engage() {
    let previous =
        running_normal().with_setpoint_adjustment(FloatOutBoySetpointAdjustment::PushbackDuty);

    let output = float_out_boy_state_transition(transition_input(previous));

    assert_eq!(
        output.ride_state.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackDuty,
    );
    assert_eq!(
        output.ride_state.wheelslip(),
        FloatOutBoyWheelSlipState::None
    );
    assert_eq!(output.effect, FloatOutBoyStateTransitionEffect::Unchanged);
}

#[test]
fn state_transition_records_requested_stop_conditions_as_ready() {
    for (reason, condition) in [
        (
            FloatOutBoyStopReason::SwitchFull,
            FloatOutBoyStopCondition::SwitchFull,
        ),
        (
            FloatOutBoyStopReason::SwitchHalf,
            FloatOutBoyStopCondition::SwitchHalf,
        ),
        (
            FloatOutBoyStopReason::QuickStop,
            FloatOutBoyStopCondition::QuickStop,
        ),
        (
            FloatOutBoyStopReason::Pitch,
            FloatOutBoyStopCondition::Pitch,
        ),
        (FloatOutBoyStopReason::Roll, FloatOutBoyStopCondition::Roll),
        (
            FloatOutBoyStopReason::ReverseStop,
            FloatOutBoyStopCondition::ReverseStop,
        ),
    ] {
        let output = float_out_boy_state_transition(FloatOutBoyStateTransitionInput {
            action: FloatOutBoyStateTransitionAction::Stop(reason),
            ..transition_input(running_normal())
        });

        assert_eq!(output.ride_state.run_state(), FloatOutBoyRunState::Ready);
        assert_eq!(output.ride_state.stop_condition(), condition);
        assert_eq!(output.effect, FloatOutBoyStateTransitionEffect::Stopped);
    }
}
