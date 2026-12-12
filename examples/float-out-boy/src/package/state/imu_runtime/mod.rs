use super::BatteryVoltage;
use super::{
    Angle, Current, FloatOutBoyBeeperAlert, FloatOutBoyMode, FloatOutBoyPackageState,
    FloatOutBoyRunState, FloatOutBoySetpointAdjustment, FloatOutBoyStateTransitionEffect,
    FloatOutBoyStateTransitionInput, FloatOutBoyWheelSlipState, Imu, MotorCurrent,
    RideModifierInput, RideModifierState, Rpm, TimestampTicks, float_out_boy_state_transition,
};
use crate::protocol::saturating_trunc_f32_to_u8;
use crate::protocol::{FloatOutBoyBeepReason, FloatOutBoyRideState};
use vescpkg_rs::BatteryCellCount;
use vescpkg_rs::RpmPerSecond;
use vescpkg_rs::prelude::{VescSeconds, Voltage};

mod faults;
mod protections;
#[cfg(test)]
mod tests;
mod trail_step;

use faults::{
    FaultInputs, ReadyEngagementInputs, RunningFaultOutcome, evaluate_can_engage,
    evaluate_ready_engagement, evaluate_running_faults, startup_ready_beep,
};
use protections::{
    advance_traction_or_protective, refresh_voc_and_hv_hysteresis, update_duty_warning,
};
use trail_step::{
    record_trail_telemetry_tick, reset_trail_runtime_state, sample_trail_contact_from_runtime,
    update_trail_control,
};

pub(super) fn pack_voltage_threshold(
    configured: Voltage,
    battery_cell_count: Option<BatteryCellCount>,
) -> Voltage {
    if configured < Voltage::from_volts(10.0) {
        battery_cell_count.map_or(configured, |count| configured * count)
    } else {
        configured
    }
}

pub(super) fn startup_ready_beep_count(warning_threshold: Voltage, battery_voltage: Voltage) -> u8 {
    let deficit = (warning_threshold - battery_voltage).as_volts();
    saturating_trunc_f32_to_u8(deficit).min(6).saturating_add(1)
}

fn refresh_ready_alert(
    state: &mut FloatOutBoyPackageState,
    run_state: FloatOutBoyRunState,
    ready_flywheel_stop: bool,
    system_time_ticks: TimestampTicks,
) -> Option<(FloatOutBoyBeepReason, FloatOutBoyBeeperAlert)> {
    if run_state != FloatOutBoyRunState::Ready || ready_flywheel_stop {
        return None;
    }

    let mut alert = state
        .bms
        .take_ready_alert_reason(system_time_ticks, state.disengage_ticks)
        .map(|reason| (reason, FloatOutBoyBeeperAlert::Short(4)));

    // READY nags after 30 idle minutes, at most once per minute, and suppresses
    // the alert while pack voltage rises.
    if state.idle_ticks.older_than_secs(system_time_ticks, 1_800) {
        if state.nag_ticks.older_than_secs(system_time_ticks, 60) {
            state.nag_ticks.restart(system_time_ticks);
            let battery_voltage = state.all_data_payloads.motor_battery_voltage();
            if battery_voltage > state.idle_voltage {
                state.idle_voltage = battery_voltage;
            } else {
                alert = Some((FloatOutBoyBeepReason::Idle, FloatOutBoyBeeperAlert::Long(2)));
            }
        }
    } else {
        state.nag_ticks.restart(system_time_ticks);
        state.idle_voltage = BatteryVoltage::new(Voltage::ZERO);
    }
    alert
}

pub(super) struct TransitionPhase {
    pub(super) ride_state: FloatOutBoyRideState,
    pub(super) run_state: FloatOutBoyRunState,
    pub(super) beep_reason: FloatOutBoyBeepReason,
    pub(super) beeper_alert: Option<FloatOutBoyBeeperAlert>,
    pub(super) startup_became_ready: bool,
    pub(super) transition_effect: FloatOutBoyStateTransitionEffect,
    pub(super) ready_flywheel_stop: bool,
    pub(super) balance_pitch: Angle,
    pub(super) imu_pitch: Angle,
    pub(super) imu_roll: Angle,
    pub(super) motor_erpm: Rpm,
    pub(super) motor_acceleration: RpmPerSecond,
}

impl TransitionPhase {
    pub(super) fn set_adjustment(&mut self, adjustment: FloatOutBoySetpointAdjustment) {
        self.ride_state = self.ride_state.with_setpoint_adjustment(adjustment);
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct ImuRuntimeSnapshot {
    pub(super) is_ready: bool,
    pub(super) pitch: Angle,
    pub(super) roll: Angle,
    pub(super) yaw: Angle,
    pub(super) acceleration: vescpkg_rs::ImuAcceleration,
    pub(super) angular_rate: vescpkg_rs::ImuAngularRate,
}

impl ImuRuntimeSnapshot {
    pub(in crate::package) fn sample(imu: &impl Imu) -> Self {
        Self {
            is_ready: imu.is_ready(),
            pitch: imu.pitch(),
            roll: imu.roll(),
            yaw: imu.yaw(),
            acceleration: imu.acceleration(),
            angular_rate: imu.angular_rate(),
        }
    }
}

fn read_phase_attitude(
    state: &FloatOutBoyPackageState,
    mode: FloatOutBoyMode,
    imu: &ImuRuntimeSnapshot,
) -> (Angle, Angle) {
    if mode == FloatOutBoyMode::Flywheel {
        state.flywheel_attitude(mode, imu.pitch, imu.roll)
    } else {
        (imu.pitch, imu.roll)
    }
}

fn update_footpad_beeper(
    state: &mut FloatOutBoyPackageState,
    run_state: FloatOutBoyRunState,
    mode: FloatOutBoyMode,
    footpad_pressed: bool,
    motor_erpm: Rpm,
) -> Option<FloatOutBoyBeepReason> {
    let warning_erpm = if state.serialized_config.foot_beep_enabled() {
        Rpm::from_revolutions_per_minute(2_000.0)
    } else {
        Rpm::from_revolutions_per_minute(100_000.0)
    };
    if run_state == FloatOutBoyRunState::Running
        && mode != FloatOutBoyMode::Flywheel
        && !footpad_pressed
        && motor_erpm.abs() > warning_erpm
    {
        state.force_beeper_on();
        Some(FloatOutBoyBeepReason::Sensors)
    } else {
        state.release_beeper();
        None
    }
}

struct PhaseInputs {
    ride_state: FloatOutBoyRideState,
    run_state: FloatOutBoyRunState,
    startup_became_ready: bool,
    beep_reason: FloatOutBoyBeepReason,
    beeper_alert: Option<FloatOutBoyBeeperAlert>,
    imu_pitch: Angle,
    imu_roll: Angle,
    pitch_abs: Angle,
    roll_abs: Angle,
    motor_erpm: Rpm,
    footpad_pressed: bool,
}

fn prepare_phase_inputs(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    system_time_ticks: TimestampTicks,
) -> PhaseInputs {
    let mut ride_state = state.all_data_payloads.ride_state();
    let startup_became_ready =
        ride_state.run_state() == FloatOutBoyRunState::Startup && imu.is_ready;
    let run_state = if startup_became_ready {
        FloatOutBoyRunState::Ready
    } else {
        ride_state.run_state()
    };
    if run_state == FloatOutBoyRunState::Running {
        // `time_update` refreshes Float Out Boy's disengage and idle timers on every RUNNING loop
        // at `third_party/float-out-boy/src/time.c:38-43`.
        state.refresh_running_epochs(system_time_ticks);
    }

    let mut beep_reason = state.all_data_payloads.beep_reason();
    let mut beeper_alert = None;
    if startup_became_ready {
        let (startup_reason, startup_alert) = startup_ready_beep(state);
        beep_reason = startup_reason.unwrap_or(beep_reason);
        beeper_alert = Some(startup_alert);
    }

    let (imu_pitch, imu_roll) = read_phase_attitude(state, ride_state.mode(), imu);
    let pitch_abs = imu_pitch.abs();
    let roll_abs = imu_roll.abs();
    let (next_ride_state, darkride_alert) = state.darkride.refresh_state(
        ride_state,
        run_state,
        state.serialized_config.faults().darkride_enabled(),
        roll_abs,
        state.disengage_ticks,
        system_time_ticks,
    );
    ride_state = next_ride_state;
    beeper_alert = darkride_alert.or(beeper_alert);

    let motor_erpm = state.all_data_payloads.electrical_speed().rpm();
    let footpad_pressed = state.all_data_payloads.footpad().state().is_pressed();
    if let Some(reason) = update_footpad_beeper(
        state,
        run_state,
        ride_state.mode(),
        footpad_pressed,
        motor_erpm,
    ) {
        beep_reason = reason;
    }

    PhaseInputs {
        ride_state,
        run_state,
        startup_became_ready,
        beep_reason,
        beeper_alert,
        imu_pitch,
        imu_roll,
        pitch_abs,
        roll_abs,
        motor_erpm,
        footpad_pressed,
    }
}

fn evaluate_transition_phase(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    system_time_ticks: TimestampTicks,
    elapsed: VescSeconds,
) -> TransitionPhase {
    let inputs = prepare_phase_inputs(state, imu, system_time_ticks);
    let ride_state = inputs.ride_state;
    let mut run_state = inputs.run_state;

    // Float Out Boy normally uses its balance filter, while FLYWHEEL uses raw
    // pitch (`src/imu.c:35-41,56-58`).
    let balance_pitch = if ride_state.mode() == FloatOutBoyMode::Flywheel {
        inputs.imu_pitch
    } else {
        state.balance_filter.pitch()
    };
    let ready_flywheel_stop = run_state == FloatOutBoyRunState::Ready
        && ride_state.mode() == FloatOutBoyMode::Flywheel
        && state.flywheel.should_stop(inputs.footpad_pressed);
    if ready_flywheel_stop {
        state.prepare_flywheel_restore();
        run_state = state.all_data_payloads.ride_state().run_state();
    }
    let darkride_active =
        run_state == FloatOutBoyRunState::Running && ride_state.darkride().is_active();
    if run_state == FloatOutBoyRunState::Running
        && ride_state.setpoint_adjustment() != FloatOutBoySetpointAdjustment::Centering
    {
        state.reverse_stop.update(
            state.motor_distance,
            inputs.motor_erpm,
            state.runtime_board_setpoint,
            system_time_ticks,
            state.serialized_config.faults().reversestop_enabled(),
            elapsed,
        );
    }
    let can_engage = evaluate_can_engage(state, ride_state, system_time_ticks);
    let fault_outcome = if run_state == FloatOutBoyRunState::Running {
        let fault_inputs = FaultInputs {
            ride_state,
            pitch: inputs.imu_pitch,
            pitch_abs: inputs.pitch_abs,
            roll_abs: inputs.roll_abs,
            remote_setpoint_abs: state.all_data_payloads.setpoints().remote().abs(),
            motor_erpm: inputs.motor_erpm,
        };
        evaluate_running_faults(state, system_time_ticks, &fault_inputs, can_engage)
    } else {
        RunningFaultOutcome::None
    };
    let state_engage = !inputs.startup_became_ready
        && evaluate_ready_engagement(
            state,
            run_state,
            &ReadyEngagementInputs {
                ride_state,
                ready_flywheel_stop,
                can_engage,
                balance_pitch,
                roll_abs: inputs.roll_abs,
                motor_erpm: inputs.motor_erpm,
            },
            system_time_ticks,
        );
    let stop_condition = fault_outcome.stop_condition();
    let motor_acceleration = state.motor_kinematics.0.average();
    let transition = float_out_boy_state_transition(FloatOutBoyStateTransitionInput {
        previous: ride_state,
        run_state,
        ready_flywheel_stop,
        state_engage,
        stop_condition,
    });
    match transition.effect {
        FloatOutBoyStateTransitionEffect::Stopped => state.record_fault_stop(
            system_time_ticks,
            stop_condition,
            darkride_active,
            fault_outcome.flywheel_footpad_pressed(),
        ),
        FloatOutBoyStateTransitionEffect::Engaged => state.record_engage(system_time_ticks),
        FloatOutBoyStateTransitionEffect::Unchanged => {}
    }
    if run_state == FloatOutBoyRunState::Running
        && transition.effect != FloatOutBoyStateTransitionEffect::Stopped
    {
        state
            .darkride
            .note_running_tick(ride_state.darkride(), system_time_ticks);
    }

    TransitionPhase {
        ride_state: transition.ride_state,
        run_state,
        beep_reason: inputs.beep_reason,
        beeper_alert: inputs.beeper_alert,
        startup_became_ready: inputs.startup_became_ready,
        transition_effect: transition.effect,
        ready_flywheel_stop,
        balance_pitch,
        imu_pitch: inputs.imu_pitch,
        imu_roll: inputs.imu_roll,
        motor_erpm: inputs.motor_erpm,
        motor_acceleration,
    }
}

fn advance_running_control(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    system_time_ticks: TimestampTicks,
    phase: &mut TransitionPhase,
    elapsed: VescSeconds,
) -> bool {
    let signals = refresh_voc_and_hv_hysteresis(state, imu, system_time_ticks, elapsed);
    let above_duty_limit = state.all_data_payloads.duty_cycle().magnitude()
        > state.motor_config.duty_max_with_margin.ratio();
    let darkride = phase.ride_state.darkride();
    let mut board_setpoint = state.runtime_board_setpoint;
    match phase.ride_state.setpoint_adjustment() {
        FloatOutBoySetpointAdjustment::Centering => {
            state.trail_early_hv_status = super::EarlyHvPushbackStatus::Inactive;
            state.trail_early_hv_ticks.disarm();
            if board_setpoint.is_zero() {
                phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
            } else {
                let step = vescpkg_rs::angle_step(
                    state.serialized_config.startup().startup_speed(),
                    elapsed,
                );
                board_setpoint = vescpkg_rs::slew_toward(board_setpoint, Angle::ZERO, step);
            }
        }
        FloatOutBoySetpointAdjustment::ReverseStop => {
            state.trail_early_hv_status = super::EarlyHvPushbackStatus::Inactive;
            state.trail_early_hv_ticks.disarm();
            if state.reverse_stop.active() {
                board_setpoint = state.reverse_stop.setpoint();
            } else {
                phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
            }
        }
        FloatOutBoySetpointAdjustment::None
        | FloatOutBoySetpointAdjustment::PushbackSpeed
        | FloatOutBoySetpointAdjustment::PushbackDuty
        | FloatOutBoySetpointAdjustment::PushbackError
        | FloatOutBoySetpointAdjustment::PushbackHighVoltage
        | FloatOutBoySetpointAdjustment::PushbackLowVoltage
        | FloatOutBoySetpointAdjustment::PushbackTemperature => {
            advance_traction_or_protective(
                state,
                phase,
                &signals,
                &mut board_setpoint,
                above_duty_limit,
                (system_time_ticks, elapsed),
            );
        }
    }
    if phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected && above_duty_limit {
        let step = state.runtime_tiltback_return_step_elapsed(elapsed);
        board_setpoint = if step.is_positive() {
            vescpkg_rs::slew_toward(board_setpoint, Angle::ZERO, step)
        } else {
            Angle::ZERO
        };
    }
    state.runtime_board_setpoint = board_setpoint;
    let remote_setpoint = state.remote_control.update_input_tilt_elapsed(
        darkride.apply_sign(state.serialized_config.input_tilt_angle_limit()),
        elapsed,
    );
    let setpoints = if darkride.is_active() {
        RideModifierState::frozen_setpoints(board_setpoint, remote_setpoint)
    } else {
        state.ride_modifiers.advance_elapsed(
            &state.serialized_config,
            RideModifierInput {
                base_setpoint: board_setpoint,
                remote_setpoint,
                motor_erpm: phase.motor_erpm,
                wheelslip: phase.ride_state.wheelslip(),
            },
            elapsed,
        )
    };
    state.all_data_payloads.set_setpoints(setpoints);
    update_duty_warning(state, phase);
    above_duty_limit
}

/// Float Out Boy runtime refresh of IMU-derived state and control-loop faults.
///
/// C map: upstream `check_faults`, READY engage, startup reset, and traction
/// handling live in `third_party/float-out-boy/src/main.c:263-509`,
/// `third_party/float-out-boy/src/main.c:551-574`, `third_party/float-out-boy/src/main.c:760-775`,
/// `third_party/float-out-boy/src/main.c:833-838`, and `third_party/float-out-boy/src/main.c:957-1067`.
pub(super) fn refresh(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    system_time_ticks: TimestampTicks,
    elapsed: VescSeconds,
) -> bool {
    let mut phase = evaluate_transition_phase(state, imu, system_time_ticks, elapsed);
    let reset_runtime = phase.startup_became_ready
        || phase.transition_effect == FloatOutBoyStateTransitionEffect::Engaged;
    if reset_runtime {
        // Upstream `reset_runtime_vars` clears control-loop history and seeds only
        // the board setpoint from the current balance pitch.
        state.balance_loop.reset_pid();
        state.balance_loop.softstart_pid_limit = MotorCurrent::new(Current::ZERO);
        state.reverse_stop.reset(state.motor_distance);
        state.motor_kinematics.0.reset_acceleration();
        state.motor_current_filter.reset();
        state.traction_control = false;
        state.remote_control.reset_runtime_vars();
        state.ride_modifiers.reset();
        let balance_pitch = phase.balance_pitch;
        state.runtime_board_setpoint = balance_pitch;
        state.all_data_payloads.reset_runtime_outputs(balance_pitch);
    }

    // Recorder and live observer must see exactly the same acquisition interval.
    let trail_elapsed = state.trail_interval.unwrap_or(elapsed);
    if phase.run_state == FloatOutBoyRunState::Running
        && phase.transition_effect == FloatOutBoyStateTransitionEffect::Unchanged
    {
        let above_duty_limit =
            advance_running_control(state, imu, system_time_ticks, &mut phase, elapsed);
        update_trail_control(state, imu, &phase, trail_elapsed, above_duty_limit);
    } else {
        reset_trail_runtime_state(state);
    }
    if state.data_recorder_profile
        == float_out_boy_protocol::trail_telemetry::DataRecorderProfile::TrailContactInput
    {
        sample_trail_contact_from_runtime(state, imu, &phase, trail_elapsed);
    }

    if !phase.startup_became_ready
        && let Some((reason, alert)) = refresh_ready_alert(
            state,
            phase.run_state,
            phase.ready_flywheel_stop,
            system_time_ticks,
        )
    {
        phase.beep_reason = reason;
        phase.beeper_alert = Some(alert);
    }
    if let Some(alert) = phase.beeper_alert {
        state.alert_beeper(alert);
    }

    // C publishes the just-refreshed `imu.balance_pitch` through app-data;
    // normal mode comes from the balance filter at `third_party/float-out-boy/src/imu.c:35-41`,
    // while FLYWHEEL mirrors raw pitch at `third_party/float-out-boy/src/imu.c:56-58`.
    let beep_reason = state.resolve_alert_beep_reason(phase.beep_reason);
    state.all_data_payloads.update_imu_runtime_fields(
        phase.balance_pitch,
        phase.imu_roll,
        phase.imu_pitch,
        phase.ride_state,
        beep_reason,
    );
    record_trail_telemetry_tick(state);
    phase.ready_flywheel_stop
}
