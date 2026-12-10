use super::super::darkride::DarkRide;
use super::super::limits::{
    MOVING_FAULT_ROLL, REMOTE_SETPOINT_FAULT_ANGLE, push_start, quick_stop,
};
use super::super::reverse_stop::ReverseStop;
use super::super::{
    Angle, FloatOutBoyBeeperAlert, FloatOutBoyChargingState, FloatOutBoyFootpadState,
    FloatOutBoyMode, FloatOutBoyPackageState, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyStopCondition, Rpm, TimestampTicks,
};
use super::{pack_voltage_threshold, startup_ready_beep_count};
use crate::protocol::{FloatOutBoyBeepReason, FloatOutBoyRideState};
use vescpkg_rs::prelude::Voltage;

pub(super) struct FaultInputs {
    pub(super) ride_state: FloatOutBoyRideState,
    pub(super) pitch: Angle,
    pub(super) pitch_abs: Angle,
    pub(super) roll_abs: Angle,
    pub(super) remote_setpoint_abs: Angle,
    pub(super) motor_erpm: Rpm,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum RunningFaultOutcome {
    None,
    Stop(FloatOutBoyStopCondition),
    FlywheelFootpad,
}

impl RunningFaultOutcome {
    pub(super) const fn stop_condition(self) -> Option<FloatOutBoyStopCondition> {
        match self {
            Self::None => None,
            Self::Stop(condition) => Some(condition),
            Self::FlywheelFootpad => Some(FloatOutBoyStopCondition::SwitchHalf),
        }
    }

    pub(super) const fn flywheel_footpad_pressed(self) -> bool {
        match self {
            Self::FlywheelFootpad => true,
            Self::None | Self::Stop(_) => false,
        }
    }
}

pub(super) fn evaluate_can_engage(
    state: &FloatOutBoyPackageState,
    ride_state: FloatOutBoyRideState,
    system_time_ticks: TimestampTicks,
) -> bool {
    let faults = state.serialized_config.faults();
    let startup = state.serialized_config.startup();
    let footpad = state.all_data_payloads.footpad().state();
    let flywheel = ride_state.mode() == FloatOutBoyMode::Flywheel;
    let single_footpad = match footpad {
        FloatOutBoyFootpadState::Left | FloatOutBoyFootpadState::Right => true,
        FloatOutBoyFootpadState::None | FloatOutBoyFootpadState::Both => false,
    };
    let simple_start = startup.simplestart_enabled()
        && (state.disengage_ticks.older_than_secs(system_time_ticks, 2)
            || !state.engage_ticks.older_than_secs(system_time_ticks, 1));
    ride_state.charging() == FloatOutBoyChargingState::NotCharging
        && state.imu_timeout.data_settled(system_time_ticks)
        && (footpad == FloatOutBoyFootpadState::Both
            || (single_footpad && (faults.dual_switch() || simple_start))
            || flywheel)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn evaluate_upright_faults(
    state: &mut FloatOutBoyPackageState,
    system_time_ticks: TimestampTicks,
    input: &FaultInputs,
    can_engage: bool,
) -> Option<RunningFaultOutcome> {
    let faults = state.serialized_config.faults();
    let footpad = state.all_data_payloads.footpad().state();
    let flywheel = input.ride_state.mode() == FloatOutBoyMode::Flywheel;
    let half_erpm = faults.adc_half_erpm().rpm();

    let switch_open = !footpad.is_pressed() && !flywheel;
    if switch_open {
        let switch_faults_disabled = faults.moving_faults_disabled()
            && input.motor_erpm > half_erpm * 2.0
            && input.roll_abs < MOVING_FAULT_ROLL;
        if !switch_faults_disabled
            && (state
                .faults
                .switch
                .older_than(system_time_ticks, faults.switch_full_delay())
                || (input.motor_erpm.abs() < half_erpm * 6.0
                    && state
                        .faults
                        .switch
                        .older_than(system_time_ticks, faults.switch_half_delay())))
        {
            return Some(RunningFaultOutcome::Stop(
                FloatOutBoyStopCondition::SwitchFull,
            ));
        }
    } else {
        state.faults.switch.restart(system_time_ticks);
    }

    if input.ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::ReverseStop
        && let Some(stop_condition) = state
            .reverse_stop
            .check_fault(footpad.is_pressed(), system_time_ticks)
    {
        return Some(RunningFaultOutcome::Stop(stop_condition));
    }

    if switch_open
        && faults.quickstop_enabled()
        && input.motor_erpm.abs() < quick_stop::STOPPED_ERPM
        && input.pitch_abs > quick_stop::PITCH
        && input.remote_setpoint_abs < REMOTE_SETPOINT_FAULT_ANGLE
        && (input.pitch >= Angle::ZERO) == (input.motor_erpm >= Rpm::ZERO)
    {
        return Some(RunningFaultOutcome::Stop(
            FloatOutBoyStopCondition::QuickStop,
        ));
    }

    if !faults.dual_switch() && !can_engage && input.motor_erpm.abs() < half_erpm {
        if state
            .faults
            .switch_half
            .older_than(system_time_ticks, faults.switch_half_delay())
        {
            return Some(RunningFaultOutcome::Stop(
                FloatOutBoyStopCondition::SwitchHalf,
            ));
        }
    } else {
        state.faults.switch_half.restart(system_time_ticks);
    }

    // Check flywheel footpad abort ahead of roll faults so releasing the pad
    // after a simultaneous roll expiry still restores normal mode on READY.
    if flywheel && footpad.is_pressed() {
        return Some(RunningFaultOutcome::FlywheelFootpad);
    }

    if input.roll_abs > faults.roll_angle() {
        if state
            .faults
            .angle_roll
            .older_than(system_time_ticks, faults.roll_delay())
        {
            return Some(RunningFaultOutcome::Stop(FloatOutBoyStopCondition::Roll));
        }
    } else {
        state.faults.angle_roll.restart(system_time_ticks);
    }
    // Preserve Float Out Boy's immediate 100..135 deg upright roll stop even when
    // `roll_angle` is configured below 100 deg; C Refloat (`src/main.c:434-443`)
    // places this band check inside the `else` branch above.
    if DarkRide::upright_roll_fault(faults.darkride_enabled(), input.roll_abs) {
        return Some(RunningFaultOutcome::Stop(FloatOutBoyStopCondition::Roll));
    }

    None
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn evaluate_running_faults(
    state: &mut FloatOutBoyPackageState,
    system_time_ticks: TimestampTicks,
    input: &FaultInputs,
    can_engage: bool,
) -> RunningFaultOutcome {
    if input.ride_state.darkride().is_active() {
        // Restart the upright half-switch timer while darkride is active so
        // returning upright does not trip a stale immediate half-switch stop
        // (C Refloat `src/main.c:331-362` leaves `fault_switch_half_timer` untouched).
        state.faults.switch_half.restart(system_time_ticks);
        if let Some(stop_condition) = state.darkride.evaluate_active_fault(
            input.motor_erpm,
            input.ride_state.wheelslip(),
            can_engage,
            system_time_ticks,
            &mut state.faults.switch,
            &mut state.faults.angle_roll,
        ) {
            return RunningFaultOutcome::Stop(stop_condition);
        }
    } else if let Some(outcome) =
        evaluate_upright_faults(state, system_time_ticks, input, can_engage)
    {
        return outcome;
    }

    let faults = state.serialized_config.faults();
    if input.pitch_abs > faults.pitch_angle()
        && input.remote_setpoint_abs < REMOTE_SETPOINT_FAULT_ANGLE
    {
        if state
            .faults
            .angle_pitch
            .older_than(system_time_ticks, faults.pitch_delay())
        {
            return RunningFaultOutcome::Stop(FloatOutBoyStopCondition::Pitch);
        }
    } else {
        state.faults.angle_pitch.restart(system_time_ticks);
    }

    RunningFaultOutcome::None
}

const DIRTY_LANDING_PITCH_MARGIN_DEGREES: u8 = 10;

pub(super) fn startup_ready_beep(
    state: &FloatOutBoyPackageState,
) -> (Option<FloatOutBoyBeepReason>, FloatOutBoyBeeperAlert) {
    let warning_threshold = pack_voltage_threshold(
        state.serialized_config.low_voltage_threshold(),
        state.motor_config.battery_cell_count,
    ) + Voltage::from_volts(5.0);
    let battery_voltage = state.all_data_payloads.motor_battery_voltage().voltage();
    let reason = (battery_voltage < warning_threshold).then_some(FloatOutBoyBeepReason::LowBattery);
    let alert =
        FloatOutBoyBeeperAlert::Long(startup_ready_beep_count(warning_threshold, battery_voltage));
    (reason, alert)
}

pub(super) struct ReadyEngagementInputs {
    pub(super) ride_state: FloatOutBoyRideState,
    pub(super) ready_flywheel_stop: bool,
    pub(super) can_engage: bool,
    pub(super) balance_pitch: Angle,
    pub(super) roll_abs: Angle,
    pub(super) motor_erpm: Rpm,
}

pub(super) fn evaluate_ready_engagement(
    state: &FloatOutBoyPackageState,
    run_state: FloatOutBoyRunState,
    input: &ReadyEngagementInputs,
    system_time_ticks: TimestampTicks,
) -> bool {
    if run_state != FloatOutBoyRunState::Ready
        || input.ready_flywheel_stop
        || state.config_persistence_blocks_engagement()
    {
        return false;
    }
    let faults = state.serialized_config.faults();
    let startup = state.serialized_config.startup();
    let dirty_landing_margin = startup.dirty_landings_enabled()
        && state
            .faults
            .dirty_landing_window_open(system_time_ticks, input.ride_state.stop_condition());
    let pitch_tolerance = startup.pitch_tolerance()
        + Angle::from_degrees(f32::from(
            u8::from(dirty_landing_margin).saturating_mul(DIRTY_LANDING_PITCH_MARGIN_DEGREES),
        ));
    let roll_tolerance = startup.roll_tolerance();
    let balance_pitch_abs = input.balance_pitch.abs();

    let ready_engage =
        input.can_engage && balance_pitch_abs < pitch_tolerance && input.roll_abs < roll_tolerance;
    let ready_darkride = DarkRide::can_engage_ready(
        input.ride_state,
        state.imu_timeout.data_settled(system_time_ticks),
        balance_pitch_abs,
        pitch_tolerance,
        input.roll_abs,
        roll_tolerance,
        state.disengage_ticks,
        system_time_ticks,
    );
    let ready_push_start = startup.pushstart_enabled()
        && input.motor_erpm.abs() > push_start::ERPM_MIN
        && input.can_engage
        && balance_pitch_abs < push_start::ANGLE
        && input.roll_abs < push_start::ANGLE
        && !ReverseStop::blocks_push_start(faults.reversestop_enabled(), input.motor_erpm);
    ready_engage || ready_darkride || ready_push_start
}
