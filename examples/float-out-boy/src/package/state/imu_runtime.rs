use super::BatteryVoltage;
use super::darkride::DarkRide;
use super::limits::{
    MOVING_FAULT_ROLL, REMOTE_SETPOINT_FAULT_ANGLE, push_start, quick_stop, traction_loss,
};
use super::reverse_stop::ReverseStop;
use super::{
    Angle, Current, FloatOutBoyBeeperAlert, FloatOutBoyChargingState, FloatOutBoyFootpadState,
    FloatOutBoyMode, FloatOutBoyPackageState, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyStateTransitionAction, FloatOutBoyStateTransitionEffect,
    FloatOutBoyStateTransitionInput, FloatOutBoyStopCondition, FloatOutBoyStopReason,
    FloatOutBoyWheelSlipState, Imu, RideModifierInput, Rpm, SystemInstant,
    float_out_boy_state_transition,
};
use crate::protocol::saturating_trunc_f32_to_u8;
use crate::protocol::{FloatOutBoyBeepReason, FloatOutBoyRideState};
use vescpkg_rs::BmsFaults;
use vescpkg_rs::TickDuration;
use vescpkg_rs::{BatteryCellCount, Temperature, VescSeconds, Voltage};

fn pack_voltage_threshold(
    configured: Voltage,
    battery_cell_count: Option<BatteryCellCount>,
) -> Voltage {
    if configured.as_volts() < 10.0 {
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
    system_time_ticks: SystemInstant,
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
    if system_time_ticks.wrapping_duration_since(state.idle_ticks)
        > TickDuration::saturating_from_secs(1_800)
    {
        if system_time_ticks.wrapping_duration_since(state.nag_ticks)
            > TickDuration::saturating_from_secs(60)
        {
            state.nag_ticks = system_time_ticks;
            let battery_voltage = state.all_data_payloads.motor_battery_voltage();
            if battery_voltage > state.idle_voltage {
                state.idle_voltage = battery_voltage;
            } else if alert.is_none() {
                alert = Some((FloatOutBoyBeepReason::Idle, FloatOutBoyBeeperAlert::Long(2)));
            }
        }
    } else {
        state.nag_ticks = system_time_ticks;
        state.idle_voltage = BatteryVoltage::new(Voltage::ZERO);
    }
    alert
}

struct TransitionPhase {
    ride_state: FloatOutBoyRideState,
    run_state: FloatOutBoyRunState,
    beep_reason: FloatOutBoyBeepReason,
    beeper_alert: Option<FloatOutBoyBeeperAlert>,
    startup_became_ready: bool,
    transition_effect: FloatOutBoyStateTransitionEffect,
    ready_flywheel_stop: bool,
    balance_pitch: Angle,
    imu_pitch: Angle,
    imu_roll: Angle,
    motor_erpm: Rpm,
    motor_acceleration: vescpkg_rs::RpmPerSecond,
}

impl TransitionPhase {
    fn set_adjustment(&mut self, adjustment: FloatOutBoySetpointAdjustment) {
        self.ride_state = self.ride_state.with_setpoint_adjustment(adjustment);
    }
}

struct FaultInputs {
    ride_state: FloatOutBoyRideState,
    pitch: Angle,
    pitch_abs: Angle,
    roll_abs: Angle,
    remote_setpoint_abs: Angle,
    motor_erpm: Rpm,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RunningFaultOutcome {
    None,
    Stop(FloatOutBoyStopCondition),
    FlywheelFootpad,
}

impl RunningFaultOutcome {
    const fn stop_condition(self) -> Option<FloatOutBoyStopCondition> {
        match self {
            Self::None | Self::FlywheelFootpad => None,
            Self::Stop(condition) => Some(condition),
        }
    }

    const fn flywheel_footpad_pressed(self) -> bool {
        match self {
            Self::FlywheelFootpad => true,
            Self::None | Self::Stop(_) => false,
        }
    }
}

fn evaluate_can_engage(
    state: &FloatOutBoyPackageState,
    ride_state: FloatOutBoyRideState,
    system_time_ticks: SystemInstant,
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
        && (system_time_ticks.wrapping_duration_since(state.disengage_ticks)
            > TickDuration::saturating_from_secs(2)
            || system_time_ticks.wrapping_duration_since(state.engage_ticks)
                <= TickDuration::saturating_from_secs(1));
    ride_state.charging() == FloatOutBoyChargingState::NotCharging
        && state.imu_timeout.data_settled(system_time_ticks)
        && (footpad == FloatOutBoyFootpadState::Both
            || (single_footpad && (faults.dual_switch() || simple_start))
            || flywheel)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn evaluate_upright_faults(
    state: &mut FloatOutBoyPackageState,
    system_time_ticks: SystemInstant,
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
            && (system_time_ticks.wrapping_duration_since(state.faults.switch)
                > faults.switch_full_delay().saturating_to_ticks()
                || (input.motor_erpm.abs() < half_erpm * 6.0
                    && system_time_ticks.wrapping_duration_since(state.faults.switch)
                        > faults.switch_half_delay().saturating_to_ticks()))
        {
            return Some(RunningFaultOutcome::Stop(
                FloatOutBoyStopCondition::SwitchFull,
            ));
        }
    } else {
        state.faults.switch = system_time_ticks;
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

    if input.ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::ReverseStop
        && let Some(stop_condition) = state
            .reverse_stop
            .check_fault(footpad.is_pressed(), system_time_ticks)
    {
        return Some(RunningFaultOutcome::Stop(stop_condition));
    }

    if !faults.dual_switch() && !can_engage && input.motor_erpm.abs() < half_erpm {
        if system_time_ticks.wrapping_duration_since(state.faults.switch_half)
            > faults.switch_half_delay().saturating_to_ticks()
        {
            return Some(RunningFaultOutcome::Stop(
                FloatOutBoyStopCondition::SwitchHalf,
            ));
        }
    } else {
        state.faults.switch_half = system_time_ticks;
    }

    // Check flywheel footpad abort ahead of roll faults so releasing the pad
    // after a simultaneous roll expiry still restores normal mode on READY.
    if flywheel && footpad.is_pressed() {
        return Some(RunningFaultOutcome::FlywheelFootpad);
    }

    if input.roll_abs > faults.roll_angle() {
        if system_time_ticks.wrapping_duration_since(state.faults.angle_roll)
            > faults.roll_delay().saturating_to_ticks()
        {
            return Some(RunningFaultOutcome::Stop(FloatOutBoyStopCondition::Roll));
        }
    } else {
        state.faults.angle_roll = system_time_ticks;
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
fn evaluate_running_faults(
    state: &mut FloatOutBoyPackageState,
    system_time_ticks: SystemInstant,
    input: &FaultInputs,
    can_engage: bool,
) -> RunningFaultOutcome {
    if input.ride_state.darkride().is_active() {
        // Restart the upright half-switch timer while darkride is active so
        // returning upright does not trip a stale immediate half-switch stop
        // (C Refloat `src/main.c:331-362` leaves `fault_switch_half_timer` untouched).
        state.faults.switch_half = system_time_ticks;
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
        if system_time_ticks.wrapping_duration_since(state.faults.angle_pitch)
            > faults.pitch_delay().saturating_to_ticks()
        {
            return RunningFaultOutcome::Stop(FloatOutBoyStopCondition::Pitch);
        }
    } else {
        state.faults.angle_pitch = system_time_ticks;
    }

    RunningFaultOutcome::None
}

const DIRTY_LANDING_PITCH_MARGIN_DEGREES: u8 = 10;

fn startup_ready_beep(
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

struct ReadyEngagementInputs {
    ride_state: FloatOutBoyRideState,
    ready_flywheel_stop: bool,
    can_engage: bool,
    balance_pitch: Angle,
    roll_abs: Angle,
    motor_erpm: Rpm,
}

fn evaluate_ready_engagement(
    state: &FloatOutBoyPackageState,
    run_state: FloatOutBoyRunState,
    input: &ReadyEngagementInputs,
    system_time_ticks: SystemInstant,
) -> bool {
    if run_state != FloatOutBoyRunState::Ready
        || input.ready_flywheel_stop
        || state.config_persistence_blocks_engagement()
    {
        return false;
    }
    let faults = state.serialized_config.faults();
    let startup = state.serialized_config.startup();
    let dirty_landing_margin = input.ride_state.mode() != FloatOutBoyMode::Flywheel
        && startup.dirty_landings_enabled()
        && state
            .faults
            .dirty_landing_window_open(system_time_ticks, input.ride_state.stop_condition());
    let pitch_tolerance = startup.pitch_tolerance()
        + Angle::from_degrees(f32::from(
            u8::from(dirty_landing_margin).saturating_mul(DIRTY_LANDING_PITCH_MARGIN_DEGREES),
        ));
    let roll_tolerance = startup.roll_tolerance();
    let balance_pitch_abs = input.balance_pitch.abs();

    let ready_engage = !input.ready_flywheel_stop
        && input.can_engage
        && balance_pitch_abs < pitch_tolerance
        && input.roll_abs < roll_tolerance;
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

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct ImuRuntimeSnapshot {
    pub(super) is_ready: bool,
    pub(super) pitch: Angle,
    pub(super) roll: Angle,
    pub(super) yaw: Angle,
}

impl ImuRuntimeSnapshot {
    pub(in crate::package) fn sample(imu: &impl Imu) -> Self {
        Self {
            is_ready: imu.is_ready(),
            pitch: imu.pitch(),
            roll: imu.roll(),
            yaw: imu.yaw(),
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
    system_time_ticks: SystemInstant,
    elapsed: VescSeconds,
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
    state.ride_modifiers.aggregate_yaw(
        imu.yaw,
        elapsed,
        state.frequency_trackers.main.filter_frequency(),
    );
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

fn select_transition_action(
    fault_outcome: RunningFaultOutcome,
    state_engage: bool,
    ready_flywheel_stop: bool,
) -> FloatOutBoyStateTransitionAction {
    let stop_reason = fault_outcome
        .stop_condition()
        .and_then(FloatOutBoyStopReason::from_condition);
    match (
        stop_reason,
        fault_outcome.flywheel_footpad_pressed(),
        state_engage,
        ready_flywheel_stop,
    ) {
        (Some(reason), true, _, _) => {
            FloatOutBoyStateTransitionAction::StopAndAbortFlywheel(reason)
        }
        (Some(reason), false, _, _) => FloatOutBoyStateTransitionAction::Stop(reason),
        (None, true, _, _) => FloatOutBoyStateTransitionAction::FlywheelFootpadStop,
        (None, false, true, _) => FloatOutBoyStateTransitionAction::Engage,
        (None, false, false, true) => FloatOutBoyStateTransitionAction::RestoreFlywheel,
        (None, false, false, false) => FloatOutBoyStateTransitionAction::None,
    }
}

fn evaluate_transition_phase(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    system_time_ticks: SystemInstant,
    elapsed: VescSeconds,
) -> TransitionPhase {
    let inputs = prepare_phase_inputs(state, imu, system_time_ticks, elapsed);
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
        && state.flywheel.should_stop(inputs.footpad_pressed)
        && !state.config_eeprom_operation_in_progress();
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
    let action = select_transition_action(fault_outcome, state_engage, ready_flywheel_stop);
    let motor_acceleration = state.motor_kinematics.0.average();
    let transition = float_out_boy_state_transition(FloatOutBoyStateTransitionInput {
        previous: ride_state,
        run_state,
        action,
    });
    match transition.effect {
        FloatOutBoyStateTransitionEffect::Stopped => state.record_fault_stop(
            system_time_ticks,
            action.stop_condition(),
            darkride_active,
            action.aborts_flywheel(),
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MotorTemperatureWarning {
    WarningOnly(FloatOutBoyBeepReason),
    Tiltback(FloatOutBoyBeepReason),
}

struct ProtectionSignals {
    high_voltage_threshold: Voltage,
    low_voltage_threshold: Voltage,
    battery_voltage: Voltage,
    bms_faults: BmsFaults,
    bms_temperature_reason: Option<FloatOutBoyBeepReason>,
    motor_temperature_warning: Option<MotorTemperatureWarning>,
}

impl ProtectionSignals {
    const fn has_bms_fault(&self, fault: BmsFaults) -> bool {
        self.bms_faults.contains(fault)
    }
}

fn protection_signals(state: &FloatOutBoyPackageState) -> ProtectionSignals {
    use FloatOutBoyBeepReason as Reason;

    let bms_faults = state.bms.faults();
    let bms_temperature_reason = [
        (
            BmsFaults::CELL_OVER_TEMPERATURE,
            Reason::CellOverTemperature,
        ),
        (
            BmsFaults::CELL_UNDER_TEMPERATURE,
            Reason::CellUnderTemperature,
        ),
        (BmsFaults::BMS_OVER_TEMPERATURE, Reason::BmsOverTemperature),
    ]
    .into_iter()
    .find_map(|(fault, reason)| bms_faults.contains(fault).then_some(reason));
    let warning_margin = Temperature::from_degrees_celsius(3.0);
    let tiltback_margin = Temperature::from_degrees_celsius(1.0);
    let motor_config = state.motor_config;
    let motor_temperature_warning = [
        (
            state.mosfet_temperature.temperature(),
            motor_config.mosfet_temperature_limit_start.temperature() - warning_margin,
            Reason::MosfetTemperature,
        ),
        (
            state.motor_temperature.temperature(),
            motor_config.motor_temperature_limit_start.temperature() - warning_margin,
            Reason::MotorTemperature,
        ),
    ]
    .into_iter()
    .find_map(|(temperature, threshold, reason)| {
        if temperature > threshold + tiltback_margin {
            Some(MotorTemperatureWarning::Tiltback(reason))
        } else if temperature > threshold {
            Some(MotorTemperatureWarning::WarningOnly(reason))
        } else {
            None
        }
    });
    ProtectionSignals {
        high_voltage_threshold: pack_voltage_threshold(
            state.serialized_config.high_voltage_threshold(),
            motor_config.battery_cell_count,
        ),
        low_voltage_threshold: pack_voltage_threshold(
            state.serialized_config.low_voltage_threshold(),
            motor_config.battery_cell_count,
        ),
        battery_voltage: state.all_data_payloads.motor_battery_voltage().voltage(),
        bms_faults,
        bms_temperature_reason,
        motor_temperature_warning,
    }
}

fn directional_angle(angle: Angle, motor_erpm: Rpm) -> Angle {
    if motor_erpm.is_positive() {
        angle
    } else {
        -angle
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum ProtectiveAlertAction {
    HoldCurrent,
    ReturnToZero,
    Tiltback {
        adjustment: FloatOutBoySetpointAdjustment,
        target: Angle,
    },
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum ProtectiveDecision {
    DutyPushback {
        target: Angle,
    },
    FlywheelDutyPushback {
        target: Angle,
    },
    SpeedPushback {
        target: Angle,
    },
    Alert {
        action: ProtectiveAlertAction,
        beep_reason: FloatOutBoyBeepReason,
        beeper_alert: FloatOutBoyBeeperAlert,
    },
    ClearPushback,
    ReturnToZero,
}

fn exceeds_low_voltage_sag_ratio(voltage_delta: Voltage, motor_current: Current) -> bool {
    // Preserve upstream C operation order (`(v_diff * 20.0f / current) > 1.0f`)
    // rather than multiplying current by inexact `0.05_f32` ohms.
    voltage_delta.as_volts() * 20.0 / motor_current.as_amps() > 1.0
}

fn select_high_voltage_decision(
    state: &FloatOutBoyPackageState,
    phase: &TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: SystemInstant,
    duty: f32,
) -> Option<ProtectiveDecision> {
    if !(duty > 0.05
        && (signals.battery_voltage > signals.high_voltage_threshold
            || signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE)))
    {
        return None;
    }
    let beep_reason = if signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE) {
        FloatOutBoyBeepReason::CellHighVoltage
    } else {
        FloatOutBoyBeepReason::HighVoltage
    };
    let tiltback = system_time_ticks.wrapping_duration_since(state.high_voltage_ticks)
        > TickDuration::saturating_from_millis(500)
        || signals.battery_voltage > signals.high_voltage_threshold + Voltage::from_volts(1.0)
        || signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE);
    let action = if tiltback {
        ProtectiveAlertAction::Tiltback {
            adjustment: FloatOutBoySetpointAdjustment::PushbackHighVoltage,
            target: directional_angle(
                state.serialized_config.high_voltage_pushback_angle(),
                phase.motor_erpm,
            ),
        }
    } else {
        ProtectiveAlertAction::HoldCurrent
    };
    Some(ProtectiveDecision::Alert {
        action,
        beep_reason,
        beeper_alert: FloatOutBoyBeeperAlert::Short(3),
    })
}

fn select_voltage_or_temp_decision(
    state: &FloatOutBoyPackageState,
    phase: &TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: SystemInstant,
    duty: f32,
) -> Option<ProtectiveDecision> {
    if let Some(decision) =
        select_high_voltage_decision(state, phase, signals, system_time_ticks, duty)
    {
        return Some(decision);
    }
    if signals.has_bms_fault(BmsFaults::CONNECTION) {
        return Some(ProtectiveDecision::Alert {
            action: ProtectiveAlertAction::Tiltback {
                adjustment: FloatOutBoySetpointAdjustment::PushbackError,
                target: directional_angle(
                    state.serialized_config.high_voltage_pushback_angle(),
                    phase.motor_erpm,
                ),
            },
            beep_reason: FloatOutBoyBeepReason::BmsConnection,
            beeper_alert: FloatOutBoyBeeperAlert::Long(3),
        });
    }
    if let Some(warning) = signals.motor_temperature_warning {
        let (beep_reason, action) = match warning {
            MotorTemperatureWarning::WarningOnly(reason) => {
                (reason, ProtectiveAlertAction::HoldCurrent)
            }
            MotorTemperatureWarning::Tiltback(reason) => (
                reason,
                ProtectiveAlertAction::Tiltback {
                    adjustment: FloatOutBoySetpointAdjustment::PushbackTemperature,
                    target: directional_angle(
                        state.serialized_config.low_voltage_pushback_angle(),
                        phase.motor_erpm,
                    ),
                },
            ),
        };
        return Some(ProtectiveDecision::Alert {
            action,
            beep_reason,
            beeper_alert: FloatOutBoyBeeperAlert::Long(3),
        });
    }
    if let Some(reason) = signals.bms_temperature_reason {
        return Some(ProtectiveDecision::Alert {
            action: ProtectiveAlertAction::Tiltback {
                adjustment: FloatOutBoySetpointAdjustment::PushbackTemperature,
                target: directional_angle(
                    state.serialized_config.low_voltage_pushback_angle(),
                    phase.motor_erpm,
                ),
            },
            beep_reason: reason,
            beeper_alert: FloatOutBoyBeeperAlert::Long(3),
        });
    }
    if duty > 0.05
        && (signals.has_bms_fault(BmsFaults::CELL_UNDER_VOLTAGE)
            || signals.battery_voltage < signals.low_voltage_threshold)
    {
        let beep_reason = if signals.has_bms_fault(BmsFaults::CELL_UNDER_VOLTAGE) {
            FloatOutBoyBeepReason::CellLowVoltage
        } else {
            FloatOutBoyBeepReason::LowVoltage
        };
        let voltage_delta = signals.low_voltage_threshold - signals.battery_voltage;
        let motor_current = state
            .all_data_payloads
            .directional_motor_current()
            .current()
            .abs();
        let tiltback = voltage_delta > Voltage::from_volts(2.0)
            || motor_current < Current::from_amps(5.0)
            || exceeds_low_voltage_sag_ratio(voltage_delta, motor_current)
            || signals.has_bms_fault(BmsFaults::CELL_UNDER_VOLTAGE);
        let action = if tiltback {
            ProtectiveAlertAction::Tiltback {
                adjustment: FloatOutBoySetpointAdjustment::PushbackLowVoltage,
                target: directional_angle(
                    state.serialized_config.low_voltage_pushback_angle(),
                    phase.motor_erpm,
                ),
            }
        } else {
            ProtectiveAlertAction::ReturnToZero
        };
        return Some(ProtectiveDecision::Alert {
            action,
            beep_reason,
            beeper_alert: FloatOutBoyBeeperAlert::Short(3),
        });
    }
    None
}

fn select_protective_setpoint(
    state: &FloatOutBoyPackageState,
    phase: &TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: SystemInstant,
) -> ProtectiveDecision {
    let duty = state.all_data_payloads.duty_cycle().ratio().as_ratio();
    if duty > state.runtime_duty_pushback_threshold().as_ratio() {
        let target = directional_angle(state.runtime_duty_pushback_angle(), phase.motor_erpm);
        return match phase.ride_state.mode() {
            FloatOutBoyMode::Flywheel => ProtectiveDecision::FlywheelDutyPushback { target },
            FloatOutBoyMode::Normal | FloatOutBoyMode::HandTest => {
                ProtectiveDecision::DutyPushback { target }
            }
        };
    }
    if let Some(decision) =
        select_voltage_or_temp_decision(state, phase, signals, system_time_ticks, duty)
    {
        return decision;
    }
    let speed = state.all_data_payloads.vehicle_speed().speed();
    let threshold = state.serialized_config.speed_pushback_threshold();
    if threshold.is_positive() && speed.abs() > threshold {
        return ProtectiveDecision::SpeedPushback {
            target: if speed.is_positive() {
                state.runtime_duty_pushback_angle()
            } else {
                -state.runtime_duty_pushback_angle()
            },
        };
    }
    if phase.ride_state.setpoint_adjustment().is_pushback() {
        ProtectiveDecision::ClearPushback
    } else {
        ProtectiveDecision::ReturnToZero
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn apply_protective_setpoint(
    state: &FloatOutBoyPackageState,
    phase: &mut TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: SystemInstant,
    target: &mut Angle,
) {
    match select_protective_setpoint(state, phase, signals, system_time_ticks) {
        ProtectiveDecision::DutyPushback { target: pushback } => {
            phase.set_adjustment(FloatOutBoySetpointAdjustment::PushbackDuty);
            *target = pushback;
        }
        ProtectiveDecision::FlywheelDutyPushback { target: pushback } => {
            *target = pushback;
        }
        ProtectiveDecision::SpeedPushback { target: pushback } => {
            phase.set_adjustment(FloatOutBoySetpointAdjustment::PushbackSpeed);
            *target = pushback;
            phase.beep_reason = FloatOutBoyBeepReason::Speed;
        }
        ProtectiveDecision::Alert {
            action,
            beep_reason,
            beeper_alert,
        } => {
            phase.beep_reason = beep_reason;
            phase.beeper_alert = Some(beeper_alert);
            match action {
                ProtectiveAlertAction::HoldCurrent => {
                    phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
                }
                ProtectiveAlertAction::ReturnToZero => {
                    phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
                    *target = Angle::ZERO;
                }
                ProtectiveAlertAction::Tiltback {
                    adjustment,
                    target: pushback,
                } => {
                    phase.set_adjustment(adjustment);
                    *target = pushback;
                }
            }
        }
        ProtectiveDecision::ClearPushback => {
            phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
            *target = Angle::ZERO;
        }
        ProtectiveDecision::ReturnToZero => {
            *target = Angle::ZERO;
        }
    }
}

fn update_duty_warning(state: &mut FloatOutBoyPackageState, phase: &mut TransitionPhase) {
    if phase.ride_state.mode() == FloatOutBoyMode::Flywheel {
        return;
    }
    let warning = phase.ride_state.setpoint_adjustment()
        == FloatOutBoySetpointAdjustment::PushbackDuty
        && (state.serialized_config.duty_beep_enabled()
            || state.serialized_config.duty_pushback_angle().is_zero());
    if warning {
        state.force_beeper_on();
        state.beeper_flags.duty_warning_active = true;
        phase.beep_reason = FloatOutBoyBeepReason::Duty;
    } else if state.beeper_flags.duty_warning_active {
        state.release_beeper();
    }
}

fn advance_traction_or_protective(
    state: &mut FloatOutBoyPackageState,
    phase: &mut TransitionPhase,
    signals: &ProtectionSignals,
    target: &mut Angle,
    above_duty_limit: bool,
    system_time_ticks: SystemInstant,
) {
    let darkride = phase.ride_state.darkride();
    if !darkride.is_active()
        && state
            .reverse_stop
            .should_enter(state.serialized_config.faults().reversestop_enabled())
    {
        *target = state.reverse_stop.setpoint();
        phase.set_adjustment(FloatOutBoySetpointAdjustment::ReverseStop);
    } else if phase.ride_state.mode() != FloatOutBoyMode::Flywheel
        && phase.motor_acceleration.abs() > traction_loss::ACCELERATION_DETECT
        && phase.motor_acceleration.is_negative() == phase.motor_erpm.is_negative()
        && state.all_data_payloads.duty_cycle().ratio() > traction_loss::DUTY
        && phase.motor_erpm.abs() > traction_loss::ERPM
    {
        phase.ride_state = phase
            .ride_state
            .with_wheelslip(FloatOutBoyWheelSlipState::Detected)
            .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::None);
        state.wheelslip_ticks = system_time_ticks;
        if darkride.is_active() {
            state.traction_control = true;
        }
    } else if phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected {
        if phase.motor_acceleration.abs() < traction_loss::ACCELERATION_CLEAR {
            state.traction_control = false;
        }
        if above_duty_limit {
            state.wheelslip_ticks = system_time_ticks;
        } else if system_time_ticks.wrapping_duration_since(state.wheelslip_ticks)
            > traction_loss::CLEAR_DELAY
            && state.motor_duty_raw < traction_loss::RAW_DUTY_CLEAR
        {
            state.traction_control = false;
            phase.ride_state = phase
                .ride_state
                .with_wheelslip(FloatOutBoyWheelSlipState::None);
        }
    } else {
        apply_protective_setpoint(state, phase, signals, system_time_ticks, target);
    }
}

fn adjustment_step(
    state: &FloatOutBoyPackageState,
    adjustment: FloatOutBoySetpointAdjustment,
    elapsed: VescSeconds,
) -> Angle {
    use FloatOutBoySetpointAdjustment as Adjustment;
    match adjustment {
        Adjustment::None => state.runtime_tiltback_return_step_elapsed(elapsed),
        Adjustment::Centering => {
            vescpkg_rs::angle_step(state.serialized_config.startup().startup_speed(), elapsed)
        }
        Adjustment::ReverseStop => Angle::from_degrees(100.0 * elapsed.as_seconds()),
        Adjustment::PushbackSpeed | Adjustment::PushbackDuty => {
            state.runtime_duty_pushback_step_elapsed(elapsed)
        }
        Adjustment::PushbackHighVoltage
        | Adjustment::PushbackTemperature
        | Adjustment::PushbackError => vescpkg_rs::angle_step(
            state.serialized_config.high_voltage_pushback_speed(),
            elapsed,
        ),
        Adjustment::PushbackLowVoltage => vescpkg_rs::angle_step(
            state.serialized_config.low_voltage_pushback_speed(),
            elapsed,
        ),
    }
}

fn advance_running_control(
    state: &mut FloatOutBoyPackageState,
    system_time_ticks: SystemInstant,
    phase: &mut TransitionPhase,
    elapsed: VescSeconds,
) {
    let signals = protection_signals(state);
    if signals.battery_voltage < signals.high_voltage_threshold
        && !signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE)
    {
        state.high_voltage_ticks = system_time_ticks;
    }
    let above_duty_limit = state.all_data_payloads.duty_cycle().magnitude()
        > state.motor_config.duty_max_with_margin.ratio();
    let darkride = phase.ride_state.darkride();
    // Warning-only and slip paths hold the current angle. Continuing toward a
    // previous fault's target could add tilt after its trigger has cleared.
    let mut target = state.runtime_board_setpoint;
    match phase.ride_state.setpoint_adjustment() {
        FloatOutBoySetpointAdjustment::Centering => {
            if state.runtime_board_setpoint.is_zero() {
                phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
            }
            target = Angle::ZERO;
        }
        FloatOutBoySetpointAdjustment::ReverseStop => {
            if state.reverse_stop.active() {
                target = state.reverse_stop.setpoint();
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
                &mut target,
                above_duty_limit,
                system_time_ticks,
            );
        }
    }
    if phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected && above_duty_limit {
        target = Angle::ZERO;
    }
    let step = adjustment_step(state, phase.ride_state.setpoint_adjustment(), elapsed);
    let board_setpoint = vescpkg_rs::slew_toward(state.runtime_board_setpoint, target, step);
    state.runtime_board_setpoint = board_setpoint;
    let remote_setpoint = state.remote_control.update_input_tilt_elapsed(
        darkride.apply_sign(state.serialized_config.input_tilt_angle_limit()),
        elapsed,
    );
    let setpoints = if darkride.is_active() {
        state
            .ride_modifiers
            .frozen_setpoints(board_setpoint, remote_setpoint)
    } else {
        state.ride_modifiers.advance_elapsed(
            &state.serialized_config,
            RideModifierInput {
                base_setpoint: board_setpoint,
                remote_setpoint,
                balance_pitch: phase.balance_pitch,
                motor_erpm: phase.motor_erpm,
                filtered_torque: state.motor_torque_constant().torque_from_current(
                    state.all_data_payloads.filtered_motor_current().current(),
                ),
                motor_current: state.all_data_payloads.motor_current(),
                acceleration: phase.motor_acceleration,
                wheelslip: phase.ride_state.wheelslip(),
            },
            elapsed,
        )
    };
    state.all_data_payloads.set_setpoints(setpoints);
    update_duty_warning(state, phase);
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
    system_time_ticks: SystemInstant,
    elapsed: VescSeconds,
) -> bool {
    let mut phase = evaluate_transition_phase(state, imu, system_time_ticks, elapsed);
    let reset_runtime = phase.startup_became_ready
        || phase.transition_effect == FloatOutBoyStateTransitionEffect::Engaged;
    if reset_runtime {
        // Upstream `reset_runtime_vars` clears control-loop history and seeds only
        // the board setpoint from the current balance pitch.
        state.balance_loop.reset_runtime();
        state.reverse_stop.reset(state.motor_distance);
        state.motor_kinematics.0.reset_acceleration();
        state.motor_current_filter.reset();
        state.traction_control = false;
        state.remote_control.reset_runtime_vars();
        state.ride_modifiers.reset();
        state.ride_modifiers.configure_smooth_setpoints(
            state.serialized_config.balance(),
            state.frequency_trackers.main.filter_frequency(),
        );
        let balance_pitch = phase.balance_pitch;
        state.runtime_board_setpoint = balance_pitch;
        state.all_data_payloads.reset_runtime_outputs(balance_pitch);
    }

    if phase.run_state == FloatOutBoyRunState::Running
        && phase.transition_effect == FloatOutBoyStateTransitionEffect::Unchanged
    {
        advance_running_control(state, system_time_ticks, &mut phase, elapsed);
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
    phase.ready_flywheel_stop
}

#[cfg(test)]
mod tests {
    use super::exceeds_low_voltage_sag_ratio;
    use vescpkg_rs::{Current, Voltage};

    #[test]
    fn refloat_adjustment_rates_scale_with_time_and_select_the_right_setting() {
        use super::{FloatOutBoyPackageState, FloatOutBoySetpointAdjustment as Adjustment};
        use crate::config::FloatOutBoyConfigImage as Field;
        use vescpkg_rs::{AngularVelocity, VescSeconds};
        let mut state = FloatOutBoyPackageState::default();
        let mut editor = state.serialized_config.editor();
        assert!(editor.set(
            Field::HIGH_VOLTAGE_PUSHBACK_SPEED_FIELD,
            AngularVelocity::from_degrees_per_second(2.5)
        ));
        assert!(editor.set(
            Field::LOW_VOLTAGE_PUSHBACK_SPEED_FIELD,
            AngularVelocity::from_degrees_per_second(4.0)
        ));
        for (mode, speed) in [
            (Adjustment::PushbackHighVoltage, 2.5),
            (Adjustment::PushbackLowVoltage, 4.0),
            (Adjustment::PushbackTemperature, 2.5),
            (Adjustment::PushbackError, 2.5),
            (Adjustment::ReverseStop, 100.0),
        ] {
            for hz in [250.0_f32, 500.0, 720.0, 1000.0] {
                let dt = VescSeconds::from_seconds(hz.recip());
                let step = super::adjustment_step(&state, mode, dt);
                assert!((step.as_degrees() * hz - speed).abs() < 1e-5);
            }
        }
    }

    #[test]
    fn low_voltage_sag_ratio_preserves_f32_division_rounding_at_threshold() {
        let current = Current::from_amps(37.705_772);
        assert!(!exceeds_low_voltage_sag_ratio(
            Voltage::from_volts(1.885_288_7),
            current
        ));
        assert!(exceeds_low_voltage_sag_ratio(
            Voltage::from_volts(1.885_289),
            current
        ));
    }
}
