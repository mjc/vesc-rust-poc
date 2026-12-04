#![expect(
    clippy::struct_excessive_bools,
    reason = "independent runtime facts are flatter than private one-use wrapper structs"
)]

use super::BatteryVoltage;
use super::darkride::DarkRide;
use super::limits::{
    MOVING_FAULT_ROLL, REMOTE_SETPOINT_FAULT_ANGLE, push_start, quick_stop, traction_loss,
};
use super::reverse_stop::ReverseStop;
use super::{
    AngleRadians, Current, FloatOutBoyBeeperAlert, FloatOutBoyChargingState,
    FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyPackageState, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStateTransitionInput, FloatOutBoyStopCondition,
    FloatOutBoyWheelSlipState, Imu, MotorCurrent, RideModifierInput, Rpm, TimestampTicks,
    float_out_boy_state_transition,
};
use crate::protocol::saturating_trunc_f32_to_u8;
use crate::protocol::{FloatOutBoyBeepReason, FloatOutBoyRideState};
use vescpkg_rs::BmsFaults;
use vescpkg_rs::prelude::{AngleDegrees, BatteryCellCount, Temperature, VescSeconds, Voltage};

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

struct TransitionPhase {
    ride_state: FloatOutBoyRideState,
    run_state: FloatOutBoyRunState,
    beep_reason: FloatOutBoyBeepReason,
    beeper_alert: Option<FloatOutBoyBeeperAlert>,
    startup_became_ready: bool,
    state_engage: bool,
    state_stop_fault: bool,
    ready_flywheel_stop: bool,
    balance_pitch: AngleRadians,
    imu_pitch: AngleRadians,
    imu_roll: AngleRadians,
    motor_erpm: Rpm,
    motor_acceleration: Rpm,
}

impl TransitionPhase {
    fn set_adjustment(&mut self, adjustment: FloatOutBoySetpointAdjustment) {
        self.ride_state = self.ride_state.with_setpoint_adjustment(adjustment);
    }
}

struct FaultInputs {
    ride_state: FloatOutBoyRideState,
    pitch: AngleRadians,
    pitch_abs: AngleDegrees,
    roll_abs: AngleDegrees,
    remote_setpoint_abs: AngleDegrees,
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
            Self::None => None,
            Self::Stop(condition) => Some(condition),
            Self::FlywheelFootpad => Some(FloatOutBoyStopCondition::SwitchHalf),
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
                .fault_switch_ticks
                .older_than(system_time_ticks, faults.switch_full_delay())
                || (input.motor_erpm.abs() < half_erpm * 6.0
                    && state
                        .fault_switch_ticks
                        .older_than(system_time_ticks, faults.switch_half_delay())))
        {
            return Some(RunningFaultOutcome::Stop(
                FloatOutBoyStopCondition::SwitchFull,
            ));
        }
    } else {
        state.fault_switch_ticks.restart(system_time_ticks);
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
        && (input.pitch >= AngleRadians::ZERO) == (input.motor_erpm >= Rpm::ZERO)
    {
        return Some(RunningFaultOutcome::Stop(
            FloatOutBoyStopCondition::QuickStop,
        ));
    }

    if !faults.dual_switch() && !can_engage && input.motor_erpm.abs() < half_erpm {
        if state
            .fault_switch_half_ticks
            .older_than(system_time_ticks, faults.switch_half_delay())
        {
            return Some(RunningFaultOutcome::Stop(
                FloatOutBoyStopCondition::SwitchHalf,
            ));
        }
    } else {
        state.fault_switch_half_ticks.restart(system_time_ticks);
    }

    // Check flywheel footpad abort ahead of roll faults so releasing the pad
    // after a simultaneous roll expiry still restores normal mode on READY.
    if flywheel && footpad.is_pressed() {
        return Some(RunningFaultOutcome::FlywheelFootpad);
    }

    if input.roll_abs > faults.roll_angle() {
        if state
            .fault_angle_roll_ticks
            .older_than(system_time_ticks, faults.roll_delay())
        {
            return Some(RunningFaultOutcome::Stop(FloatOutBoyStopCondition::Roll));
        }
    } else {
        state.fault_angle_roll_ticks.restart(system_time_ticks);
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
    system_time_ticks: TimestampTicks,
    input: &FaultInputs,
    can_engage: bool,
) -> RunningFaultOutcome {
    if input.ride_state.darkride().is_active() {
        // Restart the upright half-switch timer while darkride is active so
        // returning upright does not trip a stale immediate half-switch stop
        // (C Refloat `src/main.c:331-362` leaves `fault_switch_half_timer` untouched).
        state.fault_switch_half_ticks.restart(system_time_ticks);
        if let Some(stop_condition) = state.darkride.evaluate_active_fault(
            input.motor_erpm,
            input.ride_state.wheelslip(),
            can_engage,
            system_time_ticks,
            &mut state.fault_switch_ticks,
            &mut state.fault_angle_roll_ticks,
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
            .fault_angle_pitch_ticks
            .older_than(system_time_ticks, faults.pitch_delay())
        {
            return RunningFaultOutcome::Stop(FloatOutBoyStopCondition::Pitch);
        }
    } else {
        state.fault_angle_pitch_ticks.restart(system_time_ticks);
    }

    RunningFaultOutcome::None
}

const DIRTY_LANDING_PITCH_MARGIN_DEGREES: u8 = 10;

#[expect(
    clippy::too_many_lines,
    reason = "one transition pass avoids one-use handoffs"
)]
fn evaluate_transition_phase(
    state: &mut FloatOutBoyPackageState,
    imu: &impl Imu,
    system_time_ticks: TimestampTicks,
    elapsed: VescSeconds,
) -> TransitionPhase {
    let mut ride_state = state.all_data_payloads.ride_state();
    let startup_became_ready =
        ride_state.run_state() == FloatOutBoyRunState::Startup && imu.is_ready();
    let mut run_state = if startup_became_ready {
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
        let warning_threshold = pack_voltage_threshold(
            state.serialized_config.low_voltage_threshold(),
            state.motor_config.battery_cell_count,
        ) + Voltage::from_volts(5.0);
        let battery_voltage = state.all_data_payloads.motor_battery_voltage().voltage();
        if battery_voltage < warning_threshold {
            beep_reason = FloatOutBoyBeepReason::LowBattery;
        }
        beeper_alert = Some(FloatOutBoyBeeperAlert::Long(startup_ready_beep_count(
            warning_threshold,
            battery_voltage,
        )));
    }

    let (imu_pitch, imu_roll) = if ride_state.mode() == FloatOutBoyMode::Flywheel {
        let (pitch, roll) = state.flywheel_attitude(
            ride_state.mode(),
            AngleDegrees::from(imu.pitch()),
            AngleDegrees::from(imu.roll()),
        );
        (AngleRadians::from(pitch), AngleRadians::from(roll))
    } else {
        (imu.pitch(), imu.roll())
    };
    let pitch = imu_pitch;
    let pitch_degrees = AngleDegrees::from(pitch);
    let pitch_abs = pitch_degrees.abs();
    let roll_abs = AngleDegrees::from(imu_roll).abs();
    state.ride_modifiers.aggregate_yaw(
        AngleDegrees::from(imu.yaw()),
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
    let switch_warning_erpm = if state.serialized_config.foot_beep_enabled() {
        Rpm::from_revolutions_per_minute(2_000.0)
    } else {
        Rpm::from_revolutions_per_minute(100_000.0)
    };
    let footpad_pressed = state.all_data_payloads.footpad().state().is_pressed();
    let footpad_warning = run_state == FloatOutBoyRunState::Running
        && ride_state.mode() != FloatOutBoyMode::Flywheel
        && !footpad_pressed
        && motor_erpm.abs() > switch_warning_erpm;
    if footpad_warning {
        state.force_beeper_on();
        beep_reason = FloatOutBoyBeepReason::Sensors;
    } else {
        state.release_beeper();
    }

    // Float Out Boy normally uses its balance filter, while FLYWHEEL uses raw
    // pitch (`src/imu.c:35-41,56-58`).
    let balance_pitch = if ride_state.mode() == FloatOutBoyMode::Flywheel {
        pitch
    } else {
        state.balance_filter.pitch()
    };
    let ready_flywheel_stop = run_state == FloatOutBoyRunState::Ready
        && ride_state.mode() == FloatOutBoyMode::Flywheel
        && state.flywheel.should_stop(footpad_pressed);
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
            state.motor_distance_meters,
            motor_erpm,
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
            pitch,
            pitch_abs,
            roll_abs,
            remote_setpoint_abs: state.all_data_payloads.setpoints().remote().abs(),
            motor_erpm,
        };
        evaluate_running_faults(state, system_time_ticks, &fault_inputs, can_engage)
    } else {
        RunningFaultOutcome::None
    };
    let faults = state.serialized_config.faults();
    let startup = state.serialized_config.startup();
    let dirty_landing_margin = ride_state.stop_condition() == FloatOutBoyStopCondition::SwitchFull
        && startup.dirty_landings_enabled()
        && !state
            .fault_angle_pitch_ticks
            .older_than_secs(system_time_ticks, 1);
    let pitch_tolerance = startup.pitch_tolerance()
        + AngleDegrees::from_degrees(f32::from(
            u8::from(dirty_landing_margin).saturating_mul(DIRTY_LANDING_PITCH_MARGIN_DEGREES),
        ));
    let roll_tolerance = startup.roll_tolerance();
    let balance_pitch_abs = AngleDegrees::from(balance_pitch).abs();
    let ready_engage = !startup_became_ready
        && run_state == FloatOutBoyRunState::Ready
        && !ready_flywheel_stop
        && can_engage
        && balance_pitch_abs < pitch_tolerance
        && roll_abs < roll_tolerance;
    let ready_darkride = !startup_became_ready
        && run_state == FloatOutBoyRunState::Ready
        && DarkRide::can_engage_ready(
            ride_state,
            state.imu_timeout.data_settled(system_time_ticks),
            balance_pitch_abs,
            pitch_tolerance,
            roll_abs,
            roll_tolerance,
            state.disengage_ticks,
            system_time_ticks,
        );
    let ready_push_start = !startup_became_ready
        && run_state == FloatOutBoyRunState::Ready
        && startup.pushstart_enabled()
        && motor_erpm.abs() > push_start::ERPM_MIN
        && can_engage
        && balance_pitch_abs < push_start::ANGLE
        && roll_abs < push_start::ANGLE
        && !ReverseStop::blocks_push_start(faults.reversestop_enabled(), motor_erpm);
    let state_engage = (ready_engage || ready_darkride || ready_push_start)
        && !state.config_persistence_blocks_engagement();
    let stop_condition = fault_outcome.stop_condition();
    let motor_acceleration = state.motor_kinematics.0.average();
    let transition = float_out_boy_state_transition(FloatOutBoyStateTransitionInput {
        previous: ride_state,
        run_state,
        ready_flywheel_stop,
        state_engage,
        stop_condition,
    });
    if transition.state_stopped {
        state.play_motor_click();
        state.disengage_ticks.restart(system_time_ticks);
        state.trigger_data_recorder(false);
        if stop_condition == Some(FloatOutBoyStopCondition::SwitchFull) && !darkride_active {
            state.fault_angle_pitch_ticks.restart(system_time_ticks);
        }
        state
            .flywheel
            .latch_abort(fault_outcome.flywheel_footpad_pressed());
    } else if transition.state_engaged {
        state.play_motor_click();
        state.engage_ticks.restart(system_time_ticks);
        state.fault_switch_ticks.restart(system_time_ticks);
        state.fault_switch_half_ticks.restart(system_time_ticks);
        state.fault_angle_roll_ticks.restart(system_time_ticks);
        state.fault_angle_pitch_ticks.restart(system_time_ticks);
        state.trigger_data_recorder(true);
    }
    if run_state == FloatOutBoyRunState::Running && !transition.state_stopped {
        state
            .darkride
            .note_running_tick(ride_state.darkride(), system_time_ticks);
    }

    TransitionPhase {
        ride_state: transition.ride_state,
        run_state,
        beep_reason,
        beeper_alert,
        startup_became_ready,
        state_engage,
        state_stop_fault: transition.state_stopped,
        ready_flywheel_stop,
        balance_pitch,
        imu_pitch,
        imu_roll,
        motor_erpm,
        motor_acceleration,
    }
}

struct ProtectionSignals {
    high_voltage_threshold: Voltage,
    low_voltage_threshold: Voltage,
    battery_voltage: Voltage,
    bms_faults: BmsFaults,
    bms_temperature_reason: Option<FloatOutBoyBeepReason>,
    motor_temperature_warning: Option<(FloatOutBoyBeepReason, bool)>,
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
        (temperature > threshold).then_some((reason, temperature > threshold + tiltback_margin))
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

fn directional_angle(angle: AngleDegrees, motor_erpm: Rpm) -> AngleDegrees {
    if motor_erpm.is_positive() {
        angle
    } else {
        -angle
    }
}

#[expect(
    clippy::too_many_lines,
    reason = "one dispatcher preserves source priority"
)]
#[cfg_attr(target_arch = "arm", inline(never))]
fn apply_protective_setpoint(
    state: &FloatOutBoyPackageState,
    phase: &mut TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: TimestampTicks,
    board_setpoint: &mut AngleDegrees,
    elapsed: VescSeconds,
) {
    let duty = state.all_data_payloads.duty_cycle().ratio().as_ratio();
    if duty > state.runtime_duty_pushback_threshold().as_ratio() {
        if phase.ride_state.mode() != FloatOutBoyMode::Flywheel {
            phase.set_adjustment(FloatOutBoySetpointAdjustment::PushbackDuty);
        }
        *board_setpoint = vescpkg_rs::slew_toward(
            *board_setpoint,
            directional_angle(state.runtime_duty_pushback_angle(), phase.motor_erpm),
            state.runtime_duty_pushback_step_elapsed(elapsed),
        );
        return;
    }
    if duty > 0.05
        && (signals.battery_voltage > signals.high_voltage_threshold
            || signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE))
    {
        phase.beep_reason = if signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE) {
            FloatOutBoyBeepReason::CellHighVoltage
        } else {
            FloatOutBoyBeepReason::HighVoltage
        };
        phase.beeper_alert = Some(FloatOutBoyBeeperAlert::Short(3));
        let tiltback = state
            .high_voltage_ticks
            .older_than(system_time_ticks, VescSeconds::from_seconds(0.5))
            || signals.battery_voltage > signals.high_voltage_threshold + Voltage::from_volts(1.0)
            || signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE);
        phase.set_adjustment(if tiltback {
            FloatOutBoySetpointAdjustment::PushbackHighVoltage
        } else {
            FloatOutBoySetpointAdjustment::None
        });
        if tiltback {
            *board_setpoint = directional_angle(
                state.serialized_config.high_voltage_pushback_angle(),
                phase.motor_erpm,
            );
        }
        return;
    }
    if signals.has_bms_fault(BmsFaults::CONNECTION) {
        phase.beep_reason = FloatOutBoyBeepReason::BmsConnection;
        phase.beeper_alert = Some(FloatOutBoyBeeperAlert::Long(3));
        phase.set_adjustment(FloatOutBoySetpointAdjustment::PushbackError);
        *board_setpoint = directional_angle(
            state.serialized_config.high_voltage_pushback_angle(),
            phase.motor_erpm,
        );
        return;
    }
    if let Some((reason, tiltback)) = signals.motor_temperature_warning {
        phase.beep_reason = reason;
        phase.beeper_alert = Some(FloatOutBoyBeeperAlert::Long(3));
        phase.set_adjustment(if tiltback {
            FloatOutBoySetpointAdjustment::PushbackTemperature
        } else {
            FloatOutBoySetpointAdjustment::None
        });
        if tiltback {
            *board_setpoint = directional_angle(
                state.serialized_config.low_voltage_pushback_angle(),
                phase.motor_erpm,
            );
        }
        return;
    }
    if let Some(reason) = signals.bms_temperature_reason {
        phase.beep_reason = reason;
        phase.beeper_alert = Some(FloatOutBoyBeeperAlert::Long(3));
        phase.set_adjustment(FloatOutBoySetpointAdjustment::PushbackTemperature);
        *board_setpoint = directional_angle(
            state.serialized_config.low_voltage_pushback_angle(),
            phase.motor_erpm,
        );
        return;
    }
    if duty > 0.05
        && (signals.has_bms_fault(BmsFaults::CELL_UNDER_VOLTAGE)
            || signals.battery_voltage < signals.low_voltage_threshold)
    {
        phase.beep_reason = if signals.has_bms_fault(BmsFaults::CELL_UNDER_VOLTAGE) {
            FloatOutBoyBeepReason::CellLowVoltage
        } else {
            FloatOutBoyBeepReason::LowVoltage
        };
        phase.beeper_alert = Some(FloatOutBoyBeeperAlert::Short(3));
        let voltage_delta = signals.low_voltage_threshold - signals.battery_voltage;
        let motor_current = state
            .all_data_payloads
            .directional_motor_current()
            .current()
            .abs();
        let tiltback = voltage_delta > Voltage::from_volts(2.0)
            || motor_current < Current::from_amps(5.0)
            || voltage_delta.as_volts() * 20.0 / motor_current.as_amps() > 1.0
            || signals.has_bms_fault(BmsFaults::CELL_UNDER_VOLTAGE);
        phase.set_adjustment(if tiltback {
            FloatOutBoySetpointAdjustment::PushbackLowVoltage
        } else {
            FloatOutBoySetpointAdjustment::None
        });
        *board_setpoint = if tiltback {
            directional_angle(
                state.serialized_config.low_voltage_pushback_angle(),
                phase.motor_erpm,
            )
        } else {
            AngleDegrees::ZERO
        };
        return;
    }
    let speed = state.all_data_payloads.vehicle_speed().speed();
    let threshold = state.serialized_config.speed_pushback_threshold();
    if threshold.is_positive() && speed.abs() > threshold {
        phase.beep_reason = FloatOutBoyBeepReason::Speed;
        phase.set_adjustment(FloatOutBoySetpointAdjustment::PushbackSpeed);
        let target = if speed.is_positive() {
            state.runtime_duty_pushback_angle()
        } else {
            -state.runtime_duty_pushback_angle()
        };
        *board_setpoint = vescpkg_rs::slew_toward(
            *board_setpoint,
            target,
            state.runtime_duty_pushback_step_elapsed(elapsed),
        );
        return;
    }
    if phase.ride_state.setpoint_adjustment().is_pushback() {
        phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
    }
    if !board_setpoint.is_zero() {
        *board_setpoint = vescpkg_rs::slew_toward(
            *board_setpoint,
            AngleDegrees::ZERO,
            state.runtime_tiltback_return_step_elapsed(elapsed),
        );
    }
}

#[expect(
    clippy::too_many_lines,
    reason = "one control pass avoids one-use handoffs"
)]
fn advance_running_control(
    state: &mut FloatOutBoyPackageState,
    system_time_ticks: TimestampTicks,
    phase: &mut TransitionPhase,
    elapsed: VescSeconds,
) {
    let signals = protection_signals(state);
    if signals.battery_voltage < signals.high_voltage_threshold
        && !signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE)
    {
        state.high_voltage_ticks.restart(system_time_ticks);
    }
    let above_duty_limit = state.all_data_payloads.duty_cycle().magnitude()
        > state.motor_config.duty_max_with_margin.ratio();
    let darkride = phase.ride_state.darkride();
    let mut board_setpoint = state.runtime_board_setpoint;
    match phase.ride_state.setpoint_adjustment() {
        FloatOutBoySetpointAdjustment::Centering => {
            if board_setpoint.is_zero() {
                phase.set_adjustment(FloatOutBoySetpointAdjustment::None);
            } else {
                let step = vescpkg_rs::angle_step(
                    state.serialized_config.startup().startup_speed(),
                    elapsed,
                );
                board_setpoint = vescpkg_rs::slew_toward(board_setpoint, AngleDegrees::ZERO, step);
            }
        }
        FloatOutBoySetpointAdjustment::ReverseStop => {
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
            if !darkride.is_active()
                && state
                    .reverse_stop
                    .should_enter(state.serialized_config.faults().reversestop_enabled())
            {
                board_setpoint = state.reverse_stop.setpoint();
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
                state.wheelslip_ticks.restart(system_time_ticks);
                if darkride.is_active() {
                    state.traction_control = true;
                }
            } else if phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected {
                if phase.motor_acceleration.abs() < traction_loss::ACCELERATION_CLEAR {
                    state.traction_control = false;
                }
                if above_duty_limit {
                    state.wheelslip_ticks.restart(system_time_ticks);
                } else if state
                    .wheelslip_ticks
                    .older_than(system_time_ticks, traction_loss::CLEAR_DELAY)
                    && state.motor_duty_raw < traction_loss::RAW_DUTY_CLEAR
                {
                    state.traction_control = false;
                    phase.ride_state = phase
                        .ride_state
                        .with_wheelslip(FloatOutBoyWheelSlipState::None);
                }
            } else {
                apply_protective_setpoint(
                    state,
                    phase,
                    &signals,
                    system_time_ticks,
                    &mut board_setpoint,
                    elapsed,
                );
            }
        }
    }
    if phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected && above_duty_limit {
        board_setpoint = AngleDegrees::ZERO;
    }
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
                balance_pitch: AngleDegrees::from(phase.balance_pitch),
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
    if phase.ride_state.mode() != FloatOutBoyMode::Flywheel {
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
}

/// Float Out Boy runtime refresh of IMU-derived state and control-loop faults.
///
/// C map: upstream `check_faults`, READY engage, startup reset, and traction
/// handling live in `third_party/float-out-boy/src/main.c:263-509`,
/// `third_party/float-out-boy/src/main.c:551-574`, `third_party/float-out-boy/src/main.c:760-775`,
/// `third_party/float-out-boy/src/main.c:833-838`, and `third_party/float-out-boy/src/main.c:957-1067`.
pub(super) fn refresh(
    state: &mut FloatOutBoyPackageState,
    imu: &impl Imu,
    system_time_ticks: TimestampTicks,
    elapsed: VescSeconds,
) -> bool {
    let mut phase = evaluate_transition_phase(state, imu, system_time_ticks, elapsed);
    let reset_runtime = phase.startup_became_ready || phase.state_engage;
    if reset_runtime {
        // Upstream `reset_runtime_vars` clears control-loop history and seeds only
        // the board setpoint from the current balance pitch.
        state.balance_loop.reset_pid();
        state.balance_loop.softstart_pid_limit = MotorCurrent::new(Current::ZERO);
        state.reverse_stop.reset(state.motor_distance_meters);
        state.motor_kinematics.0.reset_acceleration();
        state.motor_current_filter.reset();
        state.traction_control = false;
        state.remote_control.reset_runtime_vars();
        state.ride_modifiers.reset();
        state.ride_modifiers.configure_smooth_setpoints(
            state.serialized_config.balance(),
            state.frequency_trackers.main.filter_frequency(),
        );
        let balance_pitch = AngleDegrees::from(phase.balance_pitch);
        state.runtime_board_setpoint = balance_pitch;
        state.all_data_payloads.reset_runtime_outputs(balance_pitch);
    }

    if phase.run_state == FloatOutBoyRunState::Running
        && !phase.state_engage
        && !phase.state_stop_fault
    {
        advance_running_control(state, system_time_ticks, &mut phase, elapsed);
    } else if phase.run_state == FloatOutBoyRunState::Ready
        && !phase.state_stop_fault
        && let Some(current) = state.remote_control.request_ready_current(
            state.all_data_payloads.vehicle_speed().speed(),
            elapsed,
            state.motor_torque_constant(),
        )
    {
        state.request_motor_current(current);
    }

    if let Some((reason, alert)) = refresh_ready_alert(
        state,
        phase.run_state,
        phase.ready_flywheel_stop,
        system_time_ticks,
    ) {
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
