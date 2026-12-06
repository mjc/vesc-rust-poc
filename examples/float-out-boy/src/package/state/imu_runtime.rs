use super::BatteryVoltage;
use super::darkride::DarkRide;
use super::limits::{
    MOVING_FAULT_ROLL, REMOTE_SETPOINT_FAULT_ANGLE, push_start, quick_stop, traction_loss,
};
use super::reverse_stop::ReverseStop;
use super::{
    AngleRadians, Current, FloatOutBoyBeeperAlert, FloatOutBoyChargingState,
    FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyPackageState, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStateTransitionEffect,
    FloatOutBoyStateTransitionInput, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState, Imu,
    MotorCurrent, RideModifierInput, Rpm, TimestampTicks, float_out_boy_state_transition,
};
use crate::protocol::saturating_trunc_f32_to_u8;
use crate::protocol::{FloatOutBoyBeepReason, FloatOutBoyRideState};
use vescpkg_rs::BmsFaults;
use vescpkg_rs::prelude::{
    AngleDegrees, BatteryCellCount, RpmPerSecond, Temperature, VescSeconds, Voltage,
};

pub(super) fn pack_voltage_threshold(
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
    transition_effect: FloatOutBoyStateTransitionEffect,
    ready_flywheel_stop: bool,
    balance_pitch: AngleRadians,
    imu_pitch: AngleRadians,
    imu_roll: AngleRadians,
    motor_erpm: Rpm,
    motor_acceleration: RpmPerSecond,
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
        && (input.pitch >= AngleRadians::ZERO) == (input.motor_erpm >= Rpm::ZERO)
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
    balance_pitch: AngleRadians,
    roll_abs: AngleDegrees,
    motor_erpm: Rpm,
}

fn evaluate_ready_engagement(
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
        + AngleDegrees::from_degrees(f32::from(
            u8::from(dirty_landing_margin).saturating_mul(DIRTY_LANDING_PITCH_MARGIN_DEGREES),
        ));
    let roll_tolerance = startup.roll_tolerance();
    let balance_pitch_abs = AngleDegrees::from(input.balance_pitch).abs();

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

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct ImuRuntimeSnapshot {
    pub(super) is_ready: bool,
    pub(super) pitch: AngleRadians,
    pub(super) roll: AngleRadians,
    pub(super) yaw: AngleRadians,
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
) -> (AngleRadians, AngleRadians) {
    if mode == FloatOutBoyMode::Flywheel {
        let (pitch, roll) = state.flywheel_attitude(
            mode,
            AngleDegrees::from(imu.pitch),
            AngleDegrees::from(imu.roll),
        );
        (AngleRadians::from(pitch), AngleRadians::from(roll))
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
    imu_pitch: AngleRadians,
    imu_roll: AngleRadians,
    pitch_abs: AngleDegrees,
    roll_abs: AngleDegrees,
    motor_erpm: Rpm,
    footpad_pressed: bool,
}

fn prepare_phase_inputs(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    system_time_ticks: TimestampTicks,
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
    let pitch_abs = AngleDegrees::from(imu_pitch).abs();
    let roll_abs = AngleDegrees::from(imu_roll).abs();
    state.ride_modifiers.aggregate_yaw(
        AngleDegrees::from(imu.yaw),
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

fn evaluate_transition_phase(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    system_time_ticks: TimestampTicks,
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

enum ProtectiveTarget {
    Hold,
    SlewToward {
        target: AngleDegrees,
        step: AngleDegrees,
    },
}

struct ProtectiveDecision {
    adjustment: Option<FloatOutBoySetpointAdjustment>,
    target: ProtectiveTarget,
    beep_reason: Option<FloatOutBoyBeepReason>,
    beeper_alert: Option<FloatOutBoyBeeperAlert>,
}

impl ProtectiveDecision {
    fn slew_pushback(
        adjustment: FloatOutBoySetpointAdjustment,
        target_angle: Option<AngleDegrees>,
        active_step: AngleDegrees,
        return_step: AngleDegrees,
        motor_erpm: Rpm,
        beep_reason: FloatOutBoyBeepReason,
        beeper_alert: FloatOutBoyBeeperAlert,
    ) -> Self {
        Self {
            adjustment: Some(match target_angle {
                Some(_) => adjustment,
                None => FloatOutBoySetpointAdjustment::None,
            }),
            target: match target_angle {
                Some(degrees) => ProtectiveTarget::SlewToward {
                    target: directional_angle(degrees, motor_erpm),
                    step: active_step,
                },
                None => ProtectiveTarget::SlewToward {
                    target: AngleDegrees::ZERO,
                    step: return_step,
                },
            },
            beep_reason: Some(beep_reason),
            beeper_alert: Some(beeper_alert),
        }
    }
}

fn exceeds_low_voltage_sag_ratio(voltage_delta: Voltage, motor_current: Current) -> bool {
    // Preserve upstream C operation order (`(v_diff * 20.0f / current) > 1.0f`)
    // rather than multiplying current by inexact `0.05_f32` ohms.
    voltage_delta.as_volts() * 20.0 / motor_current.as_amps() > 1.0
}

fn positive_slew_step(
    speed: vescpkg_rs::prelude::AngularVelocity,
    elapsed: VescSeconds,
) -> AngleDegrees {
    vescpkg_rs::angle_step(
        if speed.as_degrees_per_second() > 0.0 {
            speed
        } else {
            vescpkg_rs::prelude::AngularVelocity::from_degrees_per_second(1.0)
        },
        elapsed,
    )
}

fn select_voltage_or_temp_decision(
    state: &FloatOutBoyPackageState,
    phase: &TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: TimestampTicks,
    duty: f32,
    elapsed: VescSeconds,
) -> Option<ProtectiveDecision> {
    let hv_step = positive_slew_step(
        state.serialized_config.high_voltage_pushback_speed(),
        elapsed,
    );
    let lv_step = positive_slew_step(
        state.serialized_config.low_voltage_pushback_speed(),
        elapsed,
    );
    let return_step = state.runtime_tiltback_return_step_elapsed(elapsed);
    if duty > 0.05
        && (signals.battery_voltage > signals.high_voltage_threshold
            || signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE))
    {
        let beep_reason = if signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE) {
            FloatOutBoyBeepReason::CellHighVoltage
        } else {
            FloatOutBoyBeepReason::HighVoltage
        };
        let tiltback = state
            .high_voltage_ticks
            .older_than(system_time_ticks, VescSeconds::from_seconds(0.5))
            || signals.battery_voltage > signals.high_voltage_threshold + Voltage::from_volts(1.0)
            || signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE);
        return Some(ProtectiveDecision::slew_pushback(
            FloatOutBoySetpointAdjustment::PushbackHighVoltage,
            tiltback.then(|| state.serialized_config.high_voltage_pushback_angle()),
            hv_step,
            return_step,
            phase.motor_erpm,
            beep_reason,
            FloatOutBoyBeeperAlert::Short(3),
        ));
    }
    if signals.has_bms_fault(BmsFaults::CONNECTION) {
        return Some(ProtectiveDecision::slew_pushback(
            FloatOutBoySetpointAdjustment::PushbackError,
            Some(state.serialized_config.high_voltage_pushback_angle()),
            hv_step,
            return_step,
            phase.motor_erpm,
            FloatOutBoyBeepReason::BmsConnection,
            FloatOutBoyBeeperAlert::Long(3),
        ));
    }
    if let Some((reason, tiltback)) = signals.motor_temperature_warning {
        return Some(ProtectiveDecision::slew_pushback(
            FloatOutBoySetpointAdjustment::PushbackTemperature,
            tiltback.then(|| state.serialized_config.low_voltage_pushback_angle()),
            hv_step,
            return_step,
            phase.motor_erpm,
            reason,
            FloatOutBoyBeeperAlert::Long(3),
        ));
    }
    if let Some(reason) = signals.bms_temperature_reason {
        return Some(ProtectiveDecision::slew_pushback(
            FloatOutBoySetpointAdjustment::PushbackTemperature,
            Some(state.serialized_config.low_voltage_pushback_angle()),
            hv_step,
            return_step,
            phase.motor_erpm,
            reason,
            FloatOutBoyBeeperAlert::Long(3),
        ));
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
        return Some(ProtectiveDecision::slew_pushback(
            FloatOutBoySetpointAdjustment::PushbackLowVoltage,
            tiltback.then(|| state.serialized_config.low_voltage_pushback_angle()),
            lv_step,
            return_step,
            phase.motor_erpm,
            beep_reason,
            FloatOutBoyBeeperAlert::Short(3),
        ));
    }
    None
}

fn select_protective_setpoint(
    state: &FloatOutBoyPackageState,
    phase: &TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: TimestampTicks,
    board_setpoint: AngleDegrees,
    elapsed: VescSeconds,
) -> ProtectiveDecision {
    let duty = state.all_data_payloads.duty_cycle().ratio().as_ratio();
    if duty > state.runtime_duty_pushback_threshold().as_ratio() {
        return ProtectiveDecision {
            adjustment: (phase.ride_state.mode() != FloatOutBoyMode::Flywheel)
                .then_some(FloatOutBoySetpointAdjustment::PushbackDuty),
            target: ProtectiveTarget::SlewToward {
                target: directional_angle(state.runtime_duty_pushback_angle(), phase.motor_erpm),
                step: state.runtime_duty_pushback_step_elapsed(elapsed),
            },
            beep_reason: None,
            beeper_alert: None,
        };
    }
    if let Some(decision) =
        select_voltage_or_temp_decision(state, phase, signals, system_time_ticks, duty, elapsed)
    {
        return decision;
    }
    let speed = state.all_data_payloads.vehicle_speed().speed();
    let threshold = state.serialized_config.speed_pushback_threshold();
    if threshold.is_positive() && speed.abs() > threshold {
        return ProtectiveDecision {
            adjustment: Some(FloatOutBoySetpointAdjustment::PushbackSpeed),
            target: ProtectiveTarget::SlewToward {
                target: if speed.is_positive() {
                    state.runtime_duty_pushback_angle()
                } else {
                    -state.runtime_duty_pushback_angle()
                },
                step: state.runtime_duty_pushback_step_elapsed(elapsed),
            },
            beep_reason: Some(FloatOutBoyBeepReason::Speed),
            beeper_alert: None,
        };
    }
    ProtectiveDecision {
        adjustment: phase
            .ride_state
            .setpoint_adjustment()
            .is_pushback()
            .then_some(FloatOutBoySetpointAdjustment::None),
        target: if board_setpoint.is_zero() {
            ProtectiveTarget::Hold
        } else {
            ProtectiveTarget::SlewToward {
                target: AngleDegrees::ZERO,
                step: state.runtime_tiltback_return_step_elapsed(elapsed),
            }
        },
        beep_reason: None,
        beeper_alert: None,
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn apply_protective_setpoint(
    state: &FloatOutBoyPackageState,
    phase: &mut TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: TimestampTicks,
    board_setpoint: &mut AngleDegrees,
    elapsed: VescSeconds,
) {
    let decision = select_protective_setpoint(
        state,
        phase,
        signals,
        system_time_ticks,
        *board_setpoint,
        elapsed,
    );
    if let Some(adjustment) = decision.adjustment {
        phase.set_adjustment(adjustment);
    }
    if let Some(reason) = decision.beep_reason {
        phase.beep_reason = reason;
    }
    if let Some(alert) = decision.beeper_alert {
        phase.beeper_alert = Some(alert);
    }
    match decision.target {
        ProtectiveTarget::Hold => {}
        ProtectiveTarget::SlewToward { target, step } => {
            *board_setpoint = vescpkg_rs::slew_toward(*board_setpoint, target, step);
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
    board_setpoint: &mut AngleDegrees,
    above_duty_limit: bool,
    (system_time_ticks, elapsed): (TimestampTicks, VescSeconds),
) {
    let darkride = phase.ride_state.darkride();
    if !darkride.is_active()
        && state
            .reverse_stop
            .should_enter(state.serialized_config.faults().reversestop_enabled())
    {
        *board_setpoint = state.reverse_stop.setpoint();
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
            signals,
            system_time_ticks,
            board_setpoint,
            elapsed,
        );
    }
}

fn advance_running_control(
    state: &mut FloatOutBoyPackageState,
    system_time_ticks: TimestampTicks,
    phase: &mut TransitionPhase,
    elapsed: VescSeconds,
) -> bool {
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
        board_setpoint = if step.as_degrees() > 0.0 {
            vescpkg_rs::slew_toward(board_setpoint, AngleDegrees::ZERO, step)
        } else {
            AngleDegrees::ZERO
        };
    }
    state.runtime_board_setpoint = board_setpoint;
    let remote_setpoint = state.remote_control.update_input_tilt_elapsed(
        darkride.apply_sign(state.serialized_config.input_tilt_angle_limit()),
        elapsed,
    );
    let suppress_legacy_modifiers = state.trail_config.mode == crate::trail::TrailMode::TrailFeel
        && crate::trail::trail_control_eligibility(phase.ride_state).is_eligible();
    let setpoints = if darkride.is_active() {
        state
            .ride_modifiers
            .frozen_setpoints(board_setpoint, remote_setpoint)
    } else {
        state.ride_modifiers.advance_elapsed_with_trail_suppression(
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
            suppress_legacy_modifiers,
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
        state.ride_modifiers.configure_smooth_setpoints(
            state.serialized_config.balance(),
            state.frequency_trackers.main.filter_frequency(),
        );
        reset_trail_runtime_state(state);
        let balance_pitch = AngleDegrees::from(phase.balance_pitch);
        state.runtime_board_setpoint = balance_pitch;
        state.all_data_payloads.reset_runtime_outputs(balance_pitch);
    }

    if phase.run_state == FloatOutBoyRunState::Running
        && phase.transition_effect == FloatOutBoyStateTransitionEffect::Unchanged
    {
        let above_duty_limit =
            advance_running_control(state, system_time_ticks, &mut phase, elapsed);
        update_trail_control(state, imu, &phase, elapsed, above_duty_limit);
    } else {
        reset_trail_runtime_state(state);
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

fn reset_trail_runtime_state(state: &mut FloatOutBoyPackageState) {
    state.trail_observer.reset();
    state.trail_observer_output = crate::trail::ObserverOutput::default();
    state.trail_setpoint.reset();
    state.trail_setpoint_output = crate::trail::SetpointOutput::default();
    state.trail_brake.reset();
    state.trail_brake_output = crate::trail::BrakeOutput::default();
    state.trail_turn.reset();
    state.trail_turn_output = crate::trail::TurnOutput::default();
    state.trail_gains.reset();
    state.trail_gains_output = crate::trail::GainScheduleOutput::default();
    state.trail_landing.reset();
    state.trail_landing_output = crate::trail::LandingOutput::default();
    state.trail_allocator.reset();
    state.trail_allocator_output = crate::trail::AllocatorOutput::default();
    state.trail_voc_estimator.reset();
    let hw = state.trail_hardware_headroom_input();
    state.trail_bounds = crate::trail::precompute_motor_bounds(
        &state.trail_config,
        &hw,
        0.0,
        state.all_data_payloads.ride_state().mode(),
    );
    state.trail_i_fb_filtered_a = 0.0;
    state.trail_shadow.reset();
    state.trail_shadow_output = crate::trail::ShadowEvalOutput::default();
    reset_trail_experiments(state);
    state.trail_active_config = state.trail_config;
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn record_trail_telemetry_tick(state: &mut FloatOutBoyPackageState) {
    let active_setpoint = state.all_data_payloads.setpoints().board().as_degrees();
    let active_current = state.balance_loop.balance_current.current().as_amps();
    state.record_trail_tick_telemetry(crate::trail::TrailControlCompensationSnapshot {
        theta_load_active_deg: state.trail_setpoint_output.theta_load_deg,
        theta_load_shadow_deg: state.trail_shadow_output.theta_load_shadow_deg,
        setpoint_active_deg: active_setpoint,
        setpoint_shadow_deg: state.trail_shadow_output.setpoint_shadow_deg,
        i_cmd_active_a: active_current,
        i_cmd_shadow_a: state.trail_shadow_output.i_cmd_shadow_a,
        limit_flags: state.trail_setpoint_output.limit_flags,
        brake_demand: state.trail_brake_output.brake_demand,
        theta_brake_deg: state.trail_brake_output.theta_brake_deg,
        a_lat_g: state.trail_turn_output.a_lat_g,
        turn_conf: state.trail_turn_output.turn_conf,
        ff_derate: state.trail_turn_output.ff_derate,
        theta_turn_deg: state.trail_turn_output.theta_turn_deg,
        m_p: state.trail_gains_output.m_p,
        m_r: state.trail_gains_output.m_r,
        m_i: state.trail_gains_output.m_i,
        allocator: state.trail_allocator_output,
        shadow_active: state.trail_shadow_output.shadow_active,
        config_persist_failed: state.is_trail_config_persist_failed(),
    });
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn update_trail_control(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    above_duty_limit: bool,
) {
    let mode_enabled = match state.trail_config.mode {
        crate::trail::TrailMode::Disabled => false,
        crate::trail::TrailMode::ObserverOnly | crate::trail::TrailMode::TrailFeel => true,
    };
    let eligible =
        mode_enabled && crate::trail::trail_control_eligibility(phase.ride_state).is_eligible();
    let torque_constant = if state.trail_config.torque_constant_nm_per_a > 0.0 {
        state.trail_config.torque_constant_nm_per_a
    } else {
        state.motor_torque_constant().as_newton_meters_per_amp()
    };
    let angular_rate = imu.angular_rate;
    let gyro_axle =
        crate::balance::pitch_rate(phase.imu_roll, angular_rate.pitch(), angular_rate.yaw());
    let observer = state.trail_observer.step(
        &state.trail_config,
        crate::trail::ObserverInput {
            dt_s: elapsed.as_seconds(),
            eligible,
            wheelslip: phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected,
            v_vesc_m_s: state
                .all_data_payloads
                .vehicle_speed()
                .speed()
                .as_meters_per_second(),
            gyro_axle_rad_s: gyro_axle.as_radians_per_second(),
            i_q_meas_a: state
                .all_data_payloads
                .directional_motor_current()
                .current()
                .as_amps(),
            motor_torque_constant_nm_per_a: torque_constant,
        },
    );
    state.trail_observer_output = observer;

    let trail_feel_permitted = eligible
        && match state.trail_config.mode {
            crate::trail::TrailMode::TrailFeel => true,
            crate::trail::TrailMode::Disabled | crate::trail::TrailMode::ObserverOnly => false,
        };
    let wheelslip = phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected;
    let centering =
        phase.ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::Centering;
    let non_wheelslip_protection =
        phase.ride_state.setpoint_adjustment().is_pushback() || above_duty_limit || centering;
    let protection_active = wheelslip || non_wheelslip_protection;

    let setpoint_out = state.trail_setpoint.step(
        &state.trail_config,
        crate::trail::SetpointInput {
            dt_s: elapsed.as_seconds(),
            active_permitted: trail_feel_permitted,
            protection_active,
            observer,
        },
    );
    state.trail_setpoint_output = setpoint_out;

    let stock_setpoints = state.all_data_payloads.setpoints();
    apply_trail_active_setpoints(
        state,
        imu,
        phase,
        elapsed,
        TrailPhase2Gates {
            trail_feel_permitted,
            protection_active,
            landing_protection_active: non_wheelslip_protection,
        },
        setpoint_out.theta_load_deg,
        stock_setpoints,
    );

    let shadow_out = step_trail_shadow_eval(
        state,
        phase,
        (eligible, protection_active, trail_feel_permitted),
        elapsed,
        (
            observer,
            gyro_axle,
            stock_setpoints,
            setpoint_out.theta_load_deg,
        ),
    );
    state.trail_shadow_output = shadow_out;
    update_trail_shadow_experiments(state, imu, phase, elapsed, wheelslip, observer);
    state.trail_active_config = state.trail_config;
}

fn step_trail_shadow_eval(
    state: &mut FloatOutBoyPackageState,
    phase: &TransitionPhase,
    (eligible, protection_active, trail_feel_permitted): (bool, bool, bool),
    elapsed: VescSeconds,
    (observer, gyro_axle, stock_setpoints, active_theta_load_deg): (
        crate::trail::ObserverOutput,
        vescpkg_rs::prelude::AngularVelocity,
        crate::protocol::FloatOutBoyRealtimeRuntimeSetpoints,
        f32,
    ),
) -> crate::trail::ShadowEvalOutput {
    let loop_config = state.runtime_balance_loop_config();
    let motor_torque_constant = state.motor_torque_constant();
    state.trail_shadow.step(&crate::trail::ShadowEvalInput {
        config: state.trail_config,
        eligible,
        protection_active,
        elapsed,
        observer,
        stock_setpoint: stock_setpoints.board(),
        brake_tilt_setpoint: stock_setpoints.brake_tilt(),
        active_theta_load_deg,
        active_theta_brake_deg: if trail_feel_permitted {
            state.trail_brake_output.theta_brake_deg
        } else {
            0.0
        },
        active_theta_turn_deg: if trail_feel_permitted {
            state.trail_turn_output.theta_turn_deg
        } else {
            0.0
        },
        active_cmd_current_a: state.balance_loop.balance_current.current().as_amps(),
        balance_pitch: AngleDegrees::from(phase.balance_pitch),
        raw_pitch: AngleDegrees::from(phase.imu_pitch),
        pitch_rate: gyro_axle,
        motor_erpm: state.all_data_payloads.electrical_speed(),
        motor_current: state.all_data_payloads.motor_current(),
        motor_current_limits: state.motor_config.motor_current_limits,
        ride_mode: phase.ride_state.mode(),
        motor_torque_constant,
        loop_config,
    })
}

#[derive(Clone, Copy)]
struct TrailPhase2Gates {
    trail_feel_permitted: bool,
    protection_active: bool,
    landing_protection_active: bool,
}

fn apply_trail_active_setpoints(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    gates: TrailPhase2Gates,
    theta_load_deg: f32,
    stock_setpoints: crate::protocol::FloatOutBoyRealtimeRuntimeSetpoints,
) {
    let (brake_out, turn_out, _gains_out) = step_trail_phase2_modules(
        state,
        imu,
        phase,
        elapsed,
        gates,
        stock_setpoints.board().as_degrees() + theta_load_deg,
    );
    if gates.trail_feel_permitted {
        let theta_total = theta_load_deg + brake_out.theta_brake_deg + turn_out.theta_turn_deg;
        let adjusted = crate::protocol::FloatOutBoyRealtimeRuntimeSetpoints::new(
            stock_setpoints.board() + AngleDegrees::from_degrees(theta_total),
            stock_setpoints.atr(),
            AngleDegrees::from_degrees(brake_out.theta_brake_deg),
            stock_setpoints.torque_tilt(),
            AngleDegrees::from_degrees(turn_out.theta_turn_deg),
            stock_setpoints.remote(),
        );
        state.all_data_payloads.set_setpoints(adjusted);
    }
}

fn compute_brake_kp_eff(state: &FloatOutBoyPackageState, held_dir: f32) -> f32 {
    let torque_k = state
        .motor_torque_constant()
        .as_newton_meters_per_amp()
        .max(1.0e-3);
    let brake_pid_scale = if held_dir >= 0.0 {
        state.balance_loop.pid.kp_brake_scale.value()
    } else {
        state.balance_loop.pid.kp_accel_scale.value()
    };
    let m_p = if state.trail_config.gains_enable {
        state.trail_gains_output.m_p
    } else {
        1.0
    };
    state
        .serialized_config
        .balance()
        .kp()
        .effective_amps_per_degree()
        * (crate::motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp()
            / torque_k)
        * m_p
        * brake_pid_scale
}

fn step_trail_phase2_modules(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    gates: TrailPhase2Gates,
    load_plus_stock_deg: f32,
) -> (
    crate::trail::BrakeOutput,
    crate::trail::TurnOutput,
    crate::trail::GainScheduleOutput,
) {
    let wheelslip = phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected;
    let phase2_active =
        gates.trail_feel_permitted && phase.ride_state.mode() == FloatOutBoyMode::Normal;
    let observer = state.trail_observer_output;
    let dt_s = elapsed.as_seconds();
    let setpoint_brake_free_deg = load_plus_stock_deg + state.trail_turn.current_theta_turn_deg();
    let kp_eff_a_per_deg = compute_brake_kp_eff(state, observer.held_dir);

    let brake_out = state.trail_brake.step(
        &state.trail_config,
        crate::trail::BrakeInput {
            dt_s,
            mode_enabled: phase2_active,
            protection_active: gates.protection_active,
            s_v: observer.s_v,
            held_dir: observer.held_dir,
            confidence: observer.confidence,
            r_slow_m_s2: observer.r_slow_m_s2,
            balance_pitch_deg: AngleDegrees::from(phase.balance_pitch).as_degrees(),
            setpoint_brake_free_deg,
            i_fb_filtered_a: state.trail_i_fb_filtered_a,
            kp_eff_a_per_deg,
        },
    );
    state.trail_brake_output = brake_out;

    let q = state.balance_filter.orientation().quaternion();
    let quat_wxyz = [
        f32::from(q.w()),
        f32::from(q.x()),
        f32::from(q.y()),
        f32::from(q.z()),
    ];
    let angular_rate = imu.angular_rate;
    let gyro_rad_s = [
        angular_rate.roll().as_radians_per_second(),
        angular_rate.pitch().as_radians_per_second(),
        angular_rate.yaw().as_radians_per_second(),
    ];
    let turn_out = state.trail_turn.step(
        &state.trail_config,
        crate::trail::TurnInput {
            dt_s,
            mode_enabled: phase2_active,
            protection_active: gates.protection_active,
            quat_wxyz,
            gyro_rad_s,
            roll_rad: phase.imu_roll.as_radians(),
            wheelslip,
            v_board_m_s: observer.v_board_m_s,
            held_dir: observer.held_dir,
            r_slow_m_s2: observer.r_slow_m_s2,
            r_transient_m_s2: observer.r_transient_m_s2,
        },
    );
    state.trail_turn_output = turn_out;

    let mut gains_out = state.trail_gains.step(
        &state.trail_config,
        crate::trail::GainScheduleInput {
            dt_s,
            active: phase2_active,
            v_board_m_s: observer.v_board_m_s,
            held_dir: observer.held_dir,
            r_slow_m_s2: observer.r_slow_m_s2,
            confidence: observer.confidence,
        },
    );
    let landing_out = step_trail_landing(
        state,
        imu,
        dt_s,
        phase2_active && state.trail_config.gains_enable && !gates.landing_protection_active,
    );
    gains_out.m_r = crate::trail::compose_rate_multiplier(gains_out.m_r, landing_out.m_land_r);
    state.trail_gains_output = gains_out;
    let mut hw = state.trail_hardware_headroom_input();
    hw.v_oc_est_v = state
        .trail_voc_estimator
        .update(dt_s, hw.v_bus_v, hw.i_batt_unfiltered_a, hw.r_pack_ohm)
        .unwrap_or(0.0);
    state.trail_bounds = crate::trail::precompute_motor_bounds(
        &state.trail_config,
        &hw,
        observer.v_board_m_s,
        phase.ride_state.mode(),
    );

    (brake_out, turn_out, gains_out)
}

fn step_trail_landing(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    dt_s: f32,
    active: bool,
) -> crate::trail::LandingOutput {
    let imu_accel_g = imu.acceleration.map_axes(|x, y, z| {
        [
            x.acceleration().as_g(),
            y.acceleration().as_g(),
            z.acceleration().as_g(),
        ]
    });
    let interval = state.trail_imu_fast_latch.peek_landing_interval();
    let latched_or_sample = interval
        .map(|latched| (latched.accel_norm_min_g, latched.f_z_world_max_mps2))
        .or_else(|| {
            crate::trail::experiments_imu::accel_norm_and_fz_world(
                imu_accel_g,
                state.balance_filter.orientation(),
            )
        });
    let (imu_valid, accel_norm_min_g, f_z_world_max_mps2) = match latched_or_sample {
        Some((norm_g, f_z_w)) => (true, norm_g, f_z_w),
        None => (false, 0.0, 0.0),
    };
    let landing_out = state.trail_landing.step_with_interval(
        crate::trail::LandingInput {
            dt_s,
            active,
            accel_norm_min_g,
            f_z_world_max_mps2,
            imu_valid,
        },
        interval,
    );
    state.trail_landing_output = landing_out;
    landing_out
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn reset_trail_experiments(state: &mut FloatOutBoyPackageState) {
    state.trail_imu_exp.reset();
    state.trail_imu_exp_output = crate::trail::ImuExperimentsOutput::default();
    state.trail_shadow_ahrs.reset();
    state.trail_shadow_ahrs_output = crate::trail::ShadowAhrsOutput::default();
    state.trail_online_id.reset();
    state.trail_online_id_output = crate::trail::OnlineIdOutput::default();
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn update_trail_shadow_experiments(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    wheelslip: bool,
    observer: crate::trail::ObserverOutput,
) {
    let active_experiments = state.trail_config.shadow_eval
        && match state.trail_config.mode {
            crate::trail::TrailMode::Disabled => false,
            crate::trail::TrailMode::ObserverOnly | crate::trail::TrailMode::TrailFeel => true,
        }
        && crate::trail::trail_control_eligibility(phase.ride_state).is_eligible();

    let accel = imu.acceleration;
    let accel_g = accel.map_axes(|x, y, z| {
        [
            x.acceleration().as_g(),
            y.acceleration().as_g(),
            z.acceleration().as_g(),
        ]
    });
    let angular_rate = imu.angular_rate;
    let gyro_rad_s = [
        angular_rate.roll().as_radians_per_second(),
        angular_rate.pitch().as_radians_per_second(),
        angular_rate.yaw().as_radians_per_second(),
    ];
    let balance_orientation = state.balance_filter.orientation();
    let torque_constant = if state.trail_config.torque_constant_nm_per_a > 0.0 {
        state.trail_config.torque_constant_nm_per_a
    } else {
        state.motor_torque_constant().as_newton_meters_per_amp()
    };

    state.trail_imu_exp_output = state.trail_imu_exp.step(crate::trail::ImuExperimentsInput {
        dt_s: elapsed.as_seconds(),
        eligible: active_experiments,
        orientation: balance_orientation,
        accel_g,
        gyro_rad_s,
        v_board_m_s: observer.v_board_m_s,
        a_meas_board_m_s2: observer.a_meas_board_m_s2,
        observer_valid: observer.valid,
        wheelslip,
        observer_tau_s: state.trail_config.observer_tau_s,
        min_speed_m_s: state.trail_config.min_speed_m_s,
        rho_body_m: [0.0; 3],
    });

    let zero_mag = vescpkg_rs::prelude::ImuMagneticField::from_axes(
        vescpkg_rs::prelude::ImuMagneticFieldX::new(vescpkg_rs::prelude::MagneticFluxDensity::ZERO),
        vescpkg_rs::prelude::ImuMagneticFieldY::new(vescpkg_rs::prelude::MagneticFluxDensity::ZERO),
        vescpkg_rs::prelude::ImuMagneticFieldZ::new(vescpkg_rs::prelude::MagneticFluxDensity::ZERO),
    );
    let ahrs_sample = vescpkg_rs::prelude::ImuReadSample::from_parts(
        accel,
        angular_rate,
        zero_mag,
        vescpkg_rs::prelude::ImuSamplePeriod::new(elapsed),
    );
    state.trail_shadow_ahrs_output = state.trail_shadow_ahrs.step(crate::trail::ShadowAhrsInput {
        eligible: active_experiments,
        active_orientation: balance_orientation,
        gains: state.balance_filter.configured_gains(),
        accel_smoothing: state.balance_filter_accel_smoothing,
        sample: ahrs_sample,
        observer_valid: observer.valid,
        wheelslip,
        v_board_m_s: observer.v_board_m_s,
        a_meas_board_m_s2: observer.a_meas_board_m_s2,
    });

    if !active_experiments {
        state.trail_online_id.reset();
        state.trail_online_id_output = crate::trail::OnlineIdOutput::default();
        return;
    }

    let motor = state.trail_motor_id_sample;
    let roll_deg = vescpkg_rs::prelude::AngleDegrees::from(phase.imu_roll).as_degrees();
    state.trail_online_id_output = state.trail_online_id.step(
        &state.trail_config,
        crate::trail::OnlineIdInput {
            dt_s: elapsed.as_seconds(),
            eligible: active_experiments,
            observer_valid: observer.valid,
            wheelslip,
            v_board_m_s: observer.v_board_m_s,
            a_meas_board_m_s2: observer.a_meas_board_m_s2,
            held_dir: observer.held_dir,
            i_q_meas_a: state
                .all_data_payloads
                .directional_motor_current()
                .current()
                .as_amps(),
            torque_constant_nm_per_a: torque_constant,
            yaw_rate_rad_s: gyro_rad_s[2],
            roll_deg,
            v_bus_v: motor.v_bus_v,
            i_batt_unfiltered_a: motor.i_batt_unfiltered_a,
            foc_i_d_a: motor.foc_i_d_a,
            foc_i_q_a: motor.foc_i_q_a,
            foc_v_d_v: motor.foc_v_d_v,
            foc_v_q_v: motor.foc_v_q_v,
            erpm: phase.motor_erpm.as_revolutions_per_minute(),
            foc_motor_l_h: state.motor_config.foc_motor_l_h,
            foc_motor_flux_linkage_wb: state.motor_config.foc_motor_flux_linkage_wb,
            foc_motor_r_ohm: state.motor_config.foc_motor_r_ohm,
        },
    );
}

#[cfg(test)]
mod tests {
    use super::exceeds_low_voltage_sag_ratio;
    use vescpkg_rs::prelude::{Current, Voltage};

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
