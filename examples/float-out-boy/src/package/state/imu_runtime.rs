use super::BatteryVoltage;
use super::darkride::DarkRide;
use super::limits::{
    MOVING_FAULT_ROLL, REMOTE_SETPOINT_FAULT_ANGLE, push_start, quick_stop, traction_loss,
};
use super::reverse_stop::ReverseStop;
use super::{
    Angle, Current, FloatOutBoyBeeperAlert, FloatOutBoyChargingState, FloatOutBoyFootpadState,
    FloatOutBoyMode, FloatOutBoyPackageState, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyStateTransitionEffect, FloatOutBoyStateTransitionInput, FloatOutBoyStopCondition,
    FloatOutBoyWheelSlipState, Imu, MotorCurrent, RideModifierInput, Rpm, TimestampTicks,
    float_out_boy_state_transition,
};
use crate::protocol::saturating_trunc_f32_to_u8;
use crate::protocol::{FloatOutBoyBeepReason, FloatOutBoyRideState};
use vescpkg_rs::BmsFaults;
use vescpkg_rs::prelude::{
    BatteryCellCount, Resistance, RpmPerSecond, SignedRatio, Temperature, VescSeconds, Voltage,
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
    motor_acceleration: RpmPerSecond,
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
    balance_pitch: Angle,
    roll_abs: Angle,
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
    let bms_temperature_reason = if bms_faults.contains(BmsFaults::CELL_OVER_TEMPERATURE) {
        Some(Reason::CellOverTemperature)
    } else if bms_faults.contains(BmsFaults::CELL_UNDER_TEMPERATURE) {
        Some(Reason::CellUnderTemperature)
    } else if bms_faults.contains(BmsFaults::BMS_OVER_TEMPERATURE) {
        Some(Reason::BmsOverTemperature)
    } else {
        None
    };
    let warning_margin = Temperature::from_degrees_celsius(3.0);
    let tiltback_margin = Temperature::from_degrees_celsius(1.0);
    let motor_config = state.motor_config;
    let fet_threshold = motor_config.mosfet_temperature_limit_start.temperature() - warning_margin;
    let mot_threshold = motor_config.motor_temperature_limit_start.temperature() - warning_margin;
    let motor_temperature_warning = if state.mosfet_temperature.temperature() > fet_threshold {
        Some((
            Reason::MosfetTemperature,
            state.mosfet_temperature.temperature() > fet_threshold + tiltback_margin,
        ))
    } else if state.motor_temperature.temperature() > mot_threshold {
        Some((
            Reason::MotorTemperature,
            state.motor_temperature.temperature() > mot_threshold + tiltback_margin,
        ))
    } else {
        None
    };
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

enum ProtectiveTarget {
    Hold,
    SlewToward { target: Angle, step: Angle },
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum EarlyHvOutcome {
    #[default]
    Inactive,
    Debouncing,
    HardHvDebouncing,
    HardHvActive {
        target_angle: Angle,
    },
    Tiltback {
        target_angle: Angle,
    },
}

struct ProtectiveDecision {
    adjustment: Option<FloatOutBoySetpointAdjustment>,
    target: ProtectiveTarget,
    beep_reason: Option<FloatOutBoyBeepReason>,
    beeper_alert: Option<FloatOutBoyBeeperAlert>,
    early_hv: EarlyHvOutcome,
}

impl ProtectiveDecision {
    fn slew_pushback(
        adjustment: FloatOutBoySetpointAdjustment,
        target_angle: Option<Angle>,
        active_step: Angle,
        return_step: Angle,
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
                    target: Angle::ZERO,
                    step: return_step,
                },
            },
            beep_reason: Some(beep_reason),
            beeper_alert: Some(beeper_alert),
            early_hv: EarlyHvOutcome::Inactive,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EarlyHvTrigger {
    Immediate,
    HysteresisHold,
    Debouncing,
}

struct ActiveEarlyHv {
    frac: f32,
    trigger: EarlyHvTrigger,
}

/// Sustained regen-cutoff dwell (> 40 ms landing freefall confirmation) before Early HV triggers.
const REGEN_CUT_CONFIRM_S: f32 = 0.06;
/// Maximum inter-sample gap that still counts as continuous sampling for the regen-cutoff dwell.
const REGEN_CUT_MAX_CONTINUOUS_DT_S: f32 = 0.025;

fn early_hv_state(
    state: &FloatOutBoyPackageState,
    ride_state: FloatOutBoyRideState,
    signals: &ProtectionSignals,
) -> Option<ActiveEarlyHv> {
    if state.trail_config.mode != crate::trail::TrailMode::TrailFeel
        || !state.trail_config.early_hv_pushback_enable
        || !crate::trail::trail_control_eligibility(ride_state).is_eligible()
    {
        return None;
    }
    let margin_v = if state.trail_config.hv_margin_v.is_finite() {
        state.trail_config.hv_margin_v.max(0.0)
    } else {
        0.0
    };
    let high_v = signals.high_voltage_threshold.as_volts();
    let v_bus_v = signals.battery_voltage.as_volts();
    let v_oc_v = state
        .trail_voc_est_v
        .filter(|&v| v.is_finite() && v > 1.0)
        .unwrap_or(v_bus_v);
    let v_eff_v = v_bus_v.max(v_oc_v);
    if !crate::trail::all_finite(&[high_v, v_bus_v, v_eff_v]) || high_v <= 1.0 {
        return None;
    }
    let regen_max_a = state
        .motor_config
        .battery_current_limits
        .negative()
        .current()
        .as_amps()
        .abs();
    let fob_early_v = (high_v - margin_v).max(1.0);
    let (early_threshold_v, span_v, eff_regen_max_a) = match state.trail_regen_cut {
        Some(cut) => {
            let cut_start_v = cut.start_v();
            let cut_end_v = cut.end_v();
            let effective_early_v = fob_early_v.min(cut_start_v);
            let effective_ceil_v = high_v.min(cut_end_v).max(effective_early_v);
            let span_v = if effective_ceil_v > effective_early_v {
                (effective_ceil_v - effective_early_v).max(1.0e-3)
            } else {
                0.0
            };
            // Match VESC `mc_interface.c:2482-2490` linear regen taper across
            // `[l_battery_regen_cut_start + 0.1, l_battery_regen_cut_end - 0.1]`.
            let derated_regen_a = if v_eff_v < cut_start_v + 0.1 {
                regen_max_a
            } else if v_eff_v > cut_end_v - 0.1 {
                0.0
            } else {
                let t = ((v_eff_v - cut_start_v) / (cut_end_v - cut_start_v)).clamp(0.0, 1.0);
                regen_max_a * (1.0 - t)
            };
            (effective_early_v, span_v, derated_regen_a)
        }
        None => (fob_early_v, margin_v, regen_max_a),
    };
    let i_batt = state.trail_motor_id_sample.i_batt_unfiltered.as_amps();
    let low_regen_limit = eff_regen_max_a <= 1.0 && i_batt.is_finite() && i_batt < -0.5;
    let regen_starved = state.trail_regen_cut_elapsed_s.unwrap_or(0.0) >= REGEN_CUT_CONFIRM_S;
    let tight_regen = low_regen_limit || regen_starved;
    let volt_frac = if span_v > 1.0e-3 && v_eff_v > early_threshold_v {
        ((v_eff_v - early_threshold_v) / span_v).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let regen_frac = if low_regen_limit {
        ((-i_batt - 0.5) / 2.0).clamp(0.25, 1.0)
    } else if regen_starved {
        0.5
    } else {
        0.0
    };
    let raw_frac = volt_frac.max(regen_frac);
    let clear_hysteresis = v_eff_v < (early_threshold_v - 0.5).max(1.0) && !tight_regen;
    let hold_hysteresis = state.trail_early_hv_status.holds_hysteresis() && !clear_hysteresis;
    if raw_frac <= 0.0 && !hold_hysteresis {
        return None;
    }
    // A low configured regen limit alone must not skip the 0.5 s debounce
    // without pack voltage in the Early HV band or sustained regen-collapse dwell.
    let immediate = regen_starved || volt_frac >= 0.5 || (low_regen_limit && volt_frac > 0.0);
    let trigger = if immediate {
        EarlyHvTrigger::Immediate
    } else if hold_hysteresis {
        EarlyHvTrigger::HysteresisHold
    } else {
        EarlyHvTrigger::Debouncing
    };
    Some(ActiveEarlyHv {
        frac: raw_frac,
        trigger,
    })
}

fn early_hv_tiltback_target(
    state: &FloatOutBoyPackageState,
    early: &ActiveEarlyHv,
    system_time_ticks: TimestampTicks,
) -> Option<Angle> {
    let tiltback = match early.trigger {
        EarlyHvTrigger::Immediate | EarlyHvTrigger::HysteresisHold => true,
        EarlyHvTrigger::Debouncing => state
            .trail_early_hv_ticks
            .has_elapsed(system_time_ticks, VescSeconds::from_seconds(0.5)),
    };
    if !tiltback {
        return None;
    }
    let full_hv_deg = state
        .serialized_config
        .high_voltage_pushback_angle()
        .as_degrees();
    let target_deg = (full_hv_deg * (0.25 + 0.75 * early.frac))
        .max(state.trail_early_hv_status.retained_angle().as_degrees())
        .min(full_hv_deg);
    Some(Angle::from_degrees(target_deg))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn build_early_hv_decision(
    state: &FloatOutBoyPackageState,
    phase: &TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: TimestampTicks,
    (hv_step, return_step): (Angle, Angle),
) -> Option<ProtectiveDecision> {
    let early = early_hv_state(state, phase.ride_state, signals)?;
    let target = early_hv_tiltback_target(state, &early, system_time_ticks);
    let mut decision = ProtectiveDecision::slew_pushback(
        FloatOutBoySetpointAdjustment::PushbackHighVoltage,
        target,
        hv_step,
        return_step,
        phase.motor_erpm,
        FloatOutBoyBeepReason::HighVoltage,
        FloatOutBoyBeeperAlert::Short(3),
    );
    decision.early_hv = match target {
        Some(target_angle) => EarlyHvOutcome::Tiltback { target_angle },
        None => EarlyHvOutcome::Debouncing,
    };
    Some(decision)
}

fn exceeds_low_voltage_sag_ratio(voltage_delta: Voltage, motor_current: Current) -> bool {
    // Preserve upstream C operation order (`(v_diff * 20.0f / current) > 1.0f`)
    // rather than multiplying current by inexact `0.05_f32` ohms.
    (voltage_delta * 20.0) / motor_current > Resistance::from_ohms(1.0)
}

fn positive_slew_step(speed: vescpkg_rs::prelude::AngularVelocity, elapsed: VescSeconds) -> Angle {
    vescpkg_rs::angle_step(
        if speed.is_positive() {
            speed
        } else {
            vescpkg_rs::prelude::AngularVelocity::from_degrees_per_second(1.0)
        },
        elapsed,
    )
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn build_low_voltage_decision(
    state: &FloatOutBoyPackageState,
    phase: &TransitionPhase,
    signals: &ProtectionSignals,
    (lv_step, return_step): (Angle, Angle),
) -> Option<ProtectiveDecision> {
    if !(signals.battery_voltage < signals.low_voltage_threshold
        || signals.has_bms_fault(BmsFaults::CELL_UNDER_VOLTAGE))
    {
        return None;
    }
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
    Some(ProtectiveDecision::slew_pushback(
        FloatOutBoySetpointAdjustment::PushbackLowVoltage,
        tiltback.then(|| state.serialized_config.low_voltage_pushback_angle()),
        lv_step,
        return_step,
        phase.motor_erpm,
        beep_reason,
        FloatOutBoyBeeperAlert::Short(3),
    ))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn build_hard_hv_decision(
    state: &FloatOutBoyPackageState,
    phase: &TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: TimestampTicks,
    (hv_step, return_step): (Angle, Angle),
) -> Option<ProtectiveDecision> {
    let beep_reason = if signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE) {
        FloatOutBoyBeepReason::CellHighVoltage
    } else {
        FloatOutBoyBeepReason::HighVoltage
    };
    let hard_hv_tiltback = state
        .high_voltage_ticks
        .older_than(system_time_ticks, VescSeconds::from_seconds(0.5))
        || signals.battery_voltage > signals.high_voltage_threshold + Voltage::from_volts(1.0)
        || signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE);
    let full_hv_angle = state.serialized_config.high_voltage_pushback_angle();
    let (target_angle, early_hv) = if hard_hv_tiltback {
        (
            Some(full_hv_angle),
            EarlyHvOutcome::HardHvActive {
                target_angle: full_hv_angle,
            },
        )
    } else if signals.has_bms_fault(BmsFaults::CELL_UNDER_VOLTAGE) {
        // Yield during the Hard HV debounce window so an active cell undervoltage fault
        // is decided by `build_low_voltage_decision` (`CellLowVoltage`) across consecutive
        // ticks rather than being preempted by non-tiltback HV debounce or Early HV.
        return None;
    } else if let Some(early) = early_hv_state(state, phase.ride_state, signals) {
        match early_hv_tiltback_target(state, &early, system_time_ticks) {
            Some(scaled_angle) => (
                Some(scaled_angle),
                EarlyHvOutcome::Tiltback {
                    target_angle: scaled_angle,
                },
            ),
            None => (None, EarlyHvOutcome::HardHvDebouncing),
        }
    } else {
        (None, EarlyHvOutcome::Inactive)
    };
    let mut decision = ProtectiveDecision::slew_pushback(
        FloatOutBoySetpointAdjustment::PushbackHighVoltage,
        target_angle,
        hv_step,
        return_step,
        phase.motor_erpm,
        beep_reason,
        FloatOutBoyBeeperAlert::Short(3),
    );
    decision.early_hv = early_hv;
    Some(decision)
}

fn select_voltage_or_temp_decision(
    state: &FloatOutBoyPackageState,
    phase: &TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: TimestampTicks,
    duty: SignedRatio,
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
    // `duty` is the EMA of `telemetry.duty_cycle.magnitude()` (non-negative in
    // both forward and reverse travel, matching Refloat `motor_data.c:144`).
    if duty > SignedRatio::from_ratio_const(0.05)
        && (signals.battery_voltage > signals.high_voltage_threshold
            || signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE))
        && let Some(decision) = build_hard_hv_decision(
            state,
            phase,
            signals,
            system_time_ticks,
            (hv_step, return_step),
        )
    {
        return Some(decision);
    }
    let alert_long = if signals.has_bms_fault(BmsFaults::CONNECTION) {
        Some((
            FloatOutBoySetpointAdjustment::PushbackError,
            Some(state.serialized_config.high_voltage_pushback_angle()),
            FloatOutBoyBeepReason::BmsConnection,
        ))
    } else if let Some((reason, tiltback)) = signals.motor_temperature_warning {
        Some((
            FloatOutBoySetpointAdjustment::PushbackTemperature,
            tiltback.then(|| state.serialized_config.low_voltage_pushback_angle()),
            reason,
        ))
    } else {
        signals.bms_temperature_reason.map(|reason| {
            (
                FloatOutBoySetpointAdjustment::PushbackTemperature,
                Some(state.serialized_config.low_voltage_pushback_angle()),
                reason,
            )
        })
    };
    if let Some((adjustment, target_angle, reason)) = alert_long {
        return Some(ProtectiveDecision::slew_pushback(
            adjustment,
            target_angle,
            hv_step,
            return_step,
            phase.motor_erpm,
            reason,
            FloatOutBoyBeeperAlert::Long(3),
        ));
    }
    if duty > SignedRatio::from_ratio_const(0.05)
        && let Some(decision) =
            build_low_voltage_decision(state, phase, signals, (lv_step, return_step))
    {
        return Some(decision);
    }
    if duty > SignedRatio::from_ratio_const(0.05)
        && let Some(decision) = build_early_hv_decision(
            state,
            phase,
            signals,
            system_time_ticks,
            (hv_step, return_step),
        )
    {
        return Some(decision);
    }
    None
}

fn speed_pushback_decision(
    state: &FloatOutBoyPackageState,
    elapsed: VescSeconds,
) -> Option<ProtectiveDecision> {
    let speed = state.all_data_payloads.vehicle_speed().speed();
    let threshold = state.serialized_config.speed_pushback_threshold();
    (threshold.is_positive() && speed.abs() > threshold).then(|| ProtectiveDecision {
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
        early_hv: EarlyHvOutcome::Inactive,
    })
}

fn select_protective_setpoint(
    state: &FloatOutBoyPackageState,
    phase: &TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: TimestampTicks,
    board_setpoint: Angle,
    elapsed: VescSeconds,
) -> ProtectiveDecision {
    let duty = state.all_data_payloads.duty_cycle().ratio();
    if duty > SignedRatio::from(state.runtime_duty_pushback_threshold()) {
        return ProtectiveDecision {
            adjustment: (phase.ride_state.mode() != FloatOutBoyMode::Flywheel)
                .then_some(FloatOutBoySetpointAdjustment::PushbackDuty),
            target: ProtectiveTarget::SlewToward {
                target: directional_angle(state.runtime_duty_pushback_angle(), phase.motor_erpm),
                step: state.runtime_duty_pushback_step_elapsed(elapsed),
            },
            beep_reason: None,
            beeper_alert: None,
            early_hv: EarlyHvOutcome::Inactive,
        };
    }
    if let Some(decision) =
        select_voltage_or_temp_decision(state, phase, signals, system_time_ticks, duty, elapsed)
    {
        // Only a debouncing Early HV (not yet tilting back) yields to active speed pushback;
        // once Early HV enters active `Tiltback` (either immediate or after 0.5 s debounce),
        // voltage protection promotes over speed pushback just like Hard HV and Low Voltage.
        if decision.early_hv == EarlyHvOutcome::Debouncing
            && let Some(mut speed_decision) = speed_pushback_decision(state, elapsed)
        {
            speed_decision.early_hv = EarlyHvOutcome::Debouncing;
            return speed_decision;
        }
        return decision;
    }
    if let Some(speed_decision) = speed_pushback_decision(state, elapsed) {
        return speed_decision;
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
                target: Angle::ZERO,
                step: state.runtime_tiltback_return_step_elapsed(elapsed),
            }
        },
        beep_reason: None,
        beeper_alert: None,
        early_hv: EarlyHvOutcome::Inactive,
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn apply_protective_setpoint(
    state: &FloatOutBoyPackageState,
    phase: &mut TransitionPhase,
    signals: &ProtectionSignals,
    system_time_ticks: TimestampTicks,
    board_setpoint: &mut Angle,
    elapsed: VescSeconds,
) -> EarlyHvOutcome {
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
    decision.early_hv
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
    board_setpoint: &mut Angle,
    above_duty_limit: bool,
    (system_time_ticks, elapsed): (TimestampTicks, VescSeconds),
) {
    let darkride = phase.ride_state.darkride();
    if !darkride.is_active()
        && state
            .reverse_stop
            .should_enter(state.serialized_config.faults().reversestop_enabled())
    {
        state.trail_early_hv_status = super::EarlyHvPushbackStatus::Inactive;
        state.trail_early_hv_ticks.disarm();
        *board_setpoint = state.reverse_stop.setpoint();
        phase.set_adjustment(FloatOutBoySetpointAdjustment::ReverseStop);
    } else if phase.ride_state.mode() != FloatOutBoyMode::Flywheel
        && phase.motor_acceleration.abs() > traction_loss::ACCELERATION_DETECT
        && phase.motor_acceleration.is_negative() == phase.motor_erpm.is_negative()
        && state.all_data_payloads.duty_cycle().ratio() > traction_loss::DUTY
        && phase.motor_erpm.abs() > traction_loss::ERPM
    {
        state.trail_early_hv_status = super::EarlyHvPushbackStatus::Inactive;
        state.trail_early_hv_ticks.disarm();
        phase.ride_state = phase
            .ride_state
            .with_wheelslip(FloatOutBoyWheelSlipState::Detected)
            .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::None);
        state.wheelslip_ticks.restart(system_time_ticks);
        if darkride.is_active() {
            state.traction_control = true;
        }
    } else if phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected {
        state.trail_early_hv_status = super::EarlyHvPushbackStatus::Inactive;
        state.trail_early_hv_ticks.disarm();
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
        let early_hv = apply_protective_setpoint(
            state,
            phase,
            signals,
            system_time_ticks,
            board_setpoint,
            elapsed,
        );
        match early_hv {
            EarlyHvOutcome::Inactive => {
                state.trail_early_hv_status = super::EarlyHvPushbackStatus::Inactive;
                state.trail_early_hv_ticks.disarm();
            }
            EarlyHvOutcome::Debouncing | EarlyHvOutcome::HardHvDebouncing => {
                state.trail_early_hv_status = super::EarlyHvPushbackStatus::Inactive;
                state.trail_early_hv_ticks.arm_if_unarmed(system_time_ticks);
            }
            EarlyHvOutcome::HardHvActive { target_angle } => {
                state.trail_early_hv_status = super::EarlyHvPushbackStatus::PostHardHvHold {
                    retained_angle: target_angle,
                };
                state.trail_early_hv_ticks.disarm();
            }
            EarlyHvOutcome::Tiltback { target_angle } => {
                state.trail_early_hv_status.update_tiltback(target_angle);
            }
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn refresh_voc_and_hv_hysteresis(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    system_time_ticks: TimestampTicks,
    elapsed: VescSeconds,
) -> ProtectionSignals {
    let v_bus_v = state
        .all_data_payloads
        .motor_battery_voltage()
        .voltage()
        .as_volts();
    state.trail_voc_est_v = state
        .trail_voc_estimator
        .update(
            elapsed.as_seconds(),
            v_bus_v,
            state.trail_motor_id_sample.i_batt_unfiltered.as_amps(),
            state.trail_config.r_pack_default_ohm,
        )
        .filter(|&v| v.is_finite() && v > 1.0);
    let signals = protection_signals(state);
    let high_v = signals.high_voltage_threshold.as_volts();
    let v_eff_v = v_bus_v.max(state.trail_voc_est_v.unwrap_or(v_bus_v));
    let duty_abs = state.motor_duty_raw.as_ratio().abs();
    let erpm = state
        .all_data_payloads
        .electrical_speed()
        .rpm()
        .as_revolutions_per_minute();
    let travel_sign = if erpm.abs() > 100.0 {
        erpm.signum()
    } else {
        0.0
    };
    let cmd_dir_a = state.balance_loop.balance_current.current().as_amps() * travel_sign;
    let meas_dir_a = state
        .all_data_payloads
        .directional_motor_current()
        .current()
        .as_amps()
        * travel_sign;
    let i_batt = state.trail_motor_id_sample.i_batt_unfiltered.as_amps();
    let thresh = crate::trail::landing::DEFAULT_AIR_ACCEL_NORM_THRESH_G;
    let imu_norm_sq = imu.acceleration.norm_sq_g();
    let sample_freefall = !imu_norm_sq.is_finite() || imu_norm_sq < thresh * thresh;
    let latch_freefall = state
        .trail_imu_fast_latch
        .peek_landing_interval()
        .is_some_and(|latched| {
            !latched.accel_norm_min.is_finite() || latched.accel_norm_min.as_g() < thresh
        });
    let freefall_sample = sample_freefall || latch_freefall;
    let airborne =
        state.trail_landing_output.phase == crate::trail::LandingPhase::InAir || freefall_sample;
    let dt_s = elapsed.as_seconds();
    // On stock VESC 6.05/7.00 without exposed valid regen-cut thresholds, ESC-level
    // regen cutoff collapses actual braking current (`meas_dir_a` and `i_batt`)
    // toward zero even while the balance loop commands strong braking. Only count
    // consecutive samples within `REGEN_CUT_MAX_CONTINUOUS_DT_S` so unsampled gaps
    // cannot trigger immediate Early HV tiltback.
    let regen_starved_tick = state.trail_config.mode == crate::trail::TrailMode::TrailFeel
        && state.trail_config.early_hv_pushback_enable
        && state.trail_regen_cut.is_none()
        && !airborne
        && crate::trail::all_finite(&[dt_s, i_batt])
        && dt_s > 0.0
        && dt_s <= REGEN_CUT_MAX_CONTINUOUS_DT_S
        && v_eff_v >= 0.88 * high_v
        && duty_abs >= 0.25
        && cmd_dir_a < -8.0
        && meas_dir_a > -2.0
        && meas_dir_a < 2.0
        && i_batt > -0.75
        && i_batt < 1.0;
    // On the first qualifying sample (`None`), arm the dwell timer at `0.0` instead of
    // crediting the preceding non-qualifying interval; accumulate only between consecutive
    // qualifying samples separated by at most `REGEN_CUT_MAX_CONTINUOUS_DT_S`.
    state.trail_regen_cut_elapsed_s = if regen_starved_tick {
        Some(match state.trail_regen_cut_elapsed_s {
            None => 0.0,
            Some(elapsed_s) => (elapsed_s + dt_s).min(0.5),
        })
    } else {
        None
    };
    if signals.battery_voltage < signals.high_voltage_threshold
        && !signals.has_bms_fault(BmsFaults::CELL_OVER_VOLTAGE)
    {
        state.high_voltage_ticks.restart(system_time_ticks);
    }
    signals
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
        let balance_pitch = phase.balance_pitch;
        state.runtime_board_setpoint = balance_pitch;
        state.all_data_payloads.reset_runtime_outputs(balance_pitch);
    }

    if phase.run_state == FloatOutBoyRunState::Running
        && phase.transition_effect == FloatOutBoyStateTransitionEffect::Unchanged
    {
        let above_duty_limit =
            advance_running_control(state, imu, system_time_ticks, &mut phase, elapsed);
        update_trail_control(state, imu, &phase, elapsed, above_duty_limit);
    } else {
        reset_trail_runtime_state(state);
    }
    if state.data_recorder_profile
        == float_out_boy_protocol::trail_telemetry::DataRecorderProfile::TrailContactInput
    {
        sample_trail_contact_from_runtime(state, imu, &phase, elapsed);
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
    state.reset_trail_protection_runtime();
    state.trail_voc_estimator.reset();
    let hw = state.trail_hardware_headroom_input();
    state.trail_bounds = crate::trail::precompute_motor_bounds(
        &state.trail_config,
        &hw,
        crate::trail::BoardSpeed::ZERO,
        state.all_data_payloads.ride_state().mode(),
    );
    state.trail_i_fb_filtered = crate::trail::RideCurrent::ZERO;
    state.trail_shadow.reset();
    state.trail_shadow_output = crate::trail::ShadowEvalOutput::default();
    state.trail_contact.reset();
    state.trail_contact_output = crate::trail::ContactOutput::default();
    if state.trail_contact_activity == super::TrailContactActivity::Active {
        state.trail_contact_activity = super::TrailContactActivity::Idle;
        state.trail_contact_telemetry.note_reset();
    }
    reset_trail_experiments(state);
    state.set_trail_active_config(state.trail_config);
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn record_trail_telemetry_tick(state: &mut FloatOutBoyPackageState) {
    let active_setpoint = state.all_data_payloads.setpoints().board().as_degrees();
    let active_current = state.balance_loop.balance_current.current().as_amps();
    let mut limit_flags = state.trail_setpoint_output.limit_flags;
    limit_flags.insert(state.trail_unloaded_guard_output.limit_flags());
    if state.trail_early_hv_status.is_active() {
        limit_flags.insert(float_out_boy_protocol::trail_telemetry::TRAIL_LIMIT_EARLY_HV_PUSHBACK);
    }
    state.record_trail_tick_telemetry(&crate::trail::TrailControlCompensationSnapshot {
        theta_load_active_deg: state.trail_setpoint_output.theta_load.as_degrees(),
        theta_load_shadow_deg: state.trail_shadow_output.theta_load_shadow_deg,
        setpoint_active_deg: active_setpoint,
        setpoint_shadow_deg: state.trail_shadow_output.setpoint_shadow_deg,
        i_cmd_active_a: active_current,
        i_cmd_shadow_a: state.trail_shadow_output.i_cmd_shadow_a,
        limit_flags,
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
    let plant = state.trail_plant_params(&state.trail_config);
    let angular_rate = imu.angular_rate;
    let gyro_axle =
        crate::balance::pitch_rate(phase.imu_roll, angular_rate.pitch(), angular_rate.yaw());
    let propulsion_gain_override = state
        .trail_online_id
        .active_propulsion_gain(&state.trail_config);
    let observer = state.trail_observer.step_with_propulsion_gain(
        &state.trail_config,
        crate::trail::ObserverInput {
            dt: elapsed,
            eligible,
            wheelslip: phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected,
            v_vesc: state.all_data_payloads.vehicle_speed(),
            gyro_axle,
            i_q_meas: state.all_data_payloads.directional_motor_current(),
            torque_constant: plant.torque_constant,
            wheel_radius: plant.wheel_radius,
        },
        propulsion_gain_override,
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
            dt: elapsed,
            active_permitted: trail_feel_permitted,
            protection_active,
            observer,
        },
    );
    state.trail_setpoint_output = setpoint_out;

    update_trail_ahrs_and_imu_experiments(state, imu, phase, elapsed, wheelslip, observer);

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
        setpoint_out.theta_load,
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
            setpoint_out.theta_load.as_degrees(),
        ),
    );
    state.trail_shadow_output = shadow_out;
    update_trail_online_id_experiment(
        state,
        imu,
        phase,
        elapsed,
        wheelslip || state.trail_unloaded_guard_output.slip_tc_active,
        observer,
        plant,
    );
    update_trail_contact_observer(state, imu, phase, elapsed, wheelslip, observer, plant);
    state.set_trail_active_config(state.trail_config);
}

fn resolve_contact_tick_context(
    state: &FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
) -> (
    bool,
    crate::trail::ImuOrientationSource,
    Option<crate::trail::experiments_imu::LatchedLandingInterval>,
    Option<crate::trail::LandingSample>,
    bool,
) {
    let mode_enabled = match state.trail_config.mode {
        crate::trail::TrailMode::Disabled => false,
        crate::trail::TrailMode::ObserverOnly | crate::trail::TrailMode::TrailFeel => true,
    };
    let trail_feel_mode = match state.trail_config.mode {
        crate::trail::TrailMode::TrailFeel => true,
        crate::trail::TrailMode::Disabled | crate::trail::TrailMode::ObserverOnly => false,
    };
    let eligible =
        mode_enabled && crate::trail::trail_control_eligibility(phase.ride_state).is_eligible();
    let active_aided = trail_feel_mode
        && state.trail_config.aided_ahrs_enable
        && state.trail_config.aided_ahrs_strength > 0.0;
    let orientation = if let Some(active_aided_ori) = active_aided
        .then_some(state.trail_active_ahrs_orientation)
        .flatten()
    {
        crate::trail::ImuOrientationSource::Aided(active_aided_ori)
    } else if let Some(aided_orientation) = state
        .trail_shadow_ahrs_output
        .valid
        .then(|| state.trail_shadow_ahrs.aided_orientation())
        .flatten()
    {
        crate::trail::ImuOrientationSource::Aided(aided_orientation)
    } else {
        crate::trail::ImuOrientationSource::Unaided(state.balance_filter.orientation())
    };
    let latched = state.trail_imu_fast_latch.peek_landing_interval();
    let landing_fallback = if latched.is_some() {
        None
    } else {
        crate::trail::accel_norm_and_fz_world(
            crate::trail::BodyAccelG::from_imu(imu.acceleration),
            orientation.as_imu_orientation(),
        )
        .and_then(|(norm_g, f_z_w)| crate::trail::LandingSample::try_new(norm_g, f_z_w))
    };
    let ka_converged =
        state.trail_config.calibration_id != 0 || state.trail_online_id_output.rls_valid;
    (
        eligible,
        orientation,
        latched,
        landing_fallback,
        ka_converged,
    )
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn update_trail_contact_observer(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    wheelslip: bool,
    observer: crate::trail::ObserverOutput,
    plant: super::TrailPlantParams,
) {
    let (eligible, orientation, latched, landing_fallback, ka_converged) =
        resolve_contact_tick_context(state, imu, phase);
    if !eligible {
        state.trail_contact.reset();
        state.trail_contact_output = crate::trail::ContactOutput::default();
        if state.trail_contact_activity == super::TrailContactActivity::Active {
            state.trail_contact_activity = super::TrailContactActivity::Idle;
            state.trail_contact_telemetry.note_reset();
        }
        return;
    }

    let contact_in = crate::trail::ContactInput {
        dt: elapsed,
        eligible,
        observer_valid: observer.valid,
        wheelslip_stock: wheelslip,
        orientation,
        accel: crate::trail::BodyAccelG::from_imu(imu.acceleration),
        gyro: crate::trail::BodyGyroRadS::from_imu(imu.angular_rate),
        rho_body: state.trail_rho_body,
        latched,
        landing_fallback,
        v_vesc: state.all_data_payloads.vehicle_speed(),
        i_q_meas: state.all_data_payloads.directional_motor_current(),
        a_free_raw: observer.a_free_raw,
        propulsion_gain: observer.propulsion_gain,
        ka_converged,
        wheel_radius: plant.wheel_radius,
        r_slow: observer.r_slow,
        held_dir: observer.held_dir,
        any_ahrs_timed_out: state.trail_shadow_ahrs.timed_out(),
    };
    let out = state.trail_contact.step(&contact_in);
    state.trail_contact_activity = super::TrailContactActivity::Active;
    state.trail_contact_output = out;
    state.trail_contact_telemetry.record_tick(out, elapsed);
}

fn build_contact_latched_sample(
    latched: Option<crate::trail::experiments_imu::LatchedLandingInterval>,
) -> Option<float_out_boy_protocol::trail_contact::TrailContactLatchedSample> {
    use float_out_boy_protocol::trail_contact::{TrailContactLatchedSample, duration_s_to_wire_us};
    latched.map(|interval| {
        let post_lead = interval.post_leading_f_z_max.as_meters_per_second_squared();
        let post_arm = interval
            .post_self_arm_f_z_max
            .as_meters_per_second_squared();
        TrailContactLatchedSample {
            accel_norm_min_g: Some(interval.accel_norm_min.as_g()),
            f_z_world_max_mps2: Some(interval.f_z_world_max.as_meters_per_second_squared()),
            had_non_low_g: interval.had_non_low_g,
            post_leading_f_z_max_mps2: post_lead.is_finite().then_some(post_lead),
            post_self_arm_f_z_max_mps2: post_arm.is_finite().then_some(post_arm),
            leading_low_g_us: duration_s_to_wire_us(interval.leading_low_g_s),
            trailing_low_g_us: duration_s_to_wire_us(interval.trailing_low_g_s),
            max_contiguous_low_g_us: duration_s_to_wire_us(interval.max_contiguous_low_g_s),
        }
    })
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn sample_trail_contact_from_runtime(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
) {
    use float_out_boy_protocol::trail_contact::{
        TrailContactFallbackSample, TrailContactSampleFlags, TrailContactSampleV1,
    };
    let (eligible, orientation, latched, landing_fallback, ka_converged) =
        resolve_contact_tick_context(state, imu, phase);
    let elapsed_s = elapsed.as_seconds();
    let dt_us = if elapsed_s.is_finite() && elapsed_s > 0.0 {
        let rounded =
            vesc_protocol::buffer::saturating_trunc_f32_to_u32(elapsed_s * 1_000_000.0 + 0.5)
                .clamp(1, u32::from(u16::MAX));
        u16::try_from(rounded).unwrap_or(u16::MAX)
    } else {
        0
    };
    let running = phase.run_state == FloatOutBoyRunState::Running
        && phase.transition_effect == FloatOutBoyStateTransitionEffect::Unchanged;
    let observer = state.trail_observer_output;
    let wheelslip = phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected;
    let accel_arr = crate::trail::BodyAccelG::from_imu(imu.acceleration).as_array();
    let gyro_arr = crate::trail::BodyGyroRadS::from_imu(imu.angular_rate).as_array();
    let quat = orientation
        .as_imu_orientation()
        .quaternion()
        .normalized()
        .map(|q| {
            [
                q.w().as_f32(),
                q.x().as_f32(),
                q.y().as_f32(),
                q.z().as_f32(),
            ]
        });
    let mut flags = TrailContactSampleFlags::EMPTY;
    if eligible && running {
        flags.insert(TrailContactSampleFlags::ELIGIBLE);
    }
    if running && observer.valid {
        flags.insert(TrailContactSampleFlags::OBSERVER_VALID);
    }
    if wheelslip {
        flags.insert(TrailContactSampleFlags::WHEELSLIP);
    }
    if orientation.is_aided() {
        flags.insert(TrailContactSampleFlags::IS_AIDED);
    }
    if ka_converged {
        flags.insert(TrailContactSampleFlags::KA_CONVERGED);
    }
    if imu.is_ready {
        flags.insert(TrailContactSampleFlags::IMU_VALID);
    }
    if state.trail_shadow_ahrs.timed_out() {
        flags.insert(TrailContactSampleFlags::ANY_AHRS_TIMED_OUT);
    }
    let latched_wire = build_contact_latched_sample(latched);
    let fallback_wire = landing_fallback.map(|fb| TrailContactFallbackSample {
        accel_norm_min_g: Some(fb.accel_norm_min().as_g()),
        f_z_world_max_mps2: Some(fb.f_z_world_max().as_meters_per_second_squared()),
    });
    let sample = TrailContactSampleV1 {
        ts_us: u32::try_from(state.trail_device_time_us & u64::from(u32::MAX)).unwrap_or(0),
        seq: u16::try_from(state.trail_main_seq & u32::from(u16::MAX)).unwrap_or(0),
        dt_us,
        flags,
        a_free_raw_m_s2: (running && observer.propulsion_gain.is_some())
            .then_some(observer.a_free_raw.as_meters_per_second_squared()),
        accel_g: accel_arr,
        gyro_rad_s: gyro_arr,
        quat_wxyz: quat,
        v_vesc_m_s: state
            .all_data_payloads
            .vehicle_speed()
            .speed()
            .as_meters_per_second(),
        i_q_meas_a: state
            .all_data_payloads
            .directional_motor_current()
            .current()
            .as_amps(),
        propulsion_gain_m_s2_per_a: observer
            .propulsion_gain
            .map(crate::trail::PropulsionGain::as_m_s2_per_a),
        r_slow_m_s2: running.then_some(observer.r_slow.as_meters_per_second_squared()),
        latched: latched_wire,
        landing_fallback: fallback_wire,
        held_dir: if running { observer.held_dir } else { 1.0 },
    };
    state.sample_trail_contact_data_recorder(sample);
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
    let active_theta_brake_deg = if trail_feel_permitted {
        state.trail_brake_output.theta_brake_deg
    } else {
        0.0
    };
    let active_theta_turn_deg = if trail_feel_permitted {
        state.trail_turn_output.theta_turn_deg
    } else {
        0.0
    };
    let loop_config = state.runtime_balance_loop_config();
    let motor_torque_constant = state.motor_torque_constant();
    state.trail_shadow.step(&crate::trail::ShadowEvalInput {
        config: &state.trail_config,
        eligible,
        protection_active,
        elapsed,
        observer: &observer,
        stock_setpoint: stock_setpoints.board(),
        brake_tilt_setpoint: stock_setpoints.brake_tilt(),
        active_theta_load_deg,
        active_theta_brake_deg,
        active_theta_turn_deg,
        active_loop_state: &state.balance_loop,
        balance_pitch: phase.balance_pitch,
        raw_pitch: phase.imu_pitch,
        pitch_rate: gyro_axle,
        motor_erpm: state.all_data_payloads.electrical_speed(),
        motor_current: state.all_data_payloads.motor_current(),
        motor_current_limits: &state.motor_config.motor_current_limits,
        ride_mode: phase.ride_state.mode(),
        motor_torque_constant,
        loop_config: &loop_config,
    })
}

#[derive(Clone, Copy)]
struct TrailPhase2Gates {
    trail_feel_permitted: bool,
    protection_active: bool,
    landing_protection_active: bool,
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn apply_trail_active_setpoints(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    gates: TrailPhase2Gates,
    theta_load: Angle,
    stock_setpoints: crate::protocol::FloatOutBoyRealtimeRuntimeSetpoints,
) {
    let theta_load_deg = theta_load.as_degrees();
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
            stock_setpoints.board() + Angle::from_degrees(theta_total),
            stock_setpoints.atr(),
            Angle::from_degrees(brake_out.theta_brake_deg),
            stock_setpoints.torque_tilt(),
            Angle::from_degrees(turn_out.theta_turn_deg),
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
        state.balance_loop.pid.kp_brake_scale
    } else {
        state.balance_loop.pid.kp_accel_scale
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
        .scaled_by(brake_pid_scale)
        .effective_amps_per_degree()
        * (crate::motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp()
            / torque_k)
        * m_p
}

#[cfg_attr(target_arch = "arm", inline(never))]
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
    let setpoint_brake_free =
        Angle::from_degrees(load_plus_stock_deg + state.trail_turn.current_theta_turn_deg());
    let kp_eff_a_per_deg = compute_brake_kp_eff(state, observer.held_dir);

    let brake_out = state.trail_brake.step(
        &state.trail_config,
        crate::trail::BrakeInput {
            dt: elapsed,
            mode_enabled: phase2_active,
            protection_active: gates.protection_active,
            s_v: observer.s_v,
            held_dir: observer.held_dir,
            confidence: observer.confidence,
            r_slow: observer.r_slow,
            balance_pitch: phase.balance_pitch,
            setpoint_brake_free,
            i_fb_filtered: state.trail_i_fb_filtered,
            kp_eff_a_per_deg,
        },
    );
    state.trail_brake_output = brake_out;

    let quat = state.balance_filter.orientation().quaternion();
    let gyro = crate::trail::BodyGyroRadS::from_imu(imu.angular_rate);
    let turn_out = state.trail_turn.step(
        &state.trail_config,
        crate::trail::TurnInput {
            dt: elapsed,
            mode_enabled: phase2_active,
            protection_active: gates.protection_active,
            quat,
            gyro,
            roll: phase.imu_roll,
            wheelslip,
            v_board: observer.v_board,
            held_dir: observer.held_dir,
            r_slow: observer.r_slow,
            r_transient: observer.r_transient,
        },
    );
    state.trail_turn_output = turn_out;

    let gains_out = state.trail_gains.step(
        &state.trail_config,
        crate::trail::GainScheduleInput {
            dt: elapsed,
            active: phase2_active,
            v_board: observer.v_board,
            held_dir: observer.held_dir,
            r_slow: observer.r_slow,
            confidence: observer.confidence,
        },
    );
    let gains_out = step_trail_landing_guard_and_bounds(
        state, imu, phase, gates, elapsed, wheelslip, gains_out,
    );

    (brake_out, turn_out, gains_out)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn step_trail_landing_guard_and_bounds(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    gates: TrailPhase2Gates,
    elapsed: VescSeconds,
    wheelslip: bool,
    mut gains_out: crate::trail::GainScheduleOutput,
) -> crate::trail::GainScheduleOutput {
    let phase2_active =
        gates.trail_feel_permitted && phase.ride_state.mode() == FloatOutBoyMode::Normal;
    let centering =
        phase.ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::Centering;
    let landing_boost_allowed = !gates.landing_protection_active;
    let landing_active = phase2_active
        && !centering
        && ((state.trail_config.gains_enable && landing_boost_allowed)
            || state.trail_config.airborne_iq_cap_enable
            || state.trail_config.early_hv_pushback_enable
            || state.trail_config.slip_tc_enable);
    let landing_out = step_trail_landing(state, imu, elapsed, landing_active);
    if state.trail_config.gains_enable && landing_boost_allowed {
        gains_out.m_r = crate::trail::compose_rate_multiplier(gains_out.m_r, landing_out.m_land_r);
    }
    state.trail_gains_output = gains_out;
    let motor_current_max = state
        .motor_config
        .motor_current_limits
        .positive()
        .current()
        .abs();
    let latched_imu = state.trail_imu_fast_latch.peek();
    let accel_norm_min = latched_imu.map(|(min_g, _)| min_g).or_else(|| {
        state
            .trail_imu_exp_output
            .valid
            .then_some(state.trail_imu_exp_output.accel_norm)
    });
    let f_z_world_max =
        latched_imu.map_or(state.trail_imu_exp_output.f_z_world, |(_, f_z_max)| f_z_max);
    state.trail_unloaded_guard_output = state.trail_unloaded_guard.step(
        &state.trail_config,
        crate::trail::SpinupGuardInput {
            dt: elapsed,
            active: phase2_active,
            wheelslip,
            motor_accel: phase.motor_acceleration,
            landing_phase: landing_out.phase,
            motor_current_max,
            observer_valid: state.trail_observer_output.valid,
            slip_imu: state.trail_imu_exp_output.slip_imu,
            accel_norm_min,
            f_z_world_max,
            v_board: state.trail_observer_output.v_board,
            held_dir: state.trail_observer_output.held_dir,
            i_q_meas: state.all_data_payloads.directional_motor_current(),
        },
    );
    let hw = state.trail_hardware_headroom_input();
    state.trail_bounds = crate::trail::precompute_motor_bounds(
        &state.trail_config,
        &hw,
        state.trail_observer_output.v_board,
        phase.ride_state.mode(),
    );
    gains_out
}

fn step_trail_landing(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    elapsed: VescSeconds,
    active: bool,
) -> crate::trail::LandingOutput {
    let imu_accel = crate::trail::BodyAccelG::from_imu(imu.acceleration);
    let interval = state.trail_imu_fast_latch.peek_landing_interval();
    let sample = interval
        .and_then(|latched| {
            crate::trail::LandingSample::try_new(latched.accel_norm_min, latched.f_z_world_max)
        })
        .or_else(|| {
            crate::trail::accel_norm_and_fz_world(imu_accel, state.balance_filter.orientation())
                .and_then(|(norm_g, f_z_w)| crate::trail::LandingSample::try_new(norm_g, f_z_w))
        });
    let landing_out = state.trail_landing.step_with_interval(
        crate::trail::LandingInput {
            dt: elapsed,
            active,
            sample,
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
    state.trail_active_ahrs_orientation = None;
    state.trail_online_id.reset_ride_filters();
    state.trail_online_id_output = state.trail_online_id.persisted_output(&state.trail_config);
}

const ZERO_MAG: vescpkg_rs::prelude::ImuMagneticField =
    vescpkg_rs::prelude::ImuMagneticField::from_axes(
        vescpkg_rs::prelude::ImuMagneticFieldX::new(vescpkg_rs::prelude::MagneticFluxDensity::ZERO),
        vescpkg_rs::prelude::ImuMagneticFieldY::new(vescpkg_rs::prelude::MagneticFluxDensity::ZERO),
        vescpkg_rs::prelude::ImuMagneticFieldZ::new(vescpkg_rs::prelude::MagneticFluxDensity::ZERO),
    );

#[cfg_attr(target_arch = "arm", inline(never))]
fn update_trail_ahrs_and_imu_experiments(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    wheelslip: bool,
    observer: crate::trail::ObserverOutput,
) {
    let mode_enabled = match state.trail_config.mode {
        crate::trail::TrailMode::Disabled => false,
        crate::trail::TrailMode::ObserverOnly | crate::trail::TrailMode::TrailFeel => true,
    };
    let trail_feel_mode = match state.trail_config.mode {
        crate::trail::TrailMode::TrailFeel => true,
        crate::trail::TrailMode::Disabled | crate::trail::TrailMode::ObserverOnly => false,
    };
    let ride_eligible =
        mode_enabled && crate::trail::trail_control_eligibility(phase.ride_state).is_eligible();
    let active_experiments = state.trail_config.shadow_eval && ride_eligible;
    let active_aided = trail_feel_mode
        && state.trail_config.aided_ahrs_enable
        && state.trail_config.aided_ahrs_strength > 0.0;
    let slip_consumers_active =
        state.trail_config.slip_tc_enable || state.trail_config.auto_calibrate_ka_enable;
    let imu_exp_active = active_experiments || (slip_consumers_active && ride_eligible);
    // Keep shadow AHRS primed whenever Slip TC is enabled even if active aiding is on, so
    // Slip TC engagement can hold attitude via bounded gyro propagation while active AHRS falls back.
    let shadow_ahrs_active = active_experiments
        || (imu_exp_active && (!active_aided || state.trail_config.slip_tc_enable));
    let shadow_ahrs_strength =
        if slip_consumers_active && state.trail_config.aided_ahrs_strength <= 0.0 {
            1.0
        } else if active_experiments {
            state.trail_config.aided_ahrs_strength
        } else {
            1.0
        };

    let accel = imu.acceleration;
    let accel_body = crate::trail::BodyAccelG::from_imu(accel);
    let gyro_body = crate::trail::BodyGyroRadS::from_imu(imu.angular_rate);
    let balance_orientation = state.balance_filter.orientation();

    let ahrs_sample =
        vescpkg_rs::prelude::ImuReadSample::from_parts(accel, imu.angular_rate, ZERO_MAG, elapsed);
    state.trail_shadow_ahrs_output = state.trail_shadow_ahrs.step(crate::trail::ShadowAhrsInput {
        eligible: shadow_ahrs_active,
        active_orientation: balance_orientation,
        gains: state.balance_filter.configured_gains(),
        accel_smoothing: state.balance_filter_accel_smoothing,
        sample: ahrs_sample,
        observer_valid: observer.valid,
        wheelslip: wheelslip || state.trail_unloaded_guard_output.slip_tc_active,
        v_board: observer.v_board,
        a_meas_board: observer.a_meas_board,
        strength: shadow_ahrs_strength,
    });

    let imu_orientation = if let Some(active_aided_ori) = active_aided
        .then_some(state.trail_active_ahrs_orientation)
        .flatten()
    {
        crate::trail::ImuOrientationSource::Aided(active_aided_ori)
    } else if let Some(aided_orientation) = state
        .trail_shadow_ahrs_output
        .valid
        .then(|| state.trail_shadow_ahrs.aided_orientation())
        .flatten()
    {
        crate::trail::ImuOrientationSource::Aided(aided_orientation)
    } else {
        crate::trail::ImuOrientationSource::Unaided(balance_orientation)
    };

    state.trail_imu_exp_output = state.trail_imu_exp.step(crate::trail::ImuExperimentsInput {
        dt: elapsed,
        eligible: imu_exp_active,
        orientation: imu_orientation,
        accel: accel_body,
        gyro: gyro_body,
        v_board: observer.v_board,
        a_meas_board: observer.a_meas_board,
        observer_valid: observer.valid,
        wheelslip,
        observer_tau_s: state.trail_config.observer_tau_s,
        min_speed_m_s: state.trail_config.min_speed_m_s,
        rho_body: crate::trail::BodyLeverArmM::ZERO,
    });
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn update_trail_online_id_experiment(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    wheelslip: bool,
    observer: crate::trail::ObserverOutput,
    plant: super::TrailPlantParams,
) {
    let ride_eligible = match state.trail_config.mode {
        crate::trail::TrailMode::Disabled => false,
        crate::trail::TrailMode::ObserverOnly | crate::trail::TrailMode::TrailFeel => true,
    } && crate::trail::trail_control_eligibility(phase.ride_state)
        .is_eligible();
    let online_id_active = (state.trail_config.shadow_eval
        || state.trail_config.auto_calibrate_ka_enable)
        && ride_eligible;

    if !online_id_active {
        state.trail_online_id.reset_ride_filters();
        state.trail_online_id_output = state.trail_online_id.persisted_output(&state.trail_config);
        return;
    }

    let motor = state.trail_motor_id_sample;
    let (roll, yaw_rate) = online_id_roll_and_world_yaw_rate(state, imu, phase.imu_roll);
    let f_z_world_max = state
        .trail_imu_fast_latch
        .peek()
        .map_or(state.trail_imu_exp_output.f_z_world, |(_, f_z_max)| f_z_max);
    state.trail_online_id_output = state.trail_online_id.step(
        &state.trail_config,
        crate::trail::OnlineIdInput {
            dt: elapsed,
            eligible: online_id_active,
            observer_valid: observer.valid,
            wheelslip,
            v_board: observer.v_board,
            a_meas_board: observer.a_meas_board,
            held_dir: observer.held_dir,
            i_q_meas: state.all_data_payloads.directional_motor_current(),
            torque_constant: plant.torque_constant,
            wheel_radius: plant.wheel_radius,
            yaw_rate,
            roll,
            v_bus: motor.v_bus,
            i_batt_unfiltered: motor.i_batt_unfiltered,
            foc_i_d: motor.foc_i_d,
            foc_i_q: motor.foc_i_q,
            foc_v_d: motor.foc_v_d,
            foc_v_q: motor.foc_v_q,
            electrical_speed: vescpkg_rs::prelude::ElectricalSpeed::new(phase.motor_erpm),
            foc_motor_l: vescpkg_rs::prelude::Inductance::from_henries(
                state.motor_config.foc_motor_l_h,
            ),
            foc_motor_flux_linkage: vescpkg_rs::prelude::FluxLinkage::from_webers(
                state.motor_config.foc_motor_flux_linkage_wb,
            ),
            foc_motor_r: vescpkg_rs::prelude::Resistance::from_ohms(
                state.motor_config.foc_motor_r_ohm,
            ),
            f_z_world_max: Some(f_z_world_max),
            slip_imu: state.trail_imu_exp_output.slip_imu,
        },
    );
}

fn online_id_aided_orientation(
    state: &FloatOutBoyPackageState,
) -> Option<crate::trail::KinematicsAidedOrientation> {
    state.trail_active_ahrs_orientation.or_else(|| {
        state
            .trail_shadow_ahrs_output
            .valid
            .then(|| state.trail_shadow_ahrs.aided_orientation())
            .flatten()
    })
}

fn online_id_roll_and_world_yaw_rate(
    state: &FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    unaided_roll: Angle,
) -> (Angle, crate::trail::WorldYawRate) {
    let aided = online_id_aided_orientation(state);
    let orientation = aided.map_or_else(
        || state.balance_filter.orientation(),
        crate::trail::KinematicsAidedOrientation::as_imu_orientation,
    );
    let roll = aided.map_or(unaided_roll, |ori| ori.as_imu_orientation().roll());
    let yaw_rate = orientation.world_yaw_rate(imu.angular_rate).unwrap_or(
        crate::trail::WorldYawRate::from_radians_per_second(f32::NAN),
    );
    (roll, yaw_rate)
}

#[cfg(test)]
mod tests {
    use super::{
        FloatOutBoyPackageState, ImuRuntimeSnapshot, exceeds_low_voltage_sag_ratio,
        online_id_roll_and_world_yaw_rate,
    };
    use vescpkg_rs::prelude::{
        AccelerationG, Angle, AngularVelocity, Current, ImuAcceleration, ImuAccelerationX,
        ImuAccelerationY, ImuAccelerationZ, ImuAngularRate, ImuAngularRatePitch,
        ImuAngularRateRoll, ImuAngularRateYaw, ImuOrientation, ImuQuaternion, ImuQuaternionW,
        ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ, Voltage,
    };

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

    #[test]
    fn online_id_yaw_rate_uses_world_frame_not_body_z_when_pitched() {
        let mut state =
            FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
        let half = 0.5 * 30.0_f32.to_radians();
        let pitched = ImuOrientation::from_quaternion(ImuQuaternion::from_components(
            ImuQuaternionW::new(half.cos()),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(half.sin()),
            ImuQuaternionZ::new(0.0),
        ));
        state.balance_filter = vescpkg_rs::AxisMahony::from_orientation(pitched);
        let imu = ImuRuntimeSnapshot {
            is_ready: true,
            pitch: Angle::from_degrees(30.0),
            roll: Angle::ZERO,
            yaw: Angle::ZERO,
            acceleration: ImuAcceleration::from_axes(
                ImuAccelerationX::new(AccelerationG::ZERO),
                ImuAccelerationY::new(AccelerationG::ZERO),
                ImuAccelerationZ::new(AccelerationG::ONE),
            ),
            angular_rate: ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(1.0)),
                ImuAngularRatePitch::new(AngularVelocity::ZERO),
                ImuAngularRateYaw::new(AngularVelocity::ZERO),
            ),
        };
        let yaw = online_id_roll_and_world_yaw_rate(&state, &imu, Angle::ZERO).1;
        assert!(
            (yaw.as_radians_per_second() + 0.5).abs() < 1.0e-5,
            "expected world yaw -0.5 rad/s from pitched roll rate, got {yaw:?}"
        );
    }

    #[test]
    fn online_id_uses_active_aided_roll_when_shadow_ahrs_is_inactive() {
        let mut state =
            FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
        let bank_deg = 22.5_f32;
        let half = 0.5 * bank_deg.to_radians();
        let rolled = ImuOrientation::from_quaternion(ImuQuaternion::from_components(
            ImuQuaternionW::new(half.cos()),
            ImuQuaternionX::new(half.sin()),
            ImuQuaternionY::new(0.0),
            ImuQuaternionZ::new(0.0),
        ));
        state.trail_active_ahrs_orientation = Some(
            crate::trail::KinematicsAidedOrientation::from_active_aided(rolled),
        );
        state.trail_shadow_ahrs_output.valid = false;
        let imu = ImuRuntimeSnapshot {
            is_ready: true,
            pitch: Angle::ZERO,
            roll: Angle::from_degrees(2.0),
            yaw: Angle::ZERO,
            acceleration: ImuAcceleration::from_axes(
                ImuAccelerationX::new(AccelerationG::ZERO),
                ImuAccelerationY::new(AccelerationG::ZERO),
                ImuAccelerationZ::new(AccelerationG::ONE),
            ),
            angular_rate: ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::ZERO),
                ImuAngularRatePitch::new(AngularVelocity::ZERO),
                ImuAngularRateYaw::new(AngularVelocity::ZERO),
            ),
        };
        let washed_out_phase_roll = Angle::from_degrees(2.0);
        let (roll, _) = online_id_roll_and_world_yaw_rate(&state, &imu, washed_out_phase_roll);
        assert!(
            (roll.as_degrees() - bank_deg).abs() < 1.0e-4,
            "expected active aided roll {bank_deg} deg, got {}",
            roll.as_degrees()
        );

        state.trail_active_ahrs_orientation = None;
        let (fallback_roll, _) =
            online_id_roll_and_world_yaw_rate(&state, &imu, washed_out_phase_roll);
        assert_eq!(fallback_roll, washed_out_phase_roll);
    }
}
