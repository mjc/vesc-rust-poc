use super::super::limits::traction_loss;
use super::super::{
    Angle, Current, FloatOutBoyBeeperAlert, FloatOutBoyMode, FloatOutBoyPackageState,
    FloatOutBoySetpointAdjustment, FloatOutBoyWheelSlipState, Rpm, TimestampTicks,
};
use super::{ImuRuntimeSnapshot, TransitionPhase, pack_voltage_threshold};
use crate::protocol::{FloatOutBoyBeepReason, FloatOutBoyRideState};
use vescpkg_rs::prelude::{Resistance, SignedRatio, VescSeconds, Voltage};
use vescpkg_rs::{BmsFaults, Temperature};

pub(super) struct ProtectionSignals {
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
    let v_bus = signals.battery_voltage;
    let v_bus_v = v_bus.as_volts();
    let v_oc = state
        .trail_voc_est
        .filter(|v| v.is_finite() && v.as_volts() > 1.0)
        .unwrap_or(v_bus);
    let v_eff_v = v_bus.max(v_oc).as_volts();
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
            let cut_start_v = cut.start().as_volts();
            let cut_end_v = cut.end().as_volts();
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

pub(super) fn exceeds_low_voltage_sag_ratio(
    voltage_delta: Voltage,
    motor_current: Current,
) -> bool {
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

pub(super) fn update_duty_warning(
    state: &mut FloatOutBoyPackageState,
    phase: &mut TransitionPhase,
) {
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

pub(super) fn advance_traction_or_protective(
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
        state.trail_early_hv_status = super::super::EarlyHvPushbackStatus::Inactive;
        state.trail_early_hv_ticks.disarm();
        *board_setpoint = state.reverse_stop.setpoint();
        phase.set_adjustment(FloatOutBoySetpointAdjustment::ReverseStop);
    } else if phase.ride_state.mode() != FloatOutBoyMode::Flywheel
        && phase.motor_acceleration.abs() > traction_loss::ACCELERATION_DETECT
        && phase.motor_acceleration.is_negative() == phase.motor_erpm.is_negative()
        && state.all_data_payloads.duty_cycle().ratio() > traction_loss::DUTY
        && phase.motor_erpm.abs() > traction_loss::ERPM
    {
        state.trail_early_hv_status = super::super::EarlyHvPushbackStatus::Inactive;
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
        state.trail_early_hv_status = super::super::EarlyHvPushbackStatus::Inactive;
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
                state.trail_early_hv_status = super::super::EarlyHvPushbackStatus::Inactive;
                state.trail_early_hv_ticks.disarm();
            }
            EarlyHvOutcome::Debouncing | EarlyHvOutcome::HardHvDebouncing => {
                state.trail_early_hv_status = super::super::EarlyHvPushbackStatus::Inactive;
                state.trail_early_hv_ticks.arm_if_unarmed(system_time_ticks);
            }
            EarlyHvOutcome::HardHvActive { target_angle } => {
                state.trail_early_hv_status = super::super::EarlyHvPushbackStatus::PostHardHvHold {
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
pub(super) fn refresh_voc_and_hv_hysteresis(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    system_time_ticks: TimestampTicks,
    elapsed: VescSeconds,
) -> ProtectionSignals {
    let v_bus = state.all_data_payloads.motor_battery_voltage().voltage();
    state.trail_voc_est = state
        .trail_voc_estimator
        .update(
            elapsed,
            vescpkg_rs::InputVoltage::new(v_bus),
            state.trail_motor_id_sample.i_batt_unfiltered,
            vescpkg_rs::prelude::Resistance::from_ohms(state.trail_config.r_pack_default_ohm),
        )
        .filter(|v| v.is_finite() && v.as_volts() > 1.0);
    let signals = protection_signals(state);
    let high_v = signals.high_voltage_threshold.as_volts();
    let v_eff_v = v_bus.max(state.trail_voc_est.unwrap_or(v_bus)).as_volts();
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
