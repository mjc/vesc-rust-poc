use crate::config::FloatOutBoyConfigImage;
use crate::motor_torque::{MotorTorque, REFLOAT_COMPAT_TORQUE_CONSTANT};
use crate::protocol::{FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyWheelSlipState};
use vescpkg_rs::WrappedAngleMotion;
use vescpkg_rs::prelude::{
    AngleDegrees, AngularVelocity, Current, Frequency, MotorCurrent, PidScale, Rpm, SampleRate,
    VescSeconds,
};
use vescpkg_rs::{
    SmoothSetpoint, SmoothSetpointConfig, SmoothSetpointDirection, SmoothSetpointMultiplier,
};

const LOOP_COMPAT_RATE: SampleRate = SampleRate::from_hertz(720.0);
const LOOP_COMPAT_PERIOD: VescSeconds = VescSeconds::from_seconds(1.0 / 720.0);
const MOTOR_DIR_ERPM_THRESHOLD: Rpm = Rpm::from_revolutions_per_minute(250.0);
const MOTOR_DIR_TORQUE_THRESHOLD: MotorTorque = MotorTorque::from_newton_meters(18.0);
const TURN_TILT_DAMPER_ERPM_THRESHOLD: Rpm = Rpm::from_revolutions_per_minute(2_000.0);
const ATR_HIGH_SPEED_ERPM_THRESHOLD: Rpm = Rpm::from_revolutions_per_minute(3_000.0);
const ATR_TORQUE_SLOPE_THRESHOLD: MotorTorque = MotorTorque::from_newton_meters(15.0);
const ATR_BASE_CURRENT: Current = Current::from_amps(8.0);
const BRAKE_MIN_ERPM: Rpm = Rpm::from_revolutions_per_minute(2_000.0);
const BRAKE_DOWNHILL_ERPM: Rpm = Rpm::from_revolutions_per_minute(1_000.0);
const TURN_TILT_YAW_CUTOFF: Frequency = Frequency::from_hertz(25.0);
const TURN_TILT_YAW_RATE_LIMIT: AngularVelocity = AngularVelocity::from_degrees_per_second(72.0);
const TURN_TILT_YAW_RATE_THRESHOLD: AngularVelocity =
    AngularVelocity::from_degrees_per_second(30.0);

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct AtrState {
    angle: SmoothSetpoint,
    accel_diff: f32,
    speed_boost: f32,
    transition_target: AngleDegrees,
    transition_boost: SmoothSetpointMultiplier,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct TurnTiltState {
    angle: SmoothSetpoint,
    yaw: WrappedAngleMotion,
}

fn combine_torque_offsets(ab: AngleDegrees, torque: AngleDegrees) -> AngleDegrees {
    if ab.has_same_sign(torque) {
        ab.abs().max(torque.abs()) * ab.signum()
    } else {
        ab + torque
    }
}

fn atr_transition_multiplier(
    setpoint: AngleDegrees,
    transition_target: AngleDegrees,
    configured: PidScale,
) -> SmoothSetpointMultiplier {
    let degrees_diff =
        ((setpoint - transition_target).abs() - AngleDegrees::from_degrees(1.0)).as_degrees();
    let opposite_sign = !setpoint.is_zero()
        && !transition_target.is_zero()
        && !setpoint.has_same_sign(transition_target);
    let factor = if opposite_sign && degrees_diff > 0.0 {
        1.0 + degrees_diff.min(1.0) * (configured.value() - 1.0)
    } else {
        1.0
    };
    SmoothSetpointMultiplier::from_factor(factor).unwrap_or(SmoothSetpointMultiplier::ONE)
}

fn motor_direction(erpm: Rpm, torque: MotorTorque) -> SmoothSetpointDirection {
    if erpm.abs() > MOTOR_DIR_ERPM_THRESHOLD || torque < MOTOR_DIR_TORQUE_THRESHOLD {
        SmoothSetpointDirection::from_erpm(erpm)
    } else {
        SmoothSetpointDirection::from_forward(!torque.is_negative())
    }
}

fn clamp_angle(value: AngleDegrees, min: AngleDegrees, max: AngleDegrees) -> AngleDegrees {
    value.max(min).min(max)
}

fn nose_target(config: &FloatOutBoyConfigImage, erpm: Rpm) -> AngleDegrees {
    let abs_erpm = erpm.abs();
    let variable_max = config.tiltback_variable_max();
    let variable_rate = config.tiltback_variable().value() / 1_000.0 * variable_max.signum();
    let variable_max_erpm = if variable_rate == 0.0 {
        Rpm::ZERO
    } else {
        Rpm::from_revolutions_per_minute((variable_max.as_degrees() / variable_rate).abs())
    };
    let variable_erpm = (abs_erpm - config.tiltback_variable_erpm().rpm())
        .max(Rpm::ZERO)
        .min(variable_max_erpm);
    let mut target =
        AngleDegrees::from_degrees(variable_rate * variable_erpm.as_revolutions_per_minute())
            * erpm.signum();
    if abs_erpm > config.tiltback_constant_erpm().rpm() {
        target = target + config.tiltback_constant() * erpm.signum();
    }
    target
}

fn torque_target(
    config: crate::config::FloatOutBoyBalanceConfig<'_>,
    torque: MotorTorque,
    braking: bool,
) -> AngleDegrees {
    let configured_strength = if braking {
        config.torque_tilt_regen_strength().value()
    } else {
        config.torque_tilt_strength().value()
    };
    let strength = configured_strength / REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp();
    let start_torque = REFLOAT_COMPAT_TORQUE_CONSTANT
        .torque_from_current(config.torque_tilt_start_current().current());
    let diff = torque.abs().minus(start_torque);
    let excess = if diff.is_positive() {
        diff
    } else {
        MotorTorque::ZERO
    };
    AngleDegrees::from_degrees(excess.as_newton_meters() * strength)
        .min(config.torque_tilt_angle_limit())
        * torque.signum()
}

fn atr_expected_acceleration(torque: MotorTorque, erpm: Rpm, configured_ratio: PidScale) -> f32 {
    let abs_torque = torque.abs();
    let compatibility_constant = REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp();
    let torque_offset = REFLOAT_COMPAT_TORQUE_CONSTANT
        .torque_from_current(ATR_BASE_CURRENT)
        .scaled_by(erpm.signum());
    let factor = configured_ratio.value() * compatibility_constant;
    if abs_torque < ATR_TORQUE_SLOPE_THRESHOLD {
        torque.minus(torque_offset).as_newton_meters() / factor
    } else {
        let sign = torque.signum();
        let knee = ATR_TORQUE_SLOPE_THRESHOLD.scaled_by(sign);
        knee.minus(torque_offset).as_newton_meters() / factor
            + sign
                * abs_torque
                    .minus(ATR_TORQUE_SLOPE_THRESHOLD)
                    .as_newton_meters()
                / (factor * 1.3)
    }
}

fn turn_target(
    state: &TurnTiltState,
    config: crate::config::FloatOutBoyBalanceConfig<'_>,
    strength: f32,
    erpm: Rpm,
) -> AngleDegrees {
    let abs_erpm = erpm.abs();
    if abs_erpm < config.turn_tilt_start_erpm().rpm()
        || state.yaw.aggregate().abs() < config.turn_tilt_start_angle()
        || state.yaw.rate().abs() < TURN_TILT_YAW_RATE_THRESHOLD
    {
        return AngleDegrees::ZERO;
    }
    let mut target = vescpkg_rs::angle_step(state.yaw.rate().abs(), LOOP_COMPAT_PERIOD) * strength;
    let boost_pct = f32::from(config.turn_tilt_erpm_boost()) / 100.0;
    let boost_end = config.turn_tilt_erpm_boost_end();
    let boost = if abs_erpm < boost_end {
        1.0 + (abs_erpm / boost_end) * boost_pct
    } else {
        1.0 + boost_pct
    };
    target = target * boost;
    let damper = if abs_erpm < TURN_TILT_DAMPER_ERPM_THRESHOLD {
        0.5
    } else {
        1.0
    };
    target = target
        * (1.0 + damper * (state.yaw.aggregate().abs() / config.turn_tilt_yaw_aggregate()))
            .min(2.0);
    let limit = config.turn_tilt_angle_limit().abs();
    clamp_angle(target, -limit, limit) * erpm.signum()
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct RideModifierState {
    nose: AngleDegrees,
    torque: SmoothSetpoint,
    atr: AtrState,
    brake: SmoothSetpoint,
    turn: TurnTiltState,
}

#[derive(Debug, Clone, Copy)]
pub(super) struct RideModifierInput {
    pub(super) base_setpoint: AngleDegrees,
    pub(super) remote_setpoint: AngleDegrees,
    pub(super) balance_pitch: AngleDegrees,
    pub(super) motor_erpm: Rpm,
    pub(super) filtered_torque: MotorTorque,
    pub(super) motor_current: MotorCurrent,
    pub(super) acceleration: Rpm,
    pub(super) wheelslip: FloatOutBoyWheelSlipState,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct ModifierMotorState {
    erpm: Rpm,
    direction: SmoothSetpointDirection,
    braking: bool,
}

impl ModifierMotorState {
    fn from_input(input: RideModifierInput) -> Self {
        Self {
            erpm: input.motor_erpm,
            direction: motor_direction(input.motor_erpm, input.filtered_torque),
            braking: input.motor_current.is_negative(),
        }
    }
}

impl RideModifierState {
    pub(super) const fn atr_transition_boost(
        &self,
    ) -> crate::protocol::FloatOutBoyRealtimeAtrTransitionBoost {
        crate::protocol::FloatOutBoyRealtimeAtrTransitionBoost::from_factor(
            self.atr.transition_boost.factor(),
        )
    }

    pub(super) fn reset(&mut self) {
        *self = Self::default();
    }

    pub(super) fn aggregate_yaw(
        &mut self,
        yaw: AngleDegrees,
        elapsed: VescSeconds,
        filter_rate: SampleRate,
    ) {
        // C map: yaw filtering and aggregation run before the state switch at
        // `third_party/float-out-boy/src/turn_tilt.c:45-72` and
        // `third_party/float-out-boy/src/main.c:800`.
        self.turn.yaw.observe(
            yaw,
            elapsed,
            TURN_TILT_YAW_RATE_LIMIT,
            vescpkg_rs::Ratio::clamped(vescpkg_rs::ema_alpha(TURN_TILT_YAW_CUTOFF, filter_rate)),
            TURN_TILT_YAW_RATE_THRESHOLD,
        );
    }

    #[cfg(test)]
    pub(super) fn advance(
        &mut self,
        config: &FloatOutBoyConfigImage,
        input: RideModifierInput,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        self.advance_elapsed(
            config,
            input,
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        )
    }

    #[cfg(test)]
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn advance_elapsed(
        &mut self,
        config: &FloatOutBoyConfigImage,
        input: RideModifierInput,
        elapsed: VescSeconds,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        self.advance_elapsed_with_trail_suppression(config, input, elapsed, false)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn advance_elapsed_with_trail_suppression(
        &mut self,
        config: &FloatOutBoyConfigImage,
        input: RideModifierInput,
        elapsed: VescSeconds,
        suppress_brake_and_turn: bool,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        self.advance_modifiers(config, input, elapsed, suppress_brake_and_turn);
        self.applied_setpoints(input.base_setpoint, input.remote_setpoint)
    }

    fn advance_modifiers(
        &mut self,
        config: &FloatOutBoyConfigImage,
        input: RideModifierInput,
        elapsed: VescSeconds,
        suppress_brake_and_turn: bool,
    ) {
        let Some(frequency) = elapsed.as_sample_rate() else {
            if input.wheelslip == FloatOutBoyWheelSlipState::Detected {
                self.wind_down_for_wheelslip();
            }
            return;
        };
        let balance = config.balance();
        if input.wheelslip == FloatOutBoyWheelSlipState::Detected {
            self.wind_down_for_wheelslip();
            return;
        }

        let motor = ModifierMotorState::from_input(input);
        self.update_nose(config, input.motor_erpm, elapsed);
        if suppress_brake_and_turn {
            self.turn.angle.wind_down();
            self.brake.wind_down();
        } else {
            self.update_turn(balance, motor, elapsed);
        }
        self.update_torque(balance, input.filtered_torque, motor, elapsed);
        self.update_atr(balance, input, motor, elapsed, frequency);
        if !suppress_brake_and_turn {
            self.update_brake(balance, input, motor, elapsed);
        }
    }

    fn wind_down_for_wheelslip(&mut self) {
        // C map: each cutoff modifier delegates wheelslip decay to SmoothSetpoint.
        self.turn.angle.wind_down();
        self.torque.wind_down();
        self.atr.angle.wind_down();
        self.atr.transition_target = self.atr.angle.value();
        self.atr.transition_boost = SmoothSetpointMultiplier::ONE;
        self.brake.wind_down();
    }

    /// Package the active modifier offsets into the board setpoint and telemetry channels.
    fn applied_setpoints(
        &self,
        base_setpoint: AngleDegrees,
        remote_setpoint: AngleDegrees,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        let ab = self.atr.angle.value() + self.brake.value();
        let combined_torque = combine_torque_offsets(ab, self.torque.value());
        let modifier = self.nose + self.turn.angle.value() + combined_torque;
        self.package_setpoints(base_setpoint + remote_setpoint + modifier, remote_setpoint)
    }

    /// Package frozen telemetry channels (including `brake_tilt`) without adding
    /// modifier offsets to `board_setpoint`.
    pub(super) fn frozen_setpoints(
        &self,
        base_setpoint: AngleDegrees,
        remote_setpoint: AngleDegrees,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        self.package_setpoints(base_setpoint + remote_setpoint, remote_setpoint)
    }

    fn package_setpoints(
        &self,
        board: AngleDegrees,
        remote_setpoint: AngleDegrees,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        FloatOutBoyRealtimeRuntimeSetpoints::new(
            board,
            self.atr.angle.value(),
            self.brake.value(),
            self.torque.value(),
            self.turn.angle.value(),
            remote_setpoint,
        )
    }

    fn update_nose(&mut self, config: &FloatOutBoyConfigImage, erpm: Rpm, elapsed: VescSeconds) {
        // C map: constant/variable nose target and rate limit mirror
        // `third_party/float-out-boy/src/main.c:746-758` and configuration at `:165-173`.
        self.nose = vescpkg_rs::slew_toward(
            self.nose,
            nose_target(config, erpm),
            vescpkg_rs::angle_step(config.nose_angling_speed(), elapsed),
        );
    }

    fn update_torque(
        &mut self,
        config: crate::config::FloatOutBoyBalanceConfig<'_>,
        torque: MotorTorque,
        motor: ModifierMotorState,
        elapsed: VescSeconds,
    ) {
        self.torque.update(
            torque_target(config, torque, motor.braking),
            motor.direction,
            SmoothSetpointMultiplier::ONE,
            elapsed,
        );
    }

    fn update_atr(
        &mut self,
        config: crate::config::FloatOutBoyBalanceConfig<'_>,
        input: RideModifierInput,
        motor: ModifierMotorState,
        elapsed: VescSeconds,
        update_rate: SampleRate,
    ) {
        let ratio = if motor.braking {
            config.atr_amps_decel_ratio()
        } else {
            config.atr_amps_accel_ratio()
        };
        let expected = atr_expected_acceleration(input.filtered_torque, motor.erpm, ratio);
        let forward = motor.direction.is_forward();
        let measured = (input.acceleration.as_revolutions_per_minute()
            / LOOP_COMPAT_RATE.as_hertz())
        .clamp(-5.0, 5.0);
        let new_diff = expected - measured;
        let abs_erpm = motor.erpm.abs();
        let cutoff_hertz = if abs_erpm > TURN_TILT_DAMPER_ERPM_THRESHOLD {
            1.0
        } else if abs_erpm > BRAKE_DOWNHILL_ERPM {
            6.0
        } else if abs_erpm > MOTOR_DIR_ERPM_THRESHOLD {
            10.0
        } else {
            0.0
        };
        let accept = vescpkg_rs::ema_alpha(Frequency::from_hertz(cutoff_hertz), update_rate);
        self.atr.accel_diff = if accept == 0.0 {
            0.0
        } else {
            self.atr.accel_diff * (1.0 - accept) + new_diff * accept
        };
        let mut strength = if forward == (self.atr.accel_diff > 0.0) {
            config.atr_strength_up().value()
        } else {
            config.atr_strength_down().value()
        };
        if abs_erpm > ATR_HIGH_SPEED_ERPM_THRESHOLD && !motor.braking {
            let configured = config.atr_speed_boost().value();
            let divisor = if configured.abs() > 0.4 {
                (configured.abs() - 0.4) * 5_000.0
                    + ATR_HIGH_SPEED_ERPM_THRESHOLD.as_revolutions_per_minute()
            } else {
                ATR_HIGH_SPEED_ERPM_THRESHOLD.as_revolutions_per_minute()
            };
            self.atr.speed_boost =
                ((abs_erpm - ATR_HIGH_SPEED_ERPM_THRESHOLD).as_revolutions_per_minute() / divisor)
                    .min(1.0)
                    * configured;
            strength += strength * self.atr.speed_boost;
        } else {
            self.atr.speed_boost = 0.0;
        }
        let threshold = if motor.braking {
            config.atr_threshold_down()
        } else {
            config.atr_threshold_up()
        };
        let raw_target = AngleDegrees::from_degrees(strength * self.atr.accel_diff);
        let target = if raw_target.abs() < threshold {
            AngleDegrees::ZERO
        } else {
            raw_target - threshold * raw_target.signum()
        };
        let limit = config.atr_angle_limit().abs();
        let target = clamp_angle(target, -limit, limit);
        let transition_alpha = vescpkg_rs::ema_alpha(Frequency::from_hertz(6.0), update_rate);
        self.atr.transition_target = self.atr.transition_target.lerp(target, transition_alpha);
        self.atr.transition_boost = atr_transition_multiplier(
            self.atr.angle.value(),
            self.atr.transition_target,
            config.atr_transition_boost(),
        );
        self.atr.angle.update(
            target,
            SmoothSetpointDirection::from_forward(forward),
            self.atr.transition_boost,
            elapsed,
        );
    }

    fn update_brake(
        &mut self,
        config: crate::config::FloatOutBoyBalanceConfig<'_>,
        input: RideModifierInput,
        motor: ModifierMotorState,
        elapsed: VescSeconds,
    ) {
        let strength = config.brake_tilt_strength().value();
        let factor = if strength == 0.0 {
            0.0
        } else {
            -(0.5 + (20.0 - strength) / 5.0)
        };
        let balance_offset = input.base_setpoint + input.remote_setpoint - input.balance_pitch;
        let mut target = AngleDegrees::ZERO;
        if factor < 0.0
            && motor.braking
            && motor.erpm.abs() > BRAKE_MIN_ERPM
            && balance_offset.is_negative() != motor.erpm.is_negative()
        {
            let mut downhill = 1.0;
            if (input.motor_erpm > BRAKE_DOWNHILL_ERPM && self.atr.accel_diff < -1.0)
                || (input.motor_erpm < -BRAKE_DOWNHILL_ERPM && self.atr.accel_diff > 1.0)
            {
                downhill += self.atr.accel_diff.abs() / 2.0;
            }
            if downhill <= 2.0 {
                target = balance_offset / (factor * downhill);
            }
        }
        self.brake.update(
            target,
            motor.direction,
            SmoothSetpointMultiplier::ONE,
            elapsed,
        );
    }

    fn update_turn(
        &mut self,
        config: crate::config::FloatOutBoyBalanceConfig<'_>,
        motor: ModifierMotorState,
        elapsed: VescSeconds,
    ) {
        let strength = config.turn_tilt_strength().value();
        if strength == 0.0 {
            return;
        }
        // C map: turn target gates, boosts, direction, and ramp mirror
        // `src/turn_tilt.c` at the pinned Refloat cutoff.
        let target = turn_target(&self.turn, config, strength, motor.erpm);
        self.turn.angle.update(
            target,
            motor.direction,
            SmoothSetpointMultiplier::ONE,
            elapsed,
        );
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn configure_smooth_setpoints(
        &mut self,
        config: crate::config::FloatOutBoyBalanceConfig<'_>,
        frequency: SampleRate,
    ) {
        let winddown_time_constant = VescSeconds::from_seconds(0.2);
        let time_constant = config.turn_tilt_filter_time_constant();
        let speed_time_constant = VescSeconds::from_seconds(time_constant.as_seconds() * 0.5);
        let turn_speed = AngularVelocity::from_degrees_per_second(20.0);
        self.turn.angle.configure(
            SmoothSetpointConfig::symmetric(
                time_constant,
                speed_time_constant,
                speed_time_constant,
                winddown_time_constant,
                turn_speed,
                turn_speed,
            ),
            frequency,
        );
        self.torque
            .configure(config.torque_tilt_filter(winddown_time_constant), frequency);
        let filter = config.atr_filter(winddown_time_constant);
        self.atr.angle.configure(filter, frequency);
        let off_speed = AngularVelocity::from_degrees_per_second(
            filter.off_speed_up.as_degrees_per_second()
                / config.brake_tilt_lingering().value().max(1.0),
        );
        self.brake
            .configure(filter.with_off_speed(off_speed), frequency);
    }

    pub(super) const fn atr_accel_diff(self) -> f32 {
        self.atr.accel_diff
    }

    pub(super) const fn atr_speed_boost(self) -> f32 {
        self.atr.speed_boost
    }
}

#[cfg(test)]
mod tests;
