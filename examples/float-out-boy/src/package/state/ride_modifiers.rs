use crate::balance::REFLOAT_COMPAT_LOOP_RATE;
use crate::config::FloatOutBoyConfigImage;
use crate::motor_torque::{MotorTorque, REFLOAT_COMPAT_TORQUE_CONSTANT};
use crate::protocol::{FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyWheelSlipState};
use vescpkg_rs::WrappedAngleMotion;
use vescpkg_rs::prelude::{
    AngleDegrees, AngularVelocity, Current, Frequency, MotorCurrent, PidScale, Rpm, RpmPerSecond,
    SampleRate, VescSeconds,
};
use vescpkg_rs::{
    SmoothSetpoint, SmoothSetpointConfig, SmoothSetpointDirection, SmoothSetpointMultiplier,
};

const TURN_TILT_YAW_CUTOFF: Frequency = Frequency::from_hertz(25.0);
const TURN_TILT_YAW_RATE_LIMIT: AngularVelocity = AngularVelocity::from_degrees_per_second(72.0);
const TURN_TILT_YAW_RATE_THRESHOLD: AngularVelocity =
    AngularVelocity::from_degrees_per_second(30.0);

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct AtrState {
    angle: SmoothSetpoint,
    accel_diff: Rpm,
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
    let opposite_signs = (setpoint.is_positive() && transition_target.is_negative())
        || (setpoint.is_negative() && transition_target.is_positive());
    let excess = (setpoint - transition_target).abs() - AngleDegrees::from_degrees(1.0);
    let factor = if opposite_signs && excess.is_positive() {
        1.0 + excess.min(AngleDegrees::from_degrees(1.0)).as_degrees() * (configured.value() - 1.0)
    } else {
        1.0
    };
    SmoothSetpointMultiplier::from_factor(factor).unwrap_or(SmoothSetpointMultiplier::ONE)
}

fn motor_direction(erpm: Rpm, torque: MotorTorque) -> SmoothSetpointDirection {
    if erpm.abs() > Rpm::from_revolutions_per_minute(250.0)
        || torque < MotorTorque::from_newton_meters(18.0)
    {
        SmoothSetpointDirection::from_erpm(erpm)
    } else {
        SmoothSetpointDirection::from_forward(!torque.is_negative())
    }
}

fn clamp<T: PartialOrd>(value: T, min: T, max: T) -> T {
    if value < min {
        min
    } else if value > max {
        max
    } else {
        value
    }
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
    let variable_erpm = clamp(
        abs_erpm - config.tiltback_variable_erpm().rpm(),
        Rpm::ZERO,
        variable_max_erpm,
    );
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
        config.torque_tilt_regen_strength()
    } else {
        config.torque_tilt_strength()
    };
    let strength =
        configured_strength.value() / REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp();
    let start_torque = REFLOAT_COMPAT_TORQUE_CONSTANT
        .torque_from_motor_current(config.torque_tilt_start_current());
    let excess_torque_nm = torque.abs().minus(start_torque).as_newton_meters().max(0.0);
    AngleDegrees::from_degrees(excess_torque_nm * strength).min(config.torque_tilt_angle_limit())
        * torque.signum()
}

fn atr_expected_acceleration(torque: MotorTorque, erpm: Rpm, configured_ratio: PidScale) -> Rpm {
    let torque_knee = MotorTorque::from_newton_meters(15.0);
    let abs_torque = torque.abs();
    let compatibility_constant = REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp();
    let torque_offset = REFLOAT_COMPAT_TORQUE_CONSTANT.torque_from_current(Current::from_amps(8.0));
    let factor = configured_ratio.value() * compatibility_constant;
    let delta = if abs_torque < torque_knee {
        torque
            .minus(torque_offset.scaled_by(erpm.signum()))
            .as_newton_meters()
            / factor
    } else {
        let sign = torque.signum();
        torque_knee
            .scaled_by(sign)
            .minus(torque_offset.scaled_by(erpm.signum()))
            .as_newton_meters()
            / factor
            + sign * abs_torque.minus(torque_knee).as_newton_meters() / (factor * 1.3)
    };
    Rpm::from_revolutions_per_minute(delta)
}

fn turn_target(
    state: &TurnTiltState,
    config: crate::config::FloatOutBoyBalanceConfig<'_>,
    strength: PidScale,
    erpm: Rpm,
) -> AngleDegrees {
    let abs_erpm = erpm.abs();
    if abs_erpm < config.turn_tilt_start_erpm().rpm()
        || state.yaw.aggregate().abs() < config.turn_tilt_start_angle()
        || state.yaw.rate().abs() < TURN_TILT_YAW_RATE_THRESHOLD
    {
        return AngleDegrees::ZERO;
    }
    let mut target = AngleDegrees::from_degrees(
        state.yaw.rate().abs().as_degrees_per_second() / REFLOAT_COMPAT_LOOP_RATE.as_hertz()
            * strength.value(),
    );
    let boost_pct = f32::from(config.turn_tilt_erpm_boost()) / 100.0;
    let boost_end = config.turn_tilt_erpm_boost_end();
    let boost = if abs_erpm < boost_end {
        1.0 + (abs_erpm * boost_pct / boost_end)
    } else {
        1.0 + boost_pct
    };
    target = target * boost;
    let damper = if abs_erpm < Rpm::from_revolutions_per_minute(2_000.0) {
        0.5
    } else {
        1.0
    };
    target = target
        * (1.0 + state.yaw.aggregate().abs() * damper / config.turn_tilt_yaw_aggregate()).min(2.0);
    let limit = config.turn_tilt_angle_limit().abs();
    clamp(target, -limit, limit) * erpm.signum()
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
    pub(super) acceleration: RpmPerSecond,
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

    fn abs_erpm(self) -> Rpm {
        self.erpm.abs()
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
        suppress_legacy_modifiers: bool,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        self.advance_modifiers(config, input, elapsed, suppress_legacy_modifiers);
        self.applied_setpoints(input.base_setpoint, input.remote_setpoint)
    }

    fn advance_modifiers(
        &mut self,
        config: &FloatOutBoyConfigImage,
        input: RideModifierInput,
        elapsed: VescSeconds,
        suppress_legacy_modifiers: bool,
    ) {
        let Some(frequency) = elapsed.as_sample_rate() else {
            if input.wheelslip == FloatOutBoyWheelSlipState::Detected || suppress_legacy_modifiers {
                self.wind_down_modifiers();
            }
            return;
        };
        let balance = config.balance();
        if input.wheelslip == FloatOutBoyWheelSlipState::Detected {
            self.wind_down_modifiers();
            return;
        }

        let motor = ModifierMotorState::from_input(input);
        self.update_nose(config, input.motor_erpm, elapsed);
        if suppress_legacy_modifiers {
            self.wind_down_modifiers();
        } else {
            self.update_turn(balance, motor, elapsed);
            self.update_torque(balance, input.filtered_torque, motor, elapsed);
            self.update_atr(balance, input, motor, elapsed, frequency);
            self.update_brake(balance, input, motor, elapsed);
        }
    }

    fn wind_down_modifiers(&mut self) {
        // C map: each cutoff modifier delegates decay to SmoothSetpoint.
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
        let measured = clamp(
            input.acceleration / REFLOAT_COMPAT_LOOP_RATE,
            Rpm::from_revolutions_per_minute(-5.0),
            Rpm::from_revolutions_per_minute(5.0),
        );
        let new_diff = expected - measured;
        let abs_erpm = motor.abs_erpm();
        let cutoff = if abs_erpm > Rpm::from_revolutions_per_minute(2_000.0) {
            Frequency::from_hertz(1.0)
        } else if abs_erpm > Rpm::from_revolutions_per_minute(1_000.0) {
            Frequency::from_hertz(6.0)
        } else if abs_erpm > Rpm::from_revolutions_per_minute(250.0) {
            Frequency::from_hertz(10.0)
        } else {
            Frequency::ZERO
        };
        let accept = vescpkg_rs::ema_alpha(cutoff, update_rate);
        self.atr.accel_diff = if accept == 0.0 {
            Rpm::ZERO
        } else {
            self.atr.accel_diff * (1.0 - accept) + new_diff * accept
        };
        let mut strength = if forward == self.atr.accel_diff.is_positive() {
            config.atr_strength_up().value()
        } else {
            config.atr_strength_down().value()
        };
        let boost_start_erpm = Rpm::from_revolutions_per_minute(3_000.0);
        if abs_erpm > boost_start_erpm && !motor.braking {
            let configured = config.atr_speed_boost().value();
            let divisor = if configured.abs() > 0.4 {
                Rpm::from_revolutions_per_minute((configured.abs() - 0.4) * 5_000.0 + 3_000.0)
            } else {
                boost_start_erpm
            };
            self.atr.speed_boost = ((abs_erpm - boost_start_erpm) / divisor).min(1.0) * configured;
            strength += strength * self.atr.speed_boost;
        } else {
            self.atr.speed_boost = 0.0;
        }
        let threshold = if motor.braking {
            config.atr_threshold_down()
        } else {
            config.atr_threshold_up()
        };
        let target =
            AngleDegrees::from_degrees(strength * self.atr.accel_diff.as_revolutions_per_minute());
        let target = if target.abs() < threshold {
            AngleDegrees::ZERO
        } else {
            target - threshold * target.signum()
        };
        let limit = config.atr_angle_limit().abs();
        let target = clamp(target, -limit, limit);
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
            && motor.abs_erpm() > Rpm::from_revolutions_per_minute(2_000.0)
            && balance_offset.as_degrees().is_sign_negative() != motor.erpm.is_negative()
        {
            let mut downhill = 1.0;
            let min_downhill_accel_diff = Rpm::from_revolutions_per_minute(1.0);
            if (input.motor_erpm > Rpm::from_revolutions_per_minute(1_000.0)
                && self.atr.accel_diff < -min_downhill_accel_diff)
                || (input.motor_erpm < Rpm::from_revolutions_per_minute(-1_000.0)
                    && self.atr.accel_diff > min_downhill_accel_diff)
            {
                downhill += self.atr.accel_diff.abs().as_revolutions_per_minute() / 2.0;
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
        let strength = config.turn_tilt_strength();
        if strength.value() == 0.0 {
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
        let speed_time_constant = time_constant * 0.5;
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
        let off_speed = filter.off_speed_up / config.brake_tilt_lingering().value().max(1.0);
        self.brake
            .configure(filter.with_off_speed(off_speed), frequency);
    }

    pub(super) const fn atr_accel_diff(self) -> f32 {
        self.atr.accel_diff.as_revolutions_per_minute()
    }

    pub(super) const fn atr_speed_boost(self) -> f32 {
        self.atr.speed_boost
    }
}

#[cfg(test)]
mod tests;
