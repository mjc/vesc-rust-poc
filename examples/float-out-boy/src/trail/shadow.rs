//! Isolated shadow evaluation branch comparing active vs shadow `theta_load` & PID current (`Trail Feel` Wave 3).

use crate::balance::{LoopConfig, LoopInput, LoopState};
use crate::protocol::FloatOutBoyMode;
use crate::trail::setpoint::SetpointInput;
use crate::trail::{ObserverOutput, TrailConfigV1, TrailLoadSetpointState, TrailMode};
use vescpkg_rs::DirectionalCurrentLimits;
use vescpkg_rs::prelude::{
    AngleDegrees, AngularVelocity, Current, ElectricalSpeed, MotorCurrent, MotorCurrentLimit,
    MotorTorqueConstant, VescSeconds,
};

/// Active + shadow telemetry quantities emitted into CSV side-by-side columns.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ShadowEvalOutput {
    /// True when the latest tick evaluated the isolated shadow branch instead of mirroring active.
    pub shadow_active: bool,
    /// Shadow `theta_load` offset in degrees (`0.0` or mirrors active when shadow is disabled).
    pub theta_load_shadow_deg: f32,
    /// Shadow total board setpoint in degrees.
    pub setpoint_shadow_deg: f32,
    /// Shadow commanded motor current in Amps.
    pub i_cmd_shadow_a: f32,
}

/// All inputs required to evaluate the isolated shadow control branch without touching active PID state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct ShadowEvalInput {
    /// Active Trail Feel config.
    pub(crate) config: TrailConfigV1,
    /// True when board eligibility gate permits Trail Feel operation (`Normal | HandTest`, `Upright`, `!ReverseStop`).
    pub(crate) eligible: bool,
    /// True when protective adjustments or wheelslip are active.
    pub(crate) protection_active: bool,
    /// Control step interval.
    pub(crate) elapsed: VescSeconds,
    /// Latest observer output.
    pub(crate) observer: ObserverOutput,
    /// Unmodified stock board setpoint (`deg`) before Trail Feel offset.
    pub(crate) stock_setpoint: AngleDegrees,
    /// Brake-tilt setpoint component (`deg`).
    pub(crate) brake_tilt_setpoint: AngleDegrees,
    /// Active `theta_load` actually applied to the real controller (`deg`).
    pub(crate) active_theta_load_deg: f32,
    /// Active `theta_brake` applied by Trail Feel (`deg`, zero when stock owns braking).
    pub(crate) active_theta_brake_deg: f32,
    /// Active `theta_turn` applied by Trail Feel (`deg`, zero when stock owns turning).
    pub(crate) active_theta_turn_deg: f32,
    /// Active PID current actually commanded by the real balance loop (`A`).
    pub(crate) active_cmd_current_a: f32,
    /// Active darkride-neutral balance pitch (`deg`).
    pub(crate) balance_pitch: AngleDegrees,
    /// Raw IMU pitch (`deg`).
    pub(crate) raw_pitch: AngleDegrees,
    /// Projected axle pitch rate (`deg/s`).
    pub(crate) pitch_rate: AngularVelocity,
    /// Electrical wheel speed.
    pub(crate) motor_erpm: ElectricalSpeed,
    /// Measured motor current.
    pub(crate) motor_current: MotorCurrent,
    /// Active current limits.
    pub(crate) motor_current_limits: DirectionalCurrentLimits<MotorCurrentLimit>,
    /// Active package ride mode.
    pub(crate) ride_mode: FloatOutBoyMode,
    /// Active torque constant.
    pub(crate) motor_torque_constant: MotorTorqueConstant,
    /// Balance loop configuration snapshot.
    pub(crate) loop_config: LoopConfig,
}

/// Strictly isolated shadow-evaluation state (`ShadowEval` Wave 3).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShadowEvalState {
    setpoint: TrailLoadSetpointState,
    loop_state: LoopState,
}

impl Default for ShadowEvalState {
    fn default() -> Self {
        Self::new()
    }
}

impl ShadowEvalState {
    /// Construct a fresh isolated shadow state.
    #[must_use]
    pub fn new() -> Self {
        Self {
            setpoint: TrailLoadSetpointState::new(),
            loop_state: Self::default_loop_state(),
        }
    }

    fn default_loop_state() -> LoopState {
        let mut state = LoopState::default();
        state.reset_pid();
        state.softstart_pid_limit = MotorCurrent::new(Current::ZERO);
        state
    }

    /// Clear isolated shadow setpoint and balance loop integrators cleanly.
    pub fn reset(&mut self) {
        self.setpoint.reset();
        self.loop_state = Self::default_loop_state();
    }

    /// Advance the isolated shadow branch and emit shadow telemetry.
    ///
    /// - When `!config.shadow_eval` or `Disabled` or `!eligible`: resets shadow state and mirrors active values.
    /// - When `ObserverOnly && shadow_eval`: computes shadow `TrailFeel` setpoint + current while active stays stock.
    /// - When `TrailFeel && shadow_eval`: computes baseline (`0.0` offset) setpoint + current so active-vs-baseline delta stays visible.
    #[must_use]
    pub(crate) fn step(&mut self, input: &ShadowEvalInput) -> ShadowEvalOutput {
        let active_total = input.stock_setpoint.as_degrees()
            + input.active_theta_load_deg
            + input.active_theta_brake_deg
            + input.active_theta_turn_deg;
        let run_shadow = input.config.shadow_eval
            && input.eligible
            && match input.config.mode {
                TrailMode::Disabled => false,
                TrailMode::ObserverOnly | TrailMode::TrailFeel => true,
            };

        if !run_shadow {
            self.reset();
            return ShadowEvalOutput {
                shadow_active: false,
                theta_load_shadow_deg: input.active_theta_load_deg,
                setpoint_shadow_deg: active_total,
                i_cmd_shadow_a: input.active_cmd_current_a,
            };
        }

        let theta_load_shadow_deg = match input.config.mode {
            TrailMode::ObserverOnly => {
                self.setpoint
                    .step(
                        &input.config,
                        SetpointInput {
                            dt_s: input.elapsed.as_seconds(),
                            active_permitted: true,
                            protection_active: input.protection_active,
                            observer: input.observer,
                        },
                    )
                    .theta_load_deg
            }
            TrailMode::TrailFeel => {
                self.setpoint.reset();
                0.0
            }
            TrailMode::Disabled => 0.0,
        };

        let setpoint_shadow =
            input.stock_setpoint + AngleDegrees::from_degrees(theta_load_shadow_deg);
        let output = self.loop_state.advance_balance_loop_elapsed(
            input.loop_config,
            LoopInput {
                setpoint: setpoint_shadow,
                brake_tilt_setpoint: input.brake_tilt_setpoint,
                balance_pitch: input.balance_pitch,
                raw_pitch: input.raw_pitch,
                pitch_rate: input.pitch_rate,
                motor_erpm: input.motor_erpm,
                motor_current: input.motor_current,
                motor_current_limits: input.motor_current_limits,
                mode: input.ride_mode,
                motor_torque_constant: input.motor_torque_constant,
            },
            input.elapsed,
        );
        self.loop_state = output.state;
        let i_cmd_shadow = self
            .loop_state
            .smooth_current(output.target_current, input.elapsed);

        ShadowEvalOutput {
            shadow_active: true,
            theta_load_shadow_deg,
            setpoint_shadow_deg: setpoint_shadow.as_degrees(),
            i_cmd_shadow_a: i_cmd_shadow.current().as_amps(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vescpkg_rs::DirectionalCurrentLimits;
    use vescpkg_rs::prelude::{
        AngleCurrentGain, IntegralCurrentGain, MotorCurrentLimit, PidScale, RateCurrentGain,
    };

    #[test]
    fn idle_shadow_includes_active_brake_and_turn_tilt_and_marks_shadow_inactive() {
        let mut shadow = ShadowEvalState::new();
        let cfg = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            shadow_eval: false,
            ..TrailConfigV1::DEFAULT
        };
        let out = shadow.step(&ShadowEvalInput {
            config: cfg,
            eligible: true,
            protection_active: false,
            elapsed: VescSeconds::from_seconds(0.002),
            observer: ObserverOutput::default(),
            stock_setpoint: AngleDegrees::from_degrees(0.5),
            brake_tilt_setpoint: AngleDegrees::ZERO,
            active_theta_load_deg: -1.2,
            active_theta_brake_deg: 2.0,
            active_theta_turn_deg: 0.75,
            active_cmd_current_a: 14.0,
            balance_pitch: AngleDegrees::ZERO,
            raw_pitch: AngleDegrees::ZERO,
            pitch_rate: AngularVelocity::ZERO,
            motor_erpm: ElectricalSpeed::default(),
            motor_current: MotorCurrent::ZERO,
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::new(Current::from_amps(60.0)),
                MotorCurrentLimit::new(Current::from_amps(60.0)),
            ),
            ride_mode: FloatOutBoyMode::Normal,
            motor_torque_constant: MotorTorqueConstant::try_from_newton_meters_per_amp(0.1)
                .expect("positive torque constant"),
            loop_config: LoopConfig {
                kp: AngleCurrentGain::new(10.0),
                kp2: RateCurrentGain::new(0.5),
                ki: IntegralCurrentGain::new(0.0),
                kp_brake: PidScale::new(1.0),
                kp2_brake: PidScale::new(1.0),
                ki_limit: MotorCurrentLimit::new(Current::ZERO),
                booster_angle: AngleDegrees::ZERO,
                booster_ramp: AngleDegrees::ZERO,
                booster_current: MotorCurrent::ZERO,
                brkbooster_angle: AngleDegrees::ZERO,
                brkbooster_ramp: AngleDegrees::ZERO,
                brkbooster_current: MotorCurrent::ZERO,
            },
        });
        assert!(!out.shadow_active);
        assert!((out.setpoint_shadow_deg - 2.05).abs() < 1.0e-5);
        assert!((out.i_cmd_shadow_a - 14.0).abs() < 1.0e-5);
    }
}
