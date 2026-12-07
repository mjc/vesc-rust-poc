//! Isolated shadow evaluation branch comparing active vs shadow `theta_load` & PID current (`Trail Feel` Wave 3).

use crate::balance::{LoopConfig, LoopInput, LoopState};
use crate::protocol::{FloatOutBoyDarkRideState, FloatOutBoyMode};
use crate::trail::setpoint::SetpointInput;
use crate::trail::{ObserverOutput, TrailConfigV1, TrailLoadSetpointState, TrailMode};
use vescpkg_rs::DirectionalCurrentLimits;
use vescpkg_rs::prelude::{
    Angle, AngularVelocity, Current, ElectricalSpeed, MotorCurrent, MotorCurrentLimit,
    MotorTorqueConstant, VescSeconds,
};

/// Active + shadow telemetry quantities emitted into CSV side-by-side columns.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ShadowEvalOutput {
    /// True when the latest tick evaluated the isolated shadow branch instead of mirroring active.
    pub shadow_active: bool,
    /// Shadow `theta_load` offset (`Angle::ZERO` or mirrors active when shadow is disabled).
    pub theta_load_shadow: Angle,
    /// Shadow total board setpoint.
    pub setpoint_shadow: Angle,
    /// Shadow commanded motor current.
    pub i_cmd_shadow: MotorCurrent,
}

/// All inputs required to evaluate the isolated shadow control branch without touching active PID state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct ShadowEvalInput<'a> {
    /// Active Trail Feel config.
    pub(crate) config: &'a TrailConfigV1,
    /// True when board eligibility gate permits Trail Feel operation (`Normal | HandTest`, `Upright`, `!ReverseStop`).
    pub(crate) eligible: bool,
    /// True when protective adjustments or wheelslip are active.
    pub(crate) protection_active: bool,
    /// Control step interval.
    pub(crate) elapsed: VescSeconds,
    /// Latest observer output.
    pub(crate) observer: &'a ObserverOutput,
    /// Unmodified stock board setpoint (`deg`) before Trail Feel offset.
    pub(crate) stock_setpoint: Angle,
    /// Brake-tilt setpoint component (`deg`).
    pub(crate) brake_tilt_setpoint: Angle,
    /// Active `theta_load` actually applied to the real controller.
    pub(crate) active_theta_load: Angle,
    /// Active `theta_brake` applied by Trail Feel (zero when stock owns braking).
    pub(crate) active_theta_brake: Angle,
    /// Active `theta_turn` applied by Trail Feel (zero when stock owns turning).
    pub(crate) active_theta_turn: Angle,
    /// Snapshot of the active controller's balance-loop state before the shadow step.
    pub(crate) active_loop_state: &'a LoopState,
    /// Active darkride-neutral balance pitch (`deg`).
    pub(crate) balance_pitch: Angle,
    /// Raw IMU pitch (`deg`).
    pub(crate) raw_pitch: Angle,
    /// Projected axle pitch rate (`deg/s`).
    pub(crate) pitch_rate: AngularVelocity,
    /// Electrical wheel speed.
    pub(crate) motor_erpm: ElectricalSpeed,
    /// Measured motor current.
    pub(crate) motor_current: MotorCurrent,
    /// Active current limits.
    pub(crate) motor_current_limits: &'a DirectionalCurrentLimits<MotorCurrentLimit>,
    /// Active package ride mode.
    pub(crate) ride_mode: FloatOutBoyMode,
    /// Active torque constant.
    pub(crate) motor_torque_constant: MotorTorqueConstant,
    /// Balance loop configuration snapshot.
    pub(crate) loop_config: &'a LoopConfig,
}

/// Strictly isolated shadow-evaluation state (`ShadowEval` Wave 3).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShadowEvalState {
    setpoint: TrailLoadSetpointState,
    loop_state: LoopState,
    anchored: bool,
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
            anchored: false,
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
        self.anchored = false;
    }

    fn anchor_from_active(&mut self, active: &LoopState, mode: TrailMode) {
        if !self.anchored {
            self.loop_state = *active;
            self.anchored = true;
            return;
        }
        // Anchor open-loop Ki integral (and legacy gain scales in ObserverOnly) plus softstart
        // from the active controller on each tick so open-loop setpoint offsets cannot wind up
        // `Ki`, while preserving shadow's 1 Hz booster and 25 Hz EMA dynamics.
        match mode {
            TrailMode::ObserverOnly => {
                self.loop_state.pid = active.pid;
            }
            TrailMode::TrailFeel | TrailMode::Disabled => {
                self.loop_state.pid.integral_torque = active.pid.integral_torque;
            }
        }
        self.loop_state.softstart_pid_limit = active.softstart_pid_limit;
    }

    /// Advance the isolated shadow branch and emit shadow telemetry.
    ///
    /// - When `!config.shadow_eval` or `Disabled` or `!eligible`: resets shadow state and mirrors active values.
    /// - When `ObserverOnly && shadow_eval`: computes shadow `TrailFeel` setpoint + current while active stays stock.
    /// - When `TrailFeel && shadow_eval`: computes baseline (`0.0` offset) setpoint + current so active-vs-baseline delta stays visible.
    #[must_use]
    pub(crate) fn step(&mut self, input: &ShadowEvalInput<'_>) -> ShadowEvalOutput {
        let active_total = input.stock_setpoint
            + input.active_theta_load
            + input.active_theta_brake
            + input.active_theta_turn;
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
                theta_load_shadow: input.active_theta_load,
                setpoint_shadow: active_total,
                i_cmd_shadow: input.active_loop_state.balance_current,
            };
        }

        self.anchor_from_active(input.active_loop_state, input.config.mode);

        let theta_load_shadow = match input.config.mode {
            TrailMode::ObserverOnly => {
                self.setpoint
                    .step(
                        input.config,
                        SetpointInput {
                            dt: input.elapsed,
                            active_permitted: true,
                            protection_active: input.protection_active,
                            observer: *input.observer,
                        },
                    )
                    .theta_load
            }
            TrailMode::TrailFeel | TrailMode::Disabled => {
                self.setpoint.reset();
                Angle::ZERO
            }
        };

        let setpoint_shadow = input.stock_setpoint + theta_load_shadow;
        let output = self.loop_state.advance_balance_loop_elapsed(
            *input.loop_config,
            LoopInput {
                setpoint: setpoint_shadow,
                brake_tilt_setpoint: input.brake_tilt_setpoint,
                balance_pitch: input.balance_pitch,
                raw_pitch: input.raw_pitch,
                pitch_rate: input.pitch_rate,
                motor_erpm: input.motor_erpm,
                motor_current: input.motor_current,
                motor_current_limits: *input.motor_current_limits,
                mode: input.ride_mode,
                motor_torque_constant: input.motor_torque_constant,
            },
            input.elapsed,
        );
        self.loop_state = output.state;
        // Shadow evaluation only runs when `input.eligible` is true, which requires `Upright`.
        let i_cmd_shadow = self.loop_state.smooth_current(
            output
                .target_current
                .into_motor_current(FloatOutBoyDarkRideState::Upright),
            input.elapsed,
        );

        ShadowEvalOutput {
            shadow_active: true,
            theta_load_shadow,
            setpoint_shadow,
            i_cmd_shadow,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motor_torque::{MotorTorque, REFLOAT_COMPAT_TORQUE_CONSTANT};
    use crate::trail::Acceleration;
    use crate::trail::physics::BoardSpeed;
    use vescpkg_rs::DirectionalCurrentLimits;
    use vescpkg_rs::prelude::{
        AngleCurrentGain, IntegralCurrentGain, MotorCurrentLimit, PidScale, RateCurrentGain,
    };

    fn test_loop_config(ki: f32, ki_limit_a: f32) -> LoopConfig {
        LoopConfig {
            kp: AngleCurrentGain::new(10.0),
            kp2: RateCurrentGain::new(0.5),
            ki: IntegralCurrentGain::new(ki),
            kp_brake: PidScale::new(1.0),
            kp2_brake: PidScale::new(1.0),
            ki_limit: MotorCurrentLimit::new(Current::from_amps(ki_limit_a)),
            booster_angle: Angle::ZERO,
            booster_ramp: Angle::ZERO,
            booster_current: MotorCurrent::ZERO,
            brkbooster_angle: Angle::ZERO,
            brkbooster_ramp: Angle::ZERO,
            brkbooster_current: MotorCurrent::ZERO,
        }
    }

    fn test_limits(limit_a: f32) -> DirectionalCurrentLimits<MotorCurrentLimit> {
        DirectionalCurrentLimits::new(
            MotorCurrentLimit::new(Current::from_amps(limit_a)),
            MotorCurrentLimit::new(Current::from_amps(limit_a)),
        )
    }

    fn test_torque_constant(nm_per_a: f32) -> MotorTorqueConstant {
        MotorTorqueConstant::try_from_newton_meters_per_amp(nm_per_a)
            .expect("positive torque constant")
    }

    fn step_active_legacy(
        active_loop: &mut LoopState,
        loop_config: LoopConfig,
        stock_setpoint: Angle,
        balance_pitch: Angle,
        raw_pitch: Angle,
        pitch_rate: AngularVelocity,
        elapsed: VescSeconds,
    ) -> MotorCurrent {
        let output = active_loop.advance_balance_loop_elapsed(
            loop_config,
            LoopInput {
                setpoint: stock_setpoint,
                brake_tilt_setpoint: Angle::ZERO,
                balance_pitch,
                raw_pitch,
                pitch_rate,
                motor_erpm: ElectricalSpeed::default(),
                motor_current: MotorCurrent::ZERO,
                motor_current_limits: test_limits(60.0),
                mode: FloatOutBoyMode::Normal,
                motor_torque_constant: test_torque_constant(0.4),
            },
            elapsed,
        );
        *active_loop = output.state;
        active_loop.smooth_current(
            output
                .target_current
                .into_motor_current(FloatOutBoyDarkRideState::Upright),
            elapsed,
        )
    }

    fn make_shadow_input<'a>(
        config: &'a TrailConfigV1,
        observer: &'a ObserverOutput,
        stock_setpoint: Angle,
        pitch_rate: AngularVelocity,
        active_loop_state: &'a LoopState,
        limits: &'a DirectionalCurrentLimits<MotorCurrentLimit>,
        loop_config: &'a LoopConfig,
    ) -> ShadowEvalInput<'a> {
        ShadowEvalInput {
            config,
            eligible: true,
            protection_active: false,
            elapsed: VescSeconds::from_seconds(0.002),
            observer,
            stock_setpoint,
            brake_tilt_setpoint: Angle::ZERO,
            active_theta_load: Angle::ZERO,
            active_theta_brake: Angle::ZERO,
            active_theta_turn: Angle::ZERO,
            active_loop_state,
            balance_pitch: Angle::ZERO,
            raw_pitch: Angle::ZERO,
            pitch_rate,
            motor_erpm: ElectricalSpeed::default(),
            motor_current: MotorCurrent::ZERO,
            motor_current_limits: limits,
            ride_mode: FloatOutBoyMode::Normal,
            motor_torque_constant: test_torque_constant(0.4),
            loop_config,
        }
    }

    fn run_active_and_shadow_steps(
        shadow: &mut ShadowEvalState,
        active_loop: &mut LoopState,
        cfg: TrailConfigV1,
        loop_config: LoopConfig,
        observer: ObserverOutput,
        steps: usize,
    ) -> (ShadowEvalOutput, f32, f32, f32) {
        let dt = VescSeconds::from_seconds(0.002);
        let limits = test_limits(60.0);
        let mut last_out = ShadowEvalOutput::default();
        let mut last_active_a = 0.0_f32;
        let mut peak_theta = 0.0_f32;
        let mut peak_delta_a = 0.0_f32;
        for _ in 0..steps {
            last_active_a = step_active_legacy(
                active_loop,
                loop_config,
                Angle::ZERO,
                Angle::ZERO,
                Angle::ZERO,
                AngularVelocity::ZERO,
                dt,
            )
            .current()
            .as_amps();
            let snapshot = *active_loop;
            last_out = shadow.step(&make_shadow_input(
                &cfg,
                &observer,
                Angle::ZERO,
                AngularVelocity::ZERO,
                &snapshot,
                &limits,
                &loop_config,
            ));
            assert_eq!(*active_loop, snapshot);
            peak_theta = peak_theta.max(last_out.theta_load_shadow.as_degrees());
            peak_delta_a = peak_delta_a.max(last_out.i_cmd_shadow.as_amps() - last_active_a);
        }
        (last_out, last_active_a, peak_theta, peak_delta_a)
    }

    #[test]
    fn idle_shadow_includes_active_brake_and_turn_tilt_and_marks_shadow_inactive() {
        let mut shadow = ShadowEvalState::new();
        let cfg = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            shadow_eval: false,
            ..TrailConfigV1::DEFAULT
        };
        let active_loop_state = LoopState {
            balance_current: MotorCurrent::new(Current::from_amps(14.0)),
            ..LoopState::default()
        };
        let observer = ObserverOutput::default();
        let limits = test_limits(60.0);
        let loop_config = test_loop_config(0.0, 0.0);
        let out = shadow.step(&ShadowEvalInput {
            active_theta_load: Angle::from_degrees(-1.2),
            active_theta_brake: Angle::from_degrees(2.0),
            active_theta_turn: Angle::from_degrees(0.75),
            ..make_shadow_input(
                &cfg,
                &observer,
                Angle::from_degrees(0.5),
                AngularVelocity::ZERO,
                &active_loop_state,
                &limits,
                &loop_config,
            )
        });
        assert!(!out.shadow_active);
        assert!((out.setpoint_shadow.as_degrees() - 2.05).abs() < 1.0e-5);
        assert!((out.i_cmd_shadow.as_amps() - 14.0).abs() < 1.0e-5);
    }

    #[test]
    fn observer_only_ki_does_not_wind_up_across_sustained_load_pulses() {
        let mut shadow = ShadowEvalState::new();
        let mut active_loop = LoopState {
            softstart_pid_limit: MotorCurrent::new(Current::from_amps(60.0)),
            ..LoopState::default()
        };
        let cfg = TrailConfigV1 {
            mode: TrailMode::ObserverOnly,
            shadow_eval: true,
            load_gain_up_deg_per_m_s2: 1.5,
            load_velocity_damping_deg_per_m_s: 0.0,
            theta_load_max_up_deg: 4.0,
            load_deadband_m_s2: 0.05,
            theta_load_rate_deg_per_s: 20.0,
            theta_load_release_rate_deg_per_s: 20.0,
            ..TrailConfigV1::DEFAULT
        };
        let loop_config = test_loop_config(0.05, 10.0);
        let flat_obs = ObserverOutput {
            valid: true,
            v_board: BoardSpeed::from_meters_per_second(4.0),
            s_v: 1.0,
            confidence: 1.0,
            held_dir: 1.0,
            a_load: Acceleration::ZERO,
            ..ObserverOutput::default()
        };
        let loaded_obs = ObserverOutput {
            a_load: Acceleration::from_meters_per_second_squared(0.45), // (0.45 - 0.05) * 1.5 = +0.60 deg
            ..flat_obs
        };

        // 1) Initial flat rolling: shadow matches active.
        let (init_out, init_active_a, _, _) = run_active_and_shadow_steps(
            &mut shadow,
            &mut active_loop,
            cfg,
            loop_config,
            flat_obs,
            100,
        );
        assert!(init_out.theta_load_shadow.as_degrees().abs() < 1.0e-6);
        assert!((init_out.i_cmd_shadow.as_amps() - init_active_a).abs() < 1.0e-4);

        // 2) Multiple sustained load pulses (mat passes) with nonzero Ki.
        let mut peak_theta_load = 0.0_f32;
        let mut peak_delta_a = 0.0_f32;
        for _pulse in 0..4 {
            let (_, _, pulse_theta, pulse_delta) = run_active_and_shadow_steps(
                &mut shadow,
                &mut active_loop,
                cfg,
                loop_config,
                loaded_obs,
                150,
            );
            peak_theta_load = peak_theta_load.max(pulse_theta);
            peak_delta_a = peak_delta_a.max(pulse_delta);
            let _ = run_active_and_shadow_steps(
                &mut shadow,
                &mut active_loop,
                cfg,
                loop_config,
                flat_obs,
                50,
            );
        }
        assert!(peak_theta_load > 0.5, "peak_theta_load={peak_theta_load}");
        // Counterfactual P delta must reflect the full ~0.6 deg * 10 A/deg * (0.1/0.4) = ~1.5 A, not attenuated.
        assert!(peak_delta_a > 1.2, "peak_delta_a={peak_delta_a}");

        // 3) Return to flat rolling: theta_load_shadow_deg settles to 0 and residual drift vanishes.
        let (last_out, last_active_a, _, _) = run_active_and_shadow_steps(
            &mut shadow,
            &mut active_loop,
            cfg,
            loop_config,
            flat_obs,
            100,
        );
        assert!(last_out.shadow_active);
        assert!(last_out.theta_load_shadow.as_degrees().abs() < 1.0e-6);
        assert!(
            (last_out.i_cmd_shadow.as_amps() - last_active_a).abs() < 1.0e-3,
            "residual drift: shadow={} active={}",
            last_out.i_cmd_shadow.as_amps(),
            last_active_a
        );
    }

    #[test]
    fn observer_only_reflects_p_d_booster_and_current_limit_while_loaded() {
        let mut shadow = ShadowEvalState::new();
        let cfg = TrailConfigV1 {
            mode: TrailMode::ObserverOnly,
            shadow_eval: true,
            load_gain_up_deg_per_m_s2: 2.0,
            load_velocity_damping_deg_per_m_s: 0.0,
            theta_load_max_up_deg: 3.0,
            load_deadband_m_s2: 0.0,
            theta_load_rate_deg_per_s: 60.0,
            theta_load_release_rate_deg_per_s: 60.0,
            ..TrailConfigV1::DEFAULT
        };
        let loop_config = LoopConfig {
            booster_angle: Angle::from_degrees(0.5),
            booster_ramp: Angle::from_degrees(1.0),
            booster_current: MotorCurrent::new(Current::from_amps(12.0)),
            ..test_loop_config(0.05, 0.0)
        };
        let active_loop = LoopState {
            softstart_pid_limit: MotorCurrent::new(Current::from_amps(60.0)),
            ..LoopState::default()
        };
        let loaded_obs = ObserverOutput {
            valid: true,
            v_board: BoardSpeed::from_meters_per_second(5.0),
            s_v: 1.0,
            confidence: 1.0,
            held_dir: 1.0,
            a_load: Acceleration::from_meters_per_second_squared(1.25), // 1.25 * 2.0 = 2.5 deg -> saturates booster_angle+ramp (1.5 deg)
            ..ObserverOutput::default()
        };
        let limits_60 = test_limits(60.0);
        let limits_20 = test_limits(20.0);
        let mut unclamped_out = ShadowEvalOutput::default();
        // Run ~1.5 s unclamped so 1 Hz booster and 25 Hz EMA settle, while Ki stays anchored.
        for _ in 0..750 {
            unclamped_out = shadow.step(&ShadowEvalInput {
                motor_torque_constant: REFLOAT_COMPAT_TORQUE_CONSTANT,
                ..make_shadow_input(
                    &cfg,
                    &loaded_obs,
                    Angle::ZERO,
                    AngularVelocity::from_degrees_per_second(-4.0),
                    &active_loop,
                    &limits_60,
                    &loop_config,
                )
            });
        }
        // Unclamped P (2.5*10=25A) + D (4*0.5=2A) + booster (12A) = 39.0 A (in compat torque domain).
        assert!((unclamped_out.theta_load_shadow.as_degrees() - 2.5).abs() < 1.0e-4);
        assert!(
            (unclamped_out.i_cmd_shadow.as_amps() - 39.0).abs() < 0.5,
            "expected unclamped counterfactual ~39.0 A, got {}",
            unclamped_out.i_cmd_shadow.as_amps()
        );

        let mut clamped_out = ShadowEvalOutput::default();
        for _ in 0..100 {
            clamped_out = shadow.step(&ShadowEvalInput {
                motor_torque_constant: REFLOAT_COMPAT_TORQUE_CONSTANT,
                ..make_shadow_input(
                    &cfg,
                    &loaded_obs,
                    Angle::ZERO,
                    AngularVelocity::from_degrees_per_second(-4.0),
                    &active_loop,
                    &limits_20,
                    &loop_config,
                )
            });
        }
        assert!(
            (clamped_out.i_cmd_shadow.as_amps() - 20.0).abs() < 0.1,
            "expected clamped counterfactual 20.0 A, got {}",
            clamped_out.i_cmd_shadow.as_amps()
        );
    }

    #[test]
    fn trail_feel_shadow_baseline_stays_isolated_from_active_ff_and_ki_windup() {
        let mut shadow = ShadowEvalState::new();
        let cfg = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            shadow_eval: true,
            gains_enable: true,
            ..TrailConfigV1::DEFAULT
        };
        let loop_config = test_loop_config(0.05, 10.0);
        // Active TrailFeel holds 2.0 A in integral_torque, plus 20 A total balance_current (e.g. FF).
        let active_integral = REFLOAT_COMPAT_TORQUE_CONSTANT
            .torque_from_motor_current(MotorCurrent::new(Current::from_amps(2.0)));
        let mut active_loop = LoopState {
            balance_current: MotorCurrent::new(Current::from_amps(22.0)),
            booster_torque: MotorTorque::ZERO,
            softstart_pid_limit: MotorCurrent::new(Current::from_amps(60.0)),
            ..LoopState::default()
        };
        active_loop.pid.integral_torque = active_integral;
        let observer = ObserverOutput::default();
        let limits = test_limits(60.0);
        let mut out = ShadowEvalOutput::default();
        for _ in 0..80 {
            out = shadow.step(&ShadowEvalInput {
                active_theta_load: Angle::from_degrees(2.0),
                active_theta_brake: Angle::ZERO,
                active_theta_turn: Angle::ZERO,
                ..make_shadow_input(
                    &cfg,
                    &observer,
                    Angle::ZERO,
                    AngularVelocity::ZERO,
                    &active_loop,
                    &limits,
                    &loop_config,
                )
            });
        }
        // Stock baseline integral torque (compat 0.1 Nm/A -> 0.4 Nm/A motor_torque_constant => 0.5 A)
        // must not be dragged up toward active's 22.0 A FF-augmented current.
        let expected_baseline_a = test_torque_constant(0.4)
            .motor_current_from_torque(active_integral)
            .current()
            .as_amps();
        assert!(out.shadow_active);
        assert!((out.theta_load_shadow.as_degrees()).abs() < 1.0e-6);
        assert!((out.setpoint_shadow.as_degrees()).abs() < 1.0e-6);
        assert!(
            (out.i_cmd_shadow.as_amps() - expected_baseline_a).abs() < 1.0e-3,
            "shadow baseline={} expected={expected_baseline_a}",
            out.i_cmd_shadow.as_amps()
        );
    }
}
