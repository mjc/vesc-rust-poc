use super::loop_io::{LoopConfig, LoopInput, LoopOutput, LoopState};
use crate::motor_torque::MotorTorque;
use crate::protocol::{FloatOutBoyDarkRideState, FloatOutBoyMode};
use crate::trail::{
    Acceleration, AllocatorOutput, BoardSpeed, BoundedAllocatorInput, FeedforwardPermission,
    GainScheduleOutput, PrecomputedMotorBounds, PropulsionGain, RideCurrent, TrailConfigV1,
    TrailCurrentAllocator, clamp_post_ema_motor_current,
};
use vescpkg_rs::prelude::{Current, MotorCurrent, VescSeconds};

impl LoopState {
    #[inline]
    pub(crate) fn advance_balance_loop_elapsed(
        self,
        config: LoopConfig,
        input: LoopInput,
        elapsed: VescSeconds,
    ) -> LoopOutput {
        let alpha_1hz = super::ema_alpha(1.0, elapsed);
        let (pid_torques, state) = self.update_pid(&config, &input, elapsed, alpha_1hz);
        let booster_torque =
            input.filtered_booster_torque(&config, state.booster_torque, alpha_1hz);
        let pitch_based = super::current::PitchBasedCurrent::from_rate_and_booster(
            pid_torques.rate_damping,
            booster_torque,
            input.motor_torque_constant,
            state.softstart_pid_limit,
            input.motor_current_limits.positive(),
            elapsed,
        );

        // C map: `third_party/float-out-boy/src/main.c:941-942` clamps the requested
        // balance current to the selected magnitude while preserving sign and NaN.
        let target_current = input.current_limit().clamp(
            input.motor_torque_constant.motor_current_from_torque(
                pid_torques.angle_proportional.plus(pid_torques.integral),
            ) + pitch_based.current,
        );
        let state = LoopState {
            booster_torque,
            softstart_pid_limit: pitch_based.softstart_pid_limit,
            ..state
        };

        LoopOutput {
            state,
            target_current,
        }
    }

    /// Filter a motor-coordinate target current into `balance_current` with a 25 Hz EMA.
    #[inline]
    pub(crate) fn smooth_current(
        &mut self,
        target: MotorCurrent,
        elapsed: VescSeconds,
    ) -> MotorCurrent {
        self.balance_current = self
            .balance_current
            .lerp(target, super::ema_alpha(25.0, elapsed));
        self.balance_current
    }

    /// Evaluate tentative PID, run feedback-first allocation, commit anti-windup, and clamp post-EMA current.
    #[inline]
    pub(crate) fn advance_balance_loop_in_place_with_trail(
        &mut self,
        config: &LoopConfig,
        input: &LoopInput,
        step_input: &TrailBalanceStepInput<'_>,
        allocator: &mut TrailCurrentAllocator,
        out_alloc: &mut AllocatorOutput,
    ) -> (MotorCurrent, f32) {
        let elapsed = step_input.elapsed;
        let eval = self.evaluate_pid_trail(
            config,
            input,
            elapsed,
            trail_scale_alpha(step_input.trail_config, elapsed),
            step_input.gains,
            step_input.trail_config.gains_enable,
        );
        let (fb_req_ride, softstart_pid_limit, softstart_ramping) =
            compute_trail_fb_request(input, eval, elapsed);
        let ff_permitted = match step_input.ff_permitted_gate {
            FeedforwardPermission::Allowed
                if !softstart_ramping && !step_input.traction_control =>
            {
                FeedforwardPermission::Allowed
            }
            FeedforwardPermission::Allowed | FeedforwardPermission::Suppressed => {
                FeedforwardPermission::Suppressed
            }
        };
        *out_alloc = allocator.step_with_bounds(
            step_input.trail_config,
            &BoundedAllocatorInput {
                dt: elapsed,
                mode: input.mode,
                darkride: step_input.darkride,
                ff_permitted,
                i_fb_req: RideCurrent::new(fb_req_ride.current()),
                observer_valid: step_input.observer_valid,
                v_board: step_input.v_board,
                r_slow: step_input.r_slow,
                r_transient: step_input.r_transient,
                s_v: step_input.s_v,
                confidence: step_input.confidence,
                propulsion_gain: step_input.propulsion_gain,
                ff_derate: step_input.ff_derate,
                bounds: step_input.bounds,
            },
        );
        let i_fb_clip_pid = step_input
            .darkride
            .apply_sign(MotorCurrent::new(Current::from_amps(
                out_alloc.i_fb_clip_motor_a,
            )));
        *self = Self {
            booster_torque: MotorTorque::ZERO,
            softstart_pid_limit,
            ..eval.next_state
        }
        .commit_trail_anti_windup(
            config,
            input.motor_torque_constant,
            eval,
            i_fb_clip_pid,
            (
                step_input.trail_config.anti_windup_gain,
                step_input.traction_control,
            ),
            elapsed,
        );
        let commanded_current = if step_input.traction_control {
            self.balance_current = MotorCurrent::ZERO;
            allocator.reset();
            MotorCurrent::ZERO
        } else {
            let clamped = MotorCurrent::new(Current::from_amps(clamp_post_ema_motor_current(
                out_alloc.emitted_motor_a,
                out_alloc,
            )));
            self.balance_current = clamped;
            clamped
        };
        let i_fb_granted_ride_a = RideCurrent::from_motor_current(
            step_input.darkride,
            MotorCurrent::new(Current::from_amps(out_alloc.i_fb_granted_motor_a)),
        )
        .as_amps();
        (commanded_current, i_fb_granted_ride_a)
    }
}

fn trail_scale_alpha(trail_config: &TrailConfigV1, elapsed: VescSeconds) -> f32 {
    if trail_config.gains_enable {
        let tau = trail_config.gain_sched_tau_s.max(0.02);
        crate::trail::lpf_alpha(elapsed.as_seconds(), tau)
    } else {
        super::ema_alpha(1.0, elapsed)
    }
}

fn compute_trail_fb_request(
    input: &LoopInput,
    eval: super::pid::TrailPidEval,
    elapsed: VescSeconds,
) -> (MotorCurrent, MotorCurrent, bool) {
    // Suppress legacy booster in `TrailFeel` so `theta_brake` / feedforward never double-actuate.
    let pitch_based = super::current::PitchBasedCurrent::from_rate_and_booster(
        eval.torques.rate_damping,
        MotorTorque::ZERO,
        input.motor_torque_constant,
        eval.next_state.softstart_pid_limit,
        input.motor_current_limits.positive(),
        elapsed,
    );
    let fb_req_ride = input
        .motor_torque_constant
        .motor_current_from_torque(eval.torques.angle_proportional.plus(eval.torques.integral))
        + pitch_based.current;
    let softstart_ramping = input.mode == FloatOutBoyMode::Normal
        && eval.next_state.softstart_pid_limit.current()
            < input.motor_current_limits.positive().current();
    (
        fb_req_ride,
        pitch_based.softstart_pid_limit,
        softstart_ramping,
    )
}

/// Compact parameter block for [`LoopState::advance_balance_loop_in_place_with_trail`].
#[derive(Debug, Clone, Copy)]
pub(crate) struct TrailBalanceStepInput<'a> {
    pub(crate) elapsed: VescSeconds,
    pub(crate) darkride: FloatOutBoyDarkRideState,
    pub(crate) traction_control: bool,
    pub(crate) ff_permitted_gate: FeedforwardPermission,
    pub(crate) trail_config: &'a TrailConfigV1,
    pub(crate) gains: GainScheduleOutput,
    pub(crate) observer_valid: bool,
    pub(crate) v_board: BoardSpeed,
    pub(crate) r_slow: Acceleration,
    pub(crate) r_transient: Acceleration,
    pub(crate) s_v: f32,
    pub(crate) confidence: f32,
    pub(crate) propulsion_gain: Option<PropulsionGain>,
    pub(crate) ff_derate: f32,
    pub(crate) bounds: &'a PrecomputedMotorBounds,
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod trail_anti_windup_tests {
    use super::*;
    use crate::motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT;
    use crate::trail::{HardwareHeadroomInput, TrailMode, precompute_motor_bounds};
    use vescpkg_rs::DirectionalCurrentLimits;
    use vescpkg_rs::prelude::{
        Angle, AngleCurrentGain, AngularVelocity, ElectricalSpeed, IntegralCurrentGain,
        MotorCurrentLimit, PidScale, RateCurrentGain, Rpm,
    };

    fn test_loop_config(ki_val: f32) -> LoopConfig {
        LoopConfig {
            kp: AngleCurrentGain::new(4.0),
            kp2: RateCurrentGain::new(0.5),
            ki: IntegralCurrentGain::new(ki_val),
            kp_brake: PidScale::new(1.0),
            kp2_brake: PidScale::new(1.0),
            ki_limit: MotorCurrentLimit::new(Current::from_amps(30.0)),
            booster_angle: Angle::from_degrees(0.0),
            booster_ramp: Angle::from_degrees(0.0),
            booster_current: MotorCurrent::ZERO,
            brkbooster_angle: Angle::from_degrees(0.0),
            brkbooster_ramp: Angle::from_degrees(0.0),
            brkbooster_current: MotorCurrent::ZERO,
        }
    }

    fn test_loop_input(error_deg: f32, limit_a: f32) -> LoopInput {
        LoopInput {
            setpoint: Angle::from_degrees(error_deg),
            brake_tilt_setpoint: Angle::from_degrees(0.0),
            balance_pitch: Angle::from_degrees(0.0),
            raw_pitch: Angle::from_degrees(0.0),
            pitch_rate: AngularVelocity::from_degrees_per_second(0.0),
            motor_erpm: ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_500.0)),
            motor_current: MotorCurrent::ZERO,
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::new(Current::from_amps(limit_a)),
                MotorCurrentLimit::new(Current::from_amps(limit_a)),
            ),
            mode: FloatOutBoyMode::Normal,
            motor_torque_constant: REFLOAT_COMPAT_TORQUE_CONSTANT,
        }
    }

    fn seeded_state(limit_a: f32, integral_a: f32) -> LoopState {
        let mut st = LoopState {
            softstart_pid_limit: MotorCurrent::new(Current::from_amps(limit_a)),
            ..LoopState::default()
        };
        st.pid.integral_torque = REFLOAT_COMPAT_TORQUE_CONSTANT
            .torque_from_motor_current(MotorCurrent::new(Current::from_amps(integral_a)));
        st
    }

    #[test]
    fn optional_ff_clip_never_unwinds_integral_and_ki_zero_clears_stale_integral() {
        let cfg = test_loop_config(0.05);
        let input = test_loop_input(2.0, 10.0);
        let trail_cfg = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            ff_load_gain: 0.5,
            ff_slew_a_per_s: 2_000.0,
            ..TrailConfigV1::DEFAULT
        };
        let hw = HardwareHeadroomInput {
            motor_current_max_a: 10.0,
            motor_current_min_a: 10.0,
            ..HardwareHeadroomInput::default()
        };
        let bounds = precompute_motor_bounds(
            &trail_cfg,
            &hw,
            BoardSpeed::from_meters_per_second(4.0),
            FloatOutBoyMode::Normal,
        );
        let mut alloc = TrailCurrentAllocator::new();
        let mut out_alloc = AllocatorOutput::default();
        let mut st = seeded_state(10.0, 0.0);
        st.advance_balance_loop_in_place_with_trail(
            &cfg,
            &input,
            &TrailBalanceStepInput {
                elapsed: VescSeconds::from_seconds(0.01),
                darkride: FloatOutBoyDarkRideState::Upright,
                traction_control: false,
                ff_permitted_gate: FeedforwardPermission::Allowed,
                trail_config: &trail_cfg,
                gains: GainScheduleOutput::default(),
                observer_valid: true,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                r_slow: Acceleration::from_meters_per_second_squared(1.0),
                r_transient: Acceleration::ZERO,
                s_v: 1.0,
                confidence: 1.0,
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                bounds: &bounds,
            },
            &mut alloc,
            &mut out_alloc,
        );
        assert_f32_eq!(out_alloc.i_fb_clip_motor_a, 0.0);
        assert!(st.pid.integral_torque.as_newton_meters() > 0.0);

        let mut stale = seeded_state(20.0, 3.0);
        let hw20 = HardwareHeadroomInput {
            motor_current_max_a: 20.0,
            motor_current_min_a: 20.0,
            ..HardwareHeadroomInput::default()
        };
        stale.advance_balance_loop_in_place_with_trail(
            &test_loop_config(0.0),
            &test_loop_input(10.0, 20.0),
            &TrailBalanceStepInput {
                elapsed: VescSeconds::from_seconds(0.01),
                darkride: FloatOutBoyDarkRideState::Upright,
                traction_control: false,
                ff_permitted_gate: FeedforwardPermission::Allowed,
                trail_config: &trail_cfg,
                gains: GainScheduleOutput::default(),
                observer_valid: false,
                v_board: BoardSpeed::ZERO,
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::ZERO,
                s_v: 0.0,
                confidence: 0.0,
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                bounds: &precompute_motor_bounds(
                    &trail_cfg,
                    &hw20,
                    BoardSpeed::ZERO,
                    FloatOutBoyMode::Normal,
                ),
            },
            &mut TrailCurrentAllocator::new(),
            &mut AllocatorOutput::default(),
        );
        assert_f32_eq!(stale.pid.integral_torque.as_newton_meters(), 0.0);
    }

    #[test]
    fn fb_saturation_anti_windup_freezes_and_unwinds_cleanly_in_upright_and_darkride() {
        let cfg = test_loop_config(0.10);
        let trail_cfg = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            anti_windup_gain: 5.0,
            ..TrailConfigV1::DEFAULT
        };
        let hw = HardwareHeadroomInput {
            motor_current_max_a: 20.0,
            motor_current_min_a: 20.0,
            ..HardwareHeadroomInput::default()
        };
        let bounds =
            precompute_motor_bounds(&trail_cfg, &hw, BoardSpeed::ZERO, FloatOutBoyMode::Normal);

        for darkride in [
            FloatOutBoyDarkRideState::Upright,
            FloatOutBoyDarkRideState::Active,
        ] {
            let mut st = seeded_state(20.0, 5.0);
            let before_nm = st.pid.integral_torque.as_newton_meters();
            st.advance_balance_loop_in_place_with_trail(
                &cfg,
                &test_loop_input(6.25, 20.0),
                &TrailBalanceStepInput {
                    elapsed: VescSeconds::from_seconds(0.01),
                    darkride,
                    traction_control: false,
                    ff_permitted_gate: FeedforwardPermission::Suppressed,
                    trail_config: &trail_cfg,
                    gains: GainScheduleOutput::default(),
                    observer_valid: false,
                    v_board: BoardSpeed::ZERO,
                    r_slow: Acceleration::ZERO,
                    r_transient: Acceleration::ZERO,
                    s_v: 0.0,
                    confidence: 0.0,
                    propulsion_gain: PropulsionGain::try_new(0.1),
                    ff_derate: 0.0,
                    bounds: &bounds,
                },
                &mut TrailCurrentAllocator::new(),
                &mut AllocatorOutput::default(),
            );
            let after_nm = st.pid.integral_torque.as_newton_meters();
            assert!(
                after_nm > 0.0 && after_nm < before_nm,
                "darkride={darkride:?}: before={before_nm} after={after_nm}"
            );
        }
    }

    #[test]
    fn softstart_final_ramping_tick_suppresses_ff_until_next_tick_at_ceiling() {
        let cfg = test_loop_config(0.10);
        let trail_cfg = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            ff_load_gain: 0.5,
            ff_slew_a_per_s: 2_000.0,
            anti_windup_gain: 5.0,
            ..TrailConfigV1::DEFAULT
        };
        let hw = HardwareHeadroomInput {
            motor_current_max_a: 10.0,
            motor_current_min_a: 10.0,
            ..HardwareHeadroomInput::default()
        };
        let bounds = precompute_motor_bounds(
            &trail_cfg,
            &hw,
            BoardSpeed::from_meters_per_second(4.0),
            FloatOutBoyMode::Normal,
        );
        let mut alloc = TrailCurrentAllocator::new();
        let mut out_alloc = AllocatorOutput::default();

        // When soft-start enters its final ramping tick (`9.9 A < 10.0 A`), rate limiting is
        // still active for this tick even though the limit advances past `10.0 A` for the next
        // tick, so feedforward must stay suppressed until the next tick starts at ceiling.
        let mut st = LoopState {
            softstart_pid_limit: MotorCurrent::new(Current::from_amps(9.9)),
            ..LoopState::default()
        };
        let step_in = TrailBalanceStepInput {
            elapsed: VescSeconds::from_seconds(0.002),
            darkride: FloatOutBoyDarkRideState::Upright,
            traction_control: false,
            ff_permitted_gate: FeedforwardPermission::Allowed,
            trail_config: &trail_cfg,
            gains: GainScheduleOutput::default(),
            observer_valid: true,
            v_board: BoardSpeed::from_meters_per_second(4.0),
            r_slow: Acceleration::from_meters_per_second_squared(2.0),
            r_transient: Acceleration::ZERO,
            s_v: 1.0,
            confidence: 1.0,
            propulsion_gain: PropulsionGain::try_new(0.1),
            ff_derate: 0.0,
            bounds: &bounds,
        };
        let input = LoopInput {
            motor_current_limits: vescpkg_rs::DirectionalCurrentLimits::new(
                vescpkg_rs::MotorCurrentLimit::new(Current::from_amps(10.0)),
                vescpkg_rs::MotorCurrentLimit::new(Current::from_amps(10.0)),
            ),
            ..test_loop_input(0.0, 0.0)
        };
        let _ = st.advance_balance_loop_in_place_with_trail(
            &cfg,
            &input,
            &step_in,
            &mut alloc,
            &mut out_alloc,
        );
        assert_f32_eq!(out_alloc.i_ff_granted_a, 0.0);
        let _ = st.advance_balance_loop_in_place_with_trail(
            &cfg,
            &input,
            &step_in,
            &mut alloc,
            &mut out_alloc,
        );
        assert!(out_alloc.i_ff_granted_a > 0.0);
    }

    #[test]
    fn anti_windup_zero_crossing_preserves_admitted_increment() {
        let cfg = test_loop_config(0.10);
        // When anti-windup alone would cross zero and an admitted increment matches the new
        // direction (`clip * inc >= 0`), clamp only the anti-windup term to zero and keep the increment.
        let small_nm = 0.001_f32;
        let cross = LoopState {
            pid: crate::balance::loop_io::PidState {
                integral_torque: MotorTorque::from_newton_meters(small_nm),
                ..Default::default()
            },
            softstart_pid_limit: MotorCurrent::new(Current::from_amps(100.0)),
            ..LoopState::default()
        };
        let inc_eval = cross.evaluate_pid_trail(
            &cfg,
            &test_loop_input(-1.0, 20.0),
            VescSeconds::from_seconds(0.01),
            0.01,
            GainScheduleOutput::default(),
            false,
        );
        assert!(inc_eval.raw_increment.as_newton_meters() < 0.0);
        let aw_state = cross.commit_trail_anti_windup(
            &cfg,
            REFLOAT_COMPAT_TORQUE_CONSTANT,
            inc_eval,
            MotorCurrent::new(Current::from_amps(-5.0)),
            (10.0, false),
            VescSeconds::from_seconds(0.01),
        );
        assert!(
            aw_state.pid.integral_torque.as_newton_meters() < 0.0,
            "expected admitted increment to survive anti-windup zero stop: {}",
            aw_state.pid.integral_torque.as_newton_meters()
        );
    }
}
