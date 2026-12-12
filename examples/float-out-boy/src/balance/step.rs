use super::loop_io::{LoopConfig, LoopInput, LoopState};
use crate::protocol::{FloatOutBoyDarkRideState, FloatOutBoyMode};
use crate::trail::{
    Acceleration, AllocatorOutput, BoardSpeed, BoundedAllocatorInput, FeedforwardPermission,
    GainScheduleOutput, PrecomputedMotorBounds, PropulsionGain, RideCurrent, TrailConfigV1,
    TrailCurrentAllocator, clamp_post_ema_motor_current,
};
use vescpkg_rs::MotorCurrent;
use vescpkg_rs::prelude::VescSeconds;

impl LoopState {
    /// Evaluate tentative PID, run feedback-first allocation, commit anti-windup, and clamp post-EMA current.
    #[inline]
    pub(crate) fn advance_balance_loop_in_place_with_trail(
        &mut self,
        config: &LoopConfig,
        input: &LoopInput,
        step_input: &TrailBalanceStepInput<'_>,
        allocator: &mut TrailCurrentAllocator,
        out_alloc: &mut AllocatorOutput,
    ) -> (MotorCurrent, RideCurrent) {
        let elapsed = step_input.elapsed;
        // Stabilization owns P, rate damping, one integral, and the feedback EMA.
        // Only the angle offset is optional. It never winds up the integrator.
        let ready = step_input.stabilization_permitted
            && !step_input.traction_control
            && input.mode == FloatOutBoyMode::Normal
            && step_input.darkride == FloatOutBoyDarkRideState::Upright
            && self.softstart_pid_limit.current()
                >= input.motor_current_limits.positive().current();
        let gains = if ready && step_input.trail_config.gains_enable {
            stabilization_gains(config, input, step_input)
        } else {
            GainScheduleOutput::default()
        };
        let active =
            ready && step_input.observer_valid && step_input.ff_permitted_gate.is_allowed();
        let eval = self.evaluate_pid_trail(config, input, elapsed, gains);
        let (fb_req_ride, softstart_pid_limit) = compute_trail_fb_request(input, eval, elapsed);
        let ff_permitted = if active {
            FeedforwardPermission::Allowed
        } else {
            FeedforwardPermission::Suppressed
        };
        let shaping = if active {
            input.motor_torque_constant.motor_current_from_torque(
                crate::motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT
                    .torque_from_motor_current(step_input.optional_angle * config.kp)
                    .scaled_by(gains.m_p),
            )
        } else {
            MotorCurrent::ZERO
        };
        *out_alloc = allocator.step_with_shaping(
            step_input.trail_config,
            &BoundedAllocatorInput {
                dt: elapsed,
                mode: input.mode,
                darkride: step_input.darkride,
                ff_permitted,
                i_fb_req: fb_req_ride,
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
            shaping,
        );
        out_alloc.applied_gains = gains;
        let i_fb_clip_pid =
            RideCurrent::from_motor_current(step_input.darkride, out_alloc.i_fb_clip_motor);
        *self = Self {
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
            let clamped = clamp_post_ema_motor_current(out_alloc.emitted_motor, out_alloc);
            self.balance_current = clamped;
            clamped
        };
        let i_fb_granted_ride =
            RideCurrent::from_motor_current(step_input.darkride, out_alloc.i_fb_granted_motor);
        (commanded_current, i_fb_granted_ride)
    }
}

// At high pitch rates, waiting for the pitch error to reverse leaves too
// little current to stop the rotation. Use the gyro even when wheel data
// is unavailable. The reference is the configured motor rating, never the
// rapidly changing duty, battery or thermal headroom.
fn stabilization_gains(
    config: &LoopConfig,
    input: &LoopInput,
    step: &TrailBalanceStepInput<'_>,
) -> GainScheduleOutput {
    use crate::motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT;
    use crate::trail::landing::MAX_COMBINED_RATE_MULTIPLIER;
    let mut gains = step.gains;
    let rate = input.pitch_rate * config.kp2;
    let magnitude = rate.as_amps().abs();
    // Rate damping opposes pitch rate. A torque opposing electrical
    // rotation uses the configured braking rating in either direction.
    let braking = (rate.as_amps() > 0.0) == step.bounds.forward_electrical_polarity;
    let rating = if braking {
        input.motor_current_limits.negative()
    } else {
        input.motor_current_limits.positive()
    }
    .as_amps()
    .abs();
    if magnitude > 0.0 && rating > 0.0 {
        let demand = input
            .motor_torque_constant
            .motor_current_from_torque(
                REFLOAT_COMPAT_TORQUE_CONSTANT.torque_from_motor_current(rate),
            )
            .as_amps()
            .abs();
        // Blend over 5–20% rated demand. 50 ms is a heuristic for the
        // configured kp2 / kp ratio. Scheduled P and the combined rate cap
        // can shorten the effective ratio. Zero kp2 stays disabled.
        let lead = input.pitch_rate * VescSeconds::from_seconds(0.050);
        let target =
            ((lead * config.kp).as_amps().abs() / magnitude).min(MAX_COMBINED_RATE_MULTIPLIER);
        if target > 1.0 {
            let blend = crate::trail::smoothstep_window(demand, 0.05 * rating, 0.20 * rating);
            gains.m_r = gains.m_r.max(1.0 + blend * (target - 1.0));
            // Only fade the extra proportional gain on the return stroke,
            // where it would fight the damping. Keep full P when diverging.
            let error = input.setpoint - input.balance_pitch;
            if error.as_degrees() * rate.as_amps() > 0.0 {
                let fraction = blend * (target - 1.0) / (MAX_COMBINED_RATE_MULTIPLIER - 1.0);
                gains.m_p = 1.0 + (gains.m_p - 1.0) * (1.0 - fraction);
            }
        }
    }
    gains
}

#[cfg_attr(
    target_arch = "arm",
    expect(
        clippy::inline_always,
        reason = "Avoid spilling PID temporaries on the 640-byte IMU callback stack"
    )
)]
#[cfg_attr(target_arch = "arm", inline(always))]
fn compute_trail_fb_request(
    input: &LoopInput,
    eval: super::pid::TrailPidEval,
    elapsed: VescSeconds,
) -> (RideCurrent, MotorCurrent) {
    let pitch_based = super::current::PitchBasedCurrent::from_rate(
        eval.torques.rate_damping,
        input.motor_torque_constant,
        eval.next_state.softstart_pid_limit,
        input.motor_current_limits.positive(),
        elapsed,
    );
    let fb_req_ride = RideCurrent::new(
        (input.motor_torque_constant.motor_current_from_torque(
            eval.torques.angle_proportional.plus(eval.torques.integral),
        ) + pitch_based.current)
            .current(),
    );
    (fb_req_ride, pitch_based.softstart_pid_limit)
}

/// Compact parameter block for [`LoopState::advance_balance_loop_in_place_with_trail`].
#[derive(Debug, Clone, Copy)]
pub(crate) struct TrailBalanceStepInput<'a> {
    pub(crate) optional_angle: vescpkg_rs::prelude::Angle,
    pub(crate) elapsed: VescSeconds,
    pub(crate) darkride: FloatOutBoyDarkRideState,
    pub(crate) traction_control: bool,
    pub(crate) stabilization_permitted: bool,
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
    use crate::motor_torque::{MotorTorque, REFLOAT_COMPAT_TORQUE_CONSTANT};
    use crate::trail::{HardwareHeadroomInput, precompute_motor_bounds};
    use vescpkg_rs::DirectionalCurrentLimits;
    use vescpkg_rs::prelude::{Angle, AngularVelocity, Current};
    use vescpkg_rs::{AngleCurrentGain, IntegralCurrentGain, MotorCurrentLimit, RateCurrentGain};

    fn test_loop_config(ki_val: f32) -> LoopConfig {
        LoopConfig {
            kp: AngleCurrentGain::new(4.0),
            kp2: RateCurrentGain::new(0.5),
            ki: IntegralCurrentGain::new(ki_val),
            ki_limit: MotorCurrentLimit::new(Current::from_amps(30.0)),
        }
    }

    fn test_loop_input(error_deg: f32, limit_a: f32) -> LoopInput {
        LoopInput {
            setpoint: Angle::from_degrees(error_deg),
            balance_pitch: Angle::from_degrees(0.0),
            pitch_rate: AngularVelocity::from_degrees_per_second(0.0),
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

    fn symmetric_motor_limits(amps: f32) -> HardwareHeadroomInput {
        let limit = vescpkg_rs::MotorCurrentLimit::from_amps(amps);
        HardwareHeadroomInput {
            motor_current_limits: DirectionalCurrentLimits::new(limit, limit),
            ..HardwareHeadroomInput::default()
        }
    }

    fn authority_step<'a>(
        bounds: &'a PrecomputedMotorBounds,
        cfg: &'a TrailConfigV1,
    ) -> TrailBalanceStepInput<'a> {
        TrailBalanceStepInput {
            optional_angle: Angle::ZERO,
            elapsed: VescSeconds::from_seconds(0.002),
            darkride: FloatOutBoyDarkRideState::Upright,
            traction_control: false,
            stabilization_permitted: true,
            ff_permitted_gate: FeedforwardPermission::Allowed,
            trail_config: cfg,
            gains: GainScheduleOutput::default(),
            observer_valid: true,
            v_board: BoardSpeed::from_meters_per_second(4.0),
            r_slow: Acceleration::ZERO,
            r_transient: Acceleration::ZERO,
            s_v: 1.0,
            confidence: 1.0,
            propulsion_gain: PropulsionGain::try_new(0.1),
            ff_derate: 0.0,
            bounds,
        }
    }

    #[test]
    fn authority_rate_damping_reduces_net_feedback_before_filtering() {
        let trail = TrailConfigV1::DEFAULT;
        let bounds = precompute_motor_bounds(
            &trail,
            &symmetric_motor_limits(100.0),
            BoardSpeed::ZERO,
            FloatOutBoyMode::Normal,
        );
        for sign in [-1.0, 1.0] {
            let mut input = test_loop_input(5.0 * sign, 100.0);
            input.pitch_rate = AngularVelocity::from_degrees_per_second(20.0 * sign);
            let mut step = authority_step(&bounds, &trail);
            step.gains.m_r = 1.5;
            let mut out = AllocatorOutput::default();
            seeded_state(100.0, 0.0).advance_balance_loop_in_place_with_trail(
                &test_loop_config(0.0),
                &input,
                &step,
                &mut TrailCurrentAllocator::new(),
                &mut out,
            );
            assert_f32_eq!(out.i_fb_req_motor.as_amps(), 5.0 * sign);
            assert_eq!(out.shaping_request, MotorCurrent::ZERO);
        }
    }

    #[test]
    fn suppressing_optional_current_preserves_scheduled_stabilization() {
        let cfg = TrailConfigV1::DEFAULT;
        let bounds = precompute_motor_bounds(
            &cfg,
            &symmetric_motor_limits(100.0),
            BoardSpeed::ZERO,
            FloatOutBoyMode::Normal,
        );
        let mut step = authority_step(&bounds, &cfg);
        step.gains.m_p = 1.25;
        step.gains.m_r = 1.5;
        step.optional_angle = Angle::from_degrees(2.0);
        step.r_transient = Acceleration::from_meters_per_second_squared(2.0);
        step.ff_permitted_gate = FeedforwardPermission::Suppressed;
        let mut input = test_loop_input(5.0, 100.0);
        input.pitch_rate = AngularVelocity::from_degrees_per_second(10.0);
        let mut out = AllocatorOutput::default();
        seeded_state(100.0, 0.0).advance_balance_loop_in_place_with_trail(
            &test_loop_config(0.0),
            &input,
            &step,
            &mut TrailCurrentAllocator::new(),
            &mut out,
        );
        assert_f32_eq!(out.i_fb_req_motor.as_amps(), 17.5);
        assert_eq!(out.optional_granted, MotorCurrent::ZERO);
    }

    #[test]
    fn rapid_pitch_damping_mirrors_drive_and_braking_in_reverse() {
        let cfg = TrailConfigV1::DEFAULT;
        let pid = LoopConfig {
            kp: AngleCurrentGain::new(20.0),
            kp2: RateCurrentGain::new(0.6),
            ..test_loop_config(0.0)
        };
        for travel in [-1.0, 1.0] {
            let hw = HardwareHeadroomInput {
                motor_current_limits: DirectionalCurrentLimits::new(
                    MotorCurrentLimit::from_amps(100.0),
                    MotorCurrentLimit::from_amps(40.0),
                ),
                electrical_speed: vescpkg_rs::ElectricalSpeed::from_revolutions_per_minute(
                    travel * 3000.0,
                ),
                ..HardwareHeadroomInput::default()
            };
            let bounds =
                precompute_motor_bounds(&cfg, &hw, BoardSpeed::ZERO, FloatOutBoyMode::Normal);
            let step = authority_step(&bounds, &cfg);
            let mut input = test_loop_input(travel, 100.0);
            input.motor_current_limits = hw.motor_current_limits;
            input.pitch_rate = AngularVelocity::from_degrees_per_second(travel * 15.0);
            assert_f32_eq!(stabilization_gains(&pid, &input, &step).m_r, 1.6);
            input.pitch_rate = AngularVelocity::from_degrees_per_second(-travel * 15.0);
            let drive = stabilization_gains(&pid, &input, &step);
            assert_f32_eq!(
                drive.m_r,
                1.0 + 0.6 * crate::trail::smoothstep_window(9.0, 5.0, 20.0)
            );
        }
    }

    #[test]
    fn rapid_pitch_damping_only_reduces_added_stiffness_on_the_return_stroke() {
        let cfg = TrailConfigV1::DEFAULT;
        let bounds = PrecomputedMotorBounds::default();
        let mut step = authority_step(&bounds, &cfg);
        let pid = LoopConfig {
            kp: AngleCurrentGain::new(20.0),
            kp2: RateCurrentGain::new(0.6),
            ..test_loop_config(0.0)
        };
        step.gains.m_p = 1.25;
        step.gains.m_r = 1.4;
        for sign in [-1.0, 1.0] {
            let mut input = test_loop_input(sign, 40.0);
            input.pitch_rate = AngularVelocity::from_degrees_per_second(sign * 20.0);
            let returning = stabilization_gains(&pid, &input, &step);
            assert_f32_eq!(returning.m_p, 1.0);
            assert_f32_eq!(returning.m_r, 1.6);
            input.pitch_rate = AngularVelocity::from_degrees_per_second(-sign * 20.0);
            let diverging = stabilization_gains(&pid, &input, &step);
            assert_f32_eq!(diverging.m_p, 1.25);
            assert_f32_eq!(diverging.m_r, 1.6);
            // With scheduled P the capped effective ratio is only 38.4 ms.
            assert_f32_eq!(0.6 * diverging.m_r / (20.0 * diverging.m_p), 0.0384);
            let no_rate = LoopConfig {
                kp2: RateCurrentGain::new(0.0),
                ..pid
            };
            assert_eq!(stabilization_gains(&no_rate, &input, &step), step.gains);
            input.pitch_rate = AngularVelocity::ZERO;
            assert_eq!(stabilization_gains(&pid, &input, &step), step.gains);
        }
    }

    #[test]
    fn authority_integral_is_independent_of_legacy_multiplier_at_both_rates() {
        let trail = TrailConfigV1::DEFAULT;
        let bounds = precompute_motor_bounds(
            &trail,
            &symmetric_motor_limits(100.0),
            BoardSpeed::ZERO,
            FloatOutBoyMode::Normal,
        );
        for count in [50_u16, 100] {
            let mut step = authority_step(&bounds, &trail);
            step.elapsed = VescSeconds::from_seconds(0.1 / f32::from(count));
            let mut state = seeded_state(100.0, 0.0);
            let mut alloc = TrailCurrentAllocator::new();
            let mut out = AllocatorOutput::default();
            step.gains.m_i = 1.2;
            for _ in 0..count {
                state.advance_balance_loop_in_place_with_trail(
                    &test_loop_config(0.05),
                    &test_loop_input(1.0, 100.0),
                    &step,
                    &mut alloc,
                    &mut out,
                );
                assert_eq!(out.shaping_request, MotorCurrent::ZERO);
            }
            assert!((state.pid.integral_torque.as_newton_meters() - 2.187).abs() < 0.00001);
        }
    }

    #[test]
    fn authority_zero_crossing_and_combined_impact_obey_current_budget() {
        for kp in [4.0, 20.0] {
            let pid = LoopConfig {
                kp: AngleCurrentGain::new(kp),
                ..test_loop_config(0.0)
            };
            for preset in float_out_boy_protocol::trail_presets::TrailRidePreset::ALL {
                let trail = preset.apply_to(TrailConfigV1::DEFAULT);
                let bounds = precompute_motor_bounds(
                    &trail,
                    &symmetric_motor_limits(100.0),
                    BoardSpeed::ZERO,
                    FloatOutBoyMode::Normal,
                );
                let mut step = authority_step(&bounds, &trail);
                step.optional_angle = Angle::from_degrees(2.0);
                step.r_transient = Acceleration::from_meters_per_second_squared(3.0);
                let mut state = seeded_state(100.0, 0.0);
                let mut alloc = TrailCurrentAllocator::new();
                let mut out = AllocatorOutput::default();
                let mut prev = 0.0;
                let max_step = trail.ff_slew_a_per_s * step.elapsed.as_seconds();
                for k in 0..150 {
                    let error = if k < 60 {
                        2.0
                    } else if k < 100 {
                        0.001
                    } else if k < 120 {
                        -0.001
                    } else {
                        2.0
                    };
                    step.ff_permitted_gate = if k == 130 {
                        FeedforwardPermission::Suppressed
                    } else {
                        FeedforwardPermission::Allowed
                    };
                    let prior = out.emitted_motor.as_amps();
                    state.advance_balance_loop_in_place_with_trail(
                        &pid,
                        &test_loop_input(error, 100.0),
                        &step,
                        &mut alloc,
                        &mut out,
                    );
                    let extra = out.optional_granted.as_amps();
                    let authority = 0.5
                        * out
                            .i_fb_granted_motor
                            .as_amps()
                            .abs()
                            .min(out.feedback_ema_motor.as_amps().abs());
                    assert!(
                        extra.abs() <= authority + 0.00001,
                        "{preset:?} {k} {extra} {authority}"
                    );
                    if k == 100 {
                        assert!((out.emitted_motor.as_amps() - prior).abs() < 0.025);
                    }
                    if k == 130 {
                        assert_f32_eq!(extra, 0.0);
                    }
                    if k == 59 {
                        assert!(extra > 0.5);
                    }
                    assert!(extra - prev <= max_step + 0.00001);
                    prev = extra;
                }
            }
        }
    }

    #[test]
    fn allocation_invariants_under_delayed_saturated_rider_and_wheel_dynamics() {
        for travel in [-1.0, 1.0] {
            for lean in [-1.0, 1.0] {
                for mass in [55.0, 115.0] {
                    exercise_recovery(travel, lean, mass);
                }
            }
        }
    }

    mod recovery;

    fn exercise_recovery(travel: f32, lean: f32, mass: f32) {
        let cfg = test_loop_config(0.1);
        let trail = TrailConfigV1 {
            gains_enable: true,
            ..TrailConfigV1::DEFAULT
        };
        let mut state = seeded_state(10.0, 0.0);
        let mut allocator = TrailCurrentAllocator::new();
        let (mut speed, mut wheel) = (travel * 4.0, travel * 4.0);
        let (mut pitch, mut rate) = (lean * 4.0, 0.0);
        let mut delayed = [pitch; 4];
        let mut current = [0.0_f32; 3];
        let (mut saturated, mut admitted) = (false, false);
        let dt = 0.002;
        for k in 0..620 {
            let v = BoardSpeed::from_meters_per_second(speed);
            let bounds = precompute_motor_bounds(
                &trail,
                &symmetric_motor_limits(10.0),
                v,
                FloatOutBoyMode::Normal,
            );
            let mut input = test_loop_input(-delayed[k % 4], 10.0);
            input.pitch_rate = AngularVelocity::from_degrees_per_second(rate);
            // After the full saturated trace, hold a small error long enough
            // for the EMA to release headroom in every mass/direction case.
            if k >= 600 {
                input = test_loop_input(lean, 10.0);
            }
            let missing = (205..220).contains(&k);
            let step = TrailBalanceStepInput {
                optional_angle: Angle::from_degrees(if k % 80 < 40 { -lean } else { lean }),
                elapsed: VescSeconds::from_seconds(dt),
                ff_permitted_gate: if missing {
                    FeedforwardPermission::Suppressed
                } else {
                    FeedforwardPermission::Allowed
                },
                gains: GainScheduleOutput {
                    m_p: 1.2,
                    m_r: 1.3,
                    m_i: 1.1,
                },
                observer_valid: !missing,
                v_board: v,
                s_v: 1.0,
                ..authority_step(&bounds, &trail)
            };
            let (mut base_state, mut base_alloc) = (state, allocator);
            let mut base = AllocatorOutput::default();
            let mut out = AllocatorOutput::default();
            let _ = base_state.advance_balance_loop_in_place_with_trail(
                &cfg,
                &input,
                &TrailBalanceStepInput {
                    optional_angle: Angle::ZERO,
                    ..step
                },
                &mut base_alloc,
                &mut base,
            );
            let _ = state.advance_balance_loop_in_place_with_trail(
                &cfg,
                &input,
                &step,
                &mut allocator,
                &mut out,
            );
            assert_eq!(base.i_fb_granted_motor, out.i_fb_granted_motor);
            assert_eq!(base_state.pid.integral_torque, state.pid.integral_torque);
            let extra = out.optional_granted.as_amps();
            assert!(extra * base.emitted_motor.as_amps() >= 0.0);
            assert!(out.emitted_motor.as_amps().abs() <= 10.001);
            if missing || base.i_fb_granted_motor.as_amps().abs() >= 9.999 {
                assert!(extra.abs() < 0.002);
            }
            saturated |= base.i_fb_granted_motor.as_amps().abs() >= 9.999;
            admitted |= extra.abs() > 0.01;
            // Delayed actuator with bus-voltage and regenerative current limits.
            let amps = current[k % 3];
            let bus = if k < 300 { 72.0 } else { 62.0 };
            current[k % 3] = travel * (travel * out.emitted_motor.as_amps()).clamp(-3.0, bus / 8.0);
            let tire_force = ((wheel - speed) * 140.0).clamp(-22.0, 22.0);
            wheel += dt * (amps * 0.6 - tire_force * 0.14) * 0.14 / 0.04;
            speed += dt * tire_force / mass;
            let com = if k < 180 { -lean * 0.01 } else { lean * 0.002 };
            rate += dt * (mass * 9.81 * com + amps * 0.6 - tire_force * 0.2 - rate * 0.5) * 57.296
                / (mass * 0.12);
            pitch += rate * dt;
            if !missing {
                delayed[k % 4] = pitch;
            }
            assert!(pitch.is_finite() && speed.is_finite());
            assert!(pitch.abs() < 4.5, "short-horizon excursion {pitch}");
        }
        assert!(
            saturated && admitted,
            "{travel} {lean} {mass} saturation={saturated} admitted={admitted} pitch={pitch}"
        );
    }

    #[test]
    fn optional_ff_clip_never_unwinds_integral_and_ki_zero_clears_stale_integral() {
        let cfg = test_loop_config(0.05);
        let input = test_loop_input(2.0, 10.0);
        let trail_cfg = TrailConfigV1 {
            ff_load_gain: 0.5,
            ff_slew_a_per_s: 2_000.0,
            ..TrailConfigV1::DEFAULT
        };
        let hw = symmetric_motor_limits(10.0);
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
                optional_angle: Angle::ZERO,
                elapsed: VescSeconds::from_seconds(0.01),
                darkride: FloatOutBoyDarkRideState::Upright,
                traction_control: false,
                stabilization_permitted: true,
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
        assert_f32_eq!(out_alloc.i_fb_clip_motor.as_amps(), 0.0);
        assert!(st.pid.integral_torque.as_newton_meters() > 0.0);

        let mut stale = seeded_state(20.0, 3.0);
        let hw20 = symmetric_motor_limits(20.0);
        stale.advance_balance_loop_in_place_with_trail(
            &test_loop_config(0.0),
            &test_loop_input(10.0, 20.0),
            &TrailBalanceStepInput {
                optional_angle: Angle::ZERO,
                elapsed: VescSeconds::from_seconds(0.01),
                darkride: FloatOutBoyDarkRideState::Upright,
                traction_control: false,
                stabilization_permitted: true,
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
            anti_windup_gain: 5.0,
            ..TrailConfigV1::DEFAULT
        };
        let hw = symmetric_motor_limits(20.0);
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
                    optional_angle: Angle::ZERO,
                    elapsed: VescSeconds::from_seconds(0.01),
                    darkride,
                    traction_control: false,
                    stabilization_permitted: true,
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
            ff_load_gain: 0.5,
            ff_slew_a_per_s: 2_000.0,
            anti_windup_gain: 5.0,
            ..TrailConfigV1::DEFAULT
        };
        let hw = symmetric_motor_limits(10.0);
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
            optional_angle: Angle::ZERO,
            elapsed: VescSeconds::from_seconds(0.002),
            darkride: FloatOutBoyDarkRideState::Upright,
            traction_control: false,
            stabilization_permitted: true,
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
            ..test_loop_input(0.5, 0.0)
        };
        let _ = st.advance_balance_loop_in_place_with_trail(
            &cfg,
            &input,
            &step_in,
            &mut alloc,
            &mut out_alloc,
        );
        assert_f32_eq!(out_alloc.optional_granted.as_amps(), 0.0);
        let _ = st.advance_balance_loop_in_place_with_trail(
            &cfg,
            &input,
            &step_in,
            &mut alloc,
            &mut out_alloc,
        );
        assert!(out_alloc.optional_granted.as_amps() > 0.0);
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
            },
            softstart_pid_limit: MotorCurrent::new(Current::from_amps(100.0)),
            ..LoopState::default()
        };
        let inc_eval = cross.evaluate_pid_trail(
            &cfg,
            &test_loop_input(-1.0, 20.0),
            VescSeconds::from_seconds(0.01),
            GainScheduleOutput::default(),
        );
        assert!(inc_eval.raw_increment.as_newton_meters() < 0.0);
        let aw_state = cross.commit_trail_anti_windup(
            &cfg,
            REFLOAT_COMPAT_TORQUE_CONSTANT,
            inc_eval,
            RideCurrent::from_amps(-5.0),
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
