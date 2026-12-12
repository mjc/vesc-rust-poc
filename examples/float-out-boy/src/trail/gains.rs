//! Smooth gain scheduling for proportional (`kp`) and rate damping (`kp2`) gains.
//!
//! Computes smooth, bounded multipliers `[m_p, m_r]` using observer speed and
//! sustained uphill load acceleration without mid-ramp clamp corners, returning cleanly
//! to `1.0` when observer confidence drops, and never softening feedback on headroom loss.

use crate::trail::physics::BoardSpeed;
use crate::trail::{Acceleration, TrailConfigV1, VescSeconds};

const V_SCHED_LOW_M_S: f32 = 2.0;
const V_SCHED_HIGH_M_S: f32 = 8.0;
const R_SCHED_LOW_M_S2: f32 = 0.5;
const R_SCHED_HIGH_M_S2: f32 = 2.5;
const WEIGHT_SPEED: f32 = 0.55;
const WEIGHT_LOAD: f32 = 0.45;
const MIN_TAU_GAIN_S: f32 = 0.02;

/// Single-tick input to [`TrailGainScheduler::step`].
///
/// Deliberately omits hardware/headroom signals (`h_duty`, `h_batt`, `h_regen`, `h_temp`,
/// `v_bus`) so core `kp` / `kp2` stabilization can never be softened under low headroom.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GainScheduleInput {
    /// Control step period (`> 0.0 s`).
    pub dt: VescSeconds,
    /// True when gain scheduling is enabled and the runtime ride-state gates permit it.
    pub active: bool,
    /// Estimated linear board speed.
    pub v_board: BoardSpeed,
    /// Latched travel sign (`+1.0` forward, `-1.0` reverse).
    pub held_dir: f32,
    /// Sustained slow longitudinal resistance (signed along `+X`).
    pub r_slow: Acceleration,
    /// Dynamic observer confidence in `[0.0, 1.0]`.
    pub confidence: f32,
}

/// Smoothed scalar gain multipliers emitted by [`TrailGainScheduler`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GainScheduleOutput {
    /// Smooth multiplier applied to proportional gain `kp` (`>= 1.0`).
    pub m_p: f32,
    /// Smooth multiplier applied to pitch-rate damping `kp2` (`>= 1.0`).
    pub m_r: f32,
    /// Reserved telemetry value. Integral gain is never scheduled.
    pub m_i: f32,
}

impl Default for GainScheduleOutput {
    fn default() -> Self {
        Self {
            m_p: 1.0,
            m_r: 1.0,
            m_i: 1.0,
        }
    }
}

/// Stateful smooth gain scheduler emitting `[m_p, m_r]` over `tau_gain`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailGainScheduler {
    proportional: f32,
    rate: f32,
}

impl Default for TrailGainScheduler {
    fn default() -> Self {
        Self::new()
    }
}

impl TrailGainScheduler {
    /// Construct a scheduler initialized to unity multipliers `(1.0, 1.0, 1.0)`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            proportional: 1.0,
            rate: 1.0,
        }
    }

    /// Snap all multipliers immediately back to `1.0`.
    pub fn reset(&mut self) {
        self.proportional = 1.0;
        self.rate = 1.0;
    }

    /// Return the latest smoothed multipliers.
    #[must_use]
    pub const fn current_output(&self) -> GainScheduleOutput {
        GainScheduleOutput {
            m_p: self.proportional,
            m_r: self.rate,
            m_i: 1.0,
        }
    }

    /// Advance gain multipliers smoothly toward their saturated targets.
    #[must_use]
    pub fn step(&mut self, config: &TrailConfigV1, input: GainScheduleInput) -> GainScheduleOutput {
        self.follow(config, input.dt, Self::target(config, input))
    }

    // Compute the wheel-dependent target only on new observer measurements.
    pub(crate) fn target(config: &TrailConfigV1, input: GainScheduleInput) -> GainScheduleOutput {
        let (target_p, target_r) = if input.active
            && config.gains_enable
            && crate::trail::all_finite(&[
                input.v_board.as_meters_per_second(),
                input.held_dir,
                input.r_slow.as_meters_per_second_squared(),
                input.confidence,
            ]) {
            let dir = if input.held_dir >= 0.0 { 1.0 } else { -1.0 };
            let r_uphill = (dir * input.r_slow.as_meters_per_second_squared()).max(0.0);
            let conf = input.confidence.clamp(0.0, 1.0);
            let z_v = conf
                * crate::trail::smoothstep_window(
                    input.v_board.abs().as_meters_per_second(),
                    V_SCHED_LOW_M_S,
                    V_SCHED_HIGH_M_S,
                );
            let z_l = conf
                * crate::trail::smoothstep_window(r_uphill, R_SCHED_LOW_M_S2, R_SCHED_HIGH_M_S2);
            let raw = (WEIGHT_SPEED * z_v + WEIGHT_LOAD * z_l).clamp(0.0, 1.0);
            (
                saturated_multiplier(config.gain_sched_delta_p, raw),
                saturated_multiplier(config.gain_sched_delta_r, raw),
            )
        } else {
            (1.0, 1.0)
        };

        GainScheduleOutput {
            m_p: target_p,
            m_r: target_r,
            m_i: 1.0,
        }
    }

    // Run once per balance tick, even when motor acquisition has stalled.
    pub(crate) fn follow(
        &mut self,
        config: &TrailConfigV1,
        dt: VescSeconds,
        target: GainScheduleOutput,
    ) -> GainScheduleOutput {
        let dt_s = dt.as_seconds();
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return self.current_output();
        }

        let tau = config.gain_sched_tau_s.max(MIN_TAU_GAIN_S);
        let alpha = crate::trail::lpf_alpha(dt_s, tau);
        self.proportional += alpha * (target.m_p - self.proportional);
        self.rate += alpha * (target.m_r - self.rate);

        self.current_output()
    }
}

#[inline]
fn saturated_multiplier(delta_max: f32, raw_drive: f32) -> f32 {
    let delta = delta_max.clamp(0.0, 0.5);
    if delta <= 1.0e-5 || raw_drive <= 0.0 {
        return 1.0;
    }
    let ratio = (raw_drive / delta).min(10.0);
    1.0 + delta * tanh_nonneg(ratio)
}

#[inline]
fn tanh_nonneg(x: f32) -> f32 {
    let e2x = vescpkg_rs::exp(2.0 * x.clamp(0.0, 10.0));
    (e2x - 1.0) / (e2x + 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn g1_schedule_sweep_is_smooth_bounded_and_decays_to_unity_on_confidence_loss() {
        let cfg = TrailConfigV1 {
            gains_enable: true,
            gain_sched_delta_p: 0.25,
            gain_sched_delta_r: 0.20,
            gain_sched_delta_i: 0.15,
            gain_sched_tau_s: 0.20,
            ..TrailConfigV1::DEFAULT
        };
        let dt = VescSeconds::from_seconds(0.002);

        // Sweep speed densely and check steady-state values are C^0/C^1 smooth & strictly bounded.
        let mut prev_p = 1.0_f32;
        let mut prev_r = 1.0_f32;
        let mut prev_i = 1.0_f32;
        let mut prev_slope_p = 0.0_f32;
        for step_idx in 0_u16..=40 {
            let v = f32::from(step_idx) * 0.25;
            let mut st = TrailGainScheduler::new();
            let mut out = GainScheduleOutput::default();
            for _ in 0..800 {
                out = st.step(
                    &cfg,
                    GainScheduleInput {
                        dt,
                        active: true,
                        v_board: BoardSpeed::from_meters_per_second(v),
                        held_dir: 1.0,
                        r_slow: Acceleration::from_meters_per_second_squared(1.5),
                        confidence: 1.0,
                    },
                );
            }
            assert!(out.m_p >= 1.0 && out.m_p <= 1.0 + cfg.gain_sched_delta_p);
            assert!(out.m_r >= 1.0 && out.m_r <= 1.0 + cfg.gain_sched_delta_r);
            assert_f32_eq!(out.m_i, 1.0);
            if step_idx >= 1 {
                assert!(out.m_p >= prev_p - 1.0e-5);
                assert!(out.m_r >= prev_r - 1.0e-5);
                assert!(out.m_i >= prev_i - 1.0e-5);
                let slope_p = out.m_p - prev_p;
                if step_idx >= 2 {
                    assert!(
                        (slope_p - prev_slope_p).abs() < 0.03,
                        "unexpected corner jump at v={v}: prev_slope={prev_slope_p} slope={slope_p}"
                    );
                }
                prev_slope_p = slope_p;
            }
            prev_p = out.m_p;
            prev_r = out.m_r;
            prev_i = out.m_i;
        }
        assert!(prev_p > 1.20);

        // Loss of observer confidence smoothly returns all multipliers cleanly to 1.0.
        let mut st = TrailGainScheduler::new();
        for _ in 0..800 {
            let _ = st.step(
                &cfg,
                GainScheduleInput {
                    dt,
                    active: true,
                    v_board: BoardSpeed::from_meters_per_second(6.0),
                    held_dir: 1.0,
                    r_slow: Acceleration::from_meters_per_second_squared(2.0),
                    confidence: 1.0,
                },
            );
        }
        let mut dec = st.current_output();
        for _ in 0..1000 {
            dec = st.step(
                &cfg,
                GainScheduleInput {
                    dt,
                    active: true,
                    v_board: BoardSpeed::from_meters_per_second(6.0),
                    held_dir: 1.0,
                    r_slow: Acceleration::from_meters_per_second_squared(2.0),
                    confidence: 0.0,
                },
            );
        }
        assert!((dec.m_p - 1.0).abs() < 1.0e-3);
        assert!((dec.m_r - 1.0).abs() < 1.0e-3);
        assert!((dec.m_i - 1.0).abs() < 1.0e-3);
    }

    #[test]
    fn gain_scheduler_never_softens_below_unity() {
        let cfg = TrailConfigV1 {
            gains_enable: true,
            ..TrailConfigV1::DEFAULT
        };
        let mut st = TrailGainScheduler::new();
        let dt = VescSeconds::from_seconds(0.002);
        for &r_slow in &[-4.0_f32, 0.0, 4.0] {
            for &v in &[0.0_f32, 2.5, 9.0] {
                let out = st.step(
                    &cfg,
                    GainScheduleInput {
                        dt,
                        active: true,
                        v_board: BoardSpeed::from_meters_per_second(v),
                        held_dir: 1.0,
                        r_slow: Acceleration::from_meters_per_second_squared(r_slow),
                        confidence: 0.8,
                    },
                );
                assert!(out.m_p >= 1.0);
                assert!(out.m_r >= 1.0);
                assert!(out.m_i >= 1.0);
            }
        }
    }

    #[test]
    fn reverse_climb_boosts_gains_while_reverse_descent_does_not() {
        let cfg = TrailConfigV1 {
            gains_enable: true,
            ..TrailConfigV1::DEFAULT
        };
        let dt = VescSeconds::from_seconds(0.002);
        let steady_mp = |r_slow_m_s2: f32| {
            let mut st = TrailGainScheduler::new();
            let mut out = GainScheduleOutput::default();
            for _ in 0..800 {
                out = st.step(
                    &cfg,
                    GainScheduleInput {
                        dt,
                        active: true,
                        v_board: BoardSpeed::from_meters_per_second(-0.2),
                        held_dir: -1.0,
                        r_slow: Acceleration::from_meters_per_second_squared(r_slow_m_s2),
                        confidence: 1.0,
                    },
                );
            }
            out.m_p
        };

        let flat = steady_mp(0.0);
        let reverse_descent = steady_mp(3.0);
        let reverse_climb = steady_mp(-3.0);
        assert!((reverse_descent - flat).abs() < 1.0e-5);
        assert!(reverse_climb > flat + 0.05);
    }
}
