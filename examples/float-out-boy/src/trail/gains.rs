//! Smooth gain scheduling for proportional (`kp`), rate damping (`kp2`), and integral (`ki`) gains.
//!
//! Computes smooth, bounded multipliers `[m_p, m_r, m_i]` using observer speed and
//! sustained uphill load acceleration without mid-ramp clamp corners, returning cleanly
//! to `1.0` when observer confidence drops, and never softening feedback on headroom loss.

use crate::trail::TrailConfigV1;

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
    /// Control step period in seconds (`> 0.0`).
    pub dt_s: f32,
    /// True when `TrailMode::TrailFeel` + `gains_enable` are active upright in Normal mode without slip.
    pub active: bool,
    /// Estimated linear board speed (`m/s`).
    pub v_board_m_s: f32,
    /// Latched travel sign (`+1.0` forward, `-1.0` reverse).
    pub held_dir: f32,
    /// Sustained slow longitudinal resistance (`m/s^2`, signed along `+X`).
    pub r_slow_m_s2: f32,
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
    /// Smooth multiplier applied to integral gain `ki` (`>= 1.0`).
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

/// Stateful smooth gain scheduler emitting `[m_p, m_r, m_i]` over `tau_gain`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailGainScheduler {
    proportional: f32,
    rate: f32,
    integral: f32,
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
            integral: 1.0,
        }
    }

    /// Snap all multipliers immediately back to `1.0`.
    pub fn reset(&mut self) {
        self.proportional = 1.0;
        self.rate = 1.0;
        self.integral = 1.0;
    }

    /// Return the latest smoothed multipliers.
    #[must_use]
    pub const fn current_output(&self) -> GainScheduleOutput {
        GainScheduleOutput {
            m_p: self.proportional,
            m_r: self.rate,
            m_i: self.integral,
        }
    }

    /// Advance gain multipliers smoothly toward their saturated targets.
    #[must_use]
    pub fn step(&mut self, config: &TrailConfigV1, input: GainScheduleInput) -> GainScheduleOutput {
        if !input.dt_s.is_finite() || input.dt_s <= 0.0 {
            return self.current_output();
        }

        let (target_p, target_r, target_i) = if input.active
            && config.gains_enable
            && input.v_board_m_s.is_finite()
            && input.held_dir.is_finite()
            && input.r_slow_m_s2.is_finite()
            && input.confidence.is_finite()
        {
            let dir = if input.held_dir >= 0.0 { 1.0 } else { -1.0 };
            let r_uphill = (dir * input.r_slow_m_s2).max(0.0);
            let conf = input.confidence.clamp(0.0, 1.0);
            let z_v =
                conf * smooth_ramp(V_SCHED_LOW_M_S, V_SCHED_HIGH_M_S, input.v_board_m_s.abs());
            let z_l = conf * smooth_ramp(R_SCHED_LOW_M_S2, R_SCHED_HIGH_M_S2, r_uphill);
            let raw = (WEIGHT_SPEED * z_v + WEIGHT_LOAD * z_l).clamp(0.0, 1.0);
            (
                saturated_multiplier(config.gain_sched_delta_p, raw),
                saturated_multiplier(config.gain_sched_delta_r, raw),
                saturated_multiplier(config.gain_sched_delta_i, raw),
            )
        } else {
            (1.0, 1.0, 1.0)
        };

        let tau = config.gain_sched_tau_s.max(MIN_TAU_GAIN_S);
        let alpha = 1.0 - vescpkg_rs::exp(-input.dt_s / tau);
        self.proportional += alpha * (target_p - self.proportional);
        self.rate += alpha * (target_r - self.rate);
        self.integral += alpha * (target_i - self.integral);

        self.current_output()
    }
}

#[inline]
fn smooth_ramp(low: f32, high: f32, x: f32) -> f32 {
    if high <= low {
        return 1.0;
    }
    let t = ((x - low) / (high - low)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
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
                        dt_s: 0.002,
                        active: true,
                        v_board_m_s: v,
                        held_dir: 1.0,
                        r_slow_m_s2: 1.5,
                        confidence: 1.0,
                    },
                );
            }
            assert!(out.m_p >= 1.0 && out.m_p <= 1.0 + cfg.gain_sched_delta_p);
            assert!(out.m_r >= 1.0 && out.m_r <= 1.0 + cfg.gain_sched_delta_r);
            assert!(out.m_i >= 1.0 && out.m_i <= 1.0 + cfg.gain_sched_delta_i);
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
                    dt_s: 0.002,
                    active: true,
                    v_board_m_s: 6.0,
                    held_dir: 1.0,
                    r_slow_m_s2: 2.0,
                    confidence: 1.0,
                },
            );
        }
        let mut dec = st.current_output();
        for _ in 0..1000 {
            dec = st.step(
                &cfg,
                GainScheduleInput {
                    dt_s: 0.002,
                    active: true,
                    v_board_m_s: 6.0,
                    held_dir: 1.0,
                    r_slow_m_s2: 2.0,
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
        for &r_slow in &[-4.0_f32, 0.0, 4.0] {
            for &v in &[0.0_f32, 2.5, 9.0] {
                let out = st.step(
                    &cfg,
                    GainScheduleInput {
                        dt_s: 0.002,
                        active: true,
                        v_board_m_s: v,
                        held_dir: 1.0,
                        r_slow_m_s2: r_slow,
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
        let steady_mp = |r_slow_m_s2: f32| {
            let mut st = TrailGainScheduler::new();
            let mut out = GainScheduleOutput::default();
            for _ in 0..800 {
                out = st.step(
                    &cfg,
                    GainScheduleInput {
                        dt_s: 0.002,
                        active: true,
                        v_board_m_s: -0.2,
                        held_dir: -1.0,
                        r_slow_m_s2,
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
