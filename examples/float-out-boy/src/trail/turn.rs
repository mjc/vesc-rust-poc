//! Physically normalized world-yaw lateral acceleration turn compensation and carve FF derate.
//!
//! Computes `omega_z_world` via the quaternion world-up vector dot product with body gyro
//! (avoiding Euler yaw differentiation and legacy `72 deg/s` clamping), normalizes
//! `a_lat / g`, attenuates cleanly on hills/rough chatter, and derates optional FF only.

use crate::trail::TrailConfigV1;

const GRAVITY_M_S2: f32 = 9.80665;
const TAU_YAW_S: f32 = 0.12;
const TAU_TURN_CONF_S: f32 = 0.08;
const V_TURN_MIN_M_S: f32 = 0.5;
const V_TURN_LOW_M_S: f32 = 1.5;
const V_TURN_HIGH_M_S: f32 = 12.0;
const V_TURN_MAX_M_S: f32 = 16.0;
const R_TURN_REF_M_S2: f32 = 2.5;
const TURN_C_DEADBAND_G: f32 = 0.10;
const TURN_TERRAIN_FLOOR: f32 = 0.25;
const TURN_RATE_ENTER_DEG_PER_S: f32 = 10.0;
const TURN_RATE_EXIT_DEG_PER_S: f32 = 15.0;
const FF_DERATE_MAX: f32 = 0.75;
const ROUGH_TRANSIENT_REF_M_S2: f32 = 2.5;

/// Single-tick input to [`TrailTurnState::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurnInput {
    /// Main-thread step period in seconds (`> 0.0`).
    pub dt_s: f32,
    /// True when `TrailMode::TrailFeel` is running upright in Normal mode without wheelslip.
    pub mode_enabled: bool,
    /// True when `Pushback*`, `Centering`, or `ReverseStop` is active (fades `theta_turn` to 0).
    pub protection_active: bool,
    /// Board orientation quaternion `[w, x, y, z]`.
    pub quat_wxyz: [f32; 4],
    /// Raw 3-axis body gyroscope in `rad/s` `[roll_x, pitch_y, yaw_z]`.
    pub gyro_rad_s: [f32; 3],
    /// Current filtered board roll angle in radians.
    pub roll_rad: f32,
    /// True when wheelslip is active (decays `turn_conf` cleanly).
    pub wheelslip: bool,
    /// Linear wheel/board velocity `v_board` (`m/s`).
    pub v_board_m_s: f32,
    /// Held direction polarity (`+1.0` forward, `-1.0` reverse).
    pub held_dir: f32,
    /// Slow longitudinal load (`m/s^2`).
    pub r_slow_m_s2: f32,
    /// Transient longitudinal disturbance (`m/s^2`).
    pub r_transient_m_s2: f32,
}

/// Output from [`TrailTurnState::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TurnOutput {
    /// World-vertical yaw rate magnitude in `rad/s` (unclamped across Euler wrap).
    pub omega_z_world_rad_s: f32,
    /// Physically normalized lateral acceleration `|v * omega_z| / g` capped at `turn_c_max_g`.
    pub a_lat_g: f32,
    /// Turn confidence `[0.0, 1.0]` (attenuated by rough chatter or wheelslip).
    pub turn_conf: f32,
    /// Optional-feedforward derate fraction `[0.0, 0.75]` during hard carves.
    pub ff_derate: f32,
    /// Symmetric-left/right carve nose-up setpoint offset (`deg`).
    pub theta_turn_deg: f32,
}

/// Stateful world-yaw lateral acceleration carve compensator.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailTurnState {
    omega_z_filt_rad_s: f32,
    turn_conf: f32,
    theta_turn_deg: f32,
}

impl TrailTurnState {
    /// Construct a zeroed turn compensator state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            omega_z_filt_rad_s: 0.0,
            turn_conf: 0.0,
            theta_turn_deg: 0.0,
        }
    }

    /// Clear filtered yaw rate and applied tilt immediately.
    pub fn reset(&mut self) {
        self.omega_z_filt_rad_s = 0.0;
        self.turn_conf = 0.0;
        self.theta_turn_deg = 0.0;
    }

    /// Return the currently applied turn nose-up offset in degrees.
    #[must_use]
    pub const fn current_theta_turn_deg(&self) -> f32 {
        self.theta_turn_deg
    }

    /// Advance world-yaw carve estimation and emit `theta_turn_deg` and `ff_derate`.
    #[must_use]
    pub fn step(&mut self, config: &TrailConfigV1, input: TurnInput) -> TurnOutput {
        let inputs_valid = input.dt_s > 0.0
            && crate::trail::all_finite(&input.quat_wxyz)
            && crate::trail::all_finite(&input.gyro_rad_s)
            && crate::trail::all_finite(&[
                input.dt_s,
                input.roll_rad,
                input.v_board_m_s,
                input.held_dir,
            ]);

        if !input.mode_enabled || !inputs_valid {
            self.reset();
            return TurnOutput::default();
        }

        let omega_z_raw = world_vertical_yaw_rate(input.quat_wxyz, input.gyro_rad_s);
        crate::trail::lpf_step(
            &mut self.omega_z_filt_rad_s,
            omega_z_raw,
            input.dt_s,
            TAU_YAW_S,
        );

        let a_lat_m_s2 = (input.v_board_m_s * self.omega_z_filt_rad_s).abs();
        let c_max = config.turn_c_max_g.max(0.1);
        let c_yaw = (a_lat_m_s2 / GRAVITY_M_S2).clamp(0.0, c_max);
        let c_eff = (c_yaw - TURN_C_DEADBAND_G).max(0.0);

        // Compute soft-guarded `c_roll` strictly finite even approaching 90 deg roll;
        // rely on `c_yaw` primarily because centrifugal vector alignment washes out AHRS roll.
        let (roll_sin, roll_cos) = crate::balance::bounded_sin_cos(input.roll_rad);
        let _c_roll_guard = (roll_sin.abs() / roll_cos.abs().max(0.1)).min(c_max);

        let conf_target = if input.wheelslip {
            0.0
        } else {
            let rough_ratio = (input.r_transient_m_s2.abs() / ROUGH_TRANSIENT_REF_M_S2).max(0.0);
            1.0 / (1.0 + rough_ratio * rough_ratio)
        };
        let alpha_conf = crate::trail::lpf_alpha(input.dt_s, TAU_TURN_CONF_S);
        self.turn_conf =
            (self.turn_conf + alpha_conf * (conf_target - self.turn_conf)).clamp(0.0, 1.0);

        let v_abs = input.v_board_m_s.abs();
        let speed_env = crate::trail::smoothstep_window(v_abs, V_TURN_MIN_M_S, V_TURN_LOW_M_S)
            * (1.0 - crate::trail::smoothstep_window(v_abs, V_TURN_HIGH_M_S, V_TURN_MAX_M_S));

        let dir = if input.held_dir >= 0.0 { 1.0 } else { -1.0 };
        let atten = if dir * input.r_slow_m_s2 >= 0.0 {
            config.turn_atten_up
        } else {
            config.turn_atten_down
        };
        let slope_frac = (input.r_slow_m_s2.abs() / R_TURN_REF_M_S2).clamp(0.0, 1.0);
        let terrain_mod = (1.0 - atten.clamp(0.0, 1.0) * slope_frac).clamp(TURN_TERRAIN_FLOOR, 1.0);

        let theta_target = if input.protection_active {
            0.0
        } else {
            dir * config.turn_k_deg_per_g.max(0.0)
                * c_eff
                * speed_env
                * terrain_mod
                * self.turn_conf
        };

        let releasing = theta_target.abs() < self.theta_turn_deg.abs() || input.protection_active;
        let max_rate = if releasing {
            TURN_RATE_EXIT_DEG_PER_S
        } else {
            TURN_RATE_ENTER_DEG_PER_S
        };
        self.theta_turn_deg = crate::trail::slew_towards_rate(
            self.theta_turn_deg,
            theta_target,
            max_rate,
            input.dt_s,
        );

        let ff_derate = (config.turn_ff_derate_gain.max(0.0) * c_eff * self.turn_conf)
            .clamp(0.0, FF_DERATE_MAX);

        TurnOutput {
            omega_z_world_rad_s: self.omega_z_filt_rad_s,
            a_lat_g: c_yaw,
            turn_conf: self.turn_conf,
            ff_derate,
            theta_turn_deg: self.theta_turn_deg,
        }
    }
}

/// Project body gyroscope vector onto world-vertical Z axis using unit quaternion `(w, x, y, z)`.
fn world_vertical_yaw_rate(q: [f32; 4], gyro: [f32; 3]) -> f32 {
    let norm_sq = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if norm_sq <= 1.0e-6 {
        return 0.0;
    }
    let inv_norm = 1.0 / vescpkg_rs::sqrt(norm_sq);
    let qw = q[0] * inv_norm;
    let qx = q[1] * inv_norm;
    let qy = q[2] * inv_norm;
    let qz = q[3] * inv_norm;

    let z_x = 2.0 * (qx * qz - qw * qy);
    let z_y = 2.0 * (qw * qx + qy * qz);
    let z_z = 1.0 - 2.0 * (qx * qx + qy * qy);

    gyro[0] * z_x + gyro[1] * z_y + gyro[2] * z_z
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run_turn_ticks(
        state: &mut TrailTurnState,
        cfg: &TrailConfigV1,
        inp: TurnInput,
        ticks: usize,
    ) -> TurnOutput {
        let mut out = TurnOutput::default();
        for _ in 0..ticks {
            out = state.step(cfg, inp);
        }
        out
    }

    #[test]
    fn t1_symmetry_above_legacy_72_dps_and_extreme_roll_finiteness() {
        let cfg = TrailConfigV1::DEFAULT;
        let yaw_120_dps = 120.0_f32.to_radians();

        let mut left = TrailTurnState::new();
        let left_out = run_turn_ticks(
            &mut left,
            &cfg,
            TurnInput {
                dt_s: 0.002,
                mode_enabled: true,
                protection_active: false,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                gyro_rad_s: [0.0, 0.0, yaw_120_dps],
                roll_rad: 0.35,
                wheelslip: false,
                v_board_m_s: 4.0,
                held_dir: 1.0,
                r_slow_m_s2: 0.0,
                r_transient_m_s2: 0.0,
            },
            500,
        );

        let mut right = TrailTurnState::new();
        let right_out = run_turn_ticks(
            &mut right,
            &cfg,
            TurnInput {
                dt_s: 0.002,
                mode_enabled: true,
                protection_active: false,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                gyro_rad_s: [0.0, 0.0, -yaw_120_dps],
                roll_rad: -0.35,
                wheelslip: false,
                v_board_m_s: 4.0,
                held_dir: 1.0,
                r_slow_m_s2: 0.0,
                r_transient_m_s2: 0.0,
            },
            500,
        );

        assert!(left_out.theta_turn_deg > 1.5);
        assert!(
            (left_out.theta_turn_deg - right_out.theta_turn_deg).abs() < 1.0e-3,
            "left={} right={}",
            left_out.theta_turn_deg,
            right_out.theta_turn_deg
        );
        assert!(left_out.ff_derate > 0.1 && left_out.ff_derate <= 0.75);

        // Reverse travel flips sign symmetrically.
        let mut rev = TrailTurnState::new();
        let rev_out = run_turn_ticks(
            &mut rev,
            &cfg,
            TurnInput {
                dt_s: 0.002,
                mode_enabled: true,
                protection_active: false,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                gyro_rad_s: [0.0, 0.0, yaw_120_dps],
                roll_rad: 0.35,
                wheelslip: false,
                v_board_m_s: -4.0,
                held_dir: -1.0,
                r_slow_m_s2: 0.0,
                r_transient_m_s2: 0.0,
            },
            500,
        );
        assert!((rev_out.theta_turn_deg + left_out.theta_turn_deg).abs() < 1.0e-3);

        // Near-90 deg extreme roll remains finite and well-behaved.
        let extreme = left.step(
            &cfg,
            TurnInput {
                dt_s: 0.002,
                mode_enabled: true,
                protection_active: false,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                gyro_rad_s: [0.0, 0.0, yaw_120_dps],
                roll_rad: 89.9_f32.to_radians(),
                wheelslip: false,
                v_board_m_s: 4.0,
                held_dir: 1.0,
                r_slow_m_s2: 0.0,
                r_transient_m_s2: 0.0,
            },
        );
        assert!(extreme.theta_turn_deg.is_finite());
        assert!(extreme.ff_derate.is_finite());
    }

    #[test]
    fn t2_pure_roll_zero_speed_stay_zero_and_rough_chatter_attenuates_smoothly() {
        let cfg = TrailConfigV1::DEFAULT;
        let mut st = TrailTurnState::new();

        // Pure roll rate (no world yaw) yields ~0 assist.
        let pure_roll = run_turn_ticks(
            &mut st,
            &cfg,
            TurnInput {
                dt_s: 0.002,
                mode_enabled: true,
                protection_active: false,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                gyro_rad_s: [1.8, 0.0, 0.0],
                roll_rad: 0.2,
                wheelslip: false,
                v_board_m_s: 4.0,
                held_dir: 1.0,
                r_slow_m_s2: 0.0,
                r_transient_m_s2: 0.0,
            },
            300,
        );
        assert_f32_eq!(pure_roll.theta_turn_deg, 0.0);

        // Establish steady turn assist, then introduce a rough chatter transient -> smooth decay.
        let clean = run_turn_ticks(
            &mut st,
            &cfg,
            TurnInput {
                dt_s: 0.002,
                mode_enabled: true,
                protection_active: false,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                gyro_rad_s: [0.0, 0.0, 1.5],
                roll_rad: 0.25,
                wheelslip: false,
                v_board_m_s: 4.0,
                held_dir: 1.0,
                r_slow_m_s2: 0.0,
                r_transient_m_s2: 0.0,
            },
            400,
        );
        assert!(clean.turn_conf > 0.95);

        let rough = run_turn_ticks(
            &mut st,
            &cfg,
            TurnInput {
                dt_s: 0.002,
                mode_enabled: true,
                protection_active: false,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                gyro_rad_s: [0.0, 0.0, 1.5],
                roll_rad: 0.25,
                wheelslip: false,
                v_board_m_s: 4.0,
                held_dir: 1.0,
                r_slow_m_s2: 0.0,
                r_transient_m_s2: 4.5,
            },
            200,
        );
        assert!(rough.turn_conf < 0.35);
        assert!(rough.theta_turn_deg < clean.theta_turn_deg * 0.5);
    }

    #[test]
    fn reverse_climb_and_descent_select_matching_turn_attenuation() {
        let cfg = TrailConfigV1 {
            turn_k_deg_per_g: 2.0,
            turn_atten_up: 0.8,
            turn_atten_down: 0.1,
            ..TrailConfigV1::DEFAULT
        };
        let steady_turn = |r_slow_m_s2: f32| {
            let mut st = TrailTurnState::new();
            run_turn_ticks(
                &mut st,
                &cfg,
                TurnInput {
                    dt_s: 0.002,
                    mode_enabled: true,
                    protection_active: false,
                    quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                    gyro_rad_s: [0.0, 0.0, 1.5],
                    roll_rad: 0.25,
                    wheelslip: false,
                    v_board_m_s: -4.0,
                    held_dir: -1.0,
                    r_slow_m_s2,
                    r_transient_m_s2: 0.0,
                },
                500,
            )
            .theta_turn_deg
        };

        // In reverse, `r_slow < 0` is uphill (attenuated more by `turn_atten_up = 0.8`),
        // and `r_slow > 0` is downhill (attenuated less by `turn_atten_down = 0.1`).
        let rev_climb = steady_turn(-2.5);
        let rev_descent = steady_turn(2.5);
        assert!(rev_climb < 0.0);
        assert!(rev_descent < 0.0);
        assert!(rev_climb.abs() < rev_descent.abs() * 0.6);
    }

    #[test]
    fn straight_line_micro_weave_deadbanded_and_sustained_carve_preserved() {
        let cfg = TrailConfigV1::DEFAULT;
        let mut straight = TrailTurnState::new();
        let dt_s = 0.002;
        for tick in 0_u16..2000 {
            let t_s = f32::from(tick) * dt_s;
            let omega_z = 0.15 * (core::f32::consts::TAU * 1.2 * t_s).sin();
            let out = straight.step(
                &cfg,
                TurnInput {
                    dt_s,
                    mode_enabled: true,
                    protection_active: false,
                    quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                    gyro_rad_s: [0.0, 0.0, omega_z],
                    roll_rad: 0.0,
                    wheelslip: false,
                    v_board_m_s: 4.7,
                    held_dir: 1.0,
                    r_slow_m_s2: 0.0,
                    r_transient_m_s2: 0.0,
                },
            );
            assert_f32_eq!(out.theta_turn_deg, 0.0);
            assert_f32_eq!(out.ff_derate, 0.0);
        }

        // Sustained real carve (v = 4.0 m/s, omega_z = 0.8 rad/s -> a_lat ~ 0.33 g) lifts cleanly
        // in forward travel and produces symmetric negative tilt in reverse.
        let mut fwd = TrailTurnState::new();
        let fwd_out = run_turn_ticks(
            &mut fwd,
            &cfg,
            TurnInput {
                dt_s,
                mode_enabled: true,
                protection_active: false,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                gyro_rad_s: [0.0, 0.0, 0.8],
                roll_rad: 0.3,
                wheelslip: false,
                v_board_m_s: 4.0,
                held_dir: 1.0,
                r_slow_m_s2: 0.0,
                r_transient_m_s2: 0.0,
            },
            600,
        );
        assert!(fwd_out.a_lat_g > 0.30);
        assert!(fwd_out.theta_turn_deg > 0.0);
        assert!(fwd_out.ff_derate > 0.0);

        let mut rev = TrailTurnState::new();
        let rev_out = run_turn_ticks(
            &mut rev,
            &cfg,
            TurnInput {
                dt_s,
                mode_enabled: true,
                protection_active: false,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                gyro_rad_s: [0.0, 0.0, 0.8],
                roll_rad: 0.3,
                wheelslip: false,
                v_board_m_s: -4.0,
                held_dir: -1.0,
                r_slow_m_s2: 0.0,
                r_transient_m_s2: 0.0,
            },
            600,
        );
        assert!(rev_out.theta_turn_deg < 0.0);
        assert!((rev_out.theta_turn_deg + fwd_out.theta_turn_deg).abs() < 1.0e-3);
        assert!((rev_out.ff_derate - fwd_out.ff_derate).abs() < 1.0e-3);
    }
}
