//! Carve response from the heading rate of the horizontal forward projection.

use crate::trail::physics::{BoardSpeed, BodyGyroRadS, GRAVITY_M_S2, WorldYawRate, world_yaw_rate};
use crate::trail::{Acceleration, AccelerationG, Angle, TrailConfigV1, VescSeconds};
use vescpkg_rs::ImuQuaternion;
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

// For body forward X and world up u expressed in body axes, heading rate
// is u dot (X cross (gyro cross X)) divided by the horizontal length squared.
// Rotation about X alone cannot change heading, even on a slope.
fn horizontal_heading_rate(quat: ImuQuaternion, gyro: BodyGyroRadS) -> Option<(f32, f32)> {
    let unit = quat.normalized()?;
    let (w, x, y, z) = (
        unit.w().as_f32(),
        unit.x().as_f32(),
        unit.y().as_f32(),
        unit.z().as_f32(),
    );
    let uy = 2.0 * (w * x + y * z);
    let uz = 1.0 - 2.0 * (x * x + y * y);
    let norm_sq = uy * uy + uz * uz;
    if !gyro.is_finite() {
        return None;
    }
    if norm_sq < 0.0625 {
        return world_yaw_rate(unit, gyro).map(|rate| (rate.as_radians_per_second(), 0.25));
    }
    let [_, pitch, yaw] = gyro.as_array();
    Some(((pitch * uy + yaw * uz) / norm_sq, 1.0))
}

/// Single-tick input to [`TrailTurnState::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurnInput {
    /// Main-thread step period (`> 0.0 s`).
    pub dt: VescSeconds,
    /// True when `TrailMode::TrailFeel` is running upright in Normal mode without wheelslip.
    pub mode_enabled: bool,
    /// True when `Pushback*`, `Centering`, or `ReverseStop` is active (fades `theta_turn` to 0).
    pub protection_active: bool,
    /// Board orientation quaternion.
    pub quat: ImuQuaternion,
    /// Raw 3-axis body gyroscope in `rad/s`.
    pub gyro: BodyGyroRadS,
    /// Current filtered board roll angle.
    pub roll: Angle,
    /// True when wheelslip is active (decays `turn_conf` cleanly).
    pub wheelslip: bool,
    /// Kinematics-corrected board speed `v_board`.
    pub v_board: BoardSpeed,
    /// Held direction polarity (`+1.0` forward, `-1.0` reverse).
    pub held_dir: f32,
    /// Slow longitudinal load.
    pub r_slow: Acceleration,
    /// Transient longitudinal disturbance.
    pub r_transient: Acceleration,
}

/// Output from [`TrailTurnState::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TurnOutput {
    /// Filtered horizontal heading rate, in radians per second.
    pub heading_rate: WorldYawRate,
    /// Physically normalized lateral acceleration `|v * omega_z| / g` capped at `turn_c_max_g`.
    pub a_lat: AccelerationG,
    /// Turn confidence `[0.0, 1.0]` (attenuated by rough chatter or wheelslip).
    pub turn_conf: f32,
    /// Optional-feedforward derate fraction `[0.0, 0.75]` during hard carves.
    pub ff_derate: f32,
    /// Symmetric-left/right carve nose-up setpoint offset.
    pub theta_turn: Angle,
}

/// Stateful horizontal heading lateral acceleration carve compensator.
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

    /// Return the currently applied turn nose-up offset.
    #[cfg(test)]
    #[must_use]
    pub const fn current_theta_turn(&self) -> Angle {
        Angle::from_degrees(self.theta_turn_deg)
    }

    /// Advance horizontal heading carve estimation and emit `theta_turn` and `ff_derate`.
    #[must_use]
    pub fn step(&mut self, config: &TrailConfigV1, input: TurnInput) -> TurnOutput {
        let dt_s = input.dt.as_seconds();
        let roll_rad = input.roll.as_radians();
        let Some((heading_rate, quality)) = horizontal_heading_rate(input.quat, input.gyro) else {
            self.reset();
            return TurnOutput::default();
        };
        let inputs_valid = dt_s > 0.0
            && crate::trail::all_finite(&[
                dt_s,
                roll_rad,
                input.v_board.as_meters_per_second(),
                input.held_dir,
            ]);

        if !input.mode_enabled || !inputs_valid {
            self.reset();
            return TurnOutput::default();
        }

        crate::trail::lpf_step(&mut self.omega_z_filt_rad_s, heading_rate, dt_s, TAU_YAW_S);

        let a_lat_m_s2 = (input.v_board.as_meters_per_second() * self.omega_z_filt_rad_s).abs();
        let c_max = config.turn_c_max_g.max(0.1);
        let c_yaw = (a_lat_m_s2 / GRAVITY_M_S2).clamp(0.0, c_max);
        let c_eff = (c_yaw - TURN_C_DEADBAND_G).max(0.0);

        // Compute soft-guarded `c_roll` strictly finite even approaching 90 deg roll;
        // rely on `c_yaw` primarily because centrifugal vector alignment washes out AHRS roll.
        let (roll_sin, roll_cos) = crate::balance::bounded_sin_cos(roll_rad);
        let _c_roll_guard = (roll_sin.abs() / roll_cos.abs().max(0.1)).min(c_max);

        let conf_target = if input.wheelslip {
            0.0
        } else {
            let rough_ratio = (input.r_transient.abs().as_meters_per_second_squared()
                / ROUGH_TRANSIENT_REF_M_S2)
                .max(0.0);
            quality / (1.0 + rough_ratio * rough_ratio)
        };
        let alpha_conf = crate::trail::lpf_alpha(dt_s, TAU_TURN_CONF_S);
        self.turn_conf =
            (self.turn_conf + alpha_conf * (conf_target - self.turn_conf)).clamp(0.0, 1.0);

        let v_abs = input.v_board.abs().as_meters_per_second();
        let speed_env = crate::trail::smoothstep_window(v_abs, V_TURN_MIN_M_S, V_TURN_LOW_M_S)
            * (1.0 - crate::trail::smoothstep_window(v_abs, V_TURN_HIGH_M_S, V_TURN_MAX_M_S));

        let dir = if input.held_dir >= 0.0 { 1.0 } else { -1.0 };
        let atten = if dir * input.r_slow.as_meters_per_second_squared() >= 0.0 {
            config.turn_atten_up
        } else {
            config.turn_atten_down
        };
        let slope_frac =
            (input.r_slow.abs().as_meters_per_second_squared() / R_TURN_REF_M_S2).clamp(0.0, 1.0);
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
        self.theta_turn_deg =
            crate::trail::slew_towards_rate(self.theta_turn_deg, theta_target, max_rate, dt_s);

        let ff_derate = (config.turn_ff_derate_gain.max(0.0) * c_eff * self.turn_conf)
            .clamp(0.0, FF_DERATE_MAX);

        TurnOutput {
            heading_rate: WorldYawRate::from_radians_per_second(self.omega_z_filt_rad_s),
            a_lat: AccelerationG::from_g(c_yaw),
            turn_conf: self.turn_conf,
            ff_derate,
            theta_turn: Angle::from_degrees(self.theta_turn_deg),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vescpkg_rs::{ImuQuaternionW, ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ};

    fn quat_wxyz(w: f32, x: f32, y: f32, z: f32) -> ImuQuaternion {
        ImuQuaternion::from_components(
            ImuQuaternionW::new(w),
            ImuQuaternionX::new(x),
            ImuQuaternionY::new(y),
            ImuQuaternionZ::new(z),
        )
    }

    #[test]
    fn inclined_heading_rejects_rock_and_degrades_near_vertical() {
        let q = quat_wxyz(0.866_025_4, 0.0, 0.5, 0.0);
        let (rate, quality) =
            horizontal_heading_rate(q, BodyGyroRadS::new([3.0, 0.0, 0.5])).unwrap();
        assert!((rate - 1.0).abs() < 1e-5 && quality > 0.99);
        let half = core::f32::consts::FRAC_1_SQRT_2;
        let (_, quality) = horizontal_heading_rate(
            quat_wxyz(half, 0.0, half, 0.0),
            BodyGyroRadS::new([1.0, 0.0, 0.0]),
        )
        .unwrap();
        assert!(quality < 0.5);
    }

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
        let dt = VescSeconds::from_seconds(0.002);

        let mut left = TrailTurnState::new();
        let left_out = run_turn_ticks(
            &mut left,
            &cfg,
            TurnInput {
                dt,
                mode_enabled: true,
                protection_active: false,
                quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                gyro: BodyGyroRadS::new([0.0, 0.0, yaw_120_dps]),
                roll: Angle::from_radians(0.35),
                wheelslip: false,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                held_dir: 1.0,
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::ZERO,
            },
            500,
        );

        let mut right = TrailTurnState::new();
        let right_out = run_turn_ticks(
            &mut right,
            &cfg,
            TurnInput {
                dt,
                mode_enabled: true,
                protection_active: false,
                quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                gyro: BodyGyroRadS::new([0.0, 0.0, -yaw_120_dps]),
                roll: Angle::from_radians(-0.35),
                wheelslip: false,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                held_dir: 1.0,
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::ZERO,
            },
            500,
        );

        assert!(left_out.theta_turn.as_degrees() > 1.5);
        assert!(
            (left_out.theta_turn.as_degrees() - right_out.theta_turn.as_degrees()).abs() < 1.0e-3,
            "left={} right={}",
            left_out.theta_turn.as_degrees(),
            right_out.theta_turn.as_degrees()
        );
        assert!(left_out.ff_derate > 0.1 && left_out.ff_derate <= 0.75);

        // Reverse travel flips sign symmetrically.
        let mut rev = TrailTurnState::new();
        let rev_out = run_turn_ticks(
            &mut rev,
            &cfg,
            TurnInput {
                dt,
                mode_enabled: true,
                protection_active: false,
                quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                gyro: BodyGyroRadS::new([0.0, 0.0, yaw_120_dps]),
                roll: Angle::from_radians(0.35),
                wheelslip: false,
                v_board: BoardSpeed::from_meters_per_second(-4.0),
                held_dir: -1.0,
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::ZERO,
            },
            500,
        );
        assert!(
            (rev_out.theta_turn.as_degrees() + left_out.theta_turn.as_degrees()).abs() < 1.0e-3
        );

        // Near-90 deg extreme roll remains finite and well-behaved.
        let extreme = left.step(
            &cfg,
            TurnInput {
                dt,
                mode_enabled: true,
                protection_active: false,
                quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                gyro: BodyGyroRadS::new([0.0, 0.0, yaw_120_dps]),
                roll: Angle::from_degrees(89.9),
                wheelslip: false,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                held_dir: 1.0,
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::ZERO,
            },
        );
        assert!(extreme.theta_turn.as_degrees().is_finite());
        assert!(extreme.ff_derate.is_finite());
    }

    #[test]
    fn t2_pure_roll_zero_speed_stay_zero_and_rough_chatter_attenuates_smoothly() {
        let cfg = TrailConfigV1::DEFAULT;
        let mut st = TrailTurnState::new();
        let dt = VescSeconds::from_seconds(0.002);

        // Pure roll rate (no world yaw) yields ~0 assist.
        let pure_roll = run_turn_ticks(
            &mut st,
            &cfg,
            TurnInput {
                dt,
                mode_enabled: true,
                protection_active: false,
                quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                gyro: BodyGyroRadS::new([1.8, 0.0, 0.0]),
                roll: Angle::from_radians(0.2),
                wheelslip: false,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                held_dir: 1.0,
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::ZERO,
            },
            300,
        );
        assert_f32_eq!(pure_roll.theta_turn.as_degrees(), 0.0);

        // Establish steady turn assist, then introduce a rough chatter transient -> smooth decay.
        let clean = run_turn_ticks(
            &mut st,
            &cfg,
            TurnInput {
                dt,
                mode_enabled: true,
                protection_active: false,
                quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                gyro: BodyGyroRadS::new([0.0, 0.0, 1.5]),
                roll: Angle::from_radians(0.25),
                wheelslip: false,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                held_dir: 1.0,
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::ZERO,
            },
            400,
        );
        assert!(clean.turn_conf > 0.95);

        let rough = run_turn_ticks(
            &mut st,
            &cfg,
            TurnInput {
                dt,
                mode_enabled: true,
                protection_active: false,
                quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                gyro: BodyGyroRadS::new([0.0, 0.0, 1.5]),
                roll: Angle::from_radians(0.25),
                wheelslip: false,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                held_dir: 1.0,
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::from_meters_per_second_squared(4.5),
            },
            200,
        );
        assert!(rough.turn_conf < 0.35);
        assert!(rough.theta_turn.as_degrees() < clean.theta_turn.as_degrees() * 0.5);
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
                    dt: VescSeconds::from_seconds(0.002),
                    mode_enabled: true,
                    protection_active: false,
                    quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                    gyro: BodyGyroRadS::new([0.0, 0.0, 1.5]),
                    roll: Angle::from_radians(0.25),
                    wheelslip: false,
                    v_board: BoardSpeed::from_meters_per_second(-4.0),
                    held_dir: -1.0,
                    r_slow: Acceleration::from_meters_per_second_squared(r_slow_m_s2),
                    r_transient: Acceleration::ZERO,
                },
                500,
            )
            .theta_turn
            .as_degrees()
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
        let dt = VescSeconds::from_seconds(dt_s);
        for tick in 0_u16..2000 {
            let t_s = f32::from(tick) * dt_s;
            let omega_z = 0.15 * (core::f32::consts::TAU * 1.2 * t_s).sin();
            let out = straight.step(
                &cfg,
                TurnInput {
                    dt,
                    mode_enabled: true,
                    protection_active: false,
                    quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                    gyro: BodyGyroRadS::new([0.0, 0.0, omega_z]),
                    roll: Angle::ZERO,
                    wheelslip: false,
                    v_board: BoardSpeed::from_meters_per_second(4.7),
                    held_dir: 1.0,
                    r_slow: Acceleration::ZERO,
                    r_transient: Acceleration::ZERO,
                },
            );
            assert_f32_eq!(out.theta_turn.as_degrees(), 0.0);
            assert_f32_eq!(out.ff_derate, 0.0);
        }

        // Sustained real carve (v = 4.0 m/s, omega_z = 0.8 rad/s -> a_lat ~ 0.33 g) lifts cleanly
        // in forward travel and produces symmetric negative tilt in reverse.
        let mut fwd = TrailTurnState::new();
        let fwd_out = run_turn_ticks(
            &mut fwd,
            &cfg,
            TurnInput {
                dt,
                mode_enabled: true,
                protection_active: false,
                quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                gyro: BodyGyroRadS::new([0.0, 0.0, 0.8]),
                roll: Angle::from_radians(0.3),
                wheelslip: false,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                held_dir: 1.0,
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::ZERO,
            },
            600,
        );
        assert!(fwd_out.a_lat.as_g() > 0.30);
        assert!(fwd_out.theta_turn.as_degrees() > 0.0);
        assert!(fwd_out.ff_derate > 0.0);

        let mut rev = TrailTurnState::new();
        let rev_out = run_turn_ticks(
            &mut rev,
            &cfg,
            TurnInput {
                dt,
                mode_enabled: true,
                protection_active: false,
                quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                gyro: BodyGyroRadS::new([0.0, 0.0, 0.8]),
                roll: Angle::from_radians(0.3),
                wheelslip: false,
                v_board: BoardSpeed::from_meters_per_second(-4.0),
                held_dir: -1.0,
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::ZERO,
            },
            600,
        );
        assert!(rev_out.theta_turn.as_degrees() < 0.0);
        assert!((rev_out.theta_turn.as_degrees() + fwd_out.theta_turn.as_degrees()).abs() < 1.0e-3);
        assert!((rev_out.ff_derate - fwd_out.ff_derate).abs() < 1.0e-3);
    }
}
