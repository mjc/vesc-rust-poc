//! Symmetric, bounded, rate-limited longitudinal load setpoint compensation (`Trail Feel` Wave 2).

use crate::trail::{ObserverOutput, TrailConfigV1, VescSeconds};
use float_out_boy_protocol::trail_telemetry::{
    TRAIL_LIMIT_FIRST_TICK_MASKED, TRAIL_LIMIT_PROTECTION_RELEASE, TRAIL_LIMIT_SLEW_LIMITED,
    TRAIL_LIMIT_THETA_CLAMPED, TrailLimitMask,
};

/// Minimum travel-direction measured acceleration (`m/s^2`) that triggers active-launch
/// overshoot suppression when `a_free` has already crossed zero at brake onset.
///
/// During a rapid acceleration-to-braking transition, `a_free_board_m_s2` flips sign ahead of the
/// filtered `a_meas_board_m_s2`, leaving `d * a_meas > 0` for ~80 ms while `d * a_load < 0`.
/// Requiring `d * a_meas > 0.15 m/s^2` eliminates that brief nose-down twitch while preserving
/// steady downhill cruise (`a_meas ≈ 0 ± 0.10 m/s^2`) and downhill braking (`a_meas < 0`).
const LAUNCH_OVERSHOOT_ACCEL_THRESHOLD_M_S2: f32 = 0.15;

/// Per-tick inputs for [`TrailLoadSetpointState::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct SetpointInput {
    /// Control step interval (`> 0.0 s`).
    pub dt: VescSeconds,
    /// True when `TrailMode::TrailFeel` is configured and board eligibility passes.
    pub active_permitted: bool,
    /// True when any protective condition (wheelslip, pushback, duty limit, centering) owns the nose.
    pub protection_active: bool,
    /// Latest observer output snapshot.
    pub observer: ObserverOutput,
}

/// Output emitted by [`TrailLoadSetpointState::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct SetpointOutput {
    /// Bounded, rate-limited longitudinal pitch offset (`deg`, symmetric: `+` = nose up).
    pub theta_load_deg: f32,
    /// Raw unclamped pre-slew target (`deg`) before bounds/masking.
    pub target_deg: f32,
    /// Diagnostic `TRAIL_LIMIT_*` flags contributed by bounds, slew limiting, and protection masking.
    pub limit_flags: TrailLimitMask,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum SetpointFilterState {
    #[default]
    Inactive,
    Active {
        theta_load_deg: f32,
    },
}

/// Symmetric rate-limited `theta_load` setpoint filter.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailLoadSetpointState {
    state: SetpointFilterState,
}

impl TrailLoadSetpointState {
    /// Construct a zeroed setpoint filter.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: SetpointFilterState::Inactive,
        }
    }

    /// Immediately clear applied offset and activation state (used on engage/ineligible exit).
    pub fn reset(&mut self) {
        self.state = SetpointFilterState::Inactive;
    }

    /// Return the currently held offset in degrees.
    #[must_use]
    pub const fn theta_load_deg(&self) -> f32 {
        match self.state {
            SetpointFilterState::Inactive => 0.0,
            SetpointFilterState::Active { theta_load_deg } => theta_load_deg,
        }
    }

    /// Advance `theta_load` by one tick while enforcing deadband, bounds, slew, and protection masking.
    #[must_use]
    pub fn step(&mut self, config: &TrailConfigV1, input: SetpointInput) -> SetpointOutput {
        let dt_s = input.dt.as_seconds();
        let valid_dt = dt_s.is_finite() && dt_s > 0.0;
        if !valid_dt || !input.active_permitted {
            self.reset();
            return SetpointOutput::default();
        }

        let prev_theta = match self.state {
            SetpointFilterState::Inactive => {
                if input.protection_active {
                    // First-tick protection masking (`L1`): if protection is already present before any
                    // compensation has ramped in, hold output at 0.0 and tag `FIRST_TICK_MASKED`.
                    self.state = SetpointFilterState::Active {
                        theta_load_deg: 0.0,
                    };
                    return SetpointOutput {
                        theta_load_deg: 0.0,
                        target_deg: 0.0,
                        limit_flags: TRAIL_LIMIT_FIRST_TICK_MASKED | TRAIL_LIMIT_PROTECTION_RELEASE,
                    };
                }
                0.0
            }
            SetpointFilterState::Active { theta_load_deg } => theta_load_deg,
        };

        let mut limit_flags = TrailLimitMask::EMPTY;

        // Compute raw symmetric load target if observer is valid and no protection is active.
        let releasing = input.protection_active || !input.observer.valid;
        let target = if releasing {
            if input.protection_active {
                limit_flags |= TRAIL_LIMIT_PROTECTION_RELEASE;
            }
            0.0
        } else {
            let d = input.observer.held_dir;
            // Suppress active-launch acceleration overshoot (inverted-pendulum leg extension where
            // the board accelerates faster than `a_free` in the travel direction) and the brief
            // brake-onset phase-lag window where `a_free` has crossed zero ahead of `a_meas`, while
            // preserving hard braking, downhill cruise/braking, and uphill/mat load (`d * a_load >= 0.0`).
            let a_load_raw = input.observer.a_load.as_meters_per_second_squared();
            let suppressing_launch_overshoot = d * a_load_raw < 0.0
                && (d * input.observer.a_free_board.as_meters_per_second_squared() > 0.0
                    || d * input.observer.a_meas_board.as_meters_per_second_squared()
                        > LAUNCH_OVERSHOOT_ACCEL_THRESHOLD_M_S2);
            let a_load = if suppressing_launch_overshoot {
                0.0
            } else {
                a_load_raw
            };
            let abs_load = a_load.abs();
            let a_eff = if abs_load <= config.load_deadband_m_s2 {
                0.0
            } else {
                (abs_load - config.load_deadband_m_s2).copysign(a_load)
            };
            let raw = input.observer.s_v
                * (config.load_gain_deg_per_m_s2 * a_eff
                    + config.load_velocity_damping_deg_per_m_s
                        * input.observer.v_board.as_meters_per_second());
            if raw.abs() > config.theta_load_max_deg {
                limit_flags |= TRAIL_LIMIT_THETA_CLAMPED;
            }
            raw.clamp(-config.theta_load_max_deg, config.theta_load_max_deg)
        };

        let rate = if releasing || prev_theta.abs() > config.theta_load_max_deg {
            config.theta_load_release_rate_deg_per_s
        } else {
            config.theta_load_rate_deg_per_s
        };
        let (next, slew_limited) =
            crate::trail::slew_towards_rate_flagged(prev_theta, target, rate, dt_s);
        if slew_limited {
            limit_flags |= TRAIL_LIMIT_SLEW_LIMITED;
        }
        self.state = SetpointFilterState::Active {
            theta_load_deg: next,
        };

        SetpointOutput {
            theta_load_deg: next,
            target_deg: target,
            limit_flags,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trail::{
        Acceleration, AngularVelocity, BoardSpeed, Current, DirectionalMotorCurrent,
        LongitudinalLoadObserver, ObserverInput, Speed, TorqueConstant, VehicleSpeed, WheelRadius,
    };

    fn test_config() -> TrailConfigV1 {
        TrailConfigV1 {
            load_gain_deg_per_m_s2: 1.0,
            load_velocity_damping_deg_per_m_s: 0.1,
            load_deadband_m_s2: 0.3,
            theta_load_max_deg: 2.5,
            theta_load_rate_deg_per_s: 10.0,
            theta_load_release_rate_deg_per_s: 20.0,
            ..TrailConfigV1::DEFAULT
        }
    }

    #[test]
    fn s1_theta_load_is_symmetric_clamped_and_slew_limited() {
        let cfg = test_config();
        let mut pos_state = TrailLoadSetpointState::new();
        let mut neg_state = TrailLoadSetpointState::new();
        let dt = VescSeconds::from_seconds(0.002);

        // First step with 5.0 m/s^2 triggers both magnitude clamp (> 2.5 deg) and slew limit (10*0.002 = 0.02 deg).
        let pos = pos_state.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: ObserverOutput {
                    valid: true,
                    a_load: Acceleration::from_meters_per_second_squared(5.0),
                    v_board: BoardSpeed::from_meters_per_second(4.0),
                    s_v: 1.0,
                    ..ObserverOutput::default()
                },
            },
        );
        let neg = neg_state.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: ObserverOutput {
                    valid: true,
                    a_load: Acceleration::from_meters_per_second_squared(-5.0),
                    v_board: BoardSpeed::from_meters_per_second(-4.0),
                    s_v: 1.0,
                    ..ObserverOutput::default()
                },
            },
        );

        assert_f32_eq!(pos.theta_load_deg, 0.02);
        assert_f32_eq!(neg.theta_load_deg, -0.02);
        assert!(pos.limit_flags.contains(TRAIL_LIMIT_THETA_CLAMPED));
        assert!(pos.limit_flags.contains(TRAIL_LIMIT_SLEW_LIMITED));

        // Converge to clamp limits cleanly and verify exact +/- symmetry.
        let mut last_pos = pos;
        let mut last_neg = neg;
        for _ in 0..200 {
            last_pos = pos_state.step(
                &cfg,
                SetpointInput {
                    dt,
                    active_permitted: true,
                    protection_active: false,
                    observer: ObserverOutput {
                        valid: true,
                        a_load: Acceleration::from_meters_per_second_squared(5.0),
                        v_board: BoardSpeed::from_meters_per_second(4.0),
                        s_v: 1.0,
                        ..ObserverOutput::default()
                    },
                },
            );
            last_neg = neg_state.step(
                &cfg,
                SetpointInput {
                    dt,
                    active_permitted: true,
                    protection_active: false,
                    observer: ObserverOutput {
                        valid: true,
                        a_load: Acceleration::from_meters_per_second_squared(-5.0),
                        v_board: BoardSpeed::from_meters_per_second(-4.0),
                        s_v: 1.0,
                        ..ObserverOutput::default()
                    },
                },
            );
        }
        assert_f32_eq!(last_pos.theta_load_deg, cfg.theta_load_max_deg);
        assert_f32_eq!(last_neg.theta_load_deg, -cfg.theta_load_max_deg);
    }

    #[test]
    fn c1_observer_and_setpoint_preserve_uphill_vs_downhill_polarity() {
        let cfg = TrailConfigV1 {
            wheel_radius_m: 0.133,
            mass_kg: 80.0,
            torque_constant_nm_per_a: 0.4,
            rolling_resistance_accel_m_s2: 0.2,
            aero_drag_coeff_n_per_mps2: 0.0,
            observer_tau_s: 0.12,
            min_speed_m_s: 0.5,
            ..test_config()
        };
        let dt = VescSeconds::from_seconds(0.002);
        let v = VehicleSpeed::new(Speed::from_meters_per_second(4.0));
        let torque_constant =
            TorqueConstant::try_new(cfg.torque_constant_nm_per_a).expect("valid torque constant");
        let wheel_radius = WheelRadius::try_new(cfg.wheel_radius_m).unwrap();
        let mut obs_up = LongitudinalLoadObserver::new();
        let mut sp_up = TrailLoadSetpointState::new();
        // Uphill cruise: positive current required to hold steady +4 m/s.
        let i_up = (cfg.mass_kg * (2.0 + cfg.rolling_resistance_accel_m_s2) * cfg.wheel_radius_m)
            / cfg.torque_constant_nm_per_a;
        let mut up_deg = 0.0_f32;
        for _ in 0..400 {
            let obs = obs_up.step(
                &cfg,
                ObserverInput {
                    dt,
                    eligible: true,
                    wheelslip: false,
                    v_vesc: v,
                    gyro_axle: AngularVelocity::ZERO,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_up)),
                    torque_constant,
                    wheel_radius,
                },
            );
            up_deg = sp_up
                .step(
                    &cfg,
                    SetpointInput {
                        dt,
                        active_permitted: true,
                        protection_active: false,
                        observer: obs,
                    },
                )
                .theta_load_deg;
        }
        assert!(up_deg > 1.0);

        let mut obs_down = LongitudinalLoadObserver::new();
        let mut sp_down = TrailLoadSetpointState::new();
        // Downhill cruise: braking current (-i_q) to hold steady +4 m/s.
        let i_down =
            (cfg.mass_kg * (-2.0 + cfg.rolling_resistance_accel_m_s2) * cfg.wheel_radius_m)
                / cfg.torque_constant_nm_per_a;
        let mut down_deg = 0.0_f32;
        for _ in 0..400 {
            let obs = obs_down.step(
                &cfg,
                ObserverInput {
                    dt,
                    eligible: true,
                    wheelslip: false,
                    v_vesc: v,
                    gyro_axle: AngularVelocity::ZERO,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_down)),
                    torque_constant,
                    wheel_radius,
                },
            );
            down_deg = sp_down
                .step(
                    &cfg,
                    SetpointInput {
                        dt,
                        active_permitted: true,
                        protection_active: false,
                        observer: obs,
                    },
                )
                .theta_load_deg;
        }
        assert!(down_deg < -1.0);
    }

    #[test]
    fn l1_first_tick_and_active_protection_mask_and_release_theta_load() {
        let cfg = test_config();
        let mut sp = TrailLoadSetpointState::new();
        let dt = VescSeconds::from_seconds(0.002);

        // First tick with protection active must emit 0.0 immediately and set FIRST_TICK_MASKED.
        let first_masked = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: true,
                observer: ObserverOutput {
                    valid: true,
                    a_load: Acceleration::from_meters_per_second_squared(3.0),
                    v_board: BoardSpeed::from_meters_per_second(4.0),
                    s_v: 1.0,
                    ..ObserverOutput::default()
                },
            },
        );
        assert_f32_eq!(first_masked.theta_load_deg, 0.0);
        assert!(
            first_masked
                .limit_flags
                .contains(TRAIL_LIMIT_FIRST_TICK_MASKED)
        );

        // Ramp up cleanly without protection.
        let mut prev = 0.0_f32;
        for _ in 0..50 {
            prev = sp
                .step(
                    &cfg,
                    SetpointInput {
                        dt,
                        active_permitted: true,
                        protection_active: false,
                        observer: ObserverOutput {
                            valid: true,
                            a_load: Acceleration::from_meters_per_second_squared(3.0),
                            v_board: BoardSpeed::from_meters_per_second(4.0),
                            s_v: 1.0,
                            ..ObserverOutput::default()
                        },
                    },
                )
                .theta_load_deg;
        }
        assert!(prev > 0.5);

        // When protection engages, output decays toward zero using release rate and sets PROTECTION_RELEASE.
        let release_step = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: true,
                observer: ObserverOutput {
                    valid: true,
                    a_load: Acceleration::from_meters_per_second_squared(3.0),
                    v_board: BoardSpeed::from_meters_per_second(4.0),
                    s_v: 1.0,
                    ..ObserverOutput::default()
                },
            },
        );
        assert!(release_step.theta_load_deg < prev);
        assert!(
            release_step
                .limit_flags
                .contains(TRAIL_LIMIT_PROTECTION_RELEASE)
        );
    }

    #[test]
    fn lowering_theta_load_max_deg_slews_instead_of_snapping() {
        let mut cfg = test_config();
        let mut sp = TrailLoadSetpointState::new();
        let dt = VescSeconds::from_seconds(0.002);
        let obs = ObserverOutput {
            valid: true,
            a_load: Acceleration::from_meters_per_second_squared(5.0),
            v_board: BoardSpeed::from_meters_per_second(4.0),
            s_v: 1.0,
            ..ObserverOutput::default()
        };
        let mut settled = 0.0_f32;
        for _ in 0..200 {
            settled = sp
                .step(
                    &cfg,
                    SetpointInput {
                        dt,
                        active_permitted: true,
                        protection_active: false,
                        observer: obs,
                    },
                )
                .theta_load_deg;
        }
        assert_f32_eq!(settled, 2.5);

        cfg.theta_load_max_deg = 0.5;
        let stepped = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: obs,
            },
        );
        // Release rate is 20 deg/s -> 0.04 deg step from 2.5 to 2.46 instead of snapping to 0.5.
        assert_f32_eq!(stepped.theta_load_deg, 2.46);
        assert!(stepped.limit_flags.contains(TRAIL_LIMIT_SLEW_LIMITED));
    }

    fn pintv_launch_test_config() -> TrailConfigV1 {
        TrailConfigV1 {
            mass_kg: 80.3,
            load_gain_deg_per_m_s2: 0.8,
            load_deadband_m_s2: 0.35,
            load_velocity_damping_deg_per_m_s: 0.0,
            ..TrailConfigV1::DEFAULT
        }
    }

    #[test]
    fn hard_forward_and_reverse_launch_overshoot_produce_zero_dip() {
        let cfg = pintv_launch_test_config();
        let dt_s = 0.002_f32;
        let dt = VescSeconds::from_seconds(dt_s);
        let tau_slow_s = 0.35_f32;
        let alpha_slow = 1.0 - vescpkg_rs::exp(-dt_s / tau_slow_s);

        for (held_dir, v_board, a_free, a_meas, a_load) in [
            (1.0_f32, 2.5_f32, 0.91_f32, 1.74_f32, -0.83_f32),
            (-1.0_f32, -2.5_f32, -0.91_f32, -1.74_f32, 0.83_f32),
        ] {
            let mut sp = TrailLoadSetpointState::new();
            let mut r_slow = 0.0_f32;
            // 0.4 s launch pulse (200 ticks at 500 Hz).
            for _ in 0..200 {
                r_slow += alpha_slow * (a_load - r_slow);
                let out = sp.step(
                    &cfg,
                    SetpointInput {
                        dt,
                        active_permitted: true,
                        protection_active: false,
                        observer: ObserverOutput {
                            valid: true,
                            v_board: BoardSpeed::from_meters_per_second(v_board),
                            a_meas_board: Acceleration::from_meters_per_second_squared(a_meas),
                            a_free_board: Acceleration::from_meters_per_second_squared(a_free),
                            a_load: Acceleration::from_meters_per_second_squared(a_load),
                            r_slow: Acceleration::from_meters_per_second_squared(r_slow),
                            r_transient: Acceleration::from_meters_per_second_squared(
                                a_load - r_slow,
                            ),
                            confidence: 1.0,
                            s_v: 1.0,
                            held_dir,
                            ..ObserverOutput::default()
                        },
                    },
                );
                assert_f32_eq!(out.target_deg, 0.0);
                assert_f32_eq!(out.theta_load_deg, 0.0);
            }
        }
    }

    #[test]
    fn braking_uphill_and_downhill_coasting_are_unchanged_by_launch_suppression() {
        let cfg = pintv_launch_test_config();
        let dt = VescSeconds::from_seconds(0.002);
        let cases = [
            // Hard forward braking: held_dir=+1, a_free=-2.47, a_meas=-4.67, a_load=+2.20
            (1.0_f32, 3.0_f32, -2.47_f32, -4.67_f32, 2.20_f32, 1.48_f32),
            // Hard reverse braking: held_dir=-1, a_free=+2.47, a_meas=+4.67, a_load=-2.20
            (-1.0_f32, -3.0_f32, 2.47_f32, 4.67_f32, -2.20_f32, -1.48_f32),
            // Sustained uphill / mat hit: held_dir=+1, a_free=+1.2, a_meas=+0.3, a_load=+0.9
            (1.0_f32, 3.0_f32, 1.2_f32, 0.3_f32, 0.9_f32, 0.44_f32),
            // Downhill coasting/braking: held_dir=+1, a_free=-1.0, a_meas=0.0, a_load=-1.0
            (1.0_f32, 3.0_f32, -1.0_f32, 0.0_f32, -1.0_f32, -0.52_f32),
        ];

        for (held_dir, v_board, a_free, a_meas, a_load, expected_target_deg) in cases {
            let mut sp = TrailLoadSetpointState::new();
            let mut baseline_sp = TrailLoadSetpointState::new();
            let obs = ObserverOutput {
                valid: true,
                v_board: BoardSpeed::from_meters_per_second(v_board),
                a_meas_board: Acceleration::from_meters_per_second_squared(a_meas),
                a_free_board: Acceleration::from_meters_per_second_squared(a_free),
                a_load: Acceleration::from_meters_per_second_squared(a_load),
                confidence: 1.0,
                s_v: 1.0,
                held_dir,
                ..ObserverOutput::default()
            };
            let baseline_obs = ObserverOutput {
                a_free_board: Acceleration::ZERO,
                held_dir: 0.0,
                ..obs
            };
            let mut last = SetpointOutput::default();
            for _ in 0..200 {
                last = sp.step(
                    &cfg,
                    SetpointInput {
                        dt,
                        active_permitted: true,
                        protection_active: false,
                        observer: obs,
                    },
                );
                let base = baseline_sp.step(
                    &cfg,
                    SetpointInput {
                        dt,
                        active_permitted: true,
                        protection_active: false,
                        observer: baseline_obs,
                    },
                );
                assert_eq!(last, base);
            }
            assert!((last.target_deg - expected_target_deg).abs() < 1.0e-5);
            assert!((last.theta_load_deg - expected_target_deg).abs() < 1.0e-5);
        }
    }

    #[test]
    fn brake_onset_phase_lag_is_suppressed_while_downhill_cruise_tilts_normally() {
        let cfg = pintv_launch_test_config();
        let dt = VescSeconds::from_seconds(0.002);

        // Forward and reverse brake-onset phase-lag: `a_free` has crossed zero while `a_meas`
        // still lags in the travel direction -> suppress nose-down twitch to 0.0 deg.
        for (held_dir, v_board, a_free, a_meas, a_load) in [
            (1.0_f32, 3.0_f32, -0.54_f32, 0.44_f32, -0.99_f32),
            (-1.0_f32, -3.0_f32, 0.54_f32, -0.44_f32, 0.99_f32),
        ] {
            let mut sp = TrailLoadSetpointState::new();
            // 80 ms phase-lag window (40 ticks at 500 Hz).
            for _ in 0..40 {
                let out = sp.step(
                    &cfg,
                    SetpointInput {
                        dt,
                        active_permitted: true,
                        protection_active: false,
                        observer: ObserverOutput {
                            valid: true,
                            v_board: BoardSpeed::from_meters_per_second(v_board),
                            a_meas_board: Acceleration::from_meters_per_second_squared(a_meas),
                            a_free_board: Acceleration::from_meters_per_second_squared(a_free),
                            a_load: Acceleration::from_meters_per_second_squared(a_load),
                            confidence: 1.0,
                            s_v: 1.0,
                            held_dir,
                            ..ObserverOutput::default()
                        },
                    },
                );
                assert_f32_eq!(out.target_deg, 0.0);
                assert_f32_eq!(out.theta_load_deg, 0.0);
            }
        }

        // Steady downhill cruise (a_free = -1.0, a_meas = +0.07 <= 0.15, a_load = -1.07)
        // and downhill braking (a_free = -1.5, a_meas = -0.5, a_load = -1.0) keep full downhill tilt.
        for (held_dir, v_board, a_free, a_meas, a_load, expected_target_deg) in [
            (1.0_f32, 3.0_f32, -1.0_f32, 0.07_f32, -1.07_f32, -0.576_f32),
            (1.0_f32, 3.0_f32, -1.5_f32, -0.5_f32, -1.0_f32, -0.52_f32),
        ] {
            let mut sp = TrailLoadSetpointState::new();
            let mut last = SetpointOutput::default();
            for _ in 0..200 {
                last = sp.step(
                    &cfg,
                    SetpointInput {
                        dt,
                        active_permitted: true,
                        protection_active: false,
                        observer: ObserverOutput {
                            valid: true,
                            v_board: BoardSpeed::from_meters_per_second(v_board),
                            a_meas_board: Acceleration::from_meters_per_second_squared(a_meas),
                            a_free_board: Acceleration::from_meters_per_second_squared(a_free),
                            a_load: Acceleration::from_meters_per_second_squared(a_load),
                            confidence: 1.0,
                            s_v: 1.0,
                            held_dir,
                            ..ObserverOutput::default()
                        },
                    },
                );
            }
            assert!((last.target_deg - expected_target_deg).abs() < 1.0e-5);
            assert!((last.theta_load_deg - expected_target_deg).abs() < 1.0e-5);
        }
    }
}
