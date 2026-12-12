//! Asymmetric C1, bounded, rate-limited longitudinal load setpoint compensation (`Trail Feel`).

use crate::trail::{
    Acceleration, Angle, AngularVelocity, BoardSpeed, ObserverOutput, Speed, TrailConfigV1,
    TravelDirection, VescSeconds,
};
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

/// Steep-climb quadratic ramp threshold in `m/s^2` (~8.8 deg grade).
const STEEP_CLIMB_THRESHOLD_M_S2: f32 = 1.5;

/// Lower speed bound (`m/s`) where high-speed load boost starts ramping in.
const SPEED_BOOST_LOW_M_S: f32 = 4.0;

/// Upper speed bound (`m/s`) where high-speed load boost reaches full weight.
const SPEED_BOOST_HIGH_M_S: f32 = 10.0;

/// Grade-reversal angle delta deadband (`deg`) before reversal boost begins ramping.
const GRADE_FLIP_DEADBAND_DEG: f32 = 0.5;

/// Grade-reversal angle delta span (`deg`) over which reversal boost saturates.
const GRADE_FLIP_SPAN_DEG: f32 = 1.5;

/// Absolute firmware slew-rate ceiling (`deg/s`) even under maximum Grade-Flip Boost.
const HARD_SLEW_CEIL_DEG_PER_S: f32 = 60.0;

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
    /// Bounded, rate-limited longitudinal pitch offset (symmetric: `+` = nose up).
    pub theta_load: Angle,
    /// Bounded, protection-masked pre-slew target before slew limiting.
    pub target: Angle,
    /// Diagnostic `TRAIL_LIMIT_*` flags contributed by bounds, slew limiting, and protection masking.
    pub limit_flags: TrailLimitMask,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum SetpointFilterState {
    #[default]
    Inactive,
    ProtectionMasked,
    Active {
        theta_load: Angle,
    },
}

/// Asymmetric rate-limited `theta_load` setpoint filter.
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

    /// Return the currently held offset.
    #[must_use]
    pub const fn theta_load(&self) -> Angle {
        match self.state {
            SetpointFilterState::Inactive | SetpointFilterState::ProtectionMasked => Angle::ZERO,
            SetpointFilterState::Active { theta_load } => theta_load,
        }
    }

    /// Advance `theta_load` by one tick while enforcing deadband, asymmetric shaping, bounds,
    /// slew rate, Grade-Flip Boost, and protection masking.
    #[must_use]
    pub fn step(&mut self, config: &TrailConfigV1, input: SetpointInput) -> SetpointOutput {
        let dt_s = input.dt.as_seconds();
        let valid_dt = dt_s.is_finite() && dt_s > 0.0;
        if !valid_dt {
            self.reset();
            return SetpointOutput::default();
        }
        if !input.active_permitted {
            let first_masked =
                input.protection_active && matches!(self.state, SetpointFilterState::Inactive);
            self.state = if input.protection_active {
                SetpointFilterState::ProtectionMasked
            } else {
                SetpointFilterState::Inactive
            };
            if input.protection_active {
                return SetpointOutput {
                    theta_load: Angle::ZERO,
                    target: Angle::ZERO,
                    limit_flags: (if first_masked {
                        TRAIL_LIMIT_FIRST_TICK_MASKED
                    } else {
                        TrailLimitMask::EMPTY
                    }) | TRAIL_LIMIT_PROTECTION_RELEASE,
                };
            }
            return SetpointOutput::default();
        }

        let prev_theta = match self.state {
            SetpointFilterState::Inactive => {
                if input.protection_active {
                    // First-tick protection masking (`L1`): if protection is already present before any
                    // compensation has ramped in, hold output at 0.0 and tag `FIRST_TICK_MASKED`.
                    self.state = SetpointFilterState::Active {
                        theta_load: Angle::ZERO,
                    };
                    return SetpointOutput {
                        theta_load: Angle::ZERO,
                        target: Angle::ZERO,
                        limit_flags: TRAIL_LIMIT_FIRST_TICK_MASKED | TRAIL_LIMIT_PROTECTION_RELEASE,
                    };
                }
                Angle::ZERO
            }
            SetpointFilterState::ProtectionMasked => Angle::ZERO,
            SetpointFilterState::Active { theta_load } => theta_load,
        };

        let mut limit_flags = TrailLimitMask::EMPTY;
        let dir = TravelDirection::from_held_dir(input.observer.held_dir);
        let max_up = config.theta_load_max_up_deg.max(0.0);
        let max_down = config.theta_load_max_down_deg.max(0.0);

        let releasing = input.protection_active || !input.observer.is_primed();
        let target = if releasing {
            if input.protection_active {
                limit_flags |= TRAIL_LIMIT_PROTECTION_RELEASE;
            }
            Angle::ZERO
        } else {
            let (raw_target, clamped) = compute_directional_target(config, dir, input.observer);
            if clamped {
                limit_flags |= TRAIL_LIMIT_THETA_CLAMPED;
            }
            raw_target
        };

        let prev_deg = prev_theta.as_degrees();
        let prev_travel = dir.sign() * prev_deg;
        let prev_outside_cap = prev_travel < -max_down || prev_travel > max_up;
        let rate = select_slew_rate(config, prev_theta, target, releasing, prev_outside_cap);

        let (next_deg, slew_limited) = crate::trail::slew_towards_rate_flagged(
            prev_deg,
            target.as_degrees(),
            rate.as_degrees_per_second(),
            dt_s,
        );
        if slew_limited {
            limit_flags |= TRAIL_LIMIT_SLEW_LIMITED;
        }
        let next = Angle::from_degrees(next_deg);
        self.state = SetpointFilterState::Active { theta_load: next };

        SetpointOutput {
            theta_load: next,
            target,
            limit_flags,
        }
    }
}

fn apply_deadband(value: f32, deadband: f32) -> f32 {
    let abs = value.abs();
    if !abs.is_finite() || abs <= deadband {
        0.0
    } else {
        (abs - deadband).copysign(value)
    }
}

fn speed_boost_multiplier(config: &TrailConfigV1, v_board: BoardSpeed) -> f32 {
    let v_abs: Speed = v_board.abs();
    let v_abs_m_s = v_abs.as_meters_per_second();
    let u_v = if v_abs_m_s.is_finite() {
        crate::trail::smoothstep_window(v_abs_m_s, SPEED_BOOST_LOW_M_S, SPEED_BOOST_HIGH_M_S)
    } else {
        0.0
    };
    (1.0 + config.load_speed_boost * u_v).max(0.0)
}

fn suppress_launch_overshoot(dir: TravelDirection, observer: ObserverOutput) -> Acceleration {
    // Suppress active-launch acceleration overshoot (inverted-pendulum leg extension where the
    // board accelerates faster than `a_free` in the travel direction) and the brief brake-onset
    // phase-lag window where `a_free` has crossed zero ahead of `a_meas`, while preserving hard
    // braking, downhill cruise/braking, and uphill/mat load (`d * a_load >= 0.0`).
    let a_load_travel = dir
        .project_accel(observer.a_load)
        .as_meters_per_second_squared();
    let a_free_travel = dir
        .project_accel(observer.a_free_board)
        .as_meters_per_second_squared();
    let a_meas_travel = dir
        .project_accel(observer.a_meas_board)
        .as_meters_per_second_squared();
    let suppressing = a_load_travel < 0.0
        && (a_free_travel > 0.0 || a_meas_travel > LAUNCH_OVERSHOOT_ACCEL_THRESHOLD_M_S2);
    if suppressing {
        Acceleration::ZERO
    } else {
        observer.a_load
    }
}

fn compute_directional_target(
    config: &TrailConfigV1,
    dir: TravelDirection,
    observer: ObserverOutput,
) -> (Angle, bool) {
    let d = dir.sign();
    let m_v = speed_boost_multiplier(config, observer.v_board);
    let delta = config.load_deadband_m_s2;

    let a_load = suppress_launch_overshoot(dir, observer);
    let a_eff = apply_deadband(a_load.as_meters_per_second_squared(), delta);
    let a_travel = dir
        .project_accel(Acceleration::from_meters_per_second_squared(a_eff))
        .as_meters_per_second_squared();

    let theta_load_base = if a_travel >= 0.0 {
        let excess = (a_travel - STEEP_CLIMB_THRESHOLD_M_S2).max(0.0);
        let a_shaped =
            a_travel + config.load_steep_ramp * (excess * excess / STEEP_CLIMB_THRESHOLD_M_S2);
        d * (config.load_gain_up_deg_per_m_s2 * m_v * a_shaped)
    } else {
        d * (config.load_gain_down_deg_per_m_s2 * a_travel)
    };

    // Transient bump lead applies to resisting impacts only (`d * r_transient > delta`).
    let r_t_travel = dir
        .project_accel(observer.r_transient)
        .as_meters_per_second_squared();
    let r_t_res = if r_t_travel.is_finite() {
        (r_t_travel - delta).max(0.0)
    } else {
        0.0
    };
    let theta_bump = d * (config.load_bump_gain_deg_per_m_s2 * m_v * r_t_res);

    let v_m_s = observer.v_board.as_meters_per_second();
    let v_term = if v_m_s.is_finite() {
        config.load_velocity_damping_deg_per_m_s * v_m_s
    } else {
        0.0
    };
    let s_v = if observer.s_v.is_finite() {
        observer.s_v
    } else {
        0.0
    };
    let raw = s_v * (theta_load_base + theta_bump + v_term);
    let theta_travel = d * raw;

    let max_up = config.theta_load_max_up_deg.max(0.0);
    let max_down = config.theta_load_max_down_deg.max(0.0);
    let was_clamped = theta_travel < -max_down || theta_travel > max_up;
    let clamped = theta_travel.clamp(-max_down, max_up);
    (dir.scale_angle(clamped), was_clamped)
}

fn select_slew_rate(
    config: &TrailConfigV1,
    prev_theta: Angle,
    target: Angle,
    releasing: bool,
    prev_outside_cap: bool,
) -> AngularVelocity {
    let prev_deg = prev_theta.as_degrees();
    let target_deg = target.as_degrees();
    let rate_deg_per_s = if releasing {
        config
            .theta_load_release_rate_deg_per_s
            .min(HARD_SLEW_CEIL_DEG_PER_S)
    } else if prev_deg * target_deg < 0.0 {
        let u_flip = ((target_deg - prev_deg).abs() - GRADE_FLIP_DEADBAND_DEG)
            .clamp(0.0, GRADE_FLIP_SPAN_DEG)
            / GRADE_FLIP_SPAN_DEG;
        let boost = 1.0 + u_flip * (config.theta_load_reversal_boost - 1.0);
        let base_rate = config
            .theta_load_rate_deg_per_s
            .max(config.theta_load_release_rate_deg_per_s);
        (base_rate * boost).min(HARD_SLEW_CEIL_DEG_PER_S)
    } else if target_deg.abs() <= prev_deg.abs() || prev_outside_cap {
        config
            .theta_load_release_rate_deg_per_s
            .min(HARD_SLEW_CEIL_DEG_PER_S)
    } else {
        config
            .theta_load_rate_deg_per_s
            .min(HARD_SLEW_CEIL_DEG_PER_S)
    };
    AngularVelocity::from_degrees_per_second(rate_deg_per_s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trail::{
        Current, DirectionalMotorCurrent, LongitudinalLoadObserver, ObserverInput, TorqueConstant,
        VehicleSpeed, WheelRadius,
    };

    fn test_config() -> TrailConfigV1 {
        TrailConfigV1 {
            load_gain_up_deg_per_m_s2: 1.0,
            load_gain_down_deg_per_m_s2: 1.0,
            load_velocity_damping_deg_per_m_s: 0.1,
            load_deadband_m_s2: 0.3,
            theta_load_max_up_deg: 2.5,
            theta_load_max_down_deg: 2.5,
            theta_load_rate_deg_per_s: 10.0,
            theta_load_release_rate_deg_per_s: 20.0,
            ..TrailConfigV1::DEFAULT
        }
    }

    fn make_obs(v_board: f32, a_load: f32, r_transient: f32, held_dir: f32) -> ObserverOutput {
        ObserverOutput {
            prime_state: crate::trail::ObserverPrimeState::Primed,
            v_board: BoardSpeed::from_meters_per_second(v_board),
            a_load: Acceleration::from_meters_per_second_squared(a_load),
            r_transient: Acceleration::from_meters_per_second_squared(r_transient),
            s_v: 1.0,
            confidence: 1.0,
            held_dir,
            ..ObserverOutput::default()
        }
    }

    #[test]
    fn s1_theta_load_is_symmetric_clamped_and_slew_limited() {
        let cfg = test_config();
        let mut pos_state = TrailLoadSetpointState::new();
        let mut neg_state = TrailLoadSetpointState::new();
        let dt = VescSeconds::from_seconds(0.002);

        let pos_in = SetpointInput {
            dt,
            active_permitted: true,
            protection_active: false,
            observer: make_obs(4.0, 5.0, 0.0, 1.0),
        };
        let neg_in = SetpointInput {
            dt,
            active_permitted: true,
            protection_active: false,
            observer: make_obs(-4.0, -5.0, 0.0, -1.0),
        };

        let pos = pos_state.step(&cfg, pos_in);
        let neg = neg_state.step(&cfg, neg_in);
        assert_f32_eq!(pos.theta_load.as_degrees(), 0.02);
        assert_f32_eq!(neg.theta_load.as_degrees(), -0.02);
        assert!(pos.limit_flags.contains(TRAIL_LIMIT_THETA_CLAMPED));
        assert!(pos.limit_flags.contains(TRAIL_LIMIT_SLEW_LIMITED));

        let mut last_pos = pos;
        let mut last_neg = neg;
        for _ in 0..200 {
            last_pos = pos_state.step(&cfg, pos_in);
            last_neg = neg_state.step(&cfg, neg_in);
        }
        assert_f32_eq!(last_pos.theta_load.as_degrees(), cfg.theta_load_max_up_deg);
        assert_f32_eq!(last_neg.theta_load.as_degrees(), -cfg.theta_load_max_up_deg);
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
                .theta_load
                .as_degrees();
        }
        assert!(up_deg > 1.0);

        let mut obs_down = LongitudinalLoadObserver::new();
        let mut sp_down = TrailLoadSetpointState::new();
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
                .theta_load
                .as_degrees();
        }
        assert!(down_deg < -1.0);
    }

    #[test]
    fn l1_first_tick_and_active_protection_mask_and_release_theta_load() {
        let cfg = TrailConfigV1 {
            theta_load_reversal_boost: 3.5,
            ..test_config()
        };
        let mut sp = TrailLoadSetpointState::new();
        let dt = VescSeconds::from_seconds(0.002);
        let obs = make_obs(4.0, 3.0, 0.0, 1.0);

        let first_masked = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: true,
                observer: obs,
            },
        );
        assert_f32_eq!(first_masked.theta_load.as_degrees(), 0.0);
        assert!(
            first_masked
                .limit_flags
                .contains(TRAIL_LIMIT_FIRST_TICK_MASKED)
        );
        let continued_mask = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: true,
                observer: obs,
            },
        );
        assert!(
            !continued_mask
                .limit_flags
                .contains(TRAIL_LIMIT_FIRST_TICK_MASKED),
            "FIRST_TICK_MASKED describes activation only"
        );
        assert!(
            continued_mask
                .limit_flags
                .contains(TRAIL_LIMIT_PROTECTION_RELEASE)
        );

        assert_inactive_protection_flags_once(&mut sp, &cfg, dt, obs);

        let mut prev = 0.0_f32;
        for _ in 0..50 {
            prev = sp
                .step(
                    &cfg,
                    SetpointInput {
                        dt,
                        active_permitted: true,
                        protection_active: false,
                        observer: obs,
                    },
                )
                .theta_load
                .as_degrees();
        }
        assert!(prev > 0.5);

        // Protection release uses unboosted release_rate_deg_per_s (20 deg/s -> 0.04 deg/tick).
        let release_step = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: true,
                observer: obs,
            },
        );
        assert_f32_eq!(release_step.theta_load.as_degrees(), prev - 0.04);
        assert!(
            release_step
                .limit_flags
                .contains(TRAIL_LIMIT_PROTECTION_RELEASE)
        );
    }

    fn assert_inactive_protection_flags_once(
        state: &mut TrailLoadSetpointState,
        config: &TrailConfigV1,
        dt: VescSeconds,
        observer: ObserverOutput,
    ) {
        state.reset();
        let mut step = || {
            state.step(
                config,
                SetpointInput {
                    dt,
                    active_permitted: false,
                    protection_active: true,
                    observer,
                },
            )
        };
        let first = step();
        let continued = step();
        assert!(first.limit_flags.contains(TRAIL_LIMIT_FIRST_TICK_MASKED));
        assert!(
            !continued
                .limit_flags
                .contains(TRAIL_LIMIT_FIRST_TICK_MASKED)
        );
    }

    #[test]
    fn lowering_theta_load_max_deg_slews_instead_of_snapping() {
        let mut cfg = test_config();
        let mut sp = TrailLoadSetpointState::new();
        let dt = VescSeconds::from_seconds(0.002);
        let obs = make_obs(4.0, 5.0, 0.0, 1.0);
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
                .theta_load
                .as_degrees();
        }
        assert_f32_eq!(settled, 2.5);

        cfg.theta_load_max_up_deg = 0.5;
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
        assert_f32_eq!(stepped.theta_load.as_degrees(), 2.46);
        assert!(stepped.limit_flags.contains(TRAIL_LIMIT_SLEW_LIMITED));
    }

    fn pintv_launch_test_config() -> TrailConfigV1 {
        TrailConfigV1 {
            mass_kg: 80.3,
            load_gain_up_deg_per_m_s2: 0.8,
            load_gain_down_deg_per_m_s2: 0.8,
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
            for _ in 0..200 {
                r_slow += alpha_slow * (a_load - r_slow);
                let out = sp.step(
                    &cfg,
                    SetpointInput {
                        dt,
                        active_permitted: true,
                        protection_active: false,
                        observer: ObserverOutput {
                            prime_state: crate::trail::ObserverPrimeState::Primed,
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
                assert_f32_eq!(out.target.as_degrees(), 0.0);
                assert_f32_eq!(out.theta_load.as_degrees(), 0.0);
            }
        }
    }

    #[test]
    fn braking_uphill_and_downhill_coasting_are_unchanged_by_launch_suppression() {
        let cfg = pintv_launch_test_config();
        let dt = VescSeconds::from_seconds(0.002);
        let cases = [
            (1.0_f32, 3.0_f32, -2.47_f32, -4.67_f32, 2.20_f32, 1.48_f32),
            (-1.0_f32, -3.0_f32, 2.47_f32, 4.67_f32, -2.20_f32, -1.48_f32),
            (1.0_f32, 3.0_f32, 1.2_f32, 0.3_f32, 0.9_f32, 0.44_f32),
            (1.0_f32, 3.0_f32, -1.0_f32, 0.0_f32, -1.0_f32, -0.52_f32),
        ];

        for (held_dir, v_board, a_free, a_meas, a_load, expected_target_deg) in cases {
            let mut sp = TrailLoadSetpointState::new();
            let mut baseline_sp = TrailLoadSetpointState::new();
            let obs = ObserverOutput {
                prime_state: crate::trail::ObserverPrimeState::Primed,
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
                a_meas_board: Acceleration::ZERO,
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
            assert_f32_eq!(last.target.as_degrees(), expected_target_deg);
            assert_f32_eq!(last.theta_load.as_degrees(), expected_target_deg);
        }
    }

    #[test]
    fn brake_onset_phase_lag_is_suppressed_while_downhill_cruise_tilts_normally() {
        let cfg = pintv_launch_test_config();
        let dt = VescSeconds::from_seconds(0.002);

        for (held_dir, v_board, a_free, a_meas, a_load) in [
            (1.0_f32, 3.0_f32, -0.54_f32, 0.44_f32, -0.99_f32),
            (-1.0_f32, -3.0_f32, 0.54_f32, -0.44_f32, 0.99_f32),
        ] {
            let mut sp = TrailLoadSetpointState::new();
            for _ in 0..40 {
                let out = sp.step(
                    &cfg,
                    SetpointInput {
                        dt,
                        active_permitted: true,
                        protection_active: false,
                        observer: ObserverOutput {
                            prime_state: crate::trail::ObserverPrimeState::Primed,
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
                assert_f32_eq!(out.target.as_degrees(), 0.0);
                assert_f32_eq!(out.theta_load.as_degrees(), 0.0);
            }
        }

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
                            prime_state: crate::trail::ObserverPrimeState::Primed,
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
            assert_f32_eq!(last.target.as_degrees(), expected_target_deg);
            assert_f32_eq!(last.theta_load.as_degrees(), expected_target_deg);
        }
    }

    #[test]
    fn asymmetric_gains_and_caps_mirror_in_reverse_and_cross_zero_cleanly() {
        let cfg = TrailConfigV1 {
            load_gain_up_deg_per_m_s2: 1.8,
            load_gain_down_deg_per_m_s2: 0.5,
            theta_load_max_up_deg: 6.0,
            theta_load_max_down_deg: 2.0,
            load_deadband_m_s2: 0.3,
            load_velocity_damping_deg_per_m_s: 0.0,
            ..TrailConfigV1::DEFAULT
        };
        let dt = VescSeconds::from_seconds(0.002);
        let mut sp_fwd = TrailLoadSetpointState::new();
        let mut sp_rev = TrailLoadSetpointState::new();

        // Uphill in forward (+a_load) vs reverse (-a_load): both use uphill gain & cap.
        let fwd_up = sp_fwd.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(3.0, 5.0, 0.0, 1.0),
            },
        );
        let rev_up = sp_rev.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(-3.0, -5.0, 0.0, -1.0),
            },
        );
        assert_f32_eq!(fwd_up.target.as_degrees(), 6.0);
        assert_f32_eq!(rev_up.target.as_degrees(), -6.0);
        assert!(fwd_up.limit_flags.contains(TRAIL_LIMIT_THETA_CLAMPED));

        // Downhill in forward (-a_load) vs reverse (+a_load): both use downhill gain & cap.
        let fwd_down = sp_fwd.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(3.0, -5.0, 0.0, 1.0),
            },
        );
        let rev_down = sp_rev.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(-3.0, 5.0, 0.0, -1.0),
            },
        );
        assert_f32_eq!(fwd_down.target.as_degrees(), -2.0);
        assert_f32_eq!(rev_down.target.as_degrees(), 2.0);

        // Zero-crossing continuity around deadband boundary.
        let zero = sp_fwd.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(3.0, 0.0, 0.0, 1.0),
            },
        );
        let tiny_up = sp_fwd.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(3.0, 0.31, 0.0, 1.0),
            },
        );
        let tiny_down = sp_fwd.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(3.0, -0.31, 0.0, 1.0),
            },
        );
        assert_f32_eq!(zero.target.as_degrees(), 0.0);
        assert!(tiny_up.target.as_degrees() > 0.0 && tiny_up.target.as_degrees() < 0.03);
        assert!(tiny_down.target.as_degrees() < 0.0 && tiny_down.target.as_degrees() > -0.02);
    }

    #[test]
    fn bump_punch_boosts_resisting_spikes_without_steady_double_count_or_flat_drift() {
        let cfg = TrailConfigV1 {
            load_gain_up_deg_per_m_s2: 1.0,
            load_bump_gain_deg_per_m_s2: 0.8,
            load_deadband_m_s2: 0.30,
            theta_load_max_up_deg: 8.0,
            load_velocity_damping_deg_per_m_s: 0.0,
            ..TrailConfigV1::DEFAULT
        };
        let dt = VescSeconds::from_seconds(0.002);
        let mut sp = TrailLoadSetpointState::new();

        // Resisting bump spike: r_transient = +1.8 m/s^2 -> (1.8 - 0.3) * 0.8 = +1.2 deg lead.
        let spike = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(3.0, 2.0, 1.8, 1.0),
            },
        );
        assert_f32_eq!(spike.target.as_degrees(), 1.7 + 1.2);

        // Steady-state hill (r_transient = 0): zero double-counting.
        let steady = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(3.0, 2.0, 0.0, 1.0),
            },
        );
        assert_f32_eq!(steady.target.as_degrees(), 1.7);

        // Unloading / drop transient (r_transient < 0): zero bump lead.
        let unloading = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(3.0, 0.0, -2.5, 1.0),
            },
        );
        assert_f32_eq!(unloading.target.as_degrees(), 0.0);

        // O4 flat-ground invariance: small noise <= deadband produces < 0.05 deg tilt.
        let mut flat_sp = TrailLoadSetpointState::new();
        for noise in [0.15_f32, -0.25, 0.30, -0.30] {
            let out = flat_sp.step(
                &cfg,
                SetpointInput {
                    dt,
                    active_permitted: true,
                    protection_active: false,
                    observer: make_obs(5.0, noise, noise, 1.0),
                },
            );
            assert!(out.theta_load.as_degrees().abs() < 0.05);
        }
    }

    #[test]
    fn steep_climb_ramp_and_speed_boost_amplify_uphill_only_and_stay_c1() {
        let cfg = TrailConfigV1 {
            load_gain_up_deg_per_m_s2: 1.0,
            load_gain_down_deg_per_m_s2: 1.0,
            load_deadband_m_s2: 0.3,
            load_speed_boost: 0.5,
            load_steep_ramp: 0.4,
            theta_load_max_up_deg: 12.0,
            theta_load_max_down_deg: 12.0,
            load_velocity_damping_deg_per_m_s: 0.0,
            ..TrailConfigV1::DEFAULT
        };
        let dt = VescSeconds::from_seconds(0.002);
        let mut sp = TrailLoadSetpointState::new();

        // Below 1.5 m/s^2 effective load and below 4 m/s: pure linear uphill.
        let low_slow = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(3.0, 1.3, 0.0, 1.0),
            },
        );
        assert_f32_eq!(low_slow.target.as_degrees(), 1.0);

        // C1 check around a_travel = 1.5 (a_load = 1.8): left and right slopes match.
        let below = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(3.0, 1.799, 0.0, 1.0),
            },
        );
        let at_knot = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(3.0, 1.800, 0.0, 1.0),
            },
        );
        let above = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(3.0, 1.801, 0.0, 1.0),
            },
        );
        assert_f32_eq!(at_knot.target.as_degrees(), 1.5);
        assert!(
            ((at_knot.target.as_degrees() - below.target.as_degrees())
                - (above.target.as_degrees() - at_knot.target.as_degrees()))
            .abs()
                < 1.0e-5
        );

        // Steep climb + high speed (10 m/s -> m_v = 1.5, a_travel = 3.0 -> excess = 1.5).
        let steep_fast = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(10.0, 3.3, 0.0, 1.0),
            },
        );
        // a_shaped = 3.0 + 0.4 * (1.5^2 / 1.5) = 3.6; 1.0 * 1.5 * 3.6 = 5.4 deg.
        assert_f32_eq!(steep_fast.target.as_degrees(), 5.4);

        // Downhill at 10 m/s is linear and never amplified by speed_boost or steep_ramp.
        let downhill_fast = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(10.0, -3.3, 0.0, 1.0),
            },
        );
        assert_f32_eq!(downhill_fast.target.as_degrees(), -3.0);
    }

    #[test]
    fn grade_flip_boost_accelerates_zero_crossings_and_respects_60_deg_per_s_ceiling() {
        let cfg = TrailConfigV1 {
            load_gain_up_deg_per_m_s2: 2.0,
            load_gain_down_deg_per_m_s2: 2.0,
            theta_load_max_up_deg: 6.0,
            theta_load_max_down_deg: 6.0,
            theta_load_rate_deg_per_s: 20.0,
            theta_load_release_rate_deg_per_s: 15.0,
            theta_load_reversal_boost: 3.5,
            load_deadband_m_s2: 0.0,
            load_velocity_damping_deg_per_m_s: 0.0,
            ..TrailConfigV1::DEFAULT
        };
        let dt = VescSeconds::from_seconds(0.002);
        let mut sp = TrailLoadSetpointState::new();

        // Prime to +2.0 deg uphill.
        for _ in 0..50 {
            let _ = sp.step(
                &cfg,
                SetpointInput {
                    dt,
                    active_permitted: true,
                    protection_active: false,
                    observer: make_obs(4.0, 1.0, 0.0, 1.0),
                },
            );
        }
        assert_f32_eq!(sp.theta_load().as_degrees(), 2.0);

        // Flip sharply to downhill (-4.0 deg target; delta = 6.0 -> u_flip = 1.0 -> 20 * 3.5 = 70 capped to 60 deg/s).
        let flipped = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: make_obs(4.0, -2.0, 0.0, 1.0),
            },
        );
        // 60 deg/s * 0.002 s = 0.12 deg step down from 2.0 to 1.88.
        assert_f32_eq!(flipped.theta_load.as_degrees(), 1.88);
        assert!(flipped.limit_flags.contains(TRAIL_LIMIT_SLEW_LIMITED));
    }

    #[test]
    fn lowering_downhill_cap_slews_back_at_release_rate() {
        let mut cfg = test_config();
        cfg.theta_load_max_down_deg = 2.5;
        let mut sp = TrailLoadSetpointState::new();
        let dt = VescSeconds::from_seconds(0.002);
        let obs = make_obs(4.0, -5.0, 0.0, 1.0);
        for _ in 0..200 {
            let _ = sp.step(
                &cfg,
                SetpointInput {
                    dt,
                    active_permitted: true,
                    protection_active: false,
                    observer: obs,
                },
            );
        }
        assert_f32_eq!(sp.theta_load().as_degrees(), -2.5);

        cfg.theta_load_max_down_deg = 0.5;
        let stepped = sp.step(
            &cfg,
            SetpointInput {
                dt,
                active_permitted: true,
                protection_active: false,
                observer: obs,
            },
        );
        assert_f32_eq!(stepped.theta_load.as_degrees(), -2.46);
        assert!(stepped.limit_flags.contains(TRAIL_LIMIT_SLEW_LIMITED));
    }
}
