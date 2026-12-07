//! Output-only board-frame SI longitudinal load observer (`Trail Feel` Wave 1a).
//!
//! Computes longitudinal terrain/drag acceleration `a_load` by comparing the
//! predicted flat-ground acceleration `a_free_board` from motor torque & drag
//! against the kinematics-corrected longitudinal acceleration `a_meas_board` of
//! `v = v_vesc - r_wheel * gyro_axle_rad_s` through matched first-order filters.

use crate::trail::{TrailConfigV1, WheelRadius};

/// Per-tick physical inputs supplied to [`LongitudinalLoadObserver::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ObserverInput {
    /// Measured tick period in seconds (`> 0.0`).
    pub dt_s: f32,
    /// True when mode is enabled, running upright, and outside excluded states.
    pub eligible: bool,
    /// True while traction-loss / wheelslip protection is active.
    pub wheelslip: bool,
    /// Signed longitudinal wheel speed from VESC (`m/s`, `+` = forward).
    pub v_vesc_m_s: f32,
    /// Board pitch-axis angular rate around wheel axle (`rad/s`).
    pub gyro_axle_rad_s: f32,
    /// Signed directional motor current (`A`, `+` = forward torque).
    pub i_q_meas_a: f32,
    /// Effective motor torque constant (`N*m/A`).
    pub motor_torque_constant_nm_per_a: f32,
    /// Validated effective loaded wheel radius (`0.05..=0.50 m`).
    pub wheel_radius: WheelRadius,
}

/// Slow low-pass time constant splitting sustained terrain `r_slow` from bump `r_transient` (`s`).
const OBSERVER_TAU_SLOW_S: f32 = 0.35;

/// Output snapshot produced by [`LongitudinalLoadObserver::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ObserverOutput {
    /// True when `a_load_m_s2` is primed, within valid kinematics, and unmasked.
    pub valid: bool,
    /// Gyro-compensated longitudinal board speed `v_vesc - r_wheel * gyro_axle` (`m/s`).
    pub v_board_m_s: f32,
    /// Uncompensated VESC wheel speed retained for telemetry rock-test comparison (`m/s`).
    pub r_raw_vesc_m_s: f32,
    /// Projected axle pitch rate (`rad/s`).
    pub gyro_axle_rad_s: f32,
    /// Filtered measured longitudinal acceleration (`m/s^2`).
    pub a_meas_board_m_s2: f32,
    /// Filtered flat-ground predicted free-rolling acceleration (`m/s^2`).
    pub a_free_board_m_s2: f32,
    /// Estimated longitudinal load acceleration `a_free - a_meas` (`m/s^2`, `+` = uphill when moving forward).
    pub a_load_m_s2: f32,
    /// Sustained terrain load channel (`tau_slow = 0.35 s`) separating hills from brief bumps (`m/s^2`).
    pub r_slow_m_s2: f32,
    /// High-pass transient bump/impact channel `a_load_m_s2 - r_slow_m_s2` (`m/s^2`).
    pub r_transient_m_s2: f32,
    /// Combined observer confidence weight (`s_v` attenuated smoothly to `0.0` on invalid/wheelslip).
    pub confidence: f32,
    /// Held speed confidence weight in `[0.0, 1.0]`.
    pub s_v: f32,
    /// Smoothly held travel direction factor in `[-1.0, 1.0]`.
    pub held_dir: f32,
    /// Exact validated propulsion gain `k_a` (`m/(s^2*A)`) used to compute `a_free_board_m_s2`
    /// on this tick, carried directly to the feedforward allocator so both stay lock-stepped.
    pub propulsion_gain: Option<crate::trail::PropulsionGain>,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum ObserverFilterState {
    #[default]
    Unprimed,
    Primed {
        wheel_radius: WheelRadius,
        v_prev_m_s: f32,
        a_meas_filt_m_s2: f32,
        a_free_filt_m_s2: f32,
        r_slow_m_s2: f32,
        confidence: f32,
    },
}

/// Stateful matched-filter longitudinal load observer.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct LongitudinalLoadObserver {
    filter: ObserverFilterState,
    s_v: f32,
    held_dir: f32,
}

impl LongitudinalLoadObserver {
    /// Construct a fresh unprimed observer.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            filter: ObserverFilterState::Unprimed,
            s_v: 0.0,
            held_dir: 0.0,
        }
    }

    /// Clear all filter and priming state (used on engage, mode transition, or fault exit).
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Advance the observer by one control tick and emit [`ObserverOutput`].
    ///
    /// Has zero actuation side effects.
    #[must_use]
    pub fn step(&mut self, config: &TrailConfigV1, input: ObserverInput) -> ObserverOutput {
        self.step_with_propulsion_gain(config, input, None)
    }

    /// Advance the observer by one control tick using an optional validated propulsion-gain override.
    ///
    /// When `propulsion_gain_override` is `None`, derives `k_a = K_t / (r_w * mass_kg)` directly.
    #[must_use]
    pub fn step_with_propulsion_gain(
        &mut self,
        config: &TrailConfigV1,
        input: ObserverInput,
        propulsion_gain_override: Option<crate::trail::PropulsionGain>,
    ) -> ObserverOutput {
        let valid_inputs = input.dt_s.is_finite()
            && input.dt_s > 0.0
            && input.v_vesc_m_s.is_finite()
            && input.gyro_axle_rad_s.is_finite()
            && input.i_q_meas_a.is_finite()
            && input.motor_torque_constant_nm_per_a.is_finite()
            && input.motor_torque_constant_nm_per_a > 0.0
            && config.mass_kg.is_finite()
            && config.mass_kg > 0.0
            && config.observer_tau_s.is_finite()
            && config.observer_tau_s > 0.0;

        if !valid_inputs || !input.eligible {
            self.reset();
            return ObserverOutput {
                r_raw_vesc_m_s: if input.v_vesc_m_s.is_finite() {
                    input.v_vesc_m_s
                } else {
                    0.0
                },
                gyro_axle_rad_s: if input.gyro_axle_rad_s.is_finite() {
                    input.gyro_axle_rad_s
                } else {
                    0.0
                },
                ..ObserverOutput::default()
            };
        }

        let wheel_radius_m = input.wheel_radius.as_meters();
        let v_board = input.v_vesc_m_s - wheel_radius_m * input.gyro_axle_rad_s;

        if input.wheelslip {
            // Freeze `s_v` and `held_dir`, and drop filter priming so post-slip
            // recovery re-primes `v_prev_m_s` cleanly without a derivative spike.
            self.filter = ObserverFilterState::Unprimed;
            return ObserverOutput {
                v_board_m_s: v_board,
                r_raw_vesc_m_s: input.v_vesc_m_s,
                gyro_axle_rad_s: input.gyro_axle_rad_s,
                s_v: self.s_v,
                held_dir: self.held_dir,
                ..ObserverOutput::default()
            };
        }

        let (s_v_now, dir_now) = smooth_speed_weight(v_board, config.min_speed_m_s, self.held_dir);
        self.s_v = s_v_now;
        self.held_dir = dir_now;

        if let ObserverFilterState::Primed { wheel_radius, .. } = self.filter
            && (wheel_radius_m - wheel_radius.as_meters()).abs() > 1.0e-6
        {
            // Re-prime derivative history when `wheel_radius` changes mid-ride so the
            // kinematic offset change `-delta_r * gyro_axle` does not look like physical accel.
            self.filter = ObserverFilterState::Unprimed;
        }

        match &mut self.filter {
            ObserverFilterState::Unprimed => {
                self.filter = ObserverFilterState::Primed {
                    wheel_radius: input.wheel_radius,
                    v_prev_m_s: v_board,
                    a_meas_filt_m_s2: 0.0,
                    a_free_filt_m_s2: 0.0,
                    r_slow_m_s2: 0.0,
                    confidence: 0.0,
                };
                ObserverOutput {
                    v_board_m_s: v_board,
                    r_raw_vesc_m_s: input.v_vesc_m_s,
                    gyro_axle_rad_s: input.gyro_axle_rad_s,
                    s_v: self.s_v,
                    held_dir: self.held_dir,
                    ..ObserverOutput::default()
                }
            }
            ObserverFilterState::Primed {
                wheel_radius: _,
                v_prev_m_s,
                a_meas_filt_m_s2,
                a_free_filt_m_s2,
                r_slow_m_s2,
                confidence,
            } => advance_primed_filter(
                config,
                input,
                propulsion_gain_override,
                v_board,
                self.s_v,
                self.held_dir,
                v_prev_m_s,
                a_meas_filt_m_s2,
                a_free_filt_m_s2,
                r_slow_m_s2,
                confidence,
            ),
        }
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "mutates ObserverFilterState::Primed fields in place without struct copies"
)]
fn advance_primed_filter(
    config: &TrailConfigV1,
    input: ObserverInput,
    propulsion_gain_override: Option<crate::trail::PropulsionGain>,
    v_board: f32,
    s_v: f32,
    held_dir: f32,
    v_prev_m_s: &mut f32,
    a_meas_filt_m_s2: &mut f32,
    a_free_filt_m_s2: &mut f32,
    r_slow_m_s2: &mut f32,
    confidence: &mut f32,
) -> ObserverOutput {
    // Exact ZOH exponential discretization shared identically across both channels
    // guarantees zero flat-ground acceleration transient step bias (`O4`) and
    // consistent behavior across tick rates (`O7`).
    let alpha = crate::trail::lpf_alpha(input.dt_s, config.observer_tau_s);

    let a_meas_raw = (v_board - *v_prev_m_s) / input.dt_s;
    *v_prev_m_s = v_board;

    let f_aero = config.aero_drag_coeff_n_per_mps2 * v_board * v_board.abs();
    let a_rr_term = config.rolling_resistance_accel_m_s2 * held_dir;
    let effective_gain = propulsion_gain_override.or_else(|| {
        crate::trail::PropulsionGain::try_new(
            input.motor_torque_constant_nm_per_a
                / (input.wheel_radius.as_meters() * config.mass_kg),
        )
    });
    let a_free_raw = if let Some(k_a) = effective_gain {
        k_a.as_m_s2_per_a() * input.i_q_meas_a - f_aero / config.mass_kg - a_rr_term
    } else {
        let f_drive = (input.motor_torque_constant_nm_per_a * input.i_q_meas_a)
            / input.wheel_radius.as_meters();
        (f_drive - f_aero) / config.mass_kg - a_rr_term
    };

    *a_meas_filt_m_s2 += alpha * (a_meas_raw - *a_meas_filt_m_s2);
    *a_free_filt_m_s2 += alpha * (a_free_raw - *a_free_filt_m_s2);

    let a_load = *a_free_filt_m_s2 - *a_meas_filt_m_s2;
    crate::trail::lpf_step(r_slow_m_s2, a_load, input.dt_s, OBSERVER_TAU_SLOW_S);
    let r_transient = a_load - *r_slow_m_s2;
    crate::trail::lpf_step(confidence, s_v, input.dt_s, 0.10);

    ObserverOutput {
        valid: true,
        v_board_m_s: v_board,
        r_raw_vesc_m_s: input.v_vesc_m_s,
        gyro_axle_rad_s: input.gyro_axle_rad_s,
        a_meas_board_m_s2: *a_meas_filt_m_s2,
        a_free_board_m_s2: *a_free_filt_m_s2,
        a_load_m_s2: a_load,
        r_slow_m_s2: *r_slow_m_s2,
        r_transient_m_s2: r_transient,
        confidence: *confidence,
        s_v,
        held_dir,
        propulsion_gain: effective_gain,
    }
}

fn smooth_speed_weight(v_board_m_s: f32, min_speed_m_s: f32, prev_dir: f32) -> (f32, f32) {
    if min_speed_m_s > 0.0 {
        let s_v = (v_board_m_s.abs() / min_speed_m_s).clamp(0.0, 1.0);
        let dir = (v_board_m_s / min_speed_m_s).clamp(-1.0, 1.0);
        (s_v, dir)
    } else if v_board_m_s.abs() >= 1.0e-3 {
        (1.0, v_board_m_s.signum())
    } else {
        (1.0, prev_dir)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_config() -> TrailConfigV1 {
        TrailConfigV1 {
            wheel_radius_m: 0.133,
            mass_kg: 80.0,
            torque_constant_nm_per_a: 0.40,
            rolling_resistance_accel_m_s2: 0.20,
            aero_drag_coeff_n_per_mps2: 0.0,
            observer_tau_s: 0.12,
            min_speed_m_s: 0.5,
            ..TrailConfigV1::DEFAULT
        }
    }

    fn current_for_accel_flat(cfg: &TrailConfigV1, accel_m_s2: f32, dir: f32) -> f32 {
        let force = cfg.mass_kg * (accel_m_s2 + cfg.rolling_resistance_accel_m_s2 * dir);
        let torque = force * cfg.wheel_radius_m;
        torque / cfg.torque_constant_nm_per_a
    }

    #[test]
    fn o1_reset_and_ineligible_stay_quiescent_and_invalid() {
        let cfg = test_config();
        let mut obs = LongitudinalLoadObserver::new();
        let out = obs.step(
            &cfg,
            ObserverInput {
                dt_s: 0.002,
                eligible: false,
                wheelslip: false,
                v_vesc_m_s: 5.0,
                gyro_axle_rad_s: 0.2,
                i_q_meas_a: 25.0,
                motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
            },
        );
        assert!(!out.valid);
        assert_f32_eq!(out.a_load_m_s2, 0.0);
        assert_f32_eq!(out.s_v, 0.0);
    }

    #[test]
    fn o2_reentry_at_speed_primes_v_prev_with_zero_spike() {
        let cfg = test_config();
        let mut obs = LongitudinalLoadObserver::new();
        let dt = 0.002;
        let v = 6.0;
        let i_q = current_for_accel_flat(&cfg, 0.0, 1.0);

        // First active tick at 6.0 m/s primes v_prev cleanly without computing an enormous (6-0)/0.002 spike.
        let prime_out = obs.step(
            &cfg,
            ObserverInput {
                dt_s: dt,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: v,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: i_q,
                motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
            },
        );
        assert!(!prime_out.valid);
        assert_f32_eq!(prime_out.a_load_m_s2, 0.0);

        // Second tick has valid output and zero residual load.
        let next_out = obs.step(
            &cfg,
            ObserverInput {
                dt_s: dt,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: v,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: i_q,
                motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
            },
        );
        assert!(next_out.valid);
        assert!(next_out.a_load_m_s2.abs() < 1.0e-5);
    }

    #[test]
    fn o3_wheelslip_masks_output_and_re_primes_cleanly_on_recovery() {
        let cfg = test_config();
        let mut obs = LongitudinalLoadObserver::new();
        let dt = 0.002;
        let mut v = 3.0;
        let i_cruise = current_for_accel_flat(&cfg, 0.0, 1.0);

        // Steady cruise first.
        for _ in 0..10 {
            let _ = obs.step(
                &cfg,
                ObserverInput {
                    dt_s: dt,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: v,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: i_cruise,
                    motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                    wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
                },
            );
        }

        // Brief wheelslip event jumps v_vesc sharply while s_v stays held.
        let slip_out = obs.step(
            &cfg,
            ObserverInput {
                dt_s: dt,
                eligible: true,
                wheelslip: true,
                v_vesc_m_s: 12.0,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: 40.0,
                motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
            },
        );
        assert!(!slip_out.valid);
        assert_f32_eq!(slip_out.a_load_m_s2, 0.0);
        assert_f32_eq!(slip_out.s_v, 1.0);

        // First post-slip tick re-primes v_prev at real ground speed v = 3.0 without spike from 12.0!
        v = 3.0;
        let recover_prime = obs.step(
            &cfg,
            ObserverInput {
                dt_s: dt,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: v,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: i_cruise,
                motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
            },
        );
        assert!(!recover_prime.valid);
        assert_f32_eq!(recover_prime.a_load_m_s2, 0.0);

        let recover_next = obs.step(
            &cfg,
            ObserverInput {
                dt_s: dt,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: v,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: i_cruise,
                motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
            },
        );
        assert!(recover_next.valid);
        assert!(recover_next.a_load_m_s2.abs() < 1.0e-5);
    }

    #[test]
    fn o4_flat_ground_step_acceleration_stays_invariant_at_zero_load() {
        let cfg = test_config();
        let mut obs = LongitudinalLoadObserver::new();
        let dt = 0.002;
        let mut v = 2.0;

        // Prime at v = 2.0.
        let _ = obs.step(
            &cfg,
            ObserverInput {
                dt_s: dt,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: v,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: current_for_accel_flat(&cfg, 0.0, 1.0),
                motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
            },
        );

        // Hard flat-ground step acceleration a = 3.0 m/s^2.
        let accel = 3.0;
        let i_step = current_for_accel_flat(&cfg, accel, 1.0);
        for _ in 0..250 {
            v += accel * dt;
            let out = obs.step(
                &cfg,
                ObserverInput {
                    dt_s: dt,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: v,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: i_step,
                    motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                    wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
                },
            );
            assert!(out.valid);
            assert!(
                out.a_load_m_s2.abs() < 1.0e-4,
                "expected zero flat-ground transient load, got {}",
                out.a_load_m_s2
            );
        }
    }

    #[test]
    fn o5_uphill_and_downhill_converge_to_signed_gravity_load() {
        let cfg = test_config();
        let dt = 0.002;
        let v = 4.0;

        // Uphill cruise opposing 1.8 m/s^2 grade resistance: motor supplies 1.8 + a_rr.
        let mut obs_up = LongitudinalLoadObserver::new();
        let grade = 1.8;
        let i_up = current_for_accel_flat(&cfg, grade, 1.0);
        let mut out_up = ObserverOutput::default();
        for _ in 0..500 {
            out_up = obs_up.step(
                &cfg,
                ObserverInput {
                    dt_s: dt,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: v,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: i_up,
                    motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                    wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
                },
            );
        }
        assert!((out_up.a_load_m_s2 - grade).abs() < 1.0e-3);

        // Downhill cruise braking against 1.8 m/s^2 gravity assist.
        let mut obs_down = LongitudinalLoadObserver::new();
        let i_down = current_for_accel_flat(&cfg, -grade, 1.0);
        let mut out_down = ObserverOutput::default();
        for _ in 0..500 {
            out_down = obs_down.step(
                &cfg,
                ObserverInput {
                    dt_s: dt,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: v,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: i_down,
                    motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                    wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
                },
            );
        }
        assert!((out_down.a_load_m_s2 + grade).abs() < 1.0e-3);
    }

    #[test]
    fn o6_zero_velocity_crossing_avoids_rolling_resistance_discontinuity() {
        let cfg = test_config();
        let mut obs = LongitudinalLoadObserver::new();
        let dt = 0.002;
        // Decelerate smoothly across v = 0 without external grade load: a_rr smoothly crosses 0.
        let mut v = 0.6;
        let a_const = -2.0;
        let _ = obs.step(
            &cfg,
            ObserverInput {
                dt_s: dt,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: v,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: 0.0,
                motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
            },
        );
        let mut prev_a_free: Option<f32> = None;
        for _ in 0..300 {
            v += a_const * dt;
            let smooth_dir = (v / cfg.min_speed_m_s).clamp(-1.0, 1.0);
            let i_q = current_for_accel_flat(&cfg, a_const, smooth_dir);
            let out = obs.step(
                &cfg,
                ObserverInput {
                    dt_s: dt,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: v,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: i_q,
                    motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                    wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
                },
            );
            assert!(out.a_load_m_s2.abs() < 1.0e-4);
            if let Some(prev) = prev_a_free {
                assert!((out.a_free_board_m_s2 - prev).abs() < 0.05);
            }
            prev_a_free = Some(out.a_free_board_m_s2);
        }
    }

    #[test]
    fn o7_sample_rate_invariance_matches_across_250hz_500hz_1000hz() {
        let cfg = test_config();
        let mut results = [0.0_f32; 3];
        for (slot, (dt_s, steps)) in results.iter_mut().zip([
            (0.004_f32, 60_usize),
            (0.002_f32, 120_usize),
            (0.001_f32, 240_usize),
        ]) {
            let mut obs = LongitudinalLoadObserver::new();
            let i_up = current_for_accel_flat(&cfg, 2.0, 1.0);
            let mut last = 0.0_f32;
            for _ in 0..=steps {
                last = obs
                    .step(
                        &cfg,
                        ObserverInput {
                            dt_s,
                            eligible: true,
                            wheelslip: false,
                            v_vesc_m_s: 4.0,
                            gyro_axle_rad_s: 0.0,
                            i_q_meas_a: i_up,
                            motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                            wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
                        },
                    )
                    .a_load_m_s2;
            }
            *slot = last;
        }
        assert!((results[0] - results[1]).abs() < 0.02);
        assert!((results[1] - results[2]).abs() < 0.02);
    }

    #[test]
    fn j1_stationary_board_rock_cancels_wheel_encoder_artifact() {
        let cfg = test_config();
        let mut obs = LongitudinalLoadObserver::new();
        let dt = 0.002;
        for step in 0..200 {
            let gyro = if step < 100 { 1.5 } else { -1.5 };
            // Stationary wheel on ground: stator pitches at `gyro` rad/s -> encoder sees `r * gyro`.
            let r_raw_vesc = cfg.wheel_radius_m * gyro;
            let out = obs.step(
                &cfg,
                ObserverInput {
                    dt_s: dt,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: r_raw_vesc,
                    gyro_axle_rad_s: gyro,
                    i_q_meas_a: 0.0,
                    motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
                    wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
                },
            );
            assert!(out.v_board_m_s.abs() < 1.0e-5);
            assert!(out.r_raw_vesc_m_s.abs() > 0.1);
            assert!(out.a_load_m_s2.abs() < 1.0e-4);
        }
    }

    #[test]
    fn changing_wheel_radius_mid_ride_reprimes_derivative_without_spike() {
        let mut cfg = test_config();
        cfg.wheel_radius_m = 0.13;
        let mut obs = LongitudinalLoadObserver::new();
        let mut inp = ObserverInput {
            dt_s: 0.002,
            eligible: true,
            wheelslip: false,
            v_vesc_m_s: 4.0,
            gyro_axle_rad_s: 2.0,
            i_q_meas_a: 0.0,
            motor_torque_constant_nm_per_a: cfg.torque_constant_nm_per_a,
            wheel_radius: WheelRadius::try_new(cfg.wheel_radius_m).unwrap(),
        };
        assert!(!obs.step(&cfg, inp).valid);
        assert!(obs.step(&cfg, inp).valid);

        cfg.wheel_radius_m = 0.20;
        inp.wheel_radius = WheelRadius::try_new(0.20).unwrap();
        let reprime_tick = obs.step(&cfg, inp);
        assert!(!reprime_tick.valid);
        let resumed = obs.step(&cfg, inp);
        assert!(resumed.valid);
        assert!(resumed.a_meas_board_m_s2.abs() < 1.0e-4);
    }
}
