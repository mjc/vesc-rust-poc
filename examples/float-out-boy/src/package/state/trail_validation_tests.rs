//! End-to-end validation matrix (`O1`–`O7`, `S1`–`S2`, `F1`–`F2`, `B1`, `T1`–`T2`, `G1`, `C1`–`C2`, `L1`),
//! two-rate 500 Hz / 620 Hz interleaved host tests, and a deterministic 1-DOF closed-loop plant.
//!
//! # Closed-Loop Plant Scope Limitation
//! The lightweight 1-DOF board plant in this module models longitudinal translation,
//! calibrated gravity grade, viscous/aero/rolling losses, motor torque->current dynamics,
//! and rigid pitch response. It does not model rider center-of-mass pendulum lag
//! (3–6x transient hub inertia mismatch) or sustained centrifugal AHRS tilt washout;
//! companion Phase 1 shadow CSV rides remain necessary before enabling `TrailMode::TrailFeel` by default.

use super::*;
use crate::package::test_support::sample_all_data_payloads_with_ride_state;
use crate::package::threads::tick_float_out_boy_main_thread_with;
use crate::protocol::{FloatOutBoyDarkRideState, FloatOutBoyFootpadSample};
use crate::trail::{
    AllocatorInput, BrakeInput, FeedforwardPermission, GainScheduleInput, HardwareHeadroomInput,
    LongitudinalLoadObserver, ObserverInput, ObserverOutput, SetpointInput, TrailBrakeState,
    TrailConfigV1, TrailCurrentAllocator, TrailGainScheduler, TrailLoadSetpointState, TrailMode,
    TrailTurnState, TurnInput, clamp_post_ema_motor_current, load_persisted_trail_config,
    store_persisted_trail_config,
};
use vescpkg_rs::prelude::*;

const GRAVITY_M_S2: f32 = 9.806_65;
const PLANT_MASS_KG: f32 = 85.0;
const PLANT_WHEEL_R_M: f32 = 0.133;
const PLANT_KT_NM_PER_A: f32 = 0.45;
const PLANT_AERO_C: f32 = 0.28;
const PLANT_RR_A: f32 = 0.18;
const PLANT_K_A: f32 = PLANT_KT_NM_PER_A / (PLANT_WHEEL_R_M * PLANT_MASS_KG);

fn calibrated_trail_config(mode: TrailMode) -> TrailConfigV1 {
    TrailConfigV1 {
        mode,
        shadow_eval: false,
        gains_enable: true,
        wheel_radius_m: PLANT_WHEEL_R_M,
        mass_kg: PLANT_MASS_KG,
        torque_constant_nm_per_a: PLANT_KT_NM_PER_A,
        rolling_resistance_accel_m_s2: PLANT_RR_A,
        aero_drag_coeff_n_per_mps2: PLANT_AERO_C,
        observer_tau_s: 0.05,
        load_gain_deg_per_m_s2: 1.5,
        theta_load_max_deg: 5.0,
        ff_load_gain: 0.25,
        ff_hit_gain: 0.20,
        ff_slew_a_per_s: 400.0,
        ..TrailConfigV1::DEFAULT
    }
}

struct Plant1Dof {
    v_true_m_s: f32,
    v_pll_m_s: f32,
    pitch_deg: f32,
    pitch_rate_deg_s: f32,
}

impl Plant1Dof {
    const fn new(v0_m_s: f32) -> Self {
        Self {
            v_true_m_s: v0_m_s,
            v_pll_m_s: v0_m_s,
            pitch_deg: 0.0,
            pitch_rate_deg_s: 0.0,
        }
    }

    fn step_longitudinal(
        &mut self,
        i_motor_a: f32,
        grade_rad: f32,
        bump_load_m_s2: f32,
        tau_pll_s: f32,
        dt_s: f32,
    ) {
        let f_drive = (PLANT_KT_NM_PER_A * i_motor_a) / PLANT_WHEEL_R_M;
        let f_aero = PLANT_AERO_C * self.v_true_m_s * self.v_true_m_s.abs();
        let dir = if self.v_true_m_s > 0.05 {
            1.0
        } else if self.v_true_m_s < -0.05 {
            -1.0
        } else {
            self.v_true_m_s / 0.05
        };
        let a_grav = GRAVITY_M_S2 * vescpkg_rs::sin(grade_rad);
        let a_true =
            (f_drive - f_aero) / PLANT_MASS_KG - PLANT_RR_A * dir - a_grav - bump_load_m_s2;
        self.v_true_m_s += a_true * dt_s;
        if tau_pll_s > 1.0e-5 {
            let alpha_pll = 1.0 - vescpkg_rs::exp(-dt_s / tau_pll_s);
            self.v_pll_m_s += alpha_pll * (self.v_true_m_s - self.v_pll_m_s);
        } else {
            self.v_pll_m_s = self.v_true_m_s;
        }
    }

    fn step_closed_loop_pitch(&mut self, i_motor_a: f32, rider_lean_deg: f32, dt_s: f32) {
        // Simple 1-DOF inverted pendulum around wheel contact patch with pitch damping.
        let alpha_deg_s2 = 22.0 * (self.pitch_deg - rider_lean_deg) - 2.4 * self.pitch_rate_deg_s
            + 3.5 * i_motor_a;
        self.pitch_rate_deg_s += alpha_deg_s2 * dt_s;
        self.pitch_deg += self.pitch_rate_deg_s * dt_s;
    }
}

#[test]
fn o1_flat_accel_step_is_invariant_across_rates_jitter_and_pll_lag() {
    let cfg = TrailConfigV1 {
        observer_tau_s: 0.12,
        ..calibrated_trail_config(TrailMode::ObserverOnly)
    };
    let schedules: &[&[f32]] = &[&[0.005], &[0.002], &[0.0016, 0.0024, 0.0019, 0.0021]];

    for dts in schedules {
        let mut plant = Plant1Dof::new(3.0);
        let mut obs = LongitudinalLoadObserver::new();
        let mut elapsed = 0.0_f32;
        let mut tick = 0_usize;
        let mut settled_last = 0.0_f32;
        let mut settled_valid = false;
        let mut valid_post_step_samples = 0_u32;
        let mut peak_transient_post_pll = 0.0_f32;

        while elapsed < 2.0 {
            let dt = dts[tick % dts.len()];
            tick = tick.saturating_add(1);
            elapsed += dt;
            let i_cmd = if elapsed < 0.25 { 0.0 } else { 25.0 };
            let prev_pll = plant.v_pll_m_s;
            plant.step_longitudinal(i_cmd, 0.0, 0.0, 0.015, dt);
            let out = obs.step(
                &cfg,
                ObserverInput {
                    dt_s: dt,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: prev_pll,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: i_cmd,
                    motor_torque_constant_nm_per_a: PLANT_KT_NM_PER_A,
                },
            );
            if elapsed > 0.45 && out.valid {
                valid_post_step_samples += 1;
                peak_transient_post_pll = peak_transient_post_pll.max(out.r_transient_m_s2.abs());
            }
            settled_last = out.r_slow_m_s2;
            settled_valid = out.valid;
        }
        assert!(
            valid_post_step_samples > 0 && settled_valid,
            "observer never became valid: valid_post_step_samples={valid_post_step_samples} settled_valid={settled_valid}"
        );
        assert!(
            peak_transient_post_pll < 0.15,
            "peak_transient={peak_transient_post_pll}"
        );
        assert!(settled_last.abs() < 0.05, "settled={settled_last}");
    }
}

#[test]
fn o2_o3_climb_descent_reverse_slope_and_slow_rise_time_match_physics() {
    let cfg = calibrated_trail_config(TrailMode::ObserverOnly);
    let grade_6 = 6.0_f32.to_radians();
    let expected_g_sin = GRAVITY_M_S2 * vescpkg_rs::sin(grade_6);
    let dt = 0.002_f32;

    // +6 deg climb forward, -6 deg descent forward, and +6 deg slope in reverse (-4 m/s).
    for (v0, grade, expected_load) in [
        (4.0_f32, grade_6, expected_g_sin),
        (4.0_f32, -grade_6, -expected_g_sin),
        (-4.0_f32, grade_6, expected_g_sin),
    ] {
        let mut plant = Plant1Dof::new(v0);
        let mut obs = LongitudinalLoadObserver::new();
        let i_cruise = ((GRAVITY_M_S2 * vescpkg_rs::sin(grade))
            + PLANT_RR_A * (if v0 >= 0.0 { 1.0 } else { -1.0 })
            + (PLANT_AERO_C * v0 * v0.abs()) / PLANT_MASS_KG)
            / PLANT_K_A;
        let mut last = ObserverOutput::default();
        for _ in 0..1200 {
            plant.step_longitudinal(i_cruise, grade, 0.0, 0.0, dt);
            last = obs.step(
                &cfg,
                ObserverInput {
                    dt_s: dt,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: plant.v_true_m_s,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: i_cruise,
                    motor_torque_constant_nm_per_a: PLANT_KT_NM_PER_A,
                },
            );
        }
        assert!(
            (last.r_slow_m_s2 - expected_load).abs() < 0.10,
            "v0={v0} grade={grade} got={} expected={expected_load}",
            last.r_slow_m_s2
        );
    }

    // Check cascaded tau_d = 0.05 s + tau_slow = 0.35 s step response at t = 0.35 s and 10-90% rise time.
    let mut obs = LongitudinalLoadObserver::new();
    let rr_and_aero = PLANT_RR_A + (PLANT_AERO_C * 4.0 * 4.0) / PLANT_MASS_KG;
    let i_flat = rr_and_aero / PLANT_K_A;
    let i_hill = (rr_and_aero + expected_g_sin) / PLANT_K_A;
    let mut r_at_tau_slow = 0.0_f32;
    let mut t_10 = None;
    let mut t_90 = None;
    for step_idx in 0_u16..1500 {
        let t = f32::from(step_idx) * dt;
        let i_in = if step_idx < 10 { i_flat } else { i_hill };
        let out = obs.step(
            &cfg,
            ObserverInput {
                dt_s: dt,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: 4.0,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: i_in,
                motor_torque_constant_nm_per_a: PLANT_KT_NM_PER_A,
            },
        );
        let t_step = t - 10.0 * dt;
        if (t_step - 0.35).abs() < 0.0011 {
            r_at_tau_slow = out.r_slow_m_s2 / expected_g_sin;
        }
        if t_10.is_none() && out.r_slow_m_s2 >= 0.10 * expected_g_sin {
            t_10 = Some(t_step);
        }
        if t_90.is_none() && out.r_slow_m_s2 >= 0.90 * expected_g_sin {
            t_90 = Some(t_step);
        }
    }
    assert!(
        (r_at_tau_slow - 0.571).abs() < 0.06,
        "at tau_slow frac={r_at_tau_slow}"
    );
    let rise = t_90.unwrap_or(0.0) - t_10.unwrap_or(0.0);
    assert!(
        (rise - 2.2 * 0.35).abs() <= 0.25 * (2.2 * 0.35),
        "rise_time={rise}"
    );
}

#[test]
fn o4_bump_impulse_and_bidirectional_nose_rock_decoupling() {
    let cfg = calibrated_trail_config(TrailMode::ObserverOnly);
    let mut obs = LongitudinalLoadObserver::new();
    let dt = 0.002_f32;

    // Pure bidirectional fixed-wheel nose rock (+-50 rad/s^2): v_board == 0, zero grade leakage.
    let mut gyro = 0.0_f32;
    let mut max_rock_grade_deg = 0.0_f32;
    for step_idx in 0_u16..400 {
        let alpha_pitch = if (step_idx / 25) % 2 == 0 {
            50.0
        } else {
            -50.0
        };
        gyro += alpha_pitch * dt;
        let out = obs.step(
            &cfg,
            ObserverInput {
                dt_s: dt,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: PLANT_WHEEL_R_M * gyro,
                gyro_axle_rad_s: gyro,
                i_q_meas_a: 0.0,
                motor_torque_constant_nm_per_a: PLANT_KT_NM_PER_A,
            },
        );
        max_rock_grade_deg =
            max_rock_grade_deg.max((out.r_slow_m_s2 / GRAVITY_M_S2).to_degrees().abs());
    }
    assert!(
        max_rock_grade_deg < 0.2,
        "rock_grade_eq={max_rock_grade_deg}"
    );

    // Short sharp bump impulse (40 ms, 2.0 m/s^2) excites r_transient while |grade_eq| < 1.5 deg.
    let mut obs_bump = LongitudinalLoadObserver::new();
    let mut peak_transient = 0.0_f32;
    let mut peak_grade_eq_deg = 0.0_f32;
    for step_idx in 0_u16..400 {
        let t = f32::from(step_idx) * dt;
        let bump = if (0.20..0.24).contains(&t) { 2.0 } else { 0.0 };
        let out = obs_bump.step(
            &cfg,
            ObserverInput {
                dt_s: dt,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: 0.0,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: bump / PLANT_K_A,
                motor_torque_constant_nm_per_a: PLANT_KT_NM_PER_A,
            },
        );
        peak_transient = peak_transient.max(out.r_transient_m_s2.abs());
        peak_grade_eq_deg =
            peak_grade_eq_deg.max((out.r_slow_m_s2 / GRAVITY_M_S2).to_degrees().abs());
    }
    assert!(peak_transient > 0.5, "peak_transient={peak_transient}");
    assert!(peak_grade_eq_deg < 1.5, "grade_eq={peak_grade_eq_deg}");
}

#[test]
fn o5_o6_unload_and_zero_crossing() {
    let cfg = calibrated_trail_config(TrailMode::TrailFeel);
    let dt = 0.002_f32;

    let mut alloc = TrailCurrentAllocator::new();
    let unload = alloc.step(
        &cfg,
        AllocatorInput {
            dt_s: dt,
            mode: FloatOutBoyMode::Normal,
            darkride: FloatOutBoyDarkRideState::Upright,
            ff_permitted: FeedforwardPermission::Allowed,
            i_fb_req_a: 6.0,
            observer: ObserverOutput {
                valid: true,
                v_board_m_s: 4.0,
                r_slow_m_s2: 0.0,
                r_transient_m_s2: -3.2,
                s_v: 1.0,
                confidence: 1.0,
                held_dir: 1.0,
                ..ObserverOutput::default()
            },
            k_a_m_s2_per_a: PLANT_K_A,
            ff_derate: 0.0,
            hw: HardwareHeadroomInput::default(),
        },
    );
    assert_f32_eq!(unload.i_hit_ff_req_a, 0.0);
    assert_f32_eq!(unload.i_ff_granted_a, 0.0);

    let grade_5 = 5.0_f32.to_radians();
    let g_sin_5 = GRAVITY_M_S2 * vescpkg_rs::sin(grade_5);
    let mut obs = LongitudinalLoadObserver::new();
    let mut plant = Plant1Dof::new(3.0);
    let mut peak_load_err = 0.0_f32;
    for step_idx in 0_u16..1500 {
        let i_cmd = if step_idx < 300 {
            g_sin_5 / PLANT_K_A
        } else {
            (g_sin_5 - 2.0) / PLANT_K_A
        };
        plant.step_longitudinal(i_cmd, grade_5, 0.0, 0.0, dt);
        let out = obs.step(
            &cfg,
            ObserverInput {
                dt_s: dt,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: plant.v_true_m_s,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: i_cmd,
                motor_torque_constant_nm_per_a: PLANT_KT_NM_PER_A,
            },
        );
        if out.valid {
            peak_load_err = peak_load_err.max(out.a_load_m_s2.abs());
        }
    }
    assert!(peak_load_err <= 1.5 * g_sin_5, "peak={peak_load_err}");
}

#[test]
fn o7_wheelslip_masks_observer_and_decays_optional_outputs() {
    let cfg = calibrated_trail_config(TrailMode::TrailFeel);
    let dt = 0.002_f32;
    let mut obs = LongitudinalLoadObserver::new();
    let mut sp = TrailLoadSetpointState::new();
    let mut brake = TrailBrakeState::new();
    let mut sp_val = 0.0_f32;
    for _ in 0..300 {
        let out = obs.step(
            &cfg,
            ObserverInput {
                dt_s: dt,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: 4.0,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: 40.0,
                motor_torque_constant_nm_per_a: PLANT_KT_NM_PER_A,
            },
        );
        sp_val = sp
            .step(
                &cfg,
                SetpointInput {
                    dt_s: dt,
                    active_permitted: true,
                    protection_active: false,
                    observer: out,
                },
            )
            .theta_load_deg;
    }
    assert!(sp_val > 0.5);
    let slipped = obs.step(
        &cfg,
        ObserverInput {
            dt_s: dt,
            eligible: true,
            wheelslip: true,
            v_vesc_m_s: 8.0,
            gyro_axle_rad_s: 0.0,
            i_q_meas_a: 20.0,
            motor_torque_constant_nm_per_a: PLANT_KT_NM_PER_A,
        },
    );
    assert!(!slipped.valid);
    assert_f32_eq!(slipped.confidence, 0.0);
    for _ in 0..400 {
        sp_val = sp
            .step(
                &cfg,
                SetpointInput {
                    dt_s: dt,
                    active_permitted: true,
                    protection_active: true,
                    observer: slipped,
                },
            )
            .theta_load_deg;
    }
    let brake_after = brake.step(
        &cfg,
        BrakeInput {
            dt_s: dt,
            mode_enabled: false,
            protection_active: true,
            s_v: 0.0,
            held_dir: 1.0,
            confidence: 0.0,
            r_slow_m_s2: 0.0,
            balance_pitch_deg: 2.0,
            setpoint_brake_free_deg: 0.0,
            i_fb_filtered_a: -25.0,
            kp_eff_a_per_deg: 12.0,
        },
    );
    assert_f32_eq!(sp_val, 0.0);
    assert_f32_eq!(brake_after.theta_brake_deg, 0.0);
}

#[test]
fn s1_safety_precedence_clears_optional_trail_terms_under_protections_and_reverse_stop() {
    let cfg = calibrated_trail_config(TrailMode::TrailFeel);
    for adj in [
        FloatOutBoySetpointAdjustment::PushbackDuty,
        FloatOutBoySetpointAdjustment::PushbackHighVoltage,
        FloatOutBoySetpointAdjustment::Centering,
        FloatOutBoySetpointAdjustment::ReverseStop,
    ] {
        assert_protection_clears_optional_terms(&cfg, adj);
    }
}

fn assert_protection_clears_optional_terms(
    cfg: &TrailConfigV1,
    adj: FloatOutBoySetpointAdjustment,
) {
    let dt = 0.002_f32;
    let mut sp = TrailLoadSetpointState::new();
    let mut brake = TrailBrakeState::new();
    let mut turn = TrailTurnState::new();
    let mut alloc = TrailCurrentAllocator::new();

    let r_warm = if adj == FloatOutBoySetpointAdjustment::ReverseStop {
        -2.0
    } else {
        2.0
    };
    let obs_warm = ObserverOutput {
        valid: true,
        v_board_m_s: 4.0,
        a_load_m_s2: r_warm,
        r_slow_m_s2: r_warm,
        r_transient_m_s2: 0.5,
        s_v: 1.0,
        confidence: 1.0,
        held_dir: 1.0,
        ..ObserverOutput::default()
    };
    for _ in 0..250 {
        let _ = step_optional_setpoints(cfg, &mut sp, &mut brake, &mut turn, obs_warm, true, false);
    }

    let alloc_prot = alloc.step(
        cfg,
        AllocatorInput {
            dt_s: dt,
            mode: FloatOutBoyMode::Normal,
            darkride: FloatOutBoyDarkRideState::Upright,
            ff_permitted: FeedforwardPermission::Suppressed,
            i_fb_req_a: 15.0,
            observer: obs_warm,
            k_a_m_s2_per_a: PLANT_K_A,
            ff_derate: 0.0,
            hw: HardwareHeadroomInput::default(),
        },
    );
    assert_f32_eq!(alloc_prot.i_ff_granted_a, 0.0);

    let mut ends = (1.0_f32, 1.0_f32, 1.0_f32);
    for _ in 0..400 {
        ends = step_optional_setpoints(
            cfg,
            &mut sp,
            &mut brake,
            &mut turn,
            obs_warm,
            adj != FloatOutBoySetpointAdjustment::ReverseStop,
            true,
        );
    }
    assert_f32_eq!(ends.0, 0.0);
    assert_f32_eq!(ends.1, 0.0);
    assert_f32_eq!(ends.2, 0.0);
}

fn step_optional_setpoints(
    cfg: &TrailConfigV1,
    sp: &mut TrailLoadSetpointState,
    brake: &mut TrailBrakeState,
    turn: &mut TrailTurnState,
    obs: ObserverOutput,
    active_permitted: bool,
    protection_active: bool,
) -> (f32, f32, f32) {
    let dt = 0.002_f32;
    let theta_load = sp
        .step(
            cfg,
            SetpointInput {
                dt_s: dt,
                active_permitted,
                protection_active,
                observer: obs,
            },
        )
        .theta_load_deg;
    let theta_brake = brake
        .step(
            cfg,
            BrakeInput {
                dt_s: dt,
                mode_enabled: true,
                protection_active,
                s_v: 1.0,
                held_dir: 1.0,
                confidence: 1.0,
                r_slow_m_s2: 0.0,
                balance_pitch_deg: 3.0,
                setpoint_brake_free_deg: theta_load,
                i_fb_filtered_a: -30.0,
                kp_eff_a_per_deg: 12.0,
            },
        )
        .theta_brake_deg;
    let theta_turn = turn
        .step(
            cfg,
            TurnInput {
                dt_s: dt,
                mode_enabled: true,
                protection_active,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                gyro_rad_s: [0.0, 0.0, 1.5],
                roll_rad: 0.25,
                wheelslip: false,
                v_board_m_s: 4.0,
                held_dir: 1.0,
                r_slow_m_s2: 0.0,
                r_transient_m_s2: 0.0,
            },
        )
        .theta_turn_deg;
    (theta_load, theta_brake, theta_turn)
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct TwoRateSnapshot {
    setpoints: crate::protocol::FloatOutBoyRealtimeRuntimeSetpoints,
    balance_loop: crate::balance::LoopState,
    commanded_current: MotorCurrent,
    theta_load: f32,
    theta_brake: f32,
    theta_turn: f32,
    allocator: crate::trail::AllocatorOutput,
    gains: crate::trail::GainScheduleOutput,
}

fn run_two_rate_scenario(mode: TrailMode, shadow_eval: bool) -> TwoRateSnapshot {
    let elapsed_imu = VescSeconds::from_seconds(1.0 / 620.0);
    let sample = vescpkg_rs::prelude::ImuReadSample::from_parts(
        vescpkg_rs::prelude::ImuAcceleration::from_axes(
            vescpkg_rs::prelude::ImuAccelerationX::new(AccelerationG::ZERO),
            vescpkg_rs::prelude::ImuAccelerationY::new(AccelerationG::ZERO),
            vescpkg_rs::prelude::ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        ),
        vescpkg_rs::prelude::ImuAngularRate::from_axes(
            vescpkg_rs::prelude::ImuAngularRateRoll::new(AngularVelocity::ZERO),
            vescpkg_rs::prelude::ImuAngularRatePitch::new(AngularVelocity::ZERO),
            vescpkg_rs::prelude::ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(
                90.0,
            )),
        ),
        vescpkg_rs::prelude::ImuMagneticField::from_axes(
            vescpkg_rs::prelude::ImuMagneticFieldX::new(MagneticFluxDensity::ZERO),
            vescpkg_rs::prelude::ImuMagneticFieldY::new(MagneticFluxDensity::ZERO),
            vescpkg_rs::prelude::ImuMagneticFieldZ::new(MagneticFluxDensity::ZERO),
        ),
        vescpkg_rs::prelude::ImuSamplePeriod::new(elapsed_imu),
    );
    let base_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let firmware = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_800.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(6.0)),
            TotalMotorCurrent::new(Current::from_amps(45.0)),
            InputCurrent::new(Current::from_amps(15.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.30)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(45.0)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    firmware.set_imu_ready(true);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let mut state = FloatOutBoyPackageState::from_persisted_config(base_payloads);
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    state.trail_config = TrailConfigV1 {
        mode,
        shadow_eval,
        gains_enable: true,
        ..calibrated_trail_config(mode)
    };
    let start_ticks = 20_000_u32;
    let mut main_count = 0_u32;
    let mut imu_count = 0_u32;
    let mut next_imu_scaled = u64::from(start_ticks) * 620 + 10_000;
    for step_idx in 0_u32..300 {
        let step_ticks = start_ticks + (step_idx + 1) * 20;
        let _ = tick_float_out_boy_main_thread_with(
            &mut state,
            &firmware.telemetry(),
            &firmware.imu(),
            &firmware.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(step_ticks),
        );
        main_count += 1;
        while next_imu_scaled <= u64::from(step_ticks) * 620 {
            let imu_tick = u32::try_from(next_imu_scaled / 620).unwrap_or(step_ticks);
            state.handle_imu_control_sample(
                sample,
                &firmware.imu(),
                &firmware.motor(),
                TimestampTicks::from_ticks(imu_tick),
            );
            imu_count += 1;
            next_imu_scaled += 10_000;
        }
    }
    assert_eq!(main_count, 300);
    assert_eq!(imu_count, 372);
    TwoRateSnapshot {
        setpoints: state.all_data_payloads().setpoints(),
        balance_loop: state.balance_loop,
        commanded_current: firmware.commanded_current(),
        theta_load: state.trail_setpoint_output.theta_load_deg,
        theta_brake: state.trail_brake_output.theta_brake_deg,
        theta_turn: state.trail_turn_output.theta_turn_deg,
        allocator: state.trail_allocator_output,
        gains: state.trail_gains_output,
    }
}

#[test]
fn s2_and_l1_two_rate_coherence_reconstruction_and_disabled_observer_parity() {
    let dis = run_two_rate_scenario(TrailMode::Disabled, false);
    let obs = run_two_rate_scenario(TrailMode::ObserverOnly, false);
    let obs_sh = run_two_rate_scenario(TrailMode::ObserverOnly, true);
    assert_eq!(dis.setpoints, obs.setpoints);
    assert_eq!(dis.balance_loop, obs.balance_loop);
    assert_eq!(dis.commanded_current, obs.commanded_current);
    assert_eq!(obs.setpoints, obs_sh.setpoints);
    assert_eq!(obs.balance_loop, obs_sh.balance_loop);
    assert_eq!(obs.commanded_current, obs_sh.commanded_current);

    let tf = run_two_rate_scenario(TrailMode::TrailFeel, false);
    let tf_sh = run_two_rate_scenario(TrailMode::TrailFeel, true);
    assert_eq!(tf.setpoints, tf_sh.setpoints);
    assert_eq!(tf.balance_loop, tf_sh.balance_loop);
    assert_eq!(tf.commanded_current, tf_sh.commanded_current);

    let expected_sp_deg =
        dis.setpoints.board().as_degrees() + tf.theta_load + tf.theta_brake + tf.theta_turn;
    assert!((tf.setpoints.board().as_degrees() - expected_sp_deg).abs() < 1.0e-3);
    let expected_pre_ema = (tf.allocator.i_fb_granted_motor_a + tf.allocator.i_ff_granted_a)
        .clamp(tf.allocator.i_min_motor_a, tf.allocator.i_max_motor_a);
    assert!((tf.allocator.target_motor_a - expected_pre_ema).abs() < 1.0e-3);
    assert!(
        tf.commanded_current.current().as_amps() >= tf.allocator.i_min_motor_a - 1.0e-4
            && tf.commanded_current.current().as_amps() <= tf.allocator.i_max_motor_a + 1.0e-4
    );
    assert!(tf.gains.m_p > 1.05 && tf.gains.m_r > 1.04 && tf.gains.m_i > 1.04);
}

#[derive(Default)]
struct ClosedLoopStack {
    obs: LongitudinalLoadObserver,
    sp: TrailLoadSetpointState,
    brake: TrailBrakeState,
    turn: TrailTurnState,
    gains: TrailGainScheduler,
    alloc: TrailCurrentAllocator,
}

fn step_hv_collapse_tick(
    cfg: &TrailConfigV1,
    stack: &mut ClosedLoopStack,
    plant: &Plant1Dof,
    ema_a: f32,
    tick: u16,
    dt: f32,
) -> (crate::trail::AllocatorOutput, f32) {
    let obs_out = stack.obs.step(
        cfg,
        ObserverInput {
            dt_s: dt,
            eligible: true,
            wheelslip: false,
            v_vesc_m_s: plant.v_true_m_s,
            gyro_axle_rad_s: plant.pitch_rate_deg_s.to_radians(),
            i_q_meas_a: ema_a,
            motor_torque_constant_nm_per_a: PLANT_KT_NM_PER_A,
        },
    );
    let sp_out = stack.sp.step(
        cfg,
        SetpointInput {
            dt_s: dt,
            active_permitted: true,
            protection_active: false,
            observer: obs_out,
        },
    );
    let g_out = stack.gains.step(
        cfg,
        GainScheduleInput {
            dt_s: dt,
            active: true,
            v_board_m_s: obs_out.v_board_m_s,
            held_dir: obs_out.held_dir,
            r_slow_m_s2: obs_out.r_slow_m_s2,
            confidence: obs_out.confidence,
        },
    );
    let br_out = stack.brake.step(
        cfg,
        BrakeInput {
            dt_s: dt,
            mode_enabled: true,
            protection_active: tick >= 400,
            s_v: obs_out.s_v,
            held_dir: obs_out.held_dir,
            confidence: obs_out.confidence,
            r_slow_m_s2: obs_out.r_slow_m_s2,
            balance_pitch_deg: plant.pitch_deg,
            setpoint_brake_free_deg: sp_out.theta_load_deg + stack.turn.current_theta_turn_deg(),
            i_fb_filtered_a: ema_a,
            kp_eff_a_per_deg: 8.0 * g_out.m_p,
        },
    );
    let setpoint_deg = sp_out.theta_load_deg + br_out.theta_brake_deg;
    let i_fb_req = 8.0 * g_out.m_p * (setpoint_deg - plant.pitch_deg)
        - 0.8 * g_out.m_r * plant.pitch_rate_deg_s;
    let alloc_out = stack.alloc.step(
        cfg,
        AllocatorInput {
            dt_s: dt,
            mode: FloatOutBoyMode::Normal,
            darkride: FloatOutBoyDarkRideState::Upright,
            ff_permitted: if tick < 400 {
                FeedforwardPermission::Allowed
            } else {
                FeedforwardPermission::Suppressed
            },
            i_fb_req_a: i_fb_req,
            observer: obs_out,
            k_a_m_s2_per_a: PLANT_K_A,
            ff_derate: 0.0,
            hw: HardwareHeadroomInput {
                v_bus_v: if tick >= 600 {
                    80.0
                } else if tick >= 400 {
                    84.5
                } else {
                    72.0
                },
                v_hv_start_v: 86.0,
                bms_hv_alert: tick >= 600,
                omega_e_rad_s: (plant.v_true_m_s / PLANT_WHEEL_R_M) * 15.0,
                ..HardwareHeadroomInput::default()
            },
        },
    );
    let next_ema = clamp_post_ema_motor_current(alloc_out.emitted_motor_a, &alloc_out);
    (alloc_out, next_ema)
}

#[test]
fn closed_loop_1dof_plant_stabilizes_and_clamps_on_hv_collapse() {
    let cfg = calibrated_trail_config(TrailMode::TrailFeel);
    let dt = 0.002_f32;
    let mut plant = Plant1Dof::new(3.5);
    let mut stack = ClosedLoopStack::default();
    let mut ema_a = 0.0_f32;

    for tick in 0_u16..1_000 {
        let (alloc_out, next_ema) =
            step_hv_collapse_tick(&cfg, &mut stack, &plant, ema_a, tick, dt);
        ema_a = next_ema;
        if tick >= 500 {
            assert!(alloc_out.h_regen.abs() < 1.0e-6);
        }
        if tick >= 400 {
            assert!(alloc_out.i_ff_granted_a.abs() < 1.0e-6);
            assert!(alloc_out.i_min_motor_a < -20.0);
            assert!(
                ema_a >= alloc_out.i_min_motor_a - 1.0e-5
                    && ema_a <= alloc_out.i_max_motor_a + 1.0e-5
            );
        }
        plant.step_closed_loop_pitch(ema_a, -1.5, dt);
        plant.step_longitudinal(ema_a, -0.025, 0.0, 0.0, dt);
        assert!(plant.pitch_deg.is_finite() && plant.pitch_deg.abs() < 15.0);
    }
}

#[test]
fn trail_feel_preserves_braking_on_full_20s_pack_and_stale_bms_cell_hv() {
    let decoded = crate::config::FloatOutBoyConfigImage::defaults();
    let mut state = FloatOutBoyPackageState {
        serialized_config: decoded,
        trail_config: TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            shadow_eval: false,
            ..TrailConfigV1::DEFAULT
        },
        ..Default::default()
    };
    state.motor_config.battery_cell_count = Some(BatteryCellCount::try_new(20).expect("20s"));
    state.motor_config.motor_current_limits = DirectionalCurrentLimits::new(
        MotorCurrentLimit::new(Current::from_amps(60.0)),
        MotorCurrentLimit::new(Current::from_amps(60.0)),
    );
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(45.0)),
        InputCurrent::new(Current::from_amps(35.0)),
    );
    state.motor_config.foc_motor_r_ohm = 0.075;
    state.motor_config.foc_motor_flux_linkage_wb = 0.025;
    state
        .all_data_payloads
        .set_motor_battery_voltage(BatteryVoltage::new(Voltage::from_volts(84.0)));
    state.all_data_payloads = state
        .all_data_payloads
        .with_electrical_speed(ElectricalSpeed::new(Rpm::from_revolutions_per_minute(
            3_000.0,
        )));

    // Without BMS alert on a resting 84.0 V 20S pack: advisory HV sheds FF while preserving core braking.
    let bounds_full = crate::trail::precompute_motor_bounds(
        &state.trail_config,
        &state.trail_hardware_headroom_input(),
        3.0,
        FloatOutBoyMode::Normal,
    );
    assert!(bounds_full.h_regen.abs() < 1.0e-6);
    assert!(bounds_full.i_min_motor_a <= -40.0);

    // Trigger BMS CELL_OVER_VOLTAGE (4.35 V > 4.30 V) then age past 5 s stale threshold.
    let bms_cfg = decoded.bms();
    state
        .bms
        .initialize_start_epoch(TimestampTicks::from_ticks(0));
    state.bms.record_sample(
        vescpkg_rs::BmsSample::try_from_telemetry(4.2, 4.35, 25, 25, 30, 0.0)
            .expect("finite BMS sample"),
    );
    state
        .bms
        .refresh(true, bms_cfg.thresholds(), TimestampTicks::from_ticks(100));
    assert!(state.trail_hardware_headroom_input().bms_hv_alert);
    // Drop v_bus slightly below hv_ceil (83.0 < 84.0) while BMS sample ages > 5 s into CONNECTION fault.
    state
        .all_data_payloads
        .set_motor_battery_voltage(BatteryVoltage::new(Voltage::from_volts(83.0)));
    state.bms.refresh(
        true,
        bms_cfg.thresholds(),
        TimestampTicks::from_ticks(60_000),
    );
    assert!(
        state
            .bms
            .faults()
            .contains(vescpkg_rs::BmsFaults::CONNECTION)
    );
    assert!(
        !state
            .bms
            .faults()
            .contains(vescpkg_rs::BmsFaults::CELL_OVER_VOLTAGE)
    );

    let hw_stale = state.trail_hardware_headroom_input();
    assert!(hw_stale.bms_hv_alert);
    let bounds_stale = crate::trail::precompute_motor_bounds(
        &state.trail_config,
        &hw_stale,
        3.0,
        FloatOutBoyMode::Normal,
    );
    assert!(bounds_stale.h_regen.abs() < 1.0e-6);
    assert!(bounds_stale.i_min_motor_a <= -40.0);

    // Fresh non-stale BMS sample with normal cells (4.10 V) clears the latched HV alert cleanly.
    state.bms.record_sample(
        vescpkg_rs::BmsSample::try_from_telemetry(4.08, 4.10, 25, 25, 30, 0.0)
            .expect("finite BMS sample"),
    );
    state.bms.refresh(
        true,
        bms_cfg.thresholds(),
        TimestampTicks::from_ticks(60_100),
    );
    let bounds_recovered = crate::trail::precompute_motor_bounds(
        &state.trail_config,
        &state.trail_hardware_headroom_input(),
        3.0,
        FloatOutBoyMode::Normal,
    );
    assert!(!state.trail_hardware_headroom_input().bms_hv_alert);
    assert!(bounds_recovered.h_regen > 0.0);
}

#[test]
fn c1_c2_companion_config_round_trip_stays_disjoint_from_custom_config() {
    let mut legacy = crate::config::FloatOutBoyConfigImage::defaults();
    let updated_byte = legacy.as_bytes()[5].wrapping_add(11);
    assert!(legacy.write_payload_bytes(5, &[updated_byte]));
    assert!(
        crate::config::FloatOutBoyConfigImage::from_serialized(legacy.as_bytes()).is_some(),
        "modified legacy config must remain valid"
    );
    let cfg = calibrated_trail_config(TrailMode::TrailFeel);
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.with_effects(|effects| {
        assert!(crate::package::state::store_persisted_config(
            effects, &legacy
        ));
        assert!(store_persisted_trail_config(effects, &cfg));
        let loaded_legacy = crate::package::state::load_persisted_config(effects);
        assert_eq!(loaded_legacy.value().as_bytes(), legacy.as_bytes());
        let loaded = load_persisted_trail_config(effects);
        assert_eq!(loaded.value(), &cfg);
    });
}

fn prime_phase2_for_wheelslip(state: &mut FloatOutBoyPackageState) -> (f32, f32) {
    state.trail_i_fb_filtered_a = -30.0;
    state.trail_observer_output = ObserverOutput {
        valid: true,
        v_board_m_s: 4.0,
        held_dir: 1.0,
        s_v: 1.0,
        confidence: 1.0,
        ..ObserverOutput::default()
    };

    for _ in 0..150 {
        let _ = state.trail_brake.step(
            &state.trail_config,
            BrakeInput {
                dt_s: 0.002,
                mode_enabled: true,
                protection_active: false,
                s_v: 1.0,
                held_dir: 1.0,
                confidence: 1.0,
                r_slow_m_s2: 0.0,
                balance_pitch_deg: 4.0,
                setpoint_brake_free_deg: 0.0,
                i_fb_filtered_a: -30.0,
                kp_eff_a_per_deg: 10.0,
            },
        );
        let _ = state.trail_turn.step(
            &state.trail_config,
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
        );
    }
    for _ in 0..30 {
        let _ = state.trail_landing.step(crate::trail::LandingInput {
            dt_s: 0.002,
            active: true,
            accel_norm_min_g: 0.1,
            f_z_world_max_mps2: 9.8,
            imu_valid: true,
        });
    }
    let primed_land = state.trail_landing.step(crate::trail::LandingInput {
        dt_s: 0.002,
        active: true,
        accel_norm_min_g: 2.0,
        f_z_world_max_mps2: 24.0,
        imu_valid: true,
    });
    assert!(primed_land.m_land_r > 1.2);
    let pre_brake = state.trail_brake.current_theta_brake_deg();
    let pre_turn = state.trail_turn.current_theta_turn_deg();
    assert!(pre_brake > 0.3);
    assert!(pre_turn > 0.2);
    (pre_brake, pre_turn)
}

#[test]
fn trail_feel_wheelslip_winds_down_phase2_smoothly_without_hard_reset() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_000.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
            TotalMotorCurrent::new(Current::from_amps(-30.0)),
            InputCurrent::new(Current::from_amps(-8.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.25)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(-30.0)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    firmware.set_imu_ready(true);
    firmware.set_imu_attitude(AngleRadians::ZERO, AngleRadians::ZERO, AngleRadians::ZERO);
    let mut state = FloatOutBoyPackageState::from_persisted_config(
        sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        )
        .with_motor_battery_voltage(BatteryVoltage::new(Voltage::from_volts(72.0)))
        .with_footpad(FloatOutBoyFootpadSample::new(
            Voltage::from_volts(3.0),
            Voltage::from_volts(3.0),
            FloatOutBoyFootpadState::Both,
        ))
        .with_balance_current(MotorCurrent::new(Current::from_amps(-30.0))),
    );
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    state.trail_config = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        gains_enable: true,
        turn_k_deg_per_g: 2.0,
        theta_brake_max_deg: 2.0,
        ..TrailConfigV1::DEFAULT
    };
    let (pre_brake, pre_turn) = prime_phase2_for_wheelslip(&mut state);

    // Engage Wheelslip and run one IMU control tick.
    state.all_data_payloads.set_ride_state(
        state
            .all_data_payloads
            .ride_state()
            .with_wheelslip(crate::protocol::FloatOutBoyWheelSlipState::Detected),
    );
    firmware.set_imu_angular_rate(ImuAngularRate::from_axes(
        ImuAngularRateRoll::new(AngularVelocity::ZERO),
        ImuAngularRatePitch::new(AngularVelocity::ZERO),
        ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(1.5)),
    ));
    state.refresh_imu_runtime_state(&firmware.imu(), TimestampTicks::from_ticks(1_000));

    assert!(state.trail_brake_output.theta_brake_deg > 0.0);
    assert!(state.trail_brake_output.theta_brake_deg < pre_brake);
    assert!(state.trail_turn_output.theta_turn_deg > 0.0);
    assert!(state.trail_turn_output.theta_turn_deg < pre_turn);
    assert!(state.trail_landing_output.m_land_r > 1.05);
}

#[test]
fn trail_feel_gates_out_darkride_reversestop_and_flywheel_to_legacy_control() {
    let sample =
        crate::package::test_support::stationary_imu_sample(AngleRadians::from_degrees(3.0));
    let scenarios = [
        (
            FloatOutBoyMode::Normal,
            FloatOutBoyDarkRideState::Active,
            crate::protocol::FloatOutBoySetpointAdjustment::None,
        ),
        (
            FloatOutBoyMode::Normal,
            FloatOutBoyDarkRideState::Upright,
            crate::protocol::FloatOutBoySetpointAdjustment::ReverseStop,
        ),
        (
            FloatOutBoyMode::Flywheel,
            FloatOutBoyDarkRideState::Upright,
            crate::protocol::FloatOutBoySetpointAdjustment::None,
        ),
    ];

    for (mode, darkride, adj) in scenarios {
        let run_case = |trail_mode: TrailMode| {
            let firmware = vescpkg_rs::test_support::FirmwareTest::new().with_runtime_motor(
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(-1_500.0)),
                VehicleSpeed::new(Speed::from_meters_per_second(-3.0)),
                TotalMotorCurrent::new(Current::from_amps(-10.0)),
                InputCurrent::new(Current::from_amps(5.0)),
                DutyCycle::new(SignedRatio::from_ratio_const(-0.2)),
            );
            firmware.set_imu_ready(true);
            let mut state = FloatOutBoyPackageState::new(
                sample_all_data_payloads_with_ride_state(FloatOutBoyRunState::Running, mode)
                    .with_ride_state(
                        crate::protocol::FloatOutBoyRideState::new(
                            FloatOutBoyRunState::Running,
                            mode,
                            adj,
                            crate::protocol::FloatOutBoyStopCondition::None,
                        )
                        .with_darkride(darkride),
                    ),
            );
            state.trail_config = calibrated_trail_config(trail_mode);
            state.trail_active_config = state.trail_config;
            state.handle_imu_control_sample_with_inputs(
                sample,
                AngleRadians::from_degrees(3.0),
                AngleRadians::ZERO,
                &firmware.motor(),
                TimestampTicks::from_ticks(1_000),
            );
            (
                firmware.commanded_current().current().as_amps(),
                state.trail_allocator_output,
            )
        };

        let (legacy_cmd, _) = run_case(TrailMode::Disabled);
        let (trail_cmd, alloc_out) = run_case(TrailMode::TrailFeel);
        assert_f32_eq!(trail_cmd, legacy_cmd);
        assert_eq!(alloc_out, crate::trail::AllocatorOutput::default());
    }
}

#[test]
fn trail_feel_suppresses_legacy_atr_and_torque_tilt_stacking() {
    let run_ticks = |mode: TrailMode| {
        let firmware = vescpkg_rs::test_support::FirmwareTest::new()
            .with_runtime_motor(
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_000.0)),
                VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
                TotalMotorCurrent::new(Current::from_amps(35.0)),
                InputCurrent::new(Current::from_amps(12.0)),
                DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
            )
            .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(35.0)))
            .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
            .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
        firmware.set_imu_ready(true);
        firmware.set_imu_attitude(AngleRadians::ZERO, AngleRadians::ZERO, AngleRadians::ZERO);
        let adc = AdcVoltage::new(Voltage::from_volts(3.0));
        let mut state = FloatOutBoyPackageState::from_persisted_config(
            sample_all_data_payloads_with_ride_state(
                FloatOutBoyRunState::Running,
                FloatOutBoyMode::Normal,
            )
            .with_motor_battery_voltage(BatteryVoltage::new(Voltage::from_volts(72.0))),
        );
        state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
        let mut config_bytes = state.serialized_config;
        assert!(config_bytes.editor().set(
            crate::config::FloatOutBoyBalanceConfig::ATR_STRENGTH_UP_FIELD,
            vescpkg_rs::PidScale::new(2.0),
        ));
        assert!(config_bytes.editor().set(
            crate::config::FloatOutBoyBalanceConfig::ATR_THRESHOLD_UP_FIELD,
            AngleDegrees::ZERO,
        ));
        assert!(config_bytes.editor().set(
            crate::config::FloatOutBoyBalanceConfig::ATR_ANGLE_LIMIT_FIELD,
            AngleDegrees::from_degrees(5.0),
        ));
        assert!(config_bytes.editor().set(
            crate::config::FloatOutBoyBalanceConfig::ATR_AMPS_ACCEL_RATIO_FIELD,
            vescpkg_rs::PidScale::new(5.0),
        ));
        assert!(config_bytes.editor().set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_STRENGTH_FIELD,
            vescpkg_rs::PidScale::new(0.1),
        ));
        assert!(config_bytes.editor().set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_START_CURRENT_FIELD,
            MotorCurrent::new(Current::from_amps(1.0)),
        ));
        assert!(state.store_serialized_config(config_bytes.as_bytes()));
        state.trail_config = TrailConfigV1 {
            mode,
            load_gain_deg_per_m_s2: 0.0,
            ff_load_gain: 0.0,
            ff_hit_gain: 0.0,
            theta_brake_max_deg: 0.0,
            turn_k_deg_per_g: 0.0,
            gains_enable: false,
            ..TrailConfigV1::DEFAULT
        };
        let mut ticks = 20_000_u32;
        for _ in 0..200 {
            ticks += 20;
            let _ = tick_float_out_boy_main_thread_with(
                &mut state,
                &firmware.telemetry(),
                &firmware.imu(),
                &firmware.motor(),
                adc,
                adc,
                TimestampTicks::from_ticks(ticks),
            );
        }
        state.all_data_payloads().setpoints()
    };

    let legacy_sp = run_ticks(TrailMode::Disabled);
    assert!(legacy_sp.torque_tilt().as_degrees() > 0.05);
    assert!(legacy_sp.atr().as_degrees().abs() > 0.04);

    let trail_sp = run_ticks(TrailMode::TrailFeel);
    assert!(trail_sp.torque_tilt().as_degrees().abs() < 1.0e-5);
    assert!(trail_sp.atr().as_degrees().abs() < 1.0e-5);
}

#[test]
fn shadow_eval_online_id_stays_isolated_and_clears_on_disable_or_reset() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_imu_ready(true);
    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    state.trail_config = calibrated_trail_config(TrailMode::ObserverOnly);
    state.trail_config.shadow_eval = false;
    state.trail_online_id_output = crate::trail::OnlineIdOutput {
        r_pack_valid: true,
        r_s_valid: true,
        r_pack_ohm: 5.0,
        r_s_est_ohm: 2.5,
        ..crate::trail::OnlineIdOutput::default()
    };

    let hw = state.trail_hardware_headroom_input();
    assert_f32_eq!(hw.r_pack_ohm, state.trail_config.r_pack_default_ohm);
    assert_f32_eq!(hw.foc_motor_r_ohm, state.motor_config.foc_motor_r_ohm);

    // Ticking while shadow_eval is false clears stale `trail_online_id_output` immediately.
    state.refresh_imu_runtime_state(&firmware.imu(), TimestampTicks::from_ticks(1_000));
    assert_eq!(
        state.trail_online_id_output,
        crate::trail::OnlineIdOutput::default()
    );
}

#[test]
fn deferred_trail_config_write_in_flight_blocks_ready_engagement() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_imu_ready(true);
    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    let next_cfg = calibrated_trail_config(TrailMode::ObserverOnly);
    let (active, should_store, ack) =
        state.prepare_trail_config_update(&next_cfg.encode(), TimestampTicks::from_ticks(1_000));
    assert_eq!(active.mode, TrailMode::ObserverOnly);
    assert!(!should_store);
    assert_eq!(ack, crate::trail::TrailConfigAckStatus::AppliedInMemoryOnly);
    state
        .all_data_payloads
        .set_ride_state(crate::protocol::FloatOutBoyRideState::new(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
            crate::protocol::FloatOutBoySetpointAdjustment::None,
            crate::protocol::FloatOutBoyStopCondition::None,
        ));
    assert!(state.deferred_trail_config_persistence_ready(TimestampTicks::from_ticks(7_000)));
    let pending = state
        .begin_deferred_trail_config_persistence(TimestampTicks::from_ticks(7_000))
        .expect("deferred write must start after settle delay");
    assert!(state.config_persistence_blocks_engagement());

    let engage_adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        engage_adc,
        engage_adc,
        TimestampTicks::from_ticks(7_020),
    );
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );

    state.finish_trail_config_persistence(&pending, true, TimestampTicks::from_ticks(7_020));
    assert!(!state.config_persistence_blocks_engagement());
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        engage_adc,
        engage_adc,
        TimestampTicks::from_ticks(7_040),
    );
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
}

#[test]
fn trail_feel_reversestop_engages_legacy_control_without_trail_output() {
    let sample =
        crate::package::test_support::stationary_imu_sample(AngleRadians::from_degrees(3.0));
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let reverse_fw = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(-1_000.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(-2.5)),
            TotalMotorCurrent::new(Current::from_amps(-15.0)),
            InputCurrent::new(Current::from_amps(6.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(-0.2)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(-15.0)))
        .with_signed_trip_distance(vescpkg_rs::prelude::SignedTripDistance::new(
            vescpkg_rs::prelude::Distance::from_meters(-0.03),
        ))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    reverse_fw.set_imu_ready(true);
    let mut rev_state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    let mut cfg_bytes = rev_state.serialized_config;
    assert!(cfg_bytes.editor().set(
        crate::config::FloatOutBoyFaultConfig::REVERSESTOP_FIELD,
        true
    ));
    assert!(rev_state.store_serialized_config(cfg_bytes.as_bytes()));
    rev_state.refresh_motor_config_runtime_state(&reverse_fw.telemetry(), reverse_fw.settings());
    rev_state.trail_config = TrailConfigV1 {
        ff_load_gain: 0.0,
        ff_hit_gain: 0.0,
        gains_enable: false,
        ..calibrated_trail_config(TrailMode::TrailFeel)
    };
    rev_state.trail_active_config = rev_state.trail_config;
    let _ = tick_float_out_boy_main_thread_with(
        &mut rev_state,
        &reverse_fw.telemetry(),
        &reverse_fw.imu(),
        &reverse_fw.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_000),
    );
    assert_eq!(
        rev_state
            .all_data_payloads()
            .ride_state()
            .setpoint_adjustment(),
        crate::protocol::FloatOutBoySetpointAdjustment::ReverseStop
    );
    for step in 0_u32..5 {
        rev_state.handle_imu_control_sample_with_inputs(
            sample,
            AngleRadians::from_degrees(3.0),
            AngleRadians::ZERO,
            &reverse_fw.motor(),
            TimestampTicks::from_ticks(1_002 + step * 2),
        );
    }
    assert_eq!(
        rev_state.trail_allocator_output,
        crate::trail::AllocatorOutput::default()
    );
    let rev_legacy_cmd = reverse_fw.commanded_current().current().as_amps();
    assert!(rev_legacy_cmd.abs() > 5.0);
}

#[test]
fn trail_feel_bumpless_handover_from_legacy_preserves_feedback_ema() {
    let sample =
        crate::package::test_support::stationary_imu_sample(AngleRadians::from_degrees(3.0));
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let firmware = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_200.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.0)),
            TotalMotorCurrent::new(Current::from_amps(15.0)),
            InputCurrent::new(Current::from_amps(8.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(15.0)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    firmware.set_imu_ready(true);

    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    let disabled_cfg = TrailConfigV1 {
        ff_load_gain: 0.0,
        ff_hit_gain: 0.0,
        gains_enable: false,
        ..calibrated_trail_config(TrailMode::Disabled)
    };
    let _ =
        state.prepare_trail_config_update(&disabled_cfg.encode(), TimestampTicks::from_ticks(990));
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_000),
    );
    assert_eq!(state.trail_active_config.mode, TrailMode::Disabled);

    let mut legacy_cmd = 0.0_f32;
    for step in 0_u32..10 {
        state.handle_imu_control_sample_with_inputs(
            sample,
            AngleRadians::from_degrees(3.0),
            AngleRadians::ZERO,
            &firmware.motor(),
            TimestampTicks::from_ticks(1_002 + step * 2),
        );
        legacy_cmd = firmware.commanded_current().current().as_amps();
    }
    assert_eq!(
        state.trail_allocator_output,
        crate::trail::AllocatorOutput::default()
    );
    assert!(legacy_cmd.abs() > 5.0);

    // Switch live to TrailFeel and refresh the main loop; first IMU tick must not sag toward zero.
    let active_cfg = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        ..disabled_cfg
    };
    let _ =
        state.prepare_trail_config_update(&active_cfg.encode(), TimestampTicks::from_ticks(1_030));
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_040),
    );
    assert_eq!(state.trail_active_config.mode, TrailMode::TrailFeel);
    state.handle_imu_control_sample_with_inputs(
        sample,
        AngleRadians::from_degrees(3.0),
        AngleRadians::ZERO,
        &firmware.motor(),
        TimestampTicks::from_ticks(1_042),
    );
    let handoff_cmd = firmware.commanded_current().current().as_amps();
    assert!(state.trail_allocator_output.emitted_motor_a.abs() > 0.0);
    assert!(
        handoff_cmd * legacy_cmd > 0.0
            && (handoff_cmd - legacy_cmd).abs() <= legacy_cmd.abs() * 0.25,
        "expected signed bumpless handoff from {legacy_cmd} A, got {handoff_cmd} A"
    );
}

#[test]
fn async_trail_mode_switch_while_running_defers_imu_handoff_until_main_refresh() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.5)),
            TotalMotorCurrent::new(Current::from_amps(12.0)),
            InputCurrent::new(Current::from_amps(6.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(12.0)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    firmware.set_imu_ready(true);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let sample =
        crate::package::test_support::stationary_imu_sample(AngleRadians::from_degrees(3.0));

    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_000),
    );
    assert_eq!(state.trail_active_config.mode, TrailMode::Disabled);

    // Simulate an asynchronous SetTrailConfig switching to TrailFeel mid-ride.
    let next = calibrated_trail_config(TrailMode::TrailFeel);
    let _ = state.prepare_trail_config_update(&next.encode(), TimestampTicks::from_ticks(1_001));
    assert_eq!(state.trail_config.mode, TrailMode::TrailFeel);
    // Until main refresh runs, IMU callback must stay on the previously latched config snapshot
    // so it does not mix disabled main-thread bounds with active TrailFeel control.
    assert_eq!(state.trail_active_config.mode, TrailMode::Disabled);
    state.handle_imu_control_sample_with_inputs(
        sample,
        AngleRadians::from_degrees(3.0),
        AngleRadians::ZERO,
        &firmware.motor(),
        TimestampTicks::from_ticks(1_002),
    );
    assert_eq!(
        state.trail_allocator_output,
        crate::trail::AllocatorOutput::default()
    );

    // Once the main thread refreshes, bounds and active config latch atomically together.
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_020),
    );
    assert_eq!(state.trail_active_config, next);
    assert!(state.trail_bounds.i_max_motor_a > 0.0);
    state.handle_imu_control_sample_with_inputs(
        sample,
        AngleRadians::from_degrees(3.0),
        AngleRadians::ZERO,
        &firmware.motor(),
        TimestampTicks::from_ticks(1_022),
    );
    assert!(state.trail_allocator_output.emitted_motor_a.abs() > 0.0);

    // Mid-ride parameter update while already in TrailFeel must likewise wait for main refresh
    // before altering what the IMU loop reads.
    let tuned = TrailConfigV1 {
        gains_enable: false,
        ff_load_gain: 0.0,
        ..next
    };
    let _ = state.prepare_trail_config_update(&tuned.encode(), TimestampTicks::from_ticks(1_030));
    assert!(!state.trail_config.gains_enable);
    assert!(state.trail_active_config.gains_enable);
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_040),
    );
    assert_eq!(state.trail_active_config, tuned);
}

#[test]
fn regression_session_info_startup_race_and_parked_retry_backoff() {
    use crate::package::test_support::sample_all_data_payloads_with_ride_state;
    use crate::protocol::FloatOutBoyMode;
    use float_out_boy_protocol::trail_telemetry::TRAIL_GATE_CONFIG_PERSIST_FAILED;

    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    let mut next_cfg = TrailConfigV1::DEFAULT;
    next_cfg.mode = TrailMode::TrailFeel;
    next_cfg.calibration_id = 777;
    let _ =
        state.prepare_trail_config_update(&next_cfg.encode(), TimestampTicks::from_ticks(1_000));
    assert_eq!(state.trail_session_info().mode, TrailMode::Disabled);
    assert_eq!(state.trail_session_info().calibration_id, 0);

    let mut race_state = FloatOutBoyPackageState::default();
    let stale_loaded = vescpkg_rs::test_support::with_firmware_effects(load_companion_trail_config);
    let startup_rev = race_state.trail_config_revision();
    let mut command_cfg = TrailConfigV1::DEFAULT;
    command_cfg.calibration_id = 4242;
    let _ = race_state
        .prepare_trail_config_update(&command_cfg.encode(), TimestampTicks::from_ticks(100));
    assert!(!race_state.apply_persisted_trail_config_if_current(&stale_loaded, startup_rev));
    assert_eq!(race_state.trail_config().calibration_id, 4242);

    let mut retry_state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    let _ = retry_state
        .prepare_trail_config_update(&next_cfg.encode(), TimestampTicks::from_ticks(10_000));
    retry_state.all_data_payloads.set_ride_state(
        retry_state
            .all_data_payloads
            .ride_state()
            .with_run_state(FloatOutBoyRunState::Ready),
    );
    retry_state
        .disengage_ticks
        .restart(TimestampTicks::from_ticks(10_000));
    let t0 = TimestampTicks::from_ticks(30_000);
    let initial = retry_state
        .begin_deferred_trail_config_persistence(t0)
        .expect("initial deferred attempt");
    retry_state.finish_trail_config_persistence(&initial, false, t0);
    assert!(!retry_state.is_trail_config_persist_failed());
    assert!(
        !retry_state.deferred_trail_config_persistence_ready(TimestampTicks::from_ticks(40_000))
    );
    for attempt in 0..3_u32 {
        let t_retry = TimestampTicks::from_ticks(55_000 + attempt * 25_000);
        assert!(retry_state.deferred_trail_config_persistence_ready(t_retry));
        let retry_cfg = retry_state
            .begin_deferred_trail_config_persistence(t_retry)
            .expect("retry attempt");
        retry_state.finish_trail_config_persistence(&retry_cfg, false, t_retry);
    }
    assert!(retry_state.is_trail_config_persist_failed());
    assert!(
        !retry_state.deferred_trail_config_persistence_ready(TimestampTicks::from_ticks(200_000))
    );
    retry_state.record_trail_tick_telemetry(crate::trail::TrailControlCompensationSnapshot {
        config_persist_failed: retry_state.is_trail_config_persist_failed(),
        ..crate::trail::TrailControlCompensationSnapshot::default()
    });
    let snap = retry_state.take_trail_telemetry_snapshot(TimestampTicks::from_ticks(200_000));
    assert!(snap.gate_mask.contains(TRAIL_GATE_CONFIG_PERSIST_FAILED));
}

#[test]
fn regression_bms_stale_hv_and_pushback_zero_slew() {
    use crate::package::test_support::sample_all_data_payloads_with_ride_state;
    use crate::protocol::{
        FloatOutBoyMode, FloatOutBoySetpointAdjustment, FloatOutBoyWheelSlipState,
    };
    use vescpkg_rs::prelude::*;

    let mut bms_state = FloatOutBoyPackageState::default();
    let mut bms_cfg = *crate::config::FloatOutBoyConfigImage::defaults().as_bytes();
    bms_cfg[271] = 1;
    assert!(bms_state.store_serialized_config(&bms_cfg));
    let hv_sample = vescpkg_rs::BmsSample::try_from_telemetry(4.0, 4.4, 4, 25, 30, 4.0).unwrap();
    bms_state.bms.record_sample(hv_sample);
    bms_state.refresh_bms_runtime_state(TimestampTicks::from_ticks(0));
    assert!(bms_state.bms.is_hv_alert_active());
    bms_state.refresh_bms_runtime_state(TimestampTicks::from_ticks(15_000));
    assert!(bms_state.bms.is_hv_alert_active());
    let ok_sample = vescpkg_rs::BmsSample::try_from_telemetry(4.0, 4.1, 4, 25, 30, 0.0).unwrap();
    bms_state.bms.record_sample(ok_sample);
    bms_state.refresh_bms_runtime_state(TimestampTicks::from_ticks(16_000));
    assert!(!bms_state.bms.is_hv_alert_active());

    let mut bad_speed = crate::config::FloatOutBoyConfigImage::defaults();
    assert!(bad_speed.write_payload_bytes(73, &(-100_i16).to_be_bytes()));
    assert!(crate::config::FloatOutBoyConfigImage::from_serialized(bad_speed.as_bytes()).is_none());
    let mut bad_lv_speed = crate::config::FloatOutBoyConfigImage::defaults();
    assert!(bad_lv_speed.write_payload_bytes(79, &(3100_i16).to_be_bytes()));
    assert!(
        crate::config::FloatOutBoyConfigImage::from_serialized(bad_lv_speed.as_bytes()).is_none()
    );

    let slip_fw = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.5)),
            TotalMotorCurrent::new(Current::from_amps(12.0)),
            InputCurrent::new(Current::from_amps(6.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.96)),
        )
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(85.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    slip_fw.set_imu_ready(true);
    let mut pb_state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    assert!(
        pb_state
            .serialized_config
            .write_payload_bytes(73, &0_i16.to_be_bytes())
    );
    assert!(
        pb_state
            .serialized_config
            .write_payload_bytes(84, &0_i16.to_be_bytes())
    );
    pb_state.refresh_motor_config_runtime_state(&slip_fw.telemetry(), slip_fw.settings());
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let _ = tick_float_out_boy_main_thread_with(
        &mut pb_state,
        &slip_fw.telemetry(),
        &slip_fw.imu(),
        &slip_fw.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_020),
    );
    assert!(pb_state.runtime_board_setpoint.as_degrees() > 0.0);
    pb_state.motor_config.duty_max_with_margin =
        DutyCycleLimit::new(Ratio::from_ratio_const(0.001));
    pb_state
        .wheelslip_ticks
        .restart(TimestampTicks::from_ticks(1_039));
    pb_state.all_data_payloads.set_ride_state(
        pb_state
            .all_data_payloads
            .ride_state()
            .with_wheelslip(FloatOutBoyWheelSlipState::Detected)
            .with_setpoint_adjustment(FloatOutBoySetpointAdjustment::PushbackDuty),
    );
    let _ = tick_float_out_boy_main_thread_with(
        &mut pb_state,
        &slip_fw.telemetry(),
        &slip_fw.imu(),
        &slip_fw.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(1_040),
    );
    assert_eq!(pb_state.runtime_board_setpoint, AngleDegrees::ZERO);
}

#[test]
fn regression_flywheel_autostop_led_bar_sync_and_brake_kp_scale() {
    use crate::leds::{
        FloatOutBoyHardwareLedsConfig, FloatOutBoyLedBarConfig, FloatOutBoyLedColor,
        FloatOutBoyLedMode, FloatOutBoyLedStripOrder, FloatOutBoyLedsConfig,
    };
    use crate::package::test_support::{sample_all_data_payloads_with_ride_state, strip_of};
    use crate::protocol::FloatOutBoyMode;
    use vescpkg_rs::prelude::*;

    let mut fw_state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Flywheel,
    ));
    fw_state.trigger_data_recorder(true);
    fw_state.prepare_flywheel_restore();
    assert!(
        !fw_state
            .data_recorder
            .flags()
            .contains(vescpkg_rs::DataRecorderFlags::RECORDING)
    );

    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    let mut led_cfg = FloatOutBoyLedsConfig {
        on: true,
        headlights_on: false,
        front: FloatOutBoyLedBarConfig {
            primary_color: FloatOutBoyLedColor::Red,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut renderer = crate::leds::FloatOutBoyLedRenderer::new(hardware, led_cfg, 0.0);
    led_cfg.front.primary_color = FloatOutBoyLedColor::Blue;
    renderer.sync_bar_configs(&led_cfg);
    assert!(renderer.update(
        led_cfg,
        crate::leds::FloatOutBoyLedUpdate {
            run_state: FloatOutBoyRunState::Ready,
            ..Default::default()
        },
        0.5,
    ));

    let brake_fw = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.5)),
            TotalMotorCurrent::new(Current::from_amps(-25.0)),
            InputCurrent::new(Current::from_amps(-10.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.25)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(-25.0)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    brake_fw.set_imu_ready(true);
    let mut brk_state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    let cfg = &mut brk_state.serialized_config;
    assert!(cfg.write_payload_bytes(4, &(100_i16).to_be_bytes()));
    assert!(cfg.write_payload_bytes(14, &(200_i16).to_be_bytes()));
    brk_state.trail_config = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        gains_enable: false,
        theta_brake_max_deg: 6.0,
        ..calibrated_trail_config(TrailMode::TrailFeel)
    };
    brk_state.balance_loop.pid.kp_brake_scale = PidScale::new(2.0);
    brk_state.trail_observer_output = crate::trail::ObserverOutput {
        valid: true,
        held_dir: 1.0,
        s_v: 1.0,
        confidence: 1.0,
        ..Default::default()
    };
    brk_state.trail_i_fb_filtered_a = -25.0;
    brk_state.refresh_motor_config_runtime_state(&brake_fw.telemetry(), brake_fw.settings());
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let mut dt_ticks = 2_000_u32;
    for _ in 0..80 {
        dt_ticks += 20;
        let _ = tick_float_out_boy_main_thread_with(
            &mut brk_state,
            &brake_fw.telemetry(),
            &brake_fw.imu(),
            &brake_fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(dt_ticks),
        );
    }
    assert!(brk_state.trail_brake_output.theta_brake_deg <= 0.501);
}
