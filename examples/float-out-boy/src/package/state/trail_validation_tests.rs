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
    AllocatorInput, BoardSpeed, BodyGyroRadS, BrakeInput, DirectionalMotorCurrent,
    FeedforwardPermission, GainScheduleInput, HardwareHeadroomInput, LongitudinalLoadObserver,
    ObserverInput, ObserverOutput, OnlineIdInput, RideCurrent, SetpointInput, TorqueConstant,
    TrailBrakeState, TrailConfigV1, TrailCurrentAllocator, TrailGainScheduler,
    TrailLoadSetpointState, TrailMode, TrailTurnState, TurnInput, VehicleSpeed, WorldYawRate,
    clamp_post_ema_motor_current, load_persisted_trail_config, store_persisted_trail_config,
};
use vescpkg_rs::prelude::*;

fn quat_wxyz(w: f32, x: f32, y: f32, z: f32) -> ImuQuaternion {
    ImuQuaternion::from_components(
        ImuQuaternionW::new(w),
        ImuQuaternionX::new(x),
        ImuQuaternionY::new(y),
        ImuQuaternionZ::new(z),
    )
}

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
        load_gain_up_deg_per_m_s2: 1.5,
        theta_load_max_up_deg: 5.0,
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
                    dt: VescSeconds::from_seconds(dt),
                    eligible: true,
                    wheelslip: false,
                    v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(prev_pll)),
                    gyro_axle: AngularVelocity::ZERO,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_cmd)),
                    torque_constant: TorqueConstant::try_new(PLANT_KT_NM_PER_A)
                        .expect("valid torque constant"),
                    wheel_radius: crate::trail::WheelRadius::try_new(PLANT_WHEEL_R_M).unwrap(),
                },
            );
            if elapsed > 0.45 && out.valid {
                valid_post_step_samples += 1;
                peak_transient_post_pll = peak_transient_post_pll
                    .max(out.r_transient.abs().as_meters_per_second_squared());
            }
            settled_last = out.r_slow.as_meters_per_second_squared();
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
                    dt: VescSeconds::from_seconds(dt),
                    eligible: true,
                    wheelslip: false,
                    v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(plant.v_true_m_s)),
                    gyro_axle: AngularVelocity::ZERO,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_cruise)),
                    torque_constant: TorqueConstant::try_new(PLANT_KT_NM_PER_A)
                        .expect("valid torque constant"),
                    wheel_radius: crate::trail::WheelRadius::try_new(PLANT_WHEEL_R_M).unwrap(),
                },
            );
        }
        assert!(
            (last.r_slow.as_meters_per_second_squared() - expected_load).abs() < 0.10,
            "v0={v0} grade={grade} got={} expected={expected_load}",
            last.r_slow.as_meters_per_second_squared()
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
                dt: VescSeconds::from_seconds(dt),
                eligible: true,
                wheelslip: false,
                v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
                gyro_axle: AngularVelocity::ZERO,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_in)),
                torque_constant: TorqueConstant::try_new(PLANT_KT_NM_PER_A)
                    .expect("valid torque constant"),
                wheel_radius: crate::trail::WheelRadius::try_new(PLANT_WHEEL_R_M).unwrap(),
            },
        );
        let t_step = t - 10.0 * dt;
        if (t_step - 0.35).abs() < 0.0011 {
            r_at_tau_slow = out.r_slow.as_meters_per_second_squared() / expected_g_sin;
        }
        if t_10.is_none() && out.r_slow.as_meters_per_second_squared() >= 0.10 * expected_g_sin {
            t_10 = Some(t_step);
        }
        if t_90.is_none() && out.r_slow.as_meters_per_second_squared() >= 0.90 * expected_g_sin {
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
                dt: VescSeconds::from_seconds(dt),
                eligible: true,
                wheelslip: false,
                v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(PLANT_WHEEL_R_M * gyro)),
                gyro_axle: AngularVelocity::from_radians_per_second(gyro),
                i_q_meas: DirectionalMotorCurrent::ZERO,
                torque_constant: TorqueConstant::try_new(PLANT_KT_NM_PER_A)
                    .expect("valid torque constant"),
                wheel_radius: crate::trail::WheelRadius::try_new(PLANT_WHEEL_R_M).unwrap(),
            },
        );
        max_rock_grade_deg = max_rock_grade_deg.max(
            (out.r_slow.as_meters_per_second_squared() / GRAVITY_M_S2)
                .to_degrees()
                .abs(),
        );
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
                dt: VescSeconds::from_seconds(dt),
                eligible: true,
                wheelslip: false,
                v_vesc: VehicleSpeed::ZERO,
                gyro_axle: AngularVelocity::ZERO,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(bump / PLANT_K_A)),
                torque_constant: TorqueConstant::try_new(PLANT_KT_NM_PER_A)
                    .expect("valid torque constant"),
                wheel_radius: crate::trail::WheelRadius::try_new(PLANT_WHEEL_R_M).unwrap(),
            },
        );
        peak_transient = peak_transient.max(out.r_transient.abs().as_meters_per_second_squared());
        peak_grade_eq_deg = peak_grade_eq_deg.max(
            (out.r_slow.as_meters_per_second_squared() / GRAVITY_M_S2)
                .to_degrees()
                .abs(),
        );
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
            dt: VescSeconds::from_seconds(dt),
            mode: FloatOutBoyMode::Normal,
            darkride: FloatOutBoyDarkRideState::Upright,
            ff_permitted: FeedforwardPermission::Allowed,
            i_fb_req: RideCurrent::from_amps(6.0),
            observer: ObserverOutput {
                valid: true,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::from_meters_per_second_squared(-3.2),
                s_v: 1.0,
                confidence: 1.0,
                held_dir: 1.0,
                ..ObserverOutput::default()
            },
            propulsion_gain: PropulsionGain::try_new(PLANT_K_A),
            ff_derate: 0.0,
            hw: HardwareHeadroomInput::default(),
        },
    );
    assert_f32_eq!(unload.i_hit_ff_req.as_amps(), 0.0);
    assert_f32_eq!(unload.i_ff_granted.as_amps(), 0.0);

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
                dt: VescSeconds::from_seconds(dt),
                eligible: true,
                wheelslip: false,
                v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(plant.v_true_m_s)),
                gyro_axle: AngularVelocity::ZERO,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_cmd)),
                torque_constant: TorqueConstant::try_new(PLANT_KT_NM_PER_A)
                    .expect("valid torque constant"),
                wheel_radius: crate::trail::WheelRadius::try_new(PLANT_WHEEL_R_M).unwrap(),
            },
        );
        if out.valid {
            peak_load_err = peak_load_err.max(out.a_load.abs().as_meters_per_second_squared());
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
                dt: VescSeconds::from_seconds(dt),
                eligible: true,
                wheelslip: false,
                v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
                gyro_axle: AngularVelocity::ZERO,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(40.0)),
                torque_constant: TorqueConstant::try_new(PLANT_KT_NM_PER_A)
                    .expect("valid torque constant"),
                wheel_radius: crate::trail::WheelRadius::try_new(PLANT_WHEEL_R_M).unwrap(),
            },
        );
        sp_val = sp
            .step(
                &cfg,
                SetpointInput {
                    dt: VescSeconds::from_seconds(dt),
                    active_permitted: true,
                    protection_active: false,
                    observer: out,
                },
            )
            .theta_load
            .as_degrees();
    }
    assert!(sp_val > 0.5);
    let slipped = obs.step(
        &cfg,
        ObserverInput {
            dt: VescSeconds::from_seconds(dt),
            eligible: true,
            wheelslip: true,
            v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(8.0)),
            gyro_axle: AngularVelocity::ZERO,
            i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(20.0)),
            torque_constant: TorqueConstant::try_new(PLANT_KT_NM_PER_A)
                .expect("valid torque constant"),
            wheel_radius: crate::trail::WheelRadius::try_new(PLANT_WHEEL_R_M).unwrap(),
        },
    );
    assert!(!slipped.valid);
    assert_f32_eq!(slipped.confidence, 0.0);
    for _ in 0..400 {
        sp_val = sp
            .step(
                &cfg,
                SetpointInput {
                    dt: VescSeconds::from_seconds(dt),
                    active_permitted: true,
                    protection_active: true,
                    observer: slipped,
                },
            )
            .theta_load
            .as_degrees();
    }
    let brake_after = brake.step(
        &cfg,
        BrakeInput {
            dt: VescSeconds::from_seconds(dt),
            mode_enabled: false,
            protection_active: true,
            s_v: 0.0,
            held_dir: 1.0,
            confidence: 0.0,
            r_slow: Acceleration::ZERO,
            balance_pitch: Angle::from_degrees(2.0),
            setpoint_brake_free: Angle::ZERO,
            i_fb_filtered: RideCurrent::from_amps(-25.0),
            kp_eff: AngleCurrentGain::new(12.0),
        },
    );
    assert_f32_eq!(sp_val, 0.0);
    assert_f32_eq!(brake_after.theta_brake.as_degrees(), 0.0);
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
        v_board: BoardSpeed::from_meters_per_second(4.0),
        a_load: Acceleration::from_meters_per_second_squared(r_warm),
        r_slow: Acceleration::from_meters_per_second_squared(r_warm),
        r_transient: Acceleration::from_meters_per_second_squared(0.5),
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
            dt: VescSeconds::from_seconds(dt),
            mode: FloatOutBoyMode::Normal,
            darkride: FloatOutBoyDarkRideState::Upright,
            ff_permitted: FeedforwardPermission::Suppressed,
            i_fb_req: RideCurrent::from_amps(15.0),
            observer: obs_warm,
            propulsion_gain: PropulsionGain::try_new(PLANT_K_A),
            ff_derate: 0.0,
            hw: HardwareHeadroomInput::default(),
        },
    );
    assert_f32_eq!(alloc_prot.i_ff_granted.as_amps(), 0.0);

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
    let dt = VescSeconds::from_seconds(0.002);
    let theta_load = sp
        .step(
            cfg,
            SetpointInput {
                dt,
                active_permitted,
                protection_active,
                observer: obs,
            },
        )
        .theta_load
        .as_degrees();
    let theta_brake = brake
        .step(
            cfg,
            BrakeInput {
                dt,
                mode_enabled: true,
                protection_active,
                s_v: 1.0,
                held_dir: 1.0,
                confidence: 1.0,
                r_slow: Acceleration::ZERO,
                balance_pitch: Angle::from_degrees(3.0),
                setpoint_brake_free: Angle::from_degrees(theta_load),
                i_fb_filtered: RideCurrent::from_amps(-30.0),
                kp_eff: AngleCurrentGain::new(12.0),
            },
        )
        .theta_brake
        .as_degrees();
    let theta_turn = turn
        .step(
            cfg,
            TurnInput {
                dt,
                mode_enabled: true,
                protection_active,
                quat: quat_wxyz(1.0, 0.0, 0.0, 0.0),
                gyro: BodyGyroRadS::new([0.0, 0.0, 1.5]),
                roll: Angle::from_radians(0.25),
                wheelslip: false,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                held_dir: 1.0,
                r_slow: Acceleration::ZERO,
                r_transient: Acceleration::ZERO,
            },
        )
        .theta_turn
        .as_degrees();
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
        elapsed_imu,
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
        theta_load: state.trail_setpoint_output.theta_load.as_degrees(),
        theta_brake: state.trail_brake_output.theta_brake.as_degrees(),
        theta_turn: state.trail_turn_output.theta_turn.as_degrees(),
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
    let expected_pre_ema = (tf.allocator.i_fb_granted_motor + tf.allocator.i_ff_granted)
        .as_amps()
        .clamp(
            tf.allocator.i_min_motor.as_amps(),
            tf.allocator.i_max_motor.as_amps(),
        );
    assert!((tf.allocator.target_motor.as_amps() - expected_pre_ema).abs() < 1.0e-3);
    assert!(
        tf.commanded_current.as_amps() >= tf.allocator.i_min_motor.as_amps() - 1.0e-4
            && tf.commanded_current.as_amps() <= tf.allocator.i_max_motor.as_amps() + 1.0e-4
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
    let dt_s = VescSeconds::from_seconds(dt);
    let torque_constant =
        TorqueConstant::try_new(PLANT_KT_NM_PER_A).expect("valid torque constant");
    let obs_out = stack.obs.step(
        cfg,
        ObserverInput {
            dt: dt_s,
            eligible: true,
            wheelslip: false,
            v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(plant.v_true_m_s)),
            gyro_axle: AngularVelocity::from_radians_per_second(
                plant.pitch_rate_deg_s.to_radians(),
            ),
            i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(ema_a)),
            torque_constant,
            wheel_radius: crate::trail::WheelRadius::try_new(PLANT_WHEEL_R_M).unwrap(),
        },
    );
    let sp_out = stack.sp.step(
        cfg,
        SetpointInput {
            dt: dt_s,
            active_permitted: true,
            protection_active: false,
            observer: obs_out,
        },
    );
    let g_out = stack.gains.step(
        cfg,
        GainScheduleInput {
            dt: dt_s,
            active: true,
            v_board: obs_out.v_board,
            held_dir: obs_out.held_dir,
            r_slow: obs_out.r_slow,
            confidence: obs_out.confidence,
        },
    );
    let br_out = stack.brake.step(
        cfg,
        BrakeInput {
            dt: dt_s,
            mode_enabled: true,
            protection_active: tick >= 400,
            s_v: obs_out.s_v,
            held_dir: obs_out.held_dir,
            confidence: obs_out.confidence,
            r_slow: obs_out.r_slow,
            balance_pitch: Angle::from_degrees(plant.pitch_deg),
            setpoint_brake_free: sp_out.theta_load + stack.turn.current_theta_turn(),
            i_fb_filtered: RideCurrent::from_amps(ema_a),
            kp_eff: AngleCurrentGain::new(8.0 * g_out.m_p),
        },
    );
    let setpoint_deg = (sp_out.theta_load + br_out.theta_brake).as_degrees();
    let i_fb_req = 8.0 * g_out.m_p * (setpoint_deg - plant.pitch_deg)
        - 0.8 * g_out.m_r * plant.pitch_rate_deg_s;
    let alloc_out = stack.alloc.step(
        cfg,
        AllocatorInput {
            dt: dt_s,
            mode: FloatOutBoyMode::Normal,
            darkride: FloatOutBoyDarkRideState::Upright,
            ff_permitted: if tick < 400 {
                FeedforwardPermission::Allowed
            } else {
                FeedforwardPermission::Suppressed
            },
            i_fb_req: RideCurrent::from_amps(i_fb_req),
            observer: obs_out,
            propulsion_gain: PropulsionGain::try_new(PLANT_K_A),
            ff_derate: 0.0,
            hw: HardwareHeadroomInput {
                v_bus: InputVoltage::from_volts(if tick >= 600 {
                    80.0
                } else if tick >= 400 {
                    84.5
                } else {
                    72.0
                }),
                v_hv_start: Voltage::from_volts(86.0),
                bms_hv_alert: tick >= 600,
                electrical_speed: ElectricalSpeed::from_revolutions_per_minute(
                    ((plant.v_true_m_s / PLANT_WHEEL_R_M) * 15.0) * (60.0 / core::f32::consts::TAU),
                ),
                ..HardwareHeadroomInput::default()
            },
        },
    );
    let next_ema = clamp_post_ema_motor_current(alloc_out.emitted_motor, &alloc_out).as_amps();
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
            assert!(alloc_out.i_ff_granted.as_amps().abs() < 1.0e-6);
            assert!(alloc_out.i_min_motor.as_amps() < -20.0);
            assert!(
                ema_a >= alloc_out.i_min_motor.as_amps() - 1.0e-5
                    && ema_a <= alloc_out.i_max_motor.as_amps() + 1.0e-5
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
    state.motor_config.foc_motor_r = vescpkg_rs::prelude::Resistance::from_ohms(0.075);
    state.motor_config.foc_motor_flux_linkage =
        vescpkg_rs::prelude::FluxLinkage::from_webers(0.025);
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
        BoardSpeed::from_meters_per_second(3.0),
        FloatOutBoyMode::Normal,
    );
    assert!(bounds_full.h_regen.abs() < 1.0e-6);
    assert!(bounds_full.i_min_motor.as_amps() <= -40.0);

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
        BoardSpeed::from_meters_per_second(3.0),
        FloatOutBoyMode::Normal,
    );
    assert!(bounds_stale.h_regen.abs() < 1.0e-6);
    assert!(bounds_stale.i_min_motor.as_amps() <= -40.0);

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
        BoardSpeed::from_meters_per_second(3.0),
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
    state.trail_i_fb_filtered = RideCurrent::from_amps(-30.0);
    state.trail_observer_output = ObserverOutput {
        valid: true,
        v_board: BoardSpeed::from_meters_per_second(4.0),
        held_dir: 1.0,
        s_v: 1.0,
        confidence: 1.0,
        ..ObserverOutput::default()
    };

    let dt = VescSeconds::from_seconds(0.002);
    for _ in 0..150 {
        let _ = state.trail_brake.step(
            &state.trail_config,
            BrakeInput {
                dt,
                mode_enabled: true,
                protection_active: false,
                s_v: 1.0,
                held_dir: 1.0,
                confidence: 1.0,
                r_slow: Acceleration::ZERO,
                balance_pitch: Angle::from_degrees(4.0),
                setpoint_brake_free: Angle::ZERO,
                i_fb_filtered: RideCurrent::from_amps(-30.0),
                kp_eff: AngleCurrentGain::new(10.0),
            },
        );
        let _ = state.trail_turn.step(
            &state.trail_config,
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
        );
    }
    for _ in 0..30 {
        let _ = state.trail_landing.step(crate::trail::LandingInput {
            dt,
            active: true,
            sample: crate::trail::LandingSample::try_new(
                AccelerationG::from_g(0.1),
                Acceleration::from_meters_per_second_squared(9.8),
            ),
        });
    }
    let primed_land = state.trail_landing.step(crate::trail::LandingInput {
        dt,
        active: true,
        sample: crate::trail::LandingSample::try_new(
            AccelerationG::from_g(2.0),
            Acceleration::from_meters_per_second_squared(24.0),
        ),
    });
    assert!(primed_land.m_land_r > 1.2);
    let pre_brake = state.trail_brake.current_theta_brake().as_degrees();
    let pre_turn = state.trail_turn.current_theta_turn().as_degrees();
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
    firmware.set_imu_attitude(Angle::ZERO, Angle::ZERO, Angle::ZERO);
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

    assert!(state.trail_brake_output.theta_brake.as_degrees() > 0.0);
    assert!(state.trail_brake_output.theta_brake.as_degrees() < pre_brake);
    assert!(state.trail_turn_output.theta_turn.as_degrees() > 0.0);
    assert!(state.trail_turn_output.theta_turn.as_degrees() < pre_turn);
    assert!(state.trail_landing_output.m_land_r > 1.05);
}

#[test]
fn trail_feel_gates_out_darkride_reversestop_and_flywheel_to_legacy_control() {
    let sample = crate::package::test_support::stationary_imu_sample(Angle::from_degrees(3.0));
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
                Angle::from_degrees(3.0),
                Angle::ZERO,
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
        firmware.set_imu_attitude(Angle::ZERO, Angle::ZERO, Angle::ZERO);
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
            crate::config::AtrStrength::new(2.0),
        ));
        assert!(config_bytes.editor().set(
            crate::config::FloatOutBoyBalanceConfig::ATR_THRESHOLD_UP_FIELD,
            Angle::ZERO,
        ));
        assert!(config_bytes.editor().set(
            crate::config::FloatOutBoyBalanceConfig::ATR_ANGLE_LIMIT_FIELD,
            Angle::from_degrees(5.0),
        ));
        assert!(config_bytes.editor().set(
            crate::config::FloatOutBoyBalanceConfig::ATR_AMPS_ACCEL_RATIO_FIELD,
            crate::config::AtrAmpsRatio::new(5.0),
        ));
        assert!(config_bytes.editor().set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_STRENGTH_FIELD,
            crate::config::TorqueTiltStrength::new(0.1),
        ));
        assert!(config_bytes.editor().set(
            crate::config::FloatOutBoyBalanceConfig::TORQUE_TILT_START_CURRENT_FIELD,
            MotorCurrent::new(Current::from_amps(1.0)),
        ));
        assert!(state.store_serialized_config(config_bytes.as_bytes()));
        state.trail_config = TrailConfigV1 {
            mode,
            load_gain_up_deg_per_m_s2: 0.0,
            load_gain_down_deg_per_m_s2: 0.0,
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
    assert_f32_eq!(hw.r_pack.as_ohms(), state.trail_config.r_pack_default_ohm);
    assert_f32_eq!(
        hw.foc_motor_r.as_ohms(),
        state.motor_config.foc_motor_r.as_ohms()
    );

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
    let sample = crate::package::test_support::stationary_imu_sample(Angle::from_degrees(3.0));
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
            Angle::from_degrees(3.0),
            Angle::ZERO,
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
    let sample = crate::package::test_support::stationary_imu_sample(Angle::from_degrees(3.0));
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
            Angle::from_degrees(3.0),
            Angle::ZERO,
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
        Angle::from_degrees(3.0),
        Angle::ZERO,
        &firmware.motor(),
        TimestampTicks::from_ticks(1_042),
    );
    let handoff_cmd = firmware.commanded_current().current().as_amps();
    assert!(state.trail_allocator_output.emitted_motor.as_amps().abs() > 0.0);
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
    let sample = crate::package::test_support::stationary_imu_sample(Angle::from_degrees(3.0));

    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    state.disable_trail_for_legacy_test();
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
        Angle::from_degrees(3.0),
        Angle::ZERO,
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
    assert!(state.trail_bounds.i_max_motor.as_amps() > 0.0);
    state.handle_imu_control_sample_with_inputs(
        sample,
        Angle::from_degrees(3.0),
        Angle::ZERO,
        &firmware.motor(),
        TimestampTicks::from_ticks(1_022),
    );
    assert!(state.trail_allocator_output.emitted_motor.as_amps().abs() > 0.0);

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

    let _firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    let mut next_cfg = TrailConfigV1::DEFAULT;
    next_cfg.mode = TrailMode::ObserverOnly;
    next_cfg.calibration_id = 777;
    let _ =
        state.prepare_trail_config_update(&next_cfg.encode(), TimestampTicks::from_ticks(1_000));
    assert_eq!(state.trail_session_info().mode, TrailMode::TrailFeel);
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
    retry_state.record_trail_tick_telemetry(&crate::trail::TrailControlCompensationSnapshot {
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
    assert_eq!(pb_state.runtime_board_setpoint, Angle::ZERO);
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
    brk_state.trail_i_fb_filtered = RideCurrent::from_amps(-25.0);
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
    assert!(brk_state.trail_brake_output.theta_brake.as_degrees() <= 0.501);
}

fn phase3_test_firmware(
    erpm: f32,
    v_mps: f32,
    i_motor_a: f32,
    i_batt_a: f32,
    duty: f32,
    v_in_v: f32,
) -> vescpkg_rs::test_support::FirmwareTest {
    let fw = vescpkg_rs::test_support::FirmwareTest::new()
        .with_motor_current_limits(
            MotorCurrentLimit::new(Current::from_amps(60.0)),
            MotorCurrentLimit::new(Current::from_amps(-60.0)),
        )
        .with_input_current_limits(
            InputCurrentLimit::new(Current::from_amps(45.0)),
            InputCurrentLimit::new(Current::from_amps(-35.0)),
        )
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(erpm)),
            VehicleSpeed::new(Speed::from_meters_per_second(v_mps)),
            TotalMotorCurrent::new(Current::from_amps(i_motor_a)),
            InputCurrent::new(Current::from_amps(i_batt_a)),
            DutyCycle::new(SignedRatio::from_ratio_const(duty)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(i_motor_a)))
        .with_battery_current_unfiltered(InputCurrent::new(Current::from_amps(i_batt_a)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(v_in_v)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    fw.set_imu_ready(true);
    fw.set_imu_attitude(Angle::ZERO, Angle::ZERO, Angle::ZERO);
    fw
}

fn phase3_running_state(
    firmware: &vescpkg_rs::test_support::FirmwareTest,
    initial_duty: f32,
    trail_config: TrailConfigV1,
) -> FloatOutBoyPackageState {
    let mut state = FloatOutBoyPackageState::from_persisted_config(
        sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        )
        .with_footpad(FloatOutBoyFootpadSample::new(
            Voltage::from_volts(3.0),
            Voltage::from_volts(3.0),
            FloatOutBoyFootpadState::Both,
        ))
        .with_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(initial_duty))),
    );
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    state.trail_config = trail_config;
    state.trail_active_config = trail_config;
    state
}

fn step_phase3_ticks_dt(
    state: &mut FloatOutBoyPackageState,
    firmware: &vescpkg_rs::test_support::FirmwareTest,
    sample: vescpkg_rs::ImuReadSample,
    pitch: Angle,
    tick_ms: &mut u32,
    (tick_step, count): (u32, usize),
) {
    let tick_step_u16 = u16::try_from(tick_step).expect("test tick step fits u16");
    let elapsed = vescpkg_rs::VescSeconds::from_seconds(f32::from(tick_step_u16) / 10_000.0);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    for _ in 0..count {
        *tick_ms += tick_step;
        state.handle_imu_control_sample_with_inputs(
            sample,
            pitch,
            Angle::ZERO,
            &firmware.motor(),
            TimestampTicks::from_ticks(*tick_ms),
        );
        let _ = crate::package::threads::tick_float_out_boy_main_thread_with_elapsed(
            state,
            &firmware.telemetry(),
            &firmware.imu(),
            &firmware.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(*tick_ms),
            elapsed,
        );
    }
}

fn step_phase3_ticks(
    state: &mut FloatOutBoyPackageState,
    firmware: &vescpkg_rs::test_support::FirmwareTest,
    sample: vescpkg_rs::ImuReadSample,
    pitch: Angle,
    tick_ms: &mut u32,
    count: usize,
) {
    step_phase3_ticks_dt(state, firmware, sample, pitch, tick_ms, (20, count));
}

fn inject_spinup_burst(
    state: &mut FloatOutBoyPackageState,
    mut firmware: vescpkg_rs::test_support::FirmwareTest,
    sample: vescpkg_rs::ImuReadSample,
    tick_ms: &mut u32,
) -> vescpkg_rs::test_support::FirmwareTest {
    for step in 1_u16..=20 {
        let erpm = 2_500.0 + f32::from(step) * 350.0;
        firmware = firmware
            .with_runtime_motor(
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(erpm)),
                VehicleSpeed::new(Speed::from_meters_per_second(3.0)),
                TotalMotorCurrent::new(Current::from_amps(35.0)),
                InputCurrent::new(Current::from_amps(15.0)),
                DutyCycle::new(SignedRatio::from_ratio_const(0.86)),
            )
            .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(35.0)));
        step_phase3_ticks(
            state,
            &firmware,
            sample,
            Angle::from_degrees(-6.0),
            tick_ms,
            1,
        );
    }
    firmware
}

#[test]
fn phase3_unloaded_spinup_cap_limits_drive_preserves_pitch_floor_and_clears_without_duty_drop() {
    let mut firmware = phase3_test_firmware(2_500.0, 3.0, 15.0, 8.0, 0.20, 72.0);
    let cfg = TrailConfigV1 {
        unloaded_spinup_cap_enable: true,
        ..calibrated_trail_config(TrailMode::TrailFeel)
    };
    let mut state = phase3_running_state(&firmware, 0.20, cfg);
    let drive_sample =
        crate::package::test_support::stationary_imu_sample(Angle::from_degrees(-6.0));
    let zero_sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    step_phase3_ticks(
        &mut state,
        &firmware,
        zero_sample,
        Angle::ZERO,
        &mut tick_ms,
        40,
    );
    assert!(!state.trail_unloaded_guard_output.spinup_cap_active);
    assert!(state.trail_bounds.i_max_motor.as_amps() > 50.0);

    firmware = inject_spinup_burst(&mut state, firmware, drive_sample, &mut tick_ms);
    assert_eq!(
        state.all_data_payloads().ride_state().wheelslip(),
        FloatOutBoyWheelSlipState::Detected
    );
    assert!(state.trail_unloaded_guard_output.spinup_cap_active);
    assert!((10.0..=20.0).contains(&state.trail_bounds.i_max_motor.as_amps()));
    assert!(state.trail_bounds.i_min_motor.as_amps() <= -50.0);

    let drive_cmd = state
        .run_trail_feel_imu_control_step(
            state.all_data_payloads().ride_state(),
            Angle::from_degrees(-6.0),
            Angle::from_degrees(-6.0),
            AngularVelocity::ZERO,
            VescSeconds::from_seconds(0.002),
        )
        .current()
        .as_amps();
    assert!(drive_cmd > 0.0 && drive_cmd <= 20.0);

    let mut brake_cmd = 0.0_f32;
    for _ in 0..25 {
        brake_cmd = state
            .run_trail_feel_imu_control_step(
                state.all_data_payloads().ride_state(),
                Angle::from_degrees(10.0),
                Angle::from_degrees(10.0),
                AngularVelocity::ZERO,
                VescSeconds::from_seconds(0.002),
            )
            .current()
            .as_amps();
    }
    assert!(brake_cmd < -25.0);

    // Hold constant ERPM while duty stays > 0.86 (RAW_DUTY_CLEAR remains latched above 0.85).
    firmware = firmware.with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(9_500.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(3.0)),
        TotalMotorCurrent::new(Current::from_amps(12.0)),
        InputCurrent::new(Current::from_amps(6.0)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.86)),
    );
    step_phase3_ticks(
        &mut state,
        &firmware,
        zero_sample,
        Angle::ZERO,
        &mut tick_ms,
        160,
    );
    assert_eq!(
        state.all_data_payloads().ride_state().wheelslip(),
        FloatOutBoyWheelSlipState::Detected
    );
    assert!(!state.trail_unloaded_guard_output.spinup_cap_active);
    assert!(state.trail_bounds.i_max_motor.as_amps() > 50.0);

    // Trigger IMU timeout cleanup and confirm unloaded guard state resets cleanly.
    state.trail_unloaded_guard_output = crate::trail::UnloadedDriveGuardOutput {
        drive_cap_limit: crate::trail::DriveCapLimit::try_new(15.0),
        spinup_cap_active: true,
        airborne_cap_active: false,
        slip_tc_active: false,
    };
    state.check_imu_timeout(
        &firmware.motor(),
        TimestampTicks::from_ticks(tick_ms + 5_000),
    );
    assert!(!state.trail_unloaded_guard_output.spinup_cap_active);
    assert!(state.trail_unloaded_guard_output.drive_cap_limit.is_none());
}

fn phase3_freefall_imu_sample() -> vescpkg_rs::ImuReadSample {
    vescpkg_rs::ImuReadSample::from_parts(
        vescpkg_rs::ImuAcceleration::from_axes(
            vescpkg_rs::ImuAccelerationX::new(vescpkg_rs::AccelerationG::from_g(0.0)),
            vescpkg_rs::ImuAccelerationY::new(vescpkg_rs::AccelerationG::from_g(0.0)),
            vescpkg_rs::ImuAccelerationZ::new(vescpkg_rs::AccelerationG::from_g(0.1)),
        ),
        vescpkg_rs::ImuAngularRate::from_axes(
            vescpkg_rs::ImuAngularRateRoll::new(AngularVelocity::ZERO),
            vescpkg_rs::ImuAngularRatePitch::new(AngularVelocity::ZERO),
            vescpkg_rs::ImuAngularRateYaw::new(AngularVelocity::ZERO),
        ),
        vescpkg_rs::ImuMagneticField::from_axes(
            vescpkg_rs::ImuMagneticFieldX::new(vescpkg_rs::MagneticFluxDensity::ZERO),
            vescpkg_rs::ImuMagneticFieldY::new(vescpkg_rs::MagneticFluxDensity::ZERO),
            vescpkg_rs::ImuMagneticFieldZ::new(vescpkg_rs::MagneticFluxDensity::ZERO),
        ),
        VescSeconds::from_seconds(0.002),
    )
}

fn phase3_with_motor_state(
    firmware: vescpkg_rs::test_support::FirmwareTest,
    erpm: f32,
    v_mps: f32,
    i_dir_a: f32,
    i_batt_a: f32,
    duty: f32,
) -> vescpkg_rs::test_support::FirmwareTest {
    firmware
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(erpm)),
            VehicleSpeed::new(Speed::from_meters_per_second(v_mps)),
            TotalMotorCurrent::new(Current::from_amps(i_dir_a.abs())),
            InputCurrent::new(Current::from_amps(i_batt_a)),
            DutyCycle::new(SignedRatio::from_ratio_const(duty)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(i_dir_a)))
        .with_battery_current_unfiltered(InputCurrent::new(Current::from_amps(i_batt_a)))
}

#[test]
fn phase3_airborne_iq_cap_ignores_short_glitch_engages_in_air_and_ramps_on_touchdown() {
    let firmware = phase3_test_firmware(2_000.0, 4.0, 15.0, 8.0, 0.25, 72.0);
    // Intentionally keep `gains_enable: false` to verify airborne cap works independently.
    let cfg = TrailConfigV1 {
        gains_enable: false,
        airborne_iq_cap_enable: true,
        ..calibrated_trail_config(TrailMode::TrailFeel)
    };
    let mut state = phase3_running_state(&firmware, 0.25, cfg);
    let mut tick_ms = 1_000_u32;
    let freefall_sample = phase3_freefall_imu_sample();
    let grounded_sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);

    step_phase3_ticks(
        &mut state,
        &firmware,
        freefall_sample,
        Angle::ZERO,
        &mut tick_ms,
        10,
    );
    assert_eq!(
        state.trail_landing_output.phase,
        crate::trail::LandingPhase::Grounded
    );
    assert!(!state.trail_unloaded_guard_output.airborne_cap_active);
    assert!(state.trail_bounds.i_max_motor.as_amps() > 50.0);

    step_phase3_ticks(
        &mut state,
        &firmware,
        freefall_sample,
        Angle::ZERO,
        &mut tick_ms,
        25,
    );
    assert_eq!(
        state.trail_landing_output.phase,
        crate::trail::LandingPhase::InAir
    );
    assert!(state.trail_unloaded_guard_output.airborne_cap_active);
    assert!((10.0..=20.0).contains(&state.trail_bounds.i_max_motor.as_amps()));
    assert!(state.trail_bounds.i_min_motor.as_amps() <= -50.0);

    // Mid-air duty pushback / high duty must not disarm the airborne detector or release the cap.
    // Hold 0.90 duty long enough for the 1 Hz duty EMA to exceed duty_pushback_threshold so the
    // runtime genuinely enters PushbackDuty while InAir and keeps the airborne cap active.
    let duty_firmware = firmware.with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_000.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
        TotalMotorCurrent::new(Current::from_amps(15.0)),
        InputCurrent::new(Current::from_amps(8.0)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.90)),
    );
    step_phase3_ticks(
        &mut state,
        &duty_firmware,
        freefall_sample,
        Angle::ZERO,
        &mut tick_ms,
        240,
    );
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackDuty
    );
    assert_eq!(
        state.trail_landing_output.phase,
        crate::trail::LandingPhase::InAir
    );
    assert!(state.trail_unloaded_guard_output.airborne_cap_active);
    assert!((10.0..=20.0).contains(&state.trail_bounds.i_max_motor.as_amps()));

    // Mid-release on touchdown must ramp smoothly after soft ground recovery (150 ms = 75 ticks)
    // rather than snapping immediately to full limits.
    step_phase3_ticks(
        &mut state,
        &duty_firmware,
        grounded_sample,
        Angle::ZERO,
        &mut tick_ms,
        90,
    );
    assert!(state.trail_unloaded_guard_output.airborne_cap_active);
    assert!(
        (16.0..50.0).contains(&state.trail_bounds.i_max_motor.as_amps()),
        "expected intermediate touchdown release cap, got {}",
        state.trail_bounds.i_max_motor.as_amps()
    );

    step_phase3_ticks(
        &mut state,
        &duty_firmware,
        grounded_sample,
        Angle::ZERO,
        &mut tick_ms,
        90,
    );
    assert!(!state.trail_unloaded_guard_output.airborne_cap_active);
    assert!(state.trail_bounds.i_max_motor.as_amps() > 50.0);
}

#[track_caller]
fn assert_early_hv_pushback(state: &FloatOutBoyPackageState, expected_active: bool) {
    let adj = state.all_data_payloads().ride_state().setpoint_adjustment();
    if expected_active {
        assert_eq!(adj, FloatOutBoySetpointAdjustment::PushbackHighVoltage);
        assert!(state.trail_early_hv_status.is_active());
    } else {
        assert_ne!(adj, FloatOutBoySetpointAdjustment::PushbackHighVoltage);
        assert!(!state.trail_early_hv_status.is_active());
    }
}

#[test]
fn phase3_early_hv_pushback_engages_before_hard_hv_and_recovers_cleanly() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, 0.0, 0.20, 74.7);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: false,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let early_threshold_v = hard_hv_v - 2.0;
    let hysteresis_band_v = early_threshold_v - 0.25;
    let early_v = hard_hv_v - 0.8;
    let recovered_v = hard_hv_v - 4.5;
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(early_v)));
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 10);
    assert_early_hv_pushback(&state, false);

    // Flush Voc below the hysteresis floor before enabling, then cruise inside
    // [early_threshold_v - 0.5, early_threshold_v] for 0.6 s to verify debounce stays fresh.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(recovered_v)));
    step_phase3_ticks(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        100,
    );
    state.trail_config.early_hv_pushback_enable = true;
    state.trail_active_config = state.trail_config;
    firmware =
        firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hysteresis_band_v)));
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(
        early_threshold_v + 0.1,
    )));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 1);
    assert_early_hv_pushback(&state, false);

    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(early_v)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 40);
    assert_early_hv_pushback(&state, true);
    assert!(state.runtime_board_setpoint.as_degrees() > 0.05);
    assert!(state.trail_bounds.i_min_motor.as_amps() <= -50.0);

    // Dipping into [early_threshold_v - 0.5, early_threshold_v] holds pushback latched cleanly.
    firmware =
        firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hysteresis_band_v)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 80);
    assert_early_hv_pushback(&state, true);

    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(recovered_v)));
    step_phase3_ticks(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        600,
    );
    assert_early_hv_pushback(&state, false);
    assert!(state.runtime_board_setpoint.as_degrees().abs() < 0.05);
}

#[test]
fn phase3_early_hv_does_not_mask_cell_under_voltage_during_tight_regen() {
    let firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -2.0, 0.20, 68.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let mut config = crate::config::FLOAT_OUT_BOY_DEFAULT_CONFIG;
    config[271] = 1;
    assert!(crate::package::set_float_out_boy_custom_config_for_test(
        &mut state, &config
    ));
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(30.0)),
        InputCurrent::new(Current::from_amps(-0.5)),
    );
    state
        .bms
        .initialize_start_epoch(TimestampTicks::from_ticks(0));
    state.record_bms_sample(
        vescpkg_rs::BmsSample::try_from_telemetry(2.0, 3.2, 25, 25, 30, 0.0)
            .expect("finite BMS sample"),
    );
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 10);
    assert!(
        state
            .bms_faults_for_test()
            .contains(vescpkg_rs::BmsFaults::CELL_UNDER_VOLTAGE)
    );
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackLowVoltage
    );
    assert!(!state.trail_early_hv_status.is_active());
}

#[test]
fn phase3_early_hv_timer_isolated_from_duty_gate_preemption_and_hard_hv() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, 0.0, 0.03, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.03,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let early_threshold_v = hard_hv_v - 2.0;
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Dwell 0.6 s in the lower half of the Early HV band while duty <= 0.05; timer stays reset.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(
        early_threshold_v + 0.1,
    )));
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    assert_early_hv_pushback(&state, false);

    // Enabling duty > 0.05 starts a fresh 0.5 s Early HV debounce instead of instant tiltback.
    firmware = firmware.with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_500.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(3.5)),
        TotalMotorCurrent::new(Current::from_amps(-10.0)),
        InputCurrent::new(Current::from_amps(0.0)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.20)),
    );
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 15);
    assert!(state.all_data_payloads().duty_cycle().ratio().as_ratio() > 0.05);
    assert_early_hv_pushback(&state, false);

    // Holding duty > 0.05 in the lower band engages Early HV after 0.5 s while keeping Hard HV fresh.
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    assert_early_hv_pushback(&state, true);
    let setpoint_before_hard_crossing = state.runtime_board_setpoint.as_degrees();

    // Crossing just above Hard HV (< +1 V) preserves active Early HV tiltback instead of
    // unwinding to zero while keeping stock Hard HV's own 0.5 s debounce timer fresh.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 0.2)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 2);
    assert_early_hv_pushback(&state, true);
    assert!(state.runtime_board_setpoint.as_degrees() >= setpoint_before_hard_crossing - 1.0e-3);
    assert!(!state.high_voltage_ticks.older_than(
        TimestampTicks::from_ticks(tick_ms),
        VescSeconds::from_seconds(0.5)
    ));

    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
    );
    assert!(!state.trail_early_hv_status.is_active());
}

#[test]
fn phase3_hard_hv_exit_holds_early_hv_without_debounce_unwind() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, 0.0, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Enter Hard HV immediately (> +1 V above Hard HV threshold).
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 1.1)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 5);
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
    );
    assert!(!state.trail_early_hv_status.is_active());

    // Easing back from Hard HV into the lower hysteresis band below the immediate threshold
    // (volt_frac < 0.5 and estimator settled below early_threshold_v + 0.5*span) must stay
    // active purely via PostHardHvHold without resetting for 0.5 s or dropping setpoint toward 0.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 2.2)));
    // Settle estimator cleanly into the hysteresis band while verifying each tick holds pushback.
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 10),
    );
    assert!(
        state
            .trail_voc_est
            .is_some_and(|v_oc| v_oc.as_volts() < hard_hv_v - 1.5),
        "expected estimator below immediate band, got {:?}",
        state.trail_voc_est
    );
    let setpoint_before_drop = state.runtime_board_setpoint.as_degrees().abs();
    assert_early_hv_pushback(&state, true);
    // One more tick strictly below immediate threshold must preserve tiltback and not sag.
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 1);
    assert_early_hv_pushback(&state, true);
    assert!(state.runtime_board_setpoint.as_degrees().abs() >= setpoint_before_drop);

    // Dropping well below the hysteresis clear voltage releases Early HV cleanly.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 4.5)));
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 40),
    );
    assert_early_hv_pushback(&state, false);
}

#[test]
fn phase3_early_hv_triggers_before_esc_regen_cutoff_and_derates_margin() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -2.0, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let cut_start_v = hard_hv_v - 4.0;
    let cut_end_v = hard_hv_v - 2.5;
    state.record_regen_cut_thresholds(
        Voltage::from_volts(cut_start_v),
        Voltage::from_volts(cut_end_v),
    );
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(40.0)),
        InputCurrent::new(Current::from_amps(-20.0)),
    );
    // Verify the shortened voltage band triggers inside [cut_start_v, cut_end_v) well before
    // zero-regen cut_end_v (1.5 V span -> cut_start_v + 0.9 V sits at 60% of the cut span).
    firmware =
        firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(cut_start_v + 0.9)));
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 15);
    assert_early_hv_pushback(&state, true);

    // Near cut_end_v (zero regen remaining) stays active as well.
    firmware =
        firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(cut_end_v - 0.05)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 15);
    assert_early_hv_pushback(&state, true);
}

#[test]
fn phase3_early_hv_debounce_does_not_suppress_active_speed_pushback() {
    let mut firmware = phase3_test_firmware(2_500.0, 5.0, -10.0, 0.0, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    crate::package::test_support::edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::SPEED_PUSHBACK_THRESHOLD_FIELD,
            vescpkg_rs::WireByte::new(10),
        ));
    });
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(
        hard_hv_v - 2.0 + 0.1,
    )));
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 15);
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackSpeed
    );
    assert!(!state.trail_early_hv_status.is_active());

    // Continuing through the 0.5 s Early HV debounce promotes speed pushback cleanly to Early HV.
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    assert_early_hv_pushback(&state, true);
}

fn step_phase3_regen_ticks(
    state: &mut FloatOutBoyPackageState,
    firmware: vescpkg_rs::test_support::FirmwareTest,
    (erpm, v_mps, i_dir_a, i_batt_a, duty): (f32, f32, f32, f32, f32),
    sample: vescpkg_rs::ImuReadSample,
    pitch: Angle,
    tick_ms: &mut u32,
    count: usize,
) -> vescpkg_rs::test_support::FirmwareTest {
    let firmware = phase3_with_motor_state(firmware, erpm, v_mps, i_dir_a, i_batt_a, duty);
    step_phase3_ticks(state, &firmware, sample, pitch, tick_ms, count);
    firmware
}

#[test]
fn phase3_early_hv_detects_unexposed_esc_regen_cutoff_on_stock_fw() {
    let mut firmware = phase3_test_firmware(3_500.0, 7.0, -10.0, -5.0, 0.15, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.15,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let pitch = Angle::from_degrees(8.0);
    let sample = crate::package::test_support::stationary_imu_sample(pitch);
    for _ in 0..500 {
        state.update_balance_filter(sample);
    }
    let mut tick_ms = 1_000_u32;
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 3.5)));
    step_phase3_ticks(&mut state, &firmware, sample, pitch, &mut tick_ms, 45);

    // Healthy braking (-10 A, -5 A), negative-I_batt mismatch (-1 A, -2 A), and sustained
    // motoring current (positive directional or battery current) must all stay inactive.
    for (i_dir, i_batt, count) in [
        (-10.0, -5.0, 40),
        (-1.0, -2.0, 40),
        (8.0, 3.0, 40),
        (8.0, 0.0, 40),
        (-1.0, 3.0, 40),
    ] {
        firmware = step_phase3_regen_ticks(
            &mut state,
            firmware,
            (3_500.0, 7.0, i_dir, i_batt, 0.35),
            sample,
            pitch,
            &mut tick_ms,
            count,
        );
        assert_early_hv_pushback(&state, false);
    }

    // 58 ms mismatch (< 60 ms; 1st sample arms dwell at 0 + 29*2ms = 58 ms) -> 2 ms
    // interruption -> 58 ms mismatch stays inactive; +2 ms engages.
    for (i_dir, i_batt, count) in [(-1.0, 0.0, 30), (-1.0, -2.0, 1), (-1.0, 0.0, 30)] {
        firmware = step_phase3_regen_ticks(
            &mut state,
            firmware,
            (3_500.0, 7.0, i_dir, i_batt, 0.35),
            sample,
            pitch,
            &mut tick_ms,
            count,
        );
        assert_early_hv_pushback(&state, false);
    }
    step_phase3_ticks(&mut state, &firmware, sample, pitch, &mut tick_ms, 1);
    assert_early_hv_pushback(&state, true);

    // Restoring healthy braking while still at duty 0.35 clears Early HV cleanly.
    let zero_sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    for _ in 0..500 {
        state.update_balance_filter(zero_sample);
    }
    let _ = step_phase3_regen_ticks(
        &mut state,
        firmware,
        (3_500.0, 7.0, -10.0, -5.0, 0.35),
        zero_sample,
        Angle::ZERO,
        &mut tick_ms,
        600,
    );
    assert_early_hv_pushback(&state, false);
    assert!(state.runtime_board_setpoint.as_degrees().abs() < 0.05);
}

#[test]
fn phase3_early_hv_regen_cutoff_handles_reverse_travel() {
    let mut rev_fw = phase3_test_firmware(-3_500.0, -7.0, 10.0, -5.0, 0.15, 70.0);
    let mut rev_state = phase3_running_state(
        &rev_fw,
        0.15,
        TrailConfigV1 {
            gains_enable: false,
            airborne_iq_cap_enable: false,
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        rev_state.serialized_config.high_voltage_threshold(),
        rev_state.motor_config.battery_cell_count,
    )
    .as_volts();
    let rev_sample = crate::package::test_support::stationary_imu_sample(Angle::from_degrees(-8.0));
    for _ in 0..500 {
        rev_state.update_balance_filter(rev_sample);
    }
    let mut tick_ms = 1_000_u32;
    rev_fw = rev_fw.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 3.5)));
    step_phase3_ticks(
        &mut rev_state,
        &rev_fw,
        rev_sample,
        Angle::from_degrees(-8.0),
        &mut tick_ms,
        45,
    );
    // Gentle reverse braking (`iq = +3 A`, `i_batt = -0.5 A`): must NOT false-trigger.
    rev_fw = phase3_with_motor_state(rev_fw, -3_500.0, -7.0, 3.0, -0.5, 0.35);
    step_phase3_ticks(
        &mut rev_state,
        &rev_fw,
        rev_sample,
        Angle::from_degrees(-8.0),
        &mut tick_ms,
        40,
    );
    assert_early_hv_pushback(&rev_state, false);

    // Reverse ESC regen cutoff (`iq = +1 A`, `i_batt = 0 A` for >= 60 ms): DOES trigger.
    rev_fw = phase3_with_motor_state(rev_fw, -3_500.0, -7.0, 1.0, 0.0, 0.35);
    step_phase3_ticks(
        &mut rev_state,
        &rev_fw,
        rev_sample,
        Angle::from_degrees(-8.0),
        &mut tick_ms,
        35,
    );
    assert_early_hv_pushback(&rev_state, true);
}

#[test]
fn phase3_early_hv_regen_cutoff_excluded_in_freefall_when_enabled_alone() {
    let mut air_fw = phase3_test_firmware(3_500.0, 7.0, -10.0, -5.0, 0.15, 70.0);
    let mut air_state = phase3_running_state(
        &air_fw,
        0.15,
        TrailConfigV1 {
            gains_enable: false,
            airborne_iq_cap_enable: false,
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        air_state.serialized_config.high_voltage_threshold(),
        air_state.motor_config.battery_cell_count,
    )
    .as_volts();
    air_fw = air_fw.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 3.5)));
    let ground_sample =
        crate::package::test_support::stationary_imu_sample(Angle::from_degrees(8.0));
    air_fw.set_imu_acceleration(ground_sample.acceleration());
    for _ in 0..500 {
        air_state.update_balance_filter(ground_sample);
    }
    let mut tick_ms = 1_000_u32;
    let pitch = Angle::from_degrees(8.0);
    step_phase3_ticks(
        &mut air_state,
        &air_fw,
        ground_sample,
        pitch,
        &mut tick_ms,
        45,
    );

    // Prime 58 ms of grounded mismatch, then simulate VESC's exact liftoff race:
    // main-loop `imu` sees the first low-g (or non-finite) sample while the fast latch
    // still contains a grounded sample recorded before the next callback cycle.
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let nan_accel = vescpkg_rs::ImuAcceleration::from_axes(
        vescpkg_rs::ImuAccelerationX::new(vescpkg_rs::AccelerationG::from_g(f32::NAN)),
        vescpkg_rs::ImuAccelerationY::new(vescpkg_rs::AccelerationG::from_g(0.0)),
        vescpkg_rs::ImuAccelerationZ::new(vescpkg_rs::AccelerationG::from_g(1.0)),
    );
    for (boundary_accel, expect_active) in [
        (phase3_freefall_imu_sample().acceleration(), false),
        (nan_accel, false),
        (ground_sample.acceleration(), true),
    ] {
        air_fw.set_imu_acceleration(ground_sample.acceleration());
        air_fw = step_phase3_regen_ticks(
            &mut air_state,
            air_fw,
            (3_500.0, 7.0, -1.0, 0.0, 0.35),
            ground_sample,
            pitch,
            &mut tick_ms,
            30,
        );
        assert_early_hv_pushback(&air_state, false);

        tick_ms += 20;
        air_state.handle_imu_control_sample_with_inputs(
            ground_sample,
            pitch,
            Angle::ZERO,
            &air_fw.motor(),
            TimestampTicks::from_ticks(tick_ms),
        );
        air_fw.set_imu_acceleration(boundary_accel);
        let _ = tick_float_out_boy_main_thread_with(
            &mut air_state,
            &air_fw.telemetry(),
            &air_fw.imu(),
            &air_fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(tick_ms),
        );
        assert_early_hv_pushback(&air_state, expect_active);
    }

    // Continuing freefall confirms `InAir` and keeps Early HV suppressed.
    air_fw.set_imu_acceleration(phase3_freefall_imu_sample().acceleration());
    step_phase3_ticks(
        &mut air_state,
        &air_fw,
        phase3_freefall_imu_sample(),
        pitch,
        &mut tick_ms,
        35,
    );
    assert_eq!(
        air_state.trail_landing_output.phase,
        crate::trail::LandingPhase::InAir
    );
    assert_early_hv_pushback(&air_state, false);
}

#[test]
fn phase3_low_voltage_ignores_nan_battery_voltage() {
    let firmware = phase3_test_firmware(1_500.0, 3.5, 0.0, 0.0, 0.20, f32::NAN);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: false,
            ..TrailConfigV1::DEFAULT
        },
    );
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 10);
    assert_ne!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackLowVoltage
    );
}

#[test]
fn phase3_post_vibration_drive_cap_clamps_motor_tone_during_airborne_cap() {
    let firmware = phase3_test_firmware(2_000.0, 4.0, 15.0, 8.0, 0.30, 74.7);
    let mut state = phase3_running_state(
        &firmware,
        0.30,
        TrailConfigV1 {
            airborne_iq_cap_enable: true,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let freefall_sample = phase3_freefall_imu_sample();
    let mut tick_ms = 1_000_u32;
    step_phase3_ticks(
        &mut state,
        &firmware,
        freefall_sample,
        Angle::ZERO,
        &mut tick_ms,
        25,
    );
    assert!(state.trail_unloaded_guard_output.airborne_cap_active);
    let cap_a = state.trail_bounds.i_max_motor.as_amps();
    assert!((10.0..=20.0).contains(&cap_a));

    // Request current near the cap with a strong +15 A motor tone pulse; apply_motor_control
    // must clamp the final post-tone drive command to `trail_bounds.i_max_motor`.
    state.motor_control.play_tone(
        vescpkg_rs::Frequency::from_hertz(250.0),
        MotorCurrent::new(Current::from_amps(15.0)),
        vescpkg_rs::prelude::SampleRate::from_hertz(1_000.0),
    );
    state.motor_control.set_tone_phase_for_test(2, 1);
    state.request_motor_current(MotorCurrent::new(Current::from_amps(cap_a - 2.0)));
    assert!(state.apply_motor_control(
        &firmware.motor(),
        FloatOutBoyRunState::Running,
        TimestampTicks::from_ticks(tick_ms),
    ));
    let emitted_a = firmware.commanded_current().current().as_amps();
    assert!(
        emitted_a <= cap_a + 1.0e-4,
        "post-tone current {emitted_a} A exceeded airborne drive cap {cap_a} A"
    );
}

#[test]
fn phase3_startup_trail_config_load_does_not_clobber_runtime_update() {
    let _firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let stale_cfg = TrailConfigV1 {
        mode: TrailMode::Disabled,
        hv_margin_v: 1.5,
        ..TrailConfigV1::DEFAULT
    };
    let stale_eeprom = vescpkg_rs::test_support::with_firmware_effects(|effects| {
        assert!(crate::trail::store_persisted_trail_config(
            effects, &stale_cfg
        ));
        crate::trail::load_persisted_trail_config(effects)
    });

    let mut state = FloatOutBoyPackageState::default();
    let runtime_cfg = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        early_hv_pushback_enable: true,
        hv_margin_v: 3.0,
        ..TrailConfigV1::DEFAULT
    };
    let payload = runtime_cfg.encode();
    let (prepared, _persist_now, status) =
        state.prepare_trail_config_update(&payload, TimestampTicks::from_ticks(1_000));
    assert_eq!(prepared, runtime_cfg);
    assert_ne!(
        status,
        crate::trail::TrailConfigAckStatus::RejectedInvalidPayload
    );

    assert!(!state.apply_persisted_trail_config_if_current(&stale_eeprom, 0));
    assert_eq!(state.trail_config(), runtime_cfg);
}

#[test]
fn phase3_low_regen_limit_alone_debounces_and_negative_duty_engages_early_hv() {
    let firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -1.5, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(40.0)),
        InputCurrent::new(Current::from_amps(-0.8)),
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Low regen limit (`eff_regen_max_a <= 1.0 && i_batt < -0.5`) alone at nominal voltage
    // debounces instead of jumping to immediate tiltback on the first ticks.
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 10);
    assert_early_hv_pushback(&state, false);

    // Holding the low regen limit past the 0.5 s debounce engages Early HV cleanly.
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    assert_early_hv_pushback(&state, true);
    drop(firmware);

    // Separately verify that reverse firmware duty (`mc_get_duty_cycle_now() == -0.20`)
    // filters through `.magnitude()` into a positive `duty_cycle > 0.05` from zero init
    // and passes both Early HV and Hard HV gates with Hard HV precedence intact.
    let neg_fw = phase3_test_firmware(-1_500.0, -3.5, 10.0, 0.0, -0.20, hard_hv_v - 0.5);
    let mut neg_state = phase3_running_state(
        &neg_fw,
        0.0,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let mut neg_tick_ms = 1_000_u32;
    step_phase3_ticks_dt(
        &mut neg_state,
        &neg_fw,
        sample,
        Angle::ZERO,
        &mut neg_tick_ms,
        (100, 80),
    );
    assert!(
        neg_state
            .all_data_payloads()
            .duty_cycle()
            .ratio()
            .as_ratio()
            > 0.05
    );
    assert_early_hv_pushback(&neg_state, true);

    let neg_hard_fw =
        neg_fw.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 1.5)));
    step_phase3_ticks(
        &mut neg_state,
        &neg_hard_fw,
        sample,
        Angle::ZERO,
        &mut neg_tick_ms,
        2,
    );
    assert_eq!(
        neg_state
            .all_data_payloads()
            .ride_state()
            .setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
    );
    assert!(!neg_state.trail_early_hv_status.is_active());
}

#[test]
fn phase3_hard_hv_window_yields_to_cell_low_voltage_and_retains_early_hv_angle() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, 0.0, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let mut config = crate::config::FLOAT_OUT_BOY_DEFAULT_CONFIG;
    config[271] = 1;
    assert!(crate::package::set_float_out_boy_custom_config_for_test(
        &mut state, &config
    ));
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Ramp Early HV well past 25% of full HV tiltback angle (volt_frac = 0.8 -> 85% target).
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 0.4)));
    step_phase3_ticks(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        900,
    );
    assert_early_hv_pushback(&state, true);
    let full_hv_deg = state
        .serialized_config
        .high_voltage_pushback_angle()
        .as_degrees();
    let pre_hard_angle = state.runtime_board_setpoint.as_degrees();
    assert!(
        pre_hard_angle > full_hv_deg * 0.25 + 0.5,
        "expected Early HV setpoint {pre_hard_angle} > 25% of {full_hv_deg} + 0.5 deg"
    );

    // Crossing just above Hard HV (< +1 V) even when `early.frac` drops to 0.0 (`hv_margin_v = 0`)
    // must retain at least the active Early HV angle instead of dropping back toward 25% of full
    // HV tiltback during the 0.5 s debounce window.
    state.trail_config.hv_margin_v = 0.0;
    state.trail_active_config.hv_margin_v = 0.0;
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 0.2)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 15);
    assert_early_hv_pushback(&state, true);
    assert!(
        state.runtime_board_setpoint.as_degrees() >= pre_hard_angle - 1.0e-3,
        "Hard HV debounce window unwound Early HV angle from {pre_hard_angle} to {}",
        state.runtime_board_setpoint.as_degrees()
    );

    // A simultaneous BMS cell undervoltage fault during the Hard HV 0.5 s debounce window
    // must preempt Early HV continuation so PushbackLowVoltage wins.
    state
        .bms
        .initialize_start_epoch(TimestampTicks::from_ticks(0));
    state.record_bms_sample(
        vescpkg_rs::BmsSample::try_from_telemetry(2.0, 3.2, 25, 25, 30, 0.0)
            .expect("finite BMS sample"),
    );
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 2);
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackLowVoltage
    );
}

#[test]
fn phase3_immediate_early_hv_tiltback_promotes_over_speed_pushback() {
    let mut firmware = phase3_test_firmware(2_500.0, 5.0, -10.0, 0.0, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    crate::package::test_support::edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::SPEED_PUSHBACK_THRESHOLD_FIELD,
            vescpkg_rs::WireByte::new(10),
        ));
    });
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Enter active PushbackSpeed first.
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 15);
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackSpeed
    );

    // Jumping into the upper half of the Early HV band (volt_frac >= 0.5) triggers immediate
    // Early HV tiltback, which must promote over active speed pushback right away.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 0.5)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 10);
    assert_early_hv_pushback(&state, true);
}

#[test]
fn phase3_regen_starvation_disabled_when_cutoff_thresholds_known_and_resets_on_gap() {
    let mut firmware = phase3_test_firmware(3_500.0, 7.0, -10.0, -5.0, 0.15, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.15,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let pitch = Angle::from_degrees(8.0);
    let sample = crate::package::test_support::stationary_imu_sample(pitch);
    for _ in 0..500 {
        state.update_balance_filter(sample);
    }
    let mut tick_ms = 1_000_u32;
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 3.5)));
    step_phase3_ticks(&mut state, &firmware, sample, pitch, &mut tick_ms, 45);

    // 1) An unsampled gap > 25 ms (`elapsed = 0.040 s`) resets the 60 ms regen-starved dwell
    //    instead of counting the gap toward continuous starvation.
    firmware = phase3_with_motor_state(firmware, 3_500.0, 7.0, -1.0, 0.0, 0.35);
    step_phase3_ticks(&mut state, &firmware, sample, pitch, &mut tick_ms, 20);
    assert_early_hv_pushback(&state, false);
    tick_ms += 400;
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let snapshot = crate::package::state::snapshot_motor_runtime(&firmware.telemetry());
    let _ = state.refresh_main_loop_runtime_state_elapsed(
        &snapshot,
        &firmware.imu(),
        &firmware.motor(),
        (adc, adc),
        TimestampTicks::from_ticks(tick_ms),
        VescSeconds::from_seconds(0.040),
    );
    assert_early_hv_pushback(&state, false);
    step_phase3_ticks(&mut state, &firmware, sample, pitch, &mut tick_ms, 20);
    assert_early_hv_pushback(&state, false);

    // 2) Once valid ESC regen-cutoff thresholds are known, inferred regen-starvation dwell is
    //    disabled well below cut_start_v.
    state.record_regen_cut_thresholds(
        Voltage::from_volts(hard_hv_v - 2.0),
        Voltage::from_volts(hard_hv_v - 0.5),
    );
    step_phase3_ticks(&mut state, &firmware, sample, pitch, &mut tick_ms, 50);
    assert_early_hv_pushback(&state, false);
}

#[test]
fn phase3_voltage_jump_above_hard_hv_engages_immediate_early_hv_and_zero_angle_keeps_telemetry() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -5.0, 0.25, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.25,
        TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            ..TrailConfigV1::DEFAULT
        },
    );
    let hard_hv_v = super::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Settle below Early HV so both timers are freshly reset.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 4.0)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 10);
    assert_early_hv_pushback(&state, false);

    // Jump directly into (hard_hv_v, hard_hv_v + 1.0] before 0.5 s Hard HV debounce expires:
    // Early HV must engage immediately rather than being suppressed for 0.5 s.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 0.5)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 2);
    assert_early_hv_pushback(&state, true);

    // Zero high_voltage_pushback_angle configured from an Inactive state must still activate
    // Early HV telemetry and adjustment when entering the HV band cleanly.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 4.0)));
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    assert_early_hv_pushback(&state, false);
    crate::package::test_support::edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::HIGH_VOLTAGE_PUSHBACK_ANGLE_FIELD,
            Angle::ZERO,
        ));
    });
    let setpoint_before_zero_hv = state.runtime_board_setpoint.as_degrees().abs();
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 0.5)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 2);
    assert_early_hv_pushback(&state, true);
    assert!(state.runtime_board_setpoint.as_degrees().abs() <= setpoint_before_zero_hv);
}

#[test]
fn phase3_hard_hv_window_honors_elapsed_early_hv_debounce() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -1.5, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 0.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(40.0)),
        InputCurrent::new(Current::from_amps(-0.8)),
    );
    let hard_hv_v = super::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Start low-regen-limit Early HV debounce below Hard HV for 0.40 s (< 0.50 s).
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 4.0)));
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 20),
    );
    assert_early_hv_pushback(&state, false);

    // Climb into the Hard HV debounce window (hard_hv_v, hard_hv_v + 1.0]. With hv_margin_v == 0.0,
    // Early HV remains in EarlyHvTrigger::Debouncing, so crossing 0.50 s on trail_early_hv_ticks
    // (~0.16 s later, well before the 0.50 s Hard HV timer expires) must engage tiltback.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 0.5)));
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 8),
    );
    assert_early_hv_pushback(&state, true);
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
    );
    assert!(
        state.runtime_board_setpoint.as_degrees().abs() > 0.0,
        "elapsed Early HV debounce must drive non-zero tiltback inside the Hard HV window"
    );
}

#[test]
fn phase3_hv_margin_zero_preserves_esc_regen_cutoff_ramp_and_nan_voltage_clears_early_hv() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -1.5, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 0.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = super::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    state.record_regen_cut_thresholds(
        Voltage::from_volts(hard_hv_v - 4.0),
        Voltage::from_volts(hard_hv_v - 2.0),
    );
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Even with hv_margin_v == 0.0, a known ESC regen-cutoff band below Hard HV must still
    // compute non-zero volt_frac and trigger immediate Early HV near cut_end_v.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 2.2)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 2);
    assert_early_hv_pushback(&state, true);

    // Non-finite bus voltage must clear Early HV hysteresis rather than pinning it indefinitely.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(f32::NAN)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 2);
    assert_early_hv_pushback(&state, false);
}

#[test]
fn phase3_hard_hv_debounce_preserves_hv_alert_over_speed_pushback() {
    let mut firmware = phase3_test_firmware(2_500.0, 5.0, -10.0, -1.5, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 0.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(40.0)),
        InputCurrent::new(Current::from_amps(-0.8)),
    );
    crate::package::test_support::edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::SPEED_PUSHBACK_THRESHOLD_FIELD,
            vescpkg_rs::WireByte::new(10),
        ));
    });
    let hard_hv_v = super::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Above hard_hv_v inside the 0.5 s Hard HV debounce window while speed exceeds threshold
    // and Early HV is also debouncing: Hard HV must keep precedence (adjustment None, HV alert)
    // instead of yielding to speed pushback.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 0.5)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 5);
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );
    assert_eq!(
        state.all_data_payloads().beep_reason(),
        crate::protocol::FloatOutBoyBeepReason::HighVoltage
    );
}

#[test]
fn phase3_first_running_tick_and_hard_hv_handoff_preserve_debounce_and_retained_angle() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -1.5, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 0.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(40.0)),
        InputCurrent::new(Current::from_amps(-0.8)),
    );
    let hard_hv_v = super::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);

    // 1) Even when starting at a large system timestamp on the very first Running tick with a
    // low regen limit, Early HV must wait 0.5 s rather than treating timestamp 0 as elapsed.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 4.0)));
    let mut tick_ms = 50_000_u32;
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 1);
    assert_early_hv_pushback(&state, false);
    assert_ne!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
    );

    // After 0.52 s of sustained Running ticks, debounce completes and engages Early HV.
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 26),
    );
    assert_early_hv_pushback(&state, true);
    drop(firmware);

    // 2) After Hard HV commands full angle, dropping into the Early HV hysteresis band must
    // not step the target angle down below the retained Hard HV angle before hysteresis clears.
    let mut handoff_fw = phase3_test_firmware(1_500.0, 3.5, -10.0, -2.0, 0.20, 74.7);
    let mut handoff_state = phase3_running_state(
        &handoff_fw,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let full_hv_deg = handoff_state
        .serialized_config
        .high_voltage_pushback_angle()
        .as_degrees();
    let handoff_hard_v = super::imu_runtime::pack_voltage_threshold(
        handoff_state.serialized_config.high_voltage_threshold(),
        handoff_state.motor_config.battery_cell_count,
    )
    .as_volts();
    let mut h_ticks = 1_000_u32;
    handoff_fw =
        handoff_fw.with_input_voltage(InputVoltage::new(Voltage::from_volts(handoff_hard_v + 1.2)));
    step_phase3_ticks_dt(
        &mut handoff_state,
        &handoff_fw,
        sample,
        Angle::ZERO,
        &mut h_ticks,
        (200, 150),
    );
    let retained_hard_hv_deg = handoff_state.runtime_board_setpoint.as_degrees().abs();
    assert!(
        retained_hard_hv_deg > full_hv_deg * 0.45,
        "expected Hard HV pushback > 45% of {full_hv_deg}, got {retained_hard_hv_deg}"
    );

    // Step below Hard HV into Early HV hysteresis where scale alone (~0.29 * full_hv_deg) is
    // strictly below the retained Hard HV angle.
    handoff_fw =
        handoff_fw.with_input_voltage(InputVoltage::new(Voltage::from_volts(handoff_hard_v - 1.9)));
    step_phase3_ticks_dt(
        &mut handoff_state,
        &handoff_fw,
        sample,
        Angle::ZERO,
        &mut h_ticks,
        (200, 10),
    );
    assert_early_hv_pushback(&handoff_state, true);
    assert!(
        handoff_state.runtime_board_setpoint.as_degrees().abs() >= retained_hard_hv_deg - 0.05,
        "retained Hard HV angle must prevent downward slew during Early HV handoff: got {} vs {}",
        handoff_state.runtime_board_setpoint.as_degrees(),
        retained_hard_hv_deg
    );
}

#[test]
fn phase3_regen_cutoff_dwell_starts_on_first_qualifying_sample_and_resets_on_motor_config_change() {
    let mut firmware = phase3_test_firmware(3_500.0, 7.0, -10.0, -5.0, 0.15, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.15,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 0.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = super::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 3.5)));

    // Command strong braking via pitch >= 8 deg so balance loop demands < -8 A in travel direction,
    // starting with non-qualifying samples then a 20 ms step to the first qualifying sample.
    let pitch = Angle::from_degrees(8.0);
    let pitch_sample = crate::package::test_support::stationary_imu_sample(pitch);
    for _ in 0..500 {
        state.update_balance_filter(pitch_sample);
    }
    firmware = phase3_with_motor_state(firmware, 3_500.0, 7.0, -10.0, -5.0, 0.35);
    let mut tick_ms = 1_000_u32;
    step_phase3_ticks(
        &mut state,
        &firmware,
        pitch_sample,
        pitch,
        &mut tick_ms,
        125,
    );
    assert_early_hv_pushback(&state, false);

    // First qualifying sample (i_batt collapsed to 0) starts dwell at 0.0 s without crediting the
    // preceding 20 ms step.
    firmware = phase3_with_motor_state(firmware, 3_500.0, 7.0, -1.0, 0.0, 0.35);
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        pitch_sample,
        pitch,
        &mut tick_ms,
        (200, 1),
    );
    assert_early_hv_pushback(&state, false);

    // Consecutive 2 ms qualifying samples totaling 58 ms (29 ticks * 2 ms) must still stay
    // inactive, then reaching >= 60 ms dwell engages Early HV.
    step_phase3_ticks(&mut state, &firmware, pitch_sample, pitch, &mut tick_ms, 29);
    assert_early_hv_pushback(&state, false);
    step_phase3_ticks(&mut state, &firmware, pitch_sample, pitch, &mut tick_ms, 2);
    assert_early_hv_pushback(&state, true);

    // Unrelated motor-config edits (e.g. resistance) must preserve recorded LispBM
    // regen-cut thresholds; battery-config changes invalidate them until re-polled.
    state.record_regen_cut_thresholds(Voltage::from_volts(66.0), Voltage::from_volts(68.0));
    assert_eq!(
        state.recorded_regen_cut_thresholds(),
        Some((Voltage::from_volts(66.0), Voltage::from_volts(68.0)))
    );
    let unchanged = state.motor_config;
    state.finish_aux_motor_config_refresh(unchanged, TimestampTicks::from_ticks(2_000));
    assert_eq!(
        state.recorded_regen_cut_thresholds(),
        Some((Voltage::from_volts(66.0), Voltage::from_volts(68.0)))
    );

    let mut resistance_only = unchanged;
    resistance_only.foc_motor_r =
        vescpkg_rs::prelude::Resistance::from_ohms(resistance_only.foc_motor_r.as_ohms() + 0.01);
    state.finish_aux_motor_config_refresh(resistance_only, TimestampTicks::from_ticks(7_000));
    assert_eq!(
        state.recorded_regen_cut_thresholds(),
        Some((Voltage::from_volts(66.0), Voltage::from_volts(68.0)))
    );

    let mut battery_edited = resistance_only;
    battery_edited.battery_cell_count = Some(BatteryCellCount::try_new(20).expect("20s"));
    state.finish_aux_motor_config_refresh(battery_edited, TimestampTicks::from_ticks(12_000));
    assert_eq!(state.recorded_regen_cut_thresholds(), None);
}

fn make_observer_shadow_firmware(motor_current_a: f32) -> vescpkg_rs::test_support::FirmwareTest {
    let fw = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_000.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
            TotalMotorCurrent::new(Current::from_amps(motor_current_a)),
            InputCurrent::new(Current::from_amps(motor_current_a * 0.3)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(
            motor_current_a,
        )))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    fw.set_imu_ready(true);
    fw
}

fn run_observer_shadow_phase(
    states: [&mut FloatOutBoyPackageState; 2],
    imu_sample: vescpkg_rs::prelude::ImuReadSample,
    clock: (&mut u32, &mut u64),
    steps: u32,
    motor_current_a: f32,
) {
    let [shadow_st, no_shadow_st] = states;
    let (tick_ms, next_imu_scaled) = clock;
    let fw = make_observer_shadow_firmware(motor_current_a);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    for _ in 0..steps {
        *tick_ms += 20;
        for st in [&mut *shadow_st, &mut *no_shadow_st] {
            let _ = tick_float_out_boy_main_thread_with(
                st,
                &fw.telemetry(),
                &fw.imu(),
                &fw.motor(),
                adc,
                adc,
                TimestampTicks::from_ticks(*tick_ms),
            );
        }
        while *next_imu_scaled <= u64::from(*tick_ms) * 620 {
            let imu_tick = u32::try_from(*next_imu_scaled / 620).unwrap_or(*tick_ms);
            for st in [&mut *shadow_st, &mut *no_shadow_st] {
                st.handle_imu_control_sample_with_inputs(
                    imu_sample,
                    Angle::ZERO,
                    Angle::ZERO,
                    &fw.motor(),
                    TimestampTicks::from_ticks(imu_tick),
                );
            }
            *next_imu_scaled += 10_000;
        }
    }
}

fn make_observer_shadow_state(shadow_eval: bool) -> FloatOutBoyPackageState {
    let mut base_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    base_payloads.set_setpoints(crate::protocol::FloatOutBoyRealtimeRuntimeSetpoints::default());
    let mut s = FloatOutBoyPackageState::from_persisted_config(base_payloads);
    crate::package::test_support::edit_config(&mut s, |cfg| {
        assert!(cfg.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::prelude::AngleCurrentGain::new(10.0)
        ));
        assert!(cfg.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            vescpkg_rs::prelude::IntegralCurrentGain::new(0.05)
        ));
        assert!(cfg.set(
            crate::config::FloatOutBoyBalanceConfig::KI_LIMIT_FIELD,
            MotorCurrent::new(Current::from_amps(10.0))
        ));
    });
    s.trail_config = TrailConfigV1 {
        mode: TrailMode::ObserverOnly,
        shadow_eval,
        load_gain_up_deg_per_m_s2: 1.5,
        load_velocity_damping_deg_per_m_s: 0.0,
        load_deadband_m_s2: 0.05,
        theta_load_max_up_deg: 4.0,
        theta_load_rate_deg_per_s: 20.0,
        theta_load_release_rate_deg_per_s: 20.0,
        rolling_resistance_accel_m_s2: 0.0,
        aero_drag_coeff_n_per_mps2: 0.0,
        ..calibrated_trail_config(TrailMode::ObserverOnly)
    };
    s
}

#[test]
fn observer_only_shadow_two_rate_survives_load_pulses_with_nonzero_ki_without_drift() {
    let elapsed_imu = VescSeconds::from_seconds(1.0 / 620.0);
    let imu_sample = vescpkg_rs::prelude::ImuReadSample::from_parts(
        vescpkg_rs::prelude::ImuAcceleration::from_axes(
            vescpkg_rs::prelude::ImuAccelerationX::new(AccelerationG::ZERO),
            vescpkg_rs::prelude::ImuAccelerationY::new(AccelerationG::ZERO),
            vescpkg_rs::prelude::ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        ),
        vescpkg_rs::prelude::ImuAngularRate::from_axes(
            vescpkg_rs::prelude::ImuAngularRateRoll::new(AngularVelocity::ZERO),
            vescpkg_rs::prelude::ImuAngularRatePitch::new(AngularVelocity::ZERO),
            vescpkg_rs::prelude::ImuAngularRateYaw::new(AngularVelocity::ZERO),
        ),
        vescpkg_rs::prelude::ImuMagneticField::from_axes(
            vescpkg_rs::prelude::ImuMagneticFieldX::new(MagneticFluxDensity::ZERO),
            vescpkg_rs::prelude::ImuMagneticFieldY::new(MagneticFluxDensity::ZERO),
            vescpkg_rs::prelude::ImuMagneticFieldZ::new(MagneticFluxDensity::ZERO),
        ),
        elapsed_imu,
    );

    let mut shadow_state = make_observer_shadow_state(true);
    let mut no_shadow_state = make_observer_shadow_state(false);
    {
        let init_fw = make_observer_shadow_firmware(0.0);
        shadow_state.refresh_motor_config_runtime_state(&init_fw.telemetry(), init_fw.settings());
        no_shadow_state
            .refresh_motor_config_runtime_state(&init_fw.telemetry(), init_fw.settings());
    }

    let mut tick_ms = 20_000_u32;
    let mut next_imu_scaled = u64::from(tick_ms) * 620 + 10_000;

    // Flat rolling, then 3 loaded mat-pass pulses, then return to flat rolling.
    run_observer_shadow_phase(
        [&mut shadow_state, &mut no_shadow_state],
        imu_sample,
        (&mut tick_ms, &mut next_imu_scaled),
        100,
        0.0,
    );
    let mut peak_theta_load_shadow = 0.0_f32;
    let mut peak_shadow_delta_a = 0.0_f32;
    for _ in 0..3 {
        run_observer_shadow_phase(
            [&mut shadow_state, &mut no_shadow_state],
            imu_sample,
            (&mut tick_ms, &mut next_imu_scaled),
            150,
            40.0,
        );
        peak_theta_load_shadow = peak_theta_load_shadow.max(
            shadow_state
                .trail_shadow_output
                .theta_load_shadow
                .as_degrees(),
        );
        peak_shadow_delta_a = peak_shadow_delta_a.max(
            shadow_state.trail_shadow_output.i_cmd_shadow.as_amps()
                - shadow_state
                    .balance_loop
                    .balance_current
                    .current()
                    .as_amps(),
        );
        run_observer_shadow_phase(
            [&mut shadow_state, &mut no_shadow_state],
            imu_sample,
            (&mut tick_ms, &mut next_imu_scaled),
            60,
            0.0,
        );
    }
    run_observer_shadow_phase(
        [&mut shadow_state, &mut no_shadow_state],
        imu_sample,
        (&mut tick_ms, &mut next_imu_scaled),
        200,
        0.0,
    );

    assert!(
        peak_theta_load_shadow > 0.5,
        "peak_theta_load_shadow={peak_theta_load_shadow}"
    );
    assert!(
        peak_shadow_delta_a > 1.0,
        "peak_shadow_delta_a={peak_shadow_delta_a} peak_theta_load_shadow={peak_theta_load_shadow} last_shadow_a={} last_active_a={}",
        shadow_state.trail_shadow_output.i_cmd_shadow.as_amps(),
        shadow_state
            .balance_loop
            .balance_current
            .current()
            .as_amps()
    );
    assert_eq!(shadow_state.balance_loop, no_shadow_state.balance_loop);

    let tel = shadow_state.take_trail_telemetry_snapshot(TimestampTicks::from_ticks(tick_ms));
    assert!(tel.theta_load_shadow_deg.abs() < 1.0e-4);
    assert!(
        (tel.i_cmd_shadow_a - tel.i_cmd_active_a).abs() < 0.05,
        "residual shadow drift after return to zero load: shadow={} active={}",
        tel.i_cmd_shadow_a,
        tel.i_cmd_active_a
    );
}

#[test]
fn active_aided_ahrs_resists_longitudinal_pitch_washout_and_falls_back_on_wheelslip() {
    use vescpkg_rs::prelude::{
        AccelerationG, ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ,
        ImuAngularRate, ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw,
        ImuMagneticField, ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ, ImuReadSample,
        MagneticFluxDensity,
    };

    let make_accel_sample = |ax_g: f32| {
        ImuReadSample::from_parts(
            ImuAcceleration::from_axes(
                ImuAccelerationX::new(AccelerationG::from_g(ax_g)),
                ImuAccelerationY::new(AccelerationG::from_g(0.0)),
                ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
            ),
            ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(vescpkg_rs::prelude::AngularVelocity::ZERO),
                ImuAngularRatePitch::new(vescpkg_rs::prelude::AngularVelocity::ZERO),
                ImuAngularRateYaw::new(vescpkg_rs::prelude::AngularVelocity::ZERO),
            ),
            ImuMagneticField::from_axes(
                ImuMagneticFieldX::new(MagneticFluxDensity::ZERO),
                ImuMagneticFieldY::new(MagneticFluxDensity::ZERO),
                ImuMagneticFieldZ::new(MagneticFluxDensity::ZERO),
            ),
            VescSeconds::from_seconds(0.002),
        )
    };

    let mut aided =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let mut unaided =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let running_state = crate::protocol::FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        crate::protocol::FloatOutBoyStopCondition::None,
    );

    for (st, enable) in [(&mut aided, true), (&mut unaided, false)] {
        let cfg = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            aided_ahrs_enable: enable,
            aided_ahrs_strength: 1.0,
            ..TrailConfigV1::DEFAULT
        };
        st.trail_config = cfg;
        st.trail_active_config = cfg;
        st.all_data_payloads.set_ride_state(running_state);
        st.trail_observer_output.valid = true;
        st.trail_observer_output.v_board = BoardSpeed::from_meters_per_second(3.0);
        st.trail_observer_output.a_meas_board =
            Acceleration::from_meters_per_second_squared(0.3 * 9.806_65);
    }

    let sample = make_accel_sample(-0.3);
    for _ in 0..750 {
        aided.update_balance_filter(sample);
        unaided.update_balance_filter(sample);
    }

    let aided_pitch = aided.balance_filter.pitch().as_degrees();
    let unaided_pitch = unaided.balance_filter.pitch().as_degrees();
    assert!(
        aided_pitch.abs() < 1.0,
        "aided active AHRS should hold level pitch, got {aided_pitch}"
    );
    assert!(
        unaided_pitch > 3.0,
        "unaided active AHRS should wash out under 0.3 g accel, got {unaided_pitch}"
    );

    // Turning on slip_tc_active must bumplessly fall back to unaided updates.
    let pitch_before_fallback = aided.balance_filter.pitch().as_degrees();
    aided.trail_unloaded_guard_output.slip_tc_active = true;
    for _ in 0..250 {
        aided.update_balance_filter(sample);
    }
    assert!(
        aided.balance_filter.pitch().as_degrees() > pitch_before_fallback + 0.5,
        "slip_tc_active must disable kinematic subtraction in active AHRS"
    );
}

fn make_level_accel_sample(lon_g: f32, vert_g: f32) -> vescpkg_rs::prelude::ImuReadSample {
    use vescpkg_rs::prelude::{
        AccelerationG, ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ,
        ImuAngularRate, ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw,
        ImuMagneticField, ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ, ImuReadSample,
        MagneticFluxDensity,
    };
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(lon_g)),
            ImuAccelerationY::new(AccelerationG::from_g(0.0)),
            ImuAccelerationZ::new(AccelerationG::from_g(vert_g)),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(vescpkg_rs::prelude::AngularVelocity::ZERO),
            ImuAngularRatePitch::new(vescpkg_rs::prelude::AngularVelocity::ZERO),
            ImuAngularRateYaw::new(vescpkg_rs::prelude::AngularVelocity::ZERO),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::ZERO),
            ImuMagneticFieldY::new(MagneticFluxDensity::ZERO),
            ImuMagneticFieldZ::new(MagneticFluxDensity::ZERO),
        ),
        VescSeconds::from_seconds(0.002),
    )
}

fn prime_running_trail_state(
    state: &mut FloatOutBoyPackageState,
    fw: &vescpkg_rs::test_support::FirmwareTest,
    tick_ms: &mut u32,
) {
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let zero_sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    fw.set_imu_acceleration(zero_sample.acceleration());
    for _ in 0..40 {
        *tick_ms += 20;
        let _ = tick_float_out_boy_main_thread_with(
            state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(*tick_ms),
        );
        state.handle_imu_control_sample_with_inputs(
            zero_sample,
            Angle::ZERO,
            Angle::ZERO,
            &fw.motor(),
            TimestampTicks::from_ticks(*tick_ms),
        );
    }
    assert!(state.trail_observer_output.valid);
}

#[test]
fn slip_tc_runs_imu_experiment_without_shadow_eval_enabled() {
    let mut state =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let cfg = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        shadow_eval: false,
        slip_tc_enable: true,
        slip_tc_threshold_m_s2: 0.9,
        slip_tc_derate_max: 0.5,
        ..TrailConfigV1::DEFAULT
    };
    state.trail_config = cfg;
    state.trail_active_config = cfg;

    let mut fw = make_observer_shadow_firmware(15.0);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let zero_sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;
    prime_running_trail_state(&mut state, &fw, &mut tick_ms);

    // Forward wheel-bogging mismatch (slip_imu > 0 while motoring forward) must NOT cut drive.
    fw.set_imu_acceleration(make_level_accel_sample(-0.20, 1.0).acceleration());
    for _ in 0..40 {
        tick_ms += 20;
        let _ = tick_float_out_boy_main_thread_with(
            &mut state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(tick_ms),
        );
        state.handle_imu_control_sample_with_inputs(
            zero_sample,
            Angle::ZERO,
            Angle::ZERO,
            &fw.motor(),
            TimestampTicks::from_ticks(tick_ms),
        );
        assert!(
            !state.trail_unloaded_guard_output.slip_tc_active,
            "forward bogging (slip_imu > 0) must not trigger slip TC; slip={}",
            state.trail_imu_exp_output.slip_imu_mps2
        );
    }

    // Forward wheelspin (wheel accelerating +3.5 m/s^2 while chassis stays level => slip_imu < -0.9)
    // engages Slip TC via internal aided shadow AHRS even with shadow_eval=false.
    fw.set_imu_acceleration(zero_sample.acceleration());
    let mut v_wheel = 4.0_f32;
    let mut saw_slip_tc = false;
    for _ in 0..100 {
        tick_ms += 20;
        v_wheel += 3.5 * 0.002;
        fw = fw.with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(v_wheel * 500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(v_wheel)),
            TotalMotorCurrent::new(Current::from_amps(15.0)),
            InputCurrent::new(Current::from_amps(4.5)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.25)),
        );
        let _ = tick_float_out_boy_main_thread_with(
            &mut state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(tick_ms),
        );
        state.handle_imu_control_sample_with_inputs(
            zero_sample,
            Angle::ZERO,
            Angle::ZERO,
            &fw.motor(),
            TimestampTicks::from_ticks(tick_ms),
        );
        if state.trail_unloaded_guard_output.slip_tc_active {
            saw_slip_tc = true;
            break;
        }
    }
    assert!(
        saw_slip_tc,
        "slip TC should engage from forward wheelspin even with shadow_eval=false; slip_imu={}",
        state.trail_imu_exp_output.slip_imu_mps2
    );
    assert!(
        state.trail_shadow_ahrs_output.valid,
        "shadow AHRS must run internally to keep slip_imu free of tilt washout"
    );
    let tel = state.take_trail_telemetry_snapshot(TimestampTicks::from_ticks(tick_ms));
    assert!(
        tel.limit_mask
            .contains(float_out_boy_protocol::trail_telemetry::TRAIL_LIMIT_SLIP_TC),
        "telemetry limit_mask must include TRAIL_LIMIT_SLIP_TC"
    );
}

#[test]
fn slip_tc_alone_arms_landing_detector_and_inhibits_freefall_takeoff() {
    let mut state =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let cfg = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        shadow_eval: false,
        gains_enable: false,
        airborne_iq_cap_enable: false,
        early_hv_pushback_enable: false,
        slip_tc_enable: true,
        slip_tc_threshold_m_s2: 0.9,
        slip_tc_derate_max: 0.5,
        ..TrailConfigV1::DEFAULT
    };
    state.trail_config = cfg;
    state.trail_active_config = cfg;

    let mut fw = make_observer_shadow_firmware(15.0);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let mut tick_ms = 1_000_u32;
    prime_running_trail_state(&mut state, &fw, &mut tick_ms);

    let air_sample = make_level_accel_sample(0.0, 0.10);
    fw.set_imu_acceleration(air_sample.acceleration());
    let mut v_wheel = 4.0_f32;
    for _ in 0..30 {
        tick_ms += 10;
        v_wheel += 0.08;
        fw = fw.with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(v_wheel * 500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(v_wheel)),
            TotalMotorCurrent::new(Current::from_amps(15.0)),
            InputCurrent::new(Current::from_amps(4.5)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.25)),
        );
        state
            .trail_imu_fast_latch
            .record_sample(air_sample, state.balance_filter.orientation());
        let _ = tick_float_out_boy_main_thread_with(
            &mut state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(tick_ms),
        );
        assert!(
            !state.trail_unloaded_guard_output.slip_tc_active,
            "slip TC must stay inhibited during freefall takeoff"
        );
    }
    assert_eq!(
        state.trail_landing_output.phase,
        crate::trail::LandingPhase::InAir,
        "slip_tc_enable alone must keep TrailLandingDetector active"
    );
}

fn drive_online_id_to_true_ka(
    state: &mut FloatOutBoyPackageState,
    cfg: &TrailConfigV1,
    wheel_radius_m: f32,
    k_t: f32,
    true_k_a: f32,
) {
    let wheel_radius = crate::trail::WheelRadius::try_new(wheel_radius_m).expect("radius");
    let dt_s = 0.002_f32;
    let mut obs_sim = LongitudinalLoadObserver::new();
    let mut v_m_s = 2.0_f32;
    for step in 0_u16..3_000 {
        let t = f32::from(step) * dt_s;
        let i_q = 14.0 + 18.0 * (2.4 * t).sin();
        v_m_s = (v_m_s + (true_k_a * i_q - 0.18) * dt_s).clamp(1.0, 8.0);
        let obs = obs_sim.step(
            cfg,
            ObserverInput {
                dt: VescSeconds::from_seconds(dt_s),
                eligible: true,
                wheelslip: false,
                v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(v_m_s)),
                gyro_axle: AngularVelocity::ZERO,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q)),
                torque_constant: TorqueConstant::try_new(k_t).expect("valid torque constant"),
                wheel_radius,
            },
        );
        state.trail_online_id_output = state.trail_online_id.step(
            cfg,
            OnlineIdInput {
                dt: VescSeconds::from_seconds(dt_s),
                eligible: true,
                observer_valid: obs.valid,
                wheelslip: false,
                v_board: obs.v_board,
                a_meas_board: obs.a_meas_board,
                held_dir: obs.held_dir,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q)),
                torque_constant: TorqueConstant::try_new(k_t).expect("valid torque constant"),
                wheel_radius,
                yaw_rate: WorldYawRate::ZERO,
                roll: Angle::ZERO,
                f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                slip_imu: Some(crate::trail::LongitudinalSlip::ZERO),
                ..OnlineIdInput::default()
            },
        );
    }
}

#[test]
fn auto_calibrate_ka_alone_runs_slip_gate_syncs_ff_gain_and_persists_when_parked() {
    let mut state =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let wheel_radius_m = 0.1325_f32;
    let k_t = 0.62775_f32;
    let cfg = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        shadow_eval: false,
        slip_tc_enable: false,
        aided_ahrs_enable: false,
        auto_calibrate_ka_enable: true,
        wheel_radius_m,
        torque_constant_nm_per_a: k_t,
        mass_kg: 120.0,
        ff_load_gain: 0.25,
        ff_hit_gain: 0.0,
        ..TrailConfigV1::DEFAULT
    };
    state.trail_config = cfg;
    state.trail_active_config = cfg;

    let mut fw = make_observer_shadow_firmware(15.0);
    let mut tick_ms = 1_000_u32;
    prime_running_trail_state(&mut state, &fw, &mut tick_ms);
    assert!(state.trail_shadow_ahrs_output.valid);
    assert!(state.trail_imu_exp_output.slip_imu.is_some());

    let true_k_a = 0.059_f32;
    drive_online_id_to_true_ka(&mut state, &cfg, wheel_radius_m, k_t, true_k_a);
    let learned_ka = state
        .trail_online_id
        .active_propulsion_gain(&cfg)
        .expect("calibrated active_propulsion_gain");
    let uncalibrated_ka = k_t / (wheel_radius_m * cfg.mass_kg);
    assert!((learned_ka.as_m_s2_per_a() - true_k_a).abs() < 0.015);
    let plant = state.trail_plant_params(&cfg);
    let resolved_ka = state
        .trail_effective_propulsion_gain(&cfg, plant)
        .expect("resolved effective gain");
    assert_f32_eq!(resolved_ka.as_m_s2_per_a(), learned_ka.as_m_s2_per_a());
    assert!((resolved_ka.as_m_s2_per_a() - uncalibrated_ka).abs() > 0.01);

    // Stopping the board preserves converged k_a in parked telemetry for QML Use Learned.
    fw = fw.with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(0.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(0.0)),
        TotalMotorCurrent::new(Current::from_amps(0.0)),
        InputCurrent::new(Current::from_amps(0.0)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
    );
    let no_foot = AdcVoltage::new(Voltage::from_volts(0.0));
    for _ in 0..160 {
        tick_ms += 20;
        let _ = tick_float_out_boy_main_thread_with(
            &mut state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            no_foot,
            no_foot,
            TimestampTicks::from_ticks(tick_ms),
        );
    }
    assert_ne!(
        state.all_data_payloads.ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
    assert!(state.trail_online_id_output.rls_valid);
    assert!((state.trail_online_id_output.rls_k_a_est - true_k_a).abs() < 0.008);
    let parked_tel = state.take_trail_telemetry_snapshot(TimestampTicks::from_ticks(tick_ms));
    assert!(
        parked_tel
            .experiments_valid_mask
            .contains(float_out_boy_protocol::trail_telemetry::TRAIL_EXP_RLS_VALID)
    );

    // 4) Changing inherited VESC motor config (wheel diameter) while parked resets online ID
    // and immediately clears cached telemetry validity when wheel_radius_m == 0.0 (auto).
    let mut auto_plant_cfg = cfg;
    auto_plant_cfg.wheel_radius_m = 0.0;
    auto_plant_cfg.torque_constant_nm_per_a = 0.0;
    state.trail_config = auto_plant_cfg;
    state.trail_active_config = auto_plant_cfg;
    let initial_plant = state.trail_plant_params(&auto_plant_cfg);
    drive_online_id_to_true_ka(
        &mut state,
        &auto_plant_cfg,
        initial_plant.wheel_radius.as_meters(),
        initial_plant.torque_constant.as_nm_per_a(),
        true_k_a,
    );
    state.trail_online_id_output = state.trail_online_id.persisted_output(&auto_plant_cfg);
    assert!(state.trail_online_id_output.rls_valid);

    let mut refreshed_motor = state.motor_config;
    refreshed_motor.wheel_radius = crate::trail::WheelRadius::try_new(0.16);
    state
        .finish_aux_motor_config_refresh(refreshed_motor, TimestampTicks::from_ticks(tick_ms + 50));
    assert!(!state.trail_online_id_output.rls_valid);
    let post_refresh_tel =
        state.take_trail_telemetry_snapshot(TimestampTicks::from_ticks(tick_ms + 60));
    assert!(
        !post_refresh_tel
            .experiments_valid_mask
            .contains(float_out_boy_protocol::trail_telemetry::TRAIL_EXP_RLS_VALID)
    );
}

fn phase3_imu_with_az_g(az_g: f32) -> vescpkg_rs::ImuReadSample {
    vescpkg_rs::ImuReadSample::from_parts(
        vescpkg_rs::ImuAcceleration::from_axes(
            vescpkg_rs::ImuAccelerationX::new(vescpkg_rs::AccelerationG::ZERO),
            vescpkg_rs::ImuAccelerationY::new(vescpkg_rs::AccelerationG::ZERO),
            vescpkg_rs::ImuAccelerationZ::new(vescpkg_rs::AccelerationG::from_g(az_g)),
        ),
        vescpkg_rs::ImuAngularRate::from_axes(
            vescpkg_rs::ImuAngularRateRoll::new(AngularVelocity::ZERO),
            vescpkg_rs::ImuAngularRatePitch::new(AngularVelocity::ZERO),
            vescpkg_rs::ImuAngularRateYaw::new(AngularVelocity::ZERO),
        ),
        vescpkg_rs::ImuMagneticField::from_axes(
            vescpkg_rs::ImuMagneticFieldX::new(vescpkg_rs::MagneticFluxDensity::ZERO),
            vescpkg_rs::ImuMagneticFieldY::new(vescpkg_rs::MagneticFluxDensity::ZERO),
            vescpkg_rs::ImuMagneticFieldZ::new(vescpkg_rs::MagneticFluxDensity::ZERO),
        ),
        VescSeconds::from_seconds(0.002),
    )
}

#[test]
fn c14_observer_only_vs_disabled_bit_identity() {
    let fw = phase3_test_firmware(2_000.0, 4.0, 15.0, 8.0, 0.25, 72.0);
    let grounded = phase3_imu_with_az_g(1.0);
    let freefall = phase3_freefall_imu_sample();

    let mut disabled = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let mut observer_only = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    disabled.trail_config = calibrated_trail_config(TrailMode::Disabled);
    disabled.trail_active_config = disabled.trail_config;
    observer_only.trail_config = calibrated_trail_config(TrailMode::ObserverOnly);
    observer_only.trail_active_config = observer_only.trail_config;

    let (mut t_dis, mut t_obs) = (0_u32, 0_u32);
    step_phase3_ticks(&mut disabled, &fw, grounded, Angle::ZERO, &mut t_dis, 30);
    step_phase3_ticks(
        &mut observer_only,
        &fw,
        grounded,
        Angle::ZERO,
        &mut t_obs,
        30,
    );
    step_phase3_ticks(&mut disabled, &fw, freefall, Angle::ZERO, &mut t_dis, 25);
    step_phase3_ticks(
        &mut observer_only,
        &fw,
        freefall,
        Angle::ZERO,
        &mut t_obs,
        25,
    );

    assert!(!disabled.trail_contact_output.valid);
    assert!(observer_only.trail_contact_output.valid);
    assert_eq!(
        observer_only.trail_contact_output.regime,
        float_out_boy_protocol::trail_contact::ContactRegime::Airborne
    );
    assert_f32_eq!(
        disabled.balance_loop.balance_current.current().as_amps(),
        observer_only
            .balance_loop
            .balance_current
            .current()
            .as_amps()
    );
    assert_f32_eq!(
        disabled
            .all_data_payloads()
            .setpoints()
            .board()
            .as_degrees(),
        observer_only
            .all_data_payloads()
            .setpoints()
            .board()
            .as_degrees()
    );
    assert_eq!(
        disabled.all_data_payloads().ride_state(),
        observer_only.all_data_payloads().ride_state()
    );
}

#[test]
fn c14_trail_feel_airborne_pushback_immunity_from_contact_observer() {
    let fw = phase3_test_firmware(2_000.0, 4.0, 15.0, 8.0, 0.25, 72.0);
    let freefall = phase3_freefall_imu_sample();
    let mut tf_ref = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let mut tf_pert = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let tf_cfg = calibrated_trail_config(TrailMode::TrailFeel);
    tf_ref.trail_config = tf_cfg;
    tf_ref.trail_active_config = tf_cfg;
    tf_pert.trail_config = tf_cfg;
    tf_pert.trail_active_config = tf_cfg;

    let duty_fw = phase3_with_motor_state(fw, 2_000.0, 4.0, 15.0, 8.0, 0.90);
    let (mut t1, mut t2) = (0_u32, 0_u32);
    step_phase3_ticks(&mut tf_ref, &duty_fw, freefall, Angle::ZERO, &mut t1, 25);
    step_phase3_ticks(&mut tf_pert, &duty_fw, freefall, Angle::ZERO, &mut t2, 25);
    tf_pert.trail_contact.reset();
    step_phase3_ticks(&mut tf_ref, &duty_fw, freefall, Angle::ZERO, &mut t1, 30);
    step_phase3_ticks(&mut tf_pert, &duty_fw, freefall, Angle::ZERO, &mut t2, 30);

    assert_f32_eq!(
        tf_ref.balance_loop.balance_current.current().as_amps(),
        tf_pert.balance_loop.balance_current.current().as_amps()
    );
    assert_f32_eq!(
        tf_ref.all_data_payloads().setpoints().board().as_degrees(),
        tf_pert.all_data_payloads().setpoints().board().as_degrees()
    );
    assert_eq!(tf_ref.trail_landing_output, tf_pert.trail_landing_output);
    assert_eq!(tf_ref.trail_setpoint_output, tf_pert.trail_setpoint_output);
    assert_eq!(
        tf_ref.trail_shadow_ahrs_output,
        tf_pert.trail_shadow_ahrs_output
    );
    assert_eq!(
        tf_ref.trail_online_id_output,
        tf_pert.trail_online_id_output
    );
}

#[test]
fn c14_cmd47_cmd48_independence_reset_generation_and_landing_parity() {
    use float_out_boy_protocol::trail_contact::{
        ContactRegime, TrailContactTelemetryV1, encode_trail_contact_telemetry_request,
    };
    use float_out_boy_protocol::trail_telemetry::{TRAIL_EXP_CONTACT_VALID, TrailTelemetryV1};

    let fw = phase3_test_firmware(2_000.0, 4.0, 15.0, 8.0, 0.25, 72.0);
    let grounded = phase3_imu_with_az_g(1.0);
    let freefall = phase3_freefall_imu_sample();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let mut cfg = calibrated_trail_config(TrailMode::TrailFeel);
    cfg.shadow_eval = true;
    state.trail_config = cfg;
    state.trail_active_config = cfg;

    let mut tick = 0_u32;
    step_phase3_ticks(&mut state, &fw, grounded, Angle::ZERO, &mut tick, 15);
    step_phase3_ticks(&mut state, &fw, freefall, Angle::ZERO, &mut tick, 30);
    assert_eq!(
        state.trail_landing_output.phase,
        crate::trail::LandingPhase::InAir
    );
    assert_eq!(state.trail_contact_output.regime, ContactRegime::Airborne);

    // Poll cmd 47 first: must report TRAIL_EXP_CONTACT_VALID without draining cmd 48 accumulators.
    let mut replies47 = std::vec::Vec::new();
    let mut now = || TimestampTicks::from_ticks(tick);
    assert!(state.handle_packet_with_telemetry(
        &fw.telemetry(),
        &mut now,
        &mut |b| {
            replies47.push(b.to_vec());
            true
        },
        &[crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, 47],
    ));
    let t47 = TrailTelemetryV1::decode_response(&replies47[0]).expect("cmd 47 decodes");
    assert!(t47.experiments_valid_mask.contains(TRAIL_EXP_CONTACT_VALID));

    let mut replies48 = std::vec::Vec::new();
    assert!(state.handle_packet_with_telemetry(
        &fw.telemetry(),
        &mut now,
        &mut |b| {
            replies48.push(b.to_vec());
            true
        },
        &encode_trail_contact_telemetry_request(),
    ));
    let t48 = TrailContactTelemetryV1::decode_response(&replies48[0]).expect("cmd 48 decodes");
    assert_eq!(t48.interval_sample_count, 45);
    assert_eq!(t48.airborne_episodes, 1);

    // Disengage through multiple Ready idle ticks -> reset_generation advances strictly once.
    state.all_data_payloads.set_ride_state(
        state
            .all_data_payloads()
            .ride_state()
            .with_run_state(FloatOutBoyRunState::Ready),
    );
    step_phase3_ticks(&mut state, &fw, grounded, Angle::ZERO, &mut tick, 5);
    assert_eq!(state.trail_contact_telemetry.reset_generation(), 1);
}
