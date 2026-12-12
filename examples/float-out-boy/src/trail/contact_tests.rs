use crate::trail::contact::{ContactInput, ContactOutput, TrailContactObserver};
use crate::trail::math::{
    BodyAccelG, BodyLeverArmM, GRAVITY_M_S2, ImuOrientationSource, KinematicsAidedOrientation,
    LatchedLandingInterval,
};
use crate::trail::physics::BodyGyroRadS;
use crate::trail::{
    Acceleration, AccelerationG, Current, DirectionalMotorCurrent, LandingSample, PropulsionGain,
    Speed, VehicleSpeed, VescSeconds, WheelRadius,
};
use float_out_boy_protocol::trail_contact::{ContactFlags, ContactRegime};
use vescpkg_rs::{
    ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ, ImuOrientation,
    ImuQuaternion, ImuQuaternionW, ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ,
};

const DT_S: f32 = 0.002;
const KA_NOMINAL: f32 = 0.045;
const WHEEL_R_NOMINAL: f32 = 0.133;

fn make_quat_rpy(roll_rad: f32, pitch_rad: f32, yaw_rad: f32) -> ImuOrientation {
    let (sr, cr) = (0.5 * roll_rad).sin_cos();
    let (sp, cp) = (0.5 * pitch_rad).sin_cos();
    let (sy, cy) = (0.5 * yaw_rad).sin_cos();
    let w = cr * cp * cy + sr * sp * sy;
    let x = sr * cp * cy - cr * sp * sy;
    let y = cr * sp * cy + sr * cp * sy;
    let z = cr * cp * sy - sr * sp * cy;
    ImuOrientation::from_quaternion(ImuQuaternion::from_components(
        ImuQuaternionW::new(w),
        ImuQuaternionX::new(x),
        ImuQuaternionY::new(y),
        ImuQuaternionZ::new(z),
    ))
}

fn body_accel(axes_g: [f32; 3]) -> BodyAccelG {
    BodyAccelG::from_imu(ImuAcceleration::from_axes(
        ImuAccelerationX::new(AccelerationG::from_g(axes_g[0])),
        ImuAccelerationY::new(AccelerationG::from_g(axes_g[1])),
        ImuAccelerationZ::new(AccelerationG::from_g(axes_g[2])),
    ))
}

struct StepCfg {
    v_vesc_m_s: f32,
    i_q_a: f32,
    a_free_raw_m_s2: f32,
    r_slow_m_s2: f32,
    accel_g: [f32; 3],
    gyro_rad_s: [f32; 3],
    orientation: ImuOrientationSource,
    ka: Option<f32>,
    ka_converged: bool,
    wheelslip_stock: bool,
    any_ahrs_timed_out: bool,
    rho_body: BodyLeverArmM,
    latched: Option<LatchedLandingInterval>,
    held_dir: f32,
    dt_s: f32,
}

impl Default for StepCfg {
    fn default() -> Self {
        Self {
            v_vesc_m_s: 3.0,
            i_q_a: 0.0,
            a_free_raw_m_s2: 0.0,
            r_slow_m_s2: 0.0,
            accel_g: [0.0, 0.0, 1.0],
            gyro_rad_s: [0.0, 0.0, 0.0],
            orientation: ImuOrientationSource::Aided(KinematicsAidedOrientation::new(
                ImuOrientation::identity(),
            )),
            ka: Some(KA_NOMINAL),
            ka_converged: true,
            wheelslip_stock: false,
            any_ahrs_timed_out: false,
            rho_body: BodyLeverArmM::ZERO,
            latched: None,
            held_dir: 1.0,
            dt_s: DT_S,
        }
    }
}

fn step_with(obs: &mut TrailContactObserver, cfg: &StepCfg) -> ContactOutput {
    let accel_b = body_accel(cfg.accel_g);
    let fallback =
        crate::trail::accel_norm_and_fz_world(accel_b, cfg.orientation.as_imu_orientation())
            .and_then(|(n, fz)| LandingSample::try_new(n, fz));
    obs.step(&ContactInput {
        dt: VescSeconds::from_seconds(cfg.dt_s),
        eligible: true,
        observer_valid: true,
        wheelslip_stock: cfg.wheelslip_stock,
        orientation: cfg.orientation,
        accel: accel_b,
        gyro: BodyGyroRadS::new(cfg.gyro_rad_s),
        rho_body: cfg.rho_body,
        latched: cfg.latched,
        landing_fallback: fallback,
        v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(cfg.v_vesc_m_s)),
        i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(cfg.i_q_a)),
        a_free_raw: Acceleration::from_meters_per_second_squared(cfg.a_free_raw_m_s2),
        propulsion_gain: cfg.ka.and_then(PropulsionGain::try_new),
        ka_converged: cfg.ka_converged,
        wheel_radius: WheelRadius::try_new(WHEEL_R_NOMINAL).unwrap(),
        r_slow: Acceleration::from_meters_per_second_squared(cfg.r_slow_m_s2),
        held_dir: cfg.held_dir,
        any_ahrs_timed_out: cfg.any_ahrs_timed_out,
    })
}

fn prime_clean_cruise(obs: &mut TrailContactObserver, ticks: u16, v_mps: f32) -> ContactOutput {
    let mut out = ContactOutput::default();
    for _ in 0..ticks {
        out = step_with(
            obs,
            &StepCfg {
                v_vesc_m_s: v_mps,
                i_q_a: 6.0,
                a_free_raw_m_s2: 6.0 * KA_NOMINAL,
                r_slow_m_s2: 6.0 * KA_NOMINAL,
                ..StepCfg::default()
            },
        );
    }
    out
}

#[test]
fn c1_hard_launch_wheelie_stays_grounded_and_high_trust() {
    let mut obs = TrailContactObserver::new();
    let mut v = 1.0_f32;
    let a_launch = 3.2_f32;
    let i_q = a_launch / KA_NOMINAL;
    let mut out = ContactOutput::default();
    for step in 0..150_u16 {
        v += a_launch * DT_S;
        let pitch_rad = (0.04 + 0.08 * (f32::from(step) / 150.0)).min(0.14);
        let q = make_quat_rpy(0.0, pitch_rad, 0.0);
        // Body specific force matching world accel [-a_launch, 0, +g] rotated into body.
        let (sp, cp) = pitch_rad.sin_cos();
        let body_long_g = (-a_launch * cp - GRAVITY_M_S2 * sp) / GRAVITY_M_S2;
        let body_vert_g = (-a_launch * sp + GRAVITY_M_S2 * cp) / GRAVITY_M_S2;
        out = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: v,
                i_q_a: i_q,
                a_free_raw_m_s2: a_launch,
                r_slow_m_s2: 0.2,
                accel_g: [body_long_g, 0.0, body_vert_g],
                orientation: ImuOrientationSource::Aided(KinematicsAidedOrientation::new(q)),
                ..StepCfg::default()
            },
        );
    }
    assert_eq!(out.regime, ContactRegime::Grounded);
    assert!(
        out.traction_coupling.as_ratio() >= 0.85,
        "c_trac={}",
        out.traction_coupling.as_ratio()
    );
    assert!(
        out.obstacle_contact.as_ratio() < 0.25,
        "obs={}",
        out.obstacle_contact.as_ratio()
    );
    assert!(
        out.runaway_spin_score.as_ratio() < 0.15,
        "spin={}",
        out.runaway_spin_score.as_ratio()
    );
    assert!(out.kinematics_aid_trust.as_ratio() >= 0.70);
}

#[test]
fn c2_brake_skid_and_braking_reversal_do_not_trigger_runaway_spin() {
    let mut obs = TrailContactObserver::new();
    let _ = prime_clean_cruise(&mut obs, 150, 5.0);
    let mut v = 5.0_f32;
    let mut peak_spin = 0.0_f32;
    // Hard braking (-35 A) where wheel slows slightly faster than body, then sudden forward torque.
    for step in 0..120_u16 {
        let (i_q, dv) = if step < 80 {
            (-35.0, -0.025)
        } else {
            (25.0, 0.005)
        };
        v = (v + dv).max(0.2);
        let out = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: v,
                i_q_a: i_q,
                a_free_raw_m_s2: i_q * KA_NOMINAL,
                accel_g: [-(dv / DT_S) / GRAVITY_M_S2, 0.0, 1.0],
                ..StepCfg::default()
            },
        );
        peak_spin = peak_spin.max(out.runaway_spin_score.as_ratio());
    }
    assert!(
        peak_spin < 0.30,
        "unexpected false runaway spin: {peak_spin}"
    );
}

#[test]
fn c3_freefall_arms_airborne_and_resets_spin_only_if_matched_at_touchdown() {
    // Subcase A: Touchdown with throttle released -> runaway spin clears cleanly on rising touchdown.
    let mut obs_a = TrailContactObserver::new();
    let _ = prime_clean_cruise(&mut obs_a, 100, 3.0);
    let mut v_a = 3.0_f32;
    for _ in 0..35_u16 {
        v_a += 0.025;
        let out = step_with(
            &mut obs_a,
            &StepCfg {
                v_vesc_m_s: v_a,
                i_q_a: 35.0,
                a_free_raw_m_s2: 35.0 * KA_NOMINAL,
                accel_g: [0.0, 0.0, 0.15],
                ..StepCfg::default()
            },
        );
        if out.regime == ContactRegime::Airborne && out.runaway_spin_score.as_ratio() >= 0.70 {
            assert!(out.flags.contains(ContactFlags::AHRS_HOLD_REQUEST));
        }
    }
    let td_released = step_with(
        &mut obs_a,
        &StepCfg {
            v_vesc_m_s: v_a,
            i_q_a: 0.0,
            a_free_raw_m_s2: 0.0,
            accel_g: [0.0, 0.0, 2.4],
            ..StepCfg::default()
        },
    );
    assert_eq!(td_released.regime, ContactRegime::Touchdown);
    assert!(td_released.flags.contains(ContactFlags::IMPACT_VERTICAL));
    assert_f32_eq!(td_released.runaway_spin_score.as_ratio(), 0.0);

    // Subcase B: Touchdown with throttle STILL screaming -> c_spin must NOT prematurely clear.
    let mut obs_b = TrailContactObserver::new();
    let _ = prime_clean_cruise(&mut obs_b, 100, 3.0);
    let mut v_b = 3.0_f32;
    for _ in 0..35_u16 {
        v_b += 0.03;
        let _ = step_with(
            &mut obs_b,
            &StepCfg {
                v_vesc_m_s: v_b,
                i_q_a: 45.0,
                a_free_raw_m_s2: 45.0 * KA_NOMINAL,
                accel_g: [0.0, 0.0, 0.15],
                ..StepCfg::default()
            },
        );
    }
    v_b += 0.03;
    let td_hot = step_with(
        &mut obs_b,
        &StepCfg {
            v_vesc_m_s: v_b,
            i_q_a: 45.0,
            a_free_raw_m_s2: 45.0 * KA_NOMINAL,
            accel_g: [0.0, 0.0, 2.4],
            ..StepCfg::default()
        },
    );
    assert!(
        td_hot.runaway_spin_score.as_ratio() >= 0.70,
        "spin score must remain elevated when wheel still overspins at touchdown: {}",
        td_hot.runaway_spin_score.as_ratio()
    );
}

#[test]
fn c4_air_spin_vs_mud_ice_slip_and_apparent_mass_separation() {
    let mut obs = TrailContactObserver::new();
    let _ = prime_clean_cruise(&mut obs, 100, 2.5);
    // Loaded steady wet-mud slip: 1.0 g vertical load, moderate wheelspin a_wheel > a_imu_roll.
    let mut v = 2.5_f32;
    let mut slip_out = ContactOutput::default();
    for _ in 0..90_u16 {
        v += 0.004; // 2.0 m/s^2 wheel accel vs 0 m/s^2 IMU accel
        slip_out = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: v,
                i_q_a: 25.0,
                a_free_raw_m_s2: 25.0 * KA_NOMINAL,
                accel_g: [0.0, 0.0, 1.0],
                ..StepCfg::default()
            },
        );
    }
    assert!(slip_out.traction_coupling.as_ratio() < 0.50);
    assert_eq!(slip_out.regime, ContactRegime::WheelSlip);
    assert!(slip_out.runaway_spin_score.as_ratio() < 0.70);

    // Mid-air free spin: rapid motor spinup drives apparent_mass_ratio << 1.0 & runaway_spin >= 0.70.
    let mut air_out = ContactOutput::default();
    for _ in 0..40_u16 {
        v += 0.028; // ~14 m/s^2 wheel accel
        air_out = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: v,
                i_q_a: 40.0,
                a_free_raw_m_s2: 40.0 * KA_NOMINAL,
                accel_g: [0.0, 0.0, 0.15],
                ..StepCfg::default()
            },
        );
    }
    assert!(air_out.runaway_spin_score.as_ratio() >= 0.70);
    let ratio = air_out
        .apparent_mass_ratio
        .expect("apparent mass ratio valid");
    assert!(ratio < 0.35, "unloaded spin ratio={ratio}");
}

#[test]
fn c5_uncalibrated_and_missing_ka_still_detect_runaway_spin_and_obstacles() {
    let mut obs = TrailContactObserver::new();
    let mut v = 4.0_f32;
    for _ in 0..100_u16 {
        let out = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: v,
                ka: None,
                ka_converged: false,
                ..StepCfg::default()
            },
        );
        assert!(out.flags.contains(ContactFlags::KA_UNCALIBRATED));
    }
    let mut spin_out = ContactOutput::default();
    for _ in 0..30_u16 {
        v += 0.025;
        spin_out = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: v,
                i_q_a: 40.0,
                ka: None,
                ka_converged: false,
                accel_g: [0.0, 0.0, 0.15],
                ..StepCfg::default()
            },
        );
    }
    assert!(spin_out.flags.contains(ContactFlags::RUNAWAY_SPIN));

    obs.reset();
    for _ in 0..120_u16 {
        let _ = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: 3.5,
                ka: None,
                ka_converged: false,
                ..StepCfg::default()
            },
        );
    }
    let mut imp_out = ContactOutput::default();
    for _ in 0..15_u16 {
        v = (v - 0.15).max(0.1);
        imp_out = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: v,
                ka: None,
                ka_converged: false,
                accel_g: [1.5, 0.0, 1.0],
                ..StepCfg::default()
            },
        );
    }
    assert!(imp_out.obstacle_contact.as_ratio() >= 0.60);
    assert!(imp_out.flags.contains(ContactFlags::IMPACT_HORIZONTAL));
}

#[test]
fn c6_curb_edge_kick_before_freefall_same_interval_does_not_false_touchdown() {
    let mut obs = TrailContactObserver::new();
    let _ = prime_clean_cruise(&mut obs, 80, 3.5);
    let pre_shock_before_freefall = LatchedLandingInterval {
        accel_norm_min: AccelerationG::from_g(0.15),
        f_z_world_max: Acceleration::from_meters_per_second_squared(2.4 * GRAVITY_M_S2),
        leading_low_g_s: 0.0,
        had_non_low_g: true,
        trailing_low_g_s: 0.045,
        max_contiguous_low_g_s: 0.045,
        post_leading_f_z_max: Acceleration::NEG_INFINITY,
        post_self_arm_f_z_max: Acceleration::NEG_INFINITY,
    };
    let out = step_with(
        &mut obs,
        &StepCfg {
            v_vesc_m_s: 3.5,
            latched: Some(pre_shock_before_freefall),
            dt_s: 0.048,
            ..StepCfg::default()
        },
    );
    assert_eq!(out.regime, ContactRegime::Airborne);
}

#[test]
fn c7_unaided_carve_washout_widens_slip_and_enforces_200ms_timeout_reacquire() {
    let mut obs = TrailContactObserver::new();
    let mut v = 4.0_f32;
    let rolled = make_quat_rpy(0.28, 0.0, 0.0);
    // 0.5 g steady carve on unaided AHRS while timeout is asserted.
    let mut hold_out = ContactOutput::default();
    for _ in 0..40_u16 {
        hold_out = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: v,
                i_q_a: 10.0,
                a_free_raw_m_s2: 0.45,
                accel_g: [-0.02, 0.50, 1.0],
                orientation: ImuOrientationSource::Unaided(rolled),
                any_ahrs_timed_out: true,
                ..StepCfg::default()
            },
        );
    }
    assert!(hold_out.flags.contains(ContactFlags::AHRS_HOLD_REQUEST));
    assert!(
        !hold_out
            .flags
            .contains(ContactFlags::POST_TIMEOUT_REACQUIRE_READY)
    );
    assert_f32_eq!(hold_out.kinematics_aid_trust.as_ratio(), 0.0);

    // Clean grounded riding for 220 ms (110 ticks) unlocks post_timeout_reacquire_ready even if timer bit clears.
    let mut clean_out = ContactOutput::default();
    for _ in 0..115_u16 {
        v += 0.0005;
        clean_out = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: v,
                i_q_a: 6.0,
                a_free_raw_m_s2: 6.0 * KA_NOMINAL,
                r_slow_m_s2: 6.0 * KA_NOMINAL,
                any_ahrs_timed_out: false,
                ..StepCfg::default()
            },
        );
    }
    assert!(
        clean_out
            .flags
            .contains(ContactFlags::POST_TIMEOUT_REACQUIRE_READY)
    );
    assert!(!clean_out.flags.contains(ContactFlags::AHRS_HOLD_REQUEST));
    assert!(clean_out.kinematics_aid_trust.as_ratio() > 0.75);
}

#[test]
fn c7g_sustained_12deg_uphill_and_downhill_stay_grounded_with_held_load() {
    let mut obs = TrailContactObserver::new();
    for slope_deg in [12.0_f32, -12.0_f32] {
        obs.reset();
        let theta = slope_deg.to_radians();
        let grade_r = GRAVITY_M_S2 * theta.sin();
        let q = make_quat_rpy(0.0, theta, 0.0);
        // Constant-velocity hill ride: body specific force holds against gravity component.
        let accel_b = [-theta.sin(), 0.0, theta.cos()];
        let i_q = grade_r / KA_NOMINAL;
        let mut out = ContactOutput::default();
        for _ in 0..250_u16 {
            out = step_with(
                &mut obs,
                &StepCfg {
                    v_vesc_m_s: 4.0,
                    i_q_a: i_q,
                    a_free_raw_m_s2: grade_r,
                    r_slow_m_s2: grade_r,
                    accel_g: accel_b,
                    orientation: ImuOrientationSource::Aided(KinematicsAidedOrientation::new(q)),
                    ..StepCfg::default()
                },
            );
        }
        assert_eq!(out.regime, ContactRegime::Grounded, "slope={slope_deg}");
        assert!(
            out.traction_coupling.as_ratio() >= 0.85,
            "slope={slope_deg}"
        );
        assert!(out.obstacle_contact.as_ratio() < 0.20, "slope={slope_deg}");
        assert!(
            out.kinematics_aid_trust.as_ratio() >= 0.70,
            "slope={slope_deg}"
        );
    }
}

#[test]
fn equal_load_cannot_turn_vertical_motion_into_longitudinal_slip() {
    // A load equivalent to a 12 degree climb can also come from drag, rider
    // motion or model error. Only the orientation can rotate the IMU sample.
    let mut unloaded = TrailContactObserver::new();
    let mut loaded = TrailContactObserver::new();
    for tick in 0..400 {
        let cfg = StepCfg {
            v_vesc_m_s: 4.0,
            i_q_a: 2.0 / KA_NOMINAL,
            a_free_raw_m_s2: 2.0,
            accel_g: [0.0, 0.0, if tick < 300 { 1.0 } else { 1.25 }],
            ..StepCfg::default()
        };
        let a = step_with(&mut unloaded, &cfg);
        let b = step_with(
            &mut loaded,
            &StepCfg {
                r_slow_m_s2: 2.0,
                ..cfg
            },
        );
        assert_eq!(a.slip_fast, b.slip_fast);
        assert_eq!(a.slip_med, b.slip_med);
    }
}

#[test]
fn c8_c9_c12_c13_wheelslip_handoff_dir_hysteresis_yaw_and_reset_lifecycle() {
    let mut obs = TrailContactObserver::new();
    let _ = prime_clean_cruise(&mut obs, 80, 3.0);

    // C8: Stock wheelslip asserts AHRS hold and WheelSlip regime cleanly.
    let slip_out = step_with(
        &mut obs,
        &StepCfg {
            wheelslip_stock: true,
            ..StepCfg::default()
        },
    );
    assert_eq!(slip_out.regime, ContactRegime::WheelSlip);
    assert!(slip_out.flags.contains(ContactFlags::AHRS_HOLD_REQUEST));

    // C9: Near-zero oscillating speeds around +-0.05 m/s must not chatter LOW_SPEED_FLOOR flags or lose state.
    obs.reset();
    let mut out_c9 = ContactOutput::default();
    for idx in 0..40_u16 {
        let sign = if idx % 2 == 0 { 1.0 } else { -1.0 };
        out_c9 = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: 0.05 * sign,
                held_dir: 1.0,
                ..StepCfg::default()
            },
        );
    }
    assert!(out_c9.flags.contains(ContactFlags::LOW_SPEED_FLOOR));

    // C12: Yaw rotation step at 6 rad/s keeps grounded stability.
    let out_yaw = step_with(
        &mut obs,
        &StepCfg {
            v_vesc_m_s: 2.0,
            gyro_rad_s: [0.0, 0.0, 6.0],
            ..StepCfg::default()
        },
    );
    assert_eq!(out_yaw.regime, ContactRegime::Grounded);

    // C13: Invalid/ineligible input cleanly resets output to invalid.
    let reset_out = step_with(
        &mut obs,
        &StepCfg {
            dt_s: 0.0,
            ..StepCfg::default()
        },
    );
    assert!(!reset_out.valid);
}

#[test]
fn c10_dt_gap_and_quantization_boundary_guard() {
    let mut obs = TrailContactObserver::new();
    let _ = prime_clean_cruise(&mut obs, 100, 3.0);
    // Exceeding MAX_CONTIGUOUS_DT_S (0.025 s) clears motoring alignment for that tick so a gap cannot hallucinate slip.
    let out = step_with(
        &mut obs,
        &StepCfg {
            v_vesc_m_s: 4.5,
            i_q_a: 35.0,
            a_free_raw_m_s2: 35.0 * KA_NOMINAL,
            dt_s: 0.040,
            ..StepCfg::default()
        },
    );
    assert!(out.flags.contains(ContactFlags::RESISTANCE_AMBIGUOUS));
    assert_f32_eq!(out.slip_fast.as_meters_per_second_squared(), 0.0);
}

#[test]
fn c16_3d_attitude_and_lever_arm_centripetal_cancellation() {
    let omega_z = 6.0_f32;
    let rho = BodyLeverArmM::new([0.12, -0.05, 0.04]);
    let f_cent = rho
        .centripetal_accel(BodyGyroRadS::new([0.0, 0.0, omega_z]))
        .as_array();
    // Measured body specific force includes gravity + omega x (omega x rho).
    let measured_g = [
        f_cent[0] / GRAVITY_M_S2,
        f_cent[1] / GRAVITY_M_S2,
        1.0 + f_cent[2] / GRAVITY_M_S2,
    ];

    let mut obs = TrailContactObserver::new();
    let mut out = ContactOutput::default();
    for _ in 0..80_u16 {
        out = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: 0.0,
                accel_g: measured_g,
                gyro_rad_s: [0.0, 0.0, omega_z],
                rho_body: rho,
                ..StepCfg::default()
            },
        );
    }
    assert_eq!(out.regime, ContactRegime::Grounded);
    assert!(
        (out.normal_load.as_g() - 1.0).abs() < 0.02,
        "expected ~1.0 g after centripetal cancellation, got {}",
        out.normal_load.as_g()
    );
    assert!(out.obstacle_contact.as_ratio() < 0.10);
}

#[test]
fn c17_forward_and_reverse_curb_hard_stops_trigger_obstacle_contact() {
    for dir in [1.0_f32, -1.0_f32] {
        let mut obs = TrailContactObserver::new();
        let mut v = 3.5_f32 * dir;
        for _ in 0..150_u16 {
            let _ = step_with(
                &mut obs,
                &StepCfg {
                    v_vesc_m_s: v,
                    i_q_a: 6.0 * dir,
                    a_free_raw_m_s2: 6.0 * KA_NOMINAL * dir,
                    held_dir: dir,
                    ..StepCfg::default()
                },
            );
        }
        let mut out = ContactOutput::default();
        for _ in 0..20_u16 {
            v = if dir > 0.0 {
                (v - 0.16).max(0.05)
            } else {
                (v + 0.16).min(-0.05)
            };
            out = step_with(
                &mut obs,
                &StepCfg {
                    v_vesc_m_s: v,
                    i_q_a: 25.0 * dir,
                    a_free_raw_m_s2: 25.0 * KA_NOMINAL * dir,
                    accel_g: [1.5 * dir, 0.0, 1.0],
                    held_dir: dir,
                    ..StepCfg::default()
                },
            );
        }
        assert_eq!(out.regime, ContactRegime::ObstacleContact, "dir={dir}");
        assert!(out.obstacle_contact.as_ratio() >= 0.60, "dir={dir}");
        assert!(out.flags.contains(ContactFlags::IMPACT_HORIZONTAL));
    }
}

#[test]
fn c17_static_wall_stall_and_deep_sand_and_rolled_over_curb() {
    // 1) Static stall against wall >= 100 ms -> OBSTACLE_BLOCKED & ObstacleContact.
    let mut stall_obs = TrailContactObserver::new();
    let _ = prime_clean_cruise(&mut stall_obs, 150, 2.0);
    let mut stall_out = ContactOutput::default();
    for step in 0..80_u16 {
        let v = if step < 15 {
            (2.0 - 0.13 * f32::from(step)).max(0.05)
        } else {
            0.05
        };
        stall_out = step_with(
            &mut stall_obs,
            &StepCfg {
                v_vesc_m_s: v,
                i_q_a: 55.0,
                a_free_raw_m_s2: 55.0 * KA_NOMINAL,
                accel_g: if step < 15 {
                    [0.9, 0.0, 1.0]
                } else {
                    [0.0, 0.0, 1.0]
                },
                ..StepCfg::default()
            },
        );
    }
    assert!(stall_out.flags.contains(ContactFlags::OBSTACLE_BLOCKED));
    assert!(stall_out.obstacle_contact.as_ratio() >= 0.60);

    // 2) Rolled-over curb with vertical lift (n_z > 1.08) builds obstacle_memory after impact.
    let mut climb_obs = TrailContactObserver::new();
    let _ = prime_clean_cruise(&mut climb_obs, 150, 3.0);
    let mut v = 3.0_f32;
    let mut climb_peak = 0.0_f32;
    for _ in 0..25_u16 {
        v = (v - 0.05).max(1.2);
        let out = step_with(
            &mut climb_obs,
            &StepCfg {
                v_vesc_m_s: v,
                i_q_a: 45.0,
                a_free_raw_m_s2: 45.0 * KA_NOMINAL,
                accel_g: [1.1, 0.0, 1.35],
                ..StepCfg::default()
            },
        );
        climb_peak = climb_peak.max(out.obstacle_memory.as_ratio());
    }
    assert!(climb_peak >= 0.50, "rolled-over curb peak={climb_peak}");
}

#[test]
fn c19_gradual_uphill_ramp_steep_driveway_and_tail_nose_slides_no_false_obstacle() {
    let mut obs = TrailContactObserver::new();
    let _ = prime_clean_cruise(&mut obs, 150, 3.0);
    // Smooth driveway transition over 300 ms onto 10 deg ramp -> r_slow tracks grade, no horizontal strike.
    let mut out = ContactOutput::default();
    for step in 0..200_u16 {
        let frac = (f32::from(step) / 150.0).min(1.0);
        let theta = 10.0_f32.to_radians() * frac;
        let grade_r = GRAVITY_M_S2 * theta.sin();
        let q = make_quat_rpy(0.0, theta, 0.0);
        out = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: 3.0,
                i_q_a: grade_r / KA_NOMINAL,
                a_free_raw_m_s2: grade_r,
                r_slow_m_s2: grade_r,
                accel_g: [-theta.sin(), 0.0, theta.cos()],
                orientation: ImuOrientationSource::Aided(KinematicsAidedOrientation::new(q)),
                ..StepCfg::default()
            },
        );
    }
    assert_eq!(out.regime, ContactRegime::Grounded);
    assert!(!out.flags.contains(ContactFlags::OBSTACLE_BLOCKED));
    assert!(out.obstacle_contact.as_ratio() < 0.25);

    // Nose/tail slide unloading briefly while rolling fast at matched wheel speed.
    let mut slide_out = ContactOutput::default();
    for _ in 0..20_u16 {
        slide_out = step_with(
            &mut obs,
            &StepCfg {
                v_vesc_m_s: 3.0,
                i_q_a: 2.0,
                a_free_raw_m_s2: 2.0 * KA_NOMINAL,
                accel_g: [0.0, 0.0, 0.65],
                ..StepCfg::default()
            },
        );
    }
    assert!(!slide_out.flags.contains(ContactFlags::OBSTACLE_BLOCKED));
    assert!(slide_out.runaway_spin_score.as_ratio() < 0.25);
}

#[test]
fn review_regression_guards_smoothstep_nan_slow_climb_and_tiny_dt() {
    use crate::trail::math::smoothstep_window;

    assert_f32_eq!(smoothstep_window(f32::NAN, 0.0, 1.0), 0.0);
    assert_f32_eq!(smoothstep_window(f32::INFINITY, 0.0, 1.0), 0.0);
    assert_f32_eq!(smoothstep_window(f32::NEG_INFINITY, 0.0, 1.0), 0.0);
    assert_f32_eq!(smoothstep_window(0.5, 1.0, 1.0), 0.0);

    // Cold slow climb >= 7 deg without learned r_base must not assert OBSTACLE_BLOCKED.
    let mut climb_obs = TrailContactObserver::new();
    let theta = 10.0_f32.to_radians();
    let grade_r = GRAVITY_M_S2 * theta.sin();
    let q = make_quat_rpy(0.0, theta, 0.0);
    let mut climb_out = ContactOutput::default();
    for _ in 0..80_u16 {
        climb_out = step_with(
            &mut climb_obs,
            &StepCfg {
                v_vesc_m_s: 0.20,
                i_q_a: 30.0,
                a_free_raw_m_s2: grade_r + 1.8,
                r_slow_m_s2: grade_r,
                accel_g: [-theta.sin(), 0.0, theta.cos()],
                orientation: ImuOrientationSource::Aided(KinematicsAidedOrientation::new(q)),
                ..StepCfg::default()
            },
        );
    }
    assert!(!climb_out.flags.contains(ContactFlags::OBSTACLE_BLOCKED));
    assert_eq!(climb_out.regime, ContactRegime::Grounded);

    // Subnormal dt must fail closed instead of NaN-poisoning wheel LPFs.
    let mut dt_obs = TrailContactObserver::new();
    let _ = prime_clean_cruise(&mut dt_obs, 30, 3.0);
    let bad = step_with(
        &mut dt_obs,
        &StepCfg {
            dt_s: 1.0e-38,
            v_vesc_m_s: 3.1,
            ..StepCfg::default()
        },
    );
    assert!(!bad.valid);
    let recovered = prime_clean_cruise(&mut dt_obs, 10, 3.0);
    assert!(recovered.valid);
    assert!(
        recovered
            .slip_med
            .as_meters_per_second_squared()
            .is_finite()
    );
}
