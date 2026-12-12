use super::*;
use crate::trail::{
    AngularVelocity, Current, LongitudinalLoadObserver, ObserverInput, Speed, VehicleSpeed,
};

fn make_observer_test_input(
    dt_s: f32,
    v_m_s: f32,
    i_q_meas_a: f32,
    k_t: f32,
    wheel_radius: WheelRadius,
) -> ObserverInput {
    ObserverInput {
        dt: VescSeconds::from_seconds(dt_s),
        eligible: true,
        wheelslip: false,
        v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(v_m_s)),
        gyro_axle: AngularVelocity::ZERO,
        i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q_meas_a)),
        torque_constant: TorqueConstant::try_new(k_t).expect("valid torque constant"),
        wheel_radius,
    }
}

fn run_online_id_plant_sweep(
    propulsion_gain: f32,
    rolling_drag: f32,
    aero_drag: f32,
    pack_res: f32,
    stator_res: f32,
) -> OnlineIdOutput {
    let mut observer = LongitudinalLoadObserver::new();
    let mut tracker = TrailOnlineIdTracker::new();
    let cfg = TrailConfigV1 {
        calibration_id: 1,
        ..TrailConfigV1::DEFAULT
    };
    let psi_f = 0.012_f32;
    let v_ocv = 75.6_f32;
    let dt_s = 0.002_f32;
    let mut v_m_s = 2.0_f32;
    let mut out = OnlineIdOutput::default();

    for step in 0_u16..2_500 {
        let elapsed_s = f32::from(step) * dt_s;
        let i_q_cmd = if step < 400 {
            18.0
        } else {
            12.0 + 22.0 * (2.2 * elapsed_s).sin() + 8.0 * (5.1 * elapsed_s).cos()
        };
        let held_dir = if v_m_s >= 0.0 { 1.0 } else { -1.0 };
        let a_true =
            propulsion_gain * i_q_cmd - rolling_drag * held_dir - aero_drag * v_m_s * v_m_s.abs();
        v_m_s = (v_m_s + a_true * dt_s).clamp(0.6, 9.0);
        let obs = observer.step(
            &cfg,
            make_observer_test_input(dt_s, v_m_s, i_q_cmd, 0.4, WheelRadius::DEFAULT),
        );
        let i_batt = if (step / 175) % 2 == 1 { 24.0 } else { 0.0 };
        let erpm = ElectricalSpeed::from_revolutions_per_minute(if step < 400 {
            200.0
        } else {
            v_m_s * 1_200.0
        });
        let omega_e = erpm.as_radians_per_second();
        out = tracker.step(
            &cfg,
            OnlineIdInput {
                dt: VescSeconds::from_seconds(dt_s),
                eligible: true,
                observer_valid: obs.is_primed(),
                wheelslip: false,
                v_board: obs.v_board,
                a_meas_board: obs.a_meas_board,
                held_dir: obs.held_dir,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q_cmd)),
                torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                wheel_radius: WheelRadius::DEFAULT,
                yaw_rate: WorldYawRate::ZERO,
                roll: Angle::ZERO,
                v_bus: InputVoltage::from_volts(v_ocv - pack_res * i_batt),
                i_batt_unfiltered: InputCurrent::from_amps(i_batt),
                foc_i_d: Some(DCurrent::ZERO),
                foc_i_q: Some(QCurrent::from_amps(i_q_cmd)),
                foc_v_d: Some(DVoltage::ZERO),
                foc_v_q: Some(QVoltage::from_volts(stator_res * i_q_cmd + omega_e * psi_f)),
                electrical_speed: erpm,
                foc_motor_l: Inductance::from_henries(0.000_05),
                foc_motor_flux_linkage: FluxLinkage::from_webers(psi_f),
                foc_motor_r: Resistance::from_ohms(0.04),
                f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                slip_imu: Some(LongitudinalSlip::ZERO),
            },
        );
    }
    out
}

#[test]
fn online_id_converges_on_perturbed_ka_r_pack_and_elevated_r_s() {
    let out = run_online_id_plant_sweep(0.068, 0.22, 0.006, 0.25, 0.085);
    assert!(out.rls_valid);
    assert!((out.rls_k_a_est - 0.068).abs() < 0.01);
    assert!((out.rls_a_rr_est - 0.22).abs() < 0.12);
    assert!((out.rls_k_v_est - 0.006).abs() < 0.0025);
    assert!(out.r_pack_valid);
    assert!((out.r_pack_ohm - 0.25).abs() < 0.03);
    assert!(out.r_s_valid);
    assert!((out.r_s_est_ohm - 0.085).abs() < 0.01);
    assert!(out.foc_duty_pred.is_some_and(|duty| duty > 0.0));
}

#[test]
fn rls_stays_gated_during_steady_hill_cruise_and_high_yaw_carving() {
    let mut observer = LongitudinalLoadObserver::new();
    let mut tracker = TrailOnlineIdTracker::new();
    let cfg = TrailConfigV1::DEFAULT;

    for _ in 0..100 {
        let obs = observer.step(
            &cfg,
            make_observer_test_input(0.002, 4.0, 15.0, 0.4, WheelRadius::DEFAULT),
        );
        let out = tracker.step(
            &cfg,
            OnlineIdInput {
                dt: VescSeconds::from_seconds(0.002),
                eligible: true,
                observer_valid: obs.is_primed(),
                wheelslip: false,
                v_board: obs.v_board,
                a_meas_board: obs.a_meas_board,
                held_dir: obs.held_dir,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(15.0)),
                torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                wheel_radius: WheelRadius::DEFAULT,
                yaw_rate: WorldYawRate::from_radians_per_second(0.8),
                roll: Angle::from_degrees(18.0),
                v_bus: InputVoltage::from_volts(72.0),
                i_batt_unfiltered: InputCurrent::from_amps(5.0),
                foc_i_d: None,
                foc_i_q: None,
                foc_v_d: None,
                foc_v_q: None,
                electrical_speed: ElectricalSpeed::from_revolutions_per_minute(4_000.0),
                foc_motor_l: Inductance::ZERO,
                foc_motor_flux_linkage: FluxLinkage::from_webers(0.01),
                foc_motor_r: Resistance::from_ohms(0.04),
                f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                slip_imu: Some(LongitudinalSlip::ZERO),
            },
        );
        assert!(!out.rls_valid);
    }
}

#[test]
fn reset_clears_r_pack_and_r_s_validity_flags() {
    let converged = run_online_id_plant_sweep(0.068, 0.22, 0.006, 0.25, 0.085);
    assert!(converged.r_pack_valid);
    assert!(converged.r_s_valid);

    let mut tracker = TrailOnlineIdTracker::new();
    tracker.set_flag(STATUS_RLS_VALID | STATUS_RPACK_VALID | STATUS_RS_VALID);
    tracker.reset();
    let after = tracker.current_output(&TrailConfigV1::DEFAULT, None);
    assert!(!after.rls_valid);
    assert!(!after.r_pack_valid);
    assert!(!after.r_s_valid);
}

#[test]
fn straight_steady_hill_cruise_withholds_rls_valid_and_negative_r_pack_is_rejected() {
    let mut observer = LongitudinalLoadObserver::new();
    let mut tracker = TrailOnlineIdTracker::new();
    let cfg = TrailConfigV1::DEFAULT;

    for step in 0..200 {
        let obs = observer.step(
            &cfg,
            make_observer_test_input(0.002, 4.0, 15.0, 0.4, WheelRadius::DEFAULT),
        );
        // Positive dv_bus under positive di_batt yields negative -dv_bus/di_batt and must be rejected.
        let i_batt = if step >= 80 { 24.0 } else { 0.0 };
        let v_bus = if step >= 80 { 71.0 } else { 70.0 };
        let out = tracker.step(
            &cfg,
            OnlineIdInput {
                dt: VescSeconds::from_seconds(0.002),
                eligible: true,
                observer_valid: obs.is_primed(),
                wheelslip: false,
                v_board: obs.v_board,
                a_meas_board: obs.a_meas_board,
                held_dir: obs.held_dir,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(15.0)),
                torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                wheel_radius: WheelRadius::DEFAULT,
                yaw_rate: WorldYawRate::ZERO,
                roll: Angle::ZERO,
                v_bus: InputVoltage::from_volts(v_bus),
                i_batt_unfiltered: InputCurrent::from_amps(i_batt),
                foc_i_d: None,
                foc_i_q: None,
                foc_v_d: None,
                foc_v_q: None,
                electrical_speed: ElectricalSpeed::from_revolutions_per_minute(4_000.0),
                foc_motor_l: Inductance::ZERO,
                foc_motor_flux_linkage: FluxLinkage::from_webers(0.01),
                foc_motor_r: Resistance::from_ohms(0.04),
                f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                slip_imu: Some(LongitudinalSlip::ZERO),
            },
        );
        assert!(!out.rls_valid);
        assert!(!out.r_pack_valid);
    }
}

fn make_online_id_test_input(
    dt_s: f32,
    observer_valid: bool,
    (v_board, a_meas_board, held_dir): (BoardSpeed, Acceleration, f32),
    i_q_meas_a: f32,
    yaw_rate_rad_s: f32,
    roll_deg: f32,
) -> OnlineIdInput {
    OnlineIdInput {
        dt: VescSeconds::from_seconds(dt_s),
        eligible: true,
        observer_valid,
        wheelslip: false,
        v_board,
        a_meas_board,
        held_dir,
        i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q_meas_a)),
        torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
        wheel_radius: WheelRadius::DEFAULT,
        yaw_rate: WorldYawRate::from_radians_per_second(yaw_rate_rad_s),
        roll: Angle::from_degrees(roll_deg),
        v_bus: InputVoltage::from_volts(72.0),
        i_batt_unfiltered: InputCurrent::ZERO,
        foc_i_d: None,
        foc_i_q: None,
        foc_v_d: None,
        foc_v_q: None,
        electrical_speed: ElectricalSpeed::from_revolutions_per_minute(
            v_board.as_meters_per_second() * 1_200.0,
        ),
        foc_motor_l: Inductance::from_henries(0.000_05),
        foc_motor_flux_linkage: FluxLinkage::from_webers(0.012),
        foc_motor_r: Resistance::from_ohms(0.04),
        f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
        slip_imu: Some(LongitudinalSlip::ZERO),
    }
}

#[test]
fn rls_throttle_liftoff_does_not_explode_ka() {
    let mut observer = LongitudinalLoadObserver::new();
    let mut tracker = TrailOnlineIdTracker::new();
    let cfg = TrailConfigV1::DEFAULT;
    let dt_s = 0.002_f32;
    let true_k_a = 0.055_f32;
    let true_a_rr = 0.20_f32;
    let true_k_v = 0.004_f32;
    let mut v_m_s = 2.0_f32;
    let mut out = OnlineIdOutput::default();

    // Phase 1: genuine flat-ground excitation so delta_ka converges on `true_k_a`.
    for step in 0_u16..2_000 {
        let t = f32::from(step) * dt_s;
        let i_q_cmd = 14.0 + 16.0 * (2.5 * t).sin();
        let a_true = true_k_a * i_q_cmd - true_a_rr - true_k_v * v_m_s * v_m_s.abs();
        v_m_s = (v_m_s + a_true * dt_s).clamp(0.8, 9.0);
        let obs = observer.step(
            &cfg,
            make_observer_test_input(dt_s, v_m_s, i_q_cmd, 0.4, WheelRadius::DEFAULT),
        );
        out = tracker.step(
            &cfg,
            make_online_id_test_input(
                dt_s,
                obs.is_primed(),
                (obs.v_board, obs.a_meas_board, obs.held_dir),
                i_q_cmd,
                0.0,
                0.0,
            ),
        );
    }
    assert!(out.rls_valid);
    assert!(
        (out.rls_k_a_est - true_k_a).abs() < 0.005,
        "pre-liftoff k_a={} expected={true_k_a}",
        out.rls_k_a_est
    );

    // Phase 2: repeated throttle lift-offs (+25 A -> 0 A, and +2.9 A -> -0.4 A) while
    // `a_meas` decays with `observer_tau_s = 0.12 s`.
    for cycle in 0_u8..4 {
        let lift_steps = if cycle % 2 == 0 { 200_u16 } else { 150_u16 };
        for step in 0_u16..350 {
            let i_q_cmd = if step < 150 {
                25.0
            } else if cycle % 2 == 0 {
                0.0
            } else if step < 160 {
                2.9
            } else {
                -0.4
            };
            let a_true = true_k_a * i_q_cmd - true_a_rr - true_k_v * v_m_s * v_m_s.abs();
            v_m_s = (v_m_s + a_true * dt_s).clamp(0.8, 9.0);
            let obs = observer.step(
                &cfg,
                make_observer_test_input(dt_s, v_m_s, i_q_cmd, 0.4, WheelRadius::DEFAULT),
            );
            // Inject a +0.22 m/s^2 residual offset on the +2.9 -> -0.4 lift-off window
            // matching the Run 4 hardware lag symptom.
            let a_meas = if cycle % 2 == 1 && step >= 150 && step < lift_steps + 100 {
                Acceleration::from_meters_per_second_squared(
                    obs.a_meas_board.as_meters_per_second_squared().max(0.22),
                )
            } else {
                obs.a_meas_board
            };
            out = tracker.step(
                &cfg,
                make_online_id_test_input(
                    dt_s,
                    obs.is_primed(),
                    (obs.v_board, a_meas, obs.held_dir),
                    i_q_cmd,
                    0.0,
                    0.0,
                ),
            );
            assert!(
                (out.rls_k_a_est - true_k_a).abs() < 0.005,
                "cycle={cycle} step={step} k_a={} expected={true_k_a}",
                out.rls_k_a_est
            );
        }
    }
}

#[test]
fn rls_rejects_hard_brake_jerk_aided_carving_circle_and_bump_impulse() {
    let mut observer = LongitudinalLoadObserver::new();
    let mut tracker = TrailOnlineIdTracker::new();
    let cfg = TrailConfigV1::DEFAULT;
    let dt_s = 0.002_f32;
    let true_k_a = 0.055_f32;
    let true_a_rr = 0.20_f32;
    let true_k_v = 0.004_f32;
    let mut v_m_s = 2.0_f32;
    let mut out = OnlineIdOutput::default();

    for step in 0_u16..1_500 {
        let t = f32::from(step) * dt_s;
        let i_q_cmd = 14.0 + 16.0 * (2.5 * t).sin();
        let a_true = true_k_a * i_q_cmd - true_a_rr - true_k_v * v_m_s * v_m_s.abs();
        v_m_s = (v_m_s + a_true * dt_s).clamp(0.8, 9.0);
        let obs = observer.step(
            &cfg,
            make_observer_test_input(dt_s, v_m_s, i_q_cmd, 0.4, WheelRadius::DEFAULT),
        );
        out = tracker.step(
            &cfg,
            make_online_id_test_input(
                dt_s,
                obs.is_primed(),
                (obs.v_board, obs.a_meas_board, obs.held_dir),
                i_q_cmd,
                0.0,
                0.0,
            ),
        );
    }
    let baseline_ka = out.rls_k_a_est;
    let baseline_arr = out.rls_a_rr_est;
    assert!((baseline_ka - true_k_a).abs() < 0.005);

    let v4 = BoardSpeed::from_meters_per_second(4.0);
    // Hard pendulum brake jerk: |a_meas| = 4.5 m/s^2, i_q = -50 A must be completely gated out.
    let brake_in = make_online_id_test_input(
        dt_s,
        true,
        (v4, Acceleration::from_meters_per_second_squared(-4.5), 1.0),
        -50.0,
        0.0,
        0.0,
    );
    for _ in 0..250 {
        let brake_out = tracker.step(&cfg, brake_in);
        assert_f32_eq!(brake_out.rls_k_a_est, baseline_ka);
        assert_f32_eq!(brake_out.rls_a_rr_est, baseline_arr);
    }

    // Carving circle with aided roll = 8.3 deg (even at low yaw rate) must be gated out.
    let carve_in = make_online_id_test_input(
        dt_s,
        true,
        (v4, Acceleration::from_meters_per_second_squared(0.25), 1.0),
        18.0,
        0.15,
        8.3,
    );
    for _ in 0..500 {
        let carve_out = tracker.step(&cfg, carve_in);
        assert_f32_eq!(carve_out.rls_k_a_est, baseline_ka);
        assert_f32_eq!(carve_out.rls_a_rr_est, baseline_arr);
    }

    // 0.5 s mat/bump disturbance within accel gate must not yank `k_a` wildly.
    let bump_in = make_online_id_test_input(
        dt_s,
        true,
        (v4, Acceleration::from_meters_per_second_squared(1.8), 1.0),
        10.0,
        0.0,
        0.0,
    );
    let mut bump_out = out;
    for _ in 0..250 {
        bump_out = tracker.step(&cfg, bump_in);
    }
    assert!(
        (bump_out.rls_k_a_est - baseline_ka).abs() < 0.005,
        "bump shifted k_a from {baseline_ka} to {}",
        bump_out.rls_k_a_est
    );
}

#[test]
fn rls_dt_scaled_forgetting_is_consistent_across_tick_rates() {
    let run_at_dt = |dt_s: f32, steps: u16| -> OnlineIdOutput {
        let mut observer = LongitudinalLoadObserver::new();
        let mut tracker = TrailOnlineIdTracker::new();
        let cfg = TrailConfigV1::DEFAULT;
        let mut v_m_s = 2.0_f32;
        let mut out = OnlineIdOutput::default();
        for step in 0..steps {
            let t = f32::from(step) * dt_s;
            let i_q_cmd = 12.0 + 20.0 * (2.2 * t).sin();
            let a_true = 0.068 * i_q_cmd - 0.22 - 0.006 * v_m_s * v_m_s.abs();
            v_m_s = (v_m_s + a_true * dt_s).clamp(0.6, 9.0);
            let obs = observer.step(
                &cfg,
                make_observer_test_input(dt_s, v_m_s, i_q_cmd, 0.4, WheelRadius::DEFAULT),
            );
            out = tracker.step(
                &cfg,
                make_online_id_test_input(
                    dt_s,
                    obs.is_primed(),
                    (obs.v_board, obs.a_meas_board, obs.held_dir),
                    i_q_cmd,
                    0.0,
                    0.0,
                ),
            );
        }
        out
    };

    let out_500hz = run_at_dt(0.002, 2_500);
    let out_250hz = run_at_dt(0.004, 1_250);
    assert!(out_500hz.rls_valid);
    assert!(out_250hz.rls_valid);
    assert!((out_500hz.rls_k_a_est - 0.068).abs() < 0.005);
    assert!((out_250hz.rls_k_a_est - 0.068).abs() < 0.005);
    assert!(
        (out_500hz.rls_k_a_est - out_250hz.rls_k_a_est).abs() < 0.002,
        "500Hz={} 250Hz={}",
        out_500hz.rls_k_a_est,
        out_250hz.rls_k_a_est
    );
}

fn assert_parked_and_disable_resets_slew(
    tracker: &mut TrailOnlineIdTracker,
    cfg: &TrailConfigV1,
    expected_est: f32,
    expected_prior: f32,
) {
    let parked = tracker.persisted_output(cfg);
    assert!(parked.rls_valid);
    assert!(parked.foc_duty_pred.is_none());
    assert_f32_eq!(parked.rls_k_a_est, expected_est);

    let manual_cfg = TrailConfigV1 {
        calibration_id: 7,
        ..*cfg
    };
    assert_eq!(tracker.active_propulsion_gain(&manual_cfg), None);
    let disabled_cfg = TrailConfigV1 {
        auto_calibrate_ka_enable: false,
        ..*cfg
    };
    assert_eq!(tracker.active_propulsion_gain(&disabled_cfg), None);
    assert!(!tracker.persisted_output(&disabled_cfg).rls_valid);
    let reenabled_ka = tracker
        .active_propulsion_gain(cfg)
        .expect("converged gain re-enabled")
        .as_m_s2_per_a();
    assert!(
        (reenabled_ka - expected_prior).abs() < 1.0e-4,
        "disabling auto-calibrate must reset slewed active_k_a to prior {expected_prior}, got {reenabled_ka}"
    );
}

#[test]
fn delta_ka_auto_calibrator_is_hill_immune_converges_from_wrong_weight_and_survives_stops() {
    let true_k_a = 0.059_f32;
    let true_a_rr = 0.18_f32;
    let wheel_radius = WheelRadius::try_new(0.1325).expect("pint radius");
    let k_t = 0.62775_f32;
    let dt_s = 0.002_f32;

    for init_mass_kg in [55.0_f32, 120.0_f32] {
        let mut observer = LongitudinalLoadObserver::new();
        let mut tracker = TrailOnlineIdTracker::new();
        let cfg = TrailConfigV1 {
            auto_calibrate_ka_enable: true,
            mass_kg: init_mass_kg,
            ..TrailConfigV1::DEFAULT
        };
        let mut v_m_s = 2.0_f32;
        let mut out = OnlineIdOutput::default();

        for (phase_idx, grade_load_m_s2) in [0.8_f32, -0.8_f32].into_iter().enumerate() {
            if phase_idx == 1 {
                tracker.reset_ride_filters();
                observer.reset();
            }
            for step in 0_u16..2_500 {
                let t = f32::from(step) * dt_s;
                let i_q_base = (grade_load_m_s2 + true_a_rr) / true_k_a;
                let i_q_cmd = i_q_base + 18.0 * (2.4 * t).sin();
                let a_true = true_k_a * i_q_cmd - true_a_rr - grade_load_m_s2;
                v_m_s = (v_m_s + a_true * dt_s).clamp(1.0, 8.0);

                let override_ka = tracker.active_propulsion_gain(&cfg);
                let obs = observer.step_with_propulsion_gain(
                    &cfg,
                    make_observer_test_input(dt_s, v_m_s, i_q_cmd, k_t, wheel_radius),
                    override_ka,
                );
                out = tracker.step(
                    &cfg,
                    OnlineIdInput {
                        dt: VescSeconds::from_seconds(dt_s),
                        eligible: true,
                        observer_valid: obs.is_primed(),
                        wheelslip: false,
                        v_board: obs.v_board,
                        a_meas_board: obs.a_meas_board,
                        held_dir: obs.held_dir,
                        i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q_cmd)),
                        torque_constant: TorqueConstant::try_new(k_t)
                            .expect("valid torque constant"),
                        wheel_radius,
                        yaw_rate: WorldYawRate::ZERO,
                        roll: Angle::ZERO,
                        f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                        slip_imu: Some(LongitudinalSlip::ZERO),
                        ..OnlineIdInput::default()
                    },
                );
            }
        }

        assert!(out.rls_valid, "init_mass={init_mass_kg} should converge");
        assert!((out.rls_k_a_est - true_k_a).abs() < 0.006);
        let active_ka = tracker
            .active_propulsion_gain(&cfg)
            .expect("active calibrated k_a")
            .as_m_s2_per_a();
        assert!((active_ka - true_k_a).abs() < 0.015);
        let prior = k_t / (wheel_radius.as_meters() * init_mass_kg);
        assert_parked_and_disable_resets_slew(&mut tracker, &cfg, out.rls_k_a_est, prior);
    }
}

#[test]
fn delta_ka_requires_valid_slip_and_pairs_rls_validity() {
    let wheel_radius = WheelRadius::try_new(0.1325).expect("pint radius");
    let k_t = 0.62775_f32;
    let dt_s = 0.002_f32;
    let true_k_a = 0.059_f32;

    let mut observer = LongitudinalLoadObserver::new();
    let mut tracker = TrailOnlineIdTracker::new();
    let cfg = TrailConfigV1 {
        auto_calibrate_ka_enable: true,
        mass_kg: 120.0,
        ..TrailConfigV1::DEFAULT
    };
    let mut v_m_s = 2.0_f32;
    let mut last_out = OnlineIdOutput::default();
    for step in 0_u16..2_000 {
        let t = f32::from(step) * dt_s;
        let i_q_cmd = 14.0 + 18.0 * (2.4 * t).sin();
        v_m_s = (v_m_s + (true_k_a * i_q_cmd - 0.18) * dt_s).clamp(1.0, 8.0);
        let obs = observer.step(
            &cfg,
            make_observer_test_input(dt_s, v_m_s, i_q_cmd, k_t, wheel_radius),
        );
        last_out = tracker.step(
            &cfg,
            OnlineIdInput {
                dt: VescSeconds::from_seconds(dt_s),
                eligible: true,
                observer_valid: obs.is_primed(),
                wheelslip: false,
                v_board: obs.v_board,
                a_meas_board: obs.a_meas_board,
                held_dir: obs.held_dir,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q_cmd)),
                torque_constant: TorqueConstant::try_new(k_t).expect("valid torque constant"),
                wheel_radius,
                yaw_rate: WorldYawRate::ZERO,
                roll: Angle::ZERO,
                f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                slip_imu: None,
                ..OnlineIdInput::default()
            },
        );
    }
    assert!(
        !last_out.rls_valid,
        "unconverged delta_ka must not borrow 3-param STATUS_RLS_VALID when slip_imu is None"
    );
    assert_eq!(tracker.active_propulsion_gain(&cfg), None);

    let manual_cfg = TrailConfigV1 {
        calibration_id: 42,
        ..cfg
    };
    let mut manual_observer = LongitudinalLoadObserver::new();
    let mut manual_tracker = TrailOnlineIdTracker::new();
    let mut manual_v_m_s = 2.0_f32;
    let mut manual_out = OnlineIdOutput::default();
    for step in 0_u16..2_000 {
        let t = f32::from(step) * dt_s;
        let i_q_cmd = 14.0 + 18.0 * (2.4 * t).sin();
        manual_v_m_s = (manual_v_m_s + (true_k_a * i_q_cmd - 0.18) * dt_s).clamp(1.0, 8.0);
        let obs = manual_observer.step(
            &manual_cfg,
            make_observer_test_input(dt_s, manual_v_m_s, i_q_cmd, k_t, wheel_radius),
        );
        manual_out = manual_tracker.step(
            &manual_cfg,
            OnlineIdInput {
                dt: VescSeconds::from_seconds(dt_s),
                eligible: true,
                observer_valid: obs.is_primed(),
                wheelslip: false,
                v_board: obs.v_board,
                a_meas_board: obs.a_meas_board,
                held_dir: obs.held_dir,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q_cmd)),
                torque_constant: TorqueConstant::try_new(k_t).expect("valid torque constant"),
                wheel_radius,
                yaw_rate: WorldYawRate::ZERO,
                roll: Angle::ZERO,
                f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                slip_imu: None,
                ..OnlineIdInput::default()
            },
        );
    }
    assert!(manual_out.rls_valid);
    assert!((manual_out.rls_k_a_est - true_k_a).abs() < 0.008);
}

#[test]
fn delta_ka_rejects_out_of_corridor_prior() {
    let wheel_radius = WheelRadius::try_new(0.1325).expect("pint radius");
    let dt_s = 0.002_f32;
    for (bad_k_t, bad_mass) in [(0.15_f32, 200.0_f32), (1.8_f32, 25.0_f32)] {
        let mut ooc_obs = LongitudinalLoadObserver::new();
        let mut ooc_tracker = TrailOnlineIdTracker::new();
        let ooc_cfg = TrailConfigV1 {
            auto_calibrate_ka_enable: true,
            mass_kg: bad_mass,
            ..TrailConfigV1::DEFAULT
        };
        let raw_k_a = bad_k_t / (wheel_radius.as_meters() * bad_mass);
        let mut v = 2.0_f32;
        let mut ooc_out = OnlineIdOutput::default();
        for step in 0_u16..2_000 {
            let t = f32::from(step) * dt_s;
            let i_q = 14.0 + 18.0 * (2.4 * t).sin();
            v = (v + (raw_k_a * i_q - 0.18) * dt_s).clamp(1.0, 8.0);
            let obs = ooc_obs.step(
                &ooc_cfg,
                make_observer_test_input(dt_s, v, i_q, bad_k_t, wheel_radius),
            );
            ooc_out = ooc_tracker.step(
                &ooc_cfg,
                OnlineIdInput {
                    dt: VescSeconds::from_seconds(dt_s),
                    eligible: true,
                    observer_valid: obs.is_primed(),
                    wheelslip: false,
                    v_board: obs.v_board,
                    a_meas_board: obs.a_meas_board,
                    held_dir: obs.held_dir,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q)),
                    torque_constant: TorqueConstant::try_new(bad_k_t)
                        .expect("valid torque constant"),
                    wheel_radius,
                    yaw_rate: WorldYawRate::ZERO,
                    roll: Angle::ZERO,
                    f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                    slip_imu: Some(LongitudinalSlip::ZERO),
                    ..OnlineIdInput::default()
                },
            );
        }
        assert!(!ooc_out.rls_valid, "raw_k_a={raw_k_a} must stay disabled");
        assert_eq!(ooc_tracker.active_propulsion_gain(&ooc_cfg), None);
    }
}

#[test]
fn candidate_needs_independent_prediction_and_rejects_reversed_response() {
    let cfg = TrailConfigV1 {
        auto_calibrate_ka_enable: true,
        ..TrailConfigV1::DEFAULT
    };
    let mut model = DeltaKaCalibrator {
        prior: DeltaKaPrior::InCorridor { prior: 0.06 },
        k_a_est: 0.07,
        active_k_a: 0.06,
        converged: true,
        ..DeltaKaCalibrator::new()
    };
    assert!(model.active_propulsion_gain(&cfg).is_none());
    for current in [8.0, -12.0] {
        for _ in 0..70 {
            model.check_prediction(0.002, current, 0.07 * current);
        }
    }
    assert!(model.active_propulsion_gain(&cfg).is_some());
    model.check_prediction(0.002, -8.0, 0.56);
    assert!(model.active_propulsion_gain(&cfg).is_none());
}

#[test]
fn authority_rejected_prediction_withdraws_trust_but_slews_applied_gain() {
    let cfg = TrailConfigV1 {
        auto_calibrate_ka_enable: true,
        ..TrailConfigV1::DEFAULT
    };
    let input = OnlineIdInput {
        dt: VescSeconds::from_seconds(0.002),
        eligible: true,
        observer_valid: true,
        ..OnlineIdInput::default()
    };
    for offset in [-0.01, 0.01] {
        let mut model = DeltaKaCalibrator::new();
        let prior = model.sync_prior(&cfg, &input).unwrap();
        model.validated = true;
        model.converged = true;
        model.k_a_est = prior + offset;
        model.active_k_a = prior + offset;
        model.check_prediction(0.002, 8.0, -1.0);
        assert!(!model.validated);
        let mut last = prior + offset;
        for _ in 0..1500 {
            model.step(&cfg, &input);
            let applied = model
                .active_propulsion_gain(&cfg)
                .map_or(prior, PropulsionGain::as_m_s2_per_a);
            assert!((applied - last).abs() <= DELTA_KA_SLEW_PER_S * 0.002 + 1.0e-7);
            last = applied;
        }
        assert_f32_eq!(last, prior);
    }
}

#[test]
fn speed_readiness_cannot_certify_plant_accuracy() {
    let cfg = TrailConfigV1 {
        rolling_resistance_accel_m_s2: 0.0,
        ..TrailConfigV1::DEFAULT
    };
    let radius = WheelRadius::try_new(0.1325).unwrap();
    let kt = 0.62775;
    let current = 3.0 * radius.as_meters() * cfg.mass_kg / kt;
    for factor in [0.7, 1.0, 1.25, 1.3] {
        let mut observer = LongitudinalLoadObserver::new();
        let mut speed = 2.0;
        let mut output = crate::trail::ObserverOutput::default();
        for _ in 0..500 {
            output = observer.step(
                &cfg,
                make_observer_test_input(0.002, speed, current, kt * factor, radius),
            );
            speed += 0.006;
        }
        let residual = output.a_load.as_meters_per_second_squared();
        assert!((residual - 3.0 * (factor - 1.0)).abs() < 0.001);
        assert!(output.confidence > 0.999);
    }
}
