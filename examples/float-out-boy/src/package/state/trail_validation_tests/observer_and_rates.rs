use super::super::*;
use super::{
    GRAVITY_M_S2, PLANT_AERO_C, PLANT_K_A, PLANT_KT_NM_PER_A, PLANT_MASS_KG, PLANT_RR_A,
    PLANT_WHEEL_R_M, Plant1Dof, calibrated_trail_config, quat_wxyz,
};
use crate::package::test_support::sample_all_data_payloads_with_ride_state;
use crate::package::threads::tick_float_out_boy_main_thread_with;
use crate::protocol::FloatOutBoyDarkRideState;
use crate::trail::{
    AllocatorInput, BoardSpeed, BodyGyroRadS, BrakeInput, DirectionalMotorCurrent,
    FeedforwardPermission, GainScheduleInput, HardwareHeadroomInput, LongitudinalLoadObserver,
    ObserverInput, ObserverOutput, RideCurrent, SetpointInput, TorqueConstant, TrailBrakeState,
    TrailConfigV1, TrailCurrentAllocator, TrailGainScheduler, TrailLoadSetpointState, TrailMode,
    TrailTurnState, TurnInput, VehicleSpeed, clamp_post_ema_motor_current,
};
use vescpkg_rs::*;

#[test]
fn o1_flat_accel_step_is_invariant_across_rates_jitter_and_pll_lag() {
    let cfg = TrailConfigV1 {
        observer_tau_s: 0.12,
        ..calibrated_trail_config(TrailMode::TrailFeel)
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
            if elapsed > 0.45 && out.is_primed() {
                valid_post_step_samples += 1;
                peak_transient_post_pll = peak_transient_post_pll
                    .max(out.r_transient.abs().as_meters_per_second_squared());
            }
            settled_last = out.r_slow.as_meters_per_second_squared();
            settled_valid = out.is_primed();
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
    let cfg = calibrated_trail_config(TrailMode::TrailFeel);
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
    let cfg = calibrated_trail_config(TrailMode::TrailFeel);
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
                prime_state: crate::trail::ObserverPrimeState::Primed,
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
        if out.is_primed() {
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
    assert!(!slipped.is_primed());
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
        prime_state: crate::trail::ObserverPrimeState::Primed,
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

fn run_two_rate_scenario(mode: TrailMode) -> TwoRateSnapshot {
    let elapsed_imu = VescSeconds::from_seconds(1.0 / 620.0);
    let sample = vescpkg_rs::ImuReadSample::from_parts(
        vescpkg_rs::ImuAcceleration::from_axes(
            vescpkg_rs::ImuAccelerationX::new(AccelerationG::ZERO),
            vescpkg_rs::ImuAccelerationY::new(AccelerationG::ZERO),
            vescpkg_rs::ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        ),
        vescpkg_rs::ImuAngularRate::from_axes(
            vescpkg_rs::ImuAngularRateRoll::new(AngularVelocity::ZERO),
            vescpkg_rs::ImuAngularRatePitch::new(AngularVelocity::ZERO),
            vescpkg_rs::ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(90.0)),
        ),
        vescpkg_rs::ImuMagneticField::from_axes(
            vescpkg_rs::ImuMagneticFieldX::new(MagneticFluxDensity::ZERO),
            vescpkg_rs::ImuMagneticFieldY::new(MagneticFluxDensity::ZERO),
            vescpkg_rs::ImuMagneticFieldZ::new(MagneticFluxDensity::ZERO),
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
    state.balance_loop.softstart_pid_limit = MotorCurrent::new(Current::from_amps(60.0));
    state.trail_config = TrailConfigV1 {
        mode,
        gains_enable: true,
        ..calibrated_trail_config(mode)
    };
    let start_ticks = 20_000_u32;
    let mut main_count = 0_u32;
    let mut imu_count = 0_u32;
    let mut next_imu_scaled = u64::from(start_ticks) * 620 + 10_000;
    for step_idx in 0_u32..300 {
        let step_ticks = start_ticks + (step_idx + 1) * 20;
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
fn s2_and_l1_two_rate_coherence_reconstruction_and_trail_feel_bounds() {
    let tf = run_two_rate_scenario(TrailMode::TrailFeel);
    assert_f32_eq!(tf.setpoints.atr().as_degrees(), 0.0);
    assert_f32_eq!(tf.setpoints.torque_tilt().as_degrees(), 0.0);
    assert_f32_eq!(tf.setpoints.brake_tilt().as_degrees(), tf.theta_brake);
    assert_f32_eq!(tf.setpoints.turn_tilt().as_degrees(), tf.theta_turn);
    let expected_sp_deg = tf.theta_load + tf.theta_brake + tf.theta_turn;
    assert!((tf.setpoints.board().as_degrees() - expected_sp_deg).abs() < 0.5);
    let expected_pre_ema = (tf.allocator.i_fb_granted_motor
        + tf.allocator.i_ff_granted
        + tf.allocator.shaping_granted)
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
    state.motor_config.foc_motor_r = vescpkg_rs::Resistance::from_ohms(0.075);
    state.motor_config.foc_motor_flux_linkage = vescpkg_rs::FluxLinkage::from_webers(0.025);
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
