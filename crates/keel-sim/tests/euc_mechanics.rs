//! Analytical mechanics verification and property tests for `keel_sim::euc`.

#![allow(clippy::similar_names)]

use core::f64::consts::PI;

use keel_sim::euc::{
    EucChassis, EucDerivatives, EucError, EucPlant, EucRiderCoupling, EucState, PowerPadSide,
    RoadEnvironment,
};
use proptest::prelude::*;

const GRAVITY_MPS2: f64 = 9.81;

fn conservative_plant() -> EucPlant {
    let chassis = EucChassis {
        wheel_mass_kg: 4.5,
        wheel_radius_m: 0.2286,
        wheel_inertia_kg_m2: 0.08,
        chassis_mass_kg: 18.0,
        chassis_inertia_kg_m2: 0.35,
        chassis_com_x_m: 0.02,
        chassis_com_z_m: 0.14,
        pedal_offset_x_m: 0.04,
        pedal_offset_z_m: -0.06,
    };
    let coupling = EucRiderCoupling {
        rider_mass_kg: 75.0,
        rider_com_height_m: 0.95,
        rider_inertia_kg_m2: 10.0,
        ankle_stiffness_nm_per_rad: 60.0,
        ankle_damping_nms_per_rad: 0.0,
        accel_pad: PowerPadSide {
            dead_zone_rad: 0.03,
            stiffness_nm_per_rad: 180.0,
            damping_nms_per_rad: 0.0,
        },
        brake_pad: PowerPadSide {
            dead_zone_rad: 0.04,
            stiffness_nm_per_rad: 280.0,
            damping_nms_per_rad: 0.0,
        },
    };
    EucPlant::try_new(chassis, coupling).expect("valid conservative plant")
}

fn analytical_energy_rate(
    plant: &EucPlant,
    state: EucState,
    deriv: EucDerivatives,
    env: &RoadEnvironment,
) -> f64 {
    let c = plant.chassis();
    let k = plant.coupling();

    let (sin_phi, cos_phi) = state.phi_rad.sin_cos();
    let (sin_psi, cos_psi) = state.psi_rad.sin_cos();
    let delta = state.psi_rad - state.phi_rad;
    let delta_dot = state.psi_dot_rad_s - state.phi_dot_rad_s;
    let (sin_delta, cos_delta) = delta.sin_cos();

    let chassis_u = c.chassis_com_x_m * cos_phi + c.chassis_com_z_m * sin_phi;
    let chassis_w = -c.chassis_com_x_m * sin_phi + c.chassis_com_z_m * cos_phi;
    let pedal_u = c.pedal_offset_x_m * cos_phi + c.pedal_offset_z_m * sin_phi;
    let pedal_w = -c.pedal_offset_x_m * sin_phi + c.pedal_offset_z_m * cos_phi;

    let kappa = c.pedal_offset_x_m * sin_delta + c.pedal_offset_z_m * cos_delta;
    let kappa_prime = c.pedal_offset_x_m * cos_delta - c.pedal_offset_z_m * sin_delta;

    let r_c_sq = c.chassis_com_x_m * c.chassis_com_x_m + c.chassis_com_z_m * c.chassis_com_z_m;
    let r_p_sq = c.pedal_offset_x_m * c.pedal_offset_x_m + c.pedal_offset_z_m * c.pedal_offset_z_m;

    let m = [
        [
            c.wheel_mass_kg
                + c.wheel_inertia_kg_m2 / (c.wheel_radius_m * c.wheel_radius_m)
                + c.chassis_mass_kg
                + k.rider_mass_kg,
            c.chassis_mass_kg * chassis_w + k.rider_mass_kg * pedal_w,
            k.rider_mass_kg * k.rider_com_height_m * cos_psi,
        ],
        [
            c.chassis_mass_kg * chassis_w + k.rider_mass_kg * pedal_w,
            c.chassis_inertia_kg_m2 + c.chassis_mass_kg * r_c_sq + k.rider_mass_kg * r_p_sq,
            k.rider_mass_kg * k.rider_com_height_m * kappa,
        ],
        [
            k.rider_mass_kg * k.rider_com_height_m * cos_psi,
            k.rider_mass_kg * k.rider_com_height_m * kappa,
            k.rider_inertia_kg_m2 + k.rider_mass_kg * k.rider_com_height_m * k.rider_com_height_m,
        ],
    ];

    let qd = [state.s_dot_mps, state.phi_dot_rad_s, state.psi_dot_rad_s];
    let qdd = [
        deriv.s_ddot_mps2,
        deriv.phi_ddot_rad_s2,
        deriv.psi_ddot_rad_s2,
    ];

    let mut qd_m_qdd = 0.0;
    for (i, row) in m.iter().enumerate() {
        let mut row_qdd = 0.0;
        for (j, entry) in row.iter().enumerate() {
            row_qdd += entry * qdd[j];
        }
        qd_m_qdd += qd[i] * row_qdd;
    }

    let dm01 = -(c.chassis_mass_kg * chassis_u + k.rider_mass_kg * pedal_u) * state.phi_dot_rad_s;
    let dm02 = -k.rider_mass_kg * k.rider_com_height_m * sin_psi * state.psi_dot_rad_s;
    let dm12 = k.rider_mass_kg * k.rider_com_height_m * kappa_prime * delta_dot;
    let dt_dt = qd_m_qdd
        + dm01 * state.s_dot_mps * state.phi_dot_rad_s
        + dm02 * state.s_dot_mps * state.psi_dot_rad_s
        + dm12 * state.phi_dot_rad_s * state.psi_dot_rad_s;

    let (sin_alpha, cos_alpha) = env.slope_angle_rad().sin_cos();
    let rider_lever = k.rider_mass_kg * k.rider_com_height_m;
    let g0 = plant.total_mass_kg() * GRAVITY_MPS2 * sin_alpha;
    let g1 = c.chassis_mass_kg * GRAVITY_MPS2 * (chassis_w * sin_alpha - chassis_u * cos_alpha)
        + k.rider_mass_kg * GRAVITY_MPS2 * (pedal_w * sin_alpha - pedal_u * cos_alpha);
    let g2 = -rider_lever * GRAVITY_MPS2 * (state.psi_rad - env.slope_angle_rad()).sin();

    let accel_pen = (delta - k.accel_pad.dead_zone_rad).max(0.0);
    let brake_pen = (-delta - k.brake_pad.dead_zone_rad).max(0.0);
    let elastic_torque = k.ankle_stiffness_nm_per_rad * delta
        + k.accel_pad.stiffness_nm_per_rad * accel_pen
        - k.brake_pad.stiffness_nm_per_rad * brake_pen;

    let dv_dt = g0 * state.s_dot_mps
        + g1 * state.phi_dot_rad_s
        + g2 * state.psi_dot_rad_s
        + elastic_torque * delta_dot;

    dt_dt + dv_dt
}

#[test]
fn energy_conservation_across_asymmetric_pads_offsets_and_slope() {
    let plant = conservative_plant();
    let env = RoadEnvironment {
        grade: 0.08,
        c_rr: 0.0,
        air_density_kg_m3: 1.225,
        cda_m2: 0.0,
        headwind_mps: 0.0,
        rolling_regularization_mps: 0.05,
    };

    let mut state =
        EucState::try_new(0.0, PI - 0.12, PI - 0.12, 1.5, 0.5, -0.5).expect("valid initial state");
    let e0 = plant.energy(state, &env).total_j;
    let mut max_drift_j = 0.0_f64;
    let mut saw_accel_pad = false;
    let mut saw_brake_pad = false;

    for _ in 0..2000 {
        state = plant
            .step_rk4(state, 0.001, 0.0, 0.0, &env)
            .expect("rk4 step succeeds");
        let contact = plant.pad_contact(state);
        if contact.accel_active {
            saw_accel_pad = true;
        }
        if contact.brake_active {
            saw_brake_pad = true;
        }
        let energy = plant.energy(state, &env).total_j;
        max_drift_j = max_drift_j.max((energy - e0).abs());
    }

    assert!(saw_accel_pad, "trajectory should engage forward accel pad");
    assert!(saw_brake_pad, "trajectory should engage rear brake pad");
    assert!(
        max_drift_j < 1e-4,
        "energy drift over 2.0 s exceeded 1e-4 J: {max_drift_j}"
    );
}

#[test]
fn power_balance_matches_finite_difference_energy_rate_with_all_losses() {
    let plant = EucPlant::synthetic_18in_exploration();
    let env = RoadEnvironment::try_new(0.08, 0.015, 1.225, 0.45, 6.0, 0.05)
        .expect("valid loaded road environment");

    let motor_torque = 18.0;
    let rider_torque = -12.0;
    let dt_fd = 1e-5;
    let mut state =
        EucState::try_new(1.0, -0.05, 0.12, 4.0, -0.3, 0.5).expect("valid initial state");

    let mut max_err_w = 0.0_f64;
    let mut peak_rider_power_w = 0.0_f64;
    let mut peak_damping_power_w = 0.0_f64;
    for _ in 0..40 {
        let state_mid = plant
            .step_rk4(state, dt_fd, motor_torque, rider_torque, &env)
            .expect("mid step succeeds");
        let state_next = plant
            .step_rk4(state_mid, dt_fd, motor_torque, rider_torque, &env)
            .expect("next step succeeds");

        let e_prev = plant.energy(state, &env).total_j;
        let e_next = plant.energy(state_next, &env).total_j;
        let fd_rate_w = (e_next - e_prev) / (2.0 * dt_fd);
        let balance = plant.power_balance(state_mid, motor_torque, rider_torque, &env);

        assert!(balance.motor_power_w.abs() > 1.0);
        peak_rider_power_w = peak_rider_power_w.max(balance.rider_power_w.abs());
        peak_damping_power_w = peak_damping_power_w.max(balance.damping_power_w);
        assert!(balance.damping_power_w >= 0.0);
        assert!(balance.rolling_power_w > 0.0);
        assert!(balance.aero_power_w > 0.0);

        max_err_w = max_err_w.max((fd_rate_w - balance.net_power_w).abs());
        state = plant
            .step_rk4(state, 0.005, motor_torque, rider_torque, &env)
            .expect("advance trajectory");
    }

    assert!(peak_rider_power_w > 1.0);
    assert!(peak_damping_power_w > 0.1);
    assert!(
        max_err_w < 1e-3,
        "power balance mismatch vs finite-difference dE/dt: {max_err_w} W"
    );
}

#[test]
fn pedal_and_chassis_longitudinal_offsets_produce_exact_static_pitch_reaction() {
    let base_chassis = EucChassis {
        chassis_com_x_m: 0.0,
        chassis_com_z_m: 0.14,
        pedal_offset_x_m: 0.0,
        pedal_offset_z_m: -0.06,
        ..EucChassis::synthetic_18in()
    };
    let offset_pedal_x = 0.05;
    let offset_chassis = EucChassis {
        pedal_offset_x_m: offset_pedal_x,
        ..base_chassis
    };
    let coupling = EucRiderCoupling::synthetic_default();
    let env = RoadEnvironment::level_ideal();
    let upright = EucState::at_rest();

    let plant_zero = EucPlant::try_new(base_chassis, coupling).expect("valid zero-offset plant");
    let plant_pedal =
        EucPlant::try_new(offset_chassis, coupling).expect("valid pedal-offset plant");

    let deriv_zero = plant_zero
        .derivatives(upright, 0.0, 0.0, &env)
        .expect("zero-offset derivatives");
    let deriv_pedal = plant_pedal
        .derivatives(upright, 0.0, 0.0, &env)
        .expect("pedal-offset derivatives");

    assert!(deriv_zero.s_ddot_mps2.abs() < 1e-12);
    assert!(deriv_zero.phi_ddot_rad_s2.abs() < 1e-12);
    assert!(deriv_zero.psi_ddot_rad_s2.abs() < 1e-12);
    assert!(
        deriv_pedal.phi_ddot_rad_s2 > 0.0,
        "forward pedal offset must pitch chassis nose-down"
    );

    // Generalized pitch reaction torque tau_phi = (M * qdd)_1 at phi = 0, psi = 0.
    let c = plant_pedal.chassis();
    let k = plant_pedal.coupling();
    let r_c_sq = c.chassis_com_x_m * c.chassis_com_x_m + c.chassis_com_z_m * c.chassis_com_z_m;
    let r_p_sq = c.pedal_offset_x_m * c.pedal_offset_x_m + c.pedal_offset_z_m * c.pedal_offset_z_m;
    let m10 = c.chassis_mass_kg * c.chassis_com_z_m + k.rider_mass_kg * c.pedal_offset_z_m;
    let m11 = c.chassis_inertia_kg_m2 + c.chassis_mass_kg * r_c_sq + k.rider_mass_kg * r_p_sq;
    let m12 = k.rider_mass_kg * k.rider_com_height_m * c.pedal_offset_z_m;

    let tau_phi_pedal = m10 * deriv_pedal.s_ddot_mps2
        + m11 * deriv_pedal.phi_ddot_rad_s2
        + m12 * deriv_pedal.psi_ddot_rad_s2;
    let expected_pedal_torque = k.rider_mass_kg * GRAVITY_MPS2 * offset_pedal_x;
    assert!(
        (tau_phi_pedal - expected_pedal_torque).abs() < 1e-10,
        "expected {expected_pedal_torque} Nm, got {tau_phi_pedal} Nm"
    );

    let com_x_offset = 0.03;
    let chassis_com_plant = EucPlant::try_new(
        EucChassis {
            chassis_com_x_m: com_x_offset,
            ..base_chassis
        },
        coupling,
    )
    .expect("valid chassis-COM-offset plant");
    let deriv_com = chassis_com_plant
        .derivatives(upright, 0.0, 0.0, &env)
        .expect("chassis-COM-offset derivatives");
    let c2 = chassis_com_plant.chassis();
    let r_c2_sq = c2.chassis_com_x_m * c2.chassis_com_x_m + c2.chassis_com_z_m * c2.chassis_com_z_m;
    let r_p2_sq =
        c2.pedal_offset_x_m * c2.pedal_offset_x_m + c2.pedal_offset_z_m * c2.pedal_offset_z_m;
    let m10_c = c2.chassis_mass_kg * c2.chassis_com_z_m + k.rider_mass_kg * c2.pedal_offset_z_m;
    let m11_c = c2.chassis_inertia_kg_m2 + c2.chassis_mass_kg * r_c2_sq + k.rider_mass_kg * r_p2_sq;
    let m12_c = k.rider_mass_kg * k.rider_com_height_m * c2.pedal_offset_z_m;
    let tau_phi_com = m10_c * deriv_com.s_ddot_mps2
        + m11_c * deriv_com.phi_ddot_rad_s2
        + m12_c * deriv_com.psi_ddot_rad_s2;
    let expected_com_torque = c2.chassis_mass_kg * GRAVITY_MPS2 * com_x_offset;
    assert!(
        (tau_phi_com - expected_com_torque).abs() < 1e-10,
        "expected {expected_com_torque} Nm, got {tau_phi_com} Nm"
    );
}

#[test]
fn asymmetric_power_pads_respect_dead_zone_and_never_pull() {
    let plant = EucPlant::synthetic_18in_exploration();
    let accel_dz = plant.coupling().accel_pad.dead_zone_rad;
    let brake_dz = plant.coupling().brake_pad.dead_zone_rad;

    // Inside dead zone: zero pad torque on both sides.
    let inside = EucState::try_new(0.0, 0.0, 0.5 * accel_dz, 0.0, 0.0, 0.0)
        .expect("valid inside dead-zone state");
    let inside_status = plant.pad_contact(inside);
    assert!(!inside_status.accel_active);
    assert!(!inside_status.brake_active);
    assert!(inside_status.accel_torque_nm.abs() < 1e-12);
    assert!(inside_status.brake_torque_nm.abs() < 1e-12);

    // Equal 0.04 rad penetration beyond each dead zone yields asymmetric torque.
    let pen = 0.04;
    let accel_engaged =
        EucState::try_new(0.0, 0.0, accel_dz + pen, 0.0, 0.0, 0.0).expect("valid accel-pad state");
    let brake_engaged = EucState::try_new(0.0, 0.0, -(brake_dz + pen), 0.0, 0.0, 0.0)
        .expect("valid brake-pad state");

    let accel_status = plant.pad_contact(accel_engaged);
    let brake_status = plant.pad_contact(brake_engaged);
    assert!(accel_status.accel_active);
    assert!(!accel_status.brake_active);
    assert!(brake_status.brake_active);
    assert!(!brake_status.accel_active);
    assert!(
        (accel_status.accel_torque_nm - plant.coupling().accel_pad.stiffness_nm_per_rad * pen)
            .abs()
            < 1e-12
    );
    assert!(
        (brake_status.brake_torque_nm - plant.coupling().brake_pad.stiffness_nm_per_rad * pen)
            .abs()
            < 1e-12
    );
    assert!(
        (accel_status.accel_torque_nm - brake_status.brake_torque_nm).abs() > 1.0,
        "accel and brake pads should have distinct asymmetric stiffness"
    );

    // Fast retreat from each pad must clamp contact force to zero (never pull).
    let accel_retreat = EucState::try_new(0.0, 0.0, accel_dz + 0.01, 0.0, 0.0, -5.0)
        .expect("valid accel retreat state");
    let accel_retreat_status = plant.pad_contact(accel_retreat);
    assert!(accel_retreat_status.accel_penetration_rad > 0.0);
    assert!(!accel_retreat_status.accel_active);
    assert!(accel_retreat_status.accel_torque_nm.abs() < 1e-12);

    let brake_retreat = EucState::try_new(0.0, 0.0, -(brake_dz + 0.01), 0.0, 0.0, 5.0)
        .expect("valid brake retreat state");
    let brake_retreat_status = plant.pad_contact(brake_retreat);
    assert!(brake_retreat_status.brake_penetration_rad > 0.0);
    assert!(!brake_retreat_status.brake_active);
    assert!(brake_retreat_status.brake_torque_nm.abs() < 1e-12);
}

#[test]
fn external_loads_separate_headwind_rolling_and_grade_independently() {
    let plant = EucPlant::synthetic_18in_exploration();
    let state = EucState::try_new(0.0, 0.0, 0.0, 5.0, 0.0, 0.0).expect("valid cruise state");
    let total_weight_n = plant.total_mass_kg() * GRAVITY_MPS2;

    let env_headwind = RoadEnvironment {
        grade: 0.0,
        c_rr: 0.0,
        air_density_kg_m3: 1.225,
        cda_m2: 0.45,
        headwind_mps: 8.0,
        rolling_regularization_mps: 0.05,
    };
    let wind_loads = plant.external_loads(state, &env_headwind);
    assert!(wind_loads.gravity_force_n.abs() < 1e-12);
    assert!(wind_loads.rolling_force_n.abs() < 1e-12);
    assert!(wind_loads.aero_force_n > 0.0);
    assert!(wind_loads.true_grade.abs() < 1e-12);
    assert!(wind_loads.apparent_grade_from_load > 0.0);
    assert!((wind_loads.total_resistance_n - wind_loads.aero_force_n).abs() < 1e-12);

    let env_rolling = RoadEnvironment {
        grade: 0.0,
        c_rr: 0.015,
        air_density_kg_m3: 1.225,
        cda_m2: 0.0,
        headwind_mps: 0.0,
        rolling_regularization_mps: 0.05,
    };
    let roll_loads = plant.external_loads(state, &env_rolling);
    assert!(roll_loads.gravity_force_n.abs() < 1e-12);
    assert!(roll_loads.aero_force_n.abs() < 1e-12);
    assert!(roll_loads.rolling_force_n > 0.0);
    assert!(roll_loads.true_grade.abs() < 1e-12);
    assert!(roll_loads.apparent_grade_from_load > 0.0);

    let env_grade = RoadEnvironment {
        grade: 0.10,
        c_rr: 0.0,
        air_density_kg_m3: 1.225,
        cda_m2: 0.0,
        headwind_mps: 0.0,
        rolling_regularization_mps: 0.05,
    };
    let grade_loads = plant.external_loads(state, &env_grade);
    let sin_alpha = env_grade.slope_angle_rad().sin();
    assert!(grade_loads.rolling_force_n.abs() < 1e-12);
    assert!(grade_loads.aero_force_n.abs() < 1e-12);
    assert!((grade_loads.gravity_force_n - total_weight_n * sin_alpha).abs() < 1e-10);
    assert!((grade_loads.true_grade - 0.10).abs() < 1e-12);
    assert!((grade_loads.apparent_grade_from_load - sin_alpha).abs() < 1e-12);

    let env_combined = RoadEnvironment {
        grade: 0.10,
        c_rr: 0.015,
        air_density_kg_m3: 1.225,
        cda_m2: 0.45,
        headwind_mps: 8.0,
        rolling_regularization_mps: 0.05,
    };
    let combined = plant.external_loads(state, &env_combined);
    let sum_parts = combined.gravity_force_n + combined.rolling_force_n + combined.aero_force_n;
    assert!((combined.total_resistance_n - sum_parts).abs() < 1e-10);
    assert!(
        (combined.apparent_grade_from_load - combined.total_resistance_n / total_weight_n).abs()
            < 1e-12
    );
}

fn arb_chassis() -> impl Strategy<Value = EucChassis> {
    (
        2.0_f64..=8.0,
        0.15_f64..=0.30,
        0.02_f64..=0.20,
        10.0_f64..=30.0,
        0.1_f64..=1.5,
        -0.08_f64..=0.08,
        -0.08_f64..=0.25,
        -0.08_f64..=0.08,
        -0.12_f64..=0.04,
    )
        .prop_map(
            |(
                wheel_mass_kg,
                wheel_radius_m,
                wheel_inertia_kg_m2,
                chassis_mass_kg,
                chassis_inertia_kg_m2,
                chassis_com_x_m,
                chassis_com_z_m,
                pedal_offset_x_m,
                pedal_offset_z_m,
            )| EucChassis {
                wheel_mass_kg,
                wheel_radius_m,
                wheel_inertia_kg_m2,
                chassis_mass_kg,
                chassis_inertia_kg_m2,
                chassis_com_x_m,
                chassis_com_z_m,
                pedal_offset_x_m,
                pedal_offset_z_m,
            },
        )
}

fn arb_pad_side() -> impl Strategy<Value = PowerPadSide> {
    (0.0_f64..=0.15, 0.0_f64..=600.0, 0.0_f64..=40.0)
        .prop_map(|(dz, k, c)| PowerPadSide::try_new(dz, k, c).expect("valid generated power pad"))
}

fn arb_coupling() -> impl Strategy<Value = EucRiderCoupling> {
    (
        45.0_f64..=110.0,
        0.7_f64..=1.25,
        4.0_f64..=16.0,
        0.0_f64..=150.0,
        0.0_f64..=20.0,
        arb_pad_side(),
        arb_pad_side(),
    )
        .prop_map(
            |(
                rider_mass_kg,
                rider_com_height_m,
                rider_inertia_kg_m2,
                ankle_stiffness_nm_per_rad,
                ankle_damping_nms_per_rad,
                accel_pad,
                brake_pad,
            )| {
                EucRiderCoupling::try_new(
                    rider_mass_kg,
                    rider_com_height_m,
                    rider_inertia_kg_m2,
                    ankle_stiffness_nm_per_rad,
                    ankle_damping_nms_per_rad,
                    accel_pad,
                    brake_pad,
                )
                .expect("valid generated rider coupling")
            },
        )
}

fn arb_env() -> impl Strategy<Value = RoadEnvironment> {
    (
        -0.5_f64..=0.5,
        0.0_f64..=0.05,
        0.0_f64..=1.5,
        0.0_f64..=1.0,
        -15.0_f64..=15.0,
        0.01_f64..=0.2,
    )
        .prop_map(|(grade, c_rr, rho, cda, headwind, v_reg)| {
            RoadEnvironment::try_new(grade, c_rr, rho, cda, headwind, v_reg)
                .expect("valid generated road environment")
        })
}

fn arb_state() -> impl Strategy<Value = EucState> {
    (
        -20.0_f64..=20.0,
        -0.4_f64..=0.4,
        -0.4_f64..=0.4,
        -12.0_f64..=12.0,
        -3.0_f64..=3.0,
        -3.0_f64..=3.0,
    )
        .prop_map(|(s, phi, psi, sd, phid, psid)| {
            EucState::try_new(s, phi, psi, sd, phid, psid).expect("valid generated state")
        })
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 64, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn invalid_euc_parameters_are_rejected(
        bad_non_pos in prop_oneof![
            -10.0_f64..=0.0,
            Just(f64::NAN),
            Just(f64::INFINITY),
            Just(f64::NEG_INFINITY),
        ],
        bad_neg in prop_oneof![
            -10.0_f64..=-1e-9,
            Just(f64::NAN),
            Just(f64::INFINITY),
            Just(f64::NEG_INFINITY),
        ],
        bad_grade in prop_oneof![
            1.001_f64..=5.0,
            -5.0_f64..=-1.001,
            Just(f64::NAN),
            Just(f64::INFINITY),
        ],
    ) {
        let base_chassis = EucChassis::synthetic_18in();
        let base_coupling = EucRiderCoupling::synthetic_default();

        prop_assert_eq!(
            EucChassis { wheel_mass_kg: bad_non_pos, ..base_chassis }.validate(),
            Err(EucError::InvalidWheelMass)
        );
        prop_assert_eq!(
            EucChassis { wheel_radius_m: bad_non_pos, ..base_chassis }.validate(),
            Err(EucError::InvalidWheelRadius)
        );
        prop_assert_eq!(
            EucChassis { wheel_inertia_kg_m2: bad_non_pos, ..base_chassis }.validate(),
            Err(EucError::InvalidWheelInertia)
        );
        prop_assert_eq!(
            EucChassis { chassis_mass_kg: bad_non_pos, ..base_chassis }.validate(),
            Err(EucError::InvalidChassisMass)
        );
        prop_assert_eq!(
            EucChassis { chassis_inertia_kg_m2: bad_non_pos, ..base_chassis }.validate(),
            Err(EucError::InvalidChassisInertia)
        );

        prop_assert_eq!(
            EucRiderCoupling { rider_mass_kg: bad_non_pos, ..base_coupling }.validate(),
            Err(EucError::InvalidRiderMass)
        );
        prop_assert_eq!(
            EucRiderCoupling { rider_com_height_m: bad_non_pos, ..base_coupling }.validate(),
            Err(EucError::InvalidRiderHeight)
        );
        prop_assert_eq!(
            EucRiderCoupling { rider_inertia_kg_m2: bad_non_pos, ..base_coupling }.validate(),
            Err(EucError::InvalidRiderInertia)
        );
        prop_assert_eq!(
            EucRiderCoupling { ankle_stiffness_nm_per_rad: bad_neg, ..base_coupling }.validate(),
            Err(EucError::InvalidAnkleStiffness)
        );
        prop_assert_eq!(
            EucRiderCoupling { ankle_damping_nms_per_rad: bad_neg, ..base_coupling }.validate(),
            Err(EucError::InvalidAnkleDamping)
        );
        prop_assert_eq!(
            PowerPadSide::try_new(bad_neg, 100.0, 5.0),
            Err(EucError::InvalidPadDeadZone)
        );
        prop_assert_eq!(
            PowerPadSide::try_new(0.05, bad_neg, 5.0),
            Err(EucError::InvalidPadStiffness)
        );
        prop_assert_eq!(
            PowerPadSide::try_new(0.05, 100.0, bad_neg),
            Err(EucError::InvalidPadDamping)
        );

        prop_assert_eq!(
            RoadEnvironment::try_new(bad_grade, 0.01, 1.225, 0.4, 0.0, 0.05),
            Err(EucError::InvalidRoadGrade)
        );
        prop_assert_eq!(
            RoadEnvironment::try_new(0.0, bad_neg, 1.225, 0.4, 0.0, 0.05),
            Err(EucError::InvalidRollingResistance)
        );
        prop_assert_eq!(
            RoadEnvironment::try_new(0.0, 0.01, bad_neg, 0.4, 0.0, 0.05),
            Err(EucError::InvalidAirDensity)
        );
        prop_assert_eq!(
            RoadEnvironment::try_new(0.0, 0.01, 1.225, bad_neg, 0.0, 0.05),
            Err(EucError::InvalidDragArea)
        );
        prop_assert_eq!(
            RoadEnvironment::try_new(0.0, 0.01, 1.225, 0.4, 0.0, bad_non_pos),
            Err(EucError::InvalidRollingRegularization)
        );
    }

    #[test]
    fn valid_random_states_yield_finite_derivatives_and_exact_power_balance(
        chassis in arb_chassis(),
        coupling in arb_coupling(),
        env in arb_env(),
        state in arb_state(),
        motor_torque in -40.0_f64..=40.0,
        rider_torque in -40.0_f64..=40.0,
    ) {
        let plant = EucPlant::try_new(chassis, coupling).expect("valid random plant");
        let deriv = plant
            .derivatives(state, motor_torque, rider_torque, &env)
            .expect("finite derivatives");

        prop_assert!(deriv.s_ddot_mps2.is_finite());
        prop_assert!(deriv.phi_ddot_rad_s2.is_finite());
        prop_assert!(deriv.psi_ddot_rad_s2.is_finite());

        let de_dt = analytical_energy_rate(&plant, state, deriv, &env);
        let p_net = plant
            .power_balance(state, motor_torque, rider_torque, &env)
            .net_power_w;
        prop_assert!(
            (de_dt - p_net).abs() < 1e-5,
            "instantaneous power balance mismatch: dE/dt={de_dt}, P_net={p_net}"
        );
    }
}
