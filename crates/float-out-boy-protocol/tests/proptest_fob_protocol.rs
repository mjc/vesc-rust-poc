#![cfg(not(target_arch = "arm"))]
//! Property-based tests for `float-out-boy-protocol` config, contact, and telemetry codecs.

use float_out_boy_protocol::trail::{
    ConfigCrc32, TrailConfigAckStatus, TrailConfigError, TrailConfigV1, TrailConfigWriteMode,
    TrailMode, decode_get_trail_config_response, decode_set_trail_config_response,
    encode_get_trail_config_response, encode_set_trail_config_response,
    encode_set_trail_config_with_mode_request,
};
use float_out_boy_protocol::trail_contact::{
    CONTACT_TELEMETRY_SCHEMA_VERSION, ContactFlags, ContactRegime, TRAIL_CONTACT_SAMPLE_BYTES,
    TrailContactError, TrailContactFallbackSample, TrailContactHeaderV1, TrailContactLatchedSample,
    TrailContactSampleFlags, TrailContactSampleV1, TrailContactTelemetryV1,
};
use float_out_boy_protocol::trail_telemetry::{
    TRAIL_TELEMETRY_SCHEMA_VERSION, TrailConfigPersistStatus, TrailConfigSaveReadiness,
    TrailExperimentsMask, TrailGateMask, TrailLimitMask, TrailObserverStatus, TrailTelemetryError,
    TrailTelemetryV1, TrailTuningSampleV1,
};
use proptest::prelude::*;
use proptest::test_runner::TestCaseError;

fn ok_or_fail<T, E: core::fmt::Debug>(res: Result<T, E>) -> Result<T, TestCaseError> {
    res.map_err(|err| TestCaseError::fail(format!("{err:?}")))
}

fn prop_config() -> ProptestConfig {
    ProptestConfig {
        cases: 192,
        failure_persistence: None,
        ..ProptestConfig::default()
    }
}

fn assert_near_f32(actual: f32, expected: f32, tol: f32, field: &str) -> Result<(), TestCaseError> {
    prop_assert!(
        actual.is_finite() && (actual - expected).abs() <= tol,
        "{field}: expected {expected} ± {tol}, got {actual}"
    );
    Ok(())
}

fn assert_opt_near_f32(
    actual: Option<f32>,
    expected: Option<f32>,
    tol: f32,
    field: &str,
) -> Result<(), TestCaseError> {
    match (actual, expected) {
        (None, None) => Ok(()),
        (Some(a), Some(e)) => assert_near_f32(a, e, tol, field),
        _ => Err(TestCaseError::fail(format!(
            "{field}: option mismatch actual={actual:?} expected={expected:?}"
        ))),
    }
}

fn arb_trail_config_flags() -> impl Strategy<Value = ([bool; 7], u32)> {
    (any::<[bool; 7]>(), any::<u32>())
}

fn arb_pre_ff_floats() -> impl Strategy<Value = [f32; 15]> {
    let plant = (
        prop_oneof![Just(0.0_f32), 0.05_f32..=0.50_f32],
        20.0_f32..=250.0_f32,
        prop_oneof![Just(0.0_f32), 0.05_f32..=5.0_f32],
        0.0_f32..=2.0_f32,
        0.0_f32..=5.0_f32,
        0.01_f32..=2.0_f32,
    );
    let load_and_ff = (
        0.0_f32..=10.0_f32,
        0.0_f32..=5.0_f32,
        0.0_f32..=5.0_f32,
        0.0_f32..=15.0_f32,
        0.1_f32..=100.0_f32,
        0.1_f32..=100.0_f32,
        0.0_f32..=5.0_f32,
        (0.0_f32..=0.55_f32, 0.0_f32..=1.0_f32),
    );
    (plant, load_and_ff).prop_map(
        |(
            (wheel_radius, mass_kg, torque_k, roll_res, aero_drag, obs_tau),
            (
                load_up,
                vel_damp,
                deadband,
                max_up,
                rate,
                rel_rate,
                min_speed,
                (ff_load, ff_hit_frac),
            ),
        )| {
            let max_hit = (0.599_f32 - ff_load).clamp(0.0, 0.55);
            let ff_hit = ff_hit_frac * max_hit;
            [
                wheel_radius,
                mass_kg,
                torque_k,
                roll_res,
                aero_drag,
                obs_tau,
                load_up,
                vel_damp,
                deadband,
                max_up,
                rate,
                rel_rate,
                min_speed,
                ff_load,
                ff_hit,
            ]
        },
    )
}

fn arb_post_ff_a() -> impl Strategy<Value = [f32; 14]> {
    let part1 = (
        10.0_f32..=2000.0_f32,
        0.01_f32..=2.0_f32,
        0.0_f32..=10.0_f32,
        0.0_f32..=5.0_f32,
        0.0_f32..=20.0_f32,
        5.0_f32..=150.0_f32,
        0.0_f32..=5.0_f32,
    );
    let part2 = (
        0.0_f32..=1.0_f32,
        0.0_f32..=15.0_f32,
        0.1_f32..=2.0_f32,
        0.0_f32..=1.0_f32,
        0.0_f32..=1.0_f32,
        0.0_f32..=1.5_f32,
        0.0_f32..=0.5_f32,
    );
    (part1, part2).prop_map(|(p1, p2)| {
        [
            p1.0, p1.1, p1.2, p1.3, p1.4, p1.5, p1.6, p2.0, p2.1, p2.2, p2.3, p2.4, p2.5, p2.6,
        ]
    })
}

fn arb_post_ff_b() -> impl Strategy<Value = [f32; 13]> {
    let part1 = (
        0.0_f32..=0.5_f32,
        0.0_f32..=0.5_f32,
        0.02_f32..=2.0_f32,
        0.0_f32..=30.0_f32,
        0.0_f32..=1.0_f32,
        0.3_f32..=4.0_f32,
        0.0_f32..=0.8_f32,
    );
    let part2 = (
        0.0_f32..=10.0_f32,
        0.0_f32..=6.0_f32,
        0.0_f32..=15.0_f32,
        1.0_f32..=4.0_f32,
        -0.5_f32..=1.0_f32,
        0.0_f32..=1.0_f32,
    );
    (part1, part2).prop_map(|(p1, p2)| {
        [
            p1.0, p1.1, p1.2, p1.3, p1.4, p1.5, p1.6, p2.0, p2.1, p2.2, p2.3, p2.4, p2.5,
        ]
    })
}

fn arb_trail_config() -> impl Strategy<Value = TrailConfigV1> {
    (
        arb_trail_config_flags(),
        arb_pre_ff_floats(),
        arb_post_ff_a(),
        arb_post_ff_b(),
    )
        .prop_map(
            |((flags, calibration_id), pre, post_a, post_b)| TrailConfigV1 {
                gains_enable: flags[0],
                unloaded_spinup_cap_enable: flags[1],
                airborne_iq_cap_enable: flags[2],
                early_hv_pushback_enable: flags[3],
                aided_ahrs_enable: flags[4],
                slip_tc_enable: flags[5],
                auto_calibrate_ka_enable: flags[6],
                calibration_id,
                wheel_radius_m: pre[0],
                mass_kg: pre[1],
                torque_constant_nm_per_a: pre[2],
                rolling_resistance_accel_m_s2: pre[3],
                aero_drag_coeff_n_per_mps2: pre[4],
                observer_tau_s: pre[5],
                load_gain_up_deg_per_m_s2: pre[6],
                load_velocity_damping_deg_per_m_s: pre[7],
                load_deadband_m_s2: pre[8],
                theta_load_max_up_deg: pre[9],
                theta_load_rate_deg_per_s: pre[10],
                theta_load_release_rate_deg_per_s: pre[11],
                min_speed_m_s: pre[12],
                ff_load_gain: pre[13],
                ff_hit_gain: pre[14],
                ff_slew_a_per_s: post_a[0],
                r_pack_default_ohm: post_a[1],
                hv_margin_v: post_a[2],
                theta_brake_max_deg: post_a[3],
                brake_i_deadband_a: post_a[4],
                brake_i_ref_a: post_a[5],
                brake_k_descent: post_a[6],
                brake_descent_floor: post_a[7],
                turn_k_deg_per_g: post_a[8],
                turn_c_max_g: post_a[9],
                turn_atten_up: post_a[10],
                turn_atten_down: post_a[11],
                turn_ff_derate_gain: post_a[12],
                gain_sched_delta_p: post_a[13],
                gain_sched_delta_r: post_b[0],
                gain_sched_delta_i: post_b[1],
                gain_sched_tau_s: post_b[2],
                anti_windup_gain: post_b[3],
                aided_ahrs_strength: post_b[4],
                slip_tc_threshold_m_s2: post_b[5],
                slip_tc_derate_max: post_b[6],
                load_gain_down_deg_per_m_s2: post_b[7],
                load_bump_gain_deg_per_m_s2: post_b[8],
                theta_load_max_down_deg: post_b[9],
                theta_load_reversal_boost: post_b[10],
                load_speed_boost: post_b[11],
                load_steep_ramp: post_b[12],
            },
        )
}

fn arb_write_mode() -> impl Strategy<Value = TrailConfigWriteMode> {
    prop_oneof![
        Just(TrailConfigWriteMode::ApplyInMemoryOnly),
        Just(TrailConfigWriteMode::SaveWhenParked),
        Just(TrailConfigWriteMode::ApplyAndDeferPersist),
    ]
}

fn arb_ack_status() -> impl Strategy<Value = TrailConfigAckStatus> {
    prop_oneof![
        Just(TrailConfigAckStatus::AppliedInMemoryOnly),
        Just(TrailConfigAckStatus::AppliedAndPersisted),
        Just(TrailConfigAckStatus::AppliedPersistenceFailed),
        Just(TrailConfigAckStatus::RejectedInvalidPayload),
    ]
}

fn arb_nonzero_unit_quat() -> impl Strategy<Value = [f32; 4]> {
    (
        -10.0_f32..=10.0_f32,
        -10.0_f32..=10.0_f32,
        -10.0_f32..=10.0_f32,
        -10.0_f32..=10.0_f32,
    )
        .prop_filter("non-zero quaternion", |(w, x, y, z)| {
            w * w + x * x + y * y + z * z > 1.0e-6
        })
        .prop_map(|(w, x, y, z)| {
            let norm = (w * w + x * x + y * y + z * z).sqrt();
            [w / norm, x / norm, y / norm, z / norm]
        })
}

fn arb_invalid_wheel_radius() -> impl Strategy<Value = f32> {
    prop_oneof![
        Just(0.0_f32),
        Just(-0.0_f32),
        -100.0_f32..=0.0_f32,
        Just(f32::NAN),
        Just(f32::INFINITY),
        Just(f32::NEG_INFINITY),
    ]
}

fn arb_nonfinite_f32() -> impl Strategy<Value = f32> {
    prop_oneof![Just(f32::NAN), Just(f32::INFINITY), Just(f32::NEG_INFINITY),]
}

fn arb_contact_header() -> impl Strategy<Value = TrailContactHeaderV1> {
    (
        any::<u32>(),
        any::<u16>(),
        1_u8..=u8::MAX,
        any::<u32>(),
        0.001_f32..=5.0_f32,
        [-5.0_f32..=5.0_f32, -5.0_f32..=5.0_f32, -5.0_f32..=5.0_f32],
    )
        .prop_map(
            |(sample_count, sample_rate_hz, decimation, crc_raw, wheel_radius_m, rho_body_m)| {
                TrailContactHeaderV1 {
                    sample_count,
                    schema_version: u8::try_from(CONTACT_TELEMETRY_SCHEMA_VERSION).unwrap_or(1),
                    sample_size: u8::try_from(TRAIL_CONTACT_SAMPLE_BYTES).unwrap_or(54),
                    sample_rate_hz,
                    decimation,
                    config_crc32: ConfigCrc32::from_raw(crc_raw),
                    wheel_radius_m,
                    rho_body_m,
                    trail_mode: TrailMode::TrailFeel,
                }
            },
        )
}

fn arb_contact_sample_latched() -> impl Strategy<Value = TrailContactLatchedSample> {
    (
        proptest::option::of(0.0_f32..=60.0_f32),
        proptest::option::of(-300.0_f32..=300.0_f32),
        any::<bool>(),
        proptest::option::of(-300.0_f32..=300.0_f32),
        proptest::option::of(-300.0_f32..=300.0_f32),
        proptest::option::of(0_u16..=65_534_u16),
        proptest::option::of(0_u16..=65_534_u16),
        proptest::option::of(0_u16..=65_534_u16),
    )
        .prop_map(
            |(
                accel_norm_min_g,
                f_z_world_max_mps2,
                had_non_low_g,
                post_leading_f_z_max_mps2,
                post_self_arm_f_z_max_mps2,
                leading_low_g_us,
                trailing_low_g_us,
                max_contiguous_low_g_us,
            )| TrailContactLatchedSample {
                accel_norm_min_g,
                f_z_world_max_mps2,
                had_non_low_g,
                post_leading_f_z_max_mps2,
                post_self_arm_f_z_max_mps2,
                leading_low_g_us,
                trailing_low_g_us,
                max_contiguous_low_g_us,
            },
        )
}

fn arb_contact_sample() -> impl Strategy<Value = TrailContactSampleV1> {
    let header = (
        any::<u32>(),
        any::<u16>(),
        any::<u16>(),
        any::<u8>().prop_map(TrailContactSampleFlags::from_bits_truncate),
        proptest::option::of(-300.0_f32..=300.0_f32),
        [
            -30.0_f32..=30.0_f32,
            -30.0_f32..=30.0_f32,
            -30.0_f32..=30.0_f32,
        ],
        [
            -30.0_f32..=30.0_f32,
            -30.0_f32..=30.0_f32,
            -30.0_f32..=30.0_f32,
        ],
    );
    let body = (
        proptest::option::of(arb_nonzero_unit_quat()),
        -30.0_f32..=30.0_f32,
        -300.0_f32..=300.0_f32,
        proptest::option::of(0.0_f32..=3.9_f32),
        proptest::option::of(-30.0_f32..=30.0_f32),
        prop_oneof![
            Just((None, None)),
            arb_contact_sample_latched().prop_map(|l| (Some(l), None)),
            (
                proptest::option::of(0.0_f32..=60.0_f32),
                proptest::option::of(-300.0_f32..=300.0_f32),
            )
                .prop_map(|(accel_norm_min_g, f_z_world_max_mps2)| {
                    (
                        None,
                        Some(TrailContactFallbackSample {
                            accel_norm_min_g,
                            f_z_world_max_mps2,
                        }),
                    )
                }),
        ],
        -1.0_f32..=1.0_f32,
    );
    (header, body).prop_map(
        |(
            (ts_us, seq, dt_us, flags, a_free_raw_m_s2, accel_g, gyro_rad_s),
            (
                quat_wxyz,
                v_vesc_m_s,
                i_q_meas_a,
                propulsion_gain_m_s2_per_a,
                r_slow_m_s2,
                (latched, landing_fallback),
                held_dir,
            ),
        )| TrailContactSampleV1 {
            ts_us,
            seq,
            dt_us,
            flags,
            a_free_raw_m_s2,
            accel_g,
            gyro_rad_s,
            quat_wxyz,
            v_vesc_m_s,
            i_q_meas_a,
            propulsion_gain_m_s2_per_a,
            r_slow_m_s2,
            latched,
            landing_fallback,
            held_dir,
        },
    )
}

fn arb_contact_regime() -> impl Strategy<Value = ContactRegime> {
    prop_oneof![
        Just(ContactRegime::Grounded),
        Just(ContactRegime::Deweighted),
        Just(ContactRegime::Airborne),
        Just(ContactRegime::Touchdown),
        Just(ContactRegime::WheelSlip),
        Just(ContactRegime::UnloadedSpin),
        Just(ContactRegime::ObstacleContact),
    ]
}

fn arb_contact_telemetry() -> impl Strategy<Value = TrailContactTelemetryV1> {
    let meta = (
        any::<u64>(),
        any::<u16>(),
        any::<u16>(),
        arb_contact_regime(),
        any::<bool>(),
        any::<u16>().prop_map(ContactFlags::from_bits),
        any::<u16>().prop_map(ContactFlags::from_bits),
    );
    let floats = [
        -100.0_f32..=100.0_f32,
        -100.0_f32..=100.0_f32,
        -100.0_f32..=100.0_f32,
        -100.0_f32..=100.0_f32,
        -100.0_f32..=100.0_f32,
        -100.0_f32..=100.0_f32,
        -100.0_f32..=100.0_f32,
        -100.0_f32..=100.0_f32,
        -100.0_f32..=100.0_f32,
    ];
    let counts = any::<[u16; 6]>();
    (meta, floats, counts).prop_map(
        |(
            (
                device_time_us,
                interval_sample_count,
                reset_generation,
                regime_latest,
                valid_latest,
                flags_latest,
                flags_latched,
            ),
            f,
            c,
        )| TrailContactTelemetryV1 {
            schema_version: CONTACT_TELEMETRY_SCHEMA_VERSION,
            device_time_us,
            interval_sample_count,
            reset_generation,
            regime_latest,
            valid_latest,
            flags_latest,
            flags_latched,
            normal_load_g_latest: f[0],
            obstacle_memory_latest: f[1],
            traction_coupling_min: f[2],
            runaway_spin_max: f[3],
            obstacle_contact_max: f[4],
            admittance_excess_max_mps2: f[5],
            slip_med_max_mps2: f[6],
            kinematics_aid_trust_latest: f[7],
            apparent_mass_ratio_latest: f[8],
            unloaded_spin_episodes: c[0],
            airborne_episodes: c[1],
            obstacle_episodes_total: c[2],
            obstacle_episodes_ge_80ms: c[3],
            obstacle_max_episode_ms: c[4],
            unloaded_spin_max_episode_ms: c[5],
        },
    )
}

fn arb_trail_telemetry() -> impl Strategy<Value = TrailTelemetryV1> {
    let ids = (
        any::<u64>(),
        any::<u32>(),
        any::<u32>(),
        any::<u16>(),
        any::<u8>(),
        any::<u16>(),
        0_usize..TrailObserverStatus::ALL.len(),
        0_usize..TrailConfigPersistStatus::ALL.len(),
        0_usize..TrailConfigSaveReadiness::ALL.len(),
        any::<u16>(),
    );
    let masks = (
        any::<u32>().prop_map(TrailGateMask::from_bits),
        any::<u32>().prop_map(TrailLimitMask::from_bits),
        any::<u32>().prop_map(TrailGateMask::from_bits),
        any::<u32>().prop_map(TrailLimitMask::from_bits),
        any::<u32>().prop_map(TrailExperimentsMask::from_bits),
    );
    let floats_a = proptest::array::uniform16(-200.0_f32..=200.0_f32);
    let floats_b = proptest::array::uniform16(-200.0_f32..=200.0_f32);
    let extra = (-200.0_f32..=200.0_f32, -200.0_f32..=200.0_f32);

    (ids, masks, floats_a, floats_b, extra).prop_map(
        |(
            (
                device_time_us,
                imu_seq,
                main_seq,
                motor_sample_age_ms,
                source_quality,
                interval_sample_count,
                obs_idx,
                persist_idx,
                ready_idx,
                ride_state_raw,
            ),
            (gate_mask, limit_mask, latched_gate_mask, latched_limit_mask, experiments_valid_mask),
            fa,
            fb,
            (learned_mass_kg, optional_current_a),
        )| TrailTelemetryV1 {
            schema_version: TRAIL_TELEMETRY_SCHEMA_VERSION,
            device_time_us,
            imu_seq,
            main_seq,
            motor_sample_age_ms,
            source_quality,
            interval_sample_count,
            mode: TrailMode::TrailFeel,
            observer_status: TrailObserverStatus::ALL[obs_idx],
            config_persist_status: TrailConfigPersistStatus::ALL[persist_idx],
            config_save_readiness: TrailConfigSaveReadiness::ALL[ready_idx],
            ride_state_raw,
            gate_mask,
            limit_mask,
            latched_gate_mask,
            latched_limit_mask,
            v_vesc_m_s: fa[0],
            gyro_axle_rad_s: fa[1],
            v_board_m_s: fa[2],
            i_q_meas_a: fa[3],
            a_meas_board_m_s2: fa[4],
            a_free_board_m_s2: fa[5],
            a_load_m_s2: fa[6],
            s_v: fa[7],
            theta_load_active_deg: fa[8],
            setpoint_active_deg: fa[9],
            i_cmd_active_a: fa[10],
            optional_current_a,
            a_load_min_m_s2: fa[11],
            a_load_max_m_s2: fa[12],
            i_q_meas_min_a: fa[13],
            i_q_meas_max_a: fa[14],
            theta_load_peak_abs_deg: fa[15],
            experiments_valid_mask,
            accel_norm_g: fb[0],
            accel_norm_min_g: fb[1],
            f_z_world_mps2: fb[2],
            f_z_world_max_mps2: fb[3],
            slip_imu_mps2: fb[4],
            curvature_grad_rate: fb[5],
            pitch_aided_deg: fb[6],
            roll_aided_deg: fb[7],
            pitch_unaided_deg: fb[8],
            roll_unaided_deg: fb[9],
            rls_k_a_est: fb[10],
            rls_a_rr_est: fb[11],
            rls_k_v_est: fb[12],
            r_pack_ohm: fb[13],
            r_s_est_ohm: fb[14],
            foc_duty_pred: fb[15],
            learned_mass_kg,
        },
    )
}

fn arb_tuning_sample() -> impl Strategy<Value = TrailTuningSampleV1> {
    (
        any::<u32>(),
        any::<bool>(),
        any::<u32>().prop_map(TrailGateMask::from_bits),
        any::<u32>().prop_map(TrailLimitMask::from_bits),
        -300.0_f32..=300.0_f32,
        -600.0_f32..=600.0_f32,
        -60.0_f32..=60.0_f32,
        -30.0_f32..=30.0_f32,
        -300.0_f32..=300.0_f32,
        -300.0_f32..=300.0_f32,
        -600.0_f32..=600.0_f32,
    )
        .prop_map(
            |(
                timestamp_ticks,
                observer_valid,
                gate_mask,
                limit_mask,
                v_board_m_s,
                i_q_meas_a,
                a_load_m_s2,
                s_v,
                theta_load_active_deg,
                setpoint_active_deg,
                i_cmd_active_a,
            )| TrailTuningSampleV1 {
                timestamp_ticks,
                mode: TrailMode::TrailFeel,
                observer_valid,
                gate_mask,
                limit_mask,
                v_board_m_s,
                i_q_meas_a,
                a_load_m_s2,
                s_v,
                theta_load_active_deg,
                setpoint_active_deg,
                i_cmd_active_a,
            },
        )
}

proptest! {
    #![proptest_config(prop_config())]

    #[test]
    fn trail_config_v1_round_trips_and_rejects_any_single_bit_flip(
        cfg in arb_trail_config(),
        write_mode in arb_write_mode(),
        ack_status in arb_ack_status(),
        bit_idx in 0_usize..(TrailConfigV1::BYTES * 8),
    ) {
        prop_assert!(cfg.validate().is_ok());

        let encoded = cfg.encode();
        let decoded = ok_or_fail(TrailConfigV1::decode(&encoded))?;
        prop_assert_eq!(decoded, cfg);
        prop_assert!(decoded.wire_eq(&cfg));

        let get_wire = encode_get_trail_config_response(&cfg);
        prop_assert_eq!(decode_get_trail_config_response(&get_wire), Ok(cfg));

        let set_ack_wire = encode_set_trail_config_response(ack_status, &cfg);
        prop_assert_eq!(
            decode_set_trail_config_response(&set_ack_wire),
            Ok((ack_status, cfg))
        );

        let set_req_wire = encode_set_trail_config_with_mode_request(&cfg, write_mode);
        prop_assert_eq!(
            TrailConfigV1::decode_set_payload(&set_req_wire[2..]),
            Ok((cfg, write_mode))
        );

        let mut corrupted = encoded;
        corrupted[bit_idx / 8] ^= 1_u8 << (bit_idx % 8);
        let err = TrailConfigV1::decode(&corrupted).expect_err("single-bit flip must fail");
        if bit_idx < 32 {
            prop_assert!(matches!(err, TrailConfigError::InvalidMagic(_)));
        } else {
            prop_assert!(
                matches!(err, TrailConfigError::CrcMismatch { .. }),
                "expected CrcMismatch, got {err:?}"
            );
        }
    }

    #[test]
    fn trail_config_arbitrary_bytes_never_panic(
        bytes in proptest::collection::vec(any::<u8>(), 0..=256),
    ) {
        let _ = TrailConfigV1::decode(&bytes);
        let _ = TrailConfigV1::decode_persisted(&bytes);
        let _ = TrailConfigV1::decode_set_payload(&bytes);
        let _ = decode_get_trail_config_response(&bytes);
        let _ = decode_set_trail_config_response(&bytes);
    }

    #[test]
    fn quat_smallest_three_unit_norm_and_angular_error_within_0_005_deg(
        unit in arb_nonzero_unit_quat(),
    ) {
        let sample = TrailContactSampleV1 {
            quat_wxyz: Some(unit),
            ..TrailContactSampleV1::default()
        };
        let wire = sample.encode();
        let decoded = ok_or_fail(TrailContactSampleV1::decode(&wire))?;
        let q_dec = decoded
            .quat_wxyz
            .ok_or_else(|| TestCaseError::fail("expected decoded quaternion"))?;

        let norm_dec = (q_dec[0] * q_dec[0]
            + q_dec[1] * q_dec[1]
            + q_dec[2] * q_dec[2]
            + q_dec[3] * q_dec[3])
            .sqrt();
        prop_assert!(
            norm_dec.is_finite() && (norm_dec - 1.0).abs() <= 1.0e-5,
            "decoded quaternion not unit norm: {q_dec:?} norm={norm_dec}"
        );

        let norm_u = (f64::from(unit[0]).powi(2)
            + f64::from(unit[1]).powi(2)
            + f64::from(unit[2]).powi(2)
            + f64::from(unit[3]).powi(2))
        .sqrt();
        let norm_d = (f64::from(q_dec[0]).powi(2)
            + f64::from(q_dec[1]).powi(2)
            + f64::from(q_dec[2]).powi(2)
            + f64::from(q_dec[3]).powi(2))
        .sqrt();
        let u64 = unit.map(|v| f64::from(v) / norm_u);
        let d64 = q_dec.map(|v| f64::from(v) / norm_d);
        let dot: f64 = u64.iter().zip(d64.iter()).map(|(a, b)| a * b).sum();
        let sign = if dot < 0.0 { -1.0 } else { 1.0 };
        let diff_norm = u64
            .iter()
            .zip(d64.iter())
            .map(|(a, b)| (a - sign * b).powi(2))
            .sum::<f64>()
            .sqrt();
        let sum_norm = u64
            .iter()
            .zip(d64.iter())
            .map(|(a, b)| (a + sign * b).powi(2))
            .sum::<f64>()
            .sqrt();
        let angle_deg = (2.0 * diff_norm.atan2(sum_norm)).to_degrees();
        prop_assert!(
            angle_deg <= 0.005,
            "unit={unit:?} q_dec={q_dec:?} angle_deg={angle_deg}"
        );
    }

    #[test]
    fn trail_contact_header_round_trips_and_rejects_invalid_geometry(
        hdr in arb_contact_header(),
        bad_radius in arb_invalid_wheel_radius(),
        bad_rho_val in arb_nonfinite_f32(),
        bad_rho_axis in 0_usize..3,
    ) {
        let wire = hdr.encode_response();
        prop_assert_eq!(TrailContactHeaderV1::decode_response(&wire), Ok(hdr));

        let bad_radius_hdr = TrailContactHeaderV1 {
            wheel_radius_m: bad_radius,
            ..hdr
        };
        prop_assert_eq!(
            TrailContactHeaderV1::decode_response(&bad_radius_hdr.encode_response()),
            Err(TrailContactError::InvalidWheelRadius)
        );

        let mut bad_rho = hdr.rho_body_m;
        bad_rho[bad_rho_axis] = bad_rho_val;
        let bad_rho_hdr = TrailContactHeaderV1 {
            rho_body_m: bad_rho,
            ..hdr
        };
        prop_assert_eq!(
            TrailContactHeaderV1::decode_response(&bad_rho_hdr.encode_response()),
            Err(TrailContactError::InvalidLeverArm)
        );

        let mut zero_dec_wire = wire;
        zero_dec_wire[11] = 0;
        prop_assert_eq!(
            TrailContactHeaderV1::decode_response(&zero_dec_wire),
            Err(TrailContactError::InvalidDecimation)
        );
    }

    #[test]
    fn trail_contact_sample_round_trips_and_rejects_reserved_and_conflicting_meta(
        sample in arb_contact_sample(),
        nonzero_reserved in 1_u8..=u8::MAX,
        reserved_meta_bits in 1_u8..=3_u8,
    ) {
        let wire = sample.encode();
        let decoded = ok_or_fail(TrailContactSampleV1::decode(&wire))?;

        prop_assert_eq!(decoded.ts_us, sample.ts_us);
        prop_assert_eq!(decoded.seq, sample.seq);
        prop_assert_eq!(decoded.dt_us, sample.dt_us);
        prop_assert_eq!(decoded.flags, sample.flags);
        assert_opt_near_f32(decoded.a_free_raw_m_s2, sample.a_free_raw_m_s2, 0.011, "a_free_raw")?;
        for idx in 0..3 {
            assert_near_f32(decoded.accel_g[idx], sample.accel_g[idx], 0.0011, "accel_g")?;
            assert_near_f32(decoded.gyro_rad_s[idx], sample.gyro_rad_s[idx], 0.0011, "gyro")?;
        }
        prop_assert_eq!(decoded.quat_wxyz.is_some(), sample.quat_wxyz.is_some());
        assert_near_f32(decoded.v_vesc_m_s, sample.v_vesc_m_s, 0.0011, "v_vesc")?;
        assert_near_f32(decoded.i_q_meas_a, sample.i_q_meas_a, 0.011, "i_q_meas")?;
        assert_opt_near_f32(
            decoded.propulsion_gain_m_s2_per_a,
            sample.propulsion_gain_m_s2_per_a,
            1.0e-4,
            "k_a",
        )?;
        assert_opt_near_f32(decoded.r_slow_m_s2, sample.r_slow_m_s2, 0.0011, "r_slow")?;
        assert_near_f32(decoded.held_dir, sample.held_dir, 1.0 / 127.0 + 1.0e-4, "held_dir")?;

        match (decoded.latched, sample.latched) {
            (None, None) => {}
            (Some(dec_l), Some(exp_l)) => {
                assert_opt_near_f32(dec_l.accel_norm_min_g, exp_l.accel_norm_min_g, 0.0011, "latch.norm_min")?;
                assert_opt_near_f32(dec_l.f_z_world_max_mps2, exp_l.f_z_world_max_mps2, 0.011, "latch.fz_max")?;
                prop_assert_eq!(dec_l.had_non_low_g, exp_l.had_non_low_g);
                assert_opt_near_f32(dec_l.post_leading_f_z_max_mps2, exp_l.post_leading_f_z_max_mps2, 0.011, "latch.post_lead")?;
                assert_opt_near_f32(dec_l.post_self_arm_f_z_max_mps2, exp_l.post_self_arm_f_z_max_mps2, 0.011, "latch.post_arm")?;
                prop_assert_eq!(dec_l.leading_low_g_us, exp_l.leading_low_g_us);
                prop_assert_eq!(dec_l.trailing_low_g_us, exp_l.trailing_low_g_us);
                prop_assert_eq!(dec_l.max_contiguous_low_g_us, exp_l.max_contiguous_low_g_us);
            }
            _ => prop_assert!(false, "latched presence mismatch"),
        }

        match (decoded.landing_fallback, sample.landing_fallback) {
            (None, None) => {}
            (Some(dec_f), Some(exp_f)) => {
                assert_opt_near_f32(dec_f.accel_norm_min_g, exp_f.accel_norm_min_g, 0.0011, "fb.norm_min")?;
                assert_opt_near_f32(dec_f.f_z_world_max_mps2, exp_f.f_z_world_max_mps2, 0.011, "fb.fz_max")?;
            }
            _ => prop_assert!(false, "landing_fallback presence mismatch"),
        }

        // Reject non-zero reserved trailing byte at offset 53
        let mut bad_trailing = wire;
        bad_trailing[53] = nonzero_reserved;
        prop_assert_eq!(
            TrailContactSampleV1::decode(&bad_trailing),
            Err(TrailContactError::InvalidMeta(u16::from(nonzero_reserved)))
        );

        // Reject non-zero reserved meta bits (bits 14..15 in LE meta word at bytes 8..10)
        let mut bad_meta = wire;
        bad_meta[9] |= reserved_meta_bits << 6;
        prop_assert!(matches!(
            TrailContactSampleV1::decode(&bad_meta),
            Err(TrailContactError::InvalidMeta(_))
        ));

        // Reject simultaneous META_HAS_LATCHED (bit 5) | META_HAS_FALLBACK (bit 12)
        let mut conflict_meta = wire;
        conflict_meta[8] |= 1 << 5;
        conflict_meta[9] |= 1 << 4;
        prop_assert!(matches!(
            TrailContactSampleV1::decode(&conflict_meta),
            Err(TrailContactError::InvalidMeta(_))
        ));
    }

    #[test]
    fn trail_contact_telemetry_and_trail_telemetry_round_trip_and_reject_reserved_padding(
        contact_pkt in arb_contact_telemetry(),
        trail_pkt in arb_trail_telemetry(),
        nonzero_pad in 1_u16..=u16::MAX,
    ) {
        let contact_wire = contact_pkt.encode_response();
        prop_assert_eq!(
            TrailContactTelemetryV1::decode_response(&contact_wire),
            Ok(contact_pkt)
        );

        // Offset 22..24 is reserved_pad (u16 LE) in the 72-byte response.
        let mut bad_contact_pad = contact_wire;
        bad_contact_pad[22..24].copy_from_slice(&nonzero_pad.to_le_bytes());
        prop_assert_eq!(
            TrailContactTelemetryV1::decode_response(&bad_contact_pad),
            Err(TrailContactError::InvalidMeta(nonzero_pad))
        );

        let trail_wire = trail_pkt.encode_response();
        prop_assert_eq!(TrailTelemetryV1::decode_response(&trail_wire), Ok(trail_pkt));

        // Flip observer_valid wire boolean at byte 25 so it disagrees with observer_status.
        let mut mismatch_wire = trail_wire;
        mismatch_wire[25] ^= 1;
        prop_assert!(
            matches!(
                TrailTelemetryV1::decode_response(&mismatch_wire),
                Err(TrailTelemetryError::StatusMismatch { .. })
            ),
            "expected StatusMismatch"
        );
    }

    #[test]
    fn trail_tuning_sample_round_trips_and_rejects_reserved_trailing_bytes(
        sample in arb_tuning_sample(),
        nonzero_reserved in 1_u16..=u16::MAX,
    ) {
        let wire = sample.encode();
        let decoded = ok_or_fail(TrailTuningSampleV1::decode(&wire))?;

        prop_assert_eq!(decoded.timestamp_ticks, sample.timestamp_ticks);
        prop_assert_eq!(decoded.mode, sample.mode);
        prop_assert_eq!(decoded.observer_valid, sample.observer_valid);
        prop_assert_eq!(decoded.gate_mask, sample.gate_mask);
        prop_assert_eq!(decoded.limit_mask, sample.limit_mask);
        assert_near_f32(decoded.v_board_m_s, sample.v_board_m_s, 0.011, "v_board")?;
        assert_near_f32(decoded.i_q_meas_a, sample.i_q_meas_a, 0.021, "i_q_meas")?;
        assert_near_f32(decoded.a_load_m_s2, sample.a_load_m_s2, 0.0021, "a_load")?;
        assert_near_f32(decoded.s_v, sample.s_v, 0.0011, "s_v")?;
        assert_near_f32(decoded.theta_load_active_deg, sample.theta_load_active_deg, 0.011, "theta_load")?;
        assert_near_f32(decoded.setpoint_active_deg, sample.setpoint_active_deg, 0.011, "setpoint")?;
        assert_near_f32(decoded.i_cmd_active_a, sample.i_cmd_active_a, 0.021, "i_cmd")?;

        // Bytes 29..31 are the reserved trailing u16 in the 31-byte sample.
        let mut bad_reserved = wire;
        bad_reserved[29..31].copy_from_slice(&nonzero_reserved.to_be_bytes());
        prop_assert_eq!(
            TrailTuningSampleV1::decode(&bad_reserved),
            Err(TrailTelemetryError::InvalidReserved(nonzero_reserved))
        );

        // Flip FLAG_RUNNING (bit 3) in header flags byte 4 so it disagrees with gate_mask.
        let mut bad_running_flag = wire;
        bad_running_flag[4] ^= 1 << 3;
        prop_assert!(matches!(
            TrailTuningSampleV1::decode(&bad_running_flag),
            Err(TrailTelemetryError::InvalidFlags(_))
        ));
    }

    #[test]
    fn contact_and_telemetry_arbitrary_byte_decodes_never_panic(
        bytes in proptest::collection::vec(any::<u8>(), 0..=256),
    ) {
        let _ = TrailContactHeaderV1::decode_response(&bytes);
        let _ = TrailContactSampleV1::decode(&bytes);
        let _ = TrailContactTelemetryV1::decode_response(&bytes);
        let _ = TrailTelemetryV1::decode_response(&bytes);
        let _ = TrailTuningSampleV1::decode(&bytes);
    }
}
