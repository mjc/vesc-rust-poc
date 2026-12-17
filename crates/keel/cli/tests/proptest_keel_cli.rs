//! Property-based tests for `vescpkg-keel` CLI protocol and rundown utilities.

use std::fmt::Write as _;
use std::fs;

use keel_protocol::{ArmMode, ConfigReply, EquilibriumMode, Request};
use proptest::prelude::*;
use serde_json::Value;
use tempfile::tempdir;
use vescpkg_keel::cli::TraceRundownArgs;
use vescpkg_keel::protocol::{
    CHALLENGE_MAX_AGE_TICKS, ChallengeToken, Config, ConfigOpcode, ProtocolDecodeError,
    decode_arm_reply, decode_config, decode_config_persistence, decode_diagnostics, decode_status,
    decode_timing, encode_config_write,
};
use vescpkg_keel::rundown::write_report;
use vescpkg_rs_units::SystemInstant;

fn finite_f32() -> impl Strategy<Value = f32> {
    (-1.0e6_f32..=1.0e6_f32).prop_filter("finite f32", |value| value.is_finite())
}

fn arb_eq_mode() -> impl Strategy<Value = EquilibriumMode> {
    prop_oneof![
        Just(EquilibriumMode::Physical),
        Just(EquilibriumMode::Integral),
    ]
}

fn arb_config() -> impl Strategy<Value = Config> {
    (
        arb_eq_mode(),
        [
            finite_f32(),
            finite_f32(),
            finite_f32(),
            finite_f32(),
            finite_f32(),
            finite_f32(),
            finite_f32(),
            finite_f32(),
            finite_f32(),
            finite_f32(),
            finite_f32(),
        ],
        any::<u16>(),
    )
        .prop_map(|(eq_mode, values, pole_pairs)| Config::from_values(eq_mode, values, pole_pairs))
}

fn assert_config_bit_eq(actual: Config, expected: Config) {
    assert_eq!(actual.eq_mode, expected.eq_mode);
    assert_eq!(actual.pole_pairs, expected.pole_pairs);
    for (lhs, rhs) in actual.values().into_iter().zip(expected.values()) {
        assert_eq!(lhs.to_bits(), rhs.to_bits());
    }
}

fn build_trace_csv(base_ms: u32) -> String {
    let base_ticks = base_ms.wrapping_mul(10);
    let t0 = base_ticks.wrapping_add(100);
    let t1 = base_ticks.wrapping_add(200);
    let t2 = base_ticks.wrapping_add(300);
    format!(
        "time_ticks,dt_s,cmd_age_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a,adc0_v,adc1_v,elapsed_s,cmd_time_s,target_pitch_rad,brake_a,park_zero_duty\n\
         {t0},0.01,,0,0,0,16050,0,-1,2.1,2.1,,,,,\n\
         {t1},0.01,,0,0,0,16051,0,-1,0.6,0.6,,,,,\n\
         {t2},0.01,50,0,0,0,16052,-2,0,0.6,0.6,,,,6,\n"
    )
}

fn build_motion_csv(base_ms: u32, rows: &[(u32, i32, i32, u8)]) -> String {
    let mut csv = String::from("uptime_ms,erpm,motor_total_a,fault,controller_id,controllers\n");
    for &(rel_ms, erpm, motor_tenths, fault) in rows {
        let uptime_ms = u64::from(base_ms) + u64::from(rel_ms);
        let motor_a = f64::from(motor_tenths) / 10.0;
        writeln!(csv, "{uptime_ms},{erpm},{motor_a:.1},{fault},7,1").expect("write to String");
    }
    csv
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 192, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn arbitrary_bytes_never_panic_protocol_decoders(
        bytes in proptest::collection::vec(any::<u8>(), 0..160),
    ) {
        let _ = decode_status(&bytes);
        let _ = decode_diagnostics(&bytes);
        let _ = decode_config(&bytes, ConfigOpcode::Read);
        let _ = decode_config(&bytes, ConfigOpcode::Write);
        let _ = decode_timing(&bytes);
        let _ = decode_config_persistence(&bytes);
        let _ = decode_arm_reply(&bytes, ArmMode::Handtest);
        let _ = decode_arm_reply(&bytes, ArmMode::Ride);
    }

    #[test]
    fn config_round_trips_through_reply_and_write_request(
        config in arb_config(),
        accepted in any::<bool>(),
        write_op in any::<bool>(),
    ) {
        let opcode = if write_op {
            ConfigOpcode::Write
        } else {
            ConfigOpcode::Read
        };
        let reply = ConfigReply {
            operation: opcode.wire_code(),
            accepted,
            mode: config.eq_mode.wire_code(),
            radius_m: config.radius_m,
            kt_nm_per_a: config.kt,
            mass_kg: config.mass_kg,
            wheel_inertia_kg_m2: config.wheel_inertia,
            posture_gain_deg_per_grade: config.posture_gain,
            drive_a: config.drive_a,
            brake_a: config.brake_a,
            discharge_a: config.discharge_a,
            charge_a: config.charge_a,
            min_v: config.min_v,
            max_v: config.max_v,
            pole_pairs: config.pole_pairs,
            reserved: [0; 10],
        }
        .to_wire_bytes();

        let (decoded_accepted, decoded_config) =
            decode_config(&reply, opcode).expect("valid ConfigReply must decode");
        prop_assert_eq!(decoded_accepted, accepted);
        assert_config_bit_eq(decoded_config, config);

        let wrong_opcode = match opcode {
            ConfigOpcode::Read => ConfigOpcode::Write,
            ConfigOpcode::Write => ConfigOpcode::Read,
        };
        prop_assert_eq!(
            decode_config(&reply, wrong_opcode),
            Err(ProtocolDecodeError::UnexpectedConfigOpcode {
                expected: wrong_opcode,
                actual: opcode.wire_code(),
            })
        );

        let encoded_write = encode_config_write(config).expect("finite config must encode");
        let parsed = Request::parse(&encoded_write).expect("encoded write must parse");
        match parsed {
            Request::ConfigWrite { mode, payload } => {
                prop_assert_eq!(mode, config.eq_mode);
                prop_assert_eq!(payload.pole_pairs, config.pole_pairs);
                prop_assert_eq!(payload.radius_m.to_bits(), config.radius_m.to_bits());
                prop_assert_eq!(payload.kt_nm_per_a.to_bits(), config.kt.to_bits());
                prop_assert_eq!(payload.mass_kg.to_bits(), config.mass_kg.to_bits());
                prop_assert_eq!(
                    payload.wheel_inertia_kg_m2.to_bits(),
                    config.wheel_inertia.to_bits()
                );
                prop_assert_eq!(
                    payload.posture_gain_deg_per_grade.to_bits(),
                    config.posture_gain.to_bits()
                );
                prop_assert_eq!(payload.drive_a.to_bits(), config.drive_a.to_bits());
                prop_assert_eq!(payload.brake_a.to_bits(), config.brake_a.to_bits());
                prop_assert_eq!(payload.discharge_a.to_bits(), config.discharge_a.to_bits());
                prop_assert_eq!(payload.charge_a.to_bits(), config.charge_a.to_bits());
                prop_assert_eq!(payload.min_v.to_bits(), config.min_v.to_bits());
                prop_assert_eq!(payload.max_v.to_bits(), config.max_v.to_bits());
            }
            other => prop_assert!(false, "expected ConfigWrite, got {other:?}"),
        }
    }

    #[test]
    fn non_finite_config_is_rejected_on_encode(
        mut config in arb_config(),
        bad_field in 0_usize..11,
        bad_val in prop_oneof![Just(f32::NAN), Just(f32::INFINITY), Just(f32::NEG_INFINITY)],
    ) {
        let mut values = config.values();
        values[bad_field] = bad_val;
        config = Config::from_values(config.eq_mode, values, config.pole_pairs);
        prop_assert_eq!(
            encode_config_write(config),
            Err(ProtocolDecodeError::NonFiniteConfig)
        );
    }

    #[test]
    fn challenge_token_validate_fresh_respects_wrapping_32bit_window(
        issued_ticks in prop_oneof![
            Just(u32::MAX - 10),
            Just(u32::MAX - CHALLENGE_MAX_AGE_TICKS),
            Just(0_u32),
            any::<u32>(),
        ],
        elapsed_ticks in prop_oneof![
            0_u32..=CHALLENGE_MAX_AGE_TICKS,
            (CHALLENGE_MAX_AGE_TICKS + 1)..=(CHALLENGE_MAX_AGE_TICKS + 10_000),
            any::<u32>(),
        ],
    ) {
        let token = ChallengeToken::from_ticks(issued_ticks);
        prop_assert_eq!(token.ticks(), issued_ticks);
        let now = SystemInstant::from_ticks(issued_ticks.wrapping_add(elapsed_ticks));
        if elapsed_ticks <= CHALLENGE_MAX_AGE_TICKS {
            prop_assert_eq!(token.validate_fresh(now), Ok(token));
        } else {
            prop_assert_eq!(
                token.validate_fresh(now),
                Err(ProtocolDecodeError::StaleChallengeToken)
            );
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 64, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn motion_summarize_is_invariant_under_10khz_rollover_shift(
        base_a in 100_u32..100_000,
        base_b in prop_oneof![
            429_496_700_u32..=429_496_730,
            100_u32..800_000_000,
        ],
        before_offset in 0_u32..=5,
        before_erpm in -5_000_i32..=5_000,
        after_steps in proptest::collection::vec(
            (1_u32..=25, -5_000_i32..=5_000, -500_i32..=500, 0_u8..=1),
            1..8,
        ),
        include_zero_tail in any::<bool>(),
    ) {
        // Anchor is at rel_ms = 20 (rel_ticks = 200).
        let mut rows = Vec::with_capacity(after_steps.len() + 2);
        let before_ms = 20 - before_offset;
        rows.push((before_ms, before_erpm, 15, 0));

        let mut cursor_ms = 20_u32;
        for (dt_ms, erpm, motor_tenths, fault) in after_steps {
            cursor_ms += dt_ms;
            rows.push((cursor_ms, erpm, motor_tenths, fault));
        }
        if include_zero_tail {
            rows.push((cursor_ms + 2, 0, 0, 0));
        }

        let dir = tempdir().expect("temporary directory");
        let trace_a = dir.path().join("trace_a.csv");
        let motion_a = dir.path().join("motion_a.csv");
        let trace_b = dir.path().join("trace_b.csv");
        let motion_b = dir.path().join("motion_b.csv");

        fs::write(&trace_a, build_trace_csv(base_a)).expect("write trace a");
        fs::write(&motion_a, build_motion_csv(base_a, &rows)).expect("write motion a");
        fs::write(&trace_b, build_trace_csv(base_b)).expect("write trace b");
        fs::write(&motion_b, build_motion_csv(base_b, &rows)).expect("write motion b");

        let mut out_a = Vec::new();
        let mut out_b = Vec::new();
        write_report(
            &TraceRundownArgs {
                input: trace_a,
                motion: Some(motion_a),
                json: true,
            },
            &mut out_a,
        )
        .expect("report a must succeed");
        write_report(
            &TraceRundownArgs {
                input: trace_b,
                motion: Some(motion_b),
                json: true,
            },
            &mut out_b,
        )
        .expect("report b must succeed");

        let json_a: Value = serde_json::from_slice(&out_a).expect("parse json a");
        let json_b: Value = serde_json::from_slice(&out_b).expect("parse json b");
        prop_assert_eq!(&json_a["motion"], &json_b["motion"]);
        prop_assert_eq!(&json_a["reference"]["elapsed_s"], &json_b["reference"]["elapsed_s"]);
        prop_assert_eq!(&json_a["clear_to_reference_ms"], &json_b["clear_to_reference_ms"]);
        prop_assert_eq!(
            &json_a["clear_to_brake_issue_ms"],
            &json_b["clear_to_brake_issue_ms"]
        );
    }
}
