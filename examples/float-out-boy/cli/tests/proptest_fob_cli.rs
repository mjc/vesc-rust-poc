//! Property checks for lossless replay decoding, Trail bounds, and CSV scoring.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicU64, Ordering};

use proptest::prelude::*;
use serde::Deserialize;
use vescpkg_fob::FobError;
use vescpkg_fob::contact_replay::{
    ReplayFormat, ReplayJsonFixture, ReplayJsonLatched, ReplayJsonTick, SourceTiming,
    decode_lossless_bin, decode_replay_input, run_fob_contact_replay,
};
use vescpkg_fob::contact_score::{ScoreOptions, ScoreOutputFormat, score_csv_sources};
use vescpkg_fob::trail::contact::{
    ApparentMassRatio, ContactInput, ContactOutput, HeldDirection, TrailContactObserver,
};
use vescpkg_fob::trail::experiments_imu::LatchedLandingInterval;
use vescpkg_fob::trail::landing::{
    LandingInput, LandingSample, MAX_COMBINED_RATE_MULTIPLIER, TrailLandingDetector,
    compose_rate_multiplier,
};
use vescpkg_fob::trail::math::KinematicsAidedOrientation;
use vescpkg_fob::trail::physics::{BodyAccelG, BodyGyroRadS, BodyLeverArmM};
use vescpkg_fob::trail::{
    Acceleration, AccelerationG, DirectionalMotorCurrent, ImuOrientationSource, PropulsionGain,
    Speed, VehicleSpeed, VescSeconds, WheelRadius,
};
use vescpkg_rs::{
    Current, ImuOrientation, ImuQuaternion, ImuQuaternionW, ImuQuaternionX, ImuQuaternionY,
    ImuQuaternionZ,
};

fn binary_fixture(ticks: &[ReplayJsonTick]) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(28 + ticks.len() * 104);
    bytes.extend_from_slice(b"FOBCR01\0");
    bytes.extend_from_slice(&u32::try_from(ticks.len()).unwrap_or(u32::MAX).to_le_bytes());
    bytes.extend_from_slice(&0.133_f32.to_le_bytes());
    for axis in [0.01_f32, -0.02, 0.03] {
        bytes.extend_from_slice(&axis.to_le_bytes());
    }
    for tick in ticks {
        bytes.extend_from_slice(&tick.ts_us.to_le_bytes());
        bytes.extend_from_slice(&tick.seq.to_le_bytes());
        let mut flags = 0_u8;
        flags |= u8::from(tick.eligible);
        flags |= u8::from(tick.observer_valid) << 1;
        flags |= u8::from(tick.wheelslip_stock) << 2;
        flags |= u8::from(tick.is_aided) << 3;
        flags |= u8::from(tick.ka_converged) << 4;
        flags |= u8::from(tick.propulsion_gain_m_s2_per_a.is_some()) << 5;
        flags |= u8::from(tick.latched.is_some()) << 6;
        flags |= u8::from(tick.any_ahrs_timed_out) << 7;
        bytes.push(flags);
        bytes.push(
            u8::from(
                tick.latched
                    .as_ref()
                    .is_some_and(|value| value.had_non_low_g),
            ) | (u8::from(!tick.imu_valid) << 1),
        );
        bytes.extend_from_slice(&tick.dt_s.to_le_bytes());
        for value in tick.accel_g.into_iter().chain(tick.gyro_rad_s) {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        for value in tick.quat_wxyz.unwrap_or([f32::NAN; 4]) {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        for value in [
            tick.v_vesc_m_s,
            tick.i_q_meas_a,
            tick.a_free_raw_m_s2,
            tick.propulsion_gain_m_s2_per_a.unwrap_or(0.0),
            tick.r_slow_m_s2,
            tick.held_dir,
        ] {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        let latched = tick.latched.as_ref();
        for value in [
            latched.map_or(f32::NAN, |v| v.accel_norm_min_g),
            latched.map_or(f32::NAN, |v| v.f_z_world_max_mps2),
            latched.map_or(0.0, |v| v.leading_low_g_s),
            latched.map_or(0.0, |v| v.trailing_low_g_s),
            latched.map_or(0.0, |v| v.max_contiguous_low_g_s),
            latched
                .and_then(|v| v.post_leading_f_z_max_mps2)
                .unwrap_or(f32::NEG_INFINITY),
            latched
                .and_then(|v| v.post_self_arm_f_z_max_mps2)
                .unwrap_or(f32::NEG_INFINITY),
        ] {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
    }
    bytes
}

fn tick(ts_us: u32, seq: u16, accel_x: f32) -> ReplayJsonTick {
    ReplayJsonTick {
        ts_us,
        seq,
        sources: None,
        dt_s: 0.002,
        eligible: true,
        imu_valid: true,
        observer_valid: true,
        wheelslip_stock: false,
        is_aided: false,
        ka_converged: false,
        any_ahrs_timed_out: false,
        quat_wxyz: Some([1.0, 0.0, 0.0, 0.0]),
        accel_g: [accel_x, 0.0, 1.0],
        gyro_rad_s: [0.0; 3],
        v_vesc_m_s: 1.0,
        i_q_meas_a: 0.0,
        a_free_raw_m_s2: 0.0,
        propulsion_gain_m_s2_per_a: None,
        r_slow_m_s2: 0.0,
        held_dir: 1.0,
        latched: None,
        landing_fallback: None,
    }
}

fn score_options() -> ScoreOptions {
    ScoreOptions::try_new(
        vec![std::path::PathBuf::from("generated.csv")],
        None,
        None,
        ScoreOutputFormat::Json,
    )
    .expect("one source path is valid")
}

const CSV_HEADER: &str = "host_elapsed_ms,device_time_us,interval_sample_count,reset_generation,regime_latest,valid_latest,flags_latest,flags_latched,normal_load_g_latest,obstacle_memory_latest,traction_coupling_min,runaway_spin_max,obstacle_contact_max,admittance_excess_max_mps2,slip_med_max_mps2,kinematics_aid_trust_latest,apparent_mass_ratio_latest,unloaded_spin_episodes,airborne_episodes,obstacle_episodes_total,obstacle_episodes_ge_80ms,obstacle_max_episode_ms,unloaded_spin_max_episode_ms";

fn csv_row(samples: u16, generation: u16) -> String {
    format!("1,2,{samples},{generation},0,1,0,0,1,0,1,0,0,0,0,1,1,0,0,0,0,0,0")
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 128, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn constructed_lossless_binary_round_trips_ticks(ts in prop::collection::vec(any::<u32>(), 0..24)) {
        let ticks: Vec<_> = ts
            .iter()
            .enumerate()
            .map(|(index, timestamp)| {
                let seq = u16::try_from(index).expect("generated tick count fits in u16");
                tick(*timestamp, seq, f32::from(seq) / 10.0)
            })
            .collect();
        let bytes = binary_fixture(&ticks);
        let (_, _, decoded) = decode_lossless_bin(&bytes).expect("constructed binary is valid");
        prop_assert_eq!(decoded.len(), ticks.len());
        for (actual, expected) in decoded.iter().zip(&ticks) {
            prop_assert_eq!(actual.ts_us, expected.ts_us);
            prop_assert_eq!(actual.seq, expected.seq);
            prop_assert_eq!(actual.accel_g.map(f32::to_bits), expected.accel_g.map(f32::to_bits));
            prop_assert_eq!(actual.dt_s.to_bits(), expected.dt_s.to_bits());
        }
    }

    #[test]
    fn arbitrary_binary_inputs_are_rejected_without_panicking(bytes in prop::collection::vec(any::<u8>(), 0..4096)) {
        let _ = decode_lossless_bin(&bytes);
        let _ = decode_replay_input(&bytes, ReplayFormat::Bin, Path::new("generated.bin"), None);
    }

    #[test]
    fn landing_detector_and_composition_remain_bounded(dt in any::<u32>(), norm in any::<u32>(), vertical in any::<u32>(), sched in any::<u32>(), land in any::<u32>()) {
        let to_float = |bits: u32| f32::from_bits(bits);
        let dt_value = to_float(dt);
        let sample = LandingSample::try_new(AccelerationG::from_g(to_float(norm)), Acceleration::from_meters_per_second_squared(to_float(vertical)));
        let mut detector = TrailLandingDetector::new();
        let output = detector.step(LandingInput { dt: VescSeconds::from_seconds(dt_value), active: true, sample });
        prop_assert!(output.m_land_r.is_finite() && (1.0..=1.35).contains(&output.m_land_r));
        let combined = compose_rate_multiplier(to_float(sched), to_float(land));
        prop_assert!(combined.is_finite() && (1.0..=MAX_COMBINED_RATE_MULTIPLIER).contains(&combined));
    }

    #[test]
    fn arbitrary_utf8_csv_is_rejected_or_scored_without_panicking(text in any::<String>()) {
        let options = score_options();
        let _ = score_csv_sources(&[("fuzz.csv".to_owned(), text)], &options);
    }

    #[test]
    fn generated_csv_segments_conserve_polls_and_control_ticks(rows in prop::collection::vec((1_u16..=100, 0_u16..=4), 1..30)) {
        let mut csv = format!("{CSV_HEADER}\n");
        for (samples, generation) in &rows {
            csv.push_str(&csv_row(*samples, *generation));
            csv.push('\n');
        }
        let report = score_csv_sources(&[("generated.csv".to_owned(), csv)], &score_options())
            .expect("generated contact log is valid");
        prop_assert_eq!(report.polls, rows.len() as u64);
        prop_assert_eq!(report.control_ticks, rows.iter().map(|(samples, _)| u64::from(*samples)).sum::<u64>());
        prop_assert_eq!(report.segments.iter().map(|segment| segment.polls).sum::<u64>(), report.polls);
        prop_assert_eq!(report.segments.iter().map(|segment| segment.control_ticks).sum::<u64>(), report.control_ticks);
    }
}

#[test]
fn absurd_tick_count_and_corrupt_headers_fail_closed() {
    let mut bytes = b"FOBCR01\0".to_vec();
    bytes.extend_from_slice(&u32::MAX.to_le_bytes());
    bytes.resize(28, 0);
    assert!(decode_lossless_bin(&bytes).is_err());
    bytes[0] ^= 0xff;
    assert!(decode_lossless_bin(&bytes).is_err());
}

static NEXT_TEMP_ID: AtomicU64 = AtomicU64::new(0);

struct TempFileGuard {
    path: PathBuf,
}

impl TempFileGuard {
    fn new(label: &str, extension: &str) -> Self {
        let counter = NEXT_TEMP_ID.fetch_add(1, Ordering::Relaxed);
        let pid = std::process::id();
        let path =
            std::env::temp_dir().join(format!("vescpkg_fob_{label}_{pid}_{counter}.{extension}"));
        Self { path }
    }

    fn path(&self) -> &Path {
        &self.path
    }

    fn path_string(&self) -> String {
        self.path.to_string_lossy().into_owned()
    }
}

impl Drop for TempFileGuard {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.path);
    }
}

#[derive(Debug, Deserialize)]
struct ParsedReplayReport {
    history: String,
    sample_count: usize,
    wheel_radius_m: f32,
    rho_body_m: [f32; 3],
    final_regime: String,
    airborne_episodes: u16,
    unloaded_spin_episodes: u16,
    obstacle_episodes_total: u16,
    obstacle_episodes_ge_80ms: u16,
    ticks: Vec<serde_json::Value>,
}

fn run_replay_cli(args: &[&str]) -> Result<ParsedReplayReport, String> {
    let output = Command::new(env!("CARGO_BIN_EXE_vescpkg-fob"))
        .arg("contact-replay")
        .args(args)
        .output()
        .map_err(|err| format!("failed to execute vescpkg-fob: {err}"))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(format!(
            "vescpkg-fob contact-replay exited with {}: {stderr}",
            output.status
        ));
    }
    serde_json::from_slice(&output.stdout)
        .map_err(|err| format!("failed to parse contact-replay JSON stdout: {err}"))
}

fn assert_json_float_close(
    resumed_val: Option<&serde_json::Value>,
    baseline_val: Option<&serde_json::Value>,
    field: &str,
) -> Result<(), TestCaseError> {
    let left = resumed_val
        .and_then(serde_json::Value::as_f64)
        .ok_or_else(|| TestCaseError::fail(format!("missing float `{field}` in resumed tick")))?;
    let right = baseline_val
        .and_then(serde_json::Value::as_f64)
        .ok_or_else(|| TestCaseError::fail(format!("missing float `{field}` in baseline tick")))?;
    prop_assert!(
        (left - right).abs() <= 1.0e-5,
        "float mismatch for `{field}`: resumed={left}, baseline={right}"
    );
    Ok(())
}

fn assert_tick_report_close(
    resumed_tick: &serde_json::Value,
    baseline_tick: &serde_json::Value,
    index_offset: usize,
) -> Result<(), TestCaseError> {
    let resumed_index = resumed_tick
        .get("index")
        .and_then(serde_json::Value::as_u64)
        .ok_or_else(|| TestCaseError::fail("missing `index` in resumed tick"))?;
    let baseline_index = baseline_tick
        .get("index")
        .and_then(serde_json::Value::as_u64)
        .ok_or_else(|| TestCaseError::fail("missing `index` in baseline tick"))?;
    let expected_index = u64::try_from(index_offset)
        .ok()
        .and_then(|off| resumed_index.checked_add(off))
        .ok_or_else(|| TestCaseError::fail("tick index overflow"))?;
    prop_assert_eq!(expected_index, baseline_index, "tick index mismatch");

    for exact_field in [
        "sources",
        "continuous",
        "ts_us",
        "seq",
        "numeric_valid",
        "valid",
        "state_reconstructed",
        "resistance_baseline_valid",
        "regime",
        "flags_bits",
    ] {
        prop_assert_eq!(
            resumed_tick.get(exact_field),
            baseline_tick.get(exact_field),
            "field `{}` mismatch",
            exact_field
        );
    }

    for float_field in [
        "normal_load_g",
        "vertical_support",
        "low_g_unloading",
        "traction_coupling",
        "runaway_spin_score",
        "obstacle_contact",
        "obstacle_memory",
        "slip_fast_mps2",
        "slip_med_mps2",
        "admittance_excess_mps2",
        "kinematics_aid_trust",
    ] {
        assert_json_float_close(
            resumed_tick.get(float_field),
            baseline_tick.get(float_field),
            float_field,
        )?;
    }

    match (
        resumed_tick.get("apparent_mass_ratio"),
        baseline_tick.get("apparent_mass_ratio"),
    ) {
        (Some(serde_json::Value::Null), Some(serde_json::Value::Null)) => {}
        (Some(left_val), Some(right_val)) => {
            assert_json_float_close(Some(left_val), Some(right_val), "apparent_mass_ratio")?;
        }
        (left_val, right_val) => {
            return Err(TestCaseError::fail(format!(
                "apparent_mass_ratio presence mismatch: {left_val:?} vs {right_val:?}"
            )));
        }
    }
    Ok(())
}

fn arb_unit_quat_wxyz() -> BoxedStrategy<[f32; 4]> {
    prop::array::uniform4(-1.0_f32..=1.0)
        .prop_map(|raw| {
            let norm_sq = raw.iter().map(|c| c * c).sum::<f32>();
            if norm_sq > 1.0e-4 {
                let inv = 1.0 / norm_sq.sqrt();
                [raw[0] * inv, raw[1] * inv, raw[2] * inv, raw[3] * inv]
            } else {
                [1.0, 0.0, 0.0, 0.0]
            }
        })
        .boxed()
}

fn arb_replay_latched() -> BoxedStrategy<ReplayJsonLatched> {
    (
        0.05_f32..=2.0,
        0.5_f32..=35.0,
        0.0_f32..=0.015,
        any::<bool>(),
        0.0_f32..=0.015,
        0.0_f32..=0.015,
        prop::option::of(0.5_f32..=35.0),
        prop::option::of(0.5_f32..=35.0),
    )
        .prop_map(
            |(
                accel_norm_min_g,
                f_z_world_max_mps2,
                leading_low_g_s,
                had_non_low_g,
                trailing_low_g_s,
                max_contiguous_low_g_s,
                post_leading_f_z_max_mps2,
                post_self_arm_f_z_max_mps2,
            )| ReplayJsonLatched {
                accel_norm_min_g,
                f_z_world_max_mps2,
                leading_low_g_s,
                had_non_low_g,
                trailing_low_g_s,
                max_contiguous_low_g_s,
                post_leading_f_z_max_mps2,
                post_self_arm_f_z_max_mps2,
            },
        )
        .boxed()
}

#[allow(clippy::struct_excessive_bools)]
#[derive(Debug, Clone)]
struct TickTemplate {
    dt_us: u16,
    eligible: bool,
    imu_valid: bool,
    observer_valid: bool,
    wheelslip_stock: bool,
    is_aided: bool,
    ka_converged: bool,
    any_ahrs_timed_out: bool,
    quat_wxyz: Option<[f32; 4]>,
    accel_g: [f32; 3],
    gyro_rad_s: [f32; 3],
    v_vesc_m_s: f32,
    i_q_meas_a: f32,
    a_free_raw_m_s2: f32,
    propulsion_gain_m_s2_per_a: Option<f32>,
    r_slow_m_s2: f32,
    held_dir: f32,
    latched: Option<ReplayJsonLatched>,
}

fn arb_tick_template() -> BoxedStrategy<TickTemplate> {
    let flags = (
        1_000_u16..=12_000,
        (0_u8..10).prop_map(|v| v < 9),
        (0_u8..20).prop_map(|v| v < 19),
        any::<bool>(),
        (0_u8..8).prop_map(|v| v == 0),
        any::<bool>(),
        any::<bool>(),
        (0_u8..10).prop_map(|v| v == 0),
    );
    let kinematics = (
        prop_oneof![
            9 => arb_unit_quat_wxyz().prop_map(Some),
            1 => Just(None),
        ],
        [-3.0_f32..=3.0, -3.0_f32..=3.0, -0.5_f32..=3.5],
        prop::array::uniform3(-8.0_f32..=8.0),
        -12.0_f32..=12.0,
        -60.0_f32..=60.0,
        -15.0_f32..=15.0,
        prop::option::of(0.01_f32..=0.20),
        -3.0_f32..=3.0,
        -1.0_f32..=1.0,
        prop::option::of(arb_replay_latched()),
    );
    (flags, kinematics)
        .prop_map(|(flag_tuple, kin_tuple)| TickTemplate {
            dt_us: flag_tuple.0,
            eligible: flag_tuple.1,
            imu_valid: flag_tuple.2,
            observer_valid: flag_tuple.3,
            wheelslip_stock: flag_tuple.4,
            is_aided: flag_tuple.5,
            ka_converged: flag_tuple.6,
            any_ahrs_timed_out: flag_tuple.7,
            quat_wxyz: kin_tuple.0,
            accel_g: kin_tuple.1,
            gyro_rad_s: kin_tuple.2,
            v_vesc_m_s: kin_tuple.3,
            i_q_meas_a: kin_tuple.4,
            a_free_raw_m_s2: kin_tuple.5,
            propulsion_gain_m_s2_per_a: kin_tuple.6,
            r_slow_m_s2: kin_tuple.7,
            held_dir: kin_tuple.8,
            latched: kin_tuple.9,
        })
        .boxed()
}

fn arb_split_replay_case() -> BoxedStrategy<(usize, usize, ReplayJsonFixture)> {
    (
        1_usize..=12,
        1_usize..=12,
        0.06_f32..=0.45,
        prop::array::uniform3(-0.25_f32..=0.25),
        0_u32..=1_000_000,
        any::<u16>(),
        any::<bool>(),
    )
        .prop_flat_map(
            |(prefix_len, tail_len, wheel_radius_m, raw_rho, start_ts, start_seq, with_sources)| {
                let total_len = prefix_len + tail_len;
                prop::collection::vec(arb_tick_template(), total_len..=total_len).prop_map(
                    move |templates| {
                        let rho_body_m = raw_rho.map(|axis| axis + 0.0);
                        let mut cursor_ts = start_ts;
                        let mut ticks = Vec::with_capacity(templates.len());
                        for (idx, item) in templates.into_iter().enumerate() {
                            let step_u16 = u16::try_from(idx).unwrap_or(0);
                            let seq = start_seq.wrapping_add(step_u16);
                            cursor_ts = cursor_ts.saturating_add(u32::from(item.dt_us));
                            let sources = with_sources.then_some(SourceTiming {
                                imu_seq: u32::from(step_u16),
                                imu_age_us: 1_200,
                                motor_age_us: 400,
                                generation: 0,
                            });
                            ticks.push(ReplayJsonTick {
                                ts_us: cursor_ts,
                                seq,
                                sources,
                                dt_s: f32::from(item.dt_us) * 1.0e-6,
                                eligible: item.eligible,
                                imu_valid: item.imu_valid,
                                observer_valid: item.observer_valid,
                                wheelslip_stock: item.wheelslip_stock,
                                is_aided: item.is_aided,
                                ka_converged: item.ka_converged,
                                any_ahrs_timed_out: item.any_ahrs_timed_out,
                                quat_wxyz: item.quat_wxyz,
                                accel_g: item.accel_g,
                                gyro_rad_s: item.gyro_rad_s,
                                v_vesc_m_s: item.v_vesc_m_s,
                                i_q_meas_a: item.i_q_meas_a,
                                a_free_raw_m_s2: item.a_free_raw_m_s2,
                                propulsion_gain_m_s2_per_a: item.propulsion_gain_m_s2_per_a,
                                r_slow_m_s2: item.r_slow_m_s2,
                                held_dir: item.held_dir,
                                latched: item.latched,
                                landing_fallback: None,
                            });
                        }
                        let fixture = ReplayJsonFixture {
                            wheel_radius_m,
                            rho_body_m,
                            ticks,
                        };
                        (prefix_len, tail_len, fixture)
                    },
                )
            },
        )
        .boxed()
}

fn baseline_fixture_and_checkpoint() -> &'static (Vec<u8>, serde_json::Value) {
    static BASELINE: OnceLock<(Vec<u8>, serde_json::Value)> = OnceLock::new();
    BASELINE.get_or_init(|| {
        let seed_fixture_file = TempFileGuard::new("ckpt_seed_fixture", "json");
        let seed_ckpt_file = TempFileGuard::new("ckpt_seed_out", "json");
        let seed_fixture = ReplayJsonFixture {
            wheel_radius_m: 0.133,
            rho_body_m: [0.01, -0.02, 0.03],
            ticks: vec![tick(2_000, 1, 0.0), tick(4_000, 2, 0.05)],
        };
        let seed_bytes = serde_json::to_vec(&seed_fixture).expect("serialize seed fixture");
        fs::write(seed_fixture_file.path(), &seed_bytes).expect("write seed fixture");
        let args = vec![
            seed_fixture_file.path_string(),
            "--history".to_owned(),
            "reset".to_owned(),
            "--checkpoint-out".to_owned(),
            seed_ckpt_file.path_string(),
            "--format".to_owned(),
            "json".to_owned(),
        ];
        run_fob_contact_replay(&args).expect("seed replay produces valid checkpoint");
        let ckpt_bytes = fs::read(seed_ckpt_file.path()).expect("read seed checkpoint");
        let ckpt_value: serde_json::Value =
            serde_json::from_slice(&ckpt_bytes).expect("parse seed checkpoint JSON");

        let tail_fixture = ReplayJsonFixture {
            wheel_radius_m: 0.133,
            rho_body_m: [0.01, -0.02, 0.03],
            ticks: vec![tick(6_000, 3, 0.0)],
        };
        let tail_bytes = serde_json::to_vec(&tail_fixture).expect("serialize tail fixture");
        (tail_bytes, ckpt_value)
    })
}

#[derive(Debug, Clone)]
enum CheckpointMutation {
    WrongVersion(u8),
    NonFinite { target: u8, kind: u8 },
    NegativeDuration { target: u8, value: f32 },
    OutOfRange(u8),
    Incoherent(u8),
}

fn arb_checkpoint_mutation() -> BoxedStrategy<CheckpointMutation> {
    prop_oneof![
        prop_oneof![Just(0_u8), 2_u8..=u8::MAX].prop_map(CheckpointMutation::WrongVersion),
        (0_u8..8, 0_u8..4)
            .prop_map(|(target, kind)| CheckpointMutation::NonFinite { target, kind }),
        (0_u8..5, -5.0_f32..=-1.0e-3)
            .prop_map(|(target, value)| CheckpointMutation::NegativeDuration { target, value }),
        (0_u8..8).prop_map(CheckpointMutation::OutOfRange),
        (0_u8..12).prop_map(CheckpointMutation::Incoherent),
    ]
    .boxed()
}

fn non_finite_json_value(kind: u8) -> serde_json::Value {
    match kind {
        0 => serde_json::Value::Null,
        1 => serde_json::json!("NaN"),
        2 => serde_json::json!("Infinity"),
        _ => serde_json::json!(1.0e40_f64),
    }
}

fn apply_checkpoint_mutation(doc: &mut serde_json::Value, mutation: &CheckpointMutation) {
    match mutation {
        CheckpointMutation::WrongVersion(version) => {
            doc["version"] = serde_json::json!(version);
        }
        CheckpointMutation::NonFinite { target, kind } => {
            let bad = non_finite_json_value(*kind);
            match target {
                0 => doc["wheel_radius_m"] = bad,
                1 => doc["rho_body_m"][0] = bad,
                2 => doc["clean_dwell_s"] = bad,
                3 => doc["observer"]["n_z_filt"] = bad,
                4 => doc["observer"]["c_trac"] = bad,
                5 => doc["observer"]["prev_v_board"] = bad,
                6 => doc["observer"]["v_pre_env"] = bad,
                _ => doc["observer"]["a_wheel_f"] = bad,
            }
        }
        CheckpointMutation::NegativeDuration { target, value } => {
            let neg = serde_json::json!(value);
            match target {
                0 => doc["clean_dwell_s"] = neg,
                1 => doc["observer"]["dir_flip_dwell_s"] = neg,
                2 => doc["observer"]["stall_block_dwell_s"] = neg,
                3 => doc["observer"]["clean_grounded_dwell_s"] = neg,
                _ => doc["observer"]["dv_imp"] = neg,
            }
        }
        CheckpointMutation::OutOfRange(case_id) => match case_id {
            0 => doc["wheel_radius_m"] = serde_json::json!(0.01),
            1 => doc["wheel_radius_m"] = serde_json::json!(0.90),
            2 => doc["clean_dwell_s"] = serde_json::json!(0.60),
            3 => doc["observer"]["c_spin"] = serde_json::json!(1.25),
            4 => doc["observer"]["c_trac"] = serde_json::json!(-0.25),
            5 => doc["observer"]["obstacle_contact"] = serde_json::json!(1.5),
            6 => doc["observer"]["obstacle_memory"] = serde_json::json!(-0.1),
            _ => doc["observer"]["clean_grounded_dwell_s"] = serde_json::json!(1.5),
        },
        CheckpointMutation::Incoherent(case_id) => match case_id {
            0 => {
                doc["scoring"] = serde_json::json!(true);
                doc["known"] = serde_json::json!(false);
            }
            1 => {
                doc["scoring"] = serde_json::json!(true);
                doc["clean_dwell_s"] = serde_json::json!(0.1);
            }
            2 => {
                doc["previous"] = serde_json::Value::Null;
                doc["clean_dwell_s"] = serde_json::json!(0.1);
            }
            3 => {
                doc["previous"] = serde_json::Value::Null;
                doc["scoring"] = serde_json::json!(true);
            }
            4 => {
                doc["previous"] = serde_json::Value::Null;
                doc["previous_sources"] = serde_json::json!({
                    "imu_seq": 1,
                    "imu_age_us": 100,
                    "motor_age_us": 100,
                    "generation": 0
                });
            }
            5 => doc["observer"]["prime_state"] = serde_json::json!("Unprimed"),
            6 => doc["observer"]["prev_wheel_radius"] = serde_json::Value::Null,
            7 => doc["observer"]["prev_landing_phase"] = serde_json::json!("InAir"),
            8 => doc["wheel_radius_m"] = serde_json::json!(0.25),
            9 => {
                if let Some(obj) = doc.as_object_mut() {
                    obj.remove("observer");
                }
            }
            10 => doc["observer"] = serde_json::json!({}),
            _ => *doc = serde_json::json!([]),
        },
    }
}

fn arb_any_f32() -> BoxedStrategy<f32> {
    prop_oneof![
        3 => -20.0_f32..=20.0,
        1 => Just(0.0_f32),
        1 => Just(-0.0_f32),
        1 => Just(f32::NAN),
        1 => Just(f32::INFINITY),
        1 => Just(f32::NEG_INFINITY),
        2 => any::<u32>().prop_map(f32::from_bits),
    ]
    .boxed()
}

fn build_orientation(quat_bits: [f32; 4], is_aided: bool) -> ImuOrientationSource {
    let orient = ImuOrientation::from_quaternion(ImuQuaternion::from_components(
        ImuQuaternionW::new(quat_bits[0]),
        ImuQuaternionX::new(quat_bits[1]),
        ImuQuaternionY::new(quat_bits[2]),
        ImuQuaternionZ::new(quat_bits[3]),
    ));
    if is_aided {
        ImuOrientationSource::Aided(KinematicsAidedOrientation::new(orient))
    } else {
        ImuOrientationSource::Unaided(orient)
    }
}

fn arb_realistic_contact_input() -> BoxedStrategy<ContactInput> {
    let gates = (
        0.001_f32..=0.015,
        (0_u8..10).prop_map(|v| v < 9),
        any::<bool>(),
        any::<bool>(),
        any::<bool>(),
        any::<bool>(),
        any::<bool>(),
        0.05_f32..=0.50,
    );
    let motion = (
        arb_unit_quat_wxyz(),
        [-3.0_f32..=3.0, -3.0_f32..=3.0, -0.5_f32..=3.5],
        prop::array::uniform3(-8.0_f32..=8.0),
        prop::array::uniform3(-0.25_f32..=0.25),
        -12.0_f32..=12.0,
        -60.0_f32..=60.0,
        -15.0_f32..=15.0,
        prop::option::of(0.01_f32..=0.20),
        -3.0_f32..=3.0,
        -1.0_f32..=1.0,
    );
    (gates, motion, prop::option::of(arb_replay_latched()))
        .prop_map(|(gate_vals, motion_vals, latched_opt)| {
            let latched = latched_opt.map(|item| LatchedLandingInterval {
                accel_norm_min: AccelerationG::from_g(item.accel_norm_min_g),
                f_z_world_max: Acceleration::from_meters_per_second_squared(
                    item.f_z_world_max_mps2,
                ),
                leading_low_g_s: item.leading_low_g_s,
                had_non_low_g: item.had_non_low_g,
                trailing_low_g_s: item.trailing_low_g_s,
                max_contiguous_low_g_s: item.max_contiguous_low_g_s,
                post_leading_f_z_max: Acceleration::from_meters_per_second_squared(
                    item.post_leading_f_z_max_mps2.unwrap_or(f32::NEG_INFINITY),
                ),
                post_self_arm_f_z_max: Acceleration::from_meters_per_second_squared(
                    item.post_self_arm_f_z_max_mps2.unwrap_or(f32::NEG_INFINITY),
                ),
            });
            ContactInput {
                dt: VescSeconds::from_seconds(gate_vals.0),
                eligible: gate_vals.1,
                observer_valid: gate_vals.2,
                wheelslip_stock: gate_vals.3,
                orientation: build_orientation(motion_vals.0, gate_vals.4),
                accel: BodyAccelG::new(motion_vals.1),
                gyro: BodyGyroRadS::new(motion_vals.2),
                rho_body: BodyLeverArmM::new(motion_vals.3),
                latched,
                landing_fallback: None,
                v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(motion_vals.4)),
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(motion_vals.5)),
                a_free_raw: Acceleration::from_meters_per_second_squared(motion_vals.6),
                propulsion_gain: motion_vals.7.and_then(PropulsionGain::try_new),
                ka_converged: gate_vals.5,
                wheel_radius: WheelRadius::try_new(gate_vals.7).unwrap_or(WheelRadius::DEFAULT),
                r_slow: Acceleration::from_meters_per_second_squared(motion_vals.8),
                held_dir: HeldDirection::clamped(motion_vals.9),
                any_ahrs_timed_out: gate_vals.6,
            }
        })
        .boxed()
}

fn arb_wild_contact_input() -> BoxedStrategy<ContactInput> {
    let gates = (
        arb_any_f32(),
        any::<bool>(),
        any::<bool>(),
        any::<bool>(),
        any::<bool>(),
        any::<bool>(),
        any::<bool>(),
        arb_any_f32(),
    );
    let motion = (
        prop::array::uniform4(arb_any_f32()),
        prop::array::uniform3(arb_any_f32()),
        prop::array::uniform3(arb_any_f32()),
        prop::array::uniform3(arb_any_f32()),
        arb_any_f32(),
        arb_any_f32(),
        arb_any_f32(),
        arb_any_f32(),
        arb_any_f32(),
        arb_any_f32(),
    );
    let landing = (
        prop::option::of((
            arb_any_f32(),
            arb_any_f32(),
            arb_any_f32(),
            any::<bool>(),
            arb_any_f32(),
            arb_any_f32(),
            arb_any_f32(),
            arb_any_f32(),
        )),
        prop::option::of((arb_any_f32(), arb_any_f32())),
    );
    (gates, motion, landing)
        .prop_map(|(gate_vals, motion_vals, (latched_opt, fallback_opt))| {
            let latched = latched_opt.map(|item| LatchedLandingInterval {
                accel_norm_min: AccelerationG::from_g(item.0),
                f_z_world_max: Acceleration::from_meters_per_second_squared(item.1),
                leading_low_g_s: item.2,
                had_non_low_g: item.3,
                trailing_low_g_s: item.4,
                max_contiguous_low_g_s: item.5,
                post_leading_f_z_max: Acceleration::from_meters_per_second_squared(item.6),
                post_self_arm_f_z_max: Acceleration::from_meters_per_second_squared(item.7),
            });
            let landing_fallback = fallback_opt.and_then(|(norm_g, fz)| {
                LandingSample::try_new(
                    AccelerationG::from_g(norm_g),
                    Acceleration::from_meters_per_second_squared(fz),
                )
            });
            ContactInput {
                dt: VescSeconds::from_seconds(gate_vals.0),
                eligible: gate_vals.1,
                observer_valid: gate_vals.2,
                wheelslip_stock: gate_vals.3,
                orientation: build_orientation(motion_vals.0, gate_vals.4),
                accel: BodyAccelG::new(motion_vals.1),
                gyro: BodyGyroRadS::new(motion_vals.2),
                rho_body: BodyLeverArmM::new(motion_vals.3),
                latched,
                landing_fallback,
                v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(motion_vals.4)),
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(motion_vals.5)),
                a_free_raw: Acceleration::from_meters_per_second_squared(motion_vals.6),
                propulsion_gain: PropulsionGain::try_new(motion_vals.7),
                ka_converged: gate_vals.5,
                wheel_radius: WheelRadius::try_new(gate_vals.7).unwrap_or(WheelRadius::DEFAULT),
                r_slow: Acceleration::from_meters_per_second_squared(motion_vals.8),
                held_dir: HeldDirection::clamped(motion_vals.9),
                any_ahrs_timed_out: gate_vals.6,
            }
        })
        .boxed()
}

fn arb_contact_input() -> BoxedStrategy<ContactInput> {
    prop_oneof![
        2 => arb_realistic_contact_input(),
        1 => arb_wild_contact_input(),
    ]
    .boxed()
}

fn assert_contact_output_bounded(
    output: &ContactOutput,
    step_idx: usize,
) -> Result<(), TestCaseError> {
    for (name, ratio) in [
        ("vertical_support", output.vertical_support),
        ("low_g_unloading", output.low_g_unloading),
        ("traction_coupling", output.traction_coupling),
        ("runaway_spin_score", output.runaway_spin_score),
        ("obstacle_contact", output.obstacle_contact),
        ("obstacle_memory", output.obstacle_memory),
        ("kinematics_aid_trust", output.kinematics_aid_trust),
    ] {
        let scalar = ratio.as_ratio();
        prop_assert!(
            scalar.is_finite() && (0.0..=1.0).contains(&scalar),
            "step {step_idx} ratio `{name}` out of [0.0, 1.0]: {scalar}"
        );
    }
    if let Some(mass_ratio) = output.apparent_mass_ratio {
        let scalar = mass_ratio.as_ratio();
        prop_assert!(
            scalar.is_finite()
                && (ApparentMassRatio::MIN..=ApparentMassRatio::MAX).contains(&scalar),
            "step {step_idx} apparent_mass_ratio out of bounds: {scalar}"
        );
    }
    Ok(())
}

fn verify_split_replay_equivalence(
    prefix_len: usize,
    tail_len: usize,
    full_fixture: &ReplayJsonFixture,
) -> Result<(), TestCaseError> {
    let full_file = TempFileGuard::new("split_full", "json");
    let head_file = TempFileGuard::new("split_head", "json");
    let tail_file = TempFileGuard::new("split_tail", "json");
    let checkpoint_file = TempFileGuard::new("split_ckpt", "json");

    let head_fixture = ReplayJsonFixture {
        wheel_radius_m: full_fixture.wheel_radius_m,
        rho_body_m: full_fixture.rho_body_m,
        ticks: full_fixture.ticks[..prefix_len].to_vec(),
    };
    let tail_fixture = ReplayJsonFixture {
        wheel_radius_m: full_fixture.wheel_radius_m,
        rho_body_m: full_fixture.rho_body_m,
        ticks: full_fixture.ticks[prefix_len..].to_vec(),
    };

    for (guard, fixture) in [
        (&full_file, full_fixture),
        (&head_file, &head_fixture),
        (&tail_file, &tail_fixture),
    ] {
        let encoded = serde_json::to_vec(fixture)
            .map_err(|err| TestCaseError::fail(format!("serialize fixture: {err}")))?;
        fs::write(guard.path(), encoded)
            .map_err(|err| TestCaseError::fail(format!("write fixture: {err}")))?;
    }

    let continuous = run_replay_cli(&[
        &full_file.path_string(),
        "--history",
        "reset",
        "--format",
        "json",
        "--json",
    ])
    .map_err(TestCaseError::fail)?;
    let first_stage = run_replay_cli(&[
        &head_file.path_string(),
        "--history",
        "reset",
        "--checkpoint-out",
        &checkpoint_file.path_string(),
        "--format",
        "json",
        "--json",
    ])
    .map_err(TestCaseError::fail)?;
    let second_stage = run_replay_cli(&[
        &tail_file.path_string(),
        "--history",
        "checkpoint",
        "--checkpoint-in",
        &checkpoint_file.path_string(),
        "--format",
        "json",
        "--json",
    ])
    .map_err(TestCaseError::fail)?;

    assert_split_report_summary(
        prefix_len,
        tail_len,
        &continuous,
        &first_stage,
        &second_stage,
    )?;
    for (resumed_tick, baseline_tick) in second_stage
        .ticks
        .iter()
        .zip(&continuous.ticks[prefix_len..])
    {
        assert_tick_report_close(resumed_tick, baseline_tick, prefix_len)?;
    }
    Ok(())
}

fn assert_split_report_summary(
    prefix_len: usize,
    tail_len: usize,
    continuous: &ParsedReplayReport,
    first_stage: &ParsedReplayReport,
    second_stage: &ParsedReplayReport,
) -> Result<(), TestCaseError> {
    prop_assert_eq!(continuous.history.as_str(), "reset");
    prop_assert_eq!(first_stage.history.as_str(), "reset");
    prop_assert_eq!(second_stage.history.as_str(), "checkpoint");
    prop_assert_eq!(continuous.sample_count, prefix_len + tail_len);
    prop_assert_eq!(first_stage.sample_count, prefix_len);
    prop_assert_eq!(second_stage.sample_count, tail_len);
    prop_assert_eq!(
        second_stage.wheel_radius_m.to_bits(),
        continuous.wheel_radius_m.to_bits()
    );
    prop_assert_eq!(
        second_stage.rho_body_m.map(f32::to_bits),
        continuous.rho_body_m.map(f32::to_bits)
    );
    prop_assert_eq!(
        second_stage.final_regime.as_str(),
        continuous.final_regime.as_str()
    );
    prop_assert_eq!(
        first_stage.airborne_episodes + second_stage.airborne_episodes,
        continuous.airborne_episodes
    );
    prop_assert_eq!(
        first_stage.unloaded_spin_episodes + second_stage.unloaded_spin_episodes,
        continuous.unloaded_spin_episodes
    );
    prop_assert_eq!(
        first_stage.obstacle_episodes_total + second_stage.obstacle_episodes_total,
        continuous.obstacle_episodes_total
    );
    prop_assert_eq!(
        first_stage.obstacle_episodes_ge_80ms + second_stage.obstacle_episodes_ge_80ms,
        continuous.obstacle_episodes_ge_80ms
    );
    prop_assert_eq!(second_stage.ticks.len(), tail_len);
    prop_assert_eq!(continuous.ticks.len(), prefix_len + tail_len);
    Ok(())
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 64, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn split_replay_with_checkpoint_matches_continuous_reset_replay(
        (prefix_len, tail_len, full_fixture) in arb_split_replay_case()
    ) {
        verify_split_replay_equivalence(prefix_len, tail_len, &full_fixture)?;
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 128, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn mutated_checkpoint_json_is_rejected_without_panicking(mutation in arb_checkpoint_mutation()) {
        let (fixture_bytes, baseline_ckpt) = baseline_fixture_and_checkpoint();
        let mut mutated = baseline_ckpt.clone();
        apply_checkpoint_mutation(&mut mutated, &mutation);

        let fixture_file = TempFileGuard::new("bad_ckpt_fixture", "json");
        let ckpt_file = TempFileGuard::new("bad_ckpt_payload", "json");
        fs::write(fixture_file.path(), fixture_bytes).expect("write fixture");
        fs::write(
            ckpt_file.path(),
            serde_json::to_vec(&mutated).expect("serialize mutated checkpoint"),
        )
        .expect("write mutated checkpoint");

        let args = vec![
            fixture_file.path_string(),
            "--history".to_owned(),
            "checkpoint".to_owned(),
            "--checkpoint-in".to_owned(),
            ckpt_file.path_string(),
            "--format".to_owned(),
            "json".to_owned(),
        ];
        let result = run_fob_contact_replay(&args);
        let err = result.expect_err("mutated checkpoint payload must be rejected");
        let is_expected_err = matches!(err, FobError::Json { .. } | FobError::Checkpoint(_));
        prop_assert!(is_expected_err, "unexpected error variant: {err}");
    }

    #[test]
    fn arbitrary_utf8_checkpoint_payload_is_rejected_without_panicking(raw_ckpt in any::<String>()) {
        let (fixture_bytes, _) = baseline_fixture_and_checkpoint();
        let fixture_file = TempFileGuard::new("utf8_ckpt_fixture", "json");
        let ckpt_file = TempFileGuard::new("utf8_ckpt_payload", "json");
        fs::write(fixture_file.path(), fixture_bytes).expect("write fixture");
        fs::write(ckpt_file.path(), raw_ckpt.as_bytes()).expect("write arbitrary checkpoint");

        let args = vec![
            fixture_file.path_string(),
            "--history".to_owned(),
            "checkpoint".to_owned(),
            "--checkpoint-in".to_owned(),
            ckpt_file.path_string(),
            "--format".to_owned(),
            "json".to_owned(),
        ];
        let result = run_fob_contact_replay(&args);
        let err = result.expect_err("arbitrary UTF-8 checkpoint must be rejected");
        let is_expected_err = matches!(err, FobError::Json { .. } | FobError::Checkpoint(_));
        prop_assert!(is_expected_err, "unexpected error variant: {err}");
    }

    #[test]
    fn trail_contact_observer_ratios_remain_finite_and_bounded(
        sequence in prop::collection::vec(arb_contact_input(), 1..=24)
    ) {
        let mut observer = TrailContactObserver::new();
        for (step_idx, input) in sequence.iter().enumerate() {
            let output = observer.step(input);
            assert_contact_output_bounded(&output, step_idx)?;
        }
    }
}
