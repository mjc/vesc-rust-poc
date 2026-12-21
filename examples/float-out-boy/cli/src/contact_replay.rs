//! Offline replay for 54 B Profile 2 CCM dumps and lossless fixtures.

#![expect(
    missing_docs,
    reason = "The public replay schema preserves established capture field names and formats."
)]

use std::fs;
use std::path::{Path, PathBuf};

use float_out_boy_protocol::trail::WheelRadius;
use float_out_boy_protocol::trail_contact::{
    TRAIL_CONTACT_HEADER_BYTES, TRAIL_CONTACT_SAMPLE_BYTES, TrailContactHeaderV1,
    TrailContactSampleFlags, TrailContactSampleV1, TrailContactTelemetryV1,
};
use serde::{Deserialize, Serialize};
use vescpkg_rs::{Acceleration, AccelerationG, Current, PropulsionGain, Speed, VescSeconds};
use vescpkg_rs::{
    BodyAccelG, BodyGyroRadS, DirectionalMotorCurrent, ImuAcceleration, ImuAccelerationX,
    ImuAccelerationY, ImuAccelerationZ, ImuOrientation, ImuQuaternion, ImuQuaternionW,
    ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ, VehicleSpeed, accel_norm_and_fz_world,
};

use crate::FobError;
use crate::trail::checkpoint::{CheckpointError, ObserverState};
use crate::trail::contact::{
    ApparentMassRatio, ContactInput, ContactOutput, HeldDirection, TrailContactObserver,
    TrailContactTelemetryAccumulator,
};
use crate::trail::landing::LandingSample;
use crate::trail::math::{
    BodyLeverArmM, ImuOrientationSource, KinematicsAidedOrientation, LatchedLandingInterval,
};

const DEFAULT_WHEEL_RADIUS_M: f32 = 0.133;
const LOSSLESS_BIN_MAGIC: &[u8; 8] = b"FOBCR01\0";
const LOSSLESS_BIN_HEADER_LEN: usize = 28;
const LOSSLESS_BIN_TICK_LEN: usize = 104;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReplayFormat {
    Auto,
    Ccm,
    Json,
    Bin,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ResolvedReplayFormat {
    Ccm,
    Json,
    Bin,
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
enum History {
    Reset,
    Partial,
    Checkpoint,
}

#[derive(Deserialize)]
struct RawCheckpoint {
    version: u8,
    wheel_radius_m: f32,
    rho_body_m: [f32; 3],
    previous: Option<(u16, u32)>,
    previous_sources: Option<SourceTiming>,
    clean_dwell_s: f32,
    known: bool,
    scoring: bool,
    observer: ObserverState,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawCheckpoint")]
struct Checkpoint {
    version: u8,
    wheel_radius_m: f32,
    rho_body_m: [f32; 3],
    previous: Option<(u16, u32)>,
    previous_sources: Option<SourceTiming>,
    clean_dwell_s: f32,
    known: bool,
    scoring: bool,
    observer: ObserverState,
}

impl TryFrom<RawCheckpoint> for Checkpoint {
    type Error = CheckpointError;

    fn try_from(raw: RawCheckpoint) -> Result<Self, Self::Error> {
        if raw.version != 1 {
            return Err(CheckpointError::UnsupportedVersion(raw.version));
        }
        if WheelRadius::try_new(raw.wheel_radius_m).is_none() {
            return Err(CheckpointError::InvalidWheelRadius);
        }
        if !raw.rho_body_m.iter().all(|axis| axis.is_finite()) {
            return Err(CheckpointError::NonFiniteField {
                field: "rho_body_m",
            });
        }
        if !raw.clean_dwell_s.is_finite() {
            return Err(CheckpointError::NonFiniteField {
                field: "clean_dwell_s",
            });
        }
        if raw.clean_dwell_s < 0.0 {
            return Err(CheckpointError::NegativeField {
                field: "clean_dwell_s",
            });
        }
        if raw.clean_dwell_s > 0.52 {
            return Err(CheckpointError::OutOfRange {
                field: "clean_dwell_s",
            });
        }
        raw.observer.validate()?;
        if raw.previous.is_none()
            && (raw.previous_sources.is_some() || raw.scoring || raw.clean_dwell_s != 0.0)
        {
            return Err(CheckpointError::IncoherentState {
                reason: "checkpoint without previous sample cannot carry sources, dwell, or active scoring",
            });
        }
        if raw.scoring && (!raw.known || raw.clean_dwell_s < 0.5) {
            return Err(CheckpointError::IncoherentState {
                reason: "scoring checkpoint requires known state and >= 0.5 s clean dwell",
            });
        }
        if raw.observer.is_unprimed() && (raw.scoring || raw.clean_dwell_s != 0.0) {
            return Err(CheckpointError::IncoherentState {
                reason: "unprimed observer checkpoint cannot have active scoring or clean dwell",
            });
        }
        Ok(Self {
            version: raw.version,
            wheel_radius_m: raw.wheel_radius_m,
            rho_body_m: raw.rho_body_m,
            previous: raw.previous,
            previous_sources: raw.previous_sources,
            clean_dwell_s: raw.clean_dwell_s,
            known: raw.known,
            scoring: raw.scoring,
            observer: raw.observer,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ReplayHistory {
    Reset,
    Partial,
    Checkpoint { input_path: PathBuf },
}

impl ReplayHistory {
    const fn kind(&self) -> History {
        match self {
            Self::Reset => History::Reset,
            Self::Partial => History::Partial,
            Self::Checkpoint { .. } => History::Checkpoint,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReplayOutputFormat {
    Summary,
    Json,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ReplayOptions {
    history: ReplayHistory,
    checkpoint_out: Option<PathBuf>,
    input_path: PathBuf,
    format: ReplayFormat,
    header_path: Option<PathBuf>,
    wheel_radius_override: Option<WheelRadius>,
    rho_body_override: Option<BodyLeverArmM>,
    output_format: ReplayOutputFormat,
}

impl ReplayOptions {
    #[must_use]
    pub fn input_path(&self) -> &Path {
        &self.input_path
    }

    #[must_use]
    pub const fn format(&self) -> ReplayFormat {
        self.format
    }

    #[must_use]
    pub fn header_path(&self) -> Option<&Path> {
        self.header_path.as_deref()
    }

    #[must_use]
    pub const fn history(&self) -> &ReplayHistory {
        &self.history
    }

    #[must_use]
    pub fn checkpoint_out(&self) -> Option<&Path> {
        self.checkpoint_out.as_deref()
    }

    #[must_use]
    pub const fn wheel_radius_override(&self) -> Option<WheelRadius> {
        self.wheel_radius_override
    }

    #[must_use]
    pub const fn rho_body_override(&self) -> Option<BodyLeverArmM> {
        self.rho_body_override
    }

    #[must_use]
    pub const fn output_format(&self) -> ReplayOutputFormat {
        self.output_format
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ReplayJsonLatched {
    pub accel_norm_min_g: f32,
    pub f_z_world_max_mps2: f32,
    pub leading_low_g_s: f32,
    pub had_non_low_g: bool,
    pub trailing_low_g_s: f32,
    pub max_contiguous_low_g_s: f32,
    pub post_leading_f_z_max_mps2: Option<f32>,
    pub post_self_arm_f_z_max_mps2: Option<f32>,
}

const fn default_true() -> bool {
    true
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[expect(
    clippy::struct_excessive_bools,
    reason = "This fixture mirrors the established JSON input schema."
)]
pub struct ReplayJsonTick {
    #[serde(default)]
    pub ts_us: u32,
    #[serde(default)]
    pub seq: u16,
    /// Absent in the original CCM and FOBCR01 formats.
    #[serde(default)]
    pub sources: Option<SourceTiming>,
    pub dt_s: f32,
    pub eligible: bool,
    #[serde(default = "default_true")]
    pub imu_valid: bool,
    pub observer_valid: bool,
    pub wheelslip_stock: bool,
    pub is_aided: bool,
    pub ka_converged: bool,
    #[serde(default)]
    pub any_ahrs_timed_out: bool,
    pub quat_wxyz: Option<[f32; 4]>,
    pub accel_g: [f32; 3],
    pub gyro_rad_s: [f32; 3],
    pub v_vesc_m_s: f32,
    pub i_q_meas_a: f32,
    pub a_free_raw_m_s2: f32,
    pub propulsion_gain_m_s2_per_a: Option<f32>,
    pub r_slow_m_s2: f32,
    pub held_dir: f32,
    pub latched: Option<ReplayJsonLatched>,
    pub landing_fallback: Option<[f32; 2]>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ReplayJsonFixture {
    pub wheel_radius_m: f32,
    #[serde(default)]
    pub rho_body_m: [f32; 3],
    pub ticks: Vec<ReplayJsonTick>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SourceTiming {
    pub imu_seq: u32,
    pub imu_age_us: u32,
    pub motor_age_us: u32,
    pub generation: u32,
}

#[derive(Debug, Clone, Serialize)]
#[expect(
    clippy::struct_excessive_bools,
    reason = "This report preserves separately meaningful replay result flags."
)]
pub struct ReplayTickReport {
    pub index: usize,
    pub sources: Option<SourceTiming>,
    pub continuous: bool,
    pub ts_us: u32,
    pub seq: u16,
    /// Whether the observer produced a numerically valid output for this sample.
    pub numeric_valid: bool,
    /// Whether this sample is eligible for event scoring, including reconstructed state.
    pub valid: bool,
    /// Whether replay has established enough clean history to reconstruct the
    /// long-lived resistance baseline from this capture alone.
    pub state_reconstructed: bool,
    /// Whether the observer's resistance baseline is valid at this sample.
    pub resistance_baseline_valid: bool,
    pub regime: String,
    pub flags_bits: u16,
    pub normal_load_g: f32,
    pub vertical_support: f32,
    pub low_g_unloading: f32,
    pub traction_coupling: f32,
    pub runaway_spin_score: f32,
    pub obstacle_contact: f32,
    pub obstacle_memory: f32,
    pub slip_fast_mps2: f32,
    pub slip_med_mps2: f32,
    pub admittance_excess_mps2: f32,
    pub apparent_mass_ratio: Option<f32>,
    pub kinematics_aid_trust: f32,
}

#[derive(Debug, Clone, Serialize)]
pub struct ReplayReport {
    history: History,
    pub sample_count: usize,
    pub wheel_radius_m: f32,
    pub rho_body_m: [f32; 3],
    pub final_regime: String,
    pub airborne_episodes: u16,
    pub unloaded_spin_episodes: u16,
    pub obstacle_episodes_total: u16,
    pub obstacle_episodes_ge_80ms: u16,
    pub ticks: Vec<ReplayTickReport>,
}

/// Run offline contact replay from parsed command-line arguments.
///
/// # Errors
///
/// Returns an error when an input, header, checkpoint, or output cannot be read, decoded,
/// processed, or written.
pub fn run_fob_contact_replay(args: &[String]) -> Result<(), FobError> {
    let opts = parse_args(args)?;
    let bytes = fs::read(&opts.input_path).map_err(|err| {
        FobError::io(
            format!("failed to read `{}`", opts.input_path.display()),
            err,
        )
    })?;
    let header_override = match &opts.header_path {
        Some(path) => {
            let hdr_bytes = fs::read(path)
                .map_err(|err| FobError::io(format!("failed to read `{}`", path.display()), err))?;
            Some(
                TrailContactHeaderV1::decode_response(&hdr_bytes)
                    .map_err(|err| FobError::trail_contact("failed to decode header", err))?,
            )
        }
        None => None,
    };

    let (mut fixture_radius, mut fixture_rho, ticks) =
        decode_replay_input(&bytes, opts.format, &opts.input_path, header_override)?;
    if let Some(radius) = opts.wheel_radius_override {
        fixture_radius = radius.as_meters();
    }
    if let Some(rho) = opts.rho_body_override {
        fixture_rho = rho.as_array();
    }

    let checkpoint = match &opts.history {
        ReplayHistory::Checkpoint { input_path } => {
            let bytes = fs::read(input_path).map_err(|err| {
                FobError::io(
                    format!("failed to read checkpoint `{}`", input_path.display()),
                    err,
                )
            })?;
            Some(serde_json::from_slice(&bytes).map_err(|err| {
                FobError::json(
                    format!("invalid checkpoint `{}`", input_path.display()),
                    err,
                )
            })?)
        }
        ReplayHistory::Reset | ReplayHistory::Partial => None,
    };
    let (report, next) = replay_history(
        &ticks,
        fixture_radius,
        fixture_rho,
        opts.history.kind(),
        checkpoint,
    )?;
    if let Some(path) = &opts.checkpoint_out {
        let bytes = serde_json::to_vec(&next)
            .map_err(|err| FobError::json("failed to encode checkpoint JSON", err))?;
        fs::write(path, bytes).map_err(|err| {
            FobError::io(
                format!("failed to write checkpoint `{}`", path.display()),
                err,
            )
        })?;
    }
    match opts.output_format {
        ReplayOutputFormat::Json => {
            let json = serde_json::to_string_pretty(&report)
                .map_err(|err| FobError::json("failed to encode replay JSON", err))?;
            println!("{json}");
        }
        ReplayOutputFormat::Summary => {
            println!(
                "replayed {} ticks (wheel_radius_m={:.4}, rho_body_m={:?}) -> final={}, air={}, spin={}, obstacle={} (ge_80ms={})",
                report.sample_count,
                report.wheel_radius_m,
                report.rho_body_m,
                report.final_regime,
                report.airborne_episodes,
                report.unloaded_spin_episodes,
                report.obstacle_episodes_total,
                report.obstacle_episodes_ge_80ms,
            );
        }
    }
    Ok(())
}

fn parse_wheel_radius_arg(raw: &str) -> Result<WheelRadius, FobError> {
    let val = raw
        .parse::<f32>()
        .map_err(|err| FobError::parse_float("invalid --wheel-radius-m", err))?;
    WheelRadius::try_new(val)
        .ok_or_else(|| FobError::invalid_input(format!("invalid --wheel-radius-m `{val}`")))
}

fn parse_rho_body_arg(raw: &str) -> Result<BodyLeverArmM, FobError> {
    let parts: Vec<&str> = raw.split(',').collect();
    let [raw_x, raw_y, raw_z] = parts.as_slice() else {
        return Err(FobError::invalid_input(
            "--rho-body expects three comma-separated floats",
        ));
    };
    let x = raw_x
        .trim()
        .parse::<f32>()
        .map_err(|err| FobError::parse_float("invalid rho_x", err))?;
    let y = raw_y
        .trim()
        .parse::<f32>()
        .map_err(|err| FobError::parse_float("invalid rho_y", err))?;
    let z = raw_z
        .trim()
        .parse::<f32>()
        .map_err(|err| FobError::parse_float("invalid rho_z", err))?;
    let lever_arm = BodyLeverArmM::new([x, y, z]);
    if !lever_arm.is_finite() {
        return Err(FobError::invalid_input("--rho-body values must be finite"));
    }
    Ok(lever_arm)
}

fn parse_format_arg(raw: Option<&str>) -> Result<ReplayFormat, FobError> {
    match raw {
        Some("auto") => Ok(ReplayFormat::Auto),
        Some("ccm") => Ok(ReplayFormat::Ccm),
        Some("json") => Ok(ReplayFormat::Json),
        Some("bin") => Ok(ReplayFormat::Bin),
        Some(other) => Err(FobError::invalid_input(format!(
            "unknown --format `{other}`"
        ))),
        None => Err(FobError::invalid_input(
            "--format requires auto|ccm|json|bin",
        )),
    }
}

fn parse_history_arg(raw: Option<&str>) -> Result<History, FobError> {
    match raw {
        Some("reset") => Ok(History::Reset),
        Some("partial") => Ok(History::Partial),
        Some("checkpoint") => Ok(History::Checkpoint),
        _ => Err(FobError::invalid_input(
            "expected --history reset|partial|checkpoint",
        )),
    }
}

fn parse_args(args: &[String]) -> Result<ReplayOptions, FobError> {
    let mut input_path: Option<PathBuf> = None;
    let mut format = ReplayFormat::Auto;
    let mut header_path = None;
    let mut wheel_radius_override = None;
    let mut rho_body_override = None;
    let mut history_kind = History::Partial;
    let mut checkpoint_in: Option<PathBuf> = None;
    let mut checkpoint_out: Option<PathBuf> = None;
    let mut output_format = ReplayOutputFormat::Summary;

    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--history" => {
                history_kind = parse_history_arg(iter.next().map(String::as_str))?;
            }
            flag @ ("--checkpoint-in" | "--checkpoint-out") => {
                let path = PathBuf::from(
                    iter.next()
                        .ok_or_else(|| FobError::invalid_input("missing checkpoint path"))?,
                );
                if flag == "--checkpoint-in" {
                    checkpoint_in = Some(path);
                } else {
                    checkpoint_out = Some(path);
                }
            }
            "--format" => {
                format = parse_format_arg(iter.next().map(String::as_str))?;
            }
            "--header" => {
                let path = iter
                    .next()
                    .ok_or_else(|| FobError::invalid_input("--header requires path"))?;
                header_path = Some(PathBuf::from(path));
            }
            "--wheel-radius-m" => {
                let raw = iter
                    .next()
                    .ok_or_else(|| FobError::invalid_input("--wheel-radius-m requires float"))?;
                wheel_radius_override = Some(parse_wheel_radius_arg(raw)?);
            }
            "--rho-body" => {
                let raw = iter
                    .next()
                    .ok_or_else(|| FobError::invalid_input("--rho-body requires x,y,z"))?;
                rho_body_override = Some(parse_rho_body_arg(raw)?);
            }
            "--json" => output_format = ReplayOutputFormat::Json,
            flag if flag.starts_with("--") => {
                return Err(FobError::invalid_input(format!("unknown flag `{flag}`")));
            }
            path_arg => {
                if input_path.is_some() {
                    return Err(FobError::invalid_input(format!(
                        "unexpected extra positional arg `{path_arg}`"
                    )));
                }
                input_path = Some(PathBuf::from(path_arg));
            }
        }
    }

    let input_path = input_path.ok_or_else(|| {
        FobError::invalid_input(
            "usage: vescpkg-fob contact-replay <INPUT> [--history partial|reset|checkpoint] [--checkpoint-in PATH] [--checkpoint-out PATH] [--format auto|ccm|json|bin] [--header HDR] [--wheel-radius-m R] [--rho-body X,Y,Z] [--json]",
        )
    })?;
    let history = match (history_kind, checkpoint_in) {
        (History::Checkpoint, Some(path)) => ReplayHistory::Checkpoint { input_path: path },
        (History::Reset, None) => ReplayHistory::Reset,
        (History::Partial, None) => ReplayHistory::Partial,
        _ => {
            return Err(FobError::invalid_input(
                "--history checkpoint requires --checkpoint-in and vice versa",
            ));
        }
    };
    if checkpoint_out.as_ref() == Some(&input_path) {
        return Err(FobError::invalid_input("cannot overwrite capture"));
    }
    Ok(ReplayOptions {
        history,
        checkpoint_out,
        input_path,
        format,
        header_path,
        wheel_radius_override,
        rho_body_override,
        output_format,
    })
}

/// Decode CCM, JSON, or lossless binary replay input.
///
/// # Errors
///
/// Returns an error when the selected format is malformed or incompatible with its header.
pub fn decode_replay_input(
    bytes: &[u8],
    format: ReplayFormat,
    path: &Path,
    header_override: Option<TrailContactHeaderV1>,
) -> Result<(f32, [f32; 3], Vec<ReplayJsonTick>), crate::FobError> {
    let resolved = match format {
        ReplayFormat::Auto => {
            if path
                .extension()
                .is_some_and(|ext| ext.eq_ignore_ascii_case("json"))
            {
                ResolvedReplayFormat::Json
            } else if bytes.starts_with(LOSSLESS_BIN_MAGIC) {
                ResolvedReplayFormat::Bin
            } else {
                ResolvedReplayFormat::Ccm
            }
        }
        ReplayFormat::Ccm => ResolvedReplayFormat::Ccm,
        ReplayFormat::Json => ResolvedReplayFormat::Json,
        ReplayFormat::Bin => ResolvedReplayFormat::Bin,
    };

    match resolved {
        ResolvedReplayFormat::Json => {
            let parsed: ReplayJsonFixture = serde_json::from_slice(bytes)
                .map_err(|err| FobError::json("failed to parse JSON replay fixture", err))?;
            Ok((parsed.wheel_radius_m, parsed.rho_body_m, parsed.ticks))
        }
        ResolvedReplayFormat::Bin => decode_lossless_bin(bytes),
        ResolvedReplayFormat::Ccm => decode_ccm_bytes(bytes, header_override),
    }
}

fn decode_ccm_bytes(
    bytes: &[u8],
    header_override: Option<TrailContactHeaderV1>,
) -> Result<(f32, [f32; 3], Vec<ReplayJsonTick>), FobError> {
    let (header, sample_bytes) = if let Some(hdr) = header_override {
        (Some(hdr), bytes)
    } else if let Some((prefix, rest)) = bytes.split_first_chunk::<TRAIL_CONTACT_HEADER_BYTES>()
        && let Ok(hdr) = TrailContactHeaderV1::decode_response(prefix)
    {
        (Some(hdr), rest)
    } else {
        (None, bytes)
    };

    let chunks = match sample_bytes.as_chunks::<TRAIL_CONTACT_SAMPLE_BYTES>() {
        (chunks, []) if !chunks.is_empty() => chunks,
        _ => {
            return Err(FobError::invalid_input(format!(
                "CCM sample payload length {} is invalid (must be non-zero multiple of {TRAIL_CONTACT_SAMPLE_BYTES})",
                sample_bytes.len()
            )));
        }
    };

    let wheel_radius_m = header.map_or(DEFAULT_WHEEL_RADIUS_M, |h| h.wheel_radius_m);
    let rho_body_m = header.map_or([0.0; 3], |h| h.rho_body_m);

    let mut ticks = Vec::with_capacity(chunks.len());
    for chunk in chunks {
        let sample = TrailContactSampleV1::decode(chunk).map_err(|err| {
            FobError::trail_contact("failed to decode 54 B TrailContactSampleV1", err)
        })?;
        ticks.push(sample_v1_to_replay_tick(sample));
    }
    Ok((wheel_radius_m, rho_body_m, ticks))
}

fn sample_v1_to_replay_tick(sample: TrailContactSampleV1) -> ReplayJsonTick {
    let dt_s = sample.dt_s().unwrap_or(0.0);
    let latched = sample.latched.map(|l| ReplayJsonLatched {
        accel_norm_min_g: l.accel_norm_min_g.unwrap_or(f32::NAN),
        f_z_world_max_mps2: l.f_z_world_max_mps2.unwrap_or(f32::NEG_INFINITY),
        leading_low_g_s: f32::from(l.leading_low_g_us.unwrap_or(0)) * 1.0e-6,
        had_non_low_g: l.had_non_low_g,
        trailing_low_g_s: f32::from(l.trailing_low_g_us.unwrap_or(0)) * 1.0e-6,
        max_contiguous_low_g_s: f32::from(l.max_contiguous_low_g_us.unwrap_or(0)) * 1.0e-6,
        post_leading_f_z_max_mps2: l.post_leading_f_z_max_mps2,
        post_self_arm_f_z_max_mps2: l.post_self_arm_f_z_max_mps2,
    });
    let landing_fallback = sample
        .landing_fallback
        .and_then(|fb| Some([fb.accel_norm_min_g?, fb.f_z_world_max_mps2?]));

    ReplayJsonTick {
        ts_us: sample.ts_us,
        seq: sample.seq,
        sources: None,
        dt_s,
        eligible: sample.flags.contains(TrailContactSampleFlags::ELIGIBLE),
        imu_valid: sample.flags.contains(TrailContactSampleFlags::IMU_VALID),
        observer_valid: sample
            .flags
            .contains(TrailContactSampleFlags::OBSERVER_VALID),
        wheelslip_stock: sample.flags.contains(TrailContactSampleFlags::WHEELSLIP),
        is_aided: sample.flags.contains(TrailContactSampleFlags::IS_AIDED),
        ka_converged: sample.flags.contains(TrailContactSampleFlags::KA_CONVERGED),
        any_ahrs_timed_out: sample
            .flags
            .contains(TrailContactSampleFlags::ANY_AHRS_TIMED_OUT),
        quat_wxyz: sample.quat_wxyz,
        accel_g: sample.accel_g,
        gyro_rad_s: sample.gyro_rad_s,
        v_vesc_m_s: sample.v_vesc_m_s,
        i_q_meas_a: sample.i_q_meas_a,
        a_free_raw_m_s2: sample.a_free_raw_m_s2.unwrap_or(0.0),
        propulsion_gain_m_s2_per_a: sample.propulsion_gain_m_s2_per_a,
        r_slow_m_s2: sample.r_slow_m_s2.unwrap_or(0.0),
        held_dir: sample.held_dir,
        latched,
        landing_fallback,
    }
}

#[cfg(test)]
#[must_use]
pub fn encode_lossless_bin(fixture: &ReplayJsonFixture) -> Vec<u8> {
    let mut out =
        Vec::with_capacity(LOSSLESS_BIN_HEADER_LEN + fixture.ticks.len() * LOSSLESS_BIN_TICK_LEN);
    out.extend_from_slice(LOSSLESS_BIN_MAGIC);
    let count = u32::try_from(fixture.ticks.len()).unwrap_or(u32::MAX);
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&fixture.wheel_radius_m.to_le_bytes());
    for axis in fixture.rho_body_m {
        out.extend_from_slice(&axis.to_le_bytes());
    }
    for tick in &fixture.ticks {
        out.extend_from_slice(&tick.ts_us.to_le_bytes());
        out.extend_from_slice(&tick.seq.to_le_bytes());
        let mut flags = 0_u8;
        if tick.eligible {
            flags |= 1 << 0;
        }
        if tick.observer_valid {
            flags |= 1 << 1;
        }
        if tick.wheelslip_stock {
            flags |= 1 << 2;
        }
        if tick.is_aided {
            flags |= 1 << 3;
        }
        if tick.ka_converged {
            flags |= 1 << 4;
        }
        if tick.propulsion_gain_m_s2_per_a.is_some() {
            flags |= 1 << 5;
        }
        if tick.latched.is_some() {
            flags |= 1 << 6;
        }
        if tick.any_ahrs_timed_out {
            flags |= 1 << 7;
        }
        out.push(flags);
        let aux_flags = u8::from(tick.latched.as_ref().is_some_and(|l| l.had_non_low_g))
            | (u8::from(!tick.imu_valid) << 1);
        out.push(aux_flags);
        out.extend_from_slice(&tick.dt_s.to_le_bytes());
        for a in tick.accel_g {
            out.extend_from_slice(&a.to_le_bytes());
        }
        for g in tick.gyro_rad_s {
            out.extend_from_slice(&g.to_le_bytes());
        }
        let q = tick.quat_wxyz.unwrap_or([f32::NAN; 4]);
        for c in q {
            out.extend_from_slice(&c.to_le_bytes());
        }
        out.extend_from_slice(&tick.v_vesc_m_s.to_le_bytes());
        out.extend_from_slice(&tick.i_q_meas_a.to_le_bytes());
        out.extend_from_slice(&tick.a_free_raw_m_s2.to_le_bytes());
        out.extend_from_slice(&tick.propulsion_gain_m_s2_per_a.unwrap_or(0.0).to_le_bytes());
        out.extend_from_slice(&tick.r_slow_m_s2.to_le_bytes());
        out.extend_from_slice(&tick.held_dir.to_le_bytes());
        let latched = tick.latched.clone().unwrap_or(ReplayJsonLatched {
            accel_norm_min_g: f32::NAN,
            f_z_world_max_mps2: f32::NAN,
            leading_low_g_s: 0.0,
            had_non_low_g: false,
            trailing_low_g_s: 0.0,
            max_contiguous_low_g_s: 0.0,
            post_leading_f_z_max_mps2: None,
            post_self_arm_f_z_max_mps2: None,
        });
        out.extend_from_slice(&latched.accel_norm_min_g.to_le_bytes());
        out.extend_from_slice(&latched.f_z_world_max_mps2.to_le_bytes());
        out.extend_from_slice(&latched.leading_low_g_s.to_le_bytes());
        out.extend_from_slice(&latched.trailing_low_g_s.to_le_bytes());
        out.extend_from_slice(&latched.max_contiguous_low_g_s.to_le_bytes());
        out.extend_from_slice(
            &latched
                .post_leading_f_z_max_mps2
                .unwrap_or(f32::NEG_INFINITY)
                .to_le_bytes(),
        );
        out.extend_from_slice(
            &latched
                .post_self_arm_f_z_max_mps2
                .unwrap_or(f32::NEG_INFINITY)
                .to_le_bytes(),
        );
    }
    out
}

struct LeCursor<'a>(&'a [u8]);

impl LeCursor<'_> {
    fn take<const N: usize>(&mut self) -> Result<[u8; N], FobError> {
        let Some((head, tail)) = self.0.split_first_chunk::<N>() else {
            return Err(FobError::invalid_input("truncated lossless binary record"));
        };
        self.0 = tail;
        Ok(*head)
    }

    fn u8(&mut self) -> Result<u8, FobError> {
        self.take::<1>().map(|[byte]| byte)
    }

    fn u16(&mut self) -> Result<u16, FobError> {
        self.take::<2>().map(u16::from_le_bytes)
    }

    fn u32(&mut self) -> Result<u32, FobError> {
        self.take::<4>().map(u32::from_le_bytes)
    }

    fn f32(&mut self) -> Result<f32, FobError> {
        self.take::<4>().map(f32::from_le_bytes)
    }

    fn f32_array<const N: usize>(&mut self) -> Result<[f32; N], FobError> {
        let mut out = [0.0_f32; N];
        for slot in &mut out {
            *slot = self.f32()?;
        }
        Ok(out)
    }
}

fn decode_lossless_bin_tick(raw: &[u8; LOSSLESS_BIN_TICK_LEN]) -> Result<ReplayJsonTick, FobError> {
    let mut cursor = LeCursor(raw);
    let ts_us = cursor.u32()?;
    let seq = cursor.u16()?;
    let flags = cursor.u8()?;
    let aux_flags = cursor.u8()?;
    let had_non_low_g = (aux_flags & 1) != 0;
    let imu_valid = (aux_flags & (1 << 1)) == 0;
    let dt_s = cursor.f32()?;
    let accel_g = cursor.f32_array::<3>()?;
    let gyro_rad_s = cursor.f32_array::<3>()?;
    let q = cursor.f32_array::<4>()?;
    let quat_wxyz = q.iter().all(|c| c.is_finite()).then_some(q);
    let v_vesc_m_s = cursor.f32()?;
    let i_q_meas_a = cursor.f32()?;
    let a_free_raw_m_s2 = cursor.f32()?;
    let ka_val = cursor.f32()?;
    let propulsion_gain_m_s2_per_a = ((flags & (1 << 5)) != 0).then_some(ka_val);
    let r_slow_m_s2 = cursor.f32()?;
    let held_dir = cursor.f32()?;
    let accel_norm_min_g = cursor.f32()?;
    let f_z_world_max_mps2 = cursor.f32()?;
    let leading_low_g_s = cursor.f32()?;
    let trailing_low_g_s = cursor.f32()?;
    let max_contiguous_low_g_s = cursor.f32()?;
    let post_leading_f_z_max_mps2 = Some(cursor.f32()?).filter(|v| v.is_finite());
    let post_self_arm_f_z_max_mps2 = Some(cursor.f32()?).filter(|v| v.is_finite());
    debug_assert!(
        cursor.0.is_empty(),
        "FOBCR01 tick layout must consume all {LOSSLESS_BIN_TICK_LEN} bytes"
    );

    let latched = ((flags & (1 << 6)) != 0).then_some(ReplayJsonLatched {
        accel_norm_min_g,
        f_z_world_max_mps2,
        leading_low_g_s,
        had_non_low_g,
        trailing_low_g_s,
        max_contiguous_low_g_s,
        post_leading_f_z_max_mps2,
        post_self_arm_f_z_max_mps2,
    });
    Ok(ReplayJsonTick {
        ts_us,
        seq,
        sources: None,
        dt_s,
        eligible: (flags & (1 << 0)) != 0,
        imu_valid,
        observer_valid: (flags & (1 << 1)) != 0,
        wheelslip_stock: (flags & (1 << 2)) != 0,
        is_aided: (flags & (1 << 3)) != 0,
        ka_converged: (flags & (1 << 4)) != 0,
        any_ahrs_timed_out: (flags & (1 << 7)) != 0,
        quat_wxyz,
        accel_g,
        gyro_rad_s,
        v_vesc_m_s,
        i_q_meas_a,
        a_free_raw_m_s2,
        propulsion_gain_m_s2_per_a,
        r_slow_m_s2,
        held_dir,
        latched,
        landing_fallback: None,
    })
}

/// Decode the versioned lossless replay binary format.
///
/// # Errors
///
/// Returns an error when the magic, header, tick lengths, or encoded values are invalid.
pub fn decode_lossless_bin(bytes: &[u8]) -> Result<(f32, [f32; 3], Vec<ReplayJsonTick>), FobError> {
    let Some((header_bytes, payload)) = bytes.split_first_chunk::<LOSSLESS_BIN_HEADER_LEN>() else {
        return Err(FobError::invalid_input(
            "invalid lossless FOBCR01 binary magic or length",
        ));
    };
    let mut header = LeCursor(header_bytes);
    if &header.take::<8>()? != LOSSLESS_BIN_MAGIC {
        return Err(FobError::invalid_input(
            "invalid lossless FOBCR01 binary magic or length",
        ));
    }
    let count = usize::try_from(header.u32()?)?;
    let wheel_radius_m = header.f32()?;
    let rho_body_m = header.f32_array::<3>()?;
    debug_assert!(
        header.0.is_empty(),
        "FOBCR01 header layout must consume all {LOSSLESS_BIN_HEADER_LEN} bytes"
    );

    let expected_payload_len = count.checked_mul(LOSSLESS_BIN_TICK_LEN).ok_or_else(|| {
        FobError::invalid_input("lossless binary tick count overflows payload length")
    })?;
    if payload.len() != expected_payload_len {
        return Err(FobError::invalid_input(format!(
            "lossless binary payload length {} != expected {}",
            payload.len(),
            expected_payload_len
        )));
    }
    let (chunks, remainder) = payload.as_chunks::<LOSSLESS_BIN_TICK_LEN>();
    debug_assert!(
        remainder.is_empty(),
        "validated FOBCR01 payload must align to {LOSSLESS_BIN_TICK_LEN}-byte ticks"
    );
    let mut ticks = Vec::with_capacity(count);
    for chunk in chunks {
        ticks.push(decode_lossless_bin_tick(chunk)?);
    }
    Ok((wheel_radius_m, rho_body_m, ticks))
}

#[cfg(test)]
fn replay_ticks(
    ticks: &[ReplayJsonTick],
    wheel_radius_m: f32,
    rho_body_m: [f32; 3],
) -> Result<ReplayReport, crate::FobError> {
    replay_history(ticks, wheel_radius_m, rho_body_m, History::Partial, None)
        .map(|(report, _)| report)
}

#[expect(
    clippy::too_many_lines,
    reason = "The ordered replay state machine is kept in one function to preserve sample order."
)]
fn replay_history(
    ticks: &[ReplayJsonTick],
    wheel_radius_m: f32,
    rho_body_m: [f32; 3],
    history: History,
    checkpoint: Option<Checkpoint>,
) -> Result<(ReplayReport, Checkpoint), FobError> {
    let wheel_radius = WheelRadius::try_new(wheel_radius_m).ok_or_else(|| {
        FobError::invalid_input(format!("invalid wheel_radius_m {wheel_radius_m}"))
    })?;
    let rho_body = BodyLeverArmM::new(rho_body_m);
    let mut observer = TrailContactObserver::new();
    let mut acc = TrailContactTelemetryAccumulator::new();
    let mut reports = Vec::with_capacity(ticks.len());
    let mut last_ts_us = 0_u64;
    let mut was_scoring_valid = false;
    let mut final_output = ContactOutput::default();
    let mut clean_baseline_dwell_s = 0.0_f32;
    let mut state_reconstructed = history == History::Reset;
    let mut previous = None;
    let mut previous_sources: Option<SourceTiming> = None;
    if let Some(saved) = checkpoint {
        if saved.wheel_radius_m.to_bits() != wheel_radius_m.to_bits()
            || saved.rho_body_m.map(f32::to_bits) != rho_body_m.map(f32::to_bits)
        {
            return Err(CheckpointError::GeometryMismatch.into());
        }
        previous = saved.previous;
        previous_sources = saved.previous_sources;
        clean_baseline_dwell_s = saved.clean_dwell_s;
        state_reconstructed = saved.known;
        was_scoring_valid = saved.scoring;
        observer = saved.observer.restore(&mut acc)?;
    }

    for (index, tick) in ticks.iter().enumerate() {
        let continuous = previous.is_none_or(|(seq, ts)| {
            tick.seq == seq.wrapping_add(1) && (1..=15_000).contains(&tick.ts_us.wrapping_sub(ts))
        });
        let fresh = tick
            .sources
            .is_none_or(|s| s.imu_age_us <= 15_000 && s.motor_age_us <= 15_000);
        let aligned = match (previous_sources, tick.sources) {
            (Some(a), Some(b)) => {
                a.generation == b.generation && b.imu_seq.wrapping_sub(a.imu_seq) < (1 << 31)
            }
            (None, None) => true,
            _ => previous.is_none(),
        };
        let continuous = continuous && aligned && fresh && tick.dt_s > 0.0 && tick.dt_s <= 0.015;
        previous_sources = tick.sources;
        if !continuous {
            observer.reset();
            state_reconstructed = false;
            clean_baseline_dwell_s = 0.0;
            acc.note_reset();
        }
        previous = Some((tick.seq, tick.ts_us));
        last_ts_us = u64::from(tick.ts_us);
        let dt = VescSeconds::from_seconds(tick.dt_s);
        let out = if !tick.eligible || !fresh {
            observer.reset();
            clean_baseline_dwell_s = 0.0;
            state_reconstructed = false;
            ContactOutput::default()
        } else {
            let out = if let (true, Some(q)) = (tick.imu_valid, tick.quat_wxyz) {
                if let Some(held_dir) = HeldDirection::try_new(tick.held_dir) {
                    let quat = ImuOrientation::from_quaternion(ImuQuaternion::from_components(
                        ImuQuaternionW::new(q[0]),
                        ImuQuaternionX::new(q[1]),
                        ImuQuaternionY::new(q[2]),
                        ImuQuaternionZ::new(q[3]),
                    ));
                    let orientation = if tick.is_aided {
                        ImuOrientationSource::Aided(KinematicsAidedOrientation::new(quat))
                    } else {
                        ImuOrientationSource::Unaided(quat)
                    };
                    let imu_accel = ImuAcceleration::from_axes(
                        ImuAccelerationX::new(AccelerationG::from_g(tick.accel_g[0])),
                        ImuAccelerationY::new(AccelerationG::from_g(tick.accel_g[1])),
                        ImuAccelerationZ::new(AccelerationG::from_g(tick.accel_g[2])),
                    );
                    let accel_body = BodyAccelG::from_imu(imu_accel);
                    let latched = tick.latched.as_ref().map(|l| LatchedLandingInterval {
                        accel_norm_min: AccelerationG::from_g(l.accel_norm_min_g),
                        f_z_world_max: Acceleration::from_meters_per_second_squared(
                            l.f_z_world_max_mps2,
                        ),
                        leading_low_g_s: l.leading_low_g_s,
                        had_non_low_g: l.had_non_low_g,
                        trailing_low_g_s: l.trailing_low_g_s,
                        max_contiguous_low_g_s: l.max_contiguous_low_g_s,
                        post_leading_f_z_max: Acceleration::from_meters_per_second_squared(
                            l.post_leading_f_z_max_mps2.unwrap_or(f32::NEG_INFINITY),
                        ),
                        post_self_arm_f_z_max: Acceleration::from_meters_per_second_squared(
                            l.post_self_arm_f_z_max_mps2.unwrap_or(f32::NEG_INFINITY),
                        ),
                    });
                    let landing_fallback = if latched.is_some() {
                        None
                    } else if let Some([norm_g, fz]) = tick.landing_fallback {
                        LandingSample::try_new(
                            AccelerationG::from_g(norm_g),
                            Acceleration::from_meters_per_second_squared(fz),
                        )
                    } else {
                        accel_norm_and_fz_world(accel_body, quat)
                            .and_then(|(norm_g, fz)| LandingSample::try_new(norm_g, fz))
                    };

                    observer.step(&ContactInput {
                        dt,
                        eligible: true,
                        observer_valid: tick.observer_valid,
                        wheelslip_stock: tick.wheelslip_stock,
                        orientation,
                        accel: accel_body,
                        gyro: BodyGyroRadS::new(tick.gyro_rad_s),
                        rho_body,
                        latched,
                        landing_fallback,
                        v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(tick.v_vesc_m_s)),
                        i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(tick.i_q_meas_a)),
                        a_free_raw: Acceleration::from_meters_per_second_squared(
                            tick.a_free_raw_m_s2,
                        ),
                        propulsion_gain: tick
                            .propulsion_gain_m_s2_per_a
                            .and_then(PropulsionGain::try_new),
                        ka_converged: tick.ka_converged,
                        wheel_radius,
                        r_slow: Acceleration::from_meters_per_second_squared(tick.r_slow_m_s2),
                        held_dir,
                        any_ahrs_timed_out: tick.any_ahrs_timed_out,
                    })
                } else {
                    observer.reset();
                    ContactOutput::default()
                }
            } else {
                ContactOutput::default()
            };
            let state_interval_valid =
                dt.as_seconds().is_finite() && dt.as_seconds() > 0.0 && dt.as_seconds() <= 0.015;
            if !out.valid || !state_interval_valid || tick.any_ahrs_timed_out {
                clean_baseline_dwell_s = 0.0;
                state_reconstructed = false;
            }
            let baseline_clean = out.valid
                && out.resistance_baseline_valid
                && tick.v_vesc_m_s.abs() >= 0.80
                && out.vertical_support.as_ratio() >= 0.75
                && out.traction_coupling.as_ratio() >= 0.85
                && out.obstacle_contact.as_ratio() < 0.25;
            if clean_baseline_dwell_s < 0.5 {
                if baseline_clean && state_interval_valid && !tick.any_ahrs_timed_out {
                    clean_baseline_dwell_s += dt.as_seconds();
                    state_reconstructed |= clean_baseline_dwell_s >= 0.5;
                } else {
                    clean_baseline_dwell_s = 0.0;
                }
            }
            out
        };
        let scoring_valid = out.valid
            && state_reconstructed
            && out.resistance_baseline_valid
            && clean_baseline_dwell_s >= 0.5;
        if scoring_valid {
            acc.record_tick(out, dt);
        } else if was_scoring_valid {
            // Close open episodes across any unscored interval so unknown gaps
            // cannot merge two otherwise separate events.
            acc.note_reset();
        }
        was_scoring_valid = scoring_valid;
        final_output = out;
        reports.push(ReplayTickReport {
            index,
            ts_us: tick.ts_us,
            seq: tick.seq,
            sources: tick.sources,
            continuous,
            numeric_valid: out.valid,
            valid: scoring_valid,
            state_reconstructed,
            resistance_baseline_valid: out.resistance_baseline_valid,
            regime: format!("{:?}", out.regime),
            flags_bits: out.flags.bits(),
            normal_load_g: out.normal_load.as_g(),
            vertical_support: out.vertical_support.as_ratio(),
            low_g_unloading: out.low_g_unloading.as_ratio(),
            traction_coupling: out.traction_coupling.as_ratio(),
            runaway_spin_score: out.runaway_spin_score.as_ratio(),
            obstacle_contact: out.obstacle_contact.as_ratio(),
            obstacle_memory: out.obstacle_memory.as_ratio(),
            slip_fast_mps2: out.slip_fast.as_meters_per_second_squared(),
            slip_med_mps2: out.slip_med.as_meters_per_second_squared(),
            admittance_excess_mps2: out.admittance_excess.as_meters_per_second_squared(),
            apparent_mass_ratio: out.apparent_mass_ratio.map(ApparentMassRatio::as_ratio),
            kinematics_aid_trust: out.kinematics_aid_trust.as_ratio(),
        });
    }

    let summary: TrailContactTelemetryV1 = acc.take_snapshot(last_ts_us);
    let next = Checkpoint {
        version: 1,
        wheel_radius_m,
        rho_body_m,
        previous,
        previous_sources,
        clean_dwell_s: clean_baseline_dwell_s,
        known: state_reconstructed,
        scoring: was_scoring_valid,
        observer: ObserverState::capture(&observer, &acc),
    };
    Ok((
        ReplayReport {
            history,
            sample_count: reports.len(),
            wheel_radius_m,
            rho_body_m,
            final_regime: format!("{:?}", final_output.regime),
            airborne_episodes: summary.airborne_episodes,
            unloaded_spin_episodes: summary.unloaded_spin_episodes,
            obstacle_episodes_total: summary.obstacle_episodes_total,
            obstacle_episodes_ge_80ms: summary.obstacle_episodes_ge_80ms,
            ticks: reports,
        },
        next,
    ))
}

#[cfg(test)]
mod tests {
    #![expect(clippy::cast_precision_loss, reason = "Test offsets are bounded.")]

    use super::*;
    use float_out_boy_protocol::trail::{ConfigCrc32, TrailMode};
    use float_out_boy_protocol::trail_contact::{
        CONTACT_TELEMETRY_SCHEMA_VERSION, TrailContactLatchedSample, duration_s_to_wire_us,
    };

    #[expect(
        clippy::similar_names,
        reason = "The synthetic sample records independent longitudinal and vertical acceleration axes."
    )]
    fn make_synthetic_ride() -> ReplayJsonFixture {
        let mut ticks = Vec::new();
        let mut v_mps = 3.0_f32;
        let ka = 0.045_f32;
        for step in 0_u32..700 {
            let t = f32::from(u16::try_from(step).unwrap_or(u16::MAX)) * 0.002;
            let (accel_z_g, accel_x_g, i_q, a_motor, dv_wheel, had_low_g) = if step < 300 {
                (1.0, -0.05, 8.0, 0.4, 0.0, true)
            } else if step < 360 {
                (0.15, 0.0, 2.0, 0.0, 0.0, false)
            } else if step < 375 {
                (2.4, -0.2, 5.0, 0.0, 0.0, true)
            } else if step < 480 {
                v_mps += 0.02;
                (0.20, 0.0, 30.0, 30.0 * ka, 0.02, false)
            } else {
                v_mps = (v_mps - 0.025).max(0.1);
                (1.05, 0.85, 20.0, 20.0 * ka, -0.025, true)
            };
            let _ = t;
            let _ = dv_wheel;
            let fz = accel_z_g * 9.806_65;
            ticks.push(ReplayJsonTick {
                ts_us: step * 2_000,
                sources: None,
                seq: u16::try_from(step & u32::from(u16::MAX)).unwrap_or(0),
                dt_s: 0.002,
                eligible: true,
                imu_valid: true,
                observer_valid: true,
                wheelslip_stock: false,
                is_aided: true,
                ka_converged: true,
                any_ahrs_timed_out: false,
                quat_wxyz: Some([1.0, 0.0, 0.0, 0.0]),
                accel_g: [accel_x_g, 0.0, accel_z_g],
                gyro_rad_s: [0.0, 0.0, 0.0],
                v_vesc_m_s: v_mps,
                i_q_meas_a: i_q,
                a_free_raw_m_s2: a_motor,
                propulsion_gain_m_s2_per_a: Some(ka),
                r_slow_m_s2: 0.25,
                held_dir: 1.0,
                latched: Some(ReplayJsonLatched {
                    accel_norm_min_g: accel_z_g,
                    f_z_world_max_mps2: fz,
                    leading_low_g_s: if had_low_g { 0.0 } else { 0.002 },
                    had_non_low_g: had_low_g,
                    trailing_low_g_s: if had_low_g { 0.0 } else { 0.002 },
                    max_contiguous_low_g_s: if had_low_g { 0.0 } else { 0.002 },
                    post_leading_f_z_max_mps2: had_low_g.then_some(fz),
                    post_self_arm_f_z_max_mps2: None,
                }),
                landing_fallback: None,
            });
        }
        ReplayJsonFixture {
            wheel_radius_m: 0.133,
            rho_body_m: [0.05, 0.0, 0.01],
            ticks,
        }
    }

    fn encode_ccm_stream(fixture: &ReplayJsonFixture) -> Vec<u8> {
        let hdr = TrailContactHeaderV1 {
            sample_count: u32::try_from(fixture.ticks.len()).unwrap_or(u32::MAX),
            schema_version: u8::try_from(CONTACT_TELEMETRY_SCHEMA_VERSION).unwrap_or(1),
            sample_size: u8::try_from(TRAIL_CONTACT_SAMPLE_BYTES).unwrap_or(54),
            sample_rate_hz: 500,
            decimation: 1,
            config_crc32: ConfigCrc32::from_raw(0xCAFE_BABE),
            wheel_radius_m: fixture.wheel_radius_m,
            rho_body_m: fixture.rho_body_m,
            trail_mode: TrailMode::TrailFeel,
        };
        let mut out = hdr.encode_response().to_vec();
        for t in &fixture.ticks {
            let mut flags = TrailContactSampleFlags::EMPTY;
            if t.eligible {
                flags.insert(TrailContactSampleFlags::ELIGIBLE);
            }
            if t.imu_valid {
                flags.insert(TrailContactSampleFlags::IMU_VALID);
            }
            if t.observer_valid {
                flags.insert(TrailContactSampleFlags::OBSERVER_VALID);
            }
            if t.wheelslip_stock {
                flags.insert(TrailContactSampleFlags::WHEELSLIP);
            }
            if t.is_aided {
                flags.insert(TrailContactSampleFlags::IS_AIDED);
            }
            if t.ka_converged {
                flags.insert(TrailContactSampleFlags::KA_CONVERGED);
            }
            if t.any_ahrs_timed_out {
                flags.insert(TrailContactSampleFlags::ANY_AHRS_TIMED_OUT);
            }
            let latched = t.latched.as_ref().map(|l| TrailContactLatchedSample {
                accel_norm_min_g: Some(l.accel_norm_min_g),
                f_z_world_max_mps2: Some(l.f_z_world_max_mps2),
                had_non_low_g: l.had_non_low_g,
                post_leading_f_z_max_mps2: l.post_leading_f_z_max_mps2,
                post_self_arm_f_z_max_mps2: l.post_self_arm_f_z_max_mps2,
                leading_low_g_us: duration_s_to_wire_us(l.leading_low_g_s),
                trailing_low_g_us: duration_s_to_wire_us(l.trailing_low_g_s),
                max_contiguous_low_g_us: duration_s_to_wire_us(l.max_contiguous_low_g_s),
            });
            let sample = TrailContactSampleV1 {
                ts_us: t.ts_us,
                seq: t.seq,
                dt_us: 2_000,
                flags,
                a_free_raw_m_s2: Some(t.a_free_raw_m_s2),
                accel_g: t.accel_g,
                gyro_rad_s: t.gyro_rad_s,
                quat_wxyz: t.quat_wxyz,
                v_vesc_m_s: t.v_vesc_m_s,
                i_q_meas_a: t.i_q_meas_a,
                propulsion_gain_m_s2_per_a: t.propulsion_gain_m_s2_per_a,
                r_slow_m_s2: Some(t.r_slow_m_s2),
                latched,
                landing_fallback: None,
                held_dir: t.held_dir,
            };
            out.extend_from_slice(&sample.encode());
        }
        out
    }

    #[test]
    fn timing_metadata_survives_wrap_and_rejects_stale_sources() {
        let mut f = make_synthetic_ride();
        for t in &mut f.ticks {
            t.sources = Some(SourceTiming {
                imu_seq: u32::from(t.seq).wrapping_sub(10),
                imu_age_us: 1200,
                motor_age_us: 300,
                generation: u32::from(t.seq >= 290),
            });
        }
        f.ticks[292].sources.as_mut().unwrap().imu_age_us = 15_001;
        let r = replay_ticks(&f.ticks, f.wheel_radius_m, f.rho_body_m).unwrap();
        assert!(r.ticks[10].continuous && r.ticks[289].valid);
        assert!(!r.ticks[290].continuous && !r.ticks[290].valid);
        assert!(!r.ticks[292].numeric_valid);
        assert_eq!(r.ticks[292].sources, f.ticks[292].sources);
    }

    #[test]
    fn checkpoint_continuation_matches_reset_history_and_fails_closed_on_gaps() {
        let f = make_synthetic_ride();
        let run = |ticks: &[ReplayJsonTick], mode, saved| {
            replay_history(ticks, f.wheel_radius_m, f.rho_body_m, mode, saved).unwrap()
        };
        let (full, _) = run(&f.ticks, History::Reset, None);
        assert!(full.ticks[0].state_reconstructed && !full.ticks[0].valid);
        for split in [160, 320, 400, 530] {
            let (prefix, checkpoint) = run(&f.ticks[..split], History::Reset, None);
            let bytes = serde_json::to_vec(&checkpoint).unwrap();
            let saved = || Some(serde_json::from_slice(&bytes).unwrap());
            let (tail, _) = run(&f.ticks[split..], History::Checkpoint, saved());
            for (actual, expected) in tail.ticks.iter().zip(&full.ticks[split..]) {
                assert_eq!(actual.valid, expected.valid);
                assert_eq!(actual.regime, expected.regime);
                assert_eq!(actual.flags_bits, expected.flags_bits);
                // Lossless f32 checkpoints must agree within 1e-6 in each score.
                assert!((actual.traction_coupling - expected.traction_coupling).abs() < 1e-6);
                assert!((actual.obstacle_contact - expected.obstacle_contact).abs() < 1e-6);
                assert!((actual.runaway_spin_score - expected.runaway_spin_score).abs() < 1e-6);
            }
            assert_eq!(
                prefix.airborne_episodes + tail.airborne_episodes,
                full.airborne_episodes
            );
            assert_eq!(
                prefix.unloaded_spin_episodes + tail.unloaded_spin_episodes,
                full.unloaded_spin_episodes
            );
            assert_eq!(
                prefix.obstacle_episodes_total + tail.obstacle_episodes_total,
                full.obstacle_episodes_total
            );
            let (gap, _) = run(&f.ticks[split + 1..], History::Checkpoint, saved());
            assert!(!gap.ticks[0].state_reconstructed);
        }
        let (partial, _) = run(&f.ticks[300..], History::Partial, None);
        assert!(
            partial
                .ticks
                .iter()
                .all(|t| !t.valid && !t.state_reconstructed)
        );
    }

    #[test]
    fn partial_capture_requires_clean_baseline_then_keeps_event_scores_until_reset() {
        let mut fixture = make_synthetic_ride();
        fixture
            .ticks
            .last_mut()
            .expect("fixture has samples")
            .eligible = false;
        let report = replay_ticks(&fixture.ticks, fixture.wheel_radius_m, fixture.rho_body_m)
            .expect("synthetic capture replays");

        assert!(
            report.ticks[..100]
                .iter()
                .all(|tick| !tick.state_reconstructed)
        );
        assert!(report.ticks.iter().any(|tick| tick.state_reconstructed));
        let event_start = report
            .ticks
            .iter()
            .position(|tick| tick.state_reconstructed)
            .unwrap();
        assert!(report.ticks[event_start..699].iter().all(|tick| tick.valid));
        assert!(!report.ticks[699].state_reconstructed);
        assert_eq!(report.airborne_episodes, 1);
        assert_eq!(report.unloaded_spin_episodes, 1);
        assert_eq!(report.obstacle_episodes_total, 1);

        let mut gap_fixture = make_synthetic_ride();
        gap_fixture.ticks[270].dt_s = 0.02;
        let gap_report = replay_ticks(
            &gap_fixture.ticks,
            gap_fixture.wheel_radius_m,
            gap_fixture.rho_body_m,
        )
        .expect("capture with a long sample gap replays");
        assert!(!gap_report.ticks[270].state_reconstructed);
    }

    #[test]
    fn quantized_54b_ccm_replay_matches_lossless_within_0_01_after_warmup() {
        let fixture = make_synthetic_ride();
        let ccm_stream = encode_ccm_stream(&fixture);

        let lossless_report =
            replay_ticks(&fixture.ticks, fixture.wheel_radius_m, fixture.rho_body_m)
                .expect("lossless replay succeeds");
        let (hdr_r, hdr_rho, ccm_ticks) =
            decode_replay_input(&ccm_stream, ReplayFormat::Auto, Path::new("dump.bin"), None)
                .expect("CCM dump decodes");
        let ccm_report = replay_ticks(&ccm_ticks, hdr_r, hdr_rho).expect("CCM replay succeeds");

        assert_eq!(lossless_report.sample_count, ccm_report.sample_count);
        assert_eq!(
            lossless_report.airborne_episodes,
            ccm_report.airborne_episodes
        );
        assert_eq!(
            lossless_report.unloaded_spin_episodes,
            ccm_report.unloaded_spin_episodes
        );
        assert_eq!(
            lossless_report.obstacle_episodes_total,
            ccm_report.obstacle_episodes_total
        );

        // After >= 0.5 s warm-up (250 ticks @ 500 Hz), all quantized scores stay within 0.01.
        for (a, b) in lossless_report.ticks[250..]
            .iter()
            .zip(&ccm_report.ticks[250..])
        {
            assert_eq!(
                a.numeric_valid, b.numeric_valid,
                "numeric validity mismatch at tick {}",
                a.index
            );
            assert_eq!(
                a.state_reconstructed, b.state_reconstructed,
                "reconstruction mismatch at tick {}",
                a.index
            );
            assert_eq!(
                a.resistance_baseline_valid, b.resistance_baseline_valid,
                "baseline validity mismatch at tick {}",
                a.index
            );
            assert_eq!(
                a.valid, b.valid,
                "scoring validity mismatch at tick {}",
                a.index
            );
            if !a.valid || !b.valid {
                continue;
            }
            assert_eq!(a.regime, b.regime, "regime mismatch at tick {}", a.index);
            assert!(
                (a.vertical_support - b.vertical_support).abs() <= 0.01,
                "vertical_support drift at {}: {} vs {}",
                a.index,
                a.vertical_support,
                b.vertical_support
            );
            assert!(
                (a.traction_coupling - b.traction_coupling).abs() <= 0.01,
                "traction_coupling drift at {}: {} vs {}",
                a.index,
                a.traction_coupling,
                b.traction_coupling
            );
            assert!(
                (a.runaway_spin_score - b.runaway_spin_score).abs() <= 0.01,
                "runaway_spin drift at {}: {} vs {}",
                a.index,
                a.runaway_spin_score,
                b.runaway_spin_score
            );
            assert!(
                (a.obstacle_contact - b.obstacle_contact).abs() <= 0.01,
                "obstacle_contact drift at {}: {} vs {}",
                a.index,
                a.obstacle_contact,
                b.obstacle_contact
            );
            assert!(
                (a.kinematics_aid_trust - b.kinematics_aid_trust).abs() <= 0.01,
                "kinematics_aid_trust drift at {}: {} vs {}",
                a.index,
                a.kinematics_aid_trust,
                b.kinematics_aid_trust
            );
        }
    }

    #[test]
    fn lossless_json_binary_and_split_header_raw_ccm_roundtrip() {
        let fixture = make_synthetic_ride();
        let json_bytes = serde_json::to_vec(&fixture).expect("json serialize");
        let bin_bytes = encode_lossless_bin(&fixture);
        let ccm_stream = encode_ccm_stream(&fixture);

        let (jr, jrho, jticks) = decode_replay_input(
            &json_bytes,
            ReplayFormat::Auto,
            Path::new("fixture.json"),
            None,
        )
        .expect("json decode");
        let (br, brho, bticks) = decode_replay_input(
            &bin_bytes,
            ReplayFormat::Auto,
            Path::new("fixture.bin"),
            None,
        )
        .expect("bin decode");
        assert_eq!(jr, br);
        assert_eq!(jrho, brho);
        assert_eq!(jticks.len(), bticks.len());

        let hdr = TrailContactHeaderV1::decode_response(&ccm_stream[..TRAIL_CONTACT_HEADER_BYTES])
            .expect("header");
        let raw_samples = &ccm_stream[TRAIL_CONTACT_HEADER_BYTES..];
        let (sr, srho, sticks) = decode_replay_input(
            raw_samples,
            ReplayFormat::Ccm,
            Path::new("raw.bin"),
            Some(hdr),
        )
        .expect("split raw ccm decode");
        assert_eq!(sr, fixture.wheel_radius_m);
        assert_eq!(srho, fixture.rho_body_m);
        assert_eq!(sticks.len(), fixture.ticks.len());

        assert!(
            decode_replay_input(
                &raw_samples[..53],
                ReplayFormat::Ccm,
                Path::new("bad.bin"),
                None
            )
            .is_err()
        );
        assert!(
            decode_replay_input(b"BADMAGIC", ReplayFormat::Bin, Path::new("bad.bin"), None)
                .is_err()
        );
    }

    #[test]
    fn imu_valid_and_quat_dropouts_preserve_observer_and_episode_independently() {
        let mut base = make_synthetic_ride();
        base.ticks.truncate(350);
        for (offset, t) in base.ticks[300..].iter_mut().enumerate() {
            t.i_q_meas_a = 35.0;
            t.a_free_raw_m_s2 = 35.0 * 0.045;
            t.accel_g = [1.5, 0.0, 1.0];
            t.v_vesc_m_s = (3.0 - 0.14 * (offset as f32)).max(0.05);
        }

        // Case 1: `imu_valid == false` alone with valid quaternion preserves observer state & episode.
        let mut imu_drop = base.clone();
        imu_drop.ticks[325].imu_valid = false;
        imu_drop.ticks[325].any_ahrs_timed_out = true;
        let bin_bytes = encode_lossless_bin(&imu_drop);
        let (_, _, bin_ticks) =
            decode_replay_input(&bin_bytes, ReplayFormat::Bin, Path::new("imu.bin"), None)
                .expect("bin decode");
        assert!(!bin_ticks[325].imu_valid);
        assert!(bin_ticks[325].quat_wxyz.is_some());
        let ccm_imu = encode_ccm_stream(&imu_drop);
        let (_, _, ccm_ticks) =
            decode_replay_input(&ccm_imu, ReplayFormat::Ccm, Path::new("imu.ccm"), None)
                .expect("ccm decode");
        assert!(ccm_ticks[325].eligible);
        assert!(!ccm_ticks[325].imu_valid);
        assert!(ccm_ticks[325].any_ahrs_timed_out);
        let imu_rep =
            replay_ticks(&ccm_ticks, base.wheel_radius_m, base.rho_body_m).expect("replay");
        assert!(!imu_rep.ticks[325].valid);
        assert!(!imu_rep.ticks[326].state_reconstructed);
        assert!(imu_rep.ticks[326].obstacle_contact >= 0.60);
        assert_eq!(imu_rep.obstacle_episodes_total, 1);

        // Case 2: missing quaternion alone with `imu_valid == true` preserves observer state & episode.
        let mut quat_drop = base;
        quat_drop.ticks[325].quat_wxyz = None;
        let quat_rep = replay_ticks(
            &quat_drop.ticks,
            quat_drop.wheel_radius_m,
            quat_drop.rho_body_m,
        )
        .expect("replay");
        assert!(!quat_rep.ticks[325].valid);
        assert!(!quat_rep.ticks[326].state_reconstructed);
        assert!(quat_rep.ticks[326].obstacle_contact >= 0.60);
        assert_eq!(quat_rep.obstacle_episodes_total, 1);
    }

    #[test]
    fn parse_args_validates_options_and_rejects_incoherent_combinations() {
        let parsed = parse_args(&[
            "capture.ccm".to_owned(),
            "--history".to_owned(),
            "checkpoint".to_owned(),
            "--checkpoint-in".to_owned(),
            "in.ckpt".to_owned(),
            "--checkpoint-out".to_owned(),
            "out.ckpt".to_owned(),
            "--format".to_owned(),
            "ccm".to_owned(),
            "--wheel-radius-m".to_owned(),
            "0.14".to_owned(),
            "--rho-body".to_owned(),
            "0.1,0.0,-0.02".to_owned(),
            "--json".to_owned(),
        ])
        .expect("valid replay options");
        assert_eq!(parsed.input_path(), Path::new("capture.ccm"));
        assert_eq!(
            parsed.history(),
            &ReplayHistory::Checkpoint {
                input_path: PathBuf::from("in.ckpt"),
            }
        );
        assert_eq!(parsed.output_format(), ReplayOutputFormat::Json);
        assert_eq!(
            parsed.wheel_radius_override().map(WheelRadius::as_meters),
            Some(0.14)
        );

        assert!(
            parse_args(&[
                "cap.ccm".to_owned(),
                "--history".to_owned(),
                "checkpoint".to_owned()
            ])
            .is_err()
        );
        assert!(
            parse_args(&[
                "cap.ccm".to_owned(),
                "--checkpoint-in".to_owned(),
                "in.ckpt".to_owned()
            ])
            .is_err()
        );
        assert!(
            parse_args(&[
                "cap.ccm".to_owned(),
                "--checkpoint-out".to_owned(),
                "cap.ccm".to_owned()
            ])
            .is_err()
        );
        assert!(
            parse_args(&[
                "cap.ccm".to_owned(),
                "--wheel-radius-m".to_owned(),
                "0.01".to_owned()
            ])
            .is_err()
        );
        assert!(
            parse_args(&[
                "cap.ccm".to_owned(),
                "--wheel-radius-m".to_owned(),
                "NaN".to_owned()
            ])
            .is_err()
        );
        assert!(
            parse_args(&[
                "cap.ccm".to_owned(),
                "--rho-body".to_owned(),
                "NaN,0,0".to_owned()
            ])
            .is_err()
        );
    }

    #[test]
    fn checkpoint_deserialization_rejects_invalid_and_incoherent_payloads() {
        let f = make_synthetic_ride();
        let (_, checkpoint) = replay_history(
            &f.ticks,
            f.wheel_radius_m,
            f.rho_body_m,
            History::Reset,
            None,
        )
        .expect("replay");

        let mut bad_version = serde_json::to_value(&checkpoint).expect("to json");
        bad_version["version"] = serde_json::json!(2);
        assert!(serde_json::from_value::<Checkpoint>(bad_version).is_err());

        let mut bad_radius = serde_json::to_value(&checkpoint).expect("to json");
        bad_radius["wheel_radius_m"] = serde_json::json!(0.01);
        assert!(serde_json::from_value::<Checkpoint>(bad_radius).is_err());

        let mut bad_dwell = serde_json::to_value(&checkpoint).expect("to json");
        bad_dwell["clean_dwell_s"] = serde_json::json!(-0.1);
        assert!(serde_json::from_value::<Checkpoint>(bad_dwell).is_err());

        let mut excessive_dwell = serde_json::to_value(&checkpoint).expect("to json");
        excessive_dwell["clean_dwell_s"] = serde_json::json!(0.75);
        assert!(serde_json::from_value::<Checkpoint>(excessive_dwell).is_err());

        let mut incoherent_scoring = serde_json::to_value(&checkpoint).expect("to json");
        incoherent_scoring["scoring"] = serde_json::json!(true);
        incoherent_scoring["known"] = serde_json::json!(false);
        assert!(serde_json::from_value::<Checkpoint>(incoherent_scoring).is_err());

        let mut incoherent_sources = serde_json::to_value(&checkpoint).expect("to json");
        incoherent_sources["previous"] = serde_json::Value::Null;
        incoherent_sources["previous_sources"] = serde_json::json!({
            "imu_seq": 1,
            "imu_age_us": 100,
            "motor_age_us": 100,
            "generation": 0
        });
        assert!(serde_json::from_value::<Checkpoint>(incoherent_sources).is_err());
    }
}
