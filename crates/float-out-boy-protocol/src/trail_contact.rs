//! Shared `no_std` wire codecs for the unified 3-channel contact observer (`Profile 2` + cmd `48`).

use crate::trail::{ConfigCrc32, FLOAT_OUT_BOY_PACKAGE_ID, TrailMode};
use crate::trail_telemetry::{DATA_RECORDER_HEADER_COMMAND, TRAIL_TELEMETRY_SCHEMA_VERSION};
use vesc_protocol::app_data::{FixedAppDataRequestError, parse_fixed_app_data_request};
use vesc_protocol::buffer::{
    BeReader, BeWriter, CursorError, LeReader, LeWriter, ReadBoolError,
    saturating_round_f32_to_i16, saturating_trunc_f32_to_u32,
};

/// App-data command ID for reading the 72-byte contact observer telemetry packet.
pub const TRAIL_CONTACT_TELEMETRY_COMMAND: u8 = 48;
/// Control subcommand under `[1, subcommand, ...]` configuring Profile 2 contact-event stop trigger and holdoff.
pub const TRAIL_CONTACT_TRIGGER_SUBCOMMAND: u8 = 6;
/// Wire schema version for [`TrailContactTelemetryV1`] and [`TrailContactHeaderV1`].
pub const CONTACT_TELEMETRY_SCHEMA_VERSION: u16 = 1;
/// Fixed sample size in bytes for the `TrailContactInput` (`Profile 2`) CCM RAM recorder.
pub const TRAIL_CONTACT_SAMPLE_BYTES: usize = 54;
/// Discriminator byte placed at header offset `6` to identify `TrailContactInput` headers.
pub const TRAIL_CONTACT_HEADER_PROFILE_TAG: u8 = 0x82;
/// Fixed response size in bytes for `[101, 42, ...]` when `DataRecorderProfile::TrailContactInput` is active.
pub const TRAIL_CONTACT_HEADER_BYTES: usize = 33;
/// Fixed wire size in bytes of a complete `[101, 48, ...]` contact telemetry reply.
pub const TRAIL_CONTACT_TELEMETRY_BYTES: usize = 72;

vesc_protocol::wire_enum! {
    /// Unified discrete tire-ground and obstacle contact regime.
    #[derive(Default)]
    pub enum ContactRegime {
        /// Normal loaded ground contact.
        #[default]
        Grounded = 0,
        /// Reduced vertical support prior to confirmed freefall.
        Deweighted = 1,
        /// Confirmed freefall after sustained low-g dwell.
        Airborne = 2,
        /// Touchdown impact boost / settling window following airborne flight.
        Touchdown = 3,
        /// Traction-loss / wheelspin detected while loaded or aided.
        WheelSlip = 4,
        /// High-rate unloaded motor spinup while airborne or severely unloaded.
        UnloadedSpin = 5,
        /// Vertical/horizontal obstacle strike or high-resistance blocked crawl.
        ObstacleContact = 6,
    }
}

crate::trail_bitmask! {
    /// Strongly typed `u16` contact observer diagnostic/event flags (`ContactFlags::*`).
    pub struct ContactFlags(u16);
    /// Confirmed freefall airborne phase active.
    const AIRBORNE_CONFIRMED = 1 << 0;
    /// Significant vertical landing/bump impact detected.
    const IMPACT_VERTICAL = 1 << 1;
    /// Significant horizontal obstacle deceleration impact detected.
    const IMPACT_HORIZONTAL = 1 << 2;
    /// Runaway unloaded wheelspin confirmed.
    const RUNAWAY_SPIN = 1 << 3;
    /// Obstacle crawl/stall resistance blocked forward/reverse progress.
    const OBSTACLE_BLOCKED = 1 << 4;
    /// Kinematics-aided orientation source was active on this tick.
    const AIDED_ORIENTATION = 1 << 5;
    /// Speed magnitude is inside the low-speed floor band.
    const LOW_SPEED_FLOOR = 1 << 6;
    /// Propulsive resistance is ambiguous due to opposing/low motoring torque or unprimed baseline.
    const RESISTANCE_AMBIGUOUS = 1 << 7;
    /// Apparent mass ratio `|a_motor_f| / (s_q * a_wheel_f)` is valid on this tick.
    const APPARENT_MASS_VALID = 1 << 8;
    /// Propulsion gain `k_a` is not yet converged / calibrated.
    const KA_UNCALIBRATED = 1 << 9;
    /// Observer requests AHRS accelerometer hold (airborne, runaway spin, or active obstacle impact).
    const AHRS_HOLD_REQUEST = 1 << 10;
    /// Clean grounded dwell (`>= 200 ms`) elapsed since AHRS timeout/hold for safe reacquisition.
    const POST_TIMEOUT_REACQUIRE_READY = 1 << 11;
}

crate::trail_bitmask! {
    /// Typed `u8` boolean input flags carried in a 54-byte [`TrailContactSampleV1`] record.
    pub struct TrailContactSampleFlags(u8);
    /// Contact observer eligibility flag (`b0` on wire).
    const ELIGIBLE = 1 << 0;
    /// Longitudinal load observer valid flag (`b1` on wire).
    const OBSERVER_VALID = 1 << 1;
    /// Stock wheelslip detected flag (`b2` on wire).
    const WHEELSLIP = 1 << 2;
    /// Kinematics-aided orientation active flag (`b3` on wire).
    const IS_AIDED = 1 << 3;
    /// Propulsion gain `k_a` converged flag (`b6` on wire).
    const KA_CONVERGED = 1 << 4;
    /// IMU sample finiteness / readiness flag (`b11` on wire).
    const IMU_VALID = 1 << 5;
    /// Active or shadow kinematics-aided AHRS timed out flag (`b13` on wire).
    const ANY_AHRS_TIMED_OUT = 1 << 6;
}

/// Failure while decoding a [`TrailContactHeaderV1`], [`TrailContactSampleV1`], or [`TrailContactTelemetryV1`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrailContactError {
    /// Byte slice length did not match the expected frame or record size.
    InvalidLength {
        /// Actual byte count received.
        actual: usize,
    },
    /// Fixed app-data frame header did not match package ID, command ID, or expected length.
    Frame(FixedAppDataRequestError),
    /// Header discriminator tag did not equal `0x82`.
    UnexpectedHeader,
    /// Schema version is unsupported.
    UnsupportedVersion(u16),
    /// Reported sample stride did not match [`TRAIL_CONTACT_SAMPLE_BYTES`].
    InvalidSampleSize {
        /// Expected sample size in bytes (`54`).
        expected: u8,
        /// Actual sample size byte reported on the wire.
        actual: u8,
    },
    /// Reported decimation divider was zero.
    InvalidDecimation,
    /// Unknown [`TrailMode`] discriminant byte.
    InvalidMode(u8),
    /// Unknown [`ContactRegime`] discriminant byte.
    InvalidRegime(u8),
    /// A wire boolean field held a byte other than `0` or `1`.
    InvalidBool(u8),
    /// Reserved bits in `flags_and_meta` or `reserved` byte were non-zero.
    InvalidMeta(u16),
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for TrailContactError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidLength { actual } => {
                write!(f, "invalid trail contact payload length: {actual} bytes")
            }
            Self::Frame(error) => write!(f, "invalid trail contact frame: {error}"),
            Self::UnexpectedHeader => f.write_str("unexpected trail contact header tag or command"),
            Self::UnsupportedVersion(version) => {
                write!(f, "unsupported trail contact schema version: {version}")
            }
            Self::InvalidSampleSize { expected, actual } => {
                write!(
                    f,
                    "invalid trail contact sample size: expected {expected} bytes, got {actual}"
                )
            }
            Self::InvalidDecimation => {
                f.write_str("invalid trail contact decimation: must be >= 1")
            }
            Self::InvalidMode(mode) => write!(f, "invalid trail mode: {mode}"),
            Self::InvalidRegime(regime) => write!(f, "invalid contact regime: {regime}"),
            Self::InvalidBool(value) => write!(f, "invalid trail contact wire boolean: {value}"),
            Self::InvalidMeta(bits) => {
                write!(
                    f,
                    "invalid trail contact metadata/reserved bits: 0x{bits:04x}"
                )
            }
        }
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for TrailContactError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Frame(error) => Some(error),
            _ => None,
        }
    }
}

const fn cursor_to_contact_err(actual: usize) -> impl Fn(CursorError) -> TrailContactError + Copy {
    move |_| TrailContactError::InvalidLength { actual }
}

const fn bool_to_contact_err(actual: usize) -> impl Fn(ReadBoolError) -> TrailContactError + Copy {
    move |error| match error {
        ReadBoolError::Eof(_) => TrailContactError::InvalidLength { actual },
        ReadBoolError::InvalidValue(value) => TrailContactError::InvalidBool(value),
    }
}

/// Recorder header `[101, 42, ...]` emitted when `DataRecorderProfile::TrailContactInput` (`2`) is active.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailContactHeaderV1 {
    /// Total valid samples currently retained in the CCM RAM ring.
    pub sample_count: u32,
    /// Schema version (`1`).
    pub schema_version: u8,
    /// Sample stride in bytes (`54`).
    pub sample_size: u8,
    /// Base capture frequency before decimation in Hz (`500`).
    pub sample_rate_hz: u16,
    /// Active subsample divider (`>= 1`).
    pub decimation: u8,
    /// IEEE CRC-32 of active `TrailConfigV1::encode()`.
    pub config_crc32: ConfigCrc32,
    /// Effective wheel radius in meters used during capture.
    pub wheel_radius_m: f32,
    /// IMU lever arm vector in body frame `[x, y, z]` in meters.
    pub rho_body_m: [f32; 3],
    /// Active [`TrailMode`] captured in the header.
    pub trail_mode: TrailMode,
}

impl TrailContactHeaderV1 {
    /// Fixed wire size of a `TrailContactInput` `[101, 42, ...]` header response (`33` bytes).
    pub const RESPONSE_BYTES: usize = TRAIL_CONTACT_HEADER_BYTES;

    /// Encode this header into a `[u8; 33]` response packet.
    #[must_use]
    pub fn encode_response(&self) -> [u8; Self::RESPONSE_BYTES] {
        let mut out = [0_u8; Self::RESPONSE_BYTES];
        let _ = self.encode_response_into(&mut out);
        out
    }

    /// Encode `[101, 42, ...]` into `out`, returning `Some(33)`.
    #[must_use]
    pub fn encode_response_into(&self, out: &mut [u8]) -> Option<usize> {
        let out = out.get_mut(..Self::RESPONSE_BYTES)?;
        let mut writer = BeWriter::new(out);
        writer.write_u8(FLOAT_OUT_BOY_PACKAGE_ID).ok()?;
        writer.write_u8(DATA_RECORDER_HEADER_COMMAND).ok()?;
        writer.write_u32(self.sample_count).ok()?;
        writer.write_u8(TRAIL_CONTACT_HEADER_PROFILE_TAG).ok()?;
        writer.write_u8(self.schema_version).ok()?;
        writer.write_u8(self.sample_size).ok()?;
        writer.write_u16(self.sample_rate_hz).ok()?;
        writer.write_u8(self.decimation).ok()?;
        writer.write_u32(self.config_crc32.as_u32()).ok()?;
        writer.write_f32(self.wheel_radius_m).ok()?;
        for component in self.rho_body_m {
            writer.write_f32(component).ok()?;
        }
        writer.write_u8(self.trail_mode.id()).ok()?;
        Some(writer.written())
    }

    /// Decode a `TrailContactInput` `[101, 42, ...]` header response (`33` bytes).
    ///
    /// # Errors
    ///
    /// Returns [`TrailContactError`] on bad length, header tag, schema version, sample size,
    /// zero decimation, or invalid [`TrailMode`].
    pub fn decode_response(response: &[u8]) -> Result<Self, TrailContactError> {
        let payload = parse_fixed_app_data_request::<{ Self::RESPONSE_BYTES - 2 }>(
            response,
            FLOAT_OUT_BOY_PACKAGE_ID,
            DATA_RECORDER_HEADER_COMMAND,
        )
        .map_err(|error| match error {
            FixedAppDataRequestError::Length { actual } => {
                TrailContactError::InvalidLength { actual }
            }
            FixedAppDataRequestError::PackageId { .. }
            | FixedAppDataRequestError::Command { .. } => TrailContactError::UnexpectedHeader,
        })?;

        let err = cursor_to_contact_err(response.len());
        let mut reader = BeReader::new(payload);
        let sample_count = reader.read_u32().map_err(err)?;
        let profile_tag = reader.read_u8().map_err(err)?;
        if profile_tag != TRAIL_CONTACT_HEADER_PROFILE_TAG {
            return Err(TrailContactError::UnexpectedHeader);
        }
        let schema_version = reader.read_u8().map_err(err)?;
        if u16::from(schema_version) != TRAIL_TELEMETRY_SCHEMA_VERSION {
            return Err(TrailContactError::UnsupportedVersion(u16::from(
                schema_version,
            )));
        }
        let sample_size = reader.read_u8().map_err(err)?;
        if usize::from(sample_size) != TRAIL_CONTACT_SAMPLE_BYTES {
            let expected = u8::try_from(TRAIL_CONTACT_SAMPLE_BYTES).unwrap_or(u8::MAX);
            return Err(TrailContactError::InvalidSampleSize {
                expected,
                actual: sample_size,
            });
        }
        let sample_rate_hz = reader.read_u16().map_err(err)?;
        let decimation = reader.read_u8().map_err(err)?;
        if decimation == 0 {
            return Err(TrailContactError::InvalidDecimation);
        }
        let config_crc32 = ConfigCrc32::from_raw(reader.read_u32().map_err(err)?);
        let wheel_radius_m = reader.read_f32().map_err(err)?;
        let rho_body_m = [
            reader.read_f32().map_err(err)?,
            reader.read_f32().map_err(err)?,
            reader.read_f32().map_err(err)?,
        ];
        let mode_byte = reader.read_u8().map_err(err)?;
        let trail_mode =
            TrailMode::from_wire_id(mode_byte).ok_or(TrailContactError::InvalidMode(mode_byte))?;

        Ok(Self {
            sample_count,
            schema_version,
            sample_size,
            sample_rate_hz,
            decimation,
            config_crc32,
            wheel_radius_m,
            rho_body_m,
            trail_mode,
        })
    }
}

/// Ordered 620 Hz landing interval summary carried in a 54-byte [`TrailContactSampleV1`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailContactLatchedSample {
    /// Interval minimum body-frame specific force magnitude in `g` (`None` when absent).
    pub accel_norm_min_g: Option<f32>,
    /// Interval maximum world vertical specific force in `m/s^2` (`None` when `-inf` / absent).
    pub f_z_world_max_mps2: Option<f32>,
    /// True when at least one sample in the interval had `||f_b|| >= 0.35 g`.
    pub had_non_low_g: bool,
    /// Peak `f_z_world` observed after leading low-g run ended (`None` when `-inf` / absent).
    pub post_leading_f_z_max_mps2: Option<f32>,
    /// Peak `f_z_world` observed after intra-interval freefall dwell armed (`None` when `-inf` / absent).
    pub post_self_arm_f_z_max_mps2: Option<f32>,
    /// Leading consecutive low-g duration in microseconds (`[0..=65534]`).
    pub leading_low_g_us: Option<u16>,
    /// Trailing consecutive low-g duration in microseconds (`[0..=65534]`).
    pub trailing_low_g_us: Option<u16>,
    /// Maximum contiguous low-g duration inside the interval in microseconds (`[0..=65534]`).
    pub max_contiguous_low_g_us: Option<u16>,
}

/// Fallback single-sample landing extrema carried when no 620 Hz interval latch was present.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailContactFallbackSample {
    /// Single-sample body-frame specific force magnitude in `g`.
    pub accel_norm_min_g: Option<f32>,
    /// Single-sample world vertical specific force in `m/s^2`.
    pub f_z_world_max_mps2: Option<f32>,
}

const META_ELIGIBLE: u16 = 1 << 0;
const META_OBS_VALID: u16 = 1 << 1;
const META_WHEELSLIP: u16 = 1 << 2;
const META_IS_AIDED: u16 = 1 << 3;
const META_HAD_NON_LOW_G: u16 = 1 << 4;
const META_HAS_LATCHED: u16 = 1 << 5;
const META_KA_CONV: u16 = 1 << 6;
const META_KA_VALID: u16 = 1 << 7;
const META_R_SLOW_VALID: u16 = 1 << 8;
const META_QUAT_DROP_SHIFT: u16 = 9;
const META_QUAT_DROP_MASK: u16 = 0b11 << META_QUAT_DROP_SHIFT;
const META_IMU_VALID: u16 = 1 << 11;
const META_HAS_FALLBACK: u16 = 1 << 12;
const META_ANY_AHRS_TIMED_OUT: u16 = 1 << 13;
const META_RESERVED_MASK: u16 = 0b11 << 14;

const SCALE_CMPS2: f32 = 100.0;
const SCALE_MILLI: f32 = 1000.0;
const SCALE_CENTI: f32 = 100.0;
const SCALE_KA_Q14: f32 = 16_384.0;
const KA_Q14_MAX_INPUT: f32 = 3.9999;

#[inline]
fn encode_opt_scaled_i16(value: Option<f32>, scale: f32) -> i16 {
    let Some(val) = value else {
        return i16::MIN;
    };
    if !val.is_finite() {
        return i16::MIN;
    }
    let rounded = saturating_round_f32_to_i16(val * scale);
    if rounded == i16::MIN {
        i16::MIN.saturating_add(1)
    } else {
        rounded
    }
}

#[inline]
fn decode_opt_scaled_i16(raw: i16, scale: f32) -> Option<f32> {
    if raw == i16::MIN {
        None
    } else {
        Some(f32::from(raw) / scale)
    }
}

#[inline]
fn encode_scaled_i16_or_nan(value: f32, scale: f32) -> i16 {
    encode_opt_scaled_i16(value.is_finite().then_some(value), scale)
}

#[inline]
fn decode_scaled_i16_or_nan(raw: i16, scale: f32) -> f32 {
    decode_opt_scaled_i16(raw, scale).unwrap_or(f32::NAN)
}

#[inline]
fn encode_opt_mg_u16(value: Option<f32>) -> u16 {
    let Some(val) = value else {
        return u16::MAX;
    };
    if !val.is_finite() {
        return u16::MAX;
    }
    let scaled = (val * SCALE_MILLI).clamp(0.0, 65_534.0);
    let truncated = saturating_trunc_f32_to_u32(scaled + 0.5).min(65_534);
    u16::try_from(truncated).unwrap_or(65_534)
}

#[inline]
fn decode_opt_mg_u16(raw: u16) -> Option<f32> {
    if raw == u16::MAX {
        None
    } else {
        Some(f32::from(raw) / SCALE_MILLI)
    }
}

#[inline]
fn encode_opt_dwell_u16(us: Option<u16>) -> u16 {
    match us {
        Some(val) if val < u16::MAX => val,
        Some(_) => 65_534,
        None => u16::MAX,
    }
}

#[inline]
fn decode_opt_dwell_u16(raw: u16) -> Option<u16> {
    (raw < u16::MAX).then_some(raw)
}

/// Convert a duration in seconds (`>= 0`) into truncated `1 us/LSB` wire representation (`[0..=65534]`).
#[must_use]
pub fn duration_s_to_wire_us(seconds: f32) -> Option<u16> {
    if !seconds.is_finite() || seconds < 0.0 {
        return None;
    }
    let us = saturating_trunc_f32_to_u32(seconds * 1_000_000.0).min(65_534);
    u16::try_from(us).ok()
}

/// Pure `no_std` IEEE-754 single-precision square root (accurate to <= 1 ULP for normal positive values).
fn sqrt_f32(x: f32) -> f32 {
    if !x.is_finite() || x <= 0.0 {
        return if x == 0.0 { 0.0 } else { f32::NAN };
    }
    let i = x.to_bits();
    let mut y = f32::from_bits(0x1fbd_1df5_u32.saturating_add(i >> 1));
    for _ in 0..4_u8 {
        y = 0.5 * (y + x / y);
    }
    y
}

fn encode_quat_smallest_three(quat_wxyz: Option<[f32; 4]>) -> (u16, [i16; 3]) {
    let Some([qw, qx, qy, qz]) = quat_wxyz else {
        return (0, [i16::MIN, 0, 0]);
    };
    if !qw.is_finite() || !qx.is_finite() || !qy.is_finite() || !qz.is_finite() {
        return (0, [i16::MIN, 0, 0]);
    }
    let norm_sq = qw * qw + qx * qx + qy * qy + qz * qz;
    if !norm_sq.is_finite() || norm_sq <= 1.0e-12 {
        return (0, [i16::MIN, 0, 0]);
    }
    let inv_norm = 1.0 / sqrt_f32(norm_sq);
    let mut quat = [qw * inv_norm, qx * inv_norm, qy * inv_norm, qz * inv_norm];

    let mut drop_idx = 0_usize;
    let mut max_abs = quat[0].abs();
    for (idx, &val) in quat.iter().enumerate().skip(1) {
        let abs_val = val.abs();
        if abs_val > max_abs {
            max_abs = abs_val;
            drop_idx = idx;
        }
    }
    if quat.get(drop_idx).copied().unwrap_or(0.0) < 0.0 {
        for val in &mut quat {
            *val = -*val;
        }
    }

    let mut packed = [0_i16; 3];
    let mut slot = 0_usize;
    for (idx, &val) in quat.iter().enumerate() {
        if idx == drop_idx {
            continue;
        }
        let scaled = (val * core::f32::consts::SQRT_2).clamp(-1.0, 1.0) * 32_767.0;
        let encoded = saturating_round_f32_to_i16(scaled).max(i16::MIN.saturating_add(1));
        if let Some(dst) = packed.get_mut(slot) {
            *dst = encoded;
        }
        slot = slot.saturating_add(1);
    }
    let drop_bits = u16::try_from(drop_idx).unwrap_or(0) & 0b11;
    (drop_bits, packed)
}

fn decode_quat_smallest_three(drop_idx: u16, packed: [i16; 3]) -> Option<[f32; 4]> {
    if packed[0] == i16::MIN || packed[1] == i16::MIN || packed[2] == i16::MIN {
        return None;
    }
    let kept = [
        (f32::from(packed[0]) / 32_767.0) * core::f32::consts::FRAC_1_SQRT_2,
        (f32::from(packed[1]) / 32_767.0) * core::f32::consts::FRAC_1_SQRT_2,
        (f32::from(packed[2]) / 32_767.0) * core::f32::consts::FRAC_1_SQRT_2,
    ];
    let sum_sq = kept[0] * kept[0] + kept[1] * kept[1] + kept[2] * kept[2];
    let dropped = sqrt_f32((1.0 - sum_sq).max(0.0));

    let drop_usize = usize::from(drop_idx & 0b11);
    let mut out = [0.0_f32; 4];
    let mut slot = 0_usize;
    for (idx, dst) in out.iter_mut().enumerate() {
        if idx == drop_usize {
            *dst = dropped;
        } else {
            *dst = kept.get(slot).copied().unwrap_or(0.0);
            slot = slot.saturating_add(1);
        }
    }
    let norm = sqrt_f32(out[0] * out[0] + out[1] * out[1] + out[2] * out[2] + out[3] * out[3]);
    if !norm.is_finite() || norm <= 1.0e-12 {
        return None;
    }
    let inv_norm = 1.0 / norm;
    Some([
        out[0] * inv_norm,
        out[1] * inv_norm,
        out[2] * inv_norm,
        out[3] * inv_norm,
    ])
}

/// 54-byte little-endian `Profile 2` (`TrailContactInput`) CCM RAM record for deterministic host replay.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailContactSampleV1 {
    /// Monotonic device elapsed microseconds (LE, never rewritten by the ring).
    pub ts_us: u32,
    /// Wrapping 500 Hz sample sequence counter.
    pub seq: u16,
    /// Tick delta in microseconds (`[1..=65535]`, `0` = invalid).
    pub dt_us: u16,
    /// Packed boolean eligibility, validity, and mode flags.
    pub flags: TrailContactSampleFlags,
    /// Pre-filter `a_free_raw` in `m/s^2` (`None` -> `i16::MIN`).
    pub a_free_raw_m_s2: Option<f32>,
    /// Raw body-frame accelerometer vector in `g` (`NaN` axis -> `i16::MIN`).
    pub accel_g: [f32; 3],
    /// Raw body-frame gyroscope vector in `rad/s` (`NaN` axis -> `i16::MIN`).
    pub gyro_rad_s: [f32; 3],
    /// Orientation quaternion `[w, x, y, z]` (`None` -> `quat_s3[0] == i16::MIN`).
    pub quat_wxyz: Option<[f32; 4]>,
    /// Uncompensated VESC wheel speed in `m/s` (`NaN` -> `i16::MIN`).
    pub v_vesc_m_s: f32,
    /// Measured directional q-axis motor current in `A` (`NaN` -> `i16::MIN`).
    pub i_q_meas_a: f32,
    /// Effective propulsion gain `k_a` in `m/(s^2 * A)` (`None` -> `b7=0`, `0xFFFF`).
    pub propulsion_gain_m_s2_per_a: Option<f32>,
    /// Sustained terrain load `r_slow` in `m/s^2` (`None` -> `b8=0`, `i16::MIN`).
    pub r_slow_m_s2: Option<f32>,
    /// Ordered 620 Hz landing interval summary (`b5=1`).
    pub latched: Option<TrailContactLatchedSample>,
    /// Fallback single-sample landing extrema when `latched` is absent (`b12=1`).
    pub landing_fallback: Option<TrailContactFallbackSample>,
    /// Observer smoothly held direction factor in `[-1.0, 1.0]` (`NaN` -> `-128`).
    pub held_dir: f32,
}

impl TrailContactSampleV1 {
    /// Fixed byte size per stored CCM sample (`54` bytes).
    pub const SAMPLE_BYTES: usize = TRAIL_CONTACT_SAMPLE_BYTES;

    /// Return `dt` in seconds when `dt_us >= 1`, or `None` when `dt_us == 0`.
    #[must_use]
    pub fn dt_s(self) -> Option<f32> {
        (self.dt_us > 0).then(|| f32::from(self.dt_us) * 1.0e-6)
    }

    fn flags_and_meta_bits(&self, quat_drop: u16) -> u16 {
        let ka_valid = self.propulsion_gain_m_s2_per_a.is_some_and(f32::is_finite);
        let r_slow_valid = self.r_slow_m_s2.is_some_and(f32::is_finite);
        let has_latched = self.latched.is_some();
        let has_fallback = !has_latched && self.landing_fallback.is_some();
        let had_non_low_g = self.latched.is_some_and(|latch| latch.had_non_low_g);

        let mut bits = (quat_drop & 0b11) << META_QUAT_DROP_SHIFT;
        if self.flags.contains(TrailContactSampleFlags::ELIGIBLE) {
            bits |= META_ELIGIBLE;
        }
        if self.flags.contains(TrailContactSampleFlags::OBSERVER_VALID) {
            bits |= META_OBS_VALID;
        }
        if self.flags.contains(TrailContactSampleFlags::WHEELSLIP) {
            bits |= META_WHEELSLIP;
        }
        if self.flags.contains(TrailContactSampleFlags::IS_AIDED) {
            bits |= META_IS_AIDED;
        }
        if had_non_low_g {
            bits |= META_HAD_NON_LOW_G;
        }
        if has_latched {
            bits |= META_HAS_LATCHED;
        }
        if self.flags.contains(TrailContactSampleFlags::KA_CONVERGED) {
            bits |= META_KA_CONV;
        }
        if ka_valid {
            bits |= META_KA_VALID;
        }
        if r_slow_valid {
            bits |= META_R_SLOW_VALID;
        }
        if self.flags.contains(TrailContactSampleFlags::IMU_VALID) {
            bits |= META_IMU_VALID;
        }
        if has_fallback {
            bits |= META_HAS_FALLBACK;
        }
        if self
            .flags
            .contains(TrailContactSampleFlags::ANY_AHRS_TIMED_OUT)
        {
            bits |= META_ANY_AHRS_TIMED_OUT;
        }
        bits
    }

    /// Encode this sample into a fixed 54-byte little-endian CCM record.
    #[must_use]
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn encode(&self) -> [u8; Self::SAMPLE_BYTES] {
        let mut out = [0_u8; Self::SAMPLE_BYTES];
        let mut writer = LeWriter::new(&mut out);

        let (quat_drop, quat_s3) = encode_quat_smallest_three(self.quat_wxyz);
        let flags_and_meta = self.flags_and_meta_bits(quat_drop);

        let _ = writer.write_u32(self.ts_us);
        let _ = writer.write_u16(self.seq);
        let _ = writer.write_u16(self.dt_us);
        let _ = writer.write_u16(flags_and_meta);
        let _ = writer.write_i16(encode_opt_scaled_i16(self.a_free_raw_m_s2, SCALE_CMPS2));
        for ax in self.accel_g {
            let _ = writer.write_i16(encode_scaled_i16_or_nan(ax, SCALE_MILLI));
        }
        for gx in self.gyro_rad_s {
            let _ = writer.write_i16(encode_scaled_i16_or_nan(gx, SCALE_MILLI));
        }
        for qk in quat_s3 {
            let _ = writer.write_i16(qk);
        }
        let _ = writer.write_i16(encode_scaled_i16_or_nan(self.v_vesc_m_s, SCALE_MILLI));
        let _ = writer.write_i16(encode_scaled_i16_or_nan(self.i_q_meas_a, SCALE_CENTI));

        let k_a_q14 = if let Some(ka) = self.propulsion_gain_m_s2_per_a.filter(|v| v.is_finite()) {
            let scaled = ka.clamp(0.0, KA_Q14_MAX_INPUT) * SCALE_KA_Q14;
            let rounded = saturating_trunc_f32_to_u32(scaled + 0.5).min(65_534);
            u16::try_from(rounded).unwrap_or(65_534)
        } else {
            u16::MAX
        };
        let _ = writer.write_u16(k_a_q14);
        let _ = writer.write_i16(encode_opt_scaled_i16(self.r_slow_m_s2, SCALE_MILLI));

        let (norm_min_g, fz_max_mps2, post_lead_mps2, post_arm_mps2, dwell_us) =
            if let Some(latched) = self.latched {
                (
                    latched.accel_norm_min_g,
                    latched.f_z_world_max_mps2,
                    latched.post_leading_f_z_max_mps2,
                    latched.post_self_arm_f_z_max_mps2,
                    [
                        encode_opt_dwell_u16(latched.leading_low_g_us),
                        encode_opt_dwell_u16(latched.trailing_low_g_us),
                        encode_opt_dwell_u16(latched.max_contiguous_low_g_us),
                    ],
                )
            } else if let Some(fallback) = self.landing_fallback {
                (
                    fallback.accel_norm_min_g,
                    fallback.f_z_world_max_mps2,
                    None,
                    None,
                    [u16::MAX; 3],
                )
            } else {
                (None, None, None, None, [u16::MAX; 3])
            };

        let _ = writer.write_u16(encode_opt_mg_u16(norm_min_g));
        let _ = writer.write_i16(encode_opt_scaled_i16(fz_max_mps2, SCALE_CMPS2));
        let _ = writer.write_i16(encode_opt_scaled_i16(post_lead_mps2, SCALE_CMPS2));
        let _ = writer.write_i16(encode_opt_scaled_i16(post_arm_mps2, SCALE_CMPS2));
        for us in dwell_us {
            let _ = writer.write_u16(us);
        }

        let held_dir_q7 = if self.held_dir.is_finite() {
            let rounded = saturating_round_f32_to_i16(self.held_dir.clamp(-1.0, 1.0) * 127.0);
            i8::try_from(rounded.clamp(-127, 127)).unwrap_or(0)
        } else {
            i8::MIN
        };
        let _ = writer.write_i8(held_dir_q7);
        let _ = writer.write_u8(0);
        out
    }

    /// Decode a 54-byte little-endian `TrailContactInput` record back into engineering units.
    ///
    /// # Errors
    ///
    /// Returns [`TrailContactError`] if slice length != `54` or reserved metadata bits are non-zero.
    pub fn decode(raw: &[u8]) -> Result<Self, TrailContactError> {
        let bytes: &[u8; Self::SAMPLE_BYTES] = raw
            .try_into()
            .map_err(|_| TrailContactError::InvalidLength { actual: raw.len() })?;
        let err = cursor_to_contact_err(raw.len());
        let mut reader = LeReader::new(bytes);

        let ts_us = reader.read_u32().map_err(err)?;
        let seq = reader.read_u16().map_err(err)?;
        let dt_us = reader.read_u16().map_err(err)?;
        let meta = reader.read_u16().map_err(err)?;
        if meta & META_RESERVED_MASK != 0 {
            return Err(TrailContactError::InvalidMeta(meta));
        }

        let a_free_raw_m_s2 = decode_opt_scaled_i16(reader.read_i16().map_err(err)?, SCALE_CMPS2);
        let accel_g = read_scaled_i16_triple(&mut reader, SCALE_MILLI, raw.len())?;
        let gyro_rad_s = read_scaled_i16_triple(&mut reader, SCALE_MILLI, raw.len())?;
        let quat_s3 = [
            reader.read_i16().map_err(err)?,
            reader.read_i16().map_err(err)?,
            reader.read_i16().map_err(err)?,
        ];
        let quat_wxyz = decode_quat_smallest_three(
            (meta & META_QUAT_DROP_MASK) >> META_QUAT_DROP_SHIFT,
            quat_s3,
        );

        let v_vesc_m_s = decode_scaled_i16_or_nan(reader.read_i16().map_err(err)?, SCALE_MILLI);
        let i_q_meas_a = decode_scaled_i16_or_nan(reader.read_i16().map_err(err)?, SCALE_CENTI);
        let k_a_q14 = reader.read_u16().map_err(err)?;
        let propulsion_gain_m_s2_per_a = if (meta & META_KA_VALID) != 0 && k_a_q14 < u16::MAX {
            Some(f32::from(k_a_q14) / SCALE_KA_Q14)
        } else {
            None
        };
        let r_slow_raw = reader.read_i16().map_err(err)?;
        let r_slow_m_s2 = if (meta & META_R_SLOW_VALID) != 0 {
            decode_opt_scaled_i16(r_slow_raw, SCALE_MILLI)
        } else {
            None
        };

        let (latched, landing_fallback) = read_latched_or_fallback(&mut reader, meta, raw.len())?;

        let held_dir_q7 = reader.read_i8().map_err(err)?;
        let held_dir = if held_dir_q7 == i8::MIN {
            f32::NAN
        } else {
            f32::from(held_dir_q7) / 127.0
        };
        let reserved = reader.read_u8().map_err(err)?;
        if reserved != 0 {
            return Err(TrailContactError::InvalidMeta(u16::from(reserved)));
        }

        Ok(Self {
            ts_us,
            seq,
            dt_us,
            flags: decode_sample_flags(meta),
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
        })
    }
}

fn read_scaled_i16_triple(
    reader: &mut LeReader<'_>,
    scale: f32,
    total_len: usize,
) -> Result<[f32; 3], TrailContactError> {
    let err = cursor_to_contact_err(total_len);
    Ok([
        decode_scaled_i16_or_nan(reader.read_i16().map_err(err)?, scale),
        decode_scaled_i16_or_nan(reader.read_i16().map_err(err)?, scale),
        decode_scaled_i16_or_nan(reader.read_i16().map_err(err)?, scale),
    ])
}

fn read_latched_or_fallback(
    reader: &mut LeReader<'_>,
    meta: u16,
    total_len: usize,
) -> Result<
    (
        Option<TrailContactLatchedSample>,
        Option<TrailContactFallbackSample>,
    ),
    TrailContactError,
> {
    let err = cursor_to_contact_err(total_len);
    let norm_min_g = decode_opt_mg_u16(reader.read_u16().map_err(err)?);
    let fz_max_mps2 = decode_opt_scaled_i16(reader.read_i16().map_err(err)?, SCALE_CMPS2);
    let post_lead_mps2 = decode_opt_scaled_i16(reader.read_i16().map_err(err)?, SCALE_CMPS2);
    let post_arm_mps2 = decode_opt_scaled_i16(reader.read_i16().map_err(err)?, SCALE_CMPS2);
    let lead_us = decode_opt_dwell_u16(reader.read_u16().map_err(err)?);
    let trail_us = decode_opt_dwell_u16(reader.read_u16().map_err(err)?);
    let max_us = decode_opt_dwell_u16(reader.read_u16().map_err(err)?);

    let has_latched = (meta & META_HAS_LATCHED) != 0;
    let has_fallback = !has_latched && (meta & META_HAS_FALLBACK) != 0;
    let latched = has_latched.then_some(TrailContactLatchedSample {
        accel_norm_min_g: norm_min_g,
        f_z_world_max_mps2: fz_max_mps2,
        had_non_low_g: (meta & META_HAD_NON_LOW_G) != 0,
        post_leading_f_z_max_mps2: post_lead_mps2,
        post_self_arm_f_z_max_mps2: post_arm_mps2,
        leading_low_g_us: lead_us,
        trailing_low_g_us: trail_us,
        max_contiguous_low_g_us: max_us,
    });
    let landing_fallback = has_fallback.then_some(TrailContactFallbackSample {
        accel_norm_min_g: norm_min_g,
        f_z_world_max_mps2: fz_max_mps2,
    });
    Ok((latched, landing_fallback))
}

const fn decode_sample_flags(meta: u16) -> TrailContactSampleFlags {
    TrailContactSampleFlags::EMPTY
        .with_set(
            TrailContactSampleFlags::ELIGIBLE,
            (meta & META_ELIGIBLE) != 0,
        )
        .with_set(
            TrailContactSampleFlags::OBSERVER_VALID,
            (meta & META_OBS_VALID) != 0,
        )
        .with_set(
            TrailContactSampleFlags::WHEELSLIP,
            (meta & META_WHEELSLIP) != 0,
        )
        .with_set(
            TrailContactSampleFlags::IS_AIDED,
            (meta & META_IS_AIDED) != 0,
        )
        .with_set(
            TrailContactSampleFlags::KA_CONVERGED,
            (meta & META_KA_CONV) != 0,
        )
        .with_set(
            TrailContactSampleFlags::IMU_VALID,
            (meta & META_IMU_VALID) != 0,
        )
        .with_set(
            TrailContactSampleFlags::ANY_AHRS_TIMED_OUT,
            (meta & META_ANY_AHRS_TIMED_OUT) != 0,
        )
}

/// 72-byte little-endian cmd `48` telemetry snapshot for the 3-channel contact observer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailContactTelemetryV1 {
    /// Wire schema version (`1`).
    pub schema_version: u16,
    /// Monotonic device elapsed microseconds accumulated on firmware clock.
    pub device_time_us: u64,
    /// Number of contact observer ticks folded since the previous cmd 48 poll.
    pub interval_sample_count: u16,
    /// Monotonic counter incremented once per disengage/reset transition.
    pub reset_generation: u16,
    /// Latest tick discrete contact regime.
    pub regime_latest: ContactRegime,
    /// Non-zero (`true`) when the contact observer output was valid on the latest tick.
    pub valid_latest: bool,
    /// Latest tick contact flags.
    pub flags_latest: ContactFlags,
    /// Bitwise OR of contact flags across all valid ticks in the poll interval.
    pub flags_latched: ContactFlags,
    /// Latest normal load `n_z_filt` in `g` (`NaN` when invalid/empty).
    pub normal_load_g_latest: f32,
    /// Latest decaying obstacle memory (`NaN` when invalid/empty).
    pub obstacle_memory_latest: f32,
    /// Minimum `traction_coupling` observed in the interval (`NaN` when empty/invalid).
    pub traction_coupling_min: f32,
    /// Maximum `runaway_spin_score` observed in the interval (`NaN` when empty/invalid).
    pub runaway_spin_max: f32,
    /// Maximum `obstacle_contact` observed in the interval (`NaN` when empty/invalid).
    pub obstacle_contact_max: f32,
    /// Maximum `admittance_excess` (`m/s^2`) observed in the interval (`NaN` when empty/invalid).
    pub admittance_excess_max_mps2: f32,
    /// Maximum `slip_med` (`m/s^2`) observed in the interval (`NaN` when empty/invalid).
    pub slip_med_max_mps2: f32,
    /// Latest `kinematics_aid_trust` (`NaN` when invalid/empty).
    pub kinematics_aid_trust_latest: f32,
    /// Latest `apparent_mass_ratio` (`NaN` when unavailable/invalid).
    pub apparent_mass_ratio_latest: f32,
    /// Gap-merged (`< 200 ms`) unloaded spin episode count opened during this interval.
    pub unloaded_spin_episodes: u16,
    /// Gap-merged (`< 200 ms`) airborne episode count opened during this interval.
    pub airborne_episodes: u16,
    /// Gap-merged (`< 200 ms`) obstacle episode count opened during this interval.
    pub obstacle_episodes_total: u16,
    /// Obstacle episodes reaching `>= 80 ms` duration during this interval.
    pub obstacle_episodes_ge_80ms: u16,
    /// Maximum obstacle episode duration (`ms`, including ongoing episode) in this interval.
    pub obstacle_max_episode_ms: u16,
    /// Maximum unloaded spin episode duration (`ms`, including ongoing episode) in this interval.
    pub unloaded_spin_max_episode_ms: u16,
}

impl Default for TrailContactTelemetryV1 {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl TrailContactTelemetryV1 {
    /// Fixed wire size of a complete `[101, 48, ...]` reply (`72` bytes).
    pub const RESPONSE_BYTES: usize = TRAIL_CONTACT_TELEMETRY_BYTES;

    /// Zeroed/NaN-initialized contact telemetry packet carrying schema version `1`.
    pub const DEFAULT: Self = Self {
        schema_version: CONTACT_TELEMETRY_SCHEMA_VERSION,
        device_time_us: 0,
        interval_sample_count: 0,
        reset_generation: 0,
        regime_latest: ContactRegime::Grounded,
        valid_latest: false,
        flags_latest: ContactFlags::EMPTY,
        flags_latched: ContactFlags::EMPTY,
        normal_load_g_latest: f32::NAN,
        obstacle_memory_latest: f32::NAN,
        traction_coupling_min: f32::NAN,
        runaway_spin_max: f32::NAN,
        obstacle_contact_max: f32::NAN,
        admittance_excess_max_mps2: f32::NAN,
        slip_med_max_mps2: f32::NAN,
        kinematics_aid_trust_latest: f32::NAN,
        apparent_mass_ratio_latest: f32::NAN,
        unloaded_spin_episodes: 0,
        airborne_episodes: 0,
        obstacle_episodes_total: 0,
        obstacle_episodes_ge_80ms: 0,
        obstacle_max_episode_ms: 0,
        unloaded_spin_max_episode_ms: 0,
    };

    /// Encode `[101, 48, ...]` into `out`, returning `Some(72)`.
    #[must_use]
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn encode_response_into(&self, out: &mut [u8]) -> Option<usize> {
        let out = out.get_mut(..Self::RESPONSE_BYTES)?;
        let mut writer = LeWriter::new(out);
        writer.write_u8(FLOAT_OUT_BOY_PACKAGE_ID).ok()?;
        writer.write_u8(TRAIL_CONTACT_TELEMETRY_COMMAND).ok()?;
        writer.write_u16(self.schema_version).ok()?;
        writer.write_u64(self.device_time_us).ok()?;
        writer.write_u16(self.interval_sample_count).ok()?;
        writer.write_u16(self.reset_generation).ok()?;
        writer.write_u8(self.regime_latest.id()).ok()?;
        writer.write_bool(self.valid_latest).ok()?;
        writer.write_u16(self.flags_latest.bits()).ok()?;
        writer.write_u16(self.flags_latched.bits()).ok()?;
        writer.write_u16(0).ok()?;
        for value in [
            self.normal_load_g_latest,
            self.obstacle_memory_latest,
            self.traction_coupling_min,
            self.runaway_spin_max,
            self.obstacle_contact_max,
            self.admittance_excess_max_mps2,
            self.slip_med_max_mps2,
            self.kinematics_aid_trust_latest,
            self.apparent_mass_ratio_latest,
        ] {
            writer.write_f32(value).ok()?;
        }
        for count in [
            self.unloaded_spin_episodes,
            self.airborne_episodes,
            self.obstacle_episodes_total,
            self.obstacle_episodes_ge_80ms,
            self.obstacle_max_episode_ms,
            self.unloaded_spin_max_episode_ms,
        ] {
            writer.write_u16(count).ok()?;
        }
        Some(writer.written())
    }

    /// Encode the complete 72-byte `[101, 48, ...]` response packet.
    #[must_use]
    pub fn encode_response(&self) -> [u8; Self::RESPONSE_BYTES] {
        let mut out = [0_u8; Self::RESPONSE_BYTES];
        let _ = self.encode_response_into(&mut out);
        out
    }

    /// Decode a 72-byte `[101, 48, ...]` contact telemetry response packet.
    ///
    /// # Errors
    ///
    /// Returns [`TrailContactError`] if length, header, schema version, regime, boolean byte,
    /// or reserved padding is invalid.
    pub fn decode_response(response: &[u8]) -> Result<Self, TrailContactError> {
        let payload = parse_fixed_app_data_request::<{ Self::RESPONSE_BYTES - 2 }>(
            response,
            FLOAT_OUT_BOY_PACKAGE_ID,
            TRAIL_CONTACT_TELEMETRY_COMMAND,
        )
        .map_err(TrailContactError::Frame)?;

        let err = cursor_to_contact_err(response.len());
        let mut reader = LeReader::new(payload);
        let schema_version = reader.read_u16().map_err(err)?;
        if schema_version != CONTACT_TELEMETRY_SCHEMA_VERSION {
            return Err(TrailContactError::UnsupportedVersion(schema_version));
        }

        let device_time_us = reader.read_u64().map_err(err)?;
        let interval_sample_count = reader.read_u16().map_err(err)?;
        let reset_generation = reader.read_u16().map_err(err)?;
        let regime_byte = reader.read_u8().map_err(err)?;
        let regime_latest = ContactRegime::from_wire_id(regime_byte)
            .ok_or(TrailContactError::InvalidRegime(regime_byte))?;
        let valid_latest = reader
            .read_bool()
            .map_err(bool_to_contact_err(response.len()))?;
        let flags_latest = ContactFlags::from_bits(reader.read_u16().map_err(err)?);
        let flags_latched = ContactFlags::from_bits(reader.read_u16().map_err(err)?);
        let reserved_pad = reader.read_u16().map_err(err)?;
        if reserved_pad != 0 {
            return Err(TrailContactError::InvalidMeta(reserved_pad));
        }

        Ok(Self {
            schema_version,
            device_time_us,
            interval_sample_count,
            reset_generation,
            regime_latest,
            valid_latest,
            flags_latest,
            flags_latched,
            normal_load_g_latest: reader.read_f32().map_err(err)?,
            obstacle_memory_latest: reader.read_f32().map_err(err)?,
            traction_coupling_min: reader.read_f32().map_err(err)?,
            runaway_spin_max: reader.read_f32().map_err(err)?,
            obstacle_contact_max: reader.read_f32().map_err(err)?,
            admittance_excess_max_mps2: reader.read_f32().map_err(err)?,
            slip_med_max_mps2: reader.read_f32().map_err(err)?,
            kinematics_aid_trust_latest: reader.read_f32().map_err(err)?,
            apparent_mass_ratio_latest: reader.read_f32().map_err(err)?,
            unloaded_spin_episodes: reader.read_u16().map_err(err)?,
            airborne_episodes: reader.read_u16().map_err(err)?,
            obstacle_episodes_total: reader.read_u16().map_err(err)?,
            obstacle_episodes_ge_80ms: reader.read_u16().map_err(err)?,
            obstacle_max_episode_ms: reader.read_u16().map_err(err)?,
            unloaded_spin_max_episode_ms: reader.read_u16().map_err(err)?,
        })
    }
}

/// Encode a `TrailContactTelemetry` request packet `[101, 48]`.
#[must_use]
pub const fn encode_trail_contact_telemetry_request() -> [u8; 2] {
    [FLOAT_OUT_BOY_PACKAGE_ID, TRAIL_CONTACT_TELEMETRY_COMMAND]
}

/// Encode `[1, 6, mask_le_0, mask_le_1, holdoff_ms_le_0, holdoff_ms_le_1]` payload for
/// `DataRecordRequest` to arm Profile 2 post-trigger holdoff on a `ContactFlags` bitmask.
#[must_use]
pub const fn encode_trail_contact_trigger_payload(
    trigger_mask: ContactFlags,
    holdoff_ms: u16,
) -> [u8; 6] {
    let mask = trigger_mask.bits().to_le_bytes();
    let holdoff = holdoff_ms.to_le_bytes();
    [
        1,
        TRAIL_CONTACT_TRIGGER_SUBCOMMAND,
        mask[0],
        mask[1],
        holdoff[0],
        holdoff[1],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quat_angle_deg(a: [f32; 4], b: [f32; 4]) -> f64 {
        let dot: f64 = a
            .iter()
            .zip(b.iter())
            .map(|(&x, &y)| f64::from(x) * f64::from(y))
            .sum();
        let sign = if dot < 0.0 { -1.0 } else { 1.0 };
        let diff_norm = a
            .iter()
            .zip(b.iter())
            .map(|(&x, &y)| {
                let d = f64::from(x) - sign * f64::from(y);
                d * d
            })
            .sum::<f64>()
            .sqrt();
        let sum_norm = a
            .iter()
            .zip(b.iter())
            .map(|(&x, &y)| {
                let s = f64::from(x) + sign * f64::from(y);
                s * s
            })
            .sum::<f64>()
            .sqrt();
        2.0 * diff_norm.atan2(sum_norm).to_degrees()
    }

    #[test]
    fn contact_header_round_trips_and_validates_fields() {
        let hdr = TrailContactHeaderV1 {
            sample_count: 1175,
            schema_version: 1,
            sample_size: 54,
            sample_rate_hz: 500,
            decimation: 1,
            config_crc32: ConfigCrc32::from_raw(0xDEAD_BEEF),
            wheel_radius_m: 0.133,
            rho_body_m: [-0.22, 0.01, 0.04],
            trail_mode: TrailMode::ObserverOnly,
        };
        let wire = hdr.encode_response();
        assert_eq!(wire.len(), 33);
        assert_eq!(wire[0], 101);
        assert_eq!(wire[1], 42);
        assert_eq!(&wire[2..6], &1175_u32.to_be_bytes());
        assert_eq!(wire[6], 0x82);
        assert_eq!(TrailContactHeaderV1::decode_response(&wire), Ok(hdr));

        let mut bad_tag = wire;
        bad_tag[6] = 0x81;
        assert_eq!(
            TrailContactHeaderV1::decode_response(&bad_tag),
            Err(TrailContactError::UnexpectedHeader)
        );
        let mut bad_dec = wire;
        bad_dec[11] = 0;
        assert_eq!(
            TrailContactHeaderV1::decode_response(&bad_dec),
            Err(TrailContactError::InvalidDecimation)
        );
        let mut bad_size = wire;
        bad_size[8] = 31;
        assert_eq!(
            TrailContactHeaderV1::decode_response(&bad_size),
            Err(TrailContactError::InvalidSampleSize {
                expected: 54,
                actual: 31,
            })
        );
    }

    #[test]
    fn quat_smallest_three_bounds_worst_case_error_under_0_0045_deg() {
        let cases = [
            [1.0_f32, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.5, 0.5, 0.5, 0.5],
            [-0.5, 0.5, -0.5, 0.5],
            [0.707_106_77, 0.707_106_77, 0.0, 0.0],
            [0.123, -0.456, 0.789, -0.391],
            [-0.923_879_5, 0.220_942_4, 0.220_942_4, 0.220_942_4],
        ];
        for raw in cases {
            let norm =
                (raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2] + raw[3] * raw[3]).sqrt();
            let unit = [raw[0] / norm, raw[1] / norm, raw[2] / norm, raw[3] / norm];
            let (drop, packed) = encode_quat_smallest_three(Some(unit));
            let decoded = decode_quat_smallest_three(drop, packed).expect("valid quat");
            let err_deg = quat_angle_deg(unit, decoded);
            assert!(
                err_deg <= 0.0045,
                "unit={unit:?} decoded={decoded:?} err_deg={err_deg}"
            );
        }
        assert_eq!(encode_quat_smallest_three(None).1[0], i16::MIN);
        assert_eq!(
            encode_quat_smallest_three(Some([0.0, 0.0, 0.0, 0.0])).1[0],
            i16::MIN
        );
        assert_eq!(decode_quat_smallest_three(0, [i16::MIN, 0, 0]), None);
    }

    #[test]
    fn contact_sample_round_trips_latched_fallback_and_sentinels() {
        let latched_sample = TrailContactSampleV1 {
            ts_us: 0x1234_5678,
            seq: 42_001,
            dt_us: 2000,
            flags: TrailContactSampleFlags::ELIGIBLE
                | TrailContactSampleFlags::OBSERVER_VALID
                | TrailContactSampleFlags::IS_AIDED
                | TrailContactSampleFlags::IMU_VALID
                | TrailContactSampleFlags::KA_CONVERGED
                | TrailContactSampleFlags::ANY_AHRS_TIMED_OUT,
            a_free_raw_m_s2: Some(2.45),
            accel_g: [-0.25, 0.12, 1.05],
            gyro_rad_s: [0.15, -1.85, 0.62],
            quat_wxyz: Some([0.5, 0.5, 0.5, 0.5]),
            v_vesc_m_s: 6.42,
            i_q_meas_a: 28.15,
            propulsion_gain_m_s2_per_a: Some(0.0885),
            r_slow_m_s2: Some(1.32),
            latched: Some(TrailContactLatchedSample {
                accel_norm_min_g: Some(0.28),
                f_z_world_max_mps2: Some(19.45),
                had_non_low_g: true,
                post_leading_f_z_max_mps2: None,
                post_self_arm_f_z_max_mps2: Some(18.10),
                leading_low_g_us: Some(40_000),
                trailing_low_g_us: Some(0),
                max_contiguous_low_g_us: Some(42_000),
            }),
            landing_fallback: None,
            held_dir: -1.0,
        };
        let wire = latched_sample.encode();
        assert_eq!(wire.len(), 54);
        assert_eq!(&wire[0..4], &0x1234_5678_u32.to_le_bytes());
        assert_eq!(wire[53], 0);
        let dec = TrailContactSampleV1::decode(&wire).expect("decodes latched");
        assert_eq!(dec.ts_us, latched_sample.ts_us);
        assert_eq!(dec.seq, latched_sample.seq);
        assert_eq!(dec.dt_us, 2000);
        assert_eq!(dec.flags, latched_sample.flags);
        assert!((dec.a_free_raw_m_s2.unwrap() - 2.45).abs() <= 0.01);
        assert!((dec.propulsion_gain_m_s2_per_a.unwrap() - 0.0885).abs() <= 1.0e-4);
        let dec_latched = dec.latched.expect("latched present");
        assert!(dec_latched.had_non_low_g);
        assert!(dec_latched.post_leading_f_z_max_mps2.is_none());
        assert!((dec_latched.post_self_arm_f_z_max_mps2.unwrap() - 18.10).abs() <= 0.01);
        assert_eq!(dec_latched.leading_low_g_us, Some(40_000));
        assert!((dec.held_dir - (-1.0)).abs() <= 0.01);

        // Fallback + non-finite sentinels round-trip cleanly without saturating to sentinel.
        let fallback_sample = TrailContactSampleV1 {
            dt_us: 0,
            a_free_raw_m_s2: None,
            accel_g: [f32::NAN, f32::INFINITY, -50.0],
            gyro_rad_s: [f32::NEG_INFINITY, 0.0, 50.0],
            quat_wxyz: None,
            v_vesc_m_s: f32::NAN,
            i_q_meas_a: 500.0,
            propulsion_gain_m_s2_per_a: None,
            r_slow_m_s2: None,
            latched: None,
            landing_fallback: Some(TrailContactFallbackSample {
                accel_norm_min_g: Some(0.95),
                f_z_world_max_mps2: Some(9.81),
            }),
            held_dir: f32::NAN,
            ..TrailContactSampleV1::default()
        };
        let dec_fb =
            TrailContactSampleV1::decode(&fallback_sample.encode()).expect("decodes fallback");
        assert!(dec_fb.dt_s().is_none());
        assert!(dec_fb.a_free_raw_m_s2.is_none());
        assert!(dec_fb.accel_g[0].is_nan());
        assert!(dec_fb.accel_g[1].is_nan());
        assert!((dec_fb.accel_g[2] - (-32.767)).abs() < 1.0e-3);
        assert!(dec_fb.quat_wxyz.is_none());
        assert!(dec_fb.v_vesc_m_s.is_nan());
        assert!((dec_fb.i_q_meas_a - 327.67).abs() < 1.0e-2);
        assert!(dec_fb.latched.is_none());
        let fb = dec_fb.landing_fallback.expect("fallback present");
        assert!((fb.accel_norm_min_g.unwrap() - 0.95).abs() <= 0.001);
        assert!((fb.f_z_world_max_mps2.unwrap() - 9.81).abs() <= 0.01);
        assert!(dec_fb.held_dir.is_nan());
    }

    #[test]
    fn contact_telemetry_packet_round_trips_72_bytes() {
        let pkt = TrailContactTelemetryV1 {
            schema_version: CONTACT_TELEMETRY_SCHEMA_VERSION,
            device_time_us: 9_876_543_210,
            interval_sample_count: 25,
            reset_generation: 3,
            regime_latest: ContactRegime::ObstacleContact,
            valid_latest: true,
            flags_latest: ContactFlags::IMPACT_HORIZONTAL | ContactFlags::OBSTACLE_BLOCKED,
            flags_latched: ContactFlags::ALL,
            normal_load_g_latest: 1.15,
            obstacle_memory_latest: 0.72,
            traction_coupling_min: 0.88,
            runaway_spin_max: 0.05,
            obstacle_contact_max: 0.91,
            admittance_excess_max_mps2: 2.34,
            slip_med_max_mps2: 0.42,
            kinematics_aid_trust_latest: 0.95,
            apparent_mass_ratio_latest: 1.04,
            unloaded_spin_episodes: 1,
            airborne_episodes: 2,
            obstacle_episodes_total: 4,
            obstacle_episodes_ge_80ms: 3,
            obstacle_max_episode_ms: 140,
            unloaded_spin_max_episode_ms: 85,
        };
        let wire = pkt.encode_response();
        assert_eq!(wire.len(), 72);
        assert_eq!(&wire[0..2], &[101, 48]);
        assert_eq!(TrailContactTelemetryV1::decode_response(&wire), Ok(pkt));

        let default_wire = TrailContactTelemetryV1::default().encode_response();
        let default_dec =
            TrailContactTelemetryV1::decode_response(&default_wire).expect("default decodes");
        assert!(default_dec.normal_load_g_latest.is_nan());
        assert!(default_dec.apparent_mass_ratio_latest.is_nan());
    }
}
