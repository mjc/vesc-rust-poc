//! Shared `no_std` wire codecs for Trail Feel session info and interval-latched telemetry.

use crate::app_data::{FixedAppDataRequestError, parse_fixed_app_data_request};
use crate::buffer::saturating_round_f32_to_i16;
use crate::trail::{
    FLOAT_OUT_BOY_PACKAGE_ID, TRAIL_SESSION_INFO_COMMAND, TRAIL_TELEMETRY_COMMAND, TrailConfigV1,
    TrailMode, read_array, read_f32_le, write_bytes,
};

/// Command ID for Float Out Boy data-recorder control and status requests.
pub const DATA_RECORDER_REQUEST_COMMAND: u8 = 41;
/// Command ID for Float Out Boy data-recorder header responses.
pub const DATA_RECORDER_HEADER_COMMAND: u8 = 42;
/// Command ID for Float Out Boy data-recorder sample payload pages.
pub const DATA_RECORDER_DATA_COMMAND: u8 = 43;
/// Data-recorder control subcommand byte (`[1, 5, profile]`) selecting active capture format.
pub const DATA_RECORDER_PROFILE_SUBCOMMAND: u8 = 5;

/// Fixed sample size in bytes for the `TrailTuning` high-rate CCM RAM recorder profile.
pub const TRAIL_TUNING_SAMPLE_BYTES: usize = 31;
/// Fixed response size in bytes for `[101, 42, ...]` when the `TrailTuning` profile is active.
pub const TRAIL_TUNING_HEADER_BYTES: usize = 12;
/// Discriminator byte placed at header offset `6` to identify `TrailTuning` headers vs `Compact`.
pub const TRAIL_TUNING_HEADER_PROFILE_TAG: u8 = 0x81;

/// Selectable Float Out Boy CCM RAM data-recorder profile.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum DataRecorderProfile {
    /// Default Float Out Boy 13-item `float16_auto` recorder format (backward compatible).
    #[default]
    Compact = 0,
    /// Fixed-point 31-byte Trail Feel tuning profile with raw `u32` gate and limit bitmasks.
    TrailTuning = 1,
}

impl From<DataRecorderProfile> for u8 {
    fn from(profile: DataRecorderProfile) -> Self {
        match profile {
            DataRecorderProfile::Compact => 0,
            DataRecorderProfile::TrailTuning => 1,
        }
    }
}

/// Error returned when decoding a [`DataRecorderProfile`] discriminant or acknowledgement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DataRecorderProfileError {
    /// Acknowledgement frame length did not match the expected 5-byte shape.
    InvalidLength {
        /// Actual byte count received.
        actual: usize,
    },
    /// Frame prefix did not match `[101, 41, 1, 5]`.
    UnexpectedHeader,
    /// Unknown [`DataRecorderProfile`] discriminant byte.
    InvalidProfile(u8),
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for DataRecorderProfileError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidLength { actual } => {
                write!(
                    f,
                    "invalid data-recorder profile ack length: {actual} bytes"
                )
            }
            Self::UnexpectedHeader => f.write_str("unexpected data-recorder profile ack header"),
            Self::InvalidProfile(value) => write!(f, "invalid data-recorder profile: {value}"),
        }
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for DataRecorderProfileError {}

/// Failure while decoding a Trail Feel session-info, telemetry, or sample payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrailTelemetryError {
    /// Byte slice length did not match the expected record size.
    InvalidLength {
        /// Actual byte count received.
        actual: usize,
    },
    /// Fixed app-data frame header did not match the expected length, package ID, or command ID.
    Frame(FixedAppDataRequestError),
    /// Telemetry schema version is unsupported.
    UnsupportedVersion(u16),
    /// Unknown [`TrailMode`] discriminant.
    InvalidMode(u8),
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for TrailTelemetryError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidLength { actual } => {
                write!(f, "invalid trail telemetry length: {actual} bytes")
            }
            Self::Frame(error) => write!(f, "invalid trail telemetry frame: {error}"),
            Self::UnsupportedVersion(version) => {
                write!(f, "unsupported trail telemetry schema version: {version}")
            }
            Self::InvalidMode(mode) => write!(f, "invalid trail mode: {mode}"),
        }
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for TrailTelemetryError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Frame(error) => Some(error),
            _ => None,
        }
    }
}

/// Failure while decoding a `TrailTuning` data-recorder header response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrailTuningHeaderError {
    /// Byte slice length did not match [`TrailTuningHeaderV1::RESPONSE_BYTES`].
    InvalidLength {
        /// Actual byte count received.
        actual: usize,
    },
    /// Package ID, command ID, or profile discriminator byte did not match `TrailTuning`.
    UnexpectedHeader,
    /// Recorder header schema version is unsupported.
    UnsupportedVersion(u8),
    /// Reported sample stride did not match [`TRAIL_TUNING_SAMPLE_BYTES`].
    InvalidSampleSize {
        /// Expected sample size in bytes.
        expected: u8,
        /// Sample size byte reported by firmware.
        actual: u8,
    },
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for TrailTuningHeaderError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidLength { actual } => {
                write!(f, "invalid TrailTuning header length: {actual} bytes")
            }
            Self::UnexpectedHeader => f.write_str("unexpected TrailTuning header tag or command"),
            Self::UnsupportedVersion(version) => {
                write!(
                    f,
                    "unsupported TrailTuning header schema version: {version}"
                )
            }
            Self::InvalidSampleSize { expected, actual } => {
                write!(
                    f,
                    "invalid TrailTuning sample size: expected {expected} bytes, got {actual}"
                )
            }
        }
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for TrailTuningHeaderError {}

fn read_telemetry_array<const N: usize>(
    bytes: &[u8],
    offset: usize,
) -> Result<[u8; N], TrailTelemetryError> {
    read_array::<N>(bytes, offset).ok_or(TrailTelemetryError::InvalidLength {
        actual: bytes.len(),
    })
}

fn read_telemetry_f32_le(bytes: &[u8], offset: usize) -> Result<f32, TrailTelemetryError> {
    read_f32_le(bytes, offset).ok_or(TrailTelemetryError::InvalidLength {
        actual: bytes.len(),
    })
}

impl TryFrom<u8> for DataRecorderProfile {
    type Error = DataRecorderProfileError;

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Compact),
            1 => Ok(Self::TrailTuning),
            other => Err(DataRecorderProfileError::InvalidProfile(other)),
        }
    }
}

/// Active schema version for [`TrailSessionInfoV1`] and [`TrailTelemetryV1`].
pub const TRAIL_TELEMETRY_SCHEMA_VERSION: u16 = 1;

macro_rules! trail_bitmask {
    (
        $(#[$meta:meta])*
        $vis:vis struct $name:ident(u32);
    ) => {
        $(#[$meta])*
        #[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
        #[repr(transparent)]
        $vis struct $name(u32);

        impl $name {
            /// Empty bitmask with no bits set.
            pub const EMPTY: Self = Self(0);

            /// Construct a typed mask from raw `u32` wire bits.
            #[must_use]
            pub const fn from_bits(bits: u32) -> Self {
                Self(bits)
            }

            /// Extract the raw `u32` wire bits.
            #[must_use]
            pub const fn bits(self) -> u32 {
                self.0
            }

            /// Returns `true` when no bits are set.
            #[must_use]
            pub const fn is_empty(self) -> bool {
                self.0 == 0
            }

            /// Returns `true` when every bit in `other` is set in `self`.
            #[must_use]
            pub const fn contains(self, other: Self) -> bool {
                (self.0 & other.0) == other.0
            }

            /// Returns `true` when any bit in `other` is set in `self`.
            #[must_use]
            pub const fn intersects(self, other: Self) -> bool {
                (self.0 & other.0) != 0
            }

            /// Return the bitwise OR of `self` and `other` in `const` contexts.
            #[must_use]
            pub const fn union(self, other: Self) -> Self {
                Self(self.0 | other.0)
            }

            /// Set all bits from `other` into `self` in `const` contexts.
            pub const fn insert(&mut self, other: Self) {
                self.0 |= other.0;
            }
        }

        impl core::ops::BitOr for $name {
            type Output = Self;

            #[inline]
            fn bitor(self, rhs: Self) -> Self::Output {
                Self(self.0 | rhs.0)
            }
        }

        impl core::ops::BitOrAssign for $name {
            #[inline]
            fn bitor_assign(&mut self, rhs: Self) {
                self.0 |= rhs.0;
            }
        }

        impl core::ops::BitAnd for $name {
            type Output = Self;

            #[inline]
            fn bitand(self, rhs: Self) -> Self::Output {
                Self(self.0 & rhs.0)
            }
        }

        impl core::ops::BitAndAssign for $name {
            #[inline]
            fn bitand_assign(&mut self, rhs: Self) {
                self.0 &= rhs.0;
            }
        }

        #[cfg(any(test, feature = "fmt"))]
        impl core::fmt::LowerHex for $name {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                core::fmt::LowerHex::fmt(&self.0, f)
            }
        }

        #[cfg(any(test, feature = "fmt"))]
        impl core::fmt::UpperHex for $name {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                core::fmt::UpperHex::fmt(&self.0, f)
            }
        }

        #[cfg(any(test, feature = "fmt"))]
        impl core::fmt::Display for $name {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                write!(f, "0x{:08x}", self.0)
            }
        }
    };
}

trail_bitmask! {
    /// Strongly typed `u32` eligibility/gating bitmask (`TRAIL_GATE_*`).
    pub struct TrailGateMask(u32);
}

trail_bitmask! {
    /// Strongly typed `u32` limiter and protection event bitmask (`TRAIL_LIMIT_*`).
    pub struct TrailLimitMask(u32);
}

trail_bitmask! {
    /// Strongly typed `u32` shadow Phase-1 experiments validity bitmask (`TRAIL_EXP_*`).
    pub struct TrailExperimentsMask(u32);
}

/// `gate_mask` bit 0: configured `TrailMode` is `ObserverOnly` or `TrailFeel`.
pub const TRAIL_GATE_MODE_ENABLED: TrailGateMask = TrailGateMask::from_bits(1 << 0);
/// `gate_mask` bit 1: `run_state` is `Running`.
pub const TRAIL_GATE_RUNNING: TrailGateMask = TrailGateMask::from_bits(1 << 1);
/// `gate_mask` bit 2: ride mode is `Normal` or `HandTest`.
pub const TRAIL_GATE_MODE_ELIGIBLE: TrailGateMask = TrailGateMask::from_bits(1 << 2);
/// `gate_mask` bit 3: board orientation is `Upright`.
pub const TRAIL_GATE_UPRIGHT: TrailGateMask = TrailGateMask::from_bits(1 << 3);
/// `gate_mask` bit 4: `ReverseStop` is inactive.
pub const TRAIL_GATE_NOT_REVERSE_STOP: TrailGateMask = TrailGateMask::from_bits(1 << 4);
/// `gate_mask` bit 5: observer is primed and emitting valid `a_load`.
pub const TRAIL_GATE_OBSERVER_VALID: TrailGateMask = TrailGateMask::from_bits(1 << 5);
/// `gate_mask` bit 6: `shadow_eval` enabled in config.
pub const TRAIL_GATE_SHADOW_ENABLED: TrailGateMask = TrailGateMask::from_bits(1 << 6);
/// `gate_mask` bit 7: active `TrailFeel` compensation loop permitted.
pub const TRAIL_GATE_TRAIL_FEEL_ACTIVE: TrailGateMask = TrailGateMask::from_bits(1 << 7);
/// `gate_mask` bit 8: latest control tick actively evaluated the shadow branch (not bypassed).
pub const TRAIL_GATE_SHADOW_ACTIVE: TrailGateMask = TrailGateMask::from_bits(1 << 8);
/// `gate_mask` bit 9: deferred companion config EEPROM write reached terminal failure.
pub const TRAIL_GATE_CONFIG_PERSIST_FAILED: TrailGateMask = TrailGateMask::from_bits(1 << 9);
/// `gate_mask` bit 31: fault or active protection condition observed (tests bit-31 `u32` preservation).
pub const TRAIL_GATE_PROTECTION_OR_FAULT_PRESENT: TrailGateMask = TrailGateMask::from_bits(1 << 31);

/// `limit_mask` bit 0: wheelslip detected.
pub const TRAIL_LIMIT_WHEELSLIP: TrailLimitMask = TrailLimitMask::from_bits(1 << 0);
/// `limit_mask` bit 1: duty pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_DUTY: TrailLimitMask = TrailLimitMask::from_bits(1 << 1);
/// `limit_mask` bit 2: speed pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_SPEED: TrailLimitMask = TrailLimitMask::from_bits(1 << 2);
/// `limit_mask` bit 3: high/low voltage pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_VOLTAGE: TrailLimitMask = TrailLimitMask::from_bits(1 << 3);
/// `limit_mask` bit 4: thermal pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_TEMP: TrailLimitMask = TrailLimitMask::from_bits(1 << 4);
/// `limit_mask` bit 5: error pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_ERROR: TrailLimitMask = TrailLimitMask::from_bits(1 << 5);
/// `limit_mask` bit 6: startup centering active.
pub const TRAIL_LIMIT_CENTERING: TrailLimitMask = TrailLimitMask::from_bits(1 << 6);
/// `limit_mask` bit 7: `theta_load` clamped to `theta_load_max_deg`.
pub const TRAIL_LIMIT_THETA_CLAMPED: TrailLimitMask = TrailLimitMask::from_bits(1 << 7);
/// `limit_mask` bit 8: `theta_load` rate limited by slew ceiling.
pub const TRAIL_LIMIT_SLEW_LIMITED: TrailLimitMask = TrailLimitMask::from_bits(1 << 8);
/// `limit_mask` bit 9: first tick after activation masked by protection/init guard.
pub const TRAIL_LIMIT_FIRST_TICK_MASKED: TrailLimitMask = TrailLimitMask::from_bits(1 << 9);
/// `limit_mask` bit 10: releasing toward zero under protective state.
pub const TRAIL_LIMIT_PROTECTION_RELEASE: TrailLimitMask = TrailLimitMask::from_bits(1 << 10);
/// `limit_mask` bit 31: diagnostic high-bit limit latch marker.
pub const TRAIL_LIMIT_HIGH_BIT_DIAG: TrailLimitMask = TrailLimitMask::from_bits(1 << 31);

/// `experiments_valid_mask` bit 0: 620 Hz IMU experiments active with finite vectors.
pub const TRAIL_EXP_IMU_VALID: TrailExperimentsMask = TrailExperimentsMask::from_bits(1 << 0);
/// `experiments_valid_mask` bit 1: speed and steady-accel gates pass for `curvature_grad_rate`.
pub const TRAIL_EXP_CURVATURE_VALID: TrailExperimentsMask = TrailExperimentsMask::from_bits(1 << 1);
/// `experiments_valid_mask` bit 2: shadow AHRS comparators are primed.
pub const TRAIL_EXP_AHRS_VALID: TrailExperimentsMask = TrailExperimentsMask::from_bits(1 << 2);
/// `experiments_valid_mask` bit 3: shadow aided AHRS applied kinematic subtraction on tick.
pub const TRAIL_EXP_AHRS_AIDED: TrailExperimentsMask = TrailExperimentsMask::from_bits(1 << 3);
/// `experiments_valid_mask` bit 4: observability-gated 3-param RLS has converged/updated.
pub const TRAIL_EXP_RLS_VALID: TrailExperimentsMask = TrailExperimentsMask::from_bits(1 << 4);
/// `experiments_valid_mask` bit 5: `r_pack_ohm` step estimator has a valid resistance estimate.
pub const TRAIL_EXP_RPACK_VALID: TrailExperimentsMask = TrailExperimentsMask::from_bits(1 << 5);
/// `experiments_valid_mask` bit 6: low-speed steady `r_s_est_ohm` estimator has a valid estimate.
pub const TRAIL_EXP_RS_VALID: TrailExperimentsMask = TrailExperimentsMask::from_bits(1 << 6);
/// `experiments_valid_mask` bit 31: diagnostic high-bit mask marker.
pub const TRAIL_EXP_HIGH_BIT_DIAG: TrailExperimentsMask = TrailExperimentsMask::from_bits(1 << 31);

/// Session-level Trail Feel configuration summary returned by `TrailSessionInfo`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailSessionInfoV1 {
    /// Telemetry/CSV wire schema version (`1`).
    pub schema_version: u16,
    /// Active [`TrailMode`].
    pub mode: TrailMode,
    /// True when shadow-branch computation is enabled.
    pub shadow_eval: bool,
    /// Active calibration identifier.
    pub calibration_id: u32,
    /// IEEE CRC-32 of active [`TrailConfigV1::encode()`].
    pub config_crc32: u32,
    /// Configured loaded wheel radius in meters.
    pub wheel_radius_m: f32,
    /// Configured rider + board mass in kilograms.
    pub mass_kg: f32,
    /// Effective torque constant override (`0.0` means auto-derived from motor config).
    pub torque_constant_nm_per_a: f32,
    /// Observer filter time constant in seconds.
    pub observer_tau_s: f32,
    /// Longitudinal load gain `k_a` in `deg / (m/s^2)`.
    pub load_gain_deg_per_m_s2: f32,
    /// Symmetric compensation bound `theta_load_max_deg` in degrees.
    pub theta_load_max_deg: f32,
}

impl TrailSessionInfoV1 {
    /// Wire length of the full `[101, 46, ...]` `TrailSessionInfo` reply (`38` bytes).
    pub const RESPONSE_BYTES: usize = 38;

    /// Build session metadata directly from active [`TrailConfigV1`].
    #[must_use]
    pub fn from_config(config: &TrailConfigV1) -> Self {
        let encoded = config.encode();
        let config_crc32 = encoded
            .last_chunk::<4>()
            .copied()
            .map_or(0, u32::from_le_bytes);
        Self {
            schema_version: TRAIL_TELEMETRY_SCHEMA_VERSION,
            mode: config.mode,
            shadow_eval: config.shadow_eval,
            calibration_id: config.calibration_id,
            config_crc32,
            wheel_radius_m: config.wheel_radius_m,
            mass_kg: config.mass_kg,
            torque_constant_nm_per_a: config.torque_constant_nm_per_a,
            observer_tau_s: config.observer_tau_s,
            load_gain_deg_per_m_s2: config.load_gain_deg_per_m_s2,
            theta_load_max_deg: config.theta_load_max_deg,
        }
    }

    /// Encode `[101, 46, ...]` into `out`, returning bytes written (`38`).
    #[must_use]
    pub fn encode_response_into(&self, out: &mut [u8]) -> Option<usize> {
        if out.len() < Self::RESPONSE_BYTES {
            return None;
        }
        let mut cursor = 0_usize;
        write_bytes(
            out,
            &mut cursor,
            &[FLOAT_OUT_BOY_PACKAGE_ID, TRAIL_SESSION_INFO_COMMAND],
        );
        write_bytes(out, &mut cursor, &self.schema_version.to_le_bytes());
        write_bytes(
            out,
            &mut cursor,
            &[u8::from(self.mode), u8::from(self.shadow_eval)],
        );
        write_bytes(out, &mut cursor, &self.calibration_id.to_le_bytes());
        write_bytes(out, &mut cursor, &self.config_crc32.to_le_bytes());
        for value in [
            self.wheel_radius_m,
            self.mass_kg,
            self.torque_constant_nm_per_a,
            self.observer_tau_s,
            self.load_gain_deg_per_m_s2,
            self.theta_load_max_deg,
        ] {
            write_bytes(out, &mut cursor, &value.to_le_bytes());
        }
        Some(cursor)
    }

    /// Encode the complete `[101, 46, ...]` response array.
    #[must_use]
    pub fn encode_response(&self) -> [u8; Self::RESPONSE_BYTES] {
        let mut out = [0_u8; Self::RESPONSE_BYTES];
        let _ = self.encode_response_into(&mut out);
        out
    }

    /// Decode a `[101, 46, ...]` `TrailSessionInfo` response.
    ///
    /// # Errors
    ///
    /// Returns [`TrailTelemetryError`] when header, schema version, mode byte, or length fails.
    pub fn decode_response(response: &[u8]) -> Result<Self, TrailTelemetryError> {
        let payload = parse_fixed_app_data_request::<{ Self::RESPONSE_BYTES - 2 }>(
            response,
            FLOAT_OUT_BOY_PACKAGE_ID,
            TRAIL_SESSION_INFO_COMMAND,
        )
        .map_err(TrailTelemetryError::Frame)?;
        let schema_version = u16::from_le_bytes(read_telemetry_array::<2>(payload, 0)?);
        if schema_version != TRAIL_TELEMETRY_SCHEMA_VERSION {
            return Err(TrailTelemetryError::UnsupportedVersion(schema_version));
        }
        let mode_byte = payload[2];
        let shadow_byte = payload[3];
        let mode =
            TrailMode::from_wire(mode_byte).ok_or(TrailTelemetryError::InvalidMode(mode_byte))?;
        Ok(Self {
            schema_version,
            mode,
            shadow_eval: shadow_byte != 0,
            calibration_id: u32::from_le_bytes(read_telemetry_array::<4>(payload, 4)?),
            config_crc32: u32::from_le_bytes(read_telemetry_array::<4>(payload, 8)?),
            wheel_radius_m: read_telemetry_f32_le(payload, 12)?,
            mass_kg: read_telemetry_f32_le(payload, 16)?,
            torque_constant_nm_per_a: read_telemetry_f32_le(payload, 20)?,
            observer_tau_s: read_telemetry_f32_le(payload, 24)?,
            load_gain_deg_per_m_s2: read_telemetry_f32_le(payload, 28)?,
            theta_load_max_deg: read_telemetry_f32_le(payload, 32)?,
        })
    }
}

/// Instantaneous + interval-latched Trail Feel telemetry packet (`188` bytes total).
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailTelemetryV1 {
    /// Telemetry schema version (`1`).
    pub schema_version: u16,
    /// Monotonic device elapsed microseconds accumulated on firmware clock.
    pub device_time_us: u64,
    /// Cumulative IMU control callback counter.
    pub imu_seq: u32,
    /// Cumulative main-thread control tick counter.
    pub main_seq: u32,
    /// Age of the latest motor sample in milliseconds when captured.
    pub motor_sample_age_ms: u16,
    /// Number of control ticks accumulated since the previous telemetry poll.
    pub interval_sample_count: u16,
    /// Active configured [`TrailMode`].
    pub mode: TrailMode,
    /// Non-zero (`1`) when observer output is primed and valid on the latest tick.
    pub observer_valid: bool,
    /// Raw packed ride-state word (`u16::from_le_bytes(ride_state.into())`).
    pub ride_state_raw: u16,
    /// Latest tick eligibility/gate bitmask.
    pub gate_mask: TrailGateMask,
    /// Latest tick limiter/protection bitmask.
    pub limit_mask: TrailLimitMask,
    /// Bitwise OR of `gate_mask` across all ticks in the poll interval.
    pub latched_gate_mask: TrailGateMask,
    /// Bitwise OR of `limit_mask` across all ticks in the poll interval.
    pub latched_limit_mask: TrailLimitMask,
    /// Raw uncompensated VESC wheel speed `r_raw_vesc` in m/s.
    pub v_vesc_m_s: f32,
    /// Projected board pitch-axis angular velocity `gyro_axle` in rad/s.
    pub gyro_axle_rad_s: f32,
    /// Kinematics-corrected board speed `v = v_vesc - r * gyro` in m/s.
    pub v_board_m_s: f32,
    /// Measured directional motor q-axis current in Amps.
    pub i_q_meas_a: f32,
    /// Filtered measured longitudinal acceleration `a_meas_board` in m/s^2.
    pub a_meas_board_m_s2: f32,
    /// Filtered predicted free-rolling acceleration `a_free_board` in m/s^2.
    pub a_free_board_m_s2: f32,
    /// Estimated longitudinal load acceleration `a_load` in m/s^2.
    pub a_load_m_s2: f32,
    /// Speed confidence factor `s_v` in `[0.0, 1.0]`.
    pub s_v: f32,
    /// Active applied `theta_load` offset in degrees (`0.0` in observer-only).
    pub theta_load_active_deg: f32,
    /// Shadow-branch computed `theta_load` in degrees (`0.0` when shadow disabled).
    pub theta_load_shadow_deg: f32,
    /// Active total board setpoint in degrees.
    pub setpoint_active_deg: f32,
    /// Shadow-branch total setpoint in degrees.
    pub setpoint_shadow_deg: f32,
    /// Active commanded PID current in Amps.
    pub i_cmd_active_a: f32,
    /// Shadow-branch commanded PID current in Amps.
    pub i_cmd_shadow_a: f32,
    /// Interval minimum observed `a_load` in m/s^2.
    pub a_load_min_m_s2: f32,
    /// Interval maximum observed `a_load` in m/s^2.
    pub a_load_max_m_s2: f32,
    /// Interval minimum measured `i_q_meas` in Amps.
    pub i_q_meas_min_a: f32,
    /// Interval maximum measured `i_q_meas` in Amps.
    pub i_q_meas_max_a: f32,
    /// Interval peak absolute `theta_load_active_deg` in degrees.
    pub theta_load_peak_abs_deg: f32,
    /// Bitwise OR validity/gate mask for shadow Phase-1 experiments (`TRAIL_EXP_*`).
    pub experiments_valid_mask: TrailExperimentsMask,
    /// Latest specific force magnitude `||f_b||` in `g`.
    pub accel_norm_g: f32,
    /// Interval minimum specific force magnitude in `g` (retains transient free-falls).
    pub accel_norm_min_g: f32,
    /// Latest world vertical specific force `f_z_world` in m/s^2.
    pub f_z_world_mps2: f32,
    /// Interval maximum world vertical specific force in m/s^2 (retains landing spikes).
    pub f_z_world_max_mps2: f32,
    /// Matched-filtered IMU vs wheel slip discrepancy in m/s^2.
    pub slip_imu_mps2: f32,
    /// Grade-rate / vertical curvature proxy `(f_z_world - g) / max(|v|, v_min)` in rad/s.
    pub curvature_grad_rate: f32,
    /// Kinematics-aided shadow `AxisMahony` pitch in degrees.
    pub pitch_aided_deg: f32,
    /// Kinematics-aided shadow `AxisMahony` roll in degrees.
    pub roll_aided_deg: f32,
    /// Unaided shadow `AxisMahony` pitch in degrees.
    pub pitch_unaided_deg: f32,
    /// Unaided shadow `AxisMahony` roll in degrees.
    pub roll_unaided_deg: f32,
    /// Online RLS estimated propulsion gain `k_a` in `m / (s^2 * A)`.
    pub rls_k_a_est: f32,
    /// Online RLS estimated rolling resistance deceleration in `m/s^2`.
    pub rls_a_rr_est: f32,
    /// Online RLS estimated aerodynamic factor `c_aero / m` in `1/m`.
    pub rls_k_v_est: f32,
    /// Online step-estimated battery pack resistance in Ohm.
    pub r_pack_ohm: f32,
    /// Online low-speed steady stator resistance estimate in Ohm.
    pub r_s_est_ohm: f32,
    /// Predicted FOC SVPWM modulation duty magnitude in `[0.0, 1.0]`.
    pub foc_duty_pred: f32,
}

impl TrailTelemetryV1 {
    /// Fixed wire size of a complete `[101, 47, ...]` telemetry reply (`188` bytes).
    pub const RESPONSE_BYTES: usize = 188;

    /// Encode `[101, 47, ...]` into `out`, returning `Some(RESPONSE_BYTES)` (`188`).
    #[must_use]
    pub fn encode_response_into(&self, out: &mut [u8]) -> Option<usize> {
        if out.len() < Self::RESPONSE_BYTES {
            return None;
        }
        let mut cursor = 0_usize;
        write_bytes(
            out,
            &mut cursor,
            &[FLOAT_OUT_BOY_PACKAGE_ID, TRAIL_TELEMETRY_COMMAND],
        );
        write_bytes(out, &mut cursor, &self.schema_version.to_le_bytes());
        write_bytes(out, &mut cursor, &self.device_time_us.to_le_bytes());
        write_bytes(out, &mut cursor, &self.imu_seq.to_le_bytes());
        write_bytes(out, &mut cursor, &self.main_seq.to_le_bytes());
        write_bytes(out, &mut cursor, &self.motor_sample_age_ms.to_le_bytes());
        write_bytes(out, &mut cursor, &self.interval_sample_count.to_le_bytes());
        write_bytes(
            out,
            &mut cursor,
            &[u8::from(self.mode), u8::from(self.observer_valid)],
        );
        write_bytes(out, &mut cursor, &self.ride_state_raw.to_le_bytes());
        write_bytes(out, &mut cursor, &self.gate_mask.bits().to_le_bytes());
        write_bytes(out, &mut cursor, &self.limit_mask.bits().to_le_bytes());
        write_bytes(
            out,
            &mut cursor,
            &self.latched_gate_mask.bits().to_le_bytes(),
        );
        write_bytes(
            out,
            &mut cursor,
            &self.latched_limit_mask.bits().to_le_bytes(),
        );
        for value in [
            self.v_vesc_m_s,
            self.gyro_axle_rad_s,
            self.v_board_m_s,
            self.i_q_meas_a,
            self.a_meas_board_m_s2,
            self.a_free_board_m_s2,
            self.a_load_m_s2,
            self.s_v,
            self.theta_load_active_deg,
            self.theta_load_shadow_deg,
            self.setpoint_active_deg,
            self.setpoint_shadow_deg,
            self.i_cmd_active_a,
            self.i_cmd_shadow_a,
            self.a_load_min_m_s2,
            self.a_load_max_m_s2,
            self.i_q_meas_min_a,
            self.i_q_meas_max_a,
            self.theta_load_peak_abs_deg,
        ] {
            write_bytes(out, &mut cursor, &value.to_le_bytes());
        }
        write_bytes(
            out,
            &mut cursor,
            &self.experiments_valid_mask.bits().to_le_bytes(),
        );
        for value in [
            self.accel_norm_g,
            self.accel_norm_min_g,
            self.f_z_world_mps2,
            self.f_z_world_max_mps2,
            self.slip_imu_mps2,
            self.curvature_grad_rate,
            self.pitch_aided_deg,
            self.roll_aided_deg,
            self.pitch_unaided_deg,
            self.roll_unaided_deg,
            self.rls_k_a_est,
            self.rls_a_rr_est,
            self.rls_k_v_est,
            self.r_pack_ohm,
            self.r_s_est_ohm,
            self.foc_duty_pred,
        ] {
            write_bytes(out, &mut cursor, &value.to_le_bytes());
        }
        Some(cursor)
    }

    /// Encode the full 188-byte telemetry response packet.
    #[must_use]
    pub fn encode_response(&self) -> [u8; Self::RESPONSE_BYTES] {
        let mut out = [0_u8; Self::RESPONSE_BYTES];
        let _ = self.encode_response_into(&mut out);
        out
    }

    /// Decode a 188-byte `[101, 47, ...]` telemetry response packet.
    ///
    /// # Errors
    ///
    /// Returns [`TrailTelemetryError`] if length, header, schema version, or mode byte is invalid.
    pub fn decode_response(response: &[u8]) -> Result<Self, TrailTelemetryError> {
        let payload = parse_fixed_app_data_request::<{ Self::RESPONSE_BYTES - 2 }>(
            response,
            FLOAT_OUT_BOY_PACKAGE_ID,
            TRAIL_TELEMETRY_COMMAND,
        )
        .map_err(TrailTelemetryError::Frame)?;
        let schema_version = u16::from_le_bytes(read_telemetry_array::<2>(payload, 0)?);
        if schema_version != TRAIL_TELEMETRY_SCHEMA_VERSION {
            return Err(TrailTelemetryError::UnsupportedVersion(schema_version));
        }
        let mode_byte = payload[22];
        let valid_byte = payload[23];
        let mode =
            TrailMode::from_wire(mode_byte).ok_or(TrailTelemetryError::InvalidMode(mode_byte))?;
        Ok(Self {
            schema_version,
            device_time_us: u64::from_le_bytes(read_telemetry_array::<8>(payload, 2)?),
            imu_seq: u32::from_le_bytes(read_telemetry_array::<4>(payload, 10)?),
            main_seq: u32::from_le_bytes(read_telemetry_array::<4>(payload, 14)?),
            motor_sample_age_ms: u16::from_le_bytes(read_telemetry_array::<2>(payload, 18)?),
            interval_sample_count: u16::from_le_bytes(read_telemetry_array::<2>(payload, 20)?),
            mode,
            observer_valid: valid_byte != 0,
            ride_state_raw: u16::from_le_bytes(read_telemetry_array::<2>(payload, 24)?),
            gate_mask: TrailGateMask::from_bits(u32::from_le_bytes(read_telemetry_array::<4>(
                payload, 26,
            )?)),
            limit_mask: TrailLimitMask::from_bits(u32::from_le_bytes(read_telemetry_array::<4>(
                payload, 30,
            )?)),
            latched_gate_mask: TrailGateMask::from_bits(u32::from_le_bytes(
                read_telemetry_array::<4>(payload, 34)?,
            )),
            latched_limit_mask: TrailLimitMask::from_bits(u32::from_le_bytes(
                read_telemetry_array::<4>(payload, 38)?,
            )),
            v_vesc_m_s: read_telemetry_f32_le(payload, 42)?,
            gyro_axle_rad_s: read_telemetry_f32_le(payload, 46)?,
            v_board_m_s: read_telemetry_f32_le(payload, 50)?,
            i_q_meas_a: read_telemetry_f32_le(payload, 54)?,
            a_meas_board_m_s2: read_telemetry_f32_le(payload, 58)?,
            a_free_board_m_s2: read_telemetry_f32_le(payload, 62)?,
            a_load_m_s2: read_telemetry_f32_le(payload, 66)?,
            s_v: read_telemetry_f32_le(payload, 70)?,
            theta_load_active_deg: read_telemetry_f32_le(payload, 74)?,
            theta_load_shadow_deg: read_telemetry_f32_le(payload, 78)?,
            setpoint_active_deg: read_telemetry_f32_le(payload, 82)?,
            setpoint_shadow_deg: read_telemetry_f32_le(payload, 86)?,
            i_cmd_active_a: read_telemetry_f32_le(payload, 90)?,
            i_cmd_shadow_a: read_telemetry_f32_le(payload, 94)?,
            a_load_min_m_s2: read_telemetry_f32_le(payload, 98)?,
            a_load_max_m_s2: read_telemetry_f32_le(payload, 102)?,
            i_q_meas_min_a: read_telemetry_f32_le(payload, 106)?,
            i_q_meas_max_a: read_telemetry_f32_le(payload, 110)?,
            theta_load_peak_abs_deg: read_telemetry_f32_le(payload, 114)?,
            experiments_valid_mask: TrailExperimentsMask::from_bits(u32::from_le_bytes(
                read_telemetry_array::<4>(payload, 118)?,
            )),
            accel_norm_g: read_telemetry_f32_le(payload, 122)?,
            accel_norm_min_g: read_telemetry_f32_le(payload, 126)?,
            f_z_world_mps2: read_telemetry_f32_le(payload, 130)?,
            f_z_world_max_mps2: read_telemetry_f32_le(payload, 134)?,
            slip_imu_mps2: read_telemetry_f32_le(payload, 138)?,
            curvature_grad_rate: read_telemetry_f32_le(payload, 142)?,
            pitch_aided_deg: read_telemetry_f32_le(payload, 146)?,
            roll_aided_deg: read_telemetry_f32_le(payload, 150)?,
            pitch_unaided_deg: read_telemetry_f32_le(payload, 154)?,
            roll_unaided_deg: read_telemetry_f32_le(payload, 158)?,
            rls_k_a_est: read_telemetry_f32_le(payload, 162)?,
            rls_a_rr_est: read_telemetry_f32_le(payload, 166)?,
            rls_k_v_est: read_telemetry_f32_le(payload, 170)?,
            r_pack_ohm: read_telemetry_f32_le(payload, 174)?,
            r_s_est_ohm: read_telemetry_f32_le(payload, 178)?,
            foc_duty_pred: read_telemetry_f32_le(payload, 182)?,
        })
    }
}

/// Encode a `TrailSessionInfo` request packet `[101, 46]`.
#[must_use]
pub const fn encode_trail_session_info_request() -> [u8; 2] {
    [FLOAT_OUT_BOY_PACKAGE_ID, TRAIL_SESSION_INFO_COMMAND]
}

/// Encode a `TrailTelemetry` request packet `[101, 47]`.
#[must_use]
pub const fn encode_trail_telemetry_request() -> [u8; 2] {
    [FLOAT_OUT_BOY_PACKAGE_ID, TRAIL_TELEMETRY_COMMAND]
}

/// Encode a request `[101, 41, 1, 5, profile]` selecting the active CCM recorder profile.
#[must_use]
pub const fn encode_data_recorder_select_profile(profile: DataRecorderProfile) -> [u8; 5] {
    let profile_byte = match profile {
        DataRecorderProfile::Compact => 0,
        DataRecorderProfile::TrailTuning => 1,
    };
    [
        FLOAT_OUT_BOY_PACKAGE_ID,
        DATA_RECORDER_REQUEST_COMMAND,
        1,
        DATA_RECORDER_PROFILE_SUBCOMMAND,
        profile_byte,
    ]
}

/// Encode a confirmation response `[101, 41, 1, 5, profile]`.
#[must_use]
pub const fn encode_data_recorder_profile_ack(profile: DataRecorderProfile) -> [u8; 5] {
    encode_data_recorder_select_profile(profile)
}

/// Decode a `[101, 41, 1, 5, profile]` profile selection confirmation.
///
/// # Errors
///
/// Returns [`DataRecorderProfileError`] if length, command header, or profile discriminant is invalid.
pub fn decode_data_recorder_profile_ack(
    response: &[u8],
) -> Result<DataRecorderProfile, DataRecorderProfileError> {
    let raw: &[u8; 5] =
        response
            .try_into()
            .map_err(|_| DataRecorderProfileError::InvalidLength {
                actual: response.len(),
            })?;
    if raw[0] != FLOAT_OUT_BOY_PACKAGE_ID
        || raw[1] != DATA_RECORDER_REQUEST_COMMAND
        || raw[2] != 1
        || raw[3] != DATA_RECORDER_PROFILE_SUBCOMMAND
    {
        return Err(DataRecorderProfileError::UnexpectedHeader);
    }
    DataRecorderProfile::try_from(raw[4])
}

/// Recorder header `[101, 42, ...]` emitted when `DataRecorderProfile::TrailTuning` is active.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TrailTuningHeaderV1 {
    /// Total valid samples currently retained in the CCM RAM ring.
    pub sample_count: u32,
    /// Schema version (`1`).
    pub schema_version: u8,
    /// Sample stride in bytes (`31`).
    pub sample_size: u8,
    /// Base capture frequency before decimation in Hz.
    pub sample_rate_hz: u16,
    /// Active subsample divider (`>= 1`).
    pub decimation: u8,
}

impl TrailTuningHeaderV1 {
    /// Fixed wire size of a `TrailTuning` `[101, 42, ...]` header response (`12` bytes).
    pub const RESPONSE_BYTES: usize = TRAIL_TUNING_HEADER_BYTES;

    /// Encode this header into a `[u8; 12]` response packet.
    #[must_use]
    pub fn encode_response(&self) -> [u8; Self::RESPONSE_BYTES] {
        let mut out = [0_u8; Self::RESPONSE_BYTES];
        let _ = self.encode_response_into(&mut out);
        out
    }

    /// Encode `[101, 42, ...]` into `out`, returning `Some(RESPONSE_BYTES)`.
    #[must_use]
    pub fn encode_response_into(&self, out: &mut [u8]) -> Option<usize> {
        if out.len() < Self::RESPONSE_BYTES {
            return None;
        }
        let mut cursor = 0_usize;
        write_bytes(
            out,
            &mut cursor,
            &[FLOAT_OUT_BOY_PACKAGE_ID, DATA_RECORDER_HEADER_COMMAND],
        );
        write_bytes(out, &mut cursor, &self.sample_count.to_be_bytes());
        write_bytes(
            out,
            &mut cursor,
            &[
                TRAIL_TUNING_HEADER_PROFILE_TAG,
                self.schema_version,
                self.sample_size,
            ],
        );
        write_bytes(out, &mut cursor, &self.sample_rate_hz.to_be_bytes());
        write_bytes(out, &mut cursor, &[self.decimation]);
        Some(cursor)
    }

    /// Decode a `TrailTuning` `[101, 42, ...]` header response.
    ///
    /// # Errors
    ///
    /// Returns [`TrailTuningHeaderError`] on bad length, header tag, schema version, or sample size.
    pub fn decode_response(response: &[u8]) -> Result<Self, TrailTuningHeaderError> {
        let raw: &[u8; Self::RESPONSE_BYTES] =
            response
                .try_into()
                .map_err(|_| TrailTuningHeaderError::InvalidLength {
                    actual: response.len(),
                })?;
        if raw[0] != FLOAT_OUT_BOY_PACKAGE_ID
            || raw[1] != DATA_RECORDER_HEADER_COMMAND
            || raw[6] != TRAIL_TUNING_HEADER_PROFILE_TAG
        {
            return Err(TrailTuningHeaderError::UnexpectedHeader);
        }
        let schema_version = raw[7];
        if u16::from(schema_version) != TRAIL_TELEMETRY_SCHEMA_VERSION {
            return Err(TrailTuningHeaderError::UnsupportedVersion(schema_version));
        }
        let sample_size = raw[8];
        if usize::from(sample_size) != TRAIL_TUNING_SAMPLE_BYTES {
            let expected = u8::try_from(TRAIL_TUNING_SAMPLE_BYTES).unwrap_or(u8::MAX);
            return Err(TrailTuningHeaderError::InvalidSampleSize {
                expected,
                actual: sample_size,
            });
        }
        Ok(Self {
            sample_count: u32::from_be_bytes([raw[2], raw[3], raw[4], raw[5]]),
            schema_version,
            sample_size,
            sample_rate_hz: u16::from_be_bytes([raw[9], raw[10]]),
            decimation: raw[11],
        })
    }
}

const FLAG_OBSERVER_VALID: u8 = 1 << 2;
const FLAG_RUNNING: u8 = 1 << 3;
const FLAG_SHADOW_EVAL: u8 = 1 << 4;

const SCALE_VEL_CENTI_MPS: f32 = 100.0;
const SCALE_CURRENT_TWENTIETH_A: f32 = 50.0;
const SCALE_ACCEL_HALF_THOUSANDTH_MPS2: f32 = 500.0;
const SCALE_UNIT_MILLI: f32 = 1000.0;
const SCALE_ANGLE_CENTI_DEG: f32 = 100.0;

#[inline]
fn quantize_scaled_i16(value: f32, scale: f32) -> i16 {
    if !value.is_finite() {
        return 0;
    }
    saturating_round_f32_to_i16(value * scale)
}

#[inline]
fn dequantize_scaled_i16(raw: i16, scale: f32) -> f32 {
    f32::from(raw) / scale
}

/// Fixed-point 31-byte `TrailTuning` CCM RAM recorder sample with raw `u32` bitmasks.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailTuningSampleV1 {
    /// VESC timestamp ticks at capture (`10 kHz` / `100 us` per tick).
    pub timestamp_ticks: u32,
    /// Active configured [`TrailMode`].
    pub mode: TrailMode,
    /// Observer primed/valid flag on sample capture.
    pub observer_valid: bool,
    /// Balance loop engaged (`TRAIL_GATE_RUNNING`) on sample capture.
    pub running: bool,
    /// Shadow evaluation enabled (`TRAIL_GATE_SHADOW_ENABLED`) on sample capture.
    pub shadow_eval: bool,
    /// Raw 32-bit eligibility/gate bitmask (preserves bit 31).
    pub gate_mask: TrailGateMask,
    /// Raw 32-bit limiter/protection bitmask (preserves bit 31).
    pub limit_mask: TrailLimitMask,
    /// Kinematics-corrected board speed `v_board` in m/s (`0.01 m/s` resolution).
    pub v_board_m_s: f32,
    /// Measured directional q-axis motor current `i_q_meas` in Amps (`0.02 A` resolution).
    pub i_q_meas_a: f32,
    /// Estimated longitudinal load acceleration `a_load` in m/s^2 (`0.002 m/s^2` resolution).
    pub a_load_m_s2: f32,
    /// Speed confidence factor `s_v` in `[0.0, 1.0]` (`0.001` resolution).
    pub s_v: f32,
    /// Active `theta_load` offset in degrees (`0.01 deg` resolution).
    pub theta_load_active_deg: f32,
    /// Active total board setpoint in degrees (`0.01 deg` resolution).
    pub setpoint_active_deg: f32,
    /// Shadow-branch total board setpoint in degrees (`0.01 deg` resolution).
    pub setpoint_shadow_deg: f32,
    /// Active commanded PID current in Amps (`0.02 A` resolution).
    pub i_cmd_active_a: f32,
    /// Shadow-branch commanded PID current in Amps (`0.02 A` resolution).
    pub i_cmd_shadow_a: f32,
}

impl TrailTuningSampleV1 {
    /// Fixed byte size per stored CCM sample (`31` bytes).
    pub const SAMPLE_BYTES: usize = TRAIL_TUNING_SAMPLE_BYTES;

    /// Construct a `TrailTuningSampleV1` view from `&TrailTelemetryV1`.
    #[must_use]
    pub const fn from_telemetry(timestamp_ticks: u32, telemetry: &TrailTelemetryV1) -> Self {
        Self {
            timestamp_ticks,
            mode: telemetry.mode,
            observer_valid: telemetry.observer_valid,
            running: telemetry.gate_mask.contains(TRAIL_GATE_RUNNING),
            shadow_eval: telemetry.gate_mask.contains(TRAIL_GATE_SHADOW_ENABLED),
            gate_mask: telemetry.gate_mask,
            limit_mask: telemetry.limit_mask,
            v_board_m_s: telemetry.v_board_m_s,
            i_q_meas_a: telemetry.i_q_meas_a,
            a_load_m_s2: telemetry.a_load_m_s2,
            s_v: telemetry.s_v,
            theta_load_active_deg: telemetry.theta_load_active_deg,
            setpoint_active_deg: telemetry.setpoint_active_deg,
            setpoint_shadow_deg: telemetry.setpoint_shadow_deg,
            i_cmd_active_a: telemetry.i_cmd_active_a,
            i_cmd_shadow_a: telemetry.i_cmd_shadow_a,
        }
    }

    /// Encode this sample into a fixed 31-byte big-endian CCM record.
    #[must_use]
    pub fn encode(&self) -> [u8; Self::SAMPLE_BYTES] {
        encode_trail_tuning_record_bytes(
            self.timestamp_ticks,
            self.mode,
            self.observer_valid,
            self.running,
            self.shadow_eval,
            self.gate_mask,
            self.limit_mask,
            [
                (self.v_board_m_s, SCALE_VEL_CENTI_MPS),
                (self.i_q_meas_a, SCALE_CURRENT_TWENTIETH_A),
                (self.a_load_m_s2, SCALE_ACCEL_HALF_THOUSANDTH_MPS2),
                (self.s_v, SCALE_UNIT_MILLI),
                (self.theta_load_active_deg, SCALE_ANGLE_CENTI_DEG),
                (self.setpoint_active_deg, SCALE_ANGLE_CENTI_DEG),
                (self.setpoint_shadow_deg, SCALE_ANGLE_CENTI_DEG),
                (self.i_cmd_active_a, SCALE_CURRENT_TWENTIETH_A),
                (self.i_cmd_shadow_a, SCALE_CURRENT_TWENTIETH_A),
            ],
        )
    }

    /// Decode a 31-byte `TrailTuning` CCM record back into engineering units.
    ///
    /// # Errors
    ///
    /// Returns [`TrailTelemetryError`] if slice length != `31` or mode bits are reserved (`3`).
    pub fn decode(raw: &[u8]) -> Result<Self, TrailTelemetryError> {
        let bytes: &[u8; Self::SAMPLE_BYTES] = raw
            .try_into()
            .map_err(|_| TrailTelemetryError::InvalidLength { actual: raw.len() })?;
        let flags = bytes[4];
        let mode_bits = flags & 0x03;
        let mode =
            TrailMode::from_wire(mode_bits).ok_or(TrailTelemetryError::InvalidMode(mode_bits))?;
        Ok(Self {
            timestamp_ticks: u32::from_be_bytes(read_telemetry_array::<4>(bytes, 0)?),
            mode,
            observer_valid: flags & FLAG_OBSERVER_VALID != 0,
            running: flags & FLAG_RUNNING != 0,
            shadow_eval: flags & FLAG_SHADOW_EVAL != 0,
            gate_mask: TrailGateMask::from_bits(u32::from_be_bytes(read_telemetry_array::<4>(
                bytes, 5,
            )?)),
            limit_mask: TrailLimitMask::from_bits(u32::from_be_bytes(read_telemetry_array::<4>(
                bytes, 9,
            )?)),
            v_board_m_s: dequantize_scaled_i16(
                i16::from_be_bytes(read_telemetry_array::<2>(bytes, 13)?),
                SCALE_VEL_CENTI_MPS,
            ),
            i_q_meas_a: dequantize_scaled_i16(
                i16::from_be_bytes(read_telemetry_array::<2>(bytes, 15)?),
                SCALE_CURRENT_TWENTIETH_A,
            ),
            a_load_m_s2: dequantize_scaled_i16(
                i16::from_be_bytes(read_telemetry_array::<2>(bytes, 17)?),
                SCALE_ACCEL_HALF_THOUSANDTH_MPS2,
            ),
            s_v: dequantize_scaled_i16(
                i16::from_be_bytes(read_telemetry_array::<2>(bytes, 19)?),
                SCALE_UNIT_MILLI,
            ),
            theta_load_active_deg: dequantize_scaled_i16(
                i16::from_be_bytes(read_telemetry_array::<2>(bytes, 21)?),
                SCALE_ANGLE_CENTI_DEG,
            ),
            setpoint_active_deg: dequantize_scaled_i16(
                i16::from_be_bytes(read_telemetry_array::<2>(bytes, 23)?),
                SCALE_ANGLE_CENTI_DEG,
            ),
            setpoint_shadow_deg: dequantize_scaled_i16(
                i16::from_be_bytes(read_telemetry_array::<2>(bytes, 25)?),
                SCALE_ANGLE_CENTI_DEG,
            ),
            i_cmd_active_a: dequantize_scaled_i16(
                i16::from_be_bytes(read_telemetry_array::<2>(bytes, 27)?),
                SCALE_CURRENT_TWENTIETH_A,
            ),
            i_cmd_shadow_a: dequantize_scaled_i16(
                i16::from_be_bytes(read_telemetry_array::<2>(bytes, 29)?),
                SCALE_CURRENT_TWENTIETH_A,
            ),
        })
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "direct scalar encoding avoids building an intermediate struct on the IMU stack"
)]
fn encode_trail_tuning_record_bytes(
    timestamp_ticks: u32,
    mode: TrailMode,
    observer_valid: bool,
    running: bool,
    shadow_eval: bool,
    gate_mask: TrailGateMask,
    limit_mask: TrailLimitMask,
    scaled_fields: [(f32, f32); 9],
) -> [u8; TRAIL_TUNING_SAMPLE_BYTES] {
    let mut out = [0_u8; TRAIL_TUNING_SAMPLE_BYTES];
    let mut cursor = 0_usize;
    write_bytes(&mut out, &mut cursor, &timestamp_ticks.to_be_bytes());
    let mut flags = u8::from(mode) & 0x03;
    if observer_valid {
        flags |= FLAG_OBSERVER_VALID;
    }
    if running {
        flags |= FLAG_RUNNING;
    }
    if shadow_eval {
        flags |= FLAG_SHADOW_EVAL;
    }
    write_bytes(&mut out, &mut cursor, &[flags]);
    write_bytes(&mut out, &mut cursor, &gate_mask.bits().to_be_bytes());
    write_bytes(&mut out, &mut cursor, &limit_mask.bits().to_be_bytes());
    for (value, scale) in scaled_fields {
        write_bytes(
            &mut out,
            &mut cursor,
            &quantize_scaled_i16(value, scale).to_be_bytes(),
        );
    }
    out
}

/// Fast-loop control values sampled directly on the IMU tick for `TrailTuning` CCM capture.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailTuningFastFields {
    /// Active [`TrailMode`] latched for this IMU tick.
    pub mode: TrailMode,
    /// Active balance loop engagement flag (`TRAIL_GATE_RUNNING`).
    pub running: bool,
    /// Active shadow-eval flag (`TRAIL_GATE_SHADOW_ENABLED`).
    pub shadow_eval: bool,
    /// Current directional q-axis motor current `i_q_meas` in Amps.
    pub i_q_meas_a: f32,
    /// Current active total board setpoint in degrees.
    pub setpoint_active_deg: f32,
    /// Current active commanded balance current in Amps.
    pub i_cmd_active_a: f32,
}

/// Encode a 31-byte `TrailTuning` CCM record from slow `&TrailTelemetryV1` observer fields
/// overridden with fast-loop values captured on the current IMU tick.
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn encode_trail_tuning_sample_with_fast_fields(
    timestamp_ticks: u32,
    telemetry: &TrailTelemetryV1,
    fast: TrailTuningFastFields,
) -> [u8; TRAIL_TUNING_SAMPLE_BYTES] {
    let mut gate_bits = telemetry.gate_mask.bits();
    if fast.running {
        gate_bits |= TRAIL_GATE_RUNNING.bits();
    } else {
        gate_bits &= !TRAIL_GATE_RUNNING.bits();
    }
    if fast.shadow_eval {
        gate_bits |= TRAIL_GATE_SHADOW_ENABLED.bits();
    } else {
        gate_bits &= !TRAIL_GATE_SHADOW_ENABLED.bits();
    }
    encode_trail_tuning_record_bytes(
        timestamp_ticks,
        fast.mode,
        telemetry.observer_valid,
        fast.running,
        fast.shadow_eval,
        TrailGateMask::from_bits(gate_bits),
        telemetry.limit_mask,
        [
            (telemetry.v_board_m_s, SCALE_VEL_CENTI_MPS),
            (fast.i_q_meas_a, SCALE_CURRENT_TWENTIETH_A),
            (telemetry.a_load_m_s2, SCALE_ACCEL_HALF_THOUSANDTH_MPS2),
            (telemetry.s_v, SCALE_UNIT_MILLI),
            (telemetry.theta_load_active_deg, SCALE_ANGLE_CENTI_DEG),
            (fast.setpoint_active_deg, SCALE_ANGLE_CENTI_DEG),
            (telemetry.setpoint_shadow_deg, SCALE_ANGLE_CENTI_DEG),
            (fast.i_cmd_active_a, SCALE_CURRENT_TWENTIETH_A),
            (telemetry.i_cmd_shadow_a, SCALE_CURRENT_TWENTIETH_A),
        ],
    )
}

/// Encode a 31-byte `TrailTuning` CCM record straight from `&TrailTelemetryV1` without building an intermediate struct.
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn encode_trail_tuning_sample_from_telemetry(
    timestamp_ticks: u32,
    telemetry: &TrailTelemetryV1,
) -> [u8; TRAIL_TUNING_SAMPLE_BYTES] {
    encode_trail_tuning_sample_with_fast_fields(
        timestamp_ticks,
        telemetry,
        TrailTuningFastFields {
            mode: telemetry.mode,
            running: telemetry.gate_mask.contains(TRAIL_GATE_RUNNING),
            shadow_eval: telemetry.gate_mask.contains(TRAIL_GATE_SHADOW_ENABLED),
            i_q_meas_a: telemetry.i_q_meas_a,
            setpoint_active_deg: telemetry.setpoint_active_deg,
            i_cmd_active_a: telemetry.i_cmd_active_a,
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn session_info_round_trips_exact_fields_and_crc() {
        let cfg = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            shadow_eval: true,
            calibration_id: 77,
            wheel_radius_m: 0.135,
            mass_kg: 90.0,
            torque_constant_nm_per_a: 0.45,
            observer_tau_s: 0.11,
            load_gain_deg_per_m_s2: 1.2,
            theta_load_max_deg: 4.0,
            ..TrailConfigV1::DEFAULT
        };
        let info = TrailSessionInfoV1::from_config(&cfg);
        let wire = info.encode_response();
        assert_eq!(wire.len(), TrailSessionInfoV1::RESPONSE_BYTES);
        assert_eq!(TrailSessionInfoV1::decode_response(&wire), Ok(info));

        let mut modified = cfg;
        modified.theta_brake_max_deg += 0.5;
        let modified_info = TrailSessionInfoV1::from_config(&modified);
        assert_ne!(modified_info.config_crc32, info.config_crc32);
        assert_ne!(info.config_crc32, 0x2144_DF1C);
    }

    #[test]
    fn telemetry_packet_round_trips_and_preserves_bit_31_u32_masks() {
        let sample = TrailTelemetryV1 {
            schema_version: TRAIL_TELEMETRY_SCHEMA_VERSION,
            device_time_us: 12_345_678_901,
            imu_seq: 99_100,
            main_seq: 49_550,
            motor_sample_age_ms: 2,
            interval_sample_count: 10,
            mode: TrailMode::ObserverOnly,
            observer_valid: true,
            ride_state_raw: 0x0312,
            gate_mask: TrailGateMask::from_bits(0x8000_005F),
            limit_mask: TrailLimitMask::from_bits(0x8000_0101),
            latched_gate_mask: TrailGateMask::from_bits(0x8000_00FF),
            latched_limit_mask: TrailLimitMask::from_bits(0x8000_03FF),
            v_vesc_m_s: 4.25,
            gyro_axle_rad_s: -0.35,
            v_board_m_s: 4.296_55,
            i_q_meas_a: 28.5,
            a_meas_board_m_s2: 0.12,
            a_free_board_m_s2: 1.95,
            a_load_m_s2: 1.83,
            s_v: 1.0,
            theta_load_active_deg: 1.45,
            theta_load_shadow_deg: 1.60,
            setpoint_active_deg: 1.45,
            setpoint_shadow_deg: 1.60,
            i_cmd_active_a: 29.0,
            i_cmd_shadow_a: 30.2,
            a_load_min_m_s2: -0.4,
            a_load_max_m_s2: 2.3,
            i_q_meas_min_a: -5.0,
            i_q_meas_max_a: 35.0,
            theta_load_peak_abs_deg: 2.1,
            experiments_valid_mask: TRAIL_EXP_HIGH_BIT_DIAG
                | TRAIL_EXP_IMU_VALID
                | TRAIL_EXP_RLS_VALID,
            accel_norm_g: 1.02,
            accel_norm_min_g: 0.35,
            f_z_world_mps2: 10.0,
            f_z_world_max_mps2: 19.2,
            slip_imu_mps2: -0.15,
            curvature_grad_rate: 0.42,
            pitch_aided_deg: 2.1,
            roll_aided_deg: -14.5,
            pitch_unaided_deg: 6.4,
            roll_unaided_deg: -8.0,
            rls_k_a_est: 0.088,
            rls_a_rr_est: 0.16,
            rls_k_v_est: 0.0045,
            r_pack_ohm: 0.24,
            r_s_est_ohm: 0.055,
            foc_duty_pred: 0.41,
        };
        let wire = sample.encode_response();
        assert_eq!(wire.len(), TrailTelemetryV1::RESPONSE_BYTES);
        let decoded = TrailTelemetryV1::decode_response(&wire).expect("valid telemetry");
        assert_eq!(decoded, sample);
        assert_eq!(decoded.gate_mask, TrailGateMask::from_bits(0x8000_005F));
        assert_eq!(decoded.limit_mask, TrailLimitMask::from_bits(0x8000_0101));
        assert_eq!(
            decoded.latched_gate_mask,
            TrailGateMask::from_bits(0x8000_00FF)
        );
        assert_eq!(
            decoded.latched_limit_mask,
            TrailLimitMask::from_bits(0x8000_03FF)
        );
        assert_eq!(
            decoded.experiments_valid_mask,
            TRAIL_EXP_HIGH_BIT_DIAG | TRAIL_EXP_IMU_VALID | TRAIL_EXP_RLS_VALID
        );
    }

    #[test]
    fn data_recorder_profile_and_trail_tuning_header_round_trip() {
        let req = encode_data_recorder_select_profile(DataRecorderProfile::TrailTuning);
        assert_eq!(req, [101, 41, 1, 5, 1]);
        assert_eq!(
            decode_data_recorder_profile_ack(&req),
            Ok(DataRecorderProfile::TrailTuning)
        );
        assert!(decode_data_recorder_profile_ack(&[101, 41, 1, 0, 1, 0, 3]).is_err());

        let hdr = TrailTuningHeaderV1 {
            sample_count: 1984,
            schema_version: 1,
            sample_size: 31,
            sample_rate_hz: 620,
            decimation: 2,
        };
        let encoded = hdr.encode_response();
        assert_eq!(encoded.len(), TrailTuningHeaderV1::RESPONSE_BYTES);
        assert_eq!(TrailTuningHeaderV1::decode_response(&encoded), Ok(hdr));

        // Compact header byte 6 = item count (13 != 0x81) is rejected cleanly.
        let mut compact = encoded;
        compact[6] = 13;
        assert_eq!(
            TrailTuningHeaderV1::decode_response(&compact),
            Err(TrailTuningHeaderError::UnexpectedHeader)
        );

        // Invalid sample size is distinguished from wrong slice length.
        let mut bad_sample_size = encoded;
        bad_sample_size[8] = 29;
        assert_eq!(
            TrailTuningHeaderV1::decode_response(&bad_sample_size),
            Err(TrailTuningHeaderError::InvalidSampleSize {
                expected: 31,
                actual: 29,
            })
        );
        assert_eq!(
            TrailTuningHeaderV1::decode_response(&encoded[..4]),
            Err(TrailTuningHeaderError::InvalidLength { actual: 4 })
        );
        assert_eq!(
            DataRecorderProfile::try_from(7),
            Err(DataRecorderProfileError::InvalidProfile(7))
        );
    }

    #[test]
    fn trail_tuning_sample_round_trips_and_preserves_bit_31_raw_u32_masks() {
        let telemetry = TrailTelemetryV1 {
            mode: TrailMode::TrailFeel,
            observer_valid: true,
            gate_mask: TrailGateMask::from_bits(0x8000_00DF),
            limit_mask: TrailLimitMask::from_bits(0x8000_0305),
            v_board_m_s: -6.42,
            i_q_meas_a: 34.84,
            a_load_m_s2: 2.416,
            s_v: 0.987,
            theta_load_active_deg: -2.75,
            setpoint_active_deg: -2.25,
            setpoint_shadow_deg: 0.50,
            i_cmd_active_a: 29.50,
            i_cmd_shadow_a: -18.20,
            ..TrailTelemetryV1::default()
        };
        let bytes = encode_trail_tuning_sample_from_telemetry(0x0102_0304, &telemetry);
        assert_eq!(bytes.len(), 31);
        let decoded = TrailTuningSampleV1::decode(&bytes).expect("valid trail tuning sample");
        assert_eq!(decoded.timestamp_ticks, 0x0102_0304);
        assert_eq!(decoded.mode, TrailMode::TrailFeel);
        assert!(decoded.observer_valid);
        assert!(decoded.running);
        assert!(decoded.shadow_eval);
        assert_eq!(decoded.gate_mask, TrailGateMask::from_bits(0x8000_00DF));
        assert_eq!(decoded.limit_mask, TrailLimitMask::from_bits(0x8000_0305));
        assert!((decoded.v_board_m_s - (-6.42)).abs() <= 0.01);
        assert!((decoded.i_q_meas_a - 34.84).abs() <= 0.02);
        assert!((decoded.a_load_m_s2 - 2.416).abs() <= 0.002);
        assert!((decoded.s_v - 0.987).abs() <= 0.001);
        assert!((decoded.theta_load_active_deg - (-2.75)).abs() <= 0.01);
        assert!((decoded.setpoint_active_deg - (-2.25)).abs() <= 0.01);
        assert!((decoded.setpoint_shadow_deg - 0.50).abs() <= 0.01);
        assert!((decoded.i_cmd_active_a - 29.50).abs() <= 0.02);
        assert!((decoded.i_cmd_shadow_a - (-18.20)).abs() <= 0.02);

        // Non-finite floats saturate deterministically to zero instead of garbage.
        let non_finite = TrailTuningSampleV1 {
            v_board_m_s: f32::NAN,
            a_load_m_s2: f32::INFINITY,
            i_cmd_shadow_a: f32::NEG_INFINITY,
            ..TrailTuningSampleV1::default()
        };
        let dec_nf = TrailTuningSampleV1::decode(&non_finite.encode()).expect("valid");
        assert_eq!(dec_nf.v_board_m_s.to_bits(), 0);
        assert_eq!(dec_nf.a_load_m_s2.to_bits(), 0);
        assert_eq!(dec_nf.i_cmd_shadow_a.to_bits(), 0);
    }
}
