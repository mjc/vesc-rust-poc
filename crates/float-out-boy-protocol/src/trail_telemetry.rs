//! Shared `no_std` wire codecs for Trail Feel session info and interval-latched telemetry.

use core::num::NonZeroU8;

use crate::trail::{
    ConfigCrc32, FLOAT_OUT_BOY_PACKAGE_ID, TRAIL_SESSION_INFO_COMMAND, TRAIL_TELEMETRY_COMMAND,
    TorqueConstant, TrailConfigV1, TrailMode, WheelRadius,
};
pub use crate::trail_contact::*;
use vesc_protocol::app_data::{FixedAppDataRequestError, parse_fixed_app_data_request};
use vesc_protocol::buffer::{
    BeReader, BeWriter, CursorError, LeReader, LeWriter, ReadBoolError, saturating_round_f32_to_i16,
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

vesc_protocol::wire_enum! {
    /// Selectable Float Out Boy CCM RAM data-recorder profile.
    #[derive(Default)]
    pub enum DataRecorderProfile {
        /// Legacy 13-item `float16_auto` recorder format (no longer emitted by firmware).
        Compact = 0,
        /// Fixed-point 31-byte Trail Feel tuning profile with raw `u32` gate and limit bitmasks.
        #[default]
        TrailTuning = 1,
        /// Fixed-point 54-byte raw contact observer input profile (`500 Hz` LE wrapping ring).
        TrailContactInput = 2,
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
    /// Unknown [`TrailObserverStatus`] discriminant.
    InvalidObserverStatus(u8),
    /// Unknown [`TrailConfigPersistStatus`] discriminant.
    InvalidConfigPersistStatus(u8),
    /// Unknown [`TrailConfigSaveReadiness`] discriminant.
    InvalidConfigSaveReadiness(u8),
    /// Wire `observer_valid` boolean disagreed with `observer_status`.
    StatusMismatch {
        /// Wire `observer_valid` flag at byte 25.
        observer_valid: bool,
        /// Decoded [`TrailObserverStatus`] at byte 80.
        status: TrailObserverStatus,
    },
    /// A wire boolean field held a byte other than `0` or `1`.
    InvalidBool(u8),
    /// Sample flags byte had reserved bits set or disagreed with `gate_mask`.
    InvalidFlags(u8),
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
            Self::InvalidObserverStatus(status) => {
                write!(f, "invalid trail observer status: {status}")
            }
            Self::InvalidConfigPersistStatus(status) => {
                write!(f, "invalid trail config persist status: {status}")
            }
            Self::InvalidConfigSaveReadiness(readiness) => {
                write!(f, "invalid trail config save readiness: {readiness}")
            }
            Self::StatusMismatch {
                observer_valid,
                status,
            } => {
                write!(
                    f,
                    "trail observer_valid ({observer_valid}) disagrees with status {status:?}"
                )
            }
            Self::InvalidBool(value) => write!(f, "invalid trail wire boolean: {value}"),
            Self::InvalidFlags(flags) => write!(f, "invalid trail sample flags: 0x{flags:02x}"),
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
    /// Reported decimation divider was zero.
    InvalidDecimation,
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
            Self::InvalidDecimation => f.write_str("invalid TrailTuning decimation: must be >= 1"),
        }
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for TrailTuningHeaderError {}

const fn cursor_to_telemetry_err(
    actual: usize,
) -> impl Fn(CursorError) -> TrailTelemetryError + Copy {
    move |_| TrailTelemetryError::InvalidLength { actual }
}

const fn bool_to_telemetry_err(
    actual: usize,
) -> impl Fn(ReadBoolError) -> TrailTelemetryError + Copy {
    move |error| match error {
        ReadBoolError::Eof(_) => TrailTelemetryError::InvalidLength { actual },
        ReadBoolError::InvalidValue(value) => TrailTelemetryError::InvalidBool(value),
    }
}

/// Active schema version for [`TrailSessionInfoV1`] and [`TrailTelemetryV1`].
pub const TRAIL_TELEMETRY_SCHEMA_VERSION: u16 = 1;

vesc_protocol::wire_enum! {
    /// Authoritative lifecycle status of the Trail Feel longitudinal observer on the latest tick.
    #[derive(Default)]
    pub enum TrailObserverStatus {
        /// Board is parked in `READY` or idle between rides (observer resets off the board).
        #[default]
        StandbyReady = 0,
        /// Package is in `STARTUP` (settling / waiting to engage).
        StandbyStartup = 1,
        /// Package is `DISABLED`.
        StandbyDisabled = 2,
        /// Active ride mode is `Flywheel` (Trail Feel observer paused).
        PausedFlywheel = 3,
        /// Board is inverted in `DarkRide` (Trail Feel observer paused).
        PausedDarkRide = 4,
        /// `ReverseStop` is active (Trail Feel observer paused).
        PausedReverseStop = 5,
        /// Wheelslip detected (observer reset until traction recovers).
        PausedWheelslip = 6,
        /// Engaged in an eligible mode on tick 1 (seeding derivative history).
        PrimingFirstTick = 7,
        /// Observer is primed and actively tracking `a_load`.
        PrimedActive = 8,
        /// Sensor or config inputs were non-finite or non-positive (`dt`, `mass_kg`, `observer_tau_s`).
        InvalidInputs = 9,
    }
}

impl TrailObserverStatus {
    /// All [`TrailObserverStatus`] variants in exact wire ID order (`0..=9`).
    pub const ALL: [Self; 10] = [
        Self::StandbyReady,
        Self::StandbyStartup,
        Self::StandbyDisabled,
        Self::PausedFlywheel,
        Self::PausedDarkRide,
        Self::PausedReverseStop,
        Self::PausedWheelslip,
        Self::PrimingFirstTick,
        Self::PrimedActive,
        Self::InvalidInputs,
    ];

    /// True when the observer is primed and emitting valid `a_load`.
    #[must_use]
    pub const fn is_primed(self) -> bool {
        match self {
            Self::PrimedActive => true,
            Self::StandbyReady
            | Self::StandbyStartup
            | Self::StandbyDisabled
            | Self::PausedFlywheel
            | Self::PausedDarkRide
            | Self::PausedReverseStop
            | Self::PausedWheelslip
            | Self::PrimingFirstTick
            | Self::InvalidInputs => false,
        }
    }

    /// Concise human-readable status label displayed in telemetry UIs and CLI diagnostics.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::StandbyReady => "Standby · Parked (READY)",
            Self::StandbyStartup => "Standby · Startup",
            Self::StandbyDisabled => "Standby · Disabled",
            Self::PausedFlywheel => "Paused · Flywheel",
            Self::PausedDarkRide => "Paused · Darkride",
            Self::PausedReverseStop => "Paused · Reverse stop",
            Self::PausedWheelslip => "Re-priming · Wheelslip",
            Self::PrimingFirstTick => "Priming · Tick 1",
            Self::PrimedActive => "Active · Primed",
            Self::InvalidInputs => "Paused · Invalid inputs",
        }
    }
}

vesc_protocol::wire_enum! {
    /// Authoritative companion EEPROM persistence status of the active Trail Feel config.
    #[derive(Default)]
    pub enum TrailConfigPersistStatus {
        /// Active RAM config matches persisted EEPROM (or clean startup default).
        #[default]
        Synced = 0,
        /// Active RAM config differs from persisted EEPROM (unpersisted edit or deferred write pending).
        UnsavedInRam = 1,
        /// Companion EEPROM write is currently in progress.
        Saving = 2,
        /// Latest companion EEPROM save failed; active changes remain in RAM only.
        SaveFailed = 3,
    }
}

impl TrailConfigPersistStatus {
    /// All [`TrailConfigPersistStatus`] variants in exact wire ID order (`0..=3`).
    pub const ALL: [Self; 4] = [
        Self::Synced,
        Self::UnsavedInRam,
        Self::Saving,
        Self::SaveFailed,
    ];

    /// True when active RAM config has not been cleanly persisted to EEPROM.
    #[must_use]
    pub const fn is_unsaved(self) -> bool {
        match self {
            Self::UnsavedInRam | Self::SaveFailed => true,
            Self::Synced | Self::Saving => false,
        }
    }

    /// True when the latest companion EEPROM save failed.
    #[must_use]
    pub const fn is_error(self) -> bool {
        match self {
            Self::SaveFailed => true,
            Self::Synced | Self::UnsavedInRam | Self::Saving => false,
        }
    }

    /// Concise human-readable status label displayed in header badges.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Synced => "Synced",
            Self::UnsavedInRam => "Unsaved in RAM",
            Self::Saving => "Saving...",
            Self::SaveFailed => "EEPROM save failed (RAM only)",
        }
    }
}

vesc_protocol::wire_enum! {
    /// Whether the board is currently parked and eligible to persist Trail Feel config to EEPROM.
    #[derive(Default)]
    pub enum TrailConfigSaveReadiness {
        /// Board recently disengaged and is waiting out the 1 s settle delay (`default = 0`).
        #[default]
        SettlingAfterDisengage = 0,
        /// Board is currently engaged (`Running`).
        Riding = 1,
        /// Wheel is still turning above parked thresholds.
        WheelMoving = 2,
        /// An EEPROM read or write operation is already active.
        EepromBusy = 3,
        /// Board is stopped, settled, and idle: safe to write EEPROM.
        ParkedReady = 4,
    }
}

impl TrailConfigSaveReadiness {
    /// All [`TrailConfigSaveReadiness`] variants in exact wire ID order (`0..=4`).
    pub const ALL: [Self; 5] = [
        Self::SettlingAfterDisengage,
        Self::Riding,
        Self::WheelMoving,
        Self::EepromBusy,
        Self::ParkedReady,
    ];

    /// True when persistence to companion EEPROM is currently permitted.
    #[must_use]
    pub const fn is_parked(self) -> bool {
        match self {
            Self::ParkedReady => true,
            Self::SettlingAfterDisengage | Self::Riding | Self::WheelMoving | Self::EepromBusy => {
                false
            }
        }
    }

    /// Concise human-readable parked/blocked guidance shown next to the Save button.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::SettlingAfterDisengage => "Settling after stop...",
            Self::Riding => "Stop riding to save",
            Self::WheelMoving => "Stop wheel to save",
            Self::EepromBusy => "EEPROM busy",
            Self::ParkedReady => "Ready to save",
        }
    }
}

crate::trail_bitmask! {
    /// Strongly typed `u32` eligibility/gating bitmask (`TrailGateMask::*`).
    pub struct TrailGateMask(u32);
    /// `gate_mask` bit 0: configured `TrailMode` is `TrailFeel`.
    const MODE_ENABLED = 1 << 0;
    /// `gate_mask` bit 1: `run_state` is `Running`.
    const RUNNING = 1 << 1;
    /// `gate_mask` bit 2: ride mode is `Normal` or `HandTest`.
    const MODE_ELIGIBLE = 1 << 2;
    /// `gate_mask` bit 3: board orientation is `Upright`.
    const UPRIGHT = 1 << 3;
    /// `gate_mask` bit 4: `ReverseStop` is inactive.
    const NOT_REVERSE_STOP = 1 << 4;
    /// `gate_mask` bit 5: observer is primed and emitting valid `a_load`.
    const OBSERVER_VALID = 1 << 5;
    /// `gate_mask` bit 7: active `TrailFeel` compensation loop permitted.
    const TRAIL_FEEL_ACTIVE = 1 << 7;
    /// `gate_mask` bit 9: deferred companion config EEPROM write reached terminal failure.
    const CONFIG_PERSIST_FAILED = 1 << 9;
    /// `gate_mask` bit 31: fault or active protection condition observed (tests bit-31 `u32` preservation).
    const PROTECTION_OR_FAULT_PRESENT = 1 << 31;
}

crate::trail_bitmask! {
    /// Strongly typed `u32` limiter and protection event bitmask (`TrailLimitMask::*`).
    pub struct TrailLimitMask(u32);
    /// `limit_mask` bit 0: wheelslip detected.
    const WHEELSLIP = 1 << 0;
    /// `limit_mask` bit 1: duty pushback adjustment active.
    const PUSHBACK_DUTY = 1 << 1;
    /// `limit_mask` bit 2: speed pushback adjustment active.
    const PUSHBACK_SPEED = 1 << 2;
    /// `limit_mask` bit 3: high/low voltage pushback adjustment active.
    const PUSHBACK_VOLTAGE = 1 << 3;
    /// `limit_mask` bit 4: thermal pushback adjustment active.
    const PUSHBACK_TEMP = 1 << 4;
    /// `limit_mask` bit 5: error pushback adjustment active.
    const PUSHBACK_ERROR = 1 << 5;
    /// `limit_mask` bit 6: startup centering active.
    const CENTERING = 1 << 6;
    /// `limit_mask` bit 7: `theta_load` clamped to `theta_load_max_deg`.
    const THETA_CLAMPED = 1 << 7;
    /// `limit_mask` bit 8: `theta_load` rate limited by slew ceiling.
    const SLEW_LIMITED = 1 << 8;
    /// `limit_mask` bit 9: first tick after activation masked by protection/init guard.
    const FIRST_TICK_MASKED = 1 << 9;
    /// `limit_mask` bit 10: releasing toward zero under protective state.
    const PROTECTION_RELEASE = 1 << 10;
    /// `limit_mask` bit 11: unloaded wheelslip `I_q` drive cap active.
    const UNLOADED_SPINUP_CAP = 1 << 11;
    /// `limit_mask` bit 12: confirmed-airborne `I_q` drive cap active.
    const AIRBORNE_IQ_CAP = 1 << 12;
    /// `limit_mask` bit 13: early high-voltage pushback headroom limiter active.
    const EARLY_HV_PUSHBACK = 1 << 13;
    /// `limit_mask` bit 14: model-free `slip_imu` traction control drive derate active.
    const SLIP_TC = 1 << 14;
    /// `limit_mask` bit 31: diagnostic high-bit limit latch marker.
    const HIGH_BIT_DIAG = 1 << 31;
}

crate::trail_bitmask! {
    /// Strongly typed `u32` shadow Phase-1 experiments validity bitmask (`TrailExperimentsMask::*`).
    pub struct TrailExperimentsMask(u32);
    /// `experiments_valid_mask` bit 0: 620 Hz IMU experiments active with finite vectors.
    const IMU_VALID = 1 << 0;
    /// `experiments_valid_mask` bit 1: speed and steady-accel gates pass for `curvature_grad_rate`.
    const CURVATURE_VALID = 1 << 1;
    /// `experiments_valid_mask` bit 2: shadow AHRS comparators are primed.
    const AHRS_VALID = 1 << 2;
    /// `experiments_valid_mask` bit 3: shadow aided AHRS applied kinematic subtraction on tick.
    const AHRS_AIDED = 1 << 3;
    /// `experiments_valid_mask` bit 4: observability-gated 3-param RLS has converged/updated.
    const RLS_VALID = 1 << 4;
    /// `experiments_valid_mask` bit 5: `r_pack_ohm` step estimator has a valid resistance estimate.
    const RPACK_VALID = 1 << 5;
    /// `experiments_valid_mask` bit 6: low-speed steady `r_s_est_ohm` estimator has a valid estimate.
    const RS_VALID = 1 << 6;
    /// `experiments_valid_mask` bit 7: unified 3-channel contact observer emitted a valid sample.
    const CONTACT_VALID = 1 << 7;
    /// `experiments_valid_mask` bit 31: diagnostic high-bit mask marker.
    const HIGH_BIT_DIAG = 1 << 31;
}

impl TrailGateMask {
    /// Ordered human-readable labels for the primary [`TrailGateMask`] flags.
    pub const FLAG_LABELS: &[(Self, &str)] = &[
        (Self::MODE_ENABLED, "TrailFeel"),
        (Self::RUNNING, "Running"),
        (Self::MODE_ELIGIBLE, "Mode OK"),
        (Self::UPRIGHT, "Upright"),
        (Self::NOT_REVERSE_STOP, "No RevStop"),
        (Self::OBSERVER_VALID, "Observer"),
        (Self::TRAIL_FEEL_ACTIVE, "Active"),
        (Self::CONFIG_PERSIST_FAILED, "EEPROM Err"),
        (Self::PROTECTION_OR_FAULT_PRESENT, "Protect/Fault"),
    ];
}

impl TrailLimitMask {
    /// Ordered human-readable labels for active [`TrailLimitMask`] limiters.
    pub const FLAG_LABELS: &[(Self, &str)] = &[
        (Self::WHEELSLIP, "Wheelslip"),
        (Self::PUSHBACK_DUTY, "PB Duty"),
        (Self::PUSHBACK_SPEED, "PB Speed"),
        (Self::PUSHBACK_VOLTAGE, "PB Volt"),
        (Self::PUSHBACK_TEMP, "PB Temp"),
        (Self::PUSHBACK_ERROR, "PB Err"),
        (Self::CENTERING, "Centering"),
        (Self::THETA_CLAMPED, "Theta Clamp"),
        (Self::SLEW_LIMITED, "Slew Limit"),
        (Self::FIRST_TICK_MASKED, "Tick 1 Mask"),
        (Self::PROTECTION_RELEASE, "Protect Release"),
        (Self::UNLOADED_SPINUP_CAP, "Spinup Cap"),
        (Self::AIRBORNE_IQ_CAP, "Airborne Cap"),
        (Self::EARLY_HV_PUSHBACK, "Early HV"),
        (Self::SLIP_TC, "Slip TC"),
    ];
}

impl TrailExperimentsMask {
    /// Ordered human-readable labels for active [`TrailExperimentsMask`] modules.
    pub const FLAG_LABELS: &[(Self, &str)] = &[
        (Self::IMU_VALID, "IMU"),
        (Self::CURVATURE_VALID, "Curvature"),
        (Self::AHRS_VALID, "AHRS"),
        (Self::AHRS_AIDED, "Aided AHRS"),
        (Self::RLS_VALID, "RLS"),
        (Self::RPACK_VALID, "R_pack"),
        (Self::RS_VALID, "R_s"),
        (Self::CONTACT_VALID, "Contact"),
    ];
}

/// `gate_mask` bit 0: configured `TrailMode` is `TrailFeel`.
pub const TRAIL_GATE_MODE_ENABLED: TrailGateMask = TrailGateMask::MODE_ENABLED;
/// `gate_mask` bit 1: `run_state` is `Running`.
pub const TRAIL_GATE_RUNNING: TrailGateMask = TrailGateMask::RUNNING;
/// `gate_mask` bit 2: ride mode is `Normal` or `HandTest`.
pub const TRAIL_GATE_MODE_ELIGIBLE: TrailGateMask = TrailGateMask::MODE_ELIGIBLE;
/// `gate_mask` bit 3: board orientation is `Upright`.
pub const TRAIL_GATE_UPRIGHT: TrailGateMask = TrailGateMask::UPRIGHT;
/// `gate_mask` bit 4: `ReverseStop` is inactive.
pub const TRAIL_GATE_NOT_REVERSE_STOP: TrailGateMask = TrailGateMask::NOT_REVERSE_STOP;
/// `gate_mask` bit 5: observer is primed and emitting valid `a_load`.
pub const TRAIL_GATE_OBSERVER_VALID: TrailGateMask = TrailGateMask::OBSERVER_VALID;
/// `gate_mask` bit 7: active `TrailFeel` compensation loop permitted.
pub const TRAIL_GATE_TRAIL_FEEL_ACTIVE: TrailGateMask = TrailGateMask::TRAIL_FEEL_ACTIVE;
/// `gate_mask` bit 9: deferred companion config EEPROM write reached terminal failure.
pub const TRAIL_GATE_CONFIG_PERSIST_FAILED: TrailGateMask = TrailGateMask::CONFIG_PERSIST_FAILED;
/// `gate_mask` bit 31: fault or active protection condition observed (tests bit-31 `u32` preservation).
pub const TRAIL_GATE_PROTECTION_OR_FAULT_PRESENT: TrailGateMask =
    TrailGateMask::PROTECTION_OR_FAULT_PRESENT;

/// `limit_mask` bit 0: wheelslip detected.
pub const TRAIL_LIMIT_WHEELSLIP: TrailLimitMask = TrailLimitMask::WHEELSLIP;
/// `limit_mask` bit 1: duty pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_DUTY: TrailLimitMask = TrailLimitMask::PUSHBACK_DUTY;
/// `limit_mask` bit 2: speed pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_SPEED: TrailLimitMask = TrailLimitMask::PUSHBACK_SPEED;
/// `limit_mask` bit 3: high/low voltage pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_VOLTAGE: TrailLimitMask = TrailLimitMask::PUSHBACK_VOLTAGE;
/// `limit_mask` bit 4: thermal pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_TEMP: TrailLimitMask = TrailLimitMask::PUSHBACK_TEMP;
/// `limit_mask` bit 5: error pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_ERROR: TrailLimitMask = TrailLimitMask::PUSHBACK_ERROR;
/// `limit_mask` bit 6: startup centering active.
pub const TRAIL_LIMIT_CENTERING: TrailLimitMask = TrailLimitMask::CENTERING;
/// `limit_mask` bit 7: `theta_load` clamped to `theta_load_max_deg`.
pub const TRAIL_LIMIT_THETA_CLAMPED: TrailLimitMask = TrailLimitMask::THETA_CLAMPED;
/// `limit_mask` bit 8: `theta_load` rate limited by slew ceiling.
pub const TRAIL_LIMIT_SLEW_LIMITED: TrailLimitMask = TrailLimitMask::SLEW_LIMITED;
/// `limit_mask` bit 9: first tick after activation masked by protection/init guard.
pub const TRAIL_LIMIT_FIRST_TICK_MASKED: TrailLimitMask = TrailLimitMask::FIRST_TICK_MASKED;
/// `limit_mask` bit 10: releasing toward zero under protective state.
pub const TRAIL_LIMIT_PROTECTION_RELEASE: TrailLimitMask = TrailLimitMask::PROTECTION_RELEASE;
/// `limit_mask` bit 11: unloaded wheelslip `I_q` drive cap active.
pub const TRAIL_LIMIT_UNLOADED_SPINUP_CAP: TrailLimitMask = TrailLimitMask::UNLOADED_SPINUP_CAP;
/// `limit_mask` bit 12: confirmed-airborne `I_q` drive cap active.
pub const TRAIL_LIMIT_AIRBORNE_IQ_CAP: TrailLimitMask = TrailLimitMask::AIRBORNE_IQ_CAP;
/// `limit_mask` bit 13: early high-voltage pushback headroom limiter active.
pub const TRAIL_LIMIT_EARLY_HV_PUSHBACK: TrailLimitMask = TrailLimitMask::EARLY_HV_PUSHBACK;
/// `limit_mask` bit 14: model-free `slip_imu` traction control drive derate active.
pub const TRAIL_LIMIT_SLIP_TC: TrailLimitMask = TrailLimitMask::SLIP_TC;
/// `limit_mask` bit 31: diagnostic high-bit limit latch marker.
pub const TRAIL_LIMIT_HIGH_BIT_DIAG: TrailLimitMask = TrailLimitMask::HIGH_BIT_DIAG;

/// `experiments_valid_mask` bit 0: 620 Hz IMU experiments active with finite vectors.
pub const TRAIL_EXP_IMU_VALID: TrailExperimentsMask = TrailExperimentsMask::IMU_VALID;
/// `experiments_valid_mask` bit 1: speed and steady-accel gates pass for `curvature_grad_rate`.
pub const TRAIL_EXP_CURVATURE_VALID: TrailExperimentsMask = TrailExperimentsMask::CURVATURE_VALID;
/// `experiments_valid_mask` bit 2: shadow AHRS comparators are primed.
pub const TRAIL_EXP_AHRS_VALID: TrailExperimentsMask = TrailExperimentsMask::AHRS_VALID;
/// `experiments_valid_mask` bit 3: shadow aided AHRS applied kinematic subtraction on tick.
pub const TRAIL_EXP_AHRS_AIDED: TrailExperimentsMask = TrailExperimentsMask::AHRS_AIDED;
/// `experiments_valid_mask` bit 4: observability-gated 3-param RLS has converged/updated.
pub const TRAIL_EXP_RLS_VALID: TrailExperimentsMask = TrailExperimentsMask::RLS_VALID;
/// `experiments_valid_mask` bit 5: `r_pack_ohm` step estimator has a valid resistance estimate.
pub const TRAIL_EXP_RPACK_VALID: TrailExperimentsMask = TrailExperimentsMask::RPACK_VALID;
/// `experiments_valid_mask` bit 6: low-speed steady `r_s_est_ohm` estimator has a valid estimate.
pub const TRAIL_EXP_RS_VALID: TrailExperimentsMask = TrailExperimentsMask::RS_VALID;
/// `experiments_valid_mask` bit 7: unified 3-channel contact observer emitted a valid sample.
pub const TRAIL_EXP_CONTACT_VALID: TrailExperimentsMask = TrailExperimentsMask::CONTACT_VALID;
/// `experiments_valid_mask` bit 31: diagnostic high-bit mask marker.
pub const TRAIL_EXP_HIGH_BIT_DIAG: TrailExperimentsMask = TrailExperimentsMask::HIGH_BIT_DIAG;

/// Session-level Trail Feel configuration summary returned by `TrailSessionInfo`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailSessionInfoV1 {
    /// Telemetry/CSV wire schema version (`1`).
    pub schema_version: u16,
    /// Active [`TrailMode`].
    pub mode: TrailMode,
    /// Active calibration identifier.
    pub calibration_id: u32,
    /// IEEE CRC-32 of active [`TrailConfigV1::encode()`].
    pub config_crc32: ConfigCrc32,
    /// Effective loaded wheel radius in meters (configured override or firmware `si_wheel_diameter / 2`).
    pub wheel_radius_m: f32,
    /// Configured rider + board mass in kilograms.
    pub mass_kg: f32,
    /// Effective torque constant in N*m/A (configured override or firmware-derived FOC constant).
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

    /// Build session metadata directly from active [`TrailConfigV1`] and resolved plant parameters.
    #[must_use]
    pub fn from_resolved_config(
        config: &TrailConfigV1,
        wheel_radius: WheelRadius,
        torque_constant: TorqueConstant,
    ) -> Self {
        Self {
            schema_version: TRAIL_TELEMETRY_SCHEMA_VERSION,
            mode: config.mode,
            calibration_id: config.calibration_id,
            config_crc32: config.crc32(),
            wheel_radius_m: wheel_radius.as_meters(),
            mass_kg: config.mass_kg,
            torque_constant_nm_per_a: torque_constant.as_nm_per_a(),
            observer_tau_s: config.observer_tau_s,
            load_gain_deg_per_m_s2: config.load_gain_up_deg_per_m_s2,
            theta_load_max_deg: config.theta_load_max_up_deg,
        }
    }

    /// Encode `[101, 46, ...]` into `out`, returning bytes written (`38`).
    #[must_use]
    pub fn encode_response_into(&self, out: &mut [u8]) -> Option<usize> {
        let out = out.get_mut(..Self::RESPONSE_BYTES)?;
        let mut writer = LeWriter::new(out);
        writer.write_u8(FLOAT_OUT_BOY_PACKAGE_ID).ok()?;
        writer.write_u8(TRAIL_SESSION_INFO_COMMAND).ok()?;
        writer.write_u16(self.schema_version).ok()?;
        writer.write_u8(self.mode.id()).ok()?;
        writer.write_bool(false).ok()?;
        writer.write_u32(self.calibration_id).ok()?;
        writer.write_u32(self.config_crc32.as_u32()).ok()?;
        for value in [
            self.wheel_radius_m,
            self.mass_kg,
            self.torque_constant_nm_per_a,
            self.observer_tau_s,
            self.load_gain_deg_per_m_s2,
            self.theta_load_max_deg,
        ] {
            writer.write_f32(value).ok()?;
        }
        Some(writer.written())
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
    /// Returns [`TrailTelemetryError`] when header, schema version, mode byte, bool byte, or length fails.
    pub fn decode_response(response: &[u8]) -> Result<Self, TrailTelemetryError> {
        let payload = parse_fixed_app_data_request::<{ Self::RESPONSE_BYTES - 2 }>(
            response,
            FLOAT_OUT_BOY_PACKAGE_ID,
            TRAIL_SESSION_INFO_COMMAND,
        )
        .map_err(TrailTelemetryError::Frame)?;

        let err = cursor_to_telemetry_err(response.len());
        let mut reader = LeReader::new(payload);
        let schema_version = reader.read_u16().map_err(err)?;
        if schema_version != TRAIL_TELEMETRY_SCHEMA_VERSION {
            return Err(TrailTelemetryError::UnsupportedVersion(schema_version));
        }
        let mode_byte = reader.read_u8().map_err(err)?;
        let mode = TrailMode::from_wire_id(mode_byte)
            .ok_or(TrailTelemetryError::InvalidMode(mode_byte))?;
        let _reserved_shadow_flag = reader
            .read_bool()
            .map_err(bool_to_telemetry_err(response.len()))?;

        Ok(Self {
            schema_version,
            mode,
            calibration_id: reader.read_u32().map_err(err)?,
            config_crc32: ConfigCrc32::from_raw(reader.read_u32().map_err(err)?),
            wheel_radius_m: reader.read_f32().map_err(err)?,
            mass_kg: reader.read_f32().map_err(err)?,
            torque_constant_nm_per_a: reader.read_f32().map_err(err)?,
            observer_tau_s: reader.read_f32().map_err(err)?,
            load_gain_deg_per_m_s2: reader.read_f32().map_err(err)?,
            theta_load_max_deg: reader.read_f32().map_err(err)?,
        })
    }
}

/// Instantaneous + interval-latched Trail Feel telemetry packet (`188` bytes total).
#[derive(Debug, Clone, Copy, PartialEq)]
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
    /// Authoritative observer priming/pause/standby status (`observer_valid() == observer_status.is_primed()`).
    pub observer_status: TrailObserverStatus,
    /// Authoritative companion EEPROM persistence status (`byte 81`).
    pub config_persist_status: TrailConfigPersistStatus,
    /// Authoritative parked-save readiness classification (`byte 82`).
    pub config_save_readiness: TrailConfigSaveReadiness,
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
    /// Active applied `theta_load` offset in degrees.
    pub theta_load_active_deg: f32,
    /// Active total board setpoint in degrees.
    pub setpoint_active_deg: f32,
    /// Active commanded PID current in Amps.
    pub i_cmd_active_a: f32,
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
    /// Bitwise OR validity/gate mask for shadow Phase-1 experiments (`TrailExperimentsMask::*`).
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
    /// Online-estimated total rider+board mass in kg (`0.0` when `RLS` has not converged).
    pub learned_mass_kg: f32,
}

impl Default for TrailTelemetryV1 {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl TrailTelemetryV1 {
    /// Fixed wire size of a complete `[101, 47, ...]` telemetry reply (`188` bytes).
    pub const RESPONSE_BYTES: usize = 188;

    /// Zeroed telemetry snapshot carrying the active [`TRAIL_TELEMETRY_SCHEMA_VERSION`].
    pub const DEFAULT: Self = Self {
        schema_version: TRAIL_TELEMETRY_SCHEMA_VERSION,
        device_time_us: 0,
        imu_seq: 0,
        main_seq: 0,
        motor_sample_age_ms: 0,
        interval_sample_count: 0,
        mode: TrailMode::TrailFeel,
        observer_status: TrailObserverStatus::StandbyReady,
        config_persist_status: TrailConfigPersistStatus::Synced,
        config_save_readiness: TrailConfigSaveReadiness::SettlingAfterDisengage,
        ride_state_raw: 0,
        gate_mask: TrailGateMask::EMPTY,
        limit_mask: TrailLimitMask::EMPTY,
        latched_gate_mask: TrailGateMask::EMPTY,
        latched_limit_mask: TrailLimitMask::EMPTY,
        v_vesc_m_s: 0.0,
        gyro_axle_rad_s: 0.0,
        v_board_m_s: 0.0,
        i_q_meas_a: 0.0,
        a_meas_board_m_s2: 0.0,
        a_free_board_m_s2: 0.0,
        a_load_m_s2: 0.0,
        s_v: 0.0,
        theta_load_active_deg: 0.0,
        setpoint_active_deg: 0.0,
        i_cmd_active_a: 0.0,
        a_load_min_m_s2: 0.0,
        a_load_max_m_s2: 0.0,
        i_q_meas_min_a: 0.0,
        i_q_meas_max_a: 0.0,
        theta_load_peak_abs_deg: 0.0,
        experiments_valid_mask: TrailExperimentsMask::EMPTY,
        accel_norm_g: 0.0,
        accel_norm_min_g: 0.0,
        f_z_world_mps2: 0.0,
        f_z_world_max_mps2: 0.0,
        slip_imu_mps2: 0.0,
        curvature_grad_rate: 0.0,
        pitch_aided_deg: 0.0,
        roll_aided_deg: 0.0,
        pitch_unaided_deg: 0.0,
        roll_unaided_deg: 0.0,
        rls_k_a_est: 0.0,
        rls_a_rr_est: 0.0,
        rls_k_v_est: 0.0,
        r_pack_ohm: 0.0,
        r_s_est_ohm: 0.0,
        foc_duty_pred: 0.0,
        learned_mass_kg: 0.0,
    };

    /// True when the observer was primed and valid on the latest tick.
    #[must_use]
    pub const fn observer_valid(&self) -> bool {
        self.observer_status.is_primed()
    }

    /// Encode `[101, 47, ...]` into `out`, returning `Some(RESPONSE_BYTES)` (`188`).
    #[must_use]
    pub fn encode_response_into(&self, out: &mut [u8]) -> Option<usize> {
        let out = out.get_mut(..Self::RESPONSE_BYTES)?;
        let mut writer = LeWriter::new(out);
        writer.write_u8(FLOAT_OUT_BOY_PACKAGE_ID).ok()?;
        writer.write_u8(TRAIL_TELEMETRY_COMMAND).ok()?;
        writer.write_u16(self.schema_version).ok()?;
        writer.write_u64(self.device_time_us).ok()?;
        writer.write_u32(self.imu_seq).ok()?;
        writer.write_u32(self.main_seq).ok()?;
        writer.write_u16(self.motor_sample_age_ms).ok()?;
        writer.write_u16(self.interval_sample_count).ok()?;
        writer.write_u8(self.mode.id()).ok()?;
        writer.write_bool(self.observer_valid()).ok()?;
        writer.write_u16(self.ride_state_raw).ok()?;
        writer.write_u32(self.gate_mask.bits()).ok()?;
        writer.write_u32(self.limit_mask.bits()).ok()?;
        writer.write_u32(self.latched_gate_mask.bits()).ok()?;
        writer.write_u32(self.latched_limit_mask.bits()).ok()?;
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
        ] {
            writer.write_f32(value).ok()?;
        }
        writer.write_u8(self.observer_status.id()).ok()?;
        writer.write_u8(self.config_persist_status.id()).ok()?;
        writer.write_u8(self.config_save_readiness.id()).ok()?;
        writer.write_u8(0).ok()?;
        writer.write_f32(self.setpoint_active_deg).ok()?;
        writer.write_f32(self.learned_mass_kg).ok()?;
        writer.write_f32(self.i_cmd_active_a).ok()?;
        writer.write_f32(0.0).ok()?;
        for value in [
            self.a_load_min_m_s2,
            self.a_load_max_m_s2,
            self.i_q_meas_min_a,
            self.i_q_meas_max_a,
            self.theta_load_peak_abs_deg,
        ] {
            writer.write_f32(value).ok()?;
        }
        writer.write_u32(self.experiments_valid_mask.bits()).ok()?;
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
            writer.write_f32(value).ok()?;
        }
        Some(writer.written())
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
    /// Returns [`TrailTelemetryError`] if length, header, schema version, mode byte, or boolean byte is invalid.
    pub fn decode_response(response: &[u8]) -> Result<Self, TrailTelemetryError> {
        let payload = parse_fixed_app_data_request::<{ Self::RESPONSE_BYTES - 2 }>(
            response,
            FLOAT_OUT_BOY_PACKAGE_ID,
            TRAIL_TELEMETRY_COMMAND,
        )
        .map_err(TrailTelemetryError::Frame)?;

        let err = cursor_to_telemetry_err(response.len());
        let bool_err = bool_to_telemetry_err(response.len());
        let mut reader = LeReader::new(payload);
        let schema_version = reader.read_u16().map_err(err)?;
        if schema_version != TRAIL_TELEMETRY_SCHEMA_VERSION {
            return Err(TrailTelemetryError::UnsupportedVersion(schema_version));
        }

        let device_time_us = reader.read_u64().map_err(err)?;
        let imu_seq = reader.read_u32().map_err(err)?;
        let main_seq = reader.read_u32().map_err(err)?;
        let motor_sample_age_ms = reader.read_u16().map_err(err)?;
        let interval_sample_count = reader.read_u16().map_err(err)?;
        let mode_byte = reader.read_u8().map_err(err)?;
        let mode = TrailMode::from_wire_id(mode_byte)
            .ok_or(TrailTelemetryError::InvalidMode(mode_byte))?;
        let observer_valid = reader.read_bool().map_err(bool_err)?;
        let ride_state_raw = reader.read_u16().map_err(err)?;
        let gate_mask = TrailGateMask::from_bits(reader.read_u32().map_err(err)?);
        let limit_mask = TrailLimitMask::from_bits(reader.read_u32().map_err(err)?);
        let latched_gate_mask = TrailGateMask::from_bits(reader.read_u32().map_err(err)?);
        let latched_limit_mask = TrailLimitMask::from_bits(reader.read_u32().map_err(err)?);
        let v_vesc_m_s = reader.read_f32().map_err(err)?;
        let gyro_axle_rad_s = reader.read_f32().map_err(err)?;
        let v_board_m_s = reader.read_f32().map_err(err)?;
        let i_q_meas_a = reader.read_f32().map_err(err)?;
        let a_meas_board_m_s2 = reader.read_f32().map_err(err)?;
        let a_free_board_m_s2 = reader.read_f32().map_err(err)?;
        let a_load_m_s2 = reader.read_f32().map_err(err)?;
        let s_v = reader.read_f32().map_err(err)?;
        let theta_load_active_deg = reader.read_f32().map_err(err)?;
        let (observer_status, config_persist_status, config_save_readiness) =
            read_observer_and_config_status(&mut reader, observer_valid, err)?;
        let setpoint_active_deg = reader.read_f32().map_err(err)?;
        let learned_mass_kg = reader.read_f32().map_err(err)?;
        let i_cmd_active_a = reader.read_f32().map_err(err)?;
        let _reserved_icmd_shadow = reader.read_f32().map_err(err)?;
        let a_load_min_m_s2 = reader.read_f32().map_err(err)?;
        let a_load_max_m_s2 = reader.read_f32().map_err(err)?;
        let i_q_meas_min_a = reader.read_f32().map_err(err)?;
        let i_q_meas_max_a = reader.read_f32().map_err(err)?;
        let theta_load_peak_abs_deg = reader.read_f32().map_err(err)?;
        let experiments_valid_mask =
            TrailExperimentsMask::from_bits(reader.read_u32().map_err(err)?);
        read_telemetry_tail(
            &mut reader,
            Self {
                schema_version,
                device_time_us,
                imu_seq,
                main_seq,
                motor_sample_age_ms,
                interval_sample_count,
                mode,
                observer_status,
                config_persist_status,
                config_save_readiness,
                ride_state_raw,
                gate_mask,
                limit_mask,
                latched_gate_mask,
                latched_limit_mask,
                v_vesc_m_s,
                gyro_axle_rad_s,
                v_board_m_s,
                i_q_meas_a,
                a_meas_board_m_s2,
                a_free_board_m_s2,
                a_load_m_s2,
                s_v,
                theta_load_active_deg,
                setpoint_active_deg,
                i_cmd_active_a,
                a_load_min_m_s2,
                a_load_max_m_s2,
                i_q_meas_min_a,
                i_q_meas_max_a,
                theta_load_peak_abs_deg,
                experiments_valid_mask,
                learned_mass_kg,
                ..Self::DEFAULT
            },
            err,
        )
    }
}

fn read_telemetry_tail(
    reader: &mut LeReader<'_>,
    mut out: TrailTelemetryV1,
    err: impl Fn(CursorError) -> TrailTelemetryError + Copy,
) -> Result<TrailTelemetryV1, TrailTelemetryError> {
    out.accel_norm_g = reader.read_f32().map_err(err)?;
    out.accel_norm_min_g = reader.read_f32().map_err(err)?;
    out.f_z_world_mps2 = reader.read_f32().map_err(err)?;
    out.f_z_world_max_mps2 = reader.read_f32().map_err(err)?;
    out.slip_imu_mps2 = reader.read_f32().map_err(err)?;
    out.curvature_grad_rate = reader.read_f32().map_err(err)?;
    out.pitch_aided_deg = reader.read_f32().map_err(err)?;
    out.roll_aided_deg = reader.read_f32().map_err(err)?;
    out.pitch_unaided_deg = reader.read_f32().map_err(err)?;
    out.roll_unaided_deg = reader.read_f32().map_err(err)?;
    out.rls_k_a_est = reader.read_f32().map_err(err)?;
    out.rls_a_rr_est = reader.read_f32().map_err(err)?;
    out.rls_k_v_est = reader.read_f32().map_err(err)?;
    out.r_pack_ohm = reader.read_f32().map_err(err)?;
    out.r_s_est_ohm = reader.read_f32().map_err(err)?;
    out.foc_duty_pred = reader.read_f32().map_err(err)?;
    Ok(out)
}

fn read_observer_and_config_status(
    reader: &mut LeReader<'_>,
    observer_valid: bool,
    err: impl Fn(CursorError) -> TrailTelemetryError + Copy,
) -> Result<
    (
        TrailObserverStatus,
        TrailConfigPersistStatus,
        TrailConfigSaveReadiness,
    ),
    TrailTelemetryError,
> {
    let status_byte = reader.read_u8().map_err(err)?;
    let observer_status = TrailObserverStatus::from_wire_id(status_byte)
        .ok_or(TrailTelemetryError::InvalidObserverStatus(status_byte))?;
    if observer_status.is_primed() != observer_valid {
        return Err(TrailTelemetryError::StatusMismatch {
            observer_valid,
            status: observer_status,
        });
    }
    let persist_byte = reader.read_u8().map_err(err)?;
    let config_persist_status = TrailConfigPersistStatus::from_wire_id(persist_byte).ok_or(
        TrailTelemetryError::InvalidConfigPersistStatus(persist_byte),
    )?;
    let readiness_byte = reader.read_u8().map_err(err)?;
    let config_save_readiness = TrailConfigSaveReadiness::from_wire_id(readiness_byte).ok_or(
        TrailTelemetryError::InvalidConfigSaveReadiness(readiness_byte),
    )?;
    let _reserved_status_pad = reader.read_u8().map_err(err)?;
    Ok((
        observer_status,
        config_persist_status,
        config_save_readiness,
    ))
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
    [
        FLOAT_OUT_BOY_PACKAGE_ID,
        DATA_RECORDER_REQUEST_COMMAND,
        1,
        DATA_RECORDER_PROFILE_SUBCOMMAND,
        profile.id(),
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
    let payload = parse_fixed_app_data_request::<3>(
        response,
        FLOAT_OUT_BOY_PACKAGE_ID,
        DATA_RECORDER_REQUEST_COMMAND,
    )
    .map_err(|error| match error {
        FixedAppDataRequestError::Length { actual } => {
            DataRecorderProfileError::InvalidLength { actual }
        }
        FixedAppDataRequestError::PackageId { .. } | FixedAppDataRequestError::Command { .. } => {
            DataRecorderProfileError::UnexpectedHeader
        }
    })?;
    let mut reader = LeReader::new(payload);
    let err = |_| DataRecorderProfileError::InvalidLength {
        actual: response.len(),
    };
    let kind = reader.read_u8().map_err(err)?;
    let subcommand = reader.read_u8().map_err(err)?;
    if kind != 1 || subcommand != DATA_RECORDER_PROFILE_SUBCOMMAND {
        return Err(DataRecorderProfileError::UnexpectedHeader);
    }
    let profile_byte = reader.read_u8().map_err(err)?;
    DataRecorderProfile::from_wire_id(profile_byte)
        .ok_or(DataRecorderProfileError::InvalidProfile(profile_byte))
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
    pub decimation: NonZeroU8,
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
        let out = out.get_mut(..Self::RESPONSE_BYTES)?;
        let mut writer = BeWriter::new(out);
        writer.write_u8(FLOAT_OUT_BOY_PACKAGE_ID).ok()?;
        writer.write_u8(DATA_RECORDER_HEADER_COMMAND).ok()?;
        writer.write_u32(self.sample_count).ok()?;
        writer.write_u8(TRAIL_TUNING_HEADER_PROFILE_TAG).ok()?;
        writer.write_u8(self.schema_version).ok()?;
        writer.write_u8(self.sample_size).ok()?;
        writer.write_u16(self.sample_rate_hz).ok()?;
        writer.write_u8(self.decimation.get()).ok()?;
        Some(writer.written())
    }

    /// Decode a `TrailTuning` `[101, 42, ...]` header response.
    ///
    /// # Errors
    ///
    /// Returns [`TrailTuningHeaderError`] on bad length, header tag, schema version, sample size, or zero decimation.
    pub fn decode_response(response: &[u8]) -> Result<Self, TrailTuningHeaderError> {
        let payload = parse_fixed_app_data_request::<{ Self::RESPONSE_BYTES - 2 }>(
            response,
            FLOAT_OUT_BOY_PACKAGE_ID,
            DATA_RECORDER_HEADER_COMMAND,
        )
        .map_err(|error| match error {
            FixedAppDataRequestError::Length { actual } => {
                TrailTuningHeaderError::InvalidLength { actual }
            }
            FixedAppDataRequestError::PackageId { .. }
            | FixedAppDataRequestError::Command { .. } => TrailTuningHeaderError::UnexpectedHeader,
        })?;

        let err = |_| TrailTuningHeaderError::InvalidLength {
            actual: response.len(),
        };
        let mut reader = BeReader::new(payload);
        let sample_count = reader.read_u32().map_err(err)?;
        let profile_tag = reader.read_u8().map_err(err)?;
        if profile_tag != TRAIL_TUNING_HEADER_PROFILE_TAG {
            return Err(TrailTuningHeaderError::UnexpectedHeader);
        }
        let schema_version = reader.read_u8().map_err(err)?;
        if u16::from(schema_version) != TRAIL_TELEMETRY_SCHEMA_VERSION {
            return Err(TrailTuningHeaderError::UnsupportedVersion(schema_version));
        }
        let sample_size = reader.read_u8().map_err(err)?;
        if usize::from(sample_size) != TRAIL_TUNING_SAMPLE_BYTES {
            let expected = u8::try_from(TRAIL_TUNING_SAMPLE_BYTES).unwrap_or(u8::MAX);
            return Err(TrailTuningHeaderError::InvalidSampleSize {
                expected,
                actual: sample_size,
            });
        }
        let sample_rate_hz = reader.read_u16().map_err(err)?;
        let decimation = NonZeroU8::new(reader.read_u8().map_err(err)?)
            .ok_or(TrailTuningHeaderError::InvalidDecimation)?;
        Ok(Self {
            sample_count,
            schema_version,
            sample_size,
            sample_rate_hz,
            decimation,
        })
    }
}

const FLAG_OBSERVER_VALID: u8 = 1 << 2;
const FLAG_RUNNING: u8 = 1 << 3;
/// Legacy v1 recordings emitted `0x10` when shadow evaluation was active; decode accepts it cleanly.
const FLAG_LEGACY_SHADOW_ENABLED: u8 = 1 << 4;
const VALID_SAMPLE_FLAGS_MASK: u8 =
    0x03 | FLAG_OBSERVER_VALID | FLAG_RUNNING | FLAG_LEGACY_SHADOW_ENABLED;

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
///
/// The `running` bit packed in the wire header byte mirrors
/// [`TrailGateMask::RUNNING`] in [`Self::gate_mask`],
/// enforced on both encode and decode via [`Self::running`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailTuningSampleV1 {
    /// VESC timestamp ticks at capture (`10 kHz` / `100 us` per tick).
    pub timestamp_ticks: u32,
    /// Active configured [`TrailMode`].
    pub mode: TrailMode,
    /// Observer primed/valid flag on sample capture.
    pub observer_valid: bool,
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
    /// Active commanded PID current in Amps (`0.02 A` resolution).
    pub i_cmd_active_a: f32,
}

impl TrailTuningSampleV1 {
    /// Fixed byte size per stored CCM sample (`31` bytes).
    pub const SAMPLE_BYTES: usize = TRAIL_TUNING_SAMPLE_BYTES;

    /// Balance loop engaged (`TrailGateMask::RUNNING`) on sample capture.
    #[must_use]
    pub const fn running(&self) -> bool {
        self.gate_mask.contains(TrailGateMask::RUNNING)
    }

    /// Construct a `TrailTuningSampleV1` view from `&TrailTelemetryV1`.
    #[must_use]
    pub const fn from_telemetry(timestamp_ticks: u32, telemetry: &TrailTelemetryV1) -> Self {
        Self {
            timestamp_ticks,
            mode: telemetry.mode,
            observer_valid: telemetry.observer_valid(),
            gate_mask: telemetry.gate_mask,
            limit_mask: telemetry.limit_mask,
            v_board_m_s: telemetry.v_board_m_s,
            i_q_meas_a: telemetry.i_q_meas_a,
            a_load_m_s2: telemetry.a_load_m_s2,
            s_v: telemetry.s_v,
            theta_load_active_deg: telemetry.theta_load_active_deg,
            setpoint_active_deg: telemetry.setpoint_active_deg,
            i_cmd_active_a: telemetry.i_cmd_active_a,
        }
    }

    /// Encode this sample into a fixed 31-byte big-endian CCM record.
    #[must_use]
    pub fn encode(&self) -> [u8; Self::SAMPLE_BYTES] {
        encode_trail_tuning_record_bytes(
            self.timestamp_ticks,
            self.mode,
            self.observer_valid,
            self.gate_mask,
            self.limit_mask,
            [
                (self.v_board_m_s, SCALE_VEL_CENTI_MPS),
                (self.i_q_meas_a, SCALE_CURRENT_TWENTIETH_A),
                (self.a_load_m_s2, SCALE_ACCEL_HALF_THOUSANDTH_MPS2),
                (self.s_v, SCALE_UNIT_MILLI),
                (self.theta_load_active_deg, SCALE_ANGLE_CENTI_DEG),
                (self.setpoint_active_deg, SCALE_ANGLE_CENTI_DEG),
                (0.0, SCALE_ANGLE_CENTI_DEG),
                (self.i_cmd_active_a, SCALE_CURRENT_TWENTIETH_A),
                (0.0, SCALE_CURRENT_TWENTIETH_A),
            ],
        )
    }

    /// Decode a 31-byte `TrailTuning` CCM record back into engineering units.
    ///
    /// # Errors
    ///
    /// Returns [`TrailTelemetryError`] if slice length != `31`, mode bits are reserved (`!= 2`),
    /// reserved flag bits are set, or header flag bits disagree with `gate_mask`.
    pub fn decode(raw: &[u8]) -> Result<Self, TrailTelemetryError> {
        let bytes: &[u8; Self::SAMPLE_BYTES] = raw
            .try_into()
            .map_err(|_| TrailTelemetryError::InvalidLength { actual: raw.len() })?;
        let err = cursor_to_telemetry_err(raw.len());
        let mut reader = BeReader::new(bytes);

        let timestamp_ticks = reader.read_u32().map_err(err)?;
        let flags = reader.read_u8().map_err(err)?;
        if flags & !VALID_SAMPLE_FLAGS_MASK != 0 {
            return Err(TrailTelemetryError::InvalidFlags(flags));
        }
        let mode_bits = flags & 0x03;
        let mode = TrailMode::from_wire_id(mode_bits)
            .ok_or(TrailTelemetryError::InvalidMode(mode_bits))?;
        let observer_valid = (flags & FLAG_OBSERVER_VALID) != 0;
        let flag_running = (flags & FLAG_RUNNING) != 0;

        let gate_mask = TrailGateMask::from_bits(reader.read_u32().map_err(err)?);
        if flag_running != gate_mask.contains(TrailGateMask::RUNNING) {
            return Err(TrailTelemetryError::InvalidFlags(flags));
        }
        let limit_mask = TrailLimitMask::from_bits(reader.read_u32().map_err(err)?);

        Ok(Self {
            timestamp_ticks,
            mode,
            observer_valid,
            gate_mask,
            limit_mask,
            v_board_m_s: dequantize_scaled_i16(
                reader.read_i16().map_err(err)?,
                SCALE_VEL_CENTI_MPS,
            ),
            i_q_meas_a: dequantize_scaled_i16(
                reader.read_i16().map_err(err)?,
                SCALE_CURRENT_TWENTIETH_A,
            ),
            a_load_m_s2: dequantize_scaled_i16(
                reader.read_i16().map_err(err)?,
                SCALE_ACCEL_HALF_THOUSANDTH_MPS2,
            ),
            s_v: dequantize_scaled_i16(reader.read_i16().map_err(err)?, SCALE_UNIT_MILLI),
            theta_load_active_deg: dequantize_scaled_i16(
                reader.read_i16().map_err(err)?,
                SCALE_ANGLE_CENTI_DEG,
            ),
            setpoint_active_deg: dequantize_scaled_i16(
                reader.read_i16().map_err(err)?,
                SCALE_ANGLE_CENTI_DEG,
            ),
            i_cmd_active_a: {
                let _reserved_setpoint_shadow = reader.read_i16().map_err(err)?;
                dequantize_scaled_i16(reader.read_i16().map_err(err)?, SCALE_CURRENT_TWENTIETH_A)
            },
        })
    }
}

fn encode_trail_tuning_record_bytes(
    timestamp_ticks: u32,
    mode: TrailMode,
    observer_valid: bool,
    gate_mask: TrailGateMask,
    limit_mask: TrailLimitMask,
    scaled_fields: [(f32, f32); 9],
) -> [u8; TRAIL_TUNING_SAMPLE_BYTES] {
    let mut out = [0_u8; TRAIL_TUNING_SAMPLE_BYTES];
    let mut writer = BeWriter::new(&mut out);
    let _ = writer.write_u32(timestamp_ticks);
    let mut flags = mode.id() & 0x03;
    if observer_valid {
        flags |= FLAG_OBSERVER_VALID;
    }
    if gate_mask.contains(TrailGateMask::RUNNING) {
        flags |= FLAG_RUNNING;
    }
    let _ = writer.write_u8(flags);
    let _ = writer.write_u32(gate_mask.bits());
    let _ = writer.write_u32(limit_mask.bits());
    for (value, scale) in scaled_fields {
        let _ = writer.write_i16(quantize_scaled_i16(value, scale));
    }
    out
}

/// Fast-loop control values sampled directly on the IMU tick for `TrailTuning` CCM capture.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailTuningFastFields {
    /// Active [`TrailMode`] latched for this IMU tick.
    pub mode: TrailMode,
    /// Active balance loop engagement flag (`TrailGateMask::RUNNING`).
    pub running: bool,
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
    let gate_mask = telemetry
        .gate_mask
        .with_set(TrailGateMask::RUNNING, fast.running);
    encode_trail_tuning_record_bytes(
        timestamp_ticks,
        fast.mode,
        telemetry.observer_valid(),
        gate_mask,
        telemetry.limit_mask,
        [
            (telemetry.v_board_m_s, SCALE_VEL_CENTI_MPS),
            (fast.i_q_meas_a, SCALE_CURRENT_TWENTIETH_A),
            (telemetry.a_load_m_s2, SCALE_ACCEL_HALF_THOUSANDTH_MPS2),
            (telemetry.s_v, SCALE_UNIT_MILLI),
            (telemetry.theta_load_active_deg, SCALE_ANGLE_CENTI_DEG),
            (fast.setpoint_active_deg, SCALE_ANGLE_CENTI_DEG),
            (0.0, SCALE_ANGLE_CENTI_DEG),
            (fast.i_cmd_active_a, SCALE_CURRENT_TWENTIETH_A),
            (0.0, SCALE_CURRENT_TWENTIETH_A),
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
            running: telemetry.gate_mask.contains(TrailGateMask::RUNNING),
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
    fn default_telemetry_round_trips_with_active_schema_version() {
        let default = TrailTelemetryV1::default();
        assert_eq!(default.schema_version, TRAIL_TELEMETRY_SCHEMA_VERSION);
        let wire = default.encode_response();
        assert_eq!(TrailTelemetryV1::decode_response(&wire), Ok(default));
    }

    #[test]
    fn strict_boolean_decoding_rejects_non_binary_wire_bytes() {
        let info = TrailSessionInfoV1::from_resolved_config(
            &TrailConfigV1::DEFAULT,
            WheelRadius::DEFAULT,
            TorqueConstant::DEFAULT,
        );
        let mut info_wire = info.encode_response();
        info_wire[5] = 2;
        assert_eq!(
            TrailSessionInfoV1::decode_response(&info_wire),
            Err(TrailTelemetryError::InvalidBool(2))
        );

        let mut tel_wire = TrailTelemetryV1::default().encode_response();
        tel_wire[25] = 7;
        assert_eq!(
            TrailTelemetryV1::decode_response(&tel_wire),
            Err(TrailTelemetryError::InvalidBool(7))
        );

        let mut bad_status_wire = TrailTelemetryV1::default().encode_response();
        bad_status_wire[80] = 99;
        assert_eq!(
            TrailTelemetryV1::decode_response(&bad_status_wire),
            Err(TrailTelemetryError::InvalidObserverStatus(99))
        );

        let mut bad_persist_wire = TrailTelemetryV1::default().encode_response();
        bad_persist_wire[81] = 77;
        assert_eq!(
            TrailTelemetryV1::decode_response(&bad_persist_wire),
            Err(TrailTelemetryError::InvalidConfigPersistStatus(77))
        );

        let mut bad_readiness_wire = TrailTelemetryV1::default().encode_response();
        bad_readiness_wire[82] = 55;
        assert_eq!(
            TrailTelemetryV1::decode_response(&bad_readiness_wire),
            Err(TrailTelemetryError::InvalidConfigSaveReadiness(55))
        );

        let mut mismatch_wire = TrailTelemetryV1::default().encode_response();
        mismatch_wire[25] = 1;
        assert_eq!(
            TrailTelemetryV1::decode_response(&mismatch_wire),
            Err(TrailTelemetryError::StatusMismatch {
                observer_valid: true,
                status: TrailObserverStatus::StandbyReady,
            })
        );
    }

    #[test]
    fn observer_status_wire_ids_are_contiguous_and_primed_only_on_active() {
        for (idx, status) in TrailObserverStatus::ALL.into_iter().enumerate() {
            assert_eq!(usize::from(status.id()), idx);
            assert_eq!(TrailObserverStatus::from_wire_id(status.id()), Some(status));
            assert!(!status.label().is_empty());
            assert_eq!(
                status.is_primed(),
                status == TrailObserverStatus::PrimedActive
            );
        }
        for (idx, status) in TrailConfigPersistStatus::ALL.into_iter().enumerate() {
            assert_eq!(usize::from(status.id()), idx);
            assert_eq!(
                TrailConfigPersistStatus::from_wire_id(status.id()),
                Some(status)
            );
            assert!(!status.label().is_empty());
        }
        for (idx, readiness) in TrailConfigSaveReadiness::ALL.into_iter().enumerate() {
            assert_eq!(usize::from(readiness.id()), idx);
            assert_eq!(
                TrailConfigSaveReadiness::from_wire_id(readiness.id()),
                Some(readiness)
            );
            assert!(!readiness.label().is_empty());
            assert_eq!(
                readiness.is_parked(),
                readiness == TrailConfigSaveReadiness::ParkedReady
            );
        }
    }

    #[test]
    fn trail_bitmask_methods_and_associated_constants_work_in_const() {
        const MASK: TrailGateMask = TrailGateMask::MODE_ENABLED
            .with(TrailGateMask::RUNNING)
            .with_set(TrailGateMask::TRAIL_FEEL_ACTIVE, true)
            .without(TrailGateMask::RUNNING);
        assert!(MASK.contains(TrailGateMask::MODE_ENABLED));
        assert!(MASK.contains(TrailGateMask::TRAIL_FEEL_ACTIVE));
        assert!(!MASK.contains(TrailGateMask::RUNNING));
        assert!(!TrailGateMask::ALL.is_empty());
        assert!(TrailGateMask::ALL.is_all());
    }

    #[test]
    fn session_info_round_trips_exact_fields_and_crc() {
        let cfg = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            calibration_id: 77,
            wheel_radius_m: 0.135,
            mass_kg: 90.0,
            torque_constant_nm_per_a: 0.45,
            observer_tau_s: 0.11,
            load_gain_up_deg_per_m_s2: 1.2,
            theta_load_max_up_deg: 4.0,
            ..TrailConfigV1::DEFAULT
        };
        let radius = cfg.wheel_radius_override().expect("explicit wheel radius");
        let torque_constant = cfg
            .torque_constant_override()
            .expect("explicit torque constant");
        let info = TrailSessionInfoV1::from_resolved_config(&cfg, radius, torque_constant);
        let wire = info.encode_response();
        assert_eq!(wire.len(), TrailSessionInfoV1::RESPONSE_BYTES);
        assert_eq!(TrailSessionInfoV1::decode_response(&wire), Ok(info));

        let mut modified = cfg;
        modified.theta_brake_max_deg += 0.5;
        let modified_info =
            TrailSessionInfoV1::from_resolved_config(&modified, radius, torque_constant);
        assert_ne!(modified_info.config_crc32, info.config_crc32);
        assert_ne!(info.config_crc32, ConfigCrc32::from_raw(0x2144_DF1C));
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
            mode: TrailMode::TrailFeel,
            observer_status: TrailObserverStatus::PrimedActive,
            config_persist_status: TrailConfigPersistStatus::UnsavedInRam,
            config_save_readiness: TrailConfigSaveReadiness::ParkedReady,
            ride_state_raw: 0x0312,
            gate_mask: TrailGateMask::from_bits(0x8000_009F),
            limit_mask: TrailLimitMask::from_bits(0x8000_0101),
            latched_gate_mask: TrailGateMask::from_bits(0x8000_02BF),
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
            setpoint_active_deg: 1.45,
            i_cmd_active_a: 29.0,
            a_load_min_m_s2: -0.4,
            a_load_max_m_s2: 2.3,
            i_q_meas_min_a: -5.0,
            i_q_meas_max_a: 35.0,
            theta_load_peak_abs_deg: 2.1,
            experiments_valid_mask: TrailExperimentsMask::HIGH_BIT_DIAG
                | TrailExperimentsMask::IMU_VALID
                | TrailExperimentsMask::RLS_VALID,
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
            learned_mass_kg: 84.5,
        };
        let wire = sample.encode_response();
        assert_eq!(wire.len(), TrailTelemetryV1::RESPONSE_BYTES);
        assert_eq!(wire[25], 1);
        assert_eq!(wire[80], TrailObserverStatus::PrimedActive.id());
        assert_eq!(wire[81], TrailConfigPersistStatus::UnsavedInRam.id());
        assert_eq!(wire[82], TrailConfigSaveReadiness::ParkedReady.id());
        assert_eq!(wire[83], 0);
        let decoded = TrailTelemetryV1::decode_response(&wire).expect("valid telemetry");
        assert_eq!(decoded, sample);
        assert_eq!(decoded.gate_mask, TrailGateMask::from_bits(0x8000_009F));
        assert_eq!(decoded.limit_mask, TrailLimitMask::from_bits(0x8000_0101));
        assert_eq!(
            decoded.latched_gate_mask,
            TrailGateMask::from_bits(0x8000_02BF)
        );
        assert_eq!(
            decoded.latched_limit_mask,
            TrailLimitMask::from_bits(0x8000_03FF)
        );
        assert_eq!(
            decoded.experiments_valid_mask,
            TrailExperimentsMask::HIGH_BIT_DIAG
                | TrailExperimentsMask::IMU_VALID
                | TrailExperimentsMask::RLS_VALID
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
            decimation: NonZeroU8::new(2).expect("non-zero"),
        };
        let encoded = hdr.encode_response();
        assert_eq!(encoded.len(), TrailTuningHeaderV1::RESPONSE_BYTES);
        assert_eq!(TrailTuningHeaderV1::decode_response(&encoded), Ok(hdr));

        // Zero decimation on the wire is rejected.
        let mut zero_dec = encoded;
        zero_dec[11] = 0;
        assert_eq!(
            TrailTuningHeaderV1::decode_response(&zero_dec),
            Err(TrailTuningHeaderError::InvalidDecimation)
        );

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
            DataRecorderProfile::try_from(7).map_err(vesc_protocol::UnknownWireId::get),
            Err(7)
        );
    }

    #[test]
    fn trail_tuning_sample_round_trips_and_enforces_flag_mask_consistency() {
        let telemetry = TrailTelemetryV1 {
            mode: TrailMode::TrailFeel,
            observer_status: TrailObserverStatus::PrimedActive,
            config_persist_status: TrailConfigPersistStatus::UnsavedInRam,
            config_save_readiness: TrailConfigSaveReadiness::ParkedReady,
            gate_mask: TrailGateMask::from_bits(0x8000_00AF),
            limit_mask: TrailLimitMask::from_bits(0x8000_0305),
            v_board_m_s: -6.42,
            i_q_meas_a: 34.84,
            a_load_m_s2: 2.416,
            s_v: 0.987,
            theta_load_active_deg: -2.75,
            setpoint_active_deg: -2.25,
            i_cmd_active_a: 29.50,
            ..TrailTelemetryV1::default()
        };
        let bytes = encode_trail_tuning_sample_from_telemetry(0x0102_0304, &telemetry);
        assert_eq!(bytes.len(), 31);
        let decoded = TrailTuningSampleV1::decode(&bytes).expect("valid trail tuning sample");
        assert_eq!(decoded.timestamp_ticks, 0x0102_0304);
        assert_eq!(decoded.mode, TrailMode::TrailFeel);
        assert!(decoded.observer_valid);
        assert!(decoded.running());
        assert_eq!(decoded.gate_mask, TrailGateMask::from_bits(0x8000_00AF));
        assert_eq!(decoded.limit_mask, TrailLimitMask::from_bits(0x8000_0305));
        assert!((decoded.v_board_m_s - (-6.42)).abs() <= 0.01);
        assert!((decoded.i_q_meas_a - 34.84).abs() <= 0.02);
        assert!((decoded.a_load_m_s2 - 2.416).abs() <= 0.002);
        assert!((decoded.s_v - 0.987).abs() <= 0.001);
        assert!((decoded.theta_load_active_deg - (-2.75)).abs() <= 0.01);
        assert!((decoded.setpoint_active_deg - (-2.25)).abs() <= 0.01);
        assert!((decoded.i_cmd_active_a - 29.50).abs() <= 0.02);

        // Flag/mask disagreement is rejected.
        let mut mismatched_flags = bytes;
        mismatched_flags[4] &= !FLAG_RUNNING;
        assert_eq!(
            TrailTuningSampleV1::decode(&mismatched_flags),
            Err(TrailTelemetryError::InvalidFlags(mismatched_flags[4]))
        );

        // Legacy v1 recordings with retired shadow bit (0x10) still decode cleanly,
        // while newly encoded samples keep 0x10 clear.
        assert_eq!(bytes[4] & FLAG_LEGACY_SHADOW_ENABLED, 0);
        let mut legacy_shadow_flags = bytes;
        legacy_shadow_flags[4] |= FLAG_LEGACY_SHADOW_ENABLED;
        let decoded_legacy =
            TrailTuningSampleV1::decode(&legacy_shadow_flags).expect("legacy 0x10 flag decodes");
        assert_eq!(decoded_legacy.mode, TrailMode::TrailFeel);
        assert!(decoded_legacy.observer_valid);
        assert!(decoded_legacy.running());

        // Reserved flag bits are rejected.
        let mut reserved_flags = bytes;
        reserved_flags[4] |= 0x20;
        assert_eq!(
            TrailTuningSampleV1::decode(&reserved_flags),
            Err(TrailTelemetryError::InvalidFlags(reserved_flags[4]))
        );

        // Non-finite floats saturate deterministically to zero instead of garbage.
        let non_finite = TrailTuningSampleV1 {
            v_board_m_s: f32::NAN,
            a_load_m_s2: f32::INFINITY,
            i_cmd_active_a: f32::NEG_INFINITY,
            ..TrailTuningSampleV1::default()
        };
        let dec_nf = TrailTuningSampleV1::decode(&non_finite.encode()).expect("valid");
        assert_eq!(dec_nf.v_board_m_s.to_bits(), 0);
        assert_eq!(dec_nf.a_load_m_s2.to_bits(), 0);
        assert_eq!(dec_nf.i_cmd_active_a.to_bits(), 0);
    }
}
