#![no_std]
#![deny(warnings, clippy::pedantic)]
#![forbid(unsafe_code)]
#![forbid(unused_extern_crates)]
#![cfg_attr(
    not(test),
    deny(
        clippy::panic,
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::indexing_slicing
    )
)]

//! Shared, transport-independent Keel v2 wire contract.
//!
//! This crate owns packet layout and boundary parsing only. Firmware lifecycle,
//! authorization, and controller state remain in the device package.

mod wire_types;

/// Inclusive validity window of a status challenge, in 100 µs system ticks.
pub const CHALLENGE_MAX_AGE_TICKS: u32 = 7_500;

/// Trace action 14 marker for the 6 A brake request in force. It is not a pitch target.
pub const TRACE_BRAKE_6A: i16 = i16::MIN + 1;
/// Trace action 14 marker for parked zero duty. It is not a pitch target.
pub const TRACE_PARK_ZERO_DUTY: i16 = i16::MIN + 2;

pub use wire_types::{
    ActionRequest, ArmCommand, ConfigReply, ConfigWritePayload, DiagnosticsReply, KeelRequest,
    PersistenceReply, StatusReply, StatusRequest, TimingReply, TracePageHeader, TraceResumeReply,
    TraceResumeRequest, TraceRow, TraceSummaryReply, TraceTargetsHeader, TraceTargetsReply,
};

vesc_protocol::wire_enum! {
    /// Stable trace stop cause. Codes 0 through 31 retain the legacy status/stage space.
    pub enum StopReason {
        /// No stopped stage or stop request.
        None = 0,
        /// Legacy timing stop stage.
        Timing = 5,
        /// Legacy sensor stop stage.
        Sensor = 6,
        /// A legacy limit stop without a specific cause.
        LimitsUnspecified = 7,
        /// Legacy contact stop stage.
        Contact = 8,
        /// Legacy attitude stop stage.
        Attitude = 9,
        /// Legacy speed stop stage.
        Speed = 10,
        /// Legacy output failure stage.
        OutputFailed = 11,
        /// Invalid measurement or configuration.
        Invalid = 32,
        /// Firmware reported a fault.
        Firmware = 33,
        /// Firmware output is disabled.
        OutputDisabled = 34,
        /// Firmware calibration is incomplete.
        Calibration = 35,
        /// IMU is still initializing.
        ImuInitializing = 36,
        /// Acceleration is outside the supported traction window.
        Traction = 37,
        /// Bus voltage is below the operating window.
        UnderVoltage = 38,
        /// Bus voltage is above the operating window.
        OverVoltage = 39,
        /// Motor temperature is outside the operating window.
        MotorTemperature = 40,
        /// Power stage temperature is outside the operating window.
        FetTemperature = 41,
        /// Supply model could not establish current bounds.
        Supply = 42,
        /// Duty cutoff with all other interlocks satisfied.
        Duty = 43,
        /// Unloaded rolling state.
        Unloaded = 44,
        /// No usable current bounds.
        Bounds = 45,
        /// Requested current exceeds authorized bounds.
        RequestedCurrent = 46,
        /// Handtest current exceeds its authorized bounds.
        HandtestCurrent = 47,
        /// Braking authority is insufficient.
        BrakeAuthority = 48,
        /// Battery management system vetoed output.
        Bms = 49,
    }
}

#[cfg(not(target_os = "none"))]
impl StopReason {
    /// Return the stable lowercase name used in host trace output.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Timing => "timing",
            Self::Sensor => "sensor",
            Self::LimitsUnspecified => "limits_unspecified",
            Self::Contact => "contact",
            Self::Attitude => "attitude",
            Self::Speed => "speed",
            Self::OutputFailed => "output_failed",
            Self::Invalid => "invalid",
            Self::Firmware => "firmware",
            Self::OutputDisabled => "output_disabled",
            Self::Calibration => "calibration",
            Self::ImuInitializing => "imu_initializing",
            Self::Traction => "traction",
            Self::UnderVoltage => "under_voltage",
            Self::OverVoltage => "over_voltage",
            Self::MotorTemperature => "motor_temperature",
            Self::FetTemperature => "fet_temperature",
            Self::Supply => "supply",
            Self::Duty => "duty",
            Self::Unloaded => "unloaded",
            Self::Bounds => "bounds",
            Self::RequestedCurrent => "requested_current",
            Self::HandtestCurrent => "handtest_current",
            Self::BrakeAuthority => "brake_authority",
            Self::Bms => "bms",
        }
    }
}

vesc_protocol::wire_enum! {
    /// Valid equilibrium algorithm identifiers carried by Keel's config command.
    pub enum EquilibriumMode {
        /// Physics-based sustaining torque estimate.
        Physical = 0,
        /// Integral-load equilibrium estimate.
        Integral = 1,
    }
}

impl EquilibriumMode {
    /// Stable wire identifier.
    #[must_use]
    pub const fn wire_code(self) -> u8 {
        match self {
            Self::Physical => 0,
            Self::Integral => 1,
        }
    }
}

vesc_protocol::wire_enum! {
    /// Persistence lifecycle state reported by `KEEL\x02\x0d` and terminal status.
    pub enum PersistenceState {
        /// Active RAM configuration matches the latest confirmed EEPROM image.
        Saved = 0,
        /// Configuration edit accepted in RAM and queued for EEPROM persistence.
        Pending = 1,
        /// Background worker is currently writing an EEPROM image.
        Writing = 2,
        /// Newer RAM edit is queued while an older revision is being written.
        WritingWithPending = 3,
        /// Most recent EEPROM write attempt failed.
        Failed = 4,
        /// Active RAM configuration has no confirmed persisted EEPROM image.
        Unsaved = 5,
    }
}

// Bare-metal packages cannot relocate the string table in a flat image.
#[cfg(not(target_os = "none"))]
impl PersistenceState {
    /// Return the stable lowercase label used in host CLI output.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Saved => "saved",
            Self::Pending => "pending",
            Self::Writing => "writing",
            Self::WritingWithPending => "writing-with-pending",
            Self::Failed => "failed",
            Self::Unsaved => "unsaved",
        }
    }
}

/// Arm intent encoded by app-data action 4 or 9.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArmMode {
    /// Refloat-compatible limited-current handtest.
    Handtest,
    /// Normal ride mode.
    Ride,
}

/// Trace summary, page, or resume request in the v2 app-data protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TraceRequest {
    /// Read the current frozen or capturing trace summary.
    Summary,
    /// Read up to two rows at the requested offset.
    Page {
        /// Trace snapshot identifier.
        id: u32,
        /// First row offset.
        offset: u16,
    },
    /// Resume capture after acknowledging the matching frozen trace.
    Resume {
        /// Frozen trace snapshot identifier to acknowledge.
        id: u32,
    },
    /// Read target values from a frozen trace.
    Targets {
        /// Frozen snapshot identifier.
        id: u32,
        /// First requested row.
        offset: u16,
    },
}

/// A fully parsed Keel v2 app-data request.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Request {
    /// Read status and issue a challenge while disarmed.
    Status,
    /// Stop the active session.
    Stop,
    /// Read timing diagnostics.
    Timing,
    /// Read, page, or resume trace capture.
    Trace(TraceRequest),
    /// Read active configuration.
    ConfigRead,
    /// Read configuration persistence state.
    Persistence,
    /// Apply a validated configuration edit.
    ConfigWrite {
        /// Requested equilibrium policy.
        mode: EquilibriumMode,
        /// Validated little-endian configuration payload.
        payload: ConfigWritePayload,
    },
    /// Read extended diagnostics.
    Diagnostics,
    /// Request an armed mode with a challenge token.
    Arm {
        /// Requested arm mode.
        mode: ArmMode,
        /// Disarmed status challenge token.
        token: u32,
    },
}

/// Why a Keel request could not be parsed from its exact v2 packet shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecodeError {
    /// Packet does not begin with `KEEL\x02`.
    Prefix,
    /// Opcode or payload length is not part of the v2 contract.
    Shape,
    /// Config action contains an unknown equilibrium mode.
    EquilibriumMode,
    /// Reserved config bytes must be zero.
    Reserved,
}

impl core::fmt::Display for DecodeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Prefix => "invalid Keel protocol prefix",
            Self::Shape => "invalid Keel request shape",
            Self::EquilibriumMode => "unknown equilibrium mode",
            Self::Reserved => "reserved config bytes must be zero",
        })
    }
}

impl core::error::Error for DecodeError {}

impl Request {
    /// Parse and validate one complete `KEEL\x02` packet.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError`] when the prefix, opcode shape, equilibrium mode,
    /// or reserved config bytes do not match the Keel v2 protocol.
    pub fn parse(packet: &[u8]) -> Result<Self, DecodeError> {
        let action = packet
            .strip_prefix(b"KEEL\x02")
            .ok_or(DecodeError::Prefix)?;
        match action {
            [0] => Ok(Self::Status),
            [3] => Ok(Self::Stop),
            [4, t0, t1, t2, t3] => Ok(Self::Arm {
                mode: ArmMode::Handtest,
                token: u32::from_le_bytes([*t0, *t1, *t2, *t3]),
            }),
            [5] => Ok(Self::Timing),
            [6] => Ok(Self::Trace(TraceRequest::Summary)),
            [7, id0, id1, id2, id3, off0, off1] => Ok(Self::Trace(TraceRequest::Page {
                id: u32::from_le_bytes([*id0, *id1, *id2, *id3]),
                offset: u16::from_le_bytes([*off0, *off1]),
            })),
            [8, id0, id1, id2, id3] => Ok(Self::Trace(TraceRequest::Resume {
                id: u32::from_le_bytes([*id0, *id1, *id2, *id3]),
            })),
            [14, id0, id1, id2, id3, off0, off1] => Ok(Self::Trace(TraceRequest::Targets {
                id: u32::from_le_bytes([*id0, *id1, *id2, *id3]),
                offset: u16::from_le_bytes([*off0, *off1]),
            })),
            [9, t0, t1, t2, t3] => Ok(Self::Arm {
                mode: ArmMode::Ride,
                token: u32::from_le_bytes([*t0, *t1, *t2, *t3]),
            }),
            [10] => Ok(Self::ConfigRead),
            [11, mode, payload @ ..] if payload.len() == ConfigWritePayload::WIRE_LEN => {
                let mode =
                    EquilibriumMode::from_wire_id(*mode).ok_or(DecodeError::EquilibriumMode)?;
                let payload = ConfigWritePayload::decode_validated(payload)?;
                Ok(Self::ConfigWrite { mode, payload })
            }
            [12] => Ok(Self::Diagnostics),
            [13] => Ok(Self::Persistence),
            _ => Err(DecodeError::Shape),
        }
    }
}

#[cfg(test)]
mod tests;
