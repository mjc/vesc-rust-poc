#![no_std]
#![forbid(unsafe_code)]

//! Shared, transport-independent Keel v2 wire contract.
//!
//! This crate owns packet layout and boundary parsing only. Firmware lifecycle,
//! authorization, and controller state remain in the device package.

mod wire_types;

/// Inclusive validity window of a status challenge, in 100 µs system ticks.
pub const CHALLENGE_MAX_AGE_TICKS: u32 = 7_500;

pub use wire_types::{
    ArmCommand, ConfigReply, ConfigWritePayload, DiagnosticsReply, KeelRequest, PersistenceReply,
    StatusReply, StatusRequest, TimingReply, TracePageHeader, TraceRow, TraceSummaryReply,
};

vesc_protocol::wire_enum! {
    /// Valid equilibrium algorithm identifiers carried by Keel's config command.
    pub enum EquilibriumMode {
        /// Physics-based sustaining torque estimate.
        Physical = 0,
        /// Integral-load equilibrium estimate.
        Integral = 1,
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
}

/// A fully parsed Keel v2 app-data request.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Request<'a> {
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
        /// Little-endian configuration payload.
        payload: &'a [u8],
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

impl<'a> Request<'a> {
    /// Parse and validate one complete `KEEL\x02` packet.
    ///
    /// # Errors
    ///
    /// Returns [`DecodeError`] when the prefix, opcode shape, equilibrium mode,
    /// or reserved config bytes do not match the Keel v2 protocol.
    pub fn parse(packet: &'a [u8]) -> Result<Self, DecodeError> {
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
            [9, t0, t1, t2, t3] => Ok(Self::Arm {
                mode: ArmMode::Ride,
                token: u32::from_le_bytes([*t0, *t1, *t2, *t3]),
            }),
            [10] => Ok(Self::ConfigRead),
            [11, mode, payload @ ..] if payload.len() == ConfigWritePayload::WIRE_LEN => {
                let mode =
                    EquilibriumMode::from_wire_id(*mode).ok_or(DecodeError::EquilibriumMode)?;
                if payload[0] != 0 || payload[47..49] != [0; 2] {
                    return Err(DecodeError::Reserved);
                }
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
