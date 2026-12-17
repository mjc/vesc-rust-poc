//! Typed `no_std` general VESC framing and wire-cursor primitives for host tools and packages.
//!
//! Device builds must stay `no_std` and must not link `alloc` or `std`.
//!
//! This crate owns general VESC framing (`app_data`), checked endian slice
//! cursors (`LeReader`, `BeReader`, `LeWriter`, `BeWriter`), VESC buffer
//! primitive encodings, and the [`wire_enum!`] macro. Domain-specific package
//! protocols belong in their own crates (such as `float-out-boy-protocol`), and
//! example smoke-test protocols are gated behind opt-in Cargo features.

#![no_std]
#![deny(warnings, clippy::pedantic)]
#![forbid(unused_extern_crates)]
// Embedded package code has no unwinder or operator console. Reject explicit
// crash paths in production while still allowing ordinary assertions in tests.
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

#[cfg(test)]
extern crate std;

/// Fixed-shape VESC app-data request and header parsing.
pub mod app_data;
/// Versioned VESC firmware `app_configuration` interchange schemas and persistence-proof types.
pub mod appconf;
/// Restrained FOC-audio smoke-test wire helpers (opt-in feature `audio-smoke`).
#[cfg(feature = "audio-smoke")]
pub mod audio_smoke;
/// BLE loopback wire-format helpers and response handling (opt-in feature `ble-loopback`).
#[cfg(feature = "ble-loopback")]
pub mod ble_loopback;
/// VESC firmware buffer-compatible primitive encoders and checked slice cursors.
pub mod buffer;
/// VESC CAN-target forwarding (`COMM_FORWARD_CAN`) and local bus discovery (`COMM_PING_CAN`).
pub mod can;
/// No-actuation control-loop probe and package wire helpers (opt-in feature `control-loop`).
#[cfg(feature = "control-loop")]
pub mod control_loop;
mod declaration_macros;
mod wire_support;

pub use buffer::{BeReader, BeWriter, CursorError, LeReader, LeWriter, ReadBoolError};
/// Derive fixed-layout wire encoding and decoding without linking firmware crates.
///
/// ```
/// use vesc_protocol::{VescMessage, wire_enum};
///
/// wire_enum! {
///     pub enum Mode {
///         Idle = 0,
///         Active = 1,
///     }
/// }
///
/// #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
/// #[vesc_message(id = 0x2a, endian = "be")]
/// struct Status {
///     #[vesc_message(wire = u8)]
///     mode: Mode,
///     #[vesc_message(scale = 10.0, wire = i16)]
///     voltage: f32,
///     #[vesc_message(float32_auto)]
///     current: f32,
/// }
///
/// let msg = Status {
///     mode: Mode::Active,
///     voltage: 50.4,
///     current: 12.5,
/// };
/// let bytes = msg.to_wire_bytes();
/// assert_eq!(bytes.len(), Status::WIRE_LEN);
/// assert_eq!(Status::decode(&bytes), Some(msg));
/// assert_eq!(Status::decode(&[0x2a, 99, 0, 0, 0, 0, 0, 0]), None);
/// ```
#[cfg(feature = "derive")]
pub use vescpkg_derive::VescProtocolMessage as VescMessage;
pub use wire_support::CustomConfigScaledValue;

/// Hidden runtime helpers called by `#[derive(vesc_protocol::VescMessage)]`.
#[doc(hidden)]
pub mod __wire_support {
    pub use crate::buffer::{float32_auto_bits, saturating_round_f32_to_i16};
    pub use crate::wire_support::{
        IntoOption, decode_float32_auto, i32_to_f32, into_option, saturating_round_f32_to_i8,
        saturating_round_f32_to_i32, saturating_round_f32_to_u8, saturating_round_f32_to_u16,
        saturating_round_f32_to_u32, u32_to_f32,
    };
}

/// Error returned when a wire byte does not match a known [`wire_enum!`] variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct UnknownWireId(u8);

impl UnknownWireId {
    /// Construct an unknown-wire-ID error from the rejected byte.
    #[must_use]
    pub const fn new(id: u8) -> Self {
        Self(id)
    }

    /// Return the rejected wire byte.
    #[must_use]
    pub const fn get(self) -> u8 {
        self.0
    }
}

impl From<UnknownWireId> for u8 {
    #[inline]
    fn from(error: UnknownWireId) -> Self {
        error.0
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for UnknownWireId {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "unknown wire ID: {}", self.0)
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for UnknownWireId {}

/// Version tag carried by the shared loopback wire frame.
///
/// Keep this in sync with the device-side and host-side loopback handlers.
#[cfg(feature = "ble-loopback")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WireVersion(u8);

#[cfg(feature = "ble-loopback")]
impl WireVersion {
    /// Current loopback wire protocol version.
    pub const CURRENT: Self = Self(1);

    /// Create a version tag from its wire value.
    #[must_use]
    pub const fn new(value: u8) -> Self {
        Self(value)
    }

    /// Explicitly extract the primitive wire value.
    #[must_use]
    pub const fn get(self) -> u8 {
        self.0
    }
}

#[cfg(feature = "ble-loopback")]
impl From<WireVersion> for u8 {
    fn from(version: WireVersion) -> Self {
        version.get()
    }
}

/// Error returned when a loopback wire command code is not recognized.
#[cfg(feature = "ble-loopback")]
pub type InvalidWireCommand = UnknownWireId;

#[cfg(feature = "ble-loopback")]
wire_enum! {
    /// Command codes understood by the shared loopback wire protocol.
    pub enum WireCommand {
        /// Request a no-op round trip.
        Ping = 1,
        /// Echo the payload bytes back to the caller.
        Echo = 2,
        /// Return status data for the current loopback endpoint.
        Status = 3,
        /// Tear down the loopback session.
        Teardown = 4,
    }
}

/// A borrowed loopback frame with a version, command, and payload slice.
#[cfg(feature = "ble-loopback")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame<'a> {
    /// Wire protocol version for this frame.
    version: WireVersion,
    /// Command carried by this frame.
    command: WireCommand,
    /// Borrowed payload bytes.
    payload: &'a [u8],
}

#[cfg(feature = "ble-loopback")]
impl<'a> Frame<'a> {
    /// Construct a frame from its parts.
    #[must_use]
    pub const fn new(version: WireVersion, command: WireCommand, payload: &'a [u8]) -> Self {
        Self {
            version,
            command,
            payload,
        }
    }

    /// Return the frame version.
    #[must_use]
    pub const fn version(&self) -> WireVersion {
        self.version
    }

    /// Return the frame command.
    #[must_use]
    pub const fn command(&self) -> WireCommand {
        self.command
    }

    /// Return the borrowed payload bytes.
    #[must_use]
    pub const fn payload(&self) -> &'a [u8] {
        self.payload
    }
}

#[cfg(all(test, feature = "ble-loopback"))]
mod tests {
    use super::{Frame, WireCommand, WireVersion};

    #[test]
    fn exposes_a_stable_current_version() {
        assert_eq!(WireVersion::CURRENT.get(), 1);
        assert_eq!(u8::from(WireVersion::CURRENT), 1);
    }

    #[test]
    fn maps_command_codes_round_trip() {
        assert_eq!(u8::from(WireCommand::Ping), 1);
        assert_eq!(WireCommand::from_wire_id(4), Some(WireCommand::Teardown));
        assert_eq!(WireCommand::try_from(4), Ok(WireCommand::Teardown));
        assert_eq!(
            WireCommand::try_from(99).map_err(super::InvalidWireCommand::get),
            Err(99)
        );
    }

    #[test]
    fn carries_payload_by_slice() {
        let payload = [1_u8, 2, 3];
        let frame = Frame::new(WireVersion::CURRENT, WireCommand::Echo, &payload);

        assert_eq!(frame.version(), WireVersion::CURRENT);
        assert_eq!(frame.command(), WireCommand::Echo);
        assert_eq!(frame.payload(), &payload);
    }
}
