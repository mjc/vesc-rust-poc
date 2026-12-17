//! CAN forwarding and discovery through a directly connected VESC.
//!
//! Only outgoing requests carry a forwarding header. Decode a forwarded reply
//! with the inner command's response decoder. Send discovery requests directly
//! to the bridge with [`crate::can::encode_ping_can_request`].
//!
//! Enable the `fmt` feature for display formatting and `core::error::Error`.

use core::str::FromStr;

#[cfg(any(test, feature = "fmt"))]
use core::fmt;

/// Command that asks the bridge to forward a packet to a CAN node.
pub const COMM_FORWARD_CAN: u8 = 34;
/// Command that asks the bridge to discover responding CAN nodes.
pub const COMM_PING_CAN: u8 = 62;
/// Maximum number of bytes in the CAN reassembly buffer.
pub const CAN_RX_BUFFER_MAX_LEN: usize = 512;
/// Number of bytes occupied by the forwarding command and target ID.
pub const CAN_FORWARD_HEADER_LEN: usize = 2;
/// Maximum forwarded packet size, including the inner command byte.
pub const CAN_FORWARD_MAX_INNER_LEN: usize = CAN_RX_BUFFER_MAX_LEN - CAN_FORWARD_HEADER_LEN;

/// A unicast CAN node ID in `0..=254`. Text input accepts decimal digits only.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct CanNodeId(u8);

impl CanNodeId {
    /// Lowest unicast node ID.
    pub const MIN: Self = Self(0);
    /// Highest unicast node ID.
    pub const MAX: Self = Self(254);

    /// Validate a wire ID for unicast routing.
    ///
    /// # Errors
    ///
    /// Returns [`CanNodeIdError::Reserved`] for the broadcast value 255.
    pub const fn try_new(value: u8) -> Result<Self, CanNodeIdError> {
        if value == u8::MAX {
            Err(CanNodeIdError::Reserved)
        } else {
            Ok(Self(value))
        }
    }

    /// Return the wire byte for this node.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self.0
    }
}

impl TryFrom<u8> for CanNodeId {
    type Error = CanNodeIdError;

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        Self::try_new(value)
    }
}

impl From<CanNodeId> for u8 {
    fn from(id: CanNodeId) -> Self {
        id.as_u8()
    }
}

impl FromStr for CanNodeId {
    type Err = CanNodeIdError;

    fn from_str(text: &str) -> Result<Self, Self::Err> {
        if !text.as_bytes().iter().all(u8::is_ascii_digit) {
            return Err(CanNodeIdError::InvalidDecimal);
        }
        Self::try_new(text.parse().map_err(|_| CanNodeIdError::InvalidDecimal)?)
    }
}

#[cfg(any(test, feature = "fmt"))]
impl fmt::Display for CanNodeId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(&self.0, f)
    }
}

/// Reason a wire byte or decimal string cannot identify a unicast node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CanNodeIdError {
    /// Value 255 is reserved for broadcast.
    Reserved,
    /// Input was empty, contained a non-digit, or exceeded one byte.
    InvalidDecimal,
}

#[cfg(any(test, feature = "fmt"))]
impl fmt::Display for CanNodeIdError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Reserved => "CAN node ID 255 is reserved for broadcast",
            Self::InvalidDecimal => "expected a decimal CAN node ID from 0 to 254",
        })
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for CanNodeIdError {}

/// Destination of a command sent through the connected VESC.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CanRoute {
    /// Execute the command on the connected VESC.
    Local,
    /// Forward the command to this CAN node.
    Forwarded(CanNodeId),
}

impl CanRoute {
    /// Return whether the connected VESC executes the command.
    #[must_use]
    pub const fn is_local(self) -> bool {
        self.target_node().is_none()
    }

    /// Return the destination node for a forwarded command.
    #[must_use]
    pub const fn target_node(self) -> Option<CanNodeId> {
        match self {
            Self::Local => None,
            Self::Forwarded(node) => Some(node),
        }
    }
}

#[cfg(any(test, feature = "fmt"))]
impl fmt::Display for CanRoute {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Local => f.write_str("local"),
            Self::Forwarded(node) => write!(f, "can:{node}"),
        }
    }
}

/// Reason a CAN forwarding request could not be encoded or decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CanForwardError {
    /// The request lacks a complete two-byte forwarding header.
    MissingHeader,
    /// The outer command is not [`COMM_FORWARD_CAN`].
    UnexpectedCommand {
        /// Command byte received.
        value: u8,
    },
    /// The request targets the reserved broadcast ID.
    ReservedTarget,
    /// The forwarded packet lacks an inner command.
    EmptyInnerPacket,
    /// The complete request exceeds the CAN reassembly buffer.
    InnerPacketTooLong {
        /// Length of the inner packet including its command byte.
        actual: usize,
    },
    /// Only the local bridge may receive a discovery request.
    LocalPingRequired,
    /// The destination slice cannot hold the entire request.
    OutputTooShort,
}

#[cfg(any(test, feature = "fmt"))]
impl fmt::Display for CanForwardError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingHeader => f.write_str("missing CAN forwarding header"),
            Self::UnexpectedCommand { value } => {
                write!(f, "expected CAN forwarding command, got {value}")
            }
            Self::ReservedTarget => f.write_str("cannot forward to CAN broadcast ID 255"),
            Self::EmptyInnerPacket => f.write_str("missing forwarded command"),
            Self::InnerPacketTooLong { actual } => write!(
                f,
                "inner packet of {actual} bytes exceeds the {CAN_FORWARD_MAX_INNER_LEN}-byte limit"
            ),
            Self::LocalPingRequired => f.write_str("send CAN discovery directly to the bridge"),
            Self::OutputTooShort => {
                f.write_str("output buffer too short for CAN forwarding request")
            }
        }
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for CanForwardError {}

fn validate_inner_packet(inner: &[u8]) -> Result<(), CanForwardError> {
    match inner {
        [] => Err(CanForwardError::EmptyInnerPacket),
        [COMM_PING_CAN, ..] => Err(CanForwardError::LocalPingRequired),
        _ if inner.len() > CAN_FORWARD_MAX_INNER_LEN => Err(CanForwardError::InnerPacketTooLong {
            actual: inner.len(),
        }),
        _ => Ok(()),
    }
}

/// Write the forwarding header and inner command packet, returning the bytes written.
///
/// # Errors
///
/// Returns [`CanForwardError`] for an empty or oversized inner packet, a local
/// discovery command, or insufficient output space. Errors leave `out` unchanged.
pub fn encode_forward_can(
    target: CanNodeId,
    inner_packet: &[u8],
    out: &mut [u8],
) -> Result<usize, CanForwardError> {
    validate_inner_packet(inner_packet)?;
    let written = CAN_FORWARD_HEADER_LEN.saturating_add(inner_packet.len());
    let Some([command, node, inner @ ..]) = out.get_mut(..written) else {
        return Err(CanForwardError::OutputTooShort);
    };
    *command = COMM_FORWARD_CAN;
    *node = target.as_u8();
    inner.copy_from_slice(inner_packet);
    Ok(written)
}

/// Read the target and borrow the inner command packet from a forwarding request.
///
/// Forwarded replies arrive without this header.
///
/// # Errors
///
/// Returns [`CanForwardError`] for an incomplete header, wrong command, reserved
/// target, empty or oversized inner packet, or forwarded discovery command.
pub fn decode_forward_can(packet: &[u8]) -> Result<(CanNodeId, &[u8]), CanForwardError> {
    let [command, node, inner @ ..] = packet else {
        return Err(CanForwardError::MissingHeader);
    };
    if *command != COMM_FORWARD_CAN {
        return Err(CanForwardError::UnexpectedCommand { value: *command });
    }
    let target = CanNodeId::try_new(*node).map_err(|_| CanForwardError::ReservedTarget)?;
    validate_inner_packet(inner)?;
    Ok((target, inner))
}

/// Build a discovery request for the local bridge.
#[must_use]
pub const fn encode_ping_can_request() -> [u8; 1] {
    [COMM_PING_CAN]
}

/// Reason a CAN discovery reply could not be decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CanPingError {
    /// The reply contains no command byte.
    EmptyReply,
    /// The command is not [`COMM_PING_CAN`].
    UnexpectedCommand {
        /// Command byte received.
        value: u8,
    },
    /// The reply lists the reserved broadcast ID as a responder.
    ReservedNode,
}

#[cfg(any(test, feature = "fmt"))]
impl fmt::Display for CanPingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyReply => f.write_str("empty CAN discovery reply"),
            Self::UnexpectedCommand { value } => {
                write!(f, "expected CAN discovery command, got {value}")
            }
            Self::ReservedNode => f.write_str("CAN discovery reply contains broadcast ID 255"),
        }
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for CanPingError {}

/// Validated responder IDs borrowed from a CAN discovery reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PingCanReply<'a> {
    ids: &'a [u8],
}

impl PingCanReply<'_> {
    /// Return the number of IDs reported by the bridge.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.ids.len()
    }

    /// Return whether the bridge reported no responders.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.ids.is_empty()
    }

    /// Yield the validated IDs in wire order, preserving duplicates.
    pub fn iter(&self) -> impl Iterator<Item = CanNodeId> + '_ {
        self.ids.iter().copied().map(CanNodeId)
    }

    /// Return whether the bridge reported this node.
    #[must_use]
    pub fn contains(&self, node: CanNodeId) -> bool {
        self.ids.contains(&node.as_u8())
    }

    /// Borrow the responder bytes, excluding the command byte.
    #[must_use]
    pub const fn as_raw_bytes(&self) -> &[u8] {
        self.ids
    }
}

/// Decode a local discovery reply. A lone [`COMM_PING_CAN`] means no nodes replied.
///
/// # Errors
///
/// Returns [`CanPingError`] for an empty packet, a different command byte, or
/// a responder ID of 255.
pub fn decode_ping_can_reply(reply: &[u8]) -> Result<PingCanReply<'_>, CanPingError> {
    let [command, ids @ ..] = reply else {
        return Err(CanPingError::EmptyReply);
    };
    if *command != COMM_PING_CAN {
        return Err(CanPingError::UnexpectedCommand { value: *command });
    }
    if ids.contains(&u8::MAX) {
        return Err(CanPingError::ReservedNode);
    }
    Ok(PingCanReply { ids })
}

#[cfg(test)]
mod tests {
    use super::{
        CAN_FORWARD_HEADER_LEN, CAN_FORWARD_MAX_INNER_LEN, CAN_RX_BUFFER_MAX_LEN, CanForwardError,
        CanNodeId, CanNodeIdError, CanPingError, CanRoute, decode_forward_can,
        decode_ping_can_reply, encode_forward_can, encode_ping_can_request,
    };
    use std::string::ToString;

    #[test]
    fn unicast_ids_round_trip_and_exclude_broadcast() {
        assert_eq!(CanNodeId::try_new(0), Ok(CanNodeId::MIN));
        assert_eq!(CanNodeId::try_new(254), Ok(CanNodeId::MAX));
        for raw in 0_u8..=254 {
            let id = CanNodeId::try_from(raw).unwrap();
            assert_eq!(id.as_u8(), raw);
            assert_eq!(u8::from(id), raw);
            assert_eq!(id.to_string(), raw.to_string());
            assert_eq!(id.to_string().parse(), Ok(id));
        }
        assert_eq!(CanNodeId::try_new(255), Err(CanNodeIdError::Reserved));
        assert_eq!("255".parse::<CanNodeId>(), Err(CanNodeIdError::Reserved));
    }

    #[test]
    fn decimal_input_requires_digits_and_rejects_overflow() {
        assert_eq!("000".parse(), Ok(CanNodeId::MIN));
        for text in [
            "",
            " ",
            " 2",
            "2 ",
            "2\n",
            "-1",
            "+1",
            "0xff",
            "1.0",
            "256",
            "4294967296",
        ] {
            assert_eq!(
                text.parse::<CanNodeId>(),
                Err(CanNodeIdError::InvalidDecimal),
                "{text:?}"
            );
        }
    }

    #[test]
    fn local_route_is_distinct_from_forwarding_to_zero() {
        let local = CanRoute::Local;
        assert!(local.is_local());
        assert_eq!(local.target_node(), None);
        assert_eq!(local.to_string(), "local");

        let forwarded = CanRoute::Forwarded(CanNodeId::MIN);
        assert!(!forwarded.is_local());
        assert_eq!(forwarded.target_node(), Some(CanNodeId::MIN));
        assert_eq!(forwarded.to_string(), "can:0");
    }

    #[test]
    fn only_the_request_carries_the_forwarding_header() {
        let mut out = [0xa5; 6];
        let inner = [4, 255, 62];
        assert_eq!(encode_forward_can(CanNodeId::MAX, &inner, &mut out), Ok(5));
        assert_eq!(out, [34, 254, 4, 255, 62, 0xa5]);
        assert_eq!(
            decode_forward_can(&out[..5]),
            Ok((CanNodeId::MAX, inner.as_slice()))
        );
        assert_eq!(
            decode_forward_can(&[34, 0, 4]),
            Ok((CanNodeId::MIN, &[4][..]))
        );
        assert_eq!(
            decode_forward_can(&[4, 1, 2]),
            Err(CanForwardError::UnexpectedCommand { value: 4 })
        );
    }

    #[test]
    fn forwarding_limit_includes_both_header_bytes() {
        assert_eq!(CAN_RX_BUFFER_MAX_LEN, 512);
        assert_eq!(CAN_FORWARD_HEADER_LEN, 2);
        assert_eq!(CAN_FORWARD_MAX_INNER_LEN, 510);
        let inner = [1; 510];
        let mut out = [0; 512];
        assert_eq!(
            encode_forward_can(CanNodeId::MIN, &inner, &mut out),
            Ok(512)
        );
        assert_eq!(
            decode_forward_can(&out),
            Ok((CanNodeId::MIN, inner.as_slice()))
        );

        let mut oversized = [1; 513];
        oversized[..2].copy_from_slice(&[34, 0]);
        let before = oversized;
        let error = CanForwardError::InnerPacketTooLong { actual: 511 };
        assert_eq!(
            encode_forward_can(CanNodeId::MIN, &[1; 511], &mut oversized),
            Err(error)
        );
        assert_eq!(oversized, before);
        assert_eq!(decode_forward_can(&oversized), Err(error));
    }

    #[test]
    fn short_buffers_and_empty_commands_leave_output_untouched() {
        let mut out = [0xa5; 4];
        for capacity in 0..=out.len() {
            assert_eq!(
                encode_forward_can(CanNodeId::MIN, &[4, 1, 2], &mut out[..capacity]),
                Err(CanForwardError::OutputTooShort)
            );
            assert_eq!(out, [0xa5; 4]);
        }
        assert_eq!(
            encode_forward_can(CanNodeId::MIN, &[], &mut out),
            Err(CanForwardError::EmptyInnerPacket)
        );
        assert_eq!(out, [0xa5; 4]);
    }

    #[test]
    fn incomplete_and_broadcast_requests_are_rejected() {
        assert_eq!(decode_forward_can(&[]), Err(CanForwardError::MissingHeader));
        assert_eq!(
            decode_forward_can(&[34]),
            Err(CanForwardError::MissingHeader)
        );
        assert_eq!(
            decode_forward_can(&[34, 1]),
            Err(CanForwardError::EmptyInnerPacket)
        );
        assert_eq!(
            decode_forward_can(&[34, 255, 4]),
            Err(CanForwardError::ReservedTarget)
        );
    }

    #[test]
    fn discovery_runs_locally_even_with_a_forwarding_target() {
        let ping = encode_ping_can_request();
        assert_eq!(ping, [62]);
        let mut out = [0xa5; 3];
        assert_eq!(
            encode_forward_can(CanNodeId::MIN, &ping, &mut out),
            Err(CanForwardError::LocalPingRequired)
        );
        assert_eq!(out, [0xa5; 3]);
        assert_eq!(
            decode_forward_can(&[34, 0, 62]),
            Err(CanForwardError::LocalPingRequired)
        );
    }

    #[test]
    fn discovery_borrows_responder_ids_in_wire_order() {
        let bytes = [62, 254, 0, 254];
        let reply = decode_ping_can_reply(&bytes).unwrap();
        assert_eq!(reply.len(), 3);
        assert!(!reply.is_empty());
        assert!(
            reply
                .iter()
                .eq([CanNodeId::MAX, CanNodeId::MIN, CanNodeId::MAX])
        );
        assert!(reply.contains(CanNodeId::MIN));
        assert!(!reply.contains(CanNodeId::try_new(1).unwrap()));
        assert!(core::ptr::eq(reply.as_raw_bytes(), &raw const bytes[1..]));
    }

    #[test]
    fn no_responders_is_distinct_from_an_invalid_reply() {
        let empty = decode_ping_can_reply(&[62]).unwrap();
        assert!(empty.is_empty());
        assert_eq!(empty.len(), 0);
        assert_eq!(empty.iter().next(), None);
        assert_eq!(decode_ping_can_reply(&[]), Err(CanPingError::EmptyReply));
        assert_eq!(
            decode_ping_can_reply(&[34, 0, 4]),
            Err(CanPingError::UnexpectedCommand { value: 34 })
        );
        assert_eq!(
            decode_ping_can_reply(&[62, 0, 255, 1]),
            Err(CanPingError::ReservedNode)
        );
    }
}
