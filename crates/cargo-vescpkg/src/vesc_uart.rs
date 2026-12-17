pub use vescpkg_client::{
    PacketDecodeError, PacketDecoder, PacketEncodeError, crc16, encode_packet as try_encode_packet,
};

/// Encodes a payload into a VESC UART packet with length, CRC, and terminator bytes for tests.
///
/// # Panics
///
/// Panics when `payload` is empty or exceeds the UART protocol's 24-bit length field.
#[cfg(test)]
#[must_use]
pub(crate) fn encode_packet(payload: &[u8]) -> Vec<u8> {
    try_encode_packet(payload).expect("VESC UART payload must be valid")
}
