pub use vescpkg_client::{PacketDecodeError, PacketDecoder, crc16};

/// Encodes a payload into a VESC UART packet with length, CRC, and terminator bytes.
///
/// # Panics
///
/// Panics when `payload` is empty or exceeds the UART protocol's 24-bit length field.
#[must_use]
pub fn encode_packet(payload: &[u8]) -> Vec<u8> {
    vescpkg_client::encode_packet(payload).expect("VESC UART payload must be valid")
}
