use std::vec::Vec;

const START_8B: u8 = 2;
const START_16B: u8 = 3;
const START_24B: u8 = 4;
const STOP_BYTE: u8 = 3;
const MIN_FRAME_LENGTH: usize = 1;
const MAX_FRAME_LENGTH: usize = 1024 * 1024;

const CRC16_TABLE: [u16; 256] = crc16_table();

#[allow(clippy::cast_possible_truncation)]
const fn crc16_table() -> [u16; 256] {
    let mut table = [0; 256];
    let mut index = 0;
    while index < table.len() {
        let mut crc = (index as u16) << 8;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
            bit += 1;
        }
        table[index] = crc;
        index += 1;
    }
    table
}

/// Incremental decoder for VESC UART packet frames.
#[derive(Debug, Default)]
pub struct PacketDecoder {
    state: DecoderState,
}

#[derive(Debug)]
enum DecoderState {
    Header(Vec<u8>),
    Body(PendingFrame),
}

impl Default for DecoderState {
    fn default() -> Self {
        Self::Header(Vec::new())
    }
}

#[derive(Debug)]
struct PendingFrame {
    length: FrameLength,
    bytes: Vec<u8>,
}

#[derive(Debug, Clone, Copy)]
struct FrameLength(usize);

impl FrameLength {
    fn new(length: usize, minimum: usize) -> Option<Self> {
        length.checked_sub(minimum)?;
        MAX_FRAME_LENGTH.checked_sub(length)?;
        Some(Self(length))
    }
}

impl PendingFrame {
    fn new(length: FrameLength) -> Self {
        Self {
            length,
            bytes: Vec::with_capacity(length.0 + 3),
        }
    }
}

impl PacketDecoder {
    /// Drops any buffered partial bytes.
    pub fn clear(&mut self) {
        self.state = DecoderState::default();
    }

    /// Pushes bytes into the decoder and returns complete payloads.
    ///
    /// # Errors
    ///
    /// Returns an error when a complete frame is malformed.
    pub fn push(&mut self, bytes: &[u8]) -> Result<Vec<Vec<u8>>, PacketDecodeError> {
        let mut packets = Vec::new();
        for byte in bytes {
            self.accept_byte(*byte, &mut packets);
        }
        Ok(packets)
    }

    fn accept_byte(&mut self, byte: u8, packets: &mut Vec<Vec<u8>>) {
        match std::mem::take(&mut self.state) {
            DecoderState::Header(mut header) => {
                if header.is_empty() {
                    if byte == START_8B || byte == START_16B || byte == START_24B {
                        header.push(byte);
                    }
                    self.state = DecoderState::Header(header);
                    return;
                }

                header.push(byte);
                let header_len = match header[0] {
                    START_8B => 2,
                    START_16B => 3,
                    START_24B => 4,
                    _ => unreachable!("header starts with a UART start byte"),
                };
                if header.len() < header_len {
                    self.state = DecoderState::Header(header);
                    return;
                }

                let (raw_length, minimum) = match header[0] {
                    START_8B => (usize::from(header[1]), MIN_FRAME_LENGTH),
                    START_16B => (usize::from(u16::from_be_bytes([header[1], header[2]])), 255),
                    START_24B => (
                        (usize::from(header[1]) << 16)
                            | (usize::from(header[2]) << 8)
                            | usize::from(header[3]),
                        65_535,
                    ),
                    _ => unreachable!("header starts with a UART start byte"),
                };

                if let Some(length) = FrameLength::new(raw_length, minimum) {
                    self.state = DecoderState::Body(PendingFrame::new(length));
                } else {
                    let suffix = header[1..].to_vec();
                    for byte in suffix {
                        self.accept_byte(byte, packets);
                    }
                }
            }
            DecoderState::Body(mut frame) => {
                frame.bytes.push(byte);
                if frame.bytes.len() < frame.length.0 + 3 {
                    self.state = DecoderState::Body(frame);
                    return;
                }

                let payload = &frame.bytes[..frame.length.0];
                let crc_rx = u16::from(frame.bytes[frame.length.0]) << 8
                    | u16::from(frame.bytes[frame.length.0 + 1]);
                if frame.bytes[frame.length.0 + 2] == STOP_BYTE && crc16(payload) == crc_rx {
                    packets.push(payload.to_vec());
                }
            }
        }
    }
}

/// Errors returned while decoding VESC UART packet frames.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PacketDecodeError {
    /// The buffered packet header, length, CRC, or terminator was malformed.
    Malformed,
}

/// Encodes a payload into a VESC UART packet with length, CRC, and terminator bytes.
///
/// # Panics
///
/// Panics when `payload` exceeds the UART protocol's 24-bit length field.
#[must_use]
pub fn encode_packet(payload: &[u8]) -> Vec<u8> {
    let mut packet = Vec::with_capacity(payload.len() + 8);
    let len = payload.len();
    assert!(len <= 0xFF_FFFF, "VESC UART payload exceeds 24-bit length");

    if len <= 255 {
        packet.push(START_8B);
        packet.push(u8::try_from(len & 0xff).expect("short UART length fits u8"));
    } else if len <= 65535 {
        packet.push(START_16B);
        packet.push(u8::try_from((len >> 8) & 0xff).expect("UART length high byte fits u8"));
        packet.push(u8::try_from(len & 0xff).expect("UART length low byte fits u8"));
    } else {
        packet.push(START_24B);
        packet.push(u8::try_from((len >> 16) & 0xff).expect("UART length high byte fits u8"));
        packet.push(u8::try_from((len >> 8) & 0xff).expect("UART length middle byte fits u8"));
        packet.push(u8::try_from(len & 0xff).expect("UART length low byte fits u8"));
    }

    packet.extend_from_slice(payload);
    let crc = crc16(payload);
    packet.push(u8::try_from(crc >> 8).expect("CRC high byte fits u8"));
    packet.push(u8::try_from(crc & 0xff).expect("CRC low byte fits u8"));
    packet.push(STOP_BYTE);
    packet
}

/// Computes the VESC UART CRC16 checksum for `buf`.
#[must_use]
pub fn crc16(buf: &[u8]) -> u16 {
    buf.iter().fold(0u16, |crc, byte| {
        CRC16_TABLE[usize::from((crc >> 8) as u8 ^ *byte)] ^ (crc << 8)
    })
}

#[cfg(test)]
mod tests {
    use super::{PacketDecoder, START_16B, START_24B, crc16, encode_packet};

    #[test]
    fn encodes_and_decodes_short_packets() {
        let payload = [131_u8, 1];
        let packet = encode_packet(&payload);
        assert_eq!(packet[0], 2);
        assert_eq!(
            packet[1],
            u8::try_from(payload.len()).expect("test payload length fits u8")
        );
        assert_eq!(
            crc16(&payload),
            u16::from(packet[packet.len() - 3]) << 8 | u16::from(packet[packet.len() - 2])
        );

        let mut decoder = PacketDecoder::default();
        let packets = decoder.push(&packet).expect("packets");
        assert_eq!(packets, vec![payload.to_vec()]);
    }

    #[test]
    fn encodes_and_decodes_extended_packet_lengths() {
        for (length, header) in [
            (256, vec![START_16B, 1, 0]),
            (65_536, vec![START_24B, 1, 0, 0]),
        ] {
            let payload = vec![0x5a; length];
            let packet = encode_packet(&payload);
            assert_eq!(&packet[..header.len()], &header);

            let mut decoder = PacketDecoder::default();
            assert_eq!(
                decoder.push(&packet).expect("extended packet"),
                vec![payload]
            );
        }
    }

    #[test]
    fn decodes_split_packets() {
        let payload = [120_u8, 0, 0, 0, 8];
        let packet = encode_packet(&payload);
        let mut decoder = PacketDecoder::default();

        assert!(decoder.push(&packet[..3]).expect("part 1").is_empty());
        let packets = decoder.push(&packet[3..]).expect("part 2");
        assert_eq!(packets, vec![payload.to_vec()]);
    }

    #[test]
    fn clear_drops_partial_packets() {
        let payload = [120_u8, 0, 0, 0, 8];
        let packet = encode_packet(&payload);
        let mut decoder = PacketDecoder::default();

        assert!(decoder.push(&packet[..3]).expect("part 1").is_empty());
        decoder.clear();

        assert!(decoder.push(&packet[3..]).expect("old tail").is_empty());
    }

    #[test]
    fn rejects_giant_24_bit_length_without_buffering_and_recovers() {
        let payload = [131_u8, 1];
        let mut decoder = PacketDecoder::default();

        assert!(
            decoder
                .push(&[START_24B, 0xff, 0xff, 0xff])
                .expect("reject oversized header")
                .is_empty()
        );
        assert!(match &decoder.state {
            super::DecoderState::Header(header) => header.is_empty(),
            super::DecoderState::Body(_) => false,
        });
        assert_eq!(
            decoder
                .push(&encode_packet(&payload))
                .expect("valid packet"),
            vec![payload.to_vec()]
        );
    }

    #[test]
    fn rejects_zero_length_without_buffering_and_recovers() {
        let payload = [131_u8, 1];
        let mut decoder = PacketDecoder::default();

        assert!(
            decoder
                .push(&[super::START_8B, 0])
                .expect("reject zero length")
                .is_empty()
        );
        assert!(match &decoder.state {
            super::DecoderState::Header(header) => header.is_empty(),
            super::DecoderState::Body(_) => false,
        });
        assert_eq!(
            decoder
                .push(&encode_packet(&payload))
                .expect("valid packet"),
            vec![payload.to_vec()]
        );
    }
}
