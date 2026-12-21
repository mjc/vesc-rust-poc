//! Incremental VESC UART packet framing, encoding, and CRC-16 helpers.

use std::collections::VecDeque;
use std::fmt;

const START_8B: u8 = 2;
const START_16B: u8 = 3;
const START_24B: u8 = 4;
const STOP_BYTE: u8 = 3;
const MIN_FRAME_LENGTH: usize = 1;
const MAX_FRAME_LENGTH: usize = 1024 * 1024;
const MAX_24BIT_PAYLOAD_LEN: usize = 0xFF_FFFF;

const CRC16_TABLE: [u16; 256] = crc16_table();

const fn crc16_table() -> [u16; 256] {
    let mut table = [0; 256];
    let mut index = 0_u8;
    loop {
        let mut crc = u16::from_be_bytes([index, 0]);
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
            bit += 1;
        }
        table[index as usize] = crc;
        if index == u8::MAX {
            break;
        }
        index += 1;
    }
    table
}

/// Incremental decoder for VESC UART packet frames.
#[derive(Debug, Default)]
pub struct PacketDecoder {
    state: DecoderState,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum HeaderKind {
    Len8,
    Len16,
    Len24,
}

impl HeaderKind {
    const fn byte_count(self) -> usize {
        match self {
            Self::Len8 => 1,
            Self::Len16 => 2,
            Self::Len24 => 3,
        }
    }

    const fn minimum_frame_len(self) -> usize {
        match self {
            Self::Len8 => MIN_FRAME_LENGTH,
            Self::Len16 => 255,
            Self::Len24 => 65_535,
        }
    }

    fn decode_length(self, bytes: [u8; 3]) -> usize {
        match self {
            Self::Len8 => usize::from(bytes[0]),
            Self::Len16 => usize::from(u16::from_be_bytes([bytes[0], bytes[1]])),
            Self::Len24 => {
                (usize::from(bytes[0]) << 16) | (usize::from(bytes[1]) << 8) | usize::from(bytes[2])
            }
        }
    }
}

#[derive(Debug, Default)]
enum DecoderState {
    #[default]
    Idle,
    Header {
        kind: HeaderKind,
        bytes: [u8; 3],
        len: usize,
    },
    Body(PendingFrame),
}

#[derive(Debug)]
struct PendingFrame {
    length: FrameLength,
    header: [u8; 3],
    header_len: usize,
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
    fn new(length: FrameLength, header: [u8; 3], header_len: usize) -> Self {
        Self {
            length,
            header,
            header_len,
            bytes: Vec::with_capacity(length.0 + 3),
        }
    }
}

impl PacketDecoder {
    /// Drops any buffered partial bytes.
    pub fn clear(&mut self) {
        self.state = DecoderState::Idle;
    }

    /// Pushes bytes into the decoder and returns complete payloads.
    ///
    /// # Errors
    ///
    /// Returns [`PacketDecodeError`] if a buffered frame cannot be decoded.
    pub fn push(&mut self, bytes: &[u8]) -> Result<Vec<Vec<u8>>, PacketDecodeError> {
        let mut packets = Vec::new();
        for byte in bytes {
            self.accept_byte(*byte, &mut packets);
        }
        Ok(packets)
    }

    fn accept_byte(&mut self, byte: u8, packets: &mut Vec<Vec<u8>>) {
        let Some(replay) = self.step_byte(byte, packets) else {
            return;
        };
        let mut pending = VecDeque::from(replay);
        while let Some(next) = pending.pop_front() {
            if let Some(more_replay) = self.step_byte(next, packets) {
                for replay_byte in more_replay.into_iter().rev() {
                    pending.push_front(replay_byte);
                }
            }
        }
    }

    fn step_byte(&mut self, byte: u8, packets: &mut Vec<Vec<u8>>) -> Option<Vec<u8>> {
        match std::mem::take(&mut self.state) {
            DecoderState::Idle => {
                let kind = match byte {
                    START_8B => Some(HeaderKind::Len8),
                    START_16B => Some(HeaderKind::Len16),
                    START_24B => Some(HeaderKind::Len24),
                    _ => None,
                };
                if let Some(kind) = kind {
                    self.state = DecoderState::Header {
                        kind,
                        bytes: [0; 3],
                        len: 0,
                    };
                }
                None
            }
            DecoderState::Header {
                kind,
                mut bytes,
                mut len,
            } => {
                if let Some(slot) = bytes.get_mut(len) {
                    *slot = byte;
                    len += 1;
                }
                if len < kind.byte_count() {
                    self.state = DecoderState::Header { kind, bytes, len };
                    return None;
                }

                let raw_length = kind.decode_length(bytes);
                if let Some(length) = FrameLength::new(raw_length, kind.minimum_frame_len()) {
                    self.state = DecoderState::Body(PendingFrame::new(length, bytes, len));
                    None
                } else {
                    bytes.get(..len).map(<[u8]>::to_vec)
                }
            }
            DecoderState::Body(mut frame) => {
                frame.bytes.push(byte);
                let total_len = frame.length.0 + 3;
                if frame.bytes.len() < total_len {
                    self.state = DecoderState::Body(frame);
                    return None;
                }

                if let (Some(payload), Some([crc_hi, crc_lo, stop])) = (
                    frame.bytes.get(..frame.length.0),
                    frame.bytes.get(frame.length.0..total_len),
                ) {
                    let crc_rx = u16::from_be_bytes([*crc_hi, *crc_lo]);
                    if *stop == STOP_BYTE && crc16(payload) == crc_rx {
                        packets.push(payload.to_vec());
                        return None;
                    }
                }

                let mut replay = Vec::with_capacity(frame.header_len + frame.bytes.len());
                if let Some(header_slice) = frame.header.get(..frame.header_len) {
                    replay.extend_from_slice(header_slice);
                }
                replay.extend_from_slice(&frame.bytes);
                Some(replay)
            }
        }
    }
}

/// Errors returned while decoding VESC UART packet frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PacketDecodeError {
    /// The buffered packet header, length, CRC, or terminator was malformed.
    Malformed,
}

impl fmt::Display for PacketDecodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Malformed => write!(f, "malformed VESC UART packet"),
        }
    }
}

impl std::error::Error for PacketDecodeError {}

/// Errors returned while encoding a payload into a VESC UART packet frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PacketEncodeError {
    /// Payload was empty; VESC UART requires at least one byte.
    EmptyPayload,
    /// Payload exceeded the 24-bit VESC UART frame length limit.
    PayloadTooLarge {
        /// Actual payload byte length.
        len: usize,
    },
}

impl fmt::Display for PacketEncodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyPayload => write!(f, "VESC UART payload cannot be empty"),
            Self::PayloadTooLarge { len } => {
                write!(f, "VESC UART payload ({len} bytes) exceeds 24-bit length")
            }
        }
    }
}

impl std::error::Error for PacketEncodeError {}

/// Encodes a payload into a VESC UART packet with length, CRC-16, and stop byte.
///
/// # Errors
///
/// Returns [`PacketEncodeError::EmptyPayload`] when `payload` is empty, or
/// [`PacketEncodeError::PayloadTooLarge`] when `payload` exceeds `0xFF_FFFF` bytes.
pub fn encode_packet(payload: &[u8]) -> Result<Vec<u8>, PacketEncodeError> {
    let len = payload.len();
    if len == 0 {
        return Err(PacketEncodeError::EmptyPayload);
    }
    if len > MAX_24BIT_PAYLOAD_LEN {
        return Err(PacketEncodeError::PayloadTooLarge { len });
    }

    let mut packet = Vec::with_capacity(len + 8);
    if let Ok(short_len) = u8::try_from(len) {
        packet.push(START_8B);
        packet.push(short_len);
    } else if let Ok(medium_len) = u16::try_from(len) {
        packet.push(START_16B);
        packet.extend_from_slice(&medium_len.to_be_bytes());
    } else if let Ok(long_len) = u32::try_from(len) {
        let [_, hi, mid, lo] = long_len.to_be_bytes();
        packet.push(START_24B);
        packet.extend_from_slice(&[hi, mid, lo]);
    } else {
        return Err(PacketEncodeError::PayloadTooLarge { len });
    }

    packet.extend_from_slice(payload);
    packet.extend_from_slice(&crc16(payload).to_be_bytes());
    packet.push(STOP_BYTE);
    Ok(packet)
}

/// Frames a single VESC command byte followed by `payload` as a UART packet.
///
/// # Errors
///
/// Returns [`PacketEncodeError::PayloadTooLarge`] when `1 + payload.len()`
/// exceeds `0xFF_FFFF` bytes.
pub fn build_command_packet(command: u8, payload: &[u8]) -> Result<Vec<u8>, PacketEncodeError> {
    let mut data = Vec::with_capacity(payload.len().saturating_add(1));
    data.push(command);
    data.extend_from_slice(payload);
    encode_packet(&data)
}

/// Computes the VESC UART CCITT CRC-16 checksum for `buf`.
#[must_use]
pub fn crc16(buf: &[u8]) -> u16 {
    buf.iter().fold(0_u16, |crc, byte| {
        let [hi, _] = crc.to_be_bytes();
        let entry = CRC16_TABLE
            .get(usize::from(hi ^ *byte))
            .copied()
            .unwrap_or(0);
        entry ^ (crc << 8)
    })
}

#[cfg(test)]
mod tests {
    use super::{
        DecoderState, MAX_24BIT_PAYLOAD_LEN, PacketDecoder, PacketEncodeError, START_8B, START_16B,
        START_24B, build_command_packet, crc16, encode_packet,
    };

    #[test]
    fn encodes_and_decodes_short_packets() {
        let payload = [131_u8, 1];
        let packet = encode_packet(&payload).expect("encode short payload");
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
            let packet = encode_packet(&payload).expect("encode extended payload");
            assert_eq!(&packet[..header.len()], &header);

            let mut decoder = PacketDecoder::default();
            assert_eq!(
                decoder.push(&packet).expect("extended packet"),
                vec![payload]
            );
        }
    }

    #[test]
    fn rejects_empty_and_oversized_encode_inputs_without_panicking() {
        assert_eq!(encode_packet(&[]), Err(PacketEncodeError::EmptyPayload));
        let oversized = vec![0_u8; MAX_24BIT_PAYLOAD_LEN + 1];
        assert_eq!(
            encode_packet(&oversized),
            Err(PacketEncodeError::PayloadTooLarge {
                len: MAX_24BIT_PAYLOAD_LEN + 1
            })
        );
    }

    #[test]
    fn builds_command_packets() {
        let packet = build_command_packet(132, &[0, 0, 0, 16]).expect("command packet");
        let decoded = PacketDecoder::default()
            .push(&packet)
            .expect("decode")
            .pop()
            .expect("one frame");
        assert_eq!(decoded, [132, 0, 0, 0, 16]);
    }

    #[test]
    fn decodes_split_packets() {
        let payload = [120_u8, 0, 0, 0, 8];
        let packet = encode_packet(&payload).expect("encode split packet");
        let mut decoder = PacketDecoder::default();

        let part1 = decoder.push(&packet[..3]).expect("part 1");
        assert!(part1.is_empty(), "expected partial frame, got {part1:?}");
        let packets = decoder.push(&packet[3..]).expect("part 2");
        assert_eq!(packets, vec![payload.to_vec()]);
    }

    #[test]
    fn clear_drops_partial_packets() {
        let payload = [120_u8, 0, 0, 0, 8];
        let packet = encode_packet(&payload).expect("encode packet");
        let mut decoder = PacketDecoder::default();

        let part1 = decoder.push(&packet[..3]).expect("part 1");
        assert!(part1.is_empty(), "expected partial frame, got {part1:?}");
        decoder.clear();

        let stale = decoder.push(&packet[3..]).expect("old tail");
        assert!(stale.is_empty(), "expected dropped tail, got {stale:?}");
    }

    #[test]
    fn rejects_giant_24_bit_length_without_buffering_and_recovers() {
        let payload = [131_u8, 1];
        let mut decoder = PacketDecoder::default();

        let rejected = decoder
            .push(&[START_24B, 0xff, 0xff, 0xff])
            .expect("reject oversized header");
        assert!(
            rejected.is_empty(),
            "expected oversized header to be rejected, got {rejected:?}"
        );
        assert!(matches!(decoder.state, DecoderState::Idle));
        assert_eq!(
            decoder
                .push(&encode_packet(&payload).expect("encode"))
                .expect("valid packet"),
            vec![payload.to_vec()]
        );
    }

    #[test]
    fn rejects_zero_length_without_buffering_and_recovers() {
        let payload = [131_u8, 1];
        let mut decoder = PacketDecoder::default();

        let rejected = decoder.push(&[START_8B, 0]).expect("reject zero length");
        assert!(
            rejected.is_empty(),
            "expected zero-length header to be rejected, got {rejected:?}"
        );
        assert!(matches!(decoder.state, DecoderState::Idle));
        assert_eq!(
            decoder
                .push(&encode_packet(&payload).expect("encode"))
                .expect("valid packet"),
            vec![payload.to_vec()]
        );
    }

    #[test]
    fn resyncs_embedded_start_bytes_inside_corrupted_frame() {
        let valid_payload = [131_u8, 1];
        let valid_packet = encode_packet(&valid_payload).expect("encode valid packet");

        // Embedded start byte inside corrupted frame body (CRC/stop byte fails).
        let mut body_corrupted = vec![START_8B, 5, 0xaa];
        body_corrupted.extend_from_slice(&valid_packet);
        let mut decoder = PacketDecoder::default();
        assert_eq!(
            decoder.push(&body_corrupted).expect("resync from body"),
            vec![valid_payload.to_vec()]
        );
        assert!(matches!(decoder.state, DecoderState::Idle));

        // Embedded start byte consumed as the length byte of a corrupted frame.
        let mut header_corrupted = vec![START_8B];
        header_corrupted.extend_from_slice(&valid_packet);
        let mut decoder = PacketDecoder::default();
        assert_eq!(
            decoder.push(&header_corrupted).expect("resync from header"),
            vec![valid_payload.to_vec()]
        );
        assert!(matches!(decoder.state, DecoderState::Idle));

        // Embedded 16-bit start byte inside corrupted frame followed by a 16-bit frame.
        // Use length 5 (not 4 == START_24B, which together with [0x01, START_16B, 1]
        // would form a syntactically valid 66,305-byte 24-bit packet header on resync).
        let long_payload = vec![0x5a_u8; 256];
        let long_packet = encode_packet(&long_payload).expect("encode 16-bit packet");
        let mut long_corrupted = vec![START_8B, 5, 0x01];
        long_corrupted.extend_from_slice(&long_packet);
        let mut decoder = PacketDecoder::default();
        assert_eq!(
            decoder
                .push(&long_corrupted)
                .expect("resync 16-bit start byte"),
            vec![long_payload]
        );
        assert!(matches!(decoder.state, DecoderState::Idle));
    }
}
