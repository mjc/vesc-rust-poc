use super::{Frame, InvalidWireCommand, WireCommand, WireVersion};
use crate::buffer::{LeReader, LeWriter};
#[cfg(any(test, feature = "fmt"))]
use core::fmt;

/// Wire protocol version used by loopback frames.
pub const BLE_LOOPBACK_PROTOCOL_VERSION: WireVersion = WireVersion::CURRENT;
/// Maximum payload size accepted by the loopback frame encoder.
pub const MAX_LOOPBACK_PAYLOAD_BYTES: usize = 16;
/// Size of the fixed frame header in bytes.
pub const MIN_WIRE_FRAME_BYTES: usize = 3;
/// Maximum encoded loopback frame size in bytes.
pub const MAX_LOOPBACK_FRAME_BYTES: usize = MIN_WIRE_FRAME_BYTES + MAX_LOOPBACK_PAYLOAD_BYTES;

/// Errors returned when loopback frame decoding or handling fails.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoopbackError {
    /// The frame was shorter than the fixed header.
    FrameTooShort,
    /// The encoded version byte did not match the loopback protocol version.
    InvalidVersion {
        /// Expected wire version.
        expected: WireVersion,
        /// Actual wire version found in the frame.
        actual: WireVersion,
    },
    /// The encoded command byte was not recognized.
    InvalidCommand {
        /// Unknown command code.
        code: InvalidWireCommand,
    },
    /// The output buffer cannot hold the encoded frame.
    BufferTooShort {
        /// Provided output buffer length.
        len: usize,
        /// Required encoded frame length.
        required: usize,
    },
    /// The payload length exceeded the maximum supported frame payload.
    PayloadTooLong {
        /// Payload length from the wire frame.
        len: usize,
        /// Maximum supported payload length.
        max: usize,
    },
    /// The frame contained bytes after the declared payload.
    TrailingBytes,
}

#[cfg(any(test, feature = "fmt"))]
impl fmt::Display for LoopbackError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::FrameTooShort => f.write_str("frame too short"),
            Self::InvalidVersion { expected, actual } => {
                write!(
                    f,
                    "invalid protocol version: expected {}, got {}",
                    expected.get(),
                    actual.get()
                )
            }
            Self::InvalidCommand { code } => {
                write!(f, "invalid command code: {}", code.get())
            }
            Self::BufferTooShort { len, required } => {
                write!(f, "buffer too short: {len} bytes (need {required})")
            }
            Self::PayloadTooLong { len, max } => {
                write!(f, "payload too long: {len} bytes (max {max})")
            }
            Self::TrailingBytes => f.write_str("trailing bytes after loopback payload"),
        }
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for LoopbackError {}

/// Borrowed loopback packet wrapper used by the shared wire protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LoopbackPacket<'a> {
    frame: Frame<'a>,
}

impl<'a> LoopbackPacket<'a> {
    /// Construct a validated loopback packet.
    ///
    /// # Errors
    ///
    /// Returns [`LoopbackError::PayloadTooLong`] when the payload exceeds the wire limit.
    pub const fn new(command: WireCommand, payload: &'a [u8]) -> Result<Self, LoopbackError> {
        Self::from_frame(Frame::new(BLE_LOOPBACK_PROTOCOL_VERSION, command, payload))
    }

    /// Construct a validated loopback packet from an existing [`Frame`].
    ///
    /// # Errors
    ///
    /// Returns [`LoopbackError::InvalidVersion`] or [`LoopbackError::PayloadTooLong`] when the
    /// frame header or payload violates the loopback wire contract.
    pub const fn from_frame(frame: Frame<'a>) -> Result<Self, LoopbackError> {
        if frame.version().get() != BLE_LOOPBACK_PROTOCOL_VERSION.get() {
            return Err(LoopbackError::InvalidVersion {
                expected: BLE_LOOPBACK_PROTOCOL_VERSION,
                actual: frame.version(),
            });
        }
        let payload = frame.payload();
        if payload.len() > MAX_LOOPBACK_PAYLOAD_BYTES {
            return Err(LoopbackError::PayloadTooLong {
                len: payload.len(),
                max: MAX_LOOPBACK_PAYLOAD_BYTES,
            });
        }
        Ok(Self { frame })
    }

    /// Return the underlying typed frame by value.
    #[must_use]
    pub const fn frame(&self) -> Frame<'a> {
        self.frame
    }

    /// Return the loopback command.
    #[must_use]
    pub const fn command(&self) -> WireCommand {
        self.frame.command()
    }

    /// Return the borrowed payload slice.
    #[must_use]
    pub const fn payload(&self) -> &'a [u8] {
        self.frame.payload()
    }

    /// Encode the packet into the provided output buffer.
    ///
    /// # Errors
    ///
    /// Returns [`LoopbackError::BufferTooShort`] when `out` cannot hold the packet, or
    /// [`LoopbackError::PayloadTooLong`] if the payload exceeds the wire length field.
    #[must_use = "encoding returns the written length or error without mutating frame state"]
    pub fn encode_into(&self, out: &mut [u8]) -> Result<usize, LoopbackError> {
        let payload = self.frame.payload();
        let required = MIN_WIRE_FRAME_BYTES.saturating_add(payload.len());
        if out.len() < required {
            return Err(LoopbackError::BufferTooShort {
                len: out.len(),
                required,
            });
        }
        let Ok(payload_len) = u8::try_from(payload.len()) else {
            return Err(LoopbackError::PayloadTooLong {
                len: payload.len(),
                max: MAX_LOOPBACK_PAYLOAD_BYTES,
            });
        };

        let mut writer = LeWriter::new(out);
        let err = |_| LoopbackError::BufferTooShort { len: 0, required };
        writer.write_u8(self.frame.version().get()).map_err(err)?;
        writer.write_u8(self.frame.command().id()).map_err(err)?;
        writer.write_u8(payload_len).map_err(err)?;
        writer.write_bytes(payload).map_err(err)?;
        Ok(writer.written())
    }

    /// Encode the packet into a fixed-size byte buffer and its used length.
    #[must_use]
    pub fn encode(&self) -> ([u8; MAX_LOOPBACK_FRAME_BYTES], usize) {
        let mut bytes = [0_u8; MAX_LOOPBACK_FRAME_BYTES];
        let payload = self.frame.payload();
        let _ = write_wire_header(
            &mut bytes,
            self.frame.version(),
            self.frame.command(),
            payload.len(),
        );
        copy_payload_no_runtime(&mut bytes, payload);

        (bytes, MIN_WIRE_FRAME_BYTES.saturating_add(payload.len()))
    }

    /// Decode a packet from raw bytes.
    ///
    /// # Errors
    ///
    /// Returns a [`LoopbackError`] when the frame header, command, or payload is invalid.
    pub fn decode(bytes: &'a [u8]) -> Result<Self, LoopbackError> {
        let (actual, command, payload) = decode_wire_parts(bytes)?;
        Ok(Self {
            frame: Frame::new(actual, command, payload),
        })
    }
}

fn decode_wire_parts(bytes: &[u8]) -> Result<(WireVersion, WireCommand, &[u8]), LoopbackError> {
    let mut reader = LeReader::new(bytes);
    let version = reader.read_u8().map_err(|_| LoopbackError::FrameTooShort)?;
    let command = reader.read_u8().map_err(|_| LoopbackError::FrameTooShort)?;
    let payload_len = reader.read_u8().map_err(|_| LoopbackError::FrameTooShort)?;

    let actual = WireVersion::new(version);
    if actual != BLE_LOOPBACK_PROTOCOL_VERSION {
        return Err(LoopbackError::InvalidVersion {
            expected: BLE_LOOPBACK_PROTOCOL_VERSION,
            actual,
        });
    }

    let command =
        WireCommand::try_from(command).map_err(|code| LoopbackError::InvalidCommand { code })?;
    let payload_len = usize::from(payload_len);
    if payload_len > MAX_LOOPBACK_PAYLOAD_BYTES {
        return Err(LoopbackError::PayloadTooLong {
            len: payload_len,
            max: MAX_LOOPBACK_PAYLOAD_BYTES,
        });
    }

    let payload = reader
        .read_slice(payload_len)
        .map_err(|_| LoopbackError::FrameTooShort)?;
    if !reader.is_empty() {
        return Err(LoopbackError::TrailingBytes);
    }
    Ok((actual, command, payload))
}

#[cfg_attr(all(not(test), target_arch = "arm"), no_panic::no_panic)]
#[cfg_attr(
    all(not(test), target_arch = "arm"),
    expect(
        clippy::mem_forget,
        reason = "the no_panic proof macro forgets its private Drop guard"
    )
)]
fn copy_payload_no_runtime(response: &mut [u8; MAX_LOOPBACK_FRAME_BYTES], payload: &[u8]) {
    const {
        assert!(MIN_WIRE_FRAME_BYTES == 3);
    }
    let [_, _, _, payload_out @ ..] = response;
    for (dst, &src) in payload_out.iter_mut().zip(payload) {
        *dst = src;
    }
}

fn write_wire_header(
    out: &mut [u8],
    version: WireVersion,
    command: WireCommand,
    payload_len: usize,
) -> bool {
    // VESC's C ABI carries the outer custom-app-data length as an `unsigned int`.
    // This one-byte length belongs only to our inner loopback protocol, whose
    // public packet constructors cap payloads at 16 bytes. Reject an invalid
    // internal call instead of silently changing a wider transport length.
    if payload_len > MAX_LOOPBACK_PAYLOAD_BYTES {
        return false;
    }
    let Ok(payload_len) = u8::try_from(payload_len) else {
        return false;
    };
    let Some(header) = out.first_chunk_mut::<MIN_WIRE_FRAME_BYTES>() else {
        return false;
    };
    *header = [version.get(), u8::from(command), payload_len];
    true
}

/// Build the wire response for an incoming loopback frame.
///
/// # Errors
///
/// Returns a [`LoopbackError`] when the frame header, command, or payload is invalid.
#[cfg_attr(all(not(test), target_arch = "arm"), no_panic::no_panic)]
#[cfg_attr(
    all(not(test), target_arch = "arm"),
    expect(
        clippy::mem_forget,
        reason = "the no_panic proof macro forgets its private Drop guard"
    )
)]
pub fn handle_loopback_frame(
    bytes: &[u8],
    now_ms: u64,
) -> Result<([u8; MAX_LOOPBACK_FRAME_BYTES], usize), LoopbackError> {
    let (_, command, echo_payload) = decode_wire_parts(bytes)?;

    let status_bytes = now_ms.to_le_bytes();
    let payload = match command {
        WireCommand::Ping | WireCommand::Teardown => &[][..],
        WireCommand::Echo => echo_payload,
        WireCommand::Status => &status_bytes,
    };

    let mut response = [0_u8; MAX_LOOPBACK_FRAME_BYTES];
    let _ = write_wire_header(
        &mut response,
        BLE_LOOPBACK_PROTOCOL_VERSION,
        command,
        payload.len(),
    );
    copy_payload_no_runtime(&mut response, payload);

    Ok((response, MIN_WIRE_FRAME_BYTES.saturating_add(payload.len())))
}

#[cfg(test)]
mod tests {
    use super::{
        BLE_LOOPBACK_PROTOCOL_VERSION, LoopbackError, LoopbackPacket, MAX_LOOPBACK_FRAME_BYTES,
        MAX_LOOPBACK_PAYLOAD_BYTES, MIN_WIRE_FRAME_BYTES, write_wire_header,
    };
    use crate::{Frame, WireCommand, WireVersion};
    use std::format;

    #[test]
    fn loopback_packet_supports_copy_and_const_accessors() {
        const PING: LoopbackPacket<'static> = match LoopbackPacket::new(WireCommand::Ping, &[]) {
            Ok(packet) => packet,
            Err(_) => panic!("valid const ping"),
        };
        const PING_FRAME: Frame<'static> = PING.frame();
        const PING_CMD: WireCommand = PING.command();
        const PING_PAYLOAD: &[u8] = PING.payload();

        let copied = PING;
        assert_eq!(copied, PING);
        assert_eq!(PING_FRAME.command(), WireCommand::Ping);
        assert_eq!(PING_CMD, WireCommand::Ping);
        assert_eq!(PING_PAYLOAD, &[]);
    }

    #[test]
    fn round_trips_ping_frames() {
        let packet = LoopbackPacket::new(WireCommand::Ping, &[]).expect("ping packet");
        let (bytes, len) = packet.encode();

        assert_eq!(len, MIN_WIRE_FRAME_BYTES);
        assert_eq!(bytes[..len], [1, u8::from(WireCommand::Ping), 0]);

        let decoded = LoopbackPacket::decode(&bytes[..len]).expect("decoded packet");

        assert_eq!(decoded.frame().version(), BLE_LOOPBACK_PROTOCOL_VERSION);
        assert_eq!(decoded.frame().command(), WireCommand::Ping);
        assert_eq!(decoded.frame().payload(), &[]);
    }

    #[test]
    fn rejects_trailing_bytes_after_declared_payload() {
        let frame = [1, u8::from(WireCommand::Ping), 0, 0xff];
        assert_eq!(
            LoopbackPacket::decode(&frame),
            Err(LoopbackError::TrailingBytes)
        );
    }

    #[test]
    fn round_trips_echo_payloads() {
        let payload = [4_u8, 5, 6, 7];
        let packet = LoopbackPacket::new(WireCommand::Echo, &payload).expect("echo packet");
        let (bytes, len) = packet.encode();

        assert_eq!(len, MIN_WIRE_FRAME_BYTES + payload.len());
        let decoded = LoopbackPacket::decode(&bytes[..len]).expect("decoded packet");

        assert_eq!(decoded.frame().version(), BLE_LOOPBACK_PROTOCOL_VERSION);
        assert_eq!(decoded.frame().command(), WireCommand::Echo);
        assert_eq!(decoded.frame().payload(), &payload);
    }

    #[test]
    fn encode_into_reports_short_output_buffers() {
        let payload = [4_u8, 5, 6, 7];
        let packet = LoopbackPacket::new(WireCommand::Echo, &payload).expect("echo packet");
        let mut bytes = [0_u8; MIN_WIRE_FRAME_BYTES + 1];

        assert_eq!(
            packet.encode_into(&mut bytes),
            Err(LoopbackError::BufferTooShort {
                len: MIN_WIRE_FRAME_BYTES + 1,
                required: MIN_WIRE_FRAME_BYTES + payload.len(),
            })
        );
    }

    #[test]
    fn encode_into_writes_typed_protocol_frame() {
        let payload = [9_u8, 8];
        let packet = LoopbackPacket::new(WireCommand::Echo, &payload).expect("echo packet");
        let mut bytes = [0_u8; MAX_LOOPBACK_FRAME_BYTES];

        let len = packet.encode_into(&mut bytes).expect("encoded frame");

        assert_eq!(len, MIN_WIRE_FRAME_BYTES + payload.len());
        assert_eq!(&bytes[..len], &[1, u8::from(WireCommand::Echo), 2, 9, 8]);
    }

    #[test]
    fn wire_header_rejects_lengths_that_do_not_fit_its_one_byte_field() {
        let mut bytes = [0xaa; MIN_WIRE_FRAME_BYTES];
        let too_long = usize::from(u8::MAX).saturating_add(1);

        assert!(!write_wire_header(
            &mut bytes,
            BLE_LOOPBACK_PROTOCOL_VERSION,
            WireCommand::Echo,
            too_long,
        ));
        assert_eq!(bytes, [0xaa; MIN_WIRE_FRAME_BYTES]);
    }

    #[test]
    fn round_trips_every_loopback_command() {
        let payload = [0xaa, 0x55];

        for (command, payload) in [
            (WireCommand::Ping, &[][..]),
            (WireCommand::Echo, &payload[..]),
            (WireCommand::Status, &payload[..]),
            (WireCommand::Teardown, &[][..]),
        ] {
            let packet = LoopbackPacket::new(command, payload).expect("loopback packet");
            let (bytes, len) = packet.encode();
            let decoded = LoopbackPacket::decode(&bytes[..len]).expect("decoded packet");

            assert_eq!(decoded.frame().version(), BLE_LOOPBACK_PROTOCOL_VERSION);
            assert_eq!(decoded.frame().command(), command);
            assert_eq!(decoded.frame().payload(), payload);
        }
    }

    #[test]
    fn rejects_unknown_versions_and_commands() {
        assert_eq!(
            LoopbackPacket::decode(&[2, u8::from(WireCommand::Ping), 0]),
            Err(LoopbackError::InvalidVersion {
                expected: BLE_LOOPBACK_PROTOCOL_VERSION,
                actual: WireVersion::new(2),
            })
        );
        assert_eq!(
            LoopbackPacket::decode(&[1, 99, 0]),
            Err(LoopbackError::InvalidCommand {
                code: crate::InvalidWireCommand::new(99),
            })
        );
    }

    #[test]
    fn rejects_payloads_that_exceed_the_ble_budget() {
        let payload = [0_u8; MAX_LOOPBACK_PAYLOAD_BYTES + 1];

        assert_eq!(
            LoopbackPacket::new(WireCommand::Status, &payload),
            Err(LoopbackError::PayloadTooLong {
                len: MAX_LOOPBACK_PAYLOAD_BYTES + 1,
                max: MAX_LOOPBACK_PAYLOAD_BYTES,
            })
        );
    }

    #[test]
    fn formats_loopback_errors_for_humans() {
        assert_eq!(
            format!("{}", LoopbackError::FrameTooShort),
            "frame too short"
        );
        assert_eq!(
            format!(
                "{}",
                LoopbackError::InvalidVersion {
                    expected: BLE_LOOPBACK_PROTOCOL_VERSION,
                    actual: WireVersion::new(2),
                }
            ),
            "invalid protocol version: expected 1, got 2"
        );
        assert_eq!(
            format!(
                "{}",
                LoopbackError::InvalidCommand {
                    code: crate::InvalidWireCommand::new(99),
                }
            ),
            "invalid command code: 99"
        );
        assert_eq!(
            format!("{}", LoopbackError::PayloadTooLong { len: 17, max: 16 }),
            "payload too long: 17 bytes (max 16)"
        );
        assert_eq!(
            format!(
                "{}",
                LoopbackError::BufferTooShort {
                    len: 4,
                    required: 7,
                }
            ),
            "buffer too short: 4 bytes (need 7)"
        );
    }

    #[test]
    fn handle_loopback_frame_echoes_ping_status_and_rejects_invalid_frames() {
        use super::handle_loopback_frame;

        let ping = LoopbackPacket::new(WireCommand::Ping, &[]).expect("ping");
        let (bytes, len) = ping.encode();
        let (response, response_len) =
            handle_loopback_frame(&bytes[..len], 1234).expect("ping response");
        assert_eq!(&response[..response_len], &bytes[..len]);

        let status = LoopbackPacket::new(WireCommand::Status, &[]).expect("status");
        let (bytes, len) = status.encode();
        let (response, response_len) =
            handle_loopback_frame(&bytes[..len], 0x0102_0304_0506_0708).expect("status response");
        assert_eq!(
            response[..response_len],
            [1, u8::from(WireCommand::Status), 8, 8, 7, 6, 5, 4, 3, 2, 1]
        );

        assert!(handle_loopback_frame(&[9, 1, 0], 0).is_err());
    }

    #[test]
    fn copy_payload_no_runtime_truncates_safely_when_payload_exceeds_capacity() {
        let mut response = [0xaa_u8; MAX_LOOPBACK_FRAME_BYTES];
        let oversized = [0x55_u8; MAX_LOOPBACK_PAYLOAD_BYTES + 8];
        super::copy_payload_no_runtime(&mut response, &oversized);

        assert_eq!(
            &response[..MIN_WIRE_FRAME_BYTES],
            &[0xaa; MIN_WIRE_FRAME_BYTES]
        );
        assert_eq!(
            &response[MIN_WIRE_FRAME_BYTES..],
            &[0x55; MAX_LOOPBACK_PAYLOAD_BYTES]
        );
    }
}
