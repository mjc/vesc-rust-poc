//! Allocation-free wire helpers for the no-actuation control-loop example.

use crate::buffer::{LeReader, LeWriter};

/// Command byte that changes the signed setpoint.
pub const SETPOINT_COMMAND: u8 = 1;
/// Command byte that reads the shared control-loop state.
pub const STATUS_COMMAND: u8 = 2;
/// Encoded response size for [`ControlLoopStatus`].
pub const STATUS_BYTES: usize = 11;

/// Error returned by the bounded control-loop wire codec.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommandError {
    /// The command byte is not part of this example protocol.
    UnknownCommand,
    /// The command or response did not contain exactly the required bytes.
    InvalidLength,
    /// The response buffer is too short for the requested response.
    ResponseTooShort,
    /// A response did not carry the expected command byte.
    UnexpectedResponse,
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for CommandError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::UnknownCommand => "unknown control-loop command",
            Self::InvalidLength => "invalid control-loop frame length",
            Self::ResponseTooShort => "control-loop response buffer too short",
            Self::UnexpectedResponse => "unexpected control-loop response command",
        })
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for CommandError {}

/// Owned status returned by the control-loop example's wire protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlLoopStatus {
    setpoint: i16,
    sampled_input: i16,
    output: i16,
    tick_count: u32,
}

impl ControlLoopStatus {
    /// Construct a control-loop status payload from its typed fields.
    #[must_use]
    pub const fn new(setpoint: i16, sampled_input: i16, output: i16, tick_count: u32) -> Self {
        Self {
            setpoint,
            sampled_input,
            output,
            tick_count,
        }
    }

    /// Encode this status response into `out` (`STATUS_BYTES`), returning written bytes.
    ///
    /// # Errors
    ///
    /// Returns [`CommandError::ResponseTooShort`] when `out.len() < STATUS_BYTES`.
    #[must_use = "encoding returns the written length or error"]
    pub fn encode_into(&self, out: &mut [u8]) -> Result<usize, CommandError> {
        if out.len() < STATUS_BYTES {
            return Err(CommandError::ResponseTooShort);
        }
        let mut writer = LeWriter::new(out);
        let err = |_| CommandError::ResponseTooShort;
        writer.write_u8(STATUS_COMMAND).map_err(err)?;
        writer.write_i16(self.setpoint).map_err(err)?;
        writer.write_i16(self.sampled_input).map_err(err)?;
        writer.write_i16(self.output).map_err(err)?;
        writer.write_u32(self.tick_count).map_err(err)?;
        Ok(writer.written())
    }

    /// Encode this status response into a fixed 11-byte little-endian array.
    #[must_use]
    pub fn encode(&self) -> [u8; STATUS_BYTES] {
        let mut out = [0_u8; STATUS_BYTES];
        let _ = self.encode_into(&mut out);
        out
    }

    /// Decode one status response without allocating or retaining firmware data.
    ///
    /// # Errors
    ///
    /// Returns [`CommandError::InvalidLength`] for a response with the wrong
    /// size and [`CommandError::UnexpectedResponse`] for a different command.
    pub fn decode(response: &[u8]) -> Result<Self, CommandError> {
        if response.len() != STATUS_BYTES {
            return Err(CommandError::InvalidLength);
        }
        let mut reader = LeReader::new(response);
        let status = reader.read_u8().map_err(|_| CommandError::InvalidLength)?;
        if status != STATUS_COMMAND {
            return Err(CommandError::UnexpectedResponse);
        }
        let setpoint = reader.read_i16().map_err(|_| CommandError::InvalidLength)?;
        let sampled_input = reader.read_i16().map_err(|_| CommandError::InvalidLength)?;
        let output = reader.read_i16().map_err(|_| CommandError::InvalidLength)?;
        let tick_count = reader.read_u32().map_err(|_| CommandError::InvalidLength)?;
        Ok(Self {
            setpoint,
            sampled_input,
            output,
            tick_count,
        })
    }

    /// Return the requested setpoint.
    #[must_use]
    pub const fn setpoint(self) -> i16 {
        self.setpoint
    }

    /// Return the synthetic sampled input.
    #[must_use]
    pub const fn sampled_input(self) -> i16 {
        self.sampled_input
    }

    /// Return the computed, non-actuating output.
    #[must_use]
    pub const fn output(self) -> i16 {
        self.output
    }

    /// Return the number of completed loop ticks reported by firmware.
    #[must_use]
    pub const fn tick_count(self) -> u32 {
        self.tick_count
    }
}

/// Encode a setpoint command for the control-loop callback.
#[must_use]
pub const fn encode_setpoint_command(setpoint: i16) -> [u8; 3] {
    let [low, high] = setpoint.to_le_bytes();
    [SETPOINT_COMMAND, low, high]
}

/// Encode a status request for the control-loop callback.
#[must_use]
pub const fn encode_status_command() -> [u8; 1] {
    [STATUS_COMMAND]
}

#[cfg(test)]
mod tests {
    use super::{
        CommandError, ControlLoopStatus, SETPOINT_COMMAND, STATUS_BYTES, STATUS_COMMAND,
        encode_setpoint_command, encode_status_command,
    };

    #[test]
    fn codec_round_trips_commands_and_status() {
        assert_eq!(encode_setpoint_command(-100), [SETPOINT_COMMAND, 156, 255]);
        assert_eq!(encode_status_command(), [STATUS_COMMAND]);

        let expected = ControlLoopStatus::new(-100, 50, -150, 42);
        let response = expected.encode();
        let status = ControlLoopStatus::decode(&response).expect("status");
        assert_eq!(status, expected);
        assert_eq!(status.setpoint(), -100);
        assert_eq!(status.sampled_input(), 50);
        assert_eq!(status.output(), -150);
        assert_eq!(status.tick_count(), 42);

        assert_eq!(
            expected.encode_into(&mut [0_u8; STATUS_BYTES - 1]),
            Err(CommandError::ResponseTooShort)
        );
    }

    #[test]
    fn codec_rejects_invalid_responses() {
        assert_eq!(
            ControlLoopStatus::decode(&[STATUS_COMMAND]),
            Err(CommandError::InvalidLength)
        );
        let mut response = ControlLoopStatus::new(0, 0, 0, 0).encode();
        response[0] = SETPOINT_COMMAND;
        assert_eq!(
            ControlLoopStatus::decode(&response),
            Err(CommandError::UnexpectedResponse)
        );
    }
}
