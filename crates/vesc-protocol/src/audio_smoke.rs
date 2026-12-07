//! Allocation-free wire helpers for the restrained FOC-audio smoke test.

use crate::buffer::LeReader;

/// Command byte requesting one fixed, short FOC-audio beep.
pub const BEEP_COMMAND: u8 = 0xa0;
/// Encoded response size for [`BeepResponse`].
pub const BEEP_RESPONSE_BYTES: usize = 2;

crate::wire_enum! {
    /// Device result for the fixed short-beep request.
    pub enum BeepStatus {
        /// Firmware accepted the beep request.
        Played = 0,
        /// The loaded firmware does not expose FOC audio.
        Unavailable = 1,
        /// Firmware rejected the checked request.
        Rejected = 2,
    }
}

/// Owned response returned by the audio smoke command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BeepResponse {
    status: BeepStatus,
}

impl BeepResponse {
    /// Decode one fixed-size audio smoke response.
    ///
    /// # Errors
    ///
    /// Returns an error for the wrong length, command byte, or status byte.
    pub fn decode(response: &[u8]) -> Result<Self, BeepResponseError> {
        if response.len() != BEEP_RESPONSE_BYTES {
            return Err(BeepResponseError::InvalidLength);
        }
        let mut reader = LeReader::new(response);
        let command = reader
            .read_u8()
            .map_err(|_| BeepResponseError::InvalidLength)?;
        if command != BEEP_COMMAND {
            return Err(BeepResponseError::UnexpectedCommand);
        }
        let status = reader
            .read_u8()
            .map_err(|_| BeepResponseError::InvalidLength)?;
        let status = BeepStatus::from_wire_id(status).ok_or(BeepResponseError::UnknownStatus)?;
        Ok(Self { status })
    }

    /// Return the reported device result.
    #[must_use]
    pub const fn status(self) -> BeepStatus {
        self.status
    }
}

/// Error returned for malformed audio smoke responses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BeepResponseError {
    /// The response did not contain exactly two bytes.
    InvalidLength,
    /// The response used another command byte.
    UnexpectedCommand,
    /// The response carried an unknown status byte.
    UnknownStatus,
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for BeepResponseError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::InvalidLength => "invalid beep response length",
            Self::UnexpectedCommand => "unexpected beep response command",
            Self::UnknownStatus => "unknown beep response status",
        })
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for BeepResponseError {}

/// Encode the fixed short-beep request.
#[must_use]
pub const fn encode_beep_command() -> [u8; 1] {
    [BEEP_COMMAND]
}

/// Encode one device result for the fixed short-beep request.
#[must_use]
pub const fn encode_beep_response(status: BeepStatus) -> [u8; BEEP_RESPONSE_BYTES] {
    [BEEP_COMMAND, status.id()]
}

#[cfg(test)]
mod tests {
    use super::{
        BEEP_COMMAND, BeepResponse, BeepResponseError, BeepStatus, encode_beep_command,
        encode_beep_response,
    };

    #[test]
    fn codec_round_trips_the_fixed_beep_command_and_statuses() {
        assert_eq!(encode_beep_command(), [BEEP_COMMAND]);
        for status in [
            BeepStatus::Played,
            BeepStatus::Unavailable,
            BeepStatus::Rejected,
        ] {
            let encoded = encode_beep_response(status);
            assert_eq!(
                BeepResponse::decode(&encoded).map(BeepResponse::status),
                Ok(status)
            );
        }
    }

    #[test]
    fn codec_rejects_malformed_responses() {
        assert_eq!(
            BeepResponse::decode(&[BEEP_COMMAND]),
            Err(BeepResponseError::InvalidLength)
        );
        assert_eq!(
            BeepResponse::decode(&[0, 0]),
            Err(BeepResponseError::UnexpectedCommand)
        );
        assert_eq!(
            BeepResponse::decode(&[BEEP_COMMAND, 3]),
            Err(BeepResponseError::UnknownStatus)
        );
    }
}
