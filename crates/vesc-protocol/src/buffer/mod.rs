//! VESC firmware buffer-compatible primitive encoders and checked endian slice cursors.

mod cursor;
mod fixed;
mod numeric;

pub use cursor::{
    BeReader, BeWriter, LeReader, LeWriter, append_float32_auto, append_i16, append_i32, append_u8,
    append_u16, append_u32, read_float32_auto, read_i32, read_u32,
};
pub use fixed::{FixedBuffer, Overflow};
pub use numeric::{
    float16_auto_bits, float32_auto_bits, saturating_round_f32_to_i16, saturating_trunc_f32_to_i16,
    saturating_trunc_f32_to_u8, saturating_trunc_f32_to_u32, truncating_u64_to_u32,
};

/// Error returned when a checked slice cursor lacks enough bytes for an operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CursorError {
    remaining: usize,
    needed: usize,
}

impl CursorError {
    /// Construct a cursor error from the remaining byte count and requested width.
    #[must_use]
    pub const fn new(remaining: usize, needed: usize) -> Self {
        Self { remaining, needed }
    }

    /// Remaining unread or unwritten bytes available in the cursor.
    #[must_use]
    pub const fn remaining(self) -> usize {
        self.remaining
    }

    /// Number of bytes required by the failed operation.
    #[must_use]
    pub const fn needed(self) -> usize {
        self.needed
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for CursorError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "buffer cursor out of bounds: {} byte(s) remaining, need {}",
            self.remaining, self.needed
        )
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for CursorError {}

/// Error returned when decoding a strict `0 | 1` wire boolean from a cursor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReadBoolError {
    /// The cursor had no bytes remaining.
    Eof(CursorError),
    /// The wire byte was neither `0` nor `1`.
    InvalidValue(u8),
}

impl From<CursorError> for ReadBoolError {
    fn from(error: CursorError) -> Self {
        Self::Eof(error)
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for ReadBoolError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Eof(error) => core::fmt::Display::fmt(error, f),
            Self::InvalidValue(value) => write!(f, "invalid wire boolean byte: {value}"),
        }
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for ReadBoolError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Eof(error) => Some(error),
            Self::InvalidValue(_) => None,
        }
    }
}

/// Decode a strict `0 | 1` wire boolean byte.
#[must_use]
pub const fn decode_wire_bool(byte: u8) -> Option<bool> {
    match byte {
        0 => Some(false),
        1 => Some(true),
        _ => None,
    }
}

/// Return a wire flag mask only when its condition is active.
#[must_use]
pub const fn flag_if(condition: bool, mask: u8) -> u8 {
    if condition { mask } else { 0 }
}

#[cfg(test)]
mod tests;
