//! Bounded, allocation-free firmware logging.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::fmt;

/// Failure reported when a bounded log cannot be sent to firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogError {
    /// The fixed buffer overflowed; no partial message was sent.
    Truncated,
    /// The payload contains a NUL byte and cannot be sent as a C string.
    InteriorNul,
    /// The target firmware does not expose its logging slot.
    Unsupported,
}

impl_error!(LogError {
    Truncated => "firmware log message exceeds its fixed buffer",
    InteriorNul => "firmware log message contains an interior NUL byte",
    Unsupported => "firmware logging is unavailable",
});

/// A fixed-capacity log message that never allocates.
pub struct FirmwareLog<const CAPACITY: usize> {
    bytes: [u8; CAPACITY],
    len: usize,
    truncated: bool,
    interior_nul: bool,
}

impl<const CAPACITY: usize> FirmwareLog<CAPACITY> {
    /// Create an empty log. One byte is reserved for the firmware C terminator.
    ///
    /// `CAPACITY` must be at least 1; zero-capacity logs are rejected at
    /// compile time.
    #[must_use]
    pub const fn new() -> Self {
        const {
            assert!(
                CAPACITY > 0,
                "FirmwareLog capacity must be at least 1 for the NUL terminator"
            );
        }
        Self {
            bytes: [0; CAPACITY],
            len: 0,
            truncated: false,
            interior_nul: false,
        }
    }

    /// Return the bytes currently buffered, excluding the C terminator.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }

    /// Return whether input exceeded the fixed message capacity.
    #[must_use]
    pub const fn is_truncated(&self) -> bool {
        self.truncated
    }

    /// Append bytes, retaining the prefix that fits in the fixed buffer.
    pub fn write_bytes(&mut self, bytes: &[u8]) {
        let limit = CAPACITY.saturating_sub(1);
        for &byte in bytes {
            if byte == 0 {
                self.interior_nul = true;
                continue;
            }
            if self.len < limit {
                self.bytes[self.len] = byte;
                self.len += 1;
            } else {
                self.truncated = true;
            }
        }
        if CAPACITY != 0 {
            self.bytes[self.len.min(CAPACITY - 1)] = 0;
        }
    }

    /// Append one byte value as allocation-free base-10 ASCII.
    pub fn write_u8_decimal(&mut self, value: u8) {
        let digits = [
            b'0' + value / 100,
            b'0' + value / 10 % 10,
            b'0' + value % 10,
        ];
        let first = usize::from(value < 100) + usize::from(value < 10);
        self.write_bytes(&digits[first..]);
    }

    /// Send the complete message through firmware's constant `%s` path.
    pub fn flush(&self, _effects: &crate::FirmwareEffects) -> Result<usize, LogError> {
        if self.truncated {
            return Err(LogError::Truncated);
        }
        if self.interior_nul {
            return Err(LogError::InteriorNul);
        }
        // SAFETY: `FirmwareLog::new` enforces `CAPACITY > 0` at compile time,
        // and `bytes` is zero-initialized with `bytes[len]` kept as `0` after
        // every write, so `self.bytes` is always NUL-terminated.
        let sent = unsafe { crate::ffi::printf_data(self.bytes.as_ptr().cast()) };
        if sent {
            Ok(self.len)
        } else {
            Err(LogError::Unsupported)
        }
    }
}

impl<const CAPACITY: usize> Default for FirmwareLog<CAPACITY> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const CAPACITY: usize> fmt::Write for FirmwareLog<CAPACITY> {
    fn write_str(&mut self, value: &str) -> fmt::Result {
        self.write_bytes(value.as_bytes());
        Ok(())
    }
}
