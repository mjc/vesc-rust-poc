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
        self.bytes.get(..self.len).unwrap_or(&self.bytes)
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
            if self.len < limit
                && let Some(slot) = self.bytes.get_mut(self.len)
            {
                *slot = byte;
                self.len += 1;
            } else {
                self.truncated = true;
            }
        }
        if let Some(terminator) = self.bytes.get_mut(self.len.min(limit)) {
            *terminator = 0;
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
        if let Some(slice) = digits.get(first..) {
            self.write_bytes(slice);
        }
    }

    /// Append one unsigned 32-bit integer as allocation-free base-10 ASCII.
    pub fn write_u32(&mut self, mut value: u32) {
        let mut buf = [0_u8; 10];
        let mut pos = buf.len();
        loop {
            pos = pos.saturating_sub(1);
            if let Some(slot) = buf.get_mut(pos) {
                *slot = b'0' + u8::try_from(value % 10).unwrap_or(0);
            }
            value /= 10;
            if value == 0 {
                break;
            }
        }
        if let Some(slice) = buf.get(pos..) {
            self.write_bytes(slice);
        }
    }

    /// Append one signed 32-bit integer as allocation-free base-10 ASCII.
    pub fn write_i32(&mut self, value: i32) {
        if value < 0 {
            self.write_bytes(b"-");
        }
        self.write_u32(value.unsigned_abs());
    }

    /// Append one unsigned 32-bit integer as allocation-free lowercase `0x`-prefixed hexadecimal.
    pub fn write_hex(&mut self, value: u32) {
        let mut buf = [0_u8; 10];
        buf[0] = b'0';
        buf[1] = b'x';
        for (index, slot) in buf[2..].iter_mut().enumerate() {
            let shift = 28 - (index * 4);
            let nibble = u8::try_from((value >> shift) & 0x0f).unwrap_or(0);
            *slot = if nibble < 10 {
                b'0' + nibble
            } else {
                b'a' + (nibble - 10)
            };
        }
        self.write_bytes(&buf);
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
