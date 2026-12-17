use super::numeric::{float16_auto_bits, float32_auto_bits, saturating_round_f32_to_i16};

/// Fixed-capacity writer using VESC's incrementing-index overflow convention.
///
/// Writes past the physical buffer are discarded while the attempted length
/// keeps advancing, matching firmware helpers that increment their output index
/// after every attempted byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedBuffer<const N: usize> {
    bytes: [u8; N],
    state: BufferState,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BufferState {
    Fitting(usize),
    Overflowed { attempted: usize },
}

/// Error returned when a [`FixedBuffer`] has discarded bytes due to overflow.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Overflow {
    /// Physical capacity of the buffer.
    pub capacity: usize,
    /// Number of bytes stored in the buffer.
    pub stored_len: usize,
    /// Number of bytes attempted, saturating at `usize::MAX`.
    pub attempted_len: usize,
}

impl core::fmt::Display for Overflow {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "fixed buffer overflow: stored {} of {} bytes after {} attempted",
            self.stored_len, self.capacity, self.attempted_len
        )
    }
}

impl core::error::Error for Overflow {}

impl<const N: usize> FixedBuffer<N> {
    /// Build an empty zero-filled buffer.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            bytes: [0; N],
            state: BufferState::Fitting(0),
        }
    }

    /// Append one byte.
    #[inline]
    pub fn push(&mut self, value: u8) {
        let len = self.stored_len();
        if let Some(slot) = self.bytes.get_mut(len) {
            *slot = value;
            self.state = BufferState::Fitting(len.saturating_add(1));
        } else {
            self.state = BufferState::Overflowed {
                attempted: self.attempted_len().saturating_add(1),
            };
        }
    }

    /// Append every byte from a slice.
    #[inline]
    pub fn extend(&mut self, values: &[u8]) {
        extend_incrementing(&mut self.bytes, &mut self.state, values);
    }

    /// Append a slice padded or truncated to exactly `LEN` logical bytes.
    #[inline]
    pub fn extend_fixed<const LEN: usize>(&mut self, value: &[u8]) {
        let copied = value.len().min(LEN);
        self.extend(value.get(..copied).unwrap_or_default());
        for _ in copied..LEN {
            self.push(0);
        }
    }

    /// Append a big-endian unsigned 16-bit integer.
    #[inline]
    pub fn push_u16(&mut self, value: u16) {
        self.extend(&value.to_be_bytes());
    }

    /// Append a big-endian signed 16-bit integer.
    #[inline]
    pub fn push_i16(&mut self, value: i16) {
        self.extend(&value.to_be_bytes());
    }

    /// Append a big-endian unsigned 32-bit integer.
    #[inline]
    pub fn push_u32(&mut self, value: u32) {
        self.extend(&value.to_be_bytes());
    }

    /// Append VESC's automatic 32-bit float representation.
    #[inline]
    pub fn push_float32_auto(&mut self, value: f32) {
        self.push_u32(float32_auto_bits(value));
    }

    /// Append VESC's automatic 16-bit float representation.
    #[inline]
    pub fn push_float16_auto(&mut self, value: f32) {
        self.push_u16(float16_auto_bits(value));
    }

    /// Append a scaled, rounded, saturating signed 16-bit value.
    #[inline]
    pub fn push_scaled_i16(&mut self, value: f32, scale: f32) {
        self.push_i16(saturating_round_f32_to_i16(value * scale));
    }

    /// Return the physically stored prefix.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        self.bytes.get(..self.stored_len()).unwrap_or(&self.bytes)
    }

    fn as_bytes_mut(&mut self) -> &mut [u8] {
        let len = self.stored_len();
        self.bytes.get_mut(..len).unwrap_or_default()
    }

    /// Return the physically stored number of bytes.
    #[must_use]
    pub const fn stored_len(&self) -> usize {
        match self.state {
            BufferState::Fitting(len) => len,
            BufferState::Overflowed { .. } => N,
        }
    }

    /// Return the logical number of attempted bytes, including overflow writes.
    #[must_use]
    pub const fn attempted_len(&self) -> usize {
        match self.state {
            BufferState::Fitting(len) => len,
            BufferState::Overflowed { attempted } => attempted,
        }
    }

    /// Return whether any attempted byte exceeded the physical capacity.
    #[must_use]
    pub const fn is_overflowed(&self) -> bool {
        match self.state {
            BufferState::Fitting(_) => false,
            BufferState::Overflowed { .. } => true,
        }
    }

    /// Return the attempted byte count for firmware compatibility.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.attempted_len()
    }

    /// Return whether no writes have been attempted.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.attempted_len() == 0
    }

    /// Return the physical capacity remaining for stored bytes.
    #[must_use]
    pub const fn remaining(&self) -> usize {
        N.saturating_sub(self.stored_len())
    }

    /// Return the stored bytes, or an error if any bytes overflowed the buffer.
    ///
    /// # Errors
    ///
    /// Returns [`Overflow`] when one or more written bytes did not fit within `N`.
    pub fn finish(&self) -> Result<&[u8], Overflow> {
        if self.is_overflowed() {
            Err(Overflow {
                capacity: N,
                stored_len: self.stored_len(),
                attempted_len: self.attempted_len(),
            })
        } else {
            Ok(self.as_bytes())
        }
    }

    /// Replace one physically stored byte within [`Self::as_bytes`].
    #[must_use]
    pub fn set(&mut self, index: usize, value: u8) -> bool {
        self.as_bytes_mut().get_mut(index).is_some_and(|slot| {
            *slot = value;
            true
        })
    }

    /// Consume the writer and return its entire fixed-capacity storage.
    #[must_use]
    pub const fn into_bytes(self) -> [u8; N] {
        self.bytes
    }
}

#[inline(never)]
fn extend_incrementing(buffer: &mut [u8], state: &mut BufferState, values: &[u8]) {
    for &value in values {
        let stored_len = match *state {
            BufferState::Fitting(len) => len,
            BufferState::Overflowed { .. } => buffer.len(),
        };
        let attempted_len = match *state {
            BufferState::Fitting(len) => len,
            BufferState::Overflowed { attempted } => attempted,
        };
        if let Some(slot) = buffer.get_mut(stored_len) {
            *slot = value;
            *state = BufferState::Fitting(stored_len.saturating_add(1));
        } else {
            *state = BufferState::Overflowed {
                attempted: attempted_len.saturating_add(1),
            };
        }
    }
}

impl<const N: usize> Default for FixedBuffer<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{BufferState, FixedBuffer};

    #[test]
    fn attempted_length_stays_saturated_after_extreme_writes() {
        let mut buffer = FixedBuffer {
            bytes: [0; 1],
            state: BufferState::Overflowed {
                attempted: usize::MAX,
            },
        };

        buffer.push(0xff);

        assert_eq!(buffer.stored_len(), 1);
        assert_eq!(buffer.attempted_len(), usize::MAX);
        assert!(buffer.is_overflowed());
    }
}
