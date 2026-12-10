use super::numeric::{float16_auto_bits, float32_auto_bits, saturating_round_f32_to_i16};

/// Fixed-capacity writer using VESC's incrementing-index overflow convention.
///
/// Writes past the physical buffer are discarded while the logical length keeps
/// advancing, matching firmware helpers that increment their output index after
/// every attempted byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedBuffer<const N: usize> {
    bytes: [u8; N],
    len: usize,
}

impl<const N: usize> FixedBuffer<N> {
    /// Build an empty zero-filled buffer.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            bytes: [0; N],
            len: 0,
        }
    }

    /// Append one byte.
    #[inline]
    pub fn push(&mut self, value: u8) {
        if let Some(slot) = self.bytes.get_mut(self.len) {
            *slot = value;
        }
        self.len = self.len.saturating_add(1);
    }

    /// Append every byte from a slice.
    #[inline]
    pub fn extend(&mut self, values: &[u8]) {
        extend_incrementing(&mut self.bytes, &mut self.len, values);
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
        self.bytes.get(..self.len).unwrap_or(&self.bytes)
    }

    fn as_bytes_mut(&mut self) -> &mut [u8] {
        let len = self.len.min(N);
        self.bytes.get_mut(..len).unwrap_or_default()
    }

    /// Return the logical number of attempted bytes, including overflow writes.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Return whether no writes have been attempted.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Return the physical capacity remaining for stored bytes.
    #[must_use]
    pub const fn remaining(&self) -> usize {
        N.saturating_sub(self.len)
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
fn extend_incrementing(buffer: &mut [u8], len: &mut usize, values: &[u8]) {
    for &value in values {
        if let Some(slot) = buffer.get_mut(*len) {
            *slot = value;
        }
        *len = len.saturating_add(1);
    }
}

impl<const N: usize> Default for FixedBuffer<N> {
    fn default() -> Self {
        Self::new()
    }
}
