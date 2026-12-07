//! VESC firmware buffer-compatible primitive encoders and checked endian slice cursors.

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

#[derive(Debug, Clone, Copy)]
struct SliceReader<'a> {
    buf: &'a [u8],
}

impl<'a> SliceReader<'a> {
    const fn new(buf: &'a [u8]) -> Self {
        Self { buf }
    }

    const fn remaining(&self) -> usize {
        self.buf.len()
    }

    const fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }

    const fn rest(&self) -> &'a [u8] {
        self.buf
    }

    fn read_array<const N: usize>(&mut self) -> Result<[u8; N], CursorError> {
        let Some((head, tail)) = self.buf.split_first_chunk::<N>() else {
            return Err(CursorError::new(self.buf.len(), N));
        };
        self.buf = tail;
        Ok(*head)
    }

    fn read_slice(&mut self, len: usize) -> Result<&'a [u8], CursorError> {
        let Some((head, tail)) = self.buf.split_at_checked(len) else {
            return Err(CursorError::new(self.buf.len(), len));
        };
        self.buf = tail;
        Ok(head)
    }

    fn read_u8(&mut self) -> Result<u8, CursorError> {
        let [byte] = self.read_array::<1>()?;
        Ok(byte)
    }

    fn read_i8(&mut self) -> Result<i8, CursorError> {
        Ok(i8::from_le_bytes(self.read_array::<1>()?))
    }

    fn read_bool(&mut self) -> Result<bool, ReadBoolError> {
        let byte = self.read_u8()?;
        decode_wire_bool(byte).ok_or(ReadBoolError::InvalidValue(byte))
    }
}

#[derive(Debug)]
struct SliceWriter<'a> {
    buf: &'a mut [u8],
    written: usize,
}

impl<'a> SliceWriter<'a> {
    const fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, written: 0 }
    }

    const fn remaining(&self) -> usize {
        self.buf.len()
    }

    const fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }

    const fn written(&self) -> usize {
        self.written
    }

    fn write_array<const N: usize>(&mut self, bytes: [u8; N]) -> Result<(), CursorError> {
        if self.buf.len() < N {
            return Err(CursorError::new(self.buf.len(), N));
        }
        let buf = core::mem::take(&mut self.buf);
        let Some((head, tail)) = buf.split_first_chunk_mut::<N>() else {
            return Err(CursorError::new(0, N));
        };
        *head = bytes;
        self.buf = tail;
        self.written = self.written.saturating_add(N);
        Ok(())
    }

    fn write_bytes(&mut self, src: &[u8]) -> Result<(), CursorError> {
        let len = src.len();
        if self.buf.len() < len {
            return Err(CursorError::new(self.buf.len(), len));
        }
        let buf = core::mem::take(&mut self.buf);
        let Some((head, tail)) = buf.split_at_mut_checked(len) else {
            return Err(CursorError::new(0, len));
        };
        for (dst, &byte) in head.iter_mut().zip(src) {
            *dst = byte;
        }
        self.buf = tail;
        self.written = self.written.saturating_add(len);
        Ok(())
    }
}

macro_rules! define_reader {
    (
        $(#[$meta:meta])*
        pub struct $name:ident => $from_bytes:ident;
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy)]
        pub struct $name<'a>(SliceReader<'a>);

        impl<'a> $name<'a> {
            /// Create a checked cursor over `bytes`.
            #[must_use]
            pub const fn new(bytes: &'a [u8]) -> Self {
                Self(SliceReader::new(bytes))
            }

            /// Return the number of unread bytes remaining.
            #[must_use]
            pub const fn remaining(&self) -> usize {
                self.0.remaining()
            }

            /// Return whether all input bytes have been consumed.
            #[must_use]
            pub const fn is_empty(&self) -> bool {
                self.0.is_empty()
            }

            /// Borrow the remaining unread slice without advancing.
            #[must_use]
            pub const fn rest(&self) -> &'a [u8] {
                self.0.rest()
            }

            /// Read a fixed-size byte array and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] when fewer than `N` bytes remain.
            pub fn read_array<const N: usize>(&mut self) -> Result<[u8; N], CursorError> {
                self.0.read_array::<N>()
            }

            /// Read a subslice of `len` bytes and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] when fewer than `len` bytes remain.
            pub fn read_slice(&mut self, len: usize) -> Result<&'a [u8], CursorError> {
                self.0.read_slice(len)
            }

            /// Read one `u8` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] at EOF.
            pub fn read_u8(&mut self) -> Result<u8, CursorError> {
                self.0.read_u8()
            }

            /// Read one `i8` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] at EOF.
            pub fn read_i8(&mut self) -> Result<i8, CursorError> {
                self.0.read_i8()
            }

            /// Read a strict `0 | 1` boolean byte and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`ReadBoolError::Eof`] at EOF or [`ReadBoolError::InvalidValue`] for values other than `0 | 1`.
            pub fn read_bool(&mut self) -> Result<bool, ReadBoolError> {
                self.0.read_bool()
            }

            /// Read one `u16` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] when fewer than two bytes remain.
            pub fn read_u16(&mut self) -> Result<u16, CursorError> {
                Ok(u16::$from_bytes(self.0.read_array::<2>()?))
            }

            /// Read one `i16` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] when fewer than two bytes remain.
            pub fn read_i16(&mut self) -> Result<i16, CursorError> {
                Ok(i16::$from_bytes(self.0.read_array::<2>()?))
            }

            /// Read one `u32` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] when fewer than four bytes remain.
            pub fn read_u32(&mut self) -> Result<u32, CursorError> {
                Ok(u32::$from_bytes(self.0.read_array::<4>()?))
            }

            /// Read one `i32` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] when fewer than four bytes remain.
            pub fn read_i32(&mut self) -> Result<i32, CursorError> {
                Ok(i32::$from_bytes(self.0.read_array::<4>()?))
            }

            /// Read one `u64` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] when fewer than eight bytes remain.
            pub fn read_u64(&mut self) -> Result<u64, CursorError> {
                Ok(u64::$from_bytes(self.0.read_array::<8>()?))
            }

            /// Read one `i64` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] when fewer than eight bytes remain.
            pub fn read_i64(&mut self) -> Result<i64, CursorError> {
                Ok(i64::$from_bytes(self.0.read_array::<8>()?))
            }

            /// Read one IEEE-754 `f32` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] when fewer than four bytes remain.
            pub fn read_f32(&mut self) -> Result<f32, CursorError> {
                Ok(f32::$from_bytes(self.0.read_array::<4>()?))
            }
        }
    };
}

macro_rules! define_writer {
    (
        $(#[$meta:meta])*
        pub struct $name:ident => $to_bytes:ident;
    ) => {
        $(#[$meta])*
        #[derive(Debug)]
        pub struct $name<'a>(SliceWriter<'a>);

        impl<'a> $name<'a> {
            /// Create a checked cursor writing into `out`.
            #[must_use]
            pub const fn new(out: &'a mut [u8]) -> Self {
                Self(SliceWriter::new(out))
            }

            /// Return the remaining writable capacity in bytes.
            #[must_use]
            pub const fn remaining(&self) -> usize {
                self.0.remaining()
            }

            /// Return whether no writable capacity remains.
            #[must_use]
            pub const fn is_empty(&self) -> bool {
                self.0.is_empty()
            }

            /// Return the total number of bytes written through this cursor.
            #[must_use]
            pub const fn written(&self) -> usize {
                self.0.written()
            }

            /// Write a byte slice and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] without advancing if remaining space is smaller than `bytes.len()`.
            pub fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), CursorError> {
                self.0.write_bytes(bytes)
            }

            /// Write one `u8` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] if no space remains.
            pub fn write_u8(&mut self, value: u8) -> Result<(), CursorError> {
                self.0.write_array([value])
            }

            /// Write one `i8` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] if no space remains.
            pub fn write_i8(&mut self, value: i8) -> Result<(), CursorError> {
                self.0.write_array(value.$to_bytes())
            }

            /// Write a `bool` as `0_u8` or `1_u8` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] if no space remains.
            pub fn write_bool(&mut self, value: bool) -> Result<(), CursorError> {
                self.write_u8(u8::from(value))
            }

            /// Write one `u16` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] if fewer than two bytes remain.
            pub fn write_u16(&mut self, value: u16) -> Result<(), CursorError> {
                self.0.write_array(value.$to_bytes())
            }

            /// Write one `i16` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] if fewer than two bytes remain.
            pub fn write_i16(&mut self, value: i16) -> Result<(), CursorError> {
                self.0.write_array(value.$to_bytes())
            }

            /// Write one `u32` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] if fewer than four bytes remain.
            pub fn write_u32(&mut self, value: u32) -> Result<(), CursorError> {
                self.0.write_array(value.$to_bytes())
            }

            /// Write one `i32` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] if fewer than four bytes remain.
            pub fn write_i32(&mut self, value: i32) -> Result<(), CursorError> {
                self.0.write_array(value.$to_bytes())
            }

            /// Write one `u64` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] if fewer than eight bytes remain.
            pub fn write_u64(&mut self, value: u64) -> Result<(), CursorError> {
                self.0.write_array(value.$to_bytes())
            }

            /// Write one `i64` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] if fewer than eight bytes remain.
            pub fn write_i64(&mut self, value: i64) -> Result<(), CursorError> {
                self.0.write_array(value.$to_bytes())
            }

            /// Write one IEEE-754 `f32` and advance the cursor.
            ///
            /// # Errors
            ///
            /// Returns [`CursorError`] if fewer than four bytes remain.
            pub fn write_f32(&mut self, value: f32) -> Result<(), CursorError> {
                self.0.write_array(value.$to_bytes())
            }
        }
    };
}

define_reader! {
    /// Checked little-endian slice-advancing reader.
    pub struct LeReader => from_le_bytes;
}

define_reader! {
    /// Checked big-endian slice-advancing reader.
    pub struct BeReader => from_be_bytes;
}

define_writer! {
    /// Checked little-endian slice-advancing writer.
    pub struct LeWriter => to_le_bytes;
}

define_writer! {
    /// Checked big-endian slice-advancing writer.
    pub struct BeWriter => to_be_bytes;
}

impl BeReader<'_> {
    /// Read VESC's big-endian automatic 32-bit float representation.
    ///
    /// # Errors
    ///
    /// Returns [`CursorError`] when fewer than four bytes remain.
    pub fn read_float32_auto(&mut self) -> Result<f32, CursorError> {
        self.read_u32().map(f32::from_bits)
    }
}

impl BeWriter<'_> {
    /// Write VESC's big-endian automatic 32-bit float representation.
    ///
    /// # Errors
    ///
    /// Returns [`CursorError`] if fewer than four bytes remain.
    pub fn write_float32_auto(&mut self, value: f32) -> Result<(), CursorError> {
        self.write_u32(float32_auto_bits(value))
    }

    /// Write VESC's big-endian automatic 16-bit float representation.
    ///
    /// # Errors
    ///
    /// Returns [`CursorError`] if fewer than two bytes remain.
    pub fn write_float16_auto(&mut self, value: f32) -> Result<(), CursorError> {
        self.write_u16(float16_auto_bits(value))
    }

    /// Write a scaled, rounded, saturating big-endian signed 16-bit integer.
    ///
    /// # Errors
    ///
    /// Returns [`CursorError`] if fewer than two bytes remain.
    pub fn write_scaled_i16(&mut self, value: f32, scale: f32) -> Result<(), CursorError> {
        self.write_i16(saturating_round_f32_to_i16(value * scale))
    }
}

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

/// Append one byte at `*index`, returning `None` without advancing `*index` on overflow.
#[must_use]
pub fn append_u8(buffer: &mut [u8], index: &mut usize, value: u8) -> Option<()> {
    append_bytes(buffer, index, value.to_be_bytes())
}

/// Append a big-endian unsigned 16-bit integer.
#[must_use]
pub fn append_u16(buffer: &mut [u8], index: &mut usize, value: u16) -> Option<()> {
    append_bytes(buffer, index, value.to_be_bytes())
}

/// Append a big-endian signed 16-bit integer.
#[must_use]
pub fn append_i16(buffer: &mut [u8], index: &mut usize, value: i16) -> Option<()> {
    append_bytes(buffer, index, value.to_be_bytes())
}

/// Append a big-endian unsigned 32-bit integer.
#[must_use]
pub fn append_u32(buffer: &mut [u8], index: &mut usize, value: u32) -> Option<()> {
    append_bytes(buffer, index, value.to_be_bytes())
}

/// Append one big-endian signed 32-bit integer.
#[must_use]
pub fn append_i32(buffer: &mut [u8], index: &mut usize, value: i32) -> Option<()> {
    append_bytes(buffer, index, value.to_be_bytes())
}

/// Append VESC's automatic 32-bit float representation.
#[must_use]
pub fn append_float32_auto(buffer: &mut [u8], index: &mut usize, value: f32) -> Option<()> {
    append_u32(buffer, index, float32_auto_bits(value))
}

/// Read one big-endian unsigned 32-bit integer.
#[must_use]
pub fn read_u32(buffer: &[u8], index: &mut usize) -> Option<u32> {
    read_be(buffer, index).map(u32::from_be_bytes)
}

/// Read one big-endian signed 32-bit integer.
#[must_use]
pub fn read_i32(buffer: &[u8], index: &mut usize) -> Option<i32> {
    read_be(buffer, index).map(i32::from_be_bytes)
}

/// Read VESC's automatic 32-bit float representation.
#[must_use]
pub fn read_float32_auto(buffer: &[u8], index: &mut usize) -> Option<f32> {
    read_u32(buffer, index).map(f32::from_bits)
}

fn append_bytes<const N: usize>(
    buffer: &mut [u8],
    index: &mut usize,
    bytes: [u8; N],
) -> Option<()> {
    let tail = buffer.get_mut(*index..)?;
    let mut writer = BeWriter::new(tail);
    writer.write_bytes(&bytes).ok()?;
    *index = index.checked_add(N)?;
    Some(())
}

fn read_be<const N: usize>(buffer: &[u8], index: &mut usize) -> Option<[u8; N]> {
    let tail = buffer.get(*index..)?;
    let mut reader = BeReader::new(tail);
    let value = reader.read_array::<N>().ok()?;
    *index = index.checked_add(N)?;
    Some(value)
}

/// Convert a float to VESC's automatic 32-bit wire representation.
#[must_use]
pub fn float32_auto_bits(value: f32) -> u32 {
    let value = if value.abs() < 1.5e-38 { 0.0 } else { value };
    value.to_bits()
}

/// Convert a float to VESC's automatic 16-bit wire representation.
#[must_use]
pub fn float16_auto_bits(value: f32) -> u16 {
    let bits = value.to_bits().wrapping_add(0x0000_1000);
    let exponent = (bits & 0x7f80_0000) >> 23;
    let mantissa = bits & 0x007f_ffff;
    let normalized = if exponent > 112 {
        ((exponent.saturating_sub(112) << 10) & 0x7c00) | (mantissa >> 13)
    } else {
        0
    };
    let denormalized = if exponent < 113 && exponent > 101 {
        (0x007f_f000_u32
            .saturating_add(mantissa)
            .wrapping_shr(125_u32.saturating_sub(exponent))
            .saturating_add(1))
            >> 1
    } else {
        0
    };
    let saturated = if exponent > 143 { 0x7fff } else { 0 };
    let encoded = ((bits & 0x8000_0000) >> 16) | normalized | denormalized | saturated;
    u16::try_from(encoded).unwrap_or(u16::MAX)
}

/// Convert a float using Rust's truncating, saturating unsigned semantics.
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "f32 as u32 lowers to a single saturating hardware VCVT.U32.F32 on thumbv7em-eabihf"
)]
pub fn saturating_trunc_f32_to_u32(value: f32) -> u32 {
    value as u32
}

/// Convert a float to a saturating, truncating byte.
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "f32 as u32 + min(255) lowers to VCVT.U32.F32 + USAT on thumbv7em-eabihf"
)]
pub fn saturating_trunc_f32_to_u8(value: f32) -> u8 {
    (value as u32).min(u32::from(u8::MAX)) as u8
}

/// Convert a float to a saturating, truncating signed 16-bit integer.
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    reason = "f32 as i32 + clamp lowers to VCVT.S32.F32 + SSAT on thumbv7em-eabihf"
)]
pub fn saturating_trunc_f32_to_i16(value: f32) -> i16 {
    let clamped = value as i32;
    if clamped > i32::from(i16::MAX) {
        i16::MAX
    } else if clamped < i32::from(i16::MIN) {
        i16::MIN
    } else {
        clamped as i16
    }
}

/// Convert a float to a saturating, nearest-integer signed 16-bit integer
/// (ties away from zero).
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    reason = "f32 as i32 lowers to hardware VCVT.S32.F32 on thumbv7em-eabihf"
)]
pub fn saturating_round_f32_to_i16(value: f32) -> i16 {
    if value >= 32_767.5 {
        return i16::MAX;
    }
    if value <= -32_767.5 {
        return i16::MIN;
    }
    let truncated = value as i32;
    let frac = value - (truncated as f32);
    let rounded = if frac >= 0.5 {
        truncated.saturating_add(1)
    } else if frac <= -0.5 {
        truncated.saturating_sub(1)
    } else {
        truncated
    };
    rounded as i16
}

/// Keep the low 32 bits of a wrapping integer conversion.
#[must_use]
pub const fn truncating_u64_to_u32(value: u64) -> u32 {
    let [b0, b1, b2, b3, ..] = value.to_le_bytes();
    u32::from_le_bytes([b0, b1, b2, b3])
}

/// Return a wire flag mask only when its condition is active.
#[must_use]
pub const fn flag_if(condition: bool, mask: u8) -> u8 {
    if condition { mask } else { 0 }
}

#[cfg(test)]
mod tests {
    use super::{
        BeReader, BeWriter, CursorError, FixedBuffer, LeReader, LeWriter, ReadBoolError,
        append_float32_auto, append_i16, append_i32, append_u32, decode_wire_bool, flag_if,
        float16_auto_bits, read_float32_auto, read_i32, read_u32, saturating_round_f32_to_i16,
        saturating_trunc_f32_to_i16, saturating_trunc_f32_to_u8, saturating_trunc_f32_to_u32,
        truncating_u64_to_u32,
    };

    #[test]
    fn le_and_be_cursors_round_trip_and_check_bounds() {
        let mut le_buf = [0_u8; 20];
        {
            let mut w = LeWriter::new(&mut le_buf);
            w.write_u8(0x12).expect("u8");
            w.write_bool(true).expect("bool");
            w.write_i16(-1234).expect("i16");
            w.write_u32(0x1234_5678).expect("u32");
            w.write_u64(0x0102_0304_0506_0708).expect("u64");
            w.write_f32(-3.5).expect("f32");
            assert_eq!(w.written(), 20);
            assert!(w.is_empty());
            assert_eq!(w.write_u8(1), Err(CursorError::new(0, 1)));
        }

        let mut r = LeReader::new(&le_buf);
        assert_eq!(r.read_u8(), Ok(0x12));
        assert_eq!(r.read_bool(), Ok(true));
        assert_eq!(r.read_i16(), Ok(-1234));
        assert_eq!(r.read_u32(), Ok(0x1234_5678));
        assert_eq!(r.read_u64(), Ok(0x0102_0304_0506_0708));
        assert_eq!(r.read_f32(), Ok(-3.5));
        assert!(r.is_empty());
        assert_eq!(r.read_u16(), Err(CursorError::new(0, 2)));

        let mut be_buf = [0_u8; 10];
        {
            let mut w = BeWriter::new(&mut be_buf);
            w.write_u16(0x1234).expect("u16");
            w.write_float32_auto(1.5).expect("f32_auto");
            w.write_float16_auto(1.0).expect("f16_auto");
            w.write_scaled_i16(-12.39, 10.0).expect("scaled_i16");
            assert_eq!(w.written(), 10);
        }
        assert_eq!(&be_buf[..2], &[0x12, 0x34]);
        let mut br = BeReader::new(&be_buf);
        assert_eq!(br.read_u16(), Ok(0x1234));
        assert_eq!(br.read_float32_auto(), Ok(1.5));
        assert_eq!(br.read_u16(), Ok(0x3c00));
        assert_eq!(br.read_i16(), Ok(-124));
    }

    #[test]
    fn strict_bool_decoding_rejects_non_binary_bytes() {
        assert_eq!(decode_wire_bool(0), Some(false));
        assert_eq!(decode_wire_bool(1), Some(true));
        assert_eq!(decode_wire_bool(2), None);
        assert_eq!(decode_wire_bool(0xff), None);

        let mut reader = LeReader::new(&[0, 1, 2]);
        assert_eq!(reader.read_bool(), Ok(false));
        assert_eq!(reader.read_bool(), Ok(true));
        assert_eq!(reader.read_bool(), Err(ReadBoolError::InvalidValue(2)));
        assert_eq!(
            reader.read_bool(),
            Err(ReadBoolError::Eof(CursorError::new(0, 1)))
        );
    }

    #[test]
    fn writer_rejects_overflow_without_modifying_buffer() {
        let mut bytes = [0xaa_u8; 3];
        let mut writer = LeWriter::new(&mut bytes);
        writer.write_u8(0x11).expect("first byte");
        assert_eq!(writer.write_u32(0x1234_5678), Err(CursorError::new(2, 4)));
        assert_eq!(writer.written(), 1);
        assert_eq!(writer.remaining(), 2);
        assert_eq!(bytes, [0x11, 0xaa, 0xaa]);
    }

    #[test]
    fn fixed_buffer_preserves_incrementing_partial_overflow_writes() {
        let mut packet = FixedBuffer::<5>::new();
        packet.push(0x12);
        packet.push_u16(0x3456);
        packet.push_u32(0x789a_bcde);

        assert_eq!(packet.as_bytes(), [0x12, 0x34, 0x56, 0x78, 0x9a]);
        assert_eq!(packet.len(), 7);
    }

    #[test]
    fn fixed_buffer_set_rejects_indices_outside_stored_prefix() {
        let mut empty = FixedBuffer::<4>::new();
        assert!(!empty.set(0, 0xaa));
        assert!(!empty.set(3, 0xbb));
        assert_eq!(empty.as_bytes(), &[]);
        assert_eq!(empty.into_bytes(), [0; 4]);

        let mut short = FixedBuffer::<4>::new();
        short.push(0x11);
        short.push(0x22);
        assert!(!short.set(2, 0xcc));
        assert!(!short.set(3, 0xdd));
        assert!(short.set(1, 0x33));
        assert_eq!(short.as_bytes(), &[0x11, 0x33]);
        assert_eq!(short.into_bytes(), [0x11, 0x33, 0, 0]);

        let mut overflowed = FixedBuffer::<2>::new();
        overflowed.extend(&[0x01, 0x02, 0x03]);
        assert!(overflowed.set(1, 0x99));
        assert!(!overflowed.set(2, 0x88));
        assert_eq!(overflowed.as_bytes(), &[0x01, 0x99]);
    }

    #[test]
    fn truncating_u64_keeps_the_low_word() {
        assert_eq!(truncating_u64_to_u32(0x1234_5678_9abc_def0), 0x9abc_def0);
        assert_eq!((flag_if(true, 0x20), flag_if(false, 0x20)), (0x20, 0));
    }

    #[test]
    fn fixed_buffer_encodes_signed_scaled_and_float_values() {
        let mut packet = FixedBuffer::<8>::new();
        packet.push_scaled_i16(-12.39, 10.0);
        packet.push_float32_auto(1.4e-38);
        packet.push_i16(0x1234);

        assert_eq!(packet.into_bytes(), [0xff, 0x84, 0, 0, 0, 0, 0x12, 0x34]);

        let mut rounded = FixedBuffer::<4>::new();
        rounded.push_scaled_i16(0.59, 100.0);
        rounded.push_scaled_i16(-0.55, 10.0);
        assert_eq!(rounded.into_bytes(), [0x00, 0x3b, 0xff, 0xfa]);

        assert_eq!(saturating_round_f32_to_i16(32_767.5), i16::MAX);
        assert_eq!(saturating_round_f32_to_i16(-32_767.5), i16::MIN);
        assert_eq!(saturating_round_f32_to_i16(f32::NAN), 0);
    }

    #[test]
    fn fixed_buffer_encodes_vesc_float16_values() {
        for (value, expected) in [
            (0.0, 0x0000),
            (-0.0, 0x8000),
            (1.0, 0x3c00),
            (-1.0, 0xbc00),
            (5.960_464_5e-8, 0x0001),
            (0.000_061_035_156, 0x0400),
            (131_008.0, 0x7fff),
            (f32::INFINITY, 0x7fff),
            (f32::NEG_INFINITY, 0xffff),
        ] {
            assert_eq!(float16_auto_bits(value), expected);
        }

        let mut packet = FixedBuffer::<6>::new();
        packet.push_float16_auto(1.0);
        packet.push_float16_auto(-1.0);
        packet.push_float16_auto(f32::INFINITY);

        assert_eq!(packet.into_bytes(), [0x3c, 0, 0xbc, 0, 0x7f, 0xff]);
    }

    #[test]
    fn fixed_width_encoder_rejects_partial_output() {
        let mut bytes = [0xff; 3];
        let mut index = 1;

        assert_eq!(append_u32(&mut bytes, &mut index, 0x1234_5678), None);
        assert_eq!(bytes, [0xff; 3]);
        assert_eq!(index, 1);
    }

    #[test]
    fn signed_integer_encoder_uses_vesc_big_endian_bytes() {
        let mut bytes = [0xff; 4];
        let mut index = 1;

        assert_eq!(append_i16(&mut bytes, &mut index, -123), Some(()));

        assert_eq!(bytes, [0xff, 0xff, 0x85, 0xff]);
        assert_eq!(index, 3);
    }

    #[test]
    fn signed_i32_encoder_preserves_twos_complement_wire_bits() {
        let mut bytes = [0; 4];
        let mut index = 0;

        assert_eq!(append_i32(&mut bytes, &mut index, -42), Some(()));
        assert_eq!(bytes, (-42_i32).to_be_bytes());
        assert_eq!(index, 4);
    }

    #[test]
    fn signed_i32_decoder_preserves_twos_complement_wire_bits() {
        let mut index = 0;
        assert_eq!(read_i32(&(-42_i32).to_be_bytes(), &mut index), Some(-42));
        assert_eq!(index, 4);
    }

    #[test]
    fn float32_auto_preserves_vesc_cutoff() {
        let mut bytes = [0xff; 8];
        let mut index = 0;

        assert_eq!(
            append_float32_auto(&mut bytes, &mut index, 1.4e-38),
            Some(()),
        );
        assert_eq!(
            append_float32_auto(&mut bytes, &mut index, 1.6e-38),
            Some(()),
        );

        assert_eq!(bytes, [0, 0, 0, 0, 0x00, 0xae, 0x39, 0x7e]);
    }

    #[test]
    fn fixed_width_decoders_reject_partial_input_without_advancing() {
        let mut index = 1;
        assert_eq!(read_u32(&[0xff, 0x01, 0x02, 0x03], &mut index), None);
        assert_eq!(index, 1);
    }

    #[test]
    fn float32_auto_round_trips_through_the_public_wire_boundary() {
        let mut bytes = [0; 4];
        let mut write_index = 0;
        append_float32_auto(&mut bytes, &mut write_index, -12.5).expect("four bytes");

        let mut read_index = 0;
        assert_eq!(read_float32_auto(&bytes, &mut read_index), Some(-12.5));
        assert_eq!(read_index, 4);
    }

    #[test]
    fn float_to_integer_helpers_cover_nan_infinity_fraction_and_bounds() {
        assert_eq!(saturating_trunc_f32_to_u32(f32::NAN), 0);
        assert_eq!(saturating_trunc_f32_to_u32(f32::NEG_INFINITY), 0);
        assert_eq!(saturating_trunc_f32_to_u32(-1.0), 0);
        assert_eq!(saturating_trunc_f32_to_u32(42.9), 42);
        assert_eq!(saturating_trunc_f32_to_u32(f32::INFINITY), u32::MAX);
        assert_eq!(saturating_trunc_f32_to_u32(f32::MAX), u32::MAX);
        assert_eq!(saturating_trunc_f32_to_u8(255.9), u8::MAX);
        assert_eq!(saturating_trunc_f32_to_u8(256.0), u8::MAX);
        assert_eq!(saturating_trunc_f32_to_i16(f32::NAN), 0);
        assert_eq!(saturating_trunc_f32_to_i16(f32::NEG_INFINITY), i16::MIN);
        assert_eq!(saturating_trunc_f32_to_i16(-42.9), -42);
        assert_eq!(saturating_trunc_f32_to_i16(42.9), 42);
        assert_eq!(saturating_trunc_f32_to_i16(f32::INFINITY), i16::MAX);
        assert_eq!(saturating_trunc_f32_to_i16(f32::MAX), i16::MAX);
        assert_eq!(truncating_u64_to_u32(0x0000_0001_ffff_ffff), u32::MAX);
        assert_eq!(truncating_u64_to_u32(0x0000_0001_0000_0000), 0);
    }

    #[test]
    #[expect(
        clippy::as_conversions,
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "the characterization oracle is Rust's specified float-to-integer cast"
    )]
    fn wire_float_conversions_match_rust_casts_across_the_bit_space_and_boundaries() {
        for bits in (u32::MIN..=u32::MAX).step_by(65_537) {
            let value = f32::from_bits(bits);
            assert_eq!(saturating_trunc_f32_to_u32(value), value as u32);
            assert_eq!(saturating_trunc_f32_to_u8(value), value as u8);
            assert_eq!(saturating_trunc_f32_to_i16(value), value as i16);
        }

        for value in [
            f32::NEG_INFINITY,
            -32_768.0,
            -0.999_999_94,
            -0.0,
            f32::from_bits(1),
            0.999_999_94,
            255.999_98,
            32_767.998,
            4_294_967_040.0,
            4_294_967_296.0,
            f32::INFINITY,
            f32::NAN,
        ] {
            assert_eq!(saturating_trunc_f32_to_u32(value), value as u32);
            assert_eq!(saturating_trunc_f32_to_u8(value), value as u8);
            assert_eq!(saturating_trunc_f32_to_i16(value), value as i16);
        }
    }
}
