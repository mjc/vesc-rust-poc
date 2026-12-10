use super::numeric::{float16_auto_bits, float32_auto_bits, saturating_round_f32_to_i16};
use super::{CursorError, ReadBoolError, decode_wire_bool};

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
