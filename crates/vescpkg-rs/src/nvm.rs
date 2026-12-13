//! Typed access to firmware byte-addressed nonvolatile memory.

use core::num::NonZeroU32;

/// Byte offset passed to the firmware NVM interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct NvmOffset(u32);

impl NvmOffset {
    /// Construct an NVM offset.
    #[must_use]
    pub const fn new(offset: u32) -> Self {
        Self(offset)
    }

    /// Convert a host byte offset when it fits the firmware representation.
    #[must_use]
    pub fn from_usize(offset: usize) -> Option<Self> {
        u32::try_from(offset).ok().map(Self)
    }

    /// Return the firmware byte offset.
    #[must_use]
    pub const fn get(self) -> u32 {
        self.0
    }
}

/// Discovered or package-provided byte capacity for firmware NVM.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct NvmCapacity(NonZeroU32);

impl NvmCapacity {
    /// Construct a non-zero NVM capacity in bytes.
    #[must_use]
    pub const fn new(bytes: u32) -> Option<Self> {
        match NonZeroU32::new(bytes) {
            Some(bytes) => Some(Self(bytes)),
            None => None,
        }
    }

    /// Convert a host-discovered capacity when it fits the firmware width.
    #[must_use]
    pub fn from_usize(bytes: usize) -> Option<Self> {
        u32::try_from(bytes).ok().and_then(Self::new)
    }

    /// Convert the capacity to its firmware byte representation.
    #[must_use]
    pub const fn get(self) -> u32 {
        self.0.get()
    }
}

/// Failure returned by a typed NVM operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum NvmError {
    /// The firmware does not expose the optional NVM capability.
    Unsupported,
    /// The requested offset and byte length cannot be represented safely.
    InvalidRange,
    /// A bounded handle was asked to access bytes outside its capacity.
    OutOfBounds,
    /// Firmware exposed NVM but rejected the operation.
    FirmwareFailure,
}

impl_error!(NvmError {
    Unsupported => "firmware NVM is unavailable",
    InvalidRange => "NVM range cannot be represented safely",
    OutOfBounds => "NVM access exceeds the configured capacity",
    FirmwareFailure => "firmware rejected the NVM operation",
});

/// Firmware-backed byte-addressed NVM capability.
#[derive(Debug, Clone, Copy)]
pub struct Nvm {
    capacity: Option<NvmCapacity>,
}

/// Lifetime-bound NVM handle scoped to an active [`crate::FirmwareEffects`] phase.
#[derive(Clone, Copy)]
pub struct NvmEffects<'effects> {
    nvm: Nvm,
    effects: &'effects crate::FirmwareEffects,
}

impl<'effects> NvmEffects<'effects> {
    pub(crate) const fn new(nvm: Nvm, effects: &'effects crate::FirmwareEffects) -> Self {
        Self { nvm, effects }
    }

    /// Attach a discovered or explicitly configured byte capacity.
    #[must_use]
    pub const fn with_capacity(self, capacity: NvmCapacity) -> Self {
        Self {
            nvm: self.nvm.with_capacity(capacity),
            effects: self.effects,
        }
    }

    /// Return the capacity carried by this handle, when one is known.
    #[must_use]
    pub const fn capacity(self) -> Option<NvmCapacity> {
        self.nvm.capacity()
    }

    /// Create a bounded view of a byte range in firmware NVM.
    ///
    /// Offsets used through the returned handle are relative to the beginning
    /// of this region. If this handle has a known capacity, the requested
    /// region must fit within it.
    ///
    /// # Errors
    ///
    /// Returns [`NvmError::InvalidRange`] if the region end overflows the
    /// firmware offset representation, or [`NvmError::OutOfBounds`] if it
    /// exceeds this handle's known capacity.
    pub fn region(
        self,
        offset: NvmOffset,
        capacity: NvmCapacity,
    ) -> Result<NvmRegion<'effects>, NvmError> {
        checked_range(offset, capacity.get(), self.capacity())?;
        Ok(NvmRegion {
            nvm: self,
            offset,
            capacity,
        })
    }

    /// Read bytes beginning at `offset` into an owned caller buffer.
    ///
    /// # Errors
    ///
    /// Returns an error for an invalid range, unsupported firmware, or firmware failure.
    pub fn read(self, offset: NvmOffset, bytes: &mut [u8]) -> Result<(), NvmError> {
        self.nvm.read(self.effects, offset, bytes)
    }

    /// Write bytes beginning at `offset` from a caller buffer.
    ///
    /// # Errors
    ///
    /// Returns an error for an invalid range, unsupported firmware, or firmware failure.
    pub fn write(self, offset: NvmOffset, bytes: &[u8]) -> Result<(), NvmError> {
        self.nvm.write(self.effects, offset, bytes)
    }

    /// Erase the complete firmware NVM region.
    ///
    /// # Errors
    ///
    /// Returns an error when NVM is unsupported or the firmware operation fails.
    pub fn wipe(self) -> Result<(), NvmError> {
        self.nvm.wipe(self.effects)
    }
}

/// Lifetime-bound NVM view restricted to a fixed byte range.
///
/// The view exposes relative reads and writes and can create smaller nested
/// views. It intentionally has no operation for erasing firmware NVM.
#[derive(Clone, Copy)]
pub struct NvmRegion<'effects> {
    nvm: NvmEffects<'effects>,
    offset: NvmOffset,
    capacity: NvmCapacity,
}

impl NvmRegion<'_> {
    /// Return this region's byte capacity.
    #[must_use]
    pub const fn capacity(self) -> NvmCapacity {
        self.capacity
    }

    /// Create a nested bounded view using an offset relative to this region.
    ///
    /// # Errors
    ///
    /// Returns [`NvmError::InvalidRange`] if the nested region end overflows
    /// the firmware offset representation, or [`NvmError::OutOfBounds`] if it
    /// exceeds this region's capacity.
    pub fn region(self, offset: NvmOffset, capacity: NvmCapacity) -> Result<Self, NvmError> {
        checked_range(offset, capacity.get(), Some(self.capacity))?;
        let absolute_offset = self
            .offset
            .get()
            .checked_add(offset.get())
            .map(NvmOffset::new)
            .ok_or(NvmError::InvalidRange)?;
        Ok(Self {
            nvm: self.nvm,
            offset: absolute_offset,
            capacity,
        })
    }

    /// Read bytes beginning at a region-relative offset.
    ///
    /// # Errors
    ///
    /// Returns an error for a range outside this region, unsupported firmware,
    /// or firmware failure.
    pub fn read(self, offset: NvmOffset, bytes: &mut [u8]) -> Result<(), NvmError> {
        let absolute_offset = self.absolute_offset(offset, bytes.len())?;
        self.nvm.read(absolute_offset, bytes)
    }

    /// Write bytes beginning at a region-relative offset.
    ///
    /// # Errors
    ///
    /// Returns an error for a range outside this region, unsupported firmware,
    /// or firmware failure.
    pub fn write(self, offset: NvmOffset, bytes: &[u8]) -> Result<(), NvmError> {
        let absolute_offset = self.absolute_offset(offset, bytes.len())?;
        self.nvm.write(absolute_offset, bytes)
    }

    fn absolute_offset(
        self,
        relative_offset: NvmOffset,
        len: usize,
    ) -> Result<NvmOffset, NvmError> {
        checked_len(relative_offset, len, Some(self.capacity))?;
        self.offset
            .get()
            .checked_add(relative_offset.get())
            .map(NvmOffset::new)
            .ok_or(NvmError::InvalidRange)
    }
}

impl Nvm {
    pub(crate) const fn new() -> Self {
        Self { capacity: None }
    }

    /// Attach a discovered or explicitly configured byte capacity.
    #[must_use]
    pub const fn with_capacity(self, capacity: NvmCapacity) -> Self {
        Self {
            capacity: Some(capacity),
        }
    }

    /// Bind this NVM handle to an active firmware-effect phase.
    #[must_use]
    pub const fn with_effects(self, effects: &crate::FirmwareEffects) -> NvmEffects<'_> {
        NvmEffects::new(self, effects)
    }

    /// Return the capacity carried by this handle, when one is known.
    #[must_use]
    pub const fn capacity(self) -> Option<NvmCapacity> {
        self.capacity
    }

    /// Read bytes beginning at `offset` into an owned caller buffer.
    ///
    /// # Errors
    ///
    /// Returns an error for an invalid range, unsupported firmware, or firmware failure.
    pub fn read(
        self,
        _effects: &crate::FirmwareEffects,
        offset: NvmOffset,
        bytes: &mut [u8],
    ) -> Result<(), NvmError> {
        let len = checked_len(offset, bytes.len(), self.capacity)?;
        // SAFETY: `bytes` is a live writable buffer of `len` bytes for the
        // duration of the firmware NVM read call.
        operation_result(unsafe { crate::ffi::read_nvm(bytes.as_mut_ptr(), len, offset.get()) })
    }

    /// Write bytes beginning at `offset` from a caller buffer.
    ///
    /// # Errors
    ///
    /// Returns an error for an invalid range, unsupported firmware, or firmware failure.
    pub fn write(
        self,
        _effects: &crate::FirmwareEffects,
        offset: NvmOffset,
        bytes: &[u8],
    ) -> Result<(), NvmError> {
        let len = checked_len(offset, bytes.len(), self.capacity)?;
        // SAFETY: `bytes` is a live readable buffer of `len` bytes for the
        // duration of the firmware NVM write call; VESC's C signature takes
        // `*mut u8` without mutating the source buffer.
        operation_result(unsafe {
            crate::ffi::write_nvm(bytes.as_ptr().cast_mut(), len, offset.get())
        })
    }

    /// Erase the complete firmware NVM region.
    ///
    /// # Errors
    ///
    /// Returns an error when NVM is unsupported or the firmware operation fails.
    pub fn wipe(self, _effects: &crate::FirmwareEffects) -> Result<(), NvmError> {
        // SAFETY: `wipe_nvm` takes no pointers and erases firmware NVM through `VESC_IF`.
        operation_result(unsafe { crate::ffi::wipe_nvm() })
    }
}

fn operation_result(result: Option<bool>) -> Result<(), NvmError> {
    result
        .ok_or(NvmError::Unsupported)?
        .then_some(())
        .ok_or(NvmError::FirmwareFailure)
}

fn checked_len(
    offset: NvmOffset,
    len: usize,
    capacity: Option<NvmCapacity>,
) -> Result<u32, NvmError> {
    let len = u32::try_from(len).map_err(|_| NvmError::InvalidRange)?;
    checked_range(offset, len, capacity)?;
    Ok(len)
}

fn checked_range(
    offset: NvmOffset,
    len: u32,
    capacity: Option<NvmCapacity>,
) -> Result<(), NvmError> {
    let end = offset
        .get()
        .checked_add(len)
        .ok_or(NvmError::InvalidRange)?;
    if let Some(capacity) = capacity
        && end > capacity.get()
    {
        return Err(NvmError::OutOfBounds);
    }
    Ok(())
}
