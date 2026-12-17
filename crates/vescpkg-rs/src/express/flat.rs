//! Typestate flattened `LispBM` values for Express.

use vescpkg_rs_sys::express::{
    ExpressCallError, ExpressFlatValueRaw, ExpressInterface, ExpressSlot, FB, FCons, FFloat, FI,
    FI32, FI64, FLbmArray, FSym, FU32, FU64, Free, LbmFinishFlatten, LbmStartFlatten,
};

/// Error returned while constructing or appending to a flat `LispBM` value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExpressFlatValueError {
    /// The firmware did not expose the requested flat-value slot.
    Unavailable(ExpressCallError),
    /// Firmware rejected the operation or the input could not fit its ABI.
    Rejected,
}

impl core::fmt::Display for ExpressFlatValueError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Unavailable(error) => {
                write!(formatter, "Express flat-value slot unavailable: {error}")
            }
            Self::Rejected => {
                formatter.write_str("Express firmware rejected the flat-value operation")
            }
        }
    }
}

impl core::error::Error for ExpressFlatValueError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Unavailable(error) => Some(error),
            Self::Rejected => None,
        }
    }
}

/// A flat-value message error returned when unblocking a `LispBM` context.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExpressLispMessageError {
    /// The firmware did not expose the unblock slot.
    Unavailable(ExpressCallError),
    /// Firmware rejected the message or flattening failed.
    Rejected,
}

impl core::fmt::Display for ExpressLispMessageError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Unavailable(error) => {
                write!(
                    formatter,
                    "Express LispBM unblock slot unavailable: {error}"
                )
            }
            Self::Rejected => formatter.write_str("Express firmware rejected the LispBM message"),
        }
    }
}

impl core::error::Error for ExpressLispMessageError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Unavailable(error) => Some(error),
            Self::Rejected => None,
        }
    }
}

/// Open flattened `LispBM` builder backed by a firmware-allocated buffer.
///
/// The buffer is freed through Express `free` if dropped before
/// [`Self::finish`] produces an [`ExpressFlatValue`].
#[must_use = "finish or transfer the flat value builder instead of discarding it"]
pub struct ExpressFlatValueBuilder<'a> {
    interface: ExpressInterface<'a>,
    raw: ExpressFlatValueRaw,
}

impl<'a> ExpressFlatValueBuilder<'a> {
    pub(crate) fn start(
        interface: ExpressInterface<'a>,
        buffer_size: usize,
    ) -> Result<Self, ExpressFlatValueError> {
        // SAFETY: `interface` was adopted by `ExpressLisp::from_interface` for a live v1 Express table where `LbmStartFlatten` matches its C ABI.
        let start: LbmStartFlatten = unsafe { interface.function(ExpressSlot::LbmStartFlatten) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        let mut raw = ExpressFlatValueRaw::empty();
        // SAFETY: `&mut raw` is valid writable storage for one `ExpressFlatValueRaw`.
        if unsafe { start(&raw mut raw, buffer_size) } {
            Ok(Self { interface, raw })
        } else {
            Err(ExpressFlatValueError::Rejected)
        }
    }

    /// Append a cons marker.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the slot is absent or firmware
    /// rejects the append.
    pub fn push_cons(&mut self) -> Result<(), ExpressFlatValueError> {
        // SAFETY: `self.interface` is a live v1 Express table where `FCons` matches `FCons`.
        let push: FCons = unsafe { self.interface.function(ExpressSlot::FCons) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer owned exclusively by `self`.
        accepted(unsafe { push(&raw mut self.raw) })
    }

    /// Append a symbol identifier.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the slot is absent or firmware
    /// rejects the append.
    pub fn push_symbol(&mut self, symbol: u32) -> Result<(), ExpressFlatValueError> {
        // SAFETY: `self.interface` is a live v1 Express table where `FSym` matches `FSym`.
        let push: FSym = unsafe { self.interface.function(ExpressSlot::FSym) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer owned exclusively by `self`.
        accepted(unsafe { push(&raw mut self.raw, symbol) })
    }

    /// Append an immediate `LispBM` integer.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the slot is absent or firmware
    /// rejects the append.
    pub fn push_i(&mut self, value: i32) -> Result<(), ExpressFlatValueError> {
        // SAFETY: `self.interface` is a live v1 Express table where `FI` matches `FI`.
        let push: FI = unsafe { self.interface.function(ExpressSlot::FI) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer owned exclusively by `self`.
        accepted(unsafe { push(&raw mut self.raw, value) })
    }

    /// Append a byte value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the slot is absent or firmware
    /// rejects the append.
    pub fn push_byte(&mut self, value: u8) -> Result<(), ExpressFlatValueError> {
        // SAFETY: `self.interface` is a live v1 Express table where `FB` matches `FB`.
        let push: FB = unsafe { self.interface.function(ExpressSlot::FB) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer owned exclusively by `self`.
        accepted(unsafe { push(&raw mut self.raw, value) })
    }

    /// Append a signed 32-bit value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the slot is absent or firmware
    /// rejects the append.
    pub fn push_i32(&mut self, value: i32) -> Result<(), ExpressFlatValueError> {
        // SAFETY: `self.interface` is a live v1 Express table where `FI32` matches `FI32`.
        let push: FI32 = unsafe { self.interface.function(ExpressSlot::FI32) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer owned exclusively by `self`.
        accepted(unsafe { push(&raw mut self.raw, value) })
    }

    /// Append an unsigned 32-bit value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the slot is absent or firmware
    /// rejects the append.
    pub fn push_u32(&mut self, value: u32) -> Result<(), ExpressFlatValueError> {
        // SAFETY: `self.interface` is a live v1 Express table where `FU32` matches `FU32`.
        let push: FU32 = unsafe { self.interface.function(ExpressSlot::FU32) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer owned exclusively by `self`.
        accepted(unsafe { push(&raw mut self.raw, value) })
    }

    /// Append an `f32` value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the slot is absent or firmware
    /// rejects the append.
    pub fn push_float(&mut self, value: f32) -> Result<(), ExpressFlatValueError> {
        // SAFETY: `self.interface` is a live v1 Express table where `FFloat` matches `FFloat`.
        let push: FFloat = unsafe { self.interface.function(ExpressSlot::FFloat) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer owned exclusively by `self`.
        accepted(unsafe { push(&raw mut self.raw, value) })
    }

    /// Append a signed 64-bit value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the slot is absent or firmware
    /// rejects the append.
    pub fn push_i64(&mut self, value: i64) -> Result<(), ExpressFlatValueError> {
        // SAFETY: `self.interface` is a live v1 Express table where `FI64` matches `FI64`.
        let push: FI64 = unsafe { self.interface.function(ExpressSlot::FI64) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer owned exclusively by `self`.
        accepted(unsafe { push(&raw mut self.raw, value) })
    }

    /// Append an unsigned 64-bit value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the slot is absent or firmware
    /// rejects the append.
    pub fn push_u64(&mut self, value: u64) -> Result<(), ExpressFlatValueError> {
        // SAFETY: `self.interface` is a live v1 Express table where `FU64` matches `FU64`.
        let push: FU64 = unsafe { self.interface.function(ExpressSlot::FU64) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer owned exclusively by `self`.
        accepted(unsafe { push(&raw mut self.raw, value) })
    }

    /// Append a copied byte array.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when `bytes.len()` exceeds `u32::MAX`,
    /// the slot is absent, or firmware rejects the append.
    pub fn push_byte_array(&mut self, bytes: &[u8]) -> Result<(), ExpressFlatValueError> {
        let count = u32::try_from(bytes.len()).map_err(|_| ExpressFlatValueError::Rejected)?;
        // SAFETY: `self.interface` is a live v1 Express table where `FLbmArray` matches `FLbmArray`.
        let push: FLbmArray = unsafe { self.interface.function(ExpressSlot::FLbmArray) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer and `bytes` is readable for `count` bytes;
        // `f_lbm_array` only reads the source bytes despite taking `*mut u8` in C.
        accepted(unsafe { push(&raw mut self.raw, count, bytes.as_ptr().cast_mut()) })
    }

    /// Finish this value and transition into a finalized [`ExpressFlatValue`].
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the finish slot is absent or
    /// firmware rejects finalization. On failure the underlying firmware buffer
    /// is freed automatically.
    pub fn finish(mut self) -> Result<ExpressFlatValue<'a>, ExpressFlatValueError> {
        // SAFETY: `self.interface` is a live v1 Express table where `LbmFinishFlatten` matches its C ABI.
        let finish: LbmFinishFlatten =
            unsafe { self.interface.function(ExpressSlot::LbmFinishFlatten) }
                .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer owned exclusively by `self`.
        accepted(unsafe { finish(&raw mut self.raw) })?;
        let raw = core::mem::replace(&mut self.raw, ExpressFlatValueRaw::empty());
        Ok(ExpressFlatValue {
            interface: self.interface,
            raw,
        })
    }
}

impl Drop for ExpressFlatValueBuilder<'_> {
    fn drop(&mut self) {
        free_flat_buffer(self.interface, &mut self.raw);
    }
}

/// Finalized flattened `LispBM` value ready to transfer to a waiting context.
///
/// The buffer is freed through Express `free` if dropped before ownership is
/// handed off to firmware.
#[must_use = "transfer the finished flat value to a context instead of discarding it"]
pub struct ExpressFlatValue<'a> {
    interface: ExpressInterface<'a>,
    raw: ExpressFlatValueRaw,
}

impl ExpressFlatValue<'_> {
    pub(crate) fn raw_mut(&mut self) -> &mut ExpressFlatValueRaw {
        &mut self.raw
    }

    pub(crate) fn relinquish(&mut self) {
        self.raw.buf = core::ptr::null_mut();
    }
}

impl Drop for ExpressFlatValue<'_> {
    fn drop(&mut self) {
        free_flat_buffer(self.interface, &mut self.raw);
    }
}

fn free_flat_buffer(interface: ExpressInterface<'_>, raw: &mut ExpressFlatValueRaw) {
    if raw.buf.is_null() {
        return;
    }
    // SAFETY: `interface` is a live v1 Express table where `Free` matches `Free`.
    let Ok(free) = (unsafe { interface.function::<Free>(ExpressSlot::Free) }) else {
        return;
    };
    // SAFETY: `raw.buf` was allocated by `lbm_start_flatten` and has not been relinquished to LispBM.
    unsafe { free(raw.buf.cast()) };
    raw.buf = core::ptr::null_mut();
}

fn accepted(result: bool) -> Result<(), ExpressFlatValueError> {
    result.then_some(()).ok_or(ExpressFlatValueError::Rejected)
}

#[cfg(test)]
mod tests {
    use super::{ExpressFlatValue, ExpressFlatValueBuilder, ExpressFlatValueError};
    use vescpkg_rs_sys::express::{
        EXPRESS_C_IF_VERSION, ExpressCallError, ExpressFlatValueRaw, ExpressInterface, ExpressSlot,
    };

    #[test]
    fn builder_reports_missing_finish_slot_and_drops_cleanly() {
        let interface = ExpressInterface::from_words(&[EXPRESS_C_IF_VERSION]).expect("version");
        let builder = ExpressFlatValueBuilder {
            interface,
            raw: ExpressFlatValueRaw::empty(),
        };
        assert_eq!(
            builder.finish().err(),
            Some(ExpressFlatValueError::Unavailable(ExpressCallError {
                slot: ExpressSlot::LbmFinishFlatten
            }))
        );

        let mut finished = ExpressFlatValue {
            interface,
            raw: ExpressFlatValueRaw::empty(),
        };
        assert!(finished.raw_mut().buf.is_null());
        finished.relinquish();
        assert!(finished.raw_mut().buf.is_null());
    }
}
