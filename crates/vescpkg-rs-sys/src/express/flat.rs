//! Ownership-scoped flattened `LispBM` values for Express.

use super::functions::{
    FB, FCons, FFloat, FI, FI32, FI64, FLbmArray, FSym, FU32, FU64, Free, LbmFinishFlatten,
    LbmStartFlatten,
};
use super::{ExpressCallError, ExpressInterface, ExpressSlot};

/// Error returned while constructing or appending to a flat `LispBM` value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExpressFlatValueError {
    /// The firmware did not expose the requested flat-value slot.
    Unavailable(ExpressCallError),
    /// Firmware rejected the operation or the input could not fit its ABI.
    Rejected,
}

/// A flat-value message error returned when unblocking a `LispBM` context.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExpressLispMessageError {
    /// The firmware did not expose the unblock slot.
    Unavailable(ExpressCallError),
    /// Firmware rejected the message or flattening failed.
    Rejected,
}

/// Firmware-owned flattened `LispBM` value under construction.
///
/// The buffer is released through the Express `free` slot if the value is
/// dropped before ownership is transferred to `LispBM`.
#[must_use]
pub struct ExpressFlatValue<'a> {
    interface: ExpressInterface<'a>,
    pub(crate) raw: super::types::ExpressFlatValueRaw,
    finished: bool,
}

impl<'a> ExpressFlatValue<'a> {
    pub(crate) fn start(
        interface: ExpressInterface<'a>,
        buffer_size: usize,
    ) -> Result<Self, ExpressFlatValueError> {
        // SAFETY: `interface` was adopted by `ExpressLisp::from_interface` for a live v1 Express table where `LbmStartFlatten` matches its C ABI.
        let start: LbmStartFlatten = unsafe { interface.function(ExpressSlot::LbmStartFlatten) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        let mut raw = super::types::ExpressFlatValueRaw::empty();
        // SAFETY: `&mut raw` is valid writable storage for one `ExpressFlatValueRaw`.
        if unsafe { start(&raw mut raw, buffer_size) } {
            Ok(Self {
                interface,
                raw,
                finished: false,
            })
        } else {
            Err(ExpressFlatValueError::Rejected)
        }
    }

    /// Return whether firmware has finished this flat value.
    #[must_use]
    pub const fn is_finished(&self) -> bool {
        self.finished
    }

    /// Append a cons marker.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the value is already finished, the
    /// slot is absent, or firmware rejects the append.
    pub fn push_cons(&mut self) -> Result<(), ExpressFlatValueError> {
        self.ensure_open()?;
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
    /// Returns [`ExpressFlatValueError`] when the value is already finished, the
    /// slot is absent, or firmware rejects the append.
    pub fn push_symbol(&mut self, symbol: u32) -> Result<(), ExpressFlatValueError> {
        self.ensure_open()?;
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
    /// Returns [`ExpressFlatValueError`] when the value is already finished, the
    /// slot is absent, or firmware rejects the append.
    pub fn push_i(&mut self, value: i32) -> Result<(), ExpressFlatValueError> {
        self.ensure_open()?;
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
    /// Returns [`ExpressFlatValueError`] when the value is already finished, the
    /// slot is absent, or firmware rejects the append.
    pub fn push_byte(&mut self, value: u8) -> Result<(), ExpressFlatValueError> {
        self.ensure_open()?;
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
    /// Returns [`ExpressFlatValueError`] when the value is already finished, the
    /// slot is absent, or firmware rejects the append.
    pub fn push_i32(&mut self, value: i32) -> Result<(), ExpressFlatValueError> {
        self.ensure_open()?;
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
    /// Returns [`ExpressFlatValueError`] when the value is already finished, the
    /// slot is absent, or firmware rejects the append.
    pub fn push_u32(&mut self, value: u32) -> Result<(), ExpressFlatValueError> {
        self.ensure_open()?;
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
    /// Returns [`ExpressFlatValueError`] when the value is already finished, the
    /// slot is absent, or firmware rejects the append.
    pub fn push_float(&mut self, value: f32) -> Result<(), ExpressFlatValueError> {
        self.ensure_open()?;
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
    /// Returns [`ExpressFlatValueError`] when the value is already finished, the
    /// slot is absent, or firmware rejects the append.
    pub fn push_i64(&mut self, value: i64) -> Result<(), ExpressFlatValueError> {
        self.ensure_open()?;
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
    /// Returns [`ExpressFlatValueError`] when the value is already finished, the
    /// slot is absent, or firmware rejects the append.
    pub fn push_u64(&mut self, value: u64) -> Result<(), ExpressFlatValueError> {
        self.ensure_open()?;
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
    /// Returns [`ExpressFlatValueError`] when the value is already finished,
    /// `bytes.len()` exceeds `u32::MAX`, the slot is absent, or firmware rejects the append.
    pub fn push_byte_array(&mut self, bytes: &[u8]) -> Result<(), ExpressFlatValueError> {
        self.ensure_open()?;
        let count = u32::try_from(bytes.len()).map_err(|_| ExpressFlatValueError::Rejected)?;
        // SAFETY: `self.interface` is a live v1 Express table where `FLbmArray` matches `FLbmArray`.
        let push: FLbmArray = unsafe { self.interface.function(ExpressSlot::FLbmArray) }
            .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer and `bytes` is readable for `count` bytes;
        // `f_lbm_array` only reads the source bytes despite taking `*mut u8` in C.
        accepted(unsafe { push(&raw mut self.raw, count, bytes.as_ptr().cast_mut()) })
    }

    /// Finish this value before transferring it to `LispBM`.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the finish slot is absent or
    /// firmware rejects finalization.
    pub fn finish(&mut self) -> Result<(), ExpressFlatValueError> {
        if self.finished {
            return Ok(());
        }
        // SAFETY: `self.interface` is a live v1 Express table where `LbmFinishFlatten` matches its C ABI.
        let finish: LbmFinishFlatten =
            unsafe { self.interface.function(ExpressSlot::LbmFinishFlatten) }
                .map_err(ExpressFlatValueError::Unavailable)?;
        // SAFETY: `self.raw` is an open flat-value buffer owned exclusively by `self`.
        accepted(unsafe { finish(&raw mut self.raw) })?;
        self.finished = true;
        Ok(())
    }

    pub(crate) fn relinquish(&mut self) {
        self.raw.buf = core::ptr::null_mut();
    }

    fn ensure_open(&self) -> Result<(), ExpressFlatValueError> {
        (!self.finished)
            .then_some(())
            .ok_or(ExpressFlatValueError::Rejected)
    }
}

fn accepted(result: bool) -> Result<(), ExpressFlatValueError> {
    result.then_some(()).ok_or(ExpressFlatValueError::Rejected)
}

impl Drop for ExpressFlatValue<'_> {
    fn drop(&mut self) {
        if self.raw.buf.is_null() {
            return;
        }
        // SAFETY: `self.interface` is a live v1 Express table where `Free` matches `Free`.
        let Ok(free) = (unsafe { self.interface.function::<Free>(ExpressSlot::Free) }) else {
            return;
        };
        // SAFETY: `self.raw.buf` was allocated by `lbm_start_flatten` and has not been relinquished to LispBM.
        unsafe { free(self.raw.buf.cast()) };
        self.raw.buf = core::ptr::null_mut();
    }
}

#[cfg(test)]
mod tests {
    use super::{ExpressFlatValue, ExpressFlatValueError};
    use crate::express::ExpressInterface;

    fn finished_value() -> ExpressFlatValue<'static> {
        static WORDS: [u32; 1] = [1];
        let interface = ExpressInterface::from_words(&WORDS).expect("version");
        ExpressFlatValue {
            interface,
            raw: super::super::types::ExpressFlatValueRaw::empty(),
            finished: true,
        }
    }

    #[test]
    fn finished_values_reject_appends_and_finish_is_idempotent() {
        let mut value = finished_value();
        assert_eq!(value.push_i(1), Err(ExpressFlatValueError::Rejected));
        assert_eq!(value.finish(), Ok(()));
    }
}
