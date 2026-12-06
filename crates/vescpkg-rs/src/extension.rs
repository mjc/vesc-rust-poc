//! `LispBM` extension descriptor validation and registration errors.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::ffi::CStr;

use vescpkg_rs_sys::raw::LbmFlatValue;
use vescpkg_rs_sys::{ExtensionHandler, LbmValue};

const LBM_INT_TAG: u32 = 0x8;
const LBM_VALUE_SHIFT: u32 = 4;
#[cfg(any(test, not(target_arch = "arm")))]
const LBM_TRUE: u32 = 2 << LBM_VALUE_SHIFT;
#[cfg(any(test, not(target_arch = "arm")))]
const LBM_EERROR: u32 = 0x40;
const LBM_VALUE_TAG_MASK: u32 = (1 << LBM_VALUE_SHIFT) - 1;
const LBM_INT_MIN: i32 = -(1 << 27);
const LBM_INT_MAX: i32 = (1 << 27) - 1;

const fn encode_integer(value: i32) -> u32 {
    value.wrapping_shl(LBM_VALUE_SHIFT).cast_unsigned() | LBM_INT_TAG
}

const fn decode_integer(value: u32) -> i32 {
    value.cast_signed() >> LBM_VALUE_SHIFT
}

const fn is_integer(value: u32) -> bool {
    value & LBM_VALUE_TAG_MASK == LBM_INT_TAG
}

/// A `LispBM` value that can only be produced by the SDK's typed argument API.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LispValue(LbmValue);

/// A firmware symbol identifier suitable for encoding into a `LispBM` value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LispSymbol(u32);

impl LispSymbol {
    /// Construct a symbol identifier returned by firmware symbol lookup.
    #[must_use]
    pub const fn new(raw: u32) -> Self {
        Self(raw)
    }

    /// Return the firmware symbol identifier.
    #[must_use]
    pub const fn raw(self) -> u32 {
        self.0
    }

    /// Look up a firmware symbol by name without letting the borrowed name escape.
    #[cfg(not(test))]
    #[must_use]
    pub fn lookup(name: crate::FirmwareStr<'_>) -> Option<Self> {
        let mut symbol = 0;
        // SAFETY: `name` is a NUL-terminated `FirmwareStr` valid for this call
        // and `&raw mut symbol` points to an aligned writable `u32`.
        let result = unsafe {
            crate::ffi::lbm_get_symbol_by_name(name.as_ptr().cast_mut(), &raw mut symbol)
        };
        (result != 0).then_some(Self::new(symbol))
    }
}

/// A `LispBM` evaluator context identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LispContextId(u32);

impl LispContextId {
    /// Construct a context identifier supplied by firmware.
    #[must_use]
    pub const fn new(raw: u32) -> Self {
        Self(raw)
    }

    /// Return the firmware context identifier.
    #[must_use]
    pub const fn raw(self) -> u32 {
        self.0
    }
}

/// Failure returned when firmware rejects a `LispBM` process message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LispMessageError {
    /// The target context did not accept the message.
    Rejected,
}

impl_error!(LispMessageError {
    Rejected => "LispBM context rejected the message",
});

/// Failure while appending or finishing a firmware-owned flat `LispBM` value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LispFlatValueError {
    /// The flat value has already been finished and cannot accept more data.
    AlreadyFinished,
    /// The requested byte-array length cannot fit the firmware ABI width.
    LengthOverflow,
    /// Firmware rejected the constructor or finish operation.
    Rejected,
}

impl core::fmt::Display for LispFlatValueError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str(match self {
            Self::AlreadyFinished => "flat LispBM value is already finished",
            Self::LengthOverflow => "flat LispBM byte-array length exceeds the firmware ABI",
            Self::Rejected => "firmware rejected the flat LispBM value operation",
        })
    }
}

impl core::error::Error for LispFlatValueError {}

/// Failure returned while traversing a `LispBM` list.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LispListError {
    /// The list ended in a non-`nil` value instead of a proper list tail.
    ImproperTail,
}

impl core::fmt::Display for LispListError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::ImproperTail => formatter.write_str("LispBM list has an improper tail"),
        }
    }
}

impl core::error::Error for LispListError {}

/// Scoped traversal state for a `LispBM` list value.
#[cfg_attr(test, allow(dead_code))]
pub struct LispList {
    next: LispValue,
}

#[cfg(not(test))]
impl LispList {
    /// Return the next list element, or an explicit error for an improper tail.
    pub fn next_value(&mut self) -> Result<Option<LispValue>, LispListError> {
        if self.next.is_nil() {
            return Ok(None);
        }
        if !self.next.is_cons() {
            return Err(LispListError::ImproperTail);
        }
        let value = self.next.car().ok_or(LispListError::ImproperTail)?;
        self.next = self.next.cdr().ok_or(LispListError::ImproperTail)?;
        Ok(Some(value))
    }
}

#[cfg(not(test))]
impl Iterator for LispList {
    type Item = Result<LispValue, LispListError>;

    fn next(&mut self) -> Option<Self::Item> {
        match self.next_value() {
            Ok(Some(value)) => Some(Ok(value)),
            Ok(None) => None,
            Err(error) => {
                self.next = LispValue::nil();
                Some(Err(error))
            }
        }
    }
}

/// Process controls available while an extension callback is executing.
pub struct LispProcess;

/// A firmware-owned flattened `LispBM` value under construction.
///
/// The firmware exposes these constructors as optional ABI slots.
/// The buffer is reclaimed if the value is dropped without being accepted by
/// a context; a successful unblock transfers ownership to `LispBM`.
#[cfg_attr(not(test), must_use)]
#[cfg_attr(test, allow(dead_code))]
pub struct LispFlatValue {
    raw: LbmFlatValue,
    finished: bool,
}

#[cfg(not(test))]
impl LispFlatValue {
    /// Start a flattened value with a firmware-allocated buffer.
    #[must_use]
    pub fn try_new(buffer_size: usize) -> Option<Self> {
        let mut raw = LbmFlatValue {
            buf: core::ptr::null_mut(),
            buf_size: 0,
            buf_pos: 0,
        };
        // SAFETY: `&raw mut raw` is a valid aligned `LbmFlatValue` initialized
        // by firmware when `lbm_start_flatten` returns `Some(true)`.
        (unsafe { crate::ffi::lbm_start_flatten(&raw mut raw, buffer_size) } == Some(true))
            .then_some(Self {
                raw,
                finished: false,
            })
    }

    fn append_with(
        &mut self,
        append: impl FnOnce(&mut LbmFlatValue) -> Option<bool>,
    ) -> Result<(), LispFlatValueError> {
        if self.finished {
            return Err(LispFlatValueError::AlreadyFinished);
        }
        (append(&mut self.raw) == Some(true))
            .then_some(())
            .ok_or(LispFlatValueError::Rejected)
    }

    /// Append a cons marker.
    pub fn push_cons(&mut self) -> Result<(), LispFlatValueError> {
        // SAFETY: `raw` is an active unfinished `LbmFlatValue` owned by `self`.
        self.append_with(|raw| unsafe { crate::ffi::f_cons(raw) })
    }

    /// Append a symbol identifier.
    pub fn push_symbol(&mut self, symbol: LispSymbol) -> Result<(), LispFlatValueError> {
        // SAFETY: `raw` is an active unfinished `LbmFlatValue` owned by `self`.
        self.append_with(|raw| unsafe { crate::ffi::f_sym(raw, symbol.raw()) })
    }

    /// Append a signed 32-bit value.
    pub fn push_i32(&mut self, value: i32) -> Result<(), LispFlatValueError> {
        // SAFETY: `raw` is an active unfinished `LbmFlatValue` owned by `self`.
        self.append_with(|raw| unsafe { crate::ffi::f_i32(raw, value) })
    }

    /// Append an immediate `LispBM` integer using the compact flat-value tag.
    pub fn push_i(&mut self, value: i32) -> Result<(), LispFlatValueError> {
        // SAFETY: `raw` is an active unfinished `LbmFlatValue` owned by `self`.
        self.append_with(|raw| unsafe { crate::ffi::f_i(raw, value) })
    }

    /// Append an unsigned 32-bit value.
    pub fn push_u32(&mut self, value: u32) -> Result<(), LispFlatValueError> {
        // SAFETY: `raw` is an active unfinished `LbmFlatValue` owned by `self`.
        self.append_with(|raw| unsafe { crate::ffi::f_u32(raw, value) })
    }

    /// Append an `f32` value.
    pub fn push_float(&mut self, value: f32) -> Result<(), LispFlatValueError> {
        // SAFETY: `raw` is an active unfinished `LbmFlatValue` owned by `self`.
        self.append_with(|raw| unsafe { crate::ffi::f_float(raw, value) })
    }

    /// Append a byte value.
    pub fn push_byte(&mut self, value: u8) -> Result<(), LispFlatValueError> {
        // SAFETY: `raw` is an active unfinished `LbmFlatValue` owned by `self`.
        self.append_with(|raw| unsafe { crate::ffi::f_b(raw, value) })
    }

    /// Append a signed 64-bit value.
    pub fn push_i64(&mut self, value: i64) -> Result<(), LispFlatValueError> {
        // SAFETY: `raw` is an active unfinished `LbmFlatValue` owned by `self`.
        self.append_with(|raw| unsafe { crate::ffi::f_i64(raw, value) })
    }

    /// Append an unsigned 64-bit value.
    pub fn push_u64(&mut self, value: u64) -> Result<(), LispFlatValueError> {
        // SAFETY: `raw` is an active unfinished `LbmFlatValue` owned by `self`.
        self.append_with(|raw| unsafe { crate::ffi::f_u64(raw, value) })
    }

    /// Append a byte array copied by firmware into the flattened value.
    pub fn push_byte_array(&mut self, bytes: &[u8]) -> Result<(), LispFlatValueError> {
        if self.finished {
            return Err(LispFlatValueError::AlreadyFinished);
        }
        let count = u32::try_from(bytes.len()).map_err(|_| LispFlatValueError::LengthOverflow)?;
        // SAFETY: `raw` is an active unfinished `LbmFlatValue` owned by `self`
        // and `bytes` points to `count` readable bytes copied during this call.
        self.append_with(|raw| unsafe {
            crate::ffi::f_lbm_array(raw, count, bytes.as_ptr().cast_mut())
        })
    }

    /// Finish the flattened value before passing it to `LispBM`.
    pub fn finish(&mut self) -> Result<(), LispFlatValueError> {
        if self.finished {
            return Ok(());
        }
        // SAFETY: `&raw mut self.raw` is an active unfinished `LbmFlatValue` owned by `self`.
        if unsafe { crate::ffi::lbm_finish_flatten(&raw mut self.raw) } == Some(true) {
            self.finished = true;
            Ok(())
        } else {
            Err(LispFlatValueError::Rejected)
        }
    }
}

#[cfg(not(test))]
impl Drop for LispFlatValue {
    fn drop(&mut self) {
        if !self.raw.buf.is_null() {
            // SAFETY: `self.raw.buf` was allocated by `lbm_start_flatten`, was
            // not transferred by `unblock_flat`, and is freed once here.
            unsafe { crate::ffi::vesc_free(self.raw.buf.cast()) };
            self.raw.buf = core::ptr::null_mut();
        }
    }
}

impl LispProcess {
    /// Pause `LispBM` evaluation after retaining at least `minimum_free` words.
    #[cfg(not(test))]
    pub fn pause_evaluation(minimum_free: u32) {
        // SAFETY: `lbm_pause_eval_with_gc` takes a scalar word count with no pointers.
        unsafe { crate::ffi::lbm_pause_eval_with_gc(minimum_free) };
    }

    /// Continue `LispBM` evaluation after a prior pause.
    #[cfg(not(test))]
    pub fn continue_evaluation() {
        // SAFETY: `lbm_continue_eval` takes no pointers and resumes `LispBM` evaluation.
        unsafe { crate::ffi::lbm_continue_eval() };
    }

    /// Return whether `LispBM` evaluation is currently paused.
    #[cfg(not(test))]
    #[must_use]
    pub fn is_evaluation_paused() -> bool {
        // SAFETY: `lbm_eval_is_paused` takes no pointers and reads evaluator state.
        unsafe { crate::ffi::lbm_eval_is_paused() }
    }

    /// Set a static error reason retained by the current `LispBM` evaluation.
    #[cfg(not(test))]
    #[must_use]
    pub fn set_error_reason(reason: crate::FirmwareStr<'static>) -> i32 {
        // SAFETY: `reason` is a `'static` NUL-terminated C string so firmware
        // may retain the pointer after this call returns.
        unsafe { crate::ffi::lbm_set_error_reason(reason.as_ptr().cast_mut()) }
    }

    /// Return the context currently executing the extension callback.
    #[cfg(not(test))]
    #[must_use]
    pub fn current() -> LispContextId {
        // SAFETY: `lbm_get_current_cid` takes no pointers and reads the current context ID.
        LispContextId::new(unsafe { crate::ffi::lbm_get_current_cid() })
    }

    /// Block the current extension context until firmware unblocks it.
    #[cfg(not(test))]
    pub fn block_current() {
        // SAFETY: `lbm_block_ctx_from_extension` takes no pointers and blocks the current context.
        unsafe { crate::ffi::lbm_block_ctx_from_extension() }
    }

    /// Unblock a context with an unboxed `LispBM` value.
    #[cfg(not(test))]
    pub fn unblock(context: LispContextId, value: LispValue) -> Result<(), LispMessageError> {
        // SAFETY: `context` and `value` are valid firmware `LispBM` scalar handles.
        match unsafe { crate::ffi::lbm_unblock_ctx_unboxed(context.raw(), value.raw()) } {
            Some(true) => Ok(()),
            Some(false) | None => Err(LispMessageError::Rejected),
        }
    }

    /// Unblock a context with a finished flattened value.
    #[cfg(not(test))]
    pub fn unblock_flat(
        context: LispContextId,
        mut value: LispFlatValue,
    ) -> Result<(), LispMessageError> {
        value.finish().map_err(|_| LispMessageError::Rejected)?;
        // SAFETY: `value.raw` is a finished `LbmFlatValue` owned by `value`;
        // on `Some(true)` firmware takes ownership of `value.raw.buf` and we
        // null it so `Drop` will not double-free it.
        let result = unsafe { crate::ffi::lbm_unblock_ctx(context.raw(), &raw mut value.raw) };
        if result == Some(true) {
            value.raw.buf = core::ptr::null_mut();
            Ok(())
        } else {
            Err(LispMessageError::Rejected)
        }
    }
}

impl LispValue {
    /// Convert any `LispBM` numeric value to an `f32`.
    #[cfg(not(test))]
    #[must_use]
    pub fn decode_number_as_f32(self) -> Option<f32> {
        crate::lifecycle_core::LbmApi::new(crate::bindings::RealBindings)
            .decode_number_as_f32(self.raw())
    }

    /// Widen a firmware numeric value to `f64` without adding a double ABI.
    #[cfg(not(test))]
    pub fn decode_number_as_f64(self) -> Option<f64> {
        self.decode_number_as_f32().map(f64::from)
    }

    /// Decode an `f32` only when the value is a non-integer `LispBM` number.
    #[cfg(not(test))]
    #[must_use]
    pub fn decode_f32_exact(self) -> Option<f32> {
        (!self.is_integer() && self.is_number()).then(|| {
            // SAFETY: `self.raw()` was validated as a live `LispBM` number above.
            unsafe { crate::ffi::lbm_dec_as_float(self.raw()) }
        })
    }

    /// Decode an exact `LispBM` float widened to `f64`.
    #[cfg(not(test))]
    pub fn decode_f64_exact(self) -> Option<f64> {
        self.decode_f32_exact().map(f64::from)
    }

    /// Decode this value only when it is an immediate `LispBM` integer.
    #[must_use]
    pub fn decode_i32_exact(self) -> Option<i32> {
        is_integer(self.raw().0).then(|| decode_integer(self.raw().0))
    }

    /// Decode an immediate `LispBM` integer exactly when it is non-negative.
    #[must_use]
    pub fn decode_u32_exact(self) -> Option<u32> {
        self.decode_i32_exact()
            .and_then(|value| value.try_into().ok())
    }

    /// Decode an immediate `LispBM` integer exactly as an `i64`.
    ///
    /// The result is widened from the firmware's immediate payload; this does
    /// not claim to decode a wider flat value.
    pub fn decode_i64_exact(self) -> Option<i64> {
        self.decode_i32_exact().map(i64::from)
    }

    /// Decode an immediate non-negative `LispBM` integer exactly as a `u64`.
    pub fn decode_u64_exact(self) -> Option<u64> {
        self.decode_u32_exact().map(u64::from)
    }

    /// Convert a firmware-classified numeric value to an unsigned integer.
    #[cfg(not(test))]
    #[must_use]
    pub fn decode_number_as_u32(self) -> Option<u32> {
        self.is_number().then(|| {
            // SAFETY: `self.raw()` was validated as a live `LispBM` number above.
            unsafe { crate::ffi::lbm_dec_as_u32(self.raw()) }
        })
    }

    /// Convert a firmware-classified numeric value to a widened unsigned integer.
    ///
    /// The pinned VESC ABI exposes a 32-bit scalar decoder; wider `LispBM` values
    /// are constructed through [`LispFlatValue`] when needed.
    #[cfg(not(test))]
    pub fn decode_number_as_u64(self) -> Option<u64> {
        self.decode_number_as_u32().map(u64::from)
    }

    /// Encode an unsigned integer through the firmware's `LispBM` representation.
    #[cfg(not(test))]
    #[must_use]
    pub fn from_u32(value: u32) -> Self {
        // SAFETY: `lbm_enc_u32` takes a scalar integer and encodes a `LispBM` value.
        Self::from_raw(unsafe { crate::ffi::lbm_enc_u32(value) })
    }

    /// Encode a signed integer through the firmware's `LispBM` representation.
    #[cfg(not(test))]
    #[must_use]
    pub fn from_i32(value: i32) -> Self {
        // SAFETY: `lbm_enc_i` takes a scalar integer and encodes a `LispBM` value.
        Self::from_raw(unsafe { crate::ffi::lbm_enc_i(value) })
    }

    /// Encode an `f32` through the firmware's `LispBM` representation.
    #[cfg(not(test))]
    #[must_use]
    pub fn from_f32(value: f32) -> Self {
        // SAFETY: `lbm_enc_float` takes a scalar float and encodes a `LispBM` value.
        Self::from_raw(unsafe { crate::ffi::lbm_enc_float(value) })
    }

    /// Encode a `f64` only when its value is exactly representable by the
    /// firmware's `f32` `LispBM` encoder.
    #[cfg(not(test))]
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::float_cmp,
        reason = "exact round-trip equality defines representability"
    )]
    pub fn from_f64(value: f64) -> Option<Self> {
        let narrowed = value as f32;
        (!value.is_nan() && f64::from(narrowed) == value).then(|| Self::from_f32(narrowed))
    }

    /// Decode a `LispBM` character value.
    #[cfg(not(test))]
    #[must_use]
    pub fn decode_char(self) -> Option<u8> {
        self.is_char().then(|| {
            // SAFETY: `self.raw()` was validated as a live `LispBM` character above.
            unsafe { crate::ffi::lbm_dec_char(self.raw()) }
        })
    }

    /// Encode a byte as a `LispBM` character value.
    #[cfg(not(test))]
    #[must_use]
    pub fn from_char(value: u8) -> Self {
        // SAFETY: `lbm_enc_char` takes a scalar byte and encodes a `LispBM` value.
        Self::from_raw(unsafe { crate::ffi::lbm_enc_char(value) })
    }

    /// Return whether this value is an immediate `LispBM` integer.
    #[must_use]
    pub const fn is_integer(self) -> bool {
        is_integer(self.raw().0)
    }

    /// Return whether firmware classifies this value as numeric.
    #[must_use]
    pub fn is_number(self) -> bool {
        // SAFETY: `self.raw()` is a firmware `LispBM` value handle.
        unsafe { crate::ffi::lbm_is_number(self.raw()) }
    }

    /// Return whether firmware classifies this value as a character.
    #[must_use]
    pub fn is_char(self) -> bool {
        // SAFETY: `self.raw()` is a firmware `LispBM` value handle.
        unsafe { crate::ffi::lbm_is_char(self.raw()) }
    }

    /// Return whether firmware classifies this value as a symbol.
    #[must_use]
    pub fn is_symbol(self) -> bool {
        // SAFETY: `self.raw()` is a firmware `LispBM` value handle.
        unsafe { crate::ffi::lbm_is_symbol(self.raw()) }
    }

    /// Return whether firmware classifies this value as a cons cell.
    #[must_use]
    pub fn is_cons(self) -> bool {
        // SAFETY: `self.raw()` is a firmware `LispBM` value handle.
        unsafe { crate::ffi::lbm_is_cons(self.raw()) }
    }

    /// Return whether this value is a proper nil-terminated `LispBM` list.
    ///
    /// This walks the cons chain because the pinned ABI exposes no separate
    /// list predicate; an improper cons tail therefore returns `false`.
    #[cfg(not(test))]
    #[must_use]
    pub fn is_list(self) -> bool {
        let mut list = self.list();
        loop {
            match list.next_value() {
                Ok(Some(_)) => {}
                Ok(None) => return true,
                Err(LispListError::ImproperTail) => return false,
            }
        }
    }

    /// Return whether firmware classifies this value as a byte array.
    #[must_use]
    pub fn is_byte_array(self) -> bool {
        // SAFETY: `self.raw()` is a firmware `LispBM` value handle.
        unsafe { crate::ffi::lbm_is_byte_array(self.raw()) }
    }

    /// Return whether this value is an array in the pinned `LispBM` runtime.
    #[must_use]
    pub fn is_array(self) -> bool {
        self.is_byte_array()
    }

    /// Return whether this value is the canonical `LispBM` nil value.
    #[must_use]
    pub fn is_nil(self) -> bool {
        self == Self::nil()
    }

    /// Return whether this value is the canonical `LispBM` true value.
    #[must_use]
    pub fn is_true(self) -> bool {
        self == Self::true_value()
    }

    /// Allocate a `LispBM` byte array through the firmware allocator.
    #[must_use]
    /// Allocate a `LispBM` byte array through the firmware allocator.
    pub fn try_byte_array(len: usize) -> Option<Self> {
        let len = u32::try_from(len).ok()?;
        let mut value = LbmValue(0);
        // SAFETY: `&raw mut value` points to a valid, aligned writable `LbmValue`
        // slot for the duration of the firmware allocation call.
        unsafe { crate::ffi::lbm_create_byte_array(&raw mut value, len) }
            .then(|| Self::from_raw(value))
    }

    /// Borrow firmware-owned C-string bytes from a `LispBM` byte array for the
    /// duration of a callback.
    ///
    /// The callback boundary prevents the returned `&str` from escaping the
    /// evaluation that owns the `LispBM` storage.
    ///
    /// # Safety
    ///
    /// `VESC_IF` exposes only `lbm_is_byte_array` and `lbm_dec_str`, with no
    /// byte-array length accessor or string-specific predicate. When `self` is
    /// a `LispBM` byte array, the caller must ensure its firmware-owned buffer
    /// contains a terminating NUL byte within its valid allocation and remains
    /// live and unmutated for the duration of this call.
    #[cfg(not(test))]
    pub unsafe fn with_str<R>(self, f: impl FnOnce(&str) -> R) -> Option<R> {
        if !self.is_byte_array() {
            return None;
        }
        // SAFETY: `self.raw()` was validated as a live `LispBM` byte array above.
        let pointer = unsafe { crate::ffi::lbm_dec_str(self.raw()) };
        (!pointer.is_null()).then(|| {
            // SAFETY: the caller guarantees the byte array contains a NUL
            // terminator within its live firmware-owned allocation and is not
            // mutated during this callback.
            let value = unsafe { CStr::from_ptr(pointer) }.to_str().ok()?;
            Some(f(value))
        })?
    }

    /// Encode a firmware symbol identifier as a `LispBM` value.
    #[cfg(not(test))]
    #[must_use]
    pub fn from_symbol(symbol: LispSymbol) -> Self {
        // SAFETY: `symbol.raw()` is a scalar `LispBM` symbol identifier.
        Self::from_raw(unsafe { crate::ffi::lbm_enc_sym(symbol.raw()) })
    }

    /// Decode a `LispBM` symbol identifier when this value is a symbol.
    #[cfg(not(test))]
    #[must_use]
    pub fn symbol_id(self) -> Option<LispSymbol> {
        self.is_symbol().then(|| {
            // SAFETY: `self.raw()` was validated as a `LispBM` symbol above.
            LispSymbol::new(unsafe { crate::ffi::lbm_dec_sym(self.raw()) })
        })
    }

    /// Send this value to a running `LispBM` context.
    #[cfg(not(test))]
    pub fn send_to(self, context: LispContextId) -> Result<(), LispMessageError> {
        // SAFETY: `context` and `self` are valid firmware `LispBM` scalar handles.
        (unsafe { crate::ffi::lbm_send_message(context.raw(), self.raw()) } == 1)
            .then_some(())
            .ok_or(LispMessageError::Rejected)
    }

    /// Construct a `LispBM` cons cell from two owned value handles.
    #[cfg(not(test))]
    #[must_use]
    pub fn cons(car: Self, cdr: Self) -> Self {
        // SAFETY: `car` and `cdr` are valid firmware `LispBM` values.
        Self::from_raw(unsafe { crate::ffi::lbm_cons(car.raw(), cdr.raw()) })
    }

    /// Start checked traversal of this value as a proper `LispBM` list.
    #[cfg(not(test))]
    #[must_use]
    pub fn list(self) -> LispList {
        LispList { next: self }
    }

    /// Read the head of a cons cell while preserving its firmware ownership.
    #[cfg(not(test))]
    #[must_use]
    pub fn car(self) -> Option<Self> {
        self.is_cons().then(|| {
            // SAFETY: `self.raw()` was validated as a live `LispBM` cons cell above.
            Self::from_raw(unsafe { crate::ffi::lbm_car(self.raw()) })
        })
    }

    /// Read the tail of a cons cell while preserving its firmware ownership.
    #[cfg(not(test))]
    #[must_use]
    pub fn cdr(self) -> Option<Self> {
        self.is_cons().then(|| {
            // SAFETY: `self.raw()` was validated as a live `LispBM` cons cell above.
            Self::from_raw(unsafe { crate::ffi::lbm_cdr(self.raw()) })
        })
    }

    /// Destructively reverse a firmware-owned list while retaining its handle.
    #[cfg(not(test))]
    #[must_use]
    pub fn reverse_list(self) -> Option<Self> {
        self.is_cons().then(|| {
            // SAFETY: `self.raw()` was validated as a live `LispBM` cons cell above.
            Self::from_raw(unsafe { crate::ffi::lbm_list_destructive_reverse(self.raw()) })
        })
    }

    /// Convert any `LispBM` numeric value to an `i32`.
    #[cfg(not(test))]
    #[must_use]
    pub fn decode_number_as_i32(self) -> Option<i32> {
        crate::lifecycle_core::LbmApi::new(crate::bindings::RealBindings)
            .decode_number_as_i32(self.raw())
    }

    /// Convert a firmware-classified numeric value to a widened signed integer.
    ///
    /// The pinned VESC ABI exposes a 32-bit scalar decoder; wider `LispBM` values
    /// are constructed through [`LispFlatValue`] when needed.
    #[cfg(not(test))]
    pub fn decode_number_as_i64(self) -> Option<i64> {
        self.decode_number_as_i32().map(i64::from)
    }

    /// Return `LispBM` true.
    #[must_use]
    pub fn true_value() -> Self {
        #[cfg(all(not(test), target_arch = "arm"))]
        {
            Self::from_raw(
                crate::lifecycle_core::LbmApi::new(crate::bindings::RealBindings).encode_true(),
            )
        }
        #[cfg(any(test, not(target_arch = "arm")))]
        {
            Self(LbmValue(LBM_TRUE))
        }
    }

    /// Return `LispBM` nil.
    #[must_use]
    pub fn nil() -> Self {
        #[cfg(all(not(test), target_arch = "arm"))]
        {
            Self::from_raw(
                crate::lifecycle_core::LbmApi::new(crate::bindings::RealBindings).encode_nil(),
            )
        }
        #[cfg(any(test, not(target_arch = "arm")))]
        {
            Self(LbmValue(0))
        }
    }

    /// Return `LispBM`'s canonical extension error symbol.
    #[must_use]
    pub fn error_value() -> Self {
        #[cfg(all(not(test), target_arch = "arm"))]
        {
            // SAFETY: `lbm_enc_sym_eerror` takes no pointers and returns the
            // firmware's canonical error symbol through `VESC_IF`.
            Self::from_raw(unsafe { crate::ffi::lbm_enc_sym_eerror() })
        }
        #[cfg(any(test, not(target_arch = "arm")))]
        {
            Self(LbmValue(LBM_EERROR))
        }
    }

    /// Convert a Rust boolean to `LispBM` true or nil.
    #[must_use]
    pub fn boolean(value: bool) -> Self {
        if value {
            Self::true_value()
        } else {
            Self::nil()
        }
    }

    pub(crate) const fn raw(self) -> LbmValue {
        self.0
    }

    pub(crate) const fn from_raw(value: LbmValue) -> Self {
        Self(value)
    }
}

/// Error returned when an integer cannot use `LispBM`'s immediate representation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LispIntegerError {
    value: i32,
}

impl LispIntegerError {
    /// Return the rejected integer.
    #[must_use]
    pub const fn value(self) -> i32 {
        self.value
    }
}

impl core::fmt::Display for LispIntegerError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        #[cfg(any(test, feature = "fmt"))]
        {
            write!(
                f,
                "{} is outside LispBM's immediate integer range",
                self.value
            )
        }
        #[cfg(not(any(test, feature = "fmt")))]
        {
            f.write_str("value is outside LispBM's immediate integer range")
        }
    }
}

impl core::error::Error for LispIntegerError {}

impl TryFrom<i32> for LispValue {
    type Error = LispIntegerError;

    fn try_from(value: i32) -> Result<Self, Self::Error> {
        (LBM_INT_MIN..=LBM_INT_MAX)
            .contains(&value)
            .then(|| Self(LbmValue(encode_integer(value))))
            .ok_or(LispIntegerError { value })
    }
}

/// Errors returned when extension registration fails.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ExtensionRegistrationError {
    /// Firmware rejected the registration request.
    FirmwareRejected,
}

/// Result of registering a package's `LispBM` extension table.
///
/// VESC exposes extension insertion but not removal through `VESC_IF`, so a
/// batch can be partially registered. Once any entry succeeds, the SDK keeps
/// the native image loaded even if later package startup reports failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExtensionRegistration {
    requested: usize,
    registered: usize,
}

impl ExtensionRegistration {
    pub(crate) const fn new(requested: usize, registered: usize) -> Self {
        Self {
            requested,
            registered,
        }
    }

    /// Return how many extension handlers firmware accepted.
    #[must_use]
    pub const fn registered(self) -> usize {
        self.registered
    }

    /// Return whether firmware accepted every requested extension.
    #[must_use]
    pub const fn is_complete(self) -> bool {
        self.registered == self.requested
    }
}

/// A static name assigned to a `LispBM` extension.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct ExtensionName(&'static [u8]);

impl ExtensionName {
    /// Build a name from the terminated storage generated by `extension_name!`.
    #[doc(hidden)]
    #[must_use]
    pub const fn __from_terminated(name: &'static str) -> Option<Self> {
        let bytes = name.as_bytes();
        if !matches!(bytes, [b'e', b'x', b't', b'-', ..]) {
            return None;
        }
        match CStr::from_bytes_with_nul(bytes) {
            Ok(_) => Some(Self(name.as_bytes())),
            Err(_) => None,
        }
    }

    /// Supply a type-correct value for the unreachable invalid macro branch.
    #[doc(hidden)]
    #[must_use]
    pub const fn __invalid() -> Self {
        Self(b"ext-invalid\0")
    }

    pub(crate) const fn as_cstr(self) -> &'static CStr {
        // SAFETY: the macro support hook validates the terminating NUL byte.
        unsafe { CStr::from_bytes_with_nul_unchecked(self.0) }
    }

    /// Return the validated Rust extension name without its ABI terminator.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        let bytes = self.0.strip_suffix(&[0]).unwrap_or(self.0);
        // SAFETY: the macro support hook accepts only valid C strings built
        // from UTF-8 Rust string literals.
        unsafe { core::str::from_utf8_unchecked(bytes) }
    }
}

/// Create a checked static `LispBM` extension name from a Rust string literal.
#[macro_export]
macro_rules! extension_name {
    ($name:literal) => {
        const {
            const NAME: Option<$crate::ExtensionName> =
                $crate::ExtensionName::__from_terminated(concat!($name, "\0"));
            // A mismatched array length makes an invalid literal a compile
            // error without placing a panic path in an embedded package.
            const _: [(); 1] = [(); NAME.is_some() as usize];
            match NAME {
                Some(name) => name,
                None => $crate::ExtensionName::__invalid(),
            }
        }
    };
}

/// A validated extension registration request.
#[derive(Clone, Copy)]
pub struct ExtensionDescriptor {
    name: ExtensionName,
    handler: ExtensionHandler,
    state_type: Option<fn() -> core::any::TypeId>,
}

impl ExtensionDescriptor {
    pub(crate) const fn from_handler(name: ExtensionName, handler: ExtensionHandler) -> Self {
        Self {
            name,
            handler,
            state_type: None,
        }
    }

    /// Build a descriptor for a stateless extension function without a trait wrapper.
    ///
    /// Pass a zero-sized `Send + Sync` function item or non-capturing closure
    /// directly; capturing closures, non-thread-safe ZST tokens, and coerced
    /// function pointers are rejected at compile time.
    ///
    /// ```compile_fail
    /// use core::marker::PhantomData;
    /// use vescpkg_rs::{ExtensionDescriptor, LispArgs, LispValue, extension_name};
    ///
    /// #[derive(Clone, Copy)]
    /// struct NotSend(PhantomData<*mut ()>);
    ///
    /// let token = NotSend(PhantomData);
    /// let _ = ExtensionDescriptor::stateless(extension_name!("bad"), move |_args: LispArgs<'_>| {
    ///     let _ = token;
    ///     LispValue::nil()
    /// });
    /// ```
    #[must_use]
    pub const fn stateless<F>(name: ExtensionName, func: F) -> Self
    where
        F: Fn(LispArgs<'_>) -> LispValue + Copy + Send + Sync + 'static,
    {
        const {
            assert!(
                core::mem::size_of::<F>() == 0,
                "stateless extension callback must be a zero-sized function item or non-capturing closure"
            );
        }
        let _ = func;
        Self::from_handler(name, stateless_lbm_extension_handler::<F>)
    }

    /// Build a descriptor for a stateless typed extension callback.
    #[must_use]
    pub fn typed<T: LbmExtension>(name: ExtensionName) -> Self {
        Self::from_handler(name, lbm_extension_handler::<T>)
    }

    /// Build a descriptor for a runtime-state-backed typed extension callback.
    #[must_use]
    pub fn stateful<T: StatefulLbmExtension>(name: ExtensionName) -> Self {
        Self {
            name,
            handler: stateful_lbm_extension_handler::<T>,
            state_type: Some(runtime_state_type::<T::State>),
        }
    }

    /// Return the descriptor name.
    #[must_use]
    pub const fn name(self) -> ExtensionName {
        self.name
    }

    /// Return the descriptor handler.
    pub(crate) const fn handler(self) -> ExtensionHandler {
        self.handler
    }

    pub(crate) fn state_type(self) -> Option<core::any::TypeId> {
        self.state_type.map(|state_type| state_type())
    }
}

fn runtime_state_type<T: 'static>() -> core::any::TypeId {
    core::any::TypeId::of::<T>()
}

/// Typed `LispBM` extension callback arguments.
#[derive(Clone, Copy)]
pub struct LispArgs<'a> {
    values: &'a [LbmValue],
}

impl LispArgs<'static> {
    /// Construct an empty extension argument list.
    #[must_use]
    pub const fn empty() -> Self {
        Self { values: &[] }
    }
}

impl LispArgs<'_> {
    /// Construct extension arguments from encoded values in host tests.
    #[cfg(feature = "test-support")]
    #[must_use]
    pub fn from_values(values: &[LispValue]) -> LispArgs<'_> {
        // SAFETY: `LispValue` is transparent over `LbmValue`, so the slice has
        // identical element layout and retains the caller's lifetime.
        let values = unsafe {
            core::slice::from_raw_parts(values.as_ptr().cast::<LbmValue>(), values.len())
        };
        LispArgs { values }
    }

    fn from_raw(args: *mut u32, arg_count: u32) -> Option<Self> {
        let len = usize::try_from(arg_count).ok()?;
        if len == 0 {
            return Some(Self { values: &[] });
        }
        // SAFETY: this constructor forwards its pointer and length contract to
        // the slice conversion helper.
        unsafe { crate::firmware::lbm_args(args, arg_count).map(|values| Self { values }) }
    }

    /// Return the number of arguments supplied by `LispBM`.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.values.len()
    }

    /// Return whether `LispBM` supplied no arguments.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    /// Iterate over borrowed arguments as typed value handles.
    pub fn iter(&self) -> impl Iterator<Item = LispValue> + '_ {
        self.values.iter().copied().map(LispValue::from_raw)
    }

    /// Return one argument by position.
    pub fn get(&self, index: usize) -> Option<LispValue> {
        self.values.get(index).copied().map(LispValue::from_raw)
    }
}

fn canonical_nil_raw() -> u32 {
    LispValue::nil().raw().0
}

/// Rust implementation for a `LispBM` extension callback.
pub trait LbmExtension {
    /// Handle one extension call.
    fn call(args: LispArgs<'_>) -> LispValue;
}

/// State-backed `LispBM` extension behavior for package authors.
pub trait StatefulLbmExtension {
    /// Package state installed by startup.
    type State: crate::PackageRuntimeState;

    /// Handle one extension call with the current package state.
    fn call(state: &mut Self::State, args: LispArgs<'_>) -> LispValue;
}

/// Firmware ABI trampoline for a typed `LispBM` extension callback.
///
/// # Safety
///
/// `args` must be null with `arg_count == 0` or point to `arg_count` `LispBM` values that stay valid for
/// this call.
pub unsafe extern "C" fn lbm_extension_handler<T: LbmExtension>(
    args: *mut u32,
    arg_count: u32,
) -> u32 {
    LispArgs::from_raw(args, arg_count).map_or_else(canonical_nil_raw, |args| T::call(args).raw().0)
}

unsafe extern "C" fn stateless_lbm_extension_handler<F>(args: *mut u32, arg_count: u32) -> u32
where
    F: Fn(LispArgs<'_>) -> LispValue + Copy + Send + Sync + 'static,
{
    const {
        assert!(core::mem::size_of::<F>() == 0);
    }
    #[expect(
        clippy::uninit_assumed_init,
        reason = "const assertion above guarantees F is an inhabited zero-sized type"
    )]
    // SAFETY: `ExtensionDescriptor::stateless` requires an inhabited value of
    // `F`, and the const assertion above guarantees `F` is zero-sized.
    let func: F = unsafe { core::mem::MaybeUninit::uninit().assume_init() };
    LispArgs::from_raw(args, arg_count).map_or_else(canonical_nil_raw, |args| func(args).raw().0)
}

/// Firmware ABI trampoline for a state-backed `LispBM` extension callback.
///
/// # Safety
///
/// `args` must be null with `arg_count == 0` or point to `arg_count` `LispBM` values that stay valid for
/// this call.
pub unsafe extern "C" fn stateful_lbm_extension_handler<T: StatefulLbmExtension>(
    args: *mut u32,
    arg_count: u32,
) -> u32 {
    let Some(args) = LispArgs::from_raw(args, arg_count) else {
        return canonical_nil_raw();
    };
    let nil = LispValue::nil();
    #[cfg(all(not(test), target_arch = "arm"))]
    let program = crate::firmware_package_program_address!(stateful_lbm_extension_handler::<T>);
    #[cfg(all(not(test), target_arch = "arm"))]
    // SAFETY: `program` is derived from this registered package handler, so
    // VESC returns the live `T::State` installed in this package's ARG slot.
    let result = unsafe { crate::firmware::__firmware_package_state_ptr::<T::State>(program) }
        .and_then(|state| {
            crate::PackageStateStore::<T::State>::with_expected_mut(
                crate::runtime::ExpectedState::Exact(state),
                |state| T::call(state, args),
            )
        });
    #[cfg(any(test, not(target_arch = "arm")))]
    let result = <T::State as crate::PackageRuntimeState>::runtime_store()
        .with_expected_mut(crate::runtime::ExpectedState::Any, |state| {
            T::call(state, args)
        });
    result.unwrap_or(nil).raw().0
}

#[cfg(test)]
mod tests {
    use super::{LispArgs, LispValue, StatefulLbmExtension, stateful_lbm_extension_handler};
    use crate::{PackageRuntimeState, PackageStateStore};
    use std::boxed::Box;

    #[derive(Debug, PartialEq, Eq)]
    struct State {
        calls: u32,
    }

    struct TestExtension;

    struct IntegerExtension;

    struct EchoIntegerExtension;

    static SLOT: PackageStateStore<State> = PackageStateStore::new();

    impl PackageRuntimeState for State {
        fn runtime_store() -> &'static PackageStateStore<Self> {
            &SLOT
        }
    }

    impl StatefulLbmExtension for TestExtension {
        type State = State;

        fn call(state: &mut Self::State, args: LispArgs<'_>) -> LispValue {
            state.calls += 1;
            let _ = args;
            LispValue::true_value()
        }
    }

    impl super::LbmExtension for IntegerExtension {
        fn call(_args: LispArgs<'_>) -> LispValue {
            LispValue::try_from(42).unwrap()
        }
    }

    impl super::LbmExtension for EchoIntegerExtension {
        fn call(args: LispArgs<'_>) -> LispValue {
            args.get(0)
                .and_then(LispValue::decode_i32_exact)
                .and_then(|value| LispValue::try_from(value).ok())
                .unwrap_or_else(LispValue::nil)
        }
    }

    #[test]
    fn stateful_lbm_extension_handler_passes_package_state() {
        assert_eq!(
            // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
            unsafe { stateful_lbm_extension_handler::<TestExtension>(core::ptr::null_mut(), 0) },
            0
        );

        let state = Box::leak(Box::new(State { calls: 0 }));
        // SAFETY: `state` is leaked for the duration of this test and cleared before exit.
        assert!(unsafe { SLOT.install(state) });

        assert_eq!(
            // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
            unsafe { stateful_lbm_extension_handler::<TestExtension>(core::ptr::null_mut(), 0) },
            super::LBM_TRUE
        );
        assert_eq!(*state, State { calls: 1 });

        SLOT.clear();
    }

    #[test]
    fn typed_lisp_integer_keeps_device_encoding_inside_the_sdk() {
        assert_eq!(
            // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
            unsafe { super::lbm_extension_handler::<IntegerExtension>(core::ptr::null_mut(), 0) },
            super::encode_integer(42),
        );
    }

    #[test]
    fn typed_lisp_integer_rejects_values_outside_the_immediate_payload() {
        assert!(LispValue::try_from(super::LBM_INT_MIN).is_ok());
        assert!(LispValue::try_from(super::LBM_INT_MAX).is_ok());
        assert!(LispValue::try_from(super::LBM_INT_MIN - 1).is_err());
        assert!(LispValue::try_from(super::LBM_INT_MAX + 1).is_err());
    }

    #[test]
    fn typed_lisp_args_decode_device_integer_encoding() {
        let mut args = [super::encode_integer(37)];
        assert_eq!(
            // SAFETY: `args` points to `args.len()` live `u32` values for this call.
            unsafe {
                super::lbm_extension_handler::<EchoIntegerExtension>(
                    args.as_mut_ptr().cast(),
                    u32::try_from(args.len()).unwrap_or(u32::MAX),
                )
            },
            super::encode_integer(37),
        );
    }

    #[test]
    fn typed_lisp_args_reject_non_integer_values() {
        let mut values = [0_u32];
        let args = super::LispArgs::from_raw(
            values.as_mut_ptr(),
            u32::try_from(values.len()).unwrap_or(u32::MAX),
        )
        .expect("valid arguments");

        assert_eq!(args.get(0).and_then(LispValue::decode_i32_exact), None);
    }

    #[test]
    fn typed_lisp_args_iterate_without_exposing_firmware_storage() {
        let mut values = [super::encode_integer(7), super::encode_integer(-3)];
        let args = super::LispArgs::from_raw(values.as_mut_ptr(), values.len() as u32)
            .expect("valid arguments");

        let mut iter = args.iter().map(LispValue::decode_i32_exact);
        assert_eq!(iter.next(), Some(Some(7)));
        assert_eq!(iter.next(), Some(Some(-3)));
        assert_eq!(iter.next(), None);
    }

    #[test]
    fn extension_handlers_return_canonical_nil_for_invalid_arguments() {
        let nil = LispValue::nil().raw().0;

        assert_eq!(
            // SAFETY: `lbm_extension_handler` rejects null non-empty `args` without dereferencing.
            unsafe {
                super::lbm_extension_handler::<EchoIntegerExtension>(core::ptr::null_mut(), 1)
            },
            nil
        );
        assert_eq!(
            // SAFETY: `stateful_lbm_extension_handler` rejects null non-empty `args` without dereferencing.
            unsafe {
                super::stateful_lbm_extension_handler::<TestExtension>(core::ptr::null_mut(), 1)
            },
            nil
        );
    }

    #[test]
    fn stateless_extension_descriptor_invokes_plain_function_and_closure() {
        fn add_one(args: LispArgs<'_>) -> LispValue {
            args.get(0)
                .and_then(LispValue::decode_i32_exact)
                .and_then(|value| value.checked_add(1))
                .and_then(|value| LispValue::try_from(value).ok())
                .unwrap_or_else(LispValue::error_value)
        }

        let fn_desc =
            super::ExtensionDescriptor::stateless(crate::extension_name!("ext-fn"), add_one);
        let closure_desc =
            super::ExtensionDescriptor::stateless(crate::extension_name!("ext-closure"), |args| {
                if args.is_empty() {
                    LispValue::true_value()
                } else {
                    LispValue::nil()
                }
            });

        let mut arg = [super::encode_integer(41)];
        assert_eq!(
            // SAFETY: `arg` points to 1 live `u32` value for this call.
            unsafe { (fn_desc.handler())(arg.as_mut_ptr(), 1) },
            super::encode_integer(42)
        );
        assert_eq!(
            // SAFETY: the handler rejects null non-empty `args` without dereferencing.
            unsafe { (fn_desc.handler())(core::ptr::null_mut(), 1) },
            LispValue::nil().raw().0
        );
        assert_eq!(
            // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
            unsafe { (closure_desc.handler())(core::ptr::null_mut(), 0) },
            super::LBM_TRUE
        );
    }

    #[test]
    fn extension_name_exposes_rust_text_without_abi_terminator() {
        let name = crate::extension_name!("ext-example");

        assert_eq!(name.as_str(), "ext-example");
        assert_eq!(
            super::ExtensionName::__from_terminated("ext-example\0")
                .map(super::ExtensionName::as_str),
            Some("ext-example")
        );
        assert!(super::ExtensionName::__from_terminated("ext-example").is_none());
        assert!(super::ExtensionName::__from_terminated("ext\0-example\0").is_none());
    }
}
