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
    /// The requested byte-array length cannot fit the firmware ABI width.
    LengthOverflow,
    /// Firmware rejected the constructor or finish operation.
    Rejected,
}

impl core::fmt::Display for LispFlatValueError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str(match self {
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
pub struct LispList {
    next: LispValue,
}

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

/// Process controls for `LispBM` evaluation and unblocking contexts.
pub struct LispProcess;

/// Callback-scoped `LispBM` extension context.
///
/// Obtained from [`LispArgs::ctx`] while an extension callback is executing;
/// cannot outlive the callback or cross threads (`!Send`, `!Sync`).
#[derive(Clone, Copy)]
pub struct LispCtx<'a> {
    _scope: core::marker::PhantomData<(&'a mut (), *mut ())>,
}

impl LispCtx<'_> {
    const fn new() -> Self {
        Self {
            _scope: core::marker::PhantomData,
        }
    }

    /// Set a static error reason retained by the current `LispBM` evaluation.
    #[must_use]
    pub fn set_error_reason(&self, reason: crate::FirmwareStr<'static>) -> i32 {
        // SAFETY: `reason` is a `'static` NUL-terminated C string so firmware
        // may retain the pointer after this call returns.
        unsafe { crate::ffi::lbm_set_error_reason(reason.as_ptr().cast_mut()) }
    }

    /// Return the context currently executing the extension callback.
    #[must_use]
    pub fn current(&self) -> LispContextId {
        // SAFETY: `lbm_get_current_cid` takes no pointers and reads the current context ID.
        LispContextId::new(unsafe { crate::ffi::lbm_get_current_cid() })
    }

    /// Block the current extension context until firmware unblocks it.
    pub fn block_current(&self) {
        // SAFETY: `lbm_block_ctx_from_extension` takes no pointers and blocks the current context.
        unsafe { crate::ffi::lbm_block_ctx_from_extension() }
    }
}

/// Builder for a firmware-owned flattened `LispBM` value.
///
/// The firmware exposes these constructors as optional ABI slots.
/// Dropping an unfinished builder reclaims the firmware buffer; calling
/// [`Self::finish`] yields a [`LispFlatValue`] accepted by
/// [`LispProcess::unblock_flat`].
#[must_use]
pub struct LispFlatValueBuilder {
    raw: LbmFlatValue,
}

/// Finished firmware-owned flattened `LispBM` value ready for [`LispProcess::unblock_flat`].
///
/// Dropping a [`LispFlatValue`] without passing it to an accepted
/// [`LispProcess::unblock_flat`] call reclaims the firmware buffer.
#[must_use]
pub struct LispFlatValue {
    raw: LbmFlatValue,
}

fn free_flat_buffer(raw: &mut LbmFlatValue) {
    if !raw.buf.is_null() {
        // SAFETY: `raw.buf` was allocated by `lbm_start_flatten`, was not
        // transferred to `LispBM`, and is freed once here.
        unsafe { crate::ffi::free(raw.buf.cast()) };
        raw.buf = core::ptr::null_mut();
    }
}

impl LispFlatValueBuilder {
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
            .then_some(Self { raw })
    }

    fn append_with(
        &mut self,
        append: impl FnOnce(&mut LbmFlatValue) -> Option<bool>,
    ) -> Result<(), LispFlatValueError> {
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
        let count = u32::try_from(bytes.len()).map_err(|_| LispFlatValueError::LengthOverflow)?;
        // SAFETY: `raw` is an active unfinished `LbmFlatValue` owned by `self`
        // and `bytes` points to `count` readable bytes copied during this call.
        self.append_with(|raw| unsafe {
            crate::ffi::f_lbm_array(raw, count, bytes.as_ptr().cast_mut())
        })
    }

    /// Finish the flattened value before passing it to [`LispProcess::unblock_flat`].
    pub fn finish(mut self) -> Result<LispFlatValue, LispFlatValueError> {
        // SAFETY: `&raw mut self.raw` is an active unfinished `LbmFlatValue` owned by `self`.
        if unsafe { crate::ffi::lbm_finish_flatten(&raw mut self.raw) } == Some(true) {
            let raw = LbmFlatValue {
                buf: self.raw.buf,
                buf_size: self.raw.buf_size,
                buf_pos: self.raw.buf_pos,
            };
            self.raw.buf = core::ptr::null_mut();
            Ok(LispFlatValue { raw })
        } else {
            Err(LispFlatValueError::Rejected)
        }
    }
}

impl LispFlatValue {
    /// Start building a flattened value with a firmware-allocated buffer.
    #[must_use]
    pub fn builder(buffer_size: usize) -> Option<LispFlatValueBuilder> {
        LispFlatValueBuilder::try_new(buffer_size)
    }
}

impl Drop for LispFlatValueBuilder {
    fn drop(&mut self) {
        free_flat_buffer(&mut self.raw);
    }
}

impl Drop for LispFlatValue {
    fn drop(&mut self) {
        free_flat_buffer(&mut self.raw);
    }
}

impl LispProcess {
    /// Pause `LispBM` evaluation after retaining at least `minimum_free` words.
    pub fn pause_evaluation(minimum_free: u32) {
        // SAFETY: `lbm_pause_eval_with_gc` takes a scalar word count with no pointers.
        unsafe { crate::ffi::lbm_pause_eval_with_gc(minimum_free) };
    }

    /// Continue `LispBM` evaluation after a prior pause.
    pub fn continue_evaluation() {
        // SAFETY: `lbm_continue_eval` takes no pointers and resumes `LispBM` evaluation.
        unsafe { crate::ffi::lbm_continue_eval() };
    }

    /// Return whether `LispBM` evaluation is currently paused.
    #[must_use]
    pub fn is_evaluation_paused() -> bool {
        // SAFETY: `lbm_eval_is_paused` takes no pointers and reads evaluator state.
        unsafe { crate::ffi::lbm_eval_is_paused() }
    }

    /// Unblock a context with an unboxed `LispBM` value.
    pub fn unblock(context: LispContextId, value: LispValue) -> Result<(), LispMessageError> {
        // SAFETY: `context` and `value` are valid firmware `LispBM` scalar handles.
        match unsafe { crate::ffi::lbm_unblock_ctx_unboxed(context.raw(), value.raw()) } {
            Some(true) => Ok(()),
            Some(false) | None => Err(LispMessageError::Rejected),
        }
    }

    /// Unblock a context with a finished flattened value.
    pub fn unblock_flat(
        context: LispContextId,
        mut value: LispFlatValue,
    ) -> Result<(), LispMessageError> {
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
    #[must_use]
    pub fn decode_number_as_f32(self) -> Option<f32> {
        crate::lifecycle_core::LbmApi::new(crate::bindings::RealBindings)
            .decode_number_as_f32(self.raw())
    }

    /// Widen a firmware numeric value to `f64` without adding a double ABI.
    pub fn decode_number_as_f64(self) -> Option<f64> {
        self.decode_number_as_f32().map(f64::from)
    }

    /// Decode an `f32` only when the value is a non-integer `LispBM` number.
    #[must_use]
    pub fn decode_f32_exact(self) -> Option<f32> {
        (!self.is_integer() && self.is_number()).then(|| {
            // SAFETY: `self.raw()` was validated as a live `LispBM` number above.
            unsafe { crate::ffi::lbm_dec_as_float(self.raw()) }
        })
    }

    /// Decode an exact `LispBM` float widened to `f64`.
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
    pub fn decode_number_as_u64(self) -> Option<u64> {
        self.decode_number_as_u32().map(u64::from)
    }

    /// Encode an unsigned integer through the firmware's `LispBM` representation.
    #[must_use]
    pub fn from_u32(value: u32) -> Self {
        // SAFETY: `lbm_enc_u32` takes a scalar integer and encodes a `LispBM` value.
        Self::from_raw(unsafe { crate::ffi::lbm_enc_u32(value) })
    }

    /// Encode a signed integer through the firmware's `LispBM` representation.
    ///
    /// Unlike [`Self::try_from_immediate_i28`], this delegates to firmware
    /// `lbm_enc_i`, which boxes integers outside the 28-bit immediate range on
    /// the `LispBM` heap.
    #[must_use]
    pub fn from_i32(value: i32) -> Self {
        // SAFETY: `lbm_enc_i` takes a scalar integer and encodes a `LispBM` value.
        Self::from_raw(unsafe { crate::ffi::lbm_enc_i(value) })
    }

    /// Encode a signed 16-bit integer directly as an immediate `LispBM` integer.
    #[must_use]
    #[allow(
        clippy::cast_lossless,
        reason = "i16 widens losslessly to i32 inside const fn"
    )]
    pub const fn from_i16(value: i16) -> Self {
        Self(LbmValue(encode_integer(value as i32)))
    }

    /// Encode an unsigned 16-bit integer directly as an immediate `LispBM` integer.
    #[must_use]
    #[allow(
        clippy::cast_lossless,
        reason = "u16 widens losslessly to i32 inside const fn"
    )]
    pub const fn from_u16(value: u16) -> Self {
        Self(LbmValue(encode_integer(value as i32)))
    }

    /// Encode a signed 28-bit immediate `LispBM` integer without calling firmware.
    ///
    /// Returns [`LispIntegerError`] when `value` falls outside `-(1 << 27)..(1 << 27)`.
    /// Use [`Self::from_i32`] when wider 32-bit integers should be boxed through
    /// firmware `lbm_enc_i`.
    pub const fn try_from_immediate_i28(value: i32) -> Result<Self, LispIntegerError> {
        if value >= LBM_INT_MIN && value <= LBM_INT_MAX {
            Ok(Self(LbmValue(encode_integer(value))))
        } else {
            Err(LispIntegerError { value })
        }
    }

    /// Encode an `f32` through the firmware's `LispBM` representation.
    #[must_use]
    pub fn from_f32(value: f32) -> Self {
        // SAFETY: `lbm_enc_float` takes a scalar float and encodes a `LispBM` value.
        Self::from_raw(unsafe { crate::ffi::lbm_enc_float(value) })
    }

    /// Encode a `f64` only when its value is exactly representable by the
    /// firmware's `f32` `LispBM` encoder.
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
    #[must_use]
    pub fn decode_char(self) -> Option<u8> {
        self.is_char().then(|| {
            // SAFETY: `self.raw()` was validated as a live `LispBM` character above.
            unsafe { crate::ffi::lbm_dec_char(self.raw()) }
        })
    }

    /// Encode a byte as a `LispBM` character value.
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
    #[must_use]
    pub fn from_symbol(symbol: LispSymbol) -> Self {
        // SAFETY: `symbol.raw()` is a scalar `LispBM` symbol identifier.
        Self::from_raw(unsafe { crate::ffi::lbm_enc_sym(symbol.raw()) })
    }

    /// Decode a `LispBM` symbol identifier when this value is a symbol.
    #[must_use]
    pub fn symbol_id(self) -> Option<LispSymbol> {
        self.is_symbol().then(|| {
            // SAFETY: `self.raw()` was validated as a `LispBM` symbol above.
            LispSymbol::new(unsafe { crate::ffi::lbm_dec_sym(self.raw()) })
        })
    }

    /// Send this value to a running `LispBM` context.
    pub fn send_to(self, context: LispContextId) -> Result<(), LispMessageError> {
        // SAFETY: `context` and `self` are valid firmware `LispBM` scalar handles.
        (unsafe { crate::ffi::lbm_send_message(context.raw(), self.raw()) } == 1)
            .then_some(())
            .ok_or(LispMessageError::Rejected)
    }

    /// Construct a `LispBM` cons cell from two owned value handles.
    #[must_use]
    pub fn cons(car: Self, cdr: Self) -> Self {
        // SAFETY: `car` and `cdr` are valid firmware `LispBM` values.
        Self::from_raw(unsafe { crate::ffi::lbm_cons(car.raw(), cdr.raw()) })
    }

    /// Start checked traversal of this value as a proper `LispBM` list.
    #[must_use]
    pub fn list(self) -> LispList {
        LispList { next: self }
    }

    /// Read the head of a cons cell while preserving its firmware ownership.
    #[must_use]
    pub fn car(self) -> Option<Self> {
        self.is_cons().then(|| {
            // SAFETY: `self.raw()` was validated as a live `LispBM` cons cell above.
            Self::from_raw(unsafe { crate::ffi::lbm_car(self.raw()) })
        })
    }

    /// Read the tail of a cons cell while preserving its firmware ownership.
    #[must_use]
    pub fn cdr(self) -> Option<Self> {
        self.is_cons().then(|| {
            // SAFETY: `self.raw()` was validated as a live `LispBM` cons cell above.
            Self::from_raw(unsafe { crate::ffi::lbm_cdr(self.raw()) })
        })
    }

    /// Destructively reverse a firmware-owned list while retaining its handle.
    #[must_use]
    pub fn reverse_list(self) -> Option<Self> {
        self.is_cons().then(|| {
            // SAFETY: `self.raw()` was validated as a live `LispBM` cons cell above.
            Self::from_raw(unsafe { crate::ffi::lbm_list_destructive_reverse(self.raw()) })
        })
    }

    /// Convert any `LispBM` numeric value to an `i32`.
    #[must_use]
    pub fn decode_number_as_i32(self) -> Option<i32> {
        crate::lifecycle_core::LbmApi::new(crate::bindings::RealBindings)
            .decode_number_as_i32(self.raw())
    }

    /// Convert a firmware-classified numeric value to a widened signed integer.
    ///
    /// The pinned VESC ABI exposes a 32-bit scalar decoder; wider `LispBM` values
    /// are constructed through [`LispFlatValue`] when needed.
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

impl From<i16> for LispValue {
    fn from(value: i16) -> Self {
        Self::from_i16(value)
    }
}

impl From<u16> for LispValue {
    fn from(value: u16) -> Self {
        Self::from_u16(value)
    }
}

impl From<bool> for LispValue {
    fn from(value: bool) -> Self {
        Self::boolean(value)
    }
}

impl From<LispSymbol> for LispValue {
    fn from(symbol: LispSymbol) -> Self {
        Self::from_symbol(symbol)
    }
}

impl TryFrom<i32> for LispValue {
    type Error = LispIntegerError;

    /// Encode a signed 28-bit immediate integer without allocating on the `LispBM` heap.
    ///
    /// Delegates to [`Self::try_from_immediate_i28`]. Use [`Self::from_i32`] to
    /// encode arbitrary 32-bit signed integers through firmware `lbm_enc_i`.
    fn try_from(value: i32) -> Result<Self, Self::Error> {
        Self::try_from_immediate_i28(value)
    }
}

/// Decode a typed value from a [`LispValue`].
pub trait FromLispValue: Sized {
    /// Decode `Self` from `value`, returning `None` when the value does not match.
    #[must_use]
    fn from_lisp_value(value: LispValue) -> Option<Self>;
}

/// Encode a Rust value into a [`LispValue`].
pub trait IntoLispValue {
    /// Encode `self` into a `LispBM` value.
    #[must_use]
    fn into_lisp_value(self) -> LispValue;
}

impl FromLispValue for LispValue {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        Some(value)
    }
}

impl FromLispValue for bool {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        if value.is_true() {
            Some(true)
        } else if value.is_nil() {
            Some(false)
        } else {
            None
        }
    }
}

impl FromLispValue for f32 {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        value.decode_number_as_f32()
    }
}

impl FromLispValue for f64 {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        value.decode_number_as_f64()
    }
}

impl FromLispValue for i32 {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        value.decode_number_as_i32()
    }
}

impl FromLispValue for u32 {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        value.decode_number_as_u32()
    }
}

impl FromLispValue for i64 {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        value.decode_number_as_i64()
    }
}

impl FromLispValue for u64 {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        value.decode_number_as_u64()
    }
}

impl FromLispValue for i16 {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        value
            .decode_number_as_i32()
            .and_then(|decoded| Self::try_from(decoded).ok())
    }
}

impl FromLispValue for u16 {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        value
            .decode_number_as_u32()
            .and_then(|decoded| Self::try_from(decoded).ok())
    }
}

impl FromLispValue for i8 {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        value
            .decode_number_as_i32()
            .and_then(|decoded| Self::try_from(decoded).ok())
    }
}

impl FromLispValue for u8 {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        value
            .decode_number_as_u32()
            .and_then(|decoded| Self::try_from(decoded).ok())
    }
}

impl FromLispValue for LispSymbol {
    fn from_lisp_value(value: LispValue) -> Option<Self> {
        value.symbol_id()
    }
}

impl IntoLispValue for LispValue {
    fn into_lisp_value(self) -> LispValue {
        self
    }
}

impl IntoLispValue for bool {
    fn into_lisp_value(self) -> LispValue {
        LispValue::from(self)
    }
}

impl IntoLispValue for i8 {
    fn into_lisp_value(self) -> LispValue {
        LispValue::from_i16(i16::from(self))
    }
}

impl IntoLispValue for u8 {
    fn into_lisp_value(self) -> LispValue {
        LispValue::from_u16(u16::from(self))
    }
}

impl IntoLispValue for i16 {
    fn into_lisp_value(self) -> LispValue {
        LispValue::from_i16(self)
    }
}

impl IntoLispValue for u16 {
    fn into_lisp_value(self) -> LispValue {
        LispValue::from_u16(self)
    }
}

impl IntoLispValue for i32 {
    fn into_lisp_value(self) -> LispValue {
        LispValue::from_i32(self)
    }
}

impl IntoLispValue for u32 {
    fn into_lisp_value(self) -> LispValue {
        LispValue::from_u32(self)
    }
}

impl IntoLispValue for f32 {
    fn into_lisp_value(self) -> LispValue {
        LispValue::from_f32(self)
    }
}

impl IntoLispValue for LispSymbol {
    fn into_lisp_value(self) -> LispValue {
        LispValue::from_symbol(self)
    }
}

impl IntoLispValue for () {
    fn into_lisp_value(self) -> LispValue {
        LispValue::nil()
    }
}

impl<T: IntoLispValue> IntoLispValue for Option<T> {
    fn into_lisp_value(self) -> LispValue {
        self.map_or_else(LispValue::nil, IntoLispValue::into_lisp_value)
    }
}

/// Extract typed positional arguments from [`LispArgs`].
pub trait FromLispArgs: Sized {
    /// Decode `Self` from `args`, requiring an exact argument count match.
    #[must_use]
    fn from_lisp_args(args: LispArgs<'_>) -> Option<Self>;

    /// Decode `Self` from the leading arguments of `args`, ignoring trailing extras.
    #[must_use]
    fn from_lisp_args_prefix(args: LispArgs<'_>) -> Option<Self>;
}

impl FromLispArgs for () {
    fn from_lisp_args(args: LispArgs<'_>) -> Option<Self> {
        args.is_empty().then_some(())
    }

    fn from_lisp_args_prefix(_args: LispArgs<'_>) -> Option<Self> {
        Some(())
    }
}

macro_rules! impl_from_lisp_args_tuple {
    ($count:expr; $($name:ident : $ty:ident),+ $(,)?) => {
        impl<$($ty: FromLispValue),+> FromLispArgs for ($($ty,)+) {
            fn from_lisp_args(args: LispArgs<'_>) -> Option<Self> {
                if args.len() != $count {
                    return None;
                }
                Self::from_lisp_args_prefix(args)
            }

            fn from_lisp_args_prefix(args: LispArgs<'_>) -> Option<Self> {
                let [$($name,)+ ..] = args.values else {
                    return None;
                };
                Some((
                    $($ty::from_lisp_value(LispValue::from_raw(*$name))?,)+
                ))
            }
        }
    };
}

impl_from_lisp_args_tuple!(1; a0: T0);
impl_from_lisp_args_tuple!(2; a0: T0, a1: T1);
impl_from_lisp_args_tuple!(3; a0: T0, a1: T1, a2: T2);
impl_from_lisp_args_tuple!(4; a0: T0, a1: T1, a2: T2, a3: T3);
impl_from_lisp_args_tuple!(5; a0: T0, a1: T1, a2: T2, a3: T3, a4: T4);
impl_from_lisp_args_tuple!(6; a0: T0, a1: T1, a2: T2, a3: T3, a4: T4, a5: T5);
impl_from_lisp_args_tuple!(7; a0: T0, a1: T1, a2: T2, a3: T3, a4: T4, a5: T5, a6: T6);
impl_from_lisp_args_tuple!(8; a0: T0, a1: T1, a2: T2, a3: T3, a4: T4, a5: T5, a6: T6, a7: T7);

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
        match bytes {
            [b'e', b'x', b't', b'-', ..] => {}
            _ => return None,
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
        Self(c"ext-invalid".to_bytes_with_nul())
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
            const {
                assert!(NAME.is_some());
            }
            match NAME {
                Some(name) => name,
                None => $crate::ExtensionName::__invalid(),
            }
        }
    };
}

/// A validated extension registration request.
pub struct ExtensionDescriptor<S = ()> {
    name: ExtensionName,
    handler: ExtensionHandler,
    is_stateful: bool,
    _state: core::marker::PhantomData<fn(&mut S)>,
}

impl<S> Copy for ExtensionDescriptor<S> {}

impl<S> Clone for ExtensionDescriptor<S> {
    fn clone(&self) -> Self {
        *self
    }
}

#[cfg(test)]
impl ExtensionDescriptor<()> {
    pub(crate) const fn from_handler(name: ExtensionName, handler: ExtensionHandler) -> Self {
        Self {
            name,
            handler,
            is_stateful: false,
            _state: core::marker::PhantomData,
        }
    }
}

impl<S> ExtensionDescriptor<S> {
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
    /// fn touch(_: NotSend) {}
    ///
    /// let token = NotSend(PhantomData);
    /// let _ = ExtensionDescriptor::<()>::stateless(extension_name!("ext-not-send"), move |_args: LispArgs<'_>| {
    ///     touch(token);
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
        Self {
            name,
            handler: stateless_lbm_extension_handler::<F>,
            is_stateful: false,
            _state: core::marker::PhantomData,
        }
    }

    /// Build a descriptor for a runtime-state-backed extension function without a trait wrapper.
    ///
    /// Pass a zero-sized `Send + Sync` function item or non-capturing closure
    /// directly; capturing closures, non-thread-safe ZST tokens, and coerced
    /// function pointers are rejected at compile time.
    ///
    /// ```compile_fail
    /// use core::marker::PhantomData;
    /// use vescpkg_rs::{
    ///     ExtensionDescriptor, LispArgs, LispValue, PackageRuntimeState, PackageStateStore,
    ///     extension_name,
    /// };
    ///
    /// struct State;
    /// static STATE: PackageStateStore<State> = PackageStateStore::new();
    /// impl PackageRuntimeState for State {
    ///     fn runtime_store() -> &'static PackageStateStore<Self> {
    ///         &STATE
    ///     }
    /// }
    ///
    /// #[derive(Clone, Copy)]
    /// struct NotSend(PhantomData<*mut ()>);
    ///
    /// fn touch(_: NotSend) {}
    ///
    /// let token = NotSend(PhantomData);
    /// let _ = ExtensionDescriptor::<State>::stateful_fn(
    ///     extension_name!("ext-not-send"),
    ///     move |_state: &mut State, _args: LispArgs<'_>| {
    ///         touch(token);
    ///         LispValue::nil()
    ///     },
    /// );
    /// ```
    #[must_use]
    pub const fn stateful_fn<F>(name: ExtensionName, func: F) -> Self
    where
        S: crate::PackageRuntimeState,
        F: Fn(&mut S, LispArgs<'_>) -> LispValue + Copy + Send + Sync + 'static,
    {
        const {
            assert!(
                core::mem::size_of::<F>() == 0,
                "stateful extension callback must be a zero-sized function item or non-capturing closure"
            );
        }
        let _ = func;
        Self {
            name,
            handler: stateful_fn_lbm_extension_handler::<S, F>,
            is_stateful: true,
            _state: core::marker::PhantomData,
        }
    }

    /// Build a descriptor for a stateless typed extension callback.
    #[must_use]
    pub fn typed<T: LbmExtension>(name: ExtensionName) -> Self {
        Self {
            name,
            handler: lbm_extension_handler::<T>,
            is_stateful: false,
            _state: core::marker::PhantomData,
        }
    }

    /// Build a descriptor for a runtime-state-backed typed extension callback.
    #[must_use]
    pub fn stateful<T: StatefulLbmExtension<State = S>>(name: ExtensionName) -> Self {
        Self {
            name,
            handler: stateful_lbm_extension_handler::<T>,
            is_stateful: true,
            _state: core::marker::PhantomData,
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

    pub(crate) const fn is_stateful(self) -> bool {
        self.is_stateful
    }
}

/// Typed `LispBM` extension callback arguments.
#[derive(Clone, Copy)]
pub struct LispArgs<'a> {
    values: &'a [LbmValue],
}

impl LispArgs<'static> {
    /// Construct an empty extension argument list for tests.
    #[cfg(any(test, feature = "test-support"))]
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

    /// Borrow the callback-scoped `LispBM` extension context.
    #[must_use]
    pub const fn ctx(&self) -> LispCtx<'_> {
        LispCtx::new()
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
    #[must_use]
    pub fn get(&self, index: usize) -> Option<LispValue> {
        self.values.get(index).copied().map(LispValue::from_raw)
    }

    /// Extract all arguments as a typed tuple (or `()`), requiring exact arity.
    #[must_use]
    pub fn extract<T: FromLispArgs>(self) -> Option<T> {
        T::from_lisp_args(self)
    }

    /// Extract the leading arguments as a typed tuple, ignoring trailing extras.
    #[must_use]
    pub fn extract_prefix<T: FromLispArgs>(self) -> Option<T> {
        T::from_lisp_args_prefix(self)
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

#[cfg(all(not(test), target_arch = "arm"))]
fn dispatch_stateful_lbm_extension<S: crate::PackageRuntimeState>(
    args: *mut u32,
    arg_count: u32,
    program: crate::PackageProgramAddress,
    call: impl FnOnce(&mut S, LispArgs<'_>) -> LispValue,
) -> u32 {
    let Some(args) = LispArgs::from_raw(args, arg_count) else {
        return canonical_nil_raw();
    };
    let nil = LispValue::nil();
    // SAFETY: `program` is derived from this registered package handler, so
    // VESC returns the live `S` installed in this package's ARG slot.
    let result =
        unsafe { crate::firmware::__firmware_package_state_ptr::<S>(program) }.and_then(|state| {
            crate::PackageStateStore::<S>::with_expected_mut(
                crate::runtime::ExpectedState::Exact(state),
                |state| call(state, args),
            )
        });
    result.unwrap_or(nil).raw().0
}

#[cfg(any(test, not(target_arch = "arm")))]
fn dispatch_stateful_lbm_extension<S: crate::PackageRuntimeState>(
    args: *mut u32,
    arg_count: u32,
    call: impl FnOnce(&mut S, LispArgs<'_>) -> LispValue,
) -> u32 {
    let Some(args) = LispArgs::from_raw(args, arg_count) else {
        return canonical_nil_raw();
    };
    let nil = LispValue::nil();
    let result = <S as crate::PackageRuntimeState>::runtime_store()
        .with_expected_mut(crate::runtime::ExpectedState::Any, |state| {
            call(state, args)
        });
    result.unwrap_or(nil).raw().0
}

unsafe extern "C" fn stateful_fn_lbm_extension_handler<S, F>(args: *mut u32, arg_count: u32) -> u32
where
    S: crate::PackageRuntimeState,
    F: Fn(&mut S, LispArgs<'_>) -> LispValue + Copy + Send + Sync + 'static,
{
    const {
        assert!(core::mem::size_of::<F>() == 0);
    }
    #[expect(
        clippy::uninit_assumed_init,
        reason = "const assertion above guarantees F is an inhabited zero-sized type"
    )]
    // SAFETY: `ExtensionDescriptor::stateful_fn` requires an inhabited value of
    // `F`, and the const assertion above guarantees `F` is zero-sized.
    let func: F = unsafe { core::mem::MaybeUninit::uninit().assume_init() };
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        let program =
            crate::firmware_package_program_address!(stateful_fn_lbm_extension_handler::<S, F>);
        dispatch_stateful_lbm_extension::<S>(args, arg_count, program, |state, args| {
            func(state, args)
        })
    }
    #[cfg(any(test, not(target_arch = "arm")))]
    {
        dispatch_stateful_lbm_extension::<S>(args, arg_count, |state, args| func(state, args))
    }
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
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        let program = crate::firmware_package_program_address!(stateful_lbm_extension_handler::<T>);
        dispatch_stateful_lbm_extension::<T::State>(args, arg_count, program, T::call)
    }
    #[cfg(any(test, not(target_arch = "arm")))]
    {
        dispatch_stateful_lbm_extension::<T::State>(args, arg_count, T::call)
    }
}

#[cfg(test)]
mod tests {
    use super::{LispArgs, LispValue, StatefulLbmExtension, stateful_lbm_extension_handler};
    use crate::{PackageRuntimeState, PackageStateStore};

    #[derive(Debug, PartialEq, Eq)]
    struct State {
        calls: u32,
    }

    struct TestExtension;

    struct IntegerExtension;

    struct EchoIntegerExtension;

    static SLOT: PackageStateStore<State> = PackageStateStore::new();
    static SLOT_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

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
        let _lock = SLOT_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        assert_eq!(
            // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
            unsafe { stateful_lbm_extension_handler::<TestExtension>(core::ptr::null_mut(), 0) },
            0
        );

        let mut state = State { calls: 0 };
        let state_guard =
            crate::test_support::install_state(&SLOT, &mut state).expect("install extension state");

        assert_eq!(
            // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
            unsafe { stateful_lbm_extension_handler::<TestExtension>(core::ptr::null_mut(), 0) },
            super::LBM_TRUE
        );
        drop(state_guard);
        assert_eq!(state, State { calls: 1 });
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
        let _lock = SLOT_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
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

        let fn_desc: super::ExtensionDescriptor =
            super::ExtensionDescriptor::stateless(crate::extension_name!("ext-fn"), add_one);
        let closure_desc: super::ExtensionDescriptor =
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

    #[test]
    fn infallible_conversions_and_tuple_codecs_round_trip() {
        assert_eq!(LispValue::from(true), LispValue::true_value());
        assert_eq!(LispValue::from(false), LispValue::nil());
        assert_eq!(LispValue::from(-320_i16).decode_i32_exact(), Some(-320));
        assert_eq!(LispValue::from(65_000_u16).decode_u32_exact(), Some(65_000));
        assert_eq!(
            LispValue::try_from_immediate_i28(42),
            Ok(LispValue::from(42_i16))
        );
        assert!(LispValue::try_from_immediate_i28(super::LBM_INT_MAX + 1).is_err());

        let mut raw = [
            super::LBM_TRUE,
            0_u32,
            super::LBM_TRUE,
            0_u32,
            super::LBM_TRUE,
            0_u32,
            super::LBM_TRUE,
        ];
        let args = super::LispArgs::from_raw(raw.as_mut_ptr(), raw.len() as u32).unwrap();
        assert_eq!(args.extract::<(bool, bool)>(), None);
        assert_eq!(
            args.extract_prefix::<(bool, bool, bool, bool, bool, bool)>(),
            Some((true, false, true, false, true, false))
        );
        assert_eq!(
            args.extract::<(bool, bool, bool, bool, bool, bool, LispValue)>(),
            Some((
                true,
                false,
                true,
                false,
                true,
                false,
                LispValue::true_value()
            ))
        );
        assert_eq!(LispArgs::empty().extract::<()>(), Some(()));
        assert_eq!(args.extract_prefix::<()>(), Some(()));
    }

    #[test]
    fn stateful_fn_extension_descriptor_invokes_function_and_closure() {
        fn bump(state: &mut State, args: LispArgs<'_>) -> LispValue {
            let delta = args
                .extract::<(LispValue,)>()
                .and_then(|(value,)| value.decode_u32_exact())
                .unwrap_or(1);
            state.calls += delta;
            LispValue::from(u16::try_from(state.calls).unwrap_or(u16::MAX))
        }

        let _lock = SLOT_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let mut state = State { calls: 0 };
        let state_guard =
            crate::test_support::install_state(&SLOT, &mut state).expect("install extension state");

        let fn_desc = super::ExtensionDescriptor::<State>::stateful_fn(
            crate::extension_name!("ext-bump"),
            bump,
        );
        let closure_desc = super::ExtensionDescriptor::<State>::stateful_fn(
            crate::extension_name!("ext-reset"),
            |state, _args| {
                state.calls = 0;
                LispValue::from(true)
            },
        );
        assert!(fn_desc.is_stateful());
        assert!(closure_desc.is_stateful());

        let mut arg = [super::encode_integer(4)];
        assert_eq!(
            // SAFETY: `arg` points to 1 live `u32` value for this call.
            unsafe { (fn_desc.handler())(arg.as_mut_ptr(), 1) },
            super::encode_integer(4)
        );
        assert_eq!(
            crate::test_support::with_installed_state(&SLOT, |state| state.calls),
            Some(4)
        );
        assert_eq!(
            // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
            unsafe { (closure_desc.handler())(core::ptr::null_mut(), 0) },
            super::LBM_TRUE
        );
        drop(state_guard);
        assert_eq!(state, State { calls: 0 });
    }
}
