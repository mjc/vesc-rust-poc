use core::ffi::CStr;

use vescpkg_rs_sys::{LbmValue, raw::LbmFlatValue};

use super::{LispContextId, LispFlatValueError, LispMessageError, LispSymbol, LispValue};

/// Process controls for `LispBM` evaluation and unblocking contexts.
pub struct LispProcess;

/// Callback-scoped `LispBM` extension context.
///
/// Obtained from [`LispArgs::ctx`](super::LispArgs::ctx) while an extension callback is executing;
/// cannot outlive the callback or cross threads (`!Send`, `!Sync`).
#[derive(Clone, Copy)]
pub struct LispCtx<'a> {
    _scope: core::marker::PhantomData<(&'a mut (), *mut ())>,
}

impl LispCtx<'_> {
    pub(super) const fn new() -> Self {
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

impl LispSymbol {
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

impl LispValue {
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

    /// Send this value to a running `LispBM` context.
    pub fn send_to(self, context: LispContextId) -> Result<(), LispMessageError> {
        // SAFETY: `context` and `self` are valid firmware `LispBM` scalar handles.
        (unsafe { crate::ffi::lbm_send_message(context.raw(), self.raw()) } == 1)
            .then_some(())
            .ok_or(LispMessageError::Rejected)
    }
}
