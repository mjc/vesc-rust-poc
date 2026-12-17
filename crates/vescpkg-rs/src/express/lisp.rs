//! Core typed `LispBM` operations for the Express shared runtime.

use core::ffi::c_char;

use super::{
    ExpressFlatValue, ExpressFlatValueBuilder, ExpressFlatValueError, ExpressLispMessageError,
};
use vescpkg_rs_sys::express::{
    AddExtension, AddSymbolConst, CreateByteArray, ExpressCallError, ExpressInterface, ExpressSlot,
    ExpressWord, ExtensionHandler, GetSymbolByName, LbmBlockCtxFromExtension, LbmCar, LbmCdr,
    LbmCons, LbmContinueEval, LbmDecAsFloat, LbmDecAsI32, LbmDecAsU32, LbmDecChar, LbmDecStr,
    LbmDecSym, LbmEncChar, LbmEncFloat, LbmEncI, LbmEncI32, LbmEncSym, LbmEncU, LbmEncU32,
    LbmEvalIsPaused, LbmGetCurrentCid, LbmIsByteArray, LbmIsChar, LbmIsCons, LbmIsNumber,
    LbmIsSymbol, LbmIsSymbolNil, LbmIsSymbolTrue, LbmListDestructiveReverse, LbmPauseEvalWithGc,
    LbmSendMessage, LbmUnblockCtx, LbmUnblockCtxUnboxed, SetErrorReason,
};

/// Error returned when Express rejects a `LispBM` operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExpressLispOperationError {
    /// The firmware did not expose the requested operation.
    Unavailable(ExpressCallError),
    /// Firmware rejected the operation or its arguments.
    Rejected,
}

impl core::fmt::Display for ExpressLispOperationError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Unavailable(error) => {
                write!(formatter, "Express LispBM slot unavailable: {error}")
            }
            Self::Rejected => formatter.write_str("Express firmware rejected the LispBM operation"),
        }
    }
}

impl core::error::Error for ExpressLispOperationError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Unavailable(error) => Some(error),
            Self::Rejected => None,
        }
    }
}

/// RAII guard that pauses `LispBM` evaluation with GC and resumes it on drop.
#[must_use = "dropping EvalPauseGuard immediately calls continue_eval"]
#[derive(Debug)]
pub struct EvalPauseGuard<'a> {
    lisp: ExpressLisp<'a>,
    continue_eval: LbmContinueEval,
}

impl<'a> EvalPauseGuard<'a> {
    /// Pause `LispBM` evaluation while retaining at least `num_free` words, and
    /// return a guard that calls `continue_eval` on drop.
    ///
    /// Resolves `lbm_continue_eval` before pausing so a missing resume slot
    /// cannot leave `LispBM` paused.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when `lbm_continue_eval` or
    /// `lbm_pause_eval_with_gc` is absent.
    pub fn new(lisp: ExpressLisp<'a>, num_free: u32) -> Result<Self, ExpressCallError> {
        // SAFETY: `lisp` was constructed from a valid v1 Express table where `LbmContinueEval` matches its C ABI.
        let continue_eval: LbmContinueEval =
            unsafe { lisp.interface.function(ExpressSlot::LbmContinueEval) }?;
        lisp.pause_eval_with_gc(num_free)?;
        Ok(Self {
            lisp,
            continue_eval,
        })
    }

    /// Resume evaluation explicitly by dropping this guard.
    pub fn resume(self) {
        drop(self);
    }

    /// Return the underlying [`ExpressLisp`] handle.
    #[must_use]
    pub const fn lisp(&self) -> ExpressLisp<'a> {
        self.lisp
    }
}

impl Drop for EvalPauseGuard<'_> {
    fn drop(&mut self) {
        // SAFETY: `self.continue_eval` was resolved from a validated v1 Express
        // table before pausing evaluation and takes no arguments.
        unsafe { (self.continue_eval)() };
    }
}

/// A typed Express `LispBM` value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct ExpressLispValue(u32);

impl ExpressLispValue {
    /// Construct a value from the firmware representation.
    #[must_use]
    pub const fn new(raw: u32) -> Self {
        Self(raw)
    }

    /// Return the firmware representation.
    #[must_use]
    pub const fn raw(self) -> u32 {
        self.0
    }
}

/// A typed Express `LispBM` symbol identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct ExpressLispSymbol(u32);

impl ExpressLispSymbol {
    /// Construct a symbol identifier from the firmware representation.
    #[must_use]
    pub const fn new(raw: u32) -> Self {
        Self(raw)
    }

    /// Return the firmware representation.
    #[must_use]
    pub const fn raw(self) -> u32 {
        self.0
    }
}

/// Checked core `LispBM` operations supplied by Express firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExpressLisp<'a> {
    interface: ExpressInterface<'a>,
}

impl<'a> ExpressLisp<'a> {
    /// Adopt a validated Express table as a `LispBM` provider.
    ///
    /// # Safety
    ///
    /// The table must be the live v1 Express firmware table on a matching
    /// target, with the pinned C signatures retained for its lifetime.
    #[must_use]
    pub const unsafe fn from_interface(interface: ExpressInterface<'a>) -> Self {
        Self { interface }
    }

    /// Encode a signed `LispBM` integer.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_enc_i` slot is absent.
    pub fn enc_i(self, value: i32) -> Result<ExpressLispValue, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmEncI` matches `LbmEncI`.
        let encode: LbmEncI = unsafe { self.interface.function(ExpressSlot::LbmEncI) }?;
        // SAFETY: `encode` is a validated firmware function pointer taking a scalar integer.
        Ok(ExpressLispValue::new(unsafe { encode(value) }))
    }

    /// Encode an unsigned `LispBM` integer.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_enc_u` slot is absent.
    pub fn enc_u(self, value: u32) -> Result<ExpressLispValue, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmEncU` matches `LbmEncU`.
        let encode: LbmEncU = unsafe { self.interface.function(ExpressSlot::LbmEncU) }?;
        // SAFETY: `encode` is a validated firmware function pointer taking a scalar integer.
        Ok(ExpressLispValue::new(unsafe { encode(value) }))
    }

    /// Encode a `LispBM` character.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_enc_char` slot is absent.
    pub fn enc_char(self, value: u8) -> Result<ExpressLispValue, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmEncChar` matches `LbmEncChar`.
        let encode: LbmEncChar = unsafe { self.interface.function(ExpressSlot::LbmEncChar) }?;
        // SAFETY: `encode` is a validated firmware function pointer taking a scalar byte.
        Ok(ExpressLispValue::new(unsafe { encode(value) }))
    }

    /// Encode a `LispBM` float.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_enc_float` slot is absent.
    pub fn enc_float(self, value: f32) -> Result<ExpressLispValue, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmEncFloat` matches `LbmEncFloat`.
        let encode: LbmEncFloat = unsafe { self.interface.function(ExpressSlot::LbmEncFloat) }?;
        // SAFETY: `encode` is a validated firmware function pointer taking a scalar float.
        Ok(ExpressLispValue::new(unsafe { encode(value) }))
    }

    /// Encode a 32-bit signed `LispBM` value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_enc_i32` slot is absent.
    pub fn enc_i32(self, value: i32) -> Result<ExpressLispValue, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmEncI32` matches `LbmEncI32`.
        let encode: LbmEncI32 = unsafe { self.interface.function(ExpressSlot::LbmEncI32) }?;
        // SAFETY: `encode` is a validated firmware function pointer taking a scalar integer.
        Ok(ExpressLispValue::new(unsafe { encode(value) }))
    }

    /// Encode a 32-bit unsigned `LispBM` value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_enc_u32` slot is absent.
    pub fn enc_u32(self, value: u32) -> Result<ExpressLispValue, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmEncU32` matches `LbmEncU32`.
        let encode: LbmEncU32 = unsafe { self.interface.function(ExpressSlot::LbmEncU32) }?;
        // SAFETY: `encode` is a validated firmware function pointer taking a scalar integer.
        Ok(ExpressLispValue::new(unsafe { encode(value) }))
    }

    /// Encode a `LispBM` symbol identifier.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_enc_sym` slot is absent.
    pub fn enc_sym(self, symbol: ExpressLispSymbol) -> Result<ExpressLispValue, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmEncSym` matches `LbmEncSym`.
        let encode: LbmEncSym = unsafe { self.interface.function(ExpressSlot::LbmEncSym) }?;
        // SAFETY: `encode` is a validated firmware function pointer taking a scalar symbol id.
        Ok(ExpressLispValue::new(unsafe { encode(symbol.raw()) }))
    }

    /// Decode a `LispBM` value as a float.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_dec_as_float` slot is absent.
    pub fn dec_as_float(self, value: ExpressLispValue) -> Result<f32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmDecAsFloat` matches `LbmDecAsFloat`.
        let decode: LbmDecAsFloat = unsafe { self.interface.function(ExpressSlot::LbmDecAsFloat) }?;
        // SAFETY: `decode` is a validated firmware function pointer taking a LispBM value word.
        Ok(unsafe { decode(value.raw()) })
    }

    /// Decode a `LispBM` value as an unsigned 32-bit integer.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_dec_as_u32` slot is absent.
    pub fn dec_as_u32(self, value: ExpressLispValue) -> Result<u32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmDecAsU32` matches `LbmDecAsU32`.
        let decode: LbmDecAsU32 = unsafe { self.interface.function(ExpressSlot::LbmDecAsU32) }?;
        // SAFETY: `decode` is a validated firmware function pointer taking a LispBM value word.
        Ok(unsafe { decode(value.raw()) })
    }

    /// Decode a `LispBM` value as a signed 32-bit integer.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_dec_as_i32` slot is absent.
    pub fn dec_as_i32(self, value: ExpressLispValue) -> Result<i32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmDecAsI32` matches `LbmDecAsI32`.
        let decode: LbmDecAsI32 = unsafe { self.interface.function(ExpressSlot::LbmDecAsI32) }?;
        // SAFETY: `decode` is a validated firmware function pointer taking a LispBM value word.
        Ok(unsafe { decode(value.raw()) })
    }

    /// Decode a `LispBM` value as a character.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_dec_char` slot is absent.
    pub fn dec_char(self, value: ExpressLispValue) -> Result<u8, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmDecChar` matches `LbmDecChar`.
        let decode: LbmDecChar = unsafe { self.interface.function(ExpressSlot::LbmDecChar) }?;
        // SAFETY: `decode` is a validated firmware function pointer taking a LispBM value word.
        Ok(unsafe { decode(value.raw()) })
    }

    /// Decode a `LispBM` string value to the firmware-owned C string pointer.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_dec_str` slot is absent.
    ///
    /// # Safety
    ///
    /// The returned pointer is owned by firmware and is only valid for the
    /// lifetime promised by the Express header. It must not be freed or
    /// written by the caller.
    pub unsafe fn dec_str(self, value: ExpressLispValue) -> Result<*mut c_char, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmDecStr` matches `LbmDecStr`.
        let decode: LbmDecStr = unsafe { self.interface.function(ExpressSlot::LbmDecStr) }?;
        // SAFETY: `decode` is a validated firmware function pointer; caller upholds pointer-use lifetime rules.
        Ok(unsafe { decode(value.raw()) })
    }

    /// Decode a `LispBM` value as a symbol identifier.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_dec_sym` slot is absent.
    pub fn dec_sym(self, value: ExpressLispValue) -> Result<ExpressLispSymbol, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmDecSym` matches `LbmDecSym`.
        let decode: LbmDecSym = unsafe { self.interface.function(ExpressSlot::LbmDecSym) }?;
        // SAFETY: `decode` is a validated firmware function pointer taking a LispBM value word.
        Ok(ExpressLispSymbol::new(unsafe { decode(value.raw()) }))
    }

    /// Construct a `LispBM` cons cell.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_cons` slot is absent.
    pub fn cons(
        self,
        car: ExpressLispValue,
        cdr: ExpressLispValue,
    ) -> Result<ExpressLispValue, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmCons` matches `LbmCons`.
        let cons: LbmCons = unsafe { self.interface.function(ExpressSlot::LbmCons) }?;
        // SAFETY: `cons` is a validated firmware function pointer taking two LispBM value words.
        Ok(ExpressLispValue::new(unsafe { cons(car.raw(), cdr.raw()) }))
    }

    /// Return the car of a `LispBM` cons value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_car` slot is absent.
    pub fn car(self, value: ExpressLispValue) -> Result<ExpressLispValue, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmCar` matches `LbmCar`.
        let car: LbmCar = unsafe { self.interface.function(ExpressSlot::LbmCar) }?;
        // SAFETY: `car` is a validated firmware function pointer taking a LispBM value word.
        Ok(ExpressLispValue::new(unsafe { car(value.raw()) }))
    }

    /// Return the cdr of a `LispBM` cons value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_cdr` slot is absent.
    pub fn cdr(self, value: ExpressLispValue) -> Result<ExpressLispValue, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmCdr` matches `LbmCdr`.
        let cdr: LbmCdr = unsafe { self.interface.function(ExpressSlot::LbmCdr) }?;
        // SAFETY: `cdr` is a validated firmware function pointer taking a LispBM value word.
        Ok(ExpressLispValue::new(unsafe { cdr(value.raw()) }))
    }

    /// Reverse a `LispBM` list using firmware's destructive helper.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_list_destructive_reverse` slot is absent.
    pub fn list_destructive_reverse(
        self,
        value: ExpressLispValue,
    ) -> Result<ExpressLispValue, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmListDestructiveReverse` matches its C ABI.
        let reverse: LbmListDestructiveReverse = unsafe {
            self.interface
                .function(ExpressSlot::LbmListDestructiveReverse)
        }?;
        // SAFETY: `reverse` is a validated firmware function pointer taking a LispBM value word.
        Ok(ExpressLispValue::new(unsafe { reverse(value.raw()) }))
    }

    /// Return whether a value is a byte array.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_is_byte_array` slot is absent.
    pub fn is_byte_array(self, value: ExpressLispValue) -> Result<bool, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmIsByteArray` matches `LbmIsByteArray`.
        let check: LbmIsByteArray =
            unsafe { self.interface.function(ExpressSlot::LbmIsByteArray) }?;
        // SAFETY: `check` is a validated firmware predicate taking a LispBM value word.
        Ok(unsafe { check(value.raw()) })
    }

    /// Return whether a value is a cons cell.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_is_cons` slot is absent.
    pub fn is_cons(self, value: ExpressLispValue) -> Result<bool, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmIsCons` matches `LbmIsCons`.
        let check: LbmIsCons = unsafe { self.interface.function(ExpressSlot::LbmIsCons) }?;
        // SAFETY: `check` is a validated firmware predicate taking a LispBM value word.
        Ok(unsafe { check(value.raw()) })
    }

    /// Return whether a value is numeric.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_is_number` slot is absent.
    pub fn is_number(self, value: ExpressLispValue) -> Result<bool, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmIsNumber` matches `LbmIsNumber`.
        let check: LbmIsNumber = unsafe { self.interface.function(ExpressSlot::LbmIsNumber) }?;
        // SAFETY: `check` is a validated firmware predicate taking a LispBM value word.
        Ok(unsafe { check(value.raw()) })
    }

    /// Return whether a value is a character.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_is_char` slot is absent.
    pub fn is_char(self, value: ExpressLispValue) -> Result<bool, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmIsChar` matches `LbmIsChar`.
        let check: LbmIsChar = unsafe { self.interface.function(ExpressSlot::LbmIsChar) }?;
        // SAFETY: `check` is a validated firmware predicate taking a LispBM value word.
        Ok(unsafe { check(value.raw()) })
    }

    /// Return whether a value is a symbol.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_is_symbol` slot is absent.
    pub fn is_symbol(self, value: ExpressLispValue) -> Result<bool, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmIsSymbol` matches `LbmIsSymbol`.
        let check: LbmIsSymbol = unsafe { self.interface.function(ExpressSlot::LbmIsSymbol) }?;
        // SAFETY: `check` is a validated firmware predicate taking a LispBM value word.
        Ok(unsafe { check(value.raw()) })
    }

    /// Return whether a `LispBM` symbol identifier is `nil`.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_is_symbol_nil` slot is absent.
    pub fn is_symbol_nil(self, symbol: ExpressLispSymbol) -> Result<bool, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmIsSymbolNil` matches `LbmIsSymbolNil`.
        let check: LbmIsSymbolNil =
            unsafe { self.interface.function(ExpressSlot::LbmIsSymbolNil) }?;
        // SAFETY: `check` is a validated firmware predicate taking a scalar symbol id.
        Ok(unsafe { check(symbol.raw()) })
    }

    /// Return whether a `LispBM` symbol identifier is `true`.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_is_symbol_true` slot is absent.
    pub fn is_symbol_true(self, symbol: ExpressLispSymbol) -> Result<bool, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmIsSymbolTrue` matches `LbmIsSymbolTrue`.
        let check: LbmIsSymbolTrue =
            unsafe { self.interface.function(ExpressSlot::LbmIsSymbolTrue) }?;
        // SAFETY: `check` is a validated firmware predicate taking a scalar symbol id.
        Ok(unsafe { check(symbol.raw()) })
    }

    fn symbol_constant(self, slot: ExpressSlot) -> Result<ExpressLispSymbol, ExpressCallError> {
        let value = self
            .interface
            .word(slot)
            .map(ExpressWord::get)
            .ok_or(ExpressCallError { slot })?;
        Ok(ExpressLispSymbol::new(value))
    }

    /// Return the firmware's `nil` symbol constant.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_enc_sym_nil` slot is absent.
    pub fn symbol_nil(self) -> Result<ExpressLispSymbol, ExpressCallError> {
        self.symbol_constant(ExpressSlot::LbmEncSymNil)
    }

    /// Return the firmware's `true` symbol constant.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_enc_sym_true` slot is absent.
    pub fn symbol_true(self) -> Result<ExpressLispSymbol, ExpressCallError> {
        self.symbol_constant(ExpressSlot::LbmEncSymTrue)
    }

    /// Return the firmware's `terror` symbol constant.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_enc_sym_terror` slot is absent.
    pub fn symbol_terror(self) -> Result<ExpressLispSymbol, ExpressCallError> {
        self.symbol_constant(ExpressSlot::LbmEncSymTerror)
    }

    /// Return the firmware's `eerror` symbol constant.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_enc_sym_eerror` slot is absent.
    pub fn symbol_eerror(self) -> Result<ExpressLispSymbol, ExpressCallError> {
        self.symbol_constant(ExpressSlot::LbmEncSymEerror)
    }

    /// Return the firmware's `merror` symbol constant.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_enc_sym_merror` slot is absent.
    pub fn symbol_merror(self) -> Result<ExpressLispSymbol, ExpressCallError> {
        self.symbol_constant(ExpressSlot::LbmEncSymMerror)
    }

    /// Return the firmware's current `LispBM` context identifier.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_get_current_cid` slot is absent.
    pub fn current_cid(self) -> Result<u32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmGetCurrentCid` matches `LbmGetCurrentCid`.
        let current: LbmGetCurrentCid =
            unsafe { self.interface.function(ExpressSlot::LbmGetCurrentCid) }?;
        // SAFETY: `current` is a validated firmware function pointer with no arguments.
        Ok(unsafe { current() })
    }

    /// Send a message to a `LispBM` context.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_send_message` slot is absent.
    pub fn send_message(self, cid: u32, value: ExpressLispValue) -> Result<i32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmSendMessage` matches `LbmSendMessage`.
        let send: LbmSendMessage = unsafe { self.interface.function(ExpressSlot::LbmSendMessage) }?;
        // SAFETY: `send` is a validated firmware function pointer taking scalar context and value words.
        Ok(unsafe { send(cid, value.raw()) })
    }

    /// Block the current extension context.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_block_ctx_from_extension` slot is absent.
    pub fn block_context(self) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmBlockCtxFromExtension` matches its C ABI.
        let block: LbmBlockCtxFromExtension = unsafe {
            self.interface
                .function(ExpressSlot::LbmBlockCtxFromExtension)
        }?;
        // SAFETY: `block` is a validated firmware function pointer with no arguments.
        unsafe { block() };
        Ok(())
    }

    /// Unblock a `LispBM` context with an unboxed value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressLispMessageError`] when the slot is absent or firmware
    /// rejects the unblock.
    pub fn unblock_context_unboxed(
        self,
        cid: u32,
        value: ExpressLispValue,
    ) -> Result<(), ExpressLispMessageError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmUnblockCtxUnboxed` matches its C ABI.
        let unblock: LbmUnblockCtxUnboxed =
            unsafe { self.interface.function(ExpressSlot::LbmUnblockCtxUnboxed) }
                .map_err(ExpressLispMessageError::Unavailable)?;
        // SAFETY: `unblock` is a validated firmware function pointer taking scalar context and value words.
        if unsafe { unblock(cid, value.raw()) } {
            Ok(())
        } else {
            Err(ExpressLispMessageError::Rejected)
        }
    }

    /// Start building an ownership-scoped flattened `LispBM` value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressFlatValueError`] when the slot is absent or firmware
    /// rejects starting the flat value.
    pub fn start_flatten(
        self,
        buffer_size: usize,
    ) -> Result<ExpressFlatValueBuilder<'a>, ExpressFlatValueError> {
        ExpressFlatValueBuilder::start(self.interface, buffer_size)
    }

    /// Unblock a context with a finalized flattened `LispBM` value.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressLispMessageError`] when the unblock slot is absent or
    /// firmware rejects the unblock.
    pub fn unblock_context_flat(
        self,
        cid: u32,
        mut value: ExpressFlatValue<'a>,
    ) -> Result<(), ExpressLispMessageError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmUnblockCtx` matches its C ABI.
        let unblock: LbmUnblockCtx = unsafe { self.interface.function(ExpressSlot::LbmUnblockCtx) }
            .map_err(ExpressLispMessageError::Unavailable)?;
        // SAFETY: `value` is a finalized flat-value buffer owned exclusively by `value`.
        if unsafe { unblock(cid, value.raw_mut()) } {
            value.relinquish();
            Ok(())
        } else {
            Err(ExpressLispMessageError::Rejected)
        }
    }

    /// Pause `LispBM` evaluation while retaining at least `num_free` words.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_pause_eval_with_gc` slot is absent.
    pub fn pause_eval_with_gc(self, num_free: u32) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmPauseEvalWithGc` matches its C ABI.
        let pause: LbmPauseEvalWithGc =
            unsafe { self.interface.function(ExpressSlot::LbmPauseEvalWithGc) }?;
        // SAFETY: `pause` is a validated firmware function pointer taking a scalar word count.
        unsafe { pause(num_free) };
        Ok(())
    }

    /// Continue `LispBM` evaluation after a prior pause.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_continue_eval` slot is absent.
    pub fn continue_eval(self) -> Result<(), ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmContinueEval` matches its C ABI.
        let continue_eval: LbmContinueEval =
            unsafe { self.interface.function(ExpressSlot::LbmContinueEval) }?;
        // SAFETY: `continue_eval` is a validated firmware function pointer with no arguments.
        unsafe { continue_eval() };
        Ok(())
    }

    /// Pause `LispBM` evaluation with GC and return an RAII guard that resumes on drop.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when `lbm_continue_eval` or
    /// `lbm_pause_eval_with_gc` is absent.
    pub fn pause_eval_guard(self, num_free: u32) -> Result<EvalPauseGuard<'a>, ExpressCallError> {
        EvalPauseGuard::new(self, num_free)
    }

    /// Return whether `LispBM` evaluation is currently paused.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_eval_is_paused` slot is absent.
    pub fn eval_is_paused(self) -> Result<bool, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmEvalIsPaused` matches its C ABI.
        let is_paused: LbmEvalIsPaused =
            unsafe { self.interface.function(ExpressSlot::LbmEvalIsPaused) }?;
        // SAFETY: `is_paused` is a validated firmware function pointer with no arguments.
        Ok(unsafe { is_paused() })
    }

    /// Register a native `LispBM` extension with firmware.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressLispOperationError`] when the slot is absent or
    /// firmware rejects registration.
    ///
    /// # Safety
    ///
    /// `name` must point to a writable, NUL-terminated C string and remain
    /// valid for the duration of the call. `handler` must use the exact
    /// Express extension callback ABI and obey firmware's callback rules.
    pub unsafe fn add_extension(
        self,
        name: *mut c_char,
        handler: ExtensionHandler,
    ) -> Result<(), ExpressLispOperationError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmAddExtension` matches `AddExtension`.
        let add: AddExtension = unsafe { self.interface.function(ExpressSlot::LbmAddExtension) }
            .map_err(ExpressLispOperationError::Unavailable)?;
        // SAFETY: the caller guarantees `name` and `handler` satisfy the firmware extension contract.
        if unsafe { add(name, handler) } {
            Ok(())
        } else {
            Err(ExpressLispOperationError::Rejected)
        }
    }

    /// Set the firmware-owned error reason for the current `LispBM` context.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_set_error_reason` slot is absent.
    ///
    /// # Safety
    ///
    /// `reason` must point to a writable, NUL-terminated C string valid for
    /// the duration of the call.
    pub unsafe fn set_error_reason(self, reason: *mut c_char) -> Result<i32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmSetErrorReason` matches `SetErrorReason`.
        let set: SetErrorReason =
            unsafe { self.interface.function(ExpressSlot::LbmSetErrorReason) }?;
        // SAFETY: the caller guarantees `reason` is a valid writable NUL-terminated C string.
        Ok(unsafe { set(reason) })
    }

    /// Add a named symbol constant and write its identifier to `symbol`.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_add_symbol_const` slot is absent.
    ///
    /// # Safety
    ///
    /// `name` must be a valid NUL-terminated C string and `symbol` must be
    /// non-null and writable for the duration of the call.
    pub unsafe fn add_symbol_const(
        self,
        name: *const c_char,
        symbol: *mut u32,
    ) -> Result<i32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmAddSymbolConst` matches `AddSymbolConst`.
        let add: AddSymbolConst =
            unsafe { self.interface.function(ExpressSlot::LbmAddSymbolConst) }?;
        // SAFETY: the caller guarantees `name` and `symbol` satisfy the C ABI pointer preconditions.
        Ok(unsafe { add(name, symbol) })
    }

    /// Look up a symbol by name and write its identifier to `symbol`.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] when the `lbm_get_symbol_by_name` slot is absent.
    ///
    /// # Safety
    ///
    /// `name` must be a valid NUL-terminated C string and `symbol` must be
    /// non-null and writable for the duration of the call.
    pub unsafe fn get_symbol_by_name(
        self,
        name: *const c_char,
        symbol: *mut u32,
    ) -> Result<i32, ExpressCallError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmGetSymbolByName` matches `GetSymbolByName`.
        let get: GetSymbolByName =
            unsafe { self.interface.function(ExpressSlot::LbmGetSymbolByName) }?;
        // SAFETY: the caller guarantees `name` and `symbol` satisfy the C ABI pointer preconditions.
        Ok(unsafe { get(name, symbol) })
    }

    /// Ask firmware to create a byte-array value in place.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressLispOperationError`] when the slot is absent or
    /// firmware rejects the allocation.
    ///
    /// # Safety
    ///
    /// `value` must be non-null and writable for the duration of the call.
    pub unsafe fn create_byte_array(
        self,
        value: *mut ExpressLispValue,
        elements: u32,
    ) -> Result<(), ExpressLispOperationError> {
        // SAFETY: `self` was constructed from a valid v1 Express table where `LbmCreateByteArray` matches `CreateByteArray`.
        let create: CreateByteArray =
            unsafe { self.interface.function(ExpressSlot::LbmCreateByteArray) }
                .map_err(ExpressLispOperationError::Unavailable)?;
        // SAFETY: `ExpressLispValue` is `repr(transparent)` over `u32` and the caller guarantees `value` is writable.
        if unsafe { create(value.cast(), elements) } {
            Ok(())
        } else {
            Err(ExpressLispOperationError::Rejected)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::ExpressLisp;
    use vescpkg_rs_sys::express::{
        EXPRESS_C_IF_VERSION, EXPRESS_IF_SLOT_COUNT, ExpressCallError, ExpressInterface,
        ExpressSlot,
    };

    #[test]
    fn eval_pause_guard_checks_continue_eval_before_pausing() {
        let mut words = [0_u32; EXPRESS_IF_SLOT_COUNT];
        words[0] = EXPRESS_C_IF_VERSION;
        words[ExpressSlot::LbmPauseEvalWithGc.index()] = 0x1000;

        let interface = ExpressInterface::from_words(&words).expect("valid version");
        // SAFETY: `interface` has a validated v1 header word and `LbmContinueEval` is absent.
        let lisp = unsafe { ExpressLisp::from_interface(interface) };
        assert_eq!(
            lisp.pause_eval_guard(64).unwrap_err(),
            ExpressCallError {
                slot: ExpressSlot::LbmContinueEval
            }
        );
    }
}
