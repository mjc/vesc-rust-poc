use vescpkg_rs_sys::LbmValue;

#[cfg(any(test, not(target_arch = "arm")))]
use super::{LBM_EERROR, LBM_TRUE};
use super::{
    LBM_INT_MAX, LBM_INT_MIN, LispIntegerError, LispList, LispListError, LispSymbol, LispValue,
    decode_integer, encode_integer, is_integer,
};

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
    /// are constructed through [`LispFlatValue`](super::LispFlatValue) when needed.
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
    /// are constructed through [`LispFlatValue`](super::LispFlatValue) when needed.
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
