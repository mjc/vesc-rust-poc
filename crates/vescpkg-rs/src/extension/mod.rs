//! `LispBM` extension descriptor validation and registration errors.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use vescpkg_rs_sys::LbmValue;

mod args;
mod ops;
mod register;
mod value;

#[cfg(test)]
mod tests;

pub use args::{FromLispArgs, LispArgs};
pub use ops::{LispCtx, LispFlatValue, LispFlatValueBuilder, LispProcess};
pub(crate) use register::ExtensionRegistrationError;
pub use register::{
    ExtensionDescriptor, ExtensionName, ExtensionRegistration, LbmExtension, StatefulLbmExtension,
    lbm_extension_handler, stateful_lbm_extension_handler,
};
pub use value::{FromLispValue, IntoLispValue};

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
