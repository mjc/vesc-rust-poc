//! Express table loading and capability inspection.

use super::table::{ExpressSlot, ExpressTable, ExpressTableError};
use super::types::{EXPRESS_IF_SLOT_COUNT, ExpressAddress, ExpressTarget, ExpressWord};

/// Error returned while loading an Express interface table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExpressLoadError {
    /// The table failed its version check.
    Table(ExpressTableError),
    /// Express fixed-address tables require a 32-bit target pointer width.
    UnsupportedPointerWidth,
}

impl core::fmt::Display for ExpressLoadError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Table(error) => write!(formatter, "Express interface table error: {error}"),
            Self::UnsupportedPointerWidth => {
                formatter.write_str("Express interface tables require a 32-bit target")
            }
        }
    }
}

impl core::error::Error for ExpressLoadError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Table(error) => Some(error),
            Self::UnsupportedPointerWidth => None,
        }
    }
}

/// Error returned when a callable Express slot is absent or null.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExpressCallError {
    /// The named function slot that was unavailable.
    pub slot: ExpressSlot,
}

impl core::fmt::Display for ExpressCallError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            formatter,
            "Express slot `{}` (index {}) is unavailable",
            self.slot.name(),
            self.slot.index()
        )
    }
}

impl core::error::Error for ExpressCallError {}

/// A validated Express v1 interface table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExpressInterface<'a> {
    table: ExpressTable<'a>,
}

impl<'a> ExpressInterface<'a> {
    /// Validate and borrow a table supplied by a host fixture or caller.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressLoadError::Table`] if `words` is empty or does not match
    /// the pinned Express interface version.
    pub const fn from_words(words: &'a [u32]) -> Result<Self, ExpressLoadError> {
        match ExpressTable::load(words) {
            Ok(table) => Ok(Self { table }),
            Err(error) => Err(ExpressLoadError::Table(error)),
        }
    }

    /// Borrow the validated table.
    #[must_use]
    pub const fn table(self) -> ExpressTable<'a> {
        self.table
    }

    /// Return whether a named slot is present in this firmware table.
    #[must_use]
    pub const fn has_slot(self, slot: ExpressSlot) -> bool {
        self.table.len() > slot.index()
    }

    /// Return a named scalar or raw slot word when present.
    #[must_use]
    pub fn word(self, slot: ExpressSlot) -> Option<ExpressWord> {
        self.table.word_at(slot)
    }

    /// Return a non-null named function address when present.
    #[must_use]
    pub fn function_address(self, slot: ExpressSlot) -> Option<ExpressAddress> {
        self.table.function_address_at(slot)
    }

    /// Return whether a named function slot is present and non-null.
    #[must_use]
    pub fn has_function(self, slot: ExpressSlot) -> bool {
        self.function_address(slot).is_some()
    }

    /// Resolve a raw Express function pointer with its caller-selected C ABI.
    ///
    /// Returns [`ExpressCallError`] on non-32-bit targets or when `slot` is
    /// absent or null. Rejects `F` types whose size or alignment differs from
    /// `usize` at compile time.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressCallError`] on non-32-bit targets or when `slot` is
    /// absent or null.
    ///
    /// # Safety
    ///
    /// `F` must be the exact `unsafe extern "C" fn` signature declared for
    /// `slot` in the pinned Express header. The returned function points into
    /// firmware at a target address and may only be called while that firmware
    /// table remains valid on the matching 32-bit target. This method performs
    /// no target or signature validation.
    pub unsafe fn function<F: Copy>(self, slot: ExpressSlot) -> Result<F, ExpressCallError> {
        const {
            assert!(
                core::mem::size_of::<F>() == core::mem::size_of::<usize>()
                    && core::mem::align_of::<F>() == core::mem::align_of::<usize>(),
                "Express function pointer type must match pointer size and alignment"
            );
        }
        if usize::BITS != 32 {
            return Err(ExpressCallError { slot });
        }
        let address = self
            .function_address(slot)
            .ok_or(ExpressCallError { slot })?;
        let raw_addr = usize::try_from(address.get()).map_err(|_| ExpressCallError { slot })?;
        let raw = core::ptr::with_exposed_provenance::<()>(raw_addr);
        // SAFETY: the compile-time assertion verified `F` has the same size and
        // alignment as `*const ()`, `address` is non-null, and the caller
        // guarantees `F` is the exact C ABI function pointer type for `slot`.
        Ok(unsafe { core::mem::transmute_copy(&raw) })
    }

    /// Construct a view over the fixed firmware table for an Express target.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressLoadError::UnsupportedPointerWidth`] on non-32-bit
    /// targets, or [`ExpressLoadError::Table`] if the table fails version validation.
    ///
    /// # Safety
    ///
    /// The caller must be executing on the matching Express target and the
    /// firmware must keep the target's interface table mapped and readable for
    /// the returned lifetime. The fixed address is never valid as a host
    /// pointer and must not be used on a different architecture or target.
    pub unsafe fn from_target(target: ExpressTarget) -> Result<Self, ExpressLoadError> {
        if usize::BITS != 32 {
            return Err(ExpressLoadError::UnsupportedPointerWidth);
        }
        let base_addr = usize::try_from(target.interface_address())
            .map_err(|_| ExpressLoadError::UnsupportedPointerWidth)?;
        // SAFETY: we checked 32-bit pointer width and the caller guarantees the
        // target's fixed Express interface table is mapped and readable for `'a`.
        let words = unsafe {
            core::slice::from_raw_parts(
                core::ptr::with_exposed_provenance::<u32>(base_addr),
                EXPRESS_IF_SLOT_COUNT,
            )
        };
        Self::from_words(words)
    }
}
