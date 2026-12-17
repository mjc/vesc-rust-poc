//! Explicitly owned memory from the Express firmware allocator.

use core::mem::MaybeUninit;
use core::num::NonZeroUsize;
use core::ptr::NonNull;

use super::ExpressRuntime;
use vescpkg_rs_sys::express::ExpressCallError;

/// Error returned while creating an Express allocation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExpressAllocationError {
    /// The firmware allocator slot is absent.
    Unavailable(ExpressCallError),
    /// Zero-byte allocation was requested.
    ZeroSize,
    /// Requested allocation size exceeds `isize::MAX`.
    SizeOverflow,
    /// Firmware returned a null pointer.
    NullPointer,
}

impl core::fmt::Display for ExpressAllocationError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Unavailable(error) => {
                write!(formatter, "Express allocator slot unavailable: {error}")
            }
            Self::ZeroSize => formatter.write_str("Express allocation size must be non-zero"),
            Self::SizeOverflow => formatter.write_str("Express allocation size exceeds isize::MAX"),
            Self::NullPointer => formatter.write_str("Express allocator returned a null pointer"),
        }
    }
}

impl core::error::Error for ExpressAllocationError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Unavailable(error) => Some(error),
            Self::ZeroSize | Self::SizeOverflow | Self::NullPointer => None,
        }
    }
}

/// An owned byte allocation obtained from Express firmware.
///
/// The allocation is never copied into a host allocator and is released with
/// the matching firmware `free` slot when dropped.
#[must_use = "dropping an Express allocation immediately releases its firmware memory"]
#[derive(Debug)]
pub struct ExpressAllocation<'a> {
    runtime: ExpressRuntime<'a>,
    pointer: NonNull<u8>,
    len: NonZeroUsize,
}

impl<'a> ExpressAllocation<'a> {
    /// Allocate `len` uninitialized bytes from the Express firmware allocator.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressAllocationError`] when `len` is zero, overflows `isize`,
    /// the allocator slot is absent, or firmware returns null.
    pub fn new(runtime: ExpressRuntime<'a>, len: usize) -> Result<Self, ExpressAllocationError> {
        let Some(len) = NonZeroUsize::new(len) else {
            return Err(ExpressAllocationError::ZeroSize);
        };
        if isize::try_from(len.get()).is_err() {
            return Err(ExpressAllocationError::SizeOverflow);
        }
        let pointer = runtime
            .malloc(len.get())
            .map_err(ExpressAllocationError::Unavailable)?
            .cast::<u8>();
        let Some(pointer) = NonNull::new(pointer) else {
            return Err(ExpressAllocationError::NullPointer);
        };
        Ok(Self {
            runtime,
            pointer,
            len,
        })
    }

    /// Allocate and zero-initialize `len` bytes from the Express firmware allocator.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressAllocationError`] for the same failure modes as [`Self::new`].
    pub fn zeroed(runtime: ExpressRuntime<'a>, len: usize) -> Result<Self, ExpressAllocationError> {
        let mut allocation = Self::new(runtime, len)?;
        allocation.as_uninit_slice_mut().fill(MaybeUninit::new(0));
        Ok(allocation)
    }

    /// Return the allocation length.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len.get()
    }

    /// Return whether the allocation length is zero.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        false
    }

    /// Borrow the allocation as uninitialized byte storage.
    #[must_use]
    pub fn as_uninit_slice_mut(&mut self) -> &mut [MaybeUninit<u8>] {
        // SAFETY: `self.pointer` is non-null and exclusively owned for `self.len`
        // bytes (`<= isize::MAX`), and `MaybeUninit<u8>` requires no initialization.
        unsafe {
            core::slice::from_raw_parts_mut(
                self.pointer.as_ptr().cast::<MaybeUninit<u8>>(),
                self.len.get(),
            )
        }
    }

    /// Copy `bytes` into the start of this allocation and borrow the initialized prefix.
    ///
    /// Returns `None` when `bytes.len()` exceeds [`Self::len`].
    #[must_use]
    pub fn write_slice(&mut self, bytes: &[u8]) -> Option<&mut [u8]> {
        if bytes.len() > self.len.get() {
            return None;
        }
        // SAFETY: `bytes.len() <= self.len <= isize::MAX`, and `bytes` cannot
        // overlap this exclusively owned allocation.
        unsafe {
            core::ptr::copy_nonoverlapping(bytes.as_ptr(), self.pointer.as_ptr(), bytes.len());
        }
        // SAFETY: the copy above initialized the first `bytes.len()` bytes of
        // this exclusively owned allocation.
        Some(unsafe { core::slice::from_raw_parts_mut(self.pointer.as_ptr(), bytes.len()) })
    }

    /// Borrow the initialized allocation bytes.
    ///
    /// The caller must ensure firmware or this handle initialized every byte
    /// before reading them; `malloc` itself does not promise zeroed memory.
    ///
    /// # Safety
    ///
    /// Every byte in the allocation must have been initialized by the caller or
    /// firmware before this slice is created, and the allocation must remain
    /// exclusively owned by this handle for the returned borrow.
    #[must_use]
    pub unsafe fn as_slice(&self) -> &[u8] {
        // SAFETY: `self.pointer` is valid for `self.len <= isize::MAX` bytes
        // and the caller guarantees every byte is initialized.
        unsafe { core::slice::from_raw_parts(self.pointer.as_ptr(), self.len.get()) }
    }

    /// Borrow the initialized allocation bytes for mutation.
    ///
    /// Creating `&mut [u8]` over uninitialized bytes is undefined behavior;
    /// initialize the allocation through [`Self::zeroed`], [`Self::write_slice`],
    /// or [`Self::as_uninit_slice_mut`] before calling this method.
    ///
    /// # Safety
    ///
    /// Every byte in the allocation must have been initialized by the caller or
    /// firmware before this slice is created, and the allocation must remain
    /// exclusively owned by this handle for the returned borrow.
    pub unsafe fn as_mut_slice(&mut self) -> &mut [u8] {
        // SAFETY: `self.pointer` is exclusively owned and valid for
        // `self.len <= isize::MAX` bytes, and the caller guarantees every byte
        // is initialized.
        unsafe { core::slice::from_raw_parts_mut(self.pointer.as_ptr(), self.len.get()) }
    }
}

impl Drop for ExpressAllocation<'_> {
    fn drop(&mut self) {
        // SAFETY: `self.pointer` was allocated by `self.runtime.malloc` and is owned exclusively by `self`.
        let _ = unsafe { self.runtime.free(self.pointer.as_ptr().cast()) };
    }
}

/// An owned, fully zero-initialized byte allocation from Express firmware.
///
/// Unlike [`ExpressAllocation`], every byte is guaranteed initialized so
/// [`Self::as_slice`] and [`Self::as_mut_slice`] are safe without `unsafe`.
#[must_use = "dropping a ZeroedExpressAllocation immediately releases its firmware memory"]
#[derive(Debug)]
pub struct ZeroedExpressAllocation<'a>(ExpressAllocation<'a>);

impl<'a> ZeroedExpressAllocation<'a> {
    /// Allocate and zero-initialize `len` bytes from the Express firmware allocator.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressAllocationError`] for the same failure modes as
    /// [`ExpressAllocation::new`].
    pub fn new(runtime: ExpressRuntime<'a>, len: usize) -> Result<Self, ExpressAllocationError> {
        ExpressAllocation::zeroed(runtime, len).map(Self)
    }

    /// Return the allocation length.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.0.len()
    }

    /// Return whether the allocation length is zero.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// Borrow the initialized allocation bytes safely.
    #[must_use]
    pub fn as_slice(&self) -> &[u8] {
        // SAFETY: every byte was zero-initialized by `ExpressAllocation::zeroed` on construction.
        unsafe { self.0.as_slice() }
    }

    /// Borrow the initialized allocation bytes for mutation safely.
    #[must_use]
    pub fn as_mut_slice(&mut self) -> &mut [u8] {
        // SAFETY: every byte was zero-initialized by `ExpressAllocation::zeroed` on construction.
        unsafe { self.0.as_mut_slice() }
    }

    /// Unwrap the underlying [`ExpressAllocation`].
    pub fn into_inner(self) -> ExpressAllocation<'a> {
        self.0
    }
}

impl<'a> From<ZeroedExpressAllocation<'a>> for ExpressAllocation<'a> {
    fn from(value: ZeroedExpressAllocation<'a>) -> Self {
        value.0
    }
}

#[cfg(test)]
mod tests {
    use super::{ExpressAllocation, ExpressAllocationError};
    use crate::express::{
        EXPRESS_C_IF_VERSION, ExpressCallError, ExpressInterface, ExpressRuntime, ExpressSlot,
    };
    use core::mem::MaybeUninit;
    use core::num::NonZeroUsize;
    use core::ptr::NonNull;

    #[test]
    fn allocation_rejects_zero_and_isize_overflow_before_calling_malloc() {
        let words = [EXPRESS_C_IF_VERSION];
        let interface = ExpressInterface::from_words(&words).expect("valid version");
        // SAFETY: `interface` has a validated v1 header word.
        let runtime = unsafe { ExpressRuntime::from_interface(interface) };

        assert_eq!(
            ExpressAllocation::new(runtime, 0).unwrap_err(),
            ExpressAllocationError::ZeroSize
        );
        assert_eq!(
            ExpressAllocation::zeroed(runtime, 0).unwrap_err(),
            ExpressAllocationError::ZeroSize
        );
        assert_eq!(
            ExpressAllocation::new(runtime, (isize::MAX as usize) + 1).unwrap_err(),
            ExpressAllocationError::SizeOverflow
        );
        assert_eq!(
            ExpressAllocation::zeroed(runtime, usize::MAX).unwrap_err(),
            ExpressAllocationError::SizeOverflow
        );
        assert_eq!(
            ExpressAllocation::new(runtime, 16).unwrap_err(),
            ExpressAllocationError::Unavailable(ExpressCallError {
                slot: ExpressSlot::Malloc
            })
        );
    }

    #[test]
    fn allocation_initializes_through_uninit_and_write_slice_before_borrowing() {
        let words = [EXPRESS_C_IF_VERSION];
        let interface = ExpressInterface::from_words(&words).expect("valid version");
        // SAFETY: `interface` has a validated v1 header word; free slot is absent so Drop is a no-op.
        let runtime = unsafe { ExpressRuntime::from_interface(interface) };
        let mut backing = [MaybeUninit::<u8>::uninit(); 6];
        let pointer = NonNull::new(backing.as_mut_ptr().cast::<u8>()).expect("stack pointer");
        let mut allocation = ExpressAllocation {
            runtime,
            pointer,
            len: NonZeroUsize::new(backing.len()).expect("non-zero"),
        };

        assert_eq!(allocation.len(), 6);
        assert!(!allocation.is_empty());
        assert_eq!(allocation.write_slice(&[0; 7]), None);

        allocation.as_uninit_slice_mut().fill(MaybeUninit::new(0));
        // SAFETY: every byte was initialized above.
        assert_eq!(unsafe { allocation.as_slice() }, &[0; 6]);

        let written = allocation.write_slice(&[1, 2, 3]).expect("prefix fits");
        assert_eq!(written, &[1, 2, 3]);
        written[1] = 20;

        // SAFETY: every byte was initialized above.
        let full = unsafe { allocation.as_mut_slice() };
        full[5] = 99;
        // SAFETY: every byte remains initialized.
        assert_eq!(unsafe { allocation.as_slice() }, &[1, 20, 3, 0, 0, 99]);

        // `NonNull<u8>` + `NonZeroUsize` keep niche optimization intact.
        assert_eq!(
            core::mem::size_of::<Option<ExpressAllocation<'_>>>(),
            core::mem::size_of::<ExpressAllocation<'_>>()
        );

        let mut backing2 = [MaybeUninit::<u8>::new(0); 4];
        let pointer2 = NonNull::new(backing2.as_mut_ptr().cast::<u8>()).expect("stack pointer");
        let mut zeroed = super::ZeroedExpressAllocation(ExpressAllocation {
            runtime,
            pointer: pointer2,
            len: NonZeroUsize::new(backing2.len()).expect("non-zero"),
        });
        assert_eq!(zeroed.len(), 4);
        assert!(!zeroed.is_empty());
        assert_eq!(zeroed.as_slice(), &[0, 0, 0, 0]);
        zeroed.as_mut_slice()[2] = 7;
        assert_eq!(zeroed.as_slice(), &[0, 0, 7, 0]);
    }
}
