//! Validated descriptor and exclusive handle for Refloat's optional CCM recorder buffer.

#[cfg(any(target_arch = "arm", test, not(feature = "test-support")))]
use core::ptr::NonNull;
#[cfg(any(target_arch = "arm", test, not(feature = "test-support")))]
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering;

use super::FixedRecordStorage;

const DATA_RECORDER_MAGIC_BASE: u32 = 0xcafe_1000;
const DATA_RECORDER_REQUIRED_MAJOR: u8 = 1;
const DATA_RECORDER_REQUIRED_MINOR: u8 = 1;
const DATA_RECORDER_RAM_START: u32 = 0x1000_0000;
const DATA_RECORDER_RAM_END: u32 = 0x1000_f800;
const DATA_RECORDER_ALIGNMENT: u32 = 4;
#[cfg(target_arch = "arm")]
const DATA_RECORDER_DESCRIPTOR_ADDRESS: usize = 0x1000_fff4;

/// A validated recorder-buffer descriptor from Refloat's special VESC 6.05 firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareDataRecorderDescriptor {
    version: FirmwareDataRecorderVersion,
    start_address: u32,
    len: u32,
}

/// Recorder-firmware descriptor version.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct FirmwareDataRecorderVersion {
    major: u8,
    minor: u8,
}

impl FirmwareDataRecorderVersion {
    /// Return the compatibility-breaking major version.
    #[must_use]
    pub const fn major(self) -> u8 {
        self.major
    }

    /// Return the backwards-compatible minor version.
    #[must_use]
    pub const fn minor(self) -> u8 {
        self.minor
    }
}

impl FirmwareDataRecorderDescriptor {
    /// Validate the descriptor words stored immediately after the VESC interface.
    ///
    /// # Errors
    ///
    /// Returns the specific descriptor invariant that failed.
    pub fn try_from_words(
        [magic, start_address, len]: [u32; 3],
    ) -> Result<Self, FirmwareDataRecorderDescriptorError> {
        if magic & 0xffff_f000 != DATA_RECORDER_MAGIC_BASE {
            return Err(FirmwareDataRecorderDescriptorError::BadMagic);
        }
        let [magic_low, ..] = magic.to_le_bytes();
        let version = FirmwareDataRecorderVersion {
            major: magic_low >> 4,
            minor: magic_low & 0x0f,
        };
        if version.major != DATA_RECORDER_REQUIRED_MAJOR
            || version.minor < DATA_RECORDER_REQUIRED_MINOR
        {
            return Err(FirmwareDataRecorderDescriptorError::IncompatibleVersion);
        }
        if start_address % DATA_RECORDER_ALIGNMENT != 0 || len % DATA_RECORDER_ALIGNMENT != 0 {
            return Err(FirmwareDataRecorderDescriptorError::Misaligned);
        }
        if len < DATA_RECORDER_ALIGNMENT {
            return Err(FirmwareDataRecorderDescriptorError::Undersized);
        }
        let end = start_address
            .checked_add(len)
            .ok_or(FirmwareDataRecorderDescriptorError::AddressOverflow)?;
        if start_address < DATA_RECORDER_RAM_START || end > DATA_RECORDER_RAM_END {
            return Err(FirmwareDataRecorderDescriptorError::OutsideRecorderRam);
        }
        Ok(Self {
            version,
            start_address,
            len,
        })
    }

    /// Return the validated recorder descriptor version.
    #[must_use]
    pub const fn version(self) -> FirmwareDataRecorderVersion {
        self.version
    }

    /// Return the validated native start address.
    #[must_use]
    pub const fn start_address(self) -> u32 {
        self.start_address
    }

    /// Return the validated byte length.
    #[must_use]
    pub const fn len(self) -> u32 {
        self.len
    }

    /// Return whether the validated region is empty.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.len == 0
    }
}

/// Reason a recorder-firmware descriptor was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum FirmwareDataRecorderDescriptorError {
    /// The firmware magic did not identify Refloat's recorder build.
    BadMagic,
    /// The recorder descriptor major version differs or its minor version is too old.
    IncompatibleVersion,
    /// The buffer start or length did not preserve ARM word alignment.
    Misaligned,
    /// The buffer cannot hold even one aligned firmware word.
    Undersized,
    /// Adding the byte length overflowed the 32-bit firmware address.
    AddressOverflow,
    /// The buffer was not wholly inside the recorder firmware's reserved CCM region.
    OutsideRecorderRam,
}

impl core::fmt::Display for FirmwareDataRecorderDescriptorError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str(match self {
            Self::BadMagic => "bad recorder firmware magic",
            Self::IncompatibleVersion => "incompatible recorder firmware version",
            Self::Misaligned => "misaligned recorder buffer",
            Self::Undersized => "undersized recorder buffer",
            Self::AddressOverflow => "recorder buffer address overflow",
            Self::OutsideRecorderRam => "recorder buffer outside reserved CCM RAM",
        })
    }
}

impl core::error::Error for FirmwareDataRecorderDescriptorError {}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
const DEFAULT_HOST_DATA_RECORDER_LEN: usize = 32_768;

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
static HOST_DATA_RECORDER_LEN: core::sync::atomic::AtomicUsize =
    core::sync::atomic::AtomicUsize::new(DEFAULT_HOST_DATA_RECORDER_LEN);

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn reset_host_buffer() {
    HOST_DATA_RECORDER_LEN.store(DEFAULT_HOST_DATA_RECORDER_LEN, Ordering::Release);
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn set_host_buffer_len(len: Option<usize>) {
    HOST_DATA_RECORDER_LEN.store(len.unwrap_or(0), Ordering::Release);
}

#[cfg(test)]
static DATA_RECORDER_BUFFER_CLAIMED: AtomicBool = AtomicBool::new(false);

/// Exclusive package handle to a validated recorder-firmware RAM region.
#[must_use = "dropping FirmwareDataRecorderBuffer releases exclusive access to the recorder region"]
pub struct FirmwareDataRecorderBuffer {
    #[cfg(not(all(not(target_arch = "arm"), any(test, feature = "test-support"))))]
    address: NonNull<u8>,
    #[cfg(not(all(not(target_arch = "arm"), any(test, feature = "test-support"))))]
    len: usize,
    #[cfg(not(all(not(target_arch = "arm"), any(test, feature = "test-support"))))]
    claimed: &'static AtomicBool,
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    storage: HostRecorderBufferStorage,
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
enum HostRecorderBufferStorage {
    Owned(crate::rust_alloc::boxed::Box<[u8]>),
    #[cfg(test)]
    Raw {
        address: NonNull<u8>,
        len: usize,
        claimed: &'static AtomicBool,
    },
}

impl Drop for FirmwareDataRecorderBuffer {
    fn drop(&mut self) {
        #[cfg(not(all(not(target_arch = "arm"), any(test, feature = "test-support"))))]
        self.claimed.store(false, Ordering::Release);
        #[cfg(all(not(target_arch = "arm"), test))]
        if let HostRecorderBufferStorage::Raw { claimed, .. } = &self.storage {
            claimed.store(false, Ordering::Release);
        }
    }
}

impl core::fmt::Debug for FirmwareDataRecorderBuffer {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter
            .debug_struct("FirmwareDataRecorderBuffer")
            .field("len", &self.len())
            .finish_non_exhaustive()
    }
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
impl PartialEq for FirmwareDataRecorderBuffer {
    fn eq(&self, other: &Self) -> bool {
        let len = self.len();
        if len != other.len() {
            return false;
        }
        let mut a = [0_u8; 64];
        let mut b = [0_u8; 64];
        let mut offset = 0;
        while offset < len {
            let chunk = (len - offset).min(a.len());
            let (Some(a_chunk), Some(b_chunk)) = (a.get_mut(..chunk), b.get_mut(..chunk)) else {
                return false;
            };
            if !self.read(offset, a_chunk) || !other.read(offset, b_chunk) || a_chunk != b_chunk {
                return false;
            }
            offset += chunk;
        }
        true
    }
}

// SAFETY: the special recorder firmware dedicates this static CCM region to
// one recorder package, and host test buffers own their allocation exclusively.
// Moving its unique handle between package threads does not introduce aliasing.
unsafe impl Send for FirmwareDataRecorderBuffer {}

impl FirmwareDataRecorderBuffer {
    /// Construct a host-backed data-recorder buffer with `len` zeroed bytes for tests.
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub fn for_test(len: usize) -> Self {
        Self {
            storage: HostRecorderBufferStorage::Owned(
                crate::rust_alloc::vec![0_u8; len].into_boxed_slice(),
            ),
        }
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn discover_host() -> Option<Self> {
        let len = HOST_DATA_RECORDER_LEN.load(Ordering::Acquire);
        (len > 0).then(|| Self::for_test(len))
    }

    /// Build a handle from a validated descriptor and its live native address.
    ///
    /// # Safety
    ///
    /// `address` must remain readable and writable for `descriptor.len()`
    /// bytes for the handle's lifetime, and no other code may access that
    /// region concurrently.
    #[cfg(any(test, target_arch = "arm"))]
    unsafe fn from_descriptor_and_address(
        descriptor: FirmwareDataRecorderDescriptor,
        address: *mut u8,
        claimed: &'static AtomicBool,
    ) -> Option<Self> {
        let address = NonNull::new(address)?;
        let len = usize::try_from(descriptor.len()).ok()?;
        claimed
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .ok()?;
        #[cfg(target_arch = "arm")]
        {
            Some(Self {
                address,
                len,
                claimed,
            })
        }
        #[cfg(not(target_arch = "arm"))]
        {
            Some(Self {
                storage: HostRecorderBufferStorage::Raw {
                    address,
                    len,
                    claimed,
                },
            })
        }
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn discover(claimed: &'static AtomicBool) -> Option<Self> {
        let words = core::array::from_fn(|index| {
            // SAFETY: native ARM VESC packages use the fixed F407 VESC_IF
            // region. The special firmware places three aligned words at
            // `0x1000fff4`; standard F40x firmware leaves that mapped trailer
            // unused, so its non-magic contents fail closed.
            unsafe {
                core::ptr::without_provenance::<u32>(DATA_RECORDER_DESCRIPTOR_ADDRESS)
                    .add(index)
                    .read_volatile()
            }
        });
        let descriptor = FirmwareDataRecorderDescriptor::try_from_words(words).ok()?;
        let address = core::ptr::without_provenance_mut::<u8>(
            usize::try_from(descriptor.start_address()).ok()?,
        );
        // SAFETY: descriptor validation proves a non-null, aligned range wholly
        // inside the special firmware's reserved CCM region. `claimed` ensures
        // at most one live handle exists at a time.
        unsafe { Self::from_descriptor_and_address(descriptor, address, claimed) }
    }

    /// Return the firmware-reserved byte length.
    #[must_use]
    pub fn len(&self) -> usize {
        #[cfg(not(all(not(target_arch = "arm"), any(test, feature = "test-support"))))]
        {
            self.len
        }
        #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
        match &self.storage {
            HostRecorderBufferStorage::Owned(bytes) => bytes.len(),
            #[cfg(test)]
            HostRecorderBufferStorage::Raw { len, .. } => *len,
        }
    }

    /// Return whether the reserved region is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Copy bytes into the reserved region when the complete range is valid.
    #[must_use]
    pub fn write(&mut self, offset: usize, bytes: &[u8]) -> bool {
        let Some(end) = offset.checked_add(bytes.len()) else {
            return false;
        };
        #[cfg(not(all(not(target_arch = "arm"), any(test, feature = "test-support"))))]
        {
            if end > self.len {
                return false;
            }
            // SAFETY: construction establishes exclusive access to `self.len`
            // bytes, and the checked range is wholly inside that region.
            unsafe {
                core::ptr::copy_nonoverlapping(
                    bytes.as_ptr(),
                    self.address.as_ptr().add(offset),
                    bytes.len(),
                );
            }
            true
        }
        #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
        match &mut self.storage {
            HostRecorderBufferStorage::Owned(storage) => {
                let Some(dest) = storage.get_mut(offset..end) else {
                    return false;
                };
                dest.copy_from_slice(bytes);
                true
            }
            #[cfg(test)]
            HostRecorderBufferStorage::Raw { address, len, .. } => {
                if end > *len {
                    return false;
                }
                // SAFETY: construction establishes exclusive access to `*len`
                // bytes, and the checked range is wholly inside that region.
                unsafe {
                    core::ptr::copy_nonoverlapping(
                        bytes.as_ptr(),
                        address.as_ptr().add(offset),
                        bytes.len(),
                    );
                }
                true
            }
        }
    }

    /// Copy bytes from the reserved region when the complete range is valid.
    #[must_use]
    pub fn read(&self, offset: usize, bytes: &mut [u8]) -> bool {
        let Some(end) = offset.checked_add(bytes.len()) else {
            return false;
        };
        #[cfg(not(all(not(target_arch = "arm"), any(test, feature = "test-support"))))]
        {
            if end > self.len {
                return false;
            }
            // SAFETY: construction establishes readable access to `self.len`
            // bytes, and the checked range is wholly inside that region.
            unsafe {
                core::ptr::copy_nonoverlapping(
                    self.address.as_ptr().add(offset),
                    bytes.as_mut_ptr(),
                    bytes.len(),
                );
            }
            true
        }
        #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
        match &self.storage {
            HostRecorderBufferStorage::Owned(storage) => {
                let Some(src) = storage.get(offset..end) else {
                    return false;
                };
                bytes.copy_from_slice(src);
                true
            }
            #[cfg(test)]
            HostRecorderBufferStorage::Raw { address, len, .. } => {
                if end > *len {
                    return false;
                }
                // SAFETY: construction establishes readable access to `*len`
                // bytes, and the checked range is wholly inside that region.
                unsafe {
                    core::ptr::copy_nonoverlapping(
                        address.as_ptr().add(offset),
                        bytes.as_mut_ptr(),
                        bytes.len(),
                    );
                }
                true
            }
        }
    }
}

impl FixedRecordStorage for FirmwareDataRecorderBuffer {
    fn len(&self) -> usize {
        Self::len(self)
    }

    fn write(&mut self, offset: usize, bytes: &[u8]) -> bool {
        Self::write(self, offset, bytes)
    }

    fn read(&self, offset: usize, bytes: &mut [u8]) -> bool {
        Self::read(self, offset, bytes)
    }
}

#[cfg(test)]
mod tests {
    use core::num::NonZeroU16;

    use super::*;
    use crate::data_recorder::{DataRecorder, DataRecorderFlags};

    #[test]
    fn recorder_buffer_reads_and_writes_only_checked_ranges() {
        let mut storage = [0_u8; 32];
        let descriptor =
            FirmwareDataRecorderDescriptor::try_from_words([0xcafe_1111, 0x1000_0000, 32])
                .expect("test descriptor");
        // SAFETY: `storage` remains alive and exclusively borrowed for the
        // handle's complete use below.
        let mut buffer = unsafe {
            FirmwareDataRecorderBuffer::from_descriptor_and_address(
                descriptor,
                storage.as_mut_ptr(),
                &DATA_RECORDER_BUFFER_CLAIMED,
            )
        }
        .expect("unique recorder buffer claim");

        assert!(buffer.write(4, &[1, 2, 3, 4]));
        let mut copied = [0; 4];
        assert!(buffer.read(4, &mut copied));
        assert_eq!(copied, [1, 2, 3, 4]);
        assert!(!buffer.write(31, &[5, 6]));
        assert!(!buffer.read(usize::MAX, &mut copied));
        assert_eq!(&storage[4..8], &[1, 2, 3, 4]);
    }

    #[test]
    fn recorder_buffer_rejects_null_and_aliasing_claims_until_dropped() {
        static TEST_CLAIM: AtomicBool = AtomicBool::new(false);
        let mut storage = [0_u8; 16];
        let descriptor =
            FirmwareDataRecorderDescriptor::try_from_words([0xcafe_1111, 0x1000_0000, 16])
                .expect("test descriptor");

        assert!(
            // SAFETY: null pointer is explicitly rejected before dereferencing.
            unsafe {
                FirmwareDataRecorderBuffer::from_descriptor_and_address(
                    descriptor,
                    core::ptr::null_mut(),
                    &TEST_CLAIM,
                )
            }
            .is_none()
        );

        // SAFETY: `storage` is an exclusively owned 16-byte buffer matching `descriptor`.
        let first = unsafe {
            FirmwareDataRecorderBuffer::from_descriptor_and_address(
                descriptor,
                storage.as_mut_ptr(),
                &TEST_CLAIM,
            )
        }
        .expect("first recorder claim");
        assert!(
            // SAFETY: `TEST_CLAIM` is already held by `first`, so this returns `None` without aliasing.
            unsafe {
                FirmwareDataRecorderBuffer::from_descriptor_and_address(
                    descriptor,
                    storage.as_mut_ptr(),
                    &TEST_CLAIM,
                )
            }
            .is_none()
        );

        drop(first);
        // SAFETY: `first` was dropped, releasing `TEST_CLAIM`, and `storage` remains live.
        let second = unsafe {
            FirmwareDataRecorderBuffer::from_descriptor_and_address(
                descriptor,
                storage.as_mut_ptr(),
                &TEST_CLAIM,
            )
        };
        assert!(second.is_some());
    }

    #[test]
    fn host_data_recorder_buffer_discovery_respects_size_overrides_and_reset() {
        reset_host_buffer();
        let default_buf = FirmwareDataRecorderBuffer::discover_host().expect("default host buffer");
        assert_eq!(default_buf.len(), 32_768);
        let mut first = [0xff; 4];
        assert!(default_buf.read(0, &mut first));
        assert_eq!(first, [0; 4]);

        set_host_buffer_len(Some(64));
        let mut sized = FirmwareDataRecorderBuffer::discover_host().expect("resized host buffer");
        assert_eq!(sized.len(), 64);
        assert!(sized.write(0, &[1, 2, 3, 4]));
        assert!(sized.read(0, &mut first));
        assert_eq!(first, [1, 2, 3, 4]);

        set_host_buffer_len(None);
        assert!(FirmwareDataRecorderBuffer::discover_host().is_none());

        reset_host_buffer();
        assert_eq!(
            FirmwareDataRecorderBuffer::discover_host()
                .expect("reset host buffer")
                .len(),
            32_768
        );
    }

    #[test]
    fn take_storage_and_swap_storage_transfer_buffer_ownership_cleanly() {
        let buf = FirmwareDataRecorderBuffer::for_test(216);
        let mut rec_a = DataRecorder::<Option<FirmwareDataRecorderBuffer>, 31>::new(
            Some(buf),
            NonZeroU16::new(620).unwrap(),
        );
        rec_a.start();
        assert!(rec_a.flags().contains(DataRecorderFlags::RECORDING));
        assert!(
            rec_a.sample(
                [0, 0, 0, 1]
                    .into_iter()
                    .chain([7; 27])
                    .collect::<std::vec::Vec<_>>()
                    .try_into()
                    .unwrap()
            )
        );

        let moved = rec_a.take_storage();
        assert!(moved.is_some());
        assert!(!rec_a.has_capability());
        assert!(!rec_a.flags().contains(DataRecorderFlags::RECORDING));
        assert!(rec_a.records().is_empty());

        let mut rec_b = DataRecorder::<Option<FirmwareDataRecorderBuffer>, 54>::new(
            None,
            NonZeroU16::new(500).unwrap(),
        );
        let prev_b = rec_b.swap_storage(moved);
        assert!(prev_b.is_none());
        assert!(rec_b.has_capability());
        assert_eq!(rec_b.records().capacity(), 4);

        rec_b.start();
        let raw = [0x2a_u8; 54];
        assert!(rec_b.sample_raw(raw));
        assert_eq!(rec_b.records().get(0), Some(raw));

        let returned = rec_b.swap_storage(None);
        assert!(returned.is_some());
        assert!(!rec_b.has_capability());
        assert!(!rec_b.flags().contains(DataRecorderFlags::RECORDING));
        assert!(rec_b.records().is_empty());
    }
}
