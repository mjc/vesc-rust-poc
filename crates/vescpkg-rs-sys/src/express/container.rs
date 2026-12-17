//! Checked views over the VESC Express relocatable native-library container.
//!
//! The container is the ESP32-S3 path described by the pinned Express loader
//! (`main/lispif_c_lib.c`): a big-endian magic followed by little-endian
//! metadata, relocation entries, code, and data. This parser does not allocate
//! or apply relocations; it gives a future target builder/loader a bounded,
//! source-shaped view of the bytes.

use super::types::EXPRESS_NATIVE_LIB_RELOC_MAGIC;

const HEADER_LEN: usize = 24;
const MAX_REGION_BYTES: u32 = 0x40000;

/// Error returned when an Express relocatable native container is malformed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExpressNativeContainerError {
    /// The container ended before the requested number of bytes.
    Truncated,
    /// The leading magic does not identify an Express relocatable container.
    InvalidMagic {
        /// The decoded big-endian magic.
        found: u32,
    },
    /// The container metadata version is not supported by the pinned loader.
    UnsupportedVersion {
        /// The decoded little-endian container version.
        found: u32,
    },
    /// The code region is outside the loader's bounded, word-aligned range.
    InvalidCodeSize {
        /// The rejected code-region size in bytes.
        found: u32,
    },
    /// The data region is outside the loader's bounded, word-aligned range.
    InvalidDataSize {
        /// The rejected data-region size in bytes.
        found: u32,
    },
    /// The entry point is not a word-aligned offset inside the code region.
    InvalidEntryOffset {
        /// The rejected code-relative entry offset.
        found: u32,
    },
    /// The relocation count exceeds the maximum number of words in both regions.
    InvalidRelocationCount {
        /// The rejected relocation count.
        found: u32,
    },
    /// A relocation points outside the region it patches.
    InvalidRelocation {
        /// The relocation index in the table.
        index: u32,
        /// The rejected region-relative patch offset.
        offset: u32,
    },
}

impl core::fmt::Display for ExpressNativeContainerError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Truncated => formatter.write_str("Express relocatable container is truncated"),
            Self::InvalidMagic { found } => write!(
                formatter,
                "invalid Express relocatable container magic: {found:#010x}"
            ),
            Self::UnsupportedVersion { found } => {
                write!(
                    formatter,
                    "unsupported Express relocatable container version: {found}"
                )
            }
            Self::InvalidCodeSize { found } => {
                write!(formatter, "invalid Express container code size: {found}")
            }
            Self::InvalidDataSize { found } => {
                write!(formatter, "invalid Express container data size: {found}")
            }
            Self::InvalidEntryOffset { found } => {
                write!(formatter, "invalid Express container entry offset: {found}")
            }
            Self::InvalidRelocationCount { found } => {
                write!(
                    formatter,
                    "invalid Express container relocation count: {found}"
                )
            }
            Self::InvalidRelocation { index, offset } => write!(
                formatter,
                "invalid Express container relocation at index {index} with offset {offset}"
            ),
        }
    }
}

impl core::error::Error for ExpressNativeContainerError {}

/// A borrowed, structurally validated Express relocatable native container.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExpressNativeContainer<'a> {
    bytes: &'a [u8],
    version: u32,
    code_size: usize,
    data_size: usize,
    entry_offset: usize,
    reloc_count: usize,
}

impl<'a> ExpressNativeContainer<'a> {
    /// Parse the pinned version-2 relocatable container format.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressNativeContainerError`] if the header, section sizes,
    /// entry offset, relocation table, or container length fails validation.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, ExpressNativeContainerError> {
        if bytes.len() < HEADER_LEN {
            return Err(ExpressNativeContainerError::Truncated);
        }

        let magic = read_be_u32(bytes, 0).ok_or(ExpressNativeContainerError::Truncated)?;
        if magic != EXPRESS_NATIVE_LIB_RELOC_MAGIC {
            return Err(ExpressNativeContainerError::InvalidMagic { found: magic });
        }

        let version = read_le_u32(bytes, 4).ok_or(ExpressNativeContainerError::Truncated)?;
        if version != 2 {
            return Err(ExpressNativeContainerError::UnsupportedVersion { found: version });
        }

        let code_size_u32 = read_le_u32(bytes, 8).ok_or(ExpressNativeContainerError::Truncated)?;
        if !(4..=MAX_REGION_BYTES).contains(&code_size_u32) || code_size_u32 & 3 != 0 {
            return Err(ExpressNativeContainerError::InvalidCodeSize {
                found: code_size_u32,
            });
        }

        let data_size_u32 = read_le_u32(bytes, 12).ok_or(ExpressNativeContainerError::Truncated)?;
        if !(8..=MAX_REGION_BYTES).contains(&data_size_u32) || data_size_u32 & 3 != 0 {
            return Err(ExpressNativeContainerError::InvalidDataSize {
                found: data_size_u32,
            });
        }

        let entry_offset_u32 =
            read_le_u32(bytes, 16).ok_or(ExpressNativeContainerError::Truncated)?;
        if entry_offset_u32 >= code_size_u32 || entry_offset_u32 & 3 != 0 {
            return Err(ExpressNativeContainerError::InvalidEntryOffset {
                found: entry_offset_u32,
            });
        }

        let reloc_count_u32 =
            read_le_u32(bytes, 20).ok_or(ExpressNativeContainerError::Truncated)?;
        let max_relocs = code_size_u32.saturating_add(data_size_u32) / 4;
        if reloc_count_u32 > max_relocs {
            return Err(ExpressNativeContainerError::InvalidRelocationCount {
                found: reloc_count_u32,
            });
        }

        let code_size = usize::try_from(code_size_u32).map_err(|_| {
            ExpressNativeContainerError::InvalidCodeSize {
                found: code_size_u32,
            }
        })?;
        let data_size = usize::try_from(data_size_u32).map_err(|_| {
            ExpressNativeContainerError::InvalidDataSize {
                found: data_size_u32,
            }
        })?;
        let entry_offset = usize::try_from(entry_offset_u32).map_err(|_| {
            ExpressNativeContainerError::InvalidEntryOffset {
                found: entry_offset_u32,
            }
        })?;
        let reloc_count = usize::try_from(reloc_count_u32).map_err(|_| {
            ExpressNativeContainerError::InvalidRelocationCount {
                found: reloc_count_u32,
            }
        })?;
        let reloc_bytes = reloc_count.checked_mul(4).ok_or(
            ExpressNativeContainerError::InvalidRelocationCount {
                found: reloc_count_u32,
            },
        )?;
        let code_start = HEADER_LEN
            .checked_add(reloc_bytes)
            .ok_or(ExpressNativeContainerError::Truncated)?;
        let data_start = code_start
            .checked_add(code_size)
            .ok_or(ExpressNativeContainerError::Truncated)?;
        let end = data_start
            .checked_add(data_size)
            .ok_or(ExpressNativeContainerError::Truncated)?;
        if bytes.len() < end {
            return Err(ExpressNativeContainerError::Truncated);
        }

        let container = Self {
            bytes,
            version,
            code_size,
            data_size,
            entry_offset,
            reloc_count,
        };
        container.validate_relocations()?;
        Ok(container)
    }

    fn validate_relocations(self) -> Result<(), ExpressNativeContainerError> {
        for (index, relocation) in self.relocations().enumerate() {
            let region_size = if relocation.patches_data() {
                self.data_size
            } else {
                self.code_size
            };
            let offset = relocation.offset();
            let reloc_end = usize::try_from(offset)
                .ok()
                .and_then(|value| value.checked_add(4));
            if offset & 3 != 0 || reloc_end.is_none_or(|end_offset| end_offset > region_size) {
                return Err(ExpressNativeContainerError::InvalidRelocation {
                    index: u32::try_from(index).unwrap_or(u32::MAX),
                    offset,
                });
            }
        }
        Ok(())
    }

    /// Return the version of the container format.
    #[must_use]
    pub const fn version(self) -> u32 {
        self.version
    }

    /// Return the code region size in bytes.
    #[must_use]
    pub const fn code_size(self) -> usize {
        self.code_size
    }

    /// Return the data region size in bytes.
    #[must_use]
    pub const fn data_size(self) -> usize {
        self.data_size
    }

    /// Return the word-aligned entry offset within the code region.
    #[must_use]
    pub const fn entry_offset(self) -> usize {
        self.entry_offset
    }

    /// Return the number of relocation entries.
    #[must_use]
    pub const fn relocation_count(self) -> usize {
        self.reloc_count
    }

    /// Return the validated byte length of the encoded container.
    #[must_use]
    pub const fn encoded_len(self) -> usize {
        HEADER_LEN
            .saturating_add(self.reloc_count.saturating_mul(4))
            .saturating_add(self.code_size)
            .saturating_add(self.data_size)
    }

    /// Borrow the code bytes following the relocation table.
    #[must_use]
    pub fn code(self) -> &'a [u8] {
        let start = HEADER_LEN.saturating_add(self.reloc_count.saturating_mul(4));
        let end = start.saturating_add(self.code_size);
        self.bytes.get(start..end).unwrap_or(&[])
    }

    /// Borrow the data bytes following the code region.
    #[must_use]
    pub fn data(self) -> &'a [u8] {
        let start = HEADER_LEN
            .saturating_add(self.reloc_count.saturating_mul(4))
            .saturating_add(self.code_size);
        let end = start.saturating_add(self.data_size);
        self.bytes.get(start..end).unwrap_or(&[])
    }

    /// Return one validated relocation entry.
    #[must_use]
    pub fn relocation(self, index: usize) -> Option<ExpressRelocation> {
        if index >= self.reloc_count {
            return None;
        }
        let offset = HEADER_LEN.checked_add(index.checked_mul(4)?)?;
        read_le_u32(self.bytes, offset).map(ExpressRelocation::from_raw)
    }

    /// Iterate over the validated relocation entries in source order.
    #[must_use]
    pub fn relocations(self) -> ExpressRelocationIter<'a> {
        ExpressRelocationIter {
            container: self,
            next: 0,
        }
    }
}

/// Iterator over a validated Express relocation table.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExpressRelocationIter<'a> {
    container: ExpressNativeContainer<'a>,
    next: usize,
}

impl ExpressRelocationIter<'_> {
    const fn remaining(&self) -> usize {
        self.container.relocation_count().saturating_sub(self.next)
    }
}

impl Iterator for ExpressRelocationIter<'_> {
    type Item = ExpressRelocation;

    fn next(&mut self) -> Option<Self::Item> {
        let relocation = self.container.relocation(self.next)?;
        self.next = self.next.saturating_add(1);
        Some(relocation)
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let remaining = self.remaining();
        (remaining, Some(remaining))
    }
}

impl ExactSizeIterator for ExpressRelocationIter<'_> {
    fn len(&self) -> usize {
        self.remaining()
    }
}

impl core::iter::FusedIterator for ExpressRelocationIter<'_> {}

/// A single Express relocation entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExpressRelocation(u32);

impl ExpressRelocation {
    const fn from_raw(raw: u32) -> Self {
        Self(raw)
    }

    /// Return whether the patched word lives in the data region.
    #[must_use]
    pub const fn patches_data(self) -> bool {
        self.0 & 0x4000_0000 != 0
    }

    /// Return whether the word stores a code-region target.
    #[must_use]
    pub const fn targets_code(self) -> bool {
        self.0 & 0x8000_0000 != 0
    }

    /// Return the region-relative word offset.
    #[must_use]
    pub const fn offset(self) -> u32 {
        self.0 & 0x3fff_ffff
    }
}

fn read_be_u32(bytes: &[u8], offset: usize) -> Option<u32> {
    let (array, _) = bytes.get(offset..)?.split_first_chunk::<4>()?;
    Some(u32::from_be_bytes(*array))
}

fn read_le_u32(bytes: &[u8], offset: usize) -> Option<u32> {
    let (array, _) = bytes.get(offset..)?.split_first_chunk::<4>()?;
    Some(u32::from_le_bytes(*array))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_container(relocations: &[u32]) -> std::vec::Vec<u8> {
        let mut bytes = std::vec::Vec::new();
        bytes.extend_from_slice(&EXPRESS_NATIVE_LIB_RELOC_MAGIC.to_be_bytes());
        bytes.extend_from_slice(&2_u32.to_le_bytes());
        bytes.extend_from_slice(&8_u32.to_le_bytes());
        bytes.extend_from_slice(&8_u32.to_le_bytes());
        bytes.extend_from_slice(&0_u32.to_le_bytes());
        bytes.extend_from_slice(&u32::try_from(relocations.len()).unwrap().to_le_bytes());
        for reloc in relocations {
            bytes.extend_from_slice(&reloc.to_le_bytes());
        }
        bytes.extend_from_slice(&[0_u8; 16]);
        bytes
    }

    #[test]
    fn relocation_iter_size_hint_matches_exact_size_contract() {
        let empty_bytes = sample_container(&[]);
        let empty = ExpressNativeContainer::parse(&empty_bytes).unwrap();
        let mut empty_iter = empty.relocations();
        assert_eq!(empty_iter.size_hint(), (0, Some(0)));
        assert_eq!(empty_iter.len(), 0);
        assert_eq!(empty_iter.clone().step_by(1).len(), 0);
        assert_eq!(empty_iter.next(), None);
        assert_eq!(empty_iter.size_hint(), (0, Some(0)));

        let bytes = sample_container(&[0x0000_0000, 0x4000_0004]);
        let container = ExpressNativeContainer::parse(&bytes).unwrap();
        let mut iter = container.relocations();

        assert_eq!(iter.size_hint(), (2, Some(2)));
        assert_eq!(iter.len(), 2);
        assert_eq!(iter.clone().step_by(1).len(), 2);

        let first = iter.next().unwrap();
        assert_eq!(first.offset(), 0);
        assert!(!first.patches_data());
        assert_eq!(iter.size_hint(), (1, Some(1)));
        assert_eq!(iter.len(), 1);
        assert_eq!(iter.clone().step_by(1).len(), 1);

        let second = iter.next().unwrap();
        assert_eq!(second.offset(), 4);
        assert!(second.patches_data());
        assert_eq!(iter.size_hint(), (0, Some(0)));
        assert_eq!(iter.len(), 0);
        assert_eq!(iter.clone().step_by(1).len(), 0);

        assert_eq!(iter.next(), None);
        assert_eq!(iter.size_hint(), (0, Some(0)));
        assert_eq!(iter.len(), 0);
        assert_eq!(iter.step_by(1).len(), 0);
    }

    #[test]
    fn parse_rejects_unaligned_relocation_offsets() {
        for bad_reloc in [1_u32, 2, 3, 0x4000_0001, 0x4000_0002, 0x8000_0003] {
            let bytes = sample_container(&[bad_reloc]);
            assert_eq!(
                ExpressNativeContainer::parse(&bytes),
                Err(ExpressNativeContainerError::InvalidRelocation {
                    index: 0,
                    offset: bad_reloc & 0x3fff_ffff,
                })
            );
        }
    }
}
