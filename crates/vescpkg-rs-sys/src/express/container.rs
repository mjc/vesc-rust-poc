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
        for (index, relocation) in container.relocations().enumerate() {
            let region_size = if relocation.patches_data() {
                data_size
            } else {
                code_size
            };
            let reloc_end = usize::try_from(relocation.offset())
                .ok()
                .and_then(|offset| offset.checked_add(4));
            if reloc_end.is_none_or(|end_offset| end_offset > region_size) {
                return Err(ExpressNativeContainerError::InvalidRelocation {
                    index: u32::try_from(index).unwrap_or(u32::MAX),
                    offset: relocation.offset(),
                });
            }
        }
        Ok(container)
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

impl Iterator for ExpressRelocationIter<'_> {
    type Item = ExpressRelocation;

    fn next(&mut self) -> Option<Self::Item> {
        let relocation = self.container.relocation(self.next)?;
        self.next = self.next.saturating_add(1);
        Some(relocation)
    }
}

impl ExactSizeIterator for ExpressRelocationIter<'_> {
    fn len(&self) -> usize {
        self.container.relocation_count().saturating_sub(self.next)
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
