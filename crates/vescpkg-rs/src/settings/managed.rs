//! Versioned two-slot storage for package-owned application data.
#![allow(
    clippy::indexing_slicing,
    reason = "record fields use fixed offsets in stack arrays bounded by the header layout"
)]

use super::{ConfigError, Settings, VescConfig};
use crate::{NvmError, NvmOffset, NvmRegion};

const HEADER_LEN: usize = 20;
const MAGIC: [u8; 4] = *b"VSMG";
const COMMITTED: u32 = 0xA65C_39D2;

/// Errors from managed package storage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ManagedStorageError {
    /// Region capacity or payload size does not match this record type.
    InvalidLength,
    /// Neither slot contains a valid committed record.
    NoValidRecord,
    /// The requested record version has no migration path.
    UnsupportedVersion(u16),
    /// A migrated settings payload failed schema validation.
    InvalidSettings(ConfigError),
    /// Firmware NVM rejected an operation.
    Nvm(NvmError),
}

impl core::fmt::Display for ManagedStorageError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidLength => f.write_str("managed storage has an invalid length"),
            Self::NoValidRecord => f.write_str("managed storage has no valid record"),
            Self::UnsupportedVersion(version) => {
                write!(f, "unsupported managed storage version {version}")
            }
            Self::InvalidSettings(error) => write!(f, "stored settings are invalid: {error}"),
            Self::Nvm(error) => write!(f, "managed storage NVM operation failed: {error}"),
        }
    }
}
impl core::error::Error for ManagedStorageError {}

/// Explicit authorization to perform a pending NVM write.
#[derive(Debug)]
pub struct FlushPermission(private::Seal);
mod private {
    #[derive(Debug)]
    pub struct Seal;
}
impl FlushPermission {
    /// Grant permission for one explicit flush operation.
    #[must_use]
    pub const fn explicit() -> Self {
        Self(private::Seal)
    }
}

/// Pending fixed-capacity data with two-slot, last-good NVM persistence.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ManagedStorage<const MAX: usize> {
    version: u16,
    sequence: u32,
    active_slot: Option<u8>,
    payload: [u8; MAX],
    len: usize,
    dirty: bool,
}

impl<const MAX: usize> ManagedStorage<MAX> {
    /// Exact NVM size for two records with `MAX` payload bytes each.
    pub const STORAGE_LEN: usize = 2 * (HEADER_LEN + MAX);

    /// Create an empty pending record at the current schema version.
    #[must_use]
    pub const fn new(version: u16) -> Self {
        Self {
            version,
            sequence: 0,
            active_slot: None,
            payload: [0; MAX],
            len: 0,
            dirty: false,
        }
    }

    /// Return the active schema version.
    #[must_use]
    pub const fn version(&self) -> u16 {
        self.version
    }

    /// Return the current payload.
    #[must_use]
    pub fn data(&self) -> &[u8] {
        &self.payload[..self.len]
    }

    /// Return whether the record has changes waiting for explicit flush.
    #[must_use]
    pub const fn is_dirty(&self) -> bool {
        self.dirty
    }

    /// Replace pending payload. Identical data is deduplicated.
    ///
    /// # Errors
    /// Returns [`ManagedStorageError::InvalidLength`] if the payload exceeds
    /// this record's capacity or its wire length field.
    pub fn set(&mut self, version: u16, data: &[u8]) -> Result<bool, ManagedStorageError> {
        if u16::try_from(MAX).is_err() || data.len() > MAX {
            return Err(ManagedStorageError::InvalidLength);
        }
        if self.version == version && self.data() == data {
            return Ok(false);
        }
        self.payload.fill(0);
        self.payload[..data.len()].copy_from_slice(data);
        self.len = data.len();
        self.version = version;
        self.dirty = true;
        Ok(true)
    }

    /// Queue a validated application settings image for a future flush.
    ///
    /// # Errors
    /// Returns [`ManagedStorageError::InvalidLength`] when the encoded image
    /// exceeds this record's capacity.
    pub fn set_settings<C: VescConfig>(
        &mut self,
        version: u16,
        settings: &Settings<C>,
    ) -> Result<bool, ManagedStorageError> {
        self.set(version, settings.as_bytes())
    }

    /// Load the newest valid slot, then migrate it to `target_version` when needed.
    /// The migration closure writes a new payload into the provided fixed buffer
    /// and returns its length. Migration remains pending until explicitly flushed.
    ///
    /// # Errors
    /// Returns an error if the region is invalid, no committed record exists,
    /// migration is unavailable, or NVM rejects a read.
    pub fn load_with_migration(
        &mut self,
        region: NvmRegion<'_>,
        target_version: u16,
        mut migrate: impl FnMut(u16, &[u8], &mut [u8]) -> Option<usize>,
    ) -> Result<(), ManagedStorageError> {
        Self::check_region(region)?;
        let mut first_header = [0; HEADER_LEN];
        let mut second_header = [0; HEADER_LEN];
        let mut first_payload = [0; MAX];
        let mut second_payload = [0; MAX];
        region
            .read(offset(0)?, &mut first_header)
            .map_err(ManagedStorageError::Nvm)?;
        region
            .read(offset(HEADER_LEN)?, &mut first_payload)
            .map_err(ManagedStorageError::Nvm)?;
        let second_base = HEADER_LEN + MAX;
        region
            .read(offset(second_base)?, &mut second_header)
            .map_err(ManagedStorageError::Nvm)?;
        region
            .read(offset(second_base + HEADER_LEN)?, &mut second_payload)
            .map_err(ManagedStorageError::Nvm)?;
        let a = decode::<MAX>(&first_header, &first_payload);
        let b = decode::<MAX>(&second_header, &second_payload);
        let (slot, record) = match (a, b) {
            (None, None) => return Err(ManagedStorageError::NoValidRecord),
            (Some(record), None) => (0, record),
            (None, Some(record)) => (1, record),
            (Some(a), Some(b)) if newer(b.sequence, a.sequence) => (1, b),
            (Some(a), Some(_)) => (0, a),
        };
        let mut version = record.version;
        let mut payload = record.payload;
        let mut len = record.len;
        let mut dirty = false;
        if version != target_version {
            let mut migrated = [0; MAX];
            let migrated_len = migrate(version, &payload[..len], &mut migrated)
                .filter(|len| *len <= MAX && u16::try_from(*len).is_ok())
                .ok_or(ManagedStorageError::UnsupportedVersion(version))?;
            payload = migrated;
            len = migrated_len;
            version = target_version;
            dirty = true;
        }
        *self = Self {
            version,
            sequence: record.sequence,
            active_slot: Some(slot),
            payload,
            len,
            dirty,
        };
        Ok(())
    }

    /// Restore a validated settings image with an optional version migration.
    ///
    /// # Errors
    /// Returns an error when recovery, migration, or settings validation fails.
    /// Schema validation leaves `settings` unchanged.
    pub fn load_settings<C: VescConfig>(
        &mut self,
        region: NvmRegion<'_>,
        target_version: u16,
        settings: &mut Settings<C>,
        migrate: impl FnMut(u16, &[u8], &mut [u8]) -> Option<usize>,
    ) -> Result<(), ManagedStorageError> {
        self.load_with_migration(region, target_version, migrate)?;
        settings
            .apply_bytes(self.data())
            .map_err(ManagedStorageError::InvalidSettings)
    }

    /// Flush pending data to the inactive slot. The commit marker is written
    /// last, preserving the active valid record if power is lost mid-write.
    ///
    /// # Errors
    /// Returns an error when the region is invalid or NVM rejects a write.
    pub fn flush(
        &mut self,
        region: NvmRegion<'_>,
        _permission: FlushPermission,
    ) -> Result<bool, ManagedStorageError> {
        Self::check_region(region)?;
        if !self.dirty {
            return Ok(false);
        }
        let persisted = if self.active_slot.is_none() {
            Self::find_active(region)?
        } else {
            None
        };
        let current_slot = self.active_slot.or(persisted.map(|(slot, _)| slot));
        let target = current_slot.map_or(0, |slot| 1 - slot);
        if self.active_slot.is_none()
            && let Some((_, sequence)) = persisted
        {
            self.sequence = sequence;
        }
        let base = usize::from(target) * (HEADER_LEN + MAX);
        let invalid = [0_u8; 4];
        region
            .write(offset(base + 16)?, &invalid)
            .map_err(ManagedStorageError::Nvm)?;
        region
            .write(offset(base + HEADER_LEN)?, &self.payload[..self.len])
            .map_err(ManagedStorageError::Nvm)?;
        let mut header = [0_u8; HEADER_LEN];
        header[..4].copy_from_slice(&MAGIC);
        header[4..6].copy_from_slice(&self.version.to_le_bytes());
        let payload_len =
            u16::try_from(self.len).map_err(|_| ManagedStorageError::InvalidLength)?;
        header[6..8].copy_from_slice(&payload_len.to_le_bytes());
        let sequence = self.sequence.wrapping_add(1);
        header[8..12].copy_from_slice(&sequence.to_le_bytes());
        let checksum = checksum(&header[..12], &self.payload[..self.len]);
        header[12..16].copy_from_slice(&checksum.to_le_bytes());
        region
            .write(offset(base)?, &header[..16])
            .map_err(ManagedStorageError::Nvm)?;
        region
            .write(offset(base + 16)?, &COMMITTED.to_le_bytes())
            .map_err(ManagedStorageError::Nvm)?;
        self.sequence = sequence;
        self.active_slot = Some(target);
        self.dirty = false;
        Ok(true)
    }

    fn check_region(region: NvmRegion<'_>) -> Result<(), ManagedStorageError> {
        (u16::try_from(MAX).is_ok()
            && usize::try_from(region.capacity().get()).ok() == Some(Self::STORAGE_LEN))
        .then_some(())
        .ok_or(ManagedStorageError::InvalidLength)
    }

    fn find_active(region: NvmRegion<'_>) -> Result<Option<(u8, u32)>, ManagedStorageError> {
        let mut header = [0; HEADER_LEN];
        let mut payload = [0; MAX];
        region
            .read(offset(0)?, &mut header)
            .map_err(ManagedStorageError::Nvm)?;
        region
            .read(offset(HEADER_LEN)?, &mut payload)
            .map_err(ManagedStorageError::Nvm)?;
        let first = decode::<MAX>(&header, &payload);
        let second_base = HEADER_LEN + MAX;
        region
            .read(offset(second_base)?, &mut header)
            .map_err(ManagedStorageError::Nvm)?;
        region
            .read(offset(second_base + HEADER_LEN)?, &mut payload)
            .map_err(ManagedStorageError::Nvm)?;
        let second = decode::<MAX>(&header, &payload);
        Ok(match (first, second) {
            (None, None) => None,
            (Some(record), None) => Some((0, record.sequence)),
            (None, Some(record)) => Some((1, record.sequence)),
            (Some(a), Some(b)) if newer(b.sequence, a.sequence) => Some((1, b.sequence)),
            (Some(a), Some(_)) => Some((0, a.sequence)),
        })
    }
}

fn offset(value: usize) -> Result<NvmOffset, ManagedStorageError> {
    NvmOffset::from_usize(value).ok_or(ManagedStorageError::InvalidLength)
}

#[derive(Clone)]
struct Decoded<const MAX: usize> {
    version: u16,
    sequence: u32,
    payload: [u8; MAX],
    len: usize,
}

fn decode<const MAX: usize>(
    header: &[u8; HEADER_LEN],
    payload: &[u8; MAX],
) -> Option<Decoded<MAX>> {
    if header[..4] != MAGIC || u32::from_le_bytes(header[16..20].try_into().ok()?) != COMMITTED {
        return None;
    }
    let len = usize::from(u16::from_le_bytes(header[6..8].try_into().ok()?));
    if len > MAX {
        return None;
    }
    let expected = u32::from_le_bytes(header[12..16].try_into().ok()?);
    if checksum(&header[..12], &payload[..len]) != expected {
        return None;
    }
    let mut copied = [0; MAX];
    copied[..len].copy_from_slice(&payload[..len]);
    Some(Decoded {
        version: u16::from_le_bytes(header[4..6].try_into().ok()?),
        sequence: u32::from_le_bytes(header[8..12].try_into().ok()?),
        payload: copied,
        len,
    })
}

fn checksum(header: &[u8], payload: &[u8]) -> u32 {
    header.iter().chain(payload).fold(!0_u32, |crc, byte| {
        let mut value = crc ^ u32::from(*byte);
        for _ in 0..8 {
            value = (value >> 1) ^ (0xEDB8_8320 & (0_u32.wrapping_sub(value & 1)));
        }
        value
    }) ^ !0_u32
}

fn newer(candidate: u32, current: u32) -> bool {
    candidate != current && candidate.wrapping_sub(current) < (1 << 31)
}

#[cfg(test)]
mod tests {
    use super::{ManagedStorage, checksum, newer};

    #[test]
    fn uses_standard_crc32_and_detects_wrapped_sequence_order() {
        assert_eq!(checksum(&[], b"123456789"), 0xCBF4_3926);
        assert!(newer(0, u32::MAX));
        assert!(!newer(u32::MAX, 0));
    }

    #[test]
    fn pending_data_deduplicates_and_respects_capacity() {
        let mut data = ManagedStorage::<3>::new(2);
        assert!(data.set(2, b"abc").unwrap());
        assert!(data.is_dirty());
        assert!(!data.set(2, b"abc").unwrap());
        assert_eq!(
            data.set(2, b"abcd"),
            Err(super::ManagedStorageError::InvalidLength)
        );
        assert_eq!(data.data(), b"abc");
    }
}
