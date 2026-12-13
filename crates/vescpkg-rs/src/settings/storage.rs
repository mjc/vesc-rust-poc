//! Explicit persistence for validated application settings.

use super::{ConfigError, Settings, VescConfig};
use crate::{NvmCapacity, NvmEffects, NvmError, NvmOffset, NvmRegion};

const PAYLOAD_OFFSET: NvmOffset = NvmOffset::new(8);
const HEADER_LEN: usize = PAYLOAD_OFFSET.get() as usize;
const MAGIC: [u8; 4] = *b"VSCF";

/// Error returned when encoding or persisting a settings record fails.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsStorageError {
    /// The supplied byte slice does not match the record length.
    LengthMismatch,
    /// The record does not contain a supported settings header.
    InvalidHeader,
    /// The stored payload checksum does not match its contents.
    ChecksumMismatch,
    /// The configuration rejected the payload during validation.
    InvalidSettings(ConfigError),
    /// Firmware NVM rejected a read or write.
    Nvm(NvmError),
}

impl core::fmt::Display for SettingsStorageError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::LengthMismatch => f.write_str("settings record has an invalid length"),
            Self::InvalidHeader => f.write_str("settings record has an invalid header"),
            Self::ChecksumMismatch => f.write_str("settings record checksum does not match"),
            Self::InvalidSettings(error) => write!(f, "settings record is invalid: {error}"),
            Self::Nvm(error) => write!(f, "settings NVM operation failed: {error}"),
        }
    }
}

impl core::error::Error for SettingsStorageError {}

impl<C: VescConfig> Settings<C> {
    /// Size of the wire image plus an eight-byte record header.
    pub const STORAGE_LEN: usize = HEADER_LEN + C::LEN;

    fn header(&self) -> [u8; HEADER_LEN] {
        let mut header = [0; HEADER_LEN];
        header[..4].copy_from_slice(&MAGIC);
        header[4..].copy_from_slice(&checksum(self.as_bytes()).to_le_bytes());
        header
    }

    fn restore(
        &mut self,
        header: [u8; HEADER_LEN],
        payload: &[u8],
    ) -> Result<(), SettingsStorageError> {
        if header[..4] != MAGIC {
            return Err(SettingsStorageError::InvalidHeader);
        }
        if header[4..] != checksum(payload).to_le_bytes() {
            return Err(SettingsStorageError::ChecksumMismatch);
        }
        self.apply_bytes(payload)
            .map_err(SettingsStorageError::InvalidSettings)
    }

    /// Write a record to a byte buffer of exactly [`Self::STORAGE_LEN`] bytes.
    pub fn save_into(&self, storage: &mut [u8]) -> Result<(), SettingsStorageError> {
        let (header, payload) = storage
            .split_first_chunk_mut::<HEADER_LEN>()
            .filter(|(_, bytes)| bytes.len() == self.as_bytes().len())
            .ok_or(SettingsStorageError::LengthMismatch)?;
        *header = self.header();
        payload.copy_from_slice(self.as_bytes());
        Ok(())
    }

    /// Validate a complete settings record before updating this value.
    pub fn load_from(&mut self, storage: &[u8]) -> Result<(), SettingsStorageError> {
        let (header, payload) = storage
            .split_first_chunk::<HEADER_LEN>()
            .filter(|(_, bytes)| bytes.len() == C::LEN)
            .ok_or(SettingsStorageError::LengthMismatch)?;
        self.restore(*header, payload)
    }

    fn region(
        nvm: NvmEffects<'_>,
        offset: NvmOffset,
    ) -> Result<NvmRegion<'_>, SettingsStorageError> {
        let size = NvmCapacity::from_usize(Self::STORAGE_LEN)
            .ok_or(SettingsStorageError::LengthMismatch)?;
        nvm.region(offset, size).map_err(SettingsStorageError::Nvm)
    }

    /// Read a record from the package's reserved byte offset during startup.
    pub fn load_at(
        &mut self,
        nvm: NvmEffects<'_>,
        offset: NvmOffset,
    ) -> Result<(), SettingsStorageError> {
        self.load(Self::region(nvm, offset)?)
    }

    /// Write [`Self::STORAGE_LEN`] bytes at an offset reserved by this package.
    /// Only call this when firmware storage writes are safe.
    pub fn save_at(
        &self,
        nvm: NvmEffects<'_>,
        offset: NvmOffset,
    ) -> Result<(), SettingsStorageError> {
        self.save(Self::region(nvm, offset)?)
    }

    /// Write a record to an explicitly reserved NVM region. A failed write
    /// may invalidate the previous record. The checksum detects torn writes.
    pub fn save(&self, region: NvmRegion<'_>) -> Result<(), SettingsStorageError> {
        Self::check_region(region)?;
        region
            .write(PAYLOAD_OFFSET, self.as_bytes())
            .map_err(SettingsStorageError::Nvm)?;
        region
            .write(NvmOffset::new(0), &self.header())
            .map_err(SettingsStorageError::Nvm)
    }

    /// Read and validate a complete settings record from a bounded NVM region.
    pub fn load(&mut self, region: NvmRegion<'_>) -> Result<(), SettingsStorageError> {
        Self::check_region(region)?;
        let mut header = [0; HEADER_LEN];
        region
            .read(NvmOffset::new(0), &mut header)
            .map_err(SettingsStorageError::Nvm)?;
        let mut candidate = C::DEFAULT_BYTES;
        region
            .read(PAYLOAD_OFFSET, candidate.as_mut())
            .map_err(SettingsStorageError::Nvm)?;
        self.restore(header, candidate.as_ref())
    }

    fn check_region(region: NvmRegion<'_>) -> Result<(), SettingsStorageError> {
        if usize::try_from(region.capacity().get()).ok() == Some(Self::STORAGE_LEN) {
            Ok(())
        } else {
            Err(SettingsStorageError::LengthMismatch)
        }
    }
}

fn checksum(bytes: &[u8]) -> u32 {
    bytes.iter().fold(0x811c_9dc5, |hash, byte| {
        (hash ^ u32::from(*byte)).wrapping_mul(0x0100_0193)
    })
}

#[cfg(all(test, feature = "config-derive"))]
mod tests {
    use super::{Settings, SettingsStorageError};
    use crate::{ConfigError, VescConfig};

    #[derive(Debug, PartialEq, VescConfig)]
    struct Fake {
        #[vesc(default = 1, min = 0, max = 20)]
        value: u8,
    }

    #[test]
    fn save_and_load_round_trip_and_reject_corruption_without_mutation() {
        let mut source = Settings::<Fake>::default();
        source.replace(Fake { value: 14 }).unwrap();
        let mut record = [0; Settings::<Fake>::STORAGE_LEN];
        source.save_into(&mut record).unwrap();

        let mut restored = Settings::<Fake>::default();
        restored.load_from(&record).unwrap();
        assert_eq!(restored.value, 14);
        assert_eq!(restored.as_bytes(), source.as_bytes());

        record[Settings::<Fake>::STORAGE_LEN - 1] ^= 1;
        assert_eq!(
            restored.load_from(&record),
            Err(SettingsStorageError::ChecksumMismatch)
        );
        assert_eq!(restored.value, 14);
    }

    #[test]
    fn invalid_payload_is_rejected_without_changing_settings() {
        let mut settings = Settings::<Fake>::default();
        let mut invalid = Fake::DEFAULT_BYTES;
        invalid.as_mut()[4] = 21;
        assert_eq!(
            settings.apply_bytes(&invalid),
            Err(ConfigError::InvalidValue("value"))
        );
        assert_eq!(settings.value, 1);
    }
}
