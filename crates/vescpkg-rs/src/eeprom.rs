//! Typed access to the package custom-EEPROM range.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

/// Zero-based word offset within the package custom-EEPROM range.
///
/// Keeping the offset in `usize` lets callers describe an image layout without
/// performing primitive address conversions themselves; range checking to the
/// firmware's signed word address is enforced when an operation is dispatched.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct EepromWordOffset(usize);

impl EepromWordOffset {
    /// Construct a zero-based word offset.
    #[must_use]
    pub const fn from_index(index: usize) -> Self {
        Self(index)
    }

    /// Return the underlying zero-based word index.
    #[must_use]
    pub const fn index(self) -> usize {
        self.0
    }

    pub(crate) fn checked_address(self) -> Result<i32, EepromError> {
        i32::try_from(self.0).map_err(|_| EepromError::AddressOverflow)
    }

    fn checked_add(self, words: usize) -> Result<Self, EepromError> {
        self.0
            .checked_add(words)
            .map(Self)
            .ok_or(EepromError::AddressOverflow)
    }
}

/// One EEPROM word stored in explicit little-endian byte order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct EepromWord([u8; 4]);

impl EepromWord {
    /// Number of serialized bytes in one EEPROM word.
    pub const BYTE_LEN: usize = 4;

    /// Construct one word from an unsigned integer in little-endian byte order.
    #[must_use]
    pub const fn from_u32(value: u32) -> Self {
        Self::from_le_bytes(value.to_le_bytes())
    }

    /// Recover the unsigned integer represented by this little-endian word.
    #[must_use]
    pub const fn to_u32(self) -> u32 {
        u32::from_le_bytes(self.0)
    }

    /// Construct one word from a signed integer in little-endian byte order.
    #[must_use]
    pub const fn from_i32(value: i32) -> Self {
        Self::from_le_bytes(value.to_le_bytes())
    }

    /// Recover the signed integer represented by this little-endian word.
    #[must_use]
    pub const fn to_i32(self) -> i32 {
        i32::from_le_bytes(self.0)
    }

    /// Construct one word from an `f32` bit pattern in little-endian byte order.
    #[must_use]
    pub const fn from_f32(value: f32) -> Self {
        Self::from_le_bytes(value.to_le_bytes())
    }

    /// Recover the `f32` bit pattern represented by this little-endian word.
    #[must_use]
    pub const fn to_f32(self) -> f32 {
        f32::from_le_bytes(self.0)
    }

    /// Construct one word from four little-endian serialized bytes.
    #[must_use]
    pub const fn from_le_bytes(bytes: [u8; 4]) -> Self {
        Self(bytes)
    }

    /// Recover the four little-endian serialized bytes.
    #[must_use]
    pub const fn to_le_bytes(self) -> [u8; 4] {
        self.0
    }
}

/// Failure returned by a custom-EEPROM word or image operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EepromError {
    /// A required word was not available to read.
    Missing,
    /// A signature-committed image did not contain a complete first word.
    ImageTooShort,
    /// A byte prefix does not fit in its fixed-size EEPROM image.
    ImageTooLong,
    /// The requested consecutive word address cannot be represented by the ABI.
    AddressOverflow,
    /// Firmware rejected a word write.
    FirmwareRejected,
}

impl core::fmt::Display for EepromError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str(match self {
            Self::Missing => "custom EEPROM word is unavailable",
            Self::ImageTooShort => "custom EEPROM image has no complete signature word",
            Self::ImageTooLong => "custom EEPROM image prefix exceeds its fixed capacity",
            Self::AddressOverflow => "custom EEPROM address range overflows the ABI",
            Self::FirmwareRejected => "firmware rejected the custom EEPROM write",
        })
    }
}

impl core::error::Error for EepromError {}

/// Outcome of decoding a fixed-size persisted image with a default fallback.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum PersistedLoadOutcome {
    /// No read has been attempted yet.
    #[default]
    NotAttempted,
    /// Firmware returned a complete image and package validation accepted it.
    Persisted,
    /// Firmware could not return the complete image.
    DefaultAfterReadFailure,
    /// Firmware returned an image that package validation rejected.
    DefaultAfterInvalidImage,
}

/// A decoded persisted value together with the reason it was selected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PersistedValue<T> {
    value: T,
    outcome: PersistedLoadOutcome,
}

impl<T> PersistedValue<T> {
    /// Borrow the decoded or default value.
    #[must_use]
    pub const fn value(&self) -> &T {
        &self.value
    }

    /// Mutably borrow the decoded or default value.
    #[must_use]
    pub const fn value_mut(&mut self) -> &mut T {
        &mut self.value
    }

    /// Return whether the value was persisted or selected as a fallback.
    #[must_use]
    pub const fn outcome(&self) -> PersistedLoadOutcome {
        self.outcome
    }
}

/// Write phase for latest-value-wins persistence.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum WriteState<T> {
    /// No write is pending or active.
    #[default]
    Clean,
    /// A value is waiting until package policy permits a write.
    Pending { value: T, revision: u32 },
    /// A write is active, optionally with a newer value queued behind it.
    Writing {
        active_revision: u32,
        pending: Option<(T, u32)>,
    },
    /// The last write failed and may be retried when package policy permits.
    Failed { value: T, revision: u32 },
}

/// Status of the latest value requested from [`DeferredPersistence`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeferredPersistenceStatus {
    /// The latest requested value has been stored successfully.
    Clean,
    /// The latest value is waiting for package policy to allow a write.
    Pending,
    /// The latest value is currently being written.
    Writing,
    /// A write is active and a newer value is queued behind it.
    WritingWithPending,
    /// The last write for the latest value failed and can be retried.
    Failed,
}

/// Latest-value-wins persistence state with mutually exclusive EEPROM reads.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct DeferredPersistence<T> {
    write: WriteState<T>,
    reading: bool,
    requested_revision: u32,
    stored_revision: Option<u32>,
}

impl<T> DeferredPersistence<T> {
    /// Describe whether the latest requested value has reached storage.
    #[must_use]
    pub const fn status(&self) -> DeferredPersistenceStatus {
        match self.write {
            WriteState::Clean => DeferredPersistenceStatus::Clean,
            WriteState::Pending { .. } => DeferredPersistenceStatus::Pending,
            WriteState::Writing { pending: None, .. } => DeferredPersistenceStatus::Writing,
            WriteState::Writing {
                pending: Some(_), ..
            } => DeferredPersistenceStatus::WritingWithPending,
            WriteState::Failed { .. } => DeferredPersistenceStatus::Failed,
        }
    }

    /// Return the most recent revision accepted for persistence.
    ///
    /// Revisions wrap as `u32`; they identify requests within a package session
    /// and are not durable identifiers.
    ///
    /// ```
    /// use vescpkg_rs::DeferredPersistence;
    ///
    /// let mut persistence = DeferredPersistence::default();
    /// assert_eq!(persistence.request(7_u32, false), None);
    /// assert_eq!(persistence.requested_revision(), 1);
    /// let value = persistence.begin_pending(true).expect("eligible");
    /// persistence.finish(value, true);
    /// assert_eq!(persistence.stored_revision(), Some(1));
    /// ```
    #[must_use]
    pub const fn requested_revision(&self) -> u32 {
        self.requested_revision
    }

    /// Return the most recent revision whose EEPROM write completed successfully.
    #[must_use]
    pub const fn stored_revision(&self) -> Option<u32> {
        self.stored_revision
    }

    /// Request persistence, beginning now when allowed and otherwise retaining the latest value.
    #[must_use]
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn request(&mut self, value: T, can_begin: bool) -> Option<T> {
        self.requested_revision = self.requested_revision.wrapping_add(1);
        let revision = self.requested_revision;
        if let WriteState::Writing { pending, .. } = &mut self.write {
            *pending = Some((value, revision));
            return None;
        }
        if can_begin && !self.reading {
            self.write = WriteState::Writing {
                active_revision: revision,
                pending: None,
            };
            Some(value)
        } else {
            self.write = WriteState::Pending { value, revision };
            None
        }
    }

    /// Begin a queued write when package policy permits it.
    #[must_use]
    pub fn begin_pending(&mut self, can_begin: bool) -> Option<T> {
        if !can_begin || self.reading {
            return None;
        }
        match core::mem::take(&mut self.write) {
            WriteState::Pending { value, revision } => {
                self.write = WriteState::Writing {
                    active_revision: revision,
                    pending: None,
                };
                Some(value)
            }
            state => {
                self.write = state;
                None
            }
        }
    }

    /// Finish an active write, retaining a newer queued value or the failed value.
    pub fn finish(&mut self, attempted: T, stored: bool) {
        self.write = match core::mem::take(&mut self.write) {
            WriteState::Writing {
                active_revision,
                pending,
            } => {
                if stored {
                    self.stored_revision = Some(active_revision);
                }
                if let Some((value, revision)) = pending {
                    WriteState::Pending { value, revision }
                } else if stored {
                    WriteState::Clean
                } else {
                    WriteState::Failed {
                        value: attempted,
                        revision: active_revision,
                    }
                }
            }
            state => state,
        };
    }

    /// Discard inactive work, or queue a value behind the write currently in progress.
    pub fn supersede(&mut self, value: T) {
        self.write = match self.write {
            WriteState::Writing {
                active_revision,
                pending: _,
            } => {
                self.requested_revision = self.requested_revision.wrapping_add(1);
                WriteState::Writing {
                    active_revision,
                    pending: Some((value, self.requested_revision)),
                }
            }
            WriteState::Clean | WriteState::Pending { .. } | WriteState::Failed { .. } => {
                WriteState::Clean
            }
        };
    }

    /// Discard pending or failed persistence work without interrupting an active write.
    pub fn drop_pending(&mut self) {
        self.write = match core::mem::take(&mut self.write) {
            WriteState::Writing {
                active_revision, ..
            } => WriteState::Writing {
                active_revision,
                pending: None,
            },
            WriteState::Clean | WriteState::Pending { .. } | WriteState::Failed { .. } => {
                WriteState::Clean
            }
        };
    }

    /// Move a failed value back to the pending state.
    pub fn retry_failed(&mut self) {
        self.write = match core::mem::take(&mut self.write) {
            WriteState::Failed { value, revision } => WriteState::Pending { value, revision },
            state => state,
        };
    }

    /// Return whether persistence is currently executing outside the live-state lock.
    #[must_use]
    pub const fn is_writing(&self) -> bool {
        match self.write {
            WriteState::Writing { .. } => true,
            WriteState::Clean | WriteState::Pending { .. } | WriteState::Failed { .. } => false,
        }
    }

    /// Return whether a value is queued for a later write.
    #[must_use]
    pub const fn has_pending(&self) -> bool {
        match self.write {
            WriteState::Pending { .. }
            | WriteState::Writing {
                pending: Some(_), ..
            } => true,
            WriteState::Clean
            | WriteState::Writing { pending: None, .. }
            | WriteState::Failed { .. } => false,
        }
    }

    /// Return whether an EEPROM read currently holds the operation lock.
    #[must_use]
    pub const fn is_reading(&self) -> bool {
        self.reading
    }

    /// Return whether a read or write is currently active.
    #[must_use]
    pub const fn is_busy(&self) -> bool {
        self.reading || self.is_writing()
    }

    /// Begin an EEPROM read when neither a read nor write is active.
    #[must_use]
    pub fn begin_read(&mut self) -> bool {
        if self.is_busy() {
            return false;
        }
        self.reading = true;
        true
    }

    /// Release the EEPROM read lock.
    pub fn finish_read(&mut self) {
        self.reading = false;
    }
}

#[cfg(test)]
mod deferred_persistence_revision_tests {
    use super::*;

    #[test]
    fn revisions_wrap_without_changing_write_completion_semantics() {
        let mut state = DeferredPersistence {
            requested_revision: u32::MAX,
            ..DeferredPersistence::default()
        };

        assert_eq!(state.request(11, false), None);
        assert_eq!(state.requested_revision(), 0);
        assert_eq!(state.begin_pending(true), Some(11));
        state.finish(11, true);
        assert_eq!(state.stored_revision(), Some(0));
        assert_eq!(state.status(), DeferredPersistenceStatus::Clean);
    }
}

/// Firmware-backed package custom-EEPROM capability.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CustomEeprom {
    _private: (),
}

impl CustomEeprom {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Bind this custom-EEPROM capability to an active firmware-effect phase.
    #[must_use]
    pub const fn with_effects(self, effects: &crate::FirmwareEffects) -> Eeprom<'_> {
        Eeprom::new(effects)
    }
}

/// Lifetime-bound package custom-EEPROM handle scoped to an active [`crate::FirmwareEffects`] phase.
#[derive(Clone, Copy)]
pub struct Eeprom<'effects> {
    effects: &'effects crate::FirmwareEffects,
}

impl<'effects> Eeprom<'effects> {
    pub(crate) const fn new(effects: &'effects crate::FirmwareEffects) -> Self {
        Self { effects }
    }

    /// Read one word at a typed word offset, returning `None` when absent or out of range.
    #[must_use]
    pub fn read(self, offset: EepromWordOffset) -> Option<EepromWord> {
        let _ = self.effects;
        let address = offset.checked_address().ok()?;
        let mut raw = crate::ffi::EepromVar { as_u32: 0 };
        // SAFETY: `&raw mut raw` points to a valid, aligned writable `EepromVar` for
        // the duration of the firmware EEPROM read call.
        unsafe { crate::ffi::read_eeprom_var(&raw mut raw, address) }
            // SAFETY: `read_eeprom_var` initialized the `as_u32` variant on success.
            .then(|| EepromWord::from_u32(unsafe { raw.as_u32 }))
    }

    fn read_checked(self, offset: EepromWordOffset) -> Result<EepromWord, EepromError> {
        let _ = self.effects;
        let address = offset.checked_address()?;
        let mut raw = crate::ffi::EepromVar { as_u32: 0 };
        // SAFETY: `&raw mut raw` points to a valid, aligned writable `EepromVar` for
        // the duration of the firmware EEPROM read call.
        if unsafe { crate::ffi::read_eeprom_var(&raw mut raw, address) } {
            // SAFETY: `read_eeprom_var` initialized the `as_u32` variant on success.
            Ok(EepromWord::from_u32(unsafe { raw.as_u32 }))
        } else {
            Err(EepromError::Missing)
        }
    }

    /// Store one word at a typed word offset, reporting address or firmware errors explicitly.
    pub fn write(self, offset: EepromWordOffset, word: EepromWord) -> Result<(), EepromError> {
        let _ = self.effects;
        let address = offset.checked_address()?;
        let mut raw = crate::ffi::EepromVar {
            as_u32: word.to_u32(),
        };
        // SAFETY: `&raw mut raw` points to a valid, aligned `EepromVar` for the
        // duration of the firmware EEPROM write call.
        unsafe { crate::ffi::store_eeprom_var(&raw mut raw, address) }
            .then_some(())
            .ok_or(EepromError::FirmwareRejected)
    }

    /// Read a serialized byte image from consecutive custom-EEPROM words at offset zero.
    ///
    /// Returns a typed error when any required word is absent or its address
    /// cannot be represented. Bytes read before a failure remain in `bytes`.
    pub fn read_bytes(self, bytes: &mut [u8]) -> Result<(), EepromError> {
        self.read_bytes_at(EepromWordOffset::from_index(0), bytes)
    }

    /// Read a serialized byte image at a typed word offset.
    ///
    /// Bytes read before a missing word or address failure remain in `bytes`.
    pub fn read_bytes_at(
        self,
        start: EepromWordOffset,
        bytes: &mut [u8],
    ) -> Result<(), EepromError> {
        bytes
            .chunks_mut(EepromWord::BYTE_LEN)
            .enumerate()
            .try_for_each(|(index, bytes)| {
                let offset = start.checked_add(index)?;
                let word = self.read_checked(offset)?;
                let word_bytes = word.to_le_bytes();
                let source = word_bytes
                    .get(..bytes.len())
                    .ok_or(EepromError::AddressOverflow)?;
                for (dst, src) in bytes.iter_mut().zip(source) {
                    *dst = *src;
                }
                Ok(())
            })
    }

    /// Read an owned fixed-size byte image from offset zero.
    pub fn read_image<const N: usize>(self) -> Result<[u8; N], EepromError> {
        self.read_image_at(EepromWordOffset::from_index(0))
    }

    /// Read an owned fixed-size byte image at a typed word offset.
    pub fn read_image_at<const N: usize>(
        self,
        start: EepromWordOffset,
    ) -> Result<[u8; N], EepromError> {
        let mut image = [0; N];
        self.read_bytes_at(start, &mut image)?;
        Ok(image)
    }

    /// Read and validate a fixed-size image at offset zero, selecting `T::default()` on either failure class.
    #[must_use]
    pub fn read_validated_or_default<T: Default, const N: usize>(
        self,
        decode: impl FnOnce(&[u8; N]) -> Option<T>,
    ) -> PersistedValue<T> {
        self.read_validated_at_or_default(EepromWordOffset::from_index(0), decode)
    }

    /// Read and validate a fixed-size image at `start`, selecting `T::default()` on either failure class.
    #[must_use]
    pub fn read_validated_at_or_default<T: Default, const N: usize>(
        self,
        start: EepromWordOffset,
        decode: impl FnOnce(&[u8; N]) -> Option<T>,
    ) -> PersistedValue<T> {
        let mut image = [0; N];
        match self.read_bytes_at(start, &mut image) {
            Ok(()) => decode(&image).map_or_else(
                || PersistedValue {
                    value: T::default(),
                    outcome: PersistedLoadOutcome::DefaultAfterInvalidImage,
                },
                |value| PersistedValue {
                    value,
                    outcome: PersistedLoadOutcome::Persisted,
                },
            ),
            Err(_) => PersistedValue {
                value: T::default(),
                outcome: PersistedLoadOutcome::DefaultAfterReadFailure,
            },
        }
    }

    /// Store a serialized byte image in consecutive custom-EEPROM words at offset zero.
    ///
    /// A final partial word is padded with zeroes. Returns a typed error after
    /// the first address or firmware write failure.
    pub fn write_bytes(self, bytes: &[u8]) -> Result<(), EepromError> {
        self.write_bytes_at(EepromWordOffset::from_index(0), bytes)
    }

    /// Store a serialized byte image at a typed word offset.
    ///
    /// A final partial word is padded with zeroes. Returns a typed error after
    /// the first address or firmware write failure.
    pub fn write_bytes_at(self, start: EepromWordOffset, bytes: &[u8]) -> Result<(), EepromError> {
        bytes
            .chunks(EepromWord::BYTE_LEN)
            .enumerate()
            .try_for_each(|(index, bytes)| {
                let offset = start.checked_add(index)?;
                let mut word = [0; EepromWord::BYTE_LEN];
                let word_bytes = word
                    .get_mut(..bytes.len())
                    .ok_or(EepromError::AddressOverflow)?;
                for (dst, src) in word_bytes.iter_mut().zip(bytes) {
                    *dst = *src;
                }
                self.write(offset, EepromWord::from_le_bytes(word))
            })
    }

    /// Store an owned fixed-size byte image at offset zero.
    pub fn write_image<const N: usize>(self, image: &[u8; N]) -> Result<(), EepromError> {
        self.write_image_at(EepromWordOffset::from_index(0), image)
    }

    /// Store an image at offset zero whose first word is its validity signature.
    ///
    /// The signature is cleared before writing the payload and restored only
    /// after every payload word succeeds, so interrupted writes remain invalid.
    pub fn write_signature_committed_image<const N: usize>(
        self,
        image: &[u8; N],
    ) -> Result<(), EepromError> {
        self.write_signature_committed_image_at(EepromWordOffset::from_index(0), image)
    }

    /// Store an image at `start` whose first word is its validity signature.
    ///
    /// The signature at `start` is cleared before writing the payload and restored only
    /// after every payload word succeeds, so interrupted writes remain invalid.
    pub fn write_signature_committed_image_at<const N: usize>(
        self,
        start: EepromWordOffset,
        image: &[u8; N],
    ) -> Result<(), EepromError> {
        let signature = <[u8; EepromWord::BYTE_LEN]>::try_from(
            image
                .get(..EepromWord::BYTE_LEN)
                .ok_or(EepromError::ImageTooShort)?,
        )
        .map_err(|_| EepromError::ImageTooShort)?;
        let payload = image
            .get(EepromWord::BYTE_LEN..)
            .ok_or(EepromError::ImageTooShort)?;
        let payload_start = start.checked_add(1)?;
        self.write(start, EepromWord::from_u32(0))?;
        self.write_bytes_at(payload_start, payload)?;
        self.write(start, EepromWord::from_le_bytes(signature))
    }

    /// Zero-pad a byte prefix and store it as one signature-committed fixed-size image.
    pub fn write_signature_committed_prefix<const N: usize>(
        self,
        prefix: &[u8],
    ) -> Result<(), EepromError> {
        let mut image = [0; N];
        let destination = image
            .get_mut(..prefix.len())
            .ok_or(EepromError::ImageTooLong)?;
        for (dst, src) in destination.iter_mut().zip(prefix) {
            *dst = *src;
        }
        self.write_signature_committed_image(&image)
    }

    /// Store an owned fixed-size byte image at a typed word offset.
    pub fn write_image_at<const N: usize>(
        self,
        start: EepromWordOffset,
        image: &[u8; N],
    ) -> Result<(), EepromError> {
        self.write_bytes_at(start, image)
    }
}
