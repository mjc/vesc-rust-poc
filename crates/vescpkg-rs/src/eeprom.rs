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

/// Latest-value-wins state for persistence performed outside a live-state lock.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum DeferredPersistence<T> {
    /// No write is pending or active.
    #[default]
    Clean,
    /// A value is waiting until package policy permits a write.
    Pending(T),
    /// A write is active, optionally with a newer value queued behind it.
    Writing(Option<T>),
    /// The last write failed and may be retried when package policy permits.
    Failed(T),
}

impl<T> DeferredPersistence<T> {
    /// Request persistence, beginning now when allowed and otherwise retaining the latest value.
    #[must_use]
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn request(&mut self, value: T, can_begin: bool) -> Option<T> {
        if let Self::Writing(pending) = self {
            *pending = Some(value);
            return None;
        }
        if can_begin {
            *self = Self::Writing(None);
            Some(value)
        } else {
            *self = Self::Pending(value);
            None
        }
    }

    /// Begin a queued write when package policy permits it.
    #[must_use]
    pub fn begin_pending(&mut self, can_begin: bool) -> Option<T> {
        if !can_begin {
            return None;
        }
        match core::mem::take(self) {
            Self::Pending(value) => {
                *self = Self::Writing(None);
                Some(value)
            }
            state => {
                *self = state;
                None
            }
        }
    }

    /// Finish an active write, retaining a newer queued value or the failed value.
    pub fn finish(&mut self, attempted: T, stored: bool) {
        *self = match core::mem::take(self) {
            Self::Writing(Some(pending)) => Self::Pending(pending),
            Self::Writing(None) if stored => Self::Clean,
            Self::Writing(None) => Self::Failed(attempted),
            state => state,
        };
    }

    /// Discard inactive work, or queue a value behind the write currently in progress.
    pub fn supersede(&mut self, value: T) {
        *self = match self {
            Self::Writing(_) => Self::Writing(Some(value)),
            Self::Clean | Self::Pending(_) | Self::Failed(_) => Self::Clean,
        };
    }

    /// Discard pending or failed persistence work without interrupting an active write.
    pub fn drop_pending(&mut self) {
        *self = match core::mem::take(self) {
            Self::Writing(_) => Self::Writing(None),
            Self::Clean | Self::Pending(_) | Self::Failed(_) => Self::Clean,
        };
    }

    /// Move a failed value back to the pending state.
    pub fn retry_failed(&mut self) {
        *self = match core::mem::take(self) {
            Self::Failed(value) => Self::Pending(value),
            state => state,
        };
    }

    /// Return whether persistence is currently executing outside the live-state lock.
    #[must_use]
    pub const fn is_writing(&self) -> bool {
        match self {
            Self::Writing(_) => true,
            Self::Clean | Self::Pending(_) | Self::Failed(_) => false,
        }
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

const BULK_WRITE_CHUNK_WORDS: usize = 32;
#[cfg(all(
    feature = "provisional-bulk-eeprom",
    feature = "test-support",
    not(test)
))]
const PROVISIONAL_BULK_FW_UNCHECKED: u8 = 0;
#[cfg(feature = "provisional-bulk-eeprom")]
const PROVISIONAL_BULK_FW_SUPPORTED: u8 = 1;
#[cfg(feature = "provisional-bulk-eeprom")]
const PROVISIONAL_BULK_FW_UNSUPPORTED: u8 = 2;

#[cfg(all(
    feature = "provisional-bulk-eeprom",
    feature = "test-support",
    not(test)
))]
pub(crate) fn reset_provisional_bulk_eeprom_cache() {
    if let Some(probe) = crate::runtime::enter_runtime_probe() {
        probe.provisional_bulk_eeprom_state.store(
            PROVISIONAL_BULK_FW_UNCHECKED,
            core::sync::atomic::Ordering::Release,
        );
    }
}

#[cfg(all(
    not(feature = "provisional-bulk-eeprom"),
    feature = "test-support",
    not(test)
))]
pub(crate) fn reset_provisional_bulk_eeprom_cache() {}

#[cfg(feature = "provisional-bulk-eeprom")]
fn bulk_slot_present_on_target() -> bool {
    #[cfg(all(feature = "test-support", not(test)))]
    {
        crate::test_ffi::bulk_eeprom_slot_present()
    }
    #[cfg(not(all(feature = "test-support", not(test))))]
    {
        crate::FirmwareCapabilities::current().has_provisional_bulk_eeprom_slot()
    }
}

#[cfg(feature = "provisional-bulk-eeprom")]
#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn provisional_bulk_eeprom_permitted() -> bool {
    use core::sync::atomic::Ordering;

    if !bulk_slot_present_on_target() {
        return false;
    }
    let Some(probe) = crate::runtime::enter_runtime_probe() else {
        return false;
    };
    match probe.provisional_bulk_eeprom_state.load(Ordering::Acquire) {
        PROVISIONAL_BULK_FW_SUPPORTED => return true,
        PROVISIONAL_BULK_FW_UNSUPPORTED => return false,
        _ => {}
    }
    match crate::commands::Commands::new().probe_fw_version_with(probe.as_state()) {
        Ok((7, 0)) => {
            probe
                .provisional_bulk_eeprom_state
                .store(PROVISIONAL_BULK_FW_SUPPORTED, Ordering::Release);
            true
        }
        Ok(_) | Err(crate::CommandError::Unavailable) => {
            probe
                .provisional_bulk_eeprom_state
                .store(PROVISIONAL_BULK_FW_UNSUPPORTED, Ordering::Release);
            false
        }
        Err(_) => false,
    }
}

#[cfg(not(feature = "provisional-bulk-eeprom"))]
pub(crate) const fn provisional_bulk_eeprom_permitted() -> bool {
    false
}

impl<'effects> Eeprom<'effects> {
    pub(crate) const fn new(effects: &'effects crate::FirmwareEffects) -> Self {
        Self { effects }
    }

    fn write_chunk(
        self,
        start: EepromWordOffset,
        words: &[crate::ffi::EepromVar],
        use_bulk: bool,
    ) -> Result<(), EepromError> {
        let _ = self.effects;
        if words.is_empty() {
            return Ok(());
        }
        #[cfg(feature = "provisional-bulk-eeprom")]
        let start_address = start.checked_address()?;
        #[cfg(not(feature = "provisional-bulk-eeprom"))]
        let _ = start.checked_address()?;
        let _end_address = start.checked_add(words.len() - 1)?.checked_address()?;
        // Provisional `mjc/bldc#31` slot: opt-in only via `provisional-bulk-eeprom` when verified on 7.0x.
        #[cfg(feature = "provisional-bulk-eeprom")]
        if use_bulk {
            // SAFETY: `words.as_ptr()` points to `words.len()` initialized `EepromVar` elements.
            match unsafe {
                crate::ffi::store_eeprom_vars(words.as_ptr(), start_address, words.len())
            } {
                Some(true) => return Ok(()),
                Some(false) => return Err(EepromError::FirmwareRejected),
                None => {}
            }
        }
        #[cfg(not(feature = "provisional-bulk-eeprom"))]
        let _ = use_bulk;
        for (index, &word) in words.iter().enumerate() {
            let mut raw = word;
            let offset = start.checked_add(index)?;
            let address = offset.checked_address()?;
            // SAFETY: `&raw mut raw` points to a valid `EepromVar` for the duration of the call.
            if !unsafe { crate::ffi::store_eeprom_var(&raw mut raw, address) } {
                return Err(EepromError::FirmwareRejected);
            }
        }
        Ok(())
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
                bytes.copy_from_slice(source);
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

    /// Store contiguous custom-EEPROM words at offset zero.
    ///
    /// Uses the provisional firmware bulk custom-EEPROM slot (`mjc/bldc#31`) when
    /// available and falls back word-by-word on older firmware.
    pub fn write_words(self, words: &[EepromWord]) -> Result<(), EepromError> {
        self.write_words_at(EepromWordOffset::from_index(0), words)
    }

    /// Store contiguous custom-EEPROM words starting at a typed word offset.
    ///
    /// Uses the provisional firmware bulk custom-EEPROM slot (`mjc/bldc#31`) when
    /// available and falls back word-by-word on older firmware.
    pub fn write_words_at(
        self,
        start: EepromWordOffset,
        words: &[EepromWord],
    ) -> Result<(), EepromError> {
        let use_bulk = provisional_bulk_eeprom_permitted();
        let mut offset = start;
        for chunk in words.chunks(BULK_WRITE_CHUNK_WORDS) {
            self.write_words_chunk(offset, chunk, use_bulk)?;
            offset = offset.checked_add(chunk.len())?;
        }
        Ok(())
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn write_words_chunk(
        self,
        offset: EepromWordOffset,
        chunk: &[EepromWord],
        use_bulk: bool,
    ) -> Result<(), EepromError> {
        let mut raw = [crate::ffi::EepromVar { as_u32: 0 }; BULK_WRITE_CHUNK_WORDS];
        for (dst, &word) in raw.iter_mut().zip(chunk) {
            dst.as_u32 = word.to_u32();
        }
        let chunk_raw = raw.get(..chunk.len()).ok_or(EepromError::AddressOverflow)?;
        self.write_chunk(offset, chunk_raw, use_bulk)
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
    /// A final partial word is padded with zeroes. Uses the provisional firmware
    /// bulk custom-EEPROM slot (`mjc/bldc#31`) when available and falls back
    /// word-by-word on older firmware. Returns a typed error after an address or
    /// firmware failure.
    pub fn write_bytes_at(self, start: EepromWordOffset, bytes: &[u8]) -> Result<(), EepromError> {
        let use_bulk = provisional_bulk_eeprom_permitted();
        let mut offset = start;
        for chunk_bytes in bytes.chunks(BULK_WRITE_CHUNK_WORDS * EepromWord::BYTE_LEN) {
            let chunk_words = self.write_bytes_chunk(offset, chunk_bytes, use_bulk)?;
            offset = offset.checked_add(chunk_words)?;
        }
        Ok(())
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn write_bytes_chunk(
        self,
        offset: EepromWordOffset,
        chunk_bytes: &[u8],
        use_bulk: bool,
    ) -> Result<usize, EepromError> {
        let mut raw = [crate::ffi::EepromVar { as_u32: 0 }; BULK_WRITE_CHUNK_WORDS];
        let mut chunk_words = 0;
        for (dst, word_slice) in raw.iter_mut().zip(chunk_bytes.chunks(EepromWord::BYTE_LEN)) {
            let mut word = [0; EepromWord::BYTE_LEN];
            let word_bytes = word
                .get_mut(..word_slice.len())
                .ok_or(EepromError::AddressOverflow)?;
            word_bytes.copy_from_slice(word_slice);
            dst.as_u32 = EepromWord::from_le_bytes(word).to_u32();
            chunk_words += 1;
        }
        let chunk_raw = raw.get(..chunk_words).ok_or(EepromError::AddressOverflow)?;
        self.write_chunk(offset, chunk_raw, use_bulk)?;
        Ok(chunk_words)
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
        self.write_signature_committed_bytes_at(start, image)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn write_signature_committed_bytes_at(
        self,
        start: EepromWordOffset,
        image: &[u8],
    ) -> Result<(), EepromError> {
        let (&signature, payload) = image
            .split_first_chunk::<{ EepromWord::BYTE_LEN }>()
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
        image
            .get_mut(..prefix.len())
            .ok_or(EepromError::ImageTooLong)?
            .copy_from_slice(prefix);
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
