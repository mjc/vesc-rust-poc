//! Typed access to the package custom-EEPROM range.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

/// Word address passed to the firmware custom-EEPROM interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct CustomEepromAddress(i32);

impl CustomEepromAddress {
    /// Convert a word index to the signed address representation used by firmware.
    ///
    /// Returns `None` when `index` does not fit in an `i32`. Firmware-specific
    /// address limits are not validated here.
    #[must_use]
    pub fn from_index(index: usize) -> Option<Self> {
        EepromWordOffset::from_index(index).checked_address().ok()
    }

    pub(crate) const fn get(self) -> i32 {
        self.0
    }
}

/// Zero-based word offset within the package custom-EEPROM range.
///
/// This remains distinct from [`CustomEepromAddress`], which is the signed
/// representation passed across the firmware ABI.  Keeping the offset in
/// `usize` lets callers describe an image layout without performing primitive
/// address conversions themselves; conversion to the ABI is checked when an
/// operation is dispatched.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct EepromWordOffset(usize);

impl EepromWordOffset {
    /// Construct a zero-based word offset.
    #[must_use]
    pub const fn from_index(index: usize) -> Self {
        Self(index)
    }

    fn checked_address(self) -> Result<CustomEepromAddress, EepromError> {
        i32::try_from(self.0)
            .map(CustomEepromAddress)
            .map_err(|_| EepromError::AddressOverflow)
    }

    fn checked_add(self, words: usize) -> Result<Self, EepromError> {
        self.0
            .checked_add(words)
            .map(Self)
            .ok_or(EepromError::AddressOverflow)
    }
}

/// One EEPROM word preserving the serialized byte order in memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct EepromWord([u8; 4]);

impl EepromWord {
    /// Number of serialized bytes in one EEPROM word.
    pub const BYTE_LEN: usize = 4;

    /// Construct one word from a native-endian unsigned integer.
    #[must_use]
    pub const fn from_u32(value: u32) -> Self {
        Self::from_ne_bytes(value.to_ne_bytes())
    }

    /// Recover the native-endian unsigned integer represented by this word.
    #[must_use]
    pub const fn to_u32(self) -> u32 {
        u32::from_ne_bytes(self.0)
    }

    /// Construct one word from a native-endian signed integer.
    #[must_use]
    pub const fn from_i32(value: i32) -> Self {
        Self::from_ne_bytes(value.to_ne_bytes())
    }

    /// Recover the native-endian signed integer represented by this word.
    #[must_use]
    pub const fn to_i32(self) -> i32 {
        i32::from_ne_bytes(self.0)
    }

    /// Construct one word from a native-endian `f32` bit pattern.
    #[must_use]
    pub const fn from_f32(value: f32) -> Self {
        Self::from_ne_bytes(value.to_ne_bytes())
    }

    /// Recover the native-endian `f32` bit pattern represented by this word.
    #[must_use]
    pub const fn to_f32(self) -> f32 {
        f32::from_ne_bytes(self.0)
    }

    /// Construct one word from four serialized bytes.
    #[must_use]
    pub const fn from_ne_bytes(bytes: [u8; 4]) -> Self {
        Self(bytes)
    }

    /// Recover the four serialized bytes.
    #[must_use]
    pub const fn to_ne_bytes(self) -> [u8; 4] {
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
        *self = if matches!(self, Self::Writing(_)) {
            Self::Writing(Some(value))
        } else {
            Self::Clean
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
        matches!(self, Self::Writing(_))
    }
}

/// Firmware-backed package custom-EEPROM capability.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CustomEeprom;

impl CustomEeprom {
    /// Construct the zero-sized firmware capability.
    #[must_use]
    pub const fn new() -> Self {
        Self
    }

    /// Bind this custom-EEPROM capability to an active firmware-effect phase.
    #[must_use]
    pub const fn with_effects(self, effects: &crate::FirmwareEffects) -> Eeprom<'_> {
        Eeprom::new(effects)
    }

    /// Read one word, returning `None` when the address has no stored value.
    #[must_use]
    pub fn read(
        self,
        _effects: &crate::FirmwareEffects,
        address: CustomEepromAddress,
    ) -> Option<EepromWord> {
        let mut raw = crate::ffi::EepromVar { as_u32: 0 };
        // SAFETY: `&raw mut raw` points to a valid, aligned writable `EepromVar` for
        // the duration of the firmware EEPROM read call.
        unsafe { crate::ffi::read_eeprom_var(&raw mut raw, address.get()) }
            // SAFETY: `read_eeprom_var` initialized the `as_u32` variant on success.
            .then(|| EepromWord::from_u32(unsafe { raw.as_u32 }))
    }

    /// Read one word at a typed word offset.
    #[must_use]
    pub fn read_at(
        self,
        effects: &crate::FirmwareEffects,
        offset: EepromWordOffset,
    ) -> Option<EepromWord> {
        offset
            .checked_address()
            .ok()
            .and_then(|address| self.read(effects, address))
    }

    /// Store one word, reporting a firmware rejection explicitly.
    pub fn write(
        self,
        _effects: &crate::FirmwareEffects,
        address: CustomEepromAddress,
        word: EepromWord,
    ) -> Result<(), EepromError> {
        let mut raw = crate::ffi::EepromVar {
            as_u32: word.to_u32(),
        };
        // SAFETY: `&raw mut raw` points to a valid, aligned `EepromVar` for the
        // duration of the firmware EEPROM write call.
        unsafe { crate::ffi::store_eeprom_var(&raw mut raw, address.get()) }
            .then_some(())
            .ok_or(EepromError::FirmwareRejected)
    }

    /// Store one word at a typed word offset.
    pub fn write_at(
        self,
        effects: &crate::FirmwareEffects,
        offset: EepromWordOffset,
        word: EepromWord,
    ) -> Result<(), EepromError> {
        offset
            .checked_address()
            .and_then(|address| self.write(effects, address, word))
    }

    /// Read a serialized byte image from consecutive custom-EEPROM words.
    ///
    /// Returns a typed error when any required word is absent or its address
    /// cannot be represented. Bytes read before a failure remain in `bytes`.
    pub fn read_bytes(
        self,
        effects: &crate::FirmwareEffects,
        bytes: &mut [u8],
    ) -> Result<(), EepromError> {
        let address = CustomEepromAddress::from_index(0).ok_or(EepromError::AddressOverflow)?;
        self.read_bytes_at(effects, address, bytes)
    }

    /// Read a serialized byte image from consecutive custom-EEPROM words at
    /// an explicit starting address.
    ///
    /// Bytes read before a missing word or address failure remain in `bytes`.
    pub fn read_bytes_at(
        self,
        effects: &crate::FirmwareEffects,
        start: CustomEepromAddress,
        bytes: &mut [u8],
    ) -> Result<(), EepromError> {
        let start = usize::try_from(start.get()).map_err(|_| EepromError::AddressOverflow)?;
        self.read_bytes_at_offset(effects, EepromWordOffset::from_index(start), bytes)
    }

    /// Read a serialized byte image at a typed word offset.
    pub fn read_bytes_at_offset(
        self,
        effects: &crate::FirmwareEffects,
        start: EepromWordOffset,
        bytes: &mut [u8],
    ) -> Result<(), EepromError> {
        bytes
            .chunks_mut(EepromWord::BYTE_LEN)
            .enumerate()
            .try_for_each(|(index, bytes)| {
                let offset = start.checked_add(index)?;
                let word = offset
                    .checked_address()
                    .and_then(|address| self.read(effects, address).ok_or(EepromError::Missing))?;
                let word_bytes = word.to_ne_bytes();
                let source = word_bytes
                    .get(..bytes.len())
                    .ok_or(EepromError::AddressOverflow)?;
                bytes.copy_from_slice(source);
                Ok(())
            })
    }

    /// Read an owned fixed-size byte image from offset zero.
    pub fn read_image<const N: usize>(
        self,
        effects: &crate::FirmwareEffects,
    ) -> Result<[u8; N], EepromError> {
        self.read_image_at(effects, EepromWordOffset::from_index(0))
    }

    /// Read an owned fixed-size byte image at a typed word offset.
    pub fn read_image_at<const N: usize>(
        self,
        effects: &crate::FirmwareEffects,
        start: EepromWordOffset,
    ) -> Result<[u8; N], EepromError> {
        let mut image = [0; N];
        self.read_bytes_at_offset(effects, start, &mut image)?;
        Ok(image)
    }

    /// Read and validate a fixed-size image at offset zero, selecting `T::default()` on either failure class.
    #[must_use]
    pub fn read_validated_or_default<T: Default, const N: usize>(
        self,
        effects: &crate::FirmwareEffects,
        decode: impl FnOnce(&[u8; N]) -> Option<T>,
    ) -> PersistedValue<T> {
        self.read_validated_at_or_default(effects, EepromWordOffset::from_index(0), decode)
    }

    /// Read and validate a fixed-size image at `start`, selecting `T::default()` on either failure class.
    #[must_use]
    pub fn read_validated_at_or_default<T: Default, const N: usize>(
        self,
        effects: &crate::FirmwareEffects,
        start: EepromWordOffset,
        decode: impl FnOnce(&[u8; N]) -> Option<T>,
    ) -> PersistedValue<T> {
        let mut image = [0; N];
        match self.read_bytes_at_offset(effects, start, &mut image) {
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

    /// Store a serialized byte image in consecutive custom-EEPROM words.
    ///
    /// A final partial word is padded with zeroes. Returns a typed error after
    /// the first address or firmware write failure.
    pub fn write_bytes(
        self,
        effects: &crate::FirmwareEffects,
        bytes: &[u8],
    ) -> Result<(), EepromError> {
        let address = CustomEepromAddress::from_index(0).ok_or(EepromError::AddressOverflow)?;
        self.write_bytes_at(effects, address, bytes)
    }

    /// Store a serialized byte image in consecutive words at an explicit
    /// starting address.
    ///
    /// A final partial word is padded with zeroes. Returns a typed error after
    /// the first address or firmware write failure.
    pub fn write_bytes_at(
        self,
        effects: &crate::FirmwareEffects,
        start: CustomEepromAddress,
        bytes: &[u8],
    ) -> Result<(), EepromError> {
        let start = usize::try_from(start.get()).map_err(|_| EepromError::AddressOverflow)?;
        self.write_bytes_at_offset(effects, EepromWordOffset::from_index(start), bytes)
    }

    /// Store a serialized byte image at a typed word offset.
    pub fn write_bytes_at_offset(
        self,
        effects: &crate::FirmwareEffects,
        start: EepromWordOffset,
        bytes: &[u8],
    ) -> Result<(), EepromError> {
        bytes
            .chunks(EepromWord::BYTE_LEN)
            .enumerate()
            .try_for_each(|(index, bytes)| {
                let offset = start.checked_add(index)?;
                let mut word = [0; EepromWord::BYTE_LEN];
                let word_bytes = word
                    .get_mut(..bytes.len())
                    .ok_or(EepromError::AddressOverflow)?;
                word_bytes.copy_from_slice(bytes);
                self.write_at(effects, offset, EepromWord::from_ne_bytes(word))
            })
    }

    /// Store an owned fixed-size byte image at offset zero.
    pub fn write_image<const N: usize>(
        self,
        effects: &crate::FirmwareEffects,
        image: &[u8; N],
    ) -> Result<(), EepromError> {
        self.write_image_at(effects, EepromWordOffset::from_index(0), image)
    }

    /// Store an image at offset zero whose first word is its validity signature.
    ///
    /// The signature is cleared before writing the payload and restored only
    /// after every payload word succeeds, so interrupted writes remain invalid.
    pub fn write_signature_committed_image<const N: usize>(
        self,
        effects: &crate::FirmwareEffects,
        image: &[u8; N],
    ) -> Result<(), EepromError> {
        self.write_signature_committed_image_at(effects, EepromWordOffset::from_index(0), image)
    }

    /// Store an image at `start` whose first word is its validity signature.
    ///
    /// The signature at `start` is cleared before writing the payload and restored only
    /// after every payload word succeeds, so interrupted writes remain invalid.
    pub fn write_signature_committed_image_at<const N: usize>(
        self,
        effects: &crate::FirmwareEffects,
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
        self.write_at(effects, start, EepromWord::from_u32(0))?;
        self.write_bytes_at_offset(effects, payload_start, payload)?;
        self.write_at(effects, start, EepromWord::from_ne_bytes(signature))
    }

    /// Zero-pad a byte prefix and store it as one signature-committed fixed-size image.
    pub fn write_signature_committed_prefix<const N: usize>(
        self,
        effects: &crate::FirmwareEffects,
        prefix: &[u8],
    ) -> Result<(), EepromError> {
        let mut image = [0; N];
        image
            .get_mut(..prefix.len())
            .ok_or(EepromError::ImageTooLong)?
            .copy_from_slice(prefix);
        self.write_signature_committed_image(effects, &image)
    }

    /// Store an owned fixed-size byte image at a typed word offset.
    pub fn write_image_at<const N: usize>(
        self,
        effects: &crate::FirmwareEffects,
        start: EepromWordOffset,
        image: &[u8; N],
    ) -> Result<(), EepromError> {
        self.write_bytes_at_offset(effects, start, image)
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

    /// Read one word, returning `None` when the address has no stored value.
    #[must_use]
    pub fn read(self, address: CustomEepromAddress) -> Option<EepromWord> {
        CustomEeprom::new().read(self.effects, address)
    }

    /// Read one word at a typed word offset.
    #[must_use]
    pub fn read_at(self, offset: EepromWordOffset) -> Option<EepromWord> {
        CustomEeprom::new().read_at(self.effects, offset)
    }

    /// Store one word, reporting a firmware rejection explicitly.
    pub fn write(self, address: CustomEepromAddress, word: EepromWord) -> Result<(), EepromError> {
        CustomEeprom::new().write(self.effects, address, word)
    }

    /// Store one word at a typed word offset.
    pub fn write_at(self, offset: EepromWordOffset, word: EepromWord) -> Result<(), EepromError> {
        CustomEeprom::new().write_at(self.effects, offset, word)
    }

    /// Read a serialized byte image from consecutive custom-EEPROM words.
    pub fn read_bytes(self, bytes: &mut [u8]) -> Result<(), EepromError> {
        CustomEeprom::new().read_bytes(self.effects, bytes)
    }

    /// Read a serialized byte image from consecutive custom-EEPROM words at an explicit address.
    pub fn read_bytes_at(
        self,
        start: CustomEepromAddress,
        bytes: &mut [u8],
    ) -> Result<(), EepromError> {
        CustomEeprom::new().read_bytes_at(self.effects, start, bytes)
    }

    /// Read a serialized byte image at a typed word offset.
    pub fn read_bytes_at_offset(
        self,
        start: EepromWordOffset,
        bytes: &mut [u8],
    ) -> Result<(), EepromError> {
        CustomEeprom::new().read_bytes_at_offset(self.effects, start, bytes)
    }

    /// Read an owned fixed-size byte image from offset zero.
    pub fn read_image<const N: usize>(self) -> Result<[u8; N], EepromError> {
        CustomEeprom::new().read_image(self.effects)
    }

    /// Read an owned fixed-size byte image at a typed word offset.
    pub fn read_image_at<const N: usize>(
        self,
        start: EepromWordOffset,
    ) -> Result<[u8; N], EepromError> {
        CustomEeprom::new().read_image_at(self.effects, start)
    }

    /// Read and validate a fixed-size image at offset zero, selecting `T::default()` on either failure class.
    #[must_use]
    pub fn read_validated_or_default<T: Default, const N: usize>(
        self,
        decode: impl FnOnce(&[u8; N]) -> Option<T>,
    ) -> PersistedValue<T> {
        CustomEeprom::new().read_validated_or_default(self.effects, decode)
    }

    /// Read and validate a fixed-size image at `start`, selecting `T::default()` on either failure class.
    #[must_use]
    pub fn read_validated_at_or_default<T: Default, const N: usize>(
        self,
        start: EepromWordOffset,
        decode: impl FnOnce(&[u8; N]) -> Option<T>,
    ) -> PersistedValue<T> {
        CustomEeprom::new().read_validated_at_or_default(self.effects, start, decode)
    }

    /// Store a serialized byte image in consecutive custom-EEPROM words.
    pub fn write_bytes(self, bytes: &[u8]) -> Result<(), EepromError> {
        CustomEeprom::new().write_bytes(self.effects, bytes)
    }

    /// Store a serialized byte image in consecutive words at an explicit starting address.
    pub fn write_bytes_at(
        self,
        start: CustomEepromAddress,
        bytes: &[u8],
    ) -> Result<(), EepromError> {
        CustomEeprom::new().write_bytes_at(self.effects, start, bytes)
    }

    /// Store a serialized byte image at a typed word offset.
    pub fn write_bytes_at_offset(
        self,
        start: EepromWordOffset,
        bytes: &[u8],
    ) -> Result<(), EepromError> {
        CustomEeprom::new().write_bytes_at_offset(self.effects, start, bytes)
    }

    /// Store an owned fixed-size byte image at offset zero.
    pub fn write_image<const N: usize>(self, image: &[u8; N]) -> Result<(), EepromError> {
        CustomEeprom::new().write_image(self.effects, image)
    }

    /// Store an image at offset zero whose first word is its validity signature.
    pub fn write_signature_committed_image<const N: usize>(
        self,
        image: &[u8; N],
    ) -> Result<(), EepromError> {
        CustomEeprom::new().write_signature_committed_image(self.effects, image)
    }

    /// Store an image at `start` whose first word is its validity signature.
    pub fn write_signature_committed_image_at<const N: usize>(
        self,
        start: EepromWordOffset,
        image: &[u8; N],
    ) -> Result<(), EepromError> {
        CustomEeprom::new().write_signature_committed_image_at(self.effects, start, image)
    }

    /// Zero-pad a byte prefix and store it as one signature-committed fixed-size image.
    pub fn write_signature_committed_prefix<const N: usize>(
        self,
        prefix: &[u8],
    ) -> Result<(), EepromError> {
        CustomEeprom::new().write_signature_committed_prefix::<N>(self.effects, prefix)
    }

    /// Store an owned fixed-size byte image at a typed word offset.
    pub fn write_image_at<const N: usize>(
        self,
        start: EepromWordOffset,
        image: &[u8; N],
    ) -> Result<(), EepromError> {
        CustomEeprom::new().write_image_at(self.effects, start, image)
    }
}
