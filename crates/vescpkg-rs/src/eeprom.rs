//! Typed access to the package custom-EEPROM range.

/// Zero-based word offset within the package custom-EEPROM range.
///
/// Keeping the offset in `usize` lets callers describe an image layout without
/// performing primitive address conversions themselves; range checking to the
/// firmware's signed word address is enforced when an operation is dispatched.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct EepromWordOffset(usize);

/// Checked word address in the firmware's signed EEPROM address space.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct EepromAddress(u32);

impl EepromAddress {
    /// Construct an address representable by the firmware EEPROM ABI.
    ///
    /// # Errors
    ///
    /// Returns [`EepromRangeError::OffsetOutOfRange`] when `index` is not
    /// representable by the firmware's signed EEPROM address.
    pub const fn try_new(index: u32) -> Result<Self, EepromRangeError> {
        if index > i32::MAX.unsigned_abs() {
            Err(EepromRangeError::OffsetOutOfRange)
        } else {
            Ok(Self(index))
        }
    }

    /// Convert this checked address to the existing word-offset type.
    #[must_use]
    pub fn as_offset(self) -> EepromWordOffset {
        EepromWordOffset(usize::try_from(self.0).unwrap_or(usize::MAX))
    }

    /// Return the zero-based word index.
    #[must_use]
    pub const fn index(self) -> u32 {
        self.0
    }
}

/// Failure when constructing a checked EEPROM address range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EepromRangeError {
    /// The first word is outside the firmware address space.
    OffsetOutOfRange,
    /// EEPROM ranges must contain at least one word.
    EmptyRange,
    /// The final word extends beyond the firmware address space.
    EndOutOfRange,
}

impl core::fmt::Display for EepromRangeError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str(match self {
            Self::OffsetOutOfRange => "custom EEPROM offset is outside the ABI range",
            Self::EmptyRange => "custom EEPROM range must contain at least one word",
            Self::EndOutOfRange => "custom EEPROM range end is outside the ABI range",
        })
    }
}

impl core::error::Error for EepromRangeError {}

/// A checked, non-empty range of consecutive EEPROM words.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EepromRange {
    start: EepromAddress,
    end_exclusive: u32,
    word_count: usize,
}

impl EepromRange {
    /// Construct a word range whose every address fits the firmware ABI.
    ///
    /// # Errors
    ///
    /// Returns [`EepromRangeError`] when the range is empty or either endpoint
    /// falls outside the firmware address space.
    pub fn try_new(start: EepromWordOffset, word_count: usize) -> Result<Self, EepromRangeError> {
        let start_index =
            u32::try_from(start.index()).map_err(|_| EepromRangeError::OffsetOutOfRange)?;
        let start_address = EepromAddress::try_new(start_index)?;
        if word_count == 0 {
            return Err(EepromRangeError::EmptyRange);
        }
        let count = u32::try_from(word_count).map_err(|_| EepromRangeError::EndOutOfRange)?;
        let end_exclusive = start_index
            .checked_add(count)
            .ok_or(EepromRangeError::EndOutOfRange)?;
        let max_end = i32::MAX
            .unsigned_abs()
            .checked_add(1)
            .ok_or(EepromRangeError::EndOutOfRange)?;
        if end_exclusive > max_end {
            return Err(EepromRangeError::EndOutOfRange);
        }
        Ok(Self {
            start: start_address,
            end_exclusive,
            word_count,
        })
    }

    /// Return the first checked address in this range.
    #[must_use]
    pub const fn start(self) -> EepromAddress {
        self.start
    }

    /// Return the number of words in this range.
    #[must_use]
    pub const fn word_count(self) -> usize {
        self.word_count
    }

    /// Iterate through every checked address in this range.
    pub fn offsets(self) -> impl Iterator<Item = EepromAddress> {
        (self.start.0..self.end_exclusive).map(EepromAddress)
    }
}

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
    /// A word buffer length does not match its checked EEPROM range.
    WordCountMismatch,
}

impl core::fmt::Display for EepromError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str(match self {
            Self::Missing => "custom EEPROM word is unavailable",
            Self::ImageTooShort => "custom EEPROM image has no complete signature word",
            Self::ImageTooLong => "custom EEPROM image prefix exceeds its fixed capacity",
            Self::AddressOverflow => "custom EEPROM address range overflows the ABI",
            Self::FirmwareRejected => "firmware rejected the custom EEPROM write",
            Self::WordCountMismatch => "EEPROM word buffer length does not match its range",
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

/// Write state retained while no EEPROM operation is active.
#[derive(Debug, Default, PartialEq, Eq)]
enum IdleWriteState<T> {
    /// No write is pending or active.
    #[default]
    Clean,
    /// A value is waiting until package policy permits a write.
    Pending { value: T, revision: u32 },
    /// The last write failed and may be retried when package policy permits.
    Failed { value: T, revision: u32 },
}

/// Mutually exclusive EEPROM operation and its deferred write state.
#[derive(Debug, PartialEq, Eq)]
enum OperationState<T> {
    /// No EEPROM operation is active.
    Idle(IdleWriteState<T>),
    /// A read owns the EEPROM while deferred writes continue to change.
    Reading {
        resume: IdleWriteState<T>,
        generation: u32,
    },
    /// A write owns the EEPROM, optionally followed by a newer value.
    Writing {
        active_value: T,
        active_revision: u32,
        generation: u32,
        pending: Option<(T, u32)>,
    },
}

fn retry_idle_state<T>(state: IdleWriteState<T>) -> IdleWriteState<T> {
    match state {
        IdleWriteState::Failed { value, revision } => IdleWriteState::Pending { value, revision },
        state @ (IdleWriteState::Clean | IdleWriteState::Pending { .. }) => state,
    }
}

/// Result of an attempted EEPROM write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WriteOutcome {
    /// Firmware confirmed the word image was stored.
    Stored,
    /// Firmware rejected the write.
    Failed,
}

/// Why a pending EEPROM write could not begin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlockReason {
    /// Another read or write currently owns the EEPROM operation lock.
    Busy,
    /// No value is waiting to be written.
    NothingPending,
    /// Package policy does not currently permit writing.
    NotReady,
}

/// A linear handle for one active deferred write.
#[derive(Debug, PartialEq, Eq)]
pub struct WriteToken {
    revision: u32,
    persistence_addr: usize,
    generation: u32,
}

/// Whether a pending write began or was blocked.
#[derive(Debug, PartialEq, Eq)]
pub enum BeginWrite<T> {
    /// A write started with the cloned value to persist and a linear completion token.
    Started {
        /// Snapshot of the value to write outside the state lock.
        value: T,
        /// Linear token that must be passed back to [`DeferredPersistence::finish`].
        token: WriteToken,
    },
    /// The write could not begin for this reason.
    Blocked(BlockReason),
}

/// A completion token did not match the active write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StaleWriteToken;

impl core::fmt::Display for StaleWriteToken {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str("deferred EEPROM write token is stale")
    }
}

impl core::error::Error for StaleWriteToken {}

/// A linear handle for one active EEPROM read.
#[derive(Debug, PartialEq, Eq)]
pub struct ReadToken {
    persistence_addr: usize,
    generation: u32,
}

/// Whether an EEPROM read began or was blocked.
#[derive(Debug, PartialEq, Eq)]
pub enum BeginRead {
    /// A token now owns the active read and must be completed once.
    Started(ReadToken),
    /// The read could not begin because another operation is active.
    Blocked(BlockReason),
}

/// A read completion token did not match the active read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StaleReadToken;

impl core::fmt::Display for StaleReadToken {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str("deferred EEPROM read token is stale")
    }
}

impl core::error::Error for StaleReadToken {}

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
#[derive(Debug, PartialEq, Eq)]
pub struct DeferredPersistence<T> {
    operation: OperationState<T>,
    requested_revision: u32,
    stored_revision: Option<u32>,
    next_generation: u32,
}

impl<T> Default for DeferredPersistence<T> {
    fn default() -> Self {
        Self {
            operation: OperationState::Idle(IdleWriteState::Clean),
            requested_revision: 0,
            stored_revision: None,
            next_generation: 0,
        }
    }
}

impl<T> DeferredPersistence<T> {
    /// Describe whether the latest requested value has reached storage.
    #[must_use]
    pub const fn status(&self) -> DeferredPersistenceStatus {
        match &self.operation {
            OperationState::Idle(IdleWriteState::Clean)
            | OperationState::Reading {
                resume: IdleWriteState::Clean,
                ..
            } => DeferredPersistenceStatus::Clean,
            OperationState::Idle(IdleWriteState::Pending { .. })
            | OperationState::Reading {
                resume: IdleWriteState::Pending { .. },
                ..
            } => DeferredPersistenceStatus::Pending,
            OperationState::Writing { pending: None, .. } => DeferredPersistenceStatus::Writing,
            OperationState::Writing {
                pending: Some(_), ..
            } => DeferredPersistenceStatus::WritingWithPending,
            OperationState::Idle(IdleWriteState::Failed { .. })
            | OperationState::Reading {
                resume: IdleWriteState::Failed { .. },
                ..
            } => DeferredPersistenceStatus::Failed,
        }
    }

    /// Return the most recent revision accepted for persistence.
    ///
    /// Revisions wrap as `u32`; they identify requests within a package session
    /// and are not durable identifiers.
    ///
    /// ```
    /// use vescpkg_rs::{BeginWrite, DeferredPersistence, WriteOutcome};
    ///
    /// let mut persistence = DeferredPersistence::default();
    /// persistence.request(7_u32);
    /// assert_eq!(persistence.requested_revision(), 1);
    /// let BeginWrite::Started { value, token } = persistence.begin_pending() else { panic!("pending write") };
    /// assert_eq!(value, 7);
    /// assert!(persistence.finish(token, WriteOutcome::Stored).is_ok());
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

    /// Queue the latest value for persistence.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn request(&mut self, value: T) {
        self.requested_revision = self.requested_revision.wrapping_add(1);
        let revision = self.requested_revision;
        match &mut self.operation {
            OperationState::Idle(state) => {
                *state = IdleWriteState::Pending { value, revision };
            }
            OperationState::Reading { resume, .. } => {
                *resume = IdleWriteState::Pending { value, revision };
            }
            OperationState::Writing { pending, .. } => {
                *pending = Some((value, revision));
            }
        }
    }

    /// Begin a queued write. Call only when package policy permits writing.
    #[cfg_attr(target_arch = "arm", inline(never))]
    #[must_use]
    pub fn begin_pending(&mut self) -> BeginWrite<T>
    where
        T: Clone,
    {
        match &self.operation {
            OperationState::Idle(IdleWriteState::Pending { .. }) => {}
            OperationState::Idle(_) => return BeginWrite::Blocked(BlockReason::NothingPending),
            OperationState::Reading { .. } | OperationState::Writing { .. } => {
                return BeginWrite::Blocked(BlockReason::Busy);
            }
        }
        let OperationState::Idle(idle) = &mut self.operation else {
            return BeginWrite::Blocked(BlockReason::Busy);
        };
        let IdleWriteState::Pending { value, revision } =
            core::mem::replace(idle, IdleWriteState::Clean)
        else {
            return BeginWrite::Blocked(BlockReason::NothingPending);
        };
        let snapshot = value.clone();
        self.next_generation = self.next_generation.wrapping_add(1);
        let generation = self.next_generation;
        self.operation = OperationState::Writing {
            active_value: value,
            active_revision: revision,
            generation,
            pending: None,
        };
        BeginWrite::Started {
            value: snapshot,
            token: WriteToken {
                revision,
                persistence_addr: core::ptr::from_ref(self).addr(),
                generation,
            },
        }
    }

    /// Finish a write only when its token matches the active revision and generation.
    ///
    /// # Errors
    ///
    /// Returns [`StaleWriteToken`] when the token does not identify the active
    /// write for this persistence state. The active write remains unchanged.
    #[cfg_attr(target_arch = "arm", inline(never))]
    #[expect(
        clippy::needless_pass_by_value,
        reason = "WriteToken is intentionally linear and consumed on write completion"
    )]
    pub fn finish(
        &mut self,
        token: WriteToken,
        outcome: WriteOutcome,
    ) -> Result<(), StaleWriteToken> {
        let expected_addr = core::ptr::from_ref(self).addr();
        let matches_active = match &self.operation {
            OperationState::Writing {
                active_revision,
                generation,
                ..
            } => {
                token.revision == *active_revision
                    && token.persistence_addr == expected_addr
                    && token.generation == *generation
            }
            OperationState::Idle(_) | OperationState::Reading { .. } => false,
        };
        if !matches_active {
            return Err(StaleWriteToken);
        }
        let operation = core::mem::replace(
            &mut self.operation,
            OperationState::Idle(IdleWriteState::Clean),
        );
        let OperationState::Writing {
            active_value,
            active_revision,
            pending,
            ..
        } = operation
        else {
            self.operation = operation;
            return Err(StaleWriteToken);
        };
        if outcome == WriteOutcome::Stored {
            self.stored_revision = Some(active_revision);
        }
        let next = match (pending, outcome) {
            (Some((value, revision)), _) => IdleWriteState::Pending { value, revision },
            (None, WriteOutcome::Stored) => IdleWriteState::Clean,
            (None, WriteOutcome::Failed) => IdleWriteState::Failed {
                value: active_value,
                revision: active_revision,
            },
        };
        self.operation = OperationState::Idle(next);
        Ok(())
    }

    /// Discard inactive work, or queue a value behind the write currently in progress.
    pub fn supersede(&mut self, value: T) {
        match &mut self.operation {
            OperationState::Writing { pending, .. } => {
                self.requested_revision = self.requested_revision.wrapping_add(1);
                *pending = Some((value, self.requested_revision));
            }
            OperationState::Idle(state) => *state = IdleWriteState::Clean,
            OperationState::Reading { resume, .. } => *resume = IdleWriteState::Clean,
        }
    }

    /// Discard pending or failed persistence work without interrupting an active operation.
    pub fn drop_pending(&mut self) {
        match &mut self.operation {
            OperationState::Writing { pending, .. } => *pending = None,
            OperationState::Idle(state) => *state = IdleWriteState::Clean,
            OperationState::Reading { resume, .. } => *resume = IdleWriteState::Clean,
        }
    }

    /// Move a failed value back to the pending state.
    pub fn retry_failed(&mut self) {
        match &mut self.operation {
            OperationState::Idle(state) => {
                let current = core::mem::replace(state, IdleWriteState::Clean);
                *state = retry_idle_state(current);
            }
            OperationState::Reading { resume, .. } => {
                let current = core::mem::replace(resume, IdleWriteState::Clean);
                *resume = retry_idle_state(current);
            }
            OperationState::Writing { .. } => {}
        }
    }

    /// Return whether persistence is currently executing outside the live-state lock.
    #[must_use]
    pub const fn is_writing(&self) -> bool {
        match &self.operation {
            OperationState::Writing { .. } => true,
            OperationState::Idle(_) | OperationState::Reading { .. } => false,
        }
    }

    /// Return whether a value is queued for a later write.
    #[must_use]
    pub const fn has_pending(&self) -> bool {
        match &self.operation {
            OperationState::Idle(IdleWriteState::Pending { .. })
            | OperationState::Reading {
                resume: IdleWriteState::Pending { .. },
                ..
            }
            | OperationState::Writing {
                pending: Some(_), ..
            } => true,
            OperationState::Idle(IdleWriteState::Clean | IdleWriteState::Failed { .. })
            | OperationState::Reading {
                resume: IdleWriteState::Clean | IdleWriteState::Failed { .. },
                ..
            }
            | OperationState::Writing { pending: None, .. } => false,
        }
    }

    /// Return whether an EEPROM read currently holds the operation lock.
    #[must_use]
    pub const fn is_reading(&self) -> bool {
        match &self.operation {
            OperationState::Reading { .. } => true,
            OperationState::Idle(_) | OperationState::Writing { .. } => false,
        }
    }

    /// Return whether a read or write is currently active.
    #[must_use]
    pub const fn is_busy(&self) -> bool {
        match &self.operation {
            OperationState::Reading { .. } | OperationState::Writing { .. } => true,
            OperationState::Idle(_) => false,
        }
    }

    /// Begin an EEPROM read when neither a read nor write is active.
    #[must_use]
    pub fn begin_read(&mut self) -> BeginRead {
        let operation = core::mem::replace(
            &mut self.operation,
            OperationState::Idle(IdleWriteState::Clean),
        );
        match operation {
            OperationState::Idle(resume) => {
                self.next_generation = self.next_generation.wrapping_add(1);
                let generation = self.next_generation;
                self.operation = OperationState::Reading { resume, generation };
                BeginRead::Started(ReadToken {
                    persistence_addr: core::ptr::from_ref(self).addr(),
                    generation,
                })
            }
            state @ (OperationState::Reading { .. } | OperationState::Writing { .. }) => {
                self.operation = state;
                BeginRead::Blocked(BlockReason::Busy)
            }
        }
    }

    /// Release the EEPROM read lock when the token identifies the active read.
    ///
    /// # Errors
    ///
    /// Returns [`StaleReadToken`] when the token does not identify this
    /// persistence state's active read. The active state remains unchanged.
    #[expect(
        clippy::needless_pass_by_value,
        reason = "ReadToken is intentionally linear and consumed on read completion"
    )]
    pub fn finish_read(&mut self, token: ReadToken) -> Result<(), StaleReadToken> {
        let operation = core::mem::replace(
            &mut self.operation,
            OperationState::Idle(IdleWriteState::Clean),
        );
        match operation {
            OperationState::Reading { resume, generation }
                if token.persistence_addr == core::ptr::from_ref(self).addr()
                    && token.generation == generation =>
            {
                self.operation = OperationState::Idle(resume);
                Ok(())
            }
            OperationState::Reading { resume, generation } => {
                self.operation = OperationState::Reading { resume, generation };
                Err(StaleReadToken)
            }
            state => {
                self.operation = state;
                Err(StaleReadToken)
            }
        }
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

        state.request(11);
        assert_eq!(state.requested_revision(), 0);
        let BeginWrite::Started { value, token } = state.begin_pending() else {
            panic!("pending write")
        };
        assert_eq!(value, 11);
        assert_eq!(state.finish(token, WriteOutcome::Stored), Ok(()));
        assert_eq!(state.stored_revision(), Some(0));
        assert_eq!(state.status(), DeferredPersistenceStatus::Clean);
    }

    #[test]
    fn stale_token_does_not_complete_an_active_write() {
        let mut state = DeferredPersistence::default();
        state.request(11);
        let BeginWrite::Started { token, .. } = state.begin_pending() else {
            panic!("pending write")
        };
        let outdated_token = WriteToken {
            revision: token.revision,
            persistence_addr: token.persistence_addr,
            generation: token.generation.wrapping_add(1),
        };

        assert_eq!(
            state.finish(outdated_token, WriteOutcome::Stored),
            Err(StaleWriteToken)
        );
        assert_eq!(state.status(), DeferredPersistenceStatus::Writing);
        assert_eq!(state.finish(token, WriteOutcome::Stored), Ok(()));
        assert_eq!(state.stored_revision(), Some(1));
    }

    #[test]
    fn token_from_another_persistence_instance_is_rejected() {
        let mut first = DeferredPersistence::default();
        let mut second = DeferredPersistence::default();
        first.request(11);
        second.request(22);
        let BeginWrite::Started {
            token: first_token, ..
        } = first.begin_pending()
        else {
            panic!("first pending write")
        };
        let BeginWrite::Started {
            token: second_token,
            ..
        } = second.begin_pending()
        else {
            panic!("second pending write")
        };

        assert_eq!(
            second.finish(first_token, WriteOutcome::Stored),
            Err(StaleWriteToken)
        );
        assert_eq!(second.status(), DeferredPersistenceStatus::Writing);
        assert_eq!(second.finish(second_token, WriteOutcome::Stored), Ok(()));
        assert_eq!(second.stored_revision(), Some(1));
    }

    #[test]
    fn stale_read_generation_does_not_release_the_active_read() {
        let mut state = DeferredPersistence::<u32>::default();
        let BeginRead::Started(token) = state.begin_read() else {
            panic!("idle read should start")
        };
        let stale_token = ReadToken {
            persistence_addr: token.persistence_addr,
            generation: token.generation.wrapping_add(1),
        };

        assert_eq!(state.finish_read(stale_token), Err(StaleReadToken));
        assert!(state.is_reading());
        assert_eq!(state.finish_read(token), Ok(()));
        assert!(!state.is_busy());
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
    ///
    /// # Errors
    ///
    /// Returns [`EepromError::AddressOverflow`] when the offset is outside the
    /// firmware ABI, or [`EepromError::FirmwareRejected`] when firmware rejects
    /// the write.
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

    /// Read every word in a checked range into an equally sized buffer.
    ///
    /// # Errors
    ///
    /// Returns [`EepromError::WordCountMismatch`] for a buffer with the wrong
    /// length, or a read error when a requested EEPROM word is unavailable.
    pub fn read_words(
        self,
        range: EepromRange,
        words: &mut [EepromWord],
    ) -> Result<(), EepromError> {
        if words.len() != range.word_count() {
            return Err(EepromError::WordCountMismatch);
        }
        for (offset, destination) in range.offsets().zip(words.iter_mut()) {
            *destination = self.read_checked(offset.as_offset())?;
        }
        Ok(())
    }

    /// Write every word in an equally sized buffer to a checked range.
    ///
    /// # Errors
    ///
    /// Returns [`EepromError::WordCountMismatch`] for a buffer with the wrong
    /// length, or an address or firmware error when a word cannot be written.
    pub fn write_words(self, range: EepromRange, words: &[EepromWord]) -> Result<(), EepromError> {
        if words.len() != range.word_count() {
            return Err(EepromError::WordCountMismatch);
        }
        for (offset, word) in range.offsets().zip(words.iter().copied()) {
            self.write(offset.as_offset(), word)?;
        }
        Ok(())
    }

    /// Read a serialized byte image from consecutive custom-EEPROM words at offset zero.
    ///
    /// Returns a typed error when any required word is absent or its address
    /// cannot be represented. Bytes read before a failure remain in `bytes`.
    ///
    /// # Errors
    ///
    /// Returns [`EepromError::Missing`] when a word is unavailable, or
    /// [`EepromError::AddressOverflow`] when an address cannot be represented.
    pub fn read_bytes(self, bytes: &mut [u8]) -> Result<(), EepromError> {
        self.read_bytes_at(EepromWordOffset::from_index(0), bytes)
    }

    /// Read a serialized byte image at a typed word offset.
    ///
    /// Bytes read before a missing word or address failure remain in `bytes`.
    ///
    /// # Errors
    ///
    /// Returns [`EepromError::Missing`] when a word is unavailable, or
    /// [`EepromError::AddressOverflow`] when an address cannot be represented.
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
    ///
    /// # Errors
    ///
    /// Returns an EEPROM read error when any required word is unavailable or
    /// its address cannot be represented.
    pub fn read_image<const N: usize>(self) -> Result<[u8; N], EepromError> {
        self.read_image_at(EepromWordOffset::from_index(0))
    }

    /// Read an owned fixed-size byte image at a typed word offset.
    ///
    /// # Errors
    ///
    /// Returns an EEPROM read error when any required word is unavailable or
    /// its address cannot be represented.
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
    ///
    /// # Errors
    ///
    /// Returns [`EepromError::AddressOverflow`] when an address cannot be
    /// represented, or [`EepromError::FirmwareRejected`] when firmware rejects
    /// any word write.
    pub fn write_bytes(self, bytes: &[u8]) -> Result<(), EepromError> {
        self.write_bytes_at(EepromWordOffset::from_index(0), bytes)
    }

    /// Store a serialized byte image at a typed word offset.
    ///
    /// A final partial word is padded with zeroes. Returns a typed error after
    /// the first address or firmware write failure.
    ///
    /// # Errors
    ///
    /// Returns [`EepromError::AddressOverflow`] when an address cannot be
    /// represented, or [`EepromError::FirmwareRejected`] when firmware rejects
    /// any word write.
    pub fn write_bytes_at(self, start: EepromWordOffset, bytes: &[u8]) -> Result<(), EepromError> {
        if let Some(last_index) = bytes.len().div_ceil(EepromWord::BYTE_LEN).checked_sub(1) {
            let _ = start.checked_add(last_index)?.checked_address()?;
        }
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
    ///
    /// # Errors
    ///
    /// Returns [`EepromError::AddressOverflow`] when an address cannot be
    /// represented, or [`EepromError::FirmwareRejected`] when firmware rejects
    /// any word write.
    pub fn write_image<const N: usize>(self, image: &[u8; N]) -> Result<(), EepromError> {
        self.write_image_at(EepromWordOffset::from_index(0), image)
    }

    /// Store an image at offset zero whose first word is its validity signature.
    ///
    /// The signature is cleared before writing the payload and restored only
    /// after every payload word succeeds, so interrupted writes remain invalid.
    ///
    /// # Errors
    ///
    /// Returns [`EepromError::ImageTooShort`] when the image has no full
    /// signature word, [`EepromError::AddressOverflow`] for an invalid address,
    /// or [`EepromError::FirmwareRejected`] when firmware rejects a write.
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
    ///
    /// # Errors
    ///
    /// Returns [`EepromError::ImageTooShort`] when the image has no full
    /// signature word, [`EepromError::AddressOverflow`] for an invalid address,
    /// or [`EepromError::FirmwareRejected`] when firmware rejects a write.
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
        let signature = <[u8; EepromWord::BYTE_LEN]>::try_from(
            image
                .get(..EepromWord::BYTE_LEN)
                .ok_or(EepromError::ImageTooShort)?,
        )
        .map_err(|_| EepromError::ImageTooShort)?;
        let payload = image
            .get(EepromWord::BYTE_LEN..)
            .ok_or(EepromError::ImageTooShort)?;
        if let Some(last_index) = image.len().div_ceil(EepromWord::BYTE_LEN).checked_sub(1) {
            let _ = start.checked_add(last_index)?.checked_address()?;
        }
        self.write(start, EepromWord::from_u32(0))?;
        if !payload.is_empty() {
            let payload_start = start.checked_add(1)?;
            self.write_bytes_at(payload_start, payload)?;
        }
        self.write(start, EepromWord::from_le_bytes(signature))
    }

    /// Zero-pad a byte prefix and store it as one signature-committed fixed-size image.
    ///
    /// # Errors
    ///
    /// Returns [`EepromError::ImageTooLong`] when `prefix` does not fit in the
    /// image, or an EEPROM write error when storage rejects the image.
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
    ///
    /// # Errors
    ///
    /// Returns [`EepromError::AddressOverflow`] when an address cannot be
    /// represented, or [`EepromError::FirmwareRejected`] when firmware rejects
    /// any word write.
    pub fn write_image_at<const N: usize>(
        self,
        start: EepromWordOffset,
        image: &[u8; N],
    ) -> Result<(), EepromError> {
        self.write_bytes_at(start, image)
    }
}
