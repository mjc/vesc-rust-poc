//! Validated descriptor for Refloat's optional recorder firmware buffer.

// TODO(vescpkg-rs): Split the Refloat 6.05 descriptor address, magic, version,
// and CCM range from the generic recorder ring and protocol before supporting
// another recorder-firmware layout.

use core::num::{NonZeroU8, NonZeroU16};
#[cfg(any(target_arch = "arm", test, not(feature = "test-support")))]
use core::ptr::NonNull;
#[cfg(any(target_arch = "arm", test, not(feature = "test-support")))]
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering;

use crate::{SampleRate, TimestampTicks};

const DATA_RECORDER_MAGIC_BASE: u32 = 0xcafe_1000;
const DATA_RECORDER_REQUIRED_MAJOR: u8 = 1;
const DATA_RECORDER_REQUIRED_MINOR: u8 = 1;
const DATA_RECORDER_RAM_START: u32 = 0x1000_0000;
const DATA_RECORDER_RAM_END: u32 = 0x1000_f800;
const DATA_RECORDER_ALIGNMENT: u32 = 4;
#[cfg(target_arch = "arm")]
const DATA_RECORDER_DESCRIPTOR_ADDRESS: usize = 0x1000_fff4;

/// Storage-agnostic cursor for a fixed-capacity circular buffer.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct RingCursor {
    next: usize,
    len: usize,
}

fn advance_ring_index(index: usize, capacity: usize) -> usize {
    index
        .checked_add(1)
        .filter(|next| *next < capacity)
        .unwrap_or(0)
}

impl RingCursor {
    /// Forget all committed slots.
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    /// Return the slot for the next write, or `None` when capacity is zero.
    #[must_use]
    pub fn write_slot(self, capacity: usize) -> Option<usize> {
        (capacity > 0).then_some(self.next)
    }

    /// Commit a successful write and advance the cursor.
    pub fn commit_write(&mut self, capacity: usize) {
        self.next = advance_ring_index(self.next, capacity);
        self.len = self.len.saturating_add(1).min(capacity);
    }

    /// Return the number of committed slots available at this capacity.
    #[must_use]
    pub fn len(self, capacity: usize) -> usize {
        self.len.min(capacity)
    }

    /// Return whether no committed slots are available at this capacity.
    #[must_use]
    pub fn is_empty(self, capacity: usize) -> bool {
        self.len(capacity) == 0
    }

    /// Resolve an oldest-first logical index to a physical storage slot.
    #[must_use]
    pub fn slot_at(self, index: usize, capacity: usize) -> Option<usize> {
        let len = self.len(capacity);
        if index >= len || capacity == 0 {
            return None;
        }
        let oldest = self
            .next
            .checked_add(capacity)?
            .checked_sub(len)?
            .checked_rem(capacity)?;
        oldest.checked_add(index)?.checked_rem(capacity)
    }
}

/// Checked byte storage for a fixed-size record ring.
pub trait FixedRecordStorage {
    /// Return the available byte length.
    fn len(&self) -> usize;

    /// Return whether the storage contains no bytes.
    fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Copy a complete checked range into storage.
    #[must_use]
    fn write(&mut self, offset: usize, bytes: &[u8]) -> bool;

    /// Copy a complete checked range out of storage.
    #[must_use]
    fn read(&self, offset: usize, bytes: &mut [u8]) -> bool;
}

impl<const N: usize> FixedRecordStorage for [u8; N] {
    fn len(&self) -> usize {
        N
    }

    fn write(&mut self, offset: usize, bytes: &[u8]) -> bool {
        let Some(target) = offset
            .checked_add(bytes.len())
            .and_then(|end| self.get_mut(offset..end))
        else {
            return false;
        };
        target.copy_from_slice(bytes);
        true
    }

    fn read(&self, offset: usize, bytes: &mut [u8]) -> bool {
        let Some(source) = offset
            .checked_add(bytes.len())
            .and_then(|end| self.get(offset..end))
        else {
            return false;
        };
        bytes.copy_from_slice(source);
        true
    }
}

impl<T: FixedRecordStorage> FixedRecordStorage for Option<T> {
    fn len(&self) -> usize {
        self.as_ref().map_or(0, FixedRecordStorage::len)
    }

    fn write(&mut self, offset: usize, bytes: &[u8]) -> bool {
        self.as_mut()
            .is_some_and(|storage| storage.write(offset, bytes))
    }

    fn read(&self, offset: usize, bytes: &mut [u8]) -> bool {
        self.as_ref()
            .is_some_and(|storage| storage.read(offset, bytes))
    }
}

/// A checked oldest-first ring over fixed-size records in caller-owned storage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedRecordRing<S, const RECORD_SIZE: usize> {
    cursor: RingCursor,
    storage: S,
}

impl<S: FixedRecordStorage, const RECORD_SIZE: usize> FixedRecordRing<S, RECORD_SIZE> {
    /// Build an empty record ring over `storage`.
    pub const fn new(storage: S) -> Self {
        Self {
            cursor: RingCursor { next: 0, len: 0 },
            storage,
        }
    }

    /// Replace the backing storage and forget all prior records.
    pub fn replace_storage(&mut self, storage: S) {
        self.storage = storage;
        self.clear();
    }

    /// Forget all committed records and replace storage, returning the prior storage.
    #[must_use]
    pub fn swap_storage(&mut self, storage: S) -> S {
        self.clear();
        core::mem::replace(&mut self.storage, storage)
    }

    /// Forget all committed records and take the storage, leaving [`Default::default()`].
    #[must_use]
    pub fn take_storage(&mut self) -> S
    where
        S: Default,
    {
        self.clear();
        core::mem::take(&mut self.storage)
    }

    /// Forget all committed records without modifying storage bytes.
    pub fn clear(&mut self) {
        self.cursor.clear();
    }

    /// Return the underlying backing storage length in bytes.
    #[must_use]
    pub fn storage_byte_len(&self) -> usize {
        self.storage.len()
    }

    /// Return the number of complete records the storage can retain.
    #[must_use]
    pub fn capacity(&self) -> usize {
        self.storage.len().checked_div(RECORD_SIZE).unwrap_or(0)
    }

    /// Return the number of committed records.
    #[must_use]
    pub fn len(&self) -> usize {
        self.cursor.len(self.capacity())
    }

    /// Return whether no records are committed.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Append one record, overwriting the oldest record when full.
    #[must_use]
    pub fn push(&mut self, record: &[u8; RECORD_SIZE]) -> bool {
        let capacity = self.capacity();
        let Some(offset) = self
            .cursor
            .write_slot(capacity)
            .and_then(|slot| slot.checked_mul(RECORD_SIZE))
        else {
            return false;
        };
        if !self.storage.write(offset, record) {
            return false;
        }
        self.cursor.commit_write(capacity);
        true
    }

    /// Copy one oldest-first logical record from storage.
    #[must_use]
    pub fn get(&self, index: usize) -> Option<[u8; RECORD_SIZE]> {
        let mut record = [0; RECORD_SIZE];
        self.read_into(index, &mut record).then_some(record)
    }

    /// Copy one oldest-first logical record directly into caller-owned storage.
    #[must_use]
    pub fn read_into(&self, index: usize, dst: &mut [u8; RECORD_SIZE]) -> bool {
        let capacity = self.capacity();
        let Some(offset) = self
            .cursor
            .slot_at(index, capacity)
            .and_then(|slot| slot.checked_mul(RECORD_SIZE))
        else {
            return false;
        };
        self.storage.read(offset, dst)
    }
}

/// Fixed-record storage with sample-rate bookkeeping and every-N decimation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DecimatedRecordRing<S, const RECORD_SIZE: usize> {
    records: FixedRecordRing<S, RECORD_SIZE>,
    decimation: NonZeroU8,
    decimation_counter: u8,
    decimation_auto: bool,
    sample_rate_hz: NonZeroU16,
}

impl<S: FixedRecordStorage, const RECORD_SIZE: usize> DecimatedRecordRing<S, RECORD_SIZE> {
    /// Build an empty recorder at the given whole-Hz sample rate.
    pub const fn new(storage: S, sample_rate_hz: NonZeroU16) -> Self {
        Self {
            records: FixedRecordRing::new(storage),
            decimation: NonZeroU8::MIN,
            decimation_counter: 0,
            decimation_auto: true,
            sample_rate_hz,
        }
    }

    /// Replace the backing storage and forget all prior records.
    pub fn replace_storage(&mut self, storage: S) {
        self.records.replace_storage(storage);
    }

    /// Forget prior records, restart decimation, and swap storage, returning the prior storage.
    #[must_use]
    pub fn swap_storage(&mut self, storage: S) -> S {
        self.decimation_counter = 0;
        self.records.swap_storage(storage)
    }

    /// Forget prior records, restart decimation, and take storage, leaving [`Default::default()`].
    #[must_use]
    pub fn take_storage(&mut self) -> S
    where
        S: Default,
    {
        self.decimation_counter = 0;
        self.records.take_storage()
    }

    /// Forget prior records and restart the every-N sample counter.
    pub fn reset(&mut self) {
        self.records.clear();
        self.decimation_counter = 0;
    }

    /// Return whether the current input sample should be recorded.
    pub fn sample_due(&mut self) -> bool {
        self.decimation_counter = self.decimation_counter.wrapping_add(1);
        if self.decimation_counter < self.decimation.get() {
            return false;
        }
        self.decimation_counter = 0;
        true
    }

    /// Return the underlying backing storage length in bytes.
    #[must_use]
    pub fn storage_byte_len(&self) -> usize {
        self.records.storage_byte_len()
    }

    /// Set the every-N sample factor.
    pub const fn set_decimation(&mut self, decimation: NonZeroU8) {
        self.decimation = decimation;
        self.decimation_auto = false;
    }

    /// Return the every-N sample factor.
    #[must_use]
    pub const fn decimation(&self) -> NonZeroU8 {
        self.decimation
    }

    /// Update the live sample rate and optionally derive decimation for a target window.
    pub fn configure_sample_rate(&mut self, sample_rate: SampleRate, target_seconds: Option<u16>) {
        let rate =
            crate::protocol_buffer::saturating_trunc_f32_to_u32(sample_rate.as_hertz()).max(1);
        self.sample_rate_hz =
            NonZeroU16::new(u16::try_from(rate).unwrap_or(u16::MAX)).unwrap_or(NonZeroU16::MIN);
        if self.decimation_auto
            && let Some(target_seconds) = target_seconds
        {
            self.recalculate_decimation(target_seconds);
        }
    }

    /// Derive every-N decimation for a full-buffer target duration.
    pub fn recalculate_decimation(&mut self, target_seconds: u16) {
        let sample_count = u32::try_from(self.capacity()).unwrap_or(u32::MAX).max(1);
        let value = u32::from(self.sample_rate_hz.get())
            .saturating_mul(u32::from(target_seconds))
            .checked_div(sample_count)
            .unwrap_or(0)
            .max(1);
        self.decimation =
            NonZeroU8::new(u8::try_from(value).unwrap_or(u8::MAX)).unwrap_or(NonZeroU8::MIN);
    }

    /// Return the full-capacity recording duration in centiseconds.
    #[must_use]
    pub fn recording_duration_centiseconds(&self) -> u16 {
        self.recording_duration_centiseconds_at_capacity(self.capacity())
    }

    /// Return the recording duration for an explicit logical record capacity.
    #[must_use]
    pub fn recording_duration_centiseconds_at_capacity(&self, capacity: usize) -> u16 {
        let capacity = u32::try_from(capacity).unwrap_or(u32::MAX);
        let duration = capacity
            .saturating_mul(100)
            .checked_div(u32::from(self.sample_rate_hz.get()))
            .unwrap_or(0);
        u16::try_from(duration).unwrap_or(u16::MAX)
    }

    /// Return the number of complete records the storage can retain.
    #[must_use]
    pub fn capacity(&self) -> usize {
        self.records.capacity()
    }

    /// Return the number of committed records.
    #[must_use]
    pub fn len(&self) -> usize {
        self.records.len()
    }

    /// Return whether no records are committed.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.records.is_empty()
    }

    /// Append one record, overwriting the oldest record when full.
    #[must_use]
    pub fn push(&mut self, record: &[u8; RECORD_SIZE]) -> bool {
        self.records.push(record)
    }

    /// Copy one oldest-first logical record from storage.
    #[must_use]
    pub fn get(&self, index: usize) -> Option<[u8; RECORD_SIZE]> {
        self.records.get(index)
    }

    /// Copy one oldest-first logical record directly into caller-owned storage.
    #[must_use]
    pub fn read_into(&self, index: usize, dst: &mut [u8; RECORD_SIZE]) -> bool {
        self.records.read_into(index, dst)
    }
}

bitflags::bitflags! {
    /// Standard VESC package data-recorder state flags.
    #[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
    pub struct DataRecorderFlags: u8 {
        /// Data recording is active.
        const RECORDING = 1 << 0;
        /// Recording starts automatically when the package engages.
        const AUTOSTART = 1 << 1;
        /// Recording stops automatically when the package disengages.
        const AUTOSTOP = 1 << 2;
    }
}

/// Reply action selected by the standard VESC package recorder request protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DataRecorderReply {
    /// The request is malformed, unknown, or unavailable and needs no reply.
    None,
    /// Return the current recorder status.
    Status,
    /// Stop recording and return the package-specific field header.
    Header,
    /// Return recorded data beginning at the given logical sample offset.
    Data(u32),
}

/// Package-specific command IDs and header bytes for the standard recorder wire protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DataRecorderProtocol<const HEADER_SIZE: usize, const DATA_RESPONSE_CAPACITY: usize> {
    package_id: u8,
    status_command: u8,
    header_command: u8,
    data_command: u8,
    header: [u8; HEADER_SIZE],
}

impl<const HEADER_SIZE: usize, const DATA_RESPONSE_CAPACITY: usize>
    DataRecorderProtocol<HEADER_SIZE, DATA_RESPONSE_CAPACITY>
{
    /// Describe one package's recorder response commands and field header.
    #[must_use]
    pub const fn new(
        package_id: u8,
        status_command: u8,
        header_command: u8,
        data_command: u8,
        header: [u8; HEADER_SIZE],
    ) -> Self {
        Self {
            package_id,
            status_command,
            header_command,
            data_command,
            header,
        }
    }
}

/// Fixed-storage state for the standard VESC package data-recorder protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DataRecorder<S, const RECORD_SIZE: usize> {
    flags: DataRecorderFlags,
    records: DecimatedRecordRing<S, RECORD_SIZE>,
    last_timestamp: TimestampTicks,
}

impl<S: FixedRecordStorage, const RECORD_SIZE: usize> DataRecorder<S, RECORD_SIZE> {
    /// Build an empty recorder with the standard autostart and autostop policy.
    pub const fn new(storage: S, sample_rate_hz: NonZeroU16) -> Self {
        Self {
            flags: DataRecorderFlags::AUTOSTART.union(DataRecorderFlags::AUTOSTOP),
            records: DecimatedRecordRing::new(storage, sample_rate_hz),
            last_timestamp: TimestampTicks::from_ticks(0),
        }
    }

    /// Replace storage, stop recording, and derive decimation for a target duration.
    pub fn initialize(&mut self, storage: S, target_seconds: u16) {
        self.records.replace_storage(storage);
        self.stop();
        self.records.decimation_auto = true;
        self.records.recalculate_decimation(target_seconds);
    }

    /// Replace storage, clear prior records, and stop recording.
    pub fn replace_storage(&mut self, storage: S) {
        let _ = self.swap_storage(storage);
    }

    /// Stop recording, clear prior records, and swap storage, returning the prior storage.
    #[must_use]
    pub fn swap_storage(&mut self, storage: S) -> S {
        self.stop();
        self.last_timestamp = TimestampTicks::from_ticks(0);
        self.records.swap_storage(storage)
    }

    /// Stop recording, clear prior records, and take storage, leaving [`Default::default()`].
    #[must_use]
    pub fn take_storage(&mut self) -> S
    where
        S: Default,
    {
        self.stop();
        self.last_timestamp = TimestampTicks::from_ticks(0);
        self.records.take_storage()
    }

    /// Return whether at least one complete record fits in storage.
    #[must_use]
    pub fn has_capability(&self) -> bool {
        self.records.capacity() > 0
    }

    /// Return the underlying backing storage length in bytes.
    #[must_use]
    pub fn storage_byte_len(&self) -> usize {
        self.records.storage_byte_len()
    }

    /// Return the configured recorder state flags.
    #[must_use]
    pub const fn flags(&self) -> DataRecorderFlags {
        self.flags
    }

    /// Return live flags only when recorder storage is available.
    #[must_use]
    pub fn available_flags(&self) -> DataRecorderFlags {
        if self.has_capability() {
            self.flags
        } else {
            DataRecorderFlags::empty()
        }
    }

    /// Start or stop recording when the corresponding automatic policy is enabled.
    pub fn trigger(&mut self, engage: bool) {
        if self.flags.contains(DataRecorderFlags::AUTOSTART) && engage {
            self.start();
        } else if self.flags.contains(DataRecorderFlags::AUTOSTOP) && !engage {
            self.stop();
        }
    }

    /// Clear prior samples and start recording when storage is available.
    pub fn start(&mut self) {
        self.records.reset();
        self.last_timestamp = TimestampTicks::from_ticks(0);
        self.flags
            .set(DataRecorderFlags::RECORDING, self.has_capability());
    }

    /// Stop recording without clearing samples.
    pub fn stop(&mut self) {
        self.flags.remove(DataRecorderFlags::RECORDING);
    }

    /// Record one sample when active and due, making its leading timestamp monotonic.
    #[must_use]
    pub fn sample(&mut self, mut sample: [u8; RECORD_SIZE]) -> bool {
        if !self.flags.contains(DataRecorderFlags::RECORDING) {
            return false;
        }
        let Some(timestamp_bytes) = sample.get(..4).and_then(|bytes| bytes.try_into().ok()) else {
            return false;
        };
        if !self.records.sample_due() {
            return false;
        }
        let timestamp = u32::from_be_bytes(timestamp_bytes);
        let timestamp = if self.records.is_empty() {
            if timestamp == 0 { 1 } else { timestamp }
        } else if TimestampTicks::from_ticks(timestamp).is_after(self.last_timestamp) {
            timestamp
        } else {
            self.last_timestamp.as_ticks().wrapping_add(1)
        };
        self.last_timestamp = TimestampTicks::from_ticks(timestamp);
        let Some(target) = sample.get_mut(..4) else {
            return false;
        };
        target.copy_from_slice(&timestamp.to_be_bytes());
        self.records.push(&sample)
    }

    /// Append a pre-encoded sample directly when recording is active and decimation is due,
    /// without modifying leading timestamp bytes.
    #[must_use]
    pub fn sample_raw(&mut self, sample: [u8; RECORD_SIZE]) -> bool {
        if !self.flags.contains(DataRecorderFlags::RECORDING) || !self.records.sample_due() {
            return false;
        }
        self.records.push(&sample)
    }

    /// Apply one standard recorder request and return the package-specific reply action.
    #[must_use]
    pub fn handle_request(&mut self, payload: &[u8]) -> DataRecorderReply {
        let control = payload.len() >= 2 && payload.first() == Some(&1);
        if !self.has_capability() && !control {
            return DataRecorderReply::None;
        }
        match payload {
            [1, 1, value, ..] => {
                if *value > 0 {
                    self.start();
                } else {
                    self.stop();
                }
                DataRecorderReply::Status
            }
            [1, 2, value, ..] => {
                self.flags.set(DataRecorderFlags::AUTOSTART, *value > 0);
                DataRecorderReply::Status
            }
            [1, 3, value, ..] => {
                self.flags.set(DataRecorderFlags::AUTOSTOP, *value > 0);
                DataRecorderReply::Status
            }
            [1, 4, value, ..] => {
                self.records
                    .set_decimation(NonZeroU8::new(*value).unwrap_or(NonZeroU8::MIN));
                DataRecorderReply::Status
            }
            [1, 0, ..] | [1, _, _, ..] => DataRecorderReply::Status,
            [2, 1, ..] => {
                self.stop();
                DataRecorderReply::Header
            }
            [2, 2, a, b, c, d, ..] => DataRecorderReply::Data(u32::from_be_bytes([*a, *b, *c, *d])),
            _ => DataRecorderReply::None,
        }
    }

    /// Apply one recorder request and emit its standard package wire response, if any.
    pub fn reply_to_request<const HEADER_SIZE: usize, const DATA_RESPONSE_CAPACITY: usize>(
        &mut self,
        payload: &[u8],
        protocol: &DataRecorderProtocol<HEADER_SIZE, DATA_RESPONSE_CAPACITY>,
        reported_capacity: Option<usize>,
        reply: &mut impl FnMut(&[u8]) -> bool,
    ) {
        match self.handle_request(payload) {
            DataRecorderReply::None => {}
            DataRecorderReply::Status => {
                let duration = reported_capacity.map_or_else(
                    || self.records.recording_duration_centiseconds(),
                    |capacity| {
                        self.records
                            .recording_duration_centiseconds_at_capacity(capacity)
                    },
                );
                let duration = duration.to_be_bytes();
                let response = [
                    protocol.package_id,
                    protocol.status_command,
                    u8::from(self.has_capability()),
                    self.flags.bits(),
                    self.records.decimation().get(),
                    duration[0],
                    duration[1],
                ];
                let _ = reply(&response);
            }
            DataRecorderReply::Header => {
                let mut response = protocol.header;
                let count = u32::try_from(self.records.len()).unwrap_or(u32::MAX);
                if let Some(command) = response.get_mut(1) {
                    *command = protocol.header_command;
                }
                if let Some(target) = response.get_mut(2..6) {
                    target.copy_from_slice(&count.to_be_bytes());
                    let _ = reply(&response);
                }
            }
            DataRecorderReply::Data(offset) => {
                let mut response =
                    crate::protocol_buffer::FixedBuffer::<DATA_RESPONSE_CAPACITY>::new();
                response.push(protocol.package_id);
                response.push(protocol.data_command);
                response.push_u32(offset);
                let mut sample_index = usize::try_from(offset).unwrap_or(usize::MAX);
                while response.remaining() >= RECORD_SIZE {
                    let Some(sample) = self.records.get(sample_index) else {
                        break;
                    };
                    response.extend(&sample);
                    sample_index = sample_index.saturating_add(1);
                }
                if !self.records.is_empty() {
                    let _ = reply(response.as_bytes());
                }
            }
        }
    }

    /// Borrow the fixed-record ring and its sample-rate bookkeeping.
    #[must_use]
    pub const fn records(&self) -> &DecimatedRecordRing<S, RECORD_SIZE> {
        &self.records
    }

    /// Mutably borrow the fixed-record ring and its sample-rate bookkeeping.
    pub const fn records_mut(&mut self) -> &mut DecimatedRecordRing<S, RECORD_SIZE> {
        &mut self.records
    }
}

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

#[cfg(any(test, target_arch = "arm"))]
#[cfg(test)]
static DATA_RECORDER_BUFFER_CLAIMED: AtomicBool = AtomicBool::new(false);

/// Exclusive package handle to a validated recorder-firmware RAM region.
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
    #[must_use]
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
    use super::*;

    #[test]
    fn default_ring_cursor_is_empty() {
        assert_eq!(RingCursor::default().len(24), 0);
    }

    #[test]
    fn ring_cursor_preserves_newest_slots_across_capacities_and_wraps() {
        for capacity in 0_usize..=32 {
            for writes in 0..=capacity.saturating_mul(3).saturating_add(1) {
                let mut ring = RingCursor::default();
                for _ in 0..writes {
                    if ring.write_slot(capacity).is_some() {
                        ring.commit_write(capacity);
                    }
                }

                let len = writes.min(capacity);
                assert_eq!(ring.len(capacity), len);
                for index in 0..len {
                    let expected = writes.saturating_sub(len).saturating_add(index) % capacity;
                    assert_eq!(ring.slot_at(index, capacity), Some(expected));
                }
                assert_eq!(ring.slot_at(len, capacity), None);
            }
        }
    }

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
    fn fixed_record_ring_keeps_latest_records_in_oldest_first_order() {
        let mut records = FixedRecordRing::<[u8; 6], 2>::new([0; 6]);
        for record in [[1, 2], [3, 4], [5, 6], [7, 8]] {
            assert!(records.push(&record));
        }

        assert_eq!(records.len(), 3);
        assert_eq!(records.get(0), Some([3, 4]));
        assert_eq!(records.get(1), Some([5, 6]));
        assert_eq!(records.get(2), Some([7, 8]));
        assert_eq!(records.get(3), None);
    }

    #[test]
    fn replacing_optional_record_storage_clears_and_disables_the_ring() {
        let mut records = FixedRecordRing::<Option<[u8; 4]>, 2>::new(Some([0; 4]));
        assert!(records.push(&[1, 2]));

        records.replace_storage(None);

        assert_eq!(records.capacity(), 0);
        assert!(records.is_empty());
        assert!(!records.push(&[3, 4]));
        assert_eq!(records.get(0), None);
    }

    #[test]
    fn decimated_record_ring_records_every_nth_sample_and_reset_restarts_the_count() {
        let mut records =
            DecimatedRecordRing::<[u8; 6], 2>::new([0; 6], NonZeroU16::new(620).unwrap());
        records.set_decimation(NonZeroU8::new(3).unwrap());

        assert!(!records.sample_due());
        assert!(!records.sample_due());
        assert!(records.sample_due());
        assert!(records.push(&[1, 2]));
        assert_eq!(records.get(0), Some([1, 2]));

        assert!(!records.sample_due());
        records.reset();
        assert!(!records.sample_due());
        assert!(!records.sample_due());
        assert!(records.sample_due());
    }

    #[test]
    fn sample_rate_refresh_can_preserve_decimation_while_updating_duration() {
        let mut records =
            DecimatedRecordRing::<[u8; 48], 2>::new([0; 48], NonZeroU16::new(620).unwrap());

        records.configure_sample_rate(SampleRate::from_hertz(48.0), Some(10));
        assert_eq!(records.decimation().get(), 20);
        assert_eq!(records.recording_duration_centiseconds(), 50);

        records.configure_sample_rate(SampleRate::from_hertz(24.0), None);
        assert_eq!(records.decimation().get(), 20);
        assert_eq!(records.recording_duration_centiseconds(), 100);
    }

    #[test]
    fn sample_rate_refresh_recalculates_auto_decimation_until_overridden() {
        let mut records =
            DecimatedRecordRing::<[u8; 48], 2>::new([0; 48], NonZeroU16::new(620).unwrap());

        records.configure_sample_rate(SampleRate::from_hertz(48.0), Some(10));
        assert_eq!(records.decimation().get(), 20);

        records.configure_sample_rate(SampleRate::from_hertz(96.0), Some(10));
        assert_eq!(records.decimation().get(), 40);

        records.set_decimation(NonZeroU8::new(3).unwrap());
        records.configure_sample_rate(SampleRate::from_hertz(48.0), Some(10));
        assert_eq!(records.decimation().get(), 3);
    }

    #[test]
    fn decimation_factor_saturates_instead_of_wrapping() {
        let mut records =
            DecimatedRecordRing::<[u8; 1], 1>::new([0; 1], NonZeroU16::new(256).unwrap());

        records.recalculate_decimation(1);

        assert_eq!(records.decimation().get(), u8::MAX);
    }

    #[test]
    fn package_data_recorder_preserves_the_shared_vesc_request_state_machine() {
        let mut recorder = DataRecorder::<[u8; 12], 4>::new([0; 12], NonZeroU16::new(100).unwrap());

        assert_eq!(
            recorder.flags(),
            DataRecorderFlags::AUTOSTART | DataRecorderFlags::AUTOSTOP
        );
        assert_eq!(
            recorder.handle_request(&[1, 2, 0]),
            DataRecorderReply::Status
        );
        assert_eq!(recorder.flags(), DataRecorderFlags::AUTOSTOP);
        assert_eq!(
            recorder.handle_request(&[1, 1, 1]),
            DataRecorderReply::Status
        );
        assert!(recorder.flags().contains(DataRecorderFlags::RECORDING));

        assert!(recorder.sample([0, 0, 0, 0]));
        assert!(recorder.sample([0, 0, 0, 0]));
        assert_eq!(recorder.records().get(0), Some([0, 0, 0, 1]));
        assert_eq!(recorder.records().get(1), Some([0, 0, 0, 2]));
        assert_eq!(recorder.handle_request(&[2, 1]), DataRecorderReply::Header);
        assert!(!recorder.flags().contains(DataRecorderFlags::RECORDING));
        assert_eq!(
            recorder.handle_request(&[2, 2, 0, 0, 0, 1]),
            DataRecorderReply::Data(1)
        );
        assert_eq!(recorder.handle_request(&[2, 2, 0]), DataRecorderReply::None);
    }

    #[test]
    fn package_data_recorder_frames_standard_status_header_and_data_replies() {
        let mut recorder = DataRecorder::<[u8; 8], 2>::new([0; 8], NonZeroU16::new(100).unwrap());
        let protocol = DataRecorderProtocol::<7, 11>::new(101, 41, 42, 43, [101, 0, 0, 0, 0, 0, 9]);
        recorder.start();
        assert!(recorder.records_mut().push(&[0, 1]));

        let mut replies = std::vec::Vec::new();
        for request in [&[1, 0][..], &[2, 1], &[2, 2, 0, 0, 0, 0]] {
            recorder.reply_to_request(request, &protocol, None, &mut |bytes| {
                replies.push(bytes.to_vec());
                true
            });
        }

        assert_eq!(replies[0], [101, 41, 1, 0b111, 1, 0, 4]);
        assert_eq!(replies[1], [101, 42, 0, 0, 0, 1, 9]);
        assert_eq!(replies[2], [101, 43, 0, 0, 0, 0, 0, 1]);
    }

    #[test]
    fn package_data_recorder_omits_unavailable_and_empty_data_replies() {
        let protocol = DataRecorderProtocol::<6, 8>::new(101, 41, 42, 43, [101, 0, 0, 0, 0, 0]);
        let mut recorder =
            DataRecorder::<Option<[u8; 2]>, 2>::new(None, NonZeroU16::new(100).unwrap());
        let mut replies = std::vec::Vec::new();

        recorder.reply_to_request(&[1, 0], &protocol, Some(1), &mut |bytes| {
            replies.push(bytes.to_vec());
            true
        });
        recorder.replace_storage(Some([0; 2]));
        recorder.reply_to_request(&[2, 2, 0, 0, 0, 0], &protocol, None, &mut |bytes| {
            replies.push(bytes.to_vec());
            true
        });

        assert_eq!(replies, [[101, 41, 0, 0b110, 1, 0, 1]]);
    }

    #[test]
    fn package_data_recorder_handles_32_bit_timestamp_rollover() {
        let mut recorder = DataRecorder::<[u8; 24], 4>::new([0; 24], NonZeroU16::new(100).unwrap());
        recorder.start();

        assert!(recorder.sample((u32::MAX - 2).to_be_bytes()));
        assert!(recorder.sample(u32::MAX.to_be_bytes()));
        assert!(recorder.sample(0_u32.to_be_bytes()));
        assert!(recorder.sample(5_u32.to_be_bytes()));
        // Duplicate or slightly older timestamps after wrap advance by one tick.
        assert!(recorder.sample(5_u32.to_be_bytes()));
        assert!(recorder.sample(u32::MAX.to_be_bytes()));

        assert_eq!(
            recorder.records().get(0),
            Some((u32::MAX - 2).to_be_bytes())
        );
        assert_eq!(recorder.records().get(1), Some(u32::MAX.to_be_bytes()));
        assert_eq!(recorder.records().get(2), Some(0_u32.to_be_bytes()));
        assert_eq!(recorder.records().get(3), Some(5_u32.to_be_bytes()));
        assert_eq!(recorder.records().get(4), Some(6_u32.to_be_bytes()));
        assert_eq!(recorder.records().get(5), Some(7_u32.to_be_bytes()));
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
    fn sample_raw_preserves_little_endian_bytes_across_wrap_around() {
        let mut recorder = DataRecorder::<[u8; 16], 8>::new([0; 16], NonZeroU16::new(500).unwrap());
        assert!(!recorder.sample_raw([1, 2, 3, 4, 5, 6, 7, 8]));

        recorder.start();
        // Leading LE u32 timestamps including 0, non-monotonic, and wrap-around must stay verbatim.
        let s0 = [0x00, 0x00, 0x00, 0x00, 0xaa, 0xbb, 0xcc, 0xdd];
        let s1 = [0x01, 0x00, 0x00, 0x00, 0x11, 0x22, 0x33, 0x44];
        let s2 = [0x00, 0x00, 0x00, 0x00, 0x55, 0x66, 0x77, 0x88];
        assert!(recorder.sample_raw(s0));
        assert!(recorder.sample_raw(s1));
        assert!(recorder.sample_raw(s2));

        assert_eq!(recorder.records().len(), 2);
        assert_eq!(recorder.records().get(0), Some(s1));
        assert_eq!(recorder.records().get(1), Some(s2));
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
