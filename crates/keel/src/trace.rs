//! Fixed storage allocated once at package start. The IMU producer never waits
//! on BLE. Only frozen, disarmed captures can be paged out, oldest row first.
extern crate alloc;
use self::alloc::vec::Vec;
use super::wire::{TraceRow, TraceSummaryReply};
use super::{PackageStartError, Reading};
use vesc_protocol::buffer::saturating_trunc_f32_to_i16 as quantize;
use vescpkg_rs::{FirmwareDataRecorderBuffer, FixedRecordRing, FixedRecordStorage};

const CAPACITY: usize = 448;

enum Storage {
    Heap(Vec<u8>),
    Recorder(FirmwareDataRecorderBuffer),
}

impl FixedRecordStorage for Storage {
    fn len(&self) -> usize {
        match self {
            Self::Heap(bytes) => bytes.len(),
            Self::Recorder(buffer) => (buffer.len() / ROW_BYTES).min(u16::MAX as usize) * ROW_BYTES,
        }
    }

    fn write(&mut self, offset: usize, row: &[u8]) -> bool {
        match self {
            Self::Heap(bytes) => offset
                .checked_add(row.len())
                .and_then(|end| bytes.get_mut(offset..end))
                .is_some_and(|target| {
                    crate::copy_bytes(target, 0, row);
                    true
                }),
            Self::Recorder(buffer) => buffer.write(offset, row),
        }
    }

    fn read(&self, offset: usize, row: &mut [u8]) -> bool {
        match self {
            Self::Heap(bytes) => offset
                .checked_add(row.len())
                .and_then(|end| bytes.get(offset..end))
                .is_some_and(|source| {
                    crate::copy_bytes(row, 0, source);
                    true
                }),
            Self::Recorder(buffer) => buffer.read(offset, row),
        }
    }
}

const ROW_BYTES: usize = 24;

#[derive(Default)]
pub(super) struct Trace {
    records: Option<FixedRecordRing<Storage, ROW_BYTES>>,
    id: u32,
    frozen: bool,
    stop: Option<u8>,
}

impl Trace {
    #[allow(dead_code)]
    pub fn new() -> Result<Self, PackageStartError> {
        Self::new_with_recorder(None)
    }

    pub(super) fn new_with_recorder(
        recorder: Option<FirmwareDataRecorderBuffer>,
    ) -> Result<Self, PackageStartError> {
        let mut trace = Self::default();
        trace.attach_recorder(recorder)?;
        Ok(trace)
    }

    pub(super) fn attach_recorder(
        &mut self,
        recorder: Option<FirmwareDataRecorderBuffer>,
    ) -> Result<(), PackageStartError> {
        if recorder.as_ref().is_some_and(|buf| buf.len() >= ROW_BYTES) {
            self.records = recorder.map(|buffer| FixedRecordRing::new(Storage::Recorder(buffer)));
        } else {
            drop(recorder);
            let mut rows = Vec::new();
            rows.try_reserve_exact(CAPACITY * ROW_BYTES)
                .map_err(|_| PackageStartError::AllocationFailed)?;
            rows.resize(CAPACITY * ROW_BYTES, 0);
            self.records = Some(FixedRecordRing::new(Storage::Heap(rows)));
        }
        self.reset();
        Ok(())
    }

    pub fn reset(&mut self) {
        if let Some(records) = self.records.as_mut() {
            records.clear();
        }
        self.frozen = false;
        self.stop = None;
    }

    pub fn frozen(&self) -> bool {
        self.frozen
    }

    pub fn freeze(&mut self, stop: Option<u8>) {
        if !self.frozen {
            self.id = self.id.wrapping_add(1);
            self.frozen = true;
            self.stop = stop;
        }
    }

    pub fn record(&mut self, r: Reading, previous: Option<(u32, f32)>) {
        let Some(records) = self.records.as_mut() else {
            return;
        };
        let s = r.frame.sample;
        let time = r.frame.acquired_us;
        let (age, amps) = previous.map_or((u16::MAX, 0.), |(issued, amps)| {
            (
                u16::try_from(time.wrapping_sub(issued))
                    .unwrap_or(u16::MAX - 1)
                    .min(u16::MAX - 1),
                amps,
            )
        });
        let row = TraceRow {
            time_us: time,
            period_us: quantize(s.dt * 1e6),
            command_age_us: age,
            pitch: quantize(s.pitch * 10_000.),
            rate: quantize(s.rate * 1_000.),
            speed: quantize(s.speed * 1_000.),
            erpm: quantize(r.erpm),
            iq: quantize(s.iq * 200.),
            amps: quantize(amps * 200.),
            adc0: quantize(r.adc[0] * 1000.),
            adc1: quantize(r.adc[1] * 1000.),
        }
        .to_wire_bytes();
        let _ = records.push(&row);
    }

    // 06 freezes a passive snapshot or returns the existing stop. 07 reads
    // two rows. 08 resumes passive capture only for the specified snapshot.
    pub fn packet(&mut self, action: &[u8]) -> Option<[u8; 64]> {
        let index = match *action {
            [6] => {
                self.freeze(None);
                0
            }
            [7, a, b, c, d, lo, hi]
                if self.frozen && u32::from_le_bytes([a, b, c, d]) == self.id =>
            {
                let offset = u16::from_le_bytes([lo, hi]);
                if usize::from(offset) >= self.records.as_ref()?.len() {
                    return None;
                }
                offset
            }
            [8, a, b, c, d] if self.frozen && u32::from_le_bytes([a, b, c, d]) == self.id => {
                self.reset();
                let mut ack = [0; 64];
                crate::copy_bytes(&mut ack, 0, b"KEEL\x02\x08");
                crate::copy_bytes(&mut ack, 8, &self.id.to_le_bytes());
                return Some(ack);
            }
            _ => return None,
        };
        let records = self.records.as_ref()?;
        let mut rows = [0; 48];
        for i in usize::from(index)..usize::from(index) + 2 {
            if i < records.len() {
                let mut row = [0; ROW_BYTES];
                if !records.read_into(i, &mut row) {
                    return None;
                }
                let start = (i - usize::from(index)) * ROW_BYTES;
                crate::copy_bytes(&mut rows, start, &row);
            }
        }
        let reply = TraceSummaryReply {
            stopped: self.stop.is_some(),
            stop: self.stop.unwrap_or(0),
            id: self.id,
            row_count: u16::try_from(records.len()).ok()?,
            offset: index,
            rows,
        };
        let mut out = [0; 64];
        reply.encode(&mut out)?;
        Some(out)
    }
}
