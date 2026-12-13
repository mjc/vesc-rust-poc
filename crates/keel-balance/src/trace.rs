//! Fixed storage allocated once at package start. The IMU producer never waits
//! on BLE. Only frozen, disarmed captures can be paged out, oldest row first.
extern crate alloc;
use self::alloc::vec::Vec;
use super::{PackageStartError, Reading};
use vesc_protocol::buffer::{LeWriter, saturating_trunc_f32_to_i16 as quantize};
use vescpkg_rs::{FirmwareDataRecorderBuffer, RingCursor};

const CAPACITY: usize = 448;
type Row = [u8; 24];

enum Storage {
    Heap(Vec<Row>),
    Recorder(FirmwareDataRecorderBuffer),
}

impl Storage {
    fn capacity(&self) -> usize {
        match self {
            Self::Heap(rows) => rows.len(),
            Self::Recorder(buffer) => (buffer.len() / ROW_BYTES).min(u16::MAX as usize),
        }
    }

    fn write(&mut self, slot: usize, row: &Row) -> bool {
        match self {
            Self::Heap(rows) => rows.get_mut(slot).is_some_and(|target| {
                *target = *row;
                true
            }),
            Self::Recorder(buffer) => buffer.write(slot * ROW_BYTES, row),
        }
    }

    fn read(&self, slot: usize, row: &mut Row) -> bool {
        match self {
            Self::Heap(rows) => rows.get(slot).is_some_and(|source| {
                *row = *source;
                true
            }),
            Self::Recorder(buffer) => buffer.read(slot * ROW_BYTES, row),
        }
    }
}

const ROW_BYTES: usize = 24;

#[derive(Default)]
pub(super) struct Trace {
    storage: Option<Storage>,
    cursor: RingCursor,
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
            self.storage = recorder.map(Storage::Recorder);
        } else {
            drop(recorder);
            let mut rows = Vec::new();
            rows.try_reserve_exact(CAPACITY)
                .map_err(|_| PackageStartError::AllocationFailed)?;
            rows.resize(CAPACITY, [0; ROW_BYTES]);
            self.storage = Some(Storage::Heap(rows));
        }
        self.reset();
        Ok(())
    }

    pub fn reset(&mut self) {
        self.cursor.clear();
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
        let Some(storage) = self.storage.as_mut() else {
            return;
        };
        let capacity = storage.capacity();
        let Some(slot) = self.cursor.write_slot(capacity) else {
            return;
        };
        let mut row = [0; ROW_BYTES];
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
        let mut w = LeWriter::new(&mut row);
        if w.write_u32(time).is_err()
            || w.write_i16(quantize(s.dt * 1e6)).is_err()
            || w.write_u16(age).is_err()
        {
            return;
        }
        for value in [
            s.pitch * 10_000.,
            s.rate * 1_000.,
            s.speed * 1_000.,
            r.erpm,
            s.iq * 200.,
            amps * 200.,
            r.adc[0] * 1000.,
            r.adc[1] * 1000.,
        ] {
            if w.write_i16(quantize(value)).is_err() {
                return;
            }
        }
        if storage.write(slot, &row) {
            self.cursor.commit_write(capacity);
        }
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
                let capacity = self.storage.as_ref()?.capacity();
                if usize::from(offset) >= self.cursor.len(capacity) {
                    return None;
                }
                offset
            }
            [8, a, b, c, d] if self.frozen && u32::from_le_bytes([a, b, c, d]) == self.id => {
                self.reset();
                let mut ack = [0; 64];
                ack[..6].copy_from_slice(b"KEEL\x02\x08");
                ack[8..12].copy_from_slice(&self.id.to_le_bytes());
                return Some(ack);
            }
            _ => return None,
        };
        let mut out = [0; 64];
        let mut w = LeWriter::new(&mut out);
        w.write_bytes(b"KEEL\x02\x06").ok()?;
        w.write_u8(u8::from(self.stop.is_some())).ok()?;
        w.write_u8(self.stop.unwrap_or(0)).ok()?;
        w.write_u32(self.id).ok()?;
        let storage = self.storage.as_ref()?;
        let capacity = storage.capacity();
        w.write_u16(u16::try_from(self.cursor.len(capacity)).ok()?)
            .ok()?;
        w.write_u16(index).ok()?;
        for i in usize::from(index)..usize::from(index) + 2 {
            if let Some(slot) = self.cursor.slot_at(i, capacity) {
                let mut row = [0; ROW_BYTES];
                if !storage.read(slot, &mut row) {
                    return None;
                }
                w.write_bytes(&row).ok()?;
            }
        }
        Some(out)
    }
}
