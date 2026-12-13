//! Fixed storage allocated once at package start. The IMU producer never waits
//! on BLE. Only frozen, disarmed captures can be paged out, oldest row first.
extern crate alloc;
use self::alloc::vec::Vec;
use super::{PackageStartError, Reading};
use vesc_protocol::buffer::{LeWriter, saturating_trunc_f32_to_i16 as quantize};
use vescpkg_rs::RingCursor;

const CAPACITY: usize = 448;
type Row = [u8; 24];

#[derive(Default)]
pub(super) struct Trace {
    rows: Vec<Row>,
    cursor: RingCursor,
    id: u32,
    frozen: bool,
    stop: Option<u8>,
}

impl Trace {
    pub fn new() -> Result<Self, PackageStartError> {
        let mut rows = Vec::new();
        rows.try_reserve_exact(CAPACITY)
            .map_err(|_| PackageStartError::AllocationFailed)?;
        rows.resize(CAPACITY, [0; 24]);
        Ok(Self {
            rows,
            ..Self::default()
        })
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
        let Some(row) = self
            .cursor
            .write_slot(CAPACITY)
            .and_then(|slot| self.rows.get_mut(slot))
        else {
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
        let mut w = LeWriter::new(row);
        if w.write_u32(time).is_err()
            || w.write_i16(quantize(s.dt * 1e6)).is_err()
            || w.write_u16(age).is_err()
        {
            return;
        }
        for value in [
            s.pitch * 100_000.,
            s.rate * 10_000.,
            s.speed * 10_000.,
            r.erpm * 10.,
            s.iq * 1000.,
            amps * 1000.,
            r.adc[0] * 1000.,
            r.adc[1] * 1000.,
        ] {
            if w.write_i16(quantize(value)).is_err() {
                return;
            }
        }
        self.cursor.commit_write(CAPACITY);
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
                if usize::from(offset) >= self.cursor.len(CAPACITY) {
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
        w.write_u16(u16::try_from(self.cursor.len(CAPACITY)).ok()?)
            .ok()?;
        w.write_u16(index).ok()?;
        for i in usize::from(index)..usize::from(index) + 2 {
            if let Some(slot) = self.cursor.slot_at(i, CAPACITY) {
                w.write_bytes(self.rows.get(slot)?).ok()?;
            }
        }
        Some(out)
    }
}
