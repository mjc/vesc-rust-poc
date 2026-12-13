use crate::{FirmwareFault, FirmwareFaultWireCode, RingCursor, TimestampTicks};

/// Primary alert identifier used for firmware faults in [`FirmwareFaultHistory`].
pub const FIRMWARE_FAULT_ALERT_ID: u8 = 1;

/// One firmware-fault or named-alert transition retained in chronological history.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareFaultRecord {
    /// Firmware timestamp at which the transition was observed.
    pub timestamp: TimestampTicks,
    /// Alert stream identifier (`1` for firmware faults).
    pub id: u8,
    /// Whether this record activates or clears an alert.
    pub active: bool,
    /// Firmware wire code, or zero for a clear or non-firmware alert transition.
    pub code: FirmwareFaultWireCode,
}

/// Current firmware-fault / alert state plus a bounded transition history.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareFaultHistory<const N: usize> {
    active_alert_mask: u32,
    code: FirmwareFaultWireCode,
    fatal: bool,
    records: [Option<FirmwareFaultRecord>; N],
    ring: RingCursor,
}

impl<const N: usize> Default for FirmwareFaultHistory<N> {
    fn default() -> Self {
        Self {
            active_alert_mask: 0,
            code: FirmwareFaultWireCode::from_wire_code(0),
            fatal: false,
            records: [None; N],
            ring: RingCursor::default(),
        }
    }
}

const fn alert_mask(id: u8) -> u32 {
    match id.checked_sub(1) {
        Some(shift) if shift < 32 => 1_u32.wrapping_shl(shift as u32),
        _ => 0,
    }
}

impl<const N: usize> FirmwareFaultHistory<N> {
    /// Observe one firmware fault and retain only transitions or code changes.
    pub fn update(
        &mut self,
        fault: FirmwareFault,
        timestamp: TimestampTicks,
        persistent_fatal: bool,
    ) {
        let (active, code) = fault.active_and_wire_code();
        let was_active = self.firmware_fault_active();
        if active && (!was_active || code != self.code) {
            self.push(FirmwareFaultRecord {
                timestamp,
                id: FIRMWARE_FAULT_ALERT_ID,
                active: true,
                code,
            });
        } else if was_active && !active {
            self.push(FirmwareFaultRecord {
                timestamp,
                id: FIRMWARE_FAULT_ALERT_ID,
                active: false,
                code: FirmwareFaultWireCode::from_wire_code(0),
            });
        }

        let mask = alert_mask(FIRMWARE_FAULT_ALERT_ID);
        if active {
            self.active_alert_mask |= mask;
            self.code = code;
        } else {
            self.active_alert_mask &= !mask;
            self.code = FirmwareFaultWireCode::from_wire_code(0);
        }
        self.fatal = active || (persistent_fatal && self.fatal);
    }

    /// Update one named alert bit (2..=32; ID 1 is reserved for firmware faults) and retain chronological transitions.
    pub fn record_alert(&mut self, id: u8, active: bool, timestamp: TimestampTicks) {
        let mask = alert_mask(id);
        if id <= FIRMWARE_FAULT_ALERT_ID || mask == 0 {
            return;
        }
        let was_active = self.active_alert_mask & mask != 0;
        if active && !was_active {
            self.active_alert_mask |= mask;
            self.push(FirmwareFaultRecord {
                timestamp,
                id,
                active: true,
                code: FirmwareFaultWireCode::from_wire_code(0),
            });
        } else if was_active && !active {
            self.active_alert_mask &= !mask;
            self.push(FirmwareFaultRecord {
                timestamp,
                id,
                active: false,
                code: FirmwareFaultWireCode::from_wire_code(0),
            });
        }
    }

    /// Clear the retained fatal latch without changing current fault state.
    pub fn clear_fatal(&mut self) {
        self.fatal = false;
    }

    /// Return the bitmask of currently active alert identifiers.
    #[must_use]
    pub const fn active_alert_mask(&self) -> u32 {
        self.active_alert_mask
    }

    /// Return whether alert identifier `id` (1..=32) is currently active.
    #[must_use]
    pub const fn is_alert_active(&self, id: u8) -> bool {
        self.active_alert_mask & alert_mask(id) != 0
    }

    /// Return whether a firmware fault is currently active.
    #[must_use]
    pub const fn firmware_fault_active(&self) -> bool {
        self.is_alert_active(FIRMWARE_FAULT_ALERT_ID)
    }

    /// Return the active firmware wire code, or zero when clear.
    #[must_use]
    pub const fn firmware_fault_code(&self) -> FirmwareFaultWireCode {
        self.code
    }

    /// Return whether the fatal latch is set.
    #[must_use]
    pub const fn fatal_error(&self) -> bool {
        self.fatal
    }

    /// Visit all retained records, oldest first.
    pub fn for_each_record(&self, mut visit: impl FnMut(FirmwareFaultRecord) -> bool) {
        for logical_index in 0..self.ring.len(N) {
            let Some(record) = self
                .ring
                .slot_at(logical_index, N)
                .and_then(|slot| self.records.get(slot))
                .copied()
                .flatten()
            else {
                continue;
            };
            if !visit(record) {
                break;
            }
        }
    }

    /// Visit retained records newer than `since`, oldest first.
    pub fn for_each_record_since(
        &self,
        since: TimestampTicks,
        mut visit: impl FnMut(FirmwareFaultRecord) -> bool,
    ) {
        self.for_each_record(|record| !record.timestamp.is_after(since) || visit(record));
    }

    fn push(&mut self, record: FirmwareFaultRecord) {
        let Some(slot) = self.ring.write_slot(N) else {
            return;
        };
        if let Some(target) = self.records.get_mut(slot) {
            *target = Some(record);
            self.ring.commit_write(N);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{FirmwareFaultHistory, FirmwareFaultRecord};
    use crate::{FirmwareFault, FirmwareFaultId, TimestampTicks};
    use std::vec::Vec;

    fn records<const N: usize>(history: &FirmwareFaultHistory<N>) -> Vec<FirmwareFaultRecord> {
        let mut records = Vec::new();
        history.for_each_record_since(TimestampTicks::from_ticks(0), |record| {
            records.push(record);
            true
        });
        records
    }

    #[test]
    fn records_transitions_and_code_changes_only() {
        let mut history = FirmwareFaultHistory::<4>::default();
        let first = FirmwareFault::Active(FirmwareFaultId::AbsoluteOverCurrent);
        let second = FirmwareFault::Active(FirmwareFaultId::OverTemperatureMotor);
        history.update(first, TimestampTicks::from_ticks(1), true);
        history.update(first, TimestampTicks::from_ticks(2), true);
        history.update(second, TimestampTicks::from_ticks(3), true);
        history.update(FirmwareFault::None, TimestampTicks::from_ticks(4), true);

        let records = records(&history);
        assert_eq!(records.len(), 3);
        assert!(records[0].active);
        assert_ne!(records[0].code, records[1].code);
        assert!(!records[2].active);
    }

    #[test]
    fn bounded_history_retains_latest_records_in_order() {
        let mut history = FirmwareFaultHistory::<2>::default();
        for (tick, fault) in [
            FirmwareFault::Active(FirmwareFaultId::AbsoluteOverCurrent),
            FirmwareFault::Active(FirmwareFaultId::OverTemperatureMotor),
            FirmwareFault::None,
        ]
        .into_iter()
        .enumerate()
        {
            let timestamp = u32::try_from(tick + 1).expect("three ticks fit");
            history.update(fault, TimestampTicks::from_ticks(timestamp), true);
        }
        let records = records(&history);
        assert_eq!(records.len(), 2);
        assert_eq!(records[0].timestamp, TimestampTicks::from_ticks(2));
        assert_eq!(records[1].timestamp, TimestampTicks::from_ticks(3));
    }

    #[test]
    fn fatal_latch_obeys_persistence_and_explicit_clear() {
        let mut history = FirmwareFaultHistory::<0>::default();
        history.update(
            FirmwareFault::Active(FirmwareFaultId::AbsoluteOverCurrent),
            TimestampTicks::from_ticks(1),
            true,
        );
        history.update(FirmwareFault::None, TimestampTicks::from_ticks(2), true);
        assert!(history.fatal_error());
        history.clear_fatal();
        assert!(!history.fatal_error());
        assert!(!history.firmware_fault_active());
    }

    #[test]
    fn named_alerts_interleave_chronologically_and_update_mask() {
        let mut history = FirmwareFaultHistory::<4>::default();
        history.record_alert(1, true, TimestampTicks::from_ticks(5));
        assert_eq!(history.active_alert_mask(), 0);
        assert!(!history.firmware_fault_active());

        history.update(
            FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet),
            TimestampTicks::from_ticks(10),
            false,
        );
        history.record_alert(2, true, TimestampTicks::from_ticks(20));
        history.record_alert(2, true, TimestampTicks::from_ticks(25));
        assert_eq!(history.active_alert_mask(), 0b11);
        assert!(history.is_alert_active(1));
        assert!(history.is_alert_active(2));

        history.record_alert(2, false, TimestampTicks::from_ticks(30));
        assert_eq!(history.active_alert_mask(), 0b01);

        let recorded = records(&history);
        assert_eq!(recorded.len(), 3);
        assert_eq!((recorded[0].id, recorded[0].active), (1, true));
        assert_eq!((recorded[1].id, recorded[1].active), (2, true));
        assert_eq!((recorded[2].id, recorded[2].active), (2, false));
    }

    #[test]
    fn record_alert_ignores_out_of_range_ids_without_evicting_history() {
        let mut history = FirmwareFaultHistory::<2>::default();
        history.update(
            FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet),
            TimestampTicks::from_ticks(1),
            false,
        );
        history.record_alert(2, true, TimestampTicks::from_ticks(2));
        let baseline_mask = history.active_alert_mask();
        let baseline_records = records(&history);

        for invalid_id in [0, 1, 33, u8::MAX] {
            history.record_alert(invalid_id, true, TimestampTicks::from_ticks(10));
            history.record_alert(invalid_id, false, TimestampTicks::from_ticks(11));
        }

        assert_eq!(history.active_alert_mask(), baseline_mask);
        assert_eq!(records(&history), baseline_records);
    }

    #[test]
    fn for_each_record_since_handles_32_bit_timestamp_rollover() {
        let mut history = FirmwareFaultHistory::<4>::default();
        history.record_alert(2, true, TimestampTicks::from_ticks(u32::MAX - 5));
        history.record_alert(2, false, TimestampTicks::from_ticks(u32::MAX));
        history.record_alert(3, true, TimestampTicks::from_ticks(0));
        history.record_alert(3, false, TimestampTicks::from_ticks(5));

        let mut after_pre_wrap = Vec::new();
        history.for_each_record_since(TimestampTicks::from_ticks(u32::MAX - 2), |record| {
            after_pre_wrap.push(record.timestamp);
            true
        });
        assert_eq!(
            after_pre_wrap,
            [
                TimestampTicks::from_ticks(u32::MAX),
                TimestampTicks::from_ticks(0),
                TimestampTicks::from_ticks(5),
            ]
        );

        let mut after_max = Vec::new();
        history.for_each_record_since(TimestampTicks::from_ticks(u32::MAX), |record| {
            after_max.push(record.timestamp);
            true
        });
        assert_eq!(
            after_max,
            [TimestampTicks::from_ticks(0), TimestampTicks::from_ticks(5)]
        );

        let mut after_zero = Vec::new();
        history.for_each_record_since(TimestampTicks::from_ticks(0), |record| {
            after_zero.push(record.timestamp);
            true
        });
        assert_eq!(after_zero, [TimestampTicks::from_ticks(5)]);

        let mut all_records = Vec::new();
        history.for_each_record(|record| {
            all_records.push(record.timestamp);
            true
        });
        assert_eq!(
            all_records,
            [
                TimestampTicks::from_ticks(u32::MAX - 5),
                TimestampTicks::from_ticks(u32::MAX),
                TimestampTicks::from_ticks(0),
                TimestampTicks::from_ticks(5),
            ]
        );
    }
}
