use vescpkg_rs::RingCursor;
use vescpkg_rs::prelude::{FirmwareFault, FirmwareFaultWireCode, TimestampTicks};

const ALERT_RECORD_CAPACITY: usize = 20;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub(super) enum FloatOutBoyAlertId {
    FwFault = 1,
    ImuTimeout = 2,
}

impl FloatOutBoyAlertId {
    const fn mask(self) -> u32 {
        match self {
            Self::FwFault => 1,
            Self::ImuTimeout => 2,
        }
    }

    const fn wire_id(self) -> u8 {
        match self {
            Self::FwFault => 1,
            Self::ImuTimeout => 2,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct AlertRecord {
    pub(super) timestamp: TimestampTicks,
    pub(super) id: u8,
    pub(super) active: bool,
    pub(super) code: FirmwareFaultWireCode,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct AlertTrackerState {
    active_alert_mask: u32,
    code: FirmwareFaultWireCode,
    fatal: bool,
    records: [Option<AlertRecord>; ALERT_RECORD_CAPACITY],
    ring: RingCursor,
}

impl Default for AlertTrackerState {
    fn default() -> Self {
        Self {
            active_alert_mask: 0,
            code: FirmwareFaultWireCode::from_wire_code(0),
            fatal: false,
            records: [None; ALERT_RECORD_CAPACITY],
            ring: RingCursor::default(),
        }
    }
}

impl AlertTrackerState {
    pub(super) fn update(
        &mut self,
        fault: FirmwareFault,
        timestamp: TimestampTicks,
        persistent_fatal: bool,
    ) {
        let (active, code) = fault.active_and_wire_code();
        let was_active = self.is_alert_active(FloatOutBoyAlertId::FwFault);
        if active && (!was_active || code != self.code) {
            self.push(AlertRecord {
                timestamp,
                id: FloatOutBoyAlertId::FwFault.wire_id(),
                active: true,
                code,
            });
        } else if was_active && !active {
            self.push(AlertRecord {
                timestamp,
                id: FloatOutBoyAlertId::FwFault.wire_id(),
                active: false,
                code: FirmwareFaultWireCode::from_wire_code(0),
            });
        }

        if active {
            self.active_alert_mask |= FloatOutBoyAlertId::FwFault.mask();
            self.code = code;
        } else {
            self.active_alert_mask &= !FloatOutBoyAlertId::FwFault.mask();
            self.code = FirmwareFaultWireCode::from_wire_code(0);
        }
        self.fatal = active || (persistent_fatal && self.fatal);
    }

    pub(super) fn set_imu_timeout(&mut self, active: bool, timestamp: TimestampTicks) {
        let mask = FloatOutBoyAlertId::ImuTimeout.mask();
        let was_active = self.active_alert_mask & mask != 0;
        if active == was_active {
            return;
        }
        if active {
            self.active_alert_mask |= mask;
        } else {
            self.active_alert_mask &= !mask;
        }
        self.push(AlertRecord {
            timestamp,
            id: FloatOutBoyAlertId::ImuTimeout.wire_id(),
            active,
            code: FirmwareFaultWireCode::from_wire_code(0),
        });
    }

    pub(super) fn clear_fatal(&mut self) {
        self.fatal = false;
    }

    #[must_use]
    pub(super) const fn active_alert_mask(&self) -> u32 {
        self.active_alert_mask
    }

    #[must_use]
    pub(super) const fn is_alert_active(&self, id: FloatOutBoyAlertId) -> bool {
        self.active_alert_mask & id.mask() != 0
    }

    #[must_use]
    pub(super) const fn firmware_fault_active(&self) -> bool {
        self.is_alert_active(FloatOutBoyAlertId::FwFault)
    }

    #[must_use]
    pub(super) const fn firmware_fault_code(&self) -> FirmwareFaultWireCode {
        self.code
    }

    #[must_use]
    pub(super) const fn fatal_error(&self) -> bool {
        self.fatal
    }

    pub(super) fn for_each_record_since(
        &self,
        since: TimestampTicks,
        mut visit: impl FnMut(AlertRecord) -> bool,
    ) {
        for logical_index in 0..self.ring.len(ALERT_RECORD_CAPACITY) {
            let Some(record) = self
                .ring
                .slot_at(logical_index, ALERT_RECORD_CAPACITY)
                .and_then(|slot| self.records.get(slot))
                .copied()
                .flatten()
            else {
                continue;
            };
            if record.timestamp > since && !visit(record) {
                break;
            }
        }
    }

    fn push(&mut self, record: AlertRecord) {
        let Some(slot) = self.ring.write_slot(ALERT_RECORD_CAPACITY) else {
            return;
        };
        if let Some(target) = self.records.get_mut(slot) {
            *target = Some(record);
            self.ring.commit_write(ALERT_RECORD_CAPACITY);
        }
    }
}

#[cfg(test)]
mod tests;
