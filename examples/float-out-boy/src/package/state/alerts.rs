use super::FloatOutBoyPackageState;
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use vescpkg_rs::MotorTelemetry;
use vescpkg_rs::prelude::{FirmwareFaultWireCode, TimestampTicks};

pub(in crate::package) const ALERTS_RESPONSE_CAPACITY: usize = 511;
pub(super) const IMU_TIMEOUT_ALERT_ID: u8 = 2;
const FAULT_NAME_MAX_BYTES: usize = 50;
const FAULT_NAME_PREFIX_BYTES: usize = 11;

struct AlertsScratch<'a> {
    bytes: &'a mut [u8; ALERTS_RESPONSE_CAPACITY],
    len: usize,
}

impl<'a> AlertsScratch<'a> {
    fn new(bytes: &'a mut [u8; ALERTS_RESPONSE_CAPACITY]) -> Self {
        Self { bytes, len: 0 }
    }

    fn push(&mut self, value: u8) {
        if let Some(slot) = self.bytes.get_mut(self.len) {
            *slot = value;
        }
        self.len = self.len.saturating_add(1);
    }

    fn extend(&mut self, values: &[u8]) {
        for &value in values {
            self.push(value);
        }
    }

    fn push_u32(&mut self, value: u32) {
        self.extend(&value.to_be_bytes());
    }

    fn set(&mut self, index: usize, value: u8) {
        if let Some(slot) = self.bytes.get_mut(index) {
            *slot = value;
        }
    }

    fn remaining(&self) -> usize {
        self.bytes.len().saturating_sub(self.len)
    }

    fn written_len(&self) -> usize {
        self.len.min(self.bytes.len())
    }
}

impl FloatOutBoyPackageState {
    pub(in crate::package) const fn alert_tracker_snapshot(
        &self,
    ) -> vescpkg_rs::FirmwareFaultHistory<20> {
        self.alert_tracker
    }

    pub(in crate::package) fn handle_alerts_control(&mut self, payload: &[u8]) {
        if payload.first() == Some(&1) {
            self.alert_tracker.clear_fatal();
        }
    }
}

pub(in crate::package) fn encode_alerts_list<const N: usize>(
    history: &vescpkg_rs::FirmwareFaultHistory<N>,
    telemetry: &impl MotorTelemetry,
    payload: &[u8],
    buf: &mut [u8; ALERTS_RESPONSE_CAPACITY],
) -> usize {
    let since = match payload {
        [a, b, c, d, ..] => TimestampTicks::from_ticks(u32::from_be_bytes([*a, *b, *c, *d])),
        _ => TimestampTicks::from_ticks(0),
    };
    let mut response = AlertsScratch::new(buf);
    response.push(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
    response.push(FloatOutBoyAppDataCommand::AlertsList.id());
    response.push_u32(history.active_alert_mask());
    response.push_u32(0);
    let fault = history.firmware_fault_code();
    response.push(fault.wire_code());
    push_fault_name(&mut response, telemetry, fault);
    let count_index = response.len;
    response.push(0);
    let mut count = 0_u8;
    let mut append_record = |record: vescpkg_rs::FirmwareFaultRecord| {
        if response.remaining() < 58 {
            return false;
        }
        response.push_u32(record.timestamp.as_ticks());
        response.push(record.id);
        response.push(u8::from(record.active));
        response.push(record.code.wire_code());
        push_fault_name(&mut response, telemetry, record.code);
        count = count.saturating_add(1);
        true
    };
    if since == TimestampTicks::from_ticks(0) {
        // Refloat treats `since == 0` as "all alerts" (`alert.time > 0`). Using
        // `for_each_record` avoids signed wraparound hiding alerts after 2.485 days.
        history.for_each_record(|record| {
            if record.timestamp.as_ticks() == 0 {
                return true;
            }
            append_record(record)
        });
    } else {
        history.for_each_record_since(since, append_record);
    }
    response.set(count_index, count);
    response.written_len()
}

fn push_fault_name(
    packet: &mut AlertsScratch<'_>,
    telemetry: &impl MotorTelemetry,
    code: FirmwareFaultWireCode,
) {
    if code.wire_code() == 0 {
        return;
    }

    let name = bounded_fault_name(
        telemetry
            .firmware_fault_description_for(code)
            .unwrap_or_default()
            .as_bytes(),
    );
    packet.push(u8::try_from(name.len()).unwrap_or(u8::MAX));
    packet.extend(name);
}

fn bounded_fault_name(name: &[u8]) -> &[u8] {
    let name = if name.len() > FAULT_NAME_PREFIX_BYTES && name.first() == Some(&b'F') {
        name.get(FAULT_NAME_PREFIX_BYTES..).unwrap_or(name)
    } else {
        name
    };
    name.get(..FAULT_NAME_MAX_BYTES).unwrap_or(name)
}

#[cfg(test)]
mod tests;
