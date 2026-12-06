use super::FloatOutBoyPackageState;
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use vescpkg_rs::prelude::{FirmwareFaultWireCode, TimestampTicks};
use vescpkg_rs::{MotorTelemetry, PacketWriter};

#[cfg(test)]
pub(in crate::package) const ALERTS_RESPONSE_CAPACITY: usize = 511;
pub(super) const IMU_TIMEOUT_ALERT_ID: u8 = 2;
const FAULT_NAME_MAX_BYTES: usize = 50;
const FAULT_NAME_PREFIX_BYTES: usize = 11;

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
    writer: &mut PacketWriter<'_>,
) {
    let since = match payload {
        [a, b, c, d, ..] => TimestampTicks::from_ticks(u32::from_be_bytes([*a, *b, *c, *d])),
        _ => TimestampTicks::from_ticks(0),
    };
    writer.push_u8(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
    writer.push_u8(FloatOutBoyAppDataCommand::AlertsList.id());
    writer.push_u32_be(history.active_alert_mask());
    writer.push_u32_be(0);
    let fault = history.firmware_fault_code();
    writer.push_u8(fault.wire_code());
    push_fault_name(writer, telemetry, fault);
    let count_index = writer.len();
    writer.push_u8(0);
    let mut count = 0_u8;
    history.for_each_record_since(since, |record| {
        if writer.remaining() < 58 {
            return false;
        }
        writer.push_u32_be(record.timestamp.as_ticks());
        writer.push_u8(record.id);
        writer.push_u8(u8::from(record.active));
        writer.push_u8(record.code.wire_code());
        push_fault_name(writer, telemetry, record.code);
        count = count.saturating_add(1);
        true
    });
    writer.set_u8(count_index, count);
}

fn push_fault_name(
    packet: &mut PacketWriter<'_>,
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
    packet.push_u8(u8::try_from(name.len()).unwrap_or(u8::MAX));
    packet.extend_from_slice(name);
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
