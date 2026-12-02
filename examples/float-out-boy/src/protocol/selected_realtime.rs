//! Float Out Boy cutoff command 33 mask-selected realtime encoding.

use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_DATA_ITEMS,
    FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, FloatOutBoyAllDataPayloads, FloatOutBoyAppDataCommand,
    FloatOutBoyPacket, FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeDataItem,
    FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimePrecision,
    FloatOutBoyRealtimeSelectedRequest, realtime_value,
};
use vescpkg_rs::GnssSnapshot;

/// Exact maximum size of the cutoff's currently selectable response fields.
pub const FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY: usize = 188;

/// Fixed-capacity command 33 response.
pub type FloatOutBoyRealtimeSelectedResponse =
    FloatOutBoyPacket<FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY>;

const MASK1_EXTRA_FLAGS: u32 = 1 << 0;
const MASK1_STATE_FLAGS: u32 = 1 << 1;
const MASK1_BATTERY_SOC: u32 = 1 << 14;
const MASK1_CONTROL_FREQUENCY: u32 = 1 << 30;
const MASK2_ODOMETER: u32 = 1 << 0;
const MASK2_GNSS_LAT: u32 = 1 << 9;
const MASK2_GNSS_LON: u32 = 1 << 10;
const MASK2_GNSS_LAST_UPDATE: u32 = 1 << 14;

const fn has_bit(mask: u32, bit: u32) -> bool {
    mask & bit != 0
}

fn append_masked_items(
    packet: &mut FloatOutBoyRealtimeSelectedResponse,
    mask: u32,
    start_shift: u32,
    items: &[FloatOutBoyRealtimeDataItem],
    precision: FloatOutBoyRealtimePrecision,
    payloads: &FloatOutBoyAllDataPayloads,
    live: FloatOutBoyRealtimeLiveValues,
) {
    let mut bit = 1_u32.wrapping_shl(start_shift);
    for &item in items {
        if has_bit(mask, bit) {
            precision.push(packet, realtime_value(payloads, item, live));
        }
        bit = bit.wrapping_shl(1);
    }
}

fn append_masked_values(
    packet: &mut FloatOutBoyRealtimeSelectedResponse,
    mask: u32,
    start_shift: u32,
    values: &[f32],
    precision: FloatOutBoyRealtimePrecision,
) {
    let mut bit = 1_u32.wrapping_shl(start_shift);
    for &value in values {
        if has_bit(mask, bit) {
            precision.push(packet, value);
        }
        bit = bit.wrapping_shl(1);
    }
}

/// Encode one cutoff command 33 response.
#[must_use]
pub fn encode_float_out_boy_realtime_selected_response(
    request: FloatOutBoyRealtimeSelectedRequest,
    payloads: &FloatOutBoyAllDataPayloads,
    header: FloatOutBoyRealtimeDataHeader,
    live: FloatOutBoyRealtimeLiveValues,
    gnss: Option<GnssSnapshot>,
) -> FloatOutBoyRealtimeSelectedResponse {
    let mut packet = FloatOutBoyPacket::new();
    packet.push(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
    packet.push(FloatOutBoyAppDataCommand::RealtimeDataSelected.id());
    packet.push(request.control_flags());
    packet.push_u32(request.mask1());
    packet.push_u32(request.mask2());
    packet.push_u32(header.timestamp().as_ticks());
    append_mask1(
        &mut packet,
        request.mask1(),
        request.precision(),
        payloads,
        header,
        live,
    );
    append_mask2(
        &mut packet,
        request.mask2(),
        request.precision(),
        payloads,
        gnss,
    );
    packet
}

fn append_mask1(
    packet: &mut FloatOutBoyRealtimeSelectedResponse,
    mask: u32,
    precision: FloatOutBoyRealtimePrecision,
    payloads: &FloatOutBoyAllDataPayloads,
    header: FloatOutBoyRealtimeDataHeader,
    live: FloatOutBoyRealtimeLiveValues,
) {
    if has_bit(mask, MASK1_EXTRA_FLAGS) {
        packet.push(header.extra_flags_compat());
    }
    if has_bit(mask, MASK1_STATE_FLAGS) {
        packet.push_u32(header.state_flags_compat());
    }
    append_masked_items(
        packet,
        mask,
        6,
        &FLOAT_OUT_BOY_REALTIME_DATA_ITEMS[3..11],
        precision,
        payloads,
        live,
    );
    if has_bit(mask, MASK1_BATTERY_SOC) {
        precision.push(packet, payloads.battery_level().as_fraction());
    }
    append_masked_items(
        packet,
        mask,
        15,
        &FLOAT_OUT_BOY_REALTIME_DATA_ITEMS[11..],
        precision,
        payloads,
        live,
    );
    append_masked_items(
        packet,
        mask,
        23,
        &FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS[..7],
        precision,
        payloads,
        live,
    );
    if has_bit(mask, MASK1_CONTROL_FREQUENCY) {
        precision.push(
            packet,
            realtime_value(
                payloads,
                FloatOutBoyRealtimeDataItem::ControlFrequency,
                live,
            ),
        );
    }
}

fn append_mask2(
    packet: &mut FloatOutBoyRealtimeSelectedResponse,
    mask: u32,
    precision: FloatOutBoyRealtimePrecision,
    payloads: &FloatOutBoyAllDataPayloads,
    gnss: Option<GnssSnapshot>,
) {
    if has_bit(mask, MASK2_ODOMETER) {
        packet.push_u32(super::truncating_u64_to_u32(
            payloads.odometer().as_meters(),
        ));
    }
    append_masked_values(
        packet,
        mask,
        1,
        &[
            payloads.distance_abs().distance().as_meters(),
            payloads.charging_voltage().voltage().as_volts(),
            payloads.charging_current().current().as_amps(),
            payloads.discharged_charge().charge().as_amp_hours(),
            payloads.charged_charge().charge().as_amp_hours(),
            payloads.discharged_energy().energy().as_watt_hours(),
            payloads.charged_energy().energy().as_watt_hours(),
            payloads
                .foc_id_current()
                .map_or(0.0, |current| current.current().as_amps()),
        ],
        precision,
    );
    let Some(gnss) = gnss else { return };
    if has_bit(mask, MASK2_GNSS_LAT) {
        packet.extend(&gnss.latitude().latitude().as_degrees().to_be_bytes());
    }
    if has_bit(mask, MASK2_GNSS_LON) {
        packet.extend(&gnss.longitude().longitude().as_degrees().to_be_bytes());
    }
    append_masked_values(
        packet,
        mask,
        11,
        &[
            gnss.altitude().altitude().as_meters(),
            gnss.speed().speed().as_kilometers_per_hour(),
            gnss.hdop().as_unitless(),
        ],
        precision,
    );
    if has_bit(mask, MASK2_GNSS_LAST_UPDATE) {
        packet.push_u32(gnss.last_update().as_ticks());
    }
}
