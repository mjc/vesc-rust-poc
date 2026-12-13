use super::FloatOutBoyPacket;
use super::realtime::{
    FLOAT_OUT_BOY_REALTIME_DATA_ITEMS, FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, counted_item_ids_len,
    write_counted_item_ids,
};
use super::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use vescpkg_rs::prelude::SYSTEM_TICK_RATE_HZ;

// Float Out Boy v1.2.1 `cmd_info` writes this version-2 response shape at
// `third_party/float-out-boy/src/main.c:2070-2139`.
/// Length of the FOB version-2 package-info response.
pub const FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN: usize = 60;
// The pinned cutoff writes this counted realtime-data ID-list packet.
/// Length of the FOB realtime-data ID-list response.
pub const FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN: usize = 2
    + counted_item_ids_len(&FLOAT_OUT_BOY_REALTIME_DATA_ITEMS)
    + counted_item_ids_len(&FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS);

const FLOAT_OUT_BOY_PACKAGE_NAME: &[u8] = b"Float Out Boy";
const FLOAT_OUT_BOY_VERSION_SUFFIX: &[u8] = b"";
const FLOAT_OUT_BOY_MAJOR_VERSION: u8 = 0;
const FLOAT_OUT_BOY_MINOR_VERSION: u8 = 1;
const FLOAT_OUT_BOY_PATCH_VERSION: u8 = 0;
const FLOAT_OUT_BOY_BUILD_NUMBER: u8 = 0;
const FLOAT_OUT_BOY_GIT_HASH: u32 = 0x0ef6_e99d;
const FLOAT_OUT_BOY_SYSTEM_TICK_RATE_HZ: u32 = super::truncating_u64_to_u32(SYSTEM_TICK_RATE_HZ);

const fn build_realtime_data_ids_response() -> [u8; FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN] {
    let mut bytes = [0; FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN];
    bytes[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    bytes[1] = FloatOutBoyAppDataCommand::RealtimeDataIds.id();
    let (bytes, cursor) = write_counted_item_ids(bytes, 2, &FLOAT_OUT_BOY_REALTIME_DATA_ITEMS);
    let (bytes, _) = write_counted_item_ids(bytes, cursor, &FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS);
    bytes
}

// Float Out Boy C builds this exact packet in `third_party/float-out-boy/src/main.c:1876-1901`, using the ID
// order from `third_party/float-out-boy/src/rt_data.h:38-66` and counted-string framing from
// `third_party/float-out-boy/src/conf/buffer.c:147-155`. QML reads the same two string lists in
// `ui.qml.in:926-934`.
// Keep the materialized bytes in the loaded extension image so hardware never
// has to dereference string-literal storage.
vescpkg_rs::firmware_section_static!(
    ".text.float_out_boy_realtime_data_ids",
    static FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_BYTES:
        [u8; FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN] = build_realtime_data_ids_response()
);

/// Fixed-capacity FOB package-info response.
pub type FloatOutBoyInfoResponse = FloatOutBoyPacket<FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN>;

#[expect(
    clippy::arithmetic_side_effects,
    clippy::indexing_slicing,
    reason = "const builder populates fixed offsets within the 55-byte info v2 prefix"
)]
const fn build_info_v2_prefix() -> [u8; 55] {
    let mut out = [0_u8; 55];
    out[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    out[1] = FloatOutBoyAppDataCommand::Info.id();
    out[2] = 2;
    let mut i = 0;
    while i < FLOAT_OUT_BOY_PACKAGE_NAME.len() && i < 20 {
        out[4 + i] = FLOAT_OUT_BOY_PACKAGE_NAME[i];
        i += 1;
    }
    out[24] = FLOAT_OUT_BOY_MAJOR_VERSION;
    out[25] = FLOAT_OUT_BOY_MINOR_VERSION;
    out[26] = FLOAT_OUT_BOY_PATCH_VERSION;
    let mut j = 0;
    while j < FLOAT_OUT_BOY_VERSION_SUFFIX.len() && j < 20 {
        out[27 + j] = FLOAT_OUT_BOY_VERSION_SUFFIX[j];
        j += 1;
    }
    let git_hash = FLOAT_OUT_BOY_GIT_HASH.to_be_bytes();
    out[47] = git_hash[0];
    out[48] = git_hash[1];
    out[49] = git_hash[2];
    out[50] = git_hash[3];
    let tick_rate = FLOAT_OUT_BOY_SYSTEM_TICK_RATE_HZ.to_be_bytes();
    out[51] = tick_rate[0];
    out[52] = tick_rate[1];
    out[53] = tick_rate[2];
    out[54] = tick_rate[3];
    out
}

const INFO_V2_PREFIX: [u8; 55] = build_info_v2_prefix();

/// Encode FOB's legacy or version-2 package-info response.
#[must_use]
pub fn encode_float_out_boy_info_response(
    request_payload: &[u8],
    hardware_led_mode: u8,
    internal_leds_operational: bool,
    data_recorder_capable: bool,
    gnss_capable: bool,
) -> FloatOutBoyInfoResponse {
    let version = request_payload.first().copied().unwrap_or(1);
    let mut packet = FloatOutBoyPacket::new();
    if version == 1 {
        let legacy_led_type = if hardware_led_mode & 0x2 == 0 {
            hardware_led_mode
        } else {
            3
        };
        packet.extend(&[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Info.id(),
            FLOAT_OUT_BOY_MAJOR_VERSION * 10 + FLOAT_OUT_BOY_MINOR_VERSION,
            FLOAT_OUT_BOY_BUILD_NUMBER,
            legacy_led_type,
        ]);
        return packet;
    }

    // Unknown versions use the highest known response with flags cleared,
    // matching upstream's `default` arm.
    let flags = match request_payload {
        [2, flags, ..] => *flags,
        _ => 0,
    };
    packet.extend(&INFO_V2_PREFIX);
    let _ = packet.set(3, flags);
    // Upstream derives capabilities from data-recorder, LED config, and GNSS at
    // `third_party/float-out-boy/src/main.c:2462-2478`. Bit 0 is the LED
    // surface, bit 1 is the external LCM surface, and bit 2 is GNSS availability.
    let external_leds_operational = hardware_led_mode & 0x2 != 0;
    let mut capabilities = u32::from(internal_leds_operational || external_leds_operational)
        | (u32::from(external_leds_operational) << 1)
        | (u32::from(gnss_capable) << 2);
    capabilities |= u32::from(data_recorder_capable) << 31;
    packet.extend(&capabilities.to_be_bytes());
    // Upstream currently sends zero `extra_flags` at `third_party/float-out-boy/src/main.c:2134-2135`.
    packet.push(0);
    packet
}

#[inline(never)]
/// Return FOB's counted realtime-data identifier lists.
#[must_use]
pub fn encode_float_out_boy_realtime_data_ids_response()
-> [u8; FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN] {
    // C map: `cmd_realtime_data_ids` builds a local `uint8_t buffer[bufsize]`
    // and sends it with `SEND_APP_DATA` at `third_party/float-out-boy/src/main.c:1876-1901`.
    // Return owned bytes so the firmware copy reads callback-stack storage, not
    // a package static through an extra firmware boundary.
    FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_BYTES
}

#[cfg(test)]
mod tests;
