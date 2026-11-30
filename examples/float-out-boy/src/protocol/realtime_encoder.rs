use super::all_data::push_compat_state_and_switch_bytes;
use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_DATA_ITEMS,
    FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, FloatOutBoyAllDataPayloads, FloatOutBoyAppDataCommand,
    FloatOutBoyChargingState, FloatOutBoyPacket, FloatOutBoyRealtimeDataHeader,
    FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeTail, FloatOutBoyRunState,
    degrees as float_out_boy_degrees, realtime_value,
};
use vescpkg_rs::prelude::SignedRatio;

// Float Out Boy v1.2.1 `send_realtime_data` declares its fixed buffer at
// `third_party/float-out-boy/src/main.c:1267-1269`.
const FLOAT_OUT_BOY_GET_REALTIME_DATA_RESPONSE_LEN: usize = 72;
// The cutoff internal realtime packet is largest while both running and charging.
const FLOAT_OUT_BOY_REALTIME_DATA_RESPONSE_CAPACITY: usize = 85;

/// Variable-length Float Out Boy `COMMAND_REALTIME_DATA` response bytes from
/// `third_party/float-out-boy/src/main.c:1904-1960`.
/// Fixed-capacity FOB command-31 realtime response.
pub type FloatOutBoyRealtimeDataResponse =
    FloatOutBoyPacket<FLOAT_OUT_BOY_REALTIME_DATA_RESPONSE_CAPACITY>;

#[inline(never)]
/// Encode FOB's legacy realtime response with live remote and ATR input.
#[must_use]
pub fn encode_float_out_boy_get_realtime_data_response_with_remote(
    payloads: &FloatOutBoyAllDataPayloads,
    remote_input: SignedRatio,
    atr_accel_diff: f32,
) -> [u8; FLOAT_OUT_BOY_GET_REALTIME_DATA_RESPONSE_LEN] {
    let mut packet = FloatOutBoyPacket::new();
    let ride_state = payloads.ride_state();
    let footpad = payloads.footpad();
    let setpoints = payloads.setpoints();

    // Upstream `on_command_received` dispatches `COMMAND_GET_RTDATA` to
    // `send_realtime_data` at `third_party/float-out-boy/src/main.c:2162-2164`; `send_realtime_data`
    // writes this legacy 72-byte payload at `third_party/float-out-boy/src/main.c:1267-1310`.
    // Its IMU fields are degree-valued because `imu_update` converts them at
    // `third_party/float-out-boy/src/imu.c:35-41`.
    packet.push(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
    packet.push(FloatOutBoyAppDataCommand::GetRealtimeData.id());
    packet.push_float32_auto(payloads.balance_current().current().as_amps());
    packet.push_float32_auto(float_out_boy_degrees(payloads.balance_pitch()));
    packet.push_float32_auto(float_out_boy_degrees(payloads.roll()));

    push_compat_state_and_switch_bytes(&mut packet, payloads);
    packet.push_float32_auto(footpad.left_voltage().as_volts());
    packet.push_float32_auto(footpad.right_voltage().as_volts());

    [
        setpoints.board(),
        setpoints.atr(),
        setpoints.brake_tilt(),
        setpoints.torque_tilt(),
        setpoints.turn_tilt(),
        setpoints.remote(),
    ]
    .into_iter()
    .map(vescpkg_rs::prelude::AngleDegrees::as_degrees)
    .for_each(|value| packet.push_float32_auto(value));

    packet.push_float32_auto(float_out_boy_degrees(payloads.pitch()));
    // Upstream reads `d->motor.filt_current`, `d->atr.accel_diff`, and
    // `d->motor.dir_current` at `third_party/float-out-boy/src/main.c:1298-1306`.
    packet.push_float32_auto(payloads.filtered_motor_current().current().as_amps());
    packet.push_float32_auto(atr_accel_diff);
    if matches!(ride_state.charging(), FloatOutBoyChargingState::Charging) {
        packet.push_float32_auto(payloads.charging_current().current().as_amps());
        packet.push_float32_auto(payloads.charging_voltage().voltage().as_volts());
    } else {
        packet.push_float32_auto(payloads.booster_torque().as_newton_meters());
        packet.push_float32_auto(payloads.directional_motor_current().current().as_amps());
    }
    packet.push_float32_auto(remote_input.as_ratio());

    packet.into_bytes()
}

#[inline(never)]
/// Encode FOB's command-31 realtime response from typed runtime values.
#[must_use]
pub fn encode_float_out_boy_realtime_data_response_with_runtime(
    payloads: &FloatOutBoyAllDataPayloads,
    header: FloatOutBoyRealtimeDataHeader,
    tail: FloatOutBoyRealtimeTail,
    live: FloatOutBoyRealtimeLiveValues,
) -> FloatOutBoyRealtimeDataResponse {
    let mut packet = FloatOutBoyPacket::new();
    let ride_state = payloads.ride_state();
    let running = ride_state.run_state() == FloatOutBoyRunState::Running;
    let charging = matches!(ride_state.charging(), FloatOutBoyChargingState::Charging);

    // Upstream `cmd_realtime_data` writes the realtime packet in
    // `third_party/float-out-boy/src/main.c:1904-1960`; QML consumes it at `ui.qml.in:853-925`.
    packet.push(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
    packet.push(FloatOutBoyAppDataCommand::RealtimeData.id());
    packet.push(header.data_mask_compat());
    packet.push(header.extra_flags_compat());
    // Upstream writes `d->time.now` at `third_party/float-out-boy/src/main.c:1931`; VESC timestamps are
    // represented as 100 us system ticks.
    packet.push_u32(header.timestamp().as_ticks());
    packet.push_u32(header.state_flags_compat());

    for item in FLOAT_OUT_BOY_REALTIME_DATA_ITEMS {
        packet.push_float16_auto(realtime_value(payloads, item, live));
    }
    if running {
        for item in FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS {
            packet.push_float16_auto(realtime_value(payloads, item, live));
        }
    }
    if charging {
        packet.push_float16_auto(payloads.charging_current().current().as_amps());
        packet.push_float16_auto(payloads.charging_voltage().voltage().as_volts());
    }

    packet.push_u32(u32::from(tail.firmware_fault_active()));
    packet.push_u32(0);
    packet.push(tail.firmware_fault_code().wire_code());

    packet
}
