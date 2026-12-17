use super::all_data::compat_state_and_switch_bytes;
use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_DATA_ITEMS,
    FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, FloatOutBoyAllDataPayloads, FloatOutBoyAppDataCommand,
    FloatOutBoyChargingState, FloatOutBoyPacket, FloatOutBoyRealtimeDataHeader,
    FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeTail, FloatOutBoyRunState,
    degrees as float_out_boy_degrees, realtime_value,
};
use vescpkg_rs::SignedRatio;
use vescpkg_rs::VescMessage;

#[derive(VescMessage)]
#[vesc_message(prefix = [
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::RealtimeData.id()
])]
struct RealtimeDataHeaderWire {
    data_mask: u8,
    extra_flags: u8,
    timestamp: u32,
    state_flags: u32,
}

#[derive(VescMessage)]
struct RealtimeDataTailWire {
    active_alert_mask: u32,
    reserved: u32,
    firmware_fault_code: u8,
}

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
    for value in [
        payloads.balance_current().current().as_amps(),
        float_out_boy_degrees(payloads.balance_pitch()),
        float_out_boy_degrees(payloads.roll()),
    ] {
        packet.push_float32_auto(value);
    }

    packet.extend(&compat_state_and_switch_bytes(payloads));
    let (slot1, slot2) = match ride_state.charging() {
        FloatOutBoyChargingState::Charging => (
            payloads.charging_current().current().as_amps(),
            payloads.charging_voltage().voltage().as_volts(),
        ),
        FloatOutBoyChargingState::NotCharging => (
            payloads.booster_torque().as_newton_meters(),
            payloads.directional_motor_current().current().as_amps(),
        ),
    };
    for value in [
        footpad.left_voltage().as_volts(),
        footpad.right_voltage().as_volts(),
        setpoints.board().as_degrees(),
        setpoints.atr().as_degrees(),
        setpoints.brake_tilt().as_degrees(),
        setpoints.torque_tilt().as_degrees(),
        setpoints.turn_tilt().as_degrees(),
        setpoints.remote().as_degrees(),
        float_out_boy_degrees(payloads.pitch()),
        payloads.filtered_motor_current().current().as_amps(),
        atr_accel_diff,
        slot1,
        slot2,
        remote_input.as_ratio(),
    ] {
        packet.push_float32_auto(value);
    }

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
    let charging = match ride_state.charging() {
        FloatOutBoyChargingState::Charging => true,
        FloatOutBoyChargingState::NotCharging => false,
    };

    // Upstream `cmd_realtime_data` writes the realtime packet in
    // `third_party/float-out-boy/src/main.c:1904-1960`; QML consumes it at `ui.qml.in:853-925`.
    // Upstream writes `d->time.now` at `third_party/float-out-boy/src/main.c:1931`; VESC timestamps are
    // represented as 100 us system ticks.
    packet.extend(
        &RealtimeDataHeaderWire {
            data_mask: header.data_mask_compat(),
            extra_flags: header.extra_flags_compat(),
            timestamp: header.timestamp().as_ticks(),
            state_flags: header.state_flags_compat(),
        }
        .to_wire_bytes(),
    );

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

    packet.extend(
        &RealtimeDataTailWire {
            active_alert_mask: tail.active_alert_mask(),
            reserved: 0,
            firmware_fault_code: tail.firmware_fault_code().wire_code(),
        }
        .to_wire_bytes(),
    );

    packet
}
