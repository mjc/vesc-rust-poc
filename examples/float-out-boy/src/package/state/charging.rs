use crate::protocol::{FloatOutBoyAllDataPayloads, FloatOutBoyChargingState};
use vescpkg_rs::SystemInstant;
use vescpkg_rs::TickDuration;
use vescpkg_rs::VescMessage;
use vescpkg_rs::{BatteryCurrent, BatteryVoltage, Current, Voltage};

// C map: `charging_state_request` expects magic 151 plus signed float16
// voltage/current with scale 10 at `third_party/float-out-boy/src/charging.c:37-63`.
#[derive(VescMessage)]
#[vesc_message(id = 151, allow_trailing)]
struct ChargingStateCommand {
    charging: u8,
    #[vesc_message(scale = 10.0, wire = i16)]
    voltage_volts: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    current_amps: f32,
}

pub(super) fn handle_command(payloads: &mut FloatOutBoyAllDataPayloads, payload: &[u8]) -> bool {
    // Float Out Boy v1.2.1 routes COMMAND_CHARGING_STATE at `third_party/float-out-boy/src/main.c:2267-2269`;
    // the command ID is defined in `third_party/float-out-boy/src/charging.h:25`.
    let Some(command) = ChargingStateCommand::decode(payload) else {
        return false;
    };

    let (voltage, current) = match command.charging {
        0 => (
            BatteryVoltage::new(Voltage::ZERO),
            BatteryCurrent::new(Current::ZERO),
        ),
        _ => (
            BatteryVoltage::new(Voltage::from_volts(command.voltage_volts)),
            BatteryCurrent::new(Current::from_amps(command.current_amps)),
        ),
    };

    // C map: the same packet writes `state->charging` before storing
    // voltage/current at `third_party/float-out-boy/src/charging.c:53-63`.
    let ride_state = payloads.ride_state().with_charging(match command.charging {
        0 => FloatOutBoyChargingState::NotCharging,
        _ => FloatOutBoyChargingState::Charging,
    });
    payloads.update_charging_fields(ride_state, current, voltage);
    true
}

pub(super) fn timeout(
    payloads: &mut FloatOutBoyAllDataPayloads,
    now: SystemInstant,
    last_update: SystemInstant,
) {
    let ride_state = payloads.ride_state();
    match ride_state.charging() {
        FloatOutBoyChargingState::NotCharging => return,
        FloatOutBoyChargingState::Charging => {}
    }
    if now.wrapping_duration_since(last_update) <= TickDuration::saturating_from_secs(5) {
        return;
    }

    payloads.set_ride_state(ride_state.with_charging(FloatOutBoyChargingState::NotCharging));
}

#[cfg(test)]
mod tests;
