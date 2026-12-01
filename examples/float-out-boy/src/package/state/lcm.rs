//! External LCM protocol state and packet handling.
//!
//! The wire shapes mirror Float Out Boy v1.2.1 `src/lcm.c` and the lights
//! command in `src/main.c`. This module owns only the external protocol seam;
//! internal LED DMA rendering remains a separate runtime slice.

#![expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::indexing_slicing,
    reason = "LCM wire encoding uses fixed-width protocol offsets"
)]

use super::FloatOutBoyPackageState;
use crate::leds::FloatOutBoyLedMode;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyMode,
    FloatOutBoyRunState,
};
use crate::protocol::{FloatOutBoyPacket, degrees};
use vescpkg_rs::MotorTelemetry;
use vescpkg_rs::prelude::FirmwareFaultWireCode;

const MAX_LCM_NAME_LENGTH: usize = 20;
const MAX_LCM_PAYLOAD_LENGTH: usize = 64;
const POLL_RESPONSE_CAPACITY: usize = 2 + 3 + 6 + 3 + MAX_LCM_PAYLOAD_LENGTH;

fn nul_terminated_prefix(bytes: &[u8]) -> &[u8] {
    bytes
        .split_inclusive(|byte| *byte == 0)
        .next()
        .unwrap_or_default()
}

fn configured_brightness(config: crate::leds::FloatOutBoyLedsConfig) -> [u8; 3] {
    if !config.on {
        return [0; 3];
    }

    let front = config.front.brightness;
    let (active, status) = if config.headlights_on {
        (
            config.headlights.brightness,
            config.status.brightness_headlights_on,
        )
    } else {
        (front, config.status.brightness_headlights_off)
    };
    [active, front, status].map(|ratio| {
        crate::protocol::saturating_trunc_f32_to_u8((ratio.as_ratio() * 100.0).clamp(0.0, 100.0))
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct LcmState {
    hardware_mode: FloatOutBoyLedMode,
    brightness: [u8; 3],
    lights_off_when_lifted: bool,
    name: [u8; MAX_LCM_NAME_LENGTH],
    payload: [u8; MAX_LCM_PAYLOAD_LENGTH],
    payload_size: usize,
}

impl Default for LcmState {
    fn default() -> Self {
        Self::new(
            crate::config::FloatOutBoyConfigImage::default_hardware_led_mode(),
            crate::config::FloatOutBoyConfigImage::default_lights_off_when_lifted(),
        )
    }
}

impl LcmState {
    // Keep the buffer initialization in its own frame so the loader's direct
    // `package_lib_init` frame stays below the 1,024-byte stack budget.
    #[inline(never)]
    pub(super) fn new(hardware_mode: FloatOutBoyLedMode, lights_off_when_lifted: bool) -> Self {
        Self {
            hardware_mode,
            brightness: [0; 3],
            lights_off_when_lifted,
            name: [0; MAX_LCM_NAME_LENGTH],
            payload: [0; MAX_LCM_PAYLOAD_LENGTH],
            payload_size: 0,
        }
    }

    pub(super) const fn set_hardware_mode(&mut self, hardware_mode: FloatOutBoyLedMode) {
        self.hardware_mode = hardware_mode;
    }

    #[cfg(test)]
    pub(super) const fn hardware_mode(self) -> FloatOutBoyLedMode {
        self.hardware_mode
    }

    pub(super) fn configure(&mut self, config: crate::leds::FloatOutBoyLedsConfig) {
        if !self.enabled() {
            return;
        }

        self.brightness = configured_brightness(config);
        self.lights_off_when_lifted = config.lifted.lights_off;
    }

    const fn enabled(self) -> bool {
        self.hardware_mode.uses_external_leds()
    }

    fn poll_request(&mut self, payload: &[u8]) {
        if !self.enabled() || payload.is_empty() {
            return;
        }

        self.name.fill(0);
        let payload = nul_terminated_prefix(payload);
        let len = payload.len().min(MAX_LCM_NAME_LENGTH - 1);
        self.name[..len].copy_from_slice(&payload[..len]);
    }

    fn light_control(&mut self, payload: &[u8]) {
        if !self.enabled() || payload.len() < 3 {
            return;
        }

        self.brightness = [payload[0], payload[1], payload[2]].map(|value| value.min(100));
        let extra = &payload[3..];
        self.payload_size = extra.len().min(MAX_LCM_PAYLOAD_LENGTH);
        self.payload[..self.payload_size].copy_from_slice(&extra[..self.payload_size]);
    }

    #[cfg(test)]
    fn light_info_response(self) -> FloatOutBoyPacket<12> {
        LcmLightInfoSnapshot {
            enabled: self.enabled(),
            brightness: self.brightness,
        }
        .encode()
    }

    #[cfg(test)]
    fn device_info_response(self) -> FloatOutBoyPacket<22> {
        LcmDeviceInfoSnapshot {
            enabled: self.enabled(),
            name: self.name,
        }
        .encode()
    }
}

#[derive(Clone, Copy)]
pub(in crate::package) struct LcmPollTelemetrySnapshot {
    firmware_fault: FirmwareFaultWireCode,
    duty_cycle_abs_percent: u8,
    electrical_speed_rpm: f32,
    battery_current_amps: f32,
    input_voltage_volts: f32,
}

impl LcmPollTelemetrySnapshot {
    pub(in crate::package) fn sample(telemetry: &impl MotorTelemetry) -> Self {
        let (_, firmware_fault) = telemetry.firmware_fault().active_and_wire_code();
        Self {
            firmware_fault,
            duty_cycle_abs_percent: (telemetry.duty_cycle().ratio().as_ratio().abs() * 100.0)
                .clamp(0.0, 100.0) as u8,
            electrical_speed_rpm: telemetry
                .electrical_speed()
                .rpm()
                .as_revolutions_per_minute(),
            battery_current_amps: telemetry.battery_current().current().as_amps(),
            input_voltage_volts: telemetry.input_voltage().voltage().as_volts(),
        }
    }
}

#[derive(Clone, Copy)]
pub(in crate::package) struct LcmPollSnapshot {
    lcm: LcmState,
    payloads: crate::protocol::FloatOutBoyAllDataPayloads,
}

#[derive(Clone, Copy)]
pub(in crate::package) struct LcmLightInfoSnapshot {
    enabled: bool,
    brightness: [u8; 3],
}

#[derive(Clone, Copy)]
pub(in crate::package) struct LcmDeviceInfoSnapshot {
    enabled: bool,
    name: [u8; MAX_LCM_NAME_LENGTH],
}

impl LcmPollSnapshot {
    pub(in crate::package) fn encode(
        self,
        telemetry: LcmPollTelemetrySnapshot,
    ) -> FloatOutBoyPacket<POLL_RESPONSE_CAPACITY> {
        let mut packet = lcm_packet(FloatOutBoyAppDataCommand::LcmPoll);

        if !self.lcm.enabled() {
            return packet;
        }

        let ride_state = self.payloads.ride_state();
        let mut state = ride_state.float_state_compat() & 0x0f;
        state |= self.payloads.footpad().state().id() << 4;
        if matches!(ride_state.mode(), FloatOutBoyMode::HandTest) {
            state |= 0x80;
        }
        packet.push(state);
        packet.push(telemetry.firmware_fault.wire_code());

        let duty_or_pitch = if ride_state.run_state() == FloatOutBoyRunState::Running {
            telemetry.duty_cycle_abs_percent
        } else if self.lcm.lights_off_when_lifted {
            degrees(self.payloads.pitch()).abs().min(255.0) as u8
        } else {
            0
        };
        packet.push(duty_or_pitch);
        packet.push_scaled_i16(telemetry.electrical_speed_rpm, 1.0);
        packet.push_scaled_i16(telemetry.battery_current_amps, 1.0);
        packet.push_scaled_i16(telemetry.input_voltage_volts, 10.0);
        packet.extend(&self.lcm.brightness);
        packet.extend(&self.lcm.payload[..self.lcm.payload_size]);
        packet
    }
}

impl LcmLightInfoSnapshot {
    pub(in crate::package) fn encode(self) -> FloatOutBoyPacket<12> {
        let mut packet = lcm_packet(FloatOutBoyAppDataCommand::LcmLightInfo);
        if self.enabled {
            packet.push(3);
            packet.extend(&self.brightness);
            // Refloat's Float-specific LED fields are intentionally not sent
            // through this LCM interface.
            packet.extend(&[0; 6]);
        }
        packet
    }
}

impl LcmDeviceInfoSnapshot {
    pub(in crate::package) fn encode(self) -> FloatOutBoyPacket<22> {
        let mut packet = lcm_packet(FloatOutBoyAppDataCommand::LcmDeviceInfo);
        if self.enabled {
            packet.extend(nul_terminated_prefix(&self.name));
        }
        packet
    }
}

pub(in crate::package) fn encode_lcm_battery_response(
    enabled: bool,
    battery_level_fraction: f32,
) -> FloatOutBoyPacket<6> {
    let mut packet = lcm_packet(FloatOutBoyAppDataCommand::LcmGetBattery);
    if enabled {
        packet.push_float32_auto(battery_level_fraction);
    }
    packet
}

pub(in crate::package) const fn encode_lights_control_response(
    enabled: bool,
    headlights_enabled: bool,
) -> [u8; 3] {
    [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::LightsControl.id(),
        (enabled as u8) | ((headlights_enabled as u8) << 1),
    ]
}

fn lcm_packet<const N: usize>(command: FloatOutBoyAppDataCommand) -> FloatOutBoyPacket<N> {
    let mut packet = FloatOutBoyPacket::new();
    packet.push(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID);
    packet.push(command.id());
    packet
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn take_lcm_poll_snapshot(&mut self, payload: &[u8]) -> LcmPollSnapshot {
        self.lcm.poll_request(payload);
        let snapshot = LcmPollSnapshot {
            lcm: self.lcm,
            payloads: self.all_data_payloads,
        };
        if self.lcm.enabled() {
            self.lcm.payload_size = 0;
        }
        snapshot
    }

    pub(in crate::package) const fn lcm_light_info_snapshot(&self) -> LcmLightInfoSnapshot {
        LcmLightInfoSnapshot {
            enabled: self.lcm.enabled(),
            brightness: self.lcm.brightness,
        }
    }

    pub(in crate::package) fn apply_lcm_light_control(&mut self, payload: &[u8]) {
        self.lcm.light_control(payload);
    }

    pub(in crate::package) const fn lcm_device_info_snapshot(&self) -> LcmDeviceInfoSnapshot {
        LcmDeviceInfoSnapshot {
            enabled: self.lcm.enabled(),
            name: self.lcm.name,
        }
    }

    pub(in crate::package) const fn lcm_enabled(&self) -> bool {
        self.lcm.enabled()
    }

    pub(in crate::package) fn apply_lights_control_command(
        &mut self,
        payload: &[u8],
    ) -> crate::leds::FloatOutBoyLedRuntimeStatus {
        if let [_, _, _, mask, value, ..] = payload
            && *mask != 0
        {
            self.set_led_runtime_overrides(
                (mask & 1 != 0).then_some(value & 1 != 0),
                (mask & 2 != 0).then_some(value & 2 != 0),
            );
        }
        self.led_runtime_status()
    }

    #[cfg(test)]
    pub(super) fn handle_lcm_command(
        &mut self,
        telemetry: &impl MotorTelemetry,
        reply: &mut impl FnMut(&[u8]) -> bool,
        command: FloatOutBoyAppDataCommand,
        payload: &[u8],
    ) -> bool {
        use FloatOutBoyAppDataCommand as Command;

        match command {
            Command::LcmPoll => {
                let sampled_telemetry = LcmPollTelemetrySnapshot::sample(telemetry);
                let snapshot = self.take_lcm_poll_snapshot(payload);
                reply(snapshot.encode(sampled_telemetry).as_bytes())
            }
            Command::LcmLightInfo => reply(self.lcm_light_info_snapshot().encode().as_bytes()),
            Command::LcmLightControl => {
                self.apply_lcm_light_control(payload);
                true
            }
            Command::LcmDeviceInfo => reply(self.lcm_device_info_snapshot().encode().as_bytes()),
            Command::LcmGetBattery => reply(
                encode_lcm_battery_response(
                    self.lcm_enabled(),
                    telemetry.battery_level().as_fraction(),
                )
                .as_bytes(),
            ),
            Command::LightsControl => {
                let status = self.apply_lights_control_command(payload);
                reply(&encode_lights_control_response(
                    status.enabled,
                    status.headlights_enabled,
                ))
            }
            _ => false,
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn set_lcm_hardware_mode_for_test(&mut self, mode: FloatOutBoyLedMode) {
        self.lcm.set_hardware_mode(mode);
    }
}

#[cfg(test)]
mod tests;
