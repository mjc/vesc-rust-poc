//! External LCM protocol state and packet handling.
//!
//! The wire shapes mirror Float Out Boy v1.2.1 `src/lcm.c` and the lights
//! command in `src/main.c`. This module owns only the external protocol seam;
//! internal LED DMA rendering remains a separate runtime slice.

use super::FloatOutBoyPackageState;
use crate::leds::FloatOutBoyLedMode;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand, FloatOutBoyFootpadState,
    FloatOutBoyMode, FloatOutBoyPacket, FloatOutBoyRideState, FloatOutBoyRunState, degrees,
};
use vescpkg_rs::{Angle, FirmwareFaultWireCode};
use vescpkg_rs::{MotorTelemetry, VescMessage};

const MAX_LCM_NAME_LENGTH: usize = 20;
const MAX_LCM_PAYLOAD_LENGTH: usize = 64;
const POLL_RESPONSE_CAPACITY: usize = LcmPollHeader::WIRE_LEN + MAX_LCM_PAYLOAD_LENGTH;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) struct Brightness(u8);

impl Brightness {
    const ZERO: Self = Self(0);

    const fn from_percent_clamped(percent: u8) -> Self {
        Self(if percent > 100 { 100 } else { percent })
    }

    fn from_ratio_clamped(ratio: f32) -> Self {
        Self::from_percent_clamped(crate::protocol::saturating_trunc_f32_to_u8(
            (ratio * 100.0).clamp(0.0, 100.0),
        ))
    }

    const fn as_percent(self) -> u8 {
        self.0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) struct LcmPayload {
    bytes: [u8; MAX_LCM_PAYLOAD_LENGTH],
    size: usize,
}

impl LcmPayload {
    const EMPTY: Self = Self {
        bytes: [0; MAX_LCM_PAYLOAD_LENGTH],
        size: 0,
    };

    fn replace(&mut self, bytes: &[u8]) {
        self.size = copy_prefix(&mut self.bytes, bytes);
    }

    fn clear(&mut self) {
        self.size = 0;
    }

    fn as_slice(&self) -> &[u8] {
        self.bytes.get(..self.size).unwrap_or(&[])
    }
}

#[derive(VescMessage)]
#[vesc_message(prefix = [
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::LcmPoll.id()
])]
struct LcmPollHeader {
    state: u8,
    firmware_fault: u8,
    duty_or_pitch: u8,
    #[vesc_message(scale = 1.0, wire = i16)]
    electrical_speed_rpm: f32,
    #[vesc_message(scale = 1.0, wire = i16)]
    battery_current_amps: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    input_voltage_volts: f32,
    brightness: [u8; 3],
}

#[derive(VescMessage)]
#[vesc_message(prefix = [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID])]
enum LcmResponse {
    #[vesc_message(prefix = [FloatOutBoyAppDataCommand::LcmLightInfo.id(), 3])]
    LightInfoEnabled {
        brightness: [u8; 3],
        reserved: [u8; 6],
    },
    #[vesc_message(prefix = [FloatOutBoyAppDataCommand::LcmLightInfo.id(), 0])]
    LightInfoDisabled,
    #[vesc_message(id = FloatOutBoyAppDataCommand::LcmGetBattery.id())]
    Battery {
        #[vesc_message(float32_auto)]
        level: f32,
    },
    #[vesc_message(id = FloatOutBoyAppDataCommand::LightsControl.id())]
    LightsControl { flags: u8 },
}

fn nul_terminated_prefix(bytes: &[u8]) -> &[u8] {
    bytes
        .split_inclusive(|byte| *byte == 0)
        .next()
        .unwrap_or_default()
}

fn copy_prefix(dst: &mut [u8], src: &[u8]) -> usize {
    let mut copied = 0_usize;
    for (slot, &byte) in dst.iter_mut().zip(src) {
        *slot = byte;
        copied = copied.saturating_add(1);
    }
    copied
}

fn configured_brightness(config: &crate::leds::FloatOutBoyLedsConfig) -> [Brightness; 3] {
    if !config.on {
        return [Brightness::ZERO; 3];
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
    [active, front, status].map(|ratio| Brightness::from_ratio_clamped(ratio.as_ratio()))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct LcmState {
    hardware_mode: FloatOutBoyLedMode,
    brightness: [Brightness; 3],
    lights_off_when_lifted: bool,
    name: [u8; MAX_LCM_NAME_LENGTH],
    payload: LcmPayload,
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
            brightness: [Brightness::ZERO; 3],
            lights_off_when_lifted,
            name: [0; MAX_LCM_NAME_LENGTH],
            payload: LcmPayload::EMPTY,
        }
    }

    pub(super) const fn set_hardware_mode(&mut self, hardware_mode: FloatOutBoyLedMode) {
        self.hardware_mode = hardware_mode;
    }

    #[cfg(test)]
    pub(super) const fn hardware_mode(self) -> FloatOutBoyLedMode {
        self.hardware_mode
    }

    pub(super) fn configure(&mut self, config: &crate::leds::FloatOutBoyLedsConfig) {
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
        if let Some(dst) = self.name.get_mut(..MAX_LCM_NAME_LENGTH - 1) {
            let _ = copy_prefix(dst, payload);
        }
    }

    fn light_control(&mut self, payload: &[u8]) {
        let [b0, b1, b2, extra @ ..] = payload else {
            return;
        };
        if !self.enabled() {
            return;
        }

        self.brightness = [*b0, *b1, *b2].map(Brightness::from_percent_clamped);
        self.payload.replace(extra);
    }

    #[cfg(test)]
    fn light_info_response(self) -> FloatOutBoyPacket<12> {
        if self.enabled() {
            LcmLightInfoSnapshot::Enabled {
                brightness: self.brightness,
            }
        } else {
            LcmLightInfoSnapshot::Disabled
        }
        .encode()
    }

    #[cfg(test)]
    fn device_info_response(self) -> FloatOutBoyPacket<22> {
        if self.enabled() {
            LcmDeviceInfoSnapshot::Enabled { name: self.name }
        } else {
            LcmDeviceInfoSnapshot::Disabled
        }
        .encode()
    }
}

#[derive(Clone, Copy)]
pub(in crate::package) struct LcmPollTelemetrySnapshot {
    firmware_fault: FirmwareFaultWireCode,
    electrical_speed_rpm: f32,
    battery_current_amps: f32,
    input_voltage_volts: f32,
}

impl LcmPollTelemetrySnapshot {
    pub(in crate::package) fn sample(telemetry: &impl MotorTelemetry) -> Self {
        let (_, firmware_fault) = telemetry.firmware_fault().active_and_wire_code();
        Self {
            firmware_fault,
            electrical_speed_rpm: telemetry
                .electrical_speed()
                .rpm()
                .as_revolutions_per_minute(),
            battery_current_amps: telemetry.battery_current_unfiltered().current().as_amps(),
            input_voltage_volts: telemetry.input_voltage().voltage().as_volts(),
        }
    }
}

#[derive(Clone, Copy)]
pub(in crate::package) enum LcmPollSnapshot {
    Disabled,
    Enabled {
        lights_off_when_lifted: bool,
        brightness: [Brightness; 3],
        payload: LcmPayload,
        ride_state: FloatOutBoyRideState,
        footpad_state: FloatOutBoyFootpadState,
        duty_cycle_abs_percent: u8,
        pitch: Angle,
    },
}

#[derive(Clone, Copy)]
pub(in crate::package) enum LcmLightInfoSnapshot {
    Disabled,
    Enabled { brightness: [Brightness; 3] },
}

#[derive(Clone, Copy)]
pub(in crate::package) enum LcmDeviceInfoSnapshot {
    Disabled,
    Enabled { name: [u8; MAX_LCM_NAME_LENGTH] },
}

impl LcmPollSnapshot {
    pub(in crate::package) fn encode(
        self,
        telemetry: LcmPollTelemetrySnapshot,
    ) -> FloatOutBoyPacket<POLL_RESPONSE_CAPACITY> {
        let Self::Enabled {
            lights_off_when_lifted,
            brightness,
            payload,
            ride_state,
            footpad_state,
            duty_cycle_abs_percent,
            pitch,
        } = self
        else {
            return lcm_packet(FloatOutBoyAppDataCommand::LcmPoll);
        };

        let mut state = ride_state.float_state_compat() & 0x0f;
        state |= footpad_state.id() << 4;
        match ride_state.mode() {
            FloatOutBoyMode::HandTest => state |= 0x80,
            FloatOutBoyMode::Normal | FloatOutBoyMode::Flywheel => {}
        }
        let duty_or_pitch = if ride_state.run_state() == FloatOutBoyRunState::Running {
            duty_cycle_abs_percent
        } else if lights_off_when_lifted {
            crate::protocol::saturating_trunc_f32_to_u8(degrees(pitch).abs())
        } else {
            0
        };

        let mut packet = FloatOutBoyPacket::new();
        packet.extend(
            &LcmPollHeader {
                state,
                firmware_fault: telemetry.firmware_fault.wire_code(),
                duty_or_pitch,
                electrical_speed_rpm: telemetry.electrical_speed_rpm,
                battery_current_amps: telemetry.battery_current_amps,
                input_voltage_volts: telemetry.input_voltage_volts,
                brightness: brightness.map(Brightness::as_percent),
            }
            .to_wire_bytes(),
        );
        packet.extend(payload.as_slice());
        packet
    }
}

impl LcmLightInfoSnapshot {
    pub(in crate::package) fn encode(self) -> FloatOutBoyPacket<12> {
        let mut packet = FloatOutBoyPacket::new();
        // Refloat `lcm_light_info_response` always appends 3 when enabled or 0 when disabled.
        // Refloat's Float-specific LED fields are intentionally not sent through this LCM interface.
        let response = match self {
            Self::Disabled => LcmResponse::LightInfoDisabled,
            Self::Enabled { brightness } => LcmResponse::LightInfoEnabled {
                brightness: brightness.map(Brightness::as_percent),
                reserved: [0; 6],
            },
        };
        let response_len = response.wire_len();
        let mut response_bytes = [0_u8; 12];
        let _ = response.encode(&mut response_bytes);
        if let Some(response_bytes) = response_bytes.get(..response_len) {
            packet.extend(response_bytes);
        } else {
            packet.extend(&[]);
        }
        packet
    }
}

impl LcmDeviceInfoSnapshot {
    pub(in crate::package) fn encode(self) -> FloatOutBoyPacket<22> {
        let mut packet = lcm_packet(FloatOutBoyAppDataCommand::LcmDeviceInfo);
        match self {
            Self::Disabled => {}
            Self::Enabled { name } => packet.extend(nul_terminated_prefix(&name)),
        }
        packet
    }
}

pub(in crate::package) fn encode_lcm_battery_response(
    enabled: bool,
    battery_level_fraction: f32,
) -> FloatOutBoyPacket<6> {
    if !enabled {
        return lcm_packet(FloatOutBoyAppDataCommand::LcmGetBattery);
    }
    let mut packet = FloatOutBoyPacket::new();
    let response = LcmResponse::Battery {
        level: battery_level_fraction,
    };
    let response_len = response.wire_len();
    let mut response_bytes = [0_u8; 6];
    let _ = response.encode(&mut response_bytes);
    if let Some(response_bytes) = response_bytes.get(..response_len) {
        packet.extend(response_bytes);
    }
    packet
}

pub(in crate::package) fn encode_lights_control_response(
    enabled: bool,
    headlights_enabled: bool,
) -> [u8; 3] {
    let response = LcmResponse::LightsControl {
        flags: u8::from(enabled) | (u8::from(headlights_enabled) << 1),
    };
    let mut response_bytes = [0_u8; 3];
    let _ = response.encode(&mut response_bytes);
    response_bytes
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
        if !self.lcm.enabled() {
            return LcmPollSnapshot::Disabled;
        }
        let snapshot = LcmPollSnapshot::Enabled {
            lights_off_when_lifted: self.lcm.lights_off_when_lifted,
            brightness: self.lcm.brightness,
            payload: self.lcm.payload,
            ride_state: self.all_data_payloads.ride_state(),
            footpad_state: self.all_data_payloads.footpad().state(),
            duty_cycle_abs_percent: crate::protocol::saturating_trunc_f32_to_u8(
                (self.all_data_payloads.duty_cycle().ratio().as_ratio().abs() * 100.0)
                    .clamp(0.0, 100.0),
            ),
            pitch: self.all_data_payloads.pitch(),
        };
        self.lcm.payload.clear();
        snapshot
    }

    pub(in crate::package) const fn lcm_light_info_snapshot(&self) -> LcmLightInfoSnapshot {
        if self.lcm.enabled() {
            LcmLightInfoSnapshot::Enabled {
                brightness: self.lcm.brightness,
            }
        } else {
            LcmLightInfoSnapshot::Disabled
        }
    }

    pub(in crate::package) fn apply_lcm_light_control(&mut self, payload: &[u8]) {
        self.lcm.light_control(payload);
    }

    pub(in crate::package) const fn lcm_device_info_snapshot(&self) -> LcmDeviceInfoSnapshot {
        if self.lcm.enabled() {
            LcmDeviceInfoSnapshot::Enabled {
                name: self.lcm.name,
            }
        } else {
            LcmDeviceInfoSnapshot::Disabled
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
    pub(in crate::package) fn set_lcm_hardware_mode_for_test(&mut self, mode: FloatOutBoyLedMode) {
        self.lcm.set_hardware_mode(mode);
    }
}

#[cfg(test)]
mod tests;
