//! Refloat external light module polling compatibility.

use super::super::{ArmedMode, ControlState, Reading, Session};
use crate::control::IdleStage;
use vescpkg_rs::{FirmwareFaultWireCode, MotorTelemetry};

const PACKAGE_ID: u8 = 101;
const POLL: u8 = 24;
const LIGHT_INFO: u8 = 25;
const DEVICE_INFO: u8 = 27;
const NAME_CAPACITY: usize = 20;
const BRIGHTNESS: [u8; 3] = [50, 50, crate::leds::STATUS_BRIGHTNESS_PERCENT];

pub(super) enum Response {
    Poll(Option<PollSnapshot>),
    DeviceInfo(DeviceInfo),
    LightInfo([u8; 12]),
}

pub(super) enum Request<'a> {
    Poll(&'a [u8]),
    DeviceInfo,
    LightInfo,
}

impl<'a> Request<'a> {
    pub(super) fn parse(packet: &'a [u8]) -> Option<Self> {
        match packet {
            [PACKAGE_ID, POLL, name @ ..] => Some(Self::Poll(name)),
            [PACKAGE_ID, DEVICE_INFO] => Some(Self::DeviceInfo),
            [PACKAGE_ID, LIGHT_INFO] => Some(Self::LightInfo),
            _ => None,
        }
    }
}

pub(super) struct PollSnapshot {
    state: u8,
    duty_or_pitch: u8,
}

pub(super) struct DeviceInfo {
    bytes: [u8; NAME_CAPACITY + 2],
    len: usize,
}

#[derive(Clone, Copy)]
pub(super) struct Telemetry {
    fault: FirmwareFaultWireCode,
    erpm: f32,
    input_current: f32,
    voltage: f32,
}

impl Telemetry {
    pub(super) fn sample(telemetry: &impl MotorTelemetry) -> Self {
        let (_, fault) = telemetry.firmware_fault().active_and_wire_code();
        Self {
            fault,
            erpm: telemetry
                .electrical_speed()
                .rpm()
                .as_revolutions_per_minute(),
            input_current: telemetry.battery_current_unfiltered().current().as_amps(),
            voltage: telemetry.input_voltage().voltage().as_volts(),
        }
    }
}

pub(super) fn handle_request(session: &mut Session, request: &Request<'_>) -> Response {
    match request {
        Request::Poll(name) => {
            if !name.is_empty() {
                session.lcm_name.fill(0);
                let name = nul_prefix(name);
                let count = name.len().min(NAME_CAPACITY - 1);
                if let Some(destination) = session.lcm_name.get_mut(..count) {
                    for (slot, byte) in destination.iter_mut().zip(name.iter()).take(count) {
                        *slot = *byte;
                    }
                }
            }
            Response::Poll(session.reading().map(|reading| {
                let driving = match session.control {
                    ControlState::Driving { .. } => true,
                    ControlState::Disarmed { .. }
                    | ControlState::ArmedIdle { .. }
                    | ControlState::Braking { .. } => false,
                };
                let footpad = crate::leds::FootpadState::from_adc(reading.adc);
                let mut state = compatibility_state(session.control, reading, footpad) & 0x0f;
                state |= footpad.bits() << 4;
                if session.control.mode() == Some(ArmedMode::Handtest) {
                    state |= 0x80;
                }
                let duty_or_pitch = if driving {
                    vesc_protocol::buffer::saturating_trunc_f32_to_u8(
                        (reading.duty.as_ratio().abs() * 100.0).clamp(0.0, 100.0),
                    )
                } else {
                    vesc_protocol::buffer::saturating_trunc_f32_to_u8(
                        reading.frame.sample.pitch.as_degrees().abs(),
                    )
                };
                PollSnapshot {
                    state,
                    duty_or_pitch,
                }
            }))
        }
        Request::DeviceInfo => {
            let mut bytes = [0; NAME_CAPACITY + 2];
            if let Some(header) = bytes.get_mut(..2) {
                header.copy_from_slice(&[PACKAGE_ID, DEVICE_INFO]);
            }
            let name_len = session
                .lcm_name
                .iter()
                .position(|byte| *byte == 0)
                .unwrap_or(NAME_CAPACITY - 1);
            let len = name_len.saturating_add(1);
            if let Some(destination) = bytes.get_mut(2..2_usize.saturating_add(len)) {
                for (slot, byte) in destination
                    .iter_mut()
                    .zip(session.lcm_name.iter())
                    .take(len)
                {
                    *slot = *byte;
                }
            }
            Response::DeviceInfo(DeviceInfo {
                bytes,
                len: len.saturating_add(2),
            })
        }
        Request::LightInfo => {
            let mut bytes = [0; 12];
            if let Some(header) = bytes.get_mut(..3) {
                header.copy_from_slice(&[PACKAGE_ID, LIGHT_INFO, 3]);
            }
            if let Some(brightness) = bytes.get_mut(3..6) {
                brightness.copy_from_slice(&BRIGHTNESS);
            }
            Response::LightInfo(bytes)
        }
    }
}

impl PollSnapshot {
    pub(super) fn encode(self, telemetry: Telemetry) -> [u8; 14] {
        encode_poll(self.state, self.duty_or_pitch, telemetry)
    }
}

fn encode_poll(state: u8, duty_or_pitch: u8, telemetry: Telemetry) -> [u8; 14] {
    let mut bytes = [0; 14];
    if let Some(header) = bytes.get_mut(..5) {
        header.copy_from_slice(&[
            PACKAGE_ID,
            POLL,
            state,
            telemetry.fault.wire_code(),
            duty_or_pitch,
        ]);
    }
    write_i16(&mut bytes, 5, telemetry.erpm);
    write_i16(&mut bytes, 7, telemetry.input_current);
    write_i16(&mut bytes, 9, telemetry.voltage * 10.0);
    if let Some(brightness) = bytes.get_mut(11..14) {
        brightness.copy_from_slice(&BRIGHTNESS);
    }
    bytes
}

fn compatibility_state(
    control: ControlState,
    reading: Reading,
    footpad: crate::leds::FootpadState,
) -> u8 {
    match control {
        ControlState::Disarmed { .. } => {
            if footpad == crate::leds::FootpadState::None {
                15
            } else {
                11
            }
        }
        ControlState::Driving { .. } => 1,
        ControlState::Braking { .. } => {
            if reading.frame.pads == keel_core::lifecycle::Pads::One {
                8
            } else {
                9
            }
        }
        ControlState::ArmedIdle { stage, .. } => idle_compatibility_state(stage, reading, footpad),
    }
}

fn idle_compatibility_state(
    stage: IdleStage,
    reading: Reading,
    footpad: crate::leds::FootpadState,
) -> u8 {
    match stage {
        IdleStage::Stopped(keel_core::lifecycle::Stop::Contact) => {
            if reading.frame.pads == keel_core::lifecycle::Pads::One {
                8
            } else {
                9
            }
        }
        IdleStage::Stopped(keel_core::lifecycle::Stop::Attitude) => {
            if reading.frame.sample.pitch.as_degrees().abs()
                >= reading.frame.roll.as_degrees().abs()
            {
                6
            } else {
                7
            }
        }
        IdleStage::Ready
        | IdleStage::Stopped(
            keel_core::lifecycle::Stop::Timing
            | keel_core::lifecycle::Stop::Sensor
            | keel_core::lifecycle::Stop::Limit(_)
            | keel_core::lifecycle::Stop::Speed,
        ) => 11,
        IdleStage::Waiting | IdleStage::Settling | IdleStage::OutputFailed => {
            if footpad == crate::leds::FootpadState::None {
                0
            } else {
                11
            }
        }
    }
}

impl DeviceInfo {
    pub(super) fn as_slice(&self) -> &[u8] {
        self.bytes.get(..self.len).unwrap_or(&[])
    }
}

fn nul_prefix(bytes: &[u8]) -> &[u8] {
    let len = bytes
        .iter()
        .position(|byte| *byte == 0)
        .unwrap_or(bytes.len());
    bytes.get(..len).unwrap_or(&[])
}

fn write_i16(bytes: &mut [u8; 14], offset: usize, value: f32) {
    let integer = vesc_protocol::buffer::saturating_trunc_f32_to_i16(value);
    let encoded = integer.to_be_bytes();
    if let Some(destination) = bytes.get_mut(offset..offset.saturating_add(2)) {
        destination.copy_from_slice(&encoded);
    }
}

#[cfg(test)]
mod tests {
    use super::{
        DEVICE_INFO, LIGHT_INFO, PACKAGE_ID, POLL, Request, Response, Telemetry, encode_poll,
        handle_request,
    };
    use crate::session::Session;
    use vescpkg_rs::FirmwareFaultWireCode;

    fn telemetry() -> Telemetry {
        Telemetry {
            fault: FirmwareFaultWireCode::from_wire_code(0),
            erpm: 1234.0,
            input_current: -3.0,
            voltage: 57.9,
        }
    }

    #[test]
    fn poll_bytes_match_refloat_golden_with_each_footpad_and_run_state() {
        let duty = 25;
        let adc_cases = [
            ([0.0, 0.0], 0x01),
            ([2.0, 0.0], 0x01),
            ([2.001, 0.0], 0x11),
            ([0.0, 2.001], 0x21),
            ([2.001, 2.001], 0x31),
        ];
        for (adc_volts, expected) in adc_cases {
            let adc = adc_volts.map(vescpkg_rs::Voltage::from_volts);
            let footpad = crate::leds::FootpadState::from_adc(adc);
            let state = 1 | (footpad.bits() << 4);
            assert_eq!(
                encode_poll(state, duty, telemetry()),
                [
                    0x65, 0x18, expected, 0, duty, 0x04, 0xd2, 0xff, 0xfd, 0x02, 0x43, 50, 50, 20
                ]
            );
        }
        assert_eq!(encode_poll(0x0b, 4, telemetry())[2..5], [0x0b, 0, 4]);
        assert_eq!(encode_poll(0x81, duty, telemetry())[2], 0x81);
    }

    #[test]
    fn lcm_name_is_bounded_and_device_info_has_one_nul_terminator() {
        let mut session = Session::default();
        let request = [PACKAGE_ID, POLL, b'R', b'e', b'f', 0, b'x'];
        let Some(parsed) = Request::parse(&request) else {
            panic!("poll request must parse");
        };
        assert!(matches!(
            handle_request(&mut session, &parsed),
            Response::Poll(None)
        ));
        let Some(info_request) = Request::parse(&[PACKAGE_ID, DEVICE_INFO]) else {
            panic!("device info request must parse");
        };
        let Response::DeviceInfo(info) = handle_request(&mut session, &info_request) else {
            panic!("device info request must respond");
        };
        assert_eq!(
            info.as_slice(),
            &[PACKAGE_ID, DEVICE_INFO, b'R', b'e', b'f', 0]
        );

        let Some(without_name) = Request::parse(&[PACKAGE_ID, POLL]) else {
            panic!("poll without firmware id must parse");
        };
        let _ = handle_request(&mut session, &without_name);
        let Some(info_request) = Request::parse(&[PACKAGE_ID, DEVICE_INFO]) else {
            panic!("device info request must parse");
        };
        let Response::DeviceInfo(info) = handle_request(&mut session, &info_request) else {
            panic!("device info request must respond");
        };
        assert_eq!(
            info.as_slice(),
            &[PACKAGE_ID, DEVICE_INFO, b'R', b'e', b'f', 0]
        );

        let Some(light_request) = Request::parse(&[PACKAGE_ID, LIGHT_INFO]) else {
            panic!("light info request must parse");
        };
        let Response::LightInfo(bytes) = handle_request(&mut session, &light_request) else {
            panic!("light info request must respond");
        };
        assert_eq!(
            bytes,
            [PACKAGE_ID, LIGHT_INFO, 3, 50, 50, 20, 0, 0, 0, 0, 0, 0]
        );
        let Some(poll_request) = Request::parse(&[PACKAGE_ID, POLL]) else {
            panic!("empty poll request must parse");
        };
        assert!(matches!(
            handle_request(&mut session, &poll_request),
            Response::Poll(None)
        ));
        assert_eq!(POLL, 24);
    }
}
