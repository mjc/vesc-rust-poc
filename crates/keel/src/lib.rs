//! Sensor-only Keel package.

#![no_std]
#![deny(warnings, clippy::pedantic)]
#![forbid(unsafe_code)]
#![forbid(unused_extern_crates)]
// An embedded package cannot unwind or print a useful panic report. Keep
// explicit crash shortcuts out of the production entrypoint and its modules.
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

#[cfg(test)]
extern crate std;

use keel_core::Calibration;
use vesc_protocol::buffer::{CursorError, LeReader, LeWriter};
use vescpkg_rs::prelude::*;
mod preview;
use preview::{Predict, Preview};

/// Keel's only mutable state. Unloading the package discards it.
#[derive(Default)]
pub struct Session {
    calibration: Option<Calibration>,
    preview: Preview,
}

/// Keel's diagnostic package entry point.
pub struct Keel;

impl VescPackage for Keel {
    type State = Session;

    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Session>, PackageStartError> {
        let mut started = start.install_runtime_state(Session::default())?;
        started.register_app_data::<Diagnostics>()?;
        started.register_imu_read_callback::<Predict>()?;
        Ok(started)
    }
}

struct Diagnostics;
vescpkg_rs::vesc_package!(
    Keel,
    state = Session,
    app_data = Diagnostics,
    imu_read = Predict,
    library
);

const PREFIX: &[u8; 5] = b"KEEL\x01";
const STATUS: u8 = 0x80;
const APPLIED: u8 = 0x81;
const REJECTED: u8 = 0x82;

#[derive(Clone, Copy)]
enum Request {
    Inspect,
    Configure(Option<Calibration>),
}

impl Request {
    fn parse(bytes: &[u8]) -> Option<Self> {
        match bytes.strip_prefix(PREFIX)? {
            [0] => Some(Self::Inspect),
            [1, payload @ ..] if payload.len() == 8 => {
                let mut reader = LeReader::new(payload);
                Some(Self::Configure(Calibration::new(
                    reader.read_u16().ok()?,
                    reader.read_u16().ok()?,
                    reader.read_u16().ok()?,
                    reader.read_i16().ok()?,
                )))
            }
            _ => None,
        }
    }
}

impl Session {
    fn handle(&mut self, request: Request) -> (u8, Option<Calibration>) {
        let code = match request {
            Request::Inspect => STATUS,
            Request::Configure(Some(calibration)) => {
                self.calibration = Some(calibration);
                self.preview = Preview::default();
                APPLIED
            }
            Request::Configure(None) => REJECTED,
        };
        (code, self.calibration)
    }
}

#[derive(Default)]
struct Sample {
    state: u8,
    fault: u8,
    raw: [f32; 3],
    derived: [f32; 3],
}

impl Sample {
    const WAITING: u8 = 0;
    const RAW: u8 = 1;
    const CALIBRATED: u8 = 2;
    const FAULT: u8 = 3;
    const INVALID: u8 = 4;

    fn read(
        imu: vescpkg_rs::FirmwareImu,
        motor: vescpkg_rs::FirmwareMotorTelemetry,
        calibration: Option<Calibration>,
    ) -> Self {
        let (active, code) = motor.firmware_fault().active_and_wire_code();
        if active {
            return Self {
                state: Self::FAULT,
                fault: code.wire_code(),
                ..Self::default()
            };
        }
        if !imu.is_ready() {
            return Self {
                state: Self::WAITING,
                ..Self::default()
            };
        }
        let invalid = Self {
            state: Self::INVALID,
            ..Self::default()
        };
        let Some(iq) = motor.q_axis_current() else {
            return invalid;
        };
        let erpm = motor.electrical_speed().rpm().as_revolutions_per_minute();
        let pitch = imu.pitch().as_degrees();
        let raw = [erpm, iq.as_amps(), pitch];
        if !raw.iter().all(|v| v.is_finite()) {
            return invalid;
        }
        let Some(settings) = calibration else {
            return Self {
                state: Self::RAW,
                raw,
                ..Self::default()
            };
        };
        let Some(motion) = settings.project(erpm, iq.as_amps(), pitch) else {
            return invalid;
        };
        Self {
            state: Self::CALIBRATED,
            fault: 0,
            raw,
            derived: [motion.speed_mps, motion.force_n, motion.pitch_deg],
        }
    }

    // All scalars little-endian. Absent calibration is all zeros. State,
    // never the numerical value, determines which readings are available.
    fn encode(
        &self,
        code: u8,
        calibration: Option<Calibration>,
        ticks: u32,
    ) -> Result<[u8; 44], CursorError> {
        let mut bytes = [0; 44];
        let mut writer = LeWriter::new(&mut bytes);
        writer.write_bytes(PREFIX)?;
        writer.write_u8(code)?;
        writer.write_u8(self.state)?;
        writer.write_u8(self.fault)?;
        let (radius, pairs, torque, zero) =
            calibration.map(Calibration::values).unwrap_or_default();
        writer.write_u16(radius)?;
        writer.write_u16(pairs)?;
        writer.write_u16(torque)?;
        writer.write_i16(zero)?;
        writer.write_u32(ticks)?;
        for &value in self.raw.iter().chain(&self.derived) {
            writer.write_f32(value)?;
        }
        Ok(bytes)
    }
}

impl AppDataHandler for Diagnostics {
    type State = Session;
    fn handle(
        ctx: &mut StatefulCallbackContext<'_, Session>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        if packet.as_bytes() == b"KEEL\x01\x02" {
            let preview = ctx.with_state_mut(|session| session.preview);
            let now = ctx.firmware().clock().now().as_ticks();
            if let Ok(bytes) = preview.encode(now) {
                let _ = reply.write(&bytes);
            }
            return;
        }
        let Some(request) = Request::parse(packet.as_bytes()) else {
            return;
        };
        let (code, settings) = ctx.with_state_mut(|session| session.handle(request));
        let firmware = ctx.firmware();
        let sample = Sample::read(firmware.imu(), firmware.telemetry(), settings);
        let ticks = firmware.clock().now().as_ticks();
        if let Ok(bytes) = sample.encode(code, settings, ticks) {
            let _ = reply.write(&bytes);
        }
    }
}

#[cfg(test)]
mod tests;
