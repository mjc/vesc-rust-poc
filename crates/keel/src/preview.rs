//! Near-level, non-actuating prediction from one IMU callback.
use super::{CursorError, LeWriter, PREFIX, Session};
use vescpkg_rs::{ImuReadHandler, ImuReadSample, StatefulCallbackContext};

#[derive(Clone, Copy, Default)]
pub(super) struct Preview {
    state: u8,
    count: u32,
    ticks: u32,
    fields: [f32; 5],
}

impl Preview {
    pub(super) fn encode(self, now: u32) -> Result<[u8; 40], CursorError> {
        let mut bytes = [0; 40];
        let mut writer = LeWriter::new(&mut bytes);
        writer.write_bytes(PREFIX)?;
        writer.write_u8(0x83)?;
        writer.write_u8(self.state)?;
        writer.write_u8(0)?;
        writer.write_u32(self.count)?;
        writer.write_u32(self.ticks)?;
        writer.write_u32(now)?;
        for value in self.fields {
            writer.write_f32(value)?;
        }
        Ok(bytes)
    }
}

pub(super) struct Predict;

impl ImuReadHandler for Predict {
    type State = Session;
    fn read(ctx: &mut StatefulCallbackContext<'_, Session>, sample: ImuReadSample) {
        let firmware = ctx.firmware();
        let clock = firmware.clock();
        let ticks = clock.now().as_ticks();
        let imu = firmware.imu();
        let motor = firmware.telemetry();
        let fault = motor.firmware_fault().active_and_wire_code().0;
        let ready = imu.is_ready();
        let pitch = imu.pitch().as_degrees();
        let roll = imu.roll().as_radians();
        let iq = motor.q_axis_current().map(vescpkg_rs::QCurrent::as_amps);
        let dt = sample.period().as_seconds();
        let rate = -sample.angular_rate().pitch().as_radians_per_second();
        ctx.with_state_mut(|session| {
            let mut next = Preview {
                count: session.preview.count.wrapping_add(1),
                ticks,
                ..Preview::default()
            };
            next.state = if fault {
                3
            } else if !ready {
                2
            } else if let Some(iq) = iq
                && (0.0001..=0.01).contains(&dt)
                && roll.abs() <= 0.05
            {
                let zero = session
                    .calibration
                    .map_or(0., |c| f32::from(c.values().3) / 10.);
                let angle = (zero - pitch).to_radians();
                if let Some(amps) = keel_core::first_move(angle, rate, iq) {
                    next.fields = [dt, angle, rate, iq, amps];
                    1
                } else {
                    4
                }
            } else {
                4
            };
            session.preview = next;
        });
    }
}
