//! Near-level, non-actuating prediction from one IMU callback.
use super::Session;
use vescpkg_rs::{ImuReadHandler, ImuReadSample, StatefulCallbackContext};

#[derive(Clone, Copy, Default)]
pub(super) struct Preview {
    state: u8,
    count: u32,
    ticks: u32,
    fields: [f32; 5],
}

#[derive(Clone, Copy, vescpkg_rs::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 1], endian = "le")]
struct PreviewReply {
    code: u8,
    state: u8,
    reserved: u8,
    count: u32,
    ticks: u32,
    now: u32,
    first_move: f32,
    angle: f32,
    rate: f32,
    iq: f32,
    amps: f32,
}

impl Preview {
    pub(super) fn encode(self, now: u32) -> [u8; 40] {
        let [first_move, angle, rate, iq, amps] = self.fields;
        PreviewReply {
            code: 0x83,
            state: self.state,
            reserved: 0,
            count: self.count,
            ticks: self.ticks,
            now,
            first_move,
            angle,
            rate,
            iq,
            amps,
        }
        .to_wire_bytes()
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
