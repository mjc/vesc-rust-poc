use super::{
    AppDataHandler, AppDataPacket, AppDataReply, Output, Pads, Panel, Session,
    StatefulCallbackContext, now,
};
use vesc_protocol::buffer::{CursorError, LeWriter};

impl Session {
    fn arm(&mut self, time: u32) -> bool {
        let Some(r) = self.reading else {
            return false;
        };
        if self.armed
            || self.driving
            || r.frame.pads != Pads::Released
            || r.reject(false).is_some()
            || time.wrapping_sub(r.frame.acquired_us) > 3000
            || r.erpm.abs() > 70.
            || r.frame.sample.speed.abs() > 0.1
            || r.frame.sample.iq.abs() > 0.5
        {
            return false;
        }
        self.generation = self.generation.wrapping_add(1);
        self.selected = time;
        self.timing.stop = super::timing::Cause::None;
        self.trace.reset();
        self.armed = true;
        self.stage = 1;
        self.predicted = 0.;
        true
    }

    pub(super) fn packet(
        &mut self,
        data: &[u8],
        time: u32,
        motor: &impl Output,
    ) -> Option<[u8; 64]> {
        self.watchdog(time, motor);
        let action = data.strip_prefix(b"KEEL\x02")?;
        let mut accepted = true;
        match action {
            [0] => {}
            [3] => self.stop(0, motor),
            [5] => return self.timing.encode(self.count, self.armed).ok(),
            [6..=8, ..] if !self.armed => return self.trace.packet(action),
            // Old clients label commands 1 and 2 as 2 A and 6 A. Reject both.
            [4, a, b, c, d] => {
                let token = u32::from_le_bytes([*a, *b, *c, *d]);
                accepted = self.challenge.take() == Some(token)
                    && time.wrapping_sub(token) < 750_000
                    && self.arm(time);
            }
            _ => return None,
        }
        if !self.armed {
            self.challenge = Some(time);
        }
        self.encode(time, accepted).ok()
    }

    fn encode(&self, time: u32, accepted: bool) -> Result<[u8; 64], CursorError> {
        let mut bytes = [0; 64];
        let mut w = LeWriter::new(&mut bytes);
        w.write_bytes(b"KEEL\x02")?;
        w.write_u8(u8::from(accepted))?;
        w.write_u8(u8::from(self.armed))?;
        w.write_u8(self.stage)?;
        w.write_u32(time)?;
        w.write_u32(self.count)?;
        w.write_u32(self.processed)?;
        w.write_u32(self.max_work_us)?;
        let Some(r) = self.reading else {
            return Ok(bytes);
        };
        let s = r.frame.sample;
        for value in [
            r.adc[0],
            r.adc[1],
            -s.pitch.to_degrees(),
            r.erpm,
            s.iq,
            self.issued,
            r.volts,
            self.predicted,
            r.frame.roll.to_degrees(),
        ] {
            w.write_f32(value)?;
        }
        // Keep the acquisition clock distinct from the reply challenge at byte 8.
        w.write_u32(r.frame.acquired_us)?;
        Ok(bytes)
    }
}

impl AppDataHandler for Panel {
    type State = Session;
    fn handle(
        ctx: &mut StatefulCallbackContext<'_, Session>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        let fw = ctx.firmware();
        if let Some(bytes) =
            ctx.with_state_mut(|s| s.packet(packet.as_bytes(), now(fw), &fw.motor()))
        {
            let _ = reply.write(&bytes);
        }
    }
}
