use super::{
    AppDataHandler, AppDataPacket, AppDataReply, Output, Pads, Panel, Session,
    StatefulCallbackContext, now,
};
use vesc_protocol::buffer::{CursorError, LeWriter};

impl Session {
    fn arm(&mut self, time: u32, mode: super::ArmMode) -> bool {
        let Some(r) = self.reading else {
            return false;
        };
        if self.armed
            || self.driving
            || r.frame.pads != Pads::Released
            || r.reject(false, mode == super::ArmMode::Ride).is_some()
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
        self.mode = mode;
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
            [6..=8, ..]
                if !self.armed
                    || (self.mode == super::ArmMode::Ride && !self.driving && self.stage != 3) =>
            {
                return self.trace.packet(action);
            }
            [10] => return Some(self.encode_config(10, true)),
            [11, eq, ..] => {
                let accepted = (!self.armed
                    || (self.mode == super::ArmMode::Ride && !self.driving && self.stage != 3))
                    && self.decode_config(*eq, &action[2..]);
                return Some(self.encode_config(11, accepted));
            }
            [12] => return Some(self.encode_diagnostics(time)),
            // Old clients label commands 1 and 2 as 2 A and 6 A. Reject both.
            [4, a, b, c, d] => {
                let token = u32::from_le_bytes([*a, *b, *c, *d]);
                accepted = self.challenge.take() == Some(token)
                    && time.wrapping_sub(token) < 750_000
                    && self.arm(time, super::ArmMode::Handtest);
            }
            [9, a, b, c, d] => {
                let token = u32::from_le_bytes([*a, *b, *c, *d]);
                accepted = self.challenge.take() == Some(token)
                    && time.wrapping_sub(token) < 750_000
                    && self.arm(time, super::ArmMode::Ride);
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
        w.write_u8(self.mode as u8)?;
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

    fn encode_config(&self, op: u8, accepted: bool) -> [u8; 64] {
        let c = self.config;
        let mut b = [0; 64];
        b[..6].copy_from_slice(&[75, 69, 69, 76, 2, op]);
        b[6] = u8::from(accepted);
        b[7] = c.board.mode as u8;
        let vals = [
            c.board.radius_m,
            c.board.kt_nm_per_a,
            c.board.mass_kg,
            c.board.wheel_inertia_kg_m2,
            c.board.posture_gain_deg_per_grade,
            c.drive_a,
            c.brake_a,
            c.discharge_a,
            c.charge_a,
            c.min_v,
            c.max_v,
        ];
        for (i, v) in vals.into_iter().enumerate() {
            b[8 + i * 4..12 + i * 4].copy_from_slice(&v.to_le_bytes());
        }
        b[52..54].copy_from_slice(&c.board.pole_pairs.to_le_bytes());
        b
    }
    fn decode_config(&mut self, eq: u8, p: &[u8]) -> bool {
        if p.len() != 49 || eq > 1 || p[0] != 0 || p[47..].iter().any(|v| *v != 0) {
            return false;
        }
        let f = |i: usize| f32::from_le_bytes(p[i..i + 4].try_into().unwrap_or([0; 4]));
        let mut b = self.config.board;
        b.mode = if eq == 0 {
            super::EquilibriumMode::Physical
        } else {
            super::EquilibriumMode::Integral
        };
        b.radius_m = f(1);
        b.kt_nm_per_a = f(5);
        b.mass_kg = f(9);
        b.wheel_inertia_kg_m2 = f(13);
        b.posture_gain_deg_per_grade = f(17);
        b.pole_pairs = u16::from_le_bytes([p[45], p[46]]);
        let vals = [f(21), f(25), f(29), f(33), f(37), f(41)];
        let [drive, brake, discharge, charge, min_v, max_v] = vals;
        let valid = b.validate().is_some()
            && drive.is_finite()
            && (1. ..=60.).contains(&drive)
            && brake.is_finite()
            && (1. ..=60.).contains(&brake)
            && discharge.is_finite()
            && (1. ..=60.).contains(&discharge)
            && charge.is_finite()
            && (0. ..=30.).contains(&charge)
            && min_v.is_finite()
            && (20. ..=80.).contains(&min_v)
            && max_v.is_finite()
            && (24. ..=90.).contains(&max_v)
            && min_v < max_v - 4.;
        if valid {
            self.config = super::Config {
                board: b,
                drive_a: drive,
                brake_a: brake,
                discharge_a: discharge,
                charge_a: charge,
                min_v,
                max_v,
            };
            let _replaced = self
                .eeprom_persist
                .request((self.config, self.resistance_ohm), false);
            self.generation = self.generation.wrapping_add(1);
            self.challenge = None;
        }
        valid
    }
    fn encode_diagnostics(&self, time: u32) -> [u8; 64] {
        let d = self.diagnostics;
        let mut b = [0; 64];
        b[..6].copy_from_slice(b"KEEL\x02\x0c");
        b[6] = self.mode as u8;
        b[7] = self.stage;
        b[8..12].copy_from_slice(&time.to_le_bytes());
        for (i, v) in [
            d.speed,
            d.equilibrium,
            d.attitude,
            d.pushback,
            d.margin,
            d.duty,
            d.motor_c,
            d.fet_c,
            d.grade * 100.,
        ]
        .into_iter()
        .enumerate()
        {
            b[12 + i * 4..16 + i * 4].copy_from_slice(&v.to_le_bytes());
        }
        b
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
