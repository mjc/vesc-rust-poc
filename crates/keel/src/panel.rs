use super::wire::{
    ArmCommand, ConfigReply, ConfigWritePayload, DiagnosticsReply, PersistenceReply, StatusReply,
};
use super::{
    AppDataHandler, AppDataPacket, AppDataReply, Output, Pads, Panel, Session,
    StatefulCallbackContext, now,
};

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
        self.selected_timer = None;
        self.timing.stop = super::timing::Cause::None;
        self.trace.reset();
        self.armed = true;
        self.mode = mode;
        self.stage = 1;
        self.predicted = 0.;
        true
    }

    #[cfg(test)]
    pub(super) fn packet(
        &mut self,
        data: &[u8],
        time: u32,
        motor: &impl Output,
    ) -> Option<[u8; 64]> {
        self.packet_inner(data, time, None, motor)
    }

    fn packet_at(
        &mut self,
        data: &[u8],
        time: u32,
        now_ticks: vescpkg_rs::TimestampTicks,
        motor: &impl Output,
    ) -> Option<[u8; 64]> {
        self.packet_inner(data, time, Some(now_ticks), motor)
    }

    fn packet_inner(
        &mut self,
        data: &[u8],
        time: u32,
        now_ticks: Option<vescpkg_rs::TimestampTicks>,
        motor: &impl Output,
    ) -> Option<[u8; 64]> {
        self.watchdog_at(time, now_ticks, motor);
        let action = data.strip_prefix(b"KEEL\x02")?;
        let mut accepted = true;
        match action {
            [0] => {}
            [3] => self.stop(0, motor),
            [5] => return Some(self.timing.encode(self.count, self.armed)),
            [6..=8, ..]
                if !self.armed
                    || (self.mode == super::ArmMode::Ride && !self.driving && self.stage != 3) =>
            {
                return self.trace.packet(action);
            }
            [10] => return Some(self.encode_config(10, true)),
            [13] => return Some(self.encode_persistence(true)),
            [11, eq, ..] => {
                let accepted = (!self.armed
                    || (self.mode == super::ArmMode::Ride && !self.driving && self.stage != 3))
                    && self.decode_config(*eq, action.get(2..).unwrap_or_default());
                return Some(self.encode_config(11, accepted));
            }
            [12] => return Some(self.encode_diagnostics(time)),
            // Old clients label commands 1 and 2 as 2 A and 6 A. Reject both.
            [4, ..] => {
                let command = ArmCommand::decode(data)?;
                let token = command.token;
                accepted = self.challenge.take() == Some(token)
                    && self.challenge_valid(token, time, now_ticks)
                    && self.arm(time, super::ArmMode::Handtest);
                if accepted {
                    self.selected_timer = now_ticks.map(vescpkg_rs::WrappingTimer::started_at);
                }
            }
            [9, ..] => {
                let command = ArmCommand::decode(data)?;
                let token = command.token;
                accepted = self.challenge.take() == Some(token)
                    && self.challenge_valid(token, time, now_ticks)
                    && self.arm(time, super::ArmMode::Ride);
                if accepted {
                    self.selected_timer = now_ticks.map(vescpkg_rs::WrappingTimer::started_at);
                }
            }
            _ => return None,
        }
        if !self.armed {
            self.challenge = Some(time);
            self.challenge_timer = now_ticks.map(vescpkg_rs::WrappingTimer::started_at);
        }
        Some(self.encode(time, accepted))
    }

    fn challenge_valid(
        &self,
        token: u32,
        time: u32,
        now_ticks: Option<vescpkg_rs::TimestampTicks>,
    ) -> bool {
        if let (Some(timer), Some(now)) = (self.challenge_timer, now_ticks) {
            !timer.older_than(now, vescpkg_rs::VescSeconds::from_seconds(0.75))
        } else {
            time.wrapping_sub(token) < 750_000
        }
    }

    fn encode(&self, time: u32, accepted: bool) -> [u8; 64] {
        let Some(r) = self.reading else {
            return StatusReply {
                accepted,
                mode: self.mode as u8,
                stage: self.stage,
                time_us: time,
                count: self.count,
                processed: self.processed,
                max_work_us: self.max_work_us,
                adc0: 0.,
                adc1: 0.,
                pitch: 0.,
                erpm: 0.,
                iq: 0.,
                issued: 0.,
                volts: 0.,
                predicted: 0.,
                roll: 0.,
                acquired_us: 0,
            }
            .to_wire_bytes();
        };
        let s = r.frame.sample;
        StatusReply {
            accepted,
            mode: self.mode as u8,
            stage: self.stage,
            time_us: time,
            count: self.count,
            processed: self.processed,
            max_work_us: self.max_work_us,
            adc0: r.adc[0],
            adc1: r.adc[1],
            pitch: -s.pitch.to_degrees(),
            erpm: r.erpm,
            iq: s.iq,
            issued: self.issued,
            volts: r.volts,
            predicted: self.predicted,
            roll: r.frame.roll.to_degrees(),
            acquired_us: r.frame.acquired_us,
        }
        .to_wire_bytes()
    }

    fn encode_config(&self, op: u8, accepted: bool) -> [u8; 64] {
        let c = self.config;
        ConfigReply {
            operation: op,
            accepted,
            mode: c.board.mode as u8,
            radius_m: c.board.radius_m,
            kt_nm_per_a: c.board.kt_nm_per_a,
            mass_kg: c.board.mass_kg,
            wheel_inertia_kg_m2: c.board.wheel_inertia_kg_m2,
            posture_gain_deg_per_grade: c.board.posture_gain_deg_per_grade,
            drive_a: c.drive_a,
            brake_a: c.brake_a,
            discharge_a: c.discharge_a,
            charge_a: c.charge_a,
            min_v: c.min_v,
            max_v: c.max_v,
            pole_pairs: c.board.pole_pairs,
            reserved: [0; 10],
        }
        .to_wire_bytes()
    }

    fn encode_persistence(&self, accepted: bool) -> [u8; 64] {
        PersistenceReply {
            accepted,
            status: self.config_persistence_status() as u8,
            generation: self.config_revision,
            has_saved_generation: self.saved_config_revision.is_some(),
            saved_generation: self.saved_config_revision.unwrap_or_default(),
            reserved: [0; 47],
        }
        .to_wire_bytes()
    }

    fn decode_config(&mut self, eq: u8, p: &[u8]) -> bool {
        if p.len() != 49
            || eq > 1
            || p.first() != Some(&0)
            || p.get(47..)
                .is_none_or(|reserved| reserved.iter().any(|v| *v != 0))
        {
            return false;
        }
        let Some(payload) = ConfigWritePayload::decode(p) else {
            return false;
        };
        if payload.reserved != [0; 2] {
            return false;
        }
        let mut b = self.config.board;
        b.mode = if eq == 0 {
            super::EquilibriumMode::Physical
        } else {
            super::EquilibriumMode::Integral
        };
        b.radius_m = payload.radius_m;
        b.kt_nm_per_a = payload.kt_nm_per_a;
        b.mass_kg = payload.mass_kg;
        b.wheel_inertia_kg_m2 = payload.wheel_inertia_kg_m2;
        b.posture_gain_deg_per_grade = payload.posture_gain_deg_per_grade;
        b.pole_pairs = payload.pole_pairs;
        let vals = [
            payload.drive_a,
            payload.brake_a,
            payload.discharge_a,
            payload.charge_a,
            payload.min_v,
            payload.max_v,
        ];
        let [drive, brake, discharge, charge, min_v, max_v] = vals;
        let charge_is_panel_value = (0.0..=30.0).contains(&charge);
        let charge_preserves_existing_value = charge.to_bits() == self.config.charge_a.to_bits();
        let valid = b.validate().is_some()
            && drive.is_finite()
            && (1. ..=60.).contains(&drive)
            && brake.is_finite()
            && (1. ..=60.).contains(&brake)
            && discharge.is_finite()
            && (1. ..=60.).contains(&discharge)
            && charge.is_finite()
            && (charge_is_panel_value || charge_preserves_existing_value)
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
            self.sync_config_image();
            let _replaced = self
                .eeprom_persist
                .request((self.config, self.resistance_ohm), false);
            self.generation = self.generation.wrapping_add(1);
            self.config_revision = self.config_revision.wrapping_add(1);
            self.challenge = None;
        }
        valid
    }
    fn encode_diagnostics(&self, time: u32) -> [u8; 64] {
        let d = self.diagnostics;
        DiagnosticsReply {
            mode: self.mode as u8,
            stage: self.stage,
            time_us: time,
            speed: d.speed,
            equilibrium: d.equilibrium,
            attitude: d.attitude,
            pushback: d.pushback,
            margin: d.margin,
            duty: d.duty,
            motor_c: d.motor_c,
            fet_c: d.fet_c,
            grade_x100: d.grade * 100.,
            reserved: [0; 16],
        }
        .to_wire_bytes()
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
        if let Some(bytes) = ctx.with_state_mut(|s| {
            s.packet_at(packet.as_bytes(), now(fw), fw.clock().now(), &fw.motor())
        }) {
            let _ = reply.write(&bytes);
        }
    }
}
