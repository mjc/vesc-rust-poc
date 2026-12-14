use super::wire::{ConfigReply, DiagnosticsReply, PersistenceReply, StatusReply};
use super::{
    AppDataHandler, AppDataPacket, AppDataReply, Current, Micros, Output, Pads, Panel, Session,
    Speed, StatefulCallbackContext, TimestampUs, now,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum PanelRequest<'a> {
    Status,
    Stop,
    Timing,
    Trace(super::trace::TraceRequest),
    ConfigRead,
    Persistence,
    ConfigWrite {
        eq: u8,
        payload: &'a [u8],
    },
    Diagnostics,
    Arm {
        mode: super::ArmedMode,
        token: TimestampUs,
    },
}

impl<'a> PanelRequest<'a> {
    pub(super) fn parse(data: &'a [u8]) -> Option<Self> {
        let action = data.strip_prefix(b"KEEL\x02")?;
        match action {
            [0] => Some(Self::Status),
            [3] => Some(Self::Stop),
            [4, a, b, c, d] => Some(Self::Arm {
                mode: super::ArmedMode::Handtest,
                token: TimestampUs::from_micros(u32::from_le_bytes([*a, *b, *c, *d])),
            }),
            [5] => Some(Self::Timing),
            [6..=8, ..] => Some(Self::Trace(super::trace::TraceRequest::parse(action)?)),
            [9, a, b, c, d] => Some(Self::Arm {
                mode: super::ArmedMode::Ride,
                token: TimestampUs::from_micros(u32::from_le_bytes([*a, *b, *c, *d])),
            }),
            [10] => Some(Self::ConfigRead),
            [11, eq, payload @ ..] if payload.len() == 49 => {
                Some(Self::ConfigWrite { eq: *eq, payload })
            }
            [12] => Some(Self::Diagnostics),
            [13] => Some(Self::Persistence),
            _ => None,
        }
    }
}

struct ValidatedArmRequest {
    mode: super::ArmedMode,
}

impl Session {
    fn validate_arm_request(
        &mut self,
        time: TimestampUs,
        now_ticks: Option<vescpkg_rs::TimestampTicks>,
        mode: super::ArmedMode,
        token: TimestampUs,
    ) -> Option<ValidatedArmRequest> {
        let super::ControlState::Disarmed {
            challenge: Some(challenge),
        } = self.control
        else {
            return None;
        };

        // An arm attempt consumes its challenge, including a rejected attempt.
        self.control = super::ControlState::Disarmed { challenge: None };
        if challenge.token != token || !Self::challenge_valid(challenge, time, now_ticks) {
            return None;
        }

        let r = self.reading?;
        if r.frame.pads != Pads::Released
            || r.reject(super::Motion::Idle).is_some()
            || time.elapsed_since(r.frame.acquired) > Micros::from_millis(3)
            || r.erpm.as_revolutions_per_minute().abs() > 70.0
            || r.frame.sample.speed.abs() > Speed::from_meters_per_second(0.1)
            || r.frame.sample.iq.abs() > Current::from_amps(0.5)
        {
            return None;
        }
        Some(ValidatedArmRequest { mode })
    }

    fn arm(&mut self, request: &ValidatedArmRequest) {
        self.generation = self.generation.wrapping_add(1);
        self.timing.stop = super::timing::Cause::None;
        self.trace.reset();
        self.control = super::ControlState::waiting(request.mode);
        self.predicted = Current::ZERO;
    }

    #[cfg(test)]
    pub(super) fn packet(
        &mut self,
        data: &[u8],
        time: TimestampUs,
        motor: &impl Output,
    ) -> Option<[u8; 64]> {
        self.packet_inner(data, time, None, motor)
    }

    fn packet_at(
        &mut self,
        data: &[u8],
        time: TimestampUs,
        now_ticks: vescpkg_rs::TimestampTicks,
        motor: &impl Output,
    ) -> Option<[u8; 64]> {
        self.packet_inner(data, time, Some(now_ticks), motor)
    }

    fn packet_inner(
        &mut self,
        data: &[u8],
        time: TimestampUs,
        now_ticks: Option<vescpkg_rs::TimestampTicks>,
        motor: &impl Output,
    ) -> Option<[u8; 64]> {
        let request = PanelRequest::parse(data)?;
        self.watchdog_at(time, motor);
        let accepted = match request {
            PanelRequest::Status => true,
            PanelRequest::Stop => {
                self.stop(motor);
                true
            }
            PanelRequest::Timing => return Some(self.timing.encode(self.count, self.is_armed())),
            PanelRequest::Trace(request) => {
                return match self.control.panel_access() {
                    super::PanelAccess::Available => self.trace.packet(request),
                    super::PanelAccess::Busy => None,
                };
            }
            PanelRequest::ConfigRead => return Some(self.encode_config(10, true)),
            PanelRequest::Persistence => return Some(self.encode_persistence(true)),
            PanelRequest::ConfigWrite { eq, payload } => {
                let accepted = match self.control.panel_access() {
                    super::PanelAccess::Available => {
                        self.apply_app_data_config(eq, payload).is_ok()
                    }
                    super::PanelAccess::Busy => false,
                };
                return Some(self.encode_config(11, accepted));
            }
            PanelRequest::Diagnostics => return Some(self.encode_diagnostics(time)),
            PanelRequest::Arm { mode, token } => {
                match self.validate_arm_request(time, now_ticks, mode, token) {
                    Some(request) => {
                        self.arm(&request);
                        true
                    }
                    None => false,
                }
            }
        };
        if let super::ControlState::Disarmed { challenge } = &mut self.control {
            *challenge = Some(super::ArmChallenge {
                token: time,
                timer: now_ticks.map(vescpkg_rs::WrappingTimer::started_at),
            });
        }
        Some(self.encode(time, accepted))
    }

    fn challenge_valid(
        challenge: super::ArmChallenge,
        time: TimestampUs,
        now_ticks: Option<vescpkg_rs::TimestampTicks>,
    ) -> bool {
        if let (Some(timer), Some(now)) = (challenge.timer, now_ticks) {
            !timer.older_than(now, vescpkg_rs::VescSeconds::from_seconds(0.75))
        } else {
            time.elapsed_since(challenge.token) < Micros::from_millis(750)
        }
    }

    fn encode(&self, time: TimestampUs, accepted: bool) -> [u8; 64] {
        let fields = self.reading.as_ref().map_or_else(
            || (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0),
            |r| {
                let s = r.frame.sample;
                (
                    r.adc[0].as_volts(),
                    r.adc[1].as_volts(),
                    -s.pitch.as_degrees(),
                    r.erpm.as_revolutions_per_minute(),
                    s.iq.as_amps(),
                    self.control.issued().as_amps(),
                    r.volts.as_volts(),
                    self.predicted.as_amps(),
                    r.frame.roll.as_degrees(),
                    r.frame.acquired.as_micros(),
                )
            },
        );
        let (adc0, adc1, pitch, erpm, iq, issued, volts, predicted, roll, acquired_us) = fields;
        StatusReply {
            accepted,
            mode: self.mode_code(),
            stage: self.control.stage(),
            time_us: time.as_micros(),
            count: self.count,
            processed: self.processed,
            max_work_us: self.max_work.as_micros(),
            adc0,
            adc1,
            pitch,
            erpm,
            iq,
            issued,
            volts,
            predicted,
            roll,
            acquired_us,
        }
        .to_wire_bytes()
    }

    fn encode_config(&self, op: u8, accepted: bool) -> [u8; 64] {
        let c = self.settings;
        let board = c.board();
        ConfigReply {
            operation: op,
            accepted,
            mode: board.mode() as u8,
            radius_m: board.radius_m(),
            kt_nm_per_a: board.kt_nm_per_a(),
            mass_kg: board.mass_kg(),
            wheel_inertia_kg_m2: board.wheel_inertia_kg_m2(),
            posture_gain_deg_per_grade: board.posture_gain_deg_per_grade(),
            drive_a: c.drive_a(),
            brake_a: c.brake_a(),
            discharge_a: c.discharge_a(),
            charge_a: c.charge_a(),
            min_v: c.min_v(),
            max_v: c.max_v(),
            pole_pairs: board.pole_pairs(),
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

    pub(crate) fn apply_app_data_config(
        &mut self,
        eq: u8,
        p: &[u8],
    ) -> Result<(), super::settings::ConfigApplyError> {
        let parsed = super::settings::KeelSettings::parse_app_data_edit(eq, p, self.settings)
            .map_err(super::settings::ConfigApplyError::Parse)?;
        self.apply_settings(parsed)
    }

    fn encode_diagnostics(&self, time: TimestampUs) -> [u8; 64] {
        let d = self.diagnostics;
        DiagnosticsReply {
            mode: self.mode_code(),
            stage: self.control.stage(),
            time_us: time.as_micros(),
            speed: d.speed.as_meters_per_second(),
            equilibrium: d.equilibrium.as_amps(),
            attitude: d.attitude.as_amps(),
            pushback: d.pushback.as_degrees(),
            margin: d.margin.as_ratio(),
            duty: d.duty.as_ratio(),
            motor_c: d.motor_temp.as_degrees_celsius(),
            fet_c: d.fet_temp.as_degrees_celsius(),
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

#[cfg(test)]
mod request_tests {
    use super::{super::ArmedMode, PanelRequest, TimestampUs};

    #[test]
    fn parses_supported_requests_and_rejects_malformed_envelopes() {
        assert_eq!(
            PanelRequest::parse(b"KEEL\x02\x00"),
            Some(PanelRequest::Status)
        );
        assert_eq!(PanelRequest::parse(b"KEEL\x02\x01"), None);
        assert_eq!(PanelRequest::parse(b"KEEL\x02\x02"), None);
        assert_eq!(
            PanelRequest::parse(b"KEEL\x02\x04\x78\x56\x34\x12"),
            Some(PanelRequest::Arm {
                mode: ArmedMode::Handtest,
                token: TimestampUs::from_micros(0x1234_5678),
            })
        );
        assert_eq!(PanelRequest::parse(b"KEEL\x02\x04\x01"), None);
        assert_eq!(
            PanelRequest::parse(b"KEEL\x02\x06"),
            Some(PanelRequest::Trace(
                super::super::trace::TraceRequest::Summary
            ))
        );
        assert_eq!(PanelRequest::parse(b"KEEL\x02\x07\0\0\0\0\0"), None);
        let mut config = [0; 56];
        config[..7].copy_from_slice(b"KEEL\x02\x0b\x03");
        assert!(
            matches!(PanelRequest::parse(&config), Some(PanelRequest::ConfigWrite { eq: 3, payload }) if payload.len() == 49)
        );
        assert_eq!(PanelRequest::parse(&config[..55]), None);
    }
}
