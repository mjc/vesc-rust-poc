use super::wire::{ConfigReply, DiagnosticsReply, PersistenceReply, StatusReply};
mod lcm;
use super::{
    AppDataHandler, AppDataPacket, AppDataReply, Current, Output, Pads, Panel, Session, Speed,
    StatefulCallbackContext, SystemInstant, TickDuration,
};

#[derive(Clone, Copy)]
enum ConfigOperation {
    Read,
    Write,
}

impl ConfigOperation {
    const fn wire_code(self) -> u8 {
        match self {
            Self::Read => 10,
            Self::Write => 11,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum PanelRequest {
    Status,
    Stop,
    Timing,
    Trace(super::trace::TraceRequest),
    ConfigRead,
    Persistence,
    ConfigWrite {
        mode: keel_protocol::EquilibriumMode,
        payload: keel_protocol::ConfigWritePayload,
    },
    Diagnostics,
    Arm {
        mode: super::ArmedMode,
        token: SystemInstant,
    },
}

impl PanelRequest {
    pub(super) fn parse(data: &[u8]) -> Option<Self> {
        match keel_protocol::Request::parse(data).ok()? {
            keel_protocol::Request::Status => Some(Self::Status),
            keel_protocol::Request::Stop => Some(Self::Stop),
            keel_protocol::Request::Timing => Some(Self::Timing),
            keel_protocol::Request::Trace(request) => Some(Self::Trace(match request {
                keel_protocol::TraceRequest::Summary => super::trace::TraceRequest::Summary,
                keel_protocol::TraceRequest::Page { id, offset } => {
                    super::trace::TraceRequest::Page {
                        id,
                        start: offset,
                        count: 2,
                    }
                }
                keel_protocol::TraceRequest::Resume { id } => {
                    super::trace::TraceRequest::Resume { id }
                }
                keel_protocol::TraceRequest::Targets { id, offset } => {
                    super::trace::TraceRequest::Targets { id, offset }
                }
            })),
            keel_protocol::Request::ConfigRead => Some(Self::ConfigRead),
            keel_protocol::Request::Persistence => Some(Self::Persistence),
            keel_protocol::Request::ConfigWrite { mode, payload } => {
                Some(Self::ConfigWrite { mode, payload })
            }
            keel_protocol::Request::Diagnostics => Some(Self::Diagnostics),
            keel_protocol::Request::Arm { mode, token } => Some(Self::Arm {
                mode: match mode {
                    keel_protocol::ArmMode::Handtest => super::ArmedMode::Handtest,
                    keel_protocol::ArmMode::Ride => super::ArmedMode::Ride,
                },
                token: SystemInstant::from_ticks(token),
            }),
        }
    }
}

struct ValidatedArmRequest {
    mode: super::ArmedMode,
}

impl Session {
    fn validate_arm_request(
        &mut self,
        now: SystemInstant,
        mode: super::ArmedMode,
        token: SystemInstant,
    ) -> Option<ValidatedArmRequest> {
        let super::ControlState::Disarmed {
            challenge: Some(issued_at),
        } = self.control
        else {
            return None;
        };

        // An arm attempt consumes its challenge, including a rejected attempt.
        self.control = super::ControlState::Disarmed { challenge: None };
        if issued_at != token
            || now.wrapping_duration_since(issued_at)
                > TickDuration::from_ticks(keel_protocol::CHALLENGE_MAX_AGE_TICKS)
        {
            return None;
        }

        let reading = self.reading()?;
        if reading.frame.pads != Pads::Released
            || reading.reject(super::Motion::Idle).is_some()
            || now.wrapping_duration_since(reading.frame.acquired) > TickDuration::from_ticks(30)
            || reading.erpm.as_revolutions_per_minute().abs() > 70.0
            || reading.frame.sample.speed.abs() > Speed::from_meters_per_second(0.1)
            || reading.frame.sample.iq.abs() > Current::from_amps(0.5)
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

    pub(crate) fn packet(
        &mut self,
        data: &[u8],
        now: SystemInstant,
        motor: &impl Output,
    ) -> Option<[u8; 64]> {
        let request = PanelRequest::parse(data)?;
        self.watchdog_at(now, motor);
        let accepted = match request {
            PanelRequest::Status => true,
            PanelRequest::Stop => {
                self.stop(motor);
                true
            }
            PanelRequest::Timing => {
                return Some(self.timing.encode(self.sample_count(), self.is_armed()));
            }
            PanelRequest::Trace(request) => {
                return match self.control.panel_access() {
                    super::PanelAccess::Available => self.trace.packet(request),
                    super::PanelAccess::Busy => None,
                };
            }
            PanelRequest::ConfigRead => {
                return Some(self.encode_config(ConfigOperation::Read, true));
            }
            PanelRequest::Persistence => return Some(self.encode_persistence(true)),
            PanelRequest::ConfigWrite { mode, payload } => {
                let accepted = match self.control.panel_access() {
                    super::PanelAccess::Available => {
                        self.apply_app_data_config(mode, payload).is_ok()
                    }
                    super::PanelAccess::Busy => false,
                };
                return Some(self.encode_config(ConfigOperation::Write, accepted));
            }
            PanelRequest::Diagnostics => return Some(self.encode_diagnostics(now)),
            PanelRequest::Arm { mode, token } => {
                match self.validate_arm_request(now, mode, token) {
                    Some(request) => {
                        self.arm(&request);
                        true
                    }
                    None => false,
                }
            }
        };
        if let super::ControlState::Disarmed { challenge } = &mut self.control {
            *challenge = Some(now);
        }
        Some(self.encode(now, accepted))
    }

    fn encode(&self, now: SystemInstant, accepted: bool) -> [u8; 64] {
        let fields = self.reading().map_or_else(
            || (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0),
            |reading| {
                let sample = reading.frame.sample;
                (
                    reading.adc[0].as_volts(),
                    reading.adc[1].as_volts(),
                    -sample.pitch.as_degrees(),
                    reading.erpm.as_revolutions_per_minute(),
                    sample.iq.as_amps(),
                    self.control.issued().as_amps(),
                    reading.volts.as_volts(),
                    self.predicted.as_amps(),
                    reading.frame.roll.as_degrees(),
                    reading.frame.acquired.as_ticks(),
                )
            },
        );
        let (adc0, adc1, pitch, erpm, iq, issued, volts, predicted, roll, acquired_ticks) = fields;
        StatusReply {
            accepted,
            mode: self.mode_code(),
            stage: self.control.stage(),
            time_ticks: now.as_ticks(),
            count: self.sample_count(),
            processed: self.processed,
            max_work_us: vesc_protocol::buffer::saturating_trunc_f32_to_u32(
                self.max_work.as_seconds() * 1e6,
            ),
            adc0,
            adc1,
            pitch,
            erpm,
            iq,
            issued,
            volts,
            predicted,
            roll,
            acquired_ticks,
        }
        .to_wire_bytes()
    }

    fn encode_config(&self, op: ConfigOperation, accepted: bool) -> [u8; 64] {
        let settings = self.settings;
        let board = settings.board();
        ConfigReply {
            operation: op.wire_code(),
            accepted,
            mode: board.mode().wire_code(),
            radius_m: board.radius_m(),
            kt_nm_per_a: board.kt_nm_per_a(),
            mass_kg: board.mass_kg(),
            wheel_inertia_kg_m2: board.wheel_inertia_kg_m2(),
            posture_gain_deg_per_grade: board.posture_gain_deg_per_grade(),
            drive_a: settings.drive_a(),
            brake_a: settings.brake_a(),
            discharge_a: settings.discharge_a(),
            charge_a: settings.charge_a(),
            min_v: settings.min_v(),
            max_v: settings.max_v(),
            pole_pairs: board.pole_pairs(),
            reserved: [0; 10],
        }
        .to_wire_bytes()
    }

    fn encode_persistence(&self, accepted: bool) -> [u8; 64] {
        PersistenceReply {
            accepted,
            status: self.config_persistence_status().id(),
            generation: self.config_revision,
            has_saved_generation: self.saved_config_revision.is_some(),
            saved_generation: self.saved_config_revision.unwrap_or_default(),
            reserved: [0; 47],
        }
        .to_wire_bytes()
    }

    pub(crate) fn apply_app_data_config(
        &mut self,
        mode: keel_protocol::EquilibriumMode,
        payload: keel_protocol::ConfigWritePayload,
    ) -> Result<(), super::settings::ConfigApplyError> {
        let parsed =
            super::settings::KeelSettings::parse_app_data_edit(mode, payload, self.settings)
                .map_err(super::settings::ConfigApplyError::Parse)?;
        self.apply_settings(parsed)
    }

    fn encode_diagnostics(&self, now: SystemInstant) -> [u8; 64] {
        let diagnostics = self.diagnostics;
        DiagnosticsReply {
            mode: self.mode_code(),
            stage: self.control.stage(),
            time_ticks: now.as_ticks(),
            speed: diagnostics.speed.as_meters_per_second(),
            equilibrium: diagnostics.equilibrium.as_amps(),
            attitude: diagnostics.attitude.as_amps(),
            pushback: diagnostics.pushback.as_degrees(),
            margin: diagnostics.margin.as_ratio(),
            duty: diagnostics.duty.as_ratio(),
            motor_c: diagnostics.motor_temp.as_degrees_celsius(),
            fet_c: diagnostics.fet_temp.as_degrees_celsius(),
            grade_x100: diagnostics.grade * 100.,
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
        let bytes = packet.as_bytes();
        if let Some(request) = lcm::Request::parse(bytes) {
            let response = ctx.with_state_mut(|session| lcm::handle_request(session, &request));
            match response {
                lcm::Response::Poll(snapshot) => match snapshot {
                    Some(snapshot) => {
                        let telemetry = lcm::Telemetry::sample(&fw.telemetry());
                        let bytes = snapshot.encode(telemetry);
                        let _ = reply.write(&bytes);
                    }
                    None => {
                        let _ = reply.write(&[101, 24]);
                    }
                },
                lcm::Response::DeviceInfo(info) => {
                    let _ = reply.write(info.as_slice());
                }
                lcm::Response::LightInfo(bytes) => {
                    let _ = reply.write(&bytes);
                }
            }
            return;
        }
        if let Some(bytes) = ctx.with_state_mut(|session| {
            session.packet(packet.as_bytes(), fw.clock().now(), &fw.motor())
        }) {
            let _ = reply.write(&bytes);
        }
    }
}

#[cfg(test)]
mod request_tests {
    use super::{super::ArmedMode, PanelRequest, SystemInstant};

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
                token: SystemInstant::from_ticks(0x1234_5678),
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
        config[..7].copy_from_slice(b"KEEL\x02\x0b\x00");
        assert_eq!(
            PanelRequest::parse(&config),
            Some(PanelRequest::ConfigWrite {
                mode: keel_protocol::EquilibriumMode::Physical,
                payload: keel_protocol::ConfigWritePayload {
                    reserved_mode: 0,
                    radius_m: 0.0,
                    kt_nm_per_a: 0.0,
                    mass_kg: 0.0,
                    wheel_inertia_kg_m2: 0.0,
                    posture_gain_deg_per_grade: 0.0,
                    drive_a: 0.0,
                    brake_a: 0.0,
                    discharge_a: 0.0,
                    charge_a: 0.0,
                    min_v: 0.0,
                    max_v: 0.0,
                    pole_pairs: 0,
                    reserved: [0; 2],
                }
            })
        );
        assert_eq!(PanelRequest::parse(&config[..55]), None);
        config[6] = 3;
        assert_eq!(PanelRequest::parse(&config), None);
    }
}
