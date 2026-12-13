use super::FloatOutBoyPackageState;
#[cfg(test)]
use crate::protocol::FloatOutBoyAppDataCommand as Command;
#[cfg(test)]
use crate::protocol::encode_float_out_boy_all_data_fault_response;
use crate::protocol::{
    FloatOutBoyAllDataPayloads, FloatOutBoyAllDataRequest, FloatOutBoyRealtimeDataHeader,
    FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeMotorTemperatures,
    FloatOutBoyRealtimeSelectedRequest, FloatOutBoyRealtimeTail,
    encode_float_out_boy_get_realtime_data_response_with_remote,
    encode_float_out_boy_info_response, encode_float_out_boy_realtime_data_ids_response,
    encode_float_out_boy_realtime_data_response_with_runtime,
    encode_float_out_boy_realtime_selected_response,
};
use vescpkg_rs::prelude::{
    AmpHoursCharged, AmpHoursDischarged, BatteryLevel, BatteryVoltage, FirmwareFault,
    FirmwareFaultWireCode, OdometerMeters, SignedRatio, TimestampTicks, TripDistance,
    WattHoursCharged, WattHoursDischarged,
};
use vescpkg_rs::{DataRecorderFlags, MotorTelemetry};

#[derive(Clone, Copy)]
pub(in crate::package) struct InfoSnapshot {
    hardware_led_mode_id: u8,
    internal_leds_operational: bool,
    data_recorder_capable: bool,
}

#[derive(Clone, Copy)]
pub(in crate::package) struct LegacyRealtimeSnapshot {
    all_data_payloads: FloatOutBoyAllDataPayloads,
    remote_input: SignedRatio,
    atr_accel_diff: f32,
}

#[derive(Clone, Copy)]
pub(in crate::package) struct RealtimeHeaderSnapshot {
    fatal_error: bool,
    data_recorder: DataRecorderFlags,
}

impl RealtimeHeaderSnapshot {
    fn into_header(
        self,
        payloads: &FloatOutBoyAllDataPayloads,
        timestamp: TimestampTicks,
    ) -> FloatOutBoyRealtimeDataHeader {
        FloatOutBoyRealtimeDataHeader::new(
            timestamp,
            payloads.ride_state(),
            payloads.footpad().state(),
            payloads.beep_reason(),
        )
        .with_fatal_error(self.fatal_error)
        .with_data_recorder(self.data_recorder)
    }
}

#[derive(Clone, Copy)]
pub(in crate::package) struct RealtimeDataSnapshot {
    all_data_payloads: FloatOutBoyAllDataPayloads,
    header: RealtimeHeaderSnapshot,
    tail: FloatOutBoyRealtimeTail,
    live_values: FloatOutBoyRealtimeLiveValues,
}

#[derive(Clone, Copy)]
pub(in crate::package) struct RealtimeSelectedSnapshot {
    all_data_payloads: FloatOutBoyAllDataPayloads,
    header: RealtimeHeaderSnapshot,
    live_values: FloatOutBoyRealtimeLiveValues,
}

#[derive(Clone, Copy)]
pub(in crate::package) struct RealtimeTelemetrySnapshot {
    motor_battery_voltage: BatteryVoltage,
    temperatures: FloatOutBoyRealtimeMotorTemperatures,
}

impl RealtimeTelemetrySnapshot {
    pub(in crate::package) fn sample(telemetry: &impl MotorTelemetry) -> Self {
        Self {
            motor_battery_voltage: BatteryVoltage::new(telemetry.input_voltage().voltage()),
            temperatures: FloatOutBoyRealtimeMotorTemperatures::new(
                telemetry.mosfet_temperature(),
                telemetry.motor_temperature(),
            ),
        }
    }
}

#[derive(Clone, Copy)]
struct Mode2TelemetrySnapshot {
    distance_abs: TripDistance,
    temperatures: FloatOutBoyRealtimeMotorTemperatures,
}

#[derive(Clone, Copy)]
struct Mode3TelemetrySnapshot {
    odometer: OdometerMeters,
    discharged_charge: AmpHoursDischarged,
    charged_charge: AmpHoursCharged,
    discharged_energy: WattHoursDischarged,
    charged_energy: WattHoursCharged,
    battery_level: BatteryLevel,
}

#[derive(Clone, Copy)]
pub(in crate::package) struct RuntimeAllDataTelemetrySnapshot {
    motor_battery_voltage: BatteryVoltage,
    mode2: Option<Mode2TelemetrySnapshot>,
    mode3: Option<Mode3TelemetrySnapshot>,
}

impl RuntimeAllDataTelemetrySnapshot {
    pub(in crate::package) fn sample(
        telemetry: &impl MotorTelemetry,
        include_mode2: bool,
        include_mode3: bool,
    ) -> Self {
        Self {
            motor_battery_voltage: BatteryVoltage::new(telemetry.input_voltage().voltage()),
            mode2: include_mode2.then(|| Mode2TelemetrySnapshot {
                distance_abs: telemetry.trip_distance(),
                temperatures: FloatOutBoyRealtimeMotorTemperatures::new(
                    telemetry.mosfet_temperature(),
                    telemetry.motor_temperature(),
                ),
            }),
            mode3: include_mode3.then(|| Mode3TelemetrySnapshot {
                odometer: telemetry.odometer(),
                discharged_charge: telemetry.amp_hours_discharged(),
                charged_charge: telemetry.amp_hours_charged(),
                discharged_energy: telemetry.watt_hours_discharged(),
                charged_energy: telemetry.watt_hours_charged(),
                battery_level: telemetry.battery_level(),
            }),
        }
    }

    fn apply_in_place(self, payloads: &mut FloatOutBoyAllDataPayloads) {
        payloads.set_motor_battery_voltage(self.motor_battery_voltage);
        if let Some(mode2) = self.mode2 {
            // C map: mode >= 2 samples slower telemetry fields at
            // `third_party/float-out-boy/src/main.c:1373-1379`.
            payloads.set_mode2_telemetry(mode2.distance_abs, mode2.temperatures);
        }
        if let Some(mode3) = self.mode3 {
            // C map: mode >= 3 appends ride totals at
            // `third_party/float-out-boy/src/main.c:1381-1389`.
            payloads.set_mode3_telemetry(
                mode3.odometer,
                mode3.discharged_charge,
                mode3.charged_charge,
                mode3.discharged_energy,
                mode3.charged_energy,
                mode3.battery_level,
            );
        }
    }
}

pub(in crate::package) enum AllDataQueryPlan {
    Invalid,
    Fault(FirmwareFaultWireCode),
    State(FloatOutBoyAllDataRequest, RuntimeAllDataTelemetrySnapshot),
}

pub(in crate::package) fn prepare_all_data_query(
    telemetry: &impl MotorTelemetry,
    payload: &[u8],
) -> AllDataQueryPlan {
    // C map: `on_command_received` only calls `cmd_send_all_data` for
    // three-byte COMMAND_GET_ALLDATA packets at `third_party/float-out-boy/src/main.c:2212-2218`.
    let request = FloatOutBoyAllDataRequest::parse_payload(payload);
    match (request, telemetry.firmware_fault()) {
        (None, _) | (Some(_), FirmwareFault::Unknown) => AllDataQueryPlan::Invalid,
        (Some(_), FirmwareFault::Active(fault)) => AllDataQueryPlan::Fault(fault.wire_code()),
        // Preserve the fail-closed behavior for an ABI value this SDK
        // cannot safely represent in Float Out Boy's wire format.
        (Some(request), _) => {
            let mode = request.mode();
            AllDataQueryPlan::State(
                request,
                RuntimeAllDataTelemetrySnapshot::sample(
                    telemetry,
                    mode.includes_mode2(),
                    mode.includes_mode3(),
                ),
            )
        }
    }
}

pub(in crate::package) fn reply_info_snapshot(
    snapshot: InfoSnapshot,
    gnss_capable: bool,
    payload: &[u8],
    reply: &mut impl FnMut(&[u8]) -> bool,
) -> bool {
    // C map: `on_command_received` dispatches COMMAND_INFO at
    // `third_party/float-out-boy/src/main.c:2158-2160`; `cmd_info` writes
    // the requested v1 or v2 metadata shape at
    // `third_party/float-out-boy/src/main.c:2070-2139`.
    let response = encode_float_out_boy_info_response(
        payload,
        snapshot.hardware_led_mode_id,
        snapshot.internal_leds_operational,
        snapshot.data_recorder_capable,
        gnss_capable,
    );
    reply(response.as_bytes())
}

pub(in crate::package) fn reply_realtime_data_ids(reply: &mut impl FnMut(&[u8]) -> bool) -> bool {
    // C map: `on_command_received` dispatches realtime-data IDs at
    // `third_party/float-out-boy/src/main.c:2275-2277`; `cmd_realtime_data_ids`
    // sends the counted ID table at `third_party/float-out-boy/src/main.c:1876-1901`.
    // Keep the response as callback-local bytes like upstream's stack buffer.
    reply(&encode_float_out_boy_realtime_data_ids_response())
}

pub(in crate::package) fn reply_legacy_realtime_data(
    snapshot: LegacyRealtimeSnapshot,
    reply: &mut impl FnMut(&[u8]) -> bool,
) -> bool {
    // C map: `on_command_received` dispatches legacy `COMMAND_GET_RTDATA` at
    // `third_party/float-out-boy/src/main.c:2162-2164`.
    reply(
        &encode_float_out_boy_get_realtime_data_response_with_remote(
            &snapshot.all_data_payloads,
            snapshot.remote_input,
            snapshot.atr_accel_diff,
        ),
    )
}

pub(in crate::package) fn reply_realtime_data(
    mut snapshot: RealtimeDataSnapshot,
    telemetry: RealtimeTelemetrySnapshot,
    timestamp: TimestampTicks,
    reply: &mut impl FnMut(&[u8]) -> bool,
) -> bool {
    snapshot
        .all_data_payloads
        .set_motor_battery_voltage(telemetry.motor_battery_voltage);
    snapshot
        .all_data_payloads
        .set_temperatures(telemetry.temperatures);
    // Float Out Boy's main loop updates `d->time.now` before app-data reads it
    // in `cmd_realtime_data` at `third_party/float-out-boy/src/main.c:1931`.
    let header = snapshot
        .header
        .into_header(&snapshot.all_data_payloads, timestamp);
    reply(
        encode_float_out_boy_realtime_data_response_with_runtime(
            &snapshot.all_data_payloads,
            header,
            snapshot.tail,
            snapshot.live_values,
        )
        .as_bytes(),
    )
}

pub(in crate::package) fn reply_realtime_selected(
    request: FloatOutBoyRealtimeSelectedRequest,
    mut snapshot: RealtimeSelectedSnapshot,
    telemetry: RuntimeAllDataTelemetrySnapshot,
    gnss: Option<vescpkg_rs::GnssSnapshot>,
    timestamp: TimestampTicks,
    reply: &mut impl FnMut(&[u8]) -> bool,
) -> bool {
    telemetry.apply_in_place(&mut snapshot.all_data_payloads);
    let header = snapshot
        .header
        .into_header(&snapshot.all_data_payloads, timestamp);
    reply(
        encode_float_out_boy_realtime_selected_response(
            request,
            &snapshot.all_data_payloads,
            header,
            snapshot.live_values,
            gnss,
        )
        .as_bytes(),
    )
}

pub(in crate::package) fn reply_all_data(
    request: FloatOutBoyAllDataRequest,
    mut all_data_payloads: FloatOutBoyAllDataPayloads,
    motor_duty_raw: vescpkg_rs::prelude::Ratio,
    telemetry: RuntimeAllDataTelemetrySnapshot,
    reply: &mut impl FnMut(&[u8]) -> bool,
) -> bool {
    telemetry.apply_in_place(&mut all_data_payloads);
    // Refloat `cmd_send_all_data` encodes unfiltered `d->motor.duty_raw * 100 + 128`.
    all_data_payloads.set_duty_cycle(vescpkg_rs::prelude::DutyCycle::new(SignedRatio::clamped(
        motor_duty_raw.as_ratio(),
    )));
    // Refloat commit 98bfe765 keeps the last reason available to
    // later command-7 readers after its active condition ends.
    reply(all_data_payloads.encode_response(request).as_bytes())
}

impl FloatOutBoyPackageState {
    fn realtime_header_snapshot(&self) -> RealtimeHeaderSnapshot {
        RealtimeHeaderSnapshot {
            fatal_error: self.alert_tracker.fatal_error(),
            data_recorder: self.data_recorder.available_flags(),
        }
    }

    pub(in crate::package) fn info_snapshot(&self) -> InfoSnapshot {
        InfoSnapshot {
            hardware_led_mode_id: self.serialized_config.hardware_led_mode().id(),
            internal_leds_operational: self.internal_leds_operational(),
            data_recorder_capable: self.data_recorder.has_capability(),
        }
    }

    pub(in crate::package) fn legacy_realtime_snapshot(&self) -> LegacyRealtimeSnapshot {
        LegacyRealtimeSnapshot {
            all_data_payloads: self.all_data_payloads,
            remote_input: self.remote_control.input(),
            atr_accel_diff: self.ride_modifiers.atr_accel_diff(),
        }
    }

    pub(in crate::package) fn realtime_data_snapshot(&self) -> RealtimeDataSnapshot {
        RealtimeDataSnapshot {
            all_data_payloads: self.all_data_payloads,
            header: self.realtime_header_snapshot(),
            tail: FloatOutBoyRealtimeTail::new(
                self.alert_tracker.active_alert_mask(),
                self.alert_tracker.firmware_fault_code(),
            ),
            live_values: self.realtime_live_values(),
        }
    }

    pub(in crate::package) fn realtime_selected_snapshot(&self) -> RealtimeSelectedSnapshot {
        RealtimeSelectedSnapshot {
            all_data_payloads: self.all_data_payloads,
            header: self.realtime_header_snapshot(),
            live_values: self.realtime_live_values(),
        }
    }

    #[cfg(test)]
    pub(super) fn reply_to_metadata_command(
        &self,
        reply: &mut impl FnMut(&[u8]) -> bool,
        command: Command,
        payload: &[u8],
    ) -> bool {
        match command {
            Command::Info => {
                let gnss_capable = vescpkg_rs::test_support::with_firmware_effects(|effects| {
                    effects
                        .firmware()
                        .gnss()
                        .snapshot()
                        .is_ok_and(|gnss| gnss.last_update().as_ticks() != 0)
                });
                reply_info_snapshot(self.info_snapshot(), gnss_capable, payload, reply)
            }
            Command::RealtimeDataIds => reply_realtime_data_ids(reply),
            _ => false,
        }
    }

    #[cfg(test)]
    pub(super) fn reply_to_legacy_realtime_data_command(
        &self,
        reply: &mut impl FnMut(&[u8]) -> bool,
    ) -> bool {
        reply_legacy_realtime_data(self.legacy_realtime_snapshot(), reply)
    }

    #[cfg(test)]
    pub(super) fn reply_to_realtime_data_command(
        &self,
        telemetry: &impl MotorTelemetry,
        now: &mut impl FnMut() -> TimestampTicks,
        reply: &mut impl FnMut(&[u8]) -> bool,
    ) -> bool {
        let sampled_telemetry = RealtimeTelemetrySnapshot::sample(telemetry);
        let timestamp = now();
        let snapshot = self.realtime_data_snapshot();
        reply_realtime_data(snapshot, sampled_telemetry, timestamp, reply)
    }

    #[cfg(test)]
    pub(super) fn reply_to_realtime_selected_command(
        &self,
        telemetry: &impl MotorTelemetry,
        now: &mut impl FnMut() -> TimestampTicks,
        reply: &mut impl FnMut(&[u8]) -> bool,
        payload: &[u8],
    ) -> bool {
        let Some(request) = FloatOutBoyRealtimeSelectedRequest::parse(payload) else {
            return false;
        };
        let gnss = if request.selects_gnss() {
            let Ok(snapshot) = vescpkg_rs::test_support::with_firmware_effects(|effects| {
                effects.firmware().gnss().snapshot()
            }) else {
                return false;
            };
            Some(snapshot)
        } else {
            None
        };
        let sampled_telemetry = RuntimeAllDataTelemetrySnapshot::sample(telemetry, true, true);
        let timestamp = now();
        let snapshot = self.realtime_selected_snapshot();
        reply_realtime_selected(request, snapshot, sampled_telemetry, gnss, timestamp, reply)
    }

    #[cfg(test)]
    pub(super) fn reply_to_all_data_command(
        &self,
        telemetry: &impl MotorTelemetry,
        reply: &mut impl FnMut(&[u8]) -> bool,
        payload: &[u8],
    ) -> bool {
        match prepare_all_data_query(telemetry, payload) {
            AllDataQueryPlan::Invalid => false,
            AllDataQueryPlan::Fault(fault) => {
                reply(encode_float_out_boy_all_data_fault_response(fault).as_bytes())
            }
            AllDataQueryPlan::State(request, sampled_telemetry) => reply_all_data(
                request,
                self.all_data_payloads,
                self.motor_duty_raw,
                sampled_telemetry,
                reply,
            ),
        }
    }
}

#[cfg(test)]
mod tests;
