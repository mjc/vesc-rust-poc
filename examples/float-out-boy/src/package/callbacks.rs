//! Float Out Boy package callback and loader-state plumbing.
//!
//! C map: package init stores loader ARG/stop handlers and registers app-data
//! callbacks at `third_party/float-out-boy/src/main.c:2419-2461`.

use super::state::{DATA_RESPONSE_CAPACITY, DATA_RESPONSE_HEADER_LEN, FloatOutBoyPackageState};
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
#[cfg(test)]
use vescpkg_rs::MotorTelemetry;

#[cfg(test)]
pub(crate) fn handle_float_out_boy_app_data_packet(
    state: &mut FloatOutBoyPackageState,
    telemetry: &impl MotorTelemetry,
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
    reply: &mut impl FnMut(&[u8]) -> bool,
    command: FloatOutBoyAppDataCommand,
    payload: &[u8],
) -> bool {
    state.handle_command_with_telemetry(telemetry, now, reply, command, payload)
}

pub(crate) struct FloatOutBoyAppData;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FloatOutBoyCommandHeaderError {
    Truncated(usize),
    InvalidPackageId(u8),
}

fn float_out_boy_command(
    bytes: &[u8],
) -> Result<Option<(FloatOutBoyAppDataCommand, &[u8])>, FloatOutBoyCommandHeaderError> {
    let [package_id, command, payload @ ..] = bytes else {
        return Err(FloatOutBoyCommandHeaderError::Truncated(bytes.len()));
    };
    if *package_id != FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID {
        return Err(FloatOutBoyCommandHeaderError::InvalidPackageId(*package_id));
    }
    Ok(FloatOutBoyAppDataCommand::try_from(*command)
        .ok()
        .map(|command| (command, payload)))
}

#[inline(never)]
fn log_float_out_boy_command_header_error(
    effects: &vescpkg_rs::FirmwareEffects,
    error: FloatOutBoyCommandHeaderError,
) {
    match error {
        FloatOutBoyCommandHeaderError::Truncated(len) => {
            let message = if len == 0 {
                c"Received command data too short: 0 bytes."
            } else {
                c"Received command data too short: 1 byte."
            };
            let _ = effects.log_cstr(message);
        }
        FloatOutBoyCommandHeaderError::InvalidPackageId(package_id) => {
            let mut log = vescpkg_rs::FirmwareLog::<32>::new();
            log.write_bytes(b"Invalid Package ID: ");
            log.write_u8_decimal(package_id);
            let _ = log.flush(effects);
        }
    }
}

fn finish_restored_config(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    committed: bool,
) {
    if committed {
        let migration = context.with_effects(super::state::migrate_legacy_firmware_imu_settings);
        context.with_state_mut(|state| state.finish_configure_active(migration));
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_tune_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    command: FloatOutBoyAppDataCommand,
    payload: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
) -> Option<bool> {
    if !matches!(
        command,
        FloatOutBoyAppDataCommand::TuneDefaults
            | FloatOutBoyAppDataCommand::RuntimeTune
            | FloatOutBoyAppDataCommand::TuneTilt
            | FloatOutBoyAppDataCommand::TuneOther
            | FloatOutBoyAppDataCommand::Booster
    ) {
        return None;
    }

    Some(
        reply
            .with_scratch::<{ crate::config::FLOAT_OUT_BOY_CONFIG_LEN }, _>(|config| {
                context.with_state_mut(|state| {
                    config.copy_from_slice(state.serialized_config());
                    let Some(commit) =
                        FloatOutBoyPackageState::prepare_tune_config(config, command, payload)
                    else {
                        return false;
                    };
                    state.commit_prepared_tune(config, commit, now());
                    true
                })
            })
            .unwrap_or(false),
    )
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_config_save_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
) -> bool {
    let config = context.with_state_mut(|state| state.begin_active_config_persistence(now()));
    if let Some(config) = config {
        let stored =
            context.with_effects(|effects| super::state::store_persisted_config(effects, &config));
        context.with_state_mut(|state| {
            state.finish_config_persistence(&config, stored, now());
        });
    }
    true
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn restore_persisted_config_in_context(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
    handtest_only: bool,
) {
    let loaded = context.with_effects(super::state::load_persisted_config);
    let committed = context.with_state_mut(|state| {
        let restored_at = now();
        let committed = if handtest_only {
            state.commit_handtest_restore(&loaded, restored_at)
        } else {
            state.begin_restore_persisted_config(&loaded, restored_at);
            true
        };
        state.finish_config_eeprom_read();
        committed
    });
    finish_restored_config(context, committed);
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_config_restore_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
) -> bool {
    if !context.with_state_mut(super::state::FloatOutBoyPackageState::begin_config_eeprom_read) {
        return true;
    }
    restore_persisted_config_in_context(context, now, false);
    true
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_lock_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    payload: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
) -> bool {
    let Some(disabled) = payload.first() else {
        return false;
    };
    let can_read =
        context.with_state_mut(|state| !state.is_running() && state.begin_config_eeprom_read());
    if can_read {
        let mut loaded = context.with_effects(super::state::load_persisted_config);
        let applied = context.with_state_mut(|state| {
            let applied = state.apply_lock_from_persisted(&mut loaded, *disabled != 0, now());
            state.finish_config_eeprom_read();
            applied
        });
        if applied {
            let stored = context.with_effects(|effects| {
                super::state::store_persisted_config(effects, loaded.value())
            });
            let migration =
                context.with_effects(super::state::migrate_legacy_firmware_imu_settings);
            context.with_state_mut(|state| {
                if stored {
                    state.acknowledge_command_config_write(now());
                }
                state.finish_configure_active(migration);
            });
        }
    }
    true
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_handtest_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    payload: &[u8],
) -> bool {
    let Some(restore) = context.with_state_mut(|state| state.prepare_handtest_command(payload))
    else {
        return false;
    };
    if restore {
        let firmware = context.firmware();
        restore_persisted_config_in_context(context, &mut || firmware.clock().now(), true);
    }
    true
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_flywheel_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    payload: &[u8],
) -> bool {
    let Some(restore) = context.with_state_mut(|state| state.prepare_flywheel_command(payload))
    else {
        return false;
    };
    if restore {
        let firmware = context.firmware();
        restore_persisted_config_in_context(context, &mut || firmware.clock().now(), false);
    }
    true
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_set_trail_config_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
) -> bool {
    let (active, should_store, mut status) =
        context.with_state_mut(|state| state.prepare_trail_config_update(payload, now()));
    if should_store {
        let stored = context
            .with_effects(|effects| super::state::store_companion_trail_config(effects, &active));
        let finished_at = now();
        context.with_state_mut(|state| {
            state.finish_trail_config_persistence(&active, stored, finished_at);
        });
        status = if stored {
            crate::trail::TrailConfigAckStatus::AppliedAndPersisted
        } else {
            crate::trail::TrailConfigAckStatus::AppliedPersistenceFailed
        };
    }
    reply
        .write_with_scratch::<{ crate::trail::TrailConfigV1::SET_RESPONSE_BYTES }>(|scratch| {
            crate::trail::encode_set_trail_config_response_into(status, &active, scratch)
        })
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_get_trail_config_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
) -> bool {
    let config = context.with_state(FloatOutBoyPackageState::trail_config);
    reply
        .write_with_scratch::<{ crate::trail::TrailConfigV1::GET_RESPONSE_BYTES }>(|scratch| {
            crate::trail::encode_get_trail_config_response_into(&config, scratch)
        })
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_trail_session_info_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
) -> bool {
    let info = context.with_state(FloatOutBoyPackageState::trail_session_info);
    reply
        .write_with_scratch::<{ crate::trail::TrailSessionInfoV1::RESPONSE_BYTES }>(|scratch| {
            info.encode_response_into(scratch)
        })
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_trail_telemetry_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
) -> bool {
    let telemetry = context.with_state_mut(|state| state.take_trail_telemetry_snapshot(now()));
    reply
        .write_with_scratch::<{ crate::trail::TrailTelemetryV1::RESPONSE_BYTES }>(|scratch| {
            telemetry.encode_response_into(scratch)
        })
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn handle_effectful_float_out_boy_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    command: FloatOutBoyAppDataCommand,
    payload: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
) -> Option<bool> {
    match command {
        FloatOutBoyAppDataCommand::ConfigSave => Some(handle_config_save_packet(context, now)),
        FloatOutBoyAppDataCommand::ConfigRestore => {
            Some(handle_config_restore_packet(context, now))
        }
        FloatOutBoyAppDataCommand::Lock => Some(handle_lock_packet(context, payload, now)),
        FloatOutBoyAppDataCommand::HandTest => Some(handle_handtest_packet(context, payload)),
        FloatOutBoyAppDataCommand::Flywheel => Some(handle_flywheel_packet(context, payload)),
        FloatOutBoyAppDataCommand::SetTrailConfig => {
            Some(handle_set_trail_config_packet(context, reply, payload, now))
        }
        _ => None,
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_realtime_ids_packet(reply: &mut vescpkg_rs::AppDataReply<'_>) -> bool {
    let mut write_reply = |bytes: &[u8]| reply.write(bytes).is_ok();
    super::state::reply_realtime_data_ids(&mut write_reply)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_info_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let gnss_active = context
        .firmware()
        .gnss()
        .snapshot()
        .is_ok_and(|gnss| gnss.last_update().as_ticks() != 0);
    let snapshot = context.with_state(FloatOutBoyPackageState::info_snapshot);
    let mut write_reply = |bytes: &[u8]| reply.write(bytes).is_ok();
    super::state::reply_info_snapshot(snapshot, gnss_active, payload, &mut write_reply)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_legacy_realtime_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
) -> bool {
    let snapshot = context.with_state(FloatOutBoyPackageState::legacy_realtime_snapshot);
    let mut write_reply = |bytes: &[u8]| reply.write(bytes).is_ok();
    super::state::reply_legacy_realtime_data(snapshot, &mut write_reply)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_realtime_data_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
) -> bool {
    let sampled = super::state::RealtimeTelemetrySnapshot::sample(telemetry);
    let timestamp = now();
    let snapshot = context.with_state(FloatOutBoyPackageState::realtime_data_snapshot);
    let mut write_reply = |bytes: &[u8]| reply.write(bytes).is_ok();
    super::state::reply_realtime_data(snapshot, sampled, timestamp, &mut write_reply)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_realtime_selected_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
) -> bool {
    let Some(request) = crate::protocol::FloatOutBoyRealtimeSelectedRequest::parse(payload) else {
        return false;
    };
    let gnss = if request.selects_gnss() {
        let Ok(snapshot) = context.firmware().gnss().snapshot() else {
            return false;
        };
        Some(snapshot)
    } else {
        None
    };
    let sampled = super::state::RuntimeAllDataTelemetrySnapshot::sample(telemetry, true, true);
    let timestamp = now();
    let snapshot = context.with_state(FloatOutBoyPackageState::realtime_selected_snapshot);
    let mut write_reply = |bytes: &[u8]| reply.write(bytes).is_ok();
    super::state::reply_realtime_selected(
        request,
        snapshot,
        sampled,
        gnss,
        timestamp,
        &mut write_reply,
    )
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_all_data_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let mut write_reply = |bytes: &[u8]| reply.write(bytes).is_ok();
    match super::state::prepare_all_data_query(telemetry, payload) {
        super::state::AllDataQueryPlan::Invalid => false,
        super::state::AllDataQueryPlan::Fault(fault) => write_reply(
            crate::protocol::encode_float_out_boy_all_data_fault_response(fault).as_bytes(),
        ),
        super::state::AllDataQueryPlan::State(request, sampled) => {
            let (payloads, duty_raw) = context
                .with_state(|state| (state.all_data_payloads(), state.motor_duty_raw_signed()));
            super::state::reply_all_data(request, payloads, duty_raw, sampled, &mut write_reply)
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_alerts_list_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let history = context.with_state(FloatOutBoyPackageState::alert_tracker_snapshot);
    reply
        .write_with_scratch::<{ super::state::ALERTS_RESPONSE_CAPACITY }>(|scratch| {
            Some(super::state::encode_alerts_list(
                &history, telemetry, payload, scratch,
            ))
        })
        .is_ok()
}

fn handle_phased_query_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    command: FloatOutBoyAppDataCommand,
    payload: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
) -> Option<bool> {
    match command {
        FloatOutBoyAppDataCommand::PrintInfo | FloatOutBoyAppDataCommand::Experiment => Some(true),
        FloatOutBoyAppDataCommand::RealtimeDataIds => {
            Some(handle_phased_realtime_ids_packet(reply))
        }
        FloatOutBoyAppDataCommand::Info => Some(handle_phased_info_packet(context, reply, payload)),
        FloatOutBoyAppDataCommand::GetRealtimeData => {
            Some(handle_phased_legacy_realtime_packet(context, reply))
        }
        FloatOutBoyAppDataCommand::RealtimeData => Some(handle_phased_realtime_data_packet(
            context, telemetry, reply, now,
        )),
        FloatOutBoyAppDataCommand::RealtimeDataSelected => Some(
            handle_phased_realtime_selected_packet(context, telemetry, reply, payload, now),
        ),
        FloatOutBoyAppDataCommand::GetAllData => Some(handle_phased_all_data_packet(
            context, telemetry, reply, payload,
        )),
        FloatOutBoyAppDataCommand::AlertsList => Some(handle_phased_alerts_list_packet(
            context, telemetry, reply, payload,
        )),
        FloatOutBoyAppDataCommand::GetTrailConfig => {
            Some(handle_phased_get_trail_config_packet(context, reply))
        }
        FloatOutBoyAppDataCommand::TrailSessionInfo => {
            Some(handle_phased_trail_session_info_packet(context, reply))
        }
        FloatOutBoyAppDataCommand::TrailTelemetry => {
            Some(handle_phased_trail_telemetry_packet(context, reply, now))
        }
        _ => None,
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_lcm_poll_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let sampled = super::state::LcmPollTelemetrySnapshot::sample(telemetry);
    let snapshot = context.with_state_mut(|state| state.take_lcm_poll_snapshot(payload));
    reply.write(snapshot.encode(sampled).as_bytes()).is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_lcm_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    command: FloatOutBoyAppDataCommand,
    payload: &[u8],
) -> Option<bool> {
    match command {
        FloatOutBoyAppDataCommand::LcmPoll => Some(handle_phased_lcm_poll_packet(
            context, telemetry, reply, payload,
        )),
        FloatOutBoyAppDataCommand::LcmLightInfo => {
            let snapshot = context.with_state(FloatOutBoyPackageState::lcm_light_info_snapshot);
            Some(reply.write(snapshot.encode().as_bytes()).is_ok())
        }
        FloatOutBoyAppDataCommand::LcmLightControl => {
            context.with_state_mut(|state| state.apply_lcm_light_control(payload));
            Some(true)
        }
        FloatOutBoyAppDataCommand::LcmDeviceInfo => {
            let snapshot = context.with_state(FloatOutBoyPackageState::lcm_device_info_snapshot);
            Some(reply.write(snapshot.encode().as_bytes()).is_ok())
        }
        FloatOutBoyAppDataCommand::LcmGetBattery => {
            let battery_level = telemetry.battery_level().as_fraction();
            let enabled = context.with_state(FloatOutBoyPackageState::lcm_enabled);
            Some(
                reply
                    .write(
                        super::state::encode_lcm_battery_response(enabled, battery_level)
                            .as_bytes(),
                    )
                    .is_ok(),
            )
        }
        FloatOutBoyAppDataCommand::LightsControl => {
            let status =
                context.with_state_mut(|state| state.apply_lights_control_command(payload));
            Some(
                reply
                    .write(&super::state::encode_lights_control_response(
                        status.enabled,
                        status.headlights_enabled,
                    ))
                    .is_ok(),
            )
        }
        _ => None,
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_data_recorder_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) {
    let _ = reply.write_with_scratch::<DATA_RESPONSE_CAPACITY>(|response| {
        let data = response.get_mut(DATA_RESPONSE_HEADER_LEN..)?;
        let snapshot =
            context.with_state_mut(|state| state.prepare_data_recorder_reply(payload, data));
        snapshot.write_to(response)
    });
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_state_command_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    command: FloatOutBoyAppDataCommand,
    payload: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::TimestampTicks,
) {
    match command {
        FloatOutBoyAppDataCommand::ChargingState => {
            let _ =
                context.with_state_mut(|state| state.handle_charging_state_command(now(), payload));
        }
        FloatOutBoyAppDataCommand::Remote => {
            let _ = context.with_state_mut(|state| state.handle_remote_command(now(), payload));
        }
        FloatOutBoyAppDataCommand::AlertsControl => {
            context.with_state_mut(|state| state.handle_alerts_control(payload));
        }
        _ => {}
    }
}

impl vescpkg_rs::AppDataHandler for FloatOutBoyAppData {
    type State = FloatOutBoyPackageState;

    fn handle(
        context: &mut vescpkg_rs::StatefulCallbackContext<'_, Self::State>,
        packet: vescpkg_rs::AppDataPacket<'_>,
        reply: &mut vescpkg_rs::AppDataReply<'_>,
    ) {
        // C map: upstream `on_command_received` recovers `Data *` through
        // `ARG(PROG_ADDR)` before app-data dispatch at
        // `third_party/float-out-boy/src/main.c:2143-2225`.
        let firmware = context.firmware();
        let mut now = || firmware.clock().now();
        let bytes = packet.as_bytes();
        let (command, payload) = match float_out_boy_command(bytes) {
            Ok(Some(command)) => command,
            Ok(None) => return,
            Err(error) => {
                context.with_effects(|effects| {
                    log_float_out_boy_command_header_error(effects, error);
                });
                return;
            }
        };
        if handle_effectful_float_out_boy_packet(context, reply, command, payload, &mut now)
            .is_some()
        {
            return;
        }
        if handle_phased_tune_packet(context, reply, command, payload, &mut now).is_some() {
            return;
        }
        let telemetry = firmware.telemetry();
        if handle_phased_query_packet(context, &telemetry, reply, command, payload, &mut now)
            .is_some()
        {
            return;
        }
        if handle_phased_lcm_packet(context, &telemetry, reply, command, payload).is_some() {
            return;
        }
        match command {
            FloatOutBoyAppDataCommand::DataRecordRequest => {
                handle_phased_data_recorder_packet(context, reply, payload);
            }
            _ => {
                handle_phased_state_command_packet(context, command, payload, &mut now);
            }
        }
    }
}

vescpkg_rs::firmware_stateful_app_data_callback!(FloatOutBoyAppData);

#[cfg(test)]
mod tests;
