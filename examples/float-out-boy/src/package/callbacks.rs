//! Float Out Boy package callback and loader-state plumbing.
//!
//! C map: package init stores loader ARG/stop handlers and registers app-data
//! callbacks at `third_party/float-out-boy/src/main.c:2419-2461`.

use super::state::{DATA_RESPONSE_CAPACITY, DATA_RESPONSE_HEADER_LEN, FloatOutBoyPackageState};
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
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
    let mut log = vescpkg_rs::FirmwareLog::<64>::new();
    match error {
        FloatOutBoyCommandHeaderError::Truncated(len) => {
            log.write_bytes(b"Received command data too short: ");
            log.write_bytes(if len == 0 { b"0 bytes." } else { b"1 byte." });
        }
        FloatOutBoyCommandHeaderError::InvalidPackageId(package_id) => {
            log.write_bytes(b"Invalid Package ID: ");
            log.write_u8_decimal(package_id);
        }
    }
    let _ = log.flush(effects);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum TuneCommand {
    Defaults,
    Runtime,
    Tilt,
    Other,
    Booster,
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_tune_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    command: TuneCommand,
    payload: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::SystemInstant,
) -> bool {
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
        .unwrap_or(false)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_config_save_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    now: &mut impl FnMut() -> vescpkg_rs::SystemInstant,
) -> bool {
    let config = context.with_state_mut(|state| state.begin_active_config_persistence(now()));
    if let Some((stored, token)) = config.map(|(config, token)| {
        let stored =
            context.with_effects(|effects| super::state::store_persisted_config(effects, &config));
        (stored, token)
    }) {
        context.with_state_mut(|state| {
            state.finish_config_persistence(token, stored, now());
        });
    }
    true
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RestoreMode {
    Active,
    HandTest,
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn restore_persisted_config_in_context(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    token: vescpkg_rs::ReadToken,
    now: &mut impl FnMut() -> vescpkg_rs::SystemInstant,
    mode: RestoreMode,
) {
    let loaded = context.with_effects(super::state::load_persisted_config);
    let committed = context.with_state_mut(|state| {
        let restored_at = now();
        let committed = match mode {
            RestoreMode::HandTest => state.commit_handtest_restore(&loaded, restored_at),
            RestoreMode::Active => {
                state.begin_restore_persisted_config(&loaded, restored_at);
                true
            }
        };
        state.finish_config_eeprom_read(token);
        committed
    });
    if !committed {
        return;
    }
    let migration = context.with_effects(super::state::migrate_legacy_firmware_imu_settings);
    context.with_state_mut(|state| state.finish_configure_active(migration));
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_config_restore_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    now: &mut impl FnMut() -> vescpkg_rs::SystemInstant,
) -> bool {
    let Some(token) =
        context.with_state_mut(super::state::FloatOutBoyPackageState::begin_config_eeprom_read)
    else {
        return true;
    };
    restore_persisted_config_in_context(context, token, now, RestoreMode::Active);
    true
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_lock_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    payload: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::SystemInstant,
) -> bool {
    let Some(disabled) = payload.first() else {
        return false;
    };
    let token = context.with_state_mut(|state| {
        if state.is_running() {
            None
        } else {
            state.begin_config_eeprom_read()
        }
    });
    if let Some(read_token) = token {
        let mut loaded = context.with_effects(super::state::load_persisted_config);
        let (applied, write_token) = context.with_state_mut(|state| {
            let applied = state.apply_lock_from_persisted(&mut loaded, *disabled != 0, now());
            state.finish_config_eeprom_read(read_token);
            let write_token = if applied {
                state.begin_pending_config_write()
            } else {
                None
            };
            (applied, write_token)
        });
        if applied {
            let write_outcome = write_token.map(|(config, token)| {
                let stored = context
                    .with_effects(|effects| super::state::store_persisted_config(effects, &config));
                (token, stored)
            });
            let migration =
                context.with_effects(super::state::migrate_legacy_firmware_imu_settings);
            context.with_state_mut(|state| {
                if let Some((token, stored)) = write_outcome {
                    state.finish_config_persistence(token, stored, now());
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
    now: &mut impl FnMut() -> vescpkg_rs::SystemInstant,
) -> bool {
    let Some(action) = context.with_state_mut(|state| state.prepare_handtest_command(payload))
    else {
        return false;
    };
    if let super::state::PreparedConfigRestore::Read(token) = action {
        restore_persisted_config_in_context(context, token, now, RestoreMode::HandTest);
    }
    true
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_flywheel_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    payload: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::SystemInstant,
) -> bool {
    let Some(action) = context.with_state_mut(|state| state.prepare_flywheel_command(payload))
    else {
        return false;
    };
    if let super::state::PreparedConfigRestore::Read(token) = action {
        restore_persisted_config_in_context(context, token, now, RestoreMode::Active);
    }
    true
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
    let gnss_capable = context
        .firmware()
        .gnss()
        .snapshot()
        .is_ok_and(|gnss| gnss.sample_time() != vescpkg_rs::SampleTime::Unavailable);
    let snapshot = context.with_state_mut(|state| state.info_snapshot());
    let mut write_reply = |bytes: &[u8]| reply.write(bytes).is_ok();
    super::state::reply_info_snapshot(snapshot, gnss_capable, payload, &mut write_reply)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_legacy_realtime_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
) -> bool {
    let snapshot = context.with_state_mut(|state| state.legacy_realtime_snapshot());
    let mut write_reply = |bytes: &[u8]| reply.write(bytes).is_ok();
    super::state::reply_legacy_realtime_data(snapshot, &mut write_reply)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_realtime_data_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    now: &mut impl FnMut() -> vescpkg_rs::SystemInstant,
) -> bool {
    let sampled = super::state::RealtimeTelemetrySnapshot::sample(telemetry);
    let timestamp = now();
    let snapshot = context.with_state_mut(|state| state.realtime_data_snapshot());
    let mut write_reply = |bytes: &[u8]| reply.write(bytes).is_ok();
    super::state::reply_realtime_data(snapshot, sampled, timestamp, &mut write_reply)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_realtime_selected_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::SystemInstant,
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
    let snapshot = context.with_state_mut(|state| state.realtime_selected_snapshot());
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
            let (payloads, motor_duty_raw) =
                context.with_state_mut(|state| (state.all_data_payloads(), state.motor_duty_raw()));
            super::state::reply_all_data(
                request,
                payloads,
                motor_duty_raw,
                sampled,
                &mut write_reply,
            )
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
    let history = context.with_state_mut(|state| state.alert_tracker_snapshot());
    reply
        .write_with_scratch::<{ super::state::ALERTS_RESPONSE_CAPACITY }>(|scratch| {
            Some(super::state::encode_alerts_list(
                &history, telemetry, payload, scratch,
            ))
        })
        .is_ok()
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LcmCommand {
    LightInfo,
    LightControl,
    DeviceInfo,
    GetBattery,
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_lcm_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    command: LcmCommand,
    payload: &[u8],
) -> bool {
    match command {
        LcmCommand::LightInfo => {
            let snapshot = context.with_state_mut(|state| state.lcm_light_info_snapshot());
            reply.write(snapshot.encode().as_bytes()).is_ok()
        }
        LcmCommand::LightControl => {
            context.with_state_mut(|state| state.apply_lcm_light_control(payload));
            true
        }
        LcmCommand::DeviceInfo => {
            let snapshot = context.with_state_mut(|state| state.lcm_device_info_snapshot());
            reply.write(snapshot.encode().as_bytes()).is_ok()
        }
        LcmCommand::GetBattery => {
            let battery_level = telemetry.battery_level().as_fraction();
            let enabled = context.with_state_mut(|state| state.lcm_enabled());
            reply
                .write(super::state::encode_lcm_battery_response(enabled, battery_level).as_bytes())
                .is_ok()
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_lights_control_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    let status = context.with_state_mut(|state| state.apply_lights_control_command(payload));
    reply
        .write(&super::state::encode_lights_control_response(
            status.enabled,
            status.headlights_enabled,
        ))
        .is_ok()
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_data_recorder_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    payload: &[u8],
) -> bool {
    reply
        .write_with_scratch::<DATA_RESPONSE_CAPACITY>(|response| {
            let data = response.get_mut(DATA_RESPONSE_HEADER_LEN..)?;
            let snapshot =
                context.with_state_mut(|state| state.prepare_data_recorder_reply(payload, data));
            snapshot.write_to(response)
        })
        .is_ok_and(|outcome| outcome == vescpkg_rs::AppDataReplyOutcome::Staged)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StateCommand {
    ChargingState,
    Remote,
    AlertsControl,
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn handle_phased_state_command_packet(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    command: StateCommand,
    payload: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::SystemInstant,
) -> bool {
    match command {
        StateCommand::ChargingState => {
            context.with_state_mut(|state| state.handle_charging_state_command(now(), payload))
        }
        StateCommand::Remote => {
            context.with_state_mut(|state| state.handle_remote_command(now(), payload))
        }
        StateCommand::AlertsControl => {
            context.with_state_mut(|state| state.handle_alerts_control(payload));
            true
        }
    }
}

pub(super) fn dispatch_app_data(
    context: &mut vescpkg_rs::StatefulCallbackContext<'_, FloatOutBoyPackageState>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    reply: &mut vescpkg_rs::AppDataReply<'_>,
    bytes: &[u8],
    now: &mut impl FnMut() -> vescpkg_rs::SystemInstant,
) -> bool {
    use FloatOutBoyAppDataCommand as Command;

    let (command, payload) = match float_out_boy_command(bytes) {
        Ok(Some(command)) => command,
        Ok(None) => return false,
        Err(error) => {
            context.with_effects(|effects| log_float_out_boy_command_header_error(effects, error));
            return false;
        }
    };
    match command {
        Command::ConfigSave => handle_config_save_packet(context, now),
        Command::ConfigRestore => handle_config_restore_packet(context, now),
        Command::Lock => handle_lock_packet(context, payload, now),
        Command::HandTest => handle_handtest_packet(context, payload, now),
        Command::Flywheel => handle_flywheel_packet(context, payload, now),
        Command::TuneDefaults => {
            handle_phased_tune_packet(context, reply, TuneCommand::Defaults, payload, now)
        }
        Command::RuntimeTune => {
            handle_phased_tune_packet(context, reply, TuneCommand::Runtime, payload, now)
        }
        Command::TuneTilt => {
            handle_phased_tune_packet(context, reply, TuneCommand::Tilt, payload, now)
        }
        Command::TuneOther => {
            handle_phased_tune_packet(context, reply, TuneCommand::Other, payload, now)
        }
        Command::Booster => {
            handle_phased_tune_packet(context, reply, TuneCommand::Booster, payload, now)
        }
        Command::PrintInfo | Command::Experiment => true,
        Command::RealtimeDataIds => handle_phased_realtime_ids_packet(reply),
        Command::Info => handle_phased_info_packet(context, reply, payload),
        Command::GetRealtimeData => handle_phased_legacy_realtime_packet(context, reply),
        Command::RealtimeData => handle_phased_realtime_data_packet(context, telemetry, reply, now),
        Command::RealtimeDataSelected => {
            handle_phased_realtime_selected_packet(context, telemetry, reply, payload, now)
        }
        Command::GetAllData => handle_phased_all_data_packet(context, telemetry, reply, payload),
        Command::AlertsList => handle_phased_alerts_list_packet(context, telemetry, reply, payload),
        Command::LcmPoll => handle_phased_lcm_poll_packet(context, telemetry, reply, payload),
        Command::LcmLightInfo => {
            handle_phased_lcm_packet(context, telemetry, reply, LcmCommand::LightInfo, payload)
        }
        Command::LcmLightControl => {
            handle_phased_lcm_packet(context, telemetry, reply, LcmCommand::LightControl, payload)
        }
        Command::LcmDeviceInfo => {
            handle_phased_lcm_packet(context, telemetry, reply, LcmCommand::DeviceInfo, payload)
        }
        Command::LcmGetBattery => {
            handle_phased_lcm_packet(context, telemetry, reply, LcmCommand::GetBattery, payload)
        }
        Command::LightsControl => handle_lights_control_packet(context, reply, payload),
        Command::DataRecordRequest => handle_phased_data_recorder_packet(context, reply, payload),
        Command::ChargingState => {
            handle_phased_state_command_packet(context, StateCommand::ChargingState, payload, now)
        }
        Command::Remote => {
            handle_phased_state_command_packet(context, StateCommand::Remote, payload, now)
        }
        Command::AlertsControl => {
            handle_phased_state_command_packet(context, StateCommand::AlertsControl, payload, now)
        }
        Command::DataRecordHeader | Command::DataRecordData | Command::LcmDebug => false,
    }
}

impl vescpkg_rs::AppDataHandler for FloatOutBoyAppData {
    type State = FloatOutBoyPackageState;

    fn handle(
        context: &mut vescpkg_rs::StatefulCallbackContext<'_, Self::State>,
        packet: vescpkg_rs::AppDataPacket<'_>,
        reply: &mut vescpkg_rs::AppDataReply<'_>,
    ) {
        let firmware = context.firmware();
        let _ = dispatch_app_data(
            context,
            &firmware.telemetry(),
            reply,
            packet.as_bytes(),
            &mut || firmware.clock().now(),
        );
    }
}

vescpkg_rs::firmware_stateful_app_data_callback!(FloatOutBoyAppData);

#[cfg(test)]
mod tests;
