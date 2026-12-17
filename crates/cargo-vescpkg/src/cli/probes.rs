use std::io;
use std::io::Write;
use std::path::Path;
use std::process::ExitCode;

use tempfile::NamedTempFile;

use super::{CustomAppDataArgs, CustomConfigArgs, DeviceArgs, FirmwareImuArgs, RawMessageArgs};
use crate::{deploy, loopback, package_transport};

pub(super) fn run_custom_config(command: CustomConfigArgs) -> ExitCode {
    let target = match command.device.try_into_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("custom config failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_custom_config_probe(target, command.index) {
        Ok(config) => {
            if let Some(path) = command.output {
                match write_custom_config_export(&path, &config) {
                    Ok(()) => {
                        println!(
                            "custom config index {}: wrote {} bytes to {}",
                            command.index,
                            config.len(),
                            path.display()
                        );
                        ExitCode::SUCCESS
                    }
                    Err(error) => {
                        eprintln!(
                            "custom config failed: could not write {}: {error}",
                            path.display()
                        );
                        ExitCode::FAILURE
                    }
                }
            } else if command.index == 0 {
                println!("custom config: {config:02x?}");
                ExitCode::SUCCESS
            } else {
                println!("custom config index {}: {config:02x?}", command.index);
                ExitCode::SUCCESS
            }
        }
        Err(error) => {
            eprintln!("custom config failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_raw_message(command: RawMessageArgs) -> ExitCode {
    const MAX_RAW_PACKET_LEN: usize = 512;
    if command.payload.len() + 1 > MAX_RAW_PACKET_LEN {
        eprintln!(
            "raw message failed: command plus payload must fit the 512-byte VESC packet limit"
        );
        return ExitCode::FAILURE;
    }
    let target = match command.device.try_into_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("raw message failed before sending: {error}");
            return ExitCode::FAILURE;
        }
    };
    let reply_command = command.reply_command.unwrap_or(command.command);
    match deploy::run_raw_message_probe(
        target,
        command.command,
        &command.payload,
        reply_command,
        std::time::Duration::from_millis(u64::from(command.timeout_ms)),
    ) {
        Ok(reply) => {
            let payload = reply.get(1..).unwrap_or_default();
            let hex = payload
                .iter()
                .map(|byte| format!("{byte:02x}"))
                .collect::<String>();
            println!("raw message reply command={reply_command} payload={hex}");
            ExitCode::SUCCESS
        }
        Err(error) if error.step() == package_transport::VescClientFailure::Disconnect => {
            eprintln!("raw message reply received, but disconnect failed: {error}");
            ExitCode::FAILURE
        }
        Err(error) if matches_unknown_raw_outcome(error.step()) => {
            eprintln!("raw message failed; device outcome is unknown: {error}");
            ExitCode::FAILURE
        }
        Err(error) => {
            eprintln!("raw message failed before request completion: {error}");
            ExitCode::FAILURE
        }
    }
}

const fn matches_unknown_raw_outcome(step: package_transport::VescClientFailure) -> bool {
    match step {
        package_transport::VescClientFailure::Write
        | package_transport::VescClientFailure::ReplyTimeout
        | package_transport::VescClientFailure::ProtocolDecode => true,
        package_transport::VescClientFailure::Discovery
        | package_transport::VescClientFailure::Connect
        | package_transport::VescClientFailure::MtuServiceSetup
        | package_transport::VescClientFailure::FirmwareHandshake
        | package_transport::VescClientFailure::Disconnect => false,
    }
}

fn write_custom_config_export(path: &Path, config: &[u8]) -> io::Result<()> {
    let parent = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let mut output = NamedTempFile::new_in(parent)?;
    output.write_all(config)?;
    output.persist(path).map_err(|error| error.error)?;
    Ok(())
}

pub(super) fn run_lisp_stats(command: DeviceArgs) -> ExitCode {
    let target = match command.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("lisp stats failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_lisp_stats_probe(target) {
        Ok(stats) => {
            println!(
                "lisp stats: cpu={:.2}% heap={:.2}% memory={:.2}% stack={:.2}% result={}",
                stats.cpu_usage(),
                stats.heap_usage(),
                stats.memory_usage(),
                stats.stack_usage(),
                stats.result(),
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("lisp stats failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_firmware_identity(command: DeviceArgs) -> ExitCode {
    let target = match command.try_into_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("firmware identity failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_firmware_identity_probe(target) {
        Ok(info) => {
            let hardware_name = info
                .hw_name()
                .chars()
                .flat_map(char::escape_debug)
                .collect::<String>();
            let uuid = info
                .uuid()
                .iter()
                .map(|byte| format!("{byte:02x}"))
                .collect::<String>();
            println!(
                "firmware identity: {hardware_name} {}.{} controller_uuid={uuid}",
                info.major(),
                info.minor()
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("firmware identity failed: {error}");
            ExitCode::FAILURE
        }
    }
}

pub(super) fn run_firmware_values(command: DeviceArgs) -> ExitCode {
    let target = match command.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("firmware values failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_firmware_values_probe(target) {
        Ok(report) => {
            let version = report.firmware_version();
            let values = report.values();
            println!(
                "firmware {}.{} values: odometer={}m uptime={}ms",
                version.major(),
                version.minor(),
                values.odometer_meters(),
                values.uptime_ms(),
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("firmware values failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_firmware_imu(command: FirmwareImuArgs) -> ExitCode {
    let action = match (command.set_live.as_deref(), command.store) {
        (None, _) => deploy::ImuAction::Read,
        (Some(&[kp, ki, decay]), false) => {
            deploy::ImuAction::SetLive(package_transport::FirmwareImuSettings::new(kp, ki, decay))
        }
        (Some(&[kp, ki, decay]), true) => {
            deploy::ImuAction::Store(package_transport::FirmwareImuSettings::new(kp, ki, decay))
        }
        (Some(_), _) => {
            eprintln!("firmware IMU failed: expected 3 float values for --set-live");
            return ExitCode::FAILURE;
        }
    };
    let target = match command.device.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("firmware IMU target failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_firmware_imu_probe(target, action) {
        Ok(settings) => {
            let outcome = firmware_imu_outcome(action);
            println!(
                "firmware IMU {outcome}: mahony-kp={} mahony-ki={} acceleration-confidence-decay={}",
                settings.mahony_kp(),
                settings.mahony_ki(),
                settings.acceleration_confidence_decay(),
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("firmware IMU operation failed: {error}");
            ExitCode::from(1)
        }
    }
}

const fn firmware_imu_outcome(action: deploy::ImuAction) -> &'static str {
    match action {
        deploy::ImuAction::Read => "read only",
        deploy::ImuAction::SetLive(_) => "accepted in RAM",
        deploy::ImuAction::Store(_) => "store request acknowledged; live readback matches",
    }
}

pub(super) fn run_custom_app_data(command: CustomAppDataArgs) -> ExitCode {
    let target = match command.device.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("custom app-data failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_custom_app_data_probe(target, &command.payload) {
        Ok(report) => {
            let version = report.firmware_version();
            let response = report.response();
            println!(
                "custom app-data firmware={}.{} response: {response:02x?}",
                version.major(),
                version.minor()
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("custom app-data failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_audio_beep(command: DeviceArgs) -> ExitCode {
    use vesc_protocol::audio_smoke::{BeepResponse, BeepStatus, encode_beep_command};

    let target = match command.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("audio beep failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_custom_app_data_probe(target, &encode_beep_command()) {
        Ok(report) => match BeepResponse::decode(report.response()).map(BeepResponse::status) {
            Ok(BeepStatus::Played) => {
                let version = report.firmware_version();
                println!(
                    "audio beep accepted on firmware={}.{}",
                    version.major(),
                    version.minor()
                );
                ExitCode::SUCCESS
            }
            Ok(status) => {
                eprintln!("audio beep was not played: {status:?}");
                ExitCode::from(1)
            }
            Err(error) => {
                eprintln!("audio beep returned an invalid response: {error:?}");
                ExitCode::from(1)
            }
        },
        Err(error) => {
            eprintln!("audio beep failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn format_target_summary(target: &loopback::LoopbackTarget) -> String {
    if let Some(port) = target.serial_port_path() {
        format!("port={port}")
    } else if target.is_usb_auto() {
        "transport=usb".to_owned()
    } else if let (Some(name), Some(address)) = (target.ble_name(), target.address()) {
        format!("device={name} address={address}")
    } else if let Some(address) = target.address() {
        format!("address={address}")
    } else if let Some(name) = target.ble_name() {
        format!("device={name}")
    } else {
        format!(
            "device={} service={}",
            target.device_name_hint(),
            target.service_name_hint()
        )
    }
}

fn print_loopback_report(report: &loopback::LoopbackReport) {
    println!(
        "loopback ok on {}: {:?}",
        format_target_summary(report.target()),
        report.commands()
    );
}

pub(super) fn run_probe(command: DeviceArgs) -> ExitCode {
    let target = match command.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("loopback failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_loopback_probe(target, |event| println!("loopback: {event}")) {
        Ok(report) => {
            print_loopback_report(&report);
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("loopback failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_control_loop_probe(command: DeviceArgs) -> ExitCode {
    let target = match command.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("control-loop failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_control_loop_probe(target, |event| println!("control-loop: {event}")) {
        Ok(report) => {
            let first = report
                .statuses()
                .first()
                .map_or(0, |status| status.tick_count());
            let last = report
                .statuses()
                .last()
                .map_or(0, |status| status.tick_count());
            println!(
                "control-loop ok on {}: ticks={first}->{last} elapsed={:?} tick-period={:?}..{:?} jitter={:?}",
                format_target_summary(report.target()),
                report.elapsed(),
                report.timing().min_tick_period(),
                report.timing().max_tick_period(),
                report.timing().jitter(),
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("control-loop failed: {error}");
            ExitCode::from(1)
        }
    }
}

#[cfg(test)]
mod tests;
