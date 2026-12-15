use std::process::ExitCode;
use std::time::Duration;

use clap::{Args, ValueEnum};

use crate::package_transport::{
    DiscoveredDevice, DiscoveryTransport, FirmwareVersionInfo, VescClientError, VescClientFailure,
    discover_devices, open_vesc_session,
};
use vescpkg_client::{BleSelector, DeviceTarget};

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub(super) enum ScanOutputFormat {
    Human,
    Json,
    Jsonl,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct ScanArgs {
    /// BLE scan duration in milliseconds (100–60000).
    #[arg(
        long,
        default_value_t = 3000,
        value_parser = clap::value_parser!(u16).range(100..=60000)
    )]
    pub(super) timeout_ms: u16,
    /// Output format: human-readable lines, a JSON array, or one JSON object per line.
    #[arg(long, value_enum, default_value_t = ScanOutputFormat::Human)]
    pub(super) format: ScanOutputFormat,
    /// Connect to each discovered device and query firmware identity.
    #[arg(long)]
    pub(super) probe_firmware: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum FirmwareProbe {
    Identified(FirmwareVersionInfo),
    Failed {
        stage: VescClientFailure,
        detail: String,
    },
}

pub(super) fn run_scan(args: ScanArgs) -> ExitCode {
    let devices = match discover_devices(Duration::from_millis(u64::from(args.timeout_ms))) {
        Ok(devices) => devices,
        Err(error) => {
            eprintln!("Device scan failed: {error}");
            return ExitCode::FAILURE;
        }
    };

    let probes = args
        .probe_firmware
        .then(|| devices.iter().map(probe_firmware).collect::<Vec<_>>());
    match format_devices(&devices, probes.as_deref(), args.format) {
        Ok(output) => {
            print!("{output}");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("Could not encode scan results: {error}");
            ExitCode::FAILURE
        }
    }
}

fn format_devices(
    devices: &[DiscoveredDevice],
    probes: Option<&[FirmwareProbe]>,
    format: ScanOutputFormat,
) -> Result<String, serde_json::Error> {
    match format {
        ScanOutputFormat::Human => Ok(format_human(devices, probes)),
        ScanOutputFormat::Json => {
            let records = devices
                .iter()
                .enumerate()
                .map(|(index, device)| device_json(device, probes.and_then(|all| all.get(index))))
                .collect::<Vec<_>>();
            let mut output = serde_json::to_string_pretty(&records)?;
            output.push('\n');
            Ok(output)
        }
        ScanOutputFormat::Jsonl => {
            devices
                .iter()
                .enumerate()
                .try_fold(String::new(), |mut output, (index, device)| {
                    output.push_str(&serde_json::to_string(&device_json(
                        device,
                        probes.and_then(|all| all.get(index)),
                    ))?);
                    output.push('\n');
                    Ok(output)
                })
        }
    }
}

fn device_json(device: &DiscoveredDevice, probe: Option<&FirmwareProbe>) -> serde_json::Value {
    let mut record = device.to_json();
    if let Some(probe) = probe {
        record["firmware_probe"] = match probe {
            FirmwareProbe::Identified(info) => serde_json::json!({
                "status": "identified",
                "hw_name": info.hw_name(),
                "major": info.major(),
                "minor": info.minor(),
                "uuid": info.uuid().iter().map(|byte| format!("{byte:02x}")).collect::<String>(),
                "qmlui_crc": info.qmlui_crc(),
            }),
            FirmwareProbe::Failed { stage, detail } => serde_json::json!({
                "status": "failed", "stage": format!("{stage:?}"), "detail": detail,
            }),
        };
    }
    record
}

fn probe_firmware(device: &DiscoveredDevice) -> FirmwareProbe {
    let target = match device.transport() {
        DiscoveryTransport::Ble => device.name().map_or_else(
            || DeviceTarget::Ble(BleSelector::Address(device.address_or_path().to_owned())),
            |name| {
                DeviceTarget::Ble(BleSelector::NameAndAddress {
                    name: name.to_owned(),
                    address: device.address_or_path().to_owned(),
                })
            },
        ),
        DiscoveryTransport::UsbSerial => {
            DeviceTarget::SerialPort(device.address_or_path().to_owned())
        }
    };
    let mut session = match open_vesc_session(&target) {
        Ok(session) => session,
        Err(error) => return failed_probe(error),
    };
    let identity = session.firmware_version();
    let disconnect = session.disconnect();
    match (identity, disconnect) {
        (Ok(info), Ok(())) => FirmwareProbe::Identified(info),
        (Err(error), _) | (Ok(_), Err(error)) => failed_probe(error),
    }
}

fn failed_probe(error: VescClientError) -> FirmwareProbe {
    FirmwareProbe::Failed {
        stage: error.step(),
        detail: error.detail().to_owned(),
    }
}

fn format_human(devices: &[DiscoveredDevice], probes: Option<&[FirmwareProbe]>) -> String {
    match devices {
        [] => "No VESC devices found.\n".to_owned(),
        devices => devices
            .iter()
            .enumerate()
            .map(|(index, device)| {
                let transport = match device.transport() {
                    crate::package_transport::DiscoveryTransport::Ble => "BLE",
                    crate::package_transport::DiscoveryTransport::UsbSerial => "USB serial",
                };
                let name = device
                    .name()
                    .map_or_else(String::new, |name| format!(" {}", escape_controls(name)));
                let rssi = device
                    .rssi()
                    .map_or_else(String::new, |rssi| format!(" ({rssi} dBm)"));
                let mut line = format!(
                    "{transport}{name} — {}{rssi}\n",
                    escape_controls(device.address_or_path())
                );
                if let Some(probe) = probes.and_then(|all| all.get(index)) {
                    match probe {
                        FirmwareProbe::Identified(info) => line.push_str(&format!(
                            "  Firmware: {} {}.{}\n",
                            escape_controls(info.hw_name()),
                            info.major(),
                            info.minor()
                        )),
                        FirmwareProbe::Failed { stage, detail } => line.push_str(&format!(
                            "  Firmware probe failed at {stage:?}: {}\n",
                            escape_controls(detail)
                        )),
                    }
                }
                line
            })
            .collect(),
    }
}

fn escape_controls(value: &str) -> String {
    value
        .chars()
        .flat_map(char::escape_debug)
        .collect::<String>()
}

#[cfg(test)]
mod tests {
    use super::{FirmwareProbe, ScanOutputFormat, format_devices};
    use crate::package_transport::{DiscoveredDevice, DiscoveryTransport};

    fn devices() -> Vec<DiscoveredDevice> {
        vec![
            DiscoveredDevice::new(
                DiscoveryTransport::Ble,
                Some("VESC BLE UART".to_owned()),
                "AA:BB:CC:DD:EE:FF".to_owned(),
                Some(-48),
                true,
            ),
            DiscoveredDevice::new(
                DiscoveryTransport::UsbSerial,
                None,
                "/dev/ttyACM0".to_owned(),
                None,
                true,
            ),
        ]
    }

    #[test]
    fn human_format_lists_transport_name_address_and_signal() {
        let output =
            format_devices(&devices(), None, ScanOutputFormat::Human).expect("format devices");

        assert_eq!(
            output,
            "BLE VESC BLE UART — AA:BB:CC:DD:EE:FF (-48 dBm)\nUSB serial — /dev/ttyACM0\n"
        );
    }

    #[test]
    fn json_format_is_an_array_with_the_shared_device_schema() {
        let output =
            format_devices(&devices(), None, ScanOutputFormat::Json).expect("format devices");
        let parsed: serde_json::Value = serde_json::from_str(&output).expect("valid JSON");

        assert_eq!(parsed.as_array().expect("array").len(), 2);
        assert_eq!(parsed[0]["transport"], "ble");
        assert_eq!(parsed[0]["name"], "VESC BLE UART");
        assert_eq!(parsed[0]["rssi"], -48);
        assert_eq!(parsed[1]["transport"], "usb-serial");
        assert_eq!(parsed[1]["name"], serde_json::Value::Null);
    }

    #[test]
    fn jsonl_format_emits_one_record_per_line() {
        let output =
            format_devices(&devices(), None, ScanOutputFormat::Jsonl).expect("format devices");
        let rows = output.lines().collect::<Vec<_>>();

        assert_eq!(rows.len(), 2);
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(rows[0]).expect("first JSON record")["transport"],
            "ble"
        );
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(rows[1]).expect("second JSON record")["transport"],
            "usb-serial"
        );
    }

    #[test]
    fn empty_results_have_valid_output_for_each_format() {
        assert_eq!(
            format_devices(&[], None, ScanOutputFormat::Human).expect("human output"),
            "No VESC devices found.\n"
        );
        assert_eq!(
            format_devices(&[], None, ScanOutputFormat::Json).expect("JSON output"),
            "[]\n"
        );
        assert_eq!(
            format_devices(&[], None, ScanOutputFormat::Jsonl).expect("JSONL output"),
            ""
        );
    }

    #[test]
    fn failed_firmware_probe_keeps_discovery_record_and_reports_stage_and_detail() {
        let probes = [
            FirmwareProbe::Failed {
                stage: super::VescClientFailure::FirmwareHandshake,
                detail: "response timed out".to_owned(),
            },
            FirmwareProbe::Failed {
                stage: super::VescClientFailure::Connect,
                detail: "port busy".to_owned(),
            },
        ];
        let json = format_devices(&devices(), Some(&probes), ScanOutputFormat::Json)
            .expect("format scan and probe results");
        let parsed: serde_json::Value = serde_json::from_str(&json).expect("parse JSON output");

        assert_eq!(parsed.as_array().expect("array").len(), 2);
        assert_eq!(parsed[0]["address_or_path"], "AA:BB:CC:DD:EE:FF");
        assert_eq!(parsed[0]["firmware_probe"]["status"], "failed");
        assert_eq!(parsed[0]["firmware_probe"]["stage"], "FirmwareHandshake");
        assert_eq!(parsed[0]["firmware_probe"]["detail"], "response timed out");

        let human = format_devices(&devices(), Some(&probes), ScanOutputFormat::Human)
            .expect("format human output");
        assert!(human.contains("Firmware probe failed at FirmwareHandshake: response timed out"));
        assert!(human.contains("Firmware probe failed at Connect: port busy"));
    }
}
