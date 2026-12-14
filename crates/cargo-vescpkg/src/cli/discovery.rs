use std::process::ExitCode;
use std::time::Duration;

use clap::{Args, ValueEnum};

use crate::package_transport::{DiscoveredDevice, discover_devices};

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
}

pub(super) fn run_scan(args: ScanArgs) -> ExitCode {
    let devices = match discover_devices(Duration::from_millis(u64::from(args.timeout_ms))) {
        Ok(devices) => devices,
        Err(error) => {
            eprintln!("Device scan failed: {error}");
            return ExitCode::FAILURE;
        }
    };

    match format_devices(&devices, args.format) {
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
    format: ScanOutputFormat,
) -> Result<String, serde_json::Error> {
    match format {
        ScanOutputFormat::Human => Ok(format_human(devices)),
        ScanOutputFormat::Json => {
            let records = devices
                .iter()
                .map(DiscoveredDevice::to_json)
                .collect::<Vec<_>>();
            let mut output = serde_json::to_string_pretty(&records)?;
            output.push('\n');
            Ok(output)
        }
        ScanOutputFormat::Jsonl => devices
            .iter()
            .try_fold(String::new(), |mut output, device| {
                output.push_str(&serde_json::to_string(&device.to_json())?);
                output.push('\n');
                Ok(output)
            }),
    }
}

fn format_human(devices: &[DiscoveredDevice]) -> String {
    match devices {
        [] => "No VESC devices found.\n".to_owned(),
        devices => devices
            .iter()
            .map(|device| {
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
                format!(
                    "{transport}{name} — {}{rssi}\n",
                    escape_controls(device.address_or_path())
                )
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
    use super::{ScanOutputFormat, format_devices};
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
        let output = format_devices(&devices(), ScanOutputFormat::Human).expect("format devices");

        assert_eq!(
            output,
            "BLE VESC BLE UART — AA:BB:CC:DD:EE:FF (-48 dBm)\nUSB serial — /dev/ttyACM0\n"
        );
    }

    #[test]
    fn json_format_is_an_array_with_the_shared_device_schema() {
        let output = format_devices(&devices(), ScanOutputFormat::Json).expect("format devices");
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
        let output = format_devices(&devices(), ScanOutputFormat::Jsonl).expect("format devices");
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
            format_devices(&[], ScanOutputFormat::Human).expect("human output"),
            "No VESC devices found.\n"
        );
        assert_eq!(
            format_devices(&[], ScanOutputFormat::Json).expect("JSON output"),
            "[]\n"
        );
        assert_eq!(
            format_devices(&[], ScanOutputFormat::Jsonl).expect("JSONL output"),
            ""
        );
    }
}
