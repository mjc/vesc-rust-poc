use std::fmt::Write as _;
use std::time::Duration;

use vesc_protocol::WireCommand;
use vesc_protocol::ble_loopback::LoopbackPacket;

use super::DeployError;
use crate::loopback::{LoopbackReport, LoopbackTarget, LoopbackTransportError};
use crate::package_transport::{
    BtlePackageInstallTransport, FirmwareImuSettings, FirmwareSetupValues, FirmwareVersion,
    LispStats, VescClientError, VescSession,
};
use crate::vesc_uart::encode_packet;

const COMM_CUSTOM_APP_DATA: u8 = 36;
const CUSTOM_CONFIG_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const LOOPBACK_RESPONSE_TIMEOUT: Duration = Duration::from_secs(8);
pub(super) const CUSTOM_APP_DATA_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const LISP_STATS_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const FIRMWARE_IMU_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const FIRMWARE_VALUES_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);

/// Opens BLE and runs the standard package app-data loopback sequence.
///
/// # Errors
///
/// Returns an error when BLE cannot be opened or the package does not answer the loopback probe.
pub fn run_loopback_probe(
    target: LoopbackTarget,
    mut progress: impl FnMut(String),
) -> Result<LoopbackReport, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport
        .open_without_preflight(target.clone())
        .map_err(DeployError::Transport)?;
    progress(if target.is_serial() {
        "USB serial session open".to_owned()
    } else {
        "BLE session open".to_owned()
    });
    let result = transport
        .with_loopback_session(|session| run_loopback_on_session(session, target, &mut progress))
        .map_err(DeployError::Loopback);
    transport.close();
    result
}

/// Opens BLE and exchanges one custom app-data payload with the installed package.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or the package response fails.
pub fn run_custom_app_data_probe(
    target: LoopbackTarget,
    payload: &[u8],
) -> Result<CustomAppDataProbeReport, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
        let firmware_version = transport
            .firmware_version()
            .map_err(DeployError::Transport)?;
        let response = transport
            .custom_app_data(payload, CUSTOM_APP_DATA_RESPONSE_TIMEOUT)
            .map_err(DeployError::Transport)?;
        Ok(CustomAppDataProbeReport {
            firmware_version,
            response,
        })
    })();
    transport.close();
    result
}

/// Opens BLE and reads the active package custom configuration.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or the config response fails.
pub fn run_custom_config_probe(target: LoopbackTarget) -> Result<Vec<u8>, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = transport
        .custom_config(0, CUSTOM_CONFIG_RESPONSE_TIMEOUT)
        .map_err(DeployError::Transport);
    transport.close();
    result
}

/// Firmware identity and setup values captured by one read-only BLE probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareValuesProbeReport {
    firmware_version: FirmwareVersion,
    values: FirmwareSetupValues,
}

impl FirmwareValuesProbeReport {
    /// Return the firmware version captured during preflight.
    #[must_use]
    pub const fn firmware_version(self) -> FirmwareVersion {
        self.firmware_version
    }

    /// Return the controller setup values.
    #[must_use]
    pub const fn values(self) -> FirmwareSetupValues {
        self.values
    }
}

/// Opens BLE and reads the controller firmware identity, odometer, and uptime.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or decoding fails.
pub fn run_firmware_values_probe(
    target: LoopbackTarget,
) -> Result<FirmwareValuesProbeReport, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
        let firmware_version = transport
            .firmware_version()
            .map_err(DeployError::Transport)?;
        let values = transport
            .firmware_setup_values(FIRMWARE_VALUES_RESPONSE_TIMEOUT)
            .map_err(DeployError::Transport)?;
        Ok(FirmwareValuesProbeReport {
            firmware_version,
            values,
        })
    })();
    transport.close();
    result
}

/// Opens BLE and reads the Lisp evaluator's current runtime statistics.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or the Lisp response fails.
pub fn run_lisp_stats_probe(target: LoopbackTarget) -> Result<LispStats, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = transport
        .lisp_stats(LISP_STATS_RESPONSE_TIMEOUT)
        .map_err(DeployError::Transport);
    transport.close();
    result
}

/// Opens BLE and reads the live firmware IMU AHRS settings.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or app-config decoding fails.
pub fn run_firmware_imu_probe(
    target: LoopbackTarget,
    set_live: Option<FirmwareImuSettings>,
    store: bool,
) -> Result<FirmwareImuSettings, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
        if let Some(settings) = set_live {
            if store {
                transport
                    .store_firmware_imu_settings(settings, FIRMWARE_IMU_RESPONSE_TIMEOUT)
                    .map_err(DeployError::Transport)?;
            } else {
                transport
                    .set_firmware_imu_settings_live(settings, FIRMWARE_IMU_RESPONSE_TIMEOUT)
                    .map_err(DeployError::Transport)?;
            }
        }
        transport
            .firmware_imu_settings(FIRMWARE_IMU_RESPONSE_TIMEOUT)
            .map_err(DeployError::Transport)
    })();
    transport.close();
    result
}

/// One custom app-data response and its preflight firmware identity.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CustomAppDataProbeReport {
    firmware_version: FirmwareVersion,
    response: Vec<u8>,
}

impl CustomAppDataProbeReport {
    /// Return the firmware version captured before the request.
    #[must_use]
    pub const fn firmware_version(&self) -> FirmwareVersion {
        self.firmware_version
    }

    /// Return the package response payload.
    #[must_use]
    pub fn response(&self) -> &[u8] {
        &self.response
    }
}

fn run_loopback_on_session(
    session: &mut VescSession,
    target: LoopbackTarget,
    progress: &mut impl FnMut(String),
) -> Result<LoopbackReport, LoopbackTransportError> {
    progress("step fw-version-preflight: starting".to_owned());
    session
        .confirm_fw_version()
        .map_err(map_client_device_error)?;
    progress("step fw-version-preflight: received COMM_FW_VERSION ok".to_owned());

    session.clear_packet_state();

    let steps: [(&'static str, LoopbackPacket); 4] = [
        (
            "ping",
            LoopbackPacket::new(WireCommand::Ping, &[]).expect("ping"),
        ),
        (
            "echo",
            LoopbackPacket::new(WireCommand::Echo, &[9, 8]).expect("echo"),
        ),
        (
            "status",
            LoopbackPacket::new(WireCommand::Status, &[]).expect("status"),
        ),
        (
            "teardown",
            LoopbackPacket::new(WireCommand::Teardown, &[]).expect("teardown"),
        ),
    ];

    let mut commands = Vec::with_capacity(steps.len());
    for (step, packet) in steps {
        session.clear_packet_state();
        progress(format!("step {step}: starting"));
        let (payload, len) = packet.encode();
        let wire = build_custom_app_data_packet(&payload[..len]);
        progress(format!(
            "step {step}: sending {} byte(s) wire={}",
            wire.len(),
            hex_snippet(&wire, 48)
        ));
        session
            .send_packet_bytes(&wire)
            .map_err(map_client_device_error)?;

        let response = session
            .receive_app_data_with(LOOPBACK_RESPONSE_TIMEOUT, |reply| {
                vescpkg_client::AppDataReply::<Vec<u8>, std::convert::Infallible>::Match(
                    reply.to_vec(),
                )
            })
            .map_err(|error| match error {
                vescpkg_client::AppDataExchangeError::Client(client) => {
                    map_client_device_error(client)
                }
                vescpkg_client::AppDataExchangeError::Rejected(never) => match never {},
            })?;
        let decoded =
            LoopbackPacket::decode(&response).map_err(LoopbackTransportError::Protocol)?;
        progress(format!(
            "step {step}: reply {:?} wire={}",
            decoded.frame().command(),
            hex_snippet(&response, 32)
        ));
        commands.push(decoded.frame().command());
    }

    Ok(LoopbackReport::new(target, commands))
}

fn build_custom_app_data_packet(payload: &[u8]) -> Vec<u8> {
    let mut data = Vec::with_capacity(payload.len() + 1);
    data.push(COMM_CUSTOM_APP_DATA);
    data.extend_from_slice(payload);
    encode_packet(&data)
}

fn hex_snippet(bytes: &[u8], max_bytes: usize) -> String {
    let shown = bytes.len().min(max_bytes);
    let mut hex = String::with_capacity(shown * 2 + usize::from(bytes.len() > max_bytes));
    bytes[..shown].iter().for_each(|byte| {
        write!(&mut hex, "{byte:02x}").expect("writing to a String cannot fail");
    });
    if bytes.len() > max_bytes {
        hex.push('…');
    }
    hex
}

fn map_client_device_error(error: VescClientError) -> LoopbackTransportError {
    LoopbackTransportError::Device(error.detail().to_owned())
}
