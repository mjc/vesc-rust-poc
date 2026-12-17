use std::fmt::Write as _;
use std::time::Duration;

use vesc_protocol::WireCommand;
use vesc_protocol::ble_loopback::LoopbackPacket;

use super::DeployError;
use crate::loopback::{LoopbackReport, LoopbackTarget, LoopbackTransportError};
use crate::package_install::PackageInstallError;
use crate::package_transport::{
    BtlePackageInstallTransport, FirmwareImuSettings, FirmwareSetupValues, FirmwareVersion,
    FirmwareVersionInfo, LispStats, VescClientError, VescSession, open_vesc_session,
};
use crate::vesc_uart::try_encode_packet;
use vescpkg_client::DeviceTarget;

const COMM_CUSTOM_APP_DATA: u8 = 36;
const LOOPBACK_RESPONSE_TIMEOUT: Duration = Duration::from_secs(8);
pub(super) const CUSTOM_APP_DATA_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const LISP_STATS_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const FIRMWARE_IMU_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const FIRMWARE_VALUES_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);

/// Failure while reading or updating firmware IMU settings.
#[derive(Debug)]
pub enum FirmwareImuProbeError {
    /// Opening the device or completing firmware preflight failed.
    Connect(PackageInstallError),
    /// A read-only app-config query or decode failed.
    Read(PackageInstallError),
    /// The read-modify-write exchange failed; the device state may have changed.
    Update(PackageInstallError),
    /// The post-update readback failed after the update request may have been accepted.
    PostUpdateReadback(PackageInstallError),
    /// The live values returned by the device differ from the requested float32 values.
    ReadbackMismatch {
        /// Values requested by the CLI.
        requested: FirmwareImuSettings,
        /// Values returned by the device after the update.
        actual: FirmwareImuSettings,
    },
}

impl std::fmt::Display for FirmwareImuProbeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Connect(error) => write!(f, "connect or firmware preflight failed: {error}"),
            Self::Read(error) => write!(f, "firmware IMU read failed: {error}"),
            Self::Update(error) => {
                write!(
                    f,
                    "firmware IMU update failed; device state may have changed: {error}"
                )
            }
            Self::PostUpdateReadback(error) => write!(
                f,
                "firmware IMU update may have succeeded, but post-update readback failed: {error}"
            ),
            Self::ReadbackMismatch { requested, actual } => write!(
                f,
                "firmware IMU update readback mismatch: requested kp={}, ki={}, decay={}; got kp={}, ki={}, decay={}",
                requested.mahony_kp(),
                requested.mahony_ki(),
                requested.acceleration_confidence_decay(),
                actual.mahony_kp(),
                actual.mahony_ki(),
                actual.acceleration_confidence_decay(),
            ),
        }
    }
}

impl std::error::Error for FirmwareImuProbeError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Connect(error)
            | Self::Read(error)
            | Self::Update(error)
            | Self::PostUpdateReadback(error) => Some(error),
            Self::ReadbackMismatch { .. } => None,
        }
    }
}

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

/// Opens a shared BLE or USB session and reads raw custom-configuration bytes.
///
/// # Errors
///
/// Returns an error when session opening, the config response, or disconnect fails.
pub fn run_custom_config_probe(
    target: DeviceTarget,
    index: u8,
) -> Result<Vec<u8>, VescClientError> {
    let mut session = open_vesc_session(target)?;
    let result = session.custom_config_bytes(index);
    let disconnect = session.disconnect();
    match (result, disconnect) {
        (Err(error), _) => Err(error),
        (Ok(_), Err(error)) => Err(error),
        (Ok(bytes), Ok(())) => Ok(bytes),
    }
}

/// Sends one explicit raw firmware command over a shared typed device session.
///
/// The command is never retried. After a write attempt, a failure may leave the device-side
/// outcome unknown because arbitrary command semantics are not available to the host.
pub fn run_raw_message_probe(
    target: DeviceTarget,
    command: u8,
    payload: &[u8],
    expected_reply_command: u8,
    timeout: Duration,
) -> Result<Vec<u8>, VescClientError> {
    let mut session = open_vesc_session(target)?;
    let result = session.raw_command_exchange(command, payload, expected_reply_command, timeout);
    let disconnect = session.disconnect();
    match (result, disconnect) {
        (Err(error), _) => Err(error),
        (Ok(_), Err(error)) => Err(error),
        (Ok(reply), Ok(())) => Ok(reply),
    }
}

/// Opens a shared BLE or USB session and reads firmware identity.
///
/// # Errors
///
/// Returns an error when session opening, the identity response, or disconnect fails.
pub fn run_firmware_identity_probe(
    target: DeviceTarget,
) -> Result<FirmwareVersionInfo, VescClientError> {
    let mut session = open_vesc_session(target)?;
    let result = session.confirm_fw_version();
    let disconnect = session.disconnect();
    match (result, disconnect) {
        (Err(error), _) => Err(error),
        (Ok(_), Err(error)) => Err(error),
        (Ok(info), Ok(())) => Ok(info),
    }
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

/// Operation performed by [`run_firmware_imu_probe`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ImuAction {
    /// Read the live firmware IMU AHRS settings without changing controller state.
    Read,
    /// Update the live firmware IMU AHRS settings in RAM without storing to flash.
    SetLive(FirmwareImuSettings),
    /// Update and store the firmware IMU AHRS settings in flash.
    Store(FirmwareImuSettings),
}

/// Opens BLE and reads or updates the live firmware IMU AHRS settings.
///
/// # Errors
///
/// Returns an error when connection, app-config read/update, or post-update verification fails.
pub fn run_firmware_imu_probe(
    target: LoopbackTarget,
    action: ImuAction,
) -> Result<FirmwareImuSettings, FirmwareImuProbeError> {
    let transport = BtlePackageInstallTransport::new().map_err(FirmwareImuProbeError::Connect)?;
    transport
        .open(target)
        .map_err(FirmwareImuProbeError::Connect)?;
    let result = (|| match action {
        ImuAction::Read => transport
            .firmware_imu_settings(FIRMWARE_IMU_RESPONSE_TIMEOUT)
            .map_err(FirmwareImuProbeError::Read),
        ImuAction::SetLive(requested) => {
            transport
                .set_firmware_imu_settings_live(requested, FIRMWARE_IMU_RESPONSE_TIMEOUT)
                .map_err(FirmwareImuProbeError::Update)?;
            let actual = transport
                .firmware_imu_settings(FIRMWARE_IMU_RESPONSE_TIMEOUT)
                .map_err(FirmwareImuProbeError::PostUpdateReadback)?;
            verify_firmware_imu_readback(requested, actual)?;
            Ok(actual)
        }
        ImuAction::Store(requested) => {
            transport
                .store_firmware_imu_settings(requested, FIRMWARE_IMU_RESPONSE_TIMEOUT)
                .map_err(FirmwareImuProbeError::Update)?;
            let actual = transport
                .firmware_imu_settings(FIRMWARE_IMU_RESPONSE_TIMEOUT)
                .map_err(FirmwareImuProbeError::PostUpdateReadback)?;
            verify_firmware_imu_readback(requested, actual)?;
            Ok(actual)
        }
    })();
    transport.close();
    result
}

fn verify_firmware_imu_readback(
    requested: FirmwareImuSettings,
    actual: FirmwareImuSettings,
) -> Result<(), FirmwareImuProbeError> {
    // Both values are float32, which is also the precision of the app-config wire fields.
    if actual == requested {
        Ok(())
    } else {
        Err(FirmwareImuProbeError::ReadbackMismatch { requested, actual })
    }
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
            LoopbackPacket::new(WireCommand::Ping, &[])
                .map_err(LoopbackTransportError::Protocol)?,
        ),
        (
            "echo",
            LoopbackPacket::new(WireCommand::Echo, &[9, 8])
                .map_err(LoopbackTransportError::Protocol)?,
        ),
        (
            "status",
            LoopbackPacket::new(WireCommand::Status, &[])
                .map_err(LoopbackTransportError::Protocol)?,
        ),
        (
            "teardown",
            LoopbackPacket::new(WireCommand::Teardown, &[])
                .map_err(LoopbackTransportError::Protocol)?,
        ),
    ];

    let mut commands = Vec::with_capacity(steps.len());
    for (step, packet) in steps {
        session.clear_packet_state();
        progress(format!("step {step}: starting"));
        let (payload, len) = packet.encode();
        let wire = build_custom_app_data_packet(&payload[..len])?;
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

fn build_custom_app_data_packet(payload: &[u8]) -> Result<Vec<u8>, LoopbackTransportError> {
    let mut data = Vec::with_capacity(payload.len().saturating_add(1));
    data.push(COMM_CUSTOM_APP_DATA);
    data.extend_from_slice(payload);
    try_encode_packet(&data).map_err(|error| LoopbackTransportError::Device(error.to_string()))
}

fn hex_snippet(bytes: &[u8], max_bytes: usize) -> String {
    let shown = bytes.len().min(max_bytes);
    let mut hex = String::with_capacity(shown * 2 + usize::from(bytes.len() > max_bytes));
    for byte in &bytes[..shown] {
        let _ = write!(&mut hex, "{byte:02x}");
    }
    if bytes.len() > max_bytes {
        hex.push('…');
    }
    hex
}

fn map_client_device_error(error: VescClientError) -> LoopbackTransportError {
    LoopbackTransportError::Device(error.detail().to_owned())
}

#[cfg(test)]
mod tests {
    use super::{FirmwareImuProbeError, verify_firmware_imu_readback};
    use crate::package_transport::FirmwareImuSettings;

    #[test]
    fn firmware_imu_readback_accepts_exact_float32_round_trip() {
        let requested =
            FirmwareImuSettings::new(f32::from_bits(0x3dcccccd), f32::from_bits(0x3ecccccd), 0.0);
        let read_back =
            FirmwareImuSettings::new(f32::from_bits(0x3dcccccd), f32::from_bits(0x3ecccccd), 0.0);
        assert!(verify_firmware_imu_readback(requested, read_back).is_ok());
    }

    #[test]
    fn firmware_imu_readback_rejects_a_clamped_value() {
        let requested = FirmwareImuSettings::new(0.1, 0.4, 0.0);
        let read_back = FirmwareImuSettings::new(0.1, 0.2, 0.0);
        assert!(matches!(
            verify_firmware_imu_readback(requested, read_back),
            Err(FirmwareImuProbeError::ReadbackMismatch { .. })
        ));
    }

    #[test]
    fn firmware_imu_update_errors_disclose_uncertain_device_state() {
        use crate::package_install::PackageInstallError;

        let update = FirmwareImuProbeError::Update(PackageInstallError::Device("timeout".into()));
        assert!(update.to_string().contains("device state may have changed"));
        let readback = FirmwareImuProbeError::PostUpdateReadback(PackageInstallError::Device(
            "reply timeout".into(),
        ));
        assert!(readback.to_string().contains("update may have succeeded"));
    }
}
