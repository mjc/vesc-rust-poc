use float_out_boy_protocol::trail::{
    TrailConfigAckStatus, TrailConfigV1, decode_get_trail_config_response,
    decode_set_trail_config_response, encode_get_trail_config_request,
    encode_set_trail_config_request,
};

use super::super::{DeployError, probes::CUSTOM_APP_DATA_RESPONSE_TIMEOUT};
use crate::loopback::LoopbackTarget;
use crate::package_install::PackageInstallError;
use crate::package_transport::{BtlePackageInstallTransport, FirmwareVersion};

/// Trail Feel configuration returned by a read operation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailConfigReadReport {
    firmware_version: FirmwareVersion,
    config: TrailConfigV1,
}

impl TrailConfigReadReport {
    /// Return the firmware version captured before the request.
    #[must_use]
    pub const fn firmware_version(&self) -> FirmwareVersion {
        self.firmware_version
    }

    /// Return the active device `TrailConfigV1`.
    #[must_use]
    pub const fn config(&self) -> TrailConfigV1 {
        self.config
    }
}

/// Trail Feel configuration returned by an update operation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailConfigUpdateReport {
    firmware_version: FirmwareVersion,
    ack_status: TrailConfigAckStatus,
    config: TrailConfigV1,
}

impl TrailConfigUpdateReport {
    /// Return the firmware version captured before the update.
    #[must_use]
    pub const fn firmware_version(&self) -> FirmwareVersion {
        self.firmware_version
    }

    /// Return the acknowledgement status for the update.
    #[must_use]
    pub const fn ack_status(&self) -> TrailConfigAckStatus {
        self.ack_status
    }

    /// Return the active device `TrailConfigV1` after the update.
    #[must_use]
    pub const fn config(&self) -> TrailConfigV1 {
        self.config
    }
}

/// Opens one BLE session and reads the active Float Out Boy `TrailConfigV1`.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or decoding fails.
pub fn run_fob_trail_config_get(
    target: LoopbackTarget,
) -> Result<TrailConfigReadReport, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
        let firmware_version = transport
            .firmware_version()
            .map_err(DeployError::Transport)?;
        let response = transport
            .custom_app_data(
                &encode_get_trail_config_request(),
                CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
            )
            .map_err(DeployError::Transport)?;
        let config = decode_get_trail_config_response(&response).map_err(|error| {
            DeployError::Transport(PackageInstallError::Device(format!(
                "invalid Trail Feel config response: {error}"
            )))
        })?;
        Ok(TrailConfigReadReport {
            firmware_version,
            config,
        })
    })();
    transport.close();
    result
}

/// Opens one BLE session, reads the active `TrailConfigV1`, applies `update`, and sends `SetTrailConfig`.
///
/// # Errors
///
/// Returns an error when BLE, transport, validation, or decoding fails.
pub fn run_fob_trail_config_update(
    target: LoopbackTarget,
    update: impl FnOnce(TrailConfigV1) -> Result<TrailConfigV1, String>,
) -> Result<TrailConfigUpdateReport, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
        let firmware_version = transport
            .firmware_version()
            .map_err(DeployError::Transport)?;
        let current_resp = transport
            .custom_app_data(
                &encode_get_trail_config_request(),
                CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
            )
            .map_err(DeployError::Transport)?;
        let current = decode_get_trail_config_response(&current_resp).map_err(|error| {
            DeployError::Transport(PackageInstallError::Device(format!(
                "invalid Trail Feel config response: {error}"
            )))
        })?;
        let next = update(current)
            .map_err(|reason| DeployError::Transport(PackageInstallError::Device(reason)))?;
        let set_resp = transport
            .custom_app_data(
                &encode_set_trail_config_request(&next),
                CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
            )
            .map_err(DeployError::Transport)?;
        let (ack_status, active) =
            decode_set_trail_config_response(&set_resp).map_err(|error| {
                DeployError::Transport(PackageInstallError::Device(format!(
                    "invalid Trail Feel config ack response: {error}"
                )))
            })?;
        Ok(TrailConfigUpdateReport {
            firmware_version,
            ack_status,
            config: active,
        })
    })();
    transport.close();
    result
}
