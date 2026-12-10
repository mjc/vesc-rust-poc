use float_out_boy_protocol::trail_telemetry::{
    TrailSessionInfoV1, encode_trail_session_info_request,
};

use super::super::{DeployError, probes::CUSTOM_APP_DATA_RESPONSE_TIMEOUT};
use crate::package_install::PackageInstallError;
use crate::package_transport::{BtlePackageInstallTransport, FirmwareVersion};

pub(super) fn read_trail_session_preflight(
    transport: &BtlePackageInstallTransport,
) -> Result<(FirmwareVersion, TrailSessionInfoV1), DeployError> {
    let firmware_version = transport
        .firmware_version()
        .map_err(DeployError::Transport)?;
    let session_raw = transport
        .custom_app_data(
            &encode_trail_session_info_request(),
            CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
        )
        .map_err(DeployError::Transport)?;
    let session_info = TrailSessionInfoV1::decode_response(&session_raw).map_err(|error| {
        DeployError::Transport(PackageInstallError::Device(format!(
            "invalid Trail Feel session info response: {error}"
        )))
    })?;
    Ok((firmware_version, session_info))
}
