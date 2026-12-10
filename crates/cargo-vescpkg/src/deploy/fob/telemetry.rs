use std::time::{Duration, Instant};

use float_out_boy_protocol::trail_telemetry::{
    TrailSessionInfoV1, TrailTelemetryV1, encode_trail_session_info_request,
    encode_trail_telemetry_request,
};

use super::super::{DeployError, probes::CUSTOM_APP_DATA_RESPONSE_TIMEOUT};
use crate::loopback::LoopbackTarget;
use crate::package_install::PackageInstallError;
use crate::package_transport::{BtlePackageInstallTransport, FirmwareVersion};

/// One decoded Trail Feel telemetry sample with its host monotonic capture timestamp.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FobTrailLogSample {
    elapsed: Duration,
    telemetry: TrailTelemetryV1,
}

impl FobTrailLogSample {
    /// Construct one decoded telemetry sample entry.
    #[must_use]
    pub const fn new(elapsed: Duration, telemetry: TrailTelemetryV1) -> Self {
        Self { elapsed, telemetry }
    }

    /// Host elapsed time since the logging session opened.
    #[must_use]
    pub const fn elapsed(&self) -> Duration {
        self.elapsed
    }

    /// Decoded Trail Feel telemetry payload.
    #[must_use]
    pub const fn telemetry(&self) -> TrailTelemetryV1 {
        self.telemetry
    }
}

/// Complete Trail Feel logging capture including preflight firmware identity and session metadata.
#[derive(Debug, Clone, PartialEq)]
pub struct FobTrailLogReport {
    firmware_version: FirmwareVersion,
    session_info: TrailSessionInfoV1,
    samples: Vec<FobTrailLogSample>,
}

impl FobTrailLogReport {
    /// Construct a report from decoded session metadata and samples.
    #[must_use]
    pub fn new(
        firmware_version: FirmwareVersion,
        session_info: TrailSessionInfoV1,
        samples: Vec<FobTrailLogSample>,
    ) -> Self {
        Self {
            firmware_version,
            session_info,
            samples,
        }
    }

    /// Firmware identity captured during preflight.
    #[must_use]
    pub const fn firmware_version(&self) -> FirmwareVersion {
        self.firmware_version
    }

    /// Active session metadata captured before polling samples.
    #[must_use]
    pub const fn session_info(&self) -> TrailSessionInfoV1 {
        self.session_info
    }

    /// Captured decoded telemetry samples in acquisition order.
    #[must_use]
    pub fn samples(&self) -> &[FobTrailLogSample] {
        &self.samples
    }
}

/// Opens one BLE session, reads `TrailSessionInfo`, and captures bounded `TrailTelemetry` frames.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or response decoding fails.
pub fn run_fob_trail_log_probe(
    target: LoopbackTarget,
    sample_count: usize,
    interval: Duration,
) -> Result<FobTrailLogReport, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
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

        let started = Instant::now();
        let mut samples = Vec::with_capacity(sample_count);
        for index in 0..sample_count {
            let response = transport
                .custom_app_data(
                    &encode_trail_telemetry_request(),
                    CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
                )
                .map_err(DeployError::Transport)?;
            let telemetry = TrailTelemetryV1::decode_response(&response).map_err(|error| {
                DeployError::Transport(PackageInstallError::Device(format!(
                    "invalid Trail Feel telemetry response: {error}"
                )))
            })?;
            samples.push(FobTrailLogSample::new(started.elapsed(), telemetry));
            if index + 1 != sample_count {
                std::thread::sleep(interval);
            }
        }

        Ok(FobTrailLogReport {
            firmware_version,
            session_info,
            samples,
        })
    })();
    transport.close();
    result
}
