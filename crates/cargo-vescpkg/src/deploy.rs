//! Install a package and run BLE loopback on the same open session.

use std::fmt::Write as _;
use std::time::{Duration, Instant};

use tokio::runtime::Runtime;
use vesc_protocol::WireCommand;
use vesc_protocol::ble_loopback::LoopbackPacket;
use vesc_protocol::control_loop::{
    CommandError as ControlLoopCommandError, ControlLoopStatus, encode_setpoint_command,
    encode_status_command,
};
use vesc_protocol::trail::{
    FLOAT_OUT_BOY_PACKAGE_ID, TrailConfigAckStatus, TrailConfigV1,
    decode_get_trail_config_response, decode_set_trail_config_response,
    encode_get_trail_config_request, encode_set_trail_config_request,
};
use vesc_protocol::trail_telemetry::{
    DATA_RECORDER_DATA_COMMAND, DATA_RECORDER_REQUEST_COMMAND, DataRecorderProfile,
    TRAIL_TUNING_SAMPLE_BYTES, TrailSessionInfoV1, TrailTelemetryV1, TrailTuningHeaderV1,
    TrailTuningSampleV1, decode_data_recorder_profile_ack, encode_data_recorder_select_profile,
    encode_trail_session_info_request, encode_trail_telemetry_request,
};

use crate::loopback::{LoopbackReport, LoopbackTarget, LoopbackTransportError};
use crate::package_install::PackageInstallError;
use crate::package_transport::{
    BtlePackageInstallTransport, FirmwareImuSettings, FirmwareSetupValues, FirmwareVersion,
    LispStats, VescSession,
};
use crate::vesc_uart::encode_packet;

const COMM_CUSTOM_APP_DATA: u8 = 36;
const CUSTOM_CONFIG_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const LOOPBACK_RESPONSE_TIMEOUT: Duration = Duration::from_secs(8);
const CUSTOM_APP_DATA_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const FLOAT_OUT_BOY_REALTIME_REQUEST: [u8; 2] = [101, 31];
const LISP_STATS_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const FIRMWARE_IMU_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const FIRMWARE_VALUES_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const CONTROL_LOOP_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const CONTROL_LOOP_SETPOINT: i16 = 100;
const CONTROL_LOOP_STATUS_SAMPLES: usize = 4;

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
    progress("BLE session open".to_owned());
    let result = transport
        .with_loopback_session(|runtime, session| {
            run_loopback_on_session(runtime, session, target, &mut progress)
        })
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

/// Opens one BLE session and captures bounded Float Out Boy realtime responses.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or a response fails.
pub fn run_fob_log_probe(
    target: LoopbackTarget,
    sample_count: usize,
    interval: Duration,
) -> Result<FobLogReport, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
        let firmware_version = transport
            .firmware_version()
            .map_err(DeployError::Transport)?;
        let started = Instant::now();
        let mut samples = Vec::with_capacity(sample_count);
        for index in 0..sample_count {
            let response = transport
                .custom_app_data(
                    &FLOAT_OUT_BOY_REALTIME_REQUEST,
                    CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
                )
                .map_err(DeployError::Transport)?;
            validate_fob_realtime_response(&response)?;
            samples.push(FobLogSample {
                elapsed: started.elapsed(),
                response,
            });
            if index + 1 != sample_count {
                std::thread::sleep(interval);
            }
        }
        Ok(FobLogReport {
            firmware_version,
            samples,
        })
    })();
    transport.close();
    result
}

fn validate_fob_realtime_response(response: &[u8]) -> Result<(), DeployError> {
    response
        .starts_with(&FLOAT_OUT_BOY_REALTIME_REQUEST)
        .then_some(())
        .ok_or_else(|| {
            DeployError::Transport(PackageInstallError::Device(
                "unexpected Float Out Boy realtime response".to_owned(),
            ))
        })
}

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
                "invalid Trail Feel session info response: {error:?}"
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
                    "invalid Trail Feel telemetry response: {error:?}"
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

/// Decoded Trail Feel configuration response plus preflight firmware identity.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FobTrailConfigProbeReport {
    firmware_version: FirmwareVersion,
    ack_status: Option<TrailConfigAckStatus>,
    config: TrailConfigV1,
}

impl FobTrailConfigProbeReport {
    /// Return the firmware version captured before the request.
    #[must_use]
    pub const fn firmware_version(&self) -> FirmwareVersion {
        self.firmware_version
    }

    /// Return the `SetTrailConfig` acknowledgement status when an update was sent.
    #[must_use]
    pub const fn ack_status(&self) -> Option<TrailConfigAckStatus> {
        self.ack_status
    }

    /// Return the active device `TrailConfigV1`.
    #[must_use]
    pub const fn config(&self) -> TrailConfigV1 {
        self.config
    }
}

/// Downloaded `TrailTuning` CCM RAM recorder session and decoded samples.
#[derive(Debug, Clone, PartialEq)]
pub struct FobTrailDumpReport {
    firmware_version: FirmwareVersion,
    session_info: TrailSessionInfoV1,
    header: TrailTuningHeaderV1,
    samples: Vec<TrailTuningSampleV1>,
}

impl FobTrailDumpReport {
    /// Construct a report from decoded session metadata, recorder header, and samples.
    #[must_use]
    pub fn new(
        firmware_version: FirmwareVersion,
        session_info: TrailSessionInfoV1,
        header: TrailTuningHeaderV1,
        samples: Vec<TrailTuningSampleV1>,
    ) -> Self {
        Self {
            firmware_version,
            session_info,
            header,
            samples,
        }
    }

    /// Firmware identity captured during preflight.
    #[must_use]
    pub const fn firmware_version(&self) -> FirmwareVersion {
        self.firmware_version
    }

    /// Active Trail Feel session metadata captured before downloading samples.
    #[must_use]
    pub const fn session_info(&self) -> TrailSessionInfoV1 {
        self.session_info
    }

    /// Active recorder header metadata (`sample_count`, `sample_rate_hz`, `decimation`).
    #[must_use]
    pub const fn header(&self) -> TrailTuningHeaderV1 {
        self.header
    }

    /// Decoded `TrailTuning` CCM recorder samples in chronological order.
    #[must_use]
    pub fn samples(&self) -> &[TrailTuningSampleV1] {
        &self.samples
    }
}

/// Decode one `[101, 43, offset_be_4, ...]` data-recorder page as `TrailTuningSampleV1` rows.
///
/// # Errors
///
/// Returns an error if packet framing, chunk alignment, or sample decoding fails.
pub fn decode_trail_tuning_data_page(
    response: &[u8],
) -> Result<(u32, Vec<TrailTuningSampleV1>), DeployError> {
    if response.len() < 6
        || response[0] != FLOAT_OUT_BOY_PACKAGE_ID
        || response[1] != DATA_RECORDER_DATA_COMMAND
    {
        return Err(DeployError::Transport(PackageInstallError::Device(
            format!("unexpected TrailTuning data page header: {response:02x?}"),
        )));
    }
    let offset = u32::from_be_bytes([response[2], response[3], response[4], response[5]]);
    let payload = &response[6..];
    if !payload.len().is_multiple_of(TRAIL_TUNING_SAMPLE_BYTES) {
        return Err(DeployError::Transport(PackageInstallError::Device(
            format!(
                "misaligned TrailTuning data page length: {} bytes",
                payload.len()
            ),
        )));
    }
    let mut decoded = Vec::with_capacity(payload.len() / TRAIL_TUNING_SAMPLE_BYTES);
    for chunk in payload.chunks_exact(TRAIL_TUNING_SAMPLE_BYTES) {
        let sample = TrailTuningSampleV1::decode(chunk).map_err(|error| {
            DeployError::Transport(PackageInstallError::Device(format!(
                "invalid TrailTuning sample: {error:?}"
            )))
        })?;
        decoded.push(sample);
    }
    Ok((offset, decoded))
}

/// Arms `TrailTuning` CCM capture and/or downloads recorded samples over BLE.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, protocol framing, or sample decoding fails.
pub fn run_fob_trail_dump_probe(
    target: LoopbackTarget,
    arm_only: bool,
    decimation: Option<u8>,
    start: bool,
) -> Result<FobTrailDumpReport, DeployError> {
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
                "invalid TrailSessionInfo response: {error:?}"
            )))
        })?;

        if arm_only {
            let ack_raw = transport
                .custom_app_data(
                    &encode_data_recorder_select_profile(DataRecorderProfile::TrailTuning),
                    CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
                )
                .map_err(DeployError::Transport)?;
            let profile = decode_data_recorder_profile_ack(&ack_raw).map_err(|error| {
                DeployError::Transport(PackageInstallError::Device(format!(
                    "device rejected TrailTuning recorder profile: {error:?}"
                )))
            })?;
            if profile != DataRecorderProfile::TrailTuning {
                return Err(DeployError::Transport(PackageInstallError::Device(
                    "device did not activate TrailTuning recorder profile".to_owned(),
                )));
            }
            if let Some(div) = decimation {
                let _ = transport
                    .custom_app_data(
                        &[
                            FLOAT_OUT_BOY_PACKAGE_ID,
                            DATA_RECORDER_REQUEST_COMMAND,
                            1,
                            4,
                            div.max(1),
                        ],
                        CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
                    )
                    .map_err(DeployError::Transport)?;
            }
            if start {
                let _ = transport
                    .custom_app_data(
                        &[
                            FLOAT_OUT_BOY_PACKAGE_ID,
                            DATA_RECORDER_REQUEST_COMMAND,
                            1,
                            1,
                            1,
                        ],
                        CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
                    )
                    .map_err(DeployError::Transport)?;
            }
            return Ok(FobTrailDumpReport::new(
                firmware_version,
                session_info,
                TrailTuningHeaderV1 {
                    sample_count: 0,
                    schema_version: 1,
                    sample_size: u8::try_from(TRAIL_TUNING_SAMPLE_BYTES).unwrap_or(31),
                    sample_rate_hz: 620,
                    decimation: decimation.unwrap_or(1),
                },
                Vec::new(),
            ));
        }

        let header_raw = transport
            .custom_app_data(
                &[
                    FLOAT_OUT_BOY_PACKAGE_ID,
                    DATA_RECORDER_REQUEST_COMMAND,
                    2,
                    1,
                ],
                CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
            )
            .map_err(DeployError::Transport)?;
        let header = TrailTuningHeaderV1::decode_response(&header_raw).map_err(|error| {
            DeployError::Transport(PackageInstallError::Device(format!(
                "invalid TrailTuning recorder header (arm with `fob-trail-dump --arm` first?): {error:?}"
            )))
        })?;
        let target_count = usize::try_from(header.sample_count).unwrap_or(usize::MAX);
        let mut samples = Vec::with_capacity(target_count);
        let mut offset = 0_u32;
        while samples.len() < target_count {
            let offset_bytes = offset.to_be_bytes();
            let page_raw = transport
                .custom_app_data(
                    &[
                        FLOAT_OUT_BOY_PACKAGE_ID,
                        DATA_RECORDER_REQUEST_COMMAND,
                        2,
                        2,
                        offset_bytes[0],
                        offset_bytes[1],
                        offset_bytes[2],
                        offset_bytes[3],
                    ],
                    CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
                )
                .map_err(DeployError::Transport)?;
            let (page_offset, page_samples) = decode_trail_tuning_data_page(&page_raw)?;
            if page_offset != offset || page_samples.is_empty() {
                return Err(DeployError::Transport(PackageInstallError::Device(
                    format!(
                        "incomplete TrailTuning recorder transfer at offset {offset} (got offset {page_offset}, {} samples)",
                        page_samples.len()
                    ),
                )));
            }
            let page_len = u32::try_from(page_samples.len()).unwrap_or(u32::MAX);
            samples.extend(page_samples);
            offset = offset.saturating_add(page_len);
        }
        samples.truncate(target_count);
        Ok(FobTrailDumpReport::new(
            firmware_version,
            session_info,
            header,
            samples,
        ))
    })();
    transport.close();
    result
}

/// Opens one BLE session and restores the standard `Compact` CCM recorder profile,
/// clearing any retained `TrailTuning` capture.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or profile confirmation fails.
pub fn run_fob_trail_restore_compact(
    target: LoopbackTarget,
) -> Result<FirmwareVersion, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
        let firmware_version = transport
            .firmware_version()
            .map_err(DeployError::Transport)?;
        let ack_raw = transport
            .custom_app_data(
                &encode_data_recorder_select_profile(DataRecorderProfile::Compact),
                CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
            )
            .map_err(DeployError::Transport)?;
        let profile = decode_data_recorder_profile_ack(&ack_raw).map_err(|error| {
            DeployError::Transport(PackageInstallError::Device(format!(
                "device rejected Compact recorder profile: {error:?}"
            )))
        })?;
        if profile != DataRecorderProfile::Compact {
            return Err(DeployError::Transport(PackageInstallError::Device(
                "device did not restore Compact recorder profile".to_owned(),
            )));
        }
        Ok(firmware_version)
    })();
    transport.close();
    result
}

/// Opens one BLE session and reads the active Float Out Boy `TrailConfigV1`.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, transport, or decoding fails.
pub fn run_fob_trail_config_get(
    target: LoopbackTarget,
) -> Result<FobTrailConfigProbeReport, DeployError> {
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
                "invalid Trail Feel config response: {error:?}"
            )))
        })?;
        Ok(FobTrailConfigProbeReport {
            firmware_version,
            ack_status: None,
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
) -> Result<FobTrailConfigProbeReport, DeployError> {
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
                "invalid Trail Feel config response: {error:?}"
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
                    "invalid Trail Feel config ack response: {error:?}"
                )))
            })?;
        Ok(FobTrailConfigProbeReport {
            firmware_version,
            ack_status: Some(ack_status),
            config: active,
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

/// One host-timestamped Float Out Boy realtime response.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FobLogSample {
    elapsed: Duration,
    response: Vec<u8>,
}

impl FobLogSample {
    /// Return host elapsed time since the log session opened.
    #[must_use]
    pub const fn elapsed(&self) -> Duration {
        self.elapsed
    }

    /// Return the complete package response without discarding unknown fields.
    #[must_use]
    pub fn response(&self) -> &[u8] {
        &self.response
    }

    #[cfg(test)]
    pub(crate) const fn new_for_test(elapsed: Duration, response: Vec<u8>) -> Self {
        Self { elapsed, response }
    }
}

/// Bounded host-side Float Out Boy realtime capture.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FobLogReport {
    firmware_version: FirmwareVersion,
    samples: Vec<FobLogSample>,
}

impl FobLogReport {
    /// Return the firmware identity captured before logging.
    #[must_use]
    pub const fn firmware_version(&self) -> FirmwareVersion {
        self.firmware_version
    }

    /// Return every captured response in acquisition order.
    #[must_use]
    pub fn samples(&self) -> &[FobLogSample] {
        &self.samples
    }
}

/// Report produced by the no-actuation control-loop probe.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ControlLoopProbeReport {
    target: LoopbackTarget,
    statuses: Vec<ControlLoopStatus>,
    timing: ControlLoopTimingStats,
    elapsed: Duration,
}

impl ControlLoopProbeReport {
    /// Return the target used for the probe.
    #[must_use]
    pub const fn target(&self) -> &LoopbackTarget {
        &self.target
    }

    /// Return each status sample in wire order.
    #[must_use]
    pub fn statuses(&self) -> &[ControlLoopStatus] {
        &self.statuses
    }

    /// Return the observed firmware tick timing statistics.
    #[must_use]
    pub const fn timing(&self) -> ControlLoopTimingStats {
        self.timing
    }

    /// Return host-observed probe duration.
    #[must_use]
    pub const fn elapsed(&self) -> Duration {
        self.elapsed
    }
}

/// Host-observed timing statistics derived from successive firmware tick counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlLoopTimingStats {
    min_tick_period: Duration,
    max_tick_period: Duration,
}

impl ControlLoopTimingStats {
    /// Return the shortest observed duration per firmware tick.
    #[must_use]
    pub const fn min_tick_period(self) -> Duration {
        self.min_tick_period
    }

    /// Return the longest observed duration per firmware tick.
    #[must_use]
    pub const fn max_tick_period(self) -> Duration {
        self.max_tick_period
    }

    /// Return the observed period spread between the fastest and slowest samples.
    #[must_use]
    pub const fn jitter(self) -> Duration {
        self.max_tick_period.saturating_sub(self.min_tick_period)
    }
}

/// Errors returned by the no-actuation control-loop probe.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ControlLoopProbeError {
    /// BLE transport or firmware preflight failed.
    Transport(PackageInstallError),
    /// The package returned an unexpected ACK or status payload.
    InvalidResponse(ControlLoopCommandError),
    /// The package returned a valid status but its loop did not advance.
    TickDidNotAdvance {
        /// Tick count from the first status sample.
        initial: u32,
        /// Tick count from the final status sample.
        final_tick: u32,
    },
    /// The package retained a setpoint but never changed its reported output.
    OutputDidNotChange {
        /// Output from the first status sample.
        initial: i16,
        /// Output from the final status sample.
        final_output: i16,
    },
    /// The status samples did not contain two advancing tick observations.
    TimingUnavailable,
    /// The package did not retain the requested setpoint.
    SetpointMismatch {
        /// Setpoint sent by the probe.
        expected: i16,
        /// Setpoint echoed by the package.
        observed: i16,
    },
}

impl std::fmt::Display for ControlLoopProbeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Transport(error) => write!(f, "control-loop transport failed: {error}"),
            Self::InvalidResponse(error) => write!(f, "invalid control-loop response: {error:?}"),
            Self::TickDidNotAdvance {
                initial,
                final_tick,
            } => {
                write!(
                    f,
                    "control-loop tick did not advance ({initial} -> {final_tick})"
                )
            }
            Self::OutputDidNotChange {
                initial,
                final_output,
            } => {
                write!(
                    f,
                    "control-loop output did not change ({initial} -> {final_output})"
                )
            }
            Self::TimingUnavailable => {
                f.write_str("control-loop timing was unavailable from status samples")
            }
            Self::SetpointMismatch { expected, observed } => {
                write!(
                    f,
                    "control-loop setpoint mismatch ({expected} != {observed})"
                )
            }
        }
    }
}

impl std::error::Error for ControlLoopProbeError {}

/// Opens BLE and probes the installed no-actuation control-loop package.
///
/// # Errors
///
/// Returns an error when BLE cannot be opened or the control-loop package returns an invalid result.
pub fn run_control_loop_probe(
    target: LoopbackTarget,
    mut progress: impl FnMut(String),
) -> Result<ControlLoopProbeReport, ControlLoopProbeError> {
    let transport = BtlePackageInstallTransport::new().map_err(ControlLoopProbeError::Transport)?;
    transport
        .open_without_preflight(target.clone())
        .map_err(ControlLoopProbeError::Transport)?;
    progress("BLE session open".to_owned());
    let result = transport.with_runtime_session(
        || {
            ControlLoopProbeError::Transport(PackageInstallError::Device(
                "BLE transport has not been opened".to_owned(),
            ))
        },
        |runtime, session| run_control_loop_on_session(runtime, session, target, &mut progress),
    );
    transport.close();
    result
}

fn run_control_loop_on_session(
    runtime: &Runtime,
    session: &mut VescSession,
    target: LoopbackTarget,
    progress: &mut impl FnMut(String),
) -> Result<ControlLoopProbeReport, ControlLoopProbeError> {
    progress("step fw-version-preflight: starting".to_owned());
    session
        .confirm_fw_version(runtime)
        .map_err(ControlLoopProbeError::Transport)?;
    progress("step fw-version-preflight: received COMM_FW_VERSION ok".to_owned());

    let started = Instant::now();
    let ack = send_control_loop_packet(
        runtime,
        session,
        &encode_setpoint_command(CONTROL_LOOP_SETPOINT),
    )?;
    if ack.as_slice() != [1, 0] {
        return Err(ControlLoopProbeError::InvalidResponse(
            ControlLoopCommandError::UnexpectedResponse,
        ));
    }
    progress(format!("step setpoint: accepted {CONTROL_LOOP_SETPOINT}"));

    let mut statuses = Vec::with_capacity(CONTROL_LOOP_STATUS_SAMPLES);
    let mut sampled_at = Vec::with_capacity(CONTROL_LOOP_STATUS_SAMPLES);
    for sample_index in 0..CONTROL_LOOP_STATUS_SAMPLES {
        if sample_index != 0 {
            std::thread::sleep(Duration::from_millis(100));
        }
        let response = send_control_loop_packet(runtime, session, &encode_status_command())?;
        let status =
            ControlLoopStatus::decode(&response).map_err(ControlLoopProbeError::InvalidResponse)?;
        progress(format!(
            "step status-{sample_index}: ticks={} output={}",
            status.tick_count(),
            status.output()
        ));
        statuses.push(status);
        sampled_at.push(Instant::now());
    }

    validate_control_loop_statuses(&statuses)?;
    let timing = derive_control_loop_timing(&statuses, &sampled_at)
        .ok_or(ControlLoopProbeError::TimingUnavailable)?;

    Ok(ControlLoopProbeReport {
        target,
        statuses,
        timing,
        elapsed: started.elapsed(),
    })
}

fn validate_control_loop_statuses(
    statuses: &[ControlLoopStatus],
) -> Result<(), ControlLoopProbeError> {
    let (initial, final_status) = statuses
        .first()
        .copied()
        .zip(statuses.last().copied())
        .ok_or(ControlLoopProbeError::InvalidResponse(
            ControlLoopCommandError::InvalidLength,
        ))?;
    if final_status.setpoint() != CONTROL_LOOP_SETPOINT {
        return Err(ControlLoopProbeError::SetpointMismatch {
            expected: CONTROL_LOOP_SETPOINT,
            observed: final_status.setpoint(),
        });
    }
    if final_status.tick_count() <= initial.tick_count() {
        return Err(ControlLoopProbeError::TickDidNotAdvance {
            initial: initial.tick_count(),
            final_tick: final_status.tick_count(),
        });
    }
    if statuses
        .iter()
        .skip(1)
        .all(|status| status.output() == initial.output())
    {
        return Err(ControlLoopProbeError::OutputDidNotChange {
            initial: initial.output(),
            final_output: final_status.output(),
        });
    }
    Ok(())
}

fn derive_control_loop_timing(
    statuses: &[ControlLoopStatus],
    sampled_at: &[Instant],
) -> Option<ControlLoopTimingStats> {
    if statuses.len() != sampled_at.len() || statuses.len() < 2 {
        return None;
    }
    let mut periods = statuses.windows(2).zip(sampled_at.windows(2)).filter_map(
        |(status_window, time_window)| {
            let ticks = status_window[1]
                .tick_count()
                .checked_sub(status_window[0].tick_count())?;
            (ticks > 0).then(|| time_window[1].duration_since(time_window[0]) / ticks)
        },
    );
    let first = periods.next()?;
    let (min_tick_period, max_tick_period) = periods.fold((first, first), |(min, max), period| {
        (min.min(period), max.max(period))
    });
    Some(ControlLoopTimingStats {
        min_tick_period,
        max_tick_period,
    })
}

fn send_control_loop_packet(
    runtime: &Runtime,
    session: &mut VescSession,
    payload: &[u8],
) -> Result<Vec<u8>, ControlLoopProbeError> {
    session.clear_packet_state();
    let wire = build_custom_app_data_packet(payload);
    session
        .send_packet_bytes(runtime, &wire)
        .map_err(ControlLoopProbeError::Transport)?;
    session
        .receive_custom_app_data(CONTROL_LOOP_RESPONSE_TIMEOUT)
        .map_err(ControlLoopProbeError::Transport)
}

fn run_loopback_on_session(
    runtime: &Runtime,
    session: &mut VescSession,
    target: LoopbackTarget,
    progress: &mut impl FnMut(String),
) -> Result<LoopbackReport, LoopbackTransportError> {
    progress("step fw-version-preflight: starting".to_owned());
    session
        .confirm_fw_version(runtime)
        .map_err(map_package_device_error)?;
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
            .send_packet_bytes(runtime, &wire)
            .map_err(map_package_device_error)?;

        let response = session
            .receive_custom_app_data(LOOPBACK_RESPONSE_TIMEOUT)
            .map_err(map_package_device_error)?;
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

fn map_package_device_error(error: PackageInstallError) -> LoopbackTransportError {
    match error {
        PackageInstallError::Device(reason) => LoopbackTransportError::Device(reason),
        other => LoopbackTransportError::Device(other.to_string()),
    }
}

/// Errors returned by the loopback probe.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DeployError {
    /// Installing or erasing the package over the transport failed.
    Transport(PackageInstallError),
    /// The post-deploy loopback smoke test failed.
    Loopback(LoopbackTransportError),
    /// The installed control-loop package probe failed.
    ControlLoop(ControlLoopProbeError),
}

impl std::fmt::Display for DeployError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Transport(error) => write!(f, "package install failed: {error}"),
            Self::Loopback(error) => write!(f, "loopback failed: {error}"),
            Self::ControlLoop(error) => write!(f, "control-loop probe failed: {error}"),
        }
    }
}

impl std::error::Error for DeployError {}

#[cfg(test)]
mod tests {
    use super::{
        ControlLoopProbeError, ControlLoopTimingStats, derive_control_loop_timing,
        validate_control_loop_statuses, validate_fob_realtime_response,
    };
    use std::time::{Duration, Instant};
    use vesc_protocol::control_loop::{ControlLoopStatus, STATUS_BYTES, STATUS_COMMAND};

    fn status(setpoint: i16, output: i16, tick_count: u32) -> ControlLoopStatus {
        let mut response = [0_u8; STATUS_BYTES];
        response[0] = STATUS_COMMAND;
        response[1..3].copy_from_slice(&setpoint.to_le_bytes());
        response[5..7].copy_from_slice(&output.to_le_bytes());
        response[7..11].copy_from_slice(&tick_count.to_le_bytes());
        ControlLoopStatus::decode(&response).expect("valid status")
    }

    #[test]
    fn probe_validation_requires_setpoint_tick_and_output_progress() {
        let statuses = [status(100, 100, 10), status(100, 50, 12)];
        assert_eq!(validate_control_loop_statuses(&statuses), Ok(()));
    }

    #[test]
    fn probe_validation_rejects_a_frozen_output() {
        let statuses = [status(100, 100, 10), status(100, 100, 12)];
        assert_eq!(
            validate_control_loop_statuses(&statuses),
            Err(ControlLoopProbeError::OutputDidNotChange {
                initial: 100,
                final_output: 100,
            })
        );
    }

    #[test]
    fn probe_timing_reports_period_and_jitter_from_tick_samples() {
        let statuses = [
            status(100, 100, 10),
            status(100, 50, 11),
            status(100, 0, 13),
        ];
        let start = Instant::now();
        let sampled_at = [
            start,
            start + Duration::from_millis(33),
            start + Duration::from_millis(165),
        ];
        assert_eq!(
            derive_control_loop_timing(&statuses, &sampled_at),
            Some(ControlLoopTimingStats {
                min_tick_period: Duration::from_millis(33),
                max_tick_period: Duration::from_millis(66),
            })
        );
    }

    #[test]
    fn fob_log_rejects_non_realtime_package_responses() {
        assert!(validate_fob_realtime_response(&[101, 31, 4, 0]).is_ok());
        assert!(validate_fob_realtime_response(&[101]).is_err());
        assert!(validate_fob_realtime_response(&[101, 0, 2]).is_err());
    }
}
