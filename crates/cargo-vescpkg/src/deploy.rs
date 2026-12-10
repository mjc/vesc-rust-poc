//! Install a package and run BLE loopback on the same open session.

use std::fmt::Write as _;
use std::time::{Duration, Instant};

use float_out_boy_protocol::trail::{
    FLOAT_OUT_BOY_PACKAGE_ID, TrailConfigAckStatus, TrailConfigV1,
    decode_get_trail_config_response, decode_set_trail_config_response,
    encode_get_trail_config_request, encode_set_trail_config_request,
};
use float_out_boy_protocol::trail_telemetry::{
    ContactFlags, DATA_RECORDER_DATA_COMMAND, DATA_RECORDER_REQUEST_COMMAND, DataRecorderProfile,
    TRAIL_CONTACT_SAMPLE_BYTES, TRAIL_TUNING_SAMPLE_BYTES, TrailContactHeaderV1,
    TrailContactSampleV1, TrailContactTelemetryV1, TrailSessionInfoV1, TrailTelemetryV1,
    TrailTuningHeaderV1, TrailTuningSampleV1, decode_data_recorder_profile_ack,
    encode_data_recorder_select_profile, encode_trail_contact_telemetry_request,
    encode_trail_contact_trigger_payload, encode_trail_session_info_request,
    encode_trail_telemetry_request,
};
use vesc_protocol::app_data::parse_app_data_header;
use vesc_protocol::ble_loopback::LoopbackPacket;
use vesc_protocol::control_loop::{
    CommandError as ControlLoopCommandError, ControlLoopStatus, encode_setpoint_command,
    encode_status_command,
};
use vesc_protocol::{BeReader, WireCommand};

use crate::loopback::{LoopbackReport, LoopbackTarget, LoopbackTransportError};
use crate::package_install::{PackageInstallError, qml_uncompress};
use crate::package_transport::{
    BtlePackageInstallTransport, FirmwareImuSettings, FirmwareSetupValues, FirmwareVersion,
    LispStats, QmlAppMetadata, VescSession,
};
use crate::vesc_uart::encode_packet;

const COMM_CUSTOM_APP_DATA: u8 = 36;
const CUSTOM_CONFIG_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const LOOPBACK_RESPONSE_TIMEOUT: Duration = Duration::from_secs(8);
const CUSTOM_APP_DATA_RESPONSE_TIMEOUT: Duration = Duration::from_secs(2);
const FLOAT_OUT_BOY_REALTIME_REQUEST: [u8; 2] = [101, 31];
const FLOAT_OUT_BOY_INFO_V2_REQUEST: [u8; 4] = [FLOAT_OUT_BOY_PACKAGE_ID, 0, 2, 0];
const FLOAT_OUT_BOY_INFO_V2_CAPABILITIES_OFFSET: usize = 55;
const FLOAT_OUT_BOY_INFO_V2_MIN_BYTES: usize = 60;
const FLOAT_OUT_BOY_DATA_RECORDER_CAPABILITY_BIT: u32 = 1_u32 << 31;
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

/// One decoded command `48` contact telemetry sample with its host capture timestamp.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FobContactLogSample {
    elapsed: Duration,
    telemetry: TrailContactTelemetryV1,
}

impl FobContactLogSample {
    /// Construct one decoded contact telemetry sample entry.
    #[must_use]
    pub const fn new(elapsed: Duration, telemetry: TrailContactTelemetryV1) -> Self {
        Self { elapsed, telemetry }
    }

    /// Host elapsed time since the logging session opened.
    #[must_use]
    pub const fn elapsed(&self) -> Duration {
        self.elapsed
    }

    /// Decoded command `48` contact telemetry payload.
    #[must_use]
    pub const fn telemetry(&self) -> TrailContactTelemetryV1 {
        self.telemetry
    }
}

/// Complete command `48` contact telemetry logging capture with firmware and session metadata.
#[derive(Debug, Clone, PartialEq)]
pub struct FobContactLogReport {
    firmware_version: FirmwareVersion,
    session_info: TrailSessionInfoV1,
    samples: Vec<FobContactLogSample>,
}

impl FobContactLogReport {
    /// Construct a contact log report from decoded session metadata and samples.
    #[must_use]
    pub fn new(
        firmware_version: FirmwareVersion,
        session_info: TrailSessionInfoV1,
        samples: Vec<FobContactLogSample>,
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

    /// Active Trail Feel session metadata captured before polling samples.
    #[must_use]
    pub const fn session_info(&self) -> TrailSessionInfoV1 {
        self.session_info
    }

    /// Captured decoded command `48` contact telemetry frames in acquisition order.
    #[must_use]
    pub fn samples(&self) -> &[FobContactLogSample] {
        &self.samples
    }
}

fn decode_fob_data_recorder_capability(response: &[u8]) -> Result<bool, DeployError> {
    let payload = parse_app_data_header(response, FLOAT_OUT_BOY_PACKAGE_ID, 0).map_err(|_| {
        DeployError::Transport(PackageInstallError::Device(format!(
            "unexpected Float Out Boy info response header: {response:02x?}"
        )))
    })?;
    if payload.first().copied() != Some(2) || response.len() < FLOAT_OUT_BOY_INFO_V2_MIN_BYTES {
        return Err(DeployError::Transport(PackageInstallError::Device(
            format!(
                "unexpected Float Out Boy info v2 response length: {} bytes",
                response.len()
            ),
        )));
    }
    let capability_bytes: [u8; 4] = response
        .get(
            FLOAT_OUT_BOY_INFO_V2_CAPABILITIES_OFFSET
                ..FLOAT_OUT_BOY_INFO_V2_CAPABILITIES_OFFSET + 4,
        )
        .and_then(|slice| slice.try_into().ok())
        .ok_or_else(|| {
            DeployError::Transport(PackageInstallError::Device(
                "truncated Float Out Boy info v2 capabilities".to_owned(),
            ))
        })?;
    let capabilities = u32::from_be_bytes(capability_bytes);
    Ok((capabilities & FLOAT_OUT_BOY_DATA_RECORDER_CAPABILITY_BIT) != 0)
}

fn require_fob_data_recorder_capability(
    transport: &BtlePackageInstallTransport,
) -> Result<(), DeployError> {
    let info_raw = transport
        .custom_app_data(
            &FLOAT_OUT_BOY_INFO_V2_REQUEST,
            CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
        )
        .map_err(DeployError::Transport)?;
    if !decode_fob_data_recorder_capability(&info_raw)? {
        return Err(DeployError::Transport(PackageInstallError::Device(
            "controller firmware does not advertise CCM data recorder capability (Info v2 bit 31 is 0); Profile 2 `fob-contact-dump` requires CCM-enabled firmware (use `fob-contact-log` for live contact telemetry without CCM)".to_owned(),
        )));
    }
    Ok(())
}

fn read_trail_session_preflight(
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

/// Outcome metadata returned by [`run_fob_contact_log_stream`], including mid-stream interruption state.
#[derive(Debug, Clone, PartialEq)]
pub struct FobContactLogStreamOutcome {
    /// Firmware identity captured during preflight.
    pub firmware_version: FirmwareVersion,
    /// Active Trail Feel session metadata captured before polling samples.
    pub session_info: TrailSessionInfoV1,
    /// Number of decoded command `48` samples delivered to callbacks before completion or interruption.
    pub polls_captured: usize,
    /// Transport or decode failure that interrupted polling after at least one sample was delivered.
    pub interrupted_by: Option<DeployError>,
}

fn poll_fob_contact_telemetry(
    transport: &BtlePackageInstallTransport,
    request: &[u8; 2],
) -> Result<TrailContactTelemetryV1, DeployError> {
    let response = transport
        .custom_app_data(request, CUSTOM_APP_DATA_RESPONSE_TIMEOUT)
        .map_err(DeployError::Transport)?;
    TrailContactTelemetryV1::decode_response(&response).map_err(|error| {
        DeployError::Transport(PackageInstallError::Device(format!(
            "invalid TrailContactTelemetry response: {error}"
        )))
    })
}

fn format_first_cmd48_failure(error: DeployError) -> DeployError {
    DeployError::Transport(PackageInstallError::Device(format!(
        "installed Float Out Boy package responded to TrailSessionInfo (command 46) but did not respond to command 48 (TrailContactTelemetry); deploy updated Float Out Boy firmware with `cargo xtask deploy` ({error})"
    )))
}

fn run_fob_contact_log_stream_with(
    sample_count: usize,
    interval: Duration,
    mut read_preflight: impl FnMut() -> Result<(FirmwareVersion, TrailSessionInfoV1), DeployError>,
    mut poll_telemetry: impl FnMut() -> Result<TrailContactTelemetryV1, DeployError>,
    mut sleep_interval: impl FnMut(Duration),
    mut on_start: impl FnMut(
        FirmwareVersion,
        TrailSessionInfoV1,
        &FobContactLogSample,
    ) -> Result<(), DeployError>,
    mut on_sample: impl FnMut(&FobContactLogSample) -> Result<(), DeployError>,
) -> Result<FobContactLogStreamOutcome, DeployError> {
    let (firmware_version, session_info) = read_preflight()?;
    if sample_count == 0 {
        return Ok(FobContactLogStreamOutcome {
            firmware_version,
            session_info,
            polls_captured: 0,
            interrupted_by: None,
        });
    }

    let started = Instant::now();
    let first_telemetry = poll_telemetry().map_err(format_first_cmd48_failure)?;
    let first_sample = FobContactLogSample::new(started.elapsed(), first_telemetry);
    on_start(firmware_version, session_info, &first_sample)?;

    let mut polls_captured = 1_usize;
    let mut interrupted_by = None;
    for _ in 1..sample_count {
        sleep_interval(interval);
        match poll_telemetry() {
            Ok(telemetry) => {
                let sample = FobContactLogSample::new(started.elapsed(), telemetry);
                on_sample(&sample)?;
                polls_captured += 1;
            }
            Err(error) => {
                interrupted_by = Some(error);
                break;
            }
        }
    }

    Ok(FobContactLogStreamOutcome {
        firmware_version,
        session_info,
        polls_captured,
        interrupted_by,
    })
}

/// Opens one transport session, reads `TrailSessionInfo`, and streams command `48` contact telemetry frames.
///
/// Sample `0` is polled before `on_start` runs so a package that answers `TrailSessionInfo`
/// (command `46`) without responding to command `48` fails cleanly before any output CSV is
/// created. After at least one sample has been delivered, a transport or decode error on a
/// subsequent poll ends streaming cleanly and returns `interrupted_by: Some(error)` while
/// preserving earlier samples.
///
/// # Errors
///
/// Returns an error when transport open, firmware/`TrailSessionInfo` preflight, the first command
/// `48` poll, or a host callback fails.
pub fn run_fob_contact_log_stream(
    target: LoopbackTarget,
    sample_count: usize,
    interval: Duration,
    on_start: impl FnMut(
        FirmwareVersion,
        TrailSessionInfoV1,
        &FobContactLogSample,
    ) -> Result<(), DeployError>,
    on_sample: impl FnMut(&FobContactLogSample) -> Result<(), DeployError>,
) -> Result<FobContactLogStreamOutcome, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let request = encode_trail_contact_telemetry_request();
    let result = run_fob_contact_log_stream_with(
        sample_count,
        interval,
        || read_trail_session_preflight(&transport),
        || poll_fob_contact_telemetry(&transport, &request),
        std::thread::sleep,
        on_start,
        on_sample,
    );
    transport.close();
    result
}

/// Opens one transport session, reads `TrailSessionInfo`, and polls command `48` contact telemetry frames.
///
/// # Errors
///
/// Returns an error when transport open, firmware preflight, or response decoding fails.
pub fn run_fob_contact_log_probe(
    target: LoopbackTarget,
    sample_count: usize,
    interval: Duration,
) -> Result<FobContactLogReport, DeployError> {
    let samples = std::cell::RefCell::new(Vec::with_capacity(sample_count));
    let outcome = run_fob_contact_log_stream(
        target,
        sample_count,
        interval,
        |_fw, _info, first_sample| {
            samples.borrow_mut().push(*first_sample);
            Ok(())
        },
        |sample| {
            samples.borrow_mut().push(*sample);
            Ok(())
        },
    )?;
    if let Some(error) = outcome.interrupted_by {
        return Err(error);
    }
    Ok(FobContactLogReport {
        firmware_version: outcome.firmware_version,
        session_info: outcome.session_info,
        samples: samples.into_inner(),
    })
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
    let payload = parse_app_data_header(
        response,
        FLOAT_OUT_BOY_PACKAGE_ID,
        DATA_RECORDER_DATA_COMMAND,
    )
    .map_err(|_| {
        DeployError::Transport(PackageInstallError::Device(format!(
            "unexpected TrailTuning data page header: {response:02x?}"
        )))
    })?;
    let mut reader = BeReader::new(payload);
    let offset = reader.read_u32().map_err(|_| {
        DeployError::Transport(PackageInstallError::Device(format!(
            "unexpected TrailTuning data page header: {response:02x?}"
        )))
    })?;
    let payload = reader.rest();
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
                "invalid TrailTuning sample: {error}"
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
    decimation: Option<std::num::NonZeroU8>,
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
                "invalid TrailSessionInfo response: {error}"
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
                    "device rejected TrailTuning recorder profile: {error}"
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
                            div.get(),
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
                    decimation: decimation.unwrap_or(std::num::NonZeroU8::MIN),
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
                "invalid TrailTuning recorder header (arm with `fob-trail-dump --arm` first?): {error}"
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

/// Requested Profile `2` (`TrailContactInput`) CCM RAM recorder action.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContactDumpAction {
    /// Select Profile `2`, program the post-trigger mask/holdoff, and optionally start recording.
    Arm {
        /// Optional `ContactFlags` bitmask that triggers post-trigger stop holdoff (`None` clears trigger).
        trigger_mask: Option<ContactFlags>,
        /// Post-trigger holdoff delay in milliseconds before freezing the ring.
        holdoff_ms: u16,
        /// Start recording immediately after arming.
        start: bool,
    },
    /// Download retained `TrailContactHeaderV1` and 54-byte frames (optionally stopping first).
    Download {
        /// Send stop (`[1, 1, 0]`) before requesting header and sample pages.
        stop_first: bool,
    },
}

/// Downloaded Profile `2` (`TrailContactInput`) CCM RAM session, raw frames, and decoded samples.
#[derive(Debug, Clone, PartialEq)]
pub struct FobContactDumpReport {
    firmware_version: FirmwareVersion,
    session_info: TrailSessionInfoV1,
    header: TrailContactHeaderV1,
    raw_samples: Vec<u8>,
    samples: Vec<TrailContactSampleV1>,
}

impl FobContactDumpReport {
    /// Construct a report from decoded session metadata, Profile `2` header, raw sample bytes, and samples.
    #[must_use]
    pub fn new(
        firmware_version: FirmwareVersion,
        session_info: TrailSessionInfoV1,
        header: TrailContactHeaderV1,
        raw_samples: Vec<u8>,
        samples: Vec<TrailContactSampleV1>,
    ) -> Self {
        Self {
            firmware_version,
            session_info,
            header,
            raw_samples,
            samples,
        }
    }

    /// Firmware identity captured during preflight.
    #[must_use]
    pub const fn firmware_version(&self) -> FirmwareVersion {
        self.firmware_version
    }

    /// Active Trail Feel session metadata captured during the dump.
    #[must_use]
    pub const fn session_info(&self) -> TrailSessionInfoV1 {
        self.session_info
    }

    /// Profile `2` recorder header (`33` bytes wire format).
    #[must_use]
    pub const fn header(&self) -> TrailContactHeaderV1 {
        self.header
    }

    /// Concatenated 54-byte little-endian CCM records in chronological order.
    #[must_use]
    pub fn raw_samples(&self) -> &[u8] {
        &self.raw_samples
    }

    /// Decoded `TrailContactSampleV1` records matching [`Self::raw_samples`].
    #[must_use]
    pub fn samples(&self) -> &[TrailContactSampleV1] {
        &self.samples
    }

    /// Encode the full `.ccm` binary stream (`33 B` header + `54 B * N` samples) consumed by `fob-contact-replay`.
    #[must_use]
    pub fn encode_ccm_bytes(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(
            TrailContactHeaderV1::RESPONSE_BYTES.saturating_add(self.raw_samples.len()),
        );
        out.extend_from_slice(&self.header.encode_response());
        out.extend_from_slice(&self.raw_samples);
        out
    }
}

/// Decode one `[101, 43, offset_be_4, ...]` data-recorder page as raw 54-byte frames and decoded `TrailContactSampleV1` rows.
///
/// # Errors
///
/// Returns an error if packet framing, 54-byte alignment, or sample decoding fails.
pub fn decode_trail_contact_data_page(
    response: &[u8],
) -> Result<(u32, Vec<u8>, Vec<TrailContactSampleV1>), DeployError> {
    let payload = parse_app_data_header(
        response,
        FLOAT_OUT_BOY_PACKAGE_ID,
        DATA_RECORDER_DATA_COMMAND,
    )
    .map_err(|_| {
        DeployError::Transport(PackageInstallError::Device(format!(
            "unexpected TrailContactInput data page header: {response:02x?}"
        )))
    })?;
    let mut reader = BeReader::new(payload);
    let offset = reader.read_u32().map_err(|_| {
        DeployError::Transport(PackageInstallError::Device(format!(
            "unexpected TrailContactInput data page header: {response:02x?}"
        )))
    })?;
    let payload = reader.rest();
    if !payload.len().is_multiple_of(TRAIL_CONTACT_SAMPLE_BYTES) {
        return Err(DeployError::Transport(PackageInstallError::Device(
            format!(
                "misaligned TrailContactInput data page length: {} bytes",
                payload.len()
            ),
        )));
    }
    let mut decoded = Vec::with_capacity(payload.len() / TRAIL_CONTACT_SAMPLE_BYTES);
    for chunk in payload.chunks_exact(TRAIL_CONTACT_SAMPLE_BYTES) {
        let sample = TrailContactSampleV1::decode(chunk).map_err(|error| {
            DeployError::Transport(PackageInstallError::Device(format!(
                "invalid TrailContactSampleV1 record: {error}"
            )))
        })?;
        decoded.push(sample);
    }
    Ok((offset, payload.to_vec(), decoded))
}

fn fetch_contact_recorder_header(
    transport: &BtlePackageInstallTransport,
    hint: &str,
) -> Result<TrailContactHeaderV1, DeployError> {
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
    TrailContactHeaderV1::decode_response(&header_raw).map_err(|error| {
        DeployError::Transport(PackageInstallError::Device(format!(
            "invalid TrailContactInput recorder header ({hint}): {error}"
        )))
    })
}

fn download_contact_recorder_pages(
    transport: &BtlePackageInstallTransport,
    target_count: usize,
) -> Result<(Vec<u8>, Vec<TrailContactSampleV1>), DeployError> {
    let mut raw_samples =
        Vec::with_capacity(target_count.saturating_mul(TRAIL_CONTACT_SAMPLE_BYTES));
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
            .map_err(|error| {
                DeployError::Transport(PackageInstallError::Device(format!(
                    "failed reading TrailContactInput page at offset {offset} (pass `--stop` or wait for trigger holdoff if recording is active): {error}"
                )))
            })?;
        let (page_offset, page_bytes, page_samples) = decode_trail_contact_data_page(&page_raw)?;
        if page_offset != offset || page_samples.is_empty() {
            return Err(DeployError::Transport(PackageInstallError::Device(
                format!(
                    "incomplete TrailContactInput transfer at offset {offset} (got offset {page_offset}, {} samples)",
                    page_samples.len()
                ),
            )));
        }
        let page_len = u32::try_from(page_samples.len()).unwrap_or(u32::MAX);
        raw_samples.extend_from_slice(&page_bytes);
        samples.extend(page_samples);
        offset = offset.saturating_add(page_len);
    }
    samples.truncate(target_count);
    raw_samples.truncate(target_count.saturating_mul(TRAIL_CONTACT_SAMPLE_BYTES));
    Ok((raw_samples, samples))
}

/// Arms Profile `2` (`TrailContactInput`) capture or downloads retained 54-byte CCM samples over USB/BLE.
///
/// # Errors
///
/// Returns an error when transport open, firmware preflight, protocol framing, or sample decoding fails.
pub fn run_fob_contact_dump_probe(
    target: LoopbackTarget,
    action: ContactDumpAction,
) -> Result<FobContactDumpReport, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
        let (firmware_version, session_info) = read_trail_session_preflight(&transport)?;
        require_fob_data_recorder_capability(&transport)?;
        match action {
            ContactDumpAction::Arm {
                trigger_mask,
                holdoff_ms,
                start,
            } => {
                let ack_raw = transport
                    .custom_app_data(
                        &encode_data_recorder_select_profile(
                            DataRecorderProfile::TrailContactInput,
                        ),
                        CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
                    )
                    .map_err(DeployError::Transport)?;
                let profile = decode_data_recorder_profile_ack(&ack_raw).map_err(|error| {
                    DeployError::Transport(PackageInstallError::Device(format!(
                        "device rejected TrailContactInput recorder profile: {error}"
                    )))
                })?;
                if profile != DataRecorderProfile::TrailContactInput {
                    return Err(DeployError::Transport(PackageInstallError::Device(
                        "device did not activate TrailContactInput recorder profile".to_owned(),
                    )));
                }
                let trigger_body = encode_trail_contact_trigger_payload(
                    trigger_mask.unwrap_or(ContactFlags::EMPTY),
                    trigger_mask.map_or(0, |_| holdoff_ms),
                );
                let mut trigger_cmd = Vec::with_capacity(2 + trigger_body.len());
                trigger_cmd.push(FLOAT_OUT_BOY_PACKAGE_ID);
                trigger_cmd.push(DATA_RECORDER_REQUEST_COMMAND);
                trigger_cmd.extend_from_slice(&trigger_body);
                let _ = transport
                    .custom_app_data(&trigger_cmd, CUSTOM_APP_DATA_RESPONSE_TIMEOUT)
                    .map_err(DeployError::Transport)?;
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
                let header = fetch_contact_recorder_header(&transport, "after arm")?;
                Ok(FobContactDumpReport::new(
                    firmware_version,
                    session_info,
                    header,
                    Vec::new(),
                    Vec::new(),
                ))
            }
            ContactDumpAction::Download { stop_first } => {
                if stop_first {
                    let _ = transport
                        .custom_app_data(
                            &[
                                FLOAT_OUT_BOY_PACKAGE_ID,
                                DATA_RECORDER_REQUEST_COMMAND,
                                1,
                                1,
                                0,
                            ],
                            CUSTOM_APP_DATA_RESPONSE_TIMEOUT,
                        )
                        .map_err(DeployError::Transport)?;
                }
                let header = fetch_contact_recorder_header(
                    &transport,
                    "arm with `fob-contact-dump --arm` first?",
                )?;
                let target_count = usize::try_from(header.sample_count).unwrap_or(usize::MAX);
                let (raw_samples, samples) =
                    download_contact_recorder_pages(&transport, target_count)?;
                Ok(FobContactDumpReport::new(
                    firmware_version,
                    session_info,
                    header,
                    raw_samples,
                    samples,
                ))
            }
        }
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
                "invalid Trail Feel config response: {error}"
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

/// Decoded payload state from `COMM_GET_QML_UI_APP`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum QmlAppPayload {
    /// Controller returned zero bytes of QML App UI.
    Empty,
    /// Controller QML bytes decompressed cleanly into UTF-8 source.
    Decoded {
        /// Decompressed UTF-8 QML source.
        source: String,
        /// `property string tabTitle` value extracted from `source`, if declared.
        tab_title: Option<String>,
    },
    /// Controller returned non-empty bytes that failed `qUncompress` or UTF-8 validation.
    DecompressFailed(PackageInstallError),
}

/// Result of reading back the controller's installed QML App UI over `COMM_GET_QML_UI_APP`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct QmlReadProbeReport {
    metadata: QmlAppMetadata,
    compressed: Vec<u8>,
    payload: QmlAppPayload,
}

impl QmlReadProbeReport {
    /// Return firmware QML and custom-config metadata from `COMM_FW_VERSION`.
    #[must_use]
    pub const fn metadata(&self) -> QmlAppMetadata {
        self.metadata
    }

    /// Return the raw `qCompress`-encoded QML bytes read from flash.
    #[must_use]
    pub fn compressed(&self) -> &[u8] {
        &self.compressed
    }

    /// Return the decoded QML payload outcome.
    #[must_use]
    pub const fn payload(&self) -> &QmlAppPayload {
        &self.payload
    }
}

fn is_qml_ident_byte(byte: u8) -> bool {
    byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'$'
}

fn decode_hex_digits(input: &str, count: usize) -> Option<(u32, usize)> {
    let hex = input.get(..count)?;
    if !hex.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return None;
    }
    u32::from_str_radix(hex, 16)
        .ok()
        .map(|value| (value, count))
}

fn decode_qml_escape(rest: &str) -> Option<(Option<char>, usize)> {
    let mut chars = rest.char_indices();
    let (_, escaped) = chars.next()?;
    let after_first = escaped.len_utf8();
    match escaped {
        '\r' => {
            let consumed = if rest[after_first..].starts_with('\n') {
                after_first + 1
            } else {
                after_first
            };
            Some((None, consumed))
        }
        '\n' => Some((None, after_first)),
        'n' => Some((Some('\n'), after_first)),
        'r' => Some((Some('\r'), after_first)),
        't' => Some((Some('\t'), after_first)),
        'b' => Some((Some('\x08'), after_first)),
        'f' => Some((Some('\x0c'), after_first)),
        'v' => Some((Some('\x0b'), after_first)),
        '0' => Some((Some('\0'), after_first)),
        'x' => {
            if let Some((value, len)) = decode_hex_digits(&rest[after_first..], 2)
                && let Some(ch) = u8::try_from(value).ok().map(char::from)
            {
                return Some((Some(ch), after_first + len));
            }
            Some((Some('x'), after_first))
        }
        'u' => {
            let tail = &rest[after_first..];
            if let Some(braced) = tail.strip_prefix('{') {
                let search_len = braced.len().min(7);
                if let Some(end) = braced.as_bytes()[..search_len]
                    .iter()
                    .position(|&byte| byte == b'}')
                    && (1..=6).contains(&end)
                    && let Some((value, _)) = decode_hex_digits(braced, end)
                    && let Some(ch) = char::from_u32(value)
                {
                    return Some((Some(ch), after_first + 1 + end + 1));
                }
            }
            if let Some((high, len)) = decode_hex_digits(tail, 4) {
                let consumed = after_first + len;
                if (0xD800..=0xDBFF).contains(&high)
                    && let Some(low_hex) = rest[consumed..].strip_prefix("\\u")
                    && let Some((low, low_len)) = decode_hex_digits(low_hex, 4)
                    && (0xDC00..=0xDFFF).contains(&low)
                {
                    let combined = 0x10000 + (((high - 0xD800) << 10) | (low - 0xDC00));
                    if let Some(ch) = char::from_u32(combined) {
                        return Some((Some(ch), consumed + 2 + low_len));
                    }
                }
                if let Some(ch) = char::from_u32(high) {
                    return Some((Some(ch), consumed));
                }
            }
            Some((Some('u'), after_first))
        }
        other => Some((Some(other), after_first)),
    }
}

fn parse_qml_string_literal(input: &str) -> Option<(String, usize)> {
    let quote = input.bytes().next()?;
    if quote != b'"' && quote != b'\'' {
        return None;
    }
    let mut result = String::new();
    let mut offset = 1;
    while offset < input.len() {
        let rest = &input[offset..];
        let ch = rest.chars().next()?;
        if ch == '\\' {
            let (decoded, consumed) = decode_qml_escape(&rest[1..])?;
            if let Some(decoded) = decoded {
                result.push(decoded);
            }
            offset += 1 + consumed;
        } else if ch == char::from(quote) {
            return Some((result, offset + ch.len_utf8()));
        } else {
            result.push(ch);
            offset += ch.len_utf8();
        }
    }
    None
}

#[derive(Default)]
struct JsRegexTracker<'a> {
    can_start_regex: bool,
    dot_run: u8,
    prev_ident: Option<&'a str>,
    paren_allows_regex: Vec<bool>,
}

impl<'a> JsRegexTracker<'a> {
    fn new() -> Self {
        Self {
            can_start_regex: true,
            dot_run: 0,
            prev_ident: None,
            paren_allows_regex: Vec::new(),
        }
    }

    fn after_literal(&mut self) {
        self.dot_run = 0;
        self.prev_ident = None;
        self.can_start_regex = false;
    }

    fn after_ident(&mut self, ident: &'a str) {
        if self.dot_run > 0 {
            self.dot_run = 0;
            self.prev_ident = None;
            self.can_start_regex = false;
            return;
        }
        self.prev_ident = Some(ident);
        self.can_start_regex = [
            "return", "throw", "typeof", "case", "in", "of", "else", "do",
        ]
        .contains(&ident);
    }

    fn after_punct(&mut self, punct: char) {
        if punct == '.' {
            self.dot_run += 1;
            if self.dot_run == 3 {
                self.dot_run = 0;
                self.can_start_regex = true;
            } else {
                self.can_start_regex = false;
            }
            self.prev_ident = None;
            return;
        }
        self.dot_run = 0;
        if punct == '(' {
            let is_ctrl = self
                .prev_ident
                .is_some_and(|id| ["if", "for", "while", "with"].contains(&id));
            self.paren_allows_regex.push(is_ctrl);
            self.can_start_regex = true;
        } else if punct == ')' {
            self.can_start_regex = self.paren_allows_regex.pop().unwrap_or(false);
        } else {
            self.can_start_regex = punct != ']';
        }
        self.prev_ident = None;
    }
}

fn skip_qml_template_literal(input: &str, depth: usize) -> Option<usize> {
    const MAX_TEMPLATE_NESTING: usize = 64;
    if !input.starts_with('`') || depth >= MAX_TEMPLATE_NESTING {
        return None;
    }
    let bytes = input.as_bytes();
    let mut offset = 1;
    while offset < input.len() {
        if bytes[offset..].starts_with(b"${") {
            offset += skip_qml_template_interpolation(&input[offset..], depth + 1)?;
            continue;
        }
        let ch = input[offset..].chars().next()?;
        offset += ch.len_utf8();
        if ch == '\\' {
            let escaped = input[offset..].chars().next()?;
            offset += escaped.len_utf8();
        } else if ch == '`' {
            return Some(offset);
        }
    }
    None
}

fn skip_qml_template_interpolation(input: &str, depth: usize) -> Option<usize> {
    if !input.starts_with("${") {
        return None;
    }
    let bytes = input.as_bytes();
    let mut offset = 2;
    let mut brace_depth = 1usize;
    let mut regex = JsRegexTracker::new();
    while offset < bytes.len() {
        if bytes[offset..].starts_with(b"//") {
            offset += 2;
            while offset < bytes.len() && bytes[offset] != b'\n' {
                offset += 1;
            }
            continue;
        }
        if bytes[offset..].starts_with(b"/*") {
            offset += 2;
            offset += input[offset..].find("*/")? + 2;
            continue;
        }
        if bytes[offset] == b'/'
            && regex.can_start_regex
            && let Some(consumed) = skip_qml_regex_literal(&input[offset..])
        {
            offset += consumed;
            regex.after_literal();
            continue;
        }
        if bytes[offset] == b'`' {
            offset += skip_qml_template_literal(&input[offset..], depth)?;
            regex.after_literal();
            continue;
        }
        if bytes[offset] == b'"' || bytes[offset] == b'\'' {
            if let Some((_, consumed)) = parse_qml_string_literal(&input[offset..]) {
                offset += consumed;
            } else {
                offset += 1;
            }
            regex.after_literal();
            continue;
        }
        if bytes[offset].is_ascii_whitespace() {
            offset += 1;
            continue;
        }
        if is_qml_ident_byte(bytes[offset]) {
            let start = offset;
            while offset < bytes.len() && is_qml_ident_byte(bytes[offset]) {
                offset += 1;
            }
            regex.after_ident(&input[start..offset]);
            continue;
        }
        let punct = input[offset..].chars().next()?;
        offset += punct.len_utf8();
        if punct == '{' {
            brace_depth += 1;
            regex.after_punct('{');
        } else if punct == '}' {
            brace_depth -= 1;
            if brace_depth == 0 {
                return Some(offset);
            }
            regex.after_punct('}');
        } else {
            regex.after_punct(punct);
        }
    }
    None
}

fn skip_qml_regex_literal(input: &str) -> Option<usize> {
    if !input.starts_with('/') {
        return None;
    }
    let mut offset = 1;
    let mut in_class = false;
    while offset < input.len() {
        let ch = input[offset..].chars().next()?;
        offset += ch.len_utf8();
        if ch == '\\' {
            let escaped = input[offset..].chars().next()?;
            if escaped == '\n' || escaped == '\r' {
                return None;
            }
            offset += escaped.len_utf8();
        } else if ch == '\n' || ch == '\r' {
            return None;
        } else if ch == '[' {
            in_class = true;
        } else if ch == ']' {
            in_class = false;
        } else if ch == '/' && !in_class {
            return Some(offset);
        }
    }
    None
}

/// Extract the QML `property string tabTitle: "..."` value if declared outside comments.
#[must_use]
pub fn extract_qml_tab_title(qml: &str) -> Option<String> {
    let bytes = qml.as_bytes();
    let mut index = 0;
    let mut prev_tokens: [Option<&str>; 2] = [None, None];
    let mut regex = JsRegexTracker::new();
    while index < bytes.len() {
        if bytes[index..].starts_with(b"//") {
            index += 2;
            while index < bytes.len() && bytes[index] != b'\n' {
                index += 1;
            }
            continue;
        }
        if bytes[index..].starts_with(b"/*") {
            index += 2;
            if let Some(end) = qml[index..].find("*/") {
                index += end + 2;
            } else {
                return None;
            }
            continue;
        }
        if bytes[index] == b'/'
            && regex.can_start_regex
            && let Some(consumed) = skip_qml_regex_literal(&qml[index..])
        {
            index += consumed;
            prev_tokens = [None, None];
            regex.after_literal();
            continue;
        }
        if bytes[index] == b'`' {
            if let Some(consumed) = skip_qml_template_literal(&qml[index..], 0) {
                index += consumed;
            } else {
                index += 1;
            }
            prev_tokens = [None, None];
            regex.after_literal();
            continue;
        }
        if bytes[index] == b'"' || bytes[index] == b'\'' {
            if let Some((_, consumed)) = parse_qml_string_literal(&qml[index..]) {
                index += consumed;
            } else {
                index += 1;
            }
            prev_tokens = [None, None];
            regex.after_literal();
            continue;
        }
        if bytes[index].is_ascii_whitespace() {
            index += 1;
            continue;
        }
        if is_qml_ident_byte(bytes[index]) {
            let start = index;
            while index < bytes.len() && is_qml_ident_byte(bytes[index]) {
                index += 1;
            }
            let ident = &qml[start..index];
            if ident == "tabTitle" && prev_tokens == [Some("property"), Some("string")] {
                let tail = qml[index..].trim_start();
                if let Some(after_colon) = tail.strip_prefix(':')
                    && let Some((value, _)) = parse_qml_string_literal(after_colon.trim_start())
                {
                    return Some(value);
                }
            }
            prev_tokens = [prev_tokens[1], Some(ident)];
            regex.after_ident(ident);
            continue;
        }
        let punct = qml[index..].chars().next()?;
        regex.after_punct(punct);
        prev_tokens = [None, None];
        index += punct.len_utf8();
    }
    None
}

/// Opens BLE, reads `COMM_FW_VERSION` QML metadata, and downloads `COMM_GET_QML_UI_APP`.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, or the `COMM_GET_QML_UI_APP` transfer fails.
pub fn run_qml_read_probe(target: LoopbackTarget) -> Result<QmlReadProbeReport, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
        let metadata = transport
            .qml_app_metadata()
            .map_err(DeployError::Transport)?;
        let compressed = transport.read_qml_app().map_err(DeployError::Transport)?;
        let payload = if compressed.is_empty() {
            QmlAppPayload::Empty
        } else {
            match qml_uncompress(&compressed) {
                Ok(source) => {
                    let tab_title = extract_qml_tab_title(&source);
                    QmlAppPayload::Decoded { source, tab_title }
                }
                Err(error) => QmlAppPayload::DecompressFailed(error),
            }
        };
        Ok(QmlReadProbeReport {
            metadata,
            compressed,
            payload,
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
    progress(if target.is_serial() {
        "USB serial session open".to_owned()
    } else {
        "BLE session open".to_owned()
    });
    let result = transport.with_runtime_session(
        || {
            ControlLoopProbeError::Transport(PackageInstallError::Device(
                "transport has not been opened".to_owned(),
            ))
        },
        |session| run_control_loop_on_session(session, target, &mut progress),
    );
    transport.close();
    result
}

fn run_control_loop_on_session(
    session: &mut VescSession,
    target: LoopbackTarget,
    progress: &mut impl FnMut(String),
) -> Result<ControlLoopProbeReport, ControlLoopProbeError> {
    progress("step fw-version-preflight: starting".to_owned());
    session
        .confirm_fw_version()
        .map_err(ControlLoopProbeError::Transport)?;
    progress("step fw-version-preflight: received COMM_FW_VERSION ok".to_owned());

    let started = Instant::now();
    let ack = send_control_loop_packet(session, &encode_setpoint_command(CONTROL_LOOP_SETPOINT))?;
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
        let response = send_control_loop_packet(session, &encode_status_command())?;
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
    session: &mut VescSession,
    payload: &[u8],
) -> Result<Vec<u8>, ControlLoopProbeError> {
    session.clear_packet_state();
    let wire = build_custom_app_data_packet(payload);
    session
        .send_packet_bytes(&wire)
        .map_err(ControlLoopProbeError::Transport)?;
    session
        .receive_custom_app_data(CONTROL_LOOP_RESPONSE_TIMEOUT)
        .map_err(ControlLoopProbeError::Transport)
}

fn run_loopback_on_session(
    session: &mut VescSession,
    target: LoopbackTarget,
    progress: &mut impl FnMut(String),
) -> Result<LoopbackReport, LoopbackTransportError> {
    progress("step fw-version-preflight: starting".to_owned());
    session
        .confirm_fw_version()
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
            .send_packet_bytes(&wire)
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
    use vesc_protocol::control_loop::ControlLoopStatus;

    fn status(setpoint: i16, output: i16, tick_count: u32) -> ControlLoopStatus {
        let response = ControlLoopStatus::new(setpoint, 0, output, tick_count).encode();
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
    fn fob_info_v2_decodes_data_recorder_capability_bit() {
        let mut with_ccm = [0_u8; 60];
        with_ccm[0] = 101;
        with_ccm[2] = 2;
        with_ccm[55..59].copy_from_slice(&(1_u32 << 31).to_be_bytes());
        assert!(super::decode_fob_data_recorder_capability(&with_ccm).expect("valid v2 with ccm"));

        let mut without_ccm = with_ccm;
        without_ccm[55..59].copy_from_slice(&0_u32.to_be_bytes());
        assert!(
            !super::decode_fob_data_recorder_capability(&without_ccm)
                .expect("valid v2 without ccm")
        );

        assert!(super::decode_fob_data_recorder_capability(&with_ccm[..10]).is_err());
    }

    #[test]
    fn fob_log_rejects_non_realtime_package_responses() {
        assert!(validate_fob_realtime_response(&[101, 31, 4, 0]).is_ok());
        assert!(validate_fob_realtime_response(&[101]).is_err());
        assert!(validate_fob_realtime_response(&[101, 0, 2]).is_err());
    }

    #[test]
    fn extract_qml_tab_title_decodes_unicode_and_hex_escapes() {
        assert_eq!(
            super::extract_qml_tab_title("Item { property string tabTitle: \"Caf\\u00e9\" }"),
            Some("Café".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title("Item { property string tabTitle: \"A\\x42\\u{1F600}\" }"),
            Some("AB😀".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title("Item { property string tabTitle: \"\\uD83D\\uDE00\" }"),
            Some("😀".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title(
                "Item { property string tabTitle: \"Float \\\nOut \\\r\nBoy\\v\\0\" }"
            ),
            Some("Float Out Boy\x0b\0".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title(
                "Item { var a = /[']/;\nproperty string tabTitle: \"Float Out Boy\"\nvar b = /[']/; }"
            ),
            Some("Float Out Boy".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title(
                "Item { property string ignored: \"multi\nproperty string tabTitle: \\\"Fake\\\"\"\nproperty string tpl: `a'b`\nproperty string tabTitle: \"Float\nOut Boy\" }"
            ),
            Some("Float\nOut Boy".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title(
                "Item { function f(v) { if (ready) /[']/.test(v); var n = `${`x'y` + 'z'}`; }\nproperty string tabTitle: \"Float Out Boy\"\nvar tail = /[']/; }"
            ),
            Some("Float Out Boy".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title(
                "Item { function g(s) { do /property string tabTitle: \"Fake\"/.test(s); while (false); }\nproperty string tabTitle: \"Float Out Boy\" }"
            ),
            Some("Float Out Boy".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title(
                "Item { function h(obj) { var a = obj.do / 2; var chars = [.../property string tabTitle: \"Fake\"/.source]; property string tabTitle: \"Float Out Boy\"; var b = `${obj.do / 2 + '\\'' / 1}` / 2; } }"
            ),
            Some("Float Out Boy".to_owned())
        );
        // Unclosed braced unicode escapes must scan in O(n) without searching to EOF.
        let unclosed = format!(
            "Item {{ property string spam: \"{}\"; property string tabTitle: \"OK\\u{{1F600}}\" }}",
            "\\u{".repeat(20_000)
        );
        assert_eq!(
            super::extract_qml_tab_title(&unclosed),
            Some("OK😀".to_owned())
        );
    }

    #[test]
    fn fob_contact_log_stream_checks_cmd48_before_start_and_preserves_mid_stream_samples() {
        use float_out_boy_protocol::trail::{TorqueConstant, TrailConfigV1, WheelRadius};
        use float_out_boy_protocol::trail_telemetry::{
            TrailContactTelemetryV1, TrailSessionInfoV1,
        };

        let fw = crate::package_transport::FirmwareVersion::new(7, 0);
        let info = TrailSessionInfoV1::from_resolved_config(
            &TrailConfigV1::DEFAULT,
            WheelRadius::DEFAULT,
            TorqueConstant::DEFAULT,
        );

        // 1. cmd 46 succeeds, sample 0 (cmd 48) fails -> error mentions cmd 48 and deploy; on_start never runs.
        let mut started_called = false;
        let preflight_err = super::run_fob_contact_log_stream_with(
            3,
            Duration::from_millis(100),
            || Ok((fw, info)),
            || {
                Err(super::DeployError::Transport(
                    crate::package_install::PackageInstallError::Device("timed out".to_owned()),
                ))
            },
            |_| {},
            |_fw, _info, _sample| {
                started_called = true;
                Ok(())
            },
            |_sample| Ok(()),
        )
        .expect_err("first cmd 48 failure should return preflight error");
        assert!(!started_called);
        let msg = preflight_err.to_string();
        assert!(msg.contains("command 48"), "unexpected error: {msg}");
        assert!(
            msg.contains("cargo xtask deploy"),
            "unexpected error: {msg}"
        );

        // 2. Sample 0 + 1 succeed, sample 2 fails -> returns Ok with interrupted_by and 2 captured samples.
        let mut poll_idx = 0_usize;
        let captured = std::cell::RefCell::new(Vec::new());
        let outcome = super::run_fob_contact_log_stream_with(
            4,
            Duration::from_millis(50),
            || Ok((fw, info)),
            || {
                let idx = poll_idx;
                poll_idx += 1;
                if idx < 2 {
                    Ok(TrailContactTelemetryV1 {
                        device_time_us: u64::try_from(idx).unwrap_or(0) * 100_000,
                        interval_sample_count: 50,
                        ..TrailContactTelemetryV1::DEFAULT
                    })
                } else {
                    Err(super::DeployError::Transport(
                        crate::package_install::PackageInstallError::Device(
                            "link dropped".to_owned(),
                        ),
                    ))
                }
            },
            |_| {},
            |got_fw, got_info, first| {
                assert_eq!(got_fw, fw);
                assert_eq!(got_info, info);
                captured.borrow_mut().push(*first);
                Ok(())
            },
            |sample| {
                captured.borrow_mut().push(*sample);
                Ok(())
            },
        )
        .expect("mid-stream failure should return partial outcome");
        assert_eq!(outcome.firmware_version, fw);
        assert_eq!(outcome.session_info, info);
        assert_eq!(outcome.polls_captured, 2);
        assert!(outcome.interrupted_by.is_some());
        assert_eq!(captured.borrow().len(), 2);

        // 3. Happy path delivers all samples and interrupted_by is None.
        let mut happy_idx = 0_usize;
        let happy_samples = std::cell::RefCell::new(Vec::new());
        let happy = super::run_fob_contact_log_stream_with(
            3,
            Duration::from_millis(10),
            || Ok((fw, info)),
            || {
                let idx = happy_idx;
                happy_idx += 1;
                Ok(TrailContactTelemetryV1 {
                    device_time_us: u64::try_from(idx).unwrap_or(0) * 10_000,
                    interval_sample_count: 5,
                    ..TrailContactTelemetryV1::DEFAULT
                })
            },
            |_| {},
            |_fw, _info, first| {
                happy_samples.borrow_mut().push(*first);
                Ok(())
            },
            |sample| {
                happy_samples.borrow_mut().push(*sample);
                Ok(())
            },
        )
        .expect("happy stream");
        assert_eq!(happy.polls_captured, 3);
        assert!(happy.interrupted_by.is_none());
        assert_eq!(happy_samples.borrow().len(), 3);
    }
}
