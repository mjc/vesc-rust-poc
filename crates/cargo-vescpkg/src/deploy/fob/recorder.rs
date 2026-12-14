use float_out_boy_protocol::trail::FLOAT_OUT_BOY_PACKAGE_ID;
use float_out_boy_protocol::trail_telemetry::{
    ContactFlags, DATA_RECORDER_DATA_COMMAND, DATA_RECORDER_REQUEST_COMMAND, DataRecorderProfile,
    TRAIL_CONTACT_SAMPLE_BYTES, TRAIL_TUNING_SAMPLE_BYTES, TrailContactHeaderV1,
    TrailContactSampleV1, TrailSessionInfoV1, TrailTuningHeaderV1, TrailTuningSampleV1,
    decode_data_recorder_profile_ack, encode_data_recorder_select_profile,
    encode_trail_contact_trigger_payload, encode_trail_session_info_request,
};
use vesc_protocol::BeReader;
use vesc_protocol::app_data::parse_app_data_header;

use super::super::{DeployError, probes::CUSTOM_APP_DATA_RESPONSE_TIMEOUT};
use super::session::read_trail_session_preflight;
use crate::loopback::LoopbackTarget;
use crate::package_install::PackageInstallError;
use crate::package_transport::{BtlePackageInstallTransport, FirmwareVersion};

const FLOAT_OUT_BOY_INFO_V2_REQUEST: [u8; 4] = [FLOAT_OUT_BOY_PACKAGE_ID, 0, 2, 0];
const FLOAT_OUT_BOY_INFO_V2_CAPABILITIES_OFFSET: usize = 55;
const FLOAT_OUT_BOY_INFO_V2_MIN_BYTES: usize = 60;
const FLOAT_OUT_BOY_DATA_RECORDER_CAPABILITY_BIT: u32 = 1_u32 << 31;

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
    action: TrailDumpAction,
) -> Result<FobTrailDumpReport, DeployError> {
    let arm_options = match action {
        TrailDumpAction::Arm { decimation, start } => Some((decimation, start)),
        TrailDumpAction::Download => None,
    };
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

        if let Some((decimation, start)) = arm_options {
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

/// TrailTuning CCM recorder operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrailDumpAction {
    /// Select the TrailTuning profile and optionally start recording.
    Arm {
        /// Optional sample decimation divisor when arming the TrailTuning recorder.
        decimation: Option<std::num::NonZeroU8>,
        /// Start recording immediately after arming.
        start: bool,
    },
    /// Download retained TrailTuning samples.
    Download,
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

#[cfg(test)]
mod tests {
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
}
