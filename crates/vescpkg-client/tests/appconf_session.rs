//! Mock-protocol integration tests for `vescpkg_client::appconf` workflows.

use std::collections::BTreeMap;
use std::error::Error as _;
use std::io::{Read, Write};
use std::sync::mpsc;
use std::thread;
use std::time::Duration;

use vesc_protocol::appconf::COMM_GET_APPCONF_DEFAULT;
use vescpkg_client::appconf::{
    APPCONF_DOCUMENT_SCHEMA_VERSION, APPCONF_MAX_LEN, AppConfClientError, AppConfError,
    AppConfExportDocument, AppConfFieldValue, AppConfImage, AppConfNoWriteReason,
    AppConfProvenance, AppConfSchemaVersion, AppConfTransport, AppConfWriteOutcome,
    AppConfWritePolicy, export_appconf, patch_appconf_fields, read_appconf, read_appconf_default,
    verify_durable_persistence_after_reboot, write_appconf_image,
};
use vescpkg_client::{
    COMM_FW_VERSION, COMM_GET_APPCONF, COMM_SET_APPCONF, COMM_SET_APPCONF_NO_STORE,
    FirmwareVersionInfo, PacketDecoder, VescClientError, VescClientFailure, VescSession,
    encode_packet,
};

struct ChannelReader {
    rx: mpsc::Receiver<Vec<u8>>,
    pending: Vec<u8>,
    offset: usize,
    timeout: Duration,
}

impl ChannelReader {
    fn new(rx: mpsc::Receiver<Vec<u8>>, timeout: Duration) -> Self {
        Self {
            rx,
            pending: Vec::new(),
            offset: 0,
            timeout,
        }
    }
}

impl Read for ChannelReader {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        if self.offset < self.pending.len() {
            let count = buf.len().min(self.pending.len() - self.offset);
            buf[..count].copy_from_slice(&self.pending[self.offset..self.offset + count]);
            self.offset += count;
            if self.offset == self.pending.len() {
                self.pending.clear();
                self.offset = 0;
            }
            return Ok(count);
        }
        match self.rx.recv_timeout(self.timeout) {
            Ok(chunk) if chunk.is_empty() => Ok(0),
            Ok(chunk) => {
                let count = buf.len().min(chunk.len());
                buf[..count].copy_from_slice(&chunk[..count]);
                if count < chunk.len() {
                    self.pending = chunk[count..].to_vec();
                    self.offset = 0;
                }
                Ok(count)
            }
            Err(mpsc::RecvTimeoutError::Timeout) => Err(std::io::Error::new(
                std::io::ErrorKind::TimedOut,
                "read timed out",
            )),
            Err(mpsc::RecvTimeoutError::Disconnected) => Ok(0),
        }
    }
}

struct ChannelWriter {
    tx: mpsc::Sender<Vec<u8>>,
}

impl Write for ChannelWriter {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.tx
            .send(buf.to_vec())
            .map_err(|_| std::io::Error::new(std::io::ErrorKind::BrokenPipe, "closed"))?;
        Ok(buf.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

fn build_fw_version_packet(major: i8, minor: i8, hw_name: &str, uuid: [u8; 12]) -> Vec<u8> {
    let mut payload = Vec::new();
    payload.push(COMM_FW_VERSION);
    payload.push(major.to_be_bytes()[0]);
    payload.push(minor.to_be_bytes()[0]);
    payload.extend_from_slice(hw_name.as_bytes());
    payload.push(0);
    payload.extend_from_slice(&uuid);
    payload.extend_from_slice(&[0_u8; 7]);
    payload
}

fn build_fw_version_info(
    major: i8,
    minor: i8,
    hw_name: &str,
    uuid: [u8; 12],
) -> FirmwareVersionInfo {
    let encoded = encode_packet(&build_fw_version_packet(major, minor, hw_name, uuid))
        .expect("encode COMM_FW_VERSION packet");
    let (tx_to_host, rx_from_dev) = mpsc::channel::<Vec<u8>>();
    let (tx_to_dev, rx_from_host) = mpsc::channel::<Vec<u8>>();

    let server = thread::spawn(move || {
        let mut decoder = PacketDecoder::default();
        while let Ok(bytes) = rx_from_host.recv() {
            if let Ok(packets) = decoder.push(&bytes) {
                for packet in packets {
                    if packet.first().copied() == Some(COMM_FW_VERSION) {
                        let _ = tx_to_host.send(encoded.clone());
                        return;
                    }
                }
            }
        }
    });

    let mut session = VescSession::from_stream(
        Box::new(ChannelReader::new(rx_from_dev, Duration::from_secs(2))),
        Box::new(ChannelWriter { tx: tx_to_dev }),
    );
    let info = session
        .firmware_version()
        .expect("decode FirmwareVersionInfo");
    let _ = session.disconnect();
    let _ = server.join();
    info
}

fn fill_image(schema: AppConfSchemaVersion, fill: u8) -> AppConfImage {
    let mut raw = [fill; APPCONF_MAX_LEN];
    raw[..4].copy_from_slice(&schema.signature().to_be_bytes());
    AppConfImage::parse(&raw[..schema.byte_len()]).expect("valid schema-prefixed image")
}

struct MockAppConfTransport {
    fw_info: FirmwareVersionInfo,
    live_ram: AppConfImage,
    durable_eeprom: AppConfImage,
    default_image: AppConfImage,
    persist_store_to_eeprom: bool,
    injected_write_error: Option<VescClientError>,
    injected_ack_override: Option<Vec<u8>>,
    clamp_controller_id: Option<u8>,
    write_count: usize,
    recorded_commands: Vec<u8>,
}

impl MockAppConfTransport {
    fn new(major: i8, minor: i8, schema: AppConfSchemaVersion, initial_fill: u8) -> Self {
        let initial = fill_image(schema, initial_fill);
        let default_image = fill_image(schema, 0x00);
        Self {
            fw_info: build_fw_version_info(
                major,
                minor,
                "MockThor",
                [
                    0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb,
                ],
            ),
            live_ram: initial,
            durable_eeprom: initial,
            default_image,
            persist_store_to_eeprom: true,
            injected_write_error: None,
            injected_ack_override: None,
            clamp_controller_id: None,
            write_count: 0,
            recorded_commands: Vec::new(),
        }
    }

    fn reboot(&mut self) {
        self.live_ram = self.durable_eeprom;
    }
}

impl AppConfTransport for MockAppConfTransport {
    fn firmware_version(&mut self) -> Result<FirmwareVersionInfo, VescClientError> {
        Ok(self.fw_info.clone())
    }

    fn exchange_appconf_command(
        &mut self,
        command: u8,
        payload: &[u8],
        _timeout: Duration,
    ) -> Result<Vec<u8>, VescClientError> {
        self.recorded_commands.push(command);
        match command {
            COMM_GET_APPCONF => {
                let mut reply = Vec::with_capacity(1 + self.live_ram.as_bytes().len());
                reply.push(COMM_GET_APPCONF);
                reply.extend_from_slice(self.live_ram.as_bytes());
                Ok(reply)
            }
            COMM_GET_APPCONF_DEFAULT => {
                let mut reply = Vec::with_capacity(1 + self.default_image.as_bytes().len());
                reply.push(COMM_GET_APPCONF_DEFAULT);
                reply.extend_from_slice(self.default_image.as_bytes());
                Ok(reply)
            }
            COMM_SET_APPCONF | COMM_SET_APPCONF_NO_STORE => {
                self.write_count += 1;
                if let Some(err) = self.injected_write_error.take() {
                    return Err(err);
                }
                let mut parsed = AppConfImage::parse(payload).map_err(|error| {
                    VescClientError::new(VescClientFailure::ProtocolDecode, error.to_string())
                })?;
                if let Some(clamped_id) = self.clamp_controller_id {
                    parsed.set_controller_id(clamped_id);
                }
                self.live_ram = parsed;
                if command == COMM_SET_APPCONF && self.persist_store_to_eeprom {
                    self.durable_eeprom = parsed;
                }
                if let Some(ack) = self.injected_ack_override.take() {
                    return Ok(ack);
                }
                Ok(vec![command])
            }
            other => Err(VescClientError::new(
                VescClientFailure::ProtocolDecode,
                format!("unexpected command {other}"),
            )),
        }
    }
}

#[test]
fn incompatible_schema_and_unsupported_firmware_reject_before_any_write() {
    let mut target_v7 = MockAppConfTransport::new(7, 0, AppConfSchemaVersion::V7_00, 0x11);
    let candidate_v6 = fill_image(AppConfSchemaVersion::V6_06, 0x22);

    let err = write_appconf_image(
        &mut target_v7,
        &candidate_v6,
        AppConfWritePolicy::StoreRequested {
            verify_live_readback: true,
        },
    )
    .expect_err("v6.06 candidate must be rejected on v7.00 target");

    match err {
        AppConfClientError::IncompatibleSchema { expected, actual } => {
            assert_eq!(expected, AppConfSchemaVersion::V7_00);
            assert_eq!(actual, AppConfSchemaVersion::V6_06);
        }
        other => panic!("expected IncompatibleSchema, got {other:?}"),
    }
    assert_eq!(target_v7.write_count, 0);

    let mut unsupported = MockAppConfTransport::new(6, 2, AppConfSchemaVersion::V6_06, 0x11);
    let fw_err = write_appconf_image(
        &mut unsupported,
        &candidate_v6,
        AppConfWritePolicy::StoreRequested {
            verify_live_readback: true,
        },
    )
    .expect_err("unsupported firmware 6.02 must be rejected");
    match fw_err {
        AppConfClientError::UnsupportedFirmware { major, minor } => {
            assert_eq!(major, 6);
            assert_eq!(minor, 2);
        }
        other => panic!("expected UnsupportedFirmware, got {other:?}"),
    }
    assert_eq!(unsupported.write_count, 0);

    let doc_v6 = AppConfExportDocument::from_image(&candidate_v6, AppConfProvenance::default())
        .expect("export v6 document");
    let doc_err = doc_v6
        .into_verified_image(AppConfSchemaVersion::V7_00)
        .expect_err("document schema mismatch must fail before write");
    match doc_err {
        AppConfClientError::IncompatibleSchema { expected, actual } => {
            assert_eq!(expected, AppConfSchemaVersion::V7_00);
            assert_eq!(actual, AppConfSchemaVersion::V6_06);
        }
        other => panic!("expected IncompatibleSchema, got {other:?}"),
    }

    let mut overrides = BTreeMap::new();
    overrides.insert("controller_id".to_owned(), AppConfFieldValue::U8(9));
    let patch_err = doc_v6
        .into_patched_image(AppConfSchemaVersion::V7_00, &overrides)
        .expect_err("patched document import must reject schema mismatch");
    match patch_err {
        AppConfClientError::IncompatibleSchema { expected, actual } => {
            assert_eq!(expected, AppConfSchemaVersion::V7_00);
            assert_eq!(actual, AppConfSchemaVersion::V6_06);
        }
        other => panic!("expected IncompatibleSchema, got {other:?}"),
    }
}

#[test]
fn untouched_bytes_preserved_verbatim_across_export_json_patch_import_and_write() {
    let mut mock = MockAppConfTransport::new(6, 6, AppConfSchemaVersion::V6_06, 0xA5);
    let original_bytes = mock.live_ram.as_bytes().to_vec();

    let exported = export_appconf(&mut mock, Some(12)).expect("export v6.06 appconf");
    assert_eq!(exported.schema_version, APPCONF_DOCUMENT_SCHEMA_VERSION);
    assert_eq!(exported.firmware_schema, AppConfSchemaVersion::V6_06);
    assert_eq!(exported.signature_hex, "0x7d217eb8");
    assert_eq!(exported.provenance.hw_name.as_deref(), Some("MockThor"));
    assert_eq!(
        exported.provenance.firmware_version.as_deref(),
        Some("6.06")
    );
    assert_eq!(exported.provenance.can_node, Some(12));
    assert_eq!(
        exported.provenance.controller_uuid.as_deref(),
        Some("00112233445566778899aabb")
    );

    let json = exported.to_json_pretty().expect("serialize export JSON");
    let reparsed = AppConfExportDocument::from_json_str(&json).expect("parse export JSON");
    assert_eq!(reparsed, exported);

    let mut overrides = BTreeMap::new();
    overrides.insert("controller_id".to_owned(), AppConfFieldValue::U8(42));
    overrides.insert("timeout_msec".to_owned(), AppConfFieldValue::U32(1500));
    overrides.insert(
        "app_ppm_conf.multi_esc".to_owned(),
        AppConfFieldValue::Bool(true),
    );
    overrides.insert(
        "timeout_brake_current".to_owned(),
        AppConfFieldValue::Float(12.5),
    );

    let patched = reparsed
        .into_patched_image(AppConfSchemaVersion::V6_06, &overrides)
        .expect("patch imported document");

    let report = write_appconf_image(
        &mut mock,
        &patched,
        AppConfWritePolicy::StoreRequested {
            verify_live_readback: true,
        },
    )
    .expect("write patched image");
    assert_eq!(mock.write_count, 1);
    assert_eq!(
        report.outcome,
        vescpkg_client::appconf::AppConfWriteOutcome::StoreRequested {
            live_readback_verified: true,
        }
    );
    assert!(!report.outcome.is_durably_verified());

    let written_bytes = mock.live_ram.as_bytes();
    assert_eq!(
        mock.live_ram.get_field("controller_id"),
        Ok(AppConfFieldValue::U8(42))
    );
    assert_eq!(
        mock.live_ram.get_field("timeout_msec"),
        Ok(AppConfFieldValue::U32(1500))
    );
    assert_eq!(
        mock.live_ram.get_field("app_ppm_conf.multi_esc"),
        Ok(AppConfFieldValue::Bool(true))
    );
    assert_eq!(
        mock.live_ram.get_field("timeout_brake_current"),
        Ok(AppConfFieldValue::Float(12.5))
    );

    // Every byte outside the patched field offsets must match the original 0xA5 fill verbatim:
    // controller_id (4..5), timeout_msec (5..9), timeout_brake_current (9..13), app_ppm_conf.multi_esc (74..75).
    for (idx, (&actual, &expected)) in written_bytes.iter().zip(original_bytes.iter()).enumerate() {
        let is_patched = (4..13).contains(&idx) || idx == 74;
        if !is_patched {
            assert_eq!(
                actual, expected,
                "untouched byte at offset {idx} mutated unexpectedly"
            );
        }
    }

    // Also verify invalid partial patch via patch_appconf_fields does not issue any write.
    let before_invalid_patch = mock.live_ram;
    let invalid_patch_err = patch_appconf_fields(
        &mut mock,
        [
            ("controller_id", AppConfFieldValue::U8(77)),
            ("app_to_use", AppConfFieldValue::Enum(250)),
        ],
        AppConfWritePolicy::StoreRequested {
            verify_live_readback: true,
        },
    )
    .expect_err("invalid enum value must fail atomically before write");
    match invalid_patch_err {
        AppConfClientError::Protocol(AppConfError::EnumOutOfRange { field, .. }) => {
            assert_eq!(field, "app_to_use");
        }
        other => panic!("expected EnumOutOfRange, got {other:?}"),
    }
    assert_eq!(mock.write_count, 1);
    assert_eq!(mock.live_ram, before_invalid_patch);
}

#[test]
fn export_document_json_validation_rejects_corrupted_metadata_and_payloads() {
    let img = fill_image(AppConfSchemaVersion::V7_00, 0x00);
    let doc = AppConfExportDocument::from_image(&img, AppConfProvenance::default())
        .expect("export v7 document");
    let json = doc.to_json_pretty().expect("serialize v7 JSON");

    let bad_version = json.replace("\"schema_version\": 1", "\"schema_version\": 2");
    assert!(AppConfExportDocument::from_json_str(&bad_version).is_err());

    let bad_schema = json.replace(
        "\"firmware_schema\": \"7.00\"",
        "\"firmware_schema\": \"6.02\"",
    );
    assert!(AppConfExportDocument::from_json_str(&bad_schema).is_err());

    let bad_sig = json.replace(
        "\"signature_hex\": \"0x8e195e93\"",
        "\"signature_hex\": \"0x7d217eb8\"",
    );
    assert!(AppConfExportDocument::from_json_str(&bad_sig).is_err());

    let short_raw = json.replace(&doc.raw_hex, &doc.raw_hex[..doc.raw_hex.len() - 4]);
    assert!(AppConfExportDocument::from_json_str(&short_raw).is_err());
}

#[test]
fn dry_run_and_already_matches_emit_zero_writes_and_return_no_write() {
    let mut mock = MockAppConfTransport::new(7, 0, AppConfSchemaVersion::V7_00, 0x33);

    let same_candidate = mock.live_ram;
    let same_report = write_appconf_image(
        &mut mock,
        &same_candidate,
        AppConfWritePolicy::StoreRequested {
            verify_live_readback: true,
        },
    )
    .expect("identical image skips write");
    assert_eq!(mock.write_count, 0);
    assert_eq!(same_report.changed_bytes, 0);
    assert_eq!(
        same_report.outcome,
        AppConfWriteOutcome::NoWrite {
            reason: AppConfNoWriteReason::AlreadyMatches,
        }
    );
    assert!(!same_report.outcome.is_durably_verified());

    let mut modified = same_candidate;
    modified.set_controller_id(88);
    let dry_report = write_appconf_image(&mut mock, &modified, AppConfWritePolicy::DryRun)
        .expect("dry run reports diff without writing");
    assert_eq!(mock.write_count, 0);
    assert_eq!(dry_report.changed_bytes, 1);
    assert_eq!(dry_report.applied_image, modified);
    assert_eq!(
        dry_report.outcome,
        AppConfWriteOutcome::NoWrite {
            reason: AppConfNoWriteReason::DryRun,
        }
    );
    assert!(!dry_report.outcome.is_durably_verified());
    assert_eq!(mock.live_ram, same_candidate);
}

#[test]
fn write_timeout_returns_write_outcome_unknown_and_bad_ack_returns_protocol_error() {
    let mut mock = MockAppConfTransport::new(6, 6, AppConfSchemaVersion::V6_06, 0x10);
    let mut candidate = mock.live_ram;
    candidate.set_controller_id(15);

    mock.injected_write_error = Some(VescClientError::new(
        VescClientFailure::ReplyTimeout,
        "timed out waiting for COMM_SET_APPCONF ACK",
    ));
    let timeout_err = write_appconf_image(
        &mut mock,
        &candidate,
        AppConfWritePolicy::StoreRequested {
            verify_live_readback: true,
        },
    )
    .expect_err("write timeout must report WriteOutcomeUnknown");

    match &timeout_err {
        AppConfClientError::WriteOutcomeUnknown { command, source } => {
            assert_eq!(*command, COMM_SET_APPCONF);
            assert_eq!(source.step(), VescClientFailure::ReplyTimeout);
        }
        other => panic!("expected WriteOutcomeUnknown, got {other:?}"),
    }
    assert!(timeout_err.source().is_some());

    mock.injected_ack_override = Some(vec![COMM_SET_APPCONF_NO_STORE]);
    let bad_ack_err = write_appconf_image(
        &mut mock,
        &candidate,
        AppConfWritePolicy::StoreRequested {
            verify_live_readback: false,
        },
    )
    .expect_err("wrong ACK command must fail with Protocol error");
    match bad_ack_err {
        AppConfClientError::Protocol(AppConfError::UnexpectedCommand { expected, actual }) => {
            assert_eq!(expected, COMM_SET_APPCONF);
            assert_eq!(actual, COMM_SET_APPCONF_NO_STORE);
        }
        other => panic!("expected UnexpectedCommand, got {other:?}"),
    }
}

#[test]
fn live_only_sends_149_verifies_readback_and_does_not_persist_across_reboot() {
    let mut mock = MockAppConfTransport::new(6, 6, AppConfSchemaVersion::V6_06, 0x00);
    let report = patch_appconf_fields(
        &mut mock,
        [("controller_id", AppConfFieldValue::U8(55))],
        AppConfWritePolicy::LiveOnly {
            verify_readback: true,
        },
    )
    .expect("live-only write succeeds");

    assert_eq!(
        report.outcome,
        AppConfWriteOutcome::LiveAccepted {
            live_readback_verified: true,
        }
    );
    assert!(!report.outcome.is_durably_verified());
    assert!(mock.recorded_commands.contains(&COMM_SET_APPCONF_NO_STORE));
    assert!(!mock.recorded_commands.contains(&COMM_SET_APPCONF));
    assert_eq!(mock.live_ram.controller_id(), 55);

    mock.reboot();
    assert_eq!(mock.live_ram.controller_id(), 0);
    let reboot_err = verify_durable_persistence_after_reboot(&mut mock, &report.applied_image)
        .expect_err("live-only update must fail post-reboot persistence verification");
    match reboot_err {
        AppConfClientError::Protocol(AppConfError::PostRebootMismatch) => {}
        other => panic!("expected PostRebootMismatch, got {other:?}"),
    }
}

#[test]
fn live_readback_mismatch_from_controller_clamping_is_rejected() {
    let mut mock = MockAppConfTransport::new(7, 0, AppConfSchemaVersion::V7_00, 0x00);
    mock.clamp_controller_id = Some(99);
    let mut candidate = mock.live_ram;
    candidate.set_controller_id(42);

    let err = write_appconf_image(
        &mut mock,
        &candidate,
        AppConfWritePolicy::StoreRequested {
            verify_live_readback: true,
        },
    )
    .expect_err("clamped byte in live readback must fail with LiveReadbackMismatch");

    match err {
        AppConfClientError::LiveReadbackMismatch {
            first_diff_offset,
            expected_byte,
            actual_byte,
        } => {
            assert_eq!(first_diff_offset, 4);
            assert_eq!(expected_byte, 42);
            assert_eq!(actual_byte, 99);
        }
        other => panic!("expected LiveReadbackMismatch, got {other:?}"),
    }
}

#[test]
fn store_requested_requires_independent_post_reboot_readback_for_durable_verified() {
    // Case 1: Controller accepts COMM_SET_APPCONF (16) and passes immediate readback,
    // but fails to commit to EEPROM across reboot -> post-reboot check MUST fail.
    let mut volatile_mock = MockAppConfTransport::new(6, 6, AppConfSchemaVersion::V6_06, 0x00);
    volatile_mock.persist_store_to_eeprom = false;

    let store_report = patch_appconf_fields(
        &mut volatile_mock,
        [("controller_id", AppConfFieldValue::U8(71))],
        AppConfWritePolicy::StoreRequested {
            verify_live_readback: true,
        },
    )
    .expect("command-16 ACK and live readback succeed");
    assert_eq!(
        store_report.outcome,
        AppConfWriteOutcome::StoreRequested {
            live_readback_verified: true,
        }
    );
    assert!(!store_report.outcome.is_durably_verified());
    assert!(volatile_mock.recorded_commands.contains(&COMM_SET_APPCONF));

    volatile_mock.reboot();
    let failed_proof =
        verify_durable_persistence_after_reboot(&mut volatile_mock, &store_report.applied_image)
            .expect_err("lost EEPROM commit must fail post-reboot verification");
    match failed_proof {
        AppConfClientError::Protocol(AppConfError::PostRebootMismatch) => {}
        other => panic!("expected PostRebootMismatch, got {other:?}"),
    }

    // Case 2: Controller durably commits to EEPROM -> post-reboot readback mints DurableVerified.
    let mut durable_mock = MockAppConfTransport::new(6, 6, AppConfSchemaVersion::V6_06, 0x00);
    let durable_report = patch_appconf_fields(
        &mut durable_mock,
        [("controller_id", AppConfFieldValue::U8(71))],
        AppConfWritePolicy::StoreRequested {
            verify_live_readback: true,
        },
    )
    .expect("store request succeeds");
    assert!(!durable_report.outcome.is_durably_verified());

    durable_mock.reboot();
    let verified =
        verify_durable_persistence_after_reboot(&mut durable_mock, &durable_report.applied_image)
            .expect("durable EEPROM commit passes post-reboot verification");
    assert!(verified.is_durably_verified());
    match verified {
        AppConfWriteOutcome::DurableVerified { proof } => {
            assert_eq!(proof.schema(), AppConfSchemaVersion::V6_06);
        }
        other => panic!("expected DurableVerified, got {other:?}"),
    }
}

#[test]
fn vesc_session_from_stream_implements_appconf_transport_end_to_end() {
    let fw_packet = build_fw_version_packet(7, 0, "StreamVesc", [0x44_u8; 12]);
    let default_image = fill_image(AppConfSchemaVersion::V7_00, 0x00);
    let initial_image = fill_image(AppConfSchemaVersion::V7_00, 0x01);

    let (tx_to_host, rx_from_dev) = mpsc::channel::<Vec<u8>>();
    let (tx_to_dev, rx_from_host) = mpsc::channel::<Vec<u8>>();

    let device_thread = thread::spawn(move || {
        let mut decoder = PacketDecoder::default();
        let mut ram = initial_image;
        let mut eeprom = initial_image;
        while let Ok(bytes) = rx_from_host.recv() {
            let packets = decoder.push(&bytes).expect("decode host wire packet");
            for packet in packets {
                let Some((&cmd, body)) = packet.split_first() else {
                    continue;
                };
                let reply = match cmd {
                    COMM_FW_VERSION => fw_packet.clone(),
                    COMM_GET_APPCONF => {
                        let mut frame = vec![COMM_GET_APPCONF];
                        frame.extend_from_slice(ram.as_bytes());
                        frame
                    }
                    COMM_GET_APPCONF_DEFAULT => {
                        let mut frame = vec![COMM_GET_APPCONF_DEFAULT];
                        frame.extend_from_slice(default_image.as_bytes());
                        frame
                    }
                    COMM_SET_APPCONF => {
                        let updated = AppConfImage::parse(body).expect("valid set payload");
                        ram = updated;
                        eeprom = updated;
                        vec![COMM_SET_APPCONF]
                    }
                    COMM_SET_APPCONF_NO_STORE => {
                        ram = AppConfImage::parse(body).expect("valid no-store payload");
                        vec![COMM_SET_APPCONF_NO_STORE]
                    }
                    0xFE => {
                        // Test-only simulated reboot command.
                        ram = eeprom;
                        vec![0xFE]
                    }
                    other => panic!("unexpected command {other}"),
                };
                let _ = tx_to_host.send(encode_packet(&reply).expect("encode reply"));
            }
        }
    });

    let mut session = VescSession::from_stream(
        Box::new(ChannelReader::new(rx_from_dev, Duration::from_secs(2))),
        Box::new(ChannelWriter { tx: tx_to_dev }),
    );

    let defaults = read_appconf_default(&mut session, Some(AppConfSchemaVersion::V7_00))
        .expect("read default v7.00 appconf");
    assert_eq!(defaults, fill_image(AppConfSchemaVersion::V7_00, 0x00));

    let current = read_appconf(&mut session, Some(AppConfSchemaVersion::V7_00))
        .expect("read active v7.00 appconf");
    assert_eq!(current, fill_image(AppConfSchemaVersion::V7_00, 0x01));

    let report = patch_appconf_fields(
        &mut session,
        [("controller_id", AppConfFieldValue::U8(93))],
        AppConfWritePolicy::StoreRequested {
            verify_live_readback: true,
        },
    )
    .expect("patch via VescSession");
    assert!(!report.outcome.is_durably_verified());

    let reboot_ack = session
        .exchange_appconf_command(0xFE, &[], Duration::from_secs(2))
        .expect("simulate reboot");
    assert_eq!(reboot_ack, vec![0xFE]);

    let verified = verify_durable_persistence_after_reboot(&mut session, &report.applied_image)
        .expect("post-reboot verification via VescSession");
    assert!(verified.is_durably_verified());

    session.disconnect().expect("close session");
    device_thread.join().expect("join device thread");
}
