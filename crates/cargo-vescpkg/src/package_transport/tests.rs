use super::{
    APP_CONFIG_IMU_AHRS_OFFSET_6_06, APP_CONFIG_IMU_AHRS_OFFSET_7_0, CHUNK_SIZE, COMM_GET_APPCONF,
    COMM_LISP_ERASE_CODE, COMM_LISP_GET_STATS, COMM_LISP_SET_RUNNING, COMM_LISP_WRITE_CODE,
    FirmwareImuSettings, FirmwareSetupValues, FirmwareVersion, HardwareType, PlainUploadProgress,
    ProgressMode, RetryOutcome, WRITE_RETRIES, app_config_imu_ahrs_offset,
    build_lisp_upload_payload, parse_firmware_imu_settings, parse_firmware_setup_values,
    parse_lisp_stats, parse_simple_ack, parse_write_ack, patch_firmware_imu_settings,
    retry_unless_fatal,
};
use crate::package_install::PackageInstallTransport;
use crate::vesc_uart::{PacketDecoder, encode_packet};
use std::num::NonZeroUsize;
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};
use vescpkg_client::{VescClientFailure, VescSession};

const COMM_FW_VERSION: u8 = 0;

#[test]
fn parses_qml_app_chunks_and_rejects_mismatched_offsets() {
    let mut reply = vec![super::COMM_GET_QML_UI_APP];
    reply.extend_from_slice(&41448_i32.to_be_bytes());
    reply.extend_from_slice(&10_i32.to_be_bytes());
    reply.extend_from_slice(b"chunk-data");

    assert_eq!(
        super::parse_qml_app_chunk(&reply, 10).expect("matching chunk"),
        (41448, b"chunk-data".to_vec())
    );
    assert!(super::parse_qml_app_chunk(&reply, 0).is_err());

    let mut empty = vec![super::COMM_GET_QML_UI_APP];
    empty.extend_from_slice(&0_i32.to_be_bytes());
    empty.extend_from_slice(&0_i32.to_be_bytes());
    assert_eq!(
        super::parse_qml_app_chunk(&empty, 0).expect("empty qml"),
        (0, Vec::new())
    );

    // Session opened without preflight must not return default zeros as firmware metadata.
    let (_tx, rx) = mpsc::channel();
    let transport = super::BtlePackageInstallTransport::new().expect("create transport");
    let unpreflighted = VescSession::from_stream(
        Box::new(ChannelReader::new(rx, Duration::from_millis(10))),
        Box::new(FailingWriter {
            writes: std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0)),
        }),
    );
    *transport.session.borrow_mut() = Some(unpreflighted);
    assert!(transport.qml_app_metadata().is_err());
    assert!(transport.firmware_version().is_err());

    // `read_qml_app` must probe `(len = 0, offset = 0)` before requesting payload bytes so an
    // 8-byte flash slot succeeds without ever requesting 10 bytes.
    struct ShortQmlResponder {
        slot: Vec<u8>,
        tx: mpsc::Sender<Vec<u8>>,
        decoder: PacketDecoder,
        requests: std::sync::Arc<std::sync::Mutex<Vec<(i32, i32)>>>,
    }
    impl std::io::Write for ShortQmlResponder {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            for packet in self.decoder.push(buf).expect("decode") {
                if packet.first() == Some(&super::COMM_GET_QML_UI_APP) && packet.len() == 9 {
                    let req_len = i32::from_be_bytes(packet[1..5].try_into().unwrap());
                    let req_off = i32::from_be_bytes(packet[5..9].try_into().unwrap());
                    self.requests.lock().unwrap().push((req_len, req_off));
                    let total = i32::try_from(self.slot.len()).unwrap();
                    // Match VESC 6.06/7.00 firmware: ignore requests whose range exceeds slot.
                    if req_off >= 0 && req_len >= 0 && (req_off + req_len) <= total {
                        let start = usize::try_from(req_off).unwrap();
                        let end = start + usize::try_from(req_len).unwrap();
                        let mut payload = vec![super::COMM_GET_QML_UI_APP];
                        payload.extend_from_slice(&total.to_be_bytes());
                        payload.extend_from_slice(&req_off.to_be_bytes());
                        payload.extend_from_slice(&self.slot[start..end]);
                        let _ = self.tx.send(encode_packet(&payload));
                    }
                }
            }
            Ok(buf.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let (qml_tx, qml_rx) = mpsc::channel();
    let requests = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let slot = vec![0, 0, 0, 4, 0xde, 0xad, 0xbe, 0xef];
    let qml_session = VescSession::from_stream(
        Box::new(ChannelReader::new(qml_rx, Duration::from_millis(50))),
        Box::new(ShortQmlResponder {
            slot: slot.clone(),
            tx: qml_tx,
            decoder: PacketDecoder::default(),
            requests: std::sync::Arc::clone(&requests),
        }),
    );
    let qml_transport = super::BtlePackageInstallTransport::new().expect("create transport");
    *qml_transport.session.borrow_mut() = Some(qml_session);
    let read_back = qml_transport
        .read_qml_app()
        .expect("8-byte slot should read after zero-length probe");
    assert_eq!(read_back, slot);
    assert_eq!(*requests.lock().unwrap(), vec![(0, 0), (8, 0)]);
}

#[test]
fn parses_lisp_stats_reply_from_vesc_layout() {
    let stats = parse_lisp_stats(&[
        COMM_LISP_GET_STATS,
        0x03,
        0xe8,
        0x07,
        0xd0,
        0x0b,
        0xb8,
        0x0f,
        0xa0,
        0,
    ])
    .expect("Lisp stats");

    assert!((stats.cpu_usage() - 10.0).abs() < f32::EPSILON);
    assert!((stats.heap_usage() - 20.0).abs() < f32::EPSILON);
    assert!((stats.memory_usage() - 30.0).abs() < f32::EPSILON);
    assert!((stats.stack_usage() - 40.0).abs() < f32::EPSILON);
    assert_eq!(stats.result(), 0);
}

#[test]
fn package_transport_error_preserves_client_failure_stage() {
    let mapped = super::map_client_error(vescpkg_client::VescClientError::new(
        VescClientFailure::ReplyTimeout,
        "timed out waiting for firmware reply",
    ));

    assert_eq!(
        mapped,
        super::PackageInstallError::Client {
            stage: VescClientFailure::ReplyTimeout,
            detail: "timed out waiting for firmware reply".to_owned(),
        }
    );
    assert_eq!(
        mapped.to_string(),
        "device reply timeout: timed out waiting for firmware reply"
    );
}

#[test]
fn parses_firmware_imu_settings_from_app_config() {
    let mut response = vec![0; 1 + APP_CONFIG_IMU_AHRS_OFFSET_7_0 + 12];
    response[0] = COMM_GET_APPCONF;
    let mut writer = super::BeWriter::new(&mut response[1 + APP_CONFIG_IMU_AHRS_OFFSET_7_0..]);
    writer.write_float32_auto(0.1).expect("decay field");
    writer.write_float32_auto(0.4).expect("Kp field");
    writer.write_float32_auto(0.0).expect("Ki field");

    assert_eq!(
        parse_firmware_imu_settings(&response, APP_CONFIG_IMU_AHRS_OFFSET_7_0)
            .expect("IMU settings"),
        FirmwareImuSettings {
            acceleration_confidence_decay: 0.1,
            mahony_kp: 0.4,
            mahony_ki: 0.0,
        }
    );
    assert!(
        parse_firmware_imu_settings(
            &response[..response.len() - 1],
            APP_CONFIG_IMU_AHRS_OFFSET_7_0
        )
        .is_err()
    );
}

#[test]
fn parses_selective_firmware_odometer_and_uptime() {
    let values = parse_firmware_setup_values(&[
        51, 0x00, 0x30, 0x00, 0x00, 0x00, 0x06, 0x9f, 0x6c, 0x00, 0x12, 0xd6, 0x87,
    ])
    .expect("firmware setup values");

    assert_eq!(
        values,
        FirmwareSetupValues {
            odometer_meters: 434_028,
            uptime_ms: 1_234_567,
        }
    );
    assert!(parse_firmware_setup_values(&[51, 0, 0, 0, 0]).is_err());
}

#[test]
fn selects_only_source_verified_app_config_layouts() {
    assert_eq!(
        app_config_imu_ahrs_offset(FirmwareVersion::new(6, 6)).expect("6.06 layout"),
        APP_CONFIG_IMU_AHRS_OFFSET_6_06
    );
    assert_eq!(
        app_config_imu_ahrs_offset(FirmwareVersion::new(7, 0)).expect("7.0 layout"),
        APP_CONFIG_IMU_AHRS_OFFSET_7_0
    );
    assert!(app_config_imu_ahrs_offset(FirmwareVersion::new(7, 1)).is_err());
}

#[test]
fn patches_only_the_three_firmware_imu_fields() {
    let mut app_config = vec![0xa5; APP_CONFIG_IMU_AHRS_OFFSET_7_0 + 16];
    let original = app_config.clone();
    let settings = FirmwareImuSettings::new(0.4, 0.0, 0.1);

    patch_firmware_imu_settings(&mut app_config, APP_CONFIG_IMU_AHRS_OFFSET_7_0, settings)
        .expect("patch IMU settings");

    assert_eq!(
        &app_config[..APP_CONFIG_IMU_AHRS_OFFSET_7_0],
        &original[..APP_CONFIG_IMU_AHRS_OFFSET_7_0]
    );
    assert_eq!(
        &app_config[APP_CONFIG_IMU_AHRS_OFFSET_7_0 + 12..],
        &original[APP_CONFIG_IMU_AHRS_OFFSET_7_0 + 12..]
    );
    let mut response = vec![COMM_GET_APPCONF];
    response.extend_from_slice(&app_config);
    assert_eq!(
        parse_firmware_imu_settings(&response, APP_CONFIG_IMU_AHRS_OFFSET_7_0)
            .expect("patched settings"),
        settings
    );
}

#[test]
fn firmware_preflight_retries_a_transient_failure_and_stops_on_fatal() {
    let mut attempts = 0;
    let result = retry_unless_fatal(NonZeroUsize::new(3).expect("3"), Duration::ZERO, || {
        attempts += 1;
        if attempts == 2 {
            Ok(())
        } else {
            Err(RetryOutcome::Retryable("transient timeout"))
        }
    });
    assert_eq!(result, Ok(()));
    assert_eq!(attempts, 2);

    let mut fatal_attempts = 0;
    let fatal: Result<(), &str> =
        retry_unless_fatal(NonZeroUsize::new(5).expect("5"), Duration::ZERO, || {
            fatal_attempts += 1;
            Err(RetryOutcome::Fatal("poisoned session"))
        });
    assert_eq!(fatal, Err("poisoned session"));
    assert_eq!(fatal_attempts, 1);
}

#[test]
fn parse_ack_packets_covers_write_and_erase_replies() {
    // Source: third_party/vesc_tool/commands.cpp:932-940 and 1008-1016
    // parses one-byte erase ACKs and write ACKs with ok plus echoed offset.
    assert!(parse_simple_ack(&[COMM_LISP_ERASE_CODE, 1], COMM_LISP_ERASE_CODE).expect("lisp ack"));
    assert!(
        !parse_simple_ack(&[COMM_LISP_ERASE_CODE, 0], COMM_LISP_ERASE_CODE).expect("failed lisp")
    );

    let mut write_ack = Vec::new();
    write_ack.push(COMM_LISP_WRITE_CODE);
    write_ack.push(1);
    write_ack.extend_from_slice(&384_u32.to_be_bytes());
    assert!(parse_write_ack(&write_ack, COMM_LISP_WRITE_CODE).expect("matching write ack"));
    assert!(parse_write_ack(&write_ack, COMM_LISP_ERASE_CODE).is_err());

    let wrong_command = [COMM_LISP_WRITE_CODE, 1];
    assert!(parse_simple_ack(&wrong_command, COMM_LISP_ERASE_CODE).is_err());
    assert!(parse_simple_ack(&[COMM_LISP_ERASE_CODE], COMM_LISP_ERASE_CODE).is_err());
}

#[test]
fn write_ack_ignores_device_echoed_offset_like_vesc_tool() {
    // Source: third_party/vesc_tool/codeloader.cpp:409-412 and 766-769
    // both upload callbacks explicitly ignore the echoed write offset.
    for echoed_offset in [0, 384, u32::MAX] {
        let mut write_ack = Vec::from([COMM_LISP_WRITE_CODE, 1]);
        write_ack.extend_from_slice(&echoed_offset.to_be_bytes());

        assert!(
            parse_write_ack(&write_ack, COMM_LISP_WRITE_CODE)
                .expect("VESC Tool treats ok write ACKs as success regardless of echoed offset")
        );
    }
}

#[test]
fn lisp_upload_limits_depend_on_hardware_type() {
    let vesc_lisp = vec![0_u8; 1024 * 128];
    // Source: third_party/vesc_tool/codeloader.cpp:389-397
    // lispUpload() uses 128 KiB - 6 bytes for VESC and 512 KiB - 6 for ESP32.
    assert!(build_lisp_upload_payload(&vesc_lisp, HardwareType::Vesc).is_err());

    let custom_lisp = vec![0_u8; 1024 * 128];
    assert!(build_lisp_upload_payload(&custom_lisp, HardwareType::CustomModule).is_ok());
}

#[test]
fn qml_upload_payload_matches_qmlui_header_contract() {
    let qml = [0, 0, 0, 3, 0x78, 0xda];
    let payload = super::build_qml_upload_payload(&qml, false).expect("payload");

    // Source: third_party/vesc_tool/codeloader.cpp:785-790.
    // QMLUI stores its compressed script length, CRC over the display mode
    // and script, then the mode followed by the script itself.
    assert_eq!(
        &payload[..4],
        &u32::try_from(qml.len())
            .expect("test QML length fits VESC wire field")
            .to_be_bytes()
    );
    assert_eq!(&payload[6..], &[0, 1, 0, 0, 0, 3, 0x78, 0xda]);
    assert_eq!(
        u16::from_be_bytes(payload[4..6].try_into().expect("CRC")),
        crate::vesc_uart::crc16(&payload[6..])
    );
}

#[test]
fn lisp_upload_payload_matches_flash_helper_header_contract() {
    let mut lisp_data = Vec::new();
    lisp_data.extend_from_slice(&0_u16.to_be_bytes());
    lisp_data.extend_from_slice(b"(print \"hello\")\0");
    lisp_data.extend_from_slice(&0_i16.to_be_bytes());

    let payload = build_lisp_upload_payload(&lisp_data, HardwareType::Vesc).expect("lisp payload");

    // Source: third_party/vesc_tool/codeloader.cpp:383-387
    // lispUpload() writes len as vb.size() - 2, crc over vb, then vb bytes.
    assert_eq!(
        u32::from_be_bytes(payload[0..4].try_into().expect("length header")),
        u32::try_from(lisp_data.len() - 2).expect("test Lisp length fits VESC wire field")
    );
    assert_eq!(
        u16::from_be_bytes(payload[4..6].try_into().expect("crc header")),
        crate::vesc_uart::crc16(&lisp_data)
    );
    assert_eq!(&payload[6..8], &0_u16.to_be_bytes());
    assert_eq!(&payload[8..], &lisp_data[2..]);
}

#[test]
fn erase_lisp_and_qml_send_length_payloads_and_handle_acks_and_rejections() {
    let (host_to_dev_tx, host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();

    let device = thread::spawn(move || {
        let mut decoder = PacketDecoder::default();
        let mut observed = Vec::new();
        while let Ok(bytes) = host_to_dev_rx.recv() {
            for packet in decoder.push(&bytes).expect("host wire packet") {
                let cmd = packet[0];
                let erase_len = i32::from_be_bytes(packet[1..5].try_into().expect("erase len"));
                observed.push((cmd, erase_len));
                let ack = u8::from(erase_len > 16);
                let _ = dev_to_host_tx.send(encode_packet(&[cmd, ack]));
            }
        }
        observed
    });

    let transport = super::BtlePackageInstallTransport::new().expect("create transport");
    transport
        .open_serial_stream_for_test(
            Box::new(ChannelReader::new(
                dev_to_host_rx,
                Duration::from_millis(10),
            )),
            Box::new(ChannelWriter { tx: host_to_dev_tx }),
            false,
        )
        .expect("open serial stream");

    transport.erase_lisp(4096).expect("lisp erase acked");
    transport.erase_qml(4096).expect("qml erase acked");

    let lisp_rejected = transport
        .erase_lisp(16)
        .expect_err("lisp erase nack must fail");
    assert!(
        lisp_rejected.to_string().contains("rejected"),
        "{lisp_rejected}"
    );

    let qml_rejected = transport
        .erase_qml(16)
        .expect_err("qml erase nack must fail");
    assert!(
        qml_rejected.to_string().contains("rejected"),
        "{qml_rejected}"
    );

    let oversized = transport
        .erase_lisp(usize::MAX)
        .expect_err("oversized erase must fail before framing");
    assert!(
        oversized.to_string().contains("exceeds VESC limit"),
        "{oversized}"
    );

    transport.close();
    let observed = device.join().expect("device thread");
    assert_eq!(
        observed,
        vec![
            (COMM_LISP_ERASE_CODE, 4096),
            (super::COMM_QMLUI_ERASE, 4096),
            (COMM_LISP_ERASE_CODE, 16),
            (super::COMM_QMLUI_ERASE, 16),
        ]
    );
}

#[test]
fn progress_mode_and_plain_upload_milestones_handle_tty_and_non_tty() {
    let interactive_tty = super::ProgressEnv {
        stderr_is_tty: true,
        force_plain: false,
        term: Some("xterm-256color"),
        unset_term_is_dumb: true,
        ci: None,
        no_color: None,
    };
    assert_eq!(
        ProgressMode::resolve(false, interactive_tty),
        ProgressMode::Hidden
    );
    assert_eq!(
        ProgressMode::resolve(
            false,
            super::ProgressEnv {
                stderr_is_tty: false,
                ..interactive_tty
            }
        ),
        ProgressMode::Hidden
    );
    assert_eq!(
        ProgressMode::resolve(true, interactive_tty),
        ProgressMode::Tty
    );
    assert_eq!(
        ProgressMode::resolve(
            true,
            super::ProgressEnv {
                stderr_is_tty: false,
                ..interactive_tty
            }
        ),
        ProgressMode::PlainLog
    );
    // Agent/CI PTYs commonly allocate a real TTY with TERM=dumb or unset TERM,
    // where indicatif hides its own draw target.
    assert_eq!(
        ProgressMode::resolve(
            true,
            super::ProgressEnv {
                term: Some("dumb"),
                ..interactive_tty
            }
        ),
        ProgressMode::PlainLog
    );
    assert_eq!(
        ProgressMode::resolve(
            true,
            super::ProgressEnv {
                term: Some("unknown"),
                ..interactive_tty
            }
        ),
        ProgressMode::PlainLog
    );
    assert_eq!(
        ProgressMode::resolve(
            true,
            super::ProgressEnv {
                term: Some(""),
                ..interactive_tty
            }
        ),
        ProgressMode::PlainLog
    );
    assert_eq!(
        ProgressMode::resolve(
            true,
            super::ProgressEnv {
                term: None,
                unset_term_is_dumb: true,
                ..interactive_tty
            }
        ),
        ProgressMode::PlainLog
    );
    assert_eq!(
        ProgressMode::resolve(
            true,
            super::ProgressEnv {
                term: None,
                unset_term_is_dumb: false,
                ..interactive_tty
            }
        ),
        ProgressMode::Tty
    );
    assert_eq!(
        ProgressMode::resolve(
            true,
            super::ProgressEnv {
                ci: Some("true"),
                ..interactive_tty
            }
        ),
        ProgressMode::PlainLog
    );
    assert_eq!(
        ProgressMode::resolve(
            true,
            super::ProgressEnv {
                ci: Some("false"),
                ..interactive_tty
            }
        ),
        ProgressMode::Tty
    );
    assert_eq!(
        ProgressMode::resolve(
            true,
            super::ProgressEnv {
                no_color: Some("1"),
                ..interactive_tty
            }
        ),
        ProgressMode::PlainLog
    );
    assert_eq!(
        ProgressMode::resolve(
            true,
            super::ProgressEnv {
                no_color: Some(""),
                ..interactive_tty
            }
        ),
        ProgressMode::Tty
    );
    assert_eq!(
        ProgressMode::resolve(
            true,
            super::ProgressEnv {
                force_plain: true,
                ..interactive_tty
            }
        ),
        ProgressMode::PlainLog
    );

    // 1 command byte + 4 offset bytes + upload chunk stays inside VESC PACKET_MAX_PL_LEN (512).
    const { assert!(1 + 4 + CHUNK_SIZE <= 512) };

    let mut empty = PlainUploadProgress::new(0);
    assert_eq!(empty.advance(0), None);

    let mut single_chunk = PlainUploadProgress::new(100);
    assert_eq!(single_chunk.advance(100), None);

    let mut progress = PlainUploadProgress::new(1_000);
    assert_eq!(progress.advance(50), None);
    assert_eq!(progress.advance(50), Some((100, 10)));
    assert_eq!(progress.advance(150), Some((250, 25)));
    assert_eq!(progress.advance(700), Some((950, 95)));
    assert_eq!(progress.advance(100), None);
}

#[test]
fn stage_reporter_emits_plain_log_lines_for_open_and_reconnect_phases() {
    let hidden_bar = indicatif::ProgressBar::hidden();
    let mut plain_buf = Vec::new();
    let open_reporter = super::StageReporter::new(ProgressMode::PlainLog, &hidden_bar, None);
    open_reporter.report_to("Scanning for BLE device (VESC BLE UART)", &mut plain_buf);
    open_reporter.report_to("Subscribing to BLE UART notifications", &mut plain_buf);
    open_reporter.info_to(
        "Connected (firmware 6.6, 244-byte BLE chunks)",
        &mut plain_buf,
    );

    let reconnect_reporter = super::StageReporter::new(
        ProgressMode::PlainLog,
        &hidden_bar,
        Some("Uploading QML (reconnect)"),
    );
    reconnect_reporter.report_to("Connecting to BLE device", &mut plain_buf);
    reconnect_reporter.info_to(
        "Connected (firmware 6.6, 244-byte BLE chunks)",
        &mut plain_buf,
    );

    let hidden_reporter = super::StageReporter::new(ProgressMode::Hidden, &hidden_bar, None);
    hidden_reporter.report_to("Should not appear", &mut plain_buf);

    let output = String::from_utf8(plain_buf).expect("valid utf-8");
    assert_eq!(
        output,
        "\
Scanning for BLE device (VESC BLE UART)...
Subscribing to BLE UART notifications...
Connected (firmware 6.6, 244-byte BLE chunks)
Uploading QML (reconnect): Connecting to BLE device...
Uploading QML (reconnect): Connected (firmware 6.6, 244-byte BLE chunks)
"
    );

    assert_eq!(
        crate::loopback::LoopbackTarget::named("VESC BLE UART").progress_label(),
        "VESC BLE UART"
    );
    assert_eq!(
        crate::loopback::LoopbackTarget::usb().progress_label(),
        "USB VESC"
    );
    assert_eq!(
        crate::loopback::LoopbackTarget::serial_port("/dev/cu.usbmodem303").progress_label(),
        "/dev/cu.usbmodem303"
    );
}

#[test]
fn set_running_sends_flag_without_waiting_and_checked_variant_validates_ack() {
    let (host_to_dev_tx, host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();

    let device = thread::spawn(move || {
        let mut decoder = PacketDecoder::default();
        let mut flags = Vec::new();
        while let Ok(bytes) = host_to_dev_rx.recv() {
            for packet in decoder.push(&bytes).expect("host wire packet") {
                assert_eq!(packet.len(), 2);
                assert_eq!(packet[0], COMM_LISP_SET_RUNNING);
                flags.push(packet[1]);
                // First two fire-and-forget `set_running` calls receive no reply.
                if flags.len() == 3 {
                    let _ = dev_to_host_tx.send(encode_packet(&[COMM_LISP_SET_RUNNING, 1]));
                } else if flags.len() == 4 {
                    let _ = dev_to_host_tx.send(encode_packet(&[COMM_LISP_SET_RUNNING, 0]));
                }
            }
        }
        flags
    });

    let transport = super::BtlePackageInstallTransport::new().expect("create transport");
    transport
        .open_serial_stream_for_test(
            Box::new(ChannelReader::new(
                dev_to_host_rx,
                Duration::from_millis(10),
            )),
            Box::new(ChannelWriter { tx: host_to_dev_tx }),
            false,
        )
        .expect("open serial stream");

    transport.set_running(true).expect("fire-and-forget start");
    transport.set_running(false).expect("fire-and-forget stop");
    transport
        .set_lisp_running_checked(true)
        .expect("checked start accepts positive ack");
    transport
        .set_lisp_running_checked(false)
        .expect_err("checked stop rejects negative ack");

    transport.close();
    let flags = device.join().expect("device thread");
    assert_eq!(flags, vec![1, 0, 1, 0]);
}

#[test]
fn expect_erase_ok_retries_timed_out_erase_up_to_budget_and_stops_on_nack() {
    let (host_to_dev_tx, host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();

    let device = thread::spawn(move || {
        let mut decoder = PacketDecoder::default();
        let mut attempts_for_tag = std::collections::BTreeMap::<i32, usize>::new();
        while let Ok(bytes) = host_to_dev_rx.recv() {
            for packet in decoder.push(&bytes).expect("host wire packet") {
                assert_eq!(packet[0], COMM_LISP_ERASE_CODE);
                let tag = i32::from_be_bytes(packet[1..5].try_into().expect("erase payload"));
                let count = attempts_for_tag.entry(tag).or_insert(0);
                *count += 1;
                match (tag, *count) {
                    // Tag 1: drop attempt 1 (timeout), ACK attempt 2.
                    (1, 2) => {
                        let _ = dev_to_host_tx.send(encode_packet(&[COMM_LISP_ERASE_CODE, 1]));
                    }
                    // Tag 2: drop all attempts (exhausts retry budget).
                    // Tag 3: explicit NACK on attempt 1 (must not retry).
                    (3, 1) => {
                        let _ = dev_to_host_tx.send(encode_packet(&[COMM_LISP_ERASE_CODE, 0]));
                    }
                    _ => {}
                }
            }
        }
        attempts_for_tag
    });

    let transport = super::BtlePackageInstallTransport::new().expect("create transport");
    transport
        .open_serial_stream_for_test(
            Box::new(ChannelReader::new(dev_to_host_rx, Duration::from_millis(5))),
            Box::new(ChannelWriter { tx: host_to_dev_tx }),
            false,
        )
        .expect("open serial stream");

    let timeout = Duration::from_millis(25);
    transport
        .expect_erase_ok(COMM_LISP_ERASE_CODE, &1_i32.to_be_bytes(), timeout)
        .expect("second attempt succeeds after first timeout");
    transport
        .expect_erase_ok(COMM_LISP_ERASE_CODE, &2_i32.to_be_bytes(), timeout)
        .expect_err("exhausted erase attempts fail");
    let nack_err = transport
        .expect_erase_ok(COMM_LISP_ERASE_CODE, &3_i32.to_be_bytes(), timeout)
        .expect_err("explicit erase rejection fails immediately");
    assert!(nack_err.to_string().contains("rejected"), "{nack_err}");

    transport.close();
    let counts = device.join().expect("device thread");
    assert_eq!(counts.get(&1).copied(), Some(2));
    assert_eq!(counts.get(&2).copied(), Some(2));
    assert_eq!(counts.get(&3).copied(), Some(1));
}

#[test]
fn expect_write_ok_retries_timeouts_across_write_retry_budget_and_aborts_on_nack() {
    let (host_to_dev_tx, host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();

    let device = thread::spawn(move || {
        let mut decoder = PacketDecoder::default();
        let mut attempts_for_offset = std::collections::BTreeMap::<u32, usize>::new();
        while let Ok(bytes) = host_to_dev_rx.recv() {
            for packet in decoder.push(&bytes).expect("host wire packet") {
                assert_eq!(packet[0], COMM_LISP_WRITE_CODE);
                let offset = u32::from_be_bytes(packet[1..5].try_into().expect("offset"));
                let count = attempts_for_offset.entry(offset).or_insert(0);
                *count += 1;
                match (offset, *count) {
                    // Offset 0: drop first 4 replies, ACK the 5th (exact WRITE_RETRIES budget).
                    (0, 5) => {
                        let mut ack = vec![COMM_LISP_WRITE_CODE, 1];
                        ack.extend_from_slice(&offset.to_be_bytes());
                        let _ = dev_to_host_tx.send(encode_packet(&ack));
                    }
                    // Offset 507: drop all 5 attempts.
                    // Offset 1014: NACK on attempt 1 (must not retry).
                    (1014, 1) => {
                        let mut nack = vec![COMM_LISP_WRITE_CODE, 0];
                        nack.extend_from_slice(&offset.to_be_bytes());
                        let _ = dev_to_host_tx.send(encode_packet(&nack));
                    }
                    _ => {}
                }
            }
        }
        attempts_for_offset
    });

    let transport = super::BtlePackageInstallTransport::new().expect("create transport");
    transport
        .open_serial_stream_for_test(
            Box::new(ChannelReader::new(dev_to_host_rx, Duration::from_millis(5))),
            Box::new(ChannelWriter { tx: host_to_dev_tx }),
            false,
        )
        .expect("open serial stream");

    let timeout = Duration::from_millis(20);
    transport
        .expect_write_ok(COMM_LISP_WRITE_CODE, &[0, 0, 0, 0, 0xaa], timeout)
        .expect("5th write attempt succeeds");
    transport
        .expect_write_ok(
            COMM_LISP_WRITE_CODE,
            &507_u32
                .to_be_bytes()
                .into_iter()
                .chain([0xbb])
                .collect::<Vec<_>>(),
            timeout,
        )
        .expect_err("6th failure is not retried beyond 5-attempt budget");
    let nack_err = transport
        .expect_write_ok(
            COMM_LISP_WRITE_CODE,
            &1014_u32
                .to_be_bytes()
                .into_iter()
                .chain([0xcc])
                .collect::<Vec<_>>(),
            timeout,
        )
        .expect_err("explicit write rejection stops immediately");
    assert!(nack_err.to_string().contains("rejected"), "{nack_err}");

    transport.close();
    let counts = device.join().expect("device thread");
    assert_eq!(counts.get(&0).copied(), Some(5));
    assert_eq!(counts.get(&507).copied(), Some(5));
    assert_eq!(counts.get(&1014).copied(), Some(1));
}

#[test]
fn reload_firmware_waits_settle_delay_before_confirming_fw_version() {
    let (host_to_dev_tx, host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();

    let device = thread::spawn(move || {
        let mut decoder = PacketDecoder::default();
        let mut seen_times = Vec::new();
        while let Ok(bytes) = host_to_dev_rx.recv() {
            for packet in decoder.push(&bytes).expect("host wire packet") {
                assert_eq!(packet.first().copied(), Some(COMM_FW_VERSION));
                seen_times.push(Instant::now());
                if seen_times.len() == 1 {
                    let mut fw = vec![COMM_FW_VERSION, 7, 0];
                    fw.extend_from_slice(b"VESC\0");
                    fw.extend_from_slice(&[0_u8; 12]);
                    fw.extend_from_slice(&[0, 0, 1, 0, 0, 0, 1]);
                    let _ = dev_to_host_tx.send(encode_packet(&fw));
                } else {
                    // Drop the reply sender on the second reload to simulate disconnect.
                    break;
                }
            }
            if seen_times.len() >= 2 {
                break;
            }
        }
        seen_times
    });

    let transport = super::BtlePackageInstallTransport::new().expect("create transport");
    transport
        .open_serial_stream_for_test(
            Box::new(ChannelReader::new(
                dev_to_host_rx,
                Duration::from_millis(10),
            )),
            Box::new(ChannelWriter { tx: host_to_dev_tx }),
            false,
        )
        .expect("open serial stream");

    let start = Instant::now();
    transport
        .reload_firmware()
        .expect("reload_firmware confirms FW version after settle");
    assert_eq!(
        transport.firmware_version().expect("updated fw version"),
        FirmwareVersion::new(7, 0)
    );
    transport
        .reload_firmware()
        .expect_err("reload_firmware propagates disconnect during FW handshake");

    transport.close();
    let seen_times = device.join().expect("device thread");
    assert_eq!(seen_times.len(), 2);
    assert!(
        seen_times[0].duration_since(start) >= Duration::from_millis(450),
        "reload_firmware must wait settle delay before querying COMM_FW_VERSION"
    );
}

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

impl std::io::Read for ChannelReader {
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

impl std::io::Write for ChannelWriter {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.tx
            .send(buf.to_vec())
            .map_err(|_| std::io::Error::new(std::io::ErrorKind::BrokenPipe, "closed"))?;
        Ok(buf.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        panic!("serial send_packet_bytes must not call flush()/tcdrain()")
    }
}

struct BrokenPipeReader;

impl std::io::Read for BrokenPipeReader {
    fn read(&mut self, _buf: &mut [u8]) -> std::io::Result<usize> {
        Err(std::io::Error::new(
            std::io::ErrorKind::BrokenPipe,
            "device unplugged",
        ))
    }
}

struct FailingWriter {
    writes: std::sync::Arc<std::sync::atomic::AtomicUsize>,
}

impl std::io::Write for FailingWriter {
    fn write(&mut self, _buf: &[u8]) -> std::io::Result<usize> {
        self.writes
            .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        Err(std::io::Error::new(
            std::io::ErrorKind::BrokenPipe,
            "broken pipe",
        ))
    }

    fn flush(&mut self) -> std::io::Result<()> {
        panic!("serial send_packet_bytes must not call flush()/tcdrain()")
    }
}

#[test]
fn serial_transport_preflight_and_chunked_install_work_over_in_memory_stream() {
    let (host_to_dev_tx, host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();

    let device = thread::spawn(move || {
        let mut decoder = PacketDecoder::default();
        let mut qml_written = Vec::new();
        let mut lisp_written = Vec::new();
        let mut running_states = Vec::new();
        while let Ok(bytes) = host_to_dev_rx.recv() {
            for packet in decoder.push(&bytes).expect("host wire packet") {
                match packet.first().copied() {
                    Some(COMM_FW_VERSION) => {
                        let mut fw = vec![COMM_FW_VERSION, 7, 0];
                        fw.extend_from_slice(b"VESC\0");
                        fw.extend_from_slice(&[0_u8; 12]);
                        fw.extend_from_slice(&[0, 0, 1, 0, 0, 0, 1]);
                        let _ = dev_to_host_tx.send(encode_packet(&fw));
                    }
                    Some(super::COMM_QMLUI_ERASE) => {
                        let _ = dev_to_host_tx.send(encode_packet(&[super::COMM_QMLUI_ERASE, 1]));
                    }
                    Some(super::COMM_QMLUI_WRITE) => {
                        let offset =
                            u32::from_be_bytes(packet[1..5].try_into().expect("offset")) as usize;
                        assert_eq!(offset, qml_written.len());
                        qml_written.extend_from_slice(&packet[5..]);
                        let mut ack = vec![super::COMM_QMLUI_WRITE, 1];
                        ack.extend_from_slice(&packet[1..5]);
                        let _ = dev_to_host_tx.send(encode_packet(&ack));
                    }
                    Some(COMM_LISP_ERASE_CODE) => {
                        let _ = dev_to_host_tx.send(encode_packet(&[COMM_LISP_ERASE_CODE, 1]));
                    }
                    Some(COMM_LISP_WRITE_CODE) => {
                        let offset =
                            u32::from_be_bytes(packet[1..5].try_into().expect("offset")) as usize;
                        assert_eq!(offset, lisp_written.len());
                        lisp_written.extend_from_slice(&packet[5..]);
                        let mut ack = vec![COMM_LISP_WRITE_CODE, 1];
                        ack.extend_from_slice(&packet[1..5]);
                        let _ = dev_to_host_tx.send(encode_packet(&ack));
                    }
                    Some(COMM_LISP_SET_RUNNING) => {
                        running_states.push(packet[1]);
                        let _ = dev_to_host_tx.send(encode_packet(&[COMM_LISP_SET_RUNNING, 1]));
                    }
                    other => panic!("unexpected packet command: {other:?}"),
                }
            }
        }
        (qml_written, lisp_written, running_states)
    });

    let transport = super::BtlePackageInstallTransport::new().expect("create transport");
    transport
        .open_serial_stream_for_test(
            Box::new(ChannelReader::new(
                dev_to_host_rx,
                Duration::from_millis(10),
            )),
            Box::new(ChannelWriter { tx: host_to_dev_tx }),
            true,
        )
        .expect("serial preflight succeeds");
    assert_eq!(
        transport.firmware_version().expect("fw version"),
        FirmwareVersion::new(7, 0)
    );
    assert_eq!(
        transport
            .with_runtime_session(
                || panic!("open"),
                |session| Ok::<_, ()>(session.transport_chunk_summary()),
            )
            .expect("summary"),
        "USB serial"
    );

    let lisp_source = vec![b';'; CHUNK_SIZE * 2 + 19];
    let qml_source = "import QtQuick 2.0\nItem {}\n".repeat(40);
    let package = crate::package::Package {
        name: "serial-test".to_owned(),
        description: String::new(),
        description_md: String::new(),
        lisp_data: lisp_source.clone(),
        qml_app_ui: Some(crate::package::QmlAppUi {
            source: qml_source.clone(),
            mode: crate::package::QmlAppUiMode::Fullscreen,
        }),
    };

    let report = crate::package_install::install_package(&package, &transport)
        .expect("install package over mock serial stream");
    assert!(!report.steps.is_empty());
    transport
        .set_lisp_running_checked(false)
        .expect("explicit stop requires and receives a positive ACK");
    transport.close();

    let (qml_written, lisp_written, running_states) = device.join().expect("fake device");
    assert!(lisp_written.ends_with(&lisp_source));
    assert_eq!(running_states, vec![1, 0]);
    assert!(!qml_written.is_empty());
}

#[test]
fn serial_disconnect_and_write_failure_abort_retries_without_retrying() {
    let (host_to_dev_tx, _host_to_dev_rx) = mpsc::channel();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel();
    drop(dev_to_host_tx);

    let transport = super::BtlePackageInstallTransport::new().expect("create transport");
    transport
        .open_serial_stream_for_test(
            Box::new(ChannelReader::new(
                dev_to_host_rx,
                Duration::from_millis(10),
            )),
            Box::new(ChannelWriter { tx: host_to_dev_tx }),
            false,
        )
        .expect("open serial session without preflight");

    let attempts = std::cell::Cell::new(0_usize);
    let error = super::retry_unless_fatal(WRITE_RETRIES, Duration::ZERO, || {
        attempts.set(attempts.get() + 1);
        let err = transport
            .write_command(COMM_LISP_WRITE_CODE, &[0, 0, 0, 0], Duration::from_secs(1))
            .expect_err("EOF disconnect must fail");
        Err::<(), _>(transport.classify_retry_error(err))
    })
    .expect_err("EOF disconnect aborts immediately");
    assert_eq!(attempts.get(), 1);
    assert!(error.to_string().contains("disconnected"));
    transport.close();

    let writes = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let (_tx, rx) = mpsc::channel();
    let mut session = VescSession::from_stream(
        Box::new(ChannelReader::new(rx, Duration::from_millis(10))),
        Box::new(FailingWriter {
            writes: std::sync::Arc::clone(&writes),
        }),
    );
    let first_err = session
        .send_packet_bytes(&[1, 2, 3])
        .expect_err("broken pipe fails write");
    assert_eq!(first_err.step(), VescClientFailure::Write);
    assert!(first_err.to_string().contains("serial write failed"));
    let second_err = session
        .send_packet_bytes(&[1, 2, 3])
        .expect_err("unusable session refuses further writes");
    assert_eq!(second_err.step(), VescClientFailure::Write);
    assert!(second_err.to_string().contains("unusable"));
    assert_eq!(writes.load(std::sync::atomic::Ordering::SeqCst), 1);
    session.disconnect().expect("close serial session");

    let (io_err_tx, _io_err_rx) = mpsc::channel();
    let io_err_transport = super::BtlePackageInstallTransport::new().expect("create transport");
    io_err_transport
        .open_serial_stream_for_test(
            Box::new(BrokenPipeReader),
            Box::new(ChannelWriter { tx: io_err_tx }),
            false,
        )
        .expect("open serial session before reader error");
    let io_attempts = std::cell::Cell::new(0_usize);
    let io_err = super::retry_unless_fatal(WRITE_RETRIES, Duration::ZERO, || {
        io_attempts.set(io_attempts.get() + 1);
        let err = io_err_transport
            .write_command(COMM_LISP_WRITE_CODE, &[0, 0, 0, 0], Duration::from_secs(1))
            .expect_err("BrokenPipe disconnect must fail");
        Err::<(), _>(io_err_transport.classify_retry_error(err))
    })
    .expect_err("BrokenPipe aborts immediately");
    assert_eq!(io_attempts.get(), 1);
    assert!(io_err.to_string().contains("disconnected"));
    io_err_transport.close();
}

#[test]
fn resumable_upload_recovers_after_failed_reconnects_and_respects_zero_budget() {
    let payload: Vec<u8> = (0..(CHUNK_SIZE * 2 + 5))
        .map(|idx| u8::try_from(idx % 251).expect("byte"))
        .collect();
    let mut ops = MockUploadOps::default();
    ops.fail_writes.push_back(Ok(()));
    ops.fail_writes.push_back(Err((
        true,
        super::PackageInstallError::Device("link dropped".to_owned()),
    )));
    ops.fail_reconnects
        .push_back(Err(super::PackageInstallError::Device(
            "reconnect #1 failed".to_owned(),
        )));
    ops.fail_reconnects
        .push_back(Err(super::PackageInstallError::Device(
            "reconnect #2 failed".to_owned(),
        )));
    ops.fail_reconnects.push_back(Ok(()));

    super::ble::run_resumable_upload(
        &mut ops,
        &payload,
        "Uploading Lisp",
        super::UPLOAD_RECONNECT_ATTEMPTS,
    )
    .expect("third reconnect succeeds and finishes upload");

    assert_eq!(ops.reconnect_calls, 3);
    assert_eq!(
        ops.reconnect_logs,
        vec![
            (1, 3, CHUNK_SIZE, payload.len()),
            (2, 3, CHUNK_SIZE, payload.len()),
            (3, 3, CHUNK_SIZE, payload.len()),
        ]
    );
    assert_eq!(ops.written_offsets, vec![0, CHUNK_SIZE, CHUNK_SIZE * 2]);
    assert_eq!(ops.bytes_committed, payload.len());
    assert_eq!(ops.flash_bytes, payload);

    // Zero reconnect budget fails on the first reconnectable write error without reconnecting.
    let mut no_reconnect_ops = MockUploadOps::default();
    no_reconnect_ops.fail_writes.push_back(Err((
        true,
        super::PackageInstallError::Device("timeout".to_owned()),
    )));
    let err = super::ble::run_resumable_upload(&mut no_reconnect_ops, &payload, "Uploading QML", 0)
        .expect_err("zero reconnect budget fails immediately");
    assert_eq!(no_reconnect_ops.reconnect_calls, 0);
    assert!(err.to_string().contains("0/"), "{err}");

    // Empty payload completes cleanly with zero writes or reconnects.
    let mut empty_ops = MockUploadOps::default();
    super::ble::run_resumable_upload(&mut empty_ops, &[], "Uploading QML", 3)
        .expect("empty payload is a no-op");
    assert_eq!(empty_ops.reconnect_calls, 0);
    assert!(empty_ops.written_offsets.is_empty());
}

#[derive(Debug, Default)]
struct MockUploadOps {
    can_node: Option<vescpkg_client::CanNodeId>,
    written_offsets: Vec<usize>,
    flash_bytes: Vec<u8>,
    bytes_committed: usize,
    reconnect_calls: usize,
    reconnect_logs: Vec<(usize, usize, usize, usize)>,
    fail_writes: std::collections::VecDeque<Result<(), (bool, super::PackageInstallError)>>,
    fail_reconnects: std::collections::VecDeque<Result<(), super::PackageInstallError>>,
}

impl super::ble::ResumableUploadOps for MockUploadOps {
    fn chunk_size(&self) -> Result<usize, super::PackageInstallError> {
        use vescpkg_client::CanRoute;
        Ok(super::upload_chunk_size(
            self.can_node.map_or(CanRoute::Local, CanRoute::Forwarded),
        ))
    }

    fn write_chunk(
        &mut self,
        command_payload: &[u8],
    ) -> Result<(), super::ble::UploadChunkFailure> {
        let offset = u32::from_be_bytes(command_payload[..4].try_into().expect("offset")) as usize;
        let chunk = &command_payload[4..];
        if let Some(Err((reconnectable, error))) = self.fail_writes.pop_front() {
            return Err(super::ble::UploadChunkFailure {
                error,
                reconnectable,
            });
        }
        self.written_offsets.push(offset);
        let end = offset + chunk.len();
        if self.flash_bytes.len() < end {
            self.flash_bytes.resize(end, 0xff);
        }
        self.flash_bytes[offset..end].copy_from_slice(chunk);
        Ok(())
    }

    fn reconnect(&mut self) -> Result<(), super::PackageInstallError> {
        self.reconnect_calls += 1;
        match self.fail_reconnects.pop_front() {
            Some(result) => result,
            None => Ok(()),
        }
    }

    fn on_chunk_written(&mut self, bytes: usize) {
        self.bytes_committed += bytes;
    }

    fn on_reconnecting(
        &mut self,
        attempt: usize,
        max_attempts: usize,
        byte_offset: usize,
        total_bytes: usize,
        _error: &super::PackageInstallError,
    ) {
        self.reconnect_logs
            .push((attempt, max_attempts, byte_offset, total_bytes));
    }
}

#[test]
fn forwarded_upload_resumes_with_room_for_can_header() {
    use super::{CAN_CHUNK_SIZE, upload_chunk_size};
    use vescpkg_client::{CanNodeId, CanRoute};

    const { assert!(1 + 4 + CAN_CHUNK_SIZE <= vesc_protocol::can::CAN_FORWARD_MAX_INNER_LEN) };
    assert_eq!(upload_chunk_size(CanRoute::Local), CHUNK_SIZE);
    assert_eq!(
        upload_chunk_size(CanRoute::Forwarded(CanNodeId::MAX)),
        CAN_CHUNK_SIZE
    );
    let payload = vec![0xab; CAN_CHUNK_SIZE * 2 + 1];
    let mut ops = MockUploadOps {
        can_node: Some(CanNodeId::MAX),
        ..MockUploadOps::default()
    };
    ops.fail_writes.push_back(Ok(()));
    ops.fail_writes.push_back(Err((
        true,
        super::PackageInstallError::Device("write interrupted".to_owned()),
    )));
    super::ble::run_resumable_upload(&mut ops, &payload, "Uploading QML", 3).expect("resume");
    assert_eq!(
        ops.reconnect_logs,
        vec![(1, 3, CAN_CHUNK_SIZE, payload.len())]
    );
    assert_eq!(
        ops.written_offsets,
        vec![0, CAN_CHUNK_SIZE, CAN_CHUNK_SIZE * 2]
    );
    assert_eq!(ops.bytes_committed, payload.len());
    assert_eq!(ops.flash_bytes, payload);
}

#[test]
fn resumable_upload_reconnects_and_resumes_at_exact_failed_offset() {
    let payload: Vec<u8> = (0..(CHUNK_SIZE * 2 + 19))
        .map(|idx| u8::try_from(idx % 251).expect("byte"))
        .collect();
    let mut ops = MockUploadOps::default();
    // Chunk 0 (offset 0) succeeds; chunk 1 (offset 507) fails once and resumes cleanly.
    ops.fail_writes.push_back(Ok(()));
    ops.fail_writes.push_back(Err((
        true,
        super::PackageInstallError::Device("BLE chunk write timed out".to_owned()),
    )));

    super::ble::run_resumable_upload(
        &mut ops,
        &payload,
        "Uploading Lisp",
        super::UPLOAD_RECONNECT_ATTEMPTS,
    )
    .expect("upload resumes at exact failed offset");

    assert_eq!(ops.reconnect_calls, 1);
    assert_eq!(ops.reconnect_logs, vec![(1, 3, CHUNK_SIZE, payload.len())]);
    assert_eq!(ops.written_offsets, vec![0, CHUNK_SIZE, CHUNK_SIZE * 2]);
    assert_eq!(ops.bytes_committed, payload.len());
    assert_eq!(ops.flash_bytes, payload);
}

#[test]
fn resumable_upload_exhausts_bounded_reconnect_budget_and_reports_context() {
    let payload = vec![0xab_u8; CHUNK_SIZE * 2 + 10];
    let mut ops = MockUploadOps::default();
    // Chunk 0 succeeds; chunk 1 fails on initial write plus 3 reconnects (4 total failures).
    ops.fail_writes.push_back(Ok(()));
    for attempt in 0..=super::UPLOAD_RECONNECT_ATTEMPTS {
        ops.fail_writes.push_back(Err((
            true,
            super::PackageInstallError::Device(format!("write timeout #{attempt}")),
        )));
    }

    let err = super::ble::run_resumable_upload(
        &mut ops,
        &payload,
        "Uploading QML",
        super::UPLOAD_RECONNECT_ATTEMPTS,
    )
    .expect_err("exhausted reconnect budget must fail");

    assert_eq!(ops.reconnect_calls, super::UPLOAD_RECONNECT_ATTEMPTS);
    assert_eq!(ops.written_offsets, vec![0]);
    assert_eq!(ops.bytes_committed, CHUNK_SIZE);
    let msg = err.to_string();
    assert!(msg.contains("Uploading QML"), "{msg}");
    assert!(
        msg.contains(&format!("{CHUNK_SIZE}/{}", payload.len())),
        "{msg}"
    );
    assert!(msg.contains("3 BLE reconnect attempt(s)"), "{msg}");
    assert!(msg.contains("write timeout #3"), "{msg}");

    // Reconnect failures themselves are also bounded by UPLOAD_RECONNECT_ATTEMPTS.
    let mut reopen_fail_ops = MockUploadOps::default();
    reopen_fail_ops.fail_writes.push_back(Err((
        true,
        super::PackageInstallError::Device("initial disconnect".to_owned()),
    )));
    for attempt in 1..=super::UPLOAD_RECONNECT_ATTEMPTS {
        reopen_fail_ops
            .fail_reconnects
            .push_back(Err(super::PackageInstallError::Device(format!(
                "scan failed #{attempt}"
            ))));
    }

    let reopen_err = super::ble::run_resumable_upload(
        &mut reopen_fail_ops,
        &payload,
        "Uploading Lisp",
        super::UPLOAD_RECONNECT_ATTEMPTS,
    )
    .expect_err("failed reconnects stop at budget");
    assert_eq!(
        reopen_fail_ops.reconnect_calls,
        super::UPLOAD_RECONNECT_ATTEMPTS
    );
    let reopen_msg = reopen_err.to_string();
    assert!(reopen_msg.contains("Uploading Lisp"), "{reopen_msg}");
    assert!(reopen_msg.contains("0/"), "{reopen_msg}");
    assert!(
        reopen_msg.contains("3 BLE reconnect attempt(s)"),
        "{reopen_msg}"
    );
    assert!(reopen_msg.contains("scan failed #3"), "{reopen_msg}");
}

#[test]
fn resumable_upload_does_not_reconnect_on_non_ble_or_device_rejection() {
    let payload = vec![0x42_u8; CHUNK_SIZE + 12];
    let mut rejected_ops = MockUploadOps::default();
    rejected_ops.fail_writes.push_back(Err((
        false,
        super::PackageInstallError::Device("device rejected the package write".to_owned()),
    )));

    let err = super::ble::run_resumable_upload(
        &mut rejected_ops,
        &payload,
        "Uploading Lisp",
        super::UPLOAD_RECONNECT_ATTEMPTS,
    )
    .expect_err("non-reconnectable rejection fails immediately");
    assert_eq!(rejected_ops.reconnect_calls, 0);
    let msg = err.to_string();
    assert!(msg.contains("Uploading Lisp"), "{msg}");
    assert!(msg.contains(&format!("0/{}", payload.len())), "{msg}");
    assert!(msg.contains("device rejected the package write"), "{msg}");
    assert!(!msg.contains("reconnect"), "{msg}");

    // Verify BtlePackageInstallTransport refuses reconnect on USB serial even when
    // session_unusable becomes true, and never reconnects on device-rejection errors.
    let writes = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let (_tx, rx) = mpsc::channel();
    let transport = super::BtlePackageInstallTransport::new().expect("create transport");
    let serial_session = VescSession::from_stream(
        Box::new(ChannelReader::new(rx, Duration::from_millis(10))),
        Box::new(FailingWriter {
            writes: std::sync::Arc::clone(&writes),
        }),
    );
    *transport.session.borrow_mut() = Some(serial_session);
    *transport.target.borrow_mut() = Some(crate::loopback::LoopbackTarget::usb());

    let serial_err = transport
        .upload_code(COMM_LISP_WRITE_CODE, &payload, "Uploading Lisp")
        .expect_err("serial write failure must not reconnect");
    assert_eq!(writes.load(std::sync::atomic::Ordering::SeqCst), 1);
    assert!(
        serial_err.to_string().contains("Uploading Lisp"),
        "{serial_err}"
    );
    assert!(
        serial_err
            .to_string()
            .contains(&format!("0/{}", payload.len())),
        "{serial_err}"
    );
    assert!(
        !serial_err.to_string().contains("reconnect"),
        "{serial_err}"
    );
    assert!(!transport.can_reconnect_after_upload_failure(&serial_err));

    // Even with a BLE target remembered, explicit device-rejection errors and missing
    // peripheral identities never reconnect.
    *transport.target.borrow_mut() = Some(crate::loopback::LoopbackTarget::named("vesc"));
    let rejection_err =
        super::PackageInstallError::Device("device rejected the package write".to_owned());
    assert!(!transport.can_reconnect_after_upload_failure(&rejection_err));

    let preflight_transport = super::BtlePackageInstallTransport::new().expect("create transport");
    let (_bad_tx, bad_rx) = mpsc::channel();
    let preflight_err = preflight_transport
        .open_serial_stream_for_test(
            Box::new(ChannelReader::new(bad_rx, Duration::from_millis(5))),
            Box::new(FailingWriter {
                writes: std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0)),
            }),
            true,
        )
        .expect_err("failing preflight closes session");
    assert!(
        preflight_transport.session.borrow().is_none(),
        "{preflight_err}"
    );
    transport.close();
}
