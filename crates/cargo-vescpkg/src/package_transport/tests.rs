use super::{
    APP_CONFIG_IMU_AHRS_OFFSET_6_06, APP_CONFIG_IMU_AHRS_OFFSET_7_0, CHUNK_SIZE, COMM_FW_VERSION,
    COMM_GET_APPCONF, COMM_LISP_ERASE_CODE, COMM_LISP_GET_STATS, COMM_LISP_SET_RUNNING,
    COMM_LISP_WRITE_CODE, FirmwareImuSettings, FirmwareSetupValues, FirmwareVersion, FwVersionInfo,
    HwType, PlainUploadProgress, ProgressMode, RetryOutcome, WRITE_RETRIES,
    app_config_imu_ahrs_offset, ble_write_chunk_size, ble_write_chunks, ble_write_chunks_for_size,
    build_command_packet, build_lisp_upload_payload, clear_response_state, drain_response_channel,
    parse_firmware_imu_settings, parse_firmware_setup_values, parse_fw_version_info,
    parse_lisp_stats, parse_simple_ack, parse_write_ack, patch_firmware_imu_settings,
    recv_packet_until, retry_unless_fatal,
};
use crate::vesc_uart::{PacketDecoder, encode_packet};
use std::collections::VecDeque;
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

#[test]
fn parses_fw_version_replies() {
    let mut response = Vec::new();
    response.push(COMM_FW_VERSION);
    response.extend_from_slice(&[75, 15]);
    response.extend_from_slice(b"VESC\0");
    response.extend_from_slice(&[0_u8; 12]);
    response.extend_from_slice(&[0, 0, 1, 0, 0, 0, 1]);

    assert_eq!(
        parse_fw_version_info(&response).expect("firmware info"),
        FwVersionInfo {
            version: FirmwareVersion {
                major: 75,
                minor: 15,
            },
            hw_name: "VESC".to_owned(),
            uuid: vec![0; 12],
            hw_type: HwType::VescBms,
            custom_config_num: 0,
            qml_app_flags: 1,
            hw_conf_crc: None,
        }
    );

    let mut full = Vec::new();
    full.push(COMM_FW_VERSION);
    full.extend_from_slice(&[7, 0]);
    full.extend_from_slice(b"Thor300\0");
    full.extend_from_slice(&[0_u8; 12]);
    full.extend_from_slice(&[0, 0, 0, 1, 1, 0, 1]);
    full.push(0); // nrf_flags
    full.extend_from_slice(b"\0"); // fw_name
    full.extend_from_slice(&0x1234_5678_u32.to_be_bytes());
    let parsed = parse_fw_version_info(&full).expect("full firmware info");
    assert!(parsed.has_qml_app());
    assert_eq!(
        parsed,
        FwVersionInfo {
            version: FirmwareVersion { major: 7, minor: 0 },
            hw_name: "Thor300".to_owned(),
            uuid: vec![0; 12],
            hw_type: HwType::Vesc,
            custom_config_num: 1,
            qml_app_flags: 1,
            hw_conf_crc: Some(0x1234_5678),
        }
    );
}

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
    let unpreflighted = super::open_serial_stream_session(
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
    let qml_session = super::open_serial_stream_session(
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
fn reusable_host_session_routes_typed_replies_and_rejects_bad_ack_and_config_index() {
    struct ClientResponder {
        tx: mpsc::Sender<Vec<u8>>,
        decoder: PacketDecoder,
    }
    impl std::io::Write for ClientResponder {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            for packet in self.decoder.push(bytes).expect("decode client request") {
                let Some(command) = packet.first().copied() else {
                    continue;
                };
                if command == COMM_LISP_GET_STATS {
                    self.tx
                        .send(encode_packet(&[8, b'p', b'r', b'i', b'n', b't', b'\n']))
                        .map_err(|error| {
                            std::io::Error::new(std::io::ErrorKind::BrokenPipe, error)
                        })?;
                }
                let reply = match command {
                    COMM_LISP_GET_STATS => {
                        vec![command, 0x03, 0xe8, 0x07, 0xd0, 0x0b, 0xb8, 0x0f, 0xa0, 0]
                    }
                    COMM_LISP_SET_RUNNING => vec![command, 1],
                    COMM_LISP_ERASE_CODE => vec![command, 0],
                    super::COMM_GET_CUSTOM_CONFIG => vec![command, 2, 0xaa, 0x55],
                    super::COMM_CUSTOM_APP_DATA => vec![command, 0x12, 0x34],
                    other => panic!("unexpected host client command: {other}"),
                };
                self.tx
                    .send(encode_packet(&reply))
                    .map_err(|error| std::io::Error::new(std::io::ErrorKind::BrokenPipe, error))?;
            }
            Ok(bytes.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    let (device_tx, host_rx) = mpsc::channel();
    let mut session = super::open_serial_stream_session(
        Box::new(ChannelReader::new(host_rx, Duration::from_millis(10))),
        Box::new(ClientResponder {
            tx: device_tx,
            decoder: PacketDecoder::default(),
        }),
    );

    assert_eq!(session.lisp_stats().expect("Lisp stats").cpu_usage(), 10.0);
    assert_eq!(
        session
            .receive_unsolicited_packet(Duration::ZERO)
            .expect("queued print frame"),
        Some(vec![8, b'p', b'r', b'i', b'n', b't', b'\n'])
    );
    session.lisp_set_running(true).expect("positive Lisp ACK");
    assert_eq!(
        session
            .custom_config_bytes(2)
            .expect("matching custom-config index"),
        [0xaa, 0x55]
    );
    let mismatched = session
        .custom_config_bytes(3)
        .expect_err("mismatched custom-config index must fail");
    assert_eq!(mismatched.step(), super::VescClientFailure::ProtocolDecode);
    let rejected = session
        .lisp_erase()
        .expect_err("negative Lisp ACK must fail");
    assert_eq!(rejected.step(), super::VescClientFailure::ProtocolDecode);
    assert_eq!(
        session.app_data_exchange(&[0xaa]).expect("app-data reply"),
        [0x12, 0x34]
    );
    session.disconnect().expect("close serial session");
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
        app_config_imu_ahrs_offset(FirmwareVersion { major: 6, minor: 6 }).expect("6.06 layout"),
        APP_CONFIG_IMU_AHRS_OFFSET_6_06
    );
    assert_eq!(
        app_config_imu_ahrs_offset(FirmwareVersion { major: 7, minor: 0 }).expect("7.0 layout"),
        APP_CONFIG_IMU_AHRS_OFFSET_7_0
    );
    assert!(app_config_imu_ahrs_offset(FirmwareVersion { major: 7, minor: 1 }).is_err());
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
    let result = retry_unless_fatal(3, Duration::ZERO, || {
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
    let fatal: Result<(), &str> = retry_unless_fatal(5, Duration::ZERO, || {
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
    assert!(build_lisp_upload_payload(&vesc_lisp, HwType::Vesc).is_err());

    let custom_lisp = vec![0_u8; 1024 * 128];
    assert!(build_lisp_upload_payload(&custom_lisp, HwType::CustomModule).is_ok());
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

    let payload = build_lisp_upload_payload(&lisp_data, HwType::Vesc).expect("lisp payload");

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
fn erase_command_packets_match_vesc_tool() {
    for bytes in [16_i32, 4096_i32] {
        let payload = bytes.to_be_bytes();
        let expected_tail = payload.to_vec();
        let command = COMM_LISP_ERASE_CODE;
        let packet = build_command_packet(command, &payload);
        assert!(!packet.is_empty(), "command should produce a framed packet");

        let decoded = PacketDecoder::default()
            .push(&packet)
            .expect("valid packet")
            .pop()
            .expect("complete packet");
        assert_eq!(decoded.len(), 5);
        assert_eq!(decoded[0], command);
        assert_eq!(decoded[1..], expected_tail);
    }
}

#[test]
fn ble_uart_writes_are_split_into_vesc_tool_sized_chunks() {
    let packet = [0_u8; 41];
    let chunks = ble_write_chunks(&packet)
        .map(<[u8]>::len)
        .collect::<Vec<_>>();

    // Source: third_party/vesc_tool/bleuart.cpp:134-147
    // BleUart::writeData() sends repeated 20-byte chunks when ATT MTU is 23,
    // or larger writes up to the negotiated CoreBluetooth/ATT MTU payload.
    assert_eq!(chunks, vec![20, 20, 1]);
    assert_eq!(ble_write_chunk_size(0), 20);
    assert_eq!(ble_write_chunk_size(23), 20);
    assert_eq!(ble_write_chunk_size(247), 244);
    assert_eq!(ble_write_chunk_size(1_024), 512);

    let mtu_chunks = ble_write_chunks_for_size(&[0_u8; 395], ble_write_chunk_size(247))
        .map(<[u8]>::len)
        .collect::<Vec<_>>();
    assert_eq!(mtu_chunks, vec![244, 151]);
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
        super::target_progress_label(&crate::loopback::LoopbackTarget::named("VESC BLE UART")),
        "VESC BLE UART"
    );
    assert_eq!(
        super::target_progress_label(&crate::loopback::LoopbackTarget::usb()),
        "USB VESC"
    );
    assert_eq!(
        super::target_progress_label(&crate::loopback::LoopbackTarget::serial_port(
            "/dev/cu.usbmodem303"
        )),
        "/dev/cu.usbmodem303"
    );
}

#[test]
fn recv_packet_until_reports_disconnect_distinctly_from_timeout() {
    let (tx, rx) = mpsc::channel();
    drop(tx);

    let outcome = recv_packet_until(
        &rx,
        &mut PacketDecoder::default(),
        &mut VecDeque::new(),
        &mut 0,
        COMM_FW_VERSION,
        Instant::now() + Duration::from_secs(1),
    )
    .expect_err("closed notification channel should return disconnect error");
    let RetryOutcome::Fatal(error) = outcome else {
        panic!("disconnect must be fatal, got {outcome:?}");
    };
    assert!(error.to_string().contains("disconnected"), "{error}");
}

#[test]
fn disconnect_aborts_retries_on_first_attempt() {
    let (tx, rx) = mpsc::channel();
    drop(tx);
    let mut attempts = 0;

    let error = retry_unless_fatal(WRITE_RETRIES, Duration::ZERO, || {
        attempts += 1;
        recv_packet_until(
            &rx,
            &mut PacketDecoder::default(),
            &mut VecDeque::new(),
            &mut 0,
            COMM_FW_VERSION,
            Instant::now() + Duration::from_secs(1),
        )
    })
    .expect_err("disconnect must abort retries without attempting a second write");

    assert_eq!(attempts, 1);
    assert!(error.to_string().contains("disconnected"), "{error}");
}

#[test]
fn clear_packet_state_drains_stale_notification_bytes() {
    let (tx, rx) = mpsc::channel();
    tx.send(vec![COMM_FW_VERSION, 1])
        .expect("first stale reply");
    tx.send(vec![COMM_FW_VERSION, 2])
        .expect("second stale reply");
    drop(tx);

    drain_response_channel(&rx);

    assert!(rx.try_recv().is_err());
}

#[test]
fn clear_response_state_drops_stale_write_acks_before_next_command() {
    let mut decoder = PacketDecoder::default();
    let stale_packet = build_command_packet(COMM_LISP_WRITE_CODE, &[1, 0, 0, 1, 128]);
    decoder
        .push(&stale_packet[..3])
        .expect("partial stale packet");
    let (tx, rx) = mpsc::channel();
    tx.send(stale_packet.clone())
        .expect("queued stale notification");
    drop(tx);

    let mut unsolicited = VecDeque::new();
    let mut dropped = 0;
    clear_response_state(&mut decoder, &rx, &mut unsolicited, &mut dropped);

    assert!(
        decoder
            .push(&stale_packet[3..])
            .expect("old tail")
            .is_empty()
    );
    assert!(rx.try_recv().is_err());
    assert_eq!(unsolicited, [vec![COMM_LISP_WRITE_CODE, 1, 0, 0, 1, 128]]);
}

#[test]
fn unrelated_packets_do_not_extend_the_response_deadline() {
    let (tx, rx) = mpsc::channel();
    let sender = thread::spawn(move || {
        for _ in 0..100 {
            if tx.send(encode_packet(&[COMM_LISP_SET_RUNNING, 1])).is_err() {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
    });
    let started = Instant::now();

    let outcome = recv_packet_until(
        &rx,
        &mut PacketDecoder::default(),
        &mut VecDeque::new(),
        &mut 0,
        COMM_LISP_ERASE_CODE,
        started + Duration::from_millis(40),
    )
    .expect_err("unrelated packets must not reset the timeout");
    let elapsed = started.elapsed();
    drop(rx);
    sender.join().expect("notification sender");

    let RetryOutcome::Retryable(error) = outcome else {
        panic!("timeout must remain retryable, got {outcome:?}");
    };
    assert!(error.to_string().contains("timed out"));
    assert!(elapsed < Duration::from_millis(250), "elapsed {elapsed:?}");
}

#[test]
fn interleaved_unsolicited_print_frames_are_preserved_around_the_typed_reply() {
    const COMM_PRINT: u8 = 8;
    let (tx, rx) = mpsc::channel();
    let first_print = encode_packet(&[COMM_PRINT, b'f', b'i', b'r', b's', b't', b'\n']);
    let reply = encode_packet(&[COMM_LISP_ERASE_CODE, 1]);
    let second_print = encode_packet(&[COMM_PRINT, b's', b'e', b'c', b'o', b'n', b'd', b'\n']);
    let mut incoming = first_print;
    incoming.extend_from_slice(&reply);
    incoming.extend_from_slice(&second_print);
    tx.send(incoming)
        .expect("interleaved print and reply frames");

    let mut unsolicited = VecDeque::new();
    let mut dropped = 0;
    let received = recv_packet_until(
        &rx,
        &mut PacketDecoder::default(),
        &mut unsolicited,
        &mut dropped,
        COMM_LISP_ERASE_CODE,
        Instant::now() + Duration::from_secs(1),
    )
    .expect("typed reply");

    assert_eq!(received, [COMM_LISP_ERASE_CODE, 1]);
    assert_eq!(dropped, 0);
    assert_eq!(unsolicited.len(), 2);
    let first = unsolicited.pop_front().expect("first print frame");
    let second = unsolicited.pop_front().expect("second print frame");
    assert_eq!(first, [COMM_PRINT, b'f', b'i', b'r', b's', b't', b'\n']);
    assert_eq!(
        second,
        [COMM_PRINT, b's', b'e', b'c', b'o', b'n', b'd', b'\n']
    );
}

#[test]
fn reply_at_an_expired_deadline_is_not_consumed() {
    let (tx, rx) = mpsc::channel();
    let encoded_reply = encode_packet(&[COMM_FW_VERSION, 1]);
    tx.send(encoded_reply.clone()).expect("reply frame");
    let mut decoder = PacketDecoder::default();
    let mut unsolicited = VecDeque::new();
    let mut dropped = 0;

    let outcome = recv_packet_until(
        &rx,
        &mut decoder,
        &mut unsolicited,
        &mut dropped,
        COMM_FW_VERSION,
        Instant::now() - Duration::from_nanos(1),
    )
    .expect_err("a reply beyond the deadline must not satisfy the command");

    assert!(matches!(outcome, RetryOutcome::Retryable(_)));
    assert_eq!(
        rx.try_recv().expect("late frame remains queued"),
        encoded_reply
    );
}

#[test]
fn unsolicited_queue_overflow_evicts_oldest_frames_and_counts_drops() {
    let mut packets = VecDeque::new();
    let mut dropped = 0;

    for index in 0..(super::UNSOLICITED_PACKET_QUEUE_CAPACITY + 2) {
        super::queue_unsolicited_packet(
            &mut packets,
            &mut dropped,
            vec![u8::try_from(index).unwrap()],
        );
    }

    assert_eq!(packets.len(), super::UNSOLICITED_PACKET_QUEUE_CAPACITY);
    assert_eq!(dropped, 2);
    assert_eq!(packets.front(), Some(&vec![2]));
    assert_eq!(packets.back(), Some(&vec![65]));
}

#[test]
fn lisp_set_running_packet_matches_vesc_tool() {
    // Source: third_party/vesc_tool/commands.cpp:2234-2240
    // lispSetRunning() encodes command byte plus int8 running flag.
    let packet = build_command_packet(COMM_LISP_SET_RUNNING, &[1]);
    let decoded = PacketDecoder::default()
        .push(&packet)
        .expect("valid packet")
        .pop()
        .expect("complete packet");

    assert_eq!(decoded, vec![COMM_LISP_SET_RUNNING, 1]);
}

#[test]
fn erase_wait_covers_native_shutdown_and_retries_uncertain_acks() {
    assert_eq!(
        super::ERASE_RESPONSE_TIMEOUT,
        std::time::Duration::from_secs(15)
    );
    assert_eq!(super::ERASE_ATTEMPTS, 2);
}

#[test]
fn write_retry_count_matches_vesc_tool_chunk_uploads() {
    // Source: third_party/vesc_tool/codeloader.cpp:423-432 and 780-789
    // both writeChunk lambdas use int tries = 5.
    assert_eq!(super::WRITE_RETRIES, 5);
}

#[test]
fn package_install_refresh_wait_matches_vesc_tool() {
    // Source: third_party/vesc_tool/codeloader.cpp:1023-1024
    // installVescPackage() sleeps 500 ms before reloadFirmware().
    assert_eq!(
        super::POST_PACKAGE_INSTALL_SETTLE,
        std::time::Duration::from_millis(500)
    );
}

fn fake_usb_port(
    port_name: &str,
    vid: u16,
    pid: u16,
    manufacturer: Option<&str>,
) -> serialport::SerialPortInfo {
    serialport::SerialPortInfo {
        port_name: port_name.to_owned(),
        port_type: serialport::SerialPortType::UsbPort(serialport::UsbPortInfo {
            vid,
            pid,
            serial_number: None,
            manufacturer: manufacturer.map(str::to_owned),
            product: None,
        }),
    }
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
fn select_usb_vesc_port_matches_stm32_and_deduplicates_macos_tty_cu_pairs() {
    let non_vesc = serialport::SerialPortInfo {
        port_name: "/dev/cu.Bluetooth-Incoming-Port".to_owned(),
        port_type: serialport::SerialPortType::Unknown,
    };
    let ftdi = fake_usb_port("/dev/cu.usbserial-10", 0x0403, 0x6001, Some("FTDI"));
    let st_link = fake_usb_port(
        "/dev/cu.usbmodemST1",
        super::STM32_USB_VID,
        0x374b,
        Some("STMicroelectronics"),
    );
    let stm_tty = fake_usb_port(
        "/dev/tty.usbmodem303",
        super::STM32_USB_VID,
        super::STM32_VCP_PID,
        Some("STMicroelectronics"),
    );
    let stm_cu = fake_usb_port(
        "/dev/cu.usbmodem303",
        super::STM32_USB_VID,
        super::STM32_VCP_PID,
        Some("STMicroelectronics"),
    );
    assert_eq!(
        super::select_usb_vesc_port(&[
            non_vesc.clone(),
            ftdi.clone(),
            st_link.clone(),
            stm_tty.clone(),
            stm_cu.clone(),
        ])
        .expect("prefer /dev/cu.* and ignore ST-Link debuggers"),
        "/dev/cu.usbmodem303"
    );

    let linux_acm = fake_usb_port(
        "/dev/ttyACM0",
        super::STM32_USB_VID,
        super::STM32_VCP_PID,
        Some("STMicroelectronics"),
    );
    assert_eq!(
        super::select_usb_vesc_port(&[non_vesc.clone(), st_link.clone(), linux_acm])
            .expect("accept Linux /dev/ttyACM0 without paired /dev/cu.*"),
        "/dev/ttyACM0"
    );

    let esp_cu = fake_usb_port(
        "/dev/cu.usbmodem901",
        super::ESP32_USB_VID,
        super::ESP32_JTAG_PID,
        Some("Espressif"),
    );
    assert_eq!(
        super::select_usb_vesc_port(&[non_vesc.clone(), esp_cu])
            .expect("accept ESP32 USB JTAG serial bridge"),
        "/dev/cu.usbmodem901"
    );

    let second_stm_tty = fake_usb_port(
        "/dev/tty.usbmodem304",
        super::STM32_USB_VID,
        super::STM32_VCP_PID,
        Some("STMicroelectronics"),
    );
    let second_stm_cu = fake_usb_port(
        "/dev/cu.usbmodem304",
        super::STM32_USB_VID,
        super::STM32_VCP_PID,
        Some("STMicroelectronics"),
    );
    let multi_err = super::select_usb_vesc_port(&[stm_tty, stm_cu, second_stm_tty, second_stm_cu])
        .expect_err("multiple controllers must require --port")
        .to_string();
    assert!(multi_err.contains("/dev/cu.usbmodem303"));
    assert!(multi_err.contains("/dev/cu.usbmodem304"));
    assert!(multi_err.contains("--port"));

    let missing_err = super::select_usb_vesc_port(&[non_vesc, ftdi, st_link])
        .expect_err("no matching VESC USB device")
        .to_string();
    assert!(missing_err.contains("no USB VESC serial port found"));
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
    transport.close();

    let (qml_written, lisp_written, running_states) = device.join().expect("fake device");
    assert!(lisp_written.ends_with(&lisp_source));
    assert_eq!(running_states, vec![1]);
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
    let mut session = super::open_serial_stream_session(
        Box::new(ChannelReader::new(rx, Duration::from_millis(10))),
        Box::new(FailingWriter {
            writes: std::sync::Arc::clone(&writes),
        }),
    );
    let first_err = session
        .send_packet_bytes(&[1, 2, 3])
        .expect_err("broken pipe fails write");
    assert!(first_err.to_string().contains("serial write failed"));
    let second_err = session
        .send_packet_bytes(&[1, 2, 3])
        .expect_err("unusable session refuses further writes");
    assert!(second_err.to_string().contains("unusable"));
    assert_eq!(writes.load(std::sync::atomic::Ordering::SeqCst), 1);
    session.close();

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
fn write_serial_packet_handles_partial_writes_would_block_and_deadlines() {
    struct PartialWouldBlockWriter {
        chunks: Vec<u8>,
        step: usize,
    }

    impl std::io::Write for PartialWouldBlockWriter {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.step += 1;
            if self.step == 2 || self.step == 4 {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::WouldBlock,
                    "tty buffer full",
                ));
            }
            let take = buf.len().min(3);
            self.chunks.extend_from_slice(&buf[..take]);
            Ok(take)
        }

        fn flush(&mut self) -> std::io::Result<()> {
            panic!("must not call flush")
        }
    }

    let payload = b"hello-vesc-serial-frame";
    let chunks = {
        let partial = std::sync::Arc::new(std::sync::Mutex::new(PartialWouldBlockWriter {
            chunks: Vec::new(),
            step: 0,
        }));
        struct SharedMock(std::sync::Arc<std::sync::Mutex<PartialWouldBlockWriter>>);
        impl std::io::Write for SharedMock {
            fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
                self.0.lock().expect("lock").write(buf)
            }
            fn flush(&mut self) -> std::io::Result<()> {
                self.0.lock().expect("lock").flush()
            }
        }
        let mut wrapped =
            super::PlainSerialWriter(Box::new(SharedMock(std::sync::Arc::clone(&partial))));
        super::write_serial_packet(&mut wrapped, payload, Duration::from_secs(1))
            .expect("partial writes + WouldBlock complete before deadline");
        partial.lock().expect("lock").chunks.clone()
    };
    assert_eq!(chunks, payload);

    struct StalledWriter {
        partial_once: std::sync::Arc<std::sync::atomic::AtomicBool>,
    }

    impl std::io::Write for StalledWriter {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            if !self
                .partial_once
                .swap(true, std::sync::atomic::Ordering::SeqCst)
            {
                return Ok(buf.len().min(2));
            }
            Err(std::io::Error::new(
                std::io::ErrorKind::TimedOut,
                "write stalled",
            ))
        }

        fn flush(&mut self) -> std::io::Result<()> {
            panic!("must not call flush")
        }
    }

    let partial_once = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let mut stalled = super::PlainSerialWriter(Box::new(StalledWriter {
        partial_once: std::sync::Arc::clone(&partial_once),
    }));
    let timeout_err =
        super::write_serial_packet(&mut stalled, b"123456", Duration::from_millis(15))
            .expect_err("stalled partial write must time out");
    assert!(
        timeout_err
            .to_string()
            .contains("timed out waiting for serial write")
    );
    assert!(partial_once.load(std::sync::atomic::Ordering::SeqCst));

    struct PartialThenErrorWriter {
        partial_once: bool,
    }

    impl std::io::Write for PartialThenErrorWriter {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            if !self.partial_once {
                self.partial_once = true;
                return Ok(buf.len().min(2));
            }
            Err(std::io::Error::new(
                std::io::ErrorKind::BrokenPipe,
                "disconnect mid-frame",
            ))
        }

        fn flush(&mut self) -> std::io::Result<()> {
            panic!("must not call flush")
        }
    }

    let (_tx, rx) = mpsc::channel();
    let mut session = super::open_serial_stream_session(
        Box::new(ChannelReader::new(rx, Duration::from_millis(10))),
        Box::new(PartialThenErrorWriter {
            partial_once: false,
        }),
    );
    let partial_err = session
        .send_packet_bytes(&[1, 2, 3, 4, 5])
        .expect_err("mid-frame error must fail write");
    assert!(partial_err.to_string().contains("serial write failed"));
    let retry_err = session
        .send_packet_bytes(&[1, 2, 3, 4, 5])
        .expect_err("partially written frame must mark session unusable");
    assert!(retry_err.to_string().contains("unusable"));
    session.close();

    struct DeadlineWriter;

    impl std::io::Write for DeadlineWriter {
        fn write(&mut self, _buf: &[u8]) -> std::io::Result<usize> {
            Err(std::io::Error::new(
                std::io::ErrorKind::WouldBlock,
                "stalled",
            ))
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    let mut writer = super::PlainSerialWriter(Box::new(DeadlineWriter));
    assert!(
        super::write_serial_packet(&mut writer, b"abc", Duration::ZERO)
            .expect_err("zero deadline expires immediately")
            .to_string()
            .contains("timed out")
    );
}

#[cfg(unix)]
#[test]
fn enable_nonblocking_serial_sets_o_nonblock_on_unix_fd() {
    use std::os::fd::AsRawFd;

    let (sock, _peer) = std::os::unix::net::UnixStream::pair().expect("unix stream pair");
    super::enable_nonblocking_serial(sock.as_raw_fd()).expect("set O_NONBLOCK");
    let flags = unsafe { libc::fcntl(sock.as_raw_fd(), libc::F_GETFL) };
    assert!(flags >= 0);
    assert_ne!(flags & libc::O_NONBLOCK, 0);
}

#[test]
fn polled_serial_session_yields_idle_reads_to_writes() {
    struct MockPolledPort {
        inbound: std::collections::VecDeque<u8>,
        outbound: Vec<u8>,
        timeouts: std::sync::Arc<std::sync::Mutex<Vec<Duration>>>,
        partial_once: bool,
        fail_zero_read: bool,
    }

    impl std::io::Read for MockPolledPort {
        fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
            assert!(
                !self.fail_zero_read || !self.inbound.is_empty(),
                "must not issue blocking read when bytes_to_read() == 0"
            );
            let mut read = 0;
            while read < buf.len() {
                let Some(byte) = self.inbound.pop_front() else {
                    break;
                };
                buf[read] = byte;
                read += 1;
            }
            Ok(read)
        }
    }

    impl std::io::Write for MockPolledPort {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            if !self.partial_once && buf.len() > 2 {
                self.partial_once = true;
                thread::sleep(Duration::from_millis(25));
                self.outbound.extend_from_slice(&buf[..2]);
                return Ok(2);
            }
            self.outbound.extend_from_slice(buf);
            self.inbound
                .extend(encode_packet(&[COMM_LISP_SET_RUNNING, 1]));
            Ok(buf.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            panic!("must not call flush")
        }
    }

    impl super::PolledSerialPort for MockPolledPort {
        fn bytes_to_read(&self) -> std::io::Result<u32> {
            Ok(u32::try_from(self.inbound.len()).unwrap_or(u32::MAX))
        }

        fn set_timeout(&mut self, timeout: Duration) -> std::io::Result<()> {
            self.timeouts.lock().expect("timeouts").push(timeout);
            Ok(())
        }
    }

    let timeouts = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let mut session = super::open_polled_serial_session(MockPolledPort {
        inbound: std::collections::VecDeque::new(),
        outbound: Vec::new(),
        timeouts: std::sync::Arc::clone(&timeouts),
        partial_once: false,
        fail_zero_read: true,
    });
    thread::sleep(Duration::from_millis(10));
    let started = Instant::now();
    session
        .send_packet_bytes(&encode_packet(&[COMM_LISP_SET_RUNNING, 0]))
        .expect("write does not wait behind idle read");
    assert!(started.elapsed() < Duration::from_millis(200));
    let recorded = timeouts.lock().expect("timeouts").clone();
    assert_eq!(recorded.len(), 2);
    assert!(recorded[1] < recorded[0]);
    let reply = session
        .recv_packet(COMM_LISP_SET_RUNNING, Duration::from_secs(1))
        .expect("polled reader delivers reply packet");
    assert_eq!(reply, vec![COMM_LISP_SET_RUNNING, 1]);
    session.close();
}

#[test]
fn ble_write_timeout_and_reconnect_constants_match_contract() {
    assert_eq!(super::WRITE_CHUNK_TIMEOUT, Duration::from_secs(5));
    assert_eq!(super::WRITE_PACKET_TIMEOUT, Duration::from_secs(15));
    assert_eq!(super::UPLOAD_RECONNECT_ATTEMPTS, 3);
}

#[test]
fn ble_write_diagnostics_distinguishes_timeouts_and_preserves_driver_context() {
    let props =
        btleplug::api::CharPropFlags::WRITE_WITHOUT_RESPONSE | btleplug::api::CharPropFlags::WRITE;
    let chunk_timeout = super::BleWriteDiagnostics {
        kind: super::BleWriteFailureKind::ChunkTimeout {
            timeout: super::WRITE_CHUNK_TIMEOUT,
        },
        mtu: 23,
        chunk_size: 20,
        rx_properties: props,
        write_type: btleplug::api::WriteType::WithoutResponse,
        chunk_idx: 3,
        total_chunks: 26,
        packet_bytes_written: 60,
        packet_len: 518,
        elapsed: Duration::from_millis(5_004),
        connection_state: super::BleConnectionState::Known(true),
    }
    .format_message();
    assert!(chunk_timeout.contains("BLE chunk write timed out"));
    assert!(chunk_timeout.contains("5s"));
    assert!(chunk_timeout.contains("mtu=23"));
    assert!(chunk_timeout.contains("chunk_size=20"));
    assert!(chunk_timeout.contains("WRITE_WITHOUT_RESPONSE"));
    assert!(chunk_timeout.contains("WithoutResponse"));
    assert!(chunk_timeout.contains("chunk_idx=3/26"));
    assert!(chunk_timeout.contains("packet_bytes=60/518"));
    assert!(chunk_timeout.contains("elapsed=5.004s"));
    assert!(chunk_timeout.contains("is_connected=true"));

    let packet_timeout = super::BleWriteDiagnostics {
        kind: super::BleWriteFailureKind::PacketTimeout {
            timeout: super::WRITE_PACKET_TIMEOUT,
        },
        mtu: 247,
        chunk_size: 244,
        rx_properties: btleplug::api::CharPropFlags::WRITE_WITHOUT_RESPONSE,
        write_type: btleplug::api::WriteType::WithoutResponse,
        chunk_idx: 2,
        total_chunks: 3,
        packet_bytes_written: 488,
        packet_len: 518,
        elapsed: Duration::from_millis(15_002),
        connection_state: super::BleConnectionState::Known(false),
    }
    .format_message();
    assert!(packet_timeout.contains("BLE packet write timed out"));
    assert!(packet_timeout.contains("15s"));
    assert!(packet_timeout.contains("mtu=247"));
    assert!(packet_timeout.contains("chunk_size=244"));
    assert!(packet_timeout.contains("chunk_idx=2/3"));
    assert!(packet_timeout.contains("packet_bytes=488/518"));
    assert!(packet_timeout.contains("is_connected=false"));

    let driver_error = super::BleWriteDiagnostics {
        kind: super::BleWriteFailureKind::DriverError(btleplug::Error::NotConnected.to_string()),
        mtu: 247,
        chunk_size: 244,
        rx_properties: props,
        write_type: btleplug::api::WriteType::WithResponse,
        chunk_idx: 0,
        total_chunks: 3,
        packet_bytes_written: 0,
        packet_len: 518,
        elapsed: Duration::from_millis(12),
        connection_state: super::BleConnectionState::CheckTimedOut,
    }
    .format_message();
    assert!(driver_error.contains("Not connected"));
    assert!(driver_error.contains("WithResponse"));
    assert!(driver_error.contains("is_connected=timed_out"));
}

#[test]
fn ble_chunk_write_plan_avoids_corebluetooth_saturation_and_respects_char_props() {
    use btleplug::api::{CharPropFlags, WriteType};

    let both = CharPropFlags::WRITE_WITHOUT_RESPONSE | CharPropFlags::WRITE;
    let only_without_resp = CharPropFlags::WRITE_WITHOUT_RESPONSE;
    let only_write = CharPropFlags::WRITE;

    // High-MTU Apple path with WRITE support uses WithResponse to bypass CoreBluetooth's
    // write_without_response_queue completely.
    for idx in 0..3 {
        let step = super::plan_ble_chunk_write(true, both, idx, 3);
        assert_eq!(step.write_type, WriteType::WithResponse);
        assert_eq!(step.delay_after, Duration::ZERO);
    }

    // Low-MTU Apple path (26 chunks at MTU=23) paces WithoutResponse chunks and inserts
    // periodic WithResponse barriers when WRITE is available.
    let low_mtu_steps: Vec<_> = (0..26)
        .map(|idx| super::plan_ble_chunk_write(true, both, idx, 26))
        .collect();
    for (idx, step) in low_mtu_steps.iter().enumerate() {
        if (idx + 1).is_multiple_of(super::BLE_WITHOUT_RESPONSE_BARRIER_INTERVAL) {
            assert_eq!(step.write_type, WriteType::WithResponse);
            assert_eq!(step.delay_after, Duration::ZERO);
        } else {
            assert_eq!(step.write_type, WriteType::WithoutResponse);
            if idx + 1 < 26 {
                assert!(!step.delay_after.is_zero());
            } else {
                assert_eq!(step.delay_after, Duration::ZERO);
            }
        }
    }

    // Devices advertising only WRITE_WITHOUT_RESPONSE never get WriteType::WithResponse,
    // and still get light inter-chunk pacing on Apple when total_chunks > 1.
    for total in [3_usize, 26_usize] {
        for idx in 0..total {
            let step = super::plan_ble_chunk_write(true, only_without_resp, idx, total);
            assert_eq!(step.write_type, WriteType::WithoutResponse);
            if idx + 1 < total {
                assert!(!step.delay_after.is_zero());
            } else {
                assert_eq!(step.delay_after, Duration::ZERO);
            }
        }
    }
    assert_eq!(
        super::plan_ble_chunk_write(true, only_without_resp, 0, 1),
        super::BleChunkWriteStep {
            write_type: WriteType::WithoutResponse,
            delay_after: Duration::ZERO,
        }
    );

    // Write-only characteristics always use WithResponse.
    assert_eq!(
        super::plan_ble_chunk_write(false, only_write, 0, 26),
        super::BleChunkWriteStep {
            write_type: WriteType::WithResponse,
            delay_after: Duration::ZERO,
        }
    );

    // Non-Apple backends keep unpaced WithoutResponse when supported.
    assert_eq!(
        super::plan_ble_chunk_write(false, both, 0, 26),
        super::BleChunkWriteStep {
            write_type: WriteType::WithoutResponse,
            delay_after: Duration::ZERO,
        }
    );
}

#[derive(Debug, Default)]
struct MockUploadOps {
    written_offsets: Vec<usize>,
    flash_bytes: Vec<u8>,
    bytes_committed: usize,
    reconnect_calls: usize,
    reconnect_logs: Vec<(usize, usize, usize, usize)>,
    fail_writes: std::collections::VecDeque<Result<(), (bool, super::PackageInstallError)>>,
    fail_reconnects: std::collections::VecDeque<Result<(), super::PackageInstallError>>,
}

impl super::ResumableUploadOps for MockUploadOps {
    fn write_chunk(&mut self, command_payload: &[u8]) -> Result<(), super::UploadChunkFailure> {
        let offset = u32::from_be_bytes(command_payload[..4].try_into().expect("offset")) as usize;
        let chunk = &command_payload[4..];
        if let Some(Err((reconnectable, error))) = self.fail_writes.pop_front() {
            return Err(super::UploadChunkFailure {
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

    super::run_resumable_upload(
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

    let err = super::run_resumable_upload(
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

    let reopen_err = super::run_resumable_upload(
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

    let err = super::run_resumable_upload(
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
    let serial_session = super::open_serial_stream_session(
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

#[test]
fn ble_step_timeouts_prevent_unbounded_open_hangs_and_clean_up_connections() {
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_time()
        .build()
        .expect("create runtime");

    runtime.block_on(async {
        let err = super::await_ble_step(
            Duration::from_millis(15),
            "timed out subscribing to BLE TX notifications",
            "failed to subscribe to BLE TX notifications",
            std::future::pending::<Result<(), ()>>(),
        )
        .await
        .expect_err("pending step must time out");
        assert!(
            err.to_string()
                .contains("timed out subscribing to BLE TX notifications"),
            "{err}"
        );

        // Timed-out connect invokes disconnect cleanup without hanging.
        let disconnect_calls = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let disconnect_calls_ref = std::sync::Arc::clone(&disconnect_calls);
        let connect_err = super::run_connect_with_cleanup(
            Duration::from_millis(15),
            Duration::from_millis(15),
            std::future::pending::<Result<(), ()>>(),
            || async { Ok::<_, super::PackageInstallError>(()) },
            || {
                let calls = std::sync::Arc::clone(&disconnect_calls_ref);
                async move {
                    calls.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                    Ok::<(), ()>(())
                }
            },
        )
        .await
        .expect_err("stalled connect must fail on timeout");
        assert!(
            connect_err
                .to_string()
                .contains("timed out connecting to the BLE device"),
            "{connect_err}"
        );
        assert_eq!(
            disconnect_calls.load(std::sync::atomic::Ordering::SeqCst),
            1
        );

        // Timed-out subscribe inside setup also triggers bounded disconnect cleanup,
        // even if disconnect itself stalls.
        let setup_disconnect_calls = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let setup_disconnect_ref = std::sync::Arc::clone(&setup_disconnect_calls);
        let started = Instant::now();
        let setup_err = super::run_connect_with_cleanup(
            Duration::from_millis(20),
            Duration::from_millis(15),
            async { Ok::<(), ()>(()) },
            || async {
                super::await_ble_step(
                    Duration::from_millis(15),
                    "timed out subscribing to BLE TX notifications",
                    "failed to subscribe to BLE TX notifications",
                    std::future::pending::<Result<(), ()>>(),
                )
                .await
            },
            || {
                let calls = std::sync::Arc::clone(&setup_disconnect_ref);
                async move {
                    calls.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                    std::future::pending::<Result<(), ()>>().await
                }
            },
        )
        .await
        .expect_err("stalled subscribe must fail on timeout");
        assert!(
            setup_err
                .to_string()
                .contains("timed out subscribing to BLE TX notifications"),
            "{setup_err}"
        );
        assert_eq!(
            setup_disconnect_calls.load(std::sync::atomic::Ordering::SeqCst),
            1
        );
        assert!(
            started.elapsed() < Duration::from_secs(1),
            "stalled subscribe + disconnect exceeded bound: {:?}",
            started.elapsed()
        );
    });
}
