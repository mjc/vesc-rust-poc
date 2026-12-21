use std::collections::VecDeque;
use std::io::{Read, Write};
use std::num::NonZeroUsize;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use vesc_protocol::can::{CAN_FORWARD_MAX_INNER_LEN, CanNodeId, CanRoute};

use crate::error::{AppDataExchangeError, AppDataReply, VescClientFailure};
use crate::session::{
    FirmwareVersion, FirmwareVersionInfo, HardwareType, RetryOutcome, VescSession,
    clear_response_state, parse_fw_version_info, parse_lisp_stats, parse_simple_ack,
    queue_unsolicited_packet, recv_packet_until, retry_unless_fatal,
};
use crate::uart::{PacketDecoder, build_command_packet, encode_packet};

const COMM_FW_VERSION: u8 = 0;
const COMM_PRINT: u8 = 8;
const COMM_CUSTOM_APP_DATA: u8 = 36;
const COMM_GET_CUSTOM_CONFIG: u8 = 93;
const COMM_LISP_ERASE_CODE: u8 = 132;
const COMM_LISP_SET_RUNNING: u8 = 133;
const COMM_LISP_GET_STATS: u8 = 134;
const UNSOLICITED_CAPACITY: usize = 64;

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
        panic!("serial send_packet_bytes must not call flush()/tcdrain()")
    }
}

struct BrokenPipeReader;

impl Read for BrokenPipeReader {
    fn read(&mut self, _buf: &mut [u8]) -> std::io::Result<usize> {
        Err(std::io::Error::new(
            std::io::ErrorKind::BrokenPipe,
            "device unplugged",
        ))
    }
}

struct FailingWriter {
    writes: Arc<AtomicUsize>,
}

impl Write for FailingWriter {
    fn write(&mut self, _buf: &[u8]) -> std::io::Result<usize> {
        self.writes.fetch_add(1, Ordering::SeqCst);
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
fn parses_fw_version_replies() {
    let mut response = Vec::new();
    response.push(COMM_FW_VERSION);
    response.extend_from_slice(&[75, 15]);
    response.extend_from_slice(b"VESC\0");
    response.extend_from_slice(&[0_u8; 12]);
    response.extend_from_slice(&[0, 0, 1, 0, 0, 0, 1]);

    let short = parse_fw_version_info(&response).expect("firmware info");
    assert_eq!(short.version(), FirmwareVersion::new(75, 15));
    assert_eq!(short.hw_name(), "VESC");
    assert_eq!(short.uuid(), &[0; 12]);
    assert_eq!(short.hw_type(), HardwareType::VescBms);
    assert_eq!(short.custom_config_num(), 0);
    assert_eq!(short.qml_app_flags(), 1);
    assert!(short.has_qml_app());
    assert_eq!(short.qmlui_crc(), None);

    let mut full = Vec::new();
    full.push(COMM_FW_VERSION);
    full.extend_from_slice(&[7, 0]);
    full.extend_from_slice(b"Thor300\0");
    full.extend_from_slice(&[0_u8; 12]);
    full.extend_from_slice(&[0, 0, 0, 1, 1, 0, 1]);
    full.push(0); // nrf_flags
    full.extend_from_slice(b"\0"); // fw_name
    full.extend_from_slice(&0x1234_5678_u32.to_be_bytes());
    let parsed: FirmwareVersionInfo = parse_fw_version_info(&full).expect("full firmware info");
    assert!(parsed.has_qml_app());
    assert_eq!(parsed.major(), 7);
    assert_eq!(parsed.minor(), 0);
    assert_eq!(parsed.hw_name(), "Thor300");
    assert_eq!(parsed.hw_type(), HardwareType::Vesc);
    assert!(parsed.hw_type().is_vesc());
    assert_eq!(parsed.custom_config_num(), 1);
    assert_eq!(parsed.qmlui_crc(), Some(0x1234_5678));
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
fn parse_simple_ack_checks_command_and_flag() {
    assert!(parse_simple_ack(&[COMM_LISP_ERASE_CODE, 1], COMM_LISP_ERASE_CODE).expect("ack"));
    assert!(!parse_simple_ack(&[COMM_LISP_ERASE_CODE, 0], COMM_LISP_ERASE_CODE).expect("nack"));
    assert!(parse_simple_ack(&[COMM_LISP_SET_RUNNING, 1], COMM_LISP_ERASE_CODE).is_err());
    assert!(parse_simple_ack(&[COMM_LISP_ERASE_CODE], COMM_LISP_ERASE_CODE).is_err());
}

#[test]
fn reusable_host_session_routes_typed_replies_and_rejects_bad_ack_and_config_index() {
    struct ClientResponder {
        tx: mpsc::Sender<Vec<u8>>,
        decoder: PacketDecoder,
    }
    impl Write for ClientResponder {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            for packet in self.decoder.push(bytes).expect("decode client request") {
                let Some(command) = packet.first().copied() else {
                    continue;
                };
                let custom_config_index = packet.get(1).copied().unwrap_or_default();
                if command == COMM_LISP_GET_STATS {
                    self.tx
                        .send(
                            encode_packet(&[COMM_PRINT, b'p', b'r', b'i', b'n', b't', b'\n'])
                                .expect("encode"),
                        )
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
                    COMM_GET_CUSTOM_CONFIG => vec![
                        command,
                        if custom_config_index == 3 {
                            2
                        } else {
                            custom_config_index
                        },
                        0xaa,
                        0x55,
                    ],
                    COMM_CUSTOM_APP_DATA => vec![command, 0x12, 0x34],
                    other => panic!("unexpected host client command: {other}"),
                };
                self.tx
                    .send(encode_packet(&reply).expect("encode"))
                    .map_err(|error| std::io::Error::new(std::io::ErrorKind::BrokenPipe, error))?;
            }
            Ok(bytes.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    let (device_tx, host_rx) = mpsc::channel();
    let mut session = VescSession::from_stream(
        Box::new(ChannelReader::new(host_rx, Duration::from_millis(10))),
        Box::new(ClientResponder {
            tx: device_tx,
            decoder: PacketDecoder::default(),
        }),
    );

    assert!((session.lisp_stats().expect("Lisp stats").cpu_usage() - 10.0).abs() < f32::EPSILON);
    assert_eq!(
        session
            .receive_unsolicited_packet(Duration::ZERO)
            .expect("queued print frame"),
        Some(vec![COMM_PRINT, b'p', b'r', b'i', b'n', b't', b'\n'])
    );
    session.lisp_set_running(true).expect("positive Lisp ACK");
    assert_eq!(
        session
            .custom_config_bytes(0)
            .expect("default custom-config index"),
        [0xaa, 0x55]
    );
    assert_eq!(
        session
            .custom_config_bytes(2)
            .expect("matching custom-config index"),
        [0xaa, 0x55]
    );
    let mismatched = session
        .custom_config_bytes(3)
        .expect_err("mismatched custom-config index must fail");
    assert_eq!(mismatched.step(), VescClientFailure::ProtocolDecode);
    let rejected = session
        .lisp_erase()
        .expect_err("negative Lisp ACK must fail");
    assert_eq!(rejected.step(), VescClientFailure::ProtocolDecode);
    assert_eq!(
        session.app_data_exchange(&[0xaa]).expect("app-data reply"),
        [0x12, 0x34]
    );
    session.disconnect().expect("close serial session");
}

#[test]
fn in_memory_serial_session_firmware_identity_confirm_and_app_data_round_trip() {
    let (host_to_dev_tx, host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();

    let device = thread::spawn(move || {
        let mut decoder = PacketDecoder::default();
        let mut fw_requests = 0_usize;
        while let Ok(bytes) = host_to_dev_rx.recv() {
            for packet in decoder.push(&bytes).expect("host wire packet") {
                match packet.first().copied() {
                    Some(COMM_FW_VERSION) => {
                        fw_requests += 1;
                        let mut fw = vec![COMM_FW_VERSION, 7, 0];
                        fw.extend_from_slice(b"VESC\0");
                        fw.extend_from_slice(&[0_u8; 12]);
                        fw.extend_from_slice(&[0, 0, 0, 0, 0, 0, 1]);
                        let _ = dev_to_host_tx.send(encode_packet(&fw).expect("encode"));
                    }
                    Some(COMM_CUSTOM_APP_DATA) => {
                        let mut reply = vec![COMM_CUSTOM_APP_DATA, 0xde, 0xad];
                        reply.extend_from_slice(&packet[1..]);
                        let _ = dev_to_host_tx.send(encode_packet(&reply).expect("encode"));
                    }
                    Some(0xc8) => {
                        let mut reply = vec![0xc9, 0xaa];
                        reply.extend_from_slice(&packet[1..]);
                        let _ = dev_to_host_tx.send(encode_packet(&reply).expect("encode"));
                    }
                    other => panic!("unexpected packet command: {other:?}"),
                }
            }
        }
        fw_requests
    });

    let mut session = VescSession::from_stream(
        Box::new(ChannelReader::new(
            dev_to_host_rx,
            Duration::from_millis(10),
        )),
        Box::new(ChannelWriter { tx: host_to_dev_tx }),
    );
    assert!(!session.is_ble());
    assert_eq!(session.ble_mtu(), None);
    assert_eq!(session.transport_chunk_summary(), "USB serial");
    assert!(session.cached_firmware_version().is_none());

    let fw = session.firmware_version().expect("fw identity query");
    assert_eq!(fw.version(), FirmwareVersion::new(7, 0));
    assert_eq!(session.cached_firmware_version(), Some(&fw));
    let confirmed_fw = session.confirm_fw_version().expect("fw confirm");
    assert_eq!(confirmed_fw.version(), FirmwareVersion::new(7, 0));
    assert_eq!(
        session
            .raw_command_exchange(0xc8, &[1, 2], 0xc9, Duration::from_millis(100))
            .expect("raw command exchange"),
        vec![0xc9, 0xaa, 1, 2]
    );
    assert_eq!(
        session.app_data_exchange(&[1, 2]).expect("app data"),
        vec![0xde, 0xad, 1, 2]
    );
    session.disconnect().expect("close session");

    assert_eq!(device.join().expect("fake device"), 2);
}

#[test]
fn forwarded_session_routes_commands_and_decodes_unwrapped_replies() {
    let mut firmware = vec![0, 7, 1];
    firmware.extend_from_slice(b"Board\0");
    firmware.extend_from_slice(&[0; 19]);
    let mut session = scripted_session([
        (vec![34, 42, 0], firmware),
        (vec![34, 42, 133, 1], vec![133, 1]),
        (vec![34, 42, 200, 1, 2], vec![201, 3]),
        (vec![34, 42, 36, 4], vec![36, 5, 6]),
        (vec![133, 0], vec![133, 1]),
    ]);
    assert_eq!(session.can_route(), CanRoute::Local);
    session.set_can_route(CanRoute::Forwarded(CanNodeId::try_new(42).expect("id")));
    let info = session.firmware_version().expect("firmware reply");
    assert_eq!(info.hw_name(), "Board");
    assert_eq!(session.cached_firmware_version(), Some(&info));
    session.lisp_set_running(true).expect("forwarded ACK");
    assert_eq!(
        session
            .raw_command_exchange(200, &[1, 2], 201, Duration::from_secs(1))
            .expect("raw reply"),
        [201, 3]
    );
    assert_eq!(session.app_data_exchange(&[4]).expect("app data"), [5, 6]);
    session.set_can_route(CanRoute::Local);
    assert!(session.cached_firmware_version().is_none());
    session.lisp_set_running(false).expect("local ACK");
    session.disconnect().expect("disconnect");
}

fn scripted_session(script: impl IntoIterator<Item = (Vec<u8>, Vec<u8>)>) -> VescSession {
    struct Responder {
        tx: mpsc::Sender<Vec<u8>>,
        script: VecDeque<(Vec<u8>, Vec<u8>)>,
    }

    impl Write for Responder {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            let (expected, reply) = self.script.pop_front().expect("unexpected write");
            assert_eq!(bytes, encode_packet(&expected).expect("encode request"));
            self.tx
                .send(encode_packet(&reply).expect("encode reply"))
                .expect("connected");
            Ok(bytes.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    let (tx, rx) = mpsc::channel();
    VescSession::from_stream(
        Box::new(ChannelReader::new(rx, Duration::from_millis(10))),
        Box::new(Responder {
            tx,
            script: script.into_iter().collect(),
        }),
    )
}

#[test]
fn can_forwarding_checks_inner_length_and_ping_before_writing() {
    let (tx, rx) = mpsc::channel();
    let (_device, replies) = mpsc::channel();
    let mut session = VescSession::from_stream(
        Box::new(ChannelReader::new(replies, Duration::from_millis(10))),
        Box::new(ChannelWriter { tx }),
    )
    .with_can_route(CanRoute::Forwarded(CanNodeId::MIN));
    let too_long = [1; CAN_FORWARD_MAX_INNER_LEN];
    for error in [
        session
            .send_command_bytes(36, &too_long)
            .expect_err("511 bytes"),
        session
            .send_command_bytes(62, &[])
            .expect_err("local ping only"),
    ] {
        assert_eq!(error.step(), VescClientFailure::ProtocolDecode);
    }
    assert_eq!(rx.try_recv(), Err(mpsc::TryRecvError::Empty));
    assert!(!session.is_unusable());
    let max_payload = &too_long[1..];
    session
        .send_command_bytes(36, max_payload)
        .expect("510 bytes");
    let mut expected = vec![34, 0, 36];
    expected.extend_from_slice(max_payload);
    assert_eq!(
        rx.try_recv().expect("one write"),
        encode_packet(&expected).expect("frame")
    );
    session.set_can_route(CanRoute::Local);
    session
        .send_command_bytes(36, &too_long)
        .expect("local command");
    assert_eq!(
        rx.try_recv().expect("local write"),
        build_command_packet(36, &too_long).expect("local frame")
    );
    session.disconnect().expect("disconnect");
}

#[test]
fn ping_can_always_uses_bridge_and_preserves_active_route() {
    let route = CanRoute::Forwarded(CanNodeId::MAX);
    let mut session = scripted_session([
        (vec![62], vec![62]),
        (vec![62], vec![62, 7, 42]),
        (vec![62], vec![62, 42, 7, 42]),
        (vec![62], vec![62, 255]),
        (vec![34, 254, 133, 1], vec![133, 1]),
    ])
    .with_can_route(route);
    assert_eq!(session.ping_can().expect("no responders"), []);
    let first = CanNodeId::try_new(7).expect("id");
    let second = CanNodeId::try_new(42).expect("id");
    assert_eq!(session.ping_can().expect("responders"), [first, second]);
    assert_eq!(
        session.ping_can().expect("wire order"),
        [second, first, second]
    );
    assert_eq!(
        session.ping_can().expect_err("broadcast id").step(),
        VescClientFailure::ProtocolDecode
    );
    assert_eq!(session.can_route(), route);
    session
        .lisp_set_running(true)
        .expect("forwarding still active");
    session.disconnect().expect("disconnect");
}

#[test]
fn raw_command_timeout_does_not_retry_the_request() {
    let (host_to_dev_tx, host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (_dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();

    let device = thread::spawn(move || {
        let mut decoder = PacketDecoder::default();
        let mut requests = 0;
        while let Ok(bytes) = host_to_dev_rx.recv() {
            requests += decoder.push(&bytes).expect("host wire packet").len();
        }
        requests
    });

    let mut session = VescSession::from_stream(
        Box::new(ChannelReader::new(dev_to_host_rx, Duration::from_millis(2))),
        Box::new(ChannelWriter { tx: host_to_dev_tx }),
    );
    let error = session
        .raw_command_exchange(0xc8, &[1], 0xc9, Duration::from_millis(5))
        .expect_err("missing raw reply must time out");
    assert_eq!(error.step(), VescClientFailure::ReplyTimeout);
    session.disconnect().expect("close serial session");
    assert_eq!(device.join().expect("fake device"), 1);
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
    assert_eq!(error.step(), VescClientFailure::Disconnect);
    assert!(error.to_string().contains("disconnected"), "{error}");
}

#[test]
fn disconnect_aborts_retries_on_first_attempt() {
    let (tx, rx) = mpsc::channel();
    drop(tx);
    let mut attempts = 0;

    let error = retry_unless_fatal(NonZeroUsize::new(5).expect("5"), Duration::ZERO, || {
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
    assert_eq!(error.step(), VescClientFailure::Disconnect);
    assert!(error.to_string().contains("disconnected"), "{error}");
}

#[test]
fn clear_response_state_drops_partial_frames_and_queues_complete_stale_packets() {
    let mut decoder = PacketDecoder::default();
    let stale_packet = build_command_packet(COMM_LISP_SET_RUNNING, &[1]).expect("encode");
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

    let stale = decoder.push(&stale_packet[3..]).expect("old tail");
    assert!(stale.is_empty(), "expected dropped tail, got {stale:?}");
    assert!(rx.try_recv().is_err());
    assert_eq!(unsolicited, [vec![COMM_LISP_SET_RUNNING, 1]]);
}

#[test]
fn unrelated_packets_do_not_extend_the_response_deadline() {
    let (tx, rx) = mpsc::channel();
    let sender = thread::spawn(move || {
        for _ in 0..100 {
            if tx
                .send(encode_packet(&[COMM_LISP_SET_RUNNING, 1]).expect("encode"))
                .is_err()
            {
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
    assert_eq!(error.step(), VescClientFailure::ReplyTimeout);
    assert!(error.to_string().contains("timed out"));
    assert!(elapsed < Duration::from_millis(250), "elapsed {elapsed:?}");
}

#[test]
fn interleaved_unsolicited_print_frames_are_preserved_around_the_typed_reply() {
    let (tx, rx) = mpsc::channel();
    let first_print =
        encode_packet(&[COMM_PRINT, b'f', b'i', b'r', b's', b't', b'\n']).expect("encode");
    let reply = encode_packet(&[COMM_LISP_ERASE_CODE, 1]).expect("encode");
    let second_print =
        encode_packet(&[COMM_PRINT, b's', b'e', b'c', b'o', b'n', b'd', b'\n']).expect("encode");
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
    let encoded_reply = encode_packet(&[COMM_FW_VERSION, 1]).expect("encode");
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
        Instant::now()
            .checked_sub(Duration::from_nanos(1))
            .expect("past deadline"),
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

    for index in 0..(UNSOLICITED_CAPACITY + 2) {
        queue_unsolicited_packet(
            &mut packets,
            &mut dropped,
            vec![u8::try_from(index).expect("index fits u8")],
        );
    }

    assert_eq!(packets.len(), UNSOLICITED_CAPACITY);
    assert_eq!(dropped, 2);
    assert_eq!(packets.front(), Some(&vec![2]));
    assert_eq!(packets.back(), Some(&vec![65]));
}

#[test]
fn serial_disconnect_and_write_failure_abort_and_mark_session_unusable() {
    let (host_to_dev_tx, _host_to_dev_rx) = mpsc::channel();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel();
    drop(dev_to_host_tx);

    let mut eof_session = VescSession::from_stream(
        Box::new(ChannelReader::new(
            dev_to_host_rx,
            Duration::from_millis(10),
        )),
        Box::new(ChannelWriter { tx: host_to_dev_tx }),
    );
    let eof_err = eof_session
        .app_data_exchange(&[1, 2])
        .expect_err("EOF disconnect must fail");
    assert_eq!(eof_err.step(), VescClientFailure::Disconnect);
    assert!(eof_session.is_unusable());
    eof_session.disconnect().expect("close eof session");

    let writes = Arc::new(AtomicUsize::new(0));
    let (_tx, rx) = mpsc::channel();
    let mut failing_session = VescSession::from_stream(
        Box::new(ChannelReader::new(rx, Duration::from_millis(10))),
        Box::new(FailingWriter {
            writes: Arc::clone(&writes),
        }),
    );
    let first_err = failing_session
        .send_packet_bytes(&[1, 2, 3])
        .expect_err("broken pipe fails write");
    assert_eq!(first_err.step(), VescClientFailure::Write);
    assert!(first_err.to_string().contains("serial write failed"));
    assert!(failing_session.is_unusable());
    let second_err = failing_session
        .send_packet_bytes(&[1, 2, 3])
        .expect_err("unusable session refuses further writes");
    assert_eq!(second_err.step(), VescClientFailure::Write);
    assert!(second_err.to_string().contains("unusable"));
    assert_eq!(writes.load(Ordering::SeqCst), 1);
    failing_session.disconnect().expect("close failing session");

    let (io_err_tx, _io_err_rx) = mpsc::channel();
    let mut io_err_session = VescSession::from_stream(
        Box::new(BrokenPipeReader),
        Box::new(ChannelWriter { tx: io_err_tx }),
    );
    let io_err = io_err_session
        .receive_command_packet(COMM_FW_VERSION, Duration::from_secs(1))
        .expect_err("BrokenPipe disconnect must fail");
    assert_eq!(io_err.step(), VescClientFailure::Disconnect);
    assert!(io_err.to_string().contains("disconnected"));
    assert!(io_err_session.is_unusable());
    let unusable_cmd = io_err_session
        .receive_command_packet(COMM_FW_VERSION, Duration::from_secs(1))
        .expect_err("unusable session rejects receive_command_packet");
    assert_eq!(unusable_cmd.step(), VescClientFailure::Disconnect);
    let unusable_unsolicited = io_err_session
        .receive_unsolicited_packet(Duration::from_secs(1))
        .expect_err("unusable session rejects receive_unsolicited_packet");
    assert_eq!(unusable_unsolicited.step(), VescClientFailure::Disconnect);
    let unusable_app = io_err_session
        .receive_app_data_with::<(), ()>(Duration::from_secs(1), |_| AppDataReply::Ignore)
        .expect_err("unusable session rejects receive_app_data_with");
    assert!(matches!(
        unusable_app,
        AppDataExchangeError::Client(err) if err.step() == VescClientFailure::Disconnect
    ));
    io_err_session.disconnect().expect("close broken session");
}

#[test]
fn large_timeouts_do_not_panic_and_error_source_chains_client_error() {
    use std::error::Error as _;

    let err = AppDataExchangeError::<&'static str>::Client(crate::error::VescClientError::new(
        VescClientFailure::ReplyTimeout,
        "timed out",
    ));
    assert!(err.source().is_some());
    assert!(
        AppDataExchangeError::<&'static str>::Rejected("bad")
            .source()
            .is_none()
    );

    let (host_to_dev_tx, _host_to_dev_rx) = mpsc::channel();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel();
    dev_to_host_tx
        .send(encode_packet(&[COMM_CUSTOM_APP_DATA, 0x2a]).expect("encode"))
        .expect("send reply");
    let mut session = VescSession::from_stream(
        Box::new(ChannelReader::new(
            dev_to_host_rx,
            Duration::from_millis(10),
        )),
        Box::new(ChannelWriter { tx: host_to_dev_tx }),
    );
    let decoded = session
        .receive_app_data_with(Duration::MAX, |payload| {
            AppDataReply::<Vec<u8>, ()>::Match(payload.to_vec())
        })
        .expect("Duration::MAX should not panic");
    assert_eq!(decoded, [0x2a]);
    session.disconnect().expect("close");
}

#[test]
fn app_data_classifier_matches_expected_frame_and_queues_ignored_and_non_app_data_traffic() {
    let (host_to_dev_tx, host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();

    let device = thread::spawn(move || {
        let mut decoder = PacketDecoder::default();
        while let Ok(bytes) = host_to_dev_rx.recv() {
            for packet in decoder.push(&bytes).expect("host wire packet") {
                if packet.first().copied() == Some(COMM_CUSTOM_APP_DATA) {
                    let mut combined = encode_packet(&[COMM_PRINT, b'l', b'o', b'g']).expect("enc");
                    combined.extend_from_slice(
                        &encode_packet(&[COMM_CUSTOM_APP_DATA, b'O', b'T', b'H', b'E', b'R'])
                            .expect("enc"),
                    );
                    combined.extend_from_slice(
                        &encode_packet(&[COMM_CUSTOM_APP_DATA, b'P', b'K', b'G', 0x01, 0x2a])
                            .expect("enc"),
                    );
                    combined.extend_from_slice(
                        &encode_packet(&[COMM_PRINT, b't', b'a', b'i', b'l']).expect("enc"),
                    );
                    let _ = dev_to_host_tx.send(combined);
                }
            }
        }
    });

    let mut session = VescSession::from_stream(
        Box::new(ChannelReader::new(
            dev_to_host_rx,
            Duration::from_millis(10),
        )),
        Box::new(ChannelWriter { tx: host_to_dev_tx }),
    );

    let decoded = session
        .app_data_exchange_with(b"PKG\x01", Duration::from_secs(1), |payload| match payload
            .strip_prefix(b"PKG")
        {
            Some([0x01, val]) => AppDataReply::<u8, &'static str>::Match(*val),
            Some(_) => AppDataReply::Reject("unexpected pkg reply"),
            None => AppDataReply::Ignore,
        })
        .expect("matching classified reply");
    assert_eq!(decoded, 0x2a);
    assert_eq!(session.dropped_unsolicited_packets(), 0);

    assert_eq!(
        session
            .receive_unsolicited_packet(Duration::ZERO)
            .expect("first print"),
        Some(vec![COMM_PRINT, b'l', b'o', b'g'])
    );
    assert_eq!(
        session
            .receive_unsolicited_packet(Duration::ZERO)
            .expect("ignored app-data"),
        Some(vec![COMM_CUSTOM_APP_DATA, b'O', b'T', b'H', b'E', b'R'])
    );
    assert_eq!(
        session
            .receive_unsolicited_packet(Duration::ZERO)
            .expect("trailing print"),
        Some(vec![COMM_PRINT, b't', b'a', b'i', b'l'])
    );
    assert_eq!(
        session
            .receive_unsolicited_packet(Duration::ZERO)
            .expect("queue empty"),
        None
    );

    session.disconnect().expect("close");
    device.join().expect("device thread");
}

#[test]
fn app_data_classifier_reject_stops_immediately_without_queuing_rejected_frame() {
    let (host_to_dev_tx, host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();

    let device = thread::spawn(move || {
        let mut decoder = PacketDecoder::default();
        while let Ok(bytes) = host_to_dev_rx.recv() {
            for packet in decoder.push(&bytes).expect("host wire packet") {
                if packet.first().copied() == Some(COMM_CUSTOM_APP_DATA) {
                    let mut combined =
                        encode_packet(&[COMM_CUSTOM_APP_DATA, b'P', b'K', b'G', 0xff])
                            .expect("enc");
                    combined.extend_from_slice(
                        &encode_packet(&[COMM_PRINT, b'a', b'f', b't', b'e', b'r']).expect("enc"),
                    );
                    let _ = dev_to_host_tx.send(combined);
                }
            }
        }
    });

    let mut session = VescSession::from_stream(
        Box::new(ChannelReader::new(
            dev_to_host_rx,
            Duration::from_millis(10),
        )),
        Box::new(ChannelWriter { tx: host_to_dev_tx }),
    );

    let started = Instant::now();
    let err = session
        .app_data_exchange_with(b"PKG\x01", Duration::from_secs(5), |payload| match payload
            .strip_prefix(b"PKG")
        {
            Some([0x01, val]) => AppDataReply::Match(*val),
            Some(_) => AppDataReply::Reject("stale or malformed reply"),
            None => AppDataReply::Ignore,
        })
        .expect_err("classifier reject must abort wait immediately");
    assert!(
        started.elapsed() < Duration::from_millis(500),
        "reject should not wait for full timeout"
    );
    assert_eq!(
        err,
        AppDataExchangeError::Rejected("stale or malformed reply")
    );
    assert_eq!(
        session
            .receive_unsolicited_packet(Duration::ZERO)
            .expect("trailing print preserved"),
        Some(vec![COMM_PRINT, b'a', b'f', b't', b'e', b'r'])
    );
    assert_eq!(
        session
            .receive_unsolicited_packet(Duration::ZERO)
            .expect("rejected frame was not queued"),
        None
    );

    session.disconnect().expect("close");
    device.join().expect("device thread");
}

#[test]
fn app_data_classifier_ignored_traffic_does_not_extend_deadline_and_drains_stale_frames() {
    let (host_to_dev_tx, _host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();

    // Pre-load a stale matching-looking frame before calling app_data_exchange_with.
    dev_to_host_tx
        .send(encode_packet(&[COMM_CUSTOM_APP_DATA, b'P', b'K', b'G', 0x01, 0x99]).expect("enc"))
        .expect("preload stale");
    // Give the reader thread a moment to pull the preloaded frame onto the session channel.
    thread::sleep(Duration::from_millis(15));

    let flood_tx = dev_to_host_tx.clone();
    let flooder = thread::spawn(move || {
        for index in 0..80_u8 {
            if flood_tx
                .send(encode_packet(&[COMM_CUSTOM_APP_DATA, b'N', b'O', b'P', index]).expect("enc"))
                .is_err()
            {
                break;
            }
            thread::sleep(Duration::from_millis(2));
        }
    });

    let mut session = VescSession::from_stream(
        Box::new(ChannelReader::new(
            dev_to_host_rx,
            Duration::from_millis(10),
        )),
        Box::new(ChannelWriter { tx: host_to_dev_tx }),
    );
    thread::sleep(Duration::from_millis(20));

    let started = Instant::now();
    let err = session
        .app_data_exchange_with(
            b"PKG\x01",
            Duration::from_millis(50),
            |payload| match payload.strip_prefix(b"PKG") {
                Some([0x01, val]) => AppDataReply::<u8, &'static str>::Match(*val),
                Some(_) => AppDataReply::Reject("bad"),
                None => AppDataReply::Ignore,
            },
        )
        .expect_err("stale preloaded frame must be drained and ignored traffic must time out");
    let elapsed = started.elapsed();
    let AppDataExchangeError::Client(client_err) = err else {
        panic!("expected ReplyTimeout client error, got {err:?}");
    };
    assert_eq!(client_err.step(), VescClientFailure::ReplyTimeout);
    assert!(elapsed < Duration::from_millis(300), "elapsed {elapsed:?}");

    drop(dev_to_host_tx);
    session.disconnect().expect("close");
    flooder.join().expect("flooder");
}

#[test]
fn app_data_classifier_reports_disconnect_and_marks_session_unusable() {
    let (host_to_dev_tx, _host_to_dev_rx) = mpsc::channel::<Vec<u8>>();
    let (dev_to_host_tx, dev_to_host_rx) = mpsc::channel::<Vec<u8>>();
    drop(dev_to_host_tx);

    let mut session = VescSession::from_stream(
        Box::new(ChannelReader::new(
            dev_to_host_rx,
            Duration::from_millis(10),
        )),
        Box::new(ChannelWriter { tx: host_to_dev_tx }),
    );

    let err = session
        .receive_app_data_with(Duration::from_secs(1), |_| {
            AppDataReply::<(), &'static str>::Ignore
        })
        .expect_err("disconnect must fail");
    let AppDataExchangeError::Client(client_err) = err else {
        panic!("expected Disconnect client error, got {err:?}");
    };
    assert_eq!(client_err.step(), VescClientFailure::Disconnect);
    assert!(session.is_unusable());
    session.disconnect().expect("close");
}

#[test]
fn ble_disconnect_from_sync_caller_preserves_success_error_and_timeout() {
    use crate::session::disconnect_ble;
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(1)
        .enable_time()
        .build()
        .unwrap();
    let handle = runtime.handle();
    let timeout = Duration::from_secs(1);
    disconnect_ble(handle, timeout, std::future::ready(Ok(()))).unwrap();
    let error = disconnect_ble(
        handle,
        timeout,
        std::future::ready(Err(btleplug::Error::NotConnected)),
    )
    .unwrap_err();
    assert_eq!(error.step(), VescClientFailure::Disconnect);
    assert_eq!(error.detail(), btleplug::Error::NotConnected.to_string());
    let timeout = disconnect_ble(handle, Duration::ZERO, std::future::pending()).unwrap_err();
    assert_eq!(timeout.step(), VescClientFailure::Disconnect);
    assert_eq!(timeout.detail(), "timed out disconnecting BLE peripheral");
}
