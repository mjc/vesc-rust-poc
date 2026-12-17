//! USB serial port discovery, nonblocking framing I/O, and reader thread lifecycle.

use std::io::{ErrorKind, Read, Write};
use std::sync::Arc;
#[cfg(any(not(unix), test))]
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use serialport::{
    ClearBuffer, DataBits, FlowControl, Parity, SerialPortInfo, SerialPortType, StopBits,
};

use crate::discovery::{DiscoveredDevice, DiscoveryTransport};
use crate::error::{VescClientError, VescClientFailure};
use crate::session::{SessionLink, VescSession};
use crate::target::LoopbackTarget;

const SERIAL_BAUD_RATE: u32 = 115_200;
#[cfg(unix)]
const SERIAL_READ_TIMEOUT: Duration = Duration::from_millis(100);
pub(crate) const SERIAL_WRITE_TIMEOUT: Duration = Duration::from_secs(8);
const STM32_USB_VID: u16 = 0x0483;
const STM32_VCP_PID: u16 = 0x5740;
const ESP32_USB_VID: u16 = 0x303a;
const ESP32_JTAG_PID: u16 = 0x1001;

pub(crate) trait SerialPacketWriter: Send {
    fn write_chunk(&mut self, buf: &[u8], remaining: Duration) -> std::io::Result<usize>;
}

pub(crate) struct PlainSerialWriter(pub(crate) Box<dyn Write + Send>);

impl SerialPacketWriter for PlainSerialWriter {
    fn write_chunk(&mut self, buf: &[u8], _remaining: Duration) -> std::io::Result<usize> {
        self.0.write(buf)
    }
}

pub(crate) struct SerialLink {
    pub(crate) writer: Option<Box<dyn SerialPacketWriter>>,
    stop_reader: Arc<AtomicBool>,
    reader_thread: Option<thread::JoinHandle<()>>,
}

impl SerialLink {
    pub(crate) fn shutdown(&mut self) {
        self.stop_reader.store(true, Ordering::Release);
        self.writer.take();
        if let Some(handle) = self.reader_thread.take() {
            let _ = handle.join();
        }
    }
}

impl Drop for SerialLink {
    fn drop(&mut self) {
        self.shutdown();
    }
}

impl std::fmt::Debug for SerialLink {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SerialLink")
            .field("writer_open", &self.writer.is_some())
            .field("stop_requested", &self.stop_reader.load(Ordering::Relaxed))
            .field("reader_running", &self.reader_thread.is_some())
            .finish()
    }
}

fn is_vesc_usb_port(info: &SerialPortInfo) -> bool {
    let SerialPortType::UsbPort(usb) = &info.port_type else {
        return false;
    };
    (usb.vid == STM32_USB_VID && usb.pid == STM32_VCP_PID)
        || (usb.vid == ESP32_USB_VID && usb.pid == ESP32_JTAG_PID)
}

fn is_transient_io_error(kind: ErrorKind) -> bool {
    kind == ErrorKind::WouldBlock || kind == ErrorKind::TimedOut || kind == ErrorKind::Interrupted
}

fn should_pause_after_io_error(kind: ErrorKind) -> bool {
    kind == ErrorKind::WouldBlock || kind == ErrorKind::TimedOut
}

fn deduplicated_vesc_ports(ports: &[SerialPortInfo]) -> Vec<&SerialPortInfo> {
    let candidates: Vec<&SerialPortInfo> =
        ports.iter().filter(|info| is_vesc_usb_port(info)).collect();
    // macOS exposes each USB CDC interface as both /dev/cu.* and /dev/tty.*.
    // Prefer /dev/cu.* so auto-detection stays unambiguous for one device and avoids DCD waits.
    let mut selected: Vec<&SerialPortInfo> = candidates
        .iter()
        .copied()
        .filter(|info| {
            !info
                .port_name
                .strip_prefix("/dev/tty.")
                .is_some_and(|suffix| {
                    candidates
                        .iter()
                        .any(|other| other.port_name.strip_prefix("/dev/cu.") == Some(suffix))
                })
        })
        .collect();
    selected.sort_by(|left, right| left.port_name.cmp(&right.port_name));
    selected
}

pub(crate) fn discovered_usb_ports(ports: &[SerialPortInfo]) -> Vec<DiscoveredDevice> {
    deduplicated_vesc_ports(ports)
        .into_iter()
        .map(|info| {
            DiscoveredDevice::new(
                DiscoveryTransport::UsbSerial,
                Some(info.port_name.clone()),
                info.port_name.clone(),
                None,
                true,
            )
        })
        .collect()
}

pub(crate) fn select_usb_vesc_port(ports: &[SerialPortInfo]) -> Result<String, VescClientError> {
    let selected: Vec<&str> = deduplicated_vesc_ports(ports)
        .into_iter()
        .map(|info| info.port_name.as_str())
        .collect();
    match selected.as_slice() {
        [] => Err(VescClientError::new(
            VescClientFailure::Connect,
            "no USB VESC serial port found (pass --port <PATH> to specify a serial device)",
        )),
        [port] => Ok((*port).to_owned()),
        many => Err(VescClientError::new(
            VescClientFailure::Connect,
            format!(
                "multiple USB VESC serial ports found ({}); pass --port <PATH> to select one",
                many.join(", ")
            ),
        )),
    }
}

fn discover_usb_vesc_port() -> Result<String, VescClientError> {
    let ports = serialport::available_ports().map_err(|error| {
        VescClientError::new(
            VescClientFailure::Discovery,
            format!("failed to enumerate serial ports: {error}"),
        )
    })?;
    select_usb_vesc_port(&ports)
}

pub(crate) fn write_serial_packet(
    writer: &mut dyn SerialPacketWriter,
    packet: &[u8],
    timeout: Duration,
) -> Result<(), VescClientError> {
    let mut written = 0;
    let deadline = Instant::now().checked_add(timeout);
    while written < packet.len() {
        let remaining = match deadline {
            Some(deadline) => {
                let remaining = deadline.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    return Err(VescClientError::new(
                        VescClientFailure::Write,
                        "timed out waiting for serial write",
                    ));
                }
                remaining
            }
            None => timeout,
        };
        let Some(slice) = packet.get(written..) else {
            break;
        };
        match writer.write_chunk(slice, remaining) {
            Ok(0) => {
                if deadline.is_some_and(|deadline| Instant::now() >= deadline) {
                    return Err(VescClientError::new(
                        VescClientFailure::Write,
                        "timed out waiting for serial write",
                    ));
                }
                return Err(VescClientError::new(
                    VescClientFailure::Write,
                    "serial write closed unexpectedly",
                ));
            }
            Ok(count) => written += count,
            Err(error) if is_transient_io_error(error.kind()) => {
                if deadline.is_some_and(|deadline| Instant::now() >= deadline) {
                    return Err(VescClientError::new(
                        VescClientFailure::Write,
                        "timed out waiting for serial write",
                    ));
                }
                if should_pause_after_io_error(error.kind()) {
                    thread::sleep(Duration::from_millis(2));
                }
            }
            Err(error) => {
                return Err(VescClientError::new(
                    VescClientFailure::Write,
                    format!("serial write failed: {error}"),
                ));
            }
        }
    }
    Ok(())
}

#[cfg(unix)]
pub(crate) fn enable_nonblocking_serial(fd: std::os::fd::RawFd) -> Result<(), VescClientError> {
    // Enable O_NONBLOCK so Linux n_tty cannot sleep inside write(2) on partial room after poll.
    // SAFETY: `fd` is a valid open file descriptor borrowed from the serial port for this call,
    // and `F_GETFL` takes no extra varargs.
    let flags = unsafe { libc::fcntl(fd, libc::F_GETFL) };
    if flags < 0 {
        let error = std::io::Error::last_os_error();
        return Err(VescClientError::new(
            VescClientFailure::Connect,
            format!("failed to query serial descriptor flags: {error}"),
        ));
    }
    // SAFETY: `fd` is a valid open file descriptor and `flags | libc::O_NONBLOCK` is a valid
    // `c_int` status-flag bitmask for `F_SETFL`.
    if unsafe { libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK) } < 0 {
        let error = std::io::Error::last_os_error();
        return Err(VescClientError::new(
            VescClientFailure::Connect,
            format!("failed to enable nonblocking serial I/O: {error}"),
        ));
    }
    Ok(())
}

pub(crate) fn open_serial_port_session(
    target: &LoopbackTarget,
) -> Result<VescSession, VescClientError> {
    let port_path = match target.serial_port_path() {
        Some(port) => port.to_owned(),
        None => discover_usb_vesc_port()?,
    };
    let builder = serialport::new(&port_path, SERIAL_BAUD_RATE)
        .data_bits(DataBits::Eight)
        .parity(Parity::None)
        .stop_bits(StopBits::One)
        .flow_control(FlowControl::None);

    #[cfg(unix)]
    {
        let mut port = builder
            .timeout(SERIAL_READ_TIMEOUT)
            .open_native()
            .map_err(|error| {
                VescClientError::new(
                    VescClientFailure::Connect,
                    format!("failed to open serial port {port_path}: {error}"),
                )
            })?;
        let _ = serialport::SerialPort::write_data_terminal_ready(&mut port, true);
        let _ = serialport::SerialPort::clear(&port, ClearBuffer::Input);
        enable_nonblocking_serial(std::os::fd::AsRawFd::as_raw_fd(&port))?;
        let reader = serialport::SerialPort::try_clone(&port).map_err(|error| {
            VescClientError::new(
                VescClientFailure::Connect,
                format!("failed to clone serial port {port_path} for reading: {error}"),
            )
        })?;
        Ok(open_serial_stream_session(reader, Box::new(port)))
    }

    #[cfg(not(unix))]
    {
        let mut port = builder
            .timeout(SERIAL_WRITE_TIMEOUT)
            .open()
            .map_err(|error| {
                VescClientError::new(
                    VescClientFailure::Connect,
                    format!("failed to open serial port {port_path}: {error}"),
                )
            })?;
        let _ = port.write_data_terminal_ready(true);
        let _ = port.clear(ClearBuffer::Input);
        Ok(open_polled_serial_session(port))
    }
}

#[cfg(any(not(unix), test))]
pub(crate) trait PolledSerialPort: Read + Write + Send + 'static {
    fn bytes_to_read(&self) -> std::io::Result<u32>;
    fn set_timeout(&mut self, timeout: Duration) -> std::io::Result<()>;
}

#[cfg(any(not(unix), test))]
impl PolledSerialPort for Box<dyn serialport::SerialPort> {
    fn bytes_to_read(&self) -> std::io::Result<u32> {
        serialport::SerialPort::bytes_to_read(self.as_ref()).map_err(std::io::Error::from)
    }

    fn set_timeout(&mut self, timeout: Duration) -> std::io::Result<()> {
        serialport::SerialPort::set_timeout(self.as_mut(), timeout).map_err(std::io::Error::from)
    }
}

#[cfg(any(not(unix), test))]
struct SharedSerialWriter<T: PolledSerialPort> {
    port: Arc<Mutex<T>>,
}

#[cfg(any(not(unix), test))]
impl<T: PolledSerialPort> SerialPacketWriter for SharedSerialWriter<T> {
    fn write_chunk(&mut self, buf: &[u8], remaining: Duration) -> std::io::Result<usize> {
        let mut guard = self
            .port
            .lock()
            .map_err(|_| std::io::Error::other("serial port mutex poisoned"))?;
        // Round up to at least 1 ms so COMPort's millisecond SetCommTimeouts never fires early.
        let extra_ms = u128::from(!remaining.subsec_nanos().is_multiple_of(1_000_000));
        let millis = u64::try_from(remaining.as_millis().saturating_add(extra_ms))
            .unwrap_or(u64::MAX)
            .max(1);
        guard.set_timeout(Duration::from_millis(millis))?;
        guard.write(buf)
    }
}

// Windows synchronous COM handles share timeouts and serialize ReadFile/WriteFile across
// DuplicateHandle clones, so check bytes_to_read() before reading and pass remaining budget.
#[cfg(any(not(unix), test))]
pub(crate) fn open_polled_serial_session<T: PolledSerialPort>(port: T) -> VescSession {
    let shared_port = Arc::new(Mutex::new(port));
    let reader_port = Arc::clone(&shared_port);
    let (responses_tx, responses_rx) = mpsc::channel();
    let stop_reader = Arc::new(AtomicBool::new(false));
    let reader_stop = Arc::clone(&stop_reader);
    let reader_thread = thread::spawn(move || {
        enum PollRead {
            Idle,
            Data(Vec<u8>),
            Closed,
            Transient,
        }

        let mut buffer = [0_u8; 4096];
        while !reader_stop.load(Ordering::Acquire) {
            let outcome = {
                let Ok(mut guard) = reader_port.lock() else {
                    break;
                };
                match guard.bytes_to_read() {
                    Ok(0) => PollRead::Idle,
                    Ok(available) => {
                        let max_read = (available as usize).min(buffer.len());
                        let Some(read_slice) = buffer.get_mut(..max_read) else {
                            break;
                        };
                        match guard.read(read_slice) {
                            Ok(0) => PollRead::Closed,
                            Ok(count) => {
                                let Some(chunk) = buffer.get(..count) else {
                                    break;
                                };
                                PollRead::Data(chunk.to_vec())
                            }
                            Err(error) if is_transient_io_error(error.kind()) => {
                                PollRead::Transient
                            }
                            Err(_) => PollRead::Closed,
                        }
                    }
                    Err(error) if is_transient_io_error(error.kind()) => PollRead::Transient,
                    Err(_) => PollRead::Closed,
                }
            };
            match outcome {
                PollRead::Idle | PollRead::Transient => thread::sleep(Duration::from_millis(2)),
                PollRead::Closed => break,
                PollRead::Data(chunk) => {
                    if responses_tx.send(chunk).is_err() {
                        break;
                    }
                }
            }
        }
    });

    VescSession::from_link(
        SessionLink::Serial(SerialLink {
            writer: Some(Box::new(SharedSerialWriter { port: shared_port })),
            stop_reader,
            reader_thread: Some(reader_thread),
        }),
        responses_rx,
    )
}

pub(crate) fn open_serial_stream_session(
    mut reader: Box<dyn Read + Send>,
    writer: Box<dyn Write + Send>,
) -> VescSession {
    let (responses_tx, responses_rx) = mpsc::channel();
    let stop_reader = Arc::new(AtomicBool::new(false));
    let reader_stop = Arc::clone(&stop_reader);
    let reader_thread = thread::spawn(move || {
        let mut buffer = [0_u8; 4096];
        while !reader_stop.load(Ordering::Acquire) {
            match reader.read(&mut buffer) {
                Ok(0) => break,
                Ok(count) => {
                    let Some(chunk) = buffer.get(..count) else {
                        break;
                    };
                    if responses_tx.send(chunk.to_vec()).is_err() {
                        break;
                    }
                }
                Err(error) if error.kind() == ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(1));
                }
                Err(error) if is_transient_io_error(error.kind()) => {}
                Err(_) => break,
            }
        }
    });

    VescSession::from_link(
        SessionLink::Serial(SerialLink {
            writer: Some(Box::new(PlainSerialWriter(writer))),
            stop_reader,
            reader_thread: Some(reader_thread),
        }),
        responses_rx,
    )
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex};
    use std::thread;
    use std::time::{Duration, Instant};

    use serialport::{SerialPortInfo, SerialPortType, UsbPortInfo};

    use super::{
        ESP32_JTAG_PID, ESP32_USB_VID, PlainSerialWriter, PolledSerialPort, STM32_USB_VID,
        STM32_VCP_PID, open_polled_serial_session, select_usb_vesc_port, write_serial_packet,
    };
    use crate::uart::encode_packet;

    fn fake_usb_port(
        port_name: &str,
        vid: u16,
        pid: u16,
        manufacturer: Option<&str>,
    ) -> SerialPortInfo {
        SerialPortInfo {
            port_name: port_name.to_owned(),
            port_type: SerialPortType::UsbPort(UsbPortInfo {
                vid,
                pid,
                serial_number: None,
                manufacturer: manufacturer.map(str::to_owned),
                product: None,
            }),
        }
    }

    #[test]
    fn select_usb_vesc_port_matches_stm32_and_deduplicates_macos_tty_cu_pairs() {
        let non_vesc = SerialPortInfo {
            port_name: "/dev/cu.Bluetooth-Incoming-Port".to_owned(),
            port_type: SerialPortType::Unknown,
        };
        let ftdi = fake_usb_port("/dev/cu.usbserial-10", 0x0403, 0x6001, Some("FTDI"));
        let st_link = fake_usb_port(
            "/dev/cu.usbmodemST1",
            STM32_USB_VID,
            0x374b,
            Some("STMicroelectronics"),
        );
        let stm_tty = fake_usb_port(
            "/dev/tty.usbmodem303",
            STM32_USB_VID,
            STM32_VCP_PID,
            Some("STMicroelectronics"),
        );
        let stm_cu = fake_usb_port(
            "/dev/cu.usbmodem303",
            STM32_USB_VID,
            STM32_VCP_PID,
            Some("STMicroelectronics"),
        );
        assert_eq!(
            select_usb_vesc_port(&[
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
            STM32_USB_VID,
            STM32_VCP_PID,
            Some("STMicroelectronics"),
        );
        assert_eq!(
            select_usb_vesc_port(&[non_vesc.clone(), st_link.clone(), linux_acm])
                .expect("accept Linux /dev/ttyACM0 without paired /dev/cu.*"),
            "/dev/ttyACM0"
        );

        let esp_cu = fake_usb_port(
            "/dev/cu.usbmodem901",
            ESP32_USB_VID,
            ESP32_JTAG_PID,
            Some("Espressif"),
        );
        assert_eq!(
            select_usb_vesc_port(&[non_vesc.clone(), esp_cu])
                .expect("accept ESP32 USB JTAG serial bridge"),
            "/dev/cu.usbmodem901"
        );

        let second_stm_tty = fake_usb_port(
            "/dev/tty.usbmodem304",
            STM32_USB_VID,
            STM32_VCP_PID,
            Some("STMicroelectronics"),
        );
        let second_stm_cu = fake_usb_port(
            "/dev/cu.usbmodem304",
            STM32_USB_VID,
            STM32_VCP_PID,
            Some("STMicroelectronics"),
        );
        let multi_err = select_usb_vesc_port(&[stm_tty, stm_cu, second_stm_tty, second_stm_cu])
            .expect_err("multiple controllers must require --port")
            .to_string();
        assert!(multi_err.contains("/dev/cu.usbmodem303"));
        assert!(multi_err.contains("/dev/cu.usbmodem304"));
        assert!(multi_err.contains("--port"));

        let missing_err = select_usb_vesc_port(&[non_vesc, ftdi, st_link])
            .expect_err("no matching VESC USB device")
            .to_string();
        assert!(missing_err.contains("no USB VESC serial port found"));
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

        struct SharedMock(Arc<Mutex<PartialWouldBlockWriter>>);

        impl std::io::Write for SharedMock {
            fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
                self.0.lock().expect("lock").write(buf)
            }
            fn flush(&mut self) -> std::io::Result<()> {
                self.0.lock().expect("lock").flush()
            }
        }

        struct StalledWriter {
            partial_once: Arc<AtomicBool>,
        }

        impl std::io::Write for StalledWriter {
            fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
                if !self.partial_once.swap(true, Ordering::SeqCst) {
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

        let payload = b"hello-vesc-serial-frame";
        let chunks = {
            let partial = Arc::new(Mutex::new(PartialWouldBlockWriter {
                chunks: Vec::new(),
                step: 0,
            }));
            let mut wrapped = PlainSerialWriter(Box::new(SharedMock(Arc::clone(&partial))));
            write_serial_packet(&mut wrapped, payload, Duration::from_secs(1))
                .expect("partial writes + WouldBlock complete before deadline");
            partial.lock().expect("lock").chunks.clone()
        };
        assert_eq!(chunks, payload);

        let partial_once = Arc::new(AtomicBool::new(false));
        let mut stalled = PlainSerialWriter(Box::new(StalledWriter {
            partial_once: Arc::clone(&partial_once),
        }));
        let timeout_err = write_serial_packet(&mut stalled, b"123456", Duration::from_millis(15))
            .expect_err("stalled partial write must time out");
        assert!(
            timeout_err
                .to_string()
                .contains("timed out waiting for serial write")
        );
        assert!(partial_once.load(Ordering::SeqCst));

        let mut writer = PlainSerialWriter(Box::new(DeadlineWriter));
        assert!(
            write_serial_packet(&mut writer, b"abc", Duration::ZERO)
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
        const COMM_LISP_SET_RUNNING: u8 = 133;

        struct MockPolledPort {
            inbound: VecDeque<u8>,
            outbound: Vec<u8>,
            timeouts: Arc<Mutex<Vec<Duration>>>,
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
                    .extend(encode_packet(&[COMM_LISP_SET_RUNNING, 1]).expect("encode"));
                Ok(buf.len())
            }

            fn flush(&mut self) -> std::io::Result<()> {
                panic!("must not call flush")
            }
        }

        impl PolledSerialPort for MockPolledPort {
            fn bytes_to_read(&self) -> std::io::Result<u32> {
                Ok(u32::try_from(self.inbound.len()).unwrap_or(u32::MAX))
            }

            fn set_timeout(&mut self, timeout: Duration) -> std::io::Result<()> {
                self.timeouts.lock().expect("timeouts").push(timeout);
                Ok(())
            }
        }

        let timeouts = Arc::new(Mutex::new(Vec::new()));
        let mut session = open_polled_serial_session(MockPolledPort {
            inbound: VecDeque::new(),
            outbound: Vec::new(),
            timeouts: Arc::clone(&timeouts),
            partial_once: false,
            fail_zero_read: true,
        });
        thread::sleep(Duration::from_millis(10));
        let started = Instant::now();
        session
            .send_packet_bytes(&encode_packet(&[COMM_LISP_SET_RUNNING, 0]).expect("encode"))
            .expect("write does not wait behind idle read");
        assert!(started.elapsed() < Duration::from_millis(200));
        let recorded = timeouts.lock().expect("timeouts").clone();
        assert_eq!(recorded.len(), 2);
        assert!(recorded[1] < recorded[0]);
        let reply = session
            .receive_command_packet(COMM_LISP_SET_RUNNING, Duration::from_secs(1))
            .expect("polled reader delivers reply packet");
        assert_eq!(reply, vec![COMM_LISP_SET_RUNNING, 1]);
        session.disconnect().expect("close polled serial session");
    }
}
