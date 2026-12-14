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

#[cfg(unix)]
use super::SERIAL_READ_TIMEOUT;
#[cfg(not(unix))]
use super::SERIAL_WRITE_TIMEOUT;
use super::{
    ESP32_JTAG_PID, ESP32_USB_VID, SERIAL_BAUD_RATE, STM32_USB_VID, STM32_VCP_PID, SessionLink,
    VescSession,
};
use crate::loopback::LoopbackTarget;
use crate::package_install::PackageInstallError;
use crate::vesc_uart::PacketDecoder;

pub(super) trait SerialPacketWriter: Send {
    fn write_chunk(&mut self, buf: &[u8], remaining: Duration) -> std::io::Result<usize>;
}

#[cfg(any(unix, test))]
pub(super) struct PlainSerialWriter(pub(super) Box<dyn Write + Send>);

#[cfg(any(unix, test))]
impl SerialPacketWriter for PlainSerialWriter {
    fn write_chunk(&mut self, buf: &[u8], _remaining: Duration) -> std::io::Result<usize> {
        self.0.write(buf)
    }
}

pub(super) struct SerialLink {
    pub(super) writer: Option<Box<dyn SerialPacketWriter>>,
    stop_reader: Arc<AtomicBool>,
    reader_thread: Option<thread::JoinHandle<()>>,
}

impl SerialLink {
    pub(super) fn shutdown(&mut self) {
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

pub(super) fn discovered_usb_ports(
    ports: &[SerialPortInfo],
) -> Vec<crate::ble_discovery::DiscoveredDevice> {
    let candidates: Vec<&SerialPortInfo> =
        ports.iter().filter(|info| is_vesc_usb_port(info)).collect();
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
        .into_iter()
        .map(|info| {
            crate::ble_discovery::DiscoveredDevice::new(
                crate::ble_discovery::DiscoveryTransport::UsbSerial,
                info.port_name.clone().into(),
                info.port_name.clone(),
                None,
                true,
            )
        })
        .collect()
}

pub(super) fn select_usb_vesc_port(
    ports: &[SerialPortInfo],
) -> Result<String, PackageInstallError> {
    let candidates: Vec<&SerialPortInfo> =
        ports.iter().filter(|info| is_vesc_usb_port(info)).collect();
    // macOS exposes each USB CDC interface as both /dev/cu.* and /dev/tty.*.
    // Prefer /dev/cu.* so auto-detection stays unambiguous for one device and avoids DCD waits.
    let mut selected: Vec<&str> = candidates
        .iter()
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
        .map(|info| info.port_name.as_str())
        .collect();
    selected.sort_unstable();
    match selected.as_slice() {
        [] => Err(PackageInstallError::Device(
            "no USB VESC serial port found (pass --port <PATH> to specify a serial device)"
                .to_owned(),
        )),
        [port] => Ok((*port).to_owned()),
        many => Err(PackageInstallError::Device(format!(
            "multiple USB VESC serial ports found ({}); pass --port <PATH> to select one",
            many.join(", ")
        ))),
    }
}

fn discover_usb_vesc_port() -> Result<String, PackageInstallError> {
    let ports = serialport::available_ports().map_err(|error| {
        PackageInstallError::Device(format!("failed to enumerate serial ports: {error}"))
    })?;
    select_usb_vesc_port(&ports)
}

pub(super) fn write_serial_packet(
    writer: &mut dyn SerialPacketWriter,
    packet: &[u8],
    timeout: Duration,
) -> Result<(), PackageInstallError> {
    let mut written = 0;
    let deadline = Instant::now() + timeout;
    while written < packet.len() {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            return Err(PackageInstallError::Device(
                "timed out waiting for serial write".to_owned(),
            ));
        }
        match writer.write_chunk(&packet[written..], remaining) {
            Ok(0) => {
                if Instant::now() >= deadline {
                    return Err(PackageInstallError::Device(
                        "timed out waiting for serial write".to_owned(),
                    ));
                }
                return Err(PackageInstallError::Device(
                    "serial write closed unexpectedly".to_owned(),
                ));
            }
            Ok(count) => written += count,
            Err(error) if is_transient_io_error(error.kind()) => {
                if Instant::now() >= deadline {
                    return Err(PackageInstallError::Device(
                        "timed out waiting for serial write".to_owned(),
                    ));
                }
                if should_pause_after_io_error(error.kind()) {
                    thread::sleep(Duration::from_millis(2));
                }
            }
            Err(error) => {
                return Err(PackageInstallError::Device(format!(
                    "serial write failed: {error}"
                )));
            }
        }
    }
    Ok(())
}

#[cfg(unix)]
pub(super) fn enable_nonblocking_serial(fd: std::os::fd::RawFd) -> Result<(), PackageInstallError> {
    // Enable O_NONBLOCK so Linux n_tty cannot sleep inside write(2) on partial room after poll.
    let flags = unsafe { libc::fcntl(fd, libc::F_GETFL) };
    if flags < 0 {
        let error = std::io::Error::last_os_error();
        return Err(PackageInstallError::Device(format!(
            "failed to query serial descriptor flags: {error}"
        )));
    }
    if unsafe { libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK) } < 0 {
        let error = std::io::Error::last_os_error();
        return Err(PackageInstallError::Device(format!(
            "failed to enable nonblocking serial I/O: {error}"
        )));
    }
    Ok(())
}

pub(super) fn open_serial_port_session(
    target: &LoopbackTarget,
) -> Result<VescSession, PackageInstallError> {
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
                PackageInstallError::Device(format!(
                    "failed to open serial port {port_path}: {error}"
                ))
            })?;
        let _ = serialport::SerialPort::write_data_terminal_ready(&mut port, true);
        let _ = serialport::SerialPort::clear(&port, ClearBuffer::Input);
        enable_nonblocking_serial(std::os::fd::AsRawFd::as_raw_fd(&port))?;
        let reader = serialport::SerialPort::try_clone(&port).map_err(|error| {
            PackageInstallError::Device(format!(
                "failed to clone serial port {port_path} for reading: {error}"
            ))
        })?;
        Ok(open_serial_stream_session(reader, Box::new(port)))
    }

    #[cfg(not(unix))]
    {
        let mut port = builder
            .timeout(SERIAL_WRITE_TIMEOUT)
            .open()
            .map_err(|error| {
                PackageInstallError::Device(format!(
                    "failed to open serial port {port_path}: {error}"
                ))
            })?;
        let _ = port.write_data_terminal_ready(true);
        let _ = port.clear(ClearBuffer::Input);
        Ok(open_polled_serial_session(port))
    }
}

#[cfg(any(not(unix), test))]
pub(super) trait PolledSerialPort: Read + Write + Send + 'static {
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
pub(super) fn open_polled_serial_session<T: PolledSerialPort>(port: T) -> VescSession {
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
                        match guard.read(&mut buffer[..max_read]) {
                            Ok(0) => PollRead::Closed,
                            Ok(count) => PollRead::Data(buffer[..count].to_vec()),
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

    VescSession {
        link: SessionLink::Serial(SerialLink {
            writer: Some(Box::new(SharedSerialWriter { port: shared_port })),
            stop_reader,
            reader_thread: Some(reader_thread),
        }),
        responses: responses_rx,
        decoder: PacketDecoder::default(),
        unsolicited_packets: Default::default(),
        dropped_unsolicited_packets: 0,
        fw_info: None,
        session_unusable: false,
    }
}

#[cfg(any(unix, test))]
pub(super) fn open_serial_stream_session(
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
                    if responses_tx.send(buffer[..count].to_vec()).is_err() {
                        break;
                    }
                }
                Err(error) if is_transient_io_error(error.kind()) => {}
                Err(_) => break,
            }
        }
    });

    VescSession {
        link: SessionLink::Serial(SerialLink {
            writer: Some(Box::new(PlainSerialWriter(writer))),
            stop_reader,
            reader_thread: Some(reader_thread),
        }),
        responses: responses_rx,
        decoder: PacketDecoder::default(),
        unsolicited_packets: Default::default(),
        dropped_unsolicited_packets: 0,
        fw_info: None,
        session_unusable: false,
    }
}
