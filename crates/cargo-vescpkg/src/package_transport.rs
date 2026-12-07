use std::cell::RefCell;
use std::io::{ErrorKind, IsTerminal, Read, Write};
use std::pin::{Pin, pin};
use std::sync::Arc;
#[cfg(any(not(unix), test))]
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::thread;
use std::time::{Duration, Instant};

use btleplug::api::{
    Central, CentralEvent, CharPropFlags, Characteristic, Manager as _, Peripheral as _, WriteType,
};
use btleplug::platform::{Manager, Peripheral, PeripheralId};
use futures_util::future::{Either, select};
use futures_util::{Stream, StreamExt};
use indicatif::{ProgressBar, ProgressStyle};
use serialport::{
    ClearBuffer, DataBits, FlowControl, Parity, SerialPortInfo, SerialPortType, StopBits,
};
use tokio::runtime::{Builder, Handle, Runtime};
use tokio::time;
use vesc_protocol::{BeReader, BeWriter};

use crate::ble_discovery::{DiscoveryError, find_matching_peripheral, vesc_tool_scan_filter};
use crate::loopback::LoopbackTarget;
use crate::loopback::LoopbackTransportError;
use crate::package_install::{PackageInstallError, PackageInstallTransport};
use crate::vesc_uart::{PacketDecoder, encode_packet};

const VESC_BLE_UART_RX_UUID: uuid::Uuid =
    uuid::Uuid::from_u128(0x6e40_0002_b5a3_f393_e0a9_e50e_24dc_ca9e);
const VESC_BLE_UART_TX_UUID: uuid::Uuid =
    uuid::Uuid::from_u128(0x6e40_0003_b5a3_f393_e0a9_e50e_24dc_ca9e);

const SCAN_TIMEOUT: Duration = Duration::from_secs(8);
const CONNECT_TIMEOUT: Duration = Duration::from_secs(8);
const FW_VERSION_TIMEOUT: Duration = Duration::from_secs(8);
const FW_VERSION_OPEN_ATTEMPTS: usize = 3;
const FW_VERSION_OPEN_RETRY_DELAY: Duration = Duration::from_millis(750);
const RECOVERY_SET_RUNNING_TIMEOUT: Duration = Duration::from_secs(15);
// Source: third_party/vesc_tool/codeloader.cpp:1023-1024 installVescPackage()
// sleeps 500 ms, then calls VescInterface::reloadFirmware().
const POST_PACKAGE_INSTALL_SETTLE: Duration = Duration::from_millis(500);
// VESC Tool waits 6 seconds for QML and 8 seconds for Lisp, but the firmware
// acknowledges only after synchronous native shutdown and flash erasure.
const ERASE_RESPONSE_TIMEOUT: Duration = Duration::from_secs(15);
const ERASE_ATTEMPTS: usize = 2;
// Source: third_party/vesc_tool/codeloader.cpp:402-408 and 759-765
// lispUpload()/qmlUpload() wait 1000 ms per chunk write acknowledgement.
const WRITE_RESPONSE_TIMEOUT: Duration = Duration::from_secs(1);
// Per-chunk CoreBluetooth/BLE UART write timeout plus an overall packet ceiling
// so advancing low-MTU writes succeed while stalled queues or idle power-offs
// fail fast instead of hanging indefinitely.
const WRITE_CHUNK_TIMEOUT: Duration = Duration::from_secs(5);
const WRITE_PACKET_TIMEOUT: Duration = Duration::from_secs(15);
const BLE_IS_CONNECTED_TIMEOUT: Duration = Duration::from_millis(250);
const BLE_DISCONNECT_TIMEOUT: Duration = Duration::from_secs(2);
const BLE_SETUP_TIMEOUT: Duration = Duration::from_secs(2);
const BLE_SMALL_CHUNK_COUNT_THRESHOLD: usize = 4;
const BLE_APPLE_INTER_CHUNK_DELAY: Duration = Duration::from_millis(3);
const BLE_WITHOUT_RESPONSE_BARRIER_INTERVAL: usize = 6;
const UPLOAD_RECONNECT_ATTEMPTS: usize = 3;
const BLE_RECONNECT_SETTLE_DELAY: Duration = Duration::from_millis(300);
// Largest chunk that keeps 1 command byte + 4 offset bytes + chunk payload
// (512 B) inside VESC's PACKET_MAX_PL_LEN (512 B).
const CHUNK_SIZE: usize = 507;
const BLE_DEFAULT_MTU: u16 = 23;
const MTU_REFRESH_TIMEOUT: Duration = Duration::from_secs(2);
// Source: third_party/vesc_tool/bleuart.cpp:134-147 splits BLE writes into
// 20-byte WriteWithoutResponse chunks when only the default 23-byte ATT MTU is available.
const ATT_WRITE_HEADER_LEN: u16 = 3;
const BLE_WRITE_CHUNK_SIZE: usize = 20;
const MAX_BLE_WRITE_CHUNK_SIZE: usize = 512;
// Source: third_party/vesc_tool/codeloader.cpp:423-432 and 780-789
// writeChunk() retries chunk writes with int tries = 5.
const WRITE_RETRIES: usize = 5;
const QML_UPLOAD_LIMIT: usize = 1024 * 120;
// Source: bldc/flash_helper.c:50 (`#define QMLUI_MAX_SIZE (1024 * 128 - 8)`).
const QML_READ_MAX_SIZE: usize = 1024 * 128 - 8;
const SERIAL_BAUD_RATE: u32 = 115_200;
#[cfg(unix)]
const SERIAL_READ_TIMEOUT: Duration = Duration::from_millis(100);
const SERIAL_WRITE_TIMEOUT: Duration = Duration::from_secs(8);
const STM32_USB_VID: u16 = 0x0483;
const STM32_VCP_PID: u16 = 0x5740;
const ESP32_USB_VID: u16 = 0x303a;
const ESP32_JTAG_PID: u16 = 0x1001;
const LISP_UPLOAD_LIMIT_ESP32: usize = 1024 * 512 - 6;
const LISP_UPLOAD_LIMIT_VESC: usize = 1024 * 128 - 6;
// Source: third_party/vesc_tool/vescinterface.cpp:4120-4126 reads QML App UI
// in 400-byte chunks (5 retries, 1500 ms). Probe `(len=0, offset=0)` first to
// obtain the exact flash slot length before requesting payload bytes.
const QML_READ_CHUNK_SIZE: usize = 400;
const QML_READ_ATTEMPTS: usize = 5;
const QML_READ_TIMEOUT: Duration = Duration::from_millis(1500);

const COMM_GET_QML_UI_APP: u8 = 118;
const COMM_QMLUI_ERASE: u8 = 120;
const COMM_QMLUI_WRITE: u8 = 121;
const COMM_LISP_WRITE_CODE: u8 = 131;
const COMM_LISP_ERASE_CODE: u8 = 132;
const COMM_LISP_SET_RUNNING: u8 = 133;
const COMM_LISP_GET_STATS: u8 = 134;
const COMM_FW_VERSION: u8 = 0;
const COMM_SET_APPCONF: u8 = 16;
const COMM_GET_APPCONF: u8 = 17;
const COMM_CUSTOM_APP_DATA: u8 = 36;
// VESC Tool `commands.cpp` requests and decodes setup values 20/21 as odometer metres and uptime ms.
const COMM_GET_VALUES_SETUP_SELECTIVE: u8 = 51;
const COMM_GET_CUSTOM_CONFIG: u8 = 93;
const COMM_SET_APPCONF_NO_STORE: u8 = 149;
const FIRMWARE_SETUP_ODOMETER_UPTIME_MASK: u32 = (1 << 20) | (1 << 21);
// Source: bldc/confgenerator.c at release_6_06@94b305ec and firmware 7.0.
const APP_CONFIG_IMU_AHRS_OFFSET_6_06: usize = 226;
const APP_CONFIG_IMU_AHRS_OFFSET_7_0: usize = 232;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum HwType {
    Vesc,
    VescBms,
    CustomModule,
    Other(i8),
}

impl HwType {
    fn from_raw(value: i8) -> Self {
        match value {
            0 => Self::Vesc,
            1 => Self::VescBms,
            2 => Self::CustomModule,
            other => Self::Other(other),
        }
    }

    fn is_vesc(self) -> bool {
        matches!(self, Self::Vesc)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
/// Firmware semantic version returned by VESC preflight.
pub struct FirmwareVersion {
    major: i8,
    minor: i8,
}

impl FirmwareVersion {
    /// Construct a firmware version from its major and minor components.
    #[cfg(test)]
    #[must_use]
    pub(crate) const fn new(major: i8, minor: i8) -> Self {
        Self { major, minor }
    }

    /// Return the firmware major version.
    #[must_use]
    pub const fn major(self) -> i8 {
        self.major
    }

    /// Return the firmware minor version.
    #[must_use]
    pub const fn minor(self) -> i8 {
        self.minor
    }
}

/// Runtime statistics returned by VESC's Lisp evaluator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LispStats {
    cpu_usage: f32,
    heap_usage: f32,
    memory_usage: f32,
    stack_usage: f32,
    result: u8,
}

/// Live firmware IMU AHRS settings returned by the app configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FirmwareImuSettings {
    acceleration_confidence_decay: f32,
    mahony_kp: f32,
    mahony_ki: f32,
}

/// Read-only VESC setup values needed by device persistence checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareSetupValues {
    odometer_meters: u32,
    uptime_ms: u32,
}

impl FirmwareSetupValues {
    /// Return the firmware odometer in metres.
    #[must_use]
    pub const fn odometer_meters(self) -> u32 {
        self.odometer_meters
    }

    /// Return controller uptime in milliseconds.
    #[must_use]
    pub const fn uptime_ms(self) -> u32 {
        self.uptime_ms
    }
}

impl FirmwareImuSettings {
    /// Construct live firmware IMU AHRS settings.
    #[must_use]
    #[allow(clippy::similar_names)]
    pub const fn new(mahony_kp: f32, mahony_ki: f32, acceleration_confidence_decay: f32) -> Self {
        Self {
            acceleration_confidence_decay,
            mahony_kp,
            mahony_ki,
        }
    }

    /// Return the accelerometer-confidence decay.
    #[must_use]
    pub const fn acceleration_confidence_decay(self) -> f32 {
        self.acceleration_confidence_decay
    }

    /// Return the Mahony proportional gain.
    #[must_use]
    pub const fn mahony_kp(self) -> f32 {
        self.mahony_kp
    }

    /// Return the Mahony integral gain.
    #[must_use]
    pub const fn mahony_ki(self) -> f32 {
        self.mahony_ki
    }
}

impl LispStats {
    /// Return evaluator CPU usage as a percentage.
    #[must_use]
    pub const fn cpu_usage(self) -> f32 {
        self.cpu_usage
    }

    /// Return evaluator heap usage as a percentage.
    #[must_use]
    pub const fn heap_usage(self) -> f32 {
        self.heap_usage
    }

    /// Return evaluator memory usage as a percentage.
    #[must_use]
    pub const fn memory_usage(self) -> f32 {
        self.memory_usage
    }

    /// Return evaluator stack usage as a percentage.
    #[must_use]
    pub const fn stack_usage(self) -> f32 {
        self.stack_usage
    }

    /// Return VESC's evaluator result byte.
    #[must_use]
    pub const fn result(self) -> u8 {
        self.result
    }
}

/// Firmware QML/custom-config identity metadata returned by `COMM_FW_VERSION`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QmlAppMetadata {
    version: FirmwareVersion,
    custom_config_num: u8,
    qml_app_flags: u8,
    hw_conf_crc: Option<u32>,
}

impl QmlAppMetadata {
    /// Return the firmware major/minor version.
    #[must_use]
    pub const fn version(self) -> FirmwareVersion {
        self.version
    }

    /// Return the number of registered custom configs (`conf_custom_cfg_num()`).
    #[must_use]
    pub const fn custom_config_num(self) -> u8 {
        self.custom_config_num
    }

    /// Return the `COMM_FW_VERSION` QML App flag (`0` none, `1` embedded, `2` fullscreen).
    #[must_use]
    pub const fn qml_app_flags(self) -> u8 {
        self.qml_app_flags
    }

    /// Return `main_calc_hw_crc()` when reported by firmware, which VESC Tool uses for `hw_cache`.
    #[must_use]
    pub const fn hw_conf_crc(self) -> Option<u32> {
        self.hw_conf_crc
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct FwVersionInfo {
    version: FirmwareVersion,
    hw_type: HwType,
    custom_config_num: u8,
    qml_app_flags: u8,
    hw_conf_crc: Option<u32>,
}

impl FwVersionInfo {
    const fn has_qml_app(self) -> bool {
        self.qml_app_flags > 0
    }
}

trait SerialPacketWriter: Send {
    fn write_chunk(&mut self, buf: &[u8], remaining: Duration) -> std::io::Result<usize>;
}

#[cfg(any(unix, test))]
struct PlainSerialWriter(Box<dyn Write + Send>);

#[cfg(any(unix, test))]
impl SerialPacketWriter for PlainSerialWriter {
    fn write_chunk(&mut self, buf: &[u8], _remaining: Duration) -> std::io::Result<usize> {
        self.0.write(buf)
    }
}

struct SerialLink {
    writer: Option<Box<dyn SerialPacketWriter>>,
    stop_reader: Arc<AtomicBool>,
    reader_thread: Option<thread::JoinHandle<()>>,
}

impl SerialLink {
    fn shutdown(&mut self) {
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

#[derive(Debug)]
struct AbortOnDropTask(tokio::task::JoinHandle<()>);

impl Drop for AbortOnDropTask {
    fn drop(&mut self) {
        self.0.abort();
    }
}

#[derive(Debug)]
enum SessionLink {
    Ble {
        runtime: Handle,
        peripheral: Peripheral,
        rx_char: Characteristic,
        notification_task: AbortOnDropTask,
    },
    Serial(SerialLink),
}

impl SessionLink {
    const fn is_ble(&self) -> bool {
        match self {
            Self::Ble { .. } => true,
            Self::Serial(_) => false,
        }
    }
}

#[derive(Debug)]
pub(crate) struct VescSession {
    link: SessionLink,
    responses: Receiver<Vec<u8>>,
    decoder: PacketDecoder,
    fw_info: Option<FwVersionInfo>,
    session_unusable: bool,
}

impl VescSession {
    fn require_fw_info(&self) -> Result<FwVersionInfo, PackageInstallError> {
        self.fw_info.ok_or_else(|| {
            PackageInstallError::Device(
                "firmware metadata unavailable: session opened without preflight".to_owned(),
            )
        })
    }
    fn transport_chunk_summary(&self) -> String {
        match &self.link {
            SessionLink::Ble { peripheral, .. } => {
                format!("{}-byte BLE chunks", ble_write_chunk_size(peripheral.mtu()))
            }
            SessionLink::Serial(_) => "USB serial".to_owned(),
        }
    }

    fn close(self) {
        match self.link {
            SessionLink::Ble {
                runtime,
                peripheral,
                notification_task,
                ..
            } => {
                drop(notification_task);
                runtime.block_on(async move {
                    let _ = time::timeout(BLE_DISCONNECT_TIMEOUT, peripheral.disconnect()).await;
                });
            }
            SessionLink::Serial(mut serial) => serial.shutdown(),
        }
    }

    pub(crate) fn confirm_fw_version(&mut self) -> Result<(), PackageInstallError> {
        self.query_fw_info_with_retries(
            FW_VERSION_OPEN_ATTEMPTS,
            FW_VERSION_OPEN_RETRY_DELAY,
            |_, _| {},
        )
        .map(|_| ())
    }

    fn query_fw_info(&mut self) -> Result<FwVersionInfo, PackageInstallError> {
        self.query_fw_info_with_timeout(FW_VERSION_TIMEOUT)
    }

    fn query_fw_info_with_retries(
        &mut self,
        attempts: usize,
        retry_delay: Duration,
        mut on_retry: impl FnMut(usize, usize),
    ) -> Result<FwVersionInfo, PackageInstallError> {
        let mut attempt = 0_usize;
        retry_unless_fatal(attempts, retry_delay, || {
            attempt += 1;
            if attempt > 1 {
                on_retry(attempt, attempts);
            }
            self.clear_packet_state();
            self.query_fw_info().map_err(|error| {
                if self.session_unusable {
                    RetryOutcome::Fatal(error)
                } else {
                    RetryOutcome::Retryable(error)
                }
            })
        })
    }

    pub(crate) fn clear_packet_state(&mut self) {
        clear_response_state(&mut self.decoder, &self.responses);
    }

    pub(crate) fn receive_custom_app_data(
        &mut self,
        timeout: Duration,
    ) -> Result<Vec<u8>, PackageInstallError> {
        let packet = self.recv_packet(COMM_CUSTOM_APP_DATA, timeout)?;
        Ok(packet[1..].to_vec())
    }

    pub(crate) fn send_packet_bytes(&mut self, packet: &[u8]) -> Result<(), PackageInstallError> {
        if self.session_unusable {
            return Err(PackageInstallError::Device(
                "transport session is unusable after a write failure or disconnect and cannot safely retry"
                    .to_owned(),
            ));
        }
        let result = match &mut self.link {
            SessionLink::Ble {
                runtime,
                peripheral,
                rx_char,
                notification_task: _,
            } => runtime.block_on(write_ble_uart_packet(peripheral, rx_char, packet)),
            SessionLink::Serial(serial) => match serial.writer.as_mut() {
                Some(writer) => write_serial_packet(writer.as_mut(), packet, SERIAL_WRITE_TIMEOUT),
                None => Err(PackageInstallError::Device(
                    "serial session has been closed".to_owned(),
                )),
            },
        };
        if result.is_err() {
            self.session_unusable = true;
        }
        result
    }

    fn query_fw_info_with_timeout(
        &mut self,
        timeout: Duration,
    ) -> Result<FwVersionInfo, PackageInstallError> {
        let request = encode_packet(&[COMM_FW_VERSION]);
        self.send_packet_bytes(&request)?;

        let response = self.recv_packet(COMM_FW_VERSION, timeout)?;
        parse_fw_version_info(&response)
    }

    fn recv_packet(
        &mut self,
        expected_command: u8,
        timeout: Duration,
    ) -> Result<Vec<u8>, PackageInstallError> {
        recv_packet_until(
            &self.responses,
            &mut self.decoder,
            expected_command,
            Instant::now() + timeout,
        )
        .map_err(|outcome| match outcome {
            RetryOutcome::Fatal(error) => {
                self.session_unusable = true;
                error
            }
            RetryOutcome::Retryable(error) => error,
        })
    }
}

fn recv_packet_until(
    responses: &Receiver<Vec<u8>>,
    decoder: &mut PacketDecoder,
    expected_command: u8,
    deadline: Instant,
) -> Result<Vec<u8>, RetryOutcome<PackageInstallError>> {
    let timeout_error = || {
        RetryOutcome::Retryable(PackageInstallError::Device(
            "timed out waiting for a VESC reply".to_owned(),
        ))
    };

    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            return Err(timeout_error());
        }

        let bytes = match responses.recv_timeout(remaining) {
            Ok(bytes) => bytes,
            Err(RecvTimeoutError::Timeout) => return Err(timeout_error()),
            Err(RecvTimeoutError::Disconnected) => {
                return Err(RetryOutcome::Fatal(PackageInstallError::Device(
                    "VESC device disconnected or response stream closed while waiting for a reply"
                        .to_owned(),
                )));
            }
        };
        let packets = decoder.push(&bytes).map_err(|_| {
            RetryOutcome::Retryable(PackageInstallError::Device(
                "failed to decode a VESC reply".to_owned(),
            ))
        })?;
        for packet in packets {
            if packet.first().copied() == Some(expected_command) {
                return Ok(packet);
            }
        }
    }
}

fn spinner_style() -> ProgressStyle {
    ProgressStyle::with_template("{spinner:.cyan} {msg} [{elapsed_precise}]")
        .expect("valid spinner template")
        .tick_strings(&["⠋", "⠙", "⠹", "⠸", "⠼", "⠴", "⠦", "⠧", "⠇", "⠏"])
}

fn bar_style() -> ProgressStyle {
    ProgressStyle::with_template(
        "{spinner:.cyan} {msg} [{bar:36.cyan/blue}] {bytes}/{total_bytes} {percent:>3}% {bytes_per_sec} {eta}",
    )
    .expect("valid progress template")
    .progress_chars("=>-")
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RetryOutcome<E> {
    Retryable(E),
    Fatal(E),
}

fn retry_unless_fatal<T, E>(
    attempts: usize,
    retry_delay: Duration,
    mut operation: impl FnMut() -> Result<T, RetryOutcome<E>>,
) -> Result<T, E> {
    debug_assert!(attempts > 0);
    for attempt in 0..attempts {
        match operation() {
            Ok(value) => return Ok(value),
            Err(RetryOutcome::Fatal(error)) => return Err(error),
            Err(RetryOutcome::Retryable(error)) => {
                if attempt + 1 == attempts {
                    return Err(error);
                }
                if !retry_delay.is_zero() {
                    thread::sleep(retry_delay);
                }
            }
        }
    }
    unreachable!("attempts > 0 guaranteed by debug_assert")
}

fn drain_response_channel(responses: &Receiver<Vec<u8>>) {
    while responses.try_recv().is_ok() {}
}

fn clear_response_state(decoder: &mut PacketDecoder, responses: &Receiver<Vec<u8>>) {
    decoder.clear();
    drain_response_channel(responses);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ProgressMode {
    Hidden,
    Tty,
    PlainLog,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct ProgressEnv<'a> {
    stderr_is_tty: bool,
    force_plain: bool,
    term: Option<&'a str>,
    unset_term_is_dumb: bool,
    ci: Option<&'a str>,
    no_color: Option<&'a str>,
}

fn is_truthy_env(value: Option<&str>) -> bool {
    let Some(trimmed) = value.map(str::trim) else {
        return false;
    };
    !trimmed.is_empty()
        && !trimmed.eq_ignore_ascii_case("0")
        && !trimmed.eq_ignore_ascii_case("false")
        && !trimmed.eq_ignore_ascii_case("no")
}

fn is_dumb_term(term: Option<&str>, unset_term_is_dumb: bool) -> bool {
    let Some(trimmed) = term.map(str::trim) else {
        return unset_term_is_dumb;
    };
    trimmed.is_empty()
        || trimmed.eq_ignore_ascii_case("dumb")
        || trimmed.eq_ignore_ascii_case("unknown")
}

impl ProgressMode {
    fn resolve(show_progress: bool, env: ProgressEnv<'_>) -> Self {
        if !show_progress {
            Self::Hidden
        } else if env.force_plain
            || !env.stderr_is_tty
            || is_dumb_term(env.term, env.unset_term_is_dumb)
            || is_truthy_env(env.ci)
            || env.no_color.is_some_and(|value| !value.is_empty())
        {
            Self::PlainLog
        } else {
            Self::Tty
        }
    }

    fn from_process_env(show_progress: bool, force_plain: bool) -> Self {
        let term = std::env::var("TERM").ok();
        let ci = std::env::var("CI").ok();
        let no_color = std::env::var("NO_COLOR").ok();
        let env_plain = ["CARGO_VESCPKG_PLAIN_PROGRESS", "VESCPKG_PLAIN_PROGRESS"]
            .into_iter()
            .any(|name| {
                std::env::var(name)
                    .ok()
                    .is_some_and(|value| is_truthy_env(Some(value.as_str())))
            });
        let resolved = Self::resolve(
            show_progress,
            ProgressEnv {
                stderr_is_tty: std::io::stderr().is_terminal(),
                force_plain: force_plain || env_plain,
                term: term.as_deref(),
                unset_term_is_dumb: cfg!(not(windows)),
                ci: ci.as_deref(),
                no_color: no_color.as_deref(),
            },
        );
        if resolved == Self::Tty && indicatif::ProgressDrawTarget::stderr().is_hidden() {
            Self::PlainLog
        } else {
            resolved
        }
    }
}

struct StageReporter<'a> {
    mode: ProgressMode,
    bar: &'a ProgressBar,
    prefix: Option<&'a str>,
}

impl<'a> StageReporter<'a> {
    const fn new(mode: ProgressMode, bar: &'a ProgressBar, prefix: Option<&'a str>) -> Self {
        Self { mode, bar, prefix }
    }

    fn report(&self, stage: &str) {
        self.report_to(stage, &mut std::io::stderr());
    }

    fn info(&self, message: &str) {
        self.info_to(message, &mut std::io::stderr());
    }

    fn report_to(&self, stage: &str, writer: &mut dyn Write) {
        match self.mode {
            ProgressMode::Hidden => {}
            ProgressMode::Tty => {
                let message = match self.prefix {
                    Some(prefix) => format!("{prefix}: {stage}"),
                    None => stage.to_owned(),
                };
                self.bar.set_message(message);
            }
            ProgressMode::PlainLog => match self.prefix {
                Some(prefix) => {
                    let _ = writeln!(writer, "{prefix}: {stage}...");
                }
                None => {
                    let _ = writeln!(writer, "{stage}...");
                }
            },
        }
    }

    fn info_to(&self, message: &str, writer: &mut dyn Write) {
        match self.mode {
            ProgressMode::Hidden => {}
            ProgressMode::Tty => {
                let formatted = match self.prefix {
                    Some(prefix) => format!("{prefix}: {message}"),
                    None => message.to_owned(),
                };
                self.bar.set_message(formatted);
            }
            ProgressMode::PlainLog => match self.prefix {
                Some(prefix) => {
                    let _ = writeln!(writer, "{prefix}: {message}");
                }
                None => {
                    let _ = writeln!(writer, "{message}");
                }
            },
        }
    }
}

fn target_progress_label(target: &LoopbackTarget) -> String {
    if let Some(port) = target.serial_port_path() {
        port.to_owned()
    } else if target.is_usb_auto() {
        "USB VESC".to_owned()
    } else if let Some(address) = target.address() {
        address.to_owned()
    } else if target.requires_explicit_match() {
        target.device_name_hint().to_owned()
    } else {
        "VESC BLE UART".to_owned()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PlainUploadProgress {
    total_bytes: usize,
    written_bytes: usize,
    next_percent_step: usize,
}

impl PlainUploadProgress {
    const STEP_PERCENT: usize = 10;

    fn new(total_bytes: usize) -> Self {
        Self {
            total_bytes,
            written_bytes: 0,
            next_percent_step: Self::STEP_PERCENT,
        }
    }

    fn advance(&mut self, bytes: usize) -> Option<(usize, usize)> {
        self.written_bytes = self
            .written_bytes
            .saturating_add(bytes)
            .min(self.total_bytes);
        if self.total_bytes == 0 {
            return None;
        }
        let percent = self.written_bytes.saturating_mul(100) / self.total_bytes;
        if percent < self.next_percent_step || percent >= 100 {
            return None;
        }
        while self.next_percent_step <= percent {
            self.next_percent_step += Self::STEP_PERCENT;
        }
        Some((self.written_bytes, percent))
    }
}

/// BLE UART transport used by package install and erase flows.
#[derive(Debug)]
pub struct BtlePackageInstallTransport {
    runtime: Runtime,
    session: RefCell<Option<VescSession>>,
    target: RefCell<Option<LoopbackTarget>>,
    connected_peripheral_id: RefCell<Option<PeripheralId>>,
    progress: ProgressMode,
}

impl BtlePackageInstallTransport {
    /// Creates a BLE package install transport with its own single-worker runtime.
    ///
    /// # Errors
    ///
    /// Returns an error when the BLE runtime cannot be initialized.
    pub fn new() -> Result<Self, PackageInstallError> {
        Self::create(false, false)
    }

    pub(crate) fn new_with_progress_mode(
        plain_progress: bool,
    ) -> Result<Self, PackageInstallError> {
        Self::create(true, plain_progress)
    }

    fn create(show_progress: bool, plain_progress: bool) -> Result<Self, PackageInstallError> {
        let runtime = Builder::new_multi_thread()
            .enable_all()
            .worker_threads(1)
            .build()
            .map_err(|_| {
                PackageInstallError::Device("failed to start the BLE runtime".to_owned())
            })?;

        Ok(Self {
            runtime,
            session: RefCell::new(None),
            target: RefCell::new(None),
            connected_peripheral_id: RefCell::new(None),
            progress: ProgressMode::from_process_env(show_progress, plain_progress),
        })
    }

    fn spinner(&self, message: &str) -> ProgressBar {
        match self.progress {
            ProgressMode::Tty => {
                let progress = ProgressBar::new_spinner();
                progress.set_style(spinner_style());
                progress.set_message(message.to_owned());
                progress.enable_steady_tick(Duration::from_millis(80));
                progress
            }
            ProgressMode::Hidden | ProgressMode::PlainLog => ProgressBar::hidden(),
        }
    }

    fn progress_bar(&self, bytes: usize, message: &str) -> ProgressBar {
        match self.progress {
            ProgressMode::Tty => {
                let progress = ProgressBar::new(bytes as u64);
                progress.set_style(bar_style());
                progress.set_message(message.to_owned());
                progress
            }
            ProgressMode::Hidden | ProgressMode::PlainLog => ProgressBar::hidden(),
        }
    }

    fn with_spinner<T>(
        &self,
        message: &str,
        operation: impl FnOnce() -> Result<T, PackageInstallError>,
    ) -> Result<T, PackageInstallError> {
        self.with_spinner_stages(message, |_| operation())
    }

    fn with_spinner_stages<T>(
        &self,
        message: &str,
        operation: impl FnOnce(&StageReporter<'_>) -> Result<T, PackageInstallError>,
    ) -> Result<T, PackageInstallError> {
        if self.progress == ProgressMode::PlainLog {
            eprintln!("{message}...");
        }
        let progress = self.spinner(message);
        let reporter = StageReporter::new(self.progress, &progress, None);
        let result = operation(&reporter);
        match &result {
            Ok(_) => {
                progress.finish_with_message(format!("{message} done"));
                if self.progress == ProgressMode::PlainLog {
                    eprintln!("{message} done");
                }
            }
            Err(_) => {
                progress.abandon_with_message(format!("{message} failed"));
                if self.progress == ProgressMode::PlainLog {
                    eprintln!("{message} failed");
                }
            }
        }
        result
    }

    /// Opens a package install session to `target`.
    ///
    /// # Errors
    ///
    /// Returns an error when BLE discovery, connection, or firmware preflight fails.
    pub fn open(&self, target: LoopbackTarget) -> Result<(), PackageInstallError> {
        self.with_spinner_stages("Connecting to VESC", |reporter| {
            self.open_session_with_reporter(target, None, reporter)
        })
    }

    /// Opens a transport session without querying firmware metadata.
    ///
    /// # Errors
    ///
    /// Returns an error when discovery or connection fails.
    pub fn open_without_preflight(
        &self,
        target: LoopbackTarget,
    ) -> Result<(), PackageInstallError> {
        self.with_spinner_stages("Connecting to VESC", |reporter| {
            let session = self.open_raw_session(target, None, reporter)?;
            *self.session.borrow_mut() = Some(session);
            *self.target.borrow_mut() = None;
            *self.connected_peripheral_id.borrow_mut() = None;
            Ok(())
        })
    }

    /// Best-effort short-timeout stop used when normal preflight is unavailable.
    ///
    /// # Errors
    ///
    /// Returns an error when the stop command cannot be sent or decoded.
    pub fn stop_running_recovery(&self) -> Result<(), PackageInstallError> {
        self.send_with_attempts(
            COMM_LISP_SET_RUNNING,
            &[0],
            RECOVERY_SET_RUNNING_TIMEOUT,
            1,
            |response| parse_simple_ack(response, COMM_LISP_SET_RUNNING),
        )
    }

    /// Disconnects the active session, if one is open.
    pub fn close(&self) {
        self.close_session();
        *self.target.borrow_mut() = None;
        *self.connected_peripheral_id.borrow_mut() = None;
    }

    fn close_session(&self) {
        if let Some(session) = self.session.borrow_mut().take() {
            session.close();
        }
    }

    /// Exchanges one custom app-data payload with the installed package.
    ///
    /// # Errors
    ///
    /// Returns an error when the BLE write or package response fails.
    pub fn custom_app_data(
        &self,
        payload: &[u8],
        timeout: Duration,
    ) -> Result<Vec<u8>, PackageInstallError> {
        self.write_packet(COMM_CUSTOM_APP_DATA, payload)?;
        self.with_session(|session| session.receive_custom_app_data(timeout))
    }

    /// Reads one active package custom configuration.
    ///
    /// # Errors
    ///
    /// Returns an error when the BLE write or firmware response fails.
    pub fn custom_config(
        &self,
        index: u8,
        timeout: Duration,
    ) -> Result<Vec<u8>, PackageInstallError> {
        let response = self.write_command(COMM_GET_CUSTOM_CONFIG, &[index], timeout)?;
        match response.as_slice() {
            [COMM_GET_CUSTOM_CONFIG, response_index, config @ ..] if *response_index == index => {
                Ok(config.to_vec())
            }
            _ => Err(malformed_reply("unexpected custom-config reply")),
        }
    }

    /// Reads the firmware odometer and uptime without changing controller state.
    ///
    /// # Errors
    ///
    /// Returns an error when the BLE write or selective setup-values response fails.
    pub fn firmware_setup_values(
        &self,
        timeout: Duration,
    ) -> Result<FirmwareSetupValues, PackageInstallError> {
        let response = self.write_command(
            COMM_GET_VALUES_SETUP_SELECTIVE,
            &FIRMWARE_SETUP_ODOMETER_UPTIME_MASK.to_be_bytes(),
            timeout,
        )?;
        parse_firmware_setup_values(&response)
    }

    /// Reads the live firmware IMU AHRS settings.
    ///
    /// # Errors
    ///
    /// Returns an error when the BLE write, firmware response, or app configuration fails.
    pub fn firmware_imu_settings(
        &self,
        timeout: Duration,
    ) -> Result<FirmwareImuSettings, PackageInstallError> {
        let version = self.firmware_version()?;
        let response = self.write_command(COMM_GET_APPCONF, &[], timeout)?;
        parse_firmware_imu_settings(&response, app_config_imu_ahrs_offset(version)?)
    }

    /// Updates only the live firmware IMU AHRS settings without storing app configuration.
    ///
    /// # Errors
    ///
    /// Returns an error when a value is non-finite or the read-modify-write exchange fails.
    pub fn set_firmware_imu_settings_live(
        &self,
        settings: FirmwareImuSettings,
        timeout: Duration,
    ) -> Result<(), PackageInstallError> {
        self.set_firmware_imu_settings(settings, false, timeout)
    }

    /// Updates and stores the firmware IMU AHRS settings.
    ///
    /// # Errors
    ///
    /// Returns an error when a value is non-finite or the read-modify-write exchange fails.
    pub fn store_firmware_imu_settings(
        &self,
        settings: FirmwareImuSettings,
        timeout: Duration,
    ) -> Result<(), PackageInstallError> {
        self.set_firmware_imu_settings(settings, true, timeout)
    }

    fn set_firmware_imu_settings(
        &self,
        settings: FirmwareImuSettings,
        store: bool,
        timeout: Duration,
    ) -> Result<(), PackageInstallError> {
        if !settings.mahony_kp().is_finite()
            || !settings.mahony_ki().is_finite()
            || !settings.acceleration_confidence_decay().is_finite()
        {
            return Err(malformed_reply("firmware IMU settings must be finite"));
        }

        let offset = app_config_imu_ahrs_offset(self.firmware_version()?)?;
        let response = self.write_command(COMM_GET_APPCONF, &[], timeout)?;
        if response.first() != Some(&COMM_GET_APPCONF) {
            return Err(malformed_reply("unexpected app-config reply"));
        }
        let mut app_config = response[1..].to_vec();
        patch_firmware_imu_settings(&mut app_config, offset, settings)?;

        let command = if store {
            COMM_SET_APPCONF
        } else {
            COMM_SET_APPCONF_NO_STORE
        };
        let response = self.write_command(command, &app_config, timeout)?;
        if response.as_slice() == [command] {
            Ok(())
        } else {
            Err(malformed_reply("unexpected app-config set reply"))
        }
    }

    /// Reads Lisp evaluator runtime statistics without restarting it.
    ///
    /// # Errors
    ///
    /// Returns an error when the BLE write, firmware response, or stats payload fails.
    pub fn lisp_stats(&self, timeout: Duration) -> Result<LispStats, PackageInstallError> {
        let response = self.write_command(COMM_LISP_GET_STATS, &[0], timeout)?;
        parse_lisp_stats(&response)
    }

    /// Return the firmware version captured during preflight.
    ///
    /// # Errors
    ///
    /// Returns an error when no BLE session is open or preflight has not populated firmware metadata.
    pub fn firmware_version(&self) -> Result<FirmwareVersion, PackageInstallError> {
        self.with_session(|session| Ok(session.require_fw_info()?.version))
    }

    /// Return firmware QML and custom-config metadata captured during preflight.
    ///
    /// # Errors
    ///
    /// Returns an error when no BLE session is open or preflight has not populated firmware metadata.
    pub fn qml_app_metadata(&self) -> Result<QmlAppMetadata, PackageInstallError> {
        self.with_session(|session| {
            let info = session.require_fw_info()?;
            Ok(QmlAppMetadata {
                version: info.version,
                custom_config_num: info.custom_config_num,
                qml_app_flags: info.qml_app_flags,
                hw_conf_crc: info.hw_conf_crc,
            })
        })
    }

    /// Read back the raw `qCompress`-encoded QML App UI payload via `COMM_GET_QML_UI_APP`.
    ///
    /// Probes `(len = 0, offset = 0)` first to obtain the exact flash slot length before
    /// requesting payload bytes so short malformed slots do not stall waiting for extra bytes.
    ///
    /// # Errors
    ///
    /// Returns an error when BLE reads fail, time out, or return malformed chunk headers.
    pub fn read_qml_app(&self) -> Result<Vec<u8>, PackageInstallError> {
        let (total_len, probe_chunk) = self.read_qml_app_chunk(0, 0)?;
        if total_len == 0 {
            return Ok(Vec::new());
        }
        if total_len > QML_READ_MAX_SIZE {
            return Err(malformed_reply("device reported QML App size above limit"));
        }
        if !probe_chunk.is_empty() {
            return Err(malformed_reply(
                "device returned unexpected QML App bytes on length probe",
            ));
        }

        let mut data = Vec::with_capacity(total_len);
        while data.len() < total_len {
            let offset = data.len();
            let request_len = (total_len - offset).min(QML_READ_CHUNK_SIZE);
            let (chunk_total, chunk) = self.read_qml_app_chunk(request_len, offset)?;
            if chunk_total != total_len {
                return Err(malformed_reply(
                    "device changed QML App length mid-transfer",
                ));
            }
            if chunk.is_empty() {
                return Err(malformed_reply("device returned an empty QML App chunk"));
            }
            if chunk.len() > total_len - offset {
                return Err(malformed_reply("device returned extra QML App bytes"));
            }
            data.extend_from_slice(&chunk);
        }

        Ok(data)
    }

    fn read_qml_app_chunk(
        &self,
        len: usize,
        offset: usize,
    ) -> Result<(usize, Vec<u8>), PackageInstallError> {
        let len_i32 =
            i32::try_from(len).map_err(|_| malformed_reply("QML chunk length exceeds i32"))?;
        let offset_i32 =
            i32::try_from(offset).map_err(|_| malformed_reply("QML chunk offset exceeds i32"))?;
        let mut request = Vec::with_capacity(8);
        request.extend_from_slice(&len_i32.to_be_bytes());
        request.extend_from_slice(&offset_i32.to_be_bytes());

        retry_unless_fatal(QML_READ_ATTEMPTS, Duration::ZERO, || {
            self.write_command(COMM_GET_QML_UI_APP, &request, QML_READ_TIMEOUT)
                .and_then(|response| parse_qml_app_chunk(&response, offset))
                .map_err(|error| self.classify_retry_error(error))
        })
    }

    pub(crate) fn with_loopback_session<R>(
        &self,
        f: impl FnOnce(&mut VescSession) -> Result<R, LoopbackTransportError>,
    ) -> Result<R, LoopbackTransportError> {
        self.with_runtime_session(
            || LoopbackTransportError::Device("transport has not been opened".to_owned()),
            f,
        )
    }

    pub(crate) fn with_runtime_session<R, E>(
        &self,
        missing: impl FnOnce() -> E,
        f: impl FnOnce(&mut VescSession) -> Result<R, E>,
    ) -> Result<R, E> {
        let mut session = self.session.borrow_mut();
        let session = session.as_mut().ok_or_else(missing)?;
        f(session)
    }

    fn open_raw_session(
        &self,
        target: LoopbackTarget,
        expected_peripheral_id: Option<PeripheralId>,
        reporter: &StageReporter<'_>,
    ) -> Result<VescSession, PackageInstallError> {
        if target.is_serial() {
            reporter.report(&format!(
                "Opening serial port ({})",
                target_progress_label(&target)
            ));
            return open_serial_port_session(&target);
        }
        let runtime = self.runtime.handle().clone();
        self.runtime.block_on(async move {
            open_ble_session(target, expected_peripheral_id, runtime, reporter).await
        })
    }

    fn open_session_with_reporter(
        &self,
        target: LoopbackTarget,
        expected_peripheral_id: Option<PeripheralId>,
        reporter: &StageReporter<'_>,
    ) -> Result<(), PackageInstallError> {
        let session = self.open_raw_session(target.clone(), expected_peripheral_id, reporter)?;
        let peripheral_id = match &session.link {
            SessionLink::Ble { peripheral, .. } => Some(peripheral.id()),
            SessionLink::Serial(_) => None,
        };
        self.finalize_open_session(session, reporter)?;
        *self.target.borrow_mut() = Some(target);
        *self.connected_peripheral_id.borrow_mut() = peripheral_id;
        Ok(())
    }

    fn finalize_open_session(
        &self,
        mut session: VescSession,
        reporter: &StageReporter<'_>,
    ) -> Result<(), PackageInstallError> {
        reporter.report("Querying VESC firmware info");
        let fw_info = match session.query_fw_info_with_retries(
            FW_VERSION_OPEN_ATTEMPTS,
            FW_VERSION_OPEN_RETRY_DELAY,
            |attempt, attempts| {
                reporter.report(&format!(
                    "Retrying VESC firmware info ({attempt}/{attempts})"
                ));
            },
        ) {
            Ok(info) => info,
            Err(error) => {
                session.close();
                return Err(error);
            }
        };
        session.fw_info = Some(fw_info);
        if let SessionLink::Ble { peripheral, .. } = &session.link {
            self.runtime.block_on(refresh_ble_mtu_if_needed(peripheral));
        }
        reporter.info(&format!(
            "Connected (firmware {}.{}, {})",
            fw_info.version.major(),
            fw_info.version.minor(),
            session.transport_chunk_summary(),
        ));
        *self.session.borrow_mut() = Some(session);
        Ok(())
    }

    #[cfg(test)]
    fn open_serial_stream_for_test(
        &self,
        reader: Box<dyn Read + Send>,
        writer: Box<dyn Write + Send>,
        run_preflight: bool,
    ) -> Result<(), PackageInstallError> {
        let session = open_serial_stream_session(reader, writer);
        if run_preflight {
            let hidden_bar = ProgressBar::hidden();
            let reporter = StageReporter::new(self.progress, &hidden_bar, None);
            self.finalize_open_session(session, &reporter)
        } else {
            *self.session.borrow_mut() = Some(session);
            Ok(())
        }
    }

    fn with_session<R>(
        &self,
        f: impl FnOnce(&mut VescSession) -> Result<R, PackageInstallError>,
    ) -> Result<R, PackageInstallError> {
        let mut session = self.session.borrow_mut();
        let session = session.as_mut().ok_or_else(|| {
            PackageInstallError::Device("transport has not been opened".to_owned())
        })?;
        f(session)
    }

    fn classify_retry_error(
        &self,
        error: PackageInstallError,
    ) -> RetryOutcome<PackageInstallError> {
        // Once an outbound BLE packet write fails/times out or the link disconnects,
        // CoreBluetooth's TX queue and peer UART decoder can hold partial frames,
        // and any retry would either corrupt framing or mask the disconnect diagnostic.
        if self
            .session
            .borrow()
            .as_ref()
            .is_some_and(|session| session.session_unusable)
        {
            RetryOutcome::Fatal(error)
        } else {
            RetryOutcome::Retryable(error)
        }
    }

    fn write_command(
        &self,
        command: u8,
        payload: &[u8],
        timeout: Duration,
    ) -> Result<Vec<u8>, PackageInstallError> {
        self.write_packet(command, payload)?;
        self.with_session(|session| session.recv_packet(command, timeout))
    }

    fn write_packet(&self, command: u8, payload: &[u8]) -> Result<(), PackageInstallError> {
        let packet = build_command_packet(command, payload);
        self.with_session(|session| {
            session.clear_packet_state();
            session.send_packet_bytes(&packet)
        })
    }

    fn send_with_retries(
        &self,
        command: u8,
        payload: &[u8],
        timeout: Duration,
        response_is_ok: impl FnMut(&[u8]) -> Result<bool, PackageInstallError>,
    ) -> Result<(), PackageInstallError> {
        self.send_with_attempts(command, payload, timeout, WRITE_RETRIES, response_is_ok)
    }

    fn send_with_attempts(
        &self,
        command: u8,
        payload: &[u8],
        timeout: Duration,
        attempts: usize,
        mut response_is_ok: impl FnMut(&[u8]) -> Result<bool, PackageInstallError>,
    ) -> Result<(), PackageInstallError> {
        retry_unless_fatal(attempts, Duration::ZERO, || {
            let result = self
                .write_command(command, payload, timeout)
                .and_then(|response| {
                    if response_is_ok(&response)? {
                        Ok(())
                    } else {
                        Err(PackageInstallError::Device(
                            "device rejected the package write".to_owned(),
                        ))
                    }
                });
            result.map_err(|error| self.classify_retry_error(error))
        })
    }

    fn expect_erase_ok(
        &self,
        command: u8,
        payload: &[u8],
        timeout: Duration,
    ) -> Result<(), PackageInstallError> {
        let response = retry_unless_fatal(ERASE_ATTEMPTS, Duration::ZERO, || {
            self.write_command(command, payload, timeout)
                .map_err(|error| self.classify_retry_error(error))
        })?;
        if parse_simple_ack(&response, command)? {
            Ok(())
        } else {
            Err(PackageInstallError::Device(
                "device rejected the package erase".to_owned(),
            ))
        }
    }

    fn expect_write_ok(
        &self,
        command: u8,
        payload: &[u8],
        timeout: Duration,
    ) -> Result<(), PackageInstallError> {
        self.send_with_retries(command, payload, timeout, |response| {
            parse_write_ack(response, command)
        })
    }

    fn can_reconnect_after_upload_failure(&self, error: &PackageInstallError) -> bool {
        if is_device_rejection_error(error) {
            return false;
        }
        let has_ble_target = self
            .target
            .borrow()
            .as_ref()
            .is_some_and(|target| !target.is_serial());
        let has_ble_identity = self.connected_peripheral_id.borrow().is_some();
        if !has_ble_target || !has_ble_identity {
            return false;
        }
        self.session
            .borrow()
            .as_ref()
            .is_some_and(|session| session.session_unusable && session.link.is_ble())
    }

    fn upload_code(
        &self,
        command: u8,
        payload: &[u8],
        label: &str,
    ) -> Result<(), PackageInstallError> {
        let progress = self.progress_bar(payload.len(), label);
        let plain_progress = (self.progress == ProgressMode::PlainLog).then(|| {
            let summary = self
                .with_session(|session| Ok(session.transport_chunk_summary()))
                .unwrap_or_else(|_| format!("{BLE_WRITE_CHUNK_SIZE}-byte BLE chunks"));
            eprintln!(
                "{label} ({total} bytes, {summary})...",
                total = payload.len()
            );
            PlainUploadProgress::new(payload.len())
        });

        struct TransportUploadOps<'a> {
            transport: &'a BtlePackageInstallTransport,
            command: u8,
            label: &'a str,
            progress: &'a ProgressBar,
            plain_progress: Option<PlainUploadProgress>,
        }

        impl ResumableUploadOps for TransportUploadOps<'_> {
            fn write_chunk(&mut self, command_payload: &[u8]) -> Result<(), UploadChunkFailure> {
                self.transport
                    .expect_write_ok(self.command, command_payload, WRITE_RESPONSE_TIMEOUT)
                    .map_err(|error| UploadChunkFailure {
                        reconnectable: self.transport.can_reconnect_after_upload_failure(&error),
                        error,
                    })
            }

            fn reconnect(&mut self) -> Result<(), PackageInstallError> {
                let target = self.transport.target.borrow().clone().ok_or_else(|| {
                    PackageInstallError::Device(
                        "cannot reconnect BLE upload without an open target".to_owned(),
                    )
                })?;
                let expected_peripheral_id = self
                    .transport
                    .connected_peripheral_id
                    .borrow()
                    .clone()
                    .ok_or_else(|| {
                        PackageInstallError::Device(
                            "cannot reconnect BLE upload without a recorded peripheral identity"
                                .to_owned(),
                        )
                    })?;
                // Close the poisoned session first so CoreBluetooth drops its old CBPeripheral
                // and any stalled write_without_response_queue before rescanning.
                self.transport.close_session();
                thread::sleep(BLE_RECONNECT_SETTLE_DELAY);
                let reconnect_prefix = format!("{} (reconnect)", self.label);
                let reporter = StageReporter::new(
                    self.transport.progress,
                    self.progress,
                    Some(&reconnect_prefix),
                );
                self.transport.open_session_with_reporter(
                    target,
                    Some(expected_peripheral_id),
                    &reporter,
                )?;
                self.progress.set_message(self.label.to_owned());
                Ok(())
            }

            fn on_chunk_written(&mut self, bytes: usize) {
                self.progress.inc(bytes as u64);
                if let Some(plain) = self.plain_progress.as_mut()
                    && let Some((written, percent)) = plain.advance(bytes)
                {
                    eprintln!(
                        "{label}: {written}/{total} bytes ({percent}%)",
                        label = self.label,
                        total = plain.total_bytes
                    );
                }
            }

            fn on_reconnecting(
                &mut self,
                attempt: usize,
                max_attempts: usize,
                byte_offset: usize,
                total_bytes: usize,
                error: &PackageInstallError,
            ) {
                self.progress.set_message(format!(
                    "{label} (reconnecting {attempt}/{max_attempts})",
                    label = self.label
                ));
                if self.plain_progress.is_some() {
                    eprintln!(
                        "{label}: BLE write interrupted at {byte_offset}/{total_bytes} ({error}); reconnecting ({attempt}/{max_attempts})...",
                        label = self.label,
                    );
                }
            }
        }

        let mut ops = TransportUploadOps {
            transport: self,
            command,
            label,
            progress: &progress,
            plain_progress,
        };

        match run_resumable_upload(&mut ops, payload, label, UPLOAD_RECONNECT_ATTEMPTS) {
            Ok(()) => {
                progress.finish_with_message(format!("{label} done"));
                if let Some(plain) = ops.plain_progress {
                    eprintln!("{label} done ({total} bytes)", total = plain.total_bytes);
                }
                Ok(())
            }
            Err(error) => {
                progress.abandon_with_message(format!("{label} failed"));
                if let Some(plain) = ops.plain_progress.as_ref() {
                    eprintln!(
                        "{label} failed ({written}/{total} bytes)",
                        written = plain.written_bytes,
                        total = plain.total_bytes
                    );
                }
                Err(error)
            }
        }
    }

    fn write_without_reply(&self, command: u8, payload: &[u8]) -> Result<(), PackageInstallError> {
        // Source: third_party/vesc_tool/codeloader.cpp:1014-1016 and
        // third_party/vesc_tool/commands.cpp:2234-2240 send lispSetRunning(1)
        // without waiting for lispRunningResRx.
        self.write_packet(command, payload)
    }
}

fn is_device_rejection_error(error: &PackageInstallError) -> bool {
    match error {
        PackageInstallError::Device(message) => {
            message.contains("device rejected the package write")
                || message.contains("device rejected the package erase")
        }
        PackageInstallError::Io(_) | PackageInstallError::InvalidPackage(_) => false,
    }
}

#[derive(Debug)]
struct UploadChunkFailure {
    error: PackageInstallError,
    reconnectable: bool,
}

trait ResumableUploadOps {
    fn write_chunk(&mut self, command_payload: &[u8]) -> Result<(), UploadChunkFailure>;
    fn reconnect(&mut self) -> Result<(), PackageInstallError>;
    fn on_chunk_written(&mut self, bytes: usize);
    fn on_reconnecting(
        &mut self,
        attempt: usize,
        max_attempts: usize,
        byte_offset: usize,
        total_bytes: usize,
        error: &PackageInstallError,
    );
}

fn format_upload_failure(
    label: &str,
    byte_offset: usize,
    total_bytes: usize,
    reconnect_attempts: usize,
    error: PackageInstallError,
) -> PackageInstallError {
    let context = if reconnect_attempts == 0 {
        format!("{label} failed at offset {byte_offset}/{total_bytes}")
    } else {
        format!(
            "{label} failed at offset {byte_offset}/{total_bytes} after {reconnect_attempts} BLE reconnect attempt(s)"
        )
    };
    match error {
        PackageInstallError::Device(reason) => {
            PackageInstallError::Device(format!("{context}: {reason}"))
        }
        PackageInstallError::Io(reason) => PackageInstallError::Io(format!("{context}: {reason}")),
        PackageInstallError::InvalidPackage(reason) => PackageInstallError::InvalidPackage(reason),
    }
}

// Each COMM_QMLUI_WRITE / COMM_LISP_WRITE_CODE packet carries an explicit u32
// byte offset into already-erased flash, so after a BLE disconnect or stalled
// CoreBluetooth write queue we can reopen the link and resume from byte_offset
// without re-erasing flash.
fn run_resumable_upload<Ops: ResumableUploadOps>(
    ops: &mut Ops,
    payload: &[u8],
    label: &str,
    max_reconnect_attempts: usize,
) -> Result<(), PackageInstallError> {
    let total_bytes = payload.len();
    let mut reconnect_attempts = 0_usize;

    for (chunk_idx, chunk) in payload.chunks(CHUNK_SIZE).enumerate() {
        let byte_offset = chunk_idx * CHUNK_SIZE;
        let mut command_payload = Vec::with_capacity(4 + chunk.len());
        command_payload.extend_from_slice(
            &u32::try_from(byte_offset)
                .expect("upload offset fits VESC wire field")
                .to_be_bytes(),
        );
        command_payload.extend_from_slice(chunk);

        loop {
            match ops.write_chunk(&command_payload) {
                Ok(()) => {
                    ops.on_chunk_written(chunk.len());
                    break;
                }
                Err(failure) => {
                    if !failure.reconnectable || reconnect_attempts >= max_reconnect_attempts {
                        return Err(format_upload_failure(
                            label,
                            byte_offset,
                            total_bytes,
                            reconnect_attempts,
                            failure.error,
                        ));
                    }

                    let mut last_error = failure.error;
                    loop {
                        reconnect_attempts += 1;
                        ops.on_reconnecting(
                            reconnect_attempts,
                            max_attempts_nonzero(max_reconnect_attempts),
                            byte_offset,
                            total_bytes,
                            &last_error,
                        );
                        match ops.reconnect() {
                            Ok(()) => break,
                            Err(reconnect_error) => {
                                last_error = reconnect_error;
                                if reconnect_attempts >= max_reconnect_attempts {
                                    return Err(format_upload_failure(
                                        label,
                                        byte_offset,
                                        total_bytes,
                                        reconnect_attempts,
                                        last_error,
                                    ));
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    Ok(())
}

const fn max_attempts_nonzero(max_attempts: usize) -> usize {
    if max_attempts == 0 { 1 } else { max_attempts }
}

impl PackageInstallTransport for BtlePackageInstallTransport {
    fn has_qml_app(&self) -> Result<bool, PackageInstallError> {
        self.with_session(|session| Ok(session.require_fw_info()?.has_qml_app()))
    }

    fn erase_qml(&self, bytes: usize) -> Result<(), PackageInstallError> {
        self.with_spinner("Erasing QML", || {
            self.expect_erase_ok(
                COMM_QMLUI_ERASE,
                &i32::try_from(bytes)
                    .map_err(|_| {
                        PackageInstallError::Device("QML erase size exceeds VESC limit".to_owned())
                    })?
                    .to_be_bytes(),
                ERASE_RESPONSE_TIMEOUT,
            )
        })
    }

    fn upload_qml(&self, qml: &[u8], fullscreen: bool) -> Result<(), PackageInstallError> {
        let payload = build_qml_upload_payload(qml, fullscreen)?;
        self.upload_code(COMM_QMLUI_WRITE, &payload, "Uploading QML")
    }

    fn erase_lisp(&self, bytes: usize) -> Result<(), PackageInstallError> {
        self.with_spinner("Erasing Lisp", || {
            self.expect_erase_ok(
                COMM_LISP_ERASE_CODE,
                &i32::try_from(bytes)
                    .map_err(|_| {
                        PackageInstallError::Device("Lisp erase size exceeds VESC limit".to_owned())
                    })?
                    .to_be_bytes(),
                ERASE_RESPONSE_TIMEOUT,
            )
        })
    }

    fn upload_lisp(&self, lisp: &[u8]) -> Result<(), PackageInstallError> {
        let hw_type = self.with_session(|session| Ok(session.require_fw_info()?.hw_type))?;
        let payload = build_lisp_upload_payload(lisp, hw_type)?;
        self.upload_code(COMM_LISP_WRITE_CODE, &payload, "Uploading Lisp")?;

        // Source: third_party/vesc_tool/codeloader.cpp:1012-1027 starts Lisp
        // immediately after upload completes before the 500 ms reload settle.
        self.with_session(|session| {
            session.clear_packet_state();
            Ok(())
        })?;

        Ok(())
    }

    fn set_running(&self, running: bool) -> Result<(), PackageInstallError> {
        self.with_spinner("Starting Lisp", || {
            self.write_without_reply(COMM_LISP_SET_RUNNING, &[u8::from(running)])
        })
    }

    fn reload_firmware(&self) -> Result<(), PackageInstallError> {
        self.with_spinner_stages("Reloading package state", |reporter| {
            thread::sleep(POST_PACKAGE_INSTALL_SETTLE);
            self.with_session(|session| {
                session.fw_info = Some(session.query_fw_info_with_retries(
                    FW_VERSION_OPEN_ATTEMPTS,
                    FW_VERSION_OPEN_RETRY_DELAY,
                    |attempt, attempts| {
                        reporter.report(&format!(
                            "Retrying VESC firmware info ({attempt}/{attempts})"
                        ));
                    },
                )?);
                Ok(())
            })
        })
    }
}

impl Drop for BtlePackageInstallTransport {
    fn drop(&mut self) {
        if Handle::try_current().is_ok() {
            drop(self.session.borrow_mut().take());
        } else {
            self.close();
        }
    }
}

fn is_vesc_usb_port(info: &SerialPortInfo) -> bool {
    let SerialPortType::UsbPort(usb) = &info.port_type else {
        return false;
    };
    (usb.vid == STM32_USB_VID && usb.pid == STM32_VCP_PID)
        || (usb.vid == ESP32_USB_VID && usb.pid == ESP32_JTAG_PID)
}

fn select_usb_vesc_port(ports: &[SerialPortInfo]) -> Result<String, PackageInstallError> {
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

fn write_serial_packet(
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
            Err(error)
                if matches!(
                    error.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) =>
            {
                if Instant::now() >= deadline {
                    return Err(PackageInstallError::Device(
                        "timed out waiting for serial write".to_owned(),
                    ));
                }
                if matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) {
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
fn enable_nonblocking_serial(fd: std::os::fd::RawFd) -> Result<(), PackageInstallError> {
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

fn open_serial_port_session(target: &LoopbackTarget) -> Result<VescSession, PackageInstallError> {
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
trait PolledSerialPort: Read + Write + Send + 'static {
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
fn open_polled_serial_session<T: PolledSerialPort>(port: T) -> VescSession {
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
                            Err(error)
                                if matches!(
                                    error.kind(),
                                    ErrorKind::TimedOut
                                        | ErrorKind::Interrupted
                                        | ErrorKind::WouldBlock
                                ) =>
                            {
                                PollRead::Transient
                            }
                            Err(_) => PollRead::Closed,
                        }
                    }
                    Err(error)
                        if matches!(
                            error.kind(),
                            ErrorKind::TimedOut | ErrorKind::Interrupted | ErrorKind::WouldBlock
                        ) =>
                    {
                        PollRead::Transient
                    }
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
        fw_info: None,
        session_unusable: false,
    }
}

#[cfg(any(unix, test))]
fn open_serial_stream_session(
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
                Err(error)
                    if matches!(
                        error.kind(),
                        ErrorKind::TimedOut | ErrorKind::Interrupted | ErrorKind::WouldBlock
                    ) => {}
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
        fw_info: None,
        session_unusable: false,
    }
}

async fn await_ble_step<F, T, E>(
    timeout: Duration,
    timeout_message: &str,
    error_message: &str,
    future: F,
) -> Result<T, PackageInstallError>
where
    F: std::future::Future<Output = Result<T, E>>,
{
    match time::timeout(timeout, future).await {
        Ok(Ok(value)) => Ok(value),
        Ok(Err(_)) => Err(PackageInstallError::Device(error_message.to_owned())),
        Err(_) => Err(PackageInstallError::Device(timeout_message.to_owned())),
    }
}

async fn run_connect_with_cleanup<ConnectFut, SetupFut, DisconnectFut, T, E>(
    connect_timeout: Duration,
    disconnect_timeout: Duration,
    connect: ConnectFut,
    setup: impl FnOnce() -> SetupFut,
    disconnect: impl FnOnce() -> DisconnectFut,
) -> Result<T, PackageInstallError>
where
    ConnectFut: std::future::Future<Output = Result<(), E>>,
    SetupFut: std::future::Future<Output = Result<T, PackageInstallError>>,
    DisconnectFut: std::future::Future<Output = Result<(), E>>,
{
    let connect_result = time::timeout(connect_timeout, connect).await;
    match connect_result {
        Ok(Ok(())) => {}
        Ok(Err(_)) => {
            let _ = time::timeout(disconnect_timeout, disconnect()).await;
            return Err(PackageInstallError::Device(
                "failed to connect to the BLE device".to_owned(),
            ));
        }
        Err(_) => {
            let _ = time::timeout(disconnect_timeout, disconnect()).await;
            return Err(PackageInstallError::Device(
                "timed out connecting to the BLE device".to_owned(),
            ));
        }
    }

    match setup().await {
        Ok(value) => Ok(value),
        Err(error) => {
            let _ = time::timeout(disconnect_timeout, disconnect()).await;
            Err(error)
        }
    }
}

async fn open_ble_session(
    target: LoopbackTarget,
    expected_peripheral_id: Option<PeripheralId>,
    runtime: Handle,
    reporter: &StageReporter<'_>,
) -> Result<VescSession, PackageInstallError> {
    reporter.report("Initializing Bluetooth");
    let manager = await_ble_step(
        CONNECT_TIMEOUT,
        "timed out initializing Bluetooth",
        "failed to initialize Bluetooth",
        Manager::new(),
    )
    .await?;
    let adapters = await_ble_step(
        CONNECT_TIMEOUT,
        "timed out enumerating Bluetooth adapters",
        "failed to enumerate Bluetooth adapters",
        manager.adapters(),
    )
    .await?;
    let adapter = adapters
        .into_iter()
        .next()
        .ok_or_else(|| PackageInstallError::Device("no Bluetooth adapter found".to_owned()))?;

    reporter.report(&format!(
        "Scanning for BLE device ({})",
        target_progress_label(&target)
    ));
    await_ble_step(
        SCAN_TIMEOUT,
        "timed out starting BLE scan",
        "failed to start BLE scan",
        adapter.start_scan(vesc_tool_scan_filter()),
    )
    .await?;

    let discovery = time::timeout(
        SCAN_TIMEOUT,
        find_matching_peripheral(&adapter, &target, expected_peripheral_id.as_ref()),
    )
    .await;
    let _ = time::timeout(BLE_SETUP_TIMEOUT, adapter.stop_scan()).await;
    let peripheral = discovery
        .map_err(|_| {
            PackageInstallError::Device("scan timed out while opening the BLE transport".to_owned())
        })?
        .map_err(|error| map_discovery_error(&error))?;

    reporter.report("Connecting to BLE device");
    let (rx_char, responses_rx, notification_task) = run_connect_with_cleanup(
        CONNECT_TIMEOUT,
        BLE_DISCONNECT_TIMEOUT,
        peripheral.connect(),
        || async {
            reporter.report("Discovering BLE services");
            await_ble_step(
                CONNECT_TIMEOUT,
                "timed out discovering BLE services",
                "missing BLE package service",
                peripheral.discover_services(),
            )
            .await?;

            let characteristics = peripheral.characteristics();
            let rx_char = characteristics
                .iter()
                .find(|characteristic| characteristic.uuid == VESC_BLE_UART_RX_UUID)
                .cloned()
                .ok_or_else(|| {
                    PackageInstallError::Device("missing BLE RX characteristic".to_owned())
                })?;
            let tx_char = characteristics
                .iter()
                .find(|characteristic| characteristic.uuid == VESC_BLE_UART_TX_UUID)
                .cloned()
                .ok_or_else(|| {
                    PackageInstallError::Device("missing BLE TX characteristic".to_owned())
                })?;

            reporter.report("Subscribing to BLE UART notifications");
            let (responses_tx, responses_rx) = mpsc::channel();
            let notification_uuid = tx_char.uuid;
            let peripheral_id = peripheral.id();
            let mut adapter_events = time::timeout(BLE_SETUP_TIMEOUT, adapter.events())
                .await
                .ok()
                .and_then(Result::ok);
            let mut notifications = await_ble_step(
                CONNECT_TIMEOUT,
                "timed out opening BLE TX notification stream",
                "missing BLE TX characteristic",
                peripheral.notifications(),
            )
            .await?;

            await_ble_step(
                CONNECT_TIMEOUT,
                "timed out subscribing to BLE TX notifications",
                "failed to subscribe to BLE TX notifications",
                peripheral.subscribe(&tx_char),
            )
            .await?;

            refresh_ble_mtu_if_needed(&peripheral).await;

            let notification_task = AbortOnDropTask(tokio::spawn(async move {
                // Keep the adapter alive while its event stream is polled (required by WinRT).
                let _adapter = adapter;
                loop {
                    let next_notification = notifications.next();
                    let next_disconnect = wait_for_disconnect(&mut adapter_events, &peripheral_id);
                    let next_notification = pin!(next_notification);
                    let next_disconnect = pin!(next_disconnect);
                    match select(next_notification, next_disconnect).await {
                        Either::Left((Some(notification), _)) => {
                            if notification.uuid == notification_uuid
                                && responses_tx.send(notification.value).is_err()
                            {
                                break;
                            }
                        }
                        Either::Left((None, _)) | Either::Right(((), _)) => break,
                    }
                }
            }));

            Ok((rx_char, responses_rx, notification_task))
        },
        || peripheral.disconnect(),
    )
    .await?;

    Ok(VescSession {
        link: SessionLink::Ble {
            runtime,
            peripheral,
            rx_char,
            notification_task,
        },
        responses: responses_rx,
        decoder: PacketDecoder::default(),
        fw_info: None,
        session_unusable: false,
    })
}

async fn wait_for_disconnect(
    events: &mut Option<Pin<Box<dyn Stream<Item = CentralEvent> + Send>>>,
    peripheral_id: &PeripheralId,
) {
    let Some(stream) = events.as_mut() else {
        std::future::pending::<()>().await;
        return;
    };
    loop {
        match stream.next().await {
            Some(CentralEvent::DeviceDisconnected(id)) if id == *peripheral_id => return,
            Some(_) => {}
            None => {
                *events = None;
                std::future::pending::<()>().await;
                return;
            }
        }
    }
}

async fn refresh_ble_mtu_if_needed(peripheral: &Peripheral) {
    // CoreBluetooth and BlueZ can finalize ATT MTU exchange asynchronously after
    // initial service discovery; re-discovering refreshes peripheral.mtu().
    // WinRT tracks MTU via MaxPduSizeChanged and does not need rediscovery.
    if cfg!(any(
        target_os = "macos",
        target_os = "ios",
        target_os = "linux"
    )) && peripheral.mtu() <= BLE_DEFAULT_MTU
    {
        let _ = time::timeout(MTU_REFRESH_TIMEOUT, peripheral.discover_services()).await;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct BleChunkWriteStep {
    write_type: WriteType,
    delay_after: Duration,
}

fn plan_ble_chunk_write(
    apple_corebluetooth: bool,
    rx_properties: CharPropFlags,
    chunk_idx: usize,
    total_chunks: usize,
) -> BleChunkWriteStep {
    let supports_without_response = rx_properties.contains(CharPropFlags::WRITE_WITHOUT_RESPONSE);
    let supports_with_response = rx_properties.contains(CharPropFlags::WRITE);

    if !supports_without_response && supports_with_response {
        return BleChunkWriteStep {
            write_type: WriteType::WithResponse,
            delay_after: Duration::ZERO,
        };
    }

    if !apple_corebluetooth {
        return BleChunkWriteStep {
            write_type: WriteType::WithoutResponse,
            delay_after: Duration::ZERO,
        };
    }

    if supports_with_response && total_chunks <= BLE_SMALL_CHUNK_COUNT_THRESHOLD {
        return BleChunkWriteStep {
            write_type: WriteType::WithResponse,
            delay_after: Duration::ZERO,
        };
    }

    let is_last_chunk = chunk_idx + 1 >= total_chunks;
    if supports_with_response
        && total_chunks > 1
        && (chunk_idx + 1).is_multiple_of(BLE_WITHOUT_RESPONSE_BARRIER_INTERVAL)
    {
        return BleChunkWriteStep {
            write_type: WriteType::WithResponse,
            delay_after: Duration::ZERO,
        };
    }

    let delay_after = if total_chunks > 1 && !is_last_chunk {
        BLE_APPLE_INTER_CHUNK_DELAY
    } else {
        Duration::ZERO
    };

    BleChunkWriteStep {
        write_type: WriteType::WithoutResponse,
        delay_after,
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum BleWriteFailureKind {
    ChunkTimeout { timeout: Duration },
    PacketTimeout { timeout: Duration },
    DriverError(String),
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum BleConnectionState {
    Known(bool),
    CheckFailed(String),
    CheckTimedOut,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct BleWriteDiagnostics {
    kind: BleWriteFailureKind,
    mtu: u16,
    chunk_size: usize,
    rx_properties: CharPropFlags,
    write_type: WriteType,
    chunk_idx: usize,
    total_chunks: usize,
    packet_bytes_written: usize,
    packet_len: usize,
    elapsed: Duration,
    connection_state: BleConnectionState,
}

impl BleWriteDiagnostics {
    fn format_message(&self) -> String {
        let headline = match &self.kind {
            BleWriteFailureKind::ChunkTimeout { timeout } => {
                format!("BLE chunk write timed out (limit {timeout:?})")
            }
            BleWriteFailureKind::PacketTimeout { timeout } => {
                format!("BLE packet write timed out (limit {timeout:?})")
            }
            BleWriteFailureKind::DriverError(error) => format!("BLE write failed: {error}"),
        };
        let connected = match &self.connection_state {
            BleConnectionState::Known(connected) => connected.to_string(),
            BleConnectionState::CheckFailed(error) => format!("error({error})"),
            BleConnectionState::CheckTimedOut => "timed_out".to_owned(),
        };
        format!(
            "{headline} (mtu={}, chunk_size={}, rx_properties={:?}, write_type={:?}, chunk_idx={}/{}, packet_bytes={}/{}, elapsed={:?}, is_connected={connected})",
            self.mtu,
            self.chunk_size,
            self.rx_properties,
            self.write_type,
            self.chunk_idx,
            self.total_chunks,
            self.packet_bytes_written,
            self.packet_len,
            self.elapsed,
        )
    }
}

async fn probe_ble_connection(peripheral: &Peripheral, timeout: Duration) -> BleConnectionState {
    match time::timeout(timeout, peripheral.is_connected()).await {
        Ok(Ok(connected)) => BleConnectionState::Known(connected),
        Ok(Err(error)) => BleConnectionState::CheckFailed(error.to_string()),
        Err(_) => BleConnectionState::CheckTimedOut,
    }
}

async fn write_ble_uart_packet(
    peripheral: &Peripheral,
    rx_char: &Characteristic,
    packet: &[u8],
) -> Result<(), PackageInstallError> {
    enum ChunkWriteError {
        ChunkTimeout,
        DriverError(String),
    }

    let mtu = peripheral.mtu();
    let chunk_size = ble_write_chunk_size(mtu);
    let total_chunks = ble_write_chunk_count(packet.len(), chunk_size);
    let apple_corebluetooth = cfg!(any(target_os = "macos", target_os = "ios"));
    let started = Instant::now();
    let mut chunk_idx = 0_usize;
    let mut packet_bytes_written = 0_usize;
    let mut active_write_type =
        plan_ble_chunk_write(apple_corebluetooth, rx_char.properties, 0, total_chunks).write_type;

    // Send chunks sequentially so btleplug backends (CoreBluetooth's
    // write_without_response_queue vs immediate sends, BlueZ D-Bus, WinRT) cannot
    // reorder fragments within a VESC UART frame.
    let packet_result = time::timeout(WRITE_PACKET_TIMEOUT, async {
        for (idx, chunk) in ble_write_chunks_for_size(packet, chunk_size).enumerate() {
            let step =
                plan_ble_chunk_write(apple_corebluetooth, rx_char.properties, idx, total_chunks);
            chunk_idx = idx;
            active_write_type = step.write_type;

            match time::timeout(
                WRITE_CHUNK_TIMEOUT,
                peripheral.write(rx_char, chunk, step.write_type),
            )
            .await
            {
                Err(_) => return Err(ChunkWriteError::ChunkTimeout),
                Ok(Err(error)) => return Err(ChunkWriteError::DriverError(error.to_string())),
                Ok(Ok(())) => {}
            }

            packet_bytes_written += chunk.len();
            if !step.delay_after.is_zero() {
                time::sleep(step.delay_after).await;
            }
        }
        Ok(())
    })
    .await;

    let failure_kind = match packet_result {
        Ok(Ok(())) => return Ok(()),
        Ok(Err(ChunkWriteError::ChunkTimeout)) => BleWriteFailureKind::ChunkTimeout {
            timeout: WRITE_CHUNK_TIMEOUT,
        },
        Ok(Err(ChunkWriteError::DriverError(error))) => BleWriteFailureKind::DriverError(error),
        Err(_) => BleWriteFailureKind::PacketTimeout {
            timeout: WRITE_PACKET_TIMEOUT,
        },
    };

    let elapsed = started.elapsed();
    let connection_state = probe_ble_connection(peripheral, BLE_IS_CONNECTED_TIMEOUT).await;
    let diagnostics = BleWriteDiagnostics {
        kind: failure_kind,
        mtu,
        chunk_size,
        rx_properties: rx_char.properties,
        write_type: active_write_type,
        chunk_idx,
        total_chunks,
        packet_bytes_written,
        packet_len: packet.len(),
        elapsed,
        connection_state,
    };
    Err(PackageInstallError::Device(diagnostics.format_message()))
}

fn ble_write_chunk_count(packet_len: usize, chunk_size: usize) -> usize {
    if packet_len == 0 {
        0
    } else {
        packet_len.div_ceil(chunk_size.max(BLE_WRITE_CHUNK_SIZE))
    }
}

fn ble_write_chunk_size(att_mtu: u16) -> usize {
    usize::from(att_mtu.saturating_sub(ATT_WRITE_HEADER_LEN))
        .clamp(BLE_WRITE_CHUNK_SIZE, MAX_BLE_WRITE_CHUNK_SIZE)
}

fn ble_write_chunks_for_size(packet: &[u8], chunk_size: usize) -> impl Iterator<Item = &[u8]> {
    packet.chunks(chunk_size.max(BLE_WRITE_CHUNK_SIZE))
}

#[cfg(test)]
fn ble_write_chunks(packet: &[u8]) -> impl Iterator<Item = &[u8]> {
    ble_write_chunks_for_size(packet, BLE_WRITE_CHUNK_SIZE)
}

pub(crate) fn build_command_packet(command: u8, payload: &[u8]) -> Vec<u8> {
    let mut data = Vec::with_capacity(payload.len() + 1);
    data.push(command);
    data.extend_from_slice(payload);
    encode_packet(&data)
}

fn map_discovery_error(error: &DiscoveryError) -> PackageInstallError {
    match error {
        DiscoveryError::InspectFailed => {
            PackageInstallError::Device("failed to inspect BLE peripherals".to_owned())
        }
    }
}

fn build_lisp_upload_payload(lisp: &[u8], hw_type: HwType) -> Result<Vec<u8>, PackageInstallError> {
    let limit = if hw_type.is_vesc() {
        LISP_UPLOAD_LIMIT_VESC
    } else {
        LISP_UPLOAD_LIMIT_ESP32
    };

    let mut payload = Vec::with_capacity(4 + 2 + lisp.len());
    payload.extend_from_slice(
        &u32::try_from(lisp.len().saturating_sub(2))
            .expect("Lisp payload length fits VESC wire field")
            .to_be_bytes(),
    );
    payload.extend_from_slice(&crate::vesc_uart::crc16(lisp).to_be_bytes());
    payload.extend_from_slice(lisp);

    if payload.len() > limit {
        return Err(PackageInstallError::Device("not enough space".to_owned()));
    }

    Ok(payload)
}

fn parse_fw_version_info(response: &[u8]) -> Result<FwVersionInfo, PackageInstallError> {
    let mut cursor = response;
    if read_u8(&mut cursor)? != COMM_FW_VERSION {
        return Err(malformed_reply(
            "unexpected VESC reply while reading firmware version",
        ));
    }

    let version = FirmwareVersion {
        major: read_i8(&mut cursor)?,
        minor: read_i8(&mut cursor)?,
    };
    let _hw = read_string(&mut cursor)?;
    let _uuid = take_bytes(&mut cursor, 12)?;
    let _is_paired = read_i8(&mut cursor)?;
    let _is_test_fw = read_i8(&mut cursor)?;
    let hw_type = HwType::from_raw(read_i8(&mut cursor)?);
    let custom_config_num = read_u8(&mut cursor)?;
    let _has_phase_filters = read_i8(&mut cursor)?;
    let _qml_hw = read_i8(&mut cursor)?;
    let qml_app_flags = read_u8(&mut cursor)?;
    let hw_conf_crc = parse_optional_hw_conf_crc(cursor);

    Ok(FwVersionInfo {
        version,
        hw_type,
        custom_config_num,
        qml_app_flags,
        hw_conf_crc,
    })
}

fn parse_optional_hw_conf_crc(mut cursor: &[u8]) -> Option<u32> {
    let _nrf_flags = read_u8(&mut cursor).ok()?;
    let _fw_name = read_string(&mut cursor).ok()?;
    read_u32_be(&mut cursor).ok()
}

fn parse_qml_app_chunk(
    response: &[u8],
    expected_offset: usize,
) -> Result<(usize, Vec<u8>), PackageInstallError> {
    let mut cursor = response;
    if read_u8(&mut cursor)? != COMM_GET_QML_UI_APP {
        return Err(malformed_reply("unexpected QML App read reply"));
    }

    let total_len = usize::try_from(read_i32_be(&mut cursor)?)
        .map_err(|_| malformed_reply("negative QML App length"))?;
    let offset = usize::try_from(read_i32_be(&mut cursor)?)
        .map_err(|_| malformed_reply("negative QML App offset"))?;
    if total_len > 0 && offset != expected_offset {
        return Err(malformed_reply("QML App chunk offset mismatch"));
    }

    Ok((total_len, cursor.to_vec()))
}

fn parse_lisp_stats(response: &[u8]) -> Result<LispStats, PackageInstallError> {
    let mut cursor = response;
    if read_u8(&mut cursor)? != COMM_LISP_GET_STATS {
        return Err(malformed_reply("unexpected Lisp stats reply"));
    }

    Ok(LispStats {
        cpu_usage: f32::from(read_i16_be(&mut cursor)?) / 100.0,
        heap_usage: f32::from(read_i16_be(&mut cursor)?) / 100.0,
        memory_usage: f32::from(read_i16_be(&mut cursor)?) / 100.0,
        stack_usage: f32::from(read_i16_be(&mut cursor)?) / 100.0,
        result: read_u8(&mut cursor)?,
    })
}

fn parse_firmware_setup_values(
    response: &[u8],
) -> Result<FirmwareSetupValues, PackageInstallError> {
    let mut cursor = response;
    if read_u8(&mut cursor)? != COMM_GET_VALUES_SETUP_SELECTIVE
        || read_u32_be(&mut cursor)? != FIRMWARE_SETUP_ODOMETER_UPTIME_MASK
    {
        return Err(malformed_reply("unexpected setup-values reply"));
    }

    let values = FirmwareSetupValues {
        odometer_meters: read_u32_be(&mut cursor)?,
        uptime_ms: read_u32_be(&mut cursor)?,
    };
    if cursor.is_empty() {
        Ok(values)
    } else {
        Err(malformed_reply("unexpected trailing setup values"))
    }
}

fn parse_simple_ack(response: &[u8], expected_command: u8) -> Result<bool, PackageInstallError> {
    let mut cursor = response;
    if read_u8(&mut cursor)? != expected_command {
        return Err(malformed_reply("unexpected VESC reply"));
    }

    Ok(read_u8(&mut cursor)? > 0)
}

fn parse_write_ack(response: &[u8], expected_command: u8) -> Result<bool, PackageInstallError> {
    let mut cursor = response;
    if read_u8(&mut cursor)? != expected_command {
        return Err(malformed_reply("unexpected VESC reply"));
    }

    let ok = read_u8(&mut cursor)? > 0;
    let _offset = read_u32_be(&mut cursor)?;

    Ok(ok)
}

fn read_string<'a>(cursor: &mut &'a [u8]) -> Result<&'a str, PackageInstallError> {
    let len = cursor
        .iter()
        .position(|byte| *byte == 0)
        .ok_or_else(|| malformed_reply("missing NUL terminator"))?;
    if cursor.len() <= len {
        return Err(malformed_reply("truncated VESC reply"));
    }
    let bytes = &cursor[..len];
    *cursor = &cursor[len + 1..];
    std::str::from_utf8(bytes).map_err(|_| malformed_reply("invalid UTF-8"))
}

fn read_u8(cursor: &mut &[u8]) -> Result<u8, PackageInstallError> {
    Ok(take_bytes(cursor, 1)?[0])
}

fn read_i8(cursor: &mut &[u8]) -> Result<i8, PackageInstallError> {
    Ok(i8::from_be_bytes([read_u8(cursor)?]))
}

fn read_i16_be(cursor: &mut &[u8]) -> Result<i16, PackageInstallError> {
    Ok(i16::from_be_bytes(take_array::<2>(cursor)?))
}

fn read_u32_be(cursor: &mut &[u8]) -> Result<u32, PackageInstallError> {
    Ok(u32::from_be_bytes(take_array::<4>(cursor)?))
}

fn read_i32_be(cursor: &mut &[u8]) -> Result<i32, PackageInstallError> {
    Ok(i32::from_be_bytes(take_array::<4>(cursor)?))
}

fn take_array<const N: usize>(cursor: &mut &[u8]) -> Result<[u8; N], PackageInstallError> {
    let Some((chunk, rest)) = cursor.split_first_chunk::<N>() else {
        return Err(malformed_reply("truncated VESC reply"));
    };
    *cursor = rest;
    Ok(*chunk)
}

fn take_bytes<'a>(cursor: &mut &'a [u8], len: usize) -> Result<&'a [u8], PackageInstallError> {
    if cursor.len() < len {
        return Err(malformed_reply("truncated VESC reply"));
    }
    let (head, tail) = cursor.split_at(len);
    *cursor = tail;
    Ok(head)
}

fn malformed_reply(reason: &str) -> PackageInstallError {
    PackageInstallError::Device(reason.to_owned())
}

#[allow(clippy::similar_names)]
fn parse_firmware_imu_settings(
    response: &[u8],
    offset: usize,
) -> Result<FirmwareImuSettings, PackageInstallError> {
    if response.first() != Some(&COMM_GET_APPCONF) {
        return Err(malformed_reply("unexpected app-config reply"));
    }

    let mut reader = BeReader::new(
        response
            .get(1 + offset..)
            .ok_or_else(|| malformed_reply("truncated app-config IMU settings"))?,
    );
    let acceleration_confidence_decay = reader
        .read_float32_auto()
        .map_err(|_| malformed_reply("truncated app-config IMU settings"))?;
    let mahony_kp = reader
        .read_float32_auto()
        .map_err(|_| malformed_reply("truncated app-config IMU settings"))?;
    let mahony_ki = reader
        .read_float32_auto()
        .map_err(|_| malformed_reply("truncated app-config IMU settings"))?;

    Ok(FirmwareImuSettings {
        acceleration_confidence_decay,
        mahony_kp,
        mahony_ki,
    })
}

fn app_config_imu_ahrs_offset(version: FirmwareVersion) -> Result<usize, PackageInstallError> {
    match (version.major(), version.minor()) {
        (6, 6) => Ok(APP_CONFIG_IMU_AHRS_OFFSET_6_06),
        (7, 0) => Ok(APP_CONFIG_IMU_AHRS_OFFSET_7_0),
        _ => Err(malformed_reply("unsupported app-config layout")),
    }
}

fn patch_firmware_imu_settings(
    app_config: &mut [u8],
    offset: usize,
    settings: FirmwareImuSettings,
) -> Result<(), PackageInstallError> {
    let tail = app_config
        .get_mut(offset..)
        .ok_or_else(|| malformed_reply("truncated app-config IMU settings"))?;
    let mut writer = BeWriter::new(tail);
    writer
        .write_float32_auto(settings.acceleration_confidence_decay())
        .and_then(|()| writer.write_float32_auto(settings.mahony_kp()))
        .and_then(|()| writer.write_float32_auto(settings.mahony_ki()))
        .map_err(|_| malformed_reply("truncated app-config IMU settings"))
}

fn build_qml_upload_payload(qml: &[u8], fullscreen: bool) -> Result<Vec<u8>, PackageInstallError> {
    let fullscreen_flag = if fullscreen { 2_u16 } else { 1_u16 };
    let mut crc_input = Vec::with_capacity(2 + qml.len());
    crc_input.extend_from_slice(&fullscreen_flag.to_be_bytes());
    crc_input.extend_from_slice(qml);

    let mut payload = Vec::with_capacity(4 + 2 + crc_input.len());
    payload.extend_from_slice(
        &u32::try_from(qml.len())
            .expect("QML payload length fits VESC wire field")
            .to_be_bytes(),
    );
    payload.extend_from_slice(&crate::vesc_uart::crc16(&crc_input).to_be_bytes());
    payload.extend_from_slice(&crc_input);

    if payload.len() > QML_UPLOAD_LIMIT {
        return Err(PackageInstallError::Device("not enough space".to_owned()));
    }

    Ok(payload)
}

#[cfg(test)]
mod tests {
    use super::{
        APP_CONFIG_IMU_AHRS_OFFSET_6_06, APP_CONFIG_IMU_AHRS_OFFSET_7_0, CHUNK_SIZE,
        COMM_FW_VERSION, COMM_GET_APPCONF, COMM_LISP_ERASE_CODE, COMM_LISP_GET_STATS,
        COMM_LISP_SET_RUNNING, COMM_LISP_WRITE_CODE, FirmwareImuSettings, FirmwareSetupValues,
        FirmwareVersion, FwVersionInfo, HwType, PlainUploadProgress, ProgressMode, RetryOutcome,
        WRITE_RETRIES, app_config_imu_ahrs_offset, ble_write_chunk_size, ble_write_chunks,
        ble_write_chunks_for_size, build_command_packet, build_lisp_upload_payload,
        clear_response_state, drain_response_channel, parse_firmware_imu_settings,
        parse_firmware_setup_values, parse_fw_version_info, parse_lisp_stats, parse_simple_ack,
        parse_write_ack, patch_firmware_imu_settings, recv_packet_until, retry_unless_fatal,
    };
    use crate::vesc_uart::{PacketDecoder, encode_packet};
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
            app_config_imu_ahrs_offset(FirmwareVersion { major: 6, minor: 6 })
                .expect("6.06 layout"),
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
        assert!(
            parse_simple_ack(&[COMM_LISP_ERASE_CODE, 1], COMM_LISP_ERASE_CODE).expect("lisp ack")
        );
        assert!(
            !parse_simple_ack(&[COMM_LISP_ERASE_CODE, 0], COMM_LISP_ERASE_CODE)
                .expect("failed lisp")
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
                parse_write_ack(&write_ack, COMM_LISP_WRITE_CODE).expect(
                    "VESC Tool treats ok write ACKs as success regardless of echoed offset"
                )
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

        clear_response_state(&mut decoder, &rx);

        assert!(
            decoder
                .push(&stale_packet[3..])
                .expect("old tail")
                .is_empty()
        );
        assert!(rx.try_recv().is_err());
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
        let multi_err =
            super::select_usb_vesc_port(&[stm_tty, stm_cu, second_stm_tty, second_stm_cu])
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
                            let _ =
                                dev_to_host_tx.send(encode_packet(&[super::COMM_QMLUI_ERASE, 1]));
                        }
                        Some(super::COMM_QMLUI_WRITE) => {
                            let offset =
                                u32::from_be_bytes(packet[1..5].try_into().expect("offset"))
                                    as usize;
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
                                u32::from_be_bytes(packet[1..5].try_into().expect("offset"))
                                    as usize;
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
        let props = btleplug::api::CharPropFlags::WRITE_WITHOUT_RESPONSE
            | btleplug::api::CharPropFlags::WRITE;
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
            kind: super::BleWriteFailureKind::DriverError(
                btleplug::Error::NotConnected.to_string(),
            ),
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
            let offset =
                u32::from_be_bytes(command_payload[..4].try_into().expect("offset")) as usize;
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

        let preflight_transport =
            super::BtlePackageInstallTransport::new().expect("create transport");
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
            let setup_disconnect_calls =
                std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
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
}
