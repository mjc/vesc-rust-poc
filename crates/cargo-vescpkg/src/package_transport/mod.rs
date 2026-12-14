use std::collections::VecDeque;
use std::io::{IsTerminal, Write};
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::thread;
use std::time::{Duration, Instant};

use btleplug::api::{Central, Manager as _, ScanFilter};
use btleplug::api::{Characteristic, Peripheral as _};
use btleplug::platform::{Manager, Peripheral, PeripheralId};
use indicatif::{ProgressBar, ProgressStyle};
use tokio::runtime::Handle;
use tokio::time;
use vesc_protocol::{BeReader, BeWriter};

use crate::ble_discovery::{DiscoveryError, ble_candidate};
use crate::loopback::LoopbackTarget;
use crate::package_install::PackageInstallError;
use crate::vesc_uart::{PacketDecoder, encode_packet};

mod ble;
pub(crate) mod motion;
mod serial;
#[cfg(test)]
mod tests;

pub use crate::ble_discovery::{DiscoveredDevice, DiscoveryTransport};
pub use ble::BtlePackageInstallTransport;
#[cfg(test)]
use ble::{
    BleChunkWriteStep, BleConnectionState, BleWriteDiagnostics, BleWriteFailureKind,
    ResumableUploadOps, UploadChunkFailure, await_ble_step, ble_write_chunks,
    ble_write_chunks_for_size, plan_ble_chunk_write, run_connect_with_cleanup,
    run_resumable_upload,
};
use ble::{ble_write_chunk_size, write_ble_uart_packet};
#[cfg(all(test, unix))]
use serial::enable_nonblocking_serial;
#[cfg(test)]
use serial::{
    PlainSerialWriter, PolledSerialPort, open_polled_serial_session, open_serial_stream_session,
    select_usb_vesc_port,
};
use serial::{SerialLink, write_serial_packet};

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
const UNSOLICITED_PACKET_QUEUE_CAPACITY: usize = 64;

/// Failure stage for a reusable host VESC client operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VescClientFailure {
    /// Device discovery failed.
    Discovery,
    /// Opening the selected transport failed.
    Connect,
    /// BLE service or MTU setup failed.
    MtuServiceSetup,
    /// The firmware identity handshake failed.
    FirmwareHandshake,
    /// Sending a command or payload failed.
    Write,
    /// The expected firmware reply did not arrive before its deadline.
    ReplyTimeout,
    /// A reply arrived but did not match the expected protocol.
    ProtocolDecode,
    /// Closing the transport failed.
    Disconnect,
}

/// Typed client failure with a stage and human-readable detail.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VescClientError {
    step: VescClientFailure,
    detail: String,
}
impl VescClientError {
    fn new(step: VescClientFailure, detail: impl Into<String>) -> Self {
        Self {
            step,
            detail: detail.into(),
        }
    }
    /// Return the operation stage that failed.
    #[must_use]
    pub const fn step(&self) -> VescClientFailure {
        self.step
    }
    /// Return diagnostic detail for the failure.
    #[must_use]
    pub fn detail(&self) -> &str {
        &self.detail
    }
}
impl std::fmt::Display for VescClientError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:?}: {}", self.step, self.detail)
    }
}
impl std::error::Error for VescClientError {}

/// Firmware identity decoded from `COMM_FW_VERSION`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FirmwareVersionInfo {
    hw_name: String,
    major: i8,
    minor: i8,
    uuid: Vec<u8>,
    qmlui_crc: Option<u32>,
}
impl FirmwareVersionInfo {
    /// Return the hardware name reported by the controller.
    #[must_use]
    pub fn hw_name(&self) -> &str {
        &self.hw_name
    }
    /// Return the firmware major version.
    #[must_use]
    pub const fn major(&self) -> i8 {
        self.major
    }
    /// Return the firmware minor version.
    #[must_use]
    pub const fn minor(&self) -> i8 {
        self.minor
    }
    /// Return the firmware UUID bytes.
    #[must_use]
    pub fn uuid(&self) -> &[u8] {
        &self.uuid
    }
    /// Return the QML UI CRC when reported by firmware.
    #[must_use]
    pub const fn qmlui_crc(&self) -> Option<u32> {
        self.qmlui_crc
    }
}

/// Lisp evaluator runtime report.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LispStatsReport {
    cpu_usage: f32,
    heap_usage: f32,
    memory_usage: f32,
    stack_usage: f32,
    result: u8,
}
impl LispStatsReport {
    /// Return the Lisp evaluator CPU usage percentage.
    #[must_use]
    pub const fn cpu_usage(self) -> f32 {
        self.cpu_usage
    }
    /// Return the Lisp evaluator heap usage percentage.
    #[must_use]
    pub const fn heap_usage(self) -> f32 {
        self.heap_usage
    }
    /// Return the Lisp evaluator memory usage percentage.
    #[must_use]
    pub const fn memory_usage(self) -> f32 {
        self.memory_usage
    }
    /// Return the Lisp evaluator stack usage percentage.
    #[must_use]
    pub const fn stack_usage(self) -> f32 {
        self.stack_usage
    }
    /// Return the evaluator result code.
    #[must_use]
    pub const fn result(self) -> u8 {
        self.result
    }
}

/// Scan BLE and enumerate USB serial devices for VESC candidates.
pub fn discover_devices(timeout: Duration) -> Result<Vec<DiscoveredDevice>, VescClientError> {
    let ports = serialport::available_ports()
        .map_err(|error| VescClientError::new(VescClientFailure::Discovery, error.to_string()))?;
    let mut devices = serial::discovered_usb_ports(&ports);
    if timeout.is_zero() {
        return Ok(devices);
    }
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .map_err(|error| VescClientError::new(VescClientFailure::Discovery, error.to_string()))?;
    let ble = runtime.block_on(async {
        let manager = time::timeout(timeout, Manager::new())
            .await
            .map_err(|_| "Bluetooth initialization timed out".to_owned())?
            .map_err(|error| error.to_string())?;
        let adapters = time::timeout(timeout, manager.adapters())
            .await
            .map_err(|_| "Bluetooth adapter enumeration timed out".to_owned())?
            .map_err(|error| error.to_string())?;
        let adapter = adapters
            .into_iter()
            .next()
            .ok_or_else(|| "no Bluetooth adapter found".to_owned())?;
        time::timeout(timeout, adapter.start_scan(ScanFilter::default()))
            .await
            .map_err(|_| "BLE scan start timed out".to_owned())?
            .map_err(|error| error.to_string())?;
        time::sleep(timeout).await;
        let peripherals = adapter
            .peripherals()
            .await
            .map_err(|error| error.to_string())?;
        let mut found = Vec::new();
        for peripheral in peripherals {
            if let Some(properties) = peripheral
                .properties()
                .await
                .map_err(|error| error.to_string())?
                .filter(|properties| crate::ble_discovery::is_vesc_service(&properties.services))
            {
                let address = properties.address.to_string();
                if let Some(candidate) = ble_candidate(
                    address,
                    properties.local_name,
                    properties.rssi,
                    &properties.services,
                ) {
                    found.push(candidate);
                }
            }
        }
        let _ = adapter.stop_scan().await;
        Ok::<_, String>(found)
    });
    devices.extend(ble.map_err(|error| VescClientError::new(VescClientFailure::Discovery, error))?);
    devices.sort_by(|a, b| {
        (a.transport(), a.address_or_path()).cmp(&(b.transport(), b.address_or_path()))
    });
    Ok(devices)
}

/// Open a reusable VESC session for the selected BLE or USB target.
pub fn open_vesc_session(target: &LoopbackTarget) -> Result<VescSession, VescClientError> {
    let progress = ProgressBar::hidden();
    let reporter = StageReporter::new(ProgressMode::Hidden, &progress, None);
    open_transport_session(
        target.clone(),
        None,
        &reporter,
        |target, expected_peripheral_id| {
            static CLIENT_RUNTIME: std::sync::OnceLock<Result<tokio::runtime::Runtime, String>> =
                std::sync::OnceLock::new();
            let runtime = CLIENT_RUNTIME
                .get_or_init(|| {
                    tokio::runtime::Builder::new_multi_thread()
                        .enable_all()
                        .build()
                        .map_err(|error| error.to_string())
                })
                .as_ref()
                .map_err(|error| {
                    PackageInstallError::Device(format!("failed to start the BLE runtime: {error}"))
                })?;
            runtime.block_on(ble::open_ble_session(
                target,
                expected_peripheral_id,
                runtime.handle().clone(),
                &reporter,
            ))
        },
    )
    .map_err(|error| VescClientError::new(VescClientFailure::Connect, error.to_string()))
}

fn open_transport_session(
    target: LoopbackTarget,
    expected_peripheral_id: Option<PeripheralId>,
    reporter: &StageReporter<'_>,
    open_ble: impl FnOnce(
        LoopbackTarget,
        Option<PeripheralId>,
    ) -> Result<VescSession, PackageInstallError>,
) -> Result<VescSession, PackageInstallError> {
    match target.is_serial() {
        true => {
            reporter.report(&format!(
                "Opening serial port ({})",
                target_progress_label(&target)
            ));
            serial::open_serial_port_session(&target)
        }
        false => open_ble(target, expected_peripheral_id),
    }
}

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
        self == Self::Vesc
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

#[derive(Debug, Clone, PartialEq, Eq)]
struct FwVersionInfo {
    version: FirmwareVersion,
    hw_name: String,
    uuid: Vec<u8>,
    hw_type: HwType,
    custom_config_num: u8,
    qml_app_flags: u8,
    hw_conf_crc: Option<u32>,
}

impl FwVersionInfo {
    const fn has_qml_app(&self) -> bool {
        self.qml_app_flags > 0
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

/// Reusable connection to one VESC over BLE or USB serial.
#[derive(Debug)]
pub struct VescSession {
    link: SessionLink,
    responses: Receiver<Vec<u8>>,
    decoder: PacketDecoder,
    unsolicited_packets: VecDeque<Vec<u8>>,
    dropped_unsolicited_packets: u64,
    fw_info: Option<FwVersionInfo>,
    session_unusable: bool,
}

impl VescSession {
    /// Receive the next complete unsolicited VESC frame payload, waiting up to `timeout`.
    ///
    /// The bounded queue retains the newest 64 decoded frames. When it fills, the
    /// oldest frame is evicted and [`Self::dropped_unsolicited_packets`] increases.
    pub fn receive_unsolicited_packet(
        &mut self,
        timeout: Duration,
    ) -> Result<Option<Vec<u8>>, VescClientError> {
        if let Some(packet) = self.unsolicited_packets.pop_front() {
            return Ok(Some(packet));
        }
        receive_unsolicited_packet_until(
            &self.responses,
            &mut self.decoder,
            &mut self.unsolicited_packets,
            &mut self.dropped_unsolicited_packets,
            Instant::now() + timeout,
        )
        .map_err(|outcome| match outcome {
            RetryOutcome::Fatal(error) => {
                VescClientError::new(VescClientFailure::Disconnect, error.to_string())
            }
            RetryOutcome::Retryable(error) => {
                VescClientError::new(VescClientFailure::ProtocolDecode, error.to_string())
            }
        })
    }

    /// Return the number of unsolicited frames evicted because the queue was full.
    #[must_use]
    pub const fn dropped_unsolicited_packets(&self) -> u64 {
        self.dropped_unsolicited_packets
    }

    /// Disconnect this session and report a BLE disconnect timeout.
    pub fn disconnect(self) -> Result<(), VescClientError> {
        match self.link {
            SessionLink::Ble {
                runtime,
                peripheral,
                notification_task,
                ..
            } => {
                drop(notification_task);
                runtime
                    .block_on(time::timeout(
                        BLE_DISCONNECT_TIMEOUT,
                        peripheral.disconnect(),
                    ))
                    .map_err(|_| {
                        VescClientError::new(
                            VescClientFailure::Disconnect,
                            "timed out disconnecting BLE peripheral",
                        )
                    })?
                    .map_err(|error| {
                        VescClientError::new(VescClientFailure::Disconnect, error.to_string())
                    })
            }
            SessionLink::Serial(mut serial) => {
                serial.shutdown();
                Ok(())
            }
        }
    }

    /// Query and decode firmware identity using the pinned `COMM_FW_VERSION` parser.
    pub fn firmware_version(&mut self) -> Result<FirmwareVersionInfo, VescClientError> {
        self.query_fw_info()
            .map(|info| FirmwareVersionInfo {
                hw_name: info.hw_name,
                major: info.version.major,
                minor: info.version.minor,
                uuid: info.uuid,
                qmlui_crc: info.hw_conf_crc,
            })
            .map_err(|error| {
                VescClientError::new(VescClientFailure::FirmwareHandshake, error.to_string())
            })
    }

    /// Query Lisp runtime statistics (`COMM_LISP_GET_STATS`, 134).
    pub fn lisp_stats(&mut self) -> Result<LispStatsReport, VescClientError> {
        let reply = self.send_command(&[COMM_LISP_GET_STATS], COMM_LISP_GET_STATS)?;
        parse_lisp_stats(&reply)
            .map(|stats| LispStatsReport {
                cpu_usage: stats.cpu_usage(),
                heap_usage: stats.heap_usage(),
                memory_usage: stats.memory_usage(),
                stack_usage: stats.stack_usage(),
                result: stats.result(),
            })
            .map_err(|error| {
                VescClientError::new(VescClientFailure::ProtocolDecode, error.to_string())
            })
    }

    /// Set Lisp evaluator running state (`COMM_LISP_SET_RUNNING`, 133), requiring a positive ACK.
    pub fn lisp_set_running(&mut self, running: bool) -> Result<(), VescClientError> {
        let reply = self.send_command(
            &[COMM_LISP_SET_RUNNING, u8::from(running)],
            COMM_LISP_SET_RUNNING,
        )?;
        match parse_simple_ack(&reply, COMM_LISP_SET_RUNNING) {
            Ok(true) => Ok(()),
            Ok(false) => Err(VescClientError::new(
                VescClientFailure::ProtocolDecode,
                "VESC rejected Lisp running-state request",
            )),
            Err(error) => Err(VescClientError::new(
                VescClientFailure::ProtocolDecode,
                error.to_string(),
            )),
        }
    }

    /// Erase Lisp code (`COMM_LISP_ERASE_CODE`, 132), requiring a positive ACK.
    pub fn lisp_erase(&mut self) -> Result<(), VescClientError> {
        let reply = self.send_command(&[COMM_LISP_ERASE_CODE], COMM_LISP_ERASE_CODE)?;
        match parse_simple_ack(&reply, COMM_LISP_ERASE_CODE) {
            Ok(true) => Ok(()),
            Ok(false) => Err(VescClientError::new(
                VescClientFailure::ProtocolDecode,
                "VESC rejected Lisp erase",
            )),
            Err(error) => Err(VescClientError::new(
                VescClientFailure::ProtocolDecode,
                error.to_string(),
            )),
        }
    }

    /// Read custom configuration bytes (`COMM_GET_CUSTOM_CONFIG`, 93).
    pub fn custom_config_bytes(&mut self, index: u8) -> Result<Vec<u8>, VescClientError> {
        let reply = self.send_command(&[COMM_GET_CUSTOM_CONFIG, index], COMM_GET_CUSTOM_CONFIG)?;
        match reply.as_slice() {
            [COMM_GET_CUSTOM_CONFIG, response_index, config @ ..] if *response_index == index => {
                Ok(config.to_vec())
            }
            _ => Err(VescClientError::new(
                VescClientFailure::ProtocolDecode,
                "unexpected custom-config reply",
            )),
        }
    }

    /// Exchange application data (`COMM_CUSTOM_APP_DATA`, 36).
    pub fn app_data_exchange(&mut self, payload: &[u8]) -> Result<Vec<u8>, VescClientError> {
        let mut request = Vec::with_capacity(payload.len() + 1);
        request.push(COMM_CUSTOM_APP_DATA);
        request.extend_from_slice(payload);
        self.send_command(&request, COMM_CUSTOM_APP_DATA)
            .map(|reply| reply[1..].to_vec())
    }

    fn send_command(&mut self, payload: &[u8], command: u8) -> Result<Vec<u8>, VescClientError> {
        self.send_packet_bytes(&encode_packet(payload))
            .map_err(|error| VescClientError::new(VescClientFailure::Write, error.to_string()))?;
        self.recv_packet(command, FW_VERSION_TIMEOUT)
            .map_err(|error| {
                VescClientError::new(VescClientFailure::ReplyTimeout, error.to_string())
            })
    }

    fn require_fw_info(&self) -> Result<FwVersionInfo, PackageInstallError> {
        self.fw_info.clone().ok_or_else(|| {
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
        clear_response_state(
            &mut self.decoder,
            &self.responses,
            &mut self.unsolicited_packets,
            &mut self.dropped_unsolicited_packets,
        );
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
            &mut self.unsolicited_packets,
            &mut self.dropped_unsolicited_packets,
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
    unsolicited_packets: &mut VecDeque<Vec<u8>>,
    dropped_unsolicited_packets: &mut u64,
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
        let mut reply = None;
        for packet in packets {
            if packet.first().copied() == Some(expected_command) && reply.is_none() {
                reply = Some(packet);
            } else {
                queue_unsolicited_packet(unsolicited_packets, dropped_unsolicited_packets, packet);
            }
        }
        if let Some(reply) = reply {
            return Ok(reply);
        }
    }
}

fn receive_unsolicited_packet_until(
    responses: &Receiver<Vec<u8>>,
    decoder: &mut PacketDecoder,
    unsolicited_packets: &mut VecDeque<Vec<u8>>,
    dropped_unsolicited_packets: &mut u64,
    deadline: Instant,
) -> Result<Option<Vec<u8>>, RetryOutcome<PackageInstallError>> {
    loop {
        if let Some(packet) = unsolicited_packets.pop_front() {
            return Ok(Some(packet));
        }
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            return Ok(None);
        }
        let bytes = match responses.recv_timeout(remaining) {
            Ok(bytes) => bytes,
            Err(RecvTimeoutError::Timeout) => return Ok(None),
            Err(RecvTimeoutError::Disconnected) => {
                return Err(RetryOutcome::Fatal(PackageInstallError::Device(
                    "VESC device disconnected or response stream closed while waiting for a frame"
                        .to_owned(),
                )));
            }
        };
        let packets = decoder.push(&bytes).map_err(|_| {
            RetryOutcome::Retryable(PackageInstallError::Device(
                "failed to decode a VESC frame".to_owned(),
            ))
        })?;
        for packet in packets {
            queue_unsolicited_packet(unsolicited_packets, dropped_unsolicited_packets, packet);
        }
    }
}

fn queue_unsolicited_packet(
    packets: &mut VecDeque<Vec<u8>>,
    dropped_packets: &mut u64,
    packet: Vec<u8>,
) {
    if packets.len() == UNSOLICITED_PACKET_QUEUE_CAPACITY {
        packets.pop_front();
        *dropped_packets = dropped_packets.saturating_add(1);
    }
    packets.push_back(packet);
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

#[cfg(test)]
fn drain_response_channel(responses: &Receiver<Vec<u8>>) {
    while responses.try_recv().is_ok() {}
}

fn clear_response_state(
    decoder: &mut PacketDecoder,
    responses: &Receiver<Vec<u8>>,
    unsolicited_packets: &mut VecDeque<Vec<u8>>,
    dropped_unsolicited_packets: &mut u64,
) {
    decoder.clear();
    while let Ok(bytes) = responses.try_recv() {
        if let Ok(packets) = decoder.push(&bytes) {
            for packet in packets {
                queue_unsolicited_packet(unsolicited_packets, dropped_unsolicited_packets, packet);
            }
        }
    }
    decoder.clear();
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
    let hw_name = read_string(&mut cursor)?.to_owned();
    let uuid = take_bytes(&mut cursor, 12)?.to_vec();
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
        hw_name,
        uuid,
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
