use std::cell::RefCell;
use std::convert::TryInto;
use std::io::IsTerminal;
use std::pin::{Pin, pin};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::thread;
use std::time::{Duration, Instant};

use btleplug::api::{
    Central, CentralEvent, Characteristic, Manager as _, Peripheral as _, WriteType,
};
use btleplug::platform::{Manager, Peripheral, PeripheralId};
use futures_util::future::{Either, select};
use futures_util::{Stream, StreamExt};
use indicatif::{ProgressBar, ProgressStyle};
use tokio::runtime::{Builder, Runtime};
use tokio::time;
use vesc_protocol::buffer::{append_float32_auto, read_float32_auto};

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
const WRITE_CHUNK_TIMEOUT: Duration = Duration::from_secs(2);
const WRITE_PACKET_TIMEOUT: Duration = Duration::from_secs(8);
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
const LISP_UPLOAD_LIMIT_ESP32: usize = 1024 * 512 - 6;
const LISP_UPLOAD_LIMIT_VESC: usize = 1024 * 128 - 6;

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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct FwVersionInfo {
    version: FirmwareVersion,
    hw_type: HwType,
    has_qml_app: bool,
}

#[derive(Debug)]
pub(crate) struct VescSession {
    peripheral: Peripheral,
    rx_char: Characteristic,
    responses: Receiver<Vec<u8>>,
    decoder: PacketDecoder,
    fw_info: FwVersionInfo,
    session_unusable: bool,
}

impl VescSession {
    pub(crate) fn confirm_fw_version(
        &mut self,
        runtime: &Runtime,
    ) -> Result<(), PackageInstallError> {
        self.query_fw_info_with_retries(
            runtime,
            FW_VERSION_OPEN_ATTEMPTS,
            FW_VERSION_OPEN_RETRY_DELAY,
        )
        .map(|_| ())
    }

    fn query_fw_info(&mut self, runtime: &Runtime) -> Result<FwVersionInfo, PackageInstallError> {
        self.query_fw_info_with_timeout(runtime, FW_VERSION_TIMEOUT)
    }

    fn query_fw_info_with_retries(
        &mut self,
        runtime: &Runtime,
        attempts: usize,
        retry_delay: Duration,
    ) -> Result<FwVersionInfo, PackageInstallError> {
        retry_unless_fatal(attempts, retry_delay, || {
            self.clear_packet_state();
            self.query_fw_info(runtime).map_err(|error| {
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

    pub(crate) fn send_packet_bytes(
        &mut self,
        runtime: &Runtime,
        packet: &[u8],
    ) -> Result<(), PackageInstallError> {
        if self.session_unusable {
            return Err(PackageInstallError::Device(
                "BLE session is unusable after a write failure or disconnect and cannot safely retry"
                    .to_owned(),
            ));
        }
        let result = runtime.block_on(write_ble_uart_packet(
            &self.peripheral,
            &self.rx_char,
            packet,
        ));
        if result.is_err() {
            self.session_unusable = true;
        }
        result
    }

    fn query_fw_info_with_timeout(
        &mut self,
        runtime: &Runtime,
        timeout: Duration,
    ) -> Result<FwVersionInfo, PackageInstallError> {
        let request = encode_packet(&[COMM_FW_VERSION]);
        self.send_packet_bytes(runtime, &request)?;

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
            "timed out waiting for a BLE reply".to_owned(),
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
                    "BLE device disconnected or notification stream closed while waiting for a reply"
                        .to_owned(),
                )));
            }
        };
        let packets = decoder.push(&bytes).map_err(|_| {
            RetryOutcome::Retryable(PackageInstallError::Device(
                "failed to decode a BLE reply".to_owned(),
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

impl ProgressMode {
    fn resolve(show_progress: bool, stderr_is_tty: bool) -> Self {
        if !show_progress {
            Self::Hidden
        } else if stderr_is_tty {
            Self::Tty
        } else {
            Self::PlainLog
        }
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
    progress: ProgressMode,
}

impl BtlePackageInstallTransport {
    /// Creates a BLE package install transport with its own single-worker runtime.
    ///
    /// # Errors
    ///
    /// Returns an error when the BLE runtime cannot be initialized.
    pub fn new() -> Result<Self, PackageInstallError> {
        Self::create(false)
    }

    pub(crate) fn new_with_progress() -> Result<Self, PackageInstallError> {
        Self::create(true)
    }

    fn create(show_progress: bool) -> Result<Self, PackageInstallError> {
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
            progress: ProgressMode::resolve(show_progress, std::io::stderr().is_terminal()),
        })
    }

    fn spinner(&self, message: &str) -> ProgressBar {
        let progress = match self.progress {
            ProgressMode::Tty => ProgressBar::new_spinner(),
            ProgressMode::Hidden | ProgressMode::PlainLog => ProgressBar::hidden(),
        };
        progress.set_style(spinner_style());
        progress.set_message(message.to_owned());
        progress.enable_steady_tick(Duration::from_millis(80));
        progress
    }

    fn progress_bar(&self, bytes: usize, message: &str) -> ProgressBar {
        let progress = match self.progress {
            ProgressMode::Tty => ProgressBar::new(bytes as u64),
            ProgressMode::Hidden | ProgressMode::PlainLog => ProgressBar::hidden(),
        };
        progress.set_style(bar_style());
        progress.set_message(message.to_owned());
        progress
    }

    fn with_spinner<T>(
        &self,
        message: &str,
        operation: impl FnOnce() -> Result<T, PackageInstallError>,
    ) -> Result<T, PackageInstallError> {
        if self.progress == ProgressMode::PlainLog {
            eprintln!("{message}...");
        }
        let progress = self.spinner(message);
        let result = operation();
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
        self.with_spinner("Connecting to VESC", || self.open_session(target))
    }

    /// Opens a BLE UART session without querying firmware metadata.
    ///
    /// # Errors
    ///
    /// Returns an error when BLE discovery or connection fails.
    pub fn open_without_preflight(
        &self,
        target: LoopbackTarget,
    ) -> Result<(), PackageInstallError> {
        self.with_spinner("Connecting to VESC", || {
            let session = self
                .runtime
                .block_on(async move { open_session(target).await })?;
            *self.session.borrow_mut() = Some(session);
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

    /// Disconnects the active BLE session, if one is open.
    pub fn close(&self) {
        let mut session = self.session.borrow_mut();
        if let Some(session) = session.take() {
            let peripheral = session.peripheral;
            self.runtime.block_on(async move {
                let _ = peripheral.disconnect().await;
            });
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
    /// Returns an error when no BLE session is open.
    pub fn firmware_version(&self) -> Result<FirmwareVersion, PackageInstallError> {
        self.with_session(|session| Ok(session.fw_info.version))
    }

    pub(crate) fn with_loopback_session<R>(
        &self,
        f: impl FnOnce(&Runtime, &mut VescSession) -> Result<R, LoopbackTransportError>,
    ) -> Result<R, LoopbackTransportError> {
        self.with_runtime_session(
            || LoopbackTransportError::Device("BLE transport has not been opened".to_owned()),
            f,
        )
    }

    pub(crate) fn with_runtime_session<R, E>(
        &self,
        missing: impl FnOnce() -> E,
        f: impl FnOnce(&Runtime, &mut VescSession) -> Result<R, E>,
    ) -> Result<R, E> {
        let mut session = self.session.borrow_mut();
        let session = session.as_mut().ok_or_else(missing)?;
        f(&self.runtime, session)
    }

    fn open_session(&self, target: LoopbackTarget) -> Result<(), PackageInstallError> {
        let mut session = self
            .runtime
            .block_on(async move { open_session(target).await })?;
        session.fw_info = session.query_fw_info_with_retries(
            &self.runtime,
            FW_VERSION_OPEN_ATTEMPTS,
            FW_VERSION_OPEN_RETRY_DELAY,
        )?;
        // CoreBluetooth and BlueZ can finalize ATT MTU exchange asynchronously after
        // initial service discovery; re-discovering refreshes peripheral.mtu().
        // WinRT tracks MTU via MaxPduSizeChanged and does not need rediscovery.
        if cfg!(any(
            target_os = "macos",
            target_os = "ios",
            target_os = "linux"
        )) && session.peripheral.mtu() <= BLE_DEFAULT_MTU
        {
            let peripheral = &session.peripheral;
            let _ = self.runtime.block_on(time::timeout(
                MTU_REFRESH_TIMEOUT,
                peripheral.discover_services(),
            ));
        }
        *self.session.borrow_mut() = Some(session);
        Ok(())
    }

    fn with_session<R>(
        &self,
        f: impl FnOnce(&mut VescSession) -> Result<R, PackageInstallError>,
    ) -> Result<R, PackageInstallError> {
        let mut session = self.session.borrow_mut();
        let session = session.as_mut().ok_or_else(|| {
            PackageInstallError::Device("BLE transport has not been opened".to_owned())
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
            session.send_packet_bytes(&self.runtime, &packet)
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

    fn upload_code(
        &self,
        command: u8,
        payload: &[u8],
        label: &str,
    ) -> Result<(), PackageInstallError> {
        let progress = self.progress_bar(payload.len(), label);
        let mut plain_progress = (self.progress == ProgressMode::PlainLog).then(|| {
            let chunk_size = self
                .with_session(|session| Ok(ble_write_chunk_size(session.peripheral.mtu())))
                .unwrap_or(BLE_WRITE_CHUNK_SIZE);
            eprintln!(
                "{label} ({total} bytes, {chunk_size}-byte BLE chunks)...",
                total = payload.len()
            );
            PlainUploadProgress::new(payload.len())
        });
        for (offset, chunk) in payload.chunks(CHUNK_SIZE).enumerate() {
            let mut command_payload = Vec::with_capacity(4 + chunk.len());
            command_payload.extend_from_slice(
                &u32::try_from(offset * CHUNK_SIZE)
                    .expect("upload offset fits VESC wire field")
                    .to_be_bytes(),
            );
            command_payload.extend_from_slice(chunk);
            if let Err(error) =
                self.expect_write_ok(command, &command_payload, WRITE_RESPONSE_TIMEOUT)
            {
                progress.abandon_with_message(format!("{label} failed"));
                if let Some(plain) = plain_progress.as_ref() {
                    eprintln!(
                        "{label} failed ({written}/{total} bytes)",
                        written = plain.written_bytes,
                        total = plain.total_bytes
                    );
                }
                return Err(error);
            }
            progress.inc(chunk.len() as u64);
            if let Some(plain) = plain_progress.as_mut()
                && let Some((written, percent)) = plain.advance(chunk.len())
            {
                eprintln!(
                    "{label}: {written}/{total} bytes ({percent}%)",
                    total = plain.total_bytes
                );
            }
        }

        progress.finish_with_message(format!("{label} done"));
        if let Some(plain) = plain_progress {
            eprintln!("{label} done ({total} bytes)", total = plain.total_bytes);
        }
        Ok(())
    }

    fn write_without_reply(&self, command: u8, payload: &[u8]) -> Result<(), PackageInstallError> {
        // Source: third_party/vesc_tool/codeloader.cpp:1014-1016 and
        // third_party/vesc_tool/commands.cpp:2234-2240 send lispSetRunning(1)
        // without waiting for lispRunningResRx.
        self.write_packet(command, payload)
    }
}

impl PackageInstallTransport for BtlePackageInstallTransport {
    fn has_qml_app(&self) -> Result<bool, PackageInstallError> {
        self.with_session(|session| Ok(session.fw_info.has_qml_app))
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
        let hw_type = self.with_session(|session| Ok(session.fw_info.hw_type))?;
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
        self.with_spinner("Reloading package state", || {
            thread::sleep(POST_PACKAGE_INSTALL_SETTLE);
            let runtime = &self.runtime;
            self.with_session(|session| {
                session.fw_info = session.query_fw_info_with_retries(
                    runtime,
                    FW_VERSION_OPEN_ATTEMPTS,
                    FW_VERSION_OPEN_RETRY_DELAY,
                )?;
                Ok(())
            })
        })
    }
}

async fn open_session(target: LoopbackTarget) -> Result<VescSession, PackageInstallError> {
    let manager = Manager::new()
        .await
        .map_err(|_| PackageInstallError::Device("failed to initialize Bluetooth".to_owned()))?;
    let adapters = manager.adapters().await.map_err(|_| {
        PackageInstallError::Device("failed to enumerate Bluetooth adapters".to_owned())
    })?;
    let adapter = adapters
        .into_iter()
        .next()
        .ok_or_else(|| PackageInstallError::Device("no Bluetooth adapter found".to_owned()))?;

    adapter
        .start_scan(vesc_tool_scan_filter())
        .await
        .map_err(|_| PackageInstallError::Device("failed to start BLE scan".to_owned()))?;

    let peripheral = time::timeout(SCAN_TIMEOUT, find_matching_peripheral(&adapter, &target))
        .await
        .map_err(|_| {
            PackageInstallError::Device("scan timed out while opening the BLE transport".to_owned())
        })?
        .map_err(|error| map_discovery_error(&error))?;

    let _ = adapter.stop_scan().await;

    time::timeout(CONNECT_TIMEOUT, peripheral.connect())
        .await
        .map_err(|_| PackageInstallError::Device("failed to connect to the BLE device".to_owned()))?
        .map_err(|_| {
            PackageInstallError::Device("failed to connect to the BLE device".to_owned())
        })?;
    time::timeout(CONNECT_TIMEOUT, peripheral.discover_services())
        .await
        .map_err(|_| PackageInstallError::Device("missing BLE package service".to_owned()))?
        .map_err(|_| PackageInstallError::Device("missing BLE package service".to_owned()))?;

    let characteristics = peripheral.characteristics();
    let rx_char = characteristics
        .iter()
        .find(|characteristic| characteristic.uuid == VESC_BLE_UART_RX_UUID)
        .cloned()
        .ok_or_else(|| PackageInstallError::Device("missing BLE RX characteristic".to_owned()))?;
    let tx_char = characteristics
        .iter()
        .find(|characteristic| characteristic.uuid == VESC_BLE_UART_TX_UUID)
        .cloned()
        .ok_or_else(|| PackageInstallError::Device("missing BLE TX characteristic".to_owned()))?;

    let (responses_tx, responses_rx) = mpsc::channel();
    let notification_uuid = tx_char.uuid;
    let peripheral_id = peripheral.id();
    let mut adapter_events = adapter.events().await.ok();
    let mut notifications = peripheral
        .notifications()
        .await
        .map_err(|_| PackageInstallError::Device("missing BLE TX characteristic".to_owned()))?;

    peripheral
        .subscribe(&tx_char)
        .await
        .map_err(|_| PackageInstallError::Device("missing BLE TX characteristic".to_owned()))?;

    if cfg!(any(
        target_os = "macos",
        target_os = "ios",
        target_os = "linux"
    )) && peripheral.mtu() <= BLE_DEFAULT_MTU
    {
        let _ = time::timeout(MTU_REFRESH_TIMEOUT, peripheral.discover_services()).await;
    }

    tokio::spawn(async move {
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
    });

    Ok(VescSession {
        peripheral,
        rx_char,
        responses: responses_rx,
        decoder: PacketDecoder::default(),
        fw_info: FwVersionInfo {
            version: FirmwareVersion { major: 0, minor: 0 },
            hw_type: HwType::Vesc,
            has_qml_app: false,
        },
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

async fn write_ble_uart_packet(
    peripheral: &Peripheral,
    rx_char: &Characteristic,
    packet: &[u8],
) -> Result<(), PackageInstallError> {
    let chunk_size = ble_write_chunk_size(peripheral.mtu());
    // Send chunks sequentially so btleplug backends (CoreBluetooth's
    // write_without_response_queue vs immediate sends, BlueZ D-Bus, WinRT) cannot
    // reorder fragments within a VESC UART frame.
    time::timeout(WRITE_PACKET_TIMEOUT, async {
        for chunk in ble_write_chunks_for_size(packet, chunk_size) {
            time::timeout(
                WRITE_CHUNK_TIMEOUT,
                peripheral.write(rx_char, chunk, WriteType::WithoutResponse),
            )
            .await
            .map_err(|_| PackageInstallError::Device("timed out writing a BLE command".to_owned()))?
            .map_err(|_| PackageInstallError::Device("failed to write a BLE command".to_owned()))?;
        }
        Ok(())
    })
    .await
    .map_err(|_| PackageInstallError::Device("timed out writing a BLE command".to_owned()))?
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
            "unexpected BLE reply while reading firmware version",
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
    let _custom_config_num = read_i8(&mut cursor)?;
    let _has_phase_filters = read_i8(&mut cursor)?;
    let _qml_hw = read_i8(&mut cursor)?;
    let qml_app = read_i8(&mut cursor)?;

    Ok(FwVersionInfo {
        version,
        hw_type,
        has_qml_app: qml_app > 0,
    })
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
        return Err(malformed_reply("unexpected BLE reply"));
    }

    Ok(read_u8(&mut cursor)? > 0)
}

fn parse_write_ack(response: &[u8], expected_command: u8) -> Result<bool, PackageInstallError> {
    let mut cursor = response;
    if read_u8(&mut cursor)? != expected_command {
        return Err(malformed_reply("unexpected BLE reply"));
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
        return Err(malformed_reply("truncated BLE reply"));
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
    Ok(i16::from_be_bytes(
        take_bytes(cursor, 2)?.try_into().expect("slice length"),
    ))
}

fn read_u32_be(cursor: &mut &[u8]) -> Result<u32, PackageInstallError> {
    Ok(u32::from_be_bytes(
        take_bytes(cursor, 4)?.try_into().expect("slice length"),
    ))
}

fn take_bytes<'a>(cursor: &mut &'a [u8], len: usize) -> Result<&'a [u8], PackageInstallError> {
    if cursor.len() < len {
        return Err(malformed_reply("truncated BLE reply"));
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

    let mut index = 1 + offset;
    let acceleration_confidence_decay = read_float32_auto(response, &mut index)
        .ok_or_else(|| malformed_reply("truncated app-config IMU settings"))?;
    let mahony_kp = read_float32_auto(response, &mut index)
        .ok_or_else(|| malformed_reply("truncated app-config IMU settings"))?;
    let mahony_ki = read_float32_auto(response, &mut index)
        .ok_or_else(|| malformed_reply("truncated app-config IMU settings"))?;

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
    let mut index = offset;
    append_float32_auto(
        app_config,
        &mut index,
        settings.acceleration_confidence_decay(),
    )
    .and_then(|()| append_float32_auto(app_config, &mut index, settings.mahony_kp()))
    .and_then(|()| append_float32_auto(app_config, &mut index, settings.mahony_ki()))
    .ok_or_else(|| malformed_reply("truncated app-config IMU settings"))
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
                has_qml_app: true,
            }
        );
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
        let mut index = 1 + APP_CONFIG_IMU_AHRS_OFFSET_7_0;
        vesc_protocol::buffer::append_float32_auto(&mut response, &mut index, 0.1)
            .expect("decay field");
        vesc_protocol::buffer::append_float32_auto(&mut response, &mut index, 0.4)
            .expect("Kp field");
        vesc_protocol::buffer::append_float32_auto(&mut response, &mut index, 0.0)
            .expect("Ki field");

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
        assert_eq!(ProgressMode::resolve(false, true), ProgressMode::Hidden);
        assert_eq!(ProgressMode::resolve(false, false), ProgressMode::Hidden);
        assert_eq!(ProgressMode::resolve(true, true), ProgressMode::Tty);
        assert_eq!(ProgressMode::resolve(true, false), ProgressMode::PlainLog);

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
}
