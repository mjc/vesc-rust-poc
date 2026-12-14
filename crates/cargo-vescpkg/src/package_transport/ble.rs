use std::cell::RefCell;
#[cfg(test)]
use std::io::{Read, Write};
use std::pin::{Pin, pin};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use btleplug::api::{
    Central, CentralEvent, CharPropFlags, Characteristic, Manager as _, Peripheral as _, WriteType,
};
use btleplug::platform::{Manager, Peripheral, PeripheralId};
use futures_util::future::{Either, select};
use futures_util::{Stream, StreamExt};
use indicatif::ProgressBar;
use tokio::runtime::{Builder, Handle, Runtime};
use tokio::time;

use super::serial::open_serial_port_session;
#[cfg(test)]
use super::serial::open_serial_stream_session;
use super::{
    ATT_WRITE_HEADER_LEN, AbortOnDropTask, BLE_APPLE_INTER_CHUNK_DELAY, BLE_DEFAULT_MTU,
    BLE_DISCONNECT_TIMEOUT, BLE_IS_CONNECTED_TIMEOUT, BLE_RECONNECT_SETTLE_DELAY,
    BLE_SETUP_TIMEOUT, BLE_SMALL_CHUNK_COUNT_THRESHOLD, BLE_WITHOUT_RESPONSE_BARRIER_INTERVAL,
    BLE_WRITE_CHUNK_SIZE, CHUNK_SIZE, COMM_CUSTOM_APP_DATA, COMM_GET_APPCONF,
    COMM_GET_CUSTOM_CONFIG, COMM_GET_QML_UI_APP, COMM_GET_VALUES_SETUP_SELECTIVE,
    COMM_LISP_ERASE_CODE, COMM_LISP_GET_STATS, COMM_LISP_SET_RUNNING, COMM_LISP_WRITE_CODE,
    COMM_QMLUI_ERASE, COMM_QMLUI_WRITE, COMM_SET_APPCONF, COMM_SET_APPCONF_NO_STORE,
    CONNECT_TIMEOUT, ERASE_ATTEMPTS, ERASE_RESPONSE_TIMEOUT, FIRMWARE_SETUP_ODOMETER_UPTIME_MASK,
    FW_VERSION_OPEN_ATTEMPTS, FW_VERSION_OPEN_RETRY_DELAY, FirmwareImuSettings,
    FirmwareSetupValues, FirmwareVersion, LispStats, MAX_BLE_WRITE_CHUNK_SIZE, MTU_REFRESH_TIMEOUT,
    POST_PACKAGE_INSTALL_SETTLE, PlainUploadProgress, ProgressMode, QML_READ_ATTEMPTS,
    QML_READ_CHUNK_SIZE, QML_READ_MAX_SIZE, QML_READ_TIMEOUT, QmlAppMetadata,
    RECOVERY_SET_RUNNING_TIMEOUT, RetryOutcome, SCAN_TIMEOUT, SessionLink, StageReporter,
    UPLOAD_RECONNECT_ATTEMPTS, VESC_BLE_UART_RX_UUID, VESC_BLE_UART_TX_UUID, VescSession,
    WRITE_CHUNK_TIMEOUT, WRITE_PACKET_TIMEOUT, WRITE_RESPONSE_TIMEOUT, WRITE_RETRIES,
    app_config_imu_ahrs_offset, bar_style, build_command_packet, build_lisp_upload_payload,
    build_qml_upload_payload, malformed_reply, map_discovery_error, parse_firmware_imu_settings,
    parse_firmware_setup_values, parse_lisp_stats, parse_qml_app_chunk, parse_simple_ack,
    parse_write_ack, patch_firmware_imu_settings, retry_unless_fatal, spinner_style,
    target_progress_label,
};
use crate::ble_discovery::{find_matching_peripheral, vesc_tool_scan_filter};
use crate::loopback::{LoopbackTarget, LoopbackTransportError};
use crate::package_install::{PackageInstallError, PackageInstallTransport};
use crate::vesc_uart::PacketDecoder;

/// BLE UART transport used by package install and erase flows.
#[derive(Debug)]
pub struct BtlePackageInstallTransport {
    runtime: Runtime,
    pub(super) session: RefCell<Option<VescSession>>,
    pub(super) target: RefCell<Option<LoopbackTarget>>,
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
        let firmware_version = (fw_info.version.major(), fw_info.version.minor());
        session.fw_info = Some(fw_info);
        if let SessionLink::Ble { peripheral, .. } = &session.link {
            self.runtime.block_on(refresh_ble_mtu_if_needed(peripheral));
        }
        reporter.info(&format!(
            "Connected (firmware {}.{}, {})",
            firmware_version.0,
            firmware_version.1,
            session.transport_chunk_summary(),
        ));
        *self.session.borrow_mut() = Some(session);
        Ok(())
    }

    #[cfg(test)]
    pub(super) fn open_serial_stream_for_test(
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

    pub(super) fn classify_retry_error(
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

    pub(super) fn write_command(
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

    pub(super) fn can_reconnect_after_upload_failure(&self, error: &PackageInstallError) -> bool {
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

    pub(super) fn upload_code(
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
pub(super) struct UploadChunkFailure {
    pub(super) error: PackageInstallError,
    pub(super) reconnectable: bool,
}

pub(super) trait ResumableUploadOps {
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
pub(super) fn run_resumable_upload<Ops: ResumableUploadOps>(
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

pub(super) async fn await_ble_step<F, T, E>(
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

pub(super) async fn run_connect_with_cleanup<ConnectFut, SetupFut, DisconnectFut, T, E>(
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

pub(super) async fn open_ble_session(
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
pub(super) struct BleChunkWriteStep {
    pub(super) write_type: WriteType,
    pub(super) delay_after: Duration,
}

pub(super) fn plan_ble_chunk_write(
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
pub(super) enum BleWriteFailureKind {
    ChunkTimeout { timeout: Duration },
    PacketTimeout { timeout: Duration },
    DriverError(String),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum BleConnectionState {
    Known(bool),
    CheckFailed(String),
    CheckTimedOut,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct BleWriteDiagnostics {
    pub(super) kind: BleWriteFailureKind,
    pub(super) mtu: u16,
    pub(super) chunk_size: usize,
    pub(super) rx_properties: CharPropFlags,
    pub(super) write_type: WriteType,
    pub(super) chunk_idx: usize,
    pub(super) total_chunks: usize,
    pub(super) packet_bytes_written: usize,
    pub(super) packet_len: usize,
    pub(super) elapsed: Duration,
    pub(super) connection_state: BleConnectionState,
}

impl BleWriteDiagnostics {
    pub(super) fn format_message(&self) -> String {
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

pub(super) async fn write_ble_uart_packet(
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

pub(super) fn ble_write_chunk_size(att_mtu: u16) -> usize {
    usize::from(att_mtu.saturating_sub(ATT_WRITE_HEADER_LEN))
        .clamp(BLE_WRITE_CHUNK_SIZE, MAX_BLE_WRITE_CHUNK_SIZE)
}

pub(super) fn ble_write_chunks_for_size(
    packet: &[u8],
    chunk_size: usize,
) -> impl Iterator<Item = &[u8]> {
    packet.chunks(chunk_size.max(BLE_WRITE_CHUNK_SIZE))
}

#[cfg(test)]
pub(super) fn ble_write_chunks(packet: &[u8]) -> impl Iterator<Item = &[u8]> {
    ble_write_chunks_for_size(packet, BLE_WRITE_CHUNK_SIZE)
}
