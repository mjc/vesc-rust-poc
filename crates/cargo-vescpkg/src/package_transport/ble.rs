use std::cell::RefCell;
#[cfg(test)]
use std::io::{Read, Write};
use std::num::NonZeroUsize;
use std::rc::Rc;
use std::thread;
use std::time::Duration;

use indicatif::ProgressBar;
use vescpkg_client::{
    FirmwareVersionInfo, VescClientError, VescClientFailure, VescSession,
    open_vesc_session_with_status,
};

use super::{
    BLE_RECONNECT_SETTLE_DELAY, BLE_WRITE_CHUNK_SIZE, COMM_GET_APPCONF, COMM_GET_CUSTOM_CONFIG,
    COMM_GET_QML_UI_APP, COMM_GET_VALUES_SETUP_SELECTIVE, COMM_LISP_ERASE_CODE,
    COMM_LISP_SET_RUNNING, COMM_LISP_WRITE_CODE, COMM_QMLUI_ERASE, COMM_QMLUI_WRITE,
    COMM_SET_APPCONF, COMM_SET_APPCONF_NO_STORE, ERASE_ATTEMPTS, ERASE_RESPONSE_TIMEOUT,
    FIRMWARE_SETUP_ODOMETER_UPTIME_MASK, FirmwareImuSettings, FirmwareSetupValues, FirmwareVersion,
    LispStats, POST_PACKAGE_INSTALL_SETTLE, PlainUploadProgress, ProgressMode, QML_READ_ATTEMPTS,
    QML_READ_CHUNK_SIZE, QML_READ_MAX_SIZE, QML_READ_TIMEOUT, QmlAppMetadata,
    RECOVERY_SET_RUNNING_TIMEOUT, RetryOutcome, StageReporter, UPLOAD_RECONNECT_ATTEMPTS,
    WRITE_RESPONSE_TIMEOUT, WRITE_RETRIES, app_config_imu_ahrs_offset, bar_style,
    build_lisp_upload_payload, build_qml_upload_payload, malformed_reply, map_client_error,
    parse_firmware_imu_settings, parse_firmware_setup_values, parse_qml_app_chunk,
    parse_simple_ack, parse_write_ack, patch_firmware_imu_settings, retry_unless_fatal,
    spinner_style, upload_chunk_size,
};
use crate::loopback::{LoopbackTarget, LoopbackTransportError};
use crate::package_install::{PackageInstallError, PackageInstallTransport};

type ReconnectSessionFn =
    dyn Fn(&LoopbackTarget, &mut dyn FnMut(&str)) -> Result<VescSession, VescClientError>;

#[derive(Clone)]
struct PeripheralReconnect(Rc<ReconnectSessionFn>);

impl PeripheralReconnect {
    fn from_session(session: &VescSession) -> Option<Self> {
        let peripheral_id = session.ble_peripheral_id()?;
        Some(Self(Rc::new(move |target, on_stage| {
            open_vesc_session_with_status(target, Some(&peripheral_id), on_stage)
        })))
    }

    fn open(
        &self,
        target: &LoopbackTarget,
        on_stage: &mut dyn FnMut(&str),
    ) -> Result<VescSession, VescClientError> {
        (self.0)(target, on_stage)
    }
}

impl std::fmt::Debug for PeripheralReconnect {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("PeripheralReconnect").finish_non_exhaustive()
    }
}

/// BLE and USB serial transport adapter used by package install, erase, and probe flows.
#[derive(Debug)]
pub struct BtlePackageInstallTransport {
    pub(super) session: RefCell<Option<VescSession>>,
    pub(super) target: RefCell<Option<LoopbackTarget>>,
    connected_peripheral: RefCell<Option<PeripheralReconnect>>,
    progress: ProgressMode,
}

impl BtlePackageInstallTransport {
    /// Creates a package install transport with hidden progress output.
    ///
    /// # Errors
    ///
    /// Returns an error if transport initialization fails.
    pub fn new() -> Result<Self, PackageInstallError> {
        Ok(Self::create(false, false))
    }

    pub(crate) fn new_with_progress_mode(
        plain_progress: bool,
    ) -> Result<Self, PackageInstallError> {
        Ok(Self::create(true, plain_progress))
    }

    fn create(show_progress: bool, plain_progress: bool) -> Self {
        Self {
            session: RefCell::new(None),
            target: RefCell::new(None),
            connected_peripheral: RefCell::new(None),
            progress: ProgressMode::from_process_env(show_progress, plain_progress),
        }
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
        self.close();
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
        self.close();
        self.with_spinner_stages("Connecting to VESC", |reporter| {
            let session = self.open_raw_session(&target, None, reporter)?;
            *self.session.borrow_mut() = Some(session);
            *self.target.borrow_mut() = None;
            *self.connected_peripheral.borrow_mut() = None;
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
            NonZeroUsize::MIN,
            |response| parse_simple_ack(response, COMM_LISP_SET_RUNNING),
        )
    }

    /// Starts or stops Lisp and requires a positive firmware acknowledgement.
    pub fn set_lisp_running_checked(&self, running: bool) -> Result<(), PackageInstallError> {
        let message = if running {
            "Starting Lisp"
        } else {
            "Stopping Lisp"
        };
        self.with_spinner(message, || {
            self.with_session(|session| session.lisp_set_running(running).map_err(map_client_error))
        })
    }

    /// Disconnects the active session, if one is open.
    pub fn close(&self) {
        self.close_session();
        *self.target.borrow_mut() = None;
        *self.connected_peripheral.borrow_mut() = None;
    }

    fn close_session(&self) {
        if let Some(session) = self.session.borrow_mut().take() {
            let _ = session.disconnect();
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
        self.with_session(|session| {
            session
                .app_data_exchange_with_timeout(payload, timeout)
                .map_err(map_client_error)
        })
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
        self.with_session(|session| {
            let report = session
                .lisp_stats_with_timeout(timeout)
                .map_err(map_client_error)?;
            Ok(LispStats {
                cpu_usage: report.cpu_usage(),
                heap_usage: report.heap_usage(),
                memory_usage: report.memory_usage(),
                stack_usage: report.stack_usage(),
                result: report.result(),
            })
        })
    }

    /// Return the firmware version captured during preflight.
    ///
    /// # Errors
    ///
    /// Returns an error when no BLE session is open or preflight has not populated firmware metadata.
    pub fn firmware_version(&self) -> Result<FirmwareVersion, PackageInstallError> {
        self.with_session(|session| Ok(require_fw_info(session)?.version()))
    }

    /// Return firmware QML and custom-config metadata captured during preflight.
    ///
    /// # Errors
    ///
    /// Returns an error when no BLE session is open or preflight has not populated firmware metadata.
    pub fn qml_app_metadata(&self) -> Result<QmlAppMetadata, PackageInstallError> {
        self.with_session(|session| {
            let info = require_fw_info(session)?;
            Ok(QmlAppMetadata {
                version: info.version(),
                custom_config_num: info.custom_config_num(),
                qml_app_flags: info.qml_app_flags(),
                hw_conf_crc: info.qmlui_crc(),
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
        target: &LoopbackTarget,
        reconnect: Option<&PeripheralReconnect>,
        reporter: &StageReporter<'_>,
    ) -> Result<VescSession, PackageInstallError> {
        let mut on_stage = |stage: &str| reporter.report(stage);
        match reconnect {
            Some(reconnect) => reconnect.open(target, &mut on_stage),
            None => open_vesc_session_with_status(target, None, &mut on_stage),
        }
        .map_err(map_client_error)
    }

    fn open_session_with_reporter(
        &self,
        target: LoopbackTarget,
        reconnect: Option<&PeripheralReconnect>,
        reporter: &StageReporter<'_>,
    ) -> Result<(), PackageInstallError> {
        let session = self.open_raw_session(&target, reconnect, reporter)?;
        let peripheral = PeripheralReconnect::from_session(&session);
        self.finalize_open_session(session, reporter)?;
        *self.target.borrow_mut() = Some(target);
        *self.connected_peripheral.borrow_mut() = peripheral;
        Ok(())
    }

    fn finalize_open_session(
        &self,
        mut session: VescSession,
        reporter: &StageReporter<'_>,
    ) -> Result<(), PackageInstallError> {
        reporter.report("Querying VESC firmware info");
        let fw_info = match session.confirm_fw_version() {
            Ok(info) => info,
            Err(error) => {
                let _ = session.disconnect();
                return Err(map_client_error(error));
            }
        };
        session.refresh_ble_mtu();
        reporter.info(&format!(
            "Connected (firmware {}.{}, {})",
            fw_info.major(),
            fw_info.minor(),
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
        let session = VescSession::from_stream(reader, writer);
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
            .is_some_and(VescSession::is_unusable)
        {
            RetryOutcome::Fatal(error)
        } else {
            match error {
                PackageInstallError::Client {
                    stage: VescClientFailure::ReplyTimeout,
                    ..
                } => RetryOutcome::Retryable(error),
                _ => RetryOutcome::Fatal(error),
            }
        }
    }

    pub(super) fn write_command(
        &self,
        command: u8,
        payload: &[u8],
        timeout: Duration,
    ) -> Result<Vec<u8>, PackageInstallError> {
        self.write_packet(command, payload)?;
        self.with_session(|session| {
            session
                .receive_command_packet(command, timeout)
                .map_err(map_client_error)
        })
    }

    fn write_packet(&self, command: u8, payload: &[u8]) -> Result<(), PackageInstallError> {
        self.with_session(|session| {
            session.clear_packet_state();
            session
                .send_command_bytes(command, payload)
                .map_err(map_client_error)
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
        attempts: NonZeroUsize,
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

    pub(super) fn expect_erase_ok(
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

    pub(super) fn expect_write_ok(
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
        let has_ble_identity = self.connected_peripheral.borrow().is_some();
        if !has_ble_target || !has_ble_identity {
            return false;
        }
        self.session
            .borrow()
            .as_ref()
            .is_some_and(|session| session.is_unusable() && session.is_ble())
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
            fn chunk_size(&self) -> Result<usize, PackageInstallError> {
                self.transport
                    .with_session(|session| Ok(upload_chunk_size(session.can_route())))
            }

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
                let expected_peripheral = self
                    .transport
                    .connected_peripheral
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
                    Some(&expected_peripheral),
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

fn require_fw_info(session: &VescSession) -> Result<&FirmwareVersionInfo, PackageInstallError> {
    session.cached_firmware_version().ok_or_else(|| {
        PackageInstallError::Device(
            "firmware metadata unavailable: session opened without preflight".to_owned(),
        )
    })
}

fn is_device_rejection_error(error: &PackageInstallError) -> bool {
    match error {
        PackageInstallError::Device(message) => {
            message.contains("device rejected the package write")
                || message.contains("device rejected the package erase")
        }
        PackageInstallError::Io(_)
        | PackageInstallError::Client { .. }
        | PackageInstallError::InvalidPackage(_)
        | PackageInstallError::Wire(_)
        | PackageInstallError::InvalidField(_) => false,
    }
}

#[derive(Debug)]
pub(super) struct UploadChunkFailure {
    pub(super) error: PackageInstallError,
    pub(super) reconnectable: bool,
}

pub(super) trait ResumableUploadOps {
    fn chunk_size(&self) -> Result<usize, PackageInstallError>;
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
        PackageInstallError::Client { stage, detail } => PackageInstallError::Client {
            stage,
            detail: format!("{context}: {detail}"),
        },
        PackageInstallError::InvalidPackage(reason) => PackageInstallError::InvalidPackage(reason),
        PackageInstallError::Wire(error) => PackageInstallError::Wire(error),
        PackageInstallError::InvalidField(reason) => PackageInstallError::InvalidField(reason),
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
    if total_bytes > u32::MAX as usize {
        return Err(PackageInstallError::Device(
            "upload payload exceeds 32-bit VESC wire offset".to_owned(),
        ));
    }
    let mut reconnect_attempts = 0_usize;

    let chunk_size = ops.chunk_size()?;
    for (chunk_idx, chunk) in payload.chunks(chunk_size).enumerate() {
        let byte_offset = chunk_idx * chunk_size;
        let wire_offset = u32::try_from(byte_offset).map_err(|_| {
            PackageInstallError::Device("upload offset exceeds 32-bit VESC wire field".to_owned())
        })?;
        let mut command_payload = Vec::with_capacity(4 + chunk.len());
        command_payload.extend_from_slice(&wire_offset.to_be_bytes());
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
        self.with_session(|session| Ok(require_fw_info(session)?.has_qml_app()))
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
        let hw_type = self.with_session(|session| Ok(require_fw_info(session)?.hw_type()))?;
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
            self.with_session(|session| {
                session
                    .confirm_fw_version()
                    .map(|_| ())
                    .map_err(map_client_error)
            })
        })
    }
}

impl Drop for BtlePackageInstallTransport {
    fn drop(&mut self) {
        self.close();
    }
}
