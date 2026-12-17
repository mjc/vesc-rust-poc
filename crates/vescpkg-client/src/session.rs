//! Reusable host [`VescSession`] connection, protocol helpers, and reply classification.

use std::collections::VecDeque;
use std::io::{Read, Write};
use std::num::NonZeroUsize;
use std::sync::OnceLock;
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::thread;
use std::time::{Duration, Instant};

use btleplug::api::{Characteristic, Peripheral as _};
use btleplug::platform::{Peripheral, PeripheralId};
use tokio::runtime::{Builder, Handle, Runtime};
use tokio::time;
use vesc_protocol::BeReader;
pub use vesc_protocol::appconf::{COMM_GET_APPCONF_DEFAULT, COMM_REBOOT};
use vesc_protocol::can::{
    CAN_FORWARD_MAX_INNER_LEN, CAN_RX_BUFFER_MAX_LEN, CanForwardError, CanNodeId, CanRoute,
    decode_ping_can_reply, encode_forward_can, encode_ping_can_request,
};
pub use vesc_protocol::can::{COMM_FORWARD_CAN, COMM_PING_CAN};

use crate::ble::{
    AbortOnDropTask, BLE_DISCONNECT_TIMEOUT, ble_write_chunk_size, open_ble_session,
    refresh_ble_mtu_if_needed, write_ble_uart_packet,
};
use crate::error::{AppDataExchangeError, AppDataReply, VescClientError, VescClientFailure};
use crate::serial::{
    SERIAL_WRITE_TIMEOUT, SerialLink, open_serial_port_session, open_serial_stream_session,
    write_serial_packet,
};
use crate::target::LoopbackTarget;
use crate::uart::{PacketDecoder, encode_packet};

const PING_CAN_TIMEOUT: Duration = Duration::from_secs(5);
const FW_VERSION_TIMEOUT: Duration = Duration::from_secs(8);
const FW_VERSION_OPEN_ATTEMPTS: NonZeroUsize = NonZeroUsize::MIN.saturating_add(2);
const FW_VERSION_OPEN_RETRY_DELAY: Duration = Duration::from_millis(750);
const UNSOLICITED_PACKET_QUEUE_CAPACITY: usize = 64;

/// VESC command ID for querying firmware identity (`COMM_FW_VERSION`).
pub const COMM_FW_VERSION: u8 = 0;
/// VESC command ID for storing app configuration (`COMM_SET_APPCONF`).
pub const COMM_SET_APPCONF: u8 = 16;
/// VESC command ID for reading app configuration (`COMM_GET_APPCONF`).
pub const COMM_GET_APPCONF: u8 = 17;
/// VESC command ID for custom app-data exchange (`COMM_CUSTOM_APP_DATA`).
pub const COMM_CUSTOM_APP_DATA: u8 = 36;
/// VESC command ID for selective setup telemetry (`COMM_GET_VALUES_SETUP_SELECTIVE`).
pub const COMM_GET_VALUES_SETUP_SELECTIVE: u8 = 51;
/// VESC command ID for reading custom package config (`COMM_GET_CUSTOM_CONFIG`).
pub const COMM_GET_CUSTOM_CONFIG: u8 = 93;
/// VESC command ID for reading the QML App UI (`COMM_GET_QML_UI_APP`).
pub const COMM_GET_QML_UI_APP: u8 = 118;
/// VESC command ID for erasing the QML App UI (`COMM_QMLUI_ERASE`).
pub const COMM_QMLUI_ERASE: u8 = 120;
/// VESC command ID for writing QML App UI chunks (`COMM_QMLUI_WRITE`).
pub const COMM_QMLUI_WRITE: u8 = 121;
/// VESC command ID for writing Lisp code chunks (`COMM_LISP_WRITE_CODE`).
pub const COMM_LISP_WRITE_CODE: u8 = 131;
/// VESC command ID for erasing Lisp code (`COMM_LISP_ERASE_CODE`).
pub const COMM_LISP_ERASE_CODE: u8 = 132;
/// VESC command ID for starting/stopping the Lisp VM (`COMM_LISP_SET_RUNNING`).
pub const COMM_LISP_SET_RUNNING: u8 = 133;
/// VESC command ID for querying Lisp runtime stats (`COMM_LISP_GET_STATS`).
pub const COMM_LISP_GET_STATS: u8 = 134;
/// VESC command ID for updating app configuration in RAM only (`COMM_SET_APPCONF_NO_STORE`).
pub const COMM_SET_APPCONF_NO_STORE: u8 = 149;

/// VESC hardware family reported by `COMM_FW_VERSION`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HardwareType {
    /// Standard VESC motor controller.
    Vesc,
    /// VESC Battery Management System.
    VescBms,
    /// Custom VESC module (for example, an Express/ESP32 companion).
    CustomModule,
    /// Unrecognized hardware type byte reported by firmware.
    Other(i8),
}

impl HardwareType {
    const fn from_raw(value: i8) -> Self {
        match value {
            0 => Self::Vesc,
            1 => Self::VescBms,
            2 => Self::CustomModule,
            other => Self::Other(other),
        }
    }

    /// Returns whether this hardware family is a standard VESC controller.
    #[must_use]
    pub const fn is_vesc(self) -> bool {
        matches_hardware_vesc(self)
    }
}

const fn matches_hardware_vesc(kind: HardwareType) -> bool {
    match kind {
        HardwareType::Vesc => true,
        HardwareType::VescBms | HardwareType::CustomModule | HardwareType::Other(_) => false,
    }
}

/// Firmware semantic version returned by `COMM_FW_VERSION`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareVersion {
    major: i8,
    minor: i8,
}

impl FirmwareVersion {
    /// Constructs a firmware version from its major and minor components.
    #[must_use]
    pub const fn new(major: i8, minor: i8) -> Self {
        Self { major, minor }
    }

    /// Returns the firmware major version.
    #[must_use]
    pub const fn major(self) -> i8 {
        self.major
    }

    /// Returns the firmware minor version.
    #[must_use]
    pub const fn minor(self) -> i8 {
        self.minor
    }
}

/// Firmware identity decoded from `COMM_FW_VERSION`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FirmwareVersionInfo {
    version: FirmwareVersion,
    hw_name: String,
    uuid: [u8; 12],
    hw_type: HardwareType,
    custom_config_num: u8,
    qml_app_flags: u8,
    qmlui_crc: Option<u32>,
}

impl FirmwareVersionInfo {
    /// Parses a decoded `COMM_FW_VERSION` reply payload (starting with `COMM_FW_VERSION`).
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] if the command byte does not match or required fields are
    /// truncated or invalid UTF-8.
    pub fn parse_reply(response: &[u8]) -> Result<Self, VescClientError> {
        parse_fw_version_info(response)
    }

    /// Returns the hardware name reported by the controller.
    #[must_use]
    pub fn hw_name(&self) -> &str {
        &self.hw_name
    }

    /// Returns the firmware major version.
    #[must_use]
    pub const fn major(&self) -> i8 {
        self.version.major
    }

    /// Returns the firmware minor version.
    #[must_use]
    pub const fn minor(&self) -> i8 {
        self.version.minor
    }

    /// Returns the firmware major/minor version pair.
    #[must_use]
    pub const fn version(&self) -> FirmwareVersion {
        self.version
    }

    /// Returns the controller UUID bytes reported by firmware.
    #[must_use]
    pub const fn uuid(&self) -> &[u8] {
        &self.uuid
    }

    /// Returns the fixed 12-byte controller UUID array reported by firmware.
    #[must_use]
    pub const fn uuid_bytes(&self) -> [u8; 12] {
        self.uuid
    }

    /// Returns the hardware family reported by firmware.
    #[must_use]
    pub const fn hw_type(&self) -> HardwareType {
        self.hw_type
    }

    /// Returns the number of registered custom configs (`conf_custom_cfg_num()`).
    #[must_use]
    pub const fn custom_config_num(&self) -> u8 {
        self.custom_config_num
    }

    /// Returns the `COMM_FW_VERSION` QML App flag (`0` none, `1` embedded, `2` fullscreen).
    #[must_use]
    pub const fn qml_app_flags(&self) -> u8 {
        self.qml_app_flags
    }

    /// Returns whether the firmware reports an active QML App UI slot.
    #[must_use]
    pub const fn has_qml_app(&self) -> bool {
        self.qml_app_flags > 0
    }

    /// Returns the QML UI / hardware configuration CRC when reported by firmware.
    #[must_use]
    pub const fn qmlui_crc(&self) -> Option<u32> {
        self.qmlui_crc
    }
}

/// Lisp evaluator runtime report returned by `COMM_LISP_GET_STATS`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LispStatsReport {
    cpu_usage: f32,
    heap_usage: f32,
    memory_usage: f32,
    stack_usage: f32,
    result: u8,
}

impl LispStatsReport {
    /// Returns the Lisp evaluator CPU usage percentage.
    #[must_use]
    pub const fn cpu_usage(self) -> f32 {
        self.cpu_usage
    }

    /// Returns the Lisp evaluator heap usage percentage.
    #[must_use]
    pub const fn heap_usage(self) -> f32 {
        self.heap_usage
    }

    /// Returns the Lisp evaluator memory usage percentage.
    #[must_use]
    pub const fn memory_usage(self) -> f32 {
        self.memory_usage
    }

    /// Returns the Lisp evaluator stack usage percentage.
    #[must_use]
    pub const fn stack_usage(self) -> f32 {
        self.stack_usage
    }

    /// Returns the evaluator result code.
    #[must_use]
    pub const fn result(self) -> u8 {
        self.result
    }
}

#[derive(Debug)]
pub(crate) enum SessionLink {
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

/// Opens a VESC session for a typed [`crate::target::DeviceTarget`] or legacy [`LoopbackTarget`].
///
/// # Errors
///
/// Returns [`VescClientError`] when discovery, connection, or BLE service setup fails.
pub fn open_vesc_session<T>(target: T) -> Result<VescSession, VescClientError>
where
    T: Into<LoopbackTarget>,
{
    open_vesc_session_with_status(target, None, &mut |_| {})
}

/// Opens a reusable VESC session while reporting human-readable connection stages.
///
/// # Errors
///
/// `target` accepts either a typed [`crate::target::DeviceTarget`] or a legacy
/// [`LoopbackTarget`].
///
/// Returns [`VescClientError`] when discovery, connection, or BLE service setup fails.
pub fn open_vesc_session_with_status<T>(
    target: T,
    expected_peripheral_id: Option<&PeripheralId>,
    on_stage: &mut dyn FnMut(&str),
) -> Result<VescSession, VescClientError>
where
    T: Into<LoopbackTarget>,
{
    let target = target.into();
    let session = if target.is_serial() {
        on_stage(&format!(
            "Opening serial port ({})",
            target.progress_label()
        ));
        open_serial_port_session(&target)?
    } else {
        let runtime = shared_ble_runtime()?;
        runtime.block_on(open_ble_session(
            &target,
            expected_peripheral_id,
            runtime.handle().clone(),
            on_stage,
        ))?
    };
    Ok(session.with_can_route(target.can_route()))
}

pub(crate) fn shared_ble_runtime() -> Result<&'static Runtime, VescClientError> {
    static CLIENT_RUNTIME: OnceLock<Result<Runtime, String>> = OnceLock::new();
    CLIENT_RUNTIME
        .get_or_init(|| {
            Builder::new_multi_thread()
                .enable_all()
                .build()
                .map_err(|error| error.to_string())
        })
        .as_ref()
        .map_err(|error| {
            VescClientError::new(
                VescClientFailure::Connect,
                format!("failed to start the BLE runtime: {error}"),
            )
        })
}

pub(crate) fn disconnect_ble(
    runtime: &Handle,
    timeout: Duration,
    disconnect: impl Future<Output = btleplug::Result<()>>,
) -> Result<(), VescClientError> {
    runtime
        .block_on(async { time::timeout(timeout, disconnect).await })
        .map_err(|_| {
            VescClientError::new(
                VescClientFailure::Disconnect,
                "timed out disconnecting BLE peripheral",
            )
        })?
        .map_err(|error| VescClientError::new(VescClientFailure::Disconnect, error.to_string()))
}

/// Reusable connection to a VESC over BLE or USB serial.
///
/// Commands execute on the connected controller or on the CAN node selected by
/// [`Self::can_route`]. The bridge forwards responses without a CAN header.
#[derive(Debug)]
pub struct VescSession {
    link: SessionLink,
    can_route: CanRoute,
    responses: Receiver<Vec<u8>>,
    decoder: PacketDecoder,
    unsolicited_packets: VecDeque<Vec<u8>>,
    dropped_unsolicited_packets: u64,
    fw_info: Option<FirmwareVersionInfo>,
    session_unusable: bool,
}

impl VescSession {
    pub(crate) fn from_link(link: SessionLink, responses: Receiver<Vec<u8>>) -> Self {
        Self {
            link,
            can_route: CanRoute::Local,
            responses,
            decoder: PacketDecoder::default(),
            unsolicited_packets: VecDeque::new(),
            dropped_unsolicited_packets: 0,
            fw_info: None,
            session_unusable: false,
        }
    }

    /// Creates a session backed by arbitrary host byte streams (for pipes or in-memory tests).
    /// The initial destination is [`CanRoute::Local`]. Use [`Self::with_can_route`] to select a node.
    #[must_use]
    pub fn from_stream(reader: Box<dyn Read + Send>, writer: Box<dyn Write + Send>) -> Self {
        open_serial_stream_session(reader, writer)
    }

    /// Returns the destination of subsequent commands.
    #[must_use]
    pub const fn can_route(&self) -> CanRoute {
        self.can_route
    }

    /// Changes the command destination and clears the previous controller's cached identity.
    ///
    /// Finish outstanding exchanges before switching. Forwarded replies carry no node ID.
    pub fn set_can_route(&mut self, route: CanRoute) {
        if self.can_route != route {
            self.clear_packet_state();
            self.fw_info = None;
            self.can_route = route;
        }
    }

    /// Selects a command destination on the current connection.
    #[must_use]
    pub fn with_can_route(mut self, route: CanRoute) -> Self {
        self.set_can_route(route);
        self
    }

    /// Returns whether this session uses BLE rather than USB serial.
    #[must_use]
    pub const fn is_ble(&self) -> bool {
        self.link.is_ble()
    }

    /// Returns whether a write error or disconnect prevents further I/O.
    #[must_use]
    pub const fn is_unusable(&self) -> bool {
        self.session_unusable
    }

    /// Returns the connected BLE peripheral identifier, if this session is BLE-backed.
    #[must_use]
    pub fn ble_peripheral_id(&self) -> Option<PeripheralId> {
        match &self.link {
            SessionLink::Ble { peripheral, .. } => Some(peripheral.id()),
            SessionLink::Serial(_) => None,
        }
    }

    /// Returns the negotiated BLE ATT MTU if this session is BLE-backed.
    #[must_use]
    pub fn ble_mtu(&self) -> Option<u16> {
        match &self.link {
            SessionLink::Ble { peripheral, .. } => Some(peripheral.mtu()),
            SessionLink::Serial(_) => None,
        }
    }

    /// Refreshes the cached BLE ATT MTU on platforms where discovery updates MTU lazily.
    pub fn refresh_ble_mtu(&mut self) {
        if let SessionLink::Ble {
            runtime,
            peripheral,
            ..
        } = &self.link
        {
            runtime.block_on(refresh_ble_mtu_if_needed(peripheral));
        }
    }

    /// Returns a concise transport description such as `"244-byte BLE chunks"` or `"USB serial"`.
    #[must_use]
    pub fn transport_chunk_summary(&self) -> String {
        match &self.link {
            SessionLink::Ble { peripheral, .. } => {
                format!("{}-byte BLE chunks", ble_write_chunk_size(peripheral.mtu()))
            }
            SessionLink::Serial(_) => "USB serial".to_owned(),
        }
    }

    /// Returns cached firmware identity captured by [`Self::firmware_version`] or [`Self::confirm_fw_version`].
    #[must_use]
    pub const fn cached_firmware_version(&self) -> Option<&FirmwareVersionInfo> {
        self.fw_info.as_ref()
    }

    /// Receives the next complete unsolicited VESC frame payload, waiting up to `timeout`.
    ///
    /// The bounded queue retains the newest 64 decoded frames. When it fills, the
    /// oldest frame is evicted and [`Self::dropped_unsolicited_packets`] increases.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] when the transport disconnects or frame decoding fails.
    pub fn receive_unsolicited_packet(
        &mut self,
        timeout: Duration,
    ) -> Result<Option<Vec<u8>>, VescClientError> {
        if self.session_unusable {
            return Err(session_unusable_error(VescClientFailure::Disconnect));
        }
        if let Some(packet) = self.unsolicited_packets.pop_front() {
            return Ok(Some(packet));
        }
        receive_unsolicited_packet_until(
            &self.responses,
            &mut self.decoder,
            &mut self.unsolicited_packets,
            &mut self.dropped_unsolicited_packets,
            Instant::now().checked_add(timeout),
        )
        .map_err(|outcome| match outcome {
            RetryOutcome::Fatal(error) => {
                self.session_unusable = true;
                error
            }
            RetryOutcome::Retryable(error) => error,
        })
    }

    /// Returns the number of unsolicited frames evicted because the queue was full.
    #[must_use]
    pub const fn dropped_unsolicited_packets(&self) -> u64 {
        self.dropped_unsolicited_packets
    }

    /// Disconnects this session and reports a BLE disconnect failure or timeout.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] with [`VescClientFailure::Disconnect`] when BLE disconnect
    /// times out or fails.
    pub fn disconnect(self) -> Result<(), VescClientError> {
        match self.link {
            SessionLink::Ble {
                runtime,
                peripheral,
                notification_task,
                ..
            } => {
                drop(notification_task);
                disconnect_ble(&runtime, BLE_DISCONNECT_TIMEOUT, peripheral.disconnect())
            }
            SessionLink::Serial(mut serial) => {
                serial.shutdown();
                Ok(())
            }
        }
    }

    /// Discards partial decoder bytes and moves any queued complete frames into the unsolicited queue.
    pub fn clear_packet_state(&mut self) {
        clear_response_state(
            &mut self.decoder,
            &self.responses,
            &mut self.unsolicited_packets,
            &mut self.dropped_unsolicited_packets,
        );
    }

    /// Sends pre-framed VESC UART bytes unchanged over the active transport.
    /// Use [`Self::send_command_bytes`] to apply the session's CAN route.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] with [`VescClientFailure::Write`] if the session is already
    /// unusable or writing fails.
    pub fn send_packet_bytes(&mut self, packet: &[u8]) -> Result<(), VescClientError> {
        if self.session_unusable {
            return Err(session_unusable_error(VescClientFailure::Write));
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
                None => Err(VescClientError::new(
                    VescClientFailure::Write,
                    "serial session has been closed",
                )),
            },
        };
        if result.is_err() {
            self.session_unusable = true;
        }
        result
    }

    /// Encodes and sends a VESC command byte with `payload` without waiting for a reply.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientFailure::ProtocolDecode`] for a forwarded discovery request
    /// or a forwarded command over 510 bytes including its command byte.
    /// Framing or writing failures return [`VescClientFailure::Write`].
    pub fn send_command_bytes(
        &mut self,
        command: u8,
        payload: &[u8],
    ) -> Result<(), VescClientError> {
        let len = payload.len().saturating_add(1);
        if !self.can_route.is_local() && len > CAN_FORWARD_MAX_INNER_LEN {
            return Err(can_protocol_error(CanForwardError::InnerPacketTooLong {
                actual: len,
            }));
        }
        let mut inner = Vec::with_capacity(len);
        inner.push(command);
        inner.extend_from_slice(payload);
        self.send_payload(self.can_route, &inner)
    }

    fn send_payload(&mut self, route: CanRoute, payload: &[u8]) -> Result<(), VescClientError> {
        let mut forwarded = [0; CAN_RX_BUFFER_MAX_LEN];
        let wire_payload = match route {
            CanRoute::Local => payload,
            CanRoute::Forwarded(node) => {
                let len = encode_forward_can(node, payload, &mut forwarded)
                    .map_err(can_protocol_error)?;
                forwarded
                    .get(..len)
                    .ok_or_else(|| can_protocol_error(CanForwardError::OutputTooShort))?
            }
        };
        let packet = encode_packet(wire_payload)
            .map_err(|error| VescClientError::new(VescClientFailure::Write, error.to_string()))?;
        self.send_packet_bytes(&packet)
    }

    /// Asks the local bridge for responding CAN nodes, preserving their wire order.
    ///
    /// Discovery bypasses the active route and waits up to five seconds for a reply.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] on transport failure, timeout, or an invalid reply
    /// such as one containing the broadcast ID 255.
    pub fn ping_can(&mut self) -> Result<Vec<CanNodeId>, VescClientError> {
        self.clear_packet_state();
        self.send_payload(CanRoute::Local, &encode_ping_can_request())?;
        let reply = self.receive_command_packet(COMM_PING_CAN, PING_CAN_TIMEOUT)?;
        let nodes = decode_ping_can_reply(&reply).map_err(can_protocol_error)?;
        Ok(nodes.iter().collect())
    }

    /// Waits up to `timeout` for a decoded frame starting with `expected_command`.
    ///
    /// Unrelated frames arriving before or alongside the match are preserved in the bounded
    /// unsolicited queue.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] on timeout, disconnect, or frame decode error.
    pub fn receive_command_packet(
        &mut self,
        expected_command: u8,
        timeout: Duration,
    ) -> Result<Vec<u8>, VescClientError> {
        if self.session_unusable {
            return Err(session_unusable_error(VescClientFailure::Disconnect));
        }
        self.recv_packet_outcome(expected_command, timeout)
            .map_err(|outcome| match outcome {
                RetryOutcome::Fatal(error) | RetryOutcome::Retryable(error) => error,
            })
    }

    /// Sends one raw VESC command and waits for a reply command without retrying.
    ///
    /// The caller owns the command payload and response interpretation. Any queued or partial
    /// packet state is cleared before sending so an older reply cannot satisfy this exchange.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] when packet encoding, writing, waiting, or frame decoding
    /// fails. After a write attempt, a failure does not prove that the firmware ignored the
    /// command; callers should report the operation outcome as unknown and must not retry blindly.
    pub fn raw_command_exchange(
        &mut self,
        command: u8,
        payload: &[u8],
        expected_reply_command: u8,
        timeout: Duration,
    ) -> Result<Vec<u8>, VescClientError> {
        self.clear_packet_state();
        self.send_command_bytes(command, payload)?;
        self.receive_command_packet(expected_reply_command, timeout)
    }

    /// Queries and decodes firmware identity using `COMM_FW_VERSION`.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] with [`VescClientFailure::FirmwareHandshake`] if the request,
    /// reply wait, or payload decode fails.
    pub fn firmware_version(&mut self) -> Result<FirmwareVersionInfo, VescClientError> {
        self.query_fw_info().map_err(|error| {
            VescClientError::new(
                VescClientFailure::FirmwareHandshake,
                error.detail().to_owned(),
            )
        })
    }

    /// Confirms firmware identity with bounded retries across transient timeouts.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] with [`VescClientFailure::FirmwareHandshake`] when all retry
    /// attempts fail or a fatal disconnect/write error occurs.
    pub fn confirm_fw_version(&mut self) -> Result<FirmwareVersionInfo, VescClientError> {
        self.query_fw_info_with_retries(
            FW_VERSION_OPEN_ATTEMPTS,
            FW_VERSION_OPEN_RETRY_DELAY,
            |_, _| {},
        )
        .map_err(|error| {
            VescClientError::new(
                VescClientFailure::FirmwareHandshake,
                error.detail().to_owned(),
            )
        })
    }

    /// Queries Lisp runtime statistics (`COMM_LISP_GET_STATS`, 134).
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] if writing fails, the reply times out, or the reply is invalid.
    pub fn lisp_stats(&mut self) -> Result<LispStatsReport, VescClientError> {
        self.lisp_stats_with_timeout(FW_VERSION_TIMEOUT)
    }

    /// Queries Lisp runtime statistics (`COMM_LISP_GET_STATS`, 134) within `timeout`.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] if writing fails, the reply times out, or the reply is invalid.
    pub fn lisp_stats_with_timeout(
        &mut self,
        timeout: Duration,
    ) -> Result<LispStatsReport, VescClientError> {
        let reply =
            self.send_command_with_timeout(&[COMM_LISP_GET_STATS], COMM_LISP_GET_STATS, timeout)?;
        parse_lisp_stats(&reply)
    }

    /// Sets Lisp evaluator running state (`COMM_LISP_SET_RUNNING`, 133), requiring a positive ACK.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] if writing fails, the reply times out, or the controller
    /// rejects the request.
    pub fn lisp_set_running(&mut self, running: bool) -> Result<(), VescClientError> {
        let reply = self.send_command(
            &[COMM_LISP_SET_RUNNING, u8::from(running)],
            COMM_LISP_SET_RUNNING,
        )?;
        if parse_simple_ack(&reply, COMM_LISP_SET_RUNNING)? {
            Ok(())
        } else {
            Err(VescClientError::new(
                VescClientFailure::ProtocolDecode,
                "VESC rejected Lisp running-state request",
            ))
        }
    }

    /// Erases Lisp code (`COMM_LISP_ERASE_CODE`, 132), requiring a positive ACK.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] if writing fails, the reply times out, or the controller
    /// rejects the erase.
    pub fn lisp_erase(&mut self) -> Result<(), VescClientError> {
        let reply = self.send_command(&[COMM_LISP_ERASE_CODE], COMM_LISP_ERASE_CODE)?;
        if parse_simple_ack(&reply, COMM_LISP_ERASE_CODE)? {
            Ok(())
        } else {
            Err(VescClientError::new(
                VescClientFailure::ProtocolDecode,
                "VESC rejected Lisp erase",
            ))
        }
    }

    /// Reads custom configuration bytes (`COMM_GET_CUSTOM_CONFIG`, 93).
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] if writing fails, the reply times out, or the config index
    /// in the reply does not match `index`.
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

    /// Exchanges application data (`COMM_CUSTOM_APP_DATA`, 36) with the default timeout.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] if writing fails or no `COMM_CUSTOM_APP_DATA` reply arrives
    /// before the deadline.
    pub fn app_data_exchange(&mut self, payload: &[u8]) -> Result<Vec<u8>, VescClientError> {
        self.app_data_exchange_with_timeout(payload, FW_VERSION_TIMEOUT)
    }

    /// Exchanges application data (`COMM_CUSTOM_APP_DATA`, 36) within `timeout`.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] if writing fails or no `COMM_CUSTOM_APP_DATA` reply arrives
    /// before `timeout`.
    pub fn app_data_exchange_with_timeout(
        &mut self,
        payload: &[u8],
        timeout: Duration,
    ) -> Result<Vec<u8>, VescClientError> {
        match self.app_data_exchange_with(payload, timeout, |reply| {
            AppDataReply::<Vec<u8>, std::convert::Infallible>::Match(reply.to_vec())
        }) {
            Ok(bytes) => Ok(bytes),
            Err(AppDataExchangeError::Client(error)) => Err(error),
            Err(AppDataExchangeError::Rejected(never)) => match never {},
        }
    }

    /// Sends a `COMM_CUSTOM_APP_DATA` request and waits up to `timeout` using `classifier`.
    ///
    /// The single transport reader continues reading until `Instant::now() + timeout`:
    /// - Non-app-data frames and frames for which `classifier` returns [`AppDataReply::Ignore`]
    ///   are queued into the bounded unsolicited packet queue without extending the deadline.
    /// - The first app-data frame returning [`AppDataReply::Match`] succeeds immediately with `T`.
    /// - The first app-data frame returning [`AppDataReply::Reject`] stops waiting immediately and
    ///   returns [`AppDataExchangeError::Rejected`].
    ///
    /// # Errors
    ///
    /// Returns [`AppDataExchangeError::Client`] on write, timeout, disconnect, or framing failure,
    /// or [`AppDataExchangeError::Rejected`] when `classifier` rejects a candidate reply.
    pub fn app_data_exchange_with<T, E>(
        &mut self,
        payload: &[u8],
        timeout: Duration,
        classifier: impl FnMut(&[u8]) -> AppDataReply<T, E>,
    ) -> Result<T, AppDataExchangeError<E>> {
        self.clear_packet_state();
        self.send_command_bytes(COMM_CUSTOM_APP_DATA, payload)?;
        self.receive_app_data_with(timeout, classifier)
    }

    /// Waits up to `timeout` for a `COMM_CUSTOM_APP_DATA` frame accepted by `classifier`.
    ///
    /// Unrelated frames (both non-app-data frames and app-data frames classified as
    /// [`AppDataReply::Ignore`]) are pushed to the bounded unsolicited queue without extending the
    /// deadline.
    ///
    /// # Errors
    ///
    /// Returns [`AppDataExchangeError::Client`] on timeout, disconnect, or framing failure, or
    /// [`AppDataExchangeError::Rejected`] when `classifier` returns [`AppDataReply::Reject`].
    pub fn receive_app_data_with<T, E>(
        &mut self,
        timeout: Duration,
        mut classifier: impl FnMut(&[u8]) -> AppDataReply<T, E>,
    ) -> Result<T, AppDataExchangeError<E>> {
        if self.session_unusable {
            return Err(AppDataExchangeError::Client(session_unusable_error(
                VescClientFailure::Disconnect,
            )));
        }
        let deadline = Instant::now().checked_add(timeout);
        let outcome = recv_matching_until(
            &self.responses,
            &mut self.decoder,
            &mut self.unsolicited_packets,
            &mut self.dropped_unsolicited_packets,
            deadline,
            |packet| {
                let Some((&command, payload)) = packet.split_first() else {
                    return FrameDecision::Ignore;
                };
                if command != COMM_CUSTOM_APP_DATA {
                    return FrameDecision::Ignore;
                }
                match classifier(payload) {
                    AppDataReply::Match(value) => FrameDecision::Match(value),
                    AppDataReply::Ignore => FrameDecision::Ignore,
                    AppDataReply::Reject(error) => FrameDecision::Reject(error),
                }
            },
        );
        match outcome {
            Ok(value) => Ok(value),
            Err(RecvError::Timeout) => Err(AppDataExchangeError::Client(VescClientError::new(
                VescClientFailure::ReplyTimeout,
                "timed out waiting for a VESC reply",
            ))),
            Err(RecvError::Disconnected(detail)) => {
                self.session_unusable = true;
                Err(AppDataExchangeError::Client(VescClientError::new(
                    VescClientFailure::Disconnect,
                    detail,
                )))
            }
            Err(RecvError::Decode(detail)) => Err(AppDataExchangeError::Client(
                VescClientError::new(VescClientFailure::ProtocolDecode, detail),
            )),
            Err(RecvError::Rejected(error)) => Err(AppDataExchangeError::Rejected(error)),
        }
    }

    fn send_command(&mut self, payload: &[u8], command: u8) -> Result<Vec<u8>, VescClientError> {
        self.send_command_with_timeout(payload, command, FW_VERSION_TIMEOUT)
    }

    fn send_command_with_timeout(
        &mut self,
        payload: &[u8],
        command: u8,
        timeout: Duration,
    ) -> Result<Vec<u8>, VescClientError> {
        self.clear_packet_state();
        self.send_payload(self.can_route, payload)?;
        self.receive_command_packet(command, timeout)
    }

    fn query_fw_info(&mut self) -> Result<FirmwareVersionInfo, VescClientError> {
        self.send_payload(self.can_route, &[COMM_FW_VERSION])?;
        let response = self.receive_command_packet(COMM_FW_VERSION, FW_VERSION_TIMEOUT)?;
        let info = parse_fw_version_info(&response)?;
        self.fw_info = Some(info.clone());
        Ok(info)
    }

    fn query_fw_info_with_retries(
        &mut self,
        attempts: NonZeroUsize,
        retry_delay: Duration,
        mut on_retry: impl FnMut(usize, usize),
    ) -> Result<FirmwareVersionInfo, VescClientError> {
        let mut attempt = 0_usize;
        retry_unless_fatal(attempts, retry_delay, || {
            attempt += 1;
            if attempt > 1 {
                on_retry(attempt, attempts.get());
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

    fn recv_packet_outcome(
        &mut self,
        expected_command: u8,
        timeout: Duration,
    ) -> Result<Vec<u8>, RetryOutcome<VescClientError>> {
        let result = recv_packet_until_deadline(
            &self.responses,
            &mut self.decoder,
            &mut self.unsolicited_packets,
            &mut self.dropped_unsolicited_packets,
            expected_command,
            Instant::now().checked_add(timeout),
        );
        if let Err(RetryOutcome::Fatal(_)) = &result {
            self.session_unusable = true;
        }
        result
    }
}

fn can_protocol_error(error: impl std::fmt::Display) -> VescClientError {
    VescClientError::new(VescClientFailure::ProtocolDecode, error.to_string())
}

fn session_unusable_error(step: VescClientFailure) -> VescClientError {
    VescClientError::new(
        step,
        "transport session is unusable after a write failure or disconnect and cannot safely retry",
    )
}

enum FrameDecision<T, E> {
    Match(T),
    Ignore,
    Reject(E),
}

enum RecvError<E> {
    Timeout,
    Disconnected(String),
    Decode(String),
    Rejected(E),
}

fn recv_matching_until<T, E>(
    responses: &Receiver<Vec<u8>>,
    decoder: &mut PacketDecoder,
    unsolicited_packets: &mut VecDeque<Vec<u8>>,
    dropped_unsolicited_packets: &mut u64,
    deadline: Option<Instant>,
    mut classify: impl FnMut(&[u8]) -> FrameDecision<T, E>,
) -> Result<T, RecvError<E>> {
    loop {
        let recv_result = match deadline {
            Some(deadline) => {
                let remaining = deadline.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    return Err(RecvError::Timeout);
                }
                responses.recv_timeout(remaining)
            }
            None => responses.recv().map_err(|_| RecvTimeoutError::Disconnected),
        };

        let bytes = match recv_result {
            Ok(bytes) => bytes,
            Err(RecvTimeoutError::Timeout) => return Err(RecvError::Timeout),
            Err(RecvTimeoutError::Disconnected) => {
                return Err(RecvError::Disconnected(
                    "VESC device disconnected or response stream closed while waiting for a reply"
                        .to_owned(),
                ));
            }
        };

        let packets = decoder
            .push(&bytes)
            .map_err(|_| RecvError::Decode("failed to decode a VESC reply".to_owned()))?;

        let mut outcome: Option<Result<T, E>> = None;
        for packet in packets {
            if outcome.is_none() {
                match classify(&packet) {
                    FrameDecision::Match(value) => {
                        outcome = Some(Ok(value));
                        continue;
                    }
                    FrameDecision::Reject(error) => {
                        outcome = Some(Err(error));
                        continue;
                    }
                    FrameDecision::Ignore => {}
                }
            }
            queue_unsolicited_packet(unsolicited_packets, dropped_unsolicited_packets, packet);
        }

        if let Some(result) = outcome {
            return result.map_err(RecvError::Rejected);
        }
    }
}

#[cfg(test)]
pub(crate) fn recv_packet_until(
    responses: &Receiver<Vec<u8>>,
    decoder: &mut PacketDecoder,
    unsolicited_packets: &mut VecDeque<Vec<u8>>,
    dropped_unsolicited_packets: &mut u64,
    expected_command: u8,
    deadline: Instant,
) -> Result<Vec<u8>, RetryOutcome<VescClientError>> {
    recv_packet_until_deadline(
        responses,
        decoder,
        unsolicited_packets,
        dropped_unsolicited_packets,
        expected_command,
        Some(deadline),
    )
}

fn recv_packet_until_deadline(
    responses: &Receiver<Vec<u8>>,
    decoder: &mut PacketDecoder,
    unsolicited_packets: &mut VecDeque<Vec<u8>>,
    dropped_unsolicited_packets: &mut u64,
    expected_command: u8,
    deadline: Option<Instant>,
) -> Result<Vec<u8>, RetryOutcome<VescClientError>> {
    match recv_matching_until::<Vec<u8>, std::convert::Infallible>(
        responses,
        decoder,
        unsolicited_packets,
        dropped_unsolicited_packets,
        deadline,
        |packet| {
            if packet.first().copied() == Some(expected_command) {
                FrameDecision::Match(packet.to_vec())
            } else {
                FrameDecision::Ignore
            }
        },
    ) {
        Ok(packet) => Ok(packet),
        Err(RecvError::Timeout) => Err(RetryOutcome::Retryable(VescClientError::new(
            VescClientFailure::ReplyTimeout,
            "timed out waiting for a VESC reply",
        ))),
        Err(RecvError::Disconnected(detail)) => Err(RetryOutcome::Fatal(VescClientError::new(
            VescClientFailure::Disconnect,
            detail,
        ))),
        Err(RecvError::Decode(detail)) => Err(RetryOutcome::Retryable(VescClientError::new(
            VescClientFailure::ProtocolDecode,
            detail,
        ))),
        Err(RecvError::Rejected(never)) => match never {},
    }
}

fn receive_unsolicited_packet_until(
    responses: &Receiver<Vec<u8>>,
    decoder: &mut PacketDecoder,
    unsolicited_packets: &mut VecDeque<Vec<u8>>,
    dropped_unsolicited_packets: &mut u64,
    deadline: Option<Instant>,
) -> Result<Option<Vec<u8>>, RetryOutcome<VescClientError>> {
    loop {
        if let Some(packet) = unsolicited_packets.pop_front() {
            return Ok(Some(packet));
        }
        let recv_result = match deadline {
            Some(deadline) => {
                let remaining = deadline.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    return Ok(None);
                }
                responses.recv_timeout(remaining)
            }
            None => responses.recv().map_err(|_| RecvTimeoutError::Disconnected),
        };
        let bytes = match recv_result {
            Ok(bytes) => bytes,
            Err(RecvTimeoutError::Timeout) => return Ok(None),
            Err(RecvTimeoutError::Disconnected) => {
                return Err(RetryOutcome::Fatal(VescClientError::new(
                    VescClientFailure::Disconnect,
                    "VESC device disconnected or response stream closed while waiting for a frame",
                )));
            }
        };
        let packets = decoder.push(&bytes).map_err(|_| {
            RetryOutcome::Retryable(VescClientError::new(
                VescClientFailure::ProtocolDecode,
                "failed to decode a VESC frame",
            ))
        })?;
        for packet in packets {
            queue_unsolicited_packet(unsolicited_packets, dropped_unsolicited_packets, packet);
        }
    }
}

pub(crate) fn queue_unsolicited_packet(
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

pub(crate) fn clear_response_state(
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

/// Outcome returned by a retryable operation passed to [`retry_unless_fatal`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RetryOutcome<E> {
    /// Failure is transient and may be retried up to the attempt budget.
    Retryable(E),
    /// Failure is terminal; stop retrying immediately and return `E`.
    Fatal(E),
}

/// Retries `operation` up to `attempts` times unless it returns [`RetryOutcome::Fatal`].
///
/// # Errors
///
/// Returns the first [`RetryOutcome::Fatal`] error or the final [`RetryOutcome::Retryable`] error
/// once all `attempts` are exhausted.
pub fn retry_unless_fatal<T, E>(
    attempts: NonZeroUsize,
    retry_delay: Duration,
    mut operation: impl FnMut() -> Result<T, RetryOutcome<E>>,
) -> Result<T, E> {
    let mut remaining = attempts.get();
    loop {
        match operation() {
            Ok(value) => return Ok(value),
            Err(RetryOutcome::Fatal(error)) => return Err(error),
            Err(RetryOutcome::Retryable(error)) => {
                remaining -= 1;
                if remaining == 0 {
                    return Err(error);
                }
                if !retry_delay.is_zero() {
                    thread::sleep(retry_delay);
                }
            }
        }
    }
}

pub(crate) fn parse_fw_version_info(
    response: &[u8],
) -> Result<FirmwareVersionInfo, VescClientError> {
    let mut reader = BeReader::new(response);
    if read_u8(&mut reader)? != COMM_FW_VERSION {
        return Err(malformed_reply(
            "unexpected VESC reply while reading firmware version",
        ));
    }

    let version = FirmwareVersion::new(read_i8(&mut reader)?, read_i8(&mut reader)?);
    let hw_name = read_string(&mut reader)?.to_owned();
    let uuid_slice = reader
        .read_slice(12)
        .map_err(|_| malformed_reply("truncated VESC reply"))?;
    let uuid: [u8; 12] = uuid_slice
        .try_into()
        .map_err(|_| malformed_reply("truncated VESC reply"))?;
    let _is_paired = read_i8(&mut reader)?;
    let _is_test_fw = read_i8(&mut reader)?;
    let hw_type = HardwareType::from_raw(read_i8(&mut reader)?);
    let custom_config_num = read_u8(&mut reader)?;
    let _has_phase_filters = read_i8(&mut reader)?;
    let _qml_hw = read_i8(&mut reader)?;
    let qml_app_flags = read_u8(&mut reader)?;
    let qmlui_crc = parse_optional_hw_conf_crc(reader);

    Ok(FirmwareVersionInfo {
        version,
        hw_name,
        uuid,
        hw_type,
        custom_config_num,
        qml_app_flags,
        qmlui_crc,
    })
}

fn parse_optional_hw_conf_crc(mut reader: BeReader<'_>) -> Option<u32> {
    let _nrf_flags = reader.read_u8().ok()?;
    let _fw_name = read_string(&mut reader).ok()?;
    reader.read_u32().ok()
}

pub(crate) fn parse_lisp_stats(response: &[u8]) -> Result<LispStatsReport, VescClientError> {
    let mut reader = BeReader::new(response);
    if read_u8(&mut reader)? != COMM_LISP_GET_STATS {
        return Err(malformed_reply("unexpected Lisp stats reply"));
    }

    Ok(LispStatsReport {
        cpu_usage: f32::from(read_i16(&mut reader)?) / 100.0,
        heap_usage: f32::from(read_i16(&mut reader)?) / 100.0,
        memory_usage: f32::from(read_i16(&mut reader)?) / 100.0,
        stack_usage: f32::from(read_i16(&mut reader)?) / 100.0,
        result: read_u8(&mut reader)?,
    })
}

/// Parses a standard VESC command ACK frame `[command, ack_flag]`.
///
/// # Errors
///
/// Returns [`VescClientError`] with [`VescClientFailure::ProtocolDecode`] if the reply is
/// truncated or does not begin with `expected_command`.
pub fn parse_simple_ack(response: &[u8], expected_command: u8) -> Result<bool, VescClientError> {
    let mut reader = BeReader::new(response);
    if read_u8(&mut reader)? != expected_command {
        return Err(malformed_reply("unexpected VESC reply"));
    }

    Ok(read_u8(&mut reader)? > 0)
}

fn read_string<'a>(reader: &mut BeReader<'a>) -> Result<&'a str, VescClientError> {
    let remaining = reader.rest();
    let len = remaining
        .iter()
        .position(|byte| *byte == 0)
        .ok_or_else(|| malformed_reply("missing NUL terminator"))?;
    let bytes = reader
        .read_slice(len)
        .map_err(|_| malformed_reply("truncated VESC reply"))?;
    let _nul = reader
        .read_u8()
        .map_err(|_| malformed_reply("truncated VESC reply"))?;
    std::str::from_utf8(bytes).map_err(|_| malformed_reply("invalid UTF-8"))
}

fn read_u8(reader: &mut BeReader<'_>) -> Result<u8, VescClientError> {
    reader
        .read_u8()
        .map_err(|_| malformed_reply("truncated VESC reply"))
}

fn read_i8(reader: &mut BeReader<'_>) -> Result<i8, VescClientError> {
    reader
        .read_i8()
        .map_err(|_| malformed_reply("truncated VESC reply"))
}

fn read_i16(reader: &mut BeReader<'_>) -> Result<i16, VescClientError> {
    reader
        .read_i16()
        .map_err(|_| malformed_reply("truncated VESC reply"))
}

fn malformed_reply(reason: &str) -> VescClientError {
    VescClientError::new(VescClientFailure::ProtocolDecode, reason)
}
