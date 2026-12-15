//! Bluetooth Low Energy VESC UART session setup, write chunking, and diagnostics.

use std::future::Future;
use std::pin::{Pin, pin};
use std::sync::mpsc;
use std::time::{Duration, Instant};

use btleplug::api::{
    Central, CentralEvent, CharPropFlags, Characteristic, Manager as _, Peripheral as _, WriteType,
};
use btleplug::platform::{Manager, Peripheral, PeripheralId};
use futures_util::future::{Either, select};
use futures_util::{Stream, StreamExt};
use tokio::runtime::Handle;
use tokio::time;
use uuid::Uuid;

use crate::discovery::{DiscoveryError, find_matching_peripheral, vesc_tool_scan_filter};
use crate::error::{VescClientError, VescClientFailure};
use crate::session::{SessionLink, VescSession};
use crate::target::LoopbackTarget;

const VESC_BLE_UART_RX_UUID: Uuid = Uuid::from_u128(0x6e40_0002_b5a3_f393_e0a9_e50e_24dc_ca9e);
const VESC_BLE_UART_TX_UUID: Uuid = Uuid::from_u128(0x6e40_0003_b5a3_f393_e0a9_e50e_24dc_ca9e);

pub(crate) const SCAN_TIMEOUT: Duration = Duration::from_secs(8);
pub(crate) const CONNECT_TIMEOUT: Duration = Duration::from_secs(8);
pub(crate) const WRITE_CHUNK_TIMEOUT: Duration = Duration::from_secs(5);
pub(crate) const WRITE_PACKET_TIMEOUT: Duration = Duration::from_secs(15);
pub(crate) const BLE_IS_CONNECTED_TIMEOUT: Duration = Duration::from_millis(250);
pub(crate) const BLE_DISCONNECT_TIMEOUT: Duration = Duration::from_secs(2);
pub(crate) const BLE_SETUP_TIMEOUT: Duration = Duration::from_secs(2);
pub(crate) const BLE_SMALL_CHUNK_COUNT_THRESHOLD: usize = 4;
pub(crate) const BLE_APPLE_INTER_CHUNK_DELAY: Duration = Duration::from_millis(3);
pub(crate) const BLE_WITHOUT_RESPONSE_BARRIER_INTERVAL: usize = 6;
pub(crate) const BLE_DEFAULT_MTU: u16 = 23;
pub(crate) const MTU_REFRESH_TIMEOUT: Duration = Duration::from_secs(2);
pub(crate) const ATT_WRITE_HEADER_LEN: u16 = 3;
pub(crate) const BLE_WRITE_CHUNK_SIZE: usize = 20;
pub(crate) const MAX_BLE_WRITE_CHUNK_SIZE: usize = 512;

#[derive(Debug)]
pub(crate) struct AbortOnDropTask(pub(crate) tokio::task::JoinHandle<()>);

impl Drop for AbortOnDropTask {
    fn drop(&mut self) {
        self.0.abort();
    }
}

pub(crate) async fn await_ble_step<F, T, E>(
    stage: VescClientFailure,
    timeout: Duration,
    timeout_message: &str,
    error_message: &str,
    future: F,
) -> Result<T, VescClientError>
where
    F: Future<Output = Result<T, E>>,
{
    match time::timeout(timeout, future).await {
        Ok(Ok(value)) => Ok(value),
        Ok(Err(_)) => Err(VescClientError::new(stage, error_message)),
        Err(_) => Err(VescClientError::new(stage, timeout_message)),
    }
}

pub(crate) async fn run_connect_with_cleanup<ConnectFut, SetupFut, DisconnectFut, T, E>(
    connect_timeout: Duration,
    disconnect_timeout: Duration,
    connect: ConnectFut,
    setup: impl FnOnce() -> SetupFut,
    disconnect: impl FnOnce() -> DisconnectFut,
) -> Result<T, VescClientError>
where
    ConnectFut: Future<Output = Result<(), E>>,
    SetupFut: Future<Output = Result<T, VescClientError>>,
    DisconnectFut: Future<Output = Result<(), E>>,
{
    let connect_result = time::timeout(connect_timeout, connect).await;
    match connect_result {
        Ok(Ok(())) => {}
        Ok(Err(_)) => {
            let _ = time::timeout(disconnect_timeout, disconnect()).await;
            return Err(VescClientError::new(
                VescClientFailure::Connect,
                "failed to connect to the BLE device",
            ));
        }
        Err(_) => {
            let _ = time::timeout(disconnect_timeout, disconnect()).await;
            return Err(VescClientError::new(
                VescClientFailure::Connect,
                "timed out connecting to the BLE device",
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

fn map_discovery_error(error: DiscoveryError) -> VescClientError {
    match error {
        DiscoveryError::InspectFailed => VescClientError::new(
            VescClientFailure::Discovery,
            "failed to inspect BLE peripherals",
        ),
    }
}

pub(crate) async fn open_ble_session(
    target: &LoopbackTarget,
    expected_peripheral_id: Option<&PeripheralId>,
    runtime: Handle,
    on_stage: &mut dyn FnMut(&str),
) -> Result<VescSession, VescClientError> {
    let (adapter, peripheral) =
        discover_ble_peripheral(target, expected_peripheral_id, on_stage).await?;

    on_stage("Connecting to BLE device");
    let (rx_char, responses_rx, notification_task) = run_connect_with_cleanup(
        CONNECT_TIMEOUT,
        BLE_DISCONNECT_TIMEOUT,
        peripheral.connect(),
        || subscribe_ble_uart(&adapter, &peripheral, on_stage),
        || peripheral.disconnect(),
    )
    .await?;

    Ok(VescSession::from_link(
        SessionLink::Ble {
            runtime,
            peripheral,
            rx_char,
            notification_task,
        },
        responses_rx,
    ))
}

async fn discover_ble_peripheral(
    target: &LoopbackTarget,
    expected_peripheral_id: Option<&PeripheralId>,
    on_stage: &mut dyn FnMut(&str),
) -> Result<(btleplug::platform::Adapter, Peripheral), VescClientError> {
    on_stage("Initializing Bluetooth");
    let manager = await_ble_step(
        VescClientFailure::Discovery,
        CONNECT_TIMEOUT,
        "timed out initializing Bluetooth",
        "failed to initialize Bluetooth",
        Manager::new(),
    )
    .await?;
    let adapters = await_ble_step(
        VescClientFailure::Discovery,
        CONNECT_TIMEOUT,
        "timed out enumerating Bluetooth adapters",
        "failed to enumerate Bluetooth adapters",
        manager.adapters(),
    )
    .await?;
    let adapter = adapters.into_iter().next().ok_or_else(|| {
        VescClientError::new(VescClientFailure::Discovery, "no Bluetooth adapter found")
    })?;

    on_stage(&format!(
        "Scanning for BLE device ({})",
        target.progress_label()
    ));
    await_ble_step(
        VescClientFailure::Discovery,
        SCAN_TIMEOUT,
        "timed out starting BLE scan",
        "failed to start BLE scan",
        adapter.start_scan(vesc_tool_scan_filter()),
    )
    .await?;

    let discovery = time::timeout(
        SCAN_TIMEOUT,
        find_matching_peripheral(&adapter, target, expected_peripheral_id),
    )
    .await;
    let _ = time::timeout(BLE_SETUP_TIMEOUT, adapter.stop_scan()).await;
    let peripheral = discovery
        .map_err(|_| {
            VescClientError::new(
                VescClientFailure::Discovery,
                "scan timed out while opening the BLE transport",
            )
        })?
        .map_err(map_discovery_error)?;
    Ok((adapter, peripheral))
}

async fn subscribe_ble_uart(
    adapter: &btleplug::platform::Adapter,
    peripheral: &Peripheral,
    on_stage: &mut dyn FnMut(&str),
) -> Result<(Characteristic, mpsc::Receiver<Vec<u8>>, AbortOnDropTask), VescClientError> {
    on_stage("Discovering BLE services");
    await_ble_step(
        VescClientFailure::MtuServiceSetup,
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
            VescClientError::new(
                VescClientFailure::MtuServiceSetup,
                "missing BLE RX characteristic",
            )
        })?;
    let tx_char = characteristics
        .iter()
        .find(|characteristic| characteristic.uuid == VESC_BLE_UART_TX_UUID)
        .cloned()
        .ok_or_else(|| {
            VescClientError::new(
                VescClientFailure::MtuServiceSetup,
                "missing BLE TX characteristic",
            )
        })?;

    on_stage("Subscribing to BLE UART notifications");
    let (responses_tx, responses_rx) = mpsc::channel();
    let notification_uuid = tx_char.uuid;
    let peripheral_id = peripheral.id();
    let mut adapter_events = time::timeout(BLE_SETUP_TIMEOUT, adapter.events())
        .await
        .ok()
        .and_then(Result::ok);
    let mut notifications = await_ble_step(
        VescClientFailure::MtuServiceSetup,
        CONNECT_TIMEOUT,
        "timed out opening BLE TX notification stream",
        "missing BLE TX characteristic",
        peripheral.notifications(),
    )
    .await?;

    await_ble_step(
        VescClientFailure::MtuServiceSetup,
        CONNECT_TIMEOUT,
        "timed out subscribing to BLE TX notifications",
        "failed to subscribe to BLE TX notifications",
        peripheral.subscribe(&tx_char),
    )
    .await?;

    refresh_ble_mtu_if_needed(peripheral).await;

    let adapter_for_task = adapter.clone();
    let notification_task = AbortOnDropTask(tokio::spawn(async move {
        // Keep the adapter alive while its event stream is polled (required by WinRT).
        let _adapter = adapter_for_task;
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

pub(crate) async fn refresh_ble_mtu_if_needed(peripheral: &Peripheral) {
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
pub(crate) struct BleChunkWriteStep {
    pub(crate) write_type: WriteType,
    pub(crate) delay_after: Duration,
}

pub(crate) fn plan_ble_chunk_write(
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
pub(crate) enum BleWriteFailureKind {
    ChunkTimeout { timeout: Duration },
    PacketTimeout { timeout: Duration },
    DriverError(String),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum BleConnectionState {
    Known(bool),
    CheckFailed(String),
    CheckTimedOut,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct BleWriteDiagnostics {
    pub(crate) kind: BleWriteFailureKind,
    pub(crate) mtu: u16,
    pub(crate) chunk_size: usize,
    pub(crate) rx_properties: CharPropFlags,
    pub(crate) write_type: WriteType,
    pub(crate) chunk_idx: usize,
    pub(crate) total_chunks: usize,
    pub(crate) packet_bytes_written: usize,
    pub(crate) packet_len: usize,
    pub(crate) elapsed: Duration,
    pub(crate) connection_state: BleConnectionState,
}

impl BleWriteDiagnostics {
    pub(crate) fn format_message(&self) -> String {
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

pub(crate) async fn write_ble_uart_packet(
    peripheral: &Peripheral,
    rx_char: &Characteristic,
    packet: &[u8],
) -> Result<(), VescClientError> {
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
    Err(VescClientError::new(
        VescClientFailure::Write,
        diagnostics.format_message(),
    ))
}

fn ble_write_chunk_count(packet_len: usize, chunk_size: usize) -> usize {
    if packet_len == 0 {
        0
    } else {
        packet_len.div_ceil(chunk_size.max(BLE_WRITE_CHUNK_SIZE))
    }
}

pub(crate) fn ble_write_chunk_size(att_mtu: u16) -> usize {
    usize::from(att_mtu.saturating_sub(ATT_WRITE_HEADER_LEN))
        .clamp(BLE_WRITE_CHUNK_SIZE, MAX_BLE_WRITE_CHUNK_SIZE)
}

pub(crate) fn ble_write_chunks_for_size(
    packet: &[u8],
    chunk_size: usize,
) -> impl Iterator<Item = &[u8]> {
    packet.chunks(chunk_size.max(BLE_WRITE_CHUNK_SIZE))
}

#[cfg(test)]
pub(crate) fn ble_write_chunks(packet: &[u8]) -> impl Iterator<Item = &[u8]> {
    ble_write_chunks_for_size(packet, BLE_WRITE_CHUNK_SIZE)
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::time::{Duration, Instant};

    use btleplug::api::{CharPropFlags, WriteType};

    use super::{
        BLE_WITHOUT_RESPONSE_BARRIER_INTERVAL, BleChunkWriteStep, BleConnectionState,
        BleWriteDiagnostics, BleWriteFailureKind, WRITE_CHUNK_TIMEOUT, WRITE_PACKET_TIMEOUT,
        await_ble_step, ble_write_chunk_size, ble_write_chunks, ble_write_chunks_for_size,
        plan_ble_chunk_write, run_connect_with_cleanup,
    };
    use crate::error::{VescClientError, VescClientFailure};

    #[test]
    fn ble_uart_writes_are_split_into_vesc_tool_sized_chunks() {
        let packet = [0_u8; 41];
        let chunks = ble_write_chunks(&packet)
            .map(<[u8]>::len)
            .collect::<Vec<_>>();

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
    fn ble_write_diagnostics_distinguishes_timeouts_and_preserves_driver_context() {
        let props = CharPropFlags::WRITE_WITHOUT_RESPONSE | CharPropFlags::WRITE;
        let chunk_timeout = BleWriteDiagnostics {
            kind: BleWriteFailureKind::ChunkTimeout {
                timeout: WRITE_CHUNK_TIMEOUT,
            },
            mtu: 23,
            chunk_size: 20,
            rx_properties: props,
            write_type: WriteType::WithoutResponse,
            chunk_idx: 3,
            total_chunks: 26,
            packet_bytes_written: 60,
            packet_len: 518,
            elapsed: Duration::from_millis(5_004),
            connection_state: BleConnectionState::Known(true),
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

        let packet_timeout = BleWriteDiagnostics {
            kind: BleWriteFailureKind::PacketTimeout {
                timeout: WRITE_PACKET_TIMEOUT,
            },
            mtu: 247,
            chunk_size: 244,
            rx_properties: CharPropFlags::WRITE_WITHOUT_RESPONSE,
            write_type: WriteType::WithoutResponse,
            chunk_idx: 2,
            total_chunks: 3,
            packet_bytes_written: 488,
            packet_len: 518,
            elapsed: Duration::from_millis(15_002),
            connection_state: BleConnectionState::Known(false),
        }
        .format_message();
        assert!(packet_timeout.contains("BLE packet write timed out"));
        assert!(packet_timeout.contains("15s"));
        assert!(packet_timeout.contains("mtu=247"));
        assert!(packet_timeout.contains("chunk_size=244"));
        assert!(packet_timeout.contains("chunk_idx=2/3"));
        assert!(packet_timeout.contains("packet_bytes=488/518"));
        assert!(packet_timeout.contains("is_connected=false"));

        let driver_error = BleWriteDiagnostics {
            kind: BleWriteFailureKind::DriverError(btleplug::Error::NotConnected.to_string()),
            mtu: 247,
            chunk_size: 244,
            rx_properties: props,
            write_type: WriteType::WithResponse,
            chunk_idx: 0,
            total_chunks: 3,
            packet_bytes_written: 0,
            packet_len: 518,
            elapsed: Duration::from_millis(12),
            connection_state: BleConnectionState::CheckTimedOut,
        }
        .format_message();
        assert!(driver_error.contains("Not connected"));
        assert!(driver_error.contains("WithResponse"));
        assert!(driver_error.contains("is_connected=timed_out"));
    }

    #[test]
    fn ble_chunk_write_plan_avoids_corebluetooth_saturation_and_respects_char_props() {
        let both = CharPropFlags::WRITE_WITHOUT_RESPONSE | CharPropFlags::WRITE;
        let only_without_resp = CharPropFlags::WRITE_WITHOUT_RESPONSE;
        let only_write = CharPropFlags::WRITE;

        for idx in 0..3 {
            let step = plan_ble_chunk_write(true, both, idx, 3);
            assert_eq!(step.write_type, WriteType::WithResponse);
            assert_eq!(step.delay_after, Duration::ZERO);
        }

        let low_mtu_steps: Vec<_> = (0..26)
            .map(|idx| plan_ble_chunk_write(true, both, idx, 26))
            .collect();
        for (idx, step) in low_mtu_steps.iter().enumerate() {
            if (idx + 1).is_multiple_of(BLE_WITHOUT_RESPONSE_BARRIER_INTERVAL) {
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

        for total in [3_usize, 26_usize] {
            for idx in 0..total {
                let step = plan_ble_chunk_write(true, only_without_resp, idx, total);
                assert_eq!(step.write_type, WriteType::WithoutResponse);
                if idx + 1 < total {
                    assert!(!step.delay_after.is_zero());
                } else {
                    assert_eq!(step.delay_after, Duration::ZERO);
                }
            }
        }
        assert_eq!(
            plan_ble_chunk_write(true, only_without_resp, 0, 1),
            BleChunkWriteStep {
                write_type: WriteType::WithoutResponse,
                delay_after: Duration::ZERO,
            }
        );

        assert_eq!(
            plan_ble_chunk_write(false, only_write, 0, 26),
            BleChunkWriteStep {
                write_type: WriteType::WithResponse,
                delay_after: Duration::ZERO,
            }
        );

        assert_eq!(
            plan_ble_chunk_write(false, both, 0, 26),
            BleChunkWriteStep {
                write_type: WriteType::WithoutResponse,
                delay_after: Duration::ZERO,
            }
        );
    }

    #[test]
    fn ble_step_timeouts_prevent_unbounded_open_hangs_and_clean_up_connections() {
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_time()
            .build()
            .expect("create runtime");

        runtime.block_on(async {
            let err = await_ble_step(
                VescClientFailure::MtuServiceSetup,
                Duration::from_millis(15),
                "timed out subscribing to BLE TX notifications",
                "failed to subscribe to BLE TX notifications",
                std::future::pending::<Result<(), ()>>(),
            )
            .await
            .expect_err("pending step must time out");
            assert_eq!(err.step(), VescClientFailure::MtuServiceSetup);
            assert!(
                err.to_string()
                    .contains("timed out subscribing to BLE TX notifications"),
                "{err}"
            );

            let disconnect_calls = Arc::new(AtomicUsize::new(0));
            let disconnect_calls_ref = Arc::clone(&disconnect_calls);
            let connect_err = run_connect_with_cleanup(
                Duration::from_millis(15),
                Duration::from_millis(15),
                std::future::pending::<Result<(), ()>>(),
                || async { Ok::<_, VescClientError>(()) },
                || {
                    let calls = Arc::clone(&disconnect_calls_ref);
                    async move {
                        calls.fetch_add(1, Ordering::SeqCst);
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
            assert_eq!(disconnect_calls.load(Ordering::SeqCst), 1);

            let setup_disconnect_calls = Arc::new(AtomicUsize::new(0));
            let setup_disconnect_ref = Arc::clone(&setup_disconnect_calls);
            let started = Instant::now();
            let setup_err = run_connect_with_cleanup(
                Duration::from_millis(20),
                Duration::from_millis(15),
                async { Ok::<(), ()>(()) },
                || async {
                    await_ble_step(
                        VescClientFailure::MtuServiceSetup,
                        Duration::from_millis(15),
                        "timed out subscribing to BLE TX notifications",
                        "failed to subscribe to BLE TX notifications",
                        std::future::pending::<Result<(), ()>>(),
                    )
                    .await
                },
                || {
                    let calls = Arc::clone(&setup_disconnect_ref);
                    async move {
                        calls.fetch_add(1, Ordering::SeqCst);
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
            assert_eq!(setup_disconnect_calls.load(Ordering::SeqCst), 1);
            assert!(
                started.elapsed() < Duration::from_secs(1),
                "stalled subscribe + disconnect exceeded bound: {:?}",
                started.elapsed()
            );
        });
    }
}
