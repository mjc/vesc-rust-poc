//! BLE and USB serial discovery for VESC host targets.

use std::time::Duration;

use btleplug::api::{Central, Manager as _, Peripheral as _, ScanFilter};
use btleplug::platform::{Adapter, Manager, Peripheral, PeripheralId};
use tokio::time;
use uuid::Uuid;

use crate::error::{VescClientError, VescClientFailure};
use crate::serial;
use crate::target::LoopbackTarget;

pub(crate) const VESC_BLE_UART_SERVICE_UUID: Uuid =
    Uuid::from_u128(0x6e40_0001_b5a3_f393_e0a9_e50e_24dc_ca9e);

/// Transport over which a VESC device was discovered.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum DiscoveryTransport {
    /// Bluetooth Low Energy VESC UART.
    Ble,
    /// USB serial VESC UART.
    UsbSerial,
}

/// A VESC candidate found during host discovery.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DiscoveredDevice {
    transport: DiscoveryTransport,
    name: Option<String>,
    address_or_path: String,
    rssi: Option<i16>,
    matched_vesc_identifier: bool,
}

impl DiscoveredDevice {
    /// Constructs a discovered VESC candidate record.
    #[must_use]
    pub const fn new(
        transport: DiscoveryTransport,
        name: Option<String>,
        address_or_path: String,
        rssi: Option<i16>,
        matched_vesc_identifier: bool,
    ) -> Self {
        Self {
            transport,
            name,
            address_or_path,
            rssi,
            matched_vesc_identifier,
        }
    }

    /// Returns the transport used by this candidate.
    #[must_use]
    pub const fn transport(&self) -> DiscoveryTransport {
        self.transport
    }

    /// Returns the advertised BLE name, if available.
    #[must_use]
    pub fn name(&self) -> Option<&str> {
        self.name.as_deref()
    }

    /// Returns the BLE address or USB serial device path.
    #[must_use]
    pub fn address_or_path(&self) -> &str {
        &self.address_or_path
    }

    /// Returns the received signal strength in dBm when BLE reported it.
    #[must_use]
    pub const fn rssi(&self) -> Option<i16> {
        self.rssi
    }

    /// Returns whether the candidate matched VESC's BLE UART or USB serial identifier.
    #[must_use]
    pub const fn matched_vesc_identifier(&self) -> bool {
        self.matched_vesc_identifier
    }

    /// Deterministic JSON representation for CLI output.
    #[must_use]
    pub fn to_json(&self) -> serde_json::Value {
        serde_json::json!({
            "transport": match self.transport {
                DiscoveryTransport::Ble => "ble",
                DiscoveryTransport::UsbSerial => "usb-serial",
            },
            "name": self.name,
            "address_or_path": self.address_or_path,
            "rssi": self.rssi,
            "matched_vesc_identifier": self.matched_vesc_identifier,
        })
    }
}

/// Scans BLE (for `timeout` when non-zero) and enumerates USB serial devices for VESC candidates.
///
/// # Errors
///
/// Returns [`VescClientError`] with [`VescClientFailure::Discovery`] if serial port enumeration
/// or Bluetooth scanning fails.
pub fn discover_devices(timeout: Duration) -> Result<Vec<DiscoveredDevice>, VescClientError> {
    let ports = serialport::available_ports()
        .map_err(|error| VescClientError::new(VescClientFailure::Discovery, error.to_string()))?;
    let mut devices = serial::discovered_usb_ports(&ports);
    if timeout.is_zero() {
        devices.sort_by(|a, b| {
            (a.transport(), a.address_or_path()).cmp(&(b.transport(), b.address_or_path()))
        });
        return Ok(devices);
    }

    let runtime = crate::session::shared_ble_runtime().map_err(|error| {
        VescClientError::new(VescClientFailure::Discovery, error.detail().to_owned())
    })?;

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
        time::timeout(timeout, adapter.start_scan(vesc_tool_scan_filter()))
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
                .filter(|properties| is_vesc_service(&properties.services))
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum DiscoveryError {
    InspectFailed,
}

pub(crate) fn vesc_tool_scan_filter() -> ScanFilter {
    ScanFilter::default()
}

pub(crate) async fn find_matching_peripheral(
    adapter: &Adapter,
    target: &LoopbackTarget,
    expected_peripheral_id: Option<&PeripheralId>,
) -> Result<Peripheral, DiscoveryError> {
    loop {
        let peripherals = adapter
            .peripherals()
            .await
            .map_err(|_| DiscoveryError::InspectFailed)?;
        for peripheral in peripherals {
            let actual_id = peripheral.id();
            let Some(properties) = peripheral.properties().await.ok().flatten() else {
                continue;
            };
            if peripheral_matches_candidate(
                target,
                expected_peripheral_id.map(|expected| expected == &actual_id),
                Some(&properties.address.to_string()),
                properties.local_name.as_deref(),
                &properties.services,
            ) {
                return Ok(peripheral);
            }
        }
        time::sleep(Duration::from_millis(100)).await;
    }
}

pub(crate) fn peripheral_matches_candidate(
    target: &LoopbackTarget,
    peripheral_id_matches: Option<bool>,
    address: Option<&str>,
    local_name: Option<&str>,
    services: &[Uuid],
) -> bool {
    if peripheral_id_matches == Some(false) {
        return false;
    }
    target_matches_properties(target, address, local_name, services)
}

pub(crate) fn target_matches_properties(
    target: &LoopbackTarget,
    address: Option<&str>,
    local_name: Option<&str>,
    services: &[Uuid],
) -> bool {
    target.matches_ble_properties(address, local_name, services)
}

pub(crate) fn is_vesc_service(services: &[Uuid]) -> bool {
    services.contains(&VESC_BLE_UART_SERVICE_UUID)
}

pub(crate) fn ble_candidate(
    address: String,
    name: Option<String>,
    rssi: Option<i16>,
    services: &[Uuid],
) -> Option<DiscoveredDevice> {
    is_vesc_service(services)
        .then(|| DiscoveredDevice::new(DiscoveryTransport::Ble, name, address, rssi, true))
}

#[cfg(test)]
mod tests {
    use uuid::Uuid;

    use super::{
        DiscoveredDevice, DiscoveryTransport, VESC_BLE_UART_SERVICE_UUID, ble_candidate,
        peripheral_matches_candidate, target_matches_properties, vesc_tool_scan_filter,
    };
    use crate::target::LoopbackTarget;

    #[test]
    fn target_matching_covers_scan_filter_and_selectors() {
        assert!(
            vesc_tool_scan_filter().services.is_empty(),
            "expected unfiltered VESC Tool BLE scan"
        );

        let service_uuid = VESC_BLE_UART_SERVICE_UUID;
        let named = LoopbackTarget::named("Floatwheel PintV");
        assert!(target_matches_properties(
            &named,
            Some("AA:BB:CC:DD:EE:FF"),
            Some("Floatwheel PintV"),
            &[]
        ));
        assert!(!target_matches_properties(
            &named,
            Some("AA:BB:CC:DD:EE:FF"),
            Some("something-else"),
            &[service_uuid]
        ));

        let addressed = LoopbackTarget::addressed("AA:BB:CC:DD:EE:FF");
        assert!(target_matches_properties(
            &addressed,
            Some("aa:bb:cc:dd:ee:ff"),
            Some("something-else"),
            &[]
        ));
        assert!(!target_matches_properties(
            &LoopbackTarget::addressed("AA:BB"),
            Some("CC:DD:EE:FF:00:11"),
            Some("vesc-loopback-test"),
            &[service_uuid]
        ));
        assert!(!target_matches_properties(
            &LoopbackTarget::addressed("AA:BB"),
            Some("CC:DD:EE:FF:00:11"),
            Some("vesc-loopback-service"),
            &[service_uuid]
        ));
        assert!(!target_matches_properties(
            &LoopbackTarget::named("PintV"),
            Some("AA:BB:CC:DD:EE:FF"),
            Some("vesc-loopback-service"),
            &[service_uuid]
        ));

        let named_and_addressed =
            LoopbackTarget::named_and_addressed("VESC BLE UART", "AA:BB:CC:DD:EE:FF");
        assert!(target_matches_properties(
            &named_and_addressed,
            Some("aa:bb:cc:dd:ee:ff"),
            Some("vesc ble uart"),
            &[]
        ));
        assert!(!target_matches_properties(
            &named_and_addressed,
            Some("AA:BB:CC:DD:EE:FF"),
            Some("another controller"),
            &[service_uuid]
        ));
        assert!(!target_matches_properties(
            &named_and_addressed,
            Some("00:11:22:33:44:55"),
            Some("VESC BLE UART"),
            &[service_uuid]
        ));

        let default_target = LoopbackTarget::default();
        assert!(target_matches_properties(
            &default_target,
            Some("AA:BB:CC:DD:EE:FF"),
            Some("something-else"),
            &[service_uuid]
        ));
        assert!(peripheral_matches_candidate(
            &default_target,
            Some(true),
            Some("AA:BB:CC:DD:EE:FF"),
            Some("something-else"),
            &[service_uuid],
        ));
        assert!(!peripheral_matches_candidate(
            &default_target,
            Some(false),
            Some("AA:BB:CC:DD:EE:FF"),
            Some("something-else"),
            &[service_uuid],
        ));
    }

    #[test]
    fn extracts_only_ble_candidates_advertising_vesc_uart_service() {
        let service = Uuid::from_u128(0x6e40_0001_b5a3_f393_e0a9_e50e_24dc_ca9e);
        let candidate = ble_candidate(
            "AA:BB".to_owned(),
            Some("VESC".to_owned()),
            Some(-48),
            &[service],
        );
        assert_eq!(
            candidate.as_ref().map(DiscoveredDevice::transport),
            Some(DiscoveryTransport::Ble)
        );
        assert_eq!(
            candidate.as_ref().and_then(DiscoveredDevice::rssi),
            Some(-48)
        );
        assert!(
            candidate
                .as_ref()
                .is_some_and(DiscoveredDevice::matched_vesc_identifier)
        );
        let json = candidate.expect("ble candidate").to_json();
        assert_eq!(json["transport"], "ble");
        assert_eq!(json["name"], "VESC");
        assert_eq!(json["address_or_path"], "AA:BB");
        assert_eq!(json["rssi"], -48);
        assert_eq!(json["matched_vesc_identifier"], true);
        assert!(ble_candidate("AA:BB".to_owned(), None, None, &[]).is_none());
    }
}
