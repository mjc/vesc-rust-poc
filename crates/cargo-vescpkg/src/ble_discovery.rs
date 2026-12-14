use btleplug::api::{Central, Peripheral as _, ScanFilter};
use btleplug::platform::{Adapter, Peripheral, PeripheralId};
use std::time::Duration;
use tokio::time;
use uuid::Uuid;

use crate::loopback::LoopbackTarget;

const VESC_BLE_UART_SERVICE_UUID: Uuid = Uuid::from_u128(0x6e40_0001_b5a3_f393_e0a9_e50e_24dc_ca9e);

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
    pub(crate) fn new(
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
    /// Return the transport used by this candidate.
    #[must_use]
    pub const fn transport(&self) -> DiscoveryTransport {
        self.transport
    }
    /// Return the advertised BLE name, if available.
    #[must_use]
    pub fn name(&self) -> Option<&str> {
        self.name.as_deref()
    }
    /// Return the BLE address or USB serial device path.
    #[must_use]
    pub fn address_or_path(&self) -> &str {
        &self.address_or_path
    }
    /// Return the received signal strength in dBm when BLE reported it.
    #[must_use]
    pub const fn rssi(&self) -> Option<i16> {
        self.rssi
    }
    /// Return whether the candidate matched VESC's BLE UART identifier.
    #[must_use]
    pub const fn matched_vesc_identifier(&self) -> bool {
        self.matched_vesc_identifier
    }
    /// Deterministic JSON representation for CLI output.
    #[must_use]
    pub fn to_json(&self) -> serde_json::Value {
        serde_json::json!({"transport": match self.transport { DiscoveryTransport::Ble => "ble", DiscoveryTransport::UsbSerial => "usb-serial" }, "name": self.name, "address_or_path": self.address_or_path, "rssi": self.rssi, "matched_vesc_identifier": self.matched_vesc_identifier})
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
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
            #[allow(clippy::manual_let_else)]
            let properties = match peripheral.properties().await.ok().flatten() {
                Some(properties) => properties,
                None => continue,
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

fn peripheral_matches_candidate(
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

fn target_matches_properties(
    target: &LoopbackTarget,
    address: Option<&str>,
    local_name: Option<&str>,
    services: &[Uuid],
) -> bool {
    let address_matches = target
        .address()
        .zip(address)
        .is_some_and(|(expected, actual)| expected.eq_ignore_ascii_case(actual));
    let name_matches = local_name.is_some_and(|name| {
        name.eq_ignore_ascii_case(target.device_name_hint())
            || name.eq_ignore_ascii_case(target.service_name_hint())
    });
    let service_matches =
        !target.requires_explicit_match() && services.contains(&VESC_BLE_UART_SERVICE_UUID);

    if target.requires_name_and_address() {
        address_matches && name_matches
    } else {
        address_matches || name_matches || service_matches
    }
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
    use super::{target_matches_properties, vesc_tool_scan_filter};
    use crate::loopback::LoopbackTarget;
    use uuid::Uuid;

    #[test]
    fn target_matching_covers_scan_filter_and_selectors() {
        assert!(vesc_tool_scan_filter().services.is_empty());

        let service_uuid = Uuid::from_u128(0x6e40_0001_b5a3_f393_e0a9_e50e_24dc_ca9e);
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
        assert!(super::peripheral_matches_candidate(
            &default_target,
            Some(true),
            Some("AA:BB:CC:DD:EE:FF"),
            Some("something-else"),
            &[service_uuid],
        ));
        assert!(!super::peripheral_matches_candidate(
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
        let candidate = super::ble_candidate(
            "AA:BB".to_owned(),
            Some("VESC".to_owned()),
            Some(-48),
            &[service],
        );
        assert_eq!(
            candidate.as_ref().map(super::DiscoveredDevice::transport),
            Some(super::DiscoveryTransport::Ble)
        );
        assert_eq!(
            candidate.as_ref().and_then(super::DiscoveredDevice::rssi),
            Some(-48)
        );
        assert!(candidate.is_some_and(|device| device.matched_vesc_identifier()));
        assert!(super::ble_candidate("AA:BB".to_owned(), None, None, &[]).is_none());
    }
}
