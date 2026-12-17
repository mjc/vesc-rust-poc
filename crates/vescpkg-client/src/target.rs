//! Typed VESC BLE and USB serial targets, optional CAN forwarding, and CLI flags.

use uuid::Uuid;
use vesc_protocol::can::{CanNodeId, CanRoute};

use crate::discovery::VESC_BLE_UART_SERVICE_UUID;

#[derive(Debug, Clone, PartialEq, Eq)]
enum LoopbackRoute {
    BleHints {
        device_name_hint: String,
        service_name_hint: String,
    },
    BleName(String),
    BleAddress(String),
    BleNameAndAddress {
        name: String,
        address: String,
    },
    SerialPort(String),
    UsbAuto,
}

/// Target selection for VESC BLE and USB serial transports.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LoopbackTarget {
    route: LoopbackRoute,
    can_route: CanRoute,
}

impl LoopbackTarget {
    const fn local(route: LoopbackRoute) -> Self {
        Self {
            route,
            can_route: CanRoute::Local,
        }
    }

    /// Forwards commands through this bridge to `node`.
    #[must_use]
    pub const fn with_can_node(self, node: CanNodeId) -> Self {
        self.with_can_route(CanRoute::Forwarded(node))
    }

    /// Selects the command destination while keeping the same transport.
    #[must_use]
    pub const fn with_can_route(mut self, route: CanRoute) -> Self {
        self.can_route = route;
        self
    }

    /// Returns the destination for commands sent through this bridge.
    #[must_use]
    pub const fn can_route(&self) -> CanRoute {
        self.can_route
    }

    /// Creates a target from broad device and service name hints.
    #[must_use]
    pub fn new(device_name_hint: impl Into<String>, service_name_hint: impl Into<String>) -> Self {
        Self::local(LoopbackRoute::BleHints {
            device_name_hint: device_name_hint.into(),
            service_name_hint: service_name_hint.into(),
        })
    }

    /// Creates a target that must match the given BLE device name.
    #[must_use]
    pub fn named(device_name: impl Into<String>) -> Self {
        Self::local(LoopbackRoute::BleName(device_name.into()))
    }

    /// Creates a target that must match the given BLE address.
    #[must_use]
    pub fn addressed(address: impl Into<String>) -> Self {
        Self::local(LoopbackRoute::BleAddress(address.into()))
    }

    /// Creates a target that must match both the BLE device name and address.
    #[must_use]
    pub fn named_and_addressed(name: impl Into<String>, address: impl Into<String>) -> Self {
        Self::local(LoopbackRoute::BleNameAndAddress {
            name: name.into(),
            address: address.into(),
        })
    }

    /// Creates a target that opens the specified serial device path directly.
    #[must_use]
    pub fn serial_port(port: impl Into<String>) -> Self {
        Self::local(LoopbackRoute::SerialPort(port.into()))
    }

    /// Creates a target that auto-detects an attached USB VESC serial port.
    #[must_use]
    pub const fn usb() -> Self {
        Self::local(LoopbackRoute::UsbAuto)
    }

    /// Returns the preferred BLE device-name match hint, if one applies to this route.
    #[must_use]
    pub fn device_name_hint(&self) -> &str {
        match &self.route {
            LoopbackRoute::BleHints {
                device_name_hint, ..
            } => device_name_hint,
            LoopbackRoute::BleName(name) | LoopbackRoute::BleNameAndAddress { name, .. } => name,
            LoopbackRoute::BleAddress(_)
            | LoopbackRoute::SerialPort(_)
            | LoopbackRoute::UsbAuto => "",
        }
    }

    /// Returns the preferred BLE service-name match hint, if one applies to this route.
    #[must_use]
    pub fn service_name_hint(&self) -> &str {
        match &self.route {
            LoopbackRoute::BleHints {
                service_name_hint, ..
            } => service_name_hint,
            LoopbackRoute::BleName(_)
            | LoopbackRoute::BleAddress(_)
            | LoopbackRoute::BleNameAndAddress { .. }
            | LoopbackRoute::SerialPort(_)
            | LoopbackRoute::UsbAuto => "",
        }
    }

    /// Returns the explicit BLE device name filter, if one was provided.
    #[must_use]
    pub fn ble_name(&self) -> Option<&str> {
        match &self.route {
            LoopbackRoute::BleName(name) | LoopbackRoute::BleNameAndAddress { name, .. } => {
                Some(name)
            }
            LoopbackRoute::BleHints { .. }
            | LoopbackRoute::BleAddress(_)
            | LoopbackRoute::SerialPort(_)
            | LoopbackRoute::UsbAuto => None,
        }
    }

    /// Returns the explicit BLE address filter, if one was provided.
    #[must_use]
    pub fn address(&self) -> Option<&str> {
        match &self.route {
            LoopbackRoute::BleAddress(address)
            | LoopbackRoute::BleNameAndAddress { address, .. } => Some(address),
            LoopbackRoute::BleHints { .. }
            | LoopbackRoute::BleName(_)
            | LoopbackRoute::SerialPort(_)
            | LoopbackRoute::UsbAuto => None,
        }
    }

    /// Returns whether the selected BLE device must match both name and address.
    #[must_use]
    pub const fn requires_name_and_address(&self) -> bool {
        match self.route {
            LoopbackRoute::BleNameAndAddress { .. } => true,
            LoopbackRoute::BleHints { .. }
            | LoopbackRoute::BleName(_)
            | LoopbackRoute::BleAddress(_)
            | LoopbackRoute::SerialPort(_)
            | LoopbackRoute::UsbAuto => false,
        }
    }

    /// Returns whether discovery must match the provided name or address exactly.
    #[must_use]
    pub const fn requires_explicit_match(&self) -> bool {
        match self.route {
            LoopbackRoute::BleName(_)
            | LoopbackRoute::BleAddress(_)
            | LoopbackRoute::BleNameAndAddress { .. } => true,
            LoopbackRoute::BleHints { .. }
            | LoopbackRoute::SerialPort(_)
            | LoopbackRoute::UsbAuto => false,
        }
    }

    /// Returns the explicit serial device path, if one was provided.
    #[must_use]
    pub fn serial_port_path(&self) -> Option<&str> {
        match &self.route {
            LoopbackRoute::SerialPort(port) => Some(port),
            LoopbackRoute::BleHints { .. }
            | LoopbackRoute::BleName(_)
            | LoopbackRoute::BleAddress(_)
            | LoopbackRoute::BleNameAndAddress { .. }
            | LoopbackRoute::UsbAuto => None,
        }
    }

    /// Returns whether USB serial auto-detection was requested.
    #[must_use]
    pub const fn is_usb_auto(&self) -> bool {
        match self.route {
            LoopbackRoute::UsbAuto => true,
            LoopbackRoute::BleHints { .. }
            | LoopbackRoute::BleName(_)
            | LoopbackRoute::BleAddress(_)
            | LoopbackRoute::BleNameAndAddress { .. }
            | LoopbackRoute::SerialPort(_) => false,
        }
    }

    /// Returns whether this target uses USB/serial instead of BLE.
    #[must_use]
    pub const fn is_serial(&self) -> bool {
        match self.route {
            LoopbackRoute::SerialPort(_) | LoopbackRoute::UsbAuto => true,
            LoopbackRoute::BleHints { .. }
            | LoopbackRoute::BleName(_)
            | LoopbackRoute::BleAddress(_)
            | LoopbackRoute::BleNameAndAddress { .. } => false,
        }
    }

    /// Returns a human-readable label describing the target route.
    #[must_use]
    pub fn progress_label(&self) -> String {
        let bridge = match &self.route {
            LoopbackRoute::SerialPort(port) => port.clone(),
            LoopbackRoute::UsbAuto => "USB VESC".to_owned(),
            LoopbackRoute::BleAddress(address)
            | LoopbackRoute::BleNameAndAddress { address, .. } => address.clone(),
            LoopbackRoute::BleName(name) => name.clone(),
            LoopbackRoute::BleHints { .. } => "VESC BLE UART".to_owned(),
        };
        match self.can_route {
            CanRoute::Local => bridge,
            CanRoute::Forwarded(node) => format!("{bridge} → CAN {node}"),
        }
    }

    pub(crate) fn matches_ble_properties(
        &self,
        address: Option<&str>,
        local_name: Option<&str>,
        services: &[Uuid],
    ) -> bool {
        match &self.route {
            LoopbackRoute::BleHints {
                device_name_hint,
                service_name_hint,
            } => {
                let name_matches = local_name.is_some_and(|name| {
                    (!device_name_hint.is_empty() && name.eq_ignore_ascii_case(device_name_hint))
                        || (!service_name_hint.is_empty()
                            && name.eq_ignore_ascii_case(service_name_hint))
                });
                let service_matches = services.contains(&VESC_BLE_UART_SERVICE_UUID);
                name_matches || service_matches
            }
            LoopbackRoute::BleName(expected_name) => {
                local_name.is_some_and(|name| name.eq_ignore_ascii_case(expected_name))
            }
            LoopbackRoute::BleAddress(expected_address) => {
                address.is_some_and(|actual| actual.eq_ignore_ascii_case(expected_address))
            }
            LoopbackRoute::BleNameAndAddress {
                name: expected_name,
                address: expected_address,
            } => {
                local_name.is_some_and(|name| name.eq_ignore_ascii_case(expected_name))
                    && address.is_some_and(|actual| actual.eq_ignore_ascii_case(expected_address))
            }
            LoopbackRoute::SerialPort(_) | LoopbackRoute::UsbAuto => false,
        }
    }
}

impl Default for LoopbackTarget {
    fn default() -> Self {
        Self::new("vesc-loopback-test", "vesc-loopback-service")
    }
}

/// A BLE peripheral selector parsed from CLI or API target options.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BleSelector {
    /// Match the advertised BLE device name.
    Name(String),
    /// Match the advertised BLE device address.
    Address(String),
    /// Match both advertised BLE device name and address.
    NameAndAddress {
        /// Expected advertised BLE device name.
        name: String,
        /// Expected BLE device address.
        address: String,
    },
}

/// A device route selected once from shared CLI flags or caller configuration.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum DeviceTarget {
    /// Scan for any VESC BLE UART peripheral.
    #[default]
    Auto,
    /// Auto-detect an attached USB VESC serial port.
    Usb,
    /// Open the specified serial port path.
    SerialPort(String),
    /// Connect to a BLE peripheral matching the selector.
    Ble(BleSelector),
    /// Forward through one directly connected controller. Use [`Self::with_can_node`]
    /// to validate the bridge when building a target.
    Can {
        /// Physical connection to the bridge.
        bridge: Box<DeviceTarget>,
        /// Unicast destination on the bridge's CAN bus.
        node: CanNodeId,
    },
}

impl DeviceTarget {
    /// Selects a CAN node behind this physical bridge.
    ///
    /// # Errors
    ///
    /// Returns an error if this target already forwards to a CAN node.
    pub fn with_can_node(self, node: CanNodeId) -> Result<Self, String> {
        if let Self::Can { .. } = self {
            return Err("cannot forward through another CAN node".to_owned());
        }
        Ok(Self::Can {
            bridge: Box::new(self),
            node,
        })
    }

    /// Returns the command destination for this target.
    #[must_use]
    pub const fn can_route(&self) -> CanRoute {
        match self {
            Self::Can { node, .. } => CanRoute::Forwarded(*node),
            Self::Auto | Self::Usb | Self::SerialPort(_) | Self::Ble(_) => CanRoute::Local,
        }
    }

    /// Returns the physical target used to open the transport.
    #[must_use]
    pub fn bridge_target(&self) -> &Self {
        match self {
            Self::Can { bridge, .. } => bridge,
            Self::Auto | Self::Usb | Self::SerialPort(_) | Self::Ble(_) => self,
        }
    }

    /// Converts this typed route into a [`LoopbackTarget`] for opening a session.
    #[must_use]
    pub fn into_loopback_target(self) -> LoopbackTarget {
        match self {
            Self::Auto => LoopbackTarget::default(),
            Self::Usb => LoopbackTarget::usb(),
            Self::SerialPort(path) => LoopbackTarget::serial_port(path),
            Self::Can { bridge, node } => bridge.into_loopback_target().with_can_node(node),
            Self::Ble(selector) => match selector {
                BleSelector::Name(name) => LoopbackTarget::named(name),
                BleSelector::Address(address) => LoopbackTarget::addressed(address),
                BleSelector::NameAndAddress { name, address } => {
                    LoopbackTarget::named_and_addressed(name, address)
                }
            },
        }
    }
}

impl From<DeviceTarget> for LoopbackTarget {
    fn from(target: DeviceTarget) -> Self {
        target.into_loopback_target()
    }
}

impl From<&DeviceTarget> for LoopbackTarget {
    fn from(target: &DeviceTarget) -> Self {
        target.clone().into_loopback_target()
    }
}

impl From<&LoopbackTarget> for LoopbackTarget {
    fn from(target: &LoopbackTarget) -> Self {
        target.clone()
    }
}

/// Shared CLI flags for selecting a VESC BLE or USB serial device, or a saved profile.
#[cfg(feature = "cli")]
#[derive(Debug, Clone, Default, PartialEq, Eq, clap::Args)]
pub struct DeviceArgs {
    /// Saved device profile name or stable UUID from the user profile store.
    #[arg(
        long = "device-profile",
        value_name = "NAME_OR_ID",
        conflicts_with_all = ["device_name", "address", "port", "usb"]
    )]
    pub device_profile: Option<String>,
    /// BLE device name to match during scan.
    #[arg(long = "device", conflicts_with_all = ["device_profile", "port", "usb"])]
    pub device_name: Option<String>,
    /// BLE device address to match during scan.
    #[arg(long, conflicts_with_all = ["device_profile", "port", "usb"])]
    pub address: Option<String>,
    /// Serial device path to open directly instead of BLE.
    #[arg(long, value_name = "PATH", conflicts_with_all = ["device_profile", "device_name", "address", "usb"])]
    pub port: Option<String>,
    /// Auto-detect an attached USB VESC serial port.
    #[arg(long, conflicts_with_all = ["device_profile", "device_name", "address", "port"])]
    pub usb: bool,
    /// Forward commands to CAN node ID 0 through 254 via the selected bridge.
    #[arg(long = "can-id", value_name = "ID")]
    pub can_id: Option<CanNodeId>,
}

#[cfg(feature = "cli")]
impl DeviceArgs {
    /// Returns the node explicitly requested with `--can-id`.
    #[must_use]
    pub const fn can_id(&self) -> Option<CanNodeId> {
        self.can_id
    }

    /// Validates the parsed flags and converts them into a typed [`DeviceTarget`].
    ///
    /// When `--device-profile` is set, loads the default user [`crate::ProfileStore`] and resolves
    /// the named profile before returning a [`DeviceTarget`].
    ///
    /// # Errors
    ///
    /// Returns a human-readable error if mutually exclusive route flags are combined or if
    /// the requested profile cannot be loaded, resolved, or used as a physical bridge.
    pub fn try_into_target(self) -> Result<DeviceTarget, String> {
        self.resolve_target(|selector| {
            crate::profile::ProfileStore::load_default()
                .and_then(|store| store.resolve_target(selector))
                .map_err(|error| error.to_string())
        })
    }

    /// Validates the parsed flags and converts them into a typed [`DeviceTarget`],
    /// resolving `--device-profile` against the provided [`crate::ProfileStore`] without disk I/O.
    ///
    /// # Errors
    ///
    /// Returns a human-readable error if mutually exclusive route flags are combined or if
    /// `--device-profile` is missing from `store` or already specifies a CAN node
    /// when `--can-id` is supplied.
    pub fn try_into_target_with_store(
        self,
        store: &crate::profile::ProfileStore,
    ) -> Result<DeviceTarget, String> {
        self.resolve_target(|selector| {
            store
                .resolve_target(selector)
                .map_err(|error| error.to_string())
        })
    }

    fn resolve_target(
        self,
        resolve_profile: impl FnOnce(&str) -> Result<DeviceTarget, String>,
    ) -> Result<DeviceTarget, String> {
        let bridge = match (
            self.device_profile,
            self.port,
            self.usb,
            self.device_name,
            self.address,
        ) {
            (Some(selector), None, false, None, None) => resolve_profile(&selector)?,
            (None, Some(port), false, None, None) => DeviceTarget::SerialPort(port),
            (None, None, true, None, None) => DeviceTarget::Usb,
            (None, None, false, None, None) => DeviceTarget::Auto,
            (None, None, false, Some(name), Some(address)) => {
                DeviceTarget::Ble(BleSelector::NameAndAddress { name, address })
            }
            (None, None, false, Some(name), None) => DeviceTarget::Ble(BleSelector::Name(name)),
            (None, None, false, None, Some(address)) => {
                DeviceTarget::Ble(BleSelector::Address(address))
            }
            _ => return Err("device route flags cannot be combined".to_owned()),
        };
        match self.can_id {
            Some(node) => bridge.with_can_node(node),
            None => Ok(bridge),
        }
    }

    /// Validates the parsed flags and converts them directly into a [`LoopbackTarget`].
    ///
    /// # Errors
    ///
    /// Returns a human-readable error if mutually exclusive route flags are combined or if
    /// `--device-profile` cannot be resolved for the requested destination.
    pub fn try_into_loopback_target(self) -> Result<LoopbackTarget, String> {
        self.try_into_target()
            .map(DeviceTarget::into_loopback_target)
    }
}

#[cfg(test)]
mod tests {
    use vesc_protocol::can::{CanNodeId, CanRoute};

    use super::{BleSelector, DeviceTarget, LoopbackTarget};

    #[test]
    fn can_target_preserves_bridge_and_rejects_a_second_hop() {
        let bridge = DeviceTarget::SerialPort("/dev/ttyACM0".to_owned());
        assert_eq!(bridge.can_route(), CanRoute::Local);
        assert_eq!(bridge.bridge_target(), &bridge);
        let target = bridge
            .clone()
            .with_can_node(CanNodeId::MAX)
            .expect("first hop");
        assert_eq!(target.bridge_target(), &bridge);
        assert_eq!(target.can_route(), CanRoute::Forwarded(CanNodeId::MAX));
        assert!(target.clone().with_can_node(CanNodeId::MIN).is_err());
        let loopback = target.into_loopback_target();
        assert_eq!(loopback.can_route(), CanRoute::Forwarded(CanNodeId::MAX));
        assert_eq!(
            loopback.with_can_route(CanRoute::Local),
            bridge.into_loopback_target()
        );
    }

    #[test]
    fn device_target_maps_all_routes_to_loopback_target() {
        assert_eq!(
            DeviceTarget::Auto.into_loopback_target(),
            LoopbackTarget::default()
        );
        assert_eq!(
            DeviceTarget::Usb.into_loopback_target(),
            LoopbackTarget::usb()
        );
        assert_eq!(
            DeviceTarget::SerialPort("/dev/cu.usbmodem303".to_owned()).into_loopback_target(),
            LoopbackTarget::serial_port("/dev/cu.usbmodem303")
        );
        assert_eq!(
            DeviceTarget::Ble(BleSelector::Name("PintV".to_owned())).into_loopback_target(),
            LoopbackTarget::named("PintV")
        );
        assert_eq!(
            DeviceTarget::Ble(BleSelector::Address("AA:BB".to_owned())).into_loopback_target(),
            LoopbackTarget::addressed("AA:BB")
        );
        assert_eq!(
            DeviceTarget::Ble(BleSelector::NameAndAddress {
                name: "VESC BLE UART".to_owned(),
                address: "AA:BB".to_owned(),
            })
            .into_loopback_target(),
            LoopbackTarget::named_and_addressed("VESC BLE UART", "AA:BB")
        );
    }

    #[test]
    fn session_opening_accepts_typed_target_and_reports_selected_serial_route() {
        let target = DeviceTarget::SerialPort("/vescpkg-client-missing-test-device".to_owned());
        let mut stages = Vec::new();
        let error = crate::session::open_vesc_session_with_status(&target, None, &mut |stage| {
            stages.push(stage.to_owned());
        })
        .expect_err("missing serial path should fail during connect");

        assert_eq!(error.step(), crate::VescClientFailure::Connect);
        assert_eq!(
            stages,
            ["Opening serial port (/vescpkg-client-missing-test-device)"]
        );
    }

    #[test]
    fn progress_labels_match_route_variants() {
        assert_eq!(LoopbackTarget::default().progress_label(), "VESC BLE UART");
        assert_eq!(
            LoopbackTarget::named("VESC BLE UART").progress_label(),
            "VESC BLE UART"
        );
        assert_eq!(LoopbackTarget::addressed("AA:BB").progress_label(), "AA:BB");
        assert_eq!(LoopbackTarget::usb().progress_label(), "USB VESC");
        assert_eq!(
            LoopbackTarget::serial_port("/dev/cu.usbmodem303").progress_label(),
            "/dev/cu.usbmodem303"
        );
    }

    #[cfg(feature = "cli")]
    #[derive(Debug, clap::Parser)]
    struct TestCli {
        #[command(flatten)]
        device: super::DeviceArgs,
    }

    #[cfg(feature = "cli")]
    #[test]
    fn can_id_accepts_unicast_ids_with_each_bridge_selector() {
        use clap::Parser;

        for (flags, bridge) in [
            (&[][..], DeviceTarget::Auto),
            (&["--usb"][..], DeviceTarget::Usb),
            (
                &["--port", "/dev/tty0"][..],
                DeviceTarget::SerialPort("/dev/tty0".into()),
            ),
            (
                &["--device", "Board"][..],
                DeviceTarget::Ble(BleSelector::Name("Board".into())),
            ),
            (
                &["--address", "AA:BB"][..],
                DeviceTarget::Ble(BleSelector::Address("AA:BB".into())),
            ),
        ] {
            for (id, node) in [("0", CanNodeId::MIN), ("254", CanNodeId::MAX)] {
                let args = TestCli::try_parse_from(
                    ["app", "--can-id", id]
                        .into_iter()
                        .chain(flags.iter().copied()),
                )
                .expect("unicast CAN id")
                .device;
                assert_eq!(args.can_id(), Some(node));
                let target = args.try_into_target().expect("valid bridge");
                assert_eq!(target.bridge_target(), &bridge);
                assert_eq!(
                    target.into_loopback_target().can_route(),
                    CanRoute::Forwarded(node)
                );
            }
        }
        for id in ["255", "256", "-1", "1.5", "abc"] {
            assert!(TestCli::try_parse_from(["app", "--can-id", id]).is_err());
        }
    }

    #[cfg(feature = "cli")]
    #[test]
    fn device_args_parses_and_rejects_conflicting_flags() {
        use clap::Parser;

        let auto = TestCli::try_parse_from(["app"]).expect("default auto");
        assert_eq!(auto.device.try_into_target(), Ok(DeviceTarget::Auto));

        let usb = TestCli::try_parse_from(["app", "--usb"]).expect("--usb");
        assert_eq!(usb.device.try_into_target(), Ok(DeviceTarget::Usb));

        let port = TestCli::try_parse_from(["app", "--port", "/dev/ttyACM0"]).expect("--port");
        assert_eq!(
            port.device.try_into_target(),
            Ok(DeviceTarget::SerialPort("/dev/ttyACM0".to_owned()))
        );

        let ble = TestCli::try_parse_from([
            "app",
            "--device",
            "VESC BLE UART",
            "--address",
            "AA:BB:CC:DD:EE:FF",
        ])
        .expect("ble name and address");
        assert_eq!(
            ble.device.try_into_target(),
            Ok(DeviceTarget::Ble(BleSelector::NameAndAddress {
                name: "VESC BLE UART".to_owned(),
                address: "AA:BB:CC:DD:EE:FF".to_owned(),
            }))
        );

        assert!(TestCli::try_parse_from(["app", "--usb", "--port", "/dev/ttyACM0"]).is_err());
        assert!(TestCli::try_parse_from(["app", "--usb", "--device", "VESC"]).is_err());
        assert!(
            TestCli::try_parse_from(["app", "--port", "/dev/ttyACM0", "--address", "AA"]).is_err()
        );
    }
}
