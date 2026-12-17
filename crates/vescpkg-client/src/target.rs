//! Typed VESC BLE and USB serial target selection and optional CLI flags.

use uuid::Uuid;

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
}

impl LoopbackTarget {
    /// Creates a target from broad device and service name hints.
    #[must_use]
    pub fn new(device_name_hint: impl Into<String>, service_name_hint: impl Into<String>) -> Self {
        Self {
            route: LoopbackRoute::BleHints {
                device_name_hint: device_name_hint.into(),
                service_name_hint: service_name_hint.into(),
            },
        }
    }

    /// Creates a target that must match the given BLE device name.
    #[must_use]
    pub fn named(device_name: impl Into<String>) -> Self {
        Self {
            route: LoopbackRoute::BleName(device_name.into()),
        }
    }

    /// Creates a target that must match the given BLE address.
    #[must_use]
    pub fn addressed(address: impl Into<String>) -> Self {
        Self {
            route: LoopbackRoute::BleAddress(address.into()),
        }
    }

    /// Creates a target that must match both the BLE device name and address.
    #[must_use]
    pub fn named_and_addressed(name: impl Into<String>, address: impl Into<String>) -> Self {
        Self {
            route: LoopbackRoute::BleNameAndAddress {
                name: name.into(),
                address: address.into(),
            },
        }
    }

    /// Creates a target that opens the specified serial device path directly.
    #[must_use]
    pub fn serial_port(port: impl Into<String>) -> Self {
        Self {
            route: LoopbackRoute::SerialPort(port.into()),
        }
    }

    /// Creates a target that auto-detects an attached USB VESC serial port.
    #[must_use]
    pub const fn usb() -> Self {
        Self {
            route: LoopbackRoute::UsbAuto,
        }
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
        match &self.route {
            LoopbackRoute::SerialPort(port) => port.clone(),
            LoopbackRoute::UsbAuto => "USB VESC".to_owned(),
            LoopbackRoute::BleAddress(address)
            | LoopbackRoute::BleNameAndAddress { address, .. } => address.clone(),
            LoopbackRoute::BleName(name) => name.clone(),
            LoopbackRoute::BleHints { .. } => "VESC BLE UART".to_owned(),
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
}

impl DeviceTarget {
    /// Converts this typed route into a [`LoopbackTarget`] for opening a session.
    #[must_use]
    pub fn into_loopback_target(self) -> LoopbackTarget {
        match self {
            Self::Auto => LoopbackTarget::default(),
            Self::Usb => LoopbackTarget::usb(),
            Self::SerialPort(path) => LoopbackTarget::serial_port(path),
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
}

#[cfg(feature = "cli")]
impl DeviceArgs {
    /// Validates the parsed flags and converts them into a typed [`DeviceTarget`].
    ///
    /// When `--device-profile` is set, loads the default user [`crate::ProfileStore`] and resolves
    /// the named profile before returning a [`DeviceTarget`].
    ///
    /// # Errors
    ///
    /// Returns a human-readable error if mutually exclusive route flags are combined or if
    /// the requested profile cannot be loaded or resolved.
    pub fn try_into_target(self) -> Result<DeviceTarget, String> {
        if self.device_profile.is_some() {
            let store =
                crate::profile::ProfileStore::load_default().map_err(|error| error.to_string())?;
            return self.try_into_target_with_store(&store);
        }
        self.try_into_direct_target()
    }

    /// Validates the parsed flags and converts them into a typed [`DeviceTarget`],
    /// resolving `--device-profile` against the provided [`crate::ProfileStore`] without disk I/O.
    ///
    /// # Errors
    ///
    /// Returns a human-readable error if mutually exclusive route flags are combined or if
    /// `--device-profile` does not match a saved profile in `store`.
    pub fn try_into_target_with_store(
        self,
        store: &crate::profile::ProfileStore,
    ) -> Result<DeviceTarget, String> {
        match (
            self.device_profile,
            self.port,
            self.usb,
            self.device_name,
            self.address,
        ) {
            (Some(selector), None, false, None, None) => store
                .resolve_target(&selector)
                .map_err(|error| error.to_string()),
            (None, port, usb, device_name, address) => Self {
                device_profile: None,
                device_name,
                address,
                port,
                usb,
            }
            .try_into_direct_target(),
            _ => Err("device route flags cannot be combined".to_owned()),
        }
    }

    fn try_into_direct_target(self) -> Result<DeviceTarget, String> {
        match (self.port, self.usb, self.device_name, self.address) {
            (Some(port), false, None, None) => Ok(DeviceTarget::SerialPort(port)),
            (None, true, None, None) => Ok(DeviceTarget::Usb),
            (None, false, None, None) => Ok(DeviceTarget::Auto),
            (None, false, Some(name), Some(address)) => {
                Ok(DeviceTarget::Ble(BleSelector::NameAndAddress {
                    name,
                    address,
                }))
            }
            (None, false, Some(name), None) => Ok(DeviceTarget::Ble(BleSelector::Name(name))),
            (None, false, None, Some(address)) => {
                Ok(DeviceTarget::Ble(BleSelector::Address(address)))
            }
            _ => Err("device route flags cannot be combined".to_owned()),
        }
    }

    /// Validates the parsed flags and converts them directly into a [`LoopbackTarget`].
    ///
    /// # Errors
    ///
    /// Returns a human-readable error if mutually exclusive route flags are combined or if
    /// `--profile` cannot be resolved.
    pub fn try_into_loopback_target(self) -> Result<LoopbackTarget, String> {
        self.try_into_target()
            .map(DeviceTarget::into_loopback_target)
    }
}

#[cfg(test)]
mod tests {
    use super::{BleSelector, DeviceTarget, LoopbackTarget};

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
    #[test]
    fn device_args_parses_and_rejects_conflicting_flags() {
        use clap::Parser;

        #[derive(Debug, Parser)]
        struct TestCli {
            #[command(flatten)]
            device: super::DeviceArgs,
        }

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
