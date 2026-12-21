//! User-owned persistence and resolution for saved VESC device profiles.
//!
//! Profiles carry a stable opaque [`ProfileId`] across renames, a validated
//! [`ProfileName`], an explicit [`ProfileRoute`] (never wildcard [`DeviceTarget::Auto`]),
//! and optional controller identity metadata. Resolution converts a saved profile
//! into a [`DeviceTarget`] before session opening and reports stale or ambiguous
//! routes explicitly.

use std::collections::HashSet;
use std::env;
use std::fmt;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use serde_json::{Map, Value};
use uuid::Uuid;
use vesc_protocol::can::{CanNodeId, CanRoute};

use crate::discovery::{DiscoveredDevice, DiscoveryTransport};
use crate::target::{BleSelector, DeviceTarget};

/// Current on-disk JSON schema version for [`ProfileStore`].
pub const PROFILE_SCHEMA_VERSION: u32 = 1;

/// Environment variable overriding the default profile store file path.
pub const PROFILES_PATH_ENV: &str = "VESCPKG_PROFILES_PATH";

/// Maximum length in ASCII bytes for a [`ProfileName`].
pub const MAX_PROFILE_NAME_LEN: usize = 64;

static ID_COUNTER: AtomicU64 = AtomicU64::new(1);

/// Stable opaque identity for a saved device profile, preserved across renames.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ProfileId(Uuid);

impl ProfileId {
    /// Generates a new unique version-4 formatted profile identity without external RNG crates.
    #[must_use]
    pub fn generate() -> Self {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0_u128, |d| d.as_nanos());
        let nanos_bytes = nanos.to_le_bytes();
        let nanos_lo = u64::from_le_bytes([
            nanos_bytes[0],
            nanos_bytes[1],
            nanos_bytes[2],
            nanos_bytes[3],
            nanos_bytes[4],
            nanos_bytes[5],
            nanos_bytes[6],
            nanos_bytes[7],
        ]);
        let nanos_hi = u64::from_le_bytes([
            nanos_bytes[8],
            nanos_bytes[9],
            nanos_bytes[10],
            nanos_bytes[11],
            nanos_bytes[12],
            nanos_bytes[13],
            nanos_bytes[14],
            nanos_bytes[15],
        ]);
        let pid = u64::from(std::process::id());
        let seq = ID_COUNTER.fetch_add(1, Ordering::Relaxed);
        let lo_seed = nanos_lo ^ pid.rotate_left(17) ^ seq.wrapping_mul(0x9e37_79b9_7f4a_7c15);
        let hi_seed = nanos_hi ^ pid.wrapping_mul(0xbf58_476d_1ce4_e5b9) ^ seq.rotate_left(31);
        let a = splitmix64(lo_seed);
        let b = splitmix64(hi_seed ^ a.rotate_left(23));
        let mut bytes = [0_u8; 16];
        bytes[..8].copy_from_slice(&a.to_be_bytes());
        bytes[8..].copy_from_slice(&b.to_be_bytes());
        // RFC 4122 version 4, variant 1.
        bytes[6] = (bytes[6] & 0x0f) | 0x40;
        bytes[8] = (bytes[8] & 0x3f) | 0x80;
        Self(Uuid::from_bytes(bytes))
    }

    /// Parses a hyphenated or simple UUID string into a [`ProfileId`].
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::InvalidId`] if `input` is not a valid UUID.
    pub fn parse(input: &str) -> Result<Self, ProfileError> {
        let trimmed = input.trim();
        let uuid = Uuid::parse_str(trimmed).map_err(|_| ProfileError::InvalidId {
            value: input.to_owned(),
        })?;
        Ok(Self(uuid))
    }

    /// Wraps an existing [`Uuid`] as a [`ProfileId`].
    #[must_use]
    pub const fn from_uuid(uuid: Uuid) -> Self {
        Self(uuid)
    }

    /// Returns the underlying [`Uuid`].
    #[must_use]
    pub const fn as_uuid(self) -> Uuid {
        self.0
    }
}

impl fmt::Display for ProfileId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0.hyphenated())
    }
}

const fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9e37_79b9_7f4a_7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

/// Validated user-facing profile name (`1..=64` ASCII `[A-Za-z0-9._-]`, starting with alphanumeric).
///
/// Uniqueness and lookup are ASCII case-insensitive while preserving the user's spelling.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProfileName(String);

impl ProfileName {
    /// Validates and constructs a [`ProfileName`].
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::InvalidName`] if empty, longer than 64 bytes,
    /// starting with a non-alphanumeric character, or containing disallowed characters.
    pub fn parse(input: &str) -> Result<Self, ProfileError> {
        if input.is_empty() || input.len() > MAX_PROFILE_NAME_LEN {
            return Err(ProfileError::InvalidName {
                value: input.to_owned(),
                reason: format!("must be 1..={MAX_PROFILE_NAME_LEN} ASCII characters"),
            });
        }
        let mut bytes = input.bytes();
        let Some(first) = bytes.next() else {
            return Err(ProfileError::InvalidName {
                value: input.to_owned(),
                reason: "must not be empty".to_owned(),
            });
        };
        if !first.is_ascii_alphanumeric() {
            return Err(ProfileError::InvalidName {
                value: input.to_owned(),
                reason: "must start with an ASCII letter or digit".to_owned(),
            });
        }
        if !bytes.all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_' || b == b'.') {
            return Err(ProfileError::InvalidName {
                value: input.to_owned(),
                reason: "may contain only ASCII letters, digits, '-', '_', or '.'".to_owned(),
            });
        }
        if ProfileId::parse(input).is_ok() {
            return Err(ProfileError::InvalidName {
                value: input.to_owned(),
                reason: "must not be a UUID".to_owned(),
            });
        }
        Ok(Self(input.to_owned()))
    }

    /// Returns the display spelling of this profile name.
    #[must_use]
    pub fn as_str(&self) -> &str {
        &self.0
    }

    /// Returns the ASCII-lowercase lookup key used for case-insensitive matching.
    #[must_use]
    pub fn normalized(&self) -> String {
        self.0.to_ascii_lowercase()
    }
}

impl fmt::Display for ProfileName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

/// Validated explicit connection route persisted inside a [`DeviceProfile`].
///
/// Unlike [`DeviceTarget`], a saved profile never stores wildcard [`DeviceTarget::Auto`],
/// and constructors reject empty or whitespace-only selectors.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProfileRoute {
    bridge: ProfileRouteKind,
    can_route: CanRoute,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum ProfileRouteKind {
    Usb,
    SerialPort(String),
    Ble(BleSelector),
}

impl ProfileRoute {
    const fn local(bridge: ProfileRouteKind) -> Self {
        Self {
            bridge,
            can_route: CanRoute::Local,
        }
    }

    /// Selects a CAN node behind the saved bridge, replacing any previous node.
    #[must_use]
    pub const fn with_can_node(mut self, node: CanNodeId) -> Self {
        self.can_route = CanRoute::Forwarded(node);
        self
    }

    /// Returns the saved command destination.
    #[must_use]
    pub const fn can_route(&self) -> CanRoute {
        self.can_route
    }

    /// Returns the saved node ID, or `None` for the connected controller.
    #[must_use]
    pub const fn can_node(&self) -> Option<CanNodeId> {
        self.can_route.target_node()
    }

    /// Creates a route that auto-detects an attached USB VESC serial port.
    #[must_use]
    pub const fn usb() -> Self {
        Self::local(ProfileRouteKind::Usb)
    }

    /// Creates a validated serial port route.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::InvalidRoute`] if `path` is empty or whitespace-only.
    pub fn serial_port(path: impl AsRef<str>) -> Result<Self, ProfileError> {
        let trimmed = path.as_ref().trim();
        if trimmed.is_empty() {
            return Err(ProfileError::InvalidRoute(
                "serial port path must not be empty".to_owned(),
            ));
        }
        Ok(Self::local(ProfileRouteKind::SerialPort(
            trimmed.to_owned(),
        )))
    }

    /// Creates a validated BLE peripheral route.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::InvalidRoute`] if any BLE name or address field is empty or whitespace-only.
    pub fn ble(selector: BleSelector) -> Result<Self, ProfileError> {
        let validated = match selector {
            BleSelector::Name(name) => {
                let trimmed = name.trim();
                if trimmed.is_empty() {
                    return Err(ProfileError::InvalidRoute(
                        "BLE device name must not be empty".to_owned(),
                    ));
                }
                BleSelector::Name(trimmed.to_owned())
            }
            BleSelector::Address(address) => {
                let trimmed = address.trim();
                if trimmed.is_empty() {
                    return Err(ProfileError::InvalidRoute(
                        "BLE address must not be empty".to_owned(),
                    ));
                }
                BleSelector::Address(trimmed.to_owned())
            }
            BleSelector::NameAndAddress { name, address } => {
                let trimmed_name = name.trim();
                let trimmed_addr = address.trim();
                if trimmed_name.is_empty() || trimmed_addr.is_empty() {
                    return Err(ProfileError::InvalidRoute(
                        "BLE device name and address must not be empty".to_owned(),
                    ));
                }
                BleSelector::NameAndAddress {
                    name: trimmed_name.to_owned(),
                    address: trimmed_addr.to_owned(),
                }
            }
        };
        Ok(Self::local(ProfileRouteKind::Ble(validated)))
    }

    /// Converts a [`DeviceTarget`] into a validated [`ProfileRoute`].
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::InvalidRoute`] for a wildcard bridge, nested CAN routes,
    /// or an empty port path, BLE name, or BLE address.
    pub fn try_from_target(target: DeviceTarget) -> Result<Self, ProfileError> {
        match target {
            DeviceTarget::Can { bridge, node } => {
                Ok(Self::from_bridge(*bridge)?.with_can_node(node))
            }
            bridge => Self::from_bridge(bridge),
        }
    }

    fn from_bridge(target: DeviceTarget) -> Result<Self, ProfileError> {
        match target {
            DeviceTarget::Can { .. } => Err(ProfileError::InvalidRoute(
                "cannot forward through another CAN node".to_owned(),
            )),
            DeviceTarget::Auto => Err(ProfileError::InvalidRoute(
                "saved profile requires an explicit route (--device, --address, --port, or --usb)"
                    .to_owned(),
            )),
            DeviceTarget::Usb => Ok(Self::usb()),
            DeviceTarget::SerialPort(path) => Self::serial_port(path),
            DeviceTarget::Ble(selector) => Self::ble(selector),
        }
    }

    /// Converts this persisted route into the shared [`DeviceTarget`].
    #[must_use]
    pub fn to_device_target(&self) -> DeviceTarget {
        let bridge = match &self.bridge {
            ProfileRouteKind::Usb => DeviceTarget::Usb,
            ProfileRouteKind::SerialPort(path) => DeviceTarget::SerialPort(path.clone()),
            ProfileRouteKind::Ble(selector) => DeviceTarget::Ble(selector.clone()),
        };
        self.target_via(bridge)
    }

    fn target_via(&self, bridge: DeviceTarget) -> DeviceTarget {
        match self.can_route {
            CanRoute::Local => bridge,
            CanRoute::Forwarded(node) => DeviceTarget::Can {
                bridge: Box::new(bridge),
                node,
            },
        }
    }

    /// Returns a human-readable summary of this route.
    #[must_use]
    pub fn summary(&self) -> String {
        let bridge = match &self.bridge {
            ProfileRouteKind::Usb => "usb".to_owned(),
            ProfileRouteKind::SerialPort(path) => format!("serial:{path}"),
            ProfileRouteKind::Ble(BleSelector::Name(name)) => format!("ble:name={name}"),
            ProfileRouteKind::Ble(BleSelector::Address(address)) => {
                format!("ble:address={address}")
            }
            ProfileRouteKind::Ble(BleSelector::NameAndAddress { name, address }) => {
                format!("ble:name={name},address={address}")
            }
        };
        match self.can_route {
            CanRoute::Local => bridge,
            CanRoute::Forwarded(node) => format!("{bridge},can_id={node}"),
        }
    }

    fn to_json(&self) -> Value {
        let mut route = match &self.bridge {
            ProfileRouteKind::Usb => serde_json::json!({ "kind": "usb" }),
            ProfileRouteKind::SerialPort(path) => serde_json::json!({
                "kind": "serial_port",
                "path": path,
            }),
            ProfileRouteKind::Ble(BleSelector::Name(name)) => serde_json::json!({
                "kind": "ble_name",
                "name": name,
            }),
            ProfileRouteKind::Ble(BleSelector::Address(address)) => serde_json::json!({
                "kind": "ble_address",
                "address": address,
            }),
            ProfileRouteKind::Ble(BleSelector::NameAndAddress { name, address }) => {
                serde_json::json!({
                    "kind": "ble_name_and_address",
                    "name": name,
                    "address": address,
                })
            }
        };
        if let Some(node) = self.can_node() {
            route["can_id"] = Value::from(node.as_u8());
        }
        route
    }

    fn from_json(value: &Value) -> Result<Self, ProfileError> {
        let obj = value
            .as_object()
            .ok_or_else(|| ProfileError::InvalidSchema("profile route must be an object".into()))?;
        let kind = required_str(obj, "kind")?;
        let route = match kind {
            "usb" => {
                reject_unknown_keys(obj, &["kind", "can_id"])?;
                Ok(Self::usb())
            }
            "serial_port" => {
                reject_unknown_keys(obj, &["kind", "path", "can_id"])?;
                let path = required_str(obj, "path")?;
                Self::serial_port(path)
            }
            "ble_name" => {
                reject_unknown_keys(obj, &["kind", "name", "can_id"])?;
                let name = required_str(obj, "name")?;
                Self::ble(BleSelector::Name(name.to_owned()))
            }
            "ble_address" => {
                reject_unknown_keys(obj, &["kind", "address", "can_id"])?;
                let address = required_str(obj, "address")?;
                Self::ble(BleSelector::Address(address.to_owned()))
            }
            "ble_name_and_address" => {
                reject_unknown_keys(obj, &["kind", "name", "address", "can_id"])?;
                let name = required_str(obj, "name")?;
                let address = required_str(obj, "address")?;
                Self::ble(BleSelector::NameAndAddress {
                    name: name.to_owned(),
                    address: address.to_owned(),
                })
            }
            other => Err(ProfileError::InvalidSchema(format!(
                "unknown profile route kind `{other}`"
            ))),
        }?;
        let Some(id) = obj.get("can_id") else {
            return Ok(route);
        };
        let node = id
            .as_u64()
            .and_then(|n| u8::try_from(n).ok())
            .and_then(|n| CanNodeId::try_new(n).ok())
            .ok_or_else(|| {
                ProfileError::InvalidRoute("`can_id` must be an integer from 0 to 254".into())
            })?;
        Ok(route.with_can_node(node))
    }
}

/// A saved user-owned VESC device profile.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeviceProfile {
    id: ProfileId,
    name: ProfileName,
    route: ProfileRoute,
    controller_uuid: Option<[u8; 12]>,
    hw_name: Option<String>,
}

impl DeviceProfile {
    /// Returns the stable opaque profile identity (preserved across renames).
    #[must_use]
    pub const fn id(&self) -> ProfileId {
        self.id
    }

    /// Returns the validated user-facing profile name.
    #[must_use]
    pub const fn name(&self) -> &ProfileName {
        &self.name
    }

    /// Returns the persisted explicit route.
    #[must_use]
    pub const fn route(&self) -> &ProfileRoute {
        &self.route
    }

    /// Returns the optional 12-byte VESC MCU UUID pinned to this profile.
    #[must_use]
    pub const fn controller_uuid(&self) -> Option<[u8; 12]> {
        self.controller_uuid
    }

    /// Returns the optional hardware model name recorded on this profile.
    #[must_use]
    pub fn hw_name(&self) -> Option<&str> {
        self.hw_name.as_deref()
    }

    /// Converts this profile's route into the shared [`DeviceTarget`].
    #[must_use]
    pub fn to_device_target(&self) -> DeviceTarget {
        self.route.to_device_target()
    }

    /// Encodes this profile into its deterministic JSON representation.
    #[must_use]
    pub fn to_json(&self) -> Value {
        let mut obj = Map::new();
        obj.insert("id".to_owned(), Value::String(self.id.to_string()));
        obj.insert(
            "name".to_owned(),
            Value::String(self.name.as_str().to_owned()),
        );
        obj.insert("route".to_owned(), self.route.to_json());
        if let Some(uuid) = self.controller_uuid {
            obj.insert(
                "controller_uuid".to_owned(),
                Value::String(format_controller_uuid(uuid)),
            );
        }
        if let Some(hw) = &self.hw_name {
            obj.insert("hw_name".to_owned(), Value::String(hw.clone()));
        }
        Value::Object(obj)
    }

    fn from_json(value: &Value) -> Result<Self, ProfileError> {
        let obj = value
            .as_object()
            .ok_or_else(|| ProfileError::InvalidSchema("profile entry must be an object".into()))?;
        reject_unknown_keys(obj, &["id", "name", "route", "controller_uuid", "hw_name"])?;
        let id = ProfileId::parse(required_str(obj, "id")?)?;
        let name = ProfileName::parse(required_str(obj, "name")?)?;
        let route_val = obj
            .get("route")
            .ok_or_else(|| ProfileError::InvalidSchema("profile missing `route`".into()))?;
        let route = ProfileRoute::from_json(route_val)?;
        let controller_uuid = match obj.get("controller_uuid") {
            None | Some(Value::Null) => None,
            Some(Value::String(hex)) => Some(parse_controller_uuid(hex)?),
            Some(_) => {
                return Err(ProfileError::InvalidSchema(
                    "`controller_uuid` must be a 24-character hex string".into(),
                ));
            }
        };
        let hw_name = match obj.get("hw_name") {
            None | Some(Value::Null) => None,
            Some(Value::String(s)) if !s.trim().is_empty() => Some(s.trim().to_owned()),
            Some(_) => {
                return Err(ProfileError::InvalidSchema(
                    "`hw_name` must be a non-empty string".into(),
                ));
            }
        };
        Ok(Self {
            id,
            name,
            route,
            controller_uuid,
            hw_name,
        })
    }
}

/// Errors produced when loading, mutating, or resolving saved VESC device profiles.
#[derive(Debug, Clone)]
pub enum ProfileError {
    /// Profile name violates length or character rules.
    InvalidName {
        /// The rejected raw input.
        value: String,
        /// Explanation of why the name was rejected.
        reason: String,
    },
    /// Profile ID is not a valid UUID string.
    InvalidId {
        /// The rejected raw input.
        value: String,
    },
    /// The profile has an invalid bridge selector or CAN destination.
    InvalidRoute(String),
    /// On-disk store JSON does not conform to the expected schema.
    InvalidSchema(String),
    /// On-disk store has a newer or unrecognized `schema_version`.
    UnsupportedSchemaVersion(u64),
    /// No profile matched the requested name or ID.
    NotFound {
        /// The selector that failed to match.
        selector: String,
    },
    /// Another profile already uses the same case-insensitive name.
    DuplicateName {
        /// Conflicting profile name.
        name: String,
    },
    /// Two profiles share the same stable ID or normalized name, or discovery matched multiple devices.
    AmbiguousProfile {
        /// Selector or profile name that was ambiguous.
        selector: String,
        /// Candidate matches or conflicting entries.
        candidates: Vec<String>,
    },
    /// The saved profile route no longer points to an available device or path.
    StaleProfile {
        /// Name of the stale profile.
        name: String,
        /// Diagnostic reason the route is stale.
        reason: String,
    },
    /// Reading or writing the profile store file failed.
    Io {
        /// Path where the I/O failure occurred.
        path: PathBuf,
        /// System error description.
        detail: String,
        /// Underlying OS I/O error when triggered by a filesystem operation.
        source: Option<Arc<std::io::Error>>,
    },
}

impl PartialEq for ProfileError {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (
                Self::InvalidName {
                    value: v1,
                    reason: r1,
                },
                Self::InvalidName {
                    value: v2,
                    reason: r2,
                },
            ) => v1 == v2 && r1 == r2,
            (Self::InvalidId { value: v1 }, Self::InvalidId { value: v2 }) => v1 == v2,
            (Self::InvalidRoute(a), Self::InvalidRoute(b))
            | (Self::InvalidSchema(a), Self::InvalidSchema(b))
            | (Self::NotFound { selector: a }, Self::NotFound { selector: b })
            | (Self::DuplicateName { name: a }, Self::DuplicateName { name: b }) => a == b,
            (Self::UnsupportedSchemaVersion(a), Self::UnsupportedSchemaVersion(b)) => a == b,
            (
                Self::AmbiguousProfile {
                    selector: s1,
                    candidates: c1,
                },
                Self::AmbiguousProfile {
                    selector: s2,
                    candidates: c2,
                },
            ) => s1 == s2 && c1 == c2,
            (
                Self::StaleProfile {
                    name: n1,
                    reason: r1,
                },
                Self::StaleProfile {
                    name: n2,
                    reason: r2,
                },
            ) => n1 == n2 && r1 == r2,
            (
                Self::Io {
                    path: p1,
                    detail: d1,
                    source: s1,
                },
                Self::Io {
                    path: p2,
                    detail: d2,
                    source: s2,
                },
            ) => {
                p1 == p2
                    && d1 == d2
                    && s1.as_ref().map(|e| e.kind()) == s2.as_ref().map(|e| e.kind())
            }
            _ => false,
        }
    }
}

impl Eq for ProfileError {}

impl fmt::Display for ProfileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidName { value, reason } => {
                write!(f, "invalid profile name `{value}`: {reason}")
            }
            Self::InvalidId { value } => write!(f, "invalid profile id `{value}`"),
            Self::InvalidRoute(reason) => write!(f, "invalid profile route: {reason}"),
            Self::InvalidSchema(detail) => write!(f, "invalid profile store schema: {detail}"),
            Self::UnsupportedSchemaVersion(ver) => write!(
                f,
                "unsupported profile store schema_version {ver} (supported: {PROFILE_SCHEMA_VERSION})"
            ),
            Self::NotFound { selector } => write!(f, "device profile `{selector}` not found"),
            Self::DuplicateName { name } => {
                write!(f, "device profile `{name}` already exists")
            }
            Self::AmbiguousProfile {
                selector,
                candidates,
            } => write!(
                f,
                "device profile `{selector}` is ambiguous ({} candidates: {})",
                candidates.len(),
                candidates.join(", ")
            ),
            Self::StaleProfile { name, reason } => {
                write!(f, "device profile `{name}` is stale: {reason}")
            }
            Self::Io { path, detail, .. } => {
                write!(f, "profile store I/O error at {}: {detail}", path.display())
            }
        }
    }
}

impl std::error::Error for ProfileError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io {
                source: Some(error),
                ..
            } => Some(error.as_ref()),
            _ => None,
        }
    }
}

/// User-owned persistent store of saved VESC device profiles.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProfileStore {
    path: PathBuf,
    default_profile: Option<ProfileId>,
    profiles: Vec<DeviceProfile>,
}

impl ProfileStore {
    /// Resolves the default user-owned profile store path without performing disk I/O.
    ///
    /// Order of precedence:
    /// 1. `VESCPKG_PROFILES_PATH` environment variable (when set and non-empty).
    /// 2. `$XDG_CONFIG_HOME/vescpkg/profiles.json` (when set and non-empty).
    /// 3. `%APPDATA%/vescpkg/profiles.json` on Windows, or `$HOME/.config/vescpkg/profiles.json`.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::Io`] if no home/config directory environment variable is set.
    pub fn default_path() -> Result<PathBuf, ProfileError> {
        if let Some(explicit) = non_empty_env(PROFILES_PATH_ENV) {
            return Ok(PathBuf::from(explicit));
        }
        if let Some(xdg) = non_empty_env("XDG_CONFIG_HOME") {
            return Ok(PathBuf::from(xdg).join("vescpkg").join("profiles.json"));
        }
        #[cfg(windows)]
        if let Some(appdata) = non_empty_env("APPDATA") {
            return Ok(PathBuf::from(appdata).join("vescpkg").join("profiles.json"));
        }
        if let Some(home) = non_empty_env("HOME").or_else(|| non_empty_env("USERPROFILE")) {
            return Ok(PathBuf::from(home)
                .join(".config")
                .join("vescpkg")
                .join("profiles.json"));
        }
        Err(ProfileError::Io {
            path: PathBuf::from("profiles.json"),
            detail: format!(
                "could not locate config directory; set {PROFILES_PATH_ENV}, XDG_CONFIG_HOME, or HOME"
            ),
            source: None,
        })
    }

    /// Creates an empty in-memory store bound to `path` without touching disk.
    #[must_use]
    pub fn empty(path: impl Into<PathBuf>) -> Self {
        Self {
            path: path.into(),
            default_profile: None,
            profiles: Vec::new(),
        }
    }

    /// Loads the profile store from the default user-owned location.
    ///
    /// Returns an empty store if the file does not exist yet.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError`] if the config path cannot be determined, cannot be read,
    /// or fails strict schema/uniqueness validation.
    pub fn load_default() -> Result<Self, ProfileError> {
        let path = Self::default_path()?;
        Self::load(path)
    }

    /// Loads the profile store from `path`.
    ///
    /// Returns an empty store bound to `path` if `path` does not exist yet.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError`] if reading fails or the JSON violates the v1 schema
    /// or contains duplicate IDs/names.
    pub fn load(path: impl Into<PathBuf>) -> Result<Self, ProfileError> {
        let path = path.into();
        let raw = match fs::read_to_string(&path) {
            Ok(raw) => raw,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
                return Ok(Self::empty(path));
            }
            Err(error) => {
                return Err(ProfileError::Io {
                    path,
                    detail: error.to_string(),
                    source: Some(Arc::new(error)),
                });
            }
        };
        Self::from_json_str(path, &raw)
    }

    /// Parses a profile store from a JSON string, validating schema version, keys, and uniqueness.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError`] on JSON syntax errors, unknown keys, unsupported schema version,
    /// invalid names/routes, or duplicate profile IDs/names.
    pub fn from_json_str(path: impl Into<PathBuf>, raw: &str) -> Result<Self, ProfileError> {
        let path = path.into();
        let value: Value = serde_json::from_str(raw)
            .map_err(|error| ProfileError::InvalidSchema(format!("malformed JSON: {error}")))?;
        let obj = value
            .as_object()
            .ok_or_else(|| ProfileError::InvalidSchema("store root must be an object".into()))?;
        reject_unknown_keys(obj, &["schema_version", "default_profile", "profiles"])?;
        let version = obj
            .get("schema_version")
            .and_then(Value::as_u64)
            .ok_or_else(|| {
                ProfileError::InvalidSchema("missing integer `schema_version`".into())
            })?;
        if version != u64::from(PROFILE_SCHEMA_VERSION) {
            return Err(ProfileError::UnsupportedSchemaVersion(version));
        }

        let entries = obj
            .get("profiles")
            .and_then(Value::as_array)
            .ok_or_else(|| ProfileError::InvalidSchema("missing array `profiles`".into()))?;
        let mut profiles = Vec::with_capacity(entries.len());
        let mut seen_ids = HashSet::new();
        let mut seen_names = HashSet::new();
        for entry in entries {
            let profile = DeviceProfile::from_json(entry)?;
            if !seen_ids.insert(profile.id) {
                return Err(ProfileError::AmbiguousProfile {
                    selector: profile.id.to_string(),
                    candidates: vec![profile.name.as_str().to_owned()],
                });
            }
            let key = profile.name.normalized();
            if !seen_names.insert(key) {
                return Err(ProfileError::AmbiguousProfile {
                    selector: profile.name.as_str().to_owned(),
                    candidates: vec![profile.id.to_string()],
                });
            }
            profiles.push(profile);
        }
        profiles.sort_by_key(|a| a.name.normalized());

        let default_profile = match obj.get("default_profile") {
            None | Some(Value::Null) => None,
            Some(Value::String(raw_default)) => {
                let id = ProfileId::parse(raw_default)?;
                if !profiles.iter().any(|p| p.id == id) {
                    return Err(ProfileError::InvalidSchema(format!(
                        "`default_profile` `{id}` does not match any saved profile"
                    )));
                }
                Some(id)
            }
            Some(_) => {
                return Err(ProfileError::InvalidSchema(
                    "`default_profile` must be a profile UUID string or null".into(),
                ));
            }
        };

        Ok(Self {
            path,
            default_profile,
            profiles,
        })
    }

    /// Returns the filesystem path associated with this store.
    #[must_use]
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Returns the optional default profile ID.
    #[must_use]
    pub const fn default_profile_id(&self) -> Option<ProfileId> {
        self.default_profile
    }

    /// Returns all saved profiles sorted deterministically by normalized name.
    #[must_use]
    pub fn list(&self) -> &[DeviceProfile] {
        &self.profiles
    }

    /// Adds a new saved profile with a freshly generated stable [`ProfileId`].
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::DuplicateName`] if another profile already uses `name`
    /// (case-insensitively).
    pub fn add(
        &mut self,
        name: ProfileName,
        route: ProfileRoute,
        controller_uuid: Option<[u8; 12]>,
        hw_name: Option<String>,
    ) -> Result<&DeviceProfile, ProfileError> {
        let key = name.normalized();
        if self.profiles.iter().any(|p| p.name.normalized() == key) {
            return Err(ProfileError::DuplicateName {
                name: name.as_str().to_owned(),
            });
        }
        let cleaned_hw = hw_name
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        let id = ProfileId::generate();
        self.profiles.push(DeviceProfile {
            id,
            name,
            route,
            controller_uuid,
            hw_name: cleaned_hw,
        });
        self.profiles.sort_by_key(|a| a.name.normalized());
        self.profiles
            .iter()
            .find(|p| p.id == id)
            .ok_or_else(|| ProfileError::NotFound {
                selector: id.to_string(),
            })
    }

    /// Looks up a single saved profile by case-insensitive name or exact [`ProfileId`] UUID.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::NotFound`] if no saved profile matches `selector`.
    pub fn get(&self, selector: &str) -> Result<&DeviceProfile, ProfileError> {
        let idx = self.find_index(selector)?;
        self.profiles
            .get(idx)
            .ok_or_else(|| ProfileError::NotFound {
                selector: selector.to_owned(),
            })
    }

    /// Renames an existing profile (selected by name or stable [`ProfileId`]) while
    /// preserving its [`ProfileId`] and default-profile assignment.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::NotFound`] if `selector` does not exist, or
    /// [`ProfileError::DuplicateName`] if another profile already uses `new_name`.
    pub fn rename(
        &mut self,
        selector: &str,
        new_name: ProfileName,
    ) -> Result<&DeviceProfile, ProfileError> {
        let idx = self.find_index(selector)?;
        let target_id =
            self.profiles
                .get(idx)
                .map(|p| p.id)
                .ok_or_else(|| ProfileError::NotFound {
                    selector: selector.to_owned(),
                })?;
        let new_key = new_name.normalized();
        if self
            .profiles
            .iter()
            .any(|p| p.id != target_id && p.name.normalized() == new_key)
        {
            return Err(ProfileError::DuplicateName {
                name: new_name.as_str().to_owned(),
            });
        }
        if let Some(entry) = self.profiles.get_mut(idx) {
            entry.name = new_name;
        }
        self.profiles.sort_by_key(|a| a.name.normalized());
        self.profiles
            .iter()
            .find(|p| p.id == target_id)
            .ok_or_else(|| ProfileError::NotFound {
                selector: target_id.to_string(),
            })
    }

    /// Removes a saved profile by name or stable [`ProfileId`].
    ///
    /// Clears `default_profile` if the removed profile was the default.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::NotFound`] if no saved profile matches `selector`.
    pub fn remove(&mut self, selector: &str) -> Result<DeviceProfile, ProfileError> {
        let idx = self.find_index(selector)?;
        let removed = self.profiles.remove(idx);
        if self.default_profile == Some(removed.id) {
            self.default_profile = None;
        }
        Ok(removed)
    }

    /// Marks an existing profile (by name or [`ProfileId`]) as the default, or clears it with `None`.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::NotFound`] if `Some(selector)` does not match a saved profile.
    pub fn set_default(&mut self, selector: Option<&str>) -> Result<(), ProfileError> {
        match selector {
            None => {
                self.default_profile = None;
                Ok(())
            }
            Some(sel) => {
                let id = self.get(sel)?.id;
                self.default_profile = Some(id);
                Ok(())
            }
        }
    }

    /// Resolves a profile selector (name or stable [`ProfileId`]) to a [`DeviceTarget`]
    /// without scanning or requiring device paths to exist on disk.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::NotFound`] if no saved profile matches `selector`.
    pub fn resolve_target(&self, selector: &str) -> Result<DeviceTarget, ProfileError> {
        Ok(self.get(selector)?.to_device_target())
    }

    /// Resolves a profile selector to a [`DeviceTarget`] and verifies that a saved
    /// serial port path currently exists on the host filesystem.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::NotFound`] if missing, or [`ProfileError::StaleProfile`]
    /// if the profile points to a serial port path that does not exist.
    pub fn resolve_target_checked(&self, selector: &str) -> Result<DeviceTarget, ProfileError> {
        let profile = self.get(selector)?;
        if let ProfileRouteKind::SerialPort(path) = &profile.route.bridge
            && !Path::new(path).exists()
        {
            return Err(ProfileError::StaleProfile {
                name: profile.name.as_str().to_owned(),
                reason: format!("serial port `{path}` does not exist"),
            });
        }
        Ok(profile.to_device_target())
    }

    /// Resolves a saved profile against a snapshot of discovered BLE/USB devices,
    /// reporting [`ProfileError::StaleProfile`] when zero candidates match and
    /// [`ProfileError::AmbiguousProfile`] when multiple candidates match.
    ///
    /// When a BLE name-only profile or USB auto profile uniquely matches one discovered
    /// device, the returned [`DeviceTarget`] is pinned to that exact address or serial path.
    /// Discovery checks the physical bridge and preserves any saved CAN destination.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::NotFound`], [`ProfileError::StaleProfile`], or
    /// [`ProfileError::AmbiguousProfile`].
    pub fn resolve_against_discovered(
        &self,
        selector: &str,
        discovered: &[DiscoveredDevice],
    ) -> Result<DeviceTarget, ProfileError> {
        let profile = self.get(selector)?;
        let matches: Vec<&DiscoveredDevice> = discovered
            .iter()
            .filter(|dev| device_matches_route(dev, &profile.route))
            .collect();

        match matches.as_slice() {
            [] => Err(ProfileError::StaleProfile {
                name: profile.name.as_str().to_owned(),
                reason: format!(
                    "no discovered device matched saved route `{}`",
                    profile.route.summary()
                ),
            }),
            [single] => Ok(pinned_target_from_match(&profile.route, single)),
            many => {
                let candidates = many
                    .iter()
                    .map(|dev| match dev.name() {
                        Some(name) => format!("{name} ({})", dev.address_or_path()),
                        None => dev.address_or_path().to_owned(),
                    })
                    .collect();
                Err(ProfileError::AmbiguousProfile {
                    selector: profile.name.as_str().to_owned(),
                    candidates,
                })
            }
        }
    }

    /// Encodes the full store into deterministic pretty-printed JSON.
    #[must_use]
    pub fn to_json(&self) -> Value {
        let mut obj = Map::new();
        obj.insert(
            "schema_version".to_owned(),
            Value::Number(serde_json::Number::from(PROFILE_SCHEMA_VERSION)),
        );
        obj.insert(
            "default_profile".to_owned(),
            match self.default_profile {
                Some(id) => Value::String(id.to_string()),
                None => Value::Null,
            },
        );
        obj.insert(
            "profiles".to_owned(),
            Value::Array(self.profiles.iter().map(DeviceProfile::to_json).collect()),
        );
        Value::Object(obj)
    }

    /// Atomically persists the profile store to `self.path()`, creating parent directories if needed.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::Io`] or [`ProfileError::InvalidSchema`] if serialization or
    /// atomic write/rename fails.
    pub fn save(&self) -> Result<(), ProfileError> {
        let parent = self
            .path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        fs::create_dir_all(parent).map_err(|error| ProfileError::Io {
            path: parent.to_path_buf(),
            detail: error.to_string(),
            source: Some(Arc::new(error)),
        })?;

        let mut encoded = serde_json::to_string_pretty(&self.to_json())
            .map_err(|error| ProfileError::InvalidSchema(error.to_string()))?;
        encoded.push('\n');

        let seq = ID_COUNTER.fetch_add(1, Ordering::Relaxed);
        let file_name = self
            .path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("profiles.json");
        let tmp_path = parent.join(format!(".{file_name}.tmp.{}.{seq}", std::process::id()));
        let write_result = (|| -> std::io::Result<()> {
            let mut file = fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(&tmp_path)?;
            file.write_all(encoded.as_bytes())?;
            file.sync_all()?;
            Ok(())
        })();
        if let Err(error) = write_result {
            let _ = fs::remove_file(&tmp_path);
            return Err(ProfileError::Io {
                path: tmp_path,
                detail: error.to_string(),
                source: Some(Arc::new(error)),
            });
        }
        fs::rename(&tmp_path, &self.path).map_err(|error| {
            let _ = fs::remove_file(&tmp_path);
            ProfileError::Io {
                path: self.path.clone(),
                detail: error.to_string(),
                source: Some(Arc::new(error)),
            }
        })
    }

    fn find_index(&self, selector: &str) -> Result<usize, ProfileError> {
        let trimmed = selector.trim();
        let needle_key = trimmed.to_ascii_lowercase();
        if let Some(pos) = self
            .profiles
            .iter()
            .position(|p| p.name.normalized() == needle_key)
        {
            return Ok(pos);
        }
        if let Ok(id) = ProfileId::parse(trimmed)
            && let Some(pos) = self.profiles.iter().position(|p| p.id == id)
        {
            return Ok(pos);
        }
        Err(ProfileError::NotFound {
            selector: selector.to_owned(),
        })
    }
}

fn device_matches_route(device: &DiscoveredDevice, route: &ProfileRoute) -> bool {
    match (device.transport(), &route.bridge) {
        (DiscoveryTransport::UsbSerial, ProfileRouteKind::Usb) => device.matched_vesc_identifier(),
        (DiscoveryTransport::UsbSerial, ProfileRouteKind::SerialPort(path)) => {
            device.address_or_path() == path
        }
        (DiscoveryTransport::Ble, ProfileRouteKind::Ble(BleSelector::Name(name))) => {
            device.name().is_some_and(|n| n.eq_ignore_ascii_case(name))
        }
        (DiscoveryTransport::Ble, ProfileRouteKind::Ble(BleSelector::Address(address))) => {
            device.address_or_path().eq_ignore_ascii_case(address)
        }
        (
            DiscoveryTransport::Ble,
            ProfileRouteKind::Ble(BleSelector::NameAndAddress { name, address }),
        ) => {
            device.name().is_some_and(|n| n.eq_ignore_ascii_case(name))
                && device.address_or_path().eq_ignore_ascii_case(address)
        }
        _ => false,
    }
}

fn pinned_target_from_match(route: &ProfileRoute, device: &DiscoveredDevice) -> DeviceTarget {
    let bridge = match &route.bridge {
        ProfileRouteKind::Usb | ProfileRouteKind::SerialPort(_) => {
            DeviceTarget::SerialPort(device.address_or_path().to_owned())
        }
        ProfileRouteKind::Ble(selector) => match (device.name(), selector) {
            (Some(name), BleSelector::Name(_) | BleSelector::NameAndAddress { .. }) => {
                DeviceTarget::Ble(BleSelector::NameAndAddress {
                    name: name.to_owned(),
                    address: device.address_or_path().to_owned(),
                })
            }
            _ => DeviceTarget::Ble(BleSelector::Address(device.address_or_path().to_owned())),
        },
    };
    route.target_via(bridge)
}

fn non_empty_env(name: &str) -> Option<String> {
    env::var(name).ok().filter(|v| !v.trim().is_empty())
}

fn required_str<'a>(obj: &'a Map<String, Value>, key: &str) -> Result<&'a str, ProfileError> {
    obj.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| ProfileError::InvalidSchema(format!("missing string field `{key}`")))
}

fn reject_unknown_keys(obj: &Map<String, Value>, allowed: &[&str]) -> Result<(), ProfileError> {
    for key in obj.keys() {
        if !allowed.contains(&key.as_str()) {
            return Err(ProfileError::InvalidSchema(format!(
                "unknown field `{key}`"
            )));
        }
    }
    Ok(())
}

/// Formats a 12-byte VESC MCU UUID as 24 lowercase hex characters.
#[must_use]
pub fn format_controller_uuid(uuid: [u8; 12]) -> String {
    let mut out = String::with_capacity(24);
    for byte in uuid {
        use fmt::Write as _;
        let _ = write!(&mut out, "{byte:02x}");
    }
    out
}

/// Parses a 24-character hex string (optionally colon- or hyphen-separated) into a 12-byte VESC MCU UUID.
///
/// # Errors
///
/// Returns [`ProfileError::InvalidSchema`] if the input does not decode to exactly 12 hex bytes.
pub fn parse_controller_uuid(input: &str) -> Result<[u8; 12], ProfileError> {
    let hex: String = input
        .chars()
        .filter(|&c| c != ':' && c != '-' && c != ' ')
        .collect();
    if !hex.is_ascii() {
        return Err(ProfileError::InvalidSchema(format!(
            "controller UUID `{input}` must be 24 hex digits"
        )));
    }
    let (pairs, []) = hex.as_bytes().as_chunks::<2>() else {
        return Err(ProfileError::InvalidSchema(format!(
            "controller UUID `{input}` must be 24 hex digits"
        )));
    };
    if pairs.len() != 12 {
        return Err(ProfileError::InvalidSchema(format!(
            "controller UUID `{input}` must be 24 hex digits"
        )));
    }
    let mut bytes = [0_u8; 12];
    for (slot, pair) in bytes.iter_mut().zip(pairs) {
        let pair = std::str::from_utf8(pair)
            .map_err(|_| ProfileError::InvalidSchema("controller UUID must be ASCII hex".into()))?;
        *slot = u8::from_str_radix(pair, 16).map_err(|_| {
            ProfileError::InvalidSchema(format!("invalid hex byte `{pair}` in controller UUID"))
        })?;
    }
    Ok(bytes)
}

#[cfg(test)]
mod tests;
