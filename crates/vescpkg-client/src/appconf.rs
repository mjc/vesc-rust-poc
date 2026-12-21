//! Host `app_configuration` interchange, export/import, partial-update, and persistence workflows.
//!
//! This module layers on top of [`AppConfTransport`] (implemented for [`VescSession`]) and the
//! versioned wire schemas in [`vesc_protocol::appconf`]. It enforces explicit pre-write firmware
//! compatibility checks, preserves untouched or unknown wire bytes verbatim across JSON
//! export/import cycles, and separates volatile RAM writes (`COMM_SET_APPCONF_NO_STORE`),
//! unverified store requests (`COMM_SET_APPCONF`), and true post-reboot persistence proof
//! ([`DurablePersistenceProof::verify_post_reboot`]).

use std::collections::BTreeMap;
use std::fmt;
use std::fmt::Write as _;
use std::time::Duration;

use serde_json::{Map, Number, Value};
pub use vesc_protocol::appconf::{
    APPCONF_MAX_LEN, AppConfError, AppConfFieldValue, AppConfImage, AppConfImuAhrs,
    AppConfNoWriteReason, AppConfSchemaVersion, AppConfWriteMode, AppConfWriteOutcome,
    DurablePersistenceProof,
};
use vesc_protocol::appconf::{
    AppConfFieldSpec, AppConfWireType, COMM_GET_APPCONF, COMM_GET_APPCONF_DEFAULT,
};

use crate::error::VescClientError;
use crate::profile::format_controller_uuid;
use crate::session::{FirmwareVersionInfo, VescSession};

/// Current JSON interchange document schema version for [`AppConfExportDocument`].
pub const APPCONF_DOCUMENT_SCHEMA_VERSION: u32 = 1;

/// Default host timeout applied to `COMM_GET_APPCONF*` and `COMM_SET_APPCONF*` exchanges.
pub const DEFAULT_APPCONF_TIMEOUT: Duration = Duration::from_secs(8);

/// Minimal transport boundary required by `app_configuration` host workflows.
///
/// Implemented for [`VescSession`], allowing workflows to run over direct USB serial, BLE UART,
/// CAN forwarding (once enabled on [`VescSession`]), or deterministic in-memory mock transports.
pub trait AppConfTransport {
    /// Queries firmware identity (`COMM_FW_VERSION`) from the target controller.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] if the handshake write, wait, or reply decode fails.
    fn firmware_version(&mut self) -> Result<FirmwareVersionInfo, VescClientError>;

    /// Sends an `app_configuration` command and waits for the matching command reply frame.
    ///
    /// `payload` contains only the command body bytes (without the leading `command` byte), and
    /// the returned packet begins with the decoded reply command byte.
    ///
    /// # Errors
    ///
    /// Returns [`VescClientError`] if framing, writing, waiting for the reply, or frame decoding
    /// fails.
    fn exchange_appconf_command(
        &mut self,
        command: u8,
        payload: &[u8],
        timeout: Duration,
    ) -> Result<Vec<u8>, VescClientError>;
}

impl AppConfTransport for VescSession {
    fn firmware_version(&mut self) -> Result<FirmwareVersionInfo, VescClientError> {
        Self::firmware_version(self)
    }

    fn exchange_appconf_command(
        &mut self,
        command: u8,
        payload: &[u8],
        timeout: Duration,
    ) -> Result<Vec<u8>, VescClientError> {
        self.raw_command_exchange(command, payload, command, timeout)
    }
}

/// Optional controller provenance metadata embedded in [`AppConfExportDocument`].
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct AppConfProvenance {
    /// Hex-formatted 12-byte controller UUID when known.
    pub controller_uuid: Option<String>,
    /// Hardware name reported by `COMM_FW_VERSION`.
    pub hw_name: Option<String>,
    /// Firmware `major.minor` string reported by `COMM_FW_VERSION`.
    pub firmware_version: Option<String>,
    /// Target CAN node ID when accessed via CAN forwarding, or `None` for the local controller.
    pub can_node: Option<u8>,
}

impl AppConfProvenance {
    /// Builds provenance metadata from a decoded `COMM_FW_VERSION` reply and optional CAN node.
    #[must_use]
    pub fn from_firmware_info(info: &FirmwareVersionInfo, can_node: Option<u8>) -> Self {
        let firmware_version = if info.minor() >= 0 {
            format!("{}.{:02}", info.major(), info.minor())
        } else {
            format!("{}.{}", info.major(), info.minor())
        };
        Self {
            controller_uuid: Some(format_controller_uuid(info.uuid_bytes())),
            hw_name: Some(info.hw_name().to_owned()),
            firmware_version: Some(firmware_version),
            can_node,
        }
    }

    fn to_json_value(&self) -> Value {
        let mut obj = Map::new();
        obj.insert(
            "controller_uuid".to_owned(),
            optional_str_to_json(self.controller_uuid.as_deref()),
        );
        obj.insert(
            "hw_name".to_owned(),
            optional_str_to_json(self.hw_name.as_deref()),
        );
        obj.insert(
            "firmware_version".to_owned(),
            optional_str_to_json(self.firmware_version.as_deref()),
        );
        obj.insert(
            "can_node".to_owned(),
            match self.can_node {
                Some(node) => Value::Number(Number::from(node)),
                None => Value::Null,
            },
        );
        Value::Object(obj)
    }

    fn from_json_value(value: &Value) -> Result<Self, AppConfClientError> {
        let obj = value.as_object().ok_or_else(|| {
            AppConfClientError::InvalidDocument("`provenance` must be a JSON object".to_owned())
        })?;
        reject_unknown_keys(
            obj,
            &["controller_uuid", "hw_name", "firmware_version", "can_node"],
            "provenance",
        )?;
        let controller_uuid = optional_string_field(obj, "controller_uuid")?;
        let hw_name = optional_string_field(obj, "hw_name")?;
        let firmware_version = optional_string_field(obj, "firmware_version")?;
        let can_node = optional_u8_field(obj, "can_node")?;
        Ok(Self {
            controller_uuid,
            hw_name,
            firmware_version,
            can_node,
        })
    }
}

/// Versioned JSON interchange document for a VESC `app_configuration` image.
///
/// The `raw_hex` field carries the complete serialized wire image verbatim so untouched or
/// unmodeled bytes are never lost across export, inspection, partial patching, and import.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AppConfExportDocument {
    /// Interchange document schema version (currently [`APPCONF_DOCUMENT_SCHEMA_VERSION`]).
    pub schema_version: u32,
    /// Firmware `app_configuration` schema version (`"6.06"` or `"7.00"`).
    pub firmware_schema: AppConfSchemaVersion,
    /// Lowercase `"0x"`-prefixed 32-bit schema signature matching `firmware_schema`.
    pub signature_hex: String,
    /// Complete serialized `app_configuration` bytes encoded in lowercase hexadecimal.
    pub raw_hex: String,
    /// Optional controller identity and routing provenance.
    pub provenance: AppConfProvenance,
    /// Decoded field map sorted by field name for human inspection, diffing, or editing.
    pub fields: BTreeMap<String, Value>,
}

impl AppConfExportDocument {
    /// Builds a versioned interchange document from a validated [`AppConfImage`].
    ///
    /// # Errors
    ///
    /// Returns [`AppConfClientError::Protocol`] if reading field descriptors fails unexpectedly.
    pub fn from_image(
        image: &AppConfImage,
        provenance: AppConfProvenance,
    ) -> Result<Self, AppConfClientError> {
        let schema = image.schema();
        let mut fields = BTreeMap::new();
        for spec in schema.fields() {
            let json_val = decode_field_for_document(image, spec)?;
            fields.insert(spec.name.to_owned(), json_val);
        }

        Ok(Self {
            schema_version: APPCONF_DOCUMENT_SCHEMA_VERSION,
            firmware_schema: schema,
            signature_hex: format!("0x{:08x}", image.signature()),
            raw_hex: encode_lower_hex(image.as_bytes()),
            provenance,
            fields,
        })
    }

    /// Serializes this document as deterministic pretty-printed JSON.
    ///
    /// # Errors
    ///
    /// Returns [`AppConfClientError::Json`] if JSON formatting fails.
    pub fn to_json_pretty(&self) -> Result<String, AppConfClientError> {
        serde_json::to_string_pretty(&self.to_json_value()).map_err(AppConfClientError::Json)
    }

    /// Parses and validates a versioned interchange document from JSON text.
    ///
    /// Validates `schema_version == 1`, a supported `firmware_schema`, exact `signature_hex`
    /// consistency, and a `raw_hex` payload whose signature and exact byte length match
    /// `firmware_schema`.
    ///
    /// # Errors
    ///
    /// Returns [`AppConfClientError::Json`] on malformed JSON,
    /// [`AppConfClientError::InvalidDocument`] on missing, unknown, or inconsistent document
    /// metadata, or [`AppConfClientError::Protocol`] if `raw_hex` fails image validation.
    pub fn from_json_str(json: &str) -> Result<Self, AppConfClientError> {
        let root: Value = serde_json::from_str(json)?;
        let obj = root.as_object().ok_or_else(|| {
            AppConfClientError::InvalidDocument("document root must be a JSON object".to_owned())
        })?;
        reject_unknown_keys(
            obj,
            &[
                "schema_version",
                "firmware_schema",
                "signature_hex",
                "raw_hex",
                "provenance",
                "fields",
            ],
            "root",
        )?;

        let version = obj
            .get("schema_version")
            .and_then(Value::as_u64)
            .ok_or_else(|| {
                AppConfClientError::InvalidDocument(
                    "missing integer field `schema_version`".to_owned(),
                )
            })?;
        if version != u64::from(APPCONF_DOCUMENT_SCHEMA_VERSION) {
            return Err(AppConfClientError::InvalidDocument(format!(
                "unsupported `schema_version` {version} (expected {APPCONF_DOCUMENT_SCHEMA_VERSION})"
            )));
        }

        let schema_label = required_str(obj, "firmware_schema")?;
        let firmware_schema = parse_schema_label(schema_label)?;

        let signature_str = required_str(obj, "signature_hex")?;
        let parsed_signature = parse_signature_hex(signature_str)?;
        if parsed_signature != firmware_schema.signature() {
            return Err(AppConfClientError::InvalidDocument(format!(
                "`signature_hex` {signature_str} does not match `firmware_schema` {firmware_schema} (expected 0x{:08x})",
                firmware_schema.signature()
            )));
        }

        let raw_hex_str = required_str(obj, "raw_hex")?;
        let raw_bytes = decode_hex(raw_hex_str)?;
        let image = AppConfImage::parse_for_schema(firmware_schema, &raw_bytes)?;

        let provenance = match obj.get("provenance") {
            None | Some(Value::Null) => AppConfProvenance::default(),
            Some(prov_val) => AppConfProvenance::from_json_value(prov_val)?,
        };

        let fields_obj = obj
            .get("fields")
            .and_then(Value::as_object)
            .ok_or_else(|| {
                AppConfClientError::InvalidDocument("missing object field `fields`".to_owned())
            })?;
        let mut fields = BTreeMap::new();
        for (key, val) in fields_obj {
            fields.insert(key.clone(), val.clone());
        }

        Ok(Self {
            schema_version: APPCONF_DOCUMENT_SCHEMA_VERSION,
            firmware_schema,
            signature_hex: format!("0x{:08x}", image.signature()),
            raw_hex: encode_lower_hex(image.as_bytes()),
            provenance,
            fields,
        })
    }

    /// Reconstructs and validates the full wire [`AppConfImage`] against `expected_schema`.
    ///
    /// Rejects schema mismatches with [`AppConfClientError::IncompatibleSchema`] before any write
    /// can occur.
    ///
    /// # Errors
    ///
    /// Returns [`AppConfClientError::IncompatibleSchema`] if `self.firmware_schema` does not match
    /// `expected_schema`, [`AppConfClientError::InvalidDocument`] if document metadata is invalid,
    /// or [`AppConfClientError::Protocol`] if `raw_hex` fails signature or length validation.
    pub fn into_verified_image(
        &self,
        expected_schema: AppConfSchemaVersion,
    ) -> Result<AppConfImage, AppConfClientError> {
        if self.schema_version != APPCONF_DOCUMENT_SCHEMA_VERSION {
            return Err(AppConfClientError::InvalidDocument(format!(
                "unsupported `schema_version` {} (expected {APPCONF_DOCUMENT_SCHEMA_VERSION})",
                self.schema_version
            )));
        }
        if self.firmware_schema != expected_schema {
            return Err(AppConfClientError::IncompatibleSchema {
                expected: expected_schema,
                actual: self.firmware_schema,
            });
        }
        let parsed_sig = parse_signature_hex(&self.signature_hex)?;
        if parsed_sig != expected_schema.signature() {
            return Err(AppConfClientError::InvalidDocument(format!(
                "`signature_hex` {} does not match expected schema {expected_schema} (0x{:08x})",
                self.signature_hex,
                expected_schema.signature()
            )));
        }
        let raw_bytes = decode_hex(&self.raw_hex)?;
        AppConfImage::parse_for_schema(expected_schema, &raw_bytes)
            .map_err(AppConfClientError::Protocol)
    }

    /// Verifies schema compatibility and applies `overrides` atomically over the full raw image.
    ///
    /// Untouched and unmodeled bytes in `raw_hex` are preserved verbatim.
    ///
    /// # Errors
    ///
    /// Returns any error from [`Self::into_verified_image`] or [`AppConfClientError::Protocol`] if
    /// any entry in `overrides` fails field lookup or validation.
    pub fn into_patched_image(
        &self,
        expected_schema: AppConfSchemaVersion,
        overrides: &BTreeMap<String, AppConfFieldValue>,
    ) -> Result<AppConfImage, AppConfClientError> {
        let mut image = self.into_verified_image(expected_schema)?;
        image.apply_patch(
            overrides
                .iter()
                .map(|(name, value)| (name.as_str(), *value)),
        )?;
        Ok(image)
    }

    fn to_json_value(&self) -> Value {
        let mut obj = Map::new();
        obj.insert(
            "schema_version".to_owned(),
            Value::Number(Number::from(self.schema_version)),
        );
        obj.insert(
            "firmware_schema".to_owned(),
            Value::String(self.firmware_schema.firmware_label().to_owned()),
        );
        obj.insert(
            "signature_hex".to_owned(),
            Value::String(self.signature_hex.clone()),
        );
        obj.insert("raw_hex".to_owned(), Value::String(self.raw_hex.clone()));
        obj.insert("provenance".to_owned(), self.provenance.to_json_value());
        let mut fields_map = Map::new();
        for (key, value) in &self.fields {
            fields_map.insert(key.clone(), value.clone());
        }
        obj.insert("fields".to_owned(), Value::Object(fields_map));
        Value::Object(obj)
    }
}

/// Write policy governing `app_configuration` host updates.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AppConfWritePolicy {
    /// Validate firmware compatibility and diff against live configuration without writing.
    DryRun,
    /// Apply changes to volatile RAM (`COMM_SET_APPCONF_NO_STORE`, `149`) without persistent store.
    LiveOnly {
        /// Whether to issue an immediate `COMM_GET_APPCONF` readback and require exact equality.
        verify_readback: bool,
    },
    /// Request persistent flash/EEPROM storage (`COMM_SET_APPCONF`, `16`).
    ///
    /// Acknowledgement or immediate readback never proves durable storage; use
    /// [`verify_durable_persistence_after_reboot`] after rebooting to mint a
    /// [`DurablePersistenceProof`].
    StoreRequested {
        /// Whether to issue an immediate `COMM_GET_APPCONF` readback and require exact equality.
        verify_live_readback: bool,
    },
}

/// Summary produced by [`write_appconf_image`] or [`patch_appconf_fields`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AppConfWriteReport {
    /// Firmware `app_configuration` schema targeted by the operation.
    pub schema: AppConfSchemaVersion,
    /// Explicit outcome classifying no-write, live apply, store request, or post-reboot proof.
    pub outcome: AppConfWriteOutcome,
    /// Number of wire bytes that differed between the pre-write live image and `applied_image`.
    pub changed_bytes: usize,
    /// Candidate image produced or confirmed by the workflow.
    pub applied_image: AppConfImage,
}

/// Errors returned by host `app_configuration` interchange and protocol workflows.
#[derive(Debug)]
pub enum AppConfClientError {
    /// Wire-level `app_configuration` parse, field validation, or persistence-proof error.
    Protocol(AppConfError),
    /// Transport or firmware-handshake failure before a write or during a read workflow.
    Client(VescClientError),
    /// JSON parsing or serialization error on an [`AppConfExportDocument`].
    Json(serde_json::Error),
    /// Connected firmware `(major, minor)` revision has no pinned `app_configuration` schema.
    UnsupportedFirmware {
        /// Reported firmware major version.
        major: i8,
        /// Reported firmware minor version.
        minor: i8,
    },
    /// Document, image, or device reply used a different schema version than expected.
    IncompatibleSchema {
        /// Schema version expected by the caller or connected controller.
        expected: AppConfSchemaVersion,
        /// Schema version carried by the candidate image, document, or reply.
        actual: AppConfSchemaVersion,
    },
    /// Interchange document violated structural or metadata invariants.
    InvalidDocument(String),
    /// A `COMM_SET_APPCONF*` write attempt failed or timed out after dispatch.
    ///
    /// Because the controller may have processed the packet before the host error occurred, the
    /// outcome is unknown and callers must not blindly retry.
    WriteOutcomeUnknown {
        /// Command byte dispatched (`16` or `149`).
        command: u8,
        /// Underlying transport failure.
        source: VescClientError,
    },
    /// Immediate post-write `COMM_GET_APPCONF` readback differed from the sent image.
    LiveReadbackMismatch {
        /// Zero-based byte offset of the first differing wire byte.
        first_diff_offset: usize,
        /// Byte expected from the sent image.
        expected_byte: u8,
        /// Byte returned by the controller in `COMM_GET_APPCONF`.
        actual_byte: u8,
    },
}

impl From<AppConfError> for AppConfClientError {
    fn from(error: AppConfError) -> Self {
        Self::Protocol(error)
    }
}

impl From<VescClientError> for AppConfClientError {
    fn from(error: VescClientError) -> Self {
        Self::Client(error)
    }
}

impl From<serde_json::Error> for AppConfClientError {
    fn from(error: serde_json::Error) -> Self {
        Self::Json(error)
    }
}

impl fmt::Display for AppConfClientError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Protocol(error) => error.fmt(f),
            Self::Client(error) => error.fmt(f),
            Self::Json(error) => write!(f, "app_configuration JSON error: {error}"),
            Self::UnsupportedFirmware { major, minor } => write!(
                f,
                "unsupported firmware version {major}.{minor} for app_configuration interchange"
            ),
            Self::IncompatibleSchema { expected, actual } => write!(
                f,
                "incompatible app_configuration schema: expected {expected}, got {actual}"
            ),
            Self::InvalidDocument(detail) => {
                write!(f, "invalid app_configuration export document: {detail}")
            }
            Self::WriteOutcomeUnknown { command, source } => write!(
                f,
                "app_configuration write command {command} outcome unknown (do not retry blindly): {source}"
            ),
            Self::LiveReadbackMismatch {
                first_diff_offset,
                expected_byte,
                actual_byte,
            } => write!(
                f,
                "live app_configuration readback mismatched at byte offset {first_diff_offset}: expected 0x{expected_byte:02x}, got 0x{actual_byte:02x}"
            ),
        }
    }
}

impl std::error::Error for AppConfClientError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Protocol(error) => Some(error),
            Self::Client(error) | Self::WriteOutcomeUnknown { source: error, .. } => Some(error),
            Self::Json(error) => Some(error),
            Self::UnsupportedFirmware { .. }
            | Self::IncompatibleSchema { .. }
            | Self::InvalidDocument(_)
            | Self::LiveReadbackMismatch { .. } => None,
        }
    }
}

/// Maps decoded `COMM_FW_VERSION` metadata to a supported [`AppConfSchemaVersion`].
///
/// # Errors
///
/// Returns [`AppConfClientError::UnsupportedFirmware`] when the reported `(major, minor)` pair is
/// negative or does not match a pinned `app_configuration` schema (`6.06` or `7.00`).
pub fn detect_appconf_schema(
    info: &FirmwareVersionInfo,
) -> Result<AppConfSchemaVersion, AppConfClientError> {
    if let (Ok(maj), Ok(min)) = (u8::try_from(info.major()), u8::try_from(info.minor()))
        && let Some(schema) = AppConfSchemaVersion::from_firmware_version(maj, min)
    {
        Ok(schema)
    } else {
        Err(AppConfClientError::UnsupportedFirmware {
            major: info.major(),
            minor: info.minor(),
        })
    }
}

/// Reads the live `app_configuration` image (`COMM_GET_APPCONF`, `17`) from `transport`.
///
/// # Errors
///
/// Returns [`AppConfClientError::Client`] on transport failure, [`AppConfClientError::Protocol`]
/// if the reply frame or image header/length is invalid, or
/// [`AppConfClientError::IncompatibleSchema`] if `expected_schema` is `Some` and differs.
pub fn read_appconf(
    transport: &mut impl AppConfTransport,
    expected_schema: Option<AppConfSchemaVersion>,
) -> Result<AppConfImage, AppConfClientError> {
    read_appconf_command(transport, COMM_GET_APPCONF, expected_schema)
}

/// Reads the firmware default `app_configuration` image (`COMM_GET_APPCONF_DEFAULT`, `18`).
///
/// # Errors
///
/// Returns [`AppConfClientError::Client`] on transport failure, [`AppConfClientError::Protocol`]
/// if the reply frame or image header/length is invalid, or
/// [`AppConfClientError::IncompatibleSchema`] if `expected_schema` is `Some` and differs.
pub fn read_appconf_default(
    transport: &mut impl AppConfTransport,
    expected_schema: Option<AppConfSchemaVersion>,
) -> Result<AppConfImage, AppConfClientError> {
    read_appconf_command(transport, COMM_GET_APPCONF_DEFAULT, expected_schema)
}

/// Exports the active `app_configuration` image and firmware provenance into an [`AppConfExportDocument`].
///
/// # Errors
///
/// Returns [`AppConfClientError`] if firmware detection, `COMM_GET_APPCONF`, or document encoding
/// fails.
pub fn export_appconf(
    transport: &mut impl AppConfTransport,
    can_node: Option<u8>,
) -> Result<AppConfExportDocument, AppConfClientError> {
    let fw_info = transport.firmware_version()?;
    let schema = detect_appconf_schema(&fw_info)?;
    let image = read_appconf(transport, Some(schema))?;
    let provenance = AppConfProvenance::from_firmware_info(&fw_info, can_node);
    AppConfExportDocument::from_image(&image, provenance)
}

/// Writes a validated candidate `app_configuration` image according to `policy`.
///
/// Verifies firmware compatibility before any write, skips writing when the live image already
/// matches byte-for-byte or `policy` is [`AppConfWritePolicy::DryRun`], and never claims
/// [`AppConfWriteOutcome::DurableVerified`] from a command-16 ACK or pre-reboot readback.
///
/// # Errors
///
/// Returns [`AppConfClientError::UnsupportedFirmware`] or
/// [`AppConfClientError::IncompatibleSchema`] before any write if the target firmware does not
/// match `candidate.schema()`, [`AppConfClientError::Client`] if reading fails,
/// [`AppConfClientError::WriteOutcomeUnknown`] if dispatching `COMM_SET_APPCONF*` fails or times
/// out, [`AppConfClientError::Protocol`] if the ACK is malformed, or
/// [`AppConfClientError::LiveReadbackMismatch`] if post-write live readback differs.
pub fn write_appconf_image(
    transport: &mut impl AppConfTransport,
    candidate: &AppConfImage,
    policy: AppConfWritePolicy,
) -> Result<AppConfWriteReport, AppConfClientError> {
    let fw_info = transport.firmware_version()?;
    let device_schema = detect_appconf_schema(&fw_info)?;
    if device_schema != candidate.schema() {
        return Err(AppConfClientError::IncompatibleSchema {
            expected: device_schema,
            actual: candidate.schema(),
        });
    }
    let current = read_appconf(transport, Some(candidate.schema()))?;
    write_appconf_against_current(transport, &current, candidate, policy)
}

/// Reads the live `app_configuration`, atomically patches `updates`, and writes via `policy`.
///
/// Untouched and unknown wire bytes are preserved verbatim. If any update in `updates` is invalid,
/// no write packet is sent.
///
/// # Errors
///
/// Returns [`AppConfClientError`] if firmware detection, live readback, atomic patch validation,
/// `COMM_SET_APPCONF*` dispatch, ACK validation, or optional live readback verification fails.
pub fn patch_appconf_fields<'a>(
    transport: &mut impl AppConfTransport,
    updates: impl IntoIterator<Item = (&'a str, AppConfFieldValue)>,
    policy: AppConfWritePolicy,
) -> Result<AppConfWriteReport, AppConfClientError> {
    let fw_info = transport.firmware_version()?;
    let device_schema = detect_appconf_schema(&fw_info)?;
    let current = read_appconf(transport, Some(device_schema))?;
    let mut candidate = current;
    candidate.apply_patch(updates)?;
    write_appconf_against_current(transport, &current, &candidate, policy)
}

/// Verifies durable EEPROM/flash persistence using an independent post-reboot readback.
///
/// Call this only on a transport/session established after the controller has actually rebooted.
/// Only this check can mint [`DurablePersistenceProof`] and return
/// [`AppConfWriteOutcome::DurableVerified`].
///
/// # Errors
///
/// Returns [`AppConfClientError::UnsupportedFirmware`] or
/// [`AppConfClientError::IncompatibleSchema`] if the post-reboot controller schema differs from
/// `expected.schema()`, [`AppConfClientError::Client`] on transport failure, or
/// [`AppConfClientError::Protocol`] (including [`AppConfError::PostRebootMismatch`]) if the
/// post-reboot `COMM_GET_APPCONF` bytes do not match `expected` verbatim.
pub fn verify_durable_persistence_after_reboot(
    transport: &mut impl AppConfTransport,
    expected: &AppConfImage,
) -> Result<AppConfWriteOutcome, AppConfClientError> {
    let fw_info = transport.firmware_version()?;
    let device_schema = detect_appconf_schema(&fw_info)?;
    if device_schema != expected.schema() {
        return Err(AppConfClientError::IncompatibleSchema {
            expected: expected.schema(),
            actual: device_schema,
        });
    }
    let observed = read_appconf(transport, Some(expected.schema()))?;
    let proof = DurablePersistenceProof::verify_post_reboot(expected, &observed)?;
    Ok(AppConfWriteOutcome::DurableVerified { proof })
}

fn read_appconf_command(
    transport: &mut impl AppConfTransport,
    command: u8,
    expected_schema: Option<AppConfSchemaVersion>,
) -> Result<AppConfImage, AppConfClientError> {
    let reply = transport.exchange_appconf_command(command, &[], DEFAULT_APPCONF_TIMEOUT)?;
    let image = AppConfImage::parse_get_reply(&reply)?;
    if let Some(&actual_cmd) = reply.first()
        && actual_cmd != command
    {
        return Err(AppConfClientError::Protocol(
            AppConfError::UnexpectedCommand {
                expected: command,
                actual: actual_cmd,
            },
        ));
    }
    if let Some(expected) = expected_schema
        && image.schema() != expected
    {
        return Err(AppConfClientError::IncompatibleSchema {
            expected,
            actual: image.schema(),
        });
    }
    Ok(image)
}

fn write_appconf_against_current(
    transport: &mut impl AppConfTransport,
    current: &AppConfImage,
    candidate: &AppConfImage,
    policy: AppConfWritePolicy,
) -> Result<AppConfWriteReport, AppConfClientError> {
    let changed_bytes = count_diff_bytes(current.as_bytes(), candidate.as_bytes());
    if changed_bytes == 0 {
        return Ok(AppConfWriteReport {
            schema: candidate.schema(),
            outcome: AppConfWriteOutcome::NoWrite {
                reason: AppConfNoWriteReason::AlreadyMatches,
            },
            changed_bytes: 0,
            applied_image: *current,
        });
    }

    let (mode, verify_readback) = match policy {
        AppConfWritePolicy::DryRun => {
            return Ok(AppConfWriteReport {
                schema: candidate.schema(),
                outcome: AppConfWriteOutcome::NoWrite {
                    reason: AppConfNoWriteReason::DryRun,
                },
                changed_bytes,
                applied_image: *candidate,
            });
        }
        AppConfWritePolicy::LiveOnly { verify_readback } => {
            (AppConfWriteMode::NoStore, verify_readback)
        }
        AppConfWritePolicy::StoreRequested {
            verify_live_readback,
        } => (AppConfWriteMode::Store, verify_live_readback),
    };

    let mut packet_buf = [0_u8; APPCONF_MAX_LEN + 1];
    let written = candidate.encode_set_command(mode, &mut packet_buf)?;
    let command = mode.command_id();
    let payload = packet_buf.get(1..written).ok_or_else(|| {
        AppConfClientError::Protocol(AppConfError::InvalidLength {
            expected: candidate.schema().byte_len().saturating_add(1),
            actual: written,
        })
    })?;

    let ack = transport
        .exchange_appconf_command(command, payload, DEFAULT_APPCONF_TIMEOUT)
        .map_err(|source| AppConfClientError::WriteOutcomeUnknown { command, source })?;
    AppConfImage::validate_set_ack(mode, &ack)?;

    if verify_readback {
        let observed = read_appconf(transport, Some(candidate.schema()))?;
        if let Some((first_diff_offset, expected_byte, actual_byte)) =
            first_diff_byte(candidate.as_bytes(), observed.as_bytes())
        {
            return Err(AppConfClientError::LiveReadbackMismatch {
                first_diff_offset,
                expected_byte,
                actual_byte,
            });
        }
    }

    let outcome = match mode {
        AppConfWriteMode::NoStore => AppConfWriteOutcome::LiveAccepted {
            live_readback_verified: verify_readback,
        },
        AppConfWriteMode::Store => AppConfWriteOutcome::StoreRequested {
            live_readback_verified: verify_readback,
        },
    };

    Ok(AppConfWriteReport {
        schema: candidate.schema(),
        outcome,
        changed_bytes,
        applied_image: *candidate,
    })
}

fn count_diff_bytes(left: &[u8], right: &[u8]) -> usize {
    let shared = left
        .iter()
        .zip(right)
        .filter(|(lhs, rhs)| lhs != rhs)
        .count();
    shared.saturating_add(left.len().abs_diff(right.len()))
}

fn first_diff_byte(expected: &[u8], actual: &[u8]) -> Option<(usize, u8, u8)> {
    for (offset, (&expected_byte, &actual_byte)) in expected.iter().zip(actual).enumerate() {
        if expected_byte != actual_byte {
            return Some((offset, expected_byte, actual_byte));
        }
    }
    None
}

fn decode_field_for_document(
    image: &AppConfImage,
    spec: &AppConfFieldSpec,
) -> Result<Value, AppConfClientError> {
    match image.get_field(spec.name) {
        Ok(value) => Ok(field_value_to_json(spec, value)),
        Err(
            AppConfError::InvalidBoolValue { value, .. }
            | AppConfError::EnumOutOfRange { value, .. },
        ) => Ok(Value::Number(Number::from(value))),
        Err(AppConfError::NonFiniteFloat { .. }) => Ok(Value::Null),
        Err(other) => Err(AppConfClientError::Protocol(other)),
    }
}

fn field_value_to_json(spec: &AppConfFieldSpec, value: AppConfFieldValue) -> Value {
    match value {
        AppConfFieldValue::U8(val) | AppConfFieldValue::Bitfield(val) => {
            Value::Number(Number::from(val))
        }
        AppConfFieldValue::I8(val) => Value::Number(Number::from(val)),
        AppConfFieldValue::U16(val) => Value::Number(Number::from(val)),
        AppConfFieldValue::I16(val) => Value::Number(Number::from(val)),
        AppConfFieldValue::U32(val) => Value::Number(Number::from(val)),
        AppConfFieldValue::I32(val) => Value::Number(Number::from(val)),
        AppConfFieldValue::Bool(val) => Value::Bool(val),
        AppConfFieldValue::Enum(idx) => {
            if let AppConfWireType::Enum { variants } = spec.wire_type
                && let Some(&label) = variants.get(usize::from(idx))
            {
                return Value::String(label.to_owned());
            }
            Value::Number(Number::from(idx))
        }
        AppConfFieldValue::Float(val) => {
            Number::from_f64(f64::from(val)).map_or(Value::Null, Value::Number)
        }
    }
}

fn optional_str_to_json(value: Option<&str>) -> Value {
    match value {
        Some(text) => Value::String(text.to_owned()),
        None => Value::Null,
    }
}

fn optional_string_field(
    obj: &Map<String, Value>,
    key: &str,
) -> Result<Option<String>, AppConfClientError> {
    match obj.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(text)) => Ok(Some(text.clone())),
        Some(_) => Err(AppConfClientError::InvalidDocument(format!(
            "`provenance.{key}` must be a string or null"
        ))),
    }
}

fn optional_u8_field(
    obj: &Map<String, Value>,
    key: &str,
) -> Result<Option<u8>, AppConfClientError> {
    match obj.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Number(num)) => {
            let raw = num.as_u64().ok_or_else(|| {
                AppConfClientError::InvalidDocument(format!(
                    "`provenance.{key}` must be an unsigned integer"
                ))
            })?;
            let node = u8::try_from(raw).map_err(|_| {
                AppConfClientError::InvalidDocument(format!(
                    "`provenance.{key}` value {raw} exceeds u8 range"
                ))
            })?;
            Ok(Some(node))
        }
        Some(_) => Err(AppConfClientError::InvalidDocument(format!(
            "`provenance.{key}` must be an integer or null"
        ))),
    }
}

fn required_str<'a>(obj: &'a Map<String, Value>, key: &str) -> Result<&'a str, AppConfClientError> {
    obj.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| AppConfClientError::InvalidDocument(format!("missing string field `{key}`")))
}

fn reject_unknown_keys(
    obj: &Map<String, Value>,
    allowed: &[&str],
    context: &str,
) -> Result<(), AppConfClientError> {
    for key in obj.keys() {
        if !allowed.contains(&key.as_str()) {
            return Err(AppConfClientError::InvalidDocument(format!(
                "unknown field `{key}` in {context}"
            )));
        }
    }
    Ok(())
}

fn parse_schema_label(label: &str) -> Result<AppConfSchemaVersion, AppConfClientError> {
    match label {
        "6.06" => Ok(AppConfSchemaVersion::V6_06),
        "7.00" => Ok(AppConfSchemaVersion::V7_00),
        other => Err(AppConfClientError::InvalidDocument(format!(
            "unsupported `firmware_schema` `{other}` (supported: 6.06, 7.00)"
        ))),
    }
}

fn parse_signature_hex(input: &str) -> Result<u32, AppConfClientError> {
    let digits = input
        .strip_prefix("0x")
        .or_else(|| input.strip_prefix("0X"))
        .ok_or_else(|| {
            AppConfClientError::InvalidDocument(format!(
                "`signature_hex` `{input}` must use `0x` prefix"
            ))
        })?;
    if digits.len() != 8 || !digits.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return Err(AppConfClientError::InvalidDocument(format!(
            "`signature_hex` `{input}` must be 8 hexadecimal digits"
        )));
    }
    u32::from_str_radix(digits, 16).map_err(|_| {
        AppConfClientError::InvalidDocument(format!(
            "invalid hexadecimal `signature_hex` `{input}`"
        ))
    })
}

fn encode_lower_hex(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len().saturating_mul(2));
    for byte in bytes {
        let _ = write!(&mut out, "{byte:02x}");
    }
    out
}

fn decode_hex(input: &str) -> Result<Vec<u8>, AppConfClientError> {
    if !input.is_ascii() {
        return Err(AppConfClientError::InvalidDocument(
            "`raw_hex` must be an even-length ASCII hex string".to_owned(),
        ));
    }
    let (pairs, []) = input.as_bytes().as_chunks::<2>() else {
        return Err(AppConfClientError::InvalidDocument(
            "`raw_hex` must be an even-length ASCII hex string".to_owned(),
        ));
    };
    let mut bytes = Vec::with_capacity(pairs.len());
    for pair in pairs {
        let pair = std::str::from_utf8(pair).map_err(|_| {
            AppConfClientError::InvalidDocument("`raw_hex` must be ASCII hex".to_owned())
        })?;
        let byte = u8::from_str_radix(pair, 16).map_err(|_| {
            AppConfClientError::InvalidDocument(format!("invalid hex byte `{pair}` in `raw_hex`"))
        })?;
        bytes.push(byte);
    }
    Ok(bytes)
}
