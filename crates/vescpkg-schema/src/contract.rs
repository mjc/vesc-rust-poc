//! Binary framing and JSON models for package contract metadata.

use serde::{Deserialize, Serialize};

/// ELF section containing package contract records.
pub const CONTRACT_SECTION_NAME: &str = ".vescpkg.contract";
/// Four-byte contract record marker.
pub const CONTRACT_MAGIC: [u8; 4] = *b"VSCK";
/// Supported contract record format version.
pub const CONTRACT_FORMAT_VERSION: u16 = 1;

/// Record payload kinds, encoded as a little-endian `u16`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum ContractRecordKind {
    /// Settings schema.
    Settings = 1,
    /// Message schema.
    Message = 2,
    /// Telemetry schema.
    Telemetry = 3,
    /// Event schema.
    Event = 4,
    /// Inputs schema.
    Inputs = 5,
    /// Package metadata.
    Package = 6,
}

/// Complete decoded package contract.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PackageContract {
    /// Contract format version.
    pub format_version: u16,
    /// Optional package name.
    pub package_name: Option<String>,
    /// Settings contracts.
    pub settings: Vec<SettingsContract>,
    /// Message contracts.
    pub messages: Vec<MessageContract>,
    /// Telemetry contracts.
    pub telemetry: Vec<TelemetryContract>,
    /// Event contracts.
    pub events: Vec<EventContract>,
    /// Input contracts.
    pub inputs: Vec<InputsContract>,
    /// Canonical contract digest.
    pub digest: String,
}

/// Settings type schema.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SettingsContract {
    /// Rust type name.
    pub type_name: String,
    /// Schema signature.
    pub signature: u32,
    /// Serialized byte length.
    pub byte_len: usize,
    /// Whether this is a preview schema.
    pub preview: bool,
    /// Settings fields.
    pub fields: Vec<SettingsFieldContract>,
}
/// One settings field.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SettingsFieldContract {
    /// Field name.
    pub name: String,
    /// Display label.
    pub label: String,
    /// Value kind.
    pub kind: String,
    /// Unit suffix.
    pub unit: String,
    /// Default value.
    pub default: String,
    /// Minimum value.
    pub min: Option<String>,
    /// Maximum value.
    pub max: Option<String>,
    /// Increment.
    pub step: Option<String>,
    /// Decimal precision.
    pub decimals: Option<u8>,
    /// Group name.
    pub group: String,
    /// Subgroup name.
    pub subgroup: String,
    /// Conditional visibility expression.
    pub visible_if: Option<String>,
    /// Integer choice values and labels.
    pub choices: Vec<(i64, String)>,
}
/// Message type schema.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MessageContract {
    /// Rust type name.
    pub type_name: String,
    /// Wire message identifier.
    pub id: u16,
    /// Serialized byte length.
    pub byte_len: usize,
    /// Message fields.
    pub fields: Vec<MessageFieldContract>,
    /// JavaScript/QML representation.
    pub qml_js: String,
}
/// One message field.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MessageFieldContract {
    /// Field name.
    pub name: String,
    /// Wire type name.
    pub wire_type: String,
    /// Byte offset.
    pub offset: usize,
    /// Byte length.
    pub length: usize,
}
/// Telemetry type schema.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TelemetryContract {
    /// Rust type name.
    pub type_name: String,
    /// Telemetry fields.
    pub fields: Vec<TelemetryFieldContract>,
}
/// One telemetry field.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TelemetryFieldContract {
    /// Metric identifier.
    pub id: u16,
    /// Metric name.
    pub name: String,
    /// Unit suffix.
    pub unit: String,
}
/// Event type schema.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EventContract {
    /// Rust type name.
    pub type_name: String,
    /// Event variants.
    pub variants: Vec<EventVariantContract>,
}
/// One event variant.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EventVariantContract {
    /// Variant identifier.
    pub id: u16,
    /// Variant name.
    pub name: String,
}
/// Application inputs schema.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct InputsContract {
    /// Rust type name.
    pub type_name: String,
    /// Input fields.
    pub fields: Vec<InputFieldContract>,
}
/// One input field mapping.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct InputFieldContract {
    /// Struct field name.
    pub field: String,
    /// Firmware signal name.
    pub signal: String,
    /// Whether the input is required.
    pub required: bool,
}

/// Errors encountered while encoding or decoding records.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ContractError {
    /// JSON serialization or deserialization failed.
    Json(String),
    /// A record does not begin with the expected marker.
    BadMagic,
    /// The record format is unsupported.
    UnsupportedVersion(u16),
    /// The record kind tag is unknown.
    UnknownKind(u16),
    /// The record ends before its declared payload length.
    Truncated,
    /// Payload length does not fit the framing format.
    PayloadTooLarge,
    /// Payload is not valid UTF-8.
    InvalidUtf8,
}

impl core::fmt::Display for ContractError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Json(error) => write!(f, "contract JSON error: {error}"),
            Self::BadMagic => f.write_str("invalid contract magic"),
            Self::UnsupportedVersion(version) => {
                write!(f, "unsupported contract version {version}")
            }
            Self::UnknownKind(kind) => write!(f, "unknown contract record kind {kind}"),
            Self::Truncated => f.write_str("truncated contract record"),
            Self::PayloadTooLarge => f.write_str("contract payload is too large"),
            Self::InvalidUtf8 => f.write_str("contract payload is not valid UTF-8"),
        }
    }
}

impl std::error::Error for ContractError {}

/// Serialize a value into a framed contract record.
///
/// # Errors
///
/// Returns an error if serialization fails or the payload exceeds the framing limit.
pub fn encode_contract_record<T: Serialize>(
    kind: ContractRecordKind,
    value: &T,
) -> Result<Vec<u8>, ContractError> {
    let payload =
        serde_json::to_vec(value).map_err(|error| ContractError::Json(error.to_string()))?;
    let len = u32::try_from(payload.len()).map_err(|_| ContractError::PayloadTooLarge)?;
    let mut record = Vec::with_capacity(12 + payload.len());
    record.extend_from_slice(&CONTRACT_MAGIC);
    record.extend_from_slice(&CONTRACT_FORMAT_VERSION.to_le_bytes());
    record.extend_from_slice(&(kind as u16).to_le_bytes());
    record.extend_from_slice(&len.to_le_bytes());
    record.extend_from_slice(&payload);
    Ok(record)
}

/// Format bytes as assembler `.byte` directives with at most 16 bytes per line.
#[must_use]
pub fn format_asm_bytes(bytes: &[u8]) -> String {
    bytes
        .chunks(16)
        .map(|line| {
            let values = line
                .iter()
                .map(|byte| format!("0x{byte:02x}"))
                .collect::<Vec<_>>()
                .join(", ");
            format!(".byte {values}")
        })
        .collect::<Vec<_>>()
        .join("\n")
}

/// Decode concatenated records into a deterministically ordered package contract.
///
/// # Errors
///
/// Returns an error for malformed framing, unsupported versions or kinds, or invalid JSON.
pub fn decode_contract_section(bytes: &[u8]) -> Result<PackageContract, ContractError> {
    let mut contract = PackageContract {
        format_version: CONTRACT_FORMAT_VERSION,
        ..PackageContract::default()
    };
    let mut offset = 0;
    while offset < bytes.len() {
        let header = bytes
            .get(offset..offset + 12)
            .ok_or(ContractError::Truncated)?;
        if header[..4] != CONTRACT_MAGIC {
            return Err(ContractError::BadMagic);
        }
        let version = u16::from_le_bytes([header[4], header[5]]);
        if version != CONTRACT_FORMAT_VERSION {
            return Err(ContractError::UnsupportedVersion(version));
        }
        let kind = u16::from_le_bytes([header[6], header[7]]);
        let len = u32::from_le_bytes([header[8], header[9], header[10], header[11]]) as usize;
        let start = offset + 12;
        let end = start.checked_add(len).ok_or(ContractError::Truncated)?;
        let payload = bytes.get(start..end).ok_or(ContractError::Truncated)?;
        let json = core::str::from_utf8(payload).map_err(|_| ContractError::InvalidUtf8)?;
        match kind {
            1 => contract.settings.push(parse(json)?),
            2 => contract.messages.push(parse(json)?),
            3 => contract.telemetry.push(parse(json)?),
            4 => contract.events.push(parse(json)?),
            5 => contract.inputs.push(parse(json)?),
            6 => {
                let package: PackageContract = parse(json)?;
                contract.package_name = package.package_name;
            }
            other => return Err(ContractError::UnknownKind(other)),
        }
        offset = end;
    }
    contract
        .settings
        .sort_by(|a, b| a.type_name.cmp(&b.type_name));
    contract
        .messages
        .sort_by(|a, b| a.id.cmp(&b.id).then_with(|| a.type_name.cmp(&b.type_name)));
    contract
        .telemetry
        .sort_by(|a, b| a.type_name.cmp(&b.type_name));
    contract
        .events
        .sort_by(|a, b| a.type_name.cmp(&b.type_name));
    contract
        .inputs
        .sort_by(|a, b| a.type_name.cmp(&b.type_name));
    contract.digest = digest(&contract)?;
    Ok(contract)
}

fn parse<T: for<'de> Deserialize<'de>>(json: &str) -> Result<T, ContractError> {
    serde_json::from_str(json).map_err(|error| ContractError::Json(error.to_string()))
}

fn digest(contract: &PackageContract) -> Result<String, ContractError> {
    let mut canonical = contract.clone();
    canonical.digest.clear();
    let bytes =
        serde_json::to_vec(&canonical).map_err(|error| ContractError::Json(error.to_string()))?;
    let hash = bytes.iter().fold(0xcbf2_9ce4_8422_2325_u64, |hash, byte| {
        (hash ^ u64::from(*byte)).wrapping_mul(0x0100_0000_01b3)
    });
    Ok(format!("{hash:016x}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn records_round_trip_and_digest_ignores_record_order() {
        let alpha = SettingsContract {
            type_name: "Alpha".into(),
            signature: 2,
            byte_len: 4,
            preview: false,
            fields: vec![],
        };
        let zeta = SettingsContract {
            type_name: "Zeta".into(),
            signature: 1,
            byte_len: 2,
            preview: true,
            fields: vec![],
        };
        let a = encode_contract_record(ContractRecordKind::Settings, &alpha).unwrap();
        let z = encode_contract_record(ContractRecordKind::Settings, &zeta).unwrap();
        let one = [a.as_slice(), z.as_slice()].concat();
        let two = [z.as_slice(), a.as_slice()].concat();
        let decoded = decode_contract_section(&one).unwrap();
        assert_eq!(
            decoded
                .settings
                .iter()
                .map(|item| item.type_name.as_str())
                .collect::<Vec<_>>(),
            ["Alpha", "Zeta"]
        );
        assert_eq!(decoded, decode_contract_section(&two).unwrap());
    }

    #[test]
    fn assembler_bytes_are_wrapped_at_sixteen() {
        assert_eq!(
            format_asm_bytes(&(0..18).collect::<Vec<_>>()),
            ".byte 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f\n.byte 0x10, 0x11"
        );
        assert_eq!(format_asm_bytes(&[]), "");
    }

    #[test]
    fn malformed_records_are_rejected() {
        assert_eq!(
            decode_contract_section(b"bad"),
            Err(ContractError::Truncated)
        );
        let mut bad = encode_contract_record(
            ContractRecordKind::Settings,
            &SettingsContract {
                type_name: "T".into(),
                signature: 0,
                byte_len: 0,
                preview: false,
                fields: vec![],
            },
        )
        .unwrap();
        bad[0] = 0;
        assert_eq!(decode_contract_section(&bad), Err(ContractError::BadMagic));
        bad[0..4].copy_from_slice(&CONTRACT_MAGIC);
        bad[4..6].copy_from_slice(&2_u16.to_le_bytes());
        assert_eq!(
            decode_contract_section(&bad),
            Err(ContractError::UnsupportedVersion(2))
        );
        bad[4..6].copy_from_slice(&1_u16.to_le_bytes());
        bad[6..8].copy_from_slice(&99_u16.to_le_bytes());
        assert_eq!(
            decode_contract_section(&bad),
            Err(ContractError::UnknownKind(99))
        );
        let mut utf8 = encode_contract_record(
            ContractRecordKind::Settings,
            &SettingsContract {
                type_name: "T".into(),
                signature: 0,
                byte_len: 0,
                preview: false,
                fields: vec![],
            },
        )
        .unwrap();
        *utf8.last_mut().unwrap() = 0xff;
        assert_eq!(
            decode_contract_section(&utf8),
            Err(ContractError::InvalidUtf8)
        );
        let invalid_json = [
            CONTRACT_MAGIC.as_slice(),
            &CONTRACT_FORMAT_VERSION.to_le_bytes(),
            &(ContractRecordKind::Settings as u16).to_le_bytes(),
            &1_u32.to_le_bytes(),
            b"{".as_slice(),
        ]
        .concat();
        assert!(matches!(
            decode_contract_section(&invalid_json),
            Err(ContractError::Json(_))
        ));
        assert_eq!(
            decode_contract_section(
                &[
                    CONTRACT_MAGIC.as_slice(),
                    &1_u16.to_le_bytes(),
                    &1_u16.to_le_bytes(),
                    &8_u32.to_le_bytes()
                ]
                .concat()
            ),
            Err(ContractError::Truncated)
        );
    }
}
