use serde::{Deserialize, Serialize};

/// Schema revision understood by this crate.
pub const UI_SCHEMA_VERSION: u32 = 1;

/// Byte order of multibyte fields.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Copy, Eq)]
#[serde(deny_unknown_fields)]
pub enum Endianness {
    /// Most significant byte first.
    Big,
    /// Least significant byte first.
    Little,
}

/// Encoding of one payload field.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum WireType {
    /// Canonical boolean byte, zero or one.
    Bool,
    /// Unsigned byte.
    U8,
    /// Signed byte.
    I8,
    /// Unsigned 16-bit integer.
    U16,
    /// Signed 16-bit integer.
    I16,
    /// Unsigned 32-bit integer.
    U32,
    /// Signed 32-bit integer.
    I32,
    /// IEEE-754 single-precision value.
    F32,
    /// Signed 16-bit integer divided by the scale.
    ScaledI16 {
        /// Positive finite divisor for the stored integer.
        scale: f64,
    },
    /// Signed 32-bit integer divided by the scale.
    ScaledI32 {
        /// Positive finite divisor for the stored integer.
        scale: f64,
    },
    /// One-byte discriminant in `0..variants.len()`.
    Enum {
        /// Distinct alternatives indexed by wire value.
        variants: Vec<EnumVariant>,
    },
}

impl WireType {
    /// Width in bytes.
    #[must_use]
    pub const fn byte_len(&self) -> usize {
        match self {
            Self::Bool | Self::U8 | Self::I8 | Self::Enum { .. } => 1,
            Self::U16 | Self::I16 | Self::ScaledI16 { .. } => 2,
            Self::U32 | Self::I32 | Self::F32 | Self::ScaledI32 { .. } => 4,
        }
    }
    /// Whether this field represents a number.
    #[must_use]
    pub const fn is_numeric(&self) -> bool {
        match self {
            Self::Bool | Self::Enum { .. } => false,
            Self::U8
            | Self::I8
            | Self::U16
            | Self::I16
            | Self::U32
            | Self::I32
            | Self::F32
            | Self::ScaledI16 { .. }
            | Self::ScaledI32 { .. } => true,
        }
    }
    /// Whether this field represents a boolean.
    #[must_use]
    pub const fn is_bool(&self) -> bool {
        match self {
            Self::Bool => true,
            Self::U8
            | Self::I8
            | Self::U16
            | Self::I16
            | Self::U32
            | Self::I32
            | Self::F32
            | Self::ScaledI16 { .. }
            | Self::ScaledI32 { .. }
            | Self::Enum { .. } => false,
        }
    }
    /// Whether this field represents a choice.
    #[must_use]
    pub const fn is_enum(&self) -> bool {
        match self {
            Self::Bool
            | Self::U8
            | Self::I8
            | Self::U16
            | Self::I16
            | Self::U32
            | Self::I32
            | Self::F32
            | Self::ScaledI16 { .. }
            | Self::ScaledI32 { .. } => false,
            Self::Enum { .. } => true,
        }
    }
}

/// One selectable wire value.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EnumVariant {
    /// Wire discriminant.
    pub value: u8,
    /// Stable ASCII identifier.
    pub id: String,
    /// Display label.
    pub label: String,
}

/// Finite increasing bounds with an optional positive increment.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Copy)]
#[serde(deny_unknown_fields)]
pub struct NumericRange {
    /// Inclusive lower bound.
    pub min: f64,
    /// Inclusive upper bound.
    pub max: f64,
    /// Increment in decoded units.
    pub step: Option<f64>,
}

/// Decoded configuration default.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Copy)]
#[serde(deny_unknown_fields)]
pub enum FieldDefault {
    /// Boolean state.
    Bool(bool),
    /// Unscaled integer.
    Int(i64),
    /// Floating-point or scaled value.
    Float(f64),
    /// Declared discriminant.
    Enum(u8),
}

/// Writable setting.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ConfigField {
    /// Stable ASCII identifier.
    pub id: String,
    /// Display label.
    pub label: String,
    /// Encoding in the payload.
    pub wire_type: WireType,
    /// Byte offset after the command byte.
    pub offset: usize,
    /// Displayed unit.
    pub unit: Option<String>,
    /// Bounds in decoded units.
    pub range: Option<NumericRange>,
    /// Initial decoded value.
    pub default_value: Option<FieldDefault>,
    /// Explanatory text.
    pub help: Option<String>,
}

/// Telemetry sample.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RealtimeField {
    /// Stable ASCII identifier.
    pub id: String,
    /// Display label.
    pub label: String,
    /// Encoding in the payload.
    pub wire_type: WireType,
    /// Byte offset after the command byte.
    pub offset: usize,
    /// Displayed unit.
    pub unit: Option<String>,
    /// Bounds in decoded units.
    pub range: Option<NumericRange>,
    /// Displayed fractional digits.
    pub decimals: Option<u8>,
}

/// Configuration commands and payload.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ConfigProtocol {
    /// Configuration request command.
    pub read_command_id: u8,
    /// Configuration update command.
    pub write_command_id: u8,
    /// Byte order for multibyte values.
    pub endianness: Endianness,
    /// Payload size in bytes excluding the command byte.
    pub payload_len: usize,
    /// Fields in presentation order.
    pub fields: Vec<ConfigField>,
}

/// Polled telemetry payload.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RealtimeProtocol {
    /// Telemetry request command.
    pub command_id: u8,
    /// Milliseconds between requests, from 20 through 60,000.
    pub poll_interval_ms: u16,
    /// Byte order for multibyte values.
    pub endianness: Endianness,
    /// Payload size in bytes excluding the command byte.
    pub payload_len: usize,
    /// Fields in presentation order.
    pub fields: Vec<RealtimeField>,
}

/// Application protocol.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProtocolSpec {
    /// Optional application signature bytes.
    pub app_magic: Option<Vec<u8>>,
    /// Configuration layout.
    pub config: Option<ConfigProtocol>,
    /// Telemetry layout.
    pub realtime: Option<RealtimeProtocol>,
}

/// A display element or configuration control.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum UiWidget {
    /// Edit a numeric setting.
    Slider {
        /// Stable ASCII identifier.
        id: String,
        /// Identifier of the bound field.
        field: String,
        /// Display label.
        label: Option<String>,
        /// Inclusive lower bound.
        min: f64,
        /// Inclusive upper bound.
        max: f64,
        /// Increment in decoded units.
        step: f64,
        /// Displayed unit.
        unit: Option<String>,
    },
    /// Edit a boolean setting.
    Toggle {
        /// Stable ASCII identifier.
        id: String,
        /// Identifier of the bound field.
        field: String,
        /// Display label.
        label: Option<String>,
    },
    /// Select a declared alternative.
    Choice {
        /// Stable ASCII identifier.
        id: String,
        /// Identifier of the bound field.
        field: String,
        /// Display label.
        label: Option<String>,
    },
    /// Display a telemetry value.
    Readout {
        /// Stable ASCII identifier.
        id: String,
        /// Identifier of the bound field.
        field: String,
        /// Display label.
        label: Option<String>,
        /// Displayed unit.
        unit: Option<String>,
        /// Displayed fractional digits.
        decimals: Option<u8>,
    },
    /// Display numeric telemetry.
    BarGauge {
        /// Stable ASCII identifier.
        id: String,
        /// Identifier of the bound field.
        field: String,
        /// Display label.
        label: Option<String>,
        /// Inclusive lower bound.
        min: f64,
        /// Inclusive upper bound.
        max: f64,
        /// Warning threshold in displayed units.
        warn_above: Option<f64>,
        /// Displayed unit.
        unit: Option<String>,
    },
    /// Display informational text.
    StatusBanner {
        /// Stable ASCII identifier.
        id: String,
        /// Display title.
        title: String,
        /// Secondary text.
        subtitle: Option<String>,
    },
}

/// A group of widgets.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct UiSection {
    /// Stable ASCII identifier.
    pub id: String,
    /// Display title.
    pub title: String,
    /// Controls in display order.
    pub widgets: Vec<UiWidget>,
}

/// One navigable screen.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct UiScreen {
    /// Stable ASCII identifier.
    pub id: String,
    /// Display title.
    pub title: String,
    /// Groups in display order.
    pub sections: Vec<UiSection>,
}

/// Package presentation and identity.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct UiMetadata {
    /// Stable ASCII package identifier.
    pub package_id: String,
    /// Display title.
    pub title: String,
    /// Package version string.
    pub version: String,
    /// Whether the package requests fullscreen display.
    pub fullscreen: bool,
    /// Optional package summary.
    pub description: Option<String>,
}

/// An unchecked package description.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct UiPackage {
    /// Schema revision, currently [`UI_SCHEMA_VERSION`].
    pub schema_version: u32,
    /// Package identity and display settings.
    pub metadata: UiMetadata,
    /// Wire layouts for widget bindings.
    pub protocol: ProtocolSpec,
    /// Screens in navigation order.
    pub screens: Vec<UiScreen>,
}

/// Supplies the configuration layout for a Rust type.
pub trait ConfigUiSchema {
    /// Build the configuration protocol.
    fn config_protocol() -> ConfigProtocol;
}

/// Supplies the telemetry layout for a Rust type.
pub trait RealtimeUiSchema {
    /// Build the telemetry protocol.
    fn realtime_protocol() -> RealtimeProtocol;
}
