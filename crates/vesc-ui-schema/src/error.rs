use std::{error::Error, fmt};

/// A violated package invariant. String payloads identify the offending element.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SchemaError {
    /// Unsupported schema version.
    UnsupportedVersion(u32),
    /// Invalid ASCII identifier.
    InvalidIdentifier(String),
    /// Blank title or label on an element.
    EmptyText(String),
    /// Package has no screens.
    EmptyScreens,
    /// Screen has no sections.
    EmptySections(String),
    /// Section has no widgets.
    EmptyWidgets(String),
    /// Duplicate screen ID.
    DuplicateScreen(String),
    /// Duplicate section ID within screen.
    DuplicateSection(String),
    /// Duplicate widget ID.
    DuplicateWidget(String),
    /// Duplicate configuration field.
    DuplicateConfigField(String),
    /// Duplicate telemetry field.
    DuplicateRealtimeField(String),
    /// Conflicting command ID.
    CommandCollision(u8),
    /// Polling interval outside 20 through 60000 ms.
    InvalidPollInterval(u16),
    /// Field exceeds payload.
    FieldOutOfBounds(String),
    /// Overlapping fields.
    OverlappingFields(String, String),
    /// Invalid scale on an element.
    InvalidScale(String),
    /// Expected 1 through 255 variants on an element.
    InvalidEnumSize(String),
    /// Duplicate discriminant on an element.
    DuplicateEnumValue(String),
    /// Duplicate variant ID.
    DuplicateEnumId(String),
    /// Discriminant outside variant count on an element.
    InvalidEnumValue(String),
    /// Invalid bounds or increment on an element.
    InvalidRange(String),
    /// Invalid default on an element.
    InvalidDefault(String),
    /// Unknown configuration field.
    UnknownConfigField(String),
    /// Unknown telemetry field.
    UnknownRealtimeField(String),
    /// Incompatible field type for widget.
    IncompatibleBinding(String),
    /// Slider exceeds field bounds.
    SliderOutOfRange(String),
    /// Invalid warning threshold on an element.
    InvalidWarning(String),
}

impl fmt::Display for SchemaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnsupportedVersion(value) => write!(f, "Unsupported schema version: {value:?}"),
            Self::InvalidIdentifier(value) => write!(f, "Invalid ASCII identifier: {value:?}"),
            Self::EmptyText(value) => write!(f, "Blank title or label on: {value:?}"),
            Self::EmptyScreens => f.write_str("Package has no screens"),
            Self::EmptySections(value) => write!(f, "Screen has no sections: {value:?}"),
            Self::EmptyWidgets(value) => write!(f, "Section has no widgets: {value:?}"),
            Self::DuplicateScreen(value) => write!(f, "Duplicate screen ID: {value:?}"),
            Self::DuplicateSection(value) => {
                write!(f, "Duplicate section ID within screen: {value:?}")
            }
            Self::DuplicateWidget(value) => write!(f, "Duplicate widget ID: {value:?}"),
            Self::DuplicateConfigField(value) => {
                write!(f, "Duplicate configuration field: {value:?}")
            }
            Self::DuplicateRealtimeField(value) => {
                write!(f, "Duplicate telemetry field: {value:?}")
            }
            Self::CommandCollision(value) => write!(f, "Conflicting command ID: {value:?}"),
            Self::InvalidPollInterval(value) => {
                write!(f, "Polling interval outside 20 through 60000 ms: {value:?}")
            }
            Self::FieldOutOfBounds(value) => write!(f, "Field exceeds payload: {value:?}"),
            Self::OverlappingFields(a, b) => write!(f, "Overlapping fields: {a} and {b}"),
            Self::InvalidScale(value) => write!(f, "Invalid scale on: {value:?}"),
            Self::InvalidEnumSize(value) => {
                write!(f, "Expected 1 through 255 variants on: {value:?}")
            }
            Self::DuplicateEnumValue(value) => write!(f, "Duplicate discriminant on: {value:?}"),
            Self::DuplicateEnumId(value) => write!(f, "Duplicate variant ID: {value:?}"),
            Self::InvalidEnumValue(value) => {
                write!(f, "Discriminant outside variant count on: {value:?}")
            }
            Self::InvalidRange(value) => write!(f, "Invalid bounds or increment on: {value:?}"),
            Self::InvalidDefault(value) => write!(f, "Invalid default on: {value:?}"),
            Self::UnknownConfigField(value) => write!(f, "Unknown configuration field: {value:?}"),
            Self::UnknownRealtimeField(value) => write!(f, "Unknown telemetry field: {value:?}"),
            Self::IncompatibleBinding(value) => {
                write!(f, "Incompatible field type for widget: {value:?}")
            }
            Self::SliderOutOfRange(value) => write!(f, "Slider exceeds field bounds: {value:?}"),
            Self::InvalidWarning(value) => write!(f, "Invalid warning threshold on: {value:?}"),
        }
    }
}
impl Error for SchemaError {}

/// Failure to decode or validate a JSON package.
#[derive(Debug)]
pub enum SchemaLoadError {
    /// JSON syntax or shape error.
    Json(serde_json::Error),
    /// Decoded package violates an invariant.
    Validation(SchemaError),
}
impl fmt::Display for SchemaLoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Json(e) => write!(f, "Invalid package JSON: {e}"),
            Self::Validation(e) => write!(f, "Invalid package: {e}"),
        }
    }
}
impl Error for SchemaLoadError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Json(e) => Some(e),
            Self::Validation(e) => Some(e),
        }
    }
}
