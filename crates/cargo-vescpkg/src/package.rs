use std::collections::HashSet;
use std::fmt;
use std::fs;
use std::io;
use std::path::Path;

pub use crate::digest::sha256_hex;
use crate::package_wire::{PackageField, WireError, parse_vescpkg};

/// Rendering mode for an embedded QML App UI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum QmlAppUiMode {
    Embedded,
    Fullscreen,
}

impl QmlAppUiMode {
    pub(crate) const fn is_fullscreen(self) -> bool {
        match self {
            Self::Embedded => false,
            Self::Fullscreen => true,
        }
    }
}

/// Embedded QML App UI source and rendering mode.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct QmlAppUi {
    pub(crate) source: String,
    pub(crate) mode: QmlAppUiMode,
}

impl QmlAppUi {
    /// Embedded QML App UI source text.
    #[must_use]
    pub fn source(&self) -> &str {
        &self.source
    }

    /// Whether the embedded QML App UI runs fullscreen.
    #[must_use]
    pub const fn is_fullscreen(&self) -> bool {
        self.mode.is_fullscreen()
    }
}

/// A decoded VESC package ready for installation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Package {
    /// Package display name.
    pub name: String,
    /// Rendered HTML description.
    pub description: String,
    /// Original Markdown description.
    pub description_md: String,
    /// Packed Lisp source and imported native payloads.
    pub lisp_data: Vec<u8>,
    /// Embedded QML App UI, if the package provides one.
    pub qml_app_ui: Option<QmlAppUi>,
}

#[derive(Debug)]
struct PackageDecoder {
    package: Package,
    qml_source: Option<String>,
    qml_mode: QmlAppUiMode,
    seen_keys: HashSet<String>,
}

impl PackageDecoder {
    #[must_use]
    fn new() -> Self {
        Self {
            package: Package {
                name: String::new(),
                description: String::new(),
                description_md: String::new(),
                lisp_data: Vec::new(),
                qml_app_ui: None,
            },
            qml_source: None,
            qml_mode: QmlAppUiMode::Embedded,
            seen_keys: HashSet::new(),
        }
    }

    fn apply(mut self, field: PackageField) -> Result<Self, PackageError> {
        let PackageField { key, value } = field;

        if !self.seen_keys.insert(key.clone()) {
            return Err(PackageError::InvalidField(format!(
                "duplicate .vescpkg field `{key}`"
            )));
        }

        match key.as_str() {
            "name" => self.package.name = decode_text(value)?,
            "description" => self.package.description = decode_text(value)?,
            "description_md" => self.package.description_md = decode_text(value)?,
            "lispData" => self.package.lisp_data = value,
            "qmlFile" => self.qml_source = Some(decode_text(value)?),
            "qmlIsFullscreen" => {
                self.qml_mode = match value.as_slice() {
                    [0] => QmlAppUiMode::Embedded,
                    [1] => QmlAppUiMode::Fullscreen,
                    _ => {
                        return Err(PackageError::InvalidField(
                            "qmlIsFullscreen must contain exactly one mode byte (0 or 1)"
                                .to_owned(),
                        ));
                    }
                };
            }
            _ => {}
        }

        Ok(self)
    }

    fn into_package(self) -> Result<Package, PackageError> {
        let Self {
            package,
            qml_source,
            qml_mode,
            seen_keys: _,
        } = self;
        let package = Package {
            qml_app_ui: qml_source
                .filter(|source| !source.is_empty())
                .map(|source| QmlAppUi {
                    source,
                    mode: qml_mode,
                }),
            ..package
        };

        package.validate_for_install()?;
        Ok(package)
    }
}

/// Errors encountered while reading or validating a `.vescpkg` archive.
#[derive(Debug)]
pub enum PackageError {
    /// Underlying filesystem error.
    Io(io::Error),
    /// Compressed archive framing or field parsing error.
    Wire(WireError),
    /// Decoded package failed installability validation.
    InvalidPackage(&'static str),
    /// A package field has an invalid value or is repeated.
    InvalidField(String),
}

impl fmt::Display for PackageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(error) => write!(f, "io error: {error}"),
            Self::Wire(error) => error.fmt(f),
            Self::InvalidPackage(reason) => write!(f, "invalid VESC package: {reason}"),
            Self::InvalidField(reason) => write!(f, "invalid VESC package field: {reason}"),
        }
    }
}

impl std::error::Error for PackageError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(error) => Some(error),
            Self::Wire(error) => Some(error),
            Self::InvalidPackage(_) | Self::InvalidField(_) => None,
        }
    }
}

impl From<io::Error> for PackageError {
    fn from(error: io::Error) -> Self {
        Self::Io(error)
    }
}

impl From<WireError> for PackageError {
    fn from(error: WireError) -> Self {
        Self::Wire(error)
    }
}

impl Package {
    /// Read and decode a package file.
    ///
    /// # Errors
    ///
    /// Returns an error when the file cannot be read or contains invalid package data.
    pub fn read(path: impl AsRef<Path>) -> Result<Self, PackageError> {
        Self::from_bytes(&fs::read(path)?)
    }

    /// Decode package bytes.
    ///
    /// # Errors
    ///
    /// Returns an error when the bytes do not contain a valid VESC package.
    pub fn from_bytes(data: &[u8]) -> Result<Self, PackageError> {
        parse_vescpkg(data)?
            .into_iter()
            .try_fold(PackageDecoder::new(), PackageDecoder::apply)?
            .into_package()
    }

    pub(crate) fn validate_for_install(&self) -> Result<(), PackageError> {
        (!self.lisp_data.is_empty() || self.qml_app_ui.is_some())
            .then_some(())
            .ok_or(PackageError::InvalidPackage(
                "package has no Lisp or QML payload",
            ))
    }
}

fn decode_text(bytes: Vec<u8>) -> Result<String, PackageError> {
    String::from_utf8(bytes)
        .map_err(|_| PackageError::InvalidPackage("text field is not valid UTF-8"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::package_wire::PackageField;
    use flate2::{Compression, write::ZlibEncoder};
    use std::io::Write;

    fn package_bytes(fields: &[(&str, &[u8])]) -> Vec<u8> {
        let mut raw = b"VESC Packet\0".to_vec();
        for (key, value) in fields {
            raw.extend_from_slice(key.as_bytes());
            raw.push(0);
            raw.extend_from_slice(
                &i32::try_from(value.len())
                    .expect("test field length fits wire format")
                    .to_be_bytes(),
            );
            raw.extend_from_slice(value);
        }
        let mut encoder = ZlibEncoder::new(Vec::new(), Compression::default());
        encoder.write_all(&raw).expect("compress test package");
        let compressed = encoder.finish().expect("finish test package");
        let mut bytes = u32::try_from(raw.len())
            .expect("test package length fits wire format")
            .to_be_bytes()
            .to_vec();
        bytes.extend(compressed);
        bytes
    }

    #[test]
    fn decoder_keeps_qml_mode_when_seen_before_source() {
        let package = [
            PackageField {
                key: "name".to_owned(),
                value: b"Float Out Boy".to_vec(),
            },
            PackageField {
                key: "qmlIsFullscreen".to_owned(),
                value: vec![1],
            },
            PackageField {
                key: "qmlFile".to_owned(),
                value: b"Item {}".to_vec(),
            },
        ]
        .into_iter()
        .try_fold(PackageDecoder::new(), PackageDecoder::apply)
        .and_then(PackageDecoder::into_package)
        .expect("valid package");

        assert_eq!(
            package.qml_app_ui,
            Some(QmlAppUi {
                source: "Item {}".to_owned(),
                mode: QmlAppUiMode::Fullscreen,
            })
        );
    }

    #[test]
    fn decoder_rejects_duplicate_fields() {
        let decoder = PackageDecoder::new()
            .apply(PackageField {
                key: "name".to_owned(),
                value: b"first".to_vec(),
            })
            .expect("first field");
        let error = decoder
            .apply(PackageField {
                key: "name".to_owned(),
                value: b"second".to_vec(),
            })
            .expect_err("duplicate field");

        assert!(
            error
                .to_string()
                .contains("duplicate .vescpkg field `name`")
        );
        assert!(
            Package::from_bytes(&package_bytes(&[
                ("name", b"first"),
                ("name", b"second"),
                ("lispData", b"payload"),
            ]))
            .is_err()
        );
    }

    #[test]
    fn decoder_rejects_invalid_qml_fullscreen_mode_bytes() {
        let error = PackageDecoder::new()
            .apply(PackageField {
                key: "qmlIsFullscreen".to_owned(),
                value: vec![2],
            })
            .expect_err("undefined mode byte");

        assert!(error.to_string().contains("mode byte (0 or 1)"));
        assert!(
            Package::from_bytes(&package_bytes(&[
                ("qmlFile", b"Item {}"),
                ("qmlIsFullscreen", &[2]),
            ]))
            .is_err()
        );
    }

    #[test]
    fn rejects_a_package_with_no_meaningful_fields() {
        let raw = b"VESC Packet\0";
        let mut encoder = ZlibEncoder::new(Vec::new(), Compression::default());
        encoder.write_all(raw).expect("compress package");
        let mut bytes = u32::try_from(raw.len())
            .expect("package field length fits VESC wire field")
            .to_be_bytes()
            .to_vec();
        bytes.extend(encoder.finish().expect("finish package"));

        assert!(matches!(
            Package::from_bytes(&bytes),
            Err(PackageError::InvalidPackage(
                "package has no Lisp or QML payload"
            ))
        ));
    }

    #[test]
    fn rejects_metadata_without_an_installable_payload() {
        let package = Package {
            name: "metadata only".to_owned(),
            description: "no code".to_owned(),
            description_md: String::new(),
            lisp_data: Vec::new(),
            qml_app_ui: None,
        };

        assert!(matches!(
            package.validate_for_install(),
            Err(PackageError::InvalidPackage(
                "package has no Lisp or QML payload"
            ))
        ));
    }
}
