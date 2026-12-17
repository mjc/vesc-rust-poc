//! Generate VESC package assets from a validated layout built with [`vesc_ui!`].
#![deny(clippy::pedantic)]
#![warn(missing_docs)]
#![cfg_attr(
    not(test),
    deny(
        clippy::expect_used,
        clippy::panic,
        clippy::todo,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

mod bundle;
mod docs;
mod js;
mod macros;
mod manifest;
mod qml;
#[cfg(test)]
mod tests;

pub use bundle::{GeneratedFile, GeneratedUiBundle, stage_generated_bundle};
pub use qml_components;
pub use vesc_ui_macros::{ConfigUi, RealtimeUi};
pub use vesc_ui_schema::*;

use std::{fmt, io, path::PathBuf};

/// Failure while rendering or staging UI assets.
#[derive(Debug)]
pub enum CodegenError {
    /// A generated file would escape the asset directory or overwrite a reserved file.
    UnsafePath(PathBuf),
    /// Serialization of a generated asset failed.
    Json(serde_json::Error),
    /// Creating a directory or writing an asset failed.
    Io(io::Error),
}
impl fmt::Display for CodegenError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnsafePath(path) => write!(f, "unsafe UI asset path {}", path.display()),
            Self::Json(e) => write!(f, "failed to serialize UI asset: {e}"),
            Self::Io(e) => write!(f, "failed to stage UI asset: {e}"),
        }
    }
}
impl std::error::Error for CodegenError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::UnsafePath(_) => None,
            Self::Io(e) => Some(e),
            Self::Json(e) => Some(e),
        }
    }
}
impl From<io::Error> for CodegenError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}
impl From<serde_json::Error> for CodegenError {
    fn from(e: serde_json::Error) -> Self {
        Self::Json(e)
    }
}
