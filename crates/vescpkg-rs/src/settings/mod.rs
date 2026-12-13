//! Typed VESC firmware settings and persistence.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

mod keys;
mod read;
#[cfg(test)]
mod tests;
mod write;

pub use keys::{FirmwareFloatSetting, FirmwareIntSetting, SettingsError};
pub use read::FirmwareSettings;
pub use write::SettingsMut;

mod config;
mod storage;
pub use config::{ConfigError, Settings, VescConfig};
pub use storage::SettingsStorageError;
