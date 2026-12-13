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
mod managed;
#[cfg(not(target_arch = "arm"))]
mod preview;
mod storage;
pub use config::{
    ConfigChoice, ConfigError, ConfigField, ConfigKind, ConfigValue, Settings, VescChoice,
    VescConfig,
};
pub use managed::{FlushPermission, ManagedStorage, ManagedStorageError};
#[cfg(not(target_arch = "arm"))]
pub use preview::run_settings_preview_cli;
pub use storage::SettingsStorageError;
