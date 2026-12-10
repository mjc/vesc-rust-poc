//! Command-line tool for building, installing, and debugging Rust VESC packages.

mod ble_discovery;
mod build;
mod cli;
mod elf_audit;
mod package;
mod package_format;
mod package_wire;
mod size_report;

pub mod deploy;
/// Loopback target and report types.
pub mod loopback;
pub mod package_install;
/// Package install transport implementations and BLE command helpers.
pub mod package_transport;
/// VESC UART packet encoding, decoding, and checksum helpers.
pub mod vesc_uart;

pub use cli::run_args;
