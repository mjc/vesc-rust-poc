//! Command-line tool for building, installing, and debugging Rust VESC packages.

mod build;
pub mod build_script;
#[cfg(feature = "cli")]
mod cli;
mod digest;
mod elf_audit;
/// Decoded `.vescpkg` archive reader and validation types.
pub mod package;
mod package_format;
mod package_wire;
#[cfg(feature = "cli")]
mod size_report;

#[cfg(feature = "cli")]
pub mod deploy;
/// Loopback target and report types.
#[cfg(feature = "cli")]
pub mod loopback;
#[cfg(feature = "cli")]
pub mod package_install;
/// Package install transport implementations and BLE command helpers.
#[cfg(feature = "cli")]
pub mod package_transport;
/// VESC UART packet encoding, decoding, and checksum helpers.
#[cfg(feature = "cli")]
pub mod vesc_uart;

#[cfg(feature = "cli")]
pub use cli::run_args;
#[cfg(feature = "cli")]
pub use cli::run_os_args;
