//! Reusable host VESC client, device discovery, target selection, and UART framing primitives.

#![deny(clippy::pedantic)]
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

mod ble;
pub mod discovery;
pub mod error;
mod serial;
pub mod session;
pub mod target;
pub mod uart;

pub use discovery::{DiscoveredDevice, DiscoveryTransport, discover_devices};
pub use error::{AppDataExchangeError, AppDataReply, VescClientError, VescClientFailure};
pub use session::{
    FirmwareVersion, FirmwareVersionInfo, HardwareType, LispStatsReport, VescSession,
    open_vesc_session, open_vesc_session_with_status,
};
#[cfg(feature = "cli")]
pub use target::DeviceArgs;
pub use target::{BleSelector, DeviceTarget, LoopbackTarget};
pub use uart::{
    PacketDecodeError, PacketDecoder, PacketEncodeError, build_command_packet, crc16, encode_packet,
};

#[cfg(test)]
mod tests;
