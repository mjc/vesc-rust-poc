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

pub mod appconf;
mod ble;
pub mod discovery;
pub mod error;
mod hex;
pub mod profile;
mod serial;
pub mod session;
pub mod target;
pub mod uart;

pub use appconf::{
    APPCONF_DOCUMENT_SCHEMA_VERSION, AppConfClientError, AppConfExportDocument, AppConfProvenance,
    AppConfTransport, AppConfWritePolicy, AppConfWriteReport, DEFAULT_APPCONF_TIMEOUT,
    detect_appconf_schema, export_appconf, patch_appconf_fields, read_appconf,
    read_appconf_default, verify_durable_persistence_after_reboot, write_appconf_image,
};
pub use discovery::{DiscoveredDevice, DiscoveryTransport, discover_devices};
pub use error::{AppDataExchangeError, AppDataReply, VescClientError, VescClientFailure};
pub use profile::{
    DeviceProfile, MAX_PROFILE_NAME_LEN, PROFILE_SCHEMA_VERSION, PROFILES_PATH_ENV, ProfileError,
    ProfileId, ProfileName, ProfileRoute, ProfileStore, format_controller_uuid,
    parse_controller_uuid,
};
pub use session::{
    COMM_CUSTOM_APP_DATA, COMM_FORWARD_CAN, COMM_FW_VERSION, COMM_GET_APPCONF,
    COMM_GET_APPCONF_DEFAULT, COMM_GET_CUSTOM_CONFIG, COMM_GET_QML_UI_APP,
    COMM_GET_VALUES_SETUP_SELECTIVE, COMM_LISP_ERASE_CODE, COMM_LISP_GET_STATS,
    COMM_LISP_SET_RUNNING, COMM_LISP_WRITE_CODE, COMM_PING_CAN, COMM_QMLUI_ERASE, COMM_QMLUI_WRITE,
    COMM_REBOOT, COMM_SET_APPCONF, COMM_SET_APPCONF_NO_STORE, FirmwareVersion, FirmwareVersionInfo,
    HardwareType, LispStatsReport, RetryOutcome, VescSession, open_vesc_session,
    open_vesc_session_with_status, parse_simple_ack, retry_unless_fatal,
};
#[cfg(feature = "cli")]
pub use target::DeviceArgs;
pub use target::{BleSelector, DeviceTarget, LoopbackTarget};
pub use uart::{
    PacketDecodeError, PacketDecoder, PacketEncodeError, build_command_packet, crc16, encode_packet,
};
pub use vesc_protocol::appconf::{
    AppConfError, AppConfFieldValue, AppConfImage, AppConfImuAhrs, AppConfNoWriteReason,
    AppConfSchemaVersion, AppConfWriteMode, AppConfWriteOutcome, DurablePersistenceProof,
};
pub use vesc_protocol::can::{CanNodeId, CanRoute};

#[cfg(test)]
mod tests;
