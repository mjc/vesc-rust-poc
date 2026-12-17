//! App-data protocol types owned by Float Out Boy.
//!
//! These types own the protocol-shaped command IDs and all-data request
//! parsing, while `domain.rs` keeps the semantic payload types and wire helpers.
//!
//! Source anchors for the compatibility surface below are the pinned Refloat
//! cutoff (`17b94a374f01`):
//! - `third_party/float-out-boy/src/main.c:1249-1274` defines the core app-data command IDs.
//! - `third_party/float-out-boy/src/lcm.h:27-33` and `third_party/float-out-boy/src/charging.h:25`
//!   define LCM/charging command IDs.
//! - `third_party/float-out-boy/src/main.c:2459-2463` dispatches `COMMAND_GET_ALLDATA`.
//! - `third_party/float-out-boy/src/main.c:1321-1407` defines the all-data response layout.

/// Float Out Boy app-data package ID; upstream writes literal `101` in
/// `third_party/float-out-boy/src/main.c:1279`, `1326`, `1915`, and `1960`.
pub const FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID: u8 = 101;

vesc_protocol::wire_enum! {
    /// Float Out Boy app-data command IDs.
    ///
    /// The pinned Refloat cutoff defines the core IDs in
    /// `third_party/float-out-boy/src/main.c`, LCM IDs in
    /// `third_party/float-out-boy/src/lcm.h`, and charging state in
    /// `third_party/float-out-boy/src/charging.h`.
    pub enum FloatOutBoyAppDataCommand {
    /// Version/package info.
    Info = 0,
    /// Legacy realtime data request retained for existing clients.
    GetRealtimeData = 1,
    /// Runtime tune without EEPROM write.
    RuntimeTune = 2,
    /// Reset tune defaults without EEPROM write.
    TuneDefaults = 3,
    /// Save config to EEPROM.
    ConfigSave = 4,
    /// Restore config from EEPROM.
    ConfigRestore = 5,
    /// Runtime startup/config change.
    TuneOther = 6,
    /// Booster settings.
    Booster = 8,
    /// Print verbose info.
    PrintInfo = 9,
    /// Legacy compact all-data request retained for existing clients.
    GetAllData = 10,
    /// Testing/tuning experiment command.
    Experiment = 11,
    /// Lock/disable command.
    Lock = 12,
    /// Hand-test mode command.
    HandTest = 13,
    /// Tilt tuning command.
    TuneTilt = 14,
    /// Unified remote input and idle movement command.
    Remote = 15,
    /// Lights-control command.
    LightsControl = 20,
    /// Flywheel toggle command.
    Flywheel = 22,
    /// LCM poll.
    LcmPoll = 24,
    /// LCM light-info request.
    LcmLightInfo = 25,
    /// LCM light-control command.
    LcmLightControl = 26,
    /// LCM device-info request.
    LcmDeviceInfo = 27,
    /// Charging-state command.
    ChargingState = 28,
    /// LCM battery request.
    LcmGetBattery = 29,
    /// Internal realtime data compatibility path.
    RealtimeData = 31,
    /// Internal realtime data compatibility ID list.
    RealtimeDataIds = 32,
    /// Public mask-selected realtime data path.
    RealtimeDataSelected = 33,
    /// Alert list request.
    AlertsList = 35,
    /// Alert control command.
    AlertsControl = 36,
    /// Data recorder request.
    DataRecordRequest = 41,
    /// Data recorder header response.
    DataRecordHeader = 42,
    /// Data recorder sample-data response.
    DataRecordData = 43,
    /// LCM debug command reserved for external debugging.
    LcmDebug = 99,
    }
}

impl FloatOutBoyAppDataCommand {
    /// Return whether this command changes tune/config values.
    #[must_use]
    pub const fn is_tune_command(self) -> bool {
        match self {
            Self::TuneDefaults
            | Self::RuntimeTune
            | Self::TuneTilt
            | Self::TuneOther
            | Self::Booster => true,
            Self::Info
            | Self::GetRealtimeData
            | Self::ConfigSave
            | Self::ConfigRestore
            | Self::PrintInfo
            | Self::GetAllData
            | Self::Experiment
            | Self::Lock
            | Self::HandTest
            | Self::Remote
            | Self::LightsControl
            | Self::Flywheel
            | Self::LcmPoll
            | Self::LcmLightInfo
            | Self::LcmLightControl
            | Self::LcmDeviceInfo
            | Self::ChargingState
            | Self::LcmGetBattery
            | Self::RealtimeData
            | Self::RealtimeDataIds
            | Self::RealtimeDataSelected
            | Self::AlertsList
            | Self::AlertsControl
            | Self::DataRecordRequest
            | Self::DataRecordHeader
            | Self::DataRecordData
            | Self::LcmDebug => false,
        }
    }
}

vescpkg_rs::typed_newtypes! {
    attributes { #[derive(Debug, Clone, Copy, PartialEq, Eq)] }
    /// Float Out Boy all-data request mode byte.
    #[derive(PartialOrd, Ord, Hash)]
    pub struct FloatOutBoyAllDataMode(u8) => from_source_id(source_id), source_id;
    /// Float Out Boy all-data request.
    pub struct FloatOutBoyAllDataRequest(FloatOutBoyAllDataMode) => new(mode), mode;
}

impl FloatOutBoyAllDataMode {
    /// Return whether the mode includes mode 2 extension fields.
    #[must_use]
    pub const fn includes_mode2(self) -> bool {
        self.source_id() >= 2
    }

    /// Return whether the mode includes mode 3 extension fields.
    #[must_use]
    pub const fn includes_mode3(self) -> bool {
        self.source_id() >= 3
    }

    /// Return whether the mode includes mode 4 extension fields.
    #[must_use]
    pub const fn includes_mode4(self) -> bool {
        self.source_id() >= 4
    }
}

impl FloatOutBoyAllDataRequest {
    /// Parse the payload after a validated package and command header.
    #[must_use]
    pub fn parse_payload(payload: &[u8]) -> Option<Self> {
        let &[mode] = payload else { return None };
        Some(Self::new(FloatOutBoyAllDataMode::from_source_id(mode)))
    }
}

#[cfg(test)]
mod tests;
