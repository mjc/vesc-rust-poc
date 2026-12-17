//! Capability-aware safe subsystem constructors.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use crate::{
    AdvancedFoc, CanBus, FirmwareInputs, FirmwareSettings, FocAudio, Nvm, NvmCapacity, Uart,
};
use vescpkg_rs_sys::{AbiError, Stm32AbiRevision, VescIfCapabilities, VescIfPresence};

/// Observed firmware capabilities used to construct safe subsystem handles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareCapabilities {
    inner: VescIfCapabilities,
}

impl FirmwareCapabilities {
    /// Inspect the active firmware ABI capabilities for the current execution target.
    ///
    /// On STM32 ARM targets this snapshots [`vescpkg_rs_sys::VescIfAbi::FIELD_COUNT`]
    /// slots from `VESC_IF` assuming firmware zero-pads its `.vesc_if` region;
    /// for custom or truncated tables with a shorter mapped span, pass a verified
    /// slot count to `vescpkg_rs_sys::raw::vesc_if_presence_from` (or a bounded
    /// word slice to `VescIfPresence::from_words`) before calling [`Self::new`].
    pub(crate) fn current() -> Self {
        #[cfg(all(not(test), target_arch = "arm"))]
        {
            // SAFETY: on VESC ARM targets, `VescIfAbi::BASE_ADDR` points to the
            // live firmware function table of `VescIfAbi::FIELD_COUNT` 32-bit slots.
            let presence = unsafe { crate::ffi::vesc_if_presence() };
            Self::new(presence)
        }
        #[cfg(all(not(test), feature = "test-support", not(target_arch = "arm")))]
        {
            Self::new(crate::test_ffi::presence())
        }
        #[cfg(any(test, all(not(feature = "test-support"), not(target_arch = "arm"))))]
        {
            Self::new(VescIfPresence::empty())
        }
    }

    /// Construct capabilities from one bounded table-presence snapshot.
    #[must_use]
    pub(crate) const fn new(presence: VescIfPresence) -> Self {
        Self {
            inner: VescIfCapabilities::new(presence),
        }
    }

    /// Return the observed slot presence used by this value.
    #[must_use]
    pub const fn presence(self) -> VescIfPresence {
        self.inner.presence()
    }

    /// Return the descriptive revision inferred from observed pointers.
    #[must_use]
    pub fn revision(self) -> Stm32AbiRevision {
        self.inner.revision()
    }

    /// Construct the complete motor telemetry capability after proving that
    /// every required motor read slot is present.
    pub fn motor_telemetry(self) -> Result<crate::FirmwareMotorTelemetry, AbiError> {
        self.inner
            .motor_telemetry()
            .map(|_| crate::FirmwareMotorTelemetry::new())
    }

    /// Construct the complete motor-command capability after proving that
    /// every required motor command slot is present.
    pub fn motor(self) -> Result<crate::FirmwareMotorOutput, AbiError> {
        self.inner
            .motor()
            .map(|_| crate::FirmwareMotorOutput::new())
    }

    /// Construct a CAN handle only when its observed transmit entry exists.
    pub fn can_bus(self) -> Result<CanBus, AbiError> {
        self.inner.can().map(|_| CanBus::new())
    }

    /// Construct an NVM handle only when its observed read entry exists.
    pub fn nvm(self) -> Result<Nvm, AbiError> {
        self.inner.nvm().map(|_| Nvm::new())
    }

    /// Construct a controller input handle only when its required remote-state and timeout
    /// entries exist.
    ///
    /// Individual input operations still report `InputError::Unsupported` for optional
    /// firmware entries such as PPM, backup storage, and shutdown inhibition.
    pub fn inputs(self) -> Result<FirmwareInputs, AbiError> {
        self.inner.inputs().map(|_| FirmwareInputs::new())
    }

    /// Require controller input support for a constructor that cannot operate without it.
    pub fn require_inputs(self) -> Result<FirmwareInputs, AbiError> {
        self.inner.require_inputs().map(|_| FirmwareInputs::new())
    }

    /// Construct NVM with a separately discovered byte capacity.
    pub fn nvm_with_capacity(self, capacity: NvmCapacity) -> Result<Nvm, AbiError> {
        self.inner.nvm().map(|_| Nvm::new().with_capacity(capacity))
    }

    /// Construct an FOC audio handle only when its observed beep entry exists.
    pub fn audio(self) -> Result<FocAudio, AbiError> {
        self.inner.audio().map(|_| FocAudio::new())
    }

    /// Construct a UART handle only when its observed start entry exists.
    pub fn uart(self) -> Result<Uart, AbiError> {
        self.inner.uart().map(|_| Uart::new())
    }

    /// Construct a settings marker only when its observed getter exists.
    pub fn settings(self) -> Result<FirmwareSettings, AbiError> {
        self.inner.settings().map(|_| FirmwareSettings::new())
    }

    /// Construct a typed IMU handle only when every operation exposed by [`crate::Imu`] has a
    /// corresponding observed firmware entry.
    pub fn imu(self) -> Result<crate::FirmwareImu, AbiError> {
        self.inner.imu().map(|_| crate::FirmwareImu::new())
    }

    /// Construct the explicitly unsafe open-loop FOC handle only when every
    /// open-loop operation is present in the observed firmware table.
    pub fn advanced_foc(self) -> Result<AdvancedFoc, AbiError> {
        self.inner.advanced_foc().map(|_| AdvancedFoc::new())
    }

    /// Require CAN for a constructor that cannot operate without it.
    pub fn require_can(self) -> Result<CanBus, AbiError> {
        self.inner.require_can().map(|_| CanBus::new())
    }

    /// Require settings for a constructor that cannot operate without it.
    pub fn require_settings(self) -> Result<FirmwareSettings, AbiError> {
        self.inner
            .require_settings()
            .map(|_| FirmwareSettings::new())
    }

    #[cfg(feature = "provisional-bulk-eeprom")]
    pub(crate) fn has_provisional_bulk_eeprom_slot(self) -> bool {
        self.presence()
            .contains(vescpkg_rs_sys::VescIfAbi::STORE_EEPROM_VARS)
    }

    /// Return whether firmware exposes the opt-in provisional bulk custom-EEPROM
    /// write slot and passes the firmware-version gate (`7.0`).
    ///
    /// Tracks unmerged upstream `mjc/bldc#31`; disabled by default unless the
    /// `provisional-bulk-eeprom` Cargo feature is enabled.
    #[must_use]
    pub fn has_bulk_custom_eeprom(self) -> bool {
        #[cfg(feature = "provisional-bulk-eeprom")]
        {
            self.has_provisional_bulk_eeprom_slot()
                && crate::eeprom::provisional_bulk_eeprom_permitted()
        }
        #[cfg(not(feature = "provisional-bulk-eeprom"))]
        {
            false
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::NvmCapacity;
    use vescpkg_rs_sys::VescIfAbi;

    #[test]
    fn safe_capability_constructors_follow_observed_presence() {
        let mut words = [0_u32; VescIfAbi::FIELD_COUNT];
        for slot in [
            VescIfAbi::CAN_TRANSMIT_SID,
            VescIfAbi::CAN_TRANSMIT_EID,
            VescIfAbi::CAN_SEND_BUFFER,
            VescIfAbi::CAN_SET_SID_CB,
            VescIfAbi::CAN_SET_EID_CB,
            VescIfAbi::CAN_PING,
            VescIfAbi::CAN_SET_DUTY,
            VescIfAbi::CAN_SET_CURRENT,
            VescIfAbi::CAN_SET_CURRENT_OFF_DELAY,
            VescIfAbi::CAN_SET_CURRENT_BRAKE,
            VescIfAbi::CAN_SET_RPM,
            VescIfAbi::CAN_SET_POS,
            VescIfAbi::CAN_SET_CURRENT_REL,
            VescIfAbi::CAN_SET_CURRENT_REL_OFF_DELAY,
            VescIfAbi::CAN_SET_CURRENT_BRAKE_REL,
            VescIfAbi::CAN_GET_STATUS_MSG_INDEX,
            VescIfAbi::CAN_GET_STATUS_MSG_ID,
            VescIfAbi::CAN_GET_STATUS_MSG_2_INDEX,
            VescIfAbi::CAN_GET_STATUS_MSG_2_ID,
            VescIfAbi::CAN_GET_STATUS_MSG_3_INDEX,
            VescIfAbi::CAN_GET_STATUS_MSG_3_ID,
            VescIfAbi::CAN_GET_STATUS_MSG_4_INDEX,
            VescIfAbi::CAN_GET_STATUS_MSG_4_ID,
            VescIfAbi::CAN_GET_STATUS_MSG_5_INDEX,
            VescIfAbi::CAN_GET_STATUS_MSG_5_ID,
            VescIfAbi::CAN_GET_STATUS_MSG_6_INDEX,
            VescIfAbi::CAN_GET_STATUS_MSG_6_ID,
            VescIfAbi::READ_NVM,
            VescIfAbi::WRITE_NVM,
            VescIfAbi::WIPE_NVM,
            VescIfAbi::GET_REMOTE_STATE,
            VescIfAbi::TIMEOUT_RESET,
            VescIfAbi::TIMEOUT_HAS_TIMEOUT,
            VescIfAbi::TIMEOUT_SECS_SINCE_UPDATE,
        ] {
            words[slot.slot_index()] = 1;
        }
        let capabilities = FirmwareCapabilities::new(VescIfPresence::from_words(&words));

        assert!(capabilities.can_bus().is_ok());
        assert!(capabilities.nvm().is_ok());
        assert!(capabilities.inputs().is_ok());
        let mut remote_only = [0_u32; VescIfAbi::FIELD_COUNT];
        remote_only[VescIfAbi::GET_REMOTE_STATE.slot_index()] = 1;
        assert_eq!(
            FirmwareCapabilities::new(VescIfPresence::from_words(&remote_only))
                .inputs()
                .unwrap_err()
                .slot(),
            VescIfAbi::TIMEOUT_RESET
        );
        assert_eq!(
            capabilities
                .nvm_with_capacity(NvmCapacity::new(32).unwrap())
                .unwrap()
                .capacity()
                .unwrap()
                .get(),
            32
        );
        assert_eq!(capabilities.audio().unwrap_err().capability(), "FOC audio");
        assert_eq!(capabilities.uart().unwrap_err().capability(), "UART");
        assert_eq!(
            capabilities.settings().unwrap_err().capability(),
            "settings"
        );
        let mut advanced_foc_words = [0_u32; VescIfAbi::FIELD_COUNT];
        for slot in [
            VescIfAbi::FOC_SET_OPENLOOP_CURRENT,
            VescIfAbi::FOC_SET_OPENLOOP_PHASE,
            VescIfAbi::FOC_SET_OPENLOOP_DUTY,
            VescIfAbi::FOC_SET_OPENLOOP_DUTY_PHASE,
        ] {
            advanced_foc_words[slot.slot_index()] = 1;
        }
        assert!(
            FirmwareCapabilities::new(VescIfPresence::from_words(&advanced_foc_words))
                .advanced_foc()
                .is_ok()
        );
    }

    #[test]
    fn safe_required_constructor_preserves_missing_slot_diagnostics() {
        let capabilities = FirmwareCapabilities::new(VescIfPresence::empty());

        assert_eq!(
            capabilities
                .require_can()
                .err()
                .map(|error| (error.capability(), error.slot())),
            Some(("CAN", VescIfAbi::CAN_TRANSMIT_SID))
        );
        assert_eq!(
            capabilities
                .inputs()
                .err()
                .map(|error| (error.capability(), error.slot())),
            Some(("inputs", VescIfAbi::GET_REMOTE_STATE))
        );
        assert_eq!(
            capabilities.require_inputs().unwrap_err().capability(),
            "inputs"
        );
        assert_eq!(
            capabilities.require_inputs().unwrap_err().slot(),
            VescIfAbi::GET_REMOTE_STATE
        );
        assert_eq!(capabilities.revision(), Stm32AbiRevision::UnknownCompatible);
        assert_eq!(
            capabilities.require_settings().unwrap_err().capability(),
            "settings"
        );
    }
}
