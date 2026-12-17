//! Documented VESC firmware function-table slots used by Rust packages.

use crate::{c_vesc_if, image::NativeAddress};

const PRESENCE_WORD_COUNT: usize = c_vesc_if::PRESENCE_WORD_COUNT;

/// One entry in the VESC firmware function table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VescIfSlot {
    name: &'static str,
    offset: usize,
    header_line: usize,
}

/// Whether a manifest entry is a callable function pointer or a scalar ABI word.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VescIfSlotKind {
    /// A function-pointer entry that can be called when present.
    Function,
    /// A scalar ABI word or other non-callable entry.
    Scalar,
}

/// ABI family that owns a manifest entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VescIfSlotFamily {
    /// The STM32 controller-resident package ABI.
    Stm32,
}

/// Nullability represented by a generated STM32 table entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VescIfSlotNullability {
    /// A function pointer may be absent in a tail or partial table.
    NullableFunction,
    /// A scalar table word is represented directly and is not a callable slot.
    NonNullableScalar,
}

/// Safety classification for the raw manifest surface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VescIfSlotSafety {
    /// Calling the raw function pointer requires the sys-layer safety contract.
    RawFunction,
    /// The entry is a scalar ABI word rather than a callable pointer.
    ScalarWord,
}

/// Complete metadata for one entry in the pinned VESC firmware table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VescIfManifestEntry {
    pub(crate) slot: VescIfSlot,
    pub(crate) kind: VescIfSlotKind,
    pub(crate) signature: &'static str,
}

impl VescIfManifestEntry {
    /// Return the slot identity and 32-bit offset.
    #[must_use]
    pub const fn slot(self) -> VescIfSlot {
        self.slot
    }

    /// Return the originating C declaration name from the pinned header.
    #[must_use]
    pub const fn c_decl(self) -> &'static str {
        self.slot.name()
    }

    /// Return whether the entry is callable through a function pointer.
    #[must_use]
    pub const fn kind(self) -> VescIfSlotKind {
        self.kind
    }

    /// Return the ABI family that owns this manifest entry.
    #[must_use]
    pub const fn family(self) -> VescIfSlotFamily {
        VescIfSlotFamily::Stm32
    }

    /// Return the minimum ordered ABI profile containing this entry.
    #[must_use]
    pub const fn since(self) -> Stm32AbiRevision {
        self.slot.minimum_revision()
    }

    /// Return whether this entry is nullable in the generated table.
    #[must_use]
    pub const fn nullability(self) -> VescIfSlotNullability {
        match self.kind {
            VescIfSlotKind::Function => VescIfSlotNullability::NullableFunction,
            VescIfSlotKind::Scalar => VescIfSlotNullability::NonNullableScalar,
        }
    }

    /// Return the bindgen-rendered Rust type for this ABI table entry.
    #[must_use]
    pub const fn signature(self) -> &'static str {
        self.signature
    }

    /// Return the raw safety class of this manifest entry.
    #[must_use]
    pub const fn safety(self) -> VescIfSlotSafety {
        match self.kind {
            VescIfSlotKind::Function => VescIfSlotSafety::RawFunction,
            VescIfSlotKind::Scalar => VescIfSlotSafety::ScalarWord,
        }
    }

    /// Return whether the entry is callable through a function pointer.
    #[must_use]
    pub const fn is_callable(self) -> bool {
        match self.kind {
            VescIfSlotKind::Function => true,
            VescIfSlotKind::Scalar => false,
        }
    }
}

/// Observed slot presence for one concrete VESC firmware table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VescIfPresence {
    bits: [u64; PRESENCE_WORD_COUNT],
}

impl VescIfPresence {
    /// Number of 64-bit words needed to store one presence bitmap.
    pub const WORD_COUNT: usize = PRESENCE_WORD_COUNT;

    /// Construct a bitmap with no observed entries.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            bits: [0; PRESENCE_WORD_COUNT],
        }
    }

    /// Reconstruct a presence bitmap from its raw 64-bit words.
    #[must_use]
    pub const fn from_bits(bits: [u64; PRESENCE_WORD_COUNT]) -> Self {
        Self { bits }
    }

    /// Return the raw 64-bit words of this presence bitmap.
    #[must_use]
    pub const fn into_bits(self) -> [u64; PRESENCE_WORD_COUNT] {
        self.bits
    }

    #[expect(
        clippy::arithmetic_side_effects,
        clippy::indexing_slicing,
        reason = "const loops over fixed ABI-sized arrays"
    )]
    const fn mask_from_slots(slots: &[VescIfSlot]) -> [u64; PRESENCE_WORD_COUNT] {
        let mut mask = [0_u64; PRESENCE_WORD_COUNT];
        let mut i = 0;
        while i < slots.len() {
            let idx = slots[i].slot_index();
            if idx < VescIfAbi::FIELD_COUNT {
                mask[idx / 64] |= 1_u64 << (idx % 64);
            }
            i += 1;
        }
        mask
    }

    #[expect(
        clippy::arithmetic_side_effects,
        clippy::indexing_slicing,
        reason = "const loops over fixed presence words"
    )]
    const fn contains_mask(self, mask: [u64; PRESENCE_WORD_COUNT]) -> bool {
        let mut i = 0;
        while i < PRESENCE_WORD_COUNT {
            if (self.bits[i] & mask[i]) != mask[i] {
                return false;
            }
            i += 1;
        }
        true
    }

    /// Inspect 32-bit target table words, preserving holes and scalar entries.
    #[must_use]
    pub fn from_words(words: &[u32]) -> Self {
        let mut bits = [0_u64; PRESENCE_WORD_COUNT];
        let limit = words.len().min(VescIfAbi::FIELD_COUNT);
        let bounded = words.get(..limit).unwrap_or(words);
        for ((dest, &callable_mask), chunk) in bits
            .iter_mut()
            .zip(&c_vesc_if::CALLABLE_MASK)
            .zip(bounded.chunks(64))
        {
            let mut present = 0_u64;
            for (bit_index, &word) in chunk.iter().enumerate() {
                let bit = 1_u64 << bit_index;
                if word != 0 || (callable_mask & bit) == 0 {
                    present |= bit;
                }
            }
            *dest = present;
        }
        Self { bits }
    }

    /// Return whether a slot was observed as present.
    #[must_use]
    pub fn contains(self, slot: VescIfSlot) -> bool {
        self.contains_index(slot.slot_index())
    }

    /// Return whether a slot index was observed as present.
    #[must_use]
    pub fn contains_index(self, index: usize) -> bool {
        if index >= VescIfAbi::FIELD_COUNT {
            return false;
        }
        let Some(bits) = self.bits.get(index / 64) else {
            return false;
        };
        (*bits & (1_u64 << (index % 64))) != 0
    }

    /// Check a required capability and preserve the slot identity in the error.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::MissingRequired`] when `slot` is absent.
    pub fn require(self, capability: &'static str, slot: VescIfSlot) -> Result<(), AbiError> {
        if self.contains(slot) {
            Ok(())
        } else {
            Err(AbiError::MissingRequired { capability, slot })
        }
    }

    /// Check an optional capability without exposing raw table access to callers.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::Unsupported`] when `slot` is absent.
    pub fn optional(self, capability: &'static str, slot: VescIfSlot) -> Result<(), AbiError> {
        if self.contains(slot) {
            Ok(())
        } else {
            Err(AbiError::Unsupported { capability, slot })
        }
    }

    /// Return whether every callable slot in a revision profile is present.
    #[must_use]
    pub fn supports_revision(self, revision: Stm32AbiRevision) -> bool {
        let Some(slot_count) = revision.minimum_slot_count() else {
            return false;
        };
        if slot_count > VescIfAbi::FIELD_COUNT {
            return false;
        }
        let full_words = slot_count / 64;
        let trailing_bits = slot_count % 64;
        for (word_index, (&present, &callable)) in
            self.bits.iter().zip(&c_vesc_if::CALLABLE_MASK).enumerate()
        {
            let required = if word_index < full_words {
                callable
            } else if word_index == full_words && trailing_bits != 0 {
                callable & (1_u64 << trailing_bits).wrapping_sub(1)
            } else {
                break;
            };
            if (present & required) != required {
                return false;
            }
        }
        true
    }

    /// Infer the strongest descriptive profile supported by observed presence.
    #[must_use]
    pub fn revision(self) -> Stm32AbiRevision {
        if self.supports_revision(Stm32AbiRevision::Firmware700) {
            Stm32AbiRevision::Firmware700
        } else if self.supports_revision(Stm32AbiRevision::Firmware606) {
            Stm32AbiRevision::Firmware606
        } else if self.supports_revision(Stm32AbiRevision::Firmware605) {
            Stm32AbiRevision::Firmware605
        } else if self.supports_revision(Stm32AbiRevision::Base) {
            Stm32AbiRevision::Base
        } else {
            Stm32AbiRevision::UnknownCompatible
        }
    }

    pub(crate) fn set(&mut self, index: usize) {
        if let Some(word) = self.bits.get_mut(index / 64) {
            *word |= 1_u64 << (index % 64);
        }
    }
}

/// Descriptive STM32 ABI profile; observed slot presence remains authoritative.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stm32AbiRevision {
    /// The table before the firmware 6.05 extension.
    Base,
    /// The table including the firmware 6.05 extension.
    Firmware605,
    /// The table including the firmware 6.06 extension.
    Firmware606,
    /// The table including the firmware 7.00 extension.
    Firmware700,
    /// A table whose observed shape does not match a known profile.
    UnknownCompatible,
}

impl Stm32AbiRevision {
    /// Return the minimum ordered table width represented by this profile.
    #[must_use]
    pub const fn minimum_slot_count(self) -> Option<usize> {
        match self {
            Self::Base => Some(VescIfAbi::BASE_SLOT_COUNT),
            Self::Firmware605 => Some(VescIfAbi::FIRMWARE_605_SLOT_COUNT),
            Self::Firmware606 => Some(VescIfAbi::FIRMWARE_606_SLOT_COUNT),
            Self::Firmware700 => Some(VescIfAbi::STORE_EEPROM_VARS.slot_index()),
            Self::UnknownCompatible => None,
        }
    }
}

/// Error returned when a required or optional ABI capability is unavailable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AbiError {
    /// A minimum-ABI capability was absent.
    MissingRequired {
        /// Human-readable capability name.
        capability: &'static str,
        /// Manifest slot required by the capability.
        slot: VescIfSlot,
    },
    /// An optional capability was absent.
    Unsupported {
        /// Human-readable capability name.
        capability: &'static str,
        /// Manifest slot probed by the capability.
        slot: VescIfSlot,
    },
}

/// Safe subsystem names exposed by a concrete firmware table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VescIfSubsystem {
    /// Complete motor command support.
    Motor,
    /// Complete motor telemetry read support.
    MotorTelemetry,
    /// Controller input and output-safety support.
    Inputs,
    /// Controller-area network support.
    Can,
    /// Non-volatile memory support.
    Nvm,
    /// FOC audio support.
    Audio,
    /// UART support.
    Uart,
    /// Firmware settings support.
    Settings,
    /// Firmware IMU and attitude-estimation support.
    Imu,
    /// Explicitly unsafe open-loop FOC control support.
    AdvancedFoc,
}

/// A capability-bearing handle for one available subsystem.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VescIfCapability {
    subsystem: VescIfSubsystem,
}

impl VescIfCapability {
    /// Return the subsystem represented by this handle.
    #[must_use]
    pub const fn subsystem(self) -> VescIfSubsystem {
        self.subsystem
    }
}

/// Named subsystem capabilities derived from observed table presence.
///
/// This keeps callers from assembling a public bag of booleans or naming raw
/// slots. The observed pointers remain authoritative; the revision is only a
/// descriptive summary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VescIfCapabilities {
    presence: VescIfPresence,
}

macro_rules! probe_slots {
        ($self:expr, $subsystem:expr, $capability:expr, $required:expr; $($slot:expr),+ $(,)?) => {{
            const MASK: [u64; PRESENCE_WORD_COUNT] =
                VescIfPresence::mask_from_slots(&[$($slot),+]);
            if $self.presence.contains_mask(MASK) {
                Ok(VescIfCapability { subsystem: $subsystem })
            } else {
                $(
                    if !$self.presence.contains_index($slot.slot_index()) {
                        return Err(if $required {
                            AbiError::MissingRequired { capability: $capability, slot: $slot }
                        } else {
                            AbiError::Unsupported { capability: $capability, slot: $slot }
                        });
                    }
                )+
                Ok(VescIfCapability { subsystem: $subsystem })
            }
        }};
    }

impl VescIfCapabilities {
    /// Construct named capabilities from one observed table snapshot.
    #[must_use]
    pub const fn new(presence: VescIfPresence) -> Self {
        Self { presence }
    }

    /// Return the underlying observed presence snapshot for diagnostics.
    #[must_use]
    pub const fn presence(self) -> VescIfPresence {
        self.presence
    }

    /// Return the descriptive revision inferred from observed pointers.
    #[must_use]
    pub fn revision(self) -> Stm32AbiRevision {
        self.presence.revision()
    }

    /// Probe the complete motor telemetry read surface.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::MissingRequired`] if any motor telemetry slot is absent.
    pub fn motor_telemetry(self) -> Result<VescIfCapability, AbiError> {
        probe_slots!(self, VescIfSubsystem::MotorTelemetry, "motor telemetry", true;
            VescIfAbi::MC_GET_RPM,
            VescIfAbi::MC_GET_SPEED,
            VescIfAbi::MC_GET_TOT_CURRENT_FILTERED,
            VescIfAbi::MC_GET_TOT_CURRENT,
            VescIfAbi::MC_GET_TOT_CURRENT_DIRECTIONAL_FILTERED,
            VescIfAbi::MC_GET_TOT_CURRENT_DIRECTIONAL,
            VescIfAbi::GET_CFG_FLOAT,
            VescIfAbi::GET_CFG_INT,
            VescIfAbi::MC_GET_TOT_CURRENT_IN_FILTERED,
            VescIfAbi::MC_GET_TOT_CURRENT_IN,
            VescIfAbi::MC_STAT_POWER_AVG,
            VescIfAbi::MC_STAT_POWER_MAX,
            VescIfAbi::MC_STAT_SPEED_AVG,
            VescIfAbi::MC_STAT_SPEED_MAX,
            VescIfAbi::MC_STAT_CURRENT_AVG,
            VescIfAbi::MC_STAT_CURRENT_MAX,
            VescIfAbi::MC_STAT_TEMP_MOSFET_AVG,
            VescIfAbi::MC_STAT_TEMP_MOSFET_MAX,
            VescIfAbi::MC_STAT_TEMP_MOTOR_AVG,
            VescIfAbi::MC_STAT_TEMP_MOTOR_MAX,
            VescIfAbi::MC_STAT_COUNT_TIME,
            VescIfAbi::MC_GET_DUTY_CYCLE_NOW,
            VescIfAbi::MC_GET_PID_POS_SET,
            VescIfAbi::MC_GET_PID_POS_NOW,
            VescIfAbi::MC_TEMP_FET_FILTERED,
            VescIfAbi::MC_TEMP_MOTOR_FILTERED,
            VescIfAbi::MC_GET_ODOMETER,
            VescIfAbi::MC_GET_AMP_HOURS,
            VescIfAbi::MC_GET_AMP_HOURS_CHARGED,
            VescIfAbi::MC_GET_WATT_HOURS,
            VescIfAbi::MC_GET_WATT_HOURS_CHARGED,
            VescIfAbi::MC_GET_BATTERY_LEVEL,
            VescIfAbi::MC_GET_FAULT,
            VescIfAbi::MC_FAULT_TO_STRING,
            VescIfAbi::MC_GET_INPUT_VOLTAGE_FILTERED,
            VescIfAbi::MC_GET_TACHOMETER_VALUE,
            VescIfAbi::MC_GET_TACHOMETER_ABS_VALUE,
            VescIfAbi::MC_GET_SAMPLING_FREQUENCY_NOW,
            VescIfAbi::MC_GET_DISTANCE_ABS,
            VescIfAbi::MC_GET_DISTANCE
        )
    }

    /// Probe the complete motor command surface.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::MissingRequired`] if any motor command slot is absent.
    pub fn motor(self) -> Result<VescIfCapability, AbiError> {
        probe_slots!(self, VescIfSubsystem::Motor, "motor", true;
            VescIfAbi::MC_DCCAL_DONE,
            VescIfAbi::MC_MOTOR_NOW,
            VescIfAbi::MC_GET_MOTOR_THREAD,
            VescIfAbi::MC_SELECT_MOTOR_THREAD,
            VescIfAbi::TIMEOUT_RESET,
            VescIfAbi::MC_SET_CURRENT_OFF_DELAY,
            VescIfAbi::MC_SET_CURRENT,
            VescIfAbi::MC_SET_CURRENT_REL,
            VescIfAbi::MC_SET_BRAKE_CURRENT_REL,
            VescIfAbi::MC_SET_PID_SPEED,
            VescIfAbi::MC_SET_PID_POS,
            VescIfAbi::MC_SET_DUTY,
            VescIfAbi::MC_SET_DUTY_NORAMP,
            VescIfAbi::MC_SET_BRAKE_CURRENT,
            VescIfAbi::MC_SET_HANDBRAKE,
            VescIfAbi::MC_SET_HANDBRAKE_REL,
            VescIfAbi::MC_STAT_RESET,
            VescIfAbi::MC_UPDATE_PID_POS_OFFSET,
            VescIfAbi::MC_SET_ODOMETER,
            VescIfAbi::MC_SET_TACHOMETER_VALUE,
            VescIfAbi::MC_RELEASE_MOTOR,
            VescIfAbi::MC_WAIT_FOR_MOTOR_RELEASE
        )
    }

    /// Probe controller input support as an optional subsystem.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::Unsupported`] if any controller input slot is absent.
    pub fn inputs(self) -> Result<VescIfCapability, AbiError> {
        self.inputs_slots(false)
    }

    /// Require controller input support for a constructor that cannot operate without it.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::MissingRequired`] if any controller input slot is absent.
    pub fn require_inputs(self) -> Result<VescIfCapability, AbiError> {
        self.inputs_slots(true)
    }

    fn inputs_slots(self, required: bool) -> Result<VescIfCapability, AbiError> {
        probe_slots!(self, VescIfSubsystem::Inputs, "inputs", required;
            VescIfAbi::GET_REMOTE_STATE,
            VescIfAbi::TIMEOUT_RESET,
            VescIfAbi::TIMEOUT_HAS_TIMEOUT,
            VescIfAbi::TIMEOUT_SECS_SINCE_UPDATE
        )
    }

    /// Probe complete CAN support as an optional subsystem.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::Unsupported`] if any CAN slot is absent.
    pub fn can(self) -> Result<VescIfCapability, AbiError> {
        self.can_slots(false)
    }

    /// Require complete CAN support for a constructor that cannot operate without it.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::MissingRequired`] if any CAN slot is absent.
    pub fn require_can(self) -> Result<VescIfCapability, AbiError> {
        self.can_slots(true)
    }

    fn can_slots(self, required: bool) -> Result<VescIfCapability, AbiError> {
        probe_slots!(self, VescIfSubsystem::Can, "CAN", required;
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
            VescIfAbi::CAN_GET_STATUS_MSG_6_ID
        )
    }

    /// Probe complete NVM support as an optional subsystem.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::Unsupported`] if any NVM slot is absent.
    pub fn nvm(self) -> Result<VescIfCapability, AbiError> {
        probe_slots!(self, VescIfSubsystem::Nvm, "NVM", false;
            VescIfAbi::READ_NVM,
            VescIfAbi::WRITE_NVM,
            VescIfAbi::WIPE_NVM
        )
    }

    /// Probe complete FOC audio support as an optional subsystem.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::Unsupported`] if any FOC audio slot is absent.
    pub fn audio(self) -> Result<VescIfCapability, AbiError> {
        probe_slots!(self, VescIfSubsystem::Audio, "FOC audio", false;
            VescIfAbi::FOC_BEEP,
            VescIfAbi::FOC_PLAY_TONE,
            VescIfAbi::FOC_STOP_AUDIO,
            VescIfAbi::FOC_SET_AUDIO_SAMPLE_TABLE,
            VescIfAbi::FOC_GET_AUDIO_SAMPLE_TABLE,
            VescIfAbi::FOC_PLAY_AUDIO_SAMPLES
        )
    }

    /// Probe complete UART support as an optional subsystem.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::Unsupported`] if any UART slot is absent.
    pub fn uart(self) -> Result<VescIfCapability, AbiError> {
        probe_slots!(self, VescIfSubsystem::Uart, "UART", false;
            VescIfAbi::UART_START,
            VescIfAbi::UART_WRITE,
            VescIfAbi::UART_READ
        )
    }

    /// Require settings support for a constructor that needs configuration access.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::MissingRequired`] if any settings slot is absent.
    pub fn require_settings(self) -> Result<VescIfCapability, AbiError> {
        self.settings_slots(true)
    }

    /// Probe settings support when a package can operate without configuration access.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::Unsupported`] if any settings slot is absent.
    pub fn settings(self) -> Result<VescIfCapability, AbiError> {
        self.settings_slots(false)
    }

    /// Probe the complete firmware IMU surface as an optional subsystem.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::Unsupported`] if any IMU slot is absent.
    pub fn imu(self) -> Result<VescIfCapability, AbiError> {
        probe_slots!(self, VescIfSubsystem::Imu, "IMU", false;
            VescIfAbi::IMU_STARTUP_DONE,
            VescIfAbi::IMU_GET_ROLL,
            VescIfAbi::IMU_GET_PITCH,
            VescIfAbi::IMU_GET_YAW,
            VescIfAbi::IMU_GET_RPY,
            VescIfAbi::IMU_GET_ACCEL,
            VescIfAbi::IMU_GET_GYRO,
            VescIfAbi::IMU_GET_MAG,
            VescIfAbi::IMU_DEROTATE,
            VescIfAbi::IMU_GET_ACCEL_DEROTATED,
            VescIfAbi::IMU_GET_GYRO_DEROTATED,
            VescIfAbi::IMU_GET_QUATERNIONS,
            VescIfAbi::IMU_GET_CALIBRATION,
            VescIfAbi::IMU_SET_YAW,
            VescIfAbi::IMU_SET_READ_CALLBACK
        )
    }

    /// Probe the complete explicitly unsafe open-loop FOC surface.
    ///
    /// # Errors
    ///
    /// Returns [`AbiError::Unsupported`] if any open-loop FOC slot is absent.
    pub fn advanced_foc(self) -> Result<VescIfCapability, AbiError> {
        probe_slots!(self, VescIfSubsystem::AdvancedFoc, "advanced FOC", false;
            VescIfAbi::FOC_SET_OPENLOOP_CURRENT,
            VescIfAbi::FOC_SET_OPENLOOP_PHASE,
            VescIfAbi::FOC_SET_OPENLOOP_DUTY,
            VescIfAbi::FOC_SET_OPENLOOP_DUTY_PHASE
        )
    }

    fn settings_slots(self, required: bool) -> Result<VescIfCapability, AbiError> {
        probe_slots!(self, VescIfSubsystem::Settings, "settings", required;
            VescIfAbi::GET_CFG_FLOAT,
            VescIfAbi::GET_CFG_INT,
            VescIfAbi::SET_CFG_FLOAT,
            VescIfAbi::SET_CFG_INT,
            VescIfAbi::STORE_CFG
        )
    }
}

impl AbiError {
    /// Return the human-readable capability name carried by this error.
    #[must_use]
    pub const fn capability(self) -> &'static str {
        match self {
            Self::MissingRequired { capability, .. } | Self::Unsupported { capability, .. } => {
                capability
            }
        }
    }

    /// Return the manifest slot that was required or probed.
    #[must_use]
    pub const fn slot(self) -> VescIfSlot {
        match self {
            Self::MissingRequired { slot, .. } | Self::Unsupported { slot, .. } => slot,
        }
    }
}

impl VescIfSlot {
    /// Create a named slot at the given 32-bit byte offset.
    #[must_use]
    pub const fn new(name: &'static str, offset: usize) -> Self {
        Self::with_header_line(name, offset, 0)
    }

    /// Create a named slot with its source line in the pinned ABI header.
    #[must_use]
    pub const fn with_header_line(name: &'static str, offset: usize, header_line: usize) -> Self {
        Self {
            name,
            offset,
            header_line,
        }
    }

    /// Return the firmware symbol name for this slot.
    #[must_use]
    pub const fn name(self) -> &'static str {
        self.name
    }

    /// Return the 32-bit firmware byte offset for this slot.
    #[must_use]
    pub const fn vesc32_byte_offset(self) -> usize {
        self.offset
    }

    /// Return the 1-based line containing this slot in [`VescIfAbi::SOURCE_HEADER`].
    ///
    /// Hand-constructed slots created with [`Self::new`] have no source anchor and return zero.
    #[must_use]
    pub const fn header_line(self) -> usize {
        self.header_line
    }

    /// Return the minimum ordered ABI profile containing this slot.
    ///
    /// This is descriptive table-shape metadata. Actual slot presence remains authoritative.
    #[must_use]
    pub const fn minimum_revision(self) -> Stm32AbiRevision {
        let index = self.slot_index();
        if index < VescIfAbi::BASE_SLOT_COUNT {
            Stm32AbiRevision::Base
        } else if index < VescIfAbi::FIRMWARE_605_SLOT_COUNT {
            Stm32AbiRevision::Firmware605
        } else if index < VescIfAbi::FIRMWARE_606_SLOT_COUNT {
            Stm32AbiRevision::Firmware606
        } else {
            Stm32AbiRevision::Firmware700
        }
    }

    /// Return the slot index in the 32-bit function table.
    #[must_use]
    pub const fn slot_index(self) -> usize {
        self.offset / 4
    }
}

/// ABI anchor and slot metadata for the VESC firmware function table.
pub struct VescIfAbi;

macro_rules! define_vesc_if_abi {
    ($($const_name:ident => $slot_name:literal, $slot_offset:expr, $header_line:expr),+ $(,)?) => {
        impl VescIfAbi {
            /// Base address of the firmware function table on VESC targets.
            pub const BASE_ADDR: NativeAddress = NativeAddress(0x1000_f800);
            /// Number of entries in the pinned upstream `vesc_c_if` table.
            pub const FIELD_COUNT: usize = c_vesc_if::FIELD_COUNT;
            /// Number of callable function-pointer entries in the manifest.
            pub const CALLABLE_SLOT_COUNT: usize = c_vesc_if::CALLABLE_SLOT_COUNT;
            /// Number of generated raw resolvers for callable entries.
            pub const RAW_SHIM_COUNT: usize = c_vesc_if::RAW_SHIM_COUNT;
            /// Callable slots in the same order as the generated raw resolvers.
            pub const RAW_SHIM_SLOTS: [VescIfSlot; Self::RAW_SHIM_COUNT] =
                c_vesc_if::RAW_SHIM_SLOTS;
            /// Bindgen-rendered signatures in the same order as the generated raw resolvers.
            pub const RAW_SHIM_SIGNATURES: [&'static str; Self::RAW_SHIM_COUNT] =
                c_vesc_if::RAW_SHIM_SIGNATURES;
            /// First slot added by the firmware 6.05 interface extension.
            pub const BASE_SLOT_COUNT: usize = c_vesc_if::FIRMWARE_605_FIRST_SLOT;
            /// First slot added by the firmware 6.06 interface extension.
            pub const FIRMWARE_605_SLOT_COUNT: usize = c_vesc_if::FIRMWARE_606_FIRST_SLOT;
            /// First slot added by the firmware 7.00 interface extension.
            pub const FIRMWARE_606_SLOT_COUNT: usize = c_vesc_if::FIRMWARE_700_FIRST_SLOT;
            /// Complete ordered manifest of every entry in the pinned `VESC_IF` table.
            ///
            /// `ALL_SLOTS` is the authoritative layout inventory and is generated directly
            /// from the pinned header. The named constants below remain compatibility aliases.
            pub const ALL_SLOTS: [VescIfSlot; Self::FIELD_COUNT] = c_vesc_if::ALL_SLOTS;
            /// Complete kind and offset metadata for every ABI slot.
            pub const ALL_ENTRIES: [VescIfManifestEntry; Self::FIELD_COUNT] =
                c_vesc_if::ALL_ENTRIES;
            /// Repository containing the pinned ABI header.
            pub const SOURCE_REPOSITORY: &str = c_vesc_if::HEADER_REPO;
            /// Commit containing the pinned ABI header.
            pub const SOURCE_COMMIT: &str = c_vesc_if::HEADER_COMMIT;
            /// Workspace-relative path to the pinned ABI header.
            pub const SOURCE_HEADER: &str = c_vesc_if::HEADER_PATH;
            /// Number of entries in the complete generated manifest.
            #[deprecated(note = "use FIELD_COUNT; the manifest contains every ABI entry")]
            pub const USED_SLOT_COUNT: usize = Self::FIELD_COUNT;

            $(
                #[doc = concat!("Slot for `", $slot_name, "`.")]
                pub const $const_name: VescIfSlot = VescIfSlot::with_header_line(
                    $slot_name,
                    $slot_offset,
                    $header_line,
                );
            )+

            /// Complete slot projection retained under the compatibility name.
            #[deprecated(note = "use ALL_SLOTS; this compatibility alias is not a subset")]
            pub const USED_SLOTS: [VescIfSlot; Self::FIELD_COUNT] = Self::ALL_SLOTS;
        }
    };
}

c_vesc_if::define_vesc_if_manifest_constants!(define_vesc_if_abi);
