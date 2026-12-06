//! Configuration semantic wrappers.

use core::marker::PhantomData;

/// One protocol byte kept typed while mapping wire values into semantic units.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct WireByte(u8);

impl WireByte {
    /// Wrap one byte received from a validated protocol payload.
    #[must_use]
    pub const fn new(value: u8) -> Self {
        Self(value)
    }

    /// Return the validated protocol byte.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self.0
    }

    /// Keep the low four bits of one protocol byte.
    #[must_use]
    pub const fn low_nibble(value: u8) -> Self {
        Self::new(value & 0x0f)
    }

    /// Keep the high four bits of one protocol byte.
    #[must_use]
    pub const fn high_nibble(value: u8) -> Self {
        Self::new(value >> 4)
    }

    /// Split one protocol byte into its low and high nibbles.
    #[must_use]
    pub const fn nibbles(value: u8) -> (Self, Self) {
        (Self::low_nibble(value), Self::high_nibble(value))
    }

    /// Apply a wire scale and offset directly through a semantic constructor.
    pub fn scaled<T>(self, scale: f32, offset: f32, constructor: fn(f32) -> T) -> T {
        constructor(f32::from(self.0) * scale + offset)
    }

    /// Use a semantic default for zero, or scale this nonzero protocol byte.
    pub fn scaled_or<T>(self, default: T, scale: f32, constructor: fn(f32) -> T) -> T {
        if self.0 == 0 {
            default
        } else {
            self.scaled(scale, 0.0, constructor)
        }
    }

    /// Apply a rational wire scale in protocol operation order.
    ///
    /// A zero or non-finite denominator produces the constructor's zero value
    /// instead of attempting an invalid embedded calculation.
    pub fn scaled_ratio<T>(
        self,
        numerator: f32,
        denominator: f32,
        offset: f32,
        constructor: fn(f32) -> T,
    ) -> T {
        if denominator.is_finite() && denominator != 0.0 {
            constructor((f32::from(self.0) * numerator) / denominator + offset)
        } else {
            constructor(0.0)
        }
    }

    /// Divide this byte by a wire scale, add an offset, and construct a semantic value.
    pub fn divided<T>(self, denominator: f32, offset: f32, constructor: fn(f32) -> T) -> T {
        self.scaled_ratio(1.0, denominator, offset, constructor)
    }
}

impl From<u8> for WireByte {
    fn from(value: u8) -> Self {
        Self::new(value)
    }
}

pub use crate::units::{BatteryCellCount, BatteryCellCountError};
use crate::units::{Distance, FluxLinkage, Inductance, Resistance};

/// Battery chemistry selector used by the VESC motor configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum BatteryChemistry {
    /// Lithium-ion chemistry with a 3.0–4.2 V cell range.
    LithiumIon,
    /// Lithium-iron-phosphate chemistry with a 2.6–3.6 V cell range.
    LithiumIronPhosphate,
    /// Lead-acid chemistry.
    LeadAcid,
}

impl BatteryChemistry {
    /// Decode the VESC `BATTERY_TYPE` enum value.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::LithiumIon),
            1 => Some(Self::LithiumIronPhosphate),
            2 => Some(Self::LeadAcid),
            _ => None,
        }
    }

    /// Encode the VESC `BATTERY_TYPE` enum value.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::LithiumIon => 0,
            Self::LithiumIronPhosphate => 1,
            Self::LeadAcid => 2,
        }
    }
}

/// CAN baud-rate selector used by the VESC application configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CanBaudRate {
    /// 125 kbit/s (`CAN_BAUD_125K`).
    Kbps125,
    /// 250 kbit/s (`CAN_BAUD_250K`).
    Kbps250,
    /// 500 kbit/s (`CAN_BAUD_500K`).
    Kbps500,
    /// 1 Mbit/s (`CAN_BAUD_1M`).
    Mbps1,
    /// 10 kbit/s (`CAN_BAUD_10K`).
    Kbps10,
    /// 20 kbit/s (`CAN_BAUD_20K`).
    Kbps20,
    /// 50 kbit/s (`CAN_BAUD_50K`).
    Kbps50,
    /// 75 kbit/s (`CAN_BAUD_75K`).
    Kbps75,
    /// 100 kbit/s (`CAN_BAUD_100K`).
    Kbps100,
}

impl CanBaudRate {
    /// Decode the VESC `CAN_BAUD` enum value.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Kbps125),
            1 => Some(Self::Kbps250),
            2 => Some(Self::Kbps500),
            3 => Some(Self::Mbps1),
            4 => Some(Self::Kbps10),
            5 => Some(Self::Kbps20),
            6 => Some(Self::Kbps50),
            7 => Some(Self::Kbps75),
            8 => Some(Self::Kbps100),
            _ => None,
        }
    }

    /// Encode the VESC `CAN_BAUD` enum value.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::Kbps125 => 0,
            Self::Kbps250 => 1,
            Self::Kbps500 => 2,
            Self::Mbps1 => 3,
            Self::Kbps10 => 4,
            Self::Kbps20 => 5,
            Self::Kbps50 => 6,
            Self::Kbps75 => 7,
            Self::Kbps100 => 8,
        }
    }
}

/// Firmware AHRS algorithm selector from the VESC IMU configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ImuAhrsMode {
    /// Madgwick attitude estimator.
    Madgwick,
    /// Mahony attitude estimator.
    Mahony,
    /// Madgwick fusion mode.
    MadgwickFusion,
}

impl ImuAhrsMode {
    /// Decode the VESC `AHRS_MODE` enum value.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Madgwick),
            1 => Some(Self::Mahony),
            2 => Some(Self::MadgwickFusion),
            _ => None,
        }
    }

    /// Encode the VESC `AHRS_MODE` enum value.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::Madgwick => 0,
            Self::Mahony => 1,
            Self::MadgwickFusion => 2,
        }
    }
}

/// Automatic controller shutdown policy from the VESC application configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ShutdownMode {
    /// Keep shutdown output permanently disabled.
    AlwaysOff,
    /// Keep shutdown output permanently enabled.
    AlwaysOn,
    /// Let the physical shutdown button toggle the output.
    ToggleButtonOnly,
    /// Shut down after ten seconds.
    OffAfter10Seconds,
    /// Shut down after one minute.
    OffAfter1Minute,
    /// Shut down after five minutes.
    OffAfter5Minutes,
    /// Shut down after ten minutes.
    OffAfter10Minutes,
    /// Shut down after thirty minutes.
    OffAfter30Minutes,
    /// Shut down after one hour.
    OffAfter1Hour,
    /// Shut down after five hours.
    OffAfter5Hours,
}

impl ShutdownMode {
    /// Decode the VESC `SHUTDOWN_MODE` enum value.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::AlwaysOff),
            1 => Some(Self::AlwaysOn),
            2 => Some(Self::ToggleButtonOnly),
            3 => Some(Self::OffAfter10Seconds),
            4 => Some(Self::OffAfter1Minute),
            5 => Some(Self::OffAfter5Minutes),
            6 => Some(Self::OffAfter10Minutes),
            7 => Some(Self::OffAfter30Minutes),
            8 => Some(Self::OffAfter1Hour),
            9 => Some(Self::OffAfter5Hours),
            _ => None,
        }
    }

    /// Encode the VESC `SHUTDOWN_MODE` enum value.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::AlwaysOff => 0,
            Self::AlwaysOn => 1,
            Self::ToggleButtonOnly => 2,
            Self::OffAfter10Seconds => 3,
            Self::OffAfter1Minute => 4,
            Self::OffAfter5Minutes => 5,
            Self::OffAfter10Minutes => 6,
            Self::OffAfter30Minutes => 7,
            Self::OffAfter1Hour => 8,
            Self::OffAfter5Hours => 9,
        }
    }
}

/// CAN application mode from the VESC application configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CanApplicationMode {
    /// Native VESC CAN protocol.
    Vesc,
    /// UAVCAN protocol.
    Uavcan,
    /// CAN communication bridge mode.
    CommunicationBridge,
    /// Reserved/unused firmware mode.
    Unused,
    /// VESC and UAVCAN combined mode.
    VescUavcan,
}

impl CanApplicationMode {
    /// Decode the VESC `CAN_MODE` enum value.
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Vesc),
            1 => Some(Self::Uavcan),
            2 => Some(Self::CommunicationBridge),
            3 => Some(Self::Unused),
            4 => Some(Self::VescUavcan),
            _ => None,
        }
    }

    /// Encode the VESC `CAN_MODE` enum value.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::Vesc => 0,
            Self::Uavcan => 1,
            Self::CommunicationBridge => 2,
            Self::Unused => 3,
            Self::VescUavcan => 4,
        }
    }
}

macro_rules! positive_count_type {
    ($name:ident, $error:ident, $doc:literal, $error_doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        #[repr(transparent)]
        pub struct $name(u16);

        impl $name {
            /// Create a checked non-zero count.
            ///
            /// # Errors
            ///
            /// Returns an error when `count` is zero.
            pub const fn try_new(count: u16) -> Result<Self, $error> {
                if count == 0 {
                    Err($error { value: count })
                } else {
                    Ok(Self(count))
                }
            }

            /// Encode the count for the firmware boundary.
            #[must_use]
            pub const fn as_u16(self) -> u16 {
                self.0
            }
        }

        #[doc = $error_doc]
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub struct $error {
            value: u16,
        }

        impl $error {
            /// Return the rejected count.
            #[must_use]
            pub const fn value(self) -> u16 {
                self.value
            }
        }
    };
}

macro_rules! unit_type {
    ($name:ident, $inner:ty, $new_arg:ident, $accessor:ident, $doc:literal, $accessor_doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name($inner);

        impl $name {
            /// Wrap a generic unit with config meaning.
            #[must_use]
            pub const fn new($new_arg: $inner) -> Self {
                Self($new_arg)
            }

            #[doc = $accessor_doc]
            #[must_use]
            pub const fn $accessor(self) -> $inner {
                self.0
            }
        }
    };
}

/// Sequential reader for one generated custom-config region.
#[derive(Debug, Clone, Copy)]
pub struct CustomConfigCursor<'a> {
    bytes: &'a [u8],
    offset: usize,
}

impl<'a> CustomConfigCursor<'a> {
    /// Start reading `bytes` at a generated byte offset.
    #[must_use]
    pub const fn new(bytes: &'a [u8], offset: usize) -> Self {
        Self { bytes, offset }
    }

    /// Return the next unread byte offset.
    #[must_use]
    pub const fn offset(self) -> usize {
        self.offset
    }

    /// Read one byte and advance the cursor.
    pub fn byte(&mut self) -> Option<u8> {
        let value = self.bytes.get(self.offset).copied()?;
        self.offset = self.offset.saturating_add(1);
        Some(value)
    }

    /// Read one generated boolean byte.
    pub fn boolean(&mut self) -> Option<bool> {
        self.byte().map(|value| value != 0)
    }

    /// Read one big-endian `u16`.
    pub fn be_u16(&mut self) -> Option<u16> {
        Some(u16::from_be_bytes([self.byte()?, self.byte()?]))
    }

    /// Read one big-endian `u16` divided by `scale` as a bounded ratio.
    pub fn scaled_ratio(&mut self, scale: f32) -> Option<crate::Ratio> {
        crate::Ratio::from_ratio(f32::from(self.be_u16()?) / scale).ok()
    }

    /// Read one byte through its generated enum conversion.
    pub fn enum_value<T: TryFrom<u8>>(&mut self) -> Option<T> {
        T::try_from(self.byte()?).ok()
    }
}

/// Fixed-size serialized VESC custom-config bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct CustomConfigImage<const LEN: usize>([u8; LEN]);

impl<const LEN: usize> CustomConfigImage<LEN> {
    /// Wrap raw custom-config bytes without checking a config signature.
    ///
    /// Use [`Self::from_serialized`] when parsing untrusted or persisted bytes.
    #[must_use]
    pub const fn from_raw_bytes(bytes: [u8; LEN]) -> Self {
        Self(bytes)
    }

    /// Parse bytes with the generated 32-bit config signature.
    #[must_use]
    pub fn from_serialized(bytes: &[u8], signature: [u8; 4]) -> Option<Self> {
        let bytes = <&[u8; LEN]>::try_from(bytes).ok()?;
        bytes.starts_with(&signature).then_some(Self(*bytes))
    }

    /// Return the serialized config bytes.
    #[must_use]
    pub const fn as_bytes(&self) -> &[u8; LEN] {
        &self.0
    }

    /// Overwrite this image in place after validating length and signature.
    #[must_use]
    pub fn copy_from_serialized(&mut self, bytes: &[u8], signature: [u8; 4]) -> bool {
        let Ok(bytes) = <&[u8; LEN]>::try_from(bytes) else {
            return false;
        };
        if !bytes.starts_with(&signature) {
            return false;
        }
        self.0.copy_from_slice(bytes);
        true
    }

    /// Overwrite this image in place from raw bytes without checking a signature.
    ///
    /// Intended for compile-time defaults or pre-validated images when stack
    /// budgets prevent building a temporary copy by value.
    pub fn copy_from_raw_bytes(&mut self, bytes: &[u8; LEN]) {
        self.0.copy_from_slice(bytes);
    }

    /// Copy payload bytes starting at `offset`, refusing writes inside the
    /// leading 4-byte signature prefix (`0..4`) or past `LEN`.
    #[must_use]
    pub fn write_payload_bytes(&mut self, offset: usize, bytes: &[u8]) -> bool {
        if offset < 4 {
            return false;
        }
        let Some(end) = offset.checked_add(bytes.len()) else {
            return false;
        };
        let Some(dst) = self.0.get_mut(offset..end) else {
            return false;
        };
        dst.copy_from_slice(bytes);
        true
    }

    /// Read one big-endian `u16`, returning `None` for out-of-range generated offsets.
    pub(crate) fn be_u16_at(&self, offset: usize) -> Option<u16> {
        let end = offset.checked_add(2)?;
        let bytes = <&[u8; 2]>::try_from(self.0.get(offset..end)?).ok()?;
        Some(u16::from_be_bytes(*bytes))
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn read_scaled_be16_pow10(&self, packed: u16) -> f32 {
        const POW10: [f32; 7] = [1.0, 10.0, 100.0, 1_000.0, 10_000.0, 1.0, 1_000.0];
        let offset = usize::from(packed >> 3);
        let code = usize::from(packed & 7);
        let Some(end) = offset.checked_add(2) else {
            return 0.0;
        };
        let Some(raw) = self
            .0
            .get(offset..end)
            .and_then(|s| <&[u8; 2]>::try_from(s).ok())
        else {
            return 0.0;
        };
        let scalar = if code >= 5 {
            f32::from(u16::from_be_bytes(*raw))
        } else {
            f32::from(i16::from_be_bytes(*raw))
        };
        let scale = POW10.get(code).copied().unwrap_or(1.0);
        scalar / scale
    }

    /// Edit this config image in place.
    pub fn editor(&mut self) -> CustomConfigEditor<'_, LEN> {
        CustomConfigEditor(&mut self.0)
    }
}

/// In-place editor for fixed-size serialized VESC custom-config bytes.
pub struct CustomConfigEditor<'a, const LEN: usize>(&'a mut [u8; LEN]);

/// Typed generated field that can be written through a custom-config editor.
pub trait CustomConfigWritableField<const LEN: usize>: Copy {
    /// Semantic value accepted by this field.
    type Value;

    /// Encode the value into the field's generated storage.
    fn write_field(
        self,
        editor: &mut CustomConfigEditor<'_, LEN>,
        value: Self::Value,
    ) -> Option<()>;
}

impl<const LEN: usize> CustomConfigEditor<'_, LEN> {
    /// Edit validated custom-config storage borrowed from callback-owned memory.
    #[must_use]
    pub fn from_bytes(bytes: &mut [u8; LEN]) -> CustomConfigEditor<'_, LEN> {
        CustomConfigEditor(bytes)
    }

    /// Encode a semantic value through its typed generated field descriptor.
    pub fn set<Field>(&mut self, field: Field, value: Field::Value) -> bool
    where
        Field: CustomConfigWritableField<LEN>,
    {
        field.write_field(self, value).is_some()
    }

    /// Write an integer to a generated two-byte field without a float conversion.
    pub fn set_raw_i16(&mut self, field: CustomConfigRawField<2>, value: i16) -> bool {
        write_be_u16_slice(self.0, field.0, value.cast_unsigned()).is_some()
    }

    /// Write an unsigned integer to a generated two-byte field.
    pub fn set_raw_u16(&mut self, field: CustomConfigRawField<2>, value: u16) -> bool {
        write_be_u16_slice(self.0, field.0, value).is_some()
    }

    /// Write a byte to a generated one-byte field.
    pub fn set_raw_u8(&mut self, field: CustomConfigRawField<1>, value: u8) -> bool {
        self.set_byte_at(field.0, value).is_some()
    }

    /// Write one byte for crate-internal field descriptors.
    pub(crate) fn set_byte_at(&mut self, offset: CustomConfigOffset, value: u8) -> Option<()> {
        let byte = self.0.get_mut(offset.get()?)?;
        *byte = value;
        Some(())
    }

    /// Write one big-endian `u16`, returning `None` when the field is out of range.
    pub(crate) fn set_be_u16_at(&mut self, offset: CustomConfigOffset, value: u16) -> Option<()> {
        write_be_u16_slice(self.0, offset, value)
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn read_scaled_i16_slice(bytes: &[u8], offset: CustomConfigOffset, scale: f32) -> Option<f32> {
    let offset = offset.get()?;
    let end = offset.checked_add(2)?;
    let raw = <&[u8; 2]>::try_from(bytes.get(offset..end)?).ok()?;
    Some(f32::from(i16::from_be_bytes(*raw)) / scale)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn write_be_u16_slice(bytes: &mut [u8], offset: CustomConfigOffset, value: u16) -> Option<()> {
    let offset = offset.get()?;
    let end = offset.checked_add(2)?;
    let destination = <&mut [u8; 2]>::try_from(bytes.get_mut(offset..end)?).ok()?;
    *destination = value.to_be_bytes();
    Some(())
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn write_scaled_i16_slice(
    bytes: &mut [u8],
    offset: CustomConfigOffset,
    value: f32,
    scale: f32,
) -> Option<()> {
    write_be_u16_slice(
        bytes,
        offset,
        finite_rounded_i16(value * scale)?.cast_unsigned(),
    )
}

/// Byte offset into generated custom-config bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub(crate) struct CustomConfigOffset(u16);

impl CustomConfigOffset {
    const INVALID: Self = Self(u16::MAX);

    /// Create a generated config offset, saturating out-of-range offsets to the invalid sentinel.
    #[expect(
        clippy::cast_possible_truncation,
        reason = "the guard guarantees offset fits below u16::MAX"
    )]
    const fn new(offset: usize) -> Self {
        if offset < u16::MAX as usize {
            Self(offset as u16)
        } else {
            Self::INVALID
        }
    }

    /// Extract the byte offset, returning `None` for the invalid sentinel.
    const fn get(self) -> Option<usize> {
        if self.0 == Self::INVALID.0 {
            None
        } else {
            Some(self.0 as usize)
        }
    }
}

/// Generated custom-config field offset paired with its wire width.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CustomConfigRawField<const WIDTH: usize>(CustomConfigOffset);

const fn generated_offset<const LEN: usize>(offset: usize, width: usize) -> CustomConfigOffset {
    if width <= LEN && offset <= LEN.saturating_sub(width) {
        CustomConfigOffset::new(offset)
    } else {
        // An impossible offset must remain impossible: reads and writes return
        // `None` instead of silently targeting a different configuration byte.
        CustomConfigOffset::INVALID
    }
}

/// Generated custom-config millisecond-duration field descriptor.
///
macro_rules! unsigned_u16_config_field {
    ($name:ident, $doc:literal, $ty:ty, $scale_code:expr, |$raw:ident| $decode:expr, |$scalar:ident| $decode_f32:expr, |$val:ident| $encode:expr) => {
        #[doc = $doc]
        ///
        /// C map: Float Out Boy decodes generated unsigned 16-bit values in big-endian
        /// order at `third_party/float-out-boy/src/conf/buffer.c:188-191`.
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        #[repr(transparent)]
        pub struct $name(CustomConfigOffset);

        impl $name {
            #[doc(hidden)]
            #[must_use]
            pub const fn __from_generated<const LEN: usize>(offset: usize) -> Self {
                Self(generated_offset::<LEN>(offset, 2))
            }

            /// Return this generated field as a raw unsigned two-byte destination.
            #[must_use]
            pub const fn raw_field(self) -> CustomConfigRawField<2> {
                CustomConfigRawField(self.0)
            }

            /// Decode this field into its semantic unit value.
            #[must_use]
            pub fn read<const LEN: usize>(self, image: &CustomConfigImage<LEN>) -> Option<$ty> {
                image.be_u16_at(self.0.get()?).map(|$raw| $decode)
            }

            #[doc(hidden)]
            #[must_use]
            #[allow(
                clippy::inline_always,
                reason = "constant-fold field descriptor dispatch so calls lower directly to read_scaled_be16_pow10"
            )]
            #[inline(always)]
            pub fn __read_or_default<const LEN: usize>(self, image: &CustomConfigImage<LEN>) -> $ty {
                if self.0.0 < 8_191 {
                    let $scalar = image.read_scaled_be16_pow10((self.0.0 << 3) | $scale_code);
                    $decode_f32
                } else {
                    self.read(image).unwrap_or_default()
                }
            }

            /// Encode a semantic value into this generated unsigned 16-bit field.
            pub fn write<const LEN: usize>(
                self,
                editor: &mut CustomConfigEditor<'_, LEN>,
                $val: $ty,
            ) -> Option<()> {
                write_be_u16_slice(editor.0, self.0, $encode?)
            }
        }
    };
}

unsigned_u16_config_field!(
    CustomConfigDurationField,
    "Generated custom-config duration field descriptor.",
    crate::VescSeconds,
    6,
    |value| crate::VescSeconds::from_seconds(f32::from(value) / 1000.0),
    |seconds| crate::VescSeconds::from_seconds(seconds),
    |duration| finite_rounded_u16(duration.as_seconds() * 1000.0)
);

unsigned_u16_config_field!(
    CustomConfigVoltageField,
    "Generated custom-config voltage field descriptor.",
    crate::units::Voltage,
    6,
    |value| crate::units::Voltage::from_volts(f32::from(value) / 1000.0),
    |volts| crate::units::Voltage::from_volts(volts),
    |voltage| finite_rounded_u16(voltage.as_volts() * 1000.0)
);

unsigned_u16_config_field!(
    CustomConfigElectricalSpeedField,
    "Generated custom-config electrical-speed field descriptor.",
    super::motion::ElectricalSpeed,
    5,
    |value| super::motion::ElectricalSpeed::new(crate::units::Rpm::from_revolutions_per_minute(
        f32::from(value)
    )),
    |rpm| super::motion::ElectricalSpeed::new(crate::units::Rpm::from_revolutions_per_minute(rpm)),
    |speed| finite_u16(speed.rpm().as_revolutions_per_minute())
);

unsigned_u16_config_field!(
    CustomConfigSampleRateField,
    "Generated custom-config sample-rate field descriptor.",
    crate::SampleRate,
    5,
    |value| crate::SampleRate::from_hertz(f32::from(value)),
    |hz| crate::SampleRate::from_hertz(hz),
    |sample_rate| finite_u16(sample_rate.as_hertz())
);

/// Generated boolean custom-config field descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct CustomConfigFlagField(CustomConfigOffset);

impl CustomConfigFlagField {
    #[doc(hidden)]
    #[must_use]
    pub const fn __from_generated<const LEN: usize>(offset: usize) -> Self {
        Self(generated_offset::<LEN>(offset, 1))
    }

    /// Return this generated field as a raw one-byte destination.
    #[must_use]
    pub const fn raw_field(self) -> CustomConfigRawField<1> {
        CustomConfigRawField(self.0)
    }

    /// Read the field, returning `None` when its generated offset is invalid.
    #[must_use]
    pub fn read<const LEN: usize>(self, image: &CustomConfigImage<LEN>) -> Option<bool> {
        self.read_bytes(&image.0)
    }

    #[doc(hidden)]
    #[must_use]
    #[inline]
    pub fn __read_or_default<const LEN: usize>(self, image: &CustomConfigImage<LEN>) -> bool {
        self.read_bytes(&image.0).unwrap_or(false)
    }

    /// Read the field directly from raw serialized bytes.
    #[must_use]
    pub fn read_bytes(self, bytes: &[u8]) -> Option<bool> {
        bytes.get(self.0.get()?).map(|value| *value != 0)
    }

    /// Write the field, returning `None` when its generated offset is invalid.
    pub fn write<const LEN: usize>(
        self,
        editor: &mut CustomConfigEditor<'_, LEN>,
        value: bool,
    ) -> Option<()> {
        editor.set_byte_at(self.0, u8::from(value))
    }
}

/// Generated raw-byte custom-config field descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct CustomConfigWireByteField(CustomConfigOffset);

impl CustomConfigWireByteField {
    #[doc(hidden)]
    #[must_use]
    pub const fn __from_generated<const LEN: usize>(offset: usize) -> Self {
        Self(generated_offset::<LEN>(offset, 1))
    }

    /// Return this generated field as a raw one-byte destination.
    #[must_use]
    pub const fn raw_field(self) -> CustomConfigRawField<1> {
        CustomConfigRawField(self.0)
    }

    /// Read the field without erasing its wire type.
    #[must_use]
    pub fn read<const LEN: usize>(self, image: &CustomConfigImage<LEN>) -> Option<WireByte> {
        self.read_bytes(&image.0)
    }

    #[doc(hidden)]
    #[must_use]
    #[inline]
    pub fn __read_or_default<const LEN: usize>(self, image: &CustomConfigImage<LEN>) -> WireByte {
        self.read_bytes(&image.0).unwrap_or_default()
    }

    /// Read the field directly from raw serialized bytes.
    #[must_use]
    pub fn read_bytes(self, bytes: &[u8]) -> Option<WireByte> {
        bytes.get(self.0.get()?).copied().map(WireByte::new)
    }

    /// Write the field without exposing primitive conversion to package code.
    pub fn write<const LEN: usize>(
        self,
        editor: &mut CustomConfigEditor<'_, LEN>,
        value: WireByte,
    ) -> Option<()> {
        editor.set_byte_at(self.0, value.0)
    }
}

/// Generated enum custom-config field descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct CustomConfigEnumField<T>(CustomConfigOffset, PhantomData<fn() -> T>);

impl<T> CustomConfigEnumField<T> {
    #[doc(hidden)]
    #[must_use]
    pub const fn __from_generated<const LEN: usize>(offset: usize) -> Self {
        Self(generated_offset::<LEN>(offset, 1), PhantomData)
    }

    /// Return this generated field as a raw one-byte destination.
    #[must_use]
    pub const fn raw_field(self) -> CustomConfigRawField<1> {
        CustomConfigRawField(self.0)
    }

    /// Decode the field into its Rust enum.
    pub fn read<const LEN: usize>(self, image: &CustomConfigImage<LEN>) -> Option<T>
    where
        T: From<u8>,
    {
        image.0.get(self.0.get()?).copied().map(T::from)
    }

    #[doc(hidden)]
    #[must_use]
    #[inline]
    pub fn __read_or_default<const LEN: usize>(self, image: &CustomConfigImage<LEN>) -> T
    where
        T: From<u8> + Default,
    {
        self.read(image).unwrap_or_default()
    }

    /// Encode the Rust enum into its generated one-byte field.
    pub fn write<const LEN: usize>(
        self,
        editor: &mut CustomConfigEditor<'_, LEN>,
        value: T,
    ) -> Option<()>
    where
        T: Into<u8>,
    {
        editor.set_byte_at(self.0, value.into())
    }
}

/// Generated two-byte field that a safety policy resets to zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct CustomConfigResetField(CustomConfigOffset);

impl CustomConfigResetField {
    #[doc(hidden)]
    #[must_use]
    pub const fn __from_generated<const LEN: usize>(offset: usize) -> Self {
        Self(generated_offset::<LEN>(offset, 2))
    }

    /// Reset the generated field without exposing its storage representation.
    pub fn clear<const LEN: usize>(self, editor: &mut CustomConfigEditor<'_, LEN>) -> Option<()> {
        editor.set_be_u16_at(self.0, 0)
    }
}

mod private {
    pub trait Sealed {}
}

/// Semantic value encoded as a scaled signed 16-bit big-endian custom-config field.
///
/// C map: Float Out Boy decodes generated float16 values in big-endian order
/// at `third_party/float-out-boy/src/conf/buffer.c:182-210`.
pub trait CustomConfigScaledValue: private::Sealed + Sized {
    /// Decode a scaled wire value into this semantic type, rejecting invalid values.
    fn decode_scaled(value: f32) -> Option<Self>;

    /// Decode a scaled wire value into this semantic type, falling back to its default.
    #[doc(hidden)]
    #[must_use]
    fn decode_scaled_or_default(value: f32) -> Self
    where
        Self: Default,
    {
        Self::decode_scaled(value).unwrap_or_default()
    }

    /// Return the unscaled scalar before multiplying by the field scale factor.
    fn encode_scaled(self) -> f32;
}

const fn pow10_scale_index(scale: f32) -> Option<u16> {
    match scale.to_bits() {
        x if x == 1.0_f32.to_bits() => Some(0),
        x if x == 10.0_f32.to_bits() => Some(1),
        x if x == 100.0_f32.to_bits() => Some(2),
        x if x == 1_000.0_f32.to_bits() => Some(3),
        x if x == 10_000.0_f32.to_bits() => Some(4),
        _ => None,
    }
}

/// Generated scaled signed 16-bit custom-config field descriptor.
///
/// C map: Float Out Boy's generated float16 fields store a signed big-endian
/// integer and a generated scale at
/// `third_party/float-out-boy/src/conf/buffer.c:182-210`.
pub struct CustomConfigScaledField<T> {
    offset: CustomConfigOffset,
    scale: f32,
    _value: PhantomData<fn() -> T>,
}

impl<T> core::fmt::Debug for CustomConfigScaledField<T> {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter
            .debug_struct("CustomConfigScaledField")
            .field("offset", &self.offset)
            .field("scale", &self.scale)
            .finish()
    }
}

impl<T> Clone for CustomConfigScaledField<T> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<T> Copy for CustomConfigScaledField<T> {}

impl<T> PartialEq for CustomConfigScaledField<T> {
    fn eq(&self, other: &Self) -> bool {
        self.offset == other.offset && self.scale == other.scale
    }
}

impl<T> CustomConfigScaledField<T> {
    #[doc(hidden)]
    #[must_use]
    pub const fn __from_generated<const LEN: usize>(offset: usize, scale: f32) -> Self {
        if scale.is_finite() && scale > 0.0 {
            Self {
                offset: generated_offset::<LEN>(offset, 2),
                scale,
                _value: PhantomData,
            }
        } else {
            Self {
                offset: CustomConfigOffset::INVALID,
                scale: 1.0,
                _value: PhantomData,
            }
        }
    }

    /// Return this generated field as a raw signed two-byte destination.
    #[must_use]
    pub const fn raw_field(self) -> CustomConfigRawField<2> {
        CustomConfigRawField(self.offset)
    }

    /// Decode the field directly into its semantic value.
    #[must_use]
    pub fn read<const LEN: usize>(self, image: &CustomConfigImage<LEN>) -> Option<T>
    where
        T: CustomConfigScaledValue,
    {
        let value = if let (Some(scale_idx), true) =
            (pow10_scale_index(self.scale), self.offset.0 < 8_191)
        {
            if self.offset.get()?.checked_add(2)? > LEN {
                return None;
            }
            image.read_scaled_be16_pow10((self.offset.0 << 3) | scale_idx)
        } else {
            read_scaled_i16_slice(image.as_bytes(), self.offset, self.scale)?
        };
        T::decode_scaled(value)
    }

    #[doc(hidden)]
    #[must_use]
    #[allow(
        clippy::inline_always,
        reason = "constant-fold field descriptor dispatch so calls lower directly to read_scaled_i16_pow10"
    )]
    #[inline(always)]
    pub fn __read_or_default<const LEN: usize>(self, image: &CustomConfigImage<LEN>) -> T
    where
        T: CustomConfigScaledValue + Default,
    {
        let value = if let (Some(scale_idx), true) =
            (pow10_scale_index(self.scale), self.offset.0 < 8_191)
        {
            image.read_scaled_be16_pow10((self.offset.0 << 3) | scale_idx)
        } else {
            read_scaled_i16_slice(image.as_bytes(), self.offset, self.scale).unwrap_or(0.0)
        };
        T::decode_scaled_or_default(value)
    }

    /// Encode a semantic value into its generated scaled field.
    pub fn write<const LEN: usize>(
        self,
        editor: &mut CustomConfigEditor<'_, LEN>,
        value: T,
    ) -> Option<()>
    where
        T: CustomConfigScaledValue,
    {
        write_scaled_i16_slice(editor.0, self.offset, value.encode_scaled(), self.scale)
    }
}

fn round_finite_away_from_zero(value: f32) -> Option<f32> {
    if !value.is_finite() {
        return None;
    }
    let abs = value.abs();
    let truncated = truncated_f32_magnitude(abs)?;
    let truncated_f32 = f32::from(u16::try_from(truncated).ok()?);
    let rounded_abs = truncated_f32 + if abs - truncated_f32 >= 0.5 { 1.0 } else { 0.0 };
    Some(if value.is_sign_negative() {
        -rounded_abs
    } else {
        rounded_abs
    })
}

fn finite_rounded_i16(value: f32) -> Option<i16> {
    finite_i16(round_finite_away_from_zero(value)?)
}

fn finite_rounded_u16(value: f32) -> Option<u16> {
    if !value.is_finite() || value < 0.0 {
        return None;
    }
    finite_u16(round_finite_away_from_zero(value)?)
}

fn finite_u16(value: f32) -> Option<u16> {
    if value.is_finite() && value >= 0.0 && value <= f32::from(u16::MAX) {
        u16::try_from(truncated_f32_magnitude(value)?).ok()
    } else {
        None
    }
}

fn finite_i16(value: f32) -> Option<i16> {
    if value.is_finite() && value >= f32::from(i16::MIN) && value <= f32::from(i16::MAX) {
        let magnitude = i32::try_from(truncated_f32_magnitude(value.abs())?).ok()?;
        let signed = if value.is_sign_negative() {
            magnitude.checked_neg()?
        } else {
            magnitude
        };
        i16::try_from(signed).ok()
    } else {
        None
    }
}

fn truncated_f32_magnitude(value: f32) -> Option<u32> {
    // An IEEE-754 `f32` stores a 24-bit significand and a base-two exponent.
    // Rebuilding the integer from those fields gives the same truncate-toward-
    // zero behavior as C's float-to-integer conversion without a narrowing
    // Rust `as` cast. The callers reject negative, non-finite, and out-of-range
    // inputs before reaching this helper. Values below 1.0 have no integer part.
    // This helper only supports magnitudes below 2^24. Its two callers narrow to
    // 16-bit integers first, so their largest accepted magnitude is 65,535.
    let bits = value.to_bits();
    let encoded_exponent = (bits >> 23) & 0xff;
    if encoded_exponent < 127 {
        return Some(0);
    }

    let exponent = encoded_exponent.checked_sub(127)?;
    let significand = (bits & 0x7f_ffff) | (1 << 23);
    significand.checked_shr(23_u32.checked_sub(exponent)?)
}

/// Define a package-local descriptor from generated custom-config metadata.
///
/// Generated offsets stay at this boundary. An offset that does not fit the
/// declared image length creates an inert field: reads and writes return
/// `None` instead of indexing outside the configuration image.
///
/// ```
/// use vescpkg_rs::{
///     CustomConfigFlagField, CustomConfigImage, generated_custom_config_field,
/// };
///
/// const OUT_OF_RANGE: CustomConfigFlagField = generated_custom_config_field!(
///     CustomConfigFlagField,
///     len: 1,
///     offset: 1
/// );
///
/// let image = CustomConfigImage::from_raw_bytes([0]);
/// assert_eq!(OUT_OF_RANGE.read(&image), None);
/// ```
#[macro_export]
macro_rules! generated_custom_config_field {
    ($field:ty, len: $len:expr, offset: $offset:expr) => {
        <$field>::__from_generated::<{ $len }>($offset)
    };
    ($field:ty, len: $len:expr, offset: $offset:expr, scale: $scale:expr) => {
        <$field>::__from_generated::<{ $len }>($offset, $scale)
    };
}

/// Write a batch of generated custom-config fields and report whether all succeeded.
#[macro_export]
macro_rules! set_custom_config_fields {
    ($editor:ident; $($field:expr => $value:expr),+ $(,)?) => {
        {
            let mut updated = true;
            $(updated &= $editor.set($field, $value);)+
            updated
        }
    };
}

/// Define a typed borrowed view over generated custom-config fields.
///
/// The package keeps its field names, semantic types, offsets, scales, and any
/// final value mapping in one declarative list. Invalid generated offsets read
/// as the semantic type's default, matching inert field descriptors.
#[macro_export]
macro_rules! generated_custom_config_view {
    (
        $(#[$attribute:meta])*
        $visibility:vis struct $view:ident<$lifetime:lifetime>(
            &$reference_lifetime:lifetime $image:ty
        );
        $(impl_attributes { $(#[$impl_attribute:meta])* })?
        len: $len:expr;
        fields {
            $(
                $(#[$field_attribute:meta])*
                $field:ident: $field_type:ty => $getter:ident -> $value_type:ty,
                offset: $offset:expr $(, scale: $scale:expr)? $(, map: $map:expr)?;
            )*
        }
    ) => {
        $(#[$attribute])*
        #[repr(transparent)]
        $visibility struct $view<$lifetime>(&$reference_lifetime $image);

        $($(#[$impl_attribute])*)?
        impl $view<'_> {
            $(
                $(#[$field_attribute])*
                $visibility const $field: $field_type = $crate::generated_custom_config_field!(
                    $field_type,
                    len: $len,
                    offset: $offset
                    $(, scale: $scale)?
                );

                $(#[$field_attribute])*
                $visibility fn $getter(self) -> $value_type {
                    let value = Self::$field.__read_or_default(self.0);
                    $(let value = ($map)(value);)?
                    value
                }
            )*
        }
    };
}

/// Define typed generated fields inside an existing custom-config image impl.
#[macro_export]
macro_rules! generated_custom_config_image_fields {
    (
        len: $len:expr;
        visibility: $visibility:vis,
        $(
            $(#[$field_attribute:meta])*
            $field:ident: $field_type:ty => $getter:ident -> $value_type:ty,
            offset: $offset:expr $(, scale: $scale:expr)? $(, map: $map:expr)?;
        )*
    ) => {
        $(
            $(#[$field_attribute])*
            $visibility const $field: $field_type = $crate::generated_custom_config_field!(
                $field_type,
                len: $len,
                offset: $offset
                $(, scale: $scale)?
            );

            $(#[$field_attribute])*
            $visibility fn $getter(&self) -> $value_type {
                let value = Self::$field.__read_or_default(self);
                $(let value = ($map)(value);)?
                value
            }
        )*
    };
}

macro_rules! impl_scaled_config_value {
    ($($value:ty => ($decode:expr, $encode:expr);)*) => {$(
        impl private::Sealed for $value {}

        impl CustomConfigScaledValue for $value {
            fn decode_scaled(value: f32) -> Option<Self> {
                ($decode)(value)
            }

            fn encode_scaled(self) -> f32 {
                ($encode)(self)
            }
        }
    )*};
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn decode_ratio_or_zero(value: f32) -> crate::Ratio {
    crate::Ratio::from_ratio(value).unwrap_or(crate::Ratio::ZERO)
}

impl private::Sealed for crate::Ratio {}

impl CustomConfigScaledValue for crate::Ratio {
    fn decode_scaled(value: f32) -> Option<Self> {
        Self::from_ratio(value).ok()
    }

    fn decode_scaled_or_default(value: f32) -> Self {
        decode_ratio_or_zero(value)
    }

    fn encode_scaled(self) -> f32 {
        self.as_ratio()
    }
}

impl_scaled_config_value! {
    crate::MotorCurrent => (
        |value| Some(Self::new(crate::Current::from_amps(value))),
        |value: Self| value.current().as_amps()
    );
    crate::AngleDegrees => (|value| Some(Self::from_degrees(value)), Self::as_degrees);
    crate::AngularVelocity => (
        |value| Some(Self::from_degrees_per_second(value)),
        Self::as_degrees_per_second
    );
    crate::VescSeconds => (|value| Some(Self::from_seconds(value)), Self::as_seconds);
    crate::Voltage => (|value| Some(Self::from_volts(value)), Self::as_volts);
    crate::Frequency => (|value| Some(Self::from_hertz(value)), Self::as_hertz);
    crate::MahonyPitchGain => (|value| Some(Self::new(value)), Self::value);
    crate::MahonyRollGain => (|value| Some(Self::new(value)), Self::value);
    crate::AngleCurrentGain => (
        |value| Some(Self::new(value)),
        Self::effective_amps_per_degree
    );
    crate::RateCurrentGain => (
        |value| Some(Self::new(value)),
        Self::as_amps_per_degree_per_second
    );
    crate::IntegralCurrentGain => (
        |value| Some(Self::new(value)),
        Self::as_amps_per_degree_per_tick
    );
    crate::PidScale => (|value| Some(Self::new(value)), Self::value);
}

impl<const LEN: usize, T: CustomConfigScaledValue> CustomConfigWritableField<LEN>
    for CustomConfigScaledField<T>
{
    type Value = T;

    fn write_field(
        self,
        editor: &mut CustomConfigEditor<'_, LEN>,
        value: Self::Value,
    ) -> Option<()> {
        self.write(editor, value)
    }
}

macro_rules! writable_config_fields {
    ($($field:ty => $value:ty;)*) => {$(
        impl<const LEN: usize> CustomConfigWritableField<LEN> for $field {
            type Value = $value;

            fn write_field(
                self,
                editor: &mut CustomConfigEditor<'_, LEN>,
                value: Self::Value,
            ) -> Option<()> {
                self.write(editor, value)
            }
        }
    )*};
}

writable_config_fields! {
    CustomConfigDurationField => crate::VescSeconds;
    CustomConfigVoltageField => crate::units::Voltage;
    CustomConfigElectricalSpeedField => super::motion::ElectricalSpeed;
    CustomConfigSampleRateField => crate::SampleRate;
    CustomConfigFlagField => bool;
    CustomConfigWireByteField => WireByte;
}

/// Gear reduction ratio configured for speed/distance calculations.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct GearRatio(f32);

impl GearRatio {
    /// Create a checked positive gear ratio.
    ///
    /// # Errors
    ///
    /// Returns [`GearRatioError`] when `ratio` is not finite and positive.
    pub const fn try_new(ratio: f32) -> Result<Self, GearRatioError> {
        if ratio.is_finite() && ratio > 0.0 {
            Ok(Self(ratio))
        } else {
            Err(GearRatioError { value: ratio })
        }
    }

    /// Return the configured ratio for typed calculations.
    #[must_use]
    pub const fn as_f32(self) -> f32 {
        self.0
    }
}

/// Error returned when a gear ratio is not finite and positive.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GearRatioError {
    value: f32,
}

impl GearRatioError {
    /// Return the rejected ratio.
    #[must_use]
    pub const fn value(self) -> f32 {
        self.value
    }
}

impl core::fmt::Display for GearRatioError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        #[cfg(any(test, feature = "fmt"))]
        {
            write!(f, "{} is not a finite positive gear ratio", self.value)
        }
        #[cfg(not(any(test, feature = "fmt")))]
        {
            f.write_str("gear ratio must be finite and positive")
        }
    }
}

impl core::error::Error for GearRatioError {}

positive_count_type!(
    MotorPoleCount,
    MotorPoleCountError,
    "Configured motor pole count.",
    "Error returned when the motor pole count is zero."
);
unit_type!(
    WheelDiameter,
    Distance,
    distance,
    distance,
    "Configured wheel diameter.",
    "Return the typed wheel diameter without erasing it to a primitive."
);
unit_type!(
    FocMotorResistance,
    Resistance,
    resistance,
    resistance,
    "Configured FOC motor resistance.",
    "Return the typed motor resistance without erasing it to a primitive."
);
unit_type!(
    FocMotorInductance,
    Inductance,
    inductance,
    inductance,
    "Configured FOC motor inductance.",
    "Return the typed motor inductance without erasing it to a primitive."
);
unit_type!(
    FocMotorFluxLinkage,
    FluxLinkage,
    flux_linkage,
    flux_linkage,
    "Configured FOC motor flux linkage.",
    "Return the typed motor flux linkage without erasing it to a primitive."
);

#[cfg(test)]
mod tests {
    use super::{
        CustomConfigCursor, CustomConfigDurationField, CustomConfigElectricalSpeedField,
        CustomConfigEnumField, CustomConfigFlagField, CustomConfigImage, CustomConfigResetField,
        CustomConfigSampleRateField, CustomConfigScaledField, CustomConfigVoltageField,
        CustomConfigWireByteField, WireByte, finite_i16, finite_u16,
    };
    use crate::{ElectricalSpeed, Frequency, Rpm, SampleRate, VescSeconds, Voltage};

    const SIGNATURE: [u8; 4] = [0x90, 0xb7, 0xa9, 0xba];

    crate::generated_custom_config_view! {
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        struct TestConfigView<'a>(&'a CustomConfigImage<3>);
        len: 3;
        fields {
            ENABLED_FIELD: CustomConfigFlagField => enabled -> bool, offset: 0;
            ANGLE_FIELD: CustomConfigScaledField<crate::AngleDegrees> => angle -> crate::AngleDegrees,
                offset: 1, scale: 10.0;
        }
    }

    struct TestConfigImage(CustomConfigImage<3>);

    impl core::ops::Deref for TestConfigImage {
        type Target = CustomConfigImage<3>;

        fn deref(&self) -> &Self::Target {
            &self.0
        }
    }

    impl TestConfigImage {
        crate::generated_custom_config_image_fields! {
            len: 3;
            visibility: pub(super),
            ENABLED_FIELD: CustomConfigFlagField => enabled -> bool, offset: 0;
            ANGLE_FIELD: CustomConfigScaledField<crate::AngleDegrees> => angle -> crate::AngleDegrees,
                offset: 1, scale: 10.0;
            #[cfg(test)]
            BYTE_FIELD: CustomConfigWireByteField => byte -> u8, offset: 2,
                map: WireByte::as_u8;
        }
    }

    #[test]
    fn generated_config_view_owns_typed_fields_and_default_fallbacks() {
        let image = CustomConfigImage::from_raw_bytes([1, 0, 25]);
        let view = TestConfigView(&image);

        assert!(view.enabled());
        assert_eq!(view.angle(), crate::AngleDegrees::from_degrees(2.5));
    }

    #[test]
    fn generated_config_image_fields_read_through_typed_wrapper() {
        let image = TestConfigImage(CustomConfigImage::from_raw_bytes([1, 0, 25]));

        assert!(image.enabled());
        assert_eq!(image.angle(), crate::AngleDegrees::from_degrees(2.5));
        assert_eq!(image.byte(), 25);
    }

    #[test]
    fn config_cursor_decodes_sequential_generated_values() {
        #[derive(Debug, PartialEq, Eq)]
        enum Mode {
            Active,
        }

        impl TryFrom<u8> for Mode {
            type Error = u8;

            fn try_from(value: u8) -> Result<Self, Self::Error> {
                (value == 7).then_some(Self::Active).ok_or(value)
            }
        }

        let mut cursor = CustomConfigCursor::new(&[99, 2, 0x01, 0xf4, 0x13, 0x88, 7], 1);

        assert_eq!(cursor.boolean(), Some(true));
        assert_eq!(cursor.be_u16(), Some(500));
        assert_eq!(
            cursor.scaled_ratio(10_000.0),
            Some(crate::Ratio::from_ratio_const(0.5))
        );
        assert_eq!(cursor.enum_value(), Some(Mode::Active));
        assert_eq!(cursor.offset(), 7);
        assert_eq!(cursor.byte(), None);
        assert_eq!(cursor.offset(), 7);
        assert_eq!(cursor.byte(), None);
        assert_eq!(cursor.offset(), 7);
    }

    #[test]
    fn config_cursor_does_not_advance_past_eof_on_empty_or_short_reads() {
        let mut empty = CustomConfigCursor::new(&[], 0);
        assert_eq!(empty.byte(), None);
        assert_eq!(empty.offset(), 0);
        assert_eq!(empty.be_u16(), None);
        assert_eq!(empty.offset(), 0);

        let mut single = CustomConfigCursor::new(&[0xab], 0);
        assert_eq!(single.be_u16(), None);
        assert_eq!(single.offset(), 1);
        assert_eq!(single.byte(), None);
        assert_eq!(single.offset(), 1);
    }

    #[test]
    fn custom_config_image_protects_signature_during_checked_copy_and_payload_writes() {
        let mut image = CustomConfigImage::<6>::from_serialized(
            &[0x90, 0xb7, 0xa9, 0xba, 0x00, 0x01],
            SIGNATURE,
        )
        .expect("valid signature");

        assert!(!image.copy_from_serialized(&[0x00, 0xb7, 0xa9, 0xba, 0x02, 0x03], SIGNATURE));
        assert!(!image.copy_from_serialized(&SIGNATURE, SIGNATURE));
        assert_eq!(image.as_bytes(), &[0x90, 0xb7, 0xa9, 0xba, 0x00, 0x01]);

        assert!(image.copy_from_serialized(&[0x90, 0xb7, 0xa9, 0xba, 0x02, 0x03], SIGNATURE));
        assert_eq!(image.as_bytes(), &[0x90, 0xb7, 0xa9, 0xba, 0x02, 0x03]);

        assert!(!image.write_payload_bytes(0, &[0x11, 0x22]));
        assert!(!image.write_payload_bytes(3, &[0x11]));
        assert!(!image.write_payload_bytes(5, &[0x11, 0x22]));
        assert!(image.write_payload_bytes(4, &[0xaa, 0xbb]));
        assert_eq!(image.as_bytes(), &[0x90, 0xb7, 0xa9, 0xba, 0xaa, 0xbb]);
    }

    #[test]
    fn scaled_angle_current_gain_encodes_effective_gain() {
        let field = crate::generated_custom_config_field!(
            CustomConfigScaledField<crate::AngleCurrentGain>,
            len: 2,
            offset: 0,
            scale: 10.0
        );
        let mut image = CustomConfigImage::from_raw_bytes([0; 2]);
        let gain = crate::AngleCurrentGain::new(12.0).scaled_by(crate::PidScale::new(0.5));

        assert_eq!(field.write(&mut image.editor(), gain), Some(()));
        assert_eq!(image.as_bytes(), &60_i16.to_be_bytes());
        assert_eq!(field.read(&image), Some(crate::AngleCurrentGain::new(6.0)));
    }

    #[test]
    fn wire_byte_field_round_trips_without_erasing_its_type() {
        let field = crate::generated_custom_config_field!(
            CustomConfigWireByteField,
            len: 1,
            offset: 0
        );
        let mut image = CustomConfigImage::from_raw_bytes([7]);

        assert_eq!(WireByte::from(7), WireByte::new(7));
        assert_eq!(field.read(&image), Some(WireByte::new(7)));
        assert_eq!(
            field.write(&mut image.editor(), WireByte::new(42)),
            Some(())
        );
        assert_eq!(field.read(&image), Some(WireByte::new(42)));
    }

    #[test]
    fn custom_config_image_rejects_wrong_length_or_signature() {
        assert!(CustomConfigImage::<6>::from_serialized(&SIGNATURE, SIGNATURE).is_none());

        let mut bytes = [0x90, 0xb7, 0xa9, 0xba, 0x00, 0x01];
        assert!(CustomConfigImage::<6>::from_serialized(&bytes, SIGNATURE).is_some());

        bytes[0] = 0;
        assert!(CustomConfigImage::<6>::from_serialized(&bytes, SIGNATURE).is_none());
    }

    #[test]
    fn sample_rate_field_decodes_big_endian_hertz() {
        let field = crate::generated_custom_config_field!(
            CustomConfigSampleRateField,
            len: 2,
            offset: 0
        );
        let mut image = CustomConfigImage::from_raw_bytes([0x00, 0xc8]);

        assert_eq!(field.read(&image), Some(SampleRate::from_hertz(200.0)));
        assert_eq!(
            field.write(&mut image.editor(), SampleRate::from_hertz(500.0)),
            Some(()),
        );
        assert_eq!(image.as_bytes(), &[0x01, 0xf4]);
    }

    #[test]
    fn scaled_frequency_field_round_trips_hertz() {
        let field = crate::generated_custom_config_field!(
            CustomConfigScaledField<Frequency>,
            len: 2,
            offset: 0,
            scale: 100.0
        );
        let mut image = CustomConfigImage::from_raw_bytes([0x01, 0xf4]);

        assert_eq!(field.read(&image), Some(Frequency::from_hertz(5.0)));
        assert_eq!(
            field.write(&mut image.editor(), Frequency::from_hertz(7.5)),
            Some(()),
        );
        assert_eq!(image.as_bytes(), &[0x02, 0xee]);
    }

    #[test]
    fn electrical_speed_field_decodes_big_endian_erpm() {
        let field = crate::generated_custom_config_field!(
            CustomConfigElectricalSpeedField,
            len: 2,
            offset: 0
        );
        let mut image = CustomConfigImage::from_raw_bytes([0x30, 0x39]);

        assert_eq!(
            field.read(&image),
            Some(ElectricalSpeed::new(Rpm::from_revolutions_per_minute(
                12_345.0,
            ))),
        );
        let speed = ElectricalSpeed::new(Rpm::from_revolutions_per_minute(5432.0));
        assert_eq!(field.write(&mut image.editor(), speed), Some(()));
        assert_eq!(field.read(&image), Some(speed));
    }

    #[test]
    fn voltage_field_decodes_big_endian_millivolts() {
        let field = crate::generated_custom_config_field!(
            CustomConfigVoltageField,
            len: 2,
            offset: 0
        );
        let mut image = CustomConfigImage::from_raw_bytes([0x0c, 0xe4]);

        assert_eq!(field.read(&image), Some(Voltage::from_volts(3.3)));
        assert_eq!(
            field.write(&mut image.editor(), Voltage::from_volts(4.2)),
            Some(()),
        );
        assert_eq!(field.read(&image), Some(Voltage::from_volts(4.2)));
    }

    #[test]
    fn duration_field_decodes_big_endian_milliseconds() {
        let field = crate::generated_custom_config_field!(
            CustomConfigDurationField,
            len: 2,
            offset: 0
        );
        let mut image = CustomConfigImage::from_raw_bytes([0x04, 0xe2]);

        assert_eq!(field.read(&image), Some(VescSeconds::from_seconds(1.25)));
        assert_eq!(
            field.write(&mut image.editor(), VescSeconds::from_seconds(2.5)),
            Some(()),
        );
        assert_eq!(field.read(&image), Some(VescSeconds::from_seconds(2.5)));
    }

    #[test]
    fn flag_field_reads_and_writes_boolean_values() {
        let mut image = CustomConfigImage::from_raw_bytes([0, 1]);
        let flag = crate::generated_custom_config_field!(
            CustomConfigFlagField,
            len: 2,
            offset: 1
        );

        assert_eq!(flag.read(&image), Some(true));
        assert_eq!(flag.write(&mut image.editor(), false), Some(()));
        assert_eq!(flag.read(&image), Some(false));
    }

    #[test]
    fn config_editor_sets_heterogeneous_typed_fields() {
        let flag = crate::generated_custom_config_field!(
            CustomConfigFlagField,
            len: 3,
            offset: 0
        );
        let speed = crate::generated_custom_config_field!(
            CustomConfigElectricalSpeedField,
            len: 3,
            offset: 1
        );
        let mut image = CustomConfigImage::from_raw_bytes([0; 3]);
        let mut editor = image.editor();

        assert!(editor.set(flag, true));
        assert!(editor.set(
            speed,
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(12_345.0))
        ));
        assert_eq!(image.as_bytes(), &[1, 0x30, 0x39]);
    }

    #[test]
    fn scaled_fields_decode_and_encode_semantic_values() {
        macro_rules! field {
            ($value:ty) => {
                crate::generated_custom_config_field!(
                    CustomConfigScaledField<$value>,
                    len: 2,
                    offset: 0,
                    scale: 10.0
                )
            };
        }

        let mut image = CustomConfigImage::from_raw_bytes([0x00, 0x7b]);

        assert_eq!(
            field!(crate::MotorCurrent).read(&image),
            Some(crate::MotorCurrent::new(crate::Current::from_amps(12.3)))
        );
        assert_eq!(
            field!(crate::AngleDegrees).read(&image),
            Some(crate::AngleDegrees::from_degrees(12.3))
        );
        assert_eq!(
            field!(crate::AngularVelocity).read(&image),
            Some(crate::AngularVelocity::from_degrees_per_second(12.3))
        );
        assert_eq!(
            field!(crate::VescSeconds).read(&image),
            Some(crate::VescSeconds::from_seconds(12.3))
        );
        assert_eq!(
            field!(crate::Voltage).read(&image),
            Some(crate::Voltage::from_volts(12.3))
        );
        assert_eq!(
            field!(crate::MahonyPitchGain).read(&image),
            Some(crate::MahonyPitchGain::new(12.3))
        );
        assert_eq!(
            field!(crate::MahonyRollGain).read(&image),
            Some(crate::MahonyRollGain::new(12.3))
        );
        assert_eq!(
            field!(crate::AngleCurrentGain).read(&image),
            Some(crate::AngleCurrentGain::new(12.3))
        );
        assert_eq!(
            field!(crate::RateCurrentGain).read(&image),
            Some(crate::RateCurrentGain::new(12.3))
        );
        assert_eq!(
            field!(crate::IntegralCurrentGain).read(&image),
            Some(crate::IntegralCurrentGain::new(12.3))
        );
        assert_eq!(
            field!(crate::PidScale).read(&image),
            Some(crate::PidScale::new(12.3))
        );

        image = CustomConfigImage::from_raw_bytes([0x00, 0x08]);
        assert_eq!(
            field!(crate::Ratio).read(&image),
            Some(crate::Ratio::from_ratio_const(0.8))
        );
        assert_eq!(
            field!(crate::Ratio).write(&mut image.editor(), crate::Ratio::from_ratio_const(0.5)),
            Some(())
        );
        assert_eq!(image.as_bytes(), &[0x00, 0x05]);

        field!(crate::AngleDegrees)
            .write(&mut image.editor(), crate::AngleDegrees::from_degrees(-4.2))
            .expect("valid generated field");
        assert_eq!(image.as_bytes(), &[0xff, 0xd6]);
    }

    #[test]
    fn config_fields_reject_incomplete_or_unrepresentable_values() {
        let image = CustomConfigImage::from_raw_bytes([0x12]);
        assert_eq!(image.be_u16_at(0), None);
        assert_eq!(image.be_u16_at(usize::MAX), None);

        let mut image = CustomConfigImage::from_raw_bytes([0_u8; 2]);
        assert!(
            crate::generated_custom_config_field!(
                CustomConfigDurationField,
                len: 2,
                offset: 0
            )
            .write(&mut image.editor(), crate::VescSeconds::from_seconds(-1.0))
            .is_none()
        );
        assert!(
            crate::generated_custom_config_field!(CustomConfigVoltageField, len: 2, offset: 0)
                .write(
                    &mut image.editor(),
                    crate::units::Voltage::from_volts(f32::INFINITY)
                )
                .is_none()
        );
        assert!(
            crate::generated_custom_config_field!(
                CustomConfigSampleRateField,
                len: 2,
                offset: 0
            )
            .write(&mut image.editor(), crate::SampleRate::from_hertz(f32::NAN))
            .is_none()
        );
        assert!(
            crate::generated_custom_config_field!(
                CustomConfigScaledField<crate::AngleDegrees>,
                len: 2,
                offset: 0,
                scale: 10.0
            )
            .write(
                &mut image.editor(),
                crate::AngleDegrees::from_degrees(4_000.0)
            )
            .is_none()
        );
    }

    #[test]
    fn field_batch_reports_whether_every_generated_write_succeeded() {
        let first = crate::generated_custom_config_field!(
            CustomConfigFlagField,
            len: 2,
            offset: 0
        );
        let second = crate::generated_custom_config_field!(
            CustomConfigFlagField,
            len: 2,
            offset: 1
        );
        let invalid = crate::generated_custom_config_field!(
            CustomConfigFlagField,
            len: 2,
            offset: 2
        );
        let mut image = CustomConfigImage::from_raw_bytes([0; 2]);
        let mut editor = image.editor();

        assert!(crate::set_custom_config_fields!(editor;
            first => true,
            second => true,
        ));
        assert!(!crate::set_custom_config_fields!(editor;
            first => false,
            invalid => true,
        ));
        assert_eq!(image.as_bytes(), &[0, 1]);
    }

    #[test]
    fn finite_integer_conversions_document_wire_rounding_and_bounds() {
        assert_eq!(finite_u16(12.9), Some(12));
        assert_eq!(finite_u16(f32::from(u16::MAX)), Some(u16::MAX));
        assert_eq!(finite_u16(65_536.0), None);
        assert_eq!(finite_u16(-1.0), None);
        assert_eq!(finite_u16(f32::INFINITY), None);

        assert_eq!(finite_i16(-12.9), Some(-12));
        assert_eq!(finite_i16(f32::from(i16::MIN)), Some(i16::MIN));
        assert_eq!(finite_i16(f32::from(i16::MAX)), Some(i16::MAX));
        assert_eq!(finite_i16(-32_769.0), None);
        assert_eq!(finite_i16(32_768.0), None);
        assert_eq!(finite_i16(f32::NAN), None);

        // `0.59 * 100.0` evaluates below 59.0 in `f32`; nearest rounding preserves it.
        assert_eq!(super::finite_rounded_i16(0.59_f32 * 100.0), Some(59));
        assert_eq!(super::finite_rounded_i16(-0.59_f32 * 100.0), Some(-59));
        assert_eq!(super::finite_rounded_u16(0.59_f32 * 100.0), Some(59));
        assert_eq!(super::finite_rounded_u16(-0.2), None);
        assert_eq!(super::finite_rounded_u16(-0.0), Some(0));
    }

    #[test]
    fn wire_byte_maps_directly_into_semantic_scaled_values() {
        let byte = super::WireByte::new(42);

        assert_eq!(
            byte.scaled(0.5, -1.0, crate::AngleDegrees::from_degrees),
            crate::AngleDegrees::from_degrees(20.0)
        );
        assert_eq!(
            byte.scaled_ratio(1.0, 2.0, -1.0, crate::AngleDegrees::from_degrees),
            crate::AngleDegrees::from_degrees(20.0)
        );
    }

    #[test]
    fn wire_byte_uses_default_only_for_zero_before_scaling() {
        let default = crate::AngleDegrees::from_degrees(2.0);

        assert_eq!(
            super::WireByte::new(0).scaled_or(default, 0.1, crate::AngleDegrees::from_degrees),
            default,
        );
        assert_eq!(
            super::WireByte::new(30).scaled_or(default, 0.1, crate::AngleDegrees::from_degrees),
            crate::AngleDegrees::from_degrees(3.0),
        );
    }

    #[test]
    fn wire_byte_extracts_protocol_nibbles() {
        assert_eq!(
            super::WireByte::nibbles(0xab),
            (super::WireByte::new(0x0b), super::WireByte::new(0x0a))
        );
        assert_eq!(super::WireByte::low_nibble(0xab).as_u8(), 0x0b);
        assert_eq!(super::WireByte::high_nibble(0xab).as_u8(), 0x0a);
        assert_eq!(
            super::WireByte::low_nibble(0xab)
                .divided(2.0, -1.0, crate::AngleDegrees::from_degrees,),
            crate::AngleDegrees::from_degrees(4.5),
        );
    }

    #[test]
    fn wire_byte_uses_zero_for_invalid_ratio_denominators() {
        for denominator in [0.0, f32::INFINITY, f32::NEG_INFINITY, f32::NAN] {
            assert_eq!(
                super::WireByte::new(42).scaled_ratio(
                    1.0,
                    denominator,
                    0.0,
                    crate::AngleDegrees::from_degrees,
                ),
                crate::AngleDegrees::ZERO
            );
        }
    }

    #[test]
    fn enum_and_reset_fields_hide_generated_storage() {
        #[derive(Debug, PartialEq, Eq)]
        enum Mode {
            Known,
            Unknown(u8),
        }

        impl From<u8> for Mode {
            fn from(value: u8) -> Self {
                if value == 1 {
                    Self::Known
                } else {
                    Self::Unknown(value)
                }
            }
        }

        impl From<Mode> for u8 {
            fn from(value: Mode) -> Self {
                match value {
                    Mode::Known => 1,
                    Mode::Unknown(value) => value,
                }
            }
        }

        let mut image = CustomConfigImage::from_raw_bytes([7, 0x12, 0x34]);
        crate::generated_custom_config_field!(
            CustomConfigEnumField<Mode>,
            len: 3,
            offset: 0
        )
        .write(&mut image.editor(), Mode::Known)
        .expect("valid generated field");
        assert_eq!(
            crate::generated_custom_config_field!(
                CustomConfigEnumField<Mode>,
                len: 3,
                offset: 0
            )
            .read(&image),
            Some(Mode::Known)
        );

        crate::generated_custom_config_field!(CustomConfigResetField, len: 3, offset: 1)
            .clear(&mut image.editor())
            .expect("valid generated field");
        assert_eq!(image.as_bytes(), &[1, 0, 0]);
    }

    #[test]
    fn gear_ratio_rejects_non_finite_values() {
        assert!(super::GearRatio::try_new(f32::INFINITY).is_err());
        assert!(super::GearRatio::try_new(f32::NEG_INFINITY).is_err());
        assert!(super::GearRatio::try_new(f32::NAN).is_err());
    }

    #[test]
    fn large_offsets_fall_back_from_packed_pow10_reader() {
        let mut bytes = [0_u8; 8_194];
        bytes[8_191..8_193].copy_from_slice(&1_250_u16.to_be_bytes());
        let image = CustomConfigImage::from_raw_bytes(bytes);

        let duration_8191 = crate::generated_custom_config_field!(
            CustomConfigDurationField,
            len: 8_194,
            offset: 8_191
        );
        let voltage_8191 = crate::generated_custom_config_field!(
            CustomConfigVoltageField,
            len: 8_194,
            offset: 8_191
        );
        let erpm_8191 = crate::generated_custom_config_field!(
            CustomConfigElectricalSpeedField,
            len: 8_194,
            offset: 8_191
        );
        let rate_8191 = crate::generated_custom_config_field!(
            CustomConfigSampleRateField,
            len: 8_194,
            offset: 8_191
        );
        let scaled_8191 = crate::generated_custom_config_field!(
            CustomConfigScaledField<crate::AngleDegrees>,
            len: 8_194,
            offset: 8_191,
            scale: 100.0
        );

        assert_eq!(
            duration_8191.__read_or_default(&image),
            crate::VescSeconds::from_seconds(1.25)
        );
        assert_eq!(
            voltage_8191.__read_or_default(&image),
            crate::units::Voltage::from_volts(1.25)
        );
        assert_eq!(
            erpm_8191.__read_or_default(&image),
            crate::ElectricalSpeed::new(crate::units::Rpm::from_revolutions_per_minute(1_250.0))
        );
        assert_eq!(
            rate_8191.__read_or_default(&image),
            crate::SampleRate::from_hertz(1_250.0)
        );
        assert_eq!(
            scaled_8191.__read_or_default(&image),
            crate::AngleDegrees::from_degrees(12.5)
        );

        let mut bytes_8192 = [0_u8; 8_194];
        bytes_8192[8_192..8_194].copy_from_slice(&2_500_u16.to_be_bytes());
        let image_8192 = CustomConfigImage::from_raw_bytes(bytes_8192);
        let duration_8192 = crate::generated_custom_config_field!(
            CustomConfigDurationField,
            len: 8_194,
            offset: 8_192
        );
        let scaled_8192 = crate::generated_custom_config_field!(
            CustomConfigScaledField<crate::AngleDegrees>,
            len: 8_194,
            offset: 8_192,
            scale: 100.0
        );
        assert_eq!(
            duration_8192.__read_or_default(&image_8192),
            crate::VescSeconds::from_seconds(2.5)
        );
        assert_eq!(
            scaled_8192.__read_or_default(&image_8192),
            crate::AngleDegrees::from_degrees(25.0)
        );

        let out_of_bounds = crate::generated_custom_config_field!(
            CustomConfigDurationField,
            len: 8_194,
            offset: 8_193
        );
        assert_eq!(out_of_bounds.read(&image_8192), None);
        assert_eq!(
            out_of_bounds.__read_or_default(&image_8192),
            crate::VescSeconds::default()
        );
        let small_image = CustomConfigImage::from_raw_bytes([0xff_u8; 4]);
        assert_eq!(duration_8192.read(&small_image), None);
        assert_eq!(
            duration_8192.__read_or_default(&small_image),
            crate::VescSeconds::default()
        );
    }

    #[test]
    #[expect(
        clippy::large_stack_arrays,
        reason = "host test exercises u16::MAX sentinel on a 65538-byte config image"
    )]
    fn invalid_offset_sentinel_stays_inert_on_large_images() {
        let mut image = CustomConfigImage::from_raw_bytes([0xff_u8; 65_538]);
        let sentinel_flag = crate::generated_custom_config_field!(
            CustomConfigFlagField,
            len: 4,
            offset: 4
        );
        let high_flag = crate::generated_custom_config_field!(
            CustomConfigFlagField,
            len: 65_538,
            offset: 65_535
        );
        let high_byte = crate::generated_custom_config_field!(
            CustomConfigWireByteField,
            len: 65_538,
            offset: 65_535
        );
        let high_enum = crate::generated_custom_config_field!(
            CustomConfigEnumField<u8>,
            len: 65_538,
            offset: 65_535
        );
        let high_reset = crate::generated_custom_config_field!(
            CustomConfigResetField,
            len: 65_538,
            offset: 65_535
        );
        let high_duration = crate::generated_custom_config_field!(
            CustomConfigDurationField,
            len: 65_538,
            offset: 65_535
        );
        let high_scaled = crate::generated_custom_config_field!(
            CustomConfigScaledField<crate::AngleDegrees>,
            len: 65_538,
            offset: 65_535,
            scale: 100.0
        );

        assert_eq!(sentinel_flag.read(&image), None);
        assert!(!sentinel_flag.__read_or_default(&image));
        assert_eq!(high_flag.read(&image), None);
        assert_eq!(high_byte.read(&image), None);
        assert_eq!(high_enum.read(&image), None);
        assert_eq!(high_duration.read(&image), None);
        assert_eq!(
            high_duration.__read_or_default(&image),
            crate::VescSeconds::default()
        );
        assert_eq!(high_scaled.read(&image), None);
        assert_eq!(
            high_scaled.__read_or_default(&image),
            crate::AngleDegrees::default()
        );

        let mut editor = image.editor();
        assert_eq!(sentinel_flag.write(&mut editor, false), None);
        assert_eq!(high_flag.write(&mut editor, false), None);
        assert_eq!(high_byte.write(&mut editor, WireByte::new(0)), None);
        assert_eq!(high_enum.write(&mut editor, 0), None);
        assert_eq!(high_reset.clear(&mut editor), None);
        assert_eq!(
            high_duration.write(&mut editor, crate::VescSeconds::from_seconds(1.0)),
            None
        );
        assert_eq!(
            high_scaled.write(&mut editor, crate::AngleDegrees::from_degrees(1.0)),
            None
        );
        assert!(!editor.set_raw_u8(high_byte.raw_field(), 0));
        assert!(!editor.set_raw_u16(high_duration.raw_field(), 0));
        assert!(!editor.set_raw_i16(high_scaled.raw_field(), 0));
        assert_eq!(&image.as_bytes()[65_535..], &[0xff, 0xff, 0xff]);
    }
}
