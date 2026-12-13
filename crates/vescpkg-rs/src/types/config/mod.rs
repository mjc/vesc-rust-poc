//! Configuration semantic wrappers, enums, and generated custom-config fields.

mod custom_config;
#[cfg(test)]
mod tests;
mod wire_byte;

use core::num::NonZeroU16;
use core::ops::Mul;

use crate::units::Voltage;

pub use custom_config::{
    CustomConfigCodec, CustomConfigCodecField, CustomConfigCursor, CustomConfigDurationField,
    CustomConfigEditableField, CustomConfigEditor, CustomConfigElectricalSpeedField,
    CustomConfigEnumField, CustomConfigFlagField, CustomConfigImage, CustomConfigRawField,
    CustomConfigResetField, CustomConfigSampleRateField, CustomConfigScaledField,
    CustomConfigScaledValue, CustomConfigVoltageField, CustomConfigWireByteField,
    CustomConfigWireU16Field, CustomConfigWritableField,
};
pub use wire_byte::WireByte;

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
        pub struct $name(NonZeroU16);

        impl $name {
            /// Wrap a pre-validated non-zero count.
            #[must_use]
            pub const fn new(count: NonZeroU16) -> Self {
                Self(count)
            }

            /// Create a checked non-zero count.
            ///
            /// # Errors
            ///
            /// Returns an error when `count` is zero.
            pub const fn try_new(count: u16) -> Result<Self, $error> {
                match NonZeroU16::new(count) {
                    Some(count) => Ok(Self(count)),
                    None => Err($error { value: count }),
                }
            }

            /// Return the underlying [`NonZeroU16`].
            #[must_use]
            pub const fn get(self) -> NonZeroU16 {
                self.0
            }

            /// Encode the count for the firmware boundary.
            #[must_use]
            pub const fn as_u16(self) -> u16 {
                self.0.get()
            }
        }

        impl From<NonZeroU16> for $name {
            fn from(count: NonZeroU16) -> Self {
                Self(count)
            }
        }

        impl TryFrom<u16> for $name {
            type Error = $error;

            fn try_from(count: u16) -> Result<Self, Self::Error> {
                Self::try_new(count)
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

        impl core::fmt::Display for $error {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.write_str(concat!(stringify!($name), " must be non-zero"))
            }
        }

        impl core::error::Error for $error {}
    };
}

/// Gear reduction ratio configured for speed/distance calculations.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct GearRatio(f32);

impl GearRatio {
    /// Direct-drive gear ratio (`1.0`).
    pub const UNITY: Self = Self(1.0);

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

    /// Return this gear ratio as a normalized [`Ratio`](crate::Ratio) when it is `<= 1.0`.
    #[must_use]
    pub const fn as_ratio(self) -> Option<crate::Ratio> {
        match crate::Ratio::from_ratio(self.0) {
            Ok(ratio) => Some(ratio),
            Err(_) => None,
        }
    }

    /// Return the configured ratio for explicit firmware and API boundaries.
    #[must_use]
    pub const fn as_f32(self) -> f32 {
        self.0
    }
}

impl TryFrom<crate::Ratio> for GearRatio {
    type Error = GearRatioError;

    fn try_from(ratio: crate::Ratio) -> Result<Self, Self::Error> {
        Self::try_new(ratio.as_ratio())
    }
}

impl Mul<GearRatio> for crate::Rpm {
    type Output = Self;

    fn mul(self, rhs: GearRatio) -> Self::Output {
        self.scaled_by(rhs.0)
    }
}

impl Mul<crate::Rpm> for GearRatio {
    type Output = crate::Rpm;

    fn mul(self, rhs: crate::Rpm) -> Self::Output {
        rhs.scaled_by(self.0)
    }
}

impl core::ops::Div<GearRatio> for crate::Rpm {
    type Output = Self;

    fn div(self, rhs: GearRatio) -> Self::Output {
        Self::from_revolutions_per_minute(self.as_revolutions_per_minute() / rhs.0)
    }
}

impl Mul<GearRatio> for crate::Speed {
    type Output = Self;

    fn mul(self, rhs: GearRatio) -> Self::Output {
        self.scaled_by(rhs.0)
    }
}

impl Mul<crate::Speed> for GearRatio {
    type Output = crate::Speed;

    fn mul(self, rhs: crate::Speed) -> Self::Output {
        rhs.scaled_by(self.0)
    }
}

impl core::ops::Div<GearRatio> for crate::Speed {
    type Output = Self;

    fn div(self, rhs: GearRatio) -> Self::Output {
        Self::from_meters_per_second(self.as_meters_per_second() / rhs.0)
    }
}

impl Mul<GearRatio> for crate::Distance {
    type Output = Self;

    fn mul(self, rhs: GearRatio) -> Self::Output {
        self.scaled_by(rhs.0)
    }
}

impl Mul<crate::Distance> for GearRatio {
    type Output = crate::Distance;

    fn mul(self, rhs: crate::Distance) -> Self::Output {
        rhs.scaled_by(self.0)
    }
}

impl core::ops::Div<GearRatio> for crate::Distance {
    type Output = Self;

    fn div(self, rhs: GearRatio) -> Self::Output {
        Self::from_meters(self.as_meters() / rhs.0)
    }
}

impl Mul<GearRatio> for crate::units::Torque {
    type Output = Self;

    fn mul(self, rhs: GearRatio) -> Self::Output {
        self.scaled_by(rhs.0)
    }
}

impl Mul<crate::units::Torque> for GearRatio {
    type Output = crate::units::Torque;

    fn mul(self, rhs: crate::units::Torque) -> Self::Output {
        rhs.scaled_by(self.0)
    }
}

impl Mul<GearRatio> for crate::MotorTorque {
    type Output = Self;

    fn mul(self, rhs: GearRatio) -> Self::Output {
        self.scaled_by(rhs.0)
    }
}

impl Mul<crate::MotorTorque> for GearRatio {
    type Output = crate::MotorTorque;

    fn mul(self, rhs: crate::MotorTorque) -> Self::Output {
        rhs.scaled_by(self.0)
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
    BatteryCellCount,
    BatteryCellCountError,
    "Positive number of series-connected battery cells.",
    "Error returned when the battery cell count is zero."
);

impl Mul<BatteryCellCount> for Voltage {
    type Output = Voltage;

    fn mul(self, rhs: BatteryCellCount) -> Self::Output {
        Voltage::from_volts(self.as_volts() * f32::from(rhs.as_u16()))
    }
}

impl Mul<Voltage> for BatteryCellCount {
    type Output = Voltage;

    fn mul(self, rhs: Voltage) -> Self::Output {
        Voltage::from_volts(rhs.as_volts() * f32::from(self.as_u16()))
    }
}

positive_count_type!(
    MotorPoleCount,
    MotorPoleCountError,
    "Configured motor pole count.",
    "Error returned when the motor pole count is zero."
);
