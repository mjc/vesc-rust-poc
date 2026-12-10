//! Motor-domain semantic wrappers.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use crate::MotorPoleCount;
use crate::units::{Current, FluxLinkage, Torque, Voltage};

/// Signed motor torque in newton-metres.
#[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct MotorTorque(Torque);

impl MotorTorque {
    /// Zero motor torque.
    pub const ZERO: Self = Self(Torque::ZERO);

    /// Wrap a generic [`Torque`] with motor-domain meaning.
    #[must_use]
    pub const fn new(torque: Torque) -> Self {
        Self(torque)
    }

    /// Return the underlying generic [`Torque`].
    #[must_use]
    pub const fn torque(self) -> Torque {
        self.0
    }

    /// Build a signed motor-torque value from newton-metres.
    #[must_use]
    pub const fn from_newton_meters(newton_meters: f32) -> Self {
        Self(Torque::from_newton_meters(newton_meters))
    }

    /// Return this motor torque in newton-metres.
    #[must_use]
    pub const fn as_newton_meters(self) -> f32 {
        self.0.as_newton_meters()
    }

    /// Return the torque magnitude.
    #[must_use]
    pub const fn abs(self) -> Self {
        Self(self.0.abs())
    }

    /// Return whether the torque is negative.
    #[must_use]
    pub const fn is_negative(self) -> bool {
        self.0.is_negative()
    }

    /// Return whether the torque is positive.
    #[must_use]
    pub const fn is_positive(self) -> bool {
        self.0.is_positive()
    }

    /// Return whether the torque is exactly zero.
    #[must_use]
    pub const fn is_zero(self) -> bool {
        self.0.is_zero()
    }

    /// Return whether the torque is finite.
    #[must_use]
    pub const fn is_finite(self) -> bool {
        self.0.is_finite()
    }

    /// Return a factor carrying the torque sign.
    #[must_use]
    pub const fn signum(self) -> f32 {
        self.0.signum()
    }

    /// Add another torque.
    #[must_use]
    pub fn plus(self, other: Self) -> Self {
        Self(self.0 + other.0)
    }

    /// Subtract another torque.
    #[must_use]
    pub fn minus(self, other: Self) -> Self {
        Self(self.0 - other.0)
    }

    /// Scale this torque.
    #[must_use]
    pub const fn scaled_by(self, factor: f32) -> Self {
        Self(self.0.scaled_by(factor))
    }

    /// Linearly interpolate toward a target torque.
    #[must_use]
    pub fn lerp(self, target: Self, alpha: f32) -> Self {
        Self(self.0.lerp(target.0, alpha))
    }

    /// Return the smaller motor torque.
    #[must_use]
    pub fn min(self, rhs: Self) -> Self {
        Self(self.0.min(rhs.0))
    }

    /// Return the larger motor torque.
    #[must_use]
    pub fn max(self, rhs: Self) -> Self {
        Self(self.0.max(rhs.0))
    }
}

/// Positive motor-torque limit magnitude.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct MotorTorqueLimit(MotorTorque);

impl MotorTorqueLimit {
    /// Normalize a configured torque limit to its positive magnitude.
    #[must_use]
    pub const fn new(torque: MotorTorque) -> Self {
        Self(torque.abs())
    }

    /// Construct from a newton-meter limit magnitude.
    #[must_use]
    pub const fn from_newton_meters(newton_meters: f32) -> Self {
        Self(MotorTorque::from_newton_meters(newton_meters).abs())
    }

    /// Return the positive limit magnitude in newton-meters.
    #[must_use]
    pub const fn as_newton_meters(self) -> f32 {
        self.0.as_newton_meters()
    }

    /// Return the positive torque-limit magnitude.
    #[must_use]
    pub const fn torque(self) -> MotorTorque {
        self.0
    }

    /// Clamp signed motor torque to this positive magnitude.
    #[must_use]
    pub fn clamp(self, torque: MotorTorque) -> MotorTorque {
        let limit = self.0.as_newton_meters().abs();
        let value = torque.as_newton_meters();
        let clamped = if value < -limit {
            -limit
        } else if value > limit {
            limit
        } else {
            value
        };
        MotorTorque::from_newton_meters(clamped)
    }
}

/// Motor torque produced per ampere of phase current.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct MotorTorqueConstant(f32);

impl MotorTorqueConstant {
    /// Unity motor torque constant (`1.0 N·m/A`).
    pub const UNITY: Self = Self(1.0);

    /// Build a checked positive motor torque constant from newton-metres per ampere.
    #[must_use]
    pub const fn try_from_newton_meters_per_amp(newton_meters_per_amp: f32) -> Option<Self> {
        if newton_meters_per_amp.is_finite() && newton_meters_per_amp > 0.0 {
            Some(Self(newton_meters_per_amp))
        } else {
            None
        }
    }

    /// Return the torque constant in newton-metres per ampere.
    #[must_use]
    pub const fn as_newton_meters_per_amp(self) -> f32 {
        self.0
    }

    /// Derive a motor torque constant from VESC FOC flux linkage and pole count.
    ///
    /// Firmware older than 6.06 returns zero or near-zero flux linkage, so
    /// callers expecting a compatibility fallback should map `None` to it.
    #[must_use]
    pub fn try_from_foc_params(
        flux_linkage: FluxLinkage,
        pole_count: MotorPoleCount,
    ) -> Option<Self> {
        let webers = flux_linkage.as_webers();
        (webers.is_finite() && webers > 0.001).then(|| {
            Self::try_from_newton_meters_per_amp(
                1.5 * 0.5 * f32::from(pole_count.as_u16()) * webers,
            )
        })?
    }

    /// Convert phase current to motor torque.
    #[must_use]
    pub fn torque_from_current(self, current: Current) -> MotorTorque {
        MotorTorque::from_newton_meters(current.as_amps() * self.0)
    }

    /// Convert motor torque to phase current.
    ///
    /// Every constructible [`MotorTorqueConstant`] is finite and strictly
    /// positive, so this conversion cannot divide by zero.
    #[must_use]
    pub fn current_from_torque(self, torque: MotorTorque) -> Current {
        Current::from_amps(torque.as_newton_meters() / self.0)
    }

    /// Convert typed motor current to motor torque.
    #[must_use]
    pub fn torque_from_motor_current(self, current: MotorCurrent) -> MotorTorque {
        self.torque_from_current(current.current())
    }

    /// Convert motor torque to typed motor current.
    #[must_use]
    pub fn motor_current_from_torque(self, torque: MotorTorque) -> MotorCurrent {
        MotorCurrent::new(self.current_from_torque(torque))
    }

    /// Convert a motor-current limit to a motor-torque limit.
    #[must_use]
    pub fn torque_limit_from_current_limit(self, limit: MotorCurrentLimit) -> MotorTorqueLimit {
        MotorTorqueLimit::new(self.torque_from_current(limit.current()))
    }

    /// Scale this torque constant through a drivetrain gear ratio (`k_t_wheel = k_t * gear_ratio`).
    #[must_use]
    pub const fn with_gear_ratio(self, gear_ratio: crate::GearRatio) -> Option<Self> {
        Self::try_from_newton_meters_per_amp(self.0 * gear_ratio.as_f32())
    }
}

impl core::ops::Div for MotorTorqueConstant {
    type Output = f32;

    fn div(self, rhs: Self) -> Self::Output {
        self.0 / rhs.0
    }
}

impl MotorTorque {
    /// Clamp this signed torque to a positive limit magnitude.
    #[must_use]
    pub fn clamped_to(self, limit: MotorTorqueLimit) -> Self {
        limit.clamp(self)
    }
}

impl core::ops::Add for MotorTorque {
    type Output = Self;

    fn add(self, rhs: Self) -> Self::Output {
        Self(self.0 + rhs.0)
    }
}

impl core::ops::AddAssign for MotorTorque {
    fn add_assign(&mut self, rhs: Self) {
        self.0 += rhs.0;
    }
}

impl core::ops::Sub for MotorTorque {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self::Output {
        Self(self.0 - rhs.0)
    }
}

impl core::ops::SubAssign for MotorTorque {
    fn sub_assign(&mut self, rhs: Self) {
        self.0 -= rhs.0;
    }
}

impl core::ops::Mul<f32> for MotorTorque {
    type Output = Self;

    fn mul(self, rhs: f32) -> Self::Output {
        Self(self.0 * rhs)
    }
}

impl core::ops::MulAssign<f32> for MotorTorque {
    fn mul_assign(&mut self, rhs: f32) {
        self.0 *= rhs;
    }
}

impl core::ops::Div<f32> for MotorTorque {
    type Output = Self;

    fn div(self, rhs: f32) -> Self::Output {
        Self(self.0 / rhs)
    }
}

impl core::ops::DivAssign<f32> for MotorTorque {
    fn div_assign(&mut self, rhs: f32) {
        self.0 /= rhs;
    }
}

impl core::ops::Neg for MotorTorque {
    type Output = Self;

    fn neg(self) -> Self::Output {
        Self(-self.0)
    }
}

impl core::ops::Mul<crate::units::Ratio> for MotorTorque {
    type Output = Self;

    fn mul(self, rhs: crate::units::Ratio) -> Self::Output {
        Self(self.0 * rhs)
    }
}

impl core::ops::Mul<MotorTorque> for crate::units::Ratio {
    type Output = MotorTorque;

    fn mul(self, rhs: MotorTorque) -> Self::Output {
        MotorTorque(self * rhs.0)
    }
}

impl core::ops::Mul<crate::units::SignedRatio> for MotorTorque {
    type Output = Self;

    fn mul(self, rhs: crate::units::SignedRatio) -> Self::Output {
        Self(self.0 * rhs)
    }
}

impl core::ops::Mul<MotorTorque> for crate::units::SignedRatio {
    type Output = MotorTorque;

    fn mul(self, rhs: MotorTorque) -> Self::Output {
        MotorTorque(self * rhs.0)
    }
}

macro_rules! current_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(Current);

        impl $name {
            /// Zero current in this domain.
            pub const ZERO: Self = Self(Current::ZERO);

            /// Construct directly from amps.
            #[must_use]
            pub const fn from_amps(amps: f32) -> Self {
                Self(Current::from_amps(amps))
            }

            /// Return the current in amps.
            #[must_use]
            pub const fn as_amps(self) -> f32 {
                self.0.as_amps()
            }

            /// Wrap a generic current with VESC-domain meaning.
            #[must_use]
            pub const fn new(current: Current) -> Self {
                Self(current)
            }

            /// Return the typed current without erasing it to a primitive.
            #[must_use]
            pub const fn current(self) -> Current {
                self.0
            }

            /// Return the absolute current while preserving the domain wrapper.
            #[must_use]
            pub const fn abs(self) -> Self {
                Self(self.0.abs())
            }

            /// Return true when this current is greater than zero.
            #[must_use]
            pub const fn is_positive(self) -> bool {
                self.0.is_positive()
            }

            /// Return true when this current is less than zero.
            #[must_use]
            pub const fn is_negative(self) -> bool {
                self.0.is_negative()
            }

            /// Return true when this current is exactly zero.
            #[must_use]
            pub const fn is_zero(self) -> bool {
                self.0.is_zero()
            }

            /// Return true when the wrapped current is finite.
            #[must_use]
            pub const fn is_finite(self) -> bool {
                self.0.is_finite()
            }

            /// Linearly interpolate toward `target` by `alpha`.
            #[must_use]
            pub fn lerp(self, target: Self, alpha: f32) -> Self {
                Self(self.0.lerp(target.0, alpha))
            }
        }

        impl core::ops::Add for $name {
            type Output = Self;

            fn add(self, rhs: Self) -> Self::Output {
                Self(self.0 + rhs.0)
            }
        }

        impl core::ops::AddAssign for $name {
            fn add_assign(&mut self, rhs: Self) {
                self.0 += rhs.0;
            }
        }

        impl core::ops::Sub for $name {
            type Output = Self;

            fn sub(self, rhs: Self) -> Self::Output {
                Self(self.0 - rhs.0)
            }
        }

        impl core::ops::SubAssign for $name {
            fn sub_assign(&mut self, rhs: Self) {
                self.0 -= rhs.0;
            }
        }

        impl core::ops::Mul<f32> for $name {
            type Output = Self;

            fn mul(self, rhs: f32) -> Self::Output {
                Self(self.0 * rhs)
            }
        }

        impl core::ops::MulAssign<f32> for $name {
            fn mul_assign(&mut self, rhs: f32) {
                self.0 *= rhs;
            }
        }

        impl core::ops::Div<f32> for $name {
            type Output = Self;

            fn div(self, rhs: f32) -> Self::Output {
                Self(self.0 / rhs)
            }
        }

        impl core::ops::DivAssign<f32> for $name {
            fn div_assign(&mut self, rhs: f32) {
                self.0 /= rhs;
            }
        }

        impl core::ops::Neg for $name {
            type Output = Self;

            fn neg(self) -> Self::Output {
                Self(-self.0)
            }
        }

        impl core::ops::Mul<crate::units::Ratio> for $name {
            type Output = Self;

            fn mul(self, rhs: crate::units::Ratio) -> Self::Output {
                Self(self.0 * rhs)
            }
        }

        impl core::ops::Mul<$name> for crate::units::Ratio {
            type Output = $name;

            fn mul(self, rhs: $name) -> Self::Output {
                $name(self * rhs.0)
            }
        }

        impl core::ops::Mul<crate::units::SignedRatio> for $name {
            type Output = Self;

            fn mul(self, rhs: crate::units::SignedRatio) -> Self::Output {
                Self(self.0 * rhs)
            }
        }

        impl core::ops::Mul<$name> for crate::units::SignedRatio {
            type Output = $name;

            fn mul(self, rhs: $name) -> Self::Output {
                $name(self * rhs.0)
            }
        }
    };
}

macro_rules! voltage_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(Voltage);

        impl $name {
            /// Zero voltage in this domain.
            pub const ZERO: Self = Self(Voltage::ZERO);

            /// Construct directly from volts.
            #[must_use]
            pub const fn from_volts(volts: f32) -> Self {
                Self(Voltage::from_volts(volts))
            }

            /// Return the voltage in volts.
            #[must_use]
            pub const fn as_volts(self) -> f32 {
                self.0.as_volts()
            }

            /// Wrap a generic voltage with VESC-domain meaning.
            #[must_use]
            pub const fn new(voltage: Voltage) -> Self {
                Self(voltage)
            }

            /// Return the typed voltage without erasing it to a primitive.
            #[must_use]
            pub const fn voltage(self) -> Voltage {
                self.0
            }
        }
    };
}

/// Number of FOC audio channels exposed by BLDC firmware.
pub const AUDIO_CHANNEL_COUNT: u8 = 4;

/// FOC audio channel token.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct AudioChannel(u8);

impl AudioChannel {
    /// Lowest accepted FOC audio channel.
    pub const MIN: u8 = 0;

    /// Highest accepted FOC audio channel.
    pub const MAX: u8 = AUDIO_CHANNEL_COUNT - 1;

    /// First FOC audio channel.
    pub const FIRST: Self = Self(Self::MIN);

    /// Create a checked FOC audio channel.
    pub const fn try_new(channel: u8) -> Result<Self, AudioChannelError> {
        if channel <= Self::MAX {
            Ok(Self(channel))
        } else {
            Err(AudioChannelError { value: channel })
        }
    }

    /// Encode the channel index for the audio boundary.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self.0
    }
}

impl TryFrom<u8> for AudioChannel {
    type Error = AudioChannelError;

    fn try_from(channel: u8) -> Result<Self, Self::Error> {
        Self::try_new(channel)
    }
}

/// Error returned when an audio channel is outside the firmware range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AudioChannelError {
    value: u8,
}

impl AudioChannelError {
    /// Return the rejected channel.
    #[must_use]
    pub const fn value(self) -> u8 {
        self.value
    }
}

impl core::fmt::Display for AudioChannelError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        #[cfg(any(test, feature = "fmt"))]
        {
            write!(f, "audio channel {} is outside 0..=3", self.value)
        }
        #[cfg(not(any(test, feature = "fmt")))]
        {
            f.write_str("audio channel is outside 0..=3")
        }
    }
}

impl core::error::Error for AudioChannelError {}

/// Known active motor-fault identifiers from VESC firmware 7.00.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum FirmwareFaultId {
    /// Controller over-voltage.
    OverVoltage = 1,
    /// Controller under-voltage.
    UnderVoltage,
    /// Gate-driver fault.
    Drv,
    /// Absolute over-current.
    AbsoluteOverCurrent,
    /// FET over-temperature.
    OverTemperatureFet,
    /// Motor over-temperature.
    OverTemperatureMotor,
    /// Gate-driver over-voltage.
    GateDriverOverVoltage,
    /// Gate-driver under-voltage.
    GateDriverUnderVoltage,
    /// MCU under-voltage.
    McuUnderVoltage,
    /// Booting after a watchdog reset.
    BootingFromWatchdogReset,
    /// SPI encoder fault.
    EncoderSpi,
    /// Sin/cos encoder amplitude below minimum.
    EncoderSincosBelowMinAmplitude,
    /// Sin/cos encoder amplitude above maximum.
    EncoderSincosAboveMaxAmplitude,
    /// Main flash corruption.
    FlashCorruption,
    /// Current-sensor-one offset too high.
    HighOffsetCurrentSensor1,
    /// Current-sensor-two offset too high.
    HighOffsetCurrentSensor2,
    /// Current-sensor-three offset too high.
    HighOffsetCurrentSensor3,
    /// Phase currents are unbalanced.
    UnbalancedCurrents,
    /// Brake fault.
    Brk,
    /// Resolver loss of tracking.
    ResolverLot,
    /// Resolver DOS fault.
    ResolverDos,
    /// Resolver loss of signal.
    ResolverLos,
    /// Application configuration flash corruption.
    FlashCorruptionAppConfig,
    /// Motor configuration flash corruption.
    FlashCorruptionMcConfig,
    /// Encoder magnet not detected.
    EncoderNoMagnet,
    /// Encoder magnet is too strong.
    EncoderMagnetTooStrong,
    /// Phase filter fault.
    PhaseFilter,
    /// General encoder fault.
    EncoderFault,
    /// Low-voltage output fault.
    LowVoltageOutputFault,
    /// Encoder slip detected.
    EncoderSlip,
    /// Motor speed exceeded its configured limit.
    Overspeed,
    /// Motor speed fell below its configured limit.
    Underspeed,
    /// Motor speed exceeded the absolute limit.
    AbsoluteOverspeed,
}

impl FirmwareFaultId {
    /// Convert the known ABI identifier to the app-data compatibility byte.
    #[must_use]
    pub const fn wire_code(self) -> FirmwareFaultWireCode {
        FirmwareFaultWireCode(self as u8)
    }

    pub(crate) const fn from_raw_code(code: i32) -> Option<Self> {
        Some(match code {
            1 => Self::OverVoltage,
            2 => Self::UnderVoltage,
            3 => Self::Drv,
            4 => Self::AbsoluteOverCurrent,
            5 => Self::OverTemperatureFet,
            6 => Self::OverTemperatureMotor,
            7 => Self::GateDriverOverVoltage,
            8 => Self::GateDriverUnderVoltage,
            9 => Self::McuUnderVoltage,
            10 => Self::BootingFromWatchdogReset,
            11 => Self::EncoderSpi,
            12 => Self::EncoderSincosBelowMinAmplitude,
            13 => Self::EncoderSincosAboveMaxAmplitude,
            14 => Self::FlashCorruption,
            15 => Self::HighOffsetCurrentSensor1,
            16 => Self::HighOffsetCurrentSensor2,
            17 => Self::HighOffsetCurrentSensor3,
            18 => Self::UnbalancedCurrents,
            19 => Self::Brk,
            20 => Self::ResolverLot,
            21 => Self::ResolverDos,
            22 => Self::ResolverLos,
            23 => Self::FlashCorruptionAppConfig,
            24 => Self::FlashCorruptionMcConfig,
            25 => Self::EncoderNoMagnet,
            26 => Self::EncoderMagnetTooStrong,
            27 => Self::PhaseFilter,
            28 => Self::EncoderFault,
            29 => Self::LowVoltageOutputFault,
            30 => Self::EncoderSlip,
            31 => Self::Overspeed,
            32 => Self::Underspeed,
            33 => Self::AbsoluteOverspeed,
            _ => return None,
        })
    }
}

/// Semantic result of reading the firmware motor-fault slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FirmwareFault {
    /// No motor fault is active.
    None,
    /// A known active firmware fault.
    Active(FirmwareFaultId),
    /// Firmware returned a value this SDK does not understand.
    Unknown,
}

impl FirmwareFault {
    /// Return whether firmware reports a fault and its compatible wire code.
    ///
    /// Unknown nonzero firmware values remain active while using wire code zero.
    #[must_use]
    pub const fn active_and_wire_code(self) -> (bool, FirmwareFaultWireCode) {
        match self {
            Self::None => (false, FirmwareFaultWireCode::from_wire_code(0)),
            Self::Active(fault) => (true, fault.wire_code()),
            Self::Unknown => (true, FirmwareFaultWireCode::from_wire_code(0)),
        }
    }

    pub(crate) const fn from_raw_code(code: i32) -> Self {
        match code {
            0 => Self::None,
            code => match FirmwareFaultId::from_raw_code(code) {
                Some(fault) => Self::Active(fault),
                None => Self::Unknown,
            },
        }
    }
}

/// Firmware fault code encoded in the app-data byte format.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct FirmwareFaultWireCode(u8);

impl FirmwareFaultWireCode {
    /// Build a token from an app-data fault-code byte.
    #[must_use]
    pub const fn from_wire_code(code: u8) -> Self {
        Self(code)
    }

    /// Return the app-data fault-code byte.
    #[must_use]
    pub const fn wire_code(self) -> u8 {
        self.0
    }
}

/// Positive motor-current limit magnitude.
#[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct MotorCurrentLimit(Current);

impl MotorCurrentLimit {
    /// Zero current limit.
    pub const ZERO: Self = Self(Current::ZERO);

    /// Construct from a signed amp limit, normalizing to its non-negative magnitude.
    #[must_use]
    pub const fn from_amps(amps: f32) -> Self {
        Self(Current::from_amps(amps).abs())
    }

    /// Return the positive current-limit magnitude in amps.
    #[must_use]
    pub const fn as_amps(self) -> f32 {
        self.0.as_amps()
    }

    /// Normalize a configured motor-current limit to its positive magnitude.
    #[must_use]
    pub const fn new(current: Current) -> Self {
        Self(current.abs())
    }

    /// Preserve a firmware value whose positive-limit contract is already established.
    pub(crate) const fn from_positive_current(current: Current) -> Self {
        Self(current)
    }

    /// Return the positive current-limit magnitude.
    #[must_use]
    pub const fn current(self) -> Current {
        self.0
    }

    /// Clamp a signed motor current to this positive magnitude.
    ///
    /// This follows VESC's comparison semantics: a zero limit clamps nonzero
    /// current to signed zero, while NaN operands leave the current unchanged.
    #[must_use]
    pub const fn clamp(self, current: MotorCurrent) -> MotorCurrent {
        let requested = current.current();
        if requested.abs().is_greater_than(self.0) {
            MotorCurrent::new(self.0.scaled_by(requested.signum()))
        } else {
            current
        }
    }
}

/// Positive battery/input-current limit magnitude.
#[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct InputCurrentLimit(Current);

impl InputCurrentLimit {
    /// Zero current limit.
    pub const ZERO: Self = Self(Current::ZERO);

    /// Construct from a signed amp limit, normalizing to its non-negative magnitude.
    #[must_use]
    pub const fn from_amps(amps: f32) -> Self {
        Self(Current::from_amps(amps).abs())
    }

    /// Return the positive input-current-limit magnitude in amps.
    #[must_use]
    pub const fn as_amps(self) -> f32 {
        self.0.as_amps()
    }

    /// Normalize a configured input-current limit to its positive magnitude.
    #[must_use]
    pub const fn new(current: Current) -> Self {
        Self(current.abs())
    }

    /// Return the positive input-current-limit magnitude.
    #[must_use]
    pub const fn current(self) -> Current {
        self.0
    }
}

current_type!(MotorCurrent, "Motor phase/current-control current.");
current_type!(BrakeCurrent, "Motor braking current.");
current_type!(HandbrakeCurrent, "Handbrake current command.");
current_type!(PhaseCurrent, "Measured motor phase current.");
current_type!(TotalMotorCurrent, "Total motor current.");
current_type!(DirectionalMotorCurrent, "Signed/directional motor current.");
current_type!(AverageMotorCurrent, "Average motor current statistic.");
current_type!(PeakMotorCurrent, "Peak motor current statistic.");
current_type!(DCurrent, "FOC d-axis current.");
current_type!(QCurrent, "FOC q-axis current.");
current_type!(OpenLoopCurrent, "Open-loop motor current command.");
voltage_type!(DVoltage, "FOC d-axis voltage.");
voltage_type!(QVoltage, "FOC q-axis voltage.");

/// Explicit motor-control thread selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(i32)]
pub enum MotorSelection {
    /// Reuse the motor selected before this call.
    LastUsed = 0,
    /// Select motor-control thread one.
    Motor1 = 1,
    /// Select motor-control thread two.
    Motor2 = 2,
}

impl MotorSelection {
    /// Return the firmware motor-control thread index.
    #[must_use]
    pub const fn index(self) -> i32 {
        self as i32
    }
}

/// A firmware motor-selection value outside the documented `0..=2` contract.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MotorSelectionError(pub i32);

impl core::fmt::Display for MotorSelectionError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        #[cfg(any(test, feature = "fmt"))]
        {
            write!(
                formatter,
                "motor selection {} is outside the firmware range 0..=2",
                self.0
            )
        }
        #[cfg(not(any(test, feature = "fmt")))]
        {
            formatter.write_str("motor selection is outside the firmware range 0..=2")
        }
    }
}

impl core::error::Error for MotorSelectionError {}

impl TryFrom<i32> for MotorSelection {
    type Error = MotorSelectionError;

    fn try_from(value: i32) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::LastUsed),
            1 => Ok(Self::Motor1),
            2 => Ok(Self::Motor2),
            value => Err(MotorSelectionError(value)),
        }
    }
}

/// Active physical motor resolved by firmware (`1` or `2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(i32)]
pub enum ActiveMotor {
    /// Primary motor (`1`).
    Motor1 = 1,
    /// Secondary motor (`2`).
    Motor2 = 2,
}

impl ActiveMotor {
    /// Return the firmware active-motor index (`1` or `2`).
    #[must_use]
    pub const fn index(self) -> i32 {
        self as i32
    }
}

impl From<ActiveMotor> for MotorSelection {
    fn from(motor: ActiveMotor) -> Self {
        match motor {
            ActiveMotor::Motor1 => Self::Motor1,
            ActiveMotor::Motor2 => Self::Motor2,
        }
    }
}

/// A firmware active-motor value outside the documented `1..=2` contract.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActiveMotorError(pub i32);

impl core::fmt::Display for ActiveMotorError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        #[cfg(any(test, feature = "fmt"))]
        {
            write!(
                formatter,
                "active motor {} is outside the firmware range 1..=2",
                self.0
            )
        }
        #[cfg(not(any(test, feature = "fmt")))]
        {
            formatter.write_str("active motor is outside the firmware range 1..=2")
        }
    }
}

impl core::error::Error for ActiveMotorError {}

impl TryFrom<i32> for ActiveMotor {
    type Error = ActiveMotorError;

    fn try_from(value: i32) -> Result<Self, Self::Error> {
        match value {
            1 => Ok(Self::Motor1),
            2 => Ok(Self::Motor2),
            value => Err(ActiveMotorError(value)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        FirmwareFault, FirmwareFaultId, FirmwareFaultWireCode, MotorCurrent, MotorCurrentLimit,
        MotorTorque, MotorTorqueConstant, MotorTorqueLimit,
    };
    use crate::Current;

    #[test]
    fn current_limit_normalizes_firmware_sign() {
        let limit = MotorCurrentLimit::new(Current::from_amps(-40.0));

        assert_eq!(limit.current(), Current::from_amps(40.0));
    }

    #[test]
    fn current_limit_clamps_magnitude_and_preserves_direction() {
        let limit = MotorCurrentLimit::new(Current::from_amps(40.0));

        assert_eq!(
            limit.clamp(MotorCurrent::new(Current::from_amps(25.0))),
            MotorCurrent::new(Current::from_amps(25.0))
        );
        assert_eq!(
            limit.clamp(MotorCurrent::new(Current::from_amps(50.0))),
            MotorCurrent::new(Current::from_amps(40.0))
        );
        assert_eq!(
            limit.clamp(MotorCurrent::new(Current::from_amps(-50.0))),
            MotorCurrent::new(Current::from_amps(-40.0))
        );
    }

    #[test]
    fn zero_current_limit_clamps_nonzero_current_to_signed_zero() {
        let limit = MotorCurrentLimit::new(Current::from_amps(0.0));

        assert_eq!(
            limit
                .clamp(MotorCurrent::new(Current::from_amps(4.0)))
                .current()
                .as_amps()
                .to_bits(),
            0.0_f32.to_bits()
        );
        assert_eq!(
            limit
                .clamp(MotorCurrent::new(Current::from_amps(-4.0)))
                .current()
                .as_amps()
                .to_bits(),
            (-0.0_f32).to_bits()
        );
    }

    #[test]
    fn nan_current_or_limit_follows_vesc_comparison_semantics() {
        let nan_current = MotorCurrent::new(Current::from_amps(f32::NAN));
        let finite_limit = MotorCurrentLimit::new(Current::from_amps(40.0));
        assert!(finite_limit.clamp(nan_current).current().as_amps().is_nan());

        let nan_limit = MotorCurrentLimit::new(Current::from_amps(f32::NAN));
        let finite_current = MotorCurrent::new(Current::from_amps(50.0));
        assert_eq!(nan_limit.clamp(finite_current), finite_current);
    }

    #[test]
    fn motor_current_predicates_preserve_the_domain_wrapper() {
        let current = MotorCurrent::new(Current::from_amps(-4.0));

        assert!(current.is_negative());
        assert!(!current.is_positive());
        assert!(!current.is_zero());
        assert_eq!(current.abs(), MotorCurrent::new(Current::from_amps(4.0)));
        assert!(current.is_finite());
        assert!(!MotorCurrent::new(Current::from_amps(f32::NAN)).is_finite());
    }

    #[test]
    fn torque_constant_converts_typed_current_torque_and_limits() {
        let constant = MotorTorqueConstant::try_from_newton_meters_per_amp(0.5)
            .expect("positive finite torque constant");
        let current = MotorCurrent::new(Current::from_amps(-12.0));
        let torque = constant.torque_from_motor_current(current);

        assert_eq!(constant.as_newton_meters_per_amp(), 0.5);
        assert_eq!(torque, MotorTorque::from_newton_meters(-6.0));
        assert_eq!(constant.motor_current_from_torque(torque), current);
        assert_eq!(
            constant
                .torque_limit_from_current_limit(MotorCurrentLimit::new(Current::from_amps(-4.0)))
                .torque(),
            MotorTorque::from_newton_meters(2.0)
        );
    }

    #[test]
    fn torque_constant_rejects_invalid_values_at_construction() {
        for invalid in [0.0, -0.5, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(
                MotorTorqueConstant::try_from_newton_meters_per_amp(invalid),
                None
            );
        }

        let poles = crate::MotorPoleCount::try_new(14).expect("positive pole count");
        for bad_flux in [0.0, 0.001, -0.01, f32::NAN, f32::INFINITY, f32::MAX] {
            assert_eq!(
                MotorTorqueConstant::try_from_foc_params(
                    crate::FluxLinkage::from_webers(bad_flux),
                    poles,
                ),
                None
            );
        }

        let constant = MotorTorqueConstant::try_from_newton_meters_per_amp(0.5).expect("valid");
        assert_eq!(
            constant.current_from_torque(MotorTorque::ZERO),
            Current::ZERO
        );
        assert!(
            constant
                .current_from_torque(MotorTorque::from_newton_meters(f32::NAN))
                .as_amps()
                .is_nan()
        );
    }

    #[test]
    fn torque_sign_and_arithmetic_stay_in_the_torque_domain() {
        let torque = MotorTorque::from_newton_meters(-2.0);

        assert!(torque.is_negative());
        assert_f32_eq!(torque.abs().as_newton_meters(), 2.0);
        assert_f32_eq!(torque.signum(), -1.0);
        assert_f32_eq!(
            (torque + MotorTorque::from_newton_meters(3.0)).as_newton_meters(),
            1.0
        );
        assert!(MotorTorque::from_newton_meters(1.0).is_positive());
        assert_eq!(-torque, MotorTorque::from_newton_meters(2.0));
    }

    #[test]
    fn torque_limits_are_magnitudes_and_preserve_requested_sign() {
        let limit = MotorTorqueLimit::new(MotorTorque::from_newton_meters(-2.0));

        assert_eq!(
            MotorTorque::from_newton_meters(3.0).clamped_to(limit),
            MotorTorque::from_newton_meters(2.0)
        );
        assert_eq!(
            MotorTorque::from_newton_meters(-3.0).clamped_to(limit),
            MotorTorque::from_newton_meters(-2.0)
        );
        assert_eq!(
            MotorTorque::from_newton_meters(1.0).clamped_to(limit),
            MotorTorque::from_newton_meters(1.0)
        );
    }

    #[test]
    fn firmware_fault_reports_active_state_and_compatible_wire_code() {
        let zero = FirmwareFaultWireCode::from_wire_code(0);
        assert_eq!(FirmwareFault::None.active_and_wire_code(), (false, zero));
        assert_eq!(FirmwareFault::Unknown.active_and_wire_code(), (true, zero));
        assert_eq!(FirmwareFaultId::OverVoltage as u8, 1);
        assert_eq!(FirmwareFaultId::OverVoltage.wire_code().wire_code(), 1);
        assert_eq!(
            FirmwareFault::Active(FirmwareFaultId::Drv).active_and_wire_code(),
            (true, FirmwareFaultId::Drv.wire_code()),
        );
    }
}
