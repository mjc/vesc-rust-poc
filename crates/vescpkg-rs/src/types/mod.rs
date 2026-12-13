//! VESC-domain semantic types over generic embedded units.
//!
//! Units such as amps and volts are generic. This module adds the VESC meaning:
//! motor current is not battery current, input voltage is not an arbitrary
//! voltage, and duty cycle is a controller command ratio.
//!
//! ```compile_fail
//! use vescpkg_rs::{BatteryCurrent, Current, MotorCurrent};
//!
//! fn set_motor_current(_: MotorCurrent) {}
//!
//! let battery = BatteryCurrent::new(Current::from_amps(10.0));
//! set_motor_current(battery);
//! ```
//!
//! Raw token wrappers also require explicit extraction:
//!
//! ```compile_fail
//! use vescpkg_rs::CanControllerId;
//!
//! let id = CanControllerId::new(42);
//! let _: u8 = id.into();
//! ```

mod adc;
mod battery;
mod can;
mod config;
mod control;
mod frame;
mod gnss;
mod imu;
mod io;
pub(crate) mod loader;
mod motion;
mod motor;
mod power;
mod ratio;
mod temperature;
mod time;
mod version;

pub use adc::{AdcDecodedLevel, AdcVoltage, BrakeLeverLevel, BrakeSwitch};
pub use battery::{
    AmpHoursCharged, AmpHoursDischarged, BatteryCurrent, BatteryLevel, BatteryLevelSnapshot,
    BatteryVoltage, CellVoltage, InputCurrent, InputVoltage, WattHoursCharged, WattHoursDischarged,
    WattHoursRemaining,
};
pub use can::{
    CanControllerId, CanExtendedId, CanExtendedIdError, CanPayloadLen, CanPayloadLenError,
    CanStandardId, CanStandardIdError,
};
pub use config::{
    BatteryCellCount, BatteryCellCountError, BatteryChemistry, CanApplicationMode, CanBaudRate,
    CustomConfigCodec, CustomConfigCodecField, CustomConfigCursor, CustomConfigDurationField,
    CustomConfigEditableField, CustomConfigEditor, CustomConfigElectricalSpeedField,
    CustomConfigEnumField, CustomConfigFlagField, CustomConfigImage, CustomConfigRawField,
    CustomConfigResetField, CustomConfigSampleRateField, CustomConfigScaledField,
    CustomConfigScaledValue, CustomConfigVoltageField, CustomConfigWireByteField,
    CustomConfigWireU16Field, CustomConfigWritableField, GearRatio, GearRatioError, ImuAhrsMode,
    MotorPoleCount, MotorPoleCountError, ShutdownMode, WireByte,
};
pub use control::{
    AngleCurrentGain, IntegralCurrentGain, MahonyPitchGain, MahonyRollGain, PidScale,
    RateCurrentGain,
};
pub use frame::{
    BodyAccelG, BodyAccelMps2, BodyFrame, BodyGyroRadS, RadPerSec, Unitless, Vec3, WorldAccelMps2,
    WorldFrame, WorldGyroRadS, WorldYawRate,
};
#[cfg(feature = "math")]
pub use frame::{accel_norm_and_fz_world, world_yaw_rate};
pub use gnss::GnssHdop;
pub use imu::{
    ImuAcceleration, ImuAccelerationOffset, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ,
    ImuAngularRate, ImuAngularRateOffset, ImuAngularRatePitch, ImuAngularRateRoll,
    ImuAngularRateYaw, ImuAttitude, ImuMadgwickBeta, ImuMagneticField, ImuMagneticFieldX,
    ImuMagneticFieldY, ImuMagneticFieldZ, ImuMahonyIntegralGain, ImuMahonyProportionalGain,
    ImuOrientation, ImuQuaternion, ImuQuaternionW, ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ,
    ImuReadSample,
};
pub use io::{
    BaudRate, BaudRateError, PacketLength, PacketLengthError, ThreadPriority, ThreadPriorityError,
};
#[cfg(any(test, feature = "test-support"))]
pub use loader::PackageArgument;
#[cfg(not(any(test, feature = "test-support")))]
pub(crate) use loader::PackageArgument;
pub use motion::{
    AbsoluteTachometerSteps, AverageVehicleSpeed, ElectricalSpeed, EnergyCounterReset,
    MechanicalSpeed, OdometerMeters, OpenLoopPhase, PeakVehicleSpeed, PidPosition,
    PidPositionOffsetPersistence, SignedTripDistance, TachometerReset, TripDistance, VehicleSpeed,
};
pub use motor::{
    ActiveMotor, ActiveMotorError, AudioChannel, AudioChannelError, AverageMotorCurrent,
    BrakeCurrent, DCurrent, DVoltage, DirectionalMotorCurrent, FirmwareFault, FirmwareFaultId,
    FirmwareFaultWireCode, HandbrakeCurrent, InputCurrentLimit, MotorCurrent, MotorCurrentLimit,
    MotorSelection, MotorSelectionError, MotorTorque, MotorTorqueConstant, MotorTorqueLimit,
    OpenLoopCurrent, PeakMotorCurrent, PhaseCurrent, QCurrent, QVoltage, TotalMotorCurrent,
};
pub use power::{AveragePower, PeakPower};
pub use ratio::{
    BrakeCurrentRelative, CurrentRelative, DutyCycle, DutyCycleLimit, DutyCycleMinimum,
    HandbrakeRelative, JoystickX, JoystickY, PpmInput, Pwm,
};
pub use temperature::{
    AverageMosfetTemperature, AverageMotorTemperature, MosfetTemperature, MotorTemperature,
    PeakMosfetTemperature, PeakMotorTemperature, TemperatureLimitEnd, TemperatureLimitStart,
};
pub use time::{CurrentOffDelay, PpmAge, RemoteAge};
pub use version::FirmwareVersion;
