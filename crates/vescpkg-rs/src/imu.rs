//! IMU helpers built on firmware IMU table slots.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use crate::types::ImuQuaternion;
use crate::types::{
    ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ, ImuAngularRate,
    ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw, ImuAttitude, ImuMagneticField,
    ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ, ImuOrientation, ImuReadSample,
    ImuSamplePeriod,
};
use crate::units::{AccelerationG, AngularVelocity, MagneticFluxDensity, VescSeconds};
use crate::units::{AngleDegrees, AngleRadians};
use core::marker::PhantomData;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering;
use vescpkg_rs_sys::raw::AttitudeInfo;

#[cfg(not(target_arch = "arm"))]
static IMU_READ_CALLBACK_REGISTERED: AtomicBool = AtomicBool::new(false);
#[cfg(not(target_arch = "arm"))]
static IMU_LEASE_CALLBACK_ACTIVE: AtomicBool = AtomicBool::new(false);

#[cfg(not(target_arch = "arm"))]
#[cfg_attr(test, allow(dead_code))]
pub(crate) fn disable_callback_dispatch() {
    IMU_LEASE_CALLBACK_ACTIVE.store(false, Ordering::Release);
}

#[cfg(not(target_arch = "arm"))]
fn is_imu_lease_callback_active() -> bool {
    IMU_LEASE_CALLBACK_ACTIVE.load(Ordering::Acquire)
}

#[cfg(target_arch = "arm")]
fn is_imu_lease_callback_active() -> bool {
    crate::runtime::current_callback_flags()
        .is_some_and(|flags| flags.imu_lease_active.load(Ordering::Acquire))
}

/// Copied state from one firmware `ATTITUDE_INFO` value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FirmwareAhrsSnapshot {
    orientation: ImuOrientation,
    attitude: ImuAttitude,
    integral_feedback: ImuAngularRate,
    acceleration_magnitude: AccelerationG,
    initial_update_done: bool,
    acceleration_confidence_decay: f32,
    proportional_gain: f32,
    integral_gain: f32,
    madgwick_beta: f32,
}

/// Parameters applied to an owned firmware AHRS state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FirmwareAhrsParameters {
    acceleration_confidence_decay: f32,
    proportional_gain: f32,
    integral_gain: f32,
    madgwick_beta: f32,
}

impl FirmwareAhrsParameters {
    /// Construct checked AHRS parameters.
    pub fn try_new(
        acceleration_confidence_decay: f32,
        proportional_gain: f32,
        integral_gain: f32,
        madgwick_beta: f32,
    ) -> Result<Self, FirmwareAhrsError> {
        let parameters = Self {
            acceleration_confidence_decay,
            proportional_gain,
            integral_gain,
            madgwick_beta,
        };
        parameters
            .is_valid()
            .then_some(parameters)
            .ok_or(FirmwareAhrsError::InvalidParameter)
    }

    /// Return the SDK defaults used when no firmware gains are supplied.
    #[must_use]
    pub const fn defaults() -> Self {
        Self {
            acceleration_confidence_decay: 0.0,
            proportional_gain: 2.0,
            integral_gain: 0.05,
            madgwick_beta: 0.1,
        }
    }

    /// Return the accelerometer confidence decay.
    #[must_use]
    pub const fn acceleration_confidence_decay(self) -> f32 {
        self.acceleration_confidence_decay
    }

    /// Return the Mahony proportional gain.
    #[must_use]
    pub const fn proportional_gain(self) -> f32 {
        self.proportional_gain
    }

    /// Return the Mahony integral gain.
    #[must_use]
    pub const fn integral_gain(self) -> f32 {
        self.integral_gain
    }

    /// Return the Madgwick beta parameter.
    #[must_use]
    pub const fn madgwick_beta(self) -> f32 {
        self.madgwick_beta
    }

    const fn is_valid(self) -> bool {
        self.acceleration_confidence_decay.is_finite()
            && self.proportional_gain.is_finite()
            && self.integral_gain.is_finite()
            && self.madgwick_beta.is_finite()
            && self.acceleration_confidence_decay >= 0.0
            && self.proportional_gain >= 0.0
            && self.integral_gain >= 0.0
            && self.madgwick_beta >= 0.0
    }
}

impl Default for FirmwareAhrsParameters {
    fn default() -> Self {
        Self::defaults()
    }
}

impl FirmwareAhrsSnapshot {
    /// Return the copied quaternion orientation.
    #[must_use]
    pub const fn orientation(self) -> ImuOrientation {
        self.orientation
    }

    /// Return the copied firmware-derived roll, pitch, and yaw angles.
    #[must_use]
    pub const fn attitude(self) -> ImuAttitude {
        self.attitude
    }

    /// Return the copied integral feedback in radians per second.
    #[must_use]
    pub const fn integral_feedback(self) -> ImuAngularRate {
        self.integral_feedback
    }

    /// Return the copied filtered acceleration magnitude in g.
    #[must_use]
    pub const fn acceleration_magnitude(self) -> AccelerationG {
        self.acceleration_magnitude
    }

    /// Return whether firmware has completed its initial orientation update.
    #[must_use]
    pub const fn initial_update_done(self) -> bool {
        self.initial_update_done
    }

    /// Return the copied accelerometer confidence decay parameter.
    #[must_use]
    pub const fn acceleration_confidence_decay(self) -> f32 {
        self.acceleration_confidence_decay
    }

    /// Return the copied Mahony proportional gain.
    #[must_use]
    pub const fn proportional_gain(self) -> f32 {
        self.proportional_gain
    }

    /// Return the copied Mahony integral gain.
    #[must_use]
    pub const fn integral_gain(self) -> f32 {
        self.integral_gain
    }

    /// Return the copied Madgwick beta parameter.
    #[must_use]
    pub const fn madgwick_beta(self) -> f32 {
        self.madgwick_beta
    }
}

/// Failure returned before a firmware AHRS update crosses the ABI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FirmwareAhrsError {
    /// One vector contains a non-finite value or has no measurable magnitude.
    InvalidVector,
    /// The update period is non-finite or not positive.
    InvalidPeriod,
    /// A gain or confidence parameter is non-finite or negative.
    InvalidParameter,
}

impl core::fmt::Display for FirmwareAhrsError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidVector => {
                formatter.write_str("firmware AHRS vector must be finite and non-zero")
            }
            Self::InvalidPeriod => {
                formatter.write_str("firmware AHRS period must be finite and positive")
            }
            Self::InvalidParameter => {
                formatter.write_str("firmware AHRS parameters must be finite and non-negative")
            }
        }
    }
}

impl core::error::Error for FirmwareAhrsError {}

/// Owned firmware AHRS state backed by the pinned `ATTITUDE_INFO` ABI.
pub struct FirmwareAhrs {
    attitude: AttitudeInfo,
    parameters: FirmwareAhrsParameters,
}

impl FirmwareAhrs {
    /// Construct and initialize one owned firmware AHRS state.
    #[must_use]
    pub fn new() -> Self {
        Self::with_parameters(FirmwareAhrsParameters::defaults())
    }

    /// Construct firmware AHRS state with explicit SDK-owned parameters.
    #[must_use]
    pub fn with_parameters(parameters: FirmwareAhrsParameters) -> Self {
        // SAFETY: ATTITUDE_INFO is a C struct containing only scalar fields; zero is a valid
        // temporary representation before the firmware initializer fills it.
        let mut attitude = unsafe { core::mem::zeroed::<AttitudeInfo>() };
        // SAFETY: `&raw mut attitude` is a valid aligned `AttitudeInfo` initialized by firmware.
        unsafe { crate::ffi::ahrs_init_attitude_info(&raw mut attitude) };
        let mut state = Self {
            attitude,
            parameters,
        };
        state.apply_parameters();
        state
    }

    /// Replace the SDK-owned parameters used by later updates.
    pub fn set_parameters(
        &mut self,
        parameters: FirmwareAhrsParameters,
    ) -> Result<(), FirmwareAhrsError> {
        if !parameters.is_valid() {
            return Err(FirmwareAhrsError::InvalidParameter);
        }
        self.parameters = parameters;
        self.apply_parameters();
        Ok(())
    }

    /// Return the parameters currently applied to the owned state.
    #[must_use]
    pub const fn parameters(&self) -> FirmwareAhrsParameters {
        self.parameters
    }

    /// Reset the owned firmware AHRS state to its firmware defaults.
    pub fn reset(&mut self) -> FirmwareAhrsSnapshot {
        // SAFETY: `&raw mut self.attitude` is a valid exclusively owned `AttitudeInfo`.
        unsafe { crate::ffi::ahrs_init_attitude_info(&raw mut self.attitude) };
        self.apply_parameters();
        self.snapshot()
    }

    /// Set the initial orientation from typed acceleration and magnetic vectors.
    pub fn update_initial_orientation(
        &mut self,
        acceleration: ImuAcceleration,
        magnetic: ImuMagneticField,
    ) -> Result<FirmwareAhrsSnapshot, FirmwareAhrsError> {
        let acceleration = acceleration_values(acceleration)?;
        let magnetic = magnetic_values(magnetic)?;
        // SAFETY: `acceleration` and `magnetic` are valid 3-float input arrays
        // and `&raw mut self.attitude` is exclusively owned for this call.
        unsafe {
            crate::ffi::ahrs_update_initial_orientation(
                acceleration.as_ptr(),
                magnetic.as_ptr(),
                &raw mut self.attitude,
            );
        };
        self.attitude.initialUpdateDone = 1;
        Ok(self.snapshot())
    }

    /// Apply one firmware Mahony update from a copied IMU sample.
    pub fn update_mahony(
        &mut self,
        sample: ImuReadSample,
    ) -> Result<FirmwareAhrsSnapshot, FirmwareAhrsError> {
        let (gyro, acceleration, period) = update_values(sample)?;
        // SAFETY: `gyro` and `acceleration` are valid 3-float input arrays
        // and `&raw mut self.attitude` is exclusively owned for this call.
        unsafe {
            crate::ffi::ahrs_update_mahony_imu(
                gyro.as_ptr(),
                acceleration.as_ptr(),
                period,
                &raw mut self.attitude,
            );
        };
        Ok(self.snapshot())
    }

    /// Apply one firmware Madgwick update from a copied IMU sample.
    pub fn update_madgwick(
        &mut self,
        sample: ImuReadSample,
    ) -> Result<FirmwareAhrsSnapshot, FirmwareAhrsError> {
        let (gyro, acceleration, period) = update_values(sample)?;
        // SAFETY: `gyro` and `acceleration` are valid 3-float input arrays
        // and `&raw mut self.attitude` is exclusively owned for this call.
        unsafe {
            crate::ffi::ahrs_update_madgwick_imu(
                gyro.as_ptr(),
                acceleration.as_ptr(),
                period,
                &raw mut self.attitude,
            );
        };
        Ok(self.snapshot())
    }

    /// Return copied firmware roll, pitch, and yaw angles in radians.
    #[must_use]
    pub fn attitude(&self) -> ImuAttitude {
        // SAFETY: `&raw const self.attitude` is a valid initialized `AttitudeInfo`.
        let roll = unsafe { crate::ffi::ahrs_get_roll(&raw const self.attitude) };
        // SAFETY: `&raw const self.attitude` is a valid initialized `AttitudeInfo`.
        let pitch = unsafe { crate::ffi::ahrs_get_pitch(&raw const self.attitude) };
        // SAFETY: `&raw const self.attitude` is a valid initialized `AttitudeInfo`.
        let yaw = unsafe { crate::ffi::ahrs_get_yaw(&raw const self.attitude) };
        ImuAttitude::new(
            AngleRadians::from_radians(roll),
            AngleRadians::from_radians(pitch),
            AngleRadians::from_radians(yaw),
        )
    }

    /// Copy every public field of the firmware attitude state before returning.
    #[must_use]
    pub fn snapshot(&self) -> FirmwareAhrsSnapshot {
        let attitude_snapshot = self.attitude();
        let attitude = &self.attitude;
        FirmwareAhrsSnapshot {
            orientation: ImuOrientation::from_quaternion(ImuQuaternion::from_components(
                crate::ImuQuaternionW::new(attitude.q0),
                crate::ImuQuaternionX::new(attitude.q1),
                crate::ImuQuaternionY::new(attitude.q2),
                crate::ImuQuaternionZ::new(attitude.q3),
            )),
            attitude: attitude_snapshot,
            integral_feedback: ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(
                    attitude.integralFBx,
                )),
                ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(
                    attitude.integralFBy,
                )),
                ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(
                    attitude.integralFBz,
                )),
            ),
            acceleration_magnitude: AccelerationG::from_g(attitude.accMagP),
            initial_update_done: attitude.initialUpdateDone != 0,
            acceleration_confidence_decay: attitude.acc_confidence_decay,
            proportional_gain: attitude.kp,
            integral_gain: attitude.ki,
            madgwick_beta: attitude.beta,
        }
    }

    fn apply_parameters(&mut self) {
        self.attitude.acc_confidence_decay = self.parameters.acceleration_confidence_decay;
        self.attitude.kp = self.parameters.proportional_gain;
        self.attitude.ki = self.parameters.integral_gain;
        self.attitude.beta = self.parameters.madgwick_beta;
    }
}

impl Default for FirmwareAhrs {
    fn default() -> Self {
        Self::new()
    }
}

fn acceleration_values(acceleration: ImuAcceleration) -> Result<[f32; 3], FirmwareAhrsError> {
    let values = acceleration.map_axes(|x, y, z| {
        [
            x.acceleration().as_g(),
            y.acceleration().as_g(),
            z.acceleration().as_g(),
        ]
    });
    valid_vector(values)
}

fn magnetic_values(magnetic: ImuMagneticField) -> Result<[f32; 3], FirmwareAhrsError> {
    let values = magnetic.map_axes(|x, y, z| {
        [
            x.magnetic_flux_density().as_microteslas(),
            y.magnetic_flux_density().as_microteslas(),
            z.magnetic_flux_density().as_microteslas(),
        ]
    });
    valid_vector(values)
}

fn valid_vector(values: [f32; 3]) -> Result<[f32; 3], FirmwareAhrsError> {
    (values.iter().all(|value| value.is_finite())
        && values.iter().any(|value| value.abs() > f32::EPSILON))
    .then_some(values)
    .ok_or(FirmwareAhrsError::InvalidVector)
}

fn update_values(sample: ImuReadSample) -> Result<([f32; 3], [f32; 3], f32), FirmwareAhrsError> {
    let gyro = sample.angular_rate().map_axes(|roll, pitch, yaw| {
        [
            roll.angular_velocity().as_radians_per_second(),
            pitch.angular_velocity().as_radians_per_second(),
            yaw.angular_velocity().as_radians_per_second(),
        ]
    });
    let acceleration = acceleration_values(sample.acceleration())?;
    let period = sample.period().duration().as_seconds();
    if !gyro.iter().all(|value| value.is_finite()) || !period.is_finite() || period <= 0.0 {
        return Err(if period.is_finite() && period > 0.0 {
            FirmwareAhrsError::InvalidVector
        } else {
            FirmwareAhrsError::InvalidPeriod
        });
    }
    Ok((gyro, acceleration, period))
}

/// Owned firmware IMU calibration result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuCalibration {
    roll: AngleDegrees,
    pitch: AngleDegrees,
    yaw: AngleDegrees,
    acceleration_offset: ImuAcceleration,
    angular_rate_offset: ImuAngularRate,
}

impl ImuCalibration {
    #[cfg_attr(test, allow(dead_code))]
    fn from_raw(values: [f32; 9]) -> Result<Self, ImuCalibrationError> {
        if !values.iter().all(|value| value.is_finite()) {
            return Err(ImuCalibrationError::InvalidResult);
        }
        Ok(Self {
            roll: AngleDegrees::from_degrees(values[0]),
            pitch: AngleDegrees::from_degrees(values[1]),
            yaw: AngleDegrees::from_degrees(values[2]),
            acceleration_offset: ImuAcceleration::from_axes(
                ImuAccelerationX::new(AccelerationG::from_g(values[3])),
                ImuAccelerationY::new(AccelerationG::from_g(values[4])),
                ImuAccelerationZ::new(AccelerationG::from_g(values[5])),
            ),
            angular_rate_offset: ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(values[6])),
                ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(values[7])),
                ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(values[8])),
            ),
        })
    }

    /// Return the calibrated roll rotation in degrees.
    #[must_use]
    pub const fn roll(self) -> AngleDegrees {
        self.roll
    }

    /// Return the calibrated pitch rotation in degrees.
    #[must_use]
    pub const fn pitch(self) -> AngleDegrees {
        self.pitch
    }

    /// Return the requested calibrated yaw rotation in degrees.
    #[must_use]
    pub const fn yaw(self) -> AngleDegrees {
        self.yaw
    }

    /// Return the copied accelerometer offset vector in g.
    #[must_use]
    pub const fn acceleration_offset(self) -> ImuAcceleration {
        self.acceleration_offset
    }

    /// Return the copied gyroscope offset vector in degrees per second.
    #[must_use]
    pub const fn angular_rate_offset(self) -> ImuAngularRate {
        self.angular_rate_offset
    }
}

/// Failure returned when a firmware IMU calibration request or result is invalid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuCalibrationError {
    /// The requested yaw is not finite.
    InvalidYaw,
    /// Firmware returned a non-finite calibration component.
    InvalidResult,
}

impl core::fmt::Display for ImuCalibrationError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::InvalidYaw => "IMU calibration yaw must be finite",
            Self::InvalidResult => "IMU calibration result contains a non-finite value",
        })
    }
}

impl core::error::Error for ImuCalibrationError {}

/// IMU operations backed by firmware slots.
pub trait ImuBindings {
    /// Return whether firmware IMU startup has completed.
    ///
    /// Float Out Boy v1.2.1 gates `STATE_STARTUP` -> `STATE_READY` on this at
    /// `src/main.c:833-838`; the VESC ABI slot is declared at
    /// `vesc_pkg_lib/vesc_c_if.h:510`.
    fn is_ready(&self) -> bool;

    /// Return firmware IMU roll in radians.
    ///
    /// Float Out Boy v1.2.1 reads roll from `VESC_IF->imu_get_roll()` at
    /// `src/imu.c:35-38`; the VESC ABI slot is declared at
    /// `vesc_pkg_lib/vesc_c_if.h:511`.
    fn roll(&self) -> AngleRadians;

    /// Return firmware IMU pitch in radians.
    ///
    /// Float Out Boy v1.2.1 reads pitch from `VESC_IF->imu_get_pitch()` at
    /// `src/imu.c:37-38`; the VESC ABI slot is declared at
    /// `vesc_pkg_lib/vesc_c_if.h:512`.
    fn pitch(&self) -> AngleRadians;

    /// Return firmware IMU yaw in radians.
    ///
    /// Float Out Boy v1.2.1 reads yaw from `VESC_IF->imu_get_yaw()` at
    /// `src/imu.c:39-40`; the VESC ABI slot is declared at
    /// `vesc_pkg_lib/vesc_c_if.h:513`.
    fn yaw(&self) -> AngleRadians;

    /// Return roll, pitch, and yaw from one firmware snapshot call.
    fn rpy(&self) -> ImuAttitude {
        let mut values = [0.0; 3];
        // SAFETY: `values` is a valid, aligned 3-float output buffer for this call.
        unsafe { crate::ffi::imu_get_rpy(values.as_mut_ptr()) };
        ImuAttitude::new(
            AngleRadians::from_radians(values[0]),
            AngleRadians::from_radians(values[1]),
            AngleRadians::from_radians(values[2]),
        )
    }

    /// Run firmware calibration and copy its nine-value result.
    fn calibrate(&self, yaw: AngleDegrees) -> Result<ImuCalibration, ImuCalibrationError> {
        let yaw = yaw.as_degrees();
        if !yaw.is_finite() {
            return Err(ImuCalibrationError::InvalidYaw);
        }
        let mut values = [0.0; 9];
        // SAFETY: `values` is a valid, aligned 9-float output buffer for this call.
        unsafe { crate::ffi::imu_get_calibration(yaw, values.as_mut_ptr()) };
        ImuCalibration::from_raw(values)
    }

    /// Return firmware IMU attitude.
    fn attitude(&self) -> ImuAttitude {
        self.rpy()
    }

    /// Return firmware IMU gyro axes in degrees/sec.
    ///
    /// Float Out Boy v1.2.1 reads gyro from `VESC_IF->imu_get_gyro(...)` at
    /// `src/imu.c:45-53`; the VESC ABI slot is declared at
    /// `vesc_pkg_lib/vesc_c_if.h:516`.
    fn angular_rate(&self) -> ImuAngularRate;

    /// Return firmware IMU orientation.
    fn orientation(&self) -> ImuOrientation;
    /// Return firmware acceleration axes in g units.
    fn acceleration(&self) -> ImuAcceleration;
    /// Return firmware magnetic-field axes in microteslas.
    fn magnetic_field(&self) -> ImuMagneticField;
    /// Return derotated firmware acceleration axes in g units.
    fn derotated_acceleration(&self) -> ImuAcceleration;
    /// Derotate a caller-provided acceleration vector into the firmware frame.
    fn derotate_acceleration(&self, input: ImuAcceleration) -> ImuAcceleration;
    /// Return derotated firmware gyro axes in degrees/sec.
    fn derotated_angular_rate(&self) -> ImuAngularRate;
    /// Set the firmware estimator yaw reference.
    fn set_yaw(&self, yaw: AngleRadians);
}

impl<B: ImuBindings + ?Sized> ImuBindings for &B {
    fn is_ready(&self) -> bool {
        (**self).is_ready()
    }

    fn roll(&self) -> AngleRadians {
        (**self).roll()
    }

    fn pitch(&self) -> AngleRadians {
        (**self).pitch()
    }

    fn yaw(&self) -> AngleRadians {
        (**self).yaw()
    }

    fn rpy(&self) -> ImuAttitude {
        (**self).rpy()
    }

    fn calibrate(&self, yaw: AngleDegrees) -> Result<ImuCalibration, ImuCalibrationError> {
        (**self).calibrate(yaw)
    }

    fn angular_rate(&self) -> ImuAngularRate {
        (**self).angular_rate()
    }

    fn orientation(&self) -> ImuOrientation {
        (**self).orientation()
    }

    fn acceleration(&self) -> ImuAcceleration {
        (**self).acceleration()
    }

    fn magnetic_field(&self) -> ImuMagneticField {
        (**self).magnetic_field()
    }

    fn derotated_acceleration(&self) -> ImuAcceleration {
        (**self).derotated_acceleration()
    }

    fn derotate_acceleration(&self, input: ImuAcceleration) -> ImuAcceleration {
        (**self).derotate_acceleration(input)
    }

    fn set_yaw(&self, yaw: AngleRadians) {
        (**self).set_yaw(yaw);
    }

    fn derotated_angular_rate(&self) -> ImuAngularRate {
        (**self).derotated_angular_rate()
    }
}

/// Rust implementation for a firmware IMU read callback.
pub trait ImuReadCallback {
    /// Handle one typed hardware IMU read sample copied from the firmware callback.
    fn read(sample: ImuReadSample);
}

/// Failure returned while registering the retained firmware IMU callback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuReadCallbackError {
    /// Another package callback already owns the firmware slot.
    AlreadyRegistered,
}

impl core::fmt::Display for ImuReadCallbackError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str("a firmware IMU read callback is already registered")
    }
}

impl core::error::Error for ImuReadCallbackError {}

/// Exclusive ownership of the retained firmware IMU read callback.
#[must_use = "dropping ImuReadCallbackLease immediately unregisters the IMU read callback"]
pub struct ImuReadCallbackLease<T: ImuReadCallback + 'static> {
    #[cfg(target_arch = "arm")]
    flags: &'static crate::runtime::CallbackFlags,
    _handler: PhantomData<fn() -> T>,
}

/// Register one typed callback against the retained firmware IMU read slot.
///
/// # Safety
///
/// `T::read` runs from firmware IMU context and must obey the provider's callback-time
/// restrictions. The callback type must remain valid for the lease lifetime.
pub unsafe fn register_imu_read_callback<T: ImuReadCallback + 'static>()
-> Result<ImuReadCallbackLease<T>, ImuReadCallbackError> {
    #[cfg(target_arch = "arm")]
    let flags =
        crate::runtime::current_callback_flags().ok_or(ImuReadCallbackError::AlreadyRegistered)?;
    #[cfg(target_arch = "arm")]
    let (registered, active) = (&flags.imu_lease_registered, &flags.imu_lease_active);
    #[cfg(not(target_arch = "arm"))]
    let (registered, active) = (&IMU_READ_CALLBACK_REGISTERED, &IMU_LEASE_CALLBACK_ACTIVE);

    if registered
        .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        return Err(ImuReadCallbackError::AlreadyRegistered);
    }
    active.store(true, Ordering::Release);
    // SAFETY: `leased_imu_read_callback::<T>` is a static C ABI trampoline
    // gated by `active`; the caller upholds callback-context safety.
    unsafe { crate::ffi::imu_set_read_callback(Some(leased_imu_read_callback::<T>)) };
    Ok(ImuReadCallbackLease {
        #[cfg(target_arch = "arm")]
        flags,
        _handler: PhantomData,
    })
}

impl<T: ImuReadCallback + 'static> Drop for ImuReadCallbackLease<T> {
    fn drop(&mut self) {
        #[cfg(target_arch = "arm")]
        let (registered, active) = (
            &self.flags.imu_lease_registered,
            &self.flags.imu_lease_active,
        );
        #[cfg(not(target_arch = "arm"))]
        let (registered, active) = (&IMU_READ_CALLBACK_REGISTERED, &IMU_LEASE_CALLBACK_ACTIVE);

        active.store(false, Ordering::Release);
        // SAFETY: passing `None` clears the firmware's IMU read callback slot.
        unsafe { crate::ffi::imu_set_read_callback(None) };
        registered.store(false, Ordering::Release);
    }
}

unsafe extern "C" fn leased_imu_read_callback<T: ImuReadCallback>(
    acc: *mut f32,
    gyro: *mut f32,
    mag: *mut f32,
    dt: f32,
) {
    if is_imu_lease_callback_active() {
        // SAFETY: firmware invokes the IMU read callback with valid 3-float
        // buffers matching `imu_read_callback::<T>`'s C ABI contract.
        unsafe { imu_read_callback::<T>(acc, gyro, mag, dt) };
    }
}

/// Typed IMU sample handler for package-owned state.
///
/// VESC package callbacks recover package state through `ARG(PROG_ADDR)` at
/// `third_party/vesc_pkg_lib/vesc_c_if.h:697-700`; the generated callback
/// provides a [`crate::StatefulCallbackContext`] so firmware reads and effects
/// can execute outside exclusive package-state locks.
pub trait ImuReadHandler {
    /// Package state installed during startup.
    type State: crate::PackageRuntimeState;

    /// Handle one typed hardware IMU sample.
    fn read(context: &mut crate::StatefulCallbackContext<'_, Self::State>, sample: ImuReadSample);
}

/// Concrete package-local IMU callback generated for a typed handler.
#[doc(hidden)]
pub unsafe trait PackageImuReadCallback: ImuReadHandler {
    /// Return state access rooted in this package's loader identity.
    #[doc(hidden)]
    #[cfg(target_arch = "arm")]
    fn state_source() -> crate::PackageStateAccess<'static, Self::State>;

    /// Return host-test state access rooted in the package runtime store.
    #[doc(hidden)]
    #[cfg(not(target_arch = "arm"))]
    #[must_use]
    fn state_source() -> crate::PackageStateAccess<'static, Self::State> {
        crate::PackageStateAccess::from_store(
            <Self::State as crate::PackageRuntimeState>::runtime_store(),
        )
    }

    /// Return the callback's package-local function address.
    #[doc(hidden)]
    fn image_address() -> usize;
}

/// Define a concrete package-local firmware callback for a typed IMU handler.
#[macro_export]
macro_rules! firmware_imu_read_callback {
    ($handler:ty) => {
        const _: () = {
            #[doc = "Package-local firmware IMU callback generated by `firmware_imu_read_callback!`."]
            #[inline(never)]
            pub unsafe extern "C" fn __vescpkg_imu_read_callback(
                acc: *mut f32,
                gyro: *mut f32,
                mag: *mut f32,
                dt: f32,
            ) {
                // SAFETY: firmware invokes the IMU read callback with valid 3-float
                // buffers for the duration of this call.
                unsafe { $crate::__macro_support::imu_read_callback::<$handler>(acc, gyro, mag, dt) }
            }

            // SAFETY: `__vescpkg_imu_read_callback` has the exact VESC IMU callback
            // C ABI and is emitted inside this package image.
            unsafe impl $crate::__macro_support::PackageImuReadCallback for $handler {
                #[cfg(target_arch = "arm")]
                fn state_source() -> $crate::PackageStateAccess<'static, Self::State> {
                    unsafe fn package_state_ptr()
                    -> Option<core::ptr::NonNull<<$handler as $crate::ImuReadHandler>::State>> {
                        // SAFETY: caller guarantees this image's loader ARG holds a live state value.
                        unsafe {
                            $crate::__macro_support::__firmware_package_state_ptr::<
                                <$handler as $crate::ImuReadHandler>::State,
                            >($crate::firmware_package_program_address!(
                                __vescpkg_imu_read_callback
                            ))
                        }
                    }

                    // SAFETY: `package_state_ptr` resolves the live startup-installed state for this image.
                    unsafe {
                        $crate::__macro_support::__package_state_access(
                            <<$handler as $crate::ImuReadHandler>::State as $crate::PackageRuntimeState>::runtime_store(),
                            package_state_ptr,
                        )
                    }
                }

                fn image_address() -> usize {
                    $crate::__vescpkg_sym_image_offset!(__vescpkg_imu_read_callback);
                    __vescpkg_imu_read_callback as *const () as usize
                }
            }
        };
    };
    ($name:ident, $handler:ty) => {
        #[doc = "Package-local firmware IMU callback generated by `firmware_imu_read_callback!`."]
        #[cfg_attr(all(not(test), target_arch = "arm"), unsafe(no_mangle))]
        #[inline(never)]
        pub unsafe extern "C" fn $name(acc: *mut f32, gyro: *mut f32, mag: *mut f32, dt: f32) {
            // SAFETY: firmware invokes the IMU read callback with valid 3-float
            // buffers for the duration of this call.
            unsafe { $crate::__macro_support::imu_read_callback::<$handler>(acc, gyro, mag, dt) }
        }

        $crate::__vescpkg_image_offset!($name);

        // SAFETY: `$name` has the exact VESC IMU callback C ABI and is emitted
        // inside this package image.
        unsafe impl $crate::__macro_support::PackageImuReadCallback for $handler {
            #[cfg(target_arch = "arm")]
            fn state_source() -> $crate::PackageStateAccess<'static, Self::State> {
                unsafe fn package_state_ptr()
                -> Option<core::ptr::NonNull<<$handler as $crate::ImuReadHandler>::State>> {
                    // SAFETY: caller guarantees this image's loader ARG holds a live state value.
                    unsafe {
                        $crate::__macro_support::__firmware_package_state_ptr::<
                            <$handler as $crate::ImuReadHandler>::State,
                        >($crate::firmware_package_program_address!($name))
                    }
                }

                // SAFETY: `package_state_ptr` resolves the live startup-installed state for this image.
                unsafe {
                    $crate::__macro_support::__package_state_access(
                        <<$handler as $crate::ImuReadHandler>::State as $crate::PackageRuntimeState>::runtime_store(),
                        package_state_ptr,
                    )
                }
            }

            fn image_address() -> usize {
                $name as *const () as usize
            }
        }
    };
}
#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
fn dispatch_imu_read<T: ImuReadHandler>(
    state_source: &crate::PackageStateAccess<'static, T::State>,
    sample: ImuReadSample,
) {
    // C map: Float Out Boy's `imu_ref_callback` resolves `Data *` through `ARG` and
    // passes the sample to `balance_filter_update` at
    // `third_party/float-out-boy/src/main.c:759-764`. This must use the same state
    // source as app-data and custom-config: resolving only the Rust runtime
    // slot dropped IMU samples when that slot was absent, leaving raw VESC
    // pitch live while Float Out Boy's balance pitch stayed frozen.
    if let Some(mut context) = crate::StatefulCallbackContext::begin(state_source) {
        T::read(&mut context, sample);
    }
}

#[cfg(any(test, feature = "test-support"))]
pub(crate) fn invoke_stateful_imu_read_handler_with_phase_count<T: ImuReadHandler>(
    sample: ImuReadSample,
) -> Option<usize> {
    let source = crate::PackageStateAccess::from_store(
        <T::State as crate::PackageRuntimeState>::runtime_store(),
    );
    let mut context = crate::StatefulCallbackContext::begin(&source)?;
    T::read(&mut context, sample);
    Some(context.state_phase_count())
}

impl<T> ImuReadCallback for T
where
    T: PackageImuReadCallback,
{
    fn read(sample: ImuReadSample) {
        #[cfg(any(test, feature = "test-support", target_arch = "arm"))]
        dispatch_imu_read::<T>(&<T as PackageImuReadCallback>::state_source(), sample);
        #[cfg(all(not(test), not(feature = "test-support"), not(target_arch = "arm")))]
        let _ = sample;
    }
}

/// Firmware ABI trampoline for a typed IMU read callback.
///
/// # Safety
///
/// `acc`, `gyro`, and `mag` must each point to three readable `f32` values for the duration of
/// this call.
#[doc(hidden)]
pub unsafe extern "C" fn imu_read_callback<T: ImuReadCallback>(
    acc: *mut f32,
    gyro: *mut f32,
    mag: *mut f32,
    dt: f32,
) {
    // SAFETY: the callback contract guarantees three readable acceleration values.
    let Some(accel) = (unsafe { crate::firmware_array::<f32, 3>(acc.cast_const()) }) else {
        return;
    };
    // SAFETY: the callback contract guarantees three readable gyroscope values.
    let Some(gyro) = (unsafe { crate::firmware_array::<f32, 3>(gyro.cast_const()) }) else {
        return;
    };
    // SAFETY: the callback contract guarantees three readable magnetometer values.
    let Some(mag) = (unsafe { crate::firmware_array::<f32, 3>(mag.cast_const()) }) else {
        return;
    };
    // BLDC calls package IMU read callbacks with gyro axes already converted
    // from `m_gyro` degrees/sec to radians/sec at `imu/imu.c:704-727`.
    T::read(ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(accel[0])),
            ImuAccelerationY::new(AccelerationG::from_g(accel[1])),
            ImuAccelerationZ::new(AccelerationG::from_g(accel[2])),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(gyro[0])),
            ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(gyro[1])),
            ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(gyro[2])),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(mag[0])),
            ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(mag[1])),
            ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(mag[2])),
        ),
        ImuSamplePeriod::new(VescSeconds::from_seconds(dt)),
    ));
}

/// Install a typed IMU read callback against the live package ABI.
///
/// Package code supplies behavior through the `ImuReadCallback` trait; the SDK owns the
/// firmware callback signature and live binding selection.
/// IMU binding implementation that forwards to the live firmware ABI.
#[derive(Debug, Clone, Copy)]
pub struct RealImuBindings;

impl ImuBindings for RealImuBindings {
    fn is_ready(&self) -> bool {
        // SAFETY: `imu_startup_done` takes no pointers and reads firmware IMU state.
        unsafe { crate::ffi::imu_startup_done() }
    }

    fn roll(&self) -> AngleRadians {
        // SAFETY: `imu_get_roll` takes no pointers and returns a scalar angle.
        AngleRadians::from_radians(unsafe { crate::ffi::imu_get_roll() })
    }

    fn pitch(&self) -> AngleRadians {
        // SAFETY: `imu_get_pitch` takes no pointers and returns a scalar angle.
        AngleRadians::from_radians(unsafe { crate::ffi::imu_get_pitch() })
    }

    fn yaw(&self) -> AngleRadians {
        // SAFETY: `imu_get_yaw` takes no pointers and returns a scalar angle.
        AngleRadians::from_radians(unsafe { crate::ffi::imu_get_yaw() })
    }

    fn angular_rate(&self) -> ImuAngularRate {
        let mut gyro = [0.0; 3];
        // SAFETY: `gyro` is a valid, aligned 3-float output buffer for this call.
        unsafe { crate::ffi::imu_get_gyro(gyro.as_mut_ptr()) };
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(gyro[0])),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(gyro[1])),
            ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(gyro[2])),
        )
    }

    fn orientation(&self) -> ImuOrientation {
        let mut quaternions = [0.0; 4];
        // SAFETY: `quaternions` is a valid, aligned 4-float output buffer for this call.
        unsafe { crate::ffi::vesc_imu_get_quaternions(quaternions.as_mut_ptr()) };
        ImuOrientation::from_quaternion(ImuQuaternion::from_firmware_wxyz(quaternions))
    }

    fn acceleration(&self) -> ImuAcceleration {
        let mut values = [0.0; 3];
        // SAFETY: `values` is a valid, aligned 3-float output buffer for this call.
        unsafe { crate::ffi::imu_get_accel(values.as_mut_ptr()) };
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(values[0])),
            ImuAccelerationY::new(AccelerationG::from_g(values[1])),
            ImuAccelerationZ::new(AccelerationG::from_g(values[2])),
        )
    }

    fn magnetic_field(&self) -> ImuMagneticField {
        let mut values = [0.0; 3];
        // SAFETY: `values` is a valid, aligned 3-float output buffer for this call.
        unsafe { crate::ffi::imu_get_mag(values.as_mut_ptr()) };
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(values[0])),
            ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(values[1])),
            ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(values[2])),
        )
    }

    fn derotated_acceleration(&self) -> ImuAcceleration {
        let mut values = [0.0; 3];
        // SAFETY: `values` is a valid, aligned 3-float output buffer for this call.
        unsafe { crate::ffi::imu_get_accel_derotated(values.as_mut_ptr()) };
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(values[0])),
            ImuAccelerationY::new(AccelerationG::from_g(values[1])),
            ImuAccelerationZ::new(AccelerationG::from_g(values[2])),
        )
    }

    fn derotate_acceleration(&self, input: ImuAcceleration) -> ImuAcceleration {
        let input = input.map_axes(|x, y, z| {
            [
                x.acceleration().as_g(),
                y.acceleration().as_g(),
                z.acceleration().as_g(),
            ]
        });
        let mut output = [0.0; 3];
        // SAFETY: `input` and `output` are valid, aligned 3-float buffers for this call.
        unsafe { crate::ffi::imu_derotate(input.as_ptr(), output.as_mut_ptr()) };
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(output[0])),
            ImuAccelerationY::new(AccelerationG::from_g(output[1])),
            ImuAccelerationZ::new(AccelerationG::from_g(output[2])),
        )
    }

    fn derotated_angular_rate(&self) -> ImuAngularRate {
        let mut values = [0.0; 3];
        // SAFETY: `values` is a valid, aligned 3-float output buffer for this call.
        unsafe { crate::ffi::imu_get_gyro_derotated(values.as_mut_ptr()) };
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(values[0])),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(values[1])),
            ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(values[2])),
        )
    }

    fn set_yaw(&self, yaw: AngleRadians) {
        // SAFETY: `imu_set_yaw` takes a scalar yaw angle with no pointer preconditions.
        unsafe { crate::ffi::imu_set_yaw(yaw.as_degrees()) };
    }
}

/// High-level IMU API built on a binding implementation.
#[derive(Debug, Clone, Copy)]
pub struct ImuApi<B> {
    bindings: B,
}

/// Concrete `Copy` handle for live firmware IMU operations.
#[derive(Debug, Clone, Copy)]
pub struct FirmwareImu {
    api: ImuApi<RealImuBindings>,
}

impl FirmwareImu {
    pub(crate) const fn new() -> Self {
        Self {
            api: ImuApi::new(RealImuBindings),
        }
    }
}

impl private::Imu for FirmwareImu {}

impl Imu for FirmwareImu {
    fn is_ready(&self) -> bool {
        self.api.is_ready()
    }

    fn roll(&self) -> AngleRadians {
        self.api.roll()
    }

    fn pitch(&self) -> AngleRadians {
        self.api.pitch()
    }

    fn yaw(&self) -> AngleRadians {
        self.api.yaw()
    }

    fn rpy(&self) -> ImuAttitude {
        self.api.rpy()
    }

    fn calibrate(&self, yaw: AngleDegrees) -> Result<ImuCalibration, ImuCalibrationError> {
        self.api.calibrate(yaw)
    }

    fn attitude(&self) -> ImuAttitude {
        self.api.attitude()
    }

    fn angular_rate(&self) -> ImuAngularRate {
        self.api.angular_rate()
    }

    fn orientation(&self) -> ImuOrientation {
        self.api.orientation()
    }

    fn acceleration(&self) -> ImuAcceleration {
        self.api.acceleration()
    }

    fn magnetic_field(&self) -> ImuMagneticField {
        self.api.magnetic_field()
    }

    fn derotated_acceleration(&self) -> ImuAcceleration {
        self.api.derotated_acceleration()
    }

    fn derotate_acceleration(&self, input: ImuAcceleration) -> ImuAcceleration {
        self.api.derotate_acceleration(input)
    }

    fn set_yaw(&self, yaw: AngleRadians) {
        self.api.set_yaw(yaw);
    }

    fn derotated_angular_rate(&self) -> ImuAngularRate {
        self.api.derotated_angular_rate()
    }
}

mod private {
    pub trait Imu {}
}

/// Semantic IMU capability used by package code.
pub trait Imu: private::Imu {
    /// Return whether firmware IMU startup has completed.
    fn is_ready(&self) -> bool;
    /// Return the current roll angle in radians.
    fn roll(&self) -> AngleRadians;
    /// Return the current pitch angle in radians.
    fn pitch(&self) -> AngleRadians;
    /// Return the current yaw angle in radians.
    fn yaw(&self) -> AngleRadians;
    /// Return one copied firmware roll/pitch/yaw snapshot.
    fn rpy(&self) -> ImuAttitude;
    /// Run firmware calibration and copy its owned result.
    fn calibrate(&self, yaw: AngleDegrees) -> Result<ImuCalibration, ImuCalibrationError>;
    /// Return the current typed attitude.
    fn attitude(&self) -> ImuAttitude;
    /// Return typed angular rates.
    fn angular_rate(&self) -> ImuAngularRate;
    /// Return the current typed orientation.
    fn orientation(&self) -> ImuOrientation;
    /// Return firmware acceleration axes in g units.
    fn acceleration(&self) -> ImuAcceleration;
    /// Return firmware magnetic-field axes in microteslas.
    fn magnetic_field(&self) -> ImuMagneticField;
    /// Return derotated firmware acceleration axes in g units.
    fn derotated_acceleration(&self) -> ImuAcceleration;
    /// Derotate a caller-provided acceleration vector into the firmware frame.
    fn derotate_acceleration(&self, input: ImuAcceleration) -> ImuAcceleration;
    /// Set the firmware estimator yaw reference.
    fn set_yaw(&self, yaw: AngleRadians);
    /// Return derotated firmware gyro axes in degrees/sec.
    fn derotated_angular_rate(&self) -> ImuAngularRate;
}

impl<B: ImuBindings> ImuApi<B> {
    /// Construct a new IMU API wrapper.
    #[must_use]
    pub const fn new(bindings: B) -> Self {
        Self { bindings }
    }

    /// Return whether firmware IMU startup has completed.
    #[must_use]
    pub fn is_ready(&self) -> bool {
        self.bindings.is_ready()
    }

    /// Return firmware IMU roll in radians.
    #[must_use]
    pub fn roll(&self) -> AngleRadians {
        self.bindings.roll()
    }

    /// Return firmware IMU pitch in radians.
    #[must_use]
    pub fn pitch(&self) -> AngleRadians {
        self.bindings.pitch()
    }

    /// Return firmware IMU yaw in radians.
    #[must_use]
    pub fn yaw(&self) -> AngleRadians {
        self.bindings.yaw()
    }

    /// Return one copied firmware roll/pitch/yaw snapshot.
    #[must_use]
    pub fn rpy(&self) -> ImuAttitude {
        self.bindings.rpy()
    }

    /// Run firmware calibration and copy its owned result.
    pub fn calibrate(&self, yaw: AngleDegrees) -> Result<ImuCalibration, ImuCalibrationError> {
        self.bindings.calibrate(yaw)
    }

    /// Return firmware IMU attitude.
    #[must_use]
    pub fn attitude(&self) -> ImuAttitude {
        self.bindings.attitude()
    }

    /// Return firmware IMU gyro axes in degrees/sec.
    #[must_use]
    pub fn angular_rate(&self) -> ImuAngularRate {
        self.bindings.angular_rate()
    }

    /// Return firmware IMU orientation.
    #[must_use]
    pub fn orientation(&self) -> ImuOrientation {
        self.bindings.orientation()
    }

    /// Return firmware acceleration axes in g units.
    #[must_use]
    pub fn acceleration(&self) -> ImuAcceleration {
        self.bindings.acceleration()
    }

    /// Return firmware magnetic-field axes in microteslas.
    #[must_use]
    pub fn magnetic_field(&self) -> ImuMagneticField {
        self.bindings.magnetic_field()
    }

    /// Return derotated firmware acceleration axes in g units.
    #[must_use]
    pub fn derotated_acceleration(&self) -> ImuAcceleration {
        self.bindings.derotated_acceleration()
    }

    /// Derotate a caller-provided acceleration vector into the firmware frame.
    #[must_use]
    pub fn derotate_acceleration(&self, input: ImuAcceleration) -> ImuAcceleration {
        self.bindings.derotate_acceleration(input)
    }

    /// Set the firmware estimator yaw reference.
    pub fn set_yaw(&self, yaw: AngleRadians) {
        self.bindings.set_yaw(yaw);
    }

    /// Return derotated firmware gyro axes in degrees/sec.
    #[must_use]
    pub fn derotated_angular_rate(&self) -> ImuAngularRate {
        self.bindings.derotated_angular_rate()
    }
}

impl<B: ImuBindings> private::Imu for ImuApi<B> {}

impl<B: ImuBindings> Imu for ImuApi<B> {
    fn is_ready(&self) -> bool {
        self.is_ready()
    }

    fn roll(&self) -> AngleRadians {
        self.roll()
    }

    fn pitch(&self) -> AngleRadians {
        self.pitch()
    }

    fn yaw(&self) -> AngleRadians {
        self.yaw()
    }

    fn rpy(&self) -> ImuAttitude {
        self.rpy()
    }

    fn calibrate(&self, yaw: AngleDegrees) -> Result<ImuCalibration, ImuCalibrationError> {
        self.calibrate(yaw)
    }

    fn attitude(&self) -> ImuAttitude {
        self.attitude()
    }

    fn angular_rate(&self) -> ImuAngularRate {
        self.angular_rate()
    }

    fn orientation(&self) -> ImuOrientation {
        self.orientation()
    }

    fn acceleration(&self) -> ImuAcceleration {
        self.acceleration()
    }

    fn magnetic_field(&self) -> ImuMagneticField {
        self.magnetic_field()
    }

    fn derotated_acceleration(&self) -> ImuAcceleration {
        self.derotated_acceleration()
    }

    fn derotate_acceleration(&self, input: ImuAcceleration) -> ImuAcceleration {
        self.derotate_acceleration(input)
    }

    fn set_yaw(&self, yaw: AngleRadians) {
        self.set_yaw(yaw);
    }

    fn derotated_angular_rate(&self) -> ImuAngularRate {
        self.derotated_angular_rate()
    }
}

#[cfg(test)]
mod tests {
    use super::{
        IMU_LEASE_CALLBACK_ACTIVE, ImuReadCallback, ImuReadHandler, PackageImuReadCallback,
        imu_read_callback, leased_imu_read_callback,
    };
    use crate::types::{
        ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ, ImuAngularRate,
        ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw, ImuMagneticField,
        ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ, ImuReadSample, ImuSamplePeriod,
    };
    use crate::units::{AccelerationG, AngularVelocity, MagneticFluxDensity, VescSeconds};
    use core::f32::consts::FRAC_PI_2;
    use core::ptr::NonNull;
    use core::sync::atomic::{AtomicPtr, AtomicU8, AtomicUsize, Ordering};
    use std::sync::Mutex;

    static LAST_SAMPLE: Mutex<Option<ImuReadSample>> = Mutex::new(None);

    struct CaptureImuRead;

    impl ImuReadCallback for CaptureImuRead {
        fn read(sample: ImuReadSample) {
            *LAST_SAMPLE.lock().expect("capture lock poisoned") = Some(sample);
        }
    }

    struct State {
        samples: u8,
    }

    struct RuntimeImuRead;

    static RUNTIME_STATE: crate::PackageStateStore<State> = crate::PackageStateStore::new();
    static LOADER_RUNTIME_STATE: crate::PackageStateStore<State> = crate::PackageStateStore::new();
    static LOADER_STATE: AtomicPtr<State> = AtomicPtr::new(core::ptr::null_mut());
    static OBSERVED_SAMPLES: AtomicU8 = AtomicU8::new(0);
    static LEASE_CALLS: AtomicUsize = AtomicUsize::new(0);

    struct LeaseCallback;

    impl ImuReadCallback for LeaseCallback {
        fn read(_sample: ImuReadSample) {
            LEASE_CALLS.fetch_add(1, Ordering::Relaxed);
        }
    }

    unsafe fn loader_state() -> Option<NonNull<State>> {
        NonNull::new(LOADER_STATE.load(Ordering::Acquire))
    }

    impl crate::PackageRuntimeState for State {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &RUNTIME_STATE
        }
    }

    impl ImuReadHandler for RuntimeImuRead {
        type State = State;

        fn read(
            context: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _sample: ImuReadSample,
        ) {
            context.with_state_mut(|state| {
                state.samples += 1;
                OBSERVED_SAMPLES.store(state.samples, Ordering::SeqCst);
            });
        }
    }

    // SAFETY: unit-test implementation provides a dummy address never invoked by firmware.
    unsafe impl PackageImuReadCallback for RuntimeImuRead {
        fn image_address() -> usize {
            0
        }
    }

    struct LoaderImuRead;

    impl ImuReadHandler for LoaderImuRead {
        type State = State;

        fn read(
            context: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _sample: ImuReadSample,
        ) {
            context.with_state_mut(|state| {
                state.samples += 1;
            });
        }
    }

    // SAFETY: unit-test implementation provides a dummy address and test state source.
    unsafe impl PackageImuReadCallback for LoaderImuRead {
        fn state_source() -> crate::PackageStateAccess<'static, Self::State> {
            // C map: generated package callbacks use `ARG(PROG_ADDR)` from
            // `third_party/vesc_pkg_lib/vesc_c_if.h:697-700` as this fallback.
            // SAFETY: `loader_state` returns null or the test's live `State` pointer.
            unsafe {
                crate::__macro_support::__package_state_access(&LOADER_RUNTIME_STATE, loader_state)
            }
        }

        fn image_address() -> usize {
            0
        }
    }

    fn typed_sample() -> ImuReadSample {
        ImuReadSample::from_parts(
            ImuAcceleration::from_axes(
                ImuAccelerationX::new(AccelerationG::from_g(1.0)),
                ImuAccelerationY::new(AccelerationG::from_g(2.0)),
                ImuAccelerationZ::new(AccelerationG::from_g(3.0)),
            ),
            ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(FRAC_PI_2)),
                ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(
                    core::f32::consts::PI,
                )),
                ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(-FRAC_PI_2)),
            ),
            ImuMagneticField::from_axes(
                ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(4.0)),
                ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(5.0)),
                ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(6.0)),
            ),
            ImuSamplePeriod::new(VescSeconds::from_seconds(0.02)),
        )
    }

    #[test]
    fn imu_read_callback_maps_firmware_callback_gyro_radians_per_second() {
        let mut acc = [1.0, 2.0, 3.0];
        let mut gyro = [FRAC_PI_2, core::f32::consts::PI, -FRAC_PI_2];
        let mut mag = [4.0, 5.0, 6.0];

        // SAFETY: `acc`, `gyro`, and `mag` each point to 3 readable floats for this call.
        unsafe {
            imu_read_callback::<CaptureImuRead>(
                acc.as_mut_ptr(),
                gyro.as_mut_ptr(),
                mag.as_mut_ptr(),
                0.02,
            );
        }

        let sample = LAST_SAMPLE.lock().expect("capture lock poisoned").unwrap();
        assert_eq!(
            sample.acceleration().map_axes(|x, y, z| {
                (
                    x.acceleration().as_g(),
                    y.acceleration().as_g(),
                    z.acceleration().as_g(),
                )
            }),
            (1.0, 2.0, 3.0)
        );
        assert_eq!(
            sample.angular_rate().map_axes(|roll, pitch, yaw| {
                (
                    roll.angular_velocity().as_degrees_per_second(),
                    pitch.angular_velocity().as_degrees_per_second(),
                    yaw.angular_velocity().as_degrees_per_second(),
                )
            }),
            (90.0, 180.0, -90.0)
        );
        assert_eq!(
            sample.magnetic_field().map_axes(|x, y, z| {
                (
                    x.magnetic_flux_density().as_microteslas(),
                    y.magnetic_flux_density().as_microteslas(),
                    z.magnetic_flux_density().as_microteslas(),
                )
            }),
            (4.0, 5.0, 6.0)
        );
        assert_f32_eq!(sample.period().duration().as_seconds(), 0.02);
    }

    #[test]
    fn retained_imu_lease_callback_fails_closed_after_disable() {
        LEASE_CALLS.store(0, Ordering::Relaxed);
        let mut acc = [1.0, 0.0, 0.0];
        let mut gyro = [0.0; 3];
        let mut mag = [0.0; 3];
        IMU_LEASE_CALLBACK_ACTIVE.store(true, Ordering::Release);
        // SAFETY: `acc`, `gyro`, and `mag` each point to 3 readable floats for this call.
        unsafe {
            leased_imu_read_callback::<LeaseCallback>(
                acc.as_mut_ptr(),
                gyro.as_mut_ptr(),
                mag.as_mut_ptr(),
                0.02,
            );
        }
        IMU_LEASE_CALLBACK_ACTIVE.store(false, Ordering::Release);
        // SAFETY: `acc`, `gyro`, and `mag` are valid; callback fails closed when inactive.
        unsafe {
            leased_imu_read_callback::<LeaseCallback>(
                acc.as_mut_ptr(),
                gyro.as_mut_ptr(),
                mag.as_mut_ptr(),
                0.02,
            );
        }
        assert_eq!(LEASE_CALLS.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn imu_read_handler_dispatches_resolved_package_state() {
        let mut state = State { samples: 0 };
        OBSERVED_SAMPLES.store(0, Ordering::SeqCst);

        // C map: VESC's `lib_get_arg` returns the package ARG at
        // `third_party/vesc/lispBM/lispif_c_lib.c:151-158`; the IMU adapter
        // dispatches the package state source like Float Out Boy's callback at
        // `third_party/float-out-boy/src/main.c:759-764`.
        // SAFETY: `state` remains live on the stack until `RUNTIME_STATE.clear()` below.
        assert!(unsafe { RUNTIME_STATE.install(&mut state) });
        <RuntimeImuRead as ImuReadCallback>::read(typed_sample());
        RUNTIME_STATE.clear();
        assert_eq!(state.samples, 1);
        assert_eq!(OBSERVED_SAMPLES.load(Ordering::SeqCst), 1);

        <RuntimeImuRead as ImuReadCallback>::read(typed_sample());
        assert_eq!(OBSERVED_SAMPLES.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn imu_read_handler_validates_loader_package_state_identity() {
        let mut state = State { samples: 0 };
        // SAFETY: `state` remains live on the stack until `LOADER_RUNTIME_STATE.clear()` below.
        assert!(unsafe { LOADER_RUNTIME_STATE.install(&mut state) });
        LOADER_STATE.store(&raw mut state, Ordering::Release);

        <LoaderImuRead as ImuReadCallback>::read(typed_sample());

        LOADER_STATE.store(core::ptr::null_mut(), Ordering::Release);
        LOADER_RUNTIME_STATE.clear();
        assert_eq!(state.samples, 1);
    }

    #[test]
    fn runtime_imu_read_callback_keeps_null_firmware_arrays_inert() {
        OBSERVED_SAMPLES.store(0, Ordering::SeqCst);

        let mut gyro = [FRAC_PI_2, core::f32::consts::PI, -FRAC_PI_2];
        let mut mag = [0.0; 3];

        // SAFETY: null `acc` is rejected before dereferencing; `gyro` and `mag` are valid 3-float arrays.
        unsafe {
            imu_read_callback::<RuntimeImuRead>(
                core::ptr::null_mut(),
                gyro.as_mut_ptr(),
                mag.as_mut_ptr(),
                0.02,
            );
        }
        assert_eq!(OBSERVED_SAMPLES.load(Ordering::SeqCst), 0);
    }
}
