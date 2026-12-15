//! IMU semantic wrappers over firmware-proven units.

#[cfg(feature = "math")]
use crate::types::frame::{
    BodyAccelG, BodyGyroRadS, WorldYawRate, accel_norm_and_fz_world, world_yaw_rate,
};
#[cfg(feature = "math")]
use crate::units::Acceleration;
use crate::units::{
    AccelerationG, Angle, AngularVelocity, MagneticFluxDensity, SystemInstant, VescSeconds,
};

macro_rules! finite_imu_scalar {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(f32);

        impl $name {
            /// Construct a checked firmware configuration value.
            #[must_use]
            pub const fn try_new(value: f32) -> Option<Self> {
                if value.is_finite() && value >= 0.0 {
                    Some(Self(value))
                } else {
                    None
                }
            }

            /// Return the scalar value without erasing its configuration meaning.
            #[must_use]
            pub const fn value(self) -> f32 {
                self.0
            }
        }
    };
}

finite_imu_scalar!(
    ImuMahonyProportionalGain,
    "Firmware Mahony proportional gain (`CFG_PARAM_IMU_mahony_kp`)."
);
finite_imu_scalar!(
    ImuMahonyIntegralGain,
    "Firmware Mahony integral gain (`CFG_PARAM_IMU_mahony_ki`)."
);
finite_imu_scalar!(
    ImuMadgwickBeta,
    "Firmware Madgwick beta gain (`CFG_PARAM_IMU_madgwick_beta`)."
);

/// Firmware accelerometer calibration offset in g units.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct ImuAccelerationOffset(AccelerationG);

impl ImuAccelerationOffset {
    /// Construct an accelerometer offset from g units.
    #[must_use]
    pub fn try_new(value: AccelerationG) -> Option<Self> {
        value.as_g().is_finite().then_some(Self(value))
    }

    /// Return the offset in g units.
    #[must_use]
    pub const fn as_g(self) -> f32 {
        self.0.as_g()
    }
}

/// Firmware gyroscope calibration offset in degrees per second.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct ImuAngularRateOffset(AngularVelocity);

impl ImuAngularRateOffset {
    /// Construct a gyroscope offset from degrees per second.
    #[must_use]
    pub fn try_new(value: AngularVelocity) -> Option<Self> {
        value
            .as_degrees_per_second()
            .is_finite()
            .then_some(Self(value))
    }

    /// Return the offset in degrees per second.
    #[must_use]
    pub const fn as_degrees_per_second(self) -> f32 {
        self.0.as_degrees_per_second()
    }
}

/// Firmware IMU attitude as roll, pitch, and yaw angles.
///
/// C map: VESC exposes these angles through `imu_get_roll`,
/// `imu_get_pitch`, and `imu_get_yaw` at
/// `third_party/vesc/imu/imu.c:375-384`; those values are radians on the C ABI.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuAttitude {
    roll: Angle,
    pitch: Angle,
    yaw: Angle,
}
impl ImuAttitude {
    /// Group firmware IMU roll, pitch, and yaw into one attitude sample.
    #[must_use]
    pub const fn new(roll: Angle, pitch: Angle, yaw: Angle) -> Self {
        Self { roll, pitch, yaw }
    }

    /// Return firmware IMU roll.
    #[must_use]
    pub const fn roll(self) -> Angle {
        self.roll
    }

    /// Return firmware IMU pitch.
    #[must_use]
    pub const fn pitch(self) -> Angle {
        self.pitch
    }

    /// Return firmware IMU yaw.
    #[must_use]
    pub const fn yaw(self) -> Angle {
        self.yaw
    }
}

macro_rules! axis_type {
    ($name:ident, $unit:ty, $getter:ident, $from:ident, $as:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Clone, Copy, PartialEq)]
        #[repr(transparent)]
        pub struct $name($unit);

        impl $name {
            /// Construct directly from the underlying physical unit scalar.
            #[must_use]
            pub const fn $from(value: f32) -> Self {
                Self(<$unit>::$from(value))
            }

            /// Return the underlying physical unit scalar.
            #[must_use]
            pub const fn $as(self) -> f32 {
                self.0.$as()
            }

            /// Wrap one typed hardware axis.
            #[must_use]
            pub const fn new(value: $unit) -> Self {
                Self(value)
            }

            /// Return the typed unit for this axis.
            #[must_use]
            pub const fn $getter(self) -> $unit {
                self.0
            }
        }
    };
}

axis_type!(
    ImuAccelerationX,
    AccelerationG,
    acceleration,
    from_g,
    as_g,
    "Hardware IMU acceleration x-axis sample in g units."
);
axis_type!(
    ImuAccelerationY,
    AccelerationG,
    acceleration,
    from_g,
    as_g,
    "Hardware IMU acceleration y-axis sample in g units."
);
axis_type!(
    ImuAccelerationZ,
    AccelerationG,
    acceleration,
    from_g,
    as_g,
    "Hardware IMU acceleration z-axis sample in g units."
);
axis_type!(
    ImuAngularRateRoll,
    AngularVelocity,
    angular_velocity,
    from_degrees_per_second,
    as_degrees_per_second,
    "Hardware IMU roll-axis angular-rate sample."
);
axis_type!(
    ImuAngularRatePitch,
    AngularVelocity,
    angular_velocity,
    from_degrees_per_second,
    as_degrees_per_second,
    "Hardware IMU pitch-axis angular-rate sample."
);
axis_type!(
    ImuAngularRateYaw,
    AngularVelocity,
    angular_velocity,
    from_degrees_per_second,
    as_degrees_per_second,
    "Hardware IMU yaw-axis angular-rate sample."
);
axis_type!(
    ImuMagneticFieldX,
    MagneticFluxDensity,
    magnetic_flux_density,
    from_microteslas,
    as_microteslas,
    "Hardware IMU magnetic x-axis sample."
);
axis_type!(
    ImuMagneticFieldY,
    MagneticFluxDensity,
    magnetic_flux_density,
    from_microteslas,
    as_microteslas,
    "Hardware IMU magnetic y-axis sample."
);
axis_type!(
    ImuMagneticFieldZ,
    MagneticFluxDensity,
    magnetic_flux_density,
    from_microteslas,
    as_microteslas,
    "Hardware IMU magnetic z-axis sample."
);

/// Firmware IMU acceleration vector in g units.
///
/// C map: VESC copies the compensated acceleration vector into the public
/// IMU buffer at `third_party/vesc/imu/imu.c:391-393`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuAcceleration {
    x: ImuAccelerationX,
    y: ImuAccelerationY,
    z: ImuAccelerationZ,
}

impl ImuAcceleration {
    /// Wrap named hardware acceleration axes.
    #[must_use]
    pub const fn from_axes(x: ImuAccelerationX, y: ImuAccelerationY, z: ImuAccelerationZ) -> Self {
        Self { x, y, z }
    }

    /// Return x-axis acceleration.
    #[must_use]
    pub const fn x(self) -> AccelerationG {
        self.x.acceleration()
    }

    /// Return y-axis acceleration.
    #[must_use]
    pub const fn y(self) -> AccelerationG {
        self.y.acceleration()
    }

    /// Return z-axis acceleration.
    #[must_use]
    pub const fn z(self) -> AccelerationG {
        self.z.acceleration()
    }

    /// Visit named axes without exposing firmware-order arrays.
    pub fn map_axes<R>(
        self,
        f: impl FnOnce(ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ) -> R,
    ) -> R {
        f(self.x, self.y, self.z)
    }

    /// Return the squared Euclidean acceleration magnitude `ax^2 + ay^2 + az^2` in `g^2`.
    #[must_use]
    pub const fn norm_sq_g(self) -> f32 {
        let ax = self.x.as_g();
        let ay = self.y.as_g();
        let az = self.z.as_g();
        ax * ax + ay * ay + az * az
    }

    /// Return the Euclidean acceleration magnitude `||a||` in `g`, or `None` if non-finite.
    #[cfg(feature = "math")]
    #[must_use]
    pub fn norm_g(self) -> Option<AccelerationG> {
        BodyAccelG::from_imu(self).norm_g()
    }
}

/// Firmware IMU angular-rate vector from `imu_get_gyro`, in degrees/sec.
///
/// C map: VESC copies the filtered degree-rate vector at
/// `third_party/vesc/imu/imu.c:395-396`; its package read callback converts
/// the same vector to radians/sec at `third_party/vesc/imu/imu.c:712-715`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuAngularRate {
    roll: ImuAngularRateRoll,
    pitch: ImuAngularRatePitch,
    yaw: ImuAngularRateYaw,
}

impl ImuAngularRate {
    /// Wrap named hardware angular-rate axes.
    #[must_use]
    pub const fn from_axes(
        roll: ImuAngularRateRoll,
        pitch: ImuAngularRatePitch,
        yaw: ImuAngularRateYaw,
    ) -> Self {
        Self { roll, pitch, yaw }
    }

    /// Visit named axes without exposing firmware-order arrays.
    pub fn map_axes<R>(
        self,
        f: impl FnOnce(ImuAngularRateRoll, ImuAngularRatePitch, ImuAngularRateYaw) -> R,
    ) -> R {
        f(self.roll, self.pitch, self.yaw)
    }

    /// Return roll-axis angular rate.
    #[must_use]
    pub const fn roll(self) -> AngularVelocity {
        self.roll.angular_velocity()
    }

    /// Return pitch-axis angular rate.
    #[must_use]
    pub const fn pitch(self) -> AngularVelocity {
        self.pitch.angular_velocity()
    }

    /// Return yaw-axis angular rate.
    #[must_use]
    pub const fn yaw(self) -> AngularVelocity {
        self.yaw.angular_velocity()
    }
}

/// Firmware IMU magnetic-field vector in microteslas.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuMagneticField {
    x: ImuMagneticFieldX,
    y: ImuMagneticFieldY,
    z: ImuMagneticFieldZ,
}

impl ImuMagneticField {
    /// Wrap named hardware magnetic-field axes.
    #[must_use]
    pub const fn from_axes(
        x: ImuMagneticFieldX,
        y: ImuMagneticFieldY,
        z: ImuMagneticFieldZ,
    ) -> Self {
        Self { x, y, z }
    }

    /// Return x-axis magnetic flux density.
    #[must_use]
    pub const fn x(self) -> MagneticFluxDensity {
        self.x.magnetic_flux_density()
    }

    /// Return y-axis magnetic flux density.
    #[must_use]
    pub const fn y(self) -> MagneticFluxDensity {
        self.y.magnetic_flux_density()
    }

    /// Return z-axis magnetic flux density.
    #[must_use]
    pub const fn z(self) -> MagneticFluxDensity {
        self.z.magnetic_flux_density()
    }

    /// Visit named axes without exposing firmware-order arrays.
    pub fn map_axes<R>(
        self,
        f: impl FnOnce(ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ) -> R,
    ) -> R {
        f(self.x, self.y, self.z)
    }
}

macro_rules! quaternion_component_type {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Debug, Clone, Copy, PartialEq)]
        #[repr(transparent)]
        pub struct $name(f32);

        impl $name {
            /// Wrap one typed quaternion component.
            #[must_use]
            pub const fn new(value: f32) -> Self {
                Self(value)
            }

            /// Return the scalar quaternion component.
            #[must_use]
            pub const fn as_f32(self) -> f32 {
                self.0
            }
        }
    };
}

quaternion_component_type!(
    ImuQuaternionW,
    "Hardware IMU attitude quaternion scalar component."
);
quaternion_component_type!(
    ImuQuaternionX,
    "Hardware IMU attitude quaternion x component."
);
quaternion_component_type!(
    ImuQuaternionY,
    "Hardware IMU attitude quaternion y component."
);
quaternion_component_type!(
    ImuQuaternionZ,
    "Hardware IMU attitude quaternion z component."
);

/// Quaternion used by the firmware IMU orientation sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuQuaternion {
    w: ImuQuaternionW,
    x: ImuQuaternionX,
    y: ImuQuaternionY,
    z: ImuQuaternionZ,
}

impl ImuQuaternion {
    /// Create an IMU attitude quaternion from named components.
    #[must_use]
    pub const fn from_components(
        w: ImuQuaternionW,
        x: ImuQuaternionX,
        y: ImuQuaternionY,
        z: ImuQuaternionZ,
    ) -> Self {
        Self { w, x, y, z }
    }

    /// Return the scalar component.
    #[must_use]
    pub const fn w(self) -> ImuQuaternionW {
        self.w
    }

    /// Return the x component.
    #[must_use]
    pub const fn x(self) -> ImuQuaternionX {
        self.x
    }

    /// Return the y component.
    #[must_use]
    pub const fn y(self) -> ImuQuaternionY {
        self.y
    }

    /// Return the z component.
    #[must_use]
    pub const fn z(self) -> ImuQuaternionZ {
        self.z
    }

    /// Return the conjugate quaternion `[w, -x, -y, -z]`.
    #[must_use]
    pub const fn conjugate(self) -> Self {
        Self::from_components(
            self.w,
            ImuQuaternionX::new(-self.x.as_f32()),
            ImuQuaternionY::new(-self.y.as_f32()),
            ImuQuaternionZ::new(-self.z.as_f32()),
        )
    }

    /// Normalize this quaternion to unit `[w, x, y, z]`, returning `None` if degenerate or non-finite.
    #[cfg(feature = "math")]
    pub(crate) fn normalized_wxyz(self) -> Option<[f32; 4]> {
        let qw = self.w.as_f32();
        let qx = self.x.as_f32();
        let qy = self.y.as_f32();
        let qz = self.z.as_f32();
        if !qw.is_finite() || !qx.is_finite() || !qy.is_finite() || !qz.is_finite() {
            return None;
        }
        let norm_sq = qw * qw + qx * qx + qy * qy + qz * qz;
        if !norm_sq.is_finite() || norm_sq <= 1.0e-12 {
            return None;
        }
        let inv_norm = 1.0 / crate::sqrt(norm_sq);
        if !inv_norm.is_finite() {
            return None;
        }
        Some([qw * inv_norm, qx * inv_norm, qy * inv_norm, qz * inv_norm])
    }

    /// Normalize this quaternion to unit length, returning `None` if degenerate or non-finite.
    #[cfg(feature = "math")]
    #[must_use]
    pub fn normalized(self) -> Option<Self> {
        self.normalized_wxyz().map(Self::from_firmware_wxyz)
    }

    /// Translate VESC's quaternion buffer at the private FFI boundary.
    ///
    /// C map: VESC writes q0..q3 into q[0..3] at
    /// `third_party/vesc/imu/imu.c:438-443`; Float Out Boy consumes that same
    /// order at `third_party/float-out-boy/src/balance_filter.c:54-59`.
    pub(crate) const fn from_firmware_wxyz(components: [f32; 4]) -> Self {
        Self::from_components(
            ImuQuaternionW::new(components[0]),
            ImuQuaternionX::new(components[1]),
            ImuQuaternionY::new(components[2]),
            ImuQuaternionZ::new(components[3]),
        )
    }
}

/// Firmware IMU orientation sample.
#[derive(Debug, Clone, Copy, PartialEq)]
#[repr(transparent)]
pub struct ImuOrientation(ImuQuaternion);

impl ImuOrientation {
    /// Identity orientation used before firmware has produced a sample.
    #[must_use]
    pub const fn identity() -> Self {
        Self::from_quaternion(ImuQuaternion::from_components(
            ImuQuaternionW::new(1.0),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(0.0),
            ImuQuaternionZ::new(0.0),
        ))
    }

    /// Wrap a typed quaternion as an IMU orientation.
    #[must_use]
    pub const fn from_quaternion(quaternion: ImuQuaternion) -> Self {
        Self(quaternion)
    }

    /// Return the typed quaternion represented by this orientation.
    #[must_use]
    pub const fn quaternion(self) -> ImuQuaternion {
        self.0
    }

    /// Compute Euler roll (`atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))`), returning `Angle::ZERO` if non-finite or degenerate.
    #[cfg(feature = "math")]
    #[must_use]
    pub fn roll(self) -> Angle {
        let Some([qw, qx, qy, qz]) = self.0.normalized_wxyz() else {
            return Angle::ZERO;
        };
        Angle::from_radians(crate::atan2(
            2.0 * (qw * qx + qy * qz),
            1.0 - 2.0 * (qx * qx + qy * qy),
        ))
    }

    /// Compute Euler pitch matching [`crate::AxisMahony::pitch`], returning `Angle::ZERO` if non-finite or degenerate.
    #[cfg(feature = "math")]
    #[must_use]
    pub fn pitch(self) -> Angle {
        let Some([qw, qx, qy, qz]) = self.0.normalized_wxyz() else {
            return Angle::ZERO;
        };
        let projection = -2.0 * (qx * qz - qw * qy);
        Angle::from_radians(crate::asin(projection.clamp(-1.0, 1.0)))
    }

    /// Rotate body-frame gyro rates into world frame and extract vertical yaw rate (`+z` up).
    #[cfg(feature = "math")]
    #[must_use]
    pub fn world_yaw_rate(self, rate: ImuAngularRate) -> Option<WorldYawRate> {
        world_yaw_rate(self.0, BodyGyroRadS::from_imu(rate))
    }

    /// Compute `||f_b||` (`g`) and world vertical specific force `f_z_world` (`m/s^2`).
    #[cfg(feature = "math")]
    #[must_use]
    pub fn accel_norm_and_fz_world(
        self,
        accel: ImuAcceleration,
    ) -> Option<(AccelerationG, Acceleration)> {
        accel_norm_and_fz_world(BodyAccelG::from_imu(accel), self)
    }
}

/// Hardware IMU sample copied by the firmware read callback.
///
/// C map: VESC invokes the package callback with acceleration, converted
/// gyro radians/sec, magnetometer data, and elapsed seconds at
/// `third_party/vesc/imu/imu.c:581-595,743-745`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuReadSample {
    acceleration: ImuAcceleration,
    angular_rate: ImuAngularRate,
    magnetic_field: ImuMagneticField,
    period: VescSeconds,
}
impl ImuReadSample {
    /// Build a sample from typed hardware values.
    #[must_use]
    pub const fn from_parts(
        acceleration: ImuAcceleration,
        angular_rate: ImuAngularRate,
        magnetic_field: ImuMagneticField,
        period: VescSeconds,
    ) -> Self {
        Self {
            acceleration,
            angular_rate,
            magnetic_field,
            period,
        }
    }

    /// Return the hardware acceleration sample.
    #[must_use]
    pub const fn acceleration(self) -> ImuAcceleration {
        self.acceleration
    }

    /// Return the hardware angular-rate sample.
    #[must_use]
    pub const fn angular_rate(self) -> ImuAngularRate {
        self.angular_rate
    }

    /// Return the hardware magnetic-field sample.
    #[must_use]
    pub const fn magnetic_field(self) -> ImuMagneticField {
        self.magnetic_field
    }

    /// Return the sample period.
    #[must_use]
    pub const fn period(self) -> VescSeconds {
        self.period
    }

    /// Pair this IMU callback sample with synchronous read-completion provenance.
    #[must_use]
    pub const fn timed_at_read(self, read_completed: SystemInstant) -> crate::TimedSnapshot<Self> {
        self.timed_with(crate::SampleTime::ReadCompleted(read_completed))
    }

    /// Pair this IMU callback sample with explicit [`crate::SampleTime`] provenance.
    #[must_use]
    pub const fn timed_with(self, time: crate::SampleTime) -> crate::TimedSnapshot<Self> {
        crate::TimedSnapshot::new(self, time)
    }
}

#[cfg(test)]
mod tests {
    use super::{
        ImuAccelerationOffset, ImuAngularRateOffset, ImuMadgwickBeta, ImuMahonyIntegralGain,
        ImuMahonyProportionalGain,
    };
    use crate::units::{AccelerationG, AngularVelocity};

    #[test]
    fn configuration_scalars_reject_non_finite_values() {
        const PROPORTIONAL: Option<ImuMahonyProportionalGain> =
            ImuMahonyProportionalGain::try_new(0.2);
        const INTEGRAL: Option<ImuMahonyIntegralGain> = ImuMahonyIntegralGain::try_new(0.0);

        assert_eq!(PROPORTIONAL.expect("valid proportional gain").value(), 0.2);
        assert_eq!(INTEGRAL.expect("valid integral gain").value(), 0.0);
        assert!(ImuMahonyProportionalGain::try_new(f32::NAN).is_none());
        assert!(ImuMahonyIntegralGain::try_new(f32::INFINITY).is_none());
        assert!(ImuMadgwickBeta::try_new(f32::NEG_INFINITY).is_none());
        assert!(ImuMahonyProportionalGain::try_new(-0.1).is_none());
        assert!(ImuMahonyIntegralGain::try_new(-0.1).is_none());
        assert!(ImuMadgwickBeta::try_new(-0.1).is_none());
    }

    #[test]
    fn calibration_offsets_preserve_firmware_units() {
        let acceleration =
            ImuAccelerationOffset::try_new(AccelerationG::from_g(-0.125)).expect("finite g");
        assert_eq!(acceleration.as_g(), -0.125);

        let angular_rate =
            ImuAngularRateOffset::try_new(AngularVelocity::from_degrees_per_second(3.5))
                .expect("finite degree rate");
        assert_eq!(angular_rate.as_degrees_per_second(), 3.5);
    }

    #[test]
    fn acceleration_norm_sq_and_quaternion_conjugate_work_without_math() {
        let accel = super::ImuAcceleration::from_axes(
            super::ImuAccelerationX::from_g(3.0),
            super::ImuAccelerationY::from_g(-4.0),
            super::ImuAccelerationZ::from_g(0.0),
        );
        assert_eq!(accel.norm_sq_g(), 25.0);

        let q = super::ImuQuaternion::from_components(
            super::ImuQuaternionW::new(0.5),
            super::ImuQuaternionX::new(0.1),
            super::ImuQuaternionY::new(-0.2),
            super::ImuQuaternionZ::new(0.3),
        );
        let conj = q.conjugate();
        assert_eq!(conj.w().as_f32(), 0.5);
        assert_eq!(conj.x().as_f32(), -0.1);
        assert_eq!(conj.y().as_f32(), 0.2);
        assert_eq!(conj.z().as_f32(), -0.3);
    }

    #[cfg(feature = "math")]
    #[test]
    fn orientation_roll_pitch_yaw_rate_and_accel_helpers_match_conventions() {
        use crate::units::STANDARD_GRAVITY_MPS2;

        let accel = super::ImuAcceleration::from_axes(
            super::ImuAccelerationX::from_g(0.0),
            super::ImuAccelerationY::from_g(3.0),
            super::ImuAccelerationZ::from_g(4.0),
        );
        assert_eq!(accel.norm_g().expect("finite accel").as_g(), 5.0);
        let non_finite = super::ImuAcceleration::from_axes(
            super::ImuAccelerationX::from_g(f32::NAN),
            super::ImuAccelerationY::from_g(0.0),
            super::ImuAccelerationZ::from_g(1.0),
        );
        assert!(non_finite.norm_g().is_none());

        let half_roll = 0.5 * 25.0_f32.to_radians();
        let rolled = super::ImuOrientation::from_quaternion(super::ImuQuaternion::from_components(
            super::ImuQuaternionW::new(half_roll.cos()),
            super::ImuQuaternionX::new(half_roll.sin()),
            super::ImuQuaternionY::new(0.0),
            super::ImuQuaternionZ::new(0.0),
        ));
        assert!((rolled.roll().as_degrees() - 25.0).abs() < 1.0e-4);

        let half_pitch = 0.5 * 30.0_f32.to_radians();
        let pitched =
            super::ImuOrientation::from_quaternion(super::ImuQuaternion::from_components(
                super::ImuQuaternionW::new(half_pitch.cos()),
                super::ImuQuaternionX::new(0.0),
                super::ImuQuaternionY::new(half_pitch.sin()),
                super::ImuQuaternionZ::new(0.0),
            ));
        let mahony = crate::AxisMahony::from_orientation(pitched);
        assert!((pitched.pitch().as_radians() - mahony.pitch().as_radians()).abs() < 1.0e-6);

        let rate = super::ImuAngularRate::from_axes(
            super::ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(1.0)),
            super::ImuAngularRatePitch::new(AngularVelocity::ZERO),
            super::ImuAngularRateYaw::new(AngularVelocity::ZERO),
        );
        let yaw = pitched.world_yaw_rate(rate).expect("valid unit quat");
        assert!((yaw.as_radians_per_second() + 0.5).abs() < 1.0e-5);

        let (norm_g, f_z_world) = super::ImuOrientation::identity()
            .accel_norm_and_fz_world(accel)
            .expect("valid accel");
        assert_eq!(norm_g.as_g(), 5.0);
        assert!(
            (f_z_world.as_meters_per_second_squared() - 4.0 * STANDARD_GRAVITY_MPS2).abs() < 1.0e-4
        );
    }
}
