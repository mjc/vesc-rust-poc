//! Float-Out-Boy-specific Trail Feel kinematics and semantic-boundary wrappers.
//!
//! Generic frame-tagged 3D vectors (`Vec3`, `BodyFrame`, `WorldFrame`, `BodyAccelG`,
//! `BodyAccelMps2`, `WorldAccelMps2`, `BodyGyroRadS`, `WorldGyroRadS`, `WorldYawRate`)
//! and shared quaternion rotation math live in `vescpkg-rs` and are re-exported here.
//! This module retains only Float-Out-Boy-specific wrappers and one-wheel mounting conventions:
//! - [`BoardSpeed`] (gyro-compensated board speed) vs `vescpkg_rs::VehicleSpeed` (raw wheel speed).
//! - [`RideCurrent`] (pre-darkride directional ride current) vs `vescpkg_rs::MotorCurrent`.
//! - [`BodyLeverArmM`], [`WorldUnitVec`], [`WorldVelocityMps`], and `[-1, 0, 0]` forward tangent.

use crate::protocol::FloatOutBoyDarkRideState;
use vescpkg_rs::prelude::{
    Acceleration, Current, Distance, ImuQuaternion, MotorCurrent, STANDARD_GRAVITY_MPS2, Speed,
    VescSeconds,
};
pub use vescpkg_rs::prelude::{
    BodyAccelG, BodyAccelMps2, BodyFrame, BodyGyroRadS, RadPerSec, Unitless, Vec3, WorldAccelMps2,
    WorldFrame, WorldGyroRadS, WorldYawRate, accel_norm_and_fz_world, world_yaw_rate,
};

/// Standard gravity in `m/s^2`, re-exported from `vescpkg-rs-units`.
pub const GRAVITY_M_S2: f32 = STANDARD_GRAVITY_MPS2;

/// 3D body-frame lever arm from wheel axle center to IMU sensor in meters.
#[repr(transparent)]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct BodyLeverArmM(Vec3<BodyFrame, Distance>);

impl BodyLeverArmM {
    /// Zero lever arm (`[0.0, 0.0, 0.0] m`).
    pub const ZERO: Self = Self(Vec3::ZERO);

    /// Construct a body-frame lever arm from `[x, y, z]` meters.
    #[must_use]
    pub const fn new(axes: [f32; 3]) -> Self {
        Self(Vec3::new(axes))
    }

    /// Return the raw `[x, y, z]` components in meters.
    #[must_use]
    pub const fn as_array(self) -> [f32; 3] {
        self.0.as_array()
    }

    /// True when all three components are finite.
    #[must_use]
    pub const fn is_finite(self) -> bool {
        self.0.is_finite()
    }

    /// Squared Euclidean norm (`x^2 + y^2 + z^2`) in `m^2`.
    #[must_use]
    pub const fn norm_sq(self) -> f32 {
        self.0.norm_sq()
    }

    /// True when the lever arm is non-zero in any axis.
    #[must_use]
    pub fn is_nonzero(self) -> bool {
        self.norm_sq() > 0.0
    }

    /// Centripetal lever-arm acceleration `omega_b x (omega_b x rho_b)` in `m/s^2`.
    #[must_use]
    pub const fn centripetal_accel(self, omega: BodyGyroRadS) -> BodyAccelMps2 {
        let omega_axes = omega.as_array();
        let rho_axes = self.0.as_array();
        let omega_cross_rho = cross3(omega_axes, rho_axes);
        BodyAccelMps2::new(cross3(omega_axes, omega_cross_rho))
    }

    /// Tangential lever-arm acceleration `(delta_omega / dt) x rho_b`.
    #[must_use]
    pub const fn tangential_accel(
        self,
        delta_omega: BodyGyroRadS,
        dt: VescSeconds,
    ) -> BodyAccelMps2 {
        let inv_dt = 1.0 / dt.as_seconds();
        let [dx, dy, dz] = delta_omega.as_array();
        let alpha = [dx * inv_dt, dy * inv_dt, dz * inv_dt];
        BodyAccelMps2::new(cross3(alpha, self.0.as_array()))
    }
}

/// Unit direction vector in world coordinates (`+z` up).
#[repr(transparent)]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct WorldUnitVec(Vec3<WorldFrame, Unitless>);

impl WorldUnitVec {
    /// Construct a world-frame unit direction vector from `[x, y, z]`.
    #[must_use]
    pub const fn new(axes: [f32; 3]) -> Self {
        Self(Vec3::new(axes))
    }

    /// Return the raw `[x, y, z]` components.
    #[must_use]
    pub const fn as_array(self) -> [f32; 3] {
        self.0.as_array()
    }

    /// Scale this unit tangent direction by a signed [`BoardSpeed`] to obtain world velocity.
    #[must_use]
    pub const fn scale_speed(self, speed: BoardSpeed) -> WorldVelocityMps {
        let [ux, uy, uz] = self.0.as_array();
        let v = speed.as_meters_per_second();
        WorldVelocityMps::new([ux * v, uy * v, uz * v])
    }

    /// Scale this unit tangent direction by a signed [`Acceleration`] to obtain world acceleration.
    #[must_use]
    pub const fn scale_accel(self, accel: Acceleration) -> WorldAccelMps2 {
        let [ux, uy, uz] = self.0.as_array();
        let a = accel.as_meters_per_second_squared();
        WorldAccelMps2::new([ux * a, uy * a, uz * a])
    }

    /// Project a world-frame acceleration onto this world unit direction.
    #[must_use]
    pub const fn dot_accel(self, accel: WorldAccelMps2) -> Acceleration {
        let [ux, uy, uz] = self.0.as_array();
        let [ax, ay, az] = accel.as_array();
        Acceleration::from_meters_per_second_squared(ux * ax + uy * ay + uz * az)
    }
}

/// 3D world-frame linear velocity vector `[vx, vy, vz]` in `m/s`.
#[repr(transparent)]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct WorldVelocityMps(Vec3<WorldFrame, Speed>);

impl WorldVelocityMps {
    /// Construct a world-frame velocity vector from `[vx, vy, vz]` in `m/s`.
    #[must_use]
    pub const fn new(axes: [f32; 3]) -> Self {
        Self(Vec3::new(axes))
    }

    /// Return the raw `[vx, vy, vz]` components in `m/s`.
    #[must_use]
    pub const fn as_array(self) -> [f32; 3] {
        self.0.as_array()
    }

    /// Horizontal turning centripetal acceleration `[0, 0, omega_z_world] x v_w` in `m/s^2`.
    ///
    /// Uses only world vertical yaw rate `omega_z` so board balance pitch rate never
    /// injects fictitious vertical acceleration.
    #[must_use]
    pub const fn yaw_centripetal_accel(self, omega_world: WorldGyroRadS) -> WorldAccelMps2 {
        let wz = omega_world.yaw_rate().as_radians_per_second();
        let [vx, vy, _] = self.0.as_array();
        WorldAccelMps2::new([-wz * vy, wz * vx, 0.0])
    }
}

/// Gyro-compensated longitudinal board speed (`v_vesc - r_wheel * gyro_axle`).
///
/// Distinct from [`vescpkg_rs::VehicleSpeed`] (raw VESC wheel speed) so uncompensated
/// wheel speed cannot silently flow into downstream board-kinematics consumers.
#[repr(transparent)]
#[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
pub struct BoardSpeed(Speed);

impl BoardSpeed {
    /// Zero board speed (`0.0 m/s`).
    pub const ZERO: Self = Self(Speed::ZERO);

    /// Wrap a gyro-compensated [`Speed`].
    #[must_use]
    pub const fn from_speed(speed: Speed) -> Self {
        Self(speed)
    }

    /// Construct from a signed longitudinal board speed in `m/s`.
    #[must_use]
    pub const fn from_meters_per_second(mps: f32) -> Self {
        Self(Speed::from_meters_per_second(mps))
    }

    /// Return the underlying [`Speed`].
    #[must_use]
    pub const fn speed(self) -> Speed {
        self.0
    }

    /// Return the signed longitudinal board speed in `m/s`.
    #[must_use]
    pub const fn as_meters_per_second(self) -> f32 {
        self.0.as_meters_per_second()
    }

    /// Return the non-negative speed magnitude as a [`Speed`].
    #[must_use]
    pub const fn abs(self) -> Speed {
        self.0.abs()
    }

    /// True when the underlying speed is finite.
    #[must_use]
    pub const fn is_finite(self) -> bool {
        self.0.is_finite()
    }
}

/// Directional ride-frame current (before darkride motor polarity inversion).
///
/// Distinct from [`MotorCurrent`] (post-darkride motor-frame current) so ride-frame
/// PID/feedforward currents cannot mix with motor-frame bounds without an explicit
/// [`FloatOutBoyDarkRideState`] sign conversion.
#[repr(transparent)]
#[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
pub struct RideCurrent(Current);

impl RideCurrent {
    /// Zero ride-frame current (`0.0 A`).
    pub const ZERO: Self = Self(Current::ZERO);

    /// Wrap a ride-frame [`Current`].
    #[must_use]
    pub const fn new(current: Current) -> Self {
        Self(current)
    }

    /// Construct from ride-frame amps (`+` = forward ride torque).
    #[must_use]
    pub const fn from_amps(amps: f32) -> Self {
        Self(Current::from_amps(amps))
    }

    /// Return the underlying [`Current`].
    #[must_use]
    pub const fn current(self) -> Current {
        self.0
    }

    /// Return the raw signed current in amps.
    #[must_use]
    pub const fn as_amps(self) -> f32 {
        self.0.as_amps()
    }

    /// True when the underlying current is finite.
    #[must_use]
    pub const fn is_finite(self) -> bool {
        self.0.is_finite()
    }

    /// Linearly interpolate toward `target` by `alpha`.
    #[must_use]
    pub fn lerp(self, target: Self, alpha: f32) -> Self {
        Self(self.0.lerp(target.0, alpha))
    }

    /// Map this ride-frame current into motor coordinates using `darkride`.
    #[must_use]
    pub(crate) fn into_motor_current(self, darkride: FloatOutBoyDarkRideState) -> MotorCurrent {
        darkride.apply_sign(MotorCurrent::new(self.0))
    }

    /// Map a motor-frame current back into ride coordinates using `darkride`.
    #[must_use]
    pub(crate) fn from_motor_current(
        darkride: FloatOutBoyDarkRideState,
        motor: MotorCurrent,
    ) -> Self {
        Self(darkride.apply_sign(motor).current())
    }
}

const _: () = assert!(core::mem::size_of::<BodyLeverArmM>() == core::mem::size_of::<[f32; 3]>());
const _: () = assert!(core::mem::size_of::<WorldUnitVec>() == core::mem::size_of::<[f32; 3]>());
const _: () = assert!(core::mem::size_of::<WorldVelocityMps>() == core::mem::size_of::<[f32; 3]>());
const _: () = assert!(core::mem::size_of::<BoardSpeed>() == core::mem::size_of::<f32>());
const _: () = assert!(core::mem::size_of::<RideCurrent>() == core::mem::size_of::<f32>());

#[inline]
#[must_use]
const fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Forward rolling unit tangent in world coordinates (`forward_b = [-1, 0, 0]`).
#[inline]
#[must_use]
pub(crate) fn forward_tangent_world(quat: ImuQuaternion) -> WorldUnitVec {
    WorldUnitVec(Vec3::<BodyFrame, Unitless>::new([-1.0, 0.0, 0.0]).rotate_to_world(quat))
}

/// Project body-frame acceleration onto VESC's rolling forward tangent axis (`forward_b = [-1, 0, 0]`).
#[inline]
#[must_use]
pub(crate) const fn forward_tangent_accel(accel: BodyAccelMps2) -> Acceleration {
    Acceleration::from_meters_per_second_squared(-accel.as_array()[0])
}

#[cfg(test)]
mod tests {
    use super::*;
    use vescpkg_rs::prelude::{ImuQuaternionW, ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ};

    fn pitch_quat(pitch_rad: f32) -> ImuQuaternion {
        let half = 0.5 * pitch_rad;
        ImuQuaternion::from_components(
            ImuQuaternionW::new(half.cos()),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(half.sin()),
            ImuQuaternionZ::new(0.0),
        )
    }

    #[test]
    fn yaw_centripetal_uses_only_world_vertical_yaw_rate() {
        let q = pitch_quat(15.0_f32.to_radians());
        let v_w = forward_tangent_world(q).scale_speed(BoardSpeed::from_meters_per_second(6.0));
        let omega_w = WorldGyroRadS::new([0.2, 2.5, 0.5]);
        let a_cent = v_w.yaw_centripetal_accel(omega_w);
        assert_eq!(a_cent.z(), Acceleration::ZERO);
        assert!(a_cent.as_array()[1].abs() > 2.0);
    }

    #[test]
    fn ride_current_and_forward_tangent_enforce_board_conventions() {
        let ride = RideCurrent::from_amps(12.5);
        assert_eq!(
            ride.into_motor_current(FloatOutBoyDarkRideState::Upright),
            MotorCurrent::new(Current::from_amps(12.5))
        );
        assert_eq!(
            ride.into_motor_current(FloatOutBoyDarkRideState::Active),
            MotorCurrent::new(Current::from_amps(-12.5))
        );
        assert_eq!(
            RideCurrent::from_motor_current(
                FloatOutBoyDarkRideState::Active,
                MotorCurrent::new(Current::from_amps(-12.5)),
            ),
            ride
        );

        let accel = BodyAccelMps2::new([-2.5, 0.1, 9.81]);
        assert_f32_eq!(
            forward_tangent_accel(accel).as_meters_per_second_squared(),
            2.5
        );
    }
}
