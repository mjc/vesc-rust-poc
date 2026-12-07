//! Zero-cost reference-frame and semantic-boundary types for Trail Feel kinematics.
//!
//! Generic physical units (`Speed`, `Acceleration`, `AccelerationG`, `Angle`,
//! `AngularVelocity`, `Distance`, `Current`, `VescSeconds`, `PropulsionGain`) live in
//! `vescpkg-rs-units`. This module adds only what `vescpkg-rs-units` intentionally
//! omits:
//! - Phantom-typed 3D frame/unit vectors (`Vec3<BodyFrame | WorldFrame, Unit>`) backed
//!   by a single shared Cortex-M4F quaternion rotation kernel.
//! - Semantic wrappers where two same-unit quantities must never be mixed:
//!   - [`BoardSpeed`] (gyro-compensated board speed) vs `vescpkg_rs::VehicleSpeed` (raw wheel speed).
//!   - [`WorldYawRate`] (world `+z` yaw rate) vs body-frame `ImuAngularRate::yaw`.
//!   - [`RideCurrent`] (pre-darkride directional ride current) vs `vescpkg_rs::MotorCurrent`.

use core::fmt;
use core::marker::PhantomData;

use crate::protocol::FloatOutBoyDarkRideState;
use vescpkg_rs::prelude::{
    Acceleration, AccelerationG, AngularVelocity, Current, Distance, ImuAcceleration,
    ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ, ImuAngularRate, ImuOrientation,
    ImuQuaternion, ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ, MotorCurrent,
    STANDARD_GRAVITY_MPS2, Speed, VescSeconds,
};

/// Standard gravity in `m/s^2`, re-exported from `vescpkg-rs-units`.
pub const GRAVITY_M_S2: f32 = STANDARD_GRAVITY_MPS2;

/// Marker type for vectors expressed in the IMU body coordinate frame.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct BodyFrame;

/// Marker type for vectors expressed in the world coordinate frame (`+z` up).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct WorldFrame;

/// Phantom unit marker for dimensionless direction vectors.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Unitless;

/// Phantom unit marker for 3D angular-rate vectors stored directly in `rad/s`.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct RadPerSec;

/// Zero-cost `#[repr(transparent)]` 3D vector tagged with its reference `Frame` and `Unit`.
#[repr(transparent)]
pub struct Vec3<Frame, Unit>([f32; 3], PhantomData<(Frame, Unit)>);

impl<F, U> Clone for Vec3<F, U> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<F, U> Copy for Vec3<F, U> {}

impl<F, U> Default for Vec3<F, U> {
    fn default() -> Self {
        Self::ZERO
    }
}

impl<F, U> PartialEq for Vec3<F, U> {
    fn eq(&self, other: &Self) -> bool {
        self.0 == other.0
    }
}

impl<F, U> fmt::Debug for Vec3<F, U> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Vec3").field(&self.0).finish()
    }
}

impl<F, U> Vec3<F, U> {
    /// Zero vector (`[0.0, 0.0, 0.0]`).
    pub const ZERO: Self = Self([0.0; 3], PhantomData);

    /// Construct a frame- and unit-tagged 3D vector from `[x, y, z]`.
    #[must_use]
    pub const fn new(axes: [f32; 3]) -> Self {
        Self(axes, PhantomData)
    }

    /// Return the raw `[x, y, z]` components.
    #[must_use]
    pub const fn as_array(self) -> [f32; 3] {
        self.0
    }

    /// True when all three components are finite.
    #[must_use]
    pub fn is_finite(self) -> bool {
        crate::trail::all_finite(&self.0)
    }

    /// Squared Euclidean norm (`x^2 + y^2 + z^2`).
    #[must_use]
    pub const fn norm_sq(self) -> f32 {
        self.0[0] * self.0[0] + self.0[1] * self.0[1] + self.0[2] * self.0[2]
    }

    /// Component-wise addition within the same frame and unit.
    #[must_use]
    pub const fn add(self, rhs: Self) -> Self {
        Self::new([
            self.0[0] + rhs.0[0],
            self.0[1] + rhs.0[1],
            self.0[2] + rhs.0[2],
        ])
    }

    /// Component-wise subtraction within the same frame and unit.
    #[must_use]
    pub const fn sub(self, rhs: Self) -> Self {
        Self::new([
            self.0[0] - rhs.0[0],
            self.0[1] - rhs.0[1],
            self.0[2] - rhs.0[2],
        ])
    }
}

impl<U> Vec3<BodyFrame, U> {
    /// Rotate from IMU body frame into world frame (`+z` up) using `quat`.
    #[inline]
    #[must_use]
    pub fn rotate_to_world(self, quat: ImuQuaternion) -> Vec3<WorldFrame, U> {
        Vec3::new(rotate_vec_by_quat(quat, self.0))
    }
}

impl<U> Vec3<WorldFrame, U> {
    /// Rotate from world frame into IMU body frame (`R_bw^T = R(q*)`).
    #[inline]
    #[must_use]
    pub fn rotate_to_body(self, quat: ImuQuaternion) -> Vec3<BodyFrame, U> {
        Vec3::new(rotate_vec_by_quat_conj(quat, self.0))
    }
}

/// 3D IMU body-frame specific force vector `[ax, ay, az]` in `g`.
pub type BodyAccelG = Vec3<BodyFrame, AccelerationG>;
/// 3D IMU body-frame acceleration vector `[ax, ay, az]` in `m/s^2`.
pub type BodyAccelMps2 = Vec3<BodyFrame, Acceleration>;
/// 3D world-frame acceleration / specific force vector `[ax, ay, az]` in `m/s^2` (`+z` up).
pub type WorldAccelMps2 = Vec3<WorldFrame, Acceleration>;
/// 3D IMU body-frame angular velocity `[roll_x, pitch_y, yaw_z]` in `rad/s`.
pub type BodyGyroRadS = Vec3<BodyFrame, RadPerSec>;
/// 3D world-frame angular velocity `[wx, wy, wz]` in `rad/s` (`+z` vertical yaw).
pub type WorldGyroRadS = Vec3<WorldFrame, RadPerSec>;
/// 3D body-frame lever arm from wheel axle center to IMU sensor in meters.
pub type BodyLeverArmM = Vec3<BodyFrame, Distance>;
/// Unit direction vector in world coordinates (`+z` up).
pub type WorldUnitVec = Vec3<WorldFrame, Unitless>;
/// 3D world-frame linear velocity vector `[vx, vy, vz]` in `m/s`.
pub type WorldVelocityMps = Vec3<WorldFrame, Speed>;

impl BodyAccelG {
    /// Extract body-frame specific force in `g` from a firmware [`ImuAcceleration`].
    #[must_use]
    pub fn from_imu(accel: ImuAcceleration) -> Self {
        Self::new(accel.map_axes(|x, y, z| {
            [
                x.acceleration().as_g(),
                y.acceleration().as_g(),
                z.acceleration().as_g(),
            ]
        }))
    }

    /// Convert back into a firmware [`ImuAcceleration`].
    #[must_use]
    pub fn to_imu(self) -> ImuAcceleration {
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(self.0[0])),
            ImuAccelerationY::new(AccelerationG::from_g(self.0[1])),
            ImuAccelerationZ::new(AccelerationG::from_g(self.0[2])),
        )
    }

    /// Convert body-frame specific force from `g` to `m/s^2`.
    #[must_use]
    pub const fn to_mps2(self) -> BodyAccelMps2 {
        BodyAccelMps2::new([
            self.0[0] * GRAVITY_M_S2,
            self.0[1] * GRAVITY_M_S2,
            self.0[2] * GRAVITY_M_S2,
        ])
    }

    /// Compute the Euclidean magnitude `||f_b||` in `g`, returning `None` if non-finite.
    #[must_use]
    pub fn norm_g(self) -> Option<AccelerationG> {
        if !self.is_finite() {
            return None;
        }
        let norm_sq = self.norm_sq();
        if !norm_sq.is_finite() {
            return None;
        }
        let norm = vescpkg_rs::sqrt(norm_sq);
        norm.is_finite().then_some(AccelerationG::from_g(norm))
    }
}

impl BodyAccelMps2 {
    /// Convert body-frame acceleration from `m/s^2` to `g` scaled by `scale`.
    #[must_use]
    pub const fn scaled_to_g(self, scale: f32) -> BodyAccelG {
        let inv_g = scale / GRAVITY_M_S2;
        BodyAccelG::new([self.0[0] * inv_g, self.0[1] * inv_g, self.0[2] * inv_g])
    }

    /// Project onto VESC's rolling forward tangent axis (`forward_b = [-1, 0, 0]`).
    #[must_use]
    pub const fn forward_tangent(self) -> Acceleration {
        Acceleration::from_meters_per_second_squared(-self.0[0])
    }
}

impl WorldAccelMps2 {
    /// Static world specific force supporting gravity (`[0, 0, +g]`).
    pub const GRAVITY: Self = Self::new([0.0, 0.0, GRAVITY_M_S2]);

    /// Return the world-vertical `+z` specific force component (`m/s^2`).
    #[must_use]
    pub const fn z(self) -> Acceleration {
        Acceleration::from_meters_per_second_squared(self.0[2])
    }
}

impl BodyGyroRadS {
    /// Extract body-frame angular rates in `rad/s` from a firmware [`ImuAngularRate`].
    #[must_use]
    pub fn from_imu(rate: ImuAngularRate) -> Self {
        Self::new([
            rate.roll().as_radians_per_second(),
            rate.pitch().as_radians_per_second(),
            rate.yaw().as_radians_per_second(),
        ])
    }
}

impl WorldGyroRadS {
    /// World-vertical yaw rate `omega_z` (`+z` up).
    #[must_use]
    pub const fn yaw_rate(self) -> WorldYawRate {
        WorldYawRate::from_radians_per_second(self.0[2])
    }
}

impl BodyLeverArmM {
    /// True when the lever arm is non-zero in any axis.
    #[must_use]
    pub fn is_nonzero(self) -> bool {
        self.norm_sq() > 0.0
    }

    /// Centripetal lever-arm acceleration `omega_b x (omega_b x rho_b)` in `m/s^2`.
    #[must_use]
    pub const fn centripetal_accel(self, omega: BodyGyroRadS) -> BodyAccelMps2 {
        let omega_cross_rho = cross3(omega.0, self.0);
        BodyAccelMps2::new(cross3(omega.0, omega_cross_rho))
    }

    /// Tangential lever-arm acceleration `(delta_omega / dt) x rho_b`.
    #[must_use]
    pub const fn tangential_accel(
        self,
        delta_omega: BodyGyroRadS,
        dt: VescSeconds,
    ) -> BodyAccelMps2 {
        let inv_dt = 1.0 / dt.as_seconds();
        let alpha = [
            delta_omega.0[0] * inv_dt,
            delta_omega.0[1] * inv_dt,
            delta_omega.0[2] * inv_dt,
        ];
        BodyAccelMps2::new(cross3(alpha, self.0))
    }
}

impl WorldUnitVec {
    /// Scale this unit tangent direction by a signed [`BoardSpeed`] to obtain world velocity.
    #[must_use]
    pub const fn scale_speed(self, speed: BoardSpeed) -> WorldVelocityMps {
        let v = speed.as_meters_per_second();
        WorldVelocityMps::new([self.0[0] * v, self.0[1] * v, self.0[2] * v])
    }

    /// Scale this unit tangent direction by a signed [`Acceleration`] to obtain world acceleration.
    #[must_use]
    pub const fn scale_accel(self, accel: Acceleration) -> WorldAccelMps2 {
        let a = accel.as_meters_per_second_squared();
        WorldAccelMps2::new([self.0[0] * a, self.0[1] * a, self.0[2] * a])
    }

    /// Project a world-frame acceleration onto this world unit direction.
    #[must_use]
    pub const fn dot_accel(self, accel: WorldAccelMps2) -> Acceleration {
        Acceleration::from_meters_per_second_squared(
            self.0[0] * accel.0[0] + self.0[1] * accel.0[1] + self.0[2] * accel.0[2],
        )
    }
}

impl WorldVelocityMps {
    /// Horizontal turning centripetal acceleration `[0, 0, omega_z_world] x v_w` in `m/s^2`.
    ///
    /// Uses only world vertical yaw rate `omega_z` so board balance pitch rate never
    /// injects fictitious vertical acceleration.
    #[must_use]
    pub const fn yaw_centripetal_accel(self, omega_world: WorldGyroRadS) -> WorldAccelMps2 {
        let wz = omega_world.0[2];
        WorldAccelMps2::new([-wz * self.0[1], wz * self.0[0], 0.0])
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

/// World-vertical (`+z`) yaw angular rate in `rad/s`.
///
/// Distinct from body-frame `ImuAngularRate::yaw()` so pitched or rolled IMU body yaw
/// cannot silently enter world-frame carve or straight-line RLS gates.
#[repr(transparent)]
#[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
pub struct WorldYawRate(f32);

impl WorldYawRate {
    /// Zero world yaw rate (`0.0 rad/s`).
    pub const ZERO: Self = Self(0.0);

    /// Construct from a world-vertical yaw rate in `rad/s`.
    #[must_use]
    pub const fn from_radians_per_second(rad_s: f32) -> Self {
        Self(rad_s)
    }

    /// Return the signed world-vertical yaw rate in `rad/s`.
    #[must_use]
    pub const fn as_radians_per_second(self) -> f32 {
        self.0
    }

    /// Convert to a generic [`AngularVelocity`].
    #[must_use]
    pub fn as_angular_velocity(self) -> AngularVelocity {
        AngularVelocity::from_radians_per_second(self.0)
    }

    /// Return the non-negative magnitude in `rad/s`.
    #[must_use]
    pub const fn abs(self) -> f32 {
        self.0.abs()
    }

    /// True when the underlying yaw rate is finite.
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

const _: () = assert!(core::mem::size_of::<BodyAccelG>() == core::mem::size_of::<[f32; 3]>());
const _: () = assert!(core::mem::size_of::<WorldAccelMps2>() == core::mem::size_of::<[f32; 3]>());
const _: () = assert!(core::mem::size_of::<BoardSpeed>() == core::mem::size_of::<f32>());
const _: () = assert!(core::mem::size_of::<WorldYawRate>() == core::mem::size_of::<f32>());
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

/// Normalize an [`ImuQuaternion`] to unit `[w, x, y, z]`, returning `None` if degenerate/non-finite.
#[inline]
#[must_use]
pub(crate) fn normalize_quaternion(quat: ImuQuaternion) -> Option<[f32; 4]> {
    let qw = quat.w().as_f32();
    let qx = quat.x().as_f32();
    let qy = quat.y().as_f32();
    let qz = quat.z().as_f32();
    if !qw.is_finite() || !qx.is_finite() || !qy.is_finite() || !qz.is_finite() {
        return None;
    }
    let norm_sq = qw * qw + qx * qx + qy * qy + qz * qz;
    if !norm_sq.is_finite() || norm_sq <= 1.0e-12 {
        return None;
    }
    let inv_norm = 1.0 / vescpkg_rs::sqrt(norm_sq);
    if !inv_norm.is_finite() {
        return None;
    }
    Some([qw * inv_norm, qx * inv_norm, qy * inv_norm, qz * inv_norm])
}

#[cfg_attr(target_arch = "arm", inline(never))]
#[must_use]
fn rotate_vec_by_quat(quat: ImuQuaternion, v: [f32; 3]) -> [f32; 3] {
    let Some([qw, qx, qy, qz]) = normalize_quaternion(quat) else {
        return v;
    };
    let [vx, vy, vz] = v;
    let r00 = 1.0 - 2.0 * (qy * qy + qz * qz);
    let r01 = 2.0 * (qx * qy - qw * qz);
    let r02 = 2.0 * (qx * qz + qw * qy);
    let r10 = 2.0 * (qx * qy + qw * qz);
    let r11 = 1.0 - 2.0 * (qx * qx + qz * qz);
    let r12 = 2.0 * (qy * qz - qw * qx);
    let r20 = 2.0 * (qx * qz - qw * qy);
    let r21 = 2.0 * (qy * qz + qw * qx);
    let r22 = 1.0 - 2.0 * (qx * qx + qy * qy);
    [
        r00 * vx + r01 * vy + r02 * vz,
        r10 * vx + r11 * vy + r12 * vz,
        r20 * vx + r21 * vy + r22 * vz,
    ]
}

#[inline]
#[must_use]
fn rotate_vec_by_quat_conj(quat: ImuQuaternion, v: [f32; 3]) -> [f32; 3] {
    let conj = ImuQuaternion::from_components(
        quat.w(),
        ImuQuaternionX::new(-quat.x().as_f32()),
        ImuQuaternionY::new(-quat.y().as_f32()),
        ImuQuaternionZ::new(-quat.z().as_f32()),
    );
    rotate_vec_by_quat(conj, v)
}

/// Forward rolling unit tangent in world coordinates (`forward_b = [-1, 0, 0]`).
#[inline]
#[must_use]
pub(crate) fn forward_tangent_world(quat: ImuQuaternion) -> WorldUnitVec {
    WorldUnitVec::new(rotate_vec_by_quat(quat, [-1.0, 0.0, 0.0]))
}

/// Compute Euler roll in radians (`atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))`).
#[must_use]
pub(crate) fn quat_roll_radians(quat: ImuQuaternion) -> f32 {
    let Some([qw, qx, qy, qz]) = normalize_quaternion(quat) else {
        return 0.0;
    };
    vescpkg_rs::atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
}

/// Rotate body-frame gyro rates into world frame and extract vertical yaw rate (`+z` up).
///
/// Returns `None` when the quaternion is degenerate/non-finite or any gyro axis is non-finite.
#[inline]
#[must_use]
pub fn world_yaw_rate(quat: ImuQuaternion, gyro: BodyGyroRadS) -> Option<WorldYawRate> {
    if !gyro.is_finite() {
        return None;
    }
    let _ = normalize_quaternion(quat)?;
    let yaw = gyro.rotate_to_world(quat).yaw_rate();
    yaw.is_finite().then_some(yaw)
}

/// Compute `||f_b||` (`g`) and world vertical specific force `f_z_world` (`m/s^2`).
#[inline]
#[must_use]
pub fn accel_norm_and_fz_world(
    accel: BodyAccelG,
    orientation: ImuOrientation,
) -> Option<(AccelerationG, Acceleration)> {
    let norm_g = accel.norm_g()?;
    let quat = orientation.quaternion();
    let _ = normalize_quaternion(quat)?;
    let f_z_world = accel.to_mps2().rotate_to_world(quat).z();
    f_z_world.is_finite().then_some((norm_g, f_z_world))
}

#[cfg(test)]
mod tests {
    use super::*;
    use vescpkg_rs::prelude::ImuQuaternionW;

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
    fn body_and_world_rotations_round_trip_and_preserve_units() {
        let q = pitch_quat(20.0_f32.to_radians());
        let accel_g = BodyAccelG::new([-0.3, 0.1, 0.95]);
        let world_mps2 = accel_g.to_mps2().rotate_to_world(q);
        let round_trip_g = world_mps2.rotate_to_body(q).scaled_to_g(1.0);
        for (a, b) in accel_g.as_array().into_iter().zip(round_trip_g.as_array()) {
            assert!((a - b).abs() < 1.0e-5, "a={a} b={b}");
        }

        let omega_b = BodyGyroRadS::new([0.3, -1.2, 0.8]);
        let omega_rt = omega_b.rotate_to_world(q).rotate_to_body(q);
        for (a, b) in omega_b.as_array().into_iter().zip(omega_rt.as_array()) {
            assert!((a - b).abs() < 1.0e-5, "a={a} b={b}");
        }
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
    fn ride_current_and_world_yaw_rate_enforce_frame_conversions() {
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

        let pitched = pitch_quat(30.0_f32.to_radians());
        let body_gyro = BodyGyroRadS::new([1.0, 0.0, 0.0]);
        let world_yaw = world_yaw_rate(pitched, body_gyro).expect("unit quaternion");
        assert!(
            (world_yaw.as_radians_per_second() + 0.5).abs() < 1.0e-5,
            "pitched roll rate projects into world yaw: {world_yaw:?}"
        );
    }
}
