//! Zero-cost reference-frame and 3D vector types for IMU and vehicle kinematics.

use core::fmt;
use core::marker::PhantomData;

use crate::types::{
    ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ, ImuAngularRate,
};
#[cfg(feature = "math")]
use crate::types::{ImuOrientation, ImuQuaternion};
use crate::units::{Acceleration, AccelerationG, AngularVelocity, STANDARD_GRAVITY_MPS2};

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
    pub const fn is_finite(self) -> bool {
        let [ax, ay, az] = self.0;
        ax.is_finite() && ay.is_finite() && az.is_finite()
    }

    /// Squared Euclidean norm (`x^2 + y^2 + z^2`).
    #[must_use]
    pub const fn norm_sq(self) -> f32 {
        let [ax, ay, az] = self.0;
        ax * ax + ay * ay + az * az
    }

    /// Component-wise addition within the same frame and unit.
    #[must_use]
    pub const fn add(self, rhs: Self) -> Self {
        let [ax, ay, az] = self.0;
        let [bx, by, bz] = rhs.0;
        Self::new([ax + bx, ay + by, az + bz])
    }

    /// Component-wise subtraction within the same frame and unit.
    #[must_use]
    pub const fn sub(self, rhs: Self) -> Self {
        let [ax, ay, az] = self.0;
        let [bx, by, bz] = rhs.0;
        Self::new([ax - bx, ay - by, az - bz])
    }
}

#[cfg(feature = "math")]
impl<U> Vec3<BodyFrame, U> {
    /// Rotate from IMU body frame into world frame (`+z` up) using `quat`.
    #[inline]
    #[must_use]
    pub fn rotate_to_world(self, quat: ImuQuaternion) -> Vec3<WorldFrame, U> {
        Vec3::new(rotate_vec_by_quat(quat, self.0))
    }

    /// Rotate from IMU body frame into world frame (`+z` up), returning `None`
    /// if `quat` is zero, non-finite, or degenerate.
    #[inline]
    #[must_use]
    pub fn try_rotate_to_world(self, quat: ImuQuaternion) -> Option<Vec3<WorldFrame, U>> {
        try_rotate_vec_by_quat(quat, self.0).map(Vec3::new)
    }
}

#[cfg(feature = "math")]
impl<U> Vec3<WorldFrame, U> {
    /// Rotate from world frame into IMU body frame (`R_bw^T = R(q*)`).
    #[inline]
    #[must_use]
    pub fn rotate_to_body(self, quat: ImuQuaternion) -> Vec3<BodyFrame, U> {
        Vec3::new(rotate_vec_by_quat_conj(quat, self.0))
    }

    /// Rotate from world frame into IMU body frame (`R_bw^T = R(q*)`),
    /// returning `None` if `quat` is zero, non-finite, or degenerate.
    #[inline]
    #[must_use]
    pub fn try_rotate_to_body(self, quat: ImuQuaternion) -> Option<Vec3<BodyFrame, U>> {
        try_rotate_vec_by_quat_conj(quat, self.0).map(Vec3::new)
    }
}

impl Vec3<WorldFrame, Unitless> {
    /// Project `[x, y, z]` onto the horizontal world plane and normalize when `hypot(x, y) >= min_norm`.
    #[cfg(feature = "math")]
    #[inline]
    #[must_use]
    pub fn horizontal_projected(self, min_norm: f32) -> Option<Self> {
        let [ex, ey, _] = self.0;
        let h_norm = crate::sqrt(ex * ex + ey * ey);
        if !min_norm.is_finite()
            || min_norm < 0.0
            || !h_norm.is_finite()
            || h_norm <= 0.0
            || h_norm < min_norm
        {
            return None;
        }
        Some(Self::new([ex / h_norm, ey / h_norm, 0.0]))
    }

    /// Project a world-frame acceleration `[ax, ay, az]` onto this world direction vector.
    #[inline]
    #[must_use]
    pub const fn dot_accel(self, accel: WorldAccelMps2) -> Acceleration {
        let [ux, uy, uz] = self.0;
        let [ax, ay, az] = accel.0;
        Acceleration::from_meters_per_second_squared(ux * ax + uy * ay + uz * az)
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
        let [ax, ay, az] = self.0;
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(ax)),
            ImuAccelerationY::new(AccelerationG::from_g(ay)),
            ImuAccelerationZ::new(AccelerationG::from_g(az)),
        )
    }

    /// Convert body-frame specific force from `g` to `m/s^2`.
    #[must_use]
    pub const fn to_mps2(self) -> BodyAccelMps2 {
        let [ax, ay, az] = self.0;
        BodyAccelMps2::new([
            ax * STANDARD_GRAVITY_MPS2,
            ay * STANDARD_GRAVITY_MPS2,
            az * STANDARD_GRAVITY_MPS2,
        ])
    }

    /// Compute the Euclidean magnitude `||f_b||` in `g`, returning `None` if non-finite.
    #[cfg(feature = "math")]
    #[must_use]
    pub fn norm_g(self) -> Option<AccelerationG> {
        if !self.is_finite() {
            return None;
        }
        let norm_sq = self.norm_sq();
        if !norm_sq.is_finite() {
            return None;
        }
        let norm = crate::sqrt(norm_sq);
        norm.is_finite().then_some(AccelerationG::from_g(norm))
    }
}

impl BodyAccelMps2 {
    /// Convert body-frame acceleration from `m/s^2` to `g` scaled by `scale`.
    #[must_use]
    pub const fn scaled_to_g(self, scale: f32) -> BodyAccelG {
        let [ax, ay, az] = self.0;
        let inv_g = scale / STANDARD_GRAVITY_MPS2;
        BodyAccelG::new([ax * inv_g, ay * inv_g, az * inv_g])
    }
}

impl WorldAccelMps2 {
    /// Static world specific force supporting gravity (`[0, 0, +g]`).
    pub const GRAVITY: Self = Self::new([0.0, 0.0, STANDARD_GRAVITY_MPS2]);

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

/// World-vertical (`+z`) yaw angular rate in `rad/s`.
///
/// Distinct from body-frame `ImuAngularRate::yaw()` so pitched or rolled IMU body yaw
/// cannot silently enter world-frame carve or straight-line gates.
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

const _: () = assert!(core::mem::size_of::<BodyAccelG>() == core::mem::size_of::<[f32; 3]>());
const _: () = assert!(core::mem::size_of::<WorldAccelMps2>() == core::mem::size_of::<[f32; 3]>());
const _: () = assert!(core::mem::size_of::<WorldYawRate>() == core::mem::size_of::<f32>());

/// Shared Cortex-M4F quaternion rotation kernel (`v' = R(q_unit) * v`).
#[cfg(feature = "math")]
#[cfg_attr(target_arch = "arm", inline(never))]
#[must_use]
pub(crate) fn rotate_vec_by_unit_quat(unit_wxyz: [f32; 4], v: [f32; 3]) -> [f32; 3] {
    let [qw, qx, qy, qz] = unit_wxyz;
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

#[cfg(feature = "math")]
#[inline]
#[must_use]
fn try_rotate_vec_by_quat(quat: ImuQuaternion, v: [f32; 3]) -> Option<[f32; 3]> {
    let unit = quat.normalized_wxyz()?;
    Some(rotate_vec_by_unit_quat(unit, v))
}

#[cfg(feature = "math")]
#[inline]
#[must_use]
fn try_rotate_vec_by_quat_conj(quat: ImuQuaternion, v: [f32; 3]) -> Option<[f32; 3]> {
    try_rotate_vec_by_quat(quat.conjugate(), v)
}

#[cfg(feature = "math")]
#[inline]
#[must_use]
fn rotate_vec_by_quat(quat: ImuQuaternion, v: [f32; 3]) -> [f32; 3] {
    try_rotate_vec_by_quat(quat, v).unwrap_or(v)
}

#[cfg(feature = "math")]
#[inline]
#[must_use]
fn rotate_vec_by_quat_conj(quat: ImuQuaternion, v: [f32; 3]) -> [f32; 3] {
    try_rotate_vec_by_quat_conj(quat, v).unwrap_or(v)
}

/// Rotate body-frame gyro rates into world frame and extract vertical yaw rate (`+z` up).
///
/// Returns `None` when the quaternion is degenerate/non-finite or any gyro axis is non-finite.
#[cfg(feature = "math")]
#[inline]
#[must_use]
pub fn world_yaw_rate(quat: ImuQuaternion, gyro: BodyGyroRadS) -> Option<WorldYawRate> {
    if !gyro.is_finite() {
        return None;
    }
    let unit = quat.normalized_wxyz()?;
    let world = WorldGyroRadS::new(rotate_vec_by_unit_quat(unit, gyro.as_array()));
    let yaw = world.yaw_rate();
    yaw.is_finite().then_some(yaw)
}

/// Compute `||f_b||` (`g`) and world vertical specific force `f_z_world` (`m/s^2`).
#[cfg(feature = "math")]
#[inline]
#[must_use]
pub fn accel_norm_and_fz_world(
    accel: BodyAccelG,
    orientation: ImuOrientation,
) -> Option<(AccelerationG, Acceleration)> {
    let norm_g = accel.norm_g()?;
    let unit = orientation.quaternion().normalized_wxyz()?;
    let world = WorldAccelMps2::new(rotate_vec_by_unit_quat(unit, accel.to_mps2().as_array()));
    let f_z_world = world.z();
    f_z_world.is_finite().then_some((norm_g, f_z_world))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(feature = "math")]
    use crate::types::{ImuQuaternionW, ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ};

    #[test]
    fn vec3_arithmetic_and_world_yaw_rate_type_work_without_math() {
        let a = BodyAccelG::new([1.0, 2.0, -0.5]);
        let b = BodyAccelG::new([0.5, -1.0, 1.5]);
        assert_eq!(a.add(b), BodyAccelG::new([1.5, 1.0, 1.0]));
        assert_eq!(a.sub(b), BodyAccelG::new([0.5, 3.0, -2.0]));
        assert_eq!(a.norm_sq(), 5.25);
        assert!(a.is_finite());
        assert!(!BodyAccelG::new([0.0, f32::NAN, 0.0]).is_finite());

        let yaw = WorldYawRate::from_radians_per_second(-1.25);
        assert_eq!(yaw.abs(), 1.25);
        assert!(yaw.is_finite());
        assert!((yaw.as_angular_velocity().as_radians_per_second() + 1.25).abs() < 1.0e-6);
    }

    #[cfg(feature = "math")]
    fn pitch_quat(pitch_rad: f32) -> ImuQuaternion {
        let half = 0.5 * pitch_rad;
        ImuQuaternion::from_components(
            ImuQuaternionW::new(half.cos()),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(half.sin()),
            ImuQuaternionZ::new(0.0),
        )
    }

    #[cfg(feature = "math")]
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

        let zero_q = ImuQuaternion::from_components(
            ImuQuaternionW::new(0.0),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(0.0),
            ImuQuaternionZ::new(0.0),
        );
        assert!(accel_g.try_rotate_to_world(zero_q).is_none());
        assert!(world_mps2.try_rotate_to_body(zero_q).is_none());
        assert!(accel_g.try_rotate_to_world(q).is_some());
    }

    #[cfg(feature = "math")]
    #[test]
    fn world_yaw_rate_and_accel_norm_and_fz_world_reject_invalid_and_compute_expected() {
        let pitched = pitch_quat(30.0_f32.to_radians());
        let body_gyro = BodyGyroRadS::new([1.0, 0.0, 0.0]);
        let world_yaw = world_yaw_rate(pitched, body_gyro).expect("unit quaternion");
        assert!(
            (world_yaw.as_radians_per_second() + 0.5).abs() < 1.0e-5,
            "pitched roll rate projects into world yaw: {world_yaw:?}"
        );
        let zero_q = ImuQuaternion::from_components(
            ImuQuaternionW::new(0.0),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(0.0),
            ImuQuaternionZ::new(0.0),
        );
        assert!(world_yaw_rate(zero_q, body_gyro).is_none());
        assert!(world_yaw_rate(pitched, BodyGyroRadS::new([f32::NAN, 0.0, 0.0])).is_none());

        let (norm_g, f_z_world) =
            accel_norm_and_fz_world(BodyAccelG::new([0.0, 0.0, 2.0]), ImuOrientation::identity())
                .expect("valid sample");
        assert!((norm_g.as_g() - 2.0).abs() < 1.0e-5);
        assert!(
            (f_z_world.as_meters_per_second_squared() - 2.0 * STANDARD_GRAVITY_MPS2).abs() < 1.0e-4
        );

        let proj = Vec3::<WorldFrame, Unitless>::new([3.0, 4.0, 9.0])
            .horizontal_projected(0.25)
            .expect("non-vertical unit projection");
        for (a, b) in proj.as_array().into_iter().zip([0.6, 0.8, 0.0]) {
            assert!((a - b).abs() < 1.0e-5, "a={a} b={b}");
        }
        assert!(
            Vec3::<WorldFrame, Unitless>::new([0.0, 0.1, 1.0])
                .horizontal_projected(0.25)
                .is_none()
        );
        assert!(
            Vec3::<WorldFrame, Unitless>::new([0.0, 0.0, 1.0])
                .horizontal_projected(0.0)
                .is_none()
        );
        assert!(
            Vec3::<WorldFrame, Unitless>::new([1.0, 0.0, 0.0])
                .horizontal_projected(f32::NAN)
                .is_none()
        );
        assert!(
            Vec3::<WorldFrame, Unitless>::new([1.0, 0.0, 0.0])
                .horizontal_projected(-0.1)
                .is_none()
        );
        let projected_accel = proj.dot_accel(WorldAccelMps2::new([10.0, -5.0, 4.0]));
        assert!((projected_accel.as_meters_per_second_squared() - 2.0).abs() < 1.0e-5);
    }
}
