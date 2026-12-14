//! Pure math, frame-lever, and shared landing/AHRS primitives for Trail Feel & replay.

pub use vescpkg_rs::prelude::STANDARD_GRAVITY_MPS2;
use vescpkg_rs::prelude::{Acceleration, AccelerationG, Angle, Distance, Speed, VescSeconds};
pub use vescpkg_rs::{BodyAccelG, BodyFrame, Unitless, WorldAccelMps2, WorldFrame};
use vescpkg_rs::{BodyAccelMps2, BodyGyroRadS, ImuOrientation, ImuQuaternion, Vec3};

/// Standard gravity in `m/s^2`, re-exported from `vescpkg-rs-units`.
pub const GRAVITY_M_S2: f32 = STANDARD_GRAVITY_MPS2;

/// Compute exact discrete exponential smoothing alpha `1 - exp(-dt / tau)`.
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn lpf_alpha(dt_s: f32, tau_s: f32) -> f32 {
    1.0 - vescpkg_rs::exp(-dt_s / tau_s)
}

/// Advance one first-order low-pass filter step in place and return the updated value.
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn lpf_step(state: &mut f32, target: f32, dt_s: f32, tau_s: f32) -> f32 {
    let alpha = lpf_alpha(dt_s, tau_s);
    *state += alpha * (target - *state);
    *state
}

/// Return true when every element in `values` is finite.
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn all_finite(values: &[f32]) -> bool {
    values.iter().all(|value| value.is_finite())
}

/// Smooth Hermite step clamped to `[0.0, 1.0]`.
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn smoothstep_unit(t: f32) -> f32 {
    let u = t.clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

/// Normalized cubic smoothstep window mapped across `[low, high]`.
///
/// Fails closed to `0.0` if any input is non-finite or `high <= low`.
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn smoothstep_window(x: f32, low: f32, high: f32) -> f32 {
    if !all_finite(&[x, low, high]) || high <= low {
        return 0.0;
    }
    smoothstep_unit((x - low) / (high - low))
}

#[inline]
#[must_use]
pub(crate) const fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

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

/// Attitude orientation produced by a kinematics-aided AHRS filter (active or shadow).
///
/// Separating this from raw [`ImuOrientation`] ensures downstream slip detection and
/// auto-calibration cannot silently consume unaided AHRS tilt washout.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KinematicsAidedOrientation(ImuOrientation);

impl KinematicsAidedOrientation {
    /// Wrap a verified kinematics-aided orientation.
    #[must_use]
    pub const fn new(orientation: ImuOrientation) -> Self {
        Self(orientation)
    }

    /// Wrap an orientation produced immediately after a verified kinematics-aided update.
    #[cfg(test)]
    #[expect(
        dead_code,
        reason = "Retained as the test-only constructor used by firmware Trail unit tests."
    )]
    #[must_use]
    pub(crate) const fn from_active_aided(orientation: ImuOrientation) -> Self {
        Self(orientation)
    }

    /// Return the underlying [`ImuOrientation`].
    #[must_use]
    pub const fn as_imu_orientation(self) -> ImuOrientation {
        self.0
    }
}

/// Attitude orientation source passed to `TrailImuExperiments::step` and
/// `TrailContactObserver::step`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ImuOrientationSource {
    /// Kinematics-aided orientation (active aided `balance_filter` or primed `TrailShadowAhrs`).
    Aided(KinematicsAidedOrientation),
    /// Unaided `balance_filter` orientation.
    Unaided(ImuOrientation),
}

impl ImuOrientationSource {
    /// Return the underlying [`ImuOrientation`].
    #[must_use]
    pub const fn as_imu_orientation(self) -> ImuOrientation {
        match self {
            Self::Aided(aided) => aided.as_imu_orientation(),
            Self::Unaided(raw) => raw,
        }
    }

    /// True when this orientation came from a kinematics-aided AHRS filter.
    #[must_use]
    pub const fn is_aided(self) -> bool {
        match self {
            Self::Aided(_) => true,
            Self::Unaided(_) => false,
        }
    }
}

/// Ordered interval extrema and consecutive free-fall dwell latched across 620 Hz IMU samples.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct LatchedLandingInterval {
    /// Minimum `||f_b||` observed anywhere in the interval (`g`).
    pub accel_norm_min: AccelerationG,
    /// Maximum `f_z_world` observed anywhere in the interval (`m/s^2`).
    pub f_z_world_max: Acceleration,
    /// Consecutive low-g sample duration (`< 0.35 g`) at the start of the interval (`s`).
    pub leading_low_g_s: f32,
    /// True when at least one sample in the interval had `||f_b|| >= 0.35 g`.
    pub had_non_low_g: bool,
    /// Consecutive low-g sample duration (`< 0.35 g`) at the end of the interval (`s`).
    pub trailing_low_g_s: f32,
    /// Longest contiguous low-g duration inside the interval (`s`).
    pub max_contiguous_low_g_s: f32,
    /// Maximum `f_z_world` observed after the leading low-g run ended (`m/s^2`).
    pub post_leading_f_z_max: Acceleration,
    /// Maximum `f_z_world` observed after an intra-interval free-fall reached `DEFAULT_AIR_DWELL_S` (`m/s^2`).
    pub post_self_arm_f_z_max: Acceleration,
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

/// Signed travel or drive polarity along the longitudinal board axis.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(i8)]
pub enum TravelDirection {
    /// Positive forward direction (`+1.0`).
    #[default]
    Forward = 1,
    /// Negative reverse direction (`-1.0`).
    Reverse = -1,
}

impl TravelDirection {
    /// Construct from `held_dir` (`>= 0.0` -> [`Self::Forward`], `< 0.0` -> [`Self::Reverse`]).
    #[must_use]
    pub const fn from_held_dir(held_dir: f32) -> Self {
        if held_dir >= 0.0 {
            Self::Forward
        } else {
            Self::Reverse
        }
    }

    /// Return the unit polarity scalar (`+1.0` or `-1.0`).
    #[must_use]
    pub const fn sign(self) -> f32 {
        match self {
            Self::Forward => 1.0,
            Self::Reverse => -1.0,
        }
    }

    /// Return the opposite travel direction.
    #[must_use]
    pub const fn flipped(self) -> Self {
        match self {
            Self::Forward => Self::Reverse,
            Self::Reverse => Self::Forward,
        }
    }

    /// Project a board-frame acceleration into this travel frame.
    #[must_use]
    pub const fn project_accel(self, accel: Acceleration) -> Acceleration {
        Acceleration::from_meters_per_second_squared(
            self.sign() * accel.as_meters_per_second_squared(),
        )
    }

    /// Scale a scalar angle degree value by this polarity into a board [`Angle`].
    #[must_use]
    pub const fn scale_angle(self, degrees: f32) -> Angle {
        Angle::from_degrees(self.sign() * degrees)
    }
}

/// Project the board's rolling forward axis (`[-1, 0, 0]`) into the horizontal world plane.
#[inline]
#[must_use]
pub fn project_forward_horizontal(
    quat: ImuQuaternion,
    min_norm: f32,
) -> Option<Vec3<WorldFrame, Unitless>> {
    Vec3::<BodyFrame, Unitless>::new([-1.0, 0.0, 0.0])
        .rotate_to_world(quat)
        .horizontal_projected(min_norm)
}
