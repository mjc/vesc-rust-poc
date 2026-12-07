//! 620 Hz IMU experiments and shared sensing primitives: free-fall/landing shock, model-free slip, and curvature proxy.
//!
//! [`TrailImuExperiments`] is strictly observational and never influences balance filtering,
//! setpoints, motor current targets, or fault limits. Shared helpers [`TrailImuFastLatch`]
//! and [`accel_norm_and_fz_world`] also feed [`crate::trail::TrailLandingDetector`], whose
//! touchdown multiplier adjusts active pitch-rate damping.

use crate::trail::experiments_ahrs::KinematicsAidedOrientation;
use vescpkg_rs::{ImuOrientation, ImuQuaternion, ImuReadSample};

/// Standard gravity in `m/s^2` matching SI kinematics throughout the trail suite.
pub const GRAVITY_M_S2: f32 = 9.806_65;

/// Minimum directional motor current magnitude (`A`) required to attribute `slip_imu` to drive wheelspin.
const SLIP_DRIVE_MIN_IQ_A: f32 = 2.0;
/// Minimum board speed magnitude (`m/s`) above which instantaneous speed sign gates motoring direction.
const SLIP_DRIVE_MIN_INSTANT_SPEED_M_S: f32 = 0.02;
/// Speed threshold (`m/s`) below which observer `held_dir` also gates against near-stop braking skids.
const SLIP_DRIVE_HELD_DIR_SPEED_M_S: f32 = 0.15;
const SLIP_DRIVE_MIN_HELD_DIR: f32 = 0.5;

/// Validated finite model-free longitudinal slip discrepancy (`a_tangent_filt - a_meas_board`, `m/s^2`).
///
/// Sign convention in VESC's rolling tangent frame (`+` forward):
/// - Negative during forward wheelspin (`a_meas_board > a_tangent_filt` while motoring forward).
/// - Positive during reverse wheelspin (`a_meas_board < a_tangent_filt` while motoring in reverse)
///   or forward root/mud wheel bogging (`a_meas_board < a_tangent_filt` while motoring forward).
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LongitudinalSlip(f32);

impl LongitudinalSlip {
    /// Zero slip discrepancy (`0.0 m/s^2`).
    pub const ZERO: Self = Self(0.0);

    /// Construct a validated finite longitudinal slip discrepancy in `m/s^2`.
    #[must_use]
    pub const fn try_new(mps2: f32) -> Option<Self> {
        if mps2.is_finite() {
            Some(Self(mps2))
        } else {
            None
        }
    }

    /// Return the signed slip discrepancy in `m/s^2`.
    #[must_use]
    pub const fn as_mps2(self) -> f32 {
        self.0
    }

    /// Return positive drive-direction wheelspin magnitude (`m/s^2`) when motoring in the
    /// direction of travel, or `None` when braking, coasting, or experiencing wheel bogging.
    ///
    /// Uses both instantaneous `v_board_m_s` (`>= 0.02 m/s`) and observer `held_dir` below
    /// `0.15 m/s` so near-stop braking skids cannot bypass the opposing-torque check.
    #[must_use]
    pub fn drive_wheelspin_mps2(
        self,
        v_board_m_s: f32,
        held_dir: f32,
        i_q_meas_a: f32,
    ) -> Option<f32> {
        if !v_board_m_s.is_finite()
            || !i_q_meas_a.is_finite()
            || i_q_meas_a.abs() < SLIP_DRIVE_MIN_IQ_A
        {
            return None;
        }
        if v_board_m_s.abs() >= SLIP_DRIVE_MIN_INSTANT_SPEED_M_S && v_board_m_s * i_q_meas_a < 0.0 {
            return None;
        }
        if v_board_m_s.abs() < SLIP_DRIVE_HELD_DIR_SPEED_M_S
            && held_dir.is_finite()
            && held_dir.abs() >= SLIP_DRIVE_MIN_HELD_DIR
            && held_dir * i_q_meas_a < 0.0
        {
            return None;
        }
        let spin = -(i_q_meas_a.signum() * self.0);
        if spin > 0.0 { Some(spin) } else { None }
    }
}

/// Attitude orientation source passed to [`TrailImuExperiments::step`].
///
/// Only [`Self::Aided`] authorizes emitting a validated [`LongitudinalSlip`] sample for
/// active traction control and auto-calibration, preventing unaided AHRS tilt washout from
/// silently feeding control or calibration loops.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ImuOrientationSource {
    /// Kinematics-aided orientation (active aided `balance_filter` or primed `TrailShadowAhrs`).
    Aided(KinematicsAidedOrientation),
    /// Unaided `balance_filter` orientation (usable for `accel_norm_g` / `f_z_world_mps2` and
    /// observational washout comparisons, never trusted for active `slip_imu` consumers).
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

/// Minimum board speed (`m/s`) required before [`TrailImuExperiments`] marks curvature valid.
const CURVATURE_MIN_SPEED_M_S: f32 = 1.5;
/// Maximum longitudinal acceleration magnitude (`m/s^2`) for quasi-steady curvature validity.
const CURVATURE_MAX_LON_ACCEL_M_S2: f32 = 1.0;

#[inline]
#[must_use]
pub(crate) fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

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

/// Rotate a body-frame vector into world coordinates (`+z` up) via normalized `quat`.
#[must_use]
pub(crate) fn rotate_body_to_world(quat: ImuQuaternion, v_b: [f32; 3]) -> [f32; 3] {
    let Some([qw, qx, qy, qz]) = normalize_quaternion(quat) else {
        return v_b;
    };
    let [vx, vy, vz] = v_b;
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

/// Rotate a world-frame vector into IMU body coordinates (`R_bw^T = R(q*)`).
#[must_use]
pub(crate) fn rotate_world_to_body(quat: ImuQuaternion, v_w: [f32; 3]) -> [f32; 3] {
    let conj = ImuQuaternion::from_components(
        quat.w(),
        vescpkg_rs::ImuQuaternionX::new(-quat.x().as_f32()),
        vescpkg_rs::ImuQuaternionY::new(-quat.y().as_f32()),
        vescpkg_rs::ImuQuaternionZ::new(-quat.z().as_f32()),
    );
    rotate_body_to_world(conj, v_w)
}

/// Forward rolling unit tangent in world coordinates (`forward_b = [-1, 0, 0]`).
///
/// In VESC's balance AHRS convention, positive pitch lifts the nose (`+pitch > 0`)
/// with static `ax = -g * sin(pitch)`, and forward acceleration reads `ax = -a`.
#[must_use]
pub(crate) fn forward_tangent_world(quat: ImuQuaternion) -> [f32; 3] {
    rotate_body_to_world(quat, [-1.0, 0.0, 0.0])
}

/// Compute Euler roll in radians (`atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))`).
#[must_use]
pub(crate) fn quat_roll_radians(quat: ImuQuaternion) -> f32 {
    let Some([qw, qx, qy, qz]) = normalize_quaternion(quat) else {
        return 0.0;
    };
    vescpkg_rs::atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
}

/// Compute `||f_b||` (g) and world vertical specific force `f_z_world` (`m/s^2`).
#[inline]
#[must_use]
pub(crate) fn accel_norm_and_fz_world(
    accel_g: [f32; 3],
    orientation: ImuOrientation,
) -> Option<(f32, f32)> {
    let [comp_x, comp_y, comp_z] = accel_g;
    if !comp_x.is_finite() || !comp_y.is_finite() || !comp_z.is_finite() {
        return None;
    }
    let norm_sq_g = comp_x * comp_x + comp_y * comp_y + comp_z * comp_z;
    if !norm_sq_g.is_finite() {
        return None;
    }
    let quat = orientation.quaternion();
    let _ = normalize_quaternion(quat)?;
    let accel_norm_g = vescpkg_rs::sqrt(norm_sq_g);
    let f_w = rotate_body_to_world(
        quat,
        [
            comp_x * GRAVITY_M_S2,
            comp_y * GRAVITY_M_S2,
            comp_z * GRAVITY_M_S2,
        ],
    );
    if !accel_norm_g.is_finite() || !f_w[2].is_finite() {
        return None;
    }
    Some((accel_norm_g, f_w[2]))
}

/// Ordered interval extrema and consecutive free-fall dwell latched across 620 Hz IMU samples.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct LatchedLandingInterval {
    /// Minimum `||f_b||` observed anywhere in the interval (`g`).
    pub accel_norm_min_g: f32,
    /// Maximum `f_z_world` observed anywhere in the interval (`m/s^2`).
    pub f_z_world_max_mps2: f32,
    /// Consecutive low-g sample duration (`< 0.35 g`) at the start of the interval (`s`).
    pub leading_low_g_s: f32,
    /// True when at least one sample in the interval had `||f_b|| >= 0.35 g`.
    pub had_non_low_g: bool,
    /// Consecutive low-g sample duration (`< 0.35 g`) at the end of the interval (`s`).
    pub trailing_low_g_s: f32,
    /// Longest contiguous low-g duration inside the interval (`s`).
    pub max_contiguous_low_g_s: f32,
    /// Maximum `f_z_world` observed after the leading low-g run ended (`m/s^2`).
    pub post_leading_f_z_max_mps2: f32,
    /// Maximum `f_z_world` observed after an intra-interval free-fall reached `DEFAULT_AIR_DWELL_S` (`m/s^2`).
    pub post_self_arm_f_z_max_mps2: f32,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum FastLatchState {
    #[default]
    Empty,
    Sampled(LatchedLandingInterval),
}

/// Lightweight 620 Hz interval latch capturing minimum `accel_norm_g`, peak `f_z_world_mps2`,
/// and consecutive low-g / post-free-fall impact ordering.
///
/// Updated directly in the IMU callback (arithmetic only, minimal stack) so short
/// free-falls or landing shocks between 500 Hz main ticks / 20 Hz telemetry polls are retained.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailImuFastLatch {
    state: FastLatchState,
}

impl TrailImuFastLatch {
    /// Construct an empty latch.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: FastLatchState::Empty,
        }
    }

    /// Record one 620 Hz IMU sample into the interval extrema latch.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn record_sample(&mut self, sample: ImuReadSample, orientation: ImuOrientation) {
        let accel_g = sample.acceleration().map_axes(|x, y, z| {
            [
                x.acceleration().as_g(),
                y.acceleration().as_g(),
                z.acceleration().as_g(),
            ]
        });
        let Some((norm_g, f_z_w)) = accel_norm_and_fz_world(accel_g, orientation) else {
            return;
        };
        let dt_raw = sample.period().as_seconds();
        let dt_s = if dt_raw.is_finite() && dt_raw > 0.0 {
            dt_raw.clamp(1.0e-4, 0.2)
        } else {
            1.0 / 620.0
        };
        let is_low_g = norm_g < crate::trail::landing::DEFAULT_AIR_ACCEL_NORM_THRESH_G;

        match &mut self.state {
            FastLatchState::Sampled(latched) => {
                latched.accel_norm_min_g = latched.accel_norm_min_g.min(norm_g);
                latched.f_z_world_max_mps2 = latched.f_z_world_max_mps2.max(f_z_w);
                if (latched.had_non_low_g || !is_low_g)
                    && latched.max_contiguous_low_g_s >= crate::trail::landing::DEFAULT_AIR_DWELL_S
                {
                    latched.post_self_arm_f_z_max_mps2 =
                        latched.post_self_arm_f_z_max_mps2.max(f_z_w);
                }
                if is_low_g {
                    latched.trailing_low_g_s += dt_s;
                    if !latched.had_non_low_g {
                        latched.leading_low_g_s += dt_s;
                    }
                    latched.max_contiguous_low_g_s =
                        latched.max_contiguous_low_g_s.max(latched.trailing_low_g_s);
                } else {
                    latched.had_non_low_g = true;
                    latched.post_leading_f_z_max_mps2 =
                        latched.post_leading_f_z_max_mps2.max(f_z_w);
                    latched.trailing_low_g_s = 0.0;
                }
            }
            FastLatchState::Empty => {
                let low_dt = if is_low_g { dt_s } else { 0.0 };
                self.state = FastLatchState::Sampled(LatchedLandingInterval {
                    accel_norm_min_g: norm_g,
                    f_z_world_max_mps2: f_z_w,
                    leading_low_g_s: low_dt,
                    had_non_low_g: !is_low_g,
                    trailing_low_g_s: low_dt,
                    max_contiguous_low_g_s: low_dt,
                    post_leading_f_z_max_mps2: if is_low_g { f32::NEG_INFINITY } else { f_z_w },
                    post_self_arm_f_z_max_mps2: f32::NEG_INFINITY,
                });
            }
        }
    }

    /// Take latched `(accel_norm_min_g, f_z_world_max_mps2)` and reset for the next interval.
    pub fn take(&mut self) -> Option<(f32, f32)> {
        let out = self.peek()?;
        self.reset();
        Some(out)
    }

    /// Borrow latched `(accel_norm_min_g, f_z_world_max_mps2)` without clearing it.
    #[must_use]
    pub const fn peek(&self) -> Option<(f32, f32)> {
        match self.state {
            FastLatchState::Empty => None,
            FastLatchState::Sampled(latched) => {
                Some((latched.accel_norm_min_g, latched.f_z_world_max_mps2))
            }
        }
    }

    /// Borrow the ordered interval summary for [`crate::trail::TrailLandingDetector`].
    #[must_use]
    pub const fn peek_landing_interval(&self) -> Option<LatchedLandingInterval> {
        match self.state {
            FastLatchState::Empty => None,
            FastLatchState::Sampled(latched) => Some(latched),
        }
    }

    /// Clear latched extrema without emitting them.
    pub fn reset(&mut self) {
        self.state = FastLatchState::Empty;
    }
}

/// Per-tick inputs supplied to [`TrailImuExperiments::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuExperimentsInput {
    /// Measured tick period in seconds (`> 0.0`).
    pub dt_s: f32,
    /// True when shadow IMU experiments should track active riding kinematics.
    pub eligible: bool,
    /// AHRS attitude source (`Aided` required for validated `slip_imu` output; `Unaided` still
    /// computes `accel_norm_g`, `f_z_world_mps2`, and observational telemetry).
    pub orientation: ImuOrientationSource,
    /// Raw accelerometer axes `[ax, ay, az]` in `g`.
    pub accel_g: [f32; 3],
    /// Gyroscope angular rates `[gx, gy, gz]` in `rad/s`.
    pub gyro_rad_s: [f32; 3],
    /// Gyro-compensated board speed `v_board` (`m/s`, `+` forward).
    pub v_board_m_s: f32,
    /// Observer-filtered longitudinal wheel acceleration `a_meas_board` (`m/s^2`).
    pub a_meas_board_m_s2: f32,
    /// True when [`crate::trail::LongitudinalLoadObserver`] emitted a valid `a_meas_board`.
    pub observer_valid: bool,
    /// True while wheelslip protection is active.
    pub wheelslip: bool,
    /// Observer filter time constant (`s`) used to match-filter rolling tangent acceleration.
    pub observer_tau_s: f32,
    /// Configured minimum speed threshold (`m/s`).
    pub min_speed_m_s: f32,
    /// IMU-to-axle lever arm vector in body frame (`m`), from axle to IMU (`-x` forward).
    ///
    /// Defaults to `[0.0; 3]` when unconfigured; while `[0.0; 3]`, high yaw-rate turns or
    /// stationary pivots induce a centripetal lever-arm term `omega_z^2 * rho_x` in
    /// `a_tangent_raw` and `slip_imu_mps2` rather than masking low-speed slip.
    pub rho_body_m: [f32; 3],
}

/// Observational signals emitted by [`TrailImuExperiments::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ImuExperimentsOutput {
    /// True when `accel_norm_g` and `f_z_world_mps2` are finite and valid.
    pub valid: bool,
    /// True when speed and quasi-steady longitudinal accel gates hold for `curvature_grad_rate`.
    pub curvature_valid: bool,
    /// Specific force magnitude `||f_b|| / g` (`g`, `0.0` in free fall, `~1.0` at rest).
    pub accel_norm_g: f32,
    /// World vertical specific force component `(R_bw * f_b)_z` (`m/s^2`, `~9.80665` at level).
    pub f_z_world_mps2: f32,
    /// Matched-filtered IMU rolling tangent linear acceleration (`m/s^2`).
    pub a_tangent_filt_m_s2: f32,
    /// Model-free slip discrepancy `a_tangent_filt_m_s2 - a_meas_board_m_s2` (`m/s^2`) for telemetry.
    ///
    /// Intentionally remains unmasked at low speed and nonzero yaw rate so stationary mud spin
    /// and carving slip stay observable; requires `rho_body_m` to cancel yaw lever-arm forces.
    pub slip_imu_mps2: f32,
    /// Validated kinematics-aided slip discrepancy for active traction control and auto-calibration.
    ///
    /// `Some` only when `eligible`, `observer_valid`, finite inputs, and [`ImuOrientationSource::Aided`]
    /// all held on this tick.
    pub slip_imu: Option<LongitudinalSlip>,
    /// Curvature / grade-rate proxy `(f_z_world - g) / max(|v|, v_min)` (`rad/s`).
    pub curvature_grad_rate: f32,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum ImuExperimentFilterState {
    #[default]
    Unprimed,
    Primed {
        a_tangent_filt_m_s2: f32,
        prev_gyro_rad_s: [f32; 3],
        aided: bool,
    },
}

/// Stateful matched-filter tracker for read-only 620 Hz IMU experiments.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailImuExperiments {
    state: ImuExperimentFilterState,
}

impl TrailImuExperiments {
    /// Construct a fresh unprimed tracker.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: ImuExperimentFilterState::Unprimed,
        }
    }

    /// Clear filter history.
    pub fn reset(&mut self) {
        self.state = ImuExperimentFilterState::Unprimed;
    }

    /// Advance the shadow IMU experiment signals by one tick without side effects.
    #[cfg_attr(target_arch = "arm", inline(never))]
    #[must_use]
    pub fn step(&mut self, input: ImuExperimentsInput) -> ImuExperimentsOutput {
        let gyro_finite = crate::trail::all_finite(&input.gyro_rad_s);
        let rho_finite = crate::trail::all_finite(&input.rho_body_m);
        let inputs_ok = crate::trail::all_finite(&[
            input.dt_s,
            input.observer_tau_s,
            input.v_board_m_s,
            input.a_meas_board_m_s2,
        ]) && input.dt_s > 0.0
            && input.observer_tau_s > 0.0
            && gyro_finite
            && rho_finite;

        let orientation = input.orientation.as_imu_orientation();
        let Some((accel_norm_g, f_z_world_mps2)) =
            accel_norm_and_fz_world(input.accel_g, orientation)
        else {
            self.reset();
            return ImuExperimentsOutput::default();
        };

        if !inputs_ok || !input.eligible {
            self.reset();
            return ImuExperimentsOutput {
                valid: true,
                curvature_valid: false,
                accel_norm_g,
                f_z_world_mps2,
                a_tangent_filt_m_s2: 0.0,
                slip_imu_mps2: 0.0,
                slip_imu: None,
                curvature_grad_rate: 0.0,
            };
        }

        let is_aided = input.orientation.is_aided();
        if let ImuExperimentFilterState::Primed { aided, .. } = self.state
            && aided != is_aided
        {
            // Orientation source gained or lost kinematic aiding validity: reset the matched LPF
            // so unaided tilt washout cannot bleed into subsequent aided slip samples.
            self.reset();
        }

        let a_b = body_linear_accel_at_axle(&input, self.state);
        // Rolling forward tangent in body coordinates is `[-1, 0, 0]`.
        let a_tangent_filt_m_s2 = self.update_tangent_filter(&input, -a_b[0], is_aided);

        let slip_imu_mps2 = if input.observer_valid {
            a_tangent_filt_m_s2 - input.a_meas_board_m_s2
        } else {
            0.0
        };
        let slip_imu = if input.observer_valid && is_aided {
            LongitudinalSlip::try_new(slip_imu_mps2)
        } else {
            None
        };

        let curvature_speed_floor = input.min_speed_m_s.max(CURVATURE_MIN_SPEED_M_S);
        let speed_abs = input.v_board_m_s.abs();
        let curvature_valid = !input.wheelslip
            && input.observer_valid
            && speed_abs >= curvature_speed_floor
            && input.a_meas_board_m_s2.abs() <= CURVATURE_MAX_LON_ACCEL_M_S2;
        let curvature_grad_rate =
            (f_z_world_mps2 - GRAVITY_M_S2) / speed_abs.max(curvature_speed_floor);

        ImuExperimentsOutput {
            valid: true,
            curvature_valid,
            accel_norm_g,
            f_z_world_mps2,
            a_tangent_filt_m_s2,
            slip_imu_mps2,
            slip_imu,
            curvature_grad_rate,
        }
    }

    fn update_tangent_filter(
        &mut self,
        input: &ImuExperimentsInput,
        a_tangent_raw: f32,
        is_aided: bool,
    ) -> f32 {
        match &mut self.state {
            ImuExperimentFilterState::Primed {
                a_tangent_filt_m_s2,
                prev_gyro_rad_s,
                ..
            } => {
                if input.observer_valid {
                    crate::trail::lpf_step(
                        a_tangent_filt_m_s2,
                        a_tangent_raw,
                        input.dt_s,
                        input.observer_tau_s,
                    );
                } else {
                    *a_tangent_filt_m_s2 = input.a_meas_board_m_s2;
                }
                *prev_gyro_rad_s = input.gyro_rad_s;
                *a_tangent_filt_m_s2
            }
            ImuExperimentFilterState::Unprimed => {
                let mut init = input.a_meas_board_m_s2;
                if input.observer_valid {
                    crate::trail::lpf_step(
                        &mut init,
                        a_tangent_raw,
                        input.dt_s,
                        input.observer_tau_s,
                    );
                }
                self.state = ImuExperimentFilterState::Primed {
                    a_tangent_filt_m_s2: init,
                    prev_gyro_rad_s: input.gyro_rad_s,
                    aided: is_aided,
                };
                init
            }
        }
    }
}

fn body_linear_accel_at_axle(
    input: &ImuExperimentsInput,
    state: ImuExperimentFilterState,
) -> [f32; 3] {
    // Body linear acceleration at the IMU: `a_b = f_b - R_bw^T * [0, 0, g]`.
    let q = input.orientation.as_imu_orientation().quaternion();
    let f_b_mps2 = [
        input.accel_g[0] * GRAVITY_M_S2,
        input.accel_g[1] * GRAVITY_M_S2,
        input.accel_g[2] * GRAVITY_M_S2,
    ];
    let g_b = rotate_world_to_body(q, [0.0, 0.0, GRAVITY_M_S2]);
    let mut a_b = [
        f_b_mps2[0] - g_b[0],
        f_b_mps2[1] - g_b[1],
        f_b_mps2[2] - g_b[2],
    ];

    // Subtract `alpha x rho + omega x (omega x rho)` when IMU offset `rho` (axle -> IMU) is known.
    // When `rho_body_m == [0.0; 3]`, rotational lever-arm acceleration remains in `a_b`
    // (e.g., `omega_z^2 * rho_x` during a stationary yaw pivot).
    let has_rho = input.rho_body_m.iter().any(|value| *value != 0.0);
    if has_rho {
        let omega = input.gyro_rad_s;
        let omega_x_omega_x_rho = cross3(omega, cross3(omega, input.rho_body_m));
        let alpha_x_rho = match state {
            ImuExperimentFilterState::Primed {
                prev_gyro_rad_s, ..
            } => {
                let alpha = [
                    (omega[0] - prev_gyro_rad_s[0]) / input.dt_s,
                    (omega[1] - prev_gyro_rad_s[1]) / input.dt_s,
                    (omega[2] - prev_gyro_rad_s[2]) / input.dt_s,
                ];
                cross3(alpha, input.rho_body_m)
            }
            ImuExperimentFilterState::Unprimed => [0.0; 3],
        };
        a_b[0] -= alpha_x_rho[0] + omega_x_omega_x_rho[0];
        a_b[1] -= alpha_x_rho[1] + omega_x_omega_x_rho[1];
        a_b[2] -= alpha_x_rho[2] + omega_x_omega_x_rho[2];
    }
    a_b
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trail::{LongitudinalLoadObserver, ObserverInput, TrailConfigV1};
    use vescpkg_rs::{ImuQuaternionW, ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ};

    fn pitch_up_orientation(pitch_rad: f32) -> ImuOrientation {
        let half = 0.5 * pitch_rad;
        ImuOrientation::from_quaternion(ImuQuaternion::from_components(
            ImuQuaternionW::new(half.cos()),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(half.sin()),
            ImuQuaternionZ::new(0.0),
        ))
    }

    #[test]
    fn free_fall_reports_zero_g_and_latch_retains_transient_drop() {
        let mut tracker = TrailImuExperiments::new();
        let mut latch = TrailImuFastLatch::new();
        let orientation = ImuOrientation::identity();

        let drop_sample = ImuReadSample::from_parts(
            vescpkg_rs::ImuAcceleration::from_axes(
                vescpkg_rs::ImuAccelerationX::new(vescpkg_rs::AccelerationG::from_g(0.0)),
                vescpkg_rs::ImuAccelerationY::new(vescpkg_rs::AccelerationG::from_g(0.0)),
                vescpkg_rs::ImuAccelerationZ::new(vescpkg_rs::AccelerationG::from_g(0.0)),
            ),
            vescpkg_rs::ImuAngularRate::from_axes(
                vescpkg_rs::ImuAngularRateRoll::new(vescpkg_rs::AngularVelocity::ZERO),
                vescpkg_rs::ImuAngularRatePitch::new(vescpkg_rs::AngularVelocity::ZERO),
                vescpkg_rs::ImuAngularRateYaw::new(vescpkg_rs::AngularVelocity::ZERO),
            ),
            vescpkg_rs::ImuMagneticField::from_axes(
                vescpkg_rs::ImuMagneticFieldX::new(vescpkg_rs::MagneticFluxDensity::ZERO),
                vescpkg_rs::ImuMagneticFieldY::new(vescpkg_rs::MagneticFluxDensity::ZERO),
                vescpkg_rs::ImuMagneticFieldZ::new(vescpkg_rs::MagneticFluxDensity::ZERO),
            ),
            vescpkg_rs::VescSeconds::from_seconds(1.0 / 620.0),
        );
        let impact_sample = ImuReadSample::from_parts(
            vescpkg_rs::ImuAcceleration::from_axes(
                vescpkg_rs::ImuAccelerationX::new(vescpkg_rs::AccelerationG::from_g(0.0)),
                vescpkg_rs::ImuAccelerationY::new(vescpkg_rs::AccelerationG::from_g(0.0)),
                vescpkg_rs::ImuAccelerationZ::new(vescpkg_rs::AccelerationG::from_g(2.4)),
            ),
            vescpkg_rs::ImuAngularRate::from_axes(
                vescpkg_rs::ImuAngularRateRoll::new(vescpkg_rs::AngularVelocity::ZERO),
                vescpkg_rs::ImuAngularRatePitch::new(vescpkg_rs::AngularVelocity::ZERO),
                vescpkg_rs::ImuAngularRateYaw::new(vescpkg_rs::AngularVelocity::ZERO),
            ),
            vescpkg_rs::ImuMagneticField::from_axes(
                vescpkg_rs::ImuMagneticFieldX::new(vescpkg_rs::MagneticFluxDensity::ZERO),
                vescpkg_rs::ImuMagneticFieldY::new(vescpkg_rs::MagneticFluxDensity::ZERO),
                vescpkg_rs::ImuMagneticFieldZ::new(vescpkg_rs::MagneticFluxDensity::ZERO),
            ),
            vescpkg_rs::VescSeconds::from_seconds(1.0 / 620.0),
        );

        latch.record_sample(drop_sample, orientation);
        latch.record_sample(impact_sample, orientation);
        let (norm_min_g, f_z_max_mps2) = latch.take().expect("latched extrema");
        assert_f32_eq!(norm_min_g, 0.0);
        assert!((f_z_max_mps2 - 2.4 * GRAVITY_M_S2).abs() < 1.0e-3);

        let free_fall = tracker.step(ImuExperimentsInput {
            dt_s: 0.002,
            eligible: true,
            orientation: ImuOrientationSource::Unaided(orientation),
            accel_g: [0.0, 0.0, 0.0],
            gyro_rad_s: [0.0; 3],
            v_board_m_s: 4.0,
            a_meas_board_m_s2: 0.0,
            observer_valid: true,
            wheelslip: false,
            observer_tau_s: TrailConfigV1::DEFAULT.observer_tau_s,
            min_speed_m_s: TrailConfigV1::DEFAULT.min_speed_m_s,
            rho_body_m: [0.0; 3],
        });
        assert!(free_fall.valid);
        assert_f32_eq!(free_fall.accel_norm_g, 0.0);
        assert_f32_eq!(free_fall.f_z_world_mps2, 0.0);
    }

    #[test]
    fn steady_flat_and_concave_ramp_match_si_units_and_curvature_proxy() {
        let mut observer = LongitudinalLoadObserver::new();
        let mut tracker = TrailImuExperiments::new();
        let cfg = TrailConfigV1::DEFAULT;

        // 1) Steady flat cruise at 4.0 m/s, 15 deg nose-up pitch (static rotated gravity).
        let pitch_rad = 15.0_f32.to_radians();
        let orientation = pitch_up_orientation(pitch_rad);
        let steady_accel_g = [-pitch_rad.sin(), 0.0, pitch_rad.cos()];
        let mut out = ImuExperimentsOutput::default();
        for _ in 0..80 {
            let obs = observer.step(
                &cfg,
                ObserverInput {
                    dt_s: 0.002,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: 4.0,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: 3.0,
                    motor_torque_constant_nm_per_a: 0.4,
                    wheel_radius: crate::trail::WheelRadius::DEFAULT,
                },
            );
            out = tracker.step(ImuExperimentsInput {
                dt_s: 0.002,
                eligible: true,
                orientation: ImuOrientationSource::Aided(
                    KinematicsAidedOrientation::from_active_aided(orientation),
                ),
                accel_g: steady_accel_g,
                gyro_rad_s: [0.0; 3],
                v_board_m_s: obs.v_board_m_s,
                a_meas_board_m_s2: obs.a_meas_board_m_s2,
                observer_valid: obs.valid,
                wheelslip: false,
                observer_tau_s: cfg.observer_tau_s,
                min_speed_m_s: cfg.min_speed_m_s,
                rho_body_m: [0.0; 3],
            });
        }
        assert!((out.accel_norm_g - 1.0).abs() < 1.0e-5);
        assert!((out.f_z_world_mps2 - GRAVITY_M_S2).abs() < 1.0e-4);
        assert!(out.slip_imu_mps2.abs() < 1.0e-4);
        assert!(out.curvature_valid);
        assert!(out.curvature_grad_rate.abs() < 1.0e-4);

        // 2) Concave transition at steady v = 4.0 m/s, gamma_dot = 0.6 rad/s => a_z = 2.4 m/s^2.
        let flat = ImuOrientation::identity();
        let mut ramp_out = out;
        for _ in 0..40 {
            let obs_s = observer.step(
                &cfg,
                ObserverInput {
                    dt_s: 0.002,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: 4.0,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: 3.0,
                    motor_torque_constant_nm_per_a: 0.4,
                    wheel_radius: crate::trail::WheelRadius::DEFAULT,
                },
            );
            ramp_out = tracker.step(ImuExperimentsInput {
                dt_s: 0.002,
                eligible: true,
                orientation: ImuOrientationSource::Aided(
                    KinematicsAidedOrientation::from_active_aided(flat),
                ),
                accel_g: [0.0, 0.0, 1.0 + 2.4 / GRAVITY_M_S2],
                gyro_rad_s: [0.0; 3],
                v_board_m_s: obs_s.v_board_m_s,
                a_meas_board_m_s2: obs_s.a_meas_board_m_s2,
                observer_valid: obs_s.valid,
                wheelslip: false,
                observer_tau_s: cfg.observer_tau_s,
                min_speed_m_s: cfg.min_speed_m_s,
                rho_body_m: [0.0; 3],
            });
        }
        assert!(ramp_out.curvature_valid);
        assert!((ramp_out.curvature_grad_rate - 0.6).abs() < 0.02);
    }

    #[test]
    fn mud_spin_under_2_mps_triggers_model_free_imu_slip_discrepancy() {
        let mut observer = LongitudinalLoadObserver::new();
        let mut tracker = TrailImuExperiments::new();
        let cfg = TrailConfigV1::DEFAULT;
        let flat = ImuOrientation::identity();
        let mut slip_out = ImuExperimentsOutput::default();
        let mut v_mud = 0.4_f32;
        for step in 0..160 {
            if step >= 5 {
                v_mud += 6.0 * 0.002;
            }
            let obs_s = observer.step(
                &cfg,
                ObserverInput {
                    dt_s: 0.002,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: v_mud,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: 15.0,
                    motor_torque_constant_nm_per_a: 0.4,
                    wheel_radius: crate::trail::WheelRadius::DEFAULT,
                },
            );
            slip_out = tracker.step(ImuExperimentsInput {
                dt_s: 0.002,
                eligible: true,
                orientation: ImuOrientationSource::Aided(
                    KinematicsAidedOrientation::from_active_aided(flat),
                ),
                accel_g: [0.0, 0.0, 1.0],
                gyro_rad_s: [0.0; 3],
                v_board_m_s: obs_s.v_board_m_s,
                a_meas_board_m_s2: obs_s.a_meas_board_m_s2,
                observer_valid: obs_s.valid,
                wheelslip: false,
                observer_tau_s: cfg.observer_tau_s,
                min_speed_m_s: cfg.min_speed_m_s,
                rho_body_m: [0.0; 3],
            });
        }
        assert!(slip_out.slip_imu_mps2 < -5.5);
    }

    #[test]
    fn zero_quaternion_rejects_world_vertical_force_and_matched_startup_avoids_slip_spike() {
        let zero_orientation = ImuOrientation::from_quaternion(ImuQuaternion::from_components(
            ImuQuaternionW::new(0.0),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(0.0),
            ImuQuaternionZ::new(0.0),
        ));
        assert_eq!(
            accel_norm_and_fz_world([0.0, 0.0, 2.0], zero_orientation),
            None
        );

        let mut observer = LongitudinalLoadObserver::new();
        let mut tracker = TrailImuExperiments::new();
        let cfg = TrailConfigV1::DEFAULT;
        let flat = ImuOrientation::identity();
        let accel = 3.0_f32;
        let dt_s = 0.002_f32;
        let wheel_radius = crate::trail::WheelRadius::DEFAULT;
        let i_q =
            (cfg.mass_kg * (accel + cfg.rolling_resistance_accel_m_s2) * wheel_radius.as_meters())
                / 0.4;
        let mut v_m_s = 1.0_f32;

        // Tick 1: observer unprimed.
        let obs1 = observer.step(
            &cfg,
            ObserverInput {
                dt_s,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: v_m_s,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: i_q,
                motor_torque_constant_nm_per_a: 0.4,
                wheel_radius,
            },
        );
        assert!(!obs1.valid);
        let _ = tracker.step(ImuExperimentsInput {
            dt_s,
            eligible: true,
            orientation: ImuOrientationSource::Aided(
                KinematicsAidedOrientation::from_active_aided(flat),
            ),
            accel_g: [-accel / GRAVITY_M_S2, 0.0, 1.0],
            gyro_rad_s: [0.0; 3],
            v_board_m_s: obs1.v_board_m_s,
            a_meas_board_m_s2: obs1.a_meas_board_m_s2,
            observer_valid: obs1.valid,
            wheelslip: false,
            observer_tau_s: cfg.observer_tau_s,
            min_speed_m_s: cfg.min_speed_m_s,
            rho_body_m: [0.0; 3],
        });

        // Tick 2: first valid observer tick must have near-zero slip discrepancy.
        v_m_s += accel * dt_s;
        let obs2 = observer.step(
            &cfg,
            ObserverInput {
                dt_s,
                eligible: true,
                wheelslip: false,
                v_vesc_m_s: v_m_s,
                gyro_axle_rad_s: 0.0,
                i_q_meas_a: i_q,
                motor_torque_constant_nm_per_a: 0.4,
                wheel_radius,
            },
        );
        assert!(obs2.valid);
        let out2 = tracker.step(ImuExperimentsInput {
            dt_s,
            eligible: true,
            orientation: ImuOrientationSource::Aided(
                KinematicsAidedOrientation::from_active_aided(flat),
            ),
            accel_g: [-accel / GRAVITY_M_S2, 0.0, 1.0],
            gyro_rad_s: [0.0; 3],
            v_board_m_s: obs2.v_board_m_s,
            a_meas_board_m_s2: obs2.a_meas_board_m_s2,
            observer_valid: obs2.valid,
            wheelslip: false,
            observer_tau_s: cfg.observer_tau_s,
            min_speed_m_s: cfg.min_speed_m_s,
            rho_body_m: [0.0; 3],
        });
        assert!(
            out2.slip_imu_mps2.abs() < 1.0e-3,
            "slip={}",
            out2.slip_imu_mps2
        );
    }

    fn make_zero_gyro_sample(accel_g: [f32; 3], dt_s: f32) -> ImuReadSample {
        use vescpkg_rs::prelude::{
            AccelerationG, AngularVelocity, ImuAcceleration, ImuAccelerationX, ImuAccelerationY,
            ImuAccelerationZ, ImuAngularRate, ImuAngularRatePitch, ImuAngularRateRoll,
            ImuAngularRateYaw, ImuMagneticField, ImuMagneticFieldX, ImuMagneticFieldY,
            ImuMagneticFieldZ, MagneticFluxDensity, VescSeconds,
        };
        ImuReadSample::from_parts(
            ImuAcceleration::from_axes(
                ImuAccelerationX::new(AccelerationG::from_g(accel_g[0])),
                ImuAccelerationY::new(AccelerationG::from_g(accel_g[1])),
                ImuAccelerationZ::new(AccelerationG::from_g(accel_g[2])),
            ),
            ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::ZERO),
                ImuAngularRatePitch::new(AngularVelocity::ZERO),
                ImuAngularRateYaw::new(AngularVelocity::ZERO),
            ),
            ImuMagneticField::from_axes(
                ImuMagneticFieldX::new(MagneticFluxDensity::ZERO),
                ImuMagneticFieldY::new(MagneticFluxDensity::ZERO),
                ImuMagneticFieldZ::new(MagneticFluxDensity::ZERO),
            ),
            VescSeconds::from_seconds(dt_s),
        )
    }

    #[test]
    fn aided_orientation_eliminates_pitch_washout_phantom_slip_during_forward_accel() {
        use crate::trail::{ShadowAhrsInput, TrailShadowAhrs};
        use vescpkg_rs::AxisMahony;
        use vescpkg_rs::prelude::{MahonyPitchGain, MahonyRollGain, Ratio};

        let cfg = TrailConfigV1::DEFAULT;
        let dt_s = 0.002_f32;
        let gains = (MahonyPitchGain::new(1.5), MahonyRollGain::new(1.5));
        let smoothing = Ratio::from_ratio_const(1.0);
        let true_orientation = pitch_up_orientation((-5.0_f32).to_radians());
        let a_horiz_mps2 = 1.0_f32;

        // World specific force on flat ground: [-a_horiz, 0, g], rotated into -5 deg body frame.
        // Because -sin(-5 deg)*g ~= +0.855 m/s^2 nearly cancels -1.0 m/s^2, raw f_x ~= -0.014 g ~= 0.
        let f_b_mps2 = rotate_world_to_body(
            true_orientation.quaternion(),
            [-a_horiz_mps2, 0.0, GRAVITY_M_S2],
        );
        let accel_g = f_b_mps2.map(|axis| axis / GRAVITY_M_S2);
        assert!(
            accel_g[0].abs() < 0.02,
            "expected near-zero raw f_x, got {}",
            accel_g[0]
        );

        let sample = make_zero_gyro_sample(accel_g, dt_s);
        let mut balance_filter = AxisMahony::from_orientation(true_orientation);
        balance_filter.configure(gains.0, gains.1);
        let mut shadow_ahrs = TrailShadowAhrs::new();
        let mut exp_unaided = TrailImuExperiments::new();
        let mut exp_aided = TrailImuExperiments::new();

        let mut ahrs_out = crate::trail::ShadowAhrsOutput::default();
        let mut unaided_out = ImuExperimentsOutput::default();
        let mut aided_out = ImuExperimentsOutput::default();

        for step in 0_u16..1000 {
            let v_board = f32::from(step) * dt_s * a_horiz_mps2;
            balance_filter.update(sample, smoothing, 0.02);
            let unaided_orientation = balance_filter.orientation();

            ahrs_out = shadow_ahrs.step(ShadowAhrsInput {
                eligible: true,
                active_orientation: unaided_orientation,
                gains,
                accel_smoothing: smoothing,
                sample,
                observer_valid: true,
                wheelslip: false,
                v_board_m_s: v_board,
                a_meas_board_m_s2: a_horiz_mps2,
                strength: 1.0,
            });
            let aided_orientation = shadow_ahrs
                .aided_orientation()
                .expect("primed aided orientation");

            let exp_input = ImuExperimentsInput {
                dt_s,
                eligible: true,
                orientation: ImuOrientationSource::Unaided(unaided_orientation),
                accel_g,
                gyro_rad_s: [0.0; 3],
                v_board_m_s: v_board,
                a_meas_board_m_s2: a_horiz_mps2,
                observer_valid: true,
                wheelslip: false,
                observer_tau_s: cfg.observer_tau_s,
                min_speed_m_s: cfg.min_speed_m_s,
                rho_body_m: [0.0; 3],
            };
            unaided_out = exp_unaided.step(exp_input);
            aided_out = exp_aided.step(ImuExperimentsInput {
                orientation: ImuOrientationSource::Aided(aided_orientation),
                ..exp_input
            });
        }

        assert!(ahrs_out.valid && ahrs_out.aid_applied);
        assert!(ahrs_out.pitch_unaided_deg > -1.5);
        assert!(unaided_out.slip_imu_mps2 < -0.5);
        assert_eq!(unaided_out.slip_imu, None);
        assert!((ahrs_out.pitch_aided_deg - (-5.0)).abs() < 0.2);
        assert!(aided_out.slip_imu_mps2.abs() < 0.02);
        assert!(aided_out.slip_imu.is_some());
        assert!((aided_out.f_z_world_mps2 - GRAVITY_M_S2).abs() < 0.01);
    }

    #[test]
    fn stationary_yaw_pivot_lever_arm_cancels_when_rho_body_m_is_known() {
        let cfg = TrailConfigV1::DEFAULT;
        let dt_s = 0.002_f32;
        let flat = ImuOrientation::identity();
        let omega_z = 4.8_f32;
        let rho_x = -0.22_f32; // IMU sits 22 cm forward of the axle (-x_b).
        // Centripetal accel at IMU: a_imu = omega x (omega x rho) = [-omega_z^2 * rho_x, 0, 0].
        let accel_g = [-(omega_z * omega_z * rho_x) / GRAVITY_M_S2, 0.0, 1.0];

        let mut unknown_rho = TrailImuExperiments::new();
        let mut known_rho = TrailImuExperiments::new();
        let mut out_unknown = ImuExperimentsOutput::default();
        let mut out_known = ImuExperimentsOutput::default();

        for _ in 0..200 {
            out_unknown = unknown_rho.step(ImuExperimentsInput {
                dt_s,
                eligible: true,
                orientation: ImuOrientationSource::Aided(
                    KinematicsAidedOrientation::from_active_aided(flat),
                ),
                accel_g,
                gyro_rad_s: [0.0, 0.0, omega_z],
                v_board_m_s: 0.0,
                a_meas_board_m_s2: 0.0,
                observer_valid: true,
                wheelslip: false,
                observer_tau_s: cfg.observer_tau_s,
                min_speed_m_s: cfg.min_speed_m_s,
                rho_body_m: [0.0; 3],
            });
            out_known = known_rho.step(ImuExperimentsInput {
                dt_s,
                eligible: true,
                orientation: ImuOrientationSource::Aided(
                    KinematicsAidedOrientation::from_active_aided(flat),
                ),
                accel_g,
                gyro_rad_s: [0.0, 0.0, omega_z],
                v_board_m_s: 0.0,
                a_meas_board_m_s2: 0.0,
                observer_valid: true,
                wheelslip: false,
                observer_tau_s: cfg.observer_tau_s,
                min_speed_m_s: cfg.min_speed_m_s,
                rho_body_m: [rho_x, 0.0, 0.0],
            });
        }

        // With unknown rho=[0,0,0], raw slip shows the omega_z^2 * rho_x (~ -5.07 m/s^2) artifact.
        assert!(
            out_unknown.slip_imu_mps2 < -4.5,
            "expected lever-arm spike, got {}",
            out_unknown.slip_imu_mps2
        );
        // With known rho_body_m, body_linear_accel_at_axle cancels the centripetal artifact.
        assert!(
            out_known.slip_imu_mps2.abs() < 1.0e-3,
            "expected canceled lever-arm artifact, got {}",
            out_known.slip_imu_mps2
        );
    }
}
