//! Read-only kinematics-aided shadow `AxisMahony` AHRS experiment.
//!
//! Runs two completely isolated `AxisMahony` trackers (unaided raw vs. kinematics-aided)
//! seeded from active `balance_filter` state so real-world longitudinal and centripetal
//! tilt washout can be quantified in CSV without touching active balance control.

use crate::trail::experiments_imu::{
    GRAVITY_M_S2, forward_tangent_world, normalize_quaternion, quat_roll_radians,
    rotate_body_to_world, rotate_world_to_body,
};
use vescpkg_rs::AxisMahony;
use vescpkg_rs::prelude::{
    AccelerationG, ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ,
    ImuOrientation, ImuReadSample, MahonyPitchGain, MahonyRollGain, Ratio,
};

/// Minimum specific force magnitude (`g`) for kinematic subtraction (avoids inventing tilt in air).
const AID_ACCEL_NORM_MIN_G: f32 = 0.55;
/// Maximum specific force magnitude (`g`) for kinematic subtraction (avoids landing spikes).
const AID_ACCEL_NORM_MAX_G: f32 = 1.80;
/// Maximum kinematic acceleration vector magnitude (`m/s^2`) accepted for subtraction.
///
/// Rejects extreme wheelspin spikes or grossly misconfigured `wheel_radius_m` before
/// subtracting a bogus tilted vector from `balance_filter` or `TrailShadowAhrs`.
const AID_MAX_KINEMATIC_ACCEL_MPS2: f32 = 1.5 * GRAVITY_M_S2;
/// Same acceleration confidence falloff used by Float Out Boy's active `balance_filter`.
const SHADOW_AHRS_CONFIDENCE_FALLOFF: f32 = 0.02;
/// Maximum duration (`s`) `TrailShadowAhrs` propagates via pure gyro integration (`kp = 0`)
/// during intentional kinematic fallback (wheelspin / rejected spike) before falling back to
/// unaided acceleration updates and withholding [`KinematicsAidedOrientation`].
const SHADOW_AHRS_GYRO_HOLD_MAX_S: f32 = 1.0;
const RAD_TO_DEG: f32 = 180.0 / core::f32::consts::PI;

/// Attitude orientation produced by a kinematics-aided AHRS filter (active or shadow).
///
/// Separating this from raw [`ImuOrientation`] ensures downstream slip detection and
/// auto-calibration cannot silently consume unaided AHRS tilt washout.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KinematicsAidedOrientation(ImuOrientation);

impl KinematicsAidedOrientation {
    /// Wrap an orientation produced immediately after a verified kinematics-aided update.
    #[cfg(test)]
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

/// Outcome of attempting kinematics-aided accelerometer subtraction for an active AHRS update.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum AidedBalanceSample {
    /// Subtraction passed all finiteness, magnitude (`<= 1.5 g`), and post-norm (`0.55..=1.80 g`) gates.
    Aided(ImuReadSample),
    /// One or more gates rejected subtraction; caller must update with the original raw sample.
    Unaided(ImuReadSample),
}

impl AidedBalanceSample {
    /// Update `filter` with the prepared sample and return `Some(KinematicsAidedOrientation)`
    /// if and only if a kinematics-aided sample was actually applied.
    #[must_use]
    pub(crate) fn apply_to(
        self,
        filter: &mut AxisMahony,
        accel_smoothing: Ratio,
        confidence_falloff: f32,
    ) -> Option<KinematicsAidedOrientation> {
        match self {
            Self::Aided(sample) => {
                filter.update(sample, accel_smoothing, confidence_falloff);
                Some(KinematicsAidedOrientation(filter.orientation()))
            }
            Self::Unaided(sample) => {
                filter.update(sample, accel_smoothing, confidence_falloff);
                None
            }
        }
    }
}

/// Inputs supplied to [`TrailShadowAhrs::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShadowAhrsInput {
    /// True when shadow AHRS comparison is active (`Running` & mode enabled).
    pub eligible: bool,
    /// Active `balance_filter.orientation()` used on initial seeding.
    pub active_orientation: ImuOrientation,
    /// Active `(mahony_kp, mahony_kp_roll)` feedback gains.
    pub gains: (MahonyPitchGain, MahonyRollGain),
    /// Active accelerometer low-pass smoothing ratio matching IMU cadence.
    pub accel_smoothing: Ratio,
    /// IMU read sample with `period` matched to call cadence.
    pub sample: ImuReadSample,
    /// True when observer `v_board` and `a_meas_board` are primed and valid.
    pub observer_valid: bool,
    /// True while wheelslip protection is active.
    pub wheelslip: bool,
    /// Gyro-compensated longitudinal board speed (`m/s`).
    pub v_board_m_s: f32,
    /// Observer-filtered longitudinal acceleration (`m/s^2`).
    pub a_meas_board_m_s2: f32,
    /// Kinematic subtraction strength (`0.0..=1.0`, `1.0` = full subtraction).
    pub strength: f32,
}

/// Comparison snapshot emitted by [`TrailShadowAhrs::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ShadowAhrsOutput {
    /// True after seeding from active `balance_filter` orientation.
    pub valid: bool,
    /// True when kinematics subtraction gate was open on this tick.
    pub aid_applied: bool,
    /// Aided Mahony pitch in degrees.
    pub pitch_aided_deg: f32,
    /// Aided Mahony roll in degrees.
    pub roll_aided_deg: f32,
    /// Unaided shadow Mahony pitch in degrees.
    pub pitch_unaided_deg: f32,
    /// Unaided shadow Mahony roll in degrees.
    pub roll_unaided_deg: f32,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum ShadowAhrsAidStatus {
    /// No kinematics-aided update has applied yet, or gyro-hold expired and raw accel resumed.
    #[default]
    Unaided,
    /// Latest tick applied kinematics-aided accelerometer correction.
    Aided,
    /// Latest tick propagated purely from gyro (`kp = 0`) after an aided update so transient
    /// wheelspin or kinematic spikes do not wash out tilt.
    GyroHold { elapsed_s: f32 },
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum ShadowAhrsState {
    #[default]
    Unprimed,
    Primed {
        unaided: AxisMahony,
        aided: AxisMahony,
        aid_status: ShadowAhrsAidStatus,
    },
}

/// Paired unaided vs. kinematics-aided shadow `AxisMahony` filters.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailShadowAhrs {
    state: ShadowAhrsState,
}

impl TrailShadowAhrs {
    /// Construct an unprimed dual AHRS comparator.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: ShadowAhrsState::Unprimed,
        }
    }

    /// Clear priming state so the next active tick re-seeds from `balance_filter`.
    pub fn reset(&mut self) {
        self.state = ShadowAhrsState::Unprimed;
    }

    /// Return the current kinematics-aided (or bounded gyro-held) orientation when valid,
    /// or `None` when unprimed or running raw unaided acceleration updates.
    #[must_use]
    pub fn aided_orientation(&self) -> Option<KinematicsAidedOrientation> {
        match &self.state {
            ShadowAhrsState::Primed {
                aided,
                aid_status: ShadowAhrsAidStatus::Aided | ShadowAhrsAidStatus::GyroHold { .. },
                ..
            } => Some(KinematicsAidedOrientation(aided.orientation())),
            ShadowAhrsState::Primed {
                aid_status: ShadowAhrsAidStatus::Unaided,
                ..
            }
            | ShadowAhrsState::Unprimed => None,
        }
    }

    /// Seed both shadow trackers directly from active `balance_filter` orientation and gains.
    pub fn seed_from(
        &mut self,
        orientation: ImuOrientation,
        gains: (MahonyPitchGain, MahonyRollGain),
    ) {
        let mut filter = AxisMahony::from_orientation(orientation);
        filter.configure(gains.0, gains.1);
        self.state = ShadowAhrsState::Primed {
            unaided: filter,
            aided: filter,
            aid_status: ShadowAhrsAidStatus::Unaided,
        };
    }

    /// Advance both shadow `AxisMahony` filters by one tick without affecting active control.
    #[cfg_attr(target_arch = "arm", inline(never))]
    #[must_use]
    pub fn step(&mut self, input: ShadowAhrsInput) -> ShadowAhrsOutput {
        let dt_s = input.sample.period().as_seconds();
        if !input.eligible || !dt_s.is_finite() || dt_s <= 0.0 {
            self.reset();
            return ShadowAhrsOutput::default();
        }
        let accel_ok = input.sample.acceleration().map_axes(|x, y, z| {
            crate::trail::all_finite(&[
                x.acceleration().as_g(),
                y.acceleration().as_g(),
                z.acceleration().as_g(),
            ])
        });
        let rate = input.sample.angular_rate();
        let gyro_ok = crate::trail::all_finite(&[
            rate.roll().as_radians_per_second(),
            rate.pitch().as_radians_per_second(),
            rate.yaw().as_radians_per_second(),
        ]);
        if !accel_ok || !gyro_ok {
            self.reset();
            return ShadowAhrsOutput::default();
        }
        let (unaided, aided, aid_status) = match &mut self.state {
            ShadowAhrsState::Primed {
                unaided,
                aided,
                aid_status,
            } => {
                unaided.configure(input.gains.0, input.gains.1);
                (unaided, aided, aid_status)
            }
            ShadowAhrsState::Unprimed => {
                if normalize_quaternion(input.active_orientation.quaternion()).is_none() {
                    return ShadowAhrsOutput::default();
                }
                self.seed_from(input.active_orientation, input.gains);
                let ShadowAhrsState::Primed {
                    unaided,
                    aided,
                    aid_status,
                } = &mut self.state
                else {
                    return ShadowAhrsOutput::default();
                };
                (unaided, aided, aid_status)
            }
        };

        unaided.update(
            input.sample,
            input.accel_smoothing,
            SHADOW_AHRS_CONFIDENCE_FALLOFF,
        );

        let aid_applied = step_aided_filter(aided, aid_status, &input, dt_s);

        let pitch_aided_deg = aided.pitch().as_degrees();
        let roll_aided_deg = quat_roll_radians(aided.orientation().quaternion()) * RAD_TO_DEG;
        let pitch_unaided_deg = unaided.pitch().as_degrees();
        let roll_unaided_deg = quat_roll_radians(unaided.orientation().quaternion()) * RAD_TO_DEG;

        ShadowAhrsOutput {
            valid: true,
            aid_applied,
            pitch_aided_deg,
            roll_aided_deg,
            pitch_unaided_deg,
            roll_unaided_deg,
        }
    }
}

/// Advance the shadow aided filter with kinematics subtraction or bounded gyro-only hold.
fn step_aided_filter(
    aided: &mut AxisMahony,
    aid_status: &mut ShadowAhrsAidStatus,
    input: &ShadowAhrsInput,
    dt_s: f32,
) -> bool {
    let (aid_applied, aided_sample) = if input.observer_valid && !input.wheelslip {
        prepare_kinematics_aided_sample(
            aided.orientation(),
            input.sample,
            input.v_board_m_s,
            input.a_meas_board_m_s2,
            input.strength,
        )
    } else {
        (false, input.sample)
    };

    if aid_applied {
        aided.configure(input.gains.0, input.gains.1);
        aided.update(
            aided_sample,
            input.accel_smoothing,
            SHADOW_AHRS_CONFIDENCE_FALLOFF,
        );
        *aid_status = ShadowAhrsAidStatus::Aided;
        return true;
    }

    let aiding_enabled = input.strength.is_finite() && input.strength > 0.0;
    let next_hold = if aiding_enabled {
        match *aid_status {
            ShadowAhrsAidStatus::Aided if dt_s <= SHADOW_AHRS_GYRO_HOLD_MAX_S => Some(dt_s),
            ShadowAhrsAidStatus::GyroHold { elapsed_s }
                if elapsed_s + dt_s <= SHADOW_AHRS_GYRO_HOLD_MAX_S =>
            {
                Some(elapsed_s + dt_s)
            }
            ShadowAhrsAidStatus::Aided
            | ShadowAhrsAidStatus::GyroHold { .. }
            | ShadowAhrsAidStatus::Unaided => None,
        }
    } else {
        None
    };
    if let Some(elapsed_s) = next_hold {
        aided.configure(MahonyPitchGain::new(0.0), MahonyRollGain::new(0.0));
        aided.update(
            input.sample,
            input.accel_smoothing,
            SHADOW_AHRS_CONFIDENCE_FALLOFF,
        );
        *aid_status = ShadowAhrsAidStatus::GyroHold { elapsed_s };
    } else {
        aided.configure(input.gains.0, input.gains.1);
        aided.update(
            input.sample,
            input.accel_smoothing,
            SHADOW_AHRS_CONFIDENCE_FALLOFF,
        );
        *aid_status = ShadowAhrsAidStatus::Unaided;
    }
    false
}

/// Subtract estimated longitudinal and yaw-centripetal acceleration from `sample`
/// scaled by `strength` (`0.0..=1.0`), returning `(true, corrected)` when all
/// finiteness and specific-force gates (`0.55..=1.80 g`) pass, or `(false, sample)`
/// for bumpless unaided fallback.
#[cfg_attr(target_arch = "arm", inline(never))]
#[must_use]
pub(crate) fn prepare_kinematics_aided_sample(
    orientation: ImuOrientation,
    sample: ImuReadSample,
    v_board_m_s: f32,
    a_meas_board_m_s2: f32,
    strength: f32,
) -> (bool, ImuReadSample) {
    if !strength.is_finite() || strength <= 0.0 {
        return (false, sample);
    }
    let scale = strength.clamp(0.0, 1.0);
    let accel_g = sample.acceleration().map_axes(|x, y, z| {
        [
            x.acceleration().as_g(),
            y.acceleration().as_g(),
            z.acceleration().as_g(),
        ]
    });
    let norm_sq_g = accel_g[0] * accel_g[0] + accel_g[1] * accel_g[1] + accel_g[2] * accel_g[2];
    let norm_g = if norm_sq_g.is_finite() {
        vescpkg_rs::sqrt(norm_sq_g)
    } else {
        0.0
    };
    let omega_b = [
        sample.angular_rate().roll().as_radians_per_second(),
        sample.angular_rate().pitch().as_radians_per_second(),
        sample.angular_rate().yaw().as_radians_per_second(),
    ];
    let inputs_finite = crate::trail::all_finite(&accel_g)
        && crate::trail::all_finite(&omega_b)
        && crate::trail::all_finite(&[v_board_m_s, a_meas_board_m_s2]);

    if !inputs_finite || !(AID_ACCEL_NORM_MIN_G..=AID_ACCEL_NORM_MAX_G).contains(&norm_g) {
        return (false, sample);
    }

    let q_aided = orientation.quaternion();
    let forward_w = forward_tangent_world(q_aided);
    let omega_w = rotate_body_to_world(q_aided, omega_b);
    let v_vec_w = [
        v_board_m_s * forward_w[0],
        v_board_m_s * forward_w[1],
        v_board_m_s * forward_w[2],
    ];
    // Lateral carve centripetal acceleration depends only on world yaw turning horizontal velocity;
    // balance pitch motion about the axle is excluded (`cross3(omega_w, v_vec_w)` would otherwise inject
    // a fictitious vertical acceleration proportional to pitch rate * speed).
    let a_cent_w = [-omega_w[2] * v_vec_w[1], omega_w[2] * v_vec_w[0], 0.0];
    let a_kin_w = [
        a_meas_board_m_s2 * forward_w[0] + a_cent_w[0],
        a_meas_board_m_s2 * forward_w[1] + a_cent_w[1],
        a_meas_board_m_s2 * forward_w[2] + a_cent_w[2],
    ];
    let a_kin_b_mps2 = rotate_world_to_body(q_aided, a_kin_w);
    if !crate::trail::all_finite(&a_kin_b_mps2) {
        return (false, sample);
    }
    let a_kin_norm_sq = a_kin_b_mps2[0] * a_kin_b_mps2[0]
        + a_kin_b_mps2[1] * a_kin_b_mps2[1]
        + a_kin_b_mps2[2] * a_kin_b_mps2[2];
    if !a_kin_norm_sq.is_finite()
        || a_kin_norm_sq > AID_MAX_KINEMATIC_ACCEL_MPS2 * AID_MAX_KINEMATIC_ACCEL_MPS2
    {
        return (false, sample);
    }
    let inv_g = scale / GRAVITY_M_S2;
    let corr_accel_g = [
        accel_g[0] - a_kin_b_mps2[0] * inv_g,
        accel_g[1] - a_kin_b_mps2[1] * inv_g,
        accel_g[2] - a_kin_b_mps2[2] * inv_g,
    ];
    if !crate::trail::all_finite(&corr_accel_g) {
        return (false, sample);
    }
    let corr_norm_sq_g = corr_accel_g[0] * corr_accel_g[0]
        + corr_accel_g[1] * corr_accel_g[1]
        + corr_accel_g[2] * corr_accel_g[2];
    let corr_norm_g = if corr_norm_sq_g.is_finite() {
        vescpkg_rs::sqrt(corr_norm_sq_g)
    } else {
        0.0
    };
    if !(AID_ACCEL_NORM_MIN_G..=AID_ACCEL_NORM_MAX_G).contains(&corr_norm_g) {
        return (false, sample);
    }
    let corr_accel = ImuAcceleration::from_axes(
        ImuAccelerationX::new(AccelerationG::from_g(corr_accel_g[0])),
        ImuAccelerationY::new(AccelerationG::from_g(corr_accel_g[1])),
        ImuAccelerationZ::new(AccelerationG::from_g(corr_accel_g[2])),
    );
    (
        true,
        ImuReadSample::from_parts(
            corr_accel,
            sample.angular_rate(),
            sample.magnetic_field(),
            sample.period(),
        ),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use vescpkg_rs::prelude::{
        AngularVelocity, ImuAngularRate, ImuAngularRatePitch, ImuAngularRateRoll,
        ImuAngularRateYaw, ImuMagneticField, ImuMagneticFieldX, ImuMagneticFieldY,
        ImuMagneticFieldZ, ImuQuaternion, ImuQuaternionW, ImuQuaternionX, ImuQuaternionY,
        ImuQuaternionZ, MagneticFluxDensity, VescSeconds,
    };

    fn make_sample(accel_g: [f32; 3], gyro_rad_s: [f32; 3], dt_s: f32) -> ImuReadSample {
        ImuReadSample::from_parts(
            ImuAcceleration::from_axes(
                ImuAccelerationX::new(AccelerationG::from_g(accel_g[0])),
                ImuAccelerationY::new(AccelerationG::from_g(accel_g[1])),
                ImuAccelerationZ::new(AccelerationG::from_g(accel_g[2])),
            ),
            ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(gyro_rad_s[0])),
                ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(gyro_rad_s[1])),
                ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(gyro_rad_s[2])),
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
    fn aided_ahrs_holds_level_pitch_under_0_3g_longitudinal_accel_while_unaided_drifts() {
        let mut tracker = TrailShadowAhrs::new();
        let gains = (MahonyPitchGain::new(0.8), MahonyRollGain::new(0.8));
        let smoothing = Ratio::from_ratio_const(1.0);
        let dt_s = 0.002;
        let a_meas = 0.3 * GRAVITY_M_S2;

        // Board stays truly at 0 deg pitch while accelerating forward at +0.3 g.
        // Forward acceleration produces ax = -0.3 g in body coordinates.
        let mut out = ShadowAhrsOutput::default();
        for step in 0_u16..750 {
            let v = f32::from(step) * dt_s * a_meas;
            out = tracker.step(ShadowAhrsInput {
                eligible: true,
                active_orientation: ImuOrientation::identity(),
                gains,
                accel_smoothing: smoothing,
                sample: make_sample([-0.3, 0.0, 1.0], [0.0; 3], dt_s),
                observer_valid: true,
                wheelslip: false,
                v_board_m_s: v,
                a_meas_board_m_s2: a_meas,
                strength: 1.0,
            });
        }
        assert!(out.valid);
        assert!(out.aid_applied);
        assert!(out.pitch_aided_deg.abs() < 1.0);
        assert!(out.pitch_unaided_deg > 3.0);
    }

    #[test]
    fn aided_ahrs_holds_banked_roll_under_0_5g_steady_carve_while_unaided_washes_out() {
        let mut tracker = TrailShadowAhrs::new();
        let gains = (MahonyPitchGain::new(0.8), MahonyRollGain::new(0.8));
        let smoothing = Ratio::from_ratio_const(1.0);
        let dt_s = 0.002;
        let bank_rad = 0.5_f32.atan();
        let bank_deg = bank_rad.to_degrees();
        let half = 0.5 * bank_rad;
        let banked_orientation = ImuOrientation::from_quaternion(ImuQuaternion::from_components(
            ImuQuaternionW::new(half.cos()),
            ImuQuaternionX::new(half.sin()),
            ImuQuaternionY::new(0.0),
            ImuQuaternionZ::new(0.0),
        ));

        // Coordinated steady left turn at 5 m/s, 0.5 g lateral centripetal accel:
        // omega_w = [0, 0, 0.5*g/v] rotated into banked body frame.
        let v_m_s = 5.0;
        let omega_z_w = (0.5 * GRAVITY_M_S2) / v_m_s;
        let omega_b = rotate_world_to_body(banked_orientation.quaternion(), [0.0, 0.0, omega_z_w]);
        // Coordinated turn yields zero lateral body force and 1/cos(bank) = 1.118 g along +z_b.
        let f_z_g = 1.0 / bank_rad.cos();

        let mut out = ShadowAhrsOutput::default();
        for _ in 0..750 {
            out = tracker.step(ShadowAhrsInput {
                eligible: true,
                active_orientation: banked_orientation,
                gains,
                accel_smoothing: smoothing,
                sample: make_sample([0.0, 0.0, f_z_g], omega_b, dt_s),
                observer_valid: true,
                wheelslip: false,
                v_board_m_s: v_m_s,
                a_meas_board_m_s2: 0.0,
                strength: 1.0,
            });
        }
        assert!(out.valid);
        assert!(out.aid_applied);
        assert!((out.roll_aided_deg - bank_deg).abs() < 1.0);
        assert!(out.roll_unaided_deg < bank_deg - 4.0);
    }

    #[test]
    fn nonfinite_gyro_sample_skips_updates_without_poisoning_filters() {
        let mut tracker = TrailShadowAhrs::new();
        let gains = (MahonyPitchGain::new(0.8), MahonyRollGain::new(0.8));
        let smoothing = Ratio::from_ratio_const(1.0);
        let dt_s = 0.002;

        let valid = tracker.step(ShadowAhrsInput {
            eligible: true,
            active_orientation: ImuOrientation::identity(),
            gains,
            accel_smoothing: smoothing,
            sample: make_sample([0.0, 0.0, 1.0], [0.0; 3], dt_s),
            observer_valid: true,
            wheelslip: false,
            v_board_m_s: 0.0,
            a_meas_board_m_s2: 0.0,
            strength: 1.0,
        });
        assert!(valid.valid);

        let poisoned = tracker.step(ShadowAhrsInput {
            eligible: true,
            active_orientation: ImuOrientation::identity(),
            gains,
            accel_smoothing: smoothing,
            sample: make_sample([0.0, 0.0, 1.0], [0.0, f32::NAN, 0.0], dt_s),
            observer_valid: true,
            wheelslip: false,
            v_board_m_s: 0.0,
            a_meas_board_m_s2: 0.0,
            strength: 1.0,
        });
        assert!(!poisoned.valid);

        let recovered = tracker.step(ShadowAhrsInput {
            eligible: true,
            active_orientation: ImuOrientation::identity(),
            gains,
            accel_smoothing: smoothing,
            sample: make_sample([0.0, 0.0, 1.0], [0.0; 3], dt_s),
            observer_valid: true,
            wheelslip: false,
            v_board_m_s: 0.0,
            a_meas_board_m_s2: 0.0,
            strength: 1.0,
        });
        assert!(recovered.valid);
        assert!(recovered.pitch_aided_deg.is_finite());
        assert!(recovered.pitch_unaided_deg.is_finite());
    }

    #[test]
    fn straight_travel_with_nonzero_pitch_rate_does_not_inject_centripetal_bias() {
        let mut tracker = TrailShadowAhrs::new();
        let gains = (MahonyPitchGain::new(0.8), MahonyRollGain::new(0.8));
        let smoothing = Ratio::from_ratio_const(1.0);
        let dt_s = 0.002;
        let pitch_rad = 0.1_f32;
        let half = 0.5 * pitch_rad;
        let initial_orientation = ImuOrientation::from_quaternion(ImuQuaternion::from_components(
            ImuQuaternionW::new(half.cos()),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(half.sin()),
            ImuQuaternionZ::new(0.0),
        ));
        let accel_g = [-pitch_rad.sin(), 0.0, pitch_rad.cos()];
        let out = tracker.step(ShadowAhrsInput {
            eligible: true,
            active_orientation: initial_orientation,
            gains,
            accel_smoothing: smoothing,
            sample: make_sample(accel_g, [0.0, 2.0, 0.0], dt_s),
            observer_valid: true,
            wheelslip: false,
            v_board_m_s: 4.0,
            a_meas_board_m_s2: 0.0,
            strength: 1.0,
        });
        assert!(out.valid);
        assert!(out.aid_applied);
        assert!((out.pitch_aided_deg - out.pitch_unaided_deg).abs() < 0.05);
    }

    #[test]
    fn aided_orientation_reflects_primed_state_and_reset() {
        let mut tracker = TrailShadowAhrs::new();
        assert_eq!(tracker.aided_orientation(), None);

        let gains = (MahonyPitchGain::new(0.8), MahonyRollGain::new(0.8));
        let smoothing = Ratio::from_ratio_const(1.0);
        let out = tracker.step(ShadowAhrsInput {
            eligible: true,
            active_orientation: ImuOrientation::identity(),
            gains,
            accel_smoothing: smoothing,
            sample: make_sample([0.0, 0.0, 1.0], [0.0; 3], 0.002),
            observer_valid: true,
            wheelslip: false,
            v_board_m_s: 0.0,
            a_meas_board_m_s2: 0.0,
            strength: 1.0,
        });
        assert!(out.valid);
        assert!(tracker.aided_orientation().is_some());

        tracker.reset();
        assert_eq!(tracker.aided_orientation(), None);
    }

    #[test]
    fn strength_scales_kinematic_subtraction_and_zero_matches_unaided() {
        let sample = make_sample([-0.3, 0.0, 1.0], [0.0; 3], 0.002);
        let (applied_zero, zero_sample) = prepare_kinematics_aided_sample(
            ImuOrientation::identity(),
            sample,
            3.0,
            0.3 * GRAVITY_M_S2,
            0.0,
        );
        assert!(!applied_zero);
        assert_eq!(zero_sample, sample);

        let (applied_half, half_sample) = prepare_kinematics_aided_sample(
            ImuOrientation::identity(),
            sample,
            3.0,
            0.3 * GRAVITY_M_S2,
            0.5,
        );
        assert!(applied_half);
        let ax_half = half_sample
            .acceleration()
            .map_axes(|x, _, _| x.acceleration().as_g());
        assert!((ax_half - (-0.15)).abs() < 1e-4, "ax_half={ax_half}");

        let (applied_full, full_sample) = prepare_kinematics_aided_sample(
            ImuOrientation::identity(),
            sample,
            3.0,
            0.3 * GRAVITY_M_S2,
            1.0,
        );
        assert!(applied_full);
        let ax_full = full_sample
            .acceleration()
            .map_axes(|x, _, _| x.acceleration().as_g());
        assert!(ax_full.abs() < 1e-4, "ax_full={ax_full}");
    }

    #[test]
    fn kinematic_subtraction_rejects_wheelspin_spike_and_invalid_post_norm() {
        let level_sample = make_sample([0.0, 0.0, 1.0], [0.0; 3], 0.002);

        // Unchecked wheelspin acceleration spike (25 m/s^2 > 1.5 g) must fall back unaided.
        let (applied_spin, out_spin) = prepare_kinematics_aided_sample(
            ImuOrientation::identity(),
            level_sample,
            4.0,
            25.0,
            1.0,
        );
        assert!(!applied_spin);
        assert_eq!(out_spin, level_sample);

        // Even at half strength, an extreme wheelspin spike (> 1.5 g) must be rejected.
        let (applied_spin_half, out_spin_half) = prepare_kinematics_aided_sample(
            ImuOrientation::identity(),
            level_sample,
            4.0,
            25.0,
            0.5,
        );
        assert!(!applied_spin_half);
        assert_eq!(out_spin_half, level_sample);

        // Post-subtraction norm blow-up: ax = +0.9 g, az = 0.6 g (pre-norm ~1.08 g in gate),
        // subtracting a_meas = +12.0 m/s^2 (~1.22 g) along forward (-x) drives |corr| > 1.80 g.
        let skewed_sample = make_sample([0.9, 0.0, 0.6], [0.0; 3], 0.002);
        let (applied_blowup, out_blowup) = prepare_kinematics_aided_sample(
            ImuOrientation::identity(),
            skewed_sample,
            3.0,
            12.0,
            1.0,
        );
        assert!(!applied_blowup);
        assert_eq!(out_blowup, skewed_sample);

        // Post-subtraction norm collapse: ax = -0.6 g, az = 0.4 g (pre-norm ~0.72 g in gate),
        // subtracting a_meas = +6.0 m/s^2 (~0.61 g) collapses |corr| to ~0.4 g (< 0.55 g).
        let collapse_sample = make_sample([-0.6, 0.0, 0.4], [0.0; 3], 0.002);
        let (applied_collapse, out_collapse) = prepare_kinematics_aided_sample(
            ImuOrientation::identity(),
            collapse_sample,
            2.0,
            6.0,
            1.0,
        );
        assert!(!applied_collapse);
        assert_eq!(out_collapse, collapse_sample);

        // Zero aiding strength on shadow AHRS must not expose a KinematicsAidedOrientation.
        let mut shadow = TrailShadowAhrs::new();
        let gains = (MahonyPitchGain::new(0.8), MahonyRollGain::new(0.8));
        let out = shadow.step(ShadowAhrsInput {
            eligible: true,
            active_orientation: ImuOrientation::identity(),
            gains,
            accel_smoothing: Ratio::from_ratio_const(1.0),
            sample: level_sample,
            observer_valid: true,
            wheelslip: false,
            v_board_m_s: 2.0,
            a_meas_board_m_s2: 1.0,
            strength: 0.0,
        });
        assert!(out.valid);
        assert!(!out.aid_applied);
        assert_eq!(shadow.aided_orientation(), None);
    }

    #[test]
    fn shadow_ahrs_uses_bounded_gyro_hold_during_wheelslip_then_withholds_aided_orientation() {
        let level_sample = make_sample([0.0, 0.0, 1.0], [0.0; 3], 0.002);
        let gains = (MahonyPitchGain::new(0.8), MahonyRollGain::new(0.8));

        // Once validly aided, wheelslip enters bounded gyro-hold (keeping level pitch without
        // accel washout and exposing aided_orientation) until > 1.0 s elapses, then drops to None.
        let mut slip_shadow = TrailShadowAhrs::new();
        let _ = slip_shadow.step(ShadowAhrsInput {
            eligible: true,
            active_orientation: ImuOrientation::identity(),
            gains,
            accel_smoothing: Ratio::from_ratio_const(1.0),
            sample: level_sample,
            observer_valid: true,
            wheelslip: false,
            v_board_m_s: 2.0,
            a_meas_board_m_s2: 0.0,
            strength: 1.0,
        });
        assert!(slip_shadow.aided_orientation().is_some());

        let tilted_raw = make_sample([-0.3, 0.0, 1.0], [0.0; 3], 0.01);
        for _ in 0..50 {
            let hold_out = slip_shadow.step(ShadowAhrsInput {
                eligible: true,
                active_orientation: ImuOrientation::identity(),
                gains,
                accel_smoothing: Ratio::from_ratio_const(1.0),
                sample: tilted_raw,
                observer_valid: true,
                wheelslip: true,
                v_board_m_s: 2.0,
                a_meas_board_m_s2: 0.0,
                strength: 1.0,
            });
            assert!(!hold_out.aid_applied);
            assert!(
                hold_out.pitch_aided_deg.abs() < 0.05,
                "gyro hold must resist raw accel washout, got {}",
                hold_out.pitch_aided_deg
            );
            assert!(slip_shadow.aided_orientation().is_some());
        }
        // Exceeding 1.0 s hold drops back to unaided and withholds KinematicsAidedOrientation.
        for _ in 0..60 {
            let _ = slip_shadow.step(ShadowAhrsInput {
                eligible: true,
                active_orientation: ImuOrientation::identity(),
                gains,
                accel_smoothing: Ratio::from_ratio_const(1.0),
                sample: tilted_raw,
                observer_valid: true,
                wheelslip: true,
                v_board_m_s: 2.0,
                a_meas_board_m_s2: 0.0,
                strength: 1.0,
            });
        }
        assert_eq!(slip_shadow.aided_orientation(), None);
    }

    #[test]
    fn shadow_ahrs_clears_hold_on_zero_strength_and_resets_on_nonfinite_imu() {
        let level_sample = make_sample([0.0, 0.0, 1.0], [0.0; 3], 0.002);
        let gains = (MahonyPitchGain::new(0.8), MahonyRollGain::new(0.8));

        // Explicitly setting strength = 0.0 after an aided tick must drop immediately to Unaided
        // (no gyro hold), and a non-finite IMU sample must reset shadow state across the gap.
        let mut zero_strength = TrailShadowAhrs::new();
        let _ = zero_strength.step(ShadowAhrsInput {
            eligible: true,
            active_orientation: ImuOrientation::identity(),
            gains,
            accel_smoothing: Ratio::from_ratio_const(1.0),
            sample: level_sample,
            observer_valid: true,
            wheelslip: false,
            v_board_m_s: 2.0,
            a_meas_board_m_s2: 0.0,
            strength: 1.0,
        });
        assert!(zero_strength.aided_orientation().is_some());
        let _ = zero_strength.step(ShadowAhrsInput {
            eligible: true,
            active_orientation: ImuOrientation::identity(),
            gains,
            accel_smoothing: Ratio::from_ratio_const(1.0),
            sample: level_sample,
            observer_valid: true,
            wheelslip: false,
            v_board_m_s: 2.0,
            a_meas_board_m_s2: 0.0,
            strength: 0.0,
        });
        assert_eq!(zero_strength.aided_orientation(), None);

        let _ = zero_strength.step(ShadowAhrsInput {
            eligible: true,
            active_orientation: ImuOrientation::identity(),
            gains,
            accel_smoothing: Ratio::from_ratio_const(1.0),
            sample: level_sample,
            observer_valid: true,
            wheelslip: false,
            v_board_m_s: 2.0,
            a_meas_board_m_s2: 0.0,
            strength: 1.0,
        });
        assert!(zero_strength.aided_orientation().is_some());
        let nan_sample = make_sample([f32::NAN, 0.0, 1.0], [0.0; 3], 0.002);
        let _ = zero_strength.step(ShadowAhrsInput {
            eligible: true,
            active_orientation: ImuOrientation::identity(),
            gains,
            accel_smoothing: Ratio::from_ratio_const(1.0),
            sample: nan_sample,
            observer_valid: true,
            wheelslip: false,
            v_board_m_s: 2.0,
            a_meas_board_m_s2: 0.0,
            strength: 1.0,
        });
        assert_eq!(zero_strength.aided_orientation(), None);
    }
}
