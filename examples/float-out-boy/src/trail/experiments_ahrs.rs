//! Read-only kinematics-aided shadow `AxisMahony` AHRS experiment.
//!
//! Runs two completely isolated `AxisMahony` trackers (unaided raw vs. kinematics-aided)
//! seeded from active `balance_filter` state so real-world longitudinal and centripetal
//! tilt washout can be quantified in CSV without touching active balance control.

use crate::trail::physics::{
    BoardSpeed, BodyAccelG, BodyGyroRadS, GRAVITY_M_S2, forward_tangent_world,
};
use crate::trail::{Acceleration, Angle};
use vescpkg_rs::prelude::{AxisMahony, Ratio};
use vescpkg_rs::{ImuOrientation, ImuReadSample, MahonyPitchGain, MahonyRollGain};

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

pub use crate::trail::math::KinematicsAidedOrientation;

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
                Some(KinematicsAidedOrientation::new(filter.orientation()))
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
    /// Gyro-compensated longitudinal board speed.
    pub v_board: BoardSpeed,
    /// Observer-filtered longitudinal acceleration.
    pub a_meas_board: Acceleration,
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
    /// Aided Mahony pitch.
    pub pitch_aided: Angle,
    /// Aided Mahony roll.
    pub roll_aided: Angle,
    /// Unaided shadow Mahony pitch.
    pub pitch_unaided: Angle,
    /// Unaided shadow Mahony roll.
    pub roll_unaided: Angle,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum ShadowAhrsAidStatus {
    /// No kinematics-aided update has applied yet, or unaided before aiding started.
    #[default]
    Unaided,
    /// Gyro-only hold expired while aiding was enabled and unaided raw accel updates resumed.
    UnaidedTimedOut,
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

    /// Independent gravity reference before this tick's wheel correction.
    pub(crate) fn unaided_orientation(&self) -> Option<ImuOrientation> {
        match &self.state {
            ShadowAhrsState::Primed { unaided, .. } => Some(unaided.orientation()),
            ShadowAhrsState::Unprimed => None,
        }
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
            } => Some(KinematicsAidedOrientation::new(aided.orientation())),
            ShadowAhrsState::Primed {
                aid_status: ShadowAhrsAidStatus::Unaided | ShadowAhrsAidStatus::UnaidedTimedOut,
                ..
            }
            | ShadowAhrsState::Unprimed => None,
        }
    }

    /// Return whether kinematics aiding fell back to unaided updates because `GyroHold` timed out.
    #[must_use]
    pub const fn timed_out(&self) -> bool {
        match &self.state {
            ShadowAhrsState::Primed {
                aid_status: ShadowAhrsAidStatus::UnaidedTimedOut,
                ..
            } => true,
            ShadowAhrsState::Primed {
                aid_status:
                    ShadowAhrsAidStatus::Unaided
                    | ShadowAhrsAidStatus::Aided
                    | ShadowAhrsAidStatus::GyroHold { .. },
                ..
            }
            | ShadowAhrsState::Unprimed => false,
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
        let accel_ok = BodyAccelG::from_imu(input.sample.acceleration()).is_finite();
        let gyro_ok = BodyGyroRadS::from_imu(input.sample.angular_rate()).is_finite();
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
                if input.active_orientation.quaternion().normalized().is_none() {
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

        ShadowAhrsOutput {
            valid: true,
            aid_applied,
            pitch_aided: aided.pitch(),
            roll_aided: aided.orientation().roll(),
            pitch_unaided: unaided.pitch(),
            roll_unaided: unaided.orientation().roll(),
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
            input.v_board,
            input.a_meas_board,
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
            | ShadowAhrsAidStatus::Unaided
            | ShadowAhrsAidStatus::UnaidedTimedOut => None,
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
        let transitioned_from_aided = aiding_enabled
            && match *aid_status {
                ShadowAhrsAidStatus::Aided
                | ShadowAhrsAidStatus::GyroHold { .. }
                | ShadowAhrsAidStatus::UnaidedTimedOut => true,
                ShadowAhrsAidStatus::Unaided => false,
            };
        aided.configure(input.gains.0, input.gains.1);
        aided.update(
            input.sample,
            input.accel_smoothing,
            SHADOW_AHRS_CONFIDENCE_FALLOFF,
        );
        *aid_status = if transitioned_from_aided {
            ShadowAhrsAidStatus::UnaidedTimedOut
        } else {
            ShadowAhrsAidStatus::Unaided
        };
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
    v_board: BoardSpeed,
    a_meas_board: Acceleration,
    strength: f32,
) -> (bool, ImuReadSample) {
    if !strength.is_finite() || strength <= 0.0 {
        return (false, sample);
    }
    let scale = strength.clamp(0.0, 1.0);
    let accel_g = BodyAccelG::from_imu(sample.acceleration());
    let omega_b = BodyGyroRadS::from_imu(sample.angular_rate());
    let Some(norm_g) = accel_g.norm_g() else {
        return (false, sample);
    };
    let inputs_finite = omega_b.is_finite() && v_board.is_finite() && a_meas_board.is_finite();

    if !inputs_finite || !(AID_ACCEL_NORM_MIN_G..=AID_ACCEL_NORM_MAX_G).contains(&norm_g.as_g()) {
        return (false, sample);
    }

    let q_aided = orientation.quaternion();
    let forward_w = forward_tangent_world(q_aided);
    let omega_w = omega_b.rotate_to_world(q_aided);
    let v_vec_w = forward_w.scale_speed(v_board);
    // Lateral carve centripetal acceleration depends only on world yaw turning horizontal velocity;
    // balance pitch motion about the axle is excluded (`cross3(omega_w, v_vec_w)` would otherwise inject
    // a fictitious vertical acceleration proportional to pitch rate * speed).
    let a_cent_w = v_vec_w.yaw_centripetal_accel(omega_w);
    let a_kin_w = forward_w.scale_accel(a_meas_board).add(a_cent_w);
    let a_kin_b = a_kin_w.rotate_to_body(q_aided);
    if !a_kin_b.is_finite() {
        return (false, sample);
    }
    let a_kin_norm_sq = a_kin_b.norm_sq();
    if !a_kin_norm_sq.is_finite()
        || a_kin_norm_sq > AID_MAX_KINEMATIC_ACCEL_MPS2 * AID_MAX_KINEMATIC_ACCEL_MPS2
    {
        return (false, sample);
    }
    let corr_accel_g = accel_g.sub(a_kin_b.scaled_to_g(scale));
    let Some(corr_norm_g) = corr_accel_g.norm_g() else {
        return (false, sample);
    };
    if !(AID_ACCEL_NORM_MIN_G..=AID_ACCEL_NORM_MAX_G).contains(&corr_norm_g.as_g()) {
        return (false, sample);
    }
    (
        true,
        ImuReadSample::from_parts(
            corr_accel_g.to_imu(),
            sample.angular_rate(),
            sample.magnetic_field(),
            sample.period(),
        ),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trail::physics::WorldGyroRadS;
    use vescpkg_rs::prelude::{AccelerationG, AngularVelocity, VescSeconds};
    use vescpkg_rs::{
        ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ, ImuAngularRate,
        ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw, ImuMagneticField,
        ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ, ImuQuaternion, ImuQuaternionW,
        ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ, MagneticFluxDensity,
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
                v_board: BoardSpeed::from_meters_per_second(v),
                a_meas_board: Acceleration::from_meters_per_second_squared(a_meas),
                strength: 1.0,
            });
        }
        assert!(out.valid);
        assert!(out.aid_applied);
        assert!(out.pitch_aided.as_degrees().abs() < 1.0);
        assert!(out.pitch_unaided.as_degrees() > 3.0);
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
        let omega_b = WorldGyroRadS::new([0.0, 0.0, omega_z_w])
            .rotate_to_body(banked_orientation.quaternion())
            .as_array();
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
                v_board: BoardSpeed::from_meters_per_second(v_m_s),
                a_meas_board: Acceleration::ZERO,
                strength: 1.0,
            });
        }
        assert!(out.valid);
        assert!(out.aid_applied);
        assert!((out.roll_aided.as_degrees() - bank_deg).abs() < 1.0);
        assert!(out.roll_unaided.as_degrees() < bank_deg - 4.0);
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
            v_board: BoardSpeed::ZERO,
            a_meas_board: Acceleration::ZERO,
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
            v_board: BoardSpeed::ZERO,
            a_meas_board: Acceleration::ZERO,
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
            v_board: BoardSpeed::ZERO,
            a_meas_board: Acceleration::ZERO,
            strength: 1.0,
        });
        assert!(recovered.valid);
        assert!(recovered.pitch_aided.as_degrees().is_finite());
        assert!(recovered.pitch_unaided.as_degrees().is_finite());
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
            v_board: BoardSpeed::from_meters_per_second(4.0),
            a_meas_board: Acceleration::ZERO,
            strength: 1.0,
        });
        assert!(out.valid);
        assert!(out.aid_applied);
        assert!((out.pitch_aided.as_degrees() - out.pitch_unaided.as_degrees()).abs() < 0.05);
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
            v_board: BoardSpeed::ZERO,
            a_meas_board: Acceleration::ZERO,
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
            BoardSpeed::from_meters_per_second(3.0),
            Acceleration::from_meters_per_second_squared(0.3 * GRAVITY_M_S2),
            0.0,
        );
        assert!(!applied_zero);
        assert_eq!(zero_sample, sample);

        let (applied_half, half_sample) = prepare_kinematics_aided_sample(
            ImuOrientation::identity(),
            sample,
            BoardSpeed::from_meters_per_second(3.0),
            Acceleration::from_meters_per_second_squared(0.3 * GRAVITY_M_S2),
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
            BoardSpeed::from_meters_per_second(3.0),
            Acceleration::from_meters_per_second_squared(0.3 * GRAVITY_M_S2),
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
            BoardSpeed::from_meters_per_second(4.0),
            Acceleration::from_meters_per_second_squared(25.0),
            1.0,
        );
        assert!(!applied_spin);
        assert_eq!(out_spin, level_sample);

        // Even at half strength, an extreme wheelspin spike (> 1.5 g) must be rejected.
        let (applied_spin_half, out_spin_half) = prepare_kinematics_aided_sample(
            ImuOrientation::identity(),
            level_sample,
            BoardSpeed::from_meters_per_second(4.0),
            Acceleration::from_meters_per_second_squared(25.0),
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
            BoardSpeed::from_meters_per_second(3.0),
            Acceleration::from_meters_per_second_squared(12.0),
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
            BoardSpeed::from_meters_per_second(2.0),
            Acceleration::from_meters_per_second_squared(6.0),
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
            v_board: BoardSpeed::from_meters_per_second(2.0),
            a_meas_board: Acceleration::from_meters_per_second_squared(1.0),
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
            v_board: BoardSpeed::from_meters_per_second(2.0),
            a_meas_board: Acceleration::ZERO,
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
                v_board: BoardSpeed::from_meters_per_second(2.0),
                a_meas_board: Acceleration::ZERO,
                strength: 1.0,
            });
            assert!(!hold_out.aid_applied);
            assert!(
                hold_out.pitch_aided.as_degrees().abs() < 0.05,
                "gyro hold must resist raw accel washout, got {}",
                hold_out.pitch_aided.as_degrees()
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
                v_board: BoardSpeed::from_meters_per_second(2.0),
                a_meas_board: Acceleration::ZERO,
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
            v_board: BoardSpeed::from_meters_per_second(2.0),
            a_meas_board: Acceleration::ZERO,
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
            v_board: BoardSpeed::from_meters_per_second(2.0),
            a_meas_board: Acceleration::ZERO,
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
            v_board: BoardSpeed::from_meters_per_second(2.0),
            a_meas_board: Acceleration::ZERO,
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
            v_board: BoardSpeed::from_meters_per_second(2.0),
            a_meas_board: Acceleration::ZERO,
            strength: 1.0,
        });
        assert_eq!(zero_strength.aided_orientation(), None);
    }
}
