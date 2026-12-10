//! 620 Hz IMU experiments and shared sensing primitives: free-fall/landing shock, model-free slip, and curvature proxy.
//!
//! [`TrailImuExperiments`] is strictly observational and never influences balance filtering,
//! setpoints, motor current targets, or fault limits. Shared helpers [`TrailImuFastLatch`]
//! and [`accel_norm_and_fz_world`] also feed [`crate::trail::TrailLandingDetector`], whose
//! touchdown multiplier adjusts active pitch-rate damping.

pub use crate::trail::physics::GRAVITY_M_S2;
use crate::trail::physics::{
    BoardSpeed, BodyAccelG, BodyAccelMps2, BodyGyroRadS, BodyLeverArmM, WorldAccelMps2,
    accel_norm_and_fz_world, forward_tangent_accel,
};
use crate::trail::{Acceleration, AccelerationG, DirectionalMotorCurrent, VescSeconds};
use vescpkg_rs::{ImuOrientation, ImuReadSample};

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
        v_board: BoardSpeed,
        held_dir: f32,
        i_q_meas: DirectionalMotorCurrent,
    ) -> Option<f32> {
        let i_q_meas_a = i_q_meas.current().as_amps();
        if !v_board.is_finite() || !i_q_meas_a.is_finite() || i_q_meas_a.abs() < SLIP_DRIVE_MIN_IQ_A
        {
            return None;
        }
        let v_mps = v_board.as_meters_per_second();
        let v_abs = v_mps.abs();
        if v_abs >= SLIP_DRIVE_MIN_INSTANT_SPEED_M_S && v_mps * i_q_meas_a < 0.0 {
            return None;
        }
        if v_abs < SLIP_DRIVE_HELD_DIR_SPEED_M_S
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

pub use crate::trail::math::{ImuOrientationSource, LatchedLandingInterval};

/// Minimum board speed (`m/s`) required before [`TrailImuExperiments`] marks curvature valid.
const CURVATURE_MIN_SPEED_M_S: f32 = 1.5;
/// Maximum longitudinal acceleration magnitude (`m/s^2`) for quasi-steady curvature validity.
const CURVATURE_MAX_LON_ACCEL_M_S2: f32 = 1.0;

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
        let accel_g = BodyAccelG::from_imu(sample.acceleration());
        let Some((norm_g, f_z_w)) = accel_norm_and_fz_world(accel_g, orientation) else {
            return;
        };
        let dt_raw = sample.period().as_seconds();
        let dt_s = if dt_raw.is_finite() && dt_raw > 0.0 {
            dt_raw.clamp(1.0e-4, 0.2)
        } else {
            1.0 / 620.0
        };
        let is_low_g = norm_g.as_g() < crate::trail::landing::DEFAULT_AIR_ACCEL_NORM_THRESH_G;

        match &mut self.state {
            FastLatchState::Sampled(latched) => {
                latched.accel_norm_min = latched.accel_norm_min.min(norm_g);
                latched.f_z_world_max = latched.f_z_world_max.max(f_z_w);
                if (latched.had_non_low_g || !is_low_g)
                    && latched.max_contiguous_low_g_s >= crate::trail::landing::DEFAULT_AIR_DWELL_S
                {
                    latched.post_self_arm_f_z_max = latched.post_self_arm_f_z_max.max(f_z_w);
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
                    latched.post_leading_f_z_max = latched.post_leading_f_z_max.max(f_z_w);
                    latched.trailing_low_g_s = 0.0;
                }
            }
            FastLatchState::Empty => {
                let low_dt = if is_low_g { dt_s } else { 0.0 };
                self.state = FastLatchState::Sampled(LatchedLandingInterval {
                    accel_norm_min: norm_g,
                    f_z_world_max: f_z_w,
                    leading_low_g_s: low_dt,
                    had_non_low_g: !is_low_g,
                    trailing_low_g_s: low_dt,
                    max_contiguous_low_g_s: low_dt,
                    post_leading_f_z_max: if is_low_g {
                        Acceleration::NEG_INFINITY
                    } else {
                        f_z_w
                    },
                    post_self_arm_f_z_max: Acceleration::NEG_INFINITY,
                });
            }
        }
    }

    /// Take latched `(accel_norm_min, f_z_world_max)` and reset for the next interval.
    pub fn take(&mut self) -> Option<(AccelerationG, Acceleration)> {
        let out = self.peek()?;
        self.reset();
        Some(out)
    }

    /// Borrow latched `(accel_norm_min, f_z_world_max)` without clearing it.
    #[must_use]
    pub const fn peek(&self) -> Option<(AccelerationG, Acceleration)> {
        match self.state {
            FastLatchState::Empty => None,
            FastLatchState::Sampled(latched) => {
                Some((latched.accel_norm_min, latched.f_z_world_max))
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
    /// Measured tick period (`> 0.0 s`).
    pub dt: VescSeconds,
    /// True when shadow IMU experiments should track active riding kinematics.
    pub eligible: bool,
    /// AHRS attitude source (`Aided` required for validated `slip_imu` output; `Unaided` still
    /// computes `accel_norm`, `f_z_world`, and observational telemetry).
    pub orientation: ImuOrientationSource,
    /// Raw accelerometer axes in body frame (`g`).
    pub accel: BodyAccelG,
    /// Gyroscope angular rates in body frame (`rad/s`).
    pub gyro: BodyGyroRadS,
    /// Gyro-compensated board speed `v_board` (`+` forward).
    pub v_board: BoardSpeed,
    /// Observer-filtered longitudinal wheel acceleration `a_meas_board`.
    pub a_meas_board: Acceleration,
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
    /// Defaults to [`BodyLeverArmM::ZERO`] when unconfigured; while zero, high yaw-rate turns or
    /// stationary pivots induce a centripetal lever-arm term `omega_z^2 * rho_x` in
    /// `a_tangent_raw` and `slip_imu_mps2` rather than masking low-speed slip.
    pub rho_body: BodyLeverArmM,
}

/// Observational signals emitted by [`TrailImuExperiments::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ImuExperimentsOutput {
    /// True when `accel_norm` and `f_z_world` are finite and valid.
    pub valid: bool,
    /// True when speed and quasi-steady longitudinal accel gates hold for `curvature_grad_rate`.
    pub curvature_valid: bool,
    /// Specific force magnitude `||f_b|| / g` (`g`, `0.0` in free fall, `~1.0` at rest).
    pub accel_norm: AccelerationG,
    /// World vertical specific force component `(R_bw * f_b)_z` (`m/s^2`, `~9.80665` at level).
    pub f_z_world: Acceleration,
    /// Matched-filtered IMU rolling tangent linear acceleration (`m/s^2`).
    pub a_tangent_filt: Acceleration,
    /// Model-free slip discrepancy `a_tangent_filt - a_meas_board` (`m/s^2`) for telemetry.
    ///
    /// Intentionally remains unmasked at low speed and nonzero yaw rate so stationary mud spin
    /// and carving slip stay observable; requires `rho_body` to cancel yaw lever-arm forces.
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
        prev_gyro: BodyGyroRadS,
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
        let dt_s = input.dt.as_seconds();
        let inputs_ok = crate::trail::all_finite(&[
            dt_s,
            input.observer_tau_s,
            input.v_board.as_meters_per_second(),
            input.a_meas_board.as_meters_per_second_squared(),
        ]) && dt_s > 0.0
            && input.observer_tau_s > 0.0
            && input.gyro.is_finite()
            && input.rho_body.is_finite();

        let orientation = input.orientation.as_imu_orientation();
        let Some((accel_norm, f_z_world)) = accel_norm_and_fz_world(input.accel, orientation)
        else {
            self.reset();
            return ImuExperimentsOutput::default();
        };

        if !inputs_ok || !input.eligible {
            self.reset();
            return ImuExperimentsOutput {
                valid: true,
                curvature_valid: false,
                accel_norm,
                f_z_world,
                a_tangent_filt: Acceleration::ZERO,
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
        let a_tangent_filt =
            self.update_tangent_filter(&input, forward_tangent_accel(a_b), is_aided);

        let slip_imu_mps2 = if input.observer_valid {
            (a_tangent_filt - input.a_meas_board).as_meters_per_second_squared()
        } else {
            0.0
        };
        let slip_imu = if input.observer_valid && is_aided {
            LongitudinalSlip::try_new(slip_imu_mps2)
        } else {
            None
        };

        let curvature_speed_floor = input.min_speed_m_s.max(CURVATURE_MIN_SPEED_M_S);
        let speed_abs = input.v_board.abs().as_meters_per_second();
        let curvature_valid = !input.wheelslip
            && input.observer_valid
            && speed_abs >= curvature_speed_floor
            && input.a_meas_board.abs().as_meters_per_second_squared()
                <= CURVATURE_MAX_LON_ACCEL_M_S2;
        let curvature_grad_rate = (f_z_world.as_meters_per_second_squared() - GRAVITY_M_S2)
            / speed_abs.max(curvature_speed_floor);

        ImuExperimentsOutput {
            valid: true,
            curvature_valid,
            accel_norm,
            f_z_world,
            a_tangent_filt,
            slip_imu_mps2,
            slip_imu,
            curvature_grad_rate,
        }
    }

    fn update_tangent_filter(
        &mut self,
        input: &ImuExperimentsInput,
        a_tangent_raw: Acceleration,
        is_aided: bool,
    ) -> Acceleration {
        let dt_s = input.dt.as_seconds();
        match &mut self.state {
            ImuExperimentFilterState::Primed {
                a_tangent_filt_m_s2,
                prev_gyro,
                ..
            } => {
                if input.observer_valid {
                    crate::trail::lpf_step(
                        a_tangent_filt_m_s2,
                        a_tangent_raw.as_meters_per_second_squared(),
                        dt_s,
                        input.observer_tau_s,
                    );
                } else {
                    *a_tangent_filt_m_s2 = input.a_meas_board.as_meters_per_second_squared();
                }
                *prev_gyro = input.gyro;
                Acceleration::from_meters_per_second_squared(*a_tangent_filt_m_s2)
            }
            ImuExperimentFilterState::Unprimed => {
                let mut init = input.a_meas_board.as_meters_per_second_squared();
                if input.observer_valid {
                    crate::trail::lpf_step(
                        &mut init,
                        a_tangent_raw.as_meters_per_second_squared(),
                        dt_s,
                        input.observer_tau_s,
                    );
                }
                self.state = ImuExperimentFilterState::Primed {
                    a_tangent_filt_m_s2: init,
                    prev_gyro: input.gyro,
                    aided: is_aided,
                };
                Acceleration::from_meters_per_second_squared(init)
            }
        }
    }
}

fn body_linear_accel_at_axle(
    input: &ImuExperimentsInput,
    state: ImuExperimentFilterState,
) -> BodyAccelMps2 {
    // Body linear acceleration at the IMU: `a_b = f_b - R_bw^T * [0, 0, g]`.
    let q = input.orientation.as_imu_orientation().quaternion();
    let f_b = input.accel.to_mps2();
    let g_b = WorldAccelMps2::GRAVITY.rotate_to_body(q);
    let mut a_b = f_b.sub(g_b);

    // Subtract `alpha x rho + omega x (omega x rho)` when IMU offset `rho` (axle -> IMU) is known.
    // When `rho_body == BodyLeverArmM::ZERO`, rotational lever-arm acceleration remains in `a_b`
    // (e.g., `omega_z^2 * rho_x` during a stationary yaw pivot).
    if input.rho_body.is_nonzero() {
        let omega_x_omega_x_rho = input.rho_body.centripetal_accel(input.gyro);
        let alpha_x_rho = match state {
            ImuExperimentFilterState::Primed { prev_gyro, .. } => input
                .rho_body
                .tangential_accel(input.gyro.sub(prev_gyro), input.dt),
            ImuExperimentFilterState::Unprimed => BodyAccelMps2::ZERO,
        };
        a_b = a_b.sub(alpha_x_rho).sub(omega_x_omega_x_rho);
    }
    a_b
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trail::{
        AngularVelocity, Current, KinematicsAidedOrientation, LongitudinalLoadObserver,
        ObserverInput, Speed, TorqueConstant, TrailConfigV1, VehicleSpeed,
    };
    use vescpkg_rs::{
        ImuQuaternion, ImuQuaternionW, ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ,
    };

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
        let (norm_min, f_z_max) = latch.take().expect("latched extrema");
        assert_f32_eq!(norm_min.as_g(), 0.0);
        assert!((f_z_max.as_meters_per_second_squared() - 2.4 * GRAVITY_M_S2).abs() < 1.0e-3);

        let free_fall = tracker.step(ImuExperimentsInput {
            dt: VescSeconds::from_seconds(0.002),
            eligible: true,
            orientation: ImuOrientationSource::Unaided(orientation),
            accel: BodyAccelG::ZERO,
            gyro: BodyGyroRadS::ZERO,
            v_board: BoardSpeed::from_meters_per_second(4.0),
            a_meas_board: Acceleration::ZERO,
            observer_valid: true,
            wheelslip: false,
            observer_tau_s: TrailConfigV1::DEFAULT.observer_tau_s,
            min_speed_m_s: TrailConfigV1::DEFAULT.min_speed_m_s,
            rho_body: BodyLeverArmM::ZERO,
        });
        assert!(free_fall.valid);
        assert_f32_eq!(free_fall.accel_norm.as_g(), 0.0);
        assert_f32_eq!(free_fall.f_z_world.as_meters_per_second_squared(), 0.0);
    }

    #[test]
    fn steady_flat_and_concave_ramp_match_si_units_and_curvature_proxy() {
        let mut observer = LongitudinalLoadObserver::new();
        let mut tracker = TrailImuExperiments::new();
        let cfg = TrailConfigV1::DEFAULT;

        // 1) Steady flat cruise at 4.0 m/s, 15 deg nose-up pitch (static rotated gravity).
        let pitch_rad = 15.0_f32.to_radians();
        let orientation = pitch_up_orientation(pitch_rad);
        let steady_accel = BodyAccelG::new([-pitch_rad.sin(), 0.0, pitch_rad.cos()]);
        let mut out = ImuExperimentsOutput::default();
        for _ in 0..80 {
            let obs = observer.step(
                &cfg,
                ObserverInput {
                    dt: VescSeconds::from_seconds(0.002),
                    eligible: true,
                    wheelslip: false,
                    v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
                    gyro_axle: AngularVelocity::ZERO,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(3.0)),
                    torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                    wheel_radius: crate::trail::WheelRadius::DEFAULT,
                },
            );
            out = tracker.step(ImuExperimentsInput {
                dt: VescSeconds::from_seconds(0.002),
                eligible: true,
                orientation: ImuOrientationSource::Aided(
                    KinematicsAidedOrientation::from_active_aided(orientation),
                ),
                accel: steady_accel,
                gyro: BodyGyroRadS::ZERO,
                v_board: obs.v_board,
                a_meas_board: obs.a_meas_board,
                observer_valid: obs.is_primed(),
                wheelslip: false,
                observer_tau_s: cfg.observer_tau_s,
                min_speed_m_s: cfg.min_speed_m_s,
                rho_body: BodyLeverArmM::ZERO,
            });
        }
        assert!((out.accel_norm.as_g() - 1.0).abs() < 1.0e-5);
        assert!((out.f_z_world.as_meters_per_second_squared() - GRAVITY_M_S2).abs() < 1.0e-4);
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
                    dt: VescSeconds::from_seconds(0.002),
                    eligible: true,
                    wheelslip: false,
                    v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
                    gyro_axle: AngularVelocity::ZERO,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(3.0)),
                    torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                    wheel_radius: crate::trail::WheelRadius::DEFAULT,
                },
            );
            ramp_out = tracker.step(ImuExperimentsInput {
                dt: VescSeconds::from_seconds(0.002),
                eligible: true,
                orientation: ImuOrientationSource::Aided(
                    KinematicsAidedOrientation::from_active_aided(flat),
                ),
                accel: BodyAccelG::new([0.0, 0.0, 1.0 + 2.4 / GRAVITY_M_S2]),
                gyro: BodyGyroRadS::ZERO,
                v_board: obs_s.v_board,
                a_meas_board: obs_s.a_meas_board,
                observer_valid: obs_s.is_primed(),
                wheelslip: false,
                observer_tau_s: cfg.observer_tau_s,
                min_speed_m_s: cfg.min_speed_m_s,
                rho_body: BodyLeverArmM::ZERO,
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
                    dt: VescSeconds::from_seconds(0.002),
                    eligible: true,
                    wheelslip: false,
                    v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(v_mud)),
                    gyro_axle: AngularVelocity::ZERO,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(15.0)),
                    torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                    wheel_radius: crate::trail::WheelRadius::DEFAULT,
                },
            );
            slip_out = tracker.step(ImuExperimentsInput {
                dt: VescSeconds::from_seconds(0.002),
                eligible: true,
                orientation: ImuOrientationSource::Aided(
                    KinematicsAidedOrientation::from_active_aided(flat),
                ),
                accel: BodyAccelG::new([0.0, 0.0, 1.0]),
                gyro: BodyGyroRadS::ZERO,
                v_board: obs_s.v_board,
                a_meas_board: obs_s.a_meas_board,
                observer_valid: obs_s.is_primed(),
                wheelslip: false,
                observer_tau_s: cfg.observer_tau_s,
                min_speed_m_s: cfg.min_speed_m_s,
                rho_body: BodyLeverArmM::ZERO,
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
            accel_norm_and_fz_world(BodyAccelG::new([0.0, 0.0, 2.0]), zero_orientation),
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
                dt: VescSeconds::from_seconds(dt_s),
                eligible: true,
                wheelslip: false,
                v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(v_m_s)),
                gyro_axle: AngularVelocity::ZERO,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q)),
                torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                wheel_radius,
            },
        );
        assert!(!obs1.is_primed());
        let _ = tracker.step(ImuExperimentsInput {
            dt: VescSeconds::from_seconds(dt_s),
            eligible: true,
            orientation: ImuOrientationSource::Aided(
                KinematicsAidedOrientation::from_active_aided(flat),
            ),
            accel: BodyAccelG::new([-accel / GRAVITY_M_S2, 0.0, 1.0]),
            gyro: BodyGyroRadS::ZERO,
            v_board: obs1.v_board,
            a_meas_board: obs1.a_meas_board,
            observer_valid: obs1.is_primed(),
            wheelslip: false,
            observer_tau_s: cfg.observer_tau_s,
            min_speed_m_s: cfg.min_speed_m_s,
            rho_body: BodyLeverArmM::ZERO,
        });

        // Tick 2: first valid observer tick must have near-zero slip discrepancy.
        v_m_s += accel * dt_s;
        let obs2 = observer.step(
            &cfg,
            ObserverInput {
                dt: VescSeconds::from_seconds(dt_s),
                eligible: true,
                wheelslip: false,
                v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(v_m_s)),
                gyro_axle: AngularVelocity::ZERO,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q)),
                torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                wheel_radius,
            },
        );
        assert!(obs2.is_primed());
        let out2 = tracker.step(ImuExperimentsInput {
            dt: VescSeconds::from_seconds(dt_s),
            eligible: true,
            orientation: ImuOrientationSource::Aided(
                KinematicsAidedOrientation::from_active_aided(flat),
            ),
            accel: BodyAccelG::new([-accel / GRAVITY_M_S2, 0.0, 1.0]),
            gyro: BodyGyroRadS::ZERO,
            v_board: obs2.v_board,
            a_meas_board: obs2.a_meas_board,
            observer_valid: obs2.is_primed(),
            wheelslip: false,
            observer_tau_s: cfg.observer_tau_s,
            min_speed_m_s: cfg.min_speed_m_s,
            rho_body: BodyLeverArmM::ZERO,
        });
        assert!(
            out2.slip_imu_mps2.abs() < 1.0e-3,
            "slip={}",
            out2.slip_imu_mps2
        );
    }

    fn make_zero_gyro_sample(accel: BodyAccelG, dt_s: f32) -> ImuReadSample {
        use vescpkg_rs::prelude::{AngularVelocity, VescSeconds};
        use vescpkg_rs::{
            ImuAngularRate, ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw,
            ImuMagneticField, ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ,
            MagneticFluxDensity,
        };
        ImuReadSample::from_parts(
            accel.to_imu(),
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
        use vescpkg_rs::prelude::Ratio;
        use vescpkg_rs::{AxisMahony, MahonyPitchGain, MahonyRollGain};

        let cfg = TrailConfigV1::DEFAULT;
        let dt_s = 0.002_f32;
        let gains = (MahonyPitchGain::new(1.5), MahonyRollGain::new(1.5));
        let smoothing = Ratio::from_ratio_const(1.0);
        let true_orientation = pitch_up_orientation((-5.0_f32).to_radians());
        let a_horiz_mps2 = 1.0_f32;

        // World specific force on flat ground: [-a_horiz, 0, g], rotated into -5 deg body frame.
        // Because -sin(-5 deg)*g ~= +0.855 m/s^2 nearly cancels -1.0 m/s^2, raw f_x ~= -0.014 g ~= 0.
        let accel = WorldAccelMps2::new([-a_horiz_mps2, 0.0, GRAVITY_M_S2])
            .rotate_to_body(true_orientation.quaternion())
            .scaled_to_g(1.0);
        assert!(
            accel.as_array()[0].abs() < 0.02,
            "expected near-zero raw f_x, got {}",
            accel.as_array()[0]
        );

        let sample = make_zero_gyro_sample(accel, dt_s);
        let mut balance_filter = AxisMahony::from_orientation(true_orientation);
        balance_filter.configure(gains.0, gains.1);
        let mut shadow_ahrs = TrailShadowAhrs::new();
        let mut exp_unaided = TrailImuExperiments::new();
        let mut exp_aided = TrailImuExperiments::new();

        let mut ahrs_out = crate::trail::ShadowAhrsOutput::default();
        let mut unaided_out = ImuExperimentsOutput::default();
        let mut aided_out = ImuExperimentsOutput::default();

        for step in 0_u16..1000 {
            let v_board = BoardSpeed::from_meters_per_second(f32::from(step) * dt_s * a_horiz_mps2);
            let a_meas_board = Acceleration::from_meters_per_second_squared(a_horiz_mps2);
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
                v_board,
                a_meas_board,
                strength: 1.0,
            });
            let aided_orientation = shadow_ahrs
                .aided_orientation()
                .expect("primed aided orientation");

            let exp_input = ImuExperimentsInput {
                dt: VescSeconds::from_seconds(dt_s),
                eligible: true,
                orientation: ImuOrientationSource::Unaided(unaided_orientation),
                accel,
                gyro: BodyGyroRadS::ZERO,
                v_board,
                a_meas_board,
                observer_valid: true,
                wheelslip: false,
                observer_tau_s: cfg.observer_tau_s,
                min_speed_m_s: cfg.min_speed_m_s,
                rho_body: BodyLeverArmM::ZERO,
            };
            unaided_out = exp_unaided.step(exp_input);
            aided_out = exp_aided.step(ImuExperimentsInput {
                orientation: ImuOrientationSource::Aided(aided_orientation),
                ..exp_input
            });
        }

        assert!(ahrs_out.valid && ahrs_out.aid_applied);
        assert!(ahrs_out.pitch_unaided.as_degrees() > -1.5);
        assert!(unaided_out.slip_imu_mps2 < -0.5);
        assert_eq!(unaided_out.slip_imu, None);
        assert!((ahrs_out.pitch_aided.as_degrees() - (-5.0)).abs() < 0.2);
        assert!(aided_out.slip_imu_mps2.abs() < 0.02);
        assert!(aided_out.slip_imu.is_some());
        assert!((aided_out.f_z_world.as_meters_per_second_squared() - GRAVITY_M_S2).abs() < 0.01);
    }

    #[test]
    fn stationary_yaw_pivot_lever_arm_cancels_when_rho_body_m_is_known() {
        let cfg = TrailConfigV1::DEFAULT;
        let dt_s = 0.002_f32;
        let flat = ImuOrientation::identity();
        let omega_z = 4.8_f32;
        let rho_x = -0.22_f32; // IMU sits 22 cm forward of the axle (-x_b).
        // Centripetal accel at IMU: a_imu = omega x (omega x rho) = [-omega_z^2 * rho_x, 0, 0].
        let accel = BodyAccelG::new([-(omega_z * omega_z * rho_x) / GRAVITY_M_S2, 0.0, 1.0]);

        let mut unknown_rho = TrailImuExperiments::new();
        let mut known_rho = TrailImuExperiments::new();
        let mut out_unknown = ImuExperimentsOutput::default();
        let mut out_known = ImuExperimentsOutput::default();

        for _ in 0..200 {
            out_unknown = unknown_rho.step(ImuExperimentsInput {
                dt: VescSeconds::from_seconds(dt_s),
                eligible: true,
                orientation: ImuOrientationSource::Aided(
                    KinematicsAidedOrientation::from_active_aided(flat),
                ),
                accel,
                gyro: BodyGyroRadS::new([0.0, 0.0, omega_z]),
                v_board: BoardSpeed::ZERO,
                a_meas_board: Acceleration::ZERO,
                observer_valid: true,
                wheelslip: false,
                observer_tau_s: cfg.observer_tau_s,
                min_speed_m_s: cfg.min_speed_m_s,
                rho_body: BodyLeverArmM::ZERO,
            });
            out_known = known_rho.step(ImuExperimentsInput {
                dt: VescSeconds::from_seconds(dt_s),
                eligible: true,
                orientation: ImuOrientationSource::Aided(
                    KinematicsAidedOrientation::from_active_aided(flat),
                ),
                accel,
                gyro: BodyGyroRadS::new([0.0, 0.0, omega_z]),
                v_board: BoardSpeed::ZERO,
                a_meas_board: Acceleration::ZERO,
                observer_valid: true,
                wheelslip: false,
                observer_tau_s: cfg.observer_tau_s,
                min_speed_m_s: cfg.min_speed_m_s,
                rho_body: BodyLeverArmM::new([rho_x, 0.0, 0.0]),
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

    #[test]
    fn fast_latch_requires_consecutive_low_g_and_preserves_same_interval_touchdown_order() {
        use crate::trail::{
            LandingInput, LandingPhase, LandingSample, TrailImuFastLatch, TrailLandingDetector,
        };
        use vescpkg_rs::*;

        let make_sample = |az_g: f32, dt_s: f32| {
            ImuReadSample::from_parts(
                ImuAcceleration::from_axes(
                    ImuAccelerationX::new(AccelerationG::ZERO),
                    ImuAccelerationY::new(AccelerationG::ZERO),
                    ImuAccelerationZ::new(AccelerationG::from_g(az_g)),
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
        };

        let orientation = ImuOrientation::identity();
        // 1) One 0.2 g sample amidst 1.0 g samples over 50 ms must NOT arm InAir.
        let mut detector = TrailLandingDetector::new();
        let mut latch = TrailImuFastLatch::new();
        latch.record_sample(make_sample(0.2, 0.002), orientation);
        for _ in 0..24 {
            latch.record_sample(make_sample(1.0, 0.002), orientation);
        }
        let interval = latch.peek_landing_interval().expect("interval");
        let out = detector.step_with_interval(
            LandingInput {
                dt: VescSeconds::from_seconds(0.050),
                active: true,
                sample: LandingSample::try_new(interval.accel_norm_min, interval.f_z_world_max),
            },
            Some(interval),
        );
        assert_eq!(out.phase, LandingPhase::Grounded);

        // 2) An impact BEFORE free-fall in the same interval must NOT trigger TouchdownBoost.
        latch.reset();
        detector.reset();
        latch.record_sample(make_sample(2.4, 0.002), orientation);
        for _ in 0..25 {
            latch.record_sample(make_sample(0.15, 0.002), orientation);
        }
        let interval_pre_impact = latch.peek_landing_interval().expect("interval");
        let out_pre = detector.step_with_interval(
            LandingInput {
                dt: VescSeconds::from_seconds(0.052),
                active: true,
                sample: LandingSample::try_new(
                    interval_pre_impact.accel_norm_min,
                    interval_pre_impact.f_z_world_max,
                ),
            },
            Some(interval_pre_impact),
        );
        assert_eq!(out_pre.phase, LandingPhase::InAir);

        // 3) Reaching dwell threshold AND receiving touchdown shock in the same interval DOES boost.
        latch.reset();
        detector.reset();
        for _ in 0..21 {
            latch.record_sample(make_sample(0.15, 0.002), orientation);
        }
        latch.record_sample(make_sample(2.4, 0.002), orientation);
        let interval_same = latch.peek_landing_interval().expect("interval");
        let out_same = detector.step_with_interval(
            LandingInput {
                dt: VescSeconds::from_seconds(0.044),
                active: true,
                sample: LandingSample::try_new(
                    interval_same.accel_norm_min,
                    interval_same.f_z_world_max,
                ),
            },
            Some(interval_same),
        );
        assert_eq!(out_same.phase, LandingPhase::TouchdownBoost);
        assert!(out_same.m_land_r > 1.3);
    }
}
