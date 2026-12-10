//! Online plant propulsion-gain calibrator, 3-parameter RLS, battery pack resistance, and FOC stator tracker.
//!
//! Pack resistance, stator resistance, and 3-parameter RLS remain strictly observational for CSV
//! telemetry. When `auto_calibrate_ka_enable` is enabled with `calibration_id == 0`, the bounded,
//! hill-immune [`DeltaKaCalibrator`] supplies a smoothly slewed [`PropulsionGain`] override to the
//! longitudinal load observer and feedforward allocator without mutating EEPROM or motor limits.

use crate::trail::experiments_imu::LongitudinalSlip;
use crate::trail::physics::{BoardSpeed, GRAVITY_M_S2, WorldYawRate};
use crate::trail::{
    Acceleration, Angle, DirectionalMotorCurrent, PropulsionGain, TorqueConstant, TrailConfigV1,
    VescSeconds, WheelRadius,
};
use vescpkg_rs::prelude::Resistance;
use vescpkg_rs::{
    DCurrent, DVoltage, ElectricalSpeed, FluxLinkage, Inductance, InputCurrent, InputVoltage,
    QCurrent, QVoltage,
};

const DELTA_KA_TAU_HP_S: f32 = 1.2;
const DELTA_KA_FORGET_TAU_S: f32 = 120.0;
const DELTA_KA_ALPHA_PRIOR: f32 = 50.0;
const DELTA_KA_MIN_DIQ_A: f32 = 4.0;
const DELTA_KA_HUBER_M_S2: f32 = 0.40;
const DELTA_KA_MAX_FZ_DEV_M_S2: f32 = 2.0;
const DELTA_KA_MAX_SLIP_IMU_M_S2: f32 = 0.5;
const DELTA_KA_MIN_EXCITED_S: f32 = 2.5;
const DELTA_KA_MIN_CONFIDENCE: f32 = 0.67;
const DELTA_KA_SLEW_PER_S: f32 = 0.004;
const DELTA_KA_MAX_PHYS: f32 = 0.30;

const RLS_FORGET_TAU_S: f32 = 15.0;
const RLS_MIN_DENOM: f32 = 1.0e-5;
const RLS_INIT_COV_KA: f32 = 0.05;
const RLS_INIT_COV_ARR: f32 = 0.25;
const RLS_INIT_COV_KV: f32 = 0.5;
const RLS_MAX_COVARIANCE: f32 = 0.5;
const RLS_AERO_FEATURE_SCALE: f32 = 0.01;

const KA_MIN: f32 = 0.02;
const KA_MAX: f32 = 1.5;
const ARR_MIN: f32 = 0.0;
const ARR_MAX: f32 = 1.5;
const KV_MIN: f32 = 0.0;
const KV_MAX: f32 = 0.05;

const STRAIGHT_MAX_YAW_RAD_S: f32 = 0.25;
const STRAIGHT_MAX_ROLL_DEG: f32 = 6.0;
const RLS_MIN_EXCITATION_IQ_A: f32 = 2.0;
const RLS_MIN_EXCITATION_ACCEL_M_S2: f32 = 0.35;
const RLS_MIN_ACTIVE_IQ_A: f32 = 2.0;
const RLS_MAX_ACCEL_M_S2: f32 = 2.2;
const RLS_HUBER_ERR_M_S2: f32 = 0.4;

const RPACK_TAU_FAST_S: f32 = 0.03;
const RPACK_TAU_BASE_S: f32 = 0.80;
const RPACK_MIN_STEP_I_A: f32 = 4.0;
const RPACK_MIN_VBUS_V: f32 = 10.0;

const RS_MIN_IQ_A: f32 = 5.0;
const RS_MAX_ID_A: f32 = 3.0;
const RS_MAX_OMEGA_E_RAD_S: f32 = 120.0;
const RS_MAX_DIQ_DT_A_S: f32 = 40.0;
const SQRT_3: f32 = 1.732_050_8;

/// Per-tick inputs supplied to [`TrailOnlineIdTracker::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct OnlineIdInput {
    /// Measured tick period (`> 0.0 s`).
    pub dt: VescSeconds,
    /// True when the board is actively running upright and eligible for online ID.
    pub eligible: bool,
    /// True when longitudinal observer output is primed and valid.
    pub observer_valid: bool,
    /// True while wheelslip protection is active.
    pub wheelslip: bool,
    /// Gyro-compensated longitudinal board speed.
    pub v_board: BoardSpeed,
    /// Observer-filtered longitudinal acceleration.
    pub a_meas_board: Acceleration,
    /// Observer held direction indicator in `[-1.0, 1.0]`.
    pub held_dir: f32,
    /// Directional motor torque current.
    pub i_q_meas: DirectionalMotorCurrent,
    /// Validated effective motor torque constant (`N*m/A`).
    pub torque_constant: TorqueConstant,
    /// Validated effective loaded wheel radius (`0.05..=0.50 m`).
    pub wheel_radius: WheelRadius,
    /// World-vertical yaw angular rate used to gate straight-line RLS updates.
    pub yaw_rate: WorldYawRate,
    /// Board roll angle used to gate upright RLS updates.
    pub roll: Angle,
    /// Input/battery bus voltage.
    pub v_bus: InputVoltage,
    /// Unfiltered battery current.
    pub i_batt_unfiltered: InputCurrent,
    /// Optional FOC d-axis current.
    pub foc_i_d: Option<DCurrent>,
    /// Optional FOC q-axis current.
    pub foc_i_q: Option<QCurrent>,
    /// Optional FOC d-axis voltage.
    pub foc_v_d: Option<DVoltage>,
    /// Optional FOC q-axis voltage.
    pub foc_v_q: Option<QVoltage>,
    /// Electrical motor speed.
    pub electrical_speed: ElectricalSpeed,
    /// Configured FOC stator inductance.
    pub foc_motor_l: Inductance,
    /// Configured FOC flux linkage.
    pub foc_motor_flux_linkage: FluxLinkage,
    /// Configured nominal FOC stator resistance used as safe initial prior.
    pub foc_motor_r: Resistance,
    /// Optional peak world vertical specific force across the interval for bump rejection.
    pub f_z_world_max: Option<Acceleration>,
    /// Validated kinematics-aided longitudinal slip discrepancy for loose-surface rejection.
    ///
    /// Must be `Some` (from a kinematics-aided IMU experiment tick) before [`DeltaKaCalibrator`]
    /// will accumulate propulsion-gain evidence.
    pub slip_imu: Option<LongitudinalSlip>,
}

/// Shadow estimator snapshot emitted by [`TrailOnlineIdTracker::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct OnlineIdOutput {
    /// True while observability gates allowed RLS updates on this tick or prior converged ticks.
    pub rls_valid: bool,
    /// True once at least one valid `dI_batt` surge has produced an `R_pack` estimate.
    pub r_pack_valid: bool,
    /// True once at least one valid low-speed steady-current point updated `R_s`.
    pub r_s_valid: bool,
    /// Estimated propulsion gain `k_a = K_t / (r_w * m)` in `m / (s^2 * A)`.
    pub rls_k_a_est: f32,
    /// Estimated rolling resistance deceleration `a_rr` in `m/s^2`.
    pub rls_a_rr_est: f32,
    /// Estimated aerodynamic drag normalized factor `k_v = c_aero / m` in `1/m`.
    pub rls_k_v_est: f32,
    /// Online estimated battery pack internal resistance in `Ohm`.
    pub r_pack_ohm: f32,
    /// Online estimated stator copper resistance in `Ohm`.
    pub r_s_est_ohm: f32,
    /// Predicted FOC SVPWM modulation duty magnitude from `V_d, V_q, V_bus` in `[0.0, 1.0]`.
    pub foc_duty_pred: f32,
}

impl OnlineIdOutput {
    /// Compute estimated rider+board mass in kg from converged RLS `k_a`, or `0.0` if uncalibrated.
    #[must_use]
    pub fn learned_mass_kg(
        &self,
        torque_constant: TorqueConstant,
        wheel_radius: WheelRadius,
    ) -> f32 {
        if !self.rls_valid || !self.rls_k_a_est.is_finite() || self.rls_k_a_est <= 0.01 {
            return 0.0;
        }
        let kt = torque_constant.as_nm_per_a();
        let rw = wheel_radius.as_meters();
        if !kt.is_finite() || kt <= 0.0 || !rw.is_finite() || rw <= 0.0 {
            return 0.0;
        }
        let mass = kt / (rw * self.rls_k_a_est);
        if mass.is_finite() {
            mass.clamp(20.0, 250.0)
        } else {
            0.0
        }
    }
}

const STATUS_CONFIG_INIT: u8 = 1 << 0;
const STATUS_RLS_VALID: u8 = 1 << 1;
const STATUS_RPACK_PRIMED: u8 = 1 << 2;
const STATUS_RPACK_VALID: u8 = 1 << 3;
const STATUS_RS_VALID: u8 = 1 << 4;

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum DeltaKaPrior {
    #[default]
    Unseeded,
    /// Configured `K_t / (r_w * mass_kg)` lies outside `[KA_MIN, DELTA_KA_MAX_PHYS]`;
    /// auto-calibration stays disabled so the observer retains its exact configured prior.
    OutOfCorridor { raw_prior: f32 },
    /// Validated in-corridor physical prior `k_a_prior`.
    InCorridor { prior: f32 },
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum PlantIdEstimate {
    /// Hill-immune delta `k_a` estimator (`calibration_id == 0`).
    DeltaKa { valid: bool, k_a: f32 },
    /// Legacy 3-parameter RLS estimator (`calibration_id != 0`).
    Rls3Param { valid: bool, k_a: f32 },
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum DeltaRideFilters {
    #[default]
    Unprimed,
    Primed {
        i_q_obs_filt_a: f32,
        i_q_slow_a: f32,
        a_meas_slow_m_s2: f32,
    },
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct DeltaKaCalibrator {
    prior: DeltaKaPrior,
    ride_filters: DeltaRideFilters,
    converged: bool,
    k_a_est: f32,
    active_k_a: f32,
    s_xx: f32,
    s_xy: f32,
    excited_s: f32,
}

impl Default for DeltaKaCalibrator {
    fn default() -> Self {
        Self::new()
    }
}

impl DeltaKaCalibrator {
    const fn new() -> Self {
        Self {
            prior: DeltaKaPrior::Unseeded,
            ride_filters: DeltaRideFilters::Unprimed,
            converged: false,
            k_a_est: 0.1,
            active_k_a: 0.1,
            s_xx: 0.0,
            s_xy: 0.0,
            excited_s: 0.0,
        }
    }

    fn reset_all(&mut self) {
        *self = Self::new();
    }

    fn reset_ride_filters(&mut self) {
        self.ride_filters = DeltaRideFilters::Unprimed;
    }

    fn reset_active_slew(&mut self) {
        if let DeltaKaPrior::InCorridor { prior } = self.prior {
            self.active_k_a = prior;
        }
    }

    fn sync_prior(&mut self, config: &TrailConfigV1, input: &OnlineIdInput) -> Option<f32> {
        let valid_mass = config.mass_kg.is_finite() && config.mass_kg > 0.0;
        let raw_prior = if valid_mass {
            input.torque_constant.as_nm_per_a() / (input.wheel_radius.as_meters() * config.mass_kg)
        } else {
            f32::NAN
        };
        if !raw_prior.is_finite() || !(KA_MIN..=DELTA_KA_MAX_PHYS).contains(&raw_prior) {
            let safe_display = if raw_prior.is_finite() && raw_prior > 0.0 {
                raw_prior
            } else {
                0.1
            };
            self.prior = DeltaKaPrior::OutOfCorridor {
                raw_prior: safe_display,
            };
            self.ride_filters = DeltaRideFilters::Unprimed;
            self.converged = false;
            self.k_a_est = safe_display;
            self.active_k_a = safe_display;
            self.s_xx = 0.0;
            self.s_xy = 0.0;
            self.excited_s = 0.0;
            return None;
        }

        let needs_reseed = match self.prior {
            DeltaKaPrior::InCorridor { prior } => (raw_prior - prior).abs() > 1.0e-4,
            DeltaKaPrior::Unseeded | DeltaKaPrior::OutOfCorridor { .. } => true,
        };
        if needs_reseed {
            self.prior = DeltaKaPrior::InCorridor { prior: raw_prior };
            self.ride_filters = DeltaRideFilters::Unprimed;
            self.converged = false;
            self.k_a_est = raw_prior;
            self.active_k_a = raw_prior;
            self.s_xx = 0.0;
            self.s_xy = 0.0;
            self.excited_s = 0.0;
        }
        Some(raw_prior)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn step(&mut self, config: &TrailConfigV1, input: &OnlineIdInput) {
        let Some(k_a_prior) = self.sync_prior(config, input) else {
            self.reset_ride_filters();
            return;
        };
        if !config.auto_calibrate_ka_enable || config.calibration_id != 0 {
            self.active_k_a = k_a_prior;
        }
        let dt_s = input.dt.as_seconds();
        let i_q_meas_a = input.i_q_meas.current().as_amps();
        let finite = crate::trail::all_finite(&[
            dt_s,
            input.v_board.as_meters_per_second(),
            input.a_meas_board.as_meters_per_second_squared(),
            i_q_meas_a,
            input.yaw_rate.as_radians_per_second(),
            input.roll.as_degrees(),
            config.observer_tau_s,
        ]) && dt_s > 0.0
            && config.observer_tau_s > 0.0;

        if !finite || !input.eligible || !input.observer_valid || input.wheelslip {
            self.reset_ride_filters();
            return;
        }

        let a_meas_raw = input.a_meas_board.as_meters_per_second_squared();
        let (d_iq, d_a) = match &mut self.ride_filters {
            DeltaRideFilters::Primed {
                i_q_obs_filt_a,
                i_q_slow_a,
                a_meas_slow_m_s2,
            } => {
                crate::trail::lpf_step(i_q_obs_filt_a, i_q_meas_a, dt_s, config.observer_tau_s);
                crate::trail::lpf_step(i_q_slow_a, *i_q_obs_filt_a, dt_s, DELTA_KA_TAU_HP_S);
                crate::trail::lpf_step(a_meas_slow_m_s2, a_meas_raw, dt_s, DELTA_KA_TAU_HP_S);
                (
                    *i_q_obs_filt_a - *i_q_slow_a,
                    a_meas_raw - *a_meas_slow_m_s2,
                )
            }
            DeltaRideFilters::Unprimed => {
                self.ride_filters = DeltaRideFilters::Primed {
                    i_q_obs_filt_a: i_q_meas_a,
                    i_q_slow_a: i_q_meas_a,
                    a_meas_slow_m_s2: a_meas_raw,
                };
                (0.0, 0.0)
            }
        };

        let straight = input.yaw_rate.abs() <= STRAIGHT_MAX_YAW_RAD_S
            && input.roll.abs().as_degrees() <= STRAIGHT_MAX_ROLL_DEG;
        let moving = input.v_board.abs().as_meters_per_second() >= config.min_speed_m_s.max(0.8);
        let accel_ok =
            input.a_meas_board.abs().as_meters_per_second_squared() <= RLS_MAX_ACCEL_M_S2;
        let bump_ok = input.f_z_world_max.is_none_or(|fz| {
            fz.is_finite()
                && (fz.as_meters_per_second_squared() - GRAVITY_M_S2).abs()
                    <= DELTA_KA_MAX_FZ_DEV_M_S2
        });
        let slip_ok = input
            .slip_imu
            .is_some_and(|slip| slip.as_mps2().abs() <= DELTA_KA_MAX_SLIP_IMU_M_S2);
        let excited = d_iq.abs() >= DELTA_KA_MIN_DIQ_A && d_iq * d_a > 0.0;

        if config.calibration_id == 0
            && straight
            && moving
            && accel_ok
            && bump_ok
            && slip_ok
            && excited
        {
            self.accumulate_delta_sample(k_a_prior, dt_s, d_iq, d_a);
        }

        if config.auto_calibrate_ka_enable && config.calibration_id == 0 {
            let target = if self.converged {
                self.k_a_est
            } else {
                k_a_prior
            };
            self.active_k_a =
                crate::trail::slew_towards_rate(self.active_k_a, target, DELTA_KA_SLEW_PER_S, dt_s);
        }
    }

    fn accumulate_delta_sample(&mut self, k_a_prior: f32, dt_s: f32, d_iq: f32, d_a: f32) {
        let err = d_a - self.k_a_est * d_iq;
        if !err.is_finite() {
            return;
        }
        let abs_err = err.abs();
        let w = if abs_err <= DELTA_KA_HUBER_M_S2 {
            1.0
        } else {
            DELTA_KA_HUBER_M_S2 / abs_err
        };
        let lambda = vescpkg_rs::exp(-dt_s / DELTA_KA_FORGET_TAU_S);
        if !lambda.is_finite() || lambda <= 0.1 {
            return;
        }
        self.s_xx = lambda * self.s_xx + w * dt_s * d_iq * d_iq;
        self.s_xy = lambda * self.s_xy + w * dt_s * d_iq * d_a;
        self.excited_s = (self.excited_s + dt_s).min(600.0);
        let denom = self.s_xx + DELTA_KA_ALPHA_PRIOR;
        if !denom.is_finite() || denom <= 0.0 {
            return;
        }
        let ka_lo = (0.5 * k_a_prior).max(KA_MIN);
        let ka_hi = (1.8 * k_a_prior).min(DELTA_KA_MAX_PHYS);
        let k_raw = (self.s_xy + DELTA_KA_ALPHA_PRIOR * k_a_prior) / denom;
        if k_raw.is_finite() {
            self.k_a_est = k_raw.clamp(ka_lo, ka_hi);
        }
        let conf = self.s_xx / denom;
        if self.excited_s >= DELTA_KA_MIN_EXCITED_S && conf >= DELTA_KA_MIN_CONFIDENCE {
            self.converged = true;
        }
    }

    const fn active_propulsion_gain(&self, config: &TrailConfigV1) -> Option<PropulsionGain> {
        let in_corridor = match self.prior {
            DeltaKaPrior::InCorridor { .. } => true,
            DeltaKaPrior::Unseeded | DeltaKaPrior::OutOfCorridor { .. } => false,
        };
        if in_corridor
            && config.auto_calibrate_ka_enable
            && config.calibration_id == 0
            && self.converged
        {
            PropulsionGain::try_new(self.active_k_a)
        } else {
            None
        }
    }
}

/// Shadow-only 3-parameter RLS + hill-immune delta `k_a` calibrator + pack/stator resistance tracker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailOnlineIdTracker {
    status_flags: u8,
    rls_updates: u32,
    theta_scaled: [f32; 3],
    cov: [[f32; 3]; 3],
    phi_filt: [f32; 3],
    i_q_slow_a: f32,
    rls_iq_min: f32,
    rls_iq_max: f32,
    rls_vsq_min: f32,
    rls_vsq_max: f32,
    rls_accel_min: f32,
    rls_accel_max: f32,
    delta_ka: DeltaKaCalibrator,

    v_bus_fast_v: f32,
    v_bus_base_v: f32,
    i_batt_fast_a: f32,
    i_batt_base_a: f32,
    r_pack_ohm: f32,

    prev_foc_i_q_a: Option<f32>,
    r_s_est_ohm: f32,
}

impl Default for TrailOnlineIdTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl TrailOnlineIdTracker {
    /// Construct an unprimed shadow online-ID tracker.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            status_flags: 0,
            rls_updates: 0,
            theta_scaled: [0.1, 0.15, 0.4],
            cov: [
                [RLS_INIT_COV_KA, 0.0, 0.0],
                [0.0, RLS_INIT_COV_ARR, 0.0],
                [0.0, 0.0, RLS_INIT_COV_KV],
            ],
            phi_filt: [0.0; 3],
            i_q_slow_a: 0.0,
            rls_iq_min: f32::INFINITY,
            rls_iq_max: f32::NEG_INFINITY,
            rls_vsq_min: f32::INFINITY,
            rls_vsq_max: f32::NEG_INFINITY,
            rls_accel_min: f32::INFINITY,
            rls_accel_max: f32::NEG_INFINITY,
            delta_ka: DeltaKaCalibrator::new(),
            v_bus_fast_v: 0.0,
            v_bus_base_v: 0.0,
            i_batt_fast_a: 0.0,
            i_batt_base_a: 0.0,
            r_pack_ohm: 0.0,
            prev_foc_i_q_a: None,
            r_s_est_ohm: 0.0,
        }
    }

    #[inline]
    const fn has_flag(&self, bit: u8) -> bool {
        (self.status_flags & bit) != 0
    }

    #[inline]
    fn set_flag(&mut self, bit: u8) {
        self.status_flags |= bit;
    }

    #[inline]
    fn clear_flag(&mut self, bit: u8) {
        self.status_flags &= !bit;
    }

    /// Clear all estimator state including learned delta `k_a` accumulators.
    pub fn reset(&mut self) {
        self.reset_ride_filters();
        self.rls_updates = 0;
        self.rls_iq_min = f32::INFINITY;
        self.rls_iq_max = f32::NEG_INFINITY;
        self.rls_vsq_min = f32::INFINITY;
        self.rls_vsq_max = f32::NEG_INFINITY;
        self.rls_accel_min = f32::INFINITY;
        self.rls_accel_max = f32::NEG_INFINITY;
        self.delta_ka.reset_all();
        self.clear_flag(
            STATUS_CONFIG_INIT
                | STATUS_RLS_VALID
                | STATUS_RPACK_PRIMED
                | STATUS_RPACK_VALID
                | STATUS_RS_VALID,
        );
    }

    /// Clear transient per-ride filters on stop/re-engage while preserving converged delta `k_a`.
    pub fn reset_ride_filters(&mut self) {
        self.phi_filt = [0.0; 3];
        self.i_q_slow_a = 0.0;
        self.delta_ka.reset_ride_filters();
        self.clear_flag(STATUS_RPACK_PRIMED);
        self.prev_foc_i_q_a = None;
    }

    /// Return the bounded, smoothly slewed online-calibrated propulsion gain `k_a` when ready
    /// and explicitly enabled (`auto_calibrate_ka_enable && calibration_id == 0`).
    #[must_use]
    pub const fn active_propulsion_gain(&self, config: &TrailConfigV1) -> Option<PropulsionGain> {
        self.delta_ka.active_propulsion_gain(config)
    }

    /// Snapshot preserved telemetry while stopped or when online ID is inactive.
    ///
    /// Keeps converged `delta_ka` visible in QML ("Learned: XX kg" / "Use Learned") after stopping
    /// when `calibration_id == 0` and `auto_calibrate_ka_enable` is active,
    /// and resets stale slew state whenever auto-calibration is disabled.
    #[must_use]
    pub fn persisted_output(&mut self, config: &TrailConfigV1) -> OnlineIdOutput {
        if !config.auto_calibrate_ka_enable || config.calibration_id != 0 {
            self.delta_ka.reset_active_slew();
        }
        if config.calibration_id == 0 && config.auto_calibrate_ka_enable && self.delta_ka.converged
        {
            OnlineIdOutput {
                rls_valid: true,
                rls_k_a_est: self.delta_ka.k_a_est,
                ..OnlineIdOutput::default()
            }
        } else {
            OnlineIdOutput::default()
        }
    }

    fn seed_from_config(&mut self, config: &TrailConfigV1, input: &OnlineIdInput) {
        let valid_mass = config.mass_kg.is_finite() && config.mass_kg > 0.0;
        let propulsion_k_0 = if valid_mass {
            (input.torque_constant.as_nm_per_a()
                / (input.wheel_radius.as_meters() * config.mass_kg))
                .clamp(KA_MIN, KA_MAX)
        } else {
            0.1
        };
        let roll_drag_0 = if config.rolling_resistance_accel_m_s2.is_finite() {
            config.rolling_resistance_accel_m_s2.clamp(ARR_MIN, ARR_MAX)
        } else {
            0.18
        };
        let aero_k_0 = if config.aero_drag_coeff_n_per_mps2.is_finite() && valid_mass {
            (config.aero_drag_coeff_n_per_mps2 / config.mass_kg).clamp(KV_MIN, KV_MAX)
        } else {
            0.004
        };
        self.theta_scaled = [
            propulsion_k_0,
            roll_drag_0,
            aero_k_0 / RLS_AERO_FEATURE_SCALE,
        ];
        self.cov = [
            [RLS_INIT_COV_KA, 0.0, 0.0],
            [0.0, RLS_INIT_COV_ARR, 0.0],
            [0.0, 0.0, RLS_INIT_COV_KV],
        ];
        let r_ohm = input.foc_motor_r.as_ohms();
        if r_ohm.is_finite() && r_ohm > 0.0 {
            self.r_s_est_ohm = r_ohm;
        }
        self.set_flag(STATUS_CONFIG_INIT);
    }

    /// Advance delta `k_a`, 3-parameter RLS, pack resistance, and FOC stator resistance trackers.
    #[cfg_attr(target_arch = "arm", inline(never))]
    #[must_use]
    pub fn step(&mut self, config: &TrailConfigV1, input: OnlineIdInput) -> OnlineIdOutput {
        let dt_s = input.dt.as_seconds();
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return self.current_output(config, 0.0);
        }
        if !self.has_flag(STATUS_CONFIG_INIT) {
            self.seed_from_config(config, &input);
        }

        if config.calibration_id == 0 {
            self.delta_ka.step(config, &input);
        } else {
            self.delta_ka.reset_active_slew();
            self.delta_ka.reset_ride_filters();
        }

        let run_rls_3param = config.calibration_id != 0 || !config.auto_calibrate_ka_enable;
        if run_rls_3param && input.eligible && config.observer_tau_s > 0.0 {
            self.update_rls(config, &input);
        } else {
            self.phi_filt = [0.0; 3];
            self.i_q_slow_a = 0.0;
        }

        self.update_r_pack(&input);
        let foc_duty_pred = self.update_foc(&input);
        self.current_output(config, foc_duty_pred)
    }

    const fn active_plant_estimate(&self, config: &TrailConfigV1) -> PlantIdEstimate {
        if config.calibration_id == 0 {
            let valid = match self.delta_ka.prior {
                DeltaKaPrior::InCorridor { .. } => self.delta_ka.converged,
                DeltaKaPrior::Unseeded | DeltaKaPrior::OutOfCorridor { .. } => false,
            };
            let k_a = match self.delta_ka.prior {
                DeltaKaPrior::InCorridor { .. } | DeltaKaPrior::OutOfCorridor { .. } => {
                    self.delta_ka.k_a_est
                }
                DeltaKaPrior::Unseeded => self.theta_scaled[0],
            };
            PlantIdEstimate::DeltaKa { valid, k_a }
        } else {
            PlantIdEstimate::Rls3Param {
                valid: self.has_flag(STATUS_RLS_VALID),
                k_a: self.theta_scaled[0],
            }
        }
    }

    fn current_output(&self, config: &TrailConfigV1, foc_duty_pred: f32) -> OnlineIdOutput {
        let (rls_valid, rls_k_a_est) = match self.active_plant_estimate(config) {
            PlantIdEstimate::DeltaKa { valid, k_a } | PlantIdEstimate::Rls3Param { valid, k_a } => {
                (valid, k_a)
            }
        };
        OnlineIdOutput {
            rls_valid,
            r_pack_valid: self.has_flag(STATUS_RPACK_VALID),
            r_s_valid: self.has_flag(STATUS_RS_VALID),
            rls_k_a_est,
            rls_a_rr_est: self.theta_scaled[1],
            rls_k_v_est: self.theta_scaled[2] * RLS_AERO_FEATURE_SCALE,
            r_pack_ohm: self.r_pack_ohm,
            r_s_est_ohm: self.r_s_est_ohm,
            foc_duty_pred,
        }
    }

    fn update_rls(&mut self, config: &TrailConfigV1, input: &OnlineIdInput) {
        let dt_s = input.dt.as_seconds();
        let v_mps = input.v_board.as_meters_per_second();
        let a_mps2 = input.a_meas_board.as_meters_per_second_squared();
        let i_q_meas_a = input.i_q_meas.current().as_amps();
        if !crate::trail::all_finite(&[
            v_mps,
            a_mps2,
            i_q_meas_a,
            input.held_dir,
            input.yaw_rate.as_radians_per_second(),
            input.roll.as_degrees(),
        ]) {
            return;
        }

        if !input.observer_valid || input.wheelslip {
            self.phi_filt = [0.0; 3];
            self.i_q_slow_a = 0.0;
            return;
        }

        // Match-filter regressors identically to `LongitudinalLoadObserver::a_meas_board`.
        crate::trail::lpf_step(
            &mut self.phi_filt[0],
            i_q_meas_a,
            dt_s,
            config.observer_tau_s,
        );
        crate::trail::lpf_step(
            &mut self.phi_filt[1],
            -input.held_dir,
            dt_s,
            config.observer_tau_s,
        );
        crate::trail::lpf_step(
            &mut self.phi_filt[2],
            -(v_mps * v_mps.abs()) * RLS_AERO_FEATURE_SCALE,
            dt_s,
            config.observer_tau_s,
        );

        let phi0 = self.phi_filt[0];
        crate::trail::lpf_step(&mut self.i_q_slow_a, phi0, dt_s, 2.0);

        let straight = input.yaw_rate.abs() <= STRAIGHT_MAX_YAW_RAD_S
            && input.roll.abs().as_degrees() <= STRAIGHT_MAX_ROLL_DEG;
        let moving = v_mps.abs() >= config.min_speed_m_s.max(0.5);
        let accel_ok = a_mps2.abs() <= RLS_MAX_ACCEL_M_S2;
        let active_current = phi0.abs() >= RLS_MIN_ACTIVE_IQ_A;
        let excited = (phi0 - self.i_q_slow_a).abs() >= RLS_MIN_EXCITATION_IQ_A
            || a_mps2.abs() >= RLS_MIN_EXCITATION_ACCEL_M_S2;

        if !straight || !moving || !accel_ok || !active_current || !excited {
            return;
        }

        let lambda = vescpkg_rs::exp(-dt_s / RLS_FORGET_TAU_S);
        if !lambda.is_finite() || lambda <= 0.1 {
            return;
        }

        let phi = self.phi_filt;
        let y = a_mps2;
        let y_hat = dot3(&phi, &self.theta_scaled);
        let raw_err = y - y_hat;
        if !raw_err.is_finite() {
            return;
        }
        let abs_err = raw_err.abs();
        let weight = if abs_err <= RLS_HUBER_ERR_M_S2 {
            1.0
        } else {
            let ratio = RLS_HUBER_ERR_M_S2 / abs_err;
            ratio * ratio
        };

        let p_phi = [
            dot3(&self.cov[0], &phi),
            dot3(&self.cov[1], &phi),
            dot3(&self.cov[2], &phi),
        ];

        let quad = dot3(&phi, &p_phi);
        let denom = lambda + weight * quad;
        if !denom.is_finite() || denom <= RLS_MIN_DENOM {
            return;
        }
        let gain_scale = weight / denom;
        let k = [
            p_phi[0] * gain_scale,
            p_phi[1] * gain_scale,
            p_phi[2] * gain_scale,
        ];

        self.theta_scaled = [
            (self.theta_scaled[0] + k[0] * raw_err).clamp(KA_MIN, KA_MAX),
            (self.theta_scaled[1] + k[1] * raw_err).clamp(ARR_MIN, ARR_MAX),
            (self.theta_scaled[2] + k[2] * raw_err).clamp(
                KV_MIN / RLS_AERO_FEATURE_SCALE,
                KV_MAX / RLS_AERO_FEATURE_SCALE,
            ),
        ];

        self.update_rls_covariance(k, p_phi, 1.0 / lambda);
        self.record_rls_excitation(phi0, input);
    }

    fn update_rls_covariance(&mut self, k: [f32; 3], p_phi: [f32; 3], inv_lambda: f32) {
        // Covariance update `P <- (P - k * p_phi^T) / lambda`, symmetrized and bounded.
        let row0 = self.cov[0];
        let row1 = self.cov[1];
        let row2 = self.cov[2];
        let n00 = diag_cov(row0[0], k[0], p_phi[0], inv_lambda, RLS_INIT_COV_KA);
        let n01 = sym_offdiag_cov(
            row0[1],
            row1[0],
            (k[0], p_phi[1]),
            (k[1], p_phi[0]),
            inv_lambda,
        );
        let n02 = sym_offdiag_cov(
            row0[2],
            row2[0],
            (k[0], p_phi[2]),
            (k[2], p_phi[0]),
            inv_lambda,
        );
        let n11 = diag_cov(row1[1], k[1], p_phi[1], inv_lambda, RLS_INIT_COV_ARR);
        let n12 = sym_offdiag_cov(
            row1[2],
            row2[1],
            (k[1], p_phi[2]),
            (k[2], p_phi[1]),
            inv_lambda,
        );
        let n22 = diag_cov(row2[2], k[2], p_phi[2], inv_lambda, RLS_MAX_COVARIANCE);
        self.cov = [[n00, n01, n02], [n01, n11, n12], [n02, n12, n22]];
    }

    fn record_rls_excitation(&mut self, phi0: f32, input: &OnlineIdInput) {
        self.rls_updates = self.rls_updates.saturating_add(1);
        let v_mps = input.v_board.as_meters_per_second();
        let v_sq = v_mps * v_mps;
        track_span(&mut self.rls_iq_min, &mut self.rls_iq_max, phi0);
        track_span(&mut self.rls_vsq_min, &mut self.rls_vsq_max, v_sq);
        track_span(
            &mut self.rls_accel_min,
            &mut self.rls_accel_max,
            input.a_meas_board.as_meters_per_second_squared(),
        );
        let multi_axis_excited = (self.rls_iq_max - self.rls_iq_min) >= 4.0
            && (self.rls_vsq_max - self.rls_vsq_min) >= 2.0
            && (self.rls_accel_max - self.rls_accel_min) >= 0.5;
        if self.rls_updates >= 20 && multi_axis_excited {
            self.set_flag(STATUS_RLS_VALID);
        }
    }

    fn update_r_pack(&mut self, input: &OnlineIdInput) {
        let v_bus_v = input.v_bus.as_volts();
        let i_batt_a = input.i_batt_unfiltered.as_amps();
        if !v_bus_v.is_finite() || !i_batt_a.is_finite() || v_bus_v < RPACK_MIN_VBUS_V {
            return;
        }

        let dt_s = input.dt.as_seconds();
        if self.has_flag(STATUS_RPACK_PRIMED) {
            let alpha_fast = crate::trail::lpf_alpha(dt_s, RPACK_TAU_FAST_S);
            let alpha_base = crate::trail::lpf_alpha(dt_s, RPACK_TAU_BASE_S);
            self.v_bus_fast_v += alpha_fast * (v_bus_v - self.v_bus_fast_v);
            self.v_bus_base_v += alpha_base * (v_bus_v - self.v_bus_base_v);
            self.i_batt_fast_a += alpha_fast * (i_batt_a - self.i_batt_fast_a);
            self.i_batt_base_a += alpha_base * (i_batt_a - self.i_batt_base_a);

            let di_batt = self.i_batt_fast_a - self.i_batt_base_a;
            let dv_bus = self.v_bus_fast_v - self.v_bus_base_v;
            if di_batt.abs() >= RPACK_MIN_STEP_I_A {
                let r_raw = -dv_bus / di_batt;
                if r_raw.is_finite() && r_raw > 0.0 {
                    let r_inst = r_raw.clamp(0.01, 2.0);
                    self.update_flagged_estimate(true, STATUS_RPACK_VALID, r_inst, dt_s, 0.15);
                }
            }
        } else {
            self.v_bus_fast_v = v_bus_v;
            self.v_bus_base_v = v_bus_v;
            self.i_batt_fast_a = i_batt_a;
            self.i_batt_base_a = i_batt_a;
            self.set_flag(STATUS_RPACK_PRIMED);
        }
    }

    fn update_foc(&mut self, input: &OnlineIdInput) -> f32 {
        let (Some(i_d), Some(i_q), Some(v_d), Some(v_q)) = (
            input.foc_i_d.map(DCurrent::as_amps),
            input.foc_i_q.map(QCurrent::as_amps),
            input.foc_v_d.map(DVoltage::as_volts),
            input.foc_v_q.map(QVoltage::as_volts),
        ) else {
            self.prev_foc_i_q_a = None;
            return 0.0;
        };

        if !crate::trail::all_finite(&[i_d, i_q, v_d, v_q]) {
            self.prev_foc_i_q_a = None;
            return 0.0;
        }

        let v_bus_v = input.v_bus.as_volts();
        let duty_pred = if v_bus_v.is_finite() && v_bus_v > 1.0 {
            let v_mag = vescpkg_rs::sqrt(v_d * v_d + v_q * v_q);
            (SQRT_3 * v_mag / v_bus_v).clamp(0.0, 1.0)
        } else {
            0.0
        };

        let dt_s = input.dt.as_seconds();
        let steady_current = self
            .prev_foc_i_q_a
            .is_some_and(|prev| ((i_q - prev) / dt_s).abs() <= RS_MAX_DIQ_DT_A_S);
        self.prev_foc_i_q_a = Some(i_q);

        let omega_e = input.electrical_speed.as_radians_per_second();
        let flux_wb = input.foc_motor_flux_linkage.as_webers();
        let l_h = input.foc_motor_l.as_henries();
        if !steady_current
            || i_q.abs() < RS_MIN_IQ_A
            || i_d.abs() > RS_MAX_ID_A
            || !crate::trail::all_finite(&[omega_e, flux_wb, l_h])
            || omega_e.abs() > RS_MAX_OMEGA_E_RAD_S
        {
            return duty_pred;
        }

        let back_emf_v = omega_e * (flux_wb + l_h * i_d);
        let r_s_inst = ((v_q - back_emf_v) / i_q).clamp(0.002, 0.5);
        if r_s_inst.is_finite() {
            self.update_flagged_estimate(false, STATUS_RS_VALID, r_s_inst, dt_s, 0.25);
        }
        duty_pred
    }

    fn update_flagged_estimate(
        &mut self,
        is_r_pack: bool,
        bit: u8,
        inst: f32,
        dt_s: f32,
        tau_s: f32,
    ) {
        let already_valid = self.has_flag(bit);
        let slot = if is_r_pack {
            &mut self.r_pack_ohm
        } else {
            &mut self.r_s_est_ohm
        };
        if already_valid {
            crate::trail::lpf_step(slot, inst, dt_s, tau_s);
        } else {
            *slot = inst;
            self.set_flag(bit);
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn dot3(a: &[f32; 3], b: &[f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn diag_cov(r_ii: f32, k_i: f32, p_i: f32, inv_lambda: f32, max_cov: f32) -> f32 {
    ((r_ii - k_i * p_i) * inv_lambda).clamp(1.0e-5, max_cov)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn sym_offdiag_cov(
    r_ij: f32,
    r_ji: f32,
    (k_i, p_j): (f32, f32),
    (k_j, p_i): (f32, f32),
    inv_lambda: f32,
) -> f32 {
    0.5 * ((r_ij - k_i * p_j) + (r_ji - k_j * p_i)) * inv_lambda
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn track_span(min_slot: &mut f32, max_slot: &mut f32, value: f32) {
    *min_slot = min_slot.min(value);
    *max_slot = max_slot.max(value);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trail::{
        AngularVelocity, Current, LongitudinalLoadObserver, ObserverInput, Speed, VehicleSpeed,
    };

    fn make_observer_test_input(
        dt_s: f32,
        v_m_s: f32,
        i_q_meas_a: f32,
        k_t: f32,
        wheel_radius: WheelRadius,
    ) -> ObserverInput {
        ObserverInput {
            dt: VescSeconds::from_seconds(dt_s),
            eligible: true,
            wheelslip: false,
            v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(v_m_s)),
            gyro_axle: AngularVelocity::ZERO,
            i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q_meas_a)),
            torque_constant: TorqueConstant::try_new(k_t).expect("valid torque constant"),
            wheel_radius,
        }
    }

    fn run_online_id_plant_sweep(
        propulsion_gain: f32,
        rolling_drag: f32,
        aero_drag: f32,
        pack_res: f32,
        stator_res: f32,
    ) -> OnlineIdOutput {
        let mut observer = LongitudinalLoadObserver::new();
        let mut tracker = TrailOnlineIdTracker::new();
        let cfg = TrailConfigV1::DEFAULT;
        let psi_f = 0.012_f32;
        let v_ocv = 75.6_f32;
        let dt_s = 0.002_f32;
        let mut v_m_s = 2.0_f32;
        let mut out = OnlineIdOutput::default();

        for step in 0_u16..2_500 {
            let elapsed_s = f32::from(step) * dt_s;
            let i_q_cmd = if step < 400 {
                18.0
            } else {
                12.0 + 22.0 * (2.2 * elapsed_s).sin() + 8.0 * (5.1 * elapsed_s).cos()
            };
            let held_dir = if v_m_s >= 0.0 { 1.0 } else { -1.0 };
            let a_true = propulsion_gain * i_q_cmd
                - rolling_drag * held_dir
                - aero_drag * v_m_s * v_m_s.abs();
            v_m_s = (v_m_s + a_true * dt_s).clamp(0.6, 9.0);
            let obs = observer.step(
                &cfg,
                make_observer_test_input(dt_s, v_m_s, i_q_cmd, 0.4, WheelRadius::DEFAULT),
            );
            let i_batt = if (step / 175) % 2 == 1 { 24.0 } else { 0.0 };
            let erpm = ElectricalSpeed::from_revolutions_per_minute(if step < 400 {
                200.0
            } else {
                v_m_s * 1_200.0
            });
            let omega_e = erpm.as_radians_per_second();
            out = tracker.step(
                &cfg,
                OnlineIdInput {
                    dt: VescSeconds::from_seconds(dt_s),
                    eligible: true,
                    observer_valid: obs.is_primed(),
                    wheelslip: false,
                    v_board: obs.v_board,
                    a_meas_board: obs.a_meas_board,
                    held_dir: obs.held_dir,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q_cmd)),
                    torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                    wheel_radius: WheelRadius::DEFAULT,
                    yaw_rate: WorldYawRate::ZERO,
                    roll: Angle::ZERO,
                    v_bus: InputVoltage::from_volts(v_ocv - pack_res * i_batt),
                    i_batt_unfiltered: InputCurrent::from_amps(i_batt),
                    foc_i_d: Some(DCurrent::ZERO),
                    foc_i_q: Some(QCurrent::from_amps(i_q_cmd)),
                    foc_v_d: Some(DVoltage::ZERO),
                    foc_v_q: Some(QVoltage::from_volts(stator_res * i_q_cmd + omega_e * psi_f)),
                    electrical_speed: erpm,
                    foc_motor_l: Inductance::from_henries(0.000_05),
                    foc_motor_flux_linkage: FluxLinkage::from_webers(psi_f),
                    foc_motor_r: Resistance::from_ohms(0.04),
                    f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                    slip_imu: Some(LongitudinalSlip::ZERO),
                },
            );
        }
        out
    }

    #[test]
    fn online_id_converges_on_perturbed_ka_r_pack_and_elevated_r_s() {
        let out = run_online_id_plant_sweep(0.068, 0.22, 0.006, 0.25, 0.085);
        assert!(out.rls_valid);
        assert!((out.rls_k_a_est - 0.068).abs() < 0.01);
        assert!((out.rls_a_rr_est - 0.22).abs() < 0.12);
        assert!((out.rls_k_v_est - 0.006).abs() < 0.0025);
        assert!(out.r_pack_valid);
        assert!((out.r_pack_ohm - 0.25).abs() < 0.03);
        assert!(out.r_s_valid);
        assert!((out.r_s_est_ohm - 0.085).abs() < 0.01);
        assert!(out.foc_duty_pred > 0.0);
    }

    #[test]
    fn rls_stays_gated_during_steady_hill_cruise_and_high_yaw_carving() {
        let mut observer = LongitudinalLoadObserver::new();
        let mut tracker = TrailOnlineIdTracker::new();
        let cfg = TrailConfigV1::DEFAULT;

        for _ in 0..100 {
            let obs = observer.step(
                &cfg,
                make_observer_test_input(0.002, 4.0, 15.0, 0.4, WheelRadius::DEFAULT),
            );
            let out = tracker.step(
                &cfg,
                OnlineIdInput {
                    dt: VescSeconds::from_seconds(0.002),
                    eligible: true,
                    observer_valid: obs.is_primed(),
                    wheelslip: false,
                    v_board: obs.v_board,
                    a_meas_board: obs.a_meas_board,
                    held_dir: obs.held_dir,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(15.0)),
                    torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                    wheel_radius: WheelRadius::DEFAULT,
                    yaw_rate: WorldYawRate::from_radians_per_second(0.8),
                    roll: Angle::from_degrees(18.0),
                    v_bus: InputVoltage::from_volts(72.0),
                    i_batt_unfiltered: InputCurrent::from_amps(5.0),
                    foc_i_d: None,
                    foc_i_q: None,
                    foc_v_d: None,
                    foc_v_q: None,
                    electrical_speed: ElectricalSpeed::from_revolutions_per_minute(4_000.0),
                    foc_motor_l: Inductance::ZERO,
                    foc_motor_flux_linkage: FluxLinkage::from_webers(0.01),
                    foc_motor_r: Resistance::from_ohms(0.04),
                    f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                    slip_imu: Some(LongitudinalSlip::ZERO),
                },
            );
            assert!(!out.rls_valid);
        }
    }

    #[test]
    fn reset_clears_r_pack_and_r_s_validity_flags() {
        let converged = run_online_id_plant_sweep(0.068, 0.22, 0.006, 0.25, 0.085);
        assert!(converged.r_pack_valid);
        assert!(converged.r_s_valid);

        let mut tracker = TrailOnlineIdTracker::new();
        tracker.set_flag(STATUS_RLS_VALID | STATUS_RPACK_VALID | STATUS_RS_VALID);
        tracker.reset();
        let after = tracker.current_output(&TrailConfigV1::DEFAULT, 0.0);
        assert!(!after.rls_valid);
        assert!(!after.r_pack_valid);
        assert!(!after.r_s_valid);
    }

    #[test]
    fn straight_steady_hill_cruise_withholds_rls_valid_and_negative_r_pack_is_rejected() {
        let mut observer = LongitudinalLoadObserver::new();
        let mut tracker = TrailOnlineIdTracker::new();
        let cfg = TrailConfigV1::DEFAULT;

        for step in 0..200 {
            let obs = observer.step(
                &cfg,
                make_observer_test_input(0.002, 4.0, 15.0, 0.4, WheelRadius::DEFAULT),
            );
            // Positive dv_bus under positive di_batt yields negative -dv_bus/di_batt and must be rejected.
            let i_batt = if step >= 80 { 24.0 } else { 0.0 };
            let v_bus = if step >= 80 { 71.0 } else { 70.0 };
            let out = tracker.step(
                &cfg,
                OnlineIdInput {
                    dt: VescSeconds::from_seconds(0.002),
                    eligible: true,
                    observer_valid: obs.is_primed(),
                    wheelslip: false,
                    v_board: obs.v_board,
                    a_meas_board: obs.a_meas_board,
                    held_dir: obs.held_dir,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(15.0)),
                    torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                    wheel_radius: WheelRadius::DEFAULT,
                    yaw_rate: WorldYawRate::ZERO,
                    roll: Angle::ZERO,
                    v_bus: InputVoltage::from_volts(v_bus),
                    i_batt_unfiltered: InputCurrent::from_amps(i_batt),
                    foc_i_d: None,
                    foc_i_q: None,
                    foc_v_d: None,
                    foc_v_q: None,
                    electrical_speed: ElectricalSpeed::from_revolutions_per_minute(4_000.0),
                    foc_motor_l: Inductance::ZERO,
                    foc_motor_flux_linkage: FluxLinkage::from_webers(0.01),
                    foc_motor_r: Resistance::from_ohms(0.04),
                    f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                    slip_imu: Some(LongitudinalSlip::ZERO),
                },
            );
            assert!(!out.rls_valid);
            assert!(!out.r_pack_valid);
        }
    }

    fn make_online_id_test_input(
        dt_s: f32,
        observer_valid: bool,
        (v_board, a_meas_board, held_dir): (BoardSpeed, Acceleration, f32),
        i_q_meas_a: f32,
        yaw_rate_rad_s: f32,
        roll_deg: f32,
    ) -> OnlineIdInput {
        OnlineIdInput {
            dt: VescSeconds::from_seconds(dt_s),
            eligible: true,
            observer_valid,
            wheelslip: false,
            v_board,
            a_meas_board,
            held_dir,
            i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q_meas_a)),
            torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
            wheel_radius: WheelRadius::DEFAULT,
            yaw_rate: WorldYawRate::from_radians_per_second(yaw_rate_rad_s),
            roll: Angle::from_degrees(roll_deg),
            v_bus: InputVoltage::from_volts(72.0),
            i_batt_unfiltered: InputCurrent::ZERO,
            foc_i_d: None,
            foc_i_q: None,
            foc_v_d: None,
            foc_v_q: None,
            electrical_speed: ElectricalSpeed::from_revolutions_per_minute(
                v_board.as_meters_per_second() * 1_200.0,
            ),
            foc_motor_l: Inductance::from_henries(0.000_05),
            foc_motor_flux_linkage: FluxLinkage::from_webers(0.012),
            foc_motor_r: Resistance::from_ohms(0.04),
            f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
            slip_imu: Some(LongitudinalSlip::ZERO),
        }
    }

    #[test]
    fn rls_throttle_liftoff_does_not_explode_ka() {
        let mut observer = LongitudinalLoadObserver::new();
        let mut tracker = TrailOnlineIdTracker::new();
        let cfg = TrailConfigV1::DEFAULT;
        let dt_s = 0.002_f32;
        let true_k_a = 0.055_f32;
        let true_a_rr = 0.20_f32;
        let true_k_v = 0.004_f32;
        let mut v_m_s = 2.0_f32;
        let mut out = OnlineIdOutput::default();

        // Phase 1: genuine flat-ground excitation so delta_ka converges on `true_k_a`.
        for step in 0_u16..2_000 {
            let t = f32::from(step) * dt_s;
            let i_q_cmd = 14.0 + 16.0 * (2.5 * t).sin();
            let a_true = true_k_a * i_q_cmd - true_a_rr - true_k_v * v_m_s * v_m_s.abs();
            v_m_s = (v_m_s + a_true * dt_s).clamp(0.8, 9.0);
            let obs = observer.step(
                &cfg,
                make_observer_test_input(dt_s, v_m_s, i_q_cmd, 0.4, WheelRadius::DEFAULT),
            );
            out = tracker.step(
                &cfg,
                make_online_id_test_input(
                    dt_s,
                    obs.is_primed(),
                    (obs.v_board, obs.a_meas_board, obs.held_dir),
                    i_q_cmd,
                    0.0,
                    0.0,
                ),
            );
        }
        assert!(out.rls_valid);
        assert!(
            (out.rls_k_a_est - true_k_a).abs() < 0.005,
            "pre-liftoff k_a={} expected={true_k_a}",
            out.rls_k_a_est
        );

        // Phase 2: repeated throttle lift-offs (+25 A -> 0 A, and +2.9 A -> -0.4 A) while
        // `a_meas` decays with `observer_tau_s = 0.12 s`.
        for cycle in 0_u8..4 {
            let lift_steps = if cycle % 2 == 0 { 200_u16 } else { 150_u16 };
            for step in 0_u16..350 {
                let i_q_cmd = if step < 150 {
                    25.0
                } else if cycle % 2 == 0 {
                    0.0
                } else if step < 160 {
                    2.9
                } else {
                    -0.4
                };
                let a_true = true_k_a * i_q_cmd - true_a_rr - true_k_v * v_m_s * v_m_s.abs();
                v_m_s = (v_m_s + a_true * dt_s).clamp(0.8, 9.0);
                let obs = observer.step(
                    &cfg,
                    make_observer_test_input(dt_s, v_m_s, i_q_cmd, 0.4, WheelRadius::DEFAULT),
                );
                // Inject a +0.22 m/s^2 residual offset on the +2.9 -> -0.4 lift-off window
                // matching the Run 4 hardware lag symptom.
                let a_meas = if cycle % 2 == 1 && step >= 150 && step < lift_steps + 100 {
                    Acceleration::from_meters_per_second_squared(
                        obs.a_meas_board.as_meters_per_second_squared().max(0.22),
                    )
                } else {
                    obs.a_meas_board
                };
                out = tracker.step(
                    &cfg,
                    make_online_id_test_input(
                        dt_s,
                        obs.is_primed(),
                        (obs.v_board, a_meas, obs.held_dir),
                        i_q_cmd,
                        0.0,
                        0.0,
                    ),
                );
                assert!(
                    (out.rls_k_a_est - true_k_a).abs() < 0.005,
                    "cycle={cycle} step={step} k_a={} expected={true_k_a}",
                    out.rls_k_a_est
                );
            }
        }
    }

    #[test]
    fn rls_rejects_hard_brake_jerk_aided_carving_circle_and_bump_impulse() {
        let mut observer = LongitudinalLoadObserver::new();
        let mut tracker = TrailOnlineIdTracker::new();
        let cfg = TrailConfigV1::DEFAULT;
        let dt_s = 0.002_f32;
        let true_k_a = 0.055_f32;
        let true_a_rr = 0.20_f32;
        let true_k_v = 0.004_f32;
        let mut v_m_s = 2.0_f32;
        let mut out = OnlineIdOutput::default();

        for step in 0_u16..1_500 {
            let t = f32::from(step) * dt_s;
            let i_q_cmd = 14.0 + 16.0 * (2.5 * t).sin();
            let a_true = true_k_a * i_q_cmd - true_a_rr - true_k_v * v_m_s * v_m_s.abs();
            v_m_s = (v_m_s + a_true * dt_s).clamp(0.8, 9.0);
            let obs = observer.step(
                &cfg,
                make_observer_test_input(dt_s, v_m_s, i_q_cmd, 0.4, WheelRadius::DEFAULT),
            );
            out = tracker.step(
                &cfg,
                make_online_id_test_input(
                    dt_s,
                    obs.is_primed(),
                    (obs.v_board, obs.a_meas_board, obs.held_dir),
                    i_q_cmd,
                    0.0,
                    0.0,
                ),
            );
        }
        let baseline_ka = out.rls_k_a_est;
        let baseline_arr = out.rls_a_rr_est;
        assert!((baseline_ka - true_k_a).abs() < 0.005);

        let v4 = BoardSpeed::from_meters_per_second(4.0);
        // Hard pendulum brake jerk: |a_meas| = 4.5 m/s^2, i_q = -50 A must be completely gated out.
        let brake_in = make_online_id_test_input(
            dt_s,
            true,
            (v4, Acceleration::from_meters_per_second_squared(-4.5), 1.0),
            -50.0,
            0.0,
            0.0,
        );
        for _ in 0..250 {
            let brake_out = tracker.step(&cfg, brake_in);
            assert_f32_eq!(brake_out.rls_k_a_est, baseline_ka);
            assert_f32_eq!(brake_out.rls_a_rr_est, baseline_arr);
        }

        // Carving circle with aided roll = 8.3 deg (even at low yaw rate) must be gated out.
        let carve_in = make_online_id_test_input(
            dt_s,
            true,
            (v4, Acceleration::from_meters_per_second_squared(0.25), 1.0),
            18.0,
            0.15,
            8.3,
        );
        for _ in 0..500 {
            let carve_out = tracker.step(&cfg, carve_in);
            assert_f32_eq!(carve_out.rls_k_a_est, baseline_ka);
            assert_f32_eq!(carve_out.rls_a_rr_est, baseline_arr);
        }

        // 0.5 s mat/bump disturbance within accel gate must not yank `k_a` wildly.
        let bump_in = make_online_id_test_input(
            dt_s,
            true,
            (v4, Acceleration::from_meters_per_second_squared(1.8), 1.0),
            10.0,
            0.0,
            0.0,
        );
        let mut bump_out = out;
        for _ in 0..250 {
            bump_out = tracker.step(&cfg, bump_in);
        }
        assert!(
            (bump_out.rls_k_a_est - baseline_ka).abs() < 0.005,
            "bump shifted k_a from {baseline_ka} to {}",
            bump_out.rls_k_a_est
        );
    }

    #[test]
    fn rls_dt_scaled_forgetting_is_consistent_across_tick_rates() {
        let run_at_dt = |dt_s: f32, steps: u16| -> OnlineIdOutput {
            let mut observer = LongitudinalLoadObserver::new();
            let mut tracker = TrailOnlineIdTracker::new();
            let cfg = TrailConfigV1::DEFAULT;
            let mut v_m_s = 2.0_f32;
            let mut out = OnlineIdOutput::default();
            for step in 0..steps {
                let t = f32::from(step) * dt_s;
                let i_q_cmd = 12.0 + 20.0 * (2.2 * t).sin();
                let a_true = 0.068 * i_q_cmd - 0.22 - 0.006 * v_m_s * v_m_s.abs();
                v_m_s = (v_m_s + a_true * dt_s).clamp(0.6, 9.0);
                let obs = observer.step(
                    &cfg,
                    make_observer_test_input(dt_s, v_m_s, i_q_cmd, 0.4, WheelRadius::DEFAULT),
                );
                out = tracker.step(
                    &cfg,
                    make_online_id_test_input(
                        dt_s,
                        obs.is_primed(),
                        (obs.v_board, obs.a_meas_board, obs.held_dir),
                        i_q_cmd,
                        0.0,
                        0.0,
                    ),
                );
            }
            out
        };

        let out_500hz = run_at_dt(0.002, 2_500);
        let out_250hz = run_at_dt(0.004, 1_250);
        assert!(out_500hz.rls_valid);
        assert!(out_250hz.rls_valid);
        assert!((out_500hz.rls_k_a_est - 0.068).abs() < 0.005);
        assert!((out_250hz.rls_k_a_est - 0.068).abs() < 0.005);
        assert!(
            (out_500hz.rls_k_a_est - out_250hz.rls_k_a_est).abs() < 0.002,
            "500Hz={} 250Hz={}",
            out_500hz.rls_k_a_est,
            out_250hz.rls_k_a_est
        );
    }

    fn assert_parked_and_disable_resets_slew(
        tracker: &mut TrailOnlineIdTracker,
        cfg: &TrailConfigV1,
        expected_est: f32,
        expected_prior: f32,
    ) {
        let parked = tracker.persisted_output(cfg);
        assert!(parked.rls_valid);
        assert_f32_eq!(parked.rls_k_a_est, expected_est);

        let manual_cfg = TrailConfigV1 {
            calibration_id: 7,
            ..*cfg
        };
        assert_eq!(tracker.active_propulsion_gain(&manual_cfg), None);
        let disabled_cfg = TrailConfigV1 {
            auto_calibrate_ka_enable: false,
            ..*cfg
        };
        assert_eq!(tracker.active_propulsion_gain(&disabled_cfg), None);
        assert!(!tracker.persisted_output(&disabled_cfg).rls_valid);
        let reenabled_ka = tracker
            .active_propulsion_gain(cfg)
            .expect("converged gain re-enabled")
            .as_m_s2_per_a();
        assert!(
            (reenabled_ka - expected_prior).abs() < 1.0e-4,
            "disabling auto-calibrate must reset slewed active_k_a to prior {expected_prior}, got {reenabled_ka}"
        );
    }

    #[test]
    fn delta_ka_auto_calibrator_is_hill_immune_converges_from_wrong_weight_and_survives_stops() {
        let true_k_a = 0.059_f32;
        let true_a_rr = 0.18_f32;
        let wheel_radius = WheelRadius::try_new(0.1325).expect("pint radius");
        let k_t = 0.62775_f32;
        let dt_s = 0.002_f32;

        for init_mass_kg in [55.0_f32, 120.0_f32] {
            let mut observer = LongitudinalLoadObserver::new();
            let mut tracker = TrailOnlineIdTracker::new();
            let cfg = TrailConfigV1 {
                mode: crate::trail::TrailMode::TrailFeel,
                auto_calibrate_ka_enable: true,
                mass_kg: init_mass_kg,
                ..TrailConfigV1::DEFAULT
            };
            let mut v_m_s = 2.0_f32;
            let mut out = OnlineIdOutput::default();

            for (phase_idx, grade_load_m_s2) in [0.8_f32, -0.8_f32].into_iter().enumerate() {
                if phase_idx == 1 {
                    tracker.reset_ride_filters();
                    observer.reset();
                }
                for step in 0_u16..2_500 {
                    let t = f32::from(step) * dt_s;
                    let i_q_base = (grade_load_m_s2 + true_a_rr) / true_k_a;
                    let i_q_cmd = i_q_base + 18.0 * (2.4 * t).sin();
                    let a_true = true_k_a * i_q_cmd - true_a_rr - grade_load_m_s2;
                    v_m_s = (v_m_s + a_true * dt_s).clamp(1.0, 8.0);

                    let override_ka = tracker.active_propulsion_gain(&cfg);
                    let obs = observer.step_with_propulsion_gain(
                        &cfg,
                        make_observer_test_input(dt_s, v_m_s, i_q_cmd, k_t, wheel_radius),
                        override_ka,
                    );
                    out = tracker.step(
                        &cfg,
                        OnlineIdInput {
                            dt: VescSeconds::from_seconds(dt_s),
                            eligible: true,
                            observer_valid: obs.is_primed(),
                            wheelslip: false,
                            v_board: obs.v_board,
                            a_meas_board: obs.a_meas_board,
                            held_dir: obs.held_dir,
                            i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q_cmd)),
                            torque_constant: TorqueConstant::try_new(k_t)
                                .expect("valid torque constant"),
                            wheel_radius,
                            yaw_rate: WorldYawRate::ZERO,
                            roll: Angle::ZERO,
                            f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                            slip_imu: Some(LongitudinalSlip::ZERO),
                            ..OnlineIdInput::default()
                        },
                    );
                }
            }

            assert!(out.rls_valid, "init_mass={init_mass_kg} should converge");
            assert!((out.rls_k_a_est - true_k_a).abs() < 0.006);
            let active_ka = tracker
                .active_propulsion_gain(&cfg)
                .expect("active calibrated k_a")
                .as_m_s2_per_a();
            assert!((active_ka - true_k_a).abs() < 0.015);
            let prior = k_t / (wheel_radius.as_meters() * init_mass_kg);
            assert_parked_and_disable_resets_slew(&mut tracker, &cfg, out.rls_k_a_est, prior);
        }
    }

    #[test]
    fn delta_ka_requires_valid_slip_and_pairs_rls_validity() {
        let wheel_radius = WheelRadius::try_new(0.1325).expect("pint radius");
        let k_t = 0.62775_f32;
        let dt_s = 0.002_f32;
        let true_k_a = 0.059_f32;

        let mut observer = LongitudinalLoadObserver::new();
        let mut tracker = TrailOnlineIdTracker::new();
        let cfg = TrailConfigV1 {
            mode: crate::trail::TrailMode::TrailFeel,
            auto_calibrate_ka_enable: true,
            mass_kg: 120.0,
            ..TrailConfigV1::DEFAULT
        };
        let mut v_m_s = 2.0_f32;
        let mut last_out = OnlineIdOutput::default();
        for step in 0_u16..2_000 {
            let t = f32::from(step) * dt_s;
            let i_q_cmd = 14.0 + 18.0 * (2.4 * t).sin();
            v_m_s = (v_m_s + (true_k_a * i_q_cmd - 0.18) * dt_s).clamp(1.0, 8.0);
            let obs = observer.step(
                &cfg,
                make_observer_test_input(dt_s, v_m_s, i_q_cmd, k_t, wheel_radius),
            );
            last_out = tracker.step(
                &cfg,
                OnlineIdInput {
                    dt: VescSeconds::from_seconds(dt_s),
                    eligible: true,
                    observer_valid: obs.is_primed(),
                    wheelslip: false,
                    v_board: obs.v_board,
                    a_meas_board: obs.a_meas_board,
                    held_dir: obs.held_dir,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q_cmd)),
                    torque_constant: TorqueConstant::try_new(k_t).expect("valid torque constant"),
                    wheel_radius,
                    yaw_rate: WorldYawRate::ZERO,
                    roll: Angle::ZERO,
                    f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                    slip_imu: None,
                    ..OnlineIdInput::default()
                },
            );
        }
        assert!(
            !last_out.rls_valid,
            "unconverged delta_ka must not borrow 3-param STATUS_RLS_VALID when slip_imu is None"
        );
        assert_eq!(tracker.active_propulsion_gain(&cfg), None);

        let manual_cfg = TrailConfigV1 {
            calibration_id: 42,
            ..cfg
        };
        let mut manual_observer = LongitudinalLoadObserver::new();
        let mut manual_tracker = TrailOnlineIdTracker::new();
        let mut manual_v_m_s = 2.0_f32;
        let mut manual_out = OnlineIdOutput::default();
        for step in 0_u16..2_000 {
            let t = f32::from(step) * dt_s;
            let i_q_cmd = 14.0 + 18.0 * (2.4 * t).sin();
            manual_v_m_s = (manual_v_m_s + (true_k_a * i_q_cmd - 0.18) * dt_s).clamp(1.0, 8.0);
            let obs = manual_observer.step(
                &manual_cfg,
                make_observer_test_input(dt_s, manual_v_m_s, i_q_cmd, k_t, wheel_radius),
            );
            manual_out = manual_tracker.step(
                &manual_cfg,
                OnlineIdInput {
                    dt: VescSeconds::from_seconds(dt_s),
                    eligible: true,
                    observer_valid: obs.is_primed(),
                    wheelslip: false,
                    v_board: obs.v_board,
                    a_meas_board: obs.a_meas_board,
                    held_dir: obs.held_dir,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q_cmd)),
                    torque_constant: TorqueConstant::try_new(k_t).expect("valid torque constant"),
                    wheel_radius,
                    yaw_rate: WorldYawRate::ZERO,
                    roll: Angle::ZERO,
                    f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                    slip_imu: None,
                    ..OnlineIdInput::default()
                },
            );
        }
        assert!(manual_out.rls_valid);
        assert!((manual_out.rls_k_a_est - true_k_a).abs() < 0.008);
    }

    #[test]
    fn delta_ka_rejects_out_of_corridor_prior() {
        let wheel_radius = WheelRadius::try_new(0.1325).expect("pint radius");
        let dt_s = 0.002_f32;
        for (bad_k_t, bad_mass) in [(0.15_f32, 200.0_f32), (1.8_f32, 25.0_f32)] {
            let mut ooc_obs = LongitudinalLoadObserver::new();
            let mut ooc_tracker = TrailOnlineIdTracker::new();
            let ooc_cfg = TrailConfigV1 {
                mode: crate::trail::TrailMode::TrailFeel,
                auto_calibrate_ka_enable: true,
                mass_kg: bad_mass,
                ..TrailConfigV1::DEFAULT
            };
            let raw_k_a = bad_k_t / (wheel_radius.as_meters() * bad_mass);
            let mut v = 2.0_f32;
            let mut ooc_out = OnlineIdOutput::default();
            for step in 0_u16..2_000 {
                let t = f32::from(step) * dt_s;
                let i_q = 14.0 + 18.0 * (2.4 * t).sin();
                v = (v + (raw_k_a * i_q - 0.18) * dt_s).clamp(1.0, 8.0);
                let obs = ooc_obs.step(
                    &ooc_cfg,
                    make_observer_test_input(dt_s, v, i_q, bad_k_t, wheel_radius),
                );
                ooc_out = ooc_tracker.step(
                    &ooc_cfg,
                    OnlineIdInput {
                        dt: VescSeconds::from_seconds(dt_s),
                        eligible: true,
                        observer_valid: obs.is_primed(),
                        wheelslip: false,
                        v_board: obs.v_board,
                        a_meas_board: obs.a_meas_board,
                        held_dir: obs.held_dir,
                        i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q)),
                        torque_constant: TorqueConstant::try_new(bad_k_t)
                            .expect("valid torque constant"),
                        wheel_radius,
                        yaw_rate: WorldYawRate::ZERO,
                        roll: Angle::ZERO,
                        f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                        slip_imu: Some(LongitudinalSlip::ZERO),
                        ..OnlineIdInput::default()
                    },
                );
            }
            assert!(!ooc_out.rls_valid, "raw_k_a={raw_k_a} must stay disabled");
            assert_eq!(ooc_tracker.active_propulsion_gain(&ooc_cfg), None);
        }
    }
}
