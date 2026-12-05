//! Read-only online plant, battery pack resistance, and FOC stator tracker.
//!
//! All estimates are purely observational for CSV telemetry and never mutate
//! active `TrailConfigV1`, EEPROM, balance loop gains, or motor current limits.

use crate::trail::{TrailConfigV1, WheelRadius};

const RLS_FORGETTING_LAMBDA: f32 = 0.996;
const RLS_MIN_DENOM: f32 = 1.0e-5;
const RLS_MAX_COVARIANCE: f32 = 50.0;
const RLS_AERO_FEATURE_SCALE: f32 = 0.01;

const KA_MIN: f32 = 0.02;
const KA_MAX: f32 = 1.5;
const ARR_MIN: f32 = 0.0;
const ARR_MAX: f32 = 1.5;
const KV_MIN: f32 = 0.0;
const KV_MAX: f32 = 0.05;

const STRAIGHT_MAX_YAW_RAD_S: f32 = 0.35;
const STRAIGHT_MAX_ROLL_DEG: f32 = 10.0;
const RLS_MIN_EXCITATION_IQ_A: f32 = 2.0;
const RLS_MIN_EXCITATION_ACCEL_M_S2: f32 = 0.35;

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
    /// Measured tick period in seconds (`> 0.0`).
    pub dt_s: f32,
    /// True when the board is actively running upright and eligible for online ID.
    pub eligible: bool,
    /// True when longitudinal observer output is primed and valid.
    pub observer_valid: bool,
    /// True while wheelslip protection is active.
    pub wheelslip: bool,
    /// Gyro-compensated longitudinal board speed (`m/s`).
    pub v_board_m_s: f32,
    /// Observer-filtered longitudinal acceleration (`m/s^2`).
    pub a_meas_board_m_s2: f32,
    /// Observer held direction indicator in `[-1.0, 1.0]`.
    pub held_dir: f32,
    /// Directional motor torque current (`A`).
    pub i_q_meas_a: f32,
    /// Effective motor torque constant (`N*m/A`).
    pub torque_constant_nm_per_a: f32,
    /// Validated effective loaded wheel radius (`0.05..=0.50 m`).
    pub wheel_radius: WheelRadius,
    /// World yaw angular rate (`rad/s`) used to gate straight-line RLS updates.
    pub yaw_rate_rad_s: f32,
    /// Board roll angle magnitude/value in degrees used to gate upright RLS updates.
    pub roll_deg: f32,
    /// Input/battery bus voltage (`V`).
    pub v_bus_v: f32,
    /// Unfiltered battery current (`A`).
    pub i_batt_unfiltered_a: f32,
    /// Optional FOC d-axis current (`A`).
    pub foc_i_d_a: Option<f32>,
    /// Optional FOC q-axis current (`A`).
    pub foc_i_q_a: Option<f32>,
    /// Optional FOC d-axis voltage (`V`).
    pub foc_v_d_v: Option<f32>,
    /// Optional FOC q-axis voltage (`V`).
    pub foc_v_q_v: Option<f32>,
    /// Electrical speed magnitude/signed in ERPM.
    pub erpm: f32,
    /// Configured FOC stator inductance (`H`).
    pub foc_motor_l_h: f32,
    /// Configured FOC flux linkage (`Wb`).
    pub foc_motor_flux_linkage_wb: f32,
    /// Configured nominal FOC stator resistance (`Ohm`) used as safe initial prior.
    pub foc_motor_r_ohm: f32,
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

const STATUS_CONFIG_INIT: u8 = 1 << 0;
const STATUS_RLS_VALID: u8 = 1 << 1;
const STATUS_RPACK_PRIMED: u8 = 1 << 2;
const STATUS_RPACK_VALID: u8 = 1 << 3;
const STATUS_RS_VALID: u8 = 1 << 4;

/// Shadow-only 3-parameter RLS + pack resistance + FOC stator tracker.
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
            cov: [[0.5, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, 0.0, 0.5]],
            phi_filt: [0.0; 3],
            i_q_slow_a: 0.0,
            rls_iq_min: f32::INFINITY,
            rls_iq_max: f32::NEG_INFINITY,
            rls_vsq_min: f32::INFINITY,
            rls_vsq_max: f32::NEG_INFINITY,
            rls_accel_min: f32::INFINITY,
            rls_accel_max: f32::NEG_INFINITY,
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

    /// Clear dynamic filter state and session validity while keeping slow priors until explicit reseed.
    pub fn reset(&mut self) {
        self.phi_filt = [0.0; 3];
        self.i_q_slow_a = 0.0;
        self.rls_updates = 0;
        self.rls_iq_min = f32::INFINITY;
        self.rls_iq_max = f32::NEG_INFINITY;
        self.rls_vsq_min = f32::INFINITY;
        self.rls_vsq_max = f32::NEG_INFINITY;
        self.rls_accel_min = f32::INFINITY;
        self.rls_accel_max = f32::NEG_INFINITY;
        self.clear_flag(
            STATUS_CONFIG_INIT
                | STATUS_RLS_VALID
                | STATUS_RPACK_PRIMED
                | STATUS_RPACK_VALID
                | STATUS_RS_VALID,
        );
        self.prev_foc_i_q_a = None;
    }

    fn seed_from_config(&mut self, config: &TrailConfigV1, input: &OnlineIdInput) {
        let valid_mass = config.mass_kg.is_finite() && config.mass_kg > 0.0;
        let propulsion_k_0 = if input.torque_constant_nm_per_a.is_finite()
            && input.torque_constant_nm_per_a > 0.0
            && valid_mass
        {
            (input.torque_constant_nm_per_a / (input.wheel_radius.as_meters() * config.mass_kg))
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
        self.cov = [[0.5, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, 0.0, 0.5]];
        if input.foc_motor_r_ohm.is_finite() && input.foc_motor_r_ohm > 0.0 {
            self.r_s_est_ohm = input.foc_motor_r_ohm;
        }
        self.set_flag(STATUS_CONFIG_INIT);
    }

    /// Advance RLS, pack resistance, and FOC stator resistance shadow estimators.
    #[cfg_attr(target_arch = "arm", inline(never))]
    #[must_use]
    pub fn step(&mut self, config: &TrailConfigV1, input: OnlineIdInput) -> OnlineIdOutput {
        if !input.dt_s.is_finite() || input.dt_s <= 0.0 {
            return self.current_output(0.0);
        }
        if !self.has_flag(STATUS_CONFIG_INIT) {
            self.seed_from_config(config, &input);
        }

        if input.eligible && config.observer_tau_s > 0.0 {
            self.update_rls(config, &input);
        } else {
            self.phi_filt = [0.0; 3];
            self.i_q_slow_a = 0.0;
        }

        self.update_r_pack(&input);
        let foc_duty_pred = self.update_foc(&input);
        self.current_output(foc_duty_pred)
    }

    fn current_output(&self, foc_duty_pred: f32) -> OnlineIdOutput {
        OnlineIdOutput {
            rls_valid: self.has_flag(STATUS_RLS_VALID),
            r_pack_valid: self.has_flag(STATUS_RPACK_VALID),
            r_s_valid: self.has_flag(STATUS_RS_VALID),
            rls_k_a_est: self.theta_scaled[0],
            rls_a_rr_est: self.theta_scaled[1],
            rls_k_v_est: self.theta_scaled[2] * RLS_AERO_FEATURE_SCALE,
            r_pack_ohm: self.r_pack_ohm,
            r_s_est_ohm: self.r_s_est_ohm,
            foc_duty_pred,
        }
    }

    fn update_rls(&mut self, config: &TrailConfigV1, input: &OnlineIdInput) {
        if !crate::trail::all_finite(&[
            input.v_board_m_s,
            input.a_meas_board_m_s2,
            input.i_q_meas_a,
            input.held_dir,
            input.yaw_rate_rad_s,
            input.roll_deg,
        ]) {
            return;
        }

        if !input.observer_valid || input.wheelslip {
            self.phi_filt = [0.0; 3];
            self.i_q_slow_a = 0.0;
            return;
        }

        // Match-filter regressors identically to `LongitudinalLoadObserver::a_meas_board_m_s2`.
        crate::trail::lpf_step(
            &mut self.phi_filt[0],
            input.i_q_meas_a,
            input.dt_s,
            config.observer_tau_s,
        );
        crate::trail::lpf_step(
            &mut self.phi_filt[1],
            -input.held_dir,
            input.dt_s,
            config.observer_tau_s,
        );
        crate::trail::lpf_step(
            &mut self.phi_filt[2],
            -(input.v_board_m_s * input.v_board_m_s.abs()) * RLS_AERO_FEATURE_SCALE,
            input.dt_s,
            config.observer_tau_s,
        );

        let phi0 = self.phi_filt[0];
        crate::trail::lpf_step(&mut self.i_q_slow_a, phi0, input.dt_s, 2.0);

        let straight = input.yaw_rate_rad_s.abs() <= STRAIGHT_MAX_YAW_RAD_S
            && input.roll_deg.abs() <= STRAIGHT_MAX_ROLL_DEG;
        let moving = input.v_board_m_s.abs() >= config.min_speed_m_s.max(0.5);
        let excited = (phi0 - self.i_q_slow_a).abs() >= RLS_MIN_EXCITATION_IQ_A
            || input.a_meas_board_m_s2.abs() >= RLS_MIN_EXCITATION_ACCEL_M_S2;

        if !straight || !moving || !excited {
            return;
        }

        let phi = self.phi_filt;
        let y = input.a_meas_board_m_s2;

        let p_phi = [
            dot3(&self.cov[0], &phi),
            dot3(&self.cov[1], &phi),
            dot3(&self.cov[2], &phi),
        ];

        let quad = dot3(&phi, &p_phi);
        let denom = RLS_FORGETTING_LAMBDA + quad;
        if !denom.is_finite() || denom <= RLS_MIN_DENOM {
            return;
        }
        let inv_denom = 1.0 / denom;
        let k = [
            p_phi[0] * inv_denom,
            p_phi[1] * inv_denom,
            p_phi[2] * inv_denom,
        ];

        let y_hat = dot3(&phi, &self.theta_scaled);
        let err = y - y_hat;
        if !err.is_finite() {
            return;
        }

        self.theta_scaled = [
            (self.theta_scaled[0] + k[0] * err).clamp(KA_MIN, KA_MAX),
            (self.theta_scaled[1] + k[1] * err).clamp(ARR_MIN, ARR_MAX),
            (self.theta_scaled[2] + k[2] * err).clamp(
                KV_MIN / RLS_AERO_FEATURE_SCALE,
                KV_MAX / RLS_AERO_FEATURE_SCALE,
            ),
        ];

        // Covariance update `P <- (P - k * p_phi^T) / lambda`, symmetrized and bounded.
        let row0 = self.cov[0];
        let row1 = self.cov[1];
        let row2 = self.cov[2];
        let n00 = diag_cov(row0[0], k[0], p_phi[0]);
        let n01 = sym_offdiag_cov(row0[1], row1[0], (k[0], p_phi[1]), (k[1], p_phi[0]));
        let n02 = sym_offdiag_cov(row0[2], row2[0], (k[0], p_phi[2]), (k[2], p_phi[0]));
        let n11 = diag_cov(row1[1], k[1], p_phi[1]);
        let n12 = sym_offdiag_cov(row1[2], row2[1], (k[1], p_phi[2]), (k[2], p_phi[1]));
        let n22 = diag_cov(row2[2], k[2], p_phi[2]);
        self.cov = [[n00, n01, n02], [n01, n11, n12], [n02, n12, n22]];

        self.rls_updates = self.rls_updates.saturating_add(1);
        let v_sq = input.v_board_m_s * input.v_board_m_s;
        track_span(&mut self.rls_iq_min, &mut self.rls_iq_max, input.i_q_meas_a);
        track_span(&mut self.rls_vsq_min, &mut self.rls_vsq_max, v_sq);
        track_span(
            &mut self.rls_accel_min,
            &mut self.rls_accel_max,
            input.a_meas_board_m_s2,
        );
        let multi_axis_excited = (self.rls_iq_max - self.rls_iq_min) >= 4.0
            && (self.rls_vsq_max - self.rls_vsq_min) >= 2.0
            && (self.rls_accel_max - self.rls_accel_min) >= 0.5;
        if self.rls_updates >= 20 && multi_axis_excited {
            self.set_flag(STATUS_RLS_VALID);
        }
    }

    fn update_r_pack(&mut self, input: &OnlineIdInput) {
        if !input.v_bus_v.is_finite()
            || !input.i_batt_unfiltered_a.is_finite()
            || input.v_bus_v < RPACK_MIN_VBUS_V
        {
            return;
        }

        if self.has_flag(STATUS_RPACK_PRIMED) {
            let alpha_fast = crate::trail::lpf_alpha(input.dt_s, RPACK_TAU_FAST_S);
            let alpha_base = crate::trail::lpf_alpha(input.dt_s, RPACK_TAU_BASE_S);
            self.v_bus_fast_v += alpha_fast * (input.v_bus_v - self.v_bus_fast_v);
            self.v_bus_base_v += alpha_base * (input.v_bus_v - self.v_bus_base_v);
            self.i_batt_fast_a += alpha_fast * (input.i_batt_unfiltered_a - self.i_batt_fast_a);
            self.i_batt_base_a += alpha_base * (input.i_batt_unfiltered_a - self.i_batt_base_a);

            let di_batt = self.i_batt_fast_a - self.i_batt_base_a;
            let dv_bus = self.v_bus_fast_v - self.v_bus_base_v;
            if di_batt.abs() >= RPACK_MIN_STEP_I_A {
                let r_raw = -dv_bus / di_batt;
                if r_raw.is_finite() && r_raw > 0.0 {
                    let r_inst = r_raw.clamp(0.01, 2.0);
                    self.update_flagged_estimate(
                        true,
                        STATUS_RPACK_VALID,
                        r_inst,
                        input.dt_s,
                        0.15,
                    );
                }
            }
        } else {
            self.v_bus_fast_v = input.v_bus_v;
            self.v_bus_base_v = input.v_bus_v;
            self.i_batt_fast_a = input.i_batt_unfiltered_a;
            self.i_batt_base_a = input.i_batt_unfiltered_a;
            self.set_flag(STATUS_RPACK_PRIMED);
        }
    }

    fn update_foc(&mut self, input: &OnlineIdInput) -> f32 {
        let (Some(i_d), Some(i_q), Some(v_d), Some(v_q)) = (
            input.foc_i_d_a,
            input.foc_i_q_a,
            input.foc_v_d_v,
            input.foc_v_q_v,
        ) else {
            self.prev_foc_i_q_a = None;
            return 0.0;
        };

        if !crate::trail::all_finite(&[i_d, i_q, v_d, v_q]) {
            self.prev_foc_i_q_a = None;
            return 0.0;
        }

        let duty_pred = if input.v_bus_v.is_finite() && input.v_bus_v > 1.0 {
            let v_mag = vescpkg_rs::sqrt(v_d * v_d + v_q * v_q);
            (SQRT_3 * v_mag / input.v_bus_v).clamp(0.0, 1.0)
        } else {
            0.0
        };

        let steady_current = self
            .prev_foc_i_q_a
            .is_some_and(|prev| ((i_q - prev) / input.dt_s).abs() <= RS_MAX_DIQ_DT_A_S);
        self.prev_foc_i_q_a = Some(i_q);

        let omega_e = input.erpm * (core::f32::consts::TAU / 60.0);
        if !steady_current
            || i_q.abs() < RS_MIN_IQ_A
            || i_d.abs() > RS_MAX_ID_A
            || !crate::trail::all_finite(&[
                omega_e,
                input.foc_motor_flux_linkage_wb,
                input.foc_motor_l_h,
            ])
            || omega_e.abs() > RS_MAX_OMEGA_E_RAD_S
        {
            return duty_pred;
        }

        let back_emf_v = omega_e * (input.foc_motor_flux_linkage_wb + input.foc_motor_l_h * i_d);
        let r_s_inst = ((v_q - back_emf_v) / i_q).clamp(0.002, 0.5);
        if r_s_inst.is_finite() {
            self.update_flagged_estimate(false, STATUS_RS_VALID, r_s_inst, input.dt_s, 0.25);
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
fn diag_cov(r_ii: f32, k_i: f32, p_i: f32) -> f32 {
    ((r_ii - k_i * p_i) * (1.0 / RLS_FORGETTING_LAMBDA)).clamp(1.0e-5, RLS_MAX_COVARIANCE)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn sym_offdiag_cov(r_ij: f32, r_ji: f32, (k_i, p_j): (f32, f32), (k_j, p_i): (f32, f32)) -> f32 {
    0.5 * ((r_ij - k_i * p_j) + (r_ji - k_j * p_i)) * (1.0 / RLS_FORGETTING_LAMBDA)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn track_span(min_slot: &mut f32, max_slot: &mut f32, value: f32) {
    *min_slot = min_slot.min(value);
    *max_slot = max_slot.max(value);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trail::{LongitudinalLoadObserver, ObserverInput};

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
                ObserverInput {
                    dt_s,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: v_m_s,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: i_q_cmd,
                    motor_torque_constant_nm_per_a: 0.4,
                    wheel_radius: WheelRadius::DEFAULT,
                },
            );
            let i_batt = if (step / 175) % 2 == 1 { 24.0 } else { 0.0 };
            let erpm = if step < 400 { 200.0 } else { v_m_s * 1_200.0 };
            let omega_e = erpm * (core::f32::consts::TAU / 60.0);
            out = tracker.step(
                &cfg,
                OnlineIdInput {
                    dt_s,
                    eligible: true,
                    observer_valid: obs.valid,
                    wheelslip: false,
                    v_board_m_s: obs.v_board_m_s,
                    a_meas_board_m_s2: obs.a_meas_board_m_s2,
                    held_dir: obs.held_dir,
                    i_q_meas_a: i_q_cmd,
                    torque_constant_nm_per_a: 0.4,
                    wheel_radius: WheelRadius::DEFAULT,
                    yaw_rate_rad_s: 0.0,
                    roll_deg: 0.0,
                    v_bus_v: v_ocv - pack_res * i_batt,
                    i_batt_unfiltered_a: i_batt,
                    foc_i_d_a: Some(0.0),
                    foc_i_q_a: Some(i_q_cmd),
                    foc_v_d_v: Some(0.0),
                    foc_v_q_v: Some(stator_res * i_q_cmd + omega_e * psi_f),
                    erpm,
                    foc_motor_l_h: 0.000_05,
                    foc_motor_flux_linkage_wb: psi_f,
                    foc_motor_r_ohm: 0.04,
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
                ObserverInput {
                    dt_s: 0.002,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: 4.0,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: 15.0,
                    motor_torque_constant_nm_per_a: 0.4,
                    wheel_radius: WheelRadius::DEFAULT,
                },
            );
            let out = tracker.step(
                &cfg,
                OnlineIdInput {
                    dt_s: 0.002,
                    eligible: true,
                    observer_valid: obs.valid,
                    wheelslip: false,
                    v_board_m_s: obs.v_board_m_s,
                    a_meas_board_m_s2: obs.a_meas_board_m_s2,
                    held_dir: obs.held_dir,
                    i_q_meas_a: 15.0,
                    torque_constant_nm_per_a: 0.4,
                    wheel_radius: WheelRadius::DEFAULT,
                    yaw_rate_rad_s: 0.8,
                    roll_deg: 18.0,
                    v_bus_v: 72.0,
                    i_batt_unfiltered_a: 5.0,
                    foc_i_d_a: None,
                    foc_i_q_a: None,
                    foc_v_d_v: None,
                    foc_v_q_v: None,
                    erpm: 4_000.0,
                    foc_motor_l_h: 0.0,
                    foc_motor_flux_linkage_wb: 0.01,
                    foc_motor_r_ohm: 0.04,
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
        let after = tracker.current_output(0.0);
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
                ObserverInput {
                    dt_s: 0.002,
                    eligible: true,
                    wheelslip: false,
                    v_vesc_m_s: 4.0,
                    gyro_axle_rad_s: 0.0,
                    i_q_meas_a: 15.0,
                    motor_torque_constant_nm_per_a: 0.4,
                    wheel_radius: WheelRadius::DEFAULT,
                },
            );
            // Positive dv_bus under positive di_batt yields negative -dv_bus/di_batt and must be rejected.
            let i_batt = if step >= 80 { 24.0 } else { 0.0 };
            let v_bus = if step >= 80 { 71.0 } else { 70.0 };
            let out = tracker.step(
                &cfg,
                OnlineIdInput {
                    dt_s: 0.002,
                    eligible: true,
                    observer_valid: obs.valid,
                    wheelslip: false,
                    v_board_m_s: obs.v_board_m_s,
                    a_meas_board_m_s2: obs.a_meas_board_m_s2,
                    held_dir: obs.held_dir,
                    i_q_meas_a: 15.0,
                    torque_constant_nm_per_a: 0.4,
                    wheel_radius: WheelRadius::DEFAULT,
                    yaw_rate_rad_s: 0.0,
                    roll_deg: 0.0,
                    v_bus_v: v_bus,
                    i_batt_unfiltered_a: i_batt,
                    foc_i_d_a: None,
                    foc_i_q_a: None,
                    foc_v_d_v: None,
                    foc_v_q_v: None,
                    erpm: 4_000.0,
                    foc_motor_l_h: 0.0,
                    foc_motor_flux_linkage_wb: 0.01,
                    foc_motor_r_ohm: 0.04,
                },
            );
            assert!(!out.rls_valid);
            assert!(!out.r_pack_valid);
        }
    }
}
