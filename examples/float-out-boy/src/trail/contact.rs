//! Unified 3-channel tire-ground and obstacle contact observer (Phases 1 + 2, strictly read-only).
//!
//! Combines vertical load/freefall (`Channel A`), wheel-vs-IMU & motor-admittance traction/spin
//! (`Channel B`), and impulse/obstacle resistance (`Channel C`) with zero feedback into active
//! balance control, AHRS, Slip-TC, or Online-ID.

use crate::trail::experiments_imu::LatchedLandingInterval;
use crate::trail::landing::{
    DEFAULT_LANDING_EXCESS_G, LandingInput, LandingPhase, LandingSample, TrailLandingDetector,
};
use crate::trail::physics::{
    BodyAccelG, BodyFrame, BodyGyroRadS, BodyLeverArmM, GRAVITY_M_S2, Unitless, Vec3,
    WorldAccelMps2,
};
use crate::trail::{
    Acceleration, AccelerationG, DirectionalMotorCurrent, ImuOrientationSource, PropulsionGain,
    VehicleSpeed, VescSeconds, WheelRadius, all_finite, lpf_alpha, lpf_step, smoothstep_window,
};
use float_out_boy_protocol::trail_contact::{ContactFlags, ContactRegime, TrailContactTelemetryV1};

const TAU_F_S: f32 = 0.008;
const TAU_M2_S: f32 = 0.052;
const TAU_NZ_S: f32 = 0.020;
const TAU_SPIN_UP_S: f32 = 0.002;
const TAU_SPIN_DN_S: f32 = 0.025;
const TAU_TRAC_DN_S: f32 = 0.005;
const TAU_TRAC_UP_S: f32 = 0.045;
const TAU_V_ENV_UP_S: f32 = 0.040;
const TAU_V_ENV_DN_S: f32 = 0.250;
const TAU_DV_IMP_DECAY_S: f32 = 0.060;
const TAU_E_IMP_DECAY_S: f32 = 0.140;
const TAU_R_BASE_S: f32 = 0.400;
const TAU_OBS_UP_S: f32 = 0.006;
const TAU_OBS_DN_S: f32 = 0.120;
const TAU_OBS_MEM_DECAY_S: f32 = 0.250;

const MIN_HORIZ_PROJ: f32 = 0.25;
const MIN_IQ_ACTIVE_A: f32 = 2.0;
const MAX_CONTIGUOUS_DT_S: f32 = 0.015;
const DIR_HYST_FAST_SPEED_M_S: f32 = 0.15;
const DIR_HYST_SLOW_SPEED_M_S: f32 = 0.02;
const DIR_HYST_DWELL_S: f32 = 0.020;
const MAX_R_GRADE_HELD_G: f32 = 0.35;
const MAX_R_BASE_AGE_S: f32 = 2.0;
const EPISODE_GAP_MERGE_S: f32 = 0.200;
const EPISODE_GE_80MS_S: f32 = 0.080;
const AHRS_HOLD_RELEASE_DWELL_S: f32 = 0.100;
const POST_TIMEOUT_REACQUIRE_DWELL_S: f32 = 0.200;

/// Per-tick typed physical inputs supplied to [`TrailContactObserver::step`].
#[expect(
    clippy::struct_excessive_bools,
    reason = "Wire and runtime boolean gate flags map 1:1 to TrailContactSampleV1 and observer state."
)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactInput {
    /// Measured tick period (`> 0.0 s`).
    pub dt: VescSeconds,
    /// True when trail mode is enabled and ride state is eligible.
    pub eligible: bool,
    /// True when the longitudinal load observer is primed and valid.
    pub observer_valid: bool,
    /// True while stock firmware wheelslip protection is active.
    pub wheelslip_stock: bool,
    /// Attitude orientation source (`Aided` or `Unaided`).
    pub orientation: ImuOrientationSource,
    /// Raw body-frame accelerometer specific force (`g`).
    pub accel: BodyAccelG,
    /// Raw body-frame gyroscope angular velocity (`rad/s`).
    pub gyro: BodyGyroRadS,
    /// Axle-to-IMU body-frame lever arm (`m`).
    pub rho_body: BodyLeverArmM,
    /// Ordered 620 Hz landing interval summary when available.
    pub latched: Option<LatchedLandingInterval>,
    /// Single-sample fallback landing extrema when `latched` is absent.
    pub landing_fallback: Option<LandingSample>,
    /// Uncompensated VESC wheel speed (`m/s`).
    pub v_vesc: VehicleSpeed,
    /// Measured directional q-axis motor current (`A`).
    pub i_q_meas: DirectionalMotorCurrent,
    /// Pre-filter raw free-rolling acceleration (`m/s^2`).
    pub a_free_raw: Acceleration,
    /// Validated propulsion gain `k_a` when available.
    pub propulsion_gain: Option<PropulsionGain>,
    /// True when `k_a` is converged / calibrated.
    pub ka_converged: bool,
    /// Effective loaded wheel radius (`m`).
    pub wheel_radius: WheelRadius,
    /// Sustained terrain load `r_slow` (`m/s^2`).
    pub r_slow: Acceleration,
    /// Observer smoothly held direction factor in `[-1.0, 1.0]`.
    pub held_dir: f32,
    /// True when an AHRS timeout/hold condition requires 200 ms clean dwell before reacquire.
    pub any_ahrs_timed_out: bool,
}

/// Strictly observational output emitted by [`TrailContactObserver::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ContactOutput {
    /// True when all inputs and orientation checks passed and contact scores are valid.
    pub valid: bool,
    /// Discrete priority-ordered contact regime.
    pub regime: ContactRegime,
    /// Detailed contact diagnostic bitflags.
    pub flags: ContactFlags,
    /// Filtered world-vertical normal load `n_z_filt` (`g`).
    pub normal_load: AccelerationG,
    /// Minimum body-frame specific force norm observed (`g`).
    pub accel_norm_min: AccelerationG,
    /// Continuous vertical support weight in `[0.0, 1.0]`.
    pub vertical_support: f32,
    /// Observational low-g unloading score in `[0.0, 1.0]`.
    pub low_g_unloading: f32,
    /// Traction coupling confidence in `[0.0, 1.0]` (`1.0` = coupled, `0.0` = spinning).
    pub traction_coupling: f32,
    /// Unloaded runaway spin confidence in `[0.0, 1.0]`.
    pub runaway_spin_score: f32,
    /// Instantaneous obstacle contact score in `[0.0, 1.0]`.
    pub obstacle_contact: f32,
    /// Decaying obstacle contact memory (`tau = 0.25 s`) in `[0.0, 1.0]`.
    pub obstacle_memory: f32,
    /// Fast wheel-vs-IMU spin slip residual (`m/s^2`).
    pub slip_fast: Acceleration,
    /// Medium-cascade wheel-vs-IMU slip residual (`m/s^2`).
    pub slip_med: Acceleration,
    /// Motor-vs-IMU obstacle admittance excess above rolling baseline (`m/s^2`).
    pub admittance_excess: Acceleration,
    /// Ratio `|a_motor_f| / (s_q * a_wheel_f)` during aligned positive acceleration.
    pub apparent_mass_ratio: Option<f32>,
    /// Combined trust weight in `[0.0, 1.0]` for kinematics-aided AHRS.
    pub kinematics_aid_trust: f32,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum PrimeState {
    #[default]
    Unprimed,
    Primed,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum DriveAlignState {
    #[default]
    Coast,
    OpposingBraking,
    MotoringAligned,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum RBaseState {
    #[default]
    Unset,
    Valid {
        dir: f32,
        value: f32,
        age_s: f32,
    },
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum AhrsHoldState {
    #[default]
    Clear,
    Active,
}

#[derive(Debug, Clone, Copy)]
struct KinematicStepState {
    dt_s: f32,
    v_board: f32,
    v_abs: f32,
    i_q: f32,
    d: f32,
    s_q: f32,
    is_aided: bool,
    motoring_aligned: bool,
    dfz_f: f32,
    n_z_f: f32,
    a_horiz_f: f32,
    a_imu_roll_f: f32,
}

#[derive(Debug, Clone, Copy)]
struct ChannelAStep {
    air_confirmed: bool,
    touchdown_active: bool,
    rising_touchdown: bool,
    landing_sample: Option<LandingSample>,
    w_load: f32,
    accel_norm_min: AccelerationG,
    low_g_unloading: f32,
}

#[derive(Debug, Clone, Copy)]
struct ChannelBStep {
    runaway_spin: bool,
    e_spin_f: f32,
    r_slip_m: f32,
    apparent_mass_ratio: Option<f32>,
}

#[derive(Debug, Clone, Copy)]
struct ChannelCStep {
    r_step: f32,
    motoring_pushing: bool,
    u_block_imp: f32,
    u_block_rolled: f32,
    resistance_ambiguous: bool,
}

/// Stateful unified 3-channel tire-ground and obstacle contact observer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailContactObserver {
    prime_state: PrimeState,
    prev_wheel_radius: Option<WheelRadius>,
    prev_v_board: f32,
    a_f_w: [f32; 3],
    a_wheel_f: f32,
    a_motor_f: f32,
    a_wheel_m: f32,
    a_imu_roll_m: f32,
    a_motor_m: f32,
    a_imu_roll_f_prev: f32,
    r_grade_held: f32,
    dir_hyst: f32,
    dir_flip_dwell_s: f32,
    drive_align: DriveAlignState,
    prev_s_q: f32,
    sensing_landing: TrailLandingDetector,
    prev_landing_phase: LandingPhase,
    n_z_filt: f32,
    c_spin: f32,
    c_trac: f32,
    v_pre_env: f32,
    dv_imp: f32,
    e_imp: f32,
    r_base: RBaseState,
    stall_block_dwell_s: f32,
    obstacle_contact: f32,
    obstacle_memory: f32,
    clean_grounded_dwell_s: f32,
    ahrs_hold: AhrsHoldState,
}

impl Default for TrailContactObserver {
    fn default() -> Self {
        Self::new()
    }
}

impl TrailContactObserver {
    /// Construct a fresh unprimed contact observer.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            prime_state: PrimeState::Unprimed,
            prev_wheel_radius: None,
            prev_v_board: 0.0,
            a_f_w: [0.0; 3],
            a_wheel_f: 0.0,
            a_motor_f: 0.0,
            a_wheel_m: 0.0,
            a_imu_roll_m: 0.0,
            a_motor_m: 0.0,
            a_imu_roll_f_prev: 0.0,
            r_grade_held: 0.0,
            dir_hyst: 1.0,
            dir_flip_dwell_s: 0.0,
            drive_align: DriveAlignState::Coast,
            prev_s_q: 1.0,
            sensing_landing: TrailLandingDetector::new(),
            prev_landing_phase: LandingPhase::Grounded,
            n_z_filt: 1.0,
            c_spin: 0.0,
            c_trac: 1.0,
            v_pre_env: 0.0,
            dv_imp: 0.0,
            e_imp: 0.0,
            r_base: RBaseState::Unset,
            stall_block_dwell_s: 0.0,
            obstacle_contact: 0.0,
            obstacle_memory: 0.0,
            clean_grounded_dwell_s: 0.0,
            ahrs_hold: AhrsHoldState::Clear,
        }
    }

    /// Clear all filter, dwell, baseline, and episode-input state.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Advance the 3-channel contact observer by one tick without any control side effects.
    #[cfg_attr(target_arch = "arm", inline(never))]
    #[must_use]
    pub fn step(&mut self, input: &ContactInput) -> ContactOutput {
        let Some(kin) = self.step_kinematic_filters(input) else {
            return ContactOutput::default();
        };
        let ch_a = self.step_channel_a(input, &kin);
        let ch_b = self.step_channel_b(input, &kin, &ch_a);
        let ch_c = self.step_channel_c(input, &kin, &ch_a, &ch_b);
        self.build_contact_output(input, &kin, &ch_a, &ch_b, &ch_c)
    }

    fn prepare_world_kinematics(input: &ContactInput) -> Option<([f32; 3], [f32; 2], f32)> {
        let dt_s = input.dt.as_seconds();
        let v_vesc_mps = input.v_vesc.speed().as_meters_per_second();
        let i_q = input.i_q_meas.current().as_amps();
        let a_motor_raw = input.a_free_raw.as_meters_per_second_squared();
        let r_slow_mps2 = input.r_slow.as_meters_per_second_squared();
        let wheel_r_m = input.wheel_radius.as_meters();
        let inputs_ok = input.eligible
            && all_finite(&[
                dt_s,
                v_vesc_mps,
                i_q,
                a_motor_raw,
                r_slow_mps2,
                input.held_dir,
                wheel_r_m,
            ])
            && dt_s > 0.0
            && wheel_r_m > 0.0
            && input.accel.is_finite()
            && input.gyro.is_finite()
            && input.rho_body.is_finite();
        let unit_quat = inputs_ok
            .then(|| {
                input
                    .orientation
                    .as_imu_orientation()
                    .quaternion()
                    .normalized()
            })
            .flatten()?;
        let mut f_cent_b = input.accel.to_mps2();
        if input.rho_body.is_nonzero() {
            f_cent_b = f_cent_b.sub(input.rho_body.centripetal_accel(input.gyro));
        }
        let a_raw_w = f_cent_b
            .rotate_to_world(unit_quat)
            .sub(WorldAccelMps2::GRAVITY)
            .as_array();
        if !all_finite(&a_raw_w) {
            return None;
        }
        let e_fwd_w = Vec3::<BodyFrame, Unitless>::new([-1.0, 0.0, 0.0])
            .rotate_to_world(unit_quat)
            .as_array();
        let h_norm = vescpkg_rs::sqrt(e_fwd_w[0] * e_fwd_w[0] + e_fwd_w[1] * e_fwd_w[1]);
        if !h_norm.is_finite() || h_norm < MIN_HORIZ_PROJ {
            return None;
        }
        let h_w = [e_fwd_w[0] / h_norm, e_fwd_w[1] / h_norm];
        let v_board = v_vesc_mps - wheel_r_m * input.gyro.as_array()[1];
        Some((a_raw_w, h_w, v_board))
    }

    fn prime_kinematics(
        &mut self,
        input: &ContactInput,
        a_raw_w: [f32; 3],
        h_w: [f32; 2],
        v_board: f32,
        v_abs: f32,
    ) -> f32 {
        self.a_f_w = a_raw_w;
        let dfz_init = self.a_f_w[2];
        let a_horiz_init = self.a_f_w[0] * h_w[0] + self.a_f_w[1] * h_w[1];
        let a_roll_init = self.project_imu_roll(a_horiz_init, dfz_init);
        self.prime_state = PrimeState::Primed;
        self.prev_wheel_radius = Some(input.wheel_radius);
        self.prev_v_board = v_board;
        self.a_wheel_f = a_roll_init;
        self.a_wheel_m = a_roll_init;
        self.a_imu_roll_m = a_roll_init;
        self.a_imu_roll_f_prev = a_roll_init;
        self.a_motor_f = input.a_free_raw.as_meters_per_second_squared();
        self.a_motor_m = self.a_motor_f;
        self.n_z_filt = (dfz_init + GRAVITY_M_S2) / GRAVITY_M_S2;
        self.v_pre_env = v_abs;
        self.dir_hyst = if v_board < 0.0 && v_abs >= DIR_HYST_FAST_SPEED_M_S {
            -1.0
        } else {
            1.0
        };
        a_roll_init
    }

    fn step_kinematic_filters(&mut self, input: &ContactInput) -> Option<KinematicStepState> {
        let Some((a_raw_w, h_w, v_board)) = Self::prepare_world_kinematics(input) else {
            self.reset();
            return None;
        };
        let dt_s = input.dt.as_seconds();
        let i_q = input.i_q_meas.current().as_amps();
        let a_motor_raw = input.a_free_raw.as_meters_per_second_squared();
        let wheel_r_m = input.wheel_radius.as_meters();
        let v_abs = v_board.abs();
        let radius_changed = self
            .prev_wheel_radius
            .is_some_and(|prev| (wheel_r_m - prev.as_meters()).abs() > 1.0e-6);

        let a_imu_roll_f = match self.prime_state {
            PrimeState::Primed => {
                let alpha_f = lpf_alpha(dt_s, TAU_F_S);
                for (slot, raw) in self.a_f_w.iter_mut().zip(a_raw_w) {
                    *slot += alpha_f * (raw - *slot);
                }
                let dfz_f = self.a_f_w[2];
                let a_horiz_f = self.a_f_w[0] * h_w[0] + self.a_f_w[1] * h_w[1];
                self.project_imu_roll(a_horiz_f, dfz_f)
            }
            PrimeState::Unprimed => self.prime_kinematics(input, a_raw_w, h_w, v_board, v_abs),
        };

        let dfz_f = self.a_f_w[2];
        let n_z_f = (dfz_f + GRAVITY_M_S2) / GRAVITY_M_S2;
        let a_horiz_f = self.a_f_w[0] * h_w[0] + self.a_f_w[1] * h_w[1];
        let dir_flipped = self.update_sticky_dir(v_board, v_abs, i_q, dt_s);
        let d = self.dir_hyst;

        let opposing_braking = (i_q.abs() >= MIN_IQ_ACTIVE_A)
            && ((v_abs >= DIR_HYST_SLOW_SPEED_M_S && v_board * i_q < 0.0)
                || (v_abs < DIR_HYST_FAST_SPEED_M_S
                    && ((input.held_dir.abs() >= 0.5 && input.held_dir * i_q < 0.0)
                        || (d * i_q < 0.0))));
        let motoring_aligned =
            (i_q.abs() >= MIN_IQ_ACTIVE_A) && (dt_s <= MAX_CONTIGUOUS_DT_S) && !opposing_braking;
        let s_q = if i_q >= 0.0 { 1.0 } else { -1.0 };
        let exiting_braking = motoring_aligned
            && (self.drive_align == DriveAlignState::OpposingBraking
                || (self.drive_align == DriveAlignState::MotoringAligned
                    && (s_q - self.prev_s_q).abs() > 0.5));

        if dir_flipped || exiting_braking {
            self.a_wheel_m = self.a_imu_roll_m;
            self.a_motor_m = a_motor_raw;
            if exiting_braking {
                self.a_wheel_f = self.a_imu_roll_f_prev;
            }
        }

        let a_wheel_raw = if radius_changed {
            self.prev_wheel_radius = Some(input.wheel_radius);
            self.prev_v_board = v_board;
            a_imu_roll_f
        } else {
            let dv = v_board - self.prev_v_board;
            self.prev_v_board = v_board;
            dv / dt_s
        };

        lpf_step(&mut self.a_wheel_f, a_wheel_raw, dt_s, TAU_F_S);
        lpf_step(&mut self.a_motor_f, a_motor_raw, dt_s, TAU_F_S);
        lpf_step(&mut self.a_wheel_m, self.a_wheel_f, dt_s, TAU_M2_S);
        lpf_step(&mut self.a_imu_roll_m, a_imu_roll_f, dt_s, TAU_M2_S);
        lpf_step(&mut self.a_motor_m, self.a_motor_f, dt_s, TAU_M2_S);

        self.a_imu_roll_f_prev = a_imu_roll_f;
        self.drive_align = if opposing_braking {
            DriveAlignState::OpposingBraking
        } else if motoring_aligned {
            DriveAlignState::MotoringAligned
        } else {
            DriveAlignState::Coast
        };
        self.prev_s_q = s_q;

        Some(KinematicStepState {
            dt_s,
            v_board,
            v_abs,
            i_q,
            d,
            s_q,
            is_aided: input.orientation.is_aided(),
            motoring_aligned,
            dfz_f,
            n_z_f,
            a_horiz_f,
            a_imu_roll_f,
        })
    }

    fn step_channel_a(&mut self, input: &ContactInput, kin: &KinematicStepState) -> ChannelAStep {
        let landing_sample = input
            .latched
            .and_then(|latched| {
                LandingSample::try_new(latched.accel_norm_min, latched.f_z_world_max)
            })
            .or(input.landing_fallback);
        let landing_out = self.sensing_landing.step_with_interval(
            LandingInput {
                dt: input.dt,
                active: input.eligible,
                sample: landing_sample,
            },
            input.latched,
        );
        let rising_touchdown = landing_out.phase == LandingPhase::TouchdownBoost
            && self.prev_landing_phase != LandingPhase::TouchdownBoost;
        self.prev_landing_phase = landing_out.phase;
        let air_confirmed = landing_out.phase == LandingPhase::InAir;
        let touchdown_active = landing_out.phase == LandingPhase::TouchdownBoost;

        lpf_step(&mut self.n_z_filt, kin.n_z_f, kin.dt_s, TAU_NZ_S);
        let w_load = smoothstep_window(self.n_z_filt, 0.35, 0.85);
        let accel_norm_min = landing_sample
            .map(LandingSample::accel_norm_min)
            .or_else(|| input.accel.norm_g())
            .unwrap_or(AccelerationG::ZERO);
        let low_g_unloading = if landing_sample.is_some() || input.accel.norm_g().is_some() {
            1.0 - smoothstep_window(accel_norm_min.as_g(), 0.25, 0.45)
        } else {
            0.0
        };

        ChannelAStep {
            air_confirmed,
            touchdown_active,
            rising_touchdown,
            landing_sample,
            w_load,
            accel_norm_min,
            low_g_unloading,
        }
    }

    fn step_channel_b(
        &mut self,
        input: &ContactInput,
        kin: &KinematicStepState,
        ch_a: &ChannelAStep,
    ) -> ChannelBStep {
        let ka_uncertainty = if input.ka_converged {
            0.0
        } else {
            (0.25 * (self.a_motor_f - self.r_grade_held).abs()).min(0.75)
        };
        let sigma_f = 0.70
            + 1.80 / (1.0 + kin.v_abs + 0.5 * kin.v_board * kin.v_board)
            + if kin.is_aided { 0.0 } else { 1.0 }
            + ka_uncertainty;

        let s_drive_f = if kin.motoring_aligned {
            kin.s_q * (self.a_wheel_f - kin.a_imu_roll_f)
        } else {
            0.0
        };
        let s_admit_f = if kin.motoring_aligned {
            if input.propulsion_gain.is_some() {
                kin.s_q * (self.a_wheel_f - (self.a_motor_f - self.r_grade_held))
            } else {
                s_drive_f
            }
        } else {
            0.0
        };
        let e_spin_f = s_drive_f.min(s_admit_f).max(0.0);
        let r_slip_m = if kin.motoring_aligned && kin.is_aided {
            kin.s_q * (self.a_wheel_m - self.a_imu_roll_m)
        } else {
            0.0
        };
        let apparent_mass_ratio = if input.propulsion_gain.is_some()
            && kin.motoring_aligned
            && self.a_motor_f.abs() >= 0.25
            && kin.s_q * self.a_wheel_f >= 0.50
        {
            Some((self.a_motor_f.abs() / (kin.s_q * self.a_wheel_f)).clamp(0.0, 10.0))
        } else {
            None
        };

        let u_runaway = smoothstep_window(e_spin_f, sigma_f + 3.0, sigma_f + 7.0);
        let tau_spin = if u_runaway >= self.c_spin {
            TAU_SPIN_UP_S
        } else {
            TAU_SPIN_DN_S
        };
        lpf_step(&mut self.c_spin, u_runaway, kin.dt_s, tau_spin);
        self.c_spin = self.c_spin.clamp(0.0, 1.0);
        if ch_a.rising_touchdown
            && ((kin.motoring_aligned && e_spin_f <= sigma_f) || kin.i_q.abs() < MIN_IQ_ACTIVE_A)
        {
            self.c_spin = 0.0;
        }
        let runaway_spin = self.c_spin >= 0.70;

        let u_slip_f = smoothstep_window(e_spin_f, sigma_f, sigma_f + 2.4);
        let u_slip_m = if kin.motoring_aligned && kin.is_aided && kin.s_q * self.a_wheel_m > 0.25 {
            smoothstep_window(r_slip_m, 0.85, 2.20)
        } else {
            0.0
        };
        let c_trac_target = (1.0 - u_slip_f.max(0.90 * u_slip_m).max(self.c_spin)).clamp(0.0, 1.0);
        let tau_trac = if c_trac_target < self.c_trac {
            TAU_TRAC_DN_S
        } else {
            TAU_TRAC_UP_S
        };
        lpf_step(&mut self.c_trac, c_trac_target, kin.dt_s, tau_trac);
        self.c_trac = self.c_trac.clamp(0.0, 1.0);

        ChannelBStep {
            runaway_spin,
            e_spin_f,
            r_slip_m,
            apparent_mass_ratio,
        }
    }

    fn step_channel_c(
        &mut self,
        input: &ContactInput,
        kin: &KinematicStepState,
        ch_a: &ChannelAStep,
        ch_b: &ChannelBStep,
    ) -> ChannelCStep {
        let tau_v_env = if kin.v_abs >= self.v_pre_env {
            TAU_V_ENV_UP_S
        } else {
            TAU_V_ENV_DN_S
        };
        lpf_step(&mut self.v_pre_env, kin.v_abs, kin.dt_s, tau_v_env);
        let dv_drop = (self.v_pre_env - kin.v_abs).max(0.0);

        let a_decel_f = (-kin.d * kin.a_horiz_f).max(0.0);
        let a_brake_cmd_f = if input.propulsion_gain.is_some() {
            (-kin.d * self.a_motor_f).max(0.0)
        } else {
            0.0
        };
        let m_brake = if input.ka_converged { 1.10 } else { 1.60 };
        let a_decel_excess_f = (a_decel_f - m_brake * a_brake_cmd_f).max(0.0);

        self.dv_imp = self.dv_imp * vescpkg_rs::exp(-kin.dt_s / TAU_DV_IMP_DECAY_S)
            + (a_decel_excess_f - 2.5).max(0.0) * kin.dt_s;
        let dv_arrest = dv_drop.max(self.dv_imp);

        let vert_ref = kin.dfz_f.max(0.0) + 1.0;
        let decel_hypot =
            vescpkg_rs::sqrt(a_decel_excess_f * a_decel_excess_f + vert_ref * vert_ref);
        let sin_phi_from_vert = if decel_hypot > 1.0e-6 {
            a_decel_excess_f / decel_hypot
        } else {
            0.0
        };
        let u_imp = if self.c_trac > 0.50 && !ch_a.air_confirmed {
            smoothstep_window(a_decel_excess_f, 4.0, 10.0)
                * smoothstep_window(sin_phi_from_vert, 0.45, 0.75)
                * smoothstep_window(dv_arrest, 0.08, 0.25)
        } else {
            0.0
        };
        self.e_imp = u_imp.max(self.e_imp * vescpkg_rs::exp(-kin.dt_s / TAU_E_IMP_DECAY_S));
        self.update_obstacle_resistance(input, kin, ch_a, ch_b, dv_arrest, u_imp)
    }

    fn update_r_base(
        &mut self,
        clean_rolling: bool,
        d: f32,
        r_block_f: f32,
        dt_s: f32,
    ) -> (bool, f32, f32) {
        if clean_rolling {
            self.r_base = match self.r_base {
                RBaseState::Valid { dir, mut value, .. } if (dir - d).abs() <= 0.5 => {
                    lpf_step(&mut value, r_block_f, dt_s, TAU_R_BASE_S);
                    RBaseState::Valid {
                        dir,
                        value,
                        age_s: 0.0,
                    }
                }
                _ => RBaseState::Valid {
                    dir: d,
                    value: r_block_f,
                    age_s: 0.0,
                },
            };
        } else if let RBaseState::Valid { dir, value, age_s } = self.r_base {
            self.r_base = RBaseState::Valid {
                dir,
                value,
                age_s: (age_s + dt_s).min(10.0),
            };
        }
        match self.r_base {
            RBaseState::Valid { value, age_s, .. } => (true, value, age_s),
            RBaseState::Unset => (false, 0.0, 0.0),
        }
    }

    fn update_obstacle_resistance(
        &mut self,
        input: &ContactInput,
        kin: &KinematicStepState,
        ch_a: &ChannelAStep,
        ch_b: &ChannelBStep,
        dv_arrest: f32,
        u_imp: f32,
    ) -> ChannelCStep {
        let motoring_pushing = (kin.d * kin.i_q >= MIN_IQ_ACTIVE_A)
            && (kin.dt_s <= MAX_CONTIGUOUS_DT_S)
            && input.propulsion_gain.is_some();
        let r_block_f = kin.d * (self.a_motor_f - kin.a_imu_roll_f);

        let clean_rolling = self.c_trac >= 0.85
            && kin.v_abs >= 0.80
            && self.obstacle_contact < 0.25
            && self.e_imp < 0.15
            && !ch_a.air_confirmed
            && ch_a.w_load >= 0.75;
        let (r_base_valid, r_base_val, r_base_age_s) =
            self.update_r_base(clean_rolling, kin.d, r_block_f, kin.dt_s);
        let r_step = if r_base_valid {
            (r_block_f - r_base_val.max(0.0)).max(0.0)
        } else {
            r_block_f.max(0.0)
        };
        self.stall_block_dwell_s =
            if motoring_pushing && kin.v_abs < 0.35 && r_block_f >= 1.20 && self.c_trac >= 0.80 {
                self.stall_block_dwell_s + kin.dt_s
            } else {
                0.0
            };

        let u_step = smoothstep_window(
            r_step,
            if input.ka_converged { 1.0 } else { 1.5 },
            if input.ka_converged { 2.2 } else { 2.7 },
        );
        let u_stall = 1.0 - smoothstep_window(kin.v_abs, 0.20, 0.50);
        let u_block_imp = self.c_trac * u_step * self.e_imp;
        let u_block_rolled = if motoring_pushing
            && r_base_valid
            && r_base_age_s <= MAX_R_BASE_AGE_S
            && ((dv_arrest >= 0.15 && kin.v_abs < 0.35) || self.stall_block_dwell_s >= 0.10)
        {
            self.c_trac * u_stall * u_step * smoothstep_window(r_block_f, 1.2, 2.4)
        } else {
            0.0
        };
        let u_climb = self.e_imp
            * self.c_trac
            * smoothstep_window(r_block_f, 1.2, 2.2)
            * smoothstep_window(self.n_z_filt, 1.08, 1.40);

        if ch_a.air_confirmed || ch_b.runaway_spin {
            self.e_imp = 0.0;
            lpf_step(&mut self.obstacle_contact, 0.0, kin.dt_s, TAU_OBS_DN_S);
            self.obstacle_memory = 0.0;
        } else {
            let obs_target = u_imp.max(u_block_imp).max(u_block_rolled).max(u_climb);
            let tau_obs = if obs_target >= self.obstacle_contact {
                TAU_OBS_UP_S
            } else {
                TAU_OBS_DN_S
            };
            lpf_step(&mut self.obstacle_contact, obs_target, kin.dt_s, tau_obs);
            self.obstacle_memory = self
                .obstacle_contact
                .max(self.obstacle_memory * vescpkg_rs::exp(-kin.dt_s / TAU_OBS_MEM_DECAY_S));
        }
        self.obstacle_contact = self.obstacle_contact.clamp(0.0, 1.0);
        self.obstacle_memory = self.obstacle_memory.clamp(0.0, 1.0);

        ChannelCStep {
            r_step,
            motoring_pushing,
            u_block_imp,
            u_block_rolled,
            resistance_ambiguous: !kin.motoring_aligned
                || input.propulsion_gain.is_none()
                || !r_base_valid
                || r_base_age_s > MAX_R_BASE_AGE_S,
        }
    }

    fn build_contact_output(
        &mut self,
        input: &ContactInput,
        kin: &KinematicStepState,
        ch_a: &ChannelAStep,
        ch_b: &ChannelBStep,
        ch_c: &ChannelCStep,
    ) -> ContactOutput {
        let cleanly_grounded = self.c_trac >= 0.85
            && self.c_spin < 0.15
            && self.obstacle_contact < 0.25
            && self.e_imp < 0.15
            && !ch_a.air_confirmed;
        if cleanly_grounded {
            let max_grade = MAX_R_GRADE_HELD_G * GRAVITY_M_S2;
            self.r_grade_held = input
                .r_slow
                .as_meters_per_second_squared()
                .clamp(-max_grade, max_grade);
        }

        let clean_for_ahrs = cleanly_grounded
            && !ch_a.touchdown_active
            && ch_a.w_load >= 0.75
            && !input.wheelslip_stock;
        if clean_for_ahrs {
            self.clean_grounded_dwell_s = (self.clean_grounded_dwell_s + kin.dt_s).min(1.0);
        } else {
            self.clean_grounded_dwell_s = 0.0;
        }
        let post_timeout_reacquire_ready =
            self.clean_grounded_dwell_s >= POST_TIMEOUT_REACQUIRE_DWELL_S;

        let hold_trigger = ch_a.air_confirmed
            || ch_b.runaway_spin
            || self.obstacle_contact >= 0.60
            || self.e_imp >= 0.50
            || self.c_trac < 0.50
            || input.wheelslip_stock;
        if hold_trigger {
            self.ahrs_hold = AhrsHoldState::Active;
        } else if self.clean_grounded_dwell_s >= AHRS_HOLD_RELEASE_DWELL_S {
            self.ahrs_hold = AhrsHoldState::Clear;
        }
        let ahrs_hold_request = self.ahrs_hold == AhrsHoldState::Active
            || (input.any_ahrs_timed_out && !post_timeout_reacquire_ready);

        let kinematics_aid_trust = if ahrs_hold_request {
            0.0
        } else {
            (ch_a.w_load
                * self.c_trac
                * (1.0 - self.obstacle_contact).clamp(0.0, 1.0)
                * if kin.is_aided { 1.0 } else { 0.5 })
            .clamp(0.0, 1.0)
        };

        let impact_vertical = ch_a.touchdown_active
            || ch_a.landing_sample.is_some_and(|sample| {
                sample.f_z_world_max().excess_over_gravity_g() > DEFAULT_LANDING_EXCESS_G
            });
        let impact_horizontal = self.e_imp >= 0.50;
        let obstacle_blocked = ch_c.u_block_imp >= 0.50
            || ch_c.u_block_rolled >= 0.50
            || self.stall_block_dwell_s >= 0.10;

        let flags = ContactFlags::EMPTY
            .with_set(ContactFlags::AIRBORNE_CONFIRMED, ch_a.air_confirmed)
            .with_set(ContactFlags::IMPACT_VERTICAL, impact_vertical)
            .with_set(ContactFlags::IMPACT_HORIZONTAL, impact_horizontal)
            .with_set(ContactFlags::RUNAWAY_SPIN, ch_b.runaway_spin)
            .with_set(ContactFlags::OBSTACLE_BLOCKED, obstacle_blocked)
            .with_set(ContactFlags::AIDED_ORIENTATION, kin.is_aided)
            .with_set(ContactFlags::LOW_SPEED_FLOOR, kin.v_abs < 0.50)
            .with_set(
                ContactFlags::RESISTANCE_AMBIGUOUS,
                ch_c.resistance_ambiguous,
            )
            .with_set(
                ContactFlags::APPARENT_MASS_VALID,
                ch_b.apparent_mass_ratio.is_some(),
            )
            .with_set(ContactFlags::KA_UNCALIBRATED, !input.ka_converged)
            .with_set(ContactFlags::AHRS_HOLD_REQUEST, ahrs_hold_request)
            .with_set(
                ContactFlags::POST_TIMEOUT_REACQUIRE_READY,
                post_timeout_reacquire_ready,
            );

        let regime = self.resolve_regime(ch_a, ch_b, input.wheelslip_stock);
        let admittance_excess_mps2 = if ch_c.motoring_pushing {
            ch_c.r_step
        } else {
            0.0
        };

        ContactOutput {
            valid: true,
            regime,
            flags,
            normal_load: AccelerationG::from_g(self.n_z_filt),
            accel_norm_min: ch_a.accel_norm_min,
            vertical_support: ch_a.w_load,
            low_g_unloading: ch_a.low_g_unloading,
            traction_coupling: self.c_trac,
            runaway_spin_score: self.c_spin,
            obstacle_contact: self.obstacle_contact,
            obstacle_memory: self.obstacle_memory,
            slip_fast: Acceleration::from_meters_per_second_squared(ch_b.e_spin_f),
            slip_med: Acceleration::from_meters_per_second_squared(ch_b.r_slip_m),
            admittance_excess: Acceleration::from_meters_per_second_squared(admittance_excess_mps2),
            apparent_mass_ratio: ch_b.apparent_mass_ratio,
            kinematics_aid_trust,
        }
    }

    const fn resolve_regime(
        &self,
        ch_a: &ChannelAStep,
        ch_b: &ChannelBStep,
        wheelslip_stock: bool,
    ) -> ContactRegime {
        if ch_a.air_confirmed {
            ContactRegime::Airborne
        } else if ch_a.touchdown_active {
            ContactRegime::Touchdown
        } else if ch_b.runaway_spin {
            ContactRegime::UnloadedSpin
        } else if self.obstacle_contact >= 0.60 {
            ContactRegime::ObstacleContact
        } else if self.c_trac < 0.50 || wheelslip_stock {
            ContactRegime::WheelSlip
        } else if ch_a.w_load < 0.75 {
            ContactRegime::Deweighted
        } else {
            ContactRegime::Grounded
        }
    }

    fn project_imu_roll(&self, a_horiz_f: f32, dfz_f: f32) -> f32 {
        let s_gamma = (self.r_grade_held / GRAVITY_M_S2).clamp(-1.0, 1.0);
        let c_gamma = vescpkg_rs::sqrt((1.0 - s_gamma * s_gamma).max(0.0));
        c_gamma * a_horiz_f + s_gamma * dfz_f
    }

    fn update_sticky_dir(&mut self, v_board: f32, v_abs: f32, i_q: f32, dt_s: f32) -> bool {
        let mut flipped = false;
        if v_abs >= DIR_HYST_FAST_SPEED_M_S {
            let target = if v_board >= 0.0 { 1.0 } else { -1.0 };
            if (target - self.dir_hyst).abs() > 0.5 {
                self.dir_hyst = target;
                flipped = true;
            }
            self.dir_flip_dwell_s = 0.0;
        } else if v_abs >= DIR_HYST_SLOW_SPEED_M_S
            && v_board * i_q > 0.0
            && i_q.abs() >= MIN_IQ_ACTIVE_A
        {
            let target = if v_board >= 0.0 { 1.0 } else { -1.0 };
            if (target - self.dir_hyst).abs() > 0.5 {
                self.dir_flip_dwell_s += dt_s;
                if self.dir_flip_dwell_s >= DIR_HYST_DWELL_S {
                    self.dir_hyst = target;
                    flipped = true;
                    self.dir_flip_dwell_s = 0.0;
                }
            } else {
                self.dir_flip_dwell_s = 0.0;
            }
        } else {
            self.dir_flip_dwell_s = 0.0;
        }
        if flipped {
            self.r_base = RBaseState::Unset;
        }
        flipped
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum EpisodeState {
    #[default]
    Idle,
    Active {
        duration_s: f32,
        counted_ge_80ms: bool,
    },
    GapWait {
        duration_s: f32,
        gap_s: f32,
        counted_ge_80ms: bool,
    },
}

impl EpisodeState {
    fn step(
        &mut self,
        is_active: bool,
        dt_s: f32,
        opened_count: &mut u16,
        ge_80ms_count: &mut u16,
        interval_max_ms: &mut u16,
    ) {
        match *self {
            Self::Idle => {
                if is_active {
                    *opened_count = opened_count.saturating_add(1);
                    let counted = dt_s >= EPISODE_GE_80MS_S;
                    if counted {
                        *ge_80ms_count = ge_80ms_count.saturating_add(1);
                    }
                    *interval_max_ms = (*interval_max_ms).max(duration_s_to_ms(dt_s));
                    *self = Self::Active {
                        duration_s: dt_s,
                        counted_ge_80ms: counted,
                    };
                }
            }
            Self::Active {
                duration_s,
                mut counted_ge_80ms,
            } => {
                if is_active {
                    let next_dur = duration_s + dt_s;
                    if !counted_ge_80ms && next_dur >= EPISODE_GE_80MS_S {
                        *ge_80ms_count = ge_80ms_count.saturating_add(1);
                        counted_ge_80ms = true;
                    }
                    *interval_max_ms = (*interval_max_ms).max(duration_s_to_ms(next_dur));
                    *self = Self::Active {
                        duration_s: next_dur,
                        counted_ge_80ms,
                    };
                } else if dt_s >= EPISODE_GAP_MERGE_S {
                    *self = Self::Idle;
                } else {
                    *self = Self::GapWait {
                        duration_s,
                        gap_s: dt_s,
                        counted_ge_80ms,
                    };
                }
            }
            Self::GapWait {
                duration_s,
                gap_s,
                mut counted_ge_80ms,
            } => {
                if is_active {
                    let next_dur = duration_s + dt_s;
                    if !counted_ge_80ms && next_dur >= EPISODE_GE_80MS_S {
                        *ge_80ms_count = ge_80ms_count.saturating_add(1);
                        counted_ge_80ms = true;
                    }
                    *interval_max_ms = (*interval_max_ms).max(duration_s_to_ms(next_dur));
                    *self = Self::Active {
                        duration_s: next_dur,
                        counted_ge_80ms,
                    };
                } else {
                    let next_gap = gap_s + dt_s;
                    if next_gap >= EPISODE_GAP_MERGE_S {
                        *self = Self::Idle;
                    } else {
                        *self = Self::GapWait {
                            duration_s,
                            gap_s: next_gap,
                            counted_ge_80ms,
                        };
                    }
                }
            }
        }
    }
}

fn duration_s_to_ms(seconds: f32) -> u16 {
    if !seconds.is_finite() || seconds <= 0.0 {
        return 0;
    }
    let ms = vesc_protocol::buffer::saturating_trunc_f32_to_u32(seconds * 1000.0 + 0.5);
    u16::try_from(ms).unwrap_or(u16::MAX)
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct ContactValidExtrema {
    traction_coupling_min: f32,
    runaway_spin_max: f32,
    obstacle_contact_max: f32,
    admittance_excess_max_mps2: f32,
    slip_med_max_mps2: f32,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct ContactIntervalMetrics {
    sample_count: u16,
    flags_latched: ContactFlags,
    valid_extrema: Option<ContactValidExtrema>,
    unloaded_spin_episodes: u16,
    airborne_episodes: u16,
    obstacle_episodes_total: u16,
    obstacle_episodes_ge_80ms: u16,
    obstacle_max_episode_ms: u16,
    unloaded_spin_max_episode_ms: u16,
}

/// Independent cmd `48` interval-latched telemetry & episode accumulator for [`TrailContactObserver`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailContactTelemetryAccumulator {
    reset_generation: u16,
    latest: ContactOutput,
    interval: Option<ContactIntervalMetrics>,
    unloaded_spin_ep: EpisodeState,
    airborne_ep: EpisodeState,
    obstacle_ep: EpisodeState,
}

impl Default for TrailContactTelemetryAccumulator {
    fn default() -> Self {
        Self::new()
    }
}

impl TrailContactTelemetryAccumulator {
    /// Construct a fresh zeroed accumulator.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            reset_generation: 0,
            latest: ContactOutput {
                valid: false,
                regime: ContactRegime::Grounded,
                flags: ContactFlags::EMPTY,
                normal_load: AccelerationG::ZERO,
                accel_norm_min: AccelerationG::ZERO,
                vertical_support: 0.0,
                low_g_unloading: 0.0,
                traction_coupling: 0.0,
                runaway_spin_score: 0.0,
                obstacle_contact: 0.0,
                obstacle_memory: 0.0,
                slip_fast: Acceleration::ZERO,
                slip_med: Acceleration::ZERO,
                admittance_excess: Acceleration::ZERO,
                apparent_mass_ratio: None,
                kinematics_aid_trust: 0.0,
            },
            interval: None,
            unloaded_spin_ep: EpisodeState::Idle,
            airborne_ep: EpisodeState::Idle,
            obstacle_ep: EpisodeState::Idle,
        }
    }

    /// Return the current monotonic disengage/reset generation counter.
    #[must_use]
    pub const fn reset_generation(&self) -> u16 {
        self.reset_generation
    }

    /// Record a disengage/reset transition once, incrementing `reset_generation` and closing open episodes.
    pub fn note_reset(&mut self) {
        self.reset_generation = self.reset_generation.wrapping_add(1);
        self.latest = ContactOutput::default();
        self.unloaded_spin_ep = EpisodeState::Idle;
        self.airborne_ep = EpisodeState::Idle;
        self.obstacle_ep = EpisodeState::Idle;
    }

    /// Fold one control tick's [`ContactOutput`] into cmd 48 interval peaks and episode counters.
    pub fn record_tick(&mut self, output: ContactOutput, dt: VescSeconds) {
        self.latest = output;
        let metrics = self.interval.get_or_insert(ContactIntervalMetrics {
            sample_count: 0,
            flags_latched: ContactFlags::EMPTY,
            valid_extrema: None,
            unloaded_spin_episodes: 0,
            airborne_episodes: 0,
            obstacle_episodes_total: 0,
            obstacle_episodes_ge_80ms: 0,
            obstacle_max_episode_ms: 0,
            unloaded_spin_max_episode_ms: 0,
        });
        metrics.sample_count = metrics.sample_count.saturating_add(1);
        let dt_s = dt.as_seconds();
        let valid_dt = if dt_s.is_finite() && dt_s > 0.0 {
            dt_s
        } else {
            0.0
        };

        if output.valid {
            metrics.flags_latched |= output.flags;
            let admit = output.admittance_excess.as_meters_per_second_squared();
            let slip_m = output.slip_med.as_meters_per_second_squared();
            metrics.valid_extrema = Some(match metrics.valid_extrema {
                Some(prev) => ContactValidExtrema {
                    traction_coupling_min: prev.traction_coupling_min.min(output.traction_coupling),
                    runaway_spin_max: prev.runaway_spin_max.max(output.runaway_spin_score),
                    obstacle_contact_max: prev.obstacle_contact_max.max(output.obstacle_contact),
                    admittance_excess_max_mps2: prev.admittance_excess_max_mps2.max(admit),
                    slip_med_max_mps2: prev.slip_med_max_mps2.max(slip_m),
                },
                None => ContactValidExtrema {
                    traction_coupling_min: output.traction_coupling,
                    runaway_spin_max: output.runaway_spin_score,
                    obstacle_contact_max: output.obstacle_contact,
                    admittance_excess_max_mps2: admit,
                    slip_med_max_mps2: slip_m,
                },
            });
        }

        let spin_active = output.valid
            && (output.regime == ContactRegime::UnloadedSpin
                || output.flags.contains(ContactFlags::RUNAWAY_SPIN));
        let mut ignored_ge_80 = 0_u16;
        self.unloaded_spin_ep.step(
            spin_active,
            valid_dt,
            &mut metrics.unloaded_spin_episodes,
            &mut ignored_ge_80,
            &mut metrics.unloaded_spin_max_episode_ms,
        );

        let air_active = output.valid
            && (output.regime == ContactRegime::Airborne
                || output.flags.contains(ContactFlags::AIRBORNE_CONFIRMED));
        let mut ignored_air_ge_80 = 0_u16;
        let mut ignored_air_max = 0_u16;
        self.airborne_ep.step(
            air_active,
            valid_dt,
            &mut metrics.airborne_episodes,
            &mut ignored_air_ge_80,
            &mut ignored_air_max,
        );

        let obs_active = output.valid
            && (output.regime == ContactRegime::ObstacleContact || output.obstacle_contact >= 0.60);
        self.obstacle_ep.step(
            obs_active,
            valid_dt,
            &mut metrics.obstacle_episodes_total,
            &mut metrics.obstacle_episodes_ge_80ms,
            &mut metrics.obstacle_max_episode_ms,
        );
    }

    /// Snapshot cmd 48 telemetry and reset interval peaks/episode counters without touching cmd 47.
    pub fn take_snapshot(&mut self, device_time_us: u64) -> TrailContactTelemetryV1 {
        let Some(m) = self.interval.take() else {
            return TrailContactTelemetryV1 {
                device_time_us,
                reset_generation: self.reset_generation,
                ..TrailContactTelemetryV1::DEFAULT
            };
        };
        let valid_latest = self.latest.valid;
        TrailContactTelemetryV1 {
            schema_version: float_out_boy_protocol::trail_contact::CONTACT_TELEMETRY_SCHEMA_VERSION,
            device_time_us,
            interval_sample_count: m.sample_count,
            reset_generation: self.reset_generation,
            regime_latest: self.latest.regime,
            valid_latest,
            flags_latest: self.latest.flags,
            flags_latched: m.flags_latched,
            normal_load_g_latest: if valid_latest {
                self.latest.normal_load.as_g()
            } else {
                f32::NAN
            },
            obstacle_memory_latest: if valid_latest {
                self.latest.obstacle_memory
            } else {
                f32::NAN
            },
            traction_coupling_min: m
                .valid_extrema
                .map_or(f32::NAN, |v| v.traction_coupling_min),
            runaway_spin_max: m.valid_extrema.map_or(f32::NAN, |v| v.runaway_spin_max),
            obstacle_contact_max: m.valid_extrema.map_or(f32::NAN, |v| v.obstacle_contact_max),
            admittance_excess_max_mps2: m
                .valid_extrema
                .map_or(f32::NAN, |v| v.admittance_excess_max_mps2),
            slip_med_max_mps2: m.valid_extrema.map_or(f32::NAN, |v| v.slip_med_max_mps2),
            kinematics_aid_trust_latest: if valid_latest {
                self.latest.kinematics_aid_trust
            } else {
                f32::NAN
            },
            apparent_mass_ratio_latest: if valid_latest {
                self.latest.apparent_mass_ratio.unwrap_or(f32::NAN)
            } else {
                f32::NAN
            },
            unloaded_spin_episodes: m.unloaded_spin_episodes,
            airborne_episodes: m.airborne_episodes,
            obstacle_episodes_total: m.obstacle_episodes_total,
            obstacle_episodes_ge_80ms: m.obstacle_episodes_ge_80ms,
            obstacle_max_episode_ms: m.obstacle_max_episode_ms,
            unloaded_spin_max_episode_ms: m.unloaded_spin_max_episode_ms,
        }
    }
}
