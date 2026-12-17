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
    BoardSpeed, BodyAccelG, BodyGyroRadS, BodyLeverArmM, GRAVITY_M_S2, TravelDirection, Unitless,
    Vec3, WorldAccelMps2, WorldFrame,
};
use crate::trail::{
    Acceleration, AccelerationG, DirectionalMotorCurrent, ImuOrientationSource, PropulsionGain,
    Ratio, Speed, VehicleSpeed, VescSeconds, WheelRadius, all_finite, lpf_alpha, lpf_step,
    project_forward_horizontal, smoothstep_window,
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
const MAX_HELD_LOAD_G: f32 = 0.35;
const MAX_R_BASE_AGE_S: f32 = 2.0;
const EPISODE_GAP_MERGE_S: f32 = 0.200;
const EPISODE_GE_80MS_S: f32 = 0.080;
const AHRS_HOLD_RELEASE_DWELL_S: f32 = 0.100;
const POST_TIMEOUT_REACQUIRE_DWELL_S: f32 = 0.200;

/// Validated smoothly held travel direction factor in `[-1.0, 1.0]`.
#[repr(transparent)]
#[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
pub struct HeldDirection(f32);

impl HeldDirection {
    /// Neutral zero held direction (`0.0`).
    pub const ZERO: Self = Self(0.0);
    /// Full forward held direction (`+1.0`).
    pub const FORWARD: Self = Self(1.0);
    /// Full reverse held direction (`-1.0`).
    pub const REVERSE: Self = Self(-1.0);

    /// Construct a validated held direction factor in `[-1.0, 1.0]`.
    #[must_use]
    pub const fn try_new(value: f32) -> Option<Self> {
        if value.is_finite() && value >= -1.0 && value <= 1.0 {
            Some(Self(value))
        } else {
            None
        }
    }

    /// Clamp any finite value to `[-1.0, 1.0]`, falling back to `0.0` on non-finite inputs.
    #[must_use]
    pub const fn clamped(value: f32) -> Self {
        if !value.is_finite() {
            Self::ZERO
        } else if value < -1.0 {
            Self(-1.0)
        } else if value > 1.0 {
            Self(1.0)
        } else {
            Self(value)
        }
    }

    /// Return the scalar factor in `[-1.0, 1.0]`.
    #[must_use]
    pub const fn as_f32(self) -> f32 {
        self.0
    }

    /// True when magnitude is at least `0.5` and sign opposes `i_q_amps`.
    #[must_use]
    pub const fn is_confident_opposite(self, i_q_amps: f32) -> bool {
        (self.0 >= 0.5 || self.0 <= -0.5) && self.0 * i_q_amps < 0.0
    }
}

/// Bounded apparent-mass ratio `|a_motor_f| / (s_q * a_wheel_f)` in `[0.0, 10.0]`.
#[repr(transparent)]
#[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
pub struct ApparentMassRatio(f32);

impl ApparentMassRatio {
    /// Minimum valid apparent-mass ratio (`0.0`).
    pub const MIN: f32 = 0.0;
    /// Maximum valid apparent-mass ratio (`10.0`).
    pub const MAX: f32 = 10.0;

    /// Construct a validated apparent-mass ratio in `[0.0, 10.0]`.
    #[must_use]
    pub const fn try_new(value: f32) -> Option<Self> {
        if value.is_finite() && value >= Self::MIN && value <= Self::MAX {
            Some(Self(value))
        } else {
            None
        }
    }

    /// Clamp any finite value into `[0.0, 10.0]`, returning `None` for non-finite inputs.
    #[must_use]
    pub const fn clamped_finite(value: f32) -> Option<Self> {
        if !value.is_finite() {
            None
        } else if value < Self::MIN {
            Some(Self(Self::MIN))
        } else if value > Self::MAX {
            Some(Self(Self::MAX))
        } else {
            Some(Self(value))
        }
    }

    /// Return the scalar ratio in `[0.0, 10.0]`.
    #[must_use]
    pub const fn as_ratio(self) -> f32 {
        self.0
    }
}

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
    pub held_dir: HeldDirection,
    /// True when an AHRS timeout/hold condition requires 200 ms clean dwell before reacquire.
    pub any_ahrs_timed_out: bool,
}

/// Strictly observational output emitted by [`TrailContactObserver::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ContactOutput {
    /// True when all inputs and orientation checks passed and contact scores are valid.
    pub valid: bool,
    /// True once the rolling-resistance baseline has been initialized from this observer's history.
    pub resistance_baseline_valid: bool,
    /// Discrete priority-ordered contact regime.
    pub regime: ContactRegime,
    /// Detailed contact diagnostic bitflags.
    pub flags: ContactFlags,
    /// Filtered world-vertical normal load `n_z_filt` (`g`).
    pub normal_load: AccelerationG,
    /// Minimum body-frame specific force norm observed (`g`).
    pub accel_norm_min: AccelerationG,
    /// Continuous vertical support weight in `[0.0, 1.0]`.
    pub vertical_support: Ratio,
    /// Observational low-g unloading score in `[0.0, 1.0]`.
    pub low_g_unloading: Ratio,
    /// Traction coupling confidence in `[0.0, 1.0]` (`1.0` = coupled, `0.0` = spinning).
    pub traction_coupling: Ratio,
    /// Unloaded runaway spin confidence in `[0.0, 1.0]`.
    pub runaway_spin_score: Ratio,
    /// Instantaneous obstacle contact score in `[0.0, 1.0]`.
    pub obstacle_contact: Ratio,
    /// Decaying obstacle contact memory (`tau = 0.25 s`) in `[0.0, 1.0]`.
    pub obstacle_memory: Ratio,
    /// Fast wheel-vs-IMU spin slip residual (`m/s^2`).
    pub slip_fast: Acceleration,
    /// Medium-cascade wheel-vs-IMU slip residual (`m/s^2`).
    pub slip_med: Acceleration,
    /// Motor-vs-IMU obstacle admittance excess above rolling baseline (`m/s^2`).
    pub admittance_excess: Acceleration,
    /// Ratio `|a_motor_f| / (s_q * a_wheel_f)` during aligned positive acceleration.
    pub apparent_mass_ratio: Option<ApparentMassRatio>,
    /// Combined trust weight in `[0.0, 1.0]` for kinematics-aided AHRS.
    pub kinematics_aid_trust: Ratio,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) enum PrimeState {
    #[default]
    Unprimed,
    Primed,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) enum DriveAlignState {
    #[default]
    Coast,
    OpposingBraking,
    MotoringAligned,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) enum RBaseState {
    #[default]
    Unset,
    Valid {
        dir: TravelDirection,
        value: Acceleration,
        age_s: f32,
    },
}

impl RBaseState {
    const fn baseline_value(self) -> Option<Acceleration> {
        match self {
            Self::Valid { value, .. } => Some(value),
            Self::Unset => None,
        }
    }

    fn is_fresh(self, max_age_s: f32) -> bool {
        match self {
            Self::Valid { age_s, .. } => age_s <= max_age_s,
            Self::Unset => false,
        }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) enum AhrsHoldState {
    #[default]
    Clear,
    Active,
}

#[derive(Debug, Clone, Copy)]
struct KinematicStepState {
    dt_s: f32,
    v_board: BoardSpeed,
    v_abs: Speed,
    i_q: DirectionalMotorCurrent,
    d: TravelDirection,
    s_q: TravelDirection,
    is_aided: bool,
    motoring_aligned: bool,
    dfz_f: Acceleration,
    n_z_f: AccelerationG,
    a_horiz_f: Acceleration,
    a_imu_roll_f: Acceleration,
}

#[derive(Debug, Clone, Copy)]
struct ChannelAStep {
    air_confirmed: bool,
    touchdown_active: bool,
    rising_touchdown: bool,
    landing_sample: Option<LandingSample>,
    w_load: Ratio,
    accel_norm_min: AccelerationG,
    low_g_unloading: Ratio,
}

#[derive(Debug, Clone, Copy)]
struct ChannelBStep {
    runaway_spin: bool,
    e_spin_f: Acceleration,
    r_slip_m: Acceleration,
    apparent_mass_ratio: Option<ApparentMassRatio>,
}

#[derive(Debug, Clone, Copy)]
struct ChannelCStep {
    r_step: Acceleration,
    motoring_pushing: bool,
    u_block_imp: f32,
    u_block_rolled: f32,
    resistance_ambiguous: bool,
    resistance_baseline_valid: bool,
}

fn lpf_accel(state: &mut Acceleration, target: Acceleration, dt_s: f32, tau_s: f32) {
    let mut raw = state.as_meters_per_second_squared();
    lpf_step(&mut raw, target.as_meters_per_second_squared(), dt_s, tau_s);
    *state = Acceleration::from_meters_per_second_squared(raw);
}

fn lpf_ratio(state: &mut Ratio, target: Ratio, dt_s: f32, tau_s: f32) {
    let mut raw = state.as_ratio();
    lpf_step(&mut raw, target.as_ratio(), dt_s, tau_s);
    *state = Ratio::clamped(raw);
}

/// Stateful unified 3-channel tire-ground and obstacle contact observer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailContactObserver {
    pub(super) prime_state: PrimeState,
    pub(super) prev_wheel_radius: Option<WheelRadius>,
    pub(super) prev_v_board: BoardSpeed,
    pub(super) a_f_w: WorldAccelMps2,
    pub(super) a_wheel_f: Acceleration,
    pub(super) a_motor_f: Acceleration,
    pub(super) a_wheel_m: Acceleration,
    pub(super) a_imu_roll_m: Acceleration,
    pub(super) a_motor_m: Acceleration,
    pub(super) a_imu_roll_f_prev: Acceleration,
    pub(super) external_load_held: Acceleration,
    pub(super) dir_hyst: TravelDirection,
    pub(super) dir_flip_dwell_s: f32,
    pub(super) drive_align: DriveAlignState,
    pub(super) prev_s_q: TravelDirection,
    pub(super) sensing_landing: TrailLandingDetector,
    pub(super) prev_landing_phase: LandingPhase,
    pub(super) n_z_filt: AccelerationG,
    pub(super) c_spin: Ratio,
    pub(super) c_trac: Ratio,
    pub(super) v_pre_env: Speed,
    pub(super) dv_imp: f32,
    pub(super) e_imp: Ratio,
    pub(super) r_base: RBaseState,
    pub(super) stall_block_dwell_s: f32,
    pub(super) obstacle_contact: Ratio,
    pub(super) obstacle_memory: Ratio,
    pub(super) clean_grounded_dwell_s: f32,
    pub(super) ahrs_hold: AhrsHoldState,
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
            prev_v_board: BoardSpeed::ZERO,
            a_f_w: WorldAccelMps2::new([0.0; 3]),
            a_wheel_f: Acceleration::ZERO,
            a_motor_f: Acceleration::ZERO,
            a_wheel_m: Acceleration::ZERO,
            a_imu_roll_m: Acceleration::ZERO,
            a_motor_m: Acceleration::ZERO,
            a_imu_roll_f_prev: Acceleration::ZERO,
            external_load_held: Acceleration::ZERO,
            dir_hyst: TravelDirection::Forward,
            dir_flip_dwell_s: 0.0,
            drive_align: DriveAlignState::Coast,
            prev_s_q: TravelDirection::Forward,
            sensing_landing: TrailLandingDetector::new(),
            prev_landing_phase: LandingPhase::Grounded,
            n_z_filt: AccelerationG::from_g(1.0),
            c_spin: Ratio::ZERO,
            c_trac: Ratio::FULL,
            v_pre_env: Speed::ZERO,
            dv_imp: 0.0,
            e_imp: Ratio::ZERO,
            r_base: RBaseState::Unset,
            stall_block_dwell_s: 0.0,
            obstacle_contact: Ratio::ZERO,
            obstacle_memory: Ratio::ZERO,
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

    fn prepare_world_kinematics(
        input: &ContactInput,
    ) -> Option<(WorldAccelMps2, Vec3<WorldFrame, Unitless>, BoardSpeed)> {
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
                input.held_dir.as_f32(),
                wheel_r_m,
            ])
            && dt_s >= 1.0e-5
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
            .sub(WorldAccelMps2::GRAVITY);
        if !a_raw_w.is_finite() {
            return None;
        }
        let h_w = project_forward_horizontal(unit_quat, MIN_HORIZ_PROJ)?;
        let v_board =
            BoardSpeed::from_meters_per_second(v_vesc_mps - wheel_r_m * input.gyro.as_array()[1]);
        if !v_board.is_finite() {
            return None;
        }
        Some((a_raw_w, h_w, v_board))
    }

    fn prime_kinematics(
        &mut self,
        input: &ContactInput,
        a_raw_w: WorldAccelMps2,
        h_w: Vec3<WorldFrame, Unitless>,
        v_board: BoardSpeed,
        v_abs: Speed,
    ) -> Acceleration {
        self.a_f_w = a_raw_w;
        // Residual load cannot supply the missing geometric grade.
        let a_roll_init = h_w.dot_accel(self.a_f_w);
        self.prime_state = PrimeState::Primed;
        self.prev_wheel_radius = Some(input.wheel_radius);
        self.prev_v_board = v_board;
        self.a_wheel_f = a_roll_init;
        self.a_wheel_m = a_roll_init;
        self.a_imu_roll_m = a_roll_init;
        self.a_imu_roll_f_prev = a_roll_init;
        self.a_motor_f = input.a_free_raw;
        self.a_motor_m = input.a_free_raw;
        self.n_z_filt = AccelerationG::from_g(
            (self.a_f_w.z().as_meters_per_second_squared() + GRAVITY_M_S2) / GRAVITY_M_S2,
        );
        self.v_pre_env = v_abs;
        self.dir_hyst = if v_board.as_meters_per_second() < 0.0
            && v_abs.as_meters_per_second() >= DIR_HYST_FAST_SPEED_M_S
        {
            TravelDirection::Reverse
        } else {
            TravelDirection::Forward
        };
        a_roll_init
    }

    fn step_kinematic_filters(&mut self, input: &ContactInput) -> Option<KinematicStepState> {
        let Some((a_raw_w, h_w, v_board)) = Self::prepare_world_kinematics(input) else {
            self.reset();
            return None;
        };
        let dt_s = input.dt.as_seconds();
        let v_board_mps = v_board.as_meters_per_second();
        let i_q_amps = input.i_q_meas.current().as_amps();
        let wheel_r_m = input.wheel_radius.as_meters();
        let v_abs = v_board.abs();
        let v_abs_mps = v_abs.as_meters_per_second();
        let radius_changed = self
            .prev_wheel_radius
            .is_some_and(|prev| (wheel_r_m - prev.as_meters()).abs() > 1.0e-6);

        let a_imu_roll_f = match self.prime_state {
            PrimeState::Primed => {
                let alpha_f = lpf_alpha(dt_s, TAU_F_S);
                let mut filtered = self.a_f_w.as_array();
                for (slot, raw) in filtered.iter_mut().zip(a_raw_w.as_array()) {
                    *slot += alpha_f * (raw - *slot);
                }
                self.a_f_w = WorldAccelMps2::new(filtered);
                h_w.dot_accel(self.a_f_w)
            }
            PrimeState::Unprimed => self.prime_kinematics(input, a_raw_w, h_w, v_board, v_abs),
        };

        let dfz_f = self.a_f_w.z();
        let n_z_f = AccelerationG::from_g(
            (dfz_f.as_meters_per_second_squared() + GRAVITY_M_S2) / GRAVITY_M_S2,
        );
        let a_horiz_f = h_w.dot_accel(self.a_f_w);
        let dir_flipped = self.update_sticky_dir(v_board_mps, v_abs_mps, i_q_amps, dt_s);
        let d = self.dir_hyst;

        let opposing_braking = (i_q_amps.abs() >= MIN_IQ_ACTIVE_A)
            && ((v_abs_mps >= DIR_HYST_SLOW_SPEED_M_S && v_board_mps * i_q_amps < 0.0)
                || (v_abs_mps < DIR_HYST_FAST_SPEED_M_S
                    && (input.held_dir.is_confident_opposite(i_q_amps)
                        || (d.sign() * i_q_amps < 0.0))));
        let motoring_aligned = (i_q_amps.abs() >= MIN_IQ_ACTIVE_A)
            && (dt_s <= MAX_CONTIGUOUS_DT_S)
            && !opposing_braking;
        let s_q = TravelDirection::from_held_dir(i_q_amps);
        let exiting_braking = motoring_aligned
            && (self.drive_align == DriveAlignState::OpposingBraking
                || (self.drive_align == DriveAlignState::MotoringAligned && s_q != self.prev_s_q));

        if dir_flipped || exiting_braking {
            self.a_wheel_m = self.a_imu_roll_m;
            self.a_motor_m = input.a_free_raw;
            if exiting_braking {
                self.a_wheel_f = self.a_imu_roll_f_prev;
            }
        }

        let a_wheel_raw = if radius_changed {
            self.prev_wheel_radius = Some(input.wheel_radius);
            self.prev_v_board = v_board;
            a_imu_roll_f
        } else {
            let dv = v_board_mps - self.prev_v_board.as_meters_per_second();
            let accel = dv / dt_s;
            if !accel.is_finite() {
                self.reset();
                return None;
            }
            self.prev_v_board = v_board;
            Acceleration::from_meters_per_second_squared(accel)
        };

        lpf_accel(&mut self.a_wheel_f, a_wheel_raw, dt_s, TAU_F_S);
        lpf_accel(&mut self.a_motor_f, input.a_free_raw, dt_s, TAU_F_S);
        lpf_accel(&mut self.a_wheel_m, self.a_wheel_f, dt_s, TAU_M2_S);
        lpf_accel(&mut self.a_imu_roll_m, a_imu_roll_f, dt_s, TAU_M2_S);
        lpf_accel(&mut self.a_motor_m, self.a_motor_f, dt_s, TAU_M2_S);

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
            i_q: input.i_q_meas,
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

        let mut nz = self.n_z_filt.as_g();
        lpf_step(&mut nz, kin.n_z_f.as_g(), kin.dt_s, TAU_NZ_S);
        self.n_z_filt = AccelerationG::from_g(nz);
        let w_load = Ratio::clamped(smoothstep_window(nz, 0.35, 0.85));
        let accel_norm_min = landing_sample
            .map(LandingSample::accel_norm_min)
            .or_else(|| input.accel.norm_g())
            .unwrap_or(AccelerationG::ZERO);
        let low_g_unloading = if landing_sample.is_some() || input.accel.norm_g().is_some() {
            Ratio::clamped(smoothstep_window(accel_norm_min.as_g(), 0.25, 0.45)).complement()
        } else {
            Ratio::ZERO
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
        let a_motor_f_mps2 = self.a_motor_f.as_meters_per_second_squared();
        let a_wheel_f_mps2 = self.a_wheel_f.as_meters_per_second_squared();
        let external_load_mps2 = self.external_load_held.as_meters_per_second_squared();
        let v_board_mps = kin.v_board.as_meters_per_second();
        let v_abs_mps = kin.v_abs.as_meters_per_second();
        let s_q = kin.s_q.sign();

        let ka_uncertainty = if input.ka_converged {
            0.0
        } else {
            (0.25 * (a_motor_f_mps2 - external_load_mps2).abs()).min(0.75)
        };
        let sigma_f = 0.70
            + 1.80 / (1.0 + v_abs_mps + 0.5 * v_board_mps * v_board_mps)
            + if kin.is_aided { 0.0 } else { 1.0 }
            + ka_uncertainty;

        let s_drive_f = if kin.motoring_aligned {
            s_q * (a_wheel_f_mps2 - kin.a_imu_roll_f.as_meters_per_second_squared())
        } else {
            0.0
        };
        let s_admit_f = if kin.motoring_aligned {
            if input.propulsion_gain.is_some() {
                s_q * (a_wheel_f_mps2 - (a_motor_f_mps2 - external_load_mps2))
            } else {
                s_drive_f
            }
        } else {
            0.0
        };
        let e_spin_f_mps2 = s_drive_f.min(s_admit_f).max(0.0);
        let r_slip_m_mps2 = if kin.motoring_aligned && kin.is_aided {
            s_q * (self.a_wheel_m.as_meters_per_second_squared()
                - self.a_imu_roll_m.as_meters_per_second_squared())
        } else {
            0.0
        };
        let apparent_mass_ratio = if input.propulsion_gain.is_some()
            && kin.motoring_aligned
            && a_motor_f_mps2.abs() >= 0.25
            && s_q * a_wheel_f_mps2 >= 0.50
        {
            ApparentMassRatio::clamped_finite(a_motor_f_mps2.abs() / (s_q * a_wheel_f_mps2))
        } else {
            None
        };

        let u_runaway = Ratio::clamped(smoothstep_window(
            e_spin_f_mps2,
            sigma_f + 3.0,
            sigma_f + 7.0,
        ));
        let tau_spin = if u_runaway.as_ratio() >= self.c_spin.as_ratio() {
            TAU_SPIN_UP_S
        } else {
            TAU_SPIN_DN_S
        };
        lpf_ratio(&mut self.c_spin, u_runaway, kin.dt_s, tau_spin);
        if ch_a.rising_touchdown
            && ((kin.motoring_aligned && e_spin_f_mps2 <= sigma_f)
                || kin.i_q.current().as_amps().abs() < MIN_IQ_ACTIVE_A)
        {
            self.c_spin = Ratio::ZERO;
        }
        let runaway_spin = self.c_spin.as_ratio() >= 0.70;

        let u_slip_f = smoothstep_window(e_spin_f_mps2, sigma_f, sigma_f + 2.4);
        let u_slip_m = if kin.motoring_aligned
            && kin.is_aided
            && s_q * self.a_wheel_m.as_meters_per_second_squared() > 0.25
        {
            smoothstep_window(r_slip_m_mps2, 0.85, 2.20)
        } else {
            0.0
        };
        let c_trac_target =
            Ratio::clamped(1.0 - u_slip_f.max(0.90 * u_slip_m).max(self.c_spin.as_ratio()));
        let tau_trac = if c_trac_target.as_ratio() < self.c_trac.as_ratio() {
            TAU_TRAC_DN_S
        } else {
            TAU_TRAC_UP_S
        };
        lpf_ratio(&mut self.c_trac, c_trac_target, kin.dt_s, tau_trac);

        ChannelBStep {
            runaway_spin,
            e_spin_f: Acceleration::from_meters_per_second_squared(e_spin_f_mps2),
            r_slip_m: Acceleration::from_meters_per_second_squared(r_slip_m_mps2),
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
        let v_abs_mps = kin.v_abs.as_meters_per_second();
        let mut v_pre_env_mps = self.v_pre_env.as_meters_per_second();
        let tau_v_env = if v_abs_mps >= v_pre_env_mps {
            TAU_V_ENV_UP_S
        } else {
            TAU_V_ENV_DN_S
        };
        lpf_step(&mut v_pre_env_mps, v_abs_mps, kin.dt_s, tau_v_env);
        self.v_pre_env = Speed::from_meters_per_second(v_pre_env_mps);
        let dv_drop = (v_pre_env_mps - v_abs_mps).max(0.0);

        let a_decel_f = (-kin
            .d
            .project_accel(kin.a_horiz_f)
            .as_meters_per_second_squared())
        .max(0.0);
        let a_brake_cmd_f = if input.propulsion_gain.is_some() {
            (-kin
                .d
                .project_accel(self.a_motor_f)
                .as_meters_per_second_squared())
            .max(0.0)
        } else {
            0.0
        };
        let m_brake = if input.ka_converged { 1.10 } else { 1.60 };
        let a_decel_excess_f = (a_decel_f - m_brake * a_brake_cmd_f).max(0.0);

        self.dv_imp = self.dv_imp * vescpkg_rs::exp(-kin.dt_s / TAU_DV_IMP_DECAY_S)
            + (a_decel_excess_f - 2.5).max(0.0) * kin.dt_s;
        let dv_arrest = dv_drop.max(self.dv_imp);

        let vert_ref = kin.dfz_f.as_meters_per_second_squared().max(0.0) + 1.0;
        let decel_hypot =
            vescpkg_rs::sqrt(a_decel_excess_f * a_decel_excess_f + vert_ref * vert_ref);
        let sin_phi_from_vert = if decel_hypot > 1.0e-6 {
            a_decel_excess_f / decel_hypot
        } else {
            0.0
        };
        let u_imp = if self.c_trac.as_ratio() > 0.50 && !ch_a.air_confirmed {
            smoothstep_window(a_decel_excess_f, 4.0, 10.0)
                * smoothstep_window(sin_phi_from_vert, 0.45, 0.75)
                * smoothstep_window(dv_arrest, 0.08, 0.25)
        } else {
            0.0
        };
        self.e_imp = Ratio::clamped(
            u_imp.max(self.e_imp.as_ratio() * vescpkg_rs::exp(-kin.dt_s / TAU_E_IMP_DECAY_S)),
        );
        self.update_obstacle_resistance(input, kin, ch_a, ch_b, dv_arrest, u_imp)
    }

    fn update_r_base(
        &mut self,
        clean_rolling: bool,
        d: TravelDirection,
        r_block_f: Acceleration,
        dt_s: f32,
    ) -> RBaseState {
        if clean_rolling {
            self.r_base = match self.r_base {
                RBaseState::Valid { dir, mut value, .. } if dir == d => {
                    lpf_accel(&mut value, r_block_f, dt_s, TAU_R_BASE_S);
                    RBaseState::Valid {
                        dir,
                        value,
                        age_s: 0.0,
                    }
                }
                RBaseState::Unset | RBaseState::Valid { .. } => RBaseState::Valid {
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
        self.r_base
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
        let motoring_pushing = (kin.d.sign() * kin.i_q.current().as_amps() >= MIN_IQ_ACTIVE_A)
            && (kin.dt_s <= MAX_CONTIGUOUS_DT_S)
            && input.propulsion_gain.is_some();
        let r_block_f = kin.d.project_accel(self.a_motor_f - kin.a_imu_roll_f);
        let r_block_mps2 = r_block_f.as_meters_per_second_squared();
        let c_trac = self.c_trac.as_ratio();
        let v_abs_mps = kin.v_abs.as_meters_per_second();

        let clean_rolling = c_trac >= 0.85
            && v_abs_mps >= 0.80
            && self.obstacle_contact.as_ratio() < 0.25
            && self.e_imp.as_ratio() < 0.15
            && !ch_a.air_confirmed
            && ch_a.w_load.as_ratio() >= 0.75;
        let r_base = self.update_r_base(clean_rolling, kin.d, r_block_f, kin.dt_s);
        let r_step_mps2 = match r_base.baseline_value() {
            Some(base) => (r_block_mps2 - base.as_meters_per_second_squared().max(0.0)).max(0.0),
            None => r_block_mps2.max(0.0),
        };
        let resistance_baseline_valid = r_base.is_fresh(MAX_R_BASE_AGE_S);
        self.stall_block_dwell_s =
            if motoring_pushing && v_abs_mps < 0.35 && r_block_mps2 >= 1.20 && c_trac >= 0.80 {
                self.stall_block_dwell_s + kin.dt_s
            } else {
                0.0
            };

        let u_step = smoothstep_window(
            r_step_mps2,
            if input.ka_converged { 1.0 } else { 1.5 },
            if input.ka_converged { 2.2 } else { 2.7 },
        );
        let u_stall = 1.0 - smoothstep_window(v_abs_mps, 0.20, 0.50);
        let u_block_imp = c_trac * u_step * self.e_imp.as_ratio();
        let u_block_rolled = if motoring_pushing
            && resistance_baseline_valid
            && ((dv_arrest >= 0.15 && v_abs_mps < 0.35) || self.stall_block_dwell_s >= 0.10)
        {
            c_trac * u_stall * u_step * smoothstep_window(r_block_mps2, 1.2, 2.4)
        } else {
            0.0
        };
        let u_climb = self.e_imp.as_ratio()
            * c_trac
            * smoothstep_window(r_block_mps2, 1.2, 2.2)
            * smoothstep_window(self.n_z_filt.as_g(), 1.08, 1.40);

        if ch_a.air_confirmed || ch_b.runaway_spin {
            self.e_imp = Ratio::ZERO;
            lpf_ratio(
                &mut self.obstacle_contact,
                Ratio::ZERO,
                kin.dt_s,
                TAU_OBS_DN_S,
            );
            self.obstacle_memory = Ratio::ZERO;
        } else {
            let obs_target =
                Ratio::clamped(u_imp.max(u_block_imp).max(u_block_rolled).max(u_climb));
            let tau_obs = if obs_target.as_ratio() >= self.obstacle_contact.as_ratio() {
                TAU_OBS_UP_S
            } else {
                TAU_OBS_DN_S
            };
            lpf_ratio(&mut self.obstacle_contact, obs_target, kin.dt_s, tau_obs);
            self.obstacle_memory = Ratio::clamped(self.obstacle_contact.as_ratio().max(
                self.obstacle_memory.as_ratio() * vescpkg_rs::exp(-kin.dt_s / TAU_OBS_MEM_DECAY_S),
            ));
        }

        ChannelCStep {
            r_step: Acceleration::from_meters_per_second_squared(r_step_mps2),
            motoring_pushing,
            u_block_imp,
            u_block_rolled,
            resistance_ambiguous: !kin.motoring_aligned
                || input.propulsion_gain.is_none()
                || !resistance_baseline_valid,
            resistance_baseline_valid,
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
        let cleanly_grounded = self.c_trac.as_ratio() >= 0.85
            && self.c_spin.as_ratio() < 0.15
            && self.obstacle_contact.as_ratio() < 0.25
            && self.e_imp.as_ratio() < 0.15
            && !ch_a.air_confirmed;
        if cleanly_grounded {
            let max_load = MAX_HELD_LOAD_G * GRAVITY_M_S2;
            self.external_load_held = Acceleration::from_meters_per_second_squared(
                input
                    .r_slow
                    .as_meters_per_second_squared()
                    .clamp(-max_load, max_load),
            );
        }

        let clean_for_ahrs = cleanly_grounded
            && !ch_a.touchdown_active
            && ch_a.w_load.as_ratio() >= 0.75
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
            || self.obstacle_contact.as_ratio() >= 0.60
            || self.e_imp.as_ratio() >= 0.50
            || self.c_trac.as_ratio() < 0.50
            || input.wheelslip_stock;
        if hold_trigger {
            self.ahrs_hold = AhrsHoldState::Active;
        } else if self.clean_grounded_dwell_s >= AHRS_HOLD_RELEASE_DWELL_S {
            self.ahrs_hold = AhrsHoldState::Clear;
        }
        let ahrs_hold_request = self.ahrs_hold == AhrsHoldState::Active
            || (input.any_ahrs_timed_out && !post_timeout_reacquire_ready);

        let kinematics_aid_trust = if ahrs_hold_request {
            Ratio::ZERO
        } else {
            Ratio::clamped(
                ch_a.w_load.as_ratio()
                    * self.c_trac.as_ratio()
                    * self.obstacle_contact.complement().as_ratio()
                    * if kin.is_aided { 1.0 } else { 0.5 },
            )
        };

        let flags = self.build_contact_flags(
            input,
            kin,
            ch_a,
            ch_b,
            ch_c,
            (ahrs_hold_request, post_timeout_reacquire_ready),
        );

        let regime = self.resolve_regime(ch_a, ch_b, input.wheelslip_stock);
        let admittance_excess = if ch_c.motoring_pushing {
            ch_c.r_step
        } else {
            Acceleration::ZERO
        };

        ContactOutput {
            valid: true,
            resistance_baseline_valid: ch_c.resistance_baseline_valid,
            regime,
            flags,
            normal_load: self.n_z_filt,
            accel_norm_min: ch_a.accel_norm_min,
            vertical_support: ch_a.w_load,
            low_g_unloading: ch_a.low_g_unloading,
            traction_coupling: self.c_trac,
            runaway_spin_score: self.c_spin,
            obstacle_contact: self.obstacle_contact,
            obstacle_memory: self.obstacle_memory,
            slip_fast: ch_b.e_spin_f,
            slip_med: ch_b.r_slip_m,
            admittance_excess,
            apparent_mass_ratio: ch_b.apparent_mass_ratio,
            kinematics_aid_trust,
        }
    }

    fn build_contact_flags(
        &self,
        input: &ContactInput,
        kin: &KinematicStepState,
        ch_a: &ChannelAStep,
        ch_b: &ChannelBStep,
        ch_c: &ChannelCStep,
        (ahrs_hold_request, post_timeout_reacquire_ready): (bool, bool),
    ) -> ContactFlags {
        let impact_vertical = ch_a.touchdown_active
            || ch_a.landing_sample.is_some_and(|sample| {
                sample.f_z_world_max().excess_over_gravity_g() > DEFAULT_LANDING_EXCESS_G
            });
        let impact_horizontal = self.e_imp.as_ratio() >= 0.50;
        let obstacle_blocked = ch_c.u_block_imp >= 0.50 || ch_c.u_block_rolled >= 0.50;

        ContactFlags::EMPTY
            .with_set(ContactFlags::AIRBORNE_CONFIRMED, ch_a.air_confirmed)
            .with_set(ContactFlags::IMPACT_VERTICAL, impact_vertical)
            .with_set(ContactFlags::IMPACT_HORIZONTAL, impact_horizontal)
            .with_set(ContactFlags::RUNAWAY_SPIN, ch_b.runaway_spin)
            .with_set(ContactFlags::OBSTACLE_BLOCKED, obstacle_blocked)
            .with_set(ContactFlags::AIDED_ORIENTATION, kin.is_aided)
            .with_set(
                ContactFlags::LOW_SPEED_FLOOR,
                kin.v_abs.as_meters_per_second() < 0.50,
            )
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
            )
    }

    fn resolve_regime(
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
        } else if self.obstacle_contact.as_ratio() >= 0.60 {
            ContactRegime::ObstacleContact
        } else if self.c_trac.as_ratio() < 0.50 || wheelslip_stock {
            ContactRegime::WheelSlip
        } else if ch_a.w_load.as_ratio() < 0.75 {
            ContactRegime::Deweighted
        } else {
            ContactRegime::Grounded
        }
    }

    fn update_sticky_dir(&mut self, v_board: f32, v_abs: f32, i_q: f32, dt_s: f32) -> bool {
        let mut flipped = false;
        let target = TravelDirection::from_held_dir(v_board);
        if v_abs >= DIR_HYST_FAST_SPEED_M_S {
            if target != self.dir_hyst {
                self.dir_hyst = target;
                flipped = true;
            }
            self.dir_flip_dwell_s = 0.0;
        } else if v_abs >= DIR_HYST_SLOW_SPEED_M_S
            && v_board * i_q > 0.0
            && i_q.abs() >= MIN_IQ_ACTIVE_A
        {
            if target == self.dir_hyst {
                self.dir_flip_dwell_s = 0.0;
            } else {
                self.dir_flip_dwell_s += dt_s;
                if self.dir_flip_dwell_s >= DIR_HYST_DWELL_S {
                    self.dir_hyst = target;
                    flipped = true;
                    self.dir_flip_dwell_s = 0.0;
                }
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
pub(super) enum EpisodeState {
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
    traction_coupling_min: Ratio,
    runaway_spin_max: Ratio,
    obstacle_contact_max: Ratio,
    admittance_excess_max: Acceleration,
    slip_med_max: Acceleration,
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
    pub(super) unloaded_spin_ep: EpisodeState,
    pub(super) airborne_ep: EpisodeState,
    pub(super) obstacle_ep: EpisodeState,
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
                resistance_baseline_valid: false,
                regime: ContactRegime::Grounded,
                flags: ContactFlags::EMPTY,
                normal_load: AccelerationG::ZERO,
                accel_norm_min: AccelerationG::ZERO,
                vertical_support: Ratio::ZERO,
                low_g_unloading: Ratio::ZERO,
                traction_coupling: Ratio::ZERO,
                runaway_spin_score: Ratio::ZERO,
                obstacle_contact: Ratio::ZERO,
                obstacle_memory: Ratio::ZERO,
                slip_fast: Acceleration::ZERO,
                slip_med: Acceleration::ZERO,
                admittance_excess: Acceleration::ZERO,
                apparent_mass_ratio: None,
                kinematics_aid_trust: Ratio::ZERO,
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
            metrics.valid_extrema = Some(match metrics.valid_extrema {
                Some(prev) => ContactValidExtrema {
                    traction_coupling_min: prev.traction_coupling_min.min(output.traction_coupling),
                    runaway_spin_max: prev.runaway_spin_max.max(output.runaway_spin_score),
                    obstacle_contact_max: prev.obstacle_contact_max.max(output.obstacle_contact),
                    admittance_excess_max: prev.admittance_excess_max.max(output.admittance_excess),
                    slip_med_max: prev.slip_med_max.max(output.slip_med),
                },
                None => ContactValidExtrema {
                    traction_coupling_min: output.traction_coupling,
                    runaway_spin_max: output.runaway_spin_score,
                    obstacle_contact_max: output.obstacle_contact,
                    admittance_excess_max: output.admittance_excess,
                    slip_med_max: output.slip_med,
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
            && (output.regime == ContactRegime::ObstacleContact
                || output.obstacle_contact.as_ratio() >= 0.60);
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
                self.latest.obstacle_memory.as_ratio()
            } else {
                f32::NAN
            },
            traction_coupling_min: m
                .valid_extrema
                .map_or(f32::NAN, |v| v.traction_coupling_min.as_ratio()),
            runaway_spin_max: m
                .valid_extrema
                .map_or(f32::NAN, |v| v.runaway_spin_max.as_ratio()),
            obstacle_contact_max: m
                .valid_extrema
                .map_or(f32::NAN, |v| v.obstacle_contact_max.as_ratio()),
            admittance_excess_max_mps2: m.valid_extrema.map_or(f32::NAN, |v| {
                v.admittance_excess_max.as_meters_per_second_squared()
            }),
            slip_med_max_mps2: m
                .valid_extrema
                .map_or(f32::NAN, |v| v.slip_med_max.as_meters_per_second_squared()),
            kinematics_aid_trust_latest: if valid_latest {
                self.latest.kinematics_aid_trust.as_ratio()
            } else {
                f32::NAN
            },
            apparent_mass_ratio_latest: if valid_latest {
                self.latest
                    .apparent_mass_ratio
                    .map_or(f32::NAN, ApparentMassRatio::as_ratio)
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
