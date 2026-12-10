//! Feedback-first current allocator, physical battery->motor bounds, and load/hit feedforward.
//!
//! Ensures core balancing PID stabilization always receives first claim on available
//! motor, battery, duty, thermal, and HV regen capacity while shedding optional
//! feedforward gracefully and clamping both pre- and post-EMA commands inside hard limits.

use crate::protocol::{FloatOutBoyDarkRideState, FloatOutBoyMode};
use crate::trail::physics::{BoardSpeed, RideCurrent};
use crate::trail::{
    Acceleration, MotorCurrent, ObserverOutput, PropulsionGain, TrailConfigV1, VescSeconds,
};
use vescpkg_rs::prelude::{Ratio, Resistance, Voltage};
use vescpkg_rs::{
    DCurrent, DirectionalCurrentLimits, ElectricalSpeed, FluxLinkage, InputCurrent, InputVoltage,
    MosfetTemperature, MotorCurrentLimit, MotorTemperature, TemperatureLimitEnd,
    TemperatureLimitStart,
};

const HANDTEST_CAP_A: f32 = 7.0;
const FLYWHEEL_CAP_A: f32 = 40.0;
const STANDSTILL_SPEED_MIN_M_S: f32 = 0.25;

/// Whether optional load/bump feedforward is permitted on the current control tick.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum FeedforwardPermission {
    /// Feedforward is suppressed (soft-start ramp, protection, wheelslip, traction control, or mode gate).
    #[default]
    Suppressed,
    /// Feedforward is permitted within available directional headroom and slew bounds.
    Allowed,
}

impl FeedforwardPermission {
    /// Returns `true` when optional feedforward is permitted.
    #[must_use]
    pub const fn is_allowed(self) -> bool {
        match self {
            Self::Suppressed => false,
            Self::Allowed => true,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BatteryPowerFlow {
    Drive,
    Regen,
}

/// Physical electrical, thermal, and hardware limits sampled for headroom evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HardwareHeadroomInput {
    /// Forward (`positive`) and braking (`negative`) motor current limits; accepts raw signed
    /// firmware limits or positive magnitudes since `.abs()` is taken on construction and internally.
    pub motor_current_limits: DirectionalCurrentLimits<MotorCurrentLimit>,
    /// Battery discharge (`l_in_current_max`, `positive`) and regen (`l_in_current_min`, `negative`)
    /// current limits; `.negative()` accepts raw signed firmware limits (from `state.rs`) or positive
    /// magnitudes (as in `Default`) since `.abs()` is taken internally.
    pub battery_current_limits: DirectionalCurrentLimits<InputCurrent>,
    /// Instantaneous unfiltered battery current (positive = discharging).
    pub i_batt_unfiltered: InputCurrent,
    /// Instantaneous bus voltage.
    pub v_bus: InputVoltage,
    /// High-voltage pushback threshold. Zero disables HV regen clipping.
    pub v_hv_start: Voltage,
    /// Effective pack internal resistance.
    pub r_pack: Resistance,
    /// Duty cycle limit with safety margin.
    pub duty_max_with_margin: Ratio,
    /// Instantaneous raw motor duty magnitude.
    pub motor_duty_abs: Ratio,
    /// MOSFET temperature.
    pub mosfet_temp: MosfetTemperature,
    /// MOSFET temperature limit start.
    pub mosfet_temp_start: TemperatureLimitStart,
    /// MOSFET temperature limit end.
    pub mosfet_temp_end: TemperatureLimitEnd,
    /// Motor temperature.
    pub motor_temp: MotorTemperature,
    /// Motor temperature limit start.
    pub motor_temp_start: TemperatureLimitStart,
    /// Motor temperature limit end.
    pub motor_temp_end: TemperatureLimitEnd,
    /// Electrical speed (signed with directional motor frame).
    pub electrical_speed: ElectricalSpeed,
    /// Effective stator resistance `R_s`.
    pub foc_motor_r: Resistance,
    /// Effective flux linkage `psi_f`.
    pub foc_flux_linkage: FluxLinkage,
    /// Present FOC `I_d` current.
    pub foc_i_d: DCurrent,
    /// Firmware acceleration thermal foldback factor (`l_temp_accel_dec`, `0.0..=1.0`).
    pub temp_accel_dec: Ratio,
    /// True when package BMS cell over-voltage alert is active (including across stale timeout).
    pub bms_hv_alert: bool,
    /// Pre-filtered package open-circuit voltage estimate. When `None` (or non-finite / `<= 1.0 V`),
    /// `precompute_motor_bounds` falls back to `v_bus`, whereas `TrailCurrentAllocator::step` falls back
    /// to its internal `voc_estimator` before `v_bus`.
    pub v_oc_est: Option<Voltage>,
    /// Optional active unloaded/airborne forward-drive `I_q` ceiling (`None` when inactive).
    pub drive_cap_limit: Option<crate::trail::DriveCapLimit>,
}

impl Default for HardwareHeadroomInput {
    fn default() -> Self {
        Self {
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::from_amps(60.0),
                MotorCurrentLimit::from_amps(60.0),
            ),
            battery_current_limits: DirectionalCurrentLimits::new(
                InputCurrent::from_amps(45.0),
                InputCurrent::from_amps(35.0),
            ),
            i_batt_unfiltered: InputCurrent::ZERO,
            v_bus: InputVoltage::from_volts(72.0),
            v_hv_start: Voltage::from_volts(84.0),
            r_pack: Resistance::from_ohms(0.18),
            duty_max_with_margin: Ratio::from_ratio_const(0.90),
            motor_duty_abs: Ratio::ZERO,
            mosfet_temp: MosfetTemperature::from_degrees_celsius(30.0),
            mosfet_temp_start: TemperatureLimitStart::from_degrees_celsius(85.0),
            mosfet_temp_end: TemperatureLimitEnd::from_degrees_celsius(100.0),
            motor_temp: MotorTemperature::from_degrees_celsius(35.0),
            motor_temp_start: TemperatureLimitStart::from_degrees_celsius(95.0),
            motor_temp_end: TemperatureLimitEnd::from_degrees_celsius(115.0),
            electrical_speed: ElectricalSpeed::ZERO,
            foc_motor_r: Resistance::from_ohms(0.04),
            foc_flux_linkage: FluxLinkage::from_webers(0.012),
            foc_i_d: DCurrent::ZERO,
            temp_accel_dec: Ratio::ZERO,
            bms_hv_alert: false,
            v_oc_est: None,
            drive_cap_limit: None,
        }
    }
}

const VESC_VBUS_LAG_TAU_S: f32 = 0.0025;
const OCV_MATCHED_LPF_TAU_S: f32 = 0.045;

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum VocFilterState {
    #[default]
    Unprimed,
    Primed {
        i_batt_pre_lpf_a: f32,
        v_bus_lp_v: f32,
        i_batt_lp_a: f32,
    },
}

/// Matched-lag package open-circuit voltage estimator (`V_oc = V_bus + I_batt * R_pack`).
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct OpenCircuitVoltageEstimator {
    state: VocFilterState,
}

impl OpenCircuitVoltageEstimator {
    /// Construct an unprimed estimator.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: VocFilterState::Unprimed,
        }
    }

    /// Clear filter history across invalid samples or runtime resets.
    pub fn reset(&mut self) {
        self.state = VocFilterState::Unprimed;
    }

    /// Update paired filtered bus voltage and pack current estimates, returning signed `V_oc`.
    #[must_use]
    pub fn update(
        &mut self,
        dt: VescSeconds,
        v_bus: InputVoltage,
        i_batt_raw: InputCurrent,
        r_pack: Resistance,
    ) -> Option<Voltage> {
        let dt_s = dt.as_seconds();
        let v_bus_v = v_bus.as_volts();
        let i_batt_raw_a = i_batt_raw.as_amps();
        let r_pack_ohm = r_pack.as_ohms();
        if !dt_s.is_finite()
            || dt_s <= 0.0
            || !v_bus_v.is_finite()
            || v_bus_v <= 1.0
            || !i_batt_raw_a.is_finite()
        {
            self.reset();
            return None;
        }
        let r_eff = if r_pack_ohm.is_finite() && r_pack_ohm > 0.01 {
            r_pack_ohm
        } else {
            0.0
        };
        let (v_bus_lp, i_batt_lp) = match self.state {
            VocFilterState::Unprimed => {
                self.state = VocFilterState::Primed {
                    i_batt_pre_lpf_a: i_batt_raw_a,
                    v_bus_lp_v: v_bus_v,
                    i_batt_lp_a: i_batt_raw_a,
                };
                (v_bus_v, i_batt_raw_a)
            }
            VocFilterState::Primed {
                mut i_batt_pre_lpf_a,
                mut v_bus_lp_v,
                mut i_batt_lp_a,
            } => {
                crate::trail::lpf_step(
                    &mut i_batt_pre_lpf_a,
                    i_batt_raw_a,
                    dt_s,
                    VESC_VBUS_LAG_TAU_S,
                );
                let alpha_oc = crate::trail::lpf_alpha(dt_s, OCV_MATCHED_LPF_TAU_S);
                v_bus_lp_v += alpha_oc * (v_bus_v - v_bus_lp_v);
                i_batt_lp_a += alpha_oc * (i_batt_pre_lpf_a - i_batt_lp_a);
                self.state = VocFilterState::Primed {
                    i_batt_pre_lpf_a,
                    v_bus_lp_v,
                    i_batt_lp_a,
                };
                (v_bus_lp_v, i_batt_lp_a)
            }
        };
        Some(Voltage::from_volts(v_bus_lp + i_batt_lp * r_eff))
    }
}

/// Complete single-tick input to [`TrailCurrentAllocator::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AllocatorInput {
    /// Step period (`> 0.0 s`).
    pub dt: VescSeconds,
    /// Active ride mode (`Normal`, `HandTest`, `Flywheel`).
    pub mode: FloatOutBoyMode,
    /// Active darkride orientation state.
    pub darkride: FloatOutBoyDarkRideState,
    /// Whether `TrailMode::TrailFeel` optional feedforward is permitted
    /// (not ramping soft-start, no Pushback/Centering/`ReverseStop`/Duty protection, no wheelslip).
    pub ff_permitted: FeedforwardPermission,
    /// Core PID stabilization current request (`i_fb_req`, directional ride frame).
    pub i_fb_req: RideCurrent,
    /// Latest observer snapshot.
    pub observer: ObserverOutput,
    /// Effective validated `k_a = K_t / (r_w * m)` in `m / (s^2 * A)`. `None` suppresses feedforward.
    pub propulsion_gain: Option<PropulsionGain>,
    /// Turn/carve optional feedforward derate fraction in `[0.0, 1.0]`.
    pub ff_derate: f32,
    /// Instantaneous hardware limits & electrical measurements.
    pub hw: HardwareHeadroomInput,
}

/// Compact hardware bounds & headroom snapshot precomputed at 500 Hz for the 620 Hz IMU loop.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrecomputedMotorBounds {
    /// Electrical rotation polarity (`true` when forward `omega_e_rad_s >= 0`, else reverse).
    pub forward_electrical_polarity: bool,
    /// Enforceable minimum allowed motor-frame current for core feedback (`<= 0 A`).
    pub i_min_motor: MotorCurrent,
    /// Enforceable maximum allowed motor-frame current for core feedback (`>= 0 A`).
    pub i_max_motor: MotorCurrent,
    /// Advisory minimum allowed motor-frame current for optional feedforward (`<= 0 A`).
    pub i_min_ff: MotorCurrent,
    /// Advisory maximum allowed motor-frame current for optional feedforward (`>= 0 A`).
    pub i_max_ff: MotorCurrent,
    /// Thermal margin headroom in `[0.0, 1.0]`.
    pub h_temp: f32,
    /// High-voltage regen margin in `[0.0, 1.0]` for optional feedforward.
    pub h_regen: f32,
    /// Duty cycle headroom in `[0.0, 1.0]`.
    pub h_duty: f32,
    /// Battery drive current headroom in `[0.0, 1.0]`.
    pub h_batt_drive: f32,
    /// Battery regen current headroom in `[0.0, 1.0]`.
    pub h_batt_regen: f32,
}

impl Default for PrecomputedMotorBounds {
    fn default() -> Self {
        Self {
            forward_electrical_polarity: true,
            i_min_motor: MotorCurrent::from_amps(-60.0),
            i_max_motor: MotorCurrent::from_amps(60.0),
            i_min_ff: MotorCurrent::from_amps(-60.0),
            i_max_ff: MotorCurrent::from_amps(60.0),
            h_temp: 1.0,
            h_regen: 1.0,
            h_duty: 1.0,
            h_batt_drive: 1.0,
            h_batt_regen: 1.0,
        }
    }
}

/// Pre-bounded single-tick input to [`TrailCurrentAllocator::step_with_bounds`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoundedAllocatorInput<'a> {
    /// Step period (`> 0.0 s`).
    pub dt: VescSeconds,
    /// Active ride mode (`Normal`, `HandTest`, `Flywheel`).
    pub mode: FloatOutBoyMode,
    /// Active darkride orientation state.
    pub darkride: FloatOutBoyDarkRideState,
    /// Whether `TrailMode::TrailFeel` optional feedforward is permitted.
    pub ff_permitted: FeedforwardPermission,
    /// Core PID stabilization current request (`i_fb_req`, directional ride frame).
    pub i_fb_req: RideCurrent,
    /// True when observer output is primed and valid.
    pub observer_valid: bool,
    /// Kinematics-corrected board speed.
    pub v_board: BoardSpeed,
    /// Slow sustained longitudinal load.
    pub r_slow: Acceleration,
    /// Transient disturbance.
    pub r_transient: Acceleration,
    /// Smooth speed confidence weight in `[0.0, 1.0]`.
    pub s_v: f32,
    /// Dynamic observer confidence in `[0.0, 1.0]`.
    pub confidence: f32,
    /// Effective validated `k_a = K_t / (r_w * m)` in `m / (s^2 * A)`. `None` suppresses feedforward.
    pub propulsion_gain: Option<PropulsionGain>,
    /// Turn/carve optional feedforward derate fraction in `[0.0, 1.0]`.
    pub ff_derate: f32,
    /// Precomputed directional limits and normalized hardware headrooms.
    pub bounds: &'a PrecomputedMotorBounds,
}

/// Precompute signed motor bounds and directional headrooms on the 500 Hz thread.
#[must_use]
pub fn precompute_motor_bounds(
    config: &TrailConfigV1,
    hw: &HardwareHeadroomInput,
    v_board: BoardSpeed,
    mode: FloatOutBoyMode,
) -> PrecomputedMotorBounds {
    compute_signed_motor_bounds(config, hw, v_board, mode)
}

/// Signed motor bounds, directional headrooms, and feedback/FF grants emitted by [`TrailCurrentAllocator`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct AllocatorOutput {
    /// Enforceable minimum allowed motor-frame current (`<= 0 A`).
    pub i_min_motor: MotorCurrent,
    /// Enforceable maximum allowed motor-frame current (`>= 0 A`).
    pub i_max_motor: MotorCurrent,
    /// Core PID request mapped to motor frame (post-darkride sign).
    pub i_fb_req_motor: MotorCurrent,
    /// Core PID current granted first inside `[i_min_motor, i_max_motor]`.
    pub i_fb_granted_motor: MotorCurrent,
    /// Core feedback clipping amount (`i_fb_granted_motor - i_fb_req_motor`).
    pub i_fb_clip_motor: MotorCurrent,
    /// Optional sustained-load feedforward requested (motor frame, upright-gated).
    pub i_load_ff_req: MotorCurrent,
    /// Optional bump feedforward requested (motor frame, upright-gated).
    pub i_hit_ff_req: MotorCurrent,
    /// Total optional feedforward granted (motor frame).
    pub i_ff_granted: MotorCurrent,
    /// Total pre-EMA target current (`i_fb_granted_motor + i_ff_granted`, motor frame).
    pub target_motor: MotorCurrent,
    /// Final split-filtered command (`clamp(ema_fb + i_ff_granted, i_min_motor, i_max_motor)`).
    pub emitted_motor: MotorCurrent,
    /// Duty cycle headroom in `[0.0, 1.0]`.
    pub h_duty: f32,
    /// Motor phase current headroom along requested direction in `[0.0, 1.0]`.
    pub h_motor: f32,
    /// Battery power/current headroom along requested direction in `[0.0, 1.0]`.
    pub h_batt: f32,
    /// Thermal margin headroom in `[0.0, 1.0]`.
    pub h_temp: f32,
    /// High-voltage regen margin in `[0.0, 1.0]`.
    pub h_regen: f32,
}

/// Stateful feedback-first allocator with split core/FF filtering and slew limiting.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailCurrentAllocator {
    prev_ff_motor_a: f32,
    fb_ema_motor_a: f32,
    voc_estimator: OpenCircuitVoltageEstimator,
}

impl TrailCurrentAllocator {
    /// Construct a zeroed allocator.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            prev_ff_motor_a: 0.0,
            fb_ema_motor_a: 0.0,
            voc_estimator: OpenCircuitVoltageEstimator::new(),
        }
    }

    /// Clear slew, filtered core EMA, and OCV estimator history on engage or fault exit.
    pub fn reset(&mut self) {
        self.prev_ff_motor_a = 0.0;
        self.fb_ema_motor_a = 0.0;
        self.voc_estimator.reset();
    }

    /// Synchronize the filtered feedback state from the active legacy balance loop
    /// while keeping feedforward slew and OCV history reset across handoff ticks.
    pub fn sync_from_legacy(&mut self, balance_current: MotorCurrent) {
        self.prev_ff_motor_a = 0.0;
        let balance_current_a = balance_current.as_amps();
        self.fb_ema_motor_a = if balance_current_a.is_finite() {
            balance_current_a
        } else {
            0.0
        };
        self.voc_estimator.reset();
    }

    /// Compute signed motor bounds, allocate core feedback first, then allocate bounded optional FF.
    #[must_use]
    pub fn step(&mut self, config: &TrailConfigV1, mut input: AllocatorInput) -> AllocatorOutput {
        let r_pack = if input.hw.r_pack.is_finite() && input.hw.r_pack.as_ohms() > 0.01 {
            input.hw.r_pack
        } else {
            Resistance::from_ohms(config.r_pack_default_ohm)
        };
        let local_voc =
            self.voc_estimator
                .update(input.dt, input.hw.v_bus, input.hw.i_batt_unfiltered, r_pack);
        if input
            .hw
            .v_oc_est
            .is_none_or(|v| !v.is_finite() || v.as_volts() <= 1.0)
        {
            input.hw.v_oc_est = local_voc.filter(|v| v.is_finite() && v.as_volts() > 1.0);
        }
        let bounds = precompute_motor_bounds(config, &input.hw, input.observer.v_board, input.mode);
        self.step_with_bounds(
            config,
            &BoundedAllocatorInput {
                dt: input.dt,
                mode: input.mode,
                darkride: input.darkride,
                ff_permitted: input.ff_permitted,
                i_fb_req: input.i_fb_req,
                observer_valid: input.observer.valid,
                v_board: input.observer.v_board,
                r_slow: input.observer.r_slow,
                r_transient: input.observer.r_transient,
                s_v: input.observer.s_v,
                confidence: input.observer.confidence,
                propulsion_gain: input.propulsion_gain,
                ff_derate: input.ff_derate,
                bounds: &bounds,
            },
        )
    }

    /// Lightweight 620 Hz feedback-first allocation against precomputed bounds.
    #[must_use]
    pub fn step_with_bounds(
        &mut self,
        config: &TrailConfigV1,
        input: &BoundedAllocatorInput<'_>,
    ) -> AllocatorOutput {
        let dt_s = input.dt.as_seconds();
        let i_min_fb = input.bounds.i_min_motor.as_amps();
        let i_max_fb = input.bounds.i_max_motor.as_amps();
        let h_temp = input.bounds.h_temp;
        let h_regen = input.bounds.h_regen;
        let h_duty = input.bounds.h_duty;

        let i_fb_req_motor = input.i_fb_req.into_motor_current(input.darkride).as_amps();
        let i_fb_granted_motor = clamp_finite(i_fb_req_motor, i_min_fb, i_max_fb);
        let i_fb_clip_motor = i_fb_granted_motor - i_fb_req_motor;

        let alpha_25hz = if dt_s.is_finite() && dt_s > 0.0 {
            1.0 - vescpkg_rs::exp(-dt_s * core::f32::consts::TAU * 25.0)
        } else {
            0.0
        };
        let ema_fb = clamp_finite(
            self.fb_ema_motor_a + alpha_25hz * (i_fb_granted_motor - self.fb_ema_motor_a),
            i_min_fb,
            i_max_fb,
        );
        self.fb_ema_motor_a = ema_fb;

        let ff_gain = if input.ff_permitted.is_allowed()
            && input.mode == FloatOutBoyMode::Normal
            && input.darkride == FloatOutBoyDarkRideState::Upright
            && input.observer_valid
            && input.v_board.abs().as_meters_per_second() > STANDSTILL_SPEED_MIN_M_S
        {
            input.propulsion_gain
        } else {
            None
        };
        let ff_clear = ff_gain.is_some();

        let mut i_load_ff_req = 0.0_f32;
        let mut i_hit_ff_req = 0.0_f32;
        if let Some(k_a) = ff_gain {
            let g_sum = config.ff_load_gain + config.ff_hit_gain;
            let scale_cap = if g_sum >= 0.6 { 0.59 / g_sum } else { 1.0 };
            let travel_dir = if input.v_board.as_meters_per_second() >= 0.0 {
                1.0
            } else {
                -1.0
            };
            i_load_ff_req = ((input.r_slow * (config.ff_load_gain * scale_cap)) / k_a).as_amps();
            let hit_accel = Acceleration::from_meters_per_second_squared(
                travel_dir
                    * config.ff_hit_gain
                    * scale_cap
                    * (travel_dir * input.r_transient.as_meters_per_second_squared()).max(0.0),
            );
            i_hit_ff_req = (hit_accel / k_a).as_amps();
        }

        let (ff_granted, h_motor, h_batt) = self.allocate_feedforward(
            config,
            input,
            ff_clear,
            (i_fb_req_motor, i_fb_granted_motor, ema_fb),
            i_load_ff_req,
            i_hit_ff_req,
        );

        let target_motor = clamp_finite(i_fb_granted_motor + ff_granted, i_min_fb, i_max_fb);
        let emitted_motor = clamp_finite(ema_fb + ff_granted, i_min_fb, i_max_fb);

        AllocatorOutput {
            i_min_motor: MotorCurrent::from_amps(i_min_fb),
            i_max_motor: MotorCurrent::from_amps(i_max_fb),
            i_fb_req_motor: MotorCurrent::from_amps(i_fb_req_motor),
            i_fb_granted_motor: MotorCurrent::from_amps(i_fb_granted_motor),
            i_fb_clip_motor: MotorCurrent::from_amps(i_fb_clip_motor),
            i_load_ff_req: MotorCurrent::from_amps(i_load_ff_req),
            i_hit_ff_req: MotorCurrent::from_amps(i_hit_ff_req),
            i_ff_granted: MotorCurrent::from_amps(ff_granted),
            target_motor: MotorCurrent::from_amps(target_motor),
            emitted_motor: MotorCurrent::from_amps(emitted_motor),
            h_duty,
            h_motor,
            h_batt,
            h_temp,
            h_regen,
        }
    }

    fn allocate_feedforward(
        &mut self,
        config: &TrailConfigV1,
        input: &BoundedAllocatorInput<'_>,
        ff_clear: bool,
        (i_fb_req_motor, i_fb_granted_motor, ema_fb): (f32, f32, f32),
        i_load_ff_req: f32,
        i_hit_ff_req: f32,
    ) -> (f32, f32, f32) {
        let i_min_ff = input
            .bounds
            .i_min_ff
            .as_amps()
            .max(input.bounds.i_min_motor.as_amps());
        let i_max_ff = input
            .bounds
            .i_max_ff
            .as_amps()
            .min(input.bounds.i_max_motor.as_amps());
        let ff_raw = i_load_ff_req + i_hit_ff_req;
        let h_motor = if ff_raw >= 0.0 {
            directional_headroom(i_fb_granted_motor, i_max_ff)
                .min(directional_headroom(ema_fb, i_max_ff))
        } else {
            directional_headroom(-i_fb_granted_motor, -i_min_ff)
                .min(directional_headroom(-ema_fb, -i_min_ff))
        };
        let elec_dir_sign = if input.bounds.forward_electrical_polarity {
            1.0
        } else {
            -1.0
        };
        let power_flow = if ff_raw * elec_dir_sign >= 0.0 {
            BatteryPowerFlow::Drive
        } else {
            BatteryPowerFlow::Regen
        };
        let h_batt = match power_flow {
            BatteryPowerFlow::Drive => input.bounds.h_batt_drive,
            BatteryPowerFlow::Regen => input.bounds.h_batt_regen,
        };
        let mut h_dir = input
            .bounds
            .h_duty
            .min(h_motor)
            .min(h_batt)
            .min(input.bounds.h_temp);
        if power_flow == BatteryPowerFlow::Regen {
            h_dir = h_dir.min(input.bounds.h_regen);
        }
        let h_fade = smooth_alpha_window(h_dir, 0.0, 0.25);

        let gate_scale = if ff_clear {
            let derate = (1.0 - input.ff_derate.clamp(0.0, 1.0)).max(0.0);
            (input.s_v * input.confidence * h_fade * derate).clamp(0.0, 1.0)
        } else {
            0.0
        };

        // Never allow optional FF to oppose active stabilization request OR filtered core output.
        let agrees_req = i_fb_req_motor == 0.0 || ff_raw == 0.0 || (i_fb_req_motor * ff_raw > 0.0);
        let agrees_ema = ema_fb == 0.0 || ff_raw == 0.0 || (ema_fb * ff_raw > 0.0);
        let allow_ff_req = ff_clear && agrees_req && agrees_ema && h_dir > 0.0;
        let (load_scaled, hit_scaled) = if allow_ff_req {
            (i_load_ff_req * gate_scale, i_hit_ff_req * gate_scale)
        } else {
            (0.0, 0.0)
        };

        let ff_fit = fit_feedforward_budget(
            (load_scaled, hit_scaled),
            i_fb_granted_motor,
            ema_fb,
            i_min_ff,
            i_max_ff,
        );
        let dt_s = input.dt.as_seconds();
        let ff_invalidated = !ff_clear
            || !dt_s.is_finite()
            || dt_s <= 0.0
            || input.bounds.h_duty <= 0.0
            || input.bounds.h_temp <= 0.0;
        let stale_opposes = (i_fb_req_motor != 0.0 && i_fb_req_motor * self.prev_ff_motor_a < 0.0)
            || (ema_fb != 0.0 && ema_fb * self.prev_ff_motor_a < 0.0);
        let stale_dir_blocked =
            ff_direction_blocked(input.bounds, self.prev_ff_motor_a, elec_dir_sign);

        let ff_granted = if ff_invalidated || stale_opposes || stale_dir_blocked {
            self.prev_ff_motor_a = 0.0;
            0.0
        } else {
            let slewed = crate::trail::slew_towards_rate(
                self.prev_ff_motor_a,
                ff_fit,
                config.ff_slew_a_per_s,
                dt_s,
            );
            let (rem_neg, rem_pos) =
                remaining_ff_window(i_min_ff, i_max_ff, i_fb_granted_motor, ema_fb);
            let clamped = clamp_finite(slewed, rem_neg, rem_pos);
            let emitted_opposes = (i_fb_req_motor != 0.0 && i_fb_req_motor * clamped < 0.0)
                || (ema_fb != 0.0 && ema_fb * clamped < 0.0)
                || ff_direction_blocked(input.bounds, clamped, elec_dir_sign);
            let emitted = if emitted_opposes { 0.0 } else { clamped };
            self.prev_ff_motor_a = emitted;
            emitted
        };

        (ff_granted, h_motor, h_batt)
    }
}

fn remaining_ff_window(i_min_ff: f32, i_max_ff: f32, i_fb_a: f32, ema_fb_a: f32) -> (f32, f32) {
    let rem_pos = (i_max_ff - i_fb_a).min(i_max_ff - ema_fb_a).max(0.0);
    let rem_neg = (i_min_ff - i_fb_a).max(i_min_ff - ema_fb_a).min(0.0);
    (rem_neg, rem_pos)
}

fn fit_feedforward_budget(
    (load_scaled, hit_scaled): (f32, f32),
    i_fb_granted_motor: f32,
    ema_fb: f32,
    i_min_ff: f32,
    i_max_ff: f32,
) -> f32 {
    let (rem_neg, rem_pos) = remaining_ff_window(i_min_ff, i_max_ff, i_fb_granted_motor, ema_fb);
    let load_fit = clamp_finite(load_scaled, rem_neg, rem_pos);
    let (rem_neg_after_load, rem_pos_after_load) = remaining_ff_window(
        i_min_ff,
        i_max_ff,
        i_fb_granted_motor + load_fit,
        ema_fb + load_fit,
    );
    let hit_fit = clamp_finite(hit_scaled, rem_neg_after_load, rem_pos_after_load);
    load_fit + hit_fit
}

fn ff_direction_blocked(bounds: &PrecomputedMotorBounds, ff_a: f32, elec_dir_sign: f32) -> bool {
    if ff_a == 0.0 {
        return false;
    }
    if ff_a * elec_dir_sign < 0.0 {
        bounds.h_regen <= 0.0 || bounds.h_batt_regen <= 0.0
    } else {
        bounds.h_batt_drive <= 0.0
    }
}

/// Apply final post-25 Hz EMA clamp strictly enforcing `[i_min_motor, i_max_motor]`.
#[must_use]
pub fn clamp_post_ema_motor_current(
    emitted: MotorCurrent,
    alloc: &AllocatorOutput,
) -> MotorCurrent {
    MotorCurrent::from_amps(clamp_finite(
        emitted.as_amps(),
        alloc.i_min_motor.as_amps(),
        alloc.i_max_motor.as_amps(),
    ))
}

fn clamp_finite(val: f32, lo: f32, hi: f32) -> f32 {
    if val.is_finite() && lo.is_finite() && hi.is_finite() && lo <= hi {
        val.clamp(lo, hi)
    } else if lo.is_finite() && hi.is_finite() && lo <= hi {
        0.0_f32.clamp(lo, hi)
    } else {
        0.0
    }
}

#[inline]
fn smooth_alpha_window(x: f32, low: f32, high: f32) -> f32 {
    crate::trail::smoothstep_window(x, low, high)
}

fn directional_headroom(used_pos: f32, limit_pos: f32) -> f32 {
    if !limit_pos.is_finite() || limit_pos <= 1.0e-3 {
        return 0.0;
    }
    ((limit_pos - used_pos.max(0.0)) / limit_pos).clamp(0.0, 1.0)
}

fn thermal_scale(temp_c: f32, start_c: f32, end_c: f32) -> f32 {
    if !temp_c.is_finite() || !start_c.is_finite() || !end_c.is_finite() || end_c <= start_c {
        return 1.0;
    }
    if temp_c <= start_c {
        1.0
    } else if temp_c >= end_c {
        0.0
    } else {
        ((end_c - temp_c) / (end_c - start_c)).clamp(0.0, 1.0)
    }
}

fn compute_battery_headroom(hw: &HardwareHeadroomInput, power_flow: BatteryPowerFlow) -> f32 {
    let i_batt = if hw.i_batt_unfiltered.as_amps().is_finite() {
        hw.i_batt_unfiltered.as_amps()
    } else {
        0.0
    };
    match power_flow {
        BatteryPowerFlow::Drive => {
            let i_batt_max = hw.battery_current_limits.positive().as_amps().max(0.0);
            if i_batt_max <= 1.0e-3 {
                return 0.0;
            }
            ((i_batt_max - i_batt.max(0.0)) / i_batt_max).clamp(0.0, 1.0)
        }
        BatteryPowerFlow::Regen => {
            let i_batt_regen = hw.battery_current_limits.negative().as_amps().abs();
            if i_batt_regen <= 1.0e-3 {
                return 0.0;
            }
            ((i_batt_regen - (-i_batt).max(0.0)) / i_batt_regen).clamp(0.0, 1.0)
        }
    }
}

fn compute_advisory_hv_ff_headroom(
    config: &TrailConfigV1,
    hw: &HardwareHeadroomInput,
    v_bus: f32,
    i_batt_regen_allow: f32,
) -> (f32, f32) {
    if hw.bms_hv_alert {
        return (0.0, 0.0);
    }
    if !(hw.v_hv_start.is_finite() && hw.v_hv_start.as_volts() > 1.0) {
        let h_regen = if i_batt_regen_allow > 1.0e-3 {
            1.0
        } else {
            0.0
        };
        return (i_batt_regen_allow, h_regen);
    }
    let r_pack = if hw.r_pack.is_finite() && hw.r_pack.as_ohms() > 0.01 {
        hw.r_pack
    } else {
        Resistance::from_ohms(config.r_pack_default_ohm)
    };
    let v_oc = hw
        .v_oc_est
        .filter(|v| v.is_finite() && v.as_volts() > 1.0)
        .unwrap_or_else(|| Voltage::from_volts(v_bus));
    let hv_ceil = hw.v_hv_start - Voltage::from_volts(config.hv_margin_v.max(0.0));
    let margin = hv_ceil - v_oc;
    let hv_amps = if margin.as_volts() <= 0.0 {
        0.0
    } else {
        (margin / r_pack).as_amps().clamp(0.0, i_batt_regen_allow)
    };
    let norm_h = if i_batt_regen_allow > 1.0e-3 {
        (hv_amps / i_batt_regen_allow).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (hv_amps, norm_h)
}

fn thermal_motor_current_caps(hw: &HardwareHeadroomInput) -> (f32, f32, f32) {
    let mosfet_temp_c = hw.mosfet_temp.as_degrees_celsius();
    let mosfet_start_c = hw.mosfet_temp_start.as_degrees_celsius();
    let mosfet_end_c = hw.mosfet_temp_end.as_degrees_celsius();
    let motor_temp_c = hw.motor_temp.as_degrees_celsius();
    let motor_start_c = hw.motor_temp_start.as_degrees_celsius();
    let motor_end_c = hw.motor_temp_end.as_degrees_celsius();

    let t_fet = thermal_scale(mosfet_temp_c, mosfet_start_c, mosfet_end_c);
    let t_mot = thermal_scale(motor_temp_c, motor_start_c, motor_end_c);
    let h_temp = t_fet.min(t_mot);

    let l_max = hw.motor_current_limits.positive().as_amps().abs();
    let l_min = hw.motor_current_limits.negative().as_amps().abs();
    let l_peak = l_max.max(l_min);
    // VESC forms one shared peak thermal envelope before clipping individual signs, then
    // applies earlier `l_temp_accel_dec` foldback exclusively to acceleration/drive (`mc_interface.c:2331-2412`).
    let maxc = (l_peak * t_fet).min(l_peak * t_mot);
    let accel_dec = hw.temp_accel_dec.as_ratio();
    let t_fet_accel = accel_thermal_scale(mosfet_temp_c, mosfet_start_c, mosfet_end_c, accel_dec);
    let t_mot_accel = accel_thermal_scale(motor_temp_c, motor_start_c, motor_end_c, accel_dec);
    let l_max_th = l_max
        .min(maxc)
        .min(l_max * t_fet_accel)
        .min(l_max * t_mot_accel);
    let l_min_th = l_min.min(maxc);
    (h_temp, l_max_th, l_min_th)
}

fn compute_signed_motor_bounds(
    config: &TrailConfigV1,
    hw: &HardwareHeadroomInput,
    v_board: BoardSpeed,
    mode: FloatOutBoyMode,
) -> PrecomputedMotorBounds {
    let mode_cap = match mode {
        FloatOutBoyMode::HandTest => HANDTEST_CAP_A,
        FloatOutBoyMode::Flywheel => FLYWHEEL_CAP_A,
        FloatOutBoyMode::Normal => f32::INFINITY,
    };

    let (h_temp, l_max_th, l_min_th) = thermal_motor_current_caps(hw);
    let l_max = hw.motor_current_limits.positive().as_amps().abs();

    let v_bus_raw = hw.v_bus.as_volts();
    let v_bus = if v_bus_raw.is_finite() && v_bus_raw > 1.0 {
        v_bus_raw
    } else {
        0.0
    };
    let i_batt_drive_allow = hw.battery_current_limits.positive().as_amps().abs();
    let i_batt_regen_allow = hw.battery_current_limits.negative().as_amps().abs();

    let (i_motor_batt_drive, i_motor_batt_regen) =
        compute_batt_to_motor_caps(hw, mode, v_bus, i_batt_drive_allow, i_batt_regen_allow);

    // Blend requested motor envelope near electrical + board standstill BEFORE intersecting
    // enforceable limits so gyro-canceled rock cases with real wheel spin keep `l_min_th`.
    let omega_e_rad_s = hw.electrical_speed.as_radians_per_second();
    let elec_blend = if omega_e_rad_s.is_finite() {
        smooth_alpha_window(omega_e_rad_s.abs(), 1.0, 3.0)
    } else {
        1.0
    };
    let v_blend = smooth_alpha_window(
        v_board.abs().as_meters_per_second(),
        0.5 * STANDSTILL_SPEED_MIN_M_S,
        1.5 * STANDSTILL_SPEED_MIN_M_S,
    );
    let fwd_blend = v_blend.max(elec_blend);
    let req_brake_mag = l_max_th + fwd_blend * (l_min_th - l_max_th);
    let extra_drive_cap = hw
        .drive_cap_limit
        .map_or(f32::INFINITY, crate::trail::DriveCapLimit::as_amps);
    let drive_core_cap = l_max_th
        .min(i_motor_batt_drive)
        .min(mode_cap)
        .min(extra_drive_cap);
    let brake_core_cap = req_brake_mag.min(i_motor_batt_regen).min(mode_cap);

    // Advisory HV regen headroom gates optional FF only, using matched-lag `v_oc_est`.
    let (i_batt_hv_ff, h_regen) =
        compute_advisory_hv_ff_headroom(config, hw, v_bus, i_batt_regen_allow);
    let (_, i_motor_hv_regen) =
        compute_batt_to_motor_caps(hw, mode, v_bus, i_batt_drive_allow, i_batt_hv_ff);
    let drive_ff_cap = (l_max * h_temp).min(drive_core_cap);
    let brake_ff_cap = (req_brake_mag * h_temp)
        .min(i_motor_hv_regen)
        .min(brake_core_cap);

    let forward_electrical_polarity = if omega_e_rad_s.is_finite() && omega_e_rad_s.abs() > 1.0e-3 {
        omega_e_rad_s >= 0.0
    } else {
        v_board.as_meters_per_second() >= 0.0
    };
    let (i_min_motor_a, i_max_motor_a, i_min_ff_a, i_max_ff_a) = if forward_electrical_polarity {
        (-brake_core_cap, drive_core_cap, -brake_ff_cap, drive_ff_cap)
    } else {
        (-drive_core_cap, brake_core_cap, -drive_ff_cap, brake_ff_cap)
    };

    let duty_max = hw.duty_max_with_margin.as_ratio();
    let h_duty = if duty_max > 1.0e-3 {
        ((duty_max - hw.motor_duty_abs.as_ratio()) / duty_max).clamp(0.0, 1.0)
    } else {
        0.0
    };

    PrecomputedMotorBounds {
        forward_electrical_polarity,
        i_min_motor: MotorCurrent::from_amps(i_min_motor_a),
        i_max_motor: MotorCurrent::from_amps(i_max_motor_a),
        i_min_ff: MotorCurrent::from_amps(i_min_ff_a),
        i_max_ff: MotorCurrent::from_amps(i_max_ff_a),
        h_temp,
        h_regen,
        h_duty,
        h_batt_drive: compute_battery_headroom(hw, BatteryPowerFlow::Drive),
        h_batt_regen: compute_battery_headroom(hw, BatteryPowerFlow::Regen),
    }
}

fn compute_batt_to_motor_caps(
    hw: &HardwareHeadroomInput,
    mode: FloatOutBoyMode,
    v_bus: f32,
    i_batt_drive_allow: f32,
    i_batt_regen_allow: f32,
) -> (f32, f32) {
    if mode != FloatOutBoyMode::Normal || v_bus <= 1.0 {
        return (f32::INFINITY, f32::INFINITY);
    }

    let r_s = hw.foc_motor_r.as_ohms().max(0.002);
    let a_quad = 1.5 * r_s;
    let foc_i_d_a = hw.foc_i_d.as_amps();
    let p_copper_d = 1.5 * r_s * foc_i_d_a * foc_i_d_a;
    let b_mag = (1.5
        * hw.electrical_speed.as_radians_per_second().abs()
        * hw.foc_flux_linkage.as_webers().max(0.0))
    .max(0.0);

    let p_drive_net = (v_bus * i_batt_drive_allow - p_copper_d).max(0.0);
    let disc_drive = b_mag * b_mag + 4.0 * a_quad * p_drive_net;
    let motor_drive = if p_drive_net <= 0.0 {
        0.0
    } else {
        solve_quad_power_cap(b_mag, disc_drive, p_drive_net)
    };

    // Match stock VESC `lo_in_current_min / mod_q` (`mcpwm_foc.c:3644-3649`): do not credit I_d copper loss on regen.
    let p_regen_allow = (v_bus * i_batt_regen_allow).max(0.0);
    let disc_regen = b_mag * b_mag - 4.0 * a_quad * p_regen_allow;
    let motor_regen_emf = if i_batt_regen_allow <= 1.0e-4 {
        0.0
    } else if disc_regen <= 0.0 {
        // Copper loss exceeds back-EMF regen below motor limit; battery regen cap is not binding.
        f32::INFINITY
    } else {
        solve_quad_power_cap(b_mag, disc_regen, p_regen_allow)
    };
    // At standstill and micro-creep where back-EMF crossover current `b_mag / a_quad` is tiny,
    // stator copper losses exceed back-EMF generation across balancing torques; fade smoothly to
    // symmetric `motor_drive` authority instead of snapping to `0.0` at `b_mag == 1e-5`, while
    // always capping braking torque by the discharge power limit (`a_quad * I^2 - b_mag * I <= p_drive_net`)
    // so zero battery discharge allowance blocks copper-loss draw in either torque sign at standstill.
    let i_brake_discharge_cap = if p_drive_net <= 0.0 && b_mag <= 1.0e-5 {
        0.0
    } else {
        (b_mag + vescpkg_rs::sqrt(disc_drive)) / (2.0 * a_quad)
    };
    let crossover_i = b_mag / a_quad;
    let standstill_blend = 1.0 - smooth_alpha_window(crossover_i, 0.1, 0.5);
    let motor_regen_blended = if motor_regen_emf.is_finite() {
        motor_regen_emf + standstill_blend * (motor_drive - motor_regen_emf).max(0.0)
    } else {
        f32::INFINITY
    };
    let motor_regen = motor_regen_blended.min(i_brake_discharge_cap);

    (motor_drive, motor_regen)
}

fn solve_quad_power_cap(b_mag: f32, disc: f32, power_w: f32) -> f32 {
    let denom = b_mag + vescpkg_rs::sqrt(disc);
    if denom > 1.0e-5 {
        2.0 * power_w / denom
    } else {
        f32::INFINITY
    }
}

fn accel_thermal_scale(temp_c: f32, start_c: f32, end_c: f32, accel_dec: f32) -> f32 {
    if !temp_c.is_finite() || !start_c.is_finite() || !end_c.is_finite() || end_c <= start_c {
        return 1.0;
    }
    let adj_start = start_c + accel_dec * (25.0 - start_c);
    let adj_end = end_c + accel_dec * (25.0 - end_c);
    if adj_end <= adj_start {
        return if temp_c >= adj_end { 0.0 } else { 1.0 };
    }
    thermal_scale(temp_c, adj_start, adj_end)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trail::{AngularVelocity, Speed, VehicleSpeed};

    fn erpm_from_rad_s(omega_e_rad_s: f32) -> ElectricalSpeed {
        ElectricalSpeed::from_revolutions_per_minute(
            omega_e_rad_s * (60.0 / core::f32::consts::TAU),
        )
    }

    fn running_observer(v_m_s: f32, r_slow: f32, r_transient: f32) -> ObserverOutput {
        ObserverOutput {
            valid: true,
            v_board: BoardSpeed::from_meters_per_second(v_m_s),
            r_raw_vesc: VehicleSpeed::new(Speed::from_meters_per_second(v_m_s)),
            gyro_axle: AngularVelocity::ZERO,
            a_meas_board: Acceleration::ZERO,
            a_free_raw: Acceleration::from_meters_per_second_squared(r_slow + r_transient),
            a_free_board: Acceleration::from_meters_per_second_squared(r_slow + r_transient),
            a_load: Acceleration::from_meters_per_second_squared(r_slow + r_transient),
            r_slow: Acceleration::from_meters_per_second_squared(r_slow),
            r_transient: Acceleration::from_meters_per_second_squared(r_transient),
            confidence: 1.0,
            s_v: 1.0,
            held_dir: if v_m_s >= 0.0 { 1.0 } else { -1.0 },
            propulsion_gain: None,
        }
    }

    #[test]
    fn f1_feedback_first_allocation_preserves_8a_feedback_and_gives_leftover_2a_to_ff() {
        let mut alloc = TrailCurrentAllocator::new();
        let cfg = TrailConfigV1 {
            ff_load_gain: 0.25,
            ff_hit_gain: 0.25,
            ff_slew_a_per_s: 2_000.0,
            ..TrailConfigV1::DEFAULT
        };
        let hw = HardwareHeadroomInput {
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::from_amps(10.0),
                MotorCurrentLimit::from_amps(10.0),
            ),
            ..HardwareHeadroomInput::default()
        };
        let out = alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.02),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(8.0),
                observer: running_observer(4.0, 1.0, 1.0),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw,
            },
        );
        assert_f32_eq!(out.i_fb_granted_motor.as_amps(), 8.0);
        assert_f32_eq!(out.i_fb_clip_motor.as_amps(), 0.0);
        assert_f32_eq!(out.i_ff_granted.as_amps(), 2.0);
        assert_f32_eq!(out.target_motor.as_amps(), 10.0);
    }

    #[test]
    fn f2a_advisory_hv_sheds_ff_while_preserving_core_braking() {
        let mut alloc = TrailCurrentAllocator::new();
        let cfg = TrailConfigV1 {
            ff_load_gain: 0.25,
            ff_hit_gain: 0.25,
            ff_slew_a_per_s: 2_000.0,
            ..TrailConfigV1::DEFAULT
        };
        // Freshly charged resting 20S pack (84.0 V) hits advisory hv_ceil = 86.0 - 2.0 = 84.0 V.
        let hw = HardwareHeadroomInput {
            v_bus: InputVoltage::from_volts(84.0),
            v_hv_start: Voltage::from_volts(86.0),
            electrical_speed: erpm_from_rad_s(400.0),
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::from_amps(60.0),
                MotorCurrentLimit::from_amps(60.0),
            ),
            ..HardwareHeadroomInput::default()
        };
        let out = alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(-30.0),
                observer: running_observer(5.0, -2.0, 0.0),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw,
            },
        );
        assert_f32_eq!(out.h_regen, 0.0);
        assert_f32_eq!(out.i_ff_granted.as_amps(), 0.0);
        assert_f32_eq!(out.i_min_motor.as_amps(), -60.0);
        assert_f32_eq!(out.i_fb_granted_motor.as_amps(), -30.0);
        assert_f32_eq!(out.i_fb_clip_motor.as_amps(), 0.0);

        // BMS CELL_OVER_VOLTAGE alert sheds regen FF without cutting core braking authority.
        let bms_out = alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(-30.0),
                observer: running_observer(5.0, -2.0, 0.0),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: HardwareHeadroomInput {
                    v_bus: InputVoltage::from_volts(72.0),
                    bms_hv_alert: true,
                    ..hw
                },
            },
        );
        assert_f32_eq!(bms_out.h_regen, 0.0);
        assert_f32_eq!(bms_out.i_ff_granted.as_amps(), 0.0);
        assert_f32_eq!(bms_out.i_fb_granted_motor.as_amps(), -30.0);

        // Drive-direction FF stays active even while regen HV margin is exhausted.
        let drive_out = alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.02),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(10.0),
                observer: running_observer(5.0, 1.0, 0.0),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw,
            },
        );
        assert!(drive_out.i_ff_granted.as_amps() > 0.5);
    }

    #[test]
    fn f2b_enforceable_zero_battery_regen_clamps_both_directions_even_near_standstill() {
        let mut alloc = TrailCurrentAllocator::new();
        let cfg = TrailConfigV1::DEFAULT;
        let hw = HardwareHeadroomInput {
            v_bus: InputVoltage::from_volts(72.0),
            battery_current_limits: DirectionalCurrentLimits::new(
                InputCurrent::from_amps(45.0),
                InputCurrent::ZERO,
            ),
            electrical_speed: erpm_from_rad_s(400.0),
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::from_amps(60.0),
                MotorCurrentLimit::from_amps(60.0),
            ),
            ..HardwareHeadroomInput::default()
        };
        for speed in [5.0_f32, 0.25, 0.1] {
            let fwd = alloc.step(
                &cfg,
                AllocatorInput {
                    dt: VescSeconds::from_seconds(0.002),
                    mode: FloatOutBoyMode::Normal,
                    darkride: FloatOutBoyDarkRideState::Upright,
                    ff_permitted: FeedforwardPermission::Allowed,
                    i_fb_req: RideCurrent::from_amps(-30.0),
                    observer: running_observer(speed, -1.0, 0.0),
                    propulsion_gain: PropulsionGain::try_new(0.1),
                    ff_derate: 0.0,
                    hw,
                },
            );
            assert_f32_eq!(fwd.h_regen, 0.0);
            assert_f32_eq!(fwd.i_min_motor.as_amps(), 0.0);
            assert_f32_eq!(fwd.i_fb_granted_motor.as_amps(), 0.0);
            assert_f32_eq!(fwd.i_fb_clip_motor.as_amps(), 30.0);
            assert_f32_eq!(
                clamp_post_ema_motor_current(MotorCurrent::from_amps(-25.0), &fwd).as_amps(),
                0.0
            );
        }

        // Reverse speed puts braking in the positive motor direction (`i_max_motor == 0.0`).
        let rev = alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(25.0),
                observer: running_observer(-5.0, 1.0, 0.0),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: HardwareHeadroomInput {
                    electrical_speed: erpm_from_rad_s(-400.0),
                    ..hw
                },
            },
        );
        assert_f32_eq!(rev.i_max_motor.as_amps(), 0.0);
        assert_f32_eq!(rev.i_fb_granted_motor.as_amps(), 0.0);
        assert_f32_eq!(rev.i_fb_clip_motor.as_amps(), -25.0);

        // Stock `lo_in_current_min / mod_q` gives zero I_d copper credit on regen.
        let with_id = HardwareHeadroomInput {
            foc_i_d: DCurrent::from_amps(40.0),
            ..hw
        };
        let with_id_out = alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(-15.0),
                observer: running_observer(5.0, -1.0, 0.0),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: with_id,
            },
        );
        assert_f32_eq!(with_id_out.i_min_motor.as_amps(), 0.0);
    }

    #[test]
    fn vesc_thermal_envelope_and_accel_dec_preserve_braking() {
        let hw = HardwareHeadroomInput {
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::from_amps(100.0),
                MotorCurrentLimit::from_amps(50.0),
            ),
            mosfet_temp: MosfetTemperature::from_degrees_celsius(85.0),
            mosfet_temp_start: TemperatureLimitStart::from_degrees_celsius(85.0),
            mosfet_temp_end: TemperatureLimitEnd::from_degrees_celsius(100.0),
            temp_accel_dec: Ratio::from_ratio_const(0.15),
            battery_current_limits: DirectionalCurrentLimits::new(
                InputCurrent::from_amps(200.0),
                InputCurrent::from_amps(200.0),
            ),
            ..HardwareHeadroomInput::default()
        };
        let bounds = precompute_motor_bounds(
            &TrailConfigV1::DEFAULT,
            &hw,
            BoardSpeed::from_meters_per_second(4.0),
            FloatOutBoyMode::Normal,
        );
        // At 85 °C (accel range 76..88.75 °C), VESC limits drive to ~29.41 A while preserving full -50 A braking.
        assert!((bounds.i_max_motor.as_amps() - 29.411_76).abs() < 0.02);
        assert_f32_eq!(bounds.i_min_motor.as_amps(), -50.0);

        // At midpoint 92.5 °C (base peak 100 * 0.5 = 50 A), common thermal envelope still keeps -50 A braking.
        let mid_bounds = precompute_motor_bounds(
            &TrailConfigV1::DEFAULT,
            &HardwareHeadroomInput {
                mosfet_temp: MosfetTemperature::from_degrees_celsius(92.5),
                ..hw
            },
            BoardSpeed::from_meters_per_second(4.0),
            FloatOutBoyMode::Normal,
        );
        assert_f32_eq!(mid_bounds.i_min_motor.as_amps(), -50.0);
        assert_f32_eq!(mid_bounds.i_max_motor.as_amps(), 0.0);
    }

    #[test]
    fn split_filter_clamps_partial_advisory_collapse_and_sign_disagreement() {
        let mut alloc = TrailCurrentAllocator::new();
        let cfg = TrailConfigV1 {
            ff_load_gain: 0.5,
            ff_hit_gain: 0.0,
            ff_slew_a_per_s: 250.0,
            ..TrailConfigV1::DEFAULT
        };
        // Ramp core EMA up near +8 A while advisory cap is +20 A and FF holds +4 A.
        let mut last = AllocatorOutput::default();
        for _ in 0..80 {
            last = alloc.step_with_bounds(
                &cfg,
                &BoundedAllocatorInput {
                    dt: VescSeconds::from_seconds(0.002),
                    mode: FloatOutBoyMode::Normal,
                    darkride: FloatOutBoyDarkRideState::Upright,
                    ff_permitted: FeedforwardPermission::Allowed,
                    i_fb_req: RideCurrent::from_amps(8.0),
                    observer_valid: true,
                    v_board: BoardSpeed::from_meters_per_second(4.0),
                    r_slow: Acceleration::from_meters_per_second_squared(1.0),
                    r_transient: Acceleration::ZERO,
                    s_v: 1.0,
                    confidence: 1.0,
                    propulsion_gain: PropulsionGain::try_new(0.1),
                    ff_derate: 0.0,
                    bounds: &PrecomputedMotorBounds {
                        i_min_motor: MotorCurrent::from_amps(-20.0),
                        i_max_motor: MotorCurrent::from_amps(20.0),
                        i_min_ff: MotorCurrent::from_amps(-20.0),
                        i_max_ff: MotorCurrent::from_amps(20.0),
                        ..PrecomputedMotorBounds::default()
                    },
                },
            );
        }
        assert!(last.emitted_motor.as_amps() > 11.5);
        assert!(last.i_ff_granted.as_amps() > 3.5);

        // Partial advisory ceiling reduction (+20 -> +10 A) while enforceable cap stays +20 A:
        // per-tick emitted FF must clamp immediately around core EMA (~+8 A -> max +2 A FF -> <= +10 A).
        let collapsed = alloc.step_with_bounds(
            &cfg,
            &BoundedAllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(8.0),
                observer_valid: true,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                r_slow: Acceleration::from_meters_per_second_squared(1.0),
                r_transient: Acceleration::ZERO,
                s_v: 1.0,
                confidence: 1.0,
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                bounds: &PrecomputedMotorBounds {
                    i_min_motor: MotorCurrent::from_amps(-20.0),
                    i_max_motor: MotorCurrent::from_amps(20.0),
                    i_min_ff: MotorCurrent::from_amps(-10.0),
                    i_max_ff: MotorCurrent::from_amps(10.0),
                    ..PrecomputedMotorBounds::default()
                },
            },
        );
        assert!(collapsed.emitted_motor.as_amps() <= 10.0 + 1.0e-5);
        assert!(collapsed.i_ff_granted.as_amps() <= 2.0 + 1.0e-5);

        // Core reverses request to -2 A while filtered core EMA is still positive: FF must zero immediately.
        let reversed = alloc.step_with_bounds(
            &cfg,
            &BoundedAllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(-2.0),
                observer_valid: true,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                r_slow: Acceleration::from_meters_per_second_squared(1.0),
                r_transient: Acceleration::ZERO,
                s_v: 1.0,
                confidence: 1.0,
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                bounds: &PrecomputedMotorBounds::default(),
            },
        );
        assert_f32_eq!(reversed.i_ff_granted.as_amps(), 0.0);
    }

    #[test]
    fn open_circuit_voltage_estimator_matches_upstream_lag_and_guards_reset() {
        let mut est = OpenCircuitVoltageEstimator::new();
        let dt = VescSeconds::from_seconds(0.002);
        let r_pack = Resistance::from_ohms(0.18);
        // Prime at 83.8 V open circuit.
        let v0 = est.update(
            dt,
            InputVoltage::from_volts(83.8),
            InputCurrent::ZERO,
            r_pack,
        );
        assert_eq!(v0, Some(Voltage::from_volts(83.8)));
        // Apply a 10 A regen step while VESC's 0.02-filtered v_bus has only ticked slightly (~83.836 V after 2 ms).
        let v1 = est
            .update(
                dt,
                InputVoltage::from_volts(83.836),
                InputCurrent::from_amps(-10.0),
                r_pack,
            )
            .expect("valid sample")
            .as_volts();
        // Must NOT drop to ~82.0 V to invent fake regen headroom.
        assert!(v1 > 83.0 && v1 < 83.9, "unexpected OCV jump: {v1}");
        // Invalid sample clears filter priming.
        assert_eq!(
            est.update(
                dt,
                InputVoltage::ZERO,
                InputCurrent::from_amps(-5.0),
                r_pack
            ),
            None
        );
        assert_eq!(
            est.update(
                dt,
                InputVoltage::from_volts(72.0),
                InputCurrent::ZERO,
                r_pack
            ),
            Some(Voltage::from_volts(72.0))
        );
    }

    #[test]
    fn o5_unload_darkride_and_standstill_suppress_optional_ff_cleanly() {
        let mut alloc = TrailCurrentAllocator::new();
        let cfg = TrailConfigV1 {
            ff_load_gain: 0.0,
            ff_hit_gain: 0.3,
            ..TrailConfigV1::DEFAULT
        };
        // Negative transient bump (unload / air): zero negative kick!
        let unload = alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(5.0),
                observer: running_observer(4.0, 0.0, -3.5),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: HardwareHeadroomInput::default(),
            },
        );
        assert_f32_eq!(unload.i_hit_ff_req.as_amps(), 0.0);
        assert_f32_eq!(unload.i_ff_granted.as_amps(), 0.0);

        // Darkride keeps feedback sign flipped properly and forces I_ff == 0.
        let dark = alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Active,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(12.0),
                observer: running_observer(4.0, 2.0, 1.0),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: HardwareHeadroomInput::default(),
            },
        );
        assert_f32_eq!(dark.i_fb_granted_motor.as_amps(), -12.0);
        assert_f32_eq!(dark.i_ff_granted.as_amps(), 0.0);

        // Standstill symmetric limits preserve full feedback pushback in both directions.
        let zero_speed = alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(-45.0),
                observer: running_observer(0.0, 0.0, 2.0),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: HardwareHeadroomInput {
                    motor_current_limits: DirectionalCurrentLimits::new(
                        MotorCurrentLimit::from_amps(60.0),
                        MotorCurrentLimit::from_amps(25.0),
                    ),
                    ..HardwareHeadroomInput::default()
                },
            },
        );
        assert_f32_eq!(zero_speed.i_min_motor.as_amps(), -60.0);
        assert_f32_eq!(zero_speed.i_fb_granted_motor.as_amps(), -45.0);
        assert_f32_eq!(zero_speed.i_ff_granted.as_amps(), 0.0);
    }

    #[test]
    fn o5_reverse_bump_and_unload_preserve_directional_ff() {
        let cfg = TrailConfigV1 {
            ff_load_gain: 0.0,
            ff_hit_gain: 0.3,
            ..TrailConfigV1::DEFAULT
        };
        // Reverse bump impact (`r_transient < 0`) assists reverse travel (`i_hit_ff_req < 0`),
        // while reverse unload (`r_transient > 0`) stays suppressed at zero.
        let mut rev_alloc = TrailCurrentAllocator::new();
        let mut rev_observer = running_observer(-4.0, 0.0, -3.0);
        rev_observer.held_dir = -1.0;
        let rev_hit = rev_alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(-10.0),
                observer: rev_observer,
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: HardwareHeadroomInput::default(),
            },
        );
        assert!(rev_hit.i_hit_ff_req.as_amps() < -5.0);
        assert!(rev_hit.i_ff_granted.as_amps() < 0.0);

        let rev_unload = rev_alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(-10.0),
                observer: ObserverOutput {
                    r_transient: Acceleration::from_meters_per_second_squared(3.0),
                    ..rev_observer
                },
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: HardwareHeadroomInput::default(),
            },
        );
        assert_f32_eq!(rev_unload.i_hit_ff_req.as_amps(), 0.0);
        assert_f32_eq!(rev_unload.i_ff_granted.as_amps(), 0.0);
    }

    #[test]
    fn f2b_standstill_and_micro_creep_keep_symmetric_torque_with_zero_regen() {
        let cfg = TrailConfigV1::DEFAULT;
        let motor_60a = DirectionalCurrentLimits::new(
            MotorCurrentLimit::from_amps(60.0),
            MotorCurrentLimit::from_amps(60.0),
        );
        let zero_regen =
            DirectionalCurrentLimits::new(InputCurrent::from_amps(45.0), InputCurrent::ZERO);
        let creep_hw = |omega_e_rad_s| HardwareHeadroomInput {
            v_bus: InputVoltage::from_volts(72.0),
            battery_current_limits: zero_regen,
            electrical_speed: erpm_from_rad_s(omega_e_rad_s),
            foc_flux_linkage: FluxLinkage::from_webers(0.025),
            foc_motor_r: Resistance::from_ohms(0.03),
            motor_current_limits: motor_60a,
            ..HardwareHeadroomInput::default()
        };

        // At electrical standstill (`omega_e = 0`) there is no back-EMF, so both directions
        // discharge the battery through copper loss and retain full balancing authority even
        // when `battery_current_limits.negative() == InputCurrent::ZERO`.
        let standstill = precompute_motor_bounds(
            &cfg,
            &HardwareHeadroomInput {
                v_bus: InputVoltage::from_volts(72.0),
                battery_current_limits: zero_regen,
                electrical_speed: ElectricalSpeed::ZERO,
                motor_current_limits: motor_60a,
                ..HardwareHeadroomInput::default()
            },
            BoardSpeed::ZERO,
            FloatOutBoyMode::Normal,
        );
        assert_f32_eq!(standstill.i_max_motor.as_amps(), 60.0);
        assert_f32_eq!(standstill.i_min_motor.as_amps(), -60.0);

        // Conversely, when battery discharge allowance is zero at electrical standstill, copper loss
        // would draw battery power in either direction, so both drive and brake bounds collapse to 0.
        let zero_discharge_standstill = precompute_motor_bounds(
            &cfg,
            &HardwareHeadroomInput {
                v_bus: InputVoltage::from_volts(72.0),
                battery_current_limits: DirectionalCurrentLimits::new(
                    InputCurrent::ZERO,
                    InputCurrent::from_amps(20.0),
                ),
                electrical_speed: ElectricalSpeed::ZERO,
                motor_current_limits: motor_60a,
                ..HardwareHeadroomInput::default()
            },
            BoardSpeed::ZERO,
            FloatOutBoyMode::Normal,
        );
        assert_f32_eq!(zero_discharge_standstill.i_max_motor.as_amps(), 0.0);
        assert_f32_eq!(zero_discharge_standstill.i_min_motor.as_amps(), 0.0);

        // Micro-creep at 1 ERPM (~0.105 rad/s, copper losses dominate tiny back-EMF) keeps
        // bidirectional balancing authority instead of dropping off a cliff at `b_mag > 1e-5`,
        // then smoothly tapers to zero once genuine regen capability builds with speed.
        let micro_creep = precompute_motor_bounds(
            &cfg,
            &creep_hw(0.105),
            BoardSpeed::ZERO,
            FloatOutBoyMode::Normal,
        );
        assert_f32_eq!(micro_creep.i_max_motor.as_amps(), 60.0);
        assert_f32_eq!(micro_creep.i_min_motor.as_amps(), -60.0);

        let mid_creep = precompute_motor_bounds(
            &cfg,
            &creep_hw(0.56),
            BoardSpeed::ZERO,
            FloatOutBoyMode::Normal,
        );
        assert!(mid_creep.i_min_motor.as_amps() < 0.0 && mid_creep.i_min_motor.as_amps() > -60.0);

        let full_regen_cap = precompute_motor_bounds(
            &cfg,
            &creep_hw(2.28),
            BoardSpeed::ZERO,
            FloatOutBoyMode::Normal,
        );
        assert_f32_eq!(full_regen_cap.i_min_motor.as_amps(), 0.0);
    }

    #[test]
    fn f2b_electrical_polarity_drives_both_bounds_and_ff_headroom() {
        let cfg = TrailConfigV1::DEFAULT;

        // When axle pitch motion makes observer `v_board_m_s` negative while the motor is still
        // spinning positively (`omega_e_rad_s > 0`), drive vs regen polarity must follow
        // `omega_e_rad_s`: positive drive remains available and negative regen is blocked.
        let cross_sign = precompute_motor_bounds(
            &cfg,
            &HardwareHeadroomInput {
                v_bus: InputVoltage::from_volts(72.0),
                battery_current_limits: DirectionalCurrentLimits::new(
                    InputCurrent::from_amps(45.0),
                    InputCurrent::ZERO,
                ),
                electrical_speed: erpm_from_rad_s(120.0),
                motor_current_limits: DirectionalCurrentLimits::new(
                    MotorCurrentLimit::from_amps(60.0),
                    MotorCurrentLimit::from_amps(60.0),
                ),
                ..HardwareHeadroomInput::default()
            },
            BoardSpeed::from_meters_per_second(-0.3),
            FloatOutBoyMode::Normal,
        );
        assert_f32_eq!(cross_sign.i_max_motor.as_amps(), 60.0);
        assert_f32_eq!(cross_sign.i_min_motor.as_amps(), 0.0);

        // Feedforward power-flow headroom must also follow electrical polarity when `v_board`
        // and `omega_e` temporarily have opposite signs.
        let mut ff_alloc = TrailCurrentAllocator::new();
        let ff_cfg = TrailConfigV1 {
            ff_load_gain: 0.25,
            ff_hit_gain: 0.0,
            ff_slew_a_per_s: 2_000.0,
            ..TrailConfigV1::DEFAULT
        };
        let ff_cross = ff_alloc.step(
            &ff_cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.02),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(-5.0),
                observer: ObserverOutput {
                    valid: true,
                    v_board: BoardSpeed::from_meters_per_second(-0.35),
                    r_slow: Acceleration::from_meters_per_second_squared(-2.0),
                    s_v: 1.0,
                    confidence: 1.0,
                    ..ObserverOutput::default()
                },
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: HardwareHeadroomInput {
                    v_bus: InputVoltage::from_volts(72.0),
                    v_hv_start: Voltage::ZERO,
                    battery_current_limits: DirectionalCurrentLimits::new(
                        InputCurrent::from_amps(40.0),
                        InputCurrent::from_amps(5.0),
                    ),
                    i_batt_unfiltered: InputCurrent::from_amps(-5.0),
                    electrical_speed: erpm_from_rad_s(120.0),
                    motor_current_limits: DirectionalCurrentLimits::new(
                        MotorCurrentLimit::from_amps(60.0),
                        MotorCurrentLimit::from_amps(60.0),
                    ),
                    ..HardwareHeadroomInput::default()
                },
            },
        );
        assert_f32_eq!(ff_cross.i_ff_granted.as_amps(), 0.0);
        assert_f32_eq!(ff_cross.h_batt, 0.0);
    }

    #[test]
    fn allocator_voc_override_and_drive_headroom() {
        let cfg = TrailConfigV1 {
            ff_load_gain: 0.5,
            ff_hit_gain: 0.0,
            ff_slew_a_per_s: 250.0,
            ..TrailConfigV1::DEFAULT
        };

        let mut alloc = TrailCurrentAllocator::new();
        let out1 = alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.02),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(-10.0),
                observer: running_observer(4.0, -2.0, 0.0),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: HardwareHeadroomInput {
                    v_bus: InputVoltage::from_volts(72.0),
                    v_oc_est: None,
                    v_hv_start: Voltage::from_volts(84.0),
                    ..HardwareHeadroomInput::default()
                },
            },
        );
        assert!(out1.h_regen > 0.0);
        for _ in 0..50 {
            let _ = alloc.step(
                &cfg,
                AllocatorInput {
                    dt: VescSeconds::from_seconds(0.02),
                    mode: FloatOutBoyMode::Normal,
                    darkride: FloatOutBoyDarkRideState::Upright,
                    ff_permitted: FeedforwardPermission::Allowed,
                    i_fb_req: RideCurrent::from_amps(-10.0),
                    observer: running_observer(4.0, -2.0, 0.0),
                    propulsion_gain: PropulsionGain::try_new(0.1),
                    ff_derate: 0.0,
                    hw: HardwareHeadroomInput {
                        v_bus: InputVoltage::from_volts(85.0),
                        v_oc_est: Some(Voltage::from_volts(72.0)),
                        v_hv_start: Voltage::from_volts(84.0),
                        ..HardwareHeadroomInput::default()
                    },
                },
            );
        }
        let fallback = alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.02),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(-10.0),
                observer: running_observer(4.0, -2.0, 0.0),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: HardwareHeadroomInput {
                    v_bus: InputVoltage::from_volts(85.0),
                    v_oc_est: None,
                    v_hv_start: Voltage::from_volts(84.0),
                    ..HardwareHeadroomInput::default()
                },
            },
        );
        assert_f32_eq!(fallback.h_regen, 0.0);
    }

    #[test]
    fn allocator_clears_drive_ff_on_zero_headroom() {
        let cfg = TrailConfigV1 {
            ff_load_gain: 0.5,
            ff_hit_gain: 0.0,
            ff_slew_a_per_s: 250.0,
            ..TrailConfigV1::DEFAULT
        };

        let mut drive_alloc = TrailCurrentAllocator::new();
        let granted = drive_alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.1),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(5.0),
                observer: running_observer(4.0, 1.0, 0.0),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: HardwareHeadroomInput {
                    i_batt_unfiltered: InputCurrent::from_amps(5.0),
                    battery_current_limits: DirectionalCurrentLimits::new(
                        InputCurrent::from_amps(45.0),
                        InputCurrent::from_amps(35.0),
                    ),
                    electrical_speed: erpm_from_rad_s(60.0),
                    ..HardwareHeadroomInput::default()
                },
            },
        );
        assert!(granted.i_ff_granted.as_amps() > 0.0);
        let depleted = drive_alloc.step(
            &cfg,
            AllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(5.0),
                observer: running_observer(4.0, 1.0, 0.0),
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                hw: HardwareHeadroomInput {
                    i_batt_unfiltered: InputCurrent::from_amps(45.0),
                    battery_current_limits: DirectionalCurrentLimits::new(
                        InputCurrent::from_amps(45.0),
                        InputCurrent::from_amps(35.0),
                    ),
                    electrical_speed: erpm_from_rad_s(60.0),
                    ..HardwareHeadroomInput::default()
                },
            },
        );
        assert_f32_eq!(depleted.i_ff_granted.as_amps(), 0.0);
    }

    #[test]
    fn allocator_post_slew_core_bound_accel_dec_one_and_rock_spin() {
        let cfg = TrailConfigV1 {
            ff_load_gain: 0.5,
            ff_hit_gain: 0.0,
            ff_slew_a_per_s: 250.0,
            ..TrailConfigV1::DEFAULT
        };

        let mut slew_alloc = TrailCurrentAllocator::new();
        slew_alloc.prev_ff_motor_a = 5.0;
        let bounded = slew_alloc.step_with_bounds(
            &cfg,
            &BoundedAllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(9.0),
                observer_valid: true,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                r_slow: Acceleration::from_meters_per_second_squared(0.2),
                r_transient: Acceleration::ZERO,
                s_v: 1.0,
                confidence: 1.0,
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                bounds: &PrecomputedMotorBounds {
                    forward_electrical_polarity: true,
                    i_min_motor: MotorCurrent::from_amps(-10.0),
                    i_max_motor: MotorCurrent::from_amps(10.0),
                    i_min_ff: MotorCurrent::from_amps(-10.0),
                    i_max_ff: MotorCurrent::from_amps(10.0),
                    h_temp: 1.0,
                    h_regen: 1.0,
                    h_duty: 1.0,
                    h_batt_drive: 1.0,
                    h_batt_regen: 1.0,
                },
            },
        );
        assert!((bounded.i_fb_granted_motor + bounded.i_ff_granted).as_amps() <= 10.0001);

        let dec1 = precompute_motor_bounds(
            &TrailConfigV1::DEFAULT,
            &HardwareHeadroomInput {
                mosfet_temp: MosfetTemperature::from_degrees_celsius(80.0),
                mosfet_temp_start: TemperatureLimitStart::from_degrees_celsius(85.0),
                mosfet_temp_end: TemperatureLimitEnd::from_degrees_celsius(100.0),
                temp_accel_dec: Ratio::FULL,
                ..HardwareHeadroomInput::default()
            },
            BoardSpeed::from_meters_per_second(4.0),
            FloatOutBoyMode::Normal,
        );
        assert_f32_eq!(dec1.i_max_motor.as_amps(), 0.0);

        let rock_spin = precompute_motor_bounds(
            &TrailConfigV1::DEFAULT,
            &HardwareHeadroomInput {
                electrical_speed: erpm_from_rad_s(22.5),
                motor_current_limits: DirectionalCurrentLimits::new(
                    MotorCurrentLimit::from_amps(60.0),
                    MotorCurrentLimit::from_amps(25.0),
                ),
                ..HardwareHeadroomInput::default()
            },
            BoardSpeed::ZERO,
            FloatOutBoyMode::Normal,
        );
        assert_f32_eq!(rock_spin.i_min_motor.as_amps(), -25.0);
    }

    #[test]
    fn drive_cap_limit_constrains_drive_without_clipping_braking_torque() {
        let cfg = TrailConfigV1::DEFAULT;
        let fwd_capped = precompute_motor_bounds(
            &cfg,
            &HardwareHeadroomInput {
                v_bus: InputVoltage::from_volts(72.0),
                electrical_speed: erpm_from_rad_s(150.0),
                motor_current_limits: DirectionalCurrentLimits::new(
                    MotorCurrentLimit::from_amps(60.0),
                    MotorCurrentLimit::from_amps(60.0),
                ),
                battery_current_limits: DirectionalCurrentLimits::new(
                    InputCurrent::from_amps(45.0),
                    InputCurrent::from_amps(35.0),
                ),
                drive_cap_limit: crate::trail::DriveCapLimit::try_new(15.0),
                ..HardwareHeadroomInput::default()
            },
            BoardSpeed::from_meters_per_second(3.0),
            FloatOutBoyMode::Normal,
        );
        assert_f32_eq!(fwd_capped.i_max_motor.as_amps(), 15.0);
        assert_f32_eq!(fwd_capped.i_min_motor.as_amps(), -60.0);
        assert!(fwd_capped.i_max_ff.as_amps() <= 15.0);

        let rev_capped = precompute_motor_bounds(
            &cfg,
            &HardwareHeadroomInput {
                v_bus: InputVoltage::from_volts(72.0),
                electrical_speed: erpm_from_rad_s(-150.0),
                motor_current_limits: DirectionalCurrentLimits::new(
                    MotorCurrentLimit::from_amps(60.0),
                    MotorCurrentLimit::from_amps(60.0),
                ),
                battery_current_limits: DirectionalCurrentLimits::new(
                    InputCurrent::from_amps(45.0),
                    InputCurrent::from_amps(35.0),
                ),
                drive_cap_limit: crate::trail::DriveCapLimit::try_new(15.0),
                ..HardwareHeadroomInput::default()
            },
            BoardSpeed::from_meters_per_second(-3.0),
            FloatOutBoyMode::Normal,
        );
        assert_f32_eq!(rev_capped.i_min_motor.as_amps(), -15.0);
        assert_f32_eq!(rev_capped.i_max_motor.as_amps(), 60.0);
    }
}
