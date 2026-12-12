//! Feedback-first current allocator, physical battery->motor bounds, and load/hit feedforward.
//!
//! Ensures core balancing PID stabilization always receives first claim on available
//! motor, battery, duty, thermal, and HV regen capacity while shedding optional
//! feedforward gracefully and clamping both pre- and post-EMA commands inside hard limits.

use crate::protocol::{FloatOutBoyDarkRideState, FloatOutBoyMode};
#[cfg(test)]
use crate::trail::ObserverOutput;
use crate::trail::physics::{BoardSpeed, RideCurrent};
use crate::trail::{Acceleration, MotorCurrent, PropulsionGain, TrailConfigV1, VescSeconds};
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
    /// `precompute_motor_bounds` falls back to `v_bus` when this estimate is absent or invalid.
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
    /// Whether optional feedforward is permitted.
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
#[cfg(test)]
impl<'a> BoundedAllocatorInput<'a> {
    pub(crate) fn normal_test_input(
        bounds: &'a PrecomputedMotorBounds,
        observer: ObserverOutput,
    ) -> Self {
        Self {
            dt: VescSeconds::from_seconds(0.002),
            mode: FloatOutBoyMode::Normal,
            darkride: FloatOutBoyDarkRideState::Upright,
            ff_permitted: FeedforwardPermission::Allowed,
            i_fb_req: RideCurrent::ZERO,
            observer_valid: observer.is_primed(),
            v_board: observer.v_board,
            r_slow: observer.r_slow,
            r_transient: observer.r_transient,
            s_v: observer.s_v,
            confidence: observer.confidence,
            propulsion_gain: PropulsionGain::try_new(0.1),
            ff_derate: 0.0,
            bounds,
        }
    }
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
    pub(crate) applied_gains: crate::trail::GainScheduleOutput,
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
    /// EMA-filtered core feedback in motor coordinates, already clamped to motor bounds.
    pub(crate) feedback_ema_motor: MotorCurrent,
    /// Optional sustained-load feedforward requested (motor frame, upright-gated).
    pub i_load_ff_req: MotorCurrent,
    /// Optional bump feedforward requested (motor frame, upright-gated).
    pub i_hit_ff_req: MotorCurrent,
    /// Total optional feedforward granted (motor frame).
    pub i_ff_granted: MotorCurrent,
    /// Incremental reference request, independent of base feedback.
    pub shaping_request: MotorCurrent,
    /// Admitted after both base feedback and feedforward.
    pub shaping_granted: MotorCurrent,
    /// Total pre-EMA target including both optional grants.
    pub target_motor: MotorCurrent,
    /// Final filtered feedback plus both optional grants, within motor limits.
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

impl AllocatorOutput {
    pub(crate) fn shaping_fraction(&self) -> f32 {
        let request = self.shaping_request.as_amps();
        if request.abs() > 1.0e-6 {
            // During slew-down some granted current can belong to the previous
            // reference. Only credit the matching portion of this request.
            (self.shaping_granted.as_amps() / request).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }
}

/// Stateful feedback-first allocator with split core/FF filtering and slew limiting.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailCurrentAllocator {
    prev_ff_motor_a: f32,
    previous_shaping: MotorCurrent,
    fb_ema_motor_a: f32,
}

// Optional demand shares a single signed budget. Taper to zero at either
// feedback crossing, including while the EMA lags the instantaneous request.
fn optional_window(lo: f32, hi: f32, granted: f32, filtered: f32) -> (f32, f32) {
    let (neg, pos) = remaining_ff_window(lo, hi, granted, filtered);
    (
        neg.max(0.5 * granted.max(filtered).min(0.0)),
        pos.min(0.5 * granted.min(filtered).max(0.0)),
    )
}

impl TrailCurrentAllocator {
    /// Construct a zeroed allocator.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            prev_ff_motor_a: 0.0,
            previous_shaping: MotorCurrent::ZERO,
            fb_ema_motor_a: 0.0,
        }
    }

    /// Clear slew and filtered core EMA on engage or fault exit.
    pub fn reset(&mut self) {
        self.prev_ff_motor_a = 0.0;
        self.previous_shaping = MotorCurrent::ZERO;
        self.fb_ema_motor_a = 0.0;
    }

    #[cfg(test)]
    pub(crate) fn seed_fb_ema_for_test(&mut self, amps: f32) {
        self.fb_ema_motor_a = amps;
    }

    /// Lightweight 620 Hz feedback-first allocation against precomputed bounds.
    #[must_use]
    pub fn step_with_bounds(
        &mut self,
        config: &TrailConfigV1,
        input: &BoundedAllocatorInput<'_>,
    ) -> AllocatorOutput {
        self.step_with_shaping(config, input, MotorCurrent::ZERO)
    }

    pub(crate) fn step_with_shaping(
        &mut self,
        config: &TrailConfigV1,
        input: &BoundedAllocatorInput<'_>,
        shaping: MotorCurrent,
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

        let previous_ff = self.prev_ff_motor_a;
        let (ff_granted, h_motor, h_batt) = self.allocate_feedforward(
            config,
            input,
            ff_clear,
            (i_fb_req_motor, i_fb_granted_motor, ema_fb),
            i_load_ff_req,
            i_hit_ff_req,
        );

        let granted =
            self.allocate_shaping(config, input, shaping, previous_ff, i_fb_granted_motor);
        let optional = ff_granted + granted;
        let target_motor = clamp_finite(i_fb_granted_motor + optional, i_min_fb, i_max_fb);
        let emitted_motor = clamp_finite(ema_fb + optional, i_min_fb, i_max_fb);

        AllocatorOutput {
            applied_gains: crate::trail::GainScheduleOutput::default(),
            i_min_motor: MotorCurrent::from_amps(i_min_fb),
            i_max_motor: MotorCurrent::from_amps(i_max_fb),
            i_fb_req_motor: MotorCurrent::from_amps(i_fb_req_motor),
            i_fb_granted_motor: MotorCurrent::from_amps(i_fb_granted_motor),
            i_fb_clip_motor: MotorCurrent::from_amps(i_fb_clip_motor),
            feedback_ema_motor: MotorCurrent::from_amps(ema_fb),
            i_load_ff_req: MotorCurrent::from_amps(i_load_ff_req),
            i_hit_ff_req: MotorCurrent::from_amps(i_hit_ff_req),
            i_ff_granted: MotorCurrent::from_amps(ff_granted),
            shaping_request: shaping,
            shaping_granted: MotorCurrent::from_amps(granted),
            target_motor: MotorCurrent::from_amps(target_motor),
            emitted_motor: MotorCurrent::from_amps(emitted_motor),
            h_duty,
            h_motor,
            h_batt,
            h_temp,
            h_regen,
        }
    }

    fn allocate_shaping(
        &mut self,
        config: &TrailConfigV1,
        input: &BoundedAllocatorInput<'_>,
        shaping: MotorCurrent,
        previous_ff: f32,
        i_fb_granted_motor: f32,
    ) -> f32 {
        let dt_s = input.dt.as_seconds();
        let ema_fb = self.fb_ema_motor_a;
        let ff_granted = self.prev_ff_motor_a;
        let (lo, hi) = optional_window(
            input
                .bounds
                .i_min_ff
                .as_amps()
                .max(input.bounds.i_min_motor.as_amps()),
            input
                .bounds
                .i_max_ff
                .as_amps()
                .min(input.bounds.i_max_motor.as_amps()),
            i_fb_granted_motor,
            ema_fb,
        );
        let dir = if input.bounds.forward_electrical_polarity {
            1.0
        } else {
            -1.0
        };
        let permitted = input.ff_permitted.is_allowed()
            && input.observer_valid
            && input.mode == FloatOutBoyMode::Normal
            && input.darkride == FloatOutBoyDarkRideState::Upright
            && input.bounds.h_temp > 0.0
            && input.bounds.h_duty > 0.0
            && dt_s.is_finite()
            && dt_s > 0.0;
        // FF consumes part of this tick's slew allowance. Protection and a
        // shrinking recovery or hardware envelope always take precedence.
        let available = (config.ff_slew_a_per_s * dt_s - (ff_granted - previous_ff).abs()).max(0.0);
        let requested = shaping.as_amps();
        let granted = if permitted && requested.is_finite() {
            let next = self.previous_shaping.as_amps()
                + (requested - self.previous_shaping.as_amps()).clamp(-available, available);
            let limited = clamp_finite(next, lo - ff_granted, hi - ff_granted);
            if ff_direction_blocked(input.bounds, limited, dir) {
                0.0
            } else {
                limited
            }
        } else {
            0.0
        };
        self.previous_shaping = MotorCurrent::from_amps(granted);
        granted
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
                optional_window(i_min_ff, i_max_ff, i_fb_granted_motor, ema_fb);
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

fn thermal_scale(temp_c: f32, start_c: f32, end_c: f32) -> Option<f32> {
    if !temp_c.is_finite() || !start_c.is_finite() || !end_c.is_finite() || end_c <= start_c {
        return None;
    }
    Some(if temp_c <= start_c {
        1.0
    } else if temp_c >= end_c {
        0.0
    } else {
        ((end_c - temp_c) / (end_c - start_c)).clamp(0.0, 1.0)
    })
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
    // Missing evidence forbids optional current. Keep the valid channel's
    // foldback for stabilization instead of cutting all recovery torque.
    let h_temp = t_fet.unwrap_or(0.0).min(t_mot.unwrap_or(0.0));
    let t_fet = t_fet.unwrap_or(1.0);
    let t_mot = t_mot.unwrap_or(1.0);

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
    } else {
        // Bound the whole interval from zero to the command. Near the
        // double root replace sqrt(D) by its tangent at 1% of 4*a*P.
        // Concavity makes the denominator no smaller for D >= 0, so the
        // result stays inside the low-current branch. For D < 0 the
        // quadratic has no forbidden interval. Continue that same tangent
        // until the discharge and motor limits take over.
        let knee = 0.01 * 4.0 * a_quad * p_regen_allow;
        if disc_regen >= knee {
            solve_quad_power_cap(b_mag, disc_regen, p_regen_allow)
        } else {
            let denom = b_mag + (disc_regen + knee) / (2.0 * vescpkg_rs::sqrt(knee));
            if denom > 0.0 {
                2.0 * p_regen_allow / denom
            } else {
                f32::INFINITY
            }
        }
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
    thermal_scale(temp_c, adj_start, adj_end).unwrap_or(1.0)
}

#[cfg(test)]
#[path = "allocator_tests.rs"]
mod tests;
