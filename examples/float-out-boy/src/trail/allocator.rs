//! Feedback-first current allocator, physical battery->motor bounds, and load/hit feedforward.
//!
//! Ensures core balancing PID stabilization always receives first claim on available
//! motor, battery, duty, thermal, and HV regen capacity while shedding optional
//! feedforward gracefully and clamping both pre- and post-EMA commands inside hard limits.

use crate::protocol::{FloatOutBoyDarkRideState, FloatOutBoyMode};
use crate::trail::{ObserverOutput, TrailConfigV1};
use vescpkg_rs::prelude::{Current, MotorCurrent};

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
    /// Positive forward motor drive limit (`l_current_max`, `A >= 0`).
    pub motor_current_max_a: f32,
    /// Motor braking magnitude limit (`|l_current_min|`, `A >= 0`).
    pub motor_current_min_a: f32,
    /// Battery discharge current limit (`l_in_current_max`, `A >= 0`).
    pub battery_drive_max_a: f32,
    /// Battery regen current magnitude limit (`|l_in_current_min|`, `A >= 0`).
    pub battery_regen_max_a: f32,
    /// Instantaneous unfiltered battery current (`A`, positive = discharging).
    pub i_batt_unfiltered_a: f32,
    /// Instantaneous bus voltage (`V`).
    pub v_bus_v: f32,
    /// High-voltage pushback threshold (`V`). Zero disables HV regen clipping.
    pub v_hv_start_v: f32,
    /// Effective pack internal resistance (`Ohm`).
    pub r_pack_ohm: f32,
    /// Duty cycle limit with safety margin (`0.0..=1.0`).
    pub duty_max_with_margin: f32,
    /// Instantaneous raw motor duty magnitude (`0.0..=1.0`).
    pub motor_duty_abs: f32,
    /// MOSFET temperature (`C`), start limit (`C`), and end limit (`C`).
    pub mosfet_temp_c: f32,
    /// MOSFET temperature limit start (`C`).
    pub mosfet_temp_start_c: f32,
    /// MOSFET temperature limit end (`C`).
    pub mosfet_temp_end_c: f32,
    /// Motor temperature (`C`), start limit (`C`), and end limit (`C`).
    pub motor_temp_c: f32,
    /// Motor temperature limit start (`C`).
    pub motor_temp_start_c: f32,
    /// Motor temperature limit end (`C`).
    pub motor_temp_end_c: f32,
    /// Electrical angular speed `omega_e` (`rad/s`, signed with directional motor frame).
    pub omega_e_rad_s: f32,
    /// Effective stator resistance `R_s` (`Ohm`).
    pub foc_motor_r_ohm: f32,
    /// Effective flux linkage `psi_f` (`Wb`).
    pub foc_flux_linkage_wb: f32,
    /// Present FOC `I_d` current magnitude/value (`A`).
    pub foc_i_d_a: f32,
}

impl Default for HardwareHeadroomInput {
    fn default() -> Self {
        Self {
            motor_current_max_a: 60.0,
            motor_current_min_a: 60.0,
            battery_drive_max_a: 45.0,
            battery_regen_max_a: 35.0,
            i_batt_unfiltered_a: 0.0,
            v_bus_v: 72.0,
            v_hv_start_v: 84.0,
            r_pack_ohm: 0.18,
            duty_max_with_margin: 0.90,
            motor_duty_abs: 0.0,
            mosfet_temp_c: 30.0,
            mosfet_temp_start_c: 85.0,
            mosfet_temp_end_c: 100.0,
            motor_temp_c: 35.0,
            motor_temp_start_c: 95.0,
            motor_temp_end_c: 115.0,
            omega_e_rad_s: 0.0,
            foc_motor_r_ohm: 0.04,
            foc_flux_linkage_wb: 0.012,
            foc_i_d_a: 0.0,
        }
    }
}

/// Complete single-tick input to [`TrailCurrentAllocator::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AllocatorInput {
    /// Step period in seconds (`> 0.0`).
    pub dt_s: f32,
    /// Active ride mode (`Normal`, `HandTest`, `Flywheel`).
    pub mode: FloatOutBoyMode,
    /// Active darkride orientation state.
    pub darkride: FloatOutBoyDarkRideState,
    /// Whether `TrailMode::TrailFeel` optional feedforward is permitted
    /// (not ramping soft-start, no Pushback/Centering/`ReverseStop`/Duty protection, no wheelslip).
    pub ff_permitted: FeedforwardPermission,
    /// Core PID stabilization current request (`i_fb_req`, directional ride frame, `A`).
    pub i_fb_req_a: f32,
    /// Latest observer snapshot.
    pub observer: ObserverOutput,
    /// Effective `k_a = K_t / (r_w * m)` in `m / (s^2 * A)`. Zero suppresses feedforward.
    pub k_a_m_s2_per_a: f32,
    /// Turn/carve optional feedforward derate fraction in `[0.0, 1.0]`.
    pub ff_derate: f32,
    /// Instantaneous hardware limits & electrical measurements.
    pub hw: HardwareHeadroomInput,
}

/// Compact hardware bounds & headroom snapshot precomputed at 500 Hz for the 620 Hz IMU loop.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrecomputedMotorBounds {
    /// Minimum allowed motor-frame current (`A <= 0`).
    pub i_min_motor_a: f32,
    /// Maximum allowed motor-frame current (`A >= 0`).
    pub i_max_motor_a: f32,
    /// Thermal margin headroom in `[0.0, 1.0]`.
    pub h_temp: f32,
    /// High-voltage regen margin in `[0.0, 1.0]`.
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
            i_min_motor_a: -60.0,
            i_max_motor_a: 60.0,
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
pub struct BoundedAllocatorInput {
    /// Step period in seconds (`> 0.0`).
    pub dt_s: f32,
    /// Active ride mode (`Normal`, `HandTest`, `Flywheel`).
    pub mode: FloatOutBoyMode,
    /// Active darkride orientation state.
    pub darkride: FloatOutBoyDarkRideState,
    /// Whether `TrailMode::TrailFeel` optional feedforward is permitted.
    pub ff_permitted: FeedforwardPermission,
    /// Core PID stabilization current request (`i_fb_req`, directional ride frame, `A`).
    pub i_fb_req_a: f32,
    /// True when observer output is primed and valid.
    pub observer_valid: bool,
    /// Kinematics-corrected board speed (`m/s`).
    pub v_board_m_s: f32,
    /// Slow sustained longitudinal load (`m/s^2`).
    pub r_slow_m_s2: f32,
    /// Transient disturbance (`m/s^2`).
    pub r_transient_m_s2: f32,
    /// Smooth speed confidence weight in `[0.0, 1.0]`.
    pub s_v: f32,
    /// Dynamic observer confidence in `[0.0, 1.0]`.
    pub confidence: f32,
    /// Effective `k_a = K_t / (r_w * m)` in `m / (s^2 * A)`. Zero suppresses feedforward.
    pub k_a_m_s2_per_a: f32,
    /// Turn/carve optional feedforward derate fraction in `[0.0, 1.0]`.
    pub ff_derate: f32,
    /// Precomputed directional limits and normalized hardware headrooms.
    pub bounds: PrecomputedMotorBounds,
}

/// Precompute signed motor bounds and directional headrooms on the 500 Hz thread.
#[must_use]
pub fn precompute_motor_bounds(
    config: &TrailConfigV1,
    hw: &HardwareHeadroomInput,
    v_board_m_s: f32,
    mode: FloatOutBoyMode,
) -> PrecomputedMotorBounds {
    let (i_min_motor_a, i_max_motor_a, h_temp, h_regen, h_duty) =
        compute_signed_motor_bounds(config, hw, v_board_m_s, mode);
    PrecomputedMotorBounds {
        i_min_motor_a,
        i_max_motor_a,
        h_temp,
        h_regen,
        h_duty,
        h_batt_drive: compute_battery_headroom(hw, BatteryPowerFlow::Drive),
        h_batt_regen: compute_battery_headroom(hw, BatteryPowerFlow::Regen),
    }
}

/// Signed motor bounds, directional headrooms, and feedback/FF grants emitted by [`TrailCurrentAllocator`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct AllocatorOutput {
    /// Minimum allowed motor-frame current (`A <= 0`).
    pub i_min_motor_a: f32,
    /// Maximum allowed motor-frame current (`A >= 0`).
    pub i_max_motor_a: f32,
    /// Core PID request mapped to motor frame (post-darkride sign, `A`).
    pub i_fb_req_motor_a: f32,
    /// Core PID current granted first inside `[i_min_motor_a, i_max_motor_a]` (`A`).
    pub i_fb_granted_motor_a: f32,
    /// Core feedback clipping amount (`i_fb_granted_motor_a - i_fb_req_motor_a`, `A`).
    pub i_fb_clip_motor_a: f32,
    /// Optional sustained-load feedforward requested (`A`).
    pub i_load_ff_req_a: f32,
    /// Optional bump feedforward requested (`A`).
    pub i_hit_ff_req_a: f32,
    /// Total optional feedforward granted (`A`).
    pub i_ff_granted_a: f32,
    /// Total target current sent to the 25 Hz output EMA (`A`, motor frame).
    pub target_motor_a: f32,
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

/// Stateful feedback-first allocator with feedforward slew limiter.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailCurrentAllocator {
    prev_ff_motor_a: f32,
}

impl TrailCurrentAllocator {
    /// Construct a zeroed allocator.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            prev_ff_motor_a: 0.0,
        }
    }

    /// Clear slew history on engage or fault exit.
    pub fn reset(&mut self) {
        self.prev_ff_motor_a = 0.0;
    }

    /// Compute signed motor bounds, allocate core feedback first, then allocate bounded optional FF.
    #[must_use]
    pub fn step(&mut self, config: &TrailConfigV1, input: AllocatorInput) -> AllocatorOutput {
        let bounds =
            precompute_motor_bounds(config, &input.hw, input.observer.v_board_m_s, input.mode);
        self.step_with_bounds(
            config,
            &BoundedAllocatorInput {
                dt_s: input.dt_s,
                mode: input.mode,
                darkride: input.darkride,
                ff_permitted: input.ff_permitted,
                i_fb_req_a: input.i_fb_req_a,
                observer_valid: input.observer.valid,
                v_board_m_s: input.observer.v_board_m_s,
                r_slow_m_s2: input.observer.r_slow_m_s2,
                r_transient_m_s2: input.observer.r_transient_m_s2,
                s_v: input.observer.s_v,
                confidence: input.observer.confidence,
                k_a_m_s2_per_a: input.k_a_m_s2_per_a,
                ff_derate: input.ff_derate,
                bounds,
            },
        )
    }

    /// Lightweight 620 Hz feedback-first allocation against precomputed bounds.
    #[inline]
    #[must_use]
    pub fn step_with_bounds(
        &mut self,
        config: &TrailConfigV1,
        input: &BoundedAllocatorInput,
    ) -> AllocatorOutput {
        let i_min_motor = input.bounds.i_min_motor_a;
        let i_max_motor = input.bounds.i_max_motor_a;
        let h_temp = input.bounds.h_temp;
        let h_regen = input.bounds.h_regen;
        let h_duty = input.bounds.h_duty;

        let i_fb_req_motor = input
            .darkride
            .apply_sign(MotorCurrent::new(Current::from_amps(input.i_fb_req_a)))
            .current()
            .as_amps();
        let i_fb_granted_motor = clamp_finite(i_fb_req_motor, i_min_motor, i_max_motor);
        let i_fb_clip_motor = i_fb_granted_motor - i_fb_req_motor;

        let ff_clear = input.ff_permitted.is_allowed()
            && input.mode == FloatOutBoyMode::Normal
            && input.darkride == FloatOutBoyDarkRideState::Upright
            && input.observer_valid
            && input.v_board_m_s.abs() > STANDSTILL_SPEED_MIN_M_S
            && input.k_a_m_s2_per_a.is_finite()
            && input.k_a_m_s2_per_a > 0.0;

        let mut i_load_ff_req = 0.0_f32;
        let mut i_hit_ff_req = 0.0_f32;
        if ff_clear {
            let g_sum = config.ff_load_gain + config.ff_hit_gain;
            let scale_cap = if g_sum >= 0.6 { 0.59 / g_sum } else { 1.0 };
            i_load_ff_req =
                (config.ff_load_gain * scale_cap * input.r_slow_m_s2) / input.k_a_m_s2_per_a;
            i_hit_ff_req = (config.ff_hit_gain * scale_cap * input.r_transient_m_s2.max(0.0))
                / input.k_a_m_s2_per_a;
        }

        let (ff_granted, h_motor, h_batt) = self.allocate_feedforward(
            config,
            input,
            ff_clear,
            i_fb_req_motor,
            i_fb_granted_motor,
            i_load_ff_req,
            i_hit_ff_req,
        );

        let target_motor = clamp_finite(i_fb_granted_motor + ff_granted, i_min_motor, i_max_motor);

        AllocatorOutput {
            i_min_motor_a: i_min_motor,
            i_max_motor_a: i_max_motor,
            i_fb_req_motor_a: i_fb_req_motor,
            i_fb_granted_motor_a: i_fb_granted_motor,
            i_fb_clip_motor_a: i_fb_clip_motor,
            i_load_ff_req_a: i_load_ff_req,
            i_hit_ff_req_a: i_hit_ff_req,
            i_ff_granted_a: ff_granted,
            target_motor_a: target_motor,
            h_duty,
            h_motor,
            h_batt,
            h_temp,
            h_regen,
        }
    }

    #[inline]
    #[expect(
        clippy::too_many_arguments,
        reason = "keeps 620 Hz allocator headroom calculation flat on the stack"
    )]
    fn allocate_feedforward(
        &mut self,
        config: &TrailConfigV1,
        input: &BoundedAllocatorInput,
        ff_clear: bool,
        i_fb_req_motor: f32,
        i_fb_granted_motor: f32,
        i_load_ff_req: f32,
        i_hit_ff_req: f32,
    ) -> (f32, f32, f32) {
        let i_min_motor = input.bounds.i_min_motor_a;
        let i_max_motor = input.bounds.i_max_motor_a;
        let ff_raw = i_load_ff_req + i_hit_ff_req;
        let h_motor = if ff_raw >= 0.0 {
            directional_headroom(i_fb_granted_motor, i_max_motor)
        } else {
            directional_headroom(-i_fb_granted_motor, -i_min_motor)
        };
        let power_flow = if ff_raw * input.v_board_m_s >= 0.0 {
            BatteryPowerFlow::Drive
        } else {
            BatteryPowerFlow::Regen
        };
        let h_batt = match power_flow {
            BatteryPowerFlow::Drive => input.bounds.h_batt_drive,
            BatteryPowerFlow::Regen => input.bounds.h_batt_regen,
        };
        let h_dir = input
            .bounds
            .h_duty
            .min(h_motor)
            .min(h_batt)
            .min(input.bounds.h_temp)
            .min(input.bounds.h_regen);
        let h_fade = smooth_alpha_window(h_dir, 0.0, 0.25);

        let gate_scale = if ff_clear {
            let derate = (1.0 - input.ff_derate.clamp(0.0, 1.0)).max(0.0);
            (input.s_v * input.confidence * h_fade * derate).clamp(0.0, 1.0)
        } else {
            0.0
        };

        // Never allow optional FF to cancel active stabilization feedback.
        let non_opposing =
            i_fb_req_motor == 0.0 || ff_raw == 0.0 || (i_fb_req_motor * ff_raw > 0.0);
        let (load_scaled, hit_scaled) = if ff_clear && non_opposing {
            (i_load_ff_req * gate_scale, i_hit_ff_req * gate_scale)
        } else {
            (0.0, 0.0)
        };

        // Shed hit FF before sustained load FF when remaining headroom is tight.
        let rem_pos = (i_max_motor - i_fb_granted_motor).max(0.0);
        let rem_neg = (i_min_motor - i_fb_granted_motor).min(0.0);
        let load_fit = clamp_finite(load_scaled, rem_neg, rem_pos);
        let rem_pos_after_load = (i_max_motor - (i_fb_granted_motor + load_fit)).max(0.0);
        let rem_neg_after_load = (i_min_motor - (i_fb_granted_motor + load_fit)).min(0.0);
        let hit_fit = clamp_finite(hit_scaled, rem_neg_after_load, rem_pos_after_load);
        let ff_fit = load_fit + hit_fit;

        let ff_granted = if !ff_clear {
            self.prev_ff_motor_a = 0.0;
            0.0
        } else if input.dt_s.is_finite() && input.dt_s > 0.0 {
            let max_step = (config.ff_slew_a_per_s * input.dt_s).max(0.0);
            let delta = ff_fit - self.prev_ff_motor_a;
            let slewed = if delta.abs() > max_step {
                self.prev_ff_motor_a + max_step.copysign(delta)
            } else {
                ff_fit
            };
            let clamped = clamp_finite(slewed, rem_neg, rem_pos);
            self.prev_ff_motor_a = clamped;
            clamped
        } else {
            self.prev_ff_motor_a = 0.0;
            0.0
        };

        (ff_granted, h_motor, h_batt)
    }
}

/// Apply final post-25 Hz EMA clamp strictly enforcing `[i_min_motor, i_max_motor]`.
#[must_use]
pub fn clamp_post_ema_motor_current(current_a: f32, bounds: &AllocatorOutput) -> f32 {
    clamp_finite(current_a, bounds.i_min_motor_a, bounds.i_max_motor_a)
}

#[inline]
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
    if !x.is_finite() || !low.is_finite() || !high.is_finite() || high <= low {
        return 1.0;
    }
    let t = ((x - low) / (high - low)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[inline]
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
    let i_batt = if hw.i_batt_unfiltered_a.is_finite() {
        hw.i_batt_unfiltered_a
    } else {
        0.0
    };
    match power_flow {
        BatteryPowerFlow::Drive => {
            let i_batt_max = hw.battery_drive_max_a.max(0.0);
            if i_batt_max <= 1.0e-3 {
                return 0.0;
            }
            ((i_batt_max - i_batt.max(0.0)) / i_batt_max).clamp(0.0, 1.0)
        }
        BatteryPowerFlow::Regen => {
            let i_batt_regen = hw.battery_regen_max_a.abs();
            if i_batt_regen <= 1.0e-3 {
                return 0.0;
            }
            ((i_batt_regen - (-i_batt).max(0.0)) / i_batt_regen).clamp(0.0, 1.0)
        }
    }
}

fn compute_signed_motor_bounds(
    config: &TrailConfigV1,
    hw: &HardwareHeadroomInput,
    v_board_m_s: f32,
    mode: FloatOutBoyMode,
) -> (f32, f32, f32, f32, f32) {
    let mode_cap = match mode {
        FloatOutBoyMode::HandTest => HANDTEST_CAP_A,
        FloatOutBoyMode::Flywheel => FLYWHEEL_CAP_A,
        FloatOutBoyMode::Normal => f32::INFINITY,
    };

    let t_fet = thermal_scale(
        hw.mosfet_temp_c,
        hw.mosfet_temp_start_c,
        hw.mosfet_temp_end_c,
    );
    let t_mot = thermal_scale(hw.motor_temp_c, hw.motor_temp_start_c, hw.motor_temp_end_c);
    let h_temp = t_fet.min(t_mot);

    let l_max = (hw.motor_current_max_a.abs() * h_temp).min(mode_cap);
    let l_min = (hw.motor_current_min_a.abs() * h_temp).min(mode_cap);

    let r_pack = if hw.r_pack_ohm.is_finite() && hw.r_pack_ohm > 0.01 {
        hw.r_pack_ohm
    } else {
        config.r_pack_default_ohm
    };
    let v_bus = if hw.v_bus_v.is_finite() && hw.v_bus_v > 1.0 {
        hw.v_bus_v
    } else {
        0.0
    };

    // High-voltage battery regen current limit in battery Amps (`>= 0`).
    let (i_batt_hv_regen, h_regen) = if hw.v_hv_start_v.is_finite() && hw.v_hv_start_v > 1.0 {
        let hv_ceil = hw.v_hv_start_v - config.hv_margin_v.max(0.0);
        let margin_v = hv_ceil - v_bus;
        let hv_amps = if margin_v <= 0.0 {
            0.0
        } else {
            (margin_v / r_pack).clamp(0.0, hw.battery_regen_max_a.abs())
        };
        let norm_h = if hw.battery_regen_max_a.abs() > 1.0e-3 {
            (hv_amps / hw.battery_regen_max_a.abs()).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (hv_amps, norm_h)
    } else {
        (hw.battery_regen_max_a.abs(), 1.0)
    };

    let i_batt_regen_allow = hw.battery_regen_max_a.abs().min(i_batt_hv_regen);
    let i_batt_drive_allow = hw.battery_drive_max_a.abs();

    let (i_motor_batt_drive, i_motor_batt_regen) = compute_batt_to_motor_caps(
        hw,
        mode,
        v_bus,
        l_max,
        l_min,
        i_batt_drive_allow,
        i_batt_regen_allow,
    );

    let drive_cap = l_max.min(i_motor_batt_drive);
    let regen_cap = l_min.min(i_motor_batt_regen);

    // Near standstill (|v| <= v_dir_min), both directions push off symmetrically up to l_max,
    // smoothly blending into asymmetric [drive, regen] as travel direction establishes.
    let fwd_blend = smooth_alpha_window(
        v_board_m_s.abs(),
        0.5 * STANDSTILL_SPEED_MIN_M_S,
        1.5 * STANDSTILL_SPEED_MIN_M_S,
    );
    let standstill_sym = l_max;

    let (i_min_motor, i_max_motor) = if v_board_m_s >= 0.0 {
        let neg_lim = standstill_sym + fwd_blend * (regen_cap - standstill_sym);
        let pos_lim = standstill_sym + fwd_blend * (drive_cap - standstill_sym);
        (-neg_lim, pos_lim)
    } else {
        let neg_lim = standstill_sym + fwd_blend * (drive_cap - standstill_sym);
        let pos_lim = standstill_sym + fwd_blend * (regen_cap - standstill_sym);
        (-neg_lim, pos_lim)
    };

    let h_duty = if hw.duty_max_with_margin > 1.0e-3 {
        ((hw.duty_max_with_margin - hw.motor_duty_abs.abs()) / hw.duty_max_with_margin)
            .clamp(0.0, 1.0)
    } else {
        0.0
    };

    (i_min_motor, i_max_motor, h_temp, h_regen, h_duty)
}

fn compute_batt_to_motor_caps(
    hw: &HardwareHeadroomInput,
    mode: FloatOutBoyMode,
    v_bus: f32,
    l_max: f32,
    l_min: f32,
    i_batt_drive_allow: f32,
    i_batt_regen_allow: f32,
) -> (f32, f32) {
    if mode != FloatOutBoyMode::Normal || v_bus <= 1.0 {
        return (l_max, l_min);
    }

    let r_s = hw.foc_motor_r_ohm.max(0.002);
    let a_quad = 1.5 * r_s;
    let p_copper_d = 1.5 * r_s * hw.foc_i_d_a * hw.foc_i_d_a;
    let b_mag = (1.5 * hw.omega_e_rad_s.abs() * hw.foc_flux_linkage_wb.max(0.0)).max(0.0);

    let p_drive_net = (v_bus * i_batt_drive_allow - p_copper_d).max(0.0);
    let disc_drive = b_mag * b_mag + 4.0 * a_quad * p_drive_net;
    let motor_drive = if p_drive_net <= 0.0 {
        0.0
    } else {
        let denom = b_mag + vescpkg_rs::sqrt(disc_drive);
        if denom > 1.0e-5 {
            (2.0 * p_drive_net / denom).min(l_max)
        } else {
            l_max
        }
    };

    let p_regen_allow = (v_bus * i_batt_regen_allow + p_copper_d).max(0.0);
    let disc_regen = b_mag * b_mag - 4.0 * a_quad * p_regen_allow;
    let motor_regen = if i_batt_regen_allow <= 1.0e-4 {
        // Zero battery regen allowed (HV / full pack): clamp regen motor cap to 0.
        0.0
    } else if disc_regen <= 0.0 {
        // Copper heating dominates so battery regen cap is unreachable in this branch.
        l_min
    } else {
        let denom = b_mag + vescpkg_rs::sqrt(disc_regen);
        if denom > 1.0e-5 {
            (2.0 * p_regen_allow / denom).min(l_min)
        } else {
            l_min
        }
    };

    (motor_drive, motor_regen)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn running_observer(v_m_s: f32, r_slow: f32, r_transient: f32) -> ObserverOutput {
        ObserverOutput {
            valid: true,
            v_board_m_s: v_m_s,
            r_raw_vesc_m_s: v_m_s,
            gyro_axle_rad_s: 0.0,
            a_meas_board_m_s2: 0.0,
            a_free_board_m_s2: r_slow + r_transient,
            a_load_m_s2: r_slow + r_transient,
            r_slow_m_s2: r_slow,
            r_transient_m_s2: r_transient,
            confidence: 1.0,
            s_v: 1.0,
            held_dir: if v_m_s >= 0.0 { 1.0 } else { -1.0 },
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
            motor_current_max_a: 10.0,
            motor_current_min_a: 10.0,
            ..HardwareHeadroomInput::default()
        };
        let out = alloc.step(
            &cfg,
            AllocatorInput {
                dt_s: 0.02,
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req_a: 8.0,
                observer: running_observer(4.0, 1.0, 1.0),
                k_a_m_s2_per_a: 0.1,
                ff_derate: 0.0,
                hw,
            },
        );
        assert_f32_eq!(out.i_fb_granted_motor_a, 8.0);
        assert_f32_eq!(out.i_fb_clip_motor_a, 0.0);
        assert_f32_eq!(out.i_ff_granted_a, 2.0);
        assert_f32_eq!(out.target_motor_a, 10.0);
    }

    #[test]
    fn f2_hv_collapse_drops_regen_bound_and_post_ema_clamps_immediately() {
        let mut alloc = TrailCurrentAllocator::new();
        let cfg = TrailConfigV1::DEFAULT;
        let hw = HardwareHeadroomInput {
            v_bus_v: 83.5,
            v_hv_start_v: 84.0,
            omega_e_rad_s: 400.0,
            motor_current_max_a: 60.0,
            motor_current_min_a: 60.0,
            ..HardwareHeadroomInput::default()
        };
        let out = alloc.step(
            &cfg,
            AllocatorInput {
                dt_s: 0.002,
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req_a: -30.0,
                observer: running_observer(5.0, -1.0, 0.0),
                k_a_m_s2_per_a: 0.1,
                ff_derate: 0.0,
                hw,
            },
        );
        assert_f32_eq!(out.h_regen, 0.0);
        assert_f32_eq!(out.i_min_motor_a, 0.0);
        let stale_ema_prev = -25.0_f32;
        assert_f32_eq!(clamp_post_ema_motor_current(stale_ema_prev, &out), 0.0);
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
                dt_s: 0.002,
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req_a: 5.0,
                observer: running_observer(4.0, 0.0, -3.5),
                k_a_m_s2_per_a: 0.1,
                ff_derate: 0.0,
                hw: HardwareHeadroomInput::default(),
            },
        );
        assert_f32_eq!(unload.i_hit_ff_req_a, 0.0);
        assert_f32_eq!(unload.i_ff_granted_a, 0.0);

        // Darkride keeps feedback sign flipped properly and forces I_ff == 0.
        let dark = alloc.step(
            &cfg,
            AllocatorInput {
                dt_s: 0.002,
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Active,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req_a: 12.0,
                observer: running_observer(4.0, 2.0, 1.0),
                k_a_m_s2_per_a: 0.1,
                ff_derate: 0.0,
                hw: HardwareHeadroomInput::default(),
            },
        );
        assert_f32_eq!(dark.i_fb_granted_motor_a, -12.0);
        assert_f32_eq!(dark.i_ff_granted_a, 0.0);

        // Standstill symmetric limits preserve full feedback pushback in both directions.
        let zero_speed = alloc.step(
            &cfg,
            AllocatorInput {
                dt_s: 0.002,
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req_a: -45.0,
                observer: running_observer(0.0, 0.0, 2.0),
                k_a_m_s2_per_a: 0.1,
                ff_derate: 0.0,
                hw: HardwareHeadroomInput {
                    motor_current_max_a: 60.0,
                    motor_current_min_a: 25.0,
                    ..HardwareHeadroomInput::default()
                },
            },
        );
        assert_f32_eq!(zero_speed.i_min_motor_a, -60.0);
        assert_f32_eq!(zero_speed.i_fb_granted_motor_a, -45.0);
        assert_f32_eq!(zero_speed.i_ff_granted_a, 0.0);
    }
}
