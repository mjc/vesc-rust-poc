//! Confined baseline adapter for the five Trail Feel presets (with independent
//! per-path ablations) alongside production `keel_core` adapters (`Ride` and `Rolling`).
//!
//! All Trail Feel preset tuning constants and path math stay confined here with no
//! Cargo dependency on `float-out-boy`.

use keel_core::{
    balance::{Bounds, Observation},
    lifecycle::{Decision, Frame, Pads, Protection, Rolling},
    ride::{BoardParams, RawBoardParams, Ride},
};
use vescpkg_rs_units::{
    Acceleration, Angle, AngularVelocity, Current, Ratio, Speed, SystemInstant, TickDuration,
    VescSeconds,
};

use super::plant::{DelayedObservation, KT_NM_PER_A, RADIUS_M, RecoveryController};

/// Base reference PID gains specified by the sustained-riding reference experiment.
const BASE_KP: f64 = 20.0;
const BASE_RATE: f64 = 0.6;
const BASE_KI: f64 = 0.005;
const INTEGRAL_LIMIT: f64 = 30.0;
const TORQUE_SCALE: f64 = 0.6075 / KT_NM_PER_A;

/// Five board-sport ride presets for the Trail Feel baseline adapter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum TrailPreset {
    Balanced,
    Snowboard,
    Skateboard,
    Longboard,
    Trail,
}

impl TrailPreset {
    pub(crate) const ALL: [Self; 5] = [
        Self::Balanced,
        Self::Snowboard,
        Self::Skateboard,
        Self::Longboard,
        Self::Trail,
    ];

    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::Balanced => "balanced",
            Self::Snowboard => "snowboard",
            Self::Skateboard => "skateboard",
            Self::Longboard => "longboard",
            Self::Trail => "trail",
        }
    }

    const fn tuning(self) -> PresetTuning {
        match self {
            Self::Balanced => BALANCED_TUNING,
            Self::Snowboard => SNOWBOARD_TUNING,
            Self::Skateboard => SKATEBOARD_TUNING,
            Self::Longboard => LONGBOARD_TUNING,
            Self::Trail => TRAIL_TUNING,
        }
    }
}

const BALANCED_TUNING: PresetTuning = PresetTuning {
    observer_tau_s: 0.12,
    load_gain_up: 0.8,
    load_gain_down: 0.8,
    load_bump_gain: 0.4,
    load_deadband: 0.35,
    theta_max_up: 3.0,
    theta_max_down: 2.0,
    rate_up: 12.0,
    rate_release: 15.0,
    reversal_boost: 1.0,
    speed_boost: 0.0,
    steep_ramp: 0.0,
    ff_load_gain: 0.0,
    ff_hit_gain: 0.25,
    theta_brake_max: 0.5,
    brake_i_deadband: 3.0,
    brake_i_ref: 30.0,
    turn_k_deg_per_g: 4.0,
    turn_c_max_g: 0.8,
    gain_delta_p: 0.25,
    gain_delta_r: 0.20,
    gain_delta_i: 0.20,
    gain_tau_s: 0.30,
};

const SNOWBOARD_TUNING: PresetTuning = PresetTuning {
    observer_tau_s: 0.12,
    load_gain_up: 1.5,
    load_gain_down: 0.7,
    load_bump_gain: 0.6,
    load_deadband: 0.30,
    theta_max_up: 5.5,
    theta_max_down: 3.0,
    rate_up: 16.0,
    rate_release: 8.0,
    reversal_boost: 1.5,
    speed_boost: 0.15,
    steep_ramp: 0.20,
    ff_load_gain: 0.05,
    ff_hit_gain: 0.20,
    theta_brake_max: 1.8,
    brake_i_deadband: 2.5,
    brake_i_ref: 25.0,
    turn_k_deg_per_g: 6.5,
    turn_c_max_g: 0.9,
    gain_delta_p: 0.12,
    gain_delta_r: 0.10,
    gain_delta_i: 0.10,
    gain_tau_s: 0.45,
};

const SKATEBOARD_TUNING: PresetTuning = PresetTuning {
    observer_tau_s: 0.08,
    load_gain_up: 1.1,
    load_gain_down: 0.4,
    load_bump_gain: 0.7,
    load_deadband: 0.20,
    theta_max_up: 4.0,
    theta_max_down: 2.0,
    rate_up: 24.0,
    rate_release: 28.0,
    reversal_boost: 1.8,
    speed_boost: 0.0,
    steep_ramp: 0.10,
    ff_load_gain: 0.0,
    ff_hit_gain: 0.35,
    theta_brake_max: 0.15,
    brake_i_deadband: 5.0,
    brake_i_ref: 35.0,
    turn_k_deg_per_g: 1.0,
    turn_c_max_g: 0.6,
    gain_delta_p: 0.30,
    gain_delta_r: 0.25,
    gain_delta_i: 0.20,
    gain_tau_s: 0.20,
};

const LONGBOARD_TUNING: PresetTuning = PresetTuning {
    observer_tau_s: 0.14,
    load_gain_up: 1.2,
    load_gain_down: 0.75,
    load_bump_gain: 0.35,
    load_deadband: 0.40,
    theta_max_up: 4.5,
    theta_max_down: 3.5,
    rate_up: 14.0,
    rate_release: 14.0,
    reversal_boost: 1.4,
    speed_boost: 0.35,
    steep_ramp: 0.15,
    ff_load_gain: 0.08,
    ff_hit_gain: 0.18,
    theta_brake_max: 0.8,
    brake_i_deadband: 3.5,
    brake_i_ref: 32.0,
    turn_k_deg_per_g: 5.0,
    turn_c_max_g: 0.9,
    gain_delta_p: 0.40,
    gain_delta_r: 0.35,
    gain_delta_i: 0.25,
    gain_tau_s: 0.25,
};

const TRAIL_TUNING: PresetTuning = PresetTuning {
    observer_tau_s: 0.08,
    load_gain_up: 1.8,
    load_gain_down: 0.5,
    load_bump_gain: 0.8,
    load_deadband: 0.30,
    theta_max_up: 7.0,
    theta_max_down: 3.5,
    rate_up: 26.0,
    rate_release: 14.0,
    reversal_boost: 2.0,
    speed_boost: 0.30,
    steep_ramp: 0.35,
    ff_load_gain: 0.18,
    ff_hit_gain: 0.32,
    theta_brake_max: 0.6,
    brake_i_deadband: 3.0,
    brake_i_ref: 30.0,
    turn_k_deg_per_g: 3.5,
    turn_c_max_g: 0.8,
    gain_delta_p: 0.35,
    gain_delta_r: 0.30,
    gain_delta_i: 0.25,
    gain_tau_s: 0.25,
};

#[derive(Clone, Copy, Debug)]
struct PresetTuning {
    observer_tau_s: f64,
    load_gain_up: f64,
    load_gain_down: f64,
    load_bump_gain: f64,
    load_deadband: f64,
    theta_max_up: f64,
    theta_max_down: f64,
    rate_up: f64,
    rate_release: f64,
    reversal_boost: f64,
    speed_boost: f64,
    steep_ramp: f64,
    ff_load_gain: f64,
    ff_hit_gain: f64,
    theta_brake_max: f64,
    brake_i_deadband: f64,
    brake_i_ref: f64,
    turn_k_deg_per_g: f64,
    turn_c_max_g: f64,
    gain_delta_p: f64,
    gain_delta_r: f64,
    gain_delta_i: f64,
    gain_tau_s: f64,
}

/// Optional-path ablation selector for matched-control comparisons.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Ablation {
    /// All optional paths active.
    Full,
    /// All optional current and setpoint paths removed (pure base PID).
    NoOptional,
    /// Remove only load-setpoint tilt (`theta_load`).
    NoSetpoint,
    /// Remove only load/hit feedforward current.
    NoFeedforward,
    /// Remove only gain scheduling.
    NoGainSchedule,
    /// Remove only braking tilt.
    NoBrakeTilt,
    /// Remove only carve turn tilt.
    NoTurnTilt,
}

impl Ablation {
    pub(crate) const ALL: [Self; 7] = [
        Self::Full,
        Self::NoOptional,
        Self::NoSetpoint,
        Self::NoFeedforward,
        Self::NoGainSchedule,
        Self::NoBrakeTilt,
        Self::NoTurnTilt,
    ];

    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::Full => "full",
            Self::NoOptional => "no_optional",
            Self::NoSetpoint => "no_setpoint",
            Self::NoFeedforward => "no_feedforward",
            Self::NoGainSchedule => "no_gain_schedule",
            Self::NoBrakeTilt => "no_brake_tilt",
            Self::NoTurnTilt => "no_turn_tilt",
        }
    }
}

/// Isolated per-run Trail Feel baseline controller with separate PID, observer,
/// load setpoint, brake, turn, and gain-schedule filters.
#[derive(Clone, Debug)]
pub(crate) struct TrailBaselineAdapter {
    tuning: PresetTuning,
    ablation: Ablation,
    mass_kg: f64,
    // Independent PID state
    integral: f64,
    // Independent observer state
    prev_speed: Option<f64>,
    filt_speed_accel: f64,
    r_slow: f64,
    r_fast: f64,
    held_dir: f64,
    // Independent setpoint, brake, turn, and gain filters
    theta_load: f64,
    theta_brake: f64,
    theta_turn: f64,
    sched_weight: f64,
    ff_current: f64,
}

impl TrailBaselineAdapter {
    pub(crate) const fn new(preset: TrailPreset, ablation: Ablation, mass_kg: f64) -> Self {
        Self {
            tuning: preset.tuning(),
            ablation,
            mass_kg,
            integral: 0.0,
            prev_speed: None,
            filt_speed_accel: 0.0,
            r_slow: 0.0,
            r_fast: 0.0,
            held_dir: 1.0,
            theta_load: 0.0,
            theta_brake: 0.0,
            theta_turn: 0.0,
            sched_weight: 0.0,
            ff_current: 0.0,
        }
    }

    fn update_observer(&mut self, obs: DelayedObservation) -> (f64, f64, f64) {
        let dt = obs.dt_s;
        if obs.wheel_speed_mps.abs() > 0.3 {
            self.held_dir = obs.wheel_speed_mps.signum();
        }
        let raw_dv = match self.prev_speed {
            Some(prev) if dt > 0.0 => (obs.wheel_speed_mps - prev) / dt,
            _ => 0.0,
        };
        self.prev_speed = Some(obs.wheel_speed_mps);
        let a_alpha = dt / (0.02 + dt);
        self.filt_speed_accel += a_alpha * (raw_dv - self.filt_speed_accel);

        let drive_accel = (KT_NM_PER_A / (self.mass_kg * RADIUS_M)) * obs.measured_iq_a;
        let resistance = (drive_accel - self.filt_speed_accel) * self.held_dir;
        let slow_alpha = dt / (self.tuning.observer_tau_s + dt);
        let fast_alpha = dt / (0.025 + dt);
        self.r_slow += slow_alpha * (resistance - self.r_slow);
        self.r_fast += fast_alpha * (resistance - self.r_fast);
        let r_transient = self.r_fast - self.r_slow;
        let speed_scale = ((obs.wheel_speed_mps.abs() - 0.8) / 1.5).clamp(0.0, 1.0);
        (self.r_slow, r_transient, speed_scale)
    }

    fn step_setpoint(&mut self, dt: f64, r_slow: f64, r_transient: f64, speed_abs: f64) -> f64 {
        let t = self.tuning;
        let eff_slow = if r_slow.abs() <= t.load_deadband {
            0.0
        } else {
            r_slow - t.load_deadband.copysign(r_slow)
        };
        let speed_factor = 1.0 + t.speed_boost * (speed_abs / 7.0).clamp(0.0, 1.5);
        let steep_factor = 1.0 + t.steep_ramp * (eff_slow.abs() / 1.5).clamp(0.0, 2.0);
        let base_deg = if eff_slow >= 0.0 {
            eff_slow * t.load_gain_up * speed_factor * steep_factor
        } else {
            eff_slow * t.load_gain_down
        };
        let bump_deg = r_transient * t.load_bump_gain;
        let target = (base_deg + bump_deg).clamp(-t.theta_max_down, t.theta_max_up);
        let releasing = target.abs() < self.theta_load.abs() || target * self.theta_load < 0.0;
        let rate = if releasing {
            t.rate_release
                * if target * self.theta_load < 0.0 {
                    t.reversal_boost
                } else {
                    1.0
                }
        } else {
            t.rate_up
        };
        let max_step = rate * dt;
        self.theta_load += (target - self.theta_load).clamp(-max_step, max_step);
        self.theta_load
    }

    fn step_brake_tilt(&mut self, obs: DelayedObservation) -> f64 {
        let t = self.tuning;
        let brake_a = (-obs.measured_iq_a * self.held_dir - t.brake_i_deadband).max(0.0);
        let target = -(brake_a / t.brake_i_ref).clamp(0.0, 1.0) * t.theta_brake_max;
        let alpha = obs.dt_s / (0.08 + obs.dt_s);
        self.theta_brake += alpha * (target - self.theta_brake);
        self.theta_brake
    }

    fn step_turn_tilt(&mut self, obs: DelayedObservation) -> f64 {
        let t = self.tuning;
        let target = obs.lateral_g.abs().min(t.turn_c_max_g) * t.turn_k_deg_per_g;
        let alpha = obs.dt_s / (0.10 + obs.dt_s);
        self.theta_turn += alpha * (target - self.theta_turn);
        self.theta_turn
    }
}

impl RecoveryController for TrailBaselineAdapter {
    fn step(&mut self, obs: DelayedObservation) -> f64 {
        let (r_slow, r_transient, speed_scale) = self.update_observer(obs);

        let enable_optional = !matches!(self.ablation, Ablation::NoOptional);
        let enable_setpoint = enable_optional && !matches!(self.ablation, Ablation::NoSetpoint);
        let enable_ff = enable_optional && !matches!(self.ablation, Ablation::NoFeedforward);
        let enable_gains = enable_optional && !matches!(self.ablation, Ablation::NoGainSchedule);
        let enable_brake = enable_optional && !matches!(self.ablation, Ablation::NoBrakeTilt);
        let enable_turn = enable_optional && !matches!(self.ablation, Ablation::NoTurnTilt);

        let theta_load = if enable_setpoint {
            self.step_setpoint(obs.dt_s, r_slow, r_transient, obs.wheel_speed_mps.abs())
                * speed_scale
        } else {
            self.theta_load = 0.0;
            0.0
        };
        let theta_brake = if enable_brake {
            self.step_brake_tilt(obs) * speed_scale
        } else {
            self.theta_brake = 0.0;
            0.0
        };
        let theta_turn = if enable_turn {
            self.step_turn_tilt(obs) * speed_scale
        } else {
            self.theta_turn = 0.0;
            0.0
        };

        // Plant convention: theta'' = g*theta + a - a_demand - b*theta' (positive pitch is nose-up).
        // Optional load/brake/turn tilt raises the nose in the travel direction (+held_dir).
        let target_pitch_deg = self.held_dir * (theta_load + theta_brake + theta_turn);

        // Gain scheduling smoothly scales P/rate/I under heavy rolling load.
        let load_ratio = ((r_slow.abs() - self.tuning.load_deadband) / 1.5).clamp(0.0, 1.0);
        let sched_alpha = obs.dt_s / (self.tuning.gain_tau_s + obs.dt_s);
        self.sched_weight += sched_alpha * (load_ratio * speed_scale - self.sched_weight);
        let (kp, rate_gain, ki) = if enable_gains {
            (
                BASE_KP * (1.0 + self.tuning.gain_delta_p * self.sched_weight),
                BASE_RATE * (1.0 + self.tuning.gain_delta_r * self.sched_weight),
                BASE_KI * (1.0 + self.tuning.gain_delta_i * self.sched_weight),
            )
        } else {
            (BASE_KP, BASE_RATE, BASE_KI)
        };

        // Feedforward current from observer load and transient hit.
        let ff_target = if enable_ff && !obs.stalled {
            let amps_per_mps2 = self.mass_kg * RADIUS_M / KT_NM_PER_A;
            let raw = self.held_dir
                * amps_per_mps2
                * (self.tuning.ff_load_gain * r_slow + self.tuning.ff_hit_gain * r_transient)
                * speed_scale;
            raw.clamp(-25.0, 25.0)
        } else {
            0.0
        };
        let max_ff_step = 250.0 * obs.dt_s;
        self.ff_current += (ff_target - self.ff_current).clamp(-max_ff_step, max_ff_step);

        // Reference PID (P = 20, rate = 0.6, I = 0.005) on delayed nose-up pitch & gyro:
        // nose-up error (pitch > target) demands negative (braking) current to pull the nose back down.
        let pitch_err_deg = target_pitch_deg - obs.pitch_rad.to_degrees();
        let rate_deg_s = -obs.rate_rad_s.to_degrees();
        let next_integral =
            (self.integral + pitch_err_deg * ki).clamp(-INTEGRAL_LIMIT, INTEGRAL_LIMIT);
        let feedback_a =
            (kp * pitch_err_deg + rate_gain * rate_deg_s + next_integral) * TORQUE_SCALE;
        let command_a = (feedback_a + self.ff_current).clamp(obs.i_min_a, obs.i_max_a);

        // Anti-windup: freeze integral when saturated in the error direction.
        let saturated_same_sign = (command_a >= obs.i_max_a - 1e-4 && pitch_err_deg > 0.0)
            || (command_a <= obs.i_min_a + 1e-4 && pitch_err_deg < 0.0);
        if !saturated_same_sign {
            self.integral = next_integral;
        }
        command_a
    }
}

/// Production `keel_core::ride::Ride` adapter (bare or transient-supported).
pub(crate) struct KeelRideAdapter {
    ride: Ride,
}

impl KeelRideAdapter {
    pub(crate) fn new(mass_kg: f64, transient_support: bool) -> Self {
        #[expect(
            clippy::cast_possible_truncation,
            reason = "BoardParams uses f32 firmware precision"
        )]
        let params = BoardParams::parse(RawBoardParams {
            mass_kg: mass_kg as f32,
            ..BoardParams::pint().to_raw()
        })
        .unwrap_or_else(|_| BoardParams::pint());
        let ride = if transient_support {
            Ride::with_params(params).with_transient_support()
        } else {
            Ride::with_params(params)
        };
        Self { ride }
    }
}

impl RecoveryController for KeelRideAdapter {
    fn step(&mut self, obs: DelayedObservation) -> f64 {
        // Plant uses nose-up positive pitch (theta'' = g*theta + a - a_demand - b*theta');
        // Keel Ride uses nose-down positive pitch with forward-positive speed and current.
        #[expect(
            clippy::cast_possible_truncation,
            reason = "keel_core::ride::Ride operates in f32 firmware precision"
        )]
        let sample = Observation {
            pitch: Angle::from_radians(-obs.pitch_rad as f32),
            rate: AngularVelocity::from_radians_per_second(-obs.rate_rad_s as f32),
            speed: Speed::from_meters_per_second(obs.wheel_speed_mps as f32),
            iq: Current::from_amps(obs.measured_iq_a as f32),
            dt: VescSeconds::from_seconds(obs.dt_s as f32),
        };
        #[expect(
            clippy::cast_possible_truncation,
            reason = "Bounds operates in f32 firmware precision"
        )]
        let Ok(bounds) = Bounds::parse(obs.i_min_a as f32, obs.i_max_a as f32) else {
            return 0.0;
        };
        self.ride
            .update(sample, Acceleration::ZERO, bounds)
            .map_or(0.0, |c| f64::from(c.as_amps()))
    }
}

/// Production `keel_core::lifecycle::Rolling` adapter verifying fixture-to-runtime wiring.
pub(crate) struct KeelRollingAdapter {
    rolling: Rolling,
    now: SystemInstant,
    engaged: bool,
}

impl KeelRollingAdapter {
    pub(crate) fn new(mass_kg: f64) -> Self {
        #[expect(
            clippy::cast_possible_truncation,
            reason = "BoardParams uses f32 firmware precision"
        )]
        let params = BoardParams::parse(RawBoardParams {
            mass_kg: mass_kg as f32,
            ..BoardParams::pint().to_raw()
        })
        .unwrap_or_else(|_| BoardParams::pint());
        Self {
            rolling: Rolling::with_params(params),
            now: SystemInstant::from_ticks(1_000),
            engaged: false,
        }
    }

    fn ensure_engaged(&mut self, obs: DelayedObservation, bounds: Bounds) {
        if self.engaged {
            return;
        }
        // Complete standard standstill release -> settle mount sequence before scoring.
        let standstill = Observation {
            pitch: Angle::ZERO,
            rate: AngularVelocity::ZERO,
            speed: Speed::ZERO,
            iq: Current::ZERO,
            dt: VescSeconds::from_seconds(0.002),
        };
        for tick in 0_u32..160 {
            self.now = self.now.wrapping_add(TickDuration::from_ticks(20));
            let frame = Frame {
                acquired: self.now,
                sample: standstill,
                vertical: Acceleration::ZERO,
                roll: Angle::ZERO,
                pads: if tick < 55 {
                    Pads::Released
                } else {
                    Pads::Both
                },
                protection: Protection::Available(bounds),
            };
            if matches!(
                self.rolling.tick(frame, self.now, Ratio::FULL),
                Decision::Request(_)
            ) {
                self.engaged = true;
                break;
            }
        }
        // Ramp smoothly (< 12 m/s^2 slip threshold) to initial rolling speed so the
        // engaged Rolling runtime starts at the same operating speed as Ride.
        #[expect(
            clippy::cast_possible_truncation,
            reason = "Observation uses f32 firmware precision"
        )]
        let target_speed = obs.wheel_speed_mps as f32;
        #[expect(
            clippy::cast_possible_truncation,
            reason = "Observation uses f32 firmware precision"
        )]
        let target_iq = obs.measured_iq_a as f32;
        let ramp_ticks = 500_u16;
        for step in 1_u16..=ramp_ticks {
            self.now = self.now.wrapping_add(TickDuration::from_ticks(20));
            let frac = f32::from(step) / f32::from(ramp_ticks);
            let frame = Frame {
                acquired: self.now,
                sample: Observation {
                    pitch: Angle::ZERO,
                    rate: AngularVelocity::ZERO,
                    speed: Speed::from_meters_per_second(target_speed * frac),
                    iq: Current::from_amps(target_iq * frac),
                    dt: VescSeconds::from_seconds(0.002),
                },
                vertical: Acceleration::ZERO,
                roll: Angle::ZERO,
                pads: Pads::Both,
                protection: Protection::Available(bounds),
            };
            let _ = self.rolling.tick(frame, self.now, Ratio::FULL);
        }
        for _ in 0..250 {
            self.now = self.now.wrapping_add(TickDuration::from_ticks(20));
            let frame = Frame {
                acquired: self.now,
                sample: Observation {
                    pitch: Angle::ZERO,
                    rate: AngularVelocity::ZERO,
                    speed: Speed::from_meters_per_second(target_speed),
                    iq: Current::from_amps(target_iq),
                    dt: VescSeconds::from_seconds(0.002),
                },
                vertical: Acceleration::ZERO,
                roll: Angle::ZERO,
                pads: Pads::Both,
                protection: Protection::Available(bounds),
            };
            let _ = self.rolling.tick(frame, self.now, Ratio::FULL);
        }
    }
}

impl RecoveryController for KeelRollingAdapter {
    fn step(&mut self, obs: DelayedObservation) -> f64 {
        #[expect(
            clippy::cast_possible_truncation,
            reason = "Bounds uses f32 firmware precision"
        )]
        let Ok(bounds) = Bounds::parse(obs.i_min_a as f32, obs.i_max_a as f32) else {
            return 0.0;
        };
        self.ensure_engaged(obs, bounds);
        #[expect(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "dt_s is bounded positive around 2 ms -> 20 ticks at 10 kHz"
        )]
        let dt_ticks = (obs.dt_s * 10_000.0).round().max(1.0) as u32;
        self.now = self.now.wrapping_add(TickDuration::from_ticks(dt_ticks));
        #[expect(
            clippy::cast_possible_truncation,
            reason = "Observation uses f32 firmware precision"
        )]
        let frame = Frame {
            acquired: self.now,
            sample: Observation {
                pitch: Angle::from_radians(-obs.pitch_rad as f32),
                rate: AngularVelocity::from_radians_per_second(-obs.rate_rad_s as f32),
                speed: Speed::from_meters_per_second(obs.wheel_speed_mps as f32),
                iq: Current::from_amps(obs.measured_iq_a as f32),
                dt: VescSeconds::from_seconds(obs.dt_s as f32),
            },
            vertical: Acceleration::ZERO,
            roll: Angle::ZERO,
            pads: Pads::Both,
            protection: Protection::Available(bounds),
        };
        match self.rolling.tick(frame, self.now, Ratio::FULL) {
            Decision::Request(current) => f64::from(current.as_amps()),
            _ => 0.0,
        }
    }
}
