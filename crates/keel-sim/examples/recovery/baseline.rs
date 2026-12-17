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

use super::{
    clock::{AdmissionDisposition, CancellationCause, ControlDecision, ControllerTelemetry},
    plant::{DelayedObservation, Direction, KT_NM_PER_A, RADIUS_M, RecoveryController},
};

/// Base reference PID gains specified by the sustained-riding reference experiment.
const BASE_KP: f64 = 20.0;
const BASE_RATE: f64 = 0.6;
const BASE_KI: f64 = 0.005;
const INTEGRAL_LIMIT: f64 = 30.0;
const TORQUE_SCALE: f64 = 0.6075 / KT_NM_PER_A;
/// Launch-overshoot guard threshold in travel-frame measured acceleration (`m/s^2`).
pub(crate) const LAUNCH_OVERSHOOT_ACCEL_THRESHOLD_MPS2: f64 = 0.15;
/// Feedback filter cutoff (`25 Hz`) for pre/post-filter telemetry.
const FEEDBACK_EMA_CUTOFF_HZ: f64 = 25.0;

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
    /// Remove only negative (downhill) load angle while keeping climb angle.
    NoDownhillAngle,
    /// Remove only the `0.15 m/s^2` launch-overshoot suppression guard.
    NoLaunchGuard,
    /// Replace the binary launch guard with a continuous bound on negative load:
    /// `min(|r_inst|, |r_slow|, |pred_flat_decel|)` when all three are assisting/braking.
    ContinuousDownhill,
    /// Keep braking tilt active during braking intent, but immediately discard any
    /// stale braking angle once braking ends or feedback crosses into drive.
    DiscardStaleBrake,
    /// Remove only transient bump lead (`r_transient * load_bump_gain`) from load angle.
    NoBumpLead,
    /// Remove only steady load feedforward (`ff_load_gain * r_slow`).
    NoSteadyFf,
    /// Remove only transient hit feedforward (`ff_hit_gain * r_transient`).
    NoHitFf,
    /// Keep only sustained load angle (`base_deg` from `r_slow`), disabling bump lead and FF.
    SustainedAngleOnly,
    /// Single non-overlapping sustained + transient decomposition (`base_deg` from `r_slow`
    /// plus `ff_hit` from `r_transient`, removing overlapping `bump_deg` and `ff_load`).
    CleanSustainedTransient,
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

    pub(crate) const DOWNHILL: [Self; 6] = [
        Self::Full,
        Self::NoBrakeTilt,
        Self::NoDownhillAngle,
        Self::NoLaunchGuard,
        Self::ContinuousDownhill,
        Self::NoOptional,
    ];

    pub(crate) const LOAD_PATHS: [Self; 7] = [
        Self::Full,
        Self::NoOptional,
        Self::NoBumpLead,
        Self::NoSteadyFf,
        Self::NoHitFf,
        Self::SustainedAngleOnly,
        Self::CleanSustainedTransient,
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
            Self::NoDownhillAngle => "no_downhill_angle",
            Self::NoLaunchGuard => "no_launch_guard",
            Self::ContinuousDownhill => "continuous_downhill",
            Self::DiscardStaleBrake => "discard_stale_brake",
            Self::NoBumpLead => "no_bump_lead",
            Self::NoSteadyFf => "no_steady_ff",
            Self::NoHitFf => "no_hit_ff",
            Self::SustainedAngleOnly => "sustained_angle_only",
            Self::CleanSustainedTransient => "clean_sustained_transient",
        }
    }

    pub(crate) const fn uses_continuous_downhill_bound(self) -> bool {
        match self {
            Self::ContinuousDownhill => true,
            Self::Full
            | Self::NoOptional
            | Self::NoSetpoint
            | Self::NoFeedforward
            | Self::NoGainSchedule
            | Self::NoBrakeTilt
            | Self::NoTurnTilt
            | Self::NoDownhillAngle
            | Self::NoLaunchGuard
            | Self::DiscardStaleBrake
            | Self::NoBumpLead
            | Self::NoSteadyFf
            | Self::NoHitFf
            | Self::SustainedAngleOnly
            | Self::CleanSustainedTransient => false,
        }
    }

    pub(crate) const fn has_launch_guard(self) -> bool {
        match self {
            Self::NoLaunchGuard | Self::ContinuousDownhill => false,
            Self::Full
            | Self::NoOptional
            | Self::NoSetpoint
            | Self::NoFeedforward
            | Self::NoGainSchedule
            | Self::NoBrakeTilt
            | Self::NoTurnTilt
            | Self::NoDownhillAngle
            | Self::DiscardStaleBrake
            | Self::NoBumpLead
            | Self::NoSteadyFf
            | Self::NoHitFf
            | Self::SustainedAngleOnly
            | Self::CleanSustainedTransient => true,
        }
    }

    pub(crate) const fn allows_downhill_angle(self) -> bool {
        match self {
            Self::NoDownhillAngle => false,
            Self::Full
            | Self::NoOptional
            | Self::NoSetpoint
            | Self::NoFeedforward
            | Self::NoGainSchedule
            | Self::NoBrakeTilt
            | Self::NoTurnTilt
            | Self::NoLaunchGuard
            | Self::ContinuousDownhill
            | Self::DiscardStaleBrake
            | Self::NoBumpLead
            | Self::NoSteadyFf
            | Self::NoHitFf
            | Self::SustainedAngleOnly
            | Self::CleanSustainedTransient => true,
        }
    }

    pub(crate) const fn allows_bump_lead(self, r_transient: f64) -> bool {
        match self {
            Self::NoBumpLead | Self::SustainedAngleOnly | Self::CleanSustainedTransient => false,
            Self::ContinuousDownhill => r_transient >= 0.0,
            Self::Full
            | Self::NoOptional
            | Self::NoSetpoint
            | Self::NoFeedforward
            | Self::NoGainSchedule
            | Self::NoBrakeTilt
            | Self::NoTurnTilt
            | Self::NoDownhillAngle
            | Self::NoLaunchGuard
            | Self::DiscardStaleBrake
            | Self::NoSteadyFf
            | Self::NoHitFf => true,
        }
    }

    pub(crate) const fn discards_stale_brake(self) -> bool {
        match self {
            Self::DiscardStaleBrake => true,
            Self::Full
            | Self::NoOptional
            | Self::NoSetpoint
            | Self::NoFeedforward
            | Self::NoGainSchedule
            | Self::NoBrakeTilt
            | Self::NoTurnTilt
            | Self::NoDownhillAngle
            | Self::NoLaunchGuard
            | Self::ContinuousDownhill
            | Self::NoBumpLead
            | Self::NoSteadyFf
            | Self::NoHitFf
            | Self::SustainedAngleOnly
            | Self::CleanSustainedTransient => false,
        }
    }

    pub(crate) const fn has_optional(self) -> bool {
        match self {
            Self::NoOptional => false,
            Self::Full
            | Self::NoSetpoint
            | Self::NoFeedforward
            | Self::NoGainSchedule
            | Self::NoBrakeTilt
            | Self::NoTurnTilt
            | Self::NoDownhillAngle
            | Self::NoLaunchGuard
            | Self::ContinuousDownhill
            | Self::DiscardStaleBrake
            | Self::NoBumpLead
            | Self::NoSteadyFf
            | Self::NoHitFf
            | Self::SustainedAngleOnly
            | Self::CleanSustainedTransient => true,
        }
    }

    pub(crate) const fn has_setpoint(self) -> bool {
        match self {
            Self::NoOptional | Self::NoSetpoint => false,
            Self::Full
            | Self::NoFeedforward
            | Self::NoGainSchedule
            | Self::NoBrakeTilt
            | Self::NoTurnTilt
            | Self::NoDownhillAngle
            | Self::NoLaunchGuard
            | Self::ContinuousDownhill
            | Self::DiscardStaleBrake
            | Self::NoBumpLead
            | Self::NoSteadyFf
            | Self::NoHitFf
            | Self::SustainedAngleOnly
            | Self::CleanSustainedTransient => true,
        }
    }

    pub(crate) const fn has_brake_tilt(self) -> bool {
        match self {
            Self::NoOptional | Self::NoBrakeTilt => false,
            Self::Full
            | Self::NoSetpoint
            | Self::NoFeedforward
            | Self::NoGainSchedule
            | Self::NoTurnTilt
            | Self::NoDownhillAngle
            | Self::NoLaunchGuard
            | Self::ContinuousDownhill
            | Self::DiscardStaleBrake
            | Self::NoBumpLead
            | Self::NoSteadyFf
            | Self::NoHitFf
            | Self::SustainedAngleOnly
            | Self::CleanSustainedTransient => true,
        }
    }

    pub(crate) const fn has_turn_tilt(self) -> bool {
        match self {
            Self::NoOptional | Self::NoTurnTilt => false,
            Self::Full
            | Self::NoSetpoint
            | Self::NoFeedforward
            | Self::NoGainSchedule
            | Self::NoBrakeTilt
            | Self::NoDownhillAngle
            | Self::NoLaunchGuard
            | Self::ContinuousDownhill
            | Self::DiscardStaleBrake
            | Self::NoBumpLead
            | Self::NoSteadyFf
            | Self::NoHitFf
            | Self::SustainedAngleOnly
            | Self::CleanSustainedTransient => true,
        }
    }

    pub(crate) const fn has_feedforward(self) -> bool {
        match self {
            Self::NoOptional | Self::NoFeedforward | Self::SustainedAngleOnly => false,
            Self::Full
            | Self::NoSetpoint
            | Self::NoGainSchedule
            | Self::NoBrakeTilt
            | Self::NoTurnTilt
            | Self::NoDownhillAngle
            | Self::NoLaunchGuard
            | Self::ContinuousDownhill
            | Self::DiscardStaleBrake
            | Self::NoBumpLead
            | Self::NoSteadyFf
            | Self::NoHitFf
            | Self::CleanSustainedTransient => true,
        }
    }

    pub(crate) const fn has_gain_schedule(self) -> bool {
        match self {
            Self::NoOptional | Self::NoGainSchedule => false,
            Self::Full
            | Self::NoSetpoint
            | Self::NoFeedforward
            | Self::NoBrakeTilt
            | Self::NoTurnTilt
            | Self::NoDownhillAngle
            | Self::NoLaunchGuard
            | Self::ContinuousDownhill
            | Self::DiscardStaleBrake
            | Self::NoBumpLead
            | Self::NoSteadyFf
            | Self::NoHitFf
            | Self::SustainedAngleOnly
            | Self::CleanSustainedTransient => true,
        }
    }

    pub(crate) const fn has_steady_ff(self) -> bool {
        match self {
            Self::NoOptional
            | Self::NoFeedforward
            | Self::SustainedAngleOnly
            | Self::NoSteadyFf
            | Self::CleanSustainedTransient => false,
            Self::Full
            | Self::NoSetpoint
            | Self::NoGainSchedule
            | Self::NoBrakeTilt
            | Self::NoTurnTilt
            | Self::NoDownhillAngle
            | Self::NoLaunchGuard
            | Self::ContinuousDownhill
            | Self::DiscardStaleBrake
            | Self::NoBumpLead
            | Self::NoHitFf => true,
        }
    }

    pub(crate) const fn has_hit_ff(self) -> bool {
        match self {
            Self::NoOptional | Self::NoFeedforward | Self::SustainedAngleOnly | Self::NoHitFf => {
                false
            }
            Self::Full
            | Self::NoSetpoint
            | Self::NoGainSchedule
            | Self::NoBrakeTilt
            | Self::NoTurnTilt
            | Self::NoDownhillAngle
            | Self::NoLaunchGuard
            | Self::ContinuousDownhill
            | Self::DiscardStaleBrake
            | Self::NoBumpLead
            | Self::NoSteadyFf
            | Self::CleanSustainedTransient => true,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct ObserverSample {
    r_inst: f64,
    r_slow: f64,
    r_transient: f64,
    pred_flat_accel: f64,
    speed_scale: f64,
    travel_meas_accel: f64,
}

/// Isolated per-run Trail Feel baseline controller with separate PID, observer,
/// load setpoint, brake, turn, feedback filter, and gain-schedule state.
#[derive(Clone, Debug)]
pub(crate) struct TrailBaselineAdapter {
    tuning: PresetTuning,
    ablation: Ablation,
    mass_kg: f64,
    // Independent PID & feedback filter state
    integral: f64,
    feedback_filtered_a: f64,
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
            feedback_filtered_a: 0.0,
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

    pub(crate) const fn last_r_transient(&self) -> f64 {
        self.r_fast - self.r_slow
    }

    /// Evaluate the settled downhill load target angle (signed in world nose-up frame)
    /// at fixed travel-frame load `travel_load_mps2` and travel-frame measured acceleration
    /// `travel_meas_accel_mps2`, isolating the `0.15 m/s^2` launch-guard discontinuity.
    pub(crate) fn static_downhill_target_deg(
        preset: TrailPreset,
        ablation: Ablation,
        direction: Direction,
        travel_load_mps2: f64,
        travel_meas_accel_mps2: f64,
    ) -> (f64, bool) {
        let t = preset.tuning();
        let obs_sample = ObserverSample {
            r_inst: travel_load_mps2,
            r_slow: travel_load_mps2,
            r_transient: 0.0,
            pred_flat_accel: travel_load_mps2 + travel_meas_accel_mps2,
            speed_scale: 1.0,
            travel_meas_accel: travel_meas_accel_mps2,
        };
        let (target, launch_guard) = Self::raw_load_target_deg(t, ablation, obs_sample, 7.0);
        (direction.sign() * target, launch_guard)
    }

    /// Replay a synthetic constant `(pred_flat_accel, meas_accel)` travel-frame sequence
    /// through the observer + load-setpoint path for `duration_ticks` at 500 Hz.
    ///
    /// Returns `(onset_ms, peak_abs_deg, final_signed_deg)` where `onset_ms` is the first
    /// tick where `|theta_load| >= 0.005 deg`.
    pub(crate) fn replay_synthetic_downhill_step(
        preset: TrailPreset,
        ablation: Ablation,
        direction: Direction,
        pred_flat_accel_mps2: f64,
        meas_accel_mps2: f64,
        duration_ticks: u32,
    ) -> (Option<f64>, f64, f64) {
        let mut ctrl = Self::new(preset, ablation, 85.0);
        ctrl.held_dir = direction.sign();
        let dt = 0.002;
        let r_inst = pred_flat_accel_mps2 - meas_accel_mps2;
        let slow_alpha = dt / (ctrl.tuning.observer_tau_s + dt);
        let fast_alpha = dt / (0.025 + dt);
        let mut onset_ms = None;
        let mut peak_abs_deg = 0.0_f64;
        for tick in 0..duration_ticks {
            ctrl.r_slow += slow_alpha * (r_inst - ctrl.r_slow);
            ctrl.r_fast += fast_alpha * (r_inst - ctrl.r_fast);
            let obs_sample = ObserverSample {
                r_inst,
                r_slow: ctrl.r_slow,
                r_transient: ctrl.r_fast - ctrl.r_slow,
                pred_flat_accel: pred_flat_accel_mps2,
                speed_scale: 1.0,
                travel_meas_accel: meas_accel_mps2,
            };
            let (_, slewed, _) = ctrl.step_setpoint(dt, obs_sample, 7.0, false);
            let signed = direction.sign() * slewed;
            peak_abs_deg = peak_abs_deg.max(signed.abs());
            if onset_ms.is_none() && signed.abs() >= 0.005 {
                onset_ms = Some(f64::from(tick.saturating_add(1)) * dt * 1000.0);
            }
        }
        (onset_ms, peak_abs_deg, direction.sign() * ctrl.theta_load)
    }

    /// Evaluate an isolated open-loop braking probe (`pitch_deg`, `speed_mps`, `measured_iq_a`,
    /// zero integral) to compare requested braking current vs admitted optional current.
    pub(crate) fn isolated_brake_probe(
        preset: TrailPreset,
        pitch_deg: f64,
        speed_mps: f64,
        measured_iq_a: f64,
    ) -> (f64, f64, f64, AdmissionDisposition) {
        let mut ctrl = Self::new(preset, Ablation::Full, 85.0);
        if speed_mps.abs() > 0.3 {
            ctrl.held_dir = speed_mps.signum();
        }
        let speed_scale = ((speed_mps.abs() - 0.8) / 1.5).clamp(0.0, 1.0);
        // Settle the braking tilt filter at constant braking current before sampling admission.
        let obs = DelayedObservation {
            dt_s: 0.002,
            pitch_rad: pitch_deg.to_radians(),
            rate_rad_s: 0.0,
            wheel_speed_mps: speed_mps,
            measured_iq_a,
            lateral_g: 0.0,
            i_min_a: -60.0,
            i_max_a: 60.0,
            stalled: false,
            protection_active: false,
            sample_valid: true,
            imu_age_ms: 0.0,
            encoder_age_ms: 0.0,
            current_age_ms: 0.0,
        };
        for _ in 0..400 {
            let _ = ctrl.step_brake_tilt(obs, false);
        }
        let effective_angle_deg = ctrl.held_dir * ctrl.theta_brake * speed_scale;
        let feedback_a = BASE_KP * (-pitch_deg) * TORQUE_SCALE;
        let requested_brake_a = BASE_KP * effective_angle_deg * TORQUE_SCALE;
        let (_, granted_a, disp) = Self::admit_optional(obs, feedback_a, requested_brake_a);
        (effective_angle_deg, requested_brake_a, granted_a, disp)
    }

    /// Evaluate an isolated open-loop carve probe (`lateral_g`, `speed_mps`, `pitch_err_deg`,
    /// where positive `pitch_err_deg` means forward drive feedback) returning
    /// `(settled_turn_deg, requested_turn_a, granted_a, disposition)`.
    pub(crate) fn isolated_carve_probe(
        preset: TrailPreset,
        lateral_g: f64,
        speed_mps: f64,
        drive_pitch_err_deg: f64,
    ) -> (f64, f64, f64, AdmissionDisposition) {
        let mut ctrl = Self::new(preset, Ablation::Full, 85.0);
        if speed_mps.abs() > 0.3 {
            ctrl.held_dir = speed_mps.signum();
        }
        let speed_scale = ((speed_mps.abs() - 0.8) / 1.5).clamp(0.0, 1.0);
        let obs = DelayedObservation {
            dt_s: 0.002,
            pitch_rad: (-drive_pitch_err_deg).to_radians(),
            rate_rad_s: 0.0,
            wheel_speed_mps: speed_mps,
            measured_iq_a: 0.0,
            lateral_g,
            i_min_a: -60.0,
            i_max_a: 60.0,
            stalled: false,
            protection_active: false,
            sample_valid: true,
            imu_age_ms: 0.0,
            encoder_age_ms: 0.0,
            current_age_ms: 0.0,
        };
        for _ in 0..400 {
            let _ = ctrl.step_turn_tilt(obs, false);
        }
        let effective_angle_deg = ctrl.held_dir * ctrl.theta_turn * speed_scale;
        let feedback_a = BASE_KP * drive_pitch_err_deg * TORQUE_SCALE;
        let requested_turn_a = BASE_KP * effective_angle_deg * TORQUE_SCALE;
        let (_, granted_a, disp) = Self::admit_optional(obs, feedback_a, requested_turn_a);
        (effective_angle_deg, requested_turn_a, granted_a, disp)
    }

    fn raw_load_target_deg(
        t: PresetTuning,
        ablation: Ablation,
        sample: ObserverSample,
        speed_abs: f64,
    ) -> (f64, bool) {
        let effective_slow_input =
            if ablation.uses_continuous_downhill_bound() && sample.r_slow < 0.0 {
                // Candidate continuous bound in travel coordinates:
                // bound negative residual by min(|r_inst|, |r_slow|, |pred_flat_decel|),
                // returning 0 if any supporting term has the wrong sign.
                if sample.r_inst < 0.0 && sample.pred_flat_accel < 0.0 {
                    -(-sample.r_inst)
                        .min(-sample.r_slow)
                        .min(-sample.pred_flat_accel)
                } else {
                    0.0
                }
            } else {
                sample.r_slow
            };
        let eff_slow = if effective_slow_input.abs() <= t.load_deadband {
            0.0
        } else {
            effective_slow_input - t.load_deadband.copysign(effective_slow_input)
        };
        let speed_factor = 1.0 + t.speed_boost * (speed_abs / 7.0).clamp(0.0, 1.5);
        let steep_factor = 1.0 + t.steep_ramp * (eff_slow.abs() / 1.5).clamp(0.0, 2.0);
        let launch_guard = ablation.has_launch_guard()
            && eff_slow < 0.0
            && sample.travel_meas_accel > LAUNCH_OVERSHOOT_ACCEL_THRESHOLD_MPS2;
        let base_deg = if eff_slow >= 0.0 {
            eff_slow * t.load_gain_up * speed_factor * steep_factor
        } else if launch_guard || !ablation.allows_downhill_angle() {
            0.0
        } else {
            eff_slow * t.load_gain_down
        };
        let bump_deg = if ablation.allows_bump_lead(sample.r_transient) {
            sample.r_transient * t.load_bump_gain
        } else {
            0.0
        };
        let min_deg = if launch_guard || !ablation.allows_downhill_angle() {
            0.0
        } else {
            -t.theta_max_down
        };
        (
            (base_deg + bump_deg).clamp(min_deg, t.theta_max_up),
            launch_guard,
        )
    }

    fn update_observer(&mut self, obs: DelayedObservation) -> ObserverSample {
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
        let pred_flat_accel = drive_accel * self.held_dir;
        let r_inst = (drive_accel - self.filt_speed_accel) * self.held_dir;
        let slow_alpha = dt / (self.tuning.observer_tau_s + dt);
        let fast_alpha = dt / (0.025 + dt);
        self.r_slow += slow_alpha * (r_inst - self.r_slow);
        self.r_fast += fast_alpha * (r_inst - self.r_fast);
        let r_transient = self.r_fast - self.r_slow;
        let speed_scale = ((obs.wheel_speed_mps.abs() - 0.8) / 1.5).clamp(0.0, 1.0);
        let travel_meas_accel = self.filt_speed_accel * self.held_dir;
        ObserverSample {
            r_inst,
            r_slow: self.r_slow,
            r_transient,
            pred_flat_accel,
            speed_scale,
            travel_meas_accel,
        }
    }

    fn step_setpoint(
        &mut self,
        dt: f64,
        obs_sample: ObserverSample,
        speed_abs: f64,
        masked: bool,
    ) -> (f64, f64, bool) {
        let t = self.tuning;
        let (raw_target, launch_guard) =
            Self::raw_load_target_deg(t, self.ablation, obs_sample, speed_abs);
        let target = if masked { 0.0 } else { raw_target };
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
        (raw_target, self.theta_load, launch_guard)
    }

    fn step_brake_tilt(&mut self, obs: DelayedObservation, masked: bool) -> (f64, f64) {
        let t = self.tuning;
        let brake_a = (-obs.measured_iq_a * self.held_dir - t.brake_i_deadband).max(0.0);
        // Positive nose-UP target in plant coordinates during braking (tail-clearance lift);
        // opposes negative braking feedback and decays after release unless explicitly discarded.
        let raw_target = (brake_a / t.brake_i_ref).clamp(0.0, 1.0) * t.theta_brake_max;
        let discard_stale = self.ablation.discards_stale_brake()
            && (brake_a <= 0.0 || self.feedback_filtered_a * self.held_dir >= 0.0);
        if masked || discard_stale {
            self.theta_brake = 0.0;
            return (raw_target, 0.0);
        }
        let alpha = obs.dt_s / (0.08 + obs.dt_s);
        self.theta_brake += alpha * (raw_target - self.theta_brake);
        (raw_target, self.theta_brake)
    }

    fn step_turn_tilt(&mut self, obs: DelayedObservation, masked: bool) -> (f64, f64) {
        let t = self.tuning;
        let raw_target = obs.lateral_g.abs().min(t.turn_c_max_g) * t.turn_k_deg_per_g;
        let target = if masked { 0.0 } else { raw_target };
        let alpha = obs.dt_s / (0.10 + obs.dt_s);
        self.theta_turn += alpha * (target - self.theta_turn);
        (raw_target, self.theta_turn)
    }

    fn admit_optional(
        obs: DelayedObservation,
        feedback_a: f64,
        optional_demand_a: f64,
    ) -> (f64, f64, AdmissionDisposition) {
        let clamped_fb = feedback_a.clamp(obs.i_min_a, obs.i_max_a);
        let headroom = if optional_demand_a >= 0.0 {
            (obs.i_max_a - clamped_fb).max(0.0)
        } else {
            (clamped_fb - obs.i_min_a).max(0.0)
        };
        if !obs.sample_valid {
            return (
                headroom,
                0.0,
                AdmissionDisposition::HardCancellation(CancellationCause::StaleMeasurement),
            );
        }
        if obs.protection_active {
            return (
                headroom,
                0.0,
                AdmissionDisposition::HardCancellation(CancellationCause::ProtectionEntry),
            );
        }
        if obs.stalled {
            return (
                headroom,
                0.0,
                AdmissionDisposition::HardCancellation(CancellationCause::MotorStall),
            );
        }
        if optional_demand_a.abs() <= 1e-4 {
            return (headroom, 0.0, AdmissionDisposition::FullGrant);
        }
        if clamped_fb.abs() > 1e-2 && optional_demand_a * clamped_fb < 0.0 {
            return (
                headroom,
                0.0,
                AdmissionDisposition::HardCancellation(CancellationCause::SignChange),
            );
        }
        if headroom <= 1e-4 {
            return (headroom, 0.0, AdmissionDisposition::HeadroomClipped);
        }
        let granted = optional_demand_a.clamp(-headroom, headroom);
        let disposition = if (granted - optional_demand_a).abs() > 1e-3 {
            AdmissionDisposition::NormalShedding
        } else {
            AdmissionDisposition::FullGrant
        };
        (headroom, granted, disposition)
    }

    fn step_optional_angles(
        &mut self,
        obs: DelayedObservation,
        sample: ObserverSample,
        hard_mask: bool,
    ) -> OptionalAngles {
        let enable_setpoint = self.ablation.has_setpoint();
        let enable_brake = self.ablation.has_brake_tilt();
        let enable_turn = self.ablation.has_turn_tilt();

        let (requested_load_deg, theta_load, launch_guard) = if enable_setpoint {
            let (raw, slewed, guard) =
                self.step_setpoint(obs.dt_s, sample, obs.wheel_speed_mps.abs(), hard_mask);
            (
                Some(self.held_dir * raw * sample.speed_scale),
                slewed * sample.speed_scale,
                guard,
            )
        } else {
            self.theta_load = 0.0;
            (None, 0.0, false)
        };
        let (requested_brake_deg, theta_brake) = if enable_brake {
            let (raw, slewed) = self.step_brake_tilt(obs, hard_mask);
            (
                Some(self.held_dir * raw * sample.speed_scale),
                slewed * sample.speed_scale,
            )
        } else {
            self.theta_brake = 0.0;
            (None, 0.0)
        };
        let (requested_turn_deg, theta_turn) = if enable_turn {
            let (raw, slewed) = self.step_turn_tilt(obs, hard_mask);
            (
                Some(self.held_dir * raw * sample.speed_scale),
                slewed * sample.speed_scale,
            )
        } else {
            self.theta_turn = 0.0;
            (None, 0.0)
        };

        let combined_slew_deg = if hard_mask {
            0.0
        } else {
            self.held_dir * (theta_load + theta_brake + theta_turn)
        };

        OptionalAngles {
            requested_load_deg,
            requested_brake_deg,
            requested_turn_deg,
            combined_slew_deg,
            launch_guard,
        }
    }
}

struct OptionalAngles {
    requested_load_deg: Option<f64>,
    requested_brake_deg: Option<f64>,
    requested_turn_deg: Option<f64>,
    combined_slew_deg: f64,
    launch_guard: bool,
}

impl RecoveryController for TrailBaselineAdapter {
    fn step_with_telemetry(&mut self, obs: DelayedObservation) -> ControlDecision {
        let sample = self.update_observer(obs);
        let r_slow = sample.r_slow;
        let r_transient = sample.r_transient;
        let speed_scale = sample.speed_scale;
        let hard_mask = obs.protection_active || !obs.sample_valid || obs.stalled;

        let enable_optional = self.ablation.has_optional();
        let enable_ff = self.ablation.has_feedforward();
        let enable_gains = self.ablation.has_gain_schedule();

        let load_ratio = ((r_slow.abs() - self.tuning.load_deadband) / 1.5).clamp(0.0, 1.0);
        let sched_alpha = obs.dt_s / (self.tuning.gain_tau_s + obs.dt_s);
        self.sched_weight += sched_alpha * (load_ratio * speed_scale - self.sched_weight);
        let (kp, rate_gain, ki) = if enable_gains && !hard_mask {
            (
                BASE_KP * (1.0 + self.tuning.gain_delta_p * self.sched_weight),
                BASE_RATE * (1.0 + self.tuning.gain_delta_r * self.sched_weight),
                BASE_KI * (1.0 + self.tuning.gain_delta_i * self.sched_weight),
            )
        } else {
            (BASE_KP, BASE_RATE, BASE_KI)
        };

        let ff_target = if enable_ff && !hard_mask {
            let amps_per_mps2 = self.mass_kg * RADIUS_M / KT_NM_PER_A;
            let steady_term = if self.ablation.has_steady_ff() {
                self.tuning.ff_load_gain * r_slow
            } else {
                0.0
            };
            let hit_term = if self.ablation.has_hit_ff() {
                self.tuning.ff_hit_gain * r_transient
            } else {
                0.0
            };
            let raw = self.held_dir * amps_per_mps2 * (steady_term + hit_term) * speed_scale;
            raw.clamp(-25.0, 25.0)
        } else {
            0.0
        };
        let max_ff_step = 250.0 * obs.dt_s;
        self.ff_current += (ff_target - self.ff_current).clamp(-max_ff_step, max_ff_step);

        // Separate base feedback (zero reference) from net optional current demand so
        // feedback always gets first claim on directional headroom.
        let base_pitch_err_deg = -obs.pitch_rad.to_degrees();
        let rate_deg_s = -obs.rate_rad_s.to_degrees();
        let next_integral =
            (self.integral + base_pitch_err_deg * ki).clamp(-INTEGRAL_LIMIT, INTEGRAL_LIMIT);
        let feedback_raw_a =
            (kp * base_pitch_err_deg + rate_gain * rate_deg_s + next_integral) * TORQUE_SCALE;
        let fb_alpha = 1.0 - (-std::f64::consts::TAU * FEEDBACK_EMA_CUTOFF_HZ * obs.dt_s).exp();
        self.feedback_filtered_a += fb_alpha * (feedback_raw_a - self.feedback_filtered_a);

        let angles = self.step_optional_angles(obs, sample, hard_mask);

        let optional_angle_current_a = kp * angles.combined_slew_deg * TORQUE_SCALE;
        let net_optional_demand_a = if enable_optional {
            optional_angle_current_a + self.ff_current
        } else {
            0.0
        };
        let (headroom_a, granted_optional_a, disposition) =
            Self::admit_optional(obs, self.feedback_filtered_a, net_optional_demand_a);
        let command_a =
            (self.feedback_filtered_a + granted_optional_a).clamp(obs.i_min_a, obs.i_max_a);

        let total_err_deg = angles.combined_slew_deg - obs.pitch_rad.to_degrees();
        let saturated_same_sign = (command_a >= obs.i_max_a - 1e-4 && total_err_deg > 0.0)
            || (command_a <= obs.i_min_a + 1e-4 && total_err_deg < 0.0);
        if !saturated_same_sign {
            self.integral = next_integral;
        }

        ControlDecision {
            command_a,
            telemetry: ControllerTelemetry {
                base_reference_deg: 0.0,
                requested_load_deg: angles.requested_load_deg,
                requested_brake_deg: angles.requested_brake_deg,
                requested_turn_deg: angles.requested_turn_deg,
                combined_slew_angle_deg: Some(angles.combined_slew_deg),
                feedback_raw_a: Some(feedback_raw_a),
                feedback_filtered_a: Some(self.feedback_filtered_a),
                net_optional_demand_a: Some(net_optional_demand_a),
                directional_headroom_a: Some(headroom_a),
                granted_optional_a: Some(granted_optional_a),
                observer_residual_mps2: Some(r_slow),
                launch_guard_active: Some(angles.launch_guard),
                disposition,
            },
        }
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
    fn step_with_telemetry(&mut self, obs: DelayedObservation) -> ControlDecision {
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
            return ControlDecision {
                command_a: 0.0,
                telemetry: ControllerTelemetry::unobserved(0.0),
            };
        };
        let command_a = self
            .ride
            .update(sample, Acceleration::ZERO, bounds)
            .map_or(0.0, |c| f64::from(c.as_amps()));
        ControlDecision {
            command_a,
            telemetry: ControllerTelemetry::unobserved(0.0),
        }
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
            if let Decision::Request(_) = self.rolling.tick(frame, self.now, Ratio::FULL) {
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
    fn step_with_telemetry(&mut self, obs: DelayedObservation) -> ControlDecision {
        #[expect(
            clippy::cast_possible_truncation,
            reason = "Bounds uses f32 firmware precision"
        )]
        let Ok(bounds) = Bounds::parse(obs.i_min_a as f32, obs.i_max_a as f32) else {
            return ControlDecision {
                command_a: 0.0,
                telemetry: ControllerTelemetry::unobserved(0.0),
            };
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
        let command_a = match self.rolling.tick(frame, self.now, Ratio::FULL) {
            Decision::Request(current) => f64::from(current.as_amps()),
            _ => 0.0,
        };
        ControlDecision {
            command_a,
            telemetry: ControllerTelemetry::unobserved(0.0),
        }
    }
}
