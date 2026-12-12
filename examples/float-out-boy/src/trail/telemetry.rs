//! Lock-free Trail Feel telemetry snapshot and interval peak/min event latch.

use crate::protocol::{
    FloatOutBoyDarkRideState, FloatOutBoyMode, FloatOutBoyRideState, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};
use crate::trail::{
    Acceleration, AccelerationG, AllocatorOutput, Angle, DirectionalMotorCurrent,
    ImuExperimentsOutput, MotorCurrent, ObserverOutput, ObserverPrimeState, OnlineIdOutput,
    ShadowAhrsOutput, TrailConfigV1, TrailControlEligibility, trail_control_eligibility,
};
use float_out_boy_protocol::trail_telemetry::{
    TRAIL_EXP_AHRS_AIDED, TRAIL_EXP_AHRS_VALID, TRAIL_EXP_CONTACT_VALID, TRAIL_EXP_CURVATURE_VALID,
    TRAIL_EXP_IMU_VALID, TRAIL_EXP_RLS_VALID, TRAIL_EXP_RPACK_VALID, TRAIL_EXP_RS_VALID,
    TRAIL_GATE_CONFIG_PERSIST_FAILED, TRAIL_GATE_MODE_ELIGIBLE, TRAIL_GATE_MODE_ENABLED,
    TRAIL_GATE_NOT_REVERSE_STOP, TRAIL_GATE_OBSERVER_VALID, TRAIL_GATE_PROTECTION_OR_FAULT_PRESENT,
    TRAIL_GATE_RUNNING, TRAIL_GATE_TRAIL_FEEL_ACTIVE, TRAIL_GATE_UPRIGHT, TRAIL_LIMIT_CENTERING,
    TRAIL_LIMIT_PUSHBACK_DUTY, TRAIL_LIMIT_PUSHBACK_ERROR, TRAIL_LIMIT_PUSHBACK_SPEED,
    TRAIL_LIMIT_PUSHBACK_TEMP, TRAIL_LIMIT_PUSHBACK_VOLTAGE, TRAIL_LIMIT_WHEELSLIP,
    TRAIL_TELEMETRY_SCHEMA_VERSION, TrailExperimentsMask, TrailGateMask, TrailLimitMask,
    TrailObserverStatus, TrailTelemetryV1,
};

/// Compensation-stage diagnostic status reported alongside the observer output.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailControlCompensationSnapshot {
    /// Active applied `theta_load` offset.
    pub theta_load_active: Angle,
    /// Active total board setpoint.
    pub setpoint_active: Angle,
    /// Active commanded PID current.
    pub i_cmd_active: MotorCurrent,
    /// Additional `TRAIL_LIMIT_*` bits set by compensation/protection guards.
    pub limit_flags: TrailLimitMask,
    /// Smoothed downhill brake demand in `[0.0, 1.0]`.
    pub brake_demand: f32,
    /// Applied downhill brake nose-up tilt.
    pub theta_brake: Angle,
    /// Normalized lateral carve acceleration `a_lat / g`.
    pub a_lat: AccelerationG,
    /// Carve confidence factor in `[0.0, 1.0]`.
    pub turn_conf: f32,
    /// Optional-feedforward carve derate fraction in `[0.0, 0.75]`.
    pub ff_derate: f32,
    /// Applied symmetric carve nose-up tilt.
    pub theta_turn: Angle,
    /// Smoothed proportional gain multiplier `m_p`.
    pub m_p: f32,
    /// Smoothed pitch-rate damping multiplier `m_r`.
    pub m_r: f32,
    /// Smoothed integral gain multiplier `m_i`.
    pub m_i: f32,
    /// Latest feedback-first allocator output and directional headrooms.
    pub allocator: AllocatorOutput,
    /// True when deferred companion config persistence reached terminal failure while parked.
    pub config_persist_failed: bool,
}

impl Default for TrailControlCompensationSnapshot {
    fn default() -> Self {
        Self {
            theta_load_active: Angle::ZERO,
            setpoint_active: Angle::ZERO,
            i_cmd_active: MotorCurrent::ZERO,
            limit_flags: TrailLimitMask::EMPTY,
            brake_demand: 0.0,
            theta_brake: Angle::ZERO,
            a_lat: AccelerationG::ZERO,
            turn_conf: 0.0,
            ff_derate: 0.0,
            theta_turn: Angle::ZERO,
            m_p: 1.0,
            m_r: 1.0,
            m_i: 1.0,
            allocator: AllocatorOutput::default(),
            config_persist_failed: false,
        }
    }
}

/// Shadow Phase-1 experiment outputs folded into [`TrailControlTickSnapshot`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailExperimentsSnapshot {
    /// Latest 620 Hz/main IMU experiment outputs.
    pub imu: ImuExperimentsOutput,
    /// Interval extrema `(accel_norm_min, f_z_world_max)` captured since previous tick.
    pub imu_latched: Option<(AccelerationG, Acceleration)>,
    /// Paired shadow AHRS comparison outputs.
    pub ahrs: ShadowAhrsOutput,
    /// Online RLS / `R_pack` / `R_s` shadow estimator outputs.
    pub online_id: OnlineIdOutput,
    /// Online-estimated rider+board mass in kg (`0.0` when `RLS` is unconverged).
    pub learned_mass_kg: f32,
    /// Whether the unified 3-channel contact observer produced a valid output this tick.
    pub contact_valid: bool,
}

/// Complete single-tick state fed into [`TrailTelemetryAccumulator::record_tick`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailControlTickSnapshot<'a> {
    /// Active configuration snapshot.
    pub config: &'a TrailConfigV1,
    /// Current ride state flags.
    pub ride_state: FloatOutBoyRideState,
    /// Current directional motor current.
    pub i_q_meas: DirectionalMotorCurrent,
    /// Output from [`crate::trail::LongitudinalLoadObserver::step`].
    pub observer: &'a ObserverOutput,
    /// Setpoint / shadow delta snapshot.
    pub compensation: &'a TrailControlCompensationSnapshot,
    /// Shadow experiment snapshot.
    pub experiments: &'a TrailExperimentsSnapshot,
}

/// Build the typed Phase-1 shadow experiments validity/gate mask.
#[must_use]
pub const fn build_experiments_valid_mask(exp: &TrailExperimentsSnapshot) -> TrailExperimentsMask {
    let mut mask = TrailExperimentsMask::EMPTY;
    if exp.imu.valid {
        mask.insert(TRAIL_EXP_IMU_VALID);
    }
    if exp.imu.curvature_valid {
        mask.insert(TRAIL_EXP_CURVATURE_VALID);
    }
    if exp.ahrs.valid {
        mask.insert(TRAIL_EXP_AHRS_VALID);
    }
    if exp.ahrs.aid_applied {
        mask.insert(TRAIL_EXP_AHRS_AIDED);
    }
    if exp.online_id.rls_valid {
        mask.insert(TRAIL_EXP_RLS_VALID);
    }
    if exp.online_id.r_pack_valid {
        mask.insert(TRAIL_EXP_RPACK_VALID);
    }
    if exp.online_id.r_s_valid {
        mask.insert(TRAIL_EXP_RS_VALID);
    }
    if exp.contact_valid {
        mask.insert(TRAIL_EXP_CONTACT_VALID);
    }
    mask
}

/// Build the typed eligibility/gating mask for one control tick.
#[must_use]
pub const fn build_gate_mask(
    _config: &TrailConfigV1,
    ride_state: FloatOutBoyRideState,
    observer_valid: bool,
) -> TrailGateMask {
    let mut mask = TrailGateMask::EMPTY;
    mask.insert(TRAIL_GATE_MODE_ENABLED);
    let is_running = match ride_state.run_state() {
        FloatOutBoyRunState::Running => true,
        FloatOutBoyRunState::Disabled
        | FloatOutBoyRunState::Startup
        | FloatOutBoyRunState::Ready => false,
    };
    if is_running {
        mask.insert(TRAIL_GATE_RUNNING);
    }
    if match ride_state.mode() {
        FloatOutBoyMode::Normal | FloatOutBoyMode::HandTest => true,
        FloatOutBoyMode::Flywheel => false,
    } {
        mask.insert(TRAIL_GATE_MODE_ELIGIBLE);
    }
    if match ride_state.darkride() {
        FloatOutBoyDarkRideState::Upright => true,
        FloatOutBoyDarkRideState::Active => false,
    } {
        mask.insert(TRAIL_GATE_UPRIGHT);
    }
    if match ride_state.setpoint_adjustment() {
        FloatOutBoySetpointAdjustment::ReverseStop => false,
        FloatOutBoySetpointAdjustment::None
        | FloatOutBoySetpointAdjustment::Centering
        | FloatOutBoySetpointAdjustment::PushbackSpeed
        | FloatOutBoySetpointAdjustment::PushbackDuty
        | FloatOutBoySetpointAdjustment::PushbackError
        | FloatOutBoySetpointAdjustment::PushbackHighVoltage
        | FloatOutBoySetpointAdjustment::PushbackLowVoltage
        | FloatOutBoySetpointAdjustment::PushbackTemperature => true,
    } {
        mask.insert(TRAIL_GATE_NOT_REVERSE_STOP);
    }
    if observer_valid {
        mask.insert(TRAIL_GATE_OBSERVER_VALID);
    }
    if trail_control_eligibility(ride_state).is_eligible() && is_running {
        mask.insert(TRAIL_GATE_TRAIL_FEEL_ACTIVE);
    }
    let has_stop = match ride_state.stop_condition() {
        FloatOutBoyStopCondition::None => false,
        FloatOutBoyStopCondition::Pitch
        | FloatOutBoyStopCondition::Roll
        | FloatOutBoyStopCondition::SwitchHalf
        | FloatOutBoyStopCondition::SwitchFull
        | FloatOutBoyStopCondition::QuickStop
        | FloatOutBoyStopCondition::ImuTimeout
        | FloatOutBoyStopCondition::ReverseStop => true,
    };
    let has_wheelslip = match ride_state.wheelslip() {
        FloatOutBoyWheelSlipState::Detected => true,
        FloatOutBoyWheelSlipState::None => false,
    };
    if has_stop || has_wheelslip || ride_state.setpoint_adjustment().is_pushback() {
        mask.insert(TRAIL_GATE_PROTECTION_OR_FAULT_PRESENT);
    }
    mask
}

/// Derive the authoritative human-diagnosable [`TrailObserverStatus`] from ride state and observer state.
#[must_use]
pub const fn classify_observer_status(
    ride_state: FloatOutBoyRideState,
    observer: &ObserverOutput,
) -> TrailObserverStatus {
    match ride_state.run_state() {
        FloatOutBoyRunState::Disabled => TrailObserverStatus::StandbyDisabled,
        FloatOutBoyRunState::Startup => TrailObserverStatus::StandbyStartup,
        FloatOutBoyRunState::Ready => TrailObserverStatus::StandbyReady,
        FloatOutBoyRunState::Running => match trail_control_eligibility(ride_state) {
            TrailControlEligibility::IneligibleMode(
                FloatOutBoyMode::Flywheel | FloatOutBoyMode::Normal | FloatOutBoyMode::HandTest,
            ) => TrailObserverStatus::PausedFlywheel,
            TrailControlEligibility::IneligibleDarkRide => TrailObserverStatus::PausedDarkRide,
            TrailControlEligibility::IneligibleReverseStop => {
                TrailObserverStatus::PausedReverseStop
            }
            TrailControlEligibility::Eligible => match observer.prime_state {
                ObserverPrimeState::Primed => TrailObserverStatus::PrimedActive,
                ObserverPrimeState::WheelslipReset => TrailObserverStatus::PausedWheelslip,
                ObserverPrimeState::InvalidInputs => TrailObserverStatus::InvalidInputs,
                ObserverPrimeState::Ineligible => TrailObserverStatus::PausedFlywheel,
                ObserverPrimeState::PrimingFirstTick | ObserverPrimeState::Inactive => {
                    TrailObserverStatus::PrimingFirstTick
                }
            },
        },
    }
}

/// Build the typed limiter and protective event mask for one control tick.
#[must_use]
pub const fn build_limit_mask(
    ride_state: FloatOutBoyRideState,
    comp: &TrailControlCompensationSnapshot,
) -> TrailLimitMask {
    let mut mask = TrailLimitMask::EMPTY;
    if match ride_state.wheelslip() {
        FloatOutBoyWheelSlipState::Detected => true,
        FloatOutBoyWheelSlipState::None => false,
    } {
        mask.insert(TRAIL_LIMIT_WHEELSLIP);
    }
    mask.insert(match ride_state.setpoint_adjustment() {
        FloatOutBoySetpointAdjustment::None | FloatOutBoySetpointAdjustment::ReverseStop => {
            TrailLimitMask::EMPTY
        }
        FloatOutBoySetpointAdjustment::Centering => TRAIL_LIMIT_CENTERING,
        FloatOutBoySetpointAdjustment::PushbackDuty => TRAIL_LIMIT_PUSHBACK_DUTY,
        FloatOutBoySetpointAdjustment::PushbackSpeed => TRAIL_LIMIT_PUSHBACK_SPEED,
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
        | FloatOutBoySetpointAdjustment::PushbackLowVoltage => TRAIL_LIMIT_PUSHBACK_VOLTAGE,
        FloatOutBoySetpointAdjustment::PushbackTemperature => TRAIL_LIMIT_PUSHBACK_TEMP,
        FloatOutBoySetpointAdjustment::PushbackError => TRAIL_LIMIT_PUSHBACK_ERROR,
    });
    mask.union(comp.limit_flags)
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct IntervalMetrics {
    sample_count: u16,
    latched_gate_mask: TrailGateMask,
    latched_limit_mask: TrailLimitMask,
    latched_experiments_mask: TrailExperimentsMask,
    a_load_min_m_s2: f32,
    a_load_max_m_s2: f32,
    i_q_meas_min_a: f32,
    i_q_meas_max_a: f32,
    theta_load_peak_abs_deg: f32,
    imu_extrema: Option<(AccelerationG, Acceleration)>,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum IntervalExtrema {
    #[default]
    Empty,
    Active(IntervalMetrics),
}

const ONLINE_ID_VALID_BITS: u32 =
    TRAIL_EXP_RLS_VALID.bits() | TRAIL_EXP_RPACK_VALID.bits() | TRAIL_EXP_RS_VALID.bits();
const LATEST_VALID_BITS: u32 = ONLINE_ID_VALID_BITS | TRAIL_EXP_CONTACT_VALID.bits();

impl IntervalExtrema {
    fn fold(
        &mut self,
        gate_mask: TrailGateMask,
        limit_mask: TrailLimitMask,
        exp_mask: TrailExperimentsMask,
        tick: &TrailControlTickSnapshot<'_>,
    ) -> IntervalMetrics {
        let a_load = tick.observer.a_load.as_meters_per_second_squared();
        let i_q = tick.i_q_meas.as_amps();
        let theta_abs = tick.compensation.theta_load_active.abs().as_degrees();
        let imu_sample = if tick.experiments.imu.valid || tick.experiments.imu_latched.is_some() {
            Some(tick.experiments.imu_latched.unwrap_or((
                tick.experiments.imu.accel_norm,
                tick.experiments.imu.f_z_world,
            )))
        } else {
            None
        };
        match self {
            Self::Active(metrics) => {
                metrics.sample_count = metrics.sample_count.saturating_add(1);
                metrics.latched_gate_mask |= gate_mask;
                metrics.latched_limit_mask |= limit_mask;
                // Keep online-ID and contact validity bits reflecting the latest tick so an
                // estimator reset mid-interval cannot pair stale valid bits with reset outputs.
                let non_latest = metrics.latched_experiments_mask.bits() & !LATEST_VALID_BITS;
                metrics.latched_experiments_mask =
                    TrailExperimentsMask::from_bits(non_latest | exp_mask.bits());
                metrics.a_load_min_m_s2 = metrics.a_load_min_m_s2.min(a_load);
                metrics.a_load_max_m_s2 = metrics.a_load_max_m_s2.max(a_load);
                metrics.i_q_meas_min_a = metrics.i_q_meas_min_a.min(i_q);
                metrics.i_q_meas_max_a = metrics.i_q_meas_max_a.max(i_q);
                metrics.theta_load_peak_abs_deg = metrics.theta_load_peak_abs_deg.max(theta_abs);
                if let Some((tick_norm_min_g, tick_fz_max)) = imu_sample {
                    metrics.imu_extrema = Some(match metrics.imu_extrema {
                        Some((min_g, max_fz)) => {
                            (min_g.min(tick_norm_min_g), max_fz.max(tick_fz_max))
                        }
                        None => (tick_norm_min_g, tick_fz_max),
                    });
                }
                *metrics
            }
            Self::Empty => {
                let metrics = IntervalMetrics {
                    sample_count: 1,
                    latched_gate_mask: gate_mask,
                    latched_limit_mask: limit_mask,
                    latched_experiments_mask: exp_mask,
                    a_load_min_m_s2: a_load,
                    a_load_max_m_s2: a_load,
                    i_q_meas_min_a: i_q,
                    i_q_meas_max_a: i_q,
                    theta_load_peak_abs_deg: theta_abs,
                    imu_extrema: imu_sample,
                };
                *self = Self::Active(metrics);
                metrics
            }
        }
    }
}

fn apply_latest_imu_and_ahrs(
    next: &mut TrailTelemetryV1,
    prev: &TrailTelemetryV1,
    exp: &TrailExperimentsSnapshot,
    metrics: &IntervalMetrics,
) {
    let keep_imu = !exp.imu.valid
        && metrics
            .latched_experiments_mask
            .contains(TRAIL_EXP_IMU_VALID);
    let keep_curv = !exp.imu.curvature_valid
        && metrics
            .latched_experiments_mask
            .contains(TRAIL_EXP_CURVATURE_VALID);
    let keep_ahrs = !exp.ahrs.valid
        && metrics
            .latched_experiments_mask
            .contains(TRAIL_EXP_AHRS_VALID);

    next.accel_norm_g = if keep_imu {
        prev.accel_norm_g
    } else {
        exp.imu.accel_norm.as_g()
    };
    next.f_z_world_mps2 = if keep_imu {
        prev.f_z_world_mps2
    } else {
        exp.imu.f_z_world.as_meters_per_second_squared()
    };
    next.slip_imu_mps2 = if keep_imu {
        prev.slip_imu_mps2
    } else {
        exp.imu.slip_imu_mps2
    };
    next.curvature_grad_rate = if keep_curv {
        prev.curvature_grad_rate
    } else {
        exp.imu.curvature_grad_rate
    };
    next.pitch_aided_deg = if keep_ahrs {
        prev.pitch_aided_deg
    } else {
        exp.ahrs.pitch_aided.as_degrees()
    };
    next.roll_aided_deg = if keep_ahrs {
        prev.roll_aided_deg
    } else {
        exp.ahrs.roll_aided.as_degrees()
    };
    next.pitch_unaided_deg = if keep_ahrs {
        prev.pitch_unaided_deg
    } else {
        exp.ahrs.pitch_unaided.as_degrees()
    };
    next.roll_unaided_deg = if keep_ahrs {
        prev.roll_unaided_deg
    } else {
        exp.ahrs.roll_unaided.as_degrees()
    };
}

/// Latest-tick state plus interval min/max/OR latches cleared whenever telemetry is read.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailTelemetryAccumulator {
    latest: TrailTelemetryV1,
    interval: IntervalExtrema,
}

impl TrailTelemetryAccumulator {
    /// Construct a fresh zeroed accumulator.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            latest: TrailTelemetryV1::DEFAULT,
            interval: IntervalExtrema::Empty,
        }
    }

    /// Record one control tick and fold interval peaks/latches.
    pub fn record_tick(&mut self, tick: &TrailControlTickSnapshot<'_>) {
        let observer_status = classify_observer_status(tick.ride_state, tick.observer);
        let mut gate_mask =
            build_gate_mask(tick.config, tick.ride_state, observer_status.is_primed());
        if tick.compensation.config_persist_failed {
            gate_mask.insert(TRAIL_GATE_CONFIG_PERSIST_FAILED);
        }
        let limit_mask = build_limit_mask(tick.ride_state, tick.compensation);
        let exp_mask = build_experiments_valid_mask(tick.experiments);
        let ride_state_raw = u16::from(tick.ride_state.float_state_compat())
            | (u16::from(tick.ride_state.setpoint_adjustment_compat()) << 8);
        let metrics = self.interval.fold(gate_mask, limit_mask, exp_mask, tick);
        let (accel_norm_min, f_z_world_max) = metrics.imu_extrema.unwrap_or((
            tick.experiments.imu.accel_norm,
            tick.experiments.imu.f_z_world,
        ));
        let mut next = TrailTelemetryV1 {
            schema_version: TRAIL_TELEMETRY_SCHEMA_VERSION,
            device_time_us: self.latest.device_time_us,
            imu_seq: self.latest.imu_seq,
            main_seq: self.latest.main_seq,
            motor_sample_age_ms: self.latest.motor_sample_age_ms,
            interval_sample_count: metrics.sample_count,
            mode: tick.config.mode,
            observer_status,
            config_persist_status: self.latest.config_persist_status,
            config_save_readiness: self.latest.config_save_readiness,
            ride_state_raw,
            gate_mask,
            limit_mask,
            latched_gate_mask: metrics.latched_gate_mask,
            latched_limit_mask: metrics.latched_limit_mask,
            v_vesc_m_s: tick.observer.r_raw_vesc.speed().as_meters_per_second(),
            gyro_axle_rad_s: tick.observer.gyro_axle.as_radians_per_second(),
            v_board_m_s: tick.observer.v_board.as_meters_per_second(),
            i_q_meas_a: tick.i_q_meas.as_amps(),
            a_meas_board_m_s2: tick.observer.a_meas_board.as_meters_per_second_squared(),
            a_free_board_m_s2: tick.observer.a_free_board.as_meters_per_second_squared(),
            a_load_m_s2: tick.observer.a_load.as_meters_per_second_squared(),
            s_v: tick.observer.s_v,
            theta_load_active_deg: tick.compensation.theta_load_active.as_degrees(),
            setpoint_active_deg: tick.compensation.setpoint_active.as_degrees(),
            i_cmd_active_a: tick.compensation.i_cmd_active.as_amps(),
            optional_current_a: tick.compensation.allocator.shaping_granted.as_amps()
                + tick.compensation.allocator.i_ff_granted.as_amps(),
            a_load_min_m_s2: metrics.a_load_min_m_s2,
            a_load_max_m_s2: metrics.a_load_max_m_s2,
            i_q_meas_min_a: metrics.i_q_meas_min_a,
            i_q_meas_max_a: metrics.i_q_meas_max_a,
            theta_load_peak_abs_deg: metrics.theta_load_peak_abs_deg,
            experiments_valid_mask: metrics.latched_experiments_mask,
            accel_norm_min_g: accel_norm_min.as_g(),
            f_z_world_max_mps2: f_z_world_max.as_meters_per_second_squared(),
            rls_k_a_est: tick.experiments.online_id.rls_k_a_est,
            rls_a_rr_est: tick.experiments.online_id.rls_a_rr_est,
            rls_k_v_est: tick.experiments.online_id.rls_k_v_est,
            r_pack_ohm: tick.experiments.online_id.r_pack_ohm,
            r_s_est_ohm: tick.experiments.online_id.r_s_est_ohm,
            foc_duty_pred: tick.experiments.online_id.foc_duty_pred.unwrap_or(f32::NAN),
            learned_mass_kg: tick.experiments.learned_mass_kg,
            ..self.latest
        };
        apply_latest_imu_and_ahrs(&mut next, &self.latest, tick.experiments, &metrics);
        self.latest = next;
    }

    /// Clear cached online-ID validity bits and `rls_k_a_est` immediately on plant/config reset.
    pub fn clear_online_id_validity(&mut self) {
        self.latest.experiments_valid_mask = TrailExperimentsMask::from_bits(
            self.latest.experiments_valid_mask.bits() & !ONLINE_ID_VALID_BITS,
        );
        self.latest.rls_k_a_est = 0.0;
        self.latest.learned_mass_kg = 0.0;
        if let IntervalExtrema::Active(metrics) = &mut self.interval {
            metrics.latched_experiments_mask = TrailExperimentsMask::from_bits(
                metrics.latched_experiments_mask.bits() & !ONLINE_ID_VALID_BITS,
            );
        }
    }

    /// Snapshot the current interval summary and reset peak/min/latch accumulators.
    pub fn take_snapshot(
        &mut self,
        device_time_us: u64,
        imu_seq: u32,
        main_seq: u32,
        motor_sample_age_ms: u16,
    ) -> TrailTelemetryV1 {
        let metrics = match self.interval {
            IntervalExtrema::Empty => IntervalMetrics::default(),
            IntervalExtrema::Active(metrics) => metrics,
        };
        let (accel_norm_min, f_z_world_max) = metrics
            .imu_extrema
            .unwrap_or((AccelerationG::ZERO, Acceleration::ZERO));
        let non_latest = metrics.latched_experiments_mask.bits() & !LATEST_VALID_BITS;
        let latest_valid = self.latest.experiments_valid_mask.bits() & LATEST_VALID_BITS;
        let experiments_valid_mask = TrailExperimentsMask::from_bits(non_latest | latest_valid);
        let out = TrailTelemetryV1 {
            device_time_us,
            imu_seq,
            main_seq,
            motor_sample_age_ms,
            interval_sample_count: metrics.sample_count,
            latched_gate_mask: metrics.latched_gate_mask,
            latched_limit_mask: metrics.latched_limit_mask,
            a_load_min_m_s2: metrics.a_load_min_m_s2,
            a_load_max_m_s2: metrics.a_load_max_m_s2,
            i_q_meas_min_a: metrics.i_q_meas_min_a,
            i_q_meas_max_a: metrics.i_q_meas_max_a,
            theta_load_peak_abs_deg: metrics.theta_load_peak_abs_deg,
            experiments_valid_mask,
            accel_norm_min_g: accel_norm_min.as_g(),
            f_z_world_max_mps2: f_z_world_max.as_meters_per_second_squared(),
            ..self.latest
        };
        self.interval = IntervalExtrema::Empty;
        out
    }

    /// Read latest non-resetting snapshot for throttled VESC terminal diagnostics.
    #[must_use]
    pub const fn latest_snapshot(&self) -> TrailTelemetryV1 {
        self.latest
    }

    /// Borrow the latest recorded snapshot without copying it onto the caller's stack.
    #[must_use]
    pub const fn latest(&self) -> &TrailTelemetryV1 {
        &self.latest
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spike_experiments(is_spike: bool) -> TrailExperimentsSnapshot {
        TrailExperimentsSnapshot {
            imu: ImuExperimentsOutput {
                valid: true,
                curvature_valid: !is_spike,
                accel_norm: AccelerationG::from_g(if is_spike { 0.32 } else { 1.01 }),
                f_z_world: Acceleration::from_meters_per_second_squared(if is_spike {
                    19.5
                } else {
                    9.81
                }),
                a_tangent_filt: Acceleration::ZERO,
                slip_imu_mps2: if is_spike { -4.2 } else { 0.02 },
                slip_imu: crate::trail::LongitudinalSlip::try_new(if is_spike {
                    -4.2
                } else {
                    0.02
                }),
                curvature_grad_rate: 0.15,
            },
            contact_valid: false,
            imu_latched: Some((
                AccelerationG::from_g(if is_spike { 0.25 } else { 0.99 }),
                Acceleration::from_meters_per_second_squared(if is_spike { 21.0 } else { 9.9 }),
            )),
            ahrs: ShadowAhrsOutput {
                valid: true,
                aid_applied: !is_spike,
                pitch_aided: Angle::from_degrees(1.0),
                roll_aided: Angle::from_degrees(-10.0),
                pitch_unaided: Angle::from_degrees(4.5),
                roll_unaided: Angle::from_degrees(-5.0),
            },
            online_id: OnlineIdOutput {
                rls_valid: !is_spike,
                r_pack_valid: true,
                r_s_valid: true,
                rls_k_a_est: 0.09,
                rls_a_rr_est: 0.15,
                rls_k_v_est: 0.004,
                r_pack_ohm: 0.22,
                r_s_est_ohm: 0.05,
                foc_duty_pred: Some(0.25),
            },
            learned_mass_kg: if is_spike { 0.0 } else { 85.0 },
        }
    }

    #[test]
    fn interval_latch_retains_transient_spike_and_resets_after_poll() {
        let mut acc = TrailTelemetryAccumulator::new();
        let cfg = TrailConfigV1::DEFAULT;
        let clean_ride = FloatOutBoyRideState::new(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
            FloatOutBoySetpointAdjustment::None,
            FloatOutBoyStopCondition::None,
        );
        let slip_ride = clean_ride.with_wheelslip(FloatOutBoyWheelSlipState::Detected);

        for step in 0..10 {
            let is_spike = step == 4;
            acc.record_tick(&TrailControlTickSnapshot {
                config: &cfg,
                ride_state: if is_spike { slip_ride } else { clean_ride },
                i_q_meas: DirectionalMotorCurrent::from_amps(if is_spike { 42.0 } else { 10.0 }),
                observer: &ObserverOutput {
                    prime_state: if is_spike {
                        ObserverPrimeState::WheelslipReset
                    } else {
                        ObserverPrimeState::Primed
                    },
                    a_load: Acceleration::from_meters_per_second_squared(if is_spike {
                        3.5
                    } else {
                        0.4
                    }),
                    ..ObserverOutput::default()
                },
                compensation: &TrailControlCompensationSnapshot {
                    theta_load_active: Angle::from_degrees(if is_spike { 2.75 } else { 0.3 }),
                    ..TrailControlCompensationSnapshot::default()
                },
                experiments: &spike_experiments(is_spike),
            });
        }

        let first = acc.take_snapshot(100_000, 50, 25, 2);
        assert_eq!(first.interval_sample_count, 10);
        assert_eq!(first.device_time_us, 100_000);
        assert_eq!(first.imu_seq, 50);
        assert_eq!(first.main_seq, 25);
        assert_eq!(first.motor_sample_age_ms, 2);
        assert_f32_eq!(first.a_load_m_s2, 0.4);
        assert_f32_eq!(first.a_load_max_m_s2, 3.5);
        assert_f32_eq!(first.i_q_meas_max_a, 42.0);
        assert_f32_eq!(first.theta_load_peak_abs_deg, 2.75);
        assert_f32_eq!(first.accel_norm_min_g, 0.25);
        assert_f32_eq!(first.f_z_world_max_mps2, 21.0);
        assert!(first.latched_limit_mask.contains(TRAIL_LIMIT_WHEELSLIP));
        assert!(!first.limit_mask.contains(TRAIL_LIMIT_WHEELSLIP));
        assert!(
            first
                .latched_gate_mask
                .contains(TRAIL_GATE_PROTECTION_OR_FAULT_PRESENT)
        );
        assert!(first.experiments_valid_mask.contains(TRAIL_EXP_RLS_VALID));

        let empty_next = acc.take_snapshot(102_000, 51, 26, 1);
        assert_eq!(empty_next.interval_sample_count, 0);
        assert_eq!(empty_next.latched_limit_mask, TrailLimitMask::EMPTY);
        assert_eq!(empty_next.latched_gate_mask, TrailGateMask::EMPTY);
        assert_eq!(
            empty_next.experiments_valid_mask.bits(),
            ONLINE_ID_VALID_BITS
        );
        assert_f32_eq!(empty_next.a_load_max_m_s2, 0.0);
        assert_f32_eq!(empty_next.accel_norm_min_g, 0.0);
        assert_f32_eq!(empty_next.f_z_world_max_mps2, 0.0);
    }

    #[test]
    fn imu_extrema_seed_from_first_valid_observation_ignoring_prior_invalid_ticks() {
        let mut acc = TrailTelemetryAccumulator::new();
        let cfg = TrailConfigV1::DEFAULT;
        let clean_ride = FloatOutBoyRideState::new(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
            FloatOutBoySetpointAdjustment::None,
            FloatOutBoyStopCondition::None,
        );

        // Tick 0: IMU experiment invalid (0 g default) -> must not seed extrema.
        acc.record_tick(&TrailControlTickSnapshot {
            config: &cfg,
            ride_state: clean_ride,
            i_q_meas: DirectionalMotorCurrent::ZERO,
            observer: &ObserverOutput::default(),
            compensation: &TrailControlCompensationSnapshot::default(),
            experiments: &TrailExperimentsSnapshot::default(),
        });
        // Tick 1: first valid 1.0 g sample must become the interval minimum rather than 0.0.
        acc.record_tick(&TrailControlTickSnapshot {
            config: &cfg,
            ride_state: clean_ride,
            i_q_meas: DirectionalMotorCurrent::from_amps(5.0),
            observer: &ObserverOutput::default(),
            compensation: &TrailControlCompensationSnapshot {
                config_persist_failed: true,
                ..TrailControlCompensationSnapshot::default()
            },
            experiments: &TrailExperimentsSnapshot {
                imu: ImuExperimentsOutput {
                    valid: true,
                    accel_norm: AccelerationG::ONE,
                    f_z_world: Acceleration::from_meters_per_second_squared(9.81),
                    ..ImuExperimentsOutput::default()
                },
                ..TrailExperimentsSnapshot::default()
            },
        });

        let snap = acc.take_snapshot(20_000, 2, 1, 0);
        assert_eq!(snap.interval_sample_count, 2);
        assert_f32_eq!(snap.accel_norm_min_g, 1.0);
        assert_f32_eq!(snap.f_z_world_max_mps2, 9.81);
        assert!(snap.gate_mask.contains(TRAIL_GATE_TRAIL_FEEL_ACTIVE));
        assert!(snap.gate_mask.contains(TRAIL_GATE_CONFIG_PERSIST_FAILED));
    }

    #[test]
    fn online_id_validity_tracks_latest_tick_across_mid_interval_reset() {
        let mut acc = TrailTelemetryAccumulator::new();
        let cfg = TrailConfigV1::DEFAULT;
        let clean_ride = FloatOutBoyRideState::new(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
            FloatOutBoySetpointAdjustment::None,
            FloatOutBoyStopCondition::None,
        );

        // Tick 0: converged online-ID sample sets TRAIL_EXP_RLS_VALID.
        acc.record_tick(&TrailControlTickSnapshot {
            config: &cfg,
            ride_state: clean_ride,
            i_q_meas: DirectionalMotorCurrent::from_amps(10.0),
            observer: &ObserverOutput::default(),
            compensation: &TrailControlCompensationSnapshot::default(),
            experiments: &TrailExperimentsSnapshot {
                online_id: OnlineIdOutput {
                    rls_valid: true,
                    rls_k_a_est: 0.059,
                    ..OnlineIdOutput::default()
                },
                ..TrailExperimentsSnapshot::default()
            },
        });
        // Tick 1: estimator resets to unconverged prior inside the same interval.
        acc.record_tick(&TrailControlTickSnapshot {
            config: &cfg,
            ride_state: clean_ride,
            i_q_meas: DirectionalMotorCurrent::from_amps(10.0),
            observer: &ObserverOutput::default(),
            compensation: &TrailControlCompensationSnapshot::default(),
            experiments: &TrailExperimentsSnapshot {
                online_id: OnlineIdOutput {
                    rls_valid: false,
                    rls_k_a_est: 0.039,
                    ..OnlineIdOutput::default()
                },
                ..TrailExperimentsSnapshot::default()
            },
        });
        let snap = acc.take_snapshot(20_000, 2, 1, 0);
        assert!(
            !snap.experiments_valid_mask.contains(TRAIL_EXP_RLS_VALID),
            "mid-interval reset must clear TRAIL_EXP_RLS_VALID so unconverged prior is not labeled learned"
        );
        assert_f32_eq!(snap.rls_k_a_est, 0.039);

        // Explicit clear_online_id_validity immediately clears cached latest validity before next tick.
        acc.record_tick(&TrailControlTickSnapshot {
            config: &cfg,
            ride_state: clean_ride,
            i_q_meas: DirectionalMotorCurrent::from_amps(10.0),
            observer: &ObserverOutput::default(),
            compensation: &TrailControlCompensationSnapshot::default(),
            experiments: &TrailExperimentsSnapshot {
                online_id: OnlineIdOutput {
                    rls_valid: true,
                    rls_k_a_est: 0.059,
                    ..OnlineIdOutput::default()
                },
                ..TrailExperimentsSnapshot::default()
            },
        });
        // Second read on an empty interval preserves latest online-ID validity paired with cached k_a.
        let first_valid = acc.take_snapshot(25_000, 3, 2, 0);
        assert!(
            first_valid
                .experiments_valid_mask
                .contains(TRAIL_EXP_RLS_VALID)
        );
        assert_f32_eq!(first_valid.rls_k_a_est, 0.059);
        let second_empty = acc.take_snapshot(26_000, 3, 2, 0);
        assert_eq!(second_empty.interval_sample_count, 0);
        assert!(
            second_empty
                .experiments_valid_mask
                .contains(TRAIL_EXP_RLS_VALID)
        );
        assert_f32_eq!(second_empty.rls_k_a_est, 0.059);

        acc.clear_online_id_validity();
        let cleared = acc.take_snapshot(30_000, 3, 2, 0);
        assert!(!cleared.experiments_valid_mask.contains(TRAIL_EXP_RLS_VALID));
        assert_f32_eq!(cleared.rls_k_a_est, 0.0);
        assert_f32_eq!(cleared.learned_mass_kg, 0.0);
    }

    #[test]
    fn classify_observer_status_reports_exact_standby_pause_and_primed_reasons() {
        let ready = FloatOutBoyRideState::new(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
            FloatOutBoySetpointAdjustment::None,
            FloatOutBoyStopCondition::None,
        );
        let running = FloatOutBoyRideState::new(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
            FloatOutBoySetpointAdjustment::None,
            FloatOutBoyStopCondition::None,
        );
        assert_eq!(
            classify_observer_status(ready, &ObserverOutput::default()),
            TrailObserverStatus::StandbyReady
        );
        assert_eq!(
            classify_observer_status(
                ready.with_run_state(FloatOutBoyRunState::Startup),
                &ObserverOutput::default()
            ),
            TrailObserverStatus::StandbyStartup
        );
        assert_eq!(
            classify_observer_status(
                ready.with_run_state(FloatOutBoyRunState::Disabled),
                &ObserverOutput::default()
            ),
            TrailObserverStatus::StandbyDisabled
        );
        assert_eq!(
            classify_observer_status(
                running.with_mode(FloatOutBoyMode::Flywheel),
                &ObserverOutput::default()
            ),
            TrailObserverStatus::PausedFlywheel
        );
        assert_eq!(
            classify_observer_status(
                running.with_darkride(FloatOutBoyDarkRideState::Active),
                &ObserverOutput::default()
            ),
            TrailObserverStatus::PausedDarkRide
        );
        assert_eq!(
            classify_observer_status(
                running.with_setpoint_adjustment(FloatOutBoySetpointAdjustment::ReverseStop),
                &ObserverOutput::default()
            ),
            TrailObserverStatus::PausedReverseStop
        );
        assert_eq!(
            classify_observer_status(
                running,
                &ObserverOutput {
                    prime_state: ObserverPrimeState::WheelslipReset,
                    ..ObserverOutput::default()
                }
            ),
            TrailObserverStatus::PausedWheelslip
        );
        assert_eq!(
            classify_observer_status(
                running,
                &ObserverOutput {
                    prime_state: ObserverPrimeState::PrimingFirstTick,
                    ..ObserverOutput::default()
                }
            ),
            TrailObserverStatus::PrimingFirstTick
        );
        assert_eq!(
            classify_observer_status(
                running,
                &ObserverOutput {
                    prime_state: ObserverPrimeState::Primed,
                    ..ObserverOutput::default()
                }
            ),
            TrailObserverStatus::PrimedActive
        );
        assert_eq!(
            classify_observer_status(
                running,
                &ObserverOutput {
                    prime_state: ObserverPrimeState::InvalidInputs,
                    ..ObserverOutput::default()
                }
            ),
            TrailObserverStatus::InvalidInputs
        );
    }

    #[test]
    fn contact_valid_bit_reflects_latest_tick_and_retains_on_empty_poll() {
        let mut acc = TrailTelemetryAccumulator::new();
        let cfg = TrailConfigV1::DEFAULT;
        let clean_ride = FloatOutBoyRideState::new(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
            FloatOutBoySetpointAdjustment::None,
            FloatOutBoyStopCondition::None,
        );
        acc.record_tick(&TrailControlTickSnapshot {
            config: &cfg,
            ride_state: clean_ride,
            i_q_meas: DirectionalMotorCurrent::ZERO,
            observer: &ObserverOutput::default(),
            compensation: &TrailControlCompensationSnapshot::default(),
            experiments: &TrailExperimentsSnapshot {
                contact_valid: true,
                ..TrailExperimentsSnapshot::default()
            },
        });
        acc.record_tick(&TrailControlTickSnapshot {
            config: &cfg,
            ride_state: clean_ride,
            i_q_meas: DirectionalMotorCurrent::ZERO,
            observer: &ObserverOutput::default(),
            compensation: &TrailControlCompensationSnapshot::default(),
            experiments: &TrailExperimentsSnapshot {
                contact_valid: false,
                ..TrailExperimentsSnapshot::default()
            },
        });
        let mid_reset = acc.take_snapshot(10_000, 2, 1, 0);
        assert!(
            !mid_reset
                .experiments_valid_mask
                .contains(TRAIL_EXP_CONTACT_VALID),
            "mid-interval drop to contact_valid=false must clear CONTACT_VALID"
        );

        acc.record_tick(&TrailControlTickSnapshot {
            config: &cfg,
            ride_state: clean_ride,
            i_q_meas: DirectionalMotorCurrent::ZERO,
            observer: &ObserverOutput::default(),
            compensation: &TrailControlCompensationSnapshot::default(),
            experiments: &TrailExperimentsSnapshot {
                contact_valid: true,
                ..TrailExperimentsSnapshot::default()
            },
        });
        let valid_first = acc.take_snapshot(20_000, 3, 2, 0);
        assert!(
            valid_first
                .experiments_valid_mask
                .contains(TRAIL_EXP_CONTACT_VALID)
        );
        let empty_second = acc.take_snapshot(25_000, 3, 2, 0);
        assert_eq!(empty_second.interval_sample_count, 0);
        assert!(
            empty_second
                .experiments_valid_mask
                .contains(TRAIL_EXP_CONTACT_VALID)
        );
    }

    #[test]
    fn mid_interval_disengage_preserves_valid_imu_and_ahrs_samples_while_latched() {
        let mut acc = TrailTelemetryAccumulator::new();
        let cfg = TrailConfigV1::DEFAULT;
        let running = FloatOutBoyRideState::new(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
            FloatOutBoySetpointAdjustment::None,
            FloatOutBoyStopCondition::None,
        );
        let ready = running.with_run_state(FloatOutBoyRunState::Ready);

        acc.record_tick(&TrailControlTickSnapshot {
            config: &cfg,
            ride_state: running,
            i_q_meas: DirectionalMotorCurrent::ZERO,
            observer: &ObserverOutput::default(),
            compensation: &TrailControlCompensationSnapshot::default(),
            experiments: &TrailExperimentsSnapshot {
                imu: ImuExperimentsOutput {
                    valid: true,
                    curvature_valid: true,
                    accel_norm: AccelerationG::from_g(1.05),
                    f_z_world: Acceleration::from_meters_per_second_squared(10.2),
                    slip_imu_mps2: 0.42,
                    curvature_grad_rate: 0.18,
                    ..ImuExperimentsOutput::default()
                },
                ahrs: ShadowAhrsOutput {
                    valid: true,
                    pitch_aided: Angle::from_degrees(2.5),
                    roll_aided: Angle::from_degrees(-1.5),
                    pitch_unaided: Angle::from_degrees(3.5),
                    roll_unaided: Angle::from_degrees(-0.5),
                    ..ShadowAhrsOutput::default()
                },
                ..TrailExperimentsSnapshot::default()
            },
        });
        acc.record_tick(&TrailControlTickSnapshot {
            config: &cfg,
            ride_state: ready,
            i_q_meas: DirectionalMotorCurrent::ZERO,
            observer: &ObserverOutput::default(),
            compensation: &TrailControlCompensationSnapshot::default(),
            experiments: &TrailExperimentsSnapshot::default(),
        });

        let snap = acc.take_snapshot(20_000, 2, 1, 0);
        assert!(snap.experiments_valid_mask.contains(TRAIL_EXP_IMU_VALID));
        assert!(
            snap.experiments_valid_mask
                .contains(TRAIL_EXP_CURVATURE_VALID)
        );
        assert!(snap.experiments_valid_mask.contains(TRAIL_EXP_AHRS_VALID));
        assert_f32_eq!(snap.accel_norm_g, 1.05);
        assert_f32_eq!(snap.f_z_world_mps2, 10.2);
        assert_f32_eq!(snap.slip_imu_mps2, 0.42);
        assert_f32_eq!(snap.curvature_grad_rate, 0.18);
        assert_f32_eq!(snap.pitch_aided_deg, 2.5);
        assert!(snap.foc_duty_pred.is_nan());
    }
}
