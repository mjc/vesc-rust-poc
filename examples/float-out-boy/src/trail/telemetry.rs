//! Lock-free Trail Feel telemetry snapshot and interval peak/min event latch.

use crate::protocol::{
    FloatOutBoyDarkRideState, FloatOutBoyMode, FloatOutBoyRideState, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};
use crate::trail::{ObserverOutput, TrailConfigV1, TrailMode, trail_control_eligibility};
use vesc_protocol::trail_telemetry::{
    TRAIL_GATE_MODE_ELIGIBLE, TRAIL_GATE_MODE_ENABLED, TRAIL_GATE_NOT_REVERSE_STOP,
    TRAIL_GATE_OBSERVER_VALID, TRAIL_GATE_PROTECTION_OR_FAULT_PRESENT, TRAIL_GATE_RUNNING,
    TRAIL_GATE_SHADOW_ENABLED, TRAIL_GATE_TRAIL_FEEL_ACTIVE, TRAIL_GATE_UPRIGHT,
    TRAIL_LIMIT_CENTERING, TRAIL_LIMIT_PUSHBACK_DUTY, TRAIL_LIMIT_PUSHBACK_ERROR,
    TRAIL_LIMIT_PUSHBACK_SPEED, TRAIL_LIMIT_PUSHBACK_TEMP, TRAIL_LIMIT_PUSHBACK_VOLTAGE,
    TRAIL_LIMIT_WHEELSLIP, TRAIL_TELEMETRY_SCHEMA_VERSION, TrailTelemetryV1,
};

/// Compensation-stage diagnostic status reported alongside the observer output.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailControlCompensationSnapshot {
    /// Active applied `theta_load` offset in degrees.
    pub theta_load_active_deg: f32,
    /// Shadow-branch computed `theta_load` offset in degrees.
    pub theta_load_shadow_deg: f32,
    /// Active total board setpoint in degrees.
    pub setpoint_active_deg: f32,
    /// Shadow-branch total setpoint in degrees.
    pub setpoint_shadow_deg: f32,
    /// Active commanded PID current in Amps.
    pub i_cmd_active_a: f32,
    /// Shadow-branch commanded PID current in Amps.
    pub i_cmd_shadow_a: f32,
    /// Additional `TRAIL_LIMIT_*` bits set by compensation/protection guards.
    pub limit_flags: u32,
}

/// Complete single-tick state fed into [`TrailTelemetryAccumulator::record_tick`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailControlTickSnapshot {
    /// Active configuration snapshot.
    pub config: TrailConfigV1,
    /// Current ride state flags.
    pub ride_state: FloatOutBoyRideState,
    /// Current directional motor current (`A`).
    pub i_q_meas_a: f32,
    /// Output from [`crate::trail::LongitudinalLoadObserver::step`].
    pub observer: ObserverOutput,
    /// Setpoint / shadow delta snapshot.
    pub compensation: TrailControlCompensationSnapshot,
}

/// Build the unsigned 32-bit eligibility/gating mask for one control tick.
#[must_use]
pub const fn build_gate_mask(
    config: &TrailConfigV1,
    ride_state: FloatOutBoyRideState,
    observer_valid: bool,
) -> u32 {
    let mut mask = 0_u32;
    let mode_enabled = match config.mode {
        TrailMode::Disabled => false,
        TrailMode::ObserverOnly | TrailMode::TrailFeel => true,
    };
    if mode_enabled {
        mask |= TRAIL_GATE_MODE_ENABLED;
    }
    if match ride_state.run_state() {
        FloatOutBoyRunState::Running => true,
        FloatOutBoyRunState::Disabled
        | FloatOutBoyRunState::Startup
        | FloatOutBoyRunState::Ready => false,
    } {
        mask |= TRAIL_GATE_RUNNING;
    }
    if match ride_state.mode() {
        FloatOutBoyMode::Normal | FloatOutBoyMode::HandTest => true,
        FloatOutBoyMode::Flywheel => false,
    } {
        mask |= TRAIL_GATE_MODE_ELIGIBLE;
    }
    if match ride_state.darkride() {
        FloatOutBoyDarkRideState::Upright => true,
        FloatOutBoyDarkRideState::Active => false,
    } {
        mask |= TRAIL_GATE_UPRIGHT;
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
        mask |= TRAIL_GATE_NOT_REVERSE_STOP;
    }
    if observer_valid {
        mask |= TRAIL_GATE_OBSERVER_VALID;
    }
    if config.shadow_eval {
        mask |= TRAIL_GATE_SHADOW_ENABLED;
    }
    let trail_feel = match config.mode {
        TrailMode::TrailFeel => true,
        TrailMode::Disabled | TrailMode::ObserverOnly => false,
    };
    if trail_feel
        && trail_control_eligibility(ride_state).is_eligible()
        && match ride_state.run_state() {
            FloatOutBoyRunState::Running => true,
            FloatOutBoyRunState::Disabled
            | FloatOutBoyRunState::Startup
            | FloatOutBoyRunState::Ready => false,
        }
    {
        mask |= TRAIL_GATE_TRAIL_FEEL_ACTIVE;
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
        mask |= TRAIL_GATE_PROTECTION_OR_FAULT_PRESENT;
    }
    mask
}

/// Build the unsigned 32-bit limiter and protective event mask for one control tick.
#[must_use]
pub const fn build_limit_mask(
    ride_state: FloatOutBoyRideState,
    comp: &TrailControlCompensationSnapshot,
) -> u32 {
    let mut mask = 0_u32;
    if match ride_state.wheelslip() {
        FloatOutBoyWheelSlipState::Detected => true,
        FloatOutBoyWheelSlipState::None => false,
    } {
        mask |= TRAIL_LIMIT_WHEELSLIP;
    }
    mask |= match ride_state.setpoint_adjustment() {
        FloatOutBoySetpointAdjustment::None | FloatOutBoySetpointAdjustment::ReverseStop => 0,
        FloatOutBoySetpointAdjustment::Centering => TRAIL_LIMIT_CENTERING,
        FloatOutBoySetpointAdjustment::PushbackDuty => TRAIL_LIMIT_PUSHBACK_DUTY,
        FloatOutBoySetpointAdjustment::PushbackSpeed => TRAIL_LIMIT_PUSHBACK_SPEED,
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
        | FloatOutBoySetpointAdjustment::PushbackLowVoltage => TRAIL_LIMIT_PUSHBACK_VOLTAGE,
        FloatOutBoySetpointAdjustment::PushbackTemperature => TRAIL_LIMIT_PUSHBACK_TEMP,
        FloatOutBoySetpointAdjustment::PushbackError => TRAIL_LIMIT_PUSHBACK_ERROR,
    };
    mask | comp.limit_flags
}

/// Latest-tick state plus interval min/max/OR latches cleared whenever telemetry is read.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailTelemetryAccumulator {
    latest: TrailTelemetryV1,
    has_interval_samples: bool,
    interval_sample_count: u16,
    latched_gate_mask: u32,
    latched_limit_mask: u32,
    a_load_min_m_s2: f32,
    a_load_max_m_s2: f32,
    i_q_meas_min_a: f32,
    i_q_meas_max_a: f32,
    theta_load_peak_abs_deg: f32,
}

impl TrailTelemetryAccumulator {
    /// Construct a fresh zeroed accumulator.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            latest: TrailTelemetryV1 {
                schema_version: TRAIL_TELEMETRY_SCHEMA_VERSION,
                device_time_us: 0,
                imu_seq: 0,
                main_seq: 0,
                motor_sample_age_ms: 0,
                interval_sample_count: 0,
                mode: TrailMode::Disabled,
                observer_valid: false,
                ride_state_raw: 0,
                gate_mask: 0,
                limit_mask: 0,
                latched_gate_mask: 0,
                latched_limit_mask: 0,
                v_vesc_m_s: 0.0,
                gyro_axle_rad_s: 0.0,
                v_board_m_s: 0.0,
                i_q_meas_a: 0.0,
                a_meas_board_m_s2: 0.0,
                a_free_board_m_s2: 0.0,
                a_load_m_s2: 0.0,
                s_v: 0.0,
                theta_load_active_deg: 0.0,
                theta_load_shadow_deg: 0.0,
                setpoint_active_deg: 0.0,
                setpoint_shadow_deg: 0.0,
                i_cmd_active_a: 0.0,
                i_cmd_shadow_a: 0.0,
                a_load_min_m_s2: 0.0,
                a_load_max_m_s2: 0.0,
                i_q_meas_min_a: 0.0,
                i_q_meas_max_a: 0.0,
                theta_load_peak_abs_deg: 0.0,
            },
            has_interval_samples: false,
            interval_sample_count: 0,
            latched_gate_mask: 0,
            latched_limit_mask: 0,
            a_load_min_m_s2: 0.0,
            a_load_max_m_s2: 0.0,
            i_q_meas_min_a: 0.0,
            i_q_meas_max_a: 0.0,
            theta_load_peak_abs_deg: 0.0,
        }
    }

    /// Record one control tick and fold interval peaks/latches.
    pub fn record_tick(&mut self, tick: &TrailControlTickSnapshot) {
        let gate_mask = build_gate_mask(&tick.config, tick.ride_state, tick.observer.valid);
        let limit_mask = build_limit_mask(tick.ride_state, &tick.compensation);
        let ride_state_raw = u16::from(tick.ride_state.float_state_compat())
            | (u16::from(tick.ride_state.setpoint_adjustment_compat()) << 8);

        self.interval_sample_count = self.interval_sample_count.saturating_add(1);
        self.latched_gate_mask |= gate_mask;
        self.latched_limit_mask |= limit_mask;

        let a_load = tick.observer.a_load_m_s2;
        let i_q = tick.i_q_meas_a;
        let theta_abs = tick.compensation.theta_load_active_deg.abs();

        if self.has_interval_samples {
            self.a_load_min_m_s2 = self.a_load_min_m_s2.min(a_load);
            self.a_load_max_m_s2 = self.a_load_max_m_s2.max(a_load);
            self.i_q_meas_min_a = self.i_q_meas_min_a.min(i_q);
            self.i_q_meas_max_a = self.i_q_meas_max_a.max(i_q);
            self.theta_load_peak_abs_deg = self.theta_load_peak_abs_deg.max(theta_abs);
        } else {
            self.has_interval_samples = true;
            self.a_load_min_m_s2 = a_load;
            self.a_load_max_m_s2 = a_load;
            self.i_q_meas_min_a = i_q;
            self.i_q_meas_max_a = i_q;
            self.theta_load_peak_abs_deg = theta_abs;
        }

        self.latest = TrailTelemetryV1 {
            schema_version: TRAIL_TELEMETRY_SCHEMA_VERSION,
            device_time_us: self.latest.device_time_us,
            imu_seq: self.latest.imu_seq,
            main_seq: self.latest.main_seq,
            motor_sample_age_ms: self.latest.motor_sample_age_ms,
            interval_sample_count: self.interval_sample_count,
            mode: tick.config.mode,
            observer_valid: tick.observer.valid,
            ride_state_raw,
            gate_mask,
            limit_mask,
            latched_gate_mask: self.latched_gate_mask,
            latched_limit_mask: self.latched_limit_mask,
            v_vesc_m_s: tick.observer.r_raw_vesc_m_s,
            gyro_axle_rad_s: tick.observer.gyro_axle_rad_s,
            v_board_m_s: tick.observer.v_board_m_s,
            i_q_meas_a: i_q,
            a_meas_board_m_s2: tick.observer.a_meas_board_m_s2,
            a_free_board_m_s2: tick.observer.a_free_board_m_s2,
            a_load_m_s2: a_load,
            s_v: tick.observer.s_v,
            theta_load_active_deg: tick.compensation.theta_load_active_deg,
            theta_load_shadow_deg: tick.compensation.theta_load_shadow_deg,
            setpoint_active_deg: tick.compensation.setpoint_active_deg,
            setpoint_shadow_deg: tick.compensation.setpoint_shadow_deg,
            i_cmd_active_a: tick.compensation.i_cmd_active_a,
            i_cmd_shadow_a: tick.compensation.i_cmd_shadow_a,
            a_load_min_m_s2: self.a_load_min_m_s2,
            a_load_max_m_s2: self.a_load_max_m_s2,
            i_q_meas_min_a: self.i_q_meas_min_a,
            i_q_meas_max_a: self.i_q_meas_max_a,
            theta_load_peak_abs_deg: self.theta_load_peak_abs_deg,
        };
    }

    /// Snapshot the current interval summary and reset peak/min/latch accumulators.
    pub fn take_snapshot(
        &mut self,
        device_time_us: u64,
        imu_seq: u32,
        main_seq: u32,
        motor_sample_age_ms: u16,
    ) -> TrailTelemetryV1 {
        let out = TrailTelemetryV1 {
            device_time_us,
            imu_seq,
            main_seq,
            motor_sample_age_ms,
            interval_sample_count: self.interval_sample_count,
            latched_gate_mask: self.latched_gate_mask,
            latched_limit_mask: self.latched_limit_mask,
            a_load_min_m_s2: self.a_load_min_m_s2,
            a_load_max_m_s2: self.a_load_max_m_s2,
            i_q_meas_min_a: self.i_q_meas_min_a,
            i_q_meas_max_a: self.i_q_meas_max_a,
            theta_load_peak_abs_deg: self.theta_load_peak_abs_deg,
            ..self.latest
        };

        self.has_interval_samples = false;
        self.interval_sample_count = 0;
        self.latched_gate_mask = 0;
        self.latched_limit_mask = 0;
        self.a_load_min_m_s2 = 0.0;
        self.a_load_max_m_s2 = 0.0;
        self.i_q_meas_min_a = 0.0;
        self.i_q_meas_max_a = 0.0;
        self.theta_load_peak_abs_deg = 0.0;
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interval_latch_retains_transient_spike_and_resets_after_poll() {
        let mut acc = TrailTelemetryAccumulator::new();
        let cfg = TrailConfigV1 {
            mode: TrailMode::ObserverOnly,
            shadow_eval: true,
            ..TrailConfigV1::DEFAULT
        };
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
                config: cfg,
                ride_state: if is_spike { slip_ride } else { clean_ride },
                i_q_meas_a: if is_spike { 42.0 } else { 10.0 },
                observer: ObserverOutput {
                    valid: !is_spike,
                    a_load_m_s2: if is_spike { 3.5 } else { 0.4 },
                    ..ObserverOutput::default()
                },
                compensation: TrailControlCompensationSnapshot {
                    theta_load_active_deg: if is_spike { 2.75 } else { 0.3 },
                    ..TrailControlCompensationSnapshot::default()
                },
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
        assert_ne!(first.latched_limit_mask & TRAIL_LIMIT_WHEELSLIP, 0);
        assert_eq!(first.limit_mask & TRAIL_LIMIT_WHEELSLIP, 0);
        assert_ne!(
            first.latched_gate_mask & TRAIL_GATE_PROTECTION_OR_FAULT_PRESENT,
            0
        );

        let empty_next = acc.take_snapshot(102_000, 51, 26, 1);
        assert_eq!(empty_next.interval_sample_count, 0);
        assert_eq!(empty_next.latched_limit_mask, 0);
        assert_eq!(empty_next.latched_gate_mask, 0);
        assert_f32_eq!(empty_next.a_load_max_m_s2, 0.0);
    }
}
