//! Package-independent 500 Hz 1 m linearized inverted-pendulum plant for sustained
//! riding recovery and matched-control ablations.
//!
//! Scripted external inputs (`ManeuverInput`) are strictly separate from closed-loop
//! plant state (`PlantState`) and per-run sensor/command delay lines.

use std::fmt;

/// Nominal fixed simulation step (`500 Hz`).
pub(crate) const NOMINAL_DT_S: f64 = 0.002;
/// Nominal Pint loaded rolling radius in metres.
pub(crate) const RADIUS_M: f64 = 0.1325;
/// Nominal Hypercore motor torque constant in N*m/A.
pub(crate) const KT_NM_PER_A: f64 = 0.62775;
/// Motor pole pairs for electrical angular speed calculation.
pub(crate) const POLE_PAIRS: f64 = 15.0;
/// Gravity in m/s^2 for the 1 m linearized inverted pendulum.
pub(crate) const GRAVITY_MPS2: f64 = 9.81;
/// Command transport delay in ticks (`6 ms` at 500 Hz).
pub(crate) const COMMAND_DELAY_TICKS: usize = 3;
/// First-order motor current lag time constant (`2 ms`).
pub(crate) const MOTOR_LAG_TAU_S: f64 = 0.002;
/// Envelope pitch exit angle in degrees.
pub(crate) const EXIT_ANGLE_DEG: f64 = 15.0;
/// Maximum sensor delay line depth in ticks (`16 ms` at 500 Hz).
const SENSOR_HISTORY_LEN: usize = 10;

/// Synthetic pack and motor electrical parameters for dynamic authority validation.
pub(crate) const PACK_OPEN_CIRCUIT_V: f64 = 60.0;
pub(crate) const PACK_RESISTANCE_OHM: f64 = 0.10;
pub(crate) const PACK_DISCHARGE_A: f64 = 22.0;
pub(crate) const PACK_REGEN_A: f64 = 20.0;
pub(crate) const MOTOR_PHASE_OHM: f64 = 0.04;
pub(crate) const MOTOR_FLUX_WB: f64 = 0.027;

/// Travel direction (+1 forward, -1 reverse).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Direction {
    Forward,
    Reverse,
}

impl Direction {
    pub(crate) const fn sign(self) -> f64 {
        match self {
            Self::Forward => 1.0,
            Self::Reverse => -1.0,
        }
    }

    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::Forward => "forward",
            Self::Reverse => "reverse",
        }
    }
}

/// Electrical current-limiting mode for a run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum ElectricalModel {
    /// Fixed symmetric phase current cap (`±limit_a`).
    Fixed { limit_a: f64 },
    /// Synthetic 60 V / 0.1 ohm pack power envelope (22 A discharge, 20 A regen)
    /// intersected with the symmetric phase cap (`±limit_a`).
    DynamicPack { limit_a: f64 },
}

impl ElectricalModel {
    pub(crate) const fn phase_limit_a(self) -> f64 {
        match self {
            Self::Fixed { limit_a } | Self::DynamicPack { limit_a } => limit_a,
        }
    }

    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::Fixed { .. } => "fixed",
            Self::DynamicPack { .. } => "dynamic_pack",
        }
    }

    /// Compute feasible signed phase current bounds `(i_min, i_max)` at `wheel_speed_mps`.
    pub(crate) fn bounds(self, wheel_speed_mps: f64) -> (f64, f64) {
        let cap = self.phase_limit_a();
        match self {
            Self::Fixed { .. } => (-cap, cap),
            Self::DynamicPack { .. } => {
                let hi = Self::feasible_magnitude(cap, wheel_speed_mps, 1.0);
                let lo = -Self::feasible_magnitude(cap, wheel_speed_mps, -1.0);
                (lo, hi)
            }
        }
    }

    /// Project a lagged motor current into the instantaneous electrical envelope.
    pub(crate) fn clamp_actuator(self, lagged_a: f64, wheel_speed_mps: f64) -> f64 {
        let (lo, hi) = self.bounds(wheel_speed_mps);
        lagged_a.clamp(lo, hi)
    }

    fn feasible_magnitude(cap: f64, wheel_speed_mps: f64, sign: f64) -> f64 {
        let emf = (wheel_speed_mps / RADIUS_M) * POLE_PAIRS * MOTOR_FLUX_WB * sign;
        let power = |amps: f64| 1.5 * (emf + MOTOR_PHASE_OHM * amps) * amps;
        let regen_limit =
            -PACK_REGEN_A * (PACK_OPEN_CIRCUIT_V + PACK_RESISTANCE_OHM * PACK_REGEN_A);
        let discharge_limit =
            PACK_DISCHARGE_A * (PACK_OPEN_CIRCUIT_V - PACK_RESISTANCE_OHM * PACK_DISCHARGE_A);
        let feasible = |amps: f64| {
            // Convex quadratic power curve can hit peak regen inside [0, amps].
            let peak_regen_a = (-emf / (2.0 * MOTOR_PHASE_OHM)).clamp(0.0, amps);
            power(peak_regen_a) >= regen_limit && power(amps) <= discharge_limit
        };
        if feasible(cap) {
            return cap;
        }
        let mut lo = 0.0_f64;
        let mut hi = cap;
        for _ in 0..24 {
            let mid = 0.5 * (lo + hi);
            if feasible(mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }
}

/// Per-channel sensor delay, cadence jitter, and motor stall configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct SensorProfile {
    /// IMU pitch and gyro delay in 2 ms ticks (e.g. 1 = 2 ms, 2 = 4 ms, 4 = 8 ms).
    pub(crate) imu_delay_ticks: usize,
    /// Wheel encoder delay in 2 ms ticks.
    pub(crate) encoder_delay_ticks: usize,
    /// Measured q-axis current delay in 2 ms ticks.
    pub(crate) current_delay_ticks: usize,
    /// Alternate 2.2 ms / 1.8 ms acquisition cadence jitter when true.
    pub(crate) jitter_cadence: bool,
    /// Optional motor stall / dropout window `[start_tick, end_tick)` forcing 0 A output.
    pub(crate) stall_window: Option<(u32, u32)>,
}

impl SensorProfile {
    pub(crate) const fn matched(delay_ticks: usize) -> Self {
        Self {
            imu_delay_ticks: delay_ticks,
            encoder_delay_ticks: delay_ticks,
            current_delay_ticks: delay_ticks,
            jitter_cadence: false,
            stall_window: None,
        }
    }

    pub(crate) const fn dt_s(self, tick: u32) -> f64 {
        if self.jitter_cadence {
            if tick.is_multiple_of(2) {
                NOMINAL_DT_S + 0.0002
            } else {
                NOMINAL_DT_S - 0.0002
            }
        } else {
            NOMINAL_DT_S
        }
    }

    pub(crate) const fn is_stalled(self, tick: u32) -> bool {
        match self.stall_window {
            Some((start, end)) => tick >= start && tick < end,
            None => false,
        }
    }
}

/// Scripted external inputs at a single tick (strictly separate from plant state).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct ManeuverInput {
    /// Desired along-track rider acceleration `a_demand` in m/s^2 (signed in world frame).
    pub(crate) accel_demand_mps2: f64,
    /// External resisting acceleration in m/s^2 (positive opposes +x travel).
    pub(crate) resistance_mps2: f64,
    /// Optional scripted lateral carve acceleration in g (for turn-path exercises).
    pub(crate) lateral_g: f64,
}

/// Scenario definition for the sustained-riding recovery experiment.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Scenario {
    pub(crate) name: &'static str,
    pub(crate) mass_kg: f64,
    pub(crate) initial_speed_mps: f64,
    pub(crate) rolling_resistance_mps2: f64,
    pub(crate) damping_s_inv: f64,
    pub(crate) direction: Direction,
    pub(crate) sensors: SensorProfile,
    pub(crate) electrical: ElectricalModel,
    pub(crate) duration_ticks: u32,
    pub(crate) profile: StimulusProfile,
}

/// Scripted time-varying stimulus schedule for a run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum StimulusProfile {
    /// Sustained acceleration or braking demand over `[start_tick, end_tick)` plus
    /// optional extra terrain resistance (e.g. descent `-1.0 m/s^2` or climb).
    SustainedDemand {
        start_tick: u32,
        end_tick: u32,
        demand_mps2: f64,
        extra_resistance_mps2: f64,
        lateral_g: f64,
    },
    /// Sustained riding with a mid-run resistance pulse and carve entry.
    SustainedRideWithPulse {
        pulse_start: u32,
        pulse_end: u32,
        pulse_resistance_mps2: f64,
        demand_start: u32,
        demand_end: u32,
        demand_mps2: f64,
        lateral_g: f64,
    },
}

impl Scenario {
    /// Reference 500 Hz 85 kg baseline at 7 m/s, 0.18 m/s^2 rolling resistance, ±60 A.
    pub(crate) const fn reference_base(
        name: &'static str,
        delay_ticks: usize,
        damping_s_inv: f64,
        profile: StimulusProfile,
    ) -> Self {
        Self {
            name,
            mass_kg: 85.0,
            initial_speed_mps: 7.0,
            rolling_resistance_mps2: 0.18,
            damping_s_inv,
            direction: Direction::Forward,
            sensors: SensorProfile::matched(delay_ticks),
            electrical: ElectricalModel::Fixed { limit_a: 60.0 },
            duration_ticks: 2000,
            profile,
        }
    }

    /// Synthetic heavy acceleration: 110 kg, 1.8 m/s^2 demand, 0.18 m/s^2 rolling resistance.
    pub(crate) const fn heavy_acceleration(
        delay_ticks: usize,
        damping_s_inv: f64,
        limit_a: f64,
    ) -> Self {
        Self {
            name: "heavy_accel_110kg",
            mass_kg: 110.0,
            initial_speed_mps: 7.0,
            rolling_resistance_mps2: 0.18,
            damping_s_inv,
            direction: Direction::Forward,
            sensors: SensorProfile::matched(delay_ticks),
            electrical: ElectricalModel::Fixed { limit_a },
            duration_ticks: 2000,
            profile: StimulusProfile::SustainedDemand {
                start_tick: 150,
                end_tick: 850,
                demand_mps2: 1.8,
                extra_resistance_mps2: 0.0,
                lateral_g: 0.0,
            },
        }
    }

    /// Synthetic braking on a descent: 85 kg, -1.6 m/s^2 demand, -1.0 m/s^2 resistance.
    pub(crate) const fn descent_braking(
        delay_ticks: usize,
        damping_s_inv: f64,
        limit_a: f64,
    ) -> Self {
        Self {
            name: "descent_brake",
            mass_kg: 85.0,
            initial_speed_mps: 7.0,
            rolling_resistance_mps2: 0.18,
            damping_s_inv,
            direction: Direction::Forward,
            sensors: SensorProfile::matched(delay_ticks),
            electrical: ElectricalModel::Fixed { limit_a },
            duration_ticks: 2000,
            profile: StimulusProfile::SustainedDemand {
                start_tick: 150,
                end_tick: 850,
                demand_mps2: -1.6,
                extra_resistance_mps2: -1.0,
                lateral_g: 0.0,
            },
        }
    }

    /// Evaluate scripted external inputs at `tick`, oriented along `self.direction`.
    pub(crate) fn scripted_input(&self, tick: u32) -> ManeuverInput {
        let dir = self.direction.sign();
        let rolling = dir * self.rolling_resistance_mps2;
        match self.profile {
            StimulusProfile::SustainedDemand {
                start_tick,
                end_tick,
                demand_mps2,
                extra_resistance_mps2,
                lateral_g,
            } => {
                let active = tick >= start_tick && tick < end_tick;
                ManeuverInput {
                    accel_demand_mps2: if active { dir * demand_mps2 } else { 0.0 },
                    resistance_mps2: rolling + dir * extra_resistance_mps2,
                    lateral_g: if active { lateral_g } else { 0.0 },
                }
            }
            StimulusProfile::SustainedRideWithPulse {
                pulse_start,
                pulse_end,
                pulse_resistance_mps2,
                demand_start,
                demand_end,
                demand_mps2,
                lateral_g,
            } => {
                let in_pulse = tick >= pulse_start && tick < pulse_end;
                let in_demand = tick >= demand_start && tick < demand_end;
                ManeuverInput {
                    accel_demand_mps2: if in_demand { dir * demand_mps2 } else { 0.0 },
                    resistance_mps2: rolling
                        + if in_pulse {
                            dir * pulse_resistance_mps2
                        } else {
                            0.0
                        },
                    lateral_g: if in_demand { lateral_g } else { 0.0 },
                }
            }
        }
    }
}

/// Delayed sensor reading presented to a controller.
#[derive(Clone, Copy, Debug)]
pub(crate) struct DelayedObservation {
    pub(crate) dt_s: f64,
    pub(crate) pitch_rad: f64,
    pub(crate) rate_rad_s: f64,
    pub(crate) wheel_speed_mps: f64,
    pub(crate) measured_iq_a: f64,
    pub(crate) lateral_g: f64,
    pub(crate) i_min_a: f64,
    pub(crate) i_max_a: f64,
    pub(crate) stalled: bool,
}

/// Reason a simulated run exited the linear recovery envelope.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ExitReason {
    AngleExceeded,
    NonFiniteState,
}

impl fmt::Display for ExitReason {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::AngleExceeded => f.write_str("angle_exceeded"),
            Self::NonFiniteState => f.write_str("non_finite"),
        }
    }
}

/// Per-tick trace row capturing scripted inputs, emitted current, realized motion,
/// active limits, and any exit.
#[derive(Clone, Copy, Debug)]
pub(crate) struct StepRecord {
    pub(crate) tick: u32,
    pub(crate) time_ms: f64,
    pub(crate) dt_s: f64,
    pub(crate) accel_demand_mps2: f64,
    pub(crate) resistance_mps2: f64,
    pub(crate) lateral_g: f64,
    pub(crate) emitted_current_a: f64,
    pub(crate) applied_current_a: f64,
    pub(crate) realized_accel_mps2: f64,
    pub(crate) speed_mps: f64,
    pub(crate) pitch_deg: f64,
    pub(crate) rate_deg_s: f64,
    pub(crate) limit_min_a: f64,
    pub(crate) limit_max_a: f64,
    pub(crate) exit: Option<ExitReason>,
}

/// Summary metrics for one isolated run.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RunSummary {
    pub(crate) ticks_run: u32,
    pub(crate) peak_pitch_deg: f64,
    pub(crate) peak_rate_deg_s: f64,
    pub(crate) peak_emitted_a: f64,
    pub(crate) peak_applied_a: f64,
    pub(crate) final_speed_mps: f64,
    pub(crate) final_pitch_deg: f64,
    pub(crate) saturated_ticks: u32,
    pub(crate) actuator_limited_ticks: u32,
    pub(crate) first_exit_tick: Option<u32>,
    pub(crate) first_exit_reason: Option<ExitReason>,
    pub(crate) settled: bool,
}

impl RunSummary {
    pub(crate) const fn completed(&self) -> bool {
        self.first_exit_reason.is_none()
    }
}

/// Controller trait implemented by baseline adapters and production Keel controllers.
pub(crate) trait RecoveryController {
    /// Compute the commanded motor phase current (amps) for one delayed observation.
    fn step(&mut self, obs: DelayedObservation) -> f64;
}

#[derive(Clone, Copy, Debug)]
struct RawSample {
    pitch_rad: f64,
    rate_rad_s: f64,
    wheel_speed_mps: f64,
    measured_iq_a: f64,
    lateral_g: f64,
}

struct PlantState {
    speed_mps: f64,
    pitch_rad: f64,
    rate_rad_s: f64,
    applied_a: f64,
    command_pipe: [f64; COMMAND_DELAY_TICKS],
    sensor_ring: [RawSample; SENSOR_HISTORY_LEN],
    drive_gain: f64,
    time_ms: f64,
    saturated_ticks: u32,
    actuator_limited_ticks: u32,
}

impl PlantState {
    fn new(scenario: Scenario) -> Self {
        let speed_mps = scenario.direction.sign() * scenario.initial_speed_mps;
        let drive_gain = KT_NM_PER_A / (scenario.mass_kg * RADIUS_M);
        let init_input = scenario.scripted_input(0);
        let cap = scenario.electrical.phase_limit_a();
        let init_iq = (init_input.resistance_mps2 / drive_gain).clamp(-cap, cap);
        let initial_sample = RawSample {
            pitch_rad: 0.0,
            rate_rad_s: 0.0,
            wheel_speed_mps: speed_mps,
            measured_iq_a: init_iq,
            lateral_g: 0.0,
        };
        Self {
            speed_mps,
            pitch_rad: 0.0,
            rate_rad_s: 0.0,
            applied_a: init_iq,
            command_pipe: [init_iq; COMMAND_DELAY_TICKS],
            sensor_ring: [initial_sample; SENSOR_HISTORY_LEN],
            drive_gain,
            time_ms: 0.0,
            saturated_ticks: 0,
            actuator_limited_ticks: 0,
        }
    }

    fn advance<C: RecoveryController>(
        &mut self,
        scenario: Scenario,
        tick: u32,
        controller: &mut C,
    ) -> StepRecord {
        let dt_s = scenario.sensors.dt_s(tick);
        let input = scenario.scripted_input(tick);
        let idx = (tick as usize) % SENSOR_HISTORY_LEN;
        let sample_at = |delay: usize| {
            let clamped = delay.min(SENSOR_HISTORY_LEN - 1);
            self.sensor_ring[(idx + SENSOR_HISTORY_LEN - clamped) % SENSOR_HISTORY_LEN]
        };

        let imu_s = sample_at(scenario.sensors.imu_delay_ticks);
        let enc_s = sample_at(scenario.sensors.encoder_delay_ticks);
        let iq_s = sample_at(scenario.sensors.current_delay_ticks);
        let stalled = scenario.sensors.is_stalled(tick);
        let (obs_min_a, obs_max_a) = scenario.electrical.bounds(enc_s.wheel_speed_mps);

        let raw_emitted = controller.step(DelayedObservation {
            dt_s,
            pitch_rad: imu_s.pitch_rad,
            rate_rad_s: imu_s.rate_rad_s,
            wheel_speed_mps: enc_s.wheel_speed_mps,
            measured_iq_a: iq_s.measured_iq_a,
            lateral_g: imu_s.lateral_g,
            i_min_a: obs_min_a,
            i_max_a: obs_max_a,
            stalled,
        });
        let emitted_a = if raw_emitted.is_finite() {
            raw_emitted.clamp(obs_min_a, obs_max_a)
        } else {
            0.0
        };
        if (emitted_a - obs_min_a).abs() <= 0.05 || (obs_max_a - emitted_a).abs() <= 0.05 {
            self.saturated_ticks = self.saturated_ticks.saturating_add(1);
        }

        let pipe_idx = (tick as usize) % COMMAND_DELAY_TICKS;
        let delayed_cmd = self.command_pipe[pipe_idx];
        self.command_pipe[pipe_idx] = emitted_a;

        let alpha = 1.0 - (-dt_s / MOTOR_LAG_TAU_S).exp();
        let lagged_a = self.applied_a + alpha * (delayed_cmd - self.applied_a);
        let (act_min_a, act_max_a) = scenario.electrical.bounds(self.speed_mps);
        let next_applied_a = if stalled {
            0.0
        } else {
            scenario.electrical.clamp_actuator(lagged_a, self.speed_mps)
        };
        if !stalled && (next_applied_a - lagged_a).abs() > 1e-3 {
            self.actuator_limited_ticks = self.actuator_limited_ticks.saturating_add(1);
        }
        self.applied_a = next_applied_a;

        let realized_accel_mps2 = self.drive_gain * self.applied_a - input.resistance_mps2;
        let pitch_accel_rad_s2 = GRAVITY_MPS2 * self.pitch_rad + realized_accel_mps2
            - input.accel_demand_mps2
            - scenario.damping_s_inv * self.rate_rad_s;

        self.rate_rad_s += pitch_accel_rad_s2 * dt_s;
        self.pitch_rad += self.rate_rad_s * dt_s;
        self.speed_mps += realized_accel_mps2 * dt_s;

        self.sensor_ring[idx] = RawSample {
            pitch_rad: self.pitch_rad,
            rate_rad_s: self.rate_rad_s,
            wheel_speed_mps: self.speed_mps,
            measured_iq_a: self.applied_a,
            lateral_g: input.lateral_g,
        };

        let pitch_deg = self.pitch_rad.to_degrees();
        let rate_deg_s = self.rate_rad_s.to_degrees();
        let exit = if !(self.pitch_rad.is_finite()
            && self.rate_rad_s.is_finite()
            && self.speed_mps.is_finite()
            && raw_emitted.is_finite())
        {
            Some(ExitReason::NonFiniteState)
        } else if pitch_deg.abs() > EXIT_ANGLE_DEG {
            Some(ExitReason::AngleExceeded)
        } else {
            None
        };

        let record = StepRecord {
            tick,
            time_ms: self.time_ms,
            dt_s,
            accel_demand_mps2: input.accel_demand_mps2,
            resistance_mps2: input.resistance_mps2,
            lateral_g: input.lateral_g,
            emitted_current_a: emitted_a,
            applied_current_a: self.applied_a,
            realized_accel_mps2,
            speed_mps: self.speed_mps,
            pitch_deg,
            rate_deg_s,
            limit_min_a: act_min_a,
            limit_max_a: act_max_a,
            exit,
        };
        self.time_ms += dt_s * 1_000.0;
        record
    }
}

/// Run a single completely isolated simulation with dedicated plant, delay lines,
/// and controller state.
pub(crate) fn run_isolated<C: RecoveryController>(
    scenario: Scenario,
    controller: &mut C,
    mut on_step: impl FnMut(StepRecord),
) -> RunSummary {
    let mut state = PlantState::new(scenario);
    let mut peak_pitch_deg = 0.0_f64;
    let mut peak_rate_deg_s = 0.0_f64;
    let mut peak_emitted_a = 0.0_f64;
    let mut peak_applied_a = 0.0_f64;
    let mut first_exit_tick = None;
    let mut first_exit_reason = None;
    let mut ticks_run = 0_u32;
    let mut quiet_tail_ticks = 0_u32;

    for tick in 0..scenario.duration_ticks {
        let record = state.advance(scenario, tick, controller);
        peak_pitch_deg = peak_pitch_deg.max(record.pitch_deg.abs());
        peak_rate_deg_s = peak_rate_deg_s.max(record.rate_deg_s.abs());
        peak_emitted_a = peak_emitted_a.max(record.emitted_current_a.abs());
        peak_applied_a = peak_applied_a.max(record.applied_current_a.abs());
        ticks_run = tick.saturating_add(1);

        if record.pitch_deg.abs() <= 1.0 && record.rate_deg_s.abs() <= 5.0 {
            quiet_tail_ticks = quiet_tail_ticks.saturating_add(1);
        } else {
            quiet_tail_ticks = 0;
        }

        on_step(record);

        if let Some(reason) = record.exit {
            first_exit_tick = Some(tick);
            first_exit_reason = Some(reason);
            break;
        }
    }

    RunSummary {
        ticks_run,
        peak_pitch_deg,
        peak_rate_deg_s,
        peak_emitted_a,
        peak_applied_a,
        final_speed_mps: state.speed_mps,
        final_pitch_deg: state.pitch_rad.to_degrees(),
        saturated_ticks: state.saturated_ticks,
        actuator_limited_ticks: state.actuator_limited_ticks,
        first_exit_tick,
        first_exit_reason,
        settled: first_exit_reason.is_none() && quiet_tail_ticks >= 125,
    }
}
