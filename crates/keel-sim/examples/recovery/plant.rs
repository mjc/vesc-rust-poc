//! Package-independent 500 Hz 1 m linearized inverted-pendulum plant for sustained
//! riding recovery and matched-control ablations.
//!
//! Scripted external inputs (`ManeuverInput`) are strictly separate from closed-loop
//! plant state (`PlantState`) and per-run sensor/command delay lines.

use std::fmt;

use super::clock::{CommonClockRow, ControlDecision};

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
    /// Zero-regen electrical restriction (`0 A` braking/regen current in travel direction,
    /// `drive_limit_a` forward/reverse drive cap).
    ZeroRegen { drive_limit_a: f64 },
}

impl ElectricalModel {
    pub(crate) const fn phase_limit_a(self) -> f64 {
        match self {
            Self::Fixed { limit_a } | Self::DynamicPack { limit_a } => limit_a,
            Self::ZeroRegen { drive_limit_a } => drive_limit_a,
        }
    }

    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::Fixed { .. } => "fixed",
            Self::DynamicPack { .. } => "dynamic_pack",
            Self::ZeroRegen { .. } => "zero_regen",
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
            Self::ZeroRegen { .. } => {
                if wheel_speed_mps >= 0.0 {
                    (0.0, cap)
                } else {
                    (-cap, 0.0)
                }
            }
        }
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
            let mid = f64::midpoint(lo, hi);
            if feasible(mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }
}

/// Per-channel sensor delay, cadence jitter, validity, protection, and stall profile.
#[derive(Clone, Copy, Debug, PartialEq)]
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
    /// Optional protection-entry window `[start_tick, end_tick)` masking optional angles/current.
    pub(crate) protection_window: Option<(u32, u32)>,
    /// Optional stale-sample window `[start_tick, end_tick)` freezing observations and flagging invalid.
    pub(crate) stale_window: Option<(u32, u32)>,
    /// Optional sudden headroom drop `[start_tick, end_tick, reduced_cap_a]`.
    pub(crate) headroom_drop_window: Option<(u32, u32, f64)>,
}

impl SensorProfile {
    pub(crate) const fn matched(delay_ticks: usize) -> Self {
        Self {
            imu_delay_ticks: delay_ticks,
            encoder_delay_ticks: delay_ticks,
            current_delay_ticks: delay_ticks,
            jitter_cadence: false,
            stall_window: None,
            protection_window: None,
            stale_window: None,
            headroom_drop_window: None,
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

    pub(crate) const fn is_protection_active(self, tick: u32) -> bool {
        match self.protection_window {
            Some((start, end)) => tick >= start && tick < end,
            None => false,
        }
    }

    pub(crate) const fn is_stale(self, tick: u32) -> bool {
        match self.stale_window {
            Some((start, end)) => tick >= start && tick < end,
            None => false,
        }
    }

    pub(crate) const fn headroom_cap_override(self, tick: u32) -> Option<f64> {
        match self.headroom_drop_window {
            Some((start, end, cap_a)) if tick >= start && tick < end => Some(cap_a),
            _ => None,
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

/// Physical plant perturbations relative to the controller's assumed nominal model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct PlantPerturbation {
    /// Multiplier on physical wheel radius (`1.0` = nominal `0.1325 m`).
    pub(crate) radius_scale: f64,
    /// Multiplier on physical motor torque constant (`1.0` = nominal `0.62775 Nm/A`).
    pub(crate) kt_scale: f64,
    /// Aerodynamic drag coefficient (`a_aero = c_aero * v * |v|`, in `m^-1`).
    pub(crate) aero_drag_inv_m: f64,
}

impl PlantPerturbation {
    pub(crate) const NOMINAL: Self = Self {
        radius_scale: 1.0,
        kt_scale: 1.0,
        aero_drag_inv_m: 0.0,
    };
}

/// Terrain load and bump schedule for actuator-level path contribution tests.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum TerrainEvent {
    /// Single or double resisting impact pulse (e.g. 50 ms at 3.0 m/s^2).
    ImpactPulse {
        start: u32,
        duration: u32,
        resistance_mps2: f64,
        second_start: Option<u32>,
    },
    /// Sustained climb releasing over a smooth crest window (`crest_ticks`).
    Crest {
        climb_start: u32,
        crest_start: u32,
        crest_ticks: u32,
        climb_mps2: f64,
    },
    /// Smooth grade reversal from `from_mps2` to `to_mps2` over `transition_ticks`.
    GradeReversal {
        transition_start: u32,
        transition_ticks: u32,
        from_mps2: f64,
        to_mps2: f64,
    },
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
    /// Smooth cosine transition into sustained resisting/assisting grade (e.g. -1 m/s^2 downhill)
    /// with zero rider acceleration demand.
    SmoothGradeTransition {
        transition_start: u32,
        transition_ticks: u32,
        target_extra_resistance_mps2: f64,
    },
    /// Smooth cosine grade transition combined with a rider demand window (for downhill braking
    /// and genuinely accelerating descents).
    DownhillWithDemand {
        transition_start: u32,
        transition_ticks: u32,
        target_extra_resistance_mps2: f64,
        demand_start: u32,
        demand_end: u32,
        demand_mps2: f64,
    },
    /// Smooth braking ramp followed by a controlled transition to drive or coast.
    BrakeRelease {
        brake_start: u32,
        brake_ramp_ticks: u32,
        brake_demand_mps2: f64,
        release_start: u32,
        release_ramp_ticks: u32,
        release_target_mps2: f64,
        extra_resistance_mps2: f64,
        lateral_g: f64,
    },
    /// Horizontal carve maneuver (single direction or S-turn) under drive, coast, or braking,
    /// with optional slope and rough-surface pulses.
    CarveManeuver {
        carve_start: u32,
        carve_end: u32,
        lateral_g: f64,
        s_turn_switch_tick: Option<u32>,
        demand_mps2: f64,
        extra_resistance_mps2: f64,
        rough_pulse_mps2: f64,
    },
    /// Structured terrain impact, crest, or grade reversal at zero rider acceleration demand.
    Terrain(TerrainEvent),
}

fn cosine_ramp(tick: u32, start: u32, duration: u32) -> f64 {
    if tick < start {
        0.0
    } else if duration == 0 || tick - start >= duration {
        1.0
    } else {
        let frac = f64::from(tick - start) / f64::from(duration);
        0.5 * (1.0 - (std::f64::consts::PI * frac).cos())
    }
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
            StimulusProfile::SmoothGradeTransition {
                transition_start,
                transition_ticks,
                target_extra_resistance_mps2,
            } => {
                let extra = target_extra_resistance_mps2
                    * cosine_ramp(tick, transition_start, transition_ticks);
                ManeuverInput {
                    accel_demand_mps2: 0.0,
                    resistance_mps2: rolling + dir * extra,
                    lateral_g: 0.0,
                }
            }
            StimulusProfile::DownhillWithDemand {
                transition_start,
                transition_ticks,
                target_extra_resistance_mps2,
                demand_start,
                demand_end,
                demand_mps2,
            } => {
                let extra = target_extra_resistance_mps2
                    * cosine_ramp(tick, transition_start, transition_ticks);
                let in_demand = tick >= demand_start && tick < demand_end;
                ManeuverInput {
                    accel_demand_mps2: if in_demand { dir * demand_mps2 } else { 0.0 },
                    resistance_mps2: rolling + dir * extra,
                    lateral_g: 0.0,
                }
            }
            StimulusProfile::BrakeRelease {
                brake_start,
                brake_ramp_ticks,
                brake_demand_mps2,
                release_start,
                release_ramp_ticks,
                release_target_mps2,
                extra_resistance_mps2,
                lateral_g,
            } => {
                let demand = if tick < release_start {
                    brake_demand_mps2 * cosine_ramp(tick, brake_start, brake_ramp_ticks)
                } else {
                    let at_release = brake_demand_mps2
                        * cosine_ramp(release_start, brake_start, brake_ramp_ticks);
                    let frac = cosine_ramp(tick, release_start, release_ramp_ticks);
                    at_release + (release_target_mps2 - at_release) * frac
                };
                ManeuverInput {
                    accel_demand_mps2: dir * demand,
                    resistance_mps2: rolling + dir * extra_resistance_mps2,
                    lateral_g,
                }
            }
            StimulusProfile::CarveManeuver { .. } => self.eval_carve_input(tick, dir, rolling),
            StimulusProfile::Terrain(event) => Self::eval_terrain_input(event, tick, dir, rolling),
        }
    }

    fn eval_terrain_input(event: TerrainEvent, tick: u32, dir: f64, rolling: f64) -> ManeuverInput {
        let extra = match event {
            TerrainEvent::ImpactPulse {
                start,
                duration,
                resistance_mps2,
                second_start,
            } => {
                let first = tick >= start && tick < start + duration;
                let second = second_start.is_some_and(|s2| tick >= s2 && tick < s2 + duration);
                if first || second {
                    resistance_mps2
                } else {
                    0.0
                }
            }
            TerrainEvent::Crest {
                climb_start,
                crest_start,
                crest_ticks,
                climb_mps2,
            } => {
                if tick < climb_start {
                    0.0
                } else if tick < crest_start {
                    climb_mps2
                } else {
                    climb_mps2 * (1.0 - cosine_ramp(tick, crest_start, crest_ticks))
                }
            }
            TerrainEvent::GradeReversal {
                transition_start,
                transition_ticks,
                from_mps2,
                to_mps2,
            } => {
                let frac = cosine_ramp(tick, transition_start, transition_ticks);
                from_mps2 + (to_mps2 - from_mps2) * frac
            }
        };
        ManeuverInput {
            accel_demand_mps2: 0.0,
            resistance_mps2: rolling + dir * extra,
            lateral_g: 0.0,
        }
    }

    fn eval_carve_input(&self, tick: u32, dir: f64, rolling: f64) -> ManeuverInput {
        let StimulusProfile::CarveManeuver {
            carve_start,
            carve_end,
            lateral_g,
            s_turn_switch_tick,
            demand_mps2,
            extra_resistance_mps2,
            rough_pulse_mps2,
        } = self.profile
        else {
            return ManeuverInput {
                accel_demand_mps2: 0.0,
                resistance_mps2: rolling,
                lateral_g: 0.0,
            };
        };
        let in_carve = tick >= carve_start && tick < carve_end;
        let lat = if !in_carve {
            0.0
        } else if let Some(sw) = s_turn_switch_tick
            && tick >= sw
        {
            -lateral_g
        } else {
            lateral_g
        };
        let rough = if rough_pulse_mps2.abs() > 0.0 && (tick % 120) < 25 {
            rough_pulse_mps2
        } else {
            0.0
        };
        ManeuverInput {
            accel_demand_mps2: dir * demand_mps2,
            resistance_mps2: rolling + dir * (extra_resistance_mps2 + rough),
            lateral_g: lat,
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
    pub(crate) sample_valid: bool,
    pub(crate) protection_active: bool,
    pub(crate) imu_age_ms: f64,
    pub(crate) encoder_age_ms: f64,
    pub(crate) current_age_ms: f64,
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
    pub(crate) clock: CommonClockRow,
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
    /// Compute the commanded motor phase current (amps) and common-clock telemetry.
    fn step_with_telemetry(&mut self, obs: DelayedObservation) -> ControlDecision;
}

#[derive(Clone, Copy, Debug)]
struct RawSample {
    time_ms: f64,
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
    last_valid_obs: Option<DelayedObservation>,
    drive_gain: f64,
    aero_drag_inv_m: f64,
    time_ms: f64,
    saturated_ticks: u32,
    actuator_limited_ticks: u32,
}

impl PlantState {
    fn new(scenario: Scenario, perturbation: PlantPerturbation) -> Self {
        let speed_mps = scenario.direction.sign() * scenario.initial_speed_mps;
        let drive_gain = (KT_NM_PER_A * perturbation.kt_scale)
            / (scenario.mass_kg * RADIUS_M * perturbation.radius_scale);
        let init_input = scenario.scripted_input(0);
        let init_aero = perturbation.aero_drag_inv_m * speed_mps * speed_mps.abs();
        let cap = scenario.electrical.phase_limit_a();
        let init_iq = ((init_input.resistance_mps2 + init_aero) / drive_gain).clamp(-cap, cap);
        let initial_sample = RawSample {
            time_ms: 0.0,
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
            last_valid_obs: None,
            drive_gain,
            aero_drag_inv_m: perturbation.aero_drag_inv_m,
            time_ms: 0.0,
            saturated_ticks: 0,
            actuator_limited_ticks: 0,
        }
    }

    fn build_observation(
        &mut self,
        scenario: Scenario,
        tick: u32,
        dt_s: f64,
    ) -> DelayedObservation {
        let idx = (tick as usize) % SENSOR_HISTORY_LEN;
        let sample_at = |delay: usize| {
            let clamped = delay.min(SENSOR_HISTORY_LEN - 1);
            self.sensor_ring[(idx + SENSOR_HISTORY_LEN - clamped) % SENSOR_HISTORY_LEN]
        };
        let stalled = scenario.sensors.is_stalled(tick);
        let protection_active = scenario.sensors.is_protection_active(tick);
        let stale = scenario.sensors.is_stale(tick);

        let imu_s = sample_at(scenario.sensors.imu_delay_ticks);
        let enc_s = sample_at(scenario.sensors.encoder_delay_ticks);
        let iq_s = sample_at(scenario.sensors.current_delay_ticks);
        let (mut obs_min_a, mut obs_max_a) = scenario.electrical.bounds(enc_s.wheel_speed_mps);
        if let Some(cap) = scenario.sensors.headroom_cap_override(tick) {
            obs_min_a = obs_min_a.max(-cap);
            obs_max_a = obs_max_a.min(cap);
        }

        if stale && let Some(mut held) = self.last_valid_obs {
            held.dt_s = dt_s;
            held.sample_valid = false;
            held.protection_active = protection_active;
            held.stalled = stalled;
            held.i_min_a = obs_min_a;
            held.i_max_a = obs_max_a;
            held.imu_age_ms += dt_s * 1_000.0;
            held.encoder_age_ms += dt_s * 1_000.0;
            held.current_age_ms += dt_s * 1_000.0;
            self.last_valid_obs = Some(held);
            return held;
        }

        let obs = DelayedObservation {
            dt_s,
            pitch_rad: imu_s.pitch_rad,
            rate_rad_s: imu_s.rate_rad_s,
            wheel_speed_mps: enc_s.wheel_speed_mps,
            measured_iq_a: iq_s.measured_iq_a,
            lateral_g: imu_s.lateral_g,
            i_min_a: obs_min_a,
            i_max_a: obs_max_a,
            stalled,
            sample_valid: !stale,
            protection_active,
            imu_age_ms: (self.time_ms - imu_s.time_ms).max(0.0),
            encoder_age_ms: (self.time_ms - enc_s.time_ms).max(0.0),
            current_age_ms: (self.time_ms - iq_s.time_ms).max(0.0),
        };
        if !stale {
            self.last_valid_obs = Some(obs);
        }
        obs
    }

    fn build_clock_row(
        &self,
        tick: u32,
        obs: DelayedObservation,
        decision: ControlDecision,
        emitted_a: f64,
    ) -> CommonClockRow {
        let t = decision.telemetry;
        CommonClockRow {
            tick,
            time_ms: self.time_ms,
            dt_s: obs.dt_s,
            sample_valid: obs.sample_valid,
            protection_active: obs.protection_active,
            imu_age_ms: obs.imu_age_ms,
            encoder_age_ms: obs.encoder_age_ms,
            current_age_ms: obs.current_age_ms,
            base_reference_deg: t.base_reference_deg,
            requested_load_deg: t.requested_load_deg,
            requested_brake_deg: t.requested_brake_deg,
            requested_turn_deg: t.requested_turn_deg,
            combined_slew_angle_deg: t.combined_slew_angle_deg,
            measured_pitch_deg: self.pitch_rad.to_degrees(),
            measured_rate_deg_s: self.rate_rad_s.to_degrees(),
            feedback_raw_a: t.feedback_raw_a,
            feedback_filtered_a: t.feedback_filtered_a,
            net_optional_demand_a: t.net_optional_demand_a,
            directional_headroom_a: t.directional_headroom_a,
            allowed_min_a: obs.i_min_a,
            allowed_max_a: obs.i_max_a,
            granted_optional_a: t.granted_optional_a,
            final_command_a: emitted_a,
            measured_iq_a: obs.measured_iq_a,
            observer_residual_mps2: t.observer_residual_mps2,
            launch_guard_active: t.launch_guard_active,
            disposition: t.disposition,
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
        let obs = self.build_observation(scenario, tick, dt_s);
        let decision = controller.step_with_telemetry(obs);
        let raw_emitted = decision.command_a;
        let emitted_a = if raw_emitted.is_finite() {
            raw_emitted.clamp(obs.i_min_a, obs.i_max_a)
        } else {
            0.0
        };
        if (emitted_a - obs.i_min_a).abs() <= 0.05 || (obs.i_max_a - emitted_a).abs() <= 0.05 {
            self.saturated_ticks = self.saturated_ticks.saturating_add(1);
        }

        let pipe_idx = (tick as usize) % COMMAND_DELAY_TICKS;
        let delayed_cmd = self.command_pipe[pipe_idx];
        self.command_pipe[pipe_idx] = emitted_a;

        let alpha = 1.0 - (-dt_s / MOTOR_LAG_TAU_S).exp();
        let lagged_a = self.applied_a + alpha * (delayed_cmd - self.applied_a);
        let (mut act_min_a, mut act_max_a) = scenario.electrical.bounds(self.speed_mps);
        if let Some(cap) = scenario.sensors.headroom_cap_override(tick) {
            act_min_a = act_min_a.max(-cap);
            act_max_a = act_max_a.min(cap);
        }
        let next_applied_a = if obs.stalled {
            0.0
        } else {
            lagged_a.clamp(act_min_a, act_max_a)
        };
        if !obs.stalled && (next_applied_a - lagged_a).abs() > 1e-3 {
            self.actuator_limited_ticks = self.actuator_limited_ticks.saturating_add(1);
        }
        self.applied_a = next_applied_a;

        let aero_res = self.aero_drag_inv_m * self.speed_mps * self.speed_mps.abs();
        let total_resistance = input.resistance_mps2 + aero_res;
        let realized_accel_mps2 = self.drive_gain * self.applied_a - total_resistance;
        let pitch_accel_rad_s2 = GRAVITY_MPS2 * self.pitch_rad + realized_accel_mps2
            - input.accel_demand_mps2
            - scenario.damping_s_inv * self.rate_rad_s;

        self.rate_rad_s += pitch_accel_rad_s2 * dt_s;
        self.pitch_rad += self.rate_rad_s * dt_s;
        self.speed_mps += realized_accel_mps2 * dt_s;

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

        let clock = self.build_clock_row(tick, obs, decision, emitted_a);

        self.sensor_ring[idx] = RawSample {
            time_ms: self.time_ms,
            pitch_rad: self.pitch_rad,
            rate_rad_s: self.rate_rad_s,
            wheel_speed_mps: self.speed_mps,
            measured_iq_a: self.applied_a,
            lateral_g: input.lateral_g,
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
            clock,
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
    on_step: impl FnMut(StepRecord),
) -> RunSummary {
    run_isolated_with_perturbation(scenario, PlantPerturbation::NOMINAL, controller, on_step)
}

/// Run an isolated simulation with explicit plant parameter perturbations (`radius_scale`,
/// `kt_scale`, `aero_drag_inv_m`) while keeping the controller's assumed parameters separate.
pub(crate) fn run_isolated_with_perturbation<C: RecoveryController>(
    scenario: Scenario,
    perturbation: PlantPerturbation,
    controller: &mut C,
    mut on_step: impl FnMut(StepRecord),
) -> RunSummary {
    let mut state = PlantState::new(scenario, perturbation);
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
