//! Stock-firmware Layer-1 `I_q` drive ceiling guards for unloaded spin-up and confirmed freefall.
//!
//! When running on stock VESC firmware without custom `I_d` field-weakening hooks, capping forward
//! `I_q` drive demand through [`crate::trail::HardwareHeadroomInput::drive_cap_limit`] limits
//! unloaded wheel acceleration while preserving a calibrated pitch-recovery floor and full braking torque.

use crate::trail::experiments_imu::LongitudinalSlip;
use crate::trail::landing::DEFAULT_AIR_ACCEL_NORM_THRESH_G;
use crate::trail::physics::{BoardSpeed, GRAVITY_M_S2};
use crate::trail::{
    Acceleration, AccelerationG, Current, DirectionalMotorCurrent, LandingPhase, RpmPerSecond,
    TrailConfigV1, VescSeconds,
};
use float_out_boy_protocol::trail_telemetry::{
    TRAIL_LIMIT_AIRBORNE_IQ_CAP, TRAIL_LIMIT_SLIP_TC, TRAIL_LIMIT_UNLOADED_SPINUP_CAP,
    TrailLimitMask,
};

const SPINUP_MIN_DWELL_S: f32 = 0.08;
const SPINUP_ACCEL_CLEAR_ERPM_S: f32 = 7_000.0;
const SPINUP_ACCEL_CLEAR_DWELL_S: f32 = 0.06;
const SPINUP_REARM_COOLDOWN_S: f32 = 0.25;
const CAP_RELEASE_RAMP_S: f32 = 0.12;
const SPINUP_MAX_CONTIGUOUS_DT_S: f32 = 0.025;
const _: () = assert!(CAP_RELEASE_RAMP_S > 0.0);
const PITCH_RECOVERY_FLOOR_RATIO: f32 = 0.25;
const PITCH_RECOVERY_FLOOR_MIN_A: f32 = 10.0;
const PITCH_RECOVERY_FLOOR_MAX_A: f32 = 20.0;
const SLIP_TC_IMPACT_REJECT_MPS2: f32 = 1.35 * GRAVITY_M_S2;
const SLIP_TC_IMPACT_BLANK_S: f32 = 0.08;
const SLIP_TC_ENGAGE_DWELL_S: f32 = 0.03;
const SLIP_TC_MIN_HOLD_S: f32 = 0.06;
const SLIP_TC_CLEAR_RATIO: f32 = 0.60;
const SLIP_TC_CLEAR_DWELL_S: f32 = 0.06;
const SLIP_TC_PITCH_FLOOR_MIN_A: f32 = 15.0;
const SLIP_TC_TRAVEL_DIR_SPEED_M_S: f32 = 0.15;
const SLIP_TC_TRAVEL_DIR_HOLD_S: f32 = 0.50;

/// Validated non-negative finite forward-drive motor current ceiling in amperes.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct DriveCapLimit(f32);

impl DriveCapLimit {
    /// Construct a validated non-negative finite drive current ceiling in amperes.
    #[must_use]
    pub const fn try_new(amps: f32) -> Option<Self> {
        if amps.is_finite() && amps >= 0.0 {
            Some(Self(amps))
        } else {
            None
        }
    }

    /// Return the validated ceiling magnitude in amperes.
    #[must_use]
    pub const fn as_amps(self) -> f32 {
        self.0
    }

    /// Return the tighter of two drive current ceilings.
    #[must_use]
    pub const fn min(self, other: Self) -> Self {
        if self.0 <= other.0 { self } else { other }
    }
}

/// Single-tick runtime inputs for [`TrailUnloadedDriveGuard`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct SpinupGuardInput {
    /// Tick delta (`> 0.0 s`).
    pub dt: VescSeconds,
    /// True when `TrailMode::TrailFeel` is actively permitted in upright `Normal` mode.
    pub active: bool,
    /// True while stock wheelslip detection is active.
    pub wheelslip: bool,
    /// Smoothed motor acceleration (`ERPM/s`).
    pub motor_accel: RpmPerSecond,
    /// Current landing detector phase (`Grounded`, `InAir`, or `TouchdownBoost`).
    pub landing_phase: LandingPhase,
    /// Configured forward motor current maximum (positive magnitude).
    pub motor_current_max: Current,
    /// True when the longitudinal observer is primed and emitting valid `v_board` / `a_meas`.
    pub observer_valid: bool,
    /// Validated kinematics-aided longitudinal slip discrepancy, or `None` when unavailable.
    pub slip_imu: Option<LongitudinalSlip>,
    /// Minimum body-frame specific-force norm `||f_b||` across the tick interval (`None` if unlatched).
    pub accel_norm_min: Option<AccelerationG>,
    /// Peak world vertical specific force `f_z_world` across the tick interval.
    pub f_z_world_max: Acceleration,
    /// Gyro-compensated longitudinal board speed.
    pub v_board: BoardSpeed,
    /// Observer held direction indicator in `[-1.0, 1.0]` for near-stop braking rejection.
    pub held_dir: f32,
    /// Measured directional motor current.
    pub i_q_meas: DirectionalMotorCurrent,
}

/// Output of [`TrailUnloadedDriveGuard::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct UnloadedDriveGuardOutput {
    /// Active forward-drive motor current ceiling, or `None` when unconstrained.
    pub drive_cap_limit: Option<DriveCapLimit>,
    /// True while unloaded spin-up cap or its release ramp is constraining drive current.
    pub spinup_cap_active: bool,
    /// True while airborne cap or its release ramp is constraining drive current.
    pub airborne_cap_active: bool,
    /// True while `slip_imu` traction control or its release ramp is active.
    pub slip_tc_active: bool,
}

impl UnloadedDriveGuardOutput {
    /// True when optional feedforward should remain suppressed due to unloaded/airborne/slip capping.
    #[must_use]
    pub const fn suppress_ff(self) -> bool {
        self.drive_cap_limit.is_some() || self.slip_tc_active
    }

    /// Map active guard states into protocol telemetry `limit_mask` bits.
    #[must_use]
    pub const fn limit_flags(self) -> TrailLimitMask {
        let mut mask = TrailLimitMask::EMPTY;
        if self.spinup_cap_active {
            mask.insert(TRAIL_LIMIT_UNLOADED_SPINUP_CAP);
        }
        if self.airborne_cap_active {
            mask.insert(TRAIL_LIMIT_AIRBORNE_IQ_CAP);
        }
        if self.slip_tc_active {
            mask.insert(TRAIL_LIMIT_SLIP_TC);
        }
        mask
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum SpinupPhase {
    #[default]
    Idle,
    Capping {
        dwell_s: f32,
        accel_clear_s: Option<f32>,
    },
    Cooldown {
        remaining_s: f32,
    },
    WaitingWheelslipClear,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct ReleaseRamp {
    current_cap: Option<DriveCapLimit>,
}

impl ReleaseRamp {
    fn hold(&mut self, floor: DriveCapLimit) -> Option<DriveCapLimit> {
        self.current_cap = Some(floor);
        self.current_cap
    }

    fn release_step(
        &mut self,
        dt_s: f32,
        floor: DriveCapLimit,
        target_max_a: f32,
    ) -> Option<DriveCapLimit> {
        let floor_a = floor.as_amps();
        let prev = self.current_cap?.as_amps().max(floor_a);
        if target_max_a <= floor_a || prev >= target_max_a {
            self.current_cap = None;
            return None;
        }
        let step_dt = dt_s.min(SPINUP_MAX_CONTIGUOUS_DT_S);
        let step_a = ((target_max_a - floor_a) / CAP_RELEASE_RAMP_S) * step_dt;
        let next = prev + step_a;
        if next >= target_max_a {
            self.current_cap = None;
        } else {
            self.current_cap = DriveCapLimit::try_new(next);
        }
        self.current_cap
    }

    fn reset(&mut self) {
        self.current_cap = None;
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum SlipTcPhase {
    #[default]
    Idle,
    Arming {
        dwell_s: f32,
    },
    Active {
        hold_s: f32,
        clear_dwell_s: f32,
    },
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum LastTravelDirection {
    #[default]
    Unknown,
    Forward {
        hold_s: f32,
    },
    Reverse {
        hold_s: f32,
    },
}

impl LastTravelDirection {
    fn update(&mut self, observer_valid: bool, v_board: BoardSpeed, dt_s: f32) {
        if !observer_valid || !v_board.is_finite() {
            *self = Self::Unknown;
            return;
        }
        let v_mps = v_board.as_meters_per_second();
        if v_mps >= SLIP_TC_TRAVEL_DIR_SPEED_M_S {
            *self = Self::Forward {
                hold_s: SLIP_TC_TRAVEL_DIR_HOLD_S,
            };
        } else if v_mps <= -SLIP_TC_TRAVEL_DIR_SPEED_M_S {
            *self = Self::Reverse {
                hold_s: SLIP_TC_TRAVEL_DIR_HOLD_S,
            };
        } else if dt_s > 0.0 {
            *self = match *self {
                Self::Forward { hold_s } if hold_s > dt_s => Self::Forward {
                    hold_s: hold_s - dt_s,
                },
                Self::Reverse { hold_s } if hold_s > dt_s => Self::Reverse {
                    hold_s: hold_s - dt_s,
                },
                Self::Unknown | Self::Forward { .. } | Self::Reverse { .. } => Self::Unknown,
            };
        }
    }

    const fn sign(self) -> f32 {
        match self {
            Self::Unknown => 0.0,
            Self::Forward { .. } => 1.0,
            Self::Reverse { .. } => -1.0,
        }
    }
}

/// Stateful anti-chatter unloaded spin-up, confirmed-airborne, and `slip_imu` traction guard.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailUnloadedDriveGuard {
    spinup_phase: SpinupPhase,
    spinup_ramp: ReleaseRamp,
    airborne_ramp: ReleaseRamp,
    slip_tc_phase: SlipTcPhase,
    slip_tc_impact_blank_s: f32,
    slip_tc_ramp: ReleaseRamp,
    last_travel_dir: LastTravelDirection,
}

impl TrailUnloadedDriveGuard {
    /// Construct an idle guard instance.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            spinup_phase: SpinupPhase::Idle,
            spinup_ramp: ReleaseRamp { current_cap: None },
            airborne_ramp: ReleaseRamp { current_cap: None },
            slip_tc_phase: SlipTcPhase::Idle,
            slip_tc_impact_blank_s: 0.0,
            slip_tc_ramp: ReleaseRamp { current_cap: None },
            last_travel_dir: LastTravelDirection::Unknown,
        }
    }

    /// Clear all active caps, dwells, and cooldowns immediately.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Advance the guard state machine by one main-loop control tick.
    #[must_use]
    pub fn step(
        &mut self,
        config: &TrailConfigV1,
        input: SpinupGuardInput,
    ) -> UnloadedDriveGuardOutput {
        let max_a = input.motor_current_max.as_amps();
        if !input.active || !max_a.is_finite() || max_a <= 0.0 {
            self.reset();
            return UnloadedDriveGuardOutput::default();
        }
        let raw_dt = input.dt.as_seconds();
        let dt_s = if raw_dt.is_finite() && raw_dt > 0.0 {
            raw_dt
        } else {
            0.0
        };
        let Some(floor) = DriveCapLimit::try_new(pitch_recovery_floor(max_a)) else {
            self.reset();
            return UnloadedDriveGuardOutput::default();
        };
        let motor_accel = input.motor_accel.as_rpm_per_second();
        let low_accel = motor_accel.is_finite() && motor_accel.abs() < SPINUP_ACCEL_CLEAR_ERPM_S;

        let spinup_cap = if config.unloaded_spinup_cap_enable {
            self.step_spinup(dt_s, input.wheelslip, low_accel, floor, max_a)
        } else {
            self.spinup_phase = SpinupPhase::Idle;
            self.spinup_ramp.reset();
            None
        };

        let airborne_cap = if config.airborne_iq_cap_enable {
            self.step_airborne(
                dt_s,
                input.landing_phase == LandingPhase::InAir,
                floor,
                max_a,
            )
        } else {
            self.airborne_ramp.reset();
            None
        };

        let slip_cap = if config.slip_tc_enable {
            self.step_slip_tc(config, dt_s, &input, floor, max_a)
        } else {
            self.slip_tc_phase = SlipTcPhase::Idle;
            self.slip_tc_impact_blank_s = 0.0;
            self.slip_tc_ramp.reset();
            self.last_travel_dir = LastTravelDirection::Unknown;
            None
        };

        let drive_cap_limit = combine_caps(combine_caps(spinup_cap, airborne_cap), slip_cap);
        let spinup_cap_active = spinup_cap.is_some();
        let airborne_cap_active = airborne_cap.is_some();
        let slip_tc_active = slip_cap.is_some();

        UnloadedDriveGuardOutput {
            drive_cap_limit,
            spinup_cap_active,
            airborne_cap_active,
            slip_tc_active,
        }
    }

    fn step_spinup(
        &mut self,
        dt_s: f32,
        wheelslip: bool,
        low_accel: bool,
        floor: DriveCapLimit,
        max_a: f32,
    ) -> Option<DriveCapLimit> {
        let hold = match self.spinup_phase {
            SpinupPhase::Idle => {
                if wheelslip {
                    self.spinup_phase = SpinupPhase::Capping {
                        dwell_s: 0.0,
                        accel_clear_s: if low_accel { Some(0.0) } else { None },
                    };
                    true
                } else {
                    false
                }
            }
            SpinupPhase::Capping {
                mut dwell_s,
                mut accel_clear_s,
            } => {
                if dt_s > 0.0 && dt_s <= SPINUP_MAX_CONTIGUOUS_DT_S {
                    dwell_s += dt_s;
                    accel_clear_s = if low_accel {
                        Some(accel_clear_s.map_or(0.0, |elapsed_s| elapsed_s + dt_s))
                    } else {
                        None
                    };
                } else {
                    // Non-positive, non-finite, or unsampled-gap dt must re-arm clear dwell
                    // from 0 instead of preserving or crediting partial dwell.
                    accel_clear_s = if low_accel { Some(0.0) } else { None };
                }
                let accel_cleared =
                    accel_clear_s.is_some_and(|elapsed_s| elapsed_s >= SPINUP_ACCEL_CLEAR_DWELL_S);
                if dwell_s >= SPINUP_MIN_DWELL_S && (!wheelslip || accel_cleared) {
                    self.spinup_phase = SpinupPhase::Cooldown {
                        remaining_s: SPINUP_REARM_COOLDOWN_S,
                    };
                    // Start the release ramp from the held cap on dwell completion so a
                    // single tick cannot both satisfy accel-clear dwell and drop the cap.
                    accel_cleared && wheelslip
                } else {
                    self.spinup_phase = SpinupPhase::Capping {
                        dwell_s,
                        accel_clear_s,
                    };
                    true
                }
            }
            SpinupPhase::Cooldown { remaining_s } => {
                let next_remaining = remaining_s - dt_s;
                if wheelslip && !low_accel {
                    self.spinup_phase = SpinupPhase::Capping {
                        dwell_s: 0.0,
                        accel_clear_s: None,
                    };
                    true
                } else {
                    self.spinup_phase = if next_remaining <= 0.0 {
                        if wheelslip && low_accel {
                            SpinupPhase::WaitingWheelslipClear
                        } else {
                            SpinupPhase::Idle
                        }
                    } else {
                        SpinupPhase::Cooldown {
                            remaining_s: next_remaining,
                        }
                    };
                    false
                }
            }
            SpinupPhase::WaitingWheelslipClear => {
                if !wheelslip {
                    self.spinup_phase = SpinupPhase::Idle;
                    false
                } else if !low_accel {
                    self.spinup_phase = SpinupPhase::Capping {
                        dwell_s: 0.0,
                        accel_clear_s: None,
                    };
                    true
                } else {
                    false
                }
            }
        };
        if hold {
            self.spinup_ramp.hold(floor)
        } else {
            self.spinup_ramp.release_step(dt_s, floor, max_a)
        }
    }

    fn step_airborne(
        &mut self,
        dt_s: f32,
        in_air: bool,
        floor: DriveCapLimit,
        max_a: f32,
    ) -> Option<DriveCapLimit> {
        if in_air {
            self.airborne_ramp.hold(floor)
        } else {
            self.airborne_ramp.release_step(dt_s, floor, max_a)
        }
    }

    fn step_slip_tc(
        &mut self,
        config: &TrailConfigV1,
        dt_s: f32,
        input: &SpinupGuardInput,
        base_floor: DriveCapLimit,
        max_a: f32,
    ) -> Option<DriveCapLimit> {
        let contiguous = dt_s > 0.0 && dt_s <= SPINUP_MAX_CONTIGUOUS_DT_S;
        let step_dt = if contiguous { dt_s } else { 0.0 };

        let impact_shock = input.f_z_world_max.is_finite()
            && input.f_z_world_max.as_meters_per_second_squared() > SLIP_TC_IMPACT_REJECT_MPS2;
        if impact_shock {
            self.slip_tc_impact_blank_s = SLIP_TC_IMPACT_BLANK_S;
        } else if step_dt > 0.0 {
            self.slip_tc_impact_blank_s = (self.slip_tc_impact_blank_s - step_dt).max(0.0);
        }
        let impact_blanked = self.slip_tc_impact_blank_s > 0.0;

        self.last_travel_dir
            .update(input.observer_valid, input.v_board, step_dt);
        let reliable_dir = if input.held_dir.is_finite() && input.held_dir.abs() >= 0.5 {
            input.held_dir
        } else {
            self.last_travel_dir.sign()
        };
        let threshold = config.slip_tc_threshold_m_s2.clamp(0.3, 4.0);
        let clear_thresh = threshold * SLIP_TC_CLEAR_RATIO;
        let unloaded_freefall = input.landing_phase == LandingPhase::InAir
            || input.accel_norm_min.is_some_and(|norm| {
                !norm.is_finite() || norm.as_g() < DEFAULT_AIR_ACCEL_NORM_THRESH_G
            });
        let drive_spin = if input.observer_valid && !unloaded_freefall {
            input.slip_imu.and_then(|slip| {
                slip.drive_wheelspin_mps2(input.v_board, reliable_dir, input.i_q_meas)
            })
        } else {
            None
        };
        let above_trigger = !impact_blanked && drive_spin.is_some_and(|spin| spin >= threshold);
        // A missing or rejected slip estimate is unknown evidence. It must not
        // accrue the clean-ground dwell needed to release an active cap.
        let below_clear = !impact_blanked && drive_spin.is_some_and(|spin| spin <= clear_thresh);

        let slip_floor_a = base_floor
            .as_amps()
            .max(SLIP_TC_PITCH_FLOOR_MIN_A.min(max_a));
        let slip_floor = DriveCapLimit::try_new(slip_floor_a).unwrap_or(base_floor);

        let active_hold = match self.slip_tc_phase {
            SlipTcPhase::Idle => {
                if above_trigger {
                    self.slip_tc_phase = SlipTcPhase::Arming { dwell_s: step_dt };
                }
                false
            }
            SlipTcPhase::Arming { mut dwell_s } => {
                if above_trigger {
                    dwell_s = if contiguous { dwell_s + step_dt } else { 0.0 };
                    if dwell_s >= SLIP_TC_ENGAGE_DWELL_S {
                        self.slip_tc_phase = SlipTcPhase::Active {
                            hold_s: 0.0,
                            clear_dwell_s: 0.0,
                        };
                        true
                    } else {
                        self.slip_tc_phase = SlipTcPhase::Arming { dwell_s };
                        false
                    }
                } else {
                    self.slip_tc_phase = SlipTcPhase::Idle;
                    false
                }
            }
            SlipTcPhase::Active {
                mut hold_s,
                mut clear_dwell_s,
            } => {
                if contiguous {
                    hold_s += step_dt;
                    clear_dwell_s = if below_clear {
                        clear_dwell_s + step_dt
                    } else {
                        0.0
                    };
                } else {
                    clear_dwell_s = 0.0;
                }
                if hold_s >= SLIP_TC_MIN_HOLD_S && clear_dwell_s >= SLIP_TC_CLEAR_DWELL_S {
                    self.slip_tc_phase = SlipTcPhase::Idle;
                    false
                } else {
                    self.slip_tc_phase = SlipTcPhase::Active {
                        hold_s,
                        clear_dwell_s,
                    };
                    true
                }
            }
        };

        if active_hold {
            let excess =
                ((drive_spin.unwrap_or(0.0) - threshold).max(0.0) / threshold).clamp(0.0, 1.0);
            let derate_max = config.slip_tc_derate_max.clamp(0.0, 0.8);
            let derate_frac = derate_max * (0.5 + 0.5 * excess);
            let target_cap_a = (max_a * (1.0 - derate_frac)).max(slip_floor_a).min(max_a);
            let cap = DriveCapLimit::try_new(target_cap_a).unwrap_or(slip_floor);
            self.slip_tc_ramp.hold(cap)
        } else {
            self.slip_tc_ramp.release_step(dt_s, slip_floor, max_a)
        }
    }
}

const fn combine_caps(a: Option<DriveCapLimit>, b: Option<DriveCapLimit>) -> Option<DriveCapLimit> {
    match (a, b) {
        (Some(x), Some(y)) => Some(x.min(y)),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
    }
}

fn pitch_recovery_floor(motor_current_max_a: f32) -> f32 {
    let clamped = (motor_current_max_a * PITCH_RECOVERY_FLOOR_RATIO)
        .clamp(PITCH_RECOVERY_FLOOR_MIN_A, PITCH_RECOVERY_FLOOR_MAX_A);
    clamped.min(motor_current_max_a)
}

#[cfg(test)]
#[path = "spinup_guard_tests.rs"]
mod tests;
