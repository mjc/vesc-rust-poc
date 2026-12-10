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
        let below_clear = drive_spin.is_none_or(|spin| spin <= clear_thresh);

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
mod tests {
    use super::*;
    use crate::trail::{AngularVelocity, ObserverInput, Speed, TorqueConstant, VehicleSpeed};

    fn base_input() -> SpinupGuardInput {
        SpinupGuardInput {
            dt: VescSeconds::from_seconds(0.002),
            active: true,
            wheelslip: false,
            motor_accel: RpmPerSecond::ZERO,
            landing_phase: LandingPhase::Grounded,
            motor_current_max: Current::from_amps(60.0),
            observer_valid: true,
            slip_imu: Some(LongitudinalSlip::ZERO),
            accel_norm_min: Some(AccelerationG::ONE),
            f_z_world_max: Acceleration::STANDARD_GRAVITY,
            v_board: BoardSpeed::from_meters_per_second(2.0),
            held_dir: 1.0,
            i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(10.0)),
        }
    }

    #[test]
    fn disabled_or_ineligible_leaves_drive_uncapped() {
        let mut guard = TrailUnloadedDriveGuard::new();
        let out = guard.step(
            &TrailConfigV1::DEFAULT,
            SpinupGuardInput {
                wheelslip: true,
                landing_phase: LandingPhase::InAir,
                motor_accel: RpmPerSecond::from_rpm_per_second(20_000.0),
                ..base_input()
            },
        );
        assert!(out.drive_cap_limit.is_none());
        assert!(!out.spinup_cap_active);
        assert!(!out.airborne_cap_active);
        assert!(!out.suppress_ff());
        assert_eq!(out.limit_flags(), TrailLimitMask::EMPTY);
    }

    #[test]
    fn spinup_cap_engages_keeps_pitch_floor_releases_without_duty_clear_and_avoids_chatter() {
        let mut guard = TrailUnloadedDriveGuard::new();
        let cfg = TrailConfigV1 {
            unloaded_spinup_cap_enable: true,
            ..TrailConfigV1::DEFAULT
        };
        let mut input = SpinupGuardInput {
            wheelslip: true,
            motor_accel: RpmPerSecond::from_rpm_per_second(15_000.0),
            ..base_input()
        };

        // Initial ticks clamp forward drive to 25% of 60 A = 15 A pitch-recovery floor.
        for _ in 0..20 {
            let out = guard.step(&cfg, input);
            assert!(out.spinup_cap_active);
            assert!(out.suppress_ff());
            assert!((out.drive_cap_limit.expect("capped").as_amps() - 15.0).abs() < 1e-4);
            assert_eq!(out.limit_flags(), TRAIL_LIMIT_UNLOADED_SPINUP_CAP);
        }

        // Minimum 80 ms dwell holds even if acceleration drops briefly before min dwell completes.
        input.motor_accel = RpmPerSecond::from_rpm_per_second(1_500.0);
        let out_mid = guard.step(&cfg, input);
        assert!(out_mid.spinup_cap_active);
        assert!((out_mid.drive_cap_limit.expect("capped").as_amps() - 15.0).abs() < 1e-4);

        // Continue with low accel while wheelslip STILL remains true (simulating latched RAW_DUTY_CLEAR):
        // after min dwell + accel clear dwell, cap releases via smooth ramp into cooldown.
        for _ in 0..100 {
            let _ = guard.step(&cfg, input);
        }
        let released = guard.step(&cfg, input);
        assert!(released.drive_cap_limit.is_none());
        assert!(!released.spinup_cap_active);

        // Even over a full second later with wheelslip still latched at low accel, no chatter re-triggers.
        for _ in 0..500 {
            let steady = guard.step(&cfg, input);
            assert!(steady.drive_cap_limit.is_none());
            assert!(!steady.spinup_cap_active);
        }

        // Clearing wheelslip re-arms cleanly for the next traction-loss event.
        input.wheelslip = false;
        let _ = guard.step(&cfg, input);
        input.wheelslip = true;
        input.motor_accel = RpmPerSecond::from_rpm_per_second(12_000.0);
        let reengaged = guard.step(&cfg, input);
        assert!(reengaged.spinup_cap_active);
        assert!((reengaged.drive_cap_limit.expect("capped").as_amps() - 15.0).abs() < 1e-4);
    }

    #[test]
    fn airborne_cap_engages_during_in_air_and_ramps_open_on_touchdown() {
        let mut guard = TrailUnloadedDriveGuard::new();
        let cfg = TrailConfigV1 {
            airborne_iq_cap_enable: true,
            ..TrailConfigV1::DEFAULT
        };
        let mut input = SpinupGuardInput {
            landing_phase: LandingPhase::InAir,
            ..base_input()
        };

        let in_air = guard.step(&cfg, input);
        assert!(in_air.airborne_cap_active);
        assert!(!in_air.spinup_cap_active);
        assert!((in_air.drive_cap_limit.expect("capped").as_amps() - 15.0).abs() < 1e-4);
        assert_eq!(in_air.limit_flags(), TRAIL_LIMIT_AIRBORNE_IQ_CAP);

        // Touchdown begins smooth ramp open rather than jumping straight to uncapped on tick 1.
        input.landing_phase = LandingPhase::TouchdownBoost;
        let ramp_start = guard.step(&cfg, input);
        assert!(ramp_start.airborne_cap_active);
        let ramp_a = ramp_start.drive_cap_limit.expect("ramping").as_amps();
        assert!(ramp_a > 15.0 && ramp_a < 60.0);

        for _ in 0..80 {
            let _ = guard.step(&cfg, input);
        }
        let fully_open = guard.step(&cfg, input);
        assert!(!fully_open.airborne_cap_active);
        assert!(fully_open.drive_cap_limit.is_none());
    }

    #[test]
    fn ineligibility_resets_guard_immediately() {
        let mut guard = TrailUnloadedDriveGuard::new();
        let cfg = TrailConfigV1 {
            unloaded_spinup_cap_enable: true,
            ..TrailConfigV1::DEFAULT
        };
        let active = guard.step(
            &cfg,
            SpinupGuardInput {
                wheelslip: true,
                motor_accel: RpmPerSecond::from_rpm_per_second(15_000.0),
                ..base_input()
            },
        );
        assert!(active.spinup_cap_active);

        let cleared = guard.step(
            &cfg,
            SpinupGuardInput {
                active: false,
                wheelslip: true,
                motor_accel: RpmPerSecond::from_rpm_per_second(15_000.0),
                ..base_input()
            },
        );
        assert!(!cleared.spinup_cap_active);
        assert!(cleared.drive_cap_limit.is_none());

        for bad_max in [0.0, -10.0, f32::NAN] {
            let invalid = guard.step(
                &cfg,
                SpinupGuardInput {
                    wheelslip: true,
                    motor_accel: RpmPerSecond::from_rpm_per_second(15_000.0),
                    motor_current_max: Current::from_amps(bad_max),
                    ..base_input()
                },
            );
            assert!(invalid.drive_cap_limit.is_none());
            assert!(!invalid.spinup_cap_active);
            assert!(!invalid.suppress_ff());
        }
    }

    #[test]
    fn cap_rebases_when_recovery_floor_increases_during_hold_and_release() {
        let mut guard = TrailUnloadedDriveGuard::new();
        let cfg = TrailConfigV1 {
            airborne_iq_cap_enable: true,
            ..TrailConfigV1::DEFAULT
        };

        // Start in air with 40 A motor max -> 10 A floor.
        let low_floor = guard.step(
            &cfg,
            SpinupGuardInput {
                landing_phase: LandingPhase::InAir,
                motor_current_max: Current::from_amps(40.0),
                ..base_input()
            },
        );
        assert!((low_floor.drive_cap_limit.expect("capped").as_amps() - 10.0).abs() < 1e-4);

        // Motor max increases to 80 A -> 20 A floor while still holding in air.
        let raised_hold = guard.step(
            &cfg,
            SpinupGuardInput {
                landing_phase: LandingPhase::InAir,
                motor_current_max: Current::from_amps(80.0),
                ..base_input()
            },
        );
        assert!((raised_hold.drive_cap_limit.expect("capped").as_amps() - 20.0).abs() < 1e-4);

        // Reset at 10 A floor, then raise motor max on touchdown release so ramp rebases >= 20 A.
        guard.reset();
        let _ = guard.step(
            &cfg,
            SpinupGuardInput {
                landing_phase: LandingPhase::InAir,
                motor_current_max: Current::from_amps(40.0),
                ..base_input()
            },
        );
        let raised_release = guard.step(
            &cfg,
            SpinupGuardInput {
                landing_phase: LandingPhase::TouchdownBoost,
                motor_current_max: Current::from_amps(80.0),
                ..base_input()
            },
        );
        assert!(raised_release.airborne_cap_active);
        assert!(raised_release.drive_cap_limit.expect("ramping").as_amps() > 20.0);
    }

    #[test]
    fn stock_wheelslip_redetection_with_high_accel_during_cooldown_caps_immediately() {
        let mut guard = TrailUnloadedDriveGuard::new();
        let cfg = TrailConfigV1 {
            unloaded_spinup_cap_enable: true,
            ..TrailConfigV1::DEFAULT
        };

        // Trigger capping via stock wheelslip with high acceleration, hold for >= SPINUP_MIN_DWELL_S,
        // then clear stock wheelslip to enter Cooldown.
        for _ in 0..45 {
            let out = guard.step(
                &cfg,
                SpinupGuardInput {
                    wheelslip: true,
                    motor_accel: RpmPerSecond::from_rpm_per_second(20_000.0),
                    ..base_input()
                },
            );
            assert!(out.spinup_cap_active);
        }
        let release = guard.step(
            &cfg,
            SpinupGuardInput {
                wheelslip: false,
                motor_accel: RpmPerSecond::ZERO,
                ..base_input()
            },
        );
        assert!(release.drive_cap_limit.expect("ramping").as_amps() > 15.0);

        // Inside the 250 ms cooldown, re-detecting stock wheelslip with high acceleration must
        // immediately re-enter Capping and clamp to the pitch recovery floor (15 A) on that tick.
        let recapped = guard.step(
            &cfg,
            SpinupGuardInput {
                wheelslip: true,
                motor_accel: RpmPerSecond::from_rpm_per_second(20_000.0),
                ..base_input()
            },
        );
        assert!(recapped.spinup_cap_active);
        assert!((recapped.drive_cap_limit.expect("floored").as_amps() - 15.0).abs() < 1e-4);
    }

    #[test]
    fn overrun_with_low_accel_while_wheelslip_active_does_not_drop_spinup_cap() {
        let mut guard = TrailUnloadedDriveGuard::new();
        let cfg = TrailConfigV1 {
            unloaded_spinup_cap_enable: true,
            ..TrailConfigV1::DEFAULT
        };

        // Hold beyond min dwell with high acceleration so only accel-clear dwell gates release.
        for _ in 0..45 {
            let out = guard.step(
                &cfg,
                SpinupGuardInput {
                    wheelslip: true,
                    motor_accel: RpmPerSecond::from_rpm_per_second(20_000.0),
                    ..base_input()
                },
            );
            assert!(out.spinup_cap_active);
        }

        // A 120 ms overrun tick with low accel while wheelslip remains true must NOT satisfy the
        // 60 ms clear dwell or drop the 15 A floor.
        let overrun = guard.step(
            &cfg,
            SpinupGuardInput {
                dt: VescSeconds::from_seconds(0.120),
                wheelslip: true,
                motor_accel: RpmPerSecond::ZERO,
                ..base_input()
            },
        );
        assert!(overrun.spinup_cap_active);
        assert!((overrun.drive_cap_limit.expect("still floored").as_amps() - 15.0).abs() < 1e-4);

        // Require 60 ms (30 contiguous 2 ms ticks) of sustained low accel after the gap; on
        // completion, start releasing smoothly from the 15 A floor instead of jumping to uncapped.
        for _ in 0..29 {
            let still_holding = guard.step(
                &cfg,
                SpinupGuardInput {
                    wheelslip: true,
                    motor_accel: RpmPerSecond::ZERO,
                    ..base_input()
                },
            );
            assert!(
                (still_holding.drive_cap_limit.expect("holding").as_amps() - 15.0).abs() < 1e-4
            );
        }
        let dwell_complete = guard.step(
            &cfg,
            SpinupGuardInput {
                wheelslip: true,
                motor_accel: RpmPerSecond::ZERO,
                ..base_input()
            },
        );
        assert!(dwell_complete.spinup_cap_active);
        assert!(
            (dwell_complete
                .drive_cap_limit
                .expect("starts from floor")
                .as_amps()
                - 15.0)
                .abs()
                < 1e-4
        );

        let ramping = guard.step(
            &cfg,
            SpinupGuardInput {
                wheelslip: true,
                motor_accel: RpmPerSecond::ZERO,
                ..base_input()
            },
        );
        assert!(ramping.spinup_cap_active);
        let ramping_a = ramping.drive_cap_limit.expect("ramping open").as_amps();
        assert!(ramping_a > 15.0 && ramping_a < 60.0);
    }

    #[test]
    fn invalid_dt_rearms_partial_accel_clear_dwell() {
        let cfg = TrailConfigV1 {
            unloaded_spinup_cap_enable: true,
            ..TrailConfigV1::DEFAULT
        };
        for bad_dt in [0.0, -0.002, f32::NAN] {
            let mut guard = TrailUnloadedDriveGuard::new();
            for _ in 0..45 {
                let _ = guard.step(
                    &cfg,
                    SpinupGuardInput {
                        wheelslip: true,
                        motor_accel: RpmPerSecond::from_rpm_per_second(20_000.0),
                        ..base_input()
                    },
                );
            }
            // Arm low_accel and advance 29 contiguous 2 ms ticks (0.058 s accumulated).
            for _ in 0..30 {
                let hold = guard.step(
                    &cfg,
                    SpinupGuardInput {
                        wheelslip: true,
                        motor_accel: RpmPerSecond::ZERO,
                        ..base_input()
                    },
                );
                assert!((hold.drive_cap_limit.expect("holding").as_amps() - 15.0).abs() < 1e-4);
            }
            let _ = guard.step(
                &cfg,
                SpinupGuardInput {
                    dt: VescSeconds::from_seconds(bad_dt),
                    wheelslip: true,
                    motor_accel: RpmPerSecond::ZERO,
                    ..base_input()
                },
            );
            for _ in 0..2 {
                let next_valid = guard.step(
                    &cfg,
                    SpinupGuardInput {
                        dt: VescSeconds::from_seconds(0.002),
                        wheelslip: true,
                        motor_accel: RpmPerSecond::ZERO,
                        ..base_input()
                    },
                );
                assert!(
                    (next_valid
                        .drive_cap_limit
                        .expect("still holding after reset")
                        .as_amps()
                        - 15.0)
                        .abs()
                        < 1e-4,
                    "bad_dt={bad_dt:?} must re-arm partial dwell cleanly"
                );
            }
        }
    }

    #[test]
    fn slip_tc_engages_on_bidirectional_snow_slip_and_ramps_back_smoothly() {
        let mut guard = TrailUnloadedDriveGuard::new();
        let cfg = TrailConfigV1 {
            slip_tc_enable: true,
            slip_tc_threshold_m_s2: 0.9,
            slip_tc_derate_max: 0.5,
            ..TrailConfigV1::DEFAULT
        };

        // Dry pavement noise below threshold stays idle.
        for _ in 0..50 {
            let out = guard.step(
                &cfg,
                SpinupGuardInput {
                    slip_imu: LongitudinalSlip::try_new(-0.4),
                    motor_current_max: Current::from_amps(80.0),
                    ..base_input()
                },
            );
            assert!(!out.slip_tc_active);
            assert!(out.drive_cap_limit.is_none());
        }

        // Sustained loose-snow forward wheelspin (-1.35 m/s^2, negative sign like Run 5) engages after 30 ms.
        let mut engaged = UnloadedDriveGuardOutput::default();
        for _ in 0..20 {
            engaged = guard.step(
                &cfg,
                SpinupGuardInput {
                    slip_imu: LongitudinalSlip::try_new(-1.35),
                    motor_current_max: Current::from_amps(80.0),
                    ..base_input()
                },
            );
        }
        assert!(engaged.slip_tc_active);
        assert!(engaged.suppress_ff());
        assert!(engaged.limit_flags().contains(TRAIL_LIMIT_SLIP_TC));
        let cap_a = engaged
            .drive_cap_limit
            .expect("slip TC forward ceiling")
            .as_amps();
        assert!(
            (49.0..=51.0).contains(&cap_a),
            "expected ~50 A derate on 80 A max at 1.5x threshold, got {cap_a}"
        );
        assert!(cap_a >= 15.0);

        // Grip returns: holds for min-hold + clear-dwell, then ramps smoothly back to 80 A.
        let mut prev_cap = cap_a;
        let mut released = false;
        for _ in 0..160 {
            let out = guard.step(
                &cfg,
                SpinupGuardInput {
                    slip_imu: LongitudinalSlip::try_new(-0.1),
                    motor_current_max: Current::from_amps(80.0),
                    ..base_input()
                },
            );
            if let Some(cap) = out.drive_cap_limit {
                assert!(cap.as_amps() + 1e-4 >= prev_cap);
                prev_cap = cap.as_amps();
            } else {
                released = true;
                assert!(!out.slip_tc_active);
                break;
            }
        }
        assert!(released, "slip TC must release smoothly once grip returns");

        // Reverse motoring with reverse wheelspin (v < 0, i_q < 0, slip_imu > 0) also engages.
        let mut rev_engaged = UnloadedDriveGuardOutput::default();
        for _ in 0..20 {
            rev_engaged = guard.step(
                &cfg,
                SpinupGuardInput {
                    slip_imu: LongitudinalSlip::try_new(1.35),
                    v_board: BoardSpeed::from_meters_per_second(-2.0),
                    held_dir: -1.0,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(-10.0)),
                    motor_current_max: Current::from_amps(80.0),
                    ..base_input()
                },
            );
        }
        assert!(rev_engaged.slip_tc_active);
    }

    #[test]
    fn slip_tc_rejects_root_bogging_braking_skids_freefall_and_missing_slip() {
        let cfg = TrailConfigV1 {
            slip_tc_enable: true,
            slip_tc_threshold_m_s2: 0.9,
            slip_tc_derate_max: 0.5,
            ..TrailConfigV1::DEFAULT
        };

        // 1) Forward root/mud bogging (v > 0, i_q > 0, slip_imu > 0) must not cut drive.
        let mut guard = TrailUnloadedDriveGuard::new();
        for _ in 0..40 {
            let out = guard.step(
                &cfg,
                SpinupGuardInput {
                    slip_imu: LongitudinalSlip::try_new(2.5),
                    v_board: BoardSpeed::from_meters_per_second(3.0),
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(20.0)),
                    ..base_input()
                },
            );
            assert!(!out.slip_tc_active, "root bogging must not trigger slip TC");
        }

        // 2) Forward braking skid (v > 0, i_q < 0) must never trigger slip TC for either slip sign.
        for slip_val in [-2.5_f32, 2.5_f32] {
            let mut brake_guard = TrailUnloadedDriveGuard::new();
            for _ in 0..40 {
                let out = brake_guard.step(
                    &cfg,
                    SpinupGuardInput {
                        slip_imu: LongitudinalSlip::try_new(slip_val),
                        v_board: BoardSpeed::from_meters_per_second(3.0),
                        i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(-18.0)),
                        ..base_input()
                    },
                );
                assert!(
                    !out.slip_tc_active,
                    "braking skid (slip={slip_val}) must not trigger slip TC"
                );
            }
        }

        // 2b) Near-stop forward braking skid (v = +0.10 m/s or locked v = 0.0 with held_dir = +1.0,
        // i_q = -18 A, slip = +2.5 m/s^2) must NOT arm slip TC.
        for (v_low, held) in [(0.10_f32, 1.0_f32), (0.0_f32, 1.0_f32)] {
            let mut near_stop_guard = TrailUnloadedDriveGuard::new();
            for _ in 0..40 {
                let out = near_stop_guard.step(
                    &cfg,
                    SpinupGuardInput {
                        slip_imu: LongitudinalSlip::try_new(2.5),
                        v_board: BoardSpeed::from_meters_per_second(v_low),
                        held_dir: held,
                        i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(-18.0)),
                        ..base_input()
                    },
                );
                assert!(
                    !out.slip_tc_active,
                    "near-stop braking skid (v={v_low}, held_dir={held}) must not trigger slip TC"
                );
            }
        }

        // 3) Freefall takeoff (< 0.35 g) inhibits arming even before LandingPhase::InAir latches.
        let mut air_guard = TrailUnloadedDriveGuard::new();
        for _ in 0..40 {
            let out = air_guard.step(
                &cfg,
                SpinupGuardInput {
                    slip_imu: LongitudinalSlip::try_new(-2.5),
                    accel_norm_min: Some(AccelerationG::from_g(0.20)),
                    landing_phase: LandingPhase::Grounded,
                    ..base_input()
                },
            );
            assert!(
                !out.slip_tc_active,
                "unloaded freefall (< 0.35 g) must inhibit slip TC arming"
            );
        }

        // 4) Unavailable slip sample (None) stays idle.
        let mut none_guard = TrailUnloadedDriveGuard::new();
        for _ in 0..40 {
            let out = none_guard.step(
                &cfg,
                SpinupGuardInput {
                    slip_imu: None,
                    ..base_input()
                },
            );
            assert!(!out.slip_tc_active);
        }
    }

    #[test]
    fn slip_tc_rejects_moving_to_locked_wheel_braking_skid_through_observer() {
        let cfg = TrailConfigV1 {
            slip_tc_enable: true,
            slip_tc_threshold_m_s2: 0.9,
            slip_tc_derate_max: 0.5,
            ..TrailConfigV1::DEFAULT
        };
        let mut obs = crate::trail::LongitudinalLoadObserver::new();
        let mut locked_guard = TrailUnloadedDriveGuard::new();
        for step in 0..80 {
            let v = if step < 25 { 2.5 } else { 0.0 };
            let i_q = if step < 25 { 8.0 } else { -18.0 };
            let obs_out = obs.step(
                &cfg,
                ObserverInput {
                    dt: VescSeconds::from_seconds(0.002),
                    eligible: true,
                    wheelslip: false,
                    v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(v)),
                    gyro_axle: AngularVelocity::ZERO,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q)),
                    torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                    wheel_radius: crate::trail::WheelRadius::DEFAULT,
                },
            );
            if step >= 25 {
                assert!(obs_out.held_dir.abs() < 1e-4);
            }
            let out = locked_guard.step(
                &cfg,
                SpinupGuardInput {
                    observer_valid: obs_out.is_primed(),
                    slip_imu: LongitudinalSlip::try_new(if step < 25 { 0.0 } else { 2.5 }),
                    v_board: obs_out.v_board,
                    held_dir: obs_out.held_dir,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q)),
                    ..base_input()
                },
            );
            assert!(
                !out.slip_tc_active,
                "moving-to-locked braking skid at step={step} must not arm slip TC"
            );
        }
    }

    #[test]
    fn slip_tc_rejects_vertical_impact_shocks_and_preserves_pitch_floor() {
        let mut guard = TrailUnloadedDriveGuard::new();
        let cfg = TrailConfigV1 {
            slip_tc_enable: true,
            slip_tc_threshold_m_s2: 0.9,
            slip_tc_derate_max: 0.8,
            ..TrailConfigV1::DEFAULT
        };

        // Sidewalk crack impact (> 1.35 g) followed by 60 ms LPF slip tail must not false-trigger.
        let _ = guard.step(
            &cfg,
            SpinupGuardInput {
                slip_imu: LongitudinalSlip::try_new(-1.5),
                f_z_world_max: Acceleration::from_meters_per_second_squared(1.55 * GRAVITY_M_S2),
                motor_current_max: Current::from_amps(60.0),
                ..base_input()
            },
        );
        for _ in 0..30 {
            let out = guard.step(
                &cfg,
                SpinupGuardInput {
                    slip_imu: LongitudinalSlip::try_new(-1.4),
                    f_z_world_max: Acceleration::STANDARD_GRAVITY,
                    motor_current_max: Current::from_amps(60.0),
                    ..base_input()
                },
            );
            assert!(
                !out.slip_tc_active,
                "impact blanking window must block crack-shock false trigger"
            );
        }

        // Severe slip with 80% derate on a 60 A motor still preserves >= 15 A pitch-recovery floor.
        let mut severe = UnloadedDriveGuardOutput::default();
        for _ in 0..40 {
            severe = guard.step(
                &cfg,
                SpinupGuardInput {
                    slip_imu: LongitudinalSlip::try_new(-3.0),
                    f_z_world_max: Acceleration::STANDARD_GRAVITY,
                    motor_current_max: Current::from_amps(60.0),
                    ..base_input()
                },
            );
        }
        assert!(severe.slip_tc_active);
        let floor_cap = severe.drive_cap_limit.expect("active floor cap").as_amps();
        assert!(
            (floor_cap - 15.0).abs() < 1e-4,
            "expected 15 A pitch-recovery floor, got {floor_cap}"
        );
    }
}
