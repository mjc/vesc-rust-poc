//! Host-only checkpoint schema. Firmware keeps its typed units and no serde dependency.
use std::fmt;

use super::contact::{
    AhrsHoldState, DriveAlignState, EpisodeState, PrimeState, RBaseState, TrailContactObserver,
    TrailContactTelemetryAccumulator,
};
use super::landing::{
    DEFAULT_LANDING_BOOST_DELTA_R, LandingPhase, LandingState, TrailLandingDetector,
};
use super::math::{BoardSpeed, TravelDirection, WorldAccelMps2};
use super::{Acceleration, AccelerationG, Ratio, Speed, WheelRadius};
use serde::{Deserialize, Serialize};

const MAX_DIR_FLIP_DWELL_S: f32 = 0.020;
const MAX_R_BASE_AGE_CLAMP_S: f32 = 10.0;
const MAX_CLEAN_GROUNDED_DWELL_S: f32 = 1.0;
const SOFT_GROUND_RECOVER_DWELL_S: f32 = 0.15;
const MAX_INVALID_AIR_HOLD_S: f32 = 0.25;
const EPISODE_GE_80MS_S: f32 = 0.080;
const EPISODE_GAP_MERGE_S: f32 = 0.200;

/// Failure while validating or restoring an [`ObserverState`] or replay checkpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CheckpointError {
    /// A floating-point checkpoint field was `NaN` or infinite.
    NonFiniteField {
        /// Field name that failed validation.
        field: &'static str,
    },
    /// A non-negative checkpoint field was negative.
    NegativeField {
        /// Field name that failed validation.
        field: &'static str,
    },
    /// A bounded checkpoint field fell outside its valid domain.
    OutOfRange {
        /// Field name that failed validation.
        field: &'static str,
    },
    /// Wheel radius was outside `WheelRadius::MIN_M..=WheelRadius::MAX_M` or non-finite.
    InvalidWheelRadius,
    /// Checkpoint schema version is unsupported.
    UnsupportedVersion(u8),
    /// Cross-field state, phase, counter, or timestamp fields were incoherent.
    IncoherentState {
        /// Human-readable reason describing the incoherence.
        reason: &'static str,
    },
    /// Saved checkpoint geometry did not match the replay geometry.
    GeometryMismatch,
}

impl fmt::Display for CheckpointError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteField { field } => {
                write!(f, "checkpoint field `{field}` must be finite")
            }
            Self::NegativeField { field } => {
                write!(f, "checkpoint field `{field}` must be non-negative")
            }
            Self::OutOfRange { field } => {
                write!(f, "checkpoint field `{field}` is out of valid range")
            }
            Self::InvalidWheelRadius => f.write_str("invalid checkpoint wheel radius"),
            Self::UnsupportedVersion(version) => {
                write!(f, "unsupported checkpoint version `{version}`")
            }
            Self::IncoherentState { reason } => {
                write!(f, "incoherent checkpoint state: {reason}")
            }
            Self::GeometryMismatch => f.write_str("checkpoint geometry mismatch"),
        }
    }
}

impl std::error::Error for CheckpointError {}

#[derive(Serialize, Deserialize)]
#[serde(remote = "TravelDirection")]
enum TravelDirectionWire {
    Forward,
    Reverse,
}
#[derive(Serialize, Deserialize)]
#[serde(remote = "LandingState")]
enum LandingStateWire {
    Grounded {
        air_dwell_s: f32,
        boost_excess: f32,
    },
    InAir {
        soft_recover_s: Option<f32>,
        invalid_hold_s: f32,
    },
    TouchdownBoost {
        boost_excess: f32,
        air_dwell_s: f32,
    },
}
#[derive(Serialize, Deserialize)]
#[serde(remote = "LandingPhase")]
enum LandingPhaseWire {
    Grounded,
    InAir,
    TouchdownBoost,
}
#[derive(Serialize, Deserialize)]
#[serde(remote = "PrimeState")]
enum PrimeStateWire {
    Unprimed,
    Primed,
}
#[derive(Serialize, Deserialize)]
#[serde(remote = "DriveAlignState")]
enum DriveAlignStateWire {
    Coast,
    OpposingBraking,
    MotoringAligned,
}
#[derive(Serialize, Deserialize)]
#[serde(remote = "AhrsHoldState")]
enum AhrsHoldStateWire {
    Clear,
    Active,
}
#[derive(Serialize, Deserialize)]
#[serde(remote = "EpisodeState")]
enum EpisodeStateWire {
    Idle,
    Active {
        duration_s: f32,
        counted_ge_80ms: bool,
    },
    GapWait {
        duration_s: f32,
        gap_s: f32,
        counted_ge_80ms: bool,
    },
}
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
struct Baseline {
    #[serde(with = "TravelDirectionWire")]
    dir: TravelDirection,
    value: f32,
    age_s: f32,
}

#[derive(Deserialize)]
struct RawObserverState {
    #[serde(with = "PrimeStateWire")]
    prime_state: PrimeState,
    prev_wheel_radius: Option<f32>,
    prev_v_board: f32,
    a_f_w: [f32; 3],
    a_wheel_f: f32,
    a_motor_f: f32,
    a_wheel_m: f32,
    a_imu_roll_m: f32,
    a_motor_m: f32,
    a_imu_roll_f_prev: f32,
    external_load_held: f32,
    #[serde(with = "TravelDirectionWire")]
    dir_hyst: TravelDirection,
    dir_flip_dwell_s: f32,
    #[serde(with = "DriveAlignStateWire")]
    drive_align: DriveAlignState,
    #[serde(with = "TravelDirectionWire")]
    prev_s_q: TravelDirection,
    #[serde(with = "LandingStateWire")]
    sensing_landing: LandingState,
    #[serde(with = "LandingPhaseWire")]
    prev_landing_phase: LandingPhase,
    n_z_filt: f32,
    c_spin: f32,
    c_trac: f32,
    v_pre_env: f32,
    dv_imp: f32,
    e_imp: f32,
    r_base: Option<Baseline>,
    stall_block_dwell_s: f32,
    obstacle_contact: f32,
    obstacle_memory: f32,
    clean_grounded_dwell_s: f32,
    #[serde(with = "AhrsHoldStateWire")]
    ahrs_hold: AhrsHoldState,
    #[serde(with = "EpisodeStateWire")]
    unloaded_spin_ep: EpisodeState,
    #[serde(with = "EpisodeStateWire")]
    airborne_ep: EpisodeState,
    #[serde(with = "EpisodeStateWire")]
    obstacle_ep: EpisodeState,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawObserverState")]
pub(crate) struct ObserverState {
    #[serde(with = "PrimeStateWire")]
    prime_state: PrimeState,
    prev_wheel_radius: Option<f32>,
    prev_v_board: f32,
    a_f_w: [f32; 3],
    a_wheel_f: f32,
    a_motor_f: f32,
    a_wheel_m: f32,
    a_imu_roll_m: f32,
    a_motor_m: f32,
    a_imu_roll_f_prev: f32,
    external_load_held: f32,
    #[serde(with = "TravelDirectionWire")]
    dir_hyst: TravelDirection,
    dir_flip_dwell_s: f32,
    #[serde(with = "DriveAlignStateWire")]
    drive_align: DriveAlignState,
    #[serde(with = "TravelDirectionWire")]
    prev_s_q: TravelDirection,
    #[serde(with = "LandingStateWire")]
    sensing_landing: LandingState,
    #[serde(with = "LandingPhaseWire")]
    prev_landing_phase: LandingPhase,
    n_z_filt: f32,
    c_spin: f32,
    c_trac: f32,
    v_pre_env: f32,
    dv_imp: f32,
    e_imp: f32,
    r_base: Option<Baseline>,
    stall_block_dwell_s: f32,
    obstacle_contact: f32,
    obstacle_memory: f32,
    clean_grounded_dwell_s: f32,
    #[serde(with = "AhrsHoldStateWire")]
    ahrs_hold: AhrsHoldState,
    #[serde(with = "EpisodeStateWire")]
    unloaded_spin_ep: EpisodeState,
    #[serde(with = "EpisodeStateWire")]
    airborne_ep: EpisodeState,
    #[serde(with = "EpisodeStateWire")]
    obstacle_ep: EpisodeState,
}

impl TryFrom<RawObserverState> for ObserverState {
    type Error = CheckpointError;

    fn try_from(raw: RawObserverState) -> Result<Self, Self::Error> {
        let state = Self {
            prime_state: raw.prime_state,
            prev_wheel_radius: raw.prev_wheel_radius,
            prev_v_board: raw.prev_v_board,
            a_f_w: raw.a_f_w,
            a_wheel_f: raw.a_wheel_f,
            a_motor_f: raw.a_motor_f,
            a_wheel_m: raw.a_wheel_m,
            a_imu_roll_m: raw.a_imu_roll_m,
            a_motor_m: raw.a_motor_m,
            a_imu_roll_f_prev: raw.a_imu_roll_f_prev,
            external_load_held: raw.external_load_held,
            dir_hyst: raw.dir_hyst,
            dir_flip_dwell_s: raw.dir_flip_dwell_s,
            drive_align: raw.drive_align,
            prev_s_q: raw.prev_s_q,
            sensing_landing: raw.sensing_landing,
            prev_landing_phase: raw.prev_landing_phase,
            n_z_filt: raw.n_z_filt,
            c_spin: raw.c_spin,
            c_trac: raw.c_trac,
            v_pre_env: raw.v_pre_env,
            dv_imp: raw.dv_imp,
            e_imp: raw.e_imp,
            r_base: raw.r_base,
            stall_block_dwell_s: raw.stall_block_dwell_s,
            obstacle_contact: raw.obstacle_contact,
            obstacle_memory: raw.obstacle_memory,
            clean_grounded_dwell_s: raw.clean_grounded_dwell_s,
            ahrs_hold: raw.ahrs_hold,
            unloaded_spin_ep: raw.unloaded_spin_ep,
            airborne_ep: raw.airborne_ep,
            obstacle_ep: raw.obstacle_ep,
        };
        state.validate()?;
        Ok(state)
    }
}

fn check_finite(field: &'static str, value: f32) -> Result<(), CheckpointError> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(CheckpointError::NonFiniteField { field })
    }
}

fn check_non_negative(field: &'static str, value: f32) -> Result<(), CheckpointError> {
    check_finite(field, value)?;
    if value < 0.0 {
        Err(CheckpointError::NegativeField { field })
    } else {
        Ok(())
    }
}

fn check_closed_range(
    field: &'static str,
    value: f32,
    min: f32,
    max: f32,
) -> Result<(), CheckpointError> {
    check_finite(field, value)?;
    if min >= 0.0 && value < 0.0 {
        Err(CheckpointError::NegativeField { field })
    } else if !(min..=max).contains(&value) {
        Err(CheckpointError::OutOfRange { field })
    } else {
        Ok(())
    }
}

fn check_half_open_non_negative(
    field: &'static str,
    value: f32,
    upper_exclusive: f32,
) -> Result<(), CheckpointError> {
    check_non_negative(field, value)?;
    if value >= upper_exclusive {
        Err(CheckpointError::OutOfRange { field })
    } else {
        Ok(())
    }
}

fn validate_landing_state(state: LandingState) -> Result<(), CheckpointError> {
    match state {
        LandingState::Grounded {
            air_dwell_s,
            boost_excess,
        }
        | LandingState::TouchdownBoost {
            boost_excess,
            air_dwell_s,
        } => {
            check_non_negative("sensing_landing.air_dwell_s", air_dwell_s)?;
            check_closed_range(
                "sensing_landing.boost_excess",
                boost_excess,
                0.0,
                DEFAULT_LANDING_BOOST_DELTA_R,
            )
        }
        LandingState::InAir {
            soft_recover_s,
            invalid_hold_s,
        } => {
            if let Some(recover_s) = soft_recover_s {
                check_half_open_non_negative(
                    "sensing_landing.soft_recover_s",
                    recover_s,
                    SOFT_GROUND_RECOVER_DWELL_S,
                )?;
                if invalid_hold_s > 0.0 {
                    return Err(CheckpointError::IncoherentState {
                        reason: "InAir cannot hold both soft_recover_s and positive invalid_hold_s",
                    });
                }
            }
            check_half_open_non_negative(
                "sensing_landing.invalid_hold_s",
                invalid_hold_s,
                MAX_INVALID_AIR_HOLD_S,
            )
        }
    }
}

fn validate_episode_state(
    field_prefix: &'static str,
    ep: EpisodeState,
) -> Result<(), CheckpointError> {
    match ep {
        EpisodeState::Idle => Ok(()),
        EpisodeState::Active {
            duration_s,
            counted_ge_80ms,
        } => {
            check_non_negative(field_prefix, duration_s)?;
            if counted_ge_80ms != (duration_s >= EPISODE_GE_80MS_S) {
                return Err(CheckpointError::IncoherentState {
                    reason: "episode counted_ge_80ms disagrees with duration_s",
                });
            }
            Ok(())
        }
        EpisodeState::GapWait {
            duration_s,
            gap_s,
            counted_ge_80ms,
        } => {
            check_non_negative(field_prefix, duration_s)?;
            check_half_open_non_negative(field_prefix, gap_s, EPISODE_GAP_MERGE_S)?;
            if counted_ge_80ms != (duration_s >= EPISODE_GE_80MS_S) {
                return Err(CheckpointError::IncoherentState {
                    reason: "episode counted_ge_80ms disagrees with duration_s",
                });
            }
            Ok(())
        }
    }
}

impl ObserverState {
    pub(crate) const fn is_unprimed(&self) -> bool {
        match self.prime_state {
            PrimeState::Unprimed => true,
            PrimeState::Primed => false,
        }
    }

    pub(crate) fn validate(&self) -> Result<(), CheckpointError> {
        if let Some(radius) = self.prev_wheel_radius
            && WheelRadius::try_new(radius).is_none()
        {
            return Err(CheckpointError::InvalidWheelRadius);
        }

        for (field, value) in [
            ("prev_v_board", self.prev_v_board),
            ("a_f_w[0]", self.a_f_w[0]),
            ("a_f_w[1]", self.a_f_w[1]),
            ("a_f_w[2]", self.a_f_w[2]),
            ("a_wheel_f", self.a_wheel_f),
            ("a_motor_f", self.a_motor_f),
            ("a_wheel_m", self.a_wheel_m),
            ("a_imu_roll_m", self.a_imu_roll_m),
            ("a_motor_m", self.a_motor_m),
            ("a_imu_roll_f_prev", self.a_imu_roll_f_prev),
            ("external_load_held", self.external_load_held),
            ("n_z_filt", self.n_z_filt),
        ] {
            check_finite(field, value)?;
        }

        check_half_open_non_negative(
            "dir_flip_dwell_s",
            self.dir_flip_dwell_s,
            MAX_DIR_FLIP_DWELL_S,
        )?;
        check_non_negative("v_pre_env", self.v_pre_env)?;
        check_non_negative("dv_imp", self.dv_imp)?;
        check_non_negative("stall_block_dwell_s", self.stall_block_dwell_s)?;
        check_closed_range(
            "clean_grounded_dwell_s",
            self.clean_grounded_dwell_s,
            0.0,
            MAX_CLEAN_GROUNDED_DWELL_S,
        )?;

        for (field, ratio) in [
            ("c_spin", self.c_spin),
            ("c_trac", self.c_trac),
            ("e_imp", self.e_imp),
            ("obstacle_contact", self.obstacle_contact),
            ("obstacle_memory", self.obstacle_memory),
        ] {
            check_closed_range(field, ratio, 0.0, 1.0)?;
        }

        if let Some(baseline) = &self.r_base {
            check_finite("r_base.value", baseline.value)?;
            check_closed_range("r_base.age_s", baseline.age_s, 0.0, MAX_R_BASE_AGE_CLAMP_S)?;
        }

        validate_landing_state(self.sensing_landing)?;
        validate_episode_state("unloaded_spin_ep", self.unloaded_spin_ep)?;
        validate_episode_state("airborne_ep", self.airborne_ep)?;
        validate_episode_state("obstacle_ep", self.obstacle_ep)?;
        self.validate_coherence()
    }

    fn validate_coherence(&self) -> Result<(), CheckpointError> {
        if self.prev_landing_phase != self.sensing_landing.output().phase {
            return Err(CheckpointError::IncoherentState {
                reason: "prev_landing_phase does not match sensing_landing state",
            });
        }
        match self.prime_state {
            PrimeState::Unprimed => {
                if self.prev_wheel_radius.is_some() {
                    return Err(CheckpointError::IncoherentState {
                        reason: "unprimed observer cannot carry prev_wheel_radius",
                    });
                }
                if self.r_base.is_some() {
                    return Err(CheckpointError::IncoherentState {
                        reason: "unprimed observer cannot carry r_base",
                    });
                }
                if self.ahrs_hold != AhrsHoldState::Clear {
                    return Err(CheckpointError::IncoherentState {
                        reason: "unprimed observer cannot hold AHRS",
                    });
                }
                if self.dir_flip_dwell_s != 0.0
                    || self.stall_block_dwell_s != 0.0
                    || self.clean_grounded_dwell_s != 0.0
                    || self.dv_imp != 0.0
                {
                    return Err(CheckpointError::IncoherentState {
                        reason: "unprimed observer cannot carry non-zero dwell or impulse",
                    });
                }
            }
            PrimeState::Primed => {
                if self.prev_wheel_radius.is_none() {
                    return Err(CheckpointError::IncoherentState {
                        reason: "primed observer requires prev_wheel_radius",
                    });
                }
            }
        }
        if let Some(baseline) = &self.r_base
            && baseline.dir != self.dir_hyst
        {
            return Err(CheckpointError::IncoherentState {
                reason: "r_base direction disagrees with dir_hyst",
            });
        }
        Ok(())
    }

    pub(crate) fn capture(
        o: &TrailContactObserver,
        acc: &TrailContactTelemetryAccumulator,
    ) -> Self {
        Self {
            prime_state: o.prime_state,
            prev_wheel_radius: o.prev_wheel_radius.map(WheelRadius::as_meters),
            prev_v_board: o.prev_v_board.as_meters_per_second(),
            a_f_w: o.a_f_w.as_array(),
            a_wheel_f: o.a_wheel_f.as_meters_per_second_squared(),
            a_motor_f: o.a_motor_f.as_meters_per_second_squared(),
            a_wheel_m: o.a_wheel_m.as_meters_per_second_squared(),
            a_imu_roll_m: o.a_imu_roll_m.as_meters_per_second_squared(),
            a_motor_m: o.a_motor_m.as_meters_per_second_squared(),
            a_imu_roll_f_prev: o.a_imu_roll_f_prev.as_meters_per_second_squared(),
            external_load_held: o.external_load_held.as_meters_per_second_squared(),
            dir_hyst: o.dir_hyst,
            dir_flip_dwell_s: o.dir_flip_dwell_s,
            drive_align: o.drive_align,
            prev_s_q: o.prev_s_q,
            sensing_landing: o.sensing_landing.state,
            prev_landing_phase: o.prev_landing_phase,
            n_z_filt: o.n_z_filt.as_g(),
            c_spin: o.c_spin.as_ratio(),
            c_trac: o.c_trac.as_ratio(),
            v_pre_env: o.v_pre_env.as_meters_per_second(),
            dv_imp: o.dv_imp,
            e_imp: o.e_imp.as_ratio(),
            r_base: match o.r_base {
                RBaseState::Unset => None,
                RBaseState::Valid { dir, value, age_s } => Some(Baseline {
                    dir,
                    value: value.as_meters_per_second_squared(),
                    age_s,
                }),
            },
            stall_block_dwell_s: o.stall_block_dwell_s,
            obstacle_contact: o.obstacle_contact.as_ratio(),
            obstacle_memory: o.obstacle_memory.as_ratio(),
            clean_grounded_dwell_s: o.clean_grounded_dwell_s,
            ahrs_hold: o.ahrs_hold,
            unloaded_spin_ep: acc.unloaded_spin_ep,
            airborne_ep: acc.airborne_ep,
            obstacle_ep: acc.obstacle_ep,
        }
    }

    pub(crate) fn restore(
        self,
        acc: &mut TrailContactTelemetryAccumulator,
    ) -> Result<TrailContactObserver, CheckpointError> {
        self.validate()?;
        let prev_wheel_radius = self
            .prev_wheel_radius
            .map(|r| WheelRadius::try_new(r).ok_or(CheckpointError::InvalidWheelRadius))
            .transpose()?;
        acc.unloaded_spin_ep = self.unloaded_spin_ep;
        acc.airborne_ep = self.airborne_ep;
        acc.obstacle_ep = self.obstacle_ep;
        Ok(TrailContactObserver {
            prime_state: self.prime_state,
            prev_wheel_radius,
            prev_v_board: BoardSpeed::from_meters_per_second(self.prev_v_board),
            a_f_w: WorldAccelMps2::new(self.a_f_w),
            a_wheel_f: Acceleration::from_meters_per_second_squared(self.a_wheel_f),
            a_motor_f: Acceleration::from_meters_per_second_squared(self.a_motor_f),
            a_wheel_m: Acceleration::from_meters_per_second_squared(self.a_wheel_m),
            a_imu_roll_m: Acceleration::from_meters_per_second_squared(self.a_imu_roll_m),
            a_motor_m: Acceleration::from_meters_per_second_squared(self.a_motor_m),
            a_imu_roll_f_prev: Acceleration::from_meters_per_second_squared(self.a_imu_roll_f_prev),
            external_load_held: Acceleration::from_meters_per_second_squared(
                self.external_load_held,
            ),
            dir_hyst: self.dir_hyst,
            dir_flip_dwell_s: self.dir_flip_dwell_s,
            drive_align: self.drive_align,
            prev_s_q: self.prev_s_q,
            sensing_landing: TrailLandingDetector {
                state: self.sensing_landing,
            },
            prev_landing_phase: self.prev_landing_phase,
            n_z_filt: AccelerationG::from_g(self.n_z_filt),
            c_spin: Ratio::clamped(self.c_spin),
            c_trac: Ratio::clamped(self.c_trac),
            v_pre_env: Speed::from_meters_per_second(self.v_pre_env),
            dv_imp: self.dv_imp,
            e_imp: Ratio::clamped(self.e_imp),
            r_base: self
                .r_base
                .map_or(RBaseState::Unset, |v| RBaseState::Valid {
                    dir: v.dir,
                    value: Acceleration::from_meters_per_second_squared(v.value),
                    age_s: v.age_s,
                }),
            stall_block_dwell_s: self.stall_block_dwell_s,
            obstacle_contact: Ratio::clamped(self.obstacle_contact),
            obstacle_memory: Ratio::clamped(self.obstacle_memory),
            clean_grounded_dwell_s: self.clean_grounded_dwell_s,
            ahrs_hold: self.ahrs_hold,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_primed_state() -> ObserverState {
        ObserverState {
            prime_state: PrimeState::Primed,
            prev_wheel_radius: Some(0.133),
            prev_v_board: 3.2,
            a_f_w: [0.1, 0.0, 0.05],
            a_wheel_f: 0.2,
            a_motor_f: 0.3,
            a_wheel_m: 0.2,
            a_imu_roll_m: 0.1,
            a_motor_m: 0.3,
            a_imu_roll_f_prev: 0.1,
            external_load_held: 0.2,
            dir_hyst: TravelDirection::Forward,
            dir_flip_dwell_s: 0.0,
            drive_align: DriveAlignState::MotoringAligned,
            prev_s_q: TravelDirection::Forward,
            sensing_landing: LandingState::Grounded {
                air_dwell_s: 0.0,
                boost_excess: 0.0,
            },
            prev_landing_phase: LandingPhase::Grounded,
            n_z_filt: 1.0,
            c_spin: 0.0,
            c_trac: 0.98,
            v_pre_env: 3.2,
            dv_imp: 0.0,
            e_imp: 0.0,
            r_base: Some(Baseline {
                dir: TravelDirection::Forward,
                value: 0.15,
                age_s: 0.2,
            }),
            stall_block_dwell_s: 0.0,
            obstacle_contact: 0.0,
            obstacle_memory: 0.0,
            clean_grounded_dwell_s: 0.6,
            ahrs_hold: AhrsHoldState::Clear,
            unloaded_spin_ep: EpisodeState::Idle,
            airborne_ep: EpisodeState::Idle,
            obstacle_ep: EpisodeState::Active {
                duration_s: 0.12,
                counted_ge_80ms: true,
            },
        }
    }

    fn raw_from_observer(state: &ObserverState) -> RawObserverState {
        let json = serde_json::to_string(state).expect("serialize observer state");
        serde_json::from_str(&json).expect("deserialize raw observer state")
    }

    #[test]
    fn valid_unprimed_and_primed_observer_states_roundtrip() {
        let mut acc = TrailContactTelemetryAccumulator::new();
        let fresh = ObserverState::capture(&TrailContactObserver::new(), &acc);
        let json = serde_json::to_string(&fresh).expect("serialize fresh state");
        let parsed: ObserverState = serde_json::from_str(&json).expect("roundtrip fresh state");
        assert_eq!(parsed, fresh);
        assert!(parsed.restore(&mut acc).is_ok());

        let primed = sample_primed_state();
        let primed_json = serde_json::to_string(&primed).expect("serialize primed state");
        let primed_parsed: ObserverState =
            serde_json::from_str(&primed_json).expect("roundtrip primed state");
        assert_eq!(primed_parsed, primed);
        let mut restored_acc = TrailContactTelemetryAccumulator::new();
        let restored = primed_parsed
            .restore(&mut restored_acc)
            .expect("restore primed state");
        assert_eq!(
            ObserverState::capture(&restored, &restored_acc),
            primed_parsed
        );
    }

    #[test]
    fn rejects_non_finite_observer_state_fields() {
        let base = sample_primed_state();
        for mutator in [
            |r: &mut RawObserverState| r.prev_v_board = f32::NAN,
            |r: &mut RawObserverState| r.a_f_w[1] = f32::INFINITY,
            |r: &mut RawObserverState| r.n_z_filt = f32::NEG_INFINITY,
            |r: &mut RawObserverState| r.c_trac = f32::NAN,
            |r: &mut RawObserverState| r.prev_wheel_radius = Some(f32::NAN),
            |r: &mut RawObserverState| {
                r.r_base = Some(Baseline {
                    dir: TravelDirection::Forward,
                    value: f32::INFINITY,
                    age_s: 0.0,
                });
            },
        ] {
            let mut raw = raw_from_observer(&base);
            mutator(&mut raw);
            let err = ObserverState::try_from(raw).expect_err("non-finite field must be rejected");
            assert!(matches!(
                err,
                CheckpointError::NonFiniteField { .. } | CheckpointError::InvalidWheelRadius
            ));
        }

        let mut value: serde_json::Value = serde_json::to_value(base).expect("to json value");
        value["prev_v_board"] = serde_json::Value::Null;
        assert!(serde_json::from_value::<ObserverState>(value).is_err());

        let mut overflow_json = serde_json::to_string(&base).expect("serialize");
        overflow_json = overflow_json.replace("3.2", "1e50");
        assert!(serde_json::from_str::<ObserverState>(&overflow_json).is_err());
    }

    #[test]
    fn rejects_negative_and_out_of_range_json_payloads() {
        let base = sample_primed_state();
        for (pointer, bad_val) in [
            ("/dir_flip_dwell_s", serde_json::json!(-0.001)),
            ("/dir_flip_dwell_s", serde_json::json!(0.05)),
            ("/v_pre_env", serde_json::json!(-1.0)),
            ("/dv_imp", serde_json::json!(-0.1)),
            ("/stall_block_dwell_s", serde_json::json!(-0.2)),
            ("/clean_grounded_dwell_s", serde_json::json!(-0.1)),
            ("/clean_grounded_dwell_s", serde_json::json!(1.5)),
            ("/c_spin", serde_json::json!(-0.01)),
            ("/c_trac", serde_json::json!(1.01)),
            ("/e_imp", serde_json::json!(2.0)),
            ("/obstacle_contact", serde_json::json!(-0.5)),
            ("/obstacle_memory", serde_json::json!(1.2)),
            ("/prev_wheel_radius", serde_json::json!(0.01)),
            ("/prev_wheel_radius", serde_json::json!(0.99)),
            ("/r_base/age_s", serde_json::json!(-0.1)),
            ("/r_base/age_s", serde_json::json!(11.0)),
        ] {
            let mut val = serde_json::to_value(base).expect("to json value");
            *val.pointer_mut(pointer).expect("pointer exists") = bad_val;
            assert!(
                serde_json::from_value::<ObserverState>(val).is_err(),
                "expected rejection for {pointer}"
            );
        }
    }

    #[test]
    fn rejects_incoherent_json_payloads() {
        // Unprimed state carrying prev_wheel_radius
        let mut unprimed_with_radius = serde_json::to_value(ObserverState::capture(
            &TrailContactObserver::new(),
            &TrailContactTelemetryAccumulator::new(),
        ))
        .expect("serialize unprimed");
        unprimed_with_radius["prev_wheel_radius"] = serde_json::json!(0.133);
        assert!(serde_json::from_value::<ObserverState>(unprimed_with_radius).is_err());

        // Primed state missing prev_wheel_radius
        let mut primed_no_radius = serde_json::to_value(sample_primed_state()).expect("serialize");
        primed_no_radius["prev_wheel_radius"] = serde_json::Value::Null;
        assert!(serde_json::from_value::<ObserverState>(primed_no_radius).is_err());

        // prev_landing_phase disagrees with sensing_landing
        let mut phase_mismatch = serde_json::to_value(sample_primed_state()).expect("serialize");
        phase_mismatch["prev_landing_phase"] = serde_json::json!("InAir");
        assert!(serde_json::from_value::<ObserverState>(phase_mismatch).is_err());

        // r_base direction disagrees with dir_hyst
        let mut dir_mismatch = serde_json::to_value(sample_primed_state()).expect("serialize");
        dir_mismatch["r_base"]["dir"] = serde_json::json!("Reverse");
        assert!(serde_json::from_value::<ObserverState>(dir_mismatch).is_err());

        // Episode counted_ge_80ms disagrees with duration_s
        let mut ep_mismatch = serde_json::to_value(sample_primed_state()).expect("serialize");
        ep_mismatch["obstacle_ep"] = serde_json::json!({
            "Active": { "duration_s": 0.02, "counted_ge_80ms": true }
        });
        assert!(serde_json::from_value::<ObserverState>(ep_mismatch).is_err());

        // GapWait with gap_s >= EPISODE_GAP_MERGE_S
        let mut gap_overflow = serde_json::to_value(sample_primed_state()).expect("serialize");
        gap_overflow["obstacle_ep"] = serde_json::json!({
            "GapWait": { "duration_s": 0.10, "gap_s": 0.25, "counted_ge_80ms": true }
        });
        assert!(serde_json::from_value::<ObserverState>(gap_overflow).is_err());

        // InAir with both soft_recover_s and positive invalid_hold_s
        let mut in_air_incoherent = serde_json::to_value(sample_primed_state()).expect("serialize");
        in_air_incoherent["prev_landing_phase"] = serde_json::json!("InAir");
        in_air_incoherent["sensing_landing"] = serde_json::json!({
            "InAir": { "soft_recover_s": 0.05, "invalid_hold_s": 0.05 }
        });
        assert!(serde_json::from_value::<ObserverState>(in_air_incoherent).is_err());
    }
}
