//! Host-only checkpoint schema. Firmware keeps its typed units and no serde dependency.
use super::contact::{
    AhrsHoldState, DriveAlignState, EpisodeState, PrimeState, RBaseState, TrailContactObserver,
    TrailContactTelemetryAccumulator,
};
use super::landing::{LandingPhase, LandingState, TrailLandingDetector};
use super::math::{BoardSpeed, TravelDirection, WorldAccelMps2};
use super::{Acceleration, AccelerationG, Ratio, Speed, WheelRadius};
use serde::{Deserialize, Serialize};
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
#[derive(Serialize, Deserialize)]
struct Baseline {
    #[serde(with = "TravelDirectionWire")]
    dir: TravelDirection,
    value: f32,
    age_s: f32,
}
#[derive(Serialize, Deserialize)]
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
impl ObserverState {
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
    ) -> Result<TrailContactObserver, String> {
        acc.unloaded_spin_ep = self.unloaded_spin_ep;
        acc.airborne_ep = self.airborne_ep;
        acc.obstacle_ep = self.obstacle_ep;
        Ok(TrailContactObserver {
            prime_state: self.prime_state,
            prev_wheel_radius: self
                .prev_wheel_radius
                .map(|r| WheelRadius::try_new(r).ok_or("invalid checkpoint radius"))
                .transpose()?,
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
