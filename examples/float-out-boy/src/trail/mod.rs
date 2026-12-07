//! Trail Feel Control runtime subsystem (config, observer, telemetry, setpoint, shadow eval).

pub mod allocator;
pub mod brake;
pub mod config;
pub mod experiments_ahrs;
pub mod experiments_imu;
pub mod experiments_online_id;
pub mod gains;
pub mod landing;
pub mod observer;
pub mod physics;
pub mod setpoint;
pub mod shadow;
pub mod spinup_guard;
pub mod telemetry;
pub mod turn;

pub use allocator::{
    AllocatorInput, AllocatorOutput, BoundedAllocatorInput, FeedforwardPermission,
    HardwareHeadroomInput, OpenCircuitVoltageEstimator, PrecomputedMotorBounds,
    TrailCurrentAllocator, clamp_post_ema_motor_current, precompute_motor_bounds,
};
pub use brake::{BrakeInput, BrakeOutput, TrailBrakeState};
pub use gains::{GainScheduleInput, GainScheduleOutput, TrailGainScheduler};
pub use turn::{TrailTurnState, TurnInput, TurnOutput};

pub use config::{
    TrailControlEligibility, derive_ka_prior_from_firmware, derive_ka_prior_from_params,
    load_persisted_trail_config, store_persisted_trail_config, trail_control_eligibility,
};
pub use experiments_ahrs::{
    KinematicsAidedOrientation, ShadowAhrsInput, ShadowAhrsOutput, TrailShadowAhrs,
};
pub use experiments_imu::{
    ImuExperimentsInput, ImuExperimentsOutput, ImuOrientationSource, LongitudinalSlip,
    TrailImuExperiments, TrailImuFastLatch,
};
pub use experiments_online_id::{OnlineIdInput, OnlineIdOutput, TrailOnlineIdTracker};
pub use float_out_boy_protocol::trail::{
    TRAIL_CONFIG_MAX_BYTES, TRAIL_EEPROM_START_WORD, TorqueConstant, TrailConfigAckStatus,
    TrailConfigError, TrailConfigField, TrailConfigFlags, TrailConfigV1, TrailMode,
    TrailRidePreset, WheelRadius, decode_get_trail_config_response,
    decode_set_trail_config_response, encode_get_trail_config_response,
    encode_get_trail_config_response_into, encode_set_trail_config_response,
    encode_set_trail_config_response_into,
};
pub use float_out_boy_protocol::trail_telemetry::{
    DataRecorderProfileError, TrailExperimentsMask, TrailGateMask, TrailLimitMask,
    TrailSessionInfoV1, TrailTelemetryError, TrailTelemetryV1, TrailTuningHeaderError,
};
pub use landing::{
    LandingInput, LandingOutput, LandingPhase, LandingSample, TrailLandingDetector,
    compose_rate_multiplier,
};
pub use observer::{LongitudinalLoadObserver, ObserverInput, ObserverOutput};
pub use physics::{
    BoardSpeed, BodyAccelG, BodyAccelMps2, BodyFrame, BodyGyroRadS, BodyLeverArmM, GRAVITY_M_S2,
    RadPerSec, RideCurrent, Unitless, Vec3, WorldAccelMps2, WorldFrame, WorldGyroRadS,
    WorldUnitVec, WorldVelocityMps, WorldYawRate, accel_norm_and_fz_world, world_yaw_rate,
};
pub use setpoint::{SetpointInput, SetpointOutput, TrailLoadSetpointState};
pub(crate) use shadow::ShadowEvalInput;
pub use shadow::{ShadowEvalOutput, ShadowEvalState};
pub use spinup_guard::{
    DriveCapLimit, SpinupGuardInput, TrailUnloadedDriveGuard, UnloadedDriveGuardOutput,
};
pub use telemetry::{
    TrailControlCompensationSnapshot, TrailControlTickSnapshot, TrailExperimentsSnapshot,
    TrailTelemetryAccumulator, emit_trail_firmware_log,
};
pub use vescpkg_rs::{
    Acceleration, AccelerationG, Angle, AngularVelocity, Current, DirectionalMotorCurrent,
    MotorCurrent, PropulsionGain, PropulsionGainError, RpmPerSecond, Speed, VehicleSpeed,
    VescSeconds,
};

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn lpf_alpha(dt_s: f32, tau_s: f32) -> f32 {
    1.0 - vescpkg_rs::exp(-dt_s / tau_s)
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn lpf_step(state: &mut f32, target: f32, dt_s: f32, tau_s: f32) -> f32 {
    let alpha = lpf_alpha(dt_s, tau_s);
    *state += alpha * (target - *state);
    *state
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn all_finite(values: &[f32]) -> bool {
    values.iter().all(|value| value.is_finite())
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn smoothstep_unit(t: f32) -> f32 {
    let u = t.clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn smoothstep_window(x: f32, low: f32, high: f32) -> f32 {
    if !all_finite(&[x, low, high]) || high <= low {
        return 1.0;
    }
    smoothstep_unit((x - low) / (high - low))
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn slew_towards_rate(current: f32, target: f32, rate_per_s: f32, dt_s: f32) -> f32 {
    slew_towards_rate_flagged(current, target, rate_per_s, dt_s).0
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn slew_towards_rate_flagged(
    current: f32,
    target: f32,
    rate_per_s: f32,
    dt_s: f32,
) -> (f32, bool) {
    let delta = target - current;
    let max_step = (rate_per_s * dt_s).max(0.0);
    if delta.abs() <= max_step {
        (target, false)
    } else {
        (current + max_step.copysign(delta), true)
    }
}
