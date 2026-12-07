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
pub mod setpoint;
pub mod shadow;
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
pub use experiments_ahrs::{ShadowAhrsInput, ShadowAhrsOutput, TrailShadowAhrs};
pub use experiments_imu::{
    ImuExperimentsInput, ImuExperimentsOutput, TrailImuExperiments, TrailImuFastLatch,
};
pub use experiments_online_id::{OnlineIdInput, OnlineIdOutput, TrailOnlineIdTracker};
pub use float_out_boy_protocol::trail::{
    TRAIL_CONFIG_MAX_BYTES, TRAIL_EEPROM_START_WORD, TrailConfigAckStatus, TrailConfigError,
    TrailConfigField, TrailConfigFlags, TrailConfigV1, TrailMode, decode_get_trail_config_response,
    decode_set_trail_config_response, encode_get_trail_config_response,
    encode_get_trail_config_response_into, encode_set_trail_config_response,
    encode_set_trail_config_response_into,
};
pub use float_out_boy_protocol::trail_telemetry::{
    DataRecorderProfileError, TrailExperimentsMask, TrailGateMask, TrailLimitMask,
    TrailSessionInfoV1, TrailTelemetryError, TrailTelemetryV1, TrailTuningHeaderError,
};
pub use landing::{
    LandingInput, LandingOutput, LandingPhase, TrailLandingDetector, compose_rate_multiplier,
};
pub use observer::{LongitudinalLoadObserver, ObserverInput, ObserverOutput};
pub use setpoint::{SetpointInput, SetpointOutput, TrailLoadSetpointState};
pub(crate) use shadow::ShadowEvalInput;
pub use shadow::{ShadowEvalOutput, ShadowEvalState};
pub use telemetry::{
    TrailControlCompensationSnapshot, TrailControlTickSnapshot, TrailExperimentsSnapshot,
    TrailTelemetryAccumulator, emit_trail_firmware_log,
};
pub use vescpkg_rs::{PropulsionGain, PropulsionGainError};
