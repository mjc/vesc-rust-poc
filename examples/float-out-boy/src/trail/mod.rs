//! Trail Feel Control runtime subsystem (config, observer, telemetry, setpoint, shadow eval).

pub mod config;
pub mod observer;
pub mod setpoint;
pub mod shadow;
pub mod telemetry;

pub use config::{
    TrailControlEligibility, load_persisted_trail_config, store_persisted_trail_config,
    trail_control_eligibility,
};
pub use observer::{LongitudinalLoadObserver, ObserverInput, ObserverOutput};
pub use setpoint::{SetpointInput, SetpointOutput, TrailLoadSetpointState};
pub(crate) use shadow::ShadowEvalInput;
pub use shadow::{ShadowEvalOutput, ShadowEvalState};
pub use telemetry::{
    TrailControlCompensationSnapshot, TrailControlTickSnapshot, TrailTelemetryAccumulator,
};
pub use vesc_protocol::trail::{
    TRAIL_CONFIG_MAX_BYTES, TRAIL_EEPROM_START_WORD, TrailConfigAckStatus, TrailConfigError,
    TrailConfigV1, TrailMode, decode_get_trail_config_response, decode_set_trail_config_response,
    encode_get_trail_config_response, encode_get_trail_config_response_into,
    encode_set_trail_config_response, encode_set_trail_config_response_into,
};
pub use vesc_protocol::trail_telemetry::{TrailSessionInfoV1, TrailTelemetryV1};
