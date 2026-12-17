//! Offline contact capture replay, scoring, and Trail physics models.

#[cfg(test)]
macro_rules! assert_f32_eq {
    ($left:expr, $right:expr $(,)?) => {{
        let left_val: f32 = $left;
        let right_val: f32 = $right;
        assert_eq!(
            left_val.to_bits(),
            right_val.to_bits(),
            "f32 bits mismatch: {left_val} vs {right_val}"
        );
    }};
}

pub mod contact_replay;
pub mod contact_score;
pub mod realtime;
pub mod trail;

/// Error returned by the Float Out Boy host-side tools.
#[derive(Debug)]
pub enum FobError {
    /// Invalid CLI arguments, input data, or protocol state.
    InvalidInput(String),
    /// An underlying I/O failure.
    Io {
        /// Optional operation or path context.
        context: Option<String>,
        /// Underlying I/O error.
        source: std::io::Error,
    },
    /// An underlying JSON encoding or decoding failure.
    Json {
        /// Optional operation or path context.
        context: Option<String>,
        /// Underlying JSON error.
        source: serde_json::Error,
    },
    /// An underlying VESC client transport or session failure.
    Client(vescpkg_client::VescClientError),
    /// Realtime command `31` reply classification rejection.
    RealtimeReply(realtime::RealtimeReplyError),
    /// Historical Trail Feel configuration encode, decode, or validation failure.
    TrailConfig {
        /// Operation context.
        context: &'static str,
        /// Underlying protocol error.
        source: float_out_boy_protocol::trail::TrailConfigError,
    },
    /// Historical Trail Contact encode or decode failure.
    TrailContact {
        /// Operation context.
        context: &'static str,
        /// Underlying protocol error.
        source: float_out_boy_protocol::trail_contact::TrailContactError,
    },
    /// Historical Trail telemetry or recorder profile decode failure.
    TrailTelemetry {
        /// Operation context.
        context: &'static str,
        /// Underlying protocol error.
        source: float_out_boy_protocol::trail_telemetry::TrailTelemetryError,
    },
    /// Historical `TrailTuning` recorder header decode failure.
    TrailTuningHeader(float_out_boy_protocol::trail_telemetry::TrailTuningHeaderError),
    /// Historical data-recorder profile acknowledgement decode failure.
    DataRecorderProfile {
        /// Operation context.
        context: &'static str,
        /// Underlying protocol error.
        source: float_out_boy_protocol::trail_telemetry::DataRecorderProfileError,
    },
    /// Observer or replay checkpoint validation or restoration failure.
    Checkpoint(trail::checkpoint::CheckpointError),
    /// Integer parsing failure.
    ParseInt {
        /// Input field or location context.
        context: String,
        /// Underlying integer parse error.
        source: std::num::ParseIntError,
    },
    /// Floating-point parsing failure.
    ParseFloat {
        /// Input field or location context.
        context: String,
        /// Underlying float parse error.
        source: std::num::ParseFloatError,
    },
    /// Integer range conversion failure.
    IntConversion(std::num::TryFromIntError),
    /// Device target resolution failure from CLI device flags.
    DeviceTarget(String),
    /// Cruise or recall gate failure during `contact-score`.
    GateFailed(Vec<String>),
}

impl FobError {
    /// Construct an invalid-input diagnostic error.
    #[must_use]
    pub fn invalid_input(message: impl Into<String>) -> Self {
        Self::InvalidInput(message.into())
    }

    /// Wrap an I/O error with operation or path context while preserving `source()`.
    #[must_use]
    pub fn io(context: impl Into<String>, source: std::io::Error) -> Self {
        Self::Io {
            context: Some(context.into()),
            source,
        }
    }

    /// Wrap a JSON error with operation or path context while preserving `source()`.
    #[must_use]
    pub fn json(context: impl Into<String>, source: serde_json::Error) -> Self {
        Self::Json {
            context: Some(context.into()),
            source,
        }
    }

    /// Wrap a `TrailConfigError` with context while preserving `source()`.
    #[must_use]
    pub const fn trail_config(
        context: &'static str,
        source: float_out_boy_protocol::trail::TrailConfigError,
    ) -> Self {
        Self::TrailConfig { context, source }
    }

    /// Wrap a `TrailContactError` with context while preserving `source()`.
    #[must_use]
    pub const fn trail_contact(
        context: &'static str,
        source: float_out_boy_protocol::trail_contact::TrailContactError,
    ) -> Self {
        Self::TrailContact { context, source }
    }

    /// Wrap a `TrailTelemetryError` with context while preserving `source()`.
    #[must_use]
    pub const fn trail_telemetry(
        context: &'static str,
        source: float_out_boy_protocol::trail_telemetry::TrailTelemetryError,
    ) -> Self {
        Self::TrailTelemetry { context, source }
    }

    /// Wrap a `DataRecorderProfileError` with context while preserving `source()`.
    #[must_use]
    pub const fn data_recorder_profile(
        context: &'static str,
        source: float_out_boy_protocol::trail_telemetry::DataRecorderProfileError,
    ) -> Self {
        Self::DataRecorderProfile { context, source }
    }

    /// Wrap a `ParseIntError` with field or location context while preserving `source()`.
    #[must_use]
    pub fn parse_int(context: impl Into<String>, source: std::num::ParseIntError) -> Self {
        Self::ParseInt {
            context: context.into(),
            source,
        }
    }

    /// Wrap a `ParseFloatError` with field or location context while preserving `source()`.
    #[must_use]
    pub fn parse_float(context: impl Into<String>, source: std::num::ParseFloatError) -> Self {
        Self::ParseFloat {
            context: context.into(),
            source,
        }
    }
}

impl std::fmt::Display for FobError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidInput(message) | Self::DeviceTarget(message) => f.write_str(message),
            Self::Io {
                context: Some(context),
                source,
            } => write!(f, "{context}: {source}"),
            Self::Io {
                context: None,
                source,
            } => source.fmt(f),
            Self::Json {
                context: Some(context),
                source,
            } => write!(f, "{context}: {source}"),
            Self::Json {
                context: None,
                source,
            } => source.fmt(f),
            Self::Client(source) => source.fmt(f),
            Self::RealtimeReply(source) => source.fmt(f),
            Self::TrailConfig { context, source } => write!(f, "{context}: {source}"),
            Self::TrailContact { context, source } => write!(f, "{context}: {source}"),
            Self::TrailTelemetry { context, source } => write!(f, "{context}: {source}"),
            Self::TrailTuningHeader(source) => {
                write!(f, "invalid historical TrailTuning header: {source}")
            }
            Self::DataRecorderProfile { context, source } => write!(f, "{context}: {source}"),
            Self::Checkpoint(source) => source.fmt(f),
            Self::ParseInt { context, source } => write!(f, "{context}: {source}"),
            Self::ParseFloat { context, source } => write!(f, "{context}: {source}"),
            Self::IntConversion(source) => source.fmt(f),
            Self::GateFailed(failures) => f.write_str(&failures.join("; ")),
        }
    }
}

impl std::error::Error for FobError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::InvalidInput(_) | Self::DeviceTarget(_) | Self::GateFailed(_) => None,
            Self::Io { source, .. } => Some(source),
            Self::Json { source, .. } => Some(source),
            Self::Client(source) => Some(source),
            Self::RealtimeReply(source) => Some(source),
            Self::TrailConfig { source, .. } => Some(source),
            Self::TrailContact { source, .. } => Some(source),
            Self::TrailTelemetry { source, .. } => Some(source),
            Self::TrailTuningHeader(source) => Some(source),
            Self::DataRecorderProfile { source, .. } => Some(source),
            Self::Checkpoint(source) => Some(source),
            Self::ParseInt { source, .. } => Some(source),
            Self::ParseFloat { source, .. } => Some(source),
            Self::IntConversion(source) => Some(source),
        }
    }
}

impl From<std::io::Error> for FobError {
    fn from(source: std::io::Error) -> Self {
        Self::Io {
            context: None,
            source,
        }
    }
}

impl From<serde_json::Error> for FobError {
    fn from(source: serde_json::Error) -> Self {
        Self::Json {
            context: None,
            source,
        }
    }
}

impl From<vescpkg_client::VescClientError> for FobError {
    fn from(source: vescpkg_client::VescClientError) -> Self {
        Self::Client(source)
    }
}

impl From<realtime::RealtimeReplyError> for FobError {
    fn from(source: realtime::RealtimeReplyError) -> Self {
        Self::RealtimeReply(source)
    }
}

impl From<float_out_boy_protocol::trail_telemetry::TrailTuningHeaderError> for FobError {
    fn from(source: float_out_boy_protocol::trail_telemetry::TrailTuningHeaderError) -> Self {
        Self::TrailTuningHeader(source)
    }
}

impl From<trail::checkpoint::CheckpointError> for FobError {
    fn from(source: trail::checkpoint::CheckpointError) -> Self {
        Self::Checkpoint(source)
    }
}

impl From<std::num::TryFromIntError> for FobError {
    fn from(source: std::num::TryFromIntError) -> Self {
        Self::IntConversion(source)
    }
}

#[cfg(test)]
mod tests {
    use std::error::Error as _;

    use super::FobError;
    use crate::trail::checkpoint::CheckpointError;
    use float_out_boy_protocol::trail::TrailConfigError;
    use float_out_boy_protocol::trail_contact::TrailContactError;
    use float_out_boy_protocol::trail_telemetry::{TrailTelemetryError, TrailTuningHeaderError};
    use vescpkg_client::{VescClientError, VescClientFailure};

    #[test]
    fn error_variants_preserve_source_chains() {
        fn has_source<T: std::error::Error + 'static>(err: &FobError) -> bool {
            err.source().is_some_and(<dyn std::error::Error>::is::<T>)
        }

        let io_err = FobError::io(
            "reading fixture",
            std::io::Error::new(std::io::ErrorKind::NotFound, "missing"),
        );
        assert!(has_source::<std::io::Error>(&io_err));

        let json_src = serde_json::from_str::<serde_json::Value>("{").unwrap_err();
        let json_err = FobError::json("parsing checkpoint", json_src);
        assert!(has_source::<serde_json::Error>(&json_err));

        let client_err = FobError::from(VescClientError::new(
            VescClientFailure::ReplyTimeout,
            "timed out",
        ));
        assert!(has_source::<VescClientError>(&client_err));

        let cfg_err =
            FobError::trail_config("invalid config", TrailConfigError::UnsupportedVersion(99));
        assert!(has_source::<TrailConfigError>(&cfg_err));

        let contact_err =
            FobError::trail_contact("invalid header", TrailContactError::UnexpectedHeader);
        assert!(has_source::<TrailContactError>(&contact_err));

        let telemetry_err = FobError::trail_telemetry(
            "invalid telemetry",
            TrailTelemetryError::InvalidLength { actual: 1 },
        );
        assert!(has_source::<TrailTelemetryError>(&telemetry_err));

        let tuning_err = FobError::from(TrailTuningHeaderError::InvalidDecimation);
        assert!(has_source::<TrailTuningHeaderError>(&tuning_err));

        let ckpt_err = FobError::from(CheckpointError::GeometryMismatch);
        assert!(has_source::<CheckpointError>(&ckpt_err));

        let int_src = "abc".parse::<u16>().unwrap_err();
        let int_err = FobError::parse_int("invalid count", int_src);
        assert!(has_source::<std::num::ParseIntError>(&int_err));

        let float_src = "abc".parse::<f32>().unwrap_err();
        let float_err = FobError::parse_float("invalid radius", float_src);
        assert!(has_source::<std::num::ParseFloatError>(&float_err));
    }
}
