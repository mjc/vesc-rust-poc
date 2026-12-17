//! Keel v2 app-data protocol encoders, decoders, and boundary validators.

use std::fmt;

use keel_protocol::{
    ArmCommand, ArmMode, ConfigReply, ConfigWritePayload, DiagnosticsReply, EquilibriumMode,
    KeelRequest, PersistenceReply, PersistenceState, StatusReply, StatusRequest, TimingReply,
};
use vescpkg_client::VescClientError;
use vescpkg_rs_units::SystemInstant;

use crate::cli::ConfigArgs;

pub use keel_protocol::CHALLENGE_MAX_AGE_TICKS;

/// Error returned by a [`KeelExchange`] or live transport operation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TransportError {
    /// Device flags could not be resolved into a valid target route.
    InvalidTarget(String),
    /// Outgoing request bytes could not be parsed as a valid `KEEL\x02` packet.
    InvalidRequest(keel_protocol::DecodeError),
    /// Underlying `vescpkg-client` transport, timeout, or handshake failure.
    Client(VescClientError),
    /// Live reply classifier rejected a candidate `KEEL\x02` frame.
    ReplyRejected(ProtocolDecodeError),
    /// Scripted or custom transport error.
    Custom(String),
}

impl fmt::Display for TransportError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidTarget(detail) | Self::Custom(detail) => formatter.write_str(detail),
            Self::InvalidRequest(error) => write!(formatter, "invalid Keel request: {error}"),
            Self::Client(error) => error.fmt(formatter),
            Self::ReplyRejected(error) => write!(formatter, "reply rejected: {error}"),
        }
    }
}

impl std::error::Error for TransportError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::InvalidRequest(error) => Some(error),
            Self::Client(error) => Some(error),
            Self::ReplyRejected(error) => Some(error),
            Self::InvalidTarget(_) | Self::Custom(_) => None,
        }
    }
}

impl From<VescClientError> for TransportError {
    fn from(error: VescClientError) -> Self {
        Self::Client(error)
    }
}

impl From<keel_protocol::DecodeError> for TransportError {
    fn from(error: keel_protocol::DecodeError) -> Self {
        Self::InvalidRequest(error)
    }
}

/// Transport-independent `KEEL\x02` app-data request/reply exchange.
pub trait KeelExchange {
    /// Send a raw `KEEL\x02` request packet and return the raw reply packet.
    ///
    /// # Errors
    ///
    /// Returns [`TransportError`] when the exchange fails.
    fn exchange(&mut self, request: &[u8]) -> Result<Vec<u8>, TransportError>;

    /// Send an additive `KEEL\x02` query where firmware non-response yields `Ok(None)`.
    ///
    /// By default, any [`Self::exchange`] error maps to `Ok(None)` so older firmware
    /// without an additive opcode remains backward-compatible. Live transports override
    /// this so only reply timeouts map to `Ok(None)` while rejected malformed replies,
    /// disconnects, and write failures surface as `Err`.
    ///
    /// # Errors
    ///
    /// Returns [`TransportError`] when the transport fails fatally or the reply
    /// classifier rejects a malformed reply.
    fn exchange_optional(&mut self, request: &[u8]) -> Result<Option<Vec<u8>>, TransportError> {
        match self.exchange(request) {
            Ok(reply) => Ok(Some(reply)),
            Err(_) => Ok(None),
        }
    }
}

/// Reply kind identified in [`ProtocolDecodeError`] diagnostics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReplyKind {
    /// Status, arm, or stop reply (`KEEL\x02\x00`).
    Status,
    /// Extended diagnostics reply (`KEEL\x02\x0c`).
    Diagnostics,
    /// Scheduler timing diagnostics reply (`KEEL\x02\x05`).
    Timing,
    /// Configuration read/write reply (`KEEL\x02\x0a` / `KEEL\x02\x0b`).
    Config,
    /// Configuration persistence reply (`KEEL\x02\x0d`).
    Persistence,
    /// Trace summary or page reply (`KEEL\x02\x06` / `KEEL\x02\x07`).
    TraceSummary,
    /// Aligned trace target page reply (`KEEL\x02\x0e`).
    TraceTargets,
    /// Trace resume acknowledgment reply (`KEEL\x02\x08`).
    TraceResumeAck,
}

impl ReplyKind {
    /// Human-readable label for this reply kind.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Status => "status",
            Self::Diagnostics => "diagnostics",
            Self::Timing => "timing",
            Self::Config => "config",
            Self::Persistence => "persistence",
            Self::TraceSummary => "trace summary",
            Self::TraceTargets => "trace targets",
            Self::TraceResumeAck => "trace resume ack",
        }
    }
}

/// Zero-argument `KEEL\x02` request opcodes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum EmptyRequest {
    /// Read live status and issue a disarmed challenge (`0`).
    Status = 0,
    /// Stop the active balance session (`3`).
    Stop = 3,
    /// Read control-loop timing diagnostics (`5`).
    Timing = 5,
    /// Read frozen or capturing trace summary (`6`).
    TraceSummary = 6,
    /// Read active configuration (`10`).
    ConfigRead = 10,
    /// Read extended diagnostics (`12`).
    Diagnostics = 12,
    /// Read configuration persistence state (`13`).
    Persistence = 13,
}

impl EmptyRequest {
    /// Wire action byte for this request.
    #[must_use]
    pub const fn wire_code(self) -> u8 {
        self as u8
    }
}

/// Configuration operation opcodes (`10` = read, `11` = write).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ConfigOpcode {
    /// Read active configuration (`10`).
    Read = 10,
    /// Write active configuration (`11`).
    Write = 11,
}

impl ConfigOpcode {
    /// Wire operation byte for this configuration opcode.
    #[must_use]
    pub const fn wire_code(self) -> u8 {
        self as u8
    }
}

/// Error returned when a Keel v2 packet or argument fails boundary validation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProtocolDecodeError {
    /// Reply length, prefix, operation byte, or boolean byte was malformed.
    InvalidReplyShape {
        /// Reply kind that failed structural decoding.
        kind: ReplyKind,
    },
    /// Reply reported an invalid `(mode, stage)` combination.
    InvalidState {
        /// Reply kind carrying the invalid state.
        kind: ReplyKind,
        /// Wire arm mode byte.
        mode: u8,
        /// Wire stage byte.
        stage: u8,
    },
    /// Reply contained a `NaN` or infinite float value.
    NonFiniteReply {
        /// Reply kind containing non-finite floats.
        kind: ReplyKind,
    },
    /// Reply contained non-zero reserved bytes.
    NonZeroReserved {
        /// Reply kind containing non-zero reserved bytes.
        kind: ReplyKind,
    },
    /// Status reply did not accept the request.
    StatusNotAccepted,
    /// Controller is already armed so no disarmed challenge token is available.
    AlreadyArmed {
        /// Reported active arm mode wire byte.
        mode: u8,
    },
    /// Disarmed challenge token expired before arming.
    StaleChallengeToken,
    /// Arm request was rejected (stale challenge token or unready state).
    ArmRejected,
    /// Arm reply reported an unexpected armed mode.
    ArmModeMismatch {
        /// Requested arm mode.
        expected: ArmMode,
        /// Wire mode byte returned by firmware.
        actual: u8,
    },
    /// Timing reply contained an unknown stop cause byte.
    InvalidTimingStopCause(u8),
    /// Configuration reply carried an unexpected operation byte.
    UnexpectedConfigOpcode {
        /// Expected configuration operation.
        expected: ConfigOpcode,
        /// Wire operation byte received.
        actual: u8,
    },
    /// Configuration reply contained an unknown equilibrium mode byte.
    InvalidEquilibriumMode(u8),
    /// Firmware rejected the configuration persistence query.
    PersistenceRejected,
    /// Persistence reply carried an unknown lifecycle state byte.
    InvalidPersistenceState(u8),
    /// Persistence reply carried a nonzero saved revision without `has_saved_generation`.
    InvalidSavedGeneration(u32),
    /// Configuration override contained a non-finite float value.
    NonFiniteConfigOverride,
    /// Configuration write contained a non-finite float value.
    NonFiniteConfig,
    /// Initial trace summary reply reported a nonzero starting offset.
    TraceSummaryOffsetMismatch {
        /// Offset reported in the initial summary reply.
        actual: u16,
    },
    /// Trace page metadata did not match the initial snapshot header or expected offset.
    TracePageMismatch,
    /// Trace resume acknowledgment reply did not have the expected 64-byte length.
    TraceResumeAckLength {
        /// Actual byte length received.
        actual: usize,
    },
    /// Trace resume acknowledgment reply did not start with `KEEL\x02\x08`.
    TraceResumeAckPrefix,
    /// Trace resume acknowledgment reply had nonzero reserved bytes.
    TraceResumeAckReserved,
    /// Trace resume acknowledgment snapshot ID did not match the exported snapshot.
    TraceResumeAckIdMismatch {
        /// Snapshot ID acknowledged by host.
        expected: u32,
        /// Snapshot ID echoed by firmware.
        actual: u32,
    },
    /// Trace target page metadata did not match the trace snapshot or expected offset.
    TraceTargetsMismatch,
}

impl fmt::Display for ProtocolDecodeError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidReplyShape { kind } => {
                write!(formatter, "invalid Keel {} reply", kind.as_str())
            }
            Self::InvalidState { kind, mode, stage } => write!(
                formatter,
                "invalid Keel {} state (mode={mode}, stage={stage})",
                kind.as_str()
            ),
            Self::NonFiniteReply { kind } => {
                write!(
                    formatter,
                    "Keel {} reply contains non-finite values",
                    kind.as_str()
                )
            }
            Self::NonZeroReserved { kind } => {
                write!(formatter, "invalid Keel {} reserved bytes", kind.as_str())
            }
            Self::StatusNotAccepted => formatter.write_str("Keel status reply was not accepted"),
            Self::AlreadyArmed { mode } => write!(
                formatter,
                "Keel controller is already armed (mode={mode}); no disarmed challenge available"
            ),
            Self::StaleChallengeToken => formatter.write_str("stale Keel challenge token"),
            Self::ArmRejected => formatter
                .write_str("Keel rejected arm request (stale challenge token or unready state)"),
            Self::ArmModeMismatch { expected, actual } => write!(
                formatter,
                "Keel arm reply reported unexpected mode {actual} (expected {expected:?})"
            ),
            Self::InvalidTimingStopCause(code) => {
                write!(formatter, "invalid Keel timing stop cause ({code})")
            }
            Self::UnexpectedConfigOpcode { expected, actual } => write!(
                formatter,
                "wrong Keel config operation byte {actual} (expected {})",
                expected.wire_code()
            ),
            Self::InvalidEquilibriumMode(mode) => {
                write!(formatter, "invalid Keel equilibrium mode ({mode})")
            }
            Self::PersistenceRejected => {
                formatter.write_str("Keel rejected persistence status request")
            }
            Self::InvalidPersistenceState(state) => {
                write!(formatter, "invalid Keel persistence state ({state})")
            }
            Self::InvalidSavedGeneration(generation) => {
                write!(
                    formatter,
                    "invalid Keel persistence saved revision ({generation})"
                )
            }
            Self::NonFiniteConfigOverride => {
                formatter.write_str("Keel config override contains non-finite value")
            }
            Self::NonFiniteConfig => formatter.write_str("Keel config contains non-finite values"),
            Self::TraceSummaryOffsetMismatch { actual } => write!(
                formatter,
                "invalid Keel trace summary offset {actual} (expected 0)"
            ),
            Self::TracePageMismatch => formatter.write_str("stale or out-of-order Keel trace page"),
            Self::TraceResumeAckLength { actual } => write!(
                formatter,
                "invalid Keel trace resume reply length {actual} (expected 64)"
            ),
            Self::TraceResumeAckPrefix => {
                formatter.write_str("invalid Keel trace resume reply prefix")
            }
            Self::TraceResumeAckReserved => {
                formatter.write_str("invalid Keel trace resume reply reserved bytes")
            }
            Self::TraceResumeAckIdMismatch { expected, actual } => write!(
                formatter,
                "Keel trace resume acknowledgment snapshot ID mismatch (expected {expected}, got {actual})"
            ),
            Self::TraceTargetsMismatch => {
                formatter.write_str("stale or out-of-order Keel target page")
            }
        }
    }
}

impl std::error::Error for ProtocolDecodeError {}

/// Decoded Keel status reply (`KEEL\x02\x00` or arm/stop response).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Status {
    /// Whether the requested action was accepted.
    pub accepted: bool,
    /// Current arm mode (`0` = disarmed, `1` = handtest, `2` = ride).
    pub mode: u8,
    /// Current state-machine stage (`0` when disarmed, `0..=11` or `13` when armed).
    pub stage: u8,
    /// Reply timestamp / challenge token in 10 kHz system ticks.
    pub time_ticks: u32,
    /// Completed sample count.
    pub count: u32,
    /// Processed job count.
    pub processed: u32,
    /// Maximum observed solver work duration in microseconds.
    pub max_work_us: u32,
    /// Left footpad ADC voltage in volts.
    pub adc0: f32,
    /// Right footpad ADC voltage in volts.
    pub adc1: f32,
    /// Pitch angle in degrees.
    pub pitch_deg: f32,
    /// Electrical RPM.
    pub erpm: f32,
    /// Motor phase current in amps.
    pub iq_a: f32,
    /// Issued motor current command in amps.
    pub issued_a: f32,
    /// Battery bus voltage in volts.
    pub battery_v: f32,
    /// Disarmed preview current in amps.
    pub preview_a: f32,
    /// Roll angle in degrees.
    pub roll_deg: f32,
    /// Sample acquisition timestamp in 10 kHz system ticks.
    pub acquired_ticks: u32,
}

impl Status {
    /// Extract a disarmed challenge token when the status reply permits arming.
    ///
    /// # Errors
    ///
    /// Returns [`ProtocolDecodeError`] if the status request was rejected or the controller
    /// is already armed.
    pub fn challenge_token(&self) -> Result<ChallengeToken, ProtocolDecodeError> {
        if !self.accepted {
            return Err(ProtocolDecodeError::StatusNotAccepted);
        }
        if self.mode != 0 {
            return Err(ProtocolDecodeError::AlreadyArmed { mode: self.mode });
        }
        Ok(ChallengeToken::from_ticks(self.time_ticks))
    }
}

/// Single-use disarmed arming challenge token issued by `StatusReply`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChallengeToken {
    issued_at: SystemInstant,
}

impl ChallengeToken {
    /// Construct a challenge token directly from its raw tick timestamp.
    #[must_use]
    pub const fn from_ticks(ticks: u32) -> Self {
        Self {
            issued_at: SystemInstant::from_ticks(ticks),
        }
    }

    /// Raw 10 kHz tick timestamp carried by the challenge token.
    #[must_use]
    pub const fn ticks(self) -> u32 {
        self.issued_at.as_ticks()
    }

    /// Verify that the challenge token is still within firmware's `0.75 s` window
    /// relative to a reading of the same device clock.
    ///
    /// # Errors
    ///
    /// Returns [`ProtocolDecodeError::StaleChallengeToken`] if the challenge token has expired.
    pub const fn validate_fresh(self, now: SystemInstant) -> Result<Self, ProtocolDecodeError> {
        if now.wrapping_duration_since(self.issued_at).as_ticks() > CHALLENGE_MAX_AGE_TICKS {
            return Err(ProtocolDecodeError::StaleChallengeToken);
        }
        Ok(self)
    }
}

/// Decoded Keel extended diagnostics reply (`KEEL\x02\x0c`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Diagnostics {
    /// Current arm mode (`0..=2`).
    pub mode: u8,
    /// Current state-machine stage (`0` when disarmed, `0..=11` or `13` when armed).
    pub stage: u8,
    /// Diagnostic timestamp in 10 kHz system ticks.
    pub time_ticks: u32,
    /// Wheel linear speed in m/s.
    pub speed_mps: f32,
    /// Equilibrium sustaining current in amps.
    pub equilibrium_a: f32,
    /// Attitude control current in amps.
    pub attitude_a: f32,
    /// Active pushback angle in degrees.
    pub pushback_deg: f32,
    /// Headroom stability margin ratio.
    pub margin: f32,
    /// Motor duty ratio.
    pub duty: f32,
    /// Motor temperature in degrees Celsius.
    pub motor_c: f32,
    /// MOSFET temperature in degrees Celsius.
    pub fet_c: f32,
    /// Estimated hill grade percentage (`grade * 100`).
    pub load_pct: f32,
}

/// Decoded Keel runtime configuration (`KEEL\x02\x0a` / `KEEL\x02\x0b`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Config {
    /// Validated equilibrium mode.
    pub eq_mode: EquilibriumMode,
    /// Wheel radius in meters.
    pub radius_m: f32,
    /// Motor torque constant in N*m/A.
    pub kt: f32,
    /// Total rider + board mass in kilograms.
    pub mass_kg: f32,
    /// Wheel rotational inertia in kg*m^2.
    pub wheel_inertia: f32,
    /// Posture gain in degrees per unit grade.
    pub posture_gain: f32,
    /// Drive current limit in amps.
    pub drive_a: f32,
    /// Brake current limit in amps.
    pub brake_a: f32,
    /// Battery discharge current limit in amps.
    pub discharge_a: f32,
    /// Battery charge current limit in amps.
    pub charge_a: f32,
    /// Minimum voltage cutoff in volts.
    pub min_v: f32,
    /// Maximum voltage cutoff in volts.
    pub max_v: f32,
    /// Motor magnetic pole pairs.
    pub pole_pairs: u16,
}

impl Config {
    /// Construct a [`Config`] from an equilibrium mode, 11 scalar floats, and pole pairs.
    #[must_use]
    pub const fn from_values(eq_mode: EquilibriumMode, values: [f32; 11], pole_pairs: u16) -> Self {
        Self {
            eq_mode,
            radius_m: values[0],
            kt: values[1],
            mass_kg: values[2],
            wheel_inertia: values[3],
            posture_gain: values[4],
            drive_a: values[5],
            brake_a: values[6],
            discharge_a: values[7],
            charge_a: values[8],
            min_v: values[9],
            max_v: values[10],
            pole_pairs,
        }
    }

    /// Return the 11 floating-point configuration fields in wire order.
    #[must_use]
    pub const fn values(&self) -> [f32; 11] {
        [
            self.radius_m,
            self.kt,
            self.mass_kg,
            self.wheel_inertia,
            self.posture_gain,
            self.drive_a,
            self.brake_a,
            self.discharge_a,
            self.charge_a,
            self.min_v,
            self.max_v,
        ]
    }

    /// Canonical equilibrium mode name (`"physical"` or `"integral"`).
    #[must_use]
    pub const fn eq_mode_name(&self) -> &'static str {
        match self.eq_mode {
            EquilibriumMode::Physical => "physical",
            EquilibriumMode::Integral => "integral",
        }
    }

    /// Apply CLI overrides to this configuration, rejecting non-finite float values.
    ///
    /// # Errors
    ///
    /// Returns [`ProtocolDecodeError::NonFiniteConfigOverride`] if any provided float override is
    /// `NaN` or infinite.
    pub fn apply_overrides(&mut self, args: &ConfigArgs) -> Result<bool, ProtocolDecodeError> {
        let overrides = [
            args.radius_m,
            args.kt,
            args.mass_kg,
            args.wheel_inertia,
            args.posture_gain,
            args.drive_a,
            args.brake_a,
            args.discharge_a,
            args.charge_a,
            args.min_v,
            args.max_v,
        ];
        if overrides.into_iter().flatten().any(|v| !v.is_finite()) {
            return Err(ProtocolDecodeError::NonFiniteConfigOverride);
        }

        let changed = overrides.iter().any(Option::is_some)
            || args.pole_pairs.is_some()
            || args.eq_mode.is_some();

        let fields = [
            &mut self.radius_m,
            &mut self.kt,
            &mut self.mass_kg,
            &mut self.wheel_inertia,
            &mut self.posture_gain,
            &mut self.drive_a,
            &mut self.brake_a,
            &mut self.discharge_a,
            &mut self.charge_a,
            &mut self.min_v,
            &mut self.max_v,
        ];
        for (field, value) in fields.into_iter().zip(overrides) {
            if let Some(value) = value {
                *field = value;
            }
        }
        if let Some(value) = args.pole_pairs {
            self.pole_pairs = value;
        }
        if let Some(mode) = args.eq_mode {
            self.eq_mode = mode.into();
        }
        Ok(changed)
    }
}

/// Decoded EEPROM config persistence status (`KEEL\x02\x0d`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PersistenceStatus {
    /// Typed persistence lifecycle state.
    pub state: PersistenceState,
    /// Session-local configuration revision.
    pub generation: u32,
    /// Latest revision confirmed stored in EEPROM, if any.
    pub saved_generation: Option<u32>,
}

impl PersistenceStatus {
    /// Return the stable lowercase status label reported in CLI output.
    #[must_use]
    pub const fn label(self) -> &'static str {
        self.state.as_str()
    }
}

/// Durability state reported to the operator, including older devices without op 13.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PersistenceDurability {
    /// Firmware returned a validated persistence status.
    Known(PersistenceStatus),
    /// Older firmware did not respond to the additive persistence query.
    Unknown,
}

impl PersistenceDurability {
    /// Return `(status_label, generation_text, saved_generation_text)` for display formatting.
    #[must_use]
    pub fn display_fields(self) -> (&'static str, String, String) {
        match self {
            Self::Known(status) => (
                status.label(),
                status.generation.to_string(),
                status
                    .saved_generation
                    .map_or_else(|| "unknown".to_owned(), |value| value.to_string()),
            ),
            Self::Unknown => ("unknown", "unknown".to_owned(), "unknown".to_owned()),
        }
    }
}

/// Outcome of querying configuration persistence against firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PersistenceReadback {
    /// Firmware returned a valid persistence reply.
    Known(PersistenceStatus),
    /// Transport did not answer the additive query (older firmware).
    Unavailable,
    /// Firmware answered with malformed or invalid persistence bytes.
    Invalid(ProtocolDecodeError),
}

/// Timing stop cause reported by `TimingReply` (`KEEL\x02\x05`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum TimingStopCause {
    /// No timing stop has occurred.
    #[default]
    None = 0,
    /// Sensor acquisition watchdog triggered.
    Acquisition = 1,
    /// Command watchdog triggered.
    Command = 2,
    /// Consecutive IMU samples were skipped while armed.
    Skipped = 3,
    /// Worker job was superseded by a newer sample.
    Superseded = 4,
    /// Worker completion exceeded latency deadline.
    Late = 5,
    /// Lifecycle controller requested a timing stop.
    Lifecycle = 6,
}

impl TimingStopCause {
    /// Decode a wire stop-cause byte (`0..=6`).
    #[must_use]
    pub const fn from_wire_id(id: u8) -> Option<Self> {
        match id {
            0 => Some(Self::None),
            1 => Some(Self::Acquisition),
            2 => Some(Self::Command),
            3 => Some(Self::Skipped),
            4 => Some(Self::Superseded),
            5 => Some(Self::Late),
            6 => Some(Self::Lifecycle),
            _ => None,
        }
    }

    /// Raw wire code.
    #[must_use]
    pub const fn wire_code(self) -> u8 {
        self as u8
    }

    /// Human-readable stop cause label.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Acquisition => "acquisition",
            Self::Command => "command",
            Self::Skipped => "skipped",
            Self::Superseded => "superseded",
            Self::Late => "late",
            Self::Lifecycle => "lifecycle",
        }
    }
}

/// Validated Keel scheduler timing diagnostics (`KEEL\x02\x05`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Timing {
    /// Whether balancing is armed.
    pub armed: bool,
    /// Validated timing stop cause.
    pub stop: TimingStopCause,
    /// Completed sample count.
    pub count: u32,
    /// Maximum callback gap in 10 kHz ticks.
    pub max_callback_gap_ticks: u32,
    /// Maximum sensor period error in microseconds.
    pub max_period_error_us: u32,
    /// Period error event count.
    pub period_errors: u32,
    /// Maximum worker acquisition wait in 10 kHz ticks.
    pub max_wait_ticks: u32,
    /// Maximum frame age at completion in 10 kHz ticks.
    pub max_age_ticks: u32,
    /// Late frame count.
    pub late: u32,
    /// Skipped frame count.
    pub skipped: u32,
    /// Superseded frame count.
    pub superseded: u32,
    /// Maximum worker gap in 10 kHz ticks.
    pub max_worker_gap_ticks: u32,
    /// Worker gap event count.
    pub worker_gaps: u32,
    /// Callback gap event count.
    pub callback_gaps: u32,
    /// Minimum callback gap in 10 kHz ticks.
    pub min_callback_gap_ticks: u32,
    /// Maximum sensor period in microseconds.
    pub max_sensor_period_us: u32,
}

/// Format status and diagnostics into the canonical multi-line human summary.
#[must_use]
pub fn format_status(status: &Status, diagnostics: &Diagnostics) -> String {
    format!(
        "Keel: accepted={} mode={} stage={} time={}ticks\nfootpads adc0={:.3}V adc1={:.3}V pitch={:.2}° roll={:.2}° speed={:.2}m/s erpm={:.1}\ncurrents iq={:.2}A issued={:.2}A equilibrium={:.2}A preview={:.2}A attitude={:.2}A pushback={:.2}° margin={:.3} duty={:.3}\nbattery={:.2}V motor={:.1}°C FET={:.1}°C load={:.2}%",
        status.accepted,
        status.mode,
        status.stage,
        status.time_ticks,
        status.adc0,
        status.adc1,
        status.pitch_deg,
        status.roll_deg,
        diagnostics.speed_mps,
        status.erpm,
        status.iq_a,
        status.issued_a,
        diagnostics.equilibrium_a,
        status.preview_a,
        diagnostics.attitude_a,
        diagnostics.pushback_deg,
        diagnostics.margin,
        diagnostics.duty,
        status.battery_v,
        diagnostics.motor_c,
        diagnostics.fet_c,
        diagnostics.load_pct
    )
}

/// Format timing diagnostics into a concise human-readable report.
#[must_use]
pub fn format_timing(timing: &Timing) -> String {
    format!(
        "Keel timing: armed={} stop={} ({}) count={}\ncallback_gap_ticks={}..{} callback_gaps={} max_sensor_period_us={} max_period_error_us={} period_errors={}\nmax_wait_ticks={} max_age_ticks={} late={} skipped={} superseded={} max_worker_gap_ticks={} worker_gaps={}",
        timing.armed,
        timing.stop.wire_code(),
        timing.stop.as_str(),
        timing.count,
        timing.min_callback_gap_ticks,
        timing.max_callback_gap_ticks,
        timing.callback_gaps,
        timing.max_sensor_period_us,
        timing.max_period_error_us,
        timing.period_errors,
        timing.max_wait_ticks,
        timing.max_age_ticks,
        timing.late,
        timing.skipped,
        timing.superseded,
        timing.max_worker_gap_ticks,
        timing.worker_gaps
    )
}

/// Build a 6-byte zero-argument `KEEL\x02` request (`0`, `3`, `5`, `6`, `10`, `12`, `13`).
#[must_use]
pub fn empty_request(action: EmptyRequest) -> [u8; 6] {
    if action == EmptyRequest::Status {
        return StatusRequest.to_wire_bytes();
    }
    let bytes = KeelRequest {
        action: action.wire_code(),
        body: [0; 49],
    }
    .to_wire_bytes();
    [bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5]]
}

/// Build a 10-byte `KEEL\x02` arm request (`4` = handtest, `9` = ride) with challenge token.
#[must_use]
pub fn encode_arm_request(mode: ArmMode, token: ChallengeToken) -> [u8; 10] {
    let action = match mode {
        ArmMode::Handtest => 4,
        ArmMode::Ride => 9,
    };
    ArmCommand {
        action,
        token: token.ticks(),
    }
    .to_wire_bytes()
}

/// Encode a 56-byte `KEEL\x02\x0b` configuration write packet.
///
/// # Errors
///
/// Returns [`ProtocolDecodeError::NonFiniteConfig`] if any float field is non-finite.
pub fn encode_config_write(config: Config) -> Result<[u8; 56], ProtocolDecodeError> {
    if config.values().into_iter().any(|v| !v.is_finite()) {
        return Err(ProtocolDecodeError::NonFiniteConfig);
    }
    let payload = ConfigWritePayload {
        reserved_mode: 0,
        radius_m: config.radius_m,
        kt_nm_per_a: config.kt,
        mass_kg: config.mass_kg,
        wheel_inertia_kg_m2: config.wheel_inertia,
        posture_gain_deg_per_grade: config.posture_gain,
        drive_a: config.drive_a,
        brake_a: config.brake_a,
        discharge_a: config.discharge_a,
        charge_a: config.charge_a,
        min_v: config.min_v,
        max_v: config.max_v,
        pole_pairs: config.pole_pairs,
        reserved: [0; 2],
    }
    .to_wire_bytes();
    let mut bytes = [0; 56];
    bytes[..5].copy_from_slice(b"KEEL\x02");
    bytes[5] = ConfigOpcode::Write.wire_code();
    bytes[6] = config.eq_mode.wire_code();
    bytes[7..].copy_from_slice(&payload);
    Ok(bytes)
}

const fn is_valid_mode_stage(mode: u8, stage: u8) -> bool {
    match mode {
        0 => stage == 0,
        1 | 2 => stage <= 11 || stage == 13,
        _ => false,
    }
}

/// Decode and validate a 64-byte `StatusReply` (`KEEL\x02`).
///
/// # Errors
///
/// Returns [`ProtocolDecodeError`] on malformed length/prefix, invalid mode/stage bytes,
/// or non-finite float values.
pub fn decode_status(bytes: &[u8]) -> Result<Status, ProtocolDecodeError> {
    let reply = StatusReply::decode(bytes).ok_or(ProtocolDecodeError::InvalidReplyShape {
        kind: ReplyKind::Status,
    })?;
    if !is_valid_mode_stage(reply.mode, reply.stage) {
        return Err(ProtocolDecodeError::InvalidState {
            kind: ReplyKind::Status,
            mode: reply.mode,
            stage: reply.stage,
        });
    }
    if [
        reply.adc0,
        reply.adc1,
        reply.pitch,
        reply.erpm,
        reply.iq,
        reply.issued,
        reply.volts,
        reply.predicted,
        reply.roll,
    ]
    .into_iter()
    .any(|value| !value.is_finite())
    {
        return Err(ProtocolDecodeError::NonFiniteReply {
            kind: ReplyKind::Status,
        });
    }
    Ok(Status {
        accepted: reply.accepted,
        mode: reply.mode,
        stage: reply.stage,
        time_ticks: reply.time_ticks,
        count: reply.count,
        processed: reply.processed,
        max_work_us: reply.max_work_us,
        adc0: reply.adc0,
        adc1: reply.adc1,
        pitch_deg: reply.pitch,
        erpm: reply.erpm,
        iq_a: reply.iq,
        issued_a: reply.issued,
        battery_v: reply.volts,
        preview_a: reply.predicted,
        roll_deg: reply.roll,
        acquired_ticks: reply.acquired_ticks,
    })
}

/// Decode and validate an arm reply (`KEEL\x02\x04` or `KEEL\x02\x09`), rejecting
/// rejected/stale challenges or mismatched armed modes.
///
/// # Errors
///
/// Returns [`ProtocolDecodeError`] if the reply is malformed, `accepted == false`, or the
/// reported mode does not match `expected_mode`.
pub fn decode_arm_reply(
    bytes: &[u8],
    expected_mode: ArmMode,
) -> Result<Status, ProtocolDecodeError> {
    let status = decode_status(bytes)?;
    if !status.accepted {
        return Err(ProtocolDecodeError::ArmRejected);
    }
    let mode_wire_id = match expected_mode {
        ArmMode::Handtest => 1,
        ArmMode::Ride => 2,
    };
    if status.mode != mode_wire_id {
        return Err(ProtocolDecodeError::ArmModeMismatch {
            expected: expected_mode,
            actual: status.mode,
        });
    }
    Ok(status)
}

/// Decode and validate a 64-byte `DiagnosticsReply` (`KEEL\x02\x0c`).
///
/// # Errors
///
/// Returns [`ProtocolDecodeError`] on malformed length/operation byte, invalid state,
/// non-zero reserved bytes, or non-finite floats.
pub fn decode_diagnostics(bytes: &[u8]) -> Result<Diagnostics, ProtocolDecodeError> {
    let reply = DiagnosticsReply::decode(bytes).ok_or(ProtocolDecodeError::InvalidReplyShape {
        kind: ReplyKind::Diagnostics,
    })?;
    if !is_valid_mode_stage(reply.mode, reply.stage) {
        return Err(ProtocolDecodeError::InvalidState {
            kind: ReplyKind::Diagnostics,
            mode: reply.mode,
            stage: reply.stage,
        });
    }
    if reply.reserved != [0; 16] {
        return Err(ProtocolDecodeError::NonZeroReserved {
            kind: ReplyKind::Diagnostics,
        });
    }
    if [
        reply.speed,
        reply.equilibrium,
        reply.attitude,
        reply.pushback,
        reply.margin,
        reply.duty,
        reply.motor_c,
        reply.fet_c,
        reply.grade_x100,
    ]
    .into_iter()
    .any(|value| !value.is_finite())
    {
        return Err(ProtocolDecodeError::NonFiniteReply {
            kind: ReplyKind::Diagnostics,
        });
    }
    Ok(Diagnostics {
        mode: reply.mode,
        stage: reply.stage,
        time_ticks: reply.time_ticks,
        speed_mps: reply.speed,
        equilibrium_a: reply.equilibrium,
        attitude_a: reply.attitude,
        pushback_deg: reply.pushback,
        margin: reply.margin,
        duty: reply.duty,
        motor_c: reply.motor_c,
        fet_c: reply.fet_c,
        load_pct: reply.grade_x100,
    })
}

/// Decode and validate a 64-byte `TimingReply` (`KEEL\x02\x05`).
///
/// # Errors
///
/// Returns [`ProtocolDecodeError`] on malformed length, wrong operation byte, invalid boolean,
/// or invalid timing stop-cause byte.
pub fn decode_timing(bytes: &[u8]) -> Result<Timing, ProtocolDecodeError> {
    let reply = TimingReply::decode(bytes).ok_or(ProtocolDecodeError::InvalidReplyShape {
        kind: ReplyKind::Timing,
    })?;
    let stop = TimingStopCause::from_wire_id(reply.stop)
        .ok_or(ProtocolDecodeError::InvalidTimingStopCause(reply.stop))?;
    Ok(Timing {
        armed: reply.armed,
        stop,
        count: reply.count,
        max_callback_gap_ticks: reply.max_callback_gap_ticks,
        max_period_error_us: reply.max_period_error_us,
        period_errors: reply.period_errors,
        max_wait_ticks: reply.max_wait_ticks,
        max_age_ticks: reply.max_age_ticks,
        late: reply.late,
        skipped: reply.skipped,
        superseded: reply.superseded,
        max_worker_gap_ticks: reply.max_worker_gap_ticks,
        worker_gaps: reply.worker_gaps,
        callback_gaps: reply.callback_gaps,
        min_callback_gap_ticks: reply.min_callback_gap_ticks,
        max_sensor_period_us: reply.max_sensor_period_us,
    })
}

/// Decode and validate a 64-byte `ConfigReply` (`KEEL\x02\x0a` or `KEEL\x02\x0b`).
///
/// # Errors
///
/// Returns [`ProtocolDecodeError`] on malformed length, mismatched operation byte, invalid
/// equilibrium mode byte, non-zero reserved bytes, or non-finite floats.
pub fn decode_config(
    bytes: &[u8],
    expected_opcode: ConfigOpcode,
) -> Result<(bool, Config), ProtocolDecodeError> {
    let reply = ConfigReply::decode(bytes).ok_or(ProtocolDecodeError::InvalidReplyShape {
        kind: ReplyKind::Config,
    })?;
    if reply.operation != expected_opcode.wire_code() {
        return Err(ProtocolDecodeError::UnexpectedConfigOpcode {
            expected: expected_opcode,
            actual: reply.operation,
        });
    }
    let eq_mode = EquilibriumMode::from_wire_id(reply.mode)
        .ok_or(ProtocolDecodeError::InvalidEquilibriumMode(reply.mode))?;
    if reply.reserved != [0; 10] {
        return Err(ProtocolDecodeError::NonZeroReserved {
            kind: ReplyKind::Config,
        });
    }
    if [
        reply.radius_m,
        reply.kt_nm_per_a,
        reply.mass_kg,
        reply.wheel_inertia_kg_m2,
        reply.posture_gain_deg_per_grade,
        reply.drive_a,
        reply.brake_a,
        reply.discharge_a,
        reply.charge_a,
        reply.min_v,
        reply.max_v,
    ]
    .into_iter()
    .any(|value| !value.is_finite())
    {
        return Err(ProtocolDecodeError::NonFiniteReply {
            kind: ReplyKind::Config,
        });
    }
    Ok((
        reply.accepted,
        Config {
            eq_mode,
            radius_m: reply.radius_m,
            kt: reply.kt_nm_per_a,
            mass_kg: reply.mass_kg,
            wheel_inertia: reply.wheel_inertia_kg_m2,
            posture_gain: reply.posture_gain_deg_per_grade,
            drive_a: reply.drive_a,
            brake_a: reply.brake_a,
            discharge_a: reply.discharge_a,
            charge_a: reply.charge_a,
            min_v: reply.min_v,
            max_v: reply.max_v,
            pole_pairs: reply.pole_pairs,
        },
    ))
}

/// Decode and validate a 64-byte `PersistenceReply` (`KEEL\x02\x0d`).
///
/// # Errors
///
/// Returns [`ProtocolDecodeError`] on malformed length, wrong operation byte, rejected status,
/// invalid persistence state byte, non-zero reserved bytes, or invalid saved generation.
pub fn decode_config_persistence(bytes: &[u8]) -> Result<PersistenceStatus, ProtocolDecodeError> {
    let reply = PersistenceReply::decode(bytes).ok_or(ProtocolDecodeError::InvalidReplyShape {
        kind: ReplyKind::Persistence,
    })?;
    if !reply.accepted {
        return Err(ProtocolDecodeError::PersistenceRejected);
    }
    let state = PersistenceState::from_wire_id(reply.status)
        .ok_or(ProtocolDecodeError::InvalidPersistenceState(reply.status))?;
    if reply.reserved != [0; 47] {
        return Err(ProtocolDecodeError::NonZeroReserved {
            kind: ReplyKind::Persistence,
        });
    }
    if !reply.has_saved_generation && reply.saved_generation != 0 {
        return Err(ProtocolDecodeError::InvalidSavedGeneration(
            reply.saved_generation,
        ));
    }
    Ok(PersistenceStatus {
        state,
        generation: reply.generation,
        saved_generation: reply.has_saved_generation.then_some(reply.saved_generation),
    })
}

/// Classify a persistence query response into known, unavailable, or invalid.
#[must_use]
pub fn config_persistence_readback<E>(response: Result<Vec<u8>, E>) -> PersistenceReadback {
    match response {
        Ok(reply) => match decode_config_persistence(&reply) {
            Ok(status) => PersistenceReadback::Known(status),
            Err(error) => PersistenceReadback::Invalid(error),
        },
        Err(_) => PersistenceReadback::Unavailable,
    }
}
