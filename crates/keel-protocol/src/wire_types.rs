#![forbid(unsafe_code)]

//! Fixed wire layouts for the version 2 Keel app-data protocol.

/// Status response (`KEEL\x02`).
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2], endian = "le")]
pub struct StatusReply {
    /// Whether the requested action was accepted.
    pub accepted: bool,
    /// Current arm mode.
    pub mode: u8,
    /// Current state-machine stage.
    pub stage: u8,
    /// Reply challenge time in system ticks.
    pub time_ticks: u32,
    /// Completed control count.
    pub count: u32,
    /// Processed frame count.
    pub processed: u32,
    /// Maximum observed work time.
    pub max_work_us: u32,
    /// ADC 0 reading.
    pub adc0: f32,
    /// ADC 1 reading.
    pub adc1: f32,
    /// Pitch in radians, negated by the encoder.
    pub pitch: f32,
    /// Electrical RPM.
    pub erpm: f32,
    /// Motor current.
    pub iq: f32,
    /// Issued current.
    pub issued: f32,
    /// Bus voltage.
    pub volts: f32,
    /// Predicted pitch.
    pub predicted: f32,
    /// Roll in radians.
    pub roll: f32,
    /// Sample acquisition timestamp in system ticks.
    pub acquired_ticks: u32,
}

/// Configuration response (`KEEL\x02`, operation 10 or 11).
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2], endian = "le")]
pub struct ConfigReply {
    /// Operation identifier.
    pub operation: u8,
    /// Whether a write was accepted.
    pub accepted: bool,
    /// Equilibrium mode.
    pub mode: u8,
    /// Board radius in meters.
    pub radius_m: f32,
    /// Motor torque constant.
    pub kt_nm_per_a: f32,
    /// Board mass in kilograms.
    pub mass_kg: f32,
    /// Wheel inertia in kilograms square meters.
    pub wheel_inertia_kg_m2: f32,
    /// Posture gain in degrees per grade.
    pub posture_gain_deg_per_grade: f32,
    /// Drive current limit.
    pub drive_a: f32,
    /// Brake current limit.
    pub brake_a: f32,
    /// Discharge current limit.
    pub discharge_a: f32,
    /// Charge current limit.
    pub charge_a: f32,
    /// Minimum voltage.
    pub min_v: f32,
    /// Maximum voltage.
    pub max_v: f32,
    /// Motor pole pairs.
    pub pole_pairs: u16,
    /// Reserved zero bytes.
    pub reserved: [u8; 10],
}

/// Configuration persistence response (`KEEL\x02\x0d`).
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2, 13], endian = "le")]
pub struct PersistenceReply {
    /// Whether the request was accepted.
    pub accepted: bool,
    /// Current persistence status code.
    pub status: u8,
    /// Session-local configuration revision.
    pub generation: u32,
    /// Whether `saved_generation` identifies a revision known to be in EEPROM.
    pub has_saved_generation: bool,
    /// Latest Keel config revision known to be stored in EEPROM.
    pub saved_generation: u32,
    /// Reserved zero bytes.
    pub reserved: [u8; 47],
}

/// Configuration write body following its equilibrium byte.
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(endian = "le")]
pub struct ConfigWritePayload {
    /// Reserved mode byte, required to be zero by the protocol.
    pub reserved_mode: u8,
    /// Board radius in meters.
    pub radius_m: f32,
    /// Motor torque constant.
    pub kt_nm_per_a: f32,
    /// Board mass in kilograms.
    pub mass_kg: f32,
    /// Wheel inertia in kilograms square meters.
    pub wheel_inertia_kg_m2: f32,
    /// Posture gain in degrees per grade.
    pub posture_gain_deg_per_grade: f32,
    /// Drive current limit.
    pub drive_a: f32,
    /// Brake current limit.
    pub brake_a: f32,
    /// Discharge current limit.
    pub discharge_a: f32,
    /// Charge current limit.
    pub charge_a: f32,
    /// Minimum voltage.
    pub min_v: f32,
    /// Maximum voltage.
    pub max_v: f32,
    /// Motor pole pairs.
    pub pole_pairs: u16,
    /// Reserved trailing bytes required to be zero.
    pub reserved: [u8; 2],
}

impl ConfigWritePayload {
    /// Decode the fixed payload and enforce its reserved-byte invariant.
    ///
    /// # Errors
    ///
    /// Returns [`super::DecodeError::Shape`] when `bytes` does not have the expected length, or
    /// [`super::DecodeError::Reserved`] when any reserved byte is non-zero.
    pub fn decode_validated(bytes: &[u8]) -> Result<Self, super::DecodeError> {
        let value = Self::decode(bytes).ok_or(super::DecodeError::Shape)?;
        if value.reserved_mode != 0 || value.reserved != [0; 2] {
            return Err(super::DecodeError::Reserved);
        }
        Ok(value)
    }
}

/// Diagnostics response (`KEEL\x02\x0c`).
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2, 12], endian = "le")]
pub struct DiagnosticsReply {
    /// Current arm mode.
    pub mode: u8,
    /// Current state-machine stage.
    pub stage: u8,
    /// Diagnostic timestamp in system ticks.
    pub time_ticks: u32,
    /// Speed.
    pub speed: f32,
    /// Equilibrium estimate.
    pub equilibrium: f32,
    /// Attitude.
    pub attitude: f32,
    /// Pushback.
    pub pushback: f32,
    /// Stability margin.
    pub margin: f32,
    /// Duty cycle.
    pub duty: f32,
    /// Motor temperature.
    pub motor_c: f32,
    /// FET temperature.
    pub fet_c: f32,
    /// Grade multiplied by 100.
    pub grade_x100: f32,
    /// Reserved zero bytes.
    pub reserved: [u8; 16],
}

/// Timing response (`KEEL\x02\x05`).
#[derive(Debug, Clone, Copy, Default, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2, 5], endian = "le")]
pub struct TimingReply {
    /// Whether balancing is armed.
    pub armed: bool,
    /// Stop cause.
    pub stop: u8,
    /// Completed count.
    pub count: u32,
    /// Maximum callback gap in system ticks.
    pub max_callback_gap_ticks: u32,
    /// Maximum period error in microseconds.
    pub max_period_error_us: u32,
    /// Period error count.
    pub period_errors: u32,
    /// Maximum acquisition wait in system ticks.
    pub max_wait_ticks: u32,
    /// Maximum frame age in system ticks.
    pub max_age_ticks: u32,
    /// Late frame count.
    pub late: u32,
    /// Skipped frame count.
    pub skipped: u32,
    /// Superseded frame count.
    pub superseded: u32,
    /// Maximum worker gap in system ticks.
    pub max_worker_gap_ticks: u32,
    /// Worker gap count.
    pub worker_gaps: u32,
    /// Callback gap count.
    pub callback_gaps: u32,
    /// Minimum callback gap in system ticks.
    pub min_callback_gap_ticks: u32,
    /// Maximum sensor period in microseconds.
    pub max_sensor_period_us: u32,
}

/// One 24 byte trace record.
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(endian = "le")]
pub struct TraceRow {
    /// Acquisition timestamp in system ticks.
    pub time_ticks: u32,
    /// Sample period in microseconds, rounded and saturated to signed 16 bit.
    pub period_us: i16,
    /// Age of the previous issued command in system ticks, or `u16::MAX` when absent.
    pub command_age_ticks: u16,
    /// Quantized pitch.
    pub pitch: i16,
    /// Quantized angular rate.
    pub rate: i16,
    /// Quantized speed.
    pub speed: i16,
    /// Quantized ERPM.
    pub erpm: i16,
    /// Quantized motor current.
    pub iq: i16,
    /// Quantized issued current.
    pub amps: i16,
    /// Quantized ADC 0.
    pub adc0: i16,
    /// Quantized ADC 1.
    pub adc1: i16,
}

/// Trace summary response (`KEEL\x02\x06`).
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2, 6], endian = "le")]
pub struct TraceSummaryReply {
    /// Whether a stop code is present.
    pub stopped: bool,
    /// Stop code, or zero.
    pub stop: u8,
    /// Snapshot identifier.
    pub id: u32,
    /// Number of rows in the frozen snapshot.
    pub row_count: u16,
    /// Requested first row offset.
    pub offset: u16,
    /// Up to two packed 24 byte rows; unused bytes remain zero.
    pub rows: [u8; 48],
}

/// Trace page request header used by action 7.
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2, 7], endian = "le")]
pub struct TracePageHeader {
    /// Snapshot identifier.
    pub id: u32,
    /// Requested row offset.
    pub offset: u16,
}

/// Target trace page request header used by action 14.
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2, 14], endian = "le")]
pub struct TraceTargetsHeader {
    /// Snapshot identifier.
    pub id: u32,
    /// Requested row offset.
    pub offset: u16,
}

/// Trace resume request used by action 8.
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2, 8], endian = "le")]
pub struct TraceResumeRequest {
    /// Frozen snapshot identifier to acknowledge.
    pub id: u32,
}

/// Trace resume acknowledgment reply (`KEEL\x02\x08`).
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2, 8], endian = "le")]
pub struct TraceResumeReply {
    /// Reserved bytes before the echoed snapshot identifier.
    pub reserved_head: [u8; 2],
    /// Echoed frozen snapshot identifier.
    pub id: u32,
    /// Reserved trailing bytes.
    pub reserved_tail: [u8; 52],
}

impl TraceResumeReply {
    /// Build a canonical zero-reserved resume acknowledgment for `id`.
    #[must_use]
    pub const fn for_id(id: u32) -> Self {
        Self {
            reserved_head: [0; 2],
            id,
            reserved_tail: [0; 52],
        }
    }
}

/// Target values for up to 24 rows of a frozen trace.
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2, 14], endian = "le")]
pub struct TraceTargetsReply {
    /// Whether a stop code is present.
    pub stopped: bool,
    /// Stop code, or zero.
    pub stop: u8,
    /// Snapshot identifier.
    pub id: u32,
    /// Number of rows in the frozen snapshot.
    pub row_count: u16,
    /// Requested first row offset.
    pub offset: u16,
    /// Up to 24 little-endian `i16` targets. Unused slots use `i16::MIN`.
    pub rows: [u8; 48],
}

/// Standard action zero request.
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2, 0])]
pub struct StatusRequest;

/// Zero-argument `KEEL\x02` action request header.
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2], endian = "le")]
pub struct ActionRequest {
    /// Action identifier.
    pub action: u8,
}

/// Arm request for handtest action 4 or ride action 9.
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2], endian = "le")]
pub struct ArmCommand {
    /// Action (`4` or `9`).
    pub action: u8,
    /// Challenge token.
    pub token: u32,
}

/// `KEEL\x02` control request envelope for actions with fixed scalar bodies.
#[derive(Debug, Clone, Copy, PartialEq, vesc_protocol::VescMessage)]
#[vesc_message(prefix = [b'K', b'E', b'E', b'L', 2], endian = "le")]
pub struct KeelRequest {
    /// Action identifier.
    pub action: u8,
    /// Opaque action body, including config and trace arguments.
    pub body: [u8; 49],
}
