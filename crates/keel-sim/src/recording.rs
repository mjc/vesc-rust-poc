//! Typed host import for Keel trace recordings.

use keel_trace::{TraceCsvError, TraceSnapshot, read_trace_csv};
use vescpkg_rs_units::mechanics::{Angle, AngularVelocity, Current, Seconds, Speed};
use vescpkg_rs_units::{Rpm, Voltage};

/// One imported Keel sample with stable row identity and typed measurements.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TraceSample {
    /// Zero-based row position in the original recording.
    pub row_index: usize,
    /// Elapsed time from the first row, unwrapped across the firmware tick rollover.
    pub time: Seconds,
    /// Recorded sample period, or `None` when the CSV header omitted it.
    pub sample_period: Option<Seconds>,
    /// Previous motor-command age in system ticks, when recorded.
    pub command_age_ticks: Option<u16>,
    /// Time at which the preceding motor command was issued, relative to the first sample.
    /// Unknown when command age was absent or saturated.
    pub command_time: Option<Seconds>,
    /// Recorded deck pitch angle.
    pub pitch: Angle,
    /// Ride target pitch associated with the most recently issued command, when recorded.
    pub target_pitch: Option<Angle>,
    /// Braking authority marker, distinct from measured and commanded current.
    pub brake_current: Option<Current>,
    /// Whether firmware recorded parked zero duty.
    pub park_zero_duty: Option<bool>,
    /// Recorded deck pitch angular rate.
    pub pitch_rate: AngularVelocity,
    /// Recorded wheel linear speed.
    pub speed: Speed,
    /// Recorded electrical RPM.
    pub erpm: Rpm,
    /// Measured motor phase current (`iq_a`).
    pub measured_motor_current: Current,
    /// Previously requested motor phase current (`cmd_a`).
    pub commanded_motor_current: Current,
    /// Left footpad voltage, when recorded.
    pub left_pad_voltage: Option<Voltage>,
    /// Right footpad voltage, when recorded.
    pub right_pad_voltage: Option<Voltage>,
}

/// A Keel trace recording imported for host simulation or diagnostics.
#[derive(Clone, Debug, PartialEq)]
pub struct TraceRecording {
    snapshot_id: u32,
    stopped: bool,
    stop_reason: u8,
    samples: Vec<TraceSample>,
}

/// Why a trace recording could not be imported into simulation time.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TraceImportError {
    /// The shared Keel CSV decoder rejected the recording.
    Csv(TraceCsvError),
    /// A row moved backward by an ambiguous amount in the wrapping u32 clock.
    AmbiguousClockOrder {
        /// Zero-based row whose timestamp could not be ordered.
        row_index: usize,
        /// Wrapping delta from the preceding row.
        delta_ticks: u32,
    },
}

impl core::fmt::Display for TraceImportError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Csv(error) => write!(f, "{error}"),
            Self::AmbiguousClockOrder {
                row_index,
                delta_ticks,
            } => write!(
                f,
                "Keel trace row {row_index} has ambiguous clock ordering ({delta_ticks} ticks)"
            ),
        }
    }
}

impl core::error::Error for TraceImportError {}

impl From<TraceCsvError> for TraceImportError {
    fn from(error: TraceCsvError) -> Self {
        Self::Csv(error)
    }
}

impl TraceRecording {
    /// Parse a trace CSV through the shared recording decoder and unwrap its 32-bit clock.
    ///
    /// # Errors
    ///
    /// Returns [`TraceImportError::Csv`] for malformed or unsupported recordings and
    /// [`TraceImportError::AmbiguousClockOrder`] when adjacent rows cannot be ordered
    /// within half of the wrapping clock period.
    pub fn from_csv(input: &str) -> Result<Self, TraceImportError> {
        let snapshot = read_trace_csv(input)?;
        Self::from_snapshot(snapshot)
    }

    fn from_snapshot(snapshot: TraceSnapshot) -> Result<Self, TraceImportError> {
        let mut samples = Vec::with_capacity(snapshot.count);
        let mut elapsed_seconds = 0.0_f64;
        let mut previous_tick = None;

        for (row_index, row) in snapshot.rows.into_iter().enumerate() {
            if let Some(previous) = previous_tick {
                let delta_ticks = row.time_ticks.wrapping_sub(previous);
                if delta_ticks >= (1_u32 << 31) {
                    return Err(TraceImportError::AmbiguousClockOrder {
                        row_index,
                        delta_ticks,
                    });
                }
                elapsed_seconds += f64::from(delta_ticks) / 10_000.0;
            }
            previous_tick = Some(row.time_ticks);

            samples.push(TraceSample {
                row_index,
                time: Seconds::from_seconds(elapsed_seconds),
                sample_period: row
                    .dt_s
                    .map(|value| Seconds::from_seconds(f64::from(value))),
                command_age_ticks: row.cmd_age_ticks,
                command_time: row
                    .cmd_age_ticks
                    .filter(|age| *age != u16::MAX - 1)
                    .map(|age| Seconds::from_seconds(elapsed_seconds - f64::from(age) / 10_000.0)),
                pitch: Angle::from_radians(f64::from(row.pitch_rad)),
                target_pitch: row
                    .target_pitch_rad
                    .map(|value| Angle::from_radians(f64::from(value))),
                brake_current: row
                    .brake_a
                    .map(|value| Current::from_amps(f64::from(value))),
                park_zero_duty: row.park_zero_duty,
                pitch_rate: AngularVelocity::from_radians_per_second(f64::from(row.rate_rad_s)),
                speed: Speed::from_meters_per_second(f64::from(row.speed_mps)),
                erpm: Rpm::from_revolutions_per_minute(row.erpm),
                measured_motor_current: Current::from_amps(f64::from(row.iq_a)),
                commanded_motor_current: Current::from_amps(f64::from(row.cmd_a)),
                left_pad_voltage: row.adc0_v.map(Voltage::from_volts),
                right_pad_voltage: row.adc1_v.map(Voltage::from_volts),
            });
        }

        Ok(Self {
            snapshot_id: snapshot.id,
            stopped: snapshot.stopped,
            stop_reason: snapshot.stop_reason,
            samples,
        })
    }

    /// Firmware snapshot identifier, or zero for a legacy CSV without metadata.
    #[must_use]
    pub const fn snapshot_id(&self) -> u32 {
        self.snapshot_id
    }

    /// Whether firmware froze the snapshot due to a stop condition.
    #[must_use]
    pub const fn stopped(&self) -> bool {
        self.stopped
    }

    /// Firmware stop code, or zero when absent.
    #[must_use]
    pub const fn stop_reason(&self) -> u8 {
        self.stop_reason
    }

    /// Rows in original oldest-first order.
    #[must_use]
    pub fn samples(&self) -> &[TraceSample] {
        &self.samples
    }
}
