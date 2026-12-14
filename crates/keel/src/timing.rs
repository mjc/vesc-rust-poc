//! Read-only timing history. Record the same events during disarmed previews so
//! the bench can expose scheduler jitter without requesting motor output.
use super::wire::TimingReply;
use super::{SystemTicks, TimestampTicks};
use keel_core::lifecycle::Frame;
use vesc_protocol::buffer::saturating_trunc_f32_to_u32;

const MAX_CALLBACK_GAP: SystemTicks = SystemTicks::from_ticks(30);
const MAX_WORKER_GAP: SystemTicks = SystemTicks::from_ticks(30);
const MAX_CLEAN_AGE: SystemTicks = SystemTicks::from_ticks(15);
const PERIOD_ERROR_THRESHOLD_US: f32 = 250.0;

#[derive(Clone, Copy, Default)]
#[repr(u8)]
pub(super) enum Cause {
    #[default]
    None = 0,
    Acquisition = 1,
    Command = 2,
    Skipped = 3,
    Superseded = 4,
    Late = 5,
    Lifecycle = 6,
}

impl Cause {
    pub(super) const fn wire_code(self) -> u8 {
        match self {
            Self::None => 0,
            Self::Acquisition => 1,
            Self::Command => 2,
            Self::Skipped => 3,
            Self::Superseded => 4,
            Self::Late => 5,
            Self::Lifecycle => 6,
        }
    }
}

#[derive(Default)]
pub(super) struct Timing {
    pub stop: Cause,
    max_callback_gap: SystemTicks,
    max_period_error_us: u32,
    period_errors: u32,
    max_wait: SystemTicks,
    max_age: SystemTicks,
    late: u32,
    skipped: u32,
    superseded: u32,
    max_worker_gap: SystemTicks,
    worker_gaps: u32,
    callback_gaps: u32,
    min_callback_gap: Option<SystemTicks>,
    max_sensor_period_us: u32,
    last_take: Option<TimestampTicks>,
}

impl Timing {
    pub fn acquire(&mut self, last: TimestampTicks, frame: &Frame) {
        let gap = frame.acquired.wrapping_duration_since(last);
        let period_us = frame.sample.dt.as_seconds() * 1e6;
        // This includes dispatch jitter and 100 us timestamp quantization.
        // Keep the 250 us threshold as a diagnostic, never a stop condition.
        let gap_us = gap.as_ticks().saturating_mul(100);
        let error = (period_us - f32::from(u16::try_from(gap_us).unwrap_or(u16::MAX))).abs();
        self.max_callback_gap = self.max_callback_gap.max(gap);
        self.min_callback_gap = Some(self.min_callback_gap.unwrap_or(gap).min(gap));
        self.max_sensor_period_us = self
            .max_sensor_period_us
            .max(saturating_trunc_f32_to_u32(period_us));
        self.max_period_error_us = self
            .max_period_error_us
            .max(saturating_trunc_f32_to_u32(error));
        self.period_errors = self
            .period_errors
            .saturating_add(u32::from(error > PERIOD_ERROR_THRESHOLD_US));
        self.callback_gaps = self
            .callback_gaps
            .saturating_add(u32::from(gap > MAX_CALLBACK_GAP));
    }

    pub fn take(&mut self, now: TimestampTicks, acquired: TimestampTicks, skipped: u32) {
        self.skipped = self.skipped.saturating_add(skipped);
        self.max_wait = self.max_wait.max(now.wrapping_duration_since(acquired));
        if let Some(last) = self.last_take.replace(now) {
            let gap = now.wrapping_duration_since(last);
            self.max_worker_gap = self.max_worker_gap.max(gap);
            self.worker_gaps = self
                .worker_gaps
                .saturating_add(u32::from(gap > MAX_WORKER_GAP));
        }
    }

    pub fn finish(&mut self, age: SystemTicks, superseded: bool) {
        self.max_age = self.max_age.max(age);
        self.late = self.late.saturating_add(u32::from(age > MAX_CLEAN_AGE));
        self.superseded = self.superseded.saturating_add(u32::from(superseded));
    }

    pub fn encode(&self, count: u32, armed: bool) -> [u8; 64] {
        TimingReply {
            armed,
            stop: self.stop.wire_code(),
            count,
            max_callback_gap_ticks: self.max_callback_gap.as_ticks(),
            max_period_error_us: self.max_period_error_us,
            period_errors: self.period_errors,
            max_wait_ticks: self.max_wait.as_ticks(),
            max_age_ticks: self.max_age.as_ticks(),
            late: self.late,
            skipped: self.skipped,
            superseded: self.superseded,
            max_worker_gap_ticks: self.max_worker_gap.as_ticks(),
            worker_gaps: self.worker_gaps,
            callback_gaps: self.callback_gaps,
            min_callback_gap_ticks: self
                .min_callback_gap
                .unwrap_or(SystemTicks::ZERO)
                .as_ticks(),
            max_sensor_period_us: self.max_sensor_period_us,
        }
        .to_wire_bytes()
    }
}
