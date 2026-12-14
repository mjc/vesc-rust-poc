//! Read-only timing history. Record the same events during disarmed previews so
//! the bench can expose scheduler jitter without requesting motor output.
use super::wire::TimingReply;
use super::{Micros, TimestampUs};
use keel_core::lifecycle::Frame;
use vesc_protocol::buffer::saturating_trunc_f32_to_u32;

const MAX_CALLBACK_GAP: Micros = Micros::from_millis(3);
const MAX_WORKER_GAP: Micros = Micros::from_millis(3);
const MAX_CLEAN_AGE: Micros = Micros::from_micros(1500);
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

#[derive(Default)]
pub(super) struct Timing {
    pub stop: Cause,
    max_callback_gap: Micros,
    max_period_error: Micros,
    period_errors: u32,
    max_wait: Micros,
    max_age: Micros,
    late: u32,
    skipped: u32,
    superseded: u32,
    max_worker_gap: Micros,
    worker_gaps: u32,
    callback_gaps: u32,
    min_callback_gap: Option<Micros>,
    max_sensor_period: Micros,
    last_take: Option<TimestampUs>,
}

impl Timing {
    pub fn acquire(&mut self, last: TimestampUs, frame: &Frame) {
        let gap = TimestampUs::from_micros(frame.acquired_us).elapsed_since(last);
        let period = frame.sample.dt * 1e6;
        // This includes dispatch jitter and 100 us timestamp quantization.
        // Keep the 250 us threshold as a diagnostic, never a stop condition.
        let error = (period - f32::from(u16::try_from(gap.as_micros()).unwrap_or(u16::MAX))).abs();
        self.max_callback_gap = self.max_callback_gap.max(gap);
        self.min_callback_gap = Some(self.min_callback_gap.unwrap_or(gap).min(gap));
        self.max_sensor_period = self
            .max_sensor_period
            .max(Micros::from_micros(saturating_trunc_f32_to_u32(period)));
        self.max_period_error = self
            .max_period_error
            .max(Micros::from_micros(saturating_trunc_f32_to_u32(error)));
        self.period_errors = self
            .period_errors
            .saturating_add(u32::from(error > PERIOD_ERROR_THRESHOLD_US));
        self.callback_gaps = self
            .callback_gaps
            .saturating_add(u32::from(gap > MAX_CALLBACK_GAP));
    }

    pub fn take(&mut self, now: TimestampUs, acquired: TimestampUs, skipped: u32) {
        self.skipped = self.skipped.saturating_add(skipped);
        self.max_wait = self.max_wait.max(now.elapsed_since(acquired));
        if let Some(last) = self.last_take.replace(now) {
            let gap = now.elapsed_since(last);
            self.max_worker_gap = self.max_worker_gap.max(gap);
            self.worker_gaps = self
                .worker_gaps
                .saturating_add(u32::from(gap > MAX_WORKER_GAP));
        }
    }

    pub fn finish(&mut self, age: Micros, superseded: bool) {
        self.max_age = self.max_age.max(age);
        self.late = self.late.saturating_add(u32::from(age > MAX_CLEAN_AGE));
        self.superseded = self.superseded.saturating_add(u32::from(superseded));
    }

    pub fn encode(&self, count: u32, armed: bool) -> [u8; 64] {
        TimingReply {
            armed,
            stop: self.stop as u8,
            count,
            max_callback_gap: self.max_callback_gap.as_micros(),
            max_period_error: self.max_period_error.as_micros(),
            period_errors: self.period_errors,
            max_wait: self.max_wait.as_micros(),
            max_age: self.max_age.as_micros(),
            late: self.late,
            skipped: self.skipped,
            superseded: self.superseded,
            max_worker_gap: self.max_worker_gap.as_micros(),
            worker_gaps: self.worker_gaps,
            callback_gaps: self.callback_gaps,
            min_callback_gap: self.min_callback_gap.unwrap_or(Micros::ZERO).as_micros(),
            max_sensor_period: self.max_sensor_period.as_micros(),
        }
        .to_wire_bytes()
    }
}
