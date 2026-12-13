//! Read-only timing history. Record the same events during disarmed previews so
//! the bench can expose scheduler jitter without requesting motor output.
use super::wire::TimingReply;
use keel_core::lifecycle::Frame;
use vesc_protocol::buffer::CursorError;
use vesc_protocol::buffer::saturating_trunc_f32_to_u32;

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
    max_callback_gap: u32,
    max_period_error: u32,
    period_errors: u32,
    max_wait: u32,
    max_age: u32,
    late: u32,
    skipped: u32,
    superseded: u32,
    max_worker_gap: u32,
    worker_gaps: u32,
    callback_gaps: u32,
    min_callback_gap: Option<u32>,
    max_sensor_period: u32,
    last_take: Option<u32>,
}

impl Timing {
    pub fn acquire(&mut self, last: u32, frame: &Frame) {
        let gap = frame.acquired_us.wrapping_sub(last);
        let period = frame.sample.dt * 1e6;
        // This includes dispatch jitter and 100 us timestamp quantization.
        // Keep the 250 us threshold as a diagnostic, never a stop condition.
        let error = (period - f32::from(u16::try_from(gap).unwrap_or(u16::MAX))).abs();
        self.max_callback_gap = self.max_callback_gap.max(gap);
        self.min_callback_gap = Some(self.min_callback_gap.unwrap_or(gap).min(gap));
        self.max_sensor_period = self
            .max_sensor_period
            .max(saturating_trunc_f32_to_u32(period));
        self.max_period_error = self
            .max_period_error
            .max(saturating_trunc_f32_to_u32(error));
        self.period_errors = self.period_errors.saturating_add(u32::from(error > 250.));
        self.callback_gaps = self.callback_gaps.saturating_add(u32::from(gap > 3000));
    }

    pub fn take(&mut self, now: u32, acquired: u32, skipped: u32) {
        self.skipped = self.skipped.saturating_add(skipped);
        self.max_wait = self.max_wait.max(now.wrapping_sub(acquired));
        if let Some(last) = self.last_take.replace(now) {
            let gap = now.wrapping_sub(last);
            self.max_worker_gap = self.max_worker_gap.max(gap);
            self.worker_gaps = self.worker_gaps.saturating_add(u32::from(gap > 3000));
        }
    }

    pub fn finish(&mut self, age: u32, superseded: bool) {
        self.max_age = self.max_age.max(age);
        self.late = self.late.saturating_add(u32::from(age > 1500));
        self.superseded = self.superseded.saturating_add(u32::from(superseded));
    }

    pub fn encode(&self, count: u32, armed: bool) -> Result<[u8; 64], CursorError> {
        Ok(TimingReply {
            armed,
            stop: self.stop as u8,
            count,
            max_callback_gap: self.max_callback_gap,
            max_period_error: self.max_period_error,
            period_errors: self.period_errors,
            max_wait: self.max_wait,
            max_age: self.max_age,
            late: self.late,
            skipped: self.skipped,
            superseded: self.superseded,
            max_worker_gap: self.max_worker_gap,
            worker_gaps: self.worker_gaps,
            callback_gaps: self.callback_gaps,
            min_callback_gap: self.min_callback_gap.unwrap_or(0),
            max_sensor_period: self.max_sensor_period,
        }
        .to_wire_bytes())
    }
}
