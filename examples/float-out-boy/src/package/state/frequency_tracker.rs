use vescpkg_rs::prelude::{Frequency, Ratio, SampleRate, TimestampTicks};

pub(super) type FrequencyTracker = vescpkg_rs::SampleRateTracker;

pub(super) const TRACKING_POLICY: vescpkg_rs::SampleRateTrackingPolicy =
    vescpkg_rs::SampleRateTrackingPolicy::new(
        Frequency::from_hertz(1.0),
        1,
        Ratio::from_ratio_const(0.03),
    );

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct FrequencyTrackers {
    pub(super) main: FrequencyTracker,
    pub(super) imu: FrequencyTracker,
}

impl Default for FrequencyTrackers {
    fn default() -> Self {
        let epoch = TimestampTicks::from_ticks(0);
        Self {
            main: FrequencyTracker::new(
                crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
                epoch,
                TRACKING_POLICY,
            ),
            imu: FrequencyTracker::new(SampleRate::from_hertz(620.0), epoch, TRACKING_POLICY),
        }
    }
}

#[cfg(any(test, target_arch = "arm"))]
const TIMER_HZ: f32 = 14_000_000.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct LatencyTracker {
    latency: f32,
    latency_min: f32,
    excess_ms: f32,
    last_stamp: u32,
    first: bool,
}

impl Default for LatencyTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl LatencyTracker {
    pub(super) const fn new() -> Self {
        Self {
            latency: 0.0,
            latency_min: f32::INFINITY,
            excess_ms: 0.0,
            last_stamp: 0,
            first: true,
        }
    }

    #[cfg(any(test, target_arch = "arm"))]
    pub(super) fn reset(&mut self) {
        *self = Self::new();
    }

    #[cfg(any(test, target_arch = "arm"))]
    pub(super) fn update(
        &mut self,
        imu_ready: bool,
        timer_now: vescpkg_rs::TimerInstant,
        dt: vescpkg_rs::VescSeconds,
    ) {
        if !imu_ready {
            self.reset();
            return;
        }
        let now = timer_now.raw_ticks();
        if self.first {
            self.first = false;
            self.last_stamp = now;
            return;
        }
        let delta = now.wrapping_sub(self.last_stamp);
        let high = f32::from(u16::try_from(delta >> 16).unwrap_or(0));
        let low = f32::from(u16::try_from(delta & 0xffff).unwrap_or(0));
        let interval = (high * 65_536.0 + low) / TIMER_HZ;
        self.last_stamp = now;

        self.latency += interval - dt.as_seconds();
        if self.latency < self.latency_min {
            self.latency_min = self.latency;
        }
        self.excess_ms = (self.latency - self.latency_min) * 1_000.0;
    }

    pub(super) const fn excess_ms(self) -> f32 {
        self.excess_ms
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct BalanceFilterAccelSmoothing(pub(super) Ratio);

impl Default for BalanceFilterAccelSmoothing {
    fn default() -> Self {
        Self(balance_filter_accel_smoothing(SampleRate::from_hertz(
            620.0,
        )))
    }
}

pub(super) fn balance_filter_accel_smoothing(imu_frequency: SampleRate) -> Ratio {
    Ratio::from_ratio(vescpkg_rs::ema_alpha(
        Frequency::from_hertz(8.0),
        imu_frequency,
    ))
    .unwrap_or(Ratio::FULL)
}

#[cfg(any(test, target_arch = "arm"))]
pub(super) fn imu_start_frequency(configured: SampleRate) -> SampleRate {
    if configured.as_hertz() == 0.0 {
        // Refloat uses 620 Hz as an intentionally approximate seed on VESC
        // firmware 6.02, whose IMU sample-rate setting slot returns zero.
        SampleRate::from_hertz(620.0)
    } else {
        configured
    }
}
