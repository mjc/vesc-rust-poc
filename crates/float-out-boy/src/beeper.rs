//! Float Out Boy external-beeper sequencing.

pub(crate) use vescpkg_rs::DigitalOutputLevel as FloatOutBoyBeeperLevel;
use vescpkg_rs::{TimestampTicks, VescSeconds, WrappingTimer};

/// Source-defined alert sequences used by Float Out Boy's BMS paths.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FloatOutBoyBeeperAlert {
    Short(u8),
    Long(u8),
}

// Refloat main uses 0.05 and 0.25 seconds after `0274273c`.
const SHORT_BEEP_PERIOD: VescSeconds = VescSeconds::from_seconds(0.05);
const LONG_BEEP_PERIOD: VescSeconds = VescSeconds::from_seconds(0.25);

impl FloatOutBoyBeeperAlert {
    const fn sequence(self) -> (u8, VescSeconds) {
        match self {
            Self::Short(count) => (count.saturating_mul(2).saturating_add(1), SHORT_BEEP_PERIOD),
            Self::Long(count) => (count.saturating_mul(2).saturating_add(1), LONG_BEEP_PERIOD),
        }
    }
}

/// Float Out Boy's source-compatible external-beeper state machine.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct FloatOutBoyBeeper {
    enabled: bool,
    transitions: u8,
    period: VescSeconds,
    timer: WrappingTimer,
    now: TimestampTicks,
    pending_level: Option<FloatOutBoyBeeperLevel>,
}

impl Default for FloatOutBoyBeeper {
    fn default() -> Self {
        Self::new(crate::config::FloatOutBoyConfigImage::defaults().beeper_enabled())
    }
}

impl FloatOutBoyBeeper {
    pub(crate) const fn new(enabled: bool) -> Self {
        Self {
            enabled,
            transitions: 0,
            period: SHORT_BEEP_PERIOD,
            timer: WrappingTimer::started_at(TimestampTicks::from_ticks(0)),
            now: TimestampTicks::from_ticks(0),
            pending_level: None,
        }
    }

    pub(crate) fn sync_clock(&mut self, now: TimestampTicks) {
        self.now = now;
    }

    pub(crate) fn alert(&mut self, alert: FloatOutBoyBeeperAlert) {
        if !self.enabled || self.transitions != 0 {
            return;
        }

        (self.transitions, self.period) = alert.sequence();
        self.timer.restart(self.now);
    }

    pub(crate) fn set_enabled(&mut self, enabled: bool) {
        // Refloat's unused `beeper_enable` helper also drives low here, but
        // `configure` assigns the flag directly and can leave the pin high.
        // Keep the intended fail-safe behavior instead of reproducing that bug.
        if self.enabled && !enabled {
            self.pending_level = Some(FloatOutBoyBeeperLevel::Low);
        }
        self.enabled = enabled;
    }

    pub(crate) fn on(&mut self, force: bool) {
        if self.enabled && (force || self.transitions == 0) {
            self.pending_level = Some(FloatOutBoyBeeperLevel::High);
        }
    }

    pub(crate) fn off(&mut self, force: bool) {
        if force || (self.enabled && self.transitions == 0) {
            self.pending_level = Some(FloatOutBoyBeeperLevel::Low);
        }
    }

    pub(crate) fn take_level(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.pending_level.take()
    }

    pub(crate) fn tick_at(&mut self, now: TimestampTicks) -> Option<FloatOutBoyBeeperLevel> {
        self.now = now;
        if self.enabled && self.transitions != 0 && self.timer.older_than(now, self.period) {
            self.timer.restart(now);
            self.transitions = self.transitions.saturating_sub(1);
            self.pending_level = Some(if self.transitions & 1 == 1 {
                FloatOutBoyBeeperLevel::High
            } else {
                FloatOutBoyBeeperLevel::Low
            });
        }

        self.take_level()
    }

    #[cfg(test)]
    pub(crate) fn tick(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        const LOOP_TICKS: u32 = 100;
        self.tick_at(TimestampTicks::from_ticks(
            self.now.as_ticks().wrapping_add(LOOP_TICKS),
        ))
    }
}

#[cfg(test)]
mod tests;
