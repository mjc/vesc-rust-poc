//! Float Out Boy external-beeper sequencing.

use core::num::NonZeroU8;
pub(crate) use vescpkg_rs::DigitalOutputLevel as FloatOutBoyBeeperLevel;
use vescpkg_rs::{SystemInstant, TickDuration};

/// Source-defined alert sequences used by Float Out Boy's BMS paths.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FloatOutBoyBeeperAlert {
    Short(u8),
    Long(u8),
}

// Refloat main uses 0.05 and 0.25 seconds after `0274273c`.
const SHORT_BEEP_PERIOD: TickDuration = TickDuration::saturating_from_millis(50);
const LONG_BEEP_PERIOD: TickDuration = TickDuration::saturating_from_millis(250);

impl FloatOutBoyBeeperAlert {
    const fn schedule(self, started_at: SystemInstant) -> AlertSchedule {
        let (count, period) = match self {
            Self::Short(count) => (count, SHORT_BEEP_PERIOD),
            Self::Long(count) => (count, LONG_BEEP_PERIOD),
        };
        // `count.saturating_mul(2).saturating_add(1)` is always at least 1.
        let remaining_transitions = NonZeroU8::MIN.saturating_add(count.saturating_mul(2));
        AlertSchedule {
            remaining_transitions,
            period,
            timer: started_at,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct AlertSchedule {
    remaining_transitions: NonZeroU8,
    period: TickDuration,
    timer: SystemInstant,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BeeperState {
    Disabled,
    Idle,
    Alert(AlertSchedule),
}

/// Float Out Boy's source-compatible external-beeper state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FloatOutBoyBeeper {
    state: BeeperState,
    now: SystemInstant,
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
            state: if enabled {
                BeeperState::Idle
            } else {
                BeeperState::Disabled
            },
            now: SystemInstant::from_ticks(0),
            pending_level: None,
        }
    }

    pub(crate) fn sync_clock(&mut self, now: SystemInstant) {
        self.now = now;
    }

    pub(crate) fn alert(&mut self, alert: FloatOutBoyBeeperAlert) {
        if let BeeperState::Idle = self.state {
            self.state = BeeperState::Alert(alert.schedule(self.now));
        }
    }

    pub(crate) fn set_enabled(&mut self, enabled: bool) {
        // Refloat's unused `beeper_enable` helper also drives low here, but
        // `configure` assigns the flag directly and can leave the pin high.
        // Keep the intended fail-safe behavior instead of reproducing that bug.
        match (self.state, enabled) {
            (BeeperState::Disabled, true) => self.state = BeeperState::Idle,
            (BeeperState::Idle | BeeperState::Alert(_), false) => {
                self.pending_level = Some(FloatOutBoyBeeperLevel::Low);
                self.state = BeeperState::Disabled;
            }
            (BeeperState::Disabled, false) | (BeeperState::Idle | BeeperState::Alert(_), true) => {}
        }
    }

    pub(crate) fn on(&mut self, force: bool) {
        match self.state {
            BeeperState::Idle => self.pending_level = Some(FloatOutBoyBeeperLevel::High),
            BeeperState::Alert(_) if force => {
                self.pending_level = Some(FloatOutBoyBeeperLevel::High);
            }
            BeeperState::Disabled | BeeperState::Alert(_) => {}
        }
    }

    pub(crate) fn off(&mut self, force: bool) {
        match self.state {
            BeeperState::Idle => self.pending_level = Some(FloatOutBoyBeeperLevel::Low),
            BeeperState::Disabled | BeeperState::Alert(_) if force => {
                self.pending_level = Some(FloatOutBoyBeeperLevel::Low);
            }
            BeeperState::Disabled | BeeperState::Alert(_) => {}
        }
    }

    pub(crate) fn take_level(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.pending_level.take()
    }

    pub(crate) fn tick_at(&mut self, now: SystemInstant) -> Option<FloatOutBoyBeeperLevel> {
        self.now = now;
        if let BeeperState::Alert(schedule) = &mut self.state
            && now.wrapping_duration_since(schedule.timer) > schedule.period
        {
            schedule.timer = now;
            let next_remaining = schedule.remaining_transitions.get().saturating_sub(1);
            self.pending_level = Some(if next_remaining & 1 == 1 {
                FloatOutBoyBeeperLevel::High
            } else {
                FloatOutBoyBeeperLevel::Low
            });
            match NonZeroU8::new(next_remaining) {
                Some(remaining_transitions) => {
                    schedule.remaining_transitions = remaining_transitions;
                }
                None => self.state = BeeperState::Idle,
            }
        }

        self.take_level()
    }

    #[cfg(test)]
    pub(crate) fn tick(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.tick_at(
            self.now
                .wrapping_add(TickDuration::saturating_from_millis(10)),
        )
    }
}

#[cfg(test)]
mod tests;
