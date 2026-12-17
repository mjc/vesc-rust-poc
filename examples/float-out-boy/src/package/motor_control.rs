//! Float Out Boy package motor-output request, tone, and idle-brake state.
//!
//! This models the package-level mechanism in `vedderb/vesc_pkg` root
//! `src/motor_control.c`; the package retains ownership of its run-state mapping
//! and configured parking-brake/current values.

use core::num::{NonZeroU8, NonZeroU16};
use vescpkg_rs::{BrakeCurrent, DutyCycle, MotorCurrent, MotorOutput, WireByte};
use vescpkg_rs::{
    Current, Frequency, Rpm, SampleRate, SignedRatio, SystemInstant, TickDuration, VescSeconds,
};

const CURRENT_OFF_DELAY: VescSeconds = VescSeconds::from_seconds(0.05);
const ERPM_MOVING_THRESHOLD: Rpm = Rpm::from_revolutions_per_minute(10.0);

/// Package run-state distinctions consumed by motor-output policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorControlRunState {
    /// Apply zero current once, then leave disabled motor output untouched.
    Disabled,
    /// Apply package idle and parking-brake policy.
    Idle,
    /// Apply running motor requests and running idle fallback.
    Running,
}

/// Open byte value for package parking-brake policy.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct ParkingBrakeMode(u8);

impl ParkingBrakeMode {
    /// Keep the parking brake active whenever motor control is idle.
    pub const ALWAYS: Self = Self(0);
    /// Activate the parking brake only outside the running state.
    pub const IDLE: Self = Self(1);
    /// Never activate the parking brake.
    pub const NEVER: Self = Self(2);
}

impl From<u8> for ParkingBrakeMode {
    fn from(value: u8) -> Self {
        Self(value)
    }
}

impl From<ParkingBrakeMode> for u8 {
    fn from(value: ParkingBrakeMode) -> Self {
        value.0
    }
}

/// Validated finite motor-current clamp interval `[min, max]` in amperes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorCurrentBounds {
    min_amps: f32,
    max_amps: f32,
}

impl MotorCurrentBounds {
    /// Construct checked motor-current bounds, rejecting non-finite or inverted intervals.
    #[must_use]
    #[cfg(test)]
    pub const fn try_new(min: MotorCurrent, max: MotorCurrent) -> Option<Self> {
        let min_amps = min.current().as_amps();
        let max_amps = max.current().as_amps();
        if min_amps.is_finite() && max_amps.is_finite() && min_amps <= max_amps {
            Some(Self { min_amps, max_amps })
        } else {
            None
        }
    }

    /// Clamp a motor current request into `[min, max]`, mapping non-finite inputs to `0 A` clamped into bounds.
    #[must_use]
    pub fn clamp(self, current: MotorCurrent) -> MotorCurrent {
        let amps = current.current().as_amps();
        let finite = if amps.is_finite() { amps } else { 0.0 };
        MotorCurrent::new(Current::from_amps(
            finite.clamp(self.min_amps, self.max_amps),
        ))
    }
}

/// Allocation-free Float Out Boy motor-control state.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct MotorControl {
    disabled: bool,
    requested_current: Option<MotorCurrent>,
    parking_brake_active: bool,
    brake_timer_ticks: SystemInstant,
    tone: ToneState,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum ToneState {
    #[default]
    Silent,
    Continuous {
        wave: ToneWave,
    },
    Click {
        wave: ToneWave,
        transitions: NonZeroU8,
    },
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct ToneWave {
    half_period: NonZeroU16,
    remaining: NonZeroU16,
    high: bool,
    intensity: MotorCurrent,
}

impl ToneWave {
    fn advance(&mut self) -> bool {
        if let Some(remaining) = NonZeroU16::new(self.remaining.get().saturating_sub(1)) {
            self.remaining = remaining;
            return false;
        }
        self.remaining = self.half_period;
        self.high = !self.high;
        true
    }
}

impl ToneState {
    fn next_current(&mut self, requested: Option<MotorCurrent>) -> Option<MotorCurrent> {
        let wave = match self {
            Self::Silent => return None,
            Self::Continuous { wave } | Self::Click { wave, .. } => wave,
        };
        let requested = requested.map_or(Current::ZERO, MotorCurrent::current);
        let intensity = wave.intensity.current();
        let transitioned = wave.advance();
        let mut high = wave.high;
        if transitioned && let Self::Click { transitions, .. } = self {
            if let Some(next) = NonZeroU8::new(transitions.get().saturating_sub(1)) {
                *transitions = next;
            } else {
                // The final click sample always uses the low phase.
                *self = Self::Silent;
                high = false;
            }
        }
        Some(MotorCurrent::new(if high {
            requested + intensity
        } else {
            requested - intensity
        }))
    }
}

impl MotorControl {
    /// Build cleared motor-control state for tests.
    #[cfg(test)]
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Queue one motor-current request for the next apply pass.
    #[inline]
    pub fn request_current(&mut self, current: MotorCurrent) {
        self.requested_current = Some(current);
    }

    /// Start or update current-modulated motor tone output.
    pub fn play_tone(
        &mut self,
        frequency: Frequency,
        intensity: MotorCurrent,
        sample_rate: SampleRate,
    ) {
        let hz = frequency.as_hertz();
        let rate = sample_rate.as_hertz();
        if !hz.is_finite()
            || hz <= 0.0
            || !rate.is_finite()
            || rate <= 0.0
            || !intensity.is_finite()
        {
            self.stop_tone();
            return;
        }
        let half_period = rate / (hz * 2.0);
        if !half_period.is_finite() {
            self.stop_tone();
            return;
        }
        // Refloat's integer divider clamps a sub-tick half-period to one tick.
        let ticks = u16::try_from(vescpkg_rs::protocol_buffer::saturating_trunc_f32_to_u32(
            half_period,
        ))
        .unwrap_or(u16::MAX);
        let half_period = NonZeroU16::new(ticks).unwrap_or(NonZeroU16::MIN);
        let (remaining, high) = match self.tone {
            ToneState::Silent => (half_period, false),
            ToneState::Continuous { wave } | ToneState::Click { wave, .. } => (
                if wave.half_period == half_period {
                    wave.remaining
                } else {
                    half_period
                },
                wave.high,
            ),
        };
        self.tone = ToneState::Continuous {
            wave: ToneWave {
                half_period,
                remaining,
                high,
                intensity,
            },
        };
    }

    /// Stop current-modulated motor tone output.
    pub fn stop_tone(&mut self) {
        self.tone = ToneState::Silent;
    }

    /// Start the standard three-transition 350 Hz package click.
    #[expect(
        clippy::inline_always,
        reason = "keeps linked ARM package images compact"
    )]
    #[inline(always)]
    pub fn play_click(&mut self, current: WireByte, sample_rate: SampleRate) {
        if current.as_u8() != 0 {
            self.play_tone(
                Frequency::from_hertz(350.0),
                MotorCurrent::new(Current::from_amps(f32::from(current.as_u8()))),
                sample_rate,
            );
            if let ToneState::Continuous { wave } = self.tone {
                self.tone = ToneState::Click {
                    wave,
                    transitions: NonZeroU8::MIN.saturating_add(2),
                };
            }
        }
    }

    /// Apply and consume one queued current request.
    #[must_use]
    #[inline]
    pub fn apply_requested_current(&mut self, motor: &impl MotorOutput) -> bool {
        self.requested_current.take().is_some_and(|command| {
            motor.reset_timeout();
            motor.set_current_off_delay(CURRENT_OFF_DELAY).is_ok()
                && motor.set_current(command).is_ok()
        })
    }

    /// Apply one motor-control pass.
    #[cfg(test)]
    #[must_use]
    #[inline]
    pub fn apply(
        &mut self,
        motor: &impl MotorOutput,
        run_state: MotorControlRunState,
        abs_erpm: Rpm,
        system_time_ticks: SystemInstant,
        parking_brake_mode: ParkingBrakeMode,
        brake_current: MotorCurrent,
    ) -> bool {
        self.apply_with_current_bounds(
            motor,
            run_state,
            abs_erpm,
            system_time_ticks,
            parking_brake_mode,
            brake_current,
            None,
        )
    }

    /// Apply one motor-control pass, optionally clamping the final
    /// post-tone current request to `[min, max]` before calling `set_current`.
    #[expect(
        clippy::too_many_arguments,
        reason = "mirrors apply() with one optional post-tone current bound"
    )]
    #[inline]
    pub fn apply_with_current_bounds(
        &mut self,
        motor: &impl MotorOutput,
        run_state: MotorControlRunState,
        abs_erpm: Rpm,
        system_time_ticks: SystemInstant,
        parking_brake_mode: ParkingBrakeMode,
        brake_current: MotorCurrent,
        current_bounds: Option<MotorCurrentBounds>,
    ) -> bool {
        if run_state == MotorControlRunState::Disabled {
            if !self.disabled {
                let applied = motor.set_current(MotorCurrent::new(Current::ZERO)).is_ok();
                self.disabled = true;
                return applied;
            }
            return false;
        }

        self.disabled = false;
        if parking_brake_mode == ParkingBrakeMode::ALWAYS
            || parking_brake_mode == ParkingBrakeMode::IDLE
                && run_state == MotorControlRunState::Idle
                && abs_erpm < Rpm::from_revolutions_per_minute(50.0)
        {
            self.parking_brake_active = true;
        } else if parking_brake_mode == ParkingBrakeMode::NEVER
            || run_state == MotorControlRunState::Running
        {
            self.parking_brake_active = false;
        }

        if let Some(current) = self.tone.next_current(self.requested_current) {
            self.request_current(current);
        }

        if let (Some(requested), Some(bounds)) = (self.requested_current, current_bounds) {
            self.requested_current = Some(bounds.clamp(requested));
        }

        if self.apply_requested_current(motor) {
            return true;
        }

        motor.reset_timeout();
        if abs_erpm > ERPM_MOVING_THRESHOLD {
            self.brake_timer_ticks = system_time_ticks;
        }
        if system_time_ticks.wrapping_duration_since(self.brake_timer_ticks)
            > TickDuration::saturating_from_secs(1)
        {
            return motor.set_current(MotorCurrent::new(Current::ZERO)).is_ok();
        } else if self.parking_brake_active && abs_erpm < Rpm::from_revolutions_per_minute(2000.0) {
            motor.set_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(0.0)));
        } else {
            return motor
                .set_brake_current(BrakeCurrent::new(brake_current.current()))
                .is_ok();
        }
        true
    }
}

#[cfg(test)]
mod tests;
