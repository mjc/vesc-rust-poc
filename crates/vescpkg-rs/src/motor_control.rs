//! Shared VESC package motor-output request, tone, and idle-brake state.
//!
//! This models the package-level mechanism in `vedderb/vesc_pkg` root
//! `src/motor_control.c`; packages retain ownership of their run-state mapping
//! and configured parking-brake/current values.

// TODO(vescpkg-rs): Move the root balance package's 50/200/2000 ERPM brake
// thresholds, one-second timer, 50 ms current-off delay, and 350 Hz
// four-transition click into package-supplied policy.

use crate::prelude::{
    BrakeCurrent, Current, CurrentOffDelay, DutyCycle, Frequency, MotorCurrent, Rpm,
    SYSTEM_TICK_RATE_HZ, SampleRate, SignedRatio, TimestampTicks, VescSeconds,
};
use crate::{MotorOutput, WireByte};

const CURRENT_OFF_DELAY: CurrentOffDelay = CurrentOffDelay::new(VescSeconds::from_seconds(0.05));
const ERPM_MOVING_THRESHOLD: Rpm = Rpm::from_revolutions_per_minute(10.0);

/// Package run-state distinctions consumed by shared motor-output policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorControlRunState {
    /// Apply zero current once, then leave disabled motor output untouched.
    Disabled,
    /// Apply package idle and parking-brake policy.
    Idle,
    /// Apply running motor requests and running idle fallback.
    Running,
}

/// Open byte value for VESC package parking-brake policy.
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
    pub const fn try_new(min: MotorCurrent, max: MotorCurrent) -> Option<Self> {
        let min_amps = min.current().as_amps();
        let max_amps = max.current().as_amps();
        if min_amps.is_finite() && max_amps.is_finite() && min_amps <= max_amps {
            Some(Self { min_amps, max_amps })
        } else {
            None
        }
    }

    /// Return the validated lower current bound.
    #[must_use]
    pub const fn min(self) -> MotorCurrent {
        MotorCurrent::new(Current::from_amps(self.min_amps))
    }

    /// Return the validated upper current bound.
    #[must_use]
    pub const fn max(self) -> MotorCurrent {
        MotorCurrent::new(Current::from_amps(self.max_amps))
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

/// Shared allocation-free VESC package motor-control state.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct MotorControl {
    disabled: bool,
    requested_current: Option<MotorCurrent>,
    parking_brake_active: bool,
    brake_timer_ticks: TimestampTicks,
    tone_ticks: u16,
    tone_counter: u16,
    tone_high: bool,
    tone_intensity: MotorCurrent,
    click_transitions_remaining: u8,
}

impl MotorControl {
    /// Build cleared motor-control state for tests and host fixtures.
    #[cfg(any(test, feature = "test-support"))]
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
        let half_period = sample_rate / (frequency * 2.0);
        if !half_period.is_finite() {
            self.stop_tone();
            return;
        }
        // Refloat's integer divider clamps a sub-tick half-period to one tick.
        let ticks = u16::try_from(crate::protocol_buffer::saturating_trunc_f32_to_u32(
            half_period,
        ))
        .unwrap_or(u16::MAX)
        .max(1);
        if ticks != self.tone_ticks {
            self.tone_ticks = ticks;
            self.tone_counter = ticks;
        }
        self.tone_intensity = intensity;
    }

    /// Stop current-modulated motor tone output.
    pub fn stop_tone(&mut self) {
        self.tone_ticks = 0;
        self.tone_high = false;
    }

    /// Start the standard four-transition 350 Hz package click.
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
            self.click_transitions_remaining = 4;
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

    /// Apply one shared package motor-control pass.
    #[must_use]
    #[inline]
    pub fn apply(
        &mut self,
        motor: &impl MotorOutput,
        run_state: MotorControlRunState,
        abs_erpm: Rpm,
        system_time_ticks: TimestampTicks,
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

    /// Apply one shared package motor-control pass, optionally clamping the final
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
        system_time_ticks: TimestampTicks,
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

        if self.tone_ticks > 0 {
            self.tone_counter = self.tone_counter.saturating_sub(1);
            if self.tone_counter == 0 {
                self.tone_counter = self.tone_ticks;
                self.tone_high = !self.tone_high;
                self.click_transitions_remaining =
                    self.click_transitions_remaining.saturating_sub(1);
                if self.click_transitions_remaining == 1 {
                    self.stop_tone();
                }
            }
            let requested = self
                .requested_current
                .map_or(Current::ZERO, MotorCurrent::current);
            let tone = self.tone_intensity.current();
            let next = if self.tone_high {
                requested + tone
            } else {
                requested - tone
            };
            self.request_current(MotorCurrent::new(next));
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
        if system_time_ticks
            .wrapping_duration_since(self.brake_timer_ticks)
            .as_ticks()
            > crate::protocol_buffer::truncating_u64_to_u32(SYSTEM_TICK_RATE_HZ)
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

    /// Override tone timing for saturation characterizations.
    #[cfg(feature = "test-support")]
    pub fn set_tone_phase_for_test(&mut self, ticks: u16, counter: u16) {
        self.tone_ticks = ticks;
        self.tone_counter = counter;
    }

    /// Return the tone counter for characterizations.
    #[cfg(feature = "test-support")]
    #[must_use]
    pub const fn tone_counter_for_test(self) -> u16 {
        self.tone_counter
    }
}
