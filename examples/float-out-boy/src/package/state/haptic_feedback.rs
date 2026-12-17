use core::num::NonZeroU32;

use crate::config::FloatOutBoyHapticConfig;
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState, FloatOutBoySetpointAdjustment};
use vescpkg_rs::{AudioChannel, Frequency, Ratio, SampleRate, Speed, SystemInstant, Voltage};
use vescpkg_rs::{
    HapticBeatDuration, HapticPlayback, HapticPulsePattern, HapticPulsePlayer, HapticStrengthCurve,
    haptic_strength_scale,
};

const TONE_LENGTH_TICKS: u32 = 1_000;
const TONE_LENGTH: HapticBeatDuration = match HapticBeatDuration::from_ticks(TONE_LENGTH_TICKS) {
    Some(duration) => duration,
    None => panic!("VESC haptic tone length must be nonzero"),
};

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct HapticFeedbackInput {
    pub(super) run_state: FloatOutBoyRunState,
    pub(super) mode: FloatOutBoyMode,
    pub(super) setpoint_adjustment: FloatOutBoySetpointAdjustment,
    pub(super) duty_cycle: Ratio,
    pub(super) duty_solid_threshold: Ratio,
    pub(super) speed: Speed,
    pub(super) current_saturation: f32,
    pub(super) fatal_error: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum HapticFeedbackType {
    DutySpeed,
    DutyContinuous,
    ErrorTemperature,
    ErrorVoltage,
    ErrorFatal,
}

impl HapticFeedbackType {
    const fn beats(self) -> u32 {
        match self {
            Self::DutySpeed => 2,
            Self::DutyContinuous => 0,
            Self::ErrorTemperature => 6,
            Self::ErrorVoltage => 8,
            Self::ErrorFatal => 10,
        }
    }

    const fn pattern(self) -> HapticPulsePattern {
        match NonZeroU32::new(self.beats()) {
            Some(beats) => HapticPulsePattern::repeating(TONE_LENGTH, beats),
            None => HapticPulsePattern::Continuous,
        }
    }
}

pub(super) type HapticFeedbackState = HapticPulsePlayer<HapticFeedbackType>;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct HapticAudioCommand {
    frequency: Frequency,
    voltage: Voltage,
}

impl HapticAudioCommand {
    pub(in crate::package) fn apply(self, audio: vescpkg_rs::FocAudio) {
        let _ = audio.play_tone(AudioChannel::FIRST, self.frequency, self.voltage);
    }
}

pub(super) fn update_haptic_feedback(
    state: &mut HapticFeedbackState,
    config: FloatOutBoyHapticConfig<'_>,
    input: HapticFeedbackInput,
    motor_control: &mut super::super::motor_control::MotorControl,
    now: SystemInstant,
    sample_rate: SampleRate,
) -> Option<HapticAudioCommand> {
    match state.update(
        feedback_type(config, input),
        now,
        HapticFeedbackType::pattern,
    ) {
        HapticPlayback::Silent => None,
        HapticPlayback::Stop => {
            motor_control.stop_tone();
            Some(HapticAudioCommand {
                frequency: Frequency::from_hertz(1.0),
                voltage: Voltage::ZERO,
            })
        }
        HapticPlayback::Play(kind) => {
            let curve = HapticStrengthCurve::try_new(
                config.min_strength(),
                config.max_strength_speed(),
                config.strength_curvature(),
            )
            .unwrap_or(HapticStrengthCurve::DEFAULT);
            let strength = haptic_strength_scale(input.speed, curve).as_ratio();
            let (frequency, voltage) = match kind {
                HapticFeedbackType::DutySpeed | HapticFeedbackType::DutyContinuous => {
                    (config.duty_frequency(), config.duty_strength())
                }
                HapticFeedbackType::ErrorTemperature
                | HapticFeedbackType::ErrorVoltage
                | HapticFeedbackType::ErrorFatal => {
                    (config.error_frequency(), config.error_strength())
                }
            };
            let foc_audio = voltage.is_positive().then(|| HapticAudioCommand {
                frequency,
                voltage: Voltage::from_volts(voltage.as_volts() * strength),
            });
            let vibrate_strength = config.vibrate_strength();
            if vibrate_strength.is_positive() {
                motor_control.play_tone(
                    config.vibrate_frequency(),
                    vibrate_strength * strength,
                    sample_rate,
                );
            }
            foc_audio
        }
    }
}

fn feedback_type(
    config: FloatOutBoyHapticConfig<'_>,
    input: HapticFeedbackInput,
) -> Option<HapticFeedbackType> {
    if input.run_state != FloatOutBoyRunState::Running {
        return None;
    }
    match input.mode {
        FloatOutBoyMode::HandTest => return None,
        FloatOutBoyMode::Normal | FloatOutBoyMode::Flywheel => {}
    }
    if input.fatal_error {
        return Some(HapticFeedbackType::ErrorFatal);
    }
    let pushback = match input.setpoint_adjustment {
        FloatOutBoySetpointAdjustment::PushbackDuty => {
            Some(if input.duty_cycle > input.duty_solid_threshold {
                HapticFeedbackType::DutyContinuous
            } else {
                HapticFeedbackType::DutySpeed
            })
        }
        FloatOutBoySetpointAdjustment::PushbackSpeed => Some(HapticFeedbackType::DutySpeed),
        FloatOutBoySetpointAdjustment::PushbackTemperature => {
            Some(HapticFeedbackType::ErrorTemperature)
        }
        FloatOutBoySetpointAdjustment::PushbackLowVoltage
        | FloatOutBoySetpointAdjustment::PushbackHighVoltage
        | FloatOutBoySetpointAdjustment::PushbackError => Some(HapticFeedbackType::ErrorVoltage),
        FloatOutBoySetpointAdjustment::None
        | FloatOutBoySetpointAdjustment::Centering
        | FloatOutBoySetpointAdjustment::ReverseStop => None,
    };
    pushback.or_else(|| {
        let threshold = config.current_threshold();
        (!threshold.is_zero() && input.current_saturation > threshold.as_ratio())
            .then_some(HapticFeedbackType::DutyContinuous)
    })
}

#[cfg(test)]
mod tests;
