use super::*;
use crate::config::FloatOutBoyConfigImage;
use vescpkg_rs::prelude::Ratio;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{HapticStrengthCurve, haptic_strength_scale};

fn duty_input() -> HapticFeedbackInput {
    HapticFeedbackInput {
        run_state: FloatOutBoyRunState::Running,
        mode: FloatOutBoyMode::Normal,
        setpoint_adjustment: FloatOutBoySetpointAdjustment::PushbackDuty,
        duty_cycle: Ratio::from_ratio_const(0.81),
        duty_solid_threshold: Ratio::from_ratio_const(0.85),
        speed: Speed::ZERO,
        current_saturation: 0.0,
        fatal_error: false,
    }
}

#[test]
fn duty_pushback_starts_the_scaled_warning_tone_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut haptic = HapticFeedbackState::new();
    let mut motor_control = crate::package::motor_control::MotorControl::new();

    if let Some(command) = update_haptic_feedback(
        &mut haptic,
        FloatOutBoyConfigImage::defaults().haptic(),
        duty_input(),
        &mut motor_control,
        TimestampTicks::from_ticks(0),
        SampleRate::from_hertz(832.0),
    ) {
        command.apply(firmware.audio());
    }

    assert_eq!(firmware.foc_tone_command_count(), 1);
    assert_f32_eq!(firmware.commanded_foc_tone_frequency().as_hertz(), 495.0);
    assert_f32_eq!(firmware.commanded_foc_tone_voltage().as_volts(), 0.6);
}

#[test]
fn generated_haptic_defaults_decode_at_the_float_out_boy_offsets() {
    let defaults = FloatOutBoyConfigImage::defaults();
    let config = defaults.haptic();

    assert_f32_eq!(config.duty_frequency().as_hertz(), 495.0);
    assert_f32_eq!(config.duty_strength().as_volts(), 3.0);
    assert_f32_eq!(config.error_frequency().as_hertz(), 550.0);
    assert_f32_eq!(config.error_strength().as_volts(), 3.0);
    assert_f32_eq!(config.vibrate_frequency().as_hertz(), 70.0);
    assert_f32_eq!(config.vibrate_strength().current().as_amps(), 0.0);
    assert_f32_eq!(config.duty_solid_offset().as_ratio(), 0.05);
    assert_f32_eq!(config.current_threshold().as_ratio(), 0.0);
    assert_f32_eq!(config.min_strength().as_ratio(), 0.2);
    assert!((config.max_strength_speed().as_kilometers_per_hour() - 30.0).abs() < 0.0001);
    assert_f32_eq!(config.strength_curvature().as_ratio(), 0.6);
}

#[test]
fn haptic_strength_scaling_uses_speed_magnitude_in_reverse() {
    let image = FloatOutBoyConfigImage::defaults();
    let config = image.haptic();
    let curve = HapticStrengthCurve::try_new(
        config.min_strength(),
        config.max_strength_speed(),
        config.strength_curvature(),
    )
    .unwrap_or(HapticStrengthCurve::DEFAULT);
    let forward = haptic_strength_scale(Speed::from_meters_per_second(5.0), curve);
    let reverse = haptic_strength_scale(Speed::from_meters_per_second(-5.0), curve);

    assert_eq!(reverse, forward);
}

#[test]
fn warning_pattern_stops_on_the_odd_beat_and_restarts_on_the_next_even_beat() {
    let firmware = FirmwareTest::new();
    let config = FloatOutBoyConfigImage::defaults();
    let mut haptic = HapticFeedbackState::new();
    let mut motor_control = crate::package::motor_control::MotorControl::new();
    for tick in [0, TONE_LENGTH_TICKS, TONE_LENGTH_TICKS * 2] {
        if let Some(command) = update_haptic_feedback(
            &mut haptic,
            config.haptic(),
            duty_input(),
            &mut motor_control,
            TimestampTicks::from_ticks(tick),
            SampleRate::from_hertz(832.0),
        ) {
            command.apply(firmware.audio());
        }
    }

    assert_eq!(firmware.foc_tone_command_count(), 3);
    assert_f32_eq!(firmware.commanded_foc_tone_voltage().as_volts(), 0.6);
}

#[test]
fn patterned_haptic_periods_match_refloat() {
    for (feedback_type, beats, cycle_ticks) in [
        (HapticFeedbackType::DutySpeed, 2, 2_000),
        (HapticFeedbackType::ErrorTemperature, 6, 6_000),
        (HapticFeedbackType::ErrorVoltage, 8, 8_000),
        (HapticFeedbackType::ErrorFatal, 10, 10_000),
    ] {
        assert_eq!(feedback_type.beats(), beats);
        assert_eq!(TONE_LENGTH_TICKS.checked_mul(beats), Some(cycle_ticks));
    }
    assert_eq!(HapticFeedbackType::DutyContinuous.beats(), 0);
}

#[test]
fn haptic_player_keeps_the_original_fixed_state_size() {
    assert_eq!(core::mem::size_of::<HapticFeedbackState>(), 8);
}

#[test]
fn fatal_alert_uses_the_error_tone_before_pushback_selection() {
    let firmware = FirmwareTest::new();
    let mut haptic = HapticFeedbackState::new();
    let mut motor_control = crate::package::motor_control::MotorControl::new();
    let mut input = duty_input();
    input.fatal_error = true;

    if let Some(command) = update_haptic_feedback(
        &mut haptic,
        FloatOutBoyConfigImage::defaults().haptic(),
        input,
        &mut motor_control,
        TimestampTicks::from_ticks(0),
        SampleRate::from_hertz(832.0),
    ) {
        command.apply(firmware.audio());
    }

    assert_f32_eq!(firmware.commanded_foc_tone_frequency().as_hertz(), 550.0);
}

#[test]
fn handtest_stops_an_active_haptic_tone() {
    let firmware = FirmwareTest::new();
    let config = FloatOutBoyConfigImage::defaults();
    let mut haptic = HapticFeedbackState::new();
    let mut motor_control = crate::package::motor_control::MotorControl::new();
    if let Some(command) = update_haptic_feedback(
        &mut haptic,
        config.haptic(),
        duty_input(),
        &mut motor_control,
        TimestampTicks::from_ticks(0),
        SampleRate::from_hertz(832.0),
    ) {
        command.apply(firmware.audio());
    }
    let mut handtest = duty_input();
    handtest.mode = FloatOutBoyMode::HandTest;
    if let Some(command) = update_haptic_feedback(
        &mut haptic,
        config.haptic(),
        handtest,
        &mut motor_control,
        TimestampTicks::from_ticks(1),
        SampleRate::from_hertz(832.0),
    ) {
        command.apply(firmware.audio());
    }

    assert_eq!(firmware.foc_tone_command_count(), 2);
    assert_f32_eq!(firmware.commanded_foc_tone_voltage().as_volts(), 0.0);
}

#[test]
fn configured_current_saturation_starts_the_continuous_warning() {
    let firmware = FirmwareTest::new();
    let mut config = FloatOutBoyConfigImage::defaults();
    assert!(config.editor().set(
        crate::config::FloatOutBoyHapticConfig::CURRENT_THRESHOLD_FIELD,
        Ratio::from_ratio_const(0.8),
    ));
    let mut haptic = HapticFeedbackState::new();
    let mut motor_control = crate::package::motor_control::MotorControl::new();
    let mut input = duty_input();
    input.setpoint_adjustment = FloatOutBoySetpointAdjustment::None;
    input.current_saturation = 0.81;

    if let Some(command) = update_haptic_feedback(
        &mut haptic,
        config.haptic(),
        input,
        &mut motor_control,
        TimestampTicks::from_ticks(0),
        SampleRate::from_hertz(832.0),
    ) {
        command.apply(firmware.audio());
    }

    assert_eq!(firmware.foc_tone_command_count(), 1);
}

#[test]
fn negative_regen_limit_produces_refloat_battery_saturation() {
    let saturation = vescpkg_rs::current_limit_saturation(
        vescpkg_rs::Current::from_amps(-10.0),
        vescpkg_rs::Current::from_amps(-20.0),
    );

    assert_eq!(saturation, Ratio::from_ratio_const(0.5));
}

#[test]
fn full_current_threshold_triggers_when_filtered_current_exceeds_limit() {
    let firmware = FirmwareTest::new();
    let mut config = FloatOutBoyConfigImage::defaults();
    assert!(config.editor().set(
        crate::config::FloatOutBoyHapticConfig::CURRENT_THRESHOLD_FIELD,
        Ratio::from_ratio_const(1.0),
    ));
    let mut haptic = HapticFeedbackState::new();
    let mut motor_control = crate::package::motor_control::MotorControl::new();
    let mut input = duty_input();
    input.setpoint_adjustment = FloatOutBoySetpointAdjustment::None;
    input.current_saturation = 1.1;

    if let Some(command) = update_haptic_feedback(
        &mut haptic,
        config.haptic(),
        input,
        &mut motor_control,
        TimestampTicks::from_ticks(0),
        SampleRate::from_hertz(832.0),
    ) {
        command.apply(firmware.audio());
    }

    assert_eq!(firmware.foc_tone_command_count(), 1);
}
