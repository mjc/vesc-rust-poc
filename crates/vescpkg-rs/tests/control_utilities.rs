//! Integration tests for embedded control and signal-conditioning utilities.

use core::time::Duration;

use vescpkg_rs::prelude::{
    ControlConfigError, DebounceTimer, HysteresisThreshold, LowPassFilter, PidConfig,
    PidController, SlewRateLimiter,
};

#[test]
fn low_pass_filter_initializes_and_responds_to_step() {
    let mut filter = LowPassFilter::from_time_constant(Duration::from_secs(1)).unwrap();
    assert_eq!(filter.value(), None);
    assert_eq!(filter.update(10.0, Duration::from_secs(1)), Some(10.0));
    assert_eq!(filter.update(0.0, Duration::from_secs(1)), Some(5.0));
    assert_eq!(filter.update(0.0, Duration::from_secs(1)), Some(2.5));
}

#[test]
fn low_pass_filter_ignores_non_finite_samples_and_zero_dt() {
    let mut filter = LowPassFilter::from_cutoff_hz(1.0).unwrap();
    assert_eq!(filter.update(3.0, Duration::ZERO), Some(3.0));
    assert_eq!(filter.update(f32::NAN, Duration::from_secs(1)), Some(3.0));
    assert_eq!(
        filter.update(f32::INFINITY, Duration::from_secs(1)),
        Some(3.0)
    );
    assert_eq!(filter.update(9.0, Duration::ZERO), Some(3.0));
}

#[test]
fn slew_rate_limiter_clamps_step_and_ignores_non_finite_targets() {
    let mut limiter = SlewRateLimiter::new(2.0).unwrap();
    assert_eq!(limiter.update(0.0, Duration::ZERO), Some(0.0));
    assert_eq!(limiter.update(10.0, Duration::from_secs(1)), Some(2.0));
    assert_eq!(limiter.update(f32::NAN, Duration::from_secs(1)), Some(2.0));
    assert_eq!(limiter.update(-10.0, Duration::from_secs(1)), Some(0.0));
}

#[test]
fn asymmetric_slew_uses_separate_rise_and_fall_rates() {
    let mut limiter = SlewRateLimiter::asymmetric(3.0, 1.0).unwrap();
    assert_eq!(limiter.update(0.0, Duration::ZERO), Some(0.0));
    assert_eq!(limiter.update(5.0, Duration::from_secs(1)), Some(3.0));
    assert_eq!(limiter.update(-5.0, Duration::from_secs(1)), Some(2.0));
}

#[test]
fn hysteresis_holds_state_in_deadband_to_reject_chatter() {
    let mut threshold = HysteresisThreshold::new(4.0, 6.0).unwrap();
    assert!(!threshold.update(5.9));
    assert!(threshold.update(6.0));
    assert!(threshold.update(5.0));
    assert!(threshold.update(f32::NAN));
    assert!(!threshold.update(4.0));
}

#[test]
fn debounce_accumulates_and_resets_when_condition_drops() {
    let mut timer = DebounceTimer::new(Duration::from_millis(100));
    assert!(!timer.update(true, Duration::from_millis(40)));
    assert_eq!(timer.elapsed(), Duration::from_millis(40));
    assert!(!timer.update(false, Duration::from_millis(50)));
    assert_eq!(timer.elapsed(), Duration::ZERO);
    assert!(!timer.update(true, Duration::from_millis(60)));
    assert!(timer.update(true, Duration::from_millis(50)));
    assert_eq!(timer.elapsed(), Duration::from_millis(100));
    assert!(timer.is_active());
}

fn pid_config(kp: f32, ki: f32, kd: f32, min: f32, max: f32) -> PidConfig {
    PidConfig {
        kp,
        ki,
        kd,
        output_min: min,
        output_max: max,
        integral_min: -10.0,
        integral_max: 10.0,
    }
}

#[test]
fn pid_clamps_integral_and_output() {
    let mut controller = PidController::new(PidConfig {
        integral_min: -1.0,
        integral_max: 1.0,
        ..pid_config(0.0, 10.0, 0.0, -2.0, 2.0)
    })
    .unwrap();
    for _ in 0..10 {
        assert_eq!(
            controller.update(1.0, 0.0, Duration::from_secs(1)),
            Some(2.0)
        );
    }
    assert!((controller.integral() - 1.0).abs() < f32::EPSILON);
}

#[test]
fn pid_derivative_is_on_measurement_and_zero_dt_is_safe() {
    let mut controller = PidController::new(pid_config(0.0, 0.0, 2.0, -100.0, 100.0)).unwrap();
    assert_eq!(
        controller.update(10.0, 1.0, Duration::from_secs(1)),
        Some(0.0)
    );
    assert_eq!(
        controller.update(20.0, 1.0, Duration::from_secs(1)),
        Some(0.0)
    );
    assert_eq!(
        controller.update(20.0, 2.0, Duration::from_secs(1)),
        Some(-2.0)
    );
    assert_eq!(
        controller.update(f32::NAN, 7.0, Duration::from_secs(1)),
        None
    );
    assert_eq!(controller.update(20.0, 3.0, Duration::ZERO), Some(0.0));
}

#[test]
fn invalid_configuration_is_rejected() {
    assert_eq!(
        LowPassFilter::from_time_constant(Duration::ZERO),
        Err(ControlConfigError::InvalidTimeConstant)
    );
    assert_eq!(
        LowPassFilter::from_cutoff_hz(f32::INFINITY),
        Err(ControlConfigError::InvalidCutoffFrequency)
    );
    assert_eq!(
        SlewRateLimiter::new(0.0),
        Err(ControlConfigError::InvalidRateLimit)
    );
    assert_eq!(
        HysteresisThreshold::new(2.0, 1.0),
        Err(ControlConfigError::InvalidThresholds)
    );
    assert_eq!(
        PidController::new(pid_config(1.0, 0.0, 0.0, 2.0, 1.0)),
        Err(ControlConfigError::InvalidPidConfig)
    );
}
