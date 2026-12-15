use super::*;

#[test]
fn starts_disabled_with_no_emission_state() {
    let stream = RtPlot::new();
    assert!(!stream.is_enabled());
    assert!(matches!(stream.state, RtPlotState::Disabled));
}

#[test]
fn interval_uses_wrapping_ticks() {
    let start = SystemInstant::from_ticks(u32::MAX - 199);
    assert!(SystemInstant::from_ticks(299).wrapping_duration_since(start) < EMIT_INTERVAL);
    assert_eq!(
        SystemInstant::from_ticks(300).wrapping_duration_since(start),
        EMIT_INTERVAL
    );
}

#[test]
fn enabling_and_disabling_transition_through_states() {
    let mut stream = RtPlot::new();
    stream.set_enabled(true);
    assert!(matches!(stream.state, RtPlotState::NeedsInit));
    stream.set_enabled(false);
    assert!(matches!(stream.state, RtPlotState::Disabled));
    stream.set_enabled(true);
    assert!(matches!(stream.state, RtPlotState::NeedsInit));
}

#[test]
fn failed_initialization_remains_retryable() {
    let mut stream = RtPlot::new();
    stream.set_enabled(true);
    // Plot cannot be constructed in a unit test; enabling leaves initialization
    // pending so the next firmware plot can be tried.
    assert!(matches!(stream.state, RtPlotState::NeedsInit));
}

#[test]
fn non_finite_values_are_sanitized() {
    assert_eq!(finite_or_zero(f32::NAN).to_bits(), 0.0_f32.to_bits());
    assert_eq!(finite_or_zero(f32::INFINITY).to_bits(), 0.0_f32.to_bits());
    assert_eq!(
        finite_or_zero(f32::NEG_INFINITY).to_bits(),
        0.0_f32.to_bits()
    );
    assert_eq!(finite_or_zero(1.25).to_bits(), 1.25_f32.to_bits());
}
