use super::*;

#[test]
fn starts_disabled_with_no_emission_state() {
    let stream = RtPlot::new();
    assert!(!stream.is_enabled());
    assert!(matches!(stream.state.phase, RtPlotPhase::Disabled));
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
    assert!(matches!(stream.state.phase, RtPlotPhase::NeedsInit));
    stream.set_enabled(false);
    assert!(matches!(stream.state.phase, RtPlotPhase::Disabled));
    stream.set_enabled(true);
    assert!(matches!(stream.state.phase, RtPlotPhase::NeedsInit));
}

#[test]
fn failed_initialization_remains_retryable() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_plot_available(false);
    let mut stream = RtPlot::new();
    stream.set_enabled(true);
    let now = SystemInstant::from_ticks(1);
    assert!(!stream.emit(firmware.plot(), now, PlotSample::default()));
    assert!(matches!(stream.state.phase, RtPlotPhase::NeedsInit));

    firmware.set_plot_available(true);
    assert!(stream.emit(
        firmware.plot(),
        SystemInstant::from_ticks(501),
        PlotSample::default()
    ));
    assert!(!firmware.plot_points().is_empty());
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
