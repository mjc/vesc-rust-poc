//! Integration coverage for the public application ergonomics API.

use core::time::Duration;

use vescpkg_rs::{AppClock, AppEvent, AppOutputs, AppReadings, AppSimulator, VescApp};

#[cfg(feature = "config-derive")]
use vescpkg_rs::{ConfigError, Settings, VescConfig};

#[cfg(feature = "config-derive")]
#[derive(Clone, Debug, PartialEq, VescConfig)]
struct EditableSettings {
    #[vesc(default = 2, min = 0, max = 10)]
    first: u8,
    #[vesc(default = 4, min = 0, max = 10)]
    second: u8,
}

struct Probe(Option<(Duration, Duration)>);

impl VescApp for Probe {
    fn start() -> Self {
        Self(None)
    }
    fn update_with_context(&mut self, ctx: &mut vescpkg_rs::AppContext<'_>) {
        self.0 = Some((ctx.clock().elapsed, ctx.clock().delta));
        let _ = ctx.battery().level();
        let _ = ctx.motor().fault();
        let _ = ctx.imu().orientation();
        let _ = ctx.controller().gear_ratio();
        let _ = ctx.control_inputs().remote();
    }
}

#[test]
fn simulator_clock_and_typed_readings_are_available() {
    let mut simulator = AppSimulator::<Probe>::new();
    simulator.step_readings(125, AppReadings::default());
    assert_eq!(
        simulator.state().0,
        Some((Duration::from_millis(125), Duration::ZERO))
    );
    simulator.step_readings(200, AppReadings::default());
    assert_eq!(
        simulator.state().0,
        Some((Duration::from_millis(200), Duration::from_millis(75)))
    );
    assert!(simulator.events().is_empty());
    assert!(simulator.telemetry().is_empty());

    simulator.step_with_readings(AppReadings::default());
    assert_eq!(
        simulator.state().0,
        Some((
            Duration::from_millis(200 + u64::from(Probe::UPDATE_INTERVAL_MS)),
            Duration::from_millis(u64::from(Probe::UPDATE_INTERVAL_MS)),
        ))
    );
}

#[test]
fn named_outputs_keep_names_aligned_with_records() {
    let mut outputs = AppOutputs::new();
    outputs.publish_named(7, "battery.percent", 0.75);
    outputs.notify_named(2, "ready", 1.0);
    assert_eq!(outputs.telemetry_name(0), Some("battery.percent"));
    assert_eq!(outputs.event_name(0), Some("ready"));
    assert_eq!(outputs.find_telemetry(7), Some(0.75));
    assert!(outputs.has_event(2));
    outputs.record_telemetry(vescpkg_rs::AppTelemetry { key: 8, value: 2.0 });
    outputs.emit_event(AppEvent {
        code: 3,
        value: 1.0,
    });
    assert_eq!(outputs.telemetry_name(1), None);
    assert_eq!(outputs.event_name(1), None);
}

#[test]
fn clock_constructor_preserves_legacy_zero_delta() {
    assert_eq!(
        AppClock::new(Duration::from_millis(5), 1).delta,
        Duration::ZERO
    );
    assert_eq!(
        AppClock::with_delta(Duration::from_millis(5), Duration::from_millis(2), 1).delta,
        Duration::from_millis(2)
    );
}

#[cfg(feature = "config-derive")]
#[test]
fn settings_edit_commits_valid_changes_and_rolls_back_invalid_changes() {
    let mut settings = Settings::<EditableSettings>::default();
    settings.edit(|candidate| candidate.first = 7).unwrap();
    assert_eq!(settings.first, 7);
    assert_eq!(settings.second, 4);

    let before_fields = (*settings).clone();
    let before_bytes = settings.as_bytes().to_vec();
    assert_eq!(
        settings.edit(|candidate| {
            candidate.first = 9;
            candidate.second = 11;
        }),
        Err(ConfigError::InvalidValue("second"))
    );
    assert_eq!(*settings, before_fields);
    assert_eq!(settings.as_bytes(), before_bytes);
}
