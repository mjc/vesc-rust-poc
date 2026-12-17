use super::super::ConfigPersistenceStatus;
use super::*;
use vescpkg_rs::{Current, Resistance, VescSeconds, Voltage};

#[test]
fn formats_status_fields() {
    let mut log = vescpkg_rs::FirmwareLog::<320>::new();
    format_status_line(
        &mut log,
        Status {
            control: super::super::ControlState::ArmedIdle {
                mode: super::super::ArmedMode::Ride,
                stage: super::super::control::IdleStage::Settling,
            },
            count: 42,
            observed_hz: 500,
            active_fault_code: FirmwareFaultWireCode::from_wire_code(7),
            fault_events: 9,
            persistence: ConfigPersistenceStatus::Saved,
            config_revision: 0,
            saved_config_revision: Some(0),
            max_work: VescSeconds::from_seconds(0.0012),
            max_callback: VescSeconds::from_seconds(0.0007),
            last_limit: Some(keel_core::lifecycle::RollingLimit::Firmware),
            assist_limit: Some(keel_core::lifecycle::RollingLimit::Duty),
        },
        None,
        None,
    );
    assert_eq!(
        log.as_bytes(),
        b"mode=ride stage=3 armed=1 driving=0 count=42 observed_hz=500 active_fault_code=7 fault_events=9 persistence=saved config_revision=0 saved_revision=0 max_work_us=1200 max_callback_us=700 last_limit=firmware assist_limit=duty"
    );
}

#[test]
fn formats_named_fault_and_abi_revision() {
    let mut log = vescpkg_rs::FirmwareLog::<320>::new();
    format_status_line(
        &mut log,
        Status {
            control: super::super::ControlState::default(),
            count: 0,
            observed_hz: 0,
            active_fault_code: FirmwareFaultWireCode::from_wire_code(3),
            fault_events: 0,
            persistence: ConfigPersistenceStatus::Pending,
            config_revision: 0,
            saved_config_revision: None,
            max_work: VescSeconds::ZERO,
            max_callback: VescSeconds::ZERO,
            last_limit: None,
            assist_limit: None,
        },
        Some("OVER_VOLTAGE"),
        Some(123),
    );
    let named_fault = b"active_fault_code=3(OVER_VOLTAGE)";
    assert!(
        log.as_bytes()
            .windows(named_fault.len())
            .any(|w| w == named_fault)
    );
    assert!(log.as_bytes().windows(8).any(|w| w == b" abi=123"));
}

#[test]
fn formats_config_fields() {
    let mut log = vescpkg_rs::FirmwareLog::<192>::new();
    format_config_line(
        &mut log,
        ConfigSnapshot {
            board: keel_core::ride::BoardParams::pint(),
            resistance: Resistance::from_ohms(0.05),
            drive: Current::from_amps(55.),
            brake: Current::from_amps(35.),
            discharge: Current::from_amps(22.),
            charge: Current::from_amps(6.),
            min_voltage: Voltage::from_volts(45.),
            max_voltage: Voltage::from_volts(66.),
        },
    );
    assert!(log.as_bytes().starts_with(b"radius_m="));
    assert!(log.as_bytes().windows(9).any(|w| w == b" drive_a="));
    assert!(log.as_bytes().windows(7).any(|w| w == b" max_v="));
}

#[test]
fn usage_for_help_or_unknown_argument() {
    assert_eq!(super::USAGE, b"keel [status|config|plot on|plot off]");
    assert_eq!(parse_command(None, None, None), Command::Status);
    assert_eq!(parse_command(Some(c"config"), None, None), Command::Config);
    assert_eq!(parse_command(Some(c"help"), None, None), Command::Usage);
    assert_eq!(parse_command(Some(c"unknown"), None, None), Command::Usage);
    assert_eq!(
        parse_command(Some(c"keel"), Some(c"status"), None),
        Command::Status
    );
    assert_eq!(
        parse_command(Some(c"keel"), Some(c"plot"), Some(c"on")),
        Command::Plot(PlotAction::Enable)
    );
    assert_eq!(
        parse_command(Some(c"plot"), Some(c"unknown"), None),
        Command::Usage
    );
}

#[test]
fn parses_plot_toggle_and_query() {
    assert_eq!(
        parse_command(Some(c"plot"), None, None),
        Command::Plot(PlotAction::Query)
    );
    assert_eq!(
        parse_command(Some(c"plot"), Some(c"on"), None),
        Command::Plot(PlotAction::Enable)
    );
    assert_eq!(
        parse_command(Some(c"plot"), Some(c"off"), None),
        Command::Plot(PlotAction::Disable)
    );
}

#[test]
fn formats_plot_state() {
    let mut log = vescpkg_rs::FirmwareLog::<192>::new();
    format_plot_line(&mut log, true);
    assert_eq!(log.as_bytes(), b"keel plot: on");

    let mut log = vescpkg_rs::FirmwareLog::<192>::new();
    format_plot_line(&mut log, false);
    assert_eq!(log.as_bytes(), b"keel plot: off");
}

#[test]
fn formats_all_persistence_states_including_failed_and_unknown_saved_revision() {
    for (persistence, saved_config_revision, expected) in [
        (
            ConfigPersistenceStatus::Saved,
            Some(4),
            "persistence=saved config_revision=4 saved_revision=4",
        ),
        (
            ConfigPersistenceStatus::Pending,
            Some(3),
            "persistence=pending config_revision=4 saved_revision=3",
        ),
        (
            ConfigPersistenceStatus::Writing,
            Some(3),
            "persistence=writing config_revision=4 saved_revision=3",
        ),
        (
            ConfigPersistenceStatus::WritingWithPending,
            Some(3),
            "persistence=writing-with-pending config_revision=5 saved_revision=3",
        ),
        (
            ConfigPersistenceStatus::Failed,
            Some(3),
            "persistence=failed config_revision=4 saved_revision=3",
        ),
        (
            ConfigPersistenceStatus::Failed,
            None,
            "persistence=failed config_revision=1 saved_revision=unknown",
        ),
        (
            ConfigPersistenceStatus::Unsaved,
            None,
            "persistence=unsaved config_revision=1 saved_revision=unknown",
        ),
    ] {
        let mut log = vescpkg_rs::FirmwareLog::<256>::new();
        let revision = match persistence {
            ConfigPersistenceStatus::WritingWithPending => 5,
            ConfigPersistenceStatus::Unsaved => 1,
            ConfigPersistenceStatus::Failed if saved_config_revision.is_none() => 1,
            _ => 4,
        };
        format_status_line(
            &mut log,
            Status {
                control: super::super::ControlState::default(),
                count: 0,
                observed_hz: 0,
                active_fault_code: FirmwareFaultWireCode::from_wire_code(0),
                fault_events: 0,
                persistence,
                config_revision: revision,
                saved_config_revision,
                max_work: VescSeconds::ZERO,
                max_callback: VescSeconds::ZERO,
                last_limit: None,
                assist_limit: None,
            },
            None,
            None,
        );
        let text = core::str::from_utf8(log.as_bytes()).unwrap();
        assert!(text.contains(expected), "missing `{expected}` in `{text}`");
    }
}
