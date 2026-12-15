use super::*;

fn terminal_status(
    fw: &vescpkg_rs::test_support::FirmwareTest,
    package: &vescpkg_rs::test_support::TestPackage<Keel>,
) -> alloc::string::String {
    assert!(package.dispatch_terminal(&[c"status"]));
    let mut buf = [0_u8; 256];
    let len = fw.copy_last_log(&mut buf);
    alloc::string::String::from_utf8_lossy(&buf[..len]).into_owned()
}

fn assert_persistence_and_terminal(
    fw: &vescpkg_rs::test_support::FirmwareTest,
    package: &vescpkg_rs::test_support::TestPackage<Keel>,
    expected_status: ConfigPersistenceStatus,
    expected_name: &str,
    expected_revision: u32,
    expected_saved: Option<u32>,
) {
    let reply = package
        .dispatch_app_data(b"KEEL\x02\x0d")
        .expect("persistence reply");
    let bytes = reply.as_bytes().expect("status bytes");
    assert_eq!(bytes[7], expected_status as u8);
    assert_eq!(
        u32::from_le_bytes(bytes[8..12].try_into().unwrap()),
        expected_revision
    );
    assert_eq!(bytes[12], u8::from(expected_saved.is_some()));
    assert_eq!(
        u32::from_le_bytes(bytes[13..17].try_into().unwrap()),
        expected_saved.unwrap_or_default()
    );
    let term = terminal_status(fw, package);
    assert!(
        term.contains(&alloc::format!(
            "persistence={expected_name} config_revision={expected_revision}"
        )),
        "{term}"
    );
    match expected_saved {
        Some(saved) => assert!(
            term.contains(&alloc::format!("saved_revision={saved}")),
            "{term}"
        ),
        None => assert!(term.contains("saved_revision=unknown"), "{term}"),
    }
}

fn config_write_request(drive_a: f32, charge_a: f32) -> [u8; 56] {
    let mut request = [0; 56];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    request[6] = 0;
    for (index, value) in [
        0.133_f32, 0.628, 80.0, 0.015, 0.0, drive_a, 35.0, 22.0, charge_a, 45.0, 66.0,
    ]
    .into_iter()
    .enumerate()
    {
        request[8 + index * 4..12 + index * 4].copy_from_slice(&value.to_le_bytes());
    }
    request[52..54].copy_from_slice(&15_u16.to_le_bytes());
    request
}

#[test]
fn zero_charge_app_data_edit_persists_through_worker_and_package_restart() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel");
    let mut worker = package.worker::<Worker>().expect("start worker");
    fw.set_clock_ticks(20);
    assert!(
        package
            .imu_read::<Sample>(pitch_rate_imu_sample())
            .is_some()
    );
    assert!(worker.step().is_some());

    let mut request = config_write_request(41.0, 0.0);
    let accepted_reply = package
        .dispatch_app_data(&request)
        .expect("production app-data callback");
    let accepted = accepted_reply.as_bytes().expect("config reply");
    assert_eq!(accepted[6], 1);
    assert_eq!(accepted[8..12], 0.133_f32.to_le_bytes());

    request[28..32].copy_from_slice(&42.0_f32.to_le_bytes());
    let second_edit = package
        .dispatch_app_data(&request)
        .expect("second production config edit");
    assert_eq!(second_edit.as_bytes().expect("config reply")[6], 1);

    assert_persistence_and_terminal(
        &fw,
        &package,
        ConfigPersistenceStatus::Pending,
        "pending",
        3,
        None,
    );

    let cached_config = package
        .current_custom_config::<config_store::KeelCustomConfig, { config_store::VESC_TOOL_CONFIG_LEN }>()
        .expect("cached custom config");
    let decoded =
        config_store::decode_vesc_tool_config(&cached_config).expect("decode cached custom config");
    assert_eq!(decoded.drive_current(), Current::from_amps(42.0));

    fw.set_clock_ticks(40);
    assert!(worker.step().is_some());
    assert_persistence_and_terminal(
        &fw,
        &package,
        ConfigPersistenceStatus::Saved,
        "saved",
        3,
        Some(3),
    );

    request[28..32].copy_from_slice(&43.0_f32.to_le_bytes());
    let third_edit = package
        .dispatch_app_data(&request)
        .expect("third production config edit");
    assert_eq!(third_edit.as_bytes().expect("config reply")[6], 1);
    fw.fail_eeprom_write_after(0);
    fw.set_clock_ticks(60);
    assert!(worker.step().is_some());
    assert_persistence_and_terminal(
        &fw,
        &package,
        ConfigPersistenceStatus::Failed,
        "failed",
        4,
        Some(3),
    );

    fw.set_clock_ticks(80);
    assert!(worker.step().is_some());
    assert_persistence_and_terminal(
        &fw,
        &package,
        ConfigPersistenceStatus::Saved,
        "saved",
        4,
        Some(4),
    );

    let restored =
        fw.with_effects(|effects| config_store::load_or_calibrate(*fw.firmware(), effects));
    assert_eq!(restored.source, settings::SettingsSource::Persisted);
    assert_eq!(restored.settings.charge_a().to_bits(), 0.0_f32.to_bits());
    assert_eq!(restored.settings.drive_a().to_bits(), 43.0_f32.to_bits());

    drop(worker);
    assert!(package.stop());
    let restarted = fw.start_package::<Keel>().expect("restart Keel");
    let mut restarted_worker = restarted.worker::<Worker>().expect("restart worker");
    assert_eq!(
        restarted.with_state(|state| state.settings.charge_a().to_bits()),
        Some(0.0_f32.to_bits())
    );
    assert_eq!(
        restarted.with_state(|state| state.settings.drive_a().to_bits()),
        Some(43.0_f32.to_bits())
    );
    restarted_worker.step();
}

#[test]
fn deferred_eeprom_persist_waits_until_stationary_and_retries_failures() {
    let mut pending = vescpkg_rs::DeferredPersistence::default();
    pending.request(42_u32);
    let vescpkg_rs::BeginWrite::Started { value, token } = pending.begin_pending() else {
        panic!("pending write should start");
    };
    assert_eq!(value, 42);
    pending
        .finish(token, vescpkg_rs::WriteOutcome::Failed)
        .unwrap();
    pending.retry_failed();
    let vescpkg_rs::BeginWrite::Started { value, token } = pending.begin_pending() else {
        panic!("retried write should start");
    };
    assert_eq!(value, 42);
    pending
        .finish(token, vescpkg_rs::WriteOutcome::Stored)
        .unwrap();
    assert_eq!(
        pending.status(),
        vescpkg_rs::DeferredPersistenceStatus::Clean
    );
}

#[test]
fn config_read_write_is_atomic_and_ram_only() {
    let mut rig = Rig::default();
    let t = rig.input.acquired.wrapping_add(TickDuration::from_ticks(5));
    let before = rig.session.packet(b"KEEL\x02\x0a", t, &rig.motor).unwrap();
    assert_eq!(&before[..7], b"KEEL\x02\x0a\x01");
    let mut req = [0; 56];
    req[..6].copy_from_slice(b"KEEL\x02\x0b");
    req[6] = 0;
    let fields = [
        0.1325_f32,
        0.62775,
        177. * 0.453_592_37,
        0.06,
        0.,
        55.,
        35.,
        22.,
        6.,
        45.,
        63.,
    ];
    for (i, v) in fields.into_iter().enumerate() {
        req[8 + i * 4..12 + i * 4].copy_from_slice(&v.to_le_bytes());
    }
    req[52..54].copy_from_slice(&15_u16.to_le_bytes());
    let accepted = rig.session.packet(&req, t, &rig.motor).unwrap();
    assert_eq!(accepted[6], 1);
    assert_eq!(&accepted[54..], &[0; 10]);
    let persistence = rig.session.packet(b"KEEL\x02\x0d", t, &rig.motor).unwrap();
    assert_eq!(persistence[7], 1);
    assert_eq!(
        u32::from_le_bytes(persistence[8..12].try_into().unwrap()),
        1
    );
    req[32..36].copy_from_slice(&0_f32.to_le_bytes());
    let rejected = rig.session.packet(&req, t, &rig.motor).unwrap();
    assert_eq!(rejected[6], 0);
    assert_eq!(&rejected[8..54], &accepted[8..54]);
    rig.run(1, Pads::Released);
    rig.arm();
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    let t = rig.input.acquired.wrapping_add(TickDuration::from_ticks(5));
    let armed = rig.session.packet(b"KEEL\x02\x0a", t, &rig.motor).unwrap();
    assert_eq!(&armed[54..], &[0; 10]);
    let mut write = req;
    write[32..36].copy_from_slice(&40_f32.to_le_bytes());
    let rejected = rig.session.packet(&write, t, &rig.motor).unwrap();
    assert_eq!(rejected[6], 0);
    assert_eq!(&rejected[8..54], &armed[8..54]);
}

#[test]
fn app_data_config_edit_preserves_a_vesc_charge_limit_above_panel_range() {
    let mut rig = Rig::default();
    rig.session.settings = settings::KeelSettings::parse_stored(
        settings::KeelSettings::DEFAULT.board().to_raw(),
        settings::RawElectricalLimits {
            drive_a: 55.0,
            brake_a: 35.0,
            discharge_a: 22.0,
            charge_a: 40.0,
            min_v: 45.0,
            max_v: 66.0,
        },
        0.05,
    )
    .expect("valid VESC Tool settings");
    rig.session.sync_config_image();
    let mut request = [0; 56];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    for (index, value) in [
        0.1325_f32, 0.62775, 80.28585, 0.06, 0.0, 55.0, 35.0, 40.0, 40.0, 45.0, 66.0,
    ]
    .into_iter()
    .enumerate()
    {
        request[8 + index * 4..12 + index * 4].copy_from_slice(&value.to_le_bytes());
    }
    request[52..54].copy_from_slice(&15_u16.to_le_bytes());

    let reply = rig
        .session
        .packet(&request, rig.input.acquired, &rig.motor)
        .unwrap();

    assert_eq!(reply[6], 1);
    assert_eq!(
        rig.session.settings.discharge_a().to_bits(),
        40.0_f32.to_bits()
    );
    assert_eq!(
        rig.session.settings.charge_a().to_bits(),
        40.0_f32.to_bits()
    );
}

#[test]
fn invalid_app_data_edit_is_atomic_while_arm_challenge_is_pending() {
    let mut rig = Rig::default();
    rig.session
        .packet(b"KEEL\x02\x00", rig.input.acquired, &rig.motor)
        .unwrap();
    assert!(rig.session.challenge_token().is_some());
    let settings_before = rig.session.settings;
    let image_before = *rig.session.vesc_tool_config.as_bytes();
    let generation_before = rig.session.generation;
    let revision_before = rig.session.config_revision;
    let challenge_before = rig.session.challenge_token();
    let timer_before = rig.session.challenge_timer();
    let persistence_revision_before = rig.session.eeprom_persist.requested_revision();
    let persistence_status_before = rig.session.eeprom_persist.status();

    let mut request = [0; 56];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    for (i, value) in [
        0.133_f32, 0.628, 80.0, 0.015, 0.0, 55.0, 35.0, 22.0, 31.0, 45.0, 66.0,
    ]
    .into_iter()
    .enumerate()
    {
        request[8 + i * 4..12 + i * 4].copy_from_slice(&value.to_le_bytes());
    }
    request[52..54].copy_from_slice(&15_u16.to_le_bytes());
    let reply = rig
        .session
        .packet(&request, rig.input.acquired, &rig.motor)
        .unwrap();

    assert_eq!(reply[6], 0, "invalid edit must be rejected");
    assert_eq!(rig.session.settings, settings_before);
    assert_eq!(rig.session.vesc_tool_config.as_bytes(), &image_before);
    assert_eq!(rig.session.generation, generation_before);
    assert_eq!(rig.session.config_revision, revision_before);
    assert_eq!(rig.session.challenge_token(), challenge_before);
    assert_eq!(rig.session.challenge_timer(), timer_before);
    assert_eq!(
        rig.session.eeprom_persist.requested_revision(),
        persistence_revision_before
    );
    assert_eq!(
        rig.session.eeprom_persist.status(),
        persistence_status_before
    );
}

#[test]
fn accepted_app_data_edit_updates_settings_image_revision_and_persistence_once() {
    let mut rig = Rig::default();
    rig.session
        .packet(b"KEEL\x02\x00", rig.input.acquired, &rig.motor)
        .unwrap();
    let generation = rig.session.generation;
    let revision = rig.session.config_revision;
    let persistence_revision = rig.session.eeprom_persist.requested_revision();
    let mut request = [0; 56];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    for (i, value) in [
        0.133_f32, 0.628, 80.0, 0.015, 0.0, 54.0, 35.0, 22.0, 6.0, 45.0, 66.0,
    ]
    .into_iter()
    .enumerate()
    {
        request[8 + i * 4..12 + i * 4].copy_from_slice(&value.to_le_bytes());
    }
    request[52..54].copy_from_slice(&15_u16.to_le_bytes());
    let reply = rig
        .session
        .packet(&request, rig.input.acquired, &rig.motor)
        .unwrap();

    assert_eq!(reply[6], 1);
    assert_eq!(rig.session.generation, generation.wrapping_add(1));
    assert_eq!(rig.session.config_revision, revision.wrapping_add(1));
    assert_eq!(rig.session.challenge_token(), None);
    assert_eq!(rig.session.challenge_timer(), None);
    assert_eq!(rig.session.settings.drive_a().to_bits(), 54.0_f32.to_bits());
    assert_ne!(
        rig.session.vesc_tool_config.as_bytes(),
        config_store::VESC_TOOL_DEFAULT_CONFIG.as_slice()
    );
    assert_eq!(
        rig.session.eeprom_persist.requested_revision(),
        persistence_revision.wrapping_add(1)
    );
    assert_eq!(
        rig.session.eeprom_persist.status(),
        vescpkg_rs::DeferredPersistenceStatus::Pending
    );
}

#[test]
fn app_data_edit_while_driving_is_rejected_without_state_changes() {
    let mut rig = Rig::default();
    rig.session.control = ControlState::Driving {
        mode: ArmedMode::Ride,
        command: Command {
            time: rig.input.acquired,
            issued: Current::ZERO,
        },
    };
    assert!(rig.session.is_armed() && rig.session.is_driving() && rig.session.is_ride());
    assert!(!rig.session.can_edit_or_read_trace());
    rig.session
        .packet(b"KEEL\x02\x00", rig.input.acquired, &rig.motor)
        .unwrap();
    let settings_before = rig.session.settings;
    let image_before = *rig.session.vesc_tool_config.as_bytes();
    let generation_before = rig.session.generation;
    let revision_before = rig.session.config_revision;
    let challenge_before = rig.session.challenge_token();
    let timer_before = rig.session.challenge_timer();
    let persistence_revision_before = rig.session.eeprom_persist.requested_revision();
    let persistence_status_before = rig.session.eeprom_persist.status();
    let mut request = [0; 56];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    for (i, value) in [
        0.133_f32, 0.628, 80.0, 0.015, 0.0, 54.0, 35.0, 22.0, 6.0, 45.0, 66.0,
    ]
    .into_iter()
    .enumerate()
    {
        request[8 + i * 4..12 + i * 4].copy_from_slice(&value.to_le_bytes());
    }
    request[52..54].copy_from_slice(&15_u16.to_le_bytes());

    let reply = rig
        .session
        .packet(&request, rig.input.acquired, &rig.motor)
        .unwrap();
    assert_eq!(reply[6], 0);
    assert_eq!(rig.session.settings, settings_before);
    assert_eq!(rig.session.vesc_tool_config.as_bytes(), &image_before);
    assert_eq!(rig.session.generation, generation_before);
    assert_eq!(rig.session.config_revision, revision_before);
    assert_eq!(rig.session.challenge_token(), challenge_before);
    assert_eq!(rig.session.challenge_timer(), timer_before);
    assert_eq!(
        rig.session.eeprom_persist.requested_revision(),
        persistence_revision_before
    );
    assert_eq!(
        rig.session.eeprom_persist.status(),
        persistence_status_before
    );
}

#[test]
fn configuration_persistence_distinguishes_unsaved_and_saved_revisions() {
    let mut session = Session::default();
    assert_eq!(
        session.config_persistence_status(),
        ConfigPersistenceStatus::Unsaved
    );

    session.saved_config_revision = Some(session.config_revision);
    assert_eq!(
        session.config_persistence_status(),
        ConfigPersistenceStatus::Saved
    );

    session.generation = session.generation.wrapping_add(1);
    assert_eq!(
        session.config_persistence_status(),
        ConfigPersistenceStatus::Saved
    );

    session.config_revision = session.config_revision.wrapping_add(1);
    assert_eq!(
        session.config_persistence_status(),
        ConfigPersistenceStatus::Unsaved
    );
    session
        .eeprom_persist
        .request((session.settings, session.config_revision));
    assert_eq!(
        session.config_persistence_status(),
        ConfigPersistenceStatus::Pending
    );
    let reply = session
        .packet(
            b"KEEL\x02\x0d",
            SystemInstant::from_ticks(0),
            &Recorder::default(),
        )
        .expect("persistence status reply");
    assert_eq!(reply[7], ConfigPersistenceStatus::Pending as u8);
    assert_eq!(u32::from_le_bytes(reply[8..12].try_into().unwrap()), 1);
    assert_eq!(reply[12], 1);
    assert_eq!(u32::from_le_bytes(reply[13..17].try_into().unwrap()), 0);
}

#[test]
fn config_write_invalidates_challenge_and_reload_resets_defaults() {
    let mut rig = Rig::default();
    let t = rig.input.acquired.wrapping_add(TickDuration::from_ticks(5));
    let status = rig.session.packet(b"KEEL\x02\x00", t, &rig.motor).unwrap();
    let mut write = [0; 56];
    write[..6].copy_from_slice(b"KEEL\x02\x0b");
    for (i, v) in [
        0.1325_f32,
        0.62775,
        80.5 * 0.453_592_37,
        0.06,
        0.,
        54.,
        35.,
        22.,
        6.,
        45.,
        63.,
    ]
    .into_iter()
    .enumerate()
    {
        write[8 + i * 4..12 + i * 4].copy_from_slice(&v.to_le_bytes());
    }
    write[52..54].copy_from_slice(&15_u16.to_le_bytes());
    assert_eq!(rig.session.packet(&write, t, &rig.motor).unwrap()[6], 1);
    let mut arm = *b"KEEL\x02\x09\0\0\0\0";
    arm[6..10].copy_from_slice(&status[8..12]);
    assert_eq!(rig.session.packet(&arm, t, &rig.motor).unwrap()[5], 0);
    let reloaded = Session::new().unwrap();
    assert!(reloaded.is_armed() && reloaded.is_ride());
    assert_eq!(
        reloaded.settings.board().radius_m().to_bits(),
        BoardParams::pint().radius_m().to_bits()
    );
    assert_eq!(
        reloaded.settings.board().kt_nm_per_a().to_bits(),
        BoardParams::pint().kt_nm_per_a().to_bits()
    );
}

#[test]
fn fifteen_s_pack_voltage_ceiling_has_full_charge_margin() {
    let config = settings::KeelSettings::DEFAULT;
    assert_eq!(config.max_v().to_bits(), 66.0_f32.to_bits());
    let limits = keel_core::lifecycle::Envelope::parse(keel_core::lifecycle::RawEnvelope {
        drive: config.drive_current(),
        brake: config.brake_current(),
        min_voltage: config.min_voltage(),
        max_voltage: config.max_voltage(),
        max_motor_temp: Temperature::from_degrees_celsius(85.),
        max_fet_temp: Temperature::from_degrees_celsius(75.),
        max_abs_duty: 0.95,
    })
    .unwrap();
    let electrical = |volts| {
        keel_core::lifecycle::Electrical::parse(keel_core::lifecycle::RawElectrical {
            volts: Voltage::from_volts(volts),
            motor_temp: Temperature::from_degrees_celsius(25.),
            fet_temp: Temperature::from_degrees_celsius(25.),
            duty: 0.,
            traction: true,
            firmware_fault: false,
        })
        .unwrap()
    };
    let (protection, margin) = limits.rolling_with_params(
        electrical(63.),
        keel_core::lifecycle::Supply::parse(keel_core::lifecycle::RawSupply {
            discharge: config.discharge_current(),
            charge: config.charge_current(),
            resistance: config.resistance(),
        })
        .unwrap(),
        Speed::ZERO,
        config.board(),
    );
    assert!(matches!(protection, Protection::Available(_)));
    assert!((margin.as_ratio() - 1.).abs() < f32::EPSILON);
    let (protection, _) = limits.rolling_with_params(
        electrical(66.),
        keel_core::lifecycle::Supply::parse(keel_core::lifecycle::RawSupply {
            discharge: config.discharge_current(),
            charge: config.charge_current(),
            resistance: config.resistance(),
        })
        .unwrap(),
        Speed::ZERO,
        config.board(),
    );
    assert!(matches!(protection, Protection::Blocked));
}

#[test]
fn driving_rejects_app_data_and_custom_config_edits_and_defers_eeprom_write() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel");
    let mut worker = package.worker::<Worker>().expect("start worker");

    fw.set_clock_ticks(20);
    assert!(
        package
            .imu_read::<Sample>(pitch_rate_imu_sample())
            .is_some()
    );
    assert!(worker.step().is_some());

    // Queue an idle RAM edit first so persistence is pending before driving begins.
    let request = config_write_request(41.0, 6.0);
    assert_eq!(
        package
            .dispatch_app_data(&request)
            .expect("idle config edit")
            .as_bytes()
            .expect("reply")[6],
        1
    );
    let writes_before_driving = fw.eeprom_write_count();

    package
        .with_state_mut(|session| {
            session.control = ControlState::Driving {
                mode: ArmedMode::Ride,
                command: Command {
                    time: SystemInstant::from_ticks(20),
                    issued: Current::from_amps(4.0),
                },
            };
        })
        .expect("enter driving state");

    fw.set_clock_ticks(40);
    assert!(worker.step().is_some());
    assert_eq!(fw.eeprom_write_count(), writes_before_driving);

    let mut driving_req = request;
    driving_req[28..32].copy_from_slice(&49.0_f32.to_le_bytes());
    let app_reject = package
        .dispatch_app_data(&driving_req)
        .expect("driving config reject reply");
    assert_eq!(app_reject.as_bytes().expect("reply")[6], 0);

    let mut candidate_bytes =
        package.current_custom_config::<config_store::KeelCustomConfig, { config_store::VESC_TOOL_CONFIG_LEN }>().unwrap();
    let mut parsed_candidate = config_store::decode_vesc_tool_config(&candidate_bytes).unwrap();
    parsed_candidate = settings::KeelSettings::parse_stored(
        parsed_candidate.board().to_raw(),
        settings::RawElectricalLimits {
            drive_a: 49.0,
            brake_a: parsed_candidate.brake_a(),
            discharge_a: parsed_candidate.discharge_a(),
            charge_a: parsed_candidate.charge_a(),
            min_v: parsed_candidate.min_v(),
            max_v: parsed_candidate.max_v(),
        },
        parsed_candidate.resistance_ohm(),
    )
    .unwrap();
    candidate_bytes = config_store::encode_vesc_tool_config(parsed_candidate);
    assert_eq!(
        package.dispatch_custom_config_set(&candidate_bytes),
        Some(false)
    );

    let still_pending = package
        .dispatch_app_data(b"KEEL\x02\x0d")
        .expect("pending persistence while driving");
    let status = still_pending.as_bytes().expect("bytes");
    assert_eq!(status[7], ConfigPersistenceStatus::Pending as u8);
    assert_eq!(u32::from_le_bytes(status[8..12].try_into().unwrap()), 2);
    assert_eq!(
        package.with_state(|s| s.settings.drive_a().to_bits()),
        Some(41.0_f32.to_bits())
    );

    let stopped = package
        .dispatch_app_data(b"KEEL\x02\x03")
        .expect("stop packet accepted");
    let stop_bytes = stopped.as_bytes().expect("stop reply");
    assert_eq!(stop_bytes[5], 1);
    assert_eq!(stop_bytes[6], 0);
    fw.set_clock_ticks(60);
    assert!(worker.step().is_some());
    assert!(fw.eeprom_write_count() > writes_before_driving);
    let saved = package
        .dispatch_app_data(b"KEEL\x02\x0d")
        .expect("saved after stopping");
    assert_eq!(
        saved.as_bytes().expect("bytes")[7],
        ConfigPersistenceStatus::Saved as u8
    );
}
