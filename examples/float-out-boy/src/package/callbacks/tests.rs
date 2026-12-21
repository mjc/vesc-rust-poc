use super::FloatOutBoyAppData;
use crate::package::FloatOutBoyPackageState;
use crate::package::test_support::FloatOutBoyAppDataTestExt;
use crate::package::test_support::{
    default_float_out_boy_config_bytes, editable_config_from_state, sample_all_data_payloads,
    sample_all_data_payloads_with_ride_state,
};
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAllDataMode, FloatOutBoyAppDataCommand,
    FloatOutBoyMode, FloatOutBoyRunState,
};
use std::vec::Vec;
use vescpkg_rs::test_support::{FirmwareTest, TestCallbackContext};
use vescpkg_rs::{AppDataPacket, Energy, SignedRatio, SystemInstant};

fn handle_packet(
    state: &mut FloatOutBoyPackageState,
    now: SystemInstant,
    sent: &mut Vec<Vec<u8>>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    packet: AppDataPacket<'_>,
) -> bool {
    let mut now = || now;
    crate::package::test_support::dispatch_app_data_with_telemetry(
        state,
        telemetry,
        &mut now,
        &mut |bytes| {
            sent.push(Vec::from(bytes));
            true
        },
        packet.as_bytes(),
    )
}

fn last_log(firmware: &FirmwareTest) -> Vec<u8> {
    let mut bytes = [0; 128];
    let len = firmware.copy_last_log(&mut bytes);
    bytes[..len].to_vec()
}

#[test]
fn app_data_callback_logs_exact_truncated_header_lengths_before_dispatch() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut context = TestCallbackContext::new(&mut state);

    for (packet, expected) in [
        (
            [].as_slice(),
            b"Received command data too short: 0 bytes.".as_slice(),
        ),
        (
            [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID].as_slice(),
            b"Received command data too short: 1 byte.".as_slice(),
        ),
        (
            [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID - 1, 0].as_slice(),
            b"Invalid Package ID: 100".as_slice(),
        ),
    ] {
        let outcome = context.app_data::<FloatOutBoyAppData>(packet);
        assert_eq!(outcome.state_phase_count(), 0);
        assert_eq!(outcome.reply(), None);
        assert_eq!(last_log(&firmware), expected);
    }
}

#[test]
fn recorder_responses_and_reserved_debug_are_rejected_without_state_access() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut context = TestCallbackContext::new(&mut state);

    for command in [
        FloatOutBoyAppDataCommand::DataRecordHeader,
        FloatOutBoyAppDataCommand::DataRecordData,
        FloatOutBoyAppDataCommand::LcmDebug,
    ] {
        let packet = [FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, command.id()];
        let (handled, reply) = context.with_reply(|context, reply| {
            super::dispatch_app_data(context, &firmware.telemetry(), reply, &packet, &mut || {
                SystemInstant::from_ticks(0)
            })
        });
        assert!(!handled, "{command:?}");
        assert_eq!(reply.as_bytes(), None, "{command:?}");
        assert_eq!(context.state_phase_count(), 0, "{command:?}");
    }
}

#[test]
fn handler_rejects_empty_and_sends_valid_packets() {
    let app_data = SystemInstant::from_ticks(0);
    let mut sent = Vec::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    let telemetry = FirmwareTest::new();
    let empty_packet = AppDataPacket::from_bytes(&[]);
    assert!(!handle_packet(
        &mut state,
        app_data,
        &mut sent,
        &telemetry.telemetry(),
        empty_packet,
    ));
    assert!(sent.is_empty(), "unexpected packets: {sent:?}");

    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetAllData.id(),
        FloatOutBoyAllDataMode::from_source_id(1).source_id(),
    ];
    let packet = AppDataPacket::from_bytes(&request);
    assert!(handle_packet(
        &mut state,
        app_data,
        &mut sent,
        &telemetry.telemetry(),
        packet,
    ));
    assert_eq!(sent.len(), 1);
    assert_eq!(&sent[0][..3], &request);
}

#[test]
fn app_data_callback_dispatches_legacy_realtime_data_like_float_out_boy() {
    let app_data = SystemInstant::from_ticks(0);
    let mut sent = Vec::new();
    let telemetry = FirmwareTest::new();
    let payloads = sample_all_data_payloads();
    let expected = crate::protocol::encode_float_out_boy_get_realtime_data_response_with_remote(
        &payloads,
        SignedRatio::from_ratio_const(0.0),
        0.0,
    );
    let mut state = FloatOutBoyPackageState::new(payloads);
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetRealtimeData.id(),
    ];

    assert!(handle_packet(
        &mut state,
        app_data,
        &mut sent,
        &telemetry.telemetry(),
        AppDataPacket::from_bytes(&request),
    ));
    assert_eq!(sent.as_slice(), [expected.as_slice()]);
}

#[test]
fn app_data_callback_rejects_malformed_legacy_realtime_data_requests() {
    let app_data = SystemInstant::from_ticks(0);
    let mut sent = Vec::new();
    let telemetry = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    for request in [
        &[][..],
        &[FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID][..],
        &[100, 1][..],
    ] {
        assert!(!handle_packet(
            &mut state,
            app_data,
            &mut sent,
            &telemetry.telemetry(),
            AppDataPacket::from_bytes(request),
        ));
    }
    assert!(sent.is_empty(), "unexpected packets: {sent:?}");
}

#[test]
fn app_data_callback_routes_unified_remote_without_reply_and_rejects_removed_rc_move() {
    let mut sent = Vec::new();
    let telemetry = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let now = SystemInstant::from_ticks(30_001);
    let command = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::Remote.id(),
        127,
    ];

    assert!(handle_packet(
        &mut state,
        now,
        &mut sent,
        &telemetry.telemetry(),
        AppDataPacket::from_bytes(&command),
    ));
    assert_eq!(
        state.remote_input_for_test(),
        SignedRatio::from_ratio_const(1.0)
    );
    assert!(sent.is_empty(), "unexpected packets: {sent:?}");

    assert!(!handle_packet(
        &mut state,
        now,
        &mut sent,
        &telemetry.telemetry(),
        AppDataPacket::from_bytes(&[FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, 7, 1, 40, 2, 42]),
    ));
    assert!(sent.is_empty(), "unexpected packets: {sent:?}");
}

#[test]
fn app_data_callback_dispatches_without_main_loop_refresh_like_float_out_boy() {
    let app_data = SystemInstant::from_ticks(0);
    let mut sent = Vec::new();
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));

    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::RealtimeData.id(),
        0,
    ];
    let packet = AppDataPacket::from_bytes(&request);
    assert!(handle_packet(
        &mut state,
        app_data,
        &mut sent,
        &telemetry.telemetry(),
        packet,
    ));

    // Upstream `on_command_received` only dispatches app commands at
    // `third_party/float-out-boy/src/main.c:2143-2225`; READY engage and
    // IMU/motor refresh stay in `float_out_boy_thd` at `third_party/float-out-boy/src/main.c:772-1080`.
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );
}

fn assert_real_config_restore_context() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));
    let persisted = editable_config_from_state(&state);
    state.replace_serialized_config_for_test(&crate::config::FloatOutBoyConfigImage::defaults());

    let _ = TestCallbackContext::new(&mut state).app_data::<FloatOutBoyAppData>(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::ConfigRestore.id(),
    ]);
    assert_eq!(state.serialized_config(), persisted.as_bytes());
}

fn assert_real_config_save_context(firmware: &FirmwareTest) {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    state.initialize_time_epochs(SystemInstant::from_ticks(0));
    let expected = *state.serialized_config();

    let _ = TestCallbackContext::new(&mut state).app_data::<FloatOutBoyAppData>(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::ConfigSave.id(),
    ]);

    let persisted = firmware
        .with_effects(|effects| effects.eeprom().read_image::<320>())
        .expect("config save must write the complete EEPROM image");
    assert_eq!(&persisted[..expected.len()], &expected);
}

fn assert_real_lock_context() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

    let outcome = TestCallbackContext::new(&mut state).app_data::<FloatOutBoyAppData>(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::Lock.id(),
        1,
    ]);
    assert_eq!(outcome.state_phase_count(), 3);
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Disabled
    );
}

fn assert_real_handtest_restore_context() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));
    assert!(matches!(
        state.prepare_handtest_command(&[1]),
        Some(super::super::state::PreparedConfigRestore::AcceptedWithoutRead)
    ));

    let _ = TestCallbackContext::new(&mut state).app_data::<FloatOutBoyAppData>(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::HandTest.id(),
        0,
    ]);
    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal
    );
}

fn assert_real_flywheel_restore_context() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));
    assert!(matches!(
        state.prepare_flywheel_command(&[0x81, 90, 50, 30, 20, 1]),
        Some(super::super::state::PreparedConfigRestore::AcceptedWithoutRead)
    ));

    let _ = TestCallbackContext::new(&mut state).app_data::<FloatOutBoyAppData>(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::Flywheel.id(),
        0x80,
        0,
        0,
        0,
        0,
        0,
    ]);
    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal
    );
}

#[test]
fn effectful_app_data_commands_use_the_real_phased_callback_context() {
    let firmware = FirmwareTest::new();

    assert_real_config_save_context(&firmware);
    assert_real_config_restore_context();
    assert_real_lock_context();
    assert_real_handtest_restore_context();
    assert_real_flywheel_restore_context();
}

#[test]
fn tune_application_uses_one_state_phase() {
    let firmware = FirmwareTest::new();
    let packets = [
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneDefaults.id(),
        ][..],
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RuntimeTune.id(),
            0xA3,
            0x21,
            0xA3,
            0x54,
            0xB9,
            0x20,
            0x71,
            0xD4,
            0xA5,
            0x43,
            0x21,
            0xFF,
            0x86,
            0xA5,
            0x47,
            0x63,
            0x82,
        ],
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneTilt.id(),
            1,
            15,
            85,
            25,
            30,
        ],
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneOther.id(),
            0xFE,
            25,
            20,
            15,
            25,
            7,
            110,
            30,
            20,
            25,
            35,
            40,
            50,
            8,
        ],
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Booster.id(),
            0xA3,
            0x04,
            0x21,
            0xF2,
        ],
    ];
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let mut expected = state.clone();
    let mut sent = Vec::new();
    for packet in packets {
        assert!(handle_packet(
            &mut expected,
            SystemInstant::from_ticks(0),
            &mut sent,
            &firmware.telemetry(),
            AppDataPacket::from_bytes(packet),
        ));
    }

    let mut context = TestCallbackContext::new(&mut state);
    for packet in packets {
        assert_eq!(
            context
                .app_data::<FloatOutBoyAppData>(packet)
                .state_phase_count(),
            1
        );
    }
    drop(context);
    assert_eq!(state, expected);
}

#[test]
fn app_data_callback_encodes_alerts_list_in_single_state_phase() {
    let firmware = FirmwareTest::new().with_firmware_fault(vescpkg_rs::FirmwareFault::Active(
        vescpkg_rs::FirmwareFaultId::OverTemperatureFet,
    ));
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.refresh_runtime_state(
        &firmware.telemetry(),
        &firmware.imu(),
        SystemInstant::from_ticks(42),
    );
    let mut expected_state = state.clone();
    let mut expected_sent = Vec::new();
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::AlertsList.id(),
    ];
    assert!(handle_packet(
        &mut expected_state,
        SystemInstant::from_ticks(0),
        &mut expected_sent,
        &firmware.telemetry(),
        AppDataPacket::from_bytes(&request),
    ));
    let expected = &expected_sent[0];

    let outcome = TestCallbackContext::new(&mut state).app_data::<FloatOutBoyAppData>(&request);
    assert_eq!(outcome.state_phase_count(), 1);
    assert_eq!(outcome.reply(), Some(expected.as_slice()));
}

fn assert_query_callback_cases(
    expected: &mut FloatOutBoyPackageState,
    actual: &mut FloatOutBoyPackageState,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    cases: &[(&[u8], usize, bool)],
) {
    let mut context = TestCallbackContext::new(actual);
    for &(packet, expected_phases, expects_reply) in cases {
        let mut expected_sent = Vec::new();
        assert!(handle_packet(
            expected,
            SystemInstant::from_ticks(0),
            &mut expected_sent,
            telemetry,
            AppDataPacket::from_bytes(packet),
        ));
        let outcome = context.app_data::<FloatOutBoyAppData>(packet);
        assert_eq!(
            outcome.state_phase_count(),
            expected_phases,
            "packet={packet:?}"
        );
        assert_eq!(
            outcome.reply(),
            expects_reply.then(|| expected_sent[0].as_slice()),
            "packet={packet:?}"
        );
    }
}

fn phased_query_test_firmware() -> FirmwareTest {
    let firmware = FirmwareTest::new()
        .with_input_voltage_and_temperatures(
            vescpkg_rs::InputVoltage::new(vescpkg_rs::Voltage::from_volts(74.5)),
            vescpkg_rs::MosfetTemperature::new(vescpkg_rs::Temperature::from_degrees_celsius(43.2)),
            vescpkg_rs::MotorTemperature::new(vescpkg_rs::Temperature::from_degrees_celsius(54.1)),
        )
        .with_battery_level_remaining(vescpkg_rs::WattHoursRemaining::new(
            Energy::from_watt_hours(180.0),
        ));
    firmware.set_gnss_available(true);
    firmware
}

#[test]
fn query_app_data_callbacks_preserve_wire_bytes_with_minimal_state_phases() {
    let firmware = phased_query_test_firmware();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut expected = state.clone();

    let mut selected_with_gnss = vec![
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::RealtimeDataSelected.id(),
        0,
    ];
    selected_with_gnss.extend_from_slice(&0xffff_u32.to_be_bytes());
    selected_with_gnss.extend_from_slice(&(1_u32 << 9).to_be_bytes());

    let p = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    let m = FloatOutBoyAllDataMode::from_source_id;
    let cases: [(&[u8], usize, bool); 11] = [
        (&[p, FloatOutBoyAppDataCommand::PrintInfo.id()], 0, false),
        (&[p, FloatOutBoyAppDataCommand::Experiment.id()], 0, false),
        (
            &[p, FloatOutBoyAppDataCommand::RealtimeDataIds.id()],
            0,
            true,
        ),
        (&[p, FloatOutBoyAppDataCommand::Info.id(), 1], 1, true),
        (&[p, FloatOutBoyAppDataCommand::Info.id(), 2], 1, true),
        (
            &[p, FloatOutBoyAppDataCommand::GetRealtimeData.id()],
            1,
            true,
        ),
        (&[p, FloatOutBoyAppDataCommand::RealtimeData.id()], 1, true),
        (selected_with_gnss.as_slice(), 1, true),
        (
            &[
                p,
                FloatOutBoyAppDataCommand::GetAllData.id(),
                m(1).source_id(),
            ],
            1,
            true,
        ),
        (
            &[
                p,
                FloatOutBoyAppDataCommand::GetAllData.id(),
                m(2).source_id(),
            ],
            1,
            true,
        ),
        (
            &[
                p,
                FloatOutBoyAppDataCommand::GetAllData.id(),
                m(3).source_id(),
            ],
            1,
            true,
        ),
    ];

    assert_query_callback_cases(&mut expected, &mut state, &firmware.telemetry(), &cases);
    assert_eq!(state, expected);
}

#[test]
fn lcm_app_data_callbacks_preserve_wire_bytes_with_minimal_state_phases() {
    let firmware = phased_query_test_firmware();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.set_lcm_hardware_mode_for_test(crate::leds::FloatOutBoyLedMode::External);
    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || SystemInstant::from_ticks(0),
        &mut |_| true,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::LcmLightControl.id(),
            50,
            25,
            10,
            0xaa,
            0xbb,
        ],
    ));
    let mut expected = state.clone();

    let p = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    let cases: [(&[u8], usize, bool); 5] = [
        (&[p, FloatOutBoyAppDataCommand::LcmLightInfo.id()], 1, true),
        (&[p, FloatOutBoyAppDataCommand::LcmDeviceInfo.id()], 1, true),
        (&[p, FloatOutBoyAppDataCommand::LcmGetBattery.id()], 1, true),
        (
            &[
                p,
                FloatOutBoyAppDataCommand::LightsControl.id(),
                0,
                0,
                0,
                1,
                0,
            ],
            1,
            true,
        ),
        (
            &[
                p,
                FloatOutBoyAppDataCommand::LcmPoll.id(),
                b'b',
                b'o',
                b'a',
                b'r',
                b'd',
                0,
            ],
            1,
            true,
        ),
    ];

    assert_query_callback_cases(&mut expected, &mut state, &firmware.telemetry(), &cases);
    assert_eq!(state, expected);
}

#[test]
fn query_app_data_early_rejections_and_fault_fast_path_skip_state_lock() {
    let firmware = FirmwareTest::new().with_firmware_fault(vescpkg_rs::FirmwareFault::Active(
        vescpkg_rs::FirmwareFaultId::AbsoluteOverCurrent,
    ));
    firmware.set_gnss_available(false);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut context = TestCallbackContext::new(&mut state);

    let outcome = context.app_data::<FloatOutBoyAppData>(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::RealtimeDataSelected.id(),
        0,
        0,
    ]);
    assert_eq!(outcome.state_phase_count(), 0);
    assert_eq!(outcome.reply(), None);

    let mut gnss_selected = vec![
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::RealtimeDataSelected.id(),
        0,
    ];
    gnss_selected.extend_from_slice(&0_u32.to_be_bytes());
    gnss_selected.extend_from_slice(&(1_u32 << 9).to_be_bytes());
    let outcome = context.app_data::<FloatOutBoyAppData>(&gnss_selected);
    assert_eq!(outcome.state_phase_count(), 0);
    assert_eq!(outcome.reply(), None);

    let outcome = context.app_data::<FloatOutBoyAppData>(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetAllData.id(),
    ]);
    assert_eq!(outcome.state_phase_count(), 0);
    assert_eq!(outcome.reply(), None);

    let expected_fault = crate::protocol::encode_float_out_boy_all_data_fault_response(
        vescpkg_rs::FirmwareFaultId::AbsoluteOverCurrent.wire_code(),
    );
    let outcome = context.app_data::<FloatOutBoyAppData>(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetAllData.id(),
        FloatOutBoyAllDataMode::from_source_id(1).source_id(),
    ]);
    assert_eq!(outcome.state_phase_count(), 0);
    assert_eq!(outcome.reply(), Some(expected_fault.as_bytes()));
}

#[test]
fn data_recorder_status_reply_preserves_wire_bytes() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::DataRecordRequest.id(),
        1,
        1,
        1,
    ];
    let outcome = TestCallbackContext::new(&mut state).app_data::<FloatOutBoyAppData>(&request);

    assert_eq!(outcome.state_phase_count(), 1);
    assert_eq!(outcome.reply(), Some(&[101, 41, 1, 0b111, 1, 0, 3][..]));
}

#[test]
fn data_recorder_callback_preserves_header_and_paged_data() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut context = TestCallbackContext::new(&mut state);
    let mut enable = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::DataRecordRequest.id(),
        1,
        1,
        1,
    ];
    let _ = context.app_data::<FloatOutBoyAppData>(&enable);
    for timestamp in 1..=24 {
        context.context_mut().with_state_mut(|state| {
            state.sample_data_recorder(SystemInstant::from_ticks(timestamp));
        });
    }
    enable[4] = 0;
    let _ = context.app_data::<FloatOutBoyAppData>(&enable);

    let header = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::DataRecordRequest.id(),
        2,
        1,
    ];
    let outcome = context.app_data::<FloatOutBoyAppData>(&header);
    assert_eq!(outcome.state_phase_count(), 1);
    let reply = outcome.reply().expect("header reply");
    assert_eq!(reply.len(), 188);
    assert_eq!(&reply[..6], &[101, 42, 0, 0, 0, 24]);

    for (offset, expected_len, first_timestamp, last_timestamp) in
        [(0_u32, 501_usize, 1_u32, 15_u32), (15, 303, 16, 24)]
    {
        let offset = offset.to_be_bytes();
        let request = [
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::DataRecordRequest.id(),
            2,
            2,
            offset[0],
            offset[1],
            offset[2],
            offset[3],
        ];
        let outcome = context.app_data::<FloatOutBoyAppData>(&request);
        assert_eq!(outcome.state_phase_count(), 1);
        let reply = outcome.reply().expect("data reply");
        assert_eq!(reply.len(), expected_len);
        assert_eq!(
            &reply[..6],
            &[101, 43, offset[0], offset[1], offset[2], offset[3]]
        );
        assert_eq!(&reply[6..10], &first_timestamp.to_be_bytes());
        let last_sample_timestamp = expected_len - 33;
        assert_eq!(
            &reply[last_sample_timestamp..last_sample_timestamp + 4],
            &last_timestamp.to_be_bytes()
        );
    }

    let past_end = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::DataRecordRequest.id(),
        2,
        2,
        0,
        0,
        0,
        24,
    ];
    let outcome = context.app_data::<FloatOutBoyAppData>(&past_end);
    assert_eq!(outcome.state_phase_count(), 1);
    assert_eq!(outcome.reply(), Some(&[101, 43, 0, 0, 0, 24][..]));
}

#[test]
fn data_recorder_callback_suppresses_empty_and_unavailable_replies() {
    for unavailable in [false, true] {
        let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
        if unavailable {
            state.stop_data_recorder();
        }
        let mut context = TestCallbackContext::new(&mut state);
        let empty_data = [
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::DataRecordRequest.id(),
            2,
            2,
            0,
            0,
            0,
            0,
        ];
        let outcome = context.app_data::<FloatOutBoyAppData>(&empty_data);
        assert_eq!(outcome.state_phase_count(), 1);
        assert_eq!(outcome.reply(), None);
        if unavailable {
            let unavailable_status = [
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::DataRecordRequest.id(),
                1,
                0,
            ];
            let outcome = context.app_data::<FloatOutBoyAppData>(&unavailable_status);
            assert_eq!(outcome.state_phase_count(), 1);
            assert_eq!(outcome.reply(), None);
        }
    }
}
