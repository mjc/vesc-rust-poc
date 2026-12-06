use super::{FloatOutBoyAppData, handle_float_out_boy_app_data_packet};
use crate::package::FloatOutBoyPackageState;
use crate::package::test_support::{
    default_float_out_boy_config_bytes, editable_config_from_state, sample_all_data_payloads,
    sample_all_data_payloads_with_ride_state,
};
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAllDataMode, FloatOutBoyAppDataCommand,
    FloatOutBoyMode, FloatOutBoyRunState,
};
use std::vec::Vec;
use vescpkg_rs::AppDataPacket;
use vescpkg_rs::test_support::{
    FirmwareTest, invoke_stateful_app_data_handler, invoke_stateful_app_data_handler_with_reply,
};
use vescpkg_rs::{SignedRatio, TimestampTicks};

fn handle_packet(
    state: &mut FloatOutBoyPackageState,
    now: TimestampTicks,
    sent: &mut Vec<Vec<u8>>,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    packet: AppDataPacket<'_>,
) -> bool {
    let Some((command, payload)) = vescpkg_rs::protocol_app_data::parse_app_data_command(
        packet.as_bytes(),
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    ) else {
        return false;
    };
    let mut now = || now;
    let mut record_packet = |bytes: &[u8]| {
        sent.push(Vec::from(bytes));
        true
    };
    handle_float_out_boy_app_data_packet(
        state,
        telemetry,
        &mut now,
        &mut record_packet,
        command,
        payload,
    )
}

fn last_log(firmware: &FirmwareTest) -> Vec<u8> {
    let mut bytes = [0; 128];
    let len = firmware.copy_last_log(&mut bytes);
    bytes[..len].to_vec()
}

#[test]
fn app_data_callback_logs_exact_truncated_header_lengths_before_dispatch() {
    let _state_lock = super::super::custom_config::lock_test_float_out_boy_config_state();
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());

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
        assert!(invoke_stateful_app_data_handler::<FloatOutBoyAppData>(
            packet
        ));
        assert_eq!(last_log(&firmware), expected);
    }
}

#[test]
fn handler_rejects_empty_and_sends_valid_packets() {
    let app_data = TimestampTicks::from_ticks(0);
    let mut sent = Vec::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    let telemetry = FirmwareTest::new();
    let empty_packet = AppDataPacket::from_bytes(&[]);
    assert!(!handle_packet(
        &mut state,
        app_data,
        &mut sent,
        telemetry.telemetry(),
        empty_packet,
    ));
    assert!(sent.is_empty());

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
        telemetry.telemetry(),
        packet,
    ));
    assert_eq!(sent.len(), 1);
    assert_eq!(&sent[0][..3], &request);
}

#[test]
fn app_data_callback_dispatches_legacy_realtime_data_like_float_out_boy() {
    let app_data = TimestampTicks::from_ticks(0);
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
        telemetry.telemetry(),
        AppDataPacket::from_bytes(&request),
    ));
    assert_eq!(sent.as_slice(), [expected.as_slice()]);
}

#[test]
fn app_data_callback_rejects_malformed_legacy_realtime_data_requests() {
    let app_data = TimestampTicks::from_ticks(0);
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
            telemetry.telemetry(),
            AppDataPacket::from_bytes(request),
        ));
    }
    assert!(sent.is_empty());
}

#[test]
fn app_data_callback_routes_unified_remote_without_reply_and_rejects_removed_rc_move() {
    let mut sent = Vec::new();
    let telemetry = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let now = TimestampTicks::from_ticks(30_001);
    let command = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::Remote.id(),
        127,
    ];

    assert!(handle_packet(
        &mut state,
        now,
        &mut sent,
        telemetry.telemetry(),
        AppDataPacket::from_bytes(&command),
    ));
    assert_eq!(
        state.remote_input_for_test(),
        SignedRatio::from_ratio_const(1.0)
    );
    assert!(sent.is_empty());

    assert!(!handle_packet(
        &mut state,
        now,
        &mut sent,
        telemetry.telemetry(),
        AppDataPacket::from_bytes(&[FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, 7, 1, 40, 2, 42]),
    ));
    assert!(sent.is_empty());
}

#[test]
fn app_data_callback_dispatches_without_main_loop_refresh_like_float_out_boy() {
    let app_data = TimestampTicks::from_ticks(0);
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
        telemetry.telemetry(),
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
    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());

    assert!(invoke_stateful_app_data_handler::<FloatOutBoyAppData>(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::ConfigRestore.id(),
    ]));
    drop(installed);
    assert_eq!(state.serialized_config(), persisted.as_bytes());
}

fn assert_real_config_save_context(firmware: &FirmwareTest) {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    state.initialize_time_epochs(TimestampTicks::from_ticks(0));
    let expected = *state.serialized_config();
    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());

    assert!(invoke_stateful_app_data_handler::<FloatOutBoyAppData>(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::ConfigSave.id(),
    ]));
    drop(installed);

    let persisted = firmware
        .with_effects(|effects| firmware.eeprom().read_image::<320>(effects))
        .expect("config save must write the complete EEPROM image");
    assert_eq!(&persisted[..expected.len()], &expected);
}

fn assert_real_lock_context() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));
    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());

    assert_eq!(
        vescpkg_rs::test_support::invoke_stateful_app_data_handler_with_phase_count::<
            FloatOutBoyAppData,
        >(&[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Lock.id(),
            1,
        ]),
        Some(3)
    );
    drop(installed);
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
    assert_eq!(state.prepare_handtest_command(&[1]), Some(false));
    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());

    assert!(invoke_stateful_app_data_handler::<FloatOutBoyAppData>(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::HandTest.id(),
        0,
    ]));
    drop(installed);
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
    assert_eq!(
        state.prepare_flywheel_command(&[0x81, 90, 50, 30, 20, 1]),
        Some(false)
    );
    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());

    assert!(invoke_stateful_app_data_handler::<FloatOutBoyAppData>(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::Flywheel.id(),
        0x80,
        0,
        0,
        0,
        0,
        0,
    ]));
    drop(installed);
    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal
    );
}

#[test]
fn effectful_app_data_commands_use_the_real_phased_callback_context() {
    let _state_lock = super::super::custom_config::lock_test_float_out_boy_config_state();
    let firmware = FirmwareTest::new();

    assert_real_config_save_context(&firmware);
    assert_real_config_restore_context();
    assert_real_lock_context();
    assert_real_handtest_restore_context();
    assert_real_flywheel_restore_context();
}

#[test]
fn tune_application_uses_one_state_phase() {
    let _state_lock = super::super::custom_config::lock_test_float_out_boy_config_state();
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
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let mut state = FloatOutBoyPackageState::new(payloads);
    let mut expected = FloatOutBoyPackageState::new(payloads);
    let mut sent = Vec::new();
    for packet in packets {
        assert!(handle_packet(
            &mut expected,
            TimestampTicks::from_ticks(0),
            &mut sent,
            firmware.telemetry(),
            AppDataPacket::from_bytes(packet),
        ));
    }
    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());

    for packet in packets {
        assert_eq!(
            vescpkg_rs::test_support::invoke_stateful_app_data_handler_with_phase_count::<
                FloatOutBoyAppData,
            >(packet),
            Some(1)
        );
    }
    drop(installed);
    assert_eq!(state, expected);
}

#[test]
fn app_data_callback_encodes_alerts_list_in_single_state_phase() {
    let _state_lock = super::super::custom_config::lock_test_float_out_boy_config_state();
    let firmware =
        FirmwareTest::new().with_firmware_fault(vescpkg_rs::prelude::FirmwareFault::Active(
            vescpkg_rs::prelude::FirmwareFaultId::OverTemperatureFet,
        ));
    let build_state = || {
        let mut s = FloatOutBoyPackageState::new(sample_all_data_payloads());
        s.refresh_runtime_state(
            firmware.telemetry(),
            firmware.imu(),
            TimestampTicks::from_ticks(42),
        );
        s
    };
    let mut state = build_state();
    let mut expected_state = build_state();
    let mut expected_sent = Vec::new();
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::AlertsList.id(),
    ];
    assert!(handle_packet(
        &mut expected_state,
        TimestampTicks::from_ticks(0),
        &mut expected_sent,
        firmware.telemetry(),
        AppDataPacket::from_bytes(&request),
    ));
    let expected = &expected_sent[0];

    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());

    let mut reply_buf = [0_u8; 511];
    assert_eq!(
        invoke_stateful_app_data_handler_with_reply::<FloatOutBoyAppData>(&request, &mut reply_buf),
        Some((1, Some(expected.len())))
    );
    assert_eq!(&reply_buf[..expected.len()], expected.as_slice());
}

fn assert_query_callback_cases(
    expected: &mut FloatOutBoyPackageState,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    cases: &[(&[u8], usize, bool)],
) {
    for &(packet, expected_phases, expects_reply) in cases {
        let mut expected_sent = Vec::new();
        assert!(handle_packet(
            expected,
            TimestampTicks::from_ticks(0),
            &mut expected_sent,
            telemetry,
            AppDataPacket::from_bytes(packet),
        ));
        let mut reply_buf = [0_u8; 511];
        let result = invoke_stateful_app_data_handler_with_reply::<FloatOutBoyAppData>(
            packet,
            &mut reply_buf,
        );
        let expected_len = expects_reply.then(|| expected_sent[0].len());
        assert_eq!(
            result,
            Some((expected_phases, expected_len)),
            "packet={packet:?}"
        );
        if let Some(len) = expected_len {
            assert_eq!(&reply_buf[..len], expected_sent[0].as_slice());
        }
    }
}

fn phased_query_test_firmware() -> FirmwareTest {
    let firmware = FirmwareTest::new()
        .with_input_voltage_and_temperatures(
            vescpkg_rs::prelude::InputVoltage::new(vescpkg_rs::prelude::Voltage::from_volts(74.5)),
            vescpkg_rs::prelude::MosfetTemperature::new(
                vescpkg_rs::prelude::Temperature::from_degrees_celsius(43.2),
            ),
            vescpkg_rs::prelude::MotorTemperature::new(
                vescpkg_rs::prelude::Temperature::from_degrees_celsius(54.1),
            ),
        )
        .with_battery_level_remaining(vescpkg_rs::prelude::WattHoursRemaining::new(
            vescpkg_rs::prelude::Energy::from_watt_hours(180.0),
        ));
    firmware.set_gnss_available(true);
    firmware
}

#[test]
fn query_app_data_callbacks_preserve_wire_bytes_with_minimal_state_phases() {
    let _state_lock = super::super::custom_config::lock_test_float_out_boy_config_state();
    let firmware = phased_query_test_firmware();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut expected = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());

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

    assert_query_callback_cases(&mut expected, firmware.telemetry(), &cases);
    drop(installed);
    assert_eq!(state, expected);
}

#[test]
fn lcm_app_data_callbacks_preserve_wire_bytes_with_minimal_state_phases() {
    let _state_lock = super::super::custom_config::lock_test_float_out_boy_config_state();
    let firmware = phased_query_test_firmware();
    let build_state = || {
        let mut s = FloatOutBoyPackageState::new(sample_all_data_payloads());
        s.set_lcm_hardware_mode_for_test(crate::leds::FloatOutBoyLedMode::External);
        assert!(s.handle_packet_with_telemetry(
            firmware.telemetry(),
            &mut || TimestampTicks::from_ticks(0),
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
        s
    };
    let mut state = build_state();
    let mut expected = build_state();
    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());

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

    assert_query_callback_cases(&mut expected, firmware.telemetry(), &cases);
    drop(installed);
    assert_eq!(state, expected);
}

#[test]
fn query_app_data_early_rejections_and_fault_fast_path_skip_state_lock() {
    let _state_lock = super::super::custom_config::lock_test_float_out_boy_config_state();
    let firmware =
        FirmwareTest::new().with_firmware_fault(vescpkg_rs::prelude::FirmwareFault::Active(
            vescpkg_rs::prelude::FirmwareFaultId::AbsoluteOverCurrent,
        ));
    firmware.set_gnss_available(false);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());

    let mut reply_buf = [0_u8; 511];
    assert_eq!(
        invoke_stateful_app_data_handler_with_reply::<FloatOutBoyAppData>(
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::RealtimeDataSelected.id(),
                0,
                0,
            ],
            &mut reply_buf,
        ),
        Some((0, None))
    );

    let mut gnss_selected = vec![
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::RealtimeDataSelected.id(),
        0,
    ];
    gnss_selected.extend_from_slice(&0_u32.to_be_bytes());
    gnss_selected.extend_from_slice(&(1_u32 << 9).to_be_bytes());
    assert_eq!(
        invoke_stateful_app_data_handler_with_reply::<FloatOutBoyAppData>(
            &gnss_selected,
            &mut reply_buf,
        ),
        Some((0, None))
    );

    assert_eq!(
        invoke_stateful_app_data_handler_with_reply::<FloatOutBoyAppData>(
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::GetAllData.id(),
            ],
            &mut reply_buf,
        ),
        Some((0, None))
    );

    let expected_fault = crate::protocol::encode_float_out_boy_all_data_fault_response(
        vescpkg_rs::prelude::FirmwareFaultId::AbsoluteOverCurrent.wire_code(),
    );
    let result = invoke_stateful_app_data_handler_with_reply::<FloatOutBoyAppData>(
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::GetAllData.id(),
            FloatOutBoyAllDataMode::from_source_id(1).source_id(),
        ],
        &mut reply_buf,
    );
    assert_eq!(result, Some((0, Some(expected_fault.as_bytes().len()))));
    assert_eq!(
        &reply_buf[..expected_fault.as_bytes().len()],
        expected_fault.as_bytes()
    );
}

#[test]
fn data_recorder_status_reply_preserves_wire_bytes() {
    let _state_lock = super::super::custom_config::lock_test_float_out_boy_config_state();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());

    let mut reply_buf = [0_u8; 511];
    let request = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::DataRecordRequest.id(),
        1,
        1,
        1,
    ];
    let result =
        invoke_stateful_app_data_handler_with_reply::<FloatOutBoyAppData>(&request, &mut reply_buf);

    assert_eq!(result, Some((1, Some(7))));
    assert_eq!(&reply_buf[..7], &[101, 41, 1, 0b111, 1, 0, 3]);
    drop(installed);
}

#[test]
fn data_recorder_callback_preserves_header_and_paged_data() {
    let _state_lock = super::super::custom_config::lock_test_float_out_boy_config_state();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut discard_reply = |_: &[u8]| true;
    state.handle_data_recorder_packet(&mut discard_reply, &[1, 1, 1]);
    for timestamp in 1..=24 {
        state.sample_data_recorder(TimestampTicks::from_ticks(timestamp));
    }
    state.handle_data_recorder_packet(&mut discard_reply, &[1, 1, 0]);

    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());
    let mut reply_buf = [0_u8; 511];

    let header = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::DataRecordRequest.id(),
        2,
        1,
    ];
    assert_eq!(
        invoke_stateful_app_data_handler_with_reply::<FloatOutBoyAppData>(&header, &mut reply_buf,),
        Some((1, Some(172)))
    );
    assert_eq!(&reply_buf[..6], &[101, 42, 0, 0, 0, 24]);

    for (offset, expected_len, first_timestamp, last_timestamp) in
        [(0_u32, 502_usize, 1_u32, 16_u32), (16, 254, 17, 24)]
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
        assert_eq!(
            invoke_stateful_app_data_handler_with_reply::<FloatOutBoyAppData>(
                &request,
                &mut reply_buf,
            ),
            Some((1, Some(expected_len)))
        );
        assert_eq!(
            &reply_buf[..6],
            &[101, 43, offset[0], offset[1], offset[2], offset[3]]
        );
        assert_eq!(&reply_buf[6..10], &first_timestamp.to_be_bytes());
        let last_sample_timestamp = expected_len - 31;
        assert_eq!(
            &reply_buf[last_sample_timestamp..last_sample_timestamp + 4],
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
    assert_eq!(
        invoke_stateful_app_data_handler_with_reply::<FloatOutBoyAppData>(
            &past_end,
            &mut reply_buf,
        ),
        Some((1, Some(6)))
    );
    assert_eq!(&reply_buf[..6], &[101, 43, 0, 0, 0, 24]);
    drop(installed);
}

#[test]
fn data_recorder_callback_suppresses_empty_and_unavailable_replies() {
    let _state_lock = super::super::custom_config::lock_test_float_out_boy_config_state();
    let mut reply_buf = [0_u8; 511];
    for unavailable in [false, true] {
        let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
        if unavailable {
            state.stop_data_recorder();
        }
        let installed =
            super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
        assert!(installed.is_some());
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
        assert_eq!(
            invoke_stateful_app_data_handler_with_reply::<FloatOutBoyAppData>(
                &empty_data,
                &mut reply_buf,
            ),
            Some((1, None))
        );
        if unavailable {
            let unavailable_status = [
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::DataRecordRequest.id(),
                1,
                0,
            ];
            assert_eq!(
                invoke_stateful_app_data_handler_with_reply::<FloatOutBoyAppData>(
                    &unavailable_status,
                    &mut reply_buf,
                ),
                Some((1, None))
            );
        }
        drop(installed);
    }
}
