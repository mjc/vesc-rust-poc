use super::{FloatOutBoyPackageState, RideModifierInput, config_storage::FLOAT_OUT_BOY_EEPROM_LEN};
use crate::beeper::FloatOutBoyBeeperLevel;
use crate::config::FloatOutBoyParkingBrakeMode;
use crate::motor_torque::MotorTorque;
use crate::package::test_support::{
    collect_beeper_ticks, sample_all_data_payloads_with_ride_state, stationary_imu_sample,
};
use crate::package::threads::tick_float_out_boy_main_thread_with;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAllDataPayloads, FloatOutBoyAppDataCommand,
    FloatOutBoyMode, FloatOutBoyRunState, FloatOutBoyWheelSlipState,
};
use crate::trail::{TrailConfigV1, TrailMode};
use vescpkg_rs::prelude::{
    Angle, AngularVelocity, Current, Ratio, Rpm, SampleRate, SignedRatio, Speed, TimestampTicks,
    VescSeconds, Voltage,
};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    AdcVoltage, AngleCurrentGain, BatteryCellCount, CustomConfigScaledValue,
    DirectionalMotorCurrent, DutyCycle, ElectricalSpeed, InputCurrent, InputVoltage,
    MahonyPitchGain, MahonyRollGain, MotorCurrent, RpmPerSecond, TotalMotorCurrent, VehicleSpeed,
};

const TUNE_DEFAULTS_PACKET: &[u8] = &[
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::TuneDefaults.id(),
];
const RUNTIME_TUNE_PACKET: &[u8] = &[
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
];
const TILT_TUNE_PACKET: &[u8] = &[
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::TuneTilt.id(),
    1,
    15,
    85,
    25,
    30,
];
const OTHER_TUNE_PACKET: &[u8] = &[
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
];
const BOOSTER_PACKET: &[u8] = &[
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::Booster.id(),
    0xA3,
    0x04,
    0x21,
    0xF2,
];

#[test]
fn runtime_only_tunes_leave_persisted_config_unchanged_across_restart() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        AngleCurrentGain::new(15.0)
    ));
    let candidate = state.serialized_config;
    assert!(state.store_serialized_config(candidate.as_bytes()));
    let persisted_config = state.serialized_config;
    let mut persisted_image = [0; FLOAT_OUT_BOY_EEPROM_LEN];
    assert!(
        firmware
            .with_effects(|effects| effects.eeprom().read_bytes(&mut persisted_image))
            .is_ok()
    );
    let mut now = || TimestampTicks::from_ticks(0);
    let mut reply = |_bytes: &[u8]| true;
    let packets = [
        TUNE_DEFAULTS_PACKET,
        RUNTIME_TUNE_PACKET,
        TILT_TUNE_PACKET,
        OTHER_TUNE_PACKET,
        BOOSTER_PACKET,
    ];

    for packet in &packets {
        assert!(state.handle_packet_with_telemetry(
            &firmware.telemetry(),
            &mut now,
            &mut reply,
            packet,
        ));
        let mut current_image = [0; FLOAT_OUT_BOY_EEPROM_LEN];
        assert!(
            firmware
                .with_effects(|effects| effects.eeprom().read_bytes(&mut current_image))
                .is_ok()
        );
        assert_eq!(current_image, persisted_image);
    }

    assert_ne!(state.serialized_config, persisted_config);
    let restarted =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());
    assert_eq!(restarted.serialized_config, persisted_config);
}

#[test]
fn runtime_tune_refreshes_idle_epoch_like_refloat_reconfigure() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.idle_ticks.restart(TimestampTicks::from_ticks(7));
    let mut now = || TimestampTicks::from_ticks(42);

    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut |_| true,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RuntimeTune.id(),
        ],
    ));

    assert_eq!(state.idle_ticks.started(), TimestampTicks::from_ticks(42));
}

#[test]
fn other_reconfigure_commands_refresh_idle_epoch_like_refloat() {
    let firmware = FirmwareTest::new();
    let packets: &[&[u8]] = &[
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneDefaults.id(),
        ],
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneOther.id(),
            0,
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
        ],
    ];

    for packet in packets {
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        state.idle_ticks.restart(TimestampTicks::from_ticks(7));
        assert!(state.handle_packet_with_telemetry(
            &firmware.telemetry(),
            &mut || TimestampTicks::from_ticks(42),
            &mut |_| true,
            packet,
        ));
        assert_eq!(state.idle_ticks.started(), TimestampTicks::from_ticks(42));
    }
}

#[test]
fn runtime_tune_reconfigures_once_after_applying_all_blocks() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut packet = RUNTIME_TUNE_PACKET.to_vec();
    packet.extend_from_slice(&[0x54, 0x63]);
    state.idle_ticks.restart(TimestampTicks::from_ticks(7));
    state.internal_led_refresh_pending = false;

    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(42),
        &mut |_| true,
        &packet,
    ));
    assert_eq!(state.idle_ticks.started(), TimestampTicks::from_ticks(42));
    assert!(state.internal_led_refresh_pending);
    assert_ne!(
        state.serialized_config,
        crate::config::FloatOutBoyConfigImage::defaults()
    );
}

#[test]
fn non_reconfigure_tune_commands_preserve_idle_epoch_like_refloat() {
    let firmware = FirmwareTest::new();
    let packets: &[&[u8]] = &[
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Booster.id(),
            0,
            0,
            0,
            0,
        ],
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneTilt.id(),
            0,
            0,
            0,
            0,
            0,
        ],
    ];

    for packet in packets {
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        state.idle_ticks.restart(TimestampTicks::from_ticks(7));
        assert!(state.handle_packet_with_telemetry(
            &firmware.telemetry(),
            &mut || TimestampTicks::from_ticks(42),
            &mut |_| true,
            packet,
        ));
        assert_eq!(state.idle_ticks.started(), TimestampTicks::from_ticks(7));
    }
}

#[test]
fn booster_command_decodes_nibbles_and_acknowledges_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    state.refresh_config_runtime_state();
    let mut now = || TimestampTicks::from_ticks(0);
    let mut reply = |_bytes: &[u8]| true;

    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        BOOSTER_PACKET,
    ));

    let balance = state.serialized_config.balance();
    assert_eq!(balance.booster_angle(), Angle::from_degrees(8.0));
    assert_eq!(balance.booster_ramp(), Angle::from_degrees(12.0));
    assert_eq!(
        balance.booster_current(),
        MotorCurrent::new(Current::from_amps(16.0)),
    );
    assert_eq!(balance.brake_booster_angle(), Angle::from_degrees(6.0),);
    assert_eq!(balance.brake_booster_ramp(), Angle::from_degrees(4.0),);
    assert_eq!(
        balance.brake_booster_current(),
        MotorCurrent::new(Current::from_amps(12.0)),
    );

    let changes = collect_beeper_ticks(&mut state, 1..=240);
    assert_eq!(
        changes,
        [
            (6, FloatOutBoyBeeperLevel::Low),
            (12, FloatOutBoyBeeperLevel::High),
            (18, FloatOutBoyBeeperLevel::Low),
        ],
    );
}

#[test]
fn booster_command_rejects_wrong_payload_length_without_alerting() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    state.refresh_config_runtime_state();
    let before = state.serialized_config;
    let mut now = || TimestampTicks::from_ticks(0);
    let mut reply = |_bytes: &[u8]| true;

    assert!(!state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::Booster.id(),
            0xA3,
            0x04,
            0x21,
        ],
    ));
    assert_eq!(state.serialized_config, before);
    assert_eq!(state.tick_beeper(), None);
}

#[test]
fn runtime_tune_applies_all_three_float_out_boy_blocks_and_long_acknowledgement() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    state.refresh_config_runtime_state();
    let balance_filter_before_tune = state.balance_filter;
    let mut now = || TimestampTicks::from_ticks(0);
    let mut reply = |_bytes: &[u8]| true;

    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        RUNTIME_TUNE_PACKET,
    ));

    let mut expected_balance_filter = balance_filter_before_tune;
    let filter = state.serialized_config.filter();
    expected_balance_filter.configure(filter.mahony_kp(), filter.mahony_kp_roll());
    assert_eq!(state.balance_filter, expected_balance_filter);

    let bytes = state.serialized_config.as_bytes();
    for (offset, expected) in [
        (4, [0x00, 0xB4]),
        (6, [0x00, 0x64]),
        (8, [0x01, 0xF4]),
        (10, [0x65, 0x90]),
        (14, [0x00, 0x1E]),
        (16, [0x00, 0x50]),
        (121, [0x00, 0xD2]),
        (135, [0x07, 0x6C]),
        (137, [0x01, 0x5E]),
        (34, [0x00, 0x96]),
        (36, [0x03, 0x84]),
        (139, [0x00, 0x96]),
        (141, [0x01, 0x2C]),
        (143, [0x01, 0xF4]),
        (145, [0x01, 0x2C]),
        (149, [0x07, 0xD0]),
        (156, [0x00, 0x00]),
        (158, [0x02, 0xBC]),
        (160, [0x01, 0x2C]),
        (162, [0x01, 0x90]),
        (164, [0xF2, 0x54]),
        (166, [0x03, 0x84]),
        (24, [0x01, 0x90]),
        (26, [0x01, 0xF4]),
        (168, [0x0B, 0xB8]),
        (172, [0x03, 0x20]),
        (174, [0x03, 0x84]),
        (176, [0x00, 0x64]),
        (178, [0x07, 0xD0]),
    ] {
        assert_eq!(&bytes[offset..offset + 2], &expected);
    }

    let changes = collect_beeper_ticks(&mut state, 1..=900);
    assert_eq!(
        changes,
        [
            (26, FloatOutBoyBeeperLevel::Low),
            (52, FloatOutBoyBeeperLevel::High),
            (78, FloatOutBoyBeeperLevel::Low),
        ],
    );
}

#[test]
fn extended_runtime_tune_applies_cutoff_orientation_and_speed_fields() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut packet = RUNTIME_TUNE_PACKET.to_vec();
    packet.extend_from_slice(&[0x54, 0x63]);

    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |_| true,
        &packet,
    ));

    let config = state.serialized_config;
    assert_eq!(config.filter().mahony_kp_roll(), MahonyRollGain::new(1.4));
    assert_eq!(
        config.balance().turn_tilt_start_angle(),
        Angle::from_degrees(5.0)
    );
    assert_eq!(
        config.balance().atr_filter_on_speed_limit(),
        AngularVelocity::from_degrees_per_second(6.0)
    );
    assert_eq!(
        config.balance().atr_filter_off_speed_limit(),
        AngularVelocity::from_degrees_per_second(12.0)
    );
    assert_eq!(
        config.balance().torque_tilt_filter_on_speed_limit(),
        AngularVelocity::from_degrees_per_second(6.0)
    );
    assert_eq!(
        config.balance().torque_tilt_filter_off_speed_limit(),
        AngularVelocity::from_degrees_per_second(9.0)
    );
}

#[test]
fn runtime_tune_zero_speed_fields_preserve_existing_atr_filter_limits() {
    let firmware = FirmwareTest::new();

    for optional_extended_speeds in [None, Some(0x03), Some(0x30)] {
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        assert!(state.serialized_config.editor().set(
            crate::config::FloatOutBoyBalanceConfig::ATR_FILTER_ON_SPEED_LIMIT_FIELD,
            AngularVelocity::from_degrees_per_second(8.0)
        ));
        assert!(state.serialized_config.editor().set(
            crate::config::FloatOutBoyBalanceConfig::ATR_FILTER_OFF_SPEED_LIMIT_FIELD,
            AngularVelocity::from_degrees_per_second(10.0)
        ));

        let mut packet = RUNTIME_TUNE_PACKET[..14].to_vec();
        packet[9] &= 0x0f;
        if let Some(speeds) = optional_extended_speeds {
            packet.extend_from_slice(&[0, 0, 0, 0, 0, 0, speeds]);
        }

        assert!(state.handle_packet_with_telemetry(
            &firmware.telemetry(),
            &mut || TimestampTicks::from_ticks(0),
            &mut |_| true,
            &packet,
        ));

        let atr = state.serialized_config.balance();
        assert_eq!(
            atr.atr_filter_on_speed_limit(),
            AngularVelocity::from_degrees_per_second(8.0),
            "extended speeds {optional_extended_speeds:?}",
        );
        assert_eq!(
            atr.atr_filter_off_speed_limit(),
            AngularVelocity::from_degrees_per_second(10.0),
            "extended speeds {optional_extended_speeds:?}",
        );
    }
}

#[test]
fn runtime_tune_preserves_float_out_boy_progressive_payload_lengths() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    state.refresh_config_runtime_state();
    let original = state.serialized_config;
    let mut now = || TimestampTicks::from_ticks(0);
    let mut reply = |_bytes: &[u8]| true;

    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RuntimeTune.id(),
            0x11,
        ],
    ));
    assert_eq!(state.serialized_config, original);

    let mut block_one = [0_u8; 14];
    block_one[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    block_one[1] = FloatOutBoyAppDataCommand::RuntimeTune.id();
    block_one[2] = 0x22;
    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        &block_one,
    ));
    assert_ne!(
        &state.serialized_config.as_bytes()[4..6],
        &original.as_bytes()[4..6]
    );

    let mut block_two = [0_u8; 18];
    block_two[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    block_two[1] = FloatOutBoyAppDataCommand::RuntimeTune.id();
    block_two[14] = 0x22;
    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        &block_two,
    ));
    assert_ne!(
        &state.serialized_config.as_bytes()[149..151],
        &original.as_bytes()[149..151]
    );
    assert_eq!(state.tick_beeper(), None);
}

#[test]
fn runtime_tune_updates_setpoint_smoothing_time_constants_only_when_complete() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut now = || TimestampTicks::from_ticks(0);
    let mut reply = |_bytes: &[u8]| true;

    let initial_atr = state
        .serialized_config
        .balance()
        .atr_filter_time_constant()
        .as_seconds();

    // 25-byte payload (only 6 of the 7 smoothing bytes) leaves them unchanged.
    let mut partial = Vec::from(RUNTIME_TUNE_PACKET);
    partial.extend_from_slice(&[0x32, 0x33, 5, 10, 15, 20, 25, 30]);
    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        &partial,
    ));
    assert_f32_eq!(
        state
            .serialized_config
            .balance()
            .atr_filter_time_constant()
            .as_seconds(),
        initial_atr
    );

    // 26-byte payload (header + 26 bytes = 28 bytes total) applies all 7 fields
    // and clamps zero bytes to 0.01s.
    let mut complete = Vec::from(RUNTIME_TUNE_PACKET);
    complete.extend_from_slice(&[0x32, 0x33, 0, 12, 24, 35, 45, 55, 65]);
    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        &complete,
    ));
    let balance = state.serialized_config.balance();
    assert_f32_eq!(balance.atr_filter_time_constant().as_seconds(), 0.01);
    assert_f32_eq!(
        balance.atr_filter_on_speed_time_constant().as_seconds(),
        0.12
    );
    assert_f32_eq!(
        balance.atr_filter_off_speed_time_constant().as_seconds(),
        0.24
    );
    assert_f32_eq!(
        balance.torque_tilt_filter_time_constant().as_seconds(),
        0.35
    );
    assert_f32_eq!(
        balance
            .torque_tilt_filter_on_speed_time_constant()
            .as_seconds(),
        0.45
    );
    assert_f32_eq!(
        balance
            .torque_tilt_filter_off_speed_time_constant()
            .as_seconds(),
        0.55
    );
    assert_f32_eq!(balance.turn_tilt_filter_time_constant().as_seconds(), 0.65);
}

#[test]
fn tilt_tune_applies_duty_settings_and_three_short_beeps() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    state.refresh_config_runtime_state();
    let mut now = || TimestampTicks::from_ticks(0);
    let mut reply = |_bytes: &[u8]| true;

    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        TILT_TUNE_PACKET,
    ));

    let bytes = state.serialized_config.as_bytes();
    assert_eq!(&bytes[64..71], &[0x00, 0xFA, 0x01, 0x2C, 0x03, 0x52, 1]);
    assert_eq!(&bytes[84..86], &[0x00, 0x96]);
    let changes = collect_beeper_ticks(&mut state, 1..=560);
    assert_eq!(
        changes,
        [
            (6, FloatOutBoyBeeperLevel::Low),
            (12, FloatOutBoyBeeperLevel::High),
            (18, FloatOutBoyBeeperLevel::Low),
            (24, FloatOutBoyBeeperLevel::High),
            (30, FloatOutBoyBeeperLevel::Low),
            (36, FloatOutBoyBeeperLevel::High),
            (42, FloatOutBoyBeeperLevel::Low),
        ],
    );
}

#[test]
fn tilt_tune_optional_speed_pushback_threshold_is_cutoff_compatible() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyConfigImage::SPEED_PUSHBACK_THRESHOLD_FIELD,
        vescpkg_rs::WireByte::new(12)
    ));

    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |_| true,
        TILT_TUNE_PACKET,
    ));
    assert_f32_eq!(
        state
            .serialized_config
            .speed_pushback_threshold()
            .as_kilometers_per_hour(),
        12.0
    );

    let mut extended = TILT_TUNE_PACKET.to_vec();
    extended.push(34);
    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |_| true,
        &extended,
    ));
    assert_f32_eq!(
        state
            .serialized_config
            .speed_pushback_threshold()
            .as_kilometers_per_hour(),
        34.0
    );
}

#[test]
fn tune_other_applies_startup_nose_and_input_settings_without_alerting() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut now = || TimestampTicks::from_ticks(0);
    let mut reply = |_bytes: &[u8]| true;

    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        OTHER_TUNE_PACKET,
    ));

    let bytes = state.serialized_config.as_bytes();
    assert_eq!(&bytes[59..64], &[1, 0, 1, 1, 1]);
    assert_eq!(
        &bytes[87..102],
        &[
            0x13, 0x88, 0x07, 0xD0, 0x00, 0xFA, 0x01, 0x5E, 0x0F, 0xA0, 0x01, 0x2C, 2, 0x04, 0xB0
        ]
    );
    assert_eq!(
        &bytes[108..118],
        &[0x00, 0xC8, 0x05, 0xDC, 0x09, 0xC4, 7, 1, 1, 1]
    );
    assert_eq!(&bytes[119..121], &[0x04, 0xE2]);
    assert_eq!(bytes[248], 1);
    assert_eq!(state.tick_beeper(), None);
}

#[test]
fn tune_other_decodes_cutoff_negative_variable_tilt_boundaries() {
    let firmware = FirmwareTest::new();

    for (encoded, expected_degrees) in [
        (35, 3.5),
        (100, 10.0),
        (101, -0.1),
        (110, -1.0),
        (u8::MAX, -10.0),
    ] {
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        let mut packet = OTHER_TUNE_PACKET.to_vec();
        packet[12] = encoded;

        assert!(state.handle_packet_with_telemetry(
            &firmware.telemetry(),
            &mut || TimestampTicks::from_ticks(0),
            &mut |_| true,
            &packet,
        ));
        assert_f32_eq!(
            state.serialized_config.tiltback_variable_max().as_degrees(),
            expected_degrees
        );
    }
}

#[test]
fn integer_ki_and_torque_rules_preserve_edge_values_in_semantic_reads() {
    let firmware = FirmwareTest::new();

    for (encoded, expected) in [(0, 0.0), (1, 0.005), (2, 0.01)] {
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        let mut packet = vec![
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RuntimeTune.id(),
        ];
        let mut payload = [0; 16];
        payload[1] = encoded;
        packet.extend_from_slice(&payload);
        apply_tune_packet(&mut state, &firmware, &packet);
        assert_f32_eq!(
            state
                .serialized_config
                .balance()
                .ki()
                .as_amps_per_degree_per_tick(),
            expected
        );
    }

    for encoded in 0..=15 {
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        let mut payload = [0; 16];
        payload[13] = encoded;
        let mut packet = vec![
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RuntimeTune.id(),
        ];
        packet.extend_from_slice(&payload);
        apply_tune_packet(&mut state, &firmware, &packet);
        assert_f32_eq!(
            state
                .serialized_config
                .balance()
                .torque_tilt_strength()
                .value(),
            f32::from(encoded) * 0.03
        );
    }
}

#[test]
fn integer_tilt_constant_rules_preserve_guard_edges() {
    let firmware = FirmwareTest::new();
    let mut below = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let baseline = below.serialized_config.tiltback_constant();
    apply_tune_packet(&mut below, &firmware, &other_tune_packet(79, 100));
    assert_eq!(below.serialized_config.tiltback_constant(), baseline);

    for (encoded, expected) in [(80, -10.0), (100, 0.0), (120, 10.0)] {
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        let mut packet = other_tune_packet(encoded, 0);
        apply_tune_packet(&mut state, &firmware, &packet);
        assert_f32_eq!(
            state.serialized_config.tiltback_constant().as_degrees(),
            expected
        );

        packet[8] = 121;
        let mut guarded = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        let baseline = guarded.serialized_config.tiltback_constant();
        apply_tune_packet(&mut guarded, &firmware, &packet);
        assert_eq!(guarded.serialized_config.tiltback_constant(), baseline);
    }
}

#[test]
fn tilt_tune_zero_return_speed_preserves_existing_value() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let expected = AngularVelocity::from_degrees_per_second(9.0);
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyConfigImage::TILTBACK_RETURN_SPEED_FIELD,
        expected
    ));

    apply_tune_packet(
        &mut state,
        &firmware,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneTilt.id(),
            0,
            0,
            85,
            25,
            30,
        ],
    );

    assert_eq!(state.serialized_config.tiltback_return_speed(), expected);
}

#[test]
fn integer_variable_max_rules_preserve_edge_values() {
    let firmware = FirmwareTest::new();
    for (encoded, expected) in [
        (0, 0.0),
        (100, 10.0),
        (101, -0.1),
        (200, -10.0),
        (u8::MAX, -10.0),
    ] {
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        let packet = other_tune_packet(100, encoded);
        apply_tune_packet(&mut state, &firmware, &packet);
        assert_f32_eq!(
            state.serialized_config.tiltback_variable_max().as_degrees(),
            expected
        );
    }
}

fn other_tune_packet(tilt_constant: u8, variable_max: u8) -> [u8; 14] {
    [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::TuneOther.id(),
        0,
        0,
        0,
        0,
        0,
        0,
        tilt_constant,
        0,
        0,
        0,
        variable_max,
        0,
    ]
}

fn apply_tune_packet(state: &mut FloatOutBoyPackageState, firmware: &FirmwareTest, packet: &[u8]) {
    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut || TimestampTicks::from_ticks(0),
        &mut |_| true,
        packet,
    ));
}

#[test]
fn tune_other_applies_cutoff_secondary_flags() {
    let firmware = FirmwareTest::new();

    for (flags, moving_faults_disabled, foot_beep_enabled, parking_brake_mode) in [
        (0b0000, false, false, FloatOutBoyParkingBrakeMode::ALWAYS),
        (0b0001, true, false, FloatOutBoyParkingBrakeMode::ALWAYS),
        (0b0010, false, true, FloatOutBoyParkingBrakeMode::ALWAYS),
        (0b0100, false, false, FloatOutBoyParkingBrakeMode::IDLE),
        (0b1000, false, false, FloatOutBoyParkingBrakeMode::NEVER),
        (0b1111, true, true, FloatOutBoyParkingBrakeMode::from(3)),
    ] {
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        let mut packet = OTHER_TUNE_PACKET.to_vec();
        packet.push(flags);

        assert!(state.handle_packet_with_telemetry(
            &firmware.telemetry(),
            &mut || TimestampTicks::from_ticks(0),
            &mut |_| true,
            &packet,
        ));
        assert_eq!(
            state.serialized_config.faults().moving_faults_disabled(),
            moving_faults_disabled,
            "flags {flags:#06b}",
        );
        assert_eq!(
            state.serialized_config.foot_beep_enabled(),
            foot_beep_enabled,
            "flags {flags:#06b}",
        );
        assert_eq!(
            state.serialized_config.motor_control().parking_brake_mode(),
            parking_brake_mode,
            "flags {flags:#06b}",
        );
    }
}

#[test]
fn tune_other_preserves_float_out_boy_payload_and_value_gates() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let original_nose = state.serialized_config.as_bytes()[67..84].to_vec();
    let mut now = || TimestampTicks::from_ticks(0);
    let mut reply = |_bytes: &[u8]| true;

    assert!(!state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneOther.id(),
            0,
            1,
            2,
            3,
            4,
            5,
            121,
            6,
            7,
            8,
            9,
        ],
    ));

    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneOther.id(),
            0,
            1,
            2,
            3,
            4,
            5,
            121,
            6,
            7,
            8,
            9,
            10,
        ],
    ));
    assert_eq!(&state.serialized_config.as_bytes()[67..84], original_nose);

    let original_input = state.serialized_config.as_bytes()[79..84].to_vec();
    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::TuneOther.id(),
            0,
            1,
            2,
            3,
            4,
            5,
            121,
            6,
            7,
            8,
            9,
            10,
            3,
            11,
        ],
    ));
    assert_eq!(&state.serialized_config.as_bytes()[79..84], original_input);
    assert_eq!(state.tick_beeper(), None);
}

#[test]
fn tune_tilt_clamps_duty_pushback_threshold_above_one_hundred_percent() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut now = || TimestampTicks::from_ticks(0);
    let mut reply = |_bytes: &[u8]| true;

    for duty in [101_u8, 120, u8::MAX] {
        assert!(state.handle_packet_with_telemetry(
            &firmware.telemetry(),
            &mut now,
            &mut reply,
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::TuneTilt.id(),
                1,
                15,
                duty,
                25,
                30,
            ],
        ));
        assert_eq!(
            state.serialized_config.duty_pushback_threshold(),
            Ratio::from_ratio_const(1.0),
            "duty byte {duty} should clamp to 1.0"
        );
    }

    assert!(state.handle_packet_with_telemetry(
        &firmware.telemetry(),
        &mut now,
        &mut reply,
        TILT_TUNE_PACKET,
    ));
    assert_eq!(
        state.serialized_config.duty_pushback_threshold(),
        Ratio::from_ratio_const(0.85)
    );
}

#[derive(Clone, Copy)]
struct FullResWireValues {
    kp: i16,
    kp2: i16,
    ki: i16,
    ki_limit: i16,
    mahony_kp: i16,
    mahony_kp_roll: i16,
    kp_brake: i16,
    kp2_brake: i16,
    torquetilt_strength: i16,
    torquetilt_strength_regen: i16,
    torquetilt_start_current: i16,
    torquetilt_angle_limit: i16,
    torquetilt_on_speed_limit: i16,
    torquetilt_off_speed_limit: i16,
    turntilt_strength: i16,
    turntilt_angle_limit: i16,
    turntilt_start_erpm: u16,
    turntilt_erpm_boost: u16,
    turntilt_erpm_boost_end: u16,
    turntilt_yaw_aggregate: u16,
    turntilt_start_angle: i16,
    atr_strength_up: i16,
    atr_strength_down: i16,
    atr_threshold_up: i16,
    atr_threshold_down: i16,
    atr_speed_boost: i16,
    atr_angle_limit: i16,
    atr_on_speed_limit: i16,
    atr_off_speed_limit: i16,
    atr_transition_boost: i16,
    atr_amps_accel_ratio: i16,
    atr_amps_decel_ratio: i16,
    braketilt_strength: i16,
    braketilt_lingering: i16,
}

impl FullResWireValues {
    fn sample() -> Self {
        Self {
            kp: 455,                           // 45.5 (> 4-bit max 30.0)
            kp2: 215,                          // 2.15
            ki: 12_345,                        // 0.12345
            ki_limit: 4_250,                   // 425.0
            mahony_kp: 2_500,                  // 0.25 (finer than 0.1 steps)
            mahony_kp_roll: 27_500,            // 2.75
            kp_brake: 235,                     // 2.35
            kp2_brake: 175,                    // 1.75
            torquetilt_strength: 654,          // 0.654
            torquetilt_strength_regen: 321,    // 0.321
            torquetilt_start_current: 4_567,   // 45.67
            torquetilt_angle_limit: 2_250,     // 22.5
            torquetilt_on_speed_limit: 8_750,  // 87.5 (> 4-bit max 18.0)
            torquetilt_off_speed_limit: 9_225, // 92.25 (> 4-bit max 18.0)
            turntilt_strength: -1_234,         // -12.34 (negative turntilt_strength)
            turntilt_angle_limit: 2_450,       // 24.5
            turntilt_start_erpm: 1_750,        // 1750
            turntilt_erpm_boost: 500,          // 500%
            turntilt_erpm_boost_end: 12_500,   // 12500
            turntilt_yaw_aggregate: 150,       // 150 deg
            turntilt_start_angle: 1_234,       // 12.34
            atr_strength_up: 2_750,            // 2.75
            atr_strength_down: 1_625,          // 1.625
            atr_threshold_up: 375,             // 3.75
            atr_threshold_down: 225,           // 2.25
            atr_speed_boost: -8_765,           // -0.8765
            atr_angle_limit: 2_150,            // 21.5
            atr_on_speed_limit: 7_550,         // 75.5 (> 4-bit max 30.0)
            atr_off_speed_limit: 8_025,        // 80.25 (> 4-bit max 30.0)
            atr_transition_boost: 3_456,       // 3.456
            atr_amps_accel_ratio: 2_345,       // 23.45
            atr_amps_decel_ratio: 1_678,       // 16.78
            braketilt_strength: 1_450,         // 14.5
            braketilt_lingering: 3_750,        // 3.75
        }
    }

    fn encode_tail(self) -> [u8; 68] {
        let words: [u16; 34] = [
            self.kp.cast_unsigned(),
            self.kp2.cast_unsigned(),
            self.ki.cast_unsigned(),
            self.ki_limit.cast_unsigned(),
            self.mahony_kp.cast_unsigned(),
            self.mahony_kp_roll.cast_unsigned(),
            self.kp_brake.cast_unsigned(),
            self.kp2_brake.cast_unsigned(),
            self.torquetilt_strength.cast_unsigned(),
            self.torquetilt_strength_regen.cast_unsigned(),
            self.torquetilt_start_current.cast_unsigned(),
            self.torquetilt_angle_limit.cast_unsigned(),
            self.torquetilt_on_speed_limit.cast_unsigned(),
            self.torquetilt_off_speed_limit.cast_unsigned(),
            self.turntilt_strength.cast_unsigned(),
            self.turntilt_angle_limit.cast_unsigned(),
            self.turntilt_start_erpm,
            self.turntilt_erpm_boost,
            self.turntilt_erpm_boost_end,
            self.turntilt_yaw_aggregate,
            self.turntilt_start_angle.cast_unsigned(),
            self.atr_strength_up.cast_unsigned(),
            self.atr_strength_down.cast_unsigned(),
            self.atr_threshold_up.cast_unsigned(),
            self.atr_threshold_down.cast_unsigned(),
            self.atr_speed_boost.cast_unsigned(),
            self.atr_angle_limit.cast_unsigned(),
            self.atr_on_speed_limit.cast_unsigned(),
            self.atr_off_speed_limit.cast_unsigned(),
            self.atr_transition_boost.cast_unsigned(),
            self.atr_amps_accel_ratio.cast_unsigned(),
            self.atr_amps_decel_ratio.cast_unsigned(),
            self.braketilt_strength.cast_unsigned(),
            self.braketilt_lingering.cast_unsigned(),
        ];
        let mut out = [0_u8; 68];
        for (idx, word) in words.iter().enumerate() {
            out[idx * 2..idx * 2 + 2].copy_from_slice(&word.to_be_bytes());
        }
        out
    }
}

fn build_94_byte_runtime_tune_packet(values: FullResWireValues) -> Vec<u8> {
    let mut packet = RUNTIME_TUNE_PACKET.to_vec();
    // Bytes 17..26 (payload): orientation, atr speeds, and 7 smoothing time constants.
    packet.extend_from_slice(&[0x54, 0x63, 11, 22, 33, 44, 55, 66, 77]);
    assert_eq!(packet.len(), 28); // 2-byte header + 26-byte legacy+smoothing payload
    packet.extend_from_slice(&values.encode_tail());
    assert_eq!(packet.len(), 96); // 2-byte header + 94-byte RT_TUNE payload
    packet
}

fn assert_full_res_sample_applied(state: &FloatOutBoyPackageState) {
    let balance = state.serialized_config.balance();
    let filter = state.serialized_config.filter();

    // Full-resolution overrides (including values outside 4-bit nibble range).
    assert_f32_eq!(balance.kp().effective_amps_per_degree(), 45.5);
    assert_f32_eq!(balance.kp2().as_amps_per_degree_per_second(), 2.15);
    assert_f32_eq!(balance.ki().as_amps_per_degree_per_tick(), 0.123_45);
    assert_f32_eq!(balance.ki_limit().current().as_amps(), 425.0);
    assert_f32_eq!(filter.mahony_kp().value(), 0.25);
    assert_f32_eq!(filter.mahony_kp_roll().value(), 2.75);
    assert_eq!(
        state.configured_mahony_gains_for_test(),
        (MahonyPitchGain::new(0.25), MahonyRollGain::new(2.75))
    );
    assert_f32_eq!(balance.kp_brake().value(), 2.35);
    assert_f32_eq!(balance.kp2_brake().value(), 1.75);
    assert_f32_eq!(balance.torque_tilt_strength().value(), 0.654);
    assert_f32_eq!(balance.torque_tilt_regen_strength().value(), 0.321);
    assert_f32_eq!(
        balance.torque_tilt_start_current().current().as_amps(),
        45.67
    );
    assert_f32_eq!(balance.torque_tilt_angle_limit().as_degrees(), 22.5);
    assert_f32_eq!(
        balance
            .torque_tilt_filter_on_speed_limit()
            .as_degrees_per_second(),
        87.5
    );
    assert_f32_eq!(
        balance
            .torque_tilt_filter_off_speed_limit()
            .as_degrees_per_second(),
        92.25
    );
    assert_f32_eq!(balance.turn_tilt_strength().value(), -12.34);
    assert_f32_eq!(balance.turn_tilt_angle_limit().as_degrees(), 24.5);
    assert_f32_eq!(
        balance
            .turn_tilt_start_erpm()
            .rpm()
            .as_revolutions_per_minute(),
        1_750.0
    );
    assert_eq!(balance.turn_tilt_erpm_boost(), 500);
    assert_f32_eq!(
        balance
            .turn_tilt_erpm_boost_end()
            .as_revolutions_per_minute(),
        12_500.0
    );
    assert_f32_eq!(balance.turn_tilt_yaw_aggregate().as_degrees(), 150.0);
    assert_f32_eq!(balance.turn_tilt_start_angle().as_degrees(), 12.34);
    assert_f32_eq!(balance.atr_strength_up().value(), 2.75);
    assert_f32_eq!(balance.atr_strength_down().value(), 1.625);
    assert_f32_eq!(balance.atr_threshold_up().as_degrees(), 3.75);
    assert_f32_eq!(balance.atr_threshold_down().as_degrees(), 2.25);
    assert_f32_eq!(
        balance.atr_speed_boost().boost_for_erpm(
            Rpm::from_revolutions_per_minute(10_000.0),
            Rpm::from_revolutions_per_minute(3_000.0),
        ),
        -0.876_5
    );
    assert_f32_eq!(balance.atr_angle_limit().as_degrees(), 21.5);
    assert_f32_eq!(
        balance.atr_filter_on_speed_limit().as_degrees_per_second(),
        75.5
    );
    assert_f32_eq!(
        balance.atr_filter_off_speed_limit().as_degrees_per_second(),
        80.25
    );
    assert_f32_eq!(
        balance
            .atr_transition_boost()
            .multiplier_for_excess(Angle::from_degrees(1.0))
            .factor(),
        3.456
    );
    assert_f32_eq!(balance.atr_amps_accel_ratio().encode_scaled(), 23.45);
    assert_f32_eq!(balance.atr_amps_decel_ratio().encode_scaled(), 16.78);
    assert_f32_eq!(balance.brake_tilt_strength().value(), 14.5);
    assert_f32_eq!(balance.brake_tilt_lingering().encode_scaled(), 3.75);
}

#[test]
fn runtime_tune_94_bytes_overrides_coarse_values_and_preserves_smoothing_and_booster() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let packet = build_94_byte_runtime_tune_packet(FullResWireValues::sample());

    apply_tune_packet(&mut state, &firmware, &packet);
    assert_full_res_sample_applied(&state);

    let balance = state.serialized_config.balance();
    // Coarse smoothing time constants (bytes 19..26) and booster fields (bytes 2..3) are preserved.
    assert_f32_eq!(balance.atr_filter_time_constant().as_seconds(), 0.11);
    assert_f32_eq!(
        balance.atr_filter_on_speed_time_constant().as_seconds(),
        0.22
    );
    assert_f32_eq!(
        balance.atr_filter_off_speed_time_constant().as_seconds(),
        0.33
    );
    assert_f32_eq!(
        balance.torque_tilt_filter_time_constant().as_seconds(),
        0.44
    );
    assert_f32_eq!(
        balance
            .torque_tilt_filter_on_speed_time_constant()
            .as_seconds(),
        0.55
    );
    assert_f32_eq!(
        balance
            .torque_tilt_filter_off_speed_time_constant()
            .as_seconds(),
        0.66
    );
    assert_f32_eq!(balance.turn_tilt_filter_time_constant().as_seconds(), 0.77);
    assert_f32_eq!(balance.booster_angle().as_degrees(), 8.0);
    assert_f32_eq!(balance.booster_ramp().as_degrees(), 12.0);
    assert_f32_eq!(balance.booster_current().current().as_amps(), 16.0);
}

fn below_min_wire_values() -> FullResWireValues {
    FullResWireValues {
        kp: -50,
        kp2: -10,
        ki: -1,
        ki_limit: -5,
        mahony_kp: 1_999,
        mahony_kp_roll: -1,
        kp_brake: 19,
        kp2_brake: -1,
        torquetilt_strength: -1,
        torquetilt_strength_regen: -1,
        torquetilt_start_current: -1,
        torquetilt_angle_limit: -1,
        torquetilt_on_speed_limit: -1,
        torquetilt_off_speed_limit: -1,
        turntilt_strength: -3_001,
        turntilt_angle_limit: -1,
        turntilt_start_erpm: 99,
        turntilt_erpm_boost: 0,
        turntilt_erpm_boost_end: 99,
        turntilt_yaw_aggregate: 49,
        turntilt_start_angle: -1,
        atr_strength_up: -1,
        atr_strength_down: -1,
        atr_threshold_up: -1,
        atr_threshold_down: -1,
        atr_speed_boost: -10_001,
        atr_angle_limit: -1,
        atr_on_speed_limit: -1,
        atr_off_speed_limit: -1,
        atr_transition_boost: 999,
        atr_amps_accel_ratio: 499,
        atr_amps_decel_ratio: 399,
        braketilt_strength: -1,
        braketilt_lingering: 999,
    }
}

fn above_max_wire_values() -> FullResWireValues {
    FullResWireValues {
        kp: 601,
        kp2: 301,
        ki: 30_001,
        ki_limit: 5_001,
        mahony_kp: 30_001,
        mahony_kp_roll: 30_001,
        kp_brake: 301,
        kp2_brake: 301,
        torquetilt_strength: 1_001,
        torquetilt_strength_regen: 1_001,
        torquetilt_start_current: 10_001,
        torquetilt_angle_limit: 3_001,
        torquetilt_on_speed_limit: 10_001,
        torquetilt_off_speed_limit: 10_001,
        turntilt_strength: 3_001,
        turntilt_angle_limit: 3_001,
        turntilt_start_erpm: 10_001,
        turntilt_erpm_boost: 10_001,
        turntilt_erpm_boost_end: 50_001,
        turntilt_yaw_aggregate: 181,
        turntilt_start_angle: 4_501,
        atr_strength_up: 3_501,
        atr_strength_down: 3_501,
        atr_threshold_up: 501,
        atr_threshold_down: 501,
        atr_speed_boost: 10_001,
        atr_angle_limit: 3_001,
        atr_on_speed_limit: 10_001,
        atr_off_speed_limit: 10_001,
        atr_transition_boost: 4_001,
        atr_amps_accel_ratio: 3_001,
        atr_amps_decel_ratio: 3_001,
        braketilt_strength: 2_001,
        braketilt_lingering: 5_001,
    }
}

#[test]
fn runtime_tune_94_bytes_clamps_out_of_range_values_and_accepts_trailing_bytes() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut packet = build_94_byte_runtime_tune_packet(below_min_wire_values());
    // Append trailing bytes (> 94-byte payload) to ensure extensibility is preserved.
    packet.extend_from_slice(&[0xAA, 0xBB]);
    apply_tune_packet(&mut state, &firmware, &packet);

    let min_b = state.serialized_config.balance();
    let min_f = state.serialized_config.filter();
    assert_f32_eq!(min_b.kp().effective_amps_per_degree(), 0.0);
    assert_f32_eq!(min_f.mahony_kp().value(), 0.2);
    assert_f32_eq!(min_b.kp_brake().value(), 0.2);
    assert_f32_eq!(min_b.turn_tilt_strength().value(), -30.0);
    assert_f32_eq!(
        min_b
            .turn_tilt_start_erpm()
            .rpm()
            .as_revolutions_per_minute(),
        100.0
    );
    assert_eq!(min_b.turn_tilt_erpm_boost(), 0);
    assert_f32_eq!(
        min_b.turn_tilt_erpm_boost_end().as_revolutions_per_minute(),
        100.0
    );
    assert_f32_eq!(min_b.turn_tilt_yaw_aggregate().as_degrees(), 50.0);
    assert_f32_eq!(min_b.brake_tilt_lingering().encode_scaled(), 1.0);

    apply_tune_packet(
        &mut state,
        &firmware,
        &build_94_byte_runtime_tune_packet(above_max_wire_values()),
    );
    let max_b = state.serialized_config.balance();
    let max_f = state.serialized_config.filter();
    assert_f32_eq!(max_b.kp().effective_amps_per_degree(), 60.0);
    assert_f32_eq!(max_b.kp2().as_amps_per_degree_per_second(), 3.0);
    assert_f32_eq!(max_b.ki().as_amps_per_degree_per_tick(), 0.3);
    assert_f32_eq!(max_b.ki_limit().current().as_amps(), 500.0);
    assert_f32_eq!(max_f.mahony_kp().value(), 3.0);
    assert_f32_eq!(max_f.mahony_kp_roll().value(), 3.0);
    assert_f32_eq!(
        max_b
            .torque_tilt_filter_on_speed_limit()
            .as_degrees_per_second(),
        100.0
    );
    assert_f32_eq!(max_b.turn_tilt_strength().value(), 30.0);
    assert_eq!(max_b.turn_tilt_erpm_boost(), 10_000);
    assert_f32_eq!(
        max_b.turn_tilt_erpm_boost_end().as_revolutions_per_minute(),
        50_000.0
    );
    assert_f32_eq!(max_b.turn_tilt_yaw_aggregate().as_degrees(), 180.0);
    assert_f32_eq!(
        max_b.atr_filter_on_speed_limit().as_degrees_per_second(),
        100.0
    );
    assert_f32_eq!(max_b.brake_tilt_strength().value(), 20.0);
    assert_f32_eq!(max_b.brake_tilt_lingering().encode_scaled(), 5.0);
}

#[test]
fn runtime_tune_short_payloads_below_94_bytes_fall_back_to_coarse_blocks() {
    let firmware = FirmwareTest::new();
    let full_packet = build_94_byte_runtime_tune_packet(FullResWireValues::sample());

    // 93-byte payload (header + 93 bytes = 95 bytes total) must apply legacy + smoothing
    // blocks without applying a partial 94-byte full-resolution override.
    let mut state_93 = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    apply_tune_packet(&mut state_93, &firmware, &full_packet[..95]);

    let mut state_26 = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    apply_tune_packet(&mut state_26, &firmware, &full_packet[..28]);

    assert_eq!(state_93.serialized_config, state_26.serialized_config);

    // 16-byte payload (header + 16 bytes = 18 bytes total) applies primary + torque
    // nibbles while preserving default smoothing time constants and brake gain.
    let mut state_16 = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    apply_tune_packet(&mut state_16, &firmware, &full_packet[..18]);
    assert_f32_eq!(
        state_16
            .serialized_config
            .balance()
            .kp()
            .effective_amps_per_degree(),
        18.0
    );
    assert_f32_eq!(
        state_16
            .serialized_config
            .balance()
            .torque_tilt_filter_on_speed_limit()
            .as_degrees_per_second(),
        1.5
    );
    assert_eq!(
        state_16
            .serialized_config
            .balance()
            .atr_filter_time_constant(),
        FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default())
            .serialized_config
            .balance()
            .atr_filter_time_constant()
    );
    assert_f32_eq!(
        state_93
            .serialized_config
            .balance()
            .kp()
            .effective_amps_per_degree(),
        18.0
    );
    assert_f32_eq!(
        state_93
            .serialized_config
            .balance()
            .torque_tilt_filter_on_speed_limit()
            .as_degrees_per_second(),
        6.0
    );
    assert_eq!(
        state_93.serialized_config.balance().turn_tilt_erpm_boost(),
        200
    );
}

fn step_turn_tilt(state: &mut FloatOutBoyPackageState) -> Angle {
    let dt = VescSeconds::from_seconds(0.002);
    let rate = SampleRate::from_hertz(500.0);
    let mut setpoints = state.ride_modifiers.advance_elapsed(
        &state.serialized_config,
        RideModifierInput {
            base_setpoint: Angle::ZERO,
            remote_setpoint: Angle::ZERO,
            balance_pitch: Angle::ZERO,
            motor_erpm: Rpm::from_revolutions_per_minute(10_000.0),
            filtered_torque: MotorTorque::ZERO,
            motor_current: MotorCurrent::ZERO,
            acceleration: RpmPerSecond::from_rpm_per_second(0.0),
            wheelslip: FloatOutBoyWheelSlipState::None,
        },
        dt,
    );
    for tick in 1_u16..=60 {
        state
            .ride_modifiers
            .aggregate_yaw(Angle::from_degrees(f32::from(tick) * 0.14), dt, rate);
        setpoints = state.ride_modifiers.advance_elapsed(
            &state.serialized_config,
            RideModifierInput {
                base_setpoint: Angle::ZERO,
                remote_setpoint: Angle::ZERO,
                balance_pitch: Angle::ZERO,
                motor_erpm: Rpm::from_revolutions_per_minute(10_000.0),
                filtered_torque: MotorTorque::ZERO,
                motor_current: MotorCurrent::ZERO,
                acceleration: RpmPerSecond::from_rpm_per_second(0.0),
                wheelslip: FloatOutBoyWheelSlipState::None,
            },
            dt,
        );
    }
    setpoints.turn_tilt()
}

#[test]
fn runtime_tune_94_bytes_updates_new_turntilt_and_speed_cap_behavior() {
    let firmware = FirmwareTest::new();
    let mut base_state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut base_values = FullResWireValues::sample();
    base_values.turntilt_strength = 1_000; // +10.0
    base_values.turntilt_angle_limit = 2_500; // 25.0 deg
    base_values.turntilt_start_erpm = 1_000;
    base_values.turntilt_erpm_boost = 0; // no ERPM boost
    base_values.turntilt_erpm_boost_end = 10_000;
    base_values.turntilt_yaw_aggregate = 180;
    base_values.turntilt_start_angle = 200; // 2.0 deg
    base_values.torquetilt_on_speed_limit = 8_000; // 80 deg/s (> 18 deg/s 4-bit cap)
    base_values.atr_on_speed_limit = 9_000; // 90 deg/s (> 30 deg/s 4-bit cap)
    apply_tune_packet(
        &mut base_state,
        &firmware,
        &build_94_byte_runtime_tune_packet(base_values),
    );
    let unboosted_turn = step_turn_tilt(&mut base_state);

    let mut boosted_state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut boosted_values = base_values;
    boosted_values.turntilt_erpm_boost = 400; // +400%
    boosted_values.turntilt_yaw_aggregate = 60; // stronger yaw aggregate factor
    apply_tune_packet(
        &mut boosted_state,
        &firmware,
        &build_94_byte_runtime_tune_packet(boosted_values),
    );
    let boosted_turn = step_turn_tilt(&mut boosted_state);

    assert!(unboosted_turn.as_degrees() > 0.0);
    assert!(
        boosted_turn.as_degrees() > unboosted_turn.as_degrees(),
        "expected boosted turn tilt ({boosted_turn:?}) > unboosted ({unboosted_turn:?})"
    );
    assert!(
        boosted_state
            .serialized_config
            .balance()
            .torque_tilt_filter_on_speed_limit()
            .as_degrees_per_second()
            > 18.0
    );
    assert!(
        boosted_state
            .serialized_config
            .balance()
            .atr_filter_on_speed_limit()
            .as_degrees_per_second()
            > 30.0
    );
}

#[test]
fn runtime_tune_94_bytes_updates_trail_feel_pid_and_mahony_gains() {
    let firmware = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.5)),
            TotalMotorCurrent::new(Current::from_amps(12.0)),
            InputCurrent::new(Current::from_amps(6.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(12.0)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    firmware.set_imu_ready(true);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let sample = stationary_imu_sample(Angle::from_degrees(2.0));

    let mut state =
        FloatOutBoyPackageState::from_persisted_config(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());

    let trail_cfg = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        shadow_eval: true,
        gains_enable: true,
        ..TrailConfigV1::DEFAULT
    };
    let _ = state.prepare_trail_config_update(&trail_cfg.encode(), TimestampTicks::from_ticks(10));
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        adc,
        adc,
        TimestampTicks::from_ticks(20),
    );
    assert_eq!(state.trail_active_config.mode, TrailMode::TrailFeel);

    // Baseline Trail Feel step with default kp=20.0 and mahony=(2.0, 1.4).
    state.handle_imu_control_sample_with_inputs(
        sample,
        Angle::from_degrees(2.0),
        Angle::ZERO,
        &firmware.motor(),
        TimestampTicks::from_ticks(22),
    );
    let baseline_cmd = firmware.commanded_current().current().as_amps();
    assert_eq!(
        state.configured_mahony_gains_for_test(),
        (MahonyPitchGain::new(2.0), MahonyRollGain::new(1.4))
    );

    // Apply 94-byte RuntimeTune with kp=50.0 (> 4-bit max) and full-res Mahony gains.
    let mut values = FullResWireValues::sample();
    values.kp = 500; // 50.0 A/deg
    values.kp2 = 125; // 1.25
    values.ki = 1_500; // 0.015
    values.mahony_kp = 2_500; // 0.25
    values.mahony_kp_roll = 27_500; // 2.75
    apply_tune_packet(
        &mut state,
        &firmware,
        &build_94_byte_runtime_tune_packet(values),
    );

    assert_eq!(
        state.configured_mahony_gains_for_test(),
        (MahonyPitchGain::new(0.25), MahonyRollGain::new(2.75))
    );
    assert_f32_eq!(
        state
            .runtime_balance_loop_config()
            .kp
            .effective_amps_per_degree(),
        50.0
    );
    assert_f32_eq!(
        state
            .runtime_balance_loop_config()
            .kp2
            .as_amps_per_degree_per_second(),
        1.25
    );

    // Next Trail Feel IMU step uses updated full-res PID & Mahony gains.
    state.handle_imu_control_sample_with_inputs(
        sample,
        Angle::from_degrees(2.0),
        Angle::ZERO,
        &firmware.motor(),
        TimestampTicks::from_ticks(24),
    );
    let tuned_cmd = firmware.commanded_current().current().as_amps();
    assert!(
        tuned_cmd.abs() > baseline_cmd.abs(),
        "expected stronger Trail Feel restoring current after kp 20 -> 50 (baseline {baseline_cmd}, tuned {tuned_cmd})"
    );
}
