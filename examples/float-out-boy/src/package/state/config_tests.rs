use super::{
    FloatOutBoyPackageState,
    config_storage::{
        FLOAT_OUT_BOY_EEPROM_LEN, FirmwareImuMigration, FloatOutBoyConfigLoadOutcome,
        float_out_boy_config_from_eeprom, float_out_boy_eeprom_image,
    },
};
use crate::beeper::FloatOutBoyBeeperLevel;
use crate::config::FloatOutBoyConfigImage;
use crate::package::test_support::FloatOutBoyAppDataTestExt;
use crate::package::test_support::{
    FloatOutBoyConfigTestBytes, collect_beeper_ticks, default_float_out_boy_config_bytes,
    editable_config_from_bytes, editable_config_from_state,
    sample_all_data_payloads_with_ride_state,
};
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAllDataPayloads, FloatOutBoyAppDataCommand,
    FloatOutBoyMode, FloatOutBoyRunState,
};
use std::{vec, vec::Vec};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    Angle, Current, FirmwareFloatSetting, ImuMahonyIntegralGain, ImuMahonyProportionalGain,
    MahonyPitchGain, MahonyRollGain, MotorCurrent, Ratio, SYSTEM_TICK_RATE_HZ, SystemInstant,
};

fn persist_deferred_config_for_test(
    state: &mut FloatOutBoyPackageState,
    firmware: &FirmwareTest,
    now: SystemInstant,
) -> bool {
    let Some((stored, token)) =
        state
            .begin_deferred_config_persistence(now)
            .map(|(config, token)| {
                let stored = firmware
                    .with_effects(|effects| super::store_persisted_config(effects, &config));
                (stored, token)
            })
    else {
        return false;
    };
    let migration = firmware.with_effects(super::migrate_legacy_firmware_imu_settings);
    state.finish_config_persistence(token, stored, now);
    state.record_firmware_imu_migration(migration);
    true
}

#[test]
fn deferred_config_waits_until_stopped_and_persists_the_latest_appui_snapshot() {
    let firmware = FirmwareTest::new();
    let started = SystemInstant::from_ticks(0);
    let one_second = SYSTEM_TICK_RATE_HZ;
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let mut first = FloatOutBoyConfigImage::defaults();
    assert!(first.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(6.0)
    ));
    let mut second = first;
    assert!(second.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(7.0)
    ));
    let mut volatile = second;
    assert!(volatile.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(8.0)
    ));

    for config in [first, second] {
        state.commit_custom_config(&config, started);
        assert!(state.begin_active_config_persistence(started).is_none());
        state.alert_after_configure();
    }
    state.replace_active_config(&volatile);
    state.all_data_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    state.disengage_ticks = started;

    assert!(!persist_deferred_config_for_test(
        &mut state,
        &firmware,
        SystemInstant::from_ticks(one_second)
    ));
    assert!(persist_deferred_config_for_test(
        &mut state,
        &firmware,
        SystemInstant::from_ticks(one_second + 1)
    ));

    let persisted = firmware
        .with_effects(|effects| effects.eeprom().read_image::<FLOAT_OUT_BOY_EEPROM_LEN>())
        .expect("the safely stopped flush must persist the pending image");
    assert_eq!(&persisted[..second.as_bytes().len()], second.as_bytes());
    assert_eq!(state.active_config_image(), volatile);
    assert!(
        state
            .begin_deferred_config_persistence(SystemInstant::from_ticks(one_second + 2))
            .is_none()
    );
}

#[test]
fn running_config_save_defers_without_eeprom_writes() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let mut config = FloatOutBoyConfigImage::defaults();
    assert!(config.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(7.0)
    ));
    state.replace_active_config(&config);

    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::ConfigSave,
        &[],
    ));

    assert_eq!(firmware.eeprom_write_count(), 0);
    assert!(
        state
            .begin_deferred_config_persistence(SystemInstant::from_ticks(u32::MAX))
            .is_none()
    );
}

#[test]
fn eeprom_read_and_write_phases_are_mutually_exclusive() {
    let now = SystemInstant::from_ticks(0);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Disabled,
        FloatOutBoyMode::Normal,
    ));

    let read_token = state.begin_config_eeprom_read().expect("read can begin");
    assert!(state.begin_active_config_persistence(now).is_none());
    state.finish_config_eeprom_read(read_token);

    let (_, write_token) = state
        .begin_active_config_persistence(now)
        .expect("a stopped state can begin a write");
    assert!(state.begin_config_eeprom_read().is_none());
    state.finish_config_persistence(write_token, true, now);

    let read_token = state
        .begin_config_eeprom_read()
        .expect("read can begin after write");
    state.finish_config_eeprom_read(read_token);
}

#[test]
fn flywheel_and_handtest_restore_claim_eeprom_read_lock() {
    let mut flywheel_state =
        FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Flywheel,
        ));
    let Some(super::PreparedConfigRestore::Read(token)) =
        flywheel_state.prepare_flywheel_command(&[0x80, 0, 0, 0, 0, 0])
    else {
        panic!("flywheel stop should reserve a config read");
    };
    assert!(flywheel_state.config_eeprom_operation_in_progress());
    flywheel_state.finish_config_eeprom_read(token);

    let mut handtest_state =
        FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::HandTest,
        ));
    let Some(super::PreparedConfigRestore::Read(token)) =
        handtest_state.prepare_handtest_command(&[0])
    else {
        panic!("handtest disable should reserve a config read");
    };
    assert!(handtest_state.config_eeprom_operation_in_progress());
    handtest_state.finish_config_eeprom_read(token);

    let telemetry = FirmwareTest::new();
    let imu = telemetry.imu();
    let mut dispatch_state =
        FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::HandTest,
        ));
    let mut now = || SystemInstant::from_ticks(0);
    let mut discard = |_bytes: &[u8]| true;
    assert!(dispatch_state.dispatch_app_data_packet_with_runtime(
        &telemetry.telemetry(),
        &imu,
        &mut now,
        &mut discard,
        &[FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, 13, 0],
    ));
    assert!(!dispatch_state.config_eeprom_operation_in_progress());
}

#[test]
fn config_restore_is_skipped_while_an_eeprom_write_is_in_progress() {
    let now = SystemInstant::from_ticks(0);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Disabled,
        FloatOutBoyMode::Normal,
    ));
    let (_, write_token) = state
        .begin_active_config_persistence(now)
        .expect("a stopped state can begin a write");
    let active = state.active_config_image();

    assert!(handle_config_command(
        &FirmwareTest::new(),
        &mut state,
        FloatOutBoyAppDataCommand::ConfigRestore,
        &[],
    ));
    assert_eq!(state.active_config_image(), active);

    state.finish_config_persistence(write_token, true, now);
}

#[test]
fn failed_deferred_config_waits_for_another_ride_before_retrying() {
    let firmware = FirmwareTest::new();
    let one_second = SYSTEM_TICK_RATE_HZ;
    let started = SystemInstant::from_ticks(0);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let mut pending = FloatOutBoyConfigImage::defaults();
    assert!(pending.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(7.0)
    ));
    state.commit_custom_config(&pending, started);
    assert!(state.begin_active_config_persistence(started).is_none());
    state.all_data_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    state.disengage_ticks = started;
    firmware.fail_eeprom_write_after(0);

    assert!(persist_deferred_config_for_test(
        &mut state,
        &firmware,
        SystemInstant::from_ticks(one_second + 1)
    ));
    let writes_after_failure = firmware.eeprom_write_count();
    assert!(!persist_deferred_config_for_test(
        &mut state,
        &firmware,
        SystemInstant::from_ticks(one_second * 10)
    ));
    assert_eq!(firmware.eeprom_write_count(), writes_after_failure);

    let rode_at = SystemInstant::from_ticks(one_second * 11);
    state.all_data_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    state.refresh_running_epochs(rode_at);
    state.all_data_payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    );
    assert!(persist_deferred_config_for_test(
        &mut state,
        &firmware,
        SystemInstant::from_ticks(one_second * 12 + 1)
    ));

    let persisted = firmware
        .with_effects(|effects| effects.eeprom().read_image::<FLOAT_OUT_BOY_EEPROM_LEN>())
        .expect("the next safe stop must retry the failed deferred snapshot");
    assert_eq!(&persisted[..pending.as_bytes().len()], pending.as_bytes());
}

#[test]
fn restart_before_the_safe_flush_restores_the_previous_persisted_config() {
    let firmware = FirmwareTest::new();
    let previous = FloatOutBoyConfigImage::defaults();
    assert!(firmware.with_effects(|effects| super::store_persisted_config(effects, &previous)));
    let started = SystemInstant::from_ticks(0);
    let mut running = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let mut pending = previous;
    assert!(pending.editor().set(
        crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
        Angle::from_degrees(7.0)
    ));
    running.commit_custom_config(&pending, started);
    assert!(running.begin_active_config_persistence(started).is_none());

    let loaded = firmware.with_effects(super::load_persisted_config);
    let mut restarted = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    restarted.begin_restore_persisted_config(&loaded, started);

    assert_eq!(restarted.active_config_image(), previous);
    assert_ne!(restarted.active_config_image(), pending);
}

#[test]
fn cutoff_axis_fault_angles_use_one_byte_integer_degrees() {
    let mut config = FloatOutBoyConfigImage::defaults();
    let original = *config.as_bytes();

    assert_eq!(config.faults().pitch_angle(), Angle::from_degrees(60.0));
    assert_eq!(config.faults().roll_angle(), Angle::from_degrees(60.0));
    assert_eq!(&config.as_bytes()[42..44], &[60, 60]);

    assert!(config.editor().set_fault_angle(
        crate::config::FloatOutBoyFaultConfig::PITCH_FIELD,
        Angle::from_degrees(45.0)
    ));
    assert!(config.editor().set_fault_angle(
        crate::config::FloatOutBoyFaultConfig::ROLL_FIELD,
        Angle::from_degrees(90.0)
    ));

    assert_eq!(config.faults().pitch_angle(), Angle::from_degrees(45.0));
    assert_eq!(config.faults().roll_angle(), Angle::from_degrees(90.0));
    assert_eq!(&config.as_bytes()[42..44], &[45, 90]);
    assert_eq!(&config.as_bytes()[..42], &original[..42]);
    assert_eq!(&config.as_bytes()[44..], &original[44..]);
}

fn handle_config_command(
    firmware: &FirmwareTest,
    state: &mut FloatOutBoyPackageState,
    command: FloatOutBoyAppDataCommand,
    payload: &[u8],
) -> bool {
    let mut packet = vec![FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, command.id()];
    packet.extend_from_slice(payload);
    state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || SystemInstant::from_ticks(0),
        &mut |_bytes| true,
        &packet,
    )
}

fn config_with_mahony_and_hardware_mode(
    state: &FloatOutBoyPackageState,
    mahony_kp: MahonyPitchGain,
    hardware_mode: u8,
) -> FloatOutBoyConfigImage {
    let mut bytes = *state.serialized_config();
    bytes[232] = hardware_mode;
    let mut config = FloatOutBoyConfigImage::from_serialized(&bytes).expect("valid test config");
    assert!(config.editor().set(
        crate::config::FloatOutBoyFilterConfig::MAHONY_KP_FIELD,
        mahony_kp
    ));
    config
}

fn drain_one_short_beep(
    state: &mut FloatOutBoyPackageState,
) -> Vec<(usize, FloatOutBoyBeeperLevel)> {
    collect_beeper_ticks(state, 1..=240)
}

fn set_firmware_imu_settings(
    firmware: &FirmwareTest,
    proportional_gain: f32,
    integral_gain: f32,
    acceleration_confidence_decay: f32,
) {
    firmware.with_effects(|effects| {
        let settings = effects.settings();
        settings
            .set_imu_mahony_proportional_gain(
                ImuMahonyProportionalGain::try_new(proportional_gain).unwrap(),
            )
            .unwrap();
        settings
            .set_imu_mahony_integral_gain(ImuMahonyIntegralGain::try_new(integral_gain).unwrap())
            .unwrap();
        settings
            .set_imu_acceleration_confidence_decay(
                Ratio::from_ratio(acceleration_confidence_decay).unwrap(),
            )
            .unwrap();
    });
}

fn assert_firmware_imu_settings(
    firmware: &FirmwareTest,
    proportional_gain: f32,
    integral_gain: f32,
    acceleration_confidence_decay: f32,
) {
    let settings = firmware.settings();
    assert_f32_eq!(
        settings.imu_mahony_proportional_gain().unwrap().value(),
        proportional_gain
    );
    assert_f32_eq!(
        settings.imu_mahony_integral_gain().unwrap().value(),
        integral_gain
    );
    assert_f32_eq!(
        settings.imu_acceleration_confidence_decay().as_ratio(),
        acceleration_confidence_decay
    );
}

fn assert_live_only_firmware_imu_migration(firmware: &FirmwareTest, float_writes: usize) {
    assert_eq!(firmware.float_setting_write_count(), float_writes);
    assert_eq!(firmware.settings_store_count(), 0);
}

#[test]
fn package_default_is_the_complete_source_startup_state() {
    let source = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    assert_eq!(FloatOutBoyPackageState::default(), source);
}

#[test]
fn refloat_1_2_1_config_signature_resets_to_cutoff_defaults() {
    let firmware = FirmwareTest::new();
    let mut legacy = [0; FLOAT_OUT_BOY_EEPROM_LEN];
    legacy[..4].copy_from_slice(&[0x90, 0xb7, 0xa9, 0xba]);
    firmware
        .with_effects(|effects| effects.eeprom().write_bytes(&legacy))
        .unwrap();

    let state =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());

    assert_eq!(
        state.config_load_outcome_for_test(),
        FloatOutBoyConfigLoadOutcome::DefaultAfterInvalidImage
    );
    assert_eq!(state.serialized_config, FloatOutBoyConfigImage::defaults());
    assert_eq!(FloatOutBoyPackageState::configured_loop_time_us(), 2_000);
    assert_eq!(
        &state.serialized_config.as_bytes()[..4],
        &[0x19, 0x1a, 0x6c, 0x1b]
    );
}

#[test]
fn main_thread_config_load_defers_configure_side_effects_like_refloat() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    assert!(!state.startup_configured());
    state.load_persisted_config_on_main_thread(SystemInstant::from_ticks(0));

    assert_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    assert!(!state.startup_configured());

    state.configure_loaded_config_on_main_thread();

    assert!(state.startup_configured());
}

#[test]
fn main_thread_configure_alerts_the_persisted_disabled_state_like_refloat() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut persisted = state.serialized_config;
    assert!(persisted.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    assert!(persisted.editor().set(
        crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
        true
    ));
    assert!(state.store_serialized_config(persisted.as_bytes()));
    for _ in 0..560 {
        let _ = state.tick_beeper();
    }

    let mut restarted =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());

    let changes = collect_beeper_ticks(&mut restarted, 1..=560);
    assert_eq!(changes.len(), 7);
    assert_eq!(changes.last(), Some(&(42, FloatOutBoyBeeperLevel::Low)),);
}

#[test]
fn main_thread_configure_leaves_normal_startup_beeper_free_for_ready_alert() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut persisted = state.serialized_config;
    assert!(persisted.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    assert!(persisted.editor().set(
        crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
        false
    ));
    assert!(state.store_serialized_config(persisted.as_bytes()));
    for _ in 0..240 {
        let _ = state.tick_beeper();
    }

    let mut restarted =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());

    // Refloat 1.2.1 queues a configure beep in STARTUP, preventing the later
    // READY battery-status alert. Upstream fixed this in 37cf343.
    let changes = collect_beeper_ticks(&mut restarted, 1..=240);
    assert!(changes.is_empty());
}

#[test]
fn accepted_config_replacement_uses_cutoff_firmware_mahony_defaults() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

    assert_firmware_imu_settings(&firmware, 0.2, 0.0, 0.1);
    assert_eq!(
        state.firmware_imu_migration_for_test(),
        FirmwareImuMigration::Applied
    );
}

#[test]
fn accepted_config_replacement_keeps_current_firmware_imu_settings() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    for proportional_gain in [0.5, 1.0] {
        set_firmware_imu_settings(&firmware, proportional_gain, 0.25, 0.8);

        assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

        assert_firmware_imu_settings(&firmware, proportional_gain, 0.25, 0.8);
        assert_eq!(
            state.firmware_imu_migration_for_test(),
            FirmwareImuMigration::NotRequired
        );
    }
}

#[test]
fn repeated_configure_is_idempotent_after_legacy_firmware_imu_migration() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    firmware.clear_settings_write_observations();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));
    assert_live_only_firmware_imu_migration(&firmware, 3);

    firmware.clear_settings_write_observations();
    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

    assert_firmware_imu_settings(&firmware, 0.2, 0.0, 0.1);
    assert_live_only_firmware_imu_migration(&firmware, 0);
    assert_eq!(
        state.firmware_imu_migration_for_test(),
        FirmwareImuMigration::NotRequired
    );
}

#[test]
fn package_reload_keeps_migrated_firmware_imu_settings_live_only() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    {
        let mut first = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        assert!(first.store_serialized_config(&default_float_out_boy_config_bytes()));
    }

    firmware.clear_settings_write_observations();
    let mut reloaded =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());
    reloaded.configure_loaded_config_on_main_thread();

    assert_firmware_imu_settings(&firmware, 0.2, 0.0, 0.1);
    assert_live_only_firmware_imu_migration(&firmware, 0);
    assert_eq!(
        reloaded.firmware_imu_migration_for_test(),
        FirmwareImuMigration::NotRequired
    );
}

#[test]
fn firmware_imu_migration_does_not_change_package_mahony_gains() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    firmware.clear_settings_write_observations();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

    assert_eq!(
        state.serialized_config.filter().mahony_kp(),
        MahonyPitchGain::new(2.0)
    );
    assert_eq!(
        state.serialized_config.filter().mahony_kp_roll(),
        MahonyRollGain::new(1.4)
    );
    assert_firmware_imu_settings(&firmware, 0.2, 0.0, 0.1);
    assert_live_only_firmware_imu_migration(&firmware, 3);
}

#[test]
fn rejected_legacy_firmware_imu_writes_leave_live_settings_unchanged() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    firmware.fail_settings_writes();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

    assert_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    assert_eq!(
        state.firmware_imu_migration_for_test(),
        FirmwareImuMigration::UnexpectedRejection {
            proportional_gain: true,
            integral_gain: true,
            acceleration_confidence_decay: true,
        }
    );
}

#[test]
fn each_rejected_legacy_firmware_imu_write_has_an_explicit_partial_outcome() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    for (write_results, expected_settings, expected_migration) in [
        (
            [false, true, true],
            [2.0, 0.0, 0.1],
            FirmwareImuMigration::UnexpectedRejection {
                proportional_gain: true,
                integral_gain: false,
                acceleration_confidence_decay: false,
            },
        ),
        (
            [true, false, true],
            [0.2, 0.25, 0.1],
            FirmwareImuMigration::UnexpectedRejection {
                proportional_gain: false,
                integral_gain: true,
                acceleration_confidence_decay: false,
            },
        ),
        (
            [true, true, false],
            [0.2, 0.0, 0.8],
            FirmwareImuMigration::UnexpectedRejection {
                proportional_gain: false,
                integral_gain: false,
                acceleration_confidence_decay: true,
            },
        ),
    ] {
        set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
        firmware.set_float_setting_write_results(&write_results);

        assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

        assert_firmware_imu_settings(
            &firmware,
            expected_settings[0],
            expected_settings[1],
            expected_settings[2],
        );
        assert_eq!(state.firmware_imu_migration_for_test(), expected_migration);
    }
}

#[test]
fn invalid_legacy_firmware_imu_read_is_diagnosed_without_writes() {
    let firmware = FirmwareTest::new();
    set_firmware_imu_settings(&firmware, 2.0, 0.25, 0.8);
    firmware.set_raw_float_setting(FirmwareFloatSetting::ImuMahonyKp, f32::NAN);
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    assert!(state.store_serialized_config(&default_float_out_boy_config_bytes()));

    assert!(
        firmware
            .settings()
            .get_float(FirmwareFloatSetting::ImuMahonyKp)
            .is_nan()
    );
    assert_f32_eq!(
        firmware
            .settings()
            .imu_mahony_integral_gain()
            .unwrap()
            .value(),
        0.25
    );
    assert_f32_eq!(
        firmware
            .settings()
            .imu_acceleration_confidence_decay()
            .as_ratio(),
        0.8
    );
    assert_eq!(
        state.firmware_imu_migration_for_test(),
        FirmwareImuMigration::InvalidRead
    );
}

#[test]
fn eeprom_image_conversion_keeps_the_fixed_tail_deterministic() {
    let config = FloatOutBoyConfigImage::defaults();
    let bytes = float_out_boy_eeprom_image(&config);

    assert_eq!(&bytes[..config.as_bytes().len()], config.as_bytes());
    assert!(
        bytes[config.as_bytes().len()..]
            .iter()
            .all(|byte| *byte == 0)
    );
    assert_eq!(float_out_boy_config_from_eeprom(&bytes), Some(config));
}

#[test]
fn eeprom_image_conversion_rejects_a_bad_signature() {
    let config = FloatOutBoyConfigImage::defaults();
    let mut bytes = float_out_boy_eeprom_image(&config);
    bytes[0] ^= 0xff;

    assert_eq!(float_out_boy_config_from_eeprom(&bytes), None);
}

fn assert_restored_runtime_state(
    firmware: &FirmwareTest,
    state: &FloatOutBoyPackageState,
    saved: &FloatOutBoyConfigImage,
) {
    assert_eq!(&state.serialized_config, saved);
    assert_eq!(state.idle_ticks, SystemInstant::from_ticks(0));
    assert_eq!(
        state.configured_mahony_gains_for_test().0,
        MahonyPitchGain::new(2.5)
    );
    assert_eq!(
        state.lcm_hardware_mode_for_test(),
        crate::leds::FloatOutBoyLedMode::External
    );
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Disabled,
    );
    assert_eq!(
        state.firmware_imu_migration_for_test(),
        FirmwareImuMigration::Applied
    );
    assert_live_only_firmware_imu_migration(firmware, 3);
}

#[test]
fn config_save_restore_and_startup_round_trip_custom_eeprom() {
    let firmware = FirmwareTest::new();
    firmware.set_clock_ticks(42);
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.idle_ticks = SystemInstant::from_ticks(7);
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
        true
    ));
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        vescpkg_rs::AngleCurrentGain::new(15.0)
    ));
    let saved = config_with_mahony_and_hardware_mode(
        &state,
        MahonyPitchGain::new(2.5),
        crate::leds::FloatOutBoyLedMode::External.id(),
    );
    state.replace_active_config(&saved);

    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::ConfigSave,
        &[],
    ));
    let mut log = [0; 32];
    let len = firmware.copy_last_log(&mut log);
    assert_eq!(&log[..len], b"saved");
    assert_eq!(
        drain_one_short_beep(&mut state),
        [
            (6, FloatOutBoyBeeperLevel::Low),
            (12, FloatOutBoyBeeperLevel::High),
            (18, FloatOutBoyBeeperLevel::Low),
        ],
    );

    let mut volatile = config_with_mahony_and_hardware_mode(
        &state,
        MahonyPitchGain::new(3.0),
        crate::leds::FloatOutBoyLedMode::Off.id(),
    );
    assert!(volatile.editor().set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        vescpkg_rs::AngleCurrentGain::new(5.0)
    ));
    assert!(volatile.editor().set(
        crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
        false
    ));
    state.replace_active_config(&volatile);
    assert_eq!(
        state.configured_mahony_gains_for_test().0,
        MahonyPitchGain::new(3.0)
    );
    assert_eq!(
        state.lcm_hardware_mode_for_test(),
        crate::leds::FloatOutBoyLedMode::Off
    );
    firmware.clear_settings_write_observations();
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Startup,
    );
    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::ConfigRestore,
        &[],
    ));
    assert_restored_runtime_state(&firmware, &state, &saved);

    let restarted =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());
    assert_eq!(restarted.idle_ticks, SystemInstant::from_ticks(42));
    assert_eq!(restarted.serialized_config, saved);
    assert_eq!(
        restarted.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Disabled,
    );
}

#[test]
fn startup_distinguishes_eeprom_read_failure_from_an_invalid_image() {
    let firmware = FirmwareTest::new();
    let failed_address = vescpkg_rs::EepromWordOffset::from_index(2);
    firmware.fail_eeprom_read(failed_address);

    let read_failed =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());
    assert_eq!(
        read_failed.config_load_outcome_for_test(),
        FloatOutBoyConfigLoadOutcome::DefaultAfterReadFailure,
    );
    assert_eq!(
        read_failed.serialized_config,
        FloatOutBoyConfigImage::defaults(),
    );
    let mut log = [0; 64];
    let len = firmware.copy_last_log(&mut log);
    assert_eq!(&log[..len], b"read fail");
    drop(firmware);

    let firmware = FirmwareTest::new();
    assert!(
        firmware
            .with_effects(|effects| effects.eeprom().write_bytes(&[0; FLOAT_OUT_BOY_EEPROM_LEN]))
            .is_ok()
    );
    let invalid =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());
    assert_eq!(
        invalid.config_load_outcome_for_test(),
        FloatOutBoyConfigLoadOutcome::DefaultAfterInvalidImage,
    );
    assert_eq!(
        invalid.serialized_config,
        FloatOutBoyConfigImage::defaults(),
    );
    let mut log = [0; 64];
    let len = firmware.copy_last_log(&mut log);
    assert_eq!(&log[..len], b"invalid");
}

#[test]
fn config_save_failure_has_no_write_acknowledgement() {
    let firmware = FirmwareTest::new();
    let address = vescpkg_rs::EepromWordOffset::from_index(0);
    firmware.fail_eeprom_write(address);
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::ConfigSave,
        &[],
    ));
    assert_eq!(state.tick_beeper(), None);
    assert_eq!(
        firmware.with_effects(|effects| effects.eeprom().read(address)),
        None
    );
    let mut log = [0; 32];
    let len = firmware.copy_last_log(&mut log);
    assert_eq!(&log[..len], b"save fail");
}

#[test]
fn successful_config_save_starts_led_confirmation_like_refloat() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&bytes));
    let packet = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::ConfigSave.id(),
    ];

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || SystemInstant::from_ticks(1_500),
        &mut |_bytes| true,
        &packet,
    ));
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.15));

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || SystemInstant::from_ticks(2_000),
        &mut |_bytes| true,
        &packet,
    ));
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.15));
}

#[test]
fn tune_defaults_resets_only_the_fields_named_by_float_out_boy() {
    let firmware = FirmwareTest::new();
    let defaults = default_float_out_boy_config_bytes();
    let mut changed = defaults;
    for range in [4..18, 24..28, 87..95, 97..99, 108..118, 119..135, 143..180] {
        changed[range].fill(0xAA);
    }
    changed[248] = 1;
    changed[48] = 0x55;
    changed[95] = 0x66;
    changed[105] = 0x77;
    changed[135] = 0x88;
    let flipped_leds_on = 1 - defaults[180];
    changed[180] = flipped_leds_on;
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.replace_serialized_config_for_test(
        &FloatOutBoyConfigImage::from_serialized(&changed).expect("valid test image"),
    );

    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::TuneDefaults,
        &[],
    ));
    let actual = state.serialized_config.as_bytes();
    for range in [4..18, 24..28, 87..95, 97..99, 108..118, 119..135, 143..180] {
        assert_eq!(&actual[range.clone()], &defaults[range]);
    }
    assert_eq!(actual[248], defaults[248]);
    assert_eq!(actual[48], 0x55);
    assert_eq!(actual[95], 0x66);
    assert_eq!(actual[105], 0x77);
    assert_eq!(actual[135], 0x88);
    assert_eq!(actual[180], flipped_leds_on);
    assert_eq!(state.tick_beeper(), None);
}

#[test]
fn lock_restores_persisted_config_then_disables_and_saves() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
        true
    ));
    state.refresh_config_runtime_state();
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        vescpkg_rs::AngleCurrentGain::new(15.0)
    ));
    let saved = config_with_mahony_and_hardware_mode(
        &state,
        MahonyPitchGain::new(2.5),
        crate::leds::FloatOutBoyLedMode::External.id(),
    );
    state.replace_active_config(&saved);
    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::ConfigSave,
        &[],
    ));
    let _ = drain_one_short_beep(&mut state);
    let mut volatile = config_with_mahony_and_hardware_mode(
        &state,
        MahonyPitchGain::new(3.0),
        crate::leds::FloatOutBoyLedMode::Off.id(),
    );
    assert!(volatile.editor().set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        vescpkg_rs::AngleCurrentGain::new(5.0)
    ));
    state.replace_active_config(&volatile);
    firmware.clear_settings_write_observations();

    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::Lock,
        &[1],
    ));
    assert_f32_eq!(
        state
            .balance_config_for_test()
            .kp()
            .effective_amps_per_degree(),
        15.0
    );
    assert_eq!(
        state.configured_mahony_gains_for_test().0,
        MahonyPitchGain::new(2.5)
    );
    assert_eq!(
        state.lcm_hardware_mode_for_test(),
        crate::leds::FloatOutBoyLedMode::External
    );
    assert_eq!(
        state.firmware_imu_migration_for_test(),
        FirmwareImuMigration::Applied
    );
    assert!(!state.config_eeprom_operation_in_progress());
    assert_live_only_firmware_imu_migration(&firmware, 3);
    assert!(state.serialized_config.metadata().disabled());
    assert!(matches!(
        state.all_data_payloads.ride_state().run_state(),
        FloatOutBoyRunState::Disabled
    ));
    assert_eq!(
        drain_one_short_beep(&mut state),
        [
            (6, FloatOutBoyBeeperLevel::Low),
            (12, FloatOutBoyBeeperLevel::High),
            (18, FloatOutBoyBeeperLevel::Low),
        ],
    );

    let restarted =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());
    assert!(restarted.serialized_config.metadata().disabled());

    let writes_after_lock = firmware.eeprom_write_count();
    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::Lock,
        &[0],
    ));
    assert!(firmware.eeprom_write_count() > writes_after_lock);
    assert!(!state.serialized_config.metadata().disabled());
    assert!(!state.config_eeprom_operation_in_progress());
    let reloaded =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());
    assert!(!reloaded.serialized_config.metadata().disabled());
}

#[test]
fn successful_lock_starts_led_confirmation_like_refloat() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&bytes));
    let packet = [
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::Lock.id(),
        1,
    ];

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || SystemInstant::from_ticks(1_500),
        &mut |_bytes| true,
        &packet,
    ));
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.15));
}

#[test]
fn lock_is_ignored_while_running_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        vescpkg_rs::AngleCurrentGain::new(15.0)
    ));
    let before = state.serialized_config;

    assert!(handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::Lock,
        &[1],
    ));

    assert_eq!(state.serialized_config, before);
    assert_eq!(state.tick_beeper(), None);
    assert_eq!(
        FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default()).serialized_config,
        FloatOutBoyConfigImage::defaults(),
    );
}

#[test]
fn lock_rejects_a_missing_disabled_flag() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let before = state.serialized_config;

    assert!(!handle_config_command(
        &firmware,
        &mut state,
        FloatOutBoyAppDataCommand::Lock,
        &[],
    ));

    assert_eq!(state.serialized_config, before);
}

#[test]
fn default_config_decodes_pid_scales_like_float_out_boy_settings() {
    let state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    // Float Out Boy generated settings serialize `kp` with scale 10 at
    // `third_party/float-out-boy/src/conf/settings.xml:28-54`, `kp2` with scale
    // 100 at `third_party/float-out-boy/src/conf/settings.xml:55-84`, and
    // `kp2_brake` with scale 100 at
    // `third_party/float-out-boy/src/conf/settings.xml:199-222`.
    let balance = state.balance_config_for_test();
    assert_f32_eq!(balance.kp().effective_amps_per_degree(), 20.0);
    assert_f32_eq!(balance.kp2().as_amps_per_degree_per_second(), 0.6);
    assert_f32_eq!(balance.kp2_brake().value(), 1.0);
}

#[test]
fn ki_limit_encodes_zero_sentinel_through_generated_field() {
    let mut bytes = default_float_out_boy_config_bytes();
    // Float Out Boy's VESC Tool metadata defines zero as the disabled-limit sentinel
    // at `third_party/float-out-boy/src/conf/settings.xml:1679-1707`.
    bytes.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_LIMIT_FIELD,
            MotorCurrent::new(Current::ZERO),
        ));
    });

    assert_eq!(
        editable_config_from_bytes(&bytes)
            .balance()
            .ki_limit()
            .current(),
        Current::ZERO
    );
}

#[test]
fn default_scaled_config_fields_decode_to_semantic_values() {
    let config = editable_config_from_bytes(&default_float_out_boy_config_bytes());
    let balance = config.balance();
    let startup = config.startup();

    // C map: generated float16 fields use the offsets and scales in
    // `third_party/float-out-boy/src/conf/settings.xml:28-222,3916-3984` and are
    // decoded by `third_party/float-out-boy/src/conf/buffer.c:208-210`.
    assert_eq!(config.filter().mahony_kp(), MahonyPitchGain::new(2.0));
    assert_eq!(config.filter().mahony_kp_roll(), MahonyRollGain::new(1.4));
    assert_f32_eq!(
        config.motor_control().brake_current().current().as_amps(),
        6.0
    );
    assert_f32_eq!(startup.pitch_tolerance().as_degrees(), 4.0);
    assert_f32_eq!(startup.roll_tolerance().as_degrees(), 45.0);
    assert_f32_eq!(startup.startup_speed().as_degrees_per_second(), 30.0);
    assert_f32_eq!(config.low_voltage_pushback_angle().as_degrees(), 10.0);
    assert_f32_eq!(config.low_voltage_threshold().as_volts(), 3.0);
    assert_f32_eq!(balance.kp().effective_amps_per_degree(), 20.0);
    assert_f32_eq!(balance.kp2().as_amps_per_degree_per_second(), 0.6);
    assert_f32_eq!(balance.ki().as_amps_per_degree_per_tick(), 0.005);
    assert_f32_eq!(balance.kp_brake().value(), 1.0);
    assert_f32_eq!(balance.kp2_brake().value(), 1.0);
    assert_f32_eq!(balance.ki_limit().current().as_amps(), 30.0);
    assert_f32_eq!(balance.booster_angle().as_degrees(), 8.0);
    assert_f32_eq!(balance.booster_ramp().as_degrees(), 4.0);
    assert_f32_eq!(balance.booster_current().current().as_amps(), 0.0);
    assert_f32_eq!(balance.brake_booster_angle().as_degrees(), 8.0);
    assert_f32_eq!(balance.brake_booster_ramp().as_degrees(), 4.0);
    assert_f32_eq!(balance.brake_booster_current().current().as_amps(), 0.0);
    assert_eq!(config.remote().max_move_speed(), vescpkg_rs::Speed::ZERO);
    assert_f32_eq!(config.remote().grace_period().as_seconds(), 10.0);
}

#[test]
fn default_led_runtime_flags_follow_generated_config_image() {
    let config = FloatOutBoyConfigImage::defaults();

    assert!(config.leds_enabled());
    assert!(config.headlights_enabled());
    assert!(config.lights_off_when_lifted());
    assert_eq!(config.as_bytes()[180], 1);
    assert_eq!(config.as_bytes()[181], 1);
    assert_eq!(config.as_bytes()[184], 1);
}

#[test]
fn semantic_config_writes_round_trip_through_generated_storage() {
    let mut bytes = default_float_out_boy_config_bytes();
    bytes.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
            vescpkg_rs::Angle::from_degrees(3.5)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::ROLL_TOLERANCE_FIELD,
            vescpkg_rs::Angle::from_degrees(42.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::SPEED_FIELD,
            vescpkg_rs::AngularVelocity::from_degrees_per_second(25.0,)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyRemoteConfig::GRACE_PERIOD_FIELD,
            vescpkg_rs::VescSeconds::from_seconds(1.5,)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(15.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
            vescpkg_rs::RateCurrentGain::new(0.75)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            vescpkg_rs::IntegralCurrentGain::new(0.004)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_BRAKE_FIELD,
            vescpkg_rs::PidScale::new(0.8)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_ANGLE_FIELD,
            vescpkg_rs::Angle::from_degrees(7.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_RAMP_FIELD,
            vescpkg_rs::Angle::from_degrees(2.5)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_CURRENT_FIELD,
            vescpkg_rs::MotorCurrent::new(vescpkg_rs::Current::from_amps(4.0),)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BRAKE_BOOSTER_ANGLE_FIELD,
            vescpkg_rs::Angle::from_degrees(6.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BRAKE_BOOSTER_RAMP_FIELD,
            vescpkg_rs::Angle::from_degrees(2.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BRAKE_BOOSTER_CURRENT_FIELD,
            vescpkg_rs::MotorCurrent::new(vescpkg_rs::Current::from_amps(3.0),)
        ));
    });

    let config = editable_config_from_bytes(&bytes);
    let balance = config.balance();
    assert_f32_eq!(config.startup().pitch_tolerance().as_degrees(), 3.5);
    assert_f32_eq!(config.startup().roll_tolerance().as_degrees(), 42.0);
    assert_f32_eq!(
        config.startup().startup_speed().as_degrees_per_second(),
        25.0
    );
    assert_eq!(config.remote().max_move_speed(), vescpkg_rs::Speed::ZERO);
    assert_f32_eq!(config.remote().grace_period().as_seconds(), 1.5);
    assert_f32_eq!(balance.kp().effective_amps_per_degree(), 15.0);
    assert_f32_eq!(balance.kp2().as_amps_per_degree_per_second(), 0.75);
    assert_f32_eq!(balance.ki().as_amps_per_degree_per_tick(), 0.004);
    assert_f32_eq!(balance.kp_brake().value(), 0.8);
    assert_f32_eq!(balance.booster_angle().as_degrees(), 7.0);
    assert_f32_eq!(balance.booster_ramp().as_degrees(), 2.5);
    assert_f32_eq!(balance.booster_current().current().as_amps(), 4.0);
    assert_f32_eq!(balance.brake_booster_angle().as_degrees(), 6.0);
    assert_f32_eq!(balance.brake_booster_ramp().as_degrees(), 2.0);
    assert_f32_eq!(balance.brake_booster_current().current().as_amps(), 3.0);
}

#[test]
fn parking_brake_mode_field_decodes_known_and_rejects_unknown_values() {
    let mut bytes = default_float_out_boy_config_bytes();
    assert_eq!(
        editable_config_from_bytes(&bytes)
            .motor_control()
            .parking_brake_mode(),
        crate::config::FloatOutBoyParkingBrakeMode::IDLE
    );

    bytes[118] = 0xff;
    assert_eq!(
        u8::from(crate::config::FloatOutBoyParkingBrakeMode::from(0xff)),
        0xff
    );
    assert!(FloatOutBoyConfigImage::from_serialized(&bytes).is_none());
}

#[test]
fn handtest_safety_overrides_encode_named_semantic_values() {
    let mut config = FloatOutBoyConfigImage::defaults();
    config.editor().apply_handtest_safety_overrides();

    let balance = config.balance();
    assert_f32_eq!(balance.ki().as_amps_per_degree_per_tick(), 0.0);
    assert_f32_eq!(balance.kp_brake().value(), 1.0);
    assert_f32_eq!(balance.kp2_brake().value(), 1.0);
    assert_f32_eq!(balance.booster_angle().as_degrees(), 100.0);
    assert_f32_eq!(balance.brake_booster_angle().as_degrees(), 100.0);
    assert_f32_eq!(config.faults().pitch_delay().as_seconds(), 0.05);
    assert_f32_eq!(config.faults().roll_delay().as_seconds(), 0.05);

    // These currently unwired tune categories have no domain readers yet;
    // verify their generated float16 storage at the serializer boundary.
    for offset in [87, 91, 139, 141, 143, 156, 158] {
        assert_eq!(&config.as_bytes()[offset..offset + 2], &[0, 0]);
    }
}

#[test]
fn float_out_boy_config_image_rejects_short_payload_like_confparser() {
    let bytes = default_float_out_boy_config_bytes();

    // C map: `third_party/float-out-boy/src/conf/confparser.h:11-12` fixes the serialized config length,
    // so shorter payloads must fail before any typed parsing or state mutation.
    assert!(FloatOutBoyConfigImage::from_serialized(&bytes[..275]).is_none());
}

#[test]
fn float_out_boy_config_image_rejects_bad_signature_like_confparser() {
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[0] ^= 0xff;

    // C map: `third_party/float-out-boy/src/conf/confparser.c:187-190` rejects the signature before field reads.
    assert!(FloatOutBoyConfigImage::from_serialized(&bytes).is_none());
}

#[test]
fn store_serialized_config_rejects_short_payload_like_float_out_boy() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let bytes = default_float_out_boy_config_bytes();

    assert!(!state.store_serialized_config(&bytes[..275]));

    // C map: upstream rejects truncated custom-config writes before storing them at
    // `third_party/float-out-boy/src/main.c:2360-2368`.
    assert_eq!(
        state.serialized_config(),
        default_float_out_boy_config_bytes().as_ref()
    );
}

#[test]
fn store_serialized_config_rejects_bad_signature_like_float_out_boy() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[0] ^= 0xff;

    assert!(!state.store_serialized_config(&bytes));

    // C map: upstream rejects bad config signatures before deserializing any fields at
    // `third_party/float-out-boy/src/conf/confparser.c:187-190`.
    assert_eq!(
        state.serialized_config(),
        default_float_out_boy_config_bytes().as_ref()
    );
}

#[test]
fn store_serialized_config_rejects_special_modes_like_float_out_boy() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::HandTest,
    ));
    let bytes = default_float_out_boy_config_bytes();

    assert!(!state.store_serialized_config(&bytes));

    // C map: upstream rejects config writes outside `MODE_NORMAL` at
    // `third_party/float-out-boy/src/main.c:2362-2365`.
    assert_eq!(
        state.serialized_config(),
        default_float_out_boy_config_bytes().as_ref()
    );
}

#[test]
fn store_serialized_config_clears_default_and_keeps_enabled_while_running_like_float_out_boy() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let mut bytes = default_float_out_boy_config_bytes();
    bytes.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
            true
        ));
        assert!(config.set(
            crate::config::FloatOutBoyMetadataConfig::IS_DEFAULT_FIELD,
            true
        ));
    });

    assert!(state.store_serialized_config(&bytes));

    // C map: running writes clear `disabled` at `third_party/float-out-boy/src/main.c:2369-2372`
    // and always clear `meta.is_default` at `third_party/float-out-boy/src/main.c:2375-2377`.
    let current = editable_config_from_state(&state);
    assert!(!current.metadata().disabled());
    assert!(!current.metadata().is_default());
}

#[test]
fn config_write_acknowledgement_wins_over_the_following_configure_alert_like_refloat() {
    let _firmware = FirmwareTest::new();
    for (old_beeper_enabled, disabled, expected_run_state, expected_changes, expected_last) in [
        (
            false,
            false,
            FloatOutBoyRunState::Ready,
            3,
            (18, FloatOutBoyBeeperLevel::Low),
        ),
        (
            false,
            true,
            FloatOutBoyRunState::Disabled,
            7,
            (42, FloatOutBoyBeeperLevel::Low),
        ),
        (
            true,
            true,
            FloatOutBoyRunState::Disabled,
            3,
            (18, FloatOutBoyBeeperLevel::Low),
        ),
    ] {
        let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
        ));
        let mut active_config = state.serialized_config;
        assert!(active_config.editor().set(
            crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
            old_beeper_enabled
        ),);
        state.replace_active_config(&active_config);
        let mut bytes = default_float_out_boy_config_bytes();
        bytes.edit_float_out_boy_config(|config| {
            assert!(config.set(
                crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
                true
            ));
            assert!(config.set(
                crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
                disabled
            ));
        });

        assert!(state.store_serialized_config(&bytes));

        assert_eq!(
            state.all_data_payloads().ride_state().run_state(),
            expected_run_state,
        );
        let changes = collect_beeper_ticks(&mut state, 1..=560);
        assert_eq!(changes.len(), expected_changes);
        assert_eq!(changes.last(), Some(&expected_last));
    }
}

#[test]
fn failed_config_write_still_applies_valid_custom_config_like_refloat() {
    let firmware = FirmwareTest::new();
    let address = vescpkg_rs::EepromWordOffset::from_index(0);
    firmware.fail_eeprom_write(address);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let original = state.serialized_config;
    let mut bytes = default_float_out_boy_config_bytes();
    bytes.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
            true
        ));
        assert!(config.set(
            crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
            true
        ));
    });

    assert!(state.store_serialized_config(&bytes));

    assert_ne!(state.serialized_config, original);
    assert!(state.serialized_config.metadata().disabled());
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Disabled,
    );
    let changes = collect_beeper_ticks(&mut state, 1..=560);
    assert_eq!(changes.len(), 7);
    assert_eq!(changes.last(), Some(&(42, FloatOutBoyBeeperLevel::Low)));
}

#[test]
fn interrupted_config_write_cannot_boot_a_mixed_image() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut old = default_float_out_boy_config_bytes();
    old.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(15.0)
        ));
    });
    assert!(state.store_serialized_config(&old));

    let interrupted_address = vescpkg_rs::EepromWordOffset::from_index(2);
    firmware.fail_eeprom_write(interrupted_address);
    let mut new = default_float_out_boy_config_bytes();
    new.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(5.0)
        ));
    });

    assert!(state.store_serialized_config(&new));

    let restarted =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());
    assert_eq!(
        restarted.serialized_config,
        FloatOutBoyConfigImage::defaults(),
    );
}

fn assert_interrupted_config_write_fails_safe(successful_writes: usize) {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut old = default_float_out_boy_config_bytes();
    old.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(15.0)
        ));
    });
    assert!(state.store_serialized_config(&old));
    let old = state.serialized_config;

    firmware.fail_eeprom_write_after(successful_writes);
    let mut new = default_float_out_boy_config_bytes();
    new.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(5.0)
        ));
    });
    assert!(state.store_serialized_config(&new));

    let restarted =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());
    let expected = if successful_writes == 0 {
        old
    } else {
        FloatOutBoyConfigImage::defaults()
    };
    assert_eq!(restarted.serialized_config, expected);
    assert_f32_eq!(
        state
            .serialized_config
            .balance()
            .kp()
            .effective_amps_per_degree(),
        5.0
    );
}

#[test]
fn interrupted_config_write_fails_safe_at_every_commit_phase() {
    for successful_writes in [0, 1, 80] {
        assert_interrupted_config_write_fails_safe(successful_writes);
    }
}

#[test]
fn store_serialized_config_persists_for_restart_like_float_out_boy_set_cfg() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut bytes = default_float_out_boy_config_bytes();
    bytes.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(15.0)
        ));
    });

    assert!(state.store_serialized_config(&bytes));
    let mut persisted = [0; FLOAT_OUT_BOY_EEPROM_LEN];
    assert!(
        firmware
            .with_effects(|effects| effects.eeprom().read_bytes(&mut persisted))
            .is_ok()
    );
    assert_eq!(
        &persisted[..state.serialized_config.as_bytes().len()],
        state.serialized_config.as_bytes(),
    );
    assert!(
        persisted[state.serialized_config.as_bytes().len()..]
            .iter()
            .all(|byte| *byte == 0)
    );

    let restarted =
        FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());
    assert_f32_eq!(
        restarted
            .serialized_config
            .balance()
            .kp()
            .effective_amps_per_degree(),
        15.0,
    );
}

#[test]
fn storing_led_config_defers_internal_renderer_replacement_to_the_aux_thread() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut bytes = default_float_out_boy_config_bytes();

    assert!(!state.has_internal_led_runtime_for_test());
    bytes[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&bytes));
    assert!(!state.has_internal_led_runtime_for_test());
    state.apply_pending_internal_led_refresh();
    assert!(state.has_internal_led_runtime_for_test());

    bytes[232] = crate::leds::FloatOutBoyLedMode::Off.id();
    assert!(state.store_serialized_config(&bytes));
    assert!(state.has_internal_led_runtime_for_test());
    state.apply_pending_internal_led_refresh();
    assert!(!state.has_internal_led_runtime_for_test());
}

#[test]
fn failed_internal_led_teardown_retains_runtime_for_retry() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&bytes));
    state.apply_pending_internal_led_refresh();

    assert!(!state.destroy_internal_leds_with(|_| false));
    assert!(state.has_internal_led_runtime_for_test());
    assert!(!state.internal_leds_operational());

    assert!(state.destroy_internal_leds_with(|_| true));
    assert!(!state.has_internal_led_runtime_for_test());
}

#[test]
fn storing_internal_led_config_while_both_footpads_are_pressed_still_sets_up() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = crate::leds::FloatOutBoyLedMode::Internal.id();

    assert!(state.store_serialized_config(&bytes));
    state.apply_pending_internal_led_refresh();
    assert!(state.has_internal_led_runtime_for_test());
    assert!(state.internal_leds_operational());
}

#[test]
fn startup_sets_up_internal_leds_after_the_physical_footpad_sample_even_when_both_are_pressed() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut bytes = default_float_out_boy_config_bytes();
    bytes[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    state.serialized_config = editable_config_from_bytes(&bytes);

    state.configure_loaded_config_on_main_thread();

    assert!(!state.has_internal_led_runtime_for_test());

    state.setup_loaded_led_hardware_after_threads(
        vescpkg_rs::AdcVoltage::new(vescpkg_rs::Voltage::from_volts(3.0)),
        vescpkg_rs::AdcVoltage::new(vescpkg_rs::Voltage::from_volts(3.0)),
    );

    assert_eq!(
        state.all_data_payloads().footpad().state(),
        crate::FloatOutBoyFootpadState::Both,
    );
    assert!(!state.has_internal_led_runtime_for_test());
    assert!(state.internal_led_refresh_pending_for_test());

    let mut tick = state.prepare_internal_led_tick(vescpkg_rs::SystemInstant::from_ticks(0));
    tick.run(&firmware.telemetry(), 0.0, |_| {});
    state.finish_internal_led_tick(tick);

    assert!(state.has_internal_led_runtime_for_test());
    assert!(state.internal_leds_operational());
}

#[cfg(not(target_arch = "arm"))]
mod proptests {
    use super::*;
    use crate::config::FLOAT_OUT_BOY_CONFIG_LEN;
    use proptest::prelude::*;
    use vescpkg_rs::EepromWord;

    fn proptest_config() -> ProptestConfig {
        ProptestConfig {
            cases: 128,
            failure_persistence: None,
            ..ProptestConfig::default()
        }
    }

    proptest! {
        #![proptest_config(proptest_config())]

        #[test]
        fn valid_config_images_round_trip_through_eighty_eeprom_words(
            beeper_enabled in any::<bool>(),
            leds_on in any::<bool>(),
        ) {
            let mut config = FloatOutBoyConfigImage::defaults();
            prop_assert!(config.editor().set(FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD, beeper_enabled));
            prop_assert!(config.editor().set(FloatOutBoyConfigImage::LEDS_ON_FIELD, leds_on));
            let eeprom_bytes = float_out_boy_eeprom_image(&config);
            prop_assert_eq!(eeprom_bytes.len(), 80 * EepromWord::BYTE_LEN);

            let words: [EepromWord; 80] = core::array::from_fn(|index| {
                let offset = index * EepromWord::BYTE_LEN;
                EepromWord::from_le_bytes([
                    eeprom_bytes[offset],
                    eeprom_bytes[offset + 1],
                    eeprom_bytes[offset + 2],
                    eeprom_bytes[offset + 3],
                ])
            });
            let mut decoded_eeprom = [0_u8; FLOAT_OUT_BOY_EEPROM_LEN];
            for (index, word) in words.into_iter().enumerate() {
                let offset = index * EepromWord::BYTE_LEN;
                decoded_eeprom[offset..offset + EepromWord::BYTE_LEN]
                    .copy_from_slice(&word.to_le_bytes());
            }

            prop_assert_eq!(float_out_boy_config_from_eeprom(&decoded_eeprom), Some(config));
            prop_assert_eq!(&decoded_eeprom[..FLOAT_OUT_BOY_CONFIG_LEN], config.as_bytes());
            prop_assert!(decoded_eeprom[FLOAT_OUT_BOY_CONFIG_LEN..].iter().all(|byte| *byte == 0));
        }
    }
}
