#![forbid(unsafe_code)]
#![deny(warnings, clippy::pedantic)]
#![cfg(feature = "test-support")]

//! Regression coverage for the lightweight firmware test fixture helpers.

use vescpkg_rs::test_support::{FirmwareTest, MotorAction};
use vescpkg_rs::{
    AppReadings, ElectricalSpeed, FirmwareInputSource, InputSource, InputVoltage, TimestampTicks,
    Unavailable,
};

#[test]
fn readings_and_sensor_setters_feed_firmware_input_source() {
    let fixture = FirmwareTest::new();
    let timestamp = TimestampTicks::from_ticks(42);
    let presence = vescpkg_rs_sys::VescIfPresence::from_bits([u64::MAX; 4]);
    fixture.apply_readings(&AppReadings {
        electrical_speed: Some(ElectricalSpeed::from_revolutions_per_minute(120.0)),
        battery_voltage: Some(InputVoltage::from_volts(48.0)),
        ..AppReadings::default()
    });
    let source = FirmwareInputSource::new(*fixture.firmware(), timestamp, presence);
    assert_eq!(
        source.sample_electrical_speed().unwrap().sampled_at,
        timestamp
    );
    assert!(
        (source.sample_battery_voltage().unwrap().value.as_volts() - 48.0).abs() < f32::EPSILON
    );

    fixture.set_electrical_speed(ElectricalSpeed::from_revolutions_per_minute(f32::NAN));
    assert_eq!(source.sample_electrical_speed(), Err(Unavailable::Invalid));
    fixture.set_imu_ready(false);
    assert_eq!(source.sample_imu_orientation(), Err(Unavailable::NotReady));
}

#[test]
fn storage_snapshot_restores_and_fault_injection_can_be_cleared() {
    let fixture = FirmwareTest::new();
    let eeprom = fixture.effects().eeprom();
    assert!(eeprom.write_bytes(&[1, 2, 3, 4]).is_ok());
    let snapshot = fixture.snapshot_storage();
    fixture.fail_eeprom_write_after(0);
    assert!(eeprom.write_bytes(&[9, 8, 7, 6]).is_err());
    fixture.clear_storage_faults();
    fixture.restore_storage(&snapshot);
    let mut actual = [0; 4];
    assert!(eeprom.read_bytes(&mut actual).is_ok());
    assert_eq!(actual, [1, 2, 3, 4]);

    fixture.fail_nvm_write_after(0);
    assert_eq!(fixture.nvm_write_count(), 0);
    fixture.clear_storage_faults();
    fixture.restore_storage(&snapshot);
}

#[test]
fn motor_trace_records_command_metadata_and_rejections() {
    let fixture = FirmwareTest::new();
    fixture.set_clock_ticks(123);
    fixture.set_motor_control_generation(7);
    fixture.set_active_handler_tag("test-handler");
    let motor = fixture.motor();
    motor
        .set_current(vescpkg_rs::MotorCurrent::from_amps(3.0))
        .unwrap();
    motor
        .set_brake_current(vescpkg_rs::BrakeCurrent::from_amps(2.0))
        .unwrap();
    motor
        .set_current_off_delay(vescpkg_rs::CurrentOffDelay::from_seconds(0.5))
        .unwrap();
    fixture.set_motor_command_reject(true);
    motor.reset_timeout();
    let trace = fixture.motor_command_trace();
    assert!(
        trace
            .iter()
            .any(|record| matches!(record.action, MotorAction::Current(_)))
    );
    assert!(
        trace
            .iter()
            .any(|record| matches!(record.action, MotorAction::Brake(_)))
    );
    assert!(
        trace
            .iter()
            .any(|record| record.action == MotorAction::Release)
    );
    assert!(
        trace
            .iter()
            .any(|record| record.action == MotorAction::NoChange)
    );
    assert!(trace.iter().all(|record| record.handler == "test-handler"));
    assert!(trace.iter().all(|record| record.generation == 7));
    assert!(trace.iter().any(|record| !record.accepted));
    assert!(
        trace
            .iter()
            .all(|record| record.timestamp.as_ticks() == 123)
    );
}
