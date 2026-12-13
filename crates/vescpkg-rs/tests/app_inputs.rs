#![cfg(feature = "test-support")]

//! Behavior checks for application input snapshots.

use vescpkg_rs::{Angle, AppInputs, InputVoltage, VescIfPresence, test_support::FirmwareTest};
use vescpkg_rs_sys::VescIfAbi;

#[test]
fn reads_only_present_values_and_waits_for_imu_startup() {
    let firmware_test = FirmwareTest::new();
    let mut words = [0_u32; VescIfAbi::FIELD_COUNT];
    words[VescIfAbi::MC_GET_RPM.slot_index()] = 1;
    words[VescIfAbi::MC_GET_INPUT_VOLTAGE_FILTERED.slot_index()] = 1;
    words[VescIfAbi::IMU_STARTUP_DONE.slot_index()] = 1;
    words[VescIfAbi::IMU_GET_PITCH.slot_index()] = 1;
    firmware_test.set_presence(VescIfPresence::from_words(&words));
    let firmware_test = firmware_test.with_input_voltage(InputVoltage::from_volts(48.5));
    firmware_test.set_imu_attitude(Angle::ZERO, Angle::from_radians(0.25), Angle::ZERO);
    firmware_test.set_imu_ready(false);

    assert_eq!(
        AppInputs::read(firmware_test.firmware()),
        AppInputs {
            erpm: Some(0.0),
            input_voltage: Some(48.5),
            pitch_radians: None,
        }
    );

    firmware_test.set_imu_ready(true);
    let pitch = AppInputs::read(firmware_test.firmware())
        .pitch_radians
        .expect("ready IMU pitch");
    assert!((pitch - 0.25).abs() < 0.000_001);
}

#[test]
fn missing_slots_produce_none_without_reading_them() {
    let firmware_test = FirmwareTest::new();
    firmware_test.set_presence(VescIfPresence::empty());
    assert_eq!(
        AppInputs::read(firmware_test.firmware()),
        AppInputs::default()
    );
}

#[test]
fn non_finite_values_are_omitted() {
    let firmware_test = FirmwareTest::new();
    let mut words = [0_u32; VescIfAbi::FIELD_COUNT];
    words[VescIfAbi::MC_GET_RPM.slot_index()] = 1;
    words[VescIfAbi::MC_GET_INPUT_VOLTAGE_FILTERED.slot_index()] = 1;
    words[VescIfAbi::IMU_STARTUP_DONE.slot_index()] = 1;
    words[VescIfAbi::IMU_GET_PITCH.slot_index()] = 1;
    firmware_test.set_presence(VescIfPresence::from_words(&words));
    let firmware_test = firmware_test.with_input_voltage(InputVoltage::from_volts(f32::NAN));
    firmware_test.set_imu_attitude(Angle::ZERO, Angle::from_radians(f32::INFINITY), Angle::ZERO);
    firmware_test.set_imu_ready(true);

    let inputs = AppInputs::read(firmware_test.firmware());
    assert_eq!(inputs.erpm, Some(0.0));
    assert_eq!(inputs.input_voltage, None);
    assert_eq!(inputs.pitch_radians, None);
}
