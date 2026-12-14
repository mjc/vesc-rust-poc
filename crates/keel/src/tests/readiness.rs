use super::*;

use vescpkg_rs::test_support::FirmwareTest;

#[test]
fn initializing_imu_blocks_protection_and_motor_output_until_ready() {
    let fw = FirmwareTest::new()
        .with_input_voltage(vescpkg_rs::InputVoltage::new(Voltage::from_volts(59.8)))
        .with_directional_motor_current(vescpkg_rs::DirectionalMotorCurrent::new(Current::ZERO));
    fw.set_imu_ready(false);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel package");

    fw.set_clock_ticks(20);
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    let initializing = package
        .with_state_mut(|session| session.reading.expect("IMU callback publishes reading"))
        .expect("package state");
    assert!(matches!(initializing.frame.protection, Protection::Blocked));
    assert!(!initializing.unloaded);
    assert_eq!(initializing.reject(Motion::Idle), Some(Stop::Limits));
    fw.set_imu_ready(true);
    fw.set_clock_ticks(40);
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    let ready = package
        .with_state_mut(|session| session.reading.expect("IMU callback publishes reading"))
        .expect("package state");
    assert!(matches!(ready.frame.protection, Protection::Available(_)));
    assert_eq!(ready.reject(Motion::Idle), None);
    fw.set_imu_ready(false);
    fw.set_clock_ticks(60);
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    let unready = package
        .with_state_mut(|session| session.reading.expect("IMU callback publishes reading"))
        .expect("package state");
    assert!(matches!(unready.frame.protection, Protection::Blocked));
    assert!(!unready.unloaded);
    assert_eq!(unready.reject(Motion::Driving), Some(Stop::Limits));
    assert_eq!(fw.current_command_count(), 0);
    assert!(package.stop());
}

#[test]
fn faulted_sample_reaches_diagnostics_without_starting_control_or_warnings() {
    use vescpkg_rs::{FirmwareFault, FirmwareFaultId};
    let fault = FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet);
    let fw = FirmwareTest::new().with_firmware_fault(fault);
    fw.set_imu_ready(true);
    fw.set_analog_voltages(2.4, 2.4);
    let package = fw.start_package::<Keel>().expect("start package");
    let mut worker = package.worker::<Worker>().expect("start worker");
    fw.set_clock_ticks(20);
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    worker.step().unwrap();
    package
        .with_state_mut(|s| {
            assert!(matches!(
                s.control,
                ControlState::ArmedIdle {
                    stage: IdleStage::Stopped(Stop::Limits),
                    ..
                }
            ));
            assert_eq!(
                s.active_fault_code,
                fault.active_and_wire_code().1.wire_code()
            );
            assert_eq!(s.fault_events, 1);
        })
        .unwrap();
    assert_eq!(fw.current_command_count(), 0);
    assert_eq!(fw.foc_tone_command_count(), 0);
    assert!(package.stop());
}
