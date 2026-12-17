use super::*;
use vescpkg_rs::test_support::FirmwareTest;

#[test]
fn invalid_imu_period_releases_output_through_the_registered_callback() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel");
    let mut worker = package.worker::<Worker>().expect("start worker");

    fw.set_clock_ticks(20);
    package
        .imu_read::<Sample>(pitch_rate_imu_sample())
        .expect("registered IMU callback");
    worker.step().expect("process initial safe sample");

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
        .expect("live package state");

    fw.set_clock_ticks(40);
    package
        .imu_read::<Sample>(imu_sample_with_period(0.02))
        .expect("registered IMU callback");

    package
        .with_state(|session| {
            assert!(matches!(
                session.control,
                ControlState::ArmedIdle {
                    mode: ArmedMode::Ride,
                    stage: IdleStage::Stopped(Stop::Sensor),
                }
            ));
        })
        .expect("live package state");
    assert_eq!(fw.motor_release_count(), 1);
    assert_eq!(fw.current_command_count(), 0);
    assert!(package.stop());
}

#[test]
fn motor_fault_releases_a_driving_session_through_the_registered_callback() {
    use vescpkg_rs::{FirmwareFault, FirmwareFaultId};

    let fault = FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet);
    let fw = FirmwareTest::new().with_firmware_fault(fault);
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel");
    let mut worker = package.worker::<Worker>().expect("start worker");

    fw.set_clock_ticks(20);
    package
        .imu_read::<Sample>(pitch_rate_imu_sample())
        .expect("registered IMU callback");
    worker.step().expect("process fault sample");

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
        .expect("live package state");

    fw.set_clock_ticks(40);
    package
        .imu_read::<Sample>(pitch_rate_imu_sample())
        .expect("registered IMU callback");

    package
        .with_state(|session| {
            assert!(matches!(
                session.control,
                ControlState::ArmedIdle {
                    mode: ArmedMode::Ride,
                    stage: IdleStage::Stopped(Stop::Limit(_)),
                }
            ));
            assert_eq!(
                session.reading().map(|reading| reading.firmware_fault),
                Some(fault)
            );
        })
        .expect("live package state");
    assert_eq!(fw.motor_release_count(), 1);
    assert_eq!(fw.current_command_count(), 0);
    assert!(package.stop());
}

#[test]
fn eeprom_read_failure_during_real_worker_start_falls_back_without_output() {
    use vescpkg_rs::EepromWordOffset;

    let fw = FirmwareTest::new();
    fw.fail_eeprom_read(EepromWordOffset::from_index(112));
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel");
    let mut worker = package
        .worker::<Worker>()
        .expect("start worker with failed EEPROM read");

    fw.set_clock_ticks(20);
    package
        .imu_read::<Sample>(pitch_rate_imu_sample())
        .expect("registered IMU callback");
    worker.step().expect("process sample after EEPROM fallback");

    package
        .with_state(|session| {
            assert_eq!(session.settings.drive_current(), Current::from_amps(60.0));
            assert!(!session.is_driving());
        })
        .expect("live package state");
    assert_eq!(fw.current_command_count(), 0);
    assert!(package.stop());
}

#[test]
fn unchanged_motor_telemetry_is_replayed_by_later_imu_callbacks() {
    use vescpkg_rs::{
        Current, DutyCycle, ElectricalSpeed, InputCurrent, Rpm, SignedRatio, Speed,
        TotalMotorCurrent, VehicleSpeed,
    };

    // FirmwareMotorTelemetry reads synchronous firmware getters and exposes no
    // sample timestamp. Keep this injected register snapshot unchanged while
    // later IMU callbacks arrive; this exercises callback consumption of old
    // values, not a firmware-level age check.
    let fw = FirmwareTest::new()
        .with_input_voltage(vescpkg_rs::InputVoltage::new(Voltage::from_volts(59.8)))
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(900.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.0)),
            TotalMotorCurrent::new(Current::from_amps(0.0)),
            InputCurrent::new(Current::from_amps(0.0)),
            DutyCycle::new(SignedRatio::clamped(0.0)),
        );
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel");
    let mut worker = package.worker::<Worker>().expect("start worker");

    fw.set_clock_ticks(20);
    package
        .imu_read::<Sample>(pitch_rate_imu_sample())
        .expect("first registered IMU callback");
    worker.step().expect("process first sample");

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
        .expect("live package state");

    // No motor telemetry update occurs between these callbacks. The firmware
    // clock and IMU acquisition advance, while getter values remain at the
    // injected snapshot.
    fw.set_clock_ticks(40);
    package
        .imu_read::<Sample>(pitch_rate_imu_sample())
        .expect("later registered IMU callback");
    let replayed = package
        .with_state(|session| {
            let reading = session.reading().expect("callback publishes reading");
            (reading.frame.acquired, reading.frame.sample.speed)
        })
        .expect("live package state");
    assert_eq!(replayed.0, SystemInstant::from_ticks(40));
    assert_eq!(
        replayed.1.as_meters_per_second().to_bits(),
        3.0_f32.to_bits()
    );

    worker.step().expect("process replayed motor values");
    package
        .with_state(|session| {
            assert!(matches!(
                session.control,
                ControlState::ArmedIdle {
                    mode: ArmedMode::Ride,
                    stage: IdleStage::Waiting,
                }
            ));
        })
        .expect("live package state");
    assert_eq!(fw.current_command_count(), 0);
    assert_eq!(fw.brake_current_command_count(), 0);
    assert_eq!(fw.motor_release_count(), 1);
    assert!(package.stop());
}

fn imu_sample_with_period(period: f32) -> vescpkg_rs::ImuReadSample {
    let sample = pitch_rate_imu_sample();
    vescpkg_rs::ImuReadSample::from_parts(
        sample.acceleration(),
        sample.angular_rate(),
        sample.magnetic_field(),
        VescSeconds::from_seconds(period),
    )
}
