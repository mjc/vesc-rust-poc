use super::*;

#[test]
fn pdv_control_state_and_indicator_paths_preserve_typed_activity() {
    let mut session = Session::default();
    assert!(!session.is_armed());
    assert!(!session.is_driving());
    assert!(!session.is_ride());
    assert_eq!(session.mode_code(), 0);
    assert!(session.can_edit_or_read_trace());

    session.control = ControlState::waiting(ArmedMode::Handtest);
    assert!(session.is_armed());
    assert!(!session.is_driving());
    assert!(!session.is_ride());
    assert_eq!(session.mode_code(), 1);
    assert!(session.can_edit_or_read_trace());

    session.control = ControlState::Driving {
        mode: ArmedMode::Ride,
        command: Command {
            time: SystemInstant::from_ticks(1024),
            issued: Current::from_amps(2.),
        },
    };
    assert!(session.is_armed() && session.is_driving() && session.is_ride());
    assert_eq!(session.mode_code(), 2);
    assert!(!session.can_edit_or_read_trace());
    session.control = ControlState::waiting(ArmedMode::Ride);
    assert!(session.can_edit_or_read_trace());
    session.control = ControlState::Disarmed {
        challenge: Some(SystemInstant::from_ticks(99)),
    };
    assert!(!session.is_armed() && !session.is_driving() && !session.is_ride());
    assert_eq!(session.mode_code(), 0);
    assert!(session.can_edit_or_read_trace());

    let stamp = vescpkg_rs::SystemInstant::from_ticks(100);
    let mut guard = bms_guard::BmsGuard::new();
    assert_eq!(
        guard.status().availability(),
        bms_guard::BmsAvailability::Disabled
    );
    guard.enable(stamp);
    assert_eq!(
        guard.status().availability(),
        bms_guard::BmsAvailability::Grace
    );
    let sample = vescpkg_rs::BmsSample::try_from_telemetry(3.5, 4.30, 20, 20, 20, 0.0)
        .expect("valid BMS telemetry");
    guard.record_sample(sample, stamp);
    let bms = guard.refresh(stamp);
    assert!(bms.is_available());
    assert!(bms.warning_active() && bms.hv_alert());
    assert!(!bms.lv_alert() && !bms.over_temp() && !bms.connection_lost());

    let mut haptics = feedback::HapticFeedback::new();
    let warning = haptics.select_warning_full(
        feedback::WarningConditions {
            pads: Pads::Both,
            margin: Ratio::from_ratio_const(0.5),
            duty: Ratio::clamped(0.2),
            motor_temp: Temperature::from_degrees_celsius(25.0),
            fet_temp: Temperature::from_degrees_celsius(25.0),
            battery_voltage: Voltage::from_volts(63.0),
            min_voltage: Voltage::from_volts(45.0),
            max_voltage: Voltage::from_volts(66.0),
            current: Current::from_amps(10.0),
            current_limit: Current::from_amps(20.0),
            bms: feedback::BmsWarningFlags {
                high_voltage: bms.hv_alert(),
                low_voltage: bms.lv_alert(),
                over_temp: bms.over_temp(),
            },
        },
        stamp,
    );
    assert_eq!(warning, Some(feedback::WarningKind::Voltage));

    let mut pixels = [[0; 3]; leds::LED_COUNT];
    leds::encode_status_bar(
        leds::StatusLedSnapshot::from_activity(
            leds::LedActivity::Driving {
                ride_mode: true,
                warning: warning.is_some(),
                footpads: leds::FootpadState::None,
            },
            false,
            Ratio::from_ratio_const(0.5),
        ),
        &mut pixels,
    );
    assert_eq!(pixels[0], [255, 72, 0]);
}

#[test]
fn firmware_test_starts_real_package_and_worker_callbacks() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel package");
    let mut worker = package.worker::<Worker>().expect("start Keel worker");

    let default_image = package
        .current_custom_config::<config_store::KeelCustomConfig, { config_store::VESC_TOOL_CONFIG_LEN }>()
        .expect("installed custom config");
    assert_eq!(default_image.len(), config_store::VESC_TOOL_CONFIG_LEN);

    fw.set_clock_ticks(20);
    assert!(
        package
            .imu_read::<Sample>(pitch_rate_imu_sample())
            .is_some()
    );
    assert!(worker.step().is_some());

    let status = package
        .dispatch_app_data(b"KEEL\x02\x00")
        .expect("registered Panel callback");
    assert_eq!(status.as_bytes().unwrap().len(), 64);

    let mut settings = config_store::decode_vesc_tool_config(&default_image)
        .expect("decode installed VESC Tool config");
    settings = settings::KeelSettings::parse_stored(
        settings.board().to_raw(),
        settings::RawElectricalLimits {
            drive_a: 54.0,
            brake_a: settings.brake_a(),
            discharge_a: settings.discharge_a(),
            charge_a: 0.0,
            min_v: settings.min_v(),
            max_v: settings.max_v(),
        },
        settings.resistance_ohm(),
    )
    .expect("valid VESC Tool edit");
    let updated = config_store::encode_vesc_tool_config(settings);
    assert!(
        package
            .set_custom_config::<config_store::KeelCustomConfig, { config_store::VESC_TOOL_CONFIG_LEN }>(&updated)
            .is_some_and(|result| result.is_ok())
    );
    assert_eq!(
        package.current_custom_config::<config_store::KeelCustomConfig, { config_store::VESC_TOOL_CONFIG_LEN }>(),
        Some(updated)
    );
    assert_eq!(
        package.with_state(|state| state.settings.charge_a().to_bits()),
        Some(0.0_f32.to_bits())
    );
    package.with_state_mut(|state| {
        state.control = ControlState::Driving {
            mode: ArmedMode::Ride,
            command: Command {
                time: SystemInstant::from_ticks(0),
                issued: Current::ZERO,
            },
        };
    });
    assert!(
        package
            .set_custom_config::<config_store::KeelCustomConfig, { config_store::VESC_TOOL_CONFIG_LEN }>(&updated)
            .is_some_and(|result| result.is_err())
    );
    package.with_state_mut(|state| state.control = ControlState::waiting(ArmedMode::Ride));
    let mut foreign = updated;
    foreign[..4].copy_from_slice(b"FOB1");
    assert!(
        package
            .set_custom_config::<config_store::KeelCustomConfig, { config_store::VESC_TOOL_CONFIG_LEN }>(&foreign)
            .is_some_and(|result| result.is_err())
    );

    assert!(package.stop());
}

#[test]
fn ride_boot_waits_for_the_first_sample_then_enforces_acquisition_age() {
    use vescpkg_rs::test_support::FirmwareTest;
    use vescpkg_rs::{InputVoltage, Voltage};

    let fw = FirmwareTest::new().with_input_voltage(InputVoltage::new(Voltage::from_volts(59.8)));
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().unwrap();
    let mut worker = package.worker::<Worker>().unwrap();
    let timing = || {
        let reply = package.dispatch_app_data(b"KEEL\x02\x05").unwrap();
        let bytes = reply.as_bytes().unwrap();
        (bytes[6], bytes[7])
    };

    fw.set_clock_ticks(10_000);
    assert!(worker.step().is_some());
    assert_eq!(timing(), (1, 0));
    fw.set_clock_ticks(10_020);
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    let job = package
        .with_state_mut(|session| {
            assert!(!session.trace.frozen());
            worker
                .inner_mut()
                .take(session, fw.clock().now(), &fw.motor())
        })
        .flatten()
        .expect("the first valid sample reaches the worker");
    assert_eq!(job.count, 1);
    assert_eq!(job.mode, Some(ArmedMode::Ride));
    fw.set_clock_ticks(10_050);
    assert_eq!(timing(), (1, 0));
    fw.set_clock_ticks(10_051);
    assert_eq!(timing(), (1, 1));
    assert_eq!(fw.current_command_count(), 0);
    assert!(package.stop());
}

#[test]
fn callback_overrun_hands_the_latest_complete_reading_to_the_worker() {
    use vescpkg_rs::test_support::FirmwareTest;
    use vescpkg_rs::{InputVoltage, Voltage};

    let fw = FirmwareTest::new().with_input_voltage(InputVoltage::new(Voltage::from_volts(59.8)));
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel package");
    let mut worker = package.worker::<Worker>().expect("start Keel worker");
    package
        .with_state_mut(|session| session.control = ControlState::Disarmed { challenge: None })
        .unwrap();

    for ticks in [20, 40, 60] {
        fw.set_clock_ticks(ticks);
        assert!(
            package
                .imu_read::<Sample>(pitch_rate_imu_sample())
                .is_some()
        );
    }
    let (latest, sequence) = package
        .with_state(|session| (session.reading().unwrap(), session.sample_count()))
        .unwrap();
    assert_eq!(latest.frame.acquired.as_ticks(), 60);
    assert_eq!(sequence, 3);

    let job = package
        .with_state_mut(|session| {
            worker
                .inner_mut()
                .take(session, fw.clock().now(), &fw.motor())
        })
        .flatten()
        .expect("latest overrun sample becomes a worker job");
    assert_eq!(job.frame.acquired.as_ticks(), 60);
    assert_eq!(job.count, sequence);
    assert_eq!(worker.inner().last, sequence);
    assert!(package.stop());
}

#[test]
#[expect(
    clippy::too_many_lines,
    reason = "the callback snapshot regression covers the complete observation contract"
)]
fn callback_observation_keeps_control_warning_and_fault_inputs_together() {
    use vescpkg_rs::{
        Current, DutyCycle, ElectricalSpeed, FirmwareFault, InputCurrent, InputVoltage,
        MosfetTemperature, MotorCurrentLimit, MotorTemperature, Rpm, SignedRatio, Speed,
        Temperature, TotalMotorCurrent, VehicleSpeed, Voltage, test_support::FirmwareTest,
    };

    let fw = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(900.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.25)),
            TotalMotorCurrent::new(Current::from_amps(7.0)),
            InputCurrent::new(Current::from_amps(2.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(-0.3)),
        )
        .with_directional_motor_current(vescpkg_rs::DirectionalMotorCurrent::new(
            Current::from_amps(-12.5),
        ))
        .with_motor_current_limits(
            MotorCurrentLimit::from_amps(44.0),
            MotorCurrentLimit::from_amps(38.0),
        )
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(59.8)))
        .with_temperatures(
            MosfetTemperature::new(Temperature::from_degrees_celsius(51.0)),
            MotorTemperature::new(Temperature::from_degrees_celsius(42.0)),
        )
        .with_firmware_fault(FirmwareFault::None);
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel package");

    fw.set_clock_ticks(20);
    package
        .imu_read::<Sample>(pitch_rate_imu_sample())
        .expect("first callback");
    let first = package
        .with_state(|session| session.reading().expect("first observation"))
        .expect("live package state");
    assert_eq!(
        first.frame.sample.speed.as_meters_per_second().to_bits(),
        3.25_f32.to_bits()
    );
    assert_eq!(
        first.frame.sample.iq.as_amps().to_bits(),
        (-12.5_f32).to_bits()
    );
    assert_eq!(first.volts.as_volts().to_bits(), 59.8_f32.to_bits());
    assert_eq!(
        first.drive_current_limit.as_amps().to_bits(),
        44.0_f32.to_bits()
    );
    assert_eq!(first.firmware_fault, FirmwareFault::None);

    package
        .with_state_mut(|session| {
            let current = session.settings;
            let updated = settings::KeelSettings::parse_stored(
                current.board().to_raw(),
                settings::RawElectricalLimits {
                    drive_a: 50.0,
                    brake_a: current.brake_a(),
                    discharge_a: current.discharge_a(),
                    charge_a: current.charge_a(),
                    min_v: current.min_v(),
                    max_v: current.max_v(),
                },
                current.resistance_ohm(),
            )
            .expect("valid settings observation update");
            session
                .apply_settings(updated)
                .expect("apply settings between observations");
        })
        .expect("live package state");

    fw.set_clock_ticks(40);
    package
        .imu_read::<Sample>(imu_sample_with_pitch_rate(4.0))
        .expect("second callback with a distinct IMU sample");
    let latest = package
        .with_state(|session| {
            let reading = session.reading().expect("latest observation");
            (
                reading,
                session.settings.drive_a(),
                session.sample_count(),
                session.generation,
            )
        })
        .expect("live package state");
    assert_eq!(latest.0.config_generation, latest.3);
    assert_ne!(latest.0.config_generation, first.config_generation);
    assert_eq!(latest.0.frame.acquired, SystemInstant::from_ticks(40));
    assert_ne!(
        latest.0.frame.sample.rate.as_radians_per_second().to_bits(),
        first.frame.sample.rate.as_radians_per_second().to_bits()
    );
    assert_eq!(latest.0.frame.sample.speed, first.frame.sample.speed);
    assert_eq!(latest.0.frame.sample.iq, first.frame.sample.iq);
    assert_eq!(latest.0.volts, first.volts);
    assert_eq!(latest.0.drive_current_limit, first.drive_current_limit);
    assert_eq!(latest.0.firmware_fault, first.firmware_fault);
    assert_eq!(latest.1.to_bits(), 50.0_f32.to_bits());
    assert_eq!(latest.2, 2);
    assert!(package.stop());
}

fn imu_sample_with_pitch_rate(rate_degrees_per_second: f32) -> vescpkg_rs::ImuReadSample {
    use vescpkg_rs::*;

    let base = pitch_rate_imu_sample();
    ImuReadSample::from_parts(
        base.acceleration(),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::ZERO),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(
                rate_degrees_per_second,
            )),
            ImuAngularRateYaw::new(AngularVelocity::ZERO),
        ),
        base.magnetic_field(),
        base.period(),
    )
}

#[test]
fn worker_shutdown_after_timed_wait_does_not_take_pending_control_work() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel package");
    let mut worker = package.worker::<Worker>().expect("start Keel worker");
    assert!(worker.inner().imu_signal.is_some());

    fw.fail_semaphore_timeout();
    fw.terminate_threads_after_checks(2);
    assert_eq!(worker.step(), None);
    assert_eq!(worker.inner().last, 0);
    assert_eq!(package.with_state(Session::sample_count), Some(0));
    assert!(package.stop());
}

#[test]
fn spurious_sample_wakeup_rechecks_the_slot_before_processing() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel package");
    let mut worker = package.worker::<Worker>().expect("start Keel worker");
    let signaled = package
        .with_state(|session| {
            let signal = session.imu_signal.as_ref()?;
            signal.signal();
            Some(())
        })
        .flatten();
    assert!(signaled.is_some());

    assert!(worker.step().is_some());
    assert_eq!(worker.inner().last, 0);
    assert_eq!(package.with_state(Session::sample_count), Some(0));
    assert!(package.stop());
}

#[test]
fn timeout_without_a_sample_leaves_the_worker_slot_empty() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel package");
    let mut worker = package.worker::<Worker>().expect("start Keel worker");
    fw.fail_semaphore_timeout();

    assert!(worker.step().is_some());
    assert_eq!(worker.inner().last, 0);
    assert_eq!(package.with_state(Session::sample_count), Some(0));
    assert!(package.stop());
}

#[test]
fn worker_handoff_accepts_sequence_wrap_without_replaying_old_sample() {
    let mut rig = Rig::default();
    rig.session.set_sample_count_for_test(u32::MAX);
    rig.worker.last = u32::MAX;
    let reading = rig.session.reading().unwrap();

    rig.session.publish(reading, rig.input.acquired, &rig.motor);
    let job = rig
        .worker
        .take(&mut rig.session, rig.input.acquired, &rig.motor)
        .expect("wrapped sample is new");

    assert_eq!(job.count, 0);
    assert_eq!(rig.worker.last, 0);
}

#[test]
fn configuration_change_invalidates_pending_samples_and_in_flight_jobs() {
    let mut rig = Rig::default();
    rig.arm();
    let now = rig.input.acquired;
    let stale = rig.session.reading().unwrap();
    rig.session.publish(stale, now, &rig.motor);
    let first_generation = rig.session.generation;

    let settings = rig.session.settings;
    rig.session.apply_settings(settings).unwrap();
    assert_ne!(rig.session.generation, first_generation);
    assert!(rig.worker.take(&mut rig.session, now, &rig.motor).is_none());

    let mut current = stale;
    current.config_generation = rig.session.generation;
    rig.session.publish(current, now, &rig.motor);
    let job = rig
        .worker
        .take(&mut rig.session, now, &rig.motor)
        .expect("current generation sample");
    let output_calls = rig.motor.calls.get();

    let settings = rig.session.settings;
    rig.session.apply_settings(settings).unwrap();
    rig.session.finish(
        &job,
        Decision::Request(Current::from_amps(2.0)),
        now,
        VescSeconds::ZERO,
        Diagnostics::default(),
        &rig.motor,
    );

    assert_eq!(rig.motor.calls.get(), output_calls);
}

#[test]
fn worker_starts_and_steps_when_terminal_slot_is_already_owned() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let terminal = fw
        .terminal()
        .register_stateful::<terminal_cmd::KeelTerminal>(c"other", c"occupied", c"")
        .expect("claim terminal slot");
    let package = fw.start_package::<Keel>().expect("start package");
    let mut worker = package
        .worker::<Worker>()
        .expect("start worker despite busy terminal");
    assert!(worker.step().is_some());
    drop(terminal);
    assert!(package.stop());
}

#[test]
fn worker_ingests_bms_sample_at_firmware_clock_time() {
    use vescpkg_rs::{BmsSample, SystemInstant, test_support::FirmwareTest};

    {
        let fw = FirmwareTest::new();
        fw.set_imu_ready(true);
        fw.set_clock_ticks(1234);
        let package = fw.start_package::<Keel>().expect("start package");
        let mut worker = package.worker::<Worker>().expect("start worker");
        let sample =
            BmsSample::try_from_telemetry(3.2, 4.35, 20, 25, 30, 0.0).expect("valid BMS sample");
        package.with_state_mut(|session| session.record_bms_sample(sample));

        assert!(worker.step().is_some());
        let bms = worker
            .inner_mut()
            .bms
            .refresh(SystemInstant::from_ticks(1234));
        assert!(bms.hv_alert());
        assert!(bms.warning_active());
        assert!(package.stop());
    }

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_clock_ticks(35_000);
    let package = fw.start_package::<Keel>().expect("start package");
    let mut worker = package.worker::<Worker>().expect("start worker");
    let stale_sample =
        BmsSample::try_from_telemetry(3.5, 4.0, 20, 20, 20, 6.0).expect("valid BMS sample");
    package.with_state_mut(|session| session.record_bms_sample(stale_sample));

    assert!(worker.step().is_some());
    assert!(!worker.inner().bms.status().connection_lost());

    fw.set_clock_ticks(65_001);
    assert!(worker.step().is_some());
    assert!(worker.inner().bms.status().connection_lost());
    assert!(package.stop());
}

#[test]
fn worker_led_inputs_use_live_reading_and_firmware_battery_level() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new().with_ride_totals(
        vescpkg_rs::OdometerMeters::from_meters(0),
        vescpkg_rs::AmpHoursDischarged::from_amp_hours(0.0),
        vescpkg_rs::AmpHoursCharged::from_amp_hours(0.0),
        vescpkg_rs::WattHoursDischarged::from_watt_hours(0.0),
        vescpkg_rs::WattHoursCharged::from_watt_hours(0.0),
        vescpkg_rs::BatteryLevel::from_fraction(0.5),
    );
    fw.set_imu_ready(true);
    fw.set_analog_voltages(2.1, 0.2);
    let package = fw.start_package::<Keel>().expect("start package");
    fw.set_clock_ticks(20);
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    package.with_state_mut(|session| {
        assert!(session.is_armed());
        session.reading_mut().unwrap().volts = Voltage::from_volts(55.5);
    });
    let mut worker = package.worker::<Worker>().expect("start worker");
    assert!(worker.step().is_some());
    assert!((worker.inner().battery_fraction.as_ratio() - 0.05).abs() < 1e-6);

    let mut pixels = [[0; 3]; leds::LED_COUNT];
    let snapshot = package
        .with_state(|s| {
            crate::services::status_led_snapshot(
                s.control,
                s.reading(),
                false,
                false,
                worker.inner().battery_fraction,
            )
        })
        .unwrap();
    leds::encode_status_bar(snapshot, &mut pixels);
    assert_eq!(pixels[0], [0, 38, 51]);
    assert_eq!(pixels[5], [0, 0, 0]);

    let riding_snapshot = package
        .with_state_mut(|session| {
            session.control = ControlState::Driving {
                mode: ArmedMode::Ride,
                command: crate::control::Command {
                    time: SystemInstant::from_ticks(20),
                    issued: Current::ZERO,
                },
            };
            let reading = session.reading_mut().unwrap();
            reading.adc = [Voltage::from_volts(2.1), Voltage::from_volts(0.2)];
            crate::services::status_led_snapshot(
                session.control,
                session.reading(),
                false,
                false,
                worker.inner().battery_fraction,
            )
        })
        .unwrap();
    leds::encode_status_bar(riding_snapshot, &mut pixels);
    assert_eq!(pixels[..4], [[0, 38, 51]; 4]);
    assert_eq!(pixels[4], [0, 23, 31]);
    assert_eq!(pixels[5..], [[0, 0, 0]; 5]);
    assert!(package.stop());
}

#[test]
fn worker_enables_and_emits_real_plot_sample() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_clock_ticks(20);
    let package = fw.start_package::<Keel>().expect("start package");
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    package.with_state_mut(|session| {
        session.plot_enabled = true;
        let reading = session.reading_mut().unwrap();
        reading.frame.sample.pitch = Angle::from_radians(0.1);
        session.diagnostics.equilibrium = Current::from_amps(12.0);
        session.diagnostics.attitude = Current::from_amps(-3.0);
        session.diagnostics.margin = Ratio::from_ratio_const(0.4);
        session.diagnostics.pushback = Angle::from_degrees(1.5);
    });
    let mut worker = package.worker::<Worker>().expect("start worker");
    worker.inner_mut().last = package
        .with_state_mut(|session| session.sample_count())
        .unwrap();
    assert!(worker.step().is_some());
    assert!(worker.inner().plot.is_enabled());
    let points = fw.plot_points();
    let expected: [(i32, f32, f32); 5] = [
        (0, 0.0, Angle::from_radians(0.1).as_degrees()),
        (1, 0.0, 12.0),
        (2, 0.0, -3.0),
        (3, 0.0, 0.4),
        (4, 0.0, 1.5),
    ];
    assert_eq!(points.len(), expected.len());
    for ((actual_idx, actual_x, actual_y), (expected_idx, expected_x, expected_y)) in
        points.iter().zip(expected)
    {
        assert_eq!(*actual_idx, expected_idx);
        assert_eq!(actual_x.to_bits(), expected_x.to_bits());
        assert_eq!(actual_y.to_bits(), expected_y.to_bits());
    }
    assert!(package.stop());
}

#[test]
fn feedback_and_panel_use_current_in_command_direction() {
    use vescpkg_rs::{DirectionalMotorCurrent, InputVoltage, QCurrent, test_support::FirmwareTest};
    for (raw, directional) in [
        (1.492, -1.492),
        (-1.492, 1.492),
        (1.492, 1.492),
        (0., 9.1),
        (0., f32::NAN),
    ] {
        let fw = FirmwareTest::new()
            .with_input_voltage(InputVoltage::new(Voltage::from_volts(59.8)))
            .with_q_axis_current(QCurrent::new(Current::from_amps(raw)))
            .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(
                directional,
            )));
        fw.set_imu_ready(true);
        fw.set_analog_voltages(0., 0.);
        let package = fw.start_package::<Keel>().unwrap();
        fw.set_clock_ticks(20);
        package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
        let reading = package.with_state_mut(|s| s.reading().unwrap()).unwrap();
        assert_eq!(
            reading.frame.sample.iq.as_amps().to_bits(),
            directional.to_bits()
        );
        if directional.is_finite() && directional.abs() <= 150. {
            let status = package.app_data::<Panel>(b"KEEL\x02\x00").unwrap();
            assert_eq!(&status.reply().unwrap()[40..44], &directional.to_le_bytes());
        } else {
            assert_eq!(
                reading.reject(Motion::Idle),
                Some(keel_core::lifecycle::Stop::Sensor)
            );
        }
        assert!(package.stop());
    }
}

#[test]
fn worker_cannot_relabel_a_pending_preview_as_armed() {
    let mut rig = Rig::default();
    let reading = rig.session.reading().unwrap();
    let now = reading.frame.acquired;
    rig.session.publish(reading, now, &rig.motor);
    rig.arm();
    assert!(rig.session.is_armed());
    assert!(rig.worker.take(&mut rig.session, now, &rig.motor).is_none());
    rig.run(1, Pads::Released);
    assert_eq!(rig.session.transient_timing_faults, 0);
    assert_eq!(rig.motor.calls.get(), 0);
}

#[test]
fn idle_decision_releases_the_live_command_once() {
    for decision in [Decision::Waiting, Decision::Ready, Decision::Settling] {
        let mut rig = Rig::engaged();
        let now = rig.input.acquired.wrapping_add(TickDuration::from_ticks(5));
        rig.session
            .publish(rig.session.reading().unwrap(), now, &rig.motor);
        let job = rig.worker.take(&mut rig.session, now, &rig.motor).unwrap();
        rig.session.finish(
            &job,
            decision,
            now,
            VescSeconds::ZERO,
            Diagnostics::default(),
            &rig.motor,
        );
        assert!(matches!(
            rig.session.control,
            ControlState::ArmedIdle { .. }
        ));
        assert!(rig.session.control.command().is_none());
        rig.session.stop(&rig.motor);
        assert_eq!(rig.motor.releases.get(), 1);
    }
}

#[test]
fn stale_generation_reading_dropped_and_stop_clears_diagnostics() {
    let mut rig = Rig::engaged();
    let count = rig.session.sample_count();
    let mut stale = rig.session.reading().unwrap();
    stale.config_generation = rig.session.generation.wrapping_sub(1);
    rig.session.publish(stale, rig.input.acquired, &rig.motor);
    assert_eq!(rig.session.sample_count(), count);
    rig.session.diagnostics = Diagnostics {
        equilibrium: Current::from_amps(1.),
        attitude: Current::from_amps(2.),
        pushback: Angle::from_degrees(3.),
        grade: 4.,
        margin: Ratio::from_ratio_const(0.5),
        ..Diagnostics::default()
    };
    let job = Job {
        frame: rig.input,
        generation: rig.session.generation.wrapping_sub(1),
        count,
        mode: rig.session.armed_mode(),
        settings: rig.session.settings,
        margin: Ratio::FULL,
        speed: Speed::ZERO,
        duty: SignedRatio::ZERO,
        motor_temp: Temperature::ZERO,
        fet_temp: Temperature::ZERO,
    };
    rig.session.finish(
        &job,
        Decision::Request(Current::from_amps(2.)),
        rig.input.acquired,
        VescSeconds::from_seconds(0.000_01),
        Diagnostics::default(),
        &rig.motor,
    );
    assert_eq!(
        rig.session.diagnostics.pushback.as_degrees().to_bits(),
        3.0_f32.to_bits()
    );
    rig.session.stop(&rig.motor);
    let d = rig.session.diagnostics;
    assert_eq!(
        [
            d.equilibrium.as_amps(),
            d.attitude.as_amps(),
            d.pushback.as_degrees(),
            d.grade,
            d.margin.as_ratio(),
        ]
        .map(f32::to_bits),
        [0.0_f32; 5].map(f32::to_bits)
    );
    assert_eq!(d.pitch_target, None);
}

#[test]
fn command_snapshot_keeps_only_the_pitch_target_of_the_previous_ride_command() {
    let mut rig = Rig::engaged();
    rig.session.control = ControlState::Driving {
        mode: ArmedMode::Ride,
        command: crate::control::Command {
            time: rig.input.acquired,
            issued: Current::from_amps(4.0),
        },
    };
    let expected = Angle::from_degrees(3.25);
    rig.session.diagnostics.pitch_target = Some(expected);
    let snapshot = rig.session.command_snapshot();
    assert!(snapshot.is_some());
    assert_eq!(
        snapshot.unwrap().pitch_target,
        crate::trace::TraceTarget::Pitch(expected)
    );

    rig.session.diagnostics.pitch_target = Some(Angle::from_degrees(-9.0));
    assert_eq!(
        snapshot.unwrap().pitch_target,
        crate::trace::TraceTarget::Pitch(expected)
    );

    rig.session.control = ControlState::Driving {
        mode: ArmedMode::Handtest,
        command: crate::control::Command {
            time: rig.input.acquired,
            issued: Current::from_amps(2.0),
        },
    };
    let handtest = rig.session.command_snapshot().unwrap();
    assert_eq!(handtest.pitch_target, crate::trace::TraceTarget::Absent);
    assert_eq!(handtest.issued, Current::from_amps(2.0));
}

#[test]
fn publication_records_the_acquisition_snapshot_target_on_the_trace_page() {
    let mut rig = Rig::engaged();
    rig.session.control = ControlState::Driving {
        mode: ArmedMode::Ride,
        command: crate::control::Command {
            time: rig.input.acquired,
            issued: Current::from_amps(4.0),
        },
    };
    rig.session.diagnostics.pitch_target = Some(Angle::from_degrees(1.25));
    let snapshot = rig.session.command_snapshot();
    let mut reading = rig.session.reading().unwrap();
    reading.frame.acquired = reading
        .frame
        .acquired
        .wrapping_add(TickDuration::from_ticks(20));
    let acquired = reading.frame.acquired;
    rig.session
        .publish_at_with_snapshot(reading, acquired, &rig.motor, snapshot);
    rig.session.diagnostics.pitch_target = Some(Angle::from_degrees(-8.0));
    let header = rig
        .session
        .trace
        .packet(super::super::trace::TraceRequest::Summary)
        .unwrap();
    let count = u16::from_le_bytes([header[12], header[13]]);
    let id = u32::from_le_bytes(header[8..12].try_into().unwrap());
    let row = rig
        .session
        .trace
        .packet(super::super::trace::TraceRequest::Page {
            id,
            start: count - 1,
            count: 1,
        })
        .unwrap();
    assert_eq!(
        u32::from_le_bytes(row[16..20].try_into().unwrap()),
        acquired.as_ticks()
    );
    let targets = rig
        .session
        .trace
        .packet(super::super::trace::TraceRequest::Targets {
            id,
            offset: count - 1,
        })
        .unwrap();
    // The target page stores radians times 10,000; +1.25 degrees rounds to 218.
    assert_eq!(i16::from_le_bytes([targets[16], targets[17]]), 218);
}

#[test]
fn idle_footpad_lcm_poll_reports_pressure_without_balancing() {
    use vescpkg_rs::{
        DutyCycle, ElectricalSpeed, InputCurrent, InputVoltage, QCurrent, Rpm, SignedRatio, Speed,
        TotalMotorCurrent, VehicleSpeed, Voltage, test_support::FirmwareTest,
    };

    let fw = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(0.0)),
            VehicleSpeed::new(Speed::ZERO),
            TotalMotorCurrent::new(Current::ZERO),
            InputCurrent::new(Current::from_amps(-3.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.25)),
        )
        .with_battery_current_unfiltered(InputCurrent::new(Current::from_amps(-3.0)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(57.9)))
        .with_q_axis_current(QCurrent::new(Current::ZERO));
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel package");
    package.with_state_mut(|session| {
        session.control = ControlState::ArmedIdle {
            mode: ArmedMode::Ride,
            stage: IdleStage::Ready,
        };
    });

    let cases = [
        ([2.0, 2.0], 0x0b),
        ([2.001, 2.0], 0x1b),
        ([2.0, 2.001], 0x2b),
        ([2.001, 2.001], 0x3b),
    ];
    for (tick, (adc, state)) in (20..24).zip(cases) {
        fw.set_analog_voltages(adc[0], adc[1]);
        fw.set_clock_ticks(tick);
        package
            .imu_read::<Sample>(pitch_rate_imu_sample())
            .expect("valid idle reading");
        package.with_state_mut(|session| {
            session.control = ControlState::ArmedIdle {
                mode: ArmedMode::Ride,
                stage: IdleStage::Ready,
            };
        });

        let reply = package
            .dispatch_app_data(&[101, 24])
            .expect("LCM poll callback");
        assert_eq!(
            reply.as_bytes().unwrap(),
            [
                0x65, 0x18, state, 0, 0, 0, 0, 0xff, 0xfd, 0x02, 0x43, 50, 50, 20,
            ]
        );
        package.with_state(|session| {
            assert!(matches!(
                session.control,
                ControlState::ArmedIdle {
                    mode: ArmedMode::Ride,
                    stage: IdleStage::Ready,
                }
            ));
        });
        assert_eq!(fw.current_command_count(), 0);
    }

    let status = package
        .dispatch_app_data(b"KEEL\x02\x00")
        .expect("existing KEEL status callback");
    assert_eq!(status.as_bytes().unwrap().len(), 64);
    assert_eq!(fw.current_command_count(), 0);
    assert!(package.stop());
}
