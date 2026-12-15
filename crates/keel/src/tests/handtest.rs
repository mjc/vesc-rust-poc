use super::*;

#[test]
fn no_motion_on_startup_or_held_contact() {
    let mut rig = Rig::default();
    rig.run(300, Pads::Both);
    assert_eq!(rig.motor.calls.get(), 0);
    rig.arm();
    rig.run(150, Pads::Both);
    assert_eq!(rig.motor.calls.get(), 0);
}

#[test]
fn disarmed_preview_replays_handtest_mount_without_authorizing_output() {
    let mut preview = Rig::default();
    preview.session.stop(&preview.motor);
    let mut live = Rig::default();
    live.arm();
    assert!(!preview.session.is_armed());
    for (pads, pitch, frames) in [
        (Pads::Released, 4.8, 60),
        (Pads::Both, 4.8, 100),
        (Pads::Both, 3.1, 110),
    ] {
        for _ in 0..frames {
            for rig in [&mut preview, &mut live] {
                rig.input.sample.pitch = Angle::from_degrees(pitch);
                rig.run(1, pads);
            }
            assert_eq!(preview.session.predicted, live.session.control.issued());
            assert_eq!(preview.session.control.issued(), Current::ZERO);
            assert_eq!(preview.motor.calls.get(), 0);
        }
    }
    assert!(preview.session.predicted > Current::ZERO);

    // One clear frame permits the arm request, but cannot qualify a new mount.
    preview.run(1, Pads::Released);
    preview.arm();
    assert!(preview.session.is_armed());
    assert_eq!(preview.session.predicted, Current::ZERO);
    preview.run(100, Pads::Both);
    assert_eq!(preview.motor.calls.get(), 0);
    preview.run(60, Pads::Released);
    preview.run(90, Pads::Both);
    assert!(preview.session.is_driving());
}

#[test]
fn mount_requires_continuous_time_inside_both_level_tolerances() {
    for mode in [ArmedMode::Handtest, ArmedMode::Ride] {
        for direction in [-1., 1.] {
            for (pitch, roll) in [(4.8, 0.), (4., 0.), (0., 45.)] {
                let mut rig = Rig::default();
                match mode {
                    ArmedMode::Handtest => rig.arm(),
                    ArmedMode::Ride => rig.arm_ride(),
                }
                rig.run(60, Pads::Released);
                rig.input.sample.pitch = Angle::from_degrees(pitch * direction);
                rig.input.roll = Angle::from_degrees(roll * direction);
                rig.run(100, Pads::Both);
                assert_eq!(rig.motor.calls.get(), 0, "{mode:?} {pitch} {roll}");

                rig.input.sample.pitch = Angle::from_degrees(3.1 * direction);
                rig.input.roll = Angle::from_degrees(-7.93);
                rig.run(75, Pads::Both);
                rig.input.sample.pitch = Angle::from_degrees(4. * direction);
                rig.run(1, Pads::Both);
                rig.input.sample.pitch = Angle::from_degrees(3.1 * direction);
                rig.run(75, Pads::Both);
                assert_eq!(rig.motor.calls.get(), 0);
                rig.run(1, Pads::Both);
                assert_eq!(rig.motor.calls.get(), 1);
                assert_eq!(rig.motor.last.get(), Some(0.));
                rig.run(1, Pads::Both);
                assert!(rig.session.control.issued().as_amps() * direction > 0.);
            }
        }
    }
}

#[test]
fn handtest_requires_release_then_contact_and_disengages_cleanly_on_loss() {
    for direction in [-1., 1.] {
        let mut rig = Rig::default();
        rig.input.sample.pitch = Angle::from_radians(direction * 0.03);
        rig.arm();
        rig.run(60, Pads::Released);
        rig.run(70, Pads::Both);
        assert_eq!(rig.motor.calls.get(), 0);
        rig.run(20, Pads::Both);
        assert!(rig.motor.calls.get() > 0);
        assert!(rig.session.control.issued().as_amps() * direction > 0.);
        assert!(rig.motor.peak.get() <= 7.);
        rig.run(126, Pads::One);
        assert!(rig.session.is_armed() && !rig.session.is_driving());
        assert_eq!(rig.session.mode_code(), 1);
        assert_eq!(rig.motor.releases.get(), 1);
        let calls = rig.motor.calls.get();
        rig.run(160, Pads::Both);
        assert_eq!(rig.motor.calls.get(), calls);
    }
}

#[test]
fn handtest_uses_rolling_at_seven_degrees_and_one_meter_per_second_without_timeout() {
    let mut rig = Rig::default();
    rig.arm();
    rig.input.sample.pitch = Angle::from_degrees(7.);
    rig.input.sample.speed = Speed::ZERO;
    rig.run(55, Pads::Released);
    assert!(rig.session.is_armed() && !rig.session.is_driving());
    assert_eq!(rig.session.control.stage(), 2);
    rig.input.sample.pitch = Angle::from_radians(0.01);
    rig.run(85, Pads::Both);
    assert!(
        rig.session.is_armed() && rig.session.is_driving(),
        "mode={}, stage={}, pitch={:?}, speed={:?}",
        rig.session.mode_code(),
        rig.session.control.stage(),
        rig.input.sample.pitch,
        rig.input.sample.speed
    );
    assert_eq!(rig.session.mode_code(), 1);
    assert!(rig.motor.peak.get() <= HANDTEST_CURRENT.as_amps());
    rig.input.sample.speed = Speed::from_meters_per_second(1.0);
    rig.input.sample.pitch = Angle::from_degrees(7.);
    rig.run(1, Pads::Both);
    assert!(rig.session.is_armed() && rig.session.is_driving());
    rig.input.sample.speed = Speed::ZERO;

    rig.run(126, Pads::One);
    assert!(rig.session.is_armed() && !rig.session.is_driving());
    assert_eq!(rig.session.mode_code(), 1);
    assert_eq!(rig.motor.releases.get(), 1);

    let time = rig
        .input
        .acquired
        .wrapping_add(TickDuration::from_ticks(300_001));
    if let Some(reading) = rig.session.reading_mut() {
        reading.frame.acquired = time;
    }
    rig.session.watchdog_at(time, &rig.motor);
    assert!(rig.session.is_armed());
    assert_eq!(rig.session.mode_code(), 1);
    rig.session
        .packet(b"KEEL\x02\x03", time, &rig.motor)
        .unwrap();
    assert!(!rig.session.is_armed());
    assert_eq!(rig.session.mode_code(), 0);
}

#[test]
fn one_zone_or_interrupted_contact_never_engages() {
    let mut rig = Rig::default();
    rig.arm();
    rig.run(55, Pads::Released);
    for _ in 0..4 {
        rig.run(200, Pads::One);
        rig.run(74, Pads::Both);
    }
    assert_eq!(rig.motor.calls.get(), 0);
}

#[test]
fn handtest_keeps_ride_voltage_temperature_fault_and_pad_protection() {
    use vescpkg_rs::{
        FirmwareFault, FirmwareFaultId, InputVoltage, MosfetTemperature, MotorTemperature,
        Temperature, test_support::FirmwareTest,
    };

    let safe =
        || FirmwareTest::new().with_input_voltage(InputVoltage::new(Voltage::from_volts(59.8)));
    assert_handtest_input_safety_stop(
        &safe().with_input_voltage(InputVoltage::new(Voltage::from_volts(44.0))),
        2.4,
        2.4,
        7,
    );
    assert_handtest_input_safety_stop(
        &safe().with_temperatures(
            MosfetTemperature::new(Temperature::from_degrees_celsius(25.0)),
            MotorTemperature::new(Temperature::from_degrees_celsius(86.0)),
        ),
        2.4,
        2.4,
        7,
    );
    assert_handtest_input_safety_stop(
        &safe().with_temperatures(
            MosfetTemperature::new(Temperature::from_degrees_celsius(76.0)),
            MotorTemperature::new(Temperature::from_degrees_celsius(25.0)),
        ),
        2.4,
        2.4,
        7,
    );
    assert_handtest_input_safety_stop(
        &safe().with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet)),
        2.4,
        2.4,
        7,
    );
    assert_handtest_input_safety_stop(&safe(), 4.0, 2.4, 8);
}

fn assert_handtest_input_safety_stop(
    fw: &vescpkg_rs::test_support::FirmwareTest,
    adc1: f32,
    adc2: f32,
    expected_stage: u8,
) {
    fw.set_imu_ready(true);
    fw.set_analog_voltages(adc1, adc2);
    let package = fw.start_package::<Keel>().unwrap();
    fw.set_clock_ticks(20);
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    package
        .with_state_mut(|s| {
            s.control = ControlState::Driving {
                mode: ArmedMode::Handtest,
                command: Command {
                    time: SystemInstant::from_ticks(20),
                    issued: Current::ZERO,
                },
            }
        })
        .unwrap();
    fw.set_clock_ticks(40);
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    let state = package
        .with_state_mut(|s| {
            (
                s.is_armed(),
                s.is_driving(),
                s.mode_code(),
                s.control.stage(),
            )
        })
        .unwrap();
    assert_eq!(state, (true, false, 1, expected_stage));
    assert_eq!(fw.motor_release_count(), 1);
    assert!(package.stop());
}

#[test]
fn handtest_current_authorization_does_not_add_a_pad_gate() {
    for (drive, brake, expected) in [(20., 20., 7.), (4., 20., 4.), (20., 3., 3.)] {
        exercise_footpad(drive, brake, expected);
    }
}

fn exercise_footpad(drive: f32, brake: f32, expected: f32) {
    use vescpkg_rs::{
        DirectionalMotorCurrent, InputVoltage, MotorCurrentLimit, test_support::FirmwareTest,
    };
    let fw = FirmwareTest::new()
        .with_motor_current_limits(
            MotorCurrentLimit::new(Current::from_amps(drive)),
            MotorCurrentLimit::new(Current::from_amps(brake)),
        )
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(59.8)))
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::ZERO));
    fw.set_imu_ready(true);
    let package = fw.start_package::<Keel>().unwrap();
    package.app_data::<Panel>(b"KEEL\x02\x03").unwrap();
    let mut worker = Worker::default();
    let mut ticks = 0;
    let mut simulate = |a, b, n| {
        fw.set_analog_voltages(a, b);
        for _ in 0..n {
            ticks += 20;
            fw.set_clock_ticks(ticks);
            package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
            let time = SystemInstant::from_ticks(ticks);
            let job = package
                .with_state_mut(|s| worker.take(s, time, &fw.motor()))
                .unwrap()
                .unwrap();
            let decision = worker.solve(&job, time);
            package
                .with_state_mut(|s| {
                    s.finish(
                        &job,
                        decision,
                        time.wrapping_add(TickDuration::from_ticks(2)),
                        VescSeconds::from_seconds(0.0002),
                        Diagnostics::default(),
                        &fw.motor(),
                    );
                })
                .unwrap();
        }
    };
    for (a, b, direction) in [(2.4, 0., 1.), (0., 2.4, -1.)] {
        fw.set_imu_attitude(
            Angle::from_degrees(0.),
            Angle::from_degrees(-direction),
            Angle::from_degrees(0.),
        );
        simulate(0., 0., 3);
        let status = package.app_data::<Panel>(b"KEEL\x02\x00").unwrap();
        let mut select = *b"KEEL\x02\x04\0\0\0\0";
        select[6..].copy_from_slice(&status.reply().unwrap()[8..12]);
        let selected = package.app_data::<Panel>(&select).unwrap();
        assert_eq!(&selected.reply().unwrap()[5..8], &[1, 1, 1]);
        let issued = fw.current_command_count();
        let releases = fw.motor_release_count();
        simulate(0., 0., 55);
        simulate(a, b, 100);
        assert_eq!(fw.current_command_count(), issued);
        simulate(2.4, 2.4, 90);
        assert!(fw.current_command_count() > issued);
        fw.set_imu_attitude(
            Angle::from_degrees(0.),
            Angle::from_degrees(-5. * direction),
            Angle::from_degrees(0.),
        );
        simulate(2.4, 2.4, 40);
        let issued = fw.commanded_current().current().as_amps();
        assert!((issued.abs() - expected).abs() < 1e-4);
        assert!(issued.abs() <= HANDTEST_CURRENT.as_amps());
        simulate(a, b, 1);
        assert_eq!(fw.motor_release_count(), releases);
        assert!(package.with_state_mut(|s| s.is_driving()).unwrap());
        package.app_data::<Panel>(b"KEEL\x02\x03").unwrap();
    }
    assert!(package.stop());
    assert_eq!(fw.current_command_count(), fw.reset_timeout_count());
}

#[test]
fn arming_needs_a_fresh_board_reply_and_cannot_restart_an_active_session() {
    let mut rig = Rig::default();
    let t = rig.input.acquired.wrapping_add(TickDuration::from_ticks(5));
    let mut request = *b"KEEL\x02\x04\0\0\0\0";
    request[6..].copy_from_slice(&t.as_ticks().to_le_bytes());
    assert_eq!(rig.session.packet(&request, t, &rig.motor).unwrap()[5], 0);
    rig.run(400, Pads::Released);
    assert_eq!(
        rig.session
            .packet(&request, rig.input.acquired, &rig.motor)
            .unwrap()[5],
        0
    );
    rig.arm();
    rig.run(55, Pads::Released);
    rig.run(80, Pads::Both);
    rig.arm();
    assert!(rig.session.is_armed());
    assert_eq!(rig.session.mode_code(), 1);
    rig.run(1, Pads::One);
    assert!(rig.session.is_armed() && rig.session.is_driving());
    assert_eq!(rig.session.mode_code(), 1);
}

#[test]
fn handtest_output_authorization_matches_ride_with_seven_amp_limit() {
    let mut rig = Rig::default();
    for mode in [ArmedMode::Handtest, ArmedMode::Ride] {
        let mut job = Job {
            frame: rig.input,
            generation: 0,
            count: 0,
            mode: Some(mode),
            settings: rig.session.settings,
            margin: Ratio::FULL,
            speed: Speed::ZERO,
            duty: SignedRatio::ZERO,
            motor_temp: Temperature::from_degrees_celsius(25.),
            fet_temp: Temperature::from_degrees_celsius(25.),
        };
        job.frame.pads = Pads::One;
        job.frame.protection = Protection::Available(Bounds::try_symmetric(10.).unwrap());
        rig.session.control = ControlState::Driving {
            mode,
            command: Command {
                time: SystemInstant::from_ticks(0),
                issued: Current::from_amps(1.),
            },
        };
        let JobAccess::Active(active) = rig.session.job_access(&job) else {
            panic!("expected armed job")
        };
        let limit = match mode {
            ArmedMode::Handtest => 7.,
            ArmedMode::Ride => 10.,
        };
        for amps in [
            f32::NEG_INFINITY,
            -11.,
            -10.,
            -8.,
            -7.,
            0.,
            7.,
            8.,
            10.,
            11.,
            f32::INFINITY,
            f32::NAN,
        ] {
            let actual = active
                .authorize(Current::from_amps(amps))
                .map(|current| current.current().as_amps().to_bits());
            let expected = (-limit..=limit)
                .contains(&amps)
                .then(|| amps.to_bits())
                .ok_or(Stop::Limit(
                    if mode == ArmedMode::Handtest && amps.is_finite() && amps.abs() <= 10. {
                        keel_core::lifecycle::RollingLimit::HandtestCurrent
                    } else {
                        keel_core::lifecycle::RollingLimit::RequestedCurrent
                    },
                ));
            assert_eq!(actual, expected);
        }
        job.frame.protection = Protection::Unloaded;
        let JobAccess::Active(active) = rig.session.job_access(&job) else {
            panic!("expected armed job")
        };
        assert!(active.authorize(Current::ZERO).is_ok());
        assert!(active.authorize(Current::from_amps(1.)).is_err());
        assert!(matches!(
            Session::default().job_access(&job),
            JobAccess::Obsolete
        ));
        job.generation += 1;
        assert!(matches!(rig.session.job_access(&job), JobAccess::Obsolete));
        job.generation -= 1;
        job.mode = None;
        assert!(matches!(rig.session.job_access(&job), JobAccess::Obsolete));
        job.mode = Some(match mode {
            ArmedMode::Handtest => ArmedMode::Ride,
            ArmedMode::Ride => ArmedMode::Handtest,
        });
        assert!(matches!(rig.session.job_access(&job), JobAccess::Obsolete));
    }
}

#[test]
fn old_panel_requests_cannot_arm_the_higher_limit() {
    let mut rig = Rig::default();
    let t = rig.input.acquired.wrapping_add(TickDuration::from_ticks(5));
    for op in [1, 2] {
        rig.session.packet(b"KEEL\x02\x00", t, &rig.motor).unwrap();
        let mut request = *b"KEEL\x02\x00\0\0\0\0";
        request[5] = op;
        request[6..].copy_from_slice(&t.as_ticks().to_le_bytes());
        assert!(rig.session.packet(&request, t, &rig.motor).is_none());
        assert!(!rig.session.is_armed());
    }
}

#[test]
fn handtest_rebuild_and_stop_preserve_custom_board_params() {
    let mut rig = Rig::default();
    let mut request = [0; 56];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    let fields = [
        0.1325_f32,
        0.4,
        80.5 * 0.453_592_37,
        0.06,
        0.,
        55.,
        35.,
        22.,
        6.,
        45.,
        63.,
    ];
    for (i, value) in fields.into_iter().enumerate() {
        request[8 + i * 4..12 + i * 4].copy_from_slice(&value.to_le_bytes());
    }
    request[52..54].copy_from_slice(&15_u16.to_le_bytes());
    assert_eq!(
        rig.session
            .packet(&request, rig.input.acquired, &rig.motor)
            .unwrap()[6],
        1
    );
    let params = rig.session.settings.board();
    assert!((params.kt_nm_per_a() - 0.4).abs() < 1e-6);
    let mut custom = Handtest::with_params(params);
    let mut standard = Handtest::default();
    let mut frame = rig.input;
    frame.sample.pitch = Angle::from_radians(0.001);
    frame.protection = Protection::Available(Bounds::try_symmetric(7.).unwrap());
    let mut custom_current = 0.;
    let mut standard_current = 0.;
    for _ in 0..20 {
        custom_current = match custom.preview(frame) {
            Decision::Request(amps) => amps.as_amps(),
            other => panic!("configured Handtest preview failed: {other:?}"),
        };
        standard_current = match standard.preview(frame) {
            Decision::Request(amps) => amps.as_amps(),
            other => panic!("default Handtest preview failed: {other:?}"),
        };
    }
    assert!(
        (custom_current / standard_current - 0.62775 / 0.4).abs() < 0.02,
        "custom={custom_current}, standard={standard_current}"
    );

    frame.protection = Protection::Blocked(keel_core::lifecycle::RollingLimit::Invalid);
    assert_eq!(custom.preview(frame), Decision::Waiting);
    assert_eq!(standard.preview(frame), Decision::Waiting);
    frame.protection = Protection::Available(Bounds::try_symmetric(7.).unwrap());
    let (mut after_invalid, mut after_invalid_standard) = (0., 0.);
    for _ in 0..20 {
        after_invalid = match custom.preview(frame) {
            Decision::Request(amps) => amps.as_amps(),
            other => panic!("configured Handtest did not recover after invalid preview: {other:?}"),
        };
        after_invalid_standard = match standard.preview(frame) {
            Decision::Request(amps) => amps.as_amps(),
            other => panic!("default Handtest did not recover after invalid preview: {other:?}"),
        };
    }
    assert!((after_invalid / after_invalid_standard - 0.62775 / 0.4).abs() < 0.02);

    frame.acquired = frame.acquired.wrapping_add(TickDuration::from_ticks(20));
    assert!(matches!(
        custom.tick(
            frame,
            frame.acquired.wrapping_add(TickDuration::from_ticks(50)),
            Current::ZERO,
        ),
        Decision::Stopped(Stop::Timing)
    ));
    frame.acquired = frame.acquired.wrapping_add(TickDuration::from_ticks(20));
    assert!(matches!(
        standard.tick(
            frame,
            frame.acquired.wrapping_add(TickDuration::from_ticks(50)),
            Current::ZERO,
        ),
        Decision::Stopped(Stop::Timing)
    ));
    let (mut after_stop, mut after_stop_standard) = (0., 0.);
    for _ in 0..20 {
        after_stop = match custom.preview(frame) {
            Decision::Request(amps) => amps.as_amps(),
            other => panic!("configured Handtest did not recover after stop: {other:?}"),
        };
        after_stop_standard = match standard.preview(frame) {
            Decision::Request(amps) => amps.as_amps(),
            other => panic!("default Handtest did not recover after stop: {other:?}"),
        };
    }
    assert!((after_stop / after_stop_standard - 0.62775 / 0.4).abs() < 0.02);
}
