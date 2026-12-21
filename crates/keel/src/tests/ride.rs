use super::*;

#[test]
fn boot_in_place_initializes_armed_ride_state() {
    use alloc::boxed::Box;
    use vescpkg_rs::pin_init::PtrPinWith;

    let session = *core::pin::Pin::into_inner(
        Box::pin_with(Session::boot_in_place()).expect("infallible initializer"),
    );
    assert!(session.is_armed());
    assert!(session.is_ride());
    assert_eq!(session.control.stage(), 1);
    assert_eq!(session.settings, settings::KeelSettings::DEFAULT);
    assert_eq!(
        session.settings.resistance_ohm().to_bits(),
        0.05_f32.to_bits()
    );
}

#[test]
fn ride_attitude_stays_level_through_a_banked_carve() {
    let mut rig = Rig::engaged();
    rig.arm_ride();
    rig.session.attitude = vescpkg_rs::CentripetalAttitude::default();

    let bank = 25_f32.to_radians();
    let half = bank / 2.;
    let q = [half.cos(), half.sin(), 0., 0.];
    let speed = 6.;
    let yaw_rate = 9.81 * bank.tan() / speed;
    for _ in 0..1000 {
        let current = rig.session.attitude.quaternion();
        let u = [
            2. * (current[1] * current[3] - current[0] * current[2]),
            2. * (current[0] * current[1] + current[2] * current[3]),
            1. - 2. * (current[1] * current[1] + current[2] * current[2]),
        ];
        let yz = (u[1] * u[1] + u[2] * u[2]).sqrt();
        let gyro = [0., yaw_rate * u[1] / yz, yaw_rate * u[2] / yz];
        let lateral = [0., u[2] / yz, -u[1] / yz];
        let accel = core::array::from_fn(|i| u[i] + speed * yaw_rate / 9.81 * lateral[i]);
        let ok = rig.session.attitude.update(gyro, accel, speed, 0.002, q);
        assert!(ok);
        let attitude = &rig.session.attitude;
        rig.input.sample.pitch = Angle::from_radians(attitude.pitch_rad());
        rig.input.sample.rate =
            AngularVelocity::from_radians_per_second(attitude.pitch_rate_rad_s(gyro));
        rig.input.sample.speed = Speed::from_meters_per_second(speed);
        rig.input.sample.dt = VescSeconds::from_seconds(0.002);
        rig.input.vertical =
            Acceleration::from_meters_per_second_squared(attitude.vertical_mps2(accel));
        rig.input.roll = Angle::from_radians(attitude.roll_rad());
        rig.input.protection = Protection::Available(Bounds::try_symmetric(55.).unwrap());
        rig.run(1, Pads::Both);
    }

    assert!(
        rig.session.attitude.pitch_rad().to_degrees().abs() < 0.15,
        "pitch={}",
        rig.session.attitude.pitch_rad().to_degrees()
    );
    assert!(rig.session.diagnostics.equilibrium.as_amps().abs() < 0.5);
    assert!(rig.session.control.issued().abs() < Current::from_amps(1.5));
}

#[test]
fn ride_stop_before_first_command_resets_rolling_proposals() {
    let mut rig = Rig::default();
    let mut worker = Worker::default();
    rig.session.control = ControlState::waiting(ArmedMode::Ride);
    let mut frame = rig.input;
    let mut decision = Decision::Waiting;
    for _ in 0..55 {
        frame.acquired = frame.acquired.wrapping_add(TickDuration::from_ticks(20));
        decision = worker.solve(
            &Job {
                frame,
                generation: rig.session.generation,
                count: 0,
                mode: Some(ArmedMode::Ride),
                settings: rig.session.settings,
                margin: Ratio::FULL,
                speed: frame.sample.speed,
                duty: SignedRatio::ZERO,
                motor_temp: Temperature::from_degrees_celsius(25.),
                fet_temp: Temperature::from_degrees_celsius(25.),
            },
            frame.acquired,
        );
    }
    frame.pads = Pads::Both;
    for _ in 0..100 {
        frame.acquired = frame.acquired.wrapping_add(TickDuration::from_ticks(20));
        decision = worker.solve(
            &Job {
                frame,
                generation: rig.session.generation,
                count: 0,
                mode: Some(ArmedMode::Ride),
                settings: rig.session.settings,
                margin: Ratio::FULL,
                speed: frame.sample.speed,
                duty: SignedRatio::ZERO,
                motor_temp: Temperature::from_degrees_celsius(25.),
                fet_temp: Temperature::from_degrees_celsius(25.),
            },
            frame.acquired,
        );
        if matches!(decision, Decision::Request(_)) {
            break;
        }
    }
    assert!(matches!(decision, Decision::Request(_)));
    assert!(!rig.session.is_driving());

    rig.session.lifecycle_stop(Stop::Contact, &rig.motor);
    frame.acquired = frame.acquired.wrapping_add(TickDuration::from_ticks(20));
    let after_stop = worker.solve(
        &Job {
            frame,
            generation: rig.session.generation,
            count: 0,
            mode: Some(ArmedMode::Ride),
            settings: rig.session.settings,
            margin: Ratio::FULL,
            speed: frame.sample.speed,
            duty: SignedRatio::ZERO,
            motor_temp: Temperature::from_degrees_celsius(25.),
            fet_temp: Temperature::from_degrees_celsius(25.),
        },
        frame.acquired,
    );
    assert!(!matches!(after_stop, Decision::Request(_)));
    assert_eq!(worker.generation, rig.session.generation);
    assert_eq!(rig.motor.calls.get(), 0);
}

#[test]
fn ride_arm_uses_fresh_challenge_and_reports_mode_two() {
    let mut rig = Rig::default();
    let t = rig.input.acquired.wrapping_add(TickDuration::from_ticks(5));
    let status = rig.session.packet(b"KEEL\x02\x00", t, &rig.motor).unwrap();
    let mut req = *b"KEEL\x02\x09\0\0\0\0";
    req[6..10].copy_from_slice(&status[8..12]);
    let reply = rig.session.packet(&req, t, &rig.motor).unwrap();
    assert_eq!(&reply[..8], b"KEEL\x02\x01\x02\x01");
    assert!(rig.session.is_armed());
    assert_eq!(rig.session.packet(&req, t, &rig.motor).unwrap()[5], 0);
}

#[test]
fn rolling_mode_accepts_speed_above_handtest_cutoff_and_one_zone_carve() {
    let mut rig = Rig::default();
    let t = rig.input.acquired.wrapping_add(TickDuration::from_ticks(5));
    let status = rig.session.packet(b"KEEL\x02\x00", t, &rig.motor).unwrap();
    let mut req = *b"KEEL\x02\x09\0\0\0\0";
    req[6..10].copy_from_slice(&status[8..12]);
    rig.session.packet(&req, t, &rig.motor).unwrap();
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    assert!(rig.session.is_armed());
    rig.input.sample.speed = Speed::from_meters_per_second(1.2);
    rig.run(1, Pads::One);
    assert!(
        rig.session.is_armed(),
        "rolling ride must not use handtest speed or both-pad vetoes"
    );
    assert_eq!(rig.session.mode_code(), 2);
}

#[test]
fn ride_stays_engaged_through_cruise_carving_and_slow_heel_lift() {
    let mut rig = Rig::default();
    rig.arm_ride();
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    assert!(rig.session.is_driving());

    rig.input.sample.speed = Speed::from_meters_per_second(0.9);
    rig.run(1, Pads::Both);
    assert!(rig.session.is_driving());
    assert!(rig.session.control.issued().abs() > Current::from_amps(7.));
    rig.run(15_050, Pads::Both);
    assert!(
        rig.session.is_armed() && rig.session.is_driving(),
        "Ride has no 30 s timeout"
    );

    rig.run(1, Pads::One);
    assert!(
        rig.session.is_driving(),
        "one-pad carve above heel-lift speed must continue"
    );
    rig.input.sample.speed = Speed::from_meters_per_second(0.1);
    rig.run(126, Pads::One);
    assert_eq!(rig.session.control.stage(), 8);
    assert!(!rig.session.is_driving());
    assert!(rig.session.is_armed() && rig.session.is_ride());
    assert_eq!(rig.motor.releases.get(), 1);
}

#[test]
fn ride_warning_margin_pushes_back_and_diagnostics_remain_finite() {
    let mut rig = Rig::default();
    rig.arm_ride();
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    rig.input.sample.speed = Speed::from_meters_per_second(1.);
    rig.run(1, Pads::Both);
    for _ in 0..80 {
        rig.input.acquired = rig
            .input
            .acquired
            .wrapping_add(TickDuration::from_ticks(20));
        rig.input.pads = Pads::Both;
        let now = rig.input.acquired;
        rig.session.publish(
            Reading {
                frame: rig.input,
                adc: [Voltage::ZERO; 2],
                volts: Voltage::from_volts(59.),
                erpm: Rpm::ZERO,
                margin: Ratio::ZERO,
                brake_margin: brake_margin_for(Ratio::ZERO),
                duty: SignedRatio::from_ratio_const(0.85),
                motor_temp: Temperature::from_degrees_celsius(25.),
                fet_temp: Temperature::from_degrees_celsius(26.),
                drive_current_limit: Current::ZERO,
                firmware_fault: vescpkg_rs::FirmwareFault::None,
                config_generation: rig.session.generation,
            },
            now,
            &rig.motor,
        );
        let job = rig.worker.take(&mut rig.session, now, &rig.motor).unwrap();
        let result = rig.worker.solve(&job, now);
        let diagnostics = rig.worker.diagnostics(&job);
        rig.session.finish(
            &job,
            result,
            now.wrapping_add(TickDuration::from_ticks(4)),
            VescSeconds::from_seconds(0.0003),
            diagnostics,
            &rig.motor,
        );
    }
    assert!(rig.session.is_armed());
    assert!(rig.session.diagnostics.pushback.as_degrees().abs() > f32::EPSILON);
    let reply = rig
        .session
        .packet(
            b"KEEL\x02\x0c",
            rig.input.acquired.wrapping_add(TickDuration::from_ticks(5)),
            &rig.motor,
        )
        .unwrap();
    assert_eq!(&reply[6..8], &[2, 4]);
    let values: [f32; 9] = core::array::from_fn(|i| {
        f32::from_le_bytes(reply[12 + i * 4..16 + i * 4].try_into().unwrap())
    });
    assert!(values[0].abs() > f32::EPSILON);
    assert!(values[3].abs() > f32::EPSILON);
    assert!(values[4].abs() <= f32::EPSILON);
    assert!(values[..8].iter().all(|v| v.is_finite()));
}

#[test]
fn ride_fault_stops_release_the_motor() {
    for fault in 0..3 {
        let mut rig = Rig::default();
        rig.arm_ride();
        rig.run(55, Pads::Released);
        rig.run(85, Pads::Both);
        assert!(rig.session.is_driving());
        match fault {
            0 => {
                rig.input.sample.pitch = Angle::from_radians(0.28);
                rig.run(1, Pads::Both);
                assert_eq!(rig.session.control.stage(), 9);
            }
            1 => {
                rig.input.protection =
                    Protection::Blocked(keel_core::lifecycle::RollingLimit::Invalid);
                rig.run(1, Pads::Both);
                assert_eq!(rig.session.control.stage(), 7);
            }
            _ => {
                let t = rig
                    .input
                    .acquired
                    .wrapping_add(TickDuration::from_ticks(101));
                rig.session.watchdog_at(t, &rig.motor);
                assert_eq!(rig.session.control.stage(), 5);
            }
        }
        assert!(!rig.session.is_driving());
        assert!(rig.session.is_armed() && rig.session.is_ride());
        assert_eq!(rig.motor.releases.get(), 1);
    }
}

fn ride_step(rig: &mut Rig, pads: Pads, protection: Protection) {
    rig.input.acquired = rig
        .input
        .acquired
        .wrapping_add(TickDuration::from_ticks(20));
    rig.input.pads = pads;
    rig.input.protection = protection;
    let time = rig.input.acquired;
    rig.session.publish(
        Reading {
            frame: rig.input,
            adc: [Voltage::ZERO; 2],
            volts: Voltage::from_volts(59.),
            erpm: Rpm::ZERO,
            margin: Ratio::FULL,
            brake_margin: brake_margin_for(Ratio::FULL),
            duty: SignedRatio::ZERO,
            motor_temp: Temperature::from_degrees_celsius(25.),
            fet_temp: Temperature::from_degrees_celsius(25.),
            drive_current_limit: Current::ZERO,
            firmware_fault: vescpkg_rs::FirmwareFault::None,
            config_generation: rig.session.generation,
        },
        time,
        &rig.motor,
    );
    let Some(job) = rig.worker.take(&mut rig.session, time, &rig.motor) else {
        return;
    };
    let result = rig.worker.solve(&job, time);
    rig.session.finish(
        &job,
        result,
        time.wrapping_add(TickDuration::from_ticks(4)),
        VescSeconds::from_seconds(0.0003),
        Diagnostics::default(),
        &rig.motor,
    );
}

#[test]
fn armed_modes_tolerate_brief_unloaded_and_stop_on_sustained_freefall() {
    for ride in [false, true] {
        let mut rig = Rig::default();
        if ride {
            rig.arm_ride();
        } else {
            rig.arm();
        }
        rig.run(55, Pads::Released);
        rig.run(85, Pads::Both);
        assert!(rig.session.is_driving());
        for _ in 0..25 {
            ride_step(&mut rig, Pads::Both, Protection::Unloaded);
        }
        assert!(rig.session.is_armed() && rig.session.is_driving());
        assert_eq!(
            rig.session.control.issued().as_amps().to_bits(),
            0.0_f32.to_bits()
        );
        for _ in 0..51 {
            ride_step(&mut rig, Pads::Both, Protection::Unloaded);
        }
        assert_eq!(rig.session.control.stage(), 7);
        assert!(!rig.session.is_driving());
        assert!(rig.session.is_armed());
        assert_eq!(rig.session.is_ride(), ride);
        assert_eq!(rig.motor.releases.get(), 1);
    }
}

#[test]
fn ride_treats_indeterminate_pads_as_absent_at_speed() {
    let mut rig = Rig::default();
    rig.arm_ride();
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    rig.input.sample.speed = Speed::from_meters_per_second(2.);
    rig.run(1, Pads::Both);
    for _ in 0..126 {
        ride_step(
            &mut rig,
            Pads::Indeterminate,
            Protection::Available(Bounds::try_symmetric(55.).unwrap()),
        );
    }
    assert_eq!(rig.session.control.stage(), 8);
    assert!(!rig.session.is_driving());
    assert!(rig.session.is_armed() && rig.session.is_ride());
    assert_eq!(rig.motor.releases.get(), 1);
}

#[test]
fn ride_boots_armed_never_auto_disarms_and_remounts_after_dismount() {
    let mut rig = Rig {
        session: Session::new().unwrap(),
        ..Rig::default()
    };
    rig.worker = Worker::default();
    rig.input.acquired = SystemInstant::from_ticks(300_001);
    rig.input.protection = Protection::Available(Bounds::try_symmetric(55.).unwrap());
    assert!(rig.session.is_armed() && rig.session.is_ride() && !rig.session.is_driving());
    rig.session
        .watchdog_at(SystemInstant::from_ticks(300_001), &rig.motor);
    assert!(rig.session.is_armed() && rig.session.is_ride());
    // A held pad at startup cannot satisfy the released then both-pad mount sequence.
    rig.run(160, Pads::Both);
    assert!(!rig.session.is_driving());
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    assert!(rig.session.is_driving());
    rig.input.sample.speed = Speed::from_meters_per_second(0.1);
    rig.run(126, Pads::One);
    assert_eq!(rig.session.control.stage(), 8);
    assert!(!rig.session.is_driving());
    assert_eq!(rig.motor.releases.get(), 1);
    assert!(rig.session.is_armed() && rig.session.is_ride());
    assert!(rig.session.trace.frozen());
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    assert!(rig.session.is_driving());
    assert!(rig.session.is_armed() && rig.session.is_ride());
}
