use super::*;

#[test]
fn passive_timing_separates_sensor_interval_from_worker_latency() {
    let mut rig = Rig::default();
    let target = rig.input.acquired;
    let status = rig
        .session
        .packet(b"KEEL\x02\x00", target, &rig.motor)
        .unwrap();
    // A late callback followed by an early one. Both sensor intervals are 2 ms.
    rig.input.acquired = target.wrapping_add(TickDuration::from_ticks(3));
    rig.run(1, Pads::Released);
    rig.input.acquired = rig.input.acquired.wrapping_sub(TickDuration::from_ticks(3));
    rig.run(1, Pads::Released);
    let bytes = rig
        .session
        .packet(b"KEEL\x02\x05", rig.input.acquired, &rig.motor)
        .unwrap();
    let word = |i: usize| u32::from_le_bytes(bytes[i..i + 4].try_into().unwrap());
    assert_eq!(&bytes[..8], b"KEEL\x02\x05\0\0");
    assert_eq!(word(12), 23);
    assert_eq!(word(16), 300);
    assert_eq!(word(20), 2);
    assert_eq!(word(28), 4);
    assert_eq!(word(32), 0);
    assert_eq!(word(60), 2000);
    assert_eq!(
        rig.session.challenge_token(),
        Some(SystemInstant::from_ticks(u32::from_le_bytes(
            status[8..12].try_into().unwrap()
        )))
    );
    assert_eq!(rig.motor.calls.get(), 0);
}

#[test]
fn ready_timing_stop_survives_disarm_until_next_session() {
    for expected in [1, 3, 6] {
        let mut rig = Rig::default();
        rig.arm();
        rig.run(60, Pads::Released);
        assert_eq!(rig.session.control.stage(), 2);
        match expected {
            1 => {
                rig.input.acquired = rig
                    .input
                    .acquired
                    .wrapping_add(TickDuration::from_ticks(11));
            }
            3 => rig
                .session
                .set_sample_count_for_test(rig.session.sample_count().wrapping_add(1)),
            // Move the next callback to 400 us after the last one.
            _ => {
                rig.input.acquired = rig
                    .input
                    .acquired
                    .wrapping_sub(TickDuration::from_ticks(16));
            }
        }
        rig.run(1, Pads::Released);
        assert!(!rig.session.is_driving());
        assert!(rig.session.is_armed());
        assert_eq!(rig.session.mode_code(), 1);
        let time = rig.input.acquired;
        rig.session
            .packet(b"KEEL\x02\x03", time, &rig.motor)
            .unwrap();
        let report = rig
            .session
            .packet(b"KEEL\x02\x05", time, &rig.motor)
            .unwrap();
        assert_eq!(report[7], expected);
        rig.run(3, Pads::Released);
        rig.arm();
        let report = rig
            .session
            .packet(
                b"KEEL\x02\x05",
                rig.input.acquired.wrapping_add(TickDuration::from_ticks(6)),
                &rig.motor,
            )
            .unwrap();
        assert_eq!(&report[6..8], &[1, 0]);
        assert_eq!(rig.motor.calls.get(), 0);
    }
}

#[test]
fn callback_jitter_is_reported_without_interrupting_the_handtest() {
    let mut rig = Rig::default();
    rig.arm();
    rig.run(60, Pads::Released);
    rig.input.sample.dt = VescSeconds::from_seconds(0.001_688);
    rig.run(1, Pads::Released);
    assert_eq!(rig.session.control.stage(), 2);
    assert_eq!(rig.motor.calls.get(), 0);
    rig.input.sample.dt = VescSeconds::from_seconds(0.002);
    rig.run(75, Pads::Both);
    assert_eq!(rig.motor.calls.get(), 0);
    rig.run(5, Pads::Both);
    let before = rig.motor.calls.get();
    assert!(before > 0);
    rig.input.sample.dt = VescSeconds::from_seconds(0.0016);
    rig.run(1, Pads::Both);
    assert_eq!(rig.motor.calls.get(), before + 1);
    let report = rig
        .session
        .packet(
            b"KEEL\x02\x05",
            rig.input.acquired.wrapping_add(TickDuration::from_ticks(5)),
            &rig.motor,
        )
        .unwrap();
    assert_eq!(&report[6..8], &[1, 0]);
    assert_eq!(u32::from_le_bytes(report[20..24].try_into().unwrap()), 2);
    rig.run(1, Pads::One);
    assert_eq!(rig.motor.releases.get(), 0);
    assert!(rig.session.is_armed() && rig.session.is_driving());
    assert_eq!(rig.session.mode_code(), 1);
}

#[test]
fn status_pairs_both_angles_with_acquisition_across_clock_wrap() {
    let mut rig = Rig::default();
    rig.input.acquired = SystemInstant::from_ticks(u32::MAX - 22);
    for (pitch, roll) in [(-0.01_f32, 0.04_f32), (0.012, -0.04)] {
        rig.input.sample.pitch = Angle::from_radians(pitch);
        rig.input.roll = Angle::from_radians(roll);
        rig.run(1, Pads::Released);
        let acquired = rig.input.acquired;
        let reply = acquired.wrapping_add(TickDuration::from_ticks(5));
        let packet = rig
            .session
            .packet(b"KEEL\x02\x00", reply, &rig.motor)
            .unwrap();
        let bytes = packet.as_slice();
        assert_eq!(bytes.len(), 64);
        let word = |i: usize| u32::from_le_bytes(bytes[i..i + 4].try_into().unwrap());
        assert_eq!(word(8), reply.as_ticks());
        assert_eq!(word(32), (-rig.input.sample.pitch).as_degrees().to_bits());
        assert_eq!(word(56), rig.input.roll.as_degrees().to_bits());
        assert_eq!(word(60), acquired.as_ticks());
        assert_eq!(rig.motor.calls.get(), 0);
    }
}

#[test]
fn hard_stops_revoke_output_and_invalidate_in_flight_decisions() {
    for cause in 0..8 {
        let mut rig = Rig::engaged();
        let s = &mut rig.session;
        let t = rig.input.acquired.wrapping_add(TickDuration::from_ticks(5));
        let old = Job {
            frame: rig.input,
            generation: s.generation,
            count: s.sample_count(),
            mode: s.armed_mode(),
            settings: s.settings,
            margin: Ratio::FULL,
            speed: rig.input.sample.speed,
            duty: SignedRatio::ZERO,
            motor_temp: Temperature::from_degrees_celsius(25.),
            fet_temp: Temperature::from_degrees_celsius(25.),
        };
        match cause {
            0 => s.watchdog_at(t.wrapping_add(TickDuration::from_ticks(101)), &rig.motor),
            1 => {
                s.packet(b"KEEL\x02\x03", t, &rig.motor).unwrap();
            }
            2 => {
                rig.input.protection =
                    Protection::Blocked(keel_core::lifecycle::RollingLimit::Invalid);
                rig.run(1, Pads::Both);
            }
            3 => {
                rig.input.sample.pitch = Angle::from_radians(f32::NAN);
                rig.run(1, Pads::Both);
            }
            4 => {
                rig.input.sample.rate = AngularVelocity::from_radians_per_second(13.);
                rig.run(1, Pads::Both);
            }
            5 => {
                rig.motor.fail.set(true);
                rig.run(1, Pads::Both);
            }
            6 | 7 => {
                s.lifecycle_stop(Stop::Timing, &rig.motor);
            }
            _ => unreachable!(),
        }
        assert_eq!(rig.motor.releases.get(), 1, "cause={cause}");
        let before = rig.motor.calls.get();
        rig.session.finish(
            &old,
            Decision::Request(Current::from_amps(1.)),
            t,
            VescSeconds::from_seconds(0.0001),
            Diagnostics::default(),
            &rig.motor,
        );
        assert_eq!(rig.motor.calls.get(), before);
        assert!(!rig.session.is_driving());
        assert_eq!(rig.session.is_armed(), cause != 1);
        assert_eq!(rig.session.mode_code(), u8::from(cause != 1));
    }
}

#[test]
fn stale_or_superseded_solver_output_cannot_reach_the_motor() {
    for superseded in [true, false] {
        let mut rig = Rig::engaged();
        let now = rig.input.acquired;
        let job = Job {
            frame: rig.input,
            generation: rig.session.generation,
            count: rig.session.sample_count(),
            mode: rig.session.armed_mode(),
            settings: rig.session.settings,
            margin: Ratio::FULL,
            speed: rig.input.sample.speed,
            duty: SignedRatio::ZERO,
            motor_temp: Temperature::from_degrees_celsius(25.),
            fet_temp: Temperature::from_degrees_celsius(25.),
        };
        let issued = rig.motor.calls.get();
        if superseded {
            rig.session
                .set_sample_count_for_test(rig.session.sample_count().wrapping_add(1));
        }
        let (delay_ticks, elapsed) = if superseded {
            (
                TickDuration::from_ticks(5),
                VescSeconds::from_seconds(0.0005),
            )
        } else {
            (
                TickDuration::from_ticks(16),
                VescSeconds::from_seconds(0.0016),
            )
        };
        for _ in 0..3 {
            rig.session.finish(
                &job,
                Decision::Request(Current::from_amps(1.)),
                now.wrapping_add(delay_ticks),
                elapsed,
                Diagnostics::default(),
                &rig.motor,
            );
        }
        assert_eq!(rig.motor.calls.get(), issued);
        assert_eq!(
            rig.motor.releases.get(),
            1,
            "superseded={superseded}, late_faults={}",
            rig.session.late_timing_faults
        );
        assert!(rig.session.is_armed());
        assert_eq!(rig.session.mode_code(), 1);
        assert!(!rig.session.is_driving());
        let report = rig
            .session
            .packet(b"KEEL\x02\x05", now.wrapping_add(delay_ticks), &rig.motor)
            .unwrap();
        assert_eq!(report[7], if superseded { 4 } else { 5 });
    }
}

#[test]
fn ride_tolerates_single_transient_timing_glitch_and_stops_on_sustained_loss() {
    let mut rig = Rig::engaged();
    rig.session.control = ControlState::Driving {
        mode: ArmedMode::Ride,
        command: rig.session.control.command().unwrap(),
    };
    let t = rig
        .input
        .acquired
        .wrapping_add(TickDuration::from_ticks(20));
    let reading = Reading {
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
    };
    rig.session.publish(reading, t, &rig.motor);
    rig.session.publish(reading, t, &rig.motor);
    let _job = rig.worker.take(&mut rig.session, t, &rig.motor).unwrap();
    assert_eq!(rig.session.transient_timing_faults, 1);
    assert!(rig.session.is_armed() && rig.session.is_driving());
    assert!(rig.session.control.issued().abs() > Current::ZERO);
    let calls = rig.motor.calls.get();
    let mut time = t;
    for expected_faults in [2, 3] {
        time = time.wrapping_add(TickDuration::from_ticks(20));
        rig.session.publish(
            Reading {
                frame: rig.input,
                ..reading
            },
            time,
            &rig.motor,
        );
        rig.session.publish(
            Reading {
                frame: rig.input,
                ..reading
            },
            time,
            &rig.motor,
        );
        let job = rig.worker.take(&mut rig.session, time, &rig.motor);
        assert_eq!(job.is_some(), expected_faults == 2);
        if expected_faults == 2 {
            assert!(rig.session.is_armed());
            assert_eq!(rig.session.transient_timing_faults, 2);
        } else {
            assert!(rig.session.is_armed() && rig.session.is_ride());
        }
    }
    assert_eq!(rig.session.control.stage(), 5);
    assert!(!rig.session.is_driving());
    assert!(rig.session.is_armed() && rig.session.is_ride());
    assert_eq!(rig.motor.releases.get(), 1);
    assert_eq!(rig.motor.calls.get(), calls);
}

#[test]
fn armed_idle_stop_freezes_trace_with_stop_code() {
    for ride in [false, true] {
        let mut rig = Rig::default();
        if ride {
            rig.arm_ride();
        } else {
            rig.arm();
        }
        rig.run(10, Pads::Released);
        assert!(rig.session.is_armed() && !rig.session.is_driving());
        assert_eq!(rig.session.is_ride(), ride);
        assert!(!rig.session.trace.frozen());

        rig.run(1, Pads::Invalid);
        assert!(rig.session.is_armed() && !rig.session.is_driving());
        assert_eq!(rig.session.is_ride(), ride);
        assert_eq!(rig.session.control.stage(), 8);
        assert_eq!(rig.motor.releases.get(), 0);
        assert!(rig.session.trace.frozen());

        rig.run(5, Pads::Released);
        let head = rig
            .session
            .packet(
                b"KEEL\x02\x06",
                rig.input.acquired.wrapping_add(TickDuration::from_ticks(5)),
                &rig.motor,
            )
            .unwrap();
        assert_eq!(&head[6..8], &[1, 8]);
    }
}

#[test]
fn superseded_job_while_driving_stops_immediately_with_superseded_cause() {
    for (delay_ticks, elapsed) in [
        (
            TickDuration::from_ticks(5),
            VescSeconds::from_seconds(0.0005),
        ),
        (
            TickDuration::from_ticks(20),
            VescSeconds::from_seconds(0.002),
        ),
    ] {
        let mut rig = Rig::engaged();
        let now = rig.input.acquired;
        let job = Job {
            frame: rig.input,
            generation: rig.session.generation,
            count: rig.session.sample_count(),
            mode: rig.session.armed_mode(),
            settings: rig.session.settings,
            margin: Ratio::FULL,
            speed: rig.input.sample.speed,
            duty: SignedRatio::ZERO,
            motor_temp: Temperature::from_degrees_celsius(25.),
            fet_temp: Temperature::from_degrees_celsius(25.),
        };
        let issued = rig.motor.calls.get();
        rig.session
            .set_sample_count_for_test(rig.session.sample_count().wrapping_add(1));
        rig.session.finish(
            &job,
            Decision::Request(Current::from_amps(1.)),
            now.wrapping_add(delay_ticks),
            elapsed,
            Diagnostics::default(),
            &rig.motor,
        );
        assert_eq!(rig.motor.calls.get(), issued);
        assert_eq!(rig.motor.releases.get(), 1);
        assert!(rig.session.is_armed() && !rig.session.is_driving());
        assert_eq!(rig.session.control.stage(), 5);
        assert_eq!(rig.session.late_timing_faults, 0);
        assert!(rig.session.trace.frozen());
        let report = rig
            .session
            .packet(b"KEEL\x02\x05", now.wrapping_add(delay_ticks), &rig.motor)
            .unwrap();
        assert_eq!(report[7], 4);
    }
}

fn publish_and_take_step(rig: &mut Rig, protection: Protection) -> (Job, SystemInstant) {
    rig.input.acquired = rig
        .input
        .acquired
        .wrapping_add(TickDuration::from_ticks(26));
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
    let job = rig.worker.take(&mut rig.session, time, &rig.motor).unwrap();
    (job, time)
}

#[test]
fn late_contact_stop_releases_output_before_the_next_sample() {
    for mode in [ArmedMode::Handtest, ArmedMode::Ride] {
        let mut rig = Rig::default();
        match mode {
            ArmedMode::Handtest => rig.arm(),
            ArmedMode::Ride => rig.arm_ride(),
        }
        rig.run(60, Pads::Released);
        rig.run(90, Pads::Both);
        rig.input.sample.speed = Speed::from_meters_per_second(3.);
        rig.run(125, Pads::Released);
        assert!(rig.session.is_driving());
        assert!(rig.session.control.issued().abs() > Current::ZERO);
        let calls = rig.motor.calls.get();
        let protection = rig.input.protection;
        let (job, now) = publish_and_take_step(&mut rig, protection);
        let decision = rig.worker.solve(&job, now);
        assert_eq!(decision, Decision::Stopped(Stop::Contact));
        rig.session.finish(
            &job,
            decision,
            now.wrapping_add(TickDuration::from_ticks(16)),
            VescSeconds::from_seconds(0.0016),
            Diagnostics::default(),
            &rig.motor,
        );
        assert_eq!(rig.motor.releases.get(), 1, "{mode:?}");
        assert_eq!(
            rig.session.control.stage(),
            IdleStage::Stopped(Stop::Contact).code()
        );
        rig.run(160, Pads::Both);
        assert!(!rig.session.is_driving());
        assert_eq!(rig.motor.calls.get(), calls);
        assert_eq!(rig.motor.releases.get(), 1);
        assert_eq!(rig.motor.brakes.get(), 0);
        rig.input.sample.speed = Speed::ZERO;
        rig.run(60, Pads::Released);
        rig.run(90, Pads::Both);
        assert!(rig.session.is_driving());
    }
}

#[test]
fn late_contact_stop_while_rolling_waits_for_both_zones_to_clear() {
    for direction in [-1., 1.] {
        let mut rig = Rig::engaged();
        rig.input.sample.speed = Speed::from_meters_per_second(direction * 0.35);
        rig.run(420, Pads::One);
        assert!(rig.session.is_driving());
        rig.run(125, Pads::Released);
        assert!(rig.session.is_driving());
        let calls = rig.motor.calls.get();
        let protection = rig.input.protection;
        let (job, now) = publish_and_take_step(&mut rig, protection);
        let decision = rig.worker.solve(&job, now);
        assert_eq!(decision, Decision::Stopped(Stop::Contact));
        rig.session.finish(
            &job,
            decision,
            now.wrapping_add(TickDuration::from_ticks(16)),
            VescSeconds::from_seconds(0.0016),
            Diagnostics::default(),
            &rig.motor,
        );
        assert_eq!(rig.motor.releases.get(), 1);
        assert!(!rig.session.is_driving());
        rig.run(12, Pads::One);
        assert_eq!(rig.motor.calls.get(), calls);
        assert_eq!(rig.motor.releases.get(), 1);
    }
}

#[test]
fn transiently_late_unloaded_completion_revokes_prior_nonzero_current() {
    let mut rig = Rig::engaged();
    assert!(rig.session.control.issued().abs() > Current::ZERO);
    let prior_current = rig.session.control.issued();
    assert!(
        rig.motor
            .last
            .get()
            .is_some_and(|amps| (amps - prior_current.as_amps()).abs() < 1e-6)
    );

    let protection = rig.input.protection;
    let (held_job, held_time) = publish_and_take_step(&mut rig, protection);
    let calls_before_hold = rig.motor.calls.get();
    let delay = TickDuration::from_ticks(25);
    let elapsed = VescSeconds::from_seconds(0.0025);
    rig.session.finish(
        &held_job,
        Decision::Request(Current::from_amps(prior_current.as_amps() + 0.5)),
        held_time.wrapping_add(delay),
        elapsed,
        Diagnostics::default(),
        &rig.motor,
    );
    assert_eq!(rig.motor.calls.get(), calls_before_hold);
    assert_eq!(
        rig.session.control.issued().as_amps().to_bits(),
        prior_current.as_amps().to_bits()
    );
    assert_eq!(rig.session.late_timing_faults, 1);

    let (unloaded_job, unloaded_time) = publish_and_take_step(&mut rig, Protection::Unloaded);
    let decision = rig.worker.solve(&unloaded_job, unloaded_time);
    assert!(matches!(
        decision,
        Decision::Request(amps) if amps.as_amps().to_bits() == 0.0_f32.to_bits()
    ));
    let calls_before_unloaded = rig.motor.calls.get();
    rig.session.finish(
        &unloaded_job,
        decision,
        unloaded_time.wrapping_add(delay),
        elapsed,
        Diagnostics::default(),
        &rig.motor,
    );
    assert_eq!(rig.motor.calls.get(), calls_before_unloaded + 1);
    assert_eq!(
        rig.motor.last.get().map(f32::to_bits),
        Some(0.0_f32.to_bits())
    );
    assert_eq!(
        rig.session.control.issued().as_amps().to_bits(),
        0.0_f32.to_bits()
    );
    assert_eq!(rig.motor.releases.get(), 0);
    assert!(rig.session.is_armed() && rig.session.is_driving());
    assert_eq!(rig.session.late_timing_faults, 2);

    let (third_job, third_time) = publish_and_take_step(&mut rig, Protection::Unloaded);
    let third_decision = rig.worker.solve(&third_job, third_time);
    rig.session.finish(
        &third_job,
        third_decision,
        third_time.wrapping_add(delay),
        elapsed,
        Diagnostics::default(),
        &rig.motor,
    );
    assert_eq!(rig.motor.releases.get(), 1);
    assert!(!rig.session.is_driving());
    assert_eq!(rig.session.control.stage(), 5);
    let report = rig
        .session
        .packet(b"KEEL\x02\x05", third_time.wrapping_add(delay), &rig.motor)
        .unwrap();
    assert_eq!(report[7], 5);
}
