use super::*;

fn rolling(speed: f32) -> Rig {
    let mut rig = Rig::default();
    rig.arm_ride();
    rig.run(60, Pads::Released);
    rig.run(90, Pads::Both);
    rig.set_speed(speed);
    rig.run(1, Pads::Both);
    assert!(rig.session.is_driving());
    rig
}

#[test]
fn rolling_dismount_switches_directly_to_braking_in_either_direction() {
    for speed in [-11.346, 3.] {
        let mut rig = rolling(speed);
        rig.run(125, Pads::Released);
        assert!(rig.session.is_driving());
        assert_eq!(rig.motor.brakes.get(), 0);
        rig.run(1, Pads::Released);
        assert_eq!(rig.motor.releases.get(), 0);
        assert_eq!(rig.motor.brakes.get(), 1);
        assert_eq!(rig.motor.brake_amps.get().to_bits(), 6_f32.to_bits());
        assert!(!rig.session.can_edit_or_read_trace());
        let drive_calls = rig.motor.calls.get();
        rig.run(5, Pads::Released);
        assert_eq!(rig.motor.brakes.get(), 6);
        rig.run(150, Pads::Both);
        assert_eq!(rig.motor.brakes.get(), 6);
        assert_eq!(rig.motor.releases.get(), 1);
        assert_eq!(rig.motor.calls.get(), drive_calls);
    }
}

fn braking() -> Rig {
    let mut rig = rolling(3.);
    rig.run(126, Pads::Released);
    assert_eq!(rig.session.control.stage(), 13);
    rig
}

#[test]
fn pintv_limits_trip_preempts_dismount_and_never_restarts_output() {
    // Snapshot 2, 10 kHz ticks from the last active zone going inactive.
    // Replay the pad edges and wheel speed. The capture identifies Limits
    // but lacks its inputs, so inject the rejection at the final sample.
    let mut rig = rolling(-9.845);
    rig.run(1, Pads::One);
    let start = rig
        .input
        .acquired
        .wrapping_add(TickDuration::from_ticks(20));
    for (tick, speed) in [
        (0, -9.881),
        (20, -9.935),
        (40, -9.975),
        (60, -10.023),
        (79, -10.071),
        (99, -10.105),
        (119, -10.162),
        (140, -10.197),
        (160, -10.247),
        (181, -10.292),
        (201, -10.334),
        (221, -10.385),
        (239, -10.413),
        (260, -10.467),
        (280, -10.502),
        (299, -10.546),
        (319, -10.593),
        (340, -10.629),
        (360, -10.683),
        (380, -10.710),
        (401, -10.767),
        (421, -10.800),
        (441, -10.839),
        (461, -10.886),
        (480, -10.915),
        (500, -10.972),
        (519, -10.995),
        (539, -11.049),
        (560, -11.078),
        (580, -11.122),
        (600, -11.160),
        (621, -11.197),
        (641, -11.247),
        (661, -11.273),
        (681, -11.328),
        (699, -11.346),
    ] {
        assert!(rig.session.is_driving());
        rig.set_speed(speed);
        rig.input.acquired = start
            .wrapping_add(TickDuration::from_ticks(tick))
            .wrapping_sub(TickDuration::from_ticks(20));
        if tick == 699 {
            rig.input.protection = Protection::Blocked(keel_core::lifecycle::RollingLimit::Invalid);
        }
        rig.run(
            1,
            if tick < 40 {
                Pads::Indeterminate
            } else {
                Pads::Released
            },
        );
    }
    assert_eq!(rig.session.control.stage(), 7);
    assert_eq!(rig.motor.releases.get(), 1);
    let drives = rig.motor.calls.get();
    rig.input.protection = Protection::Available(Bounds::try_symmetric(55.).unwrap());
    rig.run(200, Pads::Released);
    rig.run(100, Pads::Both);
    assert_eq!(rig.motor.brakes.get(), 0);
    assert_eq!(rig.motor.calls.get(), drives);
    let frozen = rig
        .session
        .packet(b"KEEL\x02\x06", rig.input.acquired, &rig.motor)
        .unwrap();
    assert_eq!(&frozen[6..8], &[1, keel_protocol::StopReason::Invalid.id()]);
}

#[test]
fn dropout_recovers_without_braking_and_stationary_or_uncertain_stops_remain_released() {
    let mut rig = rolling(2.);
    rig.run(100, Pads::Released);
    rig.run(90, Pads::Both);
    assert!(rig.session.is_driving());
    assert_eq!(rig.motor.brakes.get(), 0);
    assert_eq!(rig.motor.releases.get(), 0);
    for (speed, pads) in [
        (0., Pads::Released),
        (3., Pads::Indeterminate),
        (0.1, Pads::One),
    ] {
        let mut rig = rolling(speed);
        rig.run(126, pads);
        if speed == 0. {
            assert_eq!(rig.motor.releases.get(), 0);
            assert!(rig.motor.duty_commands.get() > 0);
        } else {
            assert_eq!(rig.motor.releases.get(), 1);
        }
        assert_eq!(rig.motor.brakes.get(), 0);
    }
}

#[test]
fn insufficient_regeneration_authority_in_either_direction_prevents_or_ends_braking() {
    for (speed, bounds) in [
        (3., Bounds::parse(-5., 55.).unwrap()),
        (-3., Bounds::parse(-55., 5.).unwrap()),
    ] {
        for before in [true, false] {
            let mut rig = rolling(speed);
            rig.run(if before { 125 } else { 126 }, Pads::Released);
            rig.input.protection = Protection::Available(bounds);
            rig.run(1, Pads::Released);
            assert_eq!(rig.motor.brakes.get(), u32::from(!before));
            assert_eq!(rig.motor.releases.get(), 1);
        }
    }
}

#[test]
fn rundown_revocation_is_final_until_a_fresh_mount() {
    for case in 1..10 {
        let mut rig = braking();
        let mut pads = Pads::Released;
        match case {
            0 => rig.set_speed(0.),
            1 => rig.set_speed(-3.),
            2 => rig.input.protection = Protection::Unloaded,
            3 => {
                rig.input.protection =
                    Protection::Blocked(keel_core::lifecycle::RollingLimit::Invalid);
            }
            4 => rig.input.roll = Angle::from_degrees(70.),
            5 => pads = Pads::One,
            6 => pads = Pads::Indeterminate,
            7 => rig.session.record_bms_sample(
                vescpkg_rs::BmsSample::try_from_telemetry(3.8, 4.35, 20, 25, 25, 0.).unwrap(),
            ),
            8 => rig.brake_margin = BrakeMargin::Inhibited(RollingLimit::UnderVoltage),
            _ => rig.session.stop(&rig.motor),
        }
        rig.run(1, pads);
        assert_eq!(rig.motor.releases.get(), 1, "case {case}");
        rig.set_speed(3.);
        rig.brake_margin = BrakeMargin::Full;
        rig.input.roll = Angle::ZERO;
        rig.input.protection = Protection::Available(Bounds::try_symmetric(55.).unwrap());
        rig.run(150, Pads::Released);
        assert_eq!(rig.motor.brakes.get(), 1, "case {case}");
    }
}

#[test]
fn moving_brake_refreshes_past_one_second_and_near_rest_parks_until_standstill_timeout() {
    let mut rig = braking();
    rig.session.watchdog_at(
        rig.input
            .acquired
            .wrapping_add(TickDuration::from_ticks(35)),
        &rig.motor,
    );
    assert_eq!(rig.motor.releases.get(), 1);
    assert_eq!(rig.session.control.stage(), 5);

    let mut rig = braking();
    rig.run(600, Pads::Released);
    assert_eq!(rig.motor.brakes.get(), 601);
    assert_eq!(rig.session.control.stage(), 13);
    assert_eq!(rig.motor.releases.get(), 0);

    rig.erpm = Rpm::from_revolutions_per_minute(50.);
    rig.run(1, Pads::Released);
    assert_eq!(rig.motor.duty_commands.get(), 0);
    rig.erpm = Rpm::from_revolutions_per_minute(49.);
    rig.run(1, Pads::Released);
    assert_eq!(rig.motor.duty_commands.get(), 1);
    rig.erpm = Rpm::from_revolutions_per_minute(1.);
    let current_calls = rig.motor.calls.get();
    rig.run(500, Pads::Released);
    assert_eq!(rig.motor.duty_commands.get(), 501);
    assert_eq!(rig.motor.calls.get(), current_calls);
    assert_eq!(rig.motor.releases.get(), 0);
    rig.run(1, Pads::Released);
    assert_eq!(rig.session.control.stage(), 8);
    assert_eq!(rig.motor.calls.get(), current_calls + 1);
    assert_eq!(rig.motor.last.get(), Some(0.));
}

#[test]
fn failed_brake_command_releases_and_cannot_retry() {
    let mut rig = rolling(3.);
    rig.run(125, Pads::Released);
    rig.motor.fail.set(true);
    rig.run(1, Pads::Released);
    assert_eq!(rig.session.control.stage(), 11);
    assert_eq!(rig.motor.releases.get(), 1);
    rig.motor.fail.set(false);
    rig.run(200, Pads::Released);
    assert_eq!(rig.motor.brakes.get(), 1);
}

#[test]
fn contact_trace_survives_brake_authority_veto_without_a_retry() {
    let mut rig = rolling(3.);
    rig.run(125, Pads::Released);
    let drives = rig.motor.calls.get();
    rig.input.protection = Protection::Available(Bounds::parse(-5., 55.).unwrap());
    rig.run(1, Pads::Released);

    assert_eq!(rig.motor.releases.get(), 1);
    assert_eq!(rig.motor.brakes.get(), 0);
    assert_eq!(
        rig.session.last_limit,
        Some(keel_core::lifecycle::RollingLimit::BrakeAuthority)
    );
    let trace = rig
        .session
        .packet(b"KEEL\x02\x06", rig.input.acquired, &rig.motor)
        .unwrap();
    assert_eq!(&trace[6..8], &[1, keel_protocol::StopReason::Contact.id()]);

    rig.input.protection = Protection::Available(Bounds::try_symmetric(55.).unwrap());
    rig.run(100, Pads::Released);
    assert_eq!(rig.motor.calls.get(), drives);
    assert_eq!(rig.motor.releases.get(), 1);
    assert_eq!(rig.motor.brakes.get(), 0);
}

#[test]
fn contact_trace_survives_bms_brake_veto_without_a_retry() {
    let mut rig = rolling(3.);
    rig.run(125, Pads::Released);
    let drives = rig.motor.calls.get();
    rig.session.record_bms_sample(
        vescpkg_rs::BmsSample::try_from_telemetry(2.5, 4.1, 20, 25, 25, 0.).unwrap(),
    );
    rig.run(1, Pads::Released);

    assert_eq!(rig.motor.releases.get(), 1);
    assert_eq!(rig.motor.brakes.get(), 0);
    assert_eq!(
        rig.session.last_limit,
        Some(keel_core::lifecycle::RollingLimit::Bms)
    );
    let trace = rig
        .session
        .packet(b"KEEL\x02\x06", rig.input.acquired, &rig.motor)
        .unwrap();
    assert_eq!(&trace[6..8], &[1, keel_protocol::StopReason::Contact.id()]);

    rig.input.protection = Protection::Available(Bounds::try_symmetric(55.).unwrap());
    rig.run(100, Pads::Released);
    assert_eq!(rig.motor.calls.get(), drives);
    assert_eq!(rig.motor.releases.get(), 1);
    assert_eq!(rig.motor.brakes.get(), 0);
}
