use super::*;
use alloc::vec::Vec;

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

fn trace_page(header: &[u8; 64], index: u16) -> [u8; 12] {
    let mut op = *b"KEEL\x02\x07\0\0\0\0\0\0";
    op[6..10].copy_from_slice(&header[8..12]);
    op[10..].copy_from_slice(&index.to_le_bytes());
    op
}

fn trace_targets(header: &[u8; 64], index: u16) -> [u8; 12] {
    let mut op = *b"KEEL\x02\x0e\0\0\0\0\0\0";
    op[6..10].copy_from_slice(&header[8..12]);
    op[10..].copy_from_slice(&index.to_le_bytes());
    op
}

fn trace_signed(bytes: &[u8], offset: usize) -> i16 {
    i16::from_le_bytes(bytes[offset..offset + 2].try_into().unwrap())
}

fn trace_rows(rig: &mut Rig, header: &[u8; 64]) -> Vec<keel_protocol::TraceRow> {
    let count = u16::from_le_bytes([header[12], header[13]]);
    let mut rows = Vec::with_capacity(usize::from(count));
    for index in (0..count).step_by(2) {
        let page = rig
            .session
            .packet(&trace_page(header, index), rig.input.acquired, &rig.motor)
            .unwrap();
        for slot in 0..2 {
            if usize::from(index) + slot >= usize::from(count) {
                break;
            }
            let start = 16 + slot * keel_protocol::TraceRow::WIRE_LEN;
            rows.push(
                keel_protocol::TraceRow::decode(
                    &page[start..start + keel_protocol::TraceRow::WIRE_LEN],
                )
                .unwrap(),
            );
        }
    }
    rows
}

fn trace_markers(rig: &mut Rig, header: &[u8; 64]) -> Vec<i16> {
    let count = u16::from_le_bytes([header[12], header[13]]);
    let mut markers = Vec::with_capacity(usize::from(count));
    for offset in (0..count).step_by(24) {
        let targets = rig
            .session
            .packet(
                &trace_targets(header, offset),
                rig.input.acquired,
                &rig.motor,
            )
            .unwrap();
        for slot in 0..24 {
            if usize::from(offset) + slot >= usize::from(count) {
                break;
            }
            markers.push(trace_signed(&targets, 16 + slot * 2));
        }
    }
    markers
}

fn assert_trace_has_no_brake_or_park_markers(rig: &mut Rig) {
    let header = rig
        .session
        .packet(b"KEEL\x02\x06", rig.input.acquired, &rig.motor)
        .unwrap();
    for marker in trace_markers(rig, &header) {
        assert_ne!(marker, keel_protocol::TRACE_BRAKE_6A);
        assert_ne!(marker, keel_protocol::TRACE_PARK_ZERO_DUTY);
    }
}

#[test]
fn raw_trace_retains_brake_rundown_after_normal_completion() {
    let mut rig = braking();
    let contact = rig.input.acquired;
    rig.input.sample.iq = Current::from_amps(-4.5);
    rig.run(20, Pads::Released);

    rig.set_speed(2.5);
    // Keep the board moving well past the normal rundown capture budget.
    rig.run(1_700, Pads::Released);
    rig.set_speed(1.25);
    rig.input.sample.iq = Current::from_amps(-2.);
    rig.run(20, Pads::Released);
    rig.set_speed(0.25);
    rig.input.sample.iq = Current::ZERO;
    rig.erpm = Rpm::from_revolutions_per_minute(50.);
    rig.run(1, Pads::Released);
    rig.erpm = Rpm::from_revolutions_per_minute(49.);
    rig.run(1, Pads::Released);
    rig.erpm = Rpm::from_revolutions_per_minute(1.);
    rig.run(501, Pads::Released);
    assert_eq!(rig.session.control.stage(), 8);

    // The raw packet path is the consumer-facing capture. Contact must remain
    // the stop reason even though the capture includes the subsequent brake.
    let header = rig
        .session
        .packet(b"KEEL\x02\x06", rig.input.acquired, &rig.motor)
        .unwrap();
    assert_eq!(&header[..6], b"KEEL\x02\x06");
    assert_eq!(&header[6..8], &[1, keel_protocol::StopReason::Contact.id()]);
    let rows = trace_rows(&mut rig, &header);
    let markers = trace_markers(&mut rig, &header);
    assert_eq!(rows.len(), markers.len());
    let after_contact = |row: &keel_protocol::TraceRow| {
        let elapsed = row.time_ticks.wrapping_sub(contact.as_ticks());
        elapsed != 0 && elapsed < (1 << 31)
    };
    assert!(
        rows.iter().any(|row| row.time_ticks == contact.as_ticks()),
        "contact tick was not retained"
    );
    let post_contact = rows
        .iter()
        .filter(|row| after_contact(row))
        .collect::<Vec<_>>();
    assert!(
        post_contact
            .iter()
            .any(|row| row.iq <= -200 && row.speed > 0),
        "brake rundown rows missing from raw trace"
    );
    assert!(
        rows.iter()
            .any(|row| row.time_ticks.wrapping_sub(contact.as_ticks()) >= (1 << 31)),
        "pre-contact trigger history was not retained"
    );
    assert!(
        post_contact.len() <= 413 / 3,
        "rundown has {} rows, exceeding one third of trace capacity",
        post_contact.len()
    );
    assert_eq!(
        rows.last().map(|row| row.time_ticks),
        Some(rig.input.acquired.as_ticks()),
        "terminal row was not retained"
    );
    let brake_rows = markers
        .iter()
        .enumerate()
        .filter_map(|(index, marker)| (*marker == keel_protocol::TRACE_BRAKE_6A).then_some(index))
        .collect::<Vec<_>>();
    assert!(
        !brake_rows.is_empty(),
        "raw target page is missing the brake action marker"
    );
    assert!(
        brake_rows
            .iter()
            .any(|index| { rows[*index].command_age_ticks < u16::MAX - 1 && rows[*index].iq < 0 }),
        "brake marker has no fresh command age and measured brake current"
    );
    let park_rows = markers
        .iter()
        .enumerate()
        .filter_map(|(index, marker)| {
            (*marker == keel_protocol::TRACE_PARK_ZERO_DUTY).then_some(index)
        })
        .collect::<Vec<_>>();
    assert!(
        park_rows.len() >= 2,
        "parking marker must cover transition and terminal rows"
    );
    assert!(
        park_rows[0] < rows.len() - 1,
        "first parking marker must precede terminal row"
    );
    assert!(
        park_rows.iter().all(|index| rows[*index].amps == 0),
        "park action rows must report zero command amps"
    );
    assert!(
        post_contact
            .windows(2)
            .any(|pair| pair[1].erpm < pair[0].erpm),
        "ERPM did not fall after contact"
    );
}

#[test]
fn abort_flushes_pending_brake_row_without_replacing_contact_or_mutating_capture() {
    let mut rig = braking();
    rig.input.sample.iq = Current::from_amps(-4.5);
    rig.run(16, Pads::Released);
    let terminal_time = rig.input.acquired.as_ticks();
    rig.session.stop(&rig.motor);

    let header = rig
        .session
        .packet(b"KEEL\x02\x06", rig.input.acquired, &rig.motor)
        .unwrap();
    assert_eq!(&header[6..8], &[1, keel_protocol::StopReason::Contact.id()]);
    let rows = trace_rows(&mut rig, &header);
    let markers = trace_markers(&mut rig, &header);
    let terminal = rows.last().unwrap();
    assert_eq!(terminal.time_ticks, terminal_time);
    assert_eq!(terminal.command_age_ticks, 20);
    assert_eq!(markers.last(), Some(&keel_protocol::TRACE_BRAKE_6A));

    rig.run(10, Pads::Released);
    let after = rig
        .session
        .packet(b"KEEL\x02\x06", rig.input.acquired, &rig.motor)
        .unwrap();
    assert_eq!(&header[..14], &after[..14]);
    assert_eq!(trace_rows(&mut rig, &after), rows);
    assert_eq!(trace_markers(&mut rig, &after), markers);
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
    assert_trace_has_no_brake_or_park_markers(&mut rig);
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
    assert_trace_has_no_brake_or_park_markers(&mut rig);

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
    assert_trace_has_no_brake_or_park_markers(&mut rig);

    rig.input.protection = Protection::Available(Bounds::try_symmetric(55.).unwrap());
    rig.run(100, Pads::Released);
    assert_eq!(rig.motor.calls.get(), drives);
    assert_eq!(rig.motor.releases.get(), 1);
    assert_eq!(rig.motor.brakes.get(), 0);
}
