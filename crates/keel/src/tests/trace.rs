use super::*;

fn request(r: &mut Rig, op: &[u8]) -> Option<[u8; 64]> {
    r.session.packet(
        op,
        r.input.acquired.wrapping_add(TickDuration::from_ticks(6)),
        &r.motor,
    )
}
fn page(header: &[u8; 64], index: u16) -> [u8; 12] {
    let mut op = *b"KEEL\x02\x07\0\0\0\0\0\0";
    op[6..10].copy_from_slice(&header[8..12]);
    op[10..].copy_from_slice(&index.to_le_bytes());
    op
}
fn word(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(b[i..i + 4].try_into().unwrap())
}
fn signed(b: &[u8], i: usize) -> i16 {
    i16::from_le_bytes(b[i..i + 2].try_into().unwrap())
}

fn empty_reading(frame: Frame) -> Reading {
    Reading {
        frame,
        adc: [Voltage::ZERO; 2],
        erpm: Rpm::ZERO,
        volts: Voltage::ZERO,
        margin: Ratio::ZERO,
        brake_margin: brake_margin_for(Ratio::ZERO),
        duty: SignedRatio::ZERO,
        motor_temp: Temperature::ZERO,
        fet_temp: Temperature::ZERO,
        drive_current_limit: Current::ZERO,
        firmware_fault: vescpkg_rs::FirmwareFault::None,
        config_generation: 0,
    }
}

#[test]
fn trace_freezes_in_order_across_both_wraps_without_issuing_current() {
    let mut r = Rig::default();
    r.input.acquired = SystemInstant::from_ticks(u32::MAX - 10_000);
    r.input.sample.rate = AngularVelocity::from_radians_per_second(-0.25);
    r.input.sample.speed = Speed::from_meters_per_second(0.125);
    r.input.sample.iq = Current::from_amps(-1.5);
    r.run(641, Pads::Released);
    let head = request(&mut r, b"KEEL\x02\x06").unwrap();
    assert_eq!(&head[..8], b"KEEL\x02\x06\0\0");
    let count = u16::from_le_bytes([head[12], head[13]]);
    assert_eq!(count, 413);
    r.run(550, Pads::Released);
    for index in (0..count).step_by(2) {
        let bytes = request(&mut r, &page(&head, index)).unwrap();
        assert_eq!(&head[..14], &bytes[..14]);
        assert_eq!(&bytes[14..16], &index.to_le_bytes());
        for j in 0..2 {
            if usize::from(index) + j >= usize::from(count) {
                break;
            }
            let row = &bytes[16 + 24 * j..];
            let k = 641 - u32::from(count) + 1 + u32::from(index) + u32::try_from(j).unwrap();
            assert_eq!(word(row, 0), (u32::MAX - 10_000).wrapping_add(k * 20));
            assert_eq!(signed(row, 4), 2000);
            assert_eq!(signed(row, 6), -1);
            assert_eq!(signed(row, 8), 100);
            assert_eq!(signed(row, 10), -250);
            assert_eq!(signed(row, 12), 125);
            assert_eq!(signed(row, 16), -300);
            assert_eq!(signed(row, 18), 0);
        }
    }
    assert!(request(&mut r, &page(&head, count)).is_none());
    assert_eq!(r.motor.calls.get(), 0);
    r.input.sample.speed = Speed::ZERO;
    r.input.sample.iq = Current::ZERO;
    r.input.sample.rate = AngularVelocity::ZERO;
    r.run(1, Pads::Released);
    r.arm();
    assert!(r.session.is_armed());
    assert!(request(&mut r, b"KEEL\x02\x06").is_some());
    assert!(r.session.trace.frozen());
    r.run(55, Pads::Released);
    r.run(85, Pads::Both);
    assert!(r.session.is_driving());
    assert!(!r.session.trace.frozen());
    request(&mut r, b"KEEL\x02\x03").unwrap();
    assert!(request(&mut r, &page(&head, 0)).is_none());
    let new = request(&mut r, b"KEEL\x02\x06").unwrap();
    assert_eq!(&new[6..8], &[1, 0]);
    assert!(signed(&new, 12) > 0);
    let new_count = u16::from_le_bytes([new[12], new[13]]);
    assert!(request(&mut r, &page(&new, new_count)).is_none());
}

#[test]
fn trace_preserves_contact_edge_and_previous_command_after_logger_stop() {
    let mut r = Rig::engaged();
    let command = r.session.control.issued();
    let mut f = r.input;
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
    f.pads = Pads::One;
    r.session.publish(
        Reading {
            frame: f,
            adc: [Voltage::from_volts(0.125), Voltage::from_volts(3.125)],
            erpm: Rpm::from_revolutions_per_minute(-201.5),
            volts: Voltage::from_volts(59.),
            margin: Ratio::FULL,
            brake_margin: brake_margin_for(Ratio::FULL),
            duty: SignedRatio::ZERO,
            motor_temp: Temperature::from_degrees_celsius(25.),
            fet_temp: Temperature::from_degrees_celsius(25.),
            drive_current_limit: Current::ZERO,
            firmware_fault: vescpkg_rs::FirmwareFault::None,
            config_generation: r.session.generation,
        },
        f.acquired,
        &r.motor,
    );
    r.session.lifecycle_stop(Stop::Contact, &r.motor);
    assert_eq!(r.motor.releases.get(), 1);
    r.run(20, Pads::Released);
    request(&mut r, b"KEEL\x02\x03").unwrap();
    let head = request(&mut r, b"KEEL\x02\x06").unwrap();
    assert_eq!(&head[6..8], &[1, 8]);
    let count = u16::from_le_bytes([head[12], head[13]]);
    let last = request(&mut r, &page(&head, count - 1)).unwrap();
    assert_eq!(word(&last, 16), f.acquired.as_ticks());
    assert_eq!(signed(&last, 22), 16);
    assert_eq!(signed(&last, 30), -201);
    assert!((f32::from(signed(&last, 34)) * 0.005 - command.as_amps()).abs() < 0.0026);
    assert_eq!(signed(&last, 36), 125);
    assert_eq!(signed(&last, 38), 3125);
    assert_eq!(r.motor.releases.get(), 1);
}

#[test]
fn trace_high_range_keeps_rolling_speed_and_current_without_clipping() {
    let mut r = Rig::default();
    r.input.sample.speed = Speed::from_meters_per_second(18.5);
    r.input.sample.iq = Current::from_amps(48.);
    r.run(1, Pads::Released);
    let head = request(&mut r, b"KEEL\x02\x06").unwrap();
    let n = u16::from_le_bytes([head[12], head[13]]);
    let row = request(&mut r, &page(&head, n - 1)).unwrap();
    let row = &row[16..40];
    assert_eq!(signed(row, 12), 18_500);
    assert_eq!(signed(row, 16), 9_600);
}

#[test]
fn trace_requires_matching_id_to_resume_and_keeps_the_arm_challenge() {
    let mut r = Rig::default();
    let status = request(&mut r, b"KEEL\x02\x00").unwrap();
    let snapshot = request(&mut r, b"KEEL\x02\x06").unwrap();
    let mut resume = *b"KEEL\x02\x08\0\0\0\0";
    assert!(request(&mut r, &resume).is_none());
    resume[6..].copy_from_slice(&snapshot[8..12]);
    assert_eq!(request(&mut r, &resume).unwrap()[5], 8);
    assert!(request(&mut r, &resume).is_none());
    assert!(request(&mut r, &page(&snapshot, 0)).is_none());
    r.run(3, Pads::Released);
    let next = request(&mut r, b"KEEL\x02\x06").unwrap();
    assert_ne!(&snapshot[8..12], &next[8..12]);
    assert_eq!(signed(&next, 12), 3);
    assert!(request(&mut r, &resume).is_none());
    let mut arm = *b"KEEL\x02\x04\0\0\0\0";
    arm[6..].copy_from_slice(&status[8..12]);
    assert_eq!(request(&mut r, &arm).unwrap()[6], 1);
    resume[6..].copy_from_slice(&next[8..12]);
    assert!(request(&mut r, &resume).is_none());
    assert_eq!(r.motor.calls.get(), 0);
}

#[test]
fn recorder_trace_wraps_and_heap_fallback_keeps_wire_rows() {
    use vescpkg_rs::FirmwareDataRecorderBuffer;

    let capacity = 4096 / 26;
    let mut trace = super::super::trace::Trace::new_with_recorder(Some(
        FirmwareDataRecorderBuffer::for_test(4096),
    ))
    .unwrap();
    let rig = Rig::default();
    for index in 0..capacity + 3 {
        let mut frame = rig.input;
        frame.acquired = SystemInstant::from_ticks(u32::try_from(index).unwrap());
        trace.record_with_target(
            empty_reading(frame),
            Some((frame.acquired, Current::ZERO)),
            Some(Angle::from_radians(
                f32::from(u16::try_from(index).unwrap()) / 10_000.,
            )),
        );
    }
    let header = trace
        .packet(super::super::trace::TraceRequest::Summary)
        .unwrap();
    assert_eq!(
        u16::from_le_bytes([header[12], header[13]]) as usize,
        capacity
    );
    let id = u32::from_le_bytes(header[8..12].try_into().unwrap());
    let data = trace
        .packet(super::super::trace::TraceRequest::Page {
            id,
            start: 0,
            count: 2,
        })
        .unwrap();
    assert_eq!(u32::from_le_bytes(data[16..20].try_into().unwrap()), 3);
    let targets = trace
        .packet(super::super::trace::TraceRequest::Targets { id, offset: 0 })
        .unwrap();
    assert_eq!(&targets[..6], b"KEEL\x02\x0e");
    assert_eq!(i16::from_le_bytes([targets[16], targets[17]]), 3);
    let last_offset = u16::try_from(capacity - 1).unwrap();
    let last = trace
        .packet(super::super::trace::TraceRequest::Targets {
            id,
            offset: last_offset,
        })
        .unwrap();
    assert_eq!(
        i16::from_le_bytes([last[16], last[17]]),
        i16::try_from(capacity + 2).unwrap()
    );
    assert!(
        last[18..64]
            .as_chunks::<2>()
            .0
            .iter()
            .all(|&v| i16::from_le_bytes(v) == i16::MIN),
        "{:02x?}",
        &last[16..]
    );
    assert!(
        trace
            .packet(super::super::trace::TraceRequest::Targets {
                id: id.wrapping_add(1),
                offset: 0
            })
            .is_none()
    );
    assert!(
        trace
            .packet(super::super::trace::TraceRequest::Targets {
                id,
                offset: u16::try_from(capacity).unwrap()
            })
            .is_none()
    );
    assert!(
        trace
            .packet(super::super::trace::TraceRequest::Resume { id: 0 })
            .is_none()
    );
    assert!(
        trace
            .packet(super::super::trace::TraceRequest::Resume { id })
            .is_some()
    );
}

#[test]
fn heap_fallback_trace_keeps_legacy_wire_rows() {
    let mut fallback = super::super::trace::Trace::new_with_recorder(None).unwrap();
    let mut frame = Rig::default().input;
    frame.acquired = SystemInstant::from_ticks(99);
    fallback.record(empty_reading(frame), None);
    let heap_header = fallback
        .packet(super::super::trace::TraceRequest::Summary)
        .unwrap();
    assert_eq!(u16::from_le_bytes([heap_header[12], heap_header[13]]), 1);
}

#[test]
fn trace_capture_state_freezes_once_and_resume_returns_to_capture() {
    use super::super::trace::{Trace, TraceRequest};

    let mut trace = Trace::new().unwrap();
    trace.record(
        Reading {
            frame: Rig::default().input,
            adc: [Voltage::ZERO, Voltage::ZERO],
            erpm: Rpm::ZERO,
            volts: Voltage::from_volts(58.),
            margin: Ratio::FULL,
            brake_margin: brake_margin_for(Ratio::FULL),
            duty: SignedRatio::ZERO,
            motor_temp: Temperature::from_degrees_celsius(25.),
            fet_temp: Temperature::from_degrees_celsius(25.),
            drive_current_limit: Current::ZERO,
            firmware_fault: vescpkg_rs::FirmwareFault::None,
            config_generation: 0,
        },
        None,
    );
    assert!(!trace.frozen());
    let first = trace.packet(TraceRequest::Summary).unwrap();
    assert!(trace.frozen());
    trace.freeze(Some(keel_protocol::StopReason::LimitsUnspecified));
    let page = TraceRequest::Page {
        id: word(&first, 8),
        start: 0,
        count: 2,
    };
    let frozen = trace.packet(page).unwrap();
    assert_eq!(frozen[6], 0);
    assert!(
        trace
            .packet(TraceRequest::Resume {
                id: word(&first, 8)
            })
            .is_some()
    );
    assert!(!trace.frozen());
    assert!(trace.packet(page).is_none());
}
