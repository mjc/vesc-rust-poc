use super::*;

fn check_history<const N: usize>() {
    // Enumerate every acquire/dropout history, including startup, a clock wrap
    // and the final drain. A retrospective search is the independent oracle.
    for mask in 0..=u16::MAX {
        let mut stream = Sensor::<u32, N>::default();
        let mut now = u32::MAX - 9;
        let mut stamps = [0; 16];
        for tick in 0..(16 + N) {
            now = now.wrapping_add(if tick % 2 == 0 { 3 } else { 5 });
            let sample = if tick < 16 {
                stamps[tick] = now;
                (mask & (1 << tick) != 0).then_some(now.rotate_left(7))
            } else {
                None
            };
            let actual = stream.sample(now, sample);
            let expected = tick
                .checked_sub(N)
                .and_then(|i| (0..=i).rev().find(|&n| mask & (1 << n) != 0))
                .map(|n| (stamps[n].rotate_left(7), now.wrapping_sub(stamps[n])));
            assert_eq!(
                actual.map(|s| (s.value, s.age(now))),
                expected,
                "{mask:#06x} delay {N} tick {tick}"
            );
        }
    }
}

#[test]
fn acquisitions_never_arrive_early_or_gain_freshness_during_dropout() {
    check_history::<0>();
    check_history::<1>();
    check_history::<2>();
    check_history::<4>();
}

#[test]
fn first_response_obeys_delay_and_exact_lag() {
    let mut drive = Drive::<3>::default();
    for _ in 0..3 {
        let r = drive.advance(12.0, (-15.0, 20.0), 0.002, 0.002).unwrap();
        assert_eq!(r.end.to_bits(), 0.0f64.to_bits());
    }
    let r = drive.advance(-20.0, (-15.0, 20.0), 0.002, 0.002).unwrap();
    let decay = (-1.0_f64).exp();
    assert!((r.end - 12.0 * (1.0 - decay)).abs() < 1e-12);
    assert!((r.mean - 12.0 * decay).abs() < 1e-12);
}

#[test]
fn delayed_commands_cannot_bypass_tighter_limits() {
    // All eight-tick histories of positive, negative, zero, and a total
    // authority loss. Test against a direct recurrence with no queue.
    for sequence in 0..=u16::MAX {
        let mut drive = Drive::<2>::default();
        let mut current = 0.0_f64;
        let mut requested = [0.0_f64; 8];
        for tick in 0..8 {
            let code = (sequence >> (tick * 2)) & 3;
            let (request, limits) = match code {
                0 => (-40.0, (-10.0, 30.0)),
                1 => (40.0, (-15.0, 20.0)),
                2 => (0.0, (-1.0, 2.0)),
                _ => (0.0, (0.0, 0.0)),
            };
            requested[tick] = request;
            let response = drive.advance(request, limits, 0.002, 0.003).unwrap();
            let (min, max) = limits;
            let delayed = if tick >= 2 { requested[tick - 2] } else { 0.0 };
            let target = delayed.clamp(min, max);
            let start = current.clamp(min, max);
            current = target + (start - target) * (-2.0_f64 / 3.0).exp();
            assert!(
                (response.end - current).abs() < 1e-12,
                "{sequence:#06x} tick {tick}"
            );
            for value in [response.mean, response.end] {
                assert!((min..=max).contains(&value));
                assert!((start.min(target) - 1e-12..=start.max(target) + 1e-12).contains(&value));
            }
        }
    }
}

#[test]
fn invalid_actuator_input_cannot_consume_pending_command() {
    let mut drive = Drive::<1>::default();
    drive.advance(4.0, (-10.0, 10.0), 0.01, 0.0).unwrap();
    for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(drive.advance(invalid, (-1.0, 1.0), 0.01, 0.0).is_none());
        assert!(drive.advance(0.0, (invalid, 1.0), 0.01, 0.0).is_none());
        assert!(drive.advance(0.0, (-1.0, invalid), 0.01, 0.0).is_none());
        assert!(drive.advance(0.0, (-1.0, 1.0), invalid, 0.0).is_none());
        assert!(drive.advance(0.0, (-1.0, 1.0), 0.01, invalid).is_none());
    }
    assert!(drive.advance(0.0, (1.0, -1.0), 0.01, 0.0).is_none());
    assert!(drive.advance(0.0, (-1.0, 1.0), 0.01, -1.0).is_none());
    let r = drive.advance(0.0, (-5.0, 5.0), 0.01, 0.0).unwrap();
    assert_eq!(r.end.to_bits(), 4.0f64.to_bits());
    assert_eq!(r.mean.to_bits(), r.end.to_bits());
}
