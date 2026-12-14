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
    let authority =
        CurrentAuthority::try_new(Current::from_amps(-15.0), Current::from_amps(20.0)).unwrap();
    let dt = TimeStep::try_new(Seconds::from_seconds(0.002)).unwrap();
    let lag = MotorLag::try_new(Seconds::from_seconds(0.002)).unwrap();
    let first_request = FiniteCurrent::try_new(Current::from_amps(12.0)).unwrap();
    for _ in 0..3 {
        let r = drive.advance(first_request, authority, dt, lag);
        assert_eq!(r.end().as_amps().to_bits(), 0.0f64.to_bits());
        assert!(!r.is_limited());
    }
    let next_request = FiniteCurrent::try_new(Current::from_amps(-20.0)).unwrap();
    let r = drive.advance(next_request, authority, dt, lag);
    let decay = (-1.0_f64).exp();
    assert!((r.end().as_amps() - 12.0 * (1.0 - decay)).abs() < 1e-12);
    assert!((r.mean().as_amps() - 12.0 * decay).abs() < 1e-12);
    assert!(!r.is_limited());
}

#[test]
fn delayed_commands_cannot_bypass_tighter_limits() {
    // All eight-tick histories of positive, negative, zero, and a total
    // authority loss. Test against a direct recurrence with no queue.
    let dt = TimeStep::try_new(Seconds::from_seconds(0.002)).unwrap();
    let lag = MotorLag::try_new(Seconds::from_seconds(0.003)).unwrap();
    for sequence in 0..=u16::MAX {
        let mut drive = Drive::<2>::default();
        let mut current = 0.0_f64;
        let mut requested = [0.0_f64; 8];
        for tick in 0..8 {
            let code = (sequence >> (tick * 2)) & 3;
            let (request_amps, min_amps, max_amps) = match code {
                0 => (-40.0, -10.0, 30.0),
                1 => (40.0, -15.0, 20.0),
                2 => (0.0, -1.0, 2.0),
                _ => (0.0, 0.0, 0.0),
            };
            requested[tick] = request_amps;
            let request = FiniteCurrent::try_new(Current::from_amps(request_amps)).unwrap();
            let authority = CurrentAuthority::try_new(
                Current::from_amps(min_amps),
                Current::from_amps(max_amps),
            )
            .unwrap();
            let response = drive.advance(request, authority, dt, lag);
            let delayed = if tick >= 2 { requested[tick - 2] } else { 0.0 };
            let target = delayed.clamp(min_amps, max_amps);
            let start = current.clamp(min_amps, max_amps);
            current = target + (start - target) * (-2.0_f64 / 3.0).exp();
            assert!(
                (response.end().as_amps() - current).abs() < 1e-12,
                "{sequence:#06x} tick {tick}"
            );
            for value in [response.mean(), response.end()] {
                assert!(authority.contains(value));
                assert!(
                    (start.min(target) - 1e-12..=start.max(target) + 1e-12)
                        .contains(&value.as_amps())
                );
            }
        }
    }
}

#[test]
fn upfront_boundary_parsing_rejects_invalid_timing_and_current_inputs() {
    for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            FiniteCurrent::try_new(Current::from_amps(invalid)),
            Err(TimingError::NonFiniteCurrent)
        );
        assert_eq!(
            CurrentAuthority::try_new(Current::from_amps(invalid), Current::from_amps(1.0)),
            Err(TimingError::InvalidCurrentAuthority)
        );
        assert_eq!(
            CurrentAuthority::try_new(Current::from_amps(-1.0), Current::from_amps(invalid)),
            Err(TimingError::InvalidCurrentAuthority)
        );
        assert_eq!(
            CurrentAuthority::symmetric(Current::from_amps(invalid)),
            Err(TimingError::InvalidCurrentAuthority)
        );
        assert!(TimeStep::try_new(Seconds::from_seconds(invalid)).is_err());
        assert_eq!(
            MotorLag::try_new(Seconds::from_seconds(invalid)),
            Err(TimingError::InvalidMotorLag)
        );
    }

    assert_eq!(
        CurrentAuthority::try_new(Current::from_amps(1.0), Current::from_amps(-1.0)),
        Err(TimingError::InvalidCurrentAuthority)
    );
    assert_eq!(
        CurrentAuthority::try_new(Current::from_amps(1.0), Current::from_amps(5.0)),
        Err(TimingError::InvalidCurrentAuthority)
    );
    assert_eq!(
        CurrentAuthority::try_new(Current::from_amps(-5.0), Current::from_amps(-1.0)),
        Err(TimingError::InvalidCurrentAuthority)
    );
    assert_eq!(
        CurrentAuthority::try_new(Current::from_amps(-f64::MAX), Current::from_amps(f64::MAX)),
        Err(TimingError::InvalidCurrentAuthority)
    );
    assert_eq!(
        CurrentAuthority::symmetric(Current::from_amps(-1.0)),
        Err(TimingError::InvalidCurrentAuthority)
    );
    assert_eq!(
        CurrentAuthority::symmetric(Current::from_amps(f64::MAX)),
        Err(TimingError::InvalidCurrentAuthority)
    );

    assert!(TimeStep::try_new(Seconds::ZERO).is_err());
    assert!(TimeStep::try_new(Seconds::from_seconds(-0.01)).is_err());
    assert_eq!(
        MotorLag::try_new(Seconds::from_seconds(-1.0)),
        Err(TimingError::InvalidMotorLag)
    );
    assert!(MotorLag::try_new(Seconds::ZERO).is_ok());
}

#[test]
fn drive_delivers_queued_command_intact() {
    let mut drive = Drive::<1>::default();
    let initial_authority = CurrentAuthority::symmetric(Current::from_amps(10.0)).unwrap();
    let dt = TimeStep::try_new(Seconds::from_seconds(0.01)).unwrap();
    let queued = FiniteCurrent::try_new(Current::from_amps(4.0)).unwrap();
    let first = drive.advance(queued, initial_authority, dt, MotorLag::ZERO);
    assert_eq!(first.end().as_amps().to_bits(), 0.0f64.to_bits());
    assert!(!first.is_limited());

    let tighter_authority = CurrentAuthority::symmetric(Current::from_amps(5.0)).unwrap();
    let second = drive.advance(FiniteCurrent::ZERO, tighter_authority, dt, MotorLag::ZERO);
    assert_eq!(second.end().as_amps().to_bits(), 4.0f64.to_bits());
    assert_eq!(
        second.mean().as_amps().to_bits(),
        second.end().as_amps().to_bits()
    );
    assert!(!second.is_limited());

    let over_limit = FiniteCurrent::try_new(Current::from_amps(8.0)).unwrap();
    let third = drive.advance(over_limit, tighter_authority, dt, MotorLag::ZERO);
    assert_eq!(third.end().as_amps().to_bits(), 0.0f64.to_bits());
    assert!(!third.is_limited());

    let fourth = drive.advance(FiniteCurrent::ZERO, tighter_authority, dt, MotorLag::ZERO);
    assert_eq!(fourth.end().as_amps().to_bits(), 5.0f64.to_bits());
    assert_eq!(fourth.mean().as_amps().to_bits(), 5.0f64.to_bits());
    assert!(fourth.is_limited());
}

#[test]
fn current_authority_clamp_clamps_finite_currents_and_rejects_nan_upfront() {
    let authority =
        CurrentAuthority::try_new(Current::from_amps(-3.0), Current::from_amps(5.0)).unwrap();
    for (input, expected) in [
        (-8.0_f64, -3.0_f64),
        (-3.0, -3.0),
        (2.5, 2.5),
        (5.0, 5.0),
        (8.0, 5.0),
    ] {
        let finite = FiniteCurrent::try_new(Current::from_amps(input)).unwrap();
        let clamped = authority.clamp(finite);
        assert_eq!(clamped.current().as_amps().to_bits(), expected.to_bits());
        assert!(authority.contains(clamped.current()));
    }
    assert_eq!(
        FiniteCurrent::try_new(Current::from_amps(f64::NAN)),
        Err(TimingError::NonFiniteCurrent)
    );
}
