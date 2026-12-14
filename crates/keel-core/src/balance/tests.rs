use super::{Bounds, BoundsError, Controller, Observation};
use vescpkg_rs_units::{Angle, AngularVelocity, Current, Speed, VescSeconds};

#[test]
fn bounds_parse_guarantees_ordered_ranges_and_symmetric_authority() {
    let parsed = Bounds::parse(-12.0, 18.0).unwrap();
    assert!((parsed.low() + 12.0).abs() < f32::EPSILON);
    assert!((parsed.high() - 18.0).abs() < f32::EPSILON);
    assert!(parsed.bidirectional());
    assert!(!Bounds::parse(0.0, 3.0).unwrap().bidirectional());
    assert!(!Bounds::parse(-3.0, 0.0).unwrap().bidirectional());
    assert!((Bounds::try_symmetric(60.0).unwrap().low() + 60.0).abs() < f32::EPSILON);
    assert_eq!(Bounds::try_symmetric(0.0), Err(BoundsError::HighOutOfRange));
    assert_eq!(
        Bounds::try_symmetric(61.0),
        Err(BoundsError::HighOutOfRange)
    );
    assert_eq!(Bounds::try_symmetric(f32::NAN), Err(BoundsError::NonFinite));
    assert_eq!(
        Bounds::parse(f32::INFINITY, 1.0),
        Err(BoundsError::NonFinite)
    );
    assert_eq!(Bounds::parse(-61.0, 1.0), Err(BoundsError::LowOutOfRange));
    assert_eq!(Bounds::parse(-1.0, 61.0), Err(BoundsError::HighOutOfRange));
    assert_eq!(Bounds::parse(0.0, 0.0), Err(BoundsError::EmptyOrInverted));
}

#[test]
fn mirrored_histories_obey_changing_asymmetric_limits() {
    // Include large reversals while earlier requests are still in flight.
    let mut seed = 0xc4d8_0f84_u32;
    let mut draw = || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        f32::from(u16::try_from(seed >> 16).unwrap()) / 32767.5 - 1.
    };
    let mut forward = Controller::default();
    let mut reverse = Controller::default();
    let mut last = Current::ZERO;
    for _ in 0..10_000 {
        let sample = Observation {
            pitch: Angle::from_radians(draw() * 0.19),
            rate: AngularVelocity::from_radians_per_second(draw() * 2.),
            speed: Speed::from_meters_per_second(draw()),
            iq: Current::from_amps(draw() * 45.),
            dt: VescSeconds::from_seconds(0.00185 + draw() * 0.0002),
        };
        let mirror = Observation {
            pitch: -sample.pitch,
            rate: -sample.rate,
            speed: -sample.speed,
            iq: -sample.iq,
            dt: sample.dt,
        };
        let caps = Bounds::from_validated(-30. + draw() * 29., 30. + draw() * 29.);
        let opposite = Bounds::from_validated(-caps.high(), -caps.low());
        let amps = forward.update(sample, last, caps).unwrap();
        let mirrored = reverse.update(mirror, -last, opposite).unwrap();
        assert!((caps.low_current()..=caps.high_current()).contains(&amps));
        assert!((opposite.low_current()..=opposite.high_current()).contains(&mirrored));
        assert!((amps + mirrored).as_amps().abs() < 1e-5);
        last = amps;
    }
}
