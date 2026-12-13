use super::{Bounds, Controller, Observation};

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
    let mut last = 0.;
    for _ in 0..10_000 {
        let sample = Observation {
            pitch: draw() * 0.19,
            rate: draw() * 2.,
            speed: draw(),
            iq: draw() * 45.,
            dt: 0.00185 + draw() * 0.0002,
        };
        let mirror = Observation {
            pitch: -sample.pitch,
            rate: -sample.rate,
            speed: -sample.speed,
            iq: -sample.iq,
            dt: sample.dt,
        };
        let caps = Bounds {
            low: -30. + draw() * 29.,
            high: 30. + draw() * 29.,
        };
        let opposite = Bounds {
            low: -caps.high,
            high: -caps.low,
        };
        let amps = forward.update(sample, last, caps).unwrap();
        let mirrored = reverse.update(mirror, -last, opposite).unwrap();
        assert!((caps.low..=caps.high).contains(&amps));
        assert!((opposite.low..=opposite.high).contains(&mirrored));
        assert!((amps + mirrored).abs() < 1e-5);
        last = amps;
    }
}
