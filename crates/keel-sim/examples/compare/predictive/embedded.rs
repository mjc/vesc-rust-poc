//! Compare the embedded bench controller with the original f64 solver.
use super::Predictive;
use keel_core::balance::{Bounds, Controller, Observation};

fn observe(pitch: f32, rate: f32, speed: f32, iq: f32) -> Observation {
    Observation {
        pitch,
        rate,
        speed,
        iq,
        dt: 0.002,
    }
}

#[test]
fn constrained_moves_follow_the_host_solver_with_delivered_feedback() {
    let mut control = Controller::default();
    let mut reference = Predictive::default();
    let mut prev = 0.;
    let mut peak = 0_f64;
    for tick in 0_u16..2500 {
        let t = f32::from(tick) * 0.002;
        let wave = (t * 8.).sin();
        let sample = observe(
            0.04 * wave,
            0.32 * (t * 8.).cos(),
            1. + 0.25 * (3. * t).sin(),
            5. * wave,
        );
        let rotor = f64::from(sample.speed) / 0.1325 - f64::from(sample.rate);
        let expected = reference.command(
            sample.pitch.into(),
            sample.rate.into(),
            rotor,
            sample.iq.into(),
        );
        prev = control
            .update(sample, prev, Bounds::try_symmetric(60.).unwrap())
            .unwrap();
        peak = peak.max((expected - f64::from(prev)).abs());
    }
    assert!(peak < 0.08, "peak command error {peak}");
}

#[test]
fn solves_large_pitch_cases_where_the_tangent_breaks_down() {
    for sign in [-1_f32, 1.] {
        let s = observe(0.05 * sign, 0.5 * sign, 0., -10. * sign);
        let exact = Predictive::default().command(s.pitch.into(), s.rate.into(), 0., s.iq.into());
        let estimate = Controller::default()
            .update(s, 0., Bounds::try_symmetric(60.).unwrap())
            .unwrap();
        assert!(
            (exact - f64::from(estimate)).abs() < 0.02,
            "{exact} vs {estimate}"
        );
    }
}

fn fixture() -> (
    keel_core::lifecycle::Envelope,
    keel_core::lifecycle::Electrical,
) {
    use keel_core::lifecycle::{Electrical, Envelope, RawElectrical, RawEnvelope};
    let envelope = Envelope::parse(RawEnvelope {
        drive_a: 25.,
        brake_a: 18.,
        min_v: 45.,
        max_v: 65.,
        max_motor_c: 85.,
        max_fet_c: 75.,
        max_abs_duty: 0.8,
    })
    .unwrap();
    let electrical = Electrical::parse(RawElectrical {
        volts: 59.9,
        motor_c: 25.,
        fet_c: 30.,
        duty: 0.,
        traction: true,
        firmware_fault: false,
    })
    .unwrap();
    (envelope, electrical)
}

#[test]
#[expect(
    clippy::cast_possible_truncation,
    reason = "The device consumes single-precision samples from the independent double-precision plant"
)]
fn engage_recover_and_dismount_at_bench_cadences() {
    use keel_core::lifecycle::{Bench, Decision, Frame, Pads, Stop};
    use keel_sim::timing::{Drive, Sensor};
    let (envelope, electrical) = fixture();
    for interval in [1770_u16, 2000] {
        for sign in [-1., 1.] {
            let mut bench = Bench::default();
            let mut motor = Drive::<3>::default();
            let mut sensors = Sensor::<_, 2>::default();
            let mut pitch = 0_f64;
            let mut rate = 0_f64;
            let mut speed = 0_f64;
            let mut mean = 0_f64;
            let mut peak = 0_f64;
            let mut prev = 0_f32;
            let mut time = u32::MAX - 300_000;
            let mut currents = Vec::new();
            for k in 0..1300 {
                let us = if k % 2 == 0 {
                    interval + 60
                } else {
                    interval - 60
                };
                let dt = f64::from(us) * 1e-6;
                time = time.wrapping_add(u32::from(us));
                let obs = Observation {
                    pitch: pitch as f32,
                    rate: rate as f32,
                    speed: speed as f32,
                    iq: mean as f32,
                    dt: dt as f32,
                };
                let Some(delayed) = sensors.sample(k, Some((time, obs))) else {
                    continue;
                };
                let (acquired_us, sample) = delayed.value;
                let pads = if (80..1200).contains(&k) {
                    Pads::Both
                } else {
                    Pads::Released
                };
                let frame = Frame {
                    sample,
                    vertical: 0.,
                    roll: 0.,
                    acquired_us,
                    pads,
                    protection: envelope.check(electrical, sample.speed),
                };
                let decision = bench.tick(frame, time, prev);
                if k == 1200 {
                    assert_eq!(decision, Decision::Stopped(Stop::Contact));
                }
                prev = if let Decision::Request(amps) = decision {
                    assert!((155..1200).contains(&k));
                    amps
                } else {
                    assert!(!(200..1200).contains(&k), "{decision:?} at {k}");
                    0.
                };
                currents.push(prev);
                let applied = motor
                    .advance(f64::from(prev), (-18., 18.), dt, 0.002)
                    .unwrap();
                mean = applied.mean;
                let load = if (250..325).contains(&k) {
                    sign * 8.
                } else {
                    0.
                };
                let torque = super::KT * mean;
                let alpha = (load - torque - 120. * pitch - 6. * rate) / 0.5;
                pitch += rate * dt + 0.5 * alpha * dt * dt;
                rate += alpha * dt;
                speed += torque * dt / (0.1325 * 88.42);
                peak = peak.max(pitch.abs());
                if k == 1199 {
                    assert!(
                        pitch.abs() < 0.001 && rate.abs() < 0.005,
                        "{interval} {pitch} {rate}"
                    );
                }
            }
            assert!(peak > 0.001 && peak < 0.055, "{peak}");
            assert!(currents.iter().any(|&i| f64::from(i) * sign > 3.));
            assert!(
                currents
                    .iter()
                    .rev()
                    .take(100)
                    .all(|i| i.abs() < f32::EPSILON)
            );
            eprintln!(
                "step {interval} us direction {sign} peak {:.3} deg",
                peak.to_degrees()
            );
        }
    }
}
