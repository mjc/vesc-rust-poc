//! Compare the embedded bench controller with the original f64 solver.
use super::Predictive;
use keel_core::balance::{Bounds, Controller, Observation};
use vescpkg_rs_units as vesc_units;

fn observe(pitch: f32, rate: f32, speed: f32, iq: f32) -> Observation {
    Observation {
        pitch: vesc_units::Angle::from_radians(pitch),
        rate: vesc_units::AngularVelocity::from_radians_per_second(rate),
        speed: vesc_units::Speed::from_meters_per_second(speed),
        iq: vesc_units::Current::from_amps(iq),
        dt: vesc_units::VescSeconds::from_seconds(0.002),
    }
}

#[test]
fn constrained_moves_follow_the_host_solver_with_delivered_feedback() {
    let mut control = Controller::default();
    let mut reference = Predictive::default();
    let mut prev = vesc_units::Current::ZERO;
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
        let rotor = f64::from(sample.speed.as_meters_per_second()) / 0.1325
            - f64::from(sample.rate.as_radians_per_second());
        let expected = reference.command(
            sample.pitch.as_radians().into(),
            sample.rate.as_radians_per_second().into(),
            rotor,
            sample.iq.as_amps().into(),
        );
        prev = control
            .update(sample, prev, Bounds::try_symmetric(60.).unwrap())
            .unwrap();
        peak = peak.max((expected - f64::from(prev.as_amps())).abs());
    }
    assert!(peak < 0.08, "peak command error {peak}");
}

#[test]
fn solves_large_pitch_cases_where_the_tangent_breaks_down() {
    for sign in [-1_f32, 1.] {
        let s = observe(0.05 * sign, 0.5 * sign, 0., -10. * sign);
        let exact = Predictive::default().command(
            s.pitch.as_radians().into(),
            s.rate.as_radians_per_second().into(),
            0.,
            s.iq.as_amps().into(),
        );
        let estimate = Controller::default()
            .update(
                s,
                vesc_units::Current::ZERO,
                Bounds::try_symmetric(60.).unwrap(),
            )
            .unwrap();
        assert!(
            (exact - f64::from(estimate.as_amps())).abs() < 0.02,
            "{exact} vs {}",
            estimate.as_amps()
        );
    }
}

fn fixture() -> (
    keel_core::lifecycle::Envelope,
    keel_core::lifecycle::Electrical,
) {
    use keel_core::lifecycle::{Electrical, Envelope, RawElectrical, RawEnvelope};
    let envelope = Envelope::parse(RawEnvelope {
        drive: vesc_units::Current::from_amps(25.),
        brake: vesc_units::Current::from_amps(18.),
        min_voltage: vesc_units::Voltage::from_volts(45.),
        max_voltage: vesc_units::Voltage::from_volts(65.),
        max_motor_temp: vesc_units::Temperature::from_degrees_celsius(85.),
        max_fet_temp: vesc_units::Temperature::from_degrees_celsius(75.),
        max_abs_duty: 0.8,
    })
    .unwrap();
    let electrical = Electrical::parse(RawElectrical {
        volts: vesc_units::Voltage::from_volts(59.9),
        motor_temp: vesc_units::Temperature::from_degrees_celsius(25.),
        fet_temp: vesc_units::Temperature::from_degrees_celsius(30.),
        duty: 0.,
        traction: true,
        firmware_fault: false,
    })
    .unwrap();
    (envelope, electrical)
}

fn bench_step_us(k: u32, interval: u16) -> u16 {
    if k.is_multiple_of(2) {
        interval + 60
    } else {
        interval - 60
    }
}

fn bench_pads(k: u32) -> keel_core::lifecycle::Pads {
    if (80..1200).contains(&k) {
        keel_core::lifecycle::Pads::Both
    } else {
        keel_core::lifecycle::Pads::Released
    }
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "The device consumes single-precision samples from the independent double-precision plant"
)]
fn run_bench_cadence_case(interval: u16, sign: f64) {
    use keel_core::{
        SystemInstant, TickDuration,
        lifecycle::{Bench, Decision, Frame, Stop},
    };
    use keel_sim::{
        CurrentAuthority, FiniteCurrent, MotorLag, TimeStep,
        timing::{Drive, Sensor},
        units::{Current, Seconds},
    };
    let (envelope, electrical) = fixture();
    let authority = CurrentAuthority::symmetric(Current::from_amps(18.)).unwrap();
    let lag = MotorLag::try_new(Seconds::from_seconds(0.002)).unwrap();
    let mut bench = Bench::default();
    let mut motor = Drive::<3>::default();
    let mut sensors = Sensor::<_, 2>::default();
    let mut pitch = 0_f64;
    let mut rate = 0_f64;
    let mut speed = 0_f64;
    let mut mean = 0_f64;
    let mut peak = 0_f64;
    let mut prev = vesc_units::Current::ZERO;
    let mut time = SystemInstant::from_ticks(u32::MAX - 3_000);
    let mut currents = Vec::new();
    for k in 0..1300 {
        let us = bench_step_us(k, interval);
        let dt = f64::from(us) * 1e-6;
        time = time.wrapping_add(TickDuration::from_ticks(u32::from(us / 100)));
        let obs = Observation {
            pitch: vesc_units::Angle::from_radians(pitch as f32),
            rate: vesc_units::AngularVelocity::from_radians_per_second(rate as f32),
            speed: vesc_units::Speed::from_meters_per_second(speed as f32),
            iq: vesc_units::Current::from_amps(mean as f32),
            dt: vesc_units::VescSeconds::from_seconds(dt as f32),
        };
        let Some(delayed) = sensors.sample(k, Some((time, obs))) else {
            continue;
        };
        let (acquired, sample) = delayed.value;
        let frame = Frame {
            sample,
            vertical: vesc_units::Acceleration::ZERO,
            roll: vesc_units::Angle::ZERO,
            acquired,
            pads: bench_pads(k),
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
            vesc_units::Current::ZERO
        };
        currents.push(prev.as_amps());
        let applied = motor.advance(
            FiniteCurrent::try_new(Current::from_amps(f64::from(prev.as_amps()))).unwrap(),
            authority,
            TimeStep::try_new(Seconds::from_seconds(dt)).unwrap(),
            lag,
        );
        mean = applied.mean().as_amps();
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

#[test]
fn engage_recover_and_dismount_at_bench_cadences() {
    for interval in [1770_u16, 2000] {
        for sign in [-1., 1.] {
            run_bench_cadence_case(interval, sign);
        }
    }
}
