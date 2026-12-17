use super::*;
use vescpkg_rs_units::{Ratio, Resistance, Temperature, Voltage};

fn envelope(raw: RawEnvelope) -> Envelope {
    Envelope::parse(raw).unwrap()
}
fn electrical(raw: RawElectrical) -> Electrical {
    Electrical::parse(raw).unwrap()
}
fn supply(raw: RawSupply) -> Supply {
    Supply::parse(raw).unwrap()
}

#[test]
fn pintv_startup_matches_refloat_and_trail_handtest_feedback() {
    // First ten session 7 inputs, nose-down positive. Expected amps from
    // Refloat e96ddab pid_control at 500 Hz and Float Out Boy's HandTest
    // balance loop at measured dt. Both use 30 deg/s centering and zero Ki.
    let mut feedback = crate::ride::Ride::default();
    for (pitch, rate, dt, refloat, trail) in [
        (-0.01736, 0., 0.001_749, 0., 0.),
        (-0.01736, 0., 0.002_044, -0.31429, -0.32594),
        (-0.01737, -0.003, 0.001_930, -0.87148, -0.87316),
        (-0.01734, 0.0139, 0.001_951, -1.42340, -1.42286),
        (-0.01732, 0.0139, 0.001_893, -2.11437, -2.09415),
        (-0.01728, 0.0256, 0.001_893, -2.79861, -2.76397),
        (-0.01724, 0.0192, 0.002_272, -3.69564, -3.79110),
        (-0.01718, 0.0267, 0.001_978, -4.57067, -4.64809),
        (-0.01716, 0.0085, 0.001_879, -5.21399, -5.24920),
        (-0.01714, 0.0053, 0.001_914, -5.68694, -5.70382),
    ] {
        let s = Observation {
            pitch: Angle::from_radians(pitch),
            rate: AngularVelocity::from_radians_per_second(rate),
            dt: VescSeconds::from_seconds(dt),
            ..frame().sample
        };
        let amps = feedback
            .update(s, Acceleration::ZERO, Bounds::try_symmetric(7.).unwrap())
            .unwrap();
        assert!((amps.as_amps() - trail).abs() < 0.0001);
        assert!((amps.as_amps() - refloat).abs() < 0.1);
    }
}

#[test]
fn free_deck_returns_to_level_and_centering_resets_on_contact_loss() {
    for sign in [-1., 1.] {
        let mut handtest = Handtest::default();
        let mut f = frame();
        f.sample.pitch = Angle::from_radians(sign * 0.01);
        f.protection = Protection::Available(Bounds::try_symmetric(7.).unwrap());
        let mut issued = Current::ZERO;
        let mut first = None;
        for k in 0..500 {
            f.pads = if k < 55 { Pads::Released } else { Pads::Both };
            f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
            match handtest.tick(f, f.acquired, issued) {
                Decision::Request(a) => {
                    first.get_or_insert(a);
                    issued = a;
                }
                _ if k < 130 => continue,
                other => panic!("{other:?}"),
            }
            // Equal and opposite torques, no external hand or ankle torque.
            let s = &mut f.sample;
            let dt = s.dt.as_seconds();
            let iq = s.iq.as_amps() + 0.5 * (issued.as_amps() - s.iq.as_amps());
            s.iq = Current::from_amps(iq);
            let torque = 0.62775 * iq;
            s.speed = Speed::from_meters_per_second(
                s.speed.as_meters_per_second() + dt * 0.1325 * torque / 0.06,
            );
            s.pitch = Angle::from_radians(
                s.pitch.as_radians()
                    + dt * (s.rate.as_radians_per_second() - 0.5 * dt * torque / 0.5),
            );
            s.rate = AngularVelocity::from_radians_per_second(
                s.rate.as_radians_per_second() - dt * torque / 0.5,
            );
            assert!(s.speed.abs() < Handtest::SPEED_LIMIT);
        }
        assert!(
            f.sample.pitch.as_radians().abs() < 0.0001
                && f.sample.rate.as_radians_per_second().abs() < 0.001
        );
        assert!(f.sample.speed.as_meters_per_second().abs() < 0.001);
        // Hold off level, release under load, then engage again from rest.
        f.sample.pitch = Angle::from_radians(sign * 0.01);
        f.sample.iq = Current::from_amps(sign * 5.);
        for _ in 0..40 {
            f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
            let Decision::Request(a) = handtest.tick(f, f.acquired, issued) else {
                panic!("lost engagement");
            };
            issued = a;
        }
        assert!(issued.as_amps() * sign > 6.99);
        f.pads = Pads::One;
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        assert_eq!(
            handtest.tick(f, f.acquired, issued),
            Decision::Stopped(Stop::Contact)
        );
        f.sample.iq = Current::ZERO;
        f.sample.rate = AngularVelocity::ZERO;
        f.sample.speed = Speed::ZERO;
        for k in 0..=130 {
            f.pads = if k < 55 { Pads::Released } else { Pads::Both };
            f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
            let result = handtest.tick(f, f.acquired, Current::ZERO);
            if k == 130 {
                assert_eq!(result, Decision::Request(first.unwrap()));
            }
        }
    }
}

fn frame() -> Frame {
    Frame {
        sample: Observation {
            pitch: Angle::from_radians(0.01),
            rate: AngularVelocity::ZERO,
            speed: Speed::ZERO,
            iq: Current::ZERO,
            dt: VescSeconds::from_seconds(0.002),
        },
        vertical: Acceleration::ZERO,
        roll: Angle::ZERO,
        acquired: SystemInstant::from_ticks(0),
        pads: Pads::Released,
        protection: Protection::Available(Bounds::parse(-15., 25.).unwrap()),
    }
}

fn run(bench: &mut Bench, frame: &mut Frame, n: usize) -> Decision {
    let mut decision = Decision::Waiting;
    for _ in 0..n {
        frame.acquired = frame.acquired.wrapping_add(TickDuration::from_ticks(20));
        decision = bench.tick(*frame, frame.acquired, Current::ZERO);
    }
    decision
}

fn run_rolling(rolling: &mut Rolling, frame: &mut Frame, n: usize) -> Decision {
    let mut decision = Decision::Waiting;
    for _ in 0..n {
        frame.acquired = frame.acquired.wrapping_add(TickDuration::from_ticks(20));
        decision = rolling.tick(*frame, frame.acquired, Ratio::ZERO);
    }
    decision
}

fn engaged() -> (Bench, Frame) {
    let mut bench = Bench::default();
    let mut f = frame();
    f.acquired = SystemInstant::from_ticks(u32::MAX - 2_000);
    assert_eq!(run(&mut bench, &mut f, 55), Decision::Ready);
    f.pads = Pads::Both;
    assert_eq!(run(&mut bench, &mut f, 70), Decision::Settling);
    assert!(matches!(
        run(&mut bench, &mut f, 10),
        Decision::Request(i) if i > Current::ZERO
    ));
    (bench, f)
}

fn rolling_engaged() -> (Rolling, Frame) {
    let mut runtime = Rolling::default();
    let mut f = frame();
    for _ in 0..55 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        runtime.tick(f, f.acquired, Ratio::FULL);
    }
    f.pads = Pads::Both;
    for _ in 0..76 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        runtime.tick(f, f.acquired, Ratio::FULL);
    }
    for _ in 0..5 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        if matches!(
            runtime.tick(f, f.acquired, Ratio::FULL),
            Decision::Request(_)
        ) {
            return (runtime, f);
        }
    }
    panic!("rolling fixture did not engage");
}

#[test]
fn require_release_then_continuous_level_contact_even_after_clock_wrap() {
    let mut bench = Bench::default();
    let mut f = frame();
    f.pads = Pads::Both;
    assert_eq!(run(&mut bench, &mut f, 500), Decision::Waiting);
    f.pads = Pads::Released;
    assert_eq!(run(&mut bench, &mut f, 55), Decision::Ready);
    f.pads = Pads::One;
    assert_eq!(run(&mut bench, &mut f, 100), Decision::Ready);
    f.pads = Pads::Both;
    f.sample.pitch = Angle::from_radians(0.09);
    assert_eq!(run(&mut bench, &mut f, 120), Decision::Waiting);
    f.sample.pitch = Angle::ZERO;
    assert_eq!(run(&mut bench, &mut f, 120), Decision::Waiting);
    let (mut bench, mut f) = engaged();
    f.pads = Pads::One;
    assert_eq!(run(&mut bench, &mut f, 1), Decision::Stopped(Stop::Contact));
    f.pads = Pads::Both;
    assert_eq!(run(&mut bench, &mut f, 150), Decision::Waiting);
}

#[test]
fn every_rejection_requires_a_new_release() {
    for (fault, reason) in [
        (0, Stop::Timing),
        (1, Stop::Timing),
        (2, Stop::Limit(RollingLimit::Invalid)),
        (3, Stop::Attitude),
        (4, Stop::Contact),
        (5, Stop::Sensor),
        (6, Stop::Limit(RollingLimit::Invalid)),
        (7, Stop::Speed),
        (8, Stop::Timing),
        (9, Stop::Timing),
        (10, Stop::Sensor),
    ] {
        let (mut bench, mut f) = engaged();
        let mut bad = f;
        bad.acquired = bad.acquired.wrapping_add(TickDuration::from_ticks(20));
        let mut now = bad.acquired;
        match fault {
            0 => bad.acquired = f.acquired,
            1 => now = now.wrapping_add(TickDuration::from_ticks(60)),
            2 | 6 => bad.protection = Protection::Blocked(RollingLimit::Invalid),
            3 => bad.roll = Angle::from_radians(0.5),
            4 => bad.pads = Pads::Invalid,
            5 => bad.sample.rate = AngularVelocity::from_radians_per_second(f32::NAN),
            7 => bad.sample.speed = Speed::from_meters_per_second(3.),
            8 => bad.sample.dt = VescSeconds::ZERO,
            9 => bad.acquired = bad.acquired.wrapping_add(TickDuration::from_ticks(1)),
            _ => bad.sample.iq = Current::from_amps(f32::INFINITY),
        }
        assert_eq!(
            bench.tick(bad, now, Current::ZERO),
            Decision::Stopped(reason)
        );
        f.acquired = now;
        assert_eq!(run(&mut bench, &mut f, 200), Decision::Waiting);
    }
}

#[test]
fn asymmetric_limits_follow_each_sample_and_drop_out_on_lost_authority() {
    let (mut bench, mut f) = engaged();
    f.protection = Protection::Available(Bounds::parse(-1., 3.).unwrap());
    for i in 0..300 {
        f.sample.pitch = Angle::from_radians(if i % 2 == 0 { 0.12 } else { -0.12 });
        assert!(matches!(
            run(&mut bench, &mut f, 1),
            Decision::Request(a) if (Current::from_amps(-1.0)..=Current::from_amps(3.)).contains(&a)
        ));
    }
    assert!(Bounds::try_symmetric(0.).is_err());
}

#[test]
fn stalled_stream_cancels_and_stale_arrivals_cannot_rearm() {
    let (mut bench, f) = engaged();
    assert_eq!(
        bench.expire(f.acquired.wrapping_add(TickDuration::from_ticks(30))),
        None
    );
    assert_eq!(
        bench.expire(f.acquired.wrapping_add(TickDuration::from_ticks(31))),
        Some(Stop::Timing)
    );
    let mut next = f;
    assert_eq!(run(&mut bench, &mut next, 200), Decision::Waiting);
}

#[test]
fn protection_checks_each_sensor_and_maps_direction_at_standstill() {
    let ok = envelope(RawEnvelope {
        drive: Current::from_amps(25.),
        brake: Current::from_amps(15.),
        min_voltage: Voltage::from_volts(48.),
        max_voltage: Voltage::from_volts(65.),
        max_motor_temp: Temperature::from_degrees_celsius(80.),
        max_fet_temp: Temperature::from_degrees_celsius(70.),
        max_abs_duty: 0.7,
    });
    let sample_raw = RawElectrical {
        volts: Voltage::from_volts(60.),
        motor_temp: Temperature::from_degrees_celsius(24.),
        fet_temp: Temperature::from_degrees_celsius(30.),
        duty: 0.1,
        traction: true,
        firmware_fault: false,
    };
    let sample = electrical(sample_raw);
    for (speed, low, high) in [(0., -15., 15.), (0.5, -15., 25.), (-0.5, -25., 15.)] {
        let Protection::Available(bounds) = ok.check(sample, Speed::from_meters_per_second(speed))
        else {
            panic!("unexpected inhibition")
        };
        assert!((bounds.low() - low).abs() < 1e-6 && (bounds.high() - high).abs() < 1e-6);
    }
    for bad in [
        electrical(RawElectrical {
            volts: Voltage::from_volts(47.),
            ..sample_raw
        }),
        electrical(RawElectrical {
            volts: Voltage::from_volts(66.),
            ..sample_raw
        }),
        electrical(RawElectrical {
            motor_temp: Temperature::from_degrees_celsius(80.),
            ..sample_raw
        }),
        electrical(RawElectrical {
            fet_temp: Temperature::from_degrees_celsius(70.),
            ..sample_raw
        }),
        electrical(RawElectrical {
            duty: -0.8,
            ..sample_raw
        }),
        electrical(RawElectrical {
            traction: false,
            ..sample_raw
        }),
        electrical(RawElectrical {
            firmware_fault: true,
            ..sample_raw
        }),
    ] {
        assert!(matches!(ok.check(bad, Speed::ZERO), Protection::Blocked(_)));
    }
}

#[test]
fn envelope_parse_rejects_invalid_limits() {
    let raw = RawEnvelope {
        drive: Current::from_amps(25.0),
        brake: Current::from_amps(15.0),
        min_voltage: Voltage::from_volts(48.0),
        max_voltage: Voltage::from_volts(65.0),
        max_motor_temp: Temperature::from_degrees_celsius(80.0),
        max_fet_temp: Temperature::from_degrees_celsius(70.0),
        max_abs_duty: 0.7,
    };
    let parsed = Envelope::parse(raw).unwrap();
    assert!((parsed.drive_a() - 25.0).abs() < f32::EPSILON);
    assert!((parsed.brake_a() - 15.0).abs() < f32::EPSILON);
    assert_eq!(
        Envelope::parse(RawEnvelope {
            drive: Current::from_amps(f32::NAN),
            ..raw
        })
        .err(),
        Some(EnvelopeError::DriveOutOfRange)
    );
    assert_eq!(
        Envelope::parse(RawEnvelope {
            brake: Current::ZERO,
            ..raw
        })
        .err(),
        Some(EnvelopeError::BrakeOutOfRange)
    );
    assert_eq!(
        Envelope::parse(RawEnvelope {
            min_voltage: Voltage::from_volts(f32::INFINITY),
            ..raw
        })
        .err(),
        Some(EnvelopeError::VoltageBoundsOutOfRange)
    );
    assert_eq!(
        Envelope::parse(RawEnvelope {
            max_voltage: Voltage::from_volts(48.0),
            ..raw
        })
        .err(),
        Some(EnvelopeError::VoltageBoundsOutOfRange)
    );
    assert_eq!(
        Envelope::parse(RawEnvelope {
            max_motor_temp: Temperature::from_degrees_celsius(-40.0),
            ..raw
        })
        .err(),
        Some(EnvelopeError::MotorTempLimitOutOfRange)
    );
    assert_eq!(
        Envelope::parse(RawEnvelope {
            max_fet_temp: Temperature::from_degrees_celsius(f32::INFINITY),
            ..raw
        })
        .err(),
        Some(EnvelopeError::FetTempLimitOutOfRange)
    );
    assert_eq!(
        Envelope::parse(RawEnvelope {
            max_abs_duty: 0.0,
            ..raw
        })
        .err(),
        Some(EnvelopeError::DutyLimitOutOfRange)
    );
}

#[test]
fn supply_parse_rejects_nonfinite_currents_and_resistance() {
    let raw = RawSupply {
        discharge: Current::from_amps(18.0),
        charge: Current::from_amps(5.0),
        resistance: Resistance::from_ohms(0.04),
    };
    let parsed = Supply::parse(raw).unwrap();
    assert!((parsed.discharge_a() - 18.0).abs() < f32::EPSILON);
    assert!((parsed.charge_a() - 5.0).abs() < f32::EPSILON);
    assert_eq!(
        Supply::parse(RawSupply {
            discharge: Current::from_amps(f32::NAN),
            ..raw
        })
        .err(),
        Some(SupplyError::DischargeOutOfRange)
    );
    assert_eq!(
        Supply::parse(RawSupply {
            discharge: Current::from_amps(f32::INFINITY),
            ..raw
        })
        .err(),
        Some(SupplyError::DischargeOutOfRange)
    );
    assert_eq!(
        Supply::parse(RawSupply {
            charge: Current::from_amps(f32::NAN),
            ..raw
        })
        .err(),
        Some(SupplyError::ChargeOutOfRange)
    );
    assert_eq!(
        Supply::parse(RawSupply {
            charge: Current::from_amps(f32::INFINITY),
            ..raw
        })
        .err(),
        Some(SupplyError::ChargeOutOfRange)
    );
    assert_eq!(
        Supply::parse(RawSupply {
            resistance: Resistance::from_ohms(f32::NAN),
            ..raw
        })
        .err(),
        Some(SupplyError::ResistanceOutOfRange)
    );
}

#[test]
fn electrical_parse_rejects_nonfinite_telemetry() {
    let raw = RawElectrical {
        volts: Voltage::from_volts(60.0),
        motor_temp: Temperature::from_degrees_celsius(24.0),
        fet_temp: Temperature::from_degrees_celsius(30.0),
        duty: 0.1,
        traction: true,
        firmware_fault: false,
    };
    let parsed = Electrical::parse(raw).unwrap();
    assert!((parsed.volts() - 60.0).abs() < f32::EPSILON);
    assert!(parsed.traction());
    assert!(!parsed.firmware_fault());
    assert_eq!(
        Electrical::parse(RawElectrical {
            volts: Voltage::from_volts(f32::NAN),
            ..raw
        })
        .err(),
        Some(ElectricalError::NonFinite)
    );
    assert_eq!(
        Electrical::parse(RawElectrical {
            motor_temp: Temperature::from_degrees_celsius(f32::INFINITY),
            ..raw
        })
        .err(),
        Some(ElectricalError::NonFinite)
    );
    assert_eq!(
        Electrical::parse(RawElectrical {
            fet_temp: Temperature::from_degrees_celsius(f32::NAN),
            ..raw
        })
        .err(),
        Some(ElectricalError::NonFinite)
    );
    assert_eq!(
        Electrical::parse(RawElectrical {
            duty: f32::INFINITY,
            ..raw
        })
        .err(),
        Some(ElectricalError::NonFinite)
    );
}

#[test]
fn acquisition_age_and_callback_expiry_use_separate_clocks() {
    let mut bench = Bench::default();
    let mut f = frame();
    f.acquired = SystemInstant::from_ticks(u32::MAX - 20);
    let arrival = f.acquired.wrapping_add(TickDuration::from_ticks(40));
    assert_eq!(bench.tick(f, arrival, Current::ZERO), Decision::Waiting);
    assert_eq!(
        bench.expire(arrival.wrapping_add(TickDuration::from_ticks(30))),
        None
    );
    assert_eq!(
        bench.expire(arrival.wrapping_add(TickDuration::from_ticks(31))),
        Some(Stop::Timing)
    );
    assert_eq!(
        bench.tick(
            f,
            arrival.wrapping_add(TickDuration::from_ticks(1)),
            Current::ZERO
        ),
        Decision::Stopped(Stop::Timing)
    );

    let (mut bench, mut f) = engaged();
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
    assert_eq!(
        bench.tick(
            f,
            f.acquired.wrapping_add(TickDuration::from_ticks(11)),
            Current::ZERO
        ),
        Decision::Stopped(Stop::Timing)
    );
}

#[test]
fn pintv_callback_jitter_preserves_the_solver_input() {
    let (mut jittered, mut f) = engaged();
    let (mut aligned, mut reference) = engaged();
    // IMU periods (us) and quantized 100 us callback arrival gaps from the end of
    // handtest 4. The fifth pair is a synthetic catch-up to avoid clock drift on repeats.
    let intervals = [
        (1718_u16, 17_u32),
        (1826, 18),
        (1847, 19),
        (1688, 20),
        (2121, 18),
    ];
    let mut issued = Current::ZERO;
    for (period, gap_ticks) in intervals.into_iter().cycle().take(160) {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(gap_ticks));
        reference.acquired = reference
            .acquired
            .wrapping_add(TickDuration::from_ticks((u32::from(period) + 50) / 100));
        f.sample.dt = VescSeconds::from_seconds(f32::from(period) / 1e6);
        reference.sample.dt = f.sample.dt;
        let actual = jittered.tick(f, f.acquired, issued);
        assert_eq!(actual, aligned.tick(reference, reference.acquired, issued));
        let Decision::Request(amps) = actual else {
            panic!("unexpected {actual:?}")
        };
        issued = amps;
    }
}

#[test]
fn individual_sensor_callback_and_worker_deadlines_remain_mandatory() {
    for (dt, gap, wait) in [
        (f32::NAN, 20, 0),
        (0.000_499, 20, 0),
        (0.003_001, 20, 0),
        (0.002, 4, 0),
        (0.002, 31, 0),
        (0.002, 20, 11),
    ] {
        let (mut bench, mut f) = engaged();
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(gap));
        f.sample.dt = VescSeconds::from_seconds(dt);
        assert_eq!(
            bench.tick(
                f,
                f.acquired.wrapping_add(TickDuration::from_ticks(wait)),
                Current::from_amps(1.)
            ),
            Decision::Stopped(Stop::Timing)
        );
        f.sample.dt = VescSeconds::from_seconds(0.002);
        assert_eq!(run(&mut bench, &mut f, 110), Decision::Waiting);
    }
}

#[test]
fn delayed_worker_on_previous_tick_cannot_mask_a_callback_gap() {
    let (mut bench, mut f) = engaged();
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
    let arrival = f.acquired.wrapping_add(TickDuration::from_ticks(5));
    assert!(matches!(
        bench.tick(f, arrival, Current::ZERO),
        Decision::Request(_)
    ));
    // The worker sees only 26 ticks (2.6 ms) between jobs. The package missed its
    // independent 30-tick (3 ms) acquisition deadline.
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(31));
    assert_eq!(
        bench.tick(f, f.acquired, Current::ZERO),
        Decision::Stopped(Stop::Timing)
    );
}

#[test]
fn handtest_uses_ride_control_and_only_limits_current() {
    for sign in [-1., 1.] {
        let mut f = frame();
        f.protection = Protection::Available(Bounds::try_symmetric(60.).unwrap());
        f.sample.pitch = Angle::ZERO;
        let mut bench = Handtest::default();
        let mut ride = Ride::default();
        let mut issued = Current::ZERO;
        for k in 0..=190 {
            f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
            f.pads = if k < 55 { Pads::Released } else { Pads::Both };
            if k > 130 {
                f.sample.pitch = Angle::from_radians(sign * if k < 160 { 0.002 } else { 0.02 });
                f.sample.speed = Speed::from_meters_per_second(sign * 0.55);
                f.vertical = Acceleration::from_meters_per_second_squared(1.75);
            }
            let output = bench.tick(f, f.acquired, issued);
            if k < 130 {
                continue;
            }
            let full = ride
                .update(f.sample, f.vertical, Bounds::try_symmetric(60.).unwrap())
                .unwrap();
            let Decision::Request(amps) = output else {
                panic!("{output:?}")
            };
            if k < 160 {
                assert_eq!(amps.as_amps().to_bits(), full.as_amps().to_bits());
            }
            assert!(amps.abs() <= Handtest::CURRENT_LIMIT);
            if k == 190 {
                assert!(sign * amps.as_amps() > 6.99 && sign * full.as_amps() > 20.);
            }
            issued = amps;
        }
    }
}

#[test]
fn rolling_mount_carve_and_heel_lift_across_clock_wrap() {
    for direction in [-1., 1.] {
        let mut runtime = Rolling::default();
        let mut f = frame();
        f.acquired = SystemInstant::from_ticks(u32::MAX - 4_500);
        let mut step = |mut f: Frame, steps: u32| {
            let mut result = Decision::Waiting;
            for _ in 0..steps {
                f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
                result = runtime.tick(f, f.acquired, Ratio::FULL);
            }
            result
        };
        f.sample.pitch = Angle::from_radians(0.34);
        assert_eq!(step(f, 52), Decision::Ready);
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(1_040));
        f.pads = Pads::Both;
        f.sample.pitch = Angle::ZERO;
        assert_eq!(step(f, 76), Decision::Request(Current::ZERO));
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(1_520));
        f.sample.speed = Speed::from_meters_per_second(4. * direction);
        f.roll = Angle::from_radians(0.35);
        f.pads = Pads::One;
        f.sample.pitch = Angle::from_radians(0.012 * direction);
        assert!(matches!(
            step(f, 220),
            Decision::Request(a) if a.as_amps() * direction > 7.
        ));
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(4_400));
        f.sample.speed = Speed::ZERO;
        f.roll = Angle::ZERO;
        assert!(matches!(step(f, 125), Decision::Request(_)));
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(2_500));
        assert_eq!(step(f, 1), Decision::Stopped(Stop::Contact));
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        f.pads = Pads::Both;
        assert_eq!(step(f, 150), Decision::Waiting);
    }
}

#[test]
fn pack_authority_uses_relative_rotor_speed_and_preserves_signed_power_limits() {
    let supply = supply(RawSupply {
        discharge: Current::from_amps(18.),
        charge: Current::from_amps(5.),
        resistance: Resistance::from_ohms(0.04),
    });
    for direction in [-1., 1.] {
        for i in 0_u16..=200 {
            let omega = direction * f32::from(i);
            let caps = supply
                .limit(Bounds::try_symmetric(60.).unwrap(), 57., omega)
                .unwrap();
            for j in -20_i16..=20 {
                let amps = (f32::from(j) * 3.).clamp(caps.low(), caps.high());
                let power = 0.62775 * omega * amps + 1.5 * 0.04 * amps * amps;
                assert!((-285.001..=1026.001).contains(&power));
            }
            if i == 0 {
                assert!(caps.high() >= 59.99 && caps.low() <= -59.99);
            }
            if i == 200 {
                assert!(
                    caps.high() > 2. && caps.low() < -2. && caps.high() < 9. && caps.low() > -9.
                );
            }
        }
    }
    assert!(
        supply
            .limit(Bounds::try_symmetric(40.).unwrap(), f32::NAN, 0.)
            .is_none()
    );
}

#[test]
fn duty_warning_slews_a_mirrored_reference_without_cutting_feedback() {
    for sign in [-1., 1.] {
        let mut f = frame();
        let mut runtime = Rolling::default();
        f.sample.pitch = Angle::ZERO;
        for k in 0..=130 {
            f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
            f.pads = if k < 55 { Pads::Released } else { Pads::Both };
            runtime.tick(f, f.acquired, Ratio::FULL);
        }
        f.sample.speed = Speed::from_meters_per_second(sign * 6.);
        let envelope = envelope(RawEnvelope {
            drive: Current::from_amps(40.),
            brake: Current::from_amps(30.),
            min_voltage: Voltage::from_volts(46.),
            max_voltage: Voltage::from_volts(63.),
            max_motor_temp: Temperature::from_degrees_celsius(80.),
            max_fet_temp: Temperature::from_degrees_celsius(75.),
            max_abs_duty: 0.95,
        });
        let e = electrical(RawElectrical {
            volts: Voltage::from_volts(58.),
            motor_temp: Temperature::from_degrees_celsius(34.),
            fet_temp: Temperature::from_degrees_celsius(28.),
            duty: sign * 0.81,
            traction: true,
            firmware_fault: false,
        });
        let supply = supply(RawSupply {
            discharge: Current::from_amps(20.),
            charge: Current::from_amps(5.),
            resistance: Resistance::from_ohms(0.04),
        });
        let (protection, margin) = envelope.rolling(e, supply, f.sample.speed);
        f.protection = protection;
        assert!(margin.as_ratio().abs() < f32::EPSILON);
        for _ in 0..50 {
            f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
            let Decision::Request(amps) = runtime.tick(f, f.acquired, margin) else {
                panic!()
            };
            assert!(amps.as_amps() * sign > 0.);
        }
        assert!((runtime.pushback_deg() - sign * 0.3).abs() < 0.001);
        f.pads = Pads::Released;
        f.sample.speed = Speed::from_meters_per_second(sign * 0.05);
        f.sample.pitch = Angle::from_radians(-sign * 0.25);
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        assert_eq!(
            runtime.tick(f, f.acquired, Ratio::FULL),
            Decision::Stopped(Stop::Contact)
        );
        assert!(runtime.pushback_deg().abs() < f32::EPSILON);
    }
}

#[test]
fn rolling_stop_and_expire_clear_history_while_preserving_ride_configuration() {
    use crate::ride::{BoardParams, EquilibriumMode, RawBoardParams};

    let params = BoardParams::parse(RawBoardParams {
        mode: EquilibriumMode::Integral,
        posture_gain_deg_per_grade: 15.,
        radius_m: 0.15,
        kt_nm_per_a: 0.72,
        mass_kg: 95.,
        ..BoardParams::pint().to_raw()
    })
    .expect("valid board params");
    let mut runtime = Rolling::with_params(params);
    let mut f = frame();
    f.sample.pitch = Angle::ZERO;
    for k in 0..=130 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        f.pads = if k < 55 { Pads::Released } else { Pads::Both };
        runtime.tick(f, f.acquired, Ratio::FULL);
    }
    f.sample.pitch = Angle::from_radians(0.02);
    for _ in 0..100 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        assert!(matches!(
            runtime.tick(f, f.acquired, Ratio::FULL),
            Decision::Request(_)
        ));
    }
    assert!(runtime.equilibrium_amps() > 0.5);

    // Stop via attitude limit must clear dynamic state while keeping Integral mode and posture gain.
    f.sample.pitch = Angle::from_radians(0.35);
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
    assert_eq!(
        runtime.tick(f, f.acquired, Ratio::FULL),
        Decision::Stopped(Stop::Attitude)
    );
    assert!(runtime.equilibrium_amps().abs() < f32::EPSILON);
    assert_eq!(runtime.ride().mode(), EquilibriumMode::Integral);
    assert!((runtime.ride().posture_gain() - 15.).abs() < f32::EPSILON);
    assert_eq!(runtime.params(), params);

    // Watchdog expiry after receiving a fresh frame must also preserve configuration.
    f.sample.pitch = Angle::ZERO;
    f.pads = Pads::Released;
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
    assert_eq!(runtime.tick(f, f.acquired, Ratio::FULL), Decision::Waiting);
    assert_eq!(
        runtime.expire(f.acquired.wrapping_add(TickDuration::from_ticks(50))),
        Some(Stop::Timing)
    );
    assert_eq!(runtime.ride().mode(), EquilibriumMode::Integral);
    assert!((runtime.ride().posture_gain() - 15.).abs() < f32::EPSILON);
    assert_eq!(runtime.params(), params);
}

#[test]
fn rolling_pushback_retains_climb_equilibrium_and_uses_custom_heel_lift() {
    use crate::ride::{BoardParams, RawBoardParams};

    let params = BoardParams::parse(RawBoardParams {
        radius_m: 0.15,
        kt_nm_per_a: 0.72,
        mass_kg: 95.,
        posture_gain_deg_per_grade: 20.,
        ..BoardParams::pint().to_raw()
    })
    .expect("valid board params");
    let mut runtime = Rolling::with_params(params);
    assert!(
        (runtime.params().heel_lift_mps() - BoardParams::pint().heel_lift_mps() * 0.15 / 0.1325)
            .abs()
            < 1e-6
    );
    let mut f = frame();
    f.sample.pitch = Angle::ZERO;
    for k in 0..=130 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        f.pads = if k < 55 { Pads::Released } else { Pads::Both };
        runtime.tick(f, f.acquired, Ratio::FULL);
    }
    let climb = params.weight() * 0.05 * params.radius_m() / params.kt_nm_per_a();
    f.sample.speed = Speed::from_meters_per_second(3.);
    f.sample.iq = Current::from_amps(climb);
    for _ in 0..1500 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        assert!(matches!(
            runtime.tick(f, f.acquired, Ratio::FULL),
            Decision::Request(_)
        ));
    }
    let retained = runtime.equilibrium_amps();
    assert!(
        (retained - climb).abs() < 0.1,
        "climb equilibrium {retained}, expected {climb}"
    );
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
    let Decision::Request(with_pushback) = runtime.tick(f, f.acquired, Ratio::ZERO) else {
        panic!()
    };
    assert!(runtime.pushback_deg() > 0.);
    assert!((runtime.equilibrium_amps() - retained).abs() < 0.01);
    assert!(runtime.equilibrium_amps() <= 0.70 * 60.);
    assert!(
        runtime.attitude_amps() > 0.,
        "nose-up pushback should add positive nose-down-frame feedback"
    );
    let expected_attitude = 20. * runtime.pushback_deg() * (0.6075 / params.kt_nm_per_a());
    assert!(
        (runtime.attitude_amps() - expected_attitude).abs() < 1e-5,
        "optional posture must be shed while pushback is active: {} vs {expected_attitude}",
        runtime.attitude_amps()
    );
    assert!(
        with_pushback.as_amps() > retained,
        "pushback must add over retained climb support: {} <= {retained}",
        with_pushback.as_amps()
    );
}

#[test]
fn rolling_tolerates_two_timing_glitches_but_stops_on_third_or_long_gap() {
    let (mut runtime, mut f) = rolling_engaged();
    for _ in 0..2 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(40));
        f.sample.dt = VescSeconds::from_seconds(0.004);
        assert!(matches!(
            runtime.tick(f, f.acquired, Ratio::FULL),
            Decision::Request(_)
        ));
    }
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(40));
    assert_eq!(
        runtime.tick(f, f.acquired, Ratio::FULL),
        Decision::Stopped(Stop::Timing)
    );

    let (mut runtime, mut f) = rolling_engaged();
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(120));
    f.sample.dt = VescSeconds::from_seconds(0.010);
    assert_eq!(
        runtime.tick(f, f.acquired, Ratio::FULL),
        Decision::Stopped(Stop::Timing)
    );
}

#[test]
fn unload_during_settling_requires_fresh_pad_release() {
    let mut runtime = Rolling::default();
    let mut f = frame();
    let mut tick = |f: &mut Frame| {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        runtime.tick(*f, f.acquired, Ratio::FULL)
    };
    for _ in 0..55 {
        tick(&mut f);
    }
    f.pads = Pads::Both;
    for _ in 0..75 {
        assert_eq!(tick(&mut f), Decision::Settling);
    }
    let available = f.protection;
    f.protection = Protection::Unloaded;
    assert_eq!(
        tick(&mut f),
        Decision::Stopped(Stop::Limit(RollingLimit::Unloaded))
    );
    f.protection = available;
    for _ in 0..160 {
        assert_eq!(tick(&mut f), Decision::Waiting);
    }
    f.pads = Pads::Released;
    for _ in 0..55 {
        tick(&mut f);
    }
    f.pads = Pads::Both;
    for _ in 0..75 {
        assert_eq!(tick(&mut f), Decision::Settling);
    }
    assert!(matches!(tick(&mut f), Decision::Request(_)));
}

#[test]
fn rolling_unloaded_grace_period_does_not_disarm_until_150_ms() {
    let (mut runtime, mut f) = rolling_engaged();
    f.sample.dt = VescSeconds::from_seconds(0.001);
    f.protection = Protection::Unloaded;
    for _ in 0..150 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(10));
        assert_eq!(
            runtime.tick(f, f.acquired, Ratio::ZERO),
            Decision::Request(Current::ZERO)
        );
    }
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(10));
    assert_eq!(
        runtime.tick(f, f.acquired, Ratio::ZERO),
        Decision::Stopped(Stop::Limit(RollingLimit::Unloaded))
    );
}

#[test]
fn rolling_reloads_after_brief_unload_without_timing_stop() {
    let (mut runtime, mut f) = rolling_engaged();
    let available = f.protection;
    f.sample.dt = VescSeconds::from_seconds(0.001);
    f.protection = Protection::Unloaded;
    for _ in 0..50 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(10));
        assert_eq!(
            runtime.tick(f, f.acquired, Ratio::ZERO),
            Decision::Request(Current::ZERO)
        );
    }
    f.protection = available;
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(10));
    assert!(matches!(
        runtime.tick(f, f.acquired, Ratio::FULL),
        Decision::Request(_)
    ));

    let (mut runtime, mut f) = rolling_engaged();
    f.sample.dt = VescSeconds::from_seconds(0.001);
    f.protection = Protection::Unloaded;
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(110));
    assert_eq!(
        runtime.tick(f, f.acquired, Ratio::ZERO),
        Decision::Stopped(Stop::Timing)
    );
}

#[test]
fn contact_loss_hold_continues_across_brief_unloaded_recovery() {
    let (mut runtime, mut f) = rolling_engaged();
    let available = f.protection;
    f.sample.speed = Speed::from_meters_per_second(3.);
    f.pads = Pads::Released;
    for _ in 0..100 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        assert!(matches!(
            runtime.tick(f, f.acquired, Ratio::FULL),
            Decision::Request(_)
        ));
    }

    f.sample.dt = VescSeconds::from_seconds(0.001);
    f.protection = Protection::Unloaded;
    for _ in 0..20 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(10));
        assert_eq!(
            runtime.tick(f, f.acquired, Ratio::ZERO),
            Decision::Request(Current::ZERO)
        );
    }

    f.protection = available;
    f.sample.dt = VescSeconds::from_seconds(0.002);
    for _ in 0..15 {
        f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
        assert!(matches!(
            runtime.tick(f, f.acquired, Ratio::FULL),
            Decision::Request(_)
        ));
    }
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
    assert_eq!(
        runtime.tick(f, f.acquired, Ratio::FULL),
        Decision::Stopped(Stop::Contact)
    );
}

#[test]
fn unloaded_protection_blocks_unengaged_rolling_and_preview() {
    let mut runtime = Rolling::default();
    let mut f = frame();
    f.protection = Protection::Unloaded;
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
    assert_eq!(
        runtime.tick(f, f.acquired, Ratio::ZERO),
        Decision::Stopped(Stop::Limit(RollingLimit::Unloaded))
    );

    let mut handtest = Handtest::default();
    assert_eq!(handtest.preview(f), Decision::Waiting);
}

#[test]
fn indeterminate_pads_do_not_mount_or_reset_contact_loss_timer() {
    let mut runtime = Rolling::default();
    let mut f = frame();
    f.pads = Pads::Indeterminate;
    assert_eq!(run_rolling(&mut runtime, &mut f, 70), Decision::Waiting);

    let (mut runtime, mut f) = rolling_engaged();
    f.sample.speed = Speed::from_meters_per_second(3.);
    f.pads = Pads::Indeterminate;
    assert!(matches!(
        run_rolling(&mut runtime, &mut f, 100),
        Decision::Request(_)
    ));
    assert_eq!(
        run_rolling(&mut runtime, &mut f, 26),
        Decision::Stopped(Stop::Contact)
    );
}

#[test]
fn one_sided_authority_forces_pushback_and_duty_warn_has_a_hard_cutoff() {
    let (mut runtime, mut f) = rolling_engaged();
    f.sample.speed = Speed::from_meters_per_second(3.);
    f.protection = Protection::Available(Bounds::parse(0., 25.).unwrap());
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
    assert!(matches!(
        runtime.tick(f, f.acquired, Ratio::FULL),
        Decision::Request(_)
    ));
    assert!(runtime.one_sided_authority());
    assert!(runtime.pushback_deg() > 0.);

    let envelope = envelope(RawEnvelope {
        drive: Current::from_amps(40.),
        brake: Current::from_amps(30.),
        min_voltage: Voltage::from_volts(46.),
        max_voltage: Voltage::from_volts(63.),
        max_motor_temp: Temperature::from_degrees_celsius(80.),
        max_fet_temp: Temperature::from_degrees_celsius(75.),
        max_abs_duty: 0.8,
    });
    let supply = supply(RawSupply {
        discharge: Current::from_amps(20.),
        charge: Current::from_amps(5.),
        resistance: Resistance::from_ohms(0.04),
    });
    let electrical_raw = RawElectrical {
        volts: Voltage::from_volts(58.),
        motor_temp: Temperature::from_degrees_celsius(30.),
        fet_temp: Temperature::from_degrees_celsius(30.),
        duty: 0.65,
        traction: true,
        firmware_fault: false,
    };
    let (_, margin) = envelope.rolling_with_warn(
        electrical(electrical_raw),
        supply,
        Speed::from_meters_per_second(4.),
        crate::ride::BoardParams::pint(),
        0.70,
    );
    assert!((margin.as_ratio() - 0.5).abs() < 0.001);
    let (blocked, _) = envelope.rolling_with_warn(
        electrical(RawElectrical {
            duty: 0.8,
            ..electrical_raw
        }),
        supply,
        Speed::from_meters_per_second(4.),
        crate::ride::BoardParams::pint(),
        0.70,
    );
    assert!(matches!(blocked, Protection::Blocked(_)));
}

#[test]
fn duty_is_reported_only_after_fault_traction_and_voltage_vetoes() {
    let envelope = envelope(RawEnvelope {
        drive: Current::from_amps(40.),
        brake: Current::from_amps(30.),
        min_voltage: Voltage::from_volts(46.),
        max_voltage: Voltage::from_volts(63.),
        max_motor_temp: Temperature::from_degrees_celsius(80.),
        max_fet_temp: Temperature::from_degrees_celsius(75.),
        max_abs_duty: 0.8,
    });
    let supply = supply(RawSupply {
        discharge: Current::from_amps(20.),
        charge: Current::from_amps(5.),
        resistance: Resistance::from_ohms(0.04),
    });
    let assess = |e| {
        envelope.assess_rolling(
            electrical(e),
            supply,
            Speed::from_meters_per_second(4.),
            crate::ride::BoardParams::pint(),
        )
    };
    let base = RawElectrical {
        volts: Voltage::from_volts(64.),
        motor_temp: Temperature::from_degrees_celsius(30.),
        fet_temp: Temperature::from_degrees_celsius(30.),
        duty: 0.9,
        traction: false,
        firmware_fault: true,
    };
    assert!(matches!(assess(base), Err(RollingLimit::Firmware)));
    assert!(matches!(
        assess(RawElectrical {
            firmware_fault: false,
            ..base
        }),
        Err(RollingLimit::Traction)
    ));
    assert!(matches!(
        assess(RawElectrical {
            firmware_fault: false,
            traction: true,
            ..base
        }),
        Err(RollingLimit::OverVoltage)
    ));
    assert!(matches!(
        assess(RawElectrical {
            firmware_fault: false,
            traction: true,
            volts: Voltage::from_volts(58.),
            ..base
        }),
        Err(RollingLimit::Duty)
    ));
}

#[test]
fn supply_limit_with_params_handles_one_sided_bounds_and_zero_charge() {
    let supply = supply(RawSupply {
        discharge: Current::from_amps(18.0),
        charge: Current::ZERO,
        resistance: Resistance::from_ohms(0.04),
    });
    let one_sided = Bounds::parse(-10.0, 0.0).unwrap();
    let params = crate::ride::BoardParams::pint();

    assert_eq!(
        supply.limit_with_params(one_sided, 57.0, 20.0, params),
        None
    );
    for omega in [0.0, -20.0] {
        let limited = supply
            .limit_with_params(one_sided, 57.0, omega, params)
            .expect("discharge/zero-emf direction remains feasible");
        assert!(limited.low() < limited.high());
        assert!((limited.high() - 0.0).abs() < f32::EPSILON);
    }
}

#[test]
fn handtest_expire_preserves_custom_board_params() {
    use crate::ride::{BoardParams, EquilibriumMode, RawBoardParams};

    let params = BoardParams::parse(RawBoardParams {
        mode: EquilibriumMode::Integral,
        posture_gain_deg_per_grade: 12.0,
        radius_m: 0.15,
        kt_nm_per_a: 0.72,
        mass_kg: 95.0,
        ..BoardParams::pint().to_raw()
    })
    .expect("valid board params");
    let mut handtest = Handtest::with_params(params);
    let mut f = frame();
    f.sample.pitch = Angle::ZERO;
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(20));
    assert_eq!(
        handtest.tick(f, f.acquired, Current::ZERO),
        Decision::Waiting
    );
    assert_eq!(
        handtest.expire(f.acquired.wrapping_add(TickDuration::from_ticks(31))),
        Some(Stop::Timing)
    );
    assert_eq!(handtest.controller.params(), params);
    assert_eq!(handtest.controller.mode(), EquilibriumMode::Integral);
}

#[test]
fn unloaded_safe_rejects_open_thermistor_and_boundary_readings_and_low_duty_envelope_assesses() {
    let env = envelope(RawEnvelope {
        drive: Current::from_amps(25.0),
        brake: Current::from_amps(15.0),
        min_voltage: Voltage::from_volts(48.0),
        max_voltage: Voltage::from_volts(65.0),
        max_motor_temp: Temperature::from_degrees_celsius(80.0),
        max_fet_temp: Temperature::from_degrees_celsius(70.0),
        max_abs_duty: 0.04,
    });
    let base = RawElectrical {
        volts: Voltage::from_volts(56.0),
        motor_temp: Temperature::from_degrees_celsius(25.0),
        fet_temp: Temperature::from_degrees_celsius(30.0),
        duty: 0.01,
        traction: true,
        firmware_fault: false,
    };
    assert!(env.unloaded_safe(electrical(base)));

    for bad in [
        RawElectrical {
            motor_temp: Temperature::from_degrees_celsius(-100.0),
            ..base
        },
        RawElectrical {
            fet_temp: Temperature::from_degrees_celsius(-100.0),
            ..base
        },
        RawElectrical {
            motor_temp: Temperature::from_degrees_celsius(80.0),
            ..base
        },
        RawElectrical {
            fet_temp: Temperature::from_degrees_celsius(70.0),
            ..base
        },
        RawElectrical {
            volts: Voltage::from_volts(48.0),
            ..base
        },
        RawElectrical {
            volts: Voltage::from_volts(65.0),
            ..base
        },
        RawElectrical { duty: 0.04, ..base },
    ] {
        assert!(!env.unloaded_safe(electrical(bad)));
    }

    let sup = supply(RawSupply {
        discharge: Current::from_amps(20.0),
        charge: Current::from_amps(5.0),
        resistance: Resistance::from_ohms(0.04),
    });
    let params = crate::ride::BoardParams::pint();
    let speed = Speed::from_meters_per_second(1.0);
    let (_, strict_margin) = env
        .assess_rolling(electrical(base), sup, speed, params)
        .expect("max_abs_duty = 0.04 should assess cleanly");
    assert!(strict_margin.as_ratio() > 0.0);

    let (_, margin_with_brake, brake_margin) = env
        .assess_rolling_with_brake_margin(electrical(base), sup, speed, params)
        .expect("brake margin assessment should succeed");
    assert_eq!(brake_margin, BrakeMargin::Full);
    assert!((margin_with_brake.as_ratio() - strict_margin.as_ratio()).abs() < f32::EPSILON);

    let at_ceiling = electrical(RawElectrical { duty: 0.04, ..base });
    assert_eq!(
        env.assess_rolling(at_ceiling, sup, speed, params).err(),
        Some(RollingLimit::Duty)
    );
    let (_, ride_margin, _) = env
        .assess_rolling_for_ride(at_ceiling, sup, speed, params)
        .expect("ride mode warns without duty cutoff");
    assert_eq!(ride_margin, Ratio::ZERO);
}

#[test]
fn rolling_limit_names_match_all_eighteen_variants() {
    let cases: &[(RollingLimit, &[u8])] = &[
        (RollingLimit::Invalid, b"invalid"),
        (RollingLimit::Firmware, b"firmware"),
        (RollingLimit::OutputDisabled, b"output_disabled"),
        (RollingLimit::Calibration, b"calibration"),
        (RollingLimit::ImuInitializing, b"imu_initializing"),
        (RollingLimit::Traction, b"traction"),
        (RollingLimit::UnderVoltage, b"under_voltage"),
        (RollingLimit::OverVoltage, b"over_voltage"),
        (RollingLimit::MotorTemperature, b"motor_temp"),
        (RollingLimit::FetTemperature, b"fet_temp"),
        (RollingLimit::Supply, b"supply"),
        (RollingLimit::Bounds, b"bounds"),
        (RollingLimit::RequestedCurrent, b"requested_current"),
        (RollingLimit::HandtestCurrent, b"handtest_current"),
        (RollingLimit::BrakeAuthority, b"brake_authority"),
        (RollingLimit::Bms, b"bms"),
        (RollingLimit::Unloaded, b"unloaded"),
        (RollingLimit::Duty, b"duty"),
    ];
    assert_eq!(cases.len(), 18);
    for &(limit, expected) in cases {
        assert_eq!(limit.name(), expected);
    }
}

#[test]
fn rolling_expire_uses_glitch_budget_when_engaged_and_clears_pitch_target_when_unloaded() {
    let (mut runtime, f) = rolling_engaged();
    assert!(runtime.pitch_target().is_some());
    assert_eq!(
        runtime.expire(f.acquired.wrapping_add(TickDuration::from_ticks(50))),
        None
    );
    assert_eq!(
        runtime.expire(f.acquired.wrapping_add(TickDuration::from_ticks(100))),
        None
    );
    assert_eq!(
        runtime.expire(f.acquired.wrapping_add(TickDuration::from_ticks(101))),
        Some(Stop::Timing)
    );
    assert_eq!(runtime.pitch_target(), None);

    let (mut runtime, mut f) = rolling_engaged();
    f.protection = Protection::Unloaded;
    f.sample.dt = VescSeconds::from_seconds(0.001);
    f.acquired = f.acquired.wrapping_add(TickDuration::from_ticks(10));
    assert_eq!(
        runtime.tick(f, f.acquired, Ratio::ZERO),
        Decision::Request(Current::ZERO)
    );
    assert_eq!(runtime.pitch_target(), None);
}
