use super::*;
use crate::{Setup, TurnDirection, simulate};
use keel_sim::GRAVITY;
use keel_sim::units::{Acceleration, Distance, Seconds, Speed};
use std::fmt::Write;

// The firmware multiplexer reports the gyro in body axes and specific
// force in g. Tilt the board to make raw gyro Z and raw accel Y wrong.
fn fixture(roll: f64, speed: f64, yaw: impl Fn(f64) -> f64) -> String {
    let mut csv = format!("{HEADER}\n");
    let (s, c) = roll.sin_cos();
    let (qx, qw) = (roll / 2.).sin_cos();
    let g = GRAVITY.as_meters_per_second_squared();
    for i in 0..800 {
        let t = i * 45_000 + (i % 3) * 1_000;
        let rate = yaw(f64::from(t) / 1e6);
        let lat = speed * rate / g;
        writeln!(csv, "{i},7.0,{t},{},{},{},{},0,0,0,{},{},0,{},{},{qw},{qx},0,0,1,2,0,0,{speed},55,0,9,1,100,{}",
            t+8_000, t+9_000, t+29_000, -roll,
            s+c*lat, c-s*lat, s*rate.to_degrees(), c*rate.to_degrees(), 1000+t/1000).unwrap();
    }
    csv
}

fn window(path: Path, direction: TurnDirection, start: f64) -> TurnWindow {
    TurnWindow {
        path,
        direction,
        speed: Speed::from_meters_per_second(3.),
        radius: Distance::from_meters(6.),
        start: Seconds::from_seconds(start),
    }
}

#[test]
fn tilted_stationary_session_is_not_a_turn() {
    let csv = fixture(0.6, 0., |_| 0.);
    let capture = Capture::parse(&csv).unwrap();
    assert!(capture.samples().iter().all(|s| s.lateral.abs()
        < Acceleration::from_meters_per_second_squared(1e-10)
        && s.yaw.is_zero()));
    assert!(
        capture
            .compare(window(Path::Circle, TurnDirection::Left, 0.))
            .is_err()
    );
}

#[test]
fn irregular_time_rolled_sensors_match_both_directions_at_each_phase() {
    let cfg = Setup::parse(["3", "6", "70", "15", "1"]).unwrap();
    for path in crate::PATHS {
        for direction in TurnDirection::ALL {
            let rows = simulate(cfg, path, direction);
            let period = rows.last().unwrap().time.as_seconds();
            let csv = fixture(direction.sign() * 0.5, 3., |t| {
                let time = (t - 0.5).rem_euclid(period);
                let dt = rows[1].time.as_seconds();
                let i = rows.partition_point(|r| r.time.as_seconds() < time - 0.5 * dt);
                rows[i].yaw.as_radians_per_second()
            });
            let capture = Capture::parse(&csv).unwrap();
            let scores = capture.compare(window(path, direction, 0.5)).unwrap();
            assert!(
                scores.yaw.as_radians_per_second() < 0.001
                    && scores.lateral.as_meters_per_second_squared() < 0.003
                    && scores.speed.as_meters_per_second() < 1e-10
            );
            let opposite = match direction {
                TurnDirection::Left => TurnDirection::Right,
                TurnDirection::Right => TurnDirection::Left,
            };
            let wrong = capture.compare(window(path, opposite, 0.5)).unwrap();
            assert!(
                wrong.yaw.as_radians_per_second() > 0.65
                    && wrong.lateral.as_meters_per_second_squared() > 1.95
            );
            assert!(capture.compare(window(path, direction, 35.)).is_err());
        }
    }
}

#[test]
fn refuses_bad_identity_time_orientation_fault_and_missing_fields() {
    let csv = fixture(0., 3., |_| 0.);
    for (from, to) in [
        (",9,1,100,", ",10,1,100,"),
        (",55,0,9,", ",55,3,9,"),
        ("1,7.0,46000", "1,7.0,10"),
        (",1046\n", ",555\n"),
        (",1046\n", ",1080\n"),
        ("1,7.0,46000", "1,7.1,46000"),
        (",3,55,", ",NaN,55,"),
        (",1,0,0,0,1,2,", ",0,0,0,0,1,2,"),
        (",1,0,0,0,1,2,", ",0.707,0,0.707,0,1,2,"),
        ("speed_m_s", "speed_kmh"),
        (",100,1000\n", ",100\n"),
    ] {
        let bad = csv.replacen(from, to, 1);
        assert_ne!(bad, csv, "{from}");
        assert!(Capture::parse(&bad).is_err(), "{from}");
    }
}

#[test]
fn speed_interpolation_checks_unplanned_turns_without_extrapolation() {
    let mut samples = Capture::parse(&fixture(0.22, 3., |t| 0.4 * t.sin()))
        .unwrap()
        .samples;
    for sample in &mut samples {
        let speed = 2. + 0.2 * sample.setup.as_seconds();
        sample.speed = Speed::from_meters_per_second(speed);
        sample.lateral = Acceleration::from_meters_per_second_squared(
            (2. + 0.2 * sample.imu.as_seconds()) * sample.yaw.as_radians_per_second() + 0.12,
        );
    }
    let capture = Capture::new(samples).unwrap();
    let (count, error) = capture.rolling_error().unwrap();
    assert_eq!(count, capture.len() - 1);
    assert!((error.as_meters_per_second_squared() - 0.12).abs() < 1e-9);

    let mut gapped = capture.samples;
    gapped.drain(40..80);
    let gapped = Capture::new(gapped).unwrap();
    assert_eq!(gapped.rolling_error().unwrap().0, gapped.len() - 2);
    assert!(
        gapped
            .compare(window(Path::Circle, TurnDirection::Left, 0.))
            .is_err()
    );
    assert!(
        Capture::parse(&fixture(0., 0., |_| 0.))
            .unwrap()
            .rolling_error()
            .is_none()
    );
}
