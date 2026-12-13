use super::*;
use crate::{Setup, simulate};
use std::fmt::Write;

// The firmware multiplexer reports the gyro in body axes and specific
// force in g. Tilt the board to make raw gyro Z and raw accel Y wrong.
fn fixture(roll: f64, speed: f64, yaw: impl Fn(f64) -> f64) -> String {
    let mut csv = format!("{HEADER}\n");
    let (s, c) = roll.sin_cos();
    let (qx, qw) = (roll / 2.).sin_cos();
    for i in 0..800 {
        let t = i * 45_000 + (i % 3) * 1_000;
        let rate = yaw(f64::from(t) / 1e6);
        let lat = speed * rate / G;
        writeln!(csv, "{i},7.0,{t},{},{},{},{},0,0,0,{},{},0,{},{},{qw},{qx},0,0,1,2,0,0,{speed},55,0,9,1,100,{}",
            t+8_000, t+9_000, t+29_000, -roll,
            s+c*lat, c-s*lat, s*rate.to_degrees(), c*rate.to_degrees(), 1000+t/1000).unwrap();
    }
    csv
}

#[test]
fn tilted_stationary_session_is_not_a_turn() {
    let csv = fixture(0.6, 0., |_| 0.);
    let samples = parse(&csv).unwrap();
    assert!(
        samples
            .iter()
            .all(|s| s.lateral.abs() < 1e-10 && s.yaw == 0.)
    );
    assert!(compare(&samples, Path::Circle, 1., 3., 6., 0.).is_err());
}

#[test]
fn irregular_time_rolled_sensors_match_both_directions_at_each_phase() {
    let cfg = Setup::parse(["3", "6", "70", "15", "1"]).unwrap();
    for path in super::super::PATHS {
        for side in [-1., 1.] {
            let rows = simulate(cfg, path, side);
            let period = rows.last().unwrap().time;
            let csv = fixture(side * 0.5, 3., |t| {
                let time = (t - 0.5).rem_euclid(period);
                let i = rows.partition_point(|r| r.time < time - 0.5 * rows[1].time);
                rows[i].yaw
            });
            let samples = parse(&csv).unwrap();
            let scores = compare(&samples, path, side, 3., 6., 0.5).unwrap();
            assert!(scores.yaw < 0.001 && scores.lateral < 0.003 && scores.speed < 1e-10);
            let wrong = compare(&samples, path, -side, 3., 6., 0.5).unwrap();
            assert!(wrong.yaw > 0.65 && wrong.lateral > 1.95);
            assert!(compare(&samples, path, side, 3., 6., 35.).is_err());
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
        assert!(parse(&bad).is_err(), "{from}");
    }
}

#[test]
fn speed_interpolation_checks_unplanned_turns_without_extrapolation() {
    let mut rows = parse(&fixture(0.22, 3., |t| 0.4 * t.sin())).unwrap();
    for sample in &mut rows {
        sample.speed = 2. + 0.2 * sample.setup;
        sample.lateral = (2. + 0.2 * sample.imu) * sample.yaw + 0.12;
    }
    let (count, error) = rolling_error(&rows).unwrap();
    assert_eq!(count, rows.len() - 1);
    assert!((error - 0.12).abs() < 1e-9);
    rows.drain(40..80);
    assert_eq!(rolling_error(&rows).unwrap().0, rows.len() - 2);
    assert!(compare(&rows, Path::Circle, 1., 3., 6., 0.).is_err());
    assert!(rolling_error(&parse(&fixture(0., 0., |_| 0.)).unwrap()).is_none());
}
