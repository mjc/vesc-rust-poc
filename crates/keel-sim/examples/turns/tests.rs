use super::*;
use std::f64::consts::PI;

fn setup() -> Setup {
    Setup::parse(["3", "6", "70", "15", "1"]).unwrap()
}

fn near(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() < tolerance,
        "{actual} vs {expected}"
    );
}

#[test]
fn circle_closes_with_the_analytic_inward_offset_and_no_drive_force() {
    let rows = simulate(setup(), Path::Circle, 1.);
    let end = rows.last().unwrap();
    near(end.time, 4. * PI, 1e-11);
    near(end.heading, TAU, 1e-11);
    near(end.x.hypot(end.y), 0., 1e-9);
    let expected = 1.5 / (G + 0.25);
    for r in &rows {
        near(r.x.hypot(r.y - 6.), 6., 1e-9);
        near(r.yaw, 0.5, 1e-12);
        near(r.offset, expected, 1e-10);
        near(r.side_force, 15. * 1.5 + 70. * G * expected, 1e-7);
        near(r.drive_force, 0., 1e-7);
    }
}

#[test]
fn eight_crosses_twice_at_distinct_headings_and_returns_smoothly() {
    let rows = simulate(setup(), Path::Eight, 1.);
    let half = &rows[N / 2];
    let end = &rows[N];
    for r in [&rows[0], half, end] {
        near(r.x.hypot(r.y), 0., 1e-8);
        near(r.yaw, 0., 1e-12);
        near(r.offset, 0., 1e-10);
    }
    assert!((half.heading - rows[0].heading).sin().abs() > 0.9);
    near(rows[0].heading, end.heading, 1e-12);
    near(rows[0].drive_force, end.drive_force, 1e-10);
    assert!(rows[1..N / 2].iter().all(|r| r.yaw > 0.));
    assert!(rows[N / 2 + 1..N].iter().all(|r| r.yaw < 0.));
}

#[test]
fn linked_carves_advance_and_dynamic_offset_differs_from_static_bank() {
    let rows = simulate(setup(), Path::Carve, 1.);
    assert!(rows.windows(2).all(|w| w[1].x > w[0].x));
    near(rows[N].y, 0., 1e-9);
    near(rows[N].heading, rows[0].heading, 1e-12);
    let peak = &rows[N / 4];
    near(peak.yaw, 0.5, 1e-12);
    assert!(peak.offset > 0. && peak.offset < 1.5 / (G + 0.25));
    assert!(rows.iter().any(|r| r.drive_force.abs() > 1.));
}

#[test]
fn forces_match_independent_world_frame_second_differences() {
    for path in PATHS {
        let cfg = setup();
        let rows = simulate(cfg, path, 1.);
        // The first moment of board and rider positions has second derivative F.
        let momentum_integral = |r: &Row| {
            let arm = cfg.rider * r.offset;
            let mass = cfg.rider + cfg.board;
            (
                mass * r.x - arm * r.heading.sin(),
                mass * r.y + arm * r.heading.cos(),
            )
        };
        for w in rows.windows(3) {
            let (x0, y0) = momentum_integral(&w[0]);
            let (x1, y1) = momentum_integral(&w[1]);
            let (x2, y2) = momentum_integral(&w[2]);
            let r = &w[1];
            let (s, c) = r.heading.sin_cos();
            let dt2 = rows[1].time.powi(2);
            near(
                (x0 - 2. * x1 + x2) / dt2,
                c * r.drive_force - s * r.side_force,
                0.004,
            );
            near(
                (y0 - 2. * y1 + y2) / dt2,
                s * r.drive_force + c * r.side_force,
                0.004,
            );
        }
    }
}

#[test]
fn mirroring_preserves_longitudinal_demand_for_all_paths() {
    for path in PATHS {
        for speed in [2., 3., 4.] {
            let cfg = Setup { speed, ..setup() };
            for (l, r) in simulate(cfg, path, 1.).iter().zip(simulate(cfg, path, -1.)) {
                near(l.x, r.x, 1e-10);
                near(l.y, -r.y, 1e-10);
                near(l.offset, -r.offset, 1e-10);
                near(l.side_force, -r.side_force, 1e-10);
                near(l.drive_force, r.drive_force, 1e-10);
            }
        }
    }
}

#[test]
fn invalid_inputs_never_make_a_trace() {
    for bad in ["0", "-1", "NaN", "inf", "unknown", "1e300", "1e-300"] {
        for i in 0..5 {
            let mut args = ["3", "6", "70", "15", "1"];
            args[i] = bad;
            assert!(Setup::parse(args).is_none());
        }
    }
}

#[test]
fn traces_have_independent_clocks_and_forward_demand_repeats_each_half_cycle() {
    let mut csv = Vec::new();
    report(setup(), &mut csv).unwrap();
    let csv = String::from_utf8(csv).unwrap();
    let mut lines = csv.lines();
    let fields = lines.next().unwrap().split(',').count();
    for name in ["Circle", "Carve", "Eight"] {
        for side in ["left", "right"] {
            let mut previous = -1.;
            let mut forward = Vec::new();
            for _ in 0..=N {
                let mut line = lines.next().unwrap().split(',');
                assert_eq!(line.next(), Some(name));
                assert_eq!(line.next(), Some(side));
                let row: Vec<f64> = line.map(|v| v.parse().unwrap()).collect();
                assert_eq!(row.len() + 2, fields);
                assert!(row.iter().all(|x| x.is_finite()));
                assert!(row[0] > previous);
                previous = row[0];
                forward.push(row[13]);
            }
            for i in 0..=N / 2 {
                near(forward[i], forward[i + N / 2], 2e-8);
            }
        }
    }
    assert!(lines.next().is_none());
}
