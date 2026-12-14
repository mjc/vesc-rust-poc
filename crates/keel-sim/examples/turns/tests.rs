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
    let rows = simulate(setup(), Path::Circle, TurnDirection::Left);
    let end = rows.last().unwrap();
    near(end.time.as_seconds(), 4. * PI, 1e-11);
    near(end.heading.as_radians(), TAU, 1e-11);
    near(end.x.as_meters().hypot(end.y.as_meters()), 0., 1e-9);
    let g = GRAVITY.as_meters_per_second_squared();
    let expected = 1.5 / (g + 0.25);
    for r in &rows {
        near(r.x.as_meters().hypot(r.y.as_meters() - 6.), 6., 1e-9);
        near(r.yaw.as_radians_per_second(), 0.5, 1e-12);
        near(r.offset.as_meters(), expected, 1e-10);
        near(
            r.side_force.as_newtons(),
            15. * 1.5 + 70. * g * expected,
            1e-7,
        );
        near(r.drive_force.as_newtons(), 0., 1e-7);
    }
}

#[test]
fn eight_crosses_twice_at_distinct_headings_and_returns_smoothly() {
    let rows = simulate(setup(), Path::Eight, TurnDirection::Left);
    let half = &rows[N / 2];
    let end = &rows[N];
    for r in [&rows[0], half, end] {
        near(r.x.as_meters().hypot(r.y.as_meters()), 0., 1e-8);
        near(r.yaw.as_radians_per_second(), 0., 1e-12);
        near(r.offset.as_meters(), 0., 1e-10);
    }
    assert!((half.heading - rows[0].heading).sin().abs() > 0.9);
    near(
        rows[0].heading.as_radians(),
        end.heading.as_radians(),
        1e-12,
    );
    near(
        rows[0].drive_force.as_newtons(),
        end.drive_force.as_newtons(),
        1e-10,
    );
    assert!(rows[1..N / 2].iter().all(|r| r.yaw.is_positive()));
    assert!(rows[N / 2 + 1..N].iter().all(|r| r.yaw.is_negative()));
}

#[test]
fn linked_carves_advance_and_dynamic_offset_differs_from_static_bank() {
    let rows = simulate(setup(), Path::Carve, TurnDirection::Left);
    assert!(rows.windows(2).all(|w| w[1].x > w[0].x));
    near(rows[N].y.as_meters(), 0., 1e-9);
    near(
        rows[N].heading.as_radians(),
        rows[0].heading.as_radians(),
        1e-12,
    );
    let peak = &rows[N / 4];
    near(peak.yaw.as_radians_per_second(), 0.5, 1e-12);
    let g = GRAVITY.as_meters_per_second_squared();
    assert!(peak.offset > Distance::ZERO && peak.offset < Distance::from_meters(1.5 / (g + 0.25)));
    assert!(
        rows.iter()
            .any(|r| r.drive_force.abs() > Force::from_newtons(1.))
    );
}

#[test]
fn forces_match_independent_world_frame_second_differences() {
    for path in PATHS {
        let cfg = setup();
        let rows = simulate(cfg, path, TurnDirection::Left);
        // The first moment of board and rider positions has second derivative F.
        let momentum_integral = |r: &Row| {
            let arm = cfg.rider().as_kilograms() * r.offset.as_meters();
            let mass = cfg.total_mass().as_kilograms();
            (
                mass * r.x.as_meters() - arm * r.heading.sin(),
                mass * r.y.as_meters() + arm * r.heading.cos(),
            )
        };
        for w in rows.windows(3) {
            let (x0, y0) = momentum_integral(&w[0]);
            let (x1, y1) = momentum_integral(&w[1]);
            let (x2, y2) = momentum_integral(&w[2]);
            let r = &w[1];
            let (s, c) = r.heading.sin_cos();
            let dt2 = rows[1].time.as_seconds().powi(2);
            let side_f = r.side_force.as_newtons();
            let drive_f = r.drive_force.as_newtons();
            near((x0 - 2. * x1 + x2) / dt2, c * drive_f - s * side_f, 0.004);
            near((y0 - 2. * y1 + y2) / dt2, s * drive_f + c * side_f, 0.004);
        }
    }
}

#[test]
fn mirroring_preserves_longitudinal_demand_for_all_paths() {
    for path in PATHS {
        for speed in [2., 3., 4.].map(Speed::from_meters_per_second) {
            let cfg = setup().try_with_speed(speed).unwrap();
            for (l, r) in simulate(cfg, path, TurnDirection::Left)
                .iter()
                .zip(simulate(cfg, path, TurnDirection::Right))
            {
                near(l.x.as_meters(), r.x.as_meters(), 1e-10);
                near(l.y.as_meters(), -r.y.as_meters(), 1e-10);
                near(l.offset.as_meters(), -r.offset.as_meters(), 1e-10);
                near(l.side_force.as_newtons(), -r.side_force.as_newtons(), 1e-10);
                near(
                    l.drive_force.as_newtons(),
                    r.drive_force.as_newtons(),
                    1e-10,
                );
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
            assert!(Setup::parse(args).is_err());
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
