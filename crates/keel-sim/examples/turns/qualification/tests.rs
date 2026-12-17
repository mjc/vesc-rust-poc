use super::*;

fn fixture(delay: usize, correction: bool, pitch: f64) -> Vec<Sample> {
    let phases = [
        Phase::Entry,
        Phase::SteadyArc,
        Phase::EdgeReversal,
        Phase::Exit,
    ];
    let mut result = Vec::new();
    for (p, phase) in phases.into_iter().enumerate() {
        for i in 0..5 {
            let desired = if p < 2 { 1. } else { -1. };
            let edge = if p == 1 && correction && i == 2 {
                -1.
            } else if p == 1 && correction && i == 3 {
                1.
            } else {
                desired
            };
            let t = f64::from(u32::try_from(p * 5 + i).unwrap()) * 0.1;
            result.push(Sample {
                time_s: t,
                phase,
                reference_x_m: t,
                reference_y_m: 0.,
                observed: Some(ObservedTelemetry {
                    cue_edge: (i == 0 && (p == 0 || p == 2)).then_some(desired),
                    measured_edge: Some(
                        if (p == 2 && i < delay) || (p == 2 && correction && i >= 3) {
                            1.
                        } else {
                            edge
                        },
                    ),
                    x_m: Some(t),
                    y_m: Some(if correction && (p == 2 || p == 3) && i == 4 {
                        0.3
                    } else {
                        0.
                    }),
                    roll_rad: Some(desired * 0.2),
                    yaw_rate_rad_s: Some(desired * 0.3),
                    pitch_rad: Some(pitch),
                    speed_m_s: Some(3. - t * 0.01),
                }),
            });
        }
    }
    result
}

#[test]
fn prescribed_path_alone_cannot_claim_response_or_line_holding() {
    let mut rows = fixture(0, false, 0.1);
    for row in &mut rows {
        if let Some(obs) = &mut row.observed {
            obs.cue_edge = None;
            obs.measured_edge = None;
            obs.x_m = None;
            obs.y_m = None;
        }
    }
    let result = analyze(&rows);
    assert_eq!(result.initiation_delay_s, None);
    assert_eq!(result.line_rms_m, None);
    assert_eq!(result.extra_corrections, None);
    assert_eq!(result.exit_overshoot_m, None);
}

#[test]
fn independent_cue_exposes_delayed_edge_change_and_repeated_correction() {
    let rows = fixture(3, true, 0.1);
    let result = analyze(&rows);
    assert!(result.initiation_delay_s.unwrap() >= 0.2);
    assert!(result.line_rms_m.unwrap() > 0.);
    assert!(result.extra_corrections.unwrap() > 0);
    assert!(result.exit_overshoot_m.unwrap() > 0.);
}

#[test]
fn pitch_only_change_does_not_improve_independent_agility_measures() {
    let ordinary = analyze(&fixture(3, true, 0.1));
    let pitch_only = analyze(&fixture(3, true, 0.9));
    assert!(pitch_only.pitch_peak_rad.unwrap() > ordinary.pitch_peak_rad.unwrap());
    assert_eq!(pitch_only.initiation_delay_s, ordinary.initiation_delay_s);
    assert_eq!(pitch_only.line_rms_m, ordinary.line_rms_m);
    assert_eq!(pitch_only.extra_corrections, ordinary.extra_corrections);
}

#[test]
fn report_generates_each_path_direction_travel_load_and_phase_row() {
    let rows = rows();
    assert_eq!(rows.len(), 169); // prescribed and paired synthetic rows for every context phase
    let data: Vec<_> = rows[1..]
        .iter()
        .map(|row| row.split(',').collect::<Vec<_>>())
        .collect();
    assert!(data.iter().all(|row| row.len() == 22));
    for path in ["circle", "s_turn"] {
        for direction in ["left", "right"] {
            for travel in ["forward", "reverse"] {
                for load in ["drive", "coast", "brake"] {
                    assert!(data.iter().any(|r| r[1] == path
                        && r[7] == direction
                        && r[8] == travel
                        && r[9] == load));
                }
            }
        }
    }
    assert!(
        data.iter()
            .filter(|r| r[0] == "synthetic-observed" && r[10] == "edge_reversal")
            .all(|r| r[11].parse::<f64>().unwrap() > 0.)
    );
    for phase in ["entry", "steady_arc", "exit"] {
        assert!(data.iter().any(|r| r[10] == phase));
    }
    assert!(
        data.iter()
            .any(|r| r[1] == "s_turn" && r[10] == "edge_reversal")
    );
    assert!(
        data.iter()
            .any(|r| r[0] == "prescribed" && r[11] == "unknown" && r[12] == "unknown")
    );
    assert!(
        data.iter()
            .any(|r| r[0] == "synthetic-observed" && r[11] != "unknown" && r[12] != "unknown")
    );
    assert!(
        data.iter().all(|r| r[21] == "unknown"
            && (r[0] != "prescribed" || r[11..].iter().all(|v| *v == "unknown")))
    );
}

#[test]
fn flat_plateaus_do_not_create_sign_changes_and_phase_reversal_is_not_a_correction() {
    let mut samples = fixture(0, false, 0.1);
    for sample in &mut samples {
        if let Some(obs) = &mut sample.observed {
            obs.measured_edge = Some(match sample.phase {
                Phase::Entry | Phase::SteadyArc => 1.,
                Phase::EdgeReversal | Phase::Exit => -1.,
            });
        }
    }
    assert_eq!(corrections(&samples), Some(0));
}
