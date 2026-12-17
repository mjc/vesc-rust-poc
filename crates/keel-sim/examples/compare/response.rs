//! Paired deliberate-input and disturbance response measurements.
//!
//! These are host-model results. The rider and controller share a coupled
//! plant. Refloat's pinned level PID is the comparison controller.

use super::{Case, Conditions, DT, Maneuver, Mode, START, Score, riders, trial_with};

const ONSET_FRACTION: f64 = 0.10;
const SETTLE_PITCH_DEG: f64 = 1.0;
const SETTLE_RATE_DEG_S: f64 = 5.0;
const SETTLE_DWELL_TICKS: usize = 125;
const SETTLE_DEADLINE_TICK: u32 = 2500;
const REQUEST_MPS: f64 = 0.15;

/// Per-sample signals used by response and disturbance scoring.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct PhaseSample {
    pub tick: u32,
    pub pitch_rad: f64,
    pub pitch_rate_rad_s: f64,
    pub speed_m_s: f64,
    pub acceleration_m_s2: f64,
    pub ankle_nm: f64,
    pub commanded: bool,
}

/// Metrics shared with later phase comparisons. Times are milliseconds;
/// optional values remain absent when a phase never crosses its threshold.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct PhaseMetrics {
    pub onset_ms: Option<u32>,
    pub gain: Option<f64>,
    pub rise_ms: Option<u32>,
    pub target_miss_m_s: Option<f64>,
    pub overshoot_m_s: Option<f64>,
    pub jerk_rms_m_s3: Option<f64>,
    pub peak_pitch_deg: f64,
    pub oscillations: usize,
    pub corrections: usize,
    pub settle_ms: Option<u32>,
    pub residual_error_m_s: Option<f64>,
}

/// Score a deliberate speed request from a uniformly sampled trace.
/// `direction` is the requested sign and `target_delta_m_s` the desired speed
/// change. The same onset/rise/settling definitions are used by rolling tests.
pub(super) fn phase_metrics(
    samples: &[PhaseSample],
    direction: f64,
    target_delta_m_s: f64,
) -> PhaseMetrics {
    if samples.len() < 2 || !target_delta_m_s.is_finite() || target_delta_m_s <= 0.0 {
        return PhaseMetrics::default();
    }
    let start_speed = samples[0].speed_m_s;
    let response: Vec<f64> = samples
        .iter()
        .map(|sample| direction * (sample.speed_m_s - start_speed))
        .collect();
    let threshold = target_delta_m_s * ONSET_FRACTION;
    let onset = response.iter().position(|value| *value >= threshold);
    let input_start = samples
        .iter()
        .position(|sample| sample.commanded)
        .unwrap_or(0);
    let release = samples
        .iter()
        .enumerate()
        .skip(input_start)
        .find_map(|(index, sample)| (!sample.commanded).then_some(index))
        .unwrap_or(samples.len() - 1);
    let peak = response.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let at_10 = onset;
    let at_90 = response
        .iter()
        .position(|value| *value >= target_delta_m_s * 0.90);
    let settle = settling_index(samples, release);
    let jerk = samples
        .windows(3)
        .map(|window| {
            let dt = f64::from(window[2].tick - window[0].tick) * DT;
            let jerk = (window[2].acceleration_m_s2 - window[0].acceleration_m_s2) / dt;
            jerk * jerk
        })
        .collect::<Vec<_>>();
    let sign_changes = response
        .windows(2)
        .filter(|pair| (pair[0] - target_delta_m_s) * (pair[1] - target_delta_m_s) < 0.0)
        .count();
    PhaseMetrics {
        onset_ms: onset.map(|index| {
            samples[index]
                .tick
                .saturating_sub(samples[input_start].tick)
                * 2
        }),
        gain: response.last().map(|last| last / target_delta_m_s),
        rise_ms: at_10
            .zip(at_90)
            .map(|(first, last)| samples[last].tick.saturating_sub(samples[first].tick) * 2),
        target_miss_m_s: Some((target_delta_m_s - peak).max(0.0)),
        overshoot_m_s: Some((peak - target_delta_m_s).max(0.0)),
        jerk_rms_m_s3: (!jerk.is_empty()).then(|| {
            (jerk.iter().sum::<f64>()
                / f64::from(u32::try_from(jerk.len()).expect("bounded simulation")))
            .sqrt()
        }),
        peak_pitch_deg: samples
            .iter()
            .map(|sample| sample.pitch_rad.abs().to_degrees())
            .fold(0.0, f64::max),
        oscillations: sign_changes,
        corrections: samples[release..]
            .windows(2)
            .filter(|pair| pair[0].ankle_nm * pair[1].ankle_nm < 0.0)
            .count(),
        settle_ms: settle.map(|tick| tick.saturating_sub(samples[release].tick) * 2),
        residual_error_m_s: response.last().map(|last| target_delta_m_s - last),
    }
}

fn settling_index(samples: &[PhaseSample], release: usize) -> Option<u32> {
    let last_start = samples.len().checked_sub(SETTLE_DWELL_TICKS)?;
    (release..=last_start).find_map(|start| {
        let dwell = &samples[start..start + SETTLE_DWELL_TICKS];
        dwell
            .iter()
            .all(|sample| {
                sample.pitch_rad.abs().to_degrees() <= SETTLE_PITCH_DEG
                    && sample.pitch_rate_rad_s.abs().to_degrees() <= SETTLE_RATE_DEG_S
            })
            .then_some(dwell[0].tick)
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Quiet,
    Input,
    Disturbance,
    Combined,
    Brake,
}

impl Phase {
    const ALL: [Self; 5] = [
        Self::Quiet,
        Self::Input,
        Self::Brake,
        Self::Disturbance,
        Self::Combined,
    ];

    const fn label(self) -> &'static str {
        match self {
            Self::Quiet => "quiet",
            Self::Input => "accelerate_release",
            Self::Disturbance => "disturbance",
            Self::Combined => "combined",
            Self::Brake => "brake_release",
        }
    }

    const fn maneuver(self) -> Maneuver {
        match self {
            Self::Quiet | Self::Disturbance => Maneuver::Coast,
            Self::Input | Self::Combined => Maneuver::Accelerate,
            Self::Brake => Maneuver::Brake,
        }
    }

    const fn has_bump(self) -> bool {
        match self {
            Self::Disturbance | Self::Combined => true,
            Self::Quiet | Self::Input | Self::Brake => false,
        }
    }

    const fn has_input(self) -> bool {
        match self {
            Self::Input | Self::Combined | Self::Brake => true,
            Self::Quiet | Self::Disturbance => false,
        }
    }
}

struct Run {
    score: Score,
    samples: Vec<PhaseSample>,
}

fn measured(case: Case, mode: Mode<'_>, conditions: Conditions) -> Run {
    let mut samples = Vec::new();
    let score = trial_with::<2, 0>(
        case,
        mode,
        riders::Profile::Reduced,
        case.plant(),
        SETTLE_DEADLINE_TICK,
        conditions,
        |row| {
            samples.push(PhaseSample {
                tick: row.tick,
                pitch_rad: row.state.deck().as_radians(),
                pitch_rate_rad_s: row.state.deck_rate().as_radians_per_second(),
                speed_m_s: row.state.speed().as_meters_per_second(),
                acceleration_m_s2: row.accel,
                ankle_nm: row.ankle,
                commanded: (START..case.release()).contains(&row.tick),
            });
        },
    );
    Run { score, samples }
}

// Compare only matching ticks from independent runs of the SAME controller.
// The remaining signal is the additional response to the pulse, even while
// the rider is requesting acceleration.
fn difference(run: &Run, control: &Run) -> Option<Vec<PhaseSample>> {
    if !run.score.is_completed()
        || !control.score.is_completed()
        || run.samples.len() != control.samples.len()
    {
        return None;
    }
    run.samples
        .iter()
        .zip(&control.samples)
        .map(|(a, b)| {
            (a.tick == b.tick).then_some(PhaseSample {
                tick: a.tick,
                commanded: (START..START + 50).contains(&a.tick),
                speed_m_s: a.speed_m_s - b.speed_m_s,
                pitch_rad: a.pitch_rad - b.pitch_rad,
                pitch_rate_rad_s: a.pitch_rate_rad_s - b.pitch_rate_rad_s,
                acceleration_m_s2: a.acceleration_m_s2 - b.acceleration_m_s2,
                ankle_nm: a.ankle_nm - b.ankle_nm,
            })
        })
        .collect()
}

fn paired_fields(run: &Run, control: &Run, mass: f64) -> String {
    let Some(extra) = difference(run, control) else {
        return ",,,,,,,".into();
    };
    let start = (START + 50) as usize;
    let post = &extra[start..start + 500];
    let pitch = extra
        .iter()
        .map(|s| s.pitch_rad.abs().to_degrees())
        .fold(0., f64::max);
    let speed = extra.iter().map(|s| s.speed_m_s.abs()).fold(0., f64::max);
    let signed = post.iter().map(|s| s.acceleration_m_s2).sum::<f64>() * mass * DT;
    let absolute = post.iter().map(|s| s.acceleration_m_s2.abs()).sum::<f64>() * mass * DT;
    let corrections = post
        .windows(2)
        .filter(|w| w[0].ankle_nm * w[1].ankle_nm < 0.)
        .count();
    let oscillations = post
        .windows(2)
        .filter(|w| w[0].pitch_rad * w[1].pitch_rad < 0.)
        .count();
    let settle = settling_index(&extra, start).map(|tick| (tick - START - 50) * 2);
    let residual = post.last().expect("complete second").speed_m_s;
    format!(
        "{pitch:.6},{speed:.6},{corrections},{oscillations},{},{signed:.6},{absolute:.6},{residual:.6}",
        opt(settle)
    )
}

fn input_fields(run: &Run, case: Case, conditions: Conditions) -> String {
    if !run.score.is_completed() || case.maneuver == Maneuver::Coast {
        return ",,,,,,,".into();
    }
    let direction = if case.maneuver == Maneuver::Brake {
        -case.direction
    } else {
        case.direction
    };
    let target = REQUEST_MPS * conditions.lean_deg / 3.;
    // Measure the second request from the reversal sample in the new direction.
    let (samples, sign) = if conditions.reversal {
        let mid = u32::midpoint(START, case.release()) as usize;
        (&run.samples[mid..], -direction)
    } else {
        (&run.samples[..], direction)
    };
    let m = phase_metrics(samples, sign, target);
    format!(
        "{},{},{},{},{},{},{},{}",
        opt(m.onset_ms),
        optf(m.gain),
        opt(m.rise_ms),
        optf(m.target_miss_m_s),
        optf(m.overshoot_m_s),
        optf(m.jerk_rms_m_s3),
        m.oscillations,
        optf(m.residual_error_m_s)
    )
}

fn emit(phase: Phase, mut case: Case, mut conditions: Conditions) {
    case.maneuver = phase.maneuver();
    conditions.bump = phase.has_bump();
    for (controller, mode) in [
        ("Keel", Mode::Ride),
        ("RefloatLevel", Mode::Refloat),
        ("TrailFeel", Mode::Trail),
    ] {
        let run = measured(case, mode, conditions);
        let (paired, control_status) = if conditions.bump {
            let control = measured(
                case,
                mode,
                Conditions {
                    bump: false,
                    ..conditions
                },
            );
            (
                paired_fields(&run, &control, case.mass),
                super::status(&control.score),
            )
        } else {
            (",,,,,,,".to_owned(), String::new())
        };
        let release = if phase == Phase::Disturbance {
            START + 50
        } else {
            case.release()
        };
        let settled = if run.score.is_completed() {
            settling_index(&run.samples, release as usize).map(|tick| (tick - release) * 2)
        } else {
            None
        };
        let failure = run.score.peak_deg > 8. || settled.is_none_or(|ms| ms > 750);
        println!(
            "{},{},{},{},{},{},{},{},{},{controller},{},{},{:.6},{},{},{paired},{},{failure}",
            phase.label(),
            case.mass,
            conditions.speed_m_s,
            case.direction,
            conditions.limit_a,
            conditions.lean_deg,
            conditions.jitter,
            conditions.reversal,
            conditions.speed_m_s.to_bits() == 5_f64.to_bits(),
            super::status(&run.score),
            control_status,
            run.score.peak_deg,
            run.score.constrained_ms,
            input_fields(&run, case, conditions),
            opt(settled)
        );
    }
}

pub(super) fn report() {
    println!(
        "phase,mass_kg,speed_mps,direction,authority_a,lean_deg,jitter,reversal,holdout,controller,status,control_status,peak_pitch_deg,limited_ms,delay_ms,gain,rise_ms,target_miss_mps,overshoot_mps,jerk_rms_mps3,oscillations,residual_error_mps,extra_pitch_deg,extra_speed_mps,extra_corrections,extra_oscillations,extra_settle_ms,signed_impulse_ns,absolute_impulse_ns,extra_residual_mps,settle_ms,recovery_failure"
    );
    for mass in [55., 85., 115.] {
        for direction in [-1., 1.] {
            let case = Case {
                direction,
                mass,
                rider_rate_gain: 0.20,
                ..Case::default()
            };
            for speed_m_s in [3., 7., 9., 5.] {
                for limit_a in [40., 60.] {
                    for jitter in [false, true] {
                        let conditions = Conditions {
                            speed_m_s,
                            limit_a,
                            jitter,
                            ..Conditions::default()
                        };
                        for phase in Phase::ALL {
                            if phase.has_input() {
                                for lean_deg in [1.5, 4.5] {
                                    for reversal in [false, true] {
                                        emit(
                                            phase,
                                            case,
                                            Conditions {
                                                lean_deg,
                                                reversal,
                                                ..conditions
                                            },
                                        );
                                    }
                                }
                            } else {
                                emit(
                                    phase,
                                    case,
                                    Conditions {
                                        lean_deg: 0.,
                                        ..conditions
                                    },
                                );
                            }
                        }
                    }
                }
            }
        }
    }
}

fn opt(value: Option<u32>) -> String {
    value.map_or_else(String::new, |v| v.to_string())
}
fn optf(value: Option<f64>) -> String {
    value
        .filter(|v| v.is_finite())
        .map_or_else(String::new, |v| format!("{v:.6}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic(speed: impl Fn(u32) -> f64) -> Vec<PhaseSample> {
        (0..=3000)
            .map(|tick| PhaseSample {
                tick,
                speed_m_s: speed(tick),
                commanded: (100..200).contains(&tick),
                ..PhaseSample::default()
            })
            .collect()
    }

    #[test]
    fn prompt_settled_input_meets_target_without_overshoot() {
        let samples = synthetic(|tick| {
            if tick < 100 {
                0.0
            } else {
                0.15 * (1.0 - (-(f64::from(tick - 100) / 120.0)).exp())
            }
        });
        let metrics = phase_metrics(&samples, 1.0, 0.15);
        assert_eq!(metrics.onset_ms, Some(26));
        assert!(metrics.settle_ms.is_some());
        assert!(metrics.target_miss_m_s.unwrap() < 0.002);
        assert_eq!(metrics.oscillations, 0);
    }

    #[test]
    fn oscillatory_response_is_reported_and_never_settles() {
        let mut samples = synthetic(|tick| {
            if tick < 100 {
                0.0
            } else {
                0.15 + 0.08 * (f64::from(tick - 100) / 100.0).sin()
            }
        });
        for sample in &mut samples[100..] {
            let phase = f64::from(sample.tick - 100) / 100.0;
            sample.pitch_rad = 0.04 * phase.sin();
            sample.pitch_rate_rad_s = 0.4 * phase.cos();
        }
        let metrics = phase_metrics(&samples, 1.0, 0.15);
        assert!(metrics.oscillations > 0);
        assert!(metrics.overshoot_m_s.unwrap() > 0.05);
        assert_eq!(metrics.settle_ms, None);
    }

    #[test]
    fn sluggish_and_missing_responses_keep_misses_visible() {
        let sluggish = synthetic(|tick| {
            if tick < 500 {
                0.0
            } else {
                0.05 * (1.0 - (-(f64::from(tick - 500) / 300.0)).exp())
            }
        });
        let missed = phase_metrics(&sluggish, 1.0, 0.15);
        assert!(missed.onset_ms.unwrap() > 900);
        assert!(missed.target_miss_m_s.unwrap() > 0.09);
        let mut never = synthetic(|_| 0.0);
        for sample in &mut never[100..] {
            sample.pitch_rad = 0.04;
        }
        assert_eq!(phase_metrics(&never, 1.0, 0.15).onset_ms, None);
        assert_eq!(phase_metrics(&never, 1.0, 0.15).settle_ms, None);
    }
}
