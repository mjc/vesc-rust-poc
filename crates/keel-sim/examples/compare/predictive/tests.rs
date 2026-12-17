use super::Predictive;
use crate::{DT, Experiment, KT, LIMIT, Mode, Plant, PlantState};
use core::f64::consts::TAU;

// Use the same two-tick acquisition and three-tick command delays as the
// coupled plant. Capture the *previous* interval current alongside motion.
fn step(rig: &mut Experiment<2, 0>, tick: u32, state: PlantState, mode: Mode<'_>) -> (f64, f64) {
    let requested = rig
        .command(tick, state, Plant::default_fixture(), mode)
        .unwrap();
    assert!(requested.is_finite() && requested.abs() <= LIMIT);
    let delivered = rig.apply(requested).unwrap();
    (requested, KT * delivered.mean().as_amps())
}

#[test]
fn equilibrium_and_steady_cruise_command_zero() {
    for cruise_rotor in [-60.0, 0.0, 52.83] {
        let mut ctrl = Predictive::default();
        for _ in 0..200 {
            let iq = ctrl.command(0.0, 0.0, cruise_rotor, 0.0);
            assert!(iq.is_finite());
            assert!(
                iq.abs() < 1e-12,
                "unexpected startup kick {iq} at rotor {cruise_rotor}"
            );
        }
    }
}

#[test]
fn exact_odd_symmetry_under_sign_reflection() {
    let mut pos = Predictive::default();
    let mut neg = Predictive::default();
    let mut iq_pos = 0.0;
    let mut iq_neg = 0.0;
    for tick in 0..400 {
        let t = f64::from(tick) * DT;
        let pitch = 0.04 * (5.0 * t).sin() + 0.015 * (19.0 * t).cos();
        let gyro = 0.20 * (5.0 * t).cos() - 0.285 * (19.0 * t).sin();
        let rotor = 52.8 + 4.0 * (3.0 * t).sin();
        let u_pos = pos.command(pitch, gyro, rotor, iq_pos);
        let u_neg = neg.command(-pitch, -gyro, -rotor, iq_neg);
        assert!(u_pos.is_finite() && u_neg.is_finite());
        assert!(
            (u_pos + u_neg).abs() < 1e-9,
            "asymmetry at tick {tick}: u_pos={u_pos}, u_neg={u_neg}"
        );
        iq_pos += (u_pos.clamp(-LIMIT, LIMIT) - iq_pos) * (1.0 - (-1.0_f64).exp());
        iq_neg += (u_neg.clamp(-LIMIT, LIMIT) - iq_neg) * (1.0 - (-1.0_f64).exp());
    }
    assert!(iq_pos.abs() > 0.1, "controller produced trivial output");
}

#[test]
fn bounds_and_finiteness_on_extreme_and_nonfinite_inputs() {
    let mut ctrl = Predictive::default();
    let cases = [
        (0.5, 10.0, 100.0, 60.0),
        (-0.5, -10.0, -100.0, -60.0),
        (f64::NAN, 0.0, 0.0, 0.0),
        (0.0, f64::INFINITY, 0.0, 0.0),
        (0.0, 0.0, f64::NEG_INFINITY, 0.0),
        (0.0, 0.0, 0.0, f64::NAN),
        (0.02, 0.1, 50.0, 2.0),
    ];
    for (p, g, r, iq) in cases {
        let out = ctrl.command(p, g, r, iq);
        assert!(
            out.is_finite(),
            "non-finite output {out} for ({p}, {g}, {r}, {iq})"
        );
        assert!(out.abs() <= LIMIT, "output {out} exceeded ±{LIMIT} A");
    }
    let recovery = ctrl.command(0.05, 0.2, 50.0, 0.0);
    assert!(
        recovery > 1.0,
        "expected positive restoring current after recovery, got {recovery}"
    );
}

#[test]
fn delay_pipeline_moderates_repeated_commands_while_actuator_is_in_flight() {
    let mut ctrl = Predictive::default();
    let pitch = 2.0_f64.to_radians();
    let first = ctrl.command(pitch, 0.0, 50.0, 0.0);
    let mut fifth = first;
    for _ in 0..5 {
        fifth = ctrl.command(pitch, 0.0, 50.0, 0.0);
    }
    assert!(
        first > 1.0,
        "expected positive initial current, got {first}"
    );
    assert!(
        fifth < first * 0.85,
        "expected pipeline prediction to back off in-flight command: first={first}, fifth={fifth}"
    );
}

#[test]
fn nonlinear_angle_envelope_stiffens_progressively_and_damps_slow_rocking() {
    let small_angle = 0.5_f64.to_radians();
    let large_angle = 6.0_f64.to_radians();
    let mut c_small = Predictive::default();
    let mut c_large = Predictive::default();
    let u_small = c_small.command(small_angle, 0.0, 0.0, 0.0);
    let u_large = c_large.command(large_angle, 0.0, 0.0, 0.0);
    assert!(u_small > 0.0 && u_large > 0.0);
    assert!(
        u_large / large_angle > 1.25 * (u_small / small_angle),
        "expected progressive nonlinear stiffening: small_gain={}, large_gain={}",
        u_small / small_angle,
        u_large / large_angle
    );

    for mode in [Mode::Coupled, Mode::Predictive] {
        let mut rig = Experiment::default();
        let period = 1000_u32;
        let omega = TAU / (f64::from(period) * DT);
        let mut work = 0.0;
        for tick in 0..2500 + period {
            let phase = omega * f64::from(tick) * DT;
            let state = PlantState::try_new(
                keel_sim::units::Distance::ZERO,
                keel_sim::units::Speed::ZERO,
                keel_sim::units::Angle::from_radians(0.01 * phase.sin()),
                keel_sim::units::AngularVelocity::from_radians_per_second(
                    0.01 * omega * phase.cos(),
                ),
                keel_sim::units::Angle::ZERO,
                keel_sim::units::AngularVelocity::ZERO,
            )
            .unwrap();
            let (_, torque) = step(&mut rig, tick, state, mode);
            if tick >= 2500 {
                work -= torque * state.deck_rate().as_radians_per_second() * DT;
            }
        }
        assert!(
            work < 0.0,
            "expected dissipative work on slow rocking, got {work}"
        );
    }
}

#[test]
fn wheel_surge_opposes_a_transient_speed_change() {
    let mut ctrl = Predictive::default();
    for _ in 0..20 {
        let _ = ctrl.command(0.0, 0.0, 50.0, 0.0);
    }
    let kick = ctrl.command(0.0, 0.0, 52.0, 0.0);
    let mut settled = kick;
    for _ in 0..1000 {
        settled = ctrl.command(0.0, 0.0, 52.0, 0.0);
    }
    assert!(
        kick < -0.5,
        "expected negative surge-damping current on forward rotor step, got {kick}"
    );
    assert!(
        settled.abs() < 0.05,
        "expected steady speed offset to decay, got {settled}"
    );
}

// This deliberately omits mechanics. An external fixture fixes both the
// deck and wheel while we feed the delayed motor current back to each law.
// It can expose a self-amplifying estimate. It cannot measure recovery.
#[test]
fn prescribed_tilt_exposes_current_feedback_without_claiming_ride_behavior() {
    let state = PlantState::at_rest()
        .try_with_deck(keel_sim::units::Angle::from_radians(1_f64.to_radians()))
        .unwrap();
    for mode in [Mode::Refloat, Mode::Coupled, Mode::Predictive] {
        let mut rig = Experiment::default();
        let mut at_five_seconds = 0.;
        let mut last = 0.;
        for tick in 0..5000 {
            (last, _) = step(&mut rig, tick, state, mode);
            assert!(
                last.abs() < LIMIT,
                "{mode:?} hit the current limit at tick {tick}"
            );
            if tick == 2499 {
                at_five_seconds = last;
            }
        }
        if matches!(mode, Mode::Refloat) {
            // Constant error keeps integrating up to the 30 A equivalent
            // integral cap in addition to the 20 A equivalent angle term.
            assert!((last - 50. * 0.6075 / KT).abs() < 1e-4);
            assert!(at_five_seconds < last);
        } else {
            // A fixed tilt should have a finite equilibrium below clipping.
            assert!(last > 0. && (last - at_five_seconds).abs() < 1e-5);
        }
    }
}

#[test]
fn rotor_spin_glitch_stays_bounded_and_recovers() {
    let mut ctrl = Predictive::default();
    for _ in 0..50 {
        let _ = ctrl.command(0.0, 0.0, 52.8, 0.0);
    }
    let mut max_during_spin = 0.0_f64;
    for _ in 0..15 {
        let req = ctrl.command(0.0, 0.0, 102.8, 0.0);
        assert!(req.is_finite());
        max_during_spin = max_during_spin.max(req.abs());
    }
    assert!(
        max_during_spin < 25.0,
        "air-spin glitch caused excessive current command: {max_during_spin}"
    );
    let mut final_req = 0.0;
    for _ in 0..500 {
        final_req = ctrl.command(0.0, 0.0, 52.8, 0.0);
    }
    assert!(
        final_req.abs() < 0.1,
        "failed to recover after spin glitch: {final_req}"
    );
}

#[test]
fn closed_loop_delayed_deck_holds_against_sustained_load() {
    use keel_sim::units::{Angle, AngularVelocity, Speed};
    for mode in [Mode::Coupled, Mode::Predictive] {
        let mut rig = Experiment::default();
        let mut deck = 5_f64.to_radians();
        let mut deck_rate = 0.;
        let mut speed = 7.;
        // Apply 10 Nm nose-down to a free axle with a passive deck spring.
        for tick in 0..750 {
            let state = PlantState::at_rest()
                .try_with_speed(Speed::from_meters_per_second(speed))
                .and_then(|s| s.try_with_deck(Angle::from_radians(deck)))
                .and_then(|s| {
                    s.try_with_deck_rate(AngularVelocity::from_radians_per_second(deck_rate))
                })
                .unwrap();
            let (_, torque) = step(&mut rig, tick, state, mode);
            let alpha = (-torque - 120. * deck - 6. * deck_rate + 10.) / 0.5;
            deck += deck_rate * DT + 0.5 * alpha * DT * DT;
            deck_rate += alpha * DT;
            speed += (torque / (0.1325 * 88.42)) * DT;
        }
        assert!(
            deck.to_degrees().abs() < 1.5 && deck_rate.to_degrees().abs() < 1.0,
            "delayed deck failed to hold sustained load: theta={} deg, omega={} deg/s",
            deck.to_degrees(),
            deck_rate.to_degrees()
        );
    }
}

#[test]
fn analytic_newton_terms_match_independent_cost_differences() {
    use super::{PlantState, Problem, SENS};
    let problem = Problem {
        surge_weight: super::Q_SURGE,
        free_states: [PlantState {
            pitch: 0.08,
            rate: -0.7,
            surge: 0.12,
            iq: 2.,
            residual: 0.,
        }; 4],
        sens: &SENS,
        weights: [2., 6., 14., 70.],
        u_prev: -3.,
    };
    let moves = [8., -12., 5., -1.5];
    let (gradient, hessian) = problem.derivatives(&moves);
    let step = 1e-4;
    for (i, component) in gradient.iter().enumerate() {
        let [lo, hi] = [-step, step].map(|offset| {
            let mut perturbed = moves;
            perturbed[i] += offset;
            perturbed
        });
        let slope = (problem.cost(&hi) - problem.cost(&lo)) / (2. * step);
        assert!((component - slope).abs() < 1e-5);
        let [left, right] = [lo, hi].map(|u| problem.derivatives(&u).0);
        for (j, value) in hessian[i].iter().enumerate() {
            let curvature = (right[j] - left[j]) / (2. * step);
            assert!((value - curvature).abs() < 1e-6);
        }
    }
}

#[test]
fn coupled_prediction_matches_the_upright_mechanical_plant() {
    use super::{PlantState, StepGains, step_plant};
    use keel_sim::{
        AppliedLoads,
        units::{Angle, AngularVelocity, Force, Torque},
    };
    let plant = Plant::default_fixture();
    let state = crate::PlantState::at_rest()
        .try_with_deck(Angle::from_radians(0.02))
        .and_then(|s| s.try_with_deck_rate(AngularVelocity::from_radians_per_second(-0.15)))
        .unwrap();
    for iq in [-40., 0., 40.] {
        for ankle in [-8., 0., 8.] {
            let response = plant
                .evaluate(
                    state,
                    AppliedLoads::try_new(
                        Torque::from_newton_meters(KT * iq),
                        Torque::from_newton_meters(ankle),
                        Force::ZERO,
                    )
                    .unwrap(),
                )
                .unwrap();
            let input = PlantState {
                pitch: state.deck().as_radians(),
                rate: state.deck_rate().as_radians_per_second(),
                iq,
                ..PlantState::default()
            };
            let next = step_plant(
                input,
                iq,
                -ankle,
                StepGains {
                    coupled: true,
                    ..StepGains::compute()
                },
            );
            let actual_deck = response.deck().as_radians_per_second_squared();
            let actual_axle = response.axle().as_meters_per_second_squared();
            assert!(((next.rate - input.rate) / DT - actual_deck).abs() < 1e-9);
            assert!(
                (next.surge / DT - actual_axle).abs() < 1e-9,
                "predicted {} actual {}",
                next.surge / DT,
                actual_axle
            );
        }
    }
}

#[test]
fn coupled_residual_cancels_steady_rim_and_joint_forces_at_constant_speed() {
    use super::{COUPLING, RADIUS};
    for iq in [-15., 15.] {
        let mut controller = Predictive {
            coupled: true,
            ..Predictive::default()
        };
        for _ in 0..300 {
            controller.command(0.02, 0., 7. / RADIUS, iq);
        }
        // On a steady climb the deck reaction is exactly opposite
        // the motor. The observed force also includes the lean moment.
        let expected = -KT * iq * (1. / RADIUS + COUPLING);
        assert!((controller.residual - expected).abs() < 1e-6);
    }
}

#[test]
fn both_sensitivity_tables_reproduce_rollout_with_nonzero_force_and_torque() {
    use super::{BLOCK_TICKS, COUPLED_SENS, PlantState, Problem, SENS, StepGains, step_plant};
    for (coupled, sens) in [(false, &*SENS), (true, &*COUPLED_SENS)] {
        let gains = StepGains {
            coupled,
            ..StepGains::compute()
        };
        let mut actual = PlantState {
            pitch: 0.04,
            rate: -0.5,
            iq: 9.,
            surge: 0.071,
            residual: -25.,
        };
        let mut free = actual;
        let mut disturbance = 4.;
        let moves = [-60., 27., 60., -1.];
        let mut problem = Problem {
            surge_weight: super::Q_SURGE,
            sens,
            free_states: [free; 4],
            u_prev: 0.,
            weights: [1.; 4],
        };
        for (block, &ticks) in BLOCK_TICKS.iter().enumerate() {
            for _ in 0..ticks {
                free = step_plant(free, 0., disturbance, gains);
                actual = step_plant(actual, moves[block], disturbance, gains);
                disturbance *= gains.alpha_d_hor;
            }
            problem.free_states[block] = free;
            let predicted = problem.state(block, &moves);
            for difference in [
                actual.pitch - predicted.pitch,
                actual.rate - predicted.rate,
                actual.iq - predicted.iq,
                actual.surge - predicted.surge,
            ] {
                assert!(
                    difference.abs() < 1e-12,
                    "coupled={coupled}, block={block}, error={difference}"
                );
            }
        }
    }
}

#[test]
fn embedded_first_move_matches_fresh_nonlinear_solves_near_rest() {
    for pitch in [-0.002_f32, 0., 0.002] {
        for rate in [-0.03_f32, 0., 0.03] {
            for iq in [-1.0_f32, 0., 1.] {
                let full = Predictive::default().command(pitch.into(), rate.into(), 0., iq.into());
                let local = keel_core::first_move(pitch, rate, iq).unwrap();
                assert!(
                    (full - f64::from(local)).abs() < 0.005,
                    "{pitch} {rate} {iq}: {full} vs {local}"
                );
            }
        }
    }
}
