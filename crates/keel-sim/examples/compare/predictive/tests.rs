use super::Predictive;
use crate::{DT, Experiment, KT, LIMIT, Mode, Model, State};
use core::f64::consts::TAU;

// Use the same two-tick acquisition and three-tick command delays as the
// coupled plant. Capture the *previous* interval current alongside motion.
fn step(rig: &mut Experiment<2, 0>, tick: u32, state: State) -> (f64, f64) {
    let requested = rig.command(tick, state, Model::default(), Mode::Predictive);
    assert!(requested.is_finite() && requested.abs() <= LIMIT);
    let delivered = rig.apply(requested).unwrap();
    (requested, KT * delivered.mean)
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

    let mut rig = Experiment::default();
    let period = 1000_u32;
    let omega = TAU / (f64::from(period) * DT);
    let mut work = 0.0;
    for tick in 0..2500 + period {
        let phase = omega * f64::from(tick) * DT;
        let state = State {
            deck: 0.01 * phase.sin(),
            deck_rate: 0.01 * omega * phase.cos(),
            ..State::default()
        };
        let (_, torque) = step(&mut rig, tick, state);
        if tick >= 2500 {
            work -= torque * state.deck_rate * DT;
        }
    }
    assert!(
        work < 0.0,
        "expected dissipative work on slow rocking, got {work}"
    );
}

#[test]
fn wheel_surge_opposes_transient_speed_change_and_avoids_stalled_runaway() {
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

    let mut rig = Experiment::default();
    let state = State {
        deck: 1_f64.to_radians(),
        ..State::default()
    };
    for tick in 0..500 {
        let (request, _) = step(&mut rig, tick, state);
        assert!(
            request.abs() < LIMIT * 0.5,
            "stalled wheel runaway at {request} A"
        );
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
    let mut rig = Experiment::default();
    let mut state = State {
        deck: 5_f64.to_radians(),
        speed: 7.,
        ..State::default()
    };
    // Apply 10 Nm nose-down to a free axle with a passive deck spring.
    for tick in 0..750 {
        let (_, torque) = step(&mut rig, tick, state);
        let alpha = (-torque - 120. * state.deck - 6. * state.deck_rate + 10.) / 0.5;
        state.deck += state.deck_rate * DT + 0.5 * alpha * DT * DT;
        state.deck_rate += alpha * DT;
        state.speed += (torque / (0.1325 * 88.42)) * DT;
    }
    let theta = state.deck;
    let omega = state.deck_rate;
    assert!(
        theta.to_degrees().abs() < 1.5 && omega.to_degrees().abs() < 1.0,
        "delayed deck failed to hold sustained load: theta={} deg, omega={} deg/s",
        theta.to_degrees(),
        omega.to_degrees()
    );
}

#[test]
fn analytic_newton_terms_match_independent_cost_differences() {
    use super::{PlantState, Problem, SENS};
    let problem = Problem {
        free_states: [PlantState {
            pitch: 0.08,
            rate: -0.7,
            surge: 0.12,
            iq: 2.,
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
