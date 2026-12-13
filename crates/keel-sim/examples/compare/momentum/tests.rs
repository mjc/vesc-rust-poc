use super::*;

#[test]
fn matched_impulse_cancels_even_while_the_deck_rotates() {
    let m = Model::default();
    let mass = m.mass + m.wheel_inertia / m.radius.powi(2);
    for start in [-7., 0., 7.] {
        let mut obs = Observer::default();
        let mut v = start;
        for tick in 0..500 {
            let current = f64::from(tick % 61) - 30.;
            let gyro = (f64::from(tick) * 0.13).sin();
            v += current * KT * DT / (m.radius * mass);
            assert!(
                obs.update(Estimate::Linear, v / m.radius - gyro, gyro, current)
                    .abs()
                    < 1e-10
            );
        }
    }
}

#[test]
fn a_constant_acceleration_contaminates_linear_momentum_but_the_angular_response_decays() {
    let m = Model::default();
    let mut linear = Observer::default();
    let mut angular = Observer::default();
    let arm = m.rider_mass * m.height;
    let inertia = m.rider_inertia + arm * m.height;
    let w = (arm * 9.81 / inertia).sqrt();
    let mass = m.mass + m.wheel_inertia / m.radius.powi(2);
    for tick in 0..2500 {
        let t = f64::from(tick) * DT;
        let rotor = (7. - t) / m.radius;
        let linear_rate = linear.update(Estimate::Linear, rotor, 0., 0.);
        let angular_rate = angular.update(Estimate::Angular, rotor, 0., 0.);
        assert!((linear_rate - mass / (2. * arm) * (1. - (-2. * t).exp())).abs() < 1e-9);
        assert!((angular_rate - arm / inertia * t * (-w * t).exp()).abs() < 1e-9);
    }
}

#[test]
fn angular_estimate_cancels_joint_reaction_and_axle_acceleration_at_upright() {
    let m = Model::default();
    let arm = m.rider_mass * m.height;
    for iq in [-40., 0., 40.] {
        for alpha in [-8., 0., 8.] {
            let mut obs = Observer::default();
            let a = -(m.deck_inertia * alpha + KT * iq) / arm;
            for tick in 0..50 {
                let t = f64::from(tick) * DT;
                let gyro = alpha * t;
                let rotor = a * t / m.radius - gyro;
                assert!(obs.update(Estimate::Angular, rotor, gyro, iq).abs() < 1e-10);
            }
        }
    }
}

use super::super::{Case, Drive, Maneuver, Mode, run};

#[test]
fn unresponsive_wheel_exposes_positive_feedback_in_both_directions() {
    for sign in [-1., 1.] {
        for policy in [Policy::Soft, Policy::Linear, Policy::Angular] {
            let mut rig = Bench::<2>::default();
            let mut motor = Drive::<3>::default();
            let mut first_limit = None;
            let pitch = sign * 1_f64.to_radians();
            for tick in 0..500 {
                let requested = rig.command(tick, policy, Stress::Clean, pitch, 0., 0.);
                if requested.abs() >= LIMIT {
                    first_limit.get_or_insert(2 * tick);
                }
                rig.mean_iq = motor
                    .advance(requested, (-LIMIT, LIMIT), DT, 0.002)
                    .unwrap()
                    .mean;
            }
            assert_eq!(first_limit, matches!(policy, Policy::Linear).then_some(164));
        }
    }
}

#[test]
fn sustained_resistance_reproduces_the_linear_failure() {
    for mass in [55., 85., 115.] {
        for rider_rate_gain in [0.05, 0.1, 0.2, 0.4] {
            let case = Case {
                mass,
                rider_rate_gain,
                maneuver: Maneuver::Coast,
                ..Case::default()
            };
            let result = run::<2, 0>(case, Mode::Study(Policy::Linear, Stress::Drag), |_| {});
            assert!(result.exit.is_some());
        }
    }
}

#[test]
fn rotor_damping_has_no_startup_kick_and_forgets_a_constant_speed_change() {
    let mut bench = Bench::<2>::default();
    for tick in 0..1000 {
        let rotor = if tick < 10 { 53. } else { 54. };
        let request = bench.command(tick, Policy::Rotor, Stress::Clean, 0., 0., rotor);
        let expected = if tick < 12 {
            0.
        } else {
            -5. * (-2. * DT * f64::from(tick - 12)).exp() / KT
        };
        assert!(
            (request - expected).abs() < 1e-10,
            "{request} vs {expected}"
        );
    }
}

#[test]
fn stale_motor_samples_drop_correction_and_reseed_the_next_interval() {
    for policy in [Policy::Linear, Policy::Angular, Policy::Rotor] {
        let mut bench = Bench::<2>::default();
        for tick in 0..START + 45 {
            let out = bench.command(tick, policy, Stress::Stale, 0., 0., f64::from(tick));
            if (START + 27..=START + 42).contains(&tick) {
                assert!(out.abs() < 1e-12);
            }
            if tick == START + 26 || tick == START + 43 {
                assert!(out.abs() > 0.1);
            }
        }
    }
}

#[test]
fn delayed_rider_probe_measures_both_angles_for_twelve_seconds() {
    let case = Case {
        maneuver: Maneuver::Probe,
        mass: 115.,
        rider_rate_gain: 0.05,
        ..Case::default()
    };
    for policy in [Policy::Fixed, Policy::Rotor] {
        let mut early = 0_f64;
        let mut late = 0_f64;
        let score = crate::trial::<2, 40>(
            case,
            Mode::Study(policy, Stress::Clean),
            riders::Profile::Reduced,
            |r| {
                let peak = r.state.deck.abs().max(r.state.rider.abs()).to_degrees();
                if (case.release()..case.release() + 250).contains(&r.tick) {
                    early = early.max(peak);
                }
                if r.tick >= case.end() - 250 {
                    late = late.max(peak);
                }
            },
        );
        assert!(score.exit.is_none());
        if matches!(policy, Policy::Fixed) {
            assert!(late > early * 2.);
        } else {
            assert!(late < early * 0.2);
        }
        assert!(early > 0.);
    }
}

#[test]
fn mirror_every_controller_with_and_without_wheel_error() {
    for policy in [
        Policy::Fixed,
        Policy::Soft,
        Policy::Rotor,
        Policy::Angular,
        Policy::Linear,
        Policy::FixedLinear,
        Policy::FixedAngular,
    ] {
        for stress in [
            Stress::Clean,
            Stress::SmallWheel,
            Stress::LargeWheel,
            Stress::Drag,
            Stress::Stale,
        ] {
            let mut forward = Vec::new();
            let mut reverse = Vec::new();
            let mode = Mode::Study(policy, stress);
            let a = run::<2, 40>(Case::default(), mode, |r| forward.push(r.request));
            let b = run::<2, 40>(
                Case {
                    direction: -1.,
                    ..Case::default()
                },
                mode,
                |r| reverse.push(r.request),
            );
            assert_eq!(a.exit, b.exit);
            assert_eq!(forward.len(), reverse.len());
            assert!(
                forward
                    .iter()
                    .zip(reverse)
                    .all(|(x, y)| (x + y).abs() < 1e-8)
            );
        }
    }
}

#[test]
fn support_weights_wheel_torque_but_rejects_matched_acceleration() {
    let model = Model::default();
    let mass = model.mass + model.wheel_inertia / model.radius.powi(2);
    for iq in [-40., -5., 5., 40.] {
        for rolling in [false, true] {
            let mut rig = Bench::<2> {
                mean_iq: iq,
                ..Bench::default()
            };
            let accel = if rolling {
                iq * KT / (model.radius * mass)
            } else {
                0.
            };
            for tick in 0..1500 {
                let rotor = (7. + f64::from(tick) * DT * accel) / model.radius;
                let requested = rig.command(tick, Policy::Support, Stress::Clean, 0., 0., rotor);
                let age = f64::from(tick.saturating_sub(2)) * DT;
                let residual = if rolling {
                    0.
                } else {
                    iq * KT * (1. - (-2. * age).exp())
                };
                assert!((requested * KT - 0.75 * residual.clamp(-15., 15.)).abs() < 1e-9);
            }
        }
    }
}

#[test]
fn support_loses_the_whole_slow_term_on_stale_data_but_keeps_pitch_and_rate() {
    let mut rig = Bench::<2> {
        mean_iq: 10.,
        ..Bench::default()
    };
    for tick in 0..START + 45 {
        let demand = rig.command(tick, Policy::Support, Stress::Stale, 0.02, 0.1, 0.);
        let extra = KT * demand - 120. * 0.02 - 27.2 * 0.1;
        if (START + 27..=START + 42).contains(&tick) {
            assert!(extra.abs() < 1e-10);
        }
        if tick == START + 26 {
            assert!(extra > 1.);
        }
        if tick == START + 43 {
            assert!(extra > 0. && extra < 0.02);
        }
    }
}
