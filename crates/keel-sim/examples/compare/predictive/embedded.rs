//! Compare the embedded bench controller with the original f64 solver.
use super::Predictive;
use keel_core::balance::{Bounds, Controller, Observation};

fn observe(pitch: f32, rate: f32, speed: f32, iq: f32) -> Observation {
    Observation {
        pitch,
        rate,
        speed,
        iq,
        dt: 0.002,
    }
}

#[test]
fn constrained_moves_follow_the_host_solver_with_delivered_feedback() {
    let mut control = Controller::default();
    let mut reference = Predictive::default();
    let mut prev = 0.;
    let mut peak = 0_f64;
    for tick in 0_u16..2500 {
        let t = f32::from(tick) * 0.002;
        let wave = (t * 8.).sin();
        let sample = observe(
            0.04 * wave,
            0.32 * (t * 8.).cos(),
            1. + 0.25 * (3. * t).sin(),
            5. * wave,
        );
        let rotor = f64::from(sample.speed) / 0.1325 - f64::from(sample.rate);
        let expected = reference.command(
            sample.pitch.into(),
            sample.rate.into(),
            rotor,
            sample.iq.into(),
        );
        prev = control
            .update(sample, prev, Bounds::symmetric(60.))
            .unwrap();
        peak = peak.max((expected - f64::from(prev)).abs());
    }
    assert!(peak < 0.08, "peak command error {peak}");
}

#[test]
fn solves_large_pitch_cases_where_the_tangent_breaks_down() {
    for sign in [-1_f32, 1.] {
        let s = observe(0.05 * sign, 0.5 * sign, 0., -10. * sign);
        let exact = Predictive::default().command(s.pitch.into(), s.rate.into(), 0., s.iq.into());
        let estimate = Controller::default()
            .update(s, 0., Bounds::symmetric(60.))
            .unwrap();
        assert!(
            (exact - f64::from(estimate)).abs() < 0.02,
            "{exact} vs {estimate}"
        );
    }
}
