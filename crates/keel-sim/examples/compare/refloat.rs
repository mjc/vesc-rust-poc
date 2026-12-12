//! Host-only, narrow reference adapter for Refloat's normal level PID.
//!
//! Pinned profile: Refloat source `cebf15336b9a77e9e99d020e4664c4575fa77a77`,
//! 500 Hz control, kp=20, kp2=0.6, ki=0.005, `ki_limit=0`, brake gains 1,
//! 60 A symmetric motor-current limits, 25 Hz output-current EMA. No soft start.
//! Inputs are radians, radians/second, ERPM and seconds; angle/rate are clockwise
//! positive (nose down), ERPM positive forward; output is signed motor current A.
//! This models only the level-mode PID and output smoothing/limit, not whole
//! Refloat behavior (IMU estimation, setpoint/tiltback, braking, traction,
//! boosters, darkride, battery limits, or startup state).

const LOOP_HZ: f64 = 500.0;
const KP: f64 = 20.0;
const KP2: f64 = 0.6;
const KI: f64 = 0.005;
const CURRENT_LIMIT_A: f64 = 60.0;
const MOTOR_NM_PER_A: f64 = 0.62775;
const EMA_CUTOFF_HZ: f64 = 25.0;
const REFLOAT_TORQUE_COMPAT_NM: f64 = 1.5 * 15.0 * 0.027;

#[derive(Debug, Clone)]
pub struct Refloat {
    integral_nm: f64,
    current_a: f64,
    limited: bool,
}

impl Refloat {
    pub fn new() -> Self {
        Self {
            integral_nm: 0.0,
            current_a: 0.0,
            limited: false,
        }
    }

    pub fn limited(&self) -> bool {
        self.limited
    }

    /// Return Refloat's smoothed level-PID current request in amperes.
    pub fn step(&mut self, pitch_rad: f64, rate_rad_s: f64, erpm: f64, dt_s: f64) -> f64 {
        if !pitch_rad.is_finite()
            || !rate_rad_s.is_finite()
            || !erpm.is_finite()
            || !dt_s.is_finite()
            || dt_s <= 0.0
        {
            return self.current_a;
        }

        // C's setpoint is zero. Both sensor signs flip when converting to
        // nose-up, then the PID subtracts pitch and subtracts pitch rate.
        let error_deg = pitch_rad.to_degrees();
        let p = error_deg * KP * REFLOAT_TORQUE_COMPAT_NM;
        self.integral_nm += error_deg * KI * REFLOAT_TORQUE_COMPAT_NM * 720.0 * dt_s;
        let rate = rate_rad_s.to_degrees() * KP2 * REFLOAT_TORQUE_COMPAT_NM;
        // Brake scales are unity. The configured motor speed constant is
        // the reciprocal of the physical torque constant in this profile.
        let demand = (p + self.integral_nm + rate) / MOTOR_NM_PER_A;
        self.limited = demand.abs() >= CURRENT_LIMIT_A;
        let requested = demand.clamp(-CURRENT_LIMIT_A, CURRENT_LIMIT_A);
        // src/filters/ema.c: omega=min(2*pi*fc/f, .5); alpha=omega-.5*omega^2.
        let omega = (2.0 * std::f64::consts::PI * EMA_CUTOFF_HZ / LOOP_HZ).min(0.5);
        let alpha = omega - 0.5 * omega * omega;
        self.current_a += alpha * (requested - self.current_a);
        self.current_a
    }
}

impl Default for Refloat {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{CURRENT_LIMIT_A, LOOP_HZ, Refloat};

    #[test]
    fn level_pid_sign_and_rate_damping() {
        let mut r = Refloat::new();
        let down = r.step(0.1, 0.0, 0.0, 1.0 / LOOP_HZ);
        assert!(down > 0.0);
        let mut r = Refloat::new();
        let rate = r.step(0.0, 1.0, 0.0, 1.0 / LOOP_HZ);
        assert!(rate > 0.0);
    }

    #[test]
    fn symmetric_limit_and_ema_are_applied() {
        let mut r = Refloat::new();
        let first = r.step(10.0, 0.0, 0.0, 1.0 / LOOP_HZ);
        assert!(first > 0.0 && first.abs() < CURRENT_LIMIT_A);
        for _ in 0..1000 {
            r.step(10.0, 0.0, 0.0, 1.0 / LOOP_HZ);
        }
        assert!((r.current_a - CURRENT_LIMIT_A).abs() < 1e-9);
    }
}

#[test]
fn matches_pinned_c_history() {
    let mut r = Refloat::new();
    let mut outputs = include_str!("refloat/currents.txt").lines();
    for line in include_str!("refloat/inputs.txt").lines() {
        let values: Vec<f64> = line
            .split_whitespace()
            .map(|v| v.parse().unwrap())
            .collect();
        let [angle, rate, erpm, dt] = values.try_into().unwrap();
        let actual = r.step(angle, rate, erpm, dt);
        let expected: f64 = outputs.next().unwrap().parse().unwrap();
        assert!(
            (actual - expected).abs() < 1e-5,
            "input {line}, C {expected}, Rust {actual}"
        );
    }
    assert!(outputs.next().is_none());
}
