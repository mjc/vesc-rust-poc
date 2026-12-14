//! Host-only, narrow reference adapter for Refloat's normal level PID.
//!
//! Pinned profile: Refloat source `e96ddab412de8877c79242260a925b3832b95813`,
//! 500 Hz control, kp=20, kp2=0.6, ki=0.005, `ki_limit=30`, brake gains 1,
//! 60 A symmetric motor-current limits, 25 Hz output-current EMA. No soft start.
//! Inputs are radians, radians/second, ERPM and seconds; angle/rate are clockwise
//! positive (nose down), ERPM positive forward; output is signed motor current A.
//! This models only the level-mode PID and output smoothing/limit, not whole
//! Refloat behavior (IMU estimation, setpoint/tiltback, braking, traction,
//! boosters, darkride, battery limits, or startup state).

const LOOP_HZ: f64 = 500.0;
const KP: f32 = 20.0;
const KP2: f32 = 0.6;
const KI: f32 = 0.005;
const CURRENT_LIMIT_A: f64 = 60.0;
const SPEED_CONSTANT: f32 = 1.0 / 0.62775;
const EMA_CUTOFF_HZ: f64 = 25.0;
const REFLOAT_TORQUE_COMPAT_NM: f32 = 1.5 * 15.0 * 0.027;

#[derive(Debug, Clone, Copy)]
pub struct PositiveDt(f64);

impl PositiveDt {
    pub fn try_new(value: f64) -> Result<Self, &'static str> {
        if value.is_finite() && value > 0.0 {
            Ok(Self(value))
        } else {
            Err("dt must be finite and positive")
        }
    }

    const fn seconds(self) -> f64 {
        self.0
    }
}

#[derive(Debug, Clone, Copy)]
pub struct StepInput {
    pitch_rad: f64,
    rate_rad_s: f64,
    erpm: f64,
    dt: PositiveDt,
}

impl StepInput {
    pub fn try_new(
        pitch_rad: f64,
        rate_rad_s: f64,
        erpm: f64,
        dt_s: f64,
    ) -> Result<Self, &'static str> {
        if !pitch_rad.is_finite() || !rate_rad_s.is_finite() || !erpm.is_finite() {
            return Err("Refloat inputs must be finite");
        }
        let dt = PositiveDt::try_new(dt_s)?;
        #[expect(
            clippy::cast_possible_truncation,
            reason = "Match firmware f32 sensor precision"
        )]
        let fits_firmware = [pitch_rad, rate_rad_s, erpm, dt.seconds()]
            .map(|value| value as f32)
            .iter()
            .all(|value| value.is_finite());
        if !fits_firmware {
            return Err("Refloat inputs exceed firmware precision range");
        }
        Ok(Self {
            pitch_rad,
            rate_rad_s,
            erpm,
            dt,
        })
    }
}

#[derive(Debug, Clone)]
pub struct Refloat {
    integral_nm: f32,
    current_a: f32,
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
    #[expect(
        clippy::cast_possible_truncation,
        reason = "Use the upstream C float boundaries for the IMU, PID and EMA"
    )]
    pub fn step(&mut self, input: StepInput) -> f64 {
        let StepInput {
            pitch_rad,
            rate_rad_s,
            erpm: _erpm,
            dt,
        } = input;
        let dt_s = dt.seconds();

        // C's setpoint is zero. Both sensor signs flip when converting to
        // nose-up, then the PID subtracts pitch and subtracts pitch rate.
        let error_deg = (pitch_rad * 180.0 / core::f64::consts::PI) as f32;
        let p = error_deg * KP * REFLOAT_TORQUE_COMPAT_NM;
        self.integral_nm += error_deg * KI * REFLOAT_TORQUE_COMPAT_NM * 720.0 * dt_s as f32;
        let limit_nm = 30.0 * REFLOAT_TORQUE_COMPAT_NM;
        self.integral_nm = self.integral_nm.clamp(-limit_nm, limit_nm);
        let rate =
            (rate_rad_s * 180.0 / core::f64::consts::PI) as f32 * KP2 * REFLOAT_TORQUE_COMPAT_NM;
        // Brake scales are unity. The configured motor speed constant is
        // the reciprocal of the physical torque constant in this profile.
        let demand = (p + self.integral_nm) * SPEED_CONSTANT + rate * SPEED_CONSTANT;
        self.limited = demand.abs() >= CURRENT_LIMIT_A as f32;
        let requested = demand.clamp(-CURRENT_LIMIT_A as f32, CURRENT_LIMIT_A as f32);
        // src/filters/ema.c: omega=min(2*pi*fc/f, .5); alpha=omega-.5*omega^2.
        let omega = (2.0 * std::f64::consts::PI * EMA_CUTOFF_HZ / LOOP_HZ).min(0.5) as f32;
        let alpha = omega - 0.5 * omega * omega;
        self.current_a += alpha * (requested - self.current_a);
        f64::from(self.current_a)
    }
}

impl Default for Refloat {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{CURRENT_LIMIT_A, LOOP_HZ, Refloat, StepInput};

    fn step(r: &mut Refloat, pitch: f64, rate: f64, erpm: f64, dt: f64) -> f64 {
        r.step(StepInput::try_new(pitch, rate, erpm, dt).unwrap())
    }

    #[test]
    fn level_pid_sign_and_rate_damping() {
        let mut r = Refloat::new();
        let down = step(&mut r, 0.1, 0.0, 0.0, 1.0 / LOOP_HZ);
        assert!(down > 0.0);
        let mut r = Refloat::new();
        let rate = step(&mut r, 0.0, 1.0, 0.0, 1.0 / LOOP_HZ);
        assert!(rate > 0.0);
    }

    #[test]
    fn symmetric_limit_and_ema_are_applied() {
        let mut r = Refloat::new();
        let first = step(&mut r, 10.0, 0.0, 0.0, 1.0 / LOOP_HZ);
        assert!(first > 0.0 && first.abs() < CURRENT_LIMIT_A);
        for _ in 0..1000 {
            step(&mut r, 10.0, 0.0, 0.0, 1.0 / LOOP_HZ);
        }
        assert!((f64::from(r.current_a) - CURRENT_LIMIT_A).abs() < 1e-5);
    }

    #[test]
    fn invalid_inputs_and_non_positive_dt_are_rejected() {
        for dt in [f64::NAN, f64::INFINITY, 0.0, -0.1] {
            assert!(StepInput::try_new(0.0, 0.0, 0.0, dt).is_err());
        }
        assert!(StepInput::try_new(f64::NAN, 0.0, 0.0, 0.002).is_err());
        assert!(StepInput::try_new(0.0, f64::INFINITY, 0.0, 0.002).is_err());
        assert!(StepInput::try_new(0.0, 0.0, f64::NAN, 0.002).is_err());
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
        let actual = r.step(StepInput::try_new(angle, rate, erpm, dt).unwrap());
        let expected: f64 = outputs.next().unwrap().parse().unwrap();
        assert!(
            (actual - expected).abs() < 1e-5,
            "input {line}, C {expected}, Rust {actual}"
        );
    }
    assert!(outputs.next().is_none());
}

// A brief input history alone cannot expose a missing integral limit. Hold
// the error until the accumulator clips, then wait for the output EMA to settle.
#[test]
fn integral_plateau_after_release_matches_upstream() {
    for sign in [-1.0_f64, 1.0] {
        let mut r = Refloat::new();
        for _ in 0..500 {
            r.step(StepInput::try_new(sign * 0.2, 0.0, 0.0, 0.002).unwrap());
        }
        let mut current = 0.0;
        for _ in 0..100 {
            current = r.step(StepInput::try_new(0.0, 0.0, 0.0, 0.002).unwrap());
        }
        assert!(
            (current - sign * 30.0 * 0.6075 / 0.62775).abs() < 0.00001,
            "{current}"
        );
    }
}
