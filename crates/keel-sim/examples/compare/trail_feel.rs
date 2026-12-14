//! Self-contained 1D reference adapter for the Float Out Boy Trail Feel loop.
//! The constants and equations below are ported from the read-only upstream
//! observer, setpoint, balance PID and allocator sources.

const DT: f32 = 0.002;
const MASS: f32 = 177.0 * 0.453_592_37;
const RADIUS: f32 = 0.1325;
const KT: f32 = 0.62775;
const SCALE: f32 = 0.6075 / KT;
const KP: f32 = 20.0;
const KP2: f32 = 0.6;
const KI: f32 = 0.005;
const KI_LIMIT: f32 = 30.0;

#[derive(Debug, Clone, Copy)]
pub struct StepInput {
    pitch: f32,
    rate: f32,
    speed: f32,
    iq: f32,
    measured_accel: f32,
}

impl StepInput {
    #[expect(
        clippy::cast_possible_truncation,
        reason = "Match firmware f32 sensor precision"
    )]
    pub fn try_new(
        pitch: f64,
        rate: f64,
        speed: f64,
        iq: f64,
        measured_accel: f64,
    ) -> Result<Self, &'static str> {
        let values = [pitch, rate, speed, iq, measured_accel];
        if !values.iter().all(|value| value.is_finite()) {
            return Err("Trail Feel inputs must be finite");
        }
        let [pitch, rate, speed, iq, measured_accel] = values.map(|value| value as f32);
        if ![pitch, rate, speed, iq, measured_accel]
            .iter()
            .all(|value| value.is_finite())
        {
            return Err("Trail Feel inputs exceed firmware precision range");
        }
        Ok(Self {
            pitch,
            rate,
            speed,
            iq,
            measured_accel,
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Preset {
    Trail,
    Default,
}

#[derive(Debug, Clone, Copy)]
struct Tuning {
    tau: f32,
    up: f32,
    down: f32,
    bump: f32,
    dead: f32,
    cap_up: f32,
    cap_down: f32,
    slew: f32,
    release: f32,
    boost: f32,
    speed_boost: f32,
    steep: f32,
    ff_load: f32,
    ff_hit: f32,
    gains: bool,
}

impl Preset {
    fn tuning(self) -> Tuning {
        match self {
            Self::Trail => Tuning {
                tau: 0.08,
                up: 1.8,
                down: 0.5,
                bump: 0.8,
                dead: 0.30,
                cap_up: 7.0,
                cap_down: 3.5,
                slew: 26.0,
                release: 14.0,
                boost: 2.0,
                speed_boost: 0.30,
                steep: 0.35,
                ff_load: 0.18,
                ff_hit: 0.32,
                gains: true,
            },
            Self::Default => Tuning {
                tau: 0.12,
                up: 1.0,
                down: 0.5,
                bump: 0.4,
                dead: 0.3,
                cap_up: 4.0,
                cap_down: 2.0,
                slew: 10.0,
                release: 20.0,
                boost: 1.0,
                speed_boost: 0.0,
                steep: 0.0,
                ff_load: 0.0,
                ff_hit: 0.0,
                gains: false,
            },
        }
    }
}

#[derive(Debug, Clone)]
pub struct TrailFeel {
    tuning: Tuning,
    prev_v: Option<f32>,
    a_meas: f32,
    a_free: f32,
    slow: f32,
    theta: f32,
    integral_a: f32,
    current_a: f32,
    feedforward_a: f32,
}

impl TrailFeel {
    pub fn new(preset: Preset) -> Self {
        Self {
            tuning: preset.tuning(),
            prev_v: None,
            a_meas: 0.0,
            a_free: 0.0,
            slow: 0.0,
            theta: 0.0,
            integral_a: 0.0,
            current_a: 0.0,
            feedforward_a: 0.0,
        }
    }

    pub fn theta_load_deg(&self) -> f64 {
        f64::from(self.theta)
    }
    pub fn integral_a(&self) -> f64 {
        f64::from(self.integral_a)
    }
    pub fn feedforward_a(&self) -> f64 {
        f64::from(self.feedforward_a)
    }

    /// Compute the forward positive motor current for nose-down positive pitch.
    pub fn step(&mut self, input: StepInput) -> f64 {
        let StepInput {
            pitch,
            rate,
            speed,
            iq,
            measured_accel,
        } = input;
        let alpha = DT / (self.tuning.tau + DT);
        let free = (KT / (RADIUS * MASS)) * iq; // zero rolling and aerodynamic drag
        let clamped_accel = measured_accel.clamp(-15.0, 15.0);
        self.a_free += alpha * (free - self.a_free);
        self.a_meas += alpha * (clamped_accel - self.a_meas);
        let load = self.a_free - self.a_meas;
        self.slow += DT / (0.35 + DT) * (load - self.slow);
        let transient = load - self.slow;
        let dir = if speed > 0.0 {
            1.0
        } else if speed < 0.0 {
            -1.0
        } else {
            0.0
        };
        let readiness = ((speed.abs() - 0.25) / (1.0 - 0.25)).clamp(0.0, 1.0);
        let deadband = |v: f32| {
            if v.abs() <= self.tuning.dead {
                0.0
            } else {
                v - self.tuning.dead.copysign(v)
            }
        };
        let travel_load = deadband(load * dir);
        let multiplier =
            1.0 + self.tuning.speed_boost * ((speed.abs() - 4.0) / 6.0).clamp(0.0, 1.0);
        let excess = (travel_load - 1.5).max(0.0);
        let shaped = travel_load + self.tuning.steep * excess * excess / 1.5;
        let sustained = if travel_load >= 0.0 {
            self.tuning.up * multiplier * shaped
        } else {
            self.tuning.down * travel_load
        };
        let hit = self.tuning.bump * multiplier * (transient * dir - self.tuning.dead).max(0.0);
        let target =
            dir * (readiness * (sustained + hit)).clamp(-self.tuning.cap_down, self.tuning.cap_up);
        let reversing = target * self.theta < 0.0;
        let rate_limit = if reversing {
            self.tuning.slew.max(self.tuning.release) * self.tuning.boost
        } else if target.abs() <= self.theta.abs() {
            self.tuning.release
        } else {
            self.tuning.slew
        };
        self.theta += (target - self.theta).clamp(-rate_limit * DT, rate_limit * DT);

        // Upstream Trail Feel separates optional terrain reference from integral windup:
        // integral accumulates baseline pitch error only; `theta` enters as optional current.
        let base_error = pitch.to_degrees();
        let max_i = KI_LIMIT * SCALE;
        self.integral_a =
            (self.integral_a + base_error * KI * 720.0 * SCALE * DT).clamp(-max_i, max_i);
        let gain_p = if self.tuning.gains {
            1.0 + 0.15 * readiness * (travel_load.abs() / 2.0).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let p = base_error * KP * gain_p * SCALE;
        let damping = rate.to_degrees() * KP2 * SCALE;
        let feedback = (p + damping + self.integral_a).clamp(-60.0, 60.0);

        let omega = (2.0 * core::f32::consts::PI * 25.0 / 500.0).min(0.5);
        let ema = omega - 0.5 * omega * omega;
        let filtered_fb = self.current_a + ema * (feedback - self.current_a);

        // Optional current = feedforward + optional proportional terrain angle (`+theta` pitches
        // nose-up in nose-down-positive coordinates). Bounded by Trail Feel's 50% feedback reserve.
        let propulsion_gain = KT / (RADIUS * MASS);
        let ff_raw =
            (self.tuning.ff_load * self.slow + self.tuning.ff_hit * transient) / propulsion_gain;
        let angle_opt = self.theta * KP * gain_p * SCALE;
        let opt_raw = readiness * (ff_raw + angle_opt);
        let lo = (-60.0 - filtered_fb).max(0.5 * feedback.max(filtered_fb).min(0.0));
        let hi = (60.0 - filtered_fb).min(0.5 * feedback.min(filtered_fb).max(0.0));
        let optional = if lo <= hi { opt_raw.clamp(lo, hi) } else { 0.0 };
        self.feedforward_a = optional;
        self.current_a = filtered_fb;
        self.prev_v = Some(speed);
        f64::from((filtered_fb + optional).clamp(-60.0, 60.0))
    }
}

impl Default for TrailFeel {
    fn default() -> Self {
        Self::new(Preset::Trail)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn step(
        controller: &mut TrailFeel,
        pitch: f64,
        rate: f64,
        speed: f64,
        iq: f64,
        accel: f64,
    ) -> f64 {
        controller.step(StepInput::try_new(pitch, rate, speed, iq, accel).unwrap())
    }

    #[test]
    fn invalid_or_unrepresentable_inputs_are_rejected() {
        assert!(StepInput::try_new(f64::NAN, 0.0, 0.0, 0.0, 0.0).is_err());
        assert!(StepInput::try_new(0.0, 0.0, 0.0, f64::INFINITY, 0.0).is_err());
        assert!(StepInput::try_new(0.0, 0.0, 0.0, 0.0, f64::MAX).is_err());
    }

    #[test]
    fn mirror_symmetry_and_allocator_reserve() {
        let mut p = TrailFeel::new(Preset::Trail);
        let mut n = TrailFeel::new(Preset::Trail);
        for _ in 0..1500 {
            let a = step(&mut p, 0.03, 0.1, 3.0, 8.0, 0.0);
            let b = step(&mut n, -0.03, -0.1, -3.0, -8.0, 0.0);
            assert!((a + b).abs() < 1e-4, "a={a} b={b}");
        }
        assert!(p.feedforward_a().abs() <= 30.0);
    }
    #[test]
    fn setpoint_is_separated_from_integral_and_bounded_by_half_feedback() {
        let mut c = TrailFeel::new(Preset::Trail);
        for _ in 0..1000 {
            step(&mut c, 0.0, 0.0, 3.0, 8.3, 0.0);
        }
        assert!(c.theta_load_deg() > 0.0);
        // At zero baseline pitch error, integral stays zero even with nonzero `theta_load`.
        assert!(c.integral_a().abs() < 1e-5);
        // With zero feedback, Trail Feel's 50% feedback reserve bounds optional current to zero.
        assert!(c.feedforward_a().abs() < 1e-5);
        // With positive feedback (accumulated integral or pitch error), optional current activates up to 50% of feedback.
        let mut loaded = TrailFeel::new(Preset::Trail);
        for _ in 0..1000 {
            step(&mut loaded, 0.01, 0.0, 3.0, 8.3, 0.0);
        }
        assert!(loaded.integral_a() > 0.5);
        assert!(loaded.feedforward_a() > 0.5);
        assert!(loaded.feedforward_a() <= 0.5 * f64::from(loaded.current_a) + 1e-3);
    }
}
