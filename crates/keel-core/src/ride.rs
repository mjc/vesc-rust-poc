//! Shared deck control. The caller supplies actuator authority, never a mode.
use crate::balance::{Bounds, Observation, relax};

/// Assumed loaded radius in metres for the Pint fixture.
pub const RADIUS: f32 = 0.1325;
pub(crate) const KT: f32 = 0.62775;
const MASS: f32 = (150. + 27.) * 0.453_592_37;
const EFFECTIVE_MASS: f32 = MASS + 0.06 / (RADIUS * RADIUS);
const WEIGHT: f32 = MASS * 9.81;

/// One continuous engagement. All observations use the nose-down positive frame.
#[derive(Default)]
pub struct Ride {
    center: Option<f32>,
    rate_limit: f32,
    filtered: f32,
    speed: f32,
    load_n: f32,
}

impl Ride {
    /// Estimate signed longitudinal resistance, including unobserved rider motion.
    /// While rolling, a change in slope changes vertical velocity before the
    /// deck has to pitch. At low frequency use wheel impulse instead, so
    /// accelerometer bias cannot integrate indefinitely.
    fn terrain(&mut self, s: Observation, vertical: f32) -> f32 {
        let v = s.speed;
        let dv = (v - self.speed).clamp(-15. * s.dt, 15. * s.dt);
        self.speed = v;
        // For small slopes a_z = v * slope_rate + slope * dv/dt.
        // Regularize the reciprocal near rest, where grade is unobservable.
        let inverse = v / (v * v + 4.);
        let rolling = v * inverse;
        let change = (WEIGHT * vertical * s.dt - self.load_n * dv) * inverse;
        // Matched current and wheel momentum over the same sample interval.
        let impulse = KT / RADIUS * s.iq * s.dt - EFFECTIVE_MASS * dv;
        let alpha = relax(s.dt / 0.35);
        let prediction = self.load_n + change;
        let limit = WEIGHT * 0.15;
        self.load_n =
            (prediction + alpha * (rolling * impulse / s.dt - prediction)).clamp(-limit, limit);
        // Extrapolate over the motor delay and the feedback filter's lag.
        // Only a fraction of the equivalent rim torque is used. Rider motion
        // and drag can produce the same measured load as a grade.
        let ahead = self.load_n + 0.012 * change / s.dt;
        0.25 * rolling * ahead.clamp(-limit, limit) * RADIUS / KT
    }

    /// Return a phase-current proposal in amps. Vertical acceleration is in
    /// world m/s², gravity removed. Invalid samples discard the entire history.
    pub fn update(&mut self, s: Observation, vertical: f32, bounds: Bounds) -> Option<f32> {
        self.control(s, vertical, bounds, 1., 0.)
    }

    pub(crate) fn control(
        &mut self,
        s: Observation,
        vertical: f32,
        bounds: Bounds,
        assistance: f32,
        pushback_deg: f32,
    ) -> Option<f32> {
        const SCALE: f32 = 0.6075 / KT;
        if !(crate::lifecycle::IMU_PERIOD.contains(&s.dt)
            && s.pitch.abs() <= 0.27
            && s.rate.abs() <= 12.
            && s.iq.abs() <= 150.
            && s.speed.abs() <= 40.
            && vertical.abs() <= 80.
            && bounds.usable())
        {
            *self = Self::default();
            return None;
        }
        let pitch = s.pitch.to_degrees();
        let center = self.center.map_or_else(
            || {
                self.speed = s.speed;
                pitch
            },
            |previous| (previous.abs() - 30. * s.dt).max(0.).copysign(previous),
        );
        self.center = Some(center);
        // Refloat's level stiffness and rate damping, with elapsed-time
        // centering and soft start. The load term has no integral authority.
        let rate = (0.6 * s.rate.to_degrees() * SCALE).clamp(-self.rate_limit, self.rate_limit);
        self.rate_limit = (self.rate_limit + 100. * s.dt).min(60.);
        let feedback = 20. * (pitch - center + pushback_deg) * SCALE + rate;
        let support = if assistance > 0. {
            self.terrain(s, vertical)
        } else {
            // Do not replay a load inferred during lost contact.
            self.speed = s.speed;
            self.load_n = 0.;
            0.
        };
        let alpha = relax(core::f32::consts::TAU * 25. * s.dt);
        self.filtered =
            bounds.project(self.filtered + alpha * (bounds.project(feedback) - self.filtered));
        // Preserve stabilizing authority even if the load estimate is wrong.
        let reserve = 0.5 * self.filtered.abs().min(feedback.abs());
        let extra = if self.filtered * feedback > 0. && support * feedback > 0. {
            support.clamp(-reserve, reserve)
        } else {
            0.
        };
        Some(bounds.project(self.filtered + assistance * extra))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vertical_impulse_adds_support_only_while_rolling_and_resets_on_dropout() {
        for speed in [0., 7.] {
            let mut level = Ride::default();
            let mut rise = Ride::default();
            let bounds = Bounds::symmetric(60.);
            let mut s = Observation {
                speed,
                pitch: 0.,
                rate: 0.,
                iq: 0.,
                dt: 0.002,
            };
            for _ in 0..30 {
                level.update(s, 0., bounds).unwrap();
                rise.update(s, 0., bounds).unwrap();
                s.pitch = 0.003;
            }
            let base = level.update(s, 0., bounds).unwrap();
            let loaded = rise.update(s, 3., bounds).unwrap();
            if speed > 0. {
                assert!(loaded > base + 0.1 && loaded <= 1.5 * base);
            } else {
                assert_eq!(base.to_bits(), loaded.to_bits());
            }
            assert!(rise.update(s, f32::NAN, bounds).is_none());
            assert!(rise.update(s, 0., bounds).unwrap().abs() < f32::EPSILON);
        }
    }
}
