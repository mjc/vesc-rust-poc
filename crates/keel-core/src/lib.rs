//! Keel's direct-drive wheel and deck measurements, independent of firmware I/O.
#![no_std]
#![forbid(unsafe_code)]

/// Session calibration. The package starts without a calibration because
/// the board geometry and motor winding are unknown.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Calibration {
    radius_mm: u16,
    pole_pairs: u16,
    torque_mnm_per_amp: u16,
    zero_deci_deg: i16,
}

/// Wheel quantities under the ideal direct-drive model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motion {
    /// Signed wheel surface speed, which can differ from ground speed during slip.
    pub speed_mps: f32,
    /// Electromagnetic torque divided by radius, before inertia and traction losses.
    pub force_n: f32,
    /// Firmware pitch relative to the calibrated level deck.
    pub pitch_deg: f32,
}

impl Calibration {
    /// Accept a radius of 30–500 mm, 1–128 pole pairs, a torque constant of
    /// 1–5000 mN·m per amp of Iq, and a deck zero within ±30 degrees.
    #[must_use]
    pub fn new(
        radius_mm: u16,
        pole_pairs: u16,
        torque_mnm_per_amp: u16,
        zero_deci_deg: i16,
    ) -> Option<Self> {
        ((30..=500).contains(&radius_mm)
            && (1..=128).contains(&pole_pairs)
            && (1..=5000).contains(&torque_mnm_per_amp)
            && (-300..=300).contains(&zero_deci_deg))
        .then_some(Self {
            radius_mm,
            pole_pairs,
            torque_mnm_per_amp,
            zero_deci_deg,
        })
    }

    /// Radius (mm), pole pairs, torque constant (mN·m/A), deck zero (0.1°).
    #[must_use]
    pub const fn values(self) -> (u16, u16, u16, i16) {
        (
            self.radius_mm,
            self.pole_pairs,
            self.torque_mnm_per_amp,
            self.zero_deci_deg,
        )
    }

    /// Convert a single firmware reading. Reject nonfinite inputs and overflow.
    #[must_use]
    pub fn project(self, erpm: f32, iq_a: f32, pitch_deg: f32) -> Option<Motion> {
        let radius = f32::from(self.radius_mm);
        let turns_per_second = erpm / (60.0 * f32::from(self.pole_pairs));
        let motion = Motion {
            speed_mps: turns_per_second * core::f32::consts::TAU * (radius / 1000.0),
            force_n: iq_a * (f32::from(self.torque_mnm_per_amp) / radius),
            pitch_deg: pitch_deg - f32::from(self.zero_deci_deg) / 10.0,
        };
        (motion.speed_mps.is_finite() && motion.force_n.is_finite() && motion.pitch_deg.is_finite())
            .then_some(motion)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signed_wheel_motion_and_force_are_independent_of_deck_zero() {
        let calibration = Calibration::new(150, 10, 300, -15).unwrap();
        for direction in [-1.0, 1.0] {
            let motion = calibration
                .project(600.0 * direction, -5.0 * direction, 1.0)
                .unwrap();
            assert!((motion.speed_mps - direction * 0.15 * core::f32::consts::TAU).abs() < 1e-5);
            assert!((motion.force_n + direction * 10.0).abs() < 1e-5);
            assert!((motion.pitch_deg - 2.5).abs() < 1e-5);
        }
    }

    #[test]
    fn reject_unknown_geometry_and_nonfinite_measurements() {
        for (r, p, k, z) in [
            (0, 10, 300, 0),
            (150, 0, 300, 0),
            (150, 10, 0, 0),
            (150, 10, 300, 301),
        ] {
            assert!(Calibration::new(r, p, k, z).is_none());
        }
        let calibration = Calibration::new(150, 10, 300, 0).unwrap();
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert!(calibration.project(bad, 0.0, 0.0).is_none());
            assert!(calibration.project(0.0, bad, 0.0).is_none());
            assert!(calibration.project(0.0, 0.0, bad).is_none());
        }
    }
}
