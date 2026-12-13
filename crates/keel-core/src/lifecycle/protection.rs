//! Independent vetoes for a low-speed test fixture. The phase-current
//! caps must already account for firmware derating and battery authority.
use super::{Bounds, Protection};

/// Measured interlocks. Never infer traction from speed alone.
#[derive(Clone, Copy)]
pub struct Electrical {
    /// DC bus, V.
    pub volts: f32,
    /// Winding temperature, Celsius.
    pub motor_c: f32,
    /// Power stage temperature, Celsius.
    pub fet_c: f32,
    /// Signed duty fraction.
    pub duty: f32,
    /// Independently confirmed rolling contact.
    pub traction: bool,
    /// Any active firmware fault.
    pub firmware_fault: bool,
}

/// Explicit limits for the fixture. No production defaults.
#[derive(Clone, Copy)]
pub struct Envelope {
    /// Available drive magnitude in A.
    pub drive_a: f32,
    /// Available braking magnitude in A.
    pub brake_a: f32,
    /// Lower bus cutoff in V.
    pub min_v: f32,
    /// Upper bus cutoff in V.
    pub max_v: f32,
    /// Motor cutoff, Celsius.
    pub max_motor_c: f32,
    /// Power stage cutoff, Celsius.
    pub max_fet_c: f32,
    /// Absolute duty cutoff.
    pub max_abs_duty: f32,
}

impl Envelope {
    /// Inhibit outside the fixture envelope. Near zero wheel speed both
    /// directions receive only the smaller of drive and braking authority.
    #[must_use]
    pub fn check(self, e: Electrical, wheel_speed_mps: f32) -> Protection {
        if !(e.traction
            && !e.firmware_fault
            && wheel_speed_mps.is_finite()
            && self.drive_a > 0.
            && self.drive_a <= 60.
            && self.brake_a > 0.
            && self.brake_a <= 60.
            && self.min_v > 0.
            && e.volts > self.min_v
            && e.volts < self.max_v
            && self.max_v.is_finite()
            && self.max_motor_c.is_finite()
            && (-40. ..self.max_motor_c).contains(&e.motor_c)
            && self.max_fet_c.is_finite()
            && (-40. ..self.max_fet_c).contains(&e.fet_c)
            && e.duty.abs() < self.max_abs_duty
            && self.max_abs_duty <= 1.)
        {
            return Protection::Blocked;
        }
        let caps = if wheel_speed_mps.abs() <= 0.05 {
            Bounds::symmetric(self.drive_a.min(self.brake_a))
        } else if wheel_speed_mps > 0. {
            Bounds {
                low: -self.brake_a,
                high: self.drive_a,
            }
        } else {
            Bounds {
                low: -self.drive_a,
                high: self.brake_a,
            }
        };
        Protection::Available(caps)
    }
}
