//! Independent vetoes for a low-speed test fixture. The phase-current
//! caps must already account for firmware derating and battery authority.
use super::{Bounds, Protection};
use crate::ride::BoardParams;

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
        if !(e.duty.abs() < self.max_abs_duty && self.max_abs_duty <= 1.) {
            return Protection::Blocked;
        }
        self.phase_limits(e, wheel_speed_mps)
    }

    fn phase_limits(self, e: Electrical, wheel_speed_mps: f32) -> Protection {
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
            && (-40. ..self.max_fet_c).contains(&e.fet_c))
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

/// Pack current allowances in positive magnitudes, after external derating.
/// The motor model assumes direct drive, no field weakening and no auxiliaries.
#[derive(Debug, Clone, Copy)]
pub struct Supply {
    /// Available discharge current in amps.
    pub discharge_a: f32,
    /// Available charge current in amps. Zero forbids modeled regeneration.
    pub charge_a: f32,
    /// Per-phase resistance in ohms.
    pub resistance_ohm: f32,
}

impl Supply {
    /// Intersect signed phase limits with the pack power budget. Use motor
    /// speed relative to the stator in rad/s, before deck gyro compensation.
    #[must_use]
    pub fn limit(self, phase: Bounds, volts: f32, rotor: f32) -> Option<Bounds> {
        self.limit_with_kt(phase, volts, rotor, crate::ride::KT)
    }

    /// Intersect phase limits with pack power using the configured motor constant.
    #[must_use]
    pub fn limit_with_kt(
        self,
        phase: Bounds,
        volts: f32,
        rotor: f32,
        kt_nm_per_a: f32,
    ) -> Option<Bounds> {
        if !(phase.usable()
            && volts > 0.
            && volts.is_finite()
            && self.discharge_a > 0.
            && self.charge_a >= 0.
            && self.resistance_ohm > 0.
            && self.resistance_ohm.is_finite()
            && rotor.is_finite()
            && kt_nm_per_a.is_finite()
            && kt_nm_per_a > 0.)
        {
            return None;
        }
        let discharge = volts * self.discharge_a;
        let charge = volts * self.charge_a;
        if !discharge.is_finite() || !charge.is_finite() {
            return None;
        }
        let limit = |amps: f32| {
            let emf = kt_nm_per_a * rotor * amps.signum();
            // No copper-loss credit for charging. This keeps the feasible
            // interval connected to zero across the regen power turning point.
            let mut hi = amps.abs();
            if emf < 0. {
                hi = hi.min(charge / -emf);
            }
            let watts = |i: f32| (emf + 1.5 * self.resistance_ohm * i) * i;
            if watts(hi) <= discharge {
                return hi;
            }
            // The discharge constraint cuts the nonnegative axis once, even
            // in the braking quadrant. Return the feasible side within 4 mA.
            let mut lo = 0.;
            for _ in 0..14 {
                let mid = (hi + lo) * 0.5;
                if watts(mid) <= discharge {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            lo
        };
        let bounded = Bounds {
            low: -limit(phase.low),
            high: limit(phase.high),
        };
        bounded.usable().then_some(bounded)
    }
}

impl Envelope {
    /// Compute the constrained phase interval and remaining terrain assistance.
    /// Input speed is relative wheel surface speed in m/s. A duty warning
    /// suppresses assistance while preserving available feedback current.
    #[must_use]
    pub fn rolling(self, e: Electrical, supply: Supply, wheel: f32) -> (Protection, f32) {
        self.rolling_with_params(e, supply, wheel, BoardParams::pint())
    }

    /// Compute rolling authority using a board's wheel and motor parameters.
    #[must_use]
    pub fn rolling_with_params(
        self,
        e: Electrical,
        supply: Supply,
        wheel: f32,
        params: BoardParams,
    ) -> (Protection, f32) {
        let warn_duty = if self.max_abs_duty > 0.80 {
            self.max_abs_duty.min(0.80)
        } else {
            (self.max_abs_duty - 0.05).max(0.05)
        };
        self.rolling_with_warn(e, supply, wheel, params, warn_duty)
    }

    /// Compute rolling authority with an explicit duty warning threshold.
    #[must_use]
    pub fn rolling_with_warn(
        self,
        e: Electrical,
        supply: Supply,
        wheel: f32,
        params: BoardParams,
        warn_abs_duty: f32,
    ) -> (Protection, f32) {
        let Some(params) = params.validate() else {
            return (Protection::Blocked, 0.);
        };
        if !(e.duty.abs() < self.max_abs_duty
            && self.max_abs_duty <= 1.
            && warn_abs_duty > 0.
            && warn_abs_duty <= self.max_abs_duty)
        {
            return (Protection::Blocked, 0.);
        }
        let Protection::Available(phase) = self.phase_limits(e, wheel) else {
            return (Protection::Blocked, 0.);
        };
        let Some(bounds) =
            supply.limit_with_kt(phase, e.volts, wheel / params.radius_m, params.kt_nm_per_a)
        else {
            return (Protection::Blocked, 0.);
        };
        // Fade over the final 10 duty points, 2 V or 5 °C before warning.
        let duty = (warn_abs_duty - e.duty.abs()) / 0.10;
        let voltage = ((e.volts - self.min_v).min(self.max_v - e.volts) - 1.) / 2.;
        let thermal = ((self.max_motor_c - e.motor_c).min(self.max_fet_c - e.fet_c) - 2.) / 5.;
        let margin = crate::clamp_f32(duty.min(voltage).min(thermal), 0., 1.);
        (Protection::Available(bounds), margin)
    }
}
