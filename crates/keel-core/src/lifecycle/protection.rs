//! Independent vetoes for a low-speed test fixture. The phase-current
//! caps must already account for firmware derating and battery authority.
use super::{Bounds, Protection};
use crate::ride::BoardParams;

/// Measured interlocks. Never infer traction from speed alone.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Electrical {
    /// DC bus, V.
    volts: f32,
    /// Winding temperature, Celsius.
    motor_c: f32,
    /// Power stage temperature, Celsius.
    fet_c: f32,
    /// Signed duty fraction.
    duty: f32,
    /// Independently confirmed rolling contact.
    traction: bool,
    /// Any active firmware fault.
    firmware_fault: bool,
}

/// Unvalidated electrical measurements at the fixture boundary.
#[derive(Clone, Copy, Debug)]
pub struct RawElectrical {
    /// DC bus voltage in volts.
    pub volts: f32,
    /// Winding temperature in Celsius.
    pub motor_c: f32,
    /// Power stage temperature in Celsius.
    pub fet_c: f32,
    /// Signed duty fraction.
    pub duty: f32,
    /// Independently confirmed rolling contact.
    pub traction: bool,
    /// Whether firmware reports an active fault.
    pub firmware_fault: bool,
}

/// Reason electrical telemetry could not be parsed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ElectricalError {
    /// One or more floating point telemetry values is non-finite.
    NonFinite,
}

impl TryFrom<RawElectrical> for Electrical {
    type Error = ElectricalError;
    fn try_from(raw: RawElectrical) -> Result<Self, Self::Error> {
        Self::parse(raw)
    }
}

impl Electrical {
    /// Parse telemetry after rejecting non-finite floating point measurements.
    ///
    /// # Errors
    ///
    /// Returns [`ElectricalError::NonFinite`] if any floating point field is non-finite.
    pub fn parse(raw: RawElectrical) -> Result<Self, ElectricalError> {
        if !(raw.volts.is_finite()
            && raw.motor_c.is_finite()
            && raw.fet_c.is_finite()
            && raw.duty.is_finite())
        {
            return Err(ElectricalError::NonFinite);
        }
        Ok(Self {
            volts: raw.volts,
            motor_c: raw.motor_c,
            fet_c: raw.fet_c,
            duty: raw.duty,
            traction: raw.traction,
            firmware_fault: raw.firmware_fault,
        })
    }
    /// DC bus voltage in volts.
    #[must_use]
    pub const fn volts(self) -> f32 {
        self.volts
    }
    /// Winding temperature in Celsius.
    #[must_use]
    pub const fn motor_c(self) -> f32 {
        self.motor_c
    }
    /// Power stage temperature in Celsius.
    #[must_use]
    pub const fn fet_c(self) -> f32 {
        self.fet_c
    }
    /// Signed duty fraction.
    #[must_use]
    pub const fn duty(self) -> f32 {
        self.duty
    }
    /// Whether rolling contact was independently confirmed.
    #[must_use]
    pub const fn traction(self) -> bool {
        self.traction
    }
    /// Whether firmware reports an active fault.
    #[must_use]
    pub const fn firmware_fault(self) -> bool {
        self.firmware_fault
    }
}

/// Explicit limits for the fixture. No production defaults.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Envelope {
    /// Available drive magnitude in A.
    drive_a: f32,
    /// Available braking magnitude in A.
    brake_a: f32,
    /// Lower bus cutoff in V.
    min_v: f32,
    /// Upper bus cutoff in V.
    max_v: f32,
    /// Motor cutoff, Celsius.
    max_motor_c: f32,
    /// Power stage cutoff, Celsius.
    max_fet_c: f32,
    /// Absolute duty cutoff.
    max_abs_duty: f32,
}

/// Unvalidated fixture limits.
#[derive(Clone, Copy, Debug)]
pub struct RawEnvelope {
    /// Available drive current magnitude in amps.
    pub drive_a: f32,
    /// Available braking current magnitude in amps.
    pub brake_a: f32,
    /// Lower bus voltage cutoff.
    pub min_v: f32,
    /// Upper bus voltage cutoff.
    pub max_v: f32,
    /// Motor temperature cutoff in Celsius.
    pub max_motor_c: f32,
    /// Power stage temperature cutoff in Celsius.
    pub max_fet_c: f32,
    /// Absolute duty cutoff.
    pub max_abs_duty: f32,
}

/// Reason fixture limits could not be parsed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EnvelopeError {
    /// Drive current is non-finite or outside `0..=60` A.
    DriveOutOfRange,
    /// Brake current is non-finite or outside `0..=60` A.
    BrakeOutOfRange,
    /// Voltage cutoffs are non-finite or not strictly ordered above zero.
    VoltageBoundsOutOfRange,
    /// Motor temperature limit is non-finite or at/below -40 C.
    MotorTempLimitOutOfRange,
    /// FET temperature limit is non-finite or at/below -40 C.
    FetTempLimitOutOfRange,
    /// Duty limit is non-finite or outside `0..=1`.
    DutyLimitOutOfRange,
}

impl TryFrom<RawEnvelope> for Envelope {
    type Error = EnvelopeError;
    fn try_from(raw: RawEnvelope) -> Result<Self, Self::Error> {
        Self::parse(raw)
    }
}

impl Envelope {
    /// Parse fixture limits, rejecting configurations that cannot produce usable authority.
    ///
    /// # Errors
    ///
    /// Returns the first [`EnvelopeError`] violated by `raw`.
    pub fn parse(raw: RawEnvelope) -> Result<Self, EnvelopeError> {
        if !(raw.drive_a.is_finite() && raw.drive_a > 0.0 && raw.drive_a <= 60.0) {
            return Err(EnvelopeError::DriveOutOfRange);
        }
        if !(raw.brake_a.is_finite() && raw.brake_a > 0.0 && raw.brake_a <= 60.0) {
            return Err(EnvelopeError::BrakeOutOfRange);
        }
        if !(raw.min_v.is_finite()
            && raw.max_v.is_finite()
            && raw.min_v > 0.0
            && raw.min_v < raw.max_v)
        {
            return Err(EnvelopeError::VoltageBoundsOutOfRange);
        }
        if !(raw.max_motor_c.is_finite() && raw.max_motor_c > -40.0) {
            return Err(EnvelopeError::MotorTempLimitOutOfRange);
        }
        if !(raw.max_fet_c.is_finite() && raw.max_fet_c > -40.0) {
            return Err(EnvelopeError::FetTempLimitOutOfRange);
        }
        if !(raw.max_abs_duty.is_finite() && raw.max_abs_duty > 0.0 && raw.max_abs_duty <= 1.0) {
            return Err(EnvelopeError::DutyLimitOutOfRange);
        }
        Ok(Self {
            drive_a: raw.drive_a,
            brake_a: raw.brake_a,
            min_v: raw.min_v,
            max_v: raw.max_v,
            max_motor_c: raw.max_motor_c,
            max_fet_c: raw.max_fet_c,
            max_abs_duty: raw.max_abs_duty,
        })
    }
    /// Available drive current magnitude in amps.
    #[must_use]
    pub const fn drive_a(self) -> f32 {
        self.drive_a
    }
    /// Available braking current magnitude in amps.
    #[must_use]
    pub const fn brake_a(self) -> f32 {
        self.brake_a
    }
    /// Lower bus voltage cutoff.
    #[must_use]
    pub const fn min_v(self) -> f32 {
        self.min_v
    }
    /// Upper bus voltage cutoff.
    #[must_use]
    pub const fn max_v(self) -> f32 {
        self.max_v
    }
    /// Motor temperature cutoff in Celsius.
    #[must_use]
    pub const fn max_motor_c(self) -> f32 {
        self.max_motor_c
    }
    /// Power stage temperature cutoff in Celsius.
    #[must_use]
    pub const fn max_fet_c(self) -> f32 {
        self.max_fet_c
    }
    /// Absolute duty cutoff.
    #[must_use]
    pub const fn max_abs_duty(self) -> f32 {
        self.max_abs_duty
    }

    /// Whether electrical measurements are safe while the board is unloaded.
    #[must_use]
    pub fn unloaded_safe(self, electrical: Electrical) -> bool {
        electrical.motor_c() <= self.max_motor_c()
            && electrical.fet_c() <= self.max_fet_c()
            && electrical.duty().abs() <= self.max_abs_duty()
            && !electrical.firmware_fault()
    }

    /// Inhibit outside the fixture envelope. Near zero wheel speed both
    /// directions receive only the smaller of drive and braking authority.
    #[must_use]
    pub fn check(self, e: Electrical, wheel_speed_mps: f32) -> Protection {
        if e.duty.abs() >= self.max_abs_duty {
            return Protection::Blocked;
        }
        self.phase_limits(e, wheel_speed_mps)
    }

    fn phase_limits(self, e: Electrical, wheel_speed_mps: f32) -> Protection {
        if !(e.traction
            && !e.firmware_fault
            && wheel_speed_mps.is_finite()
            && e.volts > self.min_v
            && e.volts < self.max_v
            && (-40. ..self.max_motor_c).contains(&e.motor_c)
            && (-40. ..self.max_fet_c).contains(&e.fet_c))
        {
            return Protection::Blocked;
        }
        let caps = if wheel_speed_mps.abs() <= 0.05 {
            // Envelope parsing proves both magnitudes are positive and <= 60 A.
            Bounds::from_validated(
                -self.drive_a.min(self.brake_a),
                self.drive_a.min(self.brake_a),
            )
        } else if wheel_speed_mps > 0. {
            Bounds::from_validated(-self.brake_a, self.drive_a)
        } else {
            Bounds::from_validated(-self.drive_a, self.brake_a)
        };
        Protection::Available(caps)
    }
}

/// Pack current allowances in positive magnitudes, after external derating.
/// The motor model assumes direct drive, no field weakening and no auxiliaries.
#[derive(Debug, Clone, Copy)]
pub struct Supply {
    /// Available discharge current in amps.
    discharge_a: f32,
    /// Available charge current in amps. Zero forbids modeled regeneration.
    charge_a: f32,
    /// Per-phase resistance in ohms.
    resistance_ohm: f32,
}

/// Unvalidated pack-current limits and resistance.
#[derive(Debug, Clone, Copy)]
pub struct RawSupply {
    /// Available discharge current in amps.
    pub discharge_a: f32,
    /// Available charge current in amps; zero disables regeneration.
    pub charge_a: f32,
    /// Per-phase resistance in ohms.
    pub resistance_ohm: f32,
}

/// Reason pack limits could not be parsed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SupplyError {
    /// Discharge current is non-finite or not positive.
    DischargeOutOfRange,
    /// Charge current is non-finite or negative.
    ChargeOutOfRange,
    /// Resistance is non-finite or not positive.
    ResistanceOutOfRange,
}

impl TryFrom<RawSupply> for Supply {
    type Error = SupplyError;
    fn try_from(raw: RawSupply) -> Result<Self, Self::Error> {
        Self::parse(raw)
    }
}

impl Supply {
    /// Parse pack limits after validating current and resistance values.
    ///
    /// # Errors
    ///
    /// Returns the first [`SupplyError`] violated by `raw`.
    pub fn parse(raw: RawSupply) -> Result<Self, SupplyError> {
        if !(raw.discharge_a.is_finite() && raw.discharge_a > 0.0) {
            return Err(SupplyError::DischargeOutOfRange);
        }
        if !(raw.charge_a.is_finite() && raw.charge_a >= 0.0) {
            return Err(SupplyError::ChargeOutOfRange);
        }
        if !(raw.resistance_ohm.is_finite() && raw.resistance_ohm > 0.0) {
            return Err(SupplyError::ResistanceOutOfRange);
        }
        Ok(Self {
            discharge_a: raw.discharge_a,
            charge_a: raw.charge_a,
            resistance_ohm: raw.resistance_ohm,
        })
    }
    /// Available discharge current in amps.
    #[must_use]
    pub const fn discharge_a(self) -> f32 {
        self.discharge_a
    }
    /// Available charge current in amps.
    #[must_use]
    pub const fn charge_a(self) -> f32 {
        self.charge_a
    }
    /// Per-phase resistance in ohms.
    #[must_use]
    pub const fn resistance_ohm(self) -> f32 {
        self.resistance_ohm
    }

    /// Intersect signed phase limits with the pack power budget. Use motor
    /// speed relative to the stator in rad/s, before deck gyro compensation.
    #[must_use]
    pub fn limit(self, phase: Bounds, volts: f32, rotor: f32) -> Option<Bounds> {
        self.limit_with_params(phase, volts, rotor, BoardParams::pint())
    }

    /// Intersect phase limits with pack power using the configured board motor constant.
    #[must_use]
    pub fn limit_with_params(
        self,
        phase: Bounds,
        volts: f32,
        rotor: f32,
        params: BoardParams,
    ) -> Option<Bounds> {
        let kt_nm_per_a = params.kt_nm_per_a();
        if !(volts > 0. && volts.is_finite() && rotor.is_finite()) {
            return None;
        }
        let discharge = volts * self.discharge_a;
        let charge = volts * self.charge_a;
        let torque_per_amp = kt_nm_per_a * rotor;
        if !(discharge.is_finite() && charge.is_finite() && torque_per_amp.is_finite()) {
            return None;
        }
        let limit = |amps: f32| {
            let emf = torque_per_amp * amps.signum();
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
        Some(Bounds::from_validated(
            -limit(phase.low()),
            limit(phase.high()),
        ))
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
            0.80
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
        match self.rolling_authority(e, supply, wheel, params, warn_abs_duty) {
            Some((bounds, margin)) => (Protection::Available(bounds), margin),
            None => (Protection::Blocked, 0.),
        }
    }

    fn rolling_authority(
        self,
        e: Electrical,
        supply: Supply,
        wheel: f32,
        params: BoardParams,
        warn_abs_duty: f32,
    ) -> Option<(Bounds, f32)> {
        if !(e.duty.abs() < self.max_abs_duty
            && warn_abs_duty > 0.
            && warn_abs_duty <= self.max_abs_duty)
        {
            return None;
        }
        let Protection::Available(phase) = self.phase_limits(e, wheel) else {
            return None;
        };
        let bounds = supply.limit_with_params(phase, e.volts, wheel / params.radius_m(), params)?;
        // Fade over the final 10 duty points, 2 V or 5 °C before warning.
        let duty = (warn_abs_duty - e.duty.abs()) / 0.10;
        let voltage = ((e.volts - self.min_v).min(self.max_v - e.volts) - 1.) / 2.;
        let thermal = ((self.max_motor_c - e.motor_c).min(self.max_fet_c - e.fet_c) - 2.) / 5.;
        let margin = crate::clamp_f32(duty.min(voltage).min(thermal), 0., 1.);
        Some((bounds, margin))
    }
}
