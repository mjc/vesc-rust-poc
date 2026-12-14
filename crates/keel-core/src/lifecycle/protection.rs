//! Independent vetoes for a low-speed test fixture. The phase-current
//! caps must already account for firmware derating and battery authority.

use vescpkg_rs_units::{Current, Power, Resistance, Speed, Temperature, Voltage};

use super::{Bounds, Protection};
use crate::ride::BoardParams;

const MAX_PHASE_CURRENT: Current = Current::from_amps(60.0);
const MIN_OPERATING_TEMP: Temperature = Temperature::from_degrees_celsius(-40.0);
const ZERO_SPEED_BAND: Speed = Speed::from_meters_per_second(0.05);
const DEFAULT_WARN_DUTY: f32 = 0.80;
const WARN_DUTY_HEADROOM: f32 = 0.05;
const MIN_WARN_DUTY: f32 = 0.05;
const DUTY_FADE_SPAN: f32 = 0.10;
const VOLTAGE_FADE_MARGIN: Voltage = Voltage::from_volts(1.0);
const VOLTAGE_FADE_SPAN: Voltage = Voltage::from_volts(2.0);
const THERMAL_FADE_MARGIN: Temperature = Temperature::from_degrees_celsius(2.0);
const THERMAL_FADE_SPAN: Temperature = Temperature::from_degrees_celsius(5.0);
const COPPER_LOSS_FACTOR: f32 = 1.5;
const BISECT_STEPS: usize = 14;

/// Measured interlocks. Never infer traction from speed alone.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Electrical {
    /// DC bus voltage.
    volts: Voltage,
    /// Winding temperature.
    motor_temp: Temperature,
    /// Power stage temperature.
    fet_temp: Temperature,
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

fn parse_finite_voltage(volts: f32) -> Result<Voltage, ElectricalError> {
    if volts.is_finite() {
        Ok(Voltage::from_volts(volts))
    } else {
        Err(ElectricalError::NonFinite)
    }
}

fn parse_finite_temp(temp_c: f32) -> Result<Temperature, ElectricalError> {
    if temp_c.is_finite() {
        Ok(Temperature::from_degrees_celsius(temp_c))
    } else {
        Err(ElectricalError::NonFinite)
    }
}

fn parse_finite_duty(duty: f32) -> Result<f32, ElectricalError> {
    if duty.is_finite() {
        Ok(duty)
    } else {
        Err(ElectricalError::NonFinite)
    }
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
        Ok(Self {
            volts: parse_finite_voltage(raw.volts)?,
            motor_temp: parse_finite_temp(raw.motor_c)?,
            fet_temp: parse_finite_temp(raw.fet_c)?,
            duty: parse_finite_duty(raw.duty)?,
            traction: raw.traction,
            firmware_fault: raw.firmware_fault,
        })
    }

    /// DC bus voltage in volts.
    #[must_use]
    pub const fn volts(self) -> f32 {
        self.volts.as_volts()
    }

    /// DC bus voltage as a typed [`Voltage`].
    #[must_use]
    pub const fn voltage(self) -> Voltage {
        self.volts
    }

    /// Winding temperature in Celsius.
    #[must_use]
    pub const fn motor_c(self) -> f32 {
        self.motor_temp.as_degrees_celsius()
    }

    /// Winding temperature as a typed [`Temperature`].
    #[must_use]
    pub const fn motor_temp(self) -> Temperature {
        self.motor_temp
    }

    /// Power stage temperature in Celsius.
    #[must_use]
    pub const fn fet_c(self) -> f32 {
        self.fet_temp.as_degrees_celsius()
    }

    /// Power stage temperature as a typed [`Temperature`].
    #[must_use]
    pub const fn fet_temp(self) -> Temperature {
        self.fet_temp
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
    /// Available drive magnitude.
    drive: Current,
    /// Available braking magnitude.
    brake: Current,
    /// Lower bus cutoff.
    min_voltage: Voltage,
    /// Upper bus cutoff.
    max_voltage: Voltage,
    /// Motor temperature cutoff.
    max_motor_temp: Temperature,
    /// Power stage temperature cutoff.
    max_fet_temp: Temperature,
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

fn parse_phase_current(amps: f32, err: EnvelopeError) -> Result<Current, EnvelopeError> {
    let current = Current::from_amps(amps);
    if current.is_finite() && current > Current::ZERO && current <= MAX_PHASE_CURRENT {
        Ok(current)
    } else {
        Err(err)
    }
}

fn parse_voltage_bounds(min_v: f32, max_v: f32) -> Result<(Voltage, Voltage), EnvelopeError> {
    let min_voltage = Voltage::from_volts(min_v);
    let max_voltage = Voltage::from_volts(max_v);
    if min_voltage.is_finite()
        && max_voltage.is_finite()
        && min_voltage > Voltage::ZERO
        && min_voltage < max_voltage
    {
        Ok((min_voltage, max_voltage))
    } else {
        Err(EnvelopeError::VoltageBoundsOutOfRange)
    }
}

fn parse_temp_limit(temp_c: f32, err: EnvelopeError) -> Result<Temperature, EnvelopeError> {
    let temp = Temperature::from_degrees_celsius(temp_c);
    if temp.is_finite() && temp > MIN_OPERATING_TEMP {
        Ok(temp)
    } else {
        Err(err)
    }
}

fn parse_duty_limit(duty: f32) -> Result<f32, EnvelopeError> {
    if duty.is_finite() && duty > 0.0 && duty <= 1.0 {
        Ok(duty)
    } else {
        Err(EnvelopeError::DutyLimitOutOfRange)
    }
}

fn check_electrical_interlocks(e: Electrical) -> Option<()> {
    if e.traction && !e.firmware_fault {
        Some(())
    } else {
        None
    }
}

fn parse_finite_speed(speed_mps: f32) -> Option<Speed> {
    let speed = Speed::from_meters_per_second(speed_mps);
    if speed.is_finite() { Some(speed) } else { None }
}

fn check_voltage_window(volts: Voltage, min_v: Voltage, max_v: Voltage) -> Option<Voltage> {
    if volts > min_v && volts < max_v {
        Some(volts)
    } else {
        None
    }
}

fn check_temp_window(temp: Temperature, max_temp: Temperature) -> Option<Temperature> {
    if (MIN_OPERATING_TEMP..max_temp).contains(&temp) {
        Some(temp)
    } else {
        None
    }
}

fn check_duty_within_limit(duty: f32, max_abs_duty: f32) -> Option<f32> {
    let abs_duty = duty.abs();
    if abs_duty < max_abs_duty {
        Some(abs_duty)
    } else {
        None
    }
}

fn parse_warn_abs_duty(warn_abs_duty: f32, max_abs_duty: f32) -> Option<f32> {
    if warn_abs_duty.is_finite() && warn_abs_duty > 0.0 && warn_abs_duty <= max_abs_duty {
        Some(warn_abs_duty)
    } else {
        None
    }
}

fn duty_margin(abs_duty: f32, warn_abs_duty: f32) -> f32 {
    (warn_abs_duty - abs_duty) / DUTY_FADE_SPAN
}

fn voltage_margin(volts: Voltage, min_voltage: Voltage, max_voltage: Voltage) -> f32 {
    let headroom = (volts - min_voltage).min(max_voltage - volts);
    (headroom - VOLTAGE_FADE_MARGIN) / VOLTAGE_FADE_SPAN
}

fn thermal_margin(
    motor_temp: Temperature,
    max_motor_temp: Temperature,
    fet_temp: Temperature,
    max_fet_temp: Temperature,
) -> f32 {
    let headroom = (max_motor_temp - motor_temp).min(max_fet_temp - fet_temp);
    (headroom - THERMAL_FADE_MARGIN) / THERMAL_FADE_SPAN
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
        let drive = parse_phase_current(raw.drive_a, EnvelopeError::DriveOutOfRange)?;
        let brake = parse_phase_current(raw.brake_a, EnvelopeError::BrakeOutOfRange)?;
        let (min_voltage, max_voltage) = parse_voltage_bounds(raw.min_v, raw.max_v)?;
        let max_motor_temp =
            parse_temp_limit(raw.max_motor_c, EnvelopeError::MotorTempLimitOutOfRange)?;
        let max_fet_temp = parse_temp_limit(raw.max_fet_c, EnvelopeError::FetTempLimitOutOfRange)?;
        let max_abs_duty = parse_duty_limit(raw.max_abs_duty)?;
        Ok(Self {
            drive,
            brake,
            min_voltage,
            max_voltage,
            max_motor_temp,
            max_fet_temp,
            max_abs_duty,
        })
    }

    /// Available drive current magnitude in amps.
    #[must_use]
    pub const fn drive_a(self) -> f32 {
        self.drive.as_amps()
    }

    /// Available drive current magnitude as a typed [`Current`].
    #[must_use]
    pub const fn drive_current(self) -> Current {
        self.drive
    }

    /// Available braking current magnitude in amps.
    #[must_use]
    pub const fn brake_a(self) -> f32 {
        self.brake.as_amps()
    }

    /// Available braking current magnitude as a typed [`Current`].
    #[must_use]
    pub const fn brake_current(self) -> Current {
        self.brake
    }

    /// Lower bus voltage cutoff.
    #[must_use]
    pub const fn min_v(self) -> f32 {
        self.min_voltage.as_volts()
    }

    /// Upper bus voltage cutoff.
    #[must_use]
    pub const fn max_v(self) -> f32 {
        self.max_voltage.as_volts()
    }

    /// Motor temperature cutoff in Celsius.
    #[must_use]
    pub const fn max_motor_c(self) -> f32 {
        self.max_motor_temp.as_degrees_celsius()
    }

    /// Power stage temperature cutoff in Celsius.
    #[must_use]
    pub const fn max_fet_c(self) -> f32 {
        self.max_fet_temp.as_degrees_celsius()
    }

    /// Absolute duty cutoff.
    #[must_use]
    pub const fn max_abs_duty(self) -> f32 {
        self.max_abs_duty
    }

    /// Whether electrical measurements are safe while the board is unloaded.
    #[must_use]
    pub fn unloaded_safe(self, electrical: Electrical) -> bool {
        check_voltage_window(electrical.volts, self.min_voltage, self.max_voltage).is_some()
            && electrical.motor_temp <= self.max_motor_temp
            && electrical.fet_temp <= self.max_fet_temp
            && electrical.duty.abs() <= self.max_abs_duty
            && !electrical.firmware_fault
    }

    /// Inhibit outside the fixture envelope. Near zero wheel speed both
    /// directions receive only the smaller of drive and braking authority.
    #[must_use]
    pub fn check(self, e: Electrical, wheel_speed_mps: f32) -> Protection {
        match self.try_check(e, wheel_speed_mps) {
            Some(bounds) => Protection::Available(bounds),
            None => Protection::Blocked,
        }
    }

    fn try_check(self, e: Electrical, wheel_speed_mps: f32) -> Option<Bounds> {
        check_duty_within_limit(e.duty, self.max_abs_duty)?;
        self.phase_limits(e, wheel_speed_mps)
    }

    fn phase_limits(self, e: Electrical, wheel_speed_mps: f32) -> Option<Bounds> {
        check_electrical_interlocks(e)?;
        let wheel_speed = parse_finite_speed(wheel_speed_mps)?;
        check_voltage_window(e.volts, self.min_voltage, self.max_voltage)?;
        check_temp_window(e.motor_temp, self.max_motor_temp)?;
        check_temp_window(e.fet_temp, self.max_fet_temp)?;
        Some(self.directional_phase_bounds(wheel_speed))
    }

    fn directional_phase_bounds(self, wheel_speed: Speed) -> Bounds {
        if wheel_speed.abs() <= ZERO_SPEED_BAND {
            // Envelope parsing proves both magnitudes are positive and <= 60 A.
            let symmetric = self.drive.min(self.brake);
            Bounds::from_validated(-symmetric.as_amps(), symmetric.as_amps())
        } else if wheel_speed > Speed::ZERO {
            Bounds::from_validated(-self.brake.as_amps(), self.drive.as_amps())
        } else {
            Bounds::from_validated(-self.drive.as_amps(), self.brake.as_amps())
        }
    }
}

/// Pack current allowances in positive magnitudes, after external derating.
/// The motor model assumes direct drive, no field weakening and no auxiliaries.
#[derive(Debug, Clone, Copy)]
pub struct Supply {
    /// Available discharge current.
    discharge: Current,
    /// Available charge current. Zero forbids modeled regeneration.
    charge: Current,
    /// Per-phase resistance.
    resistance: Resistance,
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

fn parse_positive_current(amps: f32) -> Result<Current, SupplyError> {
    let current = Current::from_amps(amps);
    if current.is_finite() && current > Current::ZERO {
        Ok(current)
    } else {
        Err(SupplyError::DischargeOutOfRange)
    }
}

fn parse_nonnegative_current(amps: f32) -> Result<Current, SupplyError> {
    let current = Current::from_amps(amps);
    if current.is_finite() && current >= Current::ZERO {
        Ok(current)
    } else {
        Err(SupplyError::ChargeOutOfRange)
    }
}

fn parse_positive_resistance(ohms: f32) -> Result<Resistance, SupplyError> {
    let resistance = Resistance::from_ohms(ohms);
    if resistance.is_finite() && resistance > Resistance::ZERO {
        Ok(resistance)
    } else {
        Err(SupplyError::ResistanceOutOfRange)
    }
}

fn parse_positive_voltage(volts: f32) -> Option<Voltage> {
    let voltage = Voltage::from_volts(volts);
    if voltage.is_finite() && voltage > Voltage::ZERO {
        Some(voltage)
    } else {
        None
    }
}

fn parse_finite_f32(value: f32) -> Option<f32> {
    if value.is_finite() { Some(value) } else { None }
}

fn parse_finite_power(power: Power) -> Option<f32> {
    if power.is_finite() {
        Some(power.as_watts())
    } else {
        None
    }
}

#[derive(Clone, Copy)]
struct SupplyOperatingPoint {
    discharge_w: f32,
    charge_w: f32,
    torque_per_amp: f32,
}

impl SupplyOperatingPoint {
    fn parse(supply: Supply, volts: f32, rotor: f32, params: BoardParams) -> Option<Self> {
        let voltage = parse_positive_voltage(volts)?;
        let rotor_rad_s = parse_finite_f32(rotor)?;
        let discharge_w = parse_finite_power(voltage * supply.discharge)?;
        let charge_w = parse_finite_power(voltage * supply.charge)?;
        let torque_per_amp = parse_finite_f32(params.kt_nm_per_a() * rotor_rad_s)?;
        Some(Self {
            discharge_w,
            charge_w,
            torque_per_amp,
        })
    }
}

fn bisect_phase_limit(
    amps: f32,
    discharge_w: f32,
    charge_w: f32,
    torque_per_amp: f32,
    resistance_ohm: f32,
) -> f32 {
    let emf = torque_per_amp * amps.signum();
    // No copper-loss credit for charging. This keeps the feasible
    // interval connected to zero across the regen power turning point.
    let mut hi = amps.abs();
    if emf < 0.0 {
        hi = hi.min(charge_w / -emf);
    }
    let watts = |i: f32| (emf + COPPER_LOSS_FACTOR * resistance_ohm * i) * i;
    if watts(hi) <= discharge_w {
        return hi;
    }
    // The discharge constraint cuts the nonnegative axis once, even
    // in the braking quadrant. Return the feasible side within 4 mA.
    let mut lo = 0.0;
    for _ in 0..BISECT_STEPS {
        let mid = (hi + lo) * 0.5;
        if watts(mid) <= discharge_w {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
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
        Ok(Self {
            discharge: parse_positive_current(raw.discharge_a)?,
            charge: parse_nonnegative_current(raw.charge_a)?,
            resistance: parse_positive_resistance(raw.resistance_ohm)?,
        })
    }

    /// Available discharge current in amps.
    #[must_use]
    pub const fn discharge_a(self) -> f32 {
        self.discharge.as_amps()
    }

    /// Available discharge current as a typed [`Current`].
    #[must_use]
    pub const fn discharge_current(self) -> Current {
        self.discharge
    }

    /// Available charge current in amps.
    #[must_use]
    pub const fn charge_a(self) -> f32 {
        self.charge.as_amps()
    }

    /// Available charge current as a typed [`Current`].
    #[must_use]
    pub const fn charge_current(self) -> Current {
        self.charge
    }

    /// Per-phase resistance in ohms.
    #[must_use]
    pub const fn resistance_ohm(self) -> f32 {
        self.resistance.as_ohms()
    }

    /// Per-phase resistance as a typed [`Resistance`].
    #[must_use]
    pub const fn phase_resistance(self) -> Resistance {
        self.resistance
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
        let op = SupplyOperatingPoint::parse(self, volts, rotor, params)?;
        let resistance_ohm = self.resistance.as_ohms();
        Some(Bounds::from_validated(
            -bisect_phase_limit(
                phase.low(),
                op.discharge_w,
                op.charge_w,
                op.torque_per_amp,
                resistance_ohm,
            ),
            bisect_phase_limit(
                phase.high(),
                op.discharge_w,
                op.charge_w,
                op.torque_per_amp,
                resistance_ohm,
            ),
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
        let warn_duty = if self.max_abs_duty > DEFAULT_WARN_DUTY {
            DEFAULT_WARN_DUTY
        } else {
            (self.max_abs_duty - WARN_DUTY_HEADROOM).max(MIN_WARN_DUTY)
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
            None => (Protection::Blocked, 0.0),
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
        let abs_duty = check_duty_within_limit(e.duty, self.max_abs_duty)?;
        let warn_duty = parse_warn_abs_duty(warn_abs_duty, self.max_abs_duty)?;
        let phase = self.phase_limits(e, wheel)?;
        let bounds =
            supply.limit_with_params(phase, e.volts(), wheel / params.radius_m(), params)?;
        // Fade over the final 10 duty points, 2 V or 5 °C before warning.
        let margin = crate::clamp_f32(
            duty_margin(abs_duty, warn_duty)
                .min(voltage_margin(e.volts, self.min_voltage, self.max_voltage))
                .min(thermal_margin(
                    e.motor_temp,
                    self.max_motor_temp,
                    e.fet_temp,
                    self.max_fet_temp,
                )),
            0.0,
            1.0,
        );
        Some((bounds, margin))
    }
}
