//! Independent vetoes for a low-speed test fixture. The phase-current
//! caps must already account for firmware derating and battery authority.

use vescpkg_rs_units::{Current, Power, Ratio, Resistance, Speed, Temperature, Voltage};

use super::{Bounds, BrakeMargin, Protection};
use crate::ride::BoardParams;

const MAX_PHASE_CURRENT: Current = Current::from_amps(60.0);
const MIN_OPERATING_TEMP: Temperature = Temperature::from_degrees_celsius(-40.0);
const ZERO_SPEED_BAND: Speed = Speed::from_meters_per_second(0.05);
const DEFAULT_WARN_DUTY: f32 = 0.80;
const WARN_DUTY_HEADROOM: f32 = 0.05;
const DUTY_FADE_SPAN: f32 = 0.10;
const VOLTAGE_FADE_MARGIN: Voltage = Voltage::from_volts(1.0);
const VOLTAGE_FADE_SPAN: Voltage = Voltage::from_volts(2.0);
const THERMAL_FADE_MARGIN: Temperature = Temperature::from_degrees_celsius(2.0);
const THERMAL_FADE_SPAN: Temperature = Temperature::from_degrees_celsius(5.0);
const COPPER_LOSS_FACTOR: f32 = 1.5;
const BISECT_STEPS: usize = 14;
const ROLLING_LIMIT_NAMES: &[u8] = b"invalid|firmware|output_disabled|calibration|imu_initializing|traction|under_voltage|over_voltage|motor_temp|fet_temp|supply|bounds|requested_current|handtest_current|brake_authority|bms|unloaded|duty|";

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
    /// DC bus voltage.
    pub volts: Voltage,
    /// Winding temperature.
    pub motor_temp: Temperature,
    /// Power stage temperature.
    pub fet_temp: Temperature,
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
impl core::fmt::Display for ElectricalError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{self:?}")
    }
}
impl core::error::Error for ElectricalError {}

fn parse_finite_voltage(volts: Voltage) -> Result<Voltage, ElectricalError> {
    if volts.is_finite() {
        Ok(volts)
    } else {
        Err(ElectricalError::NonFinite)
    }
}

fn parse_finite_temp(temp: Temperature) -> Result<Temperature, ElectricalError> {
    if temp.is_finite() {
        Ok(temp)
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
            motor_temp: parse_finite_temp(raw.motor_temp)?,
            fet_temp: parse_finite_temp(raw.fet_temp)?,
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
    max_phase_current: Current,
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
    /// Available drive current magnitude.
    pub drive: Current,
    /// Available braking current magnitude.
    pub brake: Current,
    /// Lower bus voltage cutoff.
    pub min_voltage: Voltage,
    /// Upper bus voltage cutoff.
    pub max_voltage: Voltage,
    /// Motor temperature cutoff.
    pub max_motor_temp: Temperature,
    /// Power stage temperature cutoff.
    pub max_fet_temp: Temperature,
    /// Absolute duty cutoff.
    pub max_abs_duty: f32,
}

/// Reason fixture limits could not be parsed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EnvelopeError {
    /// The phase ceiling is outside the finite range 1–250 A.
    MaxPhaseCurrentOutOfRange,
    /// Drive current is nonpositive, nonfinite or exceeds the phase ceiling.
    DriveOutOfRange,
    /// Brake current is nonpositive, nonfinite or exceeds the phase ceiling.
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
impl core::fmt::Display for EnvelopeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{self:?}")
    }
}
impl core::error::Error for EnvelopeError {}

fn validate_ceiling(current: Current) -> Result<Current, EnvelopeError> {
    if (1.0..=250.0).contains(&current.as_amps()) {
        Ok(current)
    } else {
        Err(EnvelopeError::MaxPhaseCurrentOutOfRange)
    }
}

fn parse_phase_current(
    current: Current,
    ceiling: Current,
    err: EnvelopeError,
) -> Result<Current, EnvelopeError> {
    if current.is_finite() && current > Current::ZERO && current <= ceiling {
        Ok(current)
    } else {
        Err(err)
    }
}

fn parse_voltage_bounds(
    min_voltage: Voltage,
    max_voltage: Voltage,
) -> Result<(Voltage, Voltage), EnvelopeError> {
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

fn parse_temp_limit(temp: Temperature, err: EnvelopeError) -> Result<Temperature, EnvelopeError> {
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

/// Reason a rolling frame cannot authorize motor output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RollingLimit {
    /// Invalid measurement or configuration.
    Invalid,
    /// Firmware fault, disabled output or calibration incomplete.
    Firmware,
    /// Firmware output is explicitly disabled.
    OutputDisabled,
    /// Firmware calibration is incomplete.
    Calibration,
    /// IMU is not initialized.
    ImuInitializing,
    /// Acceleration outside the supported traction window.
    Traction,
    /// Bus voltage outside the operating window.
    UnderVoltage,
    /// Bus voltage is above the operating window.
    OverVoltage,
    /// Motor temperature outside the operating window.
    MotorTemperature,
    /// Power stage temperature outside the operating window.
    FetTemperature,
    /// Supply model could not establish current bounds.
    Supply,
    /// The measured authority cannot satisfy the requested envelope.
    Bounds,
    /// The requested current is outside available authority.
    RequestedCurrent,
    /// Handtest current exceeds its fixed authority.
    HandtestCurrent,
    /// Braking authority is unavailable.
    BrakeAuthority,
    /// Battery management veto.
    Bms,
    /// Electrically safe, low normal acceleration while unloaded.
    Unloaded,
    /// Duty cutoff in strict non-Ride operation.
    Duty,
}

impl RollingLimit {
    /// Short stable label for terminal status reporting.
    #[must_use]
    pub fn name(self) -> &'static [u8] {
        let (start, end) = match self {
            Self::Invalid => (0, 7),
            Self::Firmware => (8, 16),
            Self::OutputDisabled => (17, 32),
            Self::Calibration => (33, 44),
            Self::ImuInitializing => (45, 61),
            Self::Traction => (62, 70),
            Self::UnderVoltage => (71, 84),
            Self::OverVoltage => (85, 97),
            Self::MotorTemperature => (98, 108),
            Self::FetTemperature => (109, 117),
            Self::Supply => (118, 124),
            Self::Bounds => (125, 131),
            Self::RequestedCurrent => (132, 149),
            Self::HandtestCurrent => (150, 166),
            Self::BrakeAuthority => (167, 182),
            Self::Bms => (183, 186),
            Self::Unloaded => (187, 195),
            Self::Duty => (196, 200),
        };
        ROLLING_LIMIT_NAMES.get(start..end).unwrap_or(&[])
    }
}

fn parse_finite_speed(wheel: Speed) -> Option<Speed> {
    if wheel.is_finite() { Some(wheel) } else { None }
}

struct PhaseChecked<'a> {
    phase: Bounds,
    envelope: &'a Envelope,
    electrical: &'a Electrical,
    wheel: Speed,
}

struct SupplyChecked {
    bounds: Bounds,
    duty: f32,
    warn_duty: f32,
    volts: Voltage,
    motor_temp: Temperature,
    fet_temp: Temperature,
    envelope: Envelope,
}

impl PhaseChecked<'_> {
    fn check_supply(
        self,
        supply: Supply,
        params: BoardParams,
        warn_duty: f32,
    ) -> Result<SupplyChecked, RollingLimit> {
        let bounds = supply
            .limit_with_params(
                self.phase,
                self.electrical.volts(),
                self.wheel.as_meters_per_second() / params.radius_m(),
                params,
            )
            .ok_or(RollingLimit::Supply)?;
        Ok(SupplyChecked {
            bounds,
            duty: self.electrical.duty,
            warn_duty,
            volts: self.electrical.volts,
            motor_temp: self.electrical.motor_temp,
            fet_temp: self.electrical.fet_temp,
            envelope: *self.envelope,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DutyPolicy {
    StrictCutoff,
    RideWarningOnly,
}

impl SupplyChecked {
    fn finish(self, policy: DutyPolicy) -> Result<(Bounds, Ratio, BrakeMargin), RollingLimit> {
        let voltage_margin = voltage_margin(
            self.volts,
            self.envelope.min_voltage,
            self.envelope.max_voltage,
        );
        let thermal_margin = thermal_margin(
            self.motor_temp,
            self.envelope.max_motor_temp,
            self.fet_temp,
            self.envelope.max_fet_temp,
        );
        let brake_margin = brake_margin(
            self.volts,
            self.motor_temp,
            self.fet_temp,
            self.envelope,
            voltage_margin,
            thermal_margin,
        );
        let abs_duty = match policy {
            DutyPolicy::StrictCutoff => {
                check_duty_within_limit(self.duty, self.envelope.max_abs_duty)
                    .ok_or(RollingLimit::Duty)?
            }
            DutyPolicy::RideWarningOnly => {
                if self.duty.abs() <= 1.0 {
                    self.duty.abs()
                } else {
                    return Err(RollingLimit::Invalid);
                }
            }
        };
        let margin = Ratio::clamped(
            duty_margin(abs_duty, self.warn_duty)
                .min(voltage_margin)
                .min(thermal_margin),
        );
        Ok((self.bounds, margin, brake_margin))
    }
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

fn brake_margin(
    volts: Voltage,
    motor_temp: Temperature,
    fet_temp: Temperature,
    envelope: Envelope,
    voltage: f32,
    thermal: f32,
) -> BrakeMargin {
    if voltage < 1.0 {
        let below = volts - envelope.min_voltage;
        let above = envelope.max_voltage - volts;
        return BrakeMargin::Inhibited(if below <= above {
            RollingLimit::UnderVoltage
        } else {
            RollingLimit::OverVoltage
        });
    }
    if thermal < 1.0 {
        let motor_headroom = envelope.max_motor_temp - motor_temp;
        let fet_headroom = envelope.max_fet_temp - fet_temp;
        return BrakeMargin::Inhibited(if motor_headroom <= fet_headroom {
            RollingLimit::MotorTemperature
        } else {
            RollingLimit::FetTemperature
        });
    }
    BrakeMargin::Full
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
        Self::parse_with_max_phase_current(raw, MAX_PHASE_CURRENT)
    }

    /// Parse explicit directional limits under a vehicle-specific phase ceiling.
    ///
    /// # Errors
    /// Rejects ceilings outside 1–250 A and invalid fixture limits.
    pub fn parse_with_max_phase_current(
        raw: RawEnvelope,
        max_phase_current: Current,
    ) -> Result<Self, EnvelopeError> {
        let ceiling = validate_ceiling(max_phase_current)?;
        let drive = parse_phase_current(raw.drive, ceiling, EnvelopeError::DriveOutOfRange)?;
        let brake = parse_phase_current(raw.brake, ceiling, EnvelopeError::BrakeOutOfRange)?;
        let (min_voltage, max_voltage) = parse_voltage_bounds(raw.min_voltage, raw.max_voltage)?;
        let max_motor_temp =
            parse_temp_limit(raw.max_motor_temp, EnvelopeError::MotorTempLimitOutOfRange)?;
        let max_fet_temp =
            parse_temp_limit(raw.max_fet_temp, EnvelopeError::FetTempLimitOutOfRange)?;
        let max_abs_duty = parse_duty_limit(raw.max_abs_duty)?;
        Ok(Self {
            max_phase_current,
            drive,
            brake,
            min_voltage,
            max_voltage,
            max_motor_temp,
            max_fet_temp,
            max_abs_duty,
        })
    }

    /// Apply a ceiling to both directions. Raising it preserves existing limits.
    ///
    /// # Errors
    /// Rejects nonfinite ceilings and values outside 1–250 A.
    pub fn with_max_phase_current(
        mut self,
        max_phase_current: Current,
    ) -> Result<Self, EnvelopeError> {
        self.max_phase_current = validate_ceiling(max_phase_current)?;
        self.drive = self.drive.min(max_phase_current);
        self.brake = self.brake.min(max_phase_current);
        Ok(self)
    }

    /// Configured phase ceiling, 60 A for [`Self::parse`].
    #[must_use]
    pub const fn max_phase_current(self) -> Current {
        self.max_phase_current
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
            && (MIN_OPERATING_TEMP..self.max_motor_temp).contains(&electrical.motor_temp)
            && (MIN_OPERATING_TEMP..self.max_fet_temp).contains(&electrical.fet_temp)
            && electrical.duty.abs() < self.max_abs_duty
            && !electrical.firmware_fault
    }

    /// Inhibit outside the fixture envelope. Near zero wheel speed both
    /// directions receive only the smaller of drive and braking authority.
    #[must_use]
    pub fn check(self, e: Electrical, wheel_speed: Speed) -> Protection {
        match self.try_check(e, wheel_speed) {
            Ok(bounds) => Protection::Available(bounds),
            Err(reason) => Protection::Blocked(reason),
        }
    }

    fn try_check(self, e: Electrical, wheel_speed: Speed) -> Result<Bounds, RollingLimit> {
        let bounds = self.phase_limits(e, wheel_speed)?;
        check_duty_within_limit(e.duty, self.max_abs_duty).ok_or(RollingLimit::Invalid)?;
        Ok(bounds)
    }

    fn phase_limits(self, e: Electrical, wheel_speed: Speed) -> Result<Bounds, RollingLimit> {
        if e.firmware_fault {
            return Err(RollingLimit::Firmware);
        }
        if !e.traction {
            return Err(RollingLimit::Traction);
        }
        let wheel_speed = parse_finite_speed(wheel_speed).ok_or(RollingLimit::Invalid)?;
        if e.volts <= self.min_voltage {
            return Err(RollingLimit::UnderVoltage);
        }
        if e.volts >= self.max_voltage {
            return Err(RollingLimit::OverVoltage);
        }
        check_temp_window(e.motor_temp, self.max_motor_temp)
            .ok_or(RollingLimit::MotorTemperature)?;
        check_temp_window(e.fet_temp, self.max_fet_temp).ok_or(RollingLimit::FetTemperature)?;
        Ok(self.directional_phase_bounds(wheel_speed))
    }

    fn directional_phase_bounds(self, wheel_speed: Speed) -> Bounds {
        if wheel_speed.abs() <= ZERO_SPEED_BAND {
            // Envelope parsing proves both magnitudes are positive and within the ceiling.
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
    /// Available discharge current.
    pub discharge: Current,
    /// Available charge current; zero disables regeneration.
    pub charge: Current,
    /// Per-phase resistance.
    pub resistance: Resistance,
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
impl core::fmt::Display for SupplyError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{self:?}")
    }
}
impl core::error::Error for SupplyError {}

fn parse_positive_current(current: Current) -> Result<Current, SupplyError> {
    if current.is_finite() && current > Current::ZERO {
        Ok(current)
    } else {
        Err(SupplyError::DischargeOutOfRange)
    }
}

fn parse_nonnegative_current(current: Current) -> Result<Current, SupplyError> {
    if current.is_finite() && current >= Current::ZERO {
        Ok(current)
    } else {
        Err(SupplyError::ChargeOutOfRange)
    }
}

fn parse_positive_resistance(resistance: Resistance) -> Result<Resistance, SupplyError> {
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
        let mid = f32::midpoint(hi, lo);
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
            discharge: parse_positive_current(raw.discharge)?,
            charge: parse_nonnegative_current(raw.charge)?,
            resistance: parse_positive_resistance(raw.resistance)?,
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
        Bounds::parse(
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
        )
        .ok()
    }
}

impl Envelope {
    /// Compute the constrained phase interval and remaining terrain assistance.
    /// Input speed is relative wheel surface speed. A duty warning
    /// suppresses assistance while preserving available feedback current.
    #[must_use]
    pub fn rolling(self, e: Electrical, supply: Supply, wheel: Speed) -> (Protection, Ratio) {
        self.rolling_with_params(e, supply, wheel, BoardParams::pint())
    }

    /// Compute rolling authority using a board's wheel and motor parameters.
    #[must_use]
    pub fn rolling_with_params(
        self,
        e: Electrical,
        supply: Supply,
        wheel: Speed,
        params: BoardParams,
    ) -> (Protection, Ratio) {
        match self.assess_rolling(e, supply, wheel, params) {
            Ok((bounds, margin)) => (Protection::Available(bounds), margin),
            Err(reason) => (Protection::Blocked(reason), Ratio::ZERO),
        }
    }

    /// Compute the same rolling envelope while preserving the first hard veto.
    ///
    /// # Errors
    /// Returns the blocking interlock. A duty cutoff is reported only after
    /// the independent electrical, traction and supply checks succeed.
    pub fn assess_rolling(
        self,
        e: Electrical,
        supply: Supply,
        wheel: Speed,
        params: BoardParams,
    ) -> Result<(Bounds, Ratio), RollingLimit> {
        self.assess_rolling_with_brake_margin(e, supply, wheel, params)
            .map(|(bounds, margin, _)| (bounds, margin))
    }

    fn default_warn_duty(self) -> f32 {
        if self.max_abs_duty > DEFAULT_WARN_DUTY {
            DEFAULT_WARN_DUTY
        } else {
            (self.max_abs_duty - WARN_DUTY_HEADROOM).max(self.max_abs_duty * 0.5)
        }
    }

    /// Compute rolling authority and the independent voltage and thermal brake margin.
    ///
    /// # Errors
    /// Returns the first hard electrical, traction, or supply interlock.
    pub fn assess_rolling_with_brake_margin(
        self,
        e: Electrical,
        supply: Supply,
        wheel: Speed,
        params: BoardParams,
    ) -> Result<(Bounds, Ratio, BrakeMargin), RollingLimit> {
        self.rolling_authority(
            e,
            supply,
            wheel,
            params,
            self.default_warn_duty(),
            DutyPolicy::StrictCutoff,
        )
    }

    /// Compute Ride authority: duty warning fades assistance but does not revoke
    /// valid feedback current at the configured duty ceiling.
    ///
    /// # Errors
    /// Returns the first hard electrical, traction, or supply interlock. Invalid
    /// duty telemetry outside `-1..=1` returns [`RollingLimit::Invalid`].
    pub fn assess_rolling_for_ride(
        self,
        e: Electrical,
        supply: Supply,
        wheel: Speed,
        params: BoardParams,
    ) -> Result<(Bounds, Ratio, BrakeMargin), RollingLimit> {
        self.rolling_authority(
            e,
            supply,
            wheel,
            params,
            self.default_warn_duty(),
            DutyPolicy::RideWarningOnly,
        )
    }

    /// Compute Ride authority with an explicit duty warning threshold.
    /// Duty fades assistance but does not hard-stop valid duty readings.
    #[must_use]
    pub fn rolling_with_warn_for_ride(
        self,
        e: Electrical,
        supply: Supply,
        wheel: Speed,
        params: BoardParams,
        warn_abs_duty: f32,
    ) -> (Protection, Ratio, BrakeMargin) {
        match self.rolling_authority(
            e,
            supply,
            wheel,
            params,
            warn_abs_duty,
            DutyPolicy::RideWarningOnly,
        ) {
            Ok((bounds, margin, brake_margin)) => {
                (Protection::Available(bounds), margin, brake_margin)
            }
            Err(reason) => (
                Protection::Blocked(reason),
                Ratio::ZERO,
                BrakeMargin::Inhibited(reason),
            ),
        }
    }

    /// Compute rolling authority with an explicit duty warning threshold.
    #[must_use]
    pub fn rolling_with_warn(
        self,
        e: Electrical,
        supply: Supply,
        wheel: Speed,
        params: BoardParams,
        warn_abs_duty: f32,
    ) -> (Protection, Ratio) {
        match self.rolling_authority(
            e,
            supply,
            wheel,
            params,
            warn_abs_duty,
            DutyPolicy::StrictCutoff,
        ) {
            Ok((bounds, margin, _)) => (Protection::Available(bounds), margin),
            Err(reason) => (Protection::Blocked(reason), Ratio::ZERO),
        }
    }

    fn rolling_authority(
        self,
        e: Electrical,
        supply: Supply,
        wheel: Speed,
        params: BoardParams,
        warn_abs_duty: f32,
        policy: DutyPolicy,
    ) -> Result<(Bounds, Ratio, BrakeMargin), RollingLimit> {
        let warn_duty =
            parse_warn_abs_duty(warn_abs_duty, self.max_abs_duty).ok_or(RollingLimit::Invalid)?;
        let checked = PhaseChecked {
            phase: self.phase_limits(e, wheel)?,
            envelope: &self,
            electrical: &e,
            wheel,
        };
        checked
            .check_supply(supply, params, warn_duty)?
            .finish(policy)
    }
}
