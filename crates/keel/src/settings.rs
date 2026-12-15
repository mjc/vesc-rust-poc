//! Validated Keel configuration domain types and early boundary parsers.
//!
//! Every untrusted configuration source (`KL02` EEPROM, VESC Tool custom config,
//! `KEEL\x02` app-data writes, and `FirmwareSettings` auto-calibration) parses
//! into [`KeelSettings`] at its boundary so runtime code and encoders operate
//! exclusively on proven-valid settings.

use keel_core::ride::{BoardParams, BoardParamsError, EquilibriumMode, RawBoardParams};
use vescpkg_rs::{Current, Distance, FirmwareSettings, Resistance, Voltage};

include!(concat!(env!("OUT_DIR"), "/keel_settings.rs"));

/// Reason why a raw configuration payload could not be parsed into [`KeelSettings`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ConfigParseError {
    InvalidLength,
    InvalidSignature,
    UnsupportedVersion,
    NonZeroReserved,
    ChecksumMismatch,
    InvalidEquilibriumMode,
    TruncatedFloat,
    InvalidBoardParams(BoardParamsError),
    DriveCurrentOutOfRange,
    BrakeCurrentOutOfRange,
    DischargeCurrentOutOfRange,
    ChargeCurrentOutOfRange,
    VoltageBoundsOutOfRange,
    VoltageSpanTooNarrow,
    ResistanceOutOfRange,
}

/// Reason why a configuration update could not be applied to [`super::Session`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ConfigApplyError {
    Driving,
    Parse(ConfigParseError),
}

/// Provenance of the startup settings loaded during worker boot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SettingsSource {
    Persisted,
    Calibrated,
}

/// Startup settings paired with their provenance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct LoadedSettings {
    pub(crate) settings: KeelSettings,
    pub(crate) source: SettingsSource,
}

/// Unvalidated electrical limit fields extracted at a wire or storage boundary.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct RawElectricalLimits {
    pub(crate) drive_a: f32,
    pub(crate) brake_a: f32,
    pub(crate) discharge_a: f32,
    pub(crate) charge_a: f32,
    pub(crate) min_v: f32,
    pub(crate) max_v: f32,
}

/// Proven-valid electrical limits for Keel balance operation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct ElectricalLimits {
    drive: Current,
    brake: Current,
    discharge: Current,
    charge: Current,
    min_voltage: Voltage,
    max_voltage: Voltage,
}

const _: () = assert!(
    SETTING_DEFAULT_MIN_V < SETTING_DEFAULT_MAX_V,
    "min_v default must be less than max_v default"
);

const _: () = {
    assert!(SETTING_DEFAULT_DRIVE_A >= 1.0 && SETTING_DEFAULT_DRIVE_A <= 200.0);
    assert!(SETTING_DEFAULT_BRAKE_A >= 1.0 && SETTING_DEFAULT_BRAKE_A <= 200.0);
    assert!(SETTING_DEFAULT_DISCHARGE_A >= 1.0 && SETTING_DEFAULT_DISCHARGE_A <= 200.0);
    assert!(SETTING_DEFAULT_CHARGE_A >= 0.0 && SETTING_DEFAULT_CHARGE_A <= 200.0);
    assert!(SETTING_DEFAULT_MIN_V >= 1.0 && SETTING_DEFAULT_MIN_V <= 150.0);
    assert!(SETTING_DEFAULT_MAX_V >= 1.0 && SETTING_DEFAULT_MAX_V <= 150.0);
    assert!(SETTING_DEFAULT_RESISTANCE_OHM >= 0.005 && SETTING_DEFAULT_RESISTANCE_OHM <= 0.5);
};

impl ElectricalLimits {
    /// Conservative Pint-class default electrical limits.
    pub(crate) const DEFAULT: Self = Self {
        drive: Current::from_amps(SETTING_DEFAULT_DRIVE_A),
        brake: Current::from_amps(SETTING_DEFAULT_BRAKE_A),
        discharge: Current::from_amps(SETTING_DEFAULT_DISCHARGE_A),
        charge: Current::from_amps(SETTING_DEFAULT_CHARGE_A),
        min_voltage: Voltage::from_volts(SETTING_DEFAULT_MIN_V),
        max_voltage: Voltage::from_volts(SETTING_DEFAULT_MAX_V),
    };

    #[must_use]
    pub(crate) const fn drive_current(self) -> Current {
        self.drive
    }

    #[must_use]
    pub(crate) const fn brake_current(self) -> Current {
        self.brake
    }

    #[must_use]
    pub(crate) const fn discharge_current(self) -> Current {
        self.discharge
    }

    #[must_use]
    pub(crate) const fn charge_current(self) -> Current {
        self.charge
    }

    #[must_use]
    pub(crate) const fn min_voltage(self) -> Voltage {
        self.min_voltage
    }

    #[must_use]
    pub(crate) const fn max_voltage(self) -> Voltage {
        self.max_voltage
    }

    #[cfg(test)]
    #[must_use]
    pub(crate) const fn drive_a(self) -> f32 {
        self.drive_current().as_amps()
    }

    #[cfg(test)]
    #[must_use]
    pub(crate) const fn brake_a(self) -> f32 {
        self.brake_current().as_amps()
    }

    #[cfg(test)]
    #[must_use]
    pub(crate) const fn discharge_a(self) -> f32 {
        self.discharge_current().as_amps()
    }

    #[cfg(test)]
    #[must_use]
    pub(crate) const fn charge_a(self) -> f32 {
        self.charge_current().as_amps()
    }

    #[cfg(test)]
    #[must_use]
    pub(crate) const fn min_v(self) -> f32 {
        self.min_voltage().as_volts()
    }

    #[cfg(test)]
    #[must_use]
    pub(crate) const fn max_v(self) -> f32 {
        self.max_voltage().as_volts()
    }

    /// Parse electrical limits from persisted EEPROM (`KL02`) or VESC Tool wire bytes.
    pub(crate) fn parse_stored(raw: RawElectricalLimits) -> Result<Self, ConfigParseError> {
        Self::parse(raw, LimitSource::Stored)
    }

    /// Parse electrical limits submitted over the `KEEL\x02` app-data write channel.
    ///
    /// App-data edits enforce stricter panel bounds (`drive_a`, `brake_a`, and
    /// `discharge_a` in `1..=60 A`, `charge_a` in `0..=30 A`, `min_v` in `20..=80 V`,
    /// `max_v` in `24..=90 V`, and `min_v < max_v - 4 V`). When the board already
    /// carries a higher stored or calibrated `charge_a` (such as a 40 A firmware
    /// limit), resubmitting that exact value bit-for-bit is permitted so editing
    /// unrelated fields succeeds without silently clamping or widening the limit.
    pub(crate) fn parse_app_data_edit(
        raw: RawElectricalLimits,
        current: Self,
    ) -> Result<Self, ConfigParseError> {
        Self::parse(raw, LimitSource::Panel(current))
    }

    fn parse(raw: RawElectricalLimits, source: LimitSource) -> Result<Self, ConfigParseError> {
        Self::parse_units(
            UnvalidatedElectricalLimits {
                drive: Current::from_amps(raw.drive_a),
                brake: Current::from_amps(raw.brake_a),
                discharge: Current::from_amps(raw.discharge_a),
                charge: Current::from_amps(raw.charge_a),
                min_voltage: Voltage::from_volts(raw.min_v),
                max_voltage: Voltage::from_volts(raw.max_v),
            },
            source,
        )
    }

    fn parse_units(
        raw: UnvalidatedElectricalLimits,
        source: LimitSource,
    ) -> Result<Self, ConfigParseError> {
        let policy = match source {
            LimitSource::Stored => LimitPolicy {
                max_current: Current::from_amps(200.0),
                max_charge: Current::from_amps(200.0),
                min_voltage_lo: Voltage::from_volts(1.0),
                min_voltage_hi: Voltage::from_volts(150.0),
                max_voltage_lo: Voltage::from_volts(1.0),
                max_voltage_hi: Voltage::from_volts(150.0),
                min_voltage_gap: Voltage::ZERO,
            },
            LimitSource::Panel(current) => {
                let max_charge = if raw.charge.as_amps().to_bits()
                    == current.charge_current().as_amps().to_bits()
                {
                    Current::from_amps(200.0)
                } else {
                    Current::from_amps(30.0)
                };
                LimitPolicy {
                    max_current: Current::from_amps(60.0),
                    max_charge,
                    min_voltage_lo: Voltage::from_volts(20.0),
                    min_voltage_hi: Voltage::from_volts(80.0),
                    max_voltage_lo: Voltage::from_volts(24.0),
                    max_voltage_hi: Voltage::from_volts(90.0),
                    min_voltage_gap: Voltage::from_volts(4.0),
                }
            }
        };

        let drive = parse_current(
            raw.drive,
            Current::from_amps(1.0),
            policy.max_current,
            ConfigParseError::DriveCurrentOutOfRange,
        )?;
        let brake = parse_current(
            raw.brake,
            Current::from_amps(1.0),
            policy.max_current,
            ConfigParseError::BrakeCurrentOutOfRange,
        )?;
        let discharge = parse_current(
            raw.discharge,
            Current::from_amps(1.0),
            policy.max_current,
            ConfigParseError::DischargeCurrentOutOfRange,
        )?;
        let charge = parse_current(
            raw.charge,
            Current::ZERO,
            policy.max_charge,
            ConfigParseError::ChargeCurrentOutOfRange,
        )?;
        let min_voltage = parse_voltage(
            raw.min_voltage,
            policy.min_voltage_lo,
            policy.min_voltage_hi,
        )?;
        let max_voltage = parse_voltage(
            raw.max_voltage,
            policy.max_voltage_lo,
            policy.max_voltage_hi,
        )?;
        if min_voltage >= max_voltage - policy.min_voltage_gap {
            return Err(ConfigParseError::VoltageSpanTooNarrow);
        }

        Ok(Self {
            drive,
            brake,
            discharge,
            charge,
            min_voltage,
            max_voltage,
        })
    }
}

#[derive(Clone, Copy)]
struct UnvalidatedElectricalLimits {
    drive: Current,
    brake: Current,
    discharge: Current,
    charge: Current,
    min_voltage: Voltage,
    max_voltage: Voltage,
}

#[derive(Clone, Copy)]
struct LimitPolicy {
    max_current: Current,
    max_charge: Current,
    min_voltage_lo: Voltage,
    min_voltage_hi: Voltage,
    max_voltage_lo: Voltage,
    max_voltage_hi: Voltage,
    min_voltage_gap: Voltage,
}

#[derive(Clone, Copy)]
enum LimitSource {
    Stored,
    Panel(ElectricalLimits),
}

/// Proven-valid motor phase resistance in ohms (`0.005..=0.5`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct MotorResistance(Resistance);

impl MotorResistance {
    /// Default fallback motor phase resistance (`50 mOhm`).
    pub(crate) const DEFAULT: Self = Self(Resistance::from_ohms(SETTING_DEFAULT_RESISTANCE_OHM));

    #[must_use]
    pub(crate) const fn resistance(self) -> Resistance {
        self.0
    }

    #[cfg(test)]
    #[must_use]
    pub(crate) const fn as_ohms(self) -> f32 {
        self.resistance().as_ohms()
    }

    /// Parse a motor phase resistance in ohms.
    pub(crate) fn parse(ohms: f32) -> Result<Self, ConfigParseError> {
        Self::parse_resistance(Resistance::from_ohms(ohms))
    }

    fn parse_resistance(value: Resistance) -> Result<Self, ConfigParseError> {
        Ok(Self(parse_resistance(value)?))
    }
}

/// Proven-valid Keel runtime configuration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct KeelSettings {
    board: BoardParams,
    electrical: ElectricalLimits,
    resistance: MotorResistance,
}

impl Default for KeelSettings {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl KeelSettings {
    /// Compile-time default Keel configuration.
    pub(crate) const DEFAULT: Self = Self {
        board: match BoardParams::parse(RawBoardParams {
            radius_m: SETTING_DEFAULT_RADIUS_M,
            kt_nm_per_a: SETTING_DEFAULT_KT_NM_PER_A,
            mass_kg: SETTING_DEFAULT_MASS_KG,
            wheel_inertia_kg_m2: SETTING_DEFAULT_WHEEL_INERTIA_KG_M2,
            pole_pairs: SETTING_DEFAULT_POLE_PAIRS,
            posture_gain_deg_per_grade: SETTING_DEFAULT_POSTURE_GAIN_DEG_PER_GRADE,
            mode: match Self::parse_equilibrium_mode(SETTING_DEFAULT_EQUILIBRIUM_MODE) {
                Ok(mode) => mode,
                Err(_) => panic!("invalid Keel settings declaration equilibrium mode default"),
            },
        }) {
            Ok(board) => board,
            Err(_) => panic!("invalid Keel settings declaration board defaults"),
        },
        electrical: ElectricalLimits::DEFAULT,
        resistance: MotorResistance::DEFAULT,
    };

    #[must_use]
    pub(crate) const fn board(&self) -> BoardParams {
        self.board
    }

    #[must_use]
    pub(crate) const fn drive_current(&self) -> Current {
        self.electrical.drive_current()
    }

    #[must_use]
    pub(crate) const fn brake_current(&self) -> Current {
        self.electrical.brake_current()
    }

    #[must_use]
    pub(crate) const fn discharge_current(&self) -> Current {
        self.electrical.discharge_current()
    }

    #[must_use]
    pub(crate) const fn charge_current(&self) -> Current {
        self.electrical.charge_current()
    }

    #[must_use]
    pub(crate) const fn min_voltage(&self) -> Voltage {
        self.electrical.min_voltage()
    }

    #[must_use]
    pub(crate) const fn max_voltage(&self) -> Voltage {
        self.electrical.max_voltage()
    }

    #[must_use]
    pub(crate) const fn resistance(&self) -> Resistance {
        self.resistance.resistance()
    }

    #[must_use]
    pub(crate) const fn drive_a(&self) -> f32 {
        self.drive_current().as_amps()
    }

    #[must_use]
    pub(crate) const fn brake_a(&self) -> f32 {
        self.brake_current().as_amps()
    }

    #[must_use]
    pub(crate) const fn discharge_a(&self) -> f32 {
        self.discharge_current().as_amps()
    }

    #[must_use]
    pub(crate) const fn charge_a(&self) -> f32 {
        self.charge_current().as_amps()
    }

    #[must_use]
    pub(crate) const fn min_v(&self) -> f32 {
        self.min_voltage().as_volts()
    }

    #[must_use]
    pub(crate) const fn max_v(&self) -> f32 {
        self.max_voltage().as_volts()
    }

    #[must_use]
    pub(crate) const fn resistance_ohm(&self) -> f32 {
        self.resistance().as_ohms()
    }

    /// Parse a wire equilibrium mode discriminant (`0 = Physical`, `1 = Integral`).
    pub(crate) const fn parse_equilibrium_mode(
        raw: u8,
    ) -> Result<EquilibriumMode, ConfigParseError> {
        match raw {
            0 => Ok(EquilibriumMode::Physical),
            1 => Ok(EquilibriumMode::Integral),
            _ => Err(ConfigParseError::InvalidEquilibriumMode),
        }
    }

    /// Parse raw fields from stored (`KL02` or VESC Tool) representations.
    pub(crate) fn parse_stored(
        board: RawBoardParams,
        electrical: RawElectricalLimits,
        resistance_ohm: f32,
    ) -> Result<Self, ConfigParseError> {
        let board = BoardParams::parse(board).map_err(ConfigParseError::InvalidBoardParams)?;
        let electrical = ElectricalLimits::parse_stored(electrical)?;
        let resistance = MotorResistance::parse(resistance_ohm)?;
        Ok(Self {
            board,
            electrical,
            resistance,
        })
    }

    /// Parse a `KEEL\x02` app-data `0x0b` configuration write against the active settings.
    pub(crate) fn parse_app_data_edit(
        eq: u8,
        payload: &[u8],
        current: Self,
    ) -> Result<Self, ConfigParseError> {
        if payload.len() != 49 {
            return Err(ConfigParseError::InvalidLength);
        }
        let mode = Self::parse_equilibrium_mode(eq)?;
        let decoded = super::wire::ConfigWritePayload::decode(payload)
            .ok_or(ConfigParseError::InvalidLength)?;
        if decoded.reserved_mode != 0 || decoded.reserved != [0; 2] {
            return Err(ConfigParseError::NonZeroReserved);
        }
        let board = BoardParams::parse(RawBoardParams {
            radius_m: decoded.radius_m,
            kt_nm_per_a: decoded.kt_nm_per_a,
            mass_kg: decoded.mass_kg,
            wheel_inertia_kg_m2: decoded.wheel_inertia_kg_m2,
            posture_gain_deg_per_grade: decoded.posture_gain_deg_per_grade,
            pole_pairs: decoded.pole_pairs,
            mode,
        })
        .map_err(ConfigParseError::InvalidBoardParams)?;
        let electrical = ElectricalLimits::parse_app_data_edit(
            RawElectricalLimits {
                drive_a: decoded.drive_a,
                brake_a: decoded.brake_a,
                discharge_a: decoded.discharge_a,
                charge_a: decoded.charge_a,
                min_v: decoded.min_v,
                max_v: decoded.max_v,
            },
            current.electrical,
        )?;
        Ok(Self {
            board,
            electrical,
            resistance: current.resistance,
        })
    }

    /// Derive a proven-valid [`KeelSettings`] from VESC `FirmwareSettings`, falling
    /// back per field to [`Self::DEFAULT`] when firmware values are absent or invalid.
    pub(crate) fn calibrate_from_firmware(settings: FirmwareSettings) -> Self {
        let mut board = Self::DEFAULT.board().to_raw();
        let radius = settings.wheel_diameter().scaled_by(0.5);
        if (Distance::from_meters(0.05)..=Distance::from_meters(0.50)).contains(&radius) {
            board.radius_m = radius.as_meters();
        }
        board.pole_pairs = settings
            .motor_pole_count()
            .ok()
            .map(vescpkg_rs::MotorPoleCount::as_u16)
            .filter(|poles| poles.is_multiple_of(2))
            .and_then(|poles| poles.checked_div(2))
            .filter(|pairs| (4..=60).contains(pairs))
            .unwrap_or(board.pole_pairs);
        let kt = 1.5 * f32::from(board.pole_pairs) * settings.foc_motor_flux_linkage().as_webers();
        if (0.1..=3.0).contains(&kt) {
            board.kt_nm_per_a = kt;
        }
        let board = BoardParams::parse(board).unwrap_or(Self::DEFAULT.board());

        let resistance = MotorResistance::parse_resistance(settings.foc_motor_resistance())
            .unwrap_or(MotorResistance::DEFAULT);

        let defaults = ElectricalLimits::DEFAULT;
        let (min_voltage, max_voltage) = calibrate_voltage_bounds(settings)
            .unwrap_or((defaults.min_voltage(), defaults.max_voltage()));
        let drive = calibrate_phase_current(
            settings.motor_current_max().current(),
            ConfigParseError::DriveCurrentOutOfRange,
        )
        .unwrap_or(defaults.drive_current());
        let brake = calibrate_phase_current(
            settings.motor_current_min().current(),
            ConfigParseError::BrakeCurrentOutOfRange,
        )
        .unwrap_or(defaults.brake_current());
        let discharge = calibrate_pack_current(
            settings.input_current_max().current(),
            Current::from_amps(2.0),
            ConfigParseError::DischargeCurrentOutOfRange,
        )
        .unwrap_or(defaults.discharge_current());
        let charge = calibrate_pack_current(
            settings.input_current_min().current(),
            Current::from_amps(1.0),
            ConfigParseError::ChargeCurrentOutOfRange,
        )
        .unwrap_or(defaults.charge_current());
        let electrical = ElectricalLimits::parse_units(
            UnvalidatedElectricalLimits {
                drive,
                brake,
                discharge,
                charge,
                min_voltage,
                max_voltage,
            },
            LimitSource::Stored,
        )
        .unwrap_or(ElectricalLimits::DEFAULT);
        Self {
            board,
            electrical,
            resistance,
        }
    }
}

fn parse_current(
    value: Current,
    min: Current,
    max: Current,
    error: ConfigParseError,
) -> Result<Current, ConfigParseError> {
    if !value.is_finite() {
        return Err(error);
    }
    if !(min..=max).contains(&value) {
        return Err(error);
    }
    Ok(value)
}

fn parse_voltage(value: Voltage, min: Voltage, max: Voltage) -> Result<Voltage, ConfigParseError> {
    if !value.is_finite() {
        return Err(ConfigParseError::VoltageBoundsOutOfRange);
    }
    if !(min..=max).contains(&value) {
        return Err(ConfigParseError::VoltageBoundsOutOfRange);
    }
    Ok(value)
}

fn parse_resistance(value: Resistance) -> Result<Resistance, ConfigParseError> {
    if !value.is_finite() {
        return Err(ConfigParseError::ResistanceOutOfRange);
    }
    if !(Resistance::from_ohms(0.005)..=Resistance::from_ohms(0.5)).contains(&value) {
        return Err(ConfigParseError::ResistanceOutOfRange);
    }
    Ok(value)
}

fn calibrate_voltage_bounds(
    settings: FirmwareSettings,
) -> Result<(Voltage, Voltage), ConfigParseError> {
    let cells = settings
        .battery_cell_count()
        .map_err(|_| ConfigParseError::VoltageBoundsOutOfRange)?
        .as_u16();
    if !(6..=32).contains(&cells) {
        return Err(ConfigParseError::VoltageBoundsOutOfRange);
    }
    let cell_count = f32::from(cells);
    let low_floor = Voltage::from_volts(cell_count * 2.5);
    let low_ceiling = Voltage::from_volts(cell_count * 3.5);
    let default_min = Voltage::from_volts(cell_count * 3.0);
    let raw_min = parse_voltage(
        settings.battery_cut_end_voltage().voltage(),
        low_floor,
        low_ceiling,
    )
    .ok()
    .filter(|&voltage| voltage > low_floor)
    .unwrap_or(default_min);
    let mut raw_max = Voltage::from_volts(cell_count * 4.4).min(Voltage::from_volts(150.0));
    let input_max = settings.input_voltage_max().voltage();
    if input_max.is_finite() && input_max > Voltage::from_volts(cell_count * 4.2) {
        raw_max = raw_max.min(input_max);
    }

    let min_voltage = parse_voltage(
        raw_min,
        Voltage::from_volts(1.0),
        Voltage::from_volts(150.0),
    )?;
    let max_voltage = parse_voltage(
        raw_max,
        Voltage::from_volts(1.0),
        Voltage::from_volts(150.0),
    )?;
    if min_voltage + Voltage::from_volts(4.0) >= max_voltage {
        return Err(ConfigParseError::VoltageSpanTooNarrow);
    }
    Ok((min_voltage, max_voltage))
}

fn calibrate_phase_current(
    current: Current,
    error: ConfigParseError,
) -> Result<Current, ConfigParseError> {
    if !current.is_finite() {
        return Err(error);
    }
    let magnitude = current.abs();
    if magnitude <= Current::from_amps(5.0) {
        return Err(error);
    }
    Ok(magnitude.min(Current::from_amps(60.0)))
}

fn calibrate_pack_current(
    current: Current,
    floor: Current,
    error: ConfigParseError,
) -> Result<Current, ConfigParseError> {
    let parsed = parse_current(current.abs(), floor, Current::from_amps(200.0), error)?;
    if parsed <= floor {
        return Err(error);
    }
    Ok(parsed)
}

#[cfg(test)]
mod tests;
