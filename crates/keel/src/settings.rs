//! Validated Keel configuration domain types and early boundary parsers.
//!
//! Every untrusted configuration source (`KL02` EEPROM, VESC Tool custom config,
//! `KEEL\x02` app-data writes, and `FirmwareSettings` auto-calibration) parses
//! into [`KeelSettings`] at its boundary so runtime code and encoders operate
//! exclusively on proven-valid settings.

use keel_core::ride::{BoardParams, BoardParamsError, EquilibriumMode, RawBoardParams};
use vescpkg_rs::FirmwareSettings;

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
    drive_a: f32,
    brake_a: f32,
    discharge_a: f32,
    charge_a: f32,
    min_v: f32,
    max_v: f32,
}

impl ElectricalLimits {
    /// Conservative Pint-class default electrical limits.
    pub(crate) const DEFAULT: Self = Self {
        drive_a: 55.0,
        brake_a: 35.0,
        discharge_a: 22.0,
        charge_a: 6.0,
        min_v: 45.0,
        max_v: 66.0,
    };

    #[must_use]
    pub(crate) const fn drive_a(self) -> f32 {
        self.drive_a
    }

    #[must_use]
    pub(crate) const fn brake_a(self) -> f32 {
        self.brake_a
    }

    #[must_use]
    pub(crate) const fn discharge_a(self) -> f32 {
        self.discharge_a
    }

    #[must_use]
    pub(crate) const fn charge_a(self) -> f32 {
        self.charge_a
    }

    #[must_use]
    pub(crate) const fn min_v(self) -> f32 {
        self.min_v
    }

    #[must_use]
    pub(crate) const fn max_v(self) -> f32 {
        self.max_v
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
        use ConfigParseError::{
            BrakeCurrentOutOfRange, ChargeCurrentOutOfRange, DischargeCurrentOutOfRange,
            DriveCurrentOutOfRange, VoltageBoundsOutOfRange, VoltageSpanTooNarrow,
        };
        let (max_a, charge_max, low_v, high_v, gap) = match source {
            LimitSource::Stored => (200., 200., 1.0..=150., 1.0..=150., 0.),
            LimitSource::Panel(current) => {
                let unchanged = raw.charge_a.to_bits() == current.charge_a.to_bits();
                (
                    60.,
                    if unchanged { 200. } else { 30. },
                    20.0..=80.,
                    24.0..=90.,
                    4.,
                )
            }
        };
        let checks = [
            (raw.drive_a, 1.0..=max_a, DriveCurrentOutOfRange),
            (raw.brake_a, 1.0..=max_a, BrakeCurrentOutOfRange),
            (raw.discharge_a, 1.0..=max_a, DischargeCurrentOutOfRange),
            (raw.charge_a, 0.0..=charge_max, ChargeCurrentOutOfRange),
            (raw.min_v, low_v, VoltageBoundsOutOfRange),
            (raw.max_v, high_v, VoltageBoundsOutOfRange),
        ];
        for (value, range, error) in checks {
            if !range.contains(&value) {
                return Err(error);
            }
        }
        if raw.min_v >= raw.max_v - gap {
            return Err(VoltageSpanTooNarrow);
        }
        Ok(Self {
            drive_a: raw.drive_a,
            brake_a: raw.brake_a,
            discharge_a: raw.discharge_a,
            charge_a: raw.charge_a,
            min_v: raw.min_v,
            max_v: raw.max_v,
        })
    }
}

#[derive(Clone, Copy)]
enum LimitSource {
    Stored,
    Panel(ElectricalLimits),
}

/// Proven-valid motor phase resistance in ohms (`0.005..=0.5`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct MotorResistance(f32);

impl MotorResistance {
    /// Default fallback motor phase resistance (`50 mOhm`).
    pub(crate) const DEFAULT: Self = Self(0.05);

    #[must_use]
    pub(crate) const fn as_ohms(self) -> f32 {
        self.0
    }

    /// Parse a motor phase resistance in ohms.
    pub(crate) fn parse(ohms: f32) -> Result<Self, ConfigParseError> {
        if in_range(ohms, 0.005, 0.5) {
            Ok(Self(ohms))
        } else {
            Err(ConfigParseError::ResistanceOutOfRange)
        }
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
        board: BoardParams::pint(),
        electrical: ElectricalLimits::DEFAULT,
        resistance: MotorResistance::DEFAULT,
    };

    #[must_use]
    pub(crate) const fn board(&self) -> BoardParams {
        self.board
    }

    #[must_use]
    pub(crate) const fn drive_a(&self) -> f32 {
        self.electrical.drive_a()
    }

    #[must_use]
    pub(crate) const fn brake_a(&self) -> f32 {
        self.electrical.brake_a()
    }

    #[must_use]
    pub(crate) const fn discharge_a(&self) -> f32 {
        self.electrical.discharge_a()
    }

    #[must_use]
    pub(crate) const fn charge_a(&self) -> f32 {
        self.electrical.charge_a()
    }

    #[must_use]
    pub(crate) const fn min_v(&self) -> f32 {
        self.electrical.min_v()
    }

    #[must_use]
    pub(crate) const fn max_v(&self) -> f32 {
        self.electrical.max_v()
    }

    #[must_use]
    pub(crate) const fn resistance_ohm(&self) -> f32 {
        self.resistance.as_ohms()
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
        let mut board = BoardParams::pint().to_raw();
        let radius = settings.wheel_diameter().as_meters() * 0.5;
        board.radius_m = if in_range(radius, 0.05, 0.50) {
            radius
        } else {
            board.radius_m
        };
        board.pole_pairs = settings
            .motor_pole_count()
            .ok()
            .map(vescpkg_rs::MotorPoleCount::as_u16)
            .filter(|poles| poles % 2 == 0 && (4..=60).contains(&(poles / 2)))
            .map_or(board.pole_pairs, |poles| poles / 2);
        let kt = 1.5 * f32::from(board.pole_pairs) * settings.foc_motor_flux_linkage().as_webers();
        board.kt_nm_per_a = if in_range(kt, 0.1, 3.0) {
            kt
        } else {
            board.kt_nm_per_a
        };
        let board = BoardParams::parse(board).unwrap_or(BoardParams::pint());

        let resistance = MotorResistance::parse(settings.foc_motor_resistance().as_ohms())
            .unwrap_or(MotorResistance::DEFAULT);

        let defaults = ElectricalLimits::DEFAULT;
        let voltage_range = settings
            .battery_cell_count()
            .ok()
            .map(vescpkg_rs::BatteryCellCount::as_u16)
            .filter(|cells| (6..=32).contains(cells))
            .and_then(|cells| {
                let cell_count = f32::from(cells);
                let cut_end_v = settings.battery_cut_end_voltage().voltage().as_volts();
                let min_v = in_range(cut_end_v, cell_count * 2.5, cell_count * 3.5)
                    .then_some(cut_end_v)
                    .filter(|&voltage| voltage > cell_count * 2.5)
                    .unwrap_or(cell_count * 3.0);
                let mut max_v = (cell_count * 4.4).min(150.0);
                let input_max_v = settings.input_voltage_max().voltage().as_volts();
                if input_max_v.is_finite() && input_max_v > cell_count * 4.2 {
                    max_v = max_v.min(input_max_v);
                }
                (in_range(min_v, 1.0, 150.0) && in_range(max_v, 1.0, 150.0) && min_v + 4.0 < max_v)
                    .then_some((min_v, max_v))
            });
        let (min_v, max_v) = voltage_range.unwrap_or((defaults.min_v(), defaults.max_v()));
        let phase_limit = |amps: f32, fallback: f32| {
            if amps.is_finite() && amps.abs() > 5.0 {
                amps.abs().min(60.0)
            } else {
                fallback
            }
        };
        let pack_limit = |amps: f32, floor: f32, fallback: f32| {
            let magnitude = amps.abs();
            if magnitude > floor && magnitude <= 200.0 {
                magnitude
            } else {
                fallback
            }
        };
        let raw = RawElectricalLimits {
            drive_a: phase_limit(settings.motor_current_max().as_amps(), defaults.drive_a()),
            brake_a: phase_limit(settings.motor_current_min().as_amps(), defaults.brake_a()),
            discharge_a: pack_limit(
                settings.input_current_max().as_amps(),
                2.,
                defaults.discharge_a(),
            ),
            charge_a: pack_limit(
                settings.input_current_min().as_amps(),
                1.,
                defaults.charge_a(),
            ),
            min_v,
            max_v,
        };
        let electrical = ElectricalLimits::parse_stored(raw).unwrap_or(ElectricalLimits::DEFAULT);
        Self {
            board,
            electrical,
            resistance,
        }
    }
}

fn in_range(value: f32, min: f32, max: f32) -> bool {
    value.is_finite() && (min..=max).contains(&value)
}

#[cfg(test)]
mod tests {
    use super::{
        ConfigParseError, ElectricalLimits, KeelSettings, MotorResistance, RawElectricalLimits,
    };
    use keel_core::ride::{BoardParams, BoardParamsError, EquilibriumMode, RawBoardParams};

    fn default_raw() -> RawElectricalLimits {
        RawElectricalLimits {
            drive_a: ElectricalLimits::DEFAULT.drive_a(),
            brake_a: ElectricalLimits::DEFAULT.brake_a(),
            discharge_a: ElectricalLimits::DEFAULT.discharge_a(),
            charge_a: ElectricalLimits::DEFAULT.charge_a(),
            min_v: ElectricalLimits::DEFAULT.min_v(),
            max_v: ElectricalLimits::DEFAULT.max_v(),
        }
    }

    #[test]
    fn stored_boundary_matrix_reports_typed_errors() {
        assert_eq!(
            ElectricalLimits::parse_stored(RawElectricalLimits {
                drive_a: 0.5,
                ..default_raw()
            }),
            Err(ConfigParseError::DriveCurrentOutOfRange)
        );
        assert_eq!(
            ElectricalLimits::parse_stored(RawElectricalLimits {
                drive_a: 201.0,
                ..default_raw()
            }),
            Err(ConfigParseError::DriveCurrentOutOfRange)
        );
        assert_eq!(
            ElectricalLimits::parse_stored(RawElectricalLimits {
                brake_a: 0.0,
                ..default_raw()
            }),
            Err(ConfigParseError::BrakeCurrentOutOfRange)
        );
        assert_eq!(
            ElectricalLimits::parse_stored(RawElectricalLimits {
                discharge_a: f32::NAN,
                ..default_raw()
            }),
            Err(ConfigParseError::DischargeCurrentOutOfRange)
        );
        assert_eq!(
            ElectricalLimits::parse_stored(RawElectricalLimits {
                charge_a: -0.1,
                ..default_raw()
            }),
            Err(ConfigParseError::ChargeCurrentOutOfRange)
        );
        assert_eq!(
            ElectricalLimits::parse_stored(RawElectricalLimits {
                min_v: 0.5,
                ..default_raw()
            }),
            Err(ConfigParseError::VoltageBoundsOutOfRange)
        );
        assert_eq!(
            ElectricalLimits::parse_stored(RawElectricalLimits {
                min_v: 60.0,
                max_v: 60.0,
                ..default_raw()
            }),
            Err(ConfigParseError::VoltageSpanTooNarrow)
        );
        assert_eq!(
            MotorResistance::parse(0.004),
            Err(ConfigParseError::ResistanceOutOfRange)
        );
        assert_eq!(
            MotorResistance::parse(0.51),
            Err(ConfigParseError::ResistanceOutOfRange)
        );
        assert_eq!(
            MotorResistance::parse(f32::NAN),
            Err(ConfigParseError::ResistanceOutOfRange)
        );
        assert!(MotorResistance::parse(0.005).is_ok());
        assert!(MotorResistance::parse(0.5).is_ok());
    }

    #[test]
    fn shared_range_validation_keeps_boundary_and_rejection_order() {
        let mut raw = default_raw();
        raw.drive_a = 1.0;
        raw.brake_a = 60.0;
        assert!(ElectricalLimits::parse_app_data_edit(raw, ElectricalLimits::DEFAULT).is_ok());
        raw.drive_a = f32::NAN;
        raw.brake_a = 0.;
        assert_eq!(
            ElectricalLimits::parse_stored(raw),
            Err(ConfigParseError::DriveCurrentOutOfRange)
        );
        assert_eq!(
            ElectricalLimits::parse_app_data_edit(raw, ElectricalLimits::DEFAULT),
            Err(ConfigParseError::DriveCurrentOutOfRange)
        );
    }

    #[test]
    fn app_data_policy_preserves_existing_40a_charge_and_rejects_raises_above_30a() {
        let pintv = ElectricalLimits::parse_stored(RawElectricalLimits {
            charge_a: 40.0,
            ..default_raw()
        })
        .expect("40 A stored charge is valid");

        let preserved = ElectricalLimits::parse_app_data_edit(
            RawElectricalLimits {
                drive_a: 50.0,
                charge_a: 40.0,
                ..default_raw()
            },
            pintv,
        )
        .expect("unchanged 40 A charge must survive unrelated app-data edits");
        assert_eq!(preserved.charge_a().to_bits(), 40.0_f32.to_bits());
        assert_eq!(preserved.drive_a().to_bits(), 50.0_f32.to_bits());
        assert!(
            ElectricalLimits::parse_stored(RawElectricalLimits {
                drive_a: preserved.drive_a(),
                brake_a: preserved.brake_a(),
                discharge_a: preserved.discharge_a(),
                charge_a: preserved.charge_a(),
                min_v: preserved.min_v(),
                max_v: preserved.max_v(),
            })
            .is_ok()
        );

        assert_eq!(
            ElectricalLimits::parse_app_data_edit(
                RawElectricalLimits {
                    charge_a: 41.0,
                    ..default_raw()
                },
                pintv,
            ),
            Err(ConfigParseError::ChargeCurrentOutOfRange)
        );
        assert_eq!(
            ElectricalLimits::parse_app_data_edit(
                RawElectricalLimits {
                    charge_a: 31.0,
                    ..default_raw()
                },
                ElectricalLimits::DEFAULT,
            ),
            Err(ConfigParseError::ChargeCurrentOutOfRange)
        );
        assert_eq!(
            ElectricalLimits::parse_app_data_edit(
                RawElectricalLimits {
                    min_v: 62.0,
                    max_v: 66.0,
                    ..default_raw()
                },
                ElectricalLimits::DEFAULT,
            ),
            Err(ConfigParseError::VoltageSpanTooNarrow)
        );
        for charge_a in [0.0, 30.0] {
            let parsed = ElectricalLimits::parse_app_data_edit(
                RawElectricalLimits {
                    charge_a,
                    ..default_raw()
                },
                ElectricalLimits::DEFAULT,
            )
            .expect("panel charge boundary must parse");
            assert_eq!(parsed.charge_a().to_bits(), charge_a.to_bits());
        }
    }

    #[test]
    fn parse_stored_rejects_invalid_board_params_and_equilibrium_mode() {
        assert_eq!(
            KeelSettings::parse_equilibrium_mode(0),
            Ok(EquilibriumMode::Physical)
        );
        assert_eq!(
            KeelSettings::parse_equilibrium_mode(1),
            Ok(EquilibriumMode::Integral)
        );
        assert_eq!(
            KeelSettings::parse_equilibrium_mode(2),
            Err(ConfigParseError::InvalidEquilibriumMode)
        );
        let invalid_board = RawBoardParams {
            radius_m: 0.0,
            ..BoardParams::pint().to_raw()
        };
        assert_eq!(
            KeelSettings::parse_stored(invalid_board, default_raw(), 0.05),
            Err(ConfigParseError::InvalidBoardParams(
                BoardParamsError::RadiusOutOfRange
            ))
        );
    }
}
