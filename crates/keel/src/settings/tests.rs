use super::*;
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
