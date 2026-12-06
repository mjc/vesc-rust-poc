use vescpkg_rs::prelude::{FocMotorFluxLinkage, MotorPoleCount};
pub(crate) use vescpkg_rs::prelude::{MotorTorque, MotorTorqueConstant};

const REFLOAT_COMPAT_NEWTON_METERS_PER_AMP: f32 = 1.5 * 15.0 * 0.027;
pub(crate) const REFLOAT_COMPAT_TORQUE_CONSTANT: MotorTorqueConstant = {
    const CANDIDATE: Option<MotorTorqueConstant> =
        MotorTorqueConstant::try_from_newton_meters_per_amp(REFLOAT_COMPAT_NEWTON_METERS_PER_AMP);
    const _: () = assert!(CANDIDATE.is_some());
    match CANDIDATE {
        Some(constant) => constant,
        None => MotorTorqueConstant::UNITY,
    }
};

pub(crate) fn motor_torque_constant_from_firmware_config(
    flux_linkage: FocMotorFluxLinkage,
    pole_count: Option<MotorPoleCount>,
) -> MotorTorqueConstant {
    pole_count
        .and_then(|poles| MotorTorqueConstant::try_from_foc_params(flux_linkage, poles))
        .unwrap_or(REFLOAT_COMPAT_TORQUE_CONSTANT)
}

#[cfg(test)]
mod tests {
    use super::*;
    use vescpkg_rs::prelude::{Current, FluxLinkage, MotorCurrent, MotorCurrentLimit};

    fn flux(webers: f32) -> FocMotorFluxLinkage {
        FocMotorFluxLinkage::new(FluxLinkage::from_webers(webers))
    }

    #[test]
    fn refloat_compat_constant_matches_the_legacy_current_domain() {
        let torque = REFLOAT_COMPAT_TORQUE_CONSTANT.torque_from_current(Current::from_amps(30.0));

        assert_f32_eq!(torque.as_newton_meters(), 18.225);
        assert_f32_eq!(
            REFLOAT_COMPAT_TORQUE_CONSTANT
                .current_from_torque(torque)
                .as_amps(),
            30.0
        );
    }

    #[test]
    fn valid_firmware_motor_config_derives_the_foc_torque_constant() {
        let constant = motor_torque_constant_from_firmware_config(
            flux(0.004),
            MotorPoleCount::try_new(14).ok(),
        );

        assert_f32_eq!(constant.as_newton_meters_per_amp(), 0.042);
        assert_f32_eq!(
            constant
                .torque_from_current(Current::from_amps(30.0))
                .as_newton_meters(),
            1.26
        );
    }

    #[test]
    fn missing_poles_and_old_firmware_flux_use_the_compatibility_constant() {
        assert_eq!(
            motor_torque_constant_from_firmware_config(flux(0.004), None),
            REFLOAT_COMPAT_TORQUE_CONSTANT
        );
        assert_eq!(
            motor_torque_constant_from_firmware_config(
                flux(0.001),
                MotorPoleCount::try_new(14).ok(),
            ),
            REFLOAT_COMPAT_TORQUE_CONSTANT
        );
    }

    #[test]
    fn typed_motor_current_and_limit_conversions_round_trip() {
        let constant = REFLOAT_COMPAT_TORQUE_CONSTANT;
        let current = MotorCurrent::new(Current::from_amps(-12.0));
        let torque = constant.torque_from_motor_current(current);
        let limit = constant
            .torque_limit_from_current_limit(MotorCurrentLimit::new(Current::from_amps(-10.0)));

        assert_eq!(constant.motor_current_from_torque(torque), current);
        assert_f32_eq!(
            torque.clamped_to(limit).as_newton_meters(),
            -10.0 * REFLOAT_COMPAT_NEWTON_METERS_PER_AMP
        );
    }
}
