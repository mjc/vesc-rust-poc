//! Companion EEPROM persistence and runtime eligibility gate for Trail Feel Control.

use crate::protocol::{
    FloatOutBoyDarkRideState, FloatOutBoyMode, FloatOutBoyRideState, FloatOutBoySetpointAdjustment,
};
use vesc_protocol::trail::{PropulsionGain, TRAIL_EEPROM_START_WORD, TrailConfigV1};
use vescpkg_rs::{EepromWordOffset, FirmwareEffects, PersistedValue};

/// Result of checking whether Trail Feel observer/compensation may engage for the current ride state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrailControlEligibility {
    /// Ride mode is `Normal` or `HandTest`, orientation is `Upright`, and `ReverseStop` is inactive.
    Eligible,
    /// Excluded ride mode (`Flywheel`).
    IneligibleMode(FloatOutBoyMode),
    /// Excluded because the board is inverted (`DarkRide::Active`).
    IneligibleDarkRide,
    /// Excluded while `ReverseStop` setpoint ramp is active.
    IneligibleReverseStop,
}

impl TrailControlEligibility {
    /// Returns `true` when the board state permits Trail Feel operation.
    #[must_use]
    pub const fn is_eligible(self) -> bool {
        match self {
            Self::Eligible => true,
            Self::IneligibleMode(_) | Self::IneligibleDarkRide | Self::IneligibleReverseStop => {
                false
            }
        }
    }
}

/// Evaluate whether `ride_state` permits Trail Feel observer and compensation execution.
///
/// Eligible only in `Normal | HandTest` while `Upright` and not in `ReverseStop`.
#[must_use]
pub const fn trail_control_eligibility(
    ride_state: FloatOutBoyRideState,
) -> TrailControlEligibility {
    match ride_state.mode() {
        FloatOutBoyMode::Normal | FloatOutBoyMode::HandTest => {}
        other @ FloatOutBoyMode::Flywheel => return TrailControlEligibility::IneligibleMode(other),
    }
    match ride_state.darkride() {
        FloatOutBoyDarkRideState::Upright => {}
        FloatOutBoyDarkRideState::Active => return TrailControlEligibility::IneligibleDarkRide,
    }
    match ride_state.setpoint_adjustment() {
        FloatOutBoySetpointAdjustment::ReverseStop => {
            TrailControlEligibility::IneligibleReverseStop
        }
        FloatOutBoySetpointAdjustment::None
        | FloatOutBoySetpointAdjustment::Centering
        | FloatOutBoySetpointAdjustment::PushbackSpeed
        | FloatOutBoySetpointAdjustment::PushbackDuty
        | FloatOutBoySetpointAdjustment::PushbackError
        | FloatOutBoySetpointAdjustment::PushbackHighVoltage
        | FloatOutBoySetpointAdjustment::PushbackLowVoltage
        | FloatOutBoySetpointAdjustment::PushbackTemperature => TrailControlEligibility::Eligible,
    }
}

/// Read and validate `TrailConfigV1` from companion EEPROM words `80..`.
///
/// Fails closed to `TrailConfigV1::DEFAULT` (`TrailMode::Disabled`) on any read error,
/// bad magic/version, CRC mismatch, or out-of-range field.
#[must_use]
pub fn load_persisted_trail_config(effects: &FirmwareEffects) -> PersistedValue<TrailConfigV1> {
    let start = EepromWordOffset::from_index(TRAIL_EEPROM_START_WORD);
    effects
        .eeprom()
        .read_validated_at_or_default::<TrailConfigV1, { TrailConfigV1::BYTES }>(
            effects,
            start,
            |image| TrailConfigV1::decode(image).ok(),
        )
}

/// Persist `TrailConfigV1` into companion EEPROM words `80..` with signature-committed ordering.
///
/// Clears word `80` before writing payload words `81..` and writes the magic header word `80`
/// last so an interrupted write fails closed on reboot without touching legacy words `0..80`.
#[must_use]
pub fn store_persisted_trail_config(effects: &FirmwareEffects, config: &TrailConfigV1) -> bool {
    let start = EepromWordOffset::from_index(TRAIL_EEPROM_START_WORD);
    let image = config.encode();
    effects
        .eeprom()
        .write_signature_committed_image_at(effects, start, &image)
        .is_ok()
}

/// Derive a physics-seeded propulsion gain prior `k_a` in `(m/s^2) / A` from typed motor/wheel params.
#[must_use]
pub fn derive_ka_prior_from_params(
    wheel_diameter: vescpkg_rs::prelude::WheelDiameter,
    motor_poles: vescpkg_rs::prelude::MotorPoleCount,
    gear_ratio: vescpkg_rs::prelude::GearRatio,
    flux_linkage: vescpkg_rs::prelude::FocMotorFluxLinkage,
    total_mass_kg: f32,
) -> Option<PropulsionGain> {
    let k_t =
        crate::motor_torque::MotorTorqueConstant::try_from_foc_params(flux_linkage, motor_poles)?
            .as_newton_meters_per_amp();
    let wheel_diameter_m = wheel_diameter.distance().as_meters();
    let gear = gear_ratio.as_f32();
    if !wheel_diameter_m.is_finite()
        || wheel_diameter_m <= 0.01
        || !gear.is_finite()
        || gear <= 0.0
        || !total_mass_kg.is_finite()
        || total_mass_kg < 20.0
    {
        return None;
    }
    let k_a = (k_t * gear) / (0.5 * wheel_diameter_m * total_mass_kg);
    PropulsionGain::try_new(k_a)
}

/// Derive `k_a` prior in `(m/s^2) / A` directly from VESC `FirmwareSettings` and total mass.
#[must_use]
pub fn derive_ka_prior_from_firmware(
    settings: vescpkg_rs::FirmwareSettings,
    total_mass_kg: f32,
) -> Option<PropulsionGain> {
    let poles = settings.motor_pole_count().ok()?;
    let gear = settings
        .gear_ratio()
        .ok()
        .or_else(|| vescpkg_rs::prelude::GearRatio::try_new(1.0).ok())?;
    derive_ka_prior_from_params(
        settings.wheel_diameter(),
        poles,
        gear,
        settings.foc_motor_flux_linkage(),
        total_mass_kg,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::FloatOutBoyConfigImage;
    use crate::trail::TrailMode;
    use vesc_protocol::trail::LegacyTrailMigrationInput;
    use vescpkg_rs::{CustomEepromAddress, EepromWord, PersistedLoadOutcome};

    fn migrate_trail_config_from_legacy_image(image: &FloatOutBoyConfigImage) -> TrailConfigV1 {
        let balance = image.balance();
        TrailConfigV1::migrate_from_legacy(LegacyTrailMigrationInput {
            atr_strength_up: balance.atr_strength_up().value(),
            atr_strength_down: balance.atr_strength_down().value(),
            atr_angle_limit_deg: balance.atr_angle_limit().as_degrees(),
            torque_tilt_angle_limit_deg: balance.torque_tilt_angle_limit().as_degrees(),
            brake_tilt_strength: balance.brake_tilt_strength().value(),
            turn_tilt_strength: balance.turn_tilt_strength().value(),
        })
    }

    const LEGACY_EEPROM_LEN: usize = 320;

    #[test]
    fn companion_eeprom_round_trips_without_touching_legacy_words_0_to_80() {
        let firmware = vescpkg_rs::test_support::FirmwareTest::new();
        let effects = firmware.effects();

        // Populate legacy words 0..80 with a recognizable sentinel pattern.
        let legacy_sentinel = [0xA5_u8; LEGACY_EEPROM_LEN];
        assert!(
            firmware
                .eeprom()
                .write_bytes(effects, &legacy_sentinel)
                .is_ok()
        );

        let expected = TrailConfigV1 {
            mode: TrailMode::ObserverOnly,
            shadow_eval: true,
            calibration_id: 19,
            load_gain_deg_per_m_s2: 1.25,
            ..TrailConfigV1::DEFAULT
        };
        assert!(store_persisted_trail_config(effects, &expected));

        // Legacy region must remain byte-for-byte untouched.
        let mut legacy_after = [0_u8; LEGACY_EEPROM_LEN];
        assert!(
            firmware
                .eeprom()
                .read_bytes(effects, &mut legacy_after)
                .is_ok()
        );
        assert_eq!(legacy_after, legacy_sentinel);

        let loaded = load_persisted_trail_config(effects);
        assert_eq!(loaded.outcome(), PersistedLoadOutcome::Persisted);
        assert_eq!(*loaded.value(), expected);
    }

    #[test]
    fn missing_corrupt_or_torn_companion_eeprom_fails_closed_to_disabled() {
        let firmware = vescpkg_rs::test_support::FirmwareTest::new();
        let effects = firmware.effects();

        let empty = load_persisted_trail_config(effects);
        assert_eq!(
            empty.outcome(),
            PersistedLoadOutcome::DefaultAfterReadFailure
        );
        assert_eq!(empty.value().mode, TrailMode::Disabled);

        let enabled = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            ..TrailConfigV1::DEFAULT
        };
        assert!(store_persisted_trail_config(effects, &enabled));

        // Corrupt a payload word in companion storage (word 85).
        let corrupt_addr = CustomEepromAddress::from_index(TRAIL_EEPROM_START_WORD + 5).unwrap();
        assert!(
            firmware
                .eeprom()
                .write(effects, corrupt_addr, EepromWord::from_u32(0xDEAD_BEEF))
                .is_ok()
        );
        let corrupt = load_persisted_trail_config(effects);
        assert_eq!(
            corrupt.outcome(),
            PersistedLoadOutcome::DefaultAfterInvalidImage
        );
        assert_eq!(corrupt.value().mode, TrailMode::Disabled);

        // Torn write: fail after clearing magic word 80 (write index 1 fails payload write).
        assert!(store_persisted_trail_config(effects, &enabled));
        firmware.fail_eeprom_write_after(1);
        assert!(!store_persisted_trail_config(effects, &enabled));
        let torn = load_persisted_trail_config(effects);
        assert_eq!(
            torn.outcome(),
            PersistedLoadOutcome::DefaultAfterInvalidImage
        );
        assert_eq!(torn.value().mode, TrailMode::Disabled);
    }

    #[test]
    fn eligibility_gate_allows_only_normal_or_handtest_upright_without_reverse_stop() {
        let normal_upright = FloatOutBoyRideState::default();
        assert_eq!(
            trail_control_eligibility(normal_upright),
            TrailControlEligibility::Eligible
        );
        assert!(trail_control_eligibility(normal_upright).is_eligible());

        let handtest_upright = normal_upright.with_mode(FloatOutBoyMode::HandTest);
        assert!(trail_control_eligibility(handtest_upright).is_eligible());

        let flywheel = normal_upright.with_mode(FloatOutBoyMode::Flywheel);
        assert_eq!(
            trail_control_eligibility(flywheel),
            TrailControlEligibility::IneligibleMode(FloatOutBoyMode::Flywheel)
        );
        assert!(!trail_control_eligibility(flywheel).is_eligible());

        let darkride = normal_upright.with_darkride(FloatOutBoyDarkRideState::Active);
        assert_eq!(
            trail_control_eligibility(darkride),
            TrailControlEligibility::IneligibleDarkRide
        );

        let reverse_stop =
            normal_upright.with_setpoint_adjustment(FloatOutBoySetpointAdjustment::ReverseStop);
        assert_eq!(
            trail_control_eligibility(reverse_stop),
            TrailControlEligibility::IneligibleReverseStop
        );
    }

    #[test]
    fn migrate_from_legacy_image_produces_valid_fail_closed_defaults() {
        let image = FloatOutBoyConfigImage::default();
        let migrated = migrate_trail_config_from_legacy_image(&image);
        assert_eq!(migrated.mode, TrailMode::Disabled);
        assert!(!migrated.shadow_eval);
        assert!(migrated.validate().is_ok());
    }

    #[test]
    fn derive_ka_prior_from_params_matches_physics_for_hub_motor() {
        use vescpkg_rs::prelude::{
            Distance, FluxLinkage, FocMotorFluxLinkage, GearRatio, MotorPoleCount, WheelDiameter,
        };

        let wheel = WheelDiameter::new(Distance::from_meters(0.2921));
        let poles = MotorPoleCount::try_new(30).expect("valid poles");
        let gear = GearRatio::try_new(1.0).expect("valid ratio");
        let flux = FocMotorFluxLinkage::new(FluxLinkage::from_webers(0.027));
        let k_a = derive_ka_prior_from_params(wheel, poles, gear, flux, 100.0)
            .expect("valid derived prior");
        assert!((k_a.as_m_s2_per_a() - 0.041_595).abs() < 1e-5);

        let geared = GearRatio::try_new(2.5).expect("valid ratio");
        let k_a_geared = derive_ka_prior_from_params(wheel, poles, geared, flux, 100.0)
            .expect("valid geared prior");
        assert!((k_a_geared.as_m_s2_per_a() - 2.5 * k_a.as_m_s2_per_a()).abs() < 1e-5);
    }
}
