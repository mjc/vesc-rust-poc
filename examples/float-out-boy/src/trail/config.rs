//! Companion EEPROM persistence and runtime eligibility gate for Trail Feel Control.

use crate::protocol::{
    FloatOutBoyDarkRideState, FloatOutBoyMode, FloatOutBoyRideState, FloatOutBoySetpointAdjustment,
};
use float_out_boy_protocol::trail::{TRAIL_EEPROM_START_WORD, TrailConfigV1, TrailMode};
use vescpkg_rs::{EepromWordOffset, FirmwareEffects, PersistedValue, PropulsionGain};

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
/// Initializes fresh unwritten companion EEPROM (`DefaultAfterReadFailure`) to
/// [`TrailConfigV1::DEFAULT`] (`TrailMode::TrailFeel`, `gains_enable = true`), upgrades
/// valid legacy 37-word v2 images, and fails closed to [`TrailConfigV1::FAIL_CLOSED`]
/// (`TrailMode::Disabled`, `gains_enable = false`) on any corrupt or torn image
/// (`DefaultAfterInvalidImage`).
#[must_use]
pub fn load_persisted_trail_config(effects: &FirmwareEffects) -> PersistedValue<TrailConfigV1> {
    let start = EepromWordOffset::from_index(TRAIL_EEPROM_START_WORD);
    let mut v3 = effects
        .eeprom()
        .read_validated_at_or_default::<TrailConfigV1, { TrailConfigV1::BYTES }>(start, |image| {
            TrailConfigV1::decode(image).ok()
        });
    if v3.outcome() == vescpkg_rs::PersistedLoadOutcome::Persisted {
        return v3;
    }
    let mut v2 = effects
        .eeprom()
        .read_validated_at_or_default::<TrailConfigV1, { TrailConfigV1::BYTES_V2 }>(
            start,
            |image| TrailConfigV1::decode_eeprom(image).ok(),
        );
    if v2.outcome() == vescpkg_rs::PersistedLoadOutcome::Persisted {
        return v2;
    }
    if v3.outcome() == vescpkg_rs::PersistedLoadOutcome::DefaultAfterInvalidImage {
        *v3.value_mut() = TrailConfigV1::FAIL_CLOSED;
        return v3;
    }
    if v2.outcome() == vescpkg_rs::PersistedLoadOutcome::DefaultAfterInvalidImage {
        *v2.value_mut() = TrailConfigV1::FAIL_CLOSED;
        return v2;
    }
    // If word 80 exists even though neither a complete v3 nor v2 image could be read,
    // a first-ever signature-committed write was interrupted before 37 words existed.
    if effects.eeprom().read(start).is_some() {
        let mut partial = effects
            .eeprom()
            .read_validated_at_or_default::<TrailConfigV1, 4>(start, |_| None);
        *partial.value_mut() = TrailConfigV1::FAIL_CLOSED;
        return partial;
    }
    v3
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
        .write_signature_committed_image_at(start, &image)
        .is_ok()
}

/// Derive a physics-seeded propulsion gain prior `k_a` in `(m/s^2) / A` from typed motor/wheel params.
#[must_use]
pub fn derive_ka_prior_from_params(
    wheel_diameter: vescpkg_rs::prelude::Distance,
    motor_poles: vescpkg_rs::prelude::MotorPoleCount,
    gear_ratio: vescpkg_rs::prelude::GearRatio,
    flux_linkage: vescpkg_rs::prelude::FluxLinkage,
    total_mass_kg: f32,
) -> Option<PropulsionGain> {
    let k_t =
        crate::motor_torque::MotorTorqueConstant::try_from_foc_params(flux_linkage, motor_poles)?
            .with_gear_ratio(gear_ratio)?
            .as_newton_meters_per_amp();
    let wheel_diameter_m = wheel_diameter.as_meters();
    if !wheel_diameter_m.is_finite()
        || wheel_diameter_m <= 0.01
        || !total_mass_kg.is_finite()
        || total_mass_kg < 20.0
    {
        return None;
    }
    let k_a = k_t / (0.5 * wheel_diameter_m * total_mass_kg);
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
        .unwrap_or(vescpkg_rs::prelude::GearRatio::UNITY);
    derive_ka_prior_from_params(
        settings.wheel_diameter(),
        poles,
        gear,
        settings.foc_motor_flux_linkage(),
        total_mass_kg,
    )
}

/// Derive the longitudinal propulsion gain prior `k_a` in `(m/s^2) / A` from scalar chassis/motor geometry.
#[must_use]
pub fn derive_ka_prior(
    wheel_diameter_m: f32,
    motor_poles: u16,
    gear_ratio: f32,
    flux_linkage_wb: f32,
    total_mass_kg: f32,
) -> Option<PropulsionGain> {
    if motor_poles < 2
        || !wheel_diameter_m.is_finite()
        || wheel_diameter_m <= 0.01
        || !gear_ratio.is_finite()
        || gear_ratio <= 0.0
        || !flux_linkage_wb.is_finite()
        || flux_linkage_wb <= 0.001
        || !total_mass_kg.is_finite()
        || total_mass_kg < 20.0
    {
        return None;
    }
    let wheel_radius_m = 0.5 * wheel_diameter_m;
    let k_t = 1.5 * 0.5 * f32::from(motor_poles) * flux_linkage_wb * gear_ratio;
    let k_a = k_t / (wheel_radius_m * total_mass_kg);
    PropulsionGain::try_new(k_a)
}

/// Scalar subset of legacy Float Out Boy balance config mapped by [`migrate_from_legacy`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct LegacyTrailMigrationInput {
    /// Legacy ATR uphill strength (`PidScale`).
    pub atr_strength_up: f32,
    /// Legacy ATR downhill strength (`PidScale`).
    pub atr_strength_down: f32,
    /// Legacy ATR maximum tilt angle in degrees.
    pub atr_angle_limit_deg: f32,
    /// Legacy Torque Tilt maximum tilt angle in degrees.
    pub torque_tilt_angle_limit_deg: f32,
    /// Legacy Brake Tilt strength (`PidScale`).
    pub brake_tilt_strength: f32,
    /// Legacy Turn Tilt strength (`PidScale`).
    pub turn_tilt_strength: f32,
}

/// Conservatively map legacy ATR/TorqueTilt/BrakeTilt/TurnTilt settings onto a fail-closed
/// `TrailConfigV1` (`TrailMode::Disabled`, `shadow_eval = false`).
///
/// All derived parameters are clamped strictly inside [`TrailConfigV1::validate`] bounds.
#[must_use]
pub fn migrate_from_legacy(legacy: LegacyTrailMigrationInput) -> TrailConfigV1 {
    let safe = |value: f32| if value.is_finite() { value } else { 0.0 };
    let atr_up = safe(legacy.atr_strength_up).max(0.0);
    let atr_down = safe(legacy.atr_strength_down).max(0.0);
    let avg_atr = atr_up.midpoint(atr_down);
    let load_gain_deg_per_m_s2 = if avg_atr > 0.0 {
        (avg_atr * 0.85).clamp(0.2, 6.0)
    } else {
        TrailConfigV1::DEFAULT.load_gain_deg_per_m_s2
    };

    let atr_limit = safe(legacy.atr_angle_limit_deg).max(0.0);
    let tq_limit = safe(legacy.torque_tilt_angle_limit_deg).max(0.0);
    let max_legacy_limit = atr_limit.max(tq_limit);
    let theta_load_max_deg = if max_legacy_limit > 0.0 {
        max_legacy_limit.clamp(1.0, 12.0)
    } else {
        TrailConfigV1::DEFAULT.theta_load_max_deg
    };

    let brake_strength = safe(legacy.brake_tilt_strength).max(0.0);
    let theta_brake_max_deg = if brake_strength > 0.0 {
        (brake_strength * 0.6).clamp(0.0, 5.0)
    } else {
        TrailConfigV1::DEFAULT.theta_brake_max_deg
    };

    let turn_strength = safe(legacy.turn_tilt_strength).max(0.0);
    let turn_k_deg_per_g = if turn_strength > 0.0 {
        (turn_strength * 0.8).clamp(0.5, 10.0)
    } else {
        TrailConfigV1::DEFAULT.turn_k_deg_per_g
    };

    TrailConfigV1 {
        mode: TrailMode::Disabled,
        shadow_eval: false,
        gains_enable: false,
        load_gain_deg_per_m_s2,
        theta_load_max_deg,
        theta_brake_max_deg,
        turn_k_deg_per_g,
        ..TrailConfigV1::DEFAULT
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::FloatOutBoyConfigImage;
    use vescpkg_rs::{EepromWord, EepromWordOffset, PersistedLoadOutcome};

    fn migrate_trail_config_from_legacy_image(image: &FloatOutBoyConfigImage) -> TrailConfigV1 {
        let balance = image.balance();
        migrate_from_legacy(LegacyTrailMigrationInput {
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
    fn missing_corrupt_or_torn_companion_eeprom_falls_back_to_default() {
        let firmware = vescpkg_rs::test_support::FirmwareTest::new();
        let effects = firmware.effects();

        let empty = load_persisted_trail_config(effects);
        assert_eq!(
            empty.outcome(),
            PersistedLoadOutcome::DefaultAfterReadFailure
        );
        assert_eq!(*empty.value(), TrailConfigV1::DEFAULT);
        assert_eq!(empty.value().mode, TrailMode::TrailFeel);
        assert!(empty.value().gains_enable);

        let non_default = TrailConfigV1 {
            mode: TrailMode::Disabled,
            gains_enable: false,
            ..TrailConfigV1::DEFAULT
        };
        assert!(store_persisted_trail_config(effects, &non_default));

        // Corrupt a payload word in companion storage (word 85).
        let corrupt_addr = EepromWordOffset::from_index(TRAIL_EEPROM_START_WORD + 5);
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
        assert_eq!(*corrupt.value(), TrailConfigV1::FAIL_CLOSED);
        assert_eq!(corrupt.value().mode, TrailMode::Disabled);
        assert!(!corrupt.value().gains_enable);

        // Torn write: fail after clearing magic word 80 (write index 1 fails payload write).
        assert!(store_persisted_trail_config(effects, &non_default));
        firmware.fail_eeprom_write_after(1);
        assert!(!store_persisted_trail_config(effects, &non_default));
        let torn = load_persisted_trail_config(effects);
        assert_eq!(
            torn.outcome(),
            PersistedLoadOutcome::DefaultAfterInvalidImage
        );
        assert_eq!(*torn.value(), TrailConfigV1::FAIL_CLOSED);
        assert_eq!(torn.value().mode, TrailMode::Disabled);
        assert!(!torn.value().gains_enable);

        // Corrupt legacy 37-word v2 image (tail words 117..120 unwritten) must also fail closed.
        drop(firmware);
        let v2_fw = vescpkg_rs::test_support::FirmwareTest::new();
        let v2_effects = v2_fw.effects();
        let bad_v2 = [0xAA_u8; TrailConfigV1::BYTES_V2];
        assert!(
            v2_fw
                .eeprom()
                .write_bytes_at(
                    v2_effects,
                    EepromWordOffset::from_index(TRAIL_EEPROM_START_WORD),
                    &bad_v2,
                )
                .is_ok()
        );
        let corrupt_v2 = load_persisted_trail_config(v2_effects);
        assert_eq!(
            corrupt_v2.outcome(),
            PersistedLoadOutcome::DefaultAfterInvalidImage
        );
        assert_eq!(*corrupt_v2.value(), TrailConfigV1::FAIL_CLOSED);
        assert_eq!(corrupt_v2.value().mode, TrailMode::Disabled);
        assert!(!corrupt_v2.value().gains_enable);

        // First-ever torn write: empty EEPROM, write clears signature word 80 then fails
        // before 37 words exist. Must fail closed instead of booting into TrailFeel DEFAULT.
        drop(v2_fw);
        let first_torn_fw = vescpkg_rs::test_support::FirmwareTest::new();
        let first_torn_effects = first_torn_fw.effects();
        first_torn_fw.fail_eeprom_write_after(1);
        assert!(!store_persisted_trail_config(
            first_torn_effects,
            &non_default
        ));
        let first_torn = load_persisted_trail_config(first_torn_effects);
        assert_eq!(
            first_torn.outcome(),
            PersistedLoadOutcome::DefaultAfterInvalidImage
        );
        assert_eq!(*first_torn.value(), TrailConfigV1::FAIL_CLOSED);
        assert_eq!(first_torn.value().mode, TrailMode::Disabled);
        assert!(!first_torn.value().gains_enable);
    }

    #[test]
    fn legacy_v2_37_word_eeprom_upgrades_when_v3_tail_words_are_unwritten() {
        let firmware = vescpkg_rs::test_support::FirmwareTest::new();
        let effects = firmware.effects();

        let original = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            shadow_eval: true,
            gains_enable: true,
            mass_kg: 80.3,
            load_gain_deg_per_m_s2: 0.8,
            theta_load_max_deg: 3.0,
            ..TrailConfigV1::DEFAULT
        };
        let v3_bytes = original.encode();
        let mut v2_bytes = [0_u8; TrailConfigV1::BYTES_V2];
        v2_bytes[..144].copy_from_slice(&v3_bytes[..144]);
        v2_bytes[4..6].copy_from_slice(&TrailConfigV1::VERSION_V2.to_le_bytes());
        let v2_crc = float_out_boy_protocol::trail::crc32_ieee(&v2_bytes[..144]);
        v2_bytes[144..148].copy_from_slice(&v2_crc.to_le_bytes());

        // Write ONLY the 37 v2 words (80..117), leaving v3 words 117..120 unwritten like STM32!
        let start = EepromWordOffset::from_index(TRAIL_EEPROM_START_WORD);
        assert!(
            effects
                .eeprom()
                .write_signature_committed_image_at(start, &v2_bytes)
                .is_ok()
        );

        let loaded = load_persisted_trail_config(effects);
        assert_eq!(loaded.outcome(), PersistedLoadOutcome::Persisted);
        assert_eq!(*loaded.value(), original);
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
        use vescpkg_rs::prelude::{Distance, FluxLinkage, GearRatio, MotorPoleCount};

        let wheel = Distance::from_meters(0.2921);
        let poles = MotorPoleCount::try_new(30).expect("valid poles");
        let gear = GearRatio::try_new(1.0).expect("valid ratio");
        let flux = FluxLinkage::from_webers(0.027);
        let k_a = derive_ka_prior_from_params(wheel, poles, gear, flux, 100.0)
            .expect("valid derived prior");
        assert!((k_a.as_m_s2_per_a() - 0.041_595).abs() < 1e-5);

        let geared = GearRatio::try_new(2.5).expect("valid ratio");
        let k_a_geared = derive_ka_prior_from_params(wheel, poles, geared, flux, 100.0)
            .expect("valid geared prior");
        assert!((k_a_geared.as_m_s2_per_a() - 2.5 * k_a.as_m_s2_per_a()).abs() < 1e-5);
    }

    #[test]
    fn migrate_from_legacy_maps_bounds_and_keeps_fail_closed_mode() {
        let migrated = migrate_from_legacy(LegacyTrailMigrationInput {
            atr_strength_up: 1.4,
            atr_strength_down: 1.0,
            atr_angle_limit_deg: 6.5,
            torque_tilt_angle_limit_deg: 4.0,
            brake_tilt_strength: 2.0,
            turn_tilt_strength: 5.0,
        });
        assert_eq!(migrated.mode, TrailMode::Disabled);
        assert!(!migrated.shadow_eval);
        assert!(!migrated.gains_enable);
        assert!(migrated.validate().is_ok());
        assert!((migrated.load_gain_deg_per_m_s2 - 1.02).abs() < 1e-4);
        assert!((migrated.theta_load_max_deg - 6.5).abs() < 1e-4);
        assert!((migrated.theta_brake_max_deg - 1.2).abs() < 1e-4);
        assert!((migrated.turn_k_deg_per_g - 4.0).abs() < 1e-4);

        let extreme = migrate_from_legacy(LegacyTrailMigrationInput {
            atr_strength_up: 100.0,
            atr_strength_down: f32::NAN,
            atr_angle_limit_deg: 45.0,
            torque_tilt_angle_limit_deg: 0.0,
            brake_tilt_strength: 50.0,
            turn_tilt_strength: f32::INFINITY,
        });
        assert_eq!(extreme.mode, TrailMode::Disabled);
        assert!(extreme.validate().is_ok());
        assert!((extreme.theta_load_max_deg - 12.0).abs() < 1e-4);
        assert!((extreme.theta_brake_max_deg - 5.0).abs() < 1e-4);
    }

    #[test]
    fn derive_ka_prior_matches_hub_motor_physics_and_rejects_invalid_inputs() {
        let prior = derive_ka_prior(0.2921, 30, 1.0, 0.027, 100.0).expect("valid prior");
        assert!((prior.as_m_s2_per_a() - 0.041_595).abs() < 1e-5);
        let geared = derive_ka_prior(0.2921, 30, 2.0, 0.027, 100.0).expect("valid geared");
        assert!((geared.as_m_s2_per_a() - 2.0 * prior.as_m_s2_per_a()).abs() < 1e-5);
        assert!(derive_ka_prior(0.2921, 0, 1.0, 0.027, 100.0).is_none());
        assert!(derive_ka_prior(0.2921, 30, 1.0, 0.0005, 100.0).is_none());
        assert!(derive_ka_prior(0.0, 30, 1.0, 0.027, 100.0).is_none());
        assert!(derive_ka_prior(0.2921, 30, 0.0, 0.027, 100.0).is_none());
        assert!(derive_ka_prior(0.2921, 30, 1.0, 0.027, f32::NAN).is_none());
    }
}
