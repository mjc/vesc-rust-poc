//! Companion EEPROM persistence and runtime eligibility gate for Trail Feel Control.

use crate::protocol::{
    FloatOutBoyDarkRideState, FloatOutBoyMode, FloatOutBoyRideState, FloatOutBoySetpointAdjustment,
};
use float_out_boy_protocol::trail::{TRAIL_EEPROM_START_WORD, TrailConfigV1};
use vescpkg_rs::{EepromWordOffset, FirmwareEffects, PersistedValue, PropulsionGain};

/// Result of checking whether Trail Feel observer/compensation may engage for the current ride state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrailControlEligibility {
    /// Ride mode is `Normal` or `HandTest`, orientation is `Upright`, and `ReverseStop` is inactive.
    Eligible,
    /// Excluded ride mode.
    IneligibleMode(FloatOutBoyMode),
    /// Excluded because the board is inverted (`DarkRide::Active`).
    IneligibleDarkRide,
    /// Excluded while `ReverseStop` setpoint ramp is active.
    IneligibleReverseStop,
}

/// Independent mode, orientation, and reverse-stop predicates shared with telemetry gates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TrailControlGatePredicates {
    /// Mode allows Trail Feel control.
    pub mode_eligible: bool,
    /// Board orientation is upright.
    pub upright: bool,
    /// Reverse stop is not active.
    pub reverse_stop_clear: bool,
}

/// Return the independent runtime predicates used by both control and telemetry.
#[must_use]
pub const fn trail_control_gate_predicates(
    ride_state: FloatOutBoyRideState,
) -> TrailControlGatePredicates {
    TrailControlGatePredicates {
        mode_eligible: matches!(
            ride_state.mode(),
            FloatOutBoyMode::Normal | FloatOutBoyMode::HandTest
        ),
        upright: matches!(ride_state.darkride(), FloatOutBoyDarkRideState::Upright),
        reverse_stop_clear: !matches!(
            ride_state.setpoint_adjustment(),
            FloatOutBoySetpointAdjustment::ReverseStop
        ),
    }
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
    let gates = trail_control_gate_predicates(ride_state);
    if !gates.mode_eligible {
        return TrailControlEligibility::IneligibleMode(ride_state.mode());
    }
    if !gates.upright {
        return TrailControlEligibility::IneligibleDarkRide;
    }
    if !gates.reverse_stop_clear {
        return TrailControlEligibility::IneligibleReverseStop;
    }
    TrailControlEligibility::Eligible
}

/// Read and validate `TrailConfigV1` from companion EEPROM words `80..`.
///
/// Initializes fresh unwritten companion EEPROM (`DefaultAfterReadFailure`) to
/// [`TrailConfigV1::DEFAULT`] (`gains_enable = true`),
/// migrates pre-removal v3 EEPROM images carrying retired modes or the retired
/// shadow flag via [`TrailConfigV1::decode_persisted`], and fails closed to
/// [`TrailConfigV1::FAIL_CLOSED`] (`gains_enable = false`, neutral zeroed terrain gains) on any corrupt or torn image (`DefaultAfterInvalidImage`).
#[must_use]
pub fn load_persisted_trail_config(effects: &FirmwareEffects) -> PersistedValue<TrailConfigV1> {
    let start = EepromWordOffset::from_index(TRAIL_EEPROM_START_WORD);
    let mut loaded = effects
        .eeprom()
        .read_validated_at_or_default::<TrailConfigV1, { TrailConfigV1::BYTES }>(start, |image| {
            TrailConfigV1::decode_persisted(image).ok()
        });
    if loaded.outcome() == vescpkg_rs::PersistedLoadOutcome::Persisted {
        return loaded;
    }
    if loaded.outcome() == vescpkg_rs::PersistedLoadOutcome::DefaultAfterInvalidImage {
        *loaded.value_mut() = TrailConfigV1::FAIL_CLOSED;
        return loaded;
    }
    // If word 80 exists even though a complete v3 image could not be read,
    // a write was interrupted or an older shorter image sits in EEPROM.
    if effects.eeprom().read(start).is_some() {
        let mut partial = effects
            .eeprom()
            .read_validated_at_or_default::<TrailConfigV1, 4>(start, |_| None);
        *partial.value_mut() = TrailConfigV1::FAIL_CLOSED;
        return partial;
    }
    loaded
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
    motor_poles: vescpkg_rs::MotorPoleCount,
    gear_ratio: vescpkg_rs::GearRatio,
    flux_linkage: vescpkg_rs::FluxLinkage,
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
        .unwrap_or(vescpkg_rs::GearRatio::UNITY);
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

#[cfg(test)]
mod tests {
    use super::*;
    use vescpkg_rs::{EepromWord, EepromWordOffset, PersistedLoadOutcome};

    const LEGACY_EEPROM_LEN: usize = 320;

    #[test]
    fn companion_eeprom_round_trips_without_touching_legacy_words_0_to_80() {
        let firmware = vescpkg_rs::test_support::FirmwareTest::new();
        let effects = firmware.effects();

        // Populate legacy words 0..80 with a recognizable sentinel pattern.
        let legacy_sentinel = [0xA5_u8; LEGACY_EEPROM_LEN];
        assert!(effects.eeprom().write_bytes(&legacy_sentinel).is_ok());

        let expected = TrailConfigV1 {
            calibration_id: 19,
            load_gain_up_deg_per_m_s2: 1.25,
            load_bump_gain_deg_per_m_s2: 0.5,
            ..TrailConfigV1::DEFAULT
        };
        assert!(store_persisted_trail_config(effects, &expected));

        // Legacy region must remain byte-for-byte untouched.
        let mut legacy_after = [0_u8; LEGACY_EEPROM_LEN];
        assert!(effects.eeprom().read_bytes(&mut legacy_after).is_ok());
        assert_eq!(legacy_after, legacy_sentinel);

        let loaded = load_persisted_trail_config(effects);
        assert_eq!(loaded.outcome(), PersistedLoadOutcome::Persisted);
        assert_eq!(*loaded.value(), expected);
    }

    #[test]
    fn missing_and_corrupt_companion_eeprom_handle_defaults_and_fail_closed() {
        let firmware = vescpkg_rs::test_support::FirmwareTest::new();
        let effects = firmware.effects();

        let empty = load_persisted_trail_config(effects);
        assert_eq!(
            empty.outcome(),
            PersistedLoadOutcome::DefaultAfterReadFailure
        );
        assert_eq!(*empty.value(), TrailConfigV1::DEFAULT);
        assert!(empty.value().gains_enable);

        let non_default = TrailConfigV1 {
            gains_enable: false,
            ..TrailConfigV1::DEFAULT
        };
        assert!(store_persisted_trail_config(effects, &non_default));

        // Corrupt payload word 85 -> must fail closed.
        let corrupt_addr = EepromWordOffset::from_index(TRAIL_EEPROM_START_WORD + 5);
        assert!(
            effects
                .eeprom()
                .write(corrupt_addr, EepromWord::from_u32(0xDEAD_BEEF))
                .is_ok()
        );
        let corrupt = load_persisted_trail_config(effects);
        assert_eq!(
            corrupt.outcome(),
            PersistedLoadOutcome::DefaultAfterInvalidImage
        );
        assert_eq!(*corrupt.value(), TrailConfigV1::FAIL_CLOSED);
        assert!(!corrupt.value().gains_enable);
        assert_f32_eq!(corrupt.value().load_gain_up_deg_per_m_s2, 0.0);

        // Pre-PR #109 v3 images with shadow bit 0x01 or retired mode 0/1 migrate cleanly.
        let calibrated = TrailConfigV1 {
            mass_kg: 95.0,
            calibration_id: 99,
            ..TrailConfigV1::DEFAULT
        };
        let mut legacy_shadow = calibrated.encode();
        legacy_shadow[7] |= 0x01;
        let shadow_crc =
            float_out_boy_protocol::trail::crc32_ieee(&legacy_shadow[..TrailConfigV1::BYTES - 4]);
        legacy_shadow[TrailConfigV1::BYTES - 4..].copy_from_slice(&shadow_crc.to_le_bytes());
        assert!(
            effects
                .eeprom()
                .write_signature_committed_image_at(
                    EepromWordOffset::from_index(TRAIL_EEPROM_START_WORD),
                    &legacy_shadow,
                )
                .is_ok()
        );
        let migrated_shadow = load_persisted_trail_config(effects);
        assert_eq!(migrated_shadow.outcome(), PersistedLoadOutcome::Persisted);
        assert_eq!(*migrated_shadow.value(), calibrated);
    }

    #[test]
    fn torn_and_shorter_old_companion_eeprom_images_fail_closed() {
        let firmware = vescpkg_rs::test_support::FirmwareTest::new();
        let effects = firmware.effects();
        let non_default = TrailConfigV1 {
            gains_enable: false,
            ..TrailConfigV1::DEFAULT
        };
        assert!(store_persisted_trail_config(effects, &non_default));
        firmware.fail_eeprom_write_after(1);
        assert!(!store_persisted_trail_config(effects, &non_default));
        let torn = load_persisted_trail_config(effects);
        assert_eq!(
            torn.outcome(),
            PersistedLoadOutcome::DefaultAfterInvalidImage
        );
        assert_eq!(*torn.value(), TrailConfigV1::FAIL_CLOSED);

        // Shorter old 160-byte image at word 80 with unwritten tail words must fail closed.
        drop(firmware);
        let old_fw = vescpkg_rs::test_support::FirmwareTest::new();
        let old_effects = old_fw.effects();
        let old_160 = [0xAA_u8; 160];
        assert!(
            old_effects
                .eeprom()
                .write_bytes_at(
                    EepromWordOffset::from_index(TRAIL_EEPROM_START_WORD),
                    &old_160,
                )
                .is_ok()
        );
        let old_loaded = load_persisted_trail_config(old_effects);
        assert_eq!(
            old_loaded.outcome(),
            PersistedLoadOutcome::DefaultAfterInvalidImage
        );
        assert_eq!(*old_loaded.value(), TrailConfigV1::FAIL_CLOSED);

        // First-ever torn write on empty EEPROM clears word 80 and fails -> must fail closed.
        drop(old_fw);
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
    fn derive_ka_prior_from_params_matches_physics_for_hub_motor() {
        use vescpkg_rs::prelude::Distance;
        use vescpkg_rs::{FluxLinkage, GearRatio, MotorPoleCount};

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
