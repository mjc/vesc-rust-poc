//! Validated board-sport ride presets for [`TrailConfigV1`].

use crate::trail::TrailConfigV1;

/// Board-sport ride presets that tune terrain shaping, gain scheduling, feedforward,
/// braking tilt, carve tilt, and drop/spinup guards while preserving hardware calibration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrailRidePreset {
    /// Baseline neutral Trail Feel tuning matching [`TrailConfigV1::DEFAULT`].
    Balanced,
    /// Snowboard / Powder: surfy, buoyant hill & carve lift with slow release.
    Snowboard,
    /// Skateboard / Street: flat-deck, locked-in, snappy drops and fast release.
    Skateboard,
    /// Longboard / Carve: planted high-speed tracking with sweeping carve lift.
    Longboard,
    /// Trail / Technical: aggressive hill/bump shaping, traction control, and drop guards.
    Trail,
}

const SNOWBOARD_TEMPLATE: TrailConfigV1 = TrailConfigV1 {
    gains_enable: true,
    unloaded_spinup_cap_enable: false,
    airborne_iq_cap_enable: false,
    slip_tc_enable: false,
    observer_tau_s: 0.12,
    load_gain_up_deg_per_m_s2: 1.5,
    load_gain_down_deg_per_m_s2: 0.7,
    load_bump_gain_deg_per_m_s2: 0.6,
    load_deadband_m_s2: 0.30,
    theta_load_max_up_deg: 5.5,
    theta_load_max_down_deg: 3.0,
    theta_load_rate_deg_per_s: 16.0,
    theta_load_release_rate_deg_per_s: 8.0,
    theta_load_reversal_boost: 1.5,
    load_speed_boost: 0.15,
    load_steep_ramp: 0.20,
    ff_load_gain: 0.05,
    ff_hit_gain: 0.20,
    theta_brake_max_deg: 1.8,
    brake_i_deadband_a: 2.5,
    brake_i_ref_a: 25.0,
    brake_k_descent: 0.45,
    brake_descent_floor: 0.25,
    turn_k_deg_per_g: 6.5,
    turn_c_max_g: 0.9,
    turn_atten_up: 0.30,
    turn_atten_down: 0.15,
    turn_ff_derate_gain: 0.5,
    gain_sched_delta_p: 0.12,
    gain_sched_delta_r: 0.10,
    gain_sched_delta_i: 0.10,
    gain_sched_tau_s: 0.45,
    ..TrailConfigV1::DEFAULT
};

const SKATEBOARD_TEMPLATE: TrailConfigV1 = TrailConfigV1 {
    gains_enable: true,
    unloaded_spinup_cap_enable: true,
    airborne_iq_cap_enable: true,
    slip_tc_enable: false,
    observer_tau_s: 0.08,
    load_gain_up_deg_per_m_s2: 1.1,
    load_gain_down_deg_per_m_s2: 0.4,
    load_bump_gain_deg_per_m_s2: 0.7,
    load_deadband_m_s2: 0.20,
    theta_load_max_up_deg: 4.0,
    theta_load_max_down_deg: 2.0,
    theta_load_rate_deg_per_s: 24.0,
    theta_load_release_rate_deg_per_s: 28.0,
    theta_load_reversal_boost: 1.8,
    load_speed_boost: 0.0,
    load_steep_ramp: 0.10,
    ff_load_gain: 0.0,
    ff_hit_gain: 0.35,
    theta_brake_max_deg: 0.15,
    brake_i_deadband_a: 5.0,
    brake_i_ref_a: 35.0,
    brake_k_descent: 0.5,
    brake_descent_floor: 0.2,
    turn_k_deg_per_g: 1.0,
    turn_c_max_g: 0.6,
    turn_atten_up: 0.5,
    turn_atten_down: 0.4,
    turn_ff_derate_gain: 0.7,
    gain_sched_delta_p: 0.30,
    gain_sched_delta_r: 0.25,
    gain_sched_delta_i: 0.20,
    gain_sched_tau_s: 0.20,
    ..TrailConfigV1::DEFAULT
};

const LONGBOARD_TEMPLATE: TrailConfigV1 = TrailConfigV1 {
    gains_enable: true,
    unloaded_spinup_cap_enable: false,
    airborne_iq_cap_enable: false,
    slip_tc_enable: false,
    observer_tau_s: 0.14,
    load_gain_up_deg_per_m_s2: 1.2,
    load_gain_down_deg_per_m_s2: 0.75,
    load_bump_gain_deg_per_m_s2: 0.35,
    load_deadband_m_s2: 0.40,
    theta_load_max_up_deg: 4.5,
    theta_load_max_down_deg: 3.5,
    theta_load_rate_deg_per_s: 14.0,
    theta_load_release_rate_deg_per_s: 14.0,
    theta_load_reversal_boost: 1.4,
    load_speed_boost: 0.35,
    load_steep_ramp: 0.15,
    ff_load_gain: 0.08,
    ff_hit_gain: 0.18,
    theta_brake_max_deg: 0.8,
    brake_i_deadband_a: 3.5,
    brake_i_ref_a: 32.0,
    brake_k_descent: 0.4,
    brake_descent_floor: 0.3,
    turn_k_deg_per_g: 5.0,
    turn_c_max_g: 0.9,
    turn_atten_up: 0.35,
    turn_atten_down: 0.20,
    turn_ff_derate_gain: 0.6,
    gain_sched_delta_p: 0.40,
    gain_sched_delta_r: 0.35,
    gain_sched_delta_i: 0.25,
    gain_sched_tau_s: 0.25,
    ..TrailConfigV1::DEFAULT
};

const TRAIL_TEMPLATE: TrailConfigV1 = TrailConfigV1 {
    gains_enable: true,
    unloaded_spinup_cap_enable: true,
    airborne_iq_cap_enable: true,
    slip_tc_enable: true,
    observer_tau_s: 0.08,
    load_gain_up_deg_per_m_s2: 1.8,
    load_gain_down_deg_per_m_s2: 0.5,
    load_bump_gain_deg_per_m_s2: 0.8,
    load_deadband_m_s2: 0.30,
    theta_load_max_up_deg: 7.0,
    theta_load_max_down_deg: 3.5,
    theta_load_rate_deg_per_s: 26.0,
    theta_load_release_rate_deg_per_s: 14.0,
    theta_load_reversal_boost: 2.0,
    load_speed_boost: 0.30,
    load_steep_ramp: 0.35,
    ff_load_gain: 0.18,
    ff_hit_gain: 0.32,
    theta_brake_max_deg: 0.6,
    brake_i_deadband_a: 3.0,
    brake_i_ref_a: 30.0,
    brake_k_descent: 0.5,
    brake_descent_floor: 0.20,
    turn_k_deg_per_g: 3.5,
    turn_c_max_g: 0.8,
    turn_atten_up: 0.50,
    turn_atten_down: 0.25,
    turn_ff_derate_gain: 0.8,
    gain_sched_delta_p: 0.35,
    gain_sched_delta_r: 0.30,
    gain_sched_delta_i: 0.25,
    gain_sched_tau_s: 0.25,
    slip_tc_threshold_m_s2: 0.9,
    slip_tc_derate_max: 0.5,
    ..TrailConfigV1::DEFAULT
};

impl TrailRidePreset {
    /// All supported ride presets in UI/CLI display order.
    pub const ALL: [Self; 5] = [
        Self::Balanced,
        Self::Snowboard,
        Self::Skateboard,
        Self::Longboard,
        Self::Trail,
    ];

    /// Return the canonical lowercase preset identifier.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Balanced => "balanced",
            Self::Snowboard => "snowboard",
            Self::Skateboard => "skateboard",
            Self::Longboard => "longboard",
            Self::Trail => "trail",
        }
    }

    /// Parse a preset name case-insensitively (`"balanced"`, `"snowboard"`, `"skateboard"`,
    /// `"longboard"`, `"trail"`).
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        let trimmed = name.trim();
        Self::ALL
            .into_iter()
            .find(|preset| preset.name().eq_ignore_ascii_case(trimmed))
    }

    /// Apply this preset's ride-feel parameters onto `base`, preserving hardware/rider
    /// calibration and session fields.
    #[must_use]
    pub const fn apply_to(&self, base: TrailConfigV1) -> TrailConfigV1 {
        let ride = self.ride_template();
        TrailConfigV1 {
            mode: base.mode,
            shadow_eval: base.shadow_eval,
            early_hv_pushback_enable: base.early_hv_pushback_enable,
            aided_ahrs_enable: base.aided_ahrs_enable,
            auto_calibrate_ka_enable: base.auto_calibrate_ka_enable,
            calibration_id: base.calibration_id,
            wheel_radius_m: base.wheel_radius_m,
            mass_kg: base.mass_kg,
            torque_constant_nm_per_a: base.torque_constant_nm_per_a,
            rolling_resistance_accel_m_s2: base.rolling_resistance_accel_m_s2,
            aero_drag_coeff_n_per_mps2: base.aero_drag_coeff_n_per_mps2,
            r_pack_default_ohm: base.r_pack_default_ohm,
            hv_margin_v: base.hv_margin_v,
            aided_ahrs_strength: base.aided_ahrs_strength,
            ..ride
        }
    }

    /// Detect which preset matches `config`'s ride-feel parameters, or `None` if customized.
    #[must_use]
    pub fn detect(config: &TrailConfigV1) -> Option<Self> {
        Self::ALL
            .into_iter()
            .find(|preset| *config == preset.apply_to(*config))
    }

    const fn ride_template(self) -> TrailConfigV1 {
        match self {
            Self::Balanced => TrailConfigV1::DEFAULT,
            Self::Snowboard => SNOWBOARD_TEMPLATE,
            Self::Skateboard => SKATEBOARD_TEMPLATE,
            Self::Longboard => LONGBOARD_TEMPLATE,
            Self::Trail => TRAIL_TEMPLATE,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trail::TrailMode;

    #[test]
    fn all_presets_validate_round_trip_and_detect_cleanly() {
        let base = TrailConfigV1 {
            mode: TrailMode::ObserverOnly,
            shadow_eval: true,
            early_hv_pushback_enable: true,
            aided_ahrs_enable: true,
            auto_calibrate_ka_enable: true,
            calibration_id: 42,
            wheel_radius_m: 0.145,
            mass_kg: 93.0,
            torque_constant_nm_per_a: 0.58,
            rolling_resistance_accel_m_s2: 0.21,
            aero_drag_coeff_n_per_mps2: 0.12,
            r_pack_default_ohm: 0.22,
            hv_margin_v: 2.5,
            aided_ahrs_strength: 0.75,
            ..TrailConfigV1::DEFAULT
        };

        for preset in TrailRidePreset::ALL {
            assert_eq!(TrailRidePreset::from_name(preset.name()), Some(preset));
            let applied = preset.apply_to(base);
            assert!(
                applied.validate().is_ok(),
                "preset {} failed validation",
                preset.name()
            );
            let encoded = applied.encode();
            let decoded = TrailConfigV1::decode(&encoded).expect("round-trip preset decode");
            assert_eq!(decoded, applied);
            assert_eq!(TrailRidePreset::detect(&decoded), Some(preset));

            // Calibration & session fields must be preserved verbatim.
            assert_eq!(applied.mode, base.mode);
            assert_eq!(applied.shadow_eval, base.shadow_eval);
            assert_eq!(applied.calibration_id, base.calibration_id);
            assert_eq!(
                applied.wheel_radius_m.to_bits(),
                base.wheel_radius_m.to_bits()
            );
            assert_eq!(applied.mass_kg.to_bits(), base.mass_kg.to_bits());
            assert_eq!(
                applied.torque_constant_nm_per_a.to_bits(),
                base.torque_constant_nm_per_a.to_bits()
            );
            assert_eq!(
                applied.early_hv_pushback_enable,
                base.early_hv_pushback_enable
            );
            assert_eq!(applied.aided_ahrs_enable, base.aided_ahrs_enable);
            assert_eq!(
                applied.auto_calibrate_ka_enable,
                base.auto_calibrate_ka_enable
            );
            assert_eq!(
                applied.aided_ahrs_strength.to_bits(),
                base.aided_ahrs_strength.to_bits()
            );
        }
    }

    #[test]
    fn modifying_preset_owned_knob_yields_custom_while_calibration_changes_preserve_detect() {
        let base = TrailConfigV1::DEFAULT;
        for preset in TrailRidePreset::ALL {
            let mut calibrated = preset.apply_to(base);
            calibrated.mode = TrailMode::Disabled;
            calibrated.mass_kg = 110.0;
            calibrated.wheel_radius_m = 0.14;
            calibrated.torque_constant_nm_per_a = 0.52;
            calibrated.calibration_id = 999;
            assert_eq!(TrailRidePreset::detect(&calibrated), Some(preset));

            let mut modified_gain = preset.apply_to(base);
            modified_gain.load_gain_up_deg_per_m_s2 += 0.05;
            assert_eq!(TrailRidePreset::detect(&modified_gain), None);

            let mut modified_bump = preset.apply_to(base);
            modified_bump.load_bump_gain_deg_per_m_s2 += 0.1;
            assert_eq!(TrailRidePreset::detect(&modified_bump), None);

            let mut modified_flag = preset.apply_to(base);
            modified_flag.gains_enable = !modified_flag.gains_enable;
            assert_eq!(TrailRidePreset::detect(&modified_flag), None);
        }
        assert_eq!(
            TrailRidePreset::from_name("SNOWBOARD"),
            Some(TrailRidePreset::Snowboard)
        );
        assert_eq!(TrailRidePreset::from_name("unknown"), None);
    }
}
