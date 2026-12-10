use std::process::ExitCode;

use crate::cli::FobTrailConfigArgs;
use crate::deploy;

impl FobTrailConfigArgs {
    const fn has_mutations(&self) -> bool {
        self.reset_defaults
            || self.seed_ka_prior
            || self.preset.is_some()
            || self.mode.is_some()
            || self.shadow_eval.is_some()
            || self.gains_enable.is_some()
            || self.unloaded_spinup_cap.is_some()
            || self.airborne_iq_cap.is_some()
            || self.early_hv_pushback.is_some()
            || self.aided_ahrs.is_some()
            || self.aided_ahrs_strength.is_some()
            || self.slip_tc.is_some()
            || self.slip_tc_threshold.is_some()
            || self.slip_tc_derate.is_some()
            || self.auto_calibrate_ka.is_some()
            || self.hv_margin_v.is_some()
            || self.ff_load_gain.is_some()
            || self.ff_hit_gain.is_some()
            || self.calibration_id.is_some()
            || self.wheel_radius_m.is_some()
            || self.mass_kg.is_some()
            || self.torque_constant.is_some()
            || self.a_rr.is_some()
            || self.aero_drag.is_some()
            || self.tau_s.is_some()
            || self.load_gain_up.is_some()
            || self.load_gain_down.is_some()
            || self.load_bump_gain.is_some()
            || self.k_v.is_some()
            || self.deadband.is_some()
            || self.theta_load_max_up.is_some()
            || self.theta_load_max_down.is_some()
            || self.rate_deg_s.is_some()
            || self.release_rate_deg_s.is_some()
            || self.theta_load_reversal_boost.is_some()
            || self.load_speed_boost.is_some()
            || self.load_steep_ramp.is_some()
            || self.min_speed_m_s.is_some()
    }
}

struct CliMotorWheelGeometry {
    wheel_radius: float_out_boy_protocol::trail::WheelRadius,
    torque_constant: float_out_boy_protocol::trail::TorqueConstant,
}

fn derive_cli_motor_wheel_geometry(
    wheel_diameter_m: f32,
    motor_poles: u16,
    gear_ratio: f32,
    flux_linkage_wb: f32,
    total_mass_kg: f32,
) -> Option<CliMotorWheelGeometry> {
    let wheel_radius = float_out_boy_protocol::trail::WheelRadius::try_new(0.5 * wheel_diameter_m)?;
    if motor_poles < 2
        || !gear_ratio.is_finite()
        || gear_ratio <= 0.0
        || !flux_linkage_wb.is_finite()
        || flux_linkage_wb <= 0.001
        || !total_mass_kg.is_finite()
        || total_mass_kg < 20.0
    {
        return None;
    }
    let torque_constant = float_out_boy_protocol::trail::TorqueConstant::try_new(
        1.5 * 0.5 * f32::from(motor_poles) * flux_linkage_wb * gear_ratio,
    )?;
    let _ka_prior = vescpkg_rs_units::PropulsionGain::try_new(
        torque_constant.as_nm_per_a() / (wheel_radius.as_meters() * total_mass_kg),
    )?;
    Some(CliMotorWheelGeometry {
        wheel_radius,
        torque_constant,
    })
}

fn apply_trail_config_patch(
    current: float_out_boy_protocol::trail::TrailConfigV1,
    args: &FobTrailConfigArgs,
) -> Result<float_out_boy_protocol::trail::TrailConfigV1, String> {
    let mut next = if args.reset_defaults {
        float_out_boy_protocol::trail::TrailConfigV1::DEFAULT
    } else {
        current
    };
    if let Some(preset) = args.preset {
        let preset: float_out_boy_protocol::trail_presets::TrailRidePreset = preset.into();
        next = preset.apply_to(next);
    }
    if let Some(mode) = args.mode {
        next.mode = mode.into();
    }
    if let Some(shadow_eval) = args.shadow_eval {
        next.shadow_eval = shadow_eval;
    }
    if let Some(gains_enable) = args.gains_enable {
        next.gains_enable = gains_enable;
    }
    if let Some(enable) = args.unloaded_spinup_cap {
        next.unloaded_spinup_cap_enable = enable;
    }
    if let Some(enable) = args.airborne_iq_cap {
        next.airborne_iq_cap_enable = enable;
    }
    if let Some(enable) = args.early_hv_pushback {
        next.early_hv_pushback_enable = enable;
    }
    if let Some(enable) = args.aided_ahrs {
        next.aided_ahrs_enable = enable;
    }
    if let Some(v) = args.aided_ahrs_strength {
        next.aided_ahrs_strength = v;
    }
    if let Some(enable) = args.slip_tc {
        next.slip_tc_enable = enable;
    }
    if let Some(v) = args.slip_tc_threshold {
        next.slip_tc_threshold_m_s2 = v;
    }
    if let Some(v) = args.slip_tc_derate {
        next.slip_tc_derate_max = v;
    }
    if let Some(enable) = args.auto_calibrate_ka {
        next.auto_calibrate_ka_enable = enable;
    }
    if let Some(v) = args.hv_margin_v {
        next.hv_margin_v = v;
    }
    if let Some(v) = args.ff_load_gain {
        next.ff_load_gain = v;
    }
    if let Some(v) = args.ff_hit_gain {
        next.ff_hit_gain = v;
    }
    if let Some(calibration_id) = args.calibration_id {
        next.calibration_id = calibration_id;
    }
    if let Some(v) = args.wheel_radius_m {
        next.wheel_radius_m = v;
    }
    if let Some(v) = args.mass_kg {
        next.mass_kg = v;
    }
    if let Some(v) = args.torque_constant {
        next.torque_constant_nm_per_a = v;
    }
    if let Some(v) = args.a_rr {
        next.rolling_resistance_accel_m_s2 = v;
    }
    if let Some(v) = args.aero_drag {
        next.aero_drag_coeff_n_per_mps2 = v;
    }
    if let Some(v) = args.tau_s {
        next.observer_tau_s = v;
    }
    if let Some(v) = args.load_gain_up {
        next.load_gain_up_deg_per_m_s2 = v;
    }
    if let Some(v) = args.load_gain_down {
        next.load_gain_down_deg_per_m_s2 = v;
    }
    if let Some(v) = args.load_bump_gain {
        next.load_bump_gain_deg_per_m_s2 = v;
    }
    if let Some(v) = args.k_v {
        next.load_velocity_damping_deg_per_m_s = v;
    }
    if let Some(v) = args.deadband {
        next.load_deadband_m_s2 = v;
    }
    if let Some(v) = args.theta_load_max_up {
        next.theta_load_max_up_deg = v;
    }
    if let Some(v) = args.theta_load_max_down {
        next.theta_load_max_down_deg = v;
    }
    if let Some(v) = args.rate_deg_s {
        next.theta_load_rate_deg_per_s = v;
    }
    if let Some(v) = args.release_rate_deg_s {
        next.theta_load_release_rate_deg_per_s = v;
    }
    if let Some(v) = args.theta_load_reversal_boost {
        next.theta_load_reversal_boost = v;
    }
    if let Some(v) = args.load_speed_boost {
        next.load_speed_boost = v;
    }
    if let Some(v) = args.load_steep_ramp {
        next.load_steep_ramp = v;
    }
    if let Some(v) = args.min_speed_m_s {
        next.min_speed_m_s = v;
    }
    if args.seed_ka_prior {
        let poles = args
            .motor_poles
            .ok_or_else(|| "--seed-ka-prior requires --motor-poles".to_owned())?;
        let flux_wb = args
            .flux_linkage_wb
            .ok_or_else(|| "--seed-ka-prior requires --flux-linkage-wb".to_owned())?;
        let gear = args.gear_ratio.unwrap_or(1.0);
        let wheel_diameter_m = if let Some(d) = args.wheel_diameter_m {
            d
        } else if let Some(radius) = next.wheel_radius_override() {
            2.0 * radius.as_meters()
        } else if next.wheel_radius_m.to_bits() == 0.0_f32.to_bits() {
            return Err(
                "--seed-ka-prior requires --wheel-diameter-m when wheel_radius_m is 0.0 (auto)"
                    .to_owned(),
            );
        } else {
            return Err(format!(
                "invalid Trail Feel config parameter: wheel_radius_m ({})",
                next.wheel_radius_m
            ));
        };
        let geometry =
            derive_cli_motor_wheel_geometry(wheel_diameter_m, poles, gear, flux_wb, next.mass_kg)
                .ok_or_else(|| "invalid physics inputs for --seed-ka-prior".to_owned())?;
        next.wheel_radius_m = geometry.wheel_radius.as_meters();
        next.torque_constant_nm_per_a = geometry.torque_constant.as_nm_per_a();
    }
    next.validate()
        .map_err(|error| format!("invalid Trail Feel config parameter: {error}"))?;
    Ok(next)
}

fn format_trail_config_summary(cfg: &float_out_boy_protocol::trail::TrailConfigV1) -> String {
    let ka_prior = match (cfg.torque_constant_override(), cfg.wheel_radius_override()) {
        (Some(kt), Some(radius)) if cfg.mass_kg.is_finite() && cfg.mass_kg > 0.0 => {
            vescpkg_rs_units::PropulsionGain::try_new(
                kt.as_nm_per_a() / (radius.as_meters() * cfg.mass_kg),
            )
            .map_or(0.0, vescpkg_rs_units::PropulsionGain::as_m_s2_per_a)
        }
        _ => 0.0,
    };
    let preset_name = float_out_boy_protocol::trail_presets::TrailRidePreset::detect(cfg).map_or(
        "custom",
        float_out_boy_protocol::trail_presets::TrailRidePreset::name,
    );
    let wheel_radius_display = cfg.wheel_radius_override().map_or_else(
        || "auto".to_owned(),
        |radius| format!("{}", radius.as_meters()),
    );
    let torque_constant_display = cfg
        .torque_constant_override()
        .map_or_else(|| "auto".to_owned(), |kt| format!("{}", kt.as_nm_per_a()));
    format!(
        "preset={preset_name} mode={:?} shadow_eval={} gains_enable={} unloaded_spinup_cap={} airborne_iq_cap={} early_hv_pushback={} aided_ahrs={} aided_ahrs_strength={} slip_tc={} slip_tc_threshold={} slip_tc_derate={} auto_calibrate_ka={} hv_margin_v={} ff_load_gain={} ff_hit_gain={} calibration_id={} wheel_radius_m={} mass_kg={} torque_constant_nm_per_a={} k_a_prior_m_s2_per_a={:.6} a_rr={} aero_drag={} observer_tau_s={} load_gain_up={} load_gain_down={} load_bump_gain={} k_v={} deadband={} theta_load_max_up_deg={} theta_load_max_down_deg={} rate_deg_s={} release_rate_deg_s={} theta_load_reversal_boost={} load_speed_boost={} load_steep_ramp={} min_speed_m_s={}",
        cfg.mode,
        cfg.shadow_eval,
        cfg.gains_enable,
        cfg.unloaded_spinup_cap_enable,
        cfg.airborne_iq_cap_enable,
        cfg.early_hv_pushback_enable,
        cfg.aided_ahrs_enable,
        cfg.aided_ahrs_strength,
        cfg.slip_tc_enable,
        cfg.slip_tc_threshold_m_s2,
        cfg.slip_tc_derate_max,
        cfg.auto_calibrate_ka_enable,
        cfg.hv_margin_v,
        cfg.ff_load_gain,
        cfg.ff_hit_gain,
        cfg.calibration_id,
        wheel_radius_display,
        cfg.mass_kg,
        torque_constant_display,
        ka_prior,
        cfg.rolling_resistance_accel_m_s2,
        cfg.aero_drag_coeff_n_per_mps2,
        cfg.observer_tau_s,
        cfg.load_gain_up_deg_per_m_s2,
        cfg.load_gain_down_deg_per_m_s2,
        cfg.load_bump_gain_deg_per_m_s2,
        cfg.load_velocity_damping_deg_per_m_s,
        cfg.load_deadband_m_s2,
        cfg.theta_load_max_up_deg,
        cfg.theta_load_max_down_deg,
        cfg.theta_load_rate_deg_per_s,
        cfg.theta_load_release_rate_deg_per_s,
        cfg.theta_load_reversal_boost,
        cfg.load_speed_boost,
        cfg.load_steep_ramp,
        cfg.min_speed_m_s,
    )
}

fn print_trail_config_report(report: &deploy::FobTrailConfigProbeReport) {
    let version = report.firmware_version();
    let cfg = report.config();
    if let Some(ack) = report.ack_status() {
        println!(
            "trail config updated firmware={}.{} status={ack:?}",
            version.major(),
            version.minor()
        );
    } else {
        println!(
            "trail config firmware={}.{}",
            version.major(),
            version.minor()
        );
    }
    println!("{}", format_trail_config_summary(&cfg));
}

pub(in crate::cli) fn run_fob_trail_config(command: FobTrailConfigArgs) -> ExitCode {
    let target = command.device.clone().into_target();
    let result = if command.has_mutations() {
        deploy::run_fob_trail_config_update(target, |current| {
            apply_trail_config_patch(current, &command)
        })
    } else {
        deploy::run_fob_trail_config_get(target)
    };
    match result {
        Ok(report) => {
            print_trail_config_report(&report);
            exit_code_for_trail_config_ack(report.ack_status())
        }
        Err(error) => {
            eprintln!("trail config failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn exit_code_for_trail_config_ack(
    ack_status: Option<float_out_boy_protocol::trail::TrailConfigAckStatus>,
) -> ExitCode {
    match ack_status {
        Some(
            float_out_boy_protocol::trail::TrailConfigAckStatus::RejectedInvalidPayload
            | float_out_boy_protocol::trail::TrailConfigAckStatus::AppliedPersistenceFailed,
        ) => {
            eprintln!("trail config update did not complete cleanly: {ack_status:?}");
            ExitCode::from(1)
        }
        None
        | Some(
            float_out_boy_protocol::trail::TrailConfigAckStatus::AppliedAndPersisted
            | float_out_boy_protocol::trail::TrailConfigAckStatus::AppliedInMemoryOnly,
        ) => ExitCode::SUCCESS,
    }
}

#[cfg(test)]
mod tests;
