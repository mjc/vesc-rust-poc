use std::process::ExitCode;

use crate::cli::{DeviceTarget, FobTrailConfigArgs};
use crate::deploy;

impl FobTrailConfigArgs {
    fn try_into_operation(self) -> Result<(DeviceTarget, TrailConfigOp), String> {
        let target = self.device.clone().try_into_target()?;
        let has_seed_inputs = self.wheel_diameter_m.is_some()
            || self.motor_poles.is_some()
            || self.gear_ratio.is_some()
            || self.flux_linkage_wb.is_some();
        let operation = if self.seed_ka_prior {
            let motor_poles = self
                .motor_poles
                .ok_or_else(|| "--seed-ka-prior requires --motor-poles".to_owned())?;
            let flux_linkage_wb = self
                .flux_linkage_wb
                .ok_or_else(|| "--seed-ka-prior requires --flux-linkage-wb".to_owned())?;
            let seed = SeedKaPrior::try_new(
                self.wheel_diameter_m,
                motor_poles,
                self.gear_ratio.unwrap_or(1.0),
                flux_linkage_wb,
            )?;
            TrailConfigOp::SeedKaPrior {
                patch: TrailConfigPatch::from_args(self),
                seed,
            }
        } else if has_seed_inputs {
            return Err("--wheel-diameter-m, --motor-poles, --gear-ratio, and --flux-linkage-wb require --seed-ka-prior".to_owned());
        } else {
            let patch = TrailConfigPatch::from_args(self);
            if patch.has_config_update() {
                TrailConfigOp::Update(patch)
            } else {
                TrailConfigOp::Read
            }
        };
        Ok((target, operation))
    }
}

#[derive(Debug, Clone, PartialEq)]
enum TrailConfigOp {
    Read,
    Update(TrailConfigPatch),
    SeedKaPrior {
        patch: TrailConfigPatch,
        seed: SeedKaPrior,
    },
}

#[derive(Debug, Clone, PartialEq)]
struct TrailConfigPatch {
    preset: Option<crate::cli::CliTrailPreset>,
    gains_enable: Option<bool>,
    unloaded_spinup_cap: Option<bool>,
    airborne_iq_cap: Option<bool>,
    early_hv_pushback: Option<bool>,
    aided_ahrs: Option<bool>,
    aided_ahrs_strength: Option<f32>,
    slip_tc: Option<bool>,
    slip_tc_threshold: Option<f32>,
    slip_tc_derate: Option<f32>,
    auto_calibrate_ka: Option<bool>,
    hv_margin_v: Option<f32>,
    ff_load_gain: Option<f32>,
    ff_hit_gain: Option<f32>,
    calibration_id: Option<u32>,
    wheel_radius_m: Option<f32>,
    mass_kg: Option<f32>,
    torque_constant: Option<f32>,
    a_rr: Option<f32>,
    aero_drag: Option<f32>,
    tau_s: Option<f32>,
    load_gain_up: Option<f32>,
    load_gain_down: Option<f32>,
    load_bump_gain: Option<f32>,
    k_v: Option<f32>,
    deadband: Option<f32>,
    theta_load_max_up: Option<f32>,
    theta_load_max_down: Option<f32>,
    rate_deg_s: Option<f32>,
    release_rate_deg_s: Option<f32>,
    theta_load_reversal_boost: Option<f32>,
    load_speed_boost: Option<f32>,
    load_steep_ramp: Option<f32>,
    min_speed_m_s: Option<f32>,
    reset_defaults: bool,
}

impl TrailConfigPatch {
    fn from_args(args: FobTrailConfigArgs) -> Self {
        Self {
            preset: args.preset,
            gains_enable: args.gains_enable,
            unloaded_spinup_cap: args.unloaded_spinup_cap,
            airborne_iq_cap: args.airborne_iq_cap,
            early_hv_pushback: args.early_hv_pushback,
            aided_ahrs: args.aided_ahrs,
            aided_ahrs_strength: args.aided_ahrs_strength,
            slip_tc: args.slip_tc,
            slip_tc_threshold: args.slip_tc_threshold,
            slip_tc_derate: args.slip_tc_derate,
            auto_calibrate_ka: args.auto_calibrate_ka,
            hv_margin_v: args.hv_margin_v,
            ff_load_gain: args.ff_load_gain,
            ff_hit_gain: args.ff_hit_gain,
            calibration_id: args.calibration_id,
            wheel_radius_m: args.wheel_radius_m,
            mass_kg: args.mass_kg,
            torque_constant: args.torque_constant,
            a_rr: args.a_rr,
            aero_drag: args.aero_drag,
            tau_s: args.tau_s,
            load_gain_up: args.load_gain_up,
            load_gain_down: args.load_gain_down,
            load_bump_gain: args.load_bump_gain,
            k_v: args.k_v,
            deadband: args.deadband,
            theta_load_max_up: args.theta_load_max_up,
            theta_load_max_down: args.theta_load_max_down,
            rate_deg_s: args.rate_deg_s,
            release_rate_deg_s: args.release_rate_deg_s,
            theta_load_reversal_boost: args.theta_load_reversal_boost,
            load_speed_boost: args.load_speed_boost,
            load_steep_ramp: args.load_steep_ramp,
            min_speed_m_s: args.min_speed_m_s,
            reset_defaults: args.reset_defaults,
        }
    }

    fn has_config_update(&self) -> bool {
        self.reset_defaults
            || self.preset.is_some()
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

#[derive(Debug, Clone, Copy, PartialEq)]
struct SeedKaPrior {
    wheel_radius: Option<float_out_boy_protocol::trail::WheelRadius>,
    torque_constant: float_out_boy_protocol::trail::TorqueConstant,
}

impl SeedKaPrior {
    fn try_new(
        wheel_diameter_m: Option<f32>,
        motor_poles: u16,
        gear_ratio: f32,
        flux_linkage_wb: f32,
    ) -> Result<Self, String> {
        let wheel_radius = match wheel_diameter_m {
            Some(diameter) => Some(
                float_out_boy_protocol::trail::WheelRadius::try_new(0.5 * diameter)
                    .ok_or_else(|| "invalid physics inputs for --seed-ka-prior".to_owned())?,
            ),
            None => None,
        };
        if motor_poles < 2 || !gear_ratio.is_finite() || gear_ratio <= 0.0 {
            return Err("invalid physics inputs for --seed-ka-prior".to_owned());
        }
        if !flux_linkage_wb.is_finite() || flux_linkage_wb <= 0.001 {
            return Err("invalid physics inputs for --seed-ka-prior".to_owned());
        }
        let torque_constant = float_out_boy_protocol::trail::TorqueConstant::try_new(
            1.5 * 0.5 * f32::from(motor_poles) * flux_linkage_wb * gear_ratio,
        )
        .ok_or_else(|| "invalid physics inputs for --seed-ka-prior".to_owned())?;
        Ok(Self {
            wheel_radius,
            torque_constant,
        })
    }
}

#[cfg(test)]
fn apply_trail_config_patch(
    current: float_out_boy_protocol::trail::TrailConfigV1,
    args: &FobTrailConfigArgs,
) -> Result<float_out_boy_protocol::trail::TrailConfigV1, String> {
    match args.clone().try_into_operation()?.1 {
        TrailConfigOp::Read => Ok(current),
        TrailConfigOp::Update(patch) => apply_trail_config_update(current, &patch, None),
        TrailConfigOp::SeedKaPrior { patch, seed } => {
            apply_trail_config_update(current, &patch, Some(seed))
        }
    }
}

fn apply_trail_config_update(
    current: float_out_boy_protocol::trail::TrailConfigV1,
    args: &TrailConfigPatch,
    seed: Option<SeedKaPrior>,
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
    if let Some(seed) = seed {
        let wheel_radius = match (seed.wheel_radius, next.wheel_radius_override()) {
            (Some(radius), _) | (None, Some(radius)) => radius,
            (None, None) if next.wheel_radius_m.to_bits() == 0.0_f32.to_bits() => {
                return Err(
                    "--seed-ka-prior requires --wheel-diameter-m when wheel_radius_m is 0.0 (auto)"
                        .to_owned(),
                );
            }
            (None, None) => {
                return Err(format!(
                    "invalid Trail Feel config parameter: wheel_radius_m ({})",
                    next.wheel_radius_m
                ));
            }
        };
        if !next.mass_kg.is_finite() || next.mass_kg < 20.0 {
            return Err("invalid physics inputs for --seed-ka-prior".to_owned());
        }
        vescpkg_rs_units::PropulsionGain::try_new(
            seed.torque_constant.as_nm_per_a() / (wheel_radius.as_meters() * next.mass_kg),
        )
        .ok_or_else(|| "invalid physics inputs for --seed-ka-prior".to_owned())?;
        next.wheel_radius_m = wheel_radius.as_meters();
        next.torque_constant_nm_per_a = seed.torque_constant.as_nm_per_a();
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
        "preset={preset_name} mode={:?} gains_enable={} unloaded_spinup_cap={} airborne_iq_cap={} early_hv_pushback={} aided_ahrs={} aided_ahrs_strength={} slip_tc={} slip_tc_threshold={} slip_tc_derate={} auto_calibrate_ka={} hv_margin_v={} ff_load_gain={} ff_hit_gain={} calibration_id={} wheel_radius_m={} mass_kg={} torque_constant_nm_per_a={} k_a_prior_m_s2_per_a={:.6} a_rr={} aero_drag={} observer_tau_s={} load_gain_up={} load_gain_down={} load_bump_gain={} k_v={} deadband={} theta_load_max_up_deg={} theta_load_max_down_deg={} rate_deg_s={} release_rate_deg_s={} theta_load_reversal_boost={} load_speed_boost={} load_steep_ramp={} min_speed_m_s={}",
        float_out_boy_protocol::trail::TrailMode::TrailFeel,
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

fn print_trail_config_read_report(
    version: crate::package_transport::FirmwareVersion,
    config: float_out_boy_protocol::trail::TrailConfigV1,
) {
    println!(
        "trail config firmware={}.{}",
        version.major(),
        version.minor()
    );
    println!("{}", format_trail_config_summary(&config));
}

fn print_trail_config_update_report(
    version: crate::package_transport::FirmwareVersion,
    ack_status: float_out_boy_protocol::trail::TrailConfigAckStatus,
    config: float_out_boy_protocol::trail::TrailConfigV1,
) {
    println!(
        "trail config updated firmware={}.{} status={:?}",
        version.major(),
        version.minor(),
        ack_status
    );
    println!("{}", format_trail_config_summary(&config));
}

pub(in crate::cli) fn run_fob_trail_config(command: FobTrailConfigArgs) -> ExitCode {
    let (target, operation) = match command.try_into_operation() {
        Ok((target, operation)) => (target.into_loopback_target(), operation),
        Err(error) => {
            eprintln!("trail config failed: {error}");
            return ExitCode::from(1);
        }
    };
    match operation {
        TrailConfigOp::Read => match deploy::run_fob_trail_config_get(target) {
            Ok(report) => {
                print_trail_config_read_report(report.firmware_version(), report.config());
                ExitCode::SUCCESS
            }
            Err(error) => {
                eprintln!("trail config failed: {error}");
                ExitCode::from(1)
            }
        },
        TrailConfigOp::Update(patch) => run_trail_config_update(target, patch, None),
        TrailConfigOp::SeedKaPrior { patch, seed } => {
            run_trail_config_update(target, patch, Some(seed))
        }
    }
}

fn run_trail_config_update(
    target: crate::loopback::LoopbackTarget,
    patch: TrailConfigPatch,
    seed: Option<SeedKaPrior>,
) -> ExitCode {
    match deploy::run_fob_trail_config_update(target, |current| {
        apply_trail_config_update(current, &patch, seed)
    }) {
        Ok(report) => {
            print_trail_config_update_report(
                report.firmware_version(),
                report.ack_status(),
                report.config(),
            );
            exit_code_for_trail_config_ack(report.ack_status())
        }
        Err(error) => {
            eprintln!("trail config failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn exit_code_for_trail_config_ack(
    ack_status: float_out_boy_protocol::trail::TrailConfigAckStatus,
) -> ExitCode {
    match ack_status {
        float_out_boy_protocol::trail::TrailConfigAckStatus::RejectedInvalidPayload
        | float_out_boy_protocol::trail::TrailConfigAckStatus::AppliedPersistenceFailed => {
            eprintln!("trail config update did not complete cleanly: {ack_status:?}");
            ExitCode::from(1)
        }
        float_out_boy_protocol::trail::TrailConfigAckStatus::AppliedAndPersisted
        | float_out_boy_protocol::trail::TrailConfigAckStatus::AppliedInMemoryOnly => {
            ExitCode::SUCCESS
        }
    }
}

#[cfg(test)]
mod tests;
