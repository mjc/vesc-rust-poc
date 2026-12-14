//! Commands for historical Trail Feel and Contact firmware protocols.
//!
//! These subcommands require the matching historical package firmware and must not be read as
//! current Float Out Boy commands.

use std::io::Write as _;
use std::path::PathBuf;
use std::process::ExitCode;
use std::thread;
use std::time::{Duration, Instant};

use clap::{Args, ValueEnum};
use float_out_boy_protocol::trail::{
    TrailConfigV1, decode_get_trail_config_response, decode_set_trail_config_response,
    encode_get_trail_config_request, encode_set_trail_config_request,
};
use float_out_boy_protocol::trail_contact::{
    ContactFlags, TRAIL_CONTACT_HEADER_BYTES, TRAIL_CONTACT_SAMPLE_BYTES, TrailContactHeaderV1,
    TrailContactSampleV1, TrailContactTelemetryV1, encode_trail_contact_telemetry_request,
    encode_trail_contact_trigger_payload,
};
use float_out_boy_protocol::trail_telemetry::{
    DATA_RECORDER_REQUEST_COMMAND, DataRecorderProfile, TRAIL_TUNING_SAMPLE_BYTES,
    TrailSessionInfoV1, TrailTelemetryV1, TrailTuningHeaderV1, TrailTuningSampleV1,
    decode_data_recorder_profile_ack, encode_data_recorder_select_profile,
    encode_trail_session_info_request, encode_trail_telemetry_request,
};
use vescpkg_client::{DeviceArgs, VescSession, open_vesc_session};

const PACKAGE_ID: u8 = 101;
const TIMEOUT: Duration = Duration::from_secs(8);

#[derive(Debug, Args)]
pub(super) struct CaptureArgs {
    #[arg(default_value = "historical-trail.csv")]
    output: PathBuf,
    #[arg(long, default_value = "200")]
    samples: u16,
    #[arg(long, default_value = "100")]
    interval_ms: u16,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Args)]
pub(super) struct DumpArgs {
    #[arg(default_value = "historical-dump.ccm")]
    output: PathBuf,
    #[arg(long, conflicts_with = "stop")]
    arm: bool,
    #[arg(long, requires = "arm")]
    start: bool,
    #[arg(long, requires = "arm")]
    decimation: Option<std::num::NonZeroU8>,
    /// Comma-separated contact event names or numeric bitmask used to stop recording.
    #[arg(long, requires = "arm")]
    trigger_flags: Option<String>,
    /// Post-trigger holdoff in milliseconds.
    #[arg(long, requires = "arm", default_value = "500")]
    trigger_holdoff_ms: u16,
    #[arg(long, conflicts_with = "arm")]
    stop: bool,
    /// Also write decoded contact samples to CSV when downloading.
    #[arg(long, conflicts_with = "arm")]
    csv: Option<PathBuf>,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Args)]
pub(super) struct TrailConfigArgs {
    #[arg(long, value_enum)]
    preset: Option<TrailPreset>,
    /// Reset historical Trail Feel settings to protocol defaults.
    #[arg(long)]
    reset_defaults: bool,
    /// Override Trail Feel gains enable state.
    #[arg(long)]
    gains_enable: Option<bool>,
    #[arg(long)]
    unloaded_spinup_cap: Option<bool>,
    #[arg(long)]
    airborne_iq_cap: Option<bool>,
    #[arg(long)]
    early_hv_pushback: Option<bool>,
    #[arg(long)]
    aided_ahrs: Option<bool>,
    #[arg(long)]
    aided_ahrs_strength: Option<f32>,
    #[arg(long)]
    slip_tc: Option<bool>,
    #[arg(long)]
    slip_tc_threshold: Option<f32>,
    #[arg(long)]
    slip_tc_derate: Option<f32>,
    #[arg(long)]
    auto_calibrate_ka: Option<bool>,
    #[arg(long)]
    hv_margin_v: Option<f32>,
    #[arg(long)]
    ff_load_gain: Option<f32>,
    #[arg(long)]
    ff_hit_gain: Option<f32>,
    #[arg(long)]
    calibration_id: Option<u32>,
    #[arg(long)]
    wheel_radius_m: Option<f32>,
    #[arg(long)]
    a_rr: Option<f32>,
    #[arg(long)]
    aero_drag: Option<f32>,
    #[arg(long)]
    tau_s: Option<f32>,
    /// Override the legacy load gain.
    #[arg(long, alias = "load-gain", alias = "k-a")]
    load_gain_up: Option<f32>,
    #[arg(long)]
    load_gain_down: Option<f32>,
    #[arg(long)]
    load_bump_gain: Option<f32>,
    #[arg(long)]
    k_v: Option<f32>,
    #[arg(long)]
    deadband: Option<f32>,
    #[arg(long, alias = "theta-load-max", alias = "theta-max-deg")]
    theta_load_max_up: Option<f32>,
    #[arg(long)]
    theta_load_max_down: Option<f32>,
    #[arg(long)]
    rate_deg_s: Option<f32>,
    #[arg(long)]
    release_rate_deg_s: Option<f32>,
    #[arg(long)]
    theta_load_reversal_boost: Option<f32>,
    #[arg(long)]
    load_speed_boost: Option<f32>,
    #[arg(long)]
    load_steep_ramp: Option<f32>,
    #[arg(long)]
    min_speed_m_s: Option<f32>,
    #[arg(long)]
    wheel_diameter_m: Option<f32>,
    #[arg(long)]
    motor_poles: Option<u16>,
    #[arg(long)]
    gear_ratio: Option<f32>,
    #[arg(long)]
    flux_linkage_wb: Option<f32>,
    #[arg(long)]
    mass_kg: Option<f32>,
    #[arg(long)]
    torque_constant: Option<f32>,
    #[arg(long)]
    seed_ka_prior: bool,
    #[command(flatten)]
    device: DeviceArgs,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum TrailPreset {
    Balanced,
    Snowboard,
    Skateboard,
    Longboard,
    Trail,
}

impl From<TrailPreset> for float_out_boy_protocol::trail_presets::TrailRidePreset {
    fn from(value: TrailPreset) -> Self {
        match value {
            TrailPreset::Balanced => Self::Balanced,
            TrailPreset::Snowboard => Self::Snowboard,
            TrailPreset::Skateboard => Self::Skateboard,
            TrailPreset::Longboard => Self::Longboard,
            TrailPreset::Trail => Self::Trail,
        }
    }
}

pub(super) fn run(command: super::HistoricalCommand) -> ExitCode {
    let result = match command {
        super::HistoricalCommand::TrailConfig(args) => trail_config(args),
        super::HistoricalCommand::TrailLog(args) => trail_log(args),
        super::HistoricalCommand::ContactLog(args) => contact_log(args),
        super::HistoricalCommand::TrailDump(args) => trail_dump(args),
        super::HistoricalCommand::ContactDump(args) => contact_dump(args),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("historical FOB command failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn open(device: DeviceArgs) -> Result<VescSession, String> {
    let target = device.try_into_loopback_target()?;
    open_vesc_session(&target).map_err(|error| error.to_string())
}

fn exchange(session: &mut VescSession, request: &[u8]) -> Result<Vec<u8>, String> {
    session
        .app_data_exchange_with_timeout(request, TIMEOUT)
        .map_err(|error| error.to_string())
}

#[allow(clippy::too_many_lines)]
fn trail_config(args: TrailConfigArgs) -> Result<(), String> {
    let mut session = open(args.device)?;
    let response = exchange(&mut session, &encode_get_trail_config_request())?;
    let has_update = args.reset_defaults
        || args.preset.is_some()
        || args.gains_enable.is_some()
        || args.unloaded_spinup_cap.is_some()
        || args.airborne_iq_cap.is_some()
        || args.early_hv_pushback.is_some()
        || args.aided_ahrs.is_some()
        || args.aided_ahrs_strength.is_some()
        || args.slip_tc.is_some()
        || args.slip_tc_threshold.is_some()
        || args.slip_tc_derate.is_some()
        || args.auto_calibrate_ka.is_some()
        || args.hv_margin_v.is_some()
        || args.ff_load_gain.is_some()
        || args.ff_hit_gain.is_some()
        || args.calibration_id.is_some()
        || args.wheel_radius_m.is_some()
        || args.a_rr.is_some()
        || args.aero_drag.is_some()
        || args.tau_s.is_some()
        || args.load_gain_up.is_some()
        || args.load_gain_down.is_some()
        || args.load_bump_gain.is_some()
        || args.k_v.is_some()
        || args.deadband.is_some()
        || args.theta_load_max_up.is_some()
        || args.theta_load_max_down.is_some()
        || args.rate_deg_s.is_some()
        || args.release_rate_deg_s.is_some()
        || args.theta_load_reversal_boost.is_some()
        || args.load_speed_boost.is_some()
        || args.load_steep_ramp.is_some()
        || args.min_speed_m_s.is_some()
        || args.mass_kg.is_some()
        || args.torque_constant.is_some()
        || args.seed_ka_prior;
    if has_update {
        let ack = update_config_from_response(&response, |current| {
            let mut next = if args.reset_defaults {
                TrailConfigV1::DEFAULT
            } else {
                current
            };
            if let Some(enabled) = args.gains_enable {
                next.gains_enable = enabled;
            }
            macro_rules! set {
                ($arg:ident, $field:ident) => {
                    if let Some(v) = args.$arg {
                        next.$field = v;
                    }
                };
            }
            set!(unloaded_spinup_cap, unloaded_spinup_cap_enable);
            set!(airborne_iq_cap, airborne_iq_cap_enable);
            set!(early_hv_pushback, early_hv_pushback_enable);
            set!(aided_ahrs, aided_ahrs_enable);
            set!(aided_ahrs_strength, aided_ahrs_strength);
            set!(slip_tc, slip_tc_enable);
            set!(slip_tc_threshold, slip_tc_threshold_m_s2);
            set!(slip_tc_derate, slip_tc_derate_max);
            set!(auto_calibrate_ka, auto_calibrate_ka_enable);
            set!(hv_margin_v, hv_margin_v);
            set!(ff_load_gain, ff_load_gain);
            set!(ff_hit_gain, ff_hit_gain);
            set!(calibration_id, calibration_id);
            set!(wheel_radius_m, wheel_radius_m);
            set!(a_rr, rolling_resistance_accel_m_s2);
            set!(aero_drag, aero_drag_coeff_n_per_mps2);
            set!(tau_s, observer_tau_s);
            if let Some(gain) = args.load_gain_up {
                next.load_gain_up_deg_per_m_s2 = gain;
            }
            if let Some(preset) = args.preset {
                next = float_out_boy_protocol::trail_presets::TrailRidePreset::from(preset)
                    .apply_to(next);
            }
            if let Some(v) = args.load_gain_down {
                next.load_gain_down_deg_per_m_s2 = v;
            }
            if let Some(v) = args.load_bump_gain {
                next.load_bump_gain_deg_per_m_s2 = v;
            }
            set!(k_v, load_velocity_damping_deg_per_m_s);
            set!(deadband, load_deadband_m_s2);
            if let Some(v) = args.theta_load_max_up {
                next.theta_load_max_up_deg = v;
            }
            if let Some(v) = args.theta_load_max_down {
                next.theta_load_max_down_deg = v;
            }
            set!(rate_deg_s, theta_load_rate_deg_per_s);
            set!(release_rate_deg_s, theta_load_release_rate_deg_per_s);
            set!(theta_load_reversal_boost, theta_load_reversal_boost);
            set!(load_speed_boost, load_speed_boost);
            set!(load_steep_ramp, load_steep_ramp);
            set!(min_speed_m_s, min_speed_m_s);
            if let Some(v) = args.mass_kg {
                next.mass_kg = v;
            }
            if let Some(v) = args.torque_constant {
                next.torque_constant_nm_per_a = v;
            }
            let physics = args.wheel_diameter_m.is_some()
                || args.motor_poles.is_some()
                || args.gear_ratio.is_some()
                || args.flux_linkage_wb.is_some();
            if args.seed_ka_prior {
                let poles = args
                    .motor_poles
                    .ok_or_else(|| "--seed-ka-prior requires --motor-poles".to_owned())?;
                let flux = args
                    .flux_linkage_wb
                    .ok_or_else(|| "--seed-ka-prior requires --flux-linkage-wb".to_owned())?;
                let ratio = args.gear_ratio.unwrap_or(1.0);
                if poles < 2
                    || !flux.is_finite()
                    || flux <= 0.001
                    || !ratio.is_finite()
                    || ratio <= 0.0
                {
                    return Err("invalid physics inputs for --seed-ka-prior".into());
                }
                if let Some(diameter) = args.wheel_diameter_m {
                    if !diameter.is_finite() || diameter <= 0.0 {
                        return Err("invalid physics inputs for --seed-ka-prior".into());
                    }
                    next.wheel_radius_m = diameter * 0.5;
                }
                next.torque_constant_nm_per_a = 0.75 * f32::from(poles) * flux * ratio;
            } else if physics {
                return Err("physics inputs require --seed-ka-prior".into());
            }
            next.validate()
                .map_err(|e| format!("invalid historical Trail Feel config: {e}"))?;
            let next = TrailConfigV1::decode(&next.encode())
                .map_err(|error| format!("invalid historical Trail Feel config update: {error}"))?;
            exchange(&mut session, &encode_set_trail_config_request(&next))
        })?;
        let (status, active) = decode_set_trail_config_response(&ack).map_err(|error| {
            format!("invalid historical Trail Feel config acknowledgement: {error}")
        })?;
        println!(
            "historical trail config: status={status:?}\n{}",
            format_trail_config_summary(&active)
        );
    } else {
        let current = decode_get_trail_config_response(&response).map_err(|error| {
            format!("unsupported historical Trail Feel config response: {error}")
        })?;
        println!(
            "historical trail config:\n{}",
            format_trail_config_summary(&current)
        );
    }
    session.disconnect().map_err(|error| error.to_string())
}

fn update_config_from_response(
    response: &[u8],
    mut write_config: impl FnMut(TrailConfigV1) -> Result<Vec<u8>, String>,
) -> Result<Vec<u8>, String> {
    let current = decode_get_trail_config_response(response)
        .map_err(|error| format!("unsupported historical Trail Feel config response: {error}"))?;
    write_config(current)
}

fn format_trail_config_summary(cfg: &TrailConfigV1) -> String {
    let ka_prior = match (cfg.torque_constant_override(), cfg.wheel_radius_override()) {
        (Some(kt), Some(radius)) if cfg.mass_kg.is_finite() && cfg.mass_kg > 0.0 => {
            vescpkg_rs_units::PropulsionGain::try_new(
                kt.as_nm_per_a() / (radius.as_meters() * cfg.mass_kg),
            )
            .map_or(0.0, vescpkg_rs_units::PropulsionGain::as_m_s2_per_a)
        }
        _ => 0.0,
    };
    let preset = float_out_boy_protocol::trail_presets::TrailRidePreset::detect(cfg).map_or(
        "custom",
        float_out_boy_protocol::trail_presets::TrailRidePreset::name,
    );
    let radius = cfg
        .wheel_radius_override()
        .map_or_else(|| "auto".to_owned(), |v| format!("{}", v.as_meters()));
    let kt = cfg
        .torque_constant_override()
        .map_or_else(|| "auto".to_owned(), |v| format!("{}", v.as_nm_per_a()));
    format!(
        "preset={preset} mode={:?} gains_enable={} unloaded_spinup_cap={} airborne_iq_cap={} early_hv_pushback={} aided_ahrs={} aided_ahrs_strength={} slip_tc={} slip_tc_threshold={} slip_tc_derate={} auto_calibrate_ka={} hv_margin_v={} ff_load_gain={} ff_hit_gain={} calibration_id={} wheel_radius_m={} mass_kg={} torque_constant_nm_per_a={} k_a_prior_m_s2_per_a={ka_prior:.6} a_rr={} aero_drag={} observer_tau_s={} load_gain_up={} load_gain_down={} load_bump_gain={} k_v={} deadband={} theta_load_max_up_deg={} theta_load_max_down_deg={} rate_deg_s={} release_rate_deg_s={} theta_load_reversal_boost={} load_speed_boost={} load_steep_ramp={} min_speed_m_s={}",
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
        radius,
        cfg.mass_kg,
        kt,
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
        cfg.min_speed_m_s
    )
}

fn read_session_info(session: &mut VescSession) -> Result<TrailSessionInfoV1, String> {
    let response = exchange(session, &encode_trail_session_info_request())?;
    TrailSessionInfoV1::decode_response(&response)
        .map_err(|error| format!("unsupported historical Trail Feel session response: {error}"))
}

fn trail_log(args: CaptureArgs) -> Result<(), String> {
    capture_trail(args)
}

fn capture_trail(args: CaptureArgs) -> Result<(), String> {
    if args.samples == 0 {
        return Err("--samples must be greater than zero".to_owned());
    }
    let mut session = open(args.device)?;
    let info = read_session_info(&mut session)?;
    let mut output = std::io::BufWriter::new(
        std::fs::File::create(&args.output).map_err(|error| error.to_string())?,
    );
    let mut samples = Vec::with_capacity(usize::from(args.samples));
    let started = Instant::now();
    for index in 0..args.samples {
        let response = exchange(&mut session, &encode_trail_telemetry_request())?;
        let telemetry = TrailTelemetryV1::decode_response(&response)
            .map_err(|error| format!("unsupported historical TrailTelemetry response: {error}"))?;
        samples.push((started.elapsed(), telemetry));
        if index + 1 < args.samples {
            thread::sleep(Duration::from_millis(u64::from(args.interval_ms)));
        }
    }
    writeln!(output, "# schema_version={} mode={:?} calibration_id={} config_crc32=0x{:08x} wheel_radius_m={} mass_kg={} torque_constant_nm_per_a={} observer_tau_s={} k_a={} theta_max_deg={}", info.schema_version, info.mode, info.calibration_id, info.config_crc32.as_u32(), info.wheel_radius_m, info.mass_kg, info.torque_constant_nm_per_a, info.observer_tau_s, info.load_gain_deg_per_m_s2, info.theta_load_max_deg).map_err(|error| error.to_string())?;
    writeln!(
        output,
        "{}",
        float_out_boy_protocol::trail_telemetry::TRAIL_LOG_CSV_HEADER
    )
    .map_err(|error| error.to_string())?;
    for (elapsed, telemetry) in samples {
        writeln!(output, "{},{},{},{},{},{},{},{},{},0x{:08x},0x{:08x},0x{:08x},0x{:08x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},0x{:08x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{},{},{:.6}", elapsed.as_millis(), telemetry.device_time_us, telemetry.imu_seq, telemetry.main_seq, telemetry.motor_sample_age_ms, telemetry.interval_sample_count, u8::from(telemetry.mode), u8::from(telemetry.observer_valid()), telemetry.ride_state_raw, telemetry.gate_mask, telemetry.limit_mask, telemetry.latched_gate_mask, telemetry.latched_limit_mask, telemetry.v_vesc_m_s, telemetry.gyro_axle_rad_s, telemetry.v_board_m_s, telemetry.i_q_meas_a, telemetry.a_meas_board_m_s2, telemetry.a_free_board_m_s2, telemetry.a_load_m_s2, telemetry.s_v, telemetry.theta_load_active_deg, telemetry.setpoint_active_deg, telemetry.i_cmd_active_a, telemetry.a_load_min_m_s2, telemetry.a_load_max_m_s2, telemetry.i_q_meas_min_a, telemetry.i_q_meas_max_a, telemetry.theta_load_peak_abs_deg, telemetry.experiments_valid_mask, telemetry.accel_norm_g, telemetry.accel_norm_min_g, telemetry.f_z_world_mps2, telemetry.f_z_world_max_mps2, telemetry.slip_imu_mps2, telemetry.curvature_grad_rate, telemetry.pitch_aided_deg, telemetry.roll_aided_deg, telemetry.pitch_unaided_deg, telemetry.roll_unaided_deg, telemetry.rls_k_a_est, telemetry.rls_a_rr_est, telemetry.rls_k_v_est, telemetry.r_pack_ohm, telemetry.r_s_est_ohm, telemetry.foc_duty_pred, (telemetry.source_quality & 31).checked_sub(1).map_or_else(String::new, |age| age.to_string()), telemetry.source_quality, telemetry.optional_current_a).map_err(|error| error.to_string())?;
    }
    output.flush().map_err(|error| error.to_string())?;
    session.disconnect().map_err(|error| error.to_string())
}

fn contact_log(args: CaptureArgs) -> Result<(), String> {
    if args.samples == 0 {
        return Err("--samples must be greater than zero".to_owned());
    }
    let mut session = open(args.device)?;
    let info = read_session_info(&mut session)?;
    let mut output = std::io::BufWriter::new(
        std::fs::File::create(&args.output).map_err(|error| error.to_string())?,
    );
    writeln!(output, "# command=48 mode={:?} config_crc32=0x{:08x} wheel_radius_m={} mass_kg={} torque_constant_nm_per_a={}", info.mode, info.config_crc32.as_u32(), info.wheel_radius_m, info.mass_kg, info.torque_constant_nm_per_a).map_err(|error| error.to_string())?;
    writeln!(output, "host_elapsed_ms,device_time_us,interval_sample_count,reset_generation,regime_latest,valid_latest,flags_latest,flags_latched,normal_load_g_latest,obstacle_memory_latest,traction_coupling_min,runaway_spin_max,obstacle_contact_max,admittance_excess_max_mps2,slip_med_max_mps2,kinematics_aid_trust_latest,apparent_mass_ratio_latest,unloaded_spin_episodes,airborne_episodes,obstacle_episodes_total,obstacle_episodes_ge_80ms,obstacle_max_episode_ms,unloaded_spin_max_episode_ms").map_err(|error| error.to_string())?;
    let started = Instant::now();
    let mut totals = (0_u64, 0_u64, 0_u64, 0_u64, 0_u64, 0_u16, 0_u16, 0_u64, None);
    for index in 0..args.samples {
        let response = exchange(&mut session, &encode_trail_contact_telemetry_request())?;
        let telemetry = TrailContactTelemetryV1::decode_response(&response).map_err(|error| {
            format!("unsupported historical TrailContactTelemetry response: {error}")
        })?;
        totals.0 = totals
            .0
            .saturating_add(u64::from(telemetry.interval_sample_count));
        totals.1 = totals
            .1
            .saturating_add(u64::from(telemetry.unloaded_spin_episodes));
        totals.2 = totals
            .2
            .saturating_add(u64::from(telemetry.airborne_episodes));
        totals.3 = totals
            .3
            .saturating_add(u64::from(telemetry.obstacle_episodes_total));
        totals.4 = totals
            .4
            .saturating_add(u64::from(telemetry.obstacle_episodes_ge_80ms));
        totals.5 = totals.5.max(telemetry.obstacle_max_episode_ms);
        totals.6 = totals.6.max(telemetry.unloaded_spin_max_episode_ms);
        if totals
            .8
            .is_some_and(|previous| previous != telemetry.reset_generation)
        {
            totals.7 = totals.7.saturating_add(1);
        }
        totals.8 = Some(telemetry.reset_generation);
        writeln!(output, "{},{},{},{},{},{},0x{:04x},0x{:04x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{},{},{},{},{},{}", started.elapsed().as_millis(), telemetry.device_time_us, telemetry.interval_sample_count, telemetry.reset_generation, u8::from(telemetry.regime_latest), u8::from(telemetry.valid_latest), telemetry.flags_latest.bits(), telemetry.flags_latched.bits(), telemetry.normal_load_g_latest, telemetry.obstacle_memory_latest, telemetry.traction_coupling_min, telemetry.runaway_spin_max, telemetry.obstacle_contact_max, telemetry.admittance_excess_max_mps2, telemetry.slip_med_max_mps2, telemetry.kinematics_aid_trust_latest, telemetry.apparent_mass_ratio_latest, telemetry.unloaded_spin_episodes, telemetry.airborne_episodes, telemetry.obstacle_episodes_total, telemetry.obstacle_episodes_ge_80ms, telemetry.obstacle_max_episode_ms, telemetry.unloaded_spin_max_episode_ms).map_err(|error| error.to_string())?;
        if index + 1 < args.samples {
            thread::sleep(Duration::from_millis(u64::from(args.interval_ms)));
        }
    }
    output.flush().map_err(|error| error.to_string())?;
    println!(
        "contact log: polls={} control_ticks={} spin_ep={} (max_ms={}) air_ep={} obs_ep={} (ge_80ms={} max_ms={}) resets={} (gen={}) output={}",
        args.samples,
        totals.0,
        totals.1,
        totals.6,
        totals.2,
        totals.3,
        totals.4,
        totals.5,
        totals.7,
        totals.8.unwrap_or_default(),
        args.output.display()
    );
    session.disconnect().map_err(|error| error.to_string())
}

fn trail_dump(args: DumpArgs) -> Result<(), String> {
    recorder(args, DataRecorderProfile::TrailTuning)
}

fn contact_dump(args: DumpArgs) -> Result<(), String> {
    recorder(args, DataRecorderProfile::TrailContactInput)
}

fn recorder(args: DumpArgs, profile: DataRecorderProfile) -> Result<(), String> {
    let mut session = open(args.device)?;
    // Verify a historical Trail Feel response before selecting profiles or changing recorder state.
    let _ = read_session_info(&mut session)?;
    if args.arm {
        let ack = exchange(&mut session, &encode_data_recorder_select_profile(profile))?;
        let active = decode_data_recorder_profile_ack(&ack)
            .map_err(|error| format!("unsupported historical recorder acknowledgement: {error}"))?;
        if active != profile {
            return Err(format!(
                "historical recorder profile mismatch: got {active:?}"
            ));
        }
        if let Some(div) = args.decimation {
            let _ = exchange(
                &mut session,
                &[PACKAGE_ID, DATA_RECORDER_REQUEST_COMMAND, 1, 4, div.get()],
            )?;
        }
        if let Some(flags) = args.trigger_flags.as_deref() {
            let mask = parse_contact_flags(flags)?;
            let request = encode_trail_contact_trigger_payload(mask, args.trigger_holdoff_ms);
            let _ = exchange(
                &mut session,
                &[
                    PACKAGE_ID,
                    DATA_RECORDER_REQUEST_COMMAND,
                    request[0],
                    request[1],
                    request[2],
                    request[3],
                    request[4],
                    request[5],
                ],
            )?;
        }
        if args.start {
            let _ = exchange(
                &mut session,
                &[PACKAGE_ID, DATA_RECORDER_REQUEST_COMMAND, 1, 1, 1],
            )?;
        }
        session.disconnect().map_err(|error| error.to_string())?;
        return Ok(());
    }
    if args.stop {
        let _ = exchange(
            &mut session,
            &[PACKAGE_ID, DATA_RECORDER_REQUEST_COMMAND, 1, 1, 0],
        )?;
    }
    if profile == DataRecorderProfile::TrailContactInput {
        download_contact(&mut session, &args.output)?;
        if let Some(path) = &args.csv {
            export_contact_csv(&args.output, path)?;
        }
    } else {
        download_trail(&mut session, &args.output)?;
    }
    session.disconnect().map_err(|error| error.to_string())
}

fn parse_contact_flags(value: &str) -> Result<ContactFlags, String> {
    if let Some(hex) = value.strip_prefix("0x") {
        let bits = u16::from_str_radix(hex, 16).map_err(|e| e.to_string())?;
        return ContactFlags::try_from_bits(bits)
            .ok_or_else(|| "unknown contact flag bits".to_owned());
    }
    if let Ok(bits) = value.parse::<u16>() {
        return ContactFlags::try_from_bits(bits)
            .ok_or_else(|| "unknown contact flag bits".to_owned());
    }
    let mut result = ContactFlags::EMPTY;
    for name in value.split(',').map(str::trim) {
        let flag = match name.to_ascii_uppercase().as_str() {
            "AIRBORNE_CONFIRMED" => ContactFlags::AIRBORNE_CONFIRMED,
            "IMPACT_VERTICAL" => ContactFlags::IMPACT_VERTICAL,
            "IMPACT_HORIZONTAL" => ContactFlags::IMPACT_HORIZONTAL,
            "RUNAWAY_SPIN" => ContactFlags::RUNAWAY_SPIN,
            "OBSTACLE_BLOCKED" => ContactFlags::OBSTACLE_BLOCKED,
            "AIDED_ORIENTATION" => ContactFlags::AIDED_ORIENTATION,
            "LOW_SPEED_FLOOR" => ContactFlags::LOW_SPEED_FLOOR,
            "RESISTANCE_AMBIGUOUS" => ContactFlags::RESISTANCE_AMBIGUOUS,
            "APPARENT_MASS_VALID" => ContactFlags::APPARENT_MASS_VALID,
            "KA_UNCALIBRATED" => ContactFlags::KA_UNCALIBRATED,
            "AHRS_HOLD_REQUEST" => ContactFlags::AHRS_HOLD_REQUEST,
            "POST_TIMEOUT_REACQUIRE_READY" => ContactFlags::POST_TIMEOUT_REACQUIRE_READY,
            _ => return Err(format!("unknown contact flag: {name}")),
        };
        result |= flag;
    }
    Ok(result)
}

fn export_contact_csv(input: &PathBuf, output: &PathBuf) -> Result<(), String> {
    let bytes = std::fs::read(input).map_err(|e| e.to_string())?;
    let header = TrailContactHeaderV1::decode_response(&bytes).map_err(|e| e.to_string())?;
    let count = usize::try_from(header.sample_count).map_err(|e| e.to_string())?;
    let mut csv = std::fs::File::create(output).map_err(|e| e.to_string())?;
    writeln!(csv, "device_time_us,flags,velocity_m_s,accel_m_s2").map_err(|e| e.to_string())?;
    for chunk in bytes
        .get(TRAIL_CONTACT_HEADER_BYTES..)
        .unwrap_or_default()
        .chunks_exact(TRAIL_CONTACT_SAMPLE_BYTES)
        .take(count)
    {
        let sample = TrailContactSampleV1::decode(chunk).map_err(|e| e.to_string())?;
        writeln!(
            csv,
            "{},{},{},{}",
            sample.ts_us,
            sample.flags.bits(),
            sample.v_vesc_m_s,
            sample.a_free_raw_m_s2.unwrap_or(f32::NAN)
        )
        .map_err(|e| e.to_string())?;
    }
    Ok(())
}

fn download_contact(session: &mut VescSession, path: &PathBuf) -> Result<(), String> {
    let header = exchange(session, &[PACKAGE_ID, DATA_RECORDER_REQUEST_COMMAND, 2, 1])?;
    let header = TrailContactHeaderV1::decode_response(&header)
        .map_err(|error| format!("invalid historical contact recorder header: {error}"))?;
    let mut output =
        Vec::with_capacity(TRAIL_CONTACT_HEADER_BYTES.saturating_add(
            (header.sample_count as usize).saturating_mul(TRAIL_CONTACT_SAMPLE_BYTES),
        ));
    output.extend_from_slice(&header.encode_response());
    let count = usize::try_from(header.sample_count).map_err(|error| error.to_string())?;
    let mut offset = 0_u32;
    while output.len()
        < TRAIL_CONTACT_HEADER_BYTES
            .saturating_add(count.saturating_mul(TRAIL_CONTACT_SAMPLE_BYTES))
    {
        let offset_bytes = offset.to_be_bytes();
        let response = exchange(
            session,
            &[
                PACKAGE_ID,
                DATA_RECORDER_REQUEST_COMMAND,
                2,
                2,
                offset_bytes[0],
                offset_bytes[1],
                offset_bytes[2],
                offset_bytes[3],
            ],
        )?;
        let payload = app_data_body(&response, 43)?;
        if payload.len() < 4 {
            return Err("short historical contact data page".to_owned());
        }
        let got_offset = u32::from_be_bytes([payload[0], payload[1], payload[2], payload[3]]);
        let bytes = &payload[4..];
        if got_offset != offset
            || bytes.is_empty()
            || !bytes.len().is_multiple_of(TRAIL_CONTACT_SAMPLE_BYTES)
        {
            return Err("invalid historical contact data page".to_owned());
        }
        for chunk in bytes.chunks_exact(TRAIL_CONTACT_SAMPLE_BYTES) {
            TrailContactSampleV1::decode(chunk).map_err(|error| error.to_string())?;
        }
        output.extend_from_slice(bytes);
        offset = offset.saturating_add(
            u32::try_from(bytes.len() / TRAIL_CONTACT_SAMPLE_BYTES)
                .map_err(|error| error.to_string())?,
        );
    }
    output.truncate(
        TRAIL_CONTACT_HEADER_BYTES.saturating_add(count.saturating_mul(TRAIL_CONTACT_SAMPLE_BYTES)),
    );
    std::fs::write(path, output).map_err(|error| error.to_string())
}

fn download_trail(session: &mut VescSession, path: &PathBuf) -> Result<(), String> {
    let header_response = exchange(session, &[PACKAGE_ID, DATA_RECORDER_REQUEST_COMMAND, 2, 1])?;
    let header = TrailTuningHeaderV1::decode_response(&header_response)
        .map_err(|error| format!("invalid historical TrailTuning header: {error}"))?;
    let mut rows = Vec::new();
    let mut offset = 0_u32;
    while rows.len() < usize::try_from(header.sample_count).unwrap_or(usize::MAX) {
        let ob = offset.to_be_bytes();
        let response = exchange(
            session,
            &[
                PACKAGE_ID,
                DATA_RECORDER_REQUEST_COMMAND,
                2,
                2,
                ob[0],
                ob[1],
                ob[2],
                ob[3],
            ],
        )?;
        let payload = app_data_body(&response, 43)?;
        if payload.len() < 4
            || u32::from_be_bytes([payload[0], payload[1], payload[2], payload[3]]) != offset
        {
            return Err("invalid historical TrailTuning page offset".to_owned());
        }
        let bytes = &payload[4..];
        if bytes.is_empty() || !bytes.len().is_multiple_of(TRAIL_TUNING_SAMPLE_BYTES) {
            return Err("invalid historical TrailTuning page length".to_owned());
        }
        for chunk in bytes.chunks_exact(TRAIL_TUNING_SAMPLE_BYTES) {
            rows.push(TrailTuningSampleV1::decode(chunk).map_err(|error| error.to_string())?);
        }
        offset = u32::try_from(rows.len()).map_err(|error| error.to_string())?;
    }
    rows.truncate(usize::try_from(header.sample_count).unwrap_or(usize::MAX));
    let mut output =
        std::io::BufWriter::new(std::fs::File::create(path).map_err(|error| error.to_string())?);
    writeln!(
        output,
        "# profile=TrailTuning sample_rate_hz={} decimation={}",
        header.sample_rate_hz, header.decimation
    )
    .map_err(|error| error.to_string())?;
    writeln!(output, "device_time_us,mode,observer_valid,running,gate_mask,limit_mask,v_board_m_s,i_q_meas_a,a_load_m_s2,s_v,theta_load_active_deg,setpoint_active_deg,i_cmd_active_a,timestamp_ticks").map_err(|error| error.to_string())?;
    let first_tick = rows.first().map_or(0_u32, |sample| sample.timestamp_ticks);
    for sample in rows {
        let elapsed_us = u64::from(sample.timestamp_ticks.wrapping_sub(first_tick)) * 100;
        writeln!(
            output,
            "{elapsed_us},{},{},{},0x{:08x},0x{:08x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{}",
            u8::from(sample.mode),
            u8::from(sample.observer_valid),
            u8::from(sample.running()),
            sample.gate_mask,
            sample.limit_mask,
            sample.v_board_m_s,
            sample.i_q_meas_a,
            sample.a_load_m_s2,
            sample.s_v,
            sample.theta_load_active_deg,
            sample.setpoint_active_deg,
            sample.i_cmd_active_a,
            sample.timestamp_ticks
        )
        .map_err(|error| error.to_string())?;
    }
    output.flush().map_err(|error| error.to_string())
}

fn app_data_body(response: &[u8], command: u8) -> Result<&[u8], String> {
    if response.len() < 2 || response[0] != PACKAGE_ID || response[1] != command {
        return Err(format!(
            "unsupported historical recorder response: {response:02x?}"
        ));
    }
    Ok(&response[2..])
}

#[cfg(test)]
mod tests {
    use super::{TrailConfigV1, app_data_body, update_config_from_response};

    #[test]
    fn rejects_wrong_recorder_protocol_before_consuming_payload() {
        assert!(app_data_body(&[101, 43, 0, 0, 0, 0], 43).is_ok());
        assert!(app_data_body(&[101, 31, 0, 0, 0, 0], 43).is_err());
        assert!(app_data_body(&[101], 43).is_err());
    }

    #[test]
    fn unsupported_config_response_is_rejected_before_write() {
        let mut writes = 0;
        let result = update_config_from_response(&[101, 31, 0, 0], |_: TrailConfigV1| {
            writes += 1;
            Ok(Vec::new())
        });
        assert!(result.is_err());
        assert_eq!(writes, 0);
    }
}
