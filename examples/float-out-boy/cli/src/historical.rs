//! Commands for historical Trail Feel and Contact firmware protocols.
//!
//! These subcommands require the matching historical package firmware and must not be read as
//! current Float Out Boy commands.

use std::io::Write as _;
use std::num::{NonZeroU8, NonZeroU16};
use std::path::{Path, PathBuf};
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
use float_out_boy_protocol::trail_presets::TrailRidePreset;
use float_out_boy_protocol::trail_telemetry::{
    DATA_RECORDER_REQUEST_COMMAND, DataRecorderProfile, TRAIL_TUNING_SAMPLE_BYTES,
    TrailSessionInfoV1, TrailTelemetryV1, TrailTuningHeaderV1, TrailTuningSampleV1,
    decode_data_recorder_profile_ack, encode_data_recorder_select_profile,
    encode_trail_session_info_request, encode_trail_telemetry_request,
};
use vescpkg_client::{DeviceArgs, DeviceTarget, VescSession, open_vesc_session};

use crate::FobError;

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

#[derive(Debug, Clone, PartialEq, Eq)]
struct CaptureRequest {
    output: PathBuf,
    samples: NonZeroU16,
    interval: Duration,
    device: DeviceTarget,
}

impl CaptureArgs {
    fn try_into_request(self) -> Result<CaptureRequest, FobError> {
        let samples = NonZeroU16::new(self.samples)
            .ok_or_else(|| FobError::invalid_input("--samples must be greater than zero"))?;
        let device = self
            .device
            .try_into_target()
            .map_err(FobError::DeviceTarget)?;
        Ok(CaptureRequest {
            output: self.output,
            samples,
            interval: Duration::from_millis(u64::from(self.interval_ms)),
            device,
        })
    }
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
    decimation: Option<NonZeroU8>,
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ContactTriggerConfig {
    flags: ContactFlags,
    holdoff_ms: u16,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum DumpMode {
    Arm {
        start: bool,
        decimation: Option<NonZeroU8>,
        trigger: Option<ContactTriggerConfig>,
    },
    Download {
        stop_first: bool,
        output: PathBuf,
        csv_export: Option<PathBuf>,
    },
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct DumpRequest {
    device: DeviceTarget,
    mode: DumpMode,
}

impl DumpArgs {
    fn try_into_request(self, profile: DataRecorderProfile) -> Result<DumpRequest, FobError> {
        let mode = if self.arm {
            let trigger = self
                .trigger_flags
                .as_deref()
                .map(parse_contact_flags)
                .transpose()?
                .map(|flags| ContactTriggerConfig {
                    flags,
                    holdoff_ms: self.trigger_holdoff_ms,
                });
            DumpMode::Arm {
                start: self.start,
                decimation: self.decimation,
                trigger,
            }
        } else {
            if profile == DataRecorderProfile::TrailTuning && self.csv.is_some() {
                return Err(FobError::invalid_input(
                    "--csv is only supported with contact-dump",
                ));
            }
            if self.csv.as_ref() == Some(&self.output) {
                return Err(FobError::invalid_input(
                    "--csv output path cannot match dump output path",
                ));
            }
            DumpMode::Download {
                stop_first: self.stop,
                output: self.output,
                csv_export: self.csv,
            }
        };
        let device = self
            .device
            .try_into_target()
            .map_err(FobError::DeviceTarget)?;
        Ok(DumpRequest { device, mode })
    }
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

impl From<TrailPreset> for TrailRidePreset {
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

#[derive(Debug, Clone, Copy, PartialEq)]
struct KaPriorSeed {
    torque_constant_nm_per_a: f32,
    wheel_radius_m: Option<f32>,
}

#[derive(Debug, Clone, PartialEq)]
struct TrailConfigPatch {
    reset_defaults: bool,
    preset: Option<TrailRidePreset>,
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
    mass_kg: Option<f32>,
    torque_constant: Option<f32>,
    ka_prior_seed: Option<KaPriorSeed>,
}

#[derive(Debug, Clone, PartialEq)]
enum TrailConfigAction {
    Read,
    Update(Box<TrailConfigPatch>),
}

#[derive(Debug, Clone, PartialEq)]
struct TrailConfigRequest {
    device: DeviceTarget,
    action: TrailConfigAction,
}

fn validate_optional_finite(flag: &'static str, value: Option<f32>) -> Result<(), FobError> {
    if let Some(v) = value
        && !v.is_finite()
    {
        return Err(FobError::invalid_input(format!("{flag} must be finite")));
    }
    Ok(())
}

impl TrailConfigArgs {
    #[expect(
        clippy::too_many_lines,
        reason = "Validating all TrailConfigArgs fields upfront keeps invalid flags from opening a device session."
    )]
    fn try_into_request(self) -> Result<TrailConfigRequest, FobError> {
        for (flag, value) in [
            ("--aided-ahrs-strength", self.aided_ahrs_strength),
            ("--slip-tc-threshold", self.slip_tc_threshold),
            ("--slip-tc-derate", self.slip_tc_derate),
            ("--hv-margin-v", self.hv_margin_v),
            ("--ff-load-gain", self.ff_load_gain),
            ("--ff-hit-gain", self.ff_hit_gain),
            ("--wheel-radius-m", self.wheel_radius_m),
            ("--a-rr", self.a_rr),
            ("--aero-drag", self.aero_drag),
            ("--tau-s", self.tau_s),
            ("--load-gain-up", self.load_gain_up),
            ("--load-gain-down", self.load_gain_down),
            ("--load-bump-gain", self.load_bump_gain),
            ("--k-v", self.k_v),
            ("--deadband", self.deadband),
            ("--theta-load-max-up", self.theta_load_max_up),
            ("--theta-load-max-down", self.theta_load_max_down),
            ("--rate-deg-s", self.rate_deg_s),
            ("--release-rate-deg-s", self.release_rate_deg_s),
            (
                "--theta-load-reversal-boost",
                self.theta_load_reversal_boost,
            ),
            ("--load-speed-boost", self.load_speed_boost),
            ("--load-steep-ramp", self.load_steep_ramp),
            ("--min-speed-m-s", self.min_speed_m_s),
            ("--mass-kg", self.mass_kg),
            ("--torque-constant", self.torque_constant),
        ] {
            validate_optional_finite(flag, value)?;
        }

        let physics = self.wheel_diameter_m.is_some()
            || self.motor_poles.is_some()
            || self.gear_ratio.is_some()
            || self.flux_linkage_wb.is_some();
        let ka_prior_seed = if self.seed_ka_prior {
            let poles = self
                .motor_poles
                .ok_or_else(|| FobError::invalid_input("--seed-ka-prior requires --motor-poles"))?;
            let flux = self.flux_linkage_wb.ok_or_else(|| {
                FobError::invalid_input("--seed-ka-prior requires --flux-linkage-wb")
            })?;
            let ratio = self.gear_ratio.unwrap_or(1.0);
            if poles < 2 || !flux.is_finite() || flux <= 0.001 || !ratio.is_finite() || ratio <= 0.0
            {
                return Err(FobError::invalid_input(
                    "invalid physics inputs for --seed-ka-prior",
                ));
            }
            let wheel_radius_m = if let Some(diameter) = self.wheel_diameter_m {
                if !diameter.is_finite() || diameter <= 0.0 {
                    return Err(FobError::invalid_input(
                        "invalid physics inputs for --seed-ka-prior",
                    ));
                }
                Some(diameter * 0.5)
            } else {
                None
            };
            Some(KaPriorSeed {
                torque_constant_nm_per_a: 0.75 * f32::from(poles) * flux * ratio,
                wheel_radius_m,
            })
        } else if physics {
            return Err(FobError::invalid_input(
                "physics inputs require --seed-ka-prior",
            ));
        } else {
            None
        };

        let has_update = self.reset_defaults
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
            || self.mass_kg.is_some()
            || self.torque_constant.is_some()
            || ka_prior_seed.is_some();

        let action = if has_update {
            TrailConfigAction::Update(Box::new(TrailConfigPatch {
                reset_defaults: self.reset_defaults,
                preset: self.preset.map(TrailRidePreset::from),
                gains_enable: self.gains_enable,
                unloaded_spinup_cap: self.unloaded_spinup_cap,
                airborne_iq_cap: self.airborne_iq_cap,
                early_hv_pushback: self.early_hv_pushback,
                aided_ahrs: self.aided_ahrs,
                aided_ahrs_strength: self.aided_ahrs_strength,
                slip_tc: self.slip_tc,
                slip_tc_threshold: self.slip_tc_threshold,
                slip_tc_derate: self.slip_tc_derate,
                auto_calibrate_ka: self.auto_calibrate_ka,
                hv_margin_v: self.hv_margin_v,
                ff_load_gain: self.ff_load_gain,
                ff_hit_gain: self.ff_hit_gain,
                calibration_id: self.calibration_id,
                wheel_radius_m: self.wheel_radius_m,
                a_rr: self.a_rr,
                aero_drag: self.aero_drag,
                tau_s: self.tau_s,
                load_gain_up: self.load_gain_up,
                load_gain_down: self.load_gain_down,
                load_bump_gain: self.load_bump_gain,
                k_v: self.k_v,
                deadband: self.deadband,
                theta_load_max_up: self.theta_load_max_up,
                theta_load_max_down: self.theta_load_max_down,
                rate_deg_s: self.rate_deg_s,
                release_rate_deg_s: self.release_rate_deg_s,
                theta_load_reversal_boost: self.theta_load_reversal_boost,
                load_speed_boost: self.load_speed_boost,
                load_steep_ramp: self.load_steep_ramp,
                min_speed_m_s: self.min_speed_m_s,
                mass_kg: self.mass_kg,
                torque_constant: self.torque_constant,
                ka_prior_seed,
            }))
        } else {
            TrailConfigAction::Read
        };

        let device = self
            .device
            .try_into_target()
            .map_err(FobError::DeviceTarget)?;
        Ok(TrailConfigRequest { device, action })
    }
}

impl TrailConfigPatch {
    fn apply_to(&self, current: TrailConfigV1) -> TrailConfigV1 {
        let mut next = if self.reset_defaults {
            TrailConfigV1::DEFAULT
        } else {
            current
        };
        macro_rules! set {
            ($arg:ident, $field:ident) => {
                if let Some(v) = self.$arg {
                    next.$field = v;
                }
            };
        }
        set!(gains_enable, gains_enable);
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
        set!(load_gain_up, load_gain_up_deg_per_m_s2);
        if let Some(preset) = self.preset {
            next = preset.apply_to(next);
        }
        set!(load_gain_down, load_gain_down_deg_per_m_s2);
        set!(load_bump_gain, load_bump_gain_deg_per_m_s2);
        set!(k_v, load_velocity_damping_deg_per_m_s);
        set!(deadband, load_deadband_m_s2);
        set!(theta_load_max_up, theta_load_max_up_deg);
        set!(theta_load_max_down, theta_load_max_down_deg);
        set!(rate_deg_s, theta_load_rate_deg_per_s);
        set!(release_rate_deg_s, theta_load_release_rate_deg_per_s);
        set!(theta_load_reversal_boost, theta_load_reversal_boost);
        set!(load_speed_boost, load_speed_boost);
        set!(load_steep_ramp, load_steep_ramp);
        set!(min_speed_m_s, min_speed_m_s);
        set!(mass_kg, mass_kg);
        set!(torque_constant, torque_constant_nm_per_a);
        if let Some(seed) = self.ka_prior_seed {
            if let Some(radius) = seed.wheel_radius_m {
                next.wheel_radius_m = radius;
            }
            next.torque_constant_nm_per_a = seed.torque_constant_nm_per_a;
        }
        next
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

fn open(device: &DeviceTarget) -> Result<VescSession, FobError> {
    open_vesc_session(device).map_err(FobError::from)
}

fn exchange(session: &mut VescSession, request: &[u8]) -> Result<Vec<u8>, FobError> {
    session
        .app_data_exchange_with_timeout(request, TIMEOUT)
        .map_err(FobError::from)
}

fn trail_config(args: TrailConfigArgs) -> Result<(), FobError> {
    let request = args.try_into_request()?;
    let mut session = open(&request.device)?;
    let response = exchange(&mut session, &encode_get_trail_config_request())?;
    match request.action {
        TrailConfigAction::Update(patch) => {
            let ack = update_config_from_response(&response, |current| {
                let next = patch.apply_to(current);
                next.validate().map_err(|error| {
                    FobError::trail_config("invalid historical Trail Feel config", error)
                })?;
                let next = TrailConfigV1::decode(&next.encode()).map_err(|error| {
                    FobError::trail_config("invalid historical Trail Feel config update", error)
                })?;
                exchange(&mut session, &encode_set_trail_config_request(&next))
            })?;
            let (status, active) = decode_set_trail_config_response(&ack).map_err(|error| {
                FobError::trail_config(
                    "invalid historical Trail Feel config acknowledgement",
                    error,
                )
            })?;
            println!(
                "historical trail config: status={status:?}\n{}",
                format_trail_config_summary(&active)
            );
        }
        TrailConfigAction::Read => {
            let current = decode_get_trail_config_response(&response).map_err(|error| {
                FobError::trail_config("unsupported historical Trail Feel config response", error)
            })?;
            println!(
                "historical trail config:\n{}",
                format_trail_config_summary(&current)
            );
        }
    }
    session.disconnect().map_err(FobError::from)
}

fn update_config_from_response(
    response: &[u8],
    mut write_config: impl FnMut(TrailConfigV1) -> Result<Vec<u8>, FobError>,
) -> Result<Vec<u8>, FobError> {
    let current = decode_get_trail_config_response(response).map_err(|error| {
        FobError::trail_config("unsupported historical Trail Feel config response", error)
    })?;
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
    let preset = TrailRidePreset::detect(cfg).map_or("custom", TrailRidePreset::name);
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

fn read_session_info(session: &mut VescSession) -> Result<TrailSessionInfoV1, FobError> {
    let response = exchange(session, &encode_trail_session_info_request())?;
    TrailSessionInfoV1::decode_response(&response).map_err(|error| {
        FobError::trail_telemetry("unsupported historical Trail Feel session response", error)
    })
}

fn collect_trail_samples(
    session: &mut VescSession,
    sample_count: u16,
    interval: Duration,
) -> Result<Vec<(Duration, TrailTelemetryV1)>, FobError> {
    let mut samples = Vec::with_capacity(usize::from(sample_count));
    let started = Instant::now();
    for index in 0..sample_count {
        let response = exchange(session, &encode_trail_telemetry_request())?;
        let telemetry = TrailTelemetryV1::decode_response(&response).map_err(|error| {
            FobError::trail_telemetry("unsupported historical TrailTelemetry response", error)
        })?;
        samples.push((started.elapsed(), telemetry));
        if index + 1 < sample_count {
            thread::sleep(interval);
        }
    }
    Ok(samples)
}

fn trail_log(args: CaptureArgs) -> Result<(), FobError> {
    let request = args.try_into_request()?;
    let mut session = open(&request.device)?;
    let info = read_session_info(&mut session)?;
    let mut output =
        std::io::BufWriter::new(std::fs::File::create(&request.output).map_err(|error| {
            FobError::io(
                format!("failed to create `{}`", request.output.display()),
                error,
            )
        })?);
    let sample_count = request.samples.get();
    let samples = collect_trail_samples(&mut session, sample_count, request.interval)?;
    writeln!(
        output,
        "# schema_version={} mode={:?} calibration_id={} config_crc32=0x{:08x} wheel_radius_m={} mass_kg={} torque_constant_nm_per_a={} observer_tau_s={} k_a={} theta_max_deg={}",
        info.schema_version,
        info.mode,
        info.calibration_id,
        info.config_crc32.as_u32(),
        info.wheel_radius_m,
        info.mass_kg,
        info.torque_constant_nm_per_a,
        info.observer_tau_s,
        info.load_gain_deg_per_m_s2,
        info.theta_load_max_deg
    )?;
    writeln!(
        output,
        "{}",
        float_out_boy_protocol::trail_telemetry::TRAIL_LOG_CSV_HEADER
    )?;
    for (elapsed, telemetry) in samples {
        writeln!(
            output,
            "{},{},{},{},{},{},{},{},{},0x{:08x},0x{:08x},0x{:08x},0x{:08x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},0x{:08x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{},{},{:.6}",
            elapsed.as_millis(),
            telemetry.device_time_us,
            telemetry.imu_seq,
            telemetry.main_seq,
            telemetry.motor_sample_age_ms,
            telemetry.interval_sample_count,
            u8::from(telemetry.mode),
            u8::from(telemetry.observer_valid()),
            telemetry.ride_state_raw,
            telemetry.gate_mask,
            telemetry.limit_mask,
            telemetry.latched_gate_mask,
            telemetry.latched_limit_mask,
            telemetry.v_vesc_m_s,
            telemetry.gyro_axle_rad_s,
            telemetry.v_board_m_s,
            telemetry.i_q_meas_a,
            telemetry.a_meas_board_m_s2,
            telemetry.a_free_board_m_s2,
            telemetry.a_load_m_s2,
            telemetry.s_v,
            telemetry.theta_load_active_deg,
            telemetry.setpoint_active_deg,
            telemetry.i_cmd_active_a,
            telemetry.a_load_min_m_s2,
            telemetry.a_load_max_m_s2,
            telemetry.i_q_meas_min_a,
            telemetry.i_q_meas_max_a,
            telemetry.theta_load_peak_abs_deg,
            telemetry.experiments_valid_mask,
            telemetry.accel_norm_g,
            telemetry.accel_norm_min_g,
            telemetry.f_z_world_mps2,
            telemetry.f_z_world_max_mps2,
            telemetry.slip_imu_mps2,
            telemetry.curvature_grad_rate,
            telemetry.pitch_aided_deg,
            telemetry.roll_aided_deg,
            telemetry.pitch_unaided_deg,
            telemetry.roll_unaided_deg,
            telemetry.rls_k_a_est,
            telemetry.rls_a_rr_est,
            telemetry.rls_k_v_est,
            telemetry.r_pack_ohm,
            telemetry.r_s_est_ohm,
            telemetry.foc_duty_pred,
            (telemetry.source_quality & 31)
                .checked_sub(1)
                .map_or_else(String::new, |age| age.to_string()),
            telemetry.source_quality,
            telemetry.optional_current_a
        )?;
    }
    output.flush()?;
    session.disconnect().map_err(FobError::from)
}

#[derive(Debug, Default)]
struct ContactLogTotals {
    control_ticks: u64,
    unloaded_spin_episodes: u64,
    airborne_episodes: u64,
    obstacle_episodes_total: u64,
    obstacle_episodes_ge_80ms: u64,
    obstacle_max_episode_ms: u16,
    unloaded_spin_max_episode_ms: u16,
    reset_transitions: u64,
    last_reset_generation: Option<u16>,
}

impl ContactLogTotals {
    fn record(&mut self, telemetry: &TrailContactTelemetryV1) {
        self.control_ticks = self
            .control_ticks
            .saturating_add(u64::from(telemetry.interval_sample_count));
        self.unloaded_spin_episodes = self
            .unloaded_spin_episodes
            .saturating_add(u64::from(telemetry.unloaded_spin_episodes));
        self.airborne_episodes = self
            .airborne_episodes
            .saturating_add(u64::from(telemetry.airborne_episodes));
        self.obstacle_episodes_total = self
            .obstacle_episodes_total
            .saturating_add(u64::from(telemetry.obstacle_episodes_total));
        self.obstacle_episodes_ge_80ms = self
            .obstacle_episodes_ge_80ms
            .saturating_add(u64::from(telemetry.obstacle_episodes_ge_80ms));
        self.obstacle_max_episode_ms = self
            .obstacle_max_episode_ms
            .max(telemetry.obstacle_max_episode_ms);
        self.unloaded_spin_max_episode_ms = self
            .unloaded_spin_max_episode_ms
            .max(telemetry.unloaded_spin_max_episode_ms);
        if self
            .last_reset_generation
            .is_some_and(|previous| previous != telemetry.reset_generation)
        {
            self.reset_transitions = self.reset_transitions.saturating_add(1);
        }
        self.last_reset_generation = Some(telemetry.reset_generation);
    }
}

fn contact_log(args: CaptureArgs) -> Result<(), FobError> {
    let request = args.try_into_request()?;
    let mut session = open(&request.device)?;
    let info = read_session_info(&mut session)?;
    let mut output =
        std::io::BufWriter::new(std::fs::File::create(&request.output).map_err(|error| {
            FobError::io(
                format!("failed to create `{}`", request.output.display()),
                error,
            )
        })?);
    writeln!(
        output,
        "# command=48 mode={:?} config_crc32=0x{:08x} wheel_radius_m={} mass_kg={} torque_constant_nm_per_a={}",
        info.mode,
        info.config_crc32.as_u32(),
        info.wheel_radius_m,
        info.mass_kg,
        info.torque_constant_nm_per_a
    )?;
    writeln!(
        output,
        "host_elapsed_ms,device_time_us,interval_sample_count,reset_generation,regime_latest,valid_latest,flags_latest,flags_latched,normal_load_g_latest,obstacle_memory_latest,traction_coupling_min,runaway_spin_max,obstacle_contact_max,admittance_excess_max_mps2,slip_med_max_mps2,kinematics_aid_trust_latest,apparent_mass_ratio_latest,unloaded_spin_episodes,airborne_episodes,obstacle_episodes_total,obstacle_episodes_ge_80ms,obstacle_max_episode_ms,unloaded_spin_max_episode_ms"
    )?;
    let started = Instant::now();
    let mut totals = ContactLogTotals::default();
    let sample_count = request.samples.get();
    for index in 0..sample_count {
        let response = exchange(&mut session, &encode_trail_contact_telemetry_request())?;
        let telemetry = TrailContactTelemetryV1::decode_response(&response).map_err(|error| {
            FobError::trail_contact(
                "unsupported historical TrailContactTelemetry response",
                error,
            )
        })?;
        totals.record(&telemetry);
        writeln!(
            output,
            "{},{},{},{},{},{},0x{:04x},0x{:04x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{},{},{},{},{},{}",
            started.elapsed().as_millis(),
            telemetry.device_time_us,
            telemetry.interval_sample_count,
            telemetry.reset_generation,
            u8::from(telemetry.regime_latest),
            u8::from(telemetry.valid_latest),
            telemetry.flags_latest.bits(),
            telemetry.flags_latched.bits(),
            telemetry.normal_load_g_latest,
            telemetry.obstacle_memory_latest,
            telemetry.traction_coupling_min,
            telemetry.runaway_spin_max,
            telemetry.obstacle_contact_max,
            telemetry.admittance_excess_max_mps2,
            telemetry.slip_med_max_mps2,
            telemetry.kinematics_aid_trust_latest,
            telemetry.apparent_mass_ratio_latest,
            telemetry.unloaded_spin_episodes,
            telemetry.airborne_episodes,
            telemetry.obstacle_episodes_total,
            telemetry.obstacle_episodes_ge_80ms,
            telemetry.obstacle_max_episode_ms,
            telemetry.unloaded_spin_max_episode_ms
        )?;
        if index + 1 < sample_count {
            thread::sleep(request.interval);
        }
    }
    output.flush()?;
    println!(
        "contact log: polls={} control_ticks={} spin_ep={} (max_ms={}) air_ep={} obs_ep={} (ge_80ms={} max_ms={}) resets={} (gen={}) output={}",
        sample_count,
        totals.control_ticks,
        totals.unloaded_spin_episodes,
        totals.unloaded_spin_max_episode_ms,
        totals.airborne_episodes,
        totals.obstacle_episodes_total,
        totals.obstacle_episodes_ge_80ms,
        totals.obstacle_max_episode_ms,
        totals.reset_transitions,
        totals.last_reset_generation.unwrap_or_default(),
        request.output.display()
    );
    session.disconnect().map_err(FobError::from)
}

fn trail_dump(args: DumpArgs) -> Result<(), FobError> {
    recorder(args, DataRecorderProfile::TrailTuning)
}

fn contact_dump(args: DumpArgs) -> Result<(), FobError> {
    recorder(args, DataRecorderProfile::TrailContactInput)
}

fn recorder(args: DumpArgs, profile: DataRecorderProfile) -> Result<(), FobError> {
    let request = args.try_into_request(profile)?;
    let mut session = open(&request.device)?;
    // Verify a historical Trail Feel response before selecting profiles or changing recorder state.
    let _ = read_session_info(&mut session)?;
    match request.mode {
        DumpMode::Arm {
            start,
            decimation,
            trigger,
        } => {
            let ack = exchange(&mut session, &encode_data_recorder_select_profile(profile))?;
            let active = decode_data_recorder_profile_ack(&ack).map_err(|error| {
                FobError::data_recorder_profile(
                    "unsupported historical recorder acknowledgement",
                    error,
                )
            })?;
            if active != profile {
                return Err(FobError::invalid_input(format!(
                    "historical recorder profile mismatch: got {active:?}"
                )));
            }
            if let Some(div) = decimation {
                let _ = exchange(
                    &mut session,
                    &[PACKAGE_ID, DATA_RECORDER_REQUEST_COMMAND, 1, 4, div.get()],
                )?;
            }
            if let Some(cfg) = trigger {
                let payload = encode_trail_contact_trigger_payload(cfg.flags, cfg.holdoff_ms);
                let mut request = [PACKAGE_ID, DATA_RECORDER_REQUEST_COMMAND, 0, 0, 0, 0, 0, 0];
                request[2..].copy_from_slice(&payload);
                let _ = exchange(&mut session, &request)?;
            }
            if start {
                let _ = exchange(
                    &mut session,
                    &[PACKAGE_ID, DATA_RECORDER_REQUEST_COMMAND, 1, 1, 1],
                )?;
            }
        }
        DumpMode::Download {
            stop_first,
            output,
            csv_export,
        } => {
            if stop_first {
                let _ = exchange(
                    &mut session,
                    &[PACKAGE_ID, DATA_RECORDER_REQUEST_COMMAND, 1, 1, 0],
                )?;
            }
            if profile == DataRecorderProfile::TrailContactInput {
                download_contact(&mut session, &output)?;
                if let Some(path) = &csv_export {
                    export_contact_csv(&output, path)?;
                }
            } else {
                download_trail(&mut session, &output)?;
            }
        }
    }
    session.disconnect().map_err(FobError::from)
}

fn parse_contact_flags(value: &str) -> Result<ContactFlags, FobError> {
    if let Some(hex) = value.strip_prefix("0x") {
        let bits = u16::from_str_radix(hex, 16).map_err(|error| {
            FobError::parse_int(format!("invalid hex contact flags `{value}`"), error)
        })?;
        return ContactFlags::try_from_bits(bits)
            .ok_or_else(|| FobError::invalid_input("unknown contact flag bits"));
    }
    if let Ok(bits) = value.parse::<u16>() {
        return ContactFlags::try_from_bits(bits)
            .ok_or_else(|| FobError::invalid_input("unknown contact flag bits"));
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
            _ => {
                return Err(FobError::invalid_input(format!(
                    "unknown contact flag: {name}"
                )));
            }
        };
        result |= flag;
    }
    Ok(result)
}

fn export_contact_csv(input: &Path, output: &Path) -> Result<(), FobError> {
    let bytes = std::fs::read(input)
        .map_err(|error| FobError::io(format!("failed to read `{}`", input.display()), error))?;
    let header = TrailContactHeaderV1::decode_response(&bytes).map_err(|error| {
        FobError::trail_contact("invalid historical contact recorder header", error)
    })?;
    let count = usize::try_from(header.sample_count)?;
    let mut csv = std::fs::File::create(output)
        .map_err(|error| FobError::io(format!("failed to create `{}`", output.display()), error))?;
    writeln!(csv, "device_time_us,flags,velocity_m_s,accel_m_s2")?;
    for chunk in bytes
        .get(TRAIL_CONTACT_HEADER_BYTES..)
        .unwrap_or_default()
        .as_chunks::<TRAIL_CONTACT_SAMPLE_BYTES>()
        .0
        .iter()
        .take(count)
    {
        let sample = TrailContactSampleV1::decode(chunk)
            .map_err(|error| FobError::trail_contact("invalid historical contact sample", error))?;
        writeln!(
            csv,
            "{},{},{},{}",
            sample.ts_us,
            sample.flags.bits(),
            sample.v_vesc_m_s,
            sample.a_free_raw_m_s2.unwrap_or(f32::NAN)
        )?;
    }
    Ok(())
}

fn encode_recorder_page_request(offset: u32) -> [u8; 8] {
    let mut request = [PACKAGE_ID, DATA_RECORDER_REQUEST_COMMAND, 2, 2, 0, 0, 0, 0];
    request[4..].copy_from_slice(&offset.to_be_bytes());
    request
}

fn parse_recorder_page<'a, const SAMPLE_BYTES: usize>(
    response: &'a [u8],
    expected_offset: u32,
    kind: &str,
) -> Result<&'a [[u8; SAMPLE_BYTES]], FobError> {
    let payload = app_data_body(response, 43)?;
    let Some((offset_bytes, body)) = payload.split_first_chunk::<4>() else {
        return Err(FobError::invalid_input(format!(
            "short historical {kind} data page"
        )));
    };
    if u32::from_be_bytes(*offset_bytes) != expected_offset {
        return Err(FobError::invalid_input(format!(
            "invalid historical {kind} page offset"
        )));
    }
    match body.as_chunks::<SAMPLE_BYTES>() {
        (chunks, []) if !chunks.is_empty() => Ok(chunks),
        _ => Err(FobError::invalid_input(format!(
            "invalid historical {kind} page length"
        ))),
    }
}

fn download_contact(session: &mut VescSession, path: &Path) -> Result<(), FobError> {
    let header_bytes = exchange(session, &[PACKAGE_ID, DATA_RECORDER_REQUEST_COMMAND, 2, 1])?;
    let header = TrailContactHeaderV1::decode_response(&header_bytes).map_err(|error| {
        FobError::trail_contact("invalid historical contact recorder header", error)
    })?;
    let count = usize::try_from(header.sample_count)?;
    let total_bytes = count
        .checked_mul(TRAIL_CONTACT_SAMPLE_BYTES)
        .and_then(|sample_bytes| TRAIL_CONTACT_HEADER_BYTES.checked_add(sample_bytes))
        .ok_or_else(|| {
            FobError::invalid_input("contact sample count overflows host buffer length")
        })?;
    let mut output = Vec::with_capacity(total_bytes);
    output.extend_from_slice(&header.encode_response());
    let mut offset = 0_u32;
    while output.len() < total_bytes {
        let response = exchange(session, &encode_recorder_page_request(offset))?;
        let chunks =
            parse_recorder_page::<TRAIL_CONTACT_SAMPLE_BYTES>(&response, offset, "contact")?;
        for chunk in chunks {
            TrailContactSampleV1::decode(chunk).map_err(|error| {
                FobError::trail_contact("invalid historical contact sample", error)
            })?;
            output.extend_from_slice(chunk);
        }
        offset = offset.saturating_add(u32::try_from(chunks.len())?);
    }
    output.truncate(total_bytes);
    std::fs::write(path, output)
        .map_err(|error| FobError::io(format!("failed to write `{}`", path.display()), error))
}

fn download_trail(session: &mut VescSession, path: &Path) -> Result<(), FobError> {
    let header_response = exchange(session, &[PACKAGE_ID, DATA_RECORDER_REQUEST_COMMAND, 2, 1])?;
    let header = TrailTuningHeaderV1::decode_response(&header_response)?;
    let target_count = usize::try_from(header.sample_count)?;
    let mut rows = Vec::with_capacity(target_count);
    let mut offset = 0_u32;
    while rows.len() < target_count {
        let response = exchange(session, &encode_recorder_page_request(offset))?;
        let chunks =
            parse_recorder_page::<TRAIL_TUNING_SAMPLE_BYTES>(&response, offset, "TrailTuning")?;
        for chunk in chunks {
            rows.push(TrailTuningSampleV1::decode(chunk).map_err(|error| {
                FobError::trail_telemetry("invalid historical TrailTuning sample", error)
            })?);
        }
        offset = u32::try_from(rows.len())?;
    }
    rows.truncate(target_count);
    let mut output =
        std::io::BufWriter::new(std::fs::File::create(path).map_err(|error| {
            FobError::io(format!("failed to create `{}`", path.display()), error)
        })?);
    writeln!(
        output,
        "# profile=TrailTuning sample_rate_hz={} decimation={}",
        header.sample_rate_hz, header.decimation
    )?;
    writeln!(
        output,
        "device_time_us,mode,observer_valid,running,gate_mask,limit_mask,v_board_m_s,i_q_meas_a,a_load_m_s2,s_v,theta_load_active_deg,setpoint_active_deg,i_cmd_active_a,timestamp_ticks"
    )?;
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
        )?;
    }
    output.flush().map_err(FobError::from)
}

fn app_data_body(response: &[u8], command: u8) -> Result<&[u8], FobError> {
    let Some(([pkg, cmd], body)) = response.split_first_chunk::<2>() else {
        return Err(FobError::invalid_input(format!(
            "unsupported historical recorder response: {response:02x?}"
        )));
    };
    if *pkg != PACKAGE_ID || *cmd != command {
        return Err(FobError::invalid_input(format!(
            "unsupported historical recorder response: {response:02x?}"
        )));
    }
    Ok(body)
}

#[cfg(test)]
mod tests {
    use super::{
        CaptureArgs, DumpArgs, DumpMode, TrailConfigAction, TrailConfigArgs, TrailConfigV1,
        app_data_body, encode_recorder_page_request, parse_recorder_page,
        update_config_from_response,
    };
    use crate::{Cli, Command, HistoricalCommand};
    use clap::Parser;
    use float_out_boy_protocol::trail_contact::ContactFlags;
    use float_out_boy_protocol::trail_telemetry::DataRecorderProfile;

    #[test]
    fn rejects_wrong_recorder_protocol_before_consuming_payload() {
        assert!(app_data_body(&[101, 43, 0, 0, 0, 0], 43).is_ok());
        assert!(app_data_body(&[101, 31, 0, 0, 0, 0], 43).is_err());
        assert!(app_data_body(&[101], 43).is_err());
    }

    #[test]
    fn recorder_page_framing_validates_offset_alignment_and_nonempty_body() {
        assert_eq!(
            encode_recorder_page_request(0x0102_0304),
            [
                super::PACKAGE_ID,
                super::DATA_RECORDER_REQUEST_COMMAND,
                2,
                2,
                0x01,
                0x02,
                0x03,
                0x04,
            ]
        );
        let valid = [101, 43, 0, 0, 0, 5, 1, 2, 3, 4];
        let chunks = parse_recorder_page::<2>(&valid, 5, "test").expect("valid two-chunk page");
        assert_eq!(chunks, &[[1, 2], [3, 4]]);

        // Wrong offset
        assert!(parse_recorder_page::<2>(&valid, 6, "test").is_err());
        // Short header (< 4 offset bytes)
        assert!(parse_recorder_page::<2>(&[101, 43, 0, 0], 0, "test").is_err());
        // Empty payload after offset
        assert!(parse_recorder_page::<2>(&[101, 43, 0, 0, 0, 0], 0, "test").is_err());
        // Unaligned trailing byte
        assert!(parse_recorder_page::<2>(&[101, 43, 0, 0, 0, 0, 1, 2, 3], 0, "test").is_err());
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

    fn parse_trail_config_args(extra: &[&str]) -> TrailConfigArgs {
        let mut argv = vec!["vescpkg-fob", "historical", "trail-config"];
        argv.extend_from_slice(extra);
        match Cli::try_parse_from(argv).expect("clap parse").command {
            Command::Historical(HistoricalCommand::TrailConfig(parsed)) => parsed,
            other => panic!("unexpected command: {other:?}"),
        }
    }

    fn parse_dump_args(subcmd: &str, extra: &[&str]) -> DumpArgs {
        let mut argv = vec!["vescpkg-fob", "historical", subcmd];
        argv.extend_from_slice(extra);
        match Cli::try_parse_from(argv).expect("clap parse").command {
            Command::Historical(
                HistoricalCommand::ContactDump(parsed) | HistoricalCommand::TrailDump(parsed),
            ) => parsed,
            other => panic!("unexpected command: {other:?}"),
        }
    }

    fn parse_capture_args(extra: &[&str]) -> CaptureArgs {
        let mut argv = vec!["vescpkg-fob", "historical", "contact-log"];
        argv.extend_from_slice(extra);
        match Cli::try_parse_from(argv).expect("clap parse").command {
            Command::Historical(HistoricalCommand::ContactLog(parsed)) => parsed,
            other => panic!("unexpected command: {other:?}"),
        }
    }

    #[test]
    fn upfront_request_validation_rejects_bad_flags_before_session_open() {
        assert!(
            parse_capture_args(&["--samples", "0"])
                .try_into_request()
                .is_err()
        );
        assert!(
            parse_capture_args(&["--samples", "10"])
                .try_into_request()
                .is_ok()
        );

        let bad_flags = parse_dump_args(
            "contact-dump",
            &["--arm", "--trigger-flags", "NOT_A_REAL_FLAG"],
        );
        assert!(
            bad_flags
                .try_into_request(DataRecorderProfile::TrailContactInput)
                .is_err()
        );

        let good_arm = parse_dump_args(
            "contact-dump",
            &[
                "--arm",
                "--trigger-flags",
                "IMPACT_VERTICAL",
                "--trigger-holdoff-ms",
                "250",
            ],
        )
        .try_into_request(DataRecorderProfile::TrailContactInput)
        .expect("valid arm request");
        assert!(matches!(
            good_arm.mode,
            DumpMode::Arm {
                trigger: Some(cfg),
                ..
            } if cfg.flags == ContactFlags::IMPACT_VERTICAL && cfg.holdoff_ms == 250
        ));

        let csv_on_trail = parse_dump_args("trail-dump", &["--csv", "out.csv"]);
        assert!(
            csv_on_trail
                .try_into_request(DataRecorderProfile::TrailTuning)
                .is_err()
        );

        let read_req = parse_trail_config_args(&[])
            .try_into_request()
            .expect("empty trail-config reads");
        assert!(matches!(read_req.action, TrailConfigAction::Read));

        assert!(
            parse_trail_config_args(&["--motor-poles", "14"])
                .try_into_request()
                .is_err()
        );
        assert!(
            parse_trail_config_args(&["--seed-ka-prior", "--motor-poles", "14"])
                .try_into_request()
                .is_err()
        );
        assert!(
            parse_trail_config_args(&["--wheel-radius-m", "NaN"])
                .try_into_request()
                .is_err()
        );
    }
}
