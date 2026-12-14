use std::path::Path;
use std::process::ExitCode;
use std::time::Duration;

use crate::cli::{FobContactDumpArgs, FobContactLogArgs};
use crate::{deploy, package_install, package_transport};

#[derive(Debug, Clone, PartialEq, Eq)]
enum ContactDumpAction {
    Arm {
        trigger_mask: Option<float_out_boy_protocol::trail_telemetry::ContactFlags>,
        holdoff_ms: u16,
        start: bool,
    },
    Download {
        output: std::path::PathBuf,
        csv: Option<std::path::PathBuf>,
        stop_first: bool,
    },
}

impl FobContactDumpArgs {
    fn action(&self) -> Result<ContactDumpAction, String> {
        if self.arm {
            let trigger_mask = self
                .trigger_flags
                .as_deref()
                .map(parse_contact_flags)
                .transpose()?;
            Ok(ContactDumpAction::Arm {
                trigger_mask,
                holdoff_ms: self.trigger_holdoff_ms,
                start: self.start,
            })
        } else {
            Ok(ContactDumpAction::Download {
                output: self.output.clone(),
                csv: self.csv.clone(),
                stop_first: self.stop,
            })
        }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct ContactLogEpisodeSummary {
    total_samples: u64,
    unloaded_spin_episodes: u64,
    airborne_episodes: u64,
    obstacle_episodes_total: u64,
    obstacle_episodes_ge_80ms: u64,
    obstacle_max_episode_ms: u16,
    unloaded_spin_max_episode_ms: u16,
    reset_count: u64,
    last_reset_generation: u16,
    prev_reset_generation: Option<u16>,
}

impl ContactLogEpisodeSummary {
    fn push_sample(&mut self, sample: &deploy::FobContactLogSample) {
        let t = sample.telemetry();
        self.total_samples = self
            .total_samples
            .saturating_add(u64::from(t.interval_sample_count));
        self.unloaded_spin_episodes = self
            .unloaded_spin_episodes
            .saturating_add(u64::from(t.unloaded_spin_episodes));
        self.airborne_episodes = self
            .airborne_episodes
            .saturating_add(u64::from(t.airborne_episodes));
        self.obstacle_episodes_total = self
            .obstacle_episodes_total
            .saturating_add(u64::from(t.obstacle_episodes_total));
        self.obstacle_episodes_ge_80ms = self
            .obstacle_episodes_ge_80ms
            .saturating_add(u64::from(t.obstacle_episodes_ge_80ms));
        self.obstacle_max_episode_ms = self.obstacle_max_episode_ms.max(t.obstacle_max_episode_ms);
        self.unloaded_spin_max_episode_ms = self
            .unloaded_spin_max_episode_ms
            .max(t.unloaded_spin_max_episode_ms);
        if let Some(prev) = self.prev_reset_generation
            && t.reset_generation != prev
        {
            self.reset_count = self.reset_count.saturating_add(1);
        }
        self.prev_reset_generation = Some(t.reset_generation);
        self.last_reset_generation = t.reset_generation;
    }
}

#[cfg(test)]
fn summarize_contact_log_episodes(
    samples: &[deploy::FobContactLogSample],
) -> ContactLogEpisodeSummary {
    let mut summary = ContactLogEpisodeSummary::default();
    for sample in samples {
        summary.push_sample(sample);
    }
    summary
}

const CONTACT_LOG_CSV_HEADER: &str = "host_elapsed_ms,device_time_us,interval_sample_count,reset_generation,regime_latest,valid_latest,flags_latest,flags_latched,normal_load_g_latest,obstacle_memory_latest,traction_coupling_min,runaway_spin_max,obstacle_contact_max,admittance_excess_max_mps2,slip_med_max_mps2,kinematics_aid_trust_latest,apparent_mass_ratio_latest,unloaded_spin_episodes,airborne_episodes,obstacle_episodes_total,obstacle_episodes_ge_80ms,obstacle_max_episode_ms,unloaded_spin_max_episode_ms";

fn write_fob_contact_log_header(
    output: &mut impl std::io::Write,
    fw: package_transport::FirmwareVersion,
    info: float_out_boy_protocol::trail_telemetry::TrailSessionInfoV1,
) -> std::io::Result<()> {
    writeln!(
        output,
        "# command=48 firmware={}.{} mode={:?} config_crc32=0x{:08x} wheel_radius_m={} mass_kg={} torque_constant_nm_per_a={}",
        fw.major(),
        fw.minor(),
        info.mode,
        info.config_crc32.as_u32(),
        info.wheel_radius_m,
        info.mass_kg,
        info.torque_constant_nm_per_a,
    )?;
    writeln!(output, "{CONTACT_LOG_CSV_HEADER}")
}

fn write_fob_contact_log_row(
    output: &mut impl std::io::Write,
    sample: &deploy::FobContactLogSample,
) -> std::io::Result<()> {
    let t = sample.telemetry();
    writeln!(
        output,
        "{},{},{},{},{},{},0x{:04x},0x{:04x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{},{},{},{},{},{}",
        sample.elapsed().as_millis(),
        t.device_time_us,
        t.interval_sample_count,
        t.reset_generation,
        u8::from(t.regime_latest),
        u8::from(t.valid_latest),
        t.flags_latest.bits(),
        t.flags_latched.bits(),
        t.normal_load_g_latest,
        t.obstacle_memory_latest,
        t.traction_coupling_min,
        t.runaway_spin_max,
        t.obstacle_contact_max,
        t.admittance_excess_max_mps2,
        t.slip_med_max_mps2,
        t.kinematics_aid_trust_latest,
        t.apparent_mass_ratio_latest,
        t.unloaded_spin_episodes,
        t.airborne_episodes,
        t.obstacle_episodes_total,
        t.obstacle_episodes_ge_80ms,
        t.obstacle_max_episode_ms,
        t.unloaded_spin_max_episode_ms,
    )
}

#[cfg(test)]
fn write_fob_contact_log_csv(
    output: &mut impl std::io::Write,
    report: &deploy::FobContactLogReport,
) -> std::io::Result<()> {
    write_fob_contact_log_header(output, report.firmware_version(), report.session_info())?;
    for sample in report.samples() {
        write_fob_contact_log_row(output, sample)?;
    }
    output.flush()
}

struct ContactLogCsvSink<W: std::io::Write> {
    writer: W,
    summary: ContactLogEpisodeSummary,
}

impl<W: std::io::Write> ContactLogCsvSink<W> {
    fn start(
        mut writer: W,
        fw: package_transport::FirmwareVersion,
        info: float_out_boy_protocol::trail_telemetry::TrailSessionInfoV1,
        first_sample: &deploy::FobContactLogSample,
    ) -> std::io::Result<Self> {
        write_fob_contact_log_header(&mut writer, fw, info)?;
        write_fob_contact_log_row(&mut writer, first_sample)?;
        writer.flush()?;
        let mut summary = ContactLogEpisodeSummary::default();
        summary.push_sample(first_sample);
        Ok(Self { writer, summary })
    }

    fn push_sample(&mut self, sample: &deploy::FobContactLogSample) -> std::io::Result<()> {
        write_fob_contact_log_row(&mut self.writer, sample)?;
        self.writer.flush()?;
        self.summary.push_sample(sample);
        Ok(())
    }
}

fn print_fob_contact_log_summary(
    fw: package_transport::FirmwareVersion,
    polls_captured: usize,
    summary: &ContactLogEpisodeSummary,
    output_path: &Path,
) {
    println!(
        "contact log: firmware={}.{} polls={} control_ticks={} spin_ep={} (max_ms={}) air_ep={} obs_ep={} (ge_80ms={} max_ms={}) resets={} (gen={}) output={}",
        fw.major(),
        fw.minor(),
        polls_captured,
        summary.total_samples,
        summary.unloaded_spin_episodes,
        summary.unloaded_spin_max_episode_ms,
        summary.airborne_episodes,
        summary.obstacle_episodes_total,
        summary.obstacle_episodes_ge_80ms,
        summary.obstacle_max_episode_ms,
        summary.reset_count,
        summary.last_reset_generation,
        output_path.display(),
    );
}

pub(in crate::cli) fn run_fob_contact_log(command: FobContactLogArgs) -> ExitCode {
    let sink: std::cell::RefCell<Option<ContactLogCsvSink<std::io::BufWriter<std::fs::File>>>> =
        std::cell::RefCell::new(None);
    let outcome =
        match deploy::run_fob_contact_log_stream(
            match command.device.clone().try_into_loopback_target() {
                Ok(target) => target,
                Err(error) => {
                    eprintln!("contact log failed: {error}");
                    return ExitCode::FAILURE;
                }
            },
            usize::from(command.samples.get()),
            Duration::from_millis(u64::from(command.interval_ms.get())),
            |fw, info, first_sample| {
                let file = std::fs::File::create(&command.output).map_err(|error| {
                    deploy::DeployError::Transport(package_install::PackageInstallError::Io(
                        format!("failed to create {}: {error}", command.output.display()),
                    ))
                })?;
                let writer = std::io::BufWriter::new(file);
                let created =
                    ContactLogCsvSink::start(writer, fw, info, first_sample).map_err(|error| {
                        deploy::DeployError::Transport(package_install::PackageInstallError::Io(
                            format!("failed to write {}: {error}", command.output.display()),
                        ))
                    })?;
                *sink.borrow_mut() = Some(created);
                Ok(())
            },
            |sample| {
                let mut guard = sink.borrow_mut();
                let active = guard.as_mut().ok_or_else(|| {
                    deploy::DeployError::Transport(package_install::PackageInstallError::Io(
                        "contact log stream delivered sample before start".to_owned(),
                    ))
                })?;
                active.push_sample(sample).map_err(|error| {
                    deploy::DeployError::Transport(package_install::PackageInstallError::Io(
                        format!("failed to write {}: {error}", command.output.display()),
                    ))
                })
            },
        ) {
            Ok(outcome) => outcome,
            Err(error) => {
                eprintln!("contact log failed: {error}");
                return ExitCode::from(1);
            }
        };

    let summary = sink.into_inner().map(|s| s.summary).unwrap_or_default();
    print_fob_contact_log_summary(
        outcome.firmware_version,
        outcome.polls_captured,
        &summary,
        &command.output,
    );
    if let Some(error) = outcome.interrupted_by {
        eprintln!(
            "contact log interrupted after {} poll(s) (partial CSV preserved at {}): {error}",
            outcome.polls_captured,
            command.output.display(),
        );
        return ExitCode::from(1);
    }
    ExitCode::SUCCESS
}

fn parse_contact_flags(
    raw: &str,
) -> Result<float_out_boy_protocol::trail_telemetry::ContactFlags, String> {
    use float_out_boy_protocol::trail_telemetry::ContactFlags;

    let mut mask = ContactFlags::EMPTY;
    for part in raw.split(',') {
        let trimmed = part.trim();
        if trimmed.is_empty() {
            return Err("empty entry in --trigger-flags".to_owned());
        }
        let flag = if let Some(hex) = trimmed
            .strip_prefix("0x")
            .or_else(|| trimmed.strip_prefix("0X"))
        {
            let bits = u16::from_str_radix(hex, 16)
                .map_err(|error| format!("invalid hex trigger flag `{trimmed}`: {error}"))?;
            ContactFlags::from_bits(bits)
        } else if trimmed.bytes().all(|b| b.is_ascii_digit()) {
            let bits = trimmed
                .parse::<u16>()
                .map_err(|error| format!("invalid numeric trigger flag `{trimmed}`: {error}"))?;
            ContactFlags::from_bits(bits)
        } else {
            let norm = trimmed.to_ascii_lowercase().replace('-', "_");
            match norm.as_str() {
                "airborne" | "airborne_confirmed" => ContactFlags::AIRBORNE_CONFIRMED,
                "impact_vertical" | "vertical" => ContactFlags::IMPACT_VERTICAL,
                "impact_horizontal" | "horizontal" => ContactFlags::IMPACT_HORIZONTAL,
                "runaway_spin" | "runaway" | "spin" => ContactFlags::RUNAWAY_SPIN,
                "obstacle_blocked" | "blocked" => ContactFlags::OBSTACLE_BLOCKED,
                "aided_orientation" | "aided" => ContactFlags::AIDED_ORIENTATION,
                "low_speed_floor" | "low_speed" => ContactFlags::LOW_SPEED_FLOOR,
                "resistance_ambiguous" => ContactFlags::RESISTANCE_AMBIGUOUS,
                "apparent_mass_valid" => ContactFlags::APPARENT_MASS_VALID,
                "ka_uncalibrated" => ContactFlags::KA_UNCALIBRATED,
                "ahrs_hold_request" | "ahrs_hold" => ContactFlags::AHRS_HOLD_REQUEST,
                "post_timeout_reacquire_ready" => ContactFlags::POST_TIMEOUT_REACQUIRE_READY,
                "all" => ContactFlags::ALL,
                _ => {
                    return Err(format!(
                        "unknown contact flag `{trimmed}` (expected e.g. airborne,impact-horizontal,obstacle-blocked,runaway-spin or 0x...)"
                    ));
                }
            }
        };
        mask |= flag;
    }
    Ok(mask)
}

const CONTACT_DUMP_CSV_HEADER: &str = "ts_us,seq,dt_us,flags_bits,a_free_raw_m_s2,ax_g,ay_g,az_g,gx_rad_s,gy_rad_s,gz_rad_s,qw,qx,qy,qz,v_vesc_m_s,i_q_meas_a,k_a_m_s2_per_a,r_slow_m_s2,held_dir,has_latched,has_fallback,norm_min_g,fz_max_mps2,post_lead_fz_mps2,post_arm_fz_mps2,lead_us,trail_us,max_us";

fn opt_f32_csv(value: Option<f32>) -> f32 {
    value.unwrap_or(f32::NAN)
}

fn opt_u32_csv(value: Option<u32>) -> String {
    value.map_or_else(String::new, |v| v.to_string())
}

fn write_fob_contact_dump_csv(
    output: &mut impl std::io::Write,
    report: &deploy::FobContactDumpReport,
) -> std::io::Result<()> {
    let fw = report.firmware_version();
    let hdr = report.header();
    writeln!(
        output,
        "# schema_version={} firmware={}.{} profile=TrailContactInput sample_size={} sample_rate_hz={} decimation={} config_crc32=0x{:08x} wheel_radius_m={} rho_body_m=[{},{},{}] mode={:?}",
        hdr.schema_version,
        fw.major(),
        fw.minor(),
        hdr.sample_size,
        hdr.sample_rate_hz,
        hdr.decimation,
        hdr.config_crc32.as_u32(),
        hdr.wheel_radius_m,
        hdr.rho_body_m[0],
        hdr.rho_body_m[1],
        hdr.rho_body_m[2],
        hdr.trail_mode,
    )?;
    writeln!(output, "{CONTACT_DUMP_CSV_HEADER}")?;
    for sample in report.samples() {
        let [qw, qx, qy, qz] = sample.quat_wxyz.unwrap_or([f32::NAN; 4]);
        let (has_latched, has_fallback, norm_min, fz_max, post_lead, post_arm, lead, trail, max_d) =
            if let Some(latched) = sample.latched {
                (
                    1_u8,
                    0_u8,
                    latched.accel_norm_min_g,
                    latched.f_z_world_max_mps2,
                    latched.post_leading_f_z_max_mps2,
                    latched.post_self_arm_f_z_max_mps2,
                    latched.leading_low_g_us,
                    latched.trailing_low_g_us,
                    latched.max_contiguous_low_g_us,
                )
            } else if let Some(fb) = sample.landing_fallback {
                (
                    0_u8,
                    1_u8,
                    fb.accel_norm_min_g,
                    fb.f_z_world_max_mps2,
                    None,
                    None,
                    None,
                    None,
                    None,
                )
            } else {
                (0_u8, 0_u8, None, None, None, None, None, None, None)
            };
        writeln!(
            output,
            "{},{},{},0x{:02x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{},{},{:.6},{:.6},{:.6},{:.6},{},{},{}",
            sample.ts_us,
            sample.seq,
            sample.dt_us,
            sample.flags.bits(),
            opt_f32_csv(sample.a_free_raw_m_s2),
            sample.accel_g[0],
            sample.accel_g[1],
            sample.accel_g[2],
            sample.gyro_rad_s[0],
            sample.gyro_rad_s[1],
            sample.gyro_rad_s[2],
            qw,
            qx,
            qy,
            qz,
            sample.v_vesc_m_s,
            sample.i_q_meas_a,
            opt_f32_csv(sample.propulsion_gain_m_s2_per_a),
            opt_f32_csv(sample.r_slow_m_s2),
            sample.held_dir,
            has_latched,
            has_fallback,
            opt_f32_csv(norm_min),
            opt_f32_csv(fz_max),
            opt_f32_csv(post_lead),
            opt_f32_csv(post_arm),
            opt_u32_csv(lead.map(u32::from)),
            opt_u32_csv(trail.map(u32::from)),
            opt_u32_csv(max_d.map(u32::from)),
        )?;
    }
    output.flush()
}

pub(in crate::cli) fn run_fob_contact_dump(command: FobContactDumpArgs) -> ExitCode {
    let action = match command.action() {
        Ok(action) => action,
        Err(error) => {
            eprintln!("contact dump failed: {error}");
            return ExitCode::from(2);
        }
    };
    let deploy_action = match &action {
        ContactDumpAction::Arm {
            trigger_mask,
            holdoff_ms,
            start,
        } => deploy::ContactDumpAction::Arm {
            trigger_mask: *trigger_mask,
            holdoff_ms: *holdoff_ms,
            start: *start,
        },
        ContactDumpAction::Download { stop_first, .. } => deploy::ContactDumpAction::Download {
            stop_first: *stop_first,
        },
    };

    let target = match command.device.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("contact dump failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    let report = match deploy::run_fob_contact_dump_probe(target, deploy_action) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("contact dump failed: {error}");
            return ExitCode::from(1);
        }
    };

    let fw = report.firmware_version();
    let hdr = report.header();
    match action {
        ContactDumpAction::Arm {
            holdoff_ms, start, ..
        } => {
            println!(
                "contact dump armed: firmware={}.{} profile=TrailContactInput sample_rate_hz={} decimation={} started={} holdoff_ms={} wheel_radius_m={:.4} rho_body_m={:?}",
                fw.major(),
                fw.minor(),
                hdr.sample_rate_hz,
                hdr.decimation,
                start,
                holdoff_ms,
                hdr.wheel_radius_m,
                hdr.rho_body_m,
            );
            ExitCode::SUCCESS
        }
        ContactDumpAction::Download { output, csv, .. } => {
            let ccm_bytes = report.encode_ccm_bytes();
            if let Err(error) = std::fs::write(&output, &ccm_bytes) {
                eprintln!("contact dump failed to write {}: {error}", output.display());
                return ExitCode::from(1);
            }

            if let Some(csv_path) = csv {
                let file = match std::fs::File::create(&csv_path) {
                    Ok(file) => file,
                    Err(error) => {
                        eprintln!(
                            "contact dump failed to create {}: {error}",
                            csv_path.display()
                        );
                        return ExitCode::from(1);
                    }
                };
                let mut writer = std::io::BufWriter::new(file);
                if let Err(error) = write_fob_contact_dump_csv(&mut writer, &report) {
                    eprintln!(
                        "contact dump failed to write {}: {error}",
                        csv_path.display()
                    );
                    return ExitCode::from(1);
                }
            }

            println!(
                "contact dump: firmware={}.{} samples={} bytes={} rate_hz={} wheel_radius_m={:.4} rho_body_m={:?} output={}",
                fw.major(),
                fw.minor(),
                report.samples().len(),
                ccm_bytes.len(),
                hdr.sample_rate_hz,
                hdr.wheel_radius_m,
                hdr.rho_body_m,
                output.display(),
            );
            ExitCode::SUCCESS
        }
    }
}

#[cfg(test)]
mod tests;
