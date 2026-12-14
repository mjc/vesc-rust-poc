use std::process::ExitCode;
use std::time::Duration;

use crate::cli::{FobTrailDumpArgs, FobTrailLogArgs};
use crate::deploy;

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum TrailDumpAction {
    Arm {
        decimation: Option<std::num::NonZeroU8>,
        start: bool,
    },
    Download {
        output: std::path::PathBuf,
    },
}

impl FobTrailDumpArgs {
    fn action(&self) -> TrailDumpAction {
        if self.arm {
            TrailDumpAction::Arm {
                decimation: self.decimation,
                start: self.start,
            }
        } else {
            TrailDumpAction::Download {
                output: self.output.clone(),
            }
        }
    }
}

pub(in crate::cli) fn run_fob_trail_log(command: FobTrailLogArgs) -> ExitCode {
    let target = match command.device.clone().try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("trail log failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    let report = match deploy::run_fob_trail_log_probe(
        target,
        usize::from(command.samples.get()),
        Duration::from_millis(u64::from(command.interval_ms.get())),
    ) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("trail log failed: {error}");
            return ExitCode::from(1);
        }
    };

    let file = match std::fs::File::create(&command.output) {
        Ok(file) => file,
        Err(error) => {
            eprintln!(
                "trail log failed to create {}: {error}",
                command.output.display()
            );
            return ExitCode::from(1);
        }
    };
    let mut output = std::io::BufWriter::new(file);
    if let Err(error) = write_fob_trail_log_csv(&mut output, &report) {
        eprintln!(
            "trail log failed to write {}: {error}",
            command.output.display()
        );
        return ExitCode::from(1);
    }

    let version = report.firmware_version();
    println!(
        "trail log: firmware={}.{} samples={} output={}",
        version.major(),
        version.minor(),
        report.samples().len(),
        command.output.display(),
    );
    ExitCode::SUCCESS
}

const TRAIL_LOG_CSV_HEADER: &str = float_out_boy_protocol::trail_telemetry::TRAIL_LOG_CSV_HEADER;

fn write_fob_trail_log_csv(
    output: &mut impl std::io::Write,
    report: &deploy::FobTrailLogReport,
) -> std::io::Result<()> {
    let fw = report.firmware_version();
    let info = report.session_info();
    writeln!(
        output,
        "# schema_version={} firmware={}.{} mode={:?} calibration_id={} config_crc32=0x{:08x} wheel_radius_m={} mass_kg={} torque_constant_nm_per_a={} observer_tau_s={} k_a={} theta_max_deg={}",
        info.schema_version,
        fw.major(),
        fw.minor(),
        info.mode,
        info.calibration_id,
        info.config_crc32.as_u32(),
        info.wheel_radius_m,
        info.mass_kg,
        info.torque_constant_nm_per_a,
        info.observer_tau_s,
        info.load_gain_deg_per_m_s2,
        info.theta_load_max_deg,
    )?;
    writeln!(output, "{TRAIL_LOG_CSV_HEADER}")?;
    for sample in report.samples() {
        let t = sample.telemetry();
        writeln!(
            output,
            "{},{},{},{},{},{},{},{},{},0x{:08x},0x{:08x},0x{:08x},0x{:08x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},0x{:08x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{},{},{:.6}",
            sample.elapsed().as_millis(),
            t.device_time_us,
            t.imu_seq,
            t.main_seq,
            t.motor_sample_age_ms,
            t.interval_sample_count,
            u8::from(t.mode),
            u8::from(t.observer_valid()),
            t.ride_state_raw,
            t.gate_mask,
            t.limit_mask,
            t.latched_gate_mask,
            t.latched_limit_mask,
            t.v_vesc_m_s,
            t.gyro_axle_rad_s,
            t.v_board_m_s,
            t.i_q_meas_a,
            t.a_meas_board_m_s2,
            t.a_free_board_m_s2,
            t.a_load_m_s2,
            t.s_v,
            t.theta_load_active_deg,
            t.setpoint_active_deg,
            t.i_cmd_active_a,
            t.a_load_min_m_s2,
            t.a_load_max_m_s2,
            t.i_q_meas_min_a,
            t.i_q_meas_max_a,
            t.theta_load_peak_abs_deg,
            t.experiments_valid_mask,
            t.accel_norm_g,
            t.accel_norm_min_g,
            t.f_z_world_mps2,
            t.f_z_world_max_mps2,
            t.slip_imu_mps2,
            t.curvature_grad_rate,
            t.pitch_aided_deg,
            t.roll_aided_deg,
            t.pitch_unaided_deg,
            t.roll_unaided_deg,
            t.rls_k_a_est,
            t.rls_a_rr_est,
            t.rls_k_v_est,
            t.r_pack_ohm,
            t.r_s_est_ohm,
            t.foc_duty_pred,
            (t.source_quality & 31)
                .checked_sub(1)
                .map_or_else(String::new, |age| age.to_string()),
            t.source_quality,
            t.optional_current_a,
        )?;
    }
    output.flush()
}

pub(in crate::cli) fn run_fob_trail_dump(command: FobTrailDumpArgs) -> ExitCode {
    let action = command.action();
    let deploy_action = match &action {
        TrailDumpAction::Arm { decimation, start } => deploy::TrailDumpAction::Arm {
            decimation: *decimation,
            start: *start,
        },
        TrailDumpAction::Download { .. } => deploy::TrailDumpAction::Download,
    };
    let target = match command.device.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("trail dump failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    let report = match deploy::run_fob_trail_dump_probe(target, deploy_action) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("trail dump failed: {error}");
            return ExitCode::from(1);
        }
    };

    let fw = report.firmware_version();
    let hdr = report.header();
    match action {
        TrailDumpAction::Arm { start, .. } => {
            println!(
                "trail dump armed: firmware={}.{} profile=TrailTuning sample_rate_hz={} decimation={} started={}",
                fw.major(),
                fw.minor(),
                hdr.sample_rate_hz,
                hdr.decimation,
                start,
            );
            ExitCode::SUCCESS
        }
        TrailDumpAction::Download {
            output: output_path,
        } => {
            let file = match std::fs::File::create(&output_path) {
                Ok(file) => file,
                Err(error) => {
                    eprintln!(
                        "trail dump failed to create {}: {error}",
                        output_path.display()
                    );
                    return ExitCode::from(1);
                }
            };
            let mut output = std::io::BufWriter::new(file);
            if let Err(error) = write_fob_trail_dump_csv(&mut output, &report) {
                eprintln!(
                    "trail dump failed to write {}: {error}",
                    output_path.display()
                );
                return ExitCode::from(1);
            }
            println!(
                "trail dump: firmware={}.{} samples={} rate_hz={} decimation={} output={}",
                fw.major(),
                fw.minor(),
                report.samples().len(),
                hdr.sample_rate_hz,
                hdr.decimation,
                output_path.display(),
            );
            ExitCode::SUCCESS
        }
    }
}

const TRAIL_DUMP_CSV_HEADER: &str = "device_time_us,mode,observer_valid,running,gate_mask,limit_mask,v_board_m_s,i_q_meas_a,a_load_m_s2,s_v,theta_load_active_deg,setpoint_active_deg,i_cmd_active_a,timestamp_ticks";

fn write_fob_trail_dump_csv(
    output: &mut impl std::io::Write,
    report: &deploy::FobTrailDumpReport,
) -> std::io::Result<()> {
    let fw = report.firmware_version();
    let info = report.session_info();
    let hdr = report.header();
    writeln!(
        output,
        "# schema_version={} firmware={}.{} profile=TrailTuning sample_rate_hz={} decimation={} download_mode={:?} download_calibration_id={} download_config_crc32=0x{:08x} download_wheel_radius_m={} download_mass_kg={} download_torque_constant_nm_per_a={} download_observer_tau_s={} download_k_a={} download_theta_max_deg={}",
        info.schema_version,
        fw.major(),
        fw.minor(),
        hdr.sample_rate_hz,
        hdr.decimation,
        info.mode,
        info.calibration_id,
        info.config_crc32.as_u32(),
        info.wheel_radius_m,
        info.mass_kg,
        info.torque_constant_nm_per_a,
        info.observer_tau_s,
        info.load_gain_deg_per_m_s2,
        info.theta_load_max_deg,
    )?;
    writeln!(output, "{TRAIL_DUMP_CSV_HEADER}")?;
    let first_tick = report
        .samples()
        .first()
        .map_or(0_u32, |sample| sample.timestamp_ticks);
    for sample in report.samples() {
        let elapsed_us = u64::from(sample.timestamp_ticks.wrapping_sub(first_tick)) * 100;
        writeln!(
            output,
            "{},{},{},{},0x{:08x},0x{:08x},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{}",
            elapsed_us,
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
            sample.timestamp_ticks,
        )?;
    }
    output.flush()
}

#[cfg(test)]
mod tests;
