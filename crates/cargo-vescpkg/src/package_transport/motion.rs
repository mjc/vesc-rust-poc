//! Package-independent observations from VESC comm/commands.c. One session,
//! one outstanding request at a time. The two replies are not simultaneous.
use super::{
    BtlePackageInstallTransport, COMM_GET_VALUES_SETUP_SELECTIVE, PackageInstallError,
    malformed_reply, read_i16_be, read_i32_be, read_u8, read_u32_be, take_array,
};
use crate::loopback::LoopbackTarget;
use std::{
    error::Error,
    fs::File,
    io::Write,
    num::NonZeroU16,
    path::Path,
    time::{Duration, Instant},
};

const IMU: u8 = 65;
// RPY, acceleration, gyro and quaternion. Exclude magnetometer.
const IMU_MASK: u16 = 0xf1ff;
// Filtered setup totals (not Iq), duty, ERPM, speed, voltage,
// fault, controller ID, controller count, odometer and uptime.
const SETUP_MASK: u32 = 0x37_00fc;
const TIMEOUT: Duration = Duration::from_secs(2);
const HEADER: &str = "sample,firmware,imu_request_us,imu_reply_us,setup_request_us,setup_reply_us,roll_rad,pitch_rad,yaw_rad,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,qw,qx,qy,qz,motor_total_a,input_total_a,duty,erpm,speed_m_s,bus_v,fault,controller_id,controllers,odometer_m,uptime_ms";

struct Imu {
    values: [f32; 13],
    id: u8,
}

fn imu(mut bytes: &[u8]) -> Result<Imu, PackageInstallError> {
    if read_u8(&mut bytes)? != IMU || u16::from_be_bytes(take_array(&mut bytes)?) != IMU_MASK {
        return Err(malformed_reply("unexpected IMU mask or command"));
    }
    let mut values = [0.; 13];
    for value in &mut values {
        *value = f32::from_bits(read_u32_be(&mut bytes)?);
        if !value.is_finite() {
            return Err(malformed_reply("nonfinite IMU channel"));
        }
    }
    let id = read_u8(&mut bytes)?;
    if !bytes.is_empty() {
        return Err(malformed_reply("trailing IMU bytes"));
    }
    Ok(Imu { values, id })
}

struct Wheel {
    motor: f64,
    input: f64,
    duty: f64,
    erpm: i32,
    speed: f64,
    voltage: f64,
    fault: u8,
    id: u8,
    controllers: u8,
    odometer: u32,
    uptime: u32,
}

fn wheel(mut bytes: &[u8]) -> Result<Wheel, PackageInstallError> {
    if read_u8(&mut bytes)? != COMM_GET_VALUES_SETUP_SELECTIVE
        || read_u32_be(&mut bytes)? != SETUP_MASK
    {
        return Err(malformed_reply("unexpected setup mask or command"));
    }
    let result = Wheel {
        motor: f64::from(read_i32_be(&mut bytes)?) / 100.,
        input: f64::from(read_i32_be(&mut bytes)?) / 100.,
        duty: f64::from(read_i16_be(&mut bytes)?) / 1000.,
        erpm: read_i32_be(&mut bytes)?,
        speed: f64::from(read_i32_be(&mut bytes)?) / 1000.,
        voltage: f64::from(read_i16_be(&mut bytes)?) / 10.,
        fault: read_u8(&mut bytes)?,
        id: read_u8(&mut bytes)?,
        controllers: read_u8(&mut bytes)?,
        odometer: read_u32_be(&mut bytes)?,
        uptime: read_u32_be(&mut bytes)?,
    };
    if !bytes.is_empty() {
        return Err(malformed_reply("trailing setup bytes"));
    }
    Ok(result)
}

fn capture(
    mut out: impl Write,
    firmware: &str,
    samples: NonZeroU16,
    mut read: impl FnMut(u8, &[u8]) -> Result<Vec<u8>, PackageInstallError>,
) -> Result<(), Box<dyn Error>> {
    let start = Instant::now();
    let now = || start.elapsed().as_micros();
    let mut id = None;
    writeln!(out, "{HEADER}")?;
    for i in 0..samples.get() {
        let t0 = now();
        let raw = read(IMU, &IMU_MASK.to_be_bytes())?;
        let t1 = now();
        let a = imu(&raw)?;
        let t2 = now();
        let raw = read(COMM_GET_VALUES_SETUP_SELECTIVE, &SETUP_MASK.to_be_bytes())?;
        let t3 = now();
        let b = wheel(&raw)?;
        if a.id != b.id || *id.get_or_insert(a.id) != a.id {
            return Err("controller changed during motion capture".into());
        }
        let mut row = format!("{i},{firmware},{t0},{t1},{t2},{t3}");
        for value in a.values {
            use std::fmt::Write as _;
            write!(&mut row, ",{value}")?;
        }
        writeln!(
            out,
            "{row},{},{},{},{},{},{},{},{},{},{},{}",
            b.motor,
            b.input,
            b.duty,
            b.erpm,
            b.speed,
            b.voltage,
            b.fault,
            b.id,
            b.controllers,
            b.odometer,
            b.uptime
        )?;
        out.flush()?;
    }
    Ok(())
}

fn record(
    link: &BtlePackageInstallTransport,
    out: impl Write,
    samples: NonZeroU16,
) -> Result<(), Box<dyn Error>> {
    let version = link.firmware_version()?;
    let firmware = format!("{}.{}", version.major(), version.minor());
    capture(out, &firmware, samples, |cmd, payload| {
        link.write_command(cmd, payload, TIMEOUT)
    })
}

const MONITOR_CSV_HEADER: &str = "sample,firmware,elapsed_ms,bus_v,motor_total_a,input_total_a,duty,erpm,speed_m_s,fault,controller_id,controllers,odometer_m,uptime_ms";

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, clap::ValueEnum)]
pub(crate) enum MonitorFormat {
    #[default]
    Table,
    Jsonl,
    Csv,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct MonitorOptions {
    pub(crate) format: MonitorFormat,
    pub(crate) interval: Duration,
    pub(crate) samples: Option<NonZeroU16>,
    pub(crate) output: Option<std::path::PathBuf>,
}

fn stream_monitor(
    mut out: impl Write,
    firmware: &str,
    format: MonitorFormat,
    interval: Duration,
    samples: Option<NonZeroU16>,
    mut read: impl FnMut(u8, &[u8]) -> Result<Vec<u8>, PackageInstallError>,
) -> Result<u64, Box<dyn Error>> {
    let start = Instant::now();
    let mut controller_id = None;
    match format {
        MonitorFormat::Table => {
            writeln!(
                out,
                "{:>6} {:>9} {:>7} {:>8} {:>8} {:>7} {:>8} {:>8} {:>5} {:>4} {:>8}",
                "SAMPLE",
                "ELAPSED_MS",
                "BUS_V",
                "MOTOR_A",
                "INPUT_A",
                "DUTY",
                "ERPM",
                "SPEED",
                "FAULT",
                "ID",
                "ODO_M"
            )?;
        }
        MonitorFormat::Csv => {
            writeln!(out, "{MONITOR_CSV_HEADER}")?;
        }
        MonitorFormat::Jsonl => {}
    }

    let mut count = 0_u64;
    loop {
        if let Some(limit) = samples
            && count >= u64::from(limit.get())
        {
            break;
        }
        let sample_start = Instant::now();
        let raw = read(COMM_GET_VALUES_SETUP_SELECTIVE, &SETUP_MASK.to_be_bytes())?;
        let reading = wheel(&raw)?;
        if *controller_id.get_or_insert(reading.id) != reading.id {
            return Err("controller changed during device monitor".into());
        }
        let elapsed_ms = start.elapsed().as_millis();
        match format {
            MonitorFormat::Table => {
                writeln!(
                    out,
                    "{count:>6} {elapsed_ms:>9} {:>7.1} {:>8.2} {:>8.2} {:>7.3} {:>8} {:>8.2} {:>5} {:>4} {:>8}",
                    reading.voltage,
                    reading.motor,
                    reading.input,
                    reading.duty,
                    reading.erpm,
                    reading.speed,
                    reading.fault,
                    reading.id,
                    reading.odometer,
                )?;
            }
            MonitorFormat::Csv => {
                writeln!(
                    out,
                    "{count},{firmware},{elapsed_ms},{},{},{},{},{},{},{},{},{},{},{}",
                    reading.voltage,
                    reading.motor,
                    reading.input,
                    reading.duty,
                    reading.erpm,
                    reading.speed,
                    reading.fault,
                    reading.id,
                    reading.controllers,
                    reading.odometer,
                    reading.uptime,
                )?;
            }
            MonitorFormat::Jsonl => {
                let row = serde_json::json!({
                    "sample": count,
                    "firmware": firmware,
                    "elapsed_ms": elapsed_ms,
                    "bus_v": reading.voltage,
                    "motor_total_a": reading.motor,
                    "input_total_a": reading.input,
                    "duty": reading.duty,
                    "erpm": reading.erpm,
                    "speed_m_s": reading.speed,
                    "fault": reading.fault,
                    "controller_id": reading.id,
                    "controllers": reading.controllers,
                    "odometer_m": reading.odometer,
                    "uptime_ms": reading.uptime,
                });
                writeln!(out, "{row}")?;
            }
        }
        out.flush()?;
        count += 1;
        if let Some(limit) = samples
            && count >= u64::from(limit.get())
        {
            break;
        }
        if let Some(remaining) = interval.checked_sub(sample_start.elapsed())
            && !remaining.is_zero()
        {
            std::thread::sleep(remaining);
        }
    }
    Ok(count)
}

fn record_monitor(
    link: &BtlePackageInstallTransport,
    out: impl Write,
    format: MonitorFormat,
    interval: Duration,
    samples: Option<NonZeroU16>,
) -> Result<u64, Box<dyn Error>> {
    let version = link.firmware_version()?;
    let firmware = format!("{}.{}", version.major(), version.minor());
    stream_monitor(out, &firmware, format, interval, samples, |cmd, payload| {
        link.write_command(cmd, payload, TIMEOUT)
    })
}

pub(crate) fn monitor(
    target: LoopbackTarget,
    options: &MonitorOptions,
) -> Result<u64, Box<dyn Error>> {
    let file = options
        .output
        .as_deref()
        .map(File::create_new)
        .transpose()?;
    let link = BtlePackageInstallTransport::new()?;
    if let Err(error) = link.open(target) {
        if let Some(path) = options.output.as_deref() {
            let _ = std::fs::remove_file(path);
        }
        return Err(error.into());
    }
    let result = if let Some(file) = file {
        record_monitor(
            &link,
            std::io::BufWriter::new(file),
            options.format,
            options.interval,
            options.samples,
        )
    } else {
        let stdout = std::io::stdout();
        record_monitor(
            &link,
            std::io::BufWriter::new(stdout.lock()),
            options.format,
            options.interval,
            options.samples,
        )
    };
    link.close();
    result
}

pub(crate) fn log(
    target: LoopbackTarget,
    path: &Path,
    samples: NonZeroU16,
) -> Result<(), Box<dyn Error>> {
    let file = File::create_new(path)?;
    let link = BtlePackageInstallTransport::new()?;
    if let Err(error) = link.open(target) {
        let _ = std::fs::remove_file(path);
        return Err(error.into());
    }
    let result = record(&link, std::io::BufWriter::new(file), samples);
    link.close();
    result
}

#[cfg(test)]
mod tests;
