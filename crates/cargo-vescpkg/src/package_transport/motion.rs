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

pub(crate) fn log(
    target: LoopbackTarget,
    path: &Path,
    samples: NonZeroU16,
) -> Result<(), Box<dyn Error>> {
    let link = BtlePackageInstallTransport::new()?;
    link.open(target)?;
    let result = (|| {
        let file = File::create_new(path)?;
        record(&link, std::io::BufWriter::new(file), samples)
    })();
    link.close();
    result
}

#[cfg(test)]
mod tests;
