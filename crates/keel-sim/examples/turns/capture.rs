//! Check the flat-ground axle kinematics against motion-log observations.
use super::{G, Path};
use std::f64::consts::TAU;
use std::io;

#[cfg(test)]
mod tests;

const HEADER: &str = "sample,firmware,imu_request_us,imu_reply_us,setup_request_us,setup_reply_us,roll_rad,pitch_rad,yaw_rad,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,qw,qx,qy,qz,motor_total_a,input_total_a,duty,erpm,speed_m_s,bus_v,fault,controller_id,controllers,odometer_m,uptime_ms";

struct Sample {
    imu: f64,
    setup: f64,
    speed: f64,
    yaw: f64,
    lateral: f64,
    accel_g: f64,
    gyro_dps: f64,
    controller: u8,
    uptime: u32,
}

fn parse(text: &str) -> Result<Vec<Sample>, String> {
    let mut lines = text.lines();
    if lines.next() != Some(HEADER) {
        return Err("expected a motion-log header".into());
    }
    let mut samples: Vec<Sample> = Vec::new();
    let mut previous_reply = 0;
    let mut previous_request = 0;
    let mut firmware = None;
    for (i, line) in lines.enumerate() {
        let error = |reason: &str| format!("line {}: {reason}", i + 2);
        let fields: [&str; 30] = line
            .split(',')
            .collect::<Vec<_>>()
            .try_into()
            .map_err(|_| error("wrong field count"))?;
        let version = fields[1];
        let integer = |i: usize| {
            fields[i]
                .parse::<u64>()
                .map_err(|_| error("expected unsigned integer"))
        };
        let id = u8::try_from(integer(26)?).map_err(|_| error("invalid controller ID"))?;
        let uptime = u32::try_from(integer(29)?).map_err(|_| error("invalid uptime"))?;
        if integer(25)? != 0 {
            return Err(error(&format!("firmware fault {}", fields[25])));
        }
        if usize::try_from(integer(0)?).ok() != Some(i)
            || *firmware.get_or_insert(version) != version
            || integer(27)? != 1
            || samples
                .last()
                .is_some_and(|s| s.controller != id || uptime <= s.uptime)
        {
            return Err(error("inconsistent sample sequence, controller, or uptime"));
        }
        let [t0, t1, t2, t3] = [integer(2)?, integer(3)?, integer(4)?, integer(5)?];
        if ![previous_reply, t0, t1, t2, t3].is_sorted() || t0 == t1 || t2 == t3 {
            return Err(error("invalid request/reply order"));
        }
        let seconds = |us| std::time::Duration::from_micros(us).as_secs_f64();
        if let Some(previous) = samples.last() {
            // Each firmware timestamp falls within its host round trip.
            // Allow two ms for tick rounding.
            let dt = f64::from(uptime - previous.uptime) / 1000.;
            if dt < seconds(t2 - previous_reply) - 0.002
                || dt > seconds(t3 - previous_request) + 0.002
            {
                return Err(error("firmware uptime disagrees with host timing"));
            }
        }
        previous_reply = t3;
        previous_request = t2;
        let mut values = [0.; 30];
        for (v, field) in values.iter_mut().zip(fields) {
            *v = field
                .parse::<f64>()
                .ok()
                .filter(|x| x.is_finite())
                .ok_or_else(|| error("invalid numeric field"))?;
        }
        let [ax, ay, az, gx, gy, gz, w, x, y, z]: [f64; 10] = values[9..19].try_into().unwrap();
        let norm = w * w + x * x + y * y + z * z;
        if !(0.9..=1.1).contains(&norm) {
            return Err(error("invalid orientation"));
        }
        // World up in board axes. Horizontal left is up cross forward.
        let uy = 2. * (w * x + y * z) / norm;
        let uz = 1. - 2. * (x * x + y * y) / norm;
        let horizontal = uy.hypot(uz);
        if horizontal < 0.25 {
            return Err(error("forward axis too close to vertical"));
        }
        samples.push(Sample {
            imu: seconds(t0.midpoint(t1)),
            setup: seconds(t2.midpoint(t3)),
            speed: values[23],
            yaw: (gy * uy + gz * uz).to_radians() / horizontal.powi(2),
            lateral: G * (ay * uz - az * uy) / horizontal,
            accel_g: ax.hypot(ay).hypot(az),
            gyro_dps: gx.hypot(gy).hypot(gz),
            controller: id,
            uptime,
        });
    }
    if samples.len() < 2 {
        return Err("need at least two complete samples".into());
    }
    Ok(samples)
}

fn max_gap(rows: &[Sample]) -> f64 {
    rows.windows(2)
        .map(|s| (s[1].imu - s[0].imu).max(s[1].setup - s[0].setup))
        .fold(0., f64::max)
}

// A single motion-log session is limited to u16::MAX pairs.
fn count(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap())
}

fn rms(rows: &[Sample], value: impl Fn(&Sample) -> f64) -> f64 {
    (rows.iter().map(|s| value(s).powi(2)).sum::<f64>() / count(rows.len())).sqrt()
}

struct Errors {
    speed: f64,
    yaw: f64,
    lateral: f64,
}

// For each IMU observation after the first, the two adjacent setup
// observations bracket it. Skip wide brackets and negligible wheel motion.
fn rolling_error(samples: &[Sample]) -> Option<(usize, f64)> {
    let mut n = 0;
    let mut sum = 0.;
    for pair in samples.windows(2) {
        let (before, now) = (&pair[0], &pair[1]);
        let dt = now.setup - before.setup;
        if dt > 0.25 {
            continue;
        }
        let speed = before.speed + (now.speed - before.speed) * (now.imu - before.setup) / dt;
        if speed.abs() >= 0.05 {
            n += 1;
            sum += (now.lateral - speed * now.yaw).powi(2);
        }
    }
    (n > 0).then(|| (n, (sum / count(n)).sqrt()))
}

fn compare(
    samples: &[Sample],
    path: Path,
    side: f64,
    speed: f64,
    radius: f64,
    start: f64,
) -> Result<Errors, String> {
    let peak = speed / radius;
    let period = TAU * path.amplitude() / peak;
    let begin = samples[0].imu + start;
    let end = begin + period;
    let first = samples.partition_point(|s| s.imu < begin);
    let last = samples.partition_point(|s| s.imu <= end);
    if samples.last().unwrap().imu < end || last - first < 20 {
        return Err(format!(
            "need a full {period:.3} s period with at least 20 observations"
        ));
    }
    let window = &samples[first..last];
    let gap = 0.5_f64.min(period / 20.);
    if max_gap(window) > gap
        || window[0].imu - begin > gap
        || end - window.last().unwrap().imu > gap
        || window.iter().any(|s| s.setup - s.imu > gap)
    {
        return Err("sampling gap or IMU/setup skew too large for this period".into());
    }
    // The speed reference is constant. Keep only speed observations in
    // the same period, without assigning the earlier IMU time to them.
    let wheels = &samples
        [samples.partition_point(|s| s.setup < begin)..samples.partition_point(|s| s.setup <= end)];
    if wheels.len() < 20
        || max_gap(wheels) > gap
        || end - wheels.last().unwrap().setup > gap
        || wheels[0].setup - begin > gap
    {
        return Err("insufficient wheel coverage".into());
    }
    if wheels.iter().all(|s| s.speed.abs() < 0.05) {
        return Err("no wheel motion in selected period".into());
    }
    let reference = |s: &Sample| side * path.course(TAU * (s.imu - begin) / period, peak).1;
    Ok(Errors {
        speed: rms(wheels, |s| s.speed - speed),
        yaw: rms(window, |s| s.yaw - reference(s)),
        lateral: rms(window, |s| s.lateral - speed * reference(s)),
    })
}

fn run(text: &str, args: &[String]) -> Result<(), String> {
    let samples = parse(text)?;
    let first = &samples[0];
    let last = samples.last().unwrap();
    let duration = last.imu - first.imu;
    let skew = samples.iter().map(|s| s.setup - s.imu).fold(0., f64::max);
    println!(
        "controller={} samples={} duration_s={duration:.3} pairs_hz={:.2} max_gap_ms={:.2} max_skew_ms={:.2}",
        first.controller,
        samples.len(),
        count(samples.len() - 1) / duration,
        1e3 * max_gap(&samples),
        1e3 * skew
    );
    println!(
        "speed_rms_m_s={:.4} gyro_rms_dps={:.4} accel_norm_deviation_rms_g={:.5} heading_rate_rms_rad_s={:.5} left_rms_m_s2={:.4}",
        rms(&samples, |s| s.speed),
        rms(&samples, |s| s.gyro_dps),
        rms(&samples, |s| s.accel_g - 1.),
        rms(&samples, |s| s.yaw),
        rms(&samples, |s| s.lateral)
    );
    if let Some((n, error)) = rolling_error(&samples) {
        println!("moving_pairs={n} left_minus_speed_times_heading_rate_rms_m_s2={error:.5}");
    } else {
        println!("moving_pairs=0");
    }
    if args.is_empty() {
        return Ok(());
    }
    let [path, side, speed, radius, start] = args else {
        return Err("expected PATH FIRST_TURN SPEED_M_S MIN_RADIUS_M START_S".into());
    };
    let path = match path.as_str() {
        "circle" => Path::Circle,
        "carve" => Path::Carve,
        "eight" => Path::Eight,
        _ => return Err("expected circle, carve or eight".into()),
    };
    let side = match side.as_str() {
        "left" => 1.,
        "right" => -1.,
        _ => return Err("expected left or right".into()),
    };
    let number = |s: &str, range: std::ops::RangeInclusive<f64>| {
        s.parse::<f64>()
            .ok()
            .filter(|n| range.contains(n))
            .ok_or_else(|| format!("expected {range:?}, got {s}"))
    };
    let e = compare(
        &samples,
        path,
        side,
        number(speed, 0.1..=30.)?,
        number(radius, 0.25..=100.)?,
        number(start, 0. ..=duration)?,
    )?;
    println!(
        "path={path:?} start_s={start} speed_rmse_m_s={:.5} heading_rate_rmse_rad_s={:.5} left_rmse_m_s2={:.5}",
        e.speed, e.yaw, e.lateral
    );
    Ok(())
}

pub(super) fn check(file: &str, args: &[String]) -> io::Result<()> {
    run(&std::fs::read_to_string(file)?, args)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}
