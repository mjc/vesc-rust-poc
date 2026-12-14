//! Check the flat-ground axle kinematics against motion-log observations.
use std::f64::consts::TAU;
use std::io;

use keel_sim::GRAVITY;
use keel_sim::units::{Acceleration, AngularVelocity, Distance, Seconds, Speed};

use super::{Path, Setup, TurnDirection, parse_bounded_f64};

#[cfg(test)]
mod tests;

const HEADER: &str = "sample,firmware,imu_request_us,imu_reply_us,setup_request_us,setup_reply_us,roll_rad,pitch_rad,yaw_rad,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,qw,qx,qy,qz,motor_total_a,input_total_a,duty,erpm,speed_m_s,bus_v,fault,controller_id,controllers,odometer_m,uptime_ms";

#[derive(Clone, Copy, Debug)]
struct Sample {
    imu: Seconds,
    setup: Seconds,
    speed: Speed,
    yaw: AngularVelocity,
    lateral: Acceleration,
    accel_g: f64,
    gyro_dps: f64,
    controller: u8,
    uptime: u32,
}

impl Sample {
    const fn is_finite(&self) -> bool {
        self.imu.is_finite()
            && self.setup.is_finite()
            && self.speed.is_finite()
            && self.yaw.is_finite()
            && self.lateral.is_finite()
            && self.accel_g.is_finite()
            && self.gyro_dps.is_finite()
    }
}

#[derive(Clone, Copy, Debug)]
struct TurnWindow {
    path: Path,
    direction: TurnDirection,
    speed: Speed,
    radius: Distance,
    start: Seconds,
}

impl TurnWindow {
    fn parse(args: &[String], max_duration: Seconds) -> Result<Self, String> {
        let [path, side, speed, radius, start] = args else {
            return Err("expected PATH FIRST_TURN SPEED_M_S MIN_RADIUS_M START_S".into());
        };
        Ok(Self {
            path: Path::parse(path)?,
            direction: TurnDirection::parse(side)?,
            speed: Speed::from_meters_per_second(parse_bounded_f64(speed, &Setup::SPEED_RANGE)?),
            radius: Distance::from_meters(parse_bounded_f64(radius, &Setup::RADIUS_RANGE)?),
            start: Seconds::from_seconds(parse_bounded_f64(
                start,
                &(0. ..=max_duration.as_seconds()),
            )?),
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct TurnComparison {
    speed: Speed,
    yaw: AngularVelocity,
    lateral: Acceleration,
}

impl TurnComparison {
    fn new(speed: Speed, yaw: AngularVelocity, lateral: Acceleration) -> Result<Self, String> {
        let values = [
            speed.as_meters_per_second(),
            yaw.as_radians_per_second(),
            lateral.as_meters_per_second_squared(),
        ];
        if values
            .iter()
            .all(|value| value.is_finite() && *value >= 0.0)
        {
            Ok(Self {
                speed,
                yaw,
                lateral,
            })
        } else {
            Err("comparison errors must be finite and non-negative".into())
        }
    }

    const fn speed(self) -> Speed {
        self.speed
    }
    const fn yaw(self) -> AngularVelocity {
        self.yaw
    }
    const fn lateral(self) -> Acceleration {
        self.lateral
    }
}

struct Capture {
    samples: Vec<Sample>,
}

fn parse_sample<'a>(
    index: usize,
    line: &'a str,
    firmware: &mut Option<&'a str>,
    previous: Option<(u8, u32, u64, u64)>,
) -> Result<(Sample, u64, u64), String> {
    let error = |reason: &str| format!("line {}: {reason}", index + 2);
    let fields: [&str; 30] = line
        .split(',')
        .collect::<Vec<_>>()
        .try_into()
        .map_err(|_| error("wrong field count"))?;
    let version = fields[1];
    let integer = |col: usize| {
        fields[col]
            .parse::<u64>()
            .map_err(|_| error("expected unsigned integer"))
    };
    let id = u8::try_from(integer(26)?).map_err(|_| error("invalid controller ID"))?;
    let uptime = u32::try_from(integer(29)?).map_err(|_| error("invalid uptime"))?;
    if integer(25)? != 0 {
        return Err(error(&format!("firmware fault {}", fields[25])));
    }
    if usize::try_from(integer(0)?).ok() != Some(index)
        || *firmware.get_or_insert(version) != version
        || integer(27)? != 1
        || previous.is_some_and(|(prev_id, prev_uptime, ..)| prev_id != id || uptime <= prev_uptime)
    {
        return Err(error("inconsistent sample sequence, controller, or uptime"));
    }
    let [t0, t1, t2, t3] = [integer(2)?, integer(3)?, integer(4)?, integer(5)?];
    let min_time = previous.map_or(0, |(_, _, _, reply)| reply);
    if ![min_time, t0, t1, t2, t3].is_sorted() || t0 == t1 || t2 == t3 {
        return Err(error("invalid request/reply order"));
    }
    let seconds = |us| Seconds::from_seconds(std::time::Duration::from_micros(us).as_secs_f64());
    if let Some((_, prev_uptime, prev_request, prev_reply)) = previous {
        // Each firmware timestamp falls within its host round trip.
        // Allow two ms for tick rounding.
        let dt = Seconds::from_milliseconds(f64::from(uptime - prev_uptime));
        let margin = Seconds::from_milliseconds(2.);
        if dt < seconds(t2 - prev_reply) - margin || dt > seconds(t3 - prev_request) + margin {
            return Err(error("firmware uptime disagrees with host timing"));
        }
    }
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
    let sample = Sample {
        imu: seconds(t0.midpoint(t1)),
        setup: seconds(t2.midpoint(t3)),
        speed: Speed::from_meters_per_second(values[23]),
        yaw: AngularVelocity::from_degrees_per_second(gy * uy + gz * uz) / horizontal.powi(2),
        lateral: GRAVITY * ((ay * uz - az * uy) / horizontal),
        accel_g: ax.hypot(ay).hypot(az),
        gyro_dps: gx.hypot(gy).hypot(gz),
        controller: id,
        uptime,
    };
    Ok((sample, t2, t3))
}

impl Capture {
    fn new(samples: Vec<Sample>) -> Result<Self, String> {
        if samples.len() < 2 {
            return Err("need at least two complete samples".into());
        }
        if !samples.iter().all(|s| s.is_finite() && s.imu <= s.setup) {
            return Err("non-finite sample value or inverted IMU/setup time".into());
        }
        if samples.windows(2).any(|pair| {
            let (prev, curr) = (&pair[0], &pair[1]);
            curr.controller != prev.controller
                || curr.uptime <= prev.uptime
                || curr.imu <= prev.imu
                || curr.setup <= prev.setup
        }) {
            return Err("non-monotonic timestamps or inconsistent controller/uptime".into());
        }
        Ok(Self { samples })
    }

    fn parse(text: &str) -> Result<Self, String> {
        let mut lines = text.lines();
        if lines.next() != Some(HEADER) {
            return Err("expected a motion-log header".into());
        }
        let mut samples = Vec::new();
        let mut firmware = None;
        let mut previous = None;
        for (i, line) in lines.enumerate() {
            let (sample, req, reply) = parse_sample(i, line, &mut firmware, previous)?;
            previous = Some((sample.controller, sample.uptime, req, reply));
            samples.push(sample);
        }
        Self::new(samples)
    }

    fn samples(&self) -> &[Sample] {
        &self.samples
    }

    const fn len(&self) -> usize {
        self.samples.len()
    }

    fn first(&self) -> &Sample {
        self.samples
            .first()
            .expect("capture always has at least two samples")
    }

    fn last(&self) -> &Sample {
        self.samples
            .last()
            .expect("capture always has at least two samples")
    }

    fn duration(&self) -> Seconds {
        self.last().imu - self.first().imu
    }

    fn max_gap(&self) -> Seconds {
        slice_max_gap(&self.samples)
    }

    fn max_skew(&self) -> Seconds {
        self.samples
            .iter()
            .map(|s| s.setup - s.imu)
            .fold(Seconds::ZERO, Seconds::max)
    }

    // For each IMU observation after the first, the two adjacent setup
    // observations bracket it. Skip wide brackets and negligible wheel motion.
    fn rolling_error(&self) -> Option<(usize, Acceleration)> {
        let max_dt = Seconds::from_seconds(0.25);
        let min_speed = Speed::from_meters_per_second(0.05);
        let (n, sum) = self
            .samples
            .windows(2)
            .filter_map(|pair| {
                let (before, now) = (&pair[0], &pair[1]);
                let dt = now.setup - before.setup;
                if dt > max_dt {
                    return None;
                }
                let speed =
                    before.speed + (now.speed - before.speed) * ((now.imu - before.setup) / dt);
                if speed.abs() < min_speed {
                    return None;
                }
                let residual = now.lateral.as_meters_per_second_squared()
                    - speed.as_meters_per_second() * now.yaw.as_radians_per_second();
                Some(residual * residual)
            })
            .fold((0, 0.), |(n, sum), sq| (n + 1, sum + sq));
        (n > 0).then(|| {
            (
                n,
                Acceleration::from_meters_per_second_squared((sum / count(n)).sqrt()),
            )
        })
    }

    fn compare(&self, window: TurnWindow) -> Result<TurnComparison, String> {
        let peak = window.speed / window.radius;
        let period_s = TAU * window.path.amplitude() / peak.as_radians_per_second();
        let period = Seconds::from_seconds(period_s);
        let begin = self.first().imu + window.start;
        let end = begin + period;
        let first = self.samples.partition_point(|s| s.imu < begin);
        let last = self.samples.partition_point(|s| s.imu <= end);
        let imu_window = &self.samples[first..last];
        let [first_imu, .., last_imu] = imu_window else {
            return Err(format!(
                "need a full {period_s:.3} s period with at least 20 observations"
            ));
        };
        if self.last().imu < end || imu_window.len() < 20 {
            return Err(format!(
                "need a full {period_s:.3} s period with at least 20 observations"
            ));
        }
        let gap = Seconds::from_seconds(0.5).min(period / 20.);
        if slice_max_gap(imu_window) > gap
            || first_imu.imu - begin > gap
            || end - last_imu.imu > gap
            || imu_window.iter().any(|s| s.setup - s.imu > gap)
        {
            return Err("sampling gap or IMU/setup skew too large for this period".into());
        }
        // The speed reference is constant. Keep only speed observations in
        // the same period, without assigning the earlier IMU time to them.
        let wheels = &self.samples[self.samples.partition_point(|s| s.setup < begin)
            ..self.samples.partition_point(|s| s.setup <= end)];
        let [first_wheel, .., last_wheel] = wheels else {
            return Err("insufficient wheel coverage".into());
        };
        if wheels.len() < 20
            || slice_max_gap(wheels) > gap
            || end - last_wheel.setup > gap
            || first_wheel.setup - begin > gap
        {
            return Err("insufficient wheel coverage".into());
        }
        let min_speed = Speed::from_meters_per_second(0.05);
        if wheels.iter().all(|s| s.speed.abs() < min_speed) {
            return Err("no wheel motion in selected period".into());
        }
        let reference = |s: &Sample| {
            window.direction.sign() * window.path.course(TAU * ((s.imu - begin) / period), peak).1
        };
        TurnComparison::new(
            Speed::from_meters_per_second(rms(wheels, |s| {
                (s.speed - window.speed).as_meters_per_second()
            })),
            AngularVelocity::from_radians_per_second(rms(imu_window, |s| {
                (s.yaw - reference(s)).as_radians_per_second()
            })),
            Acceleration::from_meters_per_second_squared(rms(imu_window, |s| {
                s.lateral.as_meters_per_second_squared()
                    - window.speed.as_meters_per_second() * reference(s).as_radians_per_second()
            })),
        )
    }
}

fn slice_max_gap(rows: &[Sample]) -> Seconds {
    rows.windows(2)
        .map(|s| (s[1].imu - s[0].imu).max(s[1].setup - s[0].setup))
        .fold(Seconds::ZERO, Seconds::max)
}

// A single motion-log session is limited to u16::MAX pairs.
fn count(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap())
}

fn rms(rows: &[Sample], value: impl Fn(&Sample) -> f64) -> f64 {
    (rows.iter().map(|s| value(s).powi(2)).sum::<f64>() / count(rows.len())).sqrt()
}

fn run(text: &str, args: &[String]) -> Result<(), String> {
    let capture = Capture::parse(text)?;
    let duration = capture.duration();
    println!(
        "controller={} samples={} duration_s={:.3} pairs_hz={:.2} max_gap_ms={:.2} max_skew_ms={:.2}",
        capture.first().controller,
        capture.len(),
        duration.as_seconds(),
        count(capture.len() - 1) / duration.as_seconds(),
        capture.max_gap().as_milliseconds(),
        capture.max_skew().as_milliseconds(),
    );
    println!(
        "speed_rms_m_s={:.4} gyro_rms_dps={:.4} accel_norm_deviation_rms_g={:.5} heading_rate_rms_rad_s={:.5} left_rms_m_s2={:.4}",
        rms(capture.samples(), |s| s.speed.as_meters_per_second()),
        rms(capture.samples(), |s| s.gyro_dps),
        rms(capture.samples(), |s| s.accel_g - 1.),
        rms(capture.samples(), |s| s.yaw.as_radians_per_second()),
        rms(capture.samples(), |s| s
            .lateral
            .as_meters_per_second_squared()),
    );
    if let Some((n, error)) = capture.rolling_error() {
        println!(
            "moving_pairs={n} left_minus_speed_times_heading_rate_rms_m_s2={:.5}",
            error.as_meters_per_second_squared(),
        );
    } else {
        println!("moving_pairs=0");
    }
    if args.is_empty() {
        return Ok(());
    }
    let window = TurnWindow::parse(args, duration)?;
    let e = capture.compare(window)?;
    println!(
        "path={:?} start_s={} speed_rmse_m_s={:.5} heading_rate_rmse_rad_s={:.5} left_rmse_m_s2={:.5}",
        window.path,
        window.start.as_seconds(),
        e.speed().as_meters_per_second(),
        e.yaw().as_radians_per_second(),
        e.lateral().as_meters_per_second_squared(),
    );
    Ok(())
}

pub(super) fn check(file: &str, args: &[String]) -> io::Result<()> {
    run(&std::fs::read_to_string(file)?, args)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}
