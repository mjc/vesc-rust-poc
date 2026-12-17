//! Inverse dynamics of periodic flat-ground turns. The axle follows a
//! prescribed course. Only the rider's lateral motion is solved here.
use std::f64::consts::TAU;
use std::io::{self, Write};
use std::ops::RangeInclusive;

use keel_sim::GRAVITY;
use keel_sim::units::{
    Acceleration, Angle, AngularAcceleration, AngularVelocity, Distance, Force, Mass, Seconds,
    Speed,
};

mod capture;
mod qualification;
#[cfg(test)]
mod tests;

const N: usize = 2048;
const PATHS: [Path; 3] = [Path::Circle, Path::Carve, Path::Eight];

fn parse_bounded_f64(raw: &str, range: &RangeInclusive<f64>) -> Result<f64, String> {
    raw.parse::<f64>()
        .ok()
        .filter(|value| value.is_finite() && range.contains(value))
        .ok_or_else(|| format!("expected {range:?}, got {raw}"))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TurnDirection {
    Left,
    Right,
}

impl TurnDirection {
    const ALL: [Self; 2] = [Self::Left, Self::Right];

    const fn sign(self) -> f64 {
        match self {
            Self::Left => 1.,
            Self::Right => -1.,
        }
    }

    const fn label(self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
        }
    }

    fn parse(raw: &str) -> Result<Self, String> {
        match raw {
            "left" => Ok(Self::Left),
            "right" => Ok(Self::Right),
            _ => Err("expected left or right".into()),
        }
    }
}

#[derive(Clone, Copy)]
struct Setup {
    speed: Speed,
    radius: Distance,
    rider: Mass,
    board: Mass,
    height: Distance,
}

impl Setup {
    // Bound the numerical experiment. These are not operating limits.
    const SPEED_RANGE: RangeInclusive<f64> = 0.1..=30.;
    const RADIUS_RANGE: RangeInclusive<f64> = 0.25..=100.;
    const RIDER_RANGE: RangeInclusive<f64> = 1.0..=500.;
    const BOARD_RANGE: RangeInclusive<f64> = 1.0..=100.;
    const HEIGHT_RANGE: RangeInclusive<f64> = 0.1..=3.;

    fn parse(args: [&str; 5]) -> Result<Self, String> {
        let [speed, radius, rider, board, height] = args;
        Ok(Self {
            speed: Speed::from_meters_per_second(parse_bounded_f64(speed, &Self::SPEED_RANGE)?),
            radius: Distance::from_meters(parse_bounded_f64(radius, &Self::RADIUS_RANGE)?),
            rider: Mass::from_kilograms(parse_bounded_f64(rider, &Self::RIDER_RANGE)?),
            board: Mass::from_kilograms(parse_bounded_f64(board, &Self::BOARD_RANGE)?),
            height: Distance::from_meters(parse_bounded_f64(height, &Self::HEIGHT_RANGE)?),
        })
    }

    #[cfg(test)]
    fn try_with_speed(self, speed: Speed) -> Result<Self, String> {
        let raw = speed.as_meters_per_second();
        if !raw.is_finite() || !Self::SPEED_RANGE.contains(&raw) {
            return Err(format!("expected {:?}, got {raw}", Self::SPEED_RANGE));
        }
        Ok(Self { speed, ..self })
    }

    const fn speed(self) -> Speed {
        self.speed
    }

    const fn radius(self) -> Distance {
        self.radius
    }

    const fn rider(self) -> Mass {
        self.rider
    }

    const fn board(self) -> Mass {
        self.board
    }

    const fn height(self) -> Distance {
        self.height
    }

    fn total_mass(self) -> Mass {
        self.rider + self.board
    }

    fn peak_yaw_rate(self) -> AngularVelocity {
        self.speed() / self.radius()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Path {
    Circle,
    Carve,
    Eight,
}

impl Path {
    fn parse(raw: &str) -> Result<Self, String> {
        match raw {
            "circle" => Ok(Self::Circle),
            "carve" => Ok(Self::Carve),
            "eight" => Ok(Self::Eight),
            _ => Err("expected circle, carve or eight".into()),
        }
    }

    const fn amplitude(self) -> f64 {
        match self {
            Self::Circle => 1.,
            Self::Carve => 0.5,
            // First positive A with integral cos(A cos u) du = 0 over
            // [0, pi]. Each half-period then returns to the crossing.
            Self::Eight => 2.404_825_557_695_773,
        }
    }

    fn course(
        self,
        phase: f64,
        peak: AngularVelocity,
    ) -> (Angle, AngularVelocity, AngularAcceleration) {
        match self {
            Self::Circle => (Angle::from_radians(phase), peak, AngularAcceleration::ZERO),
            Self::Carve | Self::Eight => {
                let (s, c) = phase.sin_cos();
                let a = self.amplitude();
                let peak_rad_s = peak.as_radians_per_second();
                (
                    Angle::from_radians(-a * c),
                    peak * s,
                    AngularAcceleration::from_radians_per_second_squared(
                        peak_rad_s * peak_rad_s * c / a,
                    ),
                )
            }
        }
    }
}

struct Row {
    time: Seconds,
    x: Distance,
    y: Distance,
    heading: Angle,
    yaw: AngularVelocity,
    offset: Distance,
    side_force: Force,
    drive_force: Force,
}

fn phase(i: usize) -> f64 {
    TAU * f64::from(u32::try_from(i).unwrap()) / f64::from(u32::try_from(N).unwrap())
}

// Point rider at fixed height h, offset q left of the axle, no roll
// moment about the support. The rotating left axis gives lateral
// acceleration v*w + q'' - w²*q = g*q/h, with w the course yaw rate.
// Solve the bounded periodic response, not a causal steering law.
fn offsets(cfg: Setup, path: Path, dt: Seconds) -> Vec<Distance> {
    let peak = cfg.peak_yaw_rate();
    let peak_rad_s = peak.as_radians_per_second();
    let natural_freq_sq = GRAVITY.as_meters_per_second_squared() / cfg.height().as_meters();
    if let Path::Circle = path {
        let steady = cfg.speed().as_meters_per_second() * peak_rad_s
            / (natural_freq_sq + peak_rad_s * peak_rad_s);
        return vec![Distance::from_meters(steady); N];
    }
    // The forcing is odd about each zero crossing. The periodic solution
    // is unique and shares that symmetry. Solve one half with zero ends
    // by tridiagonal elimination, then reflect it into the other half.
    let dt_sq = dt.as_seconds() * dt.as_seconds();
    let mut q = vec![Distance::ZERO; N];
    let mut inverse = vec![0.; N / 2];
    for i in 1..N / 2 {
        let yaw = peak_rad_s * phase(i).sin();
        let diag = 2. + dt_sq * (natural_freq_sq + yaw * yaw);
        inverse[i] = (diag - inverse[i - 1]).recip();
        let rhs = dt_sq * cfg.speed().as_meters_per_second() * yaw;
        q[i] = (Distance::from_meters(rhs) + q[i - 1]) * inverse[i];
    }
    for i in (1..N / 2).rev() {
        let next = q[i + 1];
        q[i] += inverse[i] * next;
        q[i + N / 2] = -q[i];
    }
    q
}

fn simulate(cfg: Setup, path: Path, direction: TurnDirection) -> Vec<Row> {
    let peak = cfg.peak_yaw_rate();
    let dt = Seconds::from_seconds(phase(1) * path.amplitude() / peak.as_radians_per_second());
    let displacement = offsets(cfg, path, dt);
    let (mut x, mut y) = (Distance::ZERO, Distance::ZERO);
    let side = direction.sign();
    let mut rows = Vec::with_capacity(N + 1);
    for i in 0..=N {
        // Include the closing sample, with continuous heading on circles.
        let j = i % N;
        let (heading, yaw, yaw_accel) = path.course(phase(i), peak);
        let offset_rate = (displacement[(j + 1) % N] - displacement[(j + N - 1) % N]) / (2. * dt);
        let lateral = Acceleration::from_meters_per_second_squared(
            cfg.speed().as_meters_per_second() * yaw.as_radians_per_second(),
        );
        // At fixed axle speed, moving the rider inside the turn changes
        // forward momentum. Include both terms from the rotating frame.
        let tangential = Acceleration::from_meters_per_second_squared(
            -2. * yaw.as_radians_per_second() * offset_rate.as_meters_per_second()
                - yaw_accel.as_radians_per_second_squared() * displacement[j].as_meters(),
        );
        rows.push(Row {
            time: f64::from(u32::try_from(i).unwrap()) * dt,
            x,
            y: side * y,
            heading: side * heading,
            yaw: side * yaw,
            offset: side * displacement[j],
            side_force: side
                * (cfg.board() * lateral
                    + cfg.rider() * GRAVITY * (displacement[j] / cfg.height())),
            drive_force: cfg.rider() * tangential,
        });
        if i < N {
            // Integrate the unit tangent with Simpson's rule.
            let (s0, c0) = heading.sin_cos();
            let (sm, cm) = path.course(phase(i) + phase(1) / 2., peak).0.sin_cos();
            let (s1, c1) = path.course(phase(i + 1), peak).0.sin_cos();
            let step = cfg.speed() * dt;
            x += step * (c0 + 4. * cm + c1) / 6.;
            y += step * (s0 + 4. * sm + s1) / 6.;
        }
    }
    rows
}

fn report(cfg: Setup, mut out: impl Write) -> io::Result<()> {
    writeln!(
        out,
        "path,first_turn,time_s,x_m,y_m,heading_rad,speed_m_s,curvature_per_m,yaw_rad_s,axle_left_m_s2,rider_left_m_s2,rider_forward_m_s2,offset_m,lean_rad,side_force_n,drive_force_n,required_mu"
    )?;
    for path in PATHS {
        for direction in TurnDirection::ALL {
            let turn = direction.label();
            for r in simulate(cfg, path, direction) {
                let curvature = r.yaw.as_radians_per_second() / cfg.speed().as_meters_per_second();
                let axle_left = cfg.speed().as_meters_per_second() * r.yaw.as_radians_per_second();
                let rider_left = GRAVITY * (r.offset / cfg.height());
                let rider_forward = r.drive_force / cfg.rider();
                let lean = (r.offset / cfg.height()).atan();
                let required_mu = r.side_force.as_newtons().hypot(r.drive_force.as_newtons())
                    / (cfg.total_mass() * GRAVITY).as_newtons();
                writeln!(
                    out,
                    "{path:?},{turn},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9}",
                    r.time.as_seconds(),
                    r.x.as_meters(),
                    r.y.as_meters(),
                    r.heading.as_radians(),
                    cfg.speed().as_meters_per_second(),
                    curvature,
                    r.yaw.as_radians_per_second(),
                    axle_left,
                    rider_left.as_meters_per_second_squared(),
                    rider_forward.as_meters_per_second_squared(),
                    r.offset.as_meters(),
                    lean,
                    r.side_force.as_newtons(),
                    r.drive_force.as_newtons(),
                    required_mu,
                )?;
            }
        }
    }
    out.flush()
}

fn main() -> io::Result<()> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.as_slice() == ["--qualify-demo"] {
        qualification::print_demo();
        return Ok(());
    }
    if let [flag, file, options @ ..] = args.as_slice()
        && flag == "--check"
    {
        return capture::check(file, options);
    }
    let cfg = match args.as_slice() {
        [speed, radius, rider, board, height] => {
            Setup::parse([speed, radius, rider, board, height]).ok()
        }
        _ => None,
    };
    let Some(cfg) = cfg else {
        eprintln!(
            "usage: turns SPEED_M_S (0.1..30) MIN_RADIUS_M (0.25..100) RIDER_KG (1..500) BOARD_KG (1..100) COM_HEIGHT_M (0.1..3)\n       turns --check FILE [circle|carve|eight left|right SPEED_M_S MIN_RADIUS_M START_S]\n       turns --qualify-demo"
        );
        std::process::exit(2);
    };
    report(cfg, io::BufWriter::new(io::stdout().lock()))
}
