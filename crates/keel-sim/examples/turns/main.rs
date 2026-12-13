//! Inverse dynamics of periodic flat-ground turns. The axle follows a
//! prescribed course. Only the rider's lateral motion is solved here.
use std::f64::consts::TAU;
use std::io::{self, Write};

mod capture;
#[cfg(test)]
mod tests;

const G: f64 = 9.81;
const N: usize = 2048;
const PATHS: [Path; 3] = [Path::Circle, Path::Carve, Path::Eight];

#[derive(Clone, Copy)]
struct Setup {
    speed: f64,
    radius: f64,
    rider: f64,
    board: f64,
    height: f64,
}

impl Setup {
    fn parse(args: [&str; 5]) -> Option<Self> {
        // Bound the numerical experiment. These are not operating limits.
        let [
            Some(speed),
            Some(radius),
            Some(rider),
            Some(board),
            Some(height),
        ] = args.map(|s| s.parse::<f64>().ok())
        else {
            return None;
        };
        ((0.1..=30.).contains(&speed)
            && (0.25..=100.).contains(&radius)
            && (1.0..=500.).contains(&rider)
            && (1.0..=100.).contains(&board)
            && (0.1..=3.).contains(&height))
        .then_some(Self {
            speed,
            radius,
            rider,
            board,
            height,
        })
    }
}

#[derive(Clone, Copy, Debug)]
enum Path {
    Circle,
    Carve,
    Eight,
}

impl Path {
    fn amplitude(self) -> f64 {
        match self {
            Self::Circle => 1.,
            Self::Carve => 0.5,
            // First positive A with integral cos(A cos u) du = 0 over
            // [0, pi]. Each half-period then returns to the crossing.
            Self::Eight => 2.404_825_557_695_773,
        }
    }

    fn course(self, phase: f64, peak: f64) -> (f64, f64, f64) {
        match self {
            Self::Circle => (phase, peak, 0.),
            Self::Carve | Self::Eight => {
                let (s, c) = phase.sin_cos();
                let a = self.amplitude();
                (-a * c, peak * s, peak * peak * c / a)
            }
        }
    }
}

struct Row {
    time: f64,
    x: f64,
    y: f64,
    heading: f64,
    yaw: f64,
    offset: f64,
    side_force: f64,
    drive_force: f64,
}

fn phase(i: usize) -> f64 {
    TAU * f64::from(u32::try_from(i).unwrap()) / f64::from(u32::try_from(N).unwrap())
}

// Point rider at fixed height h, offset q left of the axle, no roll
// moment about the support. The rotating left axis gives lateral
// acceleration v*w + q'' - w²*q = g*q/h, with w the course yaw rate.
// Solve the bounded periodic response, not a causal steering law.
fn offsets(cfg: Setup, path: Path, dt: f64) -> Vec<f64> {
    let peak = cfg.speed / cfg.radius;
    if let Path::Circle = path {
        return vec![cfg.speed * peak / (G / cfg.height + peak * peak); N];
    }
    // The forcing is odd about each zero crossing. The periodic solution
    // is unique and shares that symmetry. Solve one half with zero ends
    // by tridiagonal elimination, then reflect it into the other half.
    let mut q = vec![0.; N];
    let mut inverse = vec![0.; N / 2];
    for i in 1..N / 2 {
        let yaw = peak * phase(i).sin();
        let diag = 2. + dt * dt * (G / cfg.height + yaw * yaw);
        inverse[i] = (diag - inverse[i - 1]).recip();
        q[i] = (dt * dt * cfg.speed * yaw + q[i - 1]) * inverse[i];
    }
    for i in (1..N / 2).rev() {
        q[i] += inverse[i] * q[i + 1];
        q[i + N / 2] = -q[i];
    }
    q
}

fn simulate(cfg: Setup, path: Path, side: f64) -> Vec<Row> {
    let peak = cfg.speed / cfg.radius;
    let dt = phase(1) * path.amplitude() / peak;
    let displacement = offsets(cfg, path, dt);
    let (mut x, mut y) = (0., 0.);
    let mut rows = Vec::with_capacity(N + 1);
    for i in 0..=N {
        // Include the closing sample, with continuous heading on circles.
        let j = i % N;
        let (heading, yaw, yaw_accel) = path.course(phase(i), peak);
        let offset_rate = (displacement[(j + 1) % N] - displacement[(j + N - 1) % N]) / (2. * dt);
        let lateral = cfg.speed * yaw;
        // At fixed axle speed, moving the rider inside the turn changes
        // forward momentum. Include both terms from the rotating frame.
        let tangential = -2. * yaw * offset_rate - yaw_accel * displacement[j];
        rows.push(Row {
            time: f64::from(u32::try_from(i).unwrap()) * dt,
            x,
            y: side * y,
            heading: side * heading,
            yaw: side * yaw,
            offset: side * displacement[j],
            side_force: side * (cfg.board * lateral + cfg.rider * G * displacement[j] / cfg.height),
            drive_force: cfg.rider * tangential,
        });
        if i < N {
            // Integrate the unit tangent with Simpson's rule.
            let (s0, c0) = heading.sin_cos();
            let (sm, cm) = path.course(phase(i) + phase(1) / 2., peak).0.sin_cos();
            let (s1, c1) = path.course(phase(i + 1), peak).0.sin_cos();
            x += cfg.speed * dt * (c0 + 4. * cm + c1) / 6.;
            y += cfg.speed * dt * (s0 + 4. * sm + s1) / 6.;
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
        for (turn, side) in [("left", 1.), ("right", -1.)] {
            for r in simulate(cfg, path, side) {
                writeln!(
                    out,
                    "{path:?},{turn},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9}",
                    r.time,
                    r.x,
                    r.y,
                    r.heading,
                    cfg.speed,
                    r.yaw / cfg.speed,
                    r.yaw,
                    cfg.speed * r.yaw,
                    G * r.offset / cfg.height,
                    r.drive_force / cfg.rider,
                    r.offset,
                    (r.offset / cfg.height).atan(),
                    r.side_force,
                    r.drive_force,
                    r.side_force.hypot(r.drive_force) / ((cfg.board + cfg.rider) * G)
                )?;
            }
        }
    }
    out.flush()
}

fn main() -> io::Result<()> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if let [flag, file, options @ ..] = args.as_slice()
        && flag == "--check"
    {
        return capture::check(file, options);
    }
    let cfg = match args.as_slice() {
        [speed, radius, rider, board, height] => {
            Setup::parse([speed, radius, rider, board, height])
        }
        _ => None,
    };
    let Some(cfg) = cfg else {
        eprintln!(
            "usage: turns SPEED_M_S (0.1..30) MIN_RADIUS_M (0.25..100) RIDER_KG (1..500) BOARD_KG (1..100) COM_HEIGHT_M (0.1..3)\n       turns --check FILE [circle|carve|eight left|right SPEED_M_S MIN_RADIUS_M START_S]"
        );
        std::process::exit(2);
    };
    report(cfg, io::BufWriter::new(io::stdout().lock()))
}
