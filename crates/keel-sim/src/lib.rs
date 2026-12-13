//! Host-only Keel mechanics. All quantities use SI units, angles in radians.
#![forbid(unsafe_code)]

/// A smooth rise (positive) or dip (negative) in the axle path.
/// The path is prescribed directly, without a tire deformation model.
#[derive(Clone, Copy, Debug)]
pub struct Feature {
    /// Center along signed arc length (m).
    pub center: f64,
    /// Total arc length from entry to exit (m).
    pub length: f64,
    /// Peak vertical displacement relative to the underlying grade (m).
    pub height: f64,
}

#[derive(Clone, Copy)]
struct Path {
    elevation: f64,
    angle: f64,
    curvature: f64,
}

impl Model {
    fn path(self, x: f64) -> Path {
        let incline = self.grade.sin();
        let mut path = Path {
            elevation: x * incline,
            angle: self.grade,
            curvature: 0.,
        };
        if let Some(end) = self.grade_entry {
            // Integrate a smoothstep in dz/dx along signed arc length.
            let u = (x / end).clamp(0., 1.);
            let weight = u * u * (3. - 2. * u);
            let angle = (incline * weight).asin();
            path = Path {
                elevation: incline * (end * u.powi(3) * (1. - 0.5 * u) + (x - end * u) * weight),
                angle,
                curvature: incline * 6. * u * (1. - u) / (end * angle.cos()),
            };
        }
        if let Some((start, length)) = self.grade_exit {
            let dir = start.signum();
            let s = dir * (x - start);
            if s > 0. {
                let u = (s / length).clamp(0., 1.);
                let weight = 1. - u * u * (3. - 2. * u);
                let angle = (incline * weight).asin();
                let dw_dx = dir * (-6. * u * (1. - u) / length);
                let base_elev = self
                    .grade_entry
                    .map_or(start * incline, |end| incline * (start - 0.5 * end));
                let delta_elev = dir * incline * length * (u - u.powi(3) * (1. - 0.5 * u));
                path = Path {
                    elevation: base_elev + delta_elev,
                    angle,
                    curvature: incline * dw_dx / angle.cos(),
                };
            }
        }
        let Some(f) = self.feature else {
            return path;
        };
        let u = (x - f.center) / f.length;
        if u.abs() >= 0.5 {
            return path;
        }
        // cos^4 has continuous height, slope and curvature at both ends.
        // With arc length x, dz/dx = sin(angle), d(angle)/dx = curvature.
        let (sin, cos) = (core::f64::consts::PI * u).sin_cos();
        let k = core::f64::consts::PI / f.length;
        let angle = (path.angle.sin() - 4. * f.height * k * cos.powi(3) * sin).asin();
        let second = 4. * f.height * k.powi(2) * cos.powi(2) * (3. * sin.powi(2) - cos.powi(2));
        Path {
            elevation: path.elevation + f.height * cos.powi(4),
            angle,
            curvature: (path.curvature * path.angle.cos() + second) / angle.cos(),
        }
    }
}

#[cfg(test)]
mod mechanics_tests;
#[cfg(test)]
mod terrain_tests;

const G: f64 = 9.81;

/// Rigid wheel in rolling contact along a prescribed axle path. The board
/// center of mass and effective ankle pivot coincide with the axle.
#[derive(Clone, Copy, Debug)]
pub struct Model {
    /// Total translating mass, including the rider (kg).
    pub mass: f64,
    /// Rider mass (kg).
    pub rider_mass: f64,
    /// Distance from axle to rider center of mass (m).
    pub height: f64,
    /// Rolling radius (m).
    pub radius: f64,
    /// Axial moment of the rotating assembly (kg m²).
    pub wheel_inertia: f64,
    /// Deck pitch moment about the axle (kg m²).
    pub deck_inertia: f64,
    /// Rider moment about the rider center of mass (kg m²).
    pub rider_inertia: f64,
    /// Passive ankle stiffness (Nm/rad).
    pub stiffness: f64,
    /// Passive ankle damping (Nm s/rad).
    pub damping: f64,
    /// Positive uphill in the direction of increasing position (rad).
    pub grade: f64,
    /// Signed distance from the flat origin to the full grade (m).
    pub grade_entry: Option<f64>,
    /// Optional crest `(start_m, length_m)` returning smoothly from `grade` to flat.
    pub grade_exit: Option<(f64, f64)>,
    /// Optional rise or dip superimposed on the grade.
    pub feature: Option<Feature>,
}

impl Default for Model {
    /// Synthetic sensitivity fixture. No board or rider calibration is implied.
    fn default() -> Self {
        Self {
            mass: 85.0,
            rider_mass: 70.0,
            height: 1.0,
            radius: 0.1325,
            wheel_inertia: 0.06,
            deck_inertia: 0.5,
            rider_inertia: 8.0,
            stiffness: 120.0,
            damping: 6.0,
            grade: 0.0,
            grade_entry: None,
            grade_exit: None,
            feature: None,
        }
    }
}

/// World-referenced angles increase clockwise. Positive deck angle is nose down.
#[derive(Clone, Copy, Debug, Default)]
pub struct State {
    /// Signed arc length along the axle path (m).
    pub x: f64,
    /// Signed axle velocity (m/s).
    pub speed: f64,
    /// Deck angle from horizontal (rad).
    pub deck: f64,
    /// Deck velocity (rad/s).
    pub deck_rate: f64,
    /// Rider lean from vertical (rad).
    pub rider: f64,
    /// Rider angular velocity (rad/s).
    pub rider_rate: f64,
}

/// Held loads on the mechanical plant.
#[derive(Clone, Copy, Debug, Default)]
pub struct Loads {
    /// Actual wheel torque, with the opposite reaction on the deck (Nm).
    pub motor: f64,
    /// Active torque applied by the rider to their body against the deck (Nm).
    pub ankle: f64,
    /// Signed external force along the track applied at the axle (N).
    pub force: f64,
}

/// Instantaneous motion and the tire forces required to realize it.
#[derive(Clone, Copy, Debug)]
pub struct Response {
    /// Tangential acceleration (m/s²).
    pub axle: f64,
    /// Deck angular acceleration (rad/s²).
    pub deck: f64,
    /// Rider angular acceleration (rad/s²).
    pub rider: f64,
    /// Tangential contact force (N).
    pub friction: f64,
    /// Normal contact force (N).
    pub normal: f64,
}

impl Model {
    fn valid(self) -> bool {
        [
            self.mass,
            self.rider_mass,
            self.height,
            self.radius,
            self.wheel_inertia,
            self.deck_inertia,
            self.rider_inertia,
        ]
        .into_iter()
        .all(|p| p.is_finite() && p > 0.0)
            && self.mass > self.rider_mass
            && [self.stiffness, self.damping]
                .into_iter()
                .all(|p| p.is_finite() && p >= 0.0)
            && self.grade.abs() < core::f64::consts::FRAC_PI_2
            && self
                .grade_entry
                .is_none_or(|end| end.is_finite() && end != 0.)
            && self.grade_exit.is_none_or(|(start, length)| {
                start.is_finite()
                    && length.is_finite()
                    && start != 0.
                    && length > 0.
                    && self.grade_entry.is_none_or(|end| {
                        end.signum() == start.signum() && start.abs() >= end.abs()
                    })
            })
            && self.feature.is_none_or(|f| {
                // Maximum absolute derivative of cos^4(pi x/L).
                let slope = 0.75 * 3_f64.sqrt() * core::f64::consts::PI * f.height.abs() / f.length;
                f.center.is_finite()
                    && f.length.is_finite()
                    && f.length > 0.
                    && self.grade.sin().abs() + slope < 1.
            })
    }

    /// Solve the coupled translation and rider equations. Returns no result
    /// for invalid parameters, nonfinite data or a singular mass matrix.
    #[must_use]
    pub fn evaluate(self, s: State, loads: Loads) -> Option<Response> {
        if !self.valid() || !s.valid() {
            return None;
        }
        let path = self.path(s.x);
        let (sin, cos) = (s.rider + path.angle).sin_cos();
        // The wheel contact point traces the normal offset of the axle path.
        // At a cusp that offset no longer defines a rolling surface.
        if 1. + self.radius * path.curvature <= 0. {
            return None;
        }
        let normal_accel = path.curvature * s.speed.powi(2);
        let arm = self.rider_mass * self.height;
        let reflected = self.wheel_inertia / self.radius.powi(2);
        let mass = self.mass + reflected;
        let cross = arm * cos;
        let inertia = self.rider_inertia + arm * self.height;
        let det = mass * inertia - cross * cross;
        if !det.is_finite() || det <= 0.0 {
            return None;
        }
        let joint = loads.ankle
            - self.stiffness * (s.rider - s.deck)
            - self.damping * (s.rider_rate - s.deck_rate);
        let drive = loads.motor / self.radius;
        let force = drive + loads.force - self.mass * G * path.angle.sin()
            + arm * sin * s.rider_rate.powi(2);
        // The rider's forward tangent projects onto the path normal as
        // -sin(rider + angle). Move that acceleration to the right side.
        let torque = arm * G * s.rider.sin() + joint + arm * sin * normal_accel;
        let axle = (inertia * force - cross * torque) / det;
        let rider = (mass * torque - cross * force) / det;
        let deck = (-loads.motor - joint) / self.deck_inertia;
        let friction = drive - reflected * axle;
        let normal = self.mass * G * path.angle.cos() + self.mass * normal_accel
            - arm * (sin * rider + cos * s.rider_rate.powi(2));
        [axle, rider, deck, friction, normal]
            .into_iter()
            .all(f64::is_finite)
            .then_some(Response {
                axle,
                deck,
                rider,
                friction,
                normal,
            })
    }
}

/// Board observations at the axle, before calibration, quantization and delay.
#[derive(Debug, Clone, Copy)]
pub struct Observation {
    /// Specific force along the deck (m/s²).
    pub forward: f64,
    /// Specific force normal to the deck (m/s²).
    pub up: f64,
    /// Pitch rate (rad/s).
    pub gyro: f64,
    /// Mechanical angular velocity of the wheel relative to the deck (rad/s).
    pub rotor_rate: f64,
}

/// First violated premise of the rolling model.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Exit {
    /// Invalid data.
    Invalid,
    /// No positive contact force.
    Lift,
    /// Friction demand exceeds the surface limit.
    Slip,
    /// Outside the comparison envelope.
    Angle,
}

impl Response {
    /// Evaluate the current sample before comparing trajectories.
    #[must_use]
    pub fn exit(self, s: State, mu: f64) -> Option<Exit> {
        let limit = 15_f64.to_radians();
        if !mu.is_finite()
            || mu < 0.0
            || !s.valid()
            || ![self.axle, self.deck, self.rider, self.normal, self.friction]
                .into_iter()
                .all(f64::is_finite)
        {
            Some(Exit::Invalid)
        } else if self.normal <= 0.0 {
            Some(Exit::Lift)
        } else if self.friction.abs() > mu * self.normal {
            Some(Exit::Slip)
        } else if s.rider.abs().max(s.deck.abs()) > limit {
            Some(Exit::Angle)
        } else {
            None
        }
    }
}

impl State {
    fn valid(self) -> bool {
        [
            self.x,
            self.speed,
            self.deck,
            self.deck_rate,
            self.rider,
            self.rider_rate,
        ]
        .into_iter()
        .all(f64::is_finite)
    }

    fn offset(self, rate: Self, h: f64) -> Self {
        Self {
            x: self.x + h * rate.x,
            speed: self.speed + h * rate.speed,
            deck: self.deck + h * rate.deck,
            deck_rate: self.deck_rate + h * rate.deck_rate,
            rider: self.rider + h * rate.rider,
            rider_rate: self.rider_rate + h * rate.rider_rate,
        }
    }
}

impl Model {
    /// Mechanical energy in joules. Construct rider velocity in world coordinates
    /// independently of the mass matrix used by the acceleration solver.
    #[must_use]
    pub fn energy(self, s: State) -> f64 {
        let path = self.path(s.x);
        let vx = s.speed * path.angle.cos() + self.height * s.rider_rate * s.rider.cos();
        let vy = s.speed * path.angle.sin() - self.height * s.rider_rate * s.rider.sin();
        let twice_kinetic = (self.mass - self.rider_mass) * s.speed.powi(2)
            + self.rider_mass * (vx * vx + vy * vy)
            + self.rider_inertia * s.rider_rate.powi(2)
            + self.wheel_inertia * (s.speed / self.radius).powi(2)
            + self.deck_inertia * s.deck_rate.powi(2);
        0.5 * (twice_kinetic + self.stiffness * (s.rider - s.deck).powi(2))
            + G * (self.mass * path.elevation + self.rider_mass * self.height * s.rider.cos())
    }

    /// Net power entering the mechanical system (W).
    #[must_use]
    pub fn power(self, s: State, loads: Loads) -> f64 {
        let relative = s.rider_rate - s.deck_rate;
        loads.motor * (s.speed / self.radius - s.deck_rate)
            + loads.force * s.speed
            + loads.ankle * relative
            - self.damping * relative.powi(2)
    }

    /// Sensor projection. Unknown grade, rider motion and external forces
    /// stay private to the plant. The sensor is coincident with the axle.
    #[must_use]
    pub fn observe(self, s: State, loads: Loads) -> Option<Observation> {
        let a = self.evaluate(s, loads)?.axle;
        let path = self.path(s.x);
        let normal = path.curvature * s.speed.powi(2);
        let (sin, cos) = (path.angle + s.deck).sin_cos();
        let forward = a * cos - normal * sin - G * s.deck.sin();
        let up = a * sin + normal * cos + G * s.deck.cos();
        let rotor_rate = s.speed / self.radius - s.deck_rate;
        [forward, up, rotor_rate]
            .into_iter()
            .all(f64::is_finite)
            .then_some(Observation {
                forward,
                up,
                gyro: s.deck_rate,
                rotor_rate,
            })
    }

    fn derivative(self, s: State, loads: Loads) -> Option<State> {
        let r = self.evaluate(s, loads)?;
        Some(State {
            x: s.speed,
            speed: r.axle,
            deck: s.deck_rate,
            deck_rate: r.deck,
            rider: s.rider_rate,
            rider_rate: r.rider,
        })
    }

    /// One classical fourth-order Runge–Kutta step, with loads held for
    /// `dt` seconds. Returns None on invalid input or arithmetic overflow.
    /// A caller must check contact and angle limits at each sample.
    #[must_use]
    pub fn step(self, s: State, loads: Loads, dt: f64) -> Option<State> {
        if !(dt.is_finite() && dt > 0.0) {
            return None;
        }
        let k1 = self.derivative(s, loads)?;
        let k2 = self.derivative(s.offset(k1, dt / 2.0), loads)?;
        let k3 = self.derivative(s.offset(k2, dt / 2.0), loads)?;
        let k4 = self.derivative(s.offset(k3, dt), loads)?;
        let next = s
            .offset(k1, dt / 6.0)
            .offset(k2, dt / 3.0)
            .offset(k3, dt / 3.0)
            .offset(k4, dt / 6.0);
        next.valid().then_some(next)
    }
}

/// Delayed observations and bounded actuator response.
pub mod timing;
