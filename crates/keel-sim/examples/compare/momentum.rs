//! Host-only falsification of two estimates of rider angular velocity.
//! Neither estimate receives rider state or the simulated plant parameters.
use super::{Case, DT, KT, LIMIT, Maneuver, Mode, Plant, START, Sensor, riders};
#[cfg(test)]
mod tests;

#[derive(Default)]
struct Observer {
    previous: Option<(f64, f64)>,
    low: f64,
    rate: f64,
}

#[derive(Clone, Copy)]
enum Estimate {
    Linear,
    Angular,
}

impl Observer {
    // The interval mean current ends at this rotor/gyro acquisition.
    fn update(&mut self, kind: Estimate, rotor: f64, gyro: f64, iq: f64) -> f64 {
        let plant = Plant::default_fixture();
        let board = plant.board();
        let rider = plant.rider();
        let radius = board.radius().as_meters();
        let speed = radius * (rotor + gyro);
        let Some((prev_v, prev_rate)) = self.previous.replace((speed, gyro)) else {
            return 0.;
        };
        let arm = rider.lever_arm_kg_m();
        let a = (speed - prev_v) / DT;
        let torque = KT * iq;
        match kind {
            Estimate::Linear => {
                // Unmeasured resistance enters exactly like rider acceleration.
                let mass = plant.effective_translating_mass().as_kilograms();
                let z = (torque / radius - mass * a) / arm;
                self.rate += -(-2. * DT).exp_m1() * (z / 2. - self.rate);
            }
            Estimate::Angular => {
                // Add the two pitch equations to eliminate ankle torque.
                // Near level z = w² p - p'' for rider lean p. Filtering by
                // -s/(s+w)² gives (s-w)/(s+w) times p': low frequencies
                // reverse sign. This is deliberately not an exact inverse.
                let inertia = rider.inertia_about_axle().as_kilogram_meters_squared();
                let w = (arm * 9.81 / inertia).sqrt();
                let deck_inertia = board.deck_inertia().as_kilogram_meters_squared();
                let z = (arm * a + deck_inertia * (gyro - prev_rate) / DT + torque) / inertia;
                // Exact transition for a constant interval input.
                let change = z - self.low;
                self.rate = (-w * DT).exp() * (self.rate - DT * change);
                self.low += -(-w * DT).exp_m1() * change;
            }
        }
        self.rate
    }
}

#[derive(Debug, Clone, Copy)]
pub(super) enum Policy {
    Fixed,
    Soft,
    Linear,
    FixedLinear,
    Angular,
    FixedAngular,
    Rotor,
    Support,
    KnownForce,
}

#[derive(Debug, Clone, Copy)]
pub(super) enum Stress {
    Clean,
    Drag,
    Bias,
    SmallWheel,
    LargeWheel,
    Noise,
    Stale,
    Spin,
}

impl Stress {
    pub(super) fn radius_scale(self) -> f64 {
        match self {
            Self::SmallWheel => 0.95,
            Self::LargeWheel => 1.05,
            Self::Clean | Self::Drag | Self::Bias | Self::Noise | Self::Stale | Self::Spin => 1.,
        }
    }
}

#[derive(Default)]
pub(super) struct Bench<const N: usize> {
    imu: Sensor<(f64, f64), N>,
    motor: Sensor<(f64, f64), N>,
    pub(super) mean_iq: f64,
    observer: Observer,
    rotor_low: Option<f64>,
}

impl<const N: usize> Bench<N> {
    pub(super) fn command(
        &mut self,
        tick: u32,
        policy: Policy,
        stress: Stress,
        pitch: f64,
        gyro: f64,
        rotor: f64,
    ) -> f64 {
        let burst = (START + 25..START + 40).contains(&tick);
        let mut iq = self.mean_iq;
        let mut wheel = rotor;
        let mut rate = gyro;
        match stress {
            Stress::Bias if tick >= START => iq += 0.5,
            Stress::Noise => {
                let t = f64::from(tick);
                wheel += 0.05 * (1.23 * t).sin();
                rate += 0.002 * (0.71 * t).cos();
                iq += 0.2 * (0.37 * t).sin();
            }
            // Unannounced loss of rolling kinematics in the encoder only.
            // The mechanical model has no airborne dynamics.
            Stress::Spin if burst => wheel += 50.,
            Stress::Clean
            | Stress::Drag
            | Stress::Bias
            | Stress::SmallWheel
            | Stress::LargeWheel
            | Stress::Stale
            | Stress::Spin => {}
        }
        let fresh = !(if let Stress::Stale = stress {
            burst
        } else {
            false
        });
        let motor = self.motor.sample(tick, fresh.then_some((wheel, iq)));
        let Some(imu) = self.imu.sample(tick, Some((pitch, rate))) else {
            return 0.;
        };
        let (angle, gyro) = imu.value;
        let base = match policy {
            Policy::Fixed | Policy::FixedLinear | Policy::FixedAngular | Policy::Rotor => {
                512. * angle + 27.2 * gyro
            }
            Policy::Support => 120. * angle + 27.2 * gyro,
            Policy::Soft | Policy::Linear | Policy::Angular | Policy::KnownForce => {
                120. * angle + 18. * gyro
            }
        };
        let correction = if let Some(sample) = motor.filter(|m| m.tick == imu.tick) {
            let (rotor, iq) = sample.value;
            match policy {
                Policy::Soft | Policy::Fixed => 0.,
                Policy::Support => {
                    // Linear integrates residual acceleration with pole 2/s.
                    // Undo that normalization to get low-passed wheel torque.
                    let plant = Plant::default_fixture();
                    let rate = self.observer.update(Estimate::Linear, rotor, gyro, iq);
                    let torque = rate
                        * 2.
                        * plant.rider().lever_arm_kg_m()
                        * plant.board().radius().as_meters();
                    0.75 * torque.clamp(-15., 15.)
                }
                Policy::Linear | Policy::FixedLinear | Policy::KnownForce => {
                    250. * self.observer.update(Estimate::Linear, rotor, gyro, iq)
                }
                Policy::Angular | Policy::FixedAngular => {
                    250. * self.observer.update(Estimate::Angular, rotor, gyro, iq)
                }
                Policy::Rotor => {
                    // Oppose recent relative rotor motion. Seed at cruise.
                    let low = self.rotor_low.get_or_insert(rotor);
                    let high = rotor - *low;
                    *low += -(-2. * DT).exp_m1() * high;
                    -5. * high
                }
            }
        } else {
            self.observer = Observer::default();
            self.rotor_low = None;
            0.
        };
        ((base + correction) / KT).clamp(-LIMIT, LIMIT)
    }
}

pub(super) fn report<const N: usize, const R: usize>(key: &str, case: Case) {
    let stresses: &[Stress] = match case.maneuver {
        Maneuver::Coast => &[Stress::Clean, Stress::Drag, Stress::Bias, Stress::Noise],
        Maneuver::Bump => &[
            Stress::Clean,
            Stress::SmallWheel,
            Stress::LargeWheel,
            Stress::Stale,
            Stress::Spin,
        ],
        Maneuver::Probe | Maneuver::Accelerate | Maneuver::Brake => &[Stress::Clean],
    };
    for &stress in stresses {
        for policy in [
            Policy::Fixed,
            Policy::Soft,
            Policy::Linear,
            Policy::FixedLinear,
            Policy::Angular,
            Policy::FixedAngular,
            Policy::Rotor,
            Policy::KnownForce,
        ] {
            if let Policy::KnownForce = policy
                && let Stress::Drag = stress
            {
                // This is the supported known-force pairing.
            } else if let Policy::KnownForce = policy {
                continue;
            }
            riders::report_one::<N, R>(
                &format!("{key},{stress:?},{policy:?}"),
                case,
                riders::Profile::Original,
                Mode::Study(policy, stress),
            );
        }
    }
}
