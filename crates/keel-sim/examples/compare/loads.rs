use super::{Case, DT, KT, Mode, Plant, Row, START, Score, status};
use keel_sim::{BoardMechanics, RiderMechanics, TerrainProfile, units::Mass};

#[cfg(test)]
mod tests;

#[derive(Clone, Copy)]
struct Sample {
    tick: u32,
    rotor: f64,
    gyro: f64,
    mean_iq: f64, // interval ending at tick
}

fn residual(plant: Plant, before: Sample, after: Sample) -> Option<[f64; 2]> {
    if after.tick.wrapping_sub(before.tick) != 1 {
        return None;
    }
    let board = plant.board();
    let rider = plant.rider();
    let radius = board.radius().as_meters();
    let total_mass = plant.total_mass().as_kilograms();
    let axle = |s: Sample| radius * (s.rotor + s.gyro);
    let accel = (axle(after) - axle(before)) / DT;
    let torque = after.mean_iq * KT;
    // Trail Feel's matched free-minus-measured acceleration, in newtons,
    // for the lossless, level fixture.
    let rigid = torque / radius - total_mass * accel;

    // Eliminate the internal joint torque and rider angular acceleration
    // from the linearized equations at upright. A leaning rider still
    // contributes a gravity term. This is not an estimate of grade.
    let arm = rider.lever_arm_kg_m();
    let ratio = arm / rider.inertia_about_axle().as_kilogram_meters_squared();
    let effective = plant.effective_translating_mass().as_kilograms() - arm * ratio;
    let deck_accel = (after.gyro - before.gyro) / DT;
    let coupled = torque / radius
        + ratio * (torque + board.deck_inertia().as_kilogram_meters_squared() * deck_accel)
        - effective * accel;
    (rigid.is_finite() && coupled.is_finite()).then_some([rigid, coupled])
}

#[derive(Debug, Clone, Copy)]
enum Input {
    Clean,
    Noisy,
}

impl Input {
    fn sample(self, r: Row, mean_iq: f64) -> Sample {
        // Derive the encoder from the plant geometry, independently of the
        // observer's mass hypothesis. All runs use the same wheel.
        let radius = BoardMechanics::default_fixture().radius().as_meters();
        let deck_rate = r.state.deck_rate().as_radians_per_second();
        let mut sample = Sample {
            tick: r.tick,
            rotor: r.state.speed().as_meters_per_second() / radius - deck_rate,
            gyro: deck_rate,
            mean_iq,
        };
        if let Self::Noisy = self {
            // A deterministic stress input, not a measured noise spectrum.
            // Key by channel and tick so overlapping intervals and every
            // observer configuration receive identical endpoint readings.
            let perturb = |channel: u32| {
                let mut x = r.tick.wrapping_add(channel);
                x = (x ^ (x >> 16)).wrapping_mul(0x7feb_352d);
                x = (x ^ (x >> 15)).wrapping_mul(0x846c_a68b);
                2. * f64::from(x ^ (x >> 16)) / f64::from(u32::MAX) - 1.
            };
            sample.rotor += 0.01 / radius * perturb(0x1000);
            sample.gyro += 0.5_f64.to_radians() * perturb(0x2000);
            sample.mean_iq += 0.5 * perturb(0x3000);
        }
        sample
    }
}

struct Audit {
    input: Input,
    weight: f64,
    last: Option<u32>,
    filtered: [f64; 2],
}

impl Audit {
    fn new(tau_ms: u32, input: Input) -> Self {
        Self {
            input,
            weight: -(-DT * 1000. / f64::from(tau_ms)).exp_m1(),
            last: None,
            filtered: [0.; 2],
        }
    }

    // The prefix ends at the current simulation tick. Buffer the faster
    // channel until the gyro, rotor and preceding mean Iq can be paired.
    fn arrive(&mut self, history: &[Row], delay: usize, plant: Plant) -> Option<[f64; 2]> {
        let captured = history.get(..history.len().checked_sub(delay)?)?;
        let [.., a, b] = captured else { return None };
        // Encoder and gyro are endpoint readings. Current in row a is the
        // interval mean between a and b. It becomes observable at b.
        let before = self.input.sample(*a, 0.);
        let after = self.input.sample(*b, a.current);
        let aligned = self.last.is_none_or(|last| last == a.tick);
        self.last = Some(b.tick);
        let Some(raw) = residual(plant, before, after).filter(|_| aligned) else {
            self.filtered = [0.; 2];
            return None;
        };

        for (value, input) in self.filtered.iter_mut().zip(raw) {
            *value += self.weight * (input - *value);
        }
        Some(self.filtered)
    }

    fn windows(
        mut self,
        case: Case,
        imu_delay: usize,
        assumed: Plant,
        rows: &[Row],
    ) -> [Window; 2] {
        let mut active = Window::default();
        let mut release = Window::default();
        for (i, (a, b)) in rows.iter().zip(rows.iter().skip(1)).enumerate() {
            let Some(estimate) = self.arrive(&rows[..=i], imu_delay.max(2), assumed) else {
                continue;
            };

            if (START..case.release()).contains(&a.tick) {
                active.observe(*a, *b, estimate);
            } else if (case.release()..case.release() + 500).contains(&a.tick) {
                release.observe(*a, *b, estimate);
            }
        }
        [active, release]
    }
}

#[derive(Default)]
struct Window {
    samples: u32,
    squared_error: [f64; 2],
    ankle_j: f64,
    motor_deck_j: f64,
}

impl Window {
    fn observe(&mut self, a: Row, b: Row, estimated: [f64; 2]) {
        self.samples += 1;
        // Compare with the actual resisting force when the estimate becomes
        // available. This counts the cost of filtering and transport delay.
        for (sum, value) in self.squared_error.iter_mut().zip(estimated) {
            *sum += (value + a.force).powi(2);
        }
        let deck = (b.state.deck() - a.state.deck()).as_radians();
        let relative = (b.state.rider() - a.state.rider()).as_radians() - deck;
        self.ankle_j += a.ankle * relative;
        self.motor_deck_j -= a.current * KT * deck;
    }

    fn write(&self, key: &str, phase: &str, expected: u32) {
        let metrics = if self.samples == 0 {
            ",,,".to_owned()
        } else {
            let [rigid, coupled] = self
                .squared_error
                .map(|s| (s / f64::from(self.samples)).sqrt());
            format!(
                "{rigid:.6},{coupled:.6},{:.6},{:.6}",
                self.ankle_j, self.motor_deck_j
            )
        };
        println!("{key},{phase},{},{expected},{metrics}", self.samples);
    }
}

pub(super) fn report(
    key: &str,
    case: Case,
    mode: Mode<'_>,
    score: &Score,
    imu_delay: usize,
    rows: &[Row],
) {
    for mass in [55., 85., 115.] {
        let assumed = Plant::new(
            BoardMechanics::default_fixture(),
            RiderMechanics::default_fixture()
                .try_with_mass(Mass::from_kilograms(mass - 15.))
                .expect("valid rider mass"),
            TerrainProfile::flat(),
        );
        for input in [Input::Clean, Input::Noisy] {
            for tau_ms in [10, 30, 120] {
                let [active, release] =
                    Audit::new(tau_ms, input).windows(case, imu_delay, assumed, rows);
                let label = format!("{key},{mode:?},{},{mass},{input:?},{tau_ms}", status(score));
                active.write(&label, "stimulus", case.release() - START);
                release.write(&label, "release", 500);
            }
        }
    }
}
