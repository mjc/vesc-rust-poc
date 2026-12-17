//! Paired riding experiments on the host. No package or device I/O.
mod climbs;
mod impedance;
mod loads;
mod momentum;
mod predictive;
mod refloat;
mod response;
mod riders;
mod rolling;
mod support;
mod terrain;
#[cfg(test)]
mod tests;
mod trail_feel;
use keel_sim::{
    AppliedLoads, BoardMechanics, ContactMode, ContactState, EnvelopeExit, FrictionLimit, GRAVITY,
    Plant, PlantState, RiderMechanics, TerrainProfile, TimeStep,
    timing::{CurrentAuthority, Delivered, Drive, FiniteCurrent, MotorLag, Reading, Sensor},
    units::{Angle, Current, Force, Mass, Seconds, Speed, Torque},
};
use refloat::Refloat;
use vescpkg_rs_units as vesc_units;

type InertialReading = Reading<(f64, f64, f64)>;
type MotorReading = Reading<(f64, f64)>;
type SensorPair = (Option<InertialReading>, Option<MotorReading>);

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum Exit {
    Invalid,
    Lift,
    Slip,
    Angle,
}

impl From<EnvelopeExit> for Exit {
    fn from(exit: EnvelopeExit) -> Self {
        match exit {
            EnvelopeExit::Lift => Self::Lift,
            EnvelopeExit::Slip => Self::Slip,
            EnvelopeExit::Angle => Self::Angle,
        }
    }
}

const DT: f64 = 0.002;
const CRUISE: f64 = 7.0;
const KT: f64 = 0.62775;
const START: u32 = 100;
const END: u32 = 1250;
const LIMIT: f64 = 60.0;

#[derive(Debug, Clone, Copy)]
enum Mode<'a> {
    Refloat,
    RefloatRolling(&'a str),
    Trail,
    Ride,
    RideTransient,
    Keel,
    Predictive,
    Coupled,
    Impedance(impedance::Law),
    Support(support::Variant),
    Study(momentum::Policy, momentum::Stress),
}

impl<'a> Mode<'a> {
    fn end(self, case: Case) -> u32 {
        if let Self::Study(..) = self {
            case.end().max(2500)
        } else {
            case.end()
        }
    }

    const fn rolling_binary(self) -> Option<&'a str> {
        match self {
            Self::RefloatRolling(binary) => Some(binary),
            Self::Refloat
            | Self::Trail
            | Self::Ride
            | Self::RideTransient
            | Self::Keel
            | Self::Predictive
            | Self::Coupled
            | Self::Impedance(_)
            | Self::Support(_)
            | Self::Study(..) => None,
        }
    }

    fn ride(self) -> keel_core::ride::Ride {
        if let Self::RideTransient = self {
            keel_core::ride::Ride::default().with_transient_support()
        } else {
            keel_core::ride::Ride::default()
        }
    }

    const fn is_coupled(self) -> bool {
        match self {
            Self::Coupled => true,
            Self::Refloat
            | Self::RefloatRolling(_)
            | Self::Trail
            | Self::Ride
            | Self::RideTransient
            | Self::Keel
            | Self::Predictive
            | Self::Impedance(_)
            | Self::Support(_)
            | Self::Study(..) => false,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Maneuver {
    Coast,
    Bump,
    Probe,
    Accelerate,
    Brake,
}

#[derive(Clone, Copy)]
struct Case {
    maneuver: Maneuver,
    direction: f64,
    mass: f64,
    initial_pitch: f64,
    rider_rate_gain: f64,
}

impl Default for Case {
    fn default() -> Self {
        Self {
            maneuver: Maneuver::Bump,
            direction: 1.0,
            mass: 85.0,
            initial_pitch: 0.0,
            rider_rate_gain: 0.4,
        }
    }
}

impl Case {
    fn plant(self) -> Plant {
        let board = BoardMechanics::default_fixture();
        let rider_mass_kg = self.mass - board.mass().as_kilograms();
        Plant::new(
            board,
            RiderMechanics::default_fixture()
                .try_with_mass(Mass::from_kilograms(rider_mass_kg))
                .expect("valid rider mass"),
            TerrainProfile::flat(),
        )
    }

    fn end(self) -> u32 {
        // The small perturbation can stay below the ordinary settling band
        // for several seconds even as it grows.
        if self.maneuver == Maneuver::Probe {
            6250
        } else {
            END
        }
    }

    fn release(self) -> u32 {
        START
            + match self.maneuver {
                Maneuver::Bump | Maneuver::Probe => 50,
                Maneuver::Coast | Maneuver::Accelerate | Maneuver::Brake => 350,
            }
    }
}

// Host hypothesis only. A second-order deck response, neglecting rider
// reaction for gain selection. Fixed nominal deck inertia across all cases.
fn keel(pitch: f64, rate: f64) -> f64 {
    const OMEGA: f64 = 32.0;
    const ZETA: f64 = 0.85;
    const INERTIA: f64 = 0.5;
    let torque = INERTIA * (OMEGA * OMEGA * pitch + 2.0 * ZETA * OMEGA * rate);
    (torque / KT).clamp(-LIMIT, LIMIT)
}

#[derive(Debug, Clone, Copy)]
struct Row {
    tick: u32,
    state: PlantState,
    request: f64,
    current: f64,
    ankle: f64,
    force: f64,
    accel: f64,
    contact: Option<ContactSample>,
}

#[derive(Clone, Copy, Debug)]
struct ContactSample {
    mode: ContactMode,
    gap_m: f64,
    wheel_speed_m_s: f64,
    axle_speed_m_s: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum ContactModel {
    #[default]
    Legacy,
    Tire,
}

impl ContactSample {
    fn mode_name(self) -> &'static str {
        match self.mode {
            ContactMode::Rolling => "rolling",
            ContactMode::Slipping => "slipping",
            ContactMode::Airborne => "airborne",
        }
    }
}

fn contact_sample(contact: ContactState, state: PlantState) -> ContactSample {
    ContactSample {
        mode: contact.mode(),
        gap_m: contact.gap().as_meters(),
        wheel_speed_m_s: contact.wheel_speed().as_meters_per_second(),
        axle_speed_m_s: state.speed().as_meters_per_second(),
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Settlement {
    #[default]
    Unsettled,
    Settled {
        ms: u32,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RunOutcome {
    Completed(Settlement),
    Exited { tick: u32, reason: Exit },
}

impl Default for RunOutcome {
    fn default() -> Self {
        Self::Completed(Settlement::Unsettled)
    }
}

#[derive(Debug, Default)]
struct Score {
    peak_deg: f64,
    rms_a: f64,
    delta_speed: f64,
    outcome: RunOutcome,
    impulse: f64,
    peak_shift: f64,
    constrained_ms: u32,
    normal_range: Option<(f64, f64)>,
    invalid_detail: Option<InvalidDetail>,
    final_contact: Option<(u32, ContactSample)>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum InvalidDetail {
    RideRateOutOfRange { rate_rad_s: f64, limit_rad_s: f64 },
    PlantEvaluate(keel_sim::PhysicsError),
    PlantStep(keel_sim::PhysicsError),
    RejectedAt(&'static str),
}

/// Host-only stimulus and actuator conditions shared by both boards in a pair.
#[derive(Clone, Copy, Debug)]
struct Conditions {
    speed_m_s: f64,
    limit_a: f64,
    jitter: bool,
    lean_deg: f64,
    bump: bool,
    reversal: bool,
    contact_model: ContactModel,
    limit_fixture: support::LimitFixture,
}

impl Default for Conditions {
    fn default() -> Self {
        Self {
            speed_m_s: CRUISE,
            limit_a: LIMIT,
            jitter: false,
            lean_deg: 3.,
            bump: false,
            reversal: false,
            contact_model: ContactModel::Legacy,
            limit_fixture: support::LimitFixture::Original,
        }
    }
}

#[derive(Default)]
struct Experiment<const N: usize, const R: usize> {
    conditions: Conditions,
    trail: trail_feel::TrailFeel,
    last_speed: Option<f64>,
    imu: Sensor<(f64, f64, f64), N>,
    encoder: Sensor<(f64, f64), 2>,
    imu_at_encoder_delay: Sensor<(f64, f64, f64), 2>,
    encoder_at_imu_delay: Sensor<(f64, f64), N>,
    delivered_mean: f64,
    prediction: predictive::Predictive,
    ride: keel_core::ride::Ride,
    acceleration: f64,
    body: Sensor<(f64, f64), R>,
    motor: Drive<3>,
    reference: Refloat,
    bench: momentum::Bench<N>,
    filter: impedance::Filter,
    support: support::Filter,
    rolling_oracle: Option<rolling::Oracle>,
    contact: Option<ContactState>,
    invalid_detail: Option<InvalidDetail>,
}

impl<const N: usize, const R: usize> Experiment<N, R> {
    fn apply(&mut self, request: f64) -> Option<Delivered> {
        let req = FiniteCurrent::try_new(Current::from_amps(request)).ok()?;
        let delivered = self.motor.advance(
            req,
            CurrentAuthority::symmetric(Current::from_amps(self.conditions.limit_a))
                .expect("valid limit"),
            TimeStep::try_new(Seconds::from_seconds(DT)).expect("valid dt"),
            MotorLag::try_new(Seconds::from_seconds(0.002)).expect("valid lag"),
        );
        self.delivered_mean = delivered.mean().as_amps();
        Some(delivered)
    }

    fn sample_body(&mut self, tick: u32, state: PlantState) -> (f64, f64) {
        self.body
            .sample(
                tick,
                Some((
                    state.rider().as_radians(),
                    state.rider_rate().as_radians_per_second(),
                )),
            )
            .map_or_else(Default::default, |s| s.value)
    }

    fn sample_inputs(
        &mut self,
        tick: u32,
        inertial: Option<(f64, f64, f64)>,
        motor: Option<(f64, f64)>,
        mode: Mode<'_>,
    ) -> SensorPair {
        if let Mode::Ride
        | Mode::RideTransient
        | Mode::Support(_)
        | Mode::Trail
        | Mode::RefloatRolling(_) = mode
        {
            if N < 2 {
                (
                    self.imu_at_encoder_delay.sample(tick, inertial),
                    self.encoder.sample(tick, motor),
                )
            } else {
                (
                    self.imu.sample(tick, inertial),
                    self.encoder_at_imu_delay.sample(tick, motor),
                )
            }
        } else {
            (
                self.imu.sample(tick, inertial),
                self.encoder.sample(tick, motor),
            )
        }
    }

    fn command(
        &mut self,
        tick: u32,
        state: PlantState,
        plant: Plant,
        mode: Mode<'_>,
    ) -> Option<f64> {
        let deck = state.deck().as_radians();
        let deck_rate = state.deck_rate().as_radians_per_second();
        let wheel_speed = self
            .contact
            .map_or(state.speed(), ContactState::wheel_speed);
        let rotor =
            (wheel_speed / plant.board().radius() - state.deck_rate()).as_radians_per_second();
        if let Mode::Study(policy, stress) = mode {
            return Some(
                self.bench
                    .command(tick, policy, stress, deck, deck_rate, rotor),
            );
        }
        // A missed capture holds the last synchronized measurements at delivery.
        // The plant, rider and motor still advance on the normal 2 ms clock.
        let capture = !self.conditions.jitter || tick % 17 != 16;
        let inertial = capture.then_some((deck, deck_rate, self.acceleration));
        let motor = capture.then_some((rotor, self.delivered_mean));
        // Ride needs one capture tick for attitude, rotor and interval current.
        // Buffer the faster stream until its counterpart arrives. Refloat
        // consumes each channel as soon as it arrives.
        let (imu, motor) = self.sample_inputs(tick, inertial, motor, mode);
        let (Some(angle), Some(speed)) = (imu, motor) else {
            return Some(0.0);
        };
        let (pitch, rate, vertical) = angle.value;
        let (rotor, iq) = speed.value;
        Some(match mode {
            Mode::Trail => {
                assert_eq!(angle.tick, speed.tick);
                let speed = (rotor + rate) * f64::from(keel_core::ride::RADIUS);
                let accel = self
                    .last_speed
                    .replace(speed)
                    .map_or(0., |last| (speed - last) / DT);
                self.trail.step(
                    trail_feel::StepInput::try_new(pitch, rate, speed, iq, accel)
                        .expect("finite Trail measurements"),
                )
            }
            Mode::Ride | Mode::RideTransient | Mode::Support(_) => {
                assert_eq!(angle.tick, speed.tick);
                let ride_limit = self.conditions.limit_fixture.ride_limit(rotor, iq);
                let amps = match ride_command(
                    &mut self.ride,
                    pitch,
                    rate,
                    rotor,
                    iq,
                    vertical,
                    ride_limit,
                ) {
                    Ok(amps) => amps,
                    Err(detail) => {
                        self.invalid_detail = Some(detail);
                        return None;
                    }
                };
                if let Mode::Support(variant) = mode {
                    self.support.command(variant, amps, pitch, rate)
                } else {
                    amps
                }
            }
            Mode::Refloat => {
                let erpm = rotor * 15.0 * 60.0 / core::f64::consts::TAU;
                self.reference.step(
                    refloat::StepInput::try_new(pitch, rate, erpm, DT)
                        .expect("finite simulation input"),
                )
            }
            Mode::RefloatRolling(_) => {
                let oracle = self
                    .rolling_oracle
                    .as_mut()
                    .expect("--support requires the pinned Refloat binary");
                let (duty, volts) = rolling::electrical_telemetry(rotor, iq, 0.04);
                oracle.current_values(pitch, rate, rotor, iq, duty, volts)[0]
            }
            Mode::Predictive | Mode::Coupled => {
                self.prediction.coupled = mode.is_coupled();
                assert_eq!(
                    angle.tick, speed.tick,
                    "predictive fixture requires aligned sensors"
                );
                self.prediction.command(pitch, rate, rotor, iq)
            }
            Mode::Keel => keel(pitch, rate),
            Mode::Impedance(law) => {
                (self.filter.torque(law, pitch, rate) / KT).clamp(-LIMIT, LIMIT)
            }
            Mode::Study(..) => unreachable!(),
        })
    }
}

fn output_supports_probe(output: Output) -> bool {
    match output {
        Output::Riders | Output::Momentum => true,
        Output::Pairs | Output::Runs | Output::RunsDiagnostics | Output::Trace | Output::Loads => {
            false
        }
    }
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "Replay sensor readings at firmware precision"
)]
fn ride_command(
    ride: &mut keel_core::ride::Ride,
    pitch: f64,
    rate: f64,
    rotor: f64,
    iq: f64,
    vertical: f64,
    limit_a: f64,
) -> Result<f64, InvalidDetail> {
    use keel_core::balance::{Bounds, Observation};
    let sample = Observation {
        pitch: vesc_units::Angle::from_radians(pitch as f32),
        rate: vesc_units::AngularVelocity::from_radians_per_second(rate as f32),
        speed: vesc_units::Speed::from_meters_per_second(
            (rotor + rate) as f32 * keel_core::ride::RADIUS,
        ),
        iq: vesc_units::Current::from_amps(iq as f32),
        dt: vesc_units::VescSeconds::from_seconds(DT as f32),
    };
    Ok(f64::from(
        ride.update(
            sample,
            vesc_units::Acceleration::from_meters_per_second_squared(vertical as f32),
            Bounds::try_symmetric(limit_a as f32).unwrap(),
        )
        .ok_or_else(|| {
            let limit = keel_core::ride::Ride::MAX_RATE_RAD_S;
            if sample.rate.as_radians_per_second().abs() > limit {
                InvalidDetail::RideRateOutOfRange {
                    rate_rad_s: rate,
                    limit_rad_s: f64::from(limit),
                }
            } else {
                InvalidDetail::RejectedAt("ride_observation")
            }
        })?
        .as_amps(),
    ))
}

fn run<const N: usize, const R: usize>(
    case: Case,
    mode: Mode<'_>,
    record: impl FnMut(Row),
) -> Score {
    trial::<N, R>(case, mode, riders::Profile::Original, record)
}

fn trial<const N: usize, const R: usize>(
    case: Case,
    mode: Mode<'_>,
    profile: riders::Profile,
    record: impl FnMut(Row),
) -> Score {
    let mut plant = case.plant();
    if let Mode::Study(_, stress) = mode {
        let board = plant
            .board()
            .try_with_radius(plant.board().radius() * stress.radius_scale())
            .expect("valid scaled radius");
        plant = plant.with_board(board);
    }
    trial_on::<N, R>(case, mode, profile, plant, mode.end(case), record)
}

impl Score {
    fn is_completed(&self) -> bool {
        self.exit().is_none()
    }

    fn exit(&self) -> Option<(u32, Exit)> {
        match self.outcome {
            RunOutcome::Completed(_) => None,
            RunOutcome::Exited { tick, reason } => Some((tick, reason)),
        }
    }

    #[cfg(test)]
    fn settle_ms(&self) -> Option<u32> {
        match self.outcome {
            RunOutcome::Completed(Settlement::Settled { ms }) => Some(ms),
            RunOutcome::Completed(Settlement::Unsettled) | RunOutcome::Exited { .. } => None,
        }
    }

    fn record_sample(
        &mut self,
        state: PlantState,
        response: keel_sim::Response,
        plant: Plant,
    ) -> f64 {
        let total_mass = plant.total_mass().as_kilograms();
        let normal =
            response.normal().as_newtons() / (total_mass * GRAVITY.as_meters_per_second_squared());
        let (low, high) = self.normal_range.get_or_insert((normal, normal));
        *low = low.min(normal);
        *high = high.max(normal);
        let pitch = state.deck().as_degrees().abs();
        self.peak_deg = self.peak_deg.max(pitch);
        self.peak_shift = self
            .peak_shift
            .max((plant.rider().height().as_meters() * state.rider().sin()).abs());
        pitch
    }

    fn record_release_metrics(
        &mut self,
        tick: u32,
        case: Case,
        state: PlantState,
        response: keel_sim::Response,
        plant: Plant,
        in_band: &mut u32,
    ) {
        let release = case.release();
        if tick < release {
            return;
        }
        if state.deck().as_degrees().abs() > 1.0
            || state.deck_rate().as_degrees_per_second().abs() > 5.0
        {
            *in_band = tick + 1;
        }
        // Undisturbed level coasting is the exact zero-acceleration solution.
        if tick < release + 500 {
            self.impulse += plant.total_mass().as_kilograms()
                * response.axle().abs().as_meters_per_second_squared()
                * DT;
        }
    }
}

fn prepare_tick_loads<const N: usize, const R: usize>(
    rig: &mut Experiment<N, R>,
    case: Case,
    mode: Mode<'_>,
    tick: u32,
    state: PlantState,
    plant: Plant,
    mut loads: AppliedLoads,
) -> Option<AppliedLoads> {
    if let Mode::Study(_, momentum::Stress::Drag) = mode
        && tick >= START
    {
        let drag = Force::from_newtons(-case.direction * plant.total_mass().as_kilograms() * 0.20);
        loads = loads.try_with_force(drag).ok()?;
    }
    let needs_observation = match mode {
        Mode::Ride | Mode::RideTransient | Mode::Support(_) => true,
        Mode::Refloat
        | Mode::RefloatRolling(_)
        | Mode::Trail
        | Mode::Keel
        | Mode::Predictive
        | Mode::Coupled
        | Mode::Impedance(_)
        | Mode::Study(..) => rig.conditions.contact_model == ContactModel::Tire,
    };
    if needs_observation {
        // Sample before computing the command, with the previous interval's torque.
        loads = loads
            .try_with_motor(Torque::from_newton_meters(KT * rig.delivered_mean))
            .ok()?;
        let imu = rig
            .contact
            .map_or_else(
                || plant.observe(state, loads),
                |contact| contact.observe(loads),
            )
            .ok()?;
        rig.acceleration = imu.up().as_meters_per_second_squared() * state.deck().cos()
            - imu.forward().as_meters_per_second_squared() * state.deck().sin()
            - GRAVITY.as_meters_per_second_squared();
    }
    Some(loads)
}

impl Score {
    fn reject(&mut self, tick: u32, detail: InvalidDetail) {
        self.mark_exit(tick, Exit::Invalid);
        self.invalid_detail = Some(detail);
    }

    fn mark_exit(&mut self, tick: u32, reason: Exit) {
        self.outcome = RunOutcome::Exited { tick, reason };
    }

    fn finalize(
        mut self,
        delta_speed: f64,
        squares: f64,
        count: u32,
        end: u32,
        in_band: u32,
        release: u32,
    ) -> Self {
        self.delta_speed = delta_speed;
        if count > 0 {
            self.rms_a = (squares / f64::from(count)).sqrt();
        }
        if let RunOutcome::Completed(settlement) = &mut self.outcome
            && end.saturating_sub(in_band) >= 125
        {
            *settlement = Settlement::Settled {
                ms: 2 * (in_band - release),
            };
        }
        self
    }
}

fn trial_on<const N: usize, const R: usize>(
    case: Case,
    mode: Mode<'_>,
    profile: riders::Profile,
    plant: Plant,
    end: u32,
    record: impl FnMut(Row),
) -> Score {
    trial_with::<N, R>(
        case,
        mode,
        profile,
        plant,
        end,
        Conditions::default(),
        record,
    )
}

fn trial_with<const N: usize, const R: usize>(
    case: Case,
    mode: Mode<'_>,
    profile: riders::Profile,
    plant: Plant,
    end: u32,
    conditions: Conditions,
    record: impl FnMut(Row),
) -> Score {
    trial_with_oracle::<N, R>(case, profile, plant, end, conditions, mode, record)
}

pub(crate) fn trial_with_oracle<const N: usize, const R: usize>(
    case: Case,
    profile: riders::Profile,
    plant: Plant,
    end: u32,
    conditions: Conditions,
    mode: Mode<'_>,
    mut record: impl FnMut(Row),
) -> Score {
    let dt = TimeStep::try_new(Seconds::from_seconds(DT)).expect("valid dt");
    let friction_limit = FrictionLimit::try_new(0.8).expect("valid friction");
    let Some((state, initial_speed)) = initial_state(case, conditions) else {
        let mut score = Score::default();
        score.reject(0, InvalidDetail::RejectedAt("initial_state"));
        return score;
    };
    let context = TrialContext {
        case,
        mode,
        plant,
        end,
        conditions,
        dt,
        friction_limit,
    };
    let mut progress = TrialProgress {
        state,
        in_band: case.release(),
        squares: 0.0,
        count: 0,
    };
    let mut rider = riders::Rider::new(profile);
    let contact = if conditions.contact_model == ContactModel::Tire {
        match ContactState::try_new(plant, state, friction_limit) {
            Ok(contact) => Some(contact),
            Err(error) => {
                let mut score = Score::default();
                score.reject(0, InvalidDetail::PlantEvaluate(error));
                return score;
            }
        }
    } else {
        None
    };
    let mut rig = Experiment::<N, R> {
        conditions,
        ride: mode.ride(),
        rolling_oracle: mode
            .rolling_binary()
            .map(|binary| rolling::Oracle::new(binary, conditions.limit_fixture.is_symmetric_35())),
        contact,
        ..Experiment::default()
    };
    let mut score = Score {
        final_contact: contact.map(|contact| (0, contact_sample(contact, state))),
        ..Score::default()
    };
    simulate_trials::<N, R>(
        &context,
        &mut progress,
        &mut rig,
        &mut rider,
        &mut score,
        &mut record,
    );
    if let Some(oracle) = rig.rolling_oracle.take() {
        oracle.finish();
    }
    score.finalize(
        progress.state.speed().as_meters_per_second() - initial_speed,
        progress.squares,
        progress.count,
        end,
        progress.in_band,
        case.release(),
    )
}

#[derive(Clone, Copy)]
struct TrialContext<'a> {
    case: Case,
    mode: Mode<'a>,
    plant: Plant,
    end: u32,
    conditions: Conditions,
    dt: TimeStep,
    friction_limit: FrictionLimit,
}

struct TrialProgress {
    state: PlantState,
    in_band: u32,
    squares: f64,
    count: u32,
}

fn simulate_trials<const N: usize, const R: usize>(
    context: &TrialContext<'_>,
    progress: &mut TrialProgress,
    rig: &mut Experiment<N, R>,
    rider: &mut riders::Rider,
    score: &mut Score,
    record: &mut impl FnMut(Row),
) {
    let TrialContext {
        case,
        mode,
        plant,
        end,
        conditions,
        dt,
        friction_limit,
        ..
    } = *context;
    let TrialProgress {
        state,
        in_band,
        squares,
        count,
    } = progress;
    let radius = plant.board().radius().as_meters();
    for tick in 0..end {
        let body = rig.sample_body(tick, *state);
        let base_loads = rider.loads_with(case, tick, body, plant, conditions);
        let Some(loads) =
            prepare_tick_loads(&mut *rig, case, mode, tick, *state, plant, base_loads)
        else {
            score.reject(tick, InvalidDetail::RejectedAt("tick_loads"));
            break;
        };
        let Some(request) = rig.command(tick, *state, plant, mode) else {
            score.reject(
                tick,
                rig.invalid_detail
                    .unwrap_or(InvalidDetail::RejectedAt("command")),
            );
            break;
        };
        let Some(delivered) = rig.apply(request) else {
            score.reject(tick, InvalidDetail::RejectedAt("finite_current"));
            break;
        };
        let delivered_mean = delivered.mean().as_amps();
        let Ok(loads) = loads.try_with_motor(Torque::from_newton_meters(KT * delivered_mean))
        else {
            score.reject(tick, InvalidDetail::RejectedAt("motor_torque"));
            break;
        };
        rig.bench.mean_iq = bench_current(mode, delivered_mean, loads, radius);
        let response = match rig.contact.map_or_else(
            || plant.evaluate(*state, loads),
            |contact| contact.evaluate(loads),
        ) {
            Ok(response) => response,
            Err(error) => {
                score.reject(tick, InvalidDetail::PlantEvaluate(error));
                break;
            }
        };
        let contact = rig.contact.map(|contact| contact_sample(contact, *state));
        score.final_contact = contact.map(|sample| (tick, sample));
        let _ = score.record_sample(*state, response, plant);
        record(Row {
            tick,
            state: *state,
            request,
            current: delivered_mean,
            ankle: loads.ankle().as_newton_meters(),
            force: loads.force().as_newtons(),
            accel: response.axle().as_meters_per_second_squared(),
            contact,
        });
        let exit = trial_exit(*state, response, conditions, friction_limit);
        if let Some(exit) = exit {
            score.mark_exit(tick, Exit::from(exit));
            break;
        }
        score.record_release_metrics(tick, case, *state, response, plant, in_band);
        if delivered.is_limited() || rig.reference.limited() || request.abs() >= conditions.limit_a
        {
            score.constrained_ms += 2;
        }
        *squares += delivered_mean.powi(2);
        *count += 1;
        match advance_state(rig, plant, *state, loads, dt) {
            Ok(next) => {
                *state = next;
                if let Some(contact) = rig.contact {
                    score.final_contact = Some((tick + 1, contact_sample(contact, next)));
                }
            }
            Err(error) => {
                score.reject(tick, InvalidDetail::PlantStep(error));
                break;
            }
        }
    }
}

fn bench_current(mode: Mode<'_>, delivered_mean: f64, loads: AppliedLoads, radius: f64) -> f64 {
    if let Mode::Study(momentum::Policy::KnownForce, _) = mode {
        delivered_mean + loads.force().as_newtons() * radius / KT
    } else {
        delivered_mean
    }
}

fn trial_exit(
    state: PlantState,
    response: keel_sim::Response,
    conditions: Conditions,
    friction_limit: FrictionLimit,
) -> Option<EnvelopeExit> {
    if conditions.contact_model == ContactModel::Tire {
        (state.rider().abs().max(state.deck().abs()) > keel_sim::ENVELOPE_ANGLE_LIMIT)
            .then_some(EnvelopeExit::Angle)
    } else {
        response.check_envelope(state, friction_limit).err()
    }
}

fn advance_state<const N: usize, const R: usize>(
    rig: &mut Experiment<N, R>,
    plant: Plant,
    state: PlantState,
    loads: AppliedLoads,
    dt: TimeStep,
) -> Result<PlantState, keel_sim::PhysicsError> {
    if let Some(contact) = rig.contact {
        let next = contact.step(loads, dt)?;
        rig.contact = Some(next);
        Ok(next.state())
    } else {
        plant.step(state, loads, dt)
    }
}

fn initial_state(case: Case, conditions: Conditions) -> Option<(PlantState, f64)> {
    let initial_speed = conditions.speed_m_s * case.direction;
    let state = PlantState::at_rest()
        .try_with_speed(Speed::from_meters_per_second(initial_speed))
        .and_then(|s| s.try_with_deck(Angle::from_radians(case.initial_pitch)));
    state.ok().map(|state| (state, initial_speed))
}

struct Delta {
    peak: f64,
    current: f64,
    impulse: f64,
    settle: Option<i64>,
}

fn differences(reference: &Score, candidate: &Score) -> Option<Delta> {
    let settle = match (reference.outcome, candidate.outcome) {
        (RunOutcome::Exited { .. }, _) | (_, RunOutcome::Exited { .. }) => return None,
        (
            RunOutcome::Completed(Settlement::Settled { ms: r }),
            RunOutcome::Completed(Settlement::Settled { ms: c }),
        ) => Some(i64::from(c) - i64::from(r)),
        (RunOutcome::Completed(_), RunOutcome::Completed(_)) => None,
    };
    Some(Delta {
        peak: candidate.peak_deg - reference.peak_deg,
        current: candidate.rms_a - reference.rms_a,
        impulse: candidate.impulse - reference.impulse,
        settle,
    })
}

fn flags(reference: &Score, candidate: &Score) -> String {
    let (ref_settle, cand_settle) = match (reference.outcome, candidate.outcome) {
        (RunOutcome::Completed(_), RunOutcome::Exited { .. }) => return "new_exit".into(),
        (RunOutcome::Exited { tick: r, .. }, RunOutcome::Exited { tick: c, .. }) if c < r => {
            return "earlier_exit".into();
        }
        (RunOutcome::Exited { .. }, RunOutcome::Exited { .. }) => return "both_exited".into(),
        (RunOutcome::Exited { .. }, RunOutcome::Completed(_)) => return "reference_exited".into(),
        (RunOutcome::Completed(r), RunOutcome::Completed(c)) => (r, c),
    };
    let mut reasons = Vec::new();
    if candidate.peak_deg > reference.peak_deg + 0.25 {
        reasons.push("pitch");
    }
    if candidate.impulse > reference.impulse * 1.05 {
        reasons.push("impulse");
    }
    if candidate.rms_a > reference.rms_a * 1.05 {
        reasons.push("current");
    }
    match (ref_settle, cand_settle) {
        (Settlement::Settled { ms: r }, Settlement::Settled { ms: c }) if c > r + 50 => {
            reasons.push("settling");
        }
        (Settlement::Settled { .. }, Settlement::Unsettled) => reasons.push("unsettled"),
        (Settlement::Unsettled, Settlement::Unsettled) => reasons.push("both_unsettled"),
        (Settlement::Settled { .. } | Settlement::Unsettled, Settlement::Settled { .. }) => {}
    }
    reasons.join("|")
}

fn status(score: &Score) -> String {
    match score.outcome {
        RunOutcome::Completed(_) => "complete".to_owned(),
        RunOutcome::Exited { tick, reason } => format!("{reason:?}@{}ms", 2 * tick),
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Output {
    Pairs,
    Runs,
    RunsDiagnostics,
    Trace,
    Loads,
    Riders,
    Momentum,
}

fn compare<const N: usize, const R: usize>(case: Case, output: Output) {
    let key = format!(
        "{:?},{},{},{},{},{}",
        case.maneuver,
        case.mass,
        case.direction,
        N * 2,
        R * 2,
        case.rider_rate_gain
    );
    if output == Output::Momentum {
        momentum::report::<N, R>(&key, case);
        return;
    }
    if output == Output::Riders {
        riders::report::<N, R>(&key, case);
        return;
    }
    let [reference, candidate] = [Mode::Refloat, Mode::Ride].map(|mode| {
        let mut history = Vec::new();
        let result = run::<N, R>(case, mode, |row| {
            if output == Output::Loads {
                history.push(row);
            }
            if output == Output::Trace {
                let s = row.state;
                println!(
                    "{key},{mode:?},{},{},{},{},{},{},{},{},{},{},{}",
                    row.tick * 2,
                    s.deck().as_radians(),
                    s.deck_rate().as_radians_per_second(),
                    s.rider().as_radians(),
                    s.rider_rate().as_radians_per_second(),
                    s.speed().as_meters_per_second(),
                    row.ankle,
                    row.force,
                    row.request,
                    row.current,
                    row.accel
                );
            }
        });
        if output == Output::Loads {
            loads::report(&key, case, mode, &result, N, &history);
        }
        if output == Output::Runs || output == Output::RunsDiagnostics {
            let (impulse, settle) = match result.outcome {
                RunOutcome::Completed(settlement) => {
                    let settle = match settlement {
                        Settlement::Settled { ms } => ms.to_string(),
                        Settlement::Unsettled => String::new(),
                    };
                    (format!("{:.6}", result.impulse), settle)
                }
                RunOutcome::Exited { .. } => (String::new(), String::new()),
            };
            println!(
                "{key},{mode:?},{},{:.6},{:.6},{:.6},{:.6},{impulse},{settle},{}",
                status(&result),
                result.peak_deg,
                result.peak_shift,
                result.delta_speed,
                result.rms_a,
                result.constrained_ms
            );
            if output == Output::RunsDiagnostics
                && let (RunOutcome::Exited { tick, reason }, Some(detail)) =
                    (result.outcome, result.invalid_detail)
            {
                eprintln!("{key},{mode:?},{reason:?}@{}ms,{detail:?}", 2 * tick);
            }
        }
        result
    });
    if output == Output::Pairs {
        let values = differences(&reference, &candidate).map_or_else(
            || ",,,".to_owned(),
            |delta| {
                let ms = delta.settle.map_or_else(String::new, |v| v.to_string());
                format!(
                    "{:.6},{:.6},{:.6},{ms}",
                    delta.peak, delta.current, delta.impulse
                )
            },
        );
        println!(
            "{key},{},{},{values},{}",
            status(&reference),
            status(&candidate),
            flags(&reference, &candidate)
        );
    }
}

fn suite<const R: usize>(case: Case, output: Output) {
    compare::<1, R>(case, output);
    compare::<2, R>(case, output);
    compare::<4, R>(case, output);
}

fn print_header(output: Output) {
    let keys = "maneuver,mass_kg,direction,imu_ms,rider_ms,rider_rate_gain_s";
    match output {
        Output::Riders | Output::Momentum => {
            let category = if output == Output::Riders {
                "profile"
            } else {
                "stress"
            };
            println!(
                "{keys},{category},controller,status,peak_deck_deg,peak_rider_deg,peak_ankle_nm,limit_ms,release_dv_mps,final_dv_mps,release_impulse_ns,early_deg,late_deg,settle_ms,angle_trend,release_com_dv_mps,release_com_impulse_ns,transition_com_impulse_ns,full_com_impulse_ns"
            );
        }
        Output::Loads => println!(
            "{keys},controller,status,assumed_mass_kg,input,tau_ms,phase,samples,expected_samples,rigid_rmse_n,coupled_rmse_n,ankle_work_j,motor_deck_work_j"
        ),
        Output::Trace => println!(
            "{keys},controller,time_ms,deck_rad,deck_rad_s,rider_rad,rider_rad_s,speed_mps,ankle_nm,force_n,requested_a,mean_iq_a,accel_mps2"
        ),
        Output::Runs | Output::RunsDiagnostics => println!(
            "{keys},controller,status,peak_deg,peak_shift_m,delta_speed_mps,rms_a,release_impulse_ns,settle_ms,limit_ms"
        ),
        Output::Pairs => println!(
            "{keys},refloat,ride,delta_peak_deg,delta_rms_a,delta_impulse_ns,delta_settle_ms,flags"
        ),
    }
}

fn main() {
    let args = std::env::args().skip(1).collect::<Vec<_>>();
    let output = match args.as_slice() {
        [] => Output::Pairs,
        [arg] if arg == "--runs" => Output::Runs,
        [arg, detail] if arg == "--runs" && detail == "--diagnostics" => Output::RunsDiagnostics,
        [arg] if arg == "--trace" => Output::Trace,
        [arg] if arg == "--riders" => Output::Riders,
        [arg] if arg == "--climbs" => return climbs::report(false),
        [arg, mode] if arg == "--climbs" && mode == "compare" => {
            return climbs::report(true);
        }
        [arg] if arg == "--effort" => return rolling::effort_report(None),
        [arg, binary] if arg == "--effort" => return rolling::effort_report(Some(binary)),
        [arg] if arg == "--response" => return response::report(),
        [arg] if arg == "--support" => return support::report(None),
        [arg, binary] if arg == "--support" => return support::report(Some(binary)),
        [arg, binary] if arg == "--support-contact" => {
            return support::report_contact(binary, support::LimitFixture::Original);
        }
        [arg, flag, fixture, binary] if arg == "--support-contact" && flag == "--limit-fixture" => {
            let Some(fixture) = support::LimitFixture::parse(fixture) else {
                eprintln!("--limit-fixture must be 55-35 or 35");
                std::process::exit(2);
            };
            return support::report_contact(binary, fixture);
        }
        [arg, binary] if arg == "--support-loads" => {
            return support::report_loads(binary, support::LimitFixture::Original);
        }
        [arg, flag, fixture, binary] if arg == "--support-loads" && flag == "--limit-fixture" => {
            let Some(fixture) = support::LimitFixture::parse(fixture) else {
                eprintln!("--limit-fixture must be 55-35 or 35");
                std::process::exit(2);
            };
            return support::report_loads(binary, fixture);
        }
        [arg] if arg == "--impedance" => return impedance::report(),
        [arg, rider, board, height, radius] if arg == "--forward" => {
            let setup = match impedance::ForwardSetup::parse([rider, board, height, radius]) {
                Ok(setup) => setup,
                Err(error) => {
                    eprintln!("{error}");
                    std::process::exit(2)
                }
            };
            return setup.report();
        }
        [arg, rider, road, rest @ ..] if arg == "--rolling" && rest.len() <= 1 => {
            return rolling::report(rider, road, rest.first().map(String::as_str));
        }
        [arg] if arg == "--terrain" => return terrain::report(),
        [arg] if arg == "--momentum" => Output::Momentum,
        [arg] if arg == "--loads" => Output::Loads,
        _ => {
            eprintln!(
                "usage: compare [--rolling body|axle flat|rise|dip|climb|crest [--no-vertical|--integral|--trail-feel|--trail-feel-default|REFLOAT_BINARY] | --runs [--diagnostics] | --trace | --loads | --riders | --momentum | --terrain | --effort [REFLOAT_BINARY] | --response | --support [REFLOAT_BINARY] | --support-contact REFLOAT_BINARY | --support-contact --limit-fixture 55-35|35 REFLOAT_BINARY | --support-loads REFLOAT_BINARY | --support-loads --limit-fixture 55-35|35 REFLOAT_BINARY | --impedance | --forward RIDER_KG BOARD_KG COM_HEIGHT_M RADIUS_M | --climbs [compare]]"
            );
            std::process::exit(2)
        }
    };
    print_header(output);

    for maneuver in [
        Maneuver::Coast,
        Maneuver::Bump,
        Maneuver::Accelerate,
        Maneuver::Brake,
        Maneuver::Probe,
    ] {
        if maneuver == Maneuver::Probe && !output_supports_probe(output) {
            continue;
        }
        for mass in [55.0, 85.0, 115.0] {
            for direction in [1.0, -1.0] {
                for rider_rate_gain in [0.05, 0.10, 0.20, 0.40] {
                    let case = Case {
                        maneuver,
                        mass,
                        direction,
                        rider_rate_gain,
                        initial_pitch: 0.0,
                    };
                    suite::<0>(case, output);
                    suite::<10>(case, output);
                    suite::<20>(case, output);
                    suite::<40>(case, output);
                }
            }
        }
    }
}
