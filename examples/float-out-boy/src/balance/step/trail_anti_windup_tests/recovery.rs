use super::*;
use crate::trail::{
    DirectionalMotorCurrent, GainScheduleInput, LongitudinalLoadObserver, ObserverInput,
    ObserverOutput, ObserverPrimeState, SetpointInput, Speed, TorqueConstant, TrailGainScheduler,
    TrailLoadSetpointState, VehicleSpeed, WheelRadius,
};
use float_out_boy_protocol::trail_presets::TrailRidePreset;
use vescpkg_rs::{ElectricalSpeed, FluxLinkage, InputCurrent, InputVoltage, Ratio, Resistance};

#[derive(Debug, Default)]
struct Response {
    peak: f32,
    outside_ticks: u16,
    last_unsettled: u16,
    pitch: f32,
    rate: f32,
    saturated: bool,
    assisted: bool,
    left_model: Option<u16>,
    exit_torque_nm: Option<f32>,
    limited_ticks: u16,
    min_drive: f32,
    max_drive: f32,
    min_brake: f32,
    max_brake: f32,
    min_duty_margin: f32,
    max_duty_margin: f32,
}

#[derive(Debug, Clone, Copy)]
struct Drive {
    limit: f32,
    lagged: bool,
    supply: Supply,
    errors: Option<SensorErrors>,
}

const NOMINAL: Drive = Drive {
    limit: 40.0,
    lagged: false,
    supply: Supply::Fixed,
    errors: None,
};

impl Drive {
    fn apply(self, current: f32, target: f32, dt: VescSeconds) -> f32 {
        if self.lagged {
            // Add a 2 ms first-order motor response after the existing delay.
            current + (1.0 - (-dt.as_seconds() / 0.002).exp()) * (target - current)
        } else {
            target
        }
    }

    fn dt(self, k: u16) -> VescSeconds {
        let jitter = if k.is_multiple_of(2) { 0.0002 } else { -0.0002 };
        VescSeconds::from_seconds(if self.lagged { 0.002 + jitter } else { 0.002 })
    }
}

#[derive(Clone, Copy)]
enum Control {
    Fixed,
    Gyro,
    Ideal(TrailRidePreset),
    Measured(TrailRidePreset, f32),
}

#[derive(Clone, Copy)]
struct Measurement {
    pitch: f32,
    rate: f32,
    wheel: f32,
    iq: f32,
}

// Synthetic 60 V pack and surface-PM motor. These tests exercise the
// production limits under changing inputs, not firmware modulation dynamics.
const RADIUS: f32 = 0.1325;
const OPEN_CIRCUIT_V: f32 = 60.0;
const PACK_OHMS: f32 = 0.1;
const DISCHARGE_A: f32 = 22.0;
const REGEN_A: f32 = 20.0;

#[derive(Clone, Copy, Debug)]
enum Supply {
    Fixed,
    Command,
    Actuator,
}

impl Drive {
    // Ideal inner current limit after delay and lag. Use instantaneous plant
    // speed and the pack power envelope, independent of the allocator and its
    // delayed measurements. This does not simulate VESC switching dynamics.
    fn limit_current(self, lagged: f32, wheel: f32) -> f32 {
        if !matches!(self.supply, Supply::Actuator) {
            return lagged;
        }
        let emf = wheel / RADIUS * 15.0 * 0.027 * lagged.signum();
        let power = |amps: f32| 1.5 * (emf + 0.04 * amps) * amps;
        let feasible = |amps: f32| {
            // The convex power curve can reach peak regeneration inside
            // the interval. Require every current from zero to be feasible.
            let minimum = (-emf / 0.08).clamp(0.0, amps);
            power(minimum) >= -REGEN_A * (OPEN_CIRCUIT_V + PACK_OHMS * REGEN_A)
                && power(amps) <= DISCHARGE_A * (OPEN_CIRCUIT_V - PACK_OHMS * DISCHARGE_A)
        };
        let mut hi = lagged.abs().min(self.limit);
        if feasible(hi) {
            return hi.copysign(lagged);
        }
        let mut lo = 0.0;
        for _ in 0..20 {
            let mid = 0.5 * (hi + lo);
            if feasible(mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo.copysign(lagged)
    }
}

fn pack_point(power: f32) -> Option<(f32, f32)> {
    // Low-current root of P = (Voc - R I) I, rationalized near zero.
    let discriminant = OPEN_CIRCUIT_V * OPEN_CIRCUIT_V - 4.0 * PACK_OHMS * power;
    if !discriminant.is_finite() || discriminant < 0.0 {
        return None;
    }
    let amps = 2.0 * power / (OPEN_CIRCUIT_V + discriminant.sqrt());
    Some((amps, OPEN_CIRCUIT_V - PACK_OHMS * amps))
}

const ELECTRICAL: Drive = Drive {
    supply: Supply::Command,
    errors: Some(SensorErrors::paired(0.0)),
    lagged: true,
    ..NOMINAL
};

impl Drive {
    fn bounds(self, cfg: &TrailConfigV1, sample: Measurement) -> PrecomputedMotorBounds {
        if matches!(self.supply, Supply::Fixed) {
            // Isolate mechanical recovery with a fixed symmetric phase limit.
            let limit = MotorCurrent::from_amps(self.limit);
            return PrecomputedMotorBounds {
                forward_electrical_polarity: sample.wheel >= 0.0,
                i_min_motor: MotorCurrent::from_amps(-self.limit),
                i_max_motor: limit,
                i_min_ff: MotorCurrent::from_amps(-self.limit),
                i_max_ff: limit,
                ..PrecomputedMotorBounds::default()
            };
        }
        let omega = 15.0 * sample.wheel / RADIUS;
        let emf = 0.027 * omega;
        let voltage = emf + 0.04 * sample.iq;
        let (pack_amps, bus) = pack_point(1.5 * voltage * sample.iq).expect("feasible pack power");
        let hw = HardwareHeadroomInput {
            electrical_speed: ElectricalSpeed::from_revolutions_per_minute(
                omega * 60.0 / core::f32::consts::TAU,
            ),
            foc_motor_r: Resistance::from_ohms(0.04),
            foc_flux_linkage: FluxLinkage::from_webers(0.027),
            battery_current_limits: DirectionalCurrentLimits::new(
                InputCurrent::from_amps(DISCHARGE_A),
                InputCurrent::from_amps(REGEN_A),
            ),
            i_batt_unfiltered: InputCurrent::from_amps(pack_amps),
            v_bus: InputVoltage::from_volts(bus),
            r_pack: Resistance::from_ohms(PACK_OHMS),
            motor_duty_abs: Ratio::from_ratio_const(
                (3.0_f32.sqrt() * voltage.abs() / bus).min(1.0),
            ),
            ..symmetric_motor_limits(self.limit)
        };
        let speed = sample.wheel - RADIUS * sample.rate.to_radians();
        precompute_motor_bounds(
            cfg,
            &hw,
            BoardSpeed::from_meters_per_second(speed),
            FloatOutBoyMode::Normal,
        )
    }
}

#[derive(Debug, Clone, Copy)]
struct SensorErrors {
    mass_fraction: f32,
    radius_fraction: f32,
    current_delay: usize,
}

impl SensorErrors {
    const fn paired(sign: f32) -> Self {
        Self {
            mass_fraction: sign * 0.10,
            radius_fraction: sign * 0.03,
            current_delay: 2,
        }
    }
}

struct Sensors {
    history: [Measurement; 4],
    previous_iq: f32,
    imu_delay: usize,
    travel: f32,
}

impl Sensors {
    fn new(pitch: f32, speed: f32, delay: usize, travel: f32) -> Self {
        Self {
            history: [Measurement {
                pitch,
                rate: 0.0,
                wheel: speed,
                iq: 0.0,
            }; 4],
            imu_delay: delay,
            travel,
            previous_iq: 0.0,
        }
    }

    fn read(
        &mut self,
        k: u16,
        plant: &Response,
        speed: f32,
        applied: f32,
        errors: Option<SensorErrors>,
    ) -> Measurement {
        // Use distinct periods for the noise sources. Delay actual encoder
        // rotation separately so gyro correction cannot cancel its error.
        let i = usize::from(k) % 4;
        let past = |ticks: usize| self.history[(i + 4 - ticks) % 4];
        let mut sample = past(self.imu_delay);
        if let Some(errors) = errors {
            sample.wheel = past(5 - self.imu_delay).wheel;
            sample.iq = past(errors.current_delay).iq;
        }
        let noise = |period: u16| {
            self.travel * (2.0 * f32::from((k * 3) % period) / f32::from(period - 1) - 1.0)
        };
        let iq = applied + 0.2 * noise(if errors.is_some() { 11 } else { 7 });
        self.history[i] = Measurement {
            pitch: plant.pitch,
            rate: plant.rate
                + if errors.is_some() {
                    0.08 * noise(13)
                } else {
                    0.0
                },
            wheel: speed + 0.005 * noise(7) + RADIUS * plant.rate.to_radians(),
            iq: 0.5 * (self.previous_iq + iq),
        };
        self.previous_iq = iq;
        sample
    }
}

impl Measurement {
    fn observer_input(
        self,
        dt: VescSeconds,
        scale: f32,
        radius: f32,
        eligible: bool,
    ) -> ObserverInput {
        let gyro_axle = AngularVelocity::from_degrees_per_second(self.rate);
        let kt = REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp();
        ObserverInput {
            dt,
            eligible,
            wheelslip: false,
            v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(self.wheel)),
            gyro_axle,
            i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(self.iq)),
            torque_constant: TorqueConstant::try_new(kt * scale).expect("model torque"),
            wheel_radius: WheelRadius::try_new(radius).expect("plant radius"),
        }
    }
}

impl Control {
    fn config(self, mass: f32) -> TrailConfigV1 {
        match self {
            Control::Fixed => TrailConfigV1 {
                gains_enable: false,
                ..TrailConfigV1::DEFAULT
            },
            Control::Gyro => TrailConfigV1::DEFAULT,
            Control::Ideal(preset) => preset.apply_to(TrailConfigV1::DEFAULT),
            Control::Measured(preset, _) => TrailConfigV1 {
                mass_kg: mass,
                rolling_resistance_accel_m_s2: 0.0,
                aero_drag_coeff_n_per_mps2: 0.0,
                ..preset.apply_to(TrailConfigV1::DEFAULT)
            },
        }
    }
}

// Separate plants, including their own PID, feedback EMA and delay lines.
// Linearized inverted pendulum at 1 m COM height. These are regression
// envelopes for this model, not physical limits for a rider.
fn response(
    control: Control,
    mass: f32,
    lean: f32,
    travel: f32,
    delay: usize,
    pulse_ticks: u16,
    motor: Drive,
) -> Response {
    let errors = motor.errors.unwrap_or(SensorErrors::paired(0.0));
    let cfg = control.config(mass * (1.0 + errors.mass_fraction));
    let radius = RADIUS * (1.0 + errors.radius_fraction);
    let mut observer = LongitudinalLoadObserver::default();
    let pid = LoopConfig {
        kp: AngleCurrentGain::new(20.0),
        kp2: RateCurrentGain::new(0.6),
        ..test_loop_config(0.005)
    };
    let mut controller = seeded_state(motor.limit, 0.0);
    let mut allocator = TrailCurrentAllocator::new();
    let mut scheduler = TrailGainScheduler::new();
    let mut load = TrailLoadSetpointState::new();
    let mut speed = 8.0 * travel;
    let mut applied = 0.0_f32;
    let mut out = AllocatorOutput::default();
    let mut r = Response {
        pitch: lean * 3.0,
        min_drive: motor.limit,
        min_brake: motor.limit,
        min_duty_margin: 1.0,
        ..Response::default()
    };
    let mut sensors = Sensors::new(r.pitch, speed, delay, travel);
    let mut currents = [0.0_f32; 3];
    let nm_per_amp = REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp();
    let drive = nm_per_amp / (mass * RADIUS);

    for k in 0_u16..13000 {
        let dt = motor.dt(k);
        let delayed = sensors.read(k, &r, speed, applied, motor.errors);
        let bounds = motor.bounds(&cfg, delayed);
        let mut step = authority_step(&bounds, &cfg);
        step.elapsed = dt;
        let mut input = test_loop_input(0.0, motor.limit);
        input.balance_pitch = Angle::from_degrees(delayed.pitch);
        input.pitch_rate = AngularVelocity::from_degrees_per_second(delayed.rate);
        let available = !(205..220).contains(&k);
        let resistance = if (125..125 + pulse_ticks).contains(&k) {
            travel * 1.5
        } else {
            0.0
        };
        let estimate = match control {
            Control::Fixed | Control::Gyro => ObserverOutput::default(),
            Control::Measured(_, scale) => {
                observer.step(&cfg, delayed.observer_input(dt, scale, radius, available))
            }
            Control::Ideal(_) => ObserverOutput {
                prime_state: ObserverPrimeState::Primed,
                v_board: BoardSpeed::from_meters_per_second(travel * 8.0),
                held_dir: travel,
                s_v: 1.0,
                confidence: 1.0,
                a_load: Acceleration::from_meters_per_second_squared(resistance),
                r_transient: Acceleration::from_meters_per_second_squared(resistance),
                propulsion_gain: PropulsionGain::try_new(drive),
                ..ObserverOutput::default()
            },
        };
        update_control(&mut step, &mut scheduler, &mut load, estimate, available);
        let (command, _) = controller.advance_balance_loop_in_place_with_trail(
            &pid,
            &input,
            &step,
            &mut allocator,
            &mut out,
        );
        assert!(command.as_amps().abs() <= motor.limit + 0.001);
        r.record_bounds(command, &bounds);
        r.saturated |= out.i_fb_clip_motor.as_amps().abs() > 0.1;
        r.assisted |= out.optional_granted.as_amps().abs() > 0.01;
        let slot = usize::from(k) % currents.len();
        let lagged = motor.apply(applied, currents[slot], dt);
        applied = motor.limit_current(lagged, speed + RADIUS * r.rate.to_radians());
        r.limited_ticks += u16::from((lagged - applied).abs() > 0.001);
        currents[slot] = command.as_amps();
        let acceleration = drive * applied - resistance;
        speed += acceleration * dt.as_seconds();
        let angular_accel = 9.81 * r.pitch + acceleration.to_degrees();
        r.observe(k, dt.as_seconds(), angular_accel);
        if r.left_model.is_some() {
            let recovery_limit = if r.pitch > 0.0 {
                bounds.i_min_motor
            } else {
                bounds.i_max_motor
            };
            let limit = motor.limit_current(
                recovery_limit.as_amps(),
                speed + RADIUS * r.rate.to_radians(),
            );
            r.exit_torque_nm = Some(nm_per_amp * limit);

            break;
        }
    }
    r
}

fn update_control(
    step: &mut TrailBalanceStepInput<'_>,
    scheduler: &mut TrailGainScheduler,
    load: &mut TrailLoadSetpointState,
    observer: ObserverOutput,
    available: bool,
) {
    let active = available && observer.is_primed();
    step.ff_permitted_gate = if active {
        FeedforwardPermission::Allowed
    } else {
        FeedforwardPermission::Suppressed
    };
    step.observer_valid = active;
    step.v_board = observer.v_board;
    step.s_v = observer.s_v;
    step.confidence = observer.confidence;
    step.r_slow = observer.r_slow;
    step.r_transient = observer.r_transient;
    step.propulsion_gain = observer.propulsion_gain;
    step.gains = scheduler.step(
        step.trail_config,
        GainScheduleInput {
            dt: step.elapsed,
            active,
            v_board: observer.v_board,
            held_dir: observer.held_dir,
            r_slow: observer.r_slow,
            confidence: observer.confidence,
        },
    );
    step.optional_angle = load
        .step(
            step.trail_config,
            SetpointInput {
                dt: step.elapsed,
                active_permitted: observer.is_primed(),
                protection_active: !active,
                observer,
            },
        )
        .theta_load;
}

impl Response {
    fn record_bounds(&mut self, command: MotorCurrent, bounds: &PrecomputedMotorBounds) {
        assert!((bounds.i_min_motor..=bounds.i_max_motor).contains(&command));
        let pos = bounds.i_max_motor.as_amps();
        let neg = -bounds.i_min_motor.as_amps();
        let (drive, brake) = if bounds.forward_electrical_polarity {
            (pos, neg)
        } else {
            (neg, pos)
        };
        self.min_drive = self.min_drive.min(drive);
        self.max_drive = self.max_drive.max(drive);
        self.min_brake = self.min_brake.min(brake);
        self.max_brake = self.max_brake.max(brake);
        self.min_duty_margin = self.min_duty_margin.min(bounds.h_duty);
        self.max_duty_margin = self.max_duty_margin.max(bounds.h_duty);
    }
    fn observe(&mut self, k: u16, dt_s: f32, angular_accel: f32) {
        self.rate += dt_s * angular_accel;
        self.pitch += dt_s * self.rate;
        assert!(self.pitch.is_finite() && self.rate.is_finite());
        self.peak = self.peak.max(self.pitch.abs());
        if self.pitch.abs() > 15.0 {
            self.left_model = Some(k);
            return;
        }
        self.outside_ticks += u16::from(self.pitch.abs() > 2.0);
        if self.pitch.abs() > 0.25 || self.rate.abs() > 1.0 {
            self.last_unsettled = k;
        }
    }

    fn recovered(&self) -> bool {
        self.left_model.is_none() && self.pitch.abs() <= 0.25 && self.rate.abs() <= 1.0
    }
}

// A 50 ms disturbance with 2 or 8 ms sensor lag, 6 ms actuator lag and
// 30 ms observer dropout. Require all presets to settle within 20 s.
#[test]
fn independent_delayed_plants_recover_across_ride_presets() {
    for mass in [55.0, 115.0] {
        for delay in [1, 4] {
            for lean in [-1.0, 1.0] {
                for travel in [1.0, -1.0] {
                    let base = response(Control::Gyro, mass, lean, travel, delay, 25, NOMINAL);
                    assert!(
                        base.saturated
                            && base.recovered()
                            && base.last_unsettled < 12000
                            && base.peak < 4.0,
                        "{base:?}"
                    );
                    for preset in TrailRidePreset::ALL {
                        let r = response(
                            Control::Ideal(preset),
                            mass,
                            lean,
                            travel,
                            delay,
                            25,
                            NOMINAL,
                        );
                        assert!(
                            r.saturated
                                && r.recovered()
                                && r.peak < 4.0
                                && r.peak <= base.peak + 0.1,
                            "{preset:?} {mass} {delay} {lean} {travel} {r:?} {base:?}"
                        );
                        assert!(
                            r.outside_ticks < 1000
                                && r.outside_ticks <= base.outside_ticks + 50
                                && r.last_unsettled < 10000
                                && r.last_unsettled <= base.last_unsettled + 250,
                            "{preset:?} {mass} {delay} {lean} {travel} {r:?} {base:?}"
                        );
                        if lean * travel > 0.0 {
                            assert!(r.assisted, "{preset:?} {r:?}");
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn sustained_overload_recovers_with_and_without_trail() {
    for delay in [4, 1] {
        for sign in [1.0, -1.0] {
            let base = response(Control::Gyro, 115.0, sign, sign, delay, 75, NOMINAL);
            assert!(
                base.saturated
                    && base.recovered()
                    && base.peak < 8.0
                    && base.last_unsettled < 10000,
                "{base:?}"
            );
            for preset in TrailRidePreset::ALL {
                let r = response(
                    Control::Ideal(preset),
                    115.0,
                    sign,
                    sign,
                    delay,
                    75,
                    NOMINAL,
                );
                assert!(
                    r.saturated
                        && r.assisted
                        && r.recovered()
                        && r.peak < 7.0
                        && r.peak <= base.peak
                        && r.outside_ticks <= base.outside_ticks
                        && r.last_unsettled <= base.last_unsettled,
                    "{preset:?} {r:?} {base:?}"
                );
            }
        }
    }
}

#[test]
fn recovery_with_jitter_and_motor_lag() {
    for limit in [30.0, 40.0, 60.0] {
        for mass in [55.0, 115.0] {
            for delay in [1, 4] {
                for ticks in [25, 50, 75] {
                    let motor = Drive {
                        limit,
                        lagged: true,
                        ..NOMINAL
                    };
                    let base = response(Control::Gyro, mass, 1.0, 1.0, delay, ticks, motor);
                    // At 30 A, 115 kg and 150 ms the baseline can leave
                    // the linear model. Compare the exit times in that case.
                    let overload = limit < 40.0 && mass > 100.0 && ticks == 75;
                    assert!(
                        (overload && base.left_model.is_some())
                            || (base.recovered() && base.peak < 8.0 && base.last_unsettled < 12800),
                        "{motor:?} {mass} {delay} {ticks} {base:?}"
                    );
                    for preset in TrailRidePreset::ALL {
                        let r =
                            response(Control::Ideal(preset), mass, 1.0, 1.0, delay, ticks, motor);
                        if let Some(tick) = r.left_model {
                            assert!(
                                base.left_model.is_some_and(|b| tick >= b),
                                "{preset:?} {r:?} {base:?}"
                            );
                        } else {
                            assert!(
                                r.recovered()
                                    && r.peak < 7.0
                                    && r.peak <= base.peak + 0.1
                                    && r.last_unsettled < 11000,
                                "{motor:?} {mass} {delay} {ticks} {preset:?} {r:?} {base:?}"
                            );
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn measured_recovery_with_delayed_noisy_wheel_and_current() {
    for sign in [1.0, -1.0] {
        let run = |control| response(control, 115.0, sign, sign, 4, 75, NOMINAL);
        let fixed = run(Control::Fixed);
        let gyro = run(Control::Gyro);
        assert!(fixed.left_model.is_some() && !fixed.assisted, "{fixed:?}");
        assert!(
            fixed.peak >= fixed.pitch.abs()
                && fixed.peak > 15.0
                && fixed.exit_torque_nm.is_some_and(|t| t * fixed.pitch < 0.0),
            "{fixed:?}"
        );
        assert!(
            gyro.recovered() && gyro.peak < 8.0 && !gyro.assisted,
            "{gyro:?}"
        );
        for preset in TrailRidePreset::ALL {
            for scale in [0.7, 1.0, 1.3] {
                let measured = run(Control::Measured(preset, scale));
                assert!(
                    measured.saturated
                        && measured.assisted
                        && measured.recovered()
                        && measured.peak < 7.0
                        && measured.peak < gyro.peak
                        && measured.outside_ticks <= gyro.outside_ticks
                        && measured.last_unsettled < 10_000,
                    "{sign} {preset:?} {scale} {measured:?} {gyro:?}"
                );
            }
        }
    }
}

#[test]
fn measured_recovery_with_changing_electrical_limits_and_skewed_sensors() {
    for sign in [-1.0, 1.0] {
        for delay in [1, 4] {
            for mass in [55.0, 115.0] {
                for pulse in [25, 50, 75] {
                    for supply in [Supply::Command, Supply::Actuator] {
                        check_electrical_recovery(sign, delay, mass, pulse, supply);
                    }
                }
            }
        }
    }
}

fn check_electrical_recovery(sign: f32, delay: usize, mass: f32, pulse: u16, supply: Supply) {
    let base = response(
        Control::Gyro,
        mass,
        sign,
        sign,
        delay,
        pulse,
        Drive {
            supply,
            ..ELECTRICAL
        },
    );
    for bias in [-1.0, 1.0] {
        for preset in TrailRidePreset::ALL {
            let run = |supply| {
                response(
                    Control::Measured(preset, 1.0),
                    mass,
                    sign,
                    sign,
                    delay,
                    pulse,
                    Drive {
                        supply,
                        errors: Some(SensorErrors::paired(bias)),
                        ..ELECTRICAL
                    },
                )
            };
            let r = run(supply);
            assert_eq!(
                r.limited_ticks > 0,
                matches!(supply, Supply::Actuator),
                "{r:?}"
            );
            assert!(r.saturated && r.assisted, "{r:?}");
            if mass > 100.0 && pulse == 75 {
                let fixed = run(Supply::Fixed);
                assert!(
                    fixed.recovered() && fixed.peak < 8.0 && fixed.last_unsettled < 11_000,
                    "{fixed:?}"
                );
                // An exit is a failure to recover. Guard against earlier loss than
                // the baseline or a shared regression below 1.2 s.
                if let Some(exit) = r.left_model {
                    assert!(
                        base.left_model.is_some_and(|k| exit >= k)
                            && exit >= 600
                            && r.peak > 15.0
                            && r.rate * r.pitch > 0.0
                            && r.exit_torque_nm.is_some_and(|t| t * r.pitch < 0.0),
                        "{r:?} {base:?}"
                    );
                } else {
                    assert!(r.recovered(), "{r:?}");
                }
            } else {
                assert!(
                    base.recovered()
                        && r.recovered()
                        && r.peak < 6.0
                        && r.peak <= base.peak + 0.1
                        && r.last_unsettled < 11_000,
                    "{sign} {delay} {mass} {pulse} {preset:?} {bias} {r:?} {base:?}"
                );
            }
            assert!(
                r.min_drive < ELECTRICAL.limit
                    && r.min_brake < ELECTRICAL.limit
                    && r.max_drive - r.min_drive > 0.1
                    && r.max_brake - r.min_brake > 0.1
                    && r.max_duty_margin - r.min_duty_margin > 0.01,
                "{r:?}"
            );
        }
    }
}

#[test]
fn electrical_plant_mirrors_direction_through_standstill() {
    let cfg = TrailConfigV1::DEFAULT;
    for speed in 0..=120_u16 {
        for amps in [-32.0, 0.0, 32.0] {
            let bounds = |sign: f32| {
                ELECTRICAL.bounds(
                    &cfg,
                    Measurement {
                        wheel: sign * f32::from(speed) * 0.1,
                        iq: sign * amps,
                        pitch: 0.0,
                        rate: 0.0,
                    },
                )
            };
            let fwd = bounds(1.0);
            let rev = bounds(-1.0);
            assert!(fwd.forward_electrical_polarity);
            assert_eq!(rev.forward_electrical_polarity, speed == 0);
            assert_f32_eq!(fwd.i_max_motor.as_amps(), -rev.i_min_motor.as_amps());
            assert_f32_eq!(fwd.i_min_motor.as_amps(), -rev.i_max_motor.as_amps());
            assert_f32_eq!(fwd.h_duty, rev.h_duty);
        }
    }
}

#[test]
fn pack_balances_terminal_power_in_both_directions() {
    for watts in -3000_i16..=9000 {
        let power = f32::from(watts);
        let (amps, volts) = pack_point(power).unwrap();
        assert!(
            (amps * volts - power).abs() < 0.003,
            "{power} W -> {amps} A at {volts} V"
        );
        assert!((volts + 0.1 * amps - 60.0).abs() < 1.0e-5 && volts >= 30.0);
    }
    assert!(pack_point(9001.0).is_none());
}

#[test]
fn delayed_torque_respects_present_pack_limits() {
    let motor = Drive {
        supply: Supply::Actuator,
        ..ELECTRICAL
    };
    for sign in [-1.0, 1.0] {
        for direction in [-1.0, 1.0] {
            let queued = 40.0 * sign * direction;
            let mut actual = queued;
            for i in 0..=100_u16 {
                let wheel = sign * f32::from(i) * 0.10;
                let lagged = motor.apply(actual, queued, motor.dt(i));
                actual = motor.limit_current(lagged, wheel);
                let power = REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp() * wheel
                    / RADIUS
                    * actual
                    + 0.06 * actual * actual;
                let (amps, _) = pack_point(power).unwrap();
                assert!(
                    (-20.001..=22.001).contains(&amps),
                    "{wheel} {actual} {amps}"
                );
                assert!(actual * queued > 0.0 && actual.abs() <= lagged.abs());
                if i < 50 {
                    assert_f32_eq!(actual, queued);
                }
            }
            assert!(actual.abs() < 32.0);
        }
    }
}

#[test]
fn recovery_with_opposing_geometry_errors_and_lean_against_travel() {
    for travel in [-1.0, 1.0] {
        for (bias, delay, current_delay) in [(-1.0, 1, 3), (1.0, 4, 1)] {
            let errors = SensorErrors {
                mass_fraction: 0.1 * bias,
                radius_fraction: -0.03 * bias,
                current_delay,
            };
            let motor = Drive {
                supply: Supply::Actuator,
                errors: Some(errors),
                ..ELECTRICAL
            };
            for preset in TrailRidePreset::ALL {
                let r = response(
                    Control::Measured(preset, 1.0),
                    115.0,
                    -travel,
                    travel,
                    delay,
                    50,
                    motor,
                );
                assert!(
                    r.recovered()
                        && r.peak < 6.0
                        && r.last_unsettled < 11000
                        && r.limited_ticks > 0,
                    "{preset:?} {motor:?} {r:?}"
                );
            }
        }
    }
}
