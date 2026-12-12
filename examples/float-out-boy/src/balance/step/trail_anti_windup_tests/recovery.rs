use super::*;
use crate::trail::{
    GainScheduleInput, ObserverOutput, ObserverPrimeState, SetpointInput, TrailGainScheduler,
    TrailLoadSetpointState,
};
use float_out_boy_protocol::trail_presets::TrailRidePreset;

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
}

#[derive(Debug, Clone, Copy)]
struct Drive {
    limit: f32,
    lagged: bool,
}

const NOMINAL: Drive = Drive {
    limit: 40.0,
    lagged: false,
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

// Separate plants, including their own PID, feedback EMA and delay lines.
// Linearized inverted pendulum at 1 m COM height. These are regression
// envelopes for this model, not physical limits for a rider.
fn response(
    config: Option<TrailConfigV1>,
    mass: f32,
    lean: f32,
    travel: f32,
    delay: usize,
    pulse_ticks: u16,
    motor: Drive,
) -> Response {
    let enabled = config.is_some();
    let cfg = config.unwrap_or(TrailConfigV1::DEFAULT);
    let pid = LoopConfig {
        kp: AngleCurrentGain::new(20.0),
        kp2: RateCurrentGain::new(0.6),
        ..test_loop_config(0.005)
    };
    let mut controller = seeded_state(motor.limit, 0.0);
    let mut allocator = TrailCurrentAllocator::new();
    let mut scheduler = TrailGainScheduler::new();
    let mut load = TrailLoadSetpointState::new();
    let speed = BoardSpeed::from_meters_per_second(8.0 * travel);
    let bounds = precompute_motor_bounds(
        &cfg,
        &symmetric_motor_limits(motor.limit),
        speed,
        FloatOutBoyMode::Normal,
    );
    let mut step = authority_step(&bounds, &cfg);
    step.v_board = speed;
    let mut applied = 0.0_f32;
    let mut out = AllocatorOutput::default();
    let mut r = Response {
        pitch: lean * 3.0,
        ..Response::default()
    };
    let mut samples = [(r.pitch, r.rate); 4];
    let mut currents = [0.0_f32; 3];
    let nm_per_amp = REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp();
    let drive = nm_per_amp / (mass * 0.1325);
    step.propulsion_gain = PropulsionGain::try_new(drive);
    for k in 0_u16..13000 {
        let dt = motor.dt(k);
        step.elapsed = dt;
        let i = usize::from(k) % delay;
        let (pitch, rate) = samples[i];
        samples[i] = (r.pitch, r.rate);
        let mut input = test_loop_input(0.0, motor.limit);
        input.balance_pitch = Angle::from_degrees(pitch);
        input.pitch_rate = AngularVelocity::from_degrees_per_second(rate);
        let active = enabled && !(205..220).contains(&k);
        step.ff_permitted_gate = if active {
            FeedforwardPermission::Allowed
        } else {
            FeedforwardPermission::Suppressed
        };
        step.observer_valid = active;
        step.gains = scheduler.step(
            &cfg,
            GainScheduleInput {
                dt,
                active,
                v_board: speed,
                held_dir: travel,
                r_slow: Acceleration::ZERO,
                confidence: 1.0,
            },
        );
        // A short resistance pulse excites both angle and current paths.
        step.r_transient = Acceleration::from_meters_per_second_squared(
            if (125..125 + pulse_ticks).contains(&k) {
                travel * 1.5
            } else {
                0.0
            },
        );
        step.optional_angle = load_angle(&step, &mut load, travel, enabled, active);
        let (command, _) = controller.advance_balance_loop_in_place_with_trail(
            &pid,
            &input,
            &step,
            &mut allocator,
            &mut out,
        );
        assert!(command.as_amps().abs() <= motor.limit + 0.001);
        r.saturated |= out.i_fb_clip_motor.as_amps().abs() > 0.1;
        r.assisted |= (out.shaping_granted + out.i_ff_granted).as_amps().abs() > 0.01;
        let slot = usize::from(k) % currents.len();
        applied = motor.apply(applied, currents[slot], dt);
        currents[slot] = command.as_amps();
        let angular_accel = 9.81 * r.pitch
            + (drive * applied - step.r_transient.as_meters_per_second_squared()).to_degrees();
        r.observe(k, dt.as_seconds(), angular_accel);
        if r.left_model.is_some() {
            break;
        }
    }
    r
}

fn load_angle(
    step: &TrailBalanceStepInput<'_>,
    load: &mut TrailLoadSetpointState,
    travel: f32,
    enabled: bool,
    active: bool,
) -> Angle {
    let observer = ObserverOutput {
        prime_state: ObserverPrimeState::Primed,
        v_board: step.v_board,
        held_dir: travel,
        s_v: 1.0,
        confidence: 1.0,
        a_load: step.r_transient,
        r_transient: step.r_transient,
        ..ObserverOutput::default()
    };
    load.step(
        step.trail_config,
        SetpointInput {
            dt: step.elapsed,
            active_permitted: enabled,
            protection_active: !active,
            observer,
        },
    )
    .theta_load
}

impl Response {
    fn observe(&mut self, k: u16, dt_s: f32, angular_accel: f32) {
        self.rate += dt_s * angular_accel;
        self.pitch += dt_s * self.rate;
        assert!(self.pitch.is_finite() && self.rate.is_finite());
        if self.pitch.abs() > 15.0 {
            self.left_model = Some(k);
            return;
        }
        self.peak = self.peak.max(self.pitch.abs());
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
                    let base = response(None, mass, lean, travel, delay, 25, NOMINAL);
                    assert!(
                        base.saturated
                            && base.recovered()
                            && base.last_unsettled < 12000
                            && base.peak < 4.0,
                        "{base:?}"
                    );
                    for preset in TrailRidePreset::ALL {
                        let cfg = preset.apply_to(TrailConfigV1::DEFAULT);
                        let r = response(Some(cfg), mass, lean, travel, delay, 25, NOMINAL);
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
            let base = response(None, 115.0, sign, sign, delay, 75, NOMINAL);
            assert!(
                base.saturated
                    && base.recovered()
                    && base.peak < 8.0
                    && base.last_unsettled < 10000,
                "{base:?}"
            );
            for preset in TrailRidePreset::ALL {
                let r = response(
                    Some(preset.apply_to(TrailConfigV1::DEFAULT)),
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
                    };
                    let base = response(None, mass, 1.0, 1.0, delay, ticks, motor);
                    // At 30 A, 115 kg and 150 ms the baseline can leave
                    // the linear model. Compare the exit times in that case.
                    let overload = limit < 40.0 && mass > 100.0 && ticks == 75;
                    assert!(
                        (overload && base.left_model.is_some())
                            || (base.recovered() && base.peak < 8.0 && base.last_unsettled < 12800),
                        "{motor:?} {mass} {delay} {ticks} {base:?}"
                    );
                    for preset in TrailRidePreset::ALL {
                        let r = response(
                            Some(preset.apply_to(TrailConfigV1::DEFAULT)),
                            mass,
                            1.0,
                            1.0,
                            delay,
                            ticks,
                            motor,
                        );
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
