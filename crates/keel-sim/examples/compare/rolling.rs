//! End-to-end rolling fixture. One mount, launch, road feature, brake and
//! heel lift. The synthetic rider alone knows the desired speed.
use super::trail_feel::{Preset as TrailPreset, TrailFeel};
use keel_core::{
    balance::Observation,
    lifecycle::{
        Decision, Electrical, Envelope, Frame, Pads, Protection, RawElectrical, RawEnvelope,
        RawSupply, Rolling, Stop, Supply,
    },
    ride::EquilibriumMode,
};
use keel_sim::{
    Feature, Loads, Model, State,
    timing::{Drive, Sensor},
};

use super::{DT, KT};

#[derive(Clone, Copy, Debug)]
enum Trial {
    Ride,
    Axle,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Road {
    Flat,
    Rise,
    Dip,
    Climb,
    Crest,
    Descent,
}

impl Road {
    #[cfg(test)]
    fn model(self, sign: f64) -> Model {
        self.model_for(sign, 177. * POUND)
    }

    fn model_for(self, sign: f64, total_mass_kg: f64) -> Model {
        let mut m = Model {
            mass: total_mass_kg,
            rider_mass: total_mass_kg - 27. * POUND,
            ..Model::default()
        };
        match self {
            Self::Flat => {}
            Self::Rise | Self::Dip => {
                m.feature = Some(Feature {
                    center: sign * 8.,
                    length: 3.,
                    height: if self == Self::Rise { 0.025 } else { -0.025 },
                });
            }
            Self::Climb => {
                m.grade = sign * 0.05_f64.atan();
                m.grade_entry = Some(sign * 7.);
            }
            Self::Descent => {
                m.grade = -sign * 0.05_f64.atan();
                m.grade_entry = Some(sign * 7.);
            }
            Self::Crest => {
                m.grade = sign * 0.05_f64.atan();
                m.grade_entry = Some(sign * 7.);
                m.grade_exit = Some((sign * 30., 7.));
            }
        }
        m
    }

    const fn is_cruise_road(self) -> bool {
        match self {
            Self::Climb | Self::Crest | Self::Descent => true,
            Self::Flat | Self::Rise | Self::Dip => false,
        }
    }
}

#[derive(Clone, Copy)]
struct SimConfig {
    model: Model,
    limits: Envelope,
    supply: Supply,
    warn_abs_duty: f32,
}

impl SimConfig {
    fn default_for(model: Model, max_abs_duty: f32, warn_abs_duty: f32) -> Self {
        Self {
            model,
            limits: envelope(max_abs_duty),
            supply: supply(),
            warn_abs_duty,
        }
    }
}

#[derive(Debug, PartialEq)]
enum Finish {
    HeelLift,
    Cruise,
}

const POUND: f64 = 0.453_592_37;
const SUPPLY: RawSupply = RawSupply {
    discharge_a: 22.,
    charge_a: 6.,
    resistance_ohm: 0.04,
};
const LIMITS: RawEnvelope = RawEnvelope {
    drive_a: 55.,
    brake_a: 35.,
    min_v: 45.,
    max_v: 63.,
    max_motor_c: 80.,
    max_fet_c: 75.,
    max_abs_duty: 0.95,
};

fn supply() -> Supply {
    Supply::parse(SUPPLY).expect("valid rolling fixture supply")
}

fn envelope(max_abs_duty: f32) -> Envelope {
    Envelope::parse(RawEnvelope {
        max_abs_duty,
        ..LIMITS
    })
    .expect("valid rolling fixture envelope")
}

fn decision_stopped(decision: Decision) -> bool {
    match decision {
        Decision::Stopped(_) => true,
        Decision::Waiting | Decision::Ready | Decision::Settling | Decision::Request(_) => false,
    }
}

#[test]
fn clear_a_rise_then_heel_lift_from_the_same_engagement() {
    for sign in [-1., 1.] {
        let mut peak: f64 = 0.;
        let mut travel: f64 = 0.;
        let mut stop_speed: f64 = 0.;
        let mut drive = false;
        let mut brake = false;
        let result = run(
            Trial::Ride,
            &mut Controller::Keel,
            sign,
            Road::Rise,
            |row| {
                peak = peak.max(sign * row.state.speed);
                travel = travel.max(sign * row.state.x);
                drive |= sign * row.iq > 7.;
                brake |= sign * row.iq < -7.;
                stop_speed = row.state.speed;
            },
        );
        assert_eq!(result, Ok(Finish::HeelLift));
        assert!(
            drive && brake && peak > 2. && travel > 9. && stop_speed.abs() < 0.2,
            "{drive} {brake} {peak} {travel} {stop_speed}"
        );
    }
}

#[test]
fn sustained_climb_supplies_the_grade_load_in_both_directions() {
    for sign in [-1., 1.] {
        let mut last = None;
        let end = run(
            Trial::Ride,
            &mut Controller::Keel,
            sign,
            Road::Climb,
            |row| last = Some(row),
        );
        assert_eq!(end, Ok(Finish::Cruise));
        let row = last.unwrap();
        let m = Road::Climb.model(sign);
        let gravity = m.mass * 9.81 * m.grade.sin();
        assert!(sign * row.state.x > 7. && (sign * row.state.speed - 3.).abs() < 0.3);
        assert!((row.iq * KT / m.radius - gravity).abs() < 0.1);
    }
}

#[test]
fn trail_feel_mirrors_flat_rise_dip_and_climb() {
    for road in [Road::Flat, Road::Rise, Road::Dip, Road::Climb] {
        let mut positive = Controller::TrailFeel(TrailFeel::default());
        let mut negative = Controller::TrailFeel(TrailFeel::default());
        let mut pos = Vec::new();
        let mut neg = Vec::new();
        let p = run(Trial::Ride, &mut positive, 1.0, road, |row| {
            pos.push((row.state.deck, row.state.speed, row.iq));
        });
        let n = run(Trial::Ride, &mut negative, -1.0, road, |row| {
            neg.push((row.state.deck, row.state.speed, row.iq));
        });
        assert_eq!(p, n, "{road:?}");
        assert_eq!(pos.len(), neg.len(), "{road:?}");
        for (p, n) in pos.iter().zip(neg) {
            assert!((p.0 + n.0).abs() < 1e-10, "{road:?} pitch {p:?} {n:?}");
            assert!((p.1 + n.1).abs() < 1e-10, "{road:?} speed {p:?} {n:?}");
            assert!((p.2 + n.2).abs() < 1e-5, "{road:?} current {p:?} {n:?}");
        }
    }
}

#[test]
fn crest_releases_equilibrium_cleanly_across_physical_integral_and_trail_feel() {
    for sign in [-1., 1.] {
        let mut keel_crest_pitch: f64 = 0.;
        let mut keel_end_eq: f64 = 0.;
        let res = run(
            Trial::Ride,
            &mut Controller::Keel,
            sign,
            Road::Crest,
            |row| {
                if sign * row.state.x >= 30. {
                    keel_crest_pitch = keel_crest_pitch.max(row.state.deck.to_degrees().abs());
                }
                keel_end_eq = row.integral;
            },
        );
        assert_eq!(res, Ok(Finish::Cruise));
        assert!(
            keel_end_eq.abs() < 0.25,
            "Keel physical equilibrium should release to ~0 A after crest: {keel_end_eq}"
        );

        let mut int_crest_pitch: f64 = 0.;
        let res_int = run(
            Trial::Ride,
            &mut Controller::Integral,
            sign,
            Road::Crest,
            |row| {
                if sign * row.state.x >= 30. {
                    int_crest_pitch = int_crest_pitch.max(row.state.deck.to_degrees().abs());
                }
            },
        );
        assert_eq!(res_int, Ok(Finish::Cruise));
        assert!(
            keel_crest_pitch < int_crest_pitch,
            "expected physical equilibrium to pitch less over the crest than integral baseline: keel={keel_crest_pitch} integral={int_crest_pitch}"
        );

        let (mut tf_peak, mut tf_end_eq) = (0.0_f64, 0.0_f64);
        let res_tf = run(
            Trial::Ride,
            &mut Controller::TrailFeel(TrailFeel::new(TrailPreset::Trail)),
            sign,
            Road::Crest,
            |row| {
                if sign * row.state.x >= 30. {
                    tf_peak = tf_peak.max(row.state.deck.to_degrees().abs());
                }
                tf_end_eq = row.integral;
            },
        );
        assert_eq!(res_tf, Ok(Finish::Cruise));
        assert!(
            keel_crest_pitch < tf_peak,
            "Keel crest pitch={keel_crest_pitch}, Trail Feel={tf_peak}"
        );
        assert!(
            keel_end_eq.abs() < tf_end_eq.abs(),
            "Keel residual={keel_end_eq}, Trail Feel={tf_end_eq}"
        );
    }
}

#[test]
fn multi_mass_climb_and_crest_converge_without_recalibration() {
    for mass in [55., 80.3, 115.] {
        for sign in [-1., 1.] {
            let mut steady_pitch = 0.;
            let mut steady_iq = 0.;
            let climb = run_mass(
                Trial::Ride,
                &mut Controller::Keel,
                sign,
                Road::Climb,
                mass,
                |row| {
                    if row.tick >= 9_000 {
                        steady_pitch = row.state.deck.to_degrees();
                        steady_iq = row.iq;
                    }
                },
            );
            assert_eq!(climb, Ok(Finish::Cruise), "mass={mass} sign={sign}");
            let m = Road::Climb.model_for(sign, mass);
            let expected = m.mass * 9.81 * m.grade.sin() * m.radius / KT;
            assert!(
                (steady_iq - expected).abs() < 0.15,
                "mass={mass} sign={sign} climb={steady_iq} expected={expected}"
            );
            assert!(
                steady_pitch.abs() < 0.05,
                "mass={mass} sign={sign} pitch={steady_pitch}"
            );

            let (mut peak, mut post_eq) = (0_f64, 0_f64);
            let crest = run_mass(
                Trial::Ride,
                &mut Controller::Keel,
                sign,
                Road::Crest,
                mass,
                |row| {
                    if sign * row.state.x >= 30. {
                        peak = peak.max(row.state.deck.to_degrees().abs());
                    }
                    post_eq = row.integral.abs();
                },
            );
            assert_eq!(crest, Ok(Finish::Cruise), "mass={mass} sign={sign}");
            assert!(
                peak < 0.35,
                "mass={mass} sign={sign} peak crest pitch={peak}"
            );
            assert!(
                post_eq < 0.35,
                "mass={mass} sign={sign} post-crest equilibrium={post_eq}"
            );
        }
    }
}

#[test]
fn downhill_cruise_and_braking_hold_in_both_travel_directions() {
    for sign in [-1.0, 1.0] {
        let (mut last, mut max_pitch, mut max_rate) = (None, 0.0_f64, 0.0_f64);
        let result = run(
            Trial::Ride,
            &mut Controller::Keel,
            sign,
            Road::Descent,
            |row| {
                if row.tick > 5_000 {
                    max_pitch = max_pitch.max(row.state.deck.to_degrees().abs());
                    max_rate = max_rate.max(row.state.deck_rate.to_degrees().abs());
                }
                if row.tick > 5_000 {
                    last = Some(row);
                }
            },
        );
        assert_eq!(result, Ok(Finish::Cruise));
        let row = last.unwrap();
        let model = Road::Descent.model(sign);
        let expected = -(model.mass * 9.81 * model.grade.sin().abs() * model.radius / KT);
        assert!(
            (sign * row.integral - expected).abs() < 0.25,
            "sign={sign} actual={} expected={expected}",
            sign * row.integral
        );
        assert!(
            max_pitch < 0.1 && max_rate < 5.0,
            "descent pitch={max_pitch}, rate={max_rate}"
        );
        assert!(
            sign * row.state.speed > 2.5,
            "descent lost speed: {}",
            row.state.speed
        );
    }
}

#[test]
fn vescr_doc_7_locked_holdout_reverse_weak_braking_settles() {
    // Preserve the physical 8 ms Sensor<_, 4> delay for the locked holdout.
    // Check its reverse response against grade entry and crest release.
    let total_mass = 97.0;
    for road in [Road::Climb, Road::Crest] {
        let mut settled_ticks = 0;
        let mut seen_crest_exit = false;
        let mut first_crest_exit_tick = None;
        let mut settled_complete_tick = None;
        let mut model = road.model_for(-1.0, total_mass);
        model.rider_mass = 97.0 - 27.0 * POUND;
        model.height = 0.91;
        let result = run_configured::<4, 2>(
            Trial::Ride,
            &mut Controller::Keel,
            -1.0,
            road,
            SimConfig {
                model,
                limits: Envelope::parse(RawEnvelope {
                    brake_a: 15.,
                    ..LIMITS
                })
                .expect("valid rolling fixture envelope"),
                supply: Supply::parse(RawSupply {
                    charge_a: 5.,
                    ..SUPPLY
                })
                .expect("valid rolling fixture supply"),
                warn_abs_duty: 0.80,
            },
            |t| -((t - 0.7) * 0.5).clamp(0., 3.0),
            |row| {
                if -row.state.x >= 30.0 {
                    seen_crest_exit = true;
                    first_crest_exit_tick.get_or_insert(row.tick);
                    if row.state.deck.to_degrees().abs() <= 1.0
                        && row.state.deck_rate.to_degrees().abs() <= 5.0
                    {
                        settled_ticks += 1;
                        if settled_ticks == 125 {
                            settled_complete_tick = Some(row.tick);
                        }
                    } else {
                        settled_ticks = 0;
                    }
                }
            },
        );
        assert_eq!(result, Ok(Finish::Cruise), "road={road:?}");
        if road == Road::Crest {
            assert!(seen_crest_exit, "reverse crest exit was not reached");
            assert!(
                settled_ticks >= 125,
                "settled for only {settled_ticks} ticks"
            );
            assert!(
                settled_complete_tick
                    .zip(first_crest_exit_tick)
                    .is_some_and(|(complete, first)| complete - first <= 500),
                "125 settled ticks did not complete within 500 ticks after crossing -x=30"
            );
        }
    }
}

#[test]
fn paired_crest_rms_ankle_and_unwanted_impulse_favor_physical_ride() {
    for sign in [-1.0, 1.0] {
        let mut metrics = Vec::new();
        for mut controller in [
            Controller::Keel,
            Controller::Integral,
            Controller::TrailFeel(TrailFeel::new(TrailPreset::Trail)),
        ] {
            let (mut peak, mut ankle_sq, mut count, mut impulse) =
                (0.0_f64, 0.0_f64, 0_u32, 0.0_f64);
            let result = run(Trial::Ride, &mut controller, sign, Road::Crest, |row| {
                if sign * row.state.x >= 30.0 {
                    peak = peak.max(row.state.deck.to_degrees().abs());
                    ankle_sq += row.ankle.powi(2);
                    count += 1;
                }
                if sign * row.state.x >= 35.0 {
                    impulse += row.integral.abs() * DT;
                }
            });
            assert_eq!(result, Ok(Finish::Cruise), "sign={sign}");
            metrics.push((peak, (ankle_sq / f64::from(count)).sqrt(), impulse));
        }
        let keel = metrics[0];
        for (name, other) in [("Integral", metrics[1]), ("Trail Feel", metrics[2])] {
            assert!(
                keel.0 < other.0,
                "sign={sign} {name} pitch: {keel:?} vs {other:?}"
            );
            assert!(
                keel.1 <= other.1 * 1.05,
                "sign={sign} {name} ankle RMS: {keel:?} vs {other:?}"
            );
            assert!(
                keel.2 < other.2,
                "sign={sign} {name} impulse: {keel:?} vs {other:?}"
            );
        }
    }
}

#[test]
fn downhill_braking_transition_holds_without_exit() {
    for sign in [-1.0, 1.0] {
        let (mut last, mut max_pitch, mut transition_current, mut peak_speed) =
            (None, 0.0_f64, 0.0_f64, 0.0_f64);
        let result = run_with_profile(
            Trial::Ride,
            &mut Controller::Keel,
            sign,
            Road::Descent,
            |t| {
                if t < 0.7 {
                    0.0
                } else {
                    let accel = ((t - 0.7) * 0.8).clamp(0., 3.6);
                    let brake = ((t - 6.5) * 0.4).clamp(0., 1.8);
                    sign * (accel - brake)
                }
            },
            |row| {
                max_pitch = max_pitch.max(row.state.deck.to_degrees().abs());
                peak_speed = peak_speed.max(sign * row.state.speed);
                transition_current = if row.tick >= 3_500 && row.tick <= 7_500 {
                    row.iq
                } else {
                    transition_current
                };
                if row.tick >= 5_000 {
                    transition_current = row.integral;
                    last = Some(row);
                }
            },
        );
        assert_eq!(result, Ok(Finish::Cruise), "sign={sign}");
        let row = last.unwrap();
        assert!(peak_speed >= 3.2, "pre-brake speed={peak_speed}");
        assert!(max_pitch < 8.0, "sign={sign} pitch={max_pitch}");
        assert!(
            sign * row.state.speed <= 2.1,
            "post brake speed={}",
            sign * row.state.speed
        );
        assert!(
            sign * transition_current < -1.0,
            "descent braking current={transition_current}"
        );
    }
}

#[test]
fn climb_into_duty_pushback_retains_equilibrium_and_lifts_nose() {
    for sign in [-1., 1.] {
        let mut rows = Vec::new();
        let result = run_mass_with_duty_warn(
            Trial::Ride,
            &mut Controller::Keel,
            sign,
            Road::Climb,
            177. * POUND,
            0.95,
            0.22,
            |row| rows.push(row),
        );
        assert_eq!(result, Ok(Finish::Cruise));
        let mut baseline = Vec::new();
        let result = run_mass_with_duty_warn(
            Trial::Ride,
            &mut Controller::Keel,
            sign,
            Road::Climb,
            177. * POUND,
            0.95,
            0.80,
            |row| baseline.push(row),
        );
        assert_eq!(result, Ok(Finish::Cruise));
        assert!(
            rows.iter().any(|row| row.margin == 0.),
            "duty margin never reached zero, sign={sign}"
        );
        let nose_up = rows
            .iter()
            .zip(&baseline)
            .filter(|(r, _)| r.margin <= 0. && r.pushback_deg.abs() > 0.2)
            .map(|(r, b)| sign * (b.state.deck - r.state.deck).to_degrees())
            .fold(0.0_f64, f64::max);
        assert!(
            nose_up > 0.5,
            "signed nose-up delta={nose_up}°, sign={sign}"
        );
        for threshold in [1.0, 0.5, 0.1, 0.01, 0.0] {
            let nearest = rows
                .iter()
                .filter(|r| sign * r.integral > 5.0)
                .min_by(|a, b| {
                    (f64::from(a.margin) - threshold)
                        .abs()
                        .total_cmp(&(f64::from(b.margin) - threshold).abs())
                })
                .expect("uphill equilibrium exceeds 5 A");
            assert!(
                sign * nearest.integral > 5.0,
                "equilibrium at margin {threshold}"
            );
        }
    }
}

struct Row {
    tick: u32,
    state: State,
    request: f64,
    iq: f64,
    vertical: f32,
    pads: Pads,
    atr: f64,
    torque_tilt: f64,
    ankle: f64,
    integral: f64,
    #[cfg(test)]
    margin: f32,
    #[cfg(test)]
    pushback_deg: f64,
}

enum Controller {
    Keel,
    WithoutVertical,
    Integral,
    Refloat(Oracle),
    TrailFeel(TrailFeel),
}

pub(super) fn report(rider: &str, road: &str, source: Option<&str>) {
    let trial = match rider {
        "body" => Trial::Ride,
        "axle" => Trial::Axle,
        _ => {
            eprintln!("expected body or axle");
            std::process::exit(2)
        }
    };
    let road = match road {
        "flat" => Road::Flat,
        "rise" => Road::Rise,
        "dip" => Road::Dip,
        "climb" => Road::Climb,
        "crest" => Road::Crest,
        "descent" => Road::Descent,
        _ => {
            eprintln!("expected flat, rise, dip, climb, crest or descent");
            std::process::exit(2)
        }
    };

    let mut controller = match source {
        None => Controller::Keel,
        Some("--no-vertical") => Controller::WithoutVertical,
        Some("--integral") => Controller::Integral,
        Some("--trail-feel") => Controller::TrailFeel(TrailFeel::new(TrailPreset::Trail)),
        Some("--trail-feel-default") => Controller::TrailFeel(TrailFeel::new(TrailPreset::Default)),
        Some(binary) => Controller::Refloat(Oracle::new(binary)),
    };
    println!(
        "time_s,distance_m,speed_mps,pitch_deg,rider_deg,request_a,delivered_a,vertical_mps2,pads,atr_deg,torque_tilt_deg,ankle_nm,integral_a"
    );
    let result = run(trial, &mut controller, 1., road, |row| {
        let s = row.state;
        println!(
            "{:.3},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:?},{:.6},{:.6},{:.5},{:.6}",
            f64::from(row.tick) * DT,
            s.x,
            s.speed,
            s.deck.to_degrees(),
            s.rider.to_degrees(),
            row.request,
            row.iq,
            row.vertical,
            row.pads,
            row.atr,
            row.torque_tilt,
            row.ankle,
            row.integral
        );
    });
    if let Controller::Refloat(c) = controller {
        c.finish();
    }
    if let Err(reason) = result {
        eprintln!("rolling fixture stopped: {reason}");
        std::process::exit(1);
    }
}

// Delayed body feedback and a slow speed correction. At constant acceleration
// a the wheel needs torque M_eff*a*r. The lean also has to balance that torque
// through the ankle. The controller has no access to this rider policy.
fn ankle(trial: Trial, m: Model, body: State, goal: f64) -> f64 {
    // The axle moves backward relative to a rider leaning into a launch.
    // Use the level-ground approximation to center-of-mass speed on all roads.
    let speed = match trial {
        Trial::Axle => body.speed,
        Trial::Ride => {
            body.speed + m.rider_mass * m.height / m.mass * body.rider.cos() * body.rider_rate
        }
    };
    let accel = (1.5 * (goal - speed)).clamp(-1.3, 1.3);
    let mass = m.mass + m.wheel_inertia / m.radius.powi(2);
    let arm = m.rider_mass * m.height;
    let torque = mass * accel * m.radius;
    let lean = (arm * accel + torque) / (arm * 9.81);
    let gain = arm * 9.81 / (1. + arm / (m.radius * mass));
    let effort =
        m.stiffness * lean - torque + gain * (1.25 * (lean - body.rider) - 0.2 * body.rider_rate);
    effort.clamp(-32., 32.)
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "Use the firmware's f32 sensor precision"
)]
fn capture(
    m: Model,
    s: State,
    loads: Loads,
    tick: u32,
    pads: Pads,
    config: SimConfig,
) -> (Frame, f32, Electrical) {
    let imu = m.observe(s, loads).unwrap();
    let wheel = imu.rotor_rate as f32 * keel_core::ride::RADIUS;
    let iq = loads.motor / KT;
    // Power-consistent terminal voltage for 58 V open circuit, 0.1 ohm pack.
    let watts =
        loads.motor * imu.rotor_rate + 1.5 * f64::from(config.supply.resistance_ohm()) * iq * iq;
    let volts = 0.5 * (58. + (58. * 58. - 0.4 * watts).sqrt());
    let electrical = Electrical::parse(RawElectrical {
        volts: volts as f32,
        duty: ((KT * imu.rotor_rate + 0.06 * iq) / volts) as f32,
        motor_c: 30.,
        fet_c: 30.,
        traction: true,
        firmware_fault: false,
    })
    .expect("finite rolling fixture telemetry");
    let (protection, margin) = config.limits.rolling_with_warn(
        electrical,
        config.supply,
        wheel,
        keel_core::ride::BoardParams::pint(),
        config.warn_abs_duty,
    );
    let vertical = imu.up * s.deck.cos() - imu.forward * s.deck.sin() - 9.81;
    let frame = Frame {
        sample: Observation {
            speed: wheel + keel_core::ride::RADIUS * imu.gyro as f32,
            pitch: s.deck as f32,
            rate: imu.gyro as f32,
            iq: iq as f32,
            dt: DT as f32,
        },
        vertical: vertical as f32,
        roll: 0.,
        acquired_us: tick * 2000,
        pads,
        protection,
    };
    (frame, margin, electrical)
}

fn dispatch_controller(
    controller: &mut Controller,
    session: &Rolling,
    frame: Frame,
    electrical: Electrical,
    previous_delayed_speed: &mut Option<f64>,
    keel_request: f32,
) -> (f64, [f64; 3]) {
    match controller {
        Controller::Refloat(c) => {
            let [amps, atr, torque, integral] = c.current(frame.sample, electrical);
            (amps, [atr, torque, integral])
        }
        Controller::TrailFeel(c) => {
            let delayed_speed = f64::from(frame.sample.speed);
            let measured_accel =
                previous_delayed_speed.map_or(0.0, |prev| (delayed_speed - prev) / DT);
            *previous_delayed_speed = Some(delayed_speed);
            let amps = c.step(
                f64::from(frame.sample.pitch),
                f64::from(frame.sample.rate),
                delayed_speed,
                f64::from(frame.sample.iq),
                measured_accel,
            );
            (
                amps,
                [c.theta_load_deg(), c.feedforward_a(), c.integral_a()],
            )
        }
        Controller::Keel | Controller::WithoutVertical | Controller::Integral => (
            f64::from(keel_request),
            [
                f64::from(session.estimated_grade()) * 100.0,
                f64::from(session.attitude_amps()),
                f64::from(session.equilibrium_amps()),
            ],
        ),
    }
}

fn run(
    trial: Trial,
    controller: &mut Controller,
    sign: f64,
    road: Road,
    emit: impl FnMut(Row),
) -> Result<Finish, String> {
    run_mass(trial, controller, sign, road, 177. * POUND, emit)
}

fn run_mass(
    trial: Trial,
    controller: &mut Controller,
    sign: f64,
    road: Road,
    mass: f64,
    emit: impl FnMut(Row),
) -> Result<Finish, String> {
    run_mass_with_duty(
        trial,
        controller,
        sign,
        road,
        mass,
        LIMITS.max_abs_duty,
        emit,
    )
}

fn run_mass_with_duty(
    trial: Trial,
    controller: &mut Controller,
    sign: f64,
    road: Road,
    mass: f64,
    max_abs_duty: f32,
    emit: impl FnMut(Row),
) -> Result<Finish, String> {
    run_mass_with_duty_warn(
        trial,
        controller,
        sign,
        road,
        mass,
        max_abs_duty,
        0.80,
        emit,
    )
}

#[expect(
    clippy::too_many_arguments,
    reason = "paired duty-warning trials vary hard cutoff and warning threshold independently"
)]
fn run_mass_with_duty_warn(
    trial: Trial,
    controller: &mut Controller,
    sign: f64,
    road: Road,
    mass: f64,
    max_abs_duty: f32,
    warn_abs_duty: f32,
    emit: impl FnMut(Row),
) -> Result<Finish, String> {
    let model = road.model_for(sign, mass);
    let config = SimConfig::default_for(model, max_abs_duty, warn_abs_duty);
    run_configured::<2, 3>(
        trial,
        controller,
        sign,
        road,
        config,
        |t| {
            let cue = if road.is_cruise_road() { t.min(7.) } else { t };
            default_goal(road, sign, cue)
        },
        emit,
    )
}

fn default_goal(road: Road, sign: f64, t: f64) -> f64 {
    if road.is_cruise_road() {
        sign * (t - 0.7).clamp(0., 3.)
    } else {
        sign * ((t - 0.7).clamp(0., 3.) - (t - 7.0).clamp(0., 3.))
    }
}

#[cfg(test)]
fn run_with_profile(
    trial: Trial,
    controller: &mut Controller,
    sign: f64,
    road: Road,
    goal: impl Fn(f64) -> f64,
    emit: impl FnMut(Row),
) -> Result<Finish, String> {
    let config = SimConfig::default_for(
        road.model_for(sign, 177. * POUND),
        LIMITS.max_abs_duty,
        0.80,
    );
    run_configured::<2, 3>(trial, controller, sign, road, config, goal, emit)
}

fn run_configured<const S: usize, const M: usize>(
    trial: Trial,
    controller: &mut Controller,
    _sign: f64,
    road: Road,
    config: SimConfig,
    goal: impl Fn(f64) -> f64,
    mut emit: impl FnMut(Row),
) -> Result<Finish, String> {
    let model = config.model;
    let mut session = match controller {
        Controller::Integral => Rolling::with_mode(EquilibriumMode::Integral),
        _ => Rolling::default(),
    };

    let mut sensors = Sensor::<_, S>::default();
    let mut rider = Sensor::<_, 20>::default();
    let mut motor = Drive::<M>::default();
    let mut state = State::default();
    let mut previous_delayed_speed: Option<f64> = None;
    let mut loads = Loads::default();
    let mut lifting = false;
    let cruise = road.is_cruise_road();
    let ticks = match road {
        Road::Crest => 14_000,
        Road::Climb | Road::Descent => 10_000,
        _ => 7_500,
    };
    for tick in 0..ticks {
        let t = f64::from(tick) * DT;
        let body = rider
            .sample(tick, Some(state))
            .map(|r| r.value)
            .unwrap_or_default();
        // Keep asking for 3 m/s throughout the uphill/crest cruise.
        let goal = goal(t);
        loads.ankle = ankle(trial, model, body, goal);
        lifting |= !cruise && t > 11.5 && body.speed.abs() < 0.1;
        let pads = if tick < 80 {
            Pads::Released
        } else if lifting || (4.4..4.9).contains(&t) {
            Pads::One
        } else {
            Pads::Both
        };
        let instant = capture(model, state, loads, tick, pads, config);
        let Some(arrived) = sensors.sample(tick, Some(instant)) else {
            continue;
        };
        let (frame, margin, electrical) = arrived.value;
        // Withhold the vertical channel only from the controller. Keep the
        // physical road, telemetry and wheel-momentum correction intact.
        let mut input = if let Controller::WithoutVertical = controller {
            Frame {
                vertical: 0.,
                ..frame
            }
        } else {
            frame
        };
        if S > 2 {
            input.acquired_us = tick.saturating_sub(2) * 2_000;
        }
        let (request, modifiers) = match session.tick(input, tick * 2_000, margin) {
            // The same contact lifecycle and instantaneous actuator limits apply
            // to both. Each controller receives only its own delayed measurements.
            Decision::Request(a) => dispatch_controller(
                controller,
                &session,
                frame,
                electrical,
                &mut previous_delayed_speed,
                a,
            ),
            Decision::Stopped(Stop::Contact) if lifting => return Ok(Finish::HeelLift),
            other if t < 0.4 && !decision_stopped(other) => (0., [0.; 3]),
            other => return Err(format!("{other:?} at {t}s {state:?}")),
        };
        let Protection::Available(limits) = instant.0.protection else {
            return Err(format!("power unavailable at {t}s"));
        };
        let delivered = motor
            .advance(request, (limits.low().into(), limits.high().into()), DT, DT)
            .unwrap();
        loads.motor = delivered.mean * KT;
        emit(Row {
            tick,
            state,
            request,
            atr: modifiers[0],
            torque_tilt: modifiers[1],
            integral: modifiers[2],
            ankle: loads.ankle,
            iq: delivered.mean,
            vertical: frame.vertical,
            pads: frame.pads,
            #[cfg(test)]
            margin,
            #[cfg(test)]
            pushback_deg: f64::from(session.pushback_deg()),
        });
        if let Some(reason) = model.evaluate(state, loads).unwrap().exit(state, 0.8) {
            return Err(format!("{reason:?} at {t}s {state:?}"));
        }
        state = model.step(state, loads, DT).unwrap();
    }
    if cruise {
        Ok(Finish::Cruise)
    } else {
        Err(format!("no dismount: {state:?}"))
    }
}

struct Oracle {
    child: std::process::Child,
    output: std::io::BufReader<std::process::ChildStdout>,
}

impl Oracle {
    fn new(path: &str) -> Self {
        use std::process::{Command, Stdio};
        let mut child = Command::new(path)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .expect("launch pinned Refloat host adapter");
        let output = std::io::BufReader::new(child.stdout.take().unwrap());
        Self { child, output }
    }

    fn current(&mut self, s: Observation, e: Electrical) -> [f64; 4] {
        use std::io::{BufRead, Write};
        let rotor = s.speed / keel_core::ride::RADIUS - s.rate;
        let erpm = rotor * 15. * 60. / core::f32::consts::TAU;
        writeln!(
            self.child.stdin.as_mut().unwrap(),
            "{} {} {erpm} {} {} {}",
            s.pitch,
            s.rate,
            s.iq,
            e.duty(),
            e.volts()
        )
        .unwrap();
        let mut line = String::new();
        self.output.read_line(&mut line).unwrap();
        let mut words = line.split_whitespace();
        let values = std::array::from_fn(|_| words.next().unwrap().parse::<f64>().unwrap());
        assert!(words.next().is_none() && values.iter().all(|v| v.is_finite()));
        values
    }

    fn finish(mut self) {
        drop(self.child.stdin.take());
        assert!(self.child.wait().unwrap().success());
    }
}
