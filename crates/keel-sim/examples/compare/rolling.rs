//! End-to-end rolling fixture. One mount, launch, road feature, brake and
//! heel lift. The synthetic rider alone knows the desired speed.
use super::trail_feel::{Preset as TrailPreset, TrailFeel};
use keel_core::{
    SystemInstant,
    balance::Observation,
    lifecycle::{
        Decision, Electrical, Envelope, Frame, Pads, Protection, RawElectrical, RawEnvelope,
        RawSupply, Rolling, Stop, Supply,
    },
    ride::EquilibriumMode,
};
use keel_sim::{
    AppliedLoads, BoardMechanics, CurrentAuthority, FiniteCurrent, FrictionLimit, GradeAngle,
    GradeEntry, GradeExit, GradeProfile, MotorLag, Plant, PlantState, RiderMechanics,
    SurfaceFeature, TerrainProfile, TimeStep,
    timing::{Drive, Sensor},
    units::{Angle, Current, Distance, Mass, Seconds, Torque},
};
use vescpkg_rs_units as vesc_units;

mod effort;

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
    fn plant(self, sign: f64) -> Plant {
        self.plant_for(sign, 177. * POUND)
    }

    fn plant_for(self, sign: f64, total_mass_kg: f64) -> Plant {
        let board_mass_kg = 27. * POUND;
        let board = BoardMechanics::default_fixture()
            .try_with_mass(Mass::from_kilograms(board_mass_kg))
            .expect("valid rolling fixture board mass");
        let rider = RiderMechanics::default_fixture()
            .try_with_mass(Mass::from_kilograms(total_mass_kg - board_mass_kg))
            .expect("valid rolling fixture rider mass");
        let grade_angle = |rad: f64| {
            GradeAngle::try_new(Angle::from_radians(rad)).expect("valid rolling grade angle")
        };
        let entry = || {
            GradeEntry::try_new(Distance::from_meters(sign * 7.))
                .expect("valid rolling grade entry")
        };
        let terrain = match self {
            Self::Flat => TerrainProfile::flat(),
            Self::Rise | Self::Dip => {
                let feature = SurfaceFeature::try_new(
                    Distance::from_meters(sign * 8.),
                    Distance::from_meters(3.),
                    Distance::from_meters(if self == Self::Rise { 0.025 } else { -0.025 }),
                )
                .expect("valid rolling surface feature");
                TerrainProfile::flat()
                    .with_feature(feature)
                    .expect("valid rolling terrain feature")
            }
            Self::Climb => TerrainProfile::from_grade(GradeProfile::ramped(
                grade_angle(sign * 0.05_f64.atan()),
                entry(),
            )),
            Self::Descent => TerrainProfile::from_grade(GradeProfile::ramped(
                grade_angle(-sign * 0.05_f64.atan()),
                entry(),
            )),
            Self::Crest => {
                let exit = GradeExit::try_new(
                    Distance::from_meters(sign * 30.),
                    Distance::from_meters(7.),
                )
                .expect("valid rolling grade exit");
                let profile = GradeProfile::ramped_with_exit(
                    grade_angle(sign * 0.05_f64.atan()),
                    entry(),
                    exit,
                )
                .expect("valid rolling crested grade");
                TerrainProfile::from_grade(profile)
            }
        };
        Plant::new(board, rider, terrain)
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
    plant: Plant,
    limits: Envelope,
    supply: Supply,
    warn_abs_duty: f32,
}

impl SimConfig {
    fn default_for(plant: Plant, max_abs_duty: f32, warn_abs_duty: f32) -> Self {
        Self {
            plant,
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
    ContactAt(f64),
}

const POUND: f64 = 0.453_592_37;

pub(super) fn electrical_telemetry(rotor_rate: f64, iq: f64, resistance_ohm: f64) -> (f64, f64) {
    let motor_torque = KT * iq;
    let watts = motor_torque * rotor_rate + 1.5 * resistance_ohm * iq * iq;
    let volts = 29.0 + 0.5 * (58.0 * 58.0 - 0.4 * watts).sqrt();
    let estimated_duty = (KT * rotor_rate + 0.06 * iq) / volts;
    let duty = if estimated_duty.is_finite() {
        estimated_duty.clamp(-1.0, 1.0)
    } else {
        estimated_duty
    };
    (duty, volts)
}
const SUPPLY: RawSupply = RawSupply {
    discharge: vesc_units::Current::from_amps(22.),
    charge: vesc_units::Current::from_amps(6.),
    resistance: vesc_units::Resistance::from_ohms(0.04),
};
const LIMITS: RawEnvelope = RawEnvelope {
    drive: vesc_units::Current::from_amps(55.),
    brake: vesc_units::Current::from_amps(35.),
    min_voltage: vesc_units::Voltage::from_volts(45.),
    max_voltage: vesc_units::Voltage::from_volts(63.),
    max_motor_temp: vesc_units::Temperature::from_degrees_celsius(80.),
    max_fet_temp: vesc_units::Temperature::from_degrees_celsius(75.),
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
                peak = peak.max(sign * row.state.speed().as_meters_per_second());
                travel = travel.max(sign * row.state.position().as_meters());
                drive |= sign * row.iq > 7.;
                brake |= sign * row.iq < -7.;
                stop_speed = row.state.speed().as_meters_per_second();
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
        let p = Road::Climb.plant(sign);
        let gravity =
            p.total_mass().as_kilograms() * 9.81 * p.terrain().grade().nominal_grade().sin();
        assert!(
            sign * row.state.position().as_meters() > 7.
                && (sign * row.state.speed().as_meters_per_second() - 3.).abs() < 0.3
        );
        assert!((row.iq * KT / p.board().radius().as_meters() - gravity).abs() < 0.1);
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
            pos.push((
                row.state.deck().as_radians(),
                row.state.speed().as_meters_per_second(),
                row.iq,
            ));
        });
        let n = run(Trial::Ride, &mut negative, -1.0, road, |row| {
            neg.push((
                row.state.deck().as_radians(),
                row.state.speed().as_meters_per_second(),
                row.iq,
            ));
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
                if sign * row.state.position().as_meters() >= 30. {
                    keel_crest_pitch = keel_crest_pitch.max(row.state.deck().as_degrees().abs());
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
                if sign * row.state.position().as_meters() >= 30. {
                    int_crest_pitch = int_crest_pitch.max(row.state.deck().as_degrees().abs());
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
                if sign * row.state.position().as_meters() >= 30. {
                    tf_peak = tf_peak.max(row.state.deck().as_degrees().abs());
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
                        steady_pitch = row.state.deck().as_degrees();
                        steady_iq = row.iq;
                    }
                },
            );
            assert_eq!(climb, Ok(Finish::Cruise), "mass={mass} sign={sign}");
            let p = Road::Climb.plant_for(sign, mass);
            let expected = p.total_mass().as_kilograms()
                * 9.81
                * p.terrain().grade().nominal_grade().sin()
                * p.board().radius().as_meters()
                / KT;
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
                    if sign * row.state.position().as_meters() >= 30. {
                        peak = peak.max(row.state.deck().as_degrees().abs());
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
                    max_pitch = max_pitch.max(row.state.deck().as_degrees().abs());
                    max_rate = max_rate.max(row.state.deck_rate().as_degrees_per_second().abs());
                }
                if row.tick > 5_000 {
                    last = Some(row);
                }
            },
        );
        assert_eq!(result, Ok(Finish::Cruise));
        let row = last.unwrap();
        let plant = Road::Descent.plant(sign);
        let expected = -(plant.total_mass().as_kilograms()
            * 9.81
            * plant.terrain().grade().nominal_grade().sin().abs()
            * plant.board().radius().as_meters()
            / KT);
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
            sign * row.state.speed().as_meters_per_second() > 2.5,
            "descent lost speed: {}",
            row.state.speed().as_meters_per_second()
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
        let base = road.plant_for(-1.0, total_mass);
        let board = base
            .board()
            .try_with_mass(Mass::from_kilograms(27.0 * POUND))
            .expect("valid rolling holdout board mass");
        let rider = base
            .rider()
            .try_with_mass(Mass::from_kilograms(97.0 - 27.0 * POUND))
            .and_then(|r| r.try_with_height(Distance::from_meters(0.91)))
            .expect("valid rolling holdout rider mechanics");
        let plant = Plant::new(board, rider, base.terrain());
        let result = run_configured::<4, 2>(
            Trial::Ride,
            &mut Controller::Keel,
            -1.0,
            road,
            SimConfig {
                plant,
                limits: Envelope::parse(RawEnvelope {
                    brake: vesc_units::Current::from_amps(15.),
                    ..LIMITS
                })
                .expect("valid rolling fixture envelope"),
                supply: Supply::parse(RawSupply {
                    charge: vesc_units::Current::from_amps(5.),
                    ..SUPPLY
                })
                .expect("valid rolling fixture supply"),
                warn_abs_duty: 0.80,
            },
            |t| -((t - 0.7) * 0.5).clamp(0., 3.0),
            |row| {
                if -row.state.position().as_meters() >= 30.0 {
                    seen_crest_exit = true;
                    first_crest_exit_tick.get_or_insert(row.tick);
                    if row.state.deck().as_degrees().abs() <= 1.0
                        && row.state.deck_rate().as_degrees_per_second().abs() <= 5.0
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
                if sign * row.state.position().as_meters() >= 30.0 {
                    peak = peak.max(row.state.deck().as_degrees().abs());
                    ankle_sq += row.ankle.powi(2);
                    count += 1;
                }
                if sign * row.state.position().as_meters() >= 35.0 {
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
                max_pitch = max_pitch.max(row.state.deck().as_degrees().abs());
                peak_speed = peak_speed.max(sign * row.state.speed().as_meters_per_second());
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
            sign * row.state.speed().as_meters_per_second() <= 2.1,
            "post brake speed={}",
            sign * row.state.speed().as_meters_per_second()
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
            .map(|(r, b)| sign * (b.state.deck() - r.state.deck()).as_degrees())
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

#[test]
fn loaded_climb_keeps_ride_current_at_the_configured_duty_ceiling() {
    for sign in [-1., 1.] {
        let config = SimConfig::default_for(Road::Climb.plant(sign), 0.23, 0.22);
        let mut at_ceiling = false;
        let result = run_configured::<2, 3>(
            Trial::Ride,
            &mut Controller::Keel,
            sign,
            Road::Climb,
            config,
            |t| default_goal(Road::Climb, sign, t),
            |row| {
                at_ceiling |= row.duty >= 0.23 && row.request.abs() > 1.0 && row.iq.abs() > 1.0;
            },
        );
        assert_eq!(result, Ok(Finish::Cruise), "sign={sign}");
        assert!(
            at_ceiling,
            "Ride current stopped at the duty ceiling, sign={sign}"
        );
    }
}

#[test]
fn both_pads_clear_while_moving_stops_after_the_shared_250ms_contact_hold() {
    let config = SimConfig::default_for(Road::Flat.plant(1.0), 0.95, 0.80);
    for mut controller in [
        Controller::Keel,
        Controller::TrailFeel(TrailFeel::default()),
    ] {
        let result = run_configured_with_pads::<0, 3>(
            Trial::Ride,
            &mut controller,
            Road::Flat,
            config,
            |t| default_goal(Road::Flat, 1.0, t),
            |tick, t, _| {
                if tick < 80 {
                    Pads::Released
                } else if t < 2.0 {
                    Pads::Both
                } else {
                    Pads::Released
                }
            },
            |_| {},
        );
        let Ok(Finish::ContactAt(stopped_at)) = result else {
            panic!("moving two-pad dismount did not stop on contact: {result:?}");
        };
        assert!(
            (stopped_at - 2.25).abs() <= 0.002,
            "stop time {stopped_at}s"
        );
    }
}

#[test]
fn loaded_riding_keeps_driving_through_short_pad_dropout_in_both_directions() {
    for sign in [-1.0, 1.0] {
        let plant = Road::Climb.plant_for(sign, 177. * POUND);
        let config = SimConfig::default_for(plant, LIMITS.max_abs_duty, 0.80);
        let mut saw_one_pad = false;
        let mut saw_both_off = false;
        let mut drove_during_dropout = false;
        let result = run_configured_with_pads::<2, 3>(
            Trial::Ride,
            &mut Controller::Keel,
            Road::Climb,
            config,
            |t| default_goal(Road::Climb, sign, t),
            |tick, t, _| {
                if tick < 100 || (2.0..2.15).contains(&t) {
                    Pads::Released
                } else if (1.5..1.9).contains(&t) {
                    Pads::One
                } else {
                    Pads::Both
                }
            },
            |row| {
                saw_one_pad |= row.pads == Pads::One;
                let time = f64::from(row.tick) * DT;
                saw_both_off |= row.pads == Pads::Released && time >= 2.0;
                drove_during_dropout |= row.pads == Pads::Released
                    && (2.05..2.15).contains(&time)
                    && row.request.abs() > 1.0
                    && row.iq.abs() > 1.0;
            },
        );
        assert_eq!(result, Ok(Finish::Cruise), "sign={sign}");
        assert!(saw_one_pad, "one-pad riding was not exercised, sign={sign}");
        assert!(
            saw_both_off,
            "short both-pad dropout was not exercised, sign={sign}"
        );
        assert!(
            drove_during_dropout,
            "drive did not continue through dropout, sign={sign}"
        );
    }
}

#[test]
fn loaded_both_pad_loss_stops_on_contact_in_both_directions() {
    for sign in [-1.0, 1.0] {
        let road = Road::Climb;
        let config = SimConfig::default_for(
            road.plant_for(sign, 177. * POUND),
            LIMITS.max_abs_duty,
            0.80,
        );
        let result = run_configured_with_pads::<2, 3>(
            Trial::Ride,
            &mut Controller::Keel,
            road,
            config,
            |t| default_goal(road, sign, t),
            |tick, t, _| {
                if tick < 80 {
                    Pads::Released
                } else if t < 2.0 {
                    Pads::Both
                } else {
                    Pads::Released
                }
            },
            |_| {},
        );
        let Ok(Finish::ContactAt(stopped_at)) = result else {
            panic!("loaded both-pad loss did not stop on contact: sign={sign} {result:?}");
        };
        assert!(
            (stopped_at - 2.25).abs() <= 0.01,
            "sign={sign} stop={stopped_at}s"
        );
    }
}

#[derive(Clone)]
struct Row {
    tick: u32,
    state: PlantState,
    request: f64,
    iq: f64,
    vertical: f32,
    pads: Pads,
    atr: f64,
    torque_tilt: f64,
    ankle: f64,
    holding: f64,
    integral: f64,
    #[cfg(test)]
    margin: f32,
    #[cfg(test)]
    duty: f32,
    #[cfg(test)]
    pushback_deg: f64,
}

pub(super) fn effort_report(binary: Option<&str>) {
    effort::effort_report(binary);
}

enum Controller {
    Keel,
    WithoutVertical,
    Integral,
    Refloat(Oracle),
    RefloatLevel(super::Refloat),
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
        Some(binary) => Controller::Refloat(Oracle::new(binary, false)),
    };
    println!(
        "time_s,distance_m,speed_mps,pitch_deg,rider_deg,request_a,delivered_a,vertical_mps2,pads,atr_deg,torque_tilt_deg,ankle_nm,integral_a"
    );
    let result = run(trial, &mut controller, 1., road, |row| {
        let s = row.state;
        println!(
            "{:.3},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:?},{:.6},{:.6},{:.5},{:.6}",
            f64::from(row.tick) * DT,
            s.position().as_meters(),
            s.speed().as_meters_per_second(),
            s.deck().as_degrees(),
            s.rider().as_degrees(),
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
fn ankle(trial: Trial, p: Plant, body: PlantState, goal: f64) -> (f64, f64) {
    // The axle moves backward relative to a rider leaning into a launch.
    // Use the level-ground approximation to center-of-mass speed on all roads.
    let total_mass = p.total_mass().as_kilograms();
    let radius = p.board().radius().as_meters();
    let rider_rate = body.rider_rate().as_radians_per_second();
    let speed = match trial {
        Trial::Axle => body.speed().as_meters_per_second(),
        Trial::Ride => {
            body.speed().as_meters_per_second()
                + p.rider().lever_arm_kg_m() / total_mass * body.rider().cos() * rider_rate
        }
    };
    let accel = (1.5 * (goal - speed)).clamp(-1.3, 1.3);
    let mass = p.effective_translating_mass().as_kilograms();
    let arm = p.rider().lever_arm_kg_m();
    let torque = mass * accel * radius;
    let lean = (arm * accel + torque) / (arm * 9.81);
    let gain = arm * 9.81 / (1. + arm / (radius * mass));
    let holding = p.rider().stiffness().as_newton_meters_per_radian() * lean - torque;
    let effort = holding + gain * (1.25 * (lean - body.rider().as_radians()) - 0.2 * rider_rate);
    (effort.clamp(-32., 32.), holding)
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "Use the firmware's f32 sensor precision"
)]
fn capture(
    p: Plant,
    s: PlantState,
    loads: AppliedLoads,
    tick: u32,
    pads: Pads,
    config: SimConfig,
) -> (Frame, vesc_units::Ratio, Electrical) {
    let imu = p.observe(s, loads).unwrap();
    let rotor_rate = imu.rotor_rate().as_radians_per_second();
    let wheel =
        vesc_units::Speed::from_meters_per_second(rotor_rate as f32 * keel_core::ride::RADIUS);
    let motor_torque = loads.motor().as_newton_meters();
    let iq = motor_torque / KT;
    // Power-consistent terminal voltage for 58 V open circuit.
    let gyro = imu.gyro().as_radians_per_second();
    let (duty, volts) =
        electrical_telemetry(rotor_rate, iq, f64::from(config.supply.resistance_ohm()));
    let electrical = Electrical::parse(RawElectrical {
        volts: vesc_units::Voltage::from_volts(volts as f32),
        duty: duty as f32,
        motor_temp: vesc_units::Temperature::from_degrees_celsius(30.),
        fet_temp: vesc_units::Temperature::from_degrees_celsius(30.),
        traction: true,
        firmware_fault: false,
    })
    .expect("finite rolling fixture telemetry");
    let (protection, margin, _brake_margin) = config.limits.rolling_with_warn_for_ride(
        electrical,
        config.supply,
        wheel,
        keel_core::ride::BoardParams::pint(),
        config.warn_abs_duty,
    );
    let vertical = imu.up().as_meters_per_second_squared() * s.deck().cos()
        - imu.forward().as_meters_per_second_squared() * s.deck().sin()
        - 9.81;
    let frame = Frame {
        sample: Observation {
            speed: vesc_units::Speed::from_meters_per_second(
                wheel.as_meters_per_second() + keel_core::ride::RADIUS * gyro as f32,
            ),
            pitch: vesc_units::Angle::from_radians(s.deck().as_radians() as f32),
            rate: vesc_units::AngularVelocity::from_radians_per_second(gyro as f32),
            iq: vesc_units::Current::from_amps(iq as f32),
            dt: vesc_units::VescSeconds::from_seconds(DT as f32),
        },
        vertical: vesc_units::Acceleration::from_meters_per_second_squared(vertical as f32),
        roll: vesc_units::Angle::ZERO,
        acquired: SystemInstant::from_ticks(tick * 20),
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
    keel_request: vesc_units::Current,
) -> (f64, [f64; 3]) {
    match controller {
        Controller::RefloatLevel(c) => {
            let sample = frame.sample;
            let rate = f64::from(sample.rate.as_radians_per_second());
            let rotor =
                f64::from(sample.speed.as_meters_per_second() / keel_core::ride::RADIUS) - rate;
            let input = super::refloat::StepInput::try_new(
                f64::from(sample.pitch.as_radians()),
                rate,
                rotor * 15. * 60. / std::f64::consts::TAU,
                DT,
            )
            .expect("finite rolling sample");
            (c.step(input), [0.; 3])
        }
        Controller::Refloat(c) => {
            let [amps, atr, torque, integral] = c.current(frame.sample, electrical);
            (amps, [atr, torque, integral])
        }
        Controller::TrailFeel(c) => {
            let delayed_speed = f64::from(frame.sample.speed.as_meters_per_second());
            let measured_accel =
                previous_delayed_speed.map_or(0.0, |prev| (delayed_speed - prev) / DT);
            *previous_delayed_speed = Some(delayed_speed);
            let input = super::trail_feel::StepInput::try_new(
                f64::from(frame.sample.pitch.as_radians()),
                f64::from(frame.sample.rate.as_radians_per_second()),
                delayed_speed,
                f64::from(frame.sample.iq.as_amps()),
                measured_accel,
            )
            .expect("finite simulated Trail Feel inputs");
            let amps = c.step(input);
            (
                amps,
                [c.theta_load_deg(), c.feedforward_a(), c.integral_a()],
            )
        }
        Controller::Keel | Controller::WithoutVertical | Controller::Integral => (
            f64::from(keel_request.as_amps()),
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
    let plant = road.plant_for(sign, mass);
    let config = SimConfig::default_for(plant, max_abs_duty, warn_abs_duty);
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
        road.plant_for(sign, 177. * POUND),
        LIMITS.max_abs_duty,
        0.80,
    );
    run_configured::<2, 3>(trial, controller, sign, road, config, goal, emit)
}

fn advance_motor_current<const M: usize>(
    motor: &mut Drive<M>,
    request: f64,
    protection: Protection,
    t: f64,
    dt: TimeStep,
    lag: MotorLag,
) -> Result<f64, String> {
    let Protection::Available(limits) = protection else {
        return Err(format!("power unavailable at {t}s"));
    };
    let request_current = FiniteCurrent::try_new(Current::from_amps(request))
        .map_err(|err| format!("invalid motor request at {t}s: {err}"))?;
    let authority = CurrentAuthority::try_new(
        Current::from_amps(f64::from(limits.low())),
        Current::from_amps(f64::from(limits.high())),
    )
    .map_err(|err| format!("invalid current authority at {t}s: {err}"))?;
    Ok(motor
        .advance(request_current, authority, dt, lag)
        .mean()
        .as_amps())
}

fn rolling_pads(tick: u32, t: f64, lifting: bool) -> Pads {
    if tick < 80 {
        Pads::Released
    } else if lifting || (4.4..4.9).contains(&t) {
        Pads::One
    } else {
        Pads::Both
    }
}

fn run_configured<const S: usize, const M: usize>(
    trial: Trial,
    controller: &mut Controller,
    _sign: f64,
    road: Road,
    config: SimConfig,
    goal: impl Fn(f64) -> f64,
    emit: impl FnMut(Row),
) -> Result<Finish, String> {
    run_configured_with_pads::<S, M>(trial, controller, road, config, goal, rolling_pads, emit)
}

fn run_configured_with_pads<const S: usize, const M: usize>(
    trial: Trial,
    controller: &mut Controller,
    road: Road,
    config: SimConfig,
    goal: impl Fn(f64) -> f64,
    mut pads_at: impl FnMut(u32, f64, bool) -> Pads,
    mut emit: impl FnMut(Row),
) -> Result<Finish, String> {
    let plant = config.plant;
    let dt = TimeStep::try_new(Seconds::from_seconds(DT)).expect("valid rolling time step");
    let lag = MotorLag::try_new(Seconds::from_seconds(DT)).expect("valid rolling motor lag");
    let friction_limit = FrictionLimit::try_new(0.8).expect("valid rolling friction limit");
    let mut session = match controller {
        Controller::Integral => Rolling::with_mode(EquilibriumMode::Integral),
        _ => Rolling::default(),
    };

    let mut sensors = Sensor::<_, S>::default();
    let mut rider = Sensor::<_, 20>::default();
    let mut motor = Drive::<M>::default();
    let mut state = PlantState::at_rest();
    let mut previous_delayed_speed: Option<f64> = None;
    let mut loads = AppliedLoads::zero();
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
            .map_or_else(PlantState::at_rest, |r| r.value);
        // Keep asking for 3 m/s throughout the uphill/crest cruise.
        let goal = goal(t);
        let (ankle_nm, holding_nm) = ankle(trial, plant, body, goal);
        loads = loads
            .try_with_ankle(Torque::from_newton_meters(ankle_nm))
            .expect("finite rolling ankle torque");
        lifting |= !cruise && t > 11.5 && body.speed().abs().as_meters_per_second() < 0.1;
        let pads = pads_at(tick, t, lifting);
        let instant = capture(plant, state, loads, tick, pads, config);
        let Some(arrived) = sensors.sample(tick, Some(instant)) else {
            continue;
        };
        let (frame, margin, electrical) = arrived.value;
        // Withhold the vertical channel only from the controller. Keep the
        // physical road, telemetry and wheel-momentum correction intact.
        let input = controller_input::<S>(controller, frame, tick);
        let (request, modifiers) =
            match session.tick(input, SystemInstant::from_ticks(tick * 20), margin) {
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
                Decision::Stopped(Stop::Contact) if frame.pads == Pads::Released => {
                    return Ok(Finish::ContactAt(t));
                }
                other if t < 0.4 && !decision_stopped(other) => (0., [0.; 3]),
                other => return Err(format!("{other:?} at {t}s {state:?}")),
            };
        let iq = advance_motor_current(&mut motor, request, instant.0.protection, t, dt, lag)?;
        loads = loads
            .try_with_motor(Torque::from_newton_meters(iq * KT))
            .expect("finite rolling motor torque");
        emit(Row {
            tick,
            state,
            request,
            atr: modifiers[0],
            torque_tilt: modifiers[1],
            integral: modifiers[2],
            ankle: ankle_nm,
            holding: holding_nm,
            iq,
            vertical: frame.vertical.as_meters_per_second_squared(),
            pads: frame.pads,
            #[cfg(test)]
            margin: margin.as_ratio(),
            #[cfg(test)]
            duty: electrical.duty().abs(),
            #[cfg(test)]
            pushback_deg: f64::from(session.pushback_deg()),
        });
        if let Err(reason) = plant
            .evaluate(state, loads)
            .unwrap()
            .check_envelope(state, friction_limit)
        {
            return Err(format!("{reason:?} at {t}s {state:?}"));
        }
        state = plant.step(state, loads, dt).unwrap();
    }
    if cruise {
        Ok(Finish::Cruise)
    } else {
        Err(format!("no dismount: {state:?}"))
    }
}

fn controller_input<const S: usize>(controller: &Controller, frame: Frame, tick: u32) -> Frame {
    let mut input = if let Controller::WithoutVertical = controller {
        Frame {
            vertical: vesc_units::Acceleration::ZERO,
            ..frame
        }
    } else {
        frame
    };
    if S > 2 {
        input.acquired = SystemInstant::from_ticks(tick.saturating_sub(2) * 20);
    }
    input
}

pub(super) struct Oracle {
    child: std::process::Child,
    output: std::io::BufReader<std::process::ChildStdout>,
}

impl Oracle {
    pub(super) fn new(path: &str, symmetric_35: bool) -> Self {
        use std::process::{Command, Stdio};
        let mut command = Command::new(path);
        if symmetric_35 {
            command.arg("--symmetric-35");
        }
        let mut child = command
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .expect("launch pinned Refloat host adapter");
        let output = std::io::BufReader::new(child.stdout.take().unwrap());
        Self { child, output }
    }

    fn current(&mut self, s: Observation, e: Electrical) -> [f64; 4] {
        let rotor = s.speed.as_meters_per_second() / keel_core::ride::RADIUS
            - s.rate.as_radians_per_second();
        let erpm = rotor * 15. * 60. / core::f32::consts::TAU;
        self.exchange(
            f64::from(s.pitch.as_radians()),
            f64::from(s.rate.as_radians_per_second()),
            f64::from(erpm),
            f64::from(s.iq.as_amps()),
            f64::from(e.duty()),
            f64::from(e.volts()),
        )
    }

    pub(super) fn current_values(
        &mut self,
        pitch: f64,
        rate: f64,
        rotor: f64,
        iq: f64,
        duty: f64,
        volts: f64,
    ) -> [f64; 4] {
        let erpm = rotor * 15. * 60. / f64::from(core::f32::consts::TAU);
        self.exchange(pitch, rate, erpm, iq, duty, volts)
    }

    fn exchange(
        &mut self,
        pitch: f64,
        rate: f64,
        erpm: f64,
        iq: f64,
        duty: f64,
        volts: f64,
    ) -> [f64; 4] {
        use std::io::{BufRead, Write};
        writeln!(
            self.child.stdin.as_mut().unwrap(),
            "{pitch} {rate} {erpm} {iq} {duty} {volts}"
        )
        .expect("write pinned Refloat input");
        let mut line = String::new();
        self.output
            .read_line(&mut line)
            .expect("read pinned Refloat output");
        let mut words = line.split_whitespace();
        let values = std::array::from_fn(|_| {
            words
                .next()
                .expect("complete pinned Refloat output")
                .parse::<f64>()
                .expect("numeric pinned Refloat output")
        });
        assert!(words.next().is_none() && values.iter().all(|v| v.is_finite()));
        values
    }

    pub(super) fn finish(mut self) {
        drop(self.child.stdin.take());
        assert!(
            self.child
                .wait()
                .expect("wait for pinned Refloat")
                .success()
        );
    }
}
