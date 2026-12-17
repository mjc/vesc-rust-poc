use super::board_params::KT;
use super::observer::{SampleError, SlipState, ValidatedSample};
use super::*;
use vescpkg_rs_units::{Acceleration, Angle, AngularVelocity, Current, Speed, VescSeconds};

const WEIGHT: f32 = 177. * 0.453_592_37 * 9.81;
const EFFECTIVE_MASS: f32 = 177. * 0.453_592_37 + 0.06 / (0.1325 * 0.1325);

fn context(bounds: Bounds, assistance: f32, vertical: Acceleration, roll: Angle) -> ControlContext {
    ControlContext {
        vertical,
        bounds,
        contact: ContactInput::Active(Assistance::from_factor(assistance)),
        pushback: Angle::ZERO,
        roll,
    }
}

#[test]
fn posture_gain_parse_bounds_values_before_infallible_configuration() {
    assert!(PostureGain::parse(0.0).unwrap().deg_per_grade().abs() < f32::EPSILON);
    assert!((PostureGain::parse(30.0).unwrap().deg_per_grade() - 30.0).abs() < f32::EPSILON);
    assert_eq!(
        PostureGain::parse(-0.1),
        Err(BoardParamsError::PostureGainOutOfRange)
    );
    assert_eq!(
        PostureGain::parse(30.1),
        Err(BoardParamsError::PostureGainOutOfRange)
    );
    assert_eq!(
        PostureGain::parse(f32::NAN),
        Err(BoardParamsError::PostureGainOutOfRange)
    );
    assert!(
        (Ride::default()
            .with_posture_gain(PostureGain::parse(20.0).unwrap())
            .posture_gain()
            - 20.0)
            .abs()
            < f32::EPSILON
    );
}

#[test]
fn pitch_target_uses_nose_down_reference_including_pushback_and_posture() {
    let bounds = Bounds::try_symmetric(60.).unwrap();
    let mut ride = Ride::default();
    let sample = Observation {
        pitch: Angle::from_degrees(2.0),
        rate: AngularVelocity::ZERO,
        speed: Speed::from_meters_per_second(2.0),
        iq: Current::ZERO,
        dt: VescSeconds::from_seconds(0.002),
    };
    let mut ctx = context(bounds, 1.0, Acceleration::ZERO, Angle::ZERO);
    ctx.pushback = Angle::from_degrees(-0.5);
    ride.control(sample, ctx).unwrap();
    assert_eq!(ride.pitch_target(), Some(Angle::from_degrees(2.5)));
    assert_eq!(ride.cleared().pitch_target(), None);
}

#[test]
fn board_params_parse_pint_and_custom_profiles() {
    let pint = BoardParams::pint();
    assert_eq!(BoardParams::parse(pint.to_raw()), Ok(pint));
    let custom_raw = RawBoardParams {
        radius_m: 0.15,
        kt_nm_per_a: 0.72,
        mass_kg: 95.,
        pole_pairs: 15,
        ..pint.to_raw()
    };
    let custom = BoardParams::parse(custom_raw).expect("valid custom board params");
    assert_eq!(custom.to_raw(), custom_raw);
    assert_eq!(Ride::default().params(), pint);
}

#[test]
fn board_params_parse_rejects_out_of_range_fields() {
    let pint = BoardParams::pint();
    for (invalid, expected) in [
        (
            RawBoardParams {
                radius_m: f32::NAN,
                ..pint.to_raw()
            },
            BoardParamsError::RadiusOutOfRange,
        ),
        (
            RawBoardParams {
                radius_m: 0.,
                ..pint.to_raw()
            },
            BoardParamsError::RadiusOutOfRange,
        ),
        (
            RawBoardParams {
                radius_m: -0.1,
                ..pint.to_raw()
            },
            BoardParamsError::RadiusOutOfRange,
        ),
        (
            RawBoardParams {
                radius_m: 0.51,
                ..pint.to_raw()
            },
            BoardParamsError::RadiusOutOfRange,
        ),
        (
            RawBoardParams {
                kt_nm_per_a: f32::INFINITY,
                ..pint.to_raw()
            },
            BoardParamsError::TorqueConstantOutOfRange,
        ),
        (
            RawBoardParams {
                kt_nm_per_a: 0.,
                ..pint.to_raw()
            },
            BoardParamsError::TorqueConstantOutOfRange,
        ),
        (
            RawBoardParams {
                mass_kg: f32::NEG_INFINITY,
                ..pint.to_raw()
            },
            BoardParamsError::MassOutOfRange,
        ),
        (
            RawBoardParams {
                mass_kg: 24.,
                ..pint.to_raw()
            },
            BoardParamsError::MassOutOfRange,
        ),
        (
            RawBoardParams {
                wheel_inertia_kg_m2: 0.001,
                ..pint.to_raw()
            },
            BoardParamsError::WheelInertiaOutOfRange,
        ),
        (
            RawBoardParams {
                pole_pairs: 0,
                ..pint.to_raw()
            },
            BoardParamsError::PolePairsOutOfRange,
        ),
        (
            RawBoardParams {
                pole_pairs: 129,
                ..pint.to_raw()
            },
            BoardParamsError::PolePairsOutOfRange,
        ),
        (
            RawBoardParams {
                posture_gain_deg_per_grade: f32::NAN,
                ..pint.to_raw()
            },
            BoardParamsError::PostureGainOutOfRange,
        ),
        (
            RawBoardParams {
                posture_gain_deg_per_grade: 31.,
                ..pint.to_raw()
            },
            BoardParamsError::PostureGainOutOfRange,
        ),
    ] {
        assert_eq!(
            BoardParams::parse(invalid),
            Err(expected),
            "unexpected result for {invalid:?}"
        );
    }
}

#[test]
fn custom_board_parameters_converge_to_steady_climb_current() {
    let params = BoardParams::parse(RawBoardParams {
        radius_m: 0.15,
        kt_nm_per_a: 0.72,
        mass_kg: 95.,
        pole_pairs: 15,
        ..BoardParams::pint().to_raw()
    })
    .expect("valid board params");
    let mut ride = Ride::with_params(params);
    let bounds = Bounds::try_symmetric(60.).unwrap();
    let expected = params.weight() * 0.05 * params.radius_m() / params.kt_nm_per_a();
    let mut current = 0.;
    for _ in 0..2000 {
        current = ride
            .update(
                Observation {
                    pitch: Angle::ZERO,
                    rate: AngularVelocity::ZERO,
                    speed: Speed::from_meters_per_second(3.),
                    iq: Current::from_amps(expected),
                    dt: VescSeconds::from_seconds(0.002),
                },
                Acceleration::ZERO,
                bounds,
            )
            .unwrap()
            .as_amps();
    }
    assert!(
        (current - expected).abs() < 0.05,
        "expected {expected} A, got {current} A"
    );
    assert!((ride.estimated_grade() - 0.05).abs() < 0.001);
    assert!(
        (params.heel_lift_mps() - 200. * core::f32::consts::TAU * 0.15 / 900.).abs() < f32::EPSILON
    );
}

#[test]
fn vertical_impulse_adds_support_only_while_rolling_and_resets_on_dropout() {
    for speed in [0., 7.] {
        let mut level = Ride::default();
        let mut rise = Ride::default();
        let bounds = Bounds::try_symmetric(60.).unwrap();
        let mut s = Observation {
            speed: Speed::from_meters_per_second(speed),
            pitch: Angle::ZERO,
            rate: AngularVelocity::ZERO,
            iq: Current::ZERO,
            dt: VescSeconds::from_seconds(0.002),
        };
        for _ in 0..30 {
            level.update(s, Acceleration::ZERO, bounds).unwrap();
            rise.update(s, Acceleration::ZERO, bounds).unwrap();
            s.pitch = Angle::from_radians(0.003);
        }
        let base = level
            .update(s, Acceleration::ZERO, bounds)
            .unwrap()
            .as_amps();
        let loaded = rise
            .update(s, Acceleration::from_meters_per_second_squared(3.), bounds)
            .unwrap()
            .as_amps();
        if speed > 0. {
            // Proactive vertical acceleration support acts even when attitude feedback is modest,
            // while staying within the reserved actuator headroom.
            assert!(loaded > base + 0.1 && rise.equilibrium_amps() > 0.1);
            assert!(rise.equilibrium_amps() <= 0.70 * bounds.high());
        } else {
            assert_eq!(base.to_bits(), loaded.to_bits());
        }
        assert!(
            rise.update(
                s,
                Acceleration::from_meters_per_second_squared(f32::NAN),
                bounds
            )
            .is_none()
        );
        assert!(
            rise.update(s, Acceleration::ZERO, bounds)
                .unwrap()
                .as_amps()
                .abs()
                < f32::EPSILON
        );
        assert!(rise.equilibrium_amps().abs() < f32::EPSILON);
    }
}

#[test]
fn physical_equilibrium_holds_steady_climb_with_level_deck_and_releases_at_crest() {
    let mut ride = Ride::default();
    let bounds = Bounds::try_symmetric(60.).unwrap();
    let grade = 0.05_f32;
    let climb_amps = WEIGHT * grade * RADIUS / KT;

    // Climb at steady 3 m/s with a completely level deck (pitch = 0, rate = 0).
    let mut iq = 0_f32;
    for _ in 0..1500 {
        let s = Observation {
            pitch: Angle::ZERO,
            rate: AngularVelocity::ZERO,
            speed: Speed::from_meters_per_second(3.),
            iq: Current::from_amps(climb_amps),
            dt: VescSeconds::from_seconds(0.002),
        };
        iq = ride
            .update(s, Acceleration::ZERO, bounds)
            .unwrap()
            .as_amps();
    }
    assert!(
        (iq - climb_amps).abs() < 0.05,
        "expected equilibrium {climb_amps} A at level deck, got {iq} A"
    );
    assert!((ride.estimated_grade() - grade).abs() < 0.001);

    // Crest onto flat ground: motor torque accelerates wheel forward (dv/dt = F/M_eff),
    // so wheel impulse immediately drops to zero and equilibrium releases cleanly.
    let mut speed = 3_f32;
    for _ in 0..600 {
        let accel = (KT / RADIUS) * iq / EFFECTIVE_MASS;
        speed += accel * 0.002;
        let s = Observation {
            pitch: Angle::ZERO,
            rate: AngularVelocity::ZERO,
            speed: Speed::from_meters_per_second(speed),
            iq: Current::from_amps(iq),
            dt: VescSeconds::from_seconds(0.002),
        };
        iq = ride
            .update(s, Acceleration::ZERO, bounds)
            .unwrap()
            .as_amps();
    }
    assert!(
        iq.abs() < 0.25 && ride.equilibrium_amps().abs() < 0.25,
        "expected equilibrium to release on crest, got iq={iq} eq={}",
        ride.equilibrium_amps()
    );
}

#[test]
fn vertical_dc_bias_does_not_create_steady_state_equilibrium_offset() {
    let mut ride = Ride::default();
    let bounds = Bounds::try_symmetric(60.).unwrap();
    let mut iq = 0_f32;
    for _ in 0..8000 {
        let s = Observation {
            pitch: Angle::ZERO,
            rate: AngularVelocity::ZERO,
            speed: Speed::from_meters_per_second(3.),
            iq: Current::ZERO,
            dt: VescSeconds::from_seconds(0.002),
        };
        iq = ride
            .update(
                s,
                Acceleration::from_meters_per_second_squared(0.25),
                bounds,
            )
            .unwrap()
            .as_amps();
    }
    assert!(
        iq.abs() < 0.05,
        "DC vertical bias should wash out cleanly, got {iq} A"
    );
}

#[test]
fn independent_posture_gain_shifts_reference_without_fighting_equilibrium() {
    let mut level = Ride::default();
    let mut pitched = Ride::default().with_posture_gain(PostureGain::parse(20.0).unwrap());
    let bounds = Bounds::try_symmetric(60.).unwrap();
    let climb_amps = WEIGHT * 0.05 * RADIUS / KT;
    for _ in 0..1500 {
        let s = Observation {
            pitch: Angle::ZERO,
            rate: AngularVelocity::ZERO,
            speed: Speed::from_meters_per_second(3.),
            iq: Current::from_amps(climb_amps),
            dt: VescSeconds::from_seconds(0.002),
        };
        level.update(s, Acceleration::ZERO, bounds).unwrap();
        pitched.update(s, Acceleration::ZERO, bounds).unwrap();
    }
    // On a 5% grade, 20 deg/grade requests 1.0 deg nose-up (-1.0 deg in nose-down positive),
    // so at pitch = 0 the deck pitches nose-up (lower positive drive current than level).
    let level_out = level
        .update(
            Observation {
                pitch: Angle::ZERO,
                rate: AngularVelocity::ZERO,
                speed: Speed::from_meters_per_second(3.),
                iq: Current::from_amps(climb_amps),
                dt: VescSeconds::from_seconds(0.002),
            },
            Acceleration::ZERO,
            bounds,
        )
        .unwrap()
        .as_amps();
    let pitched_at_target = pitched
        .update(
            Observation {
                pitch: Angle::from_degrees(-1.0),
                rate: AngularVelocity::ZERO,
                speed: Speed::from_meters_per_second(3.),
                iq: Current::from_amps(climb_amps),
                dt: VescSeconds::from_seconds(0.002),
            },
            Acceleration::ZERO,
            bounds,
        )
        .unwrap()
        .as_amps();
    // Run a few ticks so the 25 Hz EMA settles to the new pitch reference.
    let mut settled = pitched_at_target;
    for _ in 0..40 {
        settled = pitched
            .update(
                Observation {
                    pitch: Angle::from_degrees(-1.0),
                    rate: AngularVelocity::ZERO,
                    speed: Speed::from_meters_per_second(3.),
                    iq: Current::from_amps(climb_amps),
                    dt: VescSeconds::from_seconds(0.002),
                },
                Acceleration::ZERO,
                bounds,
            )
            .unwrap()
            .as_amps();
    }
    assert!(
        (settled - level_out).abs() < 0.25,
        "at its 1 deg nose-up target, pitched equilibrium should match level climb current: {settled} vs {level_out}"
    );
}

#[test]
fn physical_equilibrium_converges_for_mismatched_rider_masses_without_flat_windup() {
    let bounds = Bounds::try_symmetric(60.).unwrap();
    for true_mass_kg in [55.0_f32, 85.0, 115.0] {
        let mut ride = Ride::default();
        let grade = 0.05_f32;
        let climb_amps = true_mass_kg * 9.81 * grade * RADIUS / KT;
        let mut iq = 0.0_f32;
        for _ in 0..2000 {
            let s = Observation {
                pitch: Angle::ZERO,
                rate: AngularVelocity::ZERO,
                speed: Speed::from_meters_per_second(3.),
                iq: Current::from_amps(climb_amps),
                dt: VescSeconds::from_seconds(0.002),
            };
            iq = ride
                .update(s, Acceleration::ZERO, bounds)
                .unwrap()
                .as_amps();
        }
        assert!(
            (iq - climb_amps).abs() < 0.05,
            "mass={true_mass_kg}: expected {climb_amps} A, got {iq} A"
        );
    }
}

#[test]
fn integral_baseline_holds_level_climb_but_persists_at_crest_without_pitch_error() {
    let mut integral = Ride::new(EquilibriumMode::Integral);
    let bounds = Bounds::try_symmetric(60.).unwrap();
    // Accumulate uphill integral from sustained nose-down pitch error.
    for _ in 0..1000 {
        let s = Observation {
            pitch: Angle::from_radians(0.02),
            rate: AngularVelocity::ZERO,
            speed: Speed::from_meters_per_second(3.),
            iq: Current::from_amps(8.3),
            dt: VescSeconds::from_seconds(0.002),
        };
        integral.update(s, Acceleration::ZERO, bounds).unwrap();
    }
    let held = integral.equilibrium_amps();
    assert!(held > 5.0, "expected accumulated integral, got {held}");
    // At a crest with pitch = 0 and accelerating wheel, conventional integral stays stuck.
    let mut speed = 3.0_f32;
    for _ in 0..300 {
        speed += 0.5 * 0.002;
        let s = Observation {
            pitch: Angle::ZERO,
            rate: AngularVelocity::ZERO,
            speed: Speed::from_meters_per_second(speed),
            iq: Current::from_amps(held),
            dt: VescSeconds::from_seconds(0.002),
        };
        integral.update(s, Acceleration::ZERO, bounds).unwrap();
    }
    assert!(
        (integral.equilibrium_amps() - held).abs() < 1e-4,
        "conventional integral cannot unwind at zero pitch error"
    );
}

#[test]
fn wheelslip_spike_does_not_drive_equilibrium_negative() {
    let mut ride = Ride::default();
    let bounds = Bounds::try_symmetric(60.).unwrap();
    let climb_amps = WEIGHT * 0.05 * RADIUS / KT;
    for _ in 0..1000 {
        let s = Observation {
            pitch: Angle::ZERO,
            rate: AngularVelocity::ZERO,
            speed: Speed::from_meters_per_second(3.),
            iq: Current::from_amps(climb_amps),
            dt: VescSeconds::from_seconds(0.002),
        };
        ride.update(s, Acceleration::ZERO, bounds).unwrap();
    }
    let before = ride.equilibrium_amps();
    // Sudden free-spin wheel slip (+20 m/s^2 for 40 ms)
    let mut speed = 3.0_f32;
    for _ in 0..20 {
        speed += 20.0 * 0.002;
        let s = Observation {
            pitch: Angle::ZERO,
            rate: AngularVelocity::ZERO,
            speed: Speed::from_meters_per_second(speed),
            iq: Current::from_amps(climb_amps),
            dt: VescSeconds::from_seconds(0.002),
        };
        ride.update(s, Acceleration::ZERO, bounds).unwrap();
    }
    assert!(ride.slip_active());
    assert!((ride.equilibrium_amps() - before).abs() < 1e-4);

    for _ in 0..25 {
        let s = Observation {
            pitch: Angle::ZERO,
            rate: AngularVelocity::ZERO,
            speed: Speed::from_meters_per_second(speed),
            iq: Current::from_amps(climb_amps),
            dt: VescSeconds::from_seconds(0.002),
        };
        ride.update(s, Acceleration::ZERO, bounds).unwrap();
    }
    assert!(!ride.slip_active());
    assert!((ride.equilibrium_amps() - before).abs() < 0.5);
}

#[test]
fn slip_recovery_requires_unloading_and_preserves_pushback() {
    let bounds = Bounds::try_symmetric(60.0).unwrap();
    let climb_amps = WEIGHT * 0.05 * RADIUS / KT;
    let sample = |pitch: f32, rate: f32, speed: f32| Observation {
        pitch: Angle::from_degrees(pitch),
        rate: AngularVelocity::from_radians_per_second(rate),
        speed: Speed::from_meters_per_second(speed),
        iq: Current::from_amps(climb_amps),
        dt: VescSeconds::from_seconds(0.002),
    };

    let mut ride = Ride::default();
    for _ in 0..1000 {
        ride.update(sample(0.0, 0.0, 3.0), Acceleration::ZERO, bounds)
            .unwrap();
    }
    for _ in 0..50 {
        ride.update(sample(0.0, 0.1, 3.0), Acceleration::ZERO, bounds)
            .unwrap();
    }
    let baseline = ride.attitude_amps();
    let equilibrium_before = ride.equilibrium_amps();
    ride.update(sample(0.0, 0.1, 3.04), Acceleration::ZERO, bounds)
        .unwrap();
    assert!(ride.slip_active());
    assert!((ride.equilibrium.recovery_weight() - 1.0).abs() < f32::EPSILON);
    assert!((ride.attitude_amps() - baseline).abs() < 1e-4);
    assert!((ride.equilibrium_amps() - equilibrium_before).abs() < 1e-4);

    for _ in 0..25 {
        ride.update(sample(0.0, 0.1, 3.04), Acceleration::ZERO, bounds)
            .unwrap();
    }
    assert!(!ride.slip_active());
    assert!((ride.equilibrium.recovery_weight() - 1.0).abs() < f32::EPSILON);

    let mut unloading = Ride::default();
    for _ in 0..1000 {
        unloading
            .update(sample(0.0, 0.0, 3.0), Acceleration::ZERO, bounds)
            .unwrap();
    }
    for _ in 0..50 {
        unloading
            .update(sample(0.0, 0.1, 3.0), Acceleration::ZERO, bounds)
            .unwrap();
    }
    let mut control = context(bounds, 1.0, Acceleration::ZERO, Angle::ZERO);
    control.pushback = Angle::from_degrees(0.5);
    unloading.control(sample(1.0, 0.1, 3.0), control).unwrap();
    let full_stiffness = unloading.attitude_amps();
    unloading
        .control(
            sample(1.0, 0.1, 3.04),
            ControlContext {
                vertical: Acceleration::from_meters_per_second_squared(-9.81),
                ..control
            },
        )
        .unwrap();
    let reduced_stiffness = unloading.attitude_amps();
    assert!(unloading.slip_active());
    assert!(unloading.equilibrium.recovery_weight().abs() < f32::EPSILON);
    assert_eq!(unloading.equilibrium_current(), Current::ZERO);
    let torque_scale = unloading.params().attitude_torque_scale();
    let base_rate_current =
        0.6 * AngularVelocity::from_radians_per_second(0.1).as_degrees_per_second();
    assert!((full_stiffness - (30.0 + base_rate_current) * torque_scale).abs() < 0.1);
    assert!((reduced_stiffness - (15.0 + 2.0 * base_rate_current) * torque_scale).abs() < 0.1);

    for _ in 0..25 {
        unloading
            .update(sample(1.0, 0.1, 3.04), Acceleration::ZERO, bounds)
            .unwrap();
    }
    assert!(!unloading.slip_active());
    let after_reacquisition = unloading.attitude_amps();
    for _ in 0..150 {
        unloading
            .update(sample(1.0, 0.1, 3.04), Acceleration::ZERO, bounds)
            .unwrap();
    }
    let blended_back = unloading.attitude_amps();
    assert!(blended_back > after_reacquisition);
    assert!(blended_back < full_stiffness);
}

#[test]
fn physical_equilibrium_is_continuous_across_assistance_sweep_in_both_directions() {
    let bounds = Bounds::try_symmetric(60.).unwrap();
    for direction in [-1., 1.] {
        let mut ride = Ride::default();
        let s = Observation {
            pitch: Angle::ZERO,
            rate: AngularVelocity::ZERO,
            speed: Speed::from_meters_per_second(direction * 3.),
            iq: Current::from_amps(6.),
            dt: VescSeconds::from_seconds(0.002),
        };
        for _ in 0..1000 {
            ride.update(s, Acceleration::ZERO, bounds).unwrap();
        }
        let levels = [1., 0.75, 0.5, 0.25, 0.1, 0.01, 0., 0.01, 0.5, 1.];
        let mut previous: Option<f32> = None;
        for assistance in levels {
            ride.control(
                s,
                context(bounds, assistance, Acceleration::ZERO, Angle::ZERO),
            )
            .unwrap();
            let equilibrium = ride.equilibrium_amps();
            if let Some(before) = previous {
                assert!(
                    (equilibrium - before).abs() < 0.05,
                    "assistance {assistance}: {before} -> {equilibrium}"
                );
            }
            previous = Some(equilibrium);
        }
    }
}

fn transient_sample(pitch: f32, speed: f32) -> Observation {
    transient_observation(pitch, 0.0, speed, 6.0)
}

fn transient_observation(pitch: f32, rate_rad_s: f32, speed: f32, iq: f32) -> Observation {
    Observation {
        pitch: Angle::from_degrees(pitch),
        rate: AngularVelocity::from_radians_per_second(rate_rad_s),
        speed: Speed::from_meters_per_second(speed),
        iq: Current::from_amps(iq),
        dt: VescSeconds::from_seconds(0.002),
    }
}

fn warmed_physical_ride(bounds: Bounds) -> Ride {
    let mut ride = Ride::default();
    for _ in 0..100 {
        ride.update(transient_sample(0.0, 4.0), Acceleration::ZERO, bounds)
            .unwrap();
    }
    ride
}

fn transient_directional_components(
    bounds: Bounds,
    direction: f32,
    speed_mps: f32,
    current_direction: f32,
) -> (f32, f32) {
    let mut ordinary = Ride::default();
    let steady = transient_observation(
        0.0,
        0.0,
        direction * speed_mps,
        direction * current_direction,
    );
    for _ in 0..400 {
        ordinary.update(steady, Acceleration::ZERO, bounds).unwrap();
    }
    let mut candidate = ordinary.with_transient_support();
    let moving = transient_observation(
        direction,
        direction * 0.2,
        direction * speed_mps,
        direction * current_direction,
    );
    candidate
        .control(
            moving,
            context(bounds, 1.0, Acceleration::ZERO, Angle::ZERO),
        )
        .unwrap();
    (candidate.attitude_amps(), candidate.equilibrium_amps())
}

#[test]
fn transient_support_is_opt_in_and_preserves_pushback_with_conditional_rate_response() {
    let bounds = Bounds::try_symmetric(60.0).unwrap();
    let warmed = warmed_physical_ride(bounds);
    let mut candidate = warmed.with_transient_support();
    let mut default_copy = warmed;
    let rolling = transient_sample(1.0, 4.0);
    let active_context = context(bounds, 1.0, Acceleration::ZERO, Angle::ZERO);
    let default_output = default_copy.control(rolling, active_context).unwrap();
    let assisted_output = candidate.control(rolling, active_context).unwrap();

    assert!(candidate.equilibrium_amps() > default_copy.equilibrium_amps());
    assert!(candidate.attitude_amps() < default_copy.attitude_amps());
    assert!(assisted_output.abs().as_amps() <= bounds.high());
    assert!(default_output.is_finite());

    let mut no_pushback = warmed.with_transient_support();
    let mut with_pushback = warmed.with_transient_support();
    no_pushback.control(rolling, active_context).unwrap();
    let mut pushed_context = active_context;
    pushed_context.pushback = Angle::from_degrees(0.5);
    with_pushback.control(rolling, pushed_context).unwrap();
    let observed_delta = with_pushback.attitude_amps() - no_pushback.attitude_amps();
    let expected_delta =
        attitude::PROPORTIONAL_AMPS_PER_DEG * 0.5 * warmed.params().attitude_torque_scale();
    assert!((observed_delta - expected_delta).abs() < 0.1);

    let mut ordinary_rate = warmed;
    let mut assisted_rate = warmed.with_transient_support();
    let rate_sample = transient_observation(1.0, 0.2, 4.0, 6.0);
    ordinary_rate.control(rate_sample, active_context).unwrap();
    assisted_rate.control(rate_sample, active_context).unwrap();
    let rate_response_delta = assisted_rate.attitude_amps() - ordinary_rate.attitude_amps();
    let pitch_response_delta = candidate.attitude_amps() - default_copy.attitude_amps();
    let drive_share = (ordinary_rate.equilibrium_amps() / 2.0).clamp(0.0, 1.0) * 0.5;
    let limited_rate_current = attitude::RATE_AMPS_PER_DEG_PER_S
        * rate_sample.rate.as_degrees_per_second()
        * warmed.params().attitude_torque_scale();
    let expected_rate_delta =
        (0.45 / attitude::RATE_AMPS_PER_DEG_PER_S - 1.0) * limited_rate_current * drive_share;
    assert!((rate_response_delta - pitch_response_delta - expected_rate_delta).abs() < 0.1);
}

#[test]
fn transient_support_mirrors_drive_and_braking_loads_in_both_directions() {
    let bounds = Bounds::try_symmetric(60.0).unwrap();
    for (speed, current_direction) in [(4.0, 6.0), (5.0, -10.0)] {
        let forward = transient_directional_components(bounds, 1.0, speed, current_direction);
        let reverse = transient_directional_components(bounds, -1.0, speed, current_direction);
        assert!((forward.0 + reverse.0).abs() < 0.15);
        assert!((forward.1 + reverse.1).abs() < 0.15);
    }
}

#[test]
fn transient_support_is_inactive_when_stationary_disabled_or_integral() {
    let bounds = Bounds::try_symmetric(60.0).unwrap();
    let warmed = warmed_physical_ride(bounds);
    let rolling = transient_sample(1.0, 3.0);

    let mut disabled = warmed.with_transient_support();
    let mut disabled_reference = warmed;
    let no_assistance = context(bounds, 0.0, Acceleration::ZERO, Angle::ZERO);
    assert_eq!(
        disabled.control(rolling, no_assistance),
        disabled_reference.control(rolling, no_assistance)
    );
    assert_eq!(
        disabled.equilibrium_current(),
        disabled_reference.equilibrium_current()
    );
    assert_eq!(
        disabled.attitude_current(),
        disabled_reference.attitude_current()
    );

    let mut stationary = warmed.with_transient_support();
    let mut stationary_reference = warmed;
    let still = transient_sample(1.0, 0.0);
    let active_context = context(bounds, 1.0, Acceleration::ZERO, Angle::ZERO);
    assert_eq!(
        stationary.control(still, active_context),
        stationary_reference.control(still, active_context)
    );

    let mut slow_candidate = Ride::default().with_transient_support();
    let mut slow_reference = Ride::default();
    let slow = transient_sample(1.0, 2.9);
    assert_eq!(
        slow_candidate.control(slow, active_context),
        slow_reference.control(slow, active_context)
    );

    let mut unloaded_load = Ride::default();
    let mut unloaded_candidate = Ride::default().with_transient_support();
    let no_load = transient_observation(1.0, 0.2, 4.0, 0.0);
    for _ in 0..100 {
        unloaded_load
            .update(
                transient_observation(0.0, 0.0, 4.0, 0.0),
                Acceleration::ZERO,
                bounds,
            )
            .unwrap();
        unloaded_candidate
            .update(
                transient_observation(0.0, 0.0, 4.0, 0.0),
                Acceleration::ZERO,
                bounds,
            )
            .unwrap();
    }
    assert_eq!(
        unloaded_candidate.control(no_load, active_context),
        unloaded_load.control(no_load, active_context)
    );

    let mut integral = Ride::new(EquilibriumMode::Integral).with_transient_support();
    assert!(!integral.has_transient_support());
    let mut integral_reference = Ride::new(EquilibriumMode::Integral);
    for _ in 0..20 {
        assert_eq!(
            integral.control(rolling, active_context),
            integral_reference.control(rolling, active_context)
        );
        assert_eq!(
            integral.attitude_current(),
            integral_reference.attitude_current()
        );
        assert_eq!(
            integral.equilibrium_current(),
            integral_reference.equilibrium_current()
        );
    }
}

#[test]
fn transient_support_respects_unloading_and_resets_after_release_and_clear() {
    let bounds = Bounds::try_symmetric(60.0).unwrap();
    let warmed = warmed_physical_ride(bounds);
    let rolling = transient_sample(1.0, 3.0);
    let active_context = context(bounds, 1.0, Acceleration::ZERO, Angle::ZERO);
    let unloaded_context = context(
        bounds,
        1.0,
        Acceleration::from_meters_per_second_squared(-9.81),
        Angle::ZERO,
    );

    let mut unloading_candidate = warmed.with_transient_support();
    let mut unloading_reference = warmed;
    assert_eq!(
        unloading_candidate.control(rolling, unloaded_context),
        unloading_reference.control(rolling, unloaded_context)
    );
    assert_eq!(
        unloading_candidate.attitude_current(),
        unloading_reference.attitude_current()
    );
    assert_eq!(
        unloading_candidate.equilibrium_current(),
        unloading_reference.equilibrium_current()
    );

    let mut slipping_candidate = warmed.with_transient_support();
    let mut slipping_reference = warmed;
    let slipping_sample = transient_sample(1.0, 4.2);
    assert_eq!(
        slipping_candidate.control(slipping_sample, active_context),
        slipping_reference.control(slipping_sample, active_context)
    );
    assert!(
        slipping_candidate
            .transient_support()
            .unwrap()
            .brake_unloading()
            .abs()
            < 1e-6
    );

    let mut confirmed_unloaded = warmed.with_transient_support();
    confirmed_unloaded
        .control(
            slipping_sample,
            context(
                bounds,
                1.0,
                Acceleration::from_meters_per_second_squared(-7.0),
                Angle::ZERO,
            ),
        )
        .unwrap();
    assert!(
        (confirmed_unloaded
            .transient_support()
            .unwrap()
            .brake_unloading()
            - 1.0)
            .abs()
            < 1e-6
    );

    let mut candidate = warmed.with_transient_support();
    candidate.control(rolling, active_context).unwrap();
    let mut released = candidate;
    let mut released_reference = candidate;
    released_reference.reset_transient_support();
    let released_context = ControlContext {
        contact: ContactInput::Released,
        ..active_context
    };
    released.control(rolling, released_context).unwrap();
    released_reference
        .control(rolling, released_context)
        .unwrap();
    for _ in 0..20 {
        assert_eq!(
            released.control(rolling, active_context),
            released_reference.control(rolling, active_context)
        );
    }

    let mut cleared = candidate.cleared();
    let mut fresh = Ride::default().with_transient_support();
    for _ in 0..20 {
        assert_eq!(
            cleared.control(rolling, active_context),
            fresh.control(rolling, active_context)
        );
        assert_eq!(cleared.equilibrium_current(), fresh.equilibrium_current());
        assert_eq!(cleared.attitude_current(), fresh.attitude_current());
    }
}

#[test]
fn transient_support_disturbance_and_speed_histories_decay() {
    let bounds = Bounds::try_symmetric(60.0).unwrap();
    let mut drive = warmed_physical_ride(bounds).with_transient_support();
    let active = context(bounds, 1.0, Acceleration::ZERO, Angle::ZERO);
    drive
        .control(
            transient_sample(0.0, 4.0),
            context(
                bounds,
                1.0,
                Acceleration::from_meters_per_second_squared(0.5),
                Angle::ZERO,
            ),
        )
        .unwrap();
    let initial = drive.transient_support().unwrap();
    assert!(initial.drive_disturbance() > 0.99);
    for _ in 0..2500 {
        drive.control(transient_sample(0.0, 4.0), active).unwrap();
    }
    let decayed = drive.transient_support().unwrap();
    assert!(decayed.drive_disturbance() < 0.01);

    // Forward drive history suppresses brake damping on a transient dip right after driving
    // and decays back down once load settles.
    let mut after_drive = Ride::default();
    let strong_drive = transient_observation(0.0, 0.0, 4.5, 14.0);
    for _ in 0..400 {
        after_drive
            .update(strong_drive, Acceleration::ZERO, bounds)
            .unwrap();
    }
    let mut after_drive = after_drive.with_transient_support();
    after_drive.control(strong_drive, active).unwrap();
    assert!(after_drive.transient_support().unwrap().drive_history() > 0.99);
    let settled_drive = transient_observation(0.0, 0.0, 4.5, 0.0);
    for _ in 0..3500 {
        after_drive.control(settled_drive, active).unwrap();
    }
    assert!(after_drive.transient_support().unwrap().drive_history() < 0.05);

    let mut braking = Ride::default();
    let opposing = transient_observation(0.0, 0.0, 5.0, -12.0);
    for _ in 0..400 {
        braking
            .update(opposing, Acceleration::ZERO, bounds)
            .unwrap();
    }
    let mut braking = braking.with_transient_support();
    braking.control(opposing, active).unwrap();
    let opposing_state = braking.transient_support().unwrap();
    assert!(opposing_state.brake_damping() > 0.99);
    assert!(opposing_state.drive_disturbance() > 0.99);
    // Strong forward recovery current releases the brake-damping hold even while pitch is nonzero.
    let mut forward_catch = braking;
    let strong_forward = transient_observation(5.0, 0.0, 5.0, 35.0);
    for _ in 0..800 {
        forward_catch.control(strong_forward, active).unwrap();
    }
    assert!(forward_catch.transient_support().unwrap().brake_damping() < 0.05);
    let settled = transient_observation(0.0, 0.0, 5.0, 0.0);
    for _ in 0..2500 {
        braking.control(settled, active).unwrap();
    }
    assert!(braking.transient_support().unwrap().brake_damping() < 0.05);
}

#[test]
fn transient_brake_load_correction_and_backoff_anti_windup_are_directional_and_bounded() {
    let correction = super::transient::brake_load_correction;
    let vertical_down = Acceleration::from_meters_per_second_squared(-2.0);
    let vertical_up = Acceleration::from_meters_per_second_squared(2.0);

    // Below sustained braking deadzone, torque tilt and crest feedforward stay zero while positive
    // uphill equilibrium cancellation scales smoothly with braking current and vanishes during
    // forward acceleration.
    assert!(
        (correction(10.0, Current::from_amps(-2.0), vertical_down, 1.0) + 5.0).abs() < f32::EPSILON
    );
    assert!(
        (correction(10.0, Current::from_amps(-2.0), vertical_down, -1.0) - 5.0).abs()
            < f32::EPSILON
    );
    assert!(
        (correction(10.0, Current::from_amps(-4.0), vertical_down, 1.0) + 10.0).abs()
            < f32::EPSILON
    );
    assert!(correction(10.0, Current::from_amps(10.0), vertical_down, 1.0).abs() < f32::EPSILON);
    // Negative (downhill) equilibrium is never canceled.
    assert!(correction(-10.0, Current::from_amps(-4.0), vertical_up, 1.0).abs() < f32::EPSILON);
    // Sustained braking adds directional torque tilt plus negative-vertical crest feedforward,
    // bounded to the assistance ceiling.
    let forward = correction(0.0, Current::from_amps(-14.0), vertical_down, 1.0);
    let reverse = correction(0.0, Current::from_amps(-14.0), vertical_down, -1.0);
    assert!((forward + 42.0).abs() < 0.01);
    assert!((forward + reverse).abs() < 0.01);
    let saturated = correction(
        40.0,
        Current::from_amps(-40.0),
        Acceleration::from_meters_per_second_squared(-10.0),
        1.0,
    );
    assert!((saturated + 55.0).abs() < f32::EPSILON);

    let backoff = super::transient::backoff_filter_base;
    // Inactive anti-windup leaves the filter state untouched.
    assert_eq!(
        backoff(
            Current::from_amps(-60.0),
            Current::from_amps(30.0),
            Current::from_amps(-35.0),
            false,
        ),
        Current::from_amps(-60.0)
    );
    // Backing off while saturated clamps the filter base to measured current plus margin.
    assert_eq!(
        backoff(
            Current::from_amps(-60.0),
            Current::from_amps(30.0),
            Current::from_amps(-35.0),
            true,
        ),
        Current::from_amps(-36.5)
    );
    // Ramping further into saturation is never clamped.
    assert_eq!(
        backoff(
            Current::from_amps(-40.0),
            Current::from_amps(-60.0),
            Current::from_amps(-35.0),
            true,
        ),
        Current::from_amps(-40.0)
    );
}

#[test]
fn vertical_impulse_and_wheelslip_do_not_corrupt_load_or_bias() {
    let mut ride = Ride::default();
    let bounds = Bounds::try_symmetric(60.).unwrap();
    let sample = |speed, iq| Observation {
        pitch: Angle::ZERO,
        rate: AngularVelocity::ZERO,
        speed: Speed::from_meters_per_second(speed),
        iq: Current::from_amps(iq),
        dt: VescSeconds::from_seconds(0.002),
    };
    for _ in 0..1000 {
        ride.update(sample(3., 5.), Acceleration::ZERO, bounds)
            .unwrap();
    }
    let bias = ride.vertical_bias_mps2();
    ride.update(
        sample(3., 5.),
        Acceleration::from_meters_per_second_squared(30.),
        bounds,
    )
    .unwrap();
    assert_eq!(ride.vertical_bias_mps2().to_bits(), bias.to_bits());
    let load = ride.estimated_load_n();
    ride.update(sample(3.1, 5.), Acceleration::ZERO, bounds)
        .unwrap();
    assert_eq!(ride.estimated_load_n().to_bits(), load.to_bits());
    assert!(ride.slip_active());
    for i in 1..=25 {
        ride.update(sample(3.1, 5.), Acceleration::ZERO, bounds)
            .unwrap();
        assert_eq!(
            ride.estimated_load_n().to_bits(),
            load.to_bits(),
            "load changed during reacquisition interval {i}"
        );
    }
    assert!(!ride.slip_active());
}

#[test]
fn sustained_carve_gates_vertical_prediction_and_prevents_bias_rebound() {
    let mut ride = Ride::default();
    let bounds = Bounds::try_symmetric(60.).unwrap();
    let s = Observation {
        pitch: Angle::ZERO,
        rate: AngularVelocity::ZERO,
        speed: Speed::from_meters_per_second(3.),
        iq: Current::ZERO,
        dt: VescSeconds::from_seconds(0.002),
    };
    for i in 0..1000 {
        let roll = Angle::from_degrees(25.0);
        ride.control(
            s,
            context(
                bounds,
                1.,
                Acceleration::from_meters_per_second_squared(0.4),
                roll,
            ),
        )
        .unwrap();
        if i > 10 {
            assert!(ride.equilibrium_amps().abs() < 0.3);
        }
    }
    for i in 0_u16..1000 {
        let roll = Angle::from_degrees(25.0 * (1.0 - (f32::from(i) / 999.0)));
        ride.control(s, context(bounds, 1., Acceleration::ZERO, roll))
            .unwrap();
    }
    assert!(
        ride.equilibrium_amps().abs() < 0.3,
        "{} A",
        ride.equilibrium_amps()
    );
    assert!(
        ride.vertical_bias_mps2().abs() < 0.01,
        "bias {}",
        ride.vertical_bias_mps2()
    );
}

#[test]
fn rapid_bank_transition_suppresses_crown_radius_dv_spike_while_steady_bank_learns_drag() {
    let mut ride = Ride::default();
    let bounds = Bounds::try_symmetric(60.).unwrap();
    let mut s = Observation {
        pitch: Angle::ZERO,
        rate: AngularVelocity::ZERO,
        speed: Speed::from_meters_per_second(3.),
        iq: Current::ZERO,
        dt: VescSeconds::from_seconds(0.002),
    };
    for _ in 0..100 {
        ride.control(s, context(bounds, 1., Acceleration::ZERO, Angle::ZERO))
            .unwrap();
    }
    for i in 0_u16..250 {
        s.speed += Speed::from_meters_per_second(0.4 / 250.0);
        let roll = Angle::from_degrees(30.0 * (f32::from(i) + 1.0) / 250.0);
        ride.control(s, context(bounds, 1., Acceleration::ZERO, roll))
            .unwrap();
    }
    assert!(
        ride.equilibrium_amps().abs() < 1.5,
        "transition {} A",
        ride.equilibrium_amps()
    );
    // A persistent 2.5 A resisting scrub force is visible to the settled observer.
    s.iq = Current::from_amps(2.5);
    for _ in 0..1200 {
        ride.control(
            s,
            context(bounds, 1., Acceleration::ZERO, Angle::from_degrees(30.0)),
        )
        .unwrap();
    }
    assert!(
        (ride.equilibrium_amps() - 2.5).abs() < 0.15,
        "steady {} A",
        ride.equilibrium_amps()
    );
}

#[test]
fn validated_sample_parse_accepts_valid_inputs() {
    let bounds = Bounds::try_symmetric(60.).unwrap();
    let base_obs = Observation {
        pitch: Angle::from_radians(0.1),
        rate: AngularVelocity::from_radians_per_second(1.0),
        speed: Speed::from_meters_per_second(3.0),
        iq: Current::from_amps(5.0),
        dt: VescSeconds::from_seconds(0.002),
    };
    let base_ctx = context(
        bounds,
        1.0,
        Acceleration::from_meters_per_second_squared(1.5),
        Angle::from_radians(0.2),
    );

    let parsed = ValidatedSample::parse(base_obs, base_ctx).expect("valid sample should parse");
    assert!((parsed.pitch.as_radians() - 0.1).abs() < 1e-6);
    assert!((parsed.rate.as_radians_per_second() - 1.0).abs() < 1e-5);
    assert!((parsed.speed.as_meters_per_second() - 3.0).abs() < f32::EPSILON);
    assert!((parsed.iq.as_amps() - 5.0).abs() < f32::EPSILON);
    assert!((parsed.dt.as_seconds() - 0.002).abs() < f32::EPSILON);
    assert!((parsed.vertical.as_meters_per_second_squared() - 1.5).abs() < f32::EPSILON);
    assert!((parsed.roll.as_radians() - 0.2).abs() < 1e-6);
}

#[test]
fn validated_sample_parse_rejects_out_of_range_or_nan() {
    let bounds = Bounds::try_symmetric(60.).unwrap();
    let base = Observation {
        pitch: Angle::from_radians(0.1),
        rate: AngularVelocity::from_radians_per_second(1.0),
        speed: Speed::from_meters_per_second(3.0),
        iq: Current::from_amps(5.0),
        dt: VescSeconds::from_seconds(0.002),
    };
    let ctx = context(
        bounds,
        1.0,
        Acceleration::from_meters_per_second_squared(1.5),
        Angle::from_radians(0.2),
    );
    let assert_err = |obs, c, expected| {
        assert_eq!(ValidatedSample::parse(obs, c), Err(expected));
    };

    for pitch in [0.271, -0.271, f32::NAN] {
        assert_err(
            Observation {
                pitch: Angle::from_radians(pitch),
                ..base
            },
            ctx,
            SampleError::PitchOutOfRange,
        );
    }
    for rate in [12.01, -12.01, f32::NAN] {
        assert_err(
            Observation {
                rate: AngularVelocity::from_radians_per_second(rate),
                ..base
            },
            ctx,
            SampleError::RateOutOfRange,
        );
    }
    for iq in [150.1, -150.1, f32::NAN] {
        assert_err(
            Observation {
                iq: Current::from_amps(iq),
                ..base
            },
            ctx,
            SampleError::CurrentOutOfRange,
        );
    }
    for speed in [40.1, -40.1, f32::NAN] {
        assert_err(
            Observation {
                speed: Speed::from_meters_per_second(speed),
                ..base
            },
            ctx,
            SampleError::SpeedOutOfRange,
        );
    }
    for vertical in [80.1, -80.1, f32::NAN] {
        assert_err(
            base,
            context(
                bounds,
                1.0,
                Acceleration::from_meters_per_second_squared(vertical),
                Angle::ZERO,
            ),
            SampleError::VerticalOutOfRange,
        );
    }
    for dt in [0.000_49, 0.003_01, f32::NAN] {
        assert_err(
            Observation {
                dt: VescSeconds::from_seconds(dt),
                ..base
            },
            ctx,
            SampleError::DtOutOfRange,
        );
    }
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert_err(
            base,
            ControlContext {
                roll: Angle::from_radians(bad),
                ..ctx
            },
            SampleError::ContextOutOfRange,
        );
        assert_err(
            base,
            ControlContext {
                pushback: Angle::from_radians(bad),
                ..ctx
            },
            SampleError::ContextOutOfRange,
        );
    }
}

#[test]
fn assistance_from_factor_rejects_nonfinite_and_clamps_positive() {
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 0.0, -0.5] {
        assert_eq!(Assistance::from_factor(bad), Assistance::Off);
    }
    assert_eq!(
        Assistance::from_factor(0.5),
        Assistance::Active(vescpkg_rs_units::Ratio::clamped(0.5))
    );
    assert_eq!(
        Assistance::from_factor(2.0),
        Assistance::Active(vescpkg_rs_units::Ratio::FULL)
    );
}

#[test]
fn slip_state_transitions_track_reacquire_and_clear_after_50ms() {
    let mut state = SlipState::Tracking;
    assert!(!state.is_active());
    assert!(matches!(state, SlipState::Tracking));

    state = state.on_trigger(Acceleration::from_meters_per_second_squared(15.0));
    assert!(state.is_active());
    assert!(matches!(state, SlipState::Reacquiring { .. }));

    state = state.decay(
        Acceleration::from_meters_per_second_squared(2.0),
        VescSeconds::from_seconds(0.025),
    );
    assert!(state.is_active());
    assert!(matches!(state, SlipState::Reacquiring { .. }));

    state = state.decay(
        Acceleration::from_meters_per_second_squared(2.0),
        VescSeconds::from_seconds(0.025),
    );
    assert!(!state.is_active());
    assert!(matches!(state, SlipState::Tracking));

    state = state.decay(
        Acceleration::from_meters_per_second_squared(2.0),
        VescSeconds::from_seconds(0.01),
    );
    assert!(!state.is_active());
    assert!(matches!(state, SlipState::Tracking));
}

#[test]
fn slip_reacquisition_freezes_above_clear_threshold_and_clears_below() {
    let mut ride = Ride::default();
    let bounds = Bounds::try_symmetric(60.).unwrap();
    let obs = |speed| Observation {
        pitch: Angle::ZERO,
        rate: AngularVelocity::ZERO,
        speed: Speed::from_meters_per_second(speed),
        iq: Current::from_amps(5.),
        dt: VescSeconds::from_seconds(0.002),
    };

    for _ in 0..100 {
        ride.update(obs(3.0), Acceleration::ZERO, bounds).unwrap();
    }
    assert!(!ride.slip_active());

    // Trigger wheelslip (> 12 m/s^2).
    let mut speed = 3.05;
    ride.update(obs(speed), Acceleration::ZERO, bounds).unwrap();
    assert!(ride.slip_active());

    // Stay above the 6 m/s^2 clear threshold (8 m/s^2) for more than 50 ms: hold remains frozen.
    for tick in 0..30 {
        speed += 8.0 * 0.002;
        ride.update(obs(speed), Acceleration::ZERO, bounds).unwrap();
        assert!(
            ride.slip_active(),
            "slip cleared prematurely while above clear threshold at tick {tick}"
        );
    }

    // Drop below clear threshold (0 m/s^2): stays active through 48 ms, clears at 50 ms.
    for tick in 1..=24 {
        ride.update(obs(speed), Acceleration::ZERO, bounds).unwrap();
        assert!(
            ride.slip_active(),
            "slip cleared before 50 ms at tick {tick}"
        );
    }
    ride.update(obs(speed), Acceleration::ZERO, bounds).unwrap();
    assert!(!ride.slip_active());
}

#[test]
fn vehicle_profiles_convert_signed_wheel_speed_and_torque() {
    for (profile, radius, kt, pairs) in [
        (VehicleProfile::pint(), 0.1325, 0.62775, 15),
        (VehicleProfile::synthetic_euc_exploration(), 0.23, 1.15, 28),
    ] {
        assert_eq!(VehicleProfile::parse(profile.to_raw()), Ok(profile));
        assert_eq!(profile.pole_pairs(), pairs);
        assert!((profile.radius_m() - radius).abs() < f32::EPSILON);
        assert!((profile.kt_nm_per_a() - kt).abs() < f32::EPSILON);
        for sign in [-1.0, 1.0] {
            let erpm = sign * 60.0 * f32::from(pairs);
            let speed = profile.erpm_to_speed(erpm);
            assert!((speed.as_meters_per_second() - sign * TAU * radius).abs() < 1e-6);
            assert!((profile.speed_to_erpm(speed) - erpm).abs() < 0.001);
            let amps = sign * 10.0;
            let torque = profile.current_to_torque_nm(Current::from_amps(amps));
            assert!((torque - amps * kt).abs() < 1e-6);
            assert!((profile.torque_nm_to_current(torque).as_amps() - amps).abs() < 1e-5);
        }
        let invalid = RawVehicleProfile {
            radius_m: f32::NAN,
            ..profile.to_raw()
        };
        assert_eq!(
            BoardParams::parse(invalid),
            Err(BoardParamsError::RadiusOutOfRange)
        );
    }
}

#[test]
fn vehicle_phase_ceiling_limits_both_directions() {
    use crate::lifecycle::{Envelope, EnvelopeError, RawEnvelope};
    use vescpkg_rs_units::{Temperature, Voltage};

    let raw = RawEnvelope {
        drive: Current::from_amps(60.0),
        brake: Current::from_amps(40.0),
        min_voltage: Voltage::from_volts(48.0),
        max_voltage: Voltage::from_volts(65.0),
        max_motor_temp: Temperature::from_degrees_celsius(80.0),
        max_fet_temp: Temperature::from_degrees_celsius(70.0),
        max_abs_duty: 0.7,
    };
    let default = Envelope::parse(raw).unwrap();
    assert_eq!(default.max_phase_current(), raw.drive);
    let cap = Current::from_amps(120.0);
    let raised = default.with_max_phase_current(cap).unwrap();
    assert_eq!(raised.max_phase_current(), cap);
    assert_eq!(raised.drive_current(), raw.drive);
    let high = RawEnvelope { drive: cap, ..raw };
    assert_eq!(Envelope::parse(high), Err(EnvelopeError::DriveOutOfRange));
    let exploration = Envelope::parse_with_max_phase_current(high, cap).unwrap();
    assert_eq!(exploration.drive_current(), cap);
    let reduced = Current::from_amps(20.0);
    let limited = exploration.with_max_phase_current(reduced).unwrap();
    assert_eq!(limited.drive_current(), reduced);
    assert_eq!(limited.brake_current(), reduced);
    for bad in [-1.0, 0.0, 0.99, 250.1, f32::INFINITY, f32::NAN] {
        assert_eq!(
            default.with_max_phase_current(Current::from_amps(bad)),
            Err(EnvelopeError::MaxPhaseCurrentOutOfRange)
        );
    }
}

#[test]
fn level_resistance_keeps_torque_without_pitching_uphill() {
    let bounds = Bounds::try_symmetric(60.0).unwrap();
    let mut ride = Ride::default().with_posture_gain(PostureGain::parse(20.0).unwrap());
    for direction in [-1.0, 1.0] {
        ride.clear();
        let speed = direction * 4.0;
        let level = transient_observation(0.0, 0.0, speed, 0.0);
        ride.update(level, Acceleration::ZERO, bounds).unwrap();
        let amps = direction * WEIGHT * 0.05 * RADIUS / KT;
        let loaded = transient_observation(0.0, 0.0, speed, amps);
        for _ in 0..1500 {
            ride.update(loaded, Acceleration::ZERO, bounds).unwrap();
        }
        for assistance in [1.0, 0.0, 0.5, 1.0] {
            let ctx = context(bounds, assistance, Acceleration::ZERO, Angle::ZERO);
            let command = ride.control(loaded, ctx).unwrap();
            let allocation = ride.last_allocation();
            assert!((command.as_amps() - amps).abs() < 0.01);
            assert!((allocation.equilibrium.as_amps() - amps).abs() < 0.01);
            assert_eq!(allocation.equilibrium, ride.last_equilibrium());
            assert_eq!(allocation.attitude, ride.last_attitude());
            assert_eq!(allocation.attitude, Current::ZERO);
            assert_eq!(allocation.posture_target, Angle::ZERO);
            assert_eq!(allocation.grade_confidence, Ratio::ZERO);
            assert!((allocation.total_load_grade - direction * 0.05).abs() < 0.001);
        }
    }
}

#[test]
fn vertical_motion_supports_posture_on_a_grade_transition() {
    let mut ride = Ride::default().with_posture_gain(PostureGain::parse(20.0).unwrap());
    let bounds = Bounds::try_symmetric(60.0).unwrap();
    let level = transient_observation(0.0, 0.0, 3.0, 0.0);
    ride.update(level, Acceleration::ZERO, bounds).unwrap();
    // At 3 m/s, a 5% grade change over 30 ms adds 0.15 m/s vertical speed.
    let vertical = Acceleration::from_meters_per_second_squared(5.0);
    for tick in 1_u16..=15 {
        let grade = f32::from(tick) * 0.05 / 15.0;
        let sample = transient_observation(0.0, 0.0, 3.0, WEIGHT * grade * RADIUS / KT);
        ride.update(sample, vertical, bounds).unwrap();
    }
    let allocation = ride.last_allocation();
    assert!(allocation.grade_confidence.as_ratio() > 0.999);
    assert!((allocation.posture_target.as_degrees() - 1.0).abs() < 0.001);
    assert_eq!(ride.pitch_target(), Some(-allocation.posture_target));
    assert!(allocation.attitude > Current::ZERO);
}

#[test]
fn clear_restores_fresh_euc_engagement_and_preserves_configuration() {
    let params = VehicleProfile::synthetic_euc_exploration();
    let mut ride = Ride::with_params(params).with_transient_support();
    let mut fresh = ride;
    let bounds = Bounds::try_symmetric(60.0).unwrap();
    let loaded = transient_observation(1.0, 0.1, 4.0, 15.0);
    for _ in 0..500 {
        ride.update(loaded, Acceleration::ZERO, bounds).unwrap();
    }
    assert!(ride.last_equilibrium() > Current::ZERO);
    assert_eq!(ride.last_allocation().grade_confidence, Ratio::FULL);
    ride.clear();
    assert_eq!(ride.params(), params);
    assert!(ride.has_transient_support());
    assert_eq!(ride.last_allocation(), fresh.last_allocation());
    assert_eq!(ride.pitch_target(), None);
    assert_eq!(ride.filtered, Current::ZERO);
    let next = transient_observation(-2.0, -0.1, 2.0, 0.0);
    assert_eq!(
        ride.update(next, Acceleration::ZERO, bounds),
        fresh.update(next, Acceleration::ZERO, bounds)
    );
    assert_eq!(ride.last_allocation(), fresh.last_allocation());
    assert_eq!(ride.pitch_target(), fresh.pitch_target());
}
