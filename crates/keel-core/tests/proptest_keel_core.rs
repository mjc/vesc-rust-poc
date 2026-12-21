//! Property-based tests for `keel-core` balance, protection, and lifecycle state machines.
#![cfg(not(target_arch = "arm"))]

use keel_core::balance::{Bounds, Controller, Observation};
use keel_core::lifecycle::{
    Bench, Decision, Electrical, ElectricalError, Envelope, Frame, Handtest, Pads, Protection,
    RawElectrical, RawEnvelope, RawSupply, Rolling, RollingLimit, Stop, Supply,
};
use keel_core::ride::{BoardParams, EquilibriumMode, PostureGain, RawBoardParams};
use keel_core::{SystemInstant, TickDuration};
use proptest::prelude::*;
use vescpkg_rs_units::{
    Acceleration, Angle, AngularVelocity, Current, Ratio, Resistance, Speed, Temperature,
    VescSeconds, Voltage,
};

proptest! {
    #![proptest_config(ProptestConfig { cases: 192, failure_persistence: None, .. ProptestConfig::default() })]

    #[test]
    fn parsed_bounds_are_ordered_and_contain_zero(low in -60.0f32..=0.0, high in 0.0f32..=60.0) {
        if low < high {
            let bounds = Bounds::parse(low, high).unwrap();
            prop_assert!(bounds.low() <= 0.0 && bounds.high() >= 0.0);
        }
    }

    #[test]
    fn controller_output_is_bounded_and_odd(pitch in -0.04f32..=0.04, rate in -0.4f32..=0.4, speed in -1.0f32..=1.0, iq in -10.0f32..=10.0, vertical in -3.0f32..=3.0, bound in 0.1f32..=30.0) {
        let bounds = Bounds::try_symmetric(bound).unwrap();
        let observation = Observation { pitch: Angle::from_radians(pitch), rate: AngularVelocity::from_radians_per_second(rate), speed: Speed::from_meters_per_second(speed), iq: Current::from_amps(iq), dt: VescSeconds::from_seconds(0.002) };
        let mirrored = Observation { pitch: Angle::from_radians(-pitch), rate: AngularVelocity::from_radians_per_second(-rate), speed: Speed::from_meters_per_second(-speed), iq: Current::from_amps(-iq), dt: observation.dt };
        let mut left = Controller::default();
        let mut right = Controller::default();
        let output = left.update(observation, Current::ZERO, bounds).unwrap().as_amps();
        let mirror = right.update(mirrored, Current::ZERO, bounds).unwrap().as_amps();
        prop_assert!(output.is_finite() && output >= -bound && output <= bound);
        prop_assert!((output + mirror).abs() < 0.001);
        prop_assert!(vertical.is_finite());
    }

    #[test]
    fn board_parameters_round_trip_and_posture_gain_is_bounded(radius in 0.05f32..=0.5, kt in 0.05f32..=5.0, mass in 25.0f32..=250.0, inertia in 0.005f32..=0.5, poles in 1u16..=128, gain in 0.0f32..=30.0) {
        let raw = RawBoardParams { radius_m: radius, kt_nm_per_a: kt, mass_kg: mass, wheel_inertia_kg_m2: inertia, pole_pairs: poles, posture_gain_deg_per_grade: gain, mode: keel_core::ride::EquilibriumMode::Physical };
        let parsed = BoardParams::parse(raw).unwrap();
        prop_assert_eq!(BoardParams::parse(parsed.to_raw()), Ok(parsed));
        prop_assert_eq!(PostureGain::parse(gain).unwrap().deg_per_grade().to_bits(), gain.to_bits());
    }
}

#[test]
fn bounds_reject_non_finite_inverted_and_wrong_sign_limits() {
    for (low, high) in [
        (f32::NAN, 1.0),
        (f32::NEG_INFINITY, 1.0),
        (-1.0, f32::INFINITY),
        (1.0, 2.0),
        (-2.0, -1.0),
        (1.0, -1.0),
    ] {
        assert!(Bounds::parse(low, high).is_err());
    }
}

#[test]
fn controller_non_finite_samples_return_none_and_reset_observer() {
    let bounds = Bounds::try_symmetric(10.0).unwrap();
    let valid = Observation {
        pitch: Angle::from_radians(0.01),
        rate: AngularVelocity::ZERO,
        speed: Speed::ZERO,
        iq: Current::ZERO,
        dt: VescSeconds::from_seconds(0.002),
    };
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut controller = Controller::default();
        let _ = controller.update(valid, Current::ZERO, bounds);
        let invalid = Observation {
            pitch: Angle::from_radians(bad),
            ..valid
        };
        assert!(controller.update(invalid, Current::ZERO, bounds).is_none());
        let after_reset = controller.update(valid, Current::ZERO, bounds);
        let from_fresh = Controller::default().update(valid, Current::ZERO, bounds);
        assert_eq!(after_reset, from_fresh);
    }
}

prop_compose! {
    fn valid_envelope()(
        drive in 0.5f32..=60.0,
        brake in 0.5f32..=60.0,
        min_v in 10.0f32..=60.0,
        v_span in 2.0f32..=40.0,
        max_motor_c in 20.0f32..=120.0,
        max_fet_c in 20.0f32..=120.0,
        max_abs_duty in 0.1f32..=1.0,
    ) -> Envelope {
        Envelope::parse(RawEnvelope {
            drive: Current::from_amps(drive),
            brake: Current::from_amps(brake),
            min_voltage: Voltage::from_volts(min_v),
            max_voltage: Voltage::from_volts(min_v + v_span),
            max_motor_temp: Temperature::from_degrees_celsius(max_motor_c),
            max_fet_temp: Temperature::from_degrees_celsius(max_fet_c),
            max_abs_duty,
        })
        .unwrap()
    }
}

prop_compose! {
    fn small_duty_envelope()(
        drive in 0.5f32..=60.0,
        brake in 0.5f32..=60.0,
        min_v in 10.0f32..=60.0,
        v_span in 2.0f32..=40.0,
        max_motor_c in 20.0f32..=120.0,
        max_fet_c in 20.0f32..=120.0,
        max_abs_duty in 1e-4f32..0.05,
    ) -> Envelope {
        Envelope::parse(RawEnvelope {
            drive: Current::from_amps(drive),
            brake: Current::from_amps(brake),
            min_voltage: Voltage::from_volts(min_v),
            max_voltage: Voltage::from_volts(min_v + v_span),
            max_motor_temp: Temperature::from_degrees_celsius(max_motor_c),
            max_fet_temp: Temperature::from_degrees_celsius(max_fet_c),
            max_abs_duty,
        })
        .unwrap()
    }
}

prop_compose! {
    fn valid_supply()(
        discharge in 1.0f32..=60.0,
        charge in 0.0f32..=30.0,
        resistance in 0.005f32..=0.5,
    ) -> Supply {
        Supply::parse(RawSupply {
            discharge: Current::from_amps(discharge),
            charge: Current::from_amps(charge),
            resistance: Resistance::from_ohms(resistance),
        })
        .unwrap()
    }
}

prop_compose! {
    fn valid_board_params()(
        radius_m in 0.08f32..=0.30,
        kt_nm_per_a in 0.1f32..=2.0,
        mass_kg in 40.0f32..=150.0,
        wheel_inertia_kg_m2 in 0.01f32..=0.20,
        pole_pairs in 5u16..=30,
        posture_gain_deg_per_grade in 0.0f32..=15.0,
        integral in any::<bool>(),
    ) -> BoardParams {
        let mode = if integral {
            EquilibriumMode::Integral
        } else {
            EquilibriumMode::Physical
        };
        BoardParams::parse(RawBoardParams {
            radius_m,
            kt_nm_per_a,
            mass_kg,
            wheel_inertia_kg_m2,
            pole_pairs,
            posture_gain_deg_per_grade,
            mode,
        })
        .unwrap()
    }
}

prop_compose! {
    fn distinct_handtest_params()(
        radius_m in 0.08f32..=0.30,
        kt_nm_per_a in prop_oneof![0.1f32..=0.45, 0.85f32..=2.0],
        mass_kg in 40.0f32..=150.0,
        wheel_inertia_kg_m2 in 0.01f32..=0.20,
        pole_pairs in 5u16..=30,
        posture_gain_deg_per_grade in 0.0f32..=15.0,
        integral in any::<bool>(),
    ) -> BoardParams {
        let mode = if integral {
            EquilibriumMode::Integral
        } else {
            EquilibriumMode::Physical
        };
        BoardParams::parse(RawBoardParams {
            radius_m,
            kt_nm_per_a,
            mass_kg,
            wheel_inertia_kg_m2,
            pole_pairs,
            posture_gain_deg_per_grade,
            mode,
        })
        .unwrap()
    }
}

fn non_finite_f32() -> impl Strategy<Value = f32> {
    prop_oneof![Just(f32::NAN), Just(f32::INFINITY), Just(f32::NEG_INFINITY),]
}

fn safe_nominal_electrical(env: Envelope, traction: bool, firmware_fault: bool) -> Electrical {
    Electrical::parse(RawElectrical {
        volts: Voltage::from_volts(f32::midpoint(env.min_v(), env.max_v())),
        motor_temp: Temperature::from_degrees_celsius(20.0_f32.min(env.max_motor_c() - 1.0)),
        fet_temp: Temperature::from_degrees_celsius(20.0_f32.min(env.max_fet_c() - 1.0)),
        duty: 0.0,
        traction,
        firmware_fault,
    })
    .unwrap()
}

fn assert_blocked(
    env: Envelope,
    electrical: Electrical,
    supply: Supply,
    wheel: Speed,
    params: BoardParams,
) -> Result<(), TestCaseError> {
    let warn = 0.5 * env.max_abs_duty();
    prop_assert!(!matches!(
        env.check(electrical, wheel),
        Protection::Available(_)
    ));
    prop_assert!(!matches!(
        env.rolling_with_params(electrical, supply, wheel, params).0,
        Protection::Available(_)
    ));
    prop_assert!(!matches!(
        env.rolling_with_warn(electrical, supply, wheel, params, warn)
            .0,
        Protection::Available(_)
    ));
    prop_assert!(!matches!(
        env.rolling_with_warn_for_ride(electrical, supply, wheel, params, warn)
            .0,
        Protection::Available(_)
    ));
    Ok(())
}

fn assert_directional_bounds_and_margin(
    env: Envelope,
    wheel: Speed,
    bounds: Bounds,
    margin: Ratio,
) -> Result<(), TestCaseError> {
    prop_assert!(bounds.low().is_finite() && bounds.high().is_finite());
    prop_assert!(bounds.low() < bounds.high() && bounds.low() <= 0.0 && bounds.high() >= 0.0);
    if wheel.as_meters_per_second() >= -0.05 {
        prop_assert!(bounds.low() >= -env.brake_a() && bounds.high() <= env.drive_a());
    } else {
        prop_assert!(bounds.low() >= -env.drive_a() && bounds.high() <= env.brake_a());
    }
    let ratio = margin.as_ratio();
    prop_assert!(ratio.is_finite() && (0.0..=1.0).contains(&ratio));
    Ok(())
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 192, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn protection_fail_closed_on_fault_voltage_temp_and_nonfinite(
        env in valid_envelope(),
        supply in valid_supply(),
        params in valid_board_params(),
        wheel_mps in -20.0f32..=20.0,
        below in any::<bool>(),
        delta in prop_oneof![Just(0.0f32), 0.001f32..=40.0],
        non_finite in non_finite_f32(),
    ) {
        let wheel = Speed::from_meters_per_second(wheel_mps);
        let nominal = safe_nominal_electrical(env, true, false);

        // Firmware fault never authorizes output.
        let faulted = safe_nominal_electrical(env, true, true);
        assert_blocked(env, faulted, supply, wheel, params)?;

        // Out-of-range voltage (including exact min/max boundaries) never authorizes output.
        let bad_volts = if below {
            env.min_v() - delta
        } else {
            env.max_v() + delta
        };
        let bad_v_elec = Electrical::parse(RawElectrical {
            volts: Voltage::from_volts(bad_volts),
            motor_temp: nominal.motor_temp(),
            fet_temp: nominal.fet_temp(),
            duty: 0.0,
            traction: true,
            firmware_fault: false,
        })
        .unwrap();
        assert_blocked(env, bad_v_elec, supply, wheel, params)?;

        // Out-of-range motor temperature (< -40 C or >= max_motor_c) never authorizes output.
        let bad_motor_c = if below {
            -40.001 - delta
        } else {
            env.max_motor_c() + delta
        };
        let bad_m_elec = Electrical::parse(RawElectrical {
            volts: nominal.voltage(),
            motor_temp: Temperature::from_degrees_celsius(bad_motor_c),
            fet_temp: nominal.fet_temp(),
            duty: 0.0,
            traction: true,
            firmware_fault: false,
        })
        .unwrap();
        assert_blocked(env, bad_m_elec, supply, wheel, params)?;

        // Out-of-range FET temperature (< -40 C or >= max_fet_c) never authorizes output.
        let bad_fet_c = if below {
            -40.001 - delta
        } else {
            env.max_fet_c() + delta
        };
        let bad_f_elec = Electrical::parse(RawElectrical {
            volts: nominal.voltage(),
            motor_temp: nominal.motor_temp(),
            fet_temp: Temperature::from_degrees_celsius(bad_fet_c),
            duty: 0.0,
            traction: true,
            firmware_fault: false,
        })
        .unwrap();
        assert_blocked(env, bad_f_elec, supply, wheel, params)?;

        // Non-finite telemetry fields are rejected at Electrical::parse.
        for bad_raw in [
            RawElectrical {
                volts: Voltage::from_volts(non_finite),
                motor_temp: nominal.motor_temp(),
                fet_temp: nominal.fet_temp(),
                duty: 0.0,
                traction: true,
                firmware_fault: false,
            },
            RawElectrical {
                volts: nominal.voltage(),
                motor_temp: Temperature::from_degrees_celsius(non_finite),
                fet_temp: nominal.fet_temp(),
                duty: 0.0,
                traction: true,
                firmware_fault: false,
            },
            RawElectrical {
                volts: nominal.voltage(),
                motor_temp: nominal.motor_temp(),
                fet_temp: Temperature::from_degrees_celsius(non_finite),
                duty: 0.0,
                traction: true,
                firmware_fault: false,
            },
            RawElectrical {
                volts: nominal.voltage(),
                motor_temp: nominal.motor_temp(),
                fet_temp: nominal.fet_temp(),
                duty: non_finite,
                traction: true,
                firmware_fault: false,
            },
        ] {
            prop_assert_eq!(Electrical::parse(bad_raw), Err(ElectricalError::NonFinite));
        }

        // Non-finite wheel speed or warn_abs_duty never authorizes output, and Supply rejects non-finite points.
        let non_finite_wheel = Speed::from_meters_per_second(non_finite);
        assert_blocked(env, nominal, supply, non_finite_wheel, params)?;
        prop_assert!(!matches!(
            env.rolling_with_warn(nominal, supply, wheel, params, non_finite).0,
            Protection::Available(_)
        ));
        prop_assert!(!matches!(
            env.rolling_with_warn_for_ride(nominal, supply, wheel, params, non_finite).0,
            Protection::Available(_)
        ));
        let phase = Bounds::try_symmetric(10.0).unwrap();
        prop_assert_eq!(supply.limit_with_params(phase, non_finite, 1.0, params), None);
        prop_assert_eq!(supply.limit_with_params(phase, 40.0, non_finite, params), None);
        prop_assert_eq!(supply.limit_with_params(phase, 0.0, 1.0, params), None);
        prop_assert_eq!(supply.limit_with_params(phase, -40.0, 1.0, params), None);
    }

    #[test]
    fn unloaded_safe_enforces_strict_bounds_and_fault_interlock(
        env in valid_envelope(),
        volts in -10.0f32..=120.0,
        motor_c in -60.0f32..=150.0,
        fet_c in -60.0f32..=150.0,
        duty in -1.2f32..=1.2,
        traction in any::<bool>(),
        firmware_fault in any::<bool>(),
    ) {
        let e = Electrical::parse(RawElectrical {
            volts: Voltage::from_volts(volts),
            motor_temp: Temperature::from_degrees_celsius(motor_c),
            fet_temp: Temperature::from_degrees_celsius(fet_c),
            duty,
            traction,
            firmware_fault,
        })
        .unwrap();
        let expected = volts > env.min_v()
            && volts < env.max_v()
            && (-40.0..env.max_motor_c()).contains(&motor_c)
            && (-40.0..env.max_fet_c()).contains(&fet_c)
            && duty.abs() < env.max_abs_duty()
            && !firmware_fault;
        prop_assert_eq!(env.unloaded_safe(e), expected);

        // Exact boundary checks around nominal safe readings.
        let base_v = Voltage::from_volts(f32::midpoint(env.min_v(), env.max_v()));
        let at_min_temp = Electrical::parse(RawElectrical {
            volts: base_v,
            motor_temp: Temperature::from_degrees_celsius(-40.0),
            fet_temp: Temperature::from_degrees_celsius(-40.0),
            duty: 0.0,
            traction,
            firmware_fault: false,
        })
        .unwrap();
        prop_assert!(env.unloaded_safe(at_min_temp));

        for (m_c, f_c, bad_duty, fault) in [
            (env.max_motor_c(), 0.0, 0.0, false),
            (0.0, env.max_fet_c(), 0.0, false),
            (0.0, 0.0, env.max_abs_duty(), false),
            (0.0, 0.0, -env.max_abs_duty(), false),
            (0.0, 0.0, 0.0, true),
        ] {
            let edge = Electrical::parse(RawElectrical {
                volts: base_v,
                motor_temp: Temperature::from_degrees_celsius(m_c),
                fet_temp: Temperature::from_degrees_celsius(f_c),
                duty: bad_duty,
                traction,
                firmware_fault: fault,
            })
            .unwrap();
            prop_assert!(!env.unloaded_safe(edge));
        }
    }

    #[test]
    fn assess_rolling_supports_small_duty_ceilings_and_bounds_outputs(
        env in small_duty_envelope(),
        params in valid_board_params(),
        duty_frac in -0.95f32..=0.95,
        wheel_mps in 0.0f32..=8.0,
        discharge in 15.0f32..=60.0,
        charge in 0.0f32..=20.0,
        resistance in 0.01f32..=0.2,
    ) {
        let supply = Supply::parse(RawSupply {
            discharge: Current::from_amps(discharge),
            charge: Current::from_amps(charge),
            resistance: Resistance::from_ohms(resistance),
        })
        .unwrap();
        let wheel = Speed::from_meters_per_second(wheel_mps);
        let nominal = safe_nominal_electrical(env, true, false);
        let within_duty = Electrical::parse(RawElectrical {
            volts: nominal.voltage(),
            motor_temp: nominal.motor_temp(),
            fet_temp: nominal.fet_temp(),
            duty: duty_frac * env.max_abs_duty(),
            traction: true,
            firmware_fault: false,
        })
        .unwrap();

        let (bounds, margin) = env.assess_rolling(within_duty, supply, wheel, params).unwrap();
        assert_directional_bounds_and_margin(env, wheel, bounds, margin)?;

        let (ride_bounds, ride_margin, _) = env
            .assess_rolling_for_ride(within_duty, supply, wheel, params)
            .unwrap();
        assert_directional_bounds_and_margin(env, wheel, ride_bounds, ride_margin)?;

        let at_cutoff = Electrical::parse(RawElectrical {
            volts: nominal.voltage(),
            motor_temp: nominal.motor_temp(),
            fet_temp: nominal.fet_temp(),
            duty: env.max_abs_duty(),
            traction: true,
            firmware_fault: false,
        })
        .unwrap();
        prop_assert_eq!(
            env.assess_rolling(at_cutoff, supply, wheel, params),
            Err(RollingLimit::Duty)
        );
        let (over_bounds, over_margin, _) = env
            .assess_rolling_for_ride(at_cutoff, supply, wheel, params)
            .unwrap();
        assert_directional_bounds_and_margin(env, wheel, over_bounds, over_margin)?;
    }

    #[test]
    fn assess_rolling_variants_preserve_bounds_and_unit_margin(
        env in valid_envelope(),
        supply in valid_supply(),
        params in valid_board_params(),
        v_frac in 0.01f32..=0.99,
        motor_c in -39.0f32..=125.0,
        fet_c in -39.0f32..=125.0,
        duty in -1.0f32..=1.0,
        wheel_mps in -20.0f32..=20.0,
        traction in any::<bool>(),
        firmware_fault in any::<bool>(),
    ) {
        let e = Electrical::parse(RawElectrical {
            volts: Voltage::from_volts(env.min_v() + v_frac * (env.max_v() - env.min_v())),
            motor_temp: Temperature::from_degrees_celsius(motor_c),
            fet_temp: Temperature::from_degrees_celsius(fet_c),
            duty,
            traction,
            firmware_fault,
        })
        .unwrap();
        let wheel = Speed::from_meters_per_second(wheel_mps);

        if let Ok((bounds, margin, _)) = env.assess_rolling_with_brake_margin(e, supply, wheel, params)
        {
            assert_directional_bounds_and_margin(env, wheel, bounds, margin)?;
        }
        if let Ok((bounds, margin, _)) = env.assess_rolling_for_ride(e, supply, wheel, params) {
            assert_directional_bounds_and_margin(env, wheel, bounds, margin)?;
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum ProtectionSpec {
    Bidirectional { brake: f32, drive: f32 },
    OneSided { positive: bool, limit: f32 },
    Unloaded,
    Blocked(RollingLimit),
}

impl ProtectionSpec {
    fn into_protection(self) -> Protection {
        match self {
            Self::Bidirectional { brake, drive } => {
                Protection::Available(Bounds::parse(-brake, drive).unwrap())
            }
            Self::OneSided { positive, limit } => {
                let bounds = if positive {
                    Bounds::parse(0.0, limit)
                } else {
                    Bounds::parse(-limit, 0.0)
                };
                Protection::Available(bounds.unwrap())
            }
            Self::Unloaded => Protection::Unloaded,
            Self::Blocked(reason) => Protection::Blocked(reason),
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct MotionSpec {
    pitch_rad: f32,
    rate_rad_s: f32,
    speed_mps: f32,
    roll_rad: f32,
}

#[derive(Clone, Copy, Debug)]
struct AuxSpec {
    iq_a: f32,
    vertical_mps2: f32,
    margin: f32,
    bad_issued: bool,
}

#[derive(Clone, Copy, Debug)]
enum LifecycleCmd {
    Tick {
        repeat: u8,
        gap_ticks: u32,
        age_ticks: u32,
        dt_s: f32,
        pads: Pads,
        protection: ProtectionSpec,
        motion: MotionSpec,
        aux: AuxSpec,
    },
    Expire {
        delta_ticks: u32,
    },
}

fn pads_strategy() -> impl Strategy<Value = Pads> {
    prop_oneof![
        3 => Just(Pads::Released),
        3 => Just(Pads::Both),
        1 => Just(Pads::One),
        1 => Just(Pads::Indeterminate),
        1 => Just(Pads::Invalid),
    ]
}

fn rolling_limit_strategy() -> impl Strategy<Value = RollingLimit> {
    prop_oneof![
        Just(RollingLimit::Firmware),
        Just(RollingLimit::Traction),
        Just(RollingLimit::UnderVoltage),
        Just(RollingLimit::OverVoltage),
        Just(RollingLimit::MotorTemperature),
        Just(RollingLimit::FetTemperature),
        Just(RollingLimit::Duty),
        Just(RollingLimit::Bms),
        Just(RollingLimit::Supply),
        Just(RollingLimit::Invalid),
    ]
}

fn protection_strategy() -> impl Strategy<Value = ProtectionSpec> {
    prop_oneof![
        6 => (1.0f32..=30.0, 1.0f32..=30.0)
            .prop_map(|(brake, drive)| ProtectionSpec::Bidirectional { brake, drive }),
        1 => (any::<bool>(), 1.0f32..=30.0)
            .prop_map(|(positive, limit)| ProtectionSpec::OneSided { positive, limit }),
        1 => Just(ProtectionSpec::Unloaded),
        1 => rolling_limit_strategy().prop_map(ProtectionSpec::Blocked),
    ]
}

prop_compose! {
    fn motion_strategy()(
        pitch_rad in prop_oneof![
            7 => -0.03f32..=0.03,
            2 => -0.25f32..=0.25,
            1 => prop_oneof![Just(-0.35f32), Just(0.35f32), Just(f32::NAN)],
        ],
        rate_rad_s in prop_oneof![
            7 => -0.10f32..=0.10,
            2 => -4.0f32..=4.0,
            1 => prop_oneof![Just(15.0f32), Just(f32::INFINITY)],
        ],
        speed_mps in prop_oneof![
            7 => -0.08f32..=0.08,
            2 => -4.0f32..=4.0,
            1 => Just(f32::NAN),
        ],
        roll_rad in prop_oneof![
            8 => -0.04f32..=0.04,
            1 => -0.30f32..=0.30,
            1 => Just(f32::NEG_INFINITY),
        ],
    ) -> MotionSpec {
        MotionSpec {
            pitch_rad,
            rate_rad_s,
            speed_mps,
            roll_rad,
        }
    }
}

prop_compose! {
    fn aux_strategy()(
        iq_a in prop_oneof![
            8 => -15.0f32..=15.0,
            1 => -80.0f32..=80.0,
            1 => Just(f32::NAN),
        ],
        vertical_mps2 in prop_oneof![
            9 => -3.0f32..=3.0,
            1 => Just(f32::NAN),
        ],
        margin in prop_oneof![
            7 => 0.1f32..=1.0,
            2 => Just(0.0f32),
            1 => 0.0f32..=1.0,
        ],
        bad_issued in prop_oneof![9 => Just(false), 1 => Just(true)],
    ) -> AuxSpec {
        AuxSpec {
            iq_a,
            vertical_mps2,
            margin,
            bad_issued,
        }
    }
}

prop_compose! {
    fn tick_cmd_strategy()(
        repeat in prop_oneof![6 => Just(1u8), 2 => 52u8..=60u8, 2 => 72u8..=80u8],
        gap_ticks in prop_oneof![
            7 => 15u32..=25u32,
            1 => 31u32..=95u32,
            1 => 0u32..=4u32,
            1 => 105u32..=150u32,
        ],
        age_ticks in prop_oneof![
            7 => 0u32..=35u32,
            2 => 41u32..=75u32,
            1 => 85u32..=150u32,
        ],
        dt_s in prop_oneof![
            7 => 0.001f32..=0.0028,
            2 => 0.0031f32..=0.0095,
            1 => 0.011f32..=0.020,
        ],
        pads in pads_strategy(),
        protection in protection_strategy(),
        motion in motion_strategy(),
        aux in aux_strategy(),
    ) -> LifecycleCmd {
        LifecycleCmd::Tick {
            repeat,
            gap_ticks,
            age_ticks,
            dt_s,
            pads,
            protection,
            motion,
            aux,
        }
    }
}

fn lifecycle_cmd_strategy() -> impl Strategy<Value = LifecycleCmd> {
    prop_oneof![
        8 => tick_cmd_strategy(),
        2 => prop_oneof![10u32..=25u32, 35u32..=200u32]
            .prop_map(|delta_ticks| LifecycleCmd::Expire { delta_ticks }),
    ]
}

fn start_ticks_strategy() -> impl Strategy<Value = u32> {
    prop_oneof![
        Just(u32::MAX.wrapping_sub(1_500)),
        Just(u32::MAX.wrapping_sub(400)),
        Just(u32::MAX),
        any::<u32>(),
    ]
}

fn build_frame(
    acquired: SystemInstant,
    dt_s: f32,
    pads: Pads,
    protection: Protection,
    motion: MotionSpec,
    aux: AuxSpec,
) -> Frame {
    Frame {
        sample: Observation {
            pitch: Angle::from_radians(motion.pitch_rad),
            rate: AngularVelocity::from_radians_per_second(motion.rate_rad_s),
            speed: Speed::from_meters_per_second(motion.speed_mps),
            iq: Current::from_amps(aux.iq_a),
            dt: VescSeconds::from_seconds(dt_s),
        },
        vertical: Acceleration::from_meters_per_second_squared(aux.vertical_mps2),
        roll: Angle::from_radians(motion.roll_rad),
        acquired,
        pads,
        protection,
    }
}

fn check_fixture_request(
    frame: Frame,
    decision: Decision,
    handtest_limit: Option<f32>,
) -> Result<Current, TestCaseError> {
    if matches!(
        frame.protection,
        Protection::Blocked(_) | Protection::Unloaded
    ) || frame.pads == Pads::Invalid
    {
        prop_assert!(!matches!(decision, Decision::Request(_)));
    }
    if let Decision::Request(current) = decision {
        let amps = current.as_amps();
        prop_assert!(amps.is_finite());
        let Protection::Available(bounds) = frame.protection else {
            return Err(TestCaseError::fail(
                "Request emitted without Available bounds",
            ));
        };
        prop_assert!(amps >= bounds.low() && amps <= bounds.high());
        if let Some(limit) = handtest_limit {
            prop_assert!(amps.abs() <= limit);
        }
        Ok(current)
    } else {
        Ok(Current::ZERO)
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 96, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn bench_command_sequence_invariants(
        start_ticks in start_ticks_strategy(),
        cmds in proptest::collection::vec(lifecycle_cmd_strategy(), 12..32),
    ) {
        let mut bench = Bench::default();
        let mut acquired = SystemInstant::from_ticks(start_ticks);
        let mut now = acquired;
        let mut issued = Current::ZERO;

        for cmd in cmds {
            match cmd {
                LifecycleCmd::Tick {
                    repeat,
                    gap_ticks,
                    age_ticks,
                    dt_s,
                    pads,
                    protection,
                    motion,
                    aux,
                } => {
                    let prot = protection.into_protection();
                    for _ in 0..repeat {
                        acquired = acquired.wrapping_add(TickDuration::from_ticks(gap_ticks));
                        now = acquired.wrapping_add(TickDuration::from_ticks(age_ticks));
                        let f = build_frame(acquired, dt_s, pads, prot, motion, aux);
                        let cmd_issued = if aux.bad_issued {
                            Current::from_amps(75.0)
                        } else {
                            issued
                        };
                        let decision = bench.tick(f, now, cmd_issued);
                        issued = check_fixture_request(f, decision, None)?;
                    }
                }
                LifecycleCmd::Expire { delta_ticks } => {
                    let check_now = now.wrapping_add(TickDuration::from_ticks(delta_ticks));
                    if let Some(stop) = bench.expire(check_now) {
                        prop_assert_eq!(stop, Stop::Timing);
                        issued = Current::ZERO;
                        acquired = check_now;
                        now = check_now;
                    }
                }
            }
        }
    }

    #[test]
    fn handtest_command_sequence_invariants_and_expire_preserves_params(
        start_ticks in start_ticks_strategy(),
        params in distinct_handtest_params(),
        cmds in proptest::collection::vec(lifecycle_cmd_strategy(), 12..32),
    ) {
        let mut handtest = Handtest::with_params(params);
        let mut acquired = SystemInstant::from_ticks(start_ticks);
        let mut now = acquired;
        let mut issued = Current::ZERO;

        for cmd in cmds {
            match cmd {
                LifecycleCmd::Tick {
                    repeat,
                    gap_ticks,
                    age_ticks,
                    dt_s,
                    pads,
                    protection,
                    motion,
                    aux,
                } => {
                    let prot = protection.into_protection();
                    for _ in 0..repeat {
                        acquired = acquired.wrapping_add(TickDuration::from_ticks(gap_ticks));
                        now = acquired.wrapping_add(TickDuration::from_ticks(age_ticks));
                        let f = build_frame(acquired, dt_s, pads, prot, motion, aux);
                        let cmd_issued = if aux.bad_issued {
                            Current::from_amps(f32::NAN)
                        } else {
                            issued
                        };
                        let decision = handtest.tick(f, now, cmd_issued);
                        issued = check_fixture_request(
                            f,
                            decision,
                            Some(Handtest::CURRENT_LIMIT.as_amps()),
                        )?;
                    }
                }
                LifecycleCmd::Expire { delta_ticks } => {
                    let check_now = now.wrapping_add(TickDuration::from_ticks(delta_ticks));
                    if let Some(stop) = handtest.expire(check_now) {
                        prop_assert_eq!(stop, Stop::Timing);
                        issued = Current::ZERO;
                        acquired = check_now;
                        now = check_now;
                    }
                }
            }
        }

        // Force expiry past MAX_GAP so dynamic state is cleared, then verify custom BoardParams survived.
        let final_expire = now.wrapping_add(TickDuration::from_ticks(100));
        let _ = handtest.expire(final_expire);

        let mut reference = Handtest::with_params(params);
        let mut default_ht = Handtest::default();
        let probe = Frame {
            sample: Observation {
                pitch: Angle::from_radians(0.02),
                rate: AngularVelocity::from_radians_per_second(0.5),
                speed: Speed::ZERO,
                iq: Current::ZERO,
                dt: VescSeconds::from_seconds(0.002),
            },
            vertical: Acceleration::ZERO,
            roll: Angle::ZERO,
            acquired: final_expire,
            pads: Pads::Both,
            protection: Protection::Available(Bounds::try_symmetric(20.0).unwrap()),
        };
        prop_assert_eq!(handtest.preview(probe), reference.preview(probe));
        let _ = default_ht.preview(probe);
        let second_actual = handtest.preview(probe);
        let second_ref = reference.preview(probe);
        let second_default = default_ht.preview(probe);
        prop_assert_eq!(second_actual, second_ref);
        prop_assert_ne!(second_actual, second_default);
    }

    #[test]
    fn rolling_command_sequence_invariants(
        start_ticks in start_ticks_strategy(),
        params in valid_board_params(),
        cmds in proptest::collection::vec(lifecycle_cmd_strategy(), 12..32),
    ) {
        let mut rolling = Rolling::with_params(params);
        let mut acquired = SystemInstant::from_ticks(start_ticks);
        let mut now = acquired;
        let mut engaged = false;

        prop_assert_eq!(rolling.pitch_target(), None);

        for cmd in cmds {
            match cmd {
                LifecycleCmd::Tick {
                    repeat,
                    gap_ticks,
                    age_ticks,
                    dt_s,
                    pads,
                    protection,
                    motion,
                    aux,
                } => {
                    let prot = protection.into_protection();
                    let margin = Ratio::clamped(aux.margin);
                    for _ in 0..repeat {
                        acquired = acquired.wrapping_add(TickDuration::from_ticks(gap_ticks));
                        now = acquired.wrapping_add(TickDuration::from_ticks(age_ticks));
                        let f = build_frame(acquired, dt_s, pads, prot, motion, aux);
                        let decision = rolling.tick(f, now, margin);

                        match decision {
                            Decision::Request(_) => engaged = true,
                            Decision::Waiting
                            | Decision::Ready
                            | Decision::Settling
                            | Decision::Stopped(_) => engaged = false,
                        }

                        if matches!(f.protection, Protection::Blocked(_)) {
                            prop_assert!(!matches!(decision, Decision::Request(_)));
                        }
                        if matches!(f.protection, Protection::Available(_))
                            && f.pads == Pads::Invalid
                        {
                            prop_assert!(!matches!(decision, Decision::Request(_)));
                        }

                        if let Decision::Request(current) = decision {
                            let amps = current.as_amps();
                            prop_assert!(amps.is_finite());
                            match f.protection {
                                Protection::Available(bounds) => {
                                    prop_assert!(amps >= bounds.low() && amps <= bounds.high());
                                }
                                Protection::Unloaded => {
                                    prop_assert_eq!(current, Current::ZERO);
                                    prop_assert_eq!(rolling.pitch_target(), None);
                                }
                                Protection::Blocked(_) => {
                                    return Err(TestCaseError::fail(
                                        "Request emitted on Protection::Blocked",
                                    ));
                                }
                            }
                        }

                        if !engaged || matches!(f.protection, Protection::Unloaded) {
                            prop_assert_eq!(rolling.pitch_target(), None);
                        }
                    }
                }
                LifecycleCmd::Expire { delta_ticks } => {
                    let check_now = now.wrapping_add(TickDuration::from_ticks(delta_ticks));
                    if let Some(stop) = rolling.expire(check_now) {
                        prop_assert_eq!(stop, Stop::Timing);
                        engaged = false;
                        prop_assert_eq!(rolling.pitch_target(), None);
                        acquired = check_now;
                        now = check_now;
                    } else if !engaged {
                        prop_assert_eq!(rolling.pitch_target(), None);
                    }
                }
            }
        }
    }
}
