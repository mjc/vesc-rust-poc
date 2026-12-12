use super::*;
use crate::trail::{AngularVelocity, Speed, VehicleSpeed};

fn erpm_from_rad_s(omega_e_rad_s: f32) -> ElectricalSpeed {
    ElectricalSpeed::from_revolutions_per_minute(omega_e_rad_s * (60.0 / core::f32::consts::TAU))
}

fn running_observer(v_m_s: f32, r_slow: f32, r_transient: f32) -> ObserverOutput {
    ObserverOutput {
        prime_state: crate::trail::ObserverPrimeState::Primed,
        v_board: BoardSpeed::from_meters_per_second(v_m_s),
        r_raw_vesc: VehicleSpeed::new(Speed::from_meters_per_second(v_m_s)),
        gyro_axle: AngularVelocity::ZERO,
        a_meas_board: Acceleration::ZERO,
        a_free_raw: Acceleration::from_meters_per_second_squared(r_slow + r_transient),
        a_free_board: Acceleration::from_meters_per_second_squared(r_slow + r_transient),
        a_load: Acceleration::from_meters_per_second_squared(r_slow + r_transient),
        r_slow: Acceleration::from_meters_per_second_squared(r_slow),
        r_transient: Acceleration::from_meters_per_second_squared(r_transient),
        confidence: 1.0,
        s_v: 1.0,
        held_dir: if v_m_s >= 0.0 { 1.0 } else { -1.0 },
        propulsion_gain: None,
    }
}

#[test]
fn f1_feedback_first_allocation_preserves_8a_feedback_and_gives_leftover_2a_to_ff() {
    let mut alloc = TrailCurrentAllocator::new();
    let cfg = TrailConfigV1 {
        ff_load_gain: 0.25,
        ff_hit_gain: 0.25,
        ff_slew_a_per_s: 2_000.0,
        ..TrailConfigV1::DEFAULT
    };
    let hw = HardwareHeadroomInput {
        motor_current_limits: DirectionalCurrentLimits::new(
            MotorCurrentLimit::from_amps(10.0),
            MotorCurrentLimit::from_amps(10.0),
        ),
        ..HardwareHeadroomInput::default()
    };
    let observer_sample = running_observer(4.0, 1.0, 1.0);
    let bounds =
        precompute_motor_bounds(&cfg, &hw, observer_sample.v_board, FloatOutBoyMode::Normal);
    let out = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            dt: VescSeconds::from_seconds(0.02),
            i_fb_req: RideCurrent::from_amps(8.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert_f32_eq!(out.i_fb_granted_motor.as_amps(), 8.0);
    assert_f32_eq!(out.i_fb_clip_motor.as_amps(), 0.0);
    assert_f32_eq!(out.optional_granted.as_amps(), 2.0);
    assert_f32_eq!(out.target_motor.as_amps(), 10.0);
}

#[test]
fn f2a_advisory_hv_sheds_ff_while_preserving_core_braking() {
    let mut alloc = TrailCurrentAllocator::new();
    let cfg = TrailConfigV1 {
        ff_load_gain: 0.25,
        ff_hit_gain: 0.25,
        ff_slew_a_per_s: 2_000.0,
        ..TrailConfigV1::DEFAULT
    };
    // Freshly charged resting 20S pack (84.0 V) hits advisory hv_ceil = 86.0 - 2.0 = 84.0 V.
    let hw = HardwareHeadroomInput {
        v_bus: InputVoltage::from_volts(84.0),
        v_hv_start: Voltage::from_volts(86.0),
        electrical_speed: erpm_from_rad_s(400.0),
        motor_current_limits: DirectionalCurrentLimits::new(
            MotorCurrentLimit::from_amps(60.0),
            MotorCurrentLimit::from_amps(60.0),
        ),
        ..HardwareHeadroomInput::default()
    };
    let observer_sample = running_observer(5.0, -2.0, 0.0);
    let bounds =
        precompute_motor_bounds(&cfg, &hw, observer_sample.v_board, FloatOutBoyMode::Normal);
    let out = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            i_fb_req: RideCurrent::from_amps(-30.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert_f32_eq!(out.h_regen, 0.0);
    assert_f32_eq!(out.optional_granted.as_amps(), 0.0);
    assert_f32_eq!(out.i_min_motor.as_amps(), -60.0);
    assert_f32_eq!(out.i_fb_granted_motor.as_amps(), -30.0);
    assert_f32_eq!(out.i_fb_clip_motor.as_amps(), 0.0);

    // BMS CELL_OVER_VOLTAGE alert sheds regen FF without cutting core braking authority.
    let observer_sample = running_observer(5.0, -2.0, 0.0);
    let bounds = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput {
            v_bus: InputVoltage::from_volts(72.0),
            bms_hv_alert: true,
            ..hw
        },
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let bms_out = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            i_fb_req: RideCurrent::from_amps(-30.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert_f32_eq!(bms_out.h_regen, 0.0);
    assert_f32_eq!(bms_out.optional_granted.as_amps(), 0.0);
    assert_f32_eq!(bms_out.i_fb_granted_motor.as_amps(), -30.0);

    // Drive-direction FF stays active even while regen HV margin is exhausted.
    let observer_sample = running_observer(5.0, 1.0, 0.0);
    let bounds =
        precompute_motor_bounds(&cfg, &hw, observer_sample.v_board, FloatOutBoyMode::Normal);
    let drive_out = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            dt: VescSeconds::from_seconds(0.02),
            i_fb_req: RideCurrent::from_amps(10.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert!(drive_out.optional_granted.as_amps() > 0.5);
}

#[test]
fn f2b_enforceable_zero_battery_regen_clamps_both_directions_even_near_standstill() {
    let mut alloc = TrailCurrentAllocator::new();
    let cfg = TrailConfigV1::DEFAULT;
    let hw = HardwareHeadroomInput {
        v_bus: InputVoltage::from_volts(72.0),
        battery_current_limits: DirectionalCurrentLimits::new(
            InputCurrent::from_amps(45.0),
            InputCurrent::ZERO,
        ),
        electrical_speed: erpm_from_rad_s(400.0),
        motor_current_limits: DirectionalCurrentLimits::new(
            MotorCurrentLimit::from_amps(60.0),
            MotorCurrentLimit::from_amps(60.0),
        ),
        ..HardwareHeadroomInput::default()
    };
    for speed in [5.0_f32, 0.25, 0.1] {
        let observer_sample = running_observer(speed, -1.0, 0.0);
        let bounds =
            precompute_motor_bounds(&cfg, &hw, observer_sample.v_board, FloatOutBoyMode::Normal);
        let fwd = alloc.step_with_bounds(
            &cfg,
            &BoundedAllocatorInput {
                i_fb_req: RideCurrent::from_amps(-30.0),
                ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
            },
        );
        assert_f32_eq!(fwd.h_regen, 0.0);
        assert_f32_eq!(fwd.i_min_motor.as_amps(), 0.0);
        assert_f32_eq!(fwd.i_fb_granted_motor.as_amps(), 0.0);
        assert_f32_eq!(fwd.i_fb_clip_motor.as_amps(), 30.0);
        assert_f32_eq!(
            clamp_post_ema_motor_current(MotorCurrent::from_amps(-25.0), &fwd).as_amps(),
            0.0
        );
    }

    // Reverse speed puts braking in the positive motor direction (`i_max_motor == 0.0`).
    let observer_sample = running_observer(-5.0, 1.0, 0.0);
    let bounds = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput {
            electrical_speed: erpm_from_rad_s(-400.0),
            ..hw
        },
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let rev = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            i_fb_req: RideCurrent::from_amps(25.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert_f32_eq!(rev.i_max_motor.as_amps(), 0.0);
    assert_f32_eq!(rev.i_fb_granted_motor.as_amps(), 0.0);
    assert_f32_eq!(rev.i_fb_clip_motor.as_amps(), -25.0);

    // Stock `lo_in_current_min / mod_q` gives zero I_d copper credit on regen.
    let with_id = HardwareHeadroomInput {
        foc_i_d: DCurrent::from_amps(40.0),
        ..hw
    };
    let observer_sample = running_observer(5.0, -1.0, 0.0);
    let bounds = precompute_motor_bounds(
        &cfg,
        &with_id,
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let with_id_out = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            i_fb_req: RideCurrent::from_amps(-15.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert_f32_eq!(with_id_out.i_min_motor.as_amps(), 0.0);
}

#[test]
fn vesc_thermal_envelope_and_accel_dec_preserve_braking() {
    let hw = HardwareHeadroomInput {
        motor_current_limits: DirectionalCurrentLimits::new(
            MotorCurrentLimit::from_amps(100.0),
            MotorCurrentLimit::from_amps(50.0),
        ),
        mosfet_temp: MosfetTemperature::from_degrees_celsius(85.0),
        mosfet_temp_start: TemperatureLimitStart::from_degrees_celsius(85.0),
        mosfet_temp_end: TemperatureLimitEnd::from_degrees_celsius(100.0),
        temp_accel_dec: Ratio::from_ratio_const(0.15),
        battery_current_limits: DirectionalCurrentLimits::new(
            InputCurrent::from_amps(200.0),
            InputCurrent::from_amps(200.0),
        ),
        ..HardwareHeadroomInput::default()
    };
    let bounds = precompute_motor_bounds(
        &TrailConfigV1::DEFAULT,
        &hw,
        BoardSpeed::from_meters_per_second(4.0),
        FloatOutBoyMode::Normal,
    );
    // At 85 °C (accel range 76..88.75 °C), VESC limits drive to ~29.41 A while preserving full -50 A braking.
    assert!((bounds.i_max_motor.as_amps() - 29.411_76).abs() < 0.02);
    assert_f32_eq!(bounds.i_min_motor.as_amps(), -50.0);

    // At midpoint 92.5 °C (base peak 100 * 0.5 = 50 A), common thermal envelope still keeps -50 A braking.
    let mid_bounds = precompute_motor_bounds(
        &TrailConfigV1::DEFAULT,
        &HardwareHeadroomInput {
            mosfet_temp: MosfetTemperature::from_degrees_celsius(92.5),
            ..hw
        },
        BoardSpeed::from_meters_per_second(4.0),
        FloatOutBoyMode::Normal,
    );
    assert_f32_eq!(mid_bounds.i_min_motor.as_amps(), -50.0);
    assert_f32_eq!(mid_bounds.i_max_motor.as_amps(), 0.0);
}

#[test]
fn split_filter_clamps_partial_advisory_collapse_and_sign_disagreement() {
    let mut alloc = TrailCurrentAllocator::new();
    let cfg = TrailConfigV1 {
        ff_load_gain: 0.5,
        ff_hit_gain: 0.0,
        ff_slew_a_per_s: 250.0,
        ..TrailConfigV1::DEFAULT
    };
    // Ramp core EMA up near +8 A while advisory cap is +20 A and FF holds +4 A.
    let mut last = AllocatorOutput::default();
    for _ in 0..80 {
        last = alloc.step_with_bounds(
            &cfg,
            &BoundedAllocatorInput {
                dt: VescSeconds::from_seconds(0.002),
                mode: FloatOutBoyMode::Normal,
                darkride: FloatOutBoyDarkRideState::Upright,
                ff_permitted: FeedforwardPermission::Allowed,
                i_fb_req: RideCurrent::from_amps(8.0),
                observer_valid: true,
                v_board: BoardSpeed::from_meters_per_second(4.0),
                r_slow: Acceleration::from_meters_per_second_squared(1.0),
                r_transient: Acceleration::ZERO,
                s_v: 1.0,
                confidence: 1.0,
                propulsion_gain: PropulsionGain::try_new(0.1),
                ff_derate: 0.0,
                bounds: &PrecomputedMotorBounds {
                    i_min_motor: MotorCurrent::from_amps(-20.0),
                    i_max_motor: MotorCurrent::from_amps(20.0),
                    i_min_ff: MotorCurrent::from_amps(-20.0),
                    i_max_ff: MotorCurrent::from_amps(20.0),
                    ..PrecomputedMotorBounds::default()
                },
            },
        );
    }
    assert!(last.emitted_motor.as_amps() > 11.5);
    assert!(last.optional_granted.as_amps() > 3.5);

    // Partial advisory ceiling reduction (+20 -> +10 A) while enforceable cap stays +20 A:
    // per-tick emitted FF must clamp immediately around core EMA (~+8 A -> max +2 A FF -> <= +10 A).
    let collapsed = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            dt: VescSeconds::from_seconds(0.002),
            mode: FloatOutBoyMode::Normal,
            darkride: FloatOutBoyDarkRideState::Upright,
            ff_permitted: FeedforwardPermission::Allowed,
            i_fb_req: RideCurrent::from_amps(8.0),
            observer_valid: true,
            v_board: BoardSpeed::from_meters_per_second(4.0),
            r_slow: Acceleration::from_meters_per_second_squared(1.0),
            r_transient: Acceleration::ZERO,
            s_v: 1.0,
            confidence: 1.0,
            propulsion_gain: PropulsionGain::try_new(0.1),
            ff_derate: 0.0,
            bounds: &PrecomputedMotorBounds {
                i_min_motor: MotorCurrent::from_amps(-20.0),
                i_max_motor: MotorCurrent::from_amps(20.0),
                i_min_ff: MotorCurrent::from_amps(-10.0),
                i_max_ff: MotorCurrent::from_amps(10.0),
                ..PrecomputedMotorBounds::default()
            },
        },
    );
    assert!(collapsed.emitted_motor.as_amps() <= 10.0 + 1.0e-5);
    assert!(collapsed.optional_granted.as_amps() <= 2.0 + 1.0e-5);

    // Core reverses request to -2 A while filtered core EMA is still positive: FF must zero immediately.
    let reversed = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            dt: VescSeconds::from_seconds(0.002),
            mode: FloatOutBoyMode::Normal,
            darkride: FloatOutBoyDarkRideState::Upright,
            ff_permitted: FeedforwardPermission::Allowed,
            i_fb_req: RideCurrent::from_amps(-2.0),
            observer_valid: true,
            v_board: BoardSpeed::from_meters_per_second(4.0),
            r_slow: Acceleration::from_meters_per_second_squared(1.0),
            r_transient: Acceleration::ZERO,
            s_v: 1.0,
            confidence: 1.0,
            propulsion_gain: PropulsionGain::try_new(0.1),
            ff_derate: 0.0,
            bounds: &PrecomputedMotorBounds::default(),
        },
    );
    assert_f32_eq!(reversed.optional_granted.as_amps(), 0.0);
}

#[test]
fn open_circuit_voltage_estimator_matches_upstream_lag_and_guards_reset() {
    let mut est = OpenCircuitVoltageEstimator::new();
    let dt = VescSeconds::from_seconds(0.002);
    let r_pack = Resistance::from_ohms(0.18);
    // Prime at 83.8 V open circuit.
    let v0 = est.update(
        dt,
        InputVoltage::from_volts(83.8),
        InputCurrent::ZERO,
        r_pack,
    );
    assert_eq!(v0, Some(Voltage::from_volts(83.8)));
    // Apply a 10 A regen step while VESC's 0.02-filtered v_bus has only ticked slightly (~83.836 V after 2 ms).
    let v1 = est
        .update(
            dt,
            InputVoltage::from_volts(83.836),
            InputCurrent::from_amps(-10.0),
            r_pack,
        )
        .expect("valid sample")
        .as_volts();
    // Must NOT drop to ~82.0 V to invent fake regen headroom.
    assert!(v1 > 83.0 && v1 < 83.9, "unexpected OCV jump: {v1}");
    // Invalid sample clears filter priming.
    assert_eq!(
        est.update(
            dt,
            InputVoltage::ZERO,
            InputCurrent::from_amps(-5.0),
            r_pack
        ),
        None
    );
    assert_eq!(
        est.update(
            dt,
            InputVoltage::from_volts(72.0),
            InputCurrent::ZERO,
            r_pack
        ),
        Some(Voltage::from_volts(72.0))
    );
}

#[test]
fn o5_unload_darkride_and_standstill_suppress_optional_ff_cleanly() {
    let mut alloc = TrailCurrentAllocator::new();
    let cfg = TrailConfigV1 {
        ff_load_gain: 0.0,
        ff_hit_gain: 0.3,
        ..TrailConfigV1::DEFAULT
    };
    // Negative transient bump (unload / air): zero negative kick!
    let observer_sample = running_observer(4.0, 0.0, -3.5);
    let bounds = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput::default(),
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let unload = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            i_fb_req: RideCurrent::from_amps(5.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert_f32_eq!(unload.i_hit_ff_req.as_amps(), 0.0);
    assert_f32_eq!(unload.optional_granted.as_amps(), 0.0);

    // Darkride keeps feedback sign flipped properly and forces I_ff == 0.
    let observer_sample = running_observer(4.0, 2.0, 1.0);
    let bounds = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput::default(),
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let dark = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            darkride: FloatOutBoyDarkRideState::Active,
            i_fb_req: RideCurrent::from_amps(12.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert_f32_eq!(dark.i_fb_granted_motor.as_amps(), -12.0);
    assert_f32_eq!(dark.optional_granted.as_amps(), 0.0);

    // Standstill symmetric limits preserve full feedback pushback in both directions.
    let observer_sample = running_observer(0.0, 0.0, 2.0);
    let bounds = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput {
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::from_amps(60.0),
                MotorCurrentLimit::from_amps(25.0),
            ),
            ..HardwareHeadroomInput::default()
        },
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let zero_speed = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            i_fb_req: RideCurrent::from_amps(-45.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert_f32_eq!(zero_speed.i_min_motor.as_amps(), -60.0);
    assert_f32_eq!(zero_speed.i_fb_granted_motor.as_amps(), -45.0);
    assert_f32_eq!(zero_speed.optional_granted.as_amps(), 0.0);
}

#[test]
fn o5_reverse_bump_and_unload_preserve_directional_ff() {
    let cfg = TrailConfigV1 {
        ff_load_gain: 0.0,
        ff_hit_gain: 0.3,
        ..TrailConfigV1::DEFAULT
    };
    // Reverse bump impact (`r_transient < 0`) assists reverse travel (`i_hit_ff_req < 0`),
    // while reverse unload (`r_transient > 0`) stays suppressed at zero.
    let mut rev_alloc = TrailCurrentAllocator::new();
    let mut rev_observer = running_observer(-4.0, 0.0, -3.0);
    rev_observer.held_dir = -1.0;
    let observer_sample = rev_observer;
    let bounds = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput::default(),
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let rev_hit = rev_alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            i_fb_req: RideCurrent::from_amps(-10.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert!(rev_hit.i_hit_ff_req.as_amps() < -5.0);
    assert!(rev_hit.optional_granted.as_amps() < 0.0);

    let observer_sample = ObserverOutput {
        r_transient: Acceleration::from_meters_per_second_squared(3.0),
        ..rev_observer
    };
    let bounds = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput::default(),
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let rev_unload = rev_alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            i_fb_req: RideCurrent::from_amps(-10.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert_f32_eq!(rev_unload.i_hit_ff_req.as_amps(), 0.0);
    assert_f32_eq!(rev_unload.optional_granted.as_amps(), 0.0);
}

#[test]
fn f2b_standstill_and_micro_creep_keep_symmetric_torque_with_zero_regen() {
    let cfg = TrailConfigV1::DEFAULT;
    let motor_60a = DirectionalCurrentLimits::new(
        MotorCurrentLimit::from_amps(60.0),
        MotorCurrentLimit::from_amps(60.0),
    );
    let zero_regen =
        DirectionalCurrentLimits::new(InputCurrent::from_amps(45.0), InputCurrent::ZERO);
    let creep_hw = |omega_e_rad_s| HardwareHeadroomInput {
        v_bus: InputVoltage::from_volts(72.0),
        battery_current_limits: zero_regen,
        electrical_speed: erpm_from_rad_s(omega_e_rad_s),
        foc_flux_linkage: FluxLinkage::from_webers(0.025),
        foc_motor_r: Resistance::from_ohms(0.03),
        motor_current_limits: motor_60a,
        ..HardwareHeadroomInput::default()
    };

    // At electrical standstill (`omega_e = 0`) there is no back-EMF, so both directions
    // discharge the battery through copper loss and retain full balancing authority even
    // when `battery_current_limits.negative() == InputCurrent::ZERO`.
    let standstill = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput {
            v_bus: InputVoltage::from_volts(72.0),
            battery_current_limits: zero_regen,
            electrical_speed: ElectricalSpeed::ZERO,
            motor_current_limits: motor_60a,
            ..HardwareHeadroomInput::default()
        },
        BoardSpeed::ZERO,
        FloatOutBoyMode::Normal,
    );
    assert_f32_eq!(standstill.i_max_motor.as_amps(), 60.0);
    assert_f32_eq!(standstill.i_min_motor.as_amps(), -60.0);

    // Conversely, when battery discharge allowance is zero at electrical standstill, copper loss
    // would draw battery power in either direction, so both drive and brake bounds collapse to 0.
    let zero_discharge_standstill = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput {
            v_bus: InputVoltage::from_volts(72.0),
            battery_current_limits: DirectionalCurrentLimits::new(
                InputCurrent::ZERO,
                InputCurrent::from_amps(20.0),
            ),
            electrical_speed: ElectricalSpeed::ZERO,
            motor_current_limits: motor_60a,
            ..HardwareHeadroomInput::default()
        },
        BoardSpeed::ZERO,
        FloatOutBoyMode::Normal,
    );
    assert_f32_eq!(zero_discharge_standstill.i_max_motor.as_amps(), 0.0);
    assert_f32_eq!(zero_discharge_standstill.i_min_motor.as_amps(), 0.0);

    // Micro-creep at 1 ERPM (~0.105 rad/s, copper losses dominate tiny back-EMF) keeps
    // bidirectional balancing authority instead of dropping off a cliff at `b_mag > 1e-5`,
    // then smoothly tapers to zero once genuine regen capability builds with speed.
    let micro_creep = precompute_motor_bounds(
        &cfg,
        &creep_hw(0.105),
        BoardSpeed::ZERO,
        FloatOutBoyMode::Normal,
    );
    assert_f32_eq!(micro_creep.i_max_motor.as_amps(), 60.0);
    assert_f32_eq!(micro_creep.i_min_motor.as_amps(), -60.0);

    let mid_creep = precompute_motor_bounds(
        &cfg,
        &creep_hw(0.56),
        BoardSpeed::ZERO,
        FloatOutBoyMode::Normal,
    );
    assert!(mid_creep.i_min_motor.as_amps() < 0.0 && mid_creep.i_min_motor.as_amps() > -60.0);

    let full_regen_cap = precompute_motor_bounds(
        &cfg,
        &creep_hw(2.28),
        BoardSpeed::ZERO,
        FloatOutBoyMode::Normal,
    );
    assert_f32_eq!(full_regen_cap.i_min_motor.as_amps(), 0.0);
}

#[test]
fn f2b_electrical_polarity_drives_both_bounds_and_ff_headroom() {
    let cfg = TrailConfigV1::DEFAULT;

    // When axle pitch motion makes observer `v_board_m_s` negative while the motor is still
    // spinning positively (`omega_e_rad_s > 0`), drive vs regen polarity must follow
    // `omega_e_rad_s`: positive drive remains available and negative regen is blocked.
    let cross_sign = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput {
            v_bus: InputVoltage::from_volts(72.0),
            battery_current_limits: DirectionalCurrentLimits::new(
                InputCurrent::from_amps(45.0),
                InputCurrent::ZERO,
            ),
            electrical_speed: erpm_from_rad_s(120.0),
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::from_amps(60.0),
                MotorCurrentLimit::from_amps(60.0),
            ),
            ..HardwareHeadroomInput::default()
        },
        BoardSpeed::from_meters_per_second(-0.3),
        FloatOutBoyMode::Normal,
    );
    assert_f32_eq!(cross_sign.i_max_motor.as_amps(), 60.0);
    assert_f32_eq!(cross_sign.i_min_motor.as_amps(), 0.0);

    // Feedforward power-flow headroom must also follow electrical polarity when `v_board`
    // and `omega_e` temporarily have opposite signs.
    let mut ff_alloc = TrailCurrentAllocator::new();
    let ff_cfg = TrailConfigV1 {
        ff_load_gain: 0.25,
        ff_hit_gain: 0.0,
        ff_slew_a_per_s: 2_000.0,
        ..TrailConfigV1::DEFAULT
    };
    let observer_sample = ObserverOutput {
        prime_state: crate::trail::ObserverPrimeState::Primed,
        v_board: BoardSpeed::from_meters_per_second(-0.35),
        r_slow: Acceleration::from_meters_per_second_squared(-2.0),
        s_v: 1.0,
        confidence: 1.0,
        ..ObserverOutput::default()
    };
    let bounds = precompute_motor_bounds(
        &ff_cfg,
        &HardwareHeadroomInput {
            v_bus: InputVoltage::from_volts(72.0),
            v_hv_start: Voltage::ZERO,
            battery_current_limits: DirectionalCurrentLimits::new(
                InputCurrent::from_amps(40.0),
                InputCurrent::from_amps(5.0),
            ),
            i_batt_unfiltered: InputCurrent::from_amps(-5.0),
            electrical_speed: erpm_from_rad_s(120.0),
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::from_amps(60.0),
                MotorCurrentLimit::from_amps(60.0),
            ),
            ..HardwareHeadroomInput::default()
        },
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let ff_cross = ff_alloc.step_with_bounds(
        &ff_cfg,
        &BoundedAllocatorInput {
            dt: VescSeconds::from_seconds(0.02),
            i_fb_req: RideCurrent::from_amps(-5.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert_f32_eq!(ff_cross.optional_granted.as_amps(), 0.0);
    assert_f32_eq!(ff_cross.h_batt, 0.0);
}

#[test]
fn allocator_voc_override_and_drive_headroom() {
    let cfg = TrailConfigV1 {
        ff_load_gain: 0.5,
        ff_hit_gain: 0.0,
        ff_slew_a_per_s: 250.0,
        ..TrailConfigV1::DEFAULT
    };

    let mut alloc = TrailCurrentAllocator::new();
    let observer_sample = running_observer(4.0, -2.0, 0.0);
    let bounds = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput {
            v_bus: InputVoltage::from_volts(72.0),
            v_oc_est: None,
            v_hv_start: Voltage::from_volts(84.0),
            ..HardwareHeadroomInput::default()
        },
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let out1 = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            dt: VescSeconds::from_seconds(0.02),
            i_fb_req: RideCurrent::from_amps(-10.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert!(out1.h_regen > 0.0);
    for _ in 0..50 {
        let observer_sample = running_observer(4.0, -2.0, 0.0);
        let bounds = precompute_motor_bounds(
            &cfg,
            &HardwareHeadroomInput {
                v_bus: InputVoltage::from_volts(85.0),
                v_oc_est: Some(Voltage::from_volts(72.0)),
                v_hv_start: Voltage::from_volts(84.0),
                ..HardwareHeadroomInput::default()
            },
            observer_sample.v_board,
            FloatOutBoyMode::Normal,
        );
        let _ = alloc.step_with_bounds(
            &cfg,
            &BoundedAllocatorInput {
                dt: VescSeconds::from_seconds(0.02),
                i_fb_req: RideCurrent::from_amps(-10.0),
                ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
            },
        );
    }
    let observer_sample = running_observer(4.0, -2.0, 0.0);
    let bounds = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput {
            v_bus: InputVoltage::from_volts(85.0),
            v_oc_est: None,
            v_hv_start: Voltage::from_volts(84.0),
            ..HardwareHeadroomInput::default()
        },
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let fallback = alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            dt: VescSeconds::from_seconds(0.02),
            i_fb_req: RideCurrent::from_amps(-10.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert_f32_eq!(fallback.h_regen, 0.0);
}

#[test]
fn allocator_clears_drive_ff_on_zero_headroom() {
    let cfg = TrailConfigV1 {
        ff_load_gain: 0.5,
        ff_hit_gain: 0.0,
        ff_slew_a_per_s: 250.0,
        ..TrailConfigV1::DEFAULT
    };

    let mut drive_alloc = TrailCurrentAllocator::new();
    let observer_sample = running_observer(4.0, 1.0, 0.0);
    let bounds = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput {
            i_batt_unfiltered: InputCurrent::from_amps(5.0),
            battery_current_limits: DirectionalCurrentLimits::new(
                InputCurrent::from_amps(45.0),
                InputCurrent::from_amps(35.0),
            ),
            electrical_speed: erpm_from_rad_s(60.0),
            ..HardwareHeadroomInput::default()
        },
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let granted = drive_alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            dt: VescSeconds::from_seconds(0.1),
            i_fb_req: RideCurrent::from_amps(5.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert!(granted.optional_granted.as_amps() > 0.0);
    let observer_sample = running_observer(4.0, 1.0, 0.0);
    let bounds = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput {
            i_batt_unfiltered: InputCurrent::from_amps(45.0),
            battery_current_limits: DirectionalCurrentLimits::new(
                InputCurrent::from_amps(45.0),
                InputCurrent::from_amps(35.0),
            ),
            electrical_speed: erpm_from_rad_s(60.0),
            ..HardwareHeadroomInput::default()
        },
        observer_sample.v_board,
        FloatOutBoyMode::Normal,
    );
    let depleted = drive_alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            i_fb_req: RideCurrent::from_amps(5.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, observer_sample)
        },
    );
    assert_f32_eq!(depleted.optional_granted.as_amps(), 0.0);
}

#[test]
fn allocator_post_slew_core_bound_accel_dec_one_and_rock_spin() {
    let cfg = TrailConfigV1 {
        ff_load_gain: 0.5,
        ff_hit_gain: 0.0,
        ff_slew_a_per_s: 250.0,
        ..TrailConfigV1::DEFAULT
    };

    let mut slew_alloc = TrailCurrentAllocator::new();
    slew_alloc.previous_optional = MotorCurrent::from_amps(5.0);
    let bounded = slew_alloc.step_with_bounds(
        &cfg,
        &BoundedAllocatorInput {
            dt: VescSeconds::from_seconds(0.002),
            mode: FloatOutBoyMode::Normal,
            darkride: FloatOutBoyDarkRideState::Upright,
            ff_permitted: FeedforwardPermission::Allowed,
            i_fb_req: RideCurrent::from_amps(9.0),
            observer_valid: true,
            v_board: BoardSpeed::from_meters_per_second(4.0),
            r_slow: Acceleration::from_meters_per_second_squared(0.2),
            r_transient: Acceleration::ZERO,
            s_v: 1.0,
            confidence: 1.0,
            propulsion_gain: PropulsionGain::try_new(0.1),
            ff_derate: 0.0,
            bounds: &PrecomputedMotorBounds {
                forward_electrical_polarity: true,
                i_min_motor: MotorCurrent::from_amps(-10.0),
                i_max_motor: MotorCurrent::from_amps(10.0),
                i_min_ff: MotorCurrent::from_amps(-10.0),
                i_max_ff: MotorCurrent::from_amps(10.0),
                h_temp: 1.0,
                h_regen: 1.0,
                h_duty: 1.0,
                h_batt_drive: 1.0,
                h_batt_regen: 1.0,
            },
        },
    );
    assert!((bounded.i_fb_granted_motor + bounded.optional_granted).as_amps() <= 10.0001);

    let dec1 = precompute_motor_bounds(
        &TrailConfigV1::DEFAULT,
        &HardwareHeadroomInput {
            mosfet_temp: MosfetTemperature::from_degrees_celsius(80.0),
            mosfet_temp_start: TemperatureLimitStart::from_degrees_celsius(85.0),
            mosfet_temp_end: TemperatureLimitEnd::from_degrees_celsius(100.0),
            temp_accel_dec: Ratio::FULL,
            ..HardwareHeadroomInput::default()
        },
        BoardSpeed::from_meters_per_second(4.0),
        FloatOutBoyMode::Normal,
    );
    assert_f32_eq!(dec1.i_max_motor.as_amps(), 0.0);

    let rock_spin = precompute_motor_bounds(
        &TrailConfigV1::DEFAULT,
        &HardwareHeadroomInput {
            electrical_speed: erpm_from_rad_s(22.5),
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::from_amps(60.0),
                MotorCurrentLimit::from_amps(25.0),
            ),
            ..HardwareHeadroomInput::default()
        },
        BoardSpeed::ZERO,
        FloatOutBoyMode::Normal,
    );
    assert_f32_eq!(rock_spin.i_min_motor.as_amps(), -25.0);
}

#[test]
fn drive_cap_limit_constrains_drive_without_clipping_braking_torque() {
    let cfg = TrailConfigV1::DEFAULT;
    let fwd_capped = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput {
            v_bus: InputVoltage::from_volts(72.0),
            electrical_speed: erpm_from_rad_s(150.0),
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::from_amps(60.0),
                MotorCurrentLimit::from_amps(60.0),
            ),
            battery_current_limits: DirectionalCurrentLimits::new(
                InputCurrent::from_amps(45.0),
                InputCurrent::from_amps(35.0),
            ),
            drive_cap_limit: crate::trail::DriveCapLimit::try_new(15.0),
            ..HardwareHeadroomInput::default()
        },
        BoardSpeed::from_meters_per_second(3.0),
        FloatOutBoyMode::Normal,
    );
    assert_f32_eq!(fwd_capped.i_max_motor.as_amps(), 15.0);
    assert_f32_eq!(fwd_capped.i_min_motor.as_amps(), -60.0);
    assert!(fwd_capped.i_max_ff.as_amps() <= 15.0);

    let rev_capped = precompute_motor_bounds(
        &cfg,
        &HardwareHeadroomInput {
            v_bus: InputVoltage::from_volts(72.0),
            electrical_speed: erpm_from_rad_s(-150.0),
            motor_current_limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::from_amps(60.0),
                MotorCurrentLimit::from_amps(60.0),
            ),
            battery_current_limits: DirectionalCurrentLimits::new(
                InputCurrent::from_amps(45.0),
                InputCurrent::from_amps(35.0),
            ),
            drive_cap_limit: crate::trail::DriveCapLimit::try_new(15.0),
            ..HardwareHeadroomInput::default()
        },
        BoardSpeed::from_meters_per_second(-3.0),
        FloatOutBoyMode::Normal,
    );
    assert_f32_eq!(rev_capped.i_min_motor.as_amps(), -15.0);
    assert_f32_eq!(rev_capped.i_max_motor.as_amps(), 60.0);
}

#[test]
fn authority_regen_sweep_preserves_limits_and_continuity_in_both_directions() {
    let cfg = TrailConfigV1::DEFAULT;
    for sign in [-1.0, 1.0] {
        let mut allocator = TrailCurrentAllocator::new();
        let sample = running_observer(sign * 4.0, 0.0, 0.0);
        let mut previous: Option<(f32, f32)> = None;
        for n in (-1000_i16..=1000).chain((-1000_i16..1000).rev()) {
            let b = 6.0 + f32::from(n) * 0.0001;
            let hw = HardwareHeadroomInput {
                electrical_speed: erpm_from_rad_s(sign * b / 0.018),
                motor_current_limits: DirectionalCurrentLimits::new(
                    MotorCurrentLimit::from_amps(100.0),
                    MotorCurrentLimit::from_amps(100.0),
                ),
                battery_current_limits: DirectionalCurrentLimits::new(
                    InputCurrent::from_amps(45.0),
                    InputCurrent::from_amps(150.0 / 72.0),
                ),
                ..HardwareHeadroomInput::default()
            };
            let bounds =
                precompute_motor_bounds(&cfg, &hw, sample.v_board, FloatOutBoyMode::Normal);
            let out = allocator.step_with_bounds(
                &cfg,
                &BoundedAllocatorInput {
                    i_fb_req: RideCurrent::from_amps(-sign * 100.0),
                    ..BoundedAllocatorInput::normal_test_input(&bounds, sample)
                },
            );
            let cap = out.i_fb_granted_motor.as_amps().abs();
            let emitted = out.emitted_motor.as_amps().abs();
            let peak = cap.min(b / 0.12);
            assert!(b * peak - 0.06 * peak * peak <= 150.001);
            assert!(emitted <= cap + 0.001 && cap > 30.0);
            if let Some((last, command)) = previous {
                assert!((cap - last).abs() < 0.1, "b={b} cap={cap} last={last}");
                if n.abs() < 800 {
                    assert!((emitted - command).abs() < 0.1);
                }
            }
            previous = Some((cap, emitted));
        }
    }
}

#[test]
fn authority_invalid_thermal_evidence_blocks_optional_current_only() {
    let cfg = TrailConfigV1::DEFAULT;
    for hw in [
        HardwareHeadroomInput {
            mosfet_temp: MosfetTemperature::from_degrees_celsius(f32::NAN),
            ..HardwareHeadroomInput::default()
        },
        HardwareHeadroomInput {
            motor_temp_end: TemperatureLimitEnd::from_degrees_celsius(85.0),
            ..HardwareHeadroomInput::default()
        },
    ] {
        let sample = running_observer(3.0, 0.0, 3.0);
        let bounds = precompute_motor_bounds(&cfg, &hw, sample.v_board, FloatOutBoyMode::Normal);
        let out = TrailCurrentAllocator::new().step_with_shaping(
            &cfg,
            &BoundedAllocatorInput {
                i_fb_req: RideCurrent::from_amps(5.0),
                ..BoundedAllocatorInput::normal_test_input(&bounds, sample)
            },
            MotorCurrent::from_amps(4.0),
        );
        assert_f32_eq!(out.i_fb_granted_motor.as_amps(), 5.0);
        assert_eq!(out.optional_granted, MotorCurrent::ZERO);
        assert_f32_eq!(bounds.h_temp, 0.0);
    }
}

#[test]
fn zero_regen_reversal_keeps_the_same_creep_envelope_in_both_directions() {
    let mut last = 60.0;
    for k in 0_i16..=3000 {
        let bounds = |sign: f32| {
            precompute_motor_bounds(
                &TrailConfigV1::DEFAULT,
                &HardwareHeadroomInput {
                    electrical_speed: erpm_from_rad_s(sign * f32::from(k) * 0.001),
                    motor_current_limits: DirectionalCurrentLimits::new(
                        MotorCurrentLimit::from_amps(60.0),
                        MotorCurrentLimit::from_amps(60.0),
                    ),
                    battery_current_limits: DirectionalCurrentLimits::new(
                        InputCurrent::from_amps(45.0),
                        InputCurrent::ZERO,
                    ),
                    ..HardwareHeadroomInput::default()
                },
                BoardSpeed::ZERO,
                FloatOutBoyMode::Normal,
            )
        };
        let forward = bounds(1.0);
        let reverse = bounds(-1.0);
        let braking = -forward.i_min_motor.as_amps();
        assert_f32_eq!(braking, reverse.i_max_motor.as_amps());
        assert_f32_eq!(forward.i_max_motor.as_amps(), 60.0);
        assert_f32_eq!(reverse.i_min_motor.as_amps(), -60.0);
        assert!(
            (0.0..0.3).contains(&(last - braking)),
            "{k} {braking} {last}"
        );
        last = braking;
    }
    assert_f32_eq!(last, 0.0);
}

#[test]
fn opposing_optional_requests_cancel_before_slew() {
    let cfg = TrailConfigV1 {
        ff_load_gain: 0.25,
        ff_hit_gain: 0.0,
        ff_slew_a_per_s: 100.0,
        ..TrailConfigV1::DEFAULT
    };
    for sign in [-1.0, 1.0] {
        let sample = running_observer(sign * 4.0, sign * 2.0, 0.0);
        let bounds = precompute_motor_bounds(
            &cfg,
            &HardwareHeadroomInput::default(),
            sample.v_board,
            FloatOutBoyMode::Normal,
        );
        let input = BoundedAllocatorInput {
            i_fb_req: RideCurrent::from_amps(sign * 20.0),
            ..BoundedAllocatorInput::normal_test_input(&bounds, sample)
        };
        let mut alloc = TrailCurrentAllocator::new();
        alloc.seed_fb_ema_for_test(sign * 20.0);
        for _ in 0..50 {
            let out = alloc.step_with_shaping(&cfg, &input, MotorCurrent::from_amps(-sign * 5.0));
            assert_f32_eq!(out.i_load_ff_req.as_amps(), sign * 5.0);
            assert_f32_eq!(out.emitted_motor.as_amps(), sign * 20.0);
        }
        let released = alloc.step_with_bounds(&cfg, &input);
        assert_f32_eq!(released.emitted_motor.as_amps(), sign * 20.2);
    }
}

#[test]
fn optional_headroom_depends_on_net_direction_and_not_request_split() {
    let cfg = TrailConfigV1 {
        ff_load_gain: 0.25,
        ff_hit_gain: 0.0,
        ff_slew_a_per_s: 10_000.0,
        ..TrailConfigV1::DEFAULT
    };
    for travel in [-1.0, 1.0] {
        for sign in [-1.0, 1.0] {
            for n in (0..=25_u16).rev() {
                let h = f32::from(n) / 100.0;
                let drive = sign * travel > 0.0;
                let bounds = PrecomputedMotorBounds {
                    forward_electrical_polarity: travel > 0.0,
                    h_batt_drive: if drive { h } else { 1.0 },
                    h_batt_regen: if drive { 1.0 } else { h },
                    ..PrecomputedMotorBounds::default()
                };
                let grant = |ff: f32, angle: f32| {
                    let mut allocator = TrailCurrentAllocator::new();
                    allocator.seed_fb_ema_for_test(sign * 24.0);
                    let input = BoundedAllocatorInput {
                        i_fb_req: RideCurrent::from_amps(sign * 24.0),
                        ..BoundedAllocatorInput::normal_test_input(
                            &bounds,
                            running_observer(travel * 4.0, sign * ff * 0.4, 0.0),
                        )
                    };
                    allocator.step_with_shaping(&cfg, &input, MotorCurrent::from_amps(sign * angle))
                };
                let reference = grant(10.0, 0.0);
                for split in [0.0, 5.0, 15.0, -5.0] {
                    let out = grant(split, 10.0 - split);
                    assert!(
                        (out.optional_granted - reference.optional_granted)
                            .as_amps()
                            .abs()
                            < 1.0e-4,
                        "travel={travel} sign={sign} h={h} split={split} grant={:?} reference={:?}",
                        out.optional_granted,
                        reference.optional_granted
                    );
                    assert_f32_eq!(out.h_batt, h);
                }
                assert_f32_eq!(grant(5.0, -5.0).optional_granted.as_amps(), 0.0);
            }
        }
    }
}

#[test]
fn primed_optional_reversal_respects_slew_until_feedback_or_protection_vetoes_it() {
    let cfg = TrailConfigV1 {
        ff_load_gain: 0.25,
        ff_hit_gain: 0.0,
        ff_slew_a_per_s: 100.0,
        ..TrailConfigV1::DEFAULT
    };
    let bounds = PrecomputedMotorBounds::default();
    for sign in [-1.0, 1.0] {
        for hz in [500.0, 620.0, 800.0] {
            let mut alloc = TrailCurrentAllocator::new();
            alloc.seed_fb_ema_for_test(sign * 24.0);
            let input = BoundedAllocatorInput {
                dt: VescSeconds::from_seconds(1.0 / hz),
                i_fb_req: RideCurrent::from_amps(sign * 24.0),
                ..BoundedAllocatorInput::normal_test_input(
                    &bounds,
                    running_observer(sign * 4.0, sign * 4.0, 0.0),
                )
            };
            for _ in 0..85 {
                let _ = alloc.step_with_bounds(&cfg, &input);
            }
            let reverse = MotorCurrent::from_amps(-sign * 20.0);
            for k in 1..=82_u16 {
                let mut protected = alloc;
                let mut crossed = alloc;
                let blocked = protected.step_with_shaping(
                    &cfg,
                    &BoundedAllocatorInput {
                        ff_permitted: FeedforwardPermission::Suppressed,
                        ..input
                    },
                    reverse,
                );
                let opposite = crossed.step_with_shaping(
                    &cfg,
                    &BoundedAllocatorInput {
                        i_fb_req: RideCurrent::from_amps(-sign * 24.0),
                        ..input
                    },
                    reverse,
                );
                assert_eq!(blocked.optional_granted, MotorCurrent::ZERO);
                assert_eq!(opposite.optional_granted, MotorCurrent::ZERO);
                let out = alloc.step_with_shaping(&cfg, &input, reverse);
                let expected = (10.0 - f32::from(k) * 100.0 / hz).max(0.0);
                assert!((sign * out.optional_granted.as_amps() - expected).abs() < 2.0e-5);
                assert!((sign * out.emitted_motor.as_amps() - 24.0 - expected).abs() < 2.0e-5);
            }
        }
    }
}

#[test]
fn generated_optional_sequences_preserve_authority_and_weight_only_feedforward() {
    // Reproducible sequences including abrupt changes to the previous grant's
    // headroom. Compare weighted FF plus angle against an equivalent angle.
    let cfg = TrailConfigV1 {
        ff_load_gain: 0.25,
        ff_hit_gain: 0.0,
        ..TrailConfigV1::DEFAULT
    };
    let mut mixed = TrailCurrentAllocator::new();
    let mut angle_only = TrailCurrentAllocator::new();
    let mut seed = 124_u32;
    let mut unit = || {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        f32::from(seed.to_be_bytes()[0]) / 255.0
    };
    let mut grants = 0;
    for tick in 0..20_000 {
        let lo = MotorCurrent::from_amps(-20.0 - 60.0 * unit());
        let hi = MotorCurrent::from_amps(20.0 + 60.0 * unit());
        let bounds = PrecomputedMotorBounds {
            i_min_motor: lo,
            i_max_motor: hi,
            i_min_ff: lo,
            i_max_ff: hi,
            forward_electrical_polarity: unit() > 0.5,
            h_duty: unit(),
            h_temp: unit(),
            h_regen: unit(),
            h_batt_drive: unit(),
            h_batt_regen: unit(),
        };
        let ff = 40.0 * unit() - 20.0;
        let angle = 40.0 * unit() - 20.0;
        let input = BoundedAllocatorInput {
            i_fb_req: RideCurrent::from_amps(120.0 * unit() - 60.0),
            dt: VescSeconds::from_seconds(0.001 + unit() * 0.002),
            confidence: unit(),
            s_v: unit(),
            ff_derate: unit(),
            observer_valid: tick % 13 != 0,
            ..BoundedAllocatorInput::normal_test_input(
                &bounds,
                running_observer(4.0, ff * 0.4, 0.0),
            )
        };
        let net = angle + ff * input.s_v * input.confidence * (1.0 - input.ff_derate);
        let out = mixed.step_with_shaping(&cfg, &input, MotorCurrent::from_amps(angle));
        let reference = angle_only.step_with_shaping(
            &cfg,
            &BoundedAllocatorInput {
                r_slow: Acceleration::ZERO,
                ..input
            },
            MotorCurrent::from_amps(net),
        );
        let grant = out.optional_granted.as_amps();
        assert!(
            (grant - reference.optional_granted.as_amps()).abs() < 1.0e-4,
            "tick {tick}: {out:?} {reference:?}"
        );
        for feedback in [out.i_fb_granted_motor, out.feedback_ema_motor] {
            assert!(
                grant * feedback.as_amps() >= 0.0
                    && grant.abs() <= 0.5 * feedback.as_amps().abs() + 1.0e-5,
                "tick {tick}: {out:?}"
            );
        }
        assert!((lo..=hi).contains(&out.emitted_motor));
        if !input.observer_valid {
            assert_eq!(out.optional_granted, MotorCurrent::ZERO);
        }
        grants += usize::from(grant.abs() > 0.01);
    }
    assert!(grants > 1000);
}

#[test]
fn partial_headroom_slews_existing_current_but_exhaustion_vetoes_it() {
    let cfg = TrailConfigV1 {
        ff_slew_a_per_s: 100.0,
        ..TrailConfigV1::DEFAULT
    };
    for travel in [-1.0, 1.0] {
        for sign in [-1.0, 1.0] {
            let mut allocator = TrailCurrentAllocator::new();
            allocator.seed_fb_ema_for_test(sign * 24.0);
            let mut grant = |headroom: f32| {
                let drive = travel * sign > 0.0;
                let bounds = PrecomputedMotorBounds {
                    forward_electrical_polarity: travel > 0.0,
                    h_batt_drive: if drive { headroom } else { 1.0 },
                    h_batt_regen: if drive { 1.0 } else { headroom },
                    ..PrecomputedMotorBounds::default()
                };
                let input = BoundedAllocatorInput {
                    i_fb_req: RideCurrent::from_amps(sign * 24.0),
                    ..BoundedAllocatorInput::normal_test_input(
                        &bounds,
                        running_observer(travel * 4.0, 0.0, 0.0),
                    )
                };
                sign * allocator
                    .step_with_shaping(&cfg, &input, MotorCurrent::from_amps(sign * 10.0))
                    .optional_granted
                    .as_amps()
            };
            for _ in 0..55 {
                grant(1.0);
            }
            assert_f32_eq!(grant(1.0), 10.0);
            for n in 1..=45_u16 {
                let expected = (10.0 - 0.2 * f32::from(n)).max(1.04);
                assert!((grant(0.05) - expected).abs() < 1.0e-5);
            }
            assert_f32_eq!(grant(0.0), 0.0);
        }
    }
}
