use super::*;
use crate::trail::{AngularVelocity, ObserverInput, Speed, TorqueConstant, VehicleSpeed};

fn base_input() -> SpinupGuardInput {
    SpinupGuardInput {
        dt: VescSeconds::from_seconds(0.002),
        active: true,
        wheelslip: false,
        motor_accel: RpmPerSecond::ZERO,
        landing_phase: LandingPhase::Grounded,
        motor_current_max: Current::from_amps(60.0),
        observer_valid: true,
        slip_imu: Some(LongitudinalSlip::ZERO),
        accel_norm_min: Some(AccelerationG::ONE),
        f_z_world_max: Acceleration::STANDARD_GRAVITY,
        v_board: BoardSpeed::from_meters_per_second(2.0),
        held_dir: 1.0,
        i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(10.0)),
    }
}

#[test]
fn disabled_or_ineligible_leaves_drive_uncapped() {
    let mut guard = TrailUnloadedDriveGuard::new();
    let out = guard.step(
        &TrailConfigV1::DEFAULT,
        SpinupGuardInput {
            wheelslip: true,
            landing_phase: LandingPhase::InAir,
            motor_accel: RpmPerSecond::from_rpm_per_second(20_000.0),
            ..base_input()
        },
    );
    assert!(out.drive_cap_limit.is_none());
    assert!(!out.spinup_cap_active);
    assert!(!out.airborne_cap_active);
    assert!(!out.suppress_ff());
    assert_eq!(out.limit_flags(), TrailLimitMask::EMPTY);
}

#[test]
fn spinup_cap_engages_keeps_pitch_floor_releases_without_duty_clear_and_avoids_chatter() {
    let mut guard = TrailUnloadedDriveGuard::new();
    let cfg = TrailConfigV1 {
        unloaded_spinup_cap_enable: true,
        ..TrailConfigV1::DEFAULT
    };
    let mut input = SpinupGuardInput {
        wheelslip: true,
        motor_accel: RpmPerSecond::from_rpm_per_second(15_000.0),
        ..base_input()
    };

    // Initial ticks clamp forward drive to 25% of 60 A = 15 A pitch-recovery floor.
    for _ in 0..20 {
        let out = guard.step(&cfg, input);
        assert!(out.spinup_cap_active);
        assert!(out.suppress_ff());
        assert!((out.drive_cap_limit.expect("capped").as_amps() - 15.0).abs() < 1e-4);
        assert_eq!(out.limit_flags(), TRAIL_LIMIT_UNLOADED_SPINUP_CAP);
    }

    // Minimum 80 ms dwell holds even if acceleration drops briefly before min dwell completes.
    input.motor_accel = RpmPerSecond::from_rpm_per_second(1_500.0);
    let out_mid = guard.step(&cfg, input);
    assert!(out_mid.spinup_cap_active);
    assert!((out_mid.drive_cap_limit.expect("capped").as_amps() - 15.0).abs() < 1e-4);

    // Continue with low accel while wheelslip STILL remains true (simulating latched RAW_DUTY_CLEAR):
    // after min dwell + accel clear dwell, cap releases via smooth ramp into cooldown.
    for _ in 0..100 {
        let _ = guard.step(&cfg, input);
    }
    let released = guard.step(&cfg, input);
    assert!(released.drive_cap_limit.is_none());
    assert!(!released.spinup_cap_active);

    // Even over a full second later with wheelslip still latched at low accel, no chatter re-triggers.
    for _ in 0..500 {
        let steady = guard.step(&cfg, input);
        assert!(steady.drive_cap_limit.is_none());
        assert!(!steady.spinup_cap_active);
    }

    // Clearing wheelslip re-arms cleanly for the next traction-loss event.
    input.wheelslip = false;
    let _ = guard.step(&cfg, input);
    input.wheelslip = true;
    input.motor_accel = RpmPerSecond::from_rpm_per_second(12_000.0);
    let reengaged = guard.step(&cfg, input);
    assert!(reengaged.spinup_cap_active);
    assert!((reengaged.drive_cap_limit.expect("capped").as_amps() - 15.0).abs() < 1e-4);
}

#[test]
fn airborne_cap_engages_during_in_air_and_ramps_open_on_touchdown() {
    let mut guard = TrailUnloadedDriveGuard::new();
    let cfg = TrailConfigV1 {
        airborne_iq_cap_enable: true,
        ..TrailConfigV1::DEFAULT
    };
    let mut input = SpinupGuardInput {
        landing_phase: LandingPhase::InAir,
        ..base_input()
    };

    let in_air = guard.step(&cfg, input);
    assert!(in_air.airborne_cap_active);
    assert!(!in_air.spinup_cap_active);
    assert!((in_air.drive_cap_limit.expect("capped").as_amps() - 15.0).abs() < 1e-4);
    assert_eq!(in_air.limit_flags(), TRAIL_LIMIT_AIRBORNE_IQ_CAP);

    // Touchdown begins smooth ramp open rather than jumping straight to uncapped on tick 1.
    input.landing_phase = LandingPhase::TouchdownBoost;
    let ramp_start = guard.step(&cfg, input);
    assert!(ramp_start.airborne_cap_active);
    let ramp_a = ramp_start.drive_cap_limit.expect("ramping").as_amps();
    assert!(ramp_a > 15.0 && ramp_a < 60.0);

    for _ in 0..80 {
        let _ = guard.step(&cfg, input);
    }
    let fully_open = guard.step(&cfg, input);
    assert!(!fully_open.airborne_cap_active);
    assert!(fully_open.drive_cap_limit.is_none());
}

#[test]
fn ineligibility_resets_guard_immediately() {
    let mut guard = TrailUnloadedDriveGuard::new();
    let cfg = TrailConfigV1 {
        unloaded_spinup_cap_enable: true,
        ..TrailConfigV1::DEFAULT
    };
    let active = guard.step(
        &cfg,
        SpinupGuardInput {
            wheelslip: true,
            motor_accel: RpmPerSecond::from_rpm_per_second(15_000.0),
            ..base_input()
        },
    );
    assert!(active.spinup_cap_active);

    let cleared = guard.step(
        &cfg,
        SpinupGuardInput {
            active: false,
            wheelslip: true,
            motor_accel: RpmPerSecond::from_rpm_per_second(15_000.0),
            ..base_input()
        },
    );
    assert!(!cleared.spinup_cap_active);
    assert!(cleared.drive_cap_limit.is_none());

    for bad_max in [0.0, -10.0, f32::NAN] {
        let invalid = guard.step(
            &cfg,
            SpinupGuardInput {
                wheelslip: true,
                motor_accel: RpmPerSecond::from_rpm_per_second(15_000.0),
                motor_current_max: Current::from_amps(bad_max),
                ..base_input()
            },
        );
        assert!(invalid.drive_cap_limit.is_none());
        assert!(!invalid.spinup_cap_active);
        assert!(!invalid.suppress_ff());
    }
}

#[test]
fn cap_rebases_when_recovery_floor_increases_during_hold_and_release() {
    let mut guard = TrailUnloadedDriveGuard::new();
    let cfg = TrailConfigV1 {
        airborne_iq_cap_enable: true,
        ..TrailConfigV1::DEFAULT
    };

    // Start in air with 40 A motor max -> 10 A floor.
    let low_floor = guard.step(
        &cfg,
        SpinupGuardInput {
            landing_phase: LandingPhase::InAir,
            motor_current_max: Current::from_amps(40.0),
            ..base_input()
        },
    );
    assert!((low_floor.drive_cap_limit.expect("capped").as_amps() - 10.0).abs() < 1e-4);

    // Motor max increases to 80 A -> 20 A floor while still holding in air.
    let raised_hold = guard.step(
        &cfg,
        SpinupGuardInput {
            landing_phase: LandingPhase::InAir,
            motor_current_max: Current::from_amps(80.0),
            ..base_input()
        },
    );
    assert!((raised_hold.drive_cap_limit.expect("capped").as_amps() - 20.0).abs() < 1e-4);

    // Reset at 10 A floor, then raise motor max on touchdown release so ramp rebases >= 20 A.
    guard.reset();
    let _ = guard.step(
        &cfg,
        SpinupGuardInput {
            landing_phase: LandingPhase::InAir,
            motor_current_max: Current::from_amps(40.0),
            ..base_input()
        },
    );
    let raised_release = guard.step(
        &cfg,
        SpinupGuardInput {
            landing_phase: LandingPhase::TouchdownBoost,
            motor_current_max: Current::from_amps(80.0),
            ..base_input()
        },
    );
    assert!(raised_release.airborne_cap_active);
    assert!(raised_release.drive_cap_limit.expect("ramping").as_amps() > 20.0);
}

#[test]
fn stock_wheelslip_redetection_with_high_accel_during_cooldown_caps_immediately() {
    let mut guard = TrailUnloadedDriveGuard::new();
    let cfg = TrailConfigV1 {
        unloaded_spinup_cap_enable: true,
        ..TrailConfigV1::DEFAULT
    };

    // Trigger capping via stock wheelslip with high acceleration, hold for >= SPINUP_MIN_DWELL_S,
    // then clear stock wheelslip to enter Cooldown.
    for _ in 0..45 {
        let out = guard.step(
            &cfg,
            SpinupGuardInput {
                wheelslip: true,
                motor_accel: RpmPerSecond::from_rpm_per_second(20_000.0),
                ..base_input()
            },
        );
        assert!(out.spinup_cap_active);
    }
    let release = guard.step(
        &cfg,
        SpinupGuardInput {
            wheelslip: false,
            motor_accel: RpmPerSecond::ZERO,
            ..base_input()
        },
    );
    assert!(release.drive_cap_limit.expect("ramping").as_amps() > 15.0);

    // Inside the 250 ms cooldown, re-detecting stock wheelslip with high acceleration must
    // immediately re-enter Capping and clamp to the pitch recovery floor (15 A) on that tick.
    let recapped = guard.step(
        &cfg,
        SpinupGuardInput {
            wheelslip: true,
            motor_accel: RpmPerSecond::from_rpm_per_second(20_000.0),
            ..base_input()
        },
    );
    assert!(recapped.spinup_cap_active);
    assert!((recapped.drive_cap_limit.expect("floored").as_amps() - 15.0).abs() < 1e-4);
}

#[test]
fn overrun_with_low_accel_while_wheelslip_active_does_not_drop_spinup_cap() {
    let mut guard = TrailUnloadedDriveGuard::new();
    let cfg = TrailConfigV1 {
        unloaded_spinup_cap_enable: true,
        ..TrailConfigV1::DEFAULT
    };

    // Hold beyond min dwell with high acceleration so only accel-clear dwell gates release.
    for _ in 0..45 {
        let out = guard.step(
            &cfg,
            SpinupGuardInput {
                wheelslip: true,
                motor_accel: RpmPerSecond::from_rpm_per_second(20_000.0),
                ..base_input()
            },
        );
        assert!(out.spinup_cap_active);
    }

    // A 120 ms overrun tick with low accel while wheelslip remains true must NOT satisfy the
    // 60 ms clear dwell or drop the 15 A floor.
    let overrun = guard.step(
        &cfg,
        SpinupGuardInput {
            dt: VescSeconds::from_seconds(0.120),
            wheelslip: true,
            motor_accel: RpmPerSecond::ZERO,
            ..base_input()
        },
    );
    assert!(overrun.spinup_cap_active);
    assert!((overrun.drive_cap_limit.expect("still floored").as_amps() - 15.0).abs() < 1e-4);

    // Require 60 ms (30 contiguous 2 ms ticks) of sustained low accel after the gap; on
    // completion, start releasing smoothly from the 15 A floor instead of jumping to uncapped.
    for _ in 0..29 {
        let still_holding = guard.step(
            &cfg,
            SpinupGuardInput {
                wheelslip: true,
                motor_accel: RpmPerSecond::ZERO,
                ..base_input()
            },
        );
        assert!((still_holding.drive_cap_limit.expect("holding").as_amps() - 15.0).abs() < 1e-4);
    }
    let dwell_complete = guard.step(
        &cfg,
        SpinupGuardInput {
            wheelslip: true,
            motor_accel: RpmPerSecond::ZERO,
            ..base_input()
        },
    );
    assert!(dwell_complete.spinup_cap_active);
    assert!(
        (dwell_complete
            .drive_cap_limit
            .expect("starts from floor")
            .as_amps()
            - 15.0)
            .abs()
            < 1e-4
    );

    let ramping = guard.step(
        &cfg,
        SpinupGuardInput {
            wheelslip: true,
            motor_accel: RpmPerSecond::ZERO,
            ..base_input()
        },
    );
    assert!(ramping.spinup_cap_active);
    let ramping_a = ramping.drive_cap_limit.expect("ramping open").as_amps();
    assert!(ramping_a > 15.0 && ramping_a < 60.0);
}

#[test]
fn invalid_dt_rearms_partial_accel_clear_dwell() {
    let cfg = TrailConfigV1 {
        unloaded_spinup_cap_enable: true,
        ..TrailConfigV1::DEFAULT
    };
    for bad_dt in [0.0, -0.002, f32::NAN] {
        let mut guard = TrailUnloadedDriveGuard::new();
        for _ in 0..45 {
            let _ = guard.step(
                &cfg,
                SpinupGuardInput {
                    wheelslip: true,
                    motor_accel: RpmPerSecond::from_rpm_per_second(20_000.0),
                    ..base_input()
                },
            );
        }
        // Arm low_accel and advance 29 contiguous 2 ms ticks (0.058 s accumulated).
        for _ in 0..30 {
            let hold = guard.step(
                &cfg,
                SpinupGuardInput {
                    wheelslip: true,
                    motor_accel: RpmPerSecond::ZERO,
                    ..base_input()
                },
            );
            assert!((hold.drive_cap_limit.expect("holding").as_amps() - 15.0).abs() < 1e-4);
        }
        let _ = guard.step(
            &cfg,
            SpinupGuardInput {
                dt: VescSeconds::from_seconds(bad_dt),
                wheelslip: true,
                motor_accel: RpmPerSecond::ZERO,
                ..base_input()
            },
        );
        for _ in 0..2 {
            let next_valid = guard.step(
                &cfg,
                SpinupGuardInput {
                    dt: VescSeconds::from_seconds(0.002),
                    wheelslip: true,
                    motor_accel: RpmPerSecond::ZERO,
                    ..base_input()
                },
            );
            assert!(
                (next_valid
                    .drive_cap_limit
                    .expect("still holding after reset")
                    .as_amps()
                    - 15.0)
                    .abs()
                    < 1e-4,
                "bad_dt={bad_dt:?} must re-arm partial dwell cleanly"
            );
        }
    }
}

#[test]
fn slip_tc_engages_on_bidirectional_snow_slip_and_ramps_back_smoothly() {
    let mut guard = TrailUnloadedDriveGuard::new();
    let cfg = TrailConfigV1 {
        slip_tc_enable: true,
        slip_tc_threshold_m_s2: 0.9,
        slip_tc_derate_max: 0.5,
        ..TrailConfigV1::DEFAULT
    };

    // Dry pavement noise below threshold stays idle.
    for _ in 0..50 {
        let out = guard.step(
            &cfg,
            SpinupGuardInput {
                slip_imu: LongitudinalSlip::try_new(-0.4),
                motor_current_max: Current::from_amps(80.0),
                ..base_input()
            },
        );
        assert!(!out.slip_tc_active);
        assert!(out.drive_cap_limit.is_none());
    }

    // Sustained loose-snow forward wheelspin (-1.35 m/s^2, negative sign like Run 5) engages after 30 ms.
    let mut engaged = UnloadedDriveGuardOutput::default();
    for _ in 0..20 {
        engaged = guard.step(
            &cfg,
            SpinupGuardInput {
                slip_imu: LongitudinalSlip::try_new(-1.35),
                motor_current_max: Current::from_amps(80.0),
                ..base_input()
            },
        );
    }
    assert!(engaged.slip_tc_active);
    assert!(engaged.suppress_ff());
    assert!(engaged.limit_flags().contains(TRAIL_LIMIT_SLIP_TC));
    let cap_a = engaged
        .drive_cap_limit
        .expect("slip TC forward ceiling")
        .as_amps();
    assert!(
        (49.0..=51.0).contains(&cap_a),
        "expected ~50 A derate on 80 A max at 1.5x threshold, got {cap_a}"
    );
    assert!(cap_a >= 15.0);

    // Grip returns: holds for min-hold + clear-dwell, then ramps smoothly back to 80 A.
    let mut prev_cap = cap_a;
    let mut released = false;
    for _ in 0..160 {
        let out = guard.step(
            &cfg,
            SpinupGuardInput {
                slip_imu: LongitudinalSlip::try_new(-0.1),
                motor_current_max: Current::from_amps(80.0),
                ..base_input()
            },
        );
        if let Some(cap) = out.drive_cap_limit {
            assert!(cap.as_amps() + 1e-4 >= prev_cap);
            prev_cap = cap.as_amps();
        } else {
            released = true;
            assert!(!out.slip_tc_active);
            break;
        }
    }
    assert!(released, "slip TC must release smoothly once grip returns");

    // Reverse motoring with reverse wheelspin (v < 0, i_q < 0, slip_imu > 0) also engages.
    let mut rev_engaged = UnloadedDriveGuardOutput::default();
    for _ in 0..20 {
        rev_engaged = guard.step(
            &cfg,
            SpinupGuardInput {
                slip_imu: LongitudinalSlip::try_new(1.35),
                v_board: BoardSpeed::from_meters_per_second(-2.0),
                held_dir: -1.0,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(-10.0)),
                motor_current_max: Current::from_amps(80.0),
                ..base_input()
            },
        );
    }
    assert!(rev_engaged.slip_tc_active);
}

#[test]
fn slip_tc_rejects_root_bogging_braking_skids_freefall_and_missing_slip() {
    let cfg = TrailConfigV1 {
        slip_tc_enable: true,
        slip_tc_threshold_m_s2: 0.9,
        slip_tc_derate_max: 0.5,
        ..TrailConfigV1::DEFAULT
    };

    // 1) Forward root/mud bogging (v > 0, i_q > 0, slip_imu > 0) must not cut drive.
    let mut guard = TrailUnloadedDriveGuard::new();
    for _ in 0..40 {
        let out = guard.step(
            &cfg,
            SpinupGuardInput {
                slip_imu: LongitudinalSlip::try_new(2.5),
                v_board: BoardSpeed::from_meters_per_second(3.0),
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(20.0)),
                ..base_input()
            },
        );
        assert!(!out.slip_tc_active, "root bogging must not trigger slip TC");
    }

    // 2) Forward braking skid (v > 0, i_q < 0) must never trigger slip TC for either slip sign.
    for slip_val in [-2.5_f32, 2.5_f32] {
        let mut brake_guard = TrailUnloadedDriveGuard::new();
        for _ in 0..40 {
            let out = brake_guard.step(
                &cfg,
                SpinupGuardInput {
                    slip_imu: LongitudinalSlip::try_new(slip_val),
                    v_board: BoardSpeed::from_meters_per_second(3.0),
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(-18.0)),
                    ..base_input()
                },
            );
            assert!(
                !out.slip_tc_active,
                "braking skid (slip={slip_val}) must not trigger slip TC"
            );
        }
    }

    // 2b) Near-stop forward braking skid (v = +0.10 m/s or locked v = 0.0 with held_dir = +1.0,
    // i_q = -18 A, slip = +2.5 m/s^2) must NOT arm slip TC.
    for (v_low, held) in [(0.10_f32, 1.0_f32), (0.0_f32, 1.0_f32)] {
        let mut near_stop_guard = TrailUnloadedDriveGuard::new();
        for _ in 0..40 {
            let out = near_stop_guard.step(
                &cfg,
                SpinupGuardInput {
                    slip_imu: LongitudinalSlip::try_new(2.5),
                    v_board: BoardSpeed::from_meters_per_second(v_low),
                    held_dir: held,
                    i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(-18.0)),
                    ..base_input()
                },
            );
            assert!(
                !out.slip_tc_active,
                "near-stop braking skid (v={v_low}, held_dir={held}) must not trigger slip TC"
            );
        }
    }

    // 3) Freefall takeoff (< 0.35 g) inhibits arming even before LandingPhase::InAir latches.
    let mut air_guard = TrailUnloadedDriveGuard::new();
    for _ in 0..40 {
        let out = air_guard.step(
            &cfg,
            SpinupGuardInput {
                slip_imu: LongitudinalSlip::try_new(-2.5),
                accel_norm_min: Some(AccelerationG::from_g(0.20)),
                landing_phase: LandingPhase::Grounded,
                ..base_input()
            },
        );
        assert!(
            !out.slip_tc_active,
            "unloaded freefall (< 0.35 g) must inhibit slip TC arming"
        );
    }

    // 4) Unavailable slip sample (None) stays idle.
    let mut none_guard = TrailUnloadedDriveGuard::new();
    for _ in 0..40 {
        let out = none_guard.step(
            &cfg,
            SpinupGuardInput {
                slip_imu: None,
                ..base_input()
            },
        );
        assert!(!out.slip_tc_active);
    }

    // 5) A valid zero-slip sample is clean evidence and permits the normal clear dwell.
    let mut recovery_guard = TrailUnloadedDriveGuard::new();
    assert!(
        run_slip_tc_until_capped(&mut recovery_guard, &cfg, -2.5),
        "slip should engage before clear evidence arrives"
    );
    let recovered = run_slip_tc_until_recovered(&mut recovery_guard, &cfg, 0.0);
    assert!(recovered, "valid clean evidence should clear the cap");
}

fn run_slip_tc_until_capped(
    guard: &mut TrailUnloadedDriveGuard,
    config: &TrailConfigV1,
    slip: f32,
) -> bool {
    (0..100).any(|_| {
        guard
            .step(
                config,
                SpinupGuardInput {
                    slip_imu: LongitudinalSlip::try_new(slip),
                    ..base_input()
                },
            )
            .slip_tc_active
    })
}

fn run_slip_tc_until_recovered(
    guard: &mut TrailUnloadedDriveGuard,
    config: &TrailConfigV1,
    slip: f32,
) -> bool {
    (0..250).any(|_| {
        !guard
            .step(
                config,
                SpinupGuardInput {
                    slip_imu: LongitudinalSlip::try_new(slip),
                    ..base_input()
                },
            )
            .slip_tc_active
    })
}

#[test]
fn slip_tc_rejects_moving_to_locked_wheel_braking_skid_through_observer() {
    let cfg = TrailConfigV1 {
        slip_tc_enable: true,
        slip_tc_threshold_m_s2: 0.9,
        slip_tc_derate_max: 0.5,
        ..TrailConfigV1::DEFAULT
    };
    let mut obs = crate::trail::LongitudinalLoadObserver::new();
    let mut locked_guard = TrailUnloadedDriveGuard::new();
    for step in 0..80 {
        let v = if step < 25 { 2.5 } else { 0.0 };
        let i_q = if step < 25 { 8.0 } else { -18.0 };
        let obs_out = obs.step(
            &cfg,
            ObserverInput {
                dt: VescSeconds::from_seconds(0.002),
                eligible: true,
                wheelslip: false,
                v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(v)),
                gyro_axle: AngularVelocity::ZERO,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q)),
                torque_constant: TorqueConstant::try_new(0.4).expect("valid torque constant"),
                wheel_radius: crate::trail::WheelRadius::DEFAULT,
            },
        );
        if step >= 25 {
            assert!(obs_out.held_dir.abs() < 1e-4);
        }
        let out = locked_guard.step(
            &cfg,
            SpinupGuardInput {
                observer_valid: obs_out.is_primed(),
                slip_imu: LongitudinalSlip::try_new(if step < 25 { 0.0 } else { 2.5 }),
                v_board: obs_out.v_board,
                held_dir: obs_out.held_dir,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q)),
                ..base_input()
            },
        );
        assert!(
            !out.slip_tc_active,
            "moving-to-locked braking skid at step={step} must not arm slip TC"
        );
    }
}

#[test]
fn slip_tc_rejects_vertical_impact_shocks_and_preserves_pitch_floor() {
    let mut guard = TrailUnloadedDriveGuard::new();
    let cfg = TrailConfigV1 {
        slip_tc_enable: true,
        slip_tc_threshold_m_s2: 0.9,
        slip_tc_derate_max: 0.8,
        ..TrailConfigV1::DEFAULT
    };

    // Sidewalk crack impact (> 1.35 g) followed by 60 ms LPF slip tail must not false-trigger.
    let _ = guard.step(
        &cfg,
        SpinupGuardInput {
            slip_imu: LongitudinalSlip::try_new(-1.5),
            f_z_world_max: Acceleration::from_meters_per_second_squared(1.55 * GRAVITY_M_S2),
            motor_current_max: Current::from_amps(60.0),
            ..base_input()
        },
    );
    for _ in 0..30 {
        let out = guard.step(
            &cfg,
            SpinupGuardInput {
                slip_imu: LongitudinalSlip::try_new(-1.4),
                f_z_world_max: Acceleration::STANDARD_GRAVITY,
                motor_current_max: Current::from_amps(60.0),
                ..base_input()
            },
        );
        assert!(
            !out.slip_tc_active,
            "impact blanking window must block crack-shock false trigger"
        );
    }

    // Severe slip with 80% derate on a 60 A motor still preserves >= 15 A pitch-recovery floor.
    let mut severe = UnloadedDriveGuardOutput::default();
    for _ in 0..40 {
        severe = guard.step(
            &cfg,
            SpinupGuardInput {
                slip_imu: LongitudinalSlip::try_new(-3.0),
                f_z_world_max: Acceleration::STANDARD_GRAVITY,
                motor_current_max: Current::from_amps(60.0),
                ..base_input()
            },
        );
    }
    assert!(severe.slip_tc_active);
    let floor_cap = severe.drive_cap_limit.expect("active floor cap").as_amps();
    assert!(
        (floor_cap - 15.0).abs() < 1e-4,
        "expected 15 A pitch-recovery floor, got {floor_cap}"
    );
}
