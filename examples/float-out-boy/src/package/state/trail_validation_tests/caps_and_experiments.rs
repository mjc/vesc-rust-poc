use super::super::*;
use super::{
    calibrated_trail_config, phase3_freefall_imu_sample, phase3_running_state,
    phase3_test_firmware, phase3_with_motor_state, step_phase3_ticks,
};
use crate::package::test_support::sample_all_data_payloads_with_ride_state;
use crate::package::threads::tick_float_out_boy_main_thread_with;
use crate::trail::{
    BoardSpeed, DirectionalMotorCurrent, LongitudinalLoadObserver, ObserverInput, OnlineIdInput,
    TorqueConstant, TrailConfigV1, VehicleSpeed, WorldYawRate,
};
use vescpkg_rs::*;

fn inject_spinup_burst(
    state: &mut FloatOutBoyPackageState,
    mut firmware: vescpkg_rs::test_support::FirmwareTest,
    sample: vescpkg_rs::ImuReadSample,
    tick_ms: &mut u32,
) -> vescpkg_rs::test_support::FirmwareTest {
    for step in 1_u16..=20 {
        let erpm = 2_500.0 + f32::from(step) * 350.0;
        firmware = firmware
            .with_runtime_motor(
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(erpm)),
                VehicleSpeed::new(Speed::from_meters_per_second(3.0)),
                TotalMotorCurrent::new(Current::from_amps(35.0)),
                InputCurrent::new(Current::from_amps(15.0)),
                DutyCycle::new(SignedRatio::from_ratio_const(0.86)),
            )
            .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(35.0)));
        step_phase3_ticks(
            state,
            &firmware,
            sample,
            Angle::from_degrees(-6.0),
            tick_ms,
            1,
        );
    }
    firmware
}

#[test]
fn phase3_unloaded_spinup_cap_limits_drive_preserves_pitch_floor_and_clears_without_duty_drop() {
    let mut firmware = phase3_test_firmware(2_500.0, 3.0, 15.0, 8.0, 0.20, 72.0);
    let cfg = TrailConfigV1 {
        unloaded_spinup_cap_enable: true,
        ..calibrated_trail_config()
    };
    let mut state = phase3_running_state(&firmware, 0.20, cfg);
    let drive_sample =
        crate::package::test_support::stationary_imu_sample(Angle::from_degrees(-6.0));
    let zero_sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    step_phase3_ticks(
        &mut state,
        &firmware,
        zero_sample,
        Angle::ZERO,
        &mut tick_ms,
        40,
    );
    assert!(!state.trail_unloaded_guard_output.spinup_cap_active);
    assert!(state.trail_bounds.i_max_motor.as_amps() > 50.0);

    firmware = inject_spinup_burst(&mut state, firmware, drive_sample, &mut tick_ms);
    assert_eq!(
        state.all_data_payloads().ride_state().wheelslip(),
        FloatOutBoyWheelSlipState::Detected
    );
    assert!(state.trail_unloaded_guard_output.spinup_cap_active);
    assert!((10.0..=20.0).contains(&state.trail_bounds.i_max_motor.as_amps()));
    assert!(state.trail_bounds.i_min_motor.as_amps() <= -50.0);

    let drive_cmd = state
        .run_trail_feel_imu_control_step(
            state.all_data_payloads().ride_state(),
            Angle::from_degrees(-6.0),
            Angle::from_degrees(-6.0),
            AngularVelocity::ZERO,
            VescSeconds::from_seconds(0.002),
        )
        .current()
        .as_amps();
    assert!(drive_cmd > 0.0 && drive_cmd <= 20.0);

    let mut brake_cmd = 0.0_f32;
    for _ in 0..25 {
        brake_cmd = state
            .run_trail_feel_imu_control_step(
                state.all_data_payloads().ride_state(),
                Angle::from_degrees(10.0),
                Angle::from_degrees(10.0),
                AngularVelocity::ZERO,
                VescSeconds::from_seconds(0.002),
            )
            .current()
            .as_amps();
    }
    assert!(brake_cmd < -25.0);

    // Hold constant ERPM while duty stays > 0.86 (RAW_DUTY_CLEAR remains latched above 0.85).
    firmware = firmware.with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(9_500.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(3.0)),
        TotalMotorCurrent::new(Current::from_amps(12.0)),
        InputCurrent::new(Current::from_amps(6.0)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.86)),
    );
    step_phase3_ticks(
        &mut state,
        &firmware,
        zero_sample,
        Angle::ZERO,
        &mut tick_ms,
        160,
    );
    assert_eq!(
        state.all_data_payloads().ride_state().wheelslip(),
        FloatOutBoyWheelSlipState::Detected
    );
    assert!(!state.trail_unloaded_guard_output.spinup_cap_active);
    assert!(state.trail_bounds.i_max_motor.as_amps() > 50.0);

    // Trigger IMU timeout cleanup and confirm unloaded guard state resets cleanly.
    state.trail_unloaded_guard_output = crate::trail::UnloadedDriveGuardOutput {
        drive_cap_limit: crate::trail::DriveCapLimit::try_new(15.0),
        spinup_cap_active: true,
        airborne_cap_active: false,
        slip_tc_active: false,
    };
    state.check_imu_timeout(
        &firmware.motor(),
        TimestampTicks::from_ticks(tick_ms + 5_000),
    );
    assert!(!state.trail_unloaded_guard_output.spinup_cap_active);
    assert!(state.trail_unloaded_guard_output.drive_cap_limit.is_none());
}

#[test]
fn phase3_airborne_iq_cap_ignores_short_glitch_engages_in_air_and_ramps_on_touchdown() {
    let firmware = phase3_test_firmware(2_000.0, 4.0, 15.0, 8.0, 0.25, 72.0);
    // Intentionally keep `gains_enable: false` to verify airborne cap works independently.
    let cfg = TrailConfigV1 {
        gains_enable: false,
        airborne_iq_cap_enable: true,
        ..calibrated_trail_config()
    };
    let mut state = phase3_running_state(&firmware, 0.25, cfg);
    let mut tick_ms = 1_000_u32;
    let freefall_sample = phase3_freefall_imu_sample();
    let grounded_sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);

    step_phase3_ticks(
        &mut state,
        &firmware,
        freefall_sample,
        Angle::ZERO,
        &mut tick_ms,
        10,
    );
    assert_eq!(
        state.trail_landing_output.phase,
        crate::trail::LandingPhase::Grounded
    );
    assert!(!state.trail_unloaded_guard_output.airborne_cap_active);
    assert!(state.trail_bounds.i_max_motor.as_amps() > 50.0);

    step_phase3_ticks(
        &mut state,
        &firmware,
        freefall_sample,
        Angle::ZERO,
        &mut tick_ms,
        25,
    );
    assert_eq!(
        state.trail_landing_output.phase,
        crate::trail::LandingPhase::InAir
    );
    assert!(state.trail_unloaded_guard_output.airborne_cap_active);
    assert!((10.0..=20.0).contains(&state.trail_bounds.i_max_motor.as_amps()));
    assert!(state.trail_bounds.i_min_motor.as_amps() <= -50.0);

    // Mid-air duty pushback / high duty must not disarm the airborne detector or release the cap.
    // Hold 0.90 duty long enough for the 1 Hz duty EMA to exceed duty_pushback_threshold so the
    // runtime genuinely enters PushbackDuty while InAir and keeps the airborne cap active.
    let duty_firmware = firmware.with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_000.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
        TotalMotorCurrent::new(Current::from_amps(15.0)),
        InputCurrent::new(Current::from_amps(8.0)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.90)),
    );
    step_phase3_ticks(
        &mut state,
        &duty_firmware,
        freefall_sample,
        Angle::ZERO,
        &mut tick_ms,
        240,
    );
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackDuty
    );
    assert_eq!(
        state.trail_landing_output.phase,
        crate::trail::LandingPhase::InAir
    );
    assert!(state.trail_unloaded_guard_output.airborne_cap_active);
    assert!((10.0..=20.0).contains(&state.trail_bounds.i_max_motor.as_amps()));

    // Mid-release on touchdown must ramp smoothly after soft ground recovery (150 ms = 75 ticks)
    // rather than snapping immediately to full limits.
    step_phase3_ticks(
        &mut state,
        &duty_firmware,
        grounded_sample,
        Angle::ZERO,
        &mut tick_ms,
        90,
    );
    assert!(state.trail_unloaded_guard_output.airborne_cap_active);
    assert!(
        (16.0..50.0).contains(&state.trail_bounds.i_max_motor.as_amps()),
        "expected intermediate touchdown release cap, got {}",
        state.trail_bounds.i_max_motor.as_amps()
    );

    step_phase3_ticks(
        &mut state,
        &duty_firmware,
        grounded_sample,
        Angle::ZERO,
        &mut tick_ms,
        90,
    );
    assert!(!state.trail_unloaded_guard_output.airborne_cap_active);
    assert!(state.trail_bounds.i_max_motor.as_amps() > 50.0);
}

fn make_observer_shadow_firmware(motor_current_a: f32) -> vescpkg_rs::test_support::FirmwareTest {
    let fw = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_000.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
            TotalMotorCurrent::new(Current::from_amps(motor_current_a)),
            InputCurrent::new(Current::from_amps(motor_current_a * 0.3)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(
            motor_current_a,
        )))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    fw.set_imu_ready(true);
    fw
}

#[test]
fn primary_attitude_requires_independent_evidence_on_every_imu_tick() {
    let mut state =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    state.seed_trail_config(TrailConfigV1 {
        aided_ahrs_enable: true,
        ..TrailConfigV1::DEFAULT
    });
    state
        .all_data_payloads
        .set_ride_state(crate::protocol::FloatOutBoyRideState::new(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
            FloatOutBoySetpointAdjustment::None,
            crate::protocol::FloatOutBoyStopCondition::None,
        ));
    let now = TimestampTicks::from_ticks(1);
    state.record_motor_acquisition(now, now);
    state.trail_observer_output.prime_state = crate::trail::ObserverPrimeState::Primed;
    state.trail_observer_output.v_board = BoardSpeed::from_meters_per_second(3.0);
    let level = make_level_accel_sample(0.0, 1.0);
    // A stale zero residual from the slower loop must not certify the next wheel sample.
    state.trail_unaided_slip = Some(0.0);
    state.trail_shadow_ahrs.seed_from(
        state.balance_filter.orientation(),
        state.balance_filter.configured_gains(),
    );
    for accel in [2.0, -2.0, 6.0, -6.0] {
        state.trail_observer_output.a_meas_board =
            Acceleration::from_meters_per_second_squared(accel);
        for _ in 0..5 {
            state.update_balance_filter(level);
            assert!(state.trail_active_ahrs_orientation.is_none());
        }
        assert!(state.balance_filter.pitch().as_degrees().abs() < 0.0001);
    }
    state.trail_observer_output.a_meas_board = Acceleration::ZERO;
    for vertical in [0.1, 2.0] {
        state.update_balance_filter(make_level_accel_sample(0.0, vertical));
        assert!(state.trail_active_ahrs_orientation.is_none());
    }
    for phase in [
        crate::trail::LandingPhase::InAir,
        crate::trail::LandingPhase::TouchdownBoost,
    ] {
        state.trail_landing_output.phase = phase;
        state.update_balance_filter(level);
        assert!(state.trail_active_ahrs_orientation.is_none());
    }
    state.trail_landing_output.phase = crate::trail::LandingPhase::Grounded;
    for i in 0..50 {
        state.trail_observer_output.a_meas_board =
            Acceleration::from_meters_per_second_squared(if i % 2 == 0 { 0.0 } else { 2.0 });
        state.update_balance_filter(level);
        assert_eq!(state.trail_active_ahrs_orientation.is_some(), i % 2 == 0);
    }
    assert!(state.balance_filter.pitch().as_degrees().abs() < 0.0001);
    state.trail_observer_output.a_meas_board = Acceleration::ZERO;
    state.trail_shadow_ahrs.reset();
    state.update_balance_filter(level);
    assert!(state.trail_active_ahrs_orientation.is_none());
}

#[test]
fn active_aided_ahrs_resists_longitudinal_pitch_washout_and_falls_back_on_wheelslip() {
    let mut aided =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let mut unaided =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let running_state = crate::protocol::FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        crate::protocol::FloatOutBoyStopCondition::None,
    );

    for (st, enable) in [(&mut aided, true), (&mut unaided, false)] {
        let cfg = TrailConfigV1 {
            aided_ahrs_enable: enable,
            aided_ahrs_strength: 1.0,
            ..TrailConfigV1::DEFAULT
        };
        st.seed_trail_config(cfg);
        st.all_data_payloads.set_ride_state(running_state);
        let now = TimestampTicks::from_ticks(1);
        st.record_motor_acquisition(now, now);
        st.trail_observer_output.prime_state = crate::trail::ObserverPrimeState::Primed;
        st.trail_shadow_ahrs.seed_from(
            st.balance_filter.orientation(),
            st.balance_filter.configured_gains(),
        );
        st.trail_observer_output.v_board = BoardSpeed::from_meters_per_second(3.0);
        st.trail_observer_output.a_meas_board =
            Acceleration::from_meters_per_second_squared(0.3 * 9.806_65);
    }

    let sample = make_level_accel_sample(-0.3, 1.0);
    for _ in 0..750 {
        aided.update_balance_filter(sample);
        unaided.update_balance_filter(sample);
    }

    let aided_pitch = aided.balance_filter.pitch().as_degrees();
    let unaided_pitch = unaided.balance_filter.pitch().as_degrees();
    assert!(
        aided_pitch.abs() < 1.0,
        "aided active AHRS should hold level pitch, got {aided_pitch}"
    );
    assert!(
        unaided_pitch > 3.0,
        "unaided active AHRS should wash out under 0.3 g accel, got {unaided_pitch}"
    );

    // Turning on slip_tc_active must bumplessly fall back to unaided updates.
    let pitch_before_fallback = aided.balance_filter.pitch().as_degrees();
    aided.trail_unloaded_guard_output.slip_tc_active = true;
    for _ in 0..250 {
        aided.update_balance_filter(sample);
    }
    assert!(
        aided.balance_filter.pitch().as_degrees() > pitch_before_fallback + 0.5,
        "slip_tc_active must disable kinematic subtraction in active AHRS"
    );
}

fn make_level_accel_sample(lon_g: f32, vert_g: f32) -> vescpkg_rs::ImuReadSample {
    sample_with_pitch_rate(lon_g, vert_g, AngularVelocity::ZERO)
}

fn sample_with_pitch_rate(
    lon_g: f32,
    vert_g: f32,
    rate: AngularVelocity,
) -> vescpkg_rs::ImuReadSample {
    use vescpkg_rs::{
        AccelerationG, ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ,
        ImuAngularRate, ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw,
        ImuMagneticField, ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ, ImuReadSample,
        MagneticFluxDensity,
    };
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(lon_g)),
            ImuAccelerationY::new(AccelerationG::from_g(0.0)),
            ImuAccelerationZ::new(AccelerationG::from_g(vert_g)),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(vescpkg_rs::AngularVelocity::ZERO),
            ImuAngularRatePitch::new(rate),
            ImuAngularRateYaw::new(vescpkg_rs::AngularVelocity::ZERO),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::ZERO),
            ImuMagneticFieldY::new(MagneticFluxDensity::ZERO),
            ImuMagneticFieldZ::new(MagneticFluxDensity::ZERO),
        ),
        VescSeconds::from_seconds(0.002),
    )
}

fn prime_running_trail_state(
    state: &mut FloatOutBoyPackageState,
    fw: &vescpkg_rs::test_support::FirmwareTest,
    tick_ms: &mut u32,
) {
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let zero_sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    fw.set_imu_acceleration(zero_sample.acceleration());
    for _ in 0..40 {
        *tick_ms += 20;
        let _ = tick_float_out_boy_main_thread_with(
            state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(*tick_ms),
        );
        state.handle_imu_control_sample_with_inputs(
            zero_sample,
            Angle::ZERO,
            Angle::ZERO,
            &fw.motor(),
            TimestampTicks::from_ticks(*tick_ms),
        );
    }
    assert!(state.trail_observer_output.is_primed());
}

#[test]
fn stalled_motor_expires_at_fifteen_ms_and_reseeds_after_generation_change() {
    let mut state =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let fw = make_observer_shadow_firmware(15.0);
    let mut tick = 1000;
    prime_running_trail_state(&mut state, &fw, &mut tick);
    let sample = make_level_accel_sample(0.0, 1.0);
    state.trail_applied_optional_angle = Angle::from_degrees(3.0);
    // Stale motor evidence may never relax the most recent hardware envelope.
    state.trail_bounds.i_max_motor = MotorCurrent::from_amps(0.75);
    state.trail_bounds.i_min_motor = MotorCurrent::from_amps(-0.5);
    for delta in [16, 33, 48, 65, 81, 98, 114, 130, 146, 150, 151] {
        state.handle_imu_control_sample_with_inputs(
            sample,
            Angle::ZERO,
            Angle::ZERO,
            &fw.motor(),
            TimestampTicks::from_ticks(tick + delta),
        );
        assert_eq!(state.trail_inputs_fresh(), delta <= 150);
        assert!((-0.5..=0.75).contains(&fw.commanded_current().current().as_amps()));
        if delta > 150 {
            assert_eq!(
                state.trail_allocator_output.optional_granted,
                MotorCurrent::ZERO
            );
        }
    }
    assert!(!state.trail_observer_output.is_primed());
    assert!(state.trail_imu_exp_output.slip_imu.is_none());
    assert!(state.trail_active_ahrs_orientation.is_none());
    assert!(state.trail_previous_iq.is_none());
    let now = TimestampTicks::from_ticks(tick + 160);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let _ = tick_float_out_boy_main_thread_with(
        &mut state,
        &fw.telemetry(),
        &fw.imu(),
        &fw.motor(),
        adc,
        adc,
        now,
    );
    assert_eq!(state.trail_applied_optional_angle, Angle::ZERO);
    assert!(state.trail_motor_sample.unwrap().interval.is_none());
    assert!(state.trail_inputs_fresh());
    state.trail_config_revision = state.trail_config_revision.wrapping_add(1);
    assert!(!state.trail_inputs_fresh());
    let next = TimestampTicks::from_ticks(tick + 180);
    state.record_motor_acquisition(next, next);
    assert!(state.trail_inputs_fresh() && !state.trail_observer_output.is_primed());
}

#[test]
fn rejecting_stale_imu_preserves_motor_acquisition_age_for_telemetry() {
    let mut state =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let fw = make_observer_shadow_firmware(15.0);
    let mut tick = 1_000;
    prime_running_trail_state(&mut state, &fw, &mut tick);
    state.reject_stale_trail_imu();

    assert!(!state.trail_inputs_fresh());
    assert!(!state.trail_observer_output.is_primed());
    let telemetry = state.take_trail_telemetry_snapshot(TimestampTicks::from_ticks(tick + 30));
    assert_eq!(telemetry.motor_sample_age_ms, 3);
}

#[test]
fn slip_tc_runs_imu_experiment_and_reacquires_after_traction_returns() {
    let mut state =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let cfg = TrailConfigV1 {
        slip_tc_enable: true,
        slip_tc_threshold_m_s2: 0.9,
        slip_tc_derate_max: 0.5,
        ..TrailConfigV1::DEFAULT
    };
    state.seed_trail_config(cfg);

    let mut fw = make_observer_shadow_firmware(15.0);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let zero_sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;
    prime_running_trail_state(&mut state, &fw, &mut tick_ms);

    // Forward wheel-bogging mismatch (slip_imu > 0 while motoring forward) must NOT cut drive.
    fw.set_imu_acceleration(make_level_accel_sample(-0.20, 1.0).acceleration());
    for _ in 0..40 {
        tick_ms += 20;
        let _ = tick_float_out_boy_main_thread_with(
            &mut state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(tick_ms),
        );
        state.handle_imu_control_sample_with_inputs(
            zero_sample,
            Angle::ZERO,
            Angle::ZERO,
            &fw.motor(),
            TimestampTicks::from_ticks(tick_ms),
        );
        assert!(
            !state.trail_unloaded_guard_output.slip_tc_active,
            "forward bogging (slip_imu > 0) must not trigger slip TC; slip={}",
            state.trail_imu_exp_output.slip_imu_mps2
        );
    }

    // Forward wheelspin (wheel accelerating +3.5 m/s^2 while chassis stays level => slip_imu < -0.9)
    // engages Slip TC via the internal aided shadow AHRS.
    fw.set_imu_acceleration(zero_sample.acceleration());
    let mut v_wheel = 4.0_f32;
    let mut saw_slip_tc = false;
    for _ in 0..100 {
        tick_ms += 20;
        v_wheel += 3.5 * 0.002;
        fw = fw.with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(v_wheel * 500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(v_wheel)),
            TotalMotorCurrent::new(Current::from_amps(15.0)),
            InputCurrent::new(Current::from_amps(4.5)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.25)),
        );
        let _ = tick_float_out_boy_main_thread_with(
            &mut state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(tick_ms),
        );
        state.handle_imu_control_sample_with_inputs(
            zero_sample,
            Angle::ZERO,
            Angle::ZERO,
            &fw.motor(),
            TimestampTicks::from_ticks(tick_ms),
        );
        if state.trail_unloaded_guard_output.slip_tc_active {
            saw_slip_tc = true;
            break;
        }
    }
    assert!(
        saw_slip_tc,
        "slip TC should engage from forward wheelspin; slip_imu={}",
        state.trail_imu_exp_output.slip_imu_mps2
    );
    assert!(
        state.trail_shadow_ahrs_output.valid,
        "shadow AHRS must run internally to keep slip_imu free of tilt washout"
    );
    let tel = state.take_trail_telemetry_snapshot(TimestampTicks::from_ticks(tick_ms));
    assert!(
        tel.limit_mask
            .contains(float_out_boy_protocol::trail_telemetry::TRAIL_LIMIT_SLIP_TC),
        "telemetry limit_mask must include TRAIL_LIMIT_SLIP_TC"
    );

    // Once traction returns, shadow AHRS must reacquire clean slip evidence even while
    // Slip TC remains active. Otherwise the cap suppresses the evidence needed to release it.
    fw.set_imu_acceleration(zero_sample.acceleration());
    run_clean_traction_recovery(&mut state, fw, adc, zero_sample, tick_ms, v_wheel);
    assert_clean_traction_reacquired(&state);
}

fn assert_clean_traction_reacquired(state: &FloatOutBoyPackageState) {
    assert!(
        state.trail_shadow_ahrs_output.valid,
        "shadow AHRS reacquires after stock wheelslip clears"
    );
    assert!(
        state.trail_imu_exp_output.slip_imu.is_some(),
        "fresh aided slip evidence must return while Slip TC is active"
    );
    assert!(
        !state.trail_unloaded_guard_output.slip_tc_active,
        "Slip TC releases after sustained clean traction evidence"
    );
}

fn run_clean_traction_recovery(
    state: &mut FloatOutBoyPackageState,
    mut fw: vescpkg_rs::test_support::FirmwareTest,
    adc: AdcVoltage,
    sample: vescpkg_rs::ImuReadSample,
    mut tick_ms: u32,
    wheel_speed_m_s: f32,
) {
    for _ in 0..140 {
        tick_ms += 20;
        fw = fw.with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(wheel_speed_m_s * 500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(wheel_speed_m_s)),
            TotalMotorCurrent::new(Current::from_amps(15.0)),
            InputCurrent::new(Current::from_amps(4.5)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.25)),
        );
        let _ = tick_float_out_boy_main_thread_with(
            state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(tick_ms),
        );
        state.handle_imu_control_sample_with_inputs(
            sample,
            Angle::ZERO,
            Angle::ZERO,
            &fw.motor(),
            TimestampTicks::from_ticks(tick_ms),
        );
    }
}

#[test]
fn slip_tc_alone_arms_landing_detector_and_inhibits_freefall_takeoff() {
    let mut state =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let cfg = TrailConfigV1 {
        gains_enable: false,
        airborne_iq_cap_enable: false,
        early_hv_pushback_enable: false,
        slip_tc_enable: true,
        slip_tc_threshold_m_s2: 0.9,
        slip_tc_derate_max: 0.5,
        ..TrailConfigV1::DEFAULT
    };
    state.seed_trail_config(cfg);

    let mut fw = make_observer_shadow_firmware(15.0);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let mut tick_ms = 1_000_u32;
    prime_running_trail_state(&mut state, &fw, &mut tick_ms);

    let air_sample = make_level_accel_sample(0.0, 0.10);
    fw.set_imu_acceleration(air_sample.acceleration());
    let mut v_wheel = 4.0_f32;
    for _ in 0..30 {
        tick_ms += 10;
        v_wheel += 0.08;
        fw = fw.with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(v_wheel * 500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(v_wheel)),
            TotalMotorCurrent::new(Current::from_amps(15.0)),
            InputCurrent::new(Current::from_amps(4.5)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.25)),
        );
        state.handle_imu_control_sample_with_inputs(
            air_sample,
            Angle::ZERO,
            Angle::ZERO,
            &fw.motor(),
            TimestampTicks::from_ticks(tick_ms),
        );
        let _ = tick_float_out_boy_main_thread_with(
            &mut state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(tick_ms),
        );
        assert!(
            !state.trail_unloaded_guard_output.slip_tc_active,
            "slip TC must stay inhibited during freefall takeoff"
        );
    }
    assert_eq!(
        state.trail_landing_output.phase,
        crate::trail::LandingPhase::InAir,
        "slip_tc_enable alone must keep TrailLandingDetector active"
    );
}

fn drive_online_id_to_true_ka(
    state: &mut FloatOutBoyPackageState,
    cfg: &TrailConfigV1,
    wheel_radius_m: f32,
    k_t: f32,
    true_k_a: f32,
) {
    let wheel_radius = crate::trail::WheelRadius::try_new(wheel_radius_m).expect("radius");
    let dt_s = 0.002_f32;
    let mut obs_sim = LongitudinalLoadObserver::new();
    let mut v_m_s = 2.0_f32;
    for step in 0_u16..3_000 {
        let t = f32::from(step) * dt_s;
        let i_q = 14.0 + 18.0 * (2.4 * t).sin();
        v_m_s = (v_m_s + (true_k_a * i_q - 0.18) * dt_s).clamp(1.0, 8.0);
        let obs = obs_sim.step(
            cfg,
            ObserverInput {
                dt: VescSeconds::from_seconds(dt_s),
                eligible: true,
                wheelslip: false,
                v_vesc: VehicleSpeed::new(Speed::from_meters_per_second(v_m_s)),
                gyro_axle: AngularVelocity::ZERO,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q)),
                torque_constant: TorqueConstant::try_new(k_t).expect("valid torque constant"),
                wheel_radius,
            },
        );
        state.trail_online_id_output = state.trail_online_id.step(
            cfg,
            OnlineIdInput {
                dt: VescSeconds::from_seconds(dt_s),
                eligible: true,
                observer_valid: obs.is_primed(),
                wheelslip: false,
                v_board: obs.v_board,
                a_meas_board: obs.a_meas_board,
                held_dir: obs.held_dir,
                i_q_meas: DirectionalMotorCurrent::new(Current::from_amps(i_q)),
                torque_constant: TorqueConstant::try_new(k_t).expect("valid torque constant"),
                wheel_radius,
                yaw_rate: WorldYawRate::ZERO,
                roll: Angle::ZERO,
                f_z_world_max: Some(Acceleration::STANDARD_GRAVITY),
                slip_imu: Some(crate::trail::LongitudinalSlip::ZERO),
                ..OnlineIdInput::default()
            },
        );
    }
}

#[test]
fn auto_calibrate_ka_alone_runs_slip_gate_syncs_ff_gain_and_persists_when_parked() {
    let mut state =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let wheel_radius_m = 0.1325_f32;
    let k_t = 0.62775_f32;
    let cfg = TrailConfigV1 {
        slip_tc_enable: false,
        aided_ahrs_enable: false,
        auto_calibrate_ka_enable: true,
        wheel_radius_m,
        torque_constant_nm_per_a: k_t,
        mass_kg: 120.0,
        ff_load_gain: 0.25,
        ff_hit_gain: 0.0,
        ..TrailConfigV1::DEFAULT
    };
    state.seed_trail_config(cfg);

    let mut fw = make_observer_shadow_firmware(15.0);
    let mut tick_ms = 1_000_u32;
    prime_running_trail_state(&mut state, &fw, &mut tick_ms);
    assert!(state.trail_shadow_ahrs_output.valid);
    assert!(state.trail_imu_exp_output.slip_imu.is_some());

    let true_k_a = 0.059_f32;
    drive_online_id_to_true_ka(&mut state, &cfg, wheel_radius_m, k_t, true_k_a);
    let learned_ka = state
        .trail_online_id
        .active_propulsion_gain(&cfg)
        .expect("calibrated active_propulsion_gain");
    let uncalibrated_ka = k_t / (wheel_radius_m * cfg.mass_kg);
    assert!((learned_ka.as_m_s2_per_a() - true_k_a).abs() < 0.015);
    let plant = state.trail_plant_params(&cfg);
    let resolved_ka = state
        .trail_effective_propulsion_gain(&cfg, plant)
        .expect("resolved effective gain");
    assert_f32_eq!(resolved_ka.as_m_s2_per_a(), learned_ka.as_m_s2_per_a());
    assert!((resolved_ka.as_m_s2_per_a() - uncalibrated_ka).abs() > 0.01);

    // Stopping the board preserves converged k_a in parked telemetry for QML Use Learned.
    fw = fw.with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(0.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(0.0)),
        TotalMotorCurrent::new(Current::from_amps(0.0)),
        InputCurrent::new(Current::from_amps(0.0)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
    );
    let no_foot = AdcVoltage::new(Voltage::from_volts(0.0));
    for _ in 0..160 {
        tick_ms += 20;
        let _ = tick_float_out_boy_main_thread_with(
            &mut state,
            &fw.telemetry(),
            &fw.imu(),
            &fw.motor(),
            no_foot,
            no_foot,
            TimestampTicks::from_ticks(tick_ms),
        );
    }
    assert_ne!(
        state.all_data_payloads.ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
    assert!(state.trail_online_id_output.rls_valid);
    assert!((state.trail_online_id_output.rls_k_a_est - true_k_a).abs() < 0.008);
    let parked_tel = state.take_trail_telemetry_snapshot(TimestampTicks::from_ticks(tick_ms));
    assert!(
        parked_tel
            .experiments_valid_mask
            .contains(float_out_boy_protocol::trail_telemetry::TRAIL_EXP_RLS_VALID)
    );

    // 4) Changing inherited VESC motor config (wheel diameter) while parked resets online ID
    // and immediately clears cached telemetry validity when wheel_radius_m == 0.0 (auto).
    let mut auto_plant_cfg = cfg;
    auto_plant_cfg.wheel_radius_m = 0.0;
    auto_plant_cfg.torque_constant_nm_per_a = 0.0;
    state.seed_trail_config(auto_plant_cfg);
    let initial_plant = state.trail_plant_params(&auto_plant_cfg);
    drive_online_id_to_true_ka(
        &mut state,
        &auto_plant_cfg,
        initial_plant.wheel_radius.as_meters(),
        initial_plant.torque_constant.as_nm_per_a(),
        true_k_a,
    );
    state.trail_online_id_output = state.trail_online_id.persisted_output(&auto_plant_cfg);
    assert!(state.trail_online_id_output.rls_valid);

    let mut refreshed_motor = state.motor_config;
    refreshed_motor.wheel_radius = crate::trail::WheelRadius::try_new(0.16);
    state
        .finish_aux_motor_config_refresh(refreshed_motor, TimestampTicks::from_ticks(tick_ms + 50));
    assert!(!state.trail_online_id_output.rls_valid);
    let post_refresh_tel =
        state.take_trail_telemetry_snapshot(TimestampTicks::from_ticks(tick_ms + 60));
    assert!(
        !post_refresh_tel
            .experiments_valid_mask
            .contains(float_out_boy_protocol::trail_telemetry::TRAIL_EXP_RLS_VALID)
    );
}

#[test]
fn c14_trail_feel_airborne_pushback_immunity_from_contact_observer() {
    let fw = phase3_test_firmware(2_000.0, 4.0, 15.0, 8.0, 0.25, 72.0);
    let freefall = phase3_freefall_imu_sample();
    let mut tf_ref = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let mut tf_pert = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let tf_cfg = calibrated_trail_config();
    tf_ref.seed_trail_config(tf_cfg);
    tf_pert.seed_trail_config(tf_cfg);

    let duty_fw = phase3_with_motor_state(fw, 2_000.0, 4.0, 15.0, 8.0, 0.90);
    let (mut t1, mut t2) = (0_u32, 0_u32);
    step_phase3_ticks(&mut tf_ref, &duty_fw, freefall, Angle::ZERO, &mut t1, 25);
    step_phase3_ticks(&mut tf_pert, &duty_fw, freefall, Angle::ZERO, &mut t2, 25);
    tf_pert.trail_contact.reset();
    step_phase3_ticks(&mut tf_ref, &duty_fw, freefall, Angle::ZERO, &mut t1, 30);
    step_phase3_ticks(&mut tf_pert, &duty_fw, freefall, Angle::ZERO, &mut t2, 30);

    assert_f32_eq!(
        tf_ref.balance_loop.balance_current.current().as_amps(),
        tf_pert.balance_loop.balance_current.current().as_amps()
    );
    assert_f32_eq!(
        tf_ref.all_data_payloads().setpoints().board().as_degrees(),
        tf_pert.all_data_payloads().setpoints().board().as_degrees()
    );
    assert_eq!(tf_ref.trail_landing_output, tf_pert.trail_landing_output);
    assert_eq!(tf_ref.trail_setpoint_output, tf_pert.trail_setpoint_output);
    assert_eq!(
        tf_ref.trail_shadow_ahrs_output,
        tf_pert.trail_shadow_ahrs_output
    );
    assert_eq!(
        tf_ref.trail_online_id_output,
        tf_pert.trail_online_id_output
    );
}

#[test]
fn c14_cmd47_cmd48_independence_reset_generation_and_landing_parity() {
    use float_out_boy_protocol::trail_contact::{
        ContactRegime, TrailContactTelemetryV1, encode_trail_contact_telemetry_request,
    };
    use float_out_boy_protocol::trail_telemetry::{TRAIL_EXP_CONTACT_VALID, TrailTelemetryV1};

    let fw = phase3_test_firmware(2_000.0, 4.0, 15.0, 8.0, 0.25, 72.0);
    let grounded = make_level_accel_sample(0.0, 1.0);
    let freefall = phase3_freefall_imu_sample();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let cfg = calibrated_trail_config();
    state.seed_trail_config(cfg);

    let mut tick = 0_u32;
    step_phase3_ticks(&mut state, &fw, grounded, Angle::ZERO, &mut tick, 15);
    step_phase3_ticks(&mut state, &fw, freefall, Angle::ZERO, &mut tick, 30);
    assert_eq!(
        state.trail_landing_output.phase,
        crate::trail::LandingPhase::InAir
    );
    assert_eq!(state.trail_contact_output.regime, ContactRegime::Airborne);

    // Poll cmd 47 first: must report TRAIL_EXP_CONTACT_VALID without draining cmd 48 accumulators.
    let mut replies47 = std::vec::Vec::new();
    let mut now = || TimestampTicks::from_ticks(tick);
    assert!(state.handle_packet_with_telemetry(
        &fw.telemetry(),
        &mut now,
        &mut |b| {
            replies47.push(b.to_vec());
            true
        },
        &[crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, 47],
    ));
    let t47 = TrailTelemetryV1::decode_response(&replies47[0]).expect("cmd 47 decodes");
    assert!(t47.experiments_valid_mask.contains(TRAIL_EXP_CONTACT_VALID));

    let mut replies48 = std::vec::Vec::new();
    assert!(state.handle_packet_with_telemetry(
        &fw.telemetry(),
        &mut now,
        &mut |b| {
            replies48.push(b.to_vec());
            true
        },
        &encode_trail_contact_telemetry_request(),
    ));
    let t48 = TrailContactTelemetryV1::decode_response(&replies48[0]).expect("cmd 48 decodes");
    assert_eq!(t48.interval_sample_count, 45);
    assert_eq!(t48.airborne_episodes, 1);

    // Disengage through multiple Ready idle ticks -> reset_generation advances strictly once.
    state.all_data_payloads.set_ride_state(
        state
            .all_data_payloads()
            .ride_state()
            .with_run_state(FloatOutBoyRunState::Ready),
    );
    step_phase3_ticks(&mut state, &fw, grounded, Angle::ZERO, &mut tick, 5);
    assert_eq!(state.trail_contact_telemetry.reset_generation(), 1);
}

#[test]
fn duty_threshold_sheds_optional_current_but_keeps_scheduled_feedback() {
    let fw = phase3_test_firmware(2500.0, 4.0, 15.0, 8.0, 0.2, 72.0);
    let mut state = phase3_running_state(&fw, 0.2, TrailConfigV1::DEFAULT);
    let now = TimestampTicks::from_ticks(1);
    state.record_motor_acquisition(now, now);
    state.trail_observer_output.prime_state = crate::trail::ObserverPrimeState::Primed;
    state.trail_observer_output.v_board = BoardSpeed::from_meters_per_second(4.0);
    state.trail_gain_target.m_p = 1.25;
    state.trail_gain_target.m_r = 1.2;
    state.trail_applied_optional_angle = Angle::from_degrees(0.25);
    state.balance_loop.softstart_pid_limit = MotorCurrent::from_amps(500.0);
    let threshold = state.serialized_config.duty_pushback_threshold();
    for duty in [Ratio::from_ratio_const(0.2), threshold] {
        state.motor_duty_raw = duty;
        state.run_trail_feel_imu_control_step(
            state.all_data_payloads.ride_state(),
            Angle::from_degrees(-1.0),
            Angle::ZERO,
            AngularVelocity::ZERO,
            VescSeconds::from_seconds(0.002),
        );
        let alloc = state.trail_allocator_output;
        assert_eq!(alloc.applied_gains, state.trail_gains.current_output());
        assert!(alloc.applied_gains.m_p > 1.0 && alloc.applied_gains.m_r > 1.0);
        if duty == threshold {
            assert_eq!(alloc.shaping_request, MotorCurrent::ZERO);
            assert_eq!(alloc.optional_granted, MotorCurrent::ZERO);
        } else {
            assert!(alloc.shaping_request.as_amps() > 0.0);
        }
    }
}

#[test]
fn wheel_gain_dropout_decays_during_motor_stall_and_recovers_without_a_step() {
    let fw = phase3_test_firmware(2500.0, 4.0, 15.0, 8.0, 0.2, 72.0);
    let mut state = phase3_running_state(&fw, 0.2, TrailConfigV1::DEFAULT);
    let now = TimestampTicks::from_ticks(1);
    state.balance_loop.softstart_pid_limit = MotorCurrent::from_amps(500.0);
    let prime = |s: &mut FloatOutBoyPackageState| {
        s.record_motor_acquisition(now, now);
        s.trail_observer_output.prime_state = crate::trail::ObserverPrimeState::Primed;
        s.trail_gain_target.m_p = 1.25;
        s.trail_gain_target.m_r = 1.4;
    };
    let tick = |s: &mut FloatOutBoyPackageState| {
        s.run_trail_feel_imu_control_step(
            s.all_data_payloads.ride_state(),
            s.all_data_payloads.setpoints().board() - Angle::from_degrees(0.05),
            Angle::ZERO,
            AngularVelocity::ZERO,
            VescSeconds::from_seconds(0.002),
        );
        s.trail_allocator_output
    };
    prime(&mut state);
    for _ in 0..1000 {
        tick(&mut state);
    }
    let before = tick(&mut state);
    assert!(before.applied_gains.m_p > 1.2);
    assert!(
        before.i_fb_req_motor.as_amps() > 1.0 && before.i_fb_req_motor.as_amps() < 60.0,
        "{before:?}"
    );
    state.reject_stale_trail_imu();
    let first = tick(&mut state);
    assert!(first.applied_gains.m_p > 1.2 && first.applied_gains.m_p < before.applied_gains.m_p);
    assert!(first.applied_gains.m_r > 1.35 && first.applied_gains.m_r < before.applied_gains.m_r);
    assert!(
        (first.i_fb_req_motor - before.i_fb_req_motor)
            .as_amps()
            .abs()
            < 0.5,
        "{before:?} {first:?}"
    );
    for _ in 0..1000 {
        state.reject_stale_trail_imu();
        assert_eq!(tick(&mut state).shaping_request, MotorCurrent::ZERO);
    }
    assert!(tick(&mut state).applied_gains.m_r < 1.001);
    prime(&mut state);
    let after = tick(&mut state).applied_gains;
    assert!(after.m_p > 1.0 && after.m_p < 1.05 && after.m_r > 1.0 && after.m_r < 1.05);
}

#[test]
fn touchdown_damping_survives_airborne_release_and_motor_expiry() {
    for capped in [true, false] {
        let fw = phase3_test_firmware(2000.0, 4.0, 15.0, 8.0, 0.25, 72.0);
        let cfg = TrailConfigV1 {
            airborne_iq_cap_enable: capped,
            gain_sched_delta_p: 0.0,
            gain_sched_delta_r: 0.0,
            ..calibrated_trail_config()
        };
        let mut state = phase3_running_state(&fw, 0.25, cfg);
        state.balance_loop.softstart_pid_limit = MotorCurrent::from_amps(100.0);
        let mut tick = 1000;
        let mut advance = |state: &mut FloatOutBoyPackageState, g, count| {
            step_phase3_ticks(
                state,
                &fw,
                super::phase3_vertical_sample(g),
                Angle::ZERO,
                &mut tick,
                count,
            );
        };
        advance(&mut state, 1.0, 50);
        advance(&mut state, 0.1, 35);
        assert_eq!(
            state.trail_landing_output.phase,
            crate::trail::LandingPhase::InAir
        );
        advance(&mut state, 2.5, 1);
        advance(&mut state, 1.0, 2);
        assert_eq!(
            state.trail_unloaded_guard_output.airborne_cap_active,
            capped
        );
        assert!(
            state.trail_landing_output.m_land_r > 1.25,
            "{:?}",
            state.trail_landing_output
        );
        let applied = state.trail_allocator_output.applied_gains.m_r;
        assert!(applied > 1.25, "capped={capped} applied={applied}");
        let mut previous = applied;
        if capped {
            for _ in 0..75 {
                advance(&mut state, 1.0, 1);
                let out = state.trail_allocator_output;
                if state.trail_unloaded_guard_output.airborne_cap_active {
                    assert_eq!(out.optional_granted, MotorCurrent::ZERO);
                    assert!(out.emitted_motor <= state.trail_bounds.i_max_motor);
                }
                let next = out.applied_gains.m_r;
                assert!(
                    next <= previous && previous - next < 0.02,
                    "{previous} -> {next}"
                );
                previous = next;
            }
            assert!(!state.trail_unloaded_guard_output.airborne_cap_active);
            assert!(previous > 1.05);
        }
        state.reject_stale_trail_imu();
        for _ in 0..300 {
            state.run_trail_feel_imu_control_step(
                state.all_data_payloads.ride_state(),
                Angle::ZERO,
                Angle::ZERO,
                AngularVelocity::ZERO,
                VescSeconds::from_seconds(0.002),
            );
            let out = state.trail_allocator_output;
            assert_eq!(out.optional_granted, MotorCurrent::ZERO);
            let next = out.applied_gains.m_r;
            assert!(
                next <= previous && previous - next < 0.02,
                "{previous} -> {next}"
            );
            previous = next;
        }
        assert!(previous < 1.01);
        for _ in 0..10 {
            advance(&mut state, 1.0, 1);
            assert!(state.trail_allocator_output.applied_gains.m_r < 1.01);
        }
    }
}

#[test]
fn braking_reversal_during_motor_starvation_holds_last_bounds() {
    for sign in [-1.0, 1.0] {
        let mut state =
            FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
        let fw = make_observer_shadow_firmware(15.0);
        let mut tick = 1000;
        prime_running_trail_state(&mut state, &fw, &mut tick);
        state.balance_loop.softstart_pid_limit = MotorCurrent::from_amps(100.0);
        state.trail_bounds.i_max_motor = MotorCurrent::from_amps(4.0);
        state.trail_bounds.i_min_motor = MotorCurrent::from_amps(-2.0);
        let held = state.trail_bounds;
        // Only IMU callbacks for 30 ms. Reverse demand at 16 ms as the
        // last motor sample exceeds the freshness limit.
        for k in 1..=15 {
            let rate = if k <= 7 { -sign * 120.0 } else { sign * 120.0 };
            state.handle_imu_control_sample_with_inputs(
                sample_with_pitch_rate(0.0, 1.0, AngularVelocity::from_degrees_per_second(rate)),
                Angle::ZERO,
                Angle::ZERO,
                &fw.motor(),
                TimestampTicks::from_ticks(tick + 20 * k),
            );
            assert_eq!(state.trail_bounds, held);
            assert_eq!(state.trail_inputs_fresh(), k <= 7);
            let out = state.trail_allocator_output;
            let command = fw.commanded_current().current().as_amps();
            assert!((-2.0..=4.0).contains(&command));
            if k > 7 {
                assert!(!state.trail_observer_output.is_primed());
                assert_eq!(out.optional_granted, MotorCurrent::ZERO);
            }
            if k == 7 || k == 15 {
                assert!(
                    command * rate < 0.0 && command.abs() > 1.0,
                    "{k} {command} {out:?}"
                );
            }
        }
    }
}

#[test]
fn repeated_impact_needs_a_new_freefall_to_restart_damping() {
    let fw = phase3_test_firmware(2000.0, 4.0, 15.0, 8.0, 0.25, 72.0);
    let mut state = phase3_running_state(&fw, 0.25, calibrated_trail_config());
    state.balance_loop.softstart_pid_limit = MotorCurrent::from_amps(100.0);
    let mut tick = 1000;
    let mut advance = |state: &mut FloatOutBoyPackageState, g, count| {
        step_phase3_ticks(
            state,
            &fw,
            super::phase3_vertical_sample(g),
            Angle::ZERO,
            &mut tick,
            count,
        );
    };
    advance(&mut state, 1.0, 50);
    advance(&mut state, 0.1, 30);
    advance(&mut state, 2.5, 1);
    let pulse = state.trail_landing_boost;
    assert!(pulse > 1.3);
    advance(&mut state, 1.0, 6);
    advance(&mut state, 2.5, 2);
    assert!(state.trail_landing_boost < pulse && state.trail_landing_boost > 1.2);
    advance(&mut state, 0.1, 30);
    assert_eq!(
        state.trail_landing_output.phase,
        crate::trail::LandingPhase::InAir
    );
    advance(&mut state, 2.5, 1);
    assert_f32_eq!(state.trail_landing_boost, pulse);
}

#[test]
fn rolling_reversal_keeps_controller_state_and_tracks_electrical_polarity() {
    for sign in [-1.0, 1.0] {
        let mut fw = phase3_test_firmware(sign * 1000.0, sign, 0.0, 0.0, 0.1, 72.0);
        let mut state = phase3_running_state(&fw, 0.1, calibrated_trail_config());
        state.balance_loop.softstart_pid_limit = MotorCurrent::from_amps(100.0);
        // Match the 15 pole-pair fixture to the configured observer plant.
        state.motor_config.motor_torque_constant =
            MotorTorqueConstant::try_from_newton_meters_per_amp(super::PLANT_KT_NM_PER_A);
        state.motor_config.foc_motor_flux_linkage = FluxLinkage::from_webers(0.020);
        let mut tick = 1000;
        let sample = sample_with_pitch_rate(
            0.0,
            1.0,
            AngularVelocity::from_degrees_per_second(sign * 4.0),
        );
        let mut prev = 0.0;
        for k in -100_i16..=100 {
            let speed = -sign * f32::from(k) * 0.01;
            fw = phase3_with_motor_state(
                fw,
                15.0 * 60.0 * speed / (core::f32::consts::TAU * super::PLANT_WHEEL_R_M),
                speed,
                -sign * 3.0,
                -3.0 * sign * speed * 0.1,
                0.1 * speed.abs(),
            );
            step_phase3_ticks(&mut state, &fw, sample, Angle::ZERO, &mut tick, 1);
            if k != 0 {
                assert_eq!(state.trail_bounds.forward_electrical_polarity, speed > 0.0);
            }
            let out = state.trail_allocator_output;
            assert!((out.i_min_motor..=out.i_max_motor).contains(&out.emitted_motor));
            if (-5..=5).contains(&k) {
                assert!(state.trail_observer_output.is_primed());
                // Filter state must continue through reversal. Its sign can
                // lag the request while damping crosses through zero.
                let expected = prev
                    + (1.0 - (-0.002 * core::f32::consts::TAU * 25.0).exp())
                        * (out.i_fb_granted_motor.as_amps() - prev);
                assert!((out.feedback_ema_motor.as_amps() - expected).abs() < 0.0001);
            }
            prev = out.feedback_ema_motor.as_amps();
        }
    }
}
