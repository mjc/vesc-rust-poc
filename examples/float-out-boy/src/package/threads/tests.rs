use super::super::state::FloatOutBoyPackageState;
use super::prepare_float_out_boy_aux_thread_tick;
use crate::beeper::FloatOutBoyBeeperAlert;
use crate::package::test_support::{
    FloatOutBoyFirmwareTestExt, balance_filter_with_pitch, default_float_out_boy_config_bytes,
    run_stationary_imu_tick, sample_all_data_payloads_with_ride_state, strip_of,
};
use crate::protocol::{
    FloatOutBoyAllDataPayloads, FloatOutBoyBeepReason, FloatOutBoyFootpadState, FloatOutBoyMode,
    FloatOutBoyRideState, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyStopCondition,
};
use core::time::Duration;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::*;

#[test]
fn float_out_boy_runtime_threads_reserve_their_measured_rust_working_areas() {
    // The persisted-config call chain measured 1976 bytes before ChibiOS's
    // thread metadata, saved contexts, and interrupt reserve. The aux LED
    // reconfiguration chain measures 1948 bytes.
    let working_area =
        vescpkg_rs::ThreadWorkingAreaSize::new_const(super::FLOAT_OUT_BOY_WORKING_AREA_BYTES);
    assert_eq!(working_area.usable_stack_bytes(), 2_656);
}

#[test]
fn main_thread_state_tick_does_not_expire_an_imu_sample_committed_during_sampling() {
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    let sampled_at = TimestampTicks::from_ticks(1_000);
    firmware.set_clock_ticks(sampled_at.as_ticks());
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::ZERO));
    state.initialize_imu_timeout(sampled_at);
    let input = crate::package::state::ControllerInputSnapshot::sample(
        crate::package::state::ControllerInputSource::Disabled,
        firmware.inputs(),
        || firmware.clock().timer_now(),
    );

    let committed_at = TimestampTicks::from_ticks(1_001);
    firmware.set_clock_ticks(committed_at.as_ticks());
    state.initialize_imu_timeout(committed_at);

    let telemetry_snapshot = crate::package::state::snapshot_motor_runtime(&firmware.telemetry());
    super::prepare_main_thread_state_tick(
        &mut state,
        &super::MainThreadStateTickInputs {
            input,
            telemetry: &telemetry_snapshot,
            imu: &firmware.imu(),
            motor: &firmware.motor(),
            footpads: (
                AdcVoltage::new(Voltage::ZERO),
                AdcVoltage::new(Voltage::ZERO),
            ),
            elapsed: VescSeconds::from_seconds(0.002),
        },
        || firmware.clock().now(),
        || firmware.clock().timer_elapsed_since(input.sampled_at),
    );

    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
    assert_eq!(
        state.all_data_payloads().ride_state().stop_condition(),
        FloatOutBoyStopCondition::None
    );
}

#[test]
fn float_out_boy_main_thread_tick_refreshes_runtime_state_and_sleeps_like_float_out_boy_loop() {
    let telemetry = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1234.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(5.5)),
        TotalMotorCurrent::new(Current::from_amps(12.25)),
        InputCurrent::new(Current::from_amps(6.5)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.375)),
    );
    telemetry.set_imu_ready(true);
    telemetry.terminate_threads_after_checks(2);
    let threads = telemetry.threads();
    telemetry.set_imu_attitude(
        Angle::from_radians(0.9),
        Angle::from_radians(14.0),
        Angle::from_radians(0.0),
    );
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());

    super::run_float_out_boy_main_thread_with(&threads, || {
        state.refresh_runtime_state(&telemetry.telemetry(), &imu, TimestampTicks::from_ticks(0));
        FloatOutBoyPackageState::configured_loop_time_us()
    });

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.ride_state().run_state(),
        FloatOutBoyRunState::Ready,
    );
    assert_eq!(
        payloads.electrical_speed(),
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1234.0))
    );
    assert!((payloads.roll().as_radians() - 0.9).abs() < 1.0e-6);
    assert!((payloads.pitch().as_radians() - 14.0).abs() < 1.0e-5);
    assert_eq!(telemetry.thread_termination_check_count(), 2);
    assert_eq!(telemetry.thread_sleep_count(), 1);
    assert_eq!(
        telemetry.thread_sleep_durations(),
        [Duration::from_millis(2), Duration::ZERO]
    );
}

#[test]
fn float_out_boy_main_thread_tick_applies_motor_control_like_float_out_boy_loop() {
    let telemetry = FirmwareTest::new();
    telemetry.terminate_threads_after_checks(2);
    let threads = telemetry.threads();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let bindings = telemetry.motor();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.request_motor_current(MotorCurrent::new(Current::from_amps(3.5)));

    super::run_float_out_boy_main_thread_with(&threads, || {
        let sleep_us = super::tick_float_out_boy_main_thread_with(
            &mut state,
            &telemetry.telemetry(),
            &imu,
            &bindings,
            AdcVoltage::new(Voltage::from_volts(2.5)),
            AdcVoltage::new(Voltage::from_volts(0.0)),
            TimestampTicks::from_ticks(0),
        )
        .sleep_us;
        run_stationary_imu_tick(&mut state, Angle::ZERO);
        sleep_us
    });

    // Upstream `float_out_boy_thd` refreshes footpad/state while `imu_ref_callback`
    // applies the requested motor control sample.
    assert_eq!(telemetry.current_command_count(), 1);
    assert_f32_eq!(telemetry.commanded_current().current().as_amps(), 3.5);
    assert_eq!(
        state.all_data_payloads().footpad().state(),
        FloatOutBoyFootpadState::Left,
    );
}

#[test]
fn float_out_boy_main_thread_tick_drives_duty_haptic_through_typed_motor_audio() {
    let firmware = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1200.0)),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.81)),
    );
    firmware.set_imu_ready(true);
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    )
    .with_ride_state(FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::PushbackDuty,
        FloatOutBoyStopCondition::None,
    ));
    let mut state = FloatOutBoyPackageState::new(payloads);

    super::tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        AdcVoltage::new(Voltage::from_volts(2.5)),
        AdcVoltage::new(Voltage::from_volts(2.5)),
        TimestampTicks::from_ticks(0),
    );

    assert_eq!(firmware.foc_tone_command_count(), 1);
    assert_f32_eq!(firmware.commanded_foc_tone_frequency().as_hertz(), 495.0);
}

#[test]
fn prepare_main_thread_state_tick_defers_foc_audio_until_after_lock_phase() {
    let firmware = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1200.0)),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.81)),
    );
    firmware.set_imu_ready(true);
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    )
    .with_ride_state(FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::PushbackDuty,
        FloatOutBoyStopCondition::None,
    ));
    let mut state = FloatOutBoyPackageState::new(payloads);
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    let input = crate::package::state::ControllerInputSnapshot::sample(
        crate::package::state::ControllerInputSource::Disabled,
        firmware.inputs(),
        || firmware.clock().timer_now(),
    );
    let telemetry_snapshot = crate::package::state::snapshot_motor_runtime(&firmware.telemetry());

    let outcome = super::prepare_main_thread_state_tick(
        &mut state,
        &super::MainThreadStateTickInputs {
            input,
            telemetry: &telemetry_snapshot,
            imu: &firmware.imu(),
            motor: &firmware.motor(),
            footpads: (
                AdcVoltage::new(Voltage::from_volts(2.5)),
                AdcVoltage::new(Voltage::from_volts(2.5)),
            ),
            elapsed: VescSeconds::from_seconds(0.002),
        },
        || firmware.clock().now(),
        || firmware.clock().timer_elapsed_since(input.sampled_at),
    );

    assert_eq!(firmware.foc_tone_command_count(), 0);
    let super::MainThreadTickOutcome::Finished(_, Some(command)) = outcome else {
        panic!("expected finished tick with deferred haptic audio command");
    };
    command.apply(firmware.audio());
    assert_eq!(firmware.foc_tone_command_count(), 1);
    assert_f32_eq!(firmware.commanded_foc_tone_frequency().as_hertz(), 495.0);
}

#[test]
fn prepare_main_thread_state_tick_reads_locked_imu_roll_after_prelock_sampling() {
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    firmware.set_imu_attitude(Angle::ZERO, Angle::ZERO, Angle::ZERO);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    state.set_balance_filter_for_test(balance_filter_with_pitch(Angle::ZERO));
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    let telemetry_snapshot = crate::package::state::snapshot_motor_runtime(&firmware.telemetry());
    let input = crate::package::state::ControllerInputSnapshot::sample(
        crate::package::state::ControllerInputSource::Disabled,
        firmware.inputs(),
        || firmware.clock().timer_now(),
    );

    // Simulate an intervening roll beyond startup tolerance before the tick enters the lock.
    firmware.set_imu_attitude(Angle::from_degrees(80.0), Angle::ZERO, Angle::ZERO);

    super::prepare_main_thread_state_tick(
        &mut state,
        &super::MainThreadStateTickInputs {
            input,
            telemetry: &telemetry_snapshot,
            imu: &firmware.imu(),
            motor: &firmware.motor(),
            footpads: (
                AdcVoltage::new(Voltage::from_volts(2.5)),
                AdcVoltage::new(Voltage::from_volts(2.5)),
            ),
            elapsed: VescSeconds::from_seconds(0.002),
        },
        || firmware.clock().now(),
        || firmware.clock().timer_elapsed_since(input.sampled_at),
    );

    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );
}

#[test]
fn float_out_boy_main_thread_drives_typed_ppm_beeper_levels_like_float_out_boy_loop() {
    let telemetry = FirmwareTest::new();
    let imu = telemetry.imu();
    let motor = telemetry.motor();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut config = default_float_out_boy_config_bytes();
    config[167] = 1;
    assert!(state.store_serialized_config(&config));
    state.refresh_runtime_state(&telemetry.telemetry(), &imu, TimestampTicks::from_ticks(0));
    state.alert_beeper(FloatOutBoyBeeperAlert::Short(3));
    let mut changes = std::vec::Vec::new();

    for tick in 1..=42 {
        let result = super::tick_float_out_boy_main_thread_with(
            &mut state,
            &telemetry.telemetry(),
            &imu,
            &motor,
            AdcVoltage::new(Voltage::ZERO),
            AdcVoltage::new(Voltage::ZERO),
            TimestampTicks::from_ticks(tick * 100),
        );
        if let Some(level) = result.beeper_pin_level {
            changes.push((tick, level));
        }
    }

    assert_eq!(
        changes,
        [
            (1, DigitalOutputLevel::Low),
            (6, DigitalOutputLevel::Low),
            (12, DigitalOutputLevel::High),
            (18, DigitalOutputLevel::Low),
            (24, DigitalOutputLevel::High),
            (30, DigitalOutputLevel::Low),
            (36, DigitalOutputLevel::High),
            (42, DigitalOutputLevel::Low),
        ]
    );
}

#[test]
fn main_thread_consumes_beeper_pin_setup_when_a_level_wins_the_same_tick() {
    let telemetry = FirmwareTest::new();
    let imu = telemetry.imu();
    let motor = telemetry.motor();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut config = default_float_out_boy_config_bytes();
    config[167] = 1;
    assert!(state.store_serialized_config(&config));
    state.force_beeper_on();

    super::tick_float_out_boy_main_thread_with(
        &mut state,
        &telemetry.telemetry(),
        &imu,
        &motor,
        AdcVoltage::new(Voltage::ZERO),
        AdcVoltage::new(Voltage::ZERO),
        TimestampTicks::from_ticks(0),
    );

    assert!(!state.take_beeper_configuration_request());
}

#[test]
fn beeper_pin_setup_preserves_disabled_ppm_input_like_refloat_startup() {
    let _firmware = FirmwareTest::new();
    for (remote_type, expected) in [(0, true), (1, true), (2, false)] {
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        let mut config = default_float_out_boy_config_bytes();
        config[73] = remote_type;
        config[167] = 0;
        assert!(state.store_serialized_config(&config));

        assert_eq!(
            state.take_beeper_configuration_request(),
            expected,
            "remote_type={remote_type}"
        );
        assert!(!state.take_beeper_configuration_request());
    }
}

#[test]
fn enabling_the_beeper_after_startup_acquires_ppm_instead_of_reproducing_refloats_bug() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut config = default_float_out_boy_config_bytes();
    config[73] = 2;
    config[167] = 0;
    assert!(state.store_serialized_config(&config));
    assert!(!state.take_beeper_configuration_request());

    config[167] = 1;
    assert!(state.store_serialized_config(&config));

    assert!(state.take_beeper_configuration_request());
    assert!(!state.take_beeper_configuration_request());
}

#[test]
fn disabled_beeper_release_leaves_ppm_pin_untouched_with_ppm_remote() {
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let mut config = default_float_out_boy_config_bytes();
    config[73] = 2;
    config[167] = 0;
    assert!(state.store_serialized_config(&config));
    assert!(!state.take_beeper_configuration_request());

    state.release_beeper();
    let tick = super::tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        AdcVoltage::new(Voltage::ZERO),
        AdcVoltage::new(Voltage::ZERO),
        TimestampTicks::from_ticks(1),
    );
    assert_eq!(tick.beeper_pin_level, None);
}

#[test]
fn float_out_boy_main_thread_forces_footpad_warning_on_and_off_like_float_out_boy() {
    let firmware = FirmwareTest::new().with_motor_erpm(3_000.0);
    firmware.set_imu_ready(true);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let mut config = default_float_out_boy_config_bytes();
    config[167] = 1;
    assert!(state.store_serialized_config(&config));
    for _ in 0..=240 {
        let _ = state.tick_beeper();
    }

    let warning = super::tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        AdcVoltage::new(Voltage::ZERO),
        AdcVoltage::new(Voltage::ZERO),
        TimestampTicks::from_ticks(1),
    );
    assert_eq!(warning.beeper_pin_level, Some(DigitalOutputLevel::High));
    assert_eq!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::Sensors
    );

    let restored = super::tick_float_out_boy_main_thread_with(
        &mut state,
        &firmware.telemetry(),
        &firmware.imu(),
        &firmware.motor(),
        AdcVoltage::new(Voltage::from_volts(3.0)),
        AdcVoltage::new(Voltage::from_volts(3.0)),
        TimestampTicks::from_ticks(2),
    );
    assert_eq!(restored.beeper_pin_level, Some(DigitalOutputLevel::Low));
}

#[test]
fn float_out_boy_main_thread_holds_duty_warning_for_duty_pushback_like_float_out_boy() {
    let mut firmware = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_200.0)),
            VehicleSpeed::new(Speed::ZERO),
            TotalMotorCurrent::new(Current::ZERO),
            InputCurrent::new(Current::ZERO),
            DutyCycle::new(SignedRatio::from_ratio_const(0.9)),
        )
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s battery"));
    firmware.set_imu_ready(true);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    let mut config = default_float_out_boy_config_bytes();
    config[44] = 1;
    config[167] = 1;
    assert!(state.store_serialized_config(&config));
    for _ in 0..=240 {
        let _ = state.tick_beeper();
    }

    let warning_tick = (1..=400).find(|tick| {
        super::tick_float_out_boy_main_thread_with(
            &mut state,
            &firmware.telemetry(),
            &firmware.imu(),
            &firmware.motor(),
            AdcVoltage::new(Voltage::from_volts(3.0)),
            AdcVoltage::new(Voltage::from_volts(3.0)),
            TimestampTicks::from_ticks(*tick),
        )
        .beeper_pin_level
            == Some(DigitalOutputLevel::High)
    });

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Running);
    let duty = state.all_data_payloads().duty_cycle().ratio().as_ratio();
    assert!(duty > 0.8, "duty={duty}, warning_tick={warning_tick:?}");
    assert_eq!(
        ride_state.setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackDuty
    );
    assert_eq!(
        state.all_data_payloads().beep_reason(),
        FloatOutBoyBeepReason::Duty
    );
    assert!(warning_tick.is_some());

    firmware = firmware.with_motor_erpm(1_200.0);
    let release_tick = (401..=800).find(|tick| {
        super::tick_float_out_boy_main_thread_with(
            &mut state,
            &firmware.telemetry(),
            &firmware.imu(),
            &firmware.motor(),
            AdcVoltage::new(Voltage::from_volts(3.0)),
            AdcVoltage::new(Voltage::from_volts(3.0)),
            TimestampTicks::from_ticks(*tick),
        )
        .beeper_pin_level
            == Some(DigitalOutputLevel::Low)
    });
    assert!(release_tick.is_some());
}

#[test]
fn float_out_boy_main_thread_sleeps_with_fixed_loop_time_like_refloat() {
    let firmware = FirmwareTest::new();
    firmware.terminate_threads_after_checks(2);
    let threads = firmware.threads();
    let mut tick_calls = 0;

    super::run_float_out_boy_main_thread_with(&threads, || {
        tick_calls += 1;
        // Refloat 7c72c6d3 hardcodes the main thread to 500 Hz.
        2000
    });

    assert_eq!(tick_calls, 1);
    assert_eq!(firmware.thread_termination_check_count(), 2);
    assert_eq!(firmware.thread_sleep_count(), 1);
    assert_eq!(
        firmware.thread_sleep_durations(),
        [Duration::from_millis(2), Duration::ZERO]
    );
}

#[test]
fn refloat_main_loop_timing_uses_system_ticks_and_compensates_work() {
    let timing = vescpkg_rs::FixedRateLoopTiming::from_sample_rate(SampleRate::from_hertz(832.0));

    assert_eq!(timing.nominal_sleep(), Duration::from_micros(1_200));
    assert_eq!(
        timing.sleep_after_work(VescSeconds::from_seconds(0.000_31)),
        Duration::from_micros(900),
    );
}

#[test]
fn refloat_main_loop_timing_keeps_one_tick_after_a_delayed_iteration() {
    let timing = vescpkg_rs::FixedRateLoopTiming::from_sample_rate(SampleRate::from_hertz(500.0));

    assert_eq!(
        timing.sleep_after_work(VescSeconds::from_seconds(0.025)),
        Duration::from_micros(100),
    );
    assert_eq!(
        timing.sleep_after_work(VescSeconds::from_seconds(f32::NAN)),
        timing.nominal_sleep(),
    );
}

#[test]
fn float_out_boy_aux_thread_lowers_priority_and_sleeps_like_float_out_boy_aux_loop() {
    let firmware = FirmwareTest::new();
    firmware.terminate_threads_after_checks(2);
    let threads = firmware.threads();

    super::run_float_out_boy_aux_thread_with(&threads);

    assert_eq!(firmware.thread_priority_change_count(), 1);
    assert_eq!(
        firmware.thread_priorities()[0],
        ThreadPriority::try_new(-1).ok()
    );
    assert_eq!(firmware.thread_termination_check_count(), 2);
    assert_eq!(firmware.thread_sleep_count(), 1);
    assert_eq!(
        firmware.thread_sleep_durations(),
        [Duration::from_micros(33_333), Duration::ZERO]
    );
}

#[test]
fn startup_seeds_aux_backup_threshold_from_required_firmware_odometer() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));

    super::initialize_float_out_boy_runtime_state(
        &mut state,
        &firmware.telemetry(),
        firmware.settings(),
        firmware.imu().orientation(),
        OdometerMeters::from_meters(42_000),
    );

    assert!(!state.aux_backup_due(OdometerMeters::from_meters(42_200)));
    assert!(state.aux_backup_due(OdometerMeters::from_meters(42_201)));
}

#[test]
fn float_out_boy_aux_backup_threshold_matches_source_and_run_state() {
    let mut ready = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    ready.initialize_aux_odometer(OdometerMeters::from_meters(1_000));
    assert!(!ready.aux_backup_due(OdometerMeters::from_meters(1_200)));
    assert!(ready.aux_backup_due(OdometerMeters::from_meters(1_201)));

    let mut running = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    running.initialize_aux_odometer(OdometerMeters::from_meters(1_000));
    assert!(!running.aux_backup_due(OdometerMeters::from_meters(1_201)));
}

#[test]
fn failed_aux_backup_is_diagnosable_and_does_not_advance_threshold() {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.initialize_aux_odometer(OdometerMeters::from_meters(1_000));
    state.record_aux_backup_result(OdometerMeters::from_meters(1_201), false);

    assert_eq!(state.aux_backup_failures(), 1);
    assert!(state.aux_backup_due(OdometerMeters::from_meters(1_201)));
    state.record_aux_backup_result(OdometerMeters::from_meters(1_201), true);
    assert!(!state.aux_backup_due(OdometerMeters::from_meters(1_201)));
}

#[test]
fn aux_tick_reports_backup_due_without_running_the_firmware_effect() {
    let firmware = FirmwareTest::new().with_motor_current_limits(
        MotorCurrentLimit::new(Current::from_amps(42.0)),
        MotorCurrentLimit::new(Current::from_amps(17.0)),
    );
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    state.initialize_aux_odometer(OdometerMeters::from_meters(1_000));
    let mut tick = prepare_float_out_boy_aux_thread_tick(&mut state, TimestampTicks::from_ticks(0));
    tick.run(&firmware.telemetry(), 0.0, |_| {});
    state.finish_internal_led_tick(tick);
    let backup_due = state.aux_backup_due(OdometerMeters::from_meters(1_201));

    assert!(backup_due);
}

#[test]
fn aux_tick_renders_and_paints_one_internal_led_frame() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let bar = crate::leds::FloatOutBoyLedBarConfig {
        primary_color: crate::leds::FloatOutBoyLedColor::Blue,
        ..Default::default()
    };
    let status = crate::leds::FloatOutBoyStatusBarConfig {
        brightness_headlights_off: Ratio::FULL,
        ..Default::default()
    };
    let config = crate::leds::FloatOutBoyLedsConfig {
        on: true,
        headlights: bar,
        taillights: bar,
        front: bar,
        rear: bar,
        status,
        status_idle: bar,
        ..Default::default()
    };
    let strip = strip_of(crate::leds::FloatOutBoyLedStripOrder::First, 1);
    let hardware = crate::leds::FloatOutBoyHardwareLedsConfig {
        mode: crate::leds::FloatOutBoyLedMode::Internal,
        front: strip,
        ..Default::default()
    };
    state.configure_internal_leds(hardware, config);
    let mut paints = 0;
    let mut painted = [0; 4];

    let mut tick = prepare_float_out_boy_aux_thread_tick(&mut state, TimestampTicks::from_ticks(0));
    tick.run(&firmware.telemetry(), 1.0 / 30.0, |renderer| {
        paints += 1;
        painted = renderer
            .front
            .physical_pixel(0)
            .map(|pixel| pixel.channels)
            .unwrap_or_default();
    });
    state.finish_internal_led_tick(tick);
    let backup_due = state.aux_backup_due(OdometerMeters::from_meters(0));

    assert!(!backup_due);
    assert_eq!(paints, 1);
    assert_eq!(painted, [0, 0, 0x1a, 0]);
}

#[test]
fn aux_tick_does_not_touch_backup_before_threshold() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.initialize_aux_odometer(OdometerMeters::from_meters(1_000));
    let mut stores = 0;

    let mut tick = prepare_float_out_boy_aux_thread_tick(&mut state, TimestampTicks::from_ticks(0));
    tick.run(&firmware.telemetry(), 0.0, |_| {});
    state.finish_internal_led_tick(tick);
    let backup_due = state.aux_backup_due(OdometerMeters::from_meters(1_200));
    if backup_due {
        stores += 1;
    }

    assert!(!backup_due);
    assert_eq!(stores, 0);
}

#[test]
fn aux_tick_retries_a_rejected_backup_without_advancing_threshold() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    state.initialize_aux_odometer(OdometerMeters::from_meters(1_000));

    let mut tick = prepare_float_out_boy_aux_thread_tick(&mut state, TimestampTicks::from_ticks(0));
    tick.run(&firmware.telemetry(), 0.0, |_| {});
    state.finish_internal_led_tick(tick);
    let backup_due = state.aux_backup_due(OdometerMeters::from_meters(1_201));
    state.record_aux_backup_result(OdometerMeters::from_meters(1_201), false);

    assert!(backup_due);
    assert_eq!(state.aux_backup_failures(), 1);
    assert!(state.aux_backup_due(OdometerMeters::from_meters(1_201)));
}

#[test]
fn terminal_command_helper_formats_batt_soc_ocv_and_handles_unavailable_slot() {
    let firmware = FirmwareTest::new();
    assert!(
        firmware
            .commands()
            .try_submit_terminal_command(b"batt_soc ocv enable")
            .is_ok()
    );
    assert_eq!(firmware.command_packet_count(), 1);
    let mut packet = [0_u8; 32];
    let len = firmware
        .copy_command_packet(0, &mut packet)
        .expect("recorded command");
    assert_eq!(packet[0], 20);
    assert_eq!(&packet[1..len], b"batt_soc ocv enable");

    firmware.set_commands_available(false);
    assert_eq!(
        firmware
            .commands()
            .try_submit_terminal_command(b"batt_soc ocv save"),
        Err(CommandError::Unavailable)
    );
}

#[test]
fn parked_ocv_save_arms_after_ride_dispatches_initial_and_rest_saves_and_handles_busy() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let t0 = TimestampTicks::from_ticks(10_000);
    // Without confirmed OCV support on firmware, parked saves never arm, and transient
    // startup NoReply/Busy keeps probing retryable on cooldown instead of locking Unsupported.
    state.refresh_running_epochs(t0);
    assert_eq!(
        state.parked_ocv_save_ready(TimestampTicks::from_ticks(20_001)),
        None
    );

    assert_eq!(
        super::probe_ocv_support(firmware.commands(), firmware.threads()),
        crate::package::state::OcvProbeOutcome::TransientFailure
    );
    state.apply_ocv_probe_outcome(crate::package::state::OcvProbeOutcome::TransientFailure, t0);
    assert!(!state.ocv_startup_probe_due(TimestampTicks::from_ticks(20_000)));
    assert!(state.ocv_startup_probe_due(TimestampTicks::from_ticks(60_001)));

    firmware.set_terminal_reply(b"Invalid command: batt_soc\n");
    assert_eq!(
        super::probe_ocv_support(firmware.commands(), firmware.threads()),
        crate::package::state::OcvProbeOutcome::Unsupported
    );
    firmware.set_terminal_reply(b"Usage: batt_soc ...\n");
    assert_eq!(
        super::probe_ocv_support(firmware.commands(), firmware.threads()),
        crate::package::state::OcvProbeOutcome::Unsupported
    );
    firmware.set_terminal_reply(b"OCV learn enabled (saved)\n");
    let supported = super::probe_ocv_support(firmware.commands(), firmware.threads());
    assert_eq!(supported, crate::package::state::OcvProbeOutcome::Supported);
    state.apply_ocv_probe_outcome(supported, TimestampTicks::from_ticks(60_001));

    // Ride happened while Unprobed (`ride_pending`), so confirming support arms InitialSave!
    let t_park_1s = TimestampTicks::from_ticks(20_001);
    let initial_gen = state
        .parked_ocv_save_ready(t_park_1s)
        .expect("ride_pending promotes to PendingInitialSave");
    firmware.set_terminal_reply(b"OCV EEPROM: RAM only - dirty\n");
    let initial_outcome = firmware.commands().probe_terminal_prefix(
        firmware.threads(),
        b"batt_soc ocv save",
        b"OCV EEPROM: saved",
        5,
    );
    assert_eq!(
        initial_outcome,
        Ok(vescpkg_rs::TerminalProbeOutcome::Unmatched)
    );
    state.complete_parked_ocv_save(initial_gen, t_park_1s, initial_outcome);

    assert_eq!(
        state.parked_ocv_save_ready(TimestampTicks::from_ticks(360_000)),
        None
    );
    let t_park_35s = TimestampTicks::from_ticks(360_001);
    let rest_gen = state
        .parked_ocv_save_ready(t_park_35s)
        .expect("rest save ready after 35s");

    // Busy / NoReply respect cooldown and retry up to bounded cap, then Matched moves to Idle.
    state.complete_parked_ocv_save(rest_gen, t_park_35s, Err(CommandError::Busy));
    assert_eq!(state.parked_ocv_save_ready(t_park_35s), None);
    let t_retry_1 = TimestampTicks::from_ticks(370_002);
    assert_eq!(state.parked_ocv_save_ready(t_retry_1), Some(rest_gen));
    state.complete_parked_ocv_save(
        rest_gen,
        t_retry_1,
        Ok(vescpkg_rs::TerminalProbeOutcome::NoReply),
    );
    let t_retry_2 = TimestampTicks::from_ticks(380_003);
    assert_eq!(state.parked_ocv_save_ready(t_retry_2), Some(rest_gen));
    firmware.set_terminal_reply(b"OCV EEPROM: saved\n");
    let rest_outcome = firmware.commands().probe_terminal_prefix(
        firmware.threads(),
        b"batt_soc ocv save",
        b"OCV EEPROM: saved",
        5,
    );
    assert_eq!(rest_outcome, Ok(vescpkg_rs::TerminalProbeOutcome::Matched));
    state.complete_parked_ocv_save(rest_gen, t_retry_2, rest_outcome);
    assert_eq!(
        state.parked_ocv_save_ready(TimestampTicks::from_ticks(500_000)),
        None
    );
    assert_eq!(firmware.command_packet_count(), 7);
}

#[test]
fn stale_ocv_save_generation_and_exhausted_retries_do_not_clobber_state() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let t0 = TimestampTicks::from_ticks(10_000);
    state.apply_ocv_probe_outcome(crate::package::state::OcvProbeOutcome::Supported, t0);
    state.mark_ocv_parked_save_needed();
    let old_gen = state
        .parked_ocv_save_ready(TimestampTicks::from_ticks(20_001))
        .expect("initial save armed");

    // Re-engaging before completion advances generation so stale completions are ignored.
    state.mark_ocv_parked_save_needed();
    let new_gen = state
        .parked_ocv_save_ready(TimestampTicks::from_ticks(20_002))
        .expect("re-armed save");
    assert_ne!(new_gen, old_gen);
    state.complete_parked_ocv_save(
        old_gen,
        TimestampTicks::from_ticks(20_003),
        Ok(vescpkg_rs::TerminalProbeOutcome::Matched),
    );
    assert_eq!(
        state.parked_ocv_save_ready(TimestampTicks::from_ticks(20_004)),
        Some(new_gen)
    );

    // Exhausting retries clears pending save rather than spinning forever.
    for i in 0..3 {
        state.complete_parked_ocv_save(
            new_gen,
            TimestampTicks::from_ticks(30_000 + i * 20_000),
            Ok(vescpkg_rs::TerminalProbeOutcome::NoReply),
        );
    }
    assert_eq!(
        state.parked_ocv_save_ready(TimestampTicks::from_ticks(120_000)),
        None
    );
}

#[test]
fn store_persisted_config_uses_bulk_eeprom_and_falls_back_cleanly() {
    let firmware = FirmwareTest::new();
    let config = default_float_out_boy_config_bytes();
    let image = crate::config::FloatOutBoyConfigImage::from_serialized(&config).expect("valid cfg");
    let expected_bulk = if cfg!(feature = "provisional-bulk-eeprom") {
        3
    } else {
        0
    };

    assert!(
        firmware
            .with_effects(|effects| crate::package::state::store_persisted_config(effects, &image))
    );
    assert_eq!(firmware.eeprom_bulk_call_count(), expected_bulk);

    firmware.set_bulk_eeprom_available(false);
    let bulk_before = firmware.eeprom_bulk_call_count();
    assert!(
        firmware
            .with_effects(|effects| crate::package::state::store_persisted_config(effects, &image))
    );
    assert_eq!(firmware.eeprom_bulk_call_count(), bulk_before);
}
