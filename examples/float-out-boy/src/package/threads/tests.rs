use super::super::state::FloatOutBoyPackageState;
use super::prepare_float_out_boy_aux_thread_tick;
use crate::beeper::FloatOutBoyBeeperAlert;
use crate::package::test_support::{
    FloatOutBoyFirmwareTestExt, balance_filter_with_pitch, default_float_out_boy_config_bytes,
    sample_all_data_payloads_with_ride_state, strip_of,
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
    let sampled_at = SystemInstant::from_ticks(1_000);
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
        || firmware.clock().high_res_now(),
    );

    let committed_at = SystemInstant::from_ticks(1_001);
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
        || firmware.clock().high_res_elapsed_since(input.sampled_at()),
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
    let fw = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1234.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(5.5)),
        TotalMotorCurrent::new(Current::from_amps(12.25)),
        InputCurrent::new(Current::from_amps(6.5)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.375)),
    );
    fw.set_imu_ready(true);
    fw.set_imu_attitude(
        Angle::from_radians(0.9),
        Angle::from_radians(14.0),
        Angle::ZERO,
    );
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    assert_eq!(worker.initial_sleep(), Duration::from_millis(2));
    fw.advance_us(2_000);
    assert_eq!(worker.step(), Some(Duration::from_millis(2)));
    pkg.with_state(|state| {
        let payloads = state.all_data_payloads();
        assert_eq!(
            payloads.ride_state().run_state(),
            FloatOutBoyRunState::Ready
        );
        assert_eq!(
            payloads.electrical_speed(),
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1234.0))
        );
        assert!((payloads.roll().as_radians() - 0.9).abs() < 1.0e-6);
        assert!((payloads.pitch().as_radians() - 14.0).abs() < 1.0e-5);
    })
    .expect("package state");
}
#[test]
fn float_out_boy_main_thread_tick_applies_motor_control_like_float_out_boy_loop() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_analog_voltages(2.5, 0.0);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    pkg.with_state_mut(|state| {
        state.request_motor_current(MotorCurrent::new(Current::from_amps(3.5)));
    })
    .expect("package state");
    fw.advance_us(2_000);
    assert_eq!(worker.step(), Some(Duration::from_millis(2)));
    assert!(
        pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(
            Angle::ZERO
        ))
    );
    assert_eq!(fw.current_command_count(), 1);
    assert_f32_eq!(fw.commanded_current().current().as_amps(), 3.5);
    pkg.with_state(|state| {
        assert_eq!(
            state.all_data_payloads().footpad().state(),
            FloatOutBoyFootpadState::Left
        );
    })
    .expect("package state");
}
#[test]
fn float_out_boy_main_thread_tick_drives_duty_haptic_through_typed_motor_audio() {
    let fw = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1200.0)),
        VehicleSpeed::new(Speed::ZERO),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::from_ratio_const(0.81)),
    );
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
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
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    pkg.with_state_mut(|state| *state = FloatOutBoyPackageState::new(payloads))
        .expect("package state");
    fw.advance_us(2_000);
    assert!(worker.step().is_some());
    assert_eq!(fw.foc_tone_command_count(), 1);
    assert_f32_eq!(fw.commanded_foc_tone_frequency().as_hertz(), 495.0);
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
        || firmware.clock().high_res_now(),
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
        || firmware.clock().high_res_elapsed_since(input.sampled_at()),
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
        || firmware.clock().high_res_now(),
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
        || firmware.clock().high_res_elapsed_since(input.sampled_at()),
    );

    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );
}

#[test]
fn float_out_boy_main_thread_drives_typed_ppm_beeper_levels_like_float_out_boy_loop() {
    let fw = FirmwareTest::new()
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(48.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s battery"));
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    let mut config = default_float_out_boy_config_bytes();
    config[248] = 1;
    pkg.with_state_mut(|state| assert!(state.store_serialized_config(&config)))
        .expect("package state");
    // Consume the configure beep queued by the config update before testing
    // the explicitly requested three short beeps.
    for _ in 0..64 {
        pkg.with_state_mut(|state| {
            let _ = state.tick_beeper();
        })
        .expect("package state");
    }
    pkg.with_state_mut(|state| state.alert_beeper(FloatOutBoyBeeperAlert::Short(3)))
        .expect("package state");
    let mut changes = std::vec::Vec::new();
    for tick in 1..=182 {
        fw.clear_digital_writes();
        fw.advance_us(2_000);
        assert!(worker.step().is_some());
        if let Some((DigitalPin::PPM, level)) = fw.last_digital_write()
            && changes
                .last()
                .is_none_or(|(_, previous)| *previous != level)
        {
            changes.push((tick, level));
        }
    }
    assert_eq!(
        changes,
        [
            (1, DigitalOutputLevel::Low),
            (27, DigitalOutputLevel::High),
            (53, DigitalOutputLevel::Low),
            (79, DigitalOutputLevel::High),
            (105, DigitalOutputLevel::Low),
            (131, DigitalOutputLevel::High),
            (157, DigitalOutputLevel::Low),
        ]
    );
    pkg.with_state(|state| assert!(state.startup_configured()))
        .expect("package state");
}
#[test]
fn main_thread_consumes_beeper_pin_setup_when_a_level_wins_the_same_tick() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    pkg.with_state_mut(FloatOutBoyPackageState::force_beeper_on)
        .expect("package state");
    fw.advance_us(2_000);
    assert!(worker.step().is_some());
    pkg.with_state_mut(|state| assert!(!state.take_beeper_configuration_request()))
        .expect("package state");
}
#[test]
fn beeper_pin_setup_preserves_disabled_ppm_input_like_refloat_startup() {
    let _firmware = FirmwareTest::new();
    for (remote_type, expected) in [(0, true), (1, true), (2, false)] {
        let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
        let mut config = default_float_out_boy_config_bytes();
        config[99] = remote_type;
        config[248] = 0;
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
    config[99] = 2;
    config[248] = 0;
    assert!(state.store_serialized_config(&config));
    assert!(!state.take_beeper_configuration_request());

    config[248] = 1;
    assert!(state.store_serialized_config(&config));

    assert!(state.take_beeper_configuration_request());
    assert!(!state.take_beeper_configuration_request());
}

#[test]
fn float_out_boy_main_thread_forces_footpad_warning_on_and_off_like_float_out_boy() {
    let fw = FirmwareTest::new()
        .with_motor_erpm(3_000.0)
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(48.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s battery"));
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    pkg.with_state_mut(|state| {
        *state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
        let mut config = default_float_out_boy_config_bytes();
        config[248] = 1;
        let _ = state.store_serialized_config(&config);
        for _ in 0..=240 {
            let _ = state.tick_beeper();
        }
    })
    .expect("package state");
    fw.set_analog_voltages(0.0, 0.0);
    let high_written = (0..8).any(|_| {
        fw.clear_digital_writes();
        fw.advance_us(2_000);
        assert!(worker.step().is_some());
        let _ = pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(
            Angle::ZERO,
        ));
        fw.last_digital_write() == Some((DigitalPin::PPM, DigitalOutputLevel::High))
    });
    assert!(high_written);
    fw.set_analog_voltages(3.0, 3.0);
    let low_written = (0..600).any(|_| {
        fw.clear_digital_writes();
        fw.advance_us(2_000);
        assert!(worker.step().is_some());
        let _ = pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(
            Angle::ZERO,
        ));
        fw.last_digital_write() == Some((DigitalPin::PPM, DigitalOutputLevel::Low))
    });
    assert!(low_written);
}
#[test]
fn float_out_boy_main_thread_holds_duty_warning_for_duty_pushback_like_float_out_boy() {
    let mut fw = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_200.0)),
            VehicleSpeed::new(Speed::ZERO),
            TotalMotorCurrent::new(Current::ZERO),
            InputCurrent::new(Current::ZERO),
            DutyCycle::new(SignedRatio::from_ratio_const(0.9)),
        )
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s battery"));
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    pkg.with_state_mut(|state| {
        *state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ));
        let mut config = default_float_out_boy_config_bytes();
        config[70] = 1;
        config[248] = 1;
        assert!(state.store_serialized_config(&config));
        for _ in 0..=240 {
            let _ = state.tick_beeper();
        }
    })
    .expect("package state");
    fw.set_analog_voltages(3.0, 3.0);
    let warning_tick = (0..400).find(|_| {
        fw.clear_digital_writes();
        fw.advance_us(2_000);
        assert!(worker.step().is_some());
        let _ = pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(
            Angle::ZERO,
        ));
        fw.last_digital_write() == Some((DigitalPin::PPM, DigitalOutputLevel::High))
    });
    assert!(warning_tick.is_some());
    pkg.with_state(|state| {
        let ride_state = state.all_data_payloads().ride_state();
        assert_eq!(ride_state.run_state(), FloatOutBoyRunState::Running);
        assert!(state.all_data_payloads().duty_cycle().ratio().as_ratio() > 0.8);
        assert_eq!(
            ride_state.setpoint_adjustment(),
            FloatOutBoySetpointAdjustment::PushbackDuty
        );
        assert_eq!(
            state.all_data_payloads().beep_reason(),
            FloatOutBoyBeepReason::Duty
        );
    })
    .expect("package state");

    fw = fw.with_motor_erpm(1_200.0);
    let release_tick = (0..400).find(|_| {
        fw.clear_digital_writes();
        fw.advance_us(2_000);
        assert!(worker.step().is_some());
        let _ = pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(
            Angle::ZERO,
        ));
        fw.last_digital_write() == Some((DigitalPin::PPM, DigitalOutputLevel::Low))
    });
    assert!(release_tick.is_some());
}
#[test]
fn float_out_boy_main_thread_sleeps_with_fixed_loop_time_like_refloat() {
    let fw = FirmwareTest::new();
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut worker = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    assert_eq!(worker.initial_sleep(), Duration::from_millis(2));
    fw.advance_us(2_000);
    assert_eq!(worker.step(), Some(Duration::from_millis(2)));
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
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut main = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    let mut aux = pkg
        .worker::<super::FloatOutBoyAuxWorker>()
        .expect("aux worker");
    fw.advance_us(2_000);
    assert!(main.step().is_some());
    assert_eq!(aux.initial_sleep(), Duration::ZERO);
    assert_eq!(aux.step(), Some(Duration::from_micros(33_333)));
    assert_eq!(fw.thread_priority_change_count(), 1);
    assert_eq!(fw.thread_priorities()[0], ThreadPriority::try_new(-1).ok());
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
    use crate::package::state::{AuxBackupOutcome, AuxHousekeepingPlan};

    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.initialize_aux_odometer(OdometerMeters::from_meters(1_000));
    let AuxHousekeepingPlan::AttemptBackup(pending) = state.plan_aux_housekeeping(
        OdometerMeters::from_meters(1_201),
        SystemInstant::from_ticks(0),
    ) else {
        panic!("expected backup plan after threshold");
    };
    state.finish_aux_backup(pending, AuxBackupOutcome::Failed);

    assert_eq!(state.aux_backup_failures(), 1);
    assert!(state.aux_backup_due(OdometerMeters::from_meters(1_201)));
    let AuxHousekeepingPlan::AttemptBackup(pending) = state.plan_aux_housekeeping(
        OdometerMeters::from_meters(1_201),
        SystemInstant::from_ticks(60_000),
    ) else {
        panic!("expected retry backup plan after cooldown");
    };
    state.finish_aux_backup(pending, AuxBackupOutcome::Stored);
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
    let mut tick = prepare_float_out_boy_aux_thread_tick(&mut state, SystemInstant::from_ticks(0));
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

    let mut tick = prepare_float_out_boy_aux_thread_tick(&mut state, SystemInstant::from_ticks(0));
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

    let mut tick = prepare_float_out_boy_aux_thread_tick(&mut state, SystemInstant::from_ticks(0));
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

    let mut tick = prepare_float_out_boy_aux_thread_tick(&mut state, SystemInstant::from_ticks(0));
    tick.run(&firmware.telemetry(), 0.0, |_| {});
    state.finish_internal_led_tick(tick);
    let backup_due = state.aux_backup_due(OdometerMeters::from_meters(1_201));
    let crate::package::state::AuxHousekeepingPlan::AttemptBackup(pending) = state
        .plan_aux_housekeeping(
            OdometerMeters::from_meters(1_201),
            SystemInstant::from_ticks(0),
        )
    else {
        panic!("expected backup plan after threshold");
    };
    state.finish_aux_backup(pending, crate::package::state::AuxBackupOutcome::Failed);

    assert!(backup_due);
    assert_eq!(state.aux_backup_failures(), 1);
    assert!(state.aux_backup_due(OdometerMeters::from_meters(1_201)));
}

#[test]
fn failed_aux_backup_cools_down_and_retries_after_expiry() {
    let fw = FirmwareTest::new().with_ride_totals(
        OdometerMeters::from_meters(1_201),
        AmpHoursDischarged::ZERO,
        AmpHoursCharged::ZERO,
        WattHoursDischarged::ZERO,
        WattHoursCharged::ZERO,
        BatteryLevel::from_fraction(0.0),
    );
    fw.set_imu_ready(true);
    fw.set_backup_available(false);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut main = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    let mut aux = pkg
        .worker::<super::FloatOutBoyAuxWorker>()
        .expect("aux worker");
    pkg.with_state_mut(|state| {
        state.initialize_aux_odometer(OdometerMeters::from_meters(1_000));
    })
    .expect("package state");
    fw.advance_us(2_000);
    assert!(main.step().is_some());

    // First aux tick attempts backup (fails) without advancing `aux_odometer`, then cools down.
    assert!(aux.step().is_some());
    let after_failure = fw.with_effects(|effects| effects.firmware().clock().now());
    pkg.with_state(|state| {
        assert_eq!(state.aux_backup_failures(), 1);
        assert!(state.aux_backup_due(OdometerMeters::from_meters(1_201)));
        assert!(!matches!(
            state.plan_aux_housekeeping(OdometerMeters::from_meters(1_201), after_failure),
            crate::package::state::AuxHousekeepingPlan::AttemptBackup(_)
        ));
    })
    .expect("package state");

    // Repeated aux ticks during the 5 s cooldown do not retry `store_backup`.
    for _ in 0..3 {
        fw.advance_us(33_333);
        assert!(aux.step().is_some());
    }
    pkg.with_state(|state| {
        assert_eq!(state.aux_backup_failures(), 1);
        assert!(state.aux_backup_due(OdometerMeters::from_meters(1_201)));
    })
    .expect("package state");

    // A second failure after cooldown expiry re-arms the 5 s cooldown.
    fw.advance_us(6_000_000);
    assert!(aux.step().is_some());
    assert!(aux.step().is_some());
    pkg.with_state(|state| {
        assert_eq!(state.aux_backup_failures(), 2);
        assert!(state.aux_backup_due(OdometerMeters::from_meters(1_201)));
    })
    .expect("package state");

    // Once the 5 s cooldown expires and backup becomes available, the next tick retries and succeeds.
    fw.set_backup_available(true);
    fw.advance_us(6_000_000);
    assert!(aux.step().is_some());
    pkg.with_state(|state| {
        assert_eq!(state.aux_backup_failures(), 2);
        assert!(!state.aux_backup_due(OdometerMeters::from_meters(1_201)));
    })
    .expect("package state");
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

fn parked_ocv_payloads() -> FloatOutBoyAllDataPayloads {
    sample_all_data_payloads_with_ride_state(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal)
        .with_electrical_speed(ElectricalSpeed::new(Rpm::from_revolutions_per_minute(0.0)))
        .with_vehicle_speed(VehicleSpeed::new(Speed::from_meters_per_second(0.0)))
}

#[test]
fn ocv_startup_probe_requires_sampled_telemetry_and_true_zero_standstill() {
    let now = TimestampTicks::from_ticks(1);
    let mut unsampled = FloatOutBoyPackageState::default();
    assert_eq!(
        unsampled.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Startup
    );
    assert!(!unsampled.ocv_startup_probe_due(now));

    let zero_telemetry =
        crate::package::state::snapshot_motor_runtime(&FirmwareTest::new().telemetry());
    unsampled.refresh_motor_runtime_state_elapsed(
        &zero_telemetry,
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
    );
    assert!(unsampled.is_wheel_stationary());
    assert!(unsampled.ocv_startup_probe_due(now));

    for speed_erpm in [50.0, -50.0] {
        let mut moving = FloatOutBoyPackageState::new(parked_ocv_payloads().with_electrical_speed(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(speed_erpm)),
        ));
        moving.mark_motor_telemetry_sampled();
        assert!(!moving.is_wheel_stationary());
        assert!(!moving.ocv_startup_probe_due(TimestampTicks::from_ticks(60_001)));
    }
    for speed_mps in [0.1, -0.1] {
        let mut moving = FloatOutBoyPackageState::new(
            parked_ocv_payloads()
                .with_vehicle_speed(VehicleSpeed::new(Speed::from_meters_per_second(speed_mps))),
        );
        moving.mark_motor_telemetry_sampled();
        assert!(!moving.is_wheel_stationary());
        assert!(!moving.ocv_startup_probe_due(TimestampTicks::from_ticks(60_001)));
    }
}

#[test]
fn ocv_enable_and_save_wait_for_the_wheel_to_stop_even_when_disengaged() {
    let now = TimestampTicks::from_ticks(60_001);
    for moving in [
        parked_ocv_payloads().with_electrical_speed(ElectricalSpeed::new(
            Rpm::from_revolutions_per_minute(-1500.0),
        )),
        parked_ocv_payloads()
            .with_vehicle_speed(VehicleSpeed::new(Speed::from_meters_per_second(2.0))),
    ] {
        let mut state = FloatOutBoyPackageState::new(moving);
        state.mark_motor_telemetry_sampled();
        assert!(!state.ocv_startup_probe_due(now));
        state.apply_ocv_probe_outcome(crate::package::state::OcvProbeOutcome::SupportedSaved, now);
        state.mark_ocv_parked_save_needed();
        assert_eq!(state.parked_ocv_action_ready(now), None);
    }
}

#[test]
fn ocv_ram_only_startup_enable_triggers_persistence_retry_without_ride() {
    let now = TimestampTicks::from_ticks(60_001);
    let mut saved_state = FloatOutBoyPackageState::new(parked_ocv_payloads());
    saved_state.mark_motor_telemetry_sampled();
    saved_state
        .apply_ocv_probe_outcome(crate::package::state::OcvProbeOutcome::SupportedSaved, now);
    assert_eq!(saved_state.parked_ocv_action_ready(now), None);

    let mut ram_only_state = FloatOutBoyPackageState::new(parked_ocv_payloads());
    ram_only_state.mark_motor_telemetry_sampled();
    ram_only_state.apply_ocv_probe_outcome(
        crate::package::state::OcvProbeOutcome::SupportedRamOnly,
        now,
    );
    let Some(crate::package::state::ParkedOcvAction::Save { generation }) =
        ram_only_state.parked_ocv_action_ready(now)
    else {
        panic!("SupportedRamOnly must arm PendingInitialSave even without ride_pending");
    };
    ram_only_state.complete_parked_ocv_save(generation, now, Ok(TerminalProbeOutcome::Matched));
    assert_eq!(ram_only_state.parked_ocv_action_ready(now), None);
}

#[test]
fn probe_ocv_support_classifies_saved_ram_only_rejected_and_transient_replies() {
    let firmware = FirmwareTest::new();
    assert_eq!(
        super::probe_ocv_support(firmware.commands(), firmware.threads()),
        crate::package::state::OcvProbeOutcome::TransientFailure
    );

    firmware.set_terminal_reply(b"Invalid command: batt_soc\n");
    assert_eq!(
        super::probe_ocv_support(firmware.commands(), firmware.threads()),
        crate::package::state::OcvProbeOutcome::Unsupported
    );
    firmware.set_terminal_reply(b"Usage: batt_soc ...\n");
    assert_eq!(
        super::probe_ocv_support(firmware.commands(), firmware.threads()),
        crate::package::state::OcvProbeOutcome::TransientFailure
    );
    firmware.set_commands_available(false);
    assert_eq!(
        super::probe_ocv_support(firmware.commands(), firmware.threads()),
        crate::package::state::OcvProbeOutcome::Unsupported
    );
    firmware.set_commands_available(true);
    firmware.set_terminal_reply(b"OCV enable (RAM only - stop motor and save)\n");
    assert_eq!(
        super::probe_ocv_support(firmware.commands(), firmware.threads()),
        crate::package::state::OcvProbeOutcome::SupportedRamOnly
    );
    firmware.set_terminal_reply(b"OCV enable (saved)\n");
    assert_eq!(
        super::probe_ocv_support(firmware.commands(), firmware.threads()),
        crate::package::state::OcvProbeOutcome::SupportedSaved
    );
}

fn save_ocv_for_test(
    firmware: &FirmwareTest,
    reply: &[u8],
) -> Result<TerminalProbeOutcome, CommandError> {
    firmware.set_terminal_reply(reply);
    firmware.commands().probe_terminal_prefix(
        firmware.threads(),
        b"batt_soc ocv save",
        b"OCV EEPROM: saved",
        5,
    )
}

fn check_ocv_rest_for_test(
    firmware: &FirmwareTest,
    reply: &[u8],
) -> Result<vescpkg_rs::TerminalProbeBranchOutcome, CommandError> {
    firmware.set_terminal_reply(reply);
    firmware.commands().probe_terminal_branch(
        firmware.threads(),
        b"batt_soc ocv",
        vescpkg_rs::TerminalProbePatterns {
            primary_prefix: b"Coverage",
            primary_contains: Some(b"rest qualified"),
            secondary_prefix: None,
            reject_prefix: Some(b"Invalid command: batt_soc"),
        },
        5,
    )
}

#[test]
fn parked_ocv_save_arms_initial_save_and_waits_for_rest_qualification() {
    use crate::package::state::{OcvProbeOutcome, ParkedOcvAction};
    use vescpkg_rs::TerminalProbeBranchOutcome;

    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(parked_ocv_payloads());
    state.mark_motor_telemetry_sampled();
    let t0 = TimestampTicks::from_ticks(10_000);
    state.refresh_running_epochs(t0);
    assert_eq!(
        state.parked_ocv_action_ready(TimestampTicks::from_ticks(20_001)),
        None
    );

    state.apply_ocv_probe_outcome(OcvProbeOutcome::TransientFailure, t0);
    assert!(!state.ocv_startup_probe_due(TimestampTicks::from_ticks(20_000)));
    assert!(state.ocv_startup_probe_due(TimestampTicks::from_ticks(60_001)));

    firmware.set_terminal_reply(b"OCV enable (saved)\n");
    let supported = super::probe_ocv_support(firmware.commands(), firmware.threads());
    assert_eq!(supported, OcvProbeOutcome::SupportedSaved);
    state.apply_ocv_probe_outcome(supported, TimestampTicks::from_ticks(60_001));

    let t_park_1s = TimestampTicks::from_ticks(20_001);
    let Some(ParkedOcvAction::Save {
        generation: initial_gen,
    }) = state.parked_ocv_action_ready(t_park_1s)
    else {
        panic!("ride_pending promotes to PendingInitialSave");
    };
    let initial_outcome =
        save_ocv_for_test(&firmware, b"OCV EEPROM: RAM only - stop motor and save\n");
    assert_eq!(initial_outcome, Ok(TerminalProbeOutcome::Unmatched));
    state.complete_parked_ocv_save(initial_gen, t_park_1s, initial_outcome);
    assert_eq!(state.parked_ocv_action_ready(t_park_1s), None);
    state.complete_parked_ocv_save(
        initial_gen,
        TimestampTicks::from_ticks(30_002),
        Ok(TerminalProbeOutcome::Matched),
    );

    assert_eq!(
        state.parked_ocv_action_ready(TimestampTicks::from_ticks(360_000)),
        None
    );
    let t_park_35s = TimestampTicks::from_ticks(360_001);
    let Some(ParkedOcvAction::CheckRest {
        generation: rest_check_gen,
    }) = state.parked_ocv_action_ready(t_park_35s)
    else {
        panic!("rest check ready after 35s");
    };
    let in_trip = check_ocv_rest_for_test(
        &firmware,
        b"Coverage   : 42.0 % (10 updates, 0 aborts, in trip)\n",
    );
    assert_eq!(in_trip, Ok(TerminalProbeBranchOutcome::Unmatched));
    state.complete_parked_ocv_rest_check(rest_check_gen, t_park_35s, in_trip);
    assert_eq!(state.parked_ocv_action_ready(t_park_35s), None);
}

#[test]
fn parked_ocv_rest_save_retries_busy_and_noreply_before_settling_idle() {
    use crate::package::state::{OcvProbeOutcome, ParkedOcvAction};
    use vescpkg_rs::TerminalProbeBranchOutcome;

    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(parked_ocv_payloads());
    state.mark_motor_telemetry_sampled();
    state.apply_ocv_probe_outcome(
        OcvProbeOutcome::SupportedSaved,
        TimestampTicks::from_ticks(1),
    );
    state.mark_ocv_parked_save_needed();
    let Some(ParkedOcvAction::Save {
        generation: initial_gen,
    }) = state.parked_ocv_action_ready(TimestampTicks::from_ticks(20_001))
    else {
        panic!("initial save armed");
    };
    state.complete_parked_ocv_save(
        initial_gen,
        TimestampTicks::from_ticks(20_001),
        Ok(TerminalProbeOutcome::Matched),
    );

    let t_rest = TimestampTicks::from_ticks(360_001);
    let Some(ParkedOcvAction::CheckRest {
        generation: rest_check_gen,
    }) = state.parked_ocv_action_ready(t_rest)
    else {
        panic!("rest check armed");
    };
    let qualified = check_ocv_rest_for_test(
        &firmware,
        b"Coverage   : 42.0 % (10 updates, 0 aborts, rest qualified)\n",
    );
    assert_eq!(qualified, Ok(TerminalProbeBranchOutcome::Primary));
    state.complete_parked_ocv_rest_check(rest_check_gen, t_rest, qualified);
    let Some(ParkedOcvAction::Save {
        generation: rest_gen,
    }) = state.parked_ocv_action_ready(t_rest)
    else {
        panic!("qualified rest immediately arms PendingRestSave");
    };

    state.complete_parked_ocv_save(rest_gen, t_rest, Err(CommandError::Busy));
    assert_eq!(state.parked_ocv_action_ready(t_rest), None);
    state.complete_parked_ocv_save(
        rest_gen,
        TimestampTicks::from_ticks(370_002),
        Ok(TerminalProbeOutcome::NoReply),
    );
    let t_retry_2 = TimestampTicks::from_ticks(380_003);
    assert_eq!(
        state.parked_ocv_action_ready(t_retry_2),
        Some(ParkedOcvAction::Save {
            generation: rest_gen
        })
    );
    let rest_outcome = save_ocv_for_test(&firmware, b"OCV EEPROM: saved\n");
    assert_eq!(rest_outcome, Ok(TerminalProbeOutcome::Matched));
    state.complete_parked_ocv_save(rest_gen, t_retry_2, rest_outcome);
    assert_eq!(
        state.parked_ocv_action_ready(TimestampTicks::from_ticks(700_000)),
        None
    );
    assert_eq!(firmware.command_packet_count(), 2);
}

#[test]
fn stale_ocv_save_generation_and_exhausted_retries_do_not_clobber_state() {
    let mut state = FloatOutBoyPackageState::new(parked_ocv_payloads());
    state.mark_motor_telemetry_sampled();
    let t0 = TimestampTicks::from_ticks(10_000);
    state.apply_ocv_probe_outcome(crate::package::state::OcvProbeOutcome::SupportedSaved, t0);
    state.mark_ocv_parked_save_needed();
    let Some(crate::package::state::ParkedOcvAction::Save {
        generation: old_gen,
    }) = state.parked_ocv_action_ready(TimestampTicks::from_ticks(20_001))
    else {
        panic!("initial save armed");
    };

    // Re-engaging before completion advances generation so stale completions are ignored.
    state.mark_ocv_parked_save_needed();
    let Some(crate::package::state::ParkedOcvAction::Save {
        generation: new_gen,
    }) = state.parked_ocv_action_ready(TimestampTicks::from_ticks(20_002))
    else {
        panic!("re-armed save");
    };
    assert_ne!(new_gen, old_gen);
    state.complete_parked_ocv_save(
        old_gen,
        TimestampTicks::from_ticks(20_003),
        Ok(vescpkg_rs::TerminalProbeOutcome::Matched),
    );
    assert_eq!(
        state.parked_ocv_action_ready(TimestampTicks::from_ticks(20_004)),
        Some(crate::package::state::ParkedOcvAction::Save {
            generation: new_gen
        })
    );

    // Exhausting initial-save retries preserves AwaitingRestQualification instead of dropping rest save.
    for i in 0..3 {
        state.complete_parked_ocv_save(
            new_gen,
            TimestampTicks::from_ticks(30_000 + i * 20_000),
            Ok(vescpkg_rs::TerminalProbeOutcome::NoReply),
        );
    }
    assert_eq!(
        state.parked_ocv_action_ready(TimestampTicks::from_ticks(120_000)),
        None
    );
    let t_rest = TimestampTicks::from_ticks(360_001);
    let Some(crate::package::state::ParkedOcvAction::CheckRest {
        generation: rest_check_gen,
    }) = state.parked_ocv_action_ready(t_rest)
    else {
        panic!("initial-save exhaustion still allows post-rest check");
    };
    state.complete_parked_ocv_rest_check(
        rest_check_gen,
        t_rest,
        Ok(vescpkg_rs::TerminalProbeBranchOutcome::Primary),
    );
    let Some(crate::package::state::ParkedOcvAction::Save {
        generation: rest_save_gen,
    }) = state.parked_ocv_action_ready(t_rest)
    else {
        panic!("qualified rest arms final save");
    };
    state.complete_parked_ocv_save(
        rest_save_gen,
        t_rest,
        Ok(vescpkg_rs::TerminalProbeOutcome::Matched),
    );
    assert_eq!(
        state.parked_ocv_action_ready(TimestampTicks::from_ticks(500_000)),
        None
    );
}

#[test]
fn ocv_rest_check_exhaustion_settles_to_idle_and_rejection_marks_unsupported() {
    let mut state = FloatOutBoyPackageState::new(parked_ocv_payloads());
    state.mark_motor_telemetry_sampled();
    let t0 = TimestampTicks::from_ticks(10_000);
    state.apply_ocv_probe_outcome(crate::package::state::OcvProbeOutcome::SupportedSaved, t0);
    state.mark_ocv_parked_save_needed();
    let Some(crate::package::state::ParkedOcvAction::Save { generation }) =
        state.parked_ocv_action_ready(TimestampTicks::from_ticks(20_000))
    else {
        panic!("initial save armed");
    };
    state.complete_parked_ocv_save(
        generation,
        TimestampTicks::from_ticks(20_000),
        Ok(TerminalProbeOutcome::Matched),
    );

    let mut check_time = 360_001_u32;
    for _ in 0..20 {
        let now = TimestampTicks::from_ticks(check_time);
        let Some(crate::package::state::ParkedOcvAction::CheckRest {
            generation: check_gen,
        }) = state.parked_ocv_action_ready(now)
        else {
            panic!("rest check expected before check cap");
        };
        state.complete_parked_ocv_rest_check(
            check_gen,
            now,
            Ok(vescpkg_rs::TerminalProbeBranchOutcome::Unmatched),
        );
        check_time = check_time.saturating_add(160_000);
    }
    assert_eq!(
        state.parked_ocv_action_ready(TimestampTicks::from_ticks(check_time + 200_000)),
        None
    );

    // Explicit rejection on rest check marks Unsupported cleanly.
    let mut reject_state = FloatOutBoyPackageState::new(parked_ocv_payloads());
    reject_state.mark_motor_telemetry_sampled();
    reject_state
        .apply_ocv_probe_outcome(crate::package::state::OcvProbeOutcome::SupportedSaved, t0);
    reject_state.mark_ocv_parked_save_needed();
    let Some(crate::package::state::ParkedOcvAction::Save {
        generation: init_gen,
    }) = reject_state.parked_ocv_action_ready(TimestampTicks::from_ticks(20_000))
    else {
        panic!("initial save armed");
    };
    reject_state.complete_parked_ocv_save(
        init_gen,
        TimestampTicks::from_ticks(20_000),
        Ok(TerminalProbeOutcome::Matched),
    );
    let Some(crate::package::state::ParkedOcvAction::CheckRest {
        generation: check_gen,
    }) = reject_state.parked_ocv_action_ready(TimestampTicks::from_ticks(360_001))
    else {
        panic!("rest check armed");
    };
    reject_state.complete_parked_ocv_rest_check(
        check_gen,
        TimestampTicks::from_ticks(360_001),
        Ok(vescpkg_rs::TerminalProbeBranchOutcome::Rejected),
    );
    reject_state.mark_ocv_parked_save_needed();
    assert_eq!(
        reject_state.parked_ocv_action_ready(TimestampTicks::from_ticks(500_000)),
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

#[test]
fn failed_aux_backup_cools_down_without_starving_ocv_housekeeping() {
    let fw = FirmwareTest::new().with_ride_totals(
        OdometerMeters::from_meters(1_201),
        AmpHoursDischarged::ZERO,
        AmpHoursCharged::ZERO,
        WattHoursDischarged::ZERO,
        WattHoursCharged::ZERO,
        BatteryLevel::from_fraction(0.0),
    );
    fw.set_imu_ready(true);
    fw.set_backup_available(false);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut main = pkg
        .worker::<super::FloatOutBoyMainWorker>()
        .expect("main worker");
    let mut aux = pkg
        .worker::<super::FloatOutBoyAuxWorker>()
        .expect("aux worker");
    pkg.with_state_mut(|state| {
        *state = FloatOutBoyPackageState::new(parked_ocv_payloads());
        state.initialize_aux_odometer(OdometerMeters::from_meters(1_000));
        state.finish_startup_configure(crate::package::state::FirmwareImuMigration::NotRequired);
        state.mark_ocv_parked_save_needed();
    })
    .expect("package state");
    fw.advance_us(2_000);
    assert!(main.step().is_some());
    // Wait past the 1 s disengage persistence delay so OCV writes are eligible once parked.
    fw.advance_us(1_500_000);

    // First aux tick attempts backup (fails) without advancing `aux_odometer`, then cools down.
    fw.set_terminal_reply(b"OCV enable (saved)\n");
    assert!(aux.step().is_some());
    let after_failure = fw.with_effects(|effects| effects.firmware().clock().now());
    pkg.with_state(|state| {
        assert_eq!(state.aux_backup_failures(), 1);
        assert!(state.aux_backup_due(OdometerMeters::from_meters(1_201)));
        assert!(matches!(
            state.plan_aux_housekeeping(OdometerMeters::from_meters(1_201), after_failure),
            crate::package::state::AuxHousekeepingPlan::Idle
        ));
    })
    .expect("package state");

    // Next aux tick (33 ms later, still in backup cooldown) proceeds with OCV startup probe.
    fw.advance_us(33_333);
    assert!(aux.step().is_some());
    assert_eq!(fw.command_packet_count(), 1);

    // Following aux tick runs the armed parked OCV save even while backup remains pending.
    fw.set_terminal_reply(b"OCV EEPROM: saved\n");
    fw.advance_us(33_333);
    assert!(aux.step().is_some());
    assert_eq!(fw.command_packet_count(), 2);
    pkg.with_state(|state| {
        assert_eq!(state.aux_backup_failures(), 1);
        assert!(state.aux_backup_due(OdometerMeters::from_meters(1_201)));
        assert_eq!(
            state.parked_ocv_action_ready(TimestampTicks::from_ticks(100_000)),
            None
        );
    })
    .expect("package state");

    // Once the cooldown elapses and firmware backup becomes available, backup succeeds and clears.
    fw.set_backup_available(true);
    fw.advance_us(6_000_000);
    assert!(aux.step().is_some());
    pkg.with_state(|state| {
        assert_eq!(state.aux_backup_failures(), 1);
        assert!(!state.aux_backup_due(OdometerMeters::from_meters(1_201)));
    })
    .expect("package state");

    // Wait past 35 s post-disengage: first aux tick refreshes motor config (> 0.5 s elapsed),
    // then the next aux tick checks `batt_soc ocv`, stays waiting on `in trip`, and finally
    // dispatches `batt_soc ocv save` once `rest qualified` appears.
    fw.advance_us(30_000_000);
    assert!(aux.step().is_some());
    fw.advance_us(33_333);
    fw.set_terminal_reply(b"Coverage   : 42.0 % (10 updates, 0 aborts, in trip)\n");
    assert!(aux.step().is_some());
    assert_eq!(fw.command_packet_count(), 3);
    let mut cmd_buf = [0_u8; 32];
    let cmd_len = fw.copy_command_packet(2, &mut cmd_buf).expect("ocv check");
    assert_eq!(&cmd_buf[1..cmd_len], b"batt_soc ocv");

    fw.advance_us(16_000_000);
    assert!(aux.step().is_some());
    fw.advance_us(33_333);
    fw.set_terminal_reply(b"Coverage   : 42.0 % (10 updates, 0 aborts, rest qualified)\n");
    assert!(aux.step().is_some());
    assert_eq!(fw.command_packet_count(), 4);

    fw.advance_us(33_333);
    fw.set_terminal_reply(b"OCV EEPROM: saved\n");
    assert!(aux.step().is_some());
    assert_eq!(fw.command_packet_count(), 5);
    let save_len = fw.copy_command_packet(4, &mut cmd_buf).expect("ocv save");
    assert_eq!(&cmd_buf[1..save_len], b"batt_soc ocv save");
    pkg.with_state(|state| {
        assert_eq!(
            state.parked_ocv_action_ready(TimestampTicks::from_ticks(1_000_000)),
            None
        );
    })
    .expect("package state");
}

#[test]
fn ocv_startup_probe_bounds_transient_and_unmatched_retries_before_unsupported() {
    let mut state = FloatOutBoyPackageState::new(parked_ocv_payloads());
    state.mark_motor_telemetry_sampled();
    let t0 = TimestampTicks::from_ticks(15_000);
    state.mark_ocv_parked_save_needed();
    assert!(state.ocv_startup_probe_due(t0));

    // Initial failure + 2 cooldown retries keep probing retryable, then lock Unsupported.
    state.apply_ocv_probe_outcome(crate::package::state::OcvProbeOutcome::TransientFailure, t0);
    assert!(!state.ocv_startup_probe_due(TimestampTicks::from_ticks(30_000)));
    let t1 = TimestampTicks::from_ticks(70_000);
    assert!(state.ocv_startup_probe_due(t1));

    state.apply_ocv_probe_outcome(crate::package::state::OcvProbeOutcome::TransientFailure, t1);
    let t2 = TimestampTicks::from_ticks(130_000);
    assert!(state.ocv_startup_probe_due(t2));

    state.apply_ocv_probe_outcome(crate::package::state::OcvProbeOutcome::TransientFailure, t2);
    let t_later = TimestampTicks::from_ticks(1_000_000);
    assert!(!state.ocv_startup_probe_due(t_later));
    assert_eq!(state.parked_ocv_action_ready(t_later), None);

    // Subsequent rides remain Unsupported cleanly rather than looping every 5 s.
    state.mark_ocv_parked_save_needed();
    assert!(!state.ocv_startup_probe_due(t_later));
    assert_eq!(state.parked_ocv_action_ready(t_later), None);
}
