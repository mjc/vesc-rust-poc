use super::*;
use crate::motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT;
use crate::package::imu_callback::FloatOutBoyImuRead;
use crate::package::test_support::FloatOutBoyAppDataTestExt;
use crate::package::test_support::{
    collect_beeper_ticks, output_alpha, run_stationary_imu_tick,
    sample_all_data_payloads_with_ride_state, stationary_imu_sample,
    tick_float_out_boy_state_and_handle_packet,
};
use crate::protocol::{FloatOutBoyFootpadSample, FloatOutBoyFootpadState, FloatOutBoyRideState};
use vescpkg_rs::WireByte;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    Angle, AngleCurrentGain, AngularVelocity, Current, DutyCycle, ImuAngularRate,
    ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw, MotorCurrent, RateCurrentGain,
    Ratio, SignedRatio, Temperature, TemperatureLimitStart, Voltage,
};

fn send_flywheel(
    state: &mut FloatOutBoyPackageState,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    packet: &[u8],
) -> bool {
    state.dispatch_app_data_packet(
        telemetry,
        &mut || {
            vescpkg_rs::test_support::with_firmware_effects(|effects| {
                effects.firmware().clock().now()
            })
        },
        &mut |_bytes| true,
        packet,
    )
}

fn ready_at(pitch: Angle, roll: Angle) -> FloatOutBoyAllDataPayloads {
    sample_all_data_payloads_with_ride_state(FloatOutBoyRunState::Ready, FloatOutBoyMode::Normal)
        .with_roll(roll)
        .with_pitch(pitch)
}

fn flywheel_packet(payload: &[u8]) -> std::vec::Vec<u8> {
    let mut packet = std::vec![
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::Flywheel.id(),
    ];
    packet.extend_from_slice(payload);
    packet
}

fn set_ride_state(state: &mut FloatOutBoyPackageState, run_state: FloatOutBoyRunState) {
    let previous = state.all_data_payloads.ride_state();
    let ride_state = FloatOutBoyRideState::new(
        run_state,
        previous.mode(),
        previous.setpoint_adjustment(),
        previous.stop_condition(),
    )
    .with_charging(previous.charging())
    .with_wheelslip(previous.wheelslip())
    .with_darkride(previous.darkride());
    state.all_data_payloads = state.all_data_payloads.with_ride_state(ride_state);
}

fn set_footpad(state: &mut FloatOutBoyPackageState, footpad: FloatOutBoyFootpadState) {
    state.all_data_payloads = state
        .all_data_payloads
        .with_footpad(FloatOutBoyFootpadSample::new(
            Voltage::ZERO,
            Voltage::ZERO,
            footpad,
        ));
}

fn refresh_imu_and_finish_flywheel_restore(
    state: &mut FloatOutBoyPackageState,
    firmware: &FirmwareTest,
    now: SystemInstant,
) -> bool {
    let restore = state.refresh_imu_runtime_state(&firmware.imu(), now);
    if restore {
        let loaded = firmware.with_effects(load_persisted_config);
        state.begin_restore_persisted_config(&loaded, now);
        let migration = firmware.with_effects(migrate_legacy_firmware_imu_settings);
        state.finish_configure_active(migration);
    }
    restore
}

fn refresh_konami_at(state: &mut FloatOutBoyPackageState, pitch: Angle, ticks: u32) {
    state.refresh_konami_runtime_state(pitch, SystemInstant::from_ticks(ticks));
}

fn set_duty_cycle(state: &mut FloatOutBoyPackageState, duty_cycle: DutyCycle) {
    state.all_data_payloads = state
        .all_data_payloads
        .with_motor_battery_voltage(BatteryVoltage::new(Voltage::from_volts(60.0)))
        .with_duty_cycle(duty_cycle);
}

#[test]
fn flywheel_start_calibrates_upright_attitude_and_applies_payload_overrides() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(ready_at(
        Angle::from_degrees(80.0),
        Angle::from_degrees(12.0),
    ));

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || SystemInstant::from_ticks(0),
        &mut |_bytes| true,
        &flywheel_packet(&[0x81, 90, 50, 30, 20, 1, 12]),
    ));

    let ride_state = state.all_data_payloads().ride_state();
    assert_eq!(ride_state.mode(), FloatOutBoyMode::Flywheel);
    assert_f32_eq!(
        state
            .serialized_config
            .balance()
            .kp()
            .effective_amps_per_degree(),
        9.0
    );
    assert_f32_eq!(
        state
            .serialized_config
            .balance()
            .kp2()
            .as_amps_per_degree_per_second(),
        0.5,
    );
    assert_f32_eq!(
        state
            .serialized_config
            .startup()
            .pitch_tolerance()
            .as_degrees(),
        0.2
    );
    assert_f32_eq!(
        state
            .serialized_config
            .startup()
            .roll_tolerance()
            .as_degrees(),
        25.0
    );
    assert_f32_eq!(
        state.serialized_config.faults().pitch_angle().as_degrees(),
        6.0
    );
    assert_f32_eq!(
        state.serialized_config.faults().roll_angle().as_degrees(),
        35.0
    );
    assert_f32_eq!(
        state.serialized_config.duty_pushback_angle().as_degrees(),
        3.0
    );
    assert_f32_eq!(
        state.serialized_config.duty_pushback_threshold().as_ratio(),
        0.2
    );
}

#[test]
fn flywheel_uses_unserialized_command_values_like_float_out_boy_runtime() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));
    assert!(send_flywheel(
        &mut state,
        &firmware.telemetry(),
        &flywheel_packet(&[0x81, 1, 20, 3, 20, 1]),
    ));

    // C compares against the live `cfg[4] * 0.01f` value; rounding during
    // scaled float16 serialization now also preserves `0.2` on read-back.
    assert_eq!(
        state.runtime_duty_pushback_threshold(),
        WireByte::new(20).scaled(0.01, 0.0, Ratio::from_ratio_const)
    );
    assert_eq!(
        state.runtime_duty_pushback_angle(),
        WireByte::new(3).scaled(0.1, 0.0, Angle::from_degrees)
    );
    let balance = state.runtime_balance_loop_config();
    assert_eq!(
        balance.kp,
        WireByte::new(1).scaled(0.1, 0.0, AngleCurrentGain::new)
    );
    assert_eq!(
        balance.kp2,
        WireByte::new(20).scaled(0.01, 0.0, RateCurrentGain::new)
    );
    assert_f32_eq!(
        state.serialized_config.duty_pushback_threshold().as_ratio(),
        0.2
    );
}

#[test]
fn flywheel_zero_override_bytes_use_typed_runtime_defaults() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));

    assert!(send_flywheel(
        &mut state,
        &firmware.telemetry(),
        &flywheel_packet(&[0x81, 0, 0, 0, 0, 1]),
    ));

    let balance = state.runtime_balance_loop_config();
    assert_eq!(balance.kp, AngleCurrentGain::new(8.0));
    assert_eq!(balance.kp2, RateCurrentGain::new(0.3));
    assert_eq!(
        state.runtime_duty_pushback_angle(),
        Angle::from_degrees(2.0),
    );
    assert_eq!(
        state.runtime_duty_pushback_threshold(),
        Ratio::from_ratio_const(0.1),
    );
}

#[test]
fn flywheel_start_rejects_first_calibration_below_seventy_degrees() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(69.0), Angle::ZERO));
    let before = state.serialized_config;

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || SystemInstant::from_ticks(0),
        &mut |_bytes| true,
        &flywheel_packet(&[0x81, 0, 0, 0, 0, 1]),
    ));

    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal,
    );
    assert_eq!(state.serialized_config, before);
}

#[test]
fn flywheel_reuses_calibration_until_valid_forced_recalibration() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(ready_at(
        Angle::from_degrees(80.0),
        Angle::from_degrees(10.0),
    ));
    let start = flywheel_packet(&[0x81, 0, 0, 0, 0, 1]);
    let stop = flywheel_packet(&[0x80, 0, 0, 0, 0, 1]);

    assert!(send_flywheel(&mut state, &firmware.telemetry(), &start));
    assert!(send_flywheel(&mut state, &firmware.telemetry(), &stop));
    state.all_data_payloads = ready_at(Angle::from_degrees(30.0), Angle::from_degrees(20.0));

    assert!(send_flywheel(&mut state, &firmware.telemetry(), &start));
    let reused = state.flywheel_attitude(
        FloatOutBoyMode::Flywheel,
        Angle::from_degrees(30.0),
        Angle::from_degrees(20.0),
    );
    assert_f32_eq!(reused.0.as_degrees(), 50.0);
    assert_f32_eq!(reused.1.as_degrees(), 10.0);

    assert!(send_flywheel(&mut state, &firmware.telemetry(), &stop));
    state.all_data_payloads = ready_at(Angle::from_degrees(85.0), Angle::from_degrees(30.0));
    assert!(send_flywheel(
        &mut state,
        &firmware.telemetry(),
        &flywheel_packet(&[0x82, 0, 0, 0, 0, 1,]),
    ));
    let recalibrated = state.flywheel_attitude(
        FloatOutBoyMode::Flywheel,
        Angle::from_degrees(85.0),
        Angle::from_degrees(30.0),
    );
    assert!(recalibrated.0.as_degrees().abs() < 0.000_01);
    assert!(recalibrated.1.as_degrees().abs() < 0.000_01);
}

#[test]
fn flywheel_stop_from_ready_or_running_restores_config_and_runtime_derivations() {
    for run_state in [FloatOutBoyRunState::Ready, FloatOutBoyRunState::Running] {
        let firmware = FirmwareTest::new();
        firmware.set_clock_ticks(42);
        let mut state =
            FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));
        state.idle_ticks = SystemInstant::from_ticks(7);
        assert!(state.serialized_config.editor().set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(12.0)
        ));
        assert!(state.serialized_config.editor().set(
            crate::config::FloatOutBoyConfigImage::BEEPER_ENABLED_FIELD,
            true
        ));
        let requested = state.serialized_config;
        assert!(state.store_serialized_config(requested.as_bytes()));
        for _ in 0..240 {
            let _ = state.tick_beeper();
        }
        let persisted = state.serialized_config;
        let duty_threshold = state.runtime_duty_pushback_threshold();
        let duty_angle = state.runtime_duty_pushback_angle();
        let duty_step = state.runtime_duty_pushback_step();
        let return_step = state.runtime_tiltback_return_step();
        let balance = state.runtime_balance_loop_config();

        assert!(state.dispatch_app_data_packet(
            &firmware.telemetry(),
            &mut || SystemInstant::from_ticks(99),
            &mut |_bytes| true,
            &flywheel_packet(&[0x81, 90, 50, 30, 20, 1]),
        ));
        for _ in 0..900 {
            let _ = state.tick_beeper();
        }
        assert_eq!(state.idle_ticks, SystemInstant::from_ticks(7));
        set_ride_state(&mut state, run_state);
        set_footpad(&mut state, FloatOutBoyFootpadState::None);
        assert!(state.dispatch_app_data_packet(
            &firmware.telemetry(),
            &mut || SystemInstant::from_ticks(99),
            &mut |_bytes| true,
            &flywheel_packet(&[0x80, 0, 0, 0, 0, 0]),
        ));
        assert_eq!(state.idle_ticks, SystemInstant::from_ticks(99));

        assert_eq!(
            state.all_data_payloads().ride_state().mode(),
            FloatOutBoyMode::Normal,
        );
        assert_eq!(state.serialized_config, persisted);
        assert_eq!(state.runtime_duty_pushback_threshold(), duty_threshold);
        assert_eq!(state.runtime_duty_pushback_angle(), duty_angle);
        assert_eq!(state.runtime_duty_pushback_step(), duty_step);
        assert_eq!(state.runtime_tiltback_return_step(), return_step);
        assert_eq!(state.runtime_balance_loop_config(), balance);
        assert_eq!(
            state.take_beeper_level(),
            Some(FloatOutBoyBeeperLevel::High)
        );
        let changes = collect_beeper_ticks(&mut state, 1..=240);
        assert_eq!(
            changes,
            [
                (6, FloatOutBoyBeeperLevel::Low),
                (12, FloatOutBoyBeeperLevel::High),
                (18, FloatOutBoyBeeperLevel::Low),
            ],
        );
    }
}

#[test]
fn rejected_forced_recalibration_restores_the_persisted_config() {
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    let mut state = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));
    assert!(state.serialized_config.editor().set(
        crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
        vescpkg_rs::AngleCurrentGain::new(12.0)
    ));
    let persisted = *state.serialized_config.as_bytes();
    assert!(state.store_serialized_config(&persisted));
    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || SystemInstant::from_ticks(0),
        &mut |_bytes| true,
        &flywheel_packet(&[0x81, 90, 50, 30, 20, 1]),
    ));
    state.all_data_payloads = state
        .all_data_payloads
        .with_roll(Angle::ZERO)
        .with_pitch(Angle::ZERO);
    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Flywheel,
    );
    assert_f32_eq!(
        state
            .serialized_config
            .balance()
            .kp()
            .effective_amps_per_degree(),
        9.0
    );

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || SystemInstant::from_ticks(2),
        &mut |_bytes| true,
        &flywheel_packet(&[0x82, 0, 0, 0, 0, 1]),
    ));

    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal,
    );
    assert_f32_eq!(
        state
            .serialized_config
            .balance()
            .kp()
            .effective_amps_per_degree(),
        12.0
    );
}

#[test]
fn flywheel_runtime_applies_calibrated_pitch_and_roll_offsets() {
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    let mut state = FloatOutBoyPackageState::new(ready_at(
        Angle::from_degrees(80.0),
        Angle::from_degrees(12.0),
    ));
    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || SystemInstant::from_ticks(0),
        &mut |_bytes| true,
        &flywheel_packet(&[0x81, 0, 0, 0, 0, 1]),
    ));
    firmware.set_imu_attitude(
        Angle::from_degrees(15.0),
        Angle::from_degrees(75.0),
        Angle::ZERO,
    );

    state.refresh_imu_runtime_state(&firmware.imu(), SystemInstant::from_ticks(1));

    let payloads = state.all_data_payloads();
    assert!((payloads.pitch() - Angle::from_degrees(5.0)).abs() < Angle::from_degrees(0.001));
    assert!((payloads.roll() - Angle::from_degrees(3.0)).abs() < Angle::from_degrees(0.001));
    assert!(
        (payloads.balance_pitch() - Angle::from_degrees(5.0)).abs() < Angle::from_degrees(0.001)
    );
}

#[test]
fn flywheel_pitch_rate_projection_uses_raw_roll_before_calibration_offset() {
    fn balance_current(gyro_pitch: AngularVelocity) -> Current {
        let firmware = FirmwareTest::new();
        firmware.set_imu_ready(true);
        let mut state = FloatOutBoyPackageState::new(ready_at(
            Angle::from_degrees(80.0),
            Angle::from_degrees(90.0),
        ));
        assert!(state.dispatch_app_data_packet(
            &firmware.telemetry(),
            &mut || SystemInstant::from_ticks(0),
            &mut |_bytes| true,
            &flywheel_packet(&[0x81, 0, 0, 0, 0, 1]),
        ));
        set_ride_state(&mut state, FloatOutBoyRunState::Running);
        set_footpad(&mut state, FloatOutBoyFootpadState::None);
        firmware.set_imu_attitude(
            Angle::from_degrees(90.0),
            Angle::from_degrees(80.0),
            Angle::ZERO,
        );
        firmware.set_imu_angular_rate(ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::ZERO),
            ImuAngularRatePitch::new(gyro_pitch),
            ImuAngularRateYaw::new(AngularVelocity::ZERO),
        ));

        firmware.set_clock_ticks(1);
        let template = stationary_imu_sample(Angle::ZERO);
        let sample = ImuReadSample::from_parts(
            template.acceleration(),
            ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::ZERO),
                ImuAngularRatePitch::new(gyro_pitch),
                ImuAngularRateYaw::new(AngularVelocity::ZERO),
            ),
            template.magnetic_field(),
            template.period(),
        );
        vescpkg_rs::test_support::TestCallbackContext::new(&mut state)
            .imu_read::<FloatOutBoyImuRead>(sample);
        assert!(!refresh_imu_and_finish_flywheel_restore(
            &mut state,
            &firmware,
            SystemInstant::from_ticks(1),
        ));

        firmware.commanded_current().current()
    }

    let stationary = balance_current(AngularVelocity::ZERO);
    let pitching = balance_current(AngularVelocity::from_degrees_per_second(10.0));

    // Float Out Boy computes pitch-rate projection from the raw 90-degree roll, so
    // gyro pitch is fully suppressed even though the calibrated roll is zero.
    assert!((pitching - stationary).abs() < Current::from_amps(0.0001));
}

#[test]
fn flywheel_applies_duty_pushback_without_exposing_pushback_status() {
    let firmware = FirmwareTest::new().with_temperature_limit_starts(
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(85.0)),
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(95.0)),
    );
    firmware.set_imu_ready(true);
    firmware.set_imu_attitude(Angle::ZERO, Angle::from_degrees(80.0), Angle::ZERO);
    let mut state = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));
    let ready_payloads = state.all_data_payloads;
    state.refresh_motor_runtime_state(&firmware.telemetry());
    state.all_data_payloads = ready_payloads;
    assert!(send_flywheel(
        &mut state,
        &firmware.telemetry(),
        &flywheel_packet(&[0x81, 0, 0, 0, 0, 1]),
    ));
    set_ride_state(&mut state, FloatOutBoyRunState::Running);
    set_footpad(&mut state, FloatOutBoyFootpadState::None);
    set_duty_cycle(
        &mut state,
        DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
    );
    let initial_board_setpoint = state.all_data_payloads().setpoints().board();
    let duty_step = Angle::from_degrees(5.0 / 500.0);

    state.refresh_imu_runtime_state(&firmware.imu(), SystemInstant::from_ticks(1));

    let payloads = state.all_data_payloads();
    assert_eq!(
        payloads.setpoints().board(),
        initial_board_setpoint + duty_step
    );
    assert_eq!(
        payloads.ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );

    set_duty_cycle(
        &mut state,
        DutyCycle::new(SignedRatio::from_ratio_const(0.0)),
    );
    state.refresh_imu_runtime_state(&firmware.imu(), SystemInstant::from_ticks(2));

    assert_eq!(
        state.all_data_payloads().setpoints().board(),
        initial_board_setpoint + duty_step - duty_step,
    );
}

#[test]
fn flywheel_roll_wrap_uses_float_out_boy_strict_boundaries() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));
    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || SystemInstant::from_ticks(0),
        &mut |_bytes| true,
        &flywheel_packet(&[0x81, 0, 0, 0, 0, 1]),
    ));

    let transformed_roll = |roll| {
        state
            .flywheel_attitude(FloatOutBoyMode::Flywheel, Angle::ZERO, roll)
            .1
    };

    assert_eq!(
        transformed_roll(Angle::from_degrees(-200.0)),
        Angle::from_degrees(-200.0)
    );
    assert_eq!(
        transformed_roll(Angle::from_degrees(200.0)),
        Angle::from_degrees(200.0)
    );
    assert_eq!(
        transformed_roll(Angle::from_degrees(-201.0)),
        Angle::from_degrees(159.0)
    );
    assert_eq!(
        transformed_roll(Angle::from_degrees(201.0)),
        Angle::from_degrees(-159.0)
    );
}

#[test]
fn flywheel_defaults_optional_speed_and_relaxed_roll_match_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));

    assert!(state.dispatch_app_data_packet(
        &firmware.telemetry(),
        &mut || SystemInstant::from_ticks(0),
        &mut |_bytes| true,
        &flywheel_packet(&[0x85, 0, 0, 0, 0, 1, 99]),
    ));

    assert_f32_eq!(
        state
            .serialized_config
            .balance()
            .kp()
            .effective_amps_per_degree(),
        8.0
    );
    assert_f32_eq!(
        state
            .serialized_config
            .balance()
            .kp2()
            .as_amps_per_degree_per_second(),
        0.3
    );
    assert_f32_eq!(
        state.serialized_config.faults().roll_angle().as_degrees(),
        90.0
    );
    assert_f32_eq!(
        state
            .serialized_config
            .duty_pushback_speed()
            .as_degrees_per_second(),
        49.5
    );
    assert_f32_eq!(
        state
            .serialized_config
            .tiltback_return_speed()
            .as_degrees_per_second(),
        49.5
    );
}

#[test]
fn flywheel_rejection_matrix_never_mutates_package_state() {
    let valid = flywheel_packet(&[0x81, 0, 0, 0, 0, 1]);
    let mut malformed = std::vec::Vec::new();
    for length in 0..valid.len() {
        malformed.push(valid[..length].to_vec());
    }
    let mut wrong_package = valid.clone();
    wrong_package[0] = wrong_package[0].wrapping_add(1);
    malformed.push(wrong_package);
    let mut wrong_command = valid.clone();
    wrong_command[1] = wrong_command[1].wrapping_add(1);
    malformed.push(wrong_command);
    malformed.push(flywheel_packet(&[0x01, 0, 0, 0, 0, 1]));

    let firmware = FirmwareTest::new();
    for packet in malformed {
        let mut state =
            FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));
        let before = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));

        assert!(
            !send_flywheel(&mut state, &firmware.telemetry(), &packet),
            "packet={packet:?}"
        );
        assert_eq!(state, before, "packet={packet:?}");
    }

    for run_state in [
        FloatOutBoyRunState::Disabled,
        FloatOutBoyRunState::Startup,
        FloatOutBoyRunState::Running,
    ] {
        let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
            run_state,
            FloatOutBoyMode::Normal,
        ));
        let before = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
            run_state,
            FloatOutBoyMode::Normal,
        ));

        assert!(send_flywheel(&mut state, &firmware.telemetry(), &valid));
        assert_eq!(state, before, "run_state={run_state:?}");
    }

    let mut handtest = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::HandTest,
    ));
    let before = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::HandTest,
    ));

    assert!(send_flywheel(&mut handtest, &firmware.telemetry(), &valid));
    assert_eq!(handtest, before);
}

#[test]
fn flywheel_konami_uses_the_typed_start_path_after_invalid_sequence_reset() {
    let firmware = FirmwareTest::new();
    let mut konami = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));
    set_footpad(&mut konami, FloatOutBoyFootpadState::Left);
    refresh_konami_at(&mut konami, Angle::from_degrees(80.0), 1_501);
    set_footpad(&mut konami, FloatOutBoyFootpadState::Right);
    refresh_konami_at(&mut konami, Angle::from_degrees(80.0), 3_002);
    assert_eq!(
        konami.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal,
    );

    for (index, footpad) in [
        FloatOutBoyFootpadState::Left,
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Right,
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Left,
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Right,
        FloatOutBoyFootpadState::None,
    ]
    .into_iter()
    .enumerate()
    {
        set_footpad(&mut konami, footpad);
        refresh_konami_at(
            &mut konami,
            Angle::from_degrees(80.0),
            4_503 + u32::try_from(index).unwrap_or(u32::MAX) * 1_501,
        );
    }

    let mut direct = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));
    assert!(send_flywheel(
        &mut direct,
        &firmware.telemetry(),
        &flywheel_packet(&[0x82, 0, 0, 0, 0, 1,]),
    ));

    assert_eq!(
        konami.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Flywheel,
    );
    assert_eq!(konami.serialized_config, direct.serialized_config);
    assert_eq!(
        konami.runtime_balance_loop_config(),
        direct.runtime_balance_loop_config()
    );
    assert_eq!(
        konami.flywheel_attitude(
            FloatOutBoyMode::Flywheel,
            Angle::from_degrees(80.0),
            Angle::ZERO,
        ),
        direct.flywheel_attitude(
            FloatOutBoyMode::Flywheel,
            Angle::from_degrees(80.0),
            Angle::ZERO,
        ),
    );
}

#[test]
fn flywheel_konami_uses_the_current_imu_pitch_like_float_out_boy() {
    let mut state = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));

    for (index, footpad) in [
        FloatOutBoyFootpadState::Left,
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Right,
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Left,
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Right,
        FloatOutBoyFootpadState::None,
    ]
    .into_iter()
    .enumerate()
    {
        set_footpad(&mut state, footpad);
        refresh_konami_at(
            &mut state,
            Angle::ZERO,
            u32::try_from(index + 1).unwrap_or(u32::MAX) * 1_501,
        );
    }

    // Refloat refreshes `d->imu.pitch` before the READY Konami gate at
    // `main.c:775,947-953`; the previous tick's 80-degree payload must not
    // arm Flywheel after the current sample has returned to zero.
    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal,
    );
}

#[test]
fn headlight_konami_actions_are_temporary_and_start_confirmation() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(ready_at(Angle::ZERO, Angle::ZERO));
    set_footpad(&mut state, FloatOutBoyFootpadState::None);
    let mut config = state.serialized_config.as_bytes().to_vec();
    config[232] = crate::leds::FloatOutBoyLedMode::Both.id();
    assert!(state.store_serialized_config(&config));
    assert!(state.serialized_config.headlights_enabled());

    for (index, footpad) in [
        FloatOutBoyFootpadState::Right,
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Right,
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Left,
    ]
    .into_iter()
    .enumerate()
    {
        set_footpad(&mut state, footpad);
        refresh_konami_at(
            &mut state,
            Angle::ZERO,
            u32::try_from(index + 1).unwrap_or(u32::MAX) * 1_501,
        );
    }

    assert!(state.serialized_config.headlights_enabled());
    assert!(!state.led_runtime_status().headlights_enabled);
    assert_eq!(
        state.internal_led_confirmation_start_for_test(),
        Some(0.7505)
    );
    state.apply_pending_internal_led_refresh();

    for (index, footpad) in [
        FloatOutBoyFootpadState::Left,
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Left,
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Right,
    ]
    .into_iter()
    .enumerate()
    {
        set_footpad(&mut state, footpad);
        refresh_konami_at(
            &mut state,
            Angle::ZERO,
            10_000 + u32::try_from(index + 1).unwrap_or(u32::MAX) * 1_501,
        );
    }

    assert!(state.serialized_config.headlights_enabled());
    assert!(state.led_runtime_status().headlights_enabled);
    assert_eq!(
        state.internal_led_confirmation_start_for_test(),
        Some(1.7505)
    );
}

#[test]
fn calibrated_flywheel_pitch_commands_the_expected_final_motor_current() {
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    firmware.set_imu_attitude(Angle::ZERO, Angle::from_degrees(79.0), Angle::ZERO);
    firmware.set_imu_angular_rate(ImuAngularRate::from_axes(
        ImuAngularRateRoll::new(AngularVelocity::ZERO),
        ImuAngularRatePitch::new(AngularVelocity::ZERO),
        ImuAngularRateYaw::new(AngularVelocity::ZERO),
    ));
    let mut state = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));
    assert!(send_flywheel(
        &mut state,
        &firmware.telemetry(),
        &flywheel_packet(&[0x81, 80, 30, 0, 100, 1,]),
    ));
    set_ride_state(&mut state, FloatOutBoyRunState::Running);
    set_footpad(&mut state, FloatOutBoyFootpadState::None);
    state.all_data_payloads = state
        .all_data_payloads
        .with_balance_current(MotorCurrent::new(Current::ZERO))
        .with_booster_torque(crate::motor_torque::MotorTorque::ZERO);

    assert!(tick_float_out_boy_state_and_handle_packet(
        &mut state,
        SystemInstant::from_ticks(1),
        &firmware.telemetry(),
        &firmware.imu(),
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    firmware.set_clock_ticks(1);
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let payloads = state.all_data_payloads();
    let error = payloads.setpoints().board().as_degrees() - payloads.balance_pitch().as_degrees();
    let torque_output_scale = REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp()
        / state.motor_torque_constant().as_newton_meters_per_amp();
    let expected = error * 8.0 * torque_output_scale * output_alpha();
    let actual = firmware.commanded_current().current().as_amps();
    // The calibrated 80° reference minus the live 79° pitch produces +1°.
    // With Kp=8 A/°, zero rate/I/booster terms, and Refloat's 25 Hz output
    // EMA, the final motor command follows the signed setpoint error.
    assert!(expected < 0.0, "error={error}");
    assert_eq!(
        payloads.booster_torque(),
        crate::motor_torque::MotorTorque::ZERO
    );
    assert!(
        (actual - expected).abs() < 0.000_1,
        "actual={actual}, expected={expected}, payloads={payloads:?}",
    );
}

#[test]
fn either_single_footpad_aborts_flywheel_and_restores_config_without_current() {
    for footpad in [
        FloatOutBoyFootpadState::Left,
        FloatOutBoyFootpadState::Right,
    ] {
        let firmware = FirmwareTest::new();
        firmware.set_imu_ready(true);
        firmware.set_imu_attitude(Angle::ZERO, Angle::from_degrees(80.0), Angle::ZERO);
        let mut state =
            FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));
        assert!(state.serialized_config.editor().set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            vescpkg_rs::AngleCurrentGain::new(12.0)
        ));
        let requested = state.serialized_config;
        assert!(state.store_serialized_config(requested.as_bytes()));
        let persisted = state.serialized_config;
        assert!(send_flywheel(
            &mut state,
            &firmware.telemetry(),
            &flywheel_packet(&[0x81, 90, 0, 0, 0, 1,]),
        ));

        set_ride_state(&mut state, FloatOutBoyRunState::Running);
        set_footpad(&mut state, footpad);
        state.refresh_imu_runtime_state(&firmware.imu(), SystemInstant::from_ticks(1));

        let ride_state = state.all_data_payloads().ride_state();
        assert_eq!(
            ride_state.run_state(),
            FloatOutBoyRunState::Ready,
            "footpad={footpad:?}",
        );
        assert_eq!(ride_state.mode(), FloatOutBoyMode::Flywheel);
        assert_f32_eq!(
            state
                .serialized_config
                .balance()
                .kp()
                .effective_amps_per_degree(),
            9.0
        );

        set_footpad(&mut state, FloatOutBoyFootpadState::None);
        assert!(refresh_imu_and_finish_flywheel_restore(
            &mut state,
            &firmware,
            SystemInstant::from_ticks(2),
        ));

        let ride_state = state.all_data_payloads().ride_state();
        assert_eq!(ride_state.mode(), FloatOutBoyMode::Normal);
        assert_eq!(state.serialized_config, persisted);
        assert!(state.apply_motor_control(
            &firmware.motor(),
            ride_state.run_state(),
            SystemInstant::from_ticks(3),
        ));
        assert!(
            firmware.commanded_current().current().is_zero(),
            "footpad={footpad:?}",
        );

        state.all_data_payloads = ready_at(Angle::from_degrees(80.0), Angle::ZERO);
        assert!(send_flywheel(
            &mut state,
            &firmware.telemetry(),
            &flywheel_packet(&[0x81, 90, 0, 0, 0, 1,]),
        ));
        assert_eq!(
            state.all_data_payloads().ride_state().mode(),
            FloatOutBoyMode::Flywheel,
        );
    }
}

#[test]
fn flywheel_stop_and_failed_recalibration_while_running_return_to_ready_normal() {
    let firmware = FirmwareTest::new();
    // 1. Explicit stop command (0) while Running must drop to Ready + Normal.
    let mut stopping =
        FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));
    assert!(send_flywheel(
        &mut stopping,
        &firmware.telemetry(),
        &flywheel_packet(&[0x81, 90, 0, 0, 0, 1]),
    ));
    stopping.all_data_payloads.set_ride_state(
        stopping
            .all_data_payloads()
            .ride_state()
            .with_run_state(FloatOutBoyRunState::Running),
    );
    assert!(send_flywheel(
        &mut stopping,
        &firmware.telemetry(),
        &flywheel_packet(&[0x80, 0, 0, 0, 0, 0]),
    ));
    assert_eq!(
        stopping.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );
    assert_eq!(
        stopping.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal
    );

    // 2. Failed recalibration (pitch out of calibration range) while Running must drop to Ready + Normal.
    let mut state = FloatOutBoyPackageState::new(ready_at(Angle::from_degrees(80.0), Angle::ZERO));
    assert!(send_flywheel(
        &mut state,
        &firmware.telemetry(),
        &flywheel_packet(&[0x81, 90, 0, 0, 0, 1]),
    ));
    state.all_data_payloads = state
        .all_data_payloads()
        .with_pitch(Angle::from_degrees(10.0))
        .with_ride_state(
            state
                .all_data_payloads()
                .ride_state()
                .with_run_state(FloatOutBoyRunState::Running),
        );
    assert!(send_flywheel(
        &mut state,
        &firmware.telemetry(),
        &flywheel_packet(&[0x82, 0, 0, 0, 0, 0]),
    ));
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );
    assert_eq!(
        state.all_data_payloads().ride_state().mode(),
        FloatOutBoyMode::Normal
    );
}

#[test]
fn headlights_konami_only_toggles_in_ready_state() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(
        crate::package::test_support::sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        ),
    );
    let mut config = state.serialized_config.as_bytes().to_vec();
    config[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&config));
    state.set_led_runtime_overrides(Some(true), Some(false));

    let sequence = [
        FloatOutBoyFootpadState::Left,
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Left,
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Right,
    ];
    let mut ticks = 2_000_u32;
    for fp in sequence {
        set_footpad(&mut state, fp);
        state.refresh_konami_runtime_state(Angle::ZERO, SystemInstant::from_ticks(ticks));
        ticks += 2_000;
    }
    assert!(
        !state.led_runtime_status().headlights_enabled,
        "headlights Konami must not fire while Running"
    );

    state.all_data_payloads.set_ride_state(
        state
            .all_data_payloads()
            .ride_state()
            .with_run_state(FloatOutBoyRunState::Ready),
    );
    for fp in sequence {
        set_footpad(&mut state, fp);
        state.refresh_konami_runtime_state(Angle::ZERO, SystemInstant::from_ticks(ticks));
        ticks += 2_000;
    }
    assert!(
        state.led_runtime_status().headlights_enabled,
        "headlights Konami must toggle headlights in Ready"
    );
}

#[test]
fn uncalibrated_flywheel_attitude_preserves_raw_angles_until_calibrated() {
    let state = FloatOutBoyPackageState::new(ready_at(
        Angle::from_degrees(15.0),
        Angle::from_degrees(7.0),
    ));

    assert_eq!(
        state.flywheel_attitude(
            FloatOutBoyMode::Flywheel,
            Angle::from_degrees(15.0),
            Angle::from_degrees(7.0),
        ),
        (Angle::from_degrees(15.0), Angle::from_degrees(7.0)),
    );
}
