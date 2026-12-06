use super::float_out_boy_imu_callback_with_state;
use crate::package::FloatOutBoyPackageState;
use crate::package::test_support::{
    balance_filter_with_pitch, edit_config, sample_all_data_payloads_with_ride_state,
};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;

fn pitch_rate_imu_sample() -> ImuReadSample {
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(0.0)),
            ImuAccelerationY::new(AccelerationG::from_g(0.0)),
            ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(0.0)),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(1.0)),
            ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(0.0)),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(0.0)),
        ),
        ImuSamplePeriod::new(VescSeconds::from_seconds(0.1)),
    )
}

#[test]
fn imu_read_handler_updates_float_out_boy_balance_filter() {
    let _state_lock = super::super::custom_config::lock_test_float_out_boy_config_state();
    let telemetry = FirmwareTest::new().with_motor_current_limits(
        MotorCurrentLimit::new(Current::from_amps(40.0)),
        MotorCurrentLimit::new(Current::from_amps(40.0)),
    );
    telemetry.set_imu_ready(true);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            AngleCurrentGain::new(10.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
            RateCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            IntegralCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::BOOSTER_CURRENT_FIELD,
            MotorCurrent::new(Current::ZERO)
        ));
    });
    state.set_balance_filter_for_test(balance_filter_with_pitch(AngleRadians::from_degrees(5.0)));
    state.refresh_motor_config_runtime_state(telemetry.telemetry(), telemetry.settings());

    let installed =
        super::super::custom_config::install_test_float_out_boy_runtime_state(&mut state);
    assert!(installed.is_some());
    assert_eq!(
        vescpkg_rs::test_support::invoke_stateful_imu_read_handler_with_phase_count::<
            super::FloatOutBoyImuRead,
        >(pitch_rate_imu_sample()),
        Some(1)
    );
    drop(installed);
    assert_eq!(telemetry.current_command_count(), 1);
    assert!(!telemetry.commanded_current().current().is_zero());

    // C map: `imu_ref_callback` applies each sample to the balance filter,
    // runs PID, and applies motor control before returning.
    assert!(state.all_data_payloads().balance_pitch().as_radians() > 0.0);
}

#[test]
fn imu_callback_state_update_feeds_normal_balance_pitch_like_float_out_boy_loop() {
    let telemetry = FirmwareTest::new();
    telemetry.set_imu_ready(true);
    let imu = telemetry.imu();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));

    float_out_boy_imu_callback_with_state(&mut state, pitch_rate_imu_sample());
    state.refresh_runtime_state(telemetry.telemetry(), imu, TimestampTicks::from_ticks(0));

    // Upstream `imu_ref_callback` updates the balance filter at
    // `third_party/float-out-boy/src/main.c:760-765`; the main loop copies that
    // filter into `imu.balance_pitch` at `third_party/float-out-boy/src/imu.c:35-41`
    // before RUNNING PID reads it at `third_party/float-out-boy/src/pid.c:40`.
    assert!(state.all_data_payloads().balance_pitch().as_radians() > 0.0);
}

#[test]
fn imu_callback_rejects_expired_prelock_sample_without_refreshing_watchdog_or_running_pid() {
    let firmware = FirmwareTest::new().with_motor_current_limits(
        MotorCurrentLimit::new(Current::from_amps(40.0)),
        MotorCurrentLimit::new(Current::from_amps(40.0)),
    );
    firmware.set_imu_ready(true);
    firmware.set_timer_ticks(0);
    firmware.set_clock_ticks(0);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            AngleCurrentGain::new(10.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
            RateCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            IntegralCurrentGain::new(0.0)
        ));
    });
    state.set_balance_filter_for_test(balance_filter_with_pitch(AngleRadians::from_degrees(5.0)));
    state.refresh_motor_config_runtime_state(firmware.telemetry(), firmware.settings());
    state.initialize_imu_timeout(TimestampTicks::from_ticks(0));

    let clock = firmware.clock();
    let inputs = super::ImuCallbackInputs::sample(firmware.imu(), clock);

    // Simulate stalling to the exact 100 ms IMU timeout (1 MHz host test timer).
    firmware.set_timer_ticks(100_000);
    firmware.set_clock_ticks(1_000);
    let entered_at = clock.timer_now();
    let now = clock.now();
    let sample_age = clock.timer_elapsed_since(inputs.sampled_at);

    super::commit_imu_callback_sample(
        &mut state,
        &inputs,
        pitch_rate_imu_sample(),
        entered_at,
        now,
        sample_age,
        firmware.motor(),
    );

    assert_eq!(firmware.current_command_count(), 0);

    let timed_out_at = TimestampTicks::from_ticks(1_001);
    firmware.set_clock_ticks(timed_out_at.as_ticks());
    state.refresh_main_loop_runtime_state(
        firmware.telemetry(),
        firmware.imu(),
        firmware.motor(),
        AdcVoltage::new(Voltage::ZERO),
        AdcVoltage::new(Voltage::ZERO),
        timed_out_at,
    );
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Ready
    );
    assert_eq!(
        state.all_data_payloads().ride_state().stop_condition(),
        crate::protocol::FloatOutBoyStopCondition::ImuTimeout
    );
}

#[test]
fn imu_callback_sample_age_boundary_accepts_sub_100ms_and_handles_timer_wrap() {
    assert!(FloatOutBoyPackageState::accept_imu_callback_sample(
        VescSeconds::from_seconds(0.0)
    ));
    assert!(FloatOutBoyPackageState::accept_imu_callback_sample(
        VescSeconds::from_seconds(0.099_999)
    ));
    assert!(!FloatOutBoyPackageState::accept_imu_callback_sample(
        VescSeconds::from_seconds(0.1)
    ));
    assert!(!FloatOutBoyPackageState::accept_imu_callback_sample(
        VescSeconds::from_seconds(-0.001)
    ));
    assert!(!FloatOutBoyPackageState::accept_imu_callback_sample(
        VescSeconds::from_seconds(f32::NAN)
    ));
    assert!(!FloatOutBoyPackageState::accept_imu_callback_sample(
        VescSeconds::from_seconds(f32::INFINITY)
    ));

    let firmware = FirmwareTest::new().with_motor_current_limits(
        MotorCurrentLimit::new(Current::from_amps(40.0)),
        MotorCurrentLimit::new(Current::from_amps(40.0)),
    );
    firmware.set_imu_ready(true);
    let wrap_start = u32::MAX - 49_999;
    firmware.set_timer_ticks(wrap_start);
    firmware.set_clock_ticks(0);
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    ));
    edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP_FIELD,
            AngleCurrentGain::new(10.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KP2_FIELD,
            RateCurrentGain::new(0.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::KI_FIELD,
            IntegralCurrentGain::new(0.0)
        ));
    });
    state.set_balance_filter_for_test(balance_filter_with_pitch(AngleRadians::from_degrees(5.0)));
    state.refresh_motor_config_runtime_state(firmware.telemetry(), firmware.settings());
    state.initialize_imu_timeout(TimestampTicks::from_ticks(0));

    let clock = firmware.clock();
    let inputs = super::ImuCallbackInputs::sample(firmware.imu(), clock);

    // Advance across u32::MAX by 99_999 ticks (99.999 ms at 1 MHz) -> strictly < 100 ms.
    firmware.set_timer_ticks(49_999);
    firmware.set_clock_ticks(999);
    let entered_at = clock.timer_now();
    let now = clock.now();
    let sample_age = clock.timer_elapsed_since(inputs.sampled_at);
    super::commit_imu_callback_sample(
        &mut state,
        &inputs,
        pitch_rate_imu_sample(),
        entered_at,
        now,
        sample_age,
        firmware.motor(),
    );

    assert_eq!(firmware.current_command_count(), 1);
    assert_eq!(
        state.all_data_payloads().ride_state().run_state(),
        FloatOutBoyRunState::Running
    );
}
